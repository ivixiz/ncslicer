use super::super::support::{append_sphere, append_strut, triangle_intersection_fraction};
use super::{Mesh, Request, Triangle, TriangleIndex, Vec3, advance, invalid, mesh_contains, vec};
use crate::Result;
use std::collections::{BTreeMap, HashSet};

type Node = [i32; 3];
const MAX_TRIANGLES: usize = 4_000_000;
const SIDES: usize = 24;
const EPS: f64 = 1.0e-7;

struct Beam {
    ends: [Vec3; 2],
    nodes: [Option<usize>; 2],
    radius: f64,
}

struct Joint {
    position: Vec3,
    parent: usize,
    size: usize,
    anchored: bool,
    radius: f64,
}

fn root(joints: &mut [Joint], mut index: usize) -> usize {
    while joints[index].parent != index {
        let other = joints[index].parent;
        joints[index].parent = joints[other].parent;
        index = other;
    }
    index
}

fn join(joints: &mut [Joint], a: usize, b: usize) {
    let (mut a, mut b) = (root(joints, a), root(joints, b));
    if a == b {
        return;
    }
    if joints[a].size < joints[b].size {
        std::mem::swap(&mut a, &mut b);
    }
    joints[b].parent = a;
    joints[a].size += joints[b].size;
    joints[a].anchored |= joints[b].anchored;
}

fn cells(min: Vec3, max: Vec3, cell: f64, mut visit: impl FnMut(Node) -> Result<()>) -> Result<()> {
    let bounds = |min: f64, max: f64| -> Result<_> {
        let start = (min / cell).floor();
        let end = (max / cell).floor();
        let valid = f64::from(i32::MIN / 2)..f64::from(i32::MAX / 2);
        if !valid.contains(&start) || !valid.contains(&end) {
            return Err(invalid("Infill cell size is too small for this model"));
        }
        Ok((start as i32, end as i32))
    };
    let [x, y, z] = [
        bounds(min.x, max.x)?,
        bounds(min.y, max.y)?,
        bounds(min.z, max.z)?,
    ];
    if [x, y, z]
        .into_iter()
        .map(|(a, b)| u64::from(a.abs_diff(b)) + 1)
        .fold(1_u64, u64::saturating_mul)
        > 250_000
    {
        return Err(invalid("Infill cell size is too small for this model"));
    }
    for i in x.0..=x.1 {
        for j in y.0..=y.1 {
            for k in z.0..=z.1 {
                visit([i * 2, j * 2, k * 2])?;
            }
        }
    }
    Ok(())
}

pub(super) fn lattice(
    request: &Request,
    exterior: &TriangleIndex<'_>,
    cavity: &Mesh,
) -> Result<Vec<Triangle>> {
    let (minimum, maximum) = cavity.bounds();
    let index = TriangleIndex::new(cavity);
    let mut beams = Vec::new();
    let mut joint_ids = BTreeMap::new();
    let mut joints: Vec<Joint> = Vec::new();
    let mut visited_faces = HashSet::new();
    let mut cuts = Vec::new();
    let half_cell = request.cell * 0.5;
    let to_world = |node: Node| {
        vec(
            f64::from(node[0]) * half_cell,
            f64::from(node[1]) * half_cell,
            f64::from(node[2]) * half_cell,
        )
    };
    let mut add_beam = |a: Node, b: Node| -> Result<()> {
        let start = to_world(a);
        let end = to_world(b);
        let lo = start.min(end);
        let hi = start.max(end);
        if hi.x < minimum.x
            || hi.y < minimum.y
            || hi.z < minimum.z
            || lo.x > maximum.x
            || lo.y > maximum.y
            || lo.z > maximum.z
        {
            return Ok(());
        }
        cuts.clear();
        cuts.push(0.0);
        cuts.push(1.0);
        index.visit_segment(start, end, |triangle| {
            if let Some(t) = triangle_intersection_fraction(start, end, triangle) {
                cuts.push(t.clamp(0.0, 1.0));
            }
        });
        cuts.sort_unstable_by(f64::total_cmp);
        cuts.dedup_by(|a, b| (*a - *b).abs() <= EPS);
        let direction = end - start;
        let length = direction.length_squared().sqrt();
        let overlap = request.thickness.min(request.radius * 1.5) * 0.25;
        for interval in cuts.windows(2) {
            let [lo, hi] = [interval[0], interval[1]];
            let midpoint = advance(start, direction, (lo + hi) * 0.5);
            if !mesh_contains(&index, midpoint, maximum.z + 1.0, false) {
                continue;
            }
            let at_wall = [
                lo > EPS || index.nearest_triangle(start, EPS).1.is_some(),
                hi < 1.0 - EPS || index.nearest_triangle(end, EPS).1.is_some(),
            ];
            let extended = [
                lo - if at_wall[0] { overlap / length } else { 0.0 },
                hi + if at_wall[1] { overlap / length } else { 0.0 },
            ];
            let ends = extended.map(|t| advance(start, direction, t));
            // Limit the radius near very thin walls, so the infill remains
            // inside the exterior even where a beam meets the cavity.
            let clearance = exterior
                .nearest_triangle(ends[0], request.radius)
                .0
                .min(exterior.nearest_triangle(ends[1], request.radius).0);
            let radius = clearance.min(request.radius);
            if radius <= EPS || (hi - lo) * length <= EPS {
                continue;
            }
            let nodes = [a, b].map(|node| {
                let side = usize::from(node == b);
                if at_wall[side] {
                    return None;
                }
                let id = *joint_ids.entry(node).or_insert_with(|| {
                    let id = joints.len();
                    joints.push(Joint {
                        position: ends[side],
                        parent: id,
                        size: 1,
                        anchored: false,
                        radius,
                    });
                    id
                });
                joints[id].radius = joints[id].radius.max(radius);
                Some(id)
            });
            match nodes {
                [Some(a), Some(b)] => join(&mut joints, a, b),
                [Some(a), None] | [None, Some(a)] => {
                    let id = root(&mut joints, a);
                    joints[id].anchored = true;
                }
                [None, None] => {}
            }
            beams.push(Beam {
                ends,
                nodes,
                radius,
            });
            if beams.len() > MAX_TRIANGLES / (SIDES * 4) {
                return Err(invalid(
                    "Infill exceeds the geometry limit. Increase the cell size.",
                ));
            }
        }
        Ok(())
    };
    cells(minimum, maximum, request.cell, |cell| {
        let corners: [Node; 8] = std::array::from_fn(|i| {
            std::array::from_fn(|axis| cell[axis] + 2 * ((i >> axis) & 1) as i32)
        });
        let center = cell.map(|c| c + 1);
        if request.lattice == 0 {
            for corner in corners {
                add_beam(center, corner)?;
            }
        } else {
            let faces: [Node; 6] = std::array::from_fn(|i| {
                let mut point = center;
                point[i / 2] += if i % 2 == 0 { -1 } else { 1 };
                point
            });
            for (i, face) in faces.into_iter().enumerate() {
                if visited_faces.insert(face) {
                    for corner in corners
                        .into_iter()
                        .filter(|corner| corner[i / 2] == face[i / 2])
                    {
                        add_beam(face, corner)?;
                    }
                }
                for other in faces.into_iter().skip((i / 2 + 1) * 2) {
                    add_beam(face, other)?;
                }
            }
        }
        Ok(())
    })?;
    let mut result = Vec::new();
    for beam in beams {
        if let Some(id) = beam.nodes.into_iter().flatten().next() {
            let id = root(&mut joints, id);
            if !joints[id].anchored {
                continue;
            }
        }
        append_strut(
            &mut result,
            beam.ends[0],
            beam.ends[1],
            beam.radius,
            beam.radius,
            SIDES,
        );
    }
    for id in 0..joints.len() {
        let component = root(&mut joints, id);
        let joint = &joints[id];
        if joints[component].anchored {
            append_sphere(&mut result, joint.position, joint.radius, 16);
        }
        if result.len() > MAX_TRIANGLES {
            return Err(invalid(
                "Infill exceeds the geometry limit. Increase the cell size.",
            ));
        }
    }
    Ok(result)
}
