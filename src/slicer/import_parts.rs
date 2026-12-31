//! Separate printable parts of a welded model without changing face order.
use std::collections::HashMap;

use super::{
    mesh::{Mesh, Vec3},
    spatial::TriangleIndex,
    support::{segment_triangle_distance_squared, vertical_intersection},
};

fn root(parents: &mut [usize], mut id: usize) -> usize {
    while parents[id] != id {
        parents[id] = parents[parents[id]];
        id = parents[id];
    }
    id
}

fn join(parents: &mut [usize], a: usize, b: usize) {
    let a = root(parents, a);
    let b = root(parents, b);
    parents[a.max(b)] = a.min(b);
}

struct Shell {
    id: usize,
    faces: Vec<usize>,
    lo: Vec3,
    hi: Vec3,
}

impl Shell {
    fn overlaps(&self, lo: Vec3, hi: Vec3) -> bool {
        self.lo.x <= hi.x
            && self.lo.y <= hi.y
            && self.lo.z <= hi.z
            && lo.x <= self.hi.x
            && lo.y <= self.hi.y
            && lo.z <= self.hi.z
    }

    fn contains_bounds(&self, other: &Self) -> bool {
        self.lo.min(other.lo) == self.lo && self.hi.max(other.hi) == self.hi
    }
}

// Solids exported as separate meshes can touch or cross without sharing
// vertices. Test edges in both directions, including coplanar contact.
fn touches(mesh: &Mesh, index: &TriangleIndex<'_>, owners: &[usize], a: &Shell, b: &Shell) -> bool {
    a.faces.iter().any(|&face| {
        let v = mesh.triangles[face].0;
        (0..3).any(|i| {
            let (p, q) = (v[i], v[(i + 1) % 3]);
            b.overlaps(p.min(q), p.max(q))
                && index.any_hit_indexed(p, q, 1e-8, |id, triangle| {
                    owners[id] == b.id && segment_triangle_distance_squared(p, q, triangle) <= 1e-16
                })
        })
    })
}

// A cavity wall is a separate surface but belongs to its enclosing object.
// The two-sided test avoids treating an open sheet as a solid. Count a ray
// through a shared edge once, even if both adjacent triangles reported it.
fn inside(
    mesh: &Mesh,
    index: &TriangleIndex<'_>,
    owners: &[usize],
    outer: &Shell,
    inner: &Shell,
) -> bool {
    let [a, b, c] = mesh.triangles[inner.faces[0]].0;
    let x = (a.x + b.x + c.x) / 3.0;
    let y = (a.y + b.y + c.y) / 3.0;
    let z = (a.z + b.z + c.z) / 3.0;
    let mut hits = Vec::new();
    index.any_hit_indexed(
        Vec3 {
            x,
            y,
            z: outer.lo.z,
        },
        Vec3 {
            x,
            y,
            z: outer.hi.z,
        },
        0.0,
        |face, triangle| {
            if owners[face] == outer.id
                && let Some(height) = vertical_intersection(triangle, x, y)
            {
                hits.push(height);
            }
            false
        },
    );
    hits.sort_unstable_by(f64::total_cmp);
    hits.dedup_by(|a, b| (*a - *b).abs() <= 1e-8);
    hits.len() % 2 == 0 && hits.partition_point(|h| *h < z) % 2 == 1
}

/// Return dense, zero-based part numbers in first-face order. The common
/// single-part case needs neither a spatial index nor a partition trailer.
pub(super) fn detect(mesh: &Mesh) -> Option<(u32, Vec<u32>)> {
    let mut owners: Vec<_> = (0..mesh.triangles.len()).collect();
    let mut vertices = HashMap::new();
    for (i, face) in mesh.triangles.iter().enumerate() {
        for p in face.0 {
            // The importer's repair pass has already snapped shared vertices.
            let key = [p.x, p.y, p.z].map(|x| if x == 0.0 { 0 } else { x.to_bits() });
            let first = *vertices.entry(key).or_insert(i);
            join(&mut owners, i, first);
        }
    }
    drop(vertices);
    if owners.iter().enumerate().skip(1).all(|(i, &id)| i != id) {
        return None;
    }
    let mut shells = HashMap::new();
    for (i, face) in mesh.triangles.iter().enumerate() {
        let id = root(&mut owners, i);
        owners[i] = id;
        let shell = shells.entry(id).or_insert_with(|| Shell {
            id,
            faces: Vec::new(),
            lo: face.0[0],
            hi: face.0[0],
        });
        shell.faces.push(i);
        for p in face.0 {
            shell.lo = shell.lo.min(p);
            shell.hi = shell.hi.max(p);
        }
    }
    let mut shells: Vec<_> = shells.into_values().collect();
    shells.sort_unstable_by(|a, b| a.lo.x.total_cmp(&b.lo.x).then(a.id.cmp(&b.id)));
    let mut groups: Vec<_> = (0..shells.len()).collect();
    let mut containers = vec![Vec::new(); shells.len()];
    let mut spatial = None;
    for (i, a) in shells.iter().enumerate() {
        for (j, b) in shells.iter().enumerate().skip(i + 1) {
            if b.lo.x > a.hi.x {
                break;
            }
            if !a.overlaps(b.lo, b.hi) || root(&mut groups, i) == root(&mut groups, j) {
                continue;
            }
            let index = spatial.get_or_insert_with(|| TriangleIndex::new(mesh));
            if touches(mesh, index, &owners, a, b) || touches(mesh, index, &owners, b, a) {
                join(&mut groups, i, j);
            } else if a.contains_bounds(b) && inside(mesh, index, &owners, a, b) {
                containers[j].push(i);
            } else if b.contains_bounds(a) && inside(mesh, index, &owners, b, a) {
                containers[i].push(j);
            }
        }
    }
    // Alternate solid and void boundaries. A loose part inside a sealed
    // cavity must remain independent of the two surrounding walls.
    for (i, enclosing) in containers.iter().enumerate() {
        if enclosing.len() % 2 == 1 {
            let parent = enclosing
                .iter()
                .max_by_key(|&&id| containers[id].len())
                .unwrap();
            join(&mut groups, i, *parent);
        }
    }
    let mut labels = vec![u32::MAX; owners.len()];
    for (i, shell) in shells.iter().enumerate() {
        let id = root(&mut groups, i);
        for &face in &shell.faces {
            owners[face] = id;
        }
    }
    let mut count = 0;
    let mut ids = vec![u32::MAX; groups.len()];
    for (label, owner) in labels.iter_mut().zip(owners) {
        if ids[owner] == u32::MAX {
            ids[owner] = count;
            count += 1;
        }
        *label = ids[owner];
    }
    (count > 1).then_some((count, labels))
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::slicer::mesh::Triangle;

    fn tetra(x: f64, y: f64, z: f64, side: f64) -> [Triangle; 4] {
        let a = Vec3 { x, y, z };
        let b = Vec3 { x: x + side, ..a };
        let c = Vec3 { y: y + side, ..a };
        let d = Vec3 { z: z + side, ..a };
        [
            Triangle([a, c, b]),
            Triangle([a, b, d]),
            Triangle([a, d, c]),
            Triangle([b, c, d]),
        ]
    }

    #[test]
    fn interleaved_faces_keep_input_order_despite_overlapping_bounds() {
        let a = tetra(1.0, 1.0, 1.0, 2.0);
        let b = tetra(0.0, 0.0, 0.0, 2.0);
        let triangles = a.into_iter().zip(b).flat_map(|(p, q)| [p, q]).collect();
        assert_eq!(
            detect(&Mesh { triangles }),
            Some((2, vec![0, 1, 0, 1, 0, 1, 0, 1]))
        );
    }

    #[test]
    fn touching_and_intersecting_surfaces_are_not_separate_parts() {
        let outer = tetra(0.0, 0.0, 0.0, 4.0);
        assert!(
            detect(&Mesh {
                triangles: outer.to_vec()
            })
            .is_none()
        );
        for connected in [
            tetra(4.0, 0.0, 0.0, 1.0), // common vertex
            tetra(1.0, 1.0, 2.0, 1.0), // vertex inside a face
            tetra(0.5, 0.5, 0.5, 4.0), // crossing faces
            tetra(0.5, 0.5, 0.0, 1.0), // coplanar
        ] {
            let triangles = [outer, connected].concat();
            assert!(detect(&Mesh { triangles }).is_none());
        }
    }

    #[test]
    fn cavity_walls_stay_with_their_body_but_a_loose_insert_is_separate() {
        let body = tetra(0.0, 0.0, 0.0, 12.0);
        let cavity = tetra(1.0, 1.0, 1.0, 6.0);
        let insert = tetra(2.0, 2.0, 2.0, 1.0);
        assert!(
            detect(&Mesh {
                triangles: [cavity, body].concat()
            })
            .is_none()
        );
        let triangles = [insert, body, cavity].concat();
        assert_eq!(
            detect(&Mesh { triangles }),
            Some((2, vec![0, 0, 0, 0, 1, 1, 1, 1, 1, 1, 1, 1]))
        );
    }

    #[test]
    #[ignore = "requires test/SlipPads.step and a CAD importer"]
    fn slip_pads_has_four_independent_parts() {
        use crate::slicer::{SlicerConfig, tessellation_error_mm};
        let config = SlicerConfig::default();
        let chord = tessellation_error_mm(&config);
        let path = std::path::Path::new(env!("CARGO_MANIFEST_DIR")).join("test/SlipPads.step");
        let mut mesh = Mesh::load(&path, &config.gmsh_path, chord).unwrap();
        mesh.apply_transform(&config.transform).unwrap();
        mesh.repair_for_slicing(chord * 0.01).unwrap();
        let (count, labels) = detect(&mesh).unwrap();
        assert_eq!(count, 4);
        assert_eq!(labels.len(), mesh.triangles.len());
        assert!((0..count).all(|id| labels.contains(&id)));
    }
}
