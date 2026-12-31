use super::{
    Mesh, Request, Triangle, TriangleIndex, Vec3, advance, dot, invalid, mesh_contains, vec,
    write_mesh,
};
use crate::Result;
use std::{
    fs::File,
    io::{BufWriter, Write},
    path::Path,
};

const SIDES: usize = 64;
const EPS: f64 = 1.0e-8;
// The exchange mesh uses float coordinates. Match near-collinear edges
// along the incision before converting the new vertices back to float.
const EDGE_EPS: f64 = 4.0e-6;

#[derive(Clone, Copy)]
struct Plane {
    origin: Vec3,
    normal: Vec3,
}

type Polygon = Vec<Vec3>;

impl Plane {
    fn new(vertices: &[Vec3]) -> Self {
        Self {
            origin: vertices[0],
            normal: unit((vertices[1] - vertices[0]).cross(vertices[2] - vertices[0])),
        }
    }

    fn distance(self, point: Vec3) -> f64 {
        dot(point - self.origin, self.normal)
    }

    fn split(self, polygon: &[Vec3]) -> (Polygon, Polygon) {
        let mut inside = Vec::new();
        let mut outside = Vec::new();
        let mut previous = *polygon.last().unwrap();
        let mut before = self.distance(previous);
        for &point in polygon {
            let after = self.distance(point);
            if (before < -EPS && after > EPS) || (before > EPS && after < -EPS) {
                let crossing = advance(previous, point - previous, before / (before - after));
                inside.push(crossing);
                outside.push(crossing);
            }
            if after <= EPS {
                inside.push(point);
            }
            if after >= -EPS {
                outside.push(point);
            }
            previous = point;
            before = after;
        }
        (inside, outside)
    }
}

fn unit(point: Vec3) -> Vec3 {
    advance(
        Vec3::default(),
        point,
        point.length_squared().sqrt().recip(),
    )
}

#[derive(Clone, Copy)]
struct Bounds {
    lo: Vec3,
    hi: Vec3,
}

impl Bounds {
    fn of(points: &[Vec3]) -> Self {
        points.iter().fold(
            Self {
                lo: points[0],
                hi: points[0],
            },
            |bounds, &point| Self {
                lo: bounds.lo.min(point),
                hi: bounds.hi.max(point),
            },
        )
    }

    fn intersects(self, other: Self) -> bool {
        self.lo.x <= other.hi.x + EPS
            && other.lo.x <= self.hi.x + EPS
            && self.lo.y <= other.hi.y + EPS
            && other.lo.y <= self.hi.y + EPS
            && self.lo.z <= other.hi.z + EPS
            && other.lo.z <= self.hi.z + EPS
    }
}

fn cutter(request: &Request) -> Vec<Polygon> {
    let axis = unit(request.inward);
    let reference = if axis.z.abs() < 0.9 {
        vec(0.0, 0.0, 1.0)
    } else {
        vec(0.0, 1.0, 0.0)
    };
    let u = unit(reference.cross(axis));
    let v = axis.cross(u);
    let ring = |offset, radius| {
        let center = advance(request.contact, axis, offset);
        (0..SIDES)
            .map(|i| {
                let (sin, cos) = (std::f64::consts::TAU * i as f64 / SIDES as f64).sin_cos();
                advance(advance(center, u, radius * cos), v, radius * sin)
            })
            .collect::<Polygon>()
    };
    let start = ring(-request.extension, request.outer_radius);
    let end = ring(request.depth, request.inner_radius);
    let mut faces = Vec::with_capacity(SIDES + 2);
    // Reject the caps first when clipping the original mesh.
    faces.push(start.iter().rev().copied().collect());
    faces.push(end.clone());
    for i in 0..SIDES {
        let next = (i + 1) % SIDES;
        faces.push(vec![start[i], start[next], end[next], end[i]]);
    }
    faces
}

fn has_area(polygon: &[Vec3]) -> bool {
    polygon.len() >= 3
        && polygon[1..].windows(2).any(|p| {
            (p[0] - polygon[0])
                .cross(p[1] - polygon[0])
                .length_squared()
                > EPS * EPS * EPS * EPS
        })
}

fn center(points: &[Vec3]) -> Vec3 {
    let mut sum = Vec3::default();
    for &p in points {
        sum = advance(sum, p, 1.0);
    }
    advance(Vec3::default(), sum, (points.len() as f64).recip())
}

fn subtract(triangle: Triangle, planes: &[Plane]) -> Option<(Vec<Polygon>, Polygon)> {
    let mut inside = triangle.0.to_vec();
    let mut remainder = Vec::new();
    for plane in planes {
        if inside.iter().all(|&p| plane.distance(p) <= EPS) {
            // A cutter cap on the surface only removes that face if the cutter
            // extends into the material, as with zero outer extension.
            if inside.iter().all(|&p| plane.distance(p) >= -EPS)
                && dot(Plane::new(&triangle.0).normal, plane.normal) < 0.0
            {
                return None;
            }
            continue;
        }
        let (next, outside) = plane.split(&inside);
        if !has_area(&next) {
            return None;
        }
        if has_area(&outside) {
            remainder.push(outside);
        }
        inside = next;
    }
    Some((remainder, inside))
}

fn incident_segments(plane: Plane, triangle: Triangle) -> Vec<[Vec3; 2]> {
    let distances = triangle.0.map(|p| plane.distance(p));
    if distances.iter().all(|d| d.abs() <= EPS) {
        return (0..3)
            .map(|i| [triangle.0[i], triangle.0[(i + 1) % 3]])
            .collect();
    }
    let mut points = Vec::with_capacity(2);
    for i in 0..3 {
        let j = (i + 1) % 3;
        let a = distances[i];
        let b = distances[j];
        if a.abs() <= EPS {
            points.push(triangle.0[i]);
        } else if (a < -EPS && b > EPS) || (a > EPS && b < -EPS) {
            points.push(advance(
                triangle.0[i],
                triangle.0[j] - triangle.0[i],
                a / (a - b),
            ));
        }
    }
    if points.len() == 2 && (points[1] - points[0]).length_squared() > EPS * EPS {
        vec![[points[0], points[1]]]
    } else {
        Vec::new()
    }
}

fn crosses_polygon(polygon: &[Vec3], normal: Vec3, segment: [Vec3; 2]) -> bool {
    let mut lo: f64 = 0.0;
    let mut hi: f64 = 1.0;
    for i in 0..polygon.len() {
        let a = polygon[i];
        let b = polygon[(i + 1) % polygon.len()];
        let edge = (b - a).cross(normal);
        let start = dot(segment[0] - a, edge);
        let end = dot(segment[1] - a, edge);
        let tolerance = EPS * edge.length_squared().sqrt();
        if start > tolerance && end > tolerance {
            return false;
        }
        if start > tolerance {
            lo = lo.max((start - tolerance) / (start - end));
        } else if end > tolerance {
            hi = hi.min((start - tolerance) / (start - end));
        }
        if hi <= lo {
            return false;
        }
    }
    true
}

fn cap(
    face: Polygon,
    plane: Plane,
    candidates: &[(Bounds, Triangle)],
    inside: impl Fn(Vec3) -> bool,
) -> Result<Vec<Polygon>> {
    let bounds = Bounds::of(&face);
    let mut cells = vec![face];
    for &(_, triangle) in candidates
        .iter()
        .filter(|(other, _)| bounds.intersects(*other))
    {
        for segment in incident_segments(plane, triangle) {
            let divider = Plane {
                origin: segment[0],
                normal: unit(plane.normal.cross(segment[1] - segment[0])),
            };
            let count = cells.len();
            for cell in 0..count {
                let polygon = &cells[cell];
                if !crosses_polygon(polygon, plane.normal, segment) {
                    continue;
                }
                let (front, back) = divider.split(polygon);
                if has_area(&front)
                    && has_area(&back)
                    && polygon.iter().any(|&p| divider.distance(p) > EPS)
                    && polygon.iter().any(|&p| divider.distance(p) < -EPS)
                {
                    cells[cell] = front;
                    cells.push(back);
                }
            }
            if cells.len() > 65_536 {
                return Err(invalid(
                    "Too many mesh intersections along the hole boundary",
                ));
            }
        }
    }
    cells.retain(|polygon| {
        let point = center(polygon);
        inside(advance(point, plane.normal, 5.0 * EPS))
            && inside(advance(point, plane.normal, -5.0 * EPS))
    });
    Ok(cells)
}

fn coordinate(point: Vec3, axis: usize) -> f64 {
    [point.x, point.y, point.z][axis]
}

struct CutVertices([Vec<Vec3>; 3]);

impl CutVertices {
    fn new(mut points: Vec<Vec3>) -> Self {
        points.sort_unstable_by(|a, b| {
            a.x.total_cmp(&b.x)
                .then(a.y.total_cmp(&b.y))
                .then(a.z.total_cmp(&b.z))
        });
        points.dedup();
        Self(std::array::from_fn(|axis| {
            let mut sorted = points.clone();
            sorted.sort_unstable_by(|a, b| coordinate(*a, axis).total_cmp(&coordinate(*b, axis)));
            sorted
        }))
    }

    fn snap(&self, point: Vec3) -> Vec3 {
        let points = &self.0[0];
        let first = points.partition_point(|p| p.x < point.x - EDGE_EPS);
        let last = points.partition_point(|p| p.x <= point.x);
        points[first..last]
            .iter()
            .copied()
            .find(|&p| (p - point).length_squared() <= EDGE_EPS * EDGE_EPS)
            .unwrap_or(point)
    }

    // Conform the local polygon boundaries before triangulating. A cutter
    // vertex may lie in the middle of an edge of the source mesh or a cap.
    fn conform(&self, polygon: &[Vec3]) -> Polygon {
        let mut result = Vec::new();
        let mut splits = Vec::new();
        for i in 0..polygon.len() {
            let start = polygon[i];
            let end = polygon[(i + 1) % polygon.len()];
            let delta = end - start;
            let length = delta.length_squared();
            if length <= EPS * EPS {
                continue;
            }
            let start_snapped = self.snap(start);
            let end_snapped = self.snap(end);
            if start_snapped == end_snapped {
                continue;
            }
            result.push(start_snapped);
            let axis = (0..3)
                .max_by(|&a, &b| {
                    coordinate(delta, a)
                        .abs()
                        .total_cmp(&coordinate(delta, b).abs())
                })
                .unwrap();
            let lower = coordinate(start, axis).min(coordinate(end, axis));
            let upper = coordinate(start, axis).max(coordinate(end, axis));
            let points = &self.0[axis];
            let first = points.partition_point(|&p| coordinate(p, axis) < lower);
            let last = points.partition_point(|&p| coordinate(p, axis) <= upper);
            splits.clear();
            for &point in &points[first..last] {
                let t = dot(point - start, delta) / length;
                if t > 0.0
                    && t < 1.0
                    && (point - advance(start, delta, t)).length_squared() <= EDGE_EPS * EDGE_EPS
                {
                    splits.push((t, self.snap(point)));
                }
            }
            splits.sort_unstable_by(|a, b| a.0.total_cmp(&b.0));
            for &(_, point) in &splits {
                if (point - *result.last().unwrap()).length_squared() > EDGE_EPS * EDGE_EPS
                    && (point - end_snapped).length_squared() > EDGE_EPS * EDGE_EPS
                {
                    result.push(point);
                }
            }
        }
        result
    }
}

fn triangulate(polygon: &[Vec3], out: &mut Vec<Triangle>) {
    if polygon.len() == 3 && has_area(polygon) {
        out.push(Triangle(polygon.try_into().unwrap()));
    } else if has_area(polygon) {
        let midpoint = center(polygon);
        for i in 0..polygon.len() {
            let points = [midpoint, polygon[i], polygon[(i + 1) % polygon.len()]];
            if has_area(&points) {
                out.push(Triangle(points));
            }
        }
    }
}

#[derive(Default)]
struct Cut {
    remaining: Vec<Triangle>,
    removed: Vec<Triangle>,
    inner: Vec<u32>,
    unchanged: Vec<(u32, u32)>,
}

struct Cutter {
    faces: Vec<Polygon>,
    planes: Vec<Plane>,
    bounds: Bounds,
}

impl Cutter {
    fn new(request: &Request) -> Self {
        let faces = cutter(request);
        let planes = faces.iter().map(|face| Plane::new(face)).collect();
        let bounds = Bounds::of(&faces.concat());
        Self {
            faces,
            planes,
            bounds,
        }
    }
}

fn cut_mesh(cutter: &Cutter, mesh: &Mesh, exterior: usize, keep_plug: bool) -> Result<Option<Cut>> {
    let Cutter {
        faces,
        planes,
        bounds,
    } = cutter;
    let index = TriangleIndex::new(mesh);
    let top = mesh.bounds().1.z.max(bounds.hi.z) + 1.0;
    let nested = exterior < mesh.triangles.len();
    let mut candidates = Vec::new();
    let mut local = Vec::new();
    let mut plug_parts = Vec::new();
    let mut edited = Vec::new();
    let mut cut_any = false;
    let mut modified = vec![false; mesh.triangles.len()];
    for (i, &triangle) in mesh.triangles.iter().enumerate() {
        let triangle_bounds = Bounds::of(&triangle.0);
        if !bounds.intersects(triangle_bounds) {
            continue;
        }
        candidates.push((triangle_bounds, triangle));
        if let Some((remainder, removed)) = subtract(triangle, planes) {
            modified[i] = true;
            cut_any = true;
            if keep_plug {
                plug_parts.push(removed.clone());
            }
            edited.extend(removed);
            for polygon in remainder {
                edited.extend(polygon.iter().copied());
                local.push((polygon, i >= exterior));
            }
        }
    }
    for (face, &plane) in faces.iter().cloned().zip(planes) {
        for mut polygon in cap(face, plane, &candidates, |p| {
            mesh_contains(&index, p, top, nested)
        })? {
            cut_any = true;
            if keep_plug {
                plug_parts.push(polygon.clone());
            }
            edited.extend(polygon.iter().copied());
            polygon.reverse();
            local.push((polygon, false));
        }
    }
    if !cut_any {
        return Ok(None);
    }
    // A clipped triangle may extend beyond the cutter box. Its uncut
    // neighbours can still require edge vertices to avoid a T-junction.
    let edited_bounds = Bounds::of(&edited);
    let cut_vertices = CutVertices::new(edited);
    let mut result = Vec::with_capacity(mesh.triangles.len());
    let mut inner_faces = Vec::new();
    let mut unchanged = Vec::new();
    for (i, (&triangle, changed)) in mesh.triangles.iter().zip(modified).enumerate() {
        if changed {
            continue;
        }
        let start = result.len() as u32;
        let split = edited_bounds
            .intersects(Bounds::of(&triangle.0))
            .then(|| cut_vertices.conform(&triangle.0));
        match split {
            Some(polygon) if polygon.as_slice() != triangle.0 => triangulate(&polygon, &mut result),
            _ => {
                unchanged.push((start, i as u32));
                result.push(triangle);
            }
        }
        if i >= exterior {
            inner_faces.extend(start..result.len() as u32);
        }
    }
    for (polygon, inner) in local {
        let start = result.len() as u32;
        triangulate(&cut_vertices.conform(&polygon), &mut result);
        if inner {
            inner_faces.extend(start..result.len() as u32);
        }
    }
    let mut plug = Vec::new();
    for polygon in plug_parts {
        triangulate(&cut_vertices.conform(&polygon), &mut plug);
    }
    if result.len().max(plug.len()) > 4_000_000 {
        return Err(invalid("Edited mesh exceeds four million triangles"));
    }
    Ok(Some(Cut {
        remaining: result,
        removed: plug,
        inner: inner_faces,
        unchanged,
    }))
}

// Split the separately stored lattice at shared edges, so a cut closes each
// printable beam or joint and their overlaps still slice as a positive union.
fn cut_lattice(cutter: &Cutter, lattice: Mesh, keep_plug: bool) -> Result<(Cut, bool)> {
    use std::collections::{BTreeMap, HashMap};
    let triangles = lattice.triangles;
    if !triangles
        .iter()
        .any(|t| cutter.bounds.intersects(Bounds::of(&t.0)))
    {
        return Ok((
            Cut {
                remaining: triangles,
                ..Cut::default()
            },
            false,
        ));
    }
    let mut parents = (0..triangles.len()).collect::<Vec<_>>();
    let mut sizes = vec![1; triangles.len()];
    let mut edges = HashMap::new();
    fn find(parents: &mut [usize], mut i: usize) -> usize {
        while parents[i] != i {
            let parent = parents[i];
            parents[i] = parents[parent];
            i = parent;
        }
        i
    }
    for (id, triangle) in triangles.iter().enumerate() {
        let vertices = triangle
            .0
            .map(|p| [p.x, p.y, p.z].map(|v| if v == 0.0 { 0 } else { v.to_bits() }));
        for i in 0..3 {
            let mut edge = [vertices[i], vertices[(i + 1) % 3]];
            edge.sort_unstable();
            if let Some(&other) = edges.get(&edge) {
                let (mut a, mut b) = (find(&mut parents, id), find(&mut parents, other));
                if a != b {
                    if sizes[a] < sizes[b] {
                        std::mem::swap(&mut a, &mut b);
                    }
                    parents[b] = a;
                    sizes[a] += sizes[b];
                }
            } else {
                edges.insert(edge, id);
            }
        }
    }
    drop(edges);
    let mut components: BTreeMap<_, Vec<_>> = BTreeMap::new();
    for (i, face) in triangles.into_iter().enumerate() {
        components
            .entry(find(&mut parents, i))
            .or_default()
            .push(face);
    }
    let mut result = Cut::default();
    let mut changed = false;
    for triangles in components.into_values() {
        let mesh = Mesh { triangles };
        let count = mesh.triangles.len();
        if mesh
            .triangles
            .iter()
            .any(|t| cutter.bounds.intersects(Bounds::of(&t.0)))
            && let Some(part) = cut_mesh(cutter, &mesh, count, keep_plug)?
        {
            result.remaining.extend(part.remaining);
            result.removed.extend(part.removed);
            changed = true;
        } else {
            result.remaining.extend(mesh.triangles);
        }
    }
    Ok((result, changed))
}

pub(super) fn punch(
    request: &Request,
    mesh: &Mesh,
    lattice: Option<Mesh>,
    output: &Path,
) -> Result<bool> {
    if request.inward.length_squared() < EPS * EPS {
        return Err(invalid("The hole has no axis"));
    }
    let cutter = Cutter::new(request);
    let shell = cut_mesh(&cutter, mesh, request.exterior, request.keep_plug)?;
    let (infill, infill_changed) = lattice
        .map(|lattice| cut_lattice(&cutter, lattice, request.keep_plug))
        .transpose()?
        .unwrap_or_default();
    if shell.is_none() && !infill_changed {
        return Err(invalid(
            "The hole does not intersect the model at this depth and diameter",
        ));
    }
    let shell = shell.unwrap_or_else(|| Cut {
        remaining: mesh.triangles.clone(),
        unchanged: (0..mesh.triangles.len() as u32)
            .map(|id| (id, id))
            .collect(),
        inner: (request.exterior as u32..mesh.triangles.len() as u32).collect(),
        ..Cut::default()
    });
    if shell.remaining.is_empty() {
        return Err(invalid("Punching removed the entire model"));
    }
    if shell.remaining.len() + infill.remaining.len() > 4_000_000 {
        return Err(invalid("Edited mesh exceeds four million triangles"));
    }
    let mut inner = BufWriter::new(File::create(output.join("inner.bin"))?);
    for id in shell.inner {
        inner.write_all(&id.to_le_bytes())?;
    }
    inner.flush()?;
    let mut unchanged = BufWriter::new(File::create(output.join("unchanged.bin"))?);
    for (id, source) in shell.unchanged {
        unchanged.write_all(&id.to_le_bytes())?;
        unchanged.write_all(&source.to_le_bytes())?;
    }
    unchanged.flush()?;
    write_mesh(&output.join("result.bin"), &shell.remaining)?;
    write_mesh(&output.join("extra.bin"), &shell.removed)?;
    if infill_changed {
        write_mesh(&output.join("lattice.bin"), &infill.remaining)?;
        write_mesh(&output.join("plug-lattice.bin"), &infill.removed)?;
    }
    Ok(true)
}
