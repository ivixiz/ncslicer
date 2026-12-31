//! Display meshes for indexed Workshop geometry.

use std::collections::HashMap;

use smallvec::SmallVec;

use super::{mesh::{Triangle, Vec3}, workshop::{ReferenceMesh, indexed_triangles}};

const SHARP_EDGE_COS: f64 = 0.766_044_443_119; // 40 degrees
const FACE_ROTATION_COS: f64 = 0.994_521_895_368; // 6 degrees
const REMOVED_FACE: [u32; 3] = [u32::MAX; 3];
type FaceList = SmallVec<[u32; 8]>;
pub(super) type DisplayMesh = (ReferenceMesh, Vec<[Vec3; 3]>);

#[derive(Clone, Copy)]
pub(super) struct DisplayDetail {
    divisions: f64,
    normal_match_cos: f64,
    shading_transition_cos: f64,
}

impl DisplayDetail {
    pub(super) const DISTANT: Self = Self {
        divisions: 22.0,
        normal_match_cos: 0.998_629_534_755,       // 3 degrees
        shading_transition_cos: 0.997_564_050_260, // 4 degrees
    };
    pub(super) const NEAR: Self = Self {
        divisions: 96.0,
        normal_match_cos: 0.999_390_827_019,       // 2 degrees
        shading_transition_cos: 0.998_629_534_755, // 3 degrees
    };
}

fn point([x, y, z]: [f32; 3]) -> Vec3 {
    Vec3 {
        x: x.into(),
        y: y.into(),
        z: z.into(),
    }
}

fn dot(a: Vec3, b: Vec3) -> f64 {
    a.x * b.x + a.y * b.y + a.z * b.z
}

fn unit(v: Vec3) -> Vec3 {
    let length = v.length_squared().sqrt();
    if length > 0.0 {
        Vec3 {
            x: v.x / length,
            y: v.y / length,
            z: v.z / length,
        }
    } else {
        Vec3::default()
    }
}

fn face_normal(points: &[Vec3], face: [u32; 3]) -> Vec3 {
    let [a, b, c] = face.map(|v| points[v as usize]);
    (b - a).cross(c - a)
}

fn face_edges([a, b, c]: [u32; 3]) -> [[u32; 2]; 3] {
    [[a, b], [b, c], [c, a]].map(|[a, b]| [a.min(b), a.max(b)])
}

struct EdgeIncidence {
    first: u32,
    second: Option<u32>,
    non_manifold: bool,
}

impl EdgeIncidence {
    fn smooth_neighbour(&self, normals: &[Vec3]) -> Option<u32> {
        self.second.filter(|&second| {
            !self.non_manifold
                && dot(normals[self.first as usize], normals[second as usize]) >= SHARP_EDGE_COS
        })
    }
}

fn edge_incidence(faces: &[[u32; 3]]) -> HashMap<[u32; 2], EdgeIncidence> {
    let mut edges = HashMap::with_capacity(faces.len() * 3 / 2);
    for (id, &face) in faces.iter().enumerate() {
        for edge in face_edges(face) {
            edges
                .entry(edge)
                .and_modify(|incidence: &mut EdgeIncidence| {
                    if incidence.second.is_none() {
                        incidence.second = Some(id as u32);
                    } else {
                        incidence.non_manifold = true;
                    }
                })
                .or_insert(EdgeIncidence {
                    first: id as u32,
                    second: None,
                    non_manifold: false,
                });
        }
    }
    edges
}

#[derive(Clone, Copy)]
struct ClusterBounds {
    min: Vec3,
    max: Vec3,
}

impl ClusterBounds {
    fn merge(self, rhs: Self) -> Self {
        Self {
            min: self.min.min(rhs.min),
            max: self.max.max(rhs.max),
        }
    }

    fn fits(self, p: Vec3, error_sq: f64) -> bool {
        let a = self.min - p;
        let b = self.max - p;
        a.x.abs().max(b.x.abs()).powi(2)
            + a.y.abs().max(b.y.abs()).powi(2)
            + a.z.abs().max(b.z.abs()).powi(2)
            <= error_sq
    }
}

struct Simplifier {
    points: Vec<Vec3>,
    faces: Vec<[u32; 3]>,
    face_normals: Vec<Vec3>,
    vertex_normals: Vec<Vec3>,
    normal_error_sq: f64,
    incident: Vec<FaceList>,
    locked: Vec<bool>,
    position_clusters: Vec<ClusterBounds>,
    normal_clusters: Vec<ClusterBounds>,
}

impl Simplifier {
    fn new(mesh: &ReferenceMesh, corner_normals: &[[Vec3; 3]], detail: DisplayDetail) -> Self {
        let points: Vec<_> = mesh.vertices.iter().copied().map(point).collect();
        let normals: Vec<_> = mesh
            .faces
            .iter()
            .map(|&face| unit(face_normal(&points, face)))
            .collect();
        let mut locked = vec![false; points.len()];
        for ([a, b], faces) in edge_incidence(&mesh.faces) {
            if faces.smooth_neighbour(&normals).is_none() {
                locked[a as usize] = true;
                locked[b as usize] = true;
            }
        }
        let mut incident = vec![FaceList::new(); points.len()];
        let mut vertex_normals = vec![Vec3::default(); points.len()];
        for (id, (&face, &[a, b, c])) in mesh.faces.iter().zip(corner_normals).enumerate() {
            // Keep the narrow triangles carrying a shading transition. If
            // decimation stretches them into the flat panel, interpolated
            // rim normals appear as triangular stripes around an engraving.
            let shading_transition =
                dot(a, b).min(dot(b, c)).min(dot(c, a)) < detail.shading_transition_cos;
            for (v, normal) in face.into_iter().zip([a, b, c]) {
                let v = v as usize;
                if incident[v].is_empty() {
                    vertex_normals[v] = normal;
                }
                locked[v] |= shading_transition || dot(vertex_normals[v], normal) < 1.0 - 1.0e-10;
                incident[v].push(id as u32);
            }
        }
        let bounds = |values: &[Vec3]| {
            values
                .iter()
                .map(|&p| ClusterBounds { min: p, max: p })
                .collect()
        };
        let position_clusters = bounds(&points);
        let normal_clusters = bounds(&vertex_normals);
        Self {
            points,
            faces: mesh.faces.clone(),
            face_normals: normals,
            vertex_normals,
            normal_error_sq: 2.0 * (1.0 - detail.normal_match_cos),
            incident,
            locked,
            position_clusters,
            normal_clusters,
        }
    }

    fn collapse(&mut self, keep: u32, remove: u32, error_sq: f64) -> bool {
        let (k, r) = (keep as usize, remove as usize);
        if self.locked[k]
            || self.locked[r]
            || self.incident[k].is_empty()
            || self.incident[r].is_empty()
        {
            return false;
        }
        let bounds = self.position_clusters[k].merge(self.position_clusters[r]);
        if !bounds.fits(self.points[k], error_sq) {
            return false;
        }
        // Bound the normals of all source vertices represented by the survivor.
        // Comparing just the endpoints would let repeated collapses accumulate
        // a visible shading error across a long strip.
        let normal_bounds = self.normal_clusters[k].merge(self.normal_clusters[r]);
        if !normal_bounds.fits(self.vertex_normals[k], self.normal_error_sq) {
            return false;
        }

        let mut opposing = SmallVec::<[u32; 2]>::new();
        let mut neighbours = SmallVec::<[u32; 12]>::new();
        for &id in &self.incident[r] {
            let original = self.faces[id as usize];
            if original == REMOVED_FACE {
                continue;
            }
            if original.contains(&keep) {
                opposing.extend(original.into_iter().filter(|&v| v != remove && v != keep));
                continue;
            }
            let face = original.map(|v| if v == remove { keep } else { v });
            let normal = unit(face_normal(&self.points, face));
            if dot(normal, self.face_normals[id as usize]) < FACE_ROTATION_COS {
                return false;
            }
            for v in original {
                if v != remove && !neighbours.contains(&v) {
                    neighbours.push(v);
                }
            }
        }
        if opposing.len() != 2 || opposing[0] == opposing[1] {
            return false;
        }

        // The edge's endpoints can share only their two opposite neighbours.
        // Extra neighbours would glue different parts of the surface together.
        for &id in &self.incident[k] {
            let face = self.faces[id as usize];
            if face == REMOVED_FACE || face.contains(&remove) {
                continue;
            }
            if face
                .iter()
                .any(|v| neighbours.contains(v) && !opposing.contains(v))
            {
                return false;
            }
            if opposing.iter().all(|v| face.contains(v))
                && self.incident[r].iter().any(|&other| {
                    let face = self.faces[other as usize];
                    opposing.iter().all(|v| face.contains(v))
                })
            {
                return false;
            }
        }

        for id in std::mem::take(&mut self.incident[r]) {
            let face = &mut self.faces[id as usize];
            if *face == REMOVED_FACE {
                continue;
            }
            if face.contains(&keep) {
                *face = REMOVED_FACE;
            } else {
                for v in face {
                    if *v == remove {
                        *v = keep;
                    }
                }
                self.incident[k].push(id);
            }
        }
        self.position_clusters[k] = bounds;
        self.normal_clusters[k] = normal_bounds;
        true
    }
}

pub(super) fn simplify(
    mesh: &ReferenceMesh,
    corner_normals: &[[Vec3; 3]],
    detail: DisplayDetail,
) -> Option<DisplayMesh> {
    if mesh.faces.len() <= 2048 {
        return None;
    }
    let origin = point(*mesh.vertices.first()?);
    let (min, max) = mesh
        .vertices
        .iter()
        .copied()
        .map(point)
        .fold((origin, origin), |(min, max), p| (min.min(p), max.max(p)));
    let extent = max - min;
    let error = extent.x.max(extent.y).max(extent.z) / detail.divisions;
    if error <= 0.0 {
        return None;
    }
    let mut simplifier = Simplifier::new(mesh, corner_normals, detail);
    let limit = error * error;
    for _ in 0..4 {
        let mut candidates = Vec::new();
        for &[a, b, c] in &simplifier.faces {
            if a == u32::MAX {
                continue;
            }
            for [a, b] in [[a, b], [b, c], [c, a]] {
                if a >= b || simplifier.locked[a as usize] || simplifier.locked[b as usize] {
                    continue;
                }
                let length = (simplifier.points[a as usize] - simplifier.points[b as usize])
                    .length_squared();
                if length <= limit {
                    candidates.push((length, a, b));
                }
            }
        }
        candidates.sort_unstable_by(|a, b| {
            a.0.total_cmp(&b.0)
                .then_with(|| (a.1, a.2).cmp(&(b.1, b.2)))
        });
        let mut changed = false;
        for (_, a, b) in candidates {
            changed |= simplifier.collapse(a, b, limit) || simplifier.collapse(b, a, limit);
        }
        if !changed {
            break;
        }
        for list in &mut simplifier.incident {
            list.retain(|id| simplifier.faces[*id as usize] != REMOVED_FACE);
        }
    }
    let mut faces = Vec::new();
    let mut normals = Vec::new();
    for (id, face) in simplifier.faces.into_iter().enumerate() {
        if face == REMOVED_FACE {
            continue;
        }
        faces.push(face);
        normals.push(std::array::from_fn(|corner| {
            let vertex = face[corner];
            if vertex == mesh.faces[id][corner] {
                corner_normals[id][corner]
            } else {
                simplifier.vertex_normals[vertex as usize]
            }
        }));
    }
    (faces.len() < mesh.faces.len() && !faces.is_empty()).then(|| {
        (
            ReferenceMesh {
                id: mesh.id,
                vertices: mesh.vertices.clone(),
                faces,
            },
            normals,
        )
    })
}

/// Average corner normals only along manifold edges having a smooth angle.
/// A sharp rim has independent normal fans on its two sides.
pub(super) fn corner_normals(mesh: &ReferenceMesh) -> Vec<[Vec3; 3]> {
    indexed_corner_normals(&mesh.vertices, &mesh.faces)
}

pub(super) fn triangle_corner_normals(triangles: &[Triangle]) -> Vec<[Vec3; 3]> {
    let (vertices, faces) = indexed_triangles(triangles);
    indexed_corner_normals(&vertices, &faces)
}

fn indexed_corner_normals(
    vertices: &[[f32; 3]],
    faces: &[[u32; 3]],
) -> Vec<[Vec3; 3]> {
    fn root(parents: &mut [usize], mut i: usize) -> usize {
        while parents[i] != i {
            parents[i] = parents[parents[i]];
            i = parents[i];
        }
        i
    }
    let points: Vec<_> = vertices.iter().copied().map(point).collect();
    let normals: Vec<_> = faces.iter().map(|&face| unit(face_normal(&points, face))).collect();
    let mut parents: Vec<_> = (0..faces.len() * 3).collect();
    let corner =
        |f: u32, v| f as usize * 3 + faces[f as usize].iter().position(|&i| i == v).unwrap();
    let edges = edge_incidence(faces);
    for (&edge, incidence) in &edges {
        if let Some(second) = incidence.smooth_neighbour(&normals) {
            for v in edge {
                let i = root(&mut parents, corner(incidence.first, v));
                let j = root(&mut parents, corner(second, v));
                parents[i.max(j)] = i.min(j);
            }
        }
    }
    let mut totals = vec![Vec3::default(); parents.len()];
    for (i, face) in faces.iter().enumerate() {
        let vertices = face.map(|v| points[v as usize]);
        let normal = normals[i];
        for j in 0..3 {
            let a = vertices[(j + 1) % 3] - vertices[j];
            let b = vertices[(j + 2) % 3] - vertices[j];
            let angle = a.cross(b).length_squared().sqrt().atan2(dot(a, b));
            let total = &mut totals[root(&mut parents, i * 3 + j)];
            total.x += normal.x * angle;
            total.y += normal.y * angle;
            total.z += normal.z * angle;
        }
    }
    normals
        .iter()
        .enumerate()
        .map(|(i, &face_normal)| {
            std::array::from_fn(|j| {
                let sum = totals[root(&mut parents, i * 3 + j)];
                if sum.length_squared() > 0.0 {
                    unit(sum)
                } else if face_normal.length_squared() > 0.0 {
                    face_normal
                } else {
                    Vec3 {
                        x: 0.0,
                        y: 0.0,
                        z: 1.0,
                    }
                }
            })
        })
        .collect()
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn simplification_keeps_parallel_sheets_and_their_boundaries_separate() {
        let side = 33_u32;
        let mut mesh = ReferenceMesh {
            id: 0,
            vertices: Vec::new(),
            faces: Vec::new(),
        };
        for z in [0.0, 0.001] {
            let offset = mesh.vertices.len() as u32;
            for y in 0..side {
                for x in 0..side {
                    mesh.vertices.push([x as f32 / 32.0, y as f32 / 32.0, z]);
                    if x + 1 < side && y + 1 < side {
                        let a = offset + y * side + x;
                        mesh.faces
                            .extend([[a, a + 1, a + side], [a + 1, a + side + 1, a + side]]);
                    }
                }
            }
        }
        let boundary = |mesh: &ReferenceMesh| {
            edge_incidence(&mesh.faces)
                .into_iter()
                .filter_map(|(edge, faces)| faces.second.is_none().then_some(edge))
                .collect::<std::collections::BTreeSet<_>>()
        };
        let detail = DisplayDetail {
            divisions: 8.0,
            ..DisplayDetail::DISTANT
        };
        let (lod, _) = simplify(&mesh, &corner_normals(&mesh), detail).unwrap();
        assert!(lod.faces.len() < mesh.faces.len() / 2);
        assert_eq!(boundary(&lod), boundary(&mesh));
        assert!(lod.faces.iter().all(|face| {
            let z = lod.vertices[face[0] as usize][2];
            face.iter().all(|&v| lod.vertices[v as usize][2] == z)
        }));
    }

    #[test]
    fn simplification_preserves_the_shading_transition_at_a_recess() {
        let side = 41_u32;
        let groove = 20;
        let mut mesh = ReferenceMesh {
            id: 0,
            vertices: Vec::new(),
            faces: Vec::new(),
        };
        for y in 0..side {
            for x in 0..side {
                let z = if y == groove { -0.01 } else { 0.0 };
                mesh.vertices.push([x as f32 / 40.0, y as f32 / 40.0, z]);
                if x + 1 < side && y + 1 < side {
                    let a = y * side + x;
                    mesh.faces
                        .extend([[a, a + 1, a + side], [a + 1, a + side + 1, a + side]]);
                }
            }
        }
        let original_normals = corner_normals(&mesh);
        for detail in [DisplayDetail::DISTANT, DisplayDetail::NEAR] {
            let detail = DisplayDetail {
                divisions: 8.0,
                ..detail
            };
            let (lod, normals) = simplify(&mesh, &original_normals, detail).unwrap();
            let lod: HashMap<_, _> = lod.faces.into_iter().zip(normals).collect();
            assert!(lod.len() < mesh.faces.len() / 2);
            for (face, expected) in mesh.faces.iter().zip(&original_normals) {
                if face.iter().any(|v| v / side == groove) {
                    assert_eq!(lod.get(face), Some(expected), "recess face {face:?}");
                }
            }
        }
    }

    #[test]
    fn normals_smooth_the_bend_without_rounding_a_sharp_crease() {
        let mesh = ReferenceMesh {
            id: 0,
            vertices: vec![
                [0.0, 0.0, 0.0],
                [1.0, 0.0, 0.0],
                [0.0, 1.0, 0.0],
                [0.0, -1.0, 0.25],
                [0.0, 0.0, 1.0],
            ],
            faces: vec![[0, 1, 2], [1, 0, 3], [2, 0, 4]],
        };
        let n = corner_normals(&mesh);
        assert_eq!(n[0][0], n[1][1]);
        assert!(n[0][0].y > 0.05);
        assert!(n[2][1].x < -0.99 && n[2][1].z.abs() < 1e-8);
    }
}
