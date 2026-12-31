//! Contact sampling on downward Workshop faces (TreeSupportLib 4.2.1).
use super::{
    CandidateContact, ContactBoundary, ContactKind, GridKey, HashMap, Mesh, SupportConfig,
    SupportPoint, Triangle, Vec3, WorkshopSupportConfig, add_scaled, boundary_vertex_key, distance,
    dot, effective_tip_length, normalize, segment_triangle_distance_squared, triangle_normal,
};
use crate::slicer::{live, spatial::TriangleIndex};

pub(super) const PITCH_TOLERANCE: f64 = 0.95;
pub(super) const MERGE_RADIUS_MM: f64 = 0.2;

/// Island analysis sees a slice through the first layer. If that slice
/// coincides with a welded minimum, keep its mandatory status and use the
/// original vertex and its normal instead of a single incident facet.
pub(super) fn align_island_minima(
    islands: &mut [CandidateContact],
    samples: &[CandidateContact],
    tolerance: f64,
    layer_height: f64,
) {
    if tolerance <= 0.0 || islands.is_empty() {
        return;
    }
    let cell = |v: f64| (v / tolerance).floor() as i64;
    let mut minima = HashMap::<_, Vec<_>>::new();
    for candidate in samples
        .iter()
        .filter(|s| s.kind == ContactKind::LowestVertex)
    {
        let [x, y, _] = candidate.point.contact_mm;
        minima
            .entry(GridKey(cell(x), cell(y)))
            .or_default()
            .push(candidate);
    }
    for island in islands
        .iter_mut()
        .filter(|s| s.mandatory && s.kind == ContactKind::LowestFace)
    {
        let [x, y, z] = island.point.contact_mm;
        let mut nearest = f64::INFINITY;
        for i in cell(x) - 1..=cell(x) + 1 {
            for j in cell(y) - 1..=cell(y) + 1 {
                for v in minima.get(&GridKey(i, j)).into_iter().flatten() {
                    let [vx, vy, vz] = v.point.contact_mm;
                    let xy = (vx - x).powi(2) + (vy - y).powi(2);
                    let distance = xy + (vz - z).powi(2);
                    if xy <= tolerance * tolerance
                        && (vz - z).abs() <= layer_height
                        && distance < nearest
                    {
                        nearest = distance;
                        island.point.contact_mm = v.point.contact_mm;
                        island.surface_normal = v.surface_normal;
                        island.kind = ContactKind::LowestVertex;
                    }
                }
            }
        }
    }
}

pub(super) fn sample_pitch(workshop: &WorkshopSupportConfig) -> f64 {
    workshop
        .lowest_anchor_distance_mm
        .min(workshop.anchor_distance_mm)
        .max(0.6)
        / 3.0
}

fn between(a: Vec3, b: Vec3, step: f64) -> impl Iterator<Item = Vec3> {
    let length = f64::from(distance(a, b) as f32);
    let divisions = (length / f64::from(step as f32)).ceil() as usize + 1;
    (1..divisions).map(move |i| add_scaled(a, b - a, i as f64 / divisions as f64))
}

// 0x134440 emits vertices, then half-edges starting at the closing edge.
// Only the first pair of vertices is used to span the triangle interior.
// The outer loop advances by one 0x2c-byte record and stops at 0x2c.
fn face_samples(triangle: Triangle, step: f64) -> impl Iterator<Item = Vec3> {
    let [a, b, c] = triangle.0;
    [a, b, c]
        .into_iter()
        .chain(between(c, a, step))
        .chain(between(a, b, step))
        .chain(between(b, c, step))
        .chain(between(a, b, step).flat_map(move |p| between(c, p, step)))
}

// Query a disk's bounding box in XY and test the actual sphere in XYZ.
// At twice the search radius per bin this touches at most four bins,
// including for points on different levels of a hollow part.
pub(super) struct Neighbours {
    cells: HashMap<GridKey, Vec<Vec3>>,
    width: f64,
}

impl Neighbours {
    pub(super) fn new(radius: f64) -> Self {
        Self {
            cells: HashMap::new(),
            width: 2.0 * radius,
        }
    }

    fn key(&self, x: f64) -> i64 {
        (x / self.width).floor() as i64
    }

    pub(super) fn insert(&mut self, p: Vec3) {
        let key = GridKey(self.key(p.x), self.key(p.y));
        self.cells.entry(key).or_default().push(p);
    }

    pub(super) fn contains_near(&self, p: Vec3, radius: f64) -> bool {
        let r2 = radius * radius;
        for x in self.key(p.x - radius)..=self.key(p.x + radius) {
            for y in self.key(p.y - radius)..=self.key(p.y + radius) {
                if self
                    .cells
                    .get(&GridKey(x, y))
                    .is_some_and(|bin| bin.iter().any(|&q| (q - p).length_squared() < r2))
                {
                    return true;
                }
            }
        }
        false
    }
}

// 0x107740 classifies distances in six bands. The five masks assembled by
// 0x11b090 and checked by 0x107340 admit one more band on each pass. Checking
// the current nearest accepted point gives the same test without a bitset
// per band for every point. A rejected point can be retried on a later pass.
fn select_spaced(mut samples: Vec<(Vec3, Vec3)>, pitch: f64) -> Vec<(Vec3, Vec3)> {
    let mut placed = Neighbours::new(pitch);
    let mut result = Vec::new();
    for scale in [1.0, 0.9, 0.8, 0.7, 0.6] {
        let radius = pitch * scale;
        if live::is_cancelled() {
            return Vec::new();
        }
        samples.retain(|&(point, normal)| {
            if placed.contains_near(point, radius) {
                return true;
            }
            placed.insert(point);
            result.push((point, normal));
            false
        });
    }
    result
}

pub(super) fn area_contacts(
    model: &Mesh,
    config: &SupportConfig,
    boundary: &ContactBoundary,
    workshop: &WorkshopSupportConfig,
) -> Vec<(Vec3, Vec3)> {
    let threshold = -config.overhang_angle_deg.to_radians().cos();
    let minimum_z = effective_tip_length(config);
    let step = sample_pitch(workshop);
    let mut samples = Vec::new();
    let mut merged = Neighbours::new(MERGE_RADIUS_MM);
    for (i, &triangle) in model.triangles.iter().enumerate() {
        if i % 4096 == 0 && live::is_cancelled() {
            return Vec::new();
        }
        let normal = triangle_normal(triangle);
        if normal.z >= threshold {
            continue;
        }
        for (j, point) in face_samples(triangle, step).enumerate() {
            if j % 4096 == 4095 && live::is_cancelled() {
                return Vec::new();
            }
            // 0x145c10 keeps the first sample in a sphere of squared radius
            // 0.04 mm², including shared vertices and subdivided edges.
            if point.z <= minimum_z || merged.contains_near(point, MERGE_RADIUS_MM) {
                continue;
            }
            merged.insert(point);
            if !boundary.within(point, config.contact_offset_mm) {
                samples.push((point, normal));
            }
        }
    }
    drop(merged);
    // 0x1059e0 / 0x1029a0 order the records by descending -normal.z.
    // Preserve input order for equal single-precision normal components.
    samples.sort_by(|(_, a), (_, b)| (a.z as f32).total_cmp(&(b.z as f32)));
    select_spaced(samples, workshop.anchor_distance_mm)
}

// 0x1355d0 calls 0x136e00 with 0.1 mm, independently of anchorDistance.
// That sampler emits the interior fan only for the first edge, then the
// remaining edge points. Each interior row runs from the opposite corner.
fn reinforcement_samples(triangle: Triangle) -> impl Iterator<Item = Vec3> {
    let [a, b, c] = triangle.0;
    [a, b, c]
        .into_iter()
        .chain(between(a, b, 0.1).flat_map(move |p| between(c, p, 0.1).chain([p])))
        .chain(between(b, c, 0.1))
        .chain(between(c, a, 0.1))
}

pub(super) fn reinforce_line(
    surface: &TriangleIndex<'_>,
    start: Vec3,
    end: Vec3,
    workshop: &WorkshopSupportConfig,
    minimum_z: f64,
    line: &[CandidateContact],
) -> Vec<CandidateContact> {
    let pitch = workshop.lowest_anchor_distance_mm;
    let radius = workshop.reinforce_radius_mm;
    let axis = normalize(end - start);
    let length = distance(start, end);
    let mut occupied = Neighbours::new(pitch);
    // 0x1355d0 adds both endpoints before switching the duplicate
    // radius from 0.001 mm to lowestAnchorDistance. The intervening
    // line contacts are generated later (0x111660).
    occupied.insert(start);
    occupied.insert(end);
    let mut anchors = Neighbours::new(pitch);
    for candidate in line {
        let [x, y, z] = candidate.point.contact_mm;
        anchors.insert(Vec3 { x, y, z });
    }

    // 0x12ac80 / 0x1c840 gather faces around both half-edges. Keep the
    // search on the same connected surface, even inside a thin shell.
    let mut faces = Vec::new();
    let mut adjacency = HashMap::<_, Vec<usize>>::new();
    let mut stack = Vec::new();
    let ridge = [boundary_vertex_key(start), boundary_vertex_key(end)];
    let threshold = -workshop.critical_angle_deg.to_radians().cos();
    let inclination = 70.0_f64.to_radians().cos();
    surface.any_hit_indexed(start, end, radius, |index, triangle| {
        let normal = triangle_normal(triangle);
        if normal.z < threshold
            || normal.z >= 0.0
            || dot(normal, axis).abs() > inclination
            || segment_triangle_distance_squared(start, end, triangle) > radius * radius
        {
            return false;
        }
        let keys = triangle.0.map(boundary_vertex_key);
        if ridge.iter().all(|v| keys.contains(v)) {
            stack.push(faces.len());
        }
        for i in 0..3 {
            let (a, b) = (keys[i], keys[(i + 1) % 3]);
            adjacency
                .entry([a.min(b), a.max(b)])
                .or_default()
                .push(faces.len());
        }
        faces.push((triangle, normal, keys, index));
        false
    });
    let mut connected = vec![false; faces.len()];
    while let Some(i) = stack.pop() {
        if std::mem::replace(&mut connected[i], true) {
            continue;
        }
        let keys = faces[i].2;
        for j in 0..3 {
            let (a, b) = (keys[j], keys[(j + 1) % 3]);
            if let Some(neighbours) = adjacency.remove(&[a.min(b), a.max(b)]) {
                stack.extend(neighbours);
            }
        }
    }
    // The DLL traverses the set of face IDs in ascending order. Changing
    // this order changes which neighbours survive the radius test.
    let mut faces = faces
        .into_iter()
        .zip(connected)
        .filter_map(|(face, keep)| keep.then_some(face))
        .collect::<Vec<_>>();
    faces.sort_unstable_by_key(|face| face.3);
    let mut result = Vec::new();
    for (triangle, normal, _, _) in faces {
        for (i, point) in reinforcement_samples(triangle).enumerate() {
            if i % 4096 == 0 && live::is_cancelled() {
                return Vec::new();
            }
            let along = dot(point - start, axis);
            if point.z <= minimum_z
                || along <= 0.0
                || along >= length
                || (point - add_scaled(start, axis, along)).length_squared() >= radius * radius
                || occupied.contains_near(point, pitch)
            {
                continue;
            }
            occupied.insert(point);
            // The later line/vertex conflict pass (0x1325f0) uses
            // DAT_18021f084 = 0.95 and gives the line priority.
            if anchors.contains_near(point, PITCH_TOLERANCE * pitch) {
                continue;
            }
            result.push(CandidateContact {
                point: SupportPoint {
                    contact_mm: [point.x, point.y, point.z],
                    base_z_mm: None,
                    surface_normal: None,
                    profile: None,
                },
                surface_normal: normal,
                automatic: true,
                kind: ContactKind::GroundOnly,
                mandatory: false,
                risk: 1.0,
            });
        }
    }
    result
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::slicer::support::{workshop_lowest_edges, workshop_lowest_vertices};

    fn p(x: f64, y: f64, z: f64) -> Vec3 {
        Vec3 { x, y, z }
    }

    #[test]
    fn mandatory_seed_at_a_vertex_uses_all_incident_unit_normals() {
        let low = p(0., 0., 3.37);
        let ring = [p(0., 2., 4.), p(2., 0., 4.), p(0., -2., 4.), p(-2., 0., 4.)];
        let mesh = Mesh {
            triangles: (0..4)
                .map(|i| Triangle([low, ring[i], ring[(i + 1) % 4]]))
                .collect(),
        };
        let samples = workshop_lowest_vertices(&mesh, &WorkshopSupportConfig::heavy());
        assert_eq!(samples.len(), 1);
        let mut seed = samples[0].clone();
        seed.mandatory = true;
        seed.kind = ContactKind::LowestFace;
        seed.surface_normal = triangle_normal(mesh.triangles[0]);
        seed.point.contact_mm = [0.05, 0., 3.39];
        let mut seeds = [seed.clone(), seed];
        seeds[1].point.contact_mm[2] += 1.;
        align_island_minima(&mut seeds, &samples, 0.1, 0.05);
        assert!(seeds[0].mandatory);
        assert_eq!(seeds[0].point.contact_mm, [0., 0., 3.37]);
        assert_eq!(seeds[0].kind, ContactKind::LowestVertex);
        assert!(distance(seeds[0].surface_normal, p(0., 0., -1.)) < 1e-8);
        assert_eq!(seeds[1].kind, ContactKind::LowestFace);
    }

    #[test]
    fn subdivision_uses_one_interior_fan_and_all_three_edges() {
        let t = Triangle([p(0., 0., 5.), p(0., 1., 5.), p(1., 0., 5.)]);
        let points = face_samples(t, 1.0).collect::<Vec<_>>();
        assert_eq!(points.len(), 9);
        assert_eq!(points[..3], t.0);
        assert_eq!(points[3], p(0.5, 0., 5.));
        assert_eq!(points[4], p(0., 0.5, 5.));
        assert!(distance(points[7], p(2. / 3., 1. / 6., 5.)) < 1e-10);
        assert!(distance(points[8], p(1. / 3., 1. / 3., 5.)) < 1e-10);
        let mut preset = WorkshopSupportConfig::medium();
        assert_eq!(sample_pitch(&preset), 2.0 / 3.0);
        preset.anchor_distance_mm = 1.5;
        assert_eq!(sample_pitch(&preset), 0.5);
        preset.lowest_anchor_distance_mm = 0.1;
        assert!((sample_pitch(&preset) - 0.2).abs() < 1e-10);
    }

    #[test]
    fn boundary_inset_is_horizontal_and_lands_on_the_sloping_face() {
        let config = SupportConfig::medium().with_workshop_parameters();
        let width = config.contact_offset_mm + 0.01;
        let plane = |x, y| p(x, y, 5. + 0.5 * x);
        let [a, b, c, d] = [plane(0., 0.), plane(0., 10.), plane(8., 10.), plane(8., 0.)];
        let mesh = Mesh {
            triangles: vec![Triangle([a, b, c]), Triangle([a, c, d])],
        };
        let boundary = ContactBoundary::new(&mesh, -0.7, 2.);
        let points = boundary.sample(&TriangleIndex::new(&mesh), &config, 2.);
        for side in [width, 8. - width] {
            let mut found = 0;
            for candidate in &points {
                let [x, y, z] = candidate.point.contact_mm;
                if (x - side).abs() < 1e-8 && (2.0..8.0).contains(&y) {
                    assert!((z - plane(x, y).z).abs() < 1e-8);
                    assert_eq!(candidate.kind, ContactKind::Regular);
                    found += 1;
                }
            }
            assert!(found >= 2);
        }
    }

    #[test]
    fn five_spacing_passes_prefer_distant_samples_and_keep_separate_floors() {
        let normal = p(0., 0., -1.);
        let points = [0., 1.81, 2.1, 2.45, 2.7, 3.01].map(|x| (p(x, 0., 5.), normal));
        let selected = select_spaced(points.into(), 3.);
        assert_eq!(selected, vec![points[0], points[5]]);
        for (x, expected) in [(1.799, 1), (1.8, 2), (2.1, 2), (2.4, 2), (2.7, 2), (3., 2)] {
            let at = |z| (p(-0.02, 0., z), normal);
            let across_cell = (p(x - 0.02, 0., 5.), normal);
            let chosen = select_spaced(vec![at(5.), across_cell, at(10.)], 3.);
            assert_eq!(chosen.len(), expected + 1);
            assert!(chosen.contains(&at(10.)));
        }
    }

    fn inclined_ridge(angle: f64) -> Mesh {
        let a = p(0., 0., 5.);
        let b = p(20., 0., 5. + 20. * angle.to_radians().tan());
        // Both outer corners can lie below the upper end of the ridge.
        Mesh {
            triangles: vec![
                Triangle([a, b, p(0., -1.5, 7.)]),
                Triangle([b, a, p(0., 1.5, 7.)]),
            ],
        }
    }

    #[test]
    fn ridge_rises_up_to_ten_degrees_and_uses_the_unscaled_mean_normal() {
        let mut config = SupportConfig::medium().with_workshop_parameters();
        config.workshop.as_mut().unwrap().reinforce_lowest_lines = false;
        let preset = config.workshop.as_ref().unwrap();
        let contacts = |model: &Mesh| {
            let minima = workshop_lowest_vertices(model, preset);
            workshop_lowest_edges(model, &config, preset, &minima)
        };
        let model = inclined_ridge(9.);
        let found = contacts(&model);
        let [a, b, _] = model.triangles[0].0;
        let d = distance(a, b);
        let along = normalize(b - a);
        let first = 1. + (d - 2.) / (((d - 2.) / 0.6).floor() + 1.);
        assert!(found.len() >= 8);
        for (i, c) in found.iter().enumerate() {
            let [x, y, z] = c.point.contact_mm;
            assert_eq!(c.kind, ContactKind::LowestLine);
            assert!(
                distance(
                    p(x, y, z),
                    add_scaled(a, along, first + 4. * (first - 1.) * i as f64)
                ) < 1e-8
            );
            assert!(dot(c.surface_normal, along).abs() < 1e-9);
            assert!(c.surface_normal.length_squared() < 0.5);
        }
        assert!(contacts(&inclined_ridge(10.1)).is_empty());
        let mut valley = inclined_ridge(9.);
        for face in &mut valley.triangles {
            face.0[2].z = 3.;
        }
        assert!(contacts(&valley).is_empty());
        let mut open = inclined_ridge(9.);
        open.triangles.pop();
        assert!(contacts(&open).is_empty());
    }

    #[test]
    fn reinforcement_stays_on_connected_faces_within_the_preset_radius() {
        let mut mesh = inclined_ridge(0.);
        let [a, b, _] = mesh.triangles[0].0;
        let sample = |m: &Mesh| {
            reinforce_line(
                &TriangleIndex::new(m),
                a,
                b,
                &WorkshopSupportConfig::medium(),
                2.,
                &[],
            )
        };
        let points = sample(&mesh);
        assert!(!points.is_empty());
        let detached = Triangle([p(3., 0., 5.5), p(10., 0., 5.5), p(3., -1., 7.)]);
        mesh.triangles.insert(0, detached);
        let more = sample(&mesh);
        assert_eq!(more.len(), points.len());
        for c in more {
            let [x, y, z] = c.point.contact_mm;
            assert!(x > 0. && x < 20.);
            assert!((y.abs() * 2. / 1.5 + 5. - z).abs() < 1e-8);
            assert!(y.hypot(z - 5.) < 2.3);
        }
    }
}
