use std::collections::HashMap;

use rayon::prelude::*;
use smallvec::SmallVec;

use crate::{Error, Result};

use super::mesh::{Mesh, Triangle};

#[derive(Debug, Clone, Copy, Default, PartialEq)]
pub(crate) struct Vec2 {
    pub x: f64,
    pub y: f64,
}

#[derive(Debug, Clone, Copy)]
pub(crate) struct EncodedSegment {
    pub start: Vec2,
    pub end: Vec2,
    pub direction: bool,
}

#[derive(Debug, Clone)]
pub(crate) struct LayerSlice {
    pub index: u32,
    pub z: f64,
    pub contours: Vec<Vec<Vec2>>,
    pub segments: Vec<EncodedSegment>,
    pub signed_twice_area: f64,
    pub bounds: [f64; 4],
}

impl LayerSlice {
    pub fn area(&self) -> f64 {
        self.signed_twice_area.abs() * 0.5
    }

    pub(super) fn scale_to_plate(&mut self, [x, y, z]: [f64; 3]) {
        let scale_point = |point: &mut Vec2| {
            point.x *= x;
            point.y *= y;
        };
        for point in self.contours.iter_mut().flatten() {
            scale_point(point);
        }
        for segment in &mut self.segments {
            scale_point(&mut segment.start);
            scale_point(&mut segment.end);
        }
        for (bound, factor) in self.bounds.iter_mut().zip([x, y, x, y]) {
            *bound *= factor;
        }
        self.z *= z;
        self.signed_twice_area *= x * y;
    }
}

#[cfg(test)]
pub(crate) fn slice_mesh(
    mesh: &Mesh,
    layer_height: f64,
    stitch_tolerance_mm: f64,
    maximum_gap_mm: f64,
) -> Result<Vec<LayerSlice>> {
    slice_mesh_with_orientation(
        mesh,
        layer_height,
        stitch_tolerance_mm,
        maximum_gap_mm,
        ContourOrientation::Nested,
        &[],
        true,
    )
}

pub(super) fn slice_model_contours(
    mesh: &Mesh,
    layer_height: f64,
    stitch_tolerance_mm: f64,
    maximum_gap_mm: f64,
) -> Result<Vec<LayerSlice>> {
    slice_mesh_with_orientation(
        mesh,
        layer_height,
        stitch_tolerance_mm,
        maximum_gap_mm,
        ContourOrientation::Nested,
        &[],
        false,
    )
}

/// Workshop rafts carry oriented walls, including opposing faces on internal
/// seams. Their projections can coincide even when their subdivisions differ.
pub(super) fn slice_support_base_contours(
    mesh: &Mesh,
    layer_height: f64,
    stitch_tolerance_mm: f64,
) -> Result<Vec<LayerSlice>> {
    slice_mesh_with_orientation(
        mesh,
        layer_height,
        stitch_tolerance_mm,
        stitch_tolerance_mm,
        ContourOrientation::MeshWinding,
        &[],
        false,
    )
}

/// Slice the overlapping infill beams and joints independently of the cavity.
pub(super) fn slice_infill_contours(
    mesh: &Mesh,
    layer_height: f64,
    stitch_tolerance_mm: f64,
) -> Result<Vec<LayerSlice>> {
    slice_mesh_with_orientation(
        mesh, layer_height, stitch_tolerance_mm, stitch_tolerance_mm,
        ContourOrientation::PositiveUnion, &[], false,
    )
}

/// Slices generated support primitives as a positive union. Supports are made
/// from overlapping closed cylinders/cones/branches. Treating a contour inside a
/// neighbouring primitive as a model hole creates layer-dependent pinholes at
/// branch joints.
pub(crate) fn slice_support_mesh(
    mesh: &Mesh,
    layer_height: f64,
    stitch_tolerance_mm: f64,
    maximum_gap_mm: f64,
    raft_holes: &[super::support::RaftHole],
) -> Result<Vec<LayerSlice>> {
    slice_mesh_with_orientation(
        mesh,
        layer_height,
        stitch_tolerance_mm,
        maximum_gap_mm,
        ContourOrientation::PositiveUnion,
        raft_holes,
        true,
    )
}

#[derive(Clone, Copy)]
enum ContourOrientation {
    Nested,
    PositiveUnion,
    MeshWinding,
}

fn slice_mesh_with_orientation(
    mesh: &Mesh,
    layer_height: f64,
    stitch_tolerance_mm: f64,
    maximum_gap_mm: f64,
    orientation: ContourOrientation,
    raft_holes: &[super::support::RaftHole],
    encode_segments: bool,
) -> Result<Vec<LayerSlice>> {
    if !layer_height.is_finite() || layer_height <= 0.0 {
        return Err(Error::InvalidModel(
            "layer height must be finite and greater than zero".into(),
        ));
    }
    if !stitch_tolerance_mm.is_finite() || stitch_tolerance_mm <= 0.0 {
        return Err(Error::InvalidModel(
            "contour stitch tolerance must be finite and positive".into(),
        ));
    }
    if !maximum_gap_mm.is_finite() || maximum_gap_mm < stitch_tolerance_mm {
        return Err(Error::InvalidModel(
            "maximum contour gap must be finite and at least the stitch tolerance".into(),
        ));
    }
    let (minimum, maximum) = mesh.bounds();
    if minimum.z < -stitch_tolerance_mm {
        return Err(Error::InvalidModel(format!(
            "model extends below the build plate ({:.6} mm)",
            minimum.z
        )));
    }
    let layer_count = (maximum.z / layer_height).ceil() as usize;
    if layer_count == 0 {
        return Err(Error::InvalidModel(
            "model has zero printable height".into(),
        ));
    }

    let mut bins = vec![Vec::<usize>::new(); layer_count];
    // Use the same offset for binning and intersecting. Otherwise a face whose
    // lowest vertex lands between the nominal and actual plane can be omitted
    // even when its mesh is closed.
    let section_offset = stitch_tolerance_mm * 1.0e-4;
    for (triangle_index, triangle) in mesh.triangles.iter().enumerate() {
        if triangle_index % 4096 == 0 {
            super::live::check_cancelled()?;
        }
        let min_z = triangle
            .0
            .iter()
            .map(|point| point.z)
            .fold(f64::INFINITY, f64::min);
        let max_z = triangle
            .0
            .iter()
            .map(|point| point.z)
            .fold(f64::NEG_INFINITY, f64::max);
        let first_value = (((min_z - section_offset) / layer_height) - 0.5 - 1.0e-9).ceil();
        let last_value = (((max_z - section_offset) / layer_height) - 0.5 + 1.0e-9).floor();
        if last_value < 0.0 || first_value >= layer_count as f64 {
            continue;
        }
        let first = first_value.max(0.0) as usize;
        let last = last_value.min((layer_count - 1) as f64) as usize;
        if first <= last {
            for bin in &mut bins[first..=last] {
                bin.push(triangle_index);
            }
        }
    }

    let cancelled = super::live::cancellation_probe();
    let directed = !matches!(orientation, ContourOrientation::Nested);
    let directed_tolerance = stitch_tolerance_mm.min(0.000025);
    super::parallel::install(|| {
        bins.into_par_iter()
            .enumerate()
            .map(|(index, candidates)| {
                cancelled()?;
                let z = (index as f64 + 0.5) * layer_height;
                // A mathematical section exactly through a mesh vertex or a
                // coplanar triangle edge is ambiguous and can omit one incident
                // segment. Select the infinitesimally higher side consistently;
                // this is several orders below an LCD pixel and does not relax
                // contour validation.
                let section_z = z + section_offset;
                let raw_segments = candidates
                    .into_iter()
                    .filter_map(|triangle| {
                        intersect_triangle(mesh.triangles[triangle], section_z, directed)
                    })
                    .collect::<Vec<_>>();
                let mut contours = match orientation {
                    ContourOrientation::Nested => {
                        stitch_segments(&raw_segments, stitch_tolerance_mm, maximum_gap_mm)
                    }
                    ContourOrientation::PositiveUnion => {
                        // Nearby branch and joint edges can weld to the same
                        // endpoints. The directed walk preserves both solids
                        // and avoids cancelling their boundary by parity.
                        stitch_directed_segments(&raw_segments, directed_tolerance).or_else(|_| {
                            // Imported supports can have gaps or mixed face
                            // directions. Keep the repair path for those meshes.
                            stitch_segments(&raw_segments, stitch_tolerance_mm, maximum_gap_mm)
                        })
                    }
                    ContourOrientation::MeshWinding => {
                        // The indexed raft mesh was already welded on import.
                        stitch_directed_segments(&raw_segments, directed_tolerance)
                    }
                }
                .map_err(|message| {
                    Error::InvalidModel(format!("layer {index} at z={z:.6} mm: {message}"))
                })?;
                match orientation {
                    ContourOrientation::Nested => orient_contours(&mut contours),
                    ContourOrientation::PositiveUnion => orient_positive(&mut contours),
                    ContourOrientation::MeshWinding => {
                        // A reflected base reverses all of its walls together.
                        if contours
                            .iter()
                            .map(|contour| twice_area(contour))
                            .sum::<f64>()
                            < 0.0
                        {
                            for contour in &mut contours {
                                contour.reverse();
                            }
                        }
                    }
                }
                if !contours.is_empty() {
                    contours.extend(
                        raft_holes
                            .iter()
                            .filter(|hole| section_z < hole.height)
                            .map(|hole| hole.contour.clone()),
                    );
                }
                Ok(section_layer(index as u32, z, contours, encode_segments))
            })
            .collect()
    })?
}

/// Concatenate already oriented contours and sort their encoded edges once.
/// The input order is preserved, including ties in segment sort keys.
pub(super) fn combine_layers(
    streams: impl IntoIterator<Item = Vec<LayerSlice>>,
    layer_height: f64,
) -> Result<Vec<LayerSlice>> {
    let mut layers = Vec::<Vec<Vec<Vec2>>>::new();
    for stream in streams {
        super::live::check_cancelled()?;
        if stream.len() > layers.len() {
            layers.resize_with(stream.len(), Vec::new);
        }
        for (layer, contours) in stream.into_iter().zip(&mut layers) {
            contours.extend(layer.contours);
        }
    }
    let cancelled = super::live::cancellation_probe();
    super::parallel::install(|| {
        layers
            .into_par_iter()
            .enumerate()
            .map(|(index, contours)| {
                cancelled()?;
                Ok(prepare_layer(
                    index as u32,
                    (index as f64 + 0.5) * layer_height,
                    contours,
                ))
            })
            .collect()
    })?
}

/// Combines independently oriented model/support contours. Keeping the two
/// winding classifications separate prevents a support inside the model's XY
/// projection from being mistaken for a hole.
pub(crate) fn merge_layers(
    model: Vec<LayerSlice>,
    supports: Vec<LayerSlice>,
    layer_height: f64,
) -> Result<Vec<LayerSlice>> {
    let count = model.len().max(supports.len());
    if model.is_empty() {
        return Ok(supports);
    }
    if supports.is_empty() {
        return Ok(model);
    }
    let mut model = model.into_iter();
    let mut supports = supports.into_iter();
    // Move polygon storage instead of retaining two complete copies of the
    // layer stream during merging. The encoded segments are rebuilt in place.
    let pairs = (0..count)
        .map(|i| (i, model.next(), supports.next()))
        .collect::<Vec<_>>();
    let cancelled = super::live::cancellation_probe();
    super::parallel::install(|| {
        pairs
            .into_par_iter()
            .map(|(index, model, support)| {
                cancelled()?;
                Ok(match (model, support) {
                    (Some(mut model), Some(support)) => {
                        model.contours.extend(support.contours);
                        drop(model.segments);
                        drop(support.segments);
                        prepare_layer(
                            index as u32,
                            (index as f64 + 0.5) * layer_height,
                            model.contours,
                        )
                    }
                    (Some(layer), None) | (None, Some(layer)) => layer,
                    (None, None) => unreachable!("layer count is the maximum input length"),
                })
            })
            .collect()
    })?
}

fn intersect_triangle(triangle: Triangle, z: f64, directed: bool) -> Option<[Vec2; 2]> {
    // A plane intersects a triangle in at most two unique edge crossings.
    // Keep the original arithmetic/order without a heap allocation per test.
    let mut intersections = [Vec2::default(); 2];
    let mut count = 0;
    for edge in [[0, 1], [1, 2], [2, 0]] {
        let first = triangle.0[edge[0]];
        let second = triangle.0[edge[1]];
        let first_delta = first.z - z;
        let second_delta = second.z - z;
        if !((first_delta <= 0.0 && second_delta > 0.0)
            || (second_delta <= 0.0 && first_delta > 0.0))
        {
            continue;
        }
        // Both incident faces must evaluate their shared edge identically,
        // even when their winding traverses the edge in opposite directions.
        let (first, second) = if first.z < second.z {
            (first, second)
        } else {
            (second, first)
        };
        let ratio = (z - first.z) / (second.z - first.z);
        let point = Vec2 {
            x: first.x + (second.x - first.x) * ratio,
            y: first.y + (second.y - first.y) * ratio,
        };
        // A section follows the downward crossing towards the upward crossing
        // of the ordered face. An outward wall then bounds a CCW solid.
        let index = if directed {
            usize::from(first_delta <= 0.0)
        } else {
            count
        };
        intersections[index] = point;
        count += 1;
    }
    // A tiny segment can join two longer segments. Keep it in the graph and
    // let shared-node welding collapse it consistently with its neighbours.
    (count == 2).then_some(intersections)
}

#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
struct GridCell(i64, i64);

impl GridCell {
    fn new(point: Vec2, tolerance: f64) -> Self {
        Self(
            (point.x / tolerance).floor() as i64,
            (point.y / tolerance).floor() as i64,
        )
    }
}

fn weld_segment_endpoints(segments: &[[Vec2; 2]], tolerance: f64) -> (Vec<Vec2>, Vec<[usize; 2]>) {
    let tolerance_squared = tolerance * tolerance;
    let mut nodes = Vec::<Vec2>::with_capacity(segments.len());
    let mut cells = HashMap::<GridCell, SmallVec<[usize; 2]>>::with_capacity(segments.len());
    let mut welded_points = HashMap::new();
    let mut endpoint_nodes = Vec::<[usize; 2]>::with_capacity(segments.len());
    for segment in segments {
        let mut endpoints = [0_usize; 2];
        for (endpoint_index, point) in segment.iter().copied().enumerate() {
            let key =
                [point.x, point.y].map(|value| if value == 0.0 { 0 } else { value.to_bits() });
            if let Some(&node) = welded_points.get(&key) {
                endpoints[endpoint_index] = node;
                continue;
            }
            let cell = GridCell::new(point, tolerance);
            let mut nearest = None::<(usize, f64)>;
            for x_offset in -1..=1 {
                for y_offset in -1..=1 {
                    let neighbour = GridCell(cell.0 + x_offset, cell.1 + y_offset);
                    for node in cells.get(&neighbour).into_iter().flatten().copied() {
                        let distance = distance_squared(nodes[node], point);
                        if distance <= tolerance_squared
                            && nearest.is_none_or(|(_, best)| distance < best)
                        {
                            nearest = Some((node, distance));
                        }
                    }
                }
            }
            endpoints[endpoint_index] = if let Some((node, distance)) = nearest {
                // A later node can be closer to this point than the current
                // representative. Its other incident edge must still use the
                // same node or an originally closed contour becomes open.
                if distance != 0.0 {
                    welded_points.insert(key, node);
                }
                node
            } else {
                let node = nodes.len();
                nodes.push(point);
                cells.entry(cell).or_default().push(node);
                node
            };
        }
        endpoint_nodes.push(endpoints);
    }
    (nodes, endpoint_nodes)
}

pub(super) fn stitch_directed_segments(
    segments: &[[Vec2; 2]],
    tolerance: f64,
) -> std::result::Result<Vec<Vec<Vec2>>, String> {
    let (nodes, edges) = weld_segment_endpoints(segments, tolerance);
    let mut outgoing = vec![SmallVec::<[usize; 2]>::new(); nodes.len()];
    let mut balance = vec![0_isize; nodes.len()];
    for [start, end] in edges {
        if start != end {
            outgoing[start].push(end);
            balance[start] += 1;
            balance[end] -= 1;
        }
    }
    if let Some(index) = balance.iter().position(|value| *value != 0) {
        let point = nodes[index];
        return Err(format!(
            "open directed support contour near ({:.6}, {:.6})",
            point.x, point.y
        ));
    }

    let mut contours = Vec::new();
    for start in 0..nodes.len() {
        while let Some(mut current) = outgoing[start].pop() {
            let mut contour = vec![nodes[start]];
            while current != start {
                contour.push(nodes[current]);
                // Each node has as many incoming as outgoing edges, so the
                // walk can only finish at its starting node.
                current = outgoing[current].pop().unwrap();
            }
            if contour.len() >= 3 {
                contours.push(contour);
            }
        }
    }
    Ok(contours)
}

fn stitch_segments(
    segments: &[[Vec2; 2]],
    tolerance: f64,
    maximum_gap: f64,
) -> std::result::Result<Vec<Vec<Vec2>>, String> {
    let tolerance_squared = tolerance * tolerance;
    let (mut nodes, mut endpoint_nodes) = weld_segment_endpoints(segments, tolerance);

    // CAD faces can be tessellated independently even when they share the
    // same topological edge. If the first resolution-sized clustering leaves
    // nearby odd-degree endpoint pairs within the caller's source-aware limit,
    // merge that pair explicitly. Larger holes remain fatal errors.
    let mut edges = parity_edges(&endpoint_nodes);
    if heal_odd_nodes(&mut nodes, &mut endpoint_nodes, &edges, maximum_gap) {
        edges = parity_edges(&endpoint_nodes);
    }
    let mut adjacency = vec![SmallVec::<[usize; 2]>::new(); nodes.len()];
    for (edge, [first, second]) in edges.iter().copied().enumerate() {
        adjacency[first].push(edge);
        adjacency[second].push(edge);
    }
    let odd_nodes = adjacency
        .iter()
        .enumerate()
        .filter_map(|(node, adjacent)| (adjacent.len() % 2 != 0).then_some(node))
        .collect::<Vec<_>>();
    if let Some(&node) = odd_nodes.first() {
        let nearest = odd_nodes
            .iter()
            .copied()
            .filter(|candidate| *candidate != node)
            .map(|candidate| {
                (
                    candidate,
                    distance_squared(nodes[node], nodes[candidate]).sqrt(),
                )
            })
            .min_by(|left, right| left.1.total_cmp(&right.1));
        let nearest_text = nearest.map_or_else(
            || "no other odd endpoint".to_owned(),
            |(candidate, distance)| {
                format!(
                    "nearest odd endpoint ({:.6}, {:.6}) is {:.6} mm away",
                    nodes[candidate].x, nodes[candidate].y, distance
                )
            },
        );
        return Err(format!(
            "open/non-manifold contour near ({:.6}, {:.6}); {} odd nodes, node degree {} after {:.6} mm welding; {}",
            nodes[node].x,
            nodes[node].y,
            odd_nodes.len(),
            adjacency[node].len(),
            tolerance,
            nearest_text
        ));
    }

    let mut used = vec![false; edges.len()];
    let mut contours = Vec::new();
    for first_edge in 0..edges.len() {
        if used[first_edge] {
            continue;
        }
        used[first_edge] = true;
        let start = edges[first_edge][0];
        let mut previous = start;
        let mut current = edges[first_edge][1];
        let mut contour = vec![nodes[start]];
        while current != start {
            contour.push(nodes[current]);
            let incoming = Vec2 {
                x: nodes[current].x - nodes[previous].x,
                y: nodes[current].y - nodes[previous].y,
            };
            let next_edge = adjacency[current]
                .iter()
                .copied()
                .filter(|edge| !used[*edge])
                .max_by(|left, right| {
                    continuation_score(incoming, current, edges[*left], &nodes).total_cmp(
                        &continuation_score(incoming, current, edges[*right], &nodes),
                    )
                })
                .ok_or_else(|| {
                    format!(
                        "open contour ends at ({:.6}, {:.6}) after {:.6} mm welding",
                        nodes[current].x, nodes[current].y, tolerance
                    )
                })?;
            used[next_edge] = true;
            let [first, second] = edges[next_edge];
            let next = if first == current { second } else { first };
            previous = current;
            current = next;
            if contour.len() > edges.len() + 1 {
                return Err("contour traversal did not terminate".into());
            }
        }
        remove_duplicate_neighbours(&mut contour, tolerance_squared);
        if contour.len() >= 3 && twice_area(&contour).abs() > 1.0e-12 {
            // These polygons live until ZIP/ACV export; release growth slack
            // once, instead of keeping up to 2x capacity across all layers.
            contour.shrink_to_fit();
            contours.push(contour);
        }
    }
    Ok(contours)
}

fn heal_odd_nodes(
    nodes: &mut [Vec2],
    endpoint_nodes: &mut [[usize; 2]],
    edges: &[[usize; 2]],
    maximum_distance: f64,
) -> bool {
    let mut degree = vec![0_usize; nodes.len()];
    for &[first, second] in edges {
        degree[first] += 1;
        degree[second] += 1;
    }
    let odd = degree
        .iter()
        .enumerate()
        .filter_map(|(node, degree)| (*degree % 2 != 0).then_some(node))
        .collect::<Vec<_>>();
    let limit_squared = maximum_distance * maximum_distance;
    let mut candidates = Vec::new();
    for (index, first) in odd.iter().copied().enumerate() {
        for second in odd.iter().copied().skip(index + 1) {
            let distance = distance_squared(nodes[first], nodes[second]);
            if distance <= limit_squared {
                candidates.push((distance, first, second));
            }
        }
    }
    // Globally shortest pairs win. Mutual-nearest matching is too strict for
    // a cluster of three or four independently tessellated CAD face seams.
    candidates.sort_by(|left, right| left.0.total_cmp(&right.0));
    let mut paired = vec![false; nodes.len()];
    let mut changed = false;
    for (_, node, candidate) in candidates {
        if paired[node] || paired[candidate] {
            continue;
        }
        paired[node] = true;
        paired[candidate] = true;
        changed = true;
        nodes[node] = Vec2 {
            x: (nodes[node].x + nodes[candidate].x) * 0.5,
            y: (nodes[node].y + nodes[candidate].y) * 0.5,
        };
        for endpoints in endpoint_nodes.iter_mut() {
            for endpoint in endpoints {
                if *endpoint == candidate {
                    *endpoint = node;
                }
            }
        }
    }
    changed
}

/// Coincident triangle/shell faces contribute the same intersection segment
/// twice. Contour boundaries are an XOR: an even multiplicity is internal and
/// disappears, while an odd multiplicity contributes one edge.
fn parity_edges(endpoint_nodes: &[[usize; 2]]) -> Vec<[usize; 2]> {
    let mut positions = HashMap::<(usize, usize), usize>::with_capacity(endpoint_nodes.len());
    let mut odd = Vec::<Option<[usize; 2]>>::with_capacity(endpoint_nodes.len());
    for [first, second] in endpoint_nodes.iter().copied() {
        if first == second {
            continue;
        }
        let key = if first < second {
            (first, second)
        } else {
            (second, first)
        };
        match positions.entry(key) {
            std::collections::hash_map::Entry::Vacant(entry) => {
                entry.insert(odd.len());
                odd.push(Some([first, second]));
            }
            std::collections::hash_map::Entry::Occupied(entry) => {
                let edge = &mut odd[*entry.get()];
                *edge = if edge.is_some() {
                    None
                } else {
                    Some([first, second])
                };
            }
        }
    }
    // Stable source order keeps contour traversal and vertex deduplication
    // independent of hash seeds and worker scheduling.
    odd.into_iter().flatten().collect()
}

fn continuation_score(incoming: Vec2, current: usize, edge: [usize; 2], nodes: &[Vec2]) -> f64 {
    let next = if edge[0] == current { edge[1] } else { edge[0] };
    let outgoing = Vec2 {
        x: nodes[next].x - nodes[current].x,
        y: nodes[next].y - nodes[current].y,
    };
    let denominator = (incoming.x * incoming.x + incoming.y * incoming.y).sqrt()
        * (outgoing.x * outgoing.x + outgoing.y * outgoing.y).sqrt();
    if denominator == 0.0 {
        -1.0
    } else {
        (incoming.x * outgoing.x + incoming.y * outgoing.y) / denominator
    }
}

fn remove_duplicate_neighbours(contour: &mut Vec<Vec2>, tolerance_squared: f64) {
    contour.dedup_by(|left, right| distance_squared(*left, *right) <= tolerance_squared);
    if contour.len() > 1
        && distance_squared(contour[0], *contour.last().unwrap()) <= tolerance_squared
    {
        contour.pop();
    }
}

fn orient_contours(contours: &mut [Vec<Vec2>]) {
    let bounds = contours
        .iter()
        .map(|contour| {
            contour.iter().fold(
                [
                    f64::INFINITY,
                    f64::INFINITY,
                    f64::NEG_INFINITY,
                    f64::NEG_INFINITY,
                ],
                |b, p| [b[0].min(p.x), b[1].min(p.y), b[2].max(p.x), b[3].max(p.y)],
            )
        })
        .collect::<Vec<_>>();
    let winding = contours
        .iter()
        .enumerate()
        .map(|(index, contour)| {
            let probe = contour[0];
            let depth = contours
                .iter()
                .enumerate()
                .filter(|(other, polygon)| {
                    let b = bounds[*other];
                    *other != index
                        && probe.x >= b[0]
                        && probe.x <= b[2]
                        && probe.y >= b[1]
                        && probe.y <= b[3]
                        && point_in_polygon(probe, polygon)
                })
                .count();
            depth % 2 == 0
        })
        .collect::<Vec<_>>();
    for (contour, should_be_counter_clockwise) in contours.iter_mut().zip(winding) {
        if (twice_area(contour) > 0.0) != should_be_counter_clockwise {
            contour.reverse();
        }
    }
}

fn orient_positive(contours: &mut [Vec<Vec2>]) {
    for contour in contours {
        if twice_area(contour) < 0.0 {
            contour.reverse();
        }
    }
}

fn point_in_polygon(point: Vec2, polygon: &[Vec2]) -> bool {
    let mut inside = false;
    for index in 0..polygon.len() {
        let first = polygon[index];
        let second = polygon[(index + 1) % polygon.len()];
        if (first.y > point.y) != (second.y > point.y)
            && point.x < (second.x - first.x) * (point.y - first.y) / (second.y - first.y) + first.x
        {
            inside = !inside;
        }
    }
    inside
}

fn twice_area(contour: &[Vec2]) -> f64 {
    (0..contour.len())
        .map(|index| {
            let first = contour[index];
            let second = contour[(index + 1) % contour.len()];
            first.x * second.y - second.x * first.y
        })
        .sum()
}

fn prepare_layer(index: u32, z: f64, contours: Vec<Vec<Vec2>>) -> LayerSlice {
    section_layer(index, z, contours, true)
}

fn section_layer(
    index: u32,
    z: f64,
    contours: Vec<Vec<Vec2>>,
    encode_segments: bool,
) -> LayerSlice {
    let signed_twice_area = contours.iter().map(|contour| twice_area(contour)).sum();
    let bounds = contours
        .iter()
        .flatten()
        .fold(None, |bounds: Option<[f64; 4]>, point| {
            Some(match bounds {
                None => [point.x, point.y, point.x, point.y],
                Some([min_x, min_y, max_x, max_y]) => [
                    min_x.min(point.x),
                    min_y.min(point.y),
                    max_x.max(point.x),
                    max_y.max(point.y),
                ],
            })
        })
        .unwrap_or([0.0; 4]);
    let mut segments = if encode_segments {
        contours
            .iter()
            .flat_map(|contour| {
                (0..contour.len()).map(|index| {
                    let first = contour[index];
                    let second = contour[(index + 1) % contour.len()];
                    if first.y <= second.y {
                        EncodedSegment {
                            start: first,
                            end: second,
                            direction: true,
                        }
                    } else {
                        EncodedSegment {
                            start: second,
                            end: first,
                            direction: false,
                        }
                    }
                })
            })
            .collect::<Vec<_>>()
    } else {
        Vec::new()
    };
    segments.sort_by(|left, right| {
        left.start
            .y
            .total_cmp(&right.start.y)
            .then_with(|| left.start.x.total_cmp(&right.start.x))
    });
    LayerSlice {
        index,
        z,
        contours,
        segments,
        signed_twice_area,
        bounds,
    }
}

pub(crate) fn layer_from_contours(index: u32, z: f64, contours: Vec<Vec<Vec2>>) -> LayerSlice {
    prepare_layer(index, z, contours)
}

/// A layer generated from intersecting triangulated solids can carry a vertex
/// at every triangle boundary along an otherwise straight edge. Only compact
/// layers that exceed the encoder budget, with a sub-pixel error allowance.
pub(crate) fn compact_over_budget(
    layers: &mut [LayerSlice],
    limit: usize,
    tolerance: f64,
) -> Result<()> {
    let cancelled = super::live::cancellation_probe();
    super::parallel::install(|| {
        layers
            .par_iter_mut()
            .filter(|layer| layer.segments.len() > limit)
            .try_for_each(|layer| {
                cancelled()?;
                let contours = std::mem::take(&mut layer.contours)
                    .into_iter()
                    .map(|contour| simplify_closed_contour(contour, tolerance))
                    .collect();
                *layer = prepare_layer(layer.index, layer.z, contours);
                Ok(())
            })
    })?
}

fn simplify_closed_contour(contour: Vec<Vec2>, tolerance: f64) -> Vec<Vec2> {
    if contour.len() < 4 {
        return contour;
    }
    let n = contour.len();
    let opposite = (1..n)
        .max_by(|&a, &b| {
            distance_squared(contour[0], contour[a])
                .total_cmp(&distance_squared(contour[0], contour[b]))
        })
        .unwrap();
    let mut retained = vec![false; n];
    retained[0] = true;
    retained[opposite] = true;
    let mut spans = vec![(0, opposite), (opposite, n)];
    let tolerance_squared = tolerance * tolerance;
    while let Some((start, end)) = spans.pop() {
        let a = contour[start];
        let b = contour[end % n];
        let (dx, dy) = (b.x - a.x, b.y - a.y);
        let length_squared = dx * dx + dy * dy;
        let mut farthest = None;
        let mut maximum = tolerance_squared;
        for (offset, &point) in contour[start + 1..end].iter().enumerate() {
            let t = if length_squared == 0.0 {
                0.0
            } else {
                (((point.x - a.x) * dx + (point.y - a.y) * dy) / length_squared).clamp(0.0, 1.0)
            };
            let gap = distance_squared(
                point,
                Vec2 {
                    x: a.x + dx * t,
                    y: a.y + dy * t,
                },
            );
            if gap > maximum {
                maximum = gap;
                farthest = Some(start + 1 + offset);
            }
        }
        if let Some(index) = farthest {
            retained[index] = true;
            spans.extend([(start, index), (index, end)]);
        }
    }
    let simplified = contour
        .iter()
        .zip(retained)
        .filter_map(|(&point, keep)| keep.then_some(point))
        .collect::<Vec<_>>();
    if simplified.len() < 3 || twice_area(&simplified).signum() != twice_area(&contour).signum() {
        contour
    } else {
        simplified
    }
}

fn distance_squared(first: Vec2, second: Vec2) -> f64 {
    (first.x - second.x).powi(2) + (first.y - second.y).powi(2)
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::slicer::mesh::Vec3;

    fn cube() -> Mesh {
        let p = |x, y, z| Vec3 { x, y, z };
        let mut triangles = Vec::new();
        let faces = [
            [p(0., 0., 0.), p(1., 0., 0.), p(1., 1., 0.), p(0., 1., 0.)],
            [p(0., 0., 1.), p(0., 1., 1.), p(1., 1., 1.), p(1., 0., 1.)],
            [p(0., 0., 0.), p(0., 0., 1.), p(1., 0., 1.), p(1., 0., 0.)],
            [p(1., 0., 0.), p(1., 0., 1.), p(1., 1., 1.), p(1., 1., 0.)],
            [p(1., 1., 0.), p(1., 1., 1.), p(0., 1., 1.), p(0., 1., 0.)],
            [p(0., 1., 0.), p(0., 1., 1.), p(0., 0., 1.), p(0., 0., 0.)],
        ];
        for face in faces {
            triangles.push(Triangle([face[0], face[1], face[2]]));
            triangles.push(Triangle([face[0], face[2], face[3]]));
        }
        Mesh { triangles }
    }

    fn scaled_translated_cube(scale: f64, offset: Vec3) -> Mesh {
        let mut result = cube();
        for triangle in &mut result.triangles {
            for point in &mut triangle.0 {
                point.x = point.x * scale + offset.x;
                point.y = point.y * scale + offset.y;
                point.z = point.z * scale + offset.z;
            }
        }
        result
    }

    #[test]
    fn budget_compaction_preserves_closed_outer_and_hole_winding() {
        let points = [(0., 0.), (2., 0.), (4., 0.), (4., 4.), (0., 4.)];
        let outer = points.map(|(x, y)| Vec2 { x, y }).to_vec();
        let hole = points
            .into_iter()
            .rev()
            .map(|(x, y)| Vec2 {
                x: 1. + x * 0.5,
                y: 1. + y * 0.5,
            })
            .collect();
        let mut layers = [prepare_layer(0, 0.025, vec![outer, hole])];
        assert_eq!(layers[0].segments.len(), 10);
        compact_over_budget(&mut layers, 8, 0.0005).unwrap();
        assert_eq!(layers[0].segments.len(), 8);
        assert!(twice_area(&layers[0].contours[0]) > 0.0);
        assert!(twice_area(&layers[0].contours[1]) < 0.0);
        assert_eq!(layers[0].area(), 12.0);
    }

    #[test]
    fn slices_cube_at_layer_midpoints() {
        let layers = slice_mesh(&cube(), 0.25, 1.0e-5, 5.0e-5).unwrap();
        assert_eq!(layers.len(), 4);
        for layer in layers {
            assert_eq!(layer.contours.len(), 1);
            assert!((layer.area() - 1.0).abs() < 1.0e-9);
            assert_eq!(layer.segments.len(), 8); // STL face diagonals remain as collinear edges.
        }
    }

    #[test]
    fn nested_support_solids_remain_positive_instead_of_becoming_holes() {
        let mut supports = scaled_translated_cube(2.0, Vec3::default());
        supports.triangles.extend(
            scaled_translated_cube(
                1.0,
                Vec3 {
                    x: 0.5,
                    y: 0.5,
                    z: 0.0,
                },
            )
            .triangles,
        );

        let model_layer = &slice_mesh(&supports, 0.25, 1.0e-5, 5.0e-5).unwrap()[0];
        assert_eq!(model_layer.contours.len(), 2);
        assert!((model_layer.area() - 3.0).abs() < 1.0e-9);

        let support_layer = &slice_support_mesh(&supports, 0.25, 1.0e-5, 5.0e-5, &[]).unwrap()[0];
        assert_eq!(support_layer.contours.len(), 2);
        assert!(
            support_layer
                .contours
                .iter()
                .all(|contour| twice_area(contour) > 0.0)
        );
        assert!((support_layer.area() - 5.0).abs() < 1.0e-9);
    }

    #[test]
    fn workshop_base_cancels_coincident_walls_without_filling_its_hole() {
        let mut base = scaled_translated_cube(4.0, Vec3::default());
        for triangle in &mut base.triangles {
            triangle.0.swap(1, 2);
        }
        let seam = scaled_translated_cube(
            3.0,
            Vec3 {
                x: 0.5,
                y: 0.5,
                z: 0.0,
            },
        );
        for face in seam.triangles.chunks_exact(2) {
            let [a, b, c] = face[0].0;
            let d = face[1].0[2];
            base.triangles.extend_from_slice(face);
            // Use the other diagonal on the opposite face, as in Workshop
            // bases whose inner and outer shells share a vertical wall.
            base.triangles
                .extend([Triangle([b, d, c]), Triangle([b, a, d])]);
        }
        base.triangles.extend(
            scaled_translated_cube(
                1.0,
                Vec3 {
                    x: 1.5,
                    y: 1.5,
                    z: 0.0,
                },
            )
            .triangles,
        );

        let layers = slice_support_base_contours(&base, 0.5, 0.0168).unwrap();
        let layer = &layers[0];
        let winding = |x, y| {
            layer
                .contours
                .iter()
                .flat_map(|contour| contour.iter().zip(contour.iter().cycle().skip(1)))
                .filter(|(a, b)| {
                    (a.y > y) != (b.y > y) && x < a.x + (b.x - a.x) * (y - a.y) / (b.y - a.y)
                })
                .map(|(a, b)| if b.y > a.y { 1 } else { -1 })
                .sum::<i32>()
        };
        assert_eq!(winding(5.0, 2.0), 0);
        assert_eq!(winding(0.25, 2.0), 1);
        assert_eq!(winding(1.0, 2.0), 1);
        assert_eq!(winding(2.0, 2.0), 0);
        assert!((layer.area() - 15.0).abs() < 1.0e-9);
    }

    #[test]
    fn stitches_sub_resolution_cracks_but_rejects_real_open_contours() {
        let almost_closed = [
            [Vec2 { x: 0.0, y: 0.0 }, Vec2 { x: 1.0, y: 0.0 }],
            [Vec2 { x: 1.001, y: 0.0 }, Vec2 { x: 1.0, y: 1.0 }],
            [Vec2 { x: 1.0, y: 1.0 }, Vec2 { x: 0.0, y: 1.0 }],
            [Vec2 { x: 0.0, y: 1.0 }, Vec2 { x: 0.0, y: 0.0 }],
        ];
        assert_eq!(
            stitch_segments(&almost_closed, 0.002, 0.01).unwrap().len(),
            1
        );
        assert!(stitch_segments(&almost_closed, 0.0001, 0.0005).is_err());
    }

    #[test]
    fn a_welded_endpoint_keeps_its_node_when_a_closer_node_is_added() {
        let p = |x, y| Vec2 { x, y };
        let a = p(0.0, 0.0);
        let shared = p(0.012, 0.0);
        let b = p(0.02, 0.0);
        let left1 = p(-1.0, 1.0);
        let left2 = p(-1.0, -1.0);
        let right1 = p(1.0, 1.0);
        let right2 = p(1.0, -1.0);
        let segments = [
            [a, left1],
            [shared, left1],
            [b, right1],
            [shared, left2],
            [left2, a],
            [right1, right2],
            [right2, b],
        ];
        assert!(stitch_segments(&segments, 0.0168, 0.0168).is_ok());
    }

    #[test]
    fn heals_an_exporter_crack_only_inside_the_explicit_gap_limit() {
        let exporter_crack = [
            [Vec2 { x: 0.0, y: 0.0 }, Vec2 { x: 1.0, y: 0.0 }],
            [Vec2 { x: 1.086, y: 0.0 }, Vec2 { x: 1.0, y: 1.0 }],
            [Vec2 { x: 1.0, y: 1.0 }, Vec2 { x: 0.0, y: 1.0 }],
            [Vec2 { x: 0.0, y: 1.0 }, Vec2 { x: 0.0, y: 0.0 }],
        ];
        let lcd_pixel = 0.0168;
        assert!(stitch_segments(&exporter_crack, lcd_pixel, lcd_pixel * 5.0).is_err());
        assert_eq!(
            stitch_segments(&exporter_crack, lcd_pixel, lcd_pixel * 8.0)
                .unwrap()
                .len(),
            1
        );
    }
}
