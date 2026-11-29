use std::{
    cmp::Reverse,
    collections::{BTreeMap, BinaryHeap, HashMap},
};

use crate::{Error, Result};
#[cfg(test)]
use std::collections::HashSet;

use super::{
    ReinforcementPattern, SupportBaseType, SupportConfig, SupportDistribution, SupportPoint,
    SupportShape, SupportStructure, SupportTipShape, WorkshopBasePlateType,
    geometry::{LayerSlice, Vec2},
    mesh::{Mesh, Triangle, Vec3},
};

pub(super) fn uses_tree(config: &SupportConfig) -> bool {
    config.enable_tree_supports && config.support_structure != SupportStructure::Straight
}

fn foundation_top(config: &SupportConfig) -> f64 {
    match config.base_type {
        SupportBaseType::IndividualFeet => 0.0,
        SupportBaseType::Raft => config.platform_thickness_mm,
    }
}

fn effective_tip_length(config: &SupportConfig) -> f64 {
    config.tip_height_mm + (-config.penetration_mm).max(0.0)
}

fn preview_bounds(points: impl IntoIterator<Item = Vec3>) -> Option<[f64; 6]> {
    let mut points = points.into_iter();
    let first = points.next()?;
    let (lo, hi) = points.fold((first, first), |(lo, hi), p| (lo.min(p), hi.max(p)));
    Some([lo.x, lo.y, lo.z, hi.x, hi.y, hi.z])
}

fn preview_box(center: Vec3, radius: f64, bottom: f64, top: f64) -> [f64; 6] {
    [
        center.x - radius,
        center.y - radius,
        bottom,
        center.x + radius,
        center.y + radius,
        top,
    ]
}

fn preview_vertices(triangles: &[Triangle]) -> Vec<f64> {
    triangles
        .iter()
        .flat_map(|t| t.0)
        .flat_map(|p| [p.x, p.y, p.z])
        .collect()
}

fn preview_model_connection(config: &SupportConfig) -> Option<serde_json::Value> {
    let workshop = config.workshop.as_ref()?;
    // The main sample only has roots on the plate. Add a short model-to-model
    // example using the same routing and contact emitter as the real supports.
    let base = foundation_top(config) + 2.0;
    let height = base + 6.0;
    let mut solids = Vec::new();
    for z in [base - 1.0, height] {
        append_box_solid(
            &mut solids,
            Vec3 {
                x: -4.0,
                y: -4.0,
                z,
            },
            Vec3 {
                x: 4.0,
                y: 4.0,
                z: z + 1.0,
            },
        );
    }
    let model = Mesh { triangles: solids };
    let contact = Vec3 {
        z: height,
        ..Vec3::default()
    };
    let anchor = SupportAnchor {
        contact,
        surface_normal: downward_normal(),
        base_z: base,
        automatic: true,
        mandatory: false,
        risk: 1.0,
    };
    let mut triangles = Vec::new();
    append_workshop_model_root(
        &mut triangles,
        anchor,
        config,
        &CollisionIndex::new(&model),
        base - 1.0,
        &mut SupportObstacles::default(),
    );
    let transition = (base + workshop.bottom_length_mm + 0.7).min(height);
    let bounds = preview_bounds(
        triangles
            .iter()
            .flat_map(|t| t.0)
            .filter(|p| p.z <= transition),
    )
    .unwrap_or_else(|| preview_box(contact, 1.0, base - 0.5, transition));
    Some(serde_json::json!({
        "vertices": preview_vertices(&triangles),
        "height": height,
        "base": base,
        "regions": {
            "bottom": bounds,
            "short": preview_box(contact, 1.6, base - 0.5, height + 0.5),
        }
    }))
}

/// A small, measured fixture using the production mesh emitters/routing.
/// Used by the Qt preview and integration tests, with no model slicing.
pub(super) fn preview(config: &SupportConfig) -> serde_json::Value {
    let mut config = config.with_workshop_parameters();
    config.enabled = true;
    let height = (config.minimum_bracing_height_mm + 10.0)
        .max(30.0)
        .max(super::required_support_model_minimum_z(&config, 0.05) + 5.0)
        .min(config.max_height_mm.max(1.0));
    let mut roof = Vec::new();
    append_box_solid(
        &mut roof,
        Vec3 {
            x: -12.0,
            y: -10.0,
            z: height,
        },
        Vec3 {
            x: 12.0,
            y: 10.0,
            z: height + 1.0,
        },
    );
    let model = Mesh { triangles: roof };
    let contacts = auto_contacts(&model, &config, 0.0);
    let mut selected = contacts
        .iter()
        .map(|c| {
            (
                Vec3 {
                    x: c.point.contact_mm[0],
                    y: c.point.contact_mm[1],
                    z: c.point.contact_mm[2],
                },
                c.surface_normal,
            )
        })
        .collect::<Vec<_>>();
    selected.sort_by(|a, b| a.0.x.hypot(a.0.y).total_cmp(&b.0.x.hypot(b.0.y)));
    selected.truncate(if uses_tree(&config) {
        config.branch_max_children.clamp(1, 6) as usize
    } else {
        1
    });
    // At density=0 keep one representative member; markers remain empty.
    if selected.is_empty() {
        selected.push((
            Vec3 {
                x: 0.0,
                y: 0.0,
                z: height,
            },
            downward_normal(),
        ));
    }
    let anchors = selected
        .iter()
        .map(|&(contact, surface_normal)| SupportAnchor {
            contact,
            surface_normal,
            base_z: foundation_top(&config),
            automatic: true,
            mandatory: false,
            risk: 1.0,
        })
        .collect::<Vec<_>>();
    let mut triangles = Vec::new();
    let mut columns = Vec::new();
    if uses_tree(&config) {
        append_branch_forest(
            &mut triangles,
            &model,
            &anchors,
            &config,
            [200.0, 200.0, 1000.0],
            0.05,
            &mut columns,
        );
    } else {
        let (c, surface_normal) = selected[0];
        let scaled = support_config_for_risk(&config, 1.0, 0.0);
        append_pillar_normal(
            &mut triangles,
            c,
            surface_normal,
            foundation_top(&config),
            &scaled,
        );
        columns.push(SupportColumn {
            center: Vec3 { z: 0.0, ..c },
            bottom_z: foundation_top(&config) + config.base_height_mm,
            top_z: c.z - effective_tip_length(&config),
        });
    }
    if triangles.is_empty()
        && config
            .workshop
            .as_ref()
            .is_some_and(|w| w.platform_connection_enabled)
    {
        // A wide foot can prevent routing this compact group. A single
        // vertical member still shows the platform profile at its real size.
        let shoulder = contact_shoulder(anchors[0].contact, anchors[0].surface_normal, &config);
        let ground = foundation_top(&config);
        if shoulder.z > ground + config.base_height_mm {
            push_tree_route(
                &mut triangles,
                &TreeRoute {
                    root: Vec3 {
                        z: ground,
                        ..shoulder
                    },
                    paths: vec![vec![shoulder]],
                    contact_indices: vec![0],
                    load: 1.0,
                },
                &anchors,
                &config,
                &mut columns,
                &CollisionIndex::new(&model),
            );
        }
    }
    if triangles.is_empty() {
        return serde_json::json!({"error":"No legal support for this sample: check tip length, clearance, height and routing limits."});
    }
    let ground = foundation_top(&config);
    let contact = selected[0].0;
    let root = columns.first().map_or(contact, |column| column.center);
    let anchor_radius = (config.spacing_mm * 1.45).clamp(3.0, 14.0);
    let border = contacts
        .iter()
        .map(|c| c.point.contact_mm)
        .min_by(|a, b| {
            (10.0 - a[1])
                .hypot(a[0] * 0.2)
                .total_cmp(&(10.0 - b[1]).hypot(b[0] * 0.2))
        })
        .map_or(Vec3 { y: 10.0, ..contact }, |p| Vec3 {
            x: p[0],
            y: 10.0,
            z: height,
        });
    let foot_z = ground + config.base_height_mm;
    let stem_z = columns.first().map_or((foot_z + height) * 0.5, |column| {
        (column.bottom_z + column.top_z) * 0.5
    });
    let tip_lower = height - effective_tip_length(&config) - 0.6;
    let tip_radius = config
        .trunk_diameter_mm
        .max(config.tip_diameter_mm)
        .max(
            config
                .workshop
                .as_ref()
                .map_or(0.0, |w| w.top_ball_diameter_mm),
        )
        .max(1.0);
    let foot = preview_box(
        root,
        (config.base_diameter_mm * 0.5).max(1.5),
        ground,
        foot_z + 1.0,
    );
    let branch_lower = height - config.branch_merge_distance_mm.clamp(6.0, 14.0);
    let branches = preview_bounds(
        triangles
            .iter()
            .flat_map(|t| t.0)
            .filter(|p| p.z >= branch_lower),
    );
    let shift = if config.reinforcement_enabled {
        config
            .reinforcement_max_span_mm
            .min(12.0)
            .max(config.base_diameter_mm + 1.0)
    } else {
        0.0
    };
    let mut bracing = None;
    if shift > 0.0 {
        let copy = triangles
            .iter()
            .map(|t| {
                Triangle(t.0.map(|p| Vec3 {
                    x: p.x + shift,
                    ..p
                }))
            })
            .collect::<Vec<_>>();
        triangles.extend(copy);
        let copy = columns
            .iter()
            .map(|c| SupportColumn {
                center: Vec3 {
                    x: c.center.x + shift,
                    ..c.center
                },
                ..*c
            })
            .collect::<Vec<_>>();
        columns.extend(copy);
        let first_brace = triangles.len();
        append_reinforcements(&mut triangles, &model, &columns, &config);
        bracing = preview_bounds(triangles[first_brace..].iter().flat_map(|t| t.0));
    }
    let mut base = None;
    let mut base_edge = None;
    let mut hole = None;
    let mut hole_spacing = None;
    if config.base_type == SupportBaseType::Raft {
        let mut platform_model = model.clone();
        if shift > 0.0 {
            platform_model
                .triangles
                .extend(model.triangles.iter().map(|t| {
                    Triangle(t.0.map(|p| Vec3 {
                        x: p.x + shift,
                        ..p
                    }))
                }));
        }
        let first_base = triangles.len();
        match append_support_platform(
            &mut triangles,
            &platform_model,
            &columns,
            &config,
            [200.0, 200.0, 1000.0],
        ) {
            Ok(holes) => {
                // Size and shape use a single perforation; spacing needs two.
                let hole_bounds = |hole: &RaftHole| {
                    preview_bounds(hole.contour.iter().flat_map(|point| {
                        [0.0, hole.height].map(|z| Vec3 {
                            x: point.x,
                            y: point.y,
                            z,
                        })
                    }))
                };
                if let Some(first) = holes.iter().min_by(|a, b| {
                    let distance = |hole: &RaftHole| {
                        hole.contour
                            .first()
                            .map_or(f64::INFINITY, |p| p.x.hypot(p.y))
                    };
                    distance(a).total_cmp(&distance(b))
                }) {
                    hole = hole_bounds(first);
                    if let Some(origin) = first.contour.first() {
                        let neighbor =
                            holes
                                .iter()
                                .filter(|h| !std::ptr::eq(*h, first))
                                .min_by(|a, b| {
                                    let distance = |hole: &RaftHole| {
                                        hole.contour.first().map_or(f64::INFINITY, |p| {
                                            (p.x - origin.x).hypot(p.y - origin.y)
                                        })
                                    };
                                    distance(a).total_cmp(&distance(b))
                                });
                        hole_spacing = neighbor.and_then(|other| hole.zip(hole_bounds(other))).map(
                            |(a, b)| {
                                [
                                    a[0].min(b[0]),
                                    a[1].min(b[1]),
                                    a[2].min(b[2]),
                                    a[3].max(b[3]),
                                    a[4].max(b[4]),
                                    a[5].max(b[5]),
                                ]
                            },
                        );
                    }
                }
                for perforation in holes {
                    perforation.append_walls(&mut triangles);
                }
            }
            Err(error) => return serde_json::json!({"error": error.to_string()}),
        }
        let base_points = || triangles[first_base..].iter().flat_map(|t| t.0);
        base = preview_bounds(base_points());
        base_edge = base_points()
            .max_by(|a, b| (a.x * 0.32 + a.y * 0.88).total_cmp(&(b.x * 0.32 + b.y * 0.88)))
            .map(|edge| preview_box(edge, 3.0, 0.0, ground));
    }
    let brace_start = (ground + config.minimum_bracing_height_mm).min(height - 2.0);
    serde_json::json!({
        "vertices":preview_vertices(&triangles),
        "contacts":contacts.iter().map(|c|c.point.contact_mm).collect::<Vec<_>>(),
        "height":height,"shift":shift,"density":config.density_per_cm2,
        "structure":if uses_tree(&config){"branch"}else{"straight"},
        "shape":config.shape,"depth":config.penetration_mm,
        "regions": {
            "anchors": preview_box(contact, anchor_radius, height - 2.0, height + 0.5),
            "border": preview_box(border, anchor_radius, height - 2.0, height + 0.5),
            "tip": preview_box(contact, tip_radius, tip_lower, height + config.penetration_mm.max(0.0)),
            "foot": foot,
            "branch": branches.unwrap_or_else(|| preview_box(contact, 3.0, branch_lower, height)),
            "trunk": preview_box(root, (config.branch_max_trunk_diameter_mm * 0.7).max(1.5),
                                  stem_z - 3.0, stem_z + 3.0),
            "bracing": bracing.unwrap_or_else(|| preview_box(
                Vec3 { x: root.x + shift * 0.5, ..root }, (shift * 0.55).max(3.0),
                brace_start - 1.0, (brace_start + 8.0).min(height)
            )),
            "base": base.unwrap_or(foot),
            "base_edge": base_edge.unwrap_or(foot),
            "hole": hole,
            "hole_spacing": hole_spacing.or(hole),
        },
        "model_connection": preview_model_connection(&config),
    })
}

#[derive(Debug, Clone)]
pub(crate) struct GeneratedSupports {
    pub mesh: Mesh,
    /// Number of trailing triangles belonging to the Workshop base plate.
    pub base_triangle_count: usize,
    pub raft_holes: Vec<RaftHole>,
    pub count: usize,
    pub warnings: Vec<String>,
}

#[derive(Debug, Clone)]
pub(crate) struct RaftHole {
    pub height: f64,
    pub contour: Vec<Vec2>,
}

impl RaftHole {
    pub(super) fn append_walls(&self, triangles: &mut Vec<Triangle>) {
        append_raft_walls(triangles, &self.contour, &self.contour, self.height);
    }
}

#[derive(Debug, Clone, Copy)]
struct SupportAnchor {
    contact: Vec3,
    surface_normal: Vec3,
    base_z: f64,
    automatic: bool,
    mandatory: bool,
    risk: f64,
}

#[derive(Debug, Clone, Copy)]
struct SupportColumn {
    center: Vec3,
    bottom_z: f64,
    top_z: f64,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
struct GridKey(i64, i64);

#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
struct ContactGridKey(i64, i64, i64);

#[derive(Debug, Clone)]
struct CandidateContact {
    point: SupportPoint,
    surface_normal: Vec3,
    automatic: bool,
    mandatory: bool,
    risk: f64,
}

#[derive(Debug, Default, Clone)]
struct LayerRiskAnalysis {
    contacts: Vec<CandidateContact>,
    warnings: Vec<String>,
    load_factor: f64,
    unresolved_islands: usize,
}

/// Per-model analysis cache. The owner MUST discard this when the mesh or its
/// layer stream changes. Never shared between independently transformed models.
#[derive(Default)]
pub(super) struct SupportCache {
    index: Option<std::sync::Arc<super::spatial::IndexData>>,
    analysis: Option<(serde_json::Value, LayerRiskAnalysis)>,
    samples: Option<(serde_json::Value, Vec<CandidateContact>)>,
    pub analysis_hit: bool,
    pub samples_hit: bool,
    core: Option<(serde_json::Value, std::sync::Arc<SupportCore>)>,
    pub core_hit: bool,
}

struct SupportCore {
    triangles: Vec<Triangle>,
    columns: Vec<SupportColumn>,
    count: usize,
    mandatory_routed: usize,
    mandatory_contact_count: usize,
    warnings: Vec<String>,
}

fn config_fields(config: &SupportConfig, fields: &str) -> serde_json::Value {
    let all = serde_json::to_value(config).expect("serializable support config");
    serde_json::Value::Object(
        fields
            .split_whitespace()
            .map(|name| (name.to_owned(), all[name].clone()))
            .collect(),
    )
}

impl SupportCache {
    pub fn bytes(&self) -> usize {
        self.index.as_ref().map_or(0, |index| index.bytes())
            + self.core.as_ref().map_or(0, |(_, c)| {
                c.triangles.capacity() * size_of::<Triangle>()
                    + c.columns.capacity() * size_of::<SupportColumn>()
            })
            + self.analysis.as_ref().map_or(0, |(_, a)| {
                a.contacts.capacity() * size_of::<CandidateContact>()
            })
            + self
                .samples
                .as_ref()
                .map_or(0, |(_, a)| a.capacity() * size_of::<CandidateContact>())
    }
    fn analysis(
        &mut self,
        model: &Mesh,
        layers: Option<&[LayerSlice]>,
        config: &SupportConfig,
        height: f64,
    ) -> Result<LayerRiskAnalysis> {
        let legacy = config_fields(
            config,
            "auto_generate auto_island_detection island_size_threshold_mm2 enable_peel_force_estimation maximum_layer_area_mm2 load_safety_factor center_of_load_balancing detect_suction_cups detect_unsupported_bridges",
        );
        let lowest = config
            .workshop
            .as_ref()
            .map(|w| [w.lowest_anchor_distance_mm, w.reinforce_radius_mm]);
        let key = serde_json::json!([legacy, lowest]);
        self.analysis_hit = self.analysis.as_ref().is_some_and(|(old, _)| *old == key);
        if !self.analysis_hit {
            let analysis = layers
                .filter(|_| config.auto_generate)
                .map(|layers| analyze_layers(model, layers, config, height))
                .unwrap_or_default();
            super::live::check_cancelled()?;
            self.analysis = Some((key, analysis));
        }
        Ok(self.analysis.as_ref().unwrap().1.clone())
    }

    fn samples(
        &mut self,
        model: &Mesh,
        config: &SupportConfig,
        load: f64,
    ) -> Result<Vec<CandidateContact>> {
        let key = serde_json::json!([
            load,
            config_fields(
                config,
                "density_per_cm2 minimum_support_spacing_mm maximum_support_spacing_mm overhang_angle_deg contact_offset_mm edge_reinforcement detect_thin_features tip_height_mm penetration_mm distribution distribution_seed adaptive_support_density minimum_feature_size_mm avoid_visible_surfaces minimum_wall_thickness_mm"
            ),
            config.workshop.as_ref().map(|w| w.border_anchor_distance_mm),
        ]);
        self.samples_hit = self.samples.as_ref().is_some_and(|(old, _)| *old == key);
        if !self.samples_hit {
            let samples = auto_contacts(model, config, load);
            super::live::check_cancelled()?;
            self.samples = Some((key, samples));
        }
        Ok(self.samples.as_ref().unwrap().1.clone())
    }
}

struct CollisionIndex<'a> {
    tree: super::spatial::TriangleIndex<'a>,
}

/// Conservative voxel occupancy used only as a fast rejection stage. Every
/// accepted segment is still checked against exact triangle distances by
/// `CollisionIndex`; this grid prevents thousands of obviously blocked
/// visibility candidates from repeatedly walking the dense triangle index.
struct RoutingGrid {
    step: f64,
    half_x: f64,
    half_y: f64,
    size_x: usize,
    size_y: usize,
    size_z: usize,
    occupied: Vec<bool>,
}

impl RoutingGrid {
    fn new(model: &Mesh, build_volume_mm: [f64; 3], radius: f64, spacing: f64) -> Self {
        let mut step = (spacing * 0.25).clamp(1.0, 2.0);
        let estimated_cells = build_volume_mm.iter().product::<f64>() / step.powi(3);
        const MAXIMUM_CELLS: f64 = 8_000_000.0;
        if estimated_cells > MAXIMUM_CELLS {
            step *= (estimated_cells / MAXIMUM_CELLS).cbrt();
        }
        let half_x = build_volume_mm[0] * 0.5;
        let half_y = build_volume_mm[1] * 0.5;
        let size_x = (build_volume_mm[0] / step).ceil() as usize;
        let size_y = (build_volume_mm[1] / step).ceil() as usize;
        let size_z = (build_volume_mm[2] / step).ceil() as usize;
        let mut grid = Self {
            step,
            half_x,
            half_y,
            size_x,
            size_y,
            size_z,
            occupied: vec![false; size_x.saturating_mul(size_y).saturating_mul(size_z)],
        };
        for triangle in &model.triangles {
            let min_x = triangle
                .0
                .iter()
                .map(|point| point.x)
                .fold(f64::INFINITY, f64::min)
                - radius;
            let max_x = triangle
                .0
                .iter()
                .map(|point| point.x)
                .fold(f64::NEG_INFINITY, f64::max)
                + radius;
            let min_y = triangle
                .0
                .iter()
                .map(|point| point.y)
                .fold(f64::INFINITY, f64::min)
                - radius;
            let max_y = triangle
                .0
                .iter()
                .map(|point| point.y)
                .fold(f64::NEG_INFINITY, f64::max)
                + radius;
            let min_z = triangle
                .0
                .iter()
                .map(|point| point.z)
                .fold(f64::INFINITY, f64::min)
                - radius;
            let max_z = triangle
                .0
                .iter()
                .map(|point| point.z)
                .fold(f64::NEG_INFINITY, f64::max)
                + radius;
            let Some((first_x, last_x)) = grid.index_range(min_x, max_x, -half_x, size_x) else {
                continue;
            };
            let Some((first_y, last_y)) = grid.index_range(min_y, max_y, -half_y, size_y) else {
                continue;
            };
            let Some((first_z, last_z)) = grid.index_range(min_z, max_z, 0.0, size_z) else {
                continue;
            };
            let voxel_reach = radius + step * 3.0_f64.sqrt() * 0.5;
            let voxel_reach_squared = voxel_reach * voxel_reach;
            for z in first_z..=last_z {
                for y in first_y..=last_y {
                    let row = (z * size_y + y) * size_x;
                    for x in first_x..=last_x {
                        if grid.occupied[row + x] {
                            continue;
                        }
                        let center = Vec3 {
                            x: -half_x + (x as f64 + 0.5) * step,
                            y: -half_y + (y as f64 + 0.5) * step,
                            z: (z as f64 + 0.5) * step,
                        };
                        if point_triangle_distance_squared(center, *triangle) <= voxel_reach_squared
                        {
                            grid.occupied[row + x] = true;
                        }
                    }
                }
            }
        }
        grid
    }

    fn index_range(
        &self,
        minimum: f64,
        maximum: f64,
        origin: f64,
        size: usize,
    ) -> Option<(usize, usize)> {
        if size == 0 || maximum < origin || minimum > origin + size as f64 * self.step {
            return None;
        }
        let first = ((minimum - origin) / self.step).floor().max(0.0) as usize;
        let last = ((maximum - origin) / self.step)
            .floor()
            .clamp(0.0, size.saturating_sub(1) as f64) as usize;
        Some((first.min(size - 1), last))
    }

    fn planar_path(&self, start: Vec3, end: Vec3, maximum_expansions: usize) -> Option<Vec<Vec3>> {
        let start_cell = self.planar_cell(start)?;
        let end_cell = self.planar_cell(end)?;
        let z = (start.z / self.step).floor() as usize;
        if z >= self.size_z {
            return None;
        }
        let cell_count = self.size_x.checked_mul(self.size_y)?;
        let start_id = start_cell.1 * self.size_x + start_cell.0;
        let end_id = end_cell.1 * self.size_x + end_cell.0;
        let mut scores = vec![usize::MAX; cell_count];
        let mut parents = vec![usize::MAX; cell_count];
        let mut open = BinaryHeap::<Reverse<(usize, usize)>>::new();
        scores[start_id] = 0;
        open.push(Reverse((planar_heuristic(start_cell, end_cell), start_id)));
        let mut expansions = 0;
        while let Some(Reverse((estimated, id))) = open.pop() {
            let x = id % self.size_x;
            let y = id / self.size_x;
            let score = scores[id];
            if score == usize::MAX
                || estimated > score.saturating_add(planar_heuristic((x, y), end_cell))
            {
                continue;
            }
            if id == end_id {
                let mut ids = vec![id];
                let mut cursor = id;
                while cursor != start_id {
                    cursor = parents[cursor];
                    if cursor == usize::MAX {
                        return None;
                    }
                    ids.push(cursor);
                }
                ids.reverse();
                let mut points = Vec::new();
                points.push(start);
                for cells in ids.windows(3) {
                    let first = (cells[0] % self.size_x, cells[0] / self.size_x);
                    let middle = (cells[1] % self.size_x, cells[1] / self.size_x);
                    let last = (cells[2] % self.size_x, cells[2] / self.size_x);
                    let before = (
                        middle.0 as isize - first.0 as isize,
                        middle.1 as isize - first.1 as isize,
                    );
                    let after = (
                        last.0 as isize - middle.0 as isize,
                        last.1 as isize - middle.1 as isize,
                    );
                    if before != after {
                        points.push(Vec3 {
                            x: -self.half_x + (middle.0 as f64 + 0.5) * self.step,
                            y: -self.half_y + (middle.1 as f64 + 0.5) * self.step,
                            z: start.z,
                        });
                    }
                }
                points.push(end);
                return Some(compact_path(points));
            }
            expansions += 1;
            if expansions > maximum_expansions {
                return None;
            }
            for y_offset in -1_isize..=1 {
                for x_offset in -1_isize..=1 {
                    if x_offset == 0 && y_offset == 0 {
                        continue;
                    }
                    let next_x = x as isize + x_offset;
                    let next_y = y as isize + y_offset;
                    if next_x < 0
                        || next_y < 0
                        || next_x as usize >= self.size_x
                        || next_y as usize >= self.size_y
                    {
                        continue;
                    }
                    let next_x = next_x as usize;
                    let next_y = next_y as usize;
                    let next_id = next_y * self.size_x + next_x;
                    if next_id != end_id
                        && self.occupied[(z * self.size_y + next_y) * self.size_x + next_x]
                    {
                        continue;
                    }
                    let movement = if x_offset == 0 || y_offset == 0 {
                        10
                    } else {
                        14
                    };
                    let next_score = score.saturating_add(movement);
                    if next_score < scores[next_id] {
                        scores[next_id] = next_score;
                        parents[next_id] = id;
                        open.push(Reverse((
                            next_score.saturating_add(planar_heuristic((next_x, next_y), end_cell)),
                            next_id,
                        )));
                    }
                }
            }
        }
        None
    }

    fn planar_cell(&self, point: Vec3) -> Option<(usize, usize)> {
        let x = ((point.x + self.half_x) / self.step).floor() as isize;
        let y = ((point.y + self.half_y) / self.step).floor() as isize;
        (x >= 0 && y >= 0 && (x as usize) < self.size_x && (y as usize) < self.size_y)
            .then_some((x as usize, y as usize))
    }
}

fn planar_heuristic(first: (usize, usize), second: (usize, usize)) -> usize {
    let dx = first.0.abs_diff(second.0);
    let dy = first.1.abs_diff(second.1);
    let diagonal = dx.min(dy);
    diagonal * 14 + (dx.max(dy) - diagonal) * 10
}

impl<'a> CollisionIndex<'a> {
    fn new(model: &'a Mesh) -> Self {
        Self {
            tree: super::spatial::TriangleIndex::new(model),
        }
    }

    fn capsule_clear(&self, start: Vec3, end: Vec3, radius: f64) -> bool {
        let radius = radius.max(0.0);
        // Tangency at the configured clearance is legal. Avoid rejecting an
        // entire short-tip tree due to roundoff when distance == radius.
        let radius_squared = (radius - 1.0e-7).max(0.0).powi(2);
        !self.tree.any_hit(start, end, radius, |triangle| {
            segment_triangle_distance_squared(start, end, triangle) <= radius_squared
        })
    }

    // Check the collision envelope along the exposed link. At the contact,
    // the resin tip may touch neighbouring facets of the same edge or corner.
    // Even there its centreline must reach the intended face first.
    fn contact_link_clear(
        &self,
        shoulder: Vec3,
        contact: Vec3,
        normal: Vec3,
        radii: [f64; 2],
    ) -> bool {
        let [shoulder_radius, contact_radius] = radii;
        let radius = shoulder_radius.max(contact_radius);
        let from_contact = subtract(shoulder, contact);
        if dot(from_contact, normal) <= 1.0e-7 {
            return false;
        }
        let length = distance(shoulder, contact);
        let exposed = ((length - shoulder_radius * 1.5)
            / (length - (shoulder_radius - contact_radius) * 1.5).max(length * 1.0e-6))
            .clamp(0.0, 1.0);
        let axis = subtract(contact, shoulder);
        let parts = if shoulder_radius == contact_radius { 1 } else { 4 };
        let endpoint_tolerance = 1.0e-5 / length;
        !self.tree.any_hit(shoulder, contact, radius, |triangle| {
            let early_hit = triangle_intersection_fraction(shoulder, contact, triangle)
                .is_some_and(|fraction| fraction < 1.0 - endpoint_tolerance);
            early_hit
                || (0..parts).any(|part| {
                    let a = exposed * f64::from(part) / f64::from(parts);
                    let b = exposed * f64::from(part + 1) / f64::from(parts);
                    let radius = shoulder_radius
                        + (contact_radius - shoulder_radius)
                            * if shoulder_radius > contact_radius { a } else { b };
                    segment_triangle_distance_squared(
                        add_scaled(shoulder, axis, a),
                        add_scaled(shoulder, axis, b),
                        triangle,
                    ) < radius * radius
                })
        })
    }
}

#[cfg(test)]
pub(crate) fn generate_supports(
    model: &Mesh,
    config: &SupportConfig,
    build_volume_mm: [f64; 3],
    layer_height_mm: f64,
) -> Result<GeneratedSupports> {
    generate_supports_with_layers(model, config, build_volume_mm, layer_height_mm, None)
}

pub(crate) fn generate_supports_with_layers(
    model: &Mesh,
    config: &SupportConfig,
    build_volume_mm: [f64; 3],
    layer_height_mm: f64,
    layers: Option<&[LayerSlice]>,
) -> Result<GeneratedSupports> {
    generate_supports_cached(
        model,
        config,
        build_volume_mm,
        layer_height_mm,
        layers,
        &mut SupportCache::default(),
    )
}

pub(super) fn generate_supports_cached(
    model: &Mesh,
    config: &SupportConfig,
    build_volume_mm: [f64; 3],
    layer_height_mm: f64,
    layers: Option<&[LayerSlice]>,
    cache: &mut SupportCache,
) -> Result<GeneratedSupports> {
    super::live::check_cancelled()?;
    if !config.enabled {
        return Ok(GeneratedSupports {
            mesh: Mesh { triangles: vec![] },
            base_triangle_count: 0,
            raft_holes: Vec::new(),
            count: 0,
            warnings: vec![],
        });
    }
    let effective_config = config.with_workshop_parameters();
    let config = &effective_config;
    let mut index = cache.index.take();
    let result = super::spatial::with_cached_index(model, &mut index, || {
        generate_supports_cached_inner(
            model,
            config,
            build_volume_mm,
            layer_height_mm,
            layers,
            cache,
        )
    });
    cache.index = index;
    result
}

fn generate_supports_cached_inner(
    model: &Mesh,
    config: &SupportConfig,
    build_volume_mm: [f64; 3],
    layer_height_mm: f64,
    layers: Option<&[LayerSlice]>,
    cache: &mut SupportCache,
) -> Result<GeneratedSupports> {
    super::live::check_cancelled()?;
    if !config.enabled {
        return Ok(GeneratedSupports {
            mesh: Mesh {
                triangles: Vec::new(),
            },
            base_triangle_count: 0,
            raft_holes: Vec::new(),
            count: 0,
            warnings: Vec::new(),
        });
    }

    let mut timings = super::timing::Timings::new("supports");
    let mut core_key = serde_json::to_value(config).expect("support config");
    // Braces and raft shape do not affect routes/contact selection. Outset
    // DOES constrain root candidates, so it deliberately stays in this key.
    for field in [
        "reinforcement_enabled",
        "reinforcement_pattern",
        "reinforcement_interval_mm",
        "reinforcement_max_span_mm",
        "reinforcement_thickness_mm",
        "bracing_angle_deg",
        "minimum_bracing_height_mm",
        "raft_shape",
        "raft_edge_bevel_mm",
    ] {
        core_key.as_object_mut().unwrap().remove(field);
    }
    if let Some(workshop) = core_key
        .get_mut("workshop")
        .and_then(|value| value.as_object_mut())
    {
        for field in [
            "crsEnabled",
            "crsStartHeight",
            "crsWidth",
            "crsAngle",
            "crsInterval",
            "basePlateType",
            "baseSlotAngle",
            "baseEnableHoles",
            "baseHoleRadius",
            "baseHoleInterval",
            "baseHoleEdgeNum",
            "honeycombPerforation",
            "isReinforceSingleTreeEnable",
            "reinforceSingleTreeHeight",
            "reinforceSingleTreeMaxHorizontalDis",
        ] {
            workshop.remove(field);
        }
    }
    cache.core_hit = cache.core.as_ref().is_some_and(|(key, _)| *key == core_key);
    if cache.core_hit {
        cache.analysis_hit = true;
        cache.samples_hit = true;
        return finish_supports(
            model,
            config,
            build_volume_mm,
            &cache.core.as_ref().unwrap().1,
        );
    }
    cache.core = None;
    let mut analysis = cache.analysis(model, layers, config, layer_height_mm)?;
    timings.lap("layer risk analysis");
    let mut contacts = config
        .manual_points
        .iter()
        .cloned()
        .map(|point| CandidateContact {
            point,
            // Manual API points have no surface reference. Preserve their
            // historical vertical contact axis; automatic contacts carry the
            // measured mesh normal below.
            surface_normal: downward_normal(),
            automatic: false,
            mandatory: true,
            risk: 1.0,
        })
        .collect::<Vec<_>>();
    contacts.append(&mut analysis.contacts);
    if config.auto_generate {
        contacts.extend(cache.samples(model, config, analysis.load_factor)?);
    }
    let sampled_contact_count = contacts.len();
    timings.lap("sample contacts");
    contacts.sort_by(|left, right| {
        right
            .mandatory
            .cmp(&left.mandatory)
            .then_with(|| right.risk.total_cmp(&left.risk))
            .then_with(|| left.point.contact_mm[2].total_cmp(&right.point.contact_mm[2]))
            .then_with(|| left.point.contact_mm[0].total_cmp(&right.point.contact_mm[0]))
            .then_with(|| left.point.contact_mm[1].total_cmp(&right.point.contact_mm[1]))
    });
    let support_clearance = (config.tip_diameter_mm * 0.5).max(config.collision_clearance_mm);
    let contact_spacing = effective_contact_spacing(config);
    let tree = uses_tree(config);
    let minimum_xy_distance = if tree {
        config
            .minimum_support_spacing_mm
            .max(config.tip_diameter_mm * 1.5)
    } else {
        contact_spacing.max(config.base_diameter_mm + support_clearance)
    };
    contacts = separate_contacts(
        contacts,
        minimum_xy_distance,
        tree.then_some(
            (config.tip_height_mm * 1.5)
                .max(config.trunk_diameter_mm)
                .max(1.0),
        ),
    );
    let mandatory_contact_count =
        contacts.iter().filter(|contact| contact.mandatory).count() + analysis.unresolved_islands;
    let separated_contact_count = contacts.len();

    let needs_surface_query = (config.workshop.is_some() && !contacts.is_empty())
        || contacts
            .iter()
            .any(|contact| (contact.automatic && !tree) || !contact.automatic);
    let surface_index = needs_surface_query.then(|| CollisionIndex::new(model));
    let minimum_z = if needs_surface_query {
        model.bounds().0.z
    } else {
        0.0
    };

    let platform_top = foundation_top(config);
    let mut triangles = Vec::new();
    let mut reinforcement_columns = Vec::<SupportColumn>::new();
    let mut retained = Vec::<SupportAnchor>::new();
    for support in contacts {
        super::live::check_cancelled()?;
        let point = support.point;
        let contact = Vec3 {
            x: point.contact_mm[0],
            y: point.contact_mm[1],
            z: point.contact_mm[2],
        };
        if !contact.x.is_finite() || !contact.y.is_finite() || !contact.z.is_finite() {
            return Err(Error::InvalidModel(
                "support contact contains a non-finite coordinate".into(),
            ));
        }
        let surface_normal = if support.automatic {
            support.surface_normal
        } else {
            surface_index
                .as_ref()
                .and_then(|index| {
                    nearest_surface_normal(
                        &index.tree,
                        contact,
                        (config.tip_diameter_mm * 0.5)
                            .max(config.collision_clearance_mm)
                            .max(0.05),
                    )
                })
                .unwrap_or(support.surface_normal)
        };
        // A branch contact is routed against the spatial collision index later;
        // scanning every triangle here as well made dense meshes quadratic.
        let shoulder = contact_shoulder(contact, surface_normal, config);
        if let Some(workshop) = config.workshop.as_ref()
            && support.automatic
            && surface_index.as_ref().is_some_and(|index| {
                let diameter = if workshop.top_ball_contact {
                    workshop
                        .top_ball_diameter_mm
                        .max(workshop.top_contact_width_mm)
                } else {
                    workshop.top_contact_width_mm
                };
                !index.contact_link_clear(
                    shoulder,
                    contact,
                    surface_normal,
                    [workshop.branch_top_width_mm * 0.5, diameter * 0.5],
                )
            })
        {
            continue;
        }
        let obstructed = if support.automatic && tree {
            None
        } else {
            surface_index.as_ref().and_then(|index| {
                highest_surface_below(&index.tree, minimum_z, contact.x, contact.y, contact.z)
            })
        };
        let mut root = Vec3 {
            x: shoulder.x,
            y: shoulder.y,
            z: platform_top,
        };
        let base_z = if support.automatic {
            if !tree && obstructed.is_some() {
                let Some(found) = surface_index.as_ref().and_then(|index| {
                    find_inclined_pillar_root(
                        index,
                        contact,
                        surface_normal,
                        config,
                        build_volume_mm,
                        platform_top,
                    )
                }) else {
                    continue;
                };
                root = found;
            }
            0.0
        } else {
            point.base_z_mm.unwrap_or_else(|| obstructed.unwrap_or(0.0))
        };
        let base_z = if base_z <= 1.0e-6 {
            platform_top
        } else {
            base_z
        };
        if base_z < -1.0e-6
            || contact.z - base_z < config.min_height_mm
            || contact.z - base_z > config.max_height_mm
        {
            continue;
        }
        let base_z = base_z.max(0.0);
        if !tree {
            let scaled = support_config_for_risk(config, support.risk, analysis.load_factor);
            if (root.x - contact.x).hypot(root.y - contact.y) > 1.0e-7 {
                append_inclined_pillar(&mut triangles, root, contact, surface_normal, &scaled);
            } else {
                append_pillar_normal(&mut triangles, contact, surface_normal, base_z, &scaled);
            }
            if base_z <= platform_top + 1.0e-6 {
                reinforcement_columns.push(SupportColumn {
                    center: Vec3 { z: 0.0, ..root },
                    bottom_z: base_z + config.base_height_mm,
                    top_z: shoulder.z.max(base_z + config.base_height_mm),
                });
            }
        }
        retained.push(SupportAnchor {
            contact,
            surface_normal,
            base_z,
            automatic: support.automatic,
            mandatory: support.mandatory,
            risk: support.risk,
        });
    }
    timings.lap("filter contacts");
    let (count, mandatory_routed) = if tree {
        append_branch_forest(
            &mut triangles,
            model,
            &retained,
            config,
            build_volume_mm,
            layer_height_mm,
            &mut reinforcement_columns,
        )
    } else {
        (
            retained.len(),
            retained.iter().filter(|s| s.mandatory).count(),
        )
    };
    timings.lap("route and build");
    super::live::check_cancelled()?;
    if std::env::var_os("ANYCUBIC_SUPPORT_DIAGNOSTICS").is_some() {
        eprintln!(
            "Support routing: {sampled_contact_count} sampled, {separated_contact_count} separated, {} eligible, {count} routed",
            retained.len()
        );
    }
    let core = std::sync::Arc::new(SupportCore {
        triangles,
        columns: reinforcement_columns,
        count,
        mandatory_routed,
        mandatory_contact_count,
        warnings: analysis.warnings,
    });
    let result = finish_supports(model, config, build_volume_mm, &core)?;
    super::live::check_cancelled()?;
    cache.core = Some((core_key, core));
    Ok(result)
}

fn finish_supports(
    model: &Mesh,
    config: &SupportConfig,
    build_volume_mm: [f64; 3],
    core: &SupportCore,
) -> Result<GeneratedSupports> {
    let mut timings = super::timing::Timings::new("support finishing");
    let mut triangles = core.triangles.clone();
    let mut columns = core.columns.clone();
    let mut raft_holes = Vec::new();
    let mut warnings = core.warnings.clone();
    let count = core.count;
    let mandatory_routed = core.mandatory_routed;
    let mandatory_contact_count = core.mandatory_contact_count;
    if count > 0 {
        append_single_tree_reinforcements(
            &mut triangles,
            model,
            &mut columns,
            config,
            build_volume_mm,
        );
        if config.base_type == SupportBaseType::Raft && !columns.is_empty() {
            raft_holes =
                append_support_platform(&mut triangles, model, &columns, config, build_volume_mm)?;
        }
        if config.reinforcement_enabled {
            append_reinforcements(&mut triangles, model, &core.columns, config);
        }
    }
    timings.lap("platform and reinforcement");
    if config.validate_support_printability {
        let before = triangles.len();
        triangles.retain(|triangle| {
            triangle
                .0
                .iter()
                .all(|point| point.x.is_finite() && point.y.is_finite() && point.z.is_finite())
                && triangle_area(*triangle) > 1.0e-12
        });
        if triangles.len() != before {
            warnings.push(format!(
                "support validation removed {} degenerate/non-finite triangles",
                before - triangles.len()
            ));
        }
        if mandatory_routed < mandatory_contact_count {
            warnings.push(format!(
                "support validation: only {mandatory_routed}/{mandatory_contact_count} mandatory contacts routed; inspect islands and adjust orientation, lift or branch reach/angle before printing"
            ));
        }
    }
    Ok(GeneratedSupports {
        count,
        mesh: Mesh { triangles },
        base_triangle_count: 0,
        raft_holes,
        warnings,
    })
}

/// Photon Workshop stores tall isolated-trunk reinforcement as a synthetic
/// ground tree with `isReinForceSingleTree=true`, a `connectTreeSet` target and
/// no SupportTip of its own (verified in Final_Print/9.11.pwscene).  Recreate
/// that observable topology: add one collision-free companion trunk near an
/// isolated tall column and connect the pair before adding the general braces.
/// Candidate direction/tie-breaking remains a native approximation because
/// the DLL's complete ordering has not been recovered.
fn append_single_tree_reinforcements(
    output: &mut Vec<Triangle>,
    model: &Mesh,
    columns: &mut Vec<SupportColumn>,
    config: &SupportConfig,
    build_volume_mm: [f64; 3],
) {
    let Some(workshop) = config.workshop.as_ref() else {
        return;
    };
    if !workshop.reinforce_single_support || workshop.reinforce_single_support_spacing_mm <= 0.0 {
        return;
    }
    let originals = columns.clone();
    let spacing = workshop.reinforce_single_support_spacing_mm;
    let spacing_squared = spacing * spacing;
    let root_radius = workshop.trunk_bottom_width_mm * 0.5;
    let top_radius = workshop.trunk_top_width_mm * 0.5;
    let collision_radius = root_radius + workshop.min_spacing_from_model_mm;
    let half_x = build_volume_mm[0] * 0.5;
    let half_y = build_volume_mm[1] * 0.5;
    let collision = CollisionIndex::new(model);
    let directions = [
        (1.0, 0.0),
        (0.0, 1.0),
        (-1.0, 0.0),
        (0.0, -1.0),
        (
            std::f64::consts::FRAC_1_SQRT_2,
            std::f64::consts::FRAC_1_SQRT_2,
        ),
        (
            -std::f64::consts::FRAC_1_SQRT_2,
            std::f64::consts::FRAC_1_SQRT_2,
        ),
        (
            -std::f64::consts::FRAC_1_SQRT_2,
            -std::f64::consts::FRAC_1_SQRT_2,
        ),
        (
            std::f64::consts::FRAC_1_SQRT_2,
            -std::f64::consts::FRAC_1_SQRT_2,
        ),
    ];
    for column in &originals {
        let height = column.top_z - column.bottom_z;
        if height + 1.0e-9 < workshop.reinforce_single_support_height_mm
            || originals.iter().any(|other| {
                (other.center.x - column.center.x).powi(2)
                    + (other.center.y - column.center.y).powi(2)
                    <= spacing_squared
                    && (other.center.x - column.center.x).abs()
                        + (other.center.y - column.center.y).abs()
                        > 1.0e-7
            })
        {
            continue;
        }
        for (dx, dy) in directions {
            let center = Vec3 {
                x: column.center.x + dx * spacing,
                y: column.center.y + dy * spacing,
                z: 0.0,
            };
            if center.x - root_radius < -half_x
                || center.x + root_radius > half_x
                || center.y - root_radius < -half_y
                || center.y + root_radius > half_y
                || columns.iter().any(|existing| {
                    (existing.center.x - center.x).hypot(existing.center.y - center.y)
                        < root_radius * 2.0
                })
            {
                continue;
            }
            let bottom = foundation_top(config);
            let top = column.top_z.min(build_volume_mm[2]);
            let start = Vec3 {
                z: bottom,
                ..center
            };
            let end = Vec3 { z: top, ..center };
            if top <= bottom + 1.0e-6 || !collision.capsule_clear(start, end, collision_radius) {
                continue;
            }
            let brace_radius = config.reinforcement_thickness_mm * std::f64::consts::FRAC_1_SQRT_2;
            let rise = spacing * config.bracing_angle_deg.to_radians().tan();
            let brace_top = top - brace_radius;
            let brace_end = Vec3 {
                z: brace_top,
                ..center
            };
            let brace_start = Vec3 {
                z: brace_top - rise,
                ..column.center
            };
            if brace_start.z < column.bottom_z + brace_radius
                || !collision.capsule_clear(brace_start, brace_end, brace_radius)
            {
                continue;
            }
            append_diagonal_partition(
                output,
                brace_start,
                brace_end,
                config.reinforcement_thickness_mm,
            );
            append_tiered_solid(
                output,
                center.x,
                center.y,
                &[(bottom, root_radius), (top, top_radius)],
                config.radial_segments.max(6) as usize,
                0.0,
            );
            columns.push(SupportColumn {
                center,
                bottom_z: bottom,
                top_z: top,
            });
            break;
        }
    }
}

fn separate_contacts(
    contacts: Vec<CandidateContact>,
    minimum_distance: f64,
    vertical_separation: Option<f64>,
) -> Vec<CandidateContact> {
    let mut retained = Vec::<CandidateContact>::new();
    let mut cells = HashMap::<GridKey, Vec<usize>>::new();
    let minimum_squared = minimum_distance * minimum_distance;
    for contact in contacts {
        let x = contact.point.contact_mm[0];
        let y = contact.point.contact_mm[1];
        let z = contact.point.contact_mm[2];
        let cell = GridKey(
            (x / minimum_distance).floor() as i64,
            (y / minimum_distance).floor() as i64,
        );
        let collides = (-1..=1).any(|x_offset| {
            (-1..=1).any(|y_offset| {
                cells
                    .get(&GridKey(cell.0 + x_offset, cell.1 + y_offset))
                    .into_iter()
                    .flatten()
                    .any(|index| {
                        let other = &retained[*index];
                        if contact.mandatory && other.mandatory {
                            return false;
                        }
                        let xy_collision = (x - other.point.contact_mm[0]).powi(2)
                            + (y - other.point.contact_mm[1]).powi(2)
                            < minimum_squared;
                        let z_collision = vertical_separation.is_none_or(|minimum_z| {
                            (z - other.point.contact_mm[2]).abs() < minimum_z
                        });
                        xy_collision && z_collision
                    })
            })
        });
        if !collides {
            cells.entry(cell).or_default().push(retained.len());
            retained.push(contact);
        }
    }
    retained
}

#[derive(Debug)]
struct TreeRoute {
    root: Vec3,
    paths: Vec<Vec<Vec3>>,
    contact_indices: Vec<usize>,
    load: f64,
}

#[derive(Clone, Copy)]
struct SupportSpan {
    start: Vec3,
    end: Vec3,
    radius: f64,
}

impl SupportSpan {
    const GAP_MM: f64 = 0.08;

    fn new(start: Vec3, end: Vec3, radius: f64) -> Self {
        Self { start, end, radius }
    }

    fn collides(self, other: Self) -> bool {
        segment_segment_distance_squared(self.start, self.end, other.start, other.end)
            < (self.radius + other.radius + Self::GAP_MM).powi(2)
    }

    fn cells(self, extra: f64) -> impl Iterator<Item = [i64; 3]> {
        const CELL_MM: f64 = 5.0;
        let padding = self.radius + extra;
        let cell = |value: f64| (value / CELL_MM).floor() as i64;
        let left = self.start.min(self.end);
        let right = self.start.max(self.end);
        let [x0, y0, z0] = [left.x, left.y, left.z].map(|value| cell(value - padding));
        let [x1, y1, z1] = [right.x, right.y, right.z].map(|value| cell(value + padding));
        (x0..=x1).flat_map(move |x| (y0..=y1).flat_map(move |y| (z0..=z1).map(move |z| [x, y, z])))
    }
}

#[derive(Default)]
struct SupportObstacles {
    spans: Vec<SupportSpan>,
    cells: HashMap<[i64; 3], Vec<usize>>,
}

impl SupportObstacles {
    fn insert(&mut self, span: SupportSpan) {
        let i = self.spans.len();
        self.spans.push(span);
        for cell in span.cells(0.0) {
            self.cells.entry(cell).or_default().push(i);
        }
    }

    fn clear(&self, span: SupportSpan) -> bool {
        !span.cells(SupportSpan::GAP_MM).any(|cell| {
            self.cells
                .get(&cell)
                .is_some_and(|indices| indices.iter().any(|&i| span.collides(self.spans[i])))
        })
    }
}

fn trunk_spans(root: Vec3, top: Vec3, config: &SupportConfig) -> [SupportSpan; 2] {
    let foot_top = Vec3 {
        z: (root.z + config.base_height_mm).min(top.z),
        ..root
    };
    [
        SupportSpan::new(root, foot_top, config.base_diameter_mm * 0.5),
        SupportSpan::new(foot_top, top, config.branch_max_trunk_diameter_mm * 0.5),
    ]
}

fn tip_span(shoulder: Vec3, anchor: SupportAnchor, config: &SupportConfig) -> SupportSpan {
    let radius = config
        .workshop
        .as_ref()
        .map_or(config.tip_diameter_mm * 0.5, |w| {
            let contact = if w.top_ball_contact {
                w.top_contact_width_mm.max(w.top_ball_diameter_mm)
            } else {
                w.top_contact_width_mm
            };
            w.branch_top_width_mm.max(contact) * 0.5
        });
    SupportSpan::new(shoulder, anchor.contact, radius)
}

// The flare radius also bounds the rounded connector used by emit_tree_route.
fn branch_flare_radius(config: &SupportConfig) -> f64 {
    config.trunk_diameter_mm.max(config.branch_diameter_mm) * 0.55
}

fn branch_flare_fraction(start: Vec3, end: Vec3, radius: f64) -> f64 {
    ((radius * 1.8) / distance(start, end)).min(0.65)
}

fn arm_spans(path: &[Vec3], anchor: SupportAnchor, config: &SupportConfig) -> Vec<SupportSpan> {
    let branch = config
        .workshop
        .as_ref()
        .map_or(config.branch_diameter_mm, |w| {
            w.branch_bottom_width_mm.max(w.branch_top_width_mm)
        })
        .min(config.trunk_diameter_mm)
        * 0.5;
    let mut spans = Vec::with_capacity(path.len() + 1);
    if let [start, end, ..] = *path {
        let flare = branch_flare_radius(config);
        let flare_end = add_scaled(
            start,
            subtract(end, start),
            branch_flare_fraction(start, end, flare),
        );
        spans.push(SupportSpan::new(start, flare_end, flare.max(branch)));
        // The mesh tapers from the trunk radius to the arm shoulder after the flare.
        spans.push(SupportSpan::new(
            flare_end,
            end,
            config.trunk_diameter_mm * 0.5,
        ));
        spans.extend(
            path[1..]
                .windows(2)
                .map(|edge| SupportSpan::new(edge[0], edge[1], branch)),
        );
    }
    if let Some(&shoulder) = path.last() {
        spans.push(tip_span(shoulder, anchor, config));
    }
    spans
}

// Siblings are allowed to join through the shared trunk. Outside its immediate
// collar their volumes must clear one another, including their contact tips.
fn exposed_arm_spans(
    path: &[Vec3],
    anchor: SupportAnchor,
    config: &SupportConfig,
) -> Vec<SupportSpan> {
    let mut spans = arm_spans(path, anchor, config);
    if let [start, _, ..] = *path {
        let collar = config.branch_max_trunk_diameter_mm * 0.5 + branch_flare_radius(config);
        let horizontal = |point: Vec3| (point.x - start.x).hypot(point.y - start.y);
        let tip = spans.pop().expect("arm with shoulder");
        spans.retain_mut(|span| {
            if horizontal(span.end) <= collar {
                return false;
            }
            let before = horizontal(span.start);
            if before < collar {
                let offset = subtract(span.end, span.start);
                span.start = add_scaled(
                    span.start,
                    offset,
                    (collar - before) / offset.x.hypot(offset.y),
                );
            }
            true
        });
        spans.push(tip);
    }
    spans
}

/// Builds deterministic collision-aware trees. Contacts first try a root
/// directly below their cluster, on the platform. Alternative roots stay in a
/// small neighbourhood around that projected point. Every emitted segment is
/// collision-tested later, so root discovery must not require an imaginary
/// vertical column all the way through the model: that rule displaced roots to
/// platform corners and produced long branches around the back of a part.
fn append_branch_forest(
    output: &mut Vec<Triangle>,
    model: &Mesh,
    supports: &[SupportAnchor],
    config: &SupportConfig,
    build_volume_mm: [f64; 3],
    layer_height_mm: f64,
    reinforcement_columns: &mut Vec<SupportColumn>,
) -> (usize, usize) {
    let mut count = 0;
    let mut mandatory_routed = 0;
    let mut obstacles = SupportObstacles::default();
    // Explicit/manual contacts retain their requested base semantics. They are
    // not silently moved to a different point on the build plate.
    for support in supports.iter().filter(|support| !support.automatic) {
        mandatory_routed += usize::from(support.mandatory);
        append_pillar_normal(
            output,
            support.contact,
            support.surface_normal,
            support.base_z,
            config,
        );
        if config.workshop.is_some() {
            let shoulder = contact_shoulder(support.contact, support.surface_normal, config);
            for span in trunk_spans(
                Vec3 {
                    z: support.base_z,
                    ..shoulder
                },
                shoulder,
                config,
            ) {
                obstacles.insert(span);
            }
            obstacles.insert(tip_span(shoulder, *support, config));
        }
        if support.base_z <= foundation_top(config) + 1.0e-6 {
            let shoulder = contact_shoulder(support.contact, support.surface_normal, config);
            reinforcement_columns.push(SupportColumn {
                center: Vec3 { z: 0.0, ..shoulder },
                bottom_z: support.base_z + config.base_height_mm,
                top_z: shoulder.z.max(support.base_z + config.base_height_mm),
            });
        }
        count += 1;
    }

    let contact_spacing = effective_contact_spacing(config);
    let mut timings = super::timing::Timings::new("trees");
    let model_minimum_z = model.bounds().0.z;
    let mut collision = CollisionIndex::new(model);
    timings.lap("collision index");
    let root_pool = build_tree_root_pool(&mut collision, model, config, build_volume_mm);
    timings.lap("root pool");
    if root_pool.is_empty() {
        return (count, mandatory_routed);
    }
    let routing_clearance = (config.tip_diameter_mm * 0.5).max(config.collision_clearance_mm);
    let routing_radius =
        (config.branch_diameter_mm * 0.5).max(config.tip_diameter_mm * 0.5) + routing_clearance;
    let routing_grid = RoutingGrid::new(model, build_volume_mm, routing_radius, contact_spacing);
    timings.lap("routing grid");
    let mut used_roots = Vec::<Vec3>::new();
    let mut assigned = vec![false; supports.len()];
    if let Some(workshop) = &config.workshop {
        let rules = super::workshop::MergeRules {
            anchor_distance_mm: workshop.anchor_distance_mm as f32,
            minimum_branch_angle_deg: workshop.branch_min_angle_deg as f32,
            maximum_branches: workshop.max_branch_number,
            merge_position_drop_mm: workshop.branch_max_start_height_mm as f32,
        };
        let radii = rules.search_radii_mm().map(f64::from);
        let cell = |p: Vec3| {
            [
                (p.x / radii[0]).floor() as i64,
                (p.y / radii[0]).floor() as i64,
                (p.z / radii[0]).floor() as i64,
            ]
        };
        let shoulders = supports
            .iter()
            .map(|s| contact_shoulder(s.contact, s.surface_normal, config))
            .collect::<Vec<_>>();
        let mut neighbors = HashMap::<[i64; 3], Vec<usize>>::new();
        for (i, support) in supports.iter().enumerate() {
            if support.automatic {
                neighbors.entry(cell(shoulders[i])).or_default().push(i);
            }
        }
        for radius in radii {
            for (seed, &origin) in shoulders.iter().enumerate() {
                if super::live::is_cancelled() {
                    return (count, mandatory_routed);
                }
                if assigned[seed] || !supports[seed].automatic {
                    continue;
                }
                let [x, y, z] = cell(origin);
                let mut group = Vec::new();
                for dx in -1..=1 {
                    for dy in -1..=1 {
                        for dz in -1..=1 {
                            if let Some(bucket) = neighbors.get(&[x + dx, y + dy, z + dz]) {
                                group.extend(bucket.iter().copied().filter(|&i| {
                                    !assigned[i] && distance(shoulders[i], origin) <= radius
                                }));
                            }
                        }
                    }
                }
                if group.len() < 2 {
                    continue;
                }
                group.sort_by(|&a, &b| {
                    distance(shoulders[a], origin)
                        .total_cmp(&distance(shoulders[b], origin))
                        .then_with(|| a.cmp(&b))
                });
                group.truncate(rules.maximum_branches as usize + 1);
                if let Some(route) = workshop_local_merge(
                    &rules,
                    &group,
                    &shoulders,
                    supports,
                    config,
                    build_volume_mm,
                    &collision,
                    &used_roots,
                    &obstacles,
                    layer_height_mm,
                ) {
                    for &i in &route.contact_indices {
                        assigned[i] = true;
                        mandatory_routed += usize::from(supports[i].mandatory);
                    }
                    push_tree_route(
                        output,
                        &route,
                        supports,
                        config,
                        reinforcement_columns,
                        &collision,
                    );
                    register_workshop_route(&mut obstacles, &route, supports, config);
                    used_roots.push(route.root);
                    count += route.contact_indices.len();
                }
            }
        }
    }
    // FUN_18007cec0 starts local merge discovery at 4*anchorDistance and
    // repeats at half radii.  `shpMergePosDropDis` is a vertical merge-drop
    // limit, not an XY grouping radius; the old reconstruction incorrectly
    // used it here and then admitted branch_max_children^2 contacts.
    let branch_radius = config
        .branch_max_distance_mm
        .min(contact_spacing * 4.0)
        .max(contact_spacing);
    let branch_radius_squared = branch_radius * branch_radius;
    for seed in 0..supports.len() {
        if super::live::is_cancelled() {
            break;
        }
        if assigned[seed] || !supports[seed].automatic {
            continue;
        }
        let origin = supports[seed];
        let mut candidates = if config.workshop.is_some() {
            vec![(0.0, seed)]
        } else {
            supports
                .iter()
                .enumerate()
                .filter(|(index, support)| {
                    !assigned[*index]
                        && support.automatic
                        && (support.contact.z - origin.contact.z).abs()
                            <= (contact_spacing * 2.0).max(config.tip_height_mm * 3.0)
                        && (support.contact.x - origin.contact.x).powi(2)
                            + (support.contact.y - origin.contact.y).powi(2)
                            <= branch_radius_squared
                })
                .map(|(index, support)| {
                    (
                        (support.contact.x - origin.contact.x).powi(2)
                            + (support.contact.y - origin.contact.y).powi(2),
                        index,
                    )
                })
                .collect::<Vec<_>>()
        };
        candidates.sort_by(|left, right| {
            left.0
                .total_cmp(&right.0)
                .then_with(|| left.1.cmp(&right.1))
        });
        let group = candidates
            .into_iter()
            .take(config.branch_max_children.max(1) as usize)
            .map(|(_, index)| index)
            .collect::<Vec<_>>();

        if let Some(route) = find_tree_route(
            &group,
            supports,
            config,
            &root_pool,
            build_volume_mm,
            &used_roots,
            config.workshop.as_ref().map(|_| &obstacles),
            &mut collision,
            &routing_grid,
            layer_height_mm,
        ) {
            for index in &route.contact_indices {
                assigned[*index] = true;
                mandatory_routed += usize::from(supports[*index].mandatory);
            }
            push_tree_route(
                output,
                &route,
                supports,
                config,
                reinforcement_columns,
                &collision,
            );
            if config.workshop.is_some() {
                register_workshop_route(&mut obstacles, &route, supports, config);
            }
            used_roots.push(route.root);
            count += route.contact_indices.len();
            continue;
        }
        if config.workshop.is_some()
            && append_workshop_model_root(
                output,
                origin,
                config,
                &collision,
                model_minimum_z,
                &mut obstacles,
            )
        {
            count += 1;
            mandatory_routed += usize::from(origin.mandatory);
        }
        // No legal angle-limited route exists for the seed. Do not generate a
        // detached support or an unbounded tour around the model.
        assigned[seed] = true;
    }
    timings.lap("routes");
    (count, mandatory_routed)
}

fn append_workshop_model_root(
    output: &mut Vec<Triangle>,
    anchor: SupportAnchor,
    config: &SupportConfig,
    collision: &CollisionIndex<'_>,
    model_minimum_z: f64,
    obstacles: &mut SupportObstacles,
) -> bool {
    let Some(w) = config.workshop.as_ref() else {
        return false;
    };
    let shoulder = contact_shoulder(anchor.contact, anchor.surface_normal, config);
    let lowest = model_minimum_z.max(foundation_top(config));
    if shoulder.z <= lowest + 1.0e-5 {
        return false;
    }
    let radius = w.trunk_bottom_width_mm * 0.5 + w.min_spacing_from_model_mm;
    let offset = w.anchor_distance_mm.min(w.max_offset_from_contact_mm);
    for sample in 0..9 {
        let angle = std::f64::consts::TAU * (sample as f64 - 1.0) / 8.0;
        let r = if sample == 0 { 0.0 } else { offset };
        let x = shoulder.x + r * angle.cos();
        let y = shoulder.y + r * angle.sin();
        let limit = Vec3 {
            x,
            y,
            z: shoulder.z,
        };
        let mut surface = None::<(Vec3, Vec3)>;
        collision
            .tree
            .any_hit(Vec3 { x, y, z: lowest }, limit, 0.0, |triangle| {
                let n = triangle_normal(triangle);
                if n.z > 0.0
                    && let Some(z) = vertical_intersection(triangle, x, y)
                    && z >= lowest
                    && z < shoulder.z
                    && surface.is_none_or(|(previous, _)| z > previous.z)
                {
                    surface = Some((Vec3 { x, y, z }, n));
                }
                false
            });
        let Some((base, surface_normal)) = surface else {
            continue;
        };
        let length = distance(base, shoulder);
        let height = distance(base, anchor.contact);
        let small = height <= w.max_small_pillar_height_mm;
        if length <= 1.0e-5
            || (!small && length <= w.bottom_length_mm)
            || (w.remove_short_supports && height < w.short_support_length_mm)
        {
            continue;
        }
        let axis = normalize(subtract(shoulder, base));
        if axis.z < w.bottom_max_angle_to_vertical_deg.to_radians().cos() - 1.0e-8
            || dot(surface_normal, axis)
                < w.bottom_min_angle_to_surface_deg.to_radians().sin() - 1.0e-8
        {
            continue;
        }
        let bottom_length = if small {
            w.bottom_length_mm.min(length * 0.45)
        } else {
            w.bottom_length_mm
        };
        let start = add_scaled(base, axis, bottom_length);
        let carrier_radius = if small {
            w.small_pillar_width_mm * 0.5
        } else {
            radius - w.min_spacing_from_model_mm
        };
        let bottom_diameter = if w.bottom_ball_contact {
            w.bottom_ball_diameter_mm.max(w.bottom_contact_width_mm)
        } else {
            w.bottom_contact_width_mm
        };
        if !collision.contact_link_clear(
            start, base, surface_normal, [bottom_diameter * 0.5; 2],
        )
            || !collision.capsule_clear(
                start,
                shoulder,
                carrier_radius + w.min_spacing_from_model_mm,
            )
        {
            continue;
        }
        let sides = section_sides(config);
        let embedded = add_scaled(base, axis, -w.bottom_distance_in_model_mm);
        let spans = [
            SupportSpan::new(embedded, start, bottom_diameter * 0.5),
            SupportSpan::new(start, shoulder, carrier_radius),
            tip_span(shoulder, anchor, config),
        ];
        if !spans.iter().all(|&span| obstacles.clear(span)) {
            continue;
        }
        let bottom_tip = if w.bottom_ball_contact {
            let ball = w.bottom_ball_diameter_mm * 0.5;
            let center = add_scaled(embedded, axis, ball);
            append_sphere(output, center, ball, sides.max(12));
            center
        } else {
            embedded
        };
        append_workshop_strut(
            output,
            bottom_tip,
            start,
            w.bottom_top_width_mm * 0.5,
            w.bottom_contact_width_mm * 0.5,
            sides,
        );
        append_workshop_strut(
            output,
            start,
            shoulder,
            carrier_radius,
            if small {
                carrier_radius
            } else {
                w.trunk_top_width_mm * 0.5
            },
            sides,
        );
        append_workshop_top_joint(
            output,
            shoulder,
            start,
            anchor.contact,
            if small {
                carrier_radius
            } else {
                w.branch_top_width_mm * 0.5
            },
            config,
        );
        append_workshop_contact_tip(
            output,
            shoulder,
            anchor,
            if small {
                carrier_radius
            } else {
                w.branch_top_width_mm * 0.5
            },
            config,
            collision,
        );
        for span in spans {
            obstacles.insert(span);
        }
        return true;
    }
    false
}

fn push_tree_route(
    output: &mut Vec<Triangle>,
    route: &TreeRoute,
    supports: &[SupportAnchor],
    config: &SupportConfig,
    columns: &mut Vec<SupportColumn>,
    collision: &CollisionIndex<'_>,
) {
    emit_tree_route(output, route, supports, config, collision);
    columns.push(SupportColumn {
        center: Vec3 {
            z: 0.0,
            ..route.root
        },
        bottom_z: route.root.z + config.base_height_mm,
        top_z: tree_trunk_dimensions(route, config).0,
    });
}

fn register_workshop_route(
    obstacles: &mut SupportObstacles,
    route: &TreeRoute,
    supports: &[SupportAnchor],
    config: &SupportConfig,
) {
    let top = Vec3 {
        z: tree_trunk_dimensions(route, config).0,
        ..route.root
    };
    for span in trunk_spans(route.root, top, config) {
        obstacles.insert(span);
    }
    for (path, &index) in route.paths.iter().zip(&route.contact_indices) {
        for span in arm_spans(path, supports[index], config) {
            obstacles.insert(span);
        }
    }
}

#[allow(clippy::too_many_arguments)]
fn workshop_local_merge(
    rules: &super::workshop::MergeRules,
    group: &[usize],
    shoulders: &[Vec3],
    supports: &[SupportAnchor],
    config: &SupportConfig,
    build: [f64; 3],
    collision: &CollisionIndex<'_>,
    used_roots: &[Vec3],
    obstacles: &SupportObstacles,
    layer_height_mm: f64,
) -> Option<TreeRoute> {
    let coordinates = |p: Vec3| [p.x as f32, p.y as f32, p.z as f32];
    let points = group
        .iter()
        .map(|&i| coordinates(shoulders[i]))
        .collect::<Vec<_>>();
    let pivot = group[super::workshop::merge_pivot(&points)?];
    let upper = shoulders[pivot];
    let root = Vec3 {
        z: foundation_top(config),
        ..upper
    };
    let lower = Vec3 {
        z: root.z + config.base_height_mm,
        ..root
    };
    let foot = config.base_diameter_mm * 0.5;
    let clearance = config.collision_clearance_mm;
    let carrier = config.branch_max_trunk_diameter_mm * 0.5 + clearance;
    if upper.z <= lower.z + config.trunk_diameter_mm
        || root.x.abs() + foot > build[0] * 0.5
        || root.y.abs() + foot > build[1] * 0.5
        || used_roots
            .iter()
            .any(|other| distance(root, *other) < foot * 2.0)
        || !collision.capsule_clear(root, lower, foot + clearance)
        || !collision.capsule_clear(lower, upper, carrier)
        || !trunk_spans(root, upper, config)
            .into_iter()
            .all(|part| obstacles.clear(part))
        || !obstacles.clear(tip_span(upper, supports[pivot], config))
    {
        return None;
    }

    let mut paths = vec![vec![upper]];
    let mut contact_indices = vec![pivot];
    let mut exposed = vec![tip_span(upper, supports[pivot], config)];
    let floor = lower.z + config.trunk_diameter_mm;
    let branch_radius = (config.workshop.as_ref()?.branch_bottom_width_mm * 0.5)
        .max(branch_flare_radius(config))
        + clearance;
    for &i in group.iter().filter(|&&i| i != pivot) {
        let child = shoulders[i];
        let Some([_, _, joint_z]) =
            rules.attachment(coordinates(upper), floor as f32, coordinates(child))
        else {
            continue;
        };
        let horizontal = (child.x - root.x).hypot(child.y - root.y);
        let geometric_z =
            child.z - horizontal * f64::from(rules.minimum_branch_angle_deg).to_radians().tan();
        let joint_z = f64::from(joint_z).min(geometric_z).min(child.z - 1.0e-5);
        let joint = Vec3 {
            z: avoid_layer_section_plane_down(joint_z, floor, layer_height_mm),
            ..root
        };
        if joint.z < floor
            || child.z - joint.z > f64::from(rules.merge_position_drop_mm)
            || distance(joint, child) > config.maximum_branch_length_mm
            || child.x.abs() + branch_radius > build[0] * 0.5
            || child.y.abs() + branch_radius > build[1] * 0.5
            || !collision.capsule_clear(joint, child, branch_radius)
            || !collision.capsule_clear(joint, joint, branch_flare_radius(config) + clearance)
        {
            continue;
        }
        let path = vec![joint, child];
        let outside = exposed_arm_spans(&path, supports[i], config);
        if !arm_spans(&path, supports[i], config)
            .into_iter()
            .all(|part| obstacles.clear(part))
            || outside
                .iter()
                .any(|&arm| exposed.iter().any(|&other| arm.collides(other)))
        {
            continue;
        }
        exposed.extend(outside);
        paths.push(path);
        contact_indices.push(i);
    }
    if paths.len() < 2 {
        return None;
    }
    Some(TreeRoute {
        root,
        load: paths.len() as f64,
        paths,
        contact_indices,
    })
}

#[allow(clippy::too_many_arguments)]
fn find_tree_route(
    group: &[usize],
    supports: &[SupportAnchor],
    config: &SupportConfig,
    root_pool: &[Vec3],
    build_volume_mm: [f64; 3],
    used_roots: &[Vec3],
    obstacles: Option<&SupportObstacles>,
    collision: &mut CollisionIndex<'_>,
    routing_grid: &RoutingGrid,
    layer_height_mm: f64,
) -> Option<TreeRoute> {
    let inverse = 1.0 / group.len() as f64;
    let center = Vec3 {
        x: group
            .iter()
            .map(|index| supports[*index].contact.x)
            .sum::<f64>()
            * inverse,
        y: group
            .iter()
            .map(|index| supports[*index].contact.y)
            .sum::<f64>()
            * inverse,
        z: foundation_top(config),
    };
    let shoulders = group
        .iter()
        .map(|index| {
            (
                *index,
                contact_shoulder(
                    supports[*index].contact,
                    supports[*index].surface_normal,
                    config,
                ),
            )
        })
        .collect::<Vec<_>>();
    let trunk_floor = foundation_top(config) + config.base_height_mm + config.trunk_diameter_mm;
    if shoulders
        .iter()
        .any(|(_, shoulder)| shoulder.z <= trunk_floor + 1.0e-4)
    {
        return None;
    }

    let clearance = (config.tip_diameter_mm * 0.5).max(config.collision_clearance_mm);
    let base_radius = config.base_diameter_mm * 0.5;
    // Workshop's noSupportOffset specifies clearance from the model.
    let root_spacing = config.base_diameter_mm
        + if config.workshop.is_some() { 0.0 } else { clearance };
    let seed_contact = supports[*group.first()?].contact;
    let seed_root = Vec3 {
        x: seed_contact.x,
        y: seed_contact.y,
        z: foundation_top(config),
    };
    let mut roots = Vec::with_capacity(root_pool.len() + 3);
    if config.workshop.is_some()
        && let [(_, shoulder)] = shoulders.as_slice()
    {
        // In archived Workshop trees with a direct vertical trunk, its XY
        // aligns with the shoulder of the perpendicular tip. Using only the
        // contact's XY forces an angled arm to fit in the small gap under a
        // low island, even when a straight trunk fits there.
        roots.push(Vec3 {
            z: seed_root.z,
            ..*shoulder
        });
    }
    roots.push(seed_root);
    roots.push(center);
    roots.extend_from_slice(root_pool);
    roots.sort_by(|left, right| {
        let left_distance = (left.x - seed_root.x).powi(2) + (left.y - seed_root.y).powi(2);
        let right_distance = (right.x - seed_root.x).powi(2) + (right.y - seed_root.y).powi(2);
        left_distance
            .total_cmp(&right_distance)
            .then_with(|| left.x.total_cmp(&right.x))
            .then_with(|| left.y.total_cmp(&right.y))
    });
    roots.dedup_by(|left, right| {
        (left.x - right.x).abs() < 1.0e-6 && (left.y - right.y).abs() < 1.0e-6
    });
    let trunk_collision_radius = config.branch_max_trunk_diameter_mm * 0.5 + clearance;
    let mut branch_radius = (config.branch_diameter_mm * 0.5).max(config.tip_diameter_mm * 0.5);
    if let Some(w) = config.workshop.as_ref() {
        branch_radius = branch_radius
            .max(w.branch_bottom_width_mm * 0.5)
            .max(branch_flare_radius(config));
    }
    let branch_collision_radius = branch_radius + clearance;
    // A tree belongs to the contact group above it. Searching the complete
    // platform can find a collision-free root on the opposite side of a model,
    // producing the long corner-to-centre diagonals seen in the viewer. Keep
    // root selection local; if no local route exists, omit that contact rather
    // than drawing a support around the whole part.
    let local_root_radius = config.branch_max_distance_mm;
    let local_root_radius_squared = local_root_radius * local_root_radius;

    for (root_index, root) in roots
        .into_iter()
        .filter(|root| {
            let center_distance = (root.x - center.x).powi(2) + (root.y - center.y).powi(2);
            center_distance <= local_root_radius_squared
                && !used_roots.iter().any(|other| {
                    (root.x - other.x).powi(2) + (root.y - other.y).powi(2)
                        < root_spacing * root_spacing
                })
        })
        .take(64)
        .enumerate()
    {
        if root.x - base_radius < -build_volume_mm[0] * 0.5
            || root.x + base_radius > build_volume_mm[0] * 0.5
            || root.y - base_radius < -build_volume_mm[1] * 0.5
            || root.y + base_radius > build_volume_mm[1] * 0.5
        {
            continue;
        }
        let base_top = Vec3 {
            z: root.z + config.base_height_mm,
            ..root
        };
        if !collision.capsule_clear(root, base_top, base_radius + clearance) {
            continue;
        }
        let mut paths = Vec::new();
        let mut contact_indices = Vec::new();
        for (candidate_index, (contact_index, shoulder)) in shoulders.iter().enumerate() {
            let path = find_branch_path(
                root,
                base_top,
                *shoulder,
                trunk_floor,
                trunk_collision_radius,
                branch_collision_radius,
                config,
                build_volume_mm,
                collision,
                routing_grid,
                // Complex overhangs need a collision-avoiding XY skeleton,
                // but trying it for every lattice root is both expensive and
                // encourages remote routes. The final grading stage enforces
                // a narrow direct corridor and a strict detour allowance.
                root_index < 4,
                layer_height_mm,
                |path| {
                    obstacles.is_none_or(|obstacles| {
                        trunk_spans(root, path[0], config)
                            .into_iter()
                            .all(|span| obstacles.clear(span))
                            && arm_spans(path, supports[*contact_index], config)
                                .into_iter()
                                .all(|span| obstacles.clear(span))
                    })
                },
            );
            if let Some(path) = path {
                paths.push(path);
                contact_indices.push(*contact_index);
            } else if candidate_index == 0 {
                // The seed contact defines this tree. Try another root rather
                // than creating a tree containing only unrelated neighbours.
                paths.clear();
                break;
            }
        }
        if !paths.is_empty() {
            if let Some(shared) = fractalize_paths(
                root,
                &paths,
                config,
                build_volume_mm,
                collision,
                routing_grid,
            ) {
                paths = shared;
            } else {
                // Do not silently exceed the fan-out limit if a shared node
                // collides with the model. Remaining contacts get other roots.
                paths.truncate(config.branch_max_children.max(1) as usize);
                contact_indices.truncate(paths.len());
            }
            return Some(TreeRoute {
                root,
                paths,
                load: contact_indices
                    .iter()
                    .map(|index| {
                        supports[*index].risk
                            + if supports[*index].mandatory {
                                0.35
                            } else {
                                0.0
                            }
                    })
                    .sum::<f64>()
                    .max(1.0),
                contact_indices,
            });
        }
    }
    None
}

/// Replaces a one-level fan by a deterministic two-level shared tree. Each
/// node owns at most `branch_max_children` outgoing edges. New edges are
/// accepted only when the same angle, build-volume and exact BVH collision
/// checks used by ordinary routes pass; otherwise the proven fan is retained.
fn fractalize_paths(
    root: Vec3,
    paths: &[Vec<Vec3>],
    config: &SupportConfig,
    build_volume_mm: [f64; 3],
    collision: &mut CollisionIndex<'_>,
    routing_grid: &RoutingGrid,
) -> Option<Vec<Vec<Vec3>>> {
    if paths.len() < 2 {
        return None;
    }
    let maximum_children = config.branch_max_children.max(2) as usize;
    let mut shoulders = paths
        .iter()
        .map(|path| *path.last().expect("routed branch has a shoulder"))
        .collect::<Vec<_>>();
    let center_x = shoulders.iter().map(|point| point.x).sum::<f64>() / shoulders.len() as f64;
    let center_y = shoulders.iter().map(|point| point.y).sum::<f64>() / shoulders.len() as f64;
    shoulders.sort_by(|left, right| {
        (left.y - center_y)
            .atan2(left.x - center_x)
            .total_cmp(&(right.y - center_y).atan2(right.x - center_x))
            .then_with(|| left.z.total_cmp(&right.z))
    });
    let tangent = config.branch_angle_deg.to_radians().tan();
    if tangent <= 1.0e-6 {
        return None;
    }
    let mut groups = Vec::<(Vec3, Vec<Vec3>)>::new();
    for children in shoulders.chunks(maximum_children) {
        let inverse = 1.0 / children.len() as f64;
        let x = children.iter().map(|point| point.x).sum::<f64>() * inverse;
        let y = children.iter().map(|point| point.y).sum::<f64>() * inverse;
        let required_drop = children
            .iter()
            .map(|point| (point.x - x).hypot(point.y - y) / tangent)
            .fold(0.0, f64::max);
        let z = children
            .iter()
            .map(|point| point.z)
            .fold(f64::INFINITY, f64::min)
            - required_drop
            - config.branch_diameter_mm;
        groups.push((Vec3 { x, y, z }, children.to_vec()));
    }
    if groups.len() > maximum_children {
        return None;
    }
    let root_drop = groups
        .iter()
        .map(|(node, _)| (node.x - root.x).hypot(node.y - root.y) / tangent)
        .fold(0.0, f64::max);
    let root_node = Vec3 {
        x: root.x,
        y: root.y,
        z: groups
            .iter()
            .map(|(node, _)| node.z)
            .fold(f64::INFINITY, f64::min)
            - root_drop
            - config.branch_diameter_mm,
    };
    let trunk_floor = foundation_top(config) + config.base_height_mm + config.trunk_diameter_mm;
    if root_node.z <= trunk_floor {
        return None;
    }
    let radius =
        config.branch_diameter_mm.max(config.tip_diameter_mm) * 0.5 + config.collision_clearance_mm;
    let mut result = Vec::with_capacity(paths.len());
    for (node, children) in groups {
        if node.z <= root_node.z + 1.0e-6 {
            return None;
        }
        for shoulder in children {
            if shoulder.z <= node.z + 1.0e-6 {
                return None;
            }
            let path = subdivide_branch_path(
                vec![root_node, node, shoulder],
                config.maximum_branch_length_mm,
            );
            if !branch_path_is_clear(
                &path,
                radius,
                build_volume_mm,
                collision,
                routing_grid,
                config.branch_angle_deg,
            ) {
                return None;
            }
            result.push(path);
        }
    }
    // Preserve the original contact order: TreeRoute pairs paths with
    // `contact_indices` by index when emitting the final tips.
    let mut unordered = result;
    let mut ordered = Vec::with_capacity(unordered.len());
    for original in paths {
        let target = *original.last()?;
        let index = unordered.iter().position(|candidate| {
            candidate
                .last()
                .is_some_and(|point| distance(*point, target) <= 1.0e-7)
        })?;
        ordered.push(unordered.swap_remove(index));
    }
    Some(ordered)
}

fn subdivide_branch_path(path: Vec<Vec3>, maximum_length: f64) -> Vec<Vec3> {
    let mut result = Vec::new();
    for segment in path.windows(2) {
        if result.is_empty() {
            result.push(segment[0]);
        }
        let length = distance(segment[0], segment[1]);
        let pieces = (length / maximum_length.max(0.1)).ceil().max(1.0) as usize;
        for piece in 1..=pieces {
            let fraction = piece as f64 / pieces as f64;
            result.push(Vec3 {
                x: segment[0].x + (segment[1].x - segment[0].x) * fraction,
                y: segment[0].y + (segment[1].y - segment[0].y) * fraction,
                z: segment[0].z + (segment[1].z - segment[0].z) * fraction,
            });
        }
    }
    result
}

#[allow(clippy::too_many_arguments)]
fn find_branch_path(
    root: Vec3,
    base_top: Vec3,
    shoulder: Vec3,
    trunk_floor: f64,
    trunk_radius: f64,
    branch_radius: f64,
    config: &SupportConfig,
    build_volume_mm: [f64; 3],
    collision: &mut CollisionIndex<'_>,
    routing_grid: &RoutingGrid,
    allow_planar_search: bool,
    layer_height_mm: f64,
    allowed: impl Fn(&[Vec3]) -> bool,
) -> Option<Vec<Vec3>> {
    let available = shoulder.z - trunk_floor;
    if available <= 1.0e-4 {
        return None;
    }
    // Even the straight XY route needs this much vertical drop. No dogleg or
    // A* detour can shorten it; reject before allocating/searching any paths.
    let direct = (shoulder.x - root.x).hypot(shoulder.y - root.y);
    if direct / config.branch_angle_deg.to_radians().tan() > available + 1.0e-7 {
        return None;
    }
    let spacing = effective_contact_spacing(config);
    let mut skeletons = vec![vec![root, shoulder]];
    skeletons.push(vec![
        root,
        Vec3 {
            x: shoulder.x,
            y: root.y,
            z: root.z,
        },
        shoulder,
    ]);
    skeletons.push(vec![
        root,
        Vec3 {
            x: root.x,
            y: shoulder.y,
            z: root.z,
        },
        shoulder,
    ]);

    let delta_x = shoulder.x - root.x;
    let delta_y = shoulder.y - root.y;
    let direct_reach = delta_x.hypot(delta_y);
    if direct_reach > 1.0e-9 {
        let normal_x = -delta_y / direct_reach;
        let normal_y = delta_x / direct_reach;
        for multiplier in [0.5, -0.5, 1.0, -1.0] {
            let offset = (spacing * multiplier).clamp(
                -config.branch_max_distance_mm,
                config.branch_max_distance_mm,
            );
            skeletons.push(vec![
                root,
                Vec3 {
                    x: (root.x + shoulder.x) * 0.5 + normal_x * offset,
                    y: (root.y + shoulder.y) * 0.5 + normal_y * offset,
                    z: root.z,
                },
                shoulder,
            ]);
        }
    }

    for skeleton in skeletons {
        let Some(path) =
            grade_branch_skeleton(skeleton, shoulder, trunk_floor, config, layer_height_mm)
        else {
            continue;
        };
        let start = path[0];
        if !collision.capsule_clear(base_top, start, trunk_radius) {
            continue;
        }
        if branch_path_is_clear(
            &path,
            branch_radius,
            build_volume_mm,
            collision,
            routing_grid,
            config.branch_angle_deg,
        ) && allowed(&path)
        {
            return Some(path);
        }
    }

    // A* only supplies an XY skeleton. Re-grading it over Z is mandatory:
    // accepting its original planar Z values was the source of 90° supports.
    if allow_planar_search {
        let probe_z = trunk_floor + available * 0.5;
        let probe_start = Vec3 {
            x: root.x,
            y: root.y,
            z: probe_z,
        };
        let probe_end = Vec3 {
            x: shoulder.x,
            y: shoulder.y,
            z: probe_z,
        };
        if let Some(mut skeleton) = routing_grid.planar_path(probe_start, probe_end, 8_000) {
            if let Some(first) = skeleton.first_mut() {
                *first = root;
            }
            if let Some(last) = skeleton.last_mut() {
                *last = shoulder;
            }
            if let Some(path) =
                grade_branch_skeleton(skeleton, shoulder, trunk_floor, config, layer_height_mm)
            {
                let start = path[0];
                if collision.capsule_clear(base_top, start, trunk_radius)
                    && branch_path_is_clear(
                        &path,
                        branch_radius,
                        build_volume_mm,
                        collision,
                        routing_grid,
                        config.branch_angle_deg,
                    )
                    && allowed(&path)
                {
                    return Some(path);
                }
            }
        }
    }
    None
}

fn grade_branch_skeleton(
    skeleton: Vec<Vec3>,
    shoulder: Vec3,
    trunk_floor: f64,
    config: &SupportConfig,
    layer_height_mm: f64,
) -> Option<Vec<Vec3>> {
    let skeleton = compact_path(skeleton);
    if skeleton.len() < 2 {
        return None;
    }
    let horizontal_lengths = skeleton
        .windows(2)
        .map(|segment| (segment[1].x - segment[0].x).hypot(segment[1].y - segment[0].y))
        .collect::<Vec<_>>();
    let horizontal_total = horizontal_lengths.iter().sum::<f64>();
    let direct = (shoulder.x - skeleton[0].x).hypot(shoulder.y - skeleton[0].y);
    let local_detour = config
        .branch_max_distance_mm
        .min((effective_contact_spacing(config) * 1.5).max(config.base_diameter_mm));
    if horizontal_total - direct > local_detour + 1.0e-7 {
        return None;
    }
    let corridor = (effective_contact_spacing(config) * 1.25).max(config.base_diameter_mm * 0.75);
    if skeleton[1..skeleton.len() - 1]
        .iter()
        .any(|point| point_segment_distance_xy(*point, skeleton[0], shoulder) > corridor)
    {
        return None;
    }
    let tangent = config.branch_angle_deg.to_radians().tan();
    if tangent <= 1.0e-9 {
        return None;
    }
    let required_drop = horizontal_total / tangent;
    let available = shoulder.z - trunk_floor;
    if required_drop > available + 1.0e-7 {
        return None;
    }
    let preferred_drop = required_drop
        .max(effective_contact_spacing(config) * 0.5)
        .min(available);
    let mut start_z = shoulder.z - preferred_drop;
    start_z = avoid_layer_section_plane_down(start_z, trunk_floor, layer_height_mm);
    let actual_drop = shoulder.z - start_z;
    if actual_drop + 1.0e-7 < required_drop {
        return None;
    }
    let mut cumulative = 0.0;
    let mut path = Vec::with_capacity(skeleton.len());
    for (index, point) in skeleton.into_iter().enumerate() {
        if index > 0 {
            cumulative += horizontal_lengths[index - 1];
        }
        let fraction = if horizontal_total <= 1.0e-9 {
            index as f64 / horizontal_lengths.len().max(1) as f64
        } else {
            cumulative / horizontal_total
        };
        path.push(Vec3 {
            x: point.x,
            y: point.y,
            z: start_z + actual_drop * fraction,
        });
    }
    if let Some(last) = path.last_mut() {
        *last = shoulder;
    }
    let length_ok = path.windows(2).all(|segment| {
        distance(segment[0], segment[1]) <= config.maximum_branch_length_mm + 1.0e-6
    });
    (length_ok && path_respects_branch_angle(&path, config.branch_angle_deg)).then_some(path)
}

fn point_segment_distance_xy(point: Vec3, start: Vec3, end: Vec3) -> f64 {
    let delta_x = end.x - start.x;
    let delta_y = end.y - start.y;
    let length_squared = delta_x * delta_x + delta_y * delta_y;
    if length_squared <= 1.0e-12 {
        return (point.x - start.x).hypot(point.y - start.y);
    }
    let projection = (((point.x - start.x) * delta_x + (point.y - start.y) * delta_y)
        / length_squared)
        .clamp(0.0, 1.0);
    let nearest_x = start.x + delta_x * projection;
    let nearest_y = start.y + delta_y * projection;
    (point.x - nearest_x).hypot(point.y - nearest_y)
}

fn avoid_layer_section_plane_down(z: f64, lower_limit: f64, layer_height_mm: f64) -> f64 {
    let layer = (z / layer_height_mm - 0.5).round().max(0.0);
    let section_z = (layer + 0.5) * layer_height_mm;
    if (z - section_z).abs() <= 1.0e-7 {
        (z - layer_height_mm * 0.2).max(lower_limit + layer_height_mm * 0.05)
    } else {
        z
    }
}

fn path_respects_branch_angle(path: &[Vec3], maximum_angle_deg: f64) -> bool {
    let tangent = maximum_angle_deg.to_radians().tan();
    path.windows(2).all(|segment| {
        let dz = segment[1].z - segment[0].z;
        let horizontal = (segment[1].x - segment[0].x).hypot(segment[1].y - segment[0].y);
        dz > 1.0e-7 && horizontal <= dz * tangent + 1.0e-6
    })
}

#[cfg(test)]
fn avoid_layer_section_plane(z: f64, upper_limit: f64, layer_height_mm: f64) -> f64 {
    let layer = (z / layer_height_mm - 0.5).round().max(0.0);
    let section_z = (layer + 0.5) * layer_height_mm;
    if (z - section_z).abs() <= 1.0e-7 {
        (z + layer_height_mm * 0.2).min(upper_limit - layer_height_mm * 0.05)
    } else {
        z
    }
}

fn compact_path(points: Vec<Vec3>) -> Vec<Vec3> {
    let mut compact = Vec::<Vec3>::with_capacity(points.len());
    for point in points {
        if compact
            .last()
            .is_none_or(|previous| distance(*previous, point) > 1.0e-6)
        {
            compact.push(point);
        }
    }
    compact
}

fn branch_path_is_clear(
    path: &[Vec3],
    radius: f64,
    build_volume_mm: [f64; 3],
    collision: &mut CollisionIndex<'_>,
    _routing_grid: &RoutingGrid,
    maximum_angle_deg: f64,
) -> bool {
    let half_x = build_volume_mm[0] * 0.5;
    let half_y = build_volume_mm[1] * 0.5;
    path.iter().all(|point| {
        point.x - radius >= -half_x
            && point.x + radius <= half_x
            && point.y - radius >= -half_y
            && point.y + radius <= half_y
            && point.z >= 0.0
            && point.z <= build_volume_mm[2]
    }) && path_respects_branch_angle(path, maximum_angle_deg)
        // The dilated coarse grid is only a path-search heuristic. It cannot
        // prove collision and used to reject legal short-tip contacts.
        && path
            .windows(2)
            .all(|segment| collision.capsule_clear(segment[0], segment[1], radius))
}

fn build_tree_root_pool(
    collision: &mut CollisionIndex<'_>,
    model: &Mesh,
    config: &SupportConfig,
    build_volume_mm: [f64; 3],
) -> Vec<Vec3> {
    let clearance = (config.tip_diameter_mm * 0.5).max(0.3);
    let base_radius = config.base_diameter_mm * 0.5;
    let spacing = config.base_diameter_mm + clearance;
    let half_x = build_volume_mm[0] * 0.5;
    let half_y = build_volume_mm[1] * 0.5;
    let usable_x = (build_volume_mm[0] - base_radius * 2.0).max(0.0);
    let usable_y = (build_volume_mm[1] - base_radius * 2.0).max(0.0);
    let columns = (usable_x / spacing).floor() as usize + 1;
    let rows = (usable_y / spacing).floor() as usize + 1;
    let first_x = -(columns.saturating_sub(1) as f64) * spacing * 0.5;
    let first_y = -(rows.saturating_sub(1) as f64) * spacing * 0.5;
    let (model_minimum, model_maximum) = model.bounds();
    let platform_min_x = (model_minimum.x - config.platform_outset_mm).max(-half_x);
    let platform_max_x = (model_maximum.x + config.platform_outset_mm).min(half_x);
    let platform_min_y = (model_minimum.y - config.platform_outset_mm).max(-half_y);
    let platform_max_y = (model_maximum.y + config.platform_outset_mm).min(half_y);
    let mut roots = Vec::new();
    for column in 0..columns {
        for row in 0..rows {
            let root = Vec3 {
                x: first_x + column as f64 * spacing,
                y: first_y + row as f64 * spacing,
                z: foundation_top(config),
            };
            if root.x - base_radius < -half_x
                || root.x + base_radius > half_x
                || root.y - base_radius < -half_y
                || root.y + base_radius > half_y
                || root.x - base_radius < platform_min_x
                || root.x + base_radius > platform_max_x
                || root.y - base_radius < platform_min_y
                || root.y + base_radius > platform_max_y
            {
                continue;
            }
            let outside_x = if root.x < model_minimum.x {
                model_minimum.x - root.x
            } else if root.x > model_maximum.x {
                root.x - model_maximum.x
            } else {
                0.0
            };
            let outside_y = if root.y < model_minimum.y {
                model_minimum.y - root.y
            } else if root.y > model_maximum.y {
                root.y - model_maximum.y
            } else {
                0.0
            };
            if outside_x.hypot(outside_y) > config.branch_max_distance_mm {
                continue;
            }
            let base_top = Vec3 {
                z: root.z + config.base_height_mm,
                ..root
            };
            // Only the physical foot exists at this stage. Requiring a clear
            // column up to model_top wrongly excludes roots beneath a lifted
            // model even though the eventual graded route is collision-free.
            // find_branch_path() validates the complete trunk and every arm.
            if collision.capsule_clear(root, base_top, base_radius + clearance) {
                roots.push(root);
            }
        }
    }
    roots
}

fn section_sides(config: &SupportConfig) -> usize {
    if config.shape == SupportShape::Square {
        4
    } else {
        config.radial_segments.max(6) as usize
    }
}

fn downward_normal() -> Vec3 {
    Vec3 {
        x: 0.0,
        y: 0.0,
        z: -1.0,
    }
}

/// Unit direction from the support shoulder into the model. Automatic
/// contacts originate on downward-facing triangles, so this is the inverse of
/// the outward surface normal. Degenerate/manual normals retain the historical
/// vertical direction.
fn contact_axis(surface_normal: Vec3, config: &SupportConfig) -> Vec3 {
    if config
        .workshop
        .as_ref()
        .is_some_and(|workshop| workshop.top_tip_type == 0)
    {
        return Vec3 {
            x: 0.0,
            y: 0.0,
            z: 1.0,
        };
    }
    let normal = normalize(surface_normal);
    // A printable support approaches the contact from below. Orient the
    // normal to have a positive Z component while preserving perpendicularity.
    let axis = if normal.z <= 0.0 {
        Vec3 {
            x: -normal.x,
            y: -normal.y,
            z: -normal.z,
        }
    } else {
        normal
    };
    if config.workshop.is_some() {
        // FUN_18010ea80 clamps the approach to 75° from the vertical.
        let (horizontal, vertical) = 75.0_f64.to_radians().sin_cos();
        let projection = axis.x.hypot(axis.y);
        if axis.z < vertical && projection > 1.0e-6 {
            return Vec3 {
                x: axis.x / projection * horizontal,
                y: axis.y / projection * horizontal,
                z: vertical,
            };
        }
    }
    if axis.z <= 1.0e-6 {
        Vec3 {
            x: 0.0,
            y: 0.0,
            z: 1.0,
        }
    } else {
        axis
    }
}

fn contact_shoulder(contact: Vec3, surface_normal: Vec3, config: &SupportConfig) -> Vec3 {
    let axis = contact_axis(surface_normal, config);
    let length = effective_tip_length(config);
    Vec3 {
        x: contact.x - axis.x * length,
        y: contact.y - axis.y * length,
        z: contact.z - axis.z * length,
    }
}

fn append_contact_tip(
    output: &mut Vec<Triangle>,
    shoulder: Vec3,
    contact: Vec3,
    surface_normal: Vec3,
    radii: [f64; 2],
    config: &SupportConfig,
) {
    let sides = section_sides(config);
    let axis = contact_axis(surface_normal, config);
    let end = Vec3 {
        x: contact.x + axis.x * config.penetration_mm,
        y: contact.y + axis.y * config.penetration_mm,
        z: contact.z + axis.z * config.penetration_mm,
    };
    let [radius, tip_radius] = radii;
    let strut = if config.workshop.is_some() {
        append_workshop_strut
    } else {
        append_strut
    };
    if config.tip_shape == SupportTipShape::Sphere {
        let ball_radius = config
            .workshop
            .as_ref()
            .map_or(tip_radius, |workshop| workshop.top_ball_diameter_mm * 0.5);
        // The cap's highest point, not its centre, obeys contact_depth.
        let center = Vec3 {
            x: end.x - axis.x * ball_radius,
            y: end.y - axis.y * ball_radius,
            z: end.z - axis.z * ball_radius,
        };
        strut(
            output,
            shoulder,
            center,
            radius,
            tip_radius.min(ball_radius),
            sides,
        );
        append_sphere(
            output,
            center,
            ball_radius,
            config.radial_segments.max(12) as usize,
        );
    } else {
        strut(output, shoulder, end, radius, tip_radius, sides);
    }
}

fn emit_tree_route(
    output: &mut Vec<Triangle>,
    route: &TreeRoute,
    supports: &[SupportAnchor],
    config: &SupportConfig,
    collision: &CollisionIndex<'_>,
) {
    let (trunk_top, trunk_diameter) = tree_trunk_dimensions(route, config);
    let trunk_radius = trunk_diameter * 0.5;
    let base_radius = config.base_diameter_mm * 0.5;
    let base_top = (route.root.z + config.base_height_mm).min(trunk_top);
    let transition_top = (base_top + trunk_diameter).min(trunk_top);
    let taper = if config.shape == SupportShape::Tapered {
        config.pillar_taper.max(0.35)
    } else {
        config.pillar_taper
    };
    let lower_radius = config.workshop.as_ref().map_or_else(
        || (trunk_radius * (1.0 + taper)).min(base_radius),
        |workshop| workshop.trunk_bottom_width_mm * 0.5,
    );
    let tiers = if config
        .workshop
        .as_ref()
        .is_some_and(|workshop| workshop.platform_connection_enabled)
    {
        let workshop = config.workshop.as_ref().unwrap();
        let slope_height = (base_radius - lower_radius)
            * workshop.platform_connection_slope_deg.to_radians().tan();
        let shoulder_z = (base_top - slope_height).max(route.root.z);
        vec![
            (route.root.z, base_radius),
            (shoulder_z, base_radius),
            (base_top, lower_radius),
            (transition_top, lower_radius),
            (trunk_top, trunk_radius),
        ]
    } else if config.workshop.is_some() {
        vec![(route.root.z, lower_radius), (trunk_top, trunk_radius)]
    } else {
        vec![
            (route.root.z, lower_radius),
            (transition_top, lower_radius),
            (trunk_top, trunk_radius),
        ]
    };
    let mut tiers = tiers;
    tiers.dedup_by(|a, b| *a == *b);
    append_tiered_solid(
        output,
        route.root.x,
        route.root.y,
        &tiers,
        section_sides(config),
        if config.shape == SupportShape::Square {
            std::f64::consts::FRAC_PI_4
        } else {
            0.0
        },
    );

    let branch_radius = config.branch_diameter_mm * 0.5;
    let shoulder_radius = config.workshop.as_ref().map_or_else(
        || {
            (config.tip_diameter_mm * 0.5
                + config.tip_height_mm * config.tip_angle_deg.to_radians().tan())
            .min(branch_radius)
            .max(config.tip_diameter_mm * 0.5)
        },
        |workshop| workshop.branch_top_width_mm * 0.5,
    );
    let key = |p: Vec3| {
        [
            (p.x * 10000.0).round() as i64,
            (p.y * 10000.0).round() as i64,
            (p.z * 10000.0).round() as i64,
        ]
    };
    let mut edges = BTreeMap::new();
    for path in &route.paths {
        for s in path.windows(2) {
            edges
                .entry((key(s[0]), key(s[1])))
                .and_modify(|e: &mut (Vec3, Vec3, usize)| e.2 += 1)
                .or_insert((s[0], s[1], 1));
        }
    }
    // First accumulate every incident radius. Emitting a joint on first
    // encounter made its size depend on HashMap order and lost smooth unions.
    let mut nodes = BTreeMap::<[i64; 3], (Vec3, f64)>::new();
    for (a, b, load) in edges.values() {
        let load_scale = if config.auto_trunk_scaling {
            (*load as f64).sqrt()
        } else {
            1.0
        };
        let lower_radius = config.workshop.as_ref().map_or(branch_radius, |workshop| {
            workshop.branch_bottom_width_mm * 0.5
        });
        let upper_radius = config
            .workshop
            .as_ref()
            .map_or(branch_radius, |workshop| workshop.branch_top_width_mm * 0.5);
        let (lower, upper) = if a.z <= b.z { (*a, *b) } else { (*b, *a) };
        for (point, radius) in [
            (lower, (lower_radius * load_scale).min(trunk_radius)),
            (upper, (upper_radius * load_scale).min(trunk_radius)),
        ] {
            nodes
                .entry(key(point))
                .and_modify(|node| node.1 = node.1.max(radius))
                .or_insert((point, radius));
        }
    }
    for path in &route.paths {
        if let Some(first) = path.first() {
            nodes
                .entry(key(*first))
                .and_modify(|n| n.1 = n.1.max(trunk_radius));
        }
        if config.workshop.is_none()
            && let Some(last) = path.last()
        {
            nodes
                .entry(key(*last))
                .and_modify(|n| n.1 = shoulder_radius);
        }
    }
    // A cylinder cap at the branch centreline can show beyond the faceted
    // trunk. Use a continuous rounded flare rooted at the actual attachment
    // coordinate, with a rounded node covering the transition into the trunk.
    let mut flared_nodes = BTreeMap::new();
    for (a, b, _) in edges.values() {
        let ra = nodes[&key(*a)].1;
        let rb = nodes[&key(*b)].1;
        let on_trunk = (a.x - route.root.x).hypot(a.y - route.root.y) < 1.0e-6;
        let leaves_trunk = (b.x - a.x).hypot(b.y - a.y) > 1.0e-6;
        if config.workshop.is_some() && on_trunk && leaves_trunk {
            let flare = branch_flare_radius(config).max(ra);
            let reach = branch_flare_fraction(*a, *b, flare);
            let profile = [
                // Bury the cap inside the faceted joint even between its vertices.
                (0.0, (flare * 0.93).max(ra)),
                (reach * 0.25, ra + (flare - ra) * 0.84),
                (reach * 0.5, ra + (flare - ra) * 0.50),
                (reach * 0.75, ra + (flare - ra) * 0.16),
                (reach, ra),
                (1.0, rb),
            ];
            append_strut_profile(output, *a, *b, &profile, section_sides(config), true);
            flared_nodes.insert(key(*a), flare);
        } else if config.workshop.is_some() {
            append_workshop_strut(output, *a, *b, ra, rb, section_sides(config));
        } else {
            append_strut(output, *a, *b, ra, rb, section_sides(config));
        }
    }
    for (path, index) in route.paths.iter().zip(&route.contact_indices) {
        let shoulder = *path.last().expect("routed shoulder");
        let anchor = supports[*index];
        if config.workshop.is_some() {
            nodes.remove(&key(shoulder));
            let previous = path.iter().rev().nth(1).copied().unwrap_or(route.root);
            append_workshop_top_joint(
                output,
                shoulder,
                previous,
                anchor.contact,
                shoulder_radius,
                config,
            );
        }
        append_workshop_contact_tip(
            output, shoulder, anchor, shoulder_radius, config, collision,
        );
    }
    for (point_key, (p, r)) in nodes {
        let r = flared_nodes.get(&point_key).copied().unwrap_or(r);
        if config.shape == SupportShape::Square {
            append_box_solid(
                output,
                Vec3 {
                    x: p.x - r * 0.7,
                    y: p.y - r * 0.7,
                    z: p.z - r * 0.7,
                },
                Vec3 {
                    x: p.x + r * 0.7,
                    y: p.y + r * 0.7,
                    z: p.z + r * 0.7,
                },
            );
        } else {
            append_sphere(output, p, r, config.radial_segments.max(16) as usize);
        }
    }
}

/// TreeSupportLib::FUN_18004bdb0 closes a spherical belt around a bend.
fn append_workshop_top_joint(
    output: &mut Vec<Triangle>,
    shoulder: Vec3,
    previous: Vec3,
    contact: Vec3,
    radius: f64,
    config: &SupportConfig,
) {
    if config.workshop.is_none() || radius <= 1.0e-5 {
        return;
    }
    let incoming = normalize(subtract(shoulder, previous));
    let tip_incoming = normalize(subtract(shoulder, contact));
    if dot(incoming, incoming) < 0.5 || dot(tip_incoming, tip_incoming) < 0.5 {
        return;
    }
    let bend = std::f64::consts::PI - dot(incoming, tip_incoming).clamp(-1.0, 1.0).acos();
    let half_bend = bend * 0.5;
    const LATITUDE_STEP: f64 = 0.09817477315664291;
    const AZIMUTH_STEP: f64 = 0.20268340408802032;
    const SECTORS: usize = 31;
    let first = (((std::f64::consts::FRAC_PI_2 - half_bend) / LATITUDE_STEP).floor() as usize)
        .min(15);
    let normal = normalize(cross(incoming, tip_incoming));
    let direction = if bend < 4.0_f64.to_radians() || dot(normal, normal) < 0.5 {
        incoming
    } else {
        let tangent = cross(tip_incoming, normal);
        normalize(cross(add_scaled(tangent, tip_incoming, half_bend.atan()), normal))
    };
    let (x, y) = workshop_section_axes(direction);
    let ring = |index: usize| {
        let latitude = index as f64 * LATITUDE_STEP;
        let center = add_scaled(shoulder, direction, radius * latitude.cos());
        let radial = radius * latitude.sin();
        let vertices: [Vec3; SECTORS] = std::array::from_fn(|i| {
            let azimuth = i as f64 * AZIMUTH_STEP;
            add_scaled(
                add_scaled(center, x, radial * azimuth.cos()),
                y,
                radial * azimuth.sin(),
            )
        });
        (center, vertices)
    };
    let last = 32 - first;
    let (top, mut upper) = ring(first);
    let (bottom, _) = ring(last);
    let start = output.len();
    for latitude in first + 1..=last {
        let (_, lower) = ring(latitude);
        for i in 0..SECTORS {
            let j = (i + 1) % SECTORS;
            output.push(Triangle([upper[i], lower[i], lower[j]]));
            output.push(Triangle([upper[i], lower[j], upper[j]]));
            if first > 0 && latitude == first + 1 {
                output.push(Triangle([top, upper[i], upper[j]]));
            }
            if first > 0 && latitude == last {
                output.push(Triangle([bottom, lower[j], lower[i]]));
            }
        }
        upper = lower;
    }
    if output[start..]
        .iter()
        .flat_map(|triangle| triangle.0)
        .any(|point| point.z < 0.0)
    {
        output.truncate(start);
    }
}

fn append_workshop_contact_tip(
    output: &mut Vec<Triangle>,
    shoulder: Vec3,
    anchor: SupportAnchor,
    radius: f64,
    config: &SupportConfig,
    collision: &CollisionIndex<'_>,
) {
    let tip_radius = config.workshop.as_ref().map_or(config.tip_diameter_mm, |w| {
        w.top_contact_width_mm
    }) * 0.5;
    if let Some(w) = config.workshop.as_ref()
        && anchor.automatic
        && config.penetration_mm > 0.0
        && w.thin_wall_distance_scale > 0.0
    {
        // Probe the first opposite-facing wall along the actual insertion axis.
        // Allow less embedding when the shell is thinner than the requested
        // depth after applying the thin-wall scale.
        let axis = contact_axis(anchor.surface_normal, config);
        let epsilon = 1.0e-5;
        let reach = (config.penetration_mm / w.thin_wall_distance_scale)
            .max(w.thin_wall_min_distance_mm)
            .min(20.0);
        let start = add_scaled(anchor.contact, axis, epsilon);
        let end = add_scaled(anchor.contact, axis, reach);
        let mut thickness = f64::INFINITY;
        if reach > epsilon {
            collision.tree.any_hit(start, end, 0.0, |triangle| {
                if dot(triangle_normal(triangle), axis) > 1.0e-6
                    && let Some(fraction) = triangle_intersection_fraction(start, end, triangle)
                {
                    thickness = thickness.min(epsilon + fraction * (reach - epsilon));
                }
                false
            });
        }
        let depth = (thickness * w.thin_wall_distance_scale)
            .max(w.thin_wall_min_distance_mm)
            .min(thickness * 0.95)
            .min(config.penetration_mm);
        if depth < config.penetration_mm - 1.0e-7 {
            let mut adapted = config.clone();
            adapted.penetration_mm = depth;
            // Saved Workshop trees track upEmbedDistanceInPart and upLinkScale
            // independently. Shortening insertion cannot shrink the whole link.
            append_contact_tip(
                output,
                shoulder,
                anchor.contact,
                anchor.surface_normal,
                [radius, tip_radius],
                &adapted,
            );
            return;
        }
    }
    append_contact_tip(
        output,
        shoulder,
        anchor.contact,
        anchor.surface_normal,
        [radius, tip_radius],
        config,
    );
}

fn tree_trunk_dimensions(route: &TreeRoute, config: &SupportConfig) -> (f64, f64) {
    let mut trunk_diameter = if config.auto_trunk_scaling {
        (config.trunk_diameter_mm * route.load.sqrt()).clamp(
            config.trunk_diameter_mm,
            config.branch_max_trunk_diameter_mm,
        )
    } else {
        config.trunk_diameter_mm
    };
    if config.adaptive_support_diameter {
        let risk = route.load / route.contact_indices.len().max(1) as f64;
        trunk_diameter = (trunk_diameter
            * (1.0 + (config.load_safety_factor - 1.0).max(0.0) * risk.clamp(0.0, 2.0) * 0.35))
            .min(config.branch_max_trunk_diameter_mm);
    }
    let trunk_top = route
        .paths
        .iter()
        .filter_map(|path| path.first())
        .map(|point| point.z)
        .fold(route.root.z + config.base_height_mm, f64::max);
    (
        trunk_top,
        config
            .workshop
            .as_ref()
            .map_or(trunk_diameter, |w| w.trunk_top_width_mm),
    )
}

fn support_config_for_risk(
    config: &SupportConfig,
    contact_risk: f64,
    global_load_factor: f64,
) -> SupportConfig {
    let mut scaled = config.clone();
    let scale = if !config.adaptive_support_diameter {
        1.0
    } else if contact_risk < 0.0 {
        config.workshop.as_ref().map_or(0.75, |workshop| {
            workshop.auto_reduction_scale.clamp(0.0, 1.0)
        })
    } else {
        1.0 + (config.load_safety_factor - 1.0).max(0.0)
            * contact_risk.max(global_load_factor).clamp(0.0, 2.0)
            * 0.35
    };
    scaled.tip_diameter_mm *= scale.sqrt();
    scaled.trunk_diameter_mm *= scale;
    scaled.branch_diameter_mm *= scale;
    // The configured foot remains exact, including root-packing clearance.
    scaled.trunk_diameter_mm = scaled.trunk_diameter_mm.min(config.base_diameter_mm);
    scaled.branch_max_trunk_diameter_mm = (scaled.branch_max_trunk_diameter_mm * scale)
        .max(scaled.trunk_diameter_mm)
        .min(config.base_diameter_mm);
    scaled.reinforcement_thickness_mm *= scale.sqrt();
    if let Some(workshop) = config.workshop.as_ref() {
        scaled.tip_diameter_mm = scaled
            .tip_diameter_mm
            .max(workshop.min_contact_width_mm.min(config.tip_diameter_mm));
    }
    scaled
}

fn analyze_layers(
    model: &Mesh,
    layers: &[LayerSlice],
    config: &SupportConfig,
    layer_height_mm: f64,
) -> LayerRiskAnalysis {
    if layers.is_empty() {
        return LayerRiskAnalysis::default();
    }
    let maximum_area = layers.iter().map(LayerSlice::area).fold(0.0, f64::max);
    let load_factor = if config.enable_peel_force_estimation {
        (maximum_area / config.maximum_layer_area_mm2.max(1.0))
            .max(0.0)
            .sqrt()
            * config.load_safety_factor
    } else {
        0.0
    };
    let mut analysis = LayerRiskAnalysis {
        load_factor,
        ..LayerRiskAnalysis::default()
    };
    let index = super::spatial::TriangleIndex::new(model);
    let minimum_z = model.bounds().0.z;
    let mut previous = Vec::<(Vec<Vec2>, PolygonQuery)>::new();
    let mut previous_area = 0.0;
    let mut persistent_hole_layers = 0usize;
    let mut maximum_persistent_hole_layers = 0usize;
    let mut maximum_load_centroid = None::<(f64, Vec2, f64)>;
    let mut small_island_count = 0usize;
    let mut small_island_examples = Vec::<String>::new();
    for layer in layers {
        if super::live::is_cancelled() {
            return analysis;
        }
        let mut outer = Vec::new();
        let mut holes = Vec::new();
        for contour in &layer.contours {
            if signed_polygon_area(contour) >= 0.0 {
                outer.push(contour.clone());
            } else {
                holes.push(contour);
            }
        }
        if !holes.is_empty() {
            persistent_hole_layers += 1;
            maximum_persistent_hole_layers =
                maximum_persistent_hole_layers.max(persistent_hole_layers);
        } else {
            persistent_hole_layers = 0;
        }
        let queries = outer
            .iter()
            .map(|contour| PolygonQuery::new(contour))
            .collect::<Vec<_>>();
        if config.auto_island_detection {
            let hole_queries = std::cell::OnceCell::new();
            for (contour, query) in outer.iter().zip(&queries) {
                let area = signed_polygon_area(contour).abs();
                let Some(centroid) = polygon_centroid(contour) else {
                    continue;
                };
                let overlaps_previous = previous.iter().any(|(old, old_query)| {
                    query.overlaps(old_query)
                        && (old_query.contains(old, centroid)
                            || contour.iter().any(|point| old_query.contains(old, *point))
                            || old.iter().any(|point| query.contains(contour, *point)))
                });
                if overlaps_previous {
                    continue;
                }
                let solid = |p: Vec2| {
                    let hole_queries = hole_queries.get_or_init(|| {
                        holes
                            .iter()
                            .map(|contour| PolygonQuery::new(contour))
                            .collect::<Vec<_>>()
                    });
                    query.contains(contour, p)
                        && !holes
                            .iter()
                            .zip(hole_queries)
                            .any(|(hole, query)| query.contains(hole, p))
                };
                let contact_at = |p: Vec2| {
                    surface_near_layer(&index, minimum_z, p.x, p.y, layer.z, layer_height_mm, true)
                        .map(|(z, normal)| (p, z, normal))
                };
                // An outer loop's centroid can land in a hole or outside a
                // concave island. Seek a contact on the actual underside.
                let (contact_point, contact_z, surface_normal) = if config.workshop.is_some() {
                    let Some(candidate) = std::iter::once(centroid)
                        .chain(
                            contour
                                .iter()
                                .step_by((contour.len() / 16).max(1))
                                .flat_map(|edge| {
                                    [0.15, 0.35, 0.6, 0.85].map(|t| Vec2 {
                                        x: edge.x + t * (centroid.x - edge.x),
                                        y: edge.y + t * (centroid.y - edge.y),
                                    })
                                }),
                        )
                        .filter(|&p| solid(p))
                        .find_map(contact_at)
                    else {
                        analysis.unresolved_islands += 1;
                        continue;
                    };
                    candidate
                } else {
                    let (z, normal) = surface_near_layer(
                        &index,
                        minimum_z,
                        centroid.x,
                        centroid.y,
                        layer.z,
                        layer_height_mm,
                        false,
                    )
                    .unwrap_or((layer.z, downward_normal()));
                    (centroid, z, normal)
                };
                analysis.contacts.push(CandidateContact {
                    point: SupportPoint {
                        contact_mm: [contact_point.x, contact_point.y, contact_z],
                        base_z_mm: None,
                    },
                    surface_normal,
                    automatic: true,
                    mandatory: true,
                    risk: if area < config.island_size_threshold_mm2 {
                        0.7
                    } else {
                        1.0 + (area / config.maximum_layer_area_mm2.max(1.0)).sqrt()
                    },
                });
                // AnchorsItem exposes a separate reinforcement radius and
                // lowest-point spacing.  For a newly appearing lowest face,
                // place additional mandatory contacts inside that same face;
                // ordinary overhang sampling continues to use anchorDistance.
                // The DLL's exact boundary ordering is not recovered, but the
                // two controls now retain their distinct physical roles.
                if let Some(workshop) = config.workshop.as_ref()
                    && workshop.reinforce_lowest_points
                    && workshop.reinforce_radius_mm > 0.0
                {
                    let spacing = workshop.lowest_anchor_distance_mm.max(1.0e-6);
                    let rings = (workshop.reinforce_radius_mm / spacing)
                        .ceil()
                        .clamp(1.0, 32.0) as usize;
                    for ring in 1..=rings {
                        let radius = (ring as f64 * spacing).min(workshop.reinforce_radius_mm);
                        let samples = (std::f64::consts::TAU * radius / spacing)
                            .ceil()
                            .clamp(6.0, 128.0) as usize;
                        for sample in 0..samples {
                            let angle = std::f64::consts::TAU * sample as f64 / samples as f64;
                            let point = Vec2 {
                                x: contact_point.x + radius * angle.cos(),
                                y: contact_point.y + radius * angle.sin(),
                            };
                            if !solid(point) {
                                continue;
                            }
                            let Some((_, z, normal)) = contact_at(point) else {
                                continue;
                            };
                            analysis.contacts.push(CandidateContact {
                                point: SupportPoint {
                                    contact_mm: [point.x, point.y, z],
                                    base_z_mm: None,
                                },
                                surface_normal: normal,
                                automatic: true,
                                mandatory: false,
                                risk: 1.0,
                            });
                        }
                    }
                }
                if area < config.island_size_threshold_mm2 {
                    small_island_count += 1;
                    if small_island_examples.len() < 8 {
                        small_island_examples.push(format!(
                            "L{} {:.3} mm² @ ({:.2}, {:.2})",
                            layer.index, area, centroid.x, centroid.y
                        ));
                    }
                }
            }
        }
        let delta_area = (layer.area() - previous_area).max(0.0);
        if config.center_of_load_balancing {
            let weighted = outer
                .iter()
                .filter_map(|contour| {
                    Some((
                        signed_polygon_area(contour).abs(),
                        polygon_centroid(contour)?,
                    ))
                })
                .collect::<Vec<_>>();
            let total = weighted.iter().map(|(area, _)| *area).sum::<f64>();
            if total > 0.0 {
                let centroid = Vec2 {
                    x: weighted
                        .iter()
                        .map(|(area, point)| area * point.x)
                        .sum::<f64>()
                        / total,
                    y: weighted
                        .iter()
                        .map(|(area, point)| area * point.y)
                        .sum::<f64>()
                        / total,
                };
                if maximum_load_centroid.is_none_or(|old| layer.area() > old.0) {
                    maximum_load_centroid = Some((layer.area(), centroid, layer.z));
                }
            }
        }
        if config.detect_unsupported_bridges
            && previous_area > 0.0
            && delta_area > config.maximum_layer_area_mm2 * 0.08
        {
            if let Some((_, contour)) = outer
                .iter()
                .map(|contour| (signed_polygon_area(contour).abs(), contour))
                .max_by(|left, right| left.0.total_cmp(&right.0))
                && let Some(centroid) = polygon_centroid(contour)
            {
                let contact = surface_near_layer(
                    &index,
                    minimum_z,
                    centroid.x,
                    centroid.y,
                    layer.z,
                    layer_height_mm,
                    config.workshop.is_some(),
                );
                if let Some((contact_z, surface_normal)) = contact.or_else(|| {
                    config
                        .workshop
                        .is_none()
                        .then_some((layer.z, downward_normal()))
                }) {
                    analysis.contacts.push(CandidateContact {
                        point: SupportPoint {
                            contact_mm: [centroid.x, centroid.y, contact_z],
                            base_z_mm: None,
                        },
                        surface_normal,
                        automatic: true,
                        mandatory: false,
                        risk: (delta_area / config.maximum_layer_area_mm2.max(1.0)).sqrt(),
                    });
                }
            }
        }
        previous = outer.into_iter().zip(queries).collect();
        previous_area = layer.area();
    }
    if config.detect_suction_cups && maximum_persistent_hole_layers >= 3 {
        analysis.warnings.push(format!(
            "geometric suction-cup risk: a closed negative contour persists through at least {maximum_persistent_hole_layers} layers; inspect orientation and drainage"
        ));
    }
    if analysis.unresolved_islands != 0 {
        let count = analysis.unresolved_islands;
        analysis.warnings.push(format!(
            "support validation: {count} island(s) have no downward-facing mesh contact near their first layer"
        ));
    }
    if small_island_count > 0 {
        analysis.warnings.push(format!(
            "{small_island_count} sub-threshold islands received mandatory contacts; examples: {}",
            small_island_examples.join(", ")
        ));
    }
    if config.enable_peel_force_estimation && maximum_area > config.maximum_layer_area_mm2 {
        analysis.warnings.push(format!(
            "geometric peel-risk heuristic: maximum layer area {:.1} mm² exceeds configured {:.1} mm² (factor {:.2}); this is not a calibrated physical force",
            maximum_area, config.maximum_layer_area_mm2, load_factor
        ));
    }
    if let Some((area, centroid, z)) = maximum_load_centroid
        && load_factor >= 0.75
    {
        let contact = surface_near_layer(
            &index,
            minimum_z,
            centroid.x,
            centroid.y,
            z,
            layer_height_mm,
            config.workshop.is_some(),
        );
        if let Some((contact_z, surface_normal)) =
            contact.or_else(|| config.workshop.is_none().then_some((z, downward_normal())))
        {
            analysis.contacts.push(CandidateContact {
                point: SupportPoint {
                    contact_mm: [centroid.x, centroid.y, contact_z],
                    base_z_mm: None,
                },
                surface_normal,
                automatic: true,
                mandatory: false,
                risk: (area / config.maximum_layer_area_mm2.max(1.0)).sqrt(),
            });
        }
    }
    analysis
}

fn signed_polygon_area(points: &[Vec2]) -> f64 {
    if points.len() < 3 {
        return 0.0;
    }
    points
        .iter()
        .zip(points.iter().cycle().skip(1))
        .take(points.len())
        .map(|(first, second)| first.x * second.y - second.x * first.y)
        .sum::<f64>()
        * 0.5
}

fn polygon_centroid(points: &[Vec2]) -> Option<Vec2> {
    let area = signed_polygon_area(points);
    if area.abs() <= 1.0e-12 {
        return None;
    }
    let mut x = 0.0;
    let mut y = 0.0;
    for (first, second) in points
        .iter()
        .zip(points.iter().cycle().skip(1))
        .take(points.len())
    {
        let cross = first.x * second.y - second.x * first.y;
        x += (first.x + second.x) * cross;
        y += (first.y + second.y) * cross;
    }
    Some(Vec2 {
        x: x / (6.0 * area),
        y: y / (6.0 * area),
    })
}

#[cfg(test)]
fn point_in_polygon(point: Vec2, polygon: &[Vec2]) -> bool {
    if polygon.len() < 3 {
        return false;
    }
    let mut inside = false;
    let mut previous = polygon[polygon.len() - 1];
    for current in polygon.iter().copied() {
        let crosses = (current.y > point.y) != (previous.y > point.y)
            && point.x
                < (previous.x - current.x) * (point.y - current.y)
                    / (previous.y - current.y).abs().max(1.0e-12)
                    * (previous.y - current.y).signum()
                    + current.x;
        if crosses {
            inside = !inside;
        }
        previous = current;
    }
    inside
}

/// Exact acceleration of the existing ray-crossing predicate: broad-phase
/// rectangle rejection, then only edges crossing this point's horizontal bin.
/// No rasterization, contour simplification or change of island tolerance.
struct PolygonQuery {
    bounds: [f64; 4],
    bins: Vec<Vec<usize>>,
    scale: f64,
}
impl PolygonQuery {
    fn new(points: &[Vec2]) -> Self {
        let bounds = points.iter().fold(
            [
                f64::INFINITY,
                f64::INFINITY,
                f64::NEG_INFINITY,
                f64::NEG_INFINITY,
            ],
            |b, p| [b[0].min(p.x), b[1].min(p.y), b[2].max(p.x), b[3].max(p.y)],
        );
        let count = (points.len() / 8).clamp(1, 256);
        let mut result = Self {
            bounds,
            bins: vec![Vec::new(); count],
            scale: count as f64 / (bounds[3] - bounds[1]).max(1e-12),
        };
        for i in 0..points.len() {
            let a = points[i];
            let b = points[(i + points.len() - 1) % points.len()];
            if a.y == b.y {
                continue;
            }
            let first = result.bin(a.y.min(b.y));
            let last = result.bin(a.y.max(b.y));
            for bin in &mut result.bins[first..=last] {
                bin.push(i);
            }
        }
        result
    }
    fn bin(&self, y: f64) -> usize {
        (((y - self.bounds[1]) * self.scale).max(0.0) as usize).min(self.bins.len() - 1)
    }
    fn overlaps(&self, other: &Self) -> bool {
        self.bounds[0] <= other.bounds[2]
            && other.bounds[0] <= self.bounds[2]
            && self.bounds[1] <= other.bounds[3]
            && other.bounds[1] <= self.bounds[3]
    }
    fn contains(&self, polygon: &[Vec2], point: Vec2) -> bool {
        if polygon.len() < 3
            || point.x < self.bounds[0]
            || point.x > self.bounds[2]
            || point.y < self.bounds[1]
            || point.y > self.bounds[3]
        {
            return false;
        }
        let mut inside = false;
        for &i in &self.bins[self.bin(point.y)] {
            let current = polygon[i];
            let previous = polygon[(i + polygon.len() - 1) % polygon.len()];
            if (current.y > point.y) != (previous.y > point.y)
                && point.x
                    < (previous.x - current.x) * (point.y - current.y)
                        / (previous.y - current.y).abs().max(1e-12)
                        * (previous.y - current.y).signum()
                        + current.x
            {
                inside = !inside;
            }
        }
        inside
    }
}

fn surface_near_layer(
    index: &super::spatial::TriangleIndex<'_>,
    minimum_z: f64,
    x: f64,
    y: f64,
    layer_z: f64,
    layer_height_mm: f64,
    underside_only: bool,
) -> Option<(f64, Vec3)> {
    let top = layer_z + layer_height_mm * 1.5;
    let mut nearest = None::<(f64, Vec3)>;
    index.any_hit(
        Vec3 { x, y, z: minimum_z },
        Vec3 { x, y, z: top },
        0.0,
        |triangle| {
            if let Some(z) = vertical_intersection(triangle, x, y)
                && z <= top
                && z >= layer_z - layer_height_mm * 2.0
            {
                let normal = triangle_normal(triangle);
                if (!underside_only || normal.z < -1.0e-4) && nearest.is_none_or(|old| z < old.0) {
                    nearest = Some((z, normal));
                }
            }
            false
        },
    );
    nearest
}

/// Distance to the boundary of the eligible downward surface, never to STL
/// tessellation seams. Adjacent eligible faces cancel their shared edges.
struct ContactBoundary {
    segments: Vec<BoundarySegment>,
    cells: HashMap<GridKey, Vec<usize>>,
    cell_size: f64,
}

struct BoundarySegment {
    start: Vec3,
    end: Vec3,
    normal: Vec3,
}

fn boundary_vertex_key(p: Vec3) -> [i64; 3] {
    [p.x, p.y, p.z].map(|coordinate| (coordinate * 100_000.0).round() as i64)
}

impl ContactBoundary {
    fn new(model: &Mesh, threshold: f64, cell_size: f64) -> Self {
        let key = boundary_vertex_key;
        let mut edges = HashMap::new();
        for triangle in &model.triangles {
            let normal = triangle_normal(*triangle);
            if normal.z >= threshold {
                continue;
            }
            for i in 0..3 {
                let a = triangle.0[i];
                let b = triangle.0[(i + 1) % 3];
                let (ka, kb) = (key(a), key(b));
                let k = if ka < kb { (ka, kb) } else { (kb, ka) };
                edges
                    .entry(k)
                    .and_modify(|edge: &mut (BoundarySegment, usize)| edge.1 += 1)
                    .or_insert((BoundarySegment { start: a, end: b, normal }, 1));
            }
        }
        let mut result = Self {
            segments: Vec::new(),
            cells: HashMap::new(),
            cell_size,
        };
        // Sorting also makes boundary tests independent of hash iteration.
        let mut edges = edges
            .into_iter()
            .filter(|(_, e)| e.1 == 1)
            .collect::<Vec<_>>();
        edges.sort_by_key(|(k, _)| *k);
        for (_, (segment, _)) in edges {
            let index = result.segments.len();
            let (a, b) = (segment.start, segment.end);
            result.segments.push(segment);
            let steps = ((b.x - a.x).hypot(b.y - a.y) / cell_size).ceil().max(1.0) as usize;
            let mut previous = None;
            for step in 0..=steps {
                let t = step as f64 / steps as f64;
                let cell = GridKey(
                    ((a.x + (b.x - a.x) * t) / cell_size).floor() as i64,
                    ((a.y + (b.y - a.y) * t) / cell_size).floor() as i64,
                );
                if previous != Some(cell) {
                    result.cells.entry(cell).or_default().push(index);
                    previous = Some(cell);
                }
            }
        }
        result
    }

    fn within(&self, p: Vec3, radius: f64) -> bool {
        if radius <= 0.0 {
            return false;
        }
        let cell = GridKey(
            (p.x / self.cell_size).floor() as i64,
            (p.y / self.cell_size).floor() as i64,
        );
        let reach = (radius / self.cell_size).ceil() as i64 + 1;
        for dx in -reach..=reach {
            for dy in -reach..=reach {
                if let Some(indices) = self.cells.get(&GridKey(cell.0 + dx, cell.1 + dy)) {
                    for &index in indices {
                        let edge = &self.segments[index];
                        let (a, b) = (edge.start, edge.end);
                        let vx = b.x - a.x;
                        let vy = b.y - a.y;
                        let vz = b.z - a.z;
                        let t = (((p.x - a.x) * vx + (p.y - a.y) * vy + (p.z - a.z) * vz)
                            / (vx * vx + vy * vy + vz * vz).max(1e-20))
                        .clamp(0.0, 1.0);
                        if (p.x - a.x - t * vx).powi(2)
                            + (p.y - a.y - t * vy).powi(2)
                            + (p.z - a.z - t * (b.z - a.z)).powi(2)
                            < radius * radius
                        {
                            return true;
                        }
                    }
                }
            }
        }
        false
    }

    // Traverse welded perimeters in mesh winding order, then use 3D edge
    // lengths so a sloped narrow overhang can receive contacts between XY
    // grid columns. Project each inset back onto the local downward surface.
    fn sample(&self, model: &Mesh, config: &SupportConfig, pitch: f64) -> Vec<CandidateContact> {
        let mut successors = HashMap::<_, Vec<usize>>::new();
        let mut ends = std::collections::HashSet::new();
        for (i, edge) in self.segments.iter().enumerate() {
            successors.entry(boundary_vertex_key(edge.start)).or_default().push(i);
            ends.insert(boundary_vertex_key(edge.end));
        }
        let first_edges = (0..self.segments.len())
            .filter(|&i| !ends.contains(&boundary_vertex_key(self.segments[i].start)));
        let mut visited = vec![false; self.segments.len()];
        let mut contacts = Vec::new();
        let index = super::spatial::TriangleIndex::new(model);
        let threshold = -config.overhang_angle_deg.to_radians().cos();
        let inset = config.contact_offset_mm;
        for first in first_edges.chain(0..self.segments.len()) {
            if first % 4096 == 0 && super::live::is_cancelled() {
                return Vec::new();
            }
            let mut current = Some(first);
            let mut position = pitch * 0.5;
            while let Some(i) = current.filter(|&i| !visited[i]) {
                let edge = &self.segments[i];
                visited[i] = true;
                let delta = subtract(edge.end, edge.start);
                let length = distance(edge.start, edge.end);
                let inward = normalize(cross(edge.normal, delta));
                while position < length {
                    let point = add_scaled(add_scaled(edge.start, delta, position / length), inward, inset);
                    let search = (inset * 0.5).max(0.05);
                    let low = Vec3 { z: point.z - search, ..point };
                    let high = Vec3 { z: point.z + search, ..point };
                    let mut nearest = None;
                    index.any_hit(low, high, 0.0, |triangle| {
                        let normal = triangle_normal(triangle);
                        if normal.z < threshold
                            && dot(normal, edge.normal) > 0.5
                            && let Some(z) = vertical_intersection(triangle, point.x, point.y)
                            && (z - point.z).abs() <= search
                            && nearest.is_none_or(|(best, _): (f64, Vec3)| (z - point.z).abs() < (best - point.z).abs())
                        {
                            nearest = Some((z, normal));
                        }
                        false
                    });
                    if let Some((z, normal)) = nearest
                        && z > effective_tip_length(config)
                        && !self.within(Vec3 { z, ..point }, (inset - 1.0e-5).max(0.0))
                    {
                        contacts.push(CandidateContact {
                            point: SupportPoint { contact_mm: [point.x, point.y, z], base_z_mm: None },
                            surface_normal: normal,
                            automatic: true,
                            mandatory: false,
                            risk: overhang_severity(normal.z, threshold),
                        });
                    }
                    position += pitch;
                }
                position -= length;
                current = successors.get(&boundary_vertex_key(edge.end))
                    .and_then(|edges| edges.iter().copied().find(|&next| !visited[next]));
            }
        }
        contacts
    }
}

fn sample_fraction(x: i64, y: i64, seed: u32, channel: u64) -> f64 {
    let mut value = (x as u64).wrapping_mul(0x9e3779b97f4a7c15)
        ^ (y as u64).wrapping_mul(0xbf58476d1ce4e5b9)
        ^ seed as u64
        ^ channel.wrapping_mul(0x94d049bb133111eb);
    value = (value ^ (value >> 30)).wrapping_mul(0xbf58476d1ce4e5b9);
    value = (value ^ (value >> 27)).wrapping_mul(0x94d049bb133111eb);
    ((value ^ (value >> 31)) >> 11) as f64 / ((1u64 << 53) as f64)
}

fn auto_contacts(
    model: &Mesh,
    config: &SupportConfig,
    global_load_factor: f64,
) -> Vec<CandidateContact> {
    if config.density_per_cm2 <= 0.0 {
        return Vec::new();
    }
    let threshold = -config.overhang_angle_deg.to_radians().cos();
    let pitch = effective_contact_spacing(config);
    let origin = model.bounds().0;
    let boundary = (config.workshop.is_some() || config.contact_offset_mm > 0.0 || config.edge_reinforcement)
        .then(|| ContactBoundary::new(model, threshold, pitch.max(config.contact_offset_mm)));
    let wall_index = config
        .detect_thin_features
        .then(|| super::spatial::TriangleIndex::new(model));
    let mut grid = HashMap::<ContactGridKey, (Vec3, Vec3, f64)>::new();
    let z_step = config.tip_height_mm.max(0.5);
    for (triangle_index, triangle) in model.triangles.iter().enumerate() {
        if triangle_index % 4096 == 0 && super::live::is_cancelled() {
            return Vec::new();
        }
        let normal = triangle_normal(*triangle);
        if normal.z >= threshold {
            continue;
        }
        let severity = overhang_severity(normal.z, threshold);
        let min_x = triangle.0.iter().map(|p| p.x).fold(f64::INFINITY, f64::min);
        let max_x = triangle
            .0
            .iter()
            .map(|p| p.x)
            .fold(f64::NEG_INFINITY, f64::max);
        let min_y = triangle.0.iter().map(|p| p.y).fold(f64::INFINITY, f64::min);
        let max_y = triangle
            .0
            .iter()
            .map(|p| p.y)
            .fold(f64::NEG_INFINITY, f64::max);
        for iy in ((min_y - origin.y) / pitch).floor() as i64
            ..=((max_y - origin.y) / pitch).floor() as i64
        {
            for ix in ((min_x - origin.x) / pitch).floor() as i64
                ..=((max_x - origin.x) / pitch).floor() as i64
            {
                // Stratified jitter retains one candidate per area cell. A
                // saved seed makes randomized layouts exactly reproducible.
                let (u, v) = if config.distribution == SupportDistribution::Random {
                    (
                        0.15 + 0.7 * sample_fraction(ix, iy, config.distribution_seed, 0),
                        0.15 + 0.7 * sample_fraction(ix, iy, config.distribution_seed, 1),
                    )
                } else {
                    (0.5, 0.5)
                };
                let (x, y) = (
                    origin.x + (ix as f64 + u) * pitch,
                    origin.y + (iy as f64 + v) * pitch,
                );
                let Some(z) = vertical_intersection(*triangle, x, y) else {
                    continue;
                };
                if z <= effective_tip_length(config) {
                    continue;
                }
                let p = Vec3 { x, y, z };
                let key = ContactGridKey(ix, iy, (z / z_step).round() as i64);
                if grid.contains_key(&key) {
                    continue;
                }
                // Edge reinforcement changes preference inside the legal
                // region; it must never switch the configured inset off.
                if boundary
                    .as_ref()
                    .is_some_and(|b| b.within(p, config.contact_offset_mm))
                {
                    continue;
                }
                let near_edge = boundary.as_ref().is_some_and(|b| {
                    b.within(p, config.contact_offset_mm + config.minimum_feature_size_mm)
                });
                let mut probability = if config.adaptive_support_density {
                    (0.35
                        + severity * 0.65
                        + global_load_factor.min(1.0) * 0.15
                        + if near_edge && config.edge_reinforcement {
                            0.15
                        } else {
                            0.0
                        })
                    .min(1.0)
                } else {
                    1.0
                };
                // Geometric cosmetic preference, not camera visibility: keep
                // horizontal undersides, reduce contacts on exposed sloped faces.
                if config.avoid_visible_surfaces {
                    probability *= 0.75 + 0.25 * severity;
                }
                if sample_fraction(ix, iy, config.distribution_seed, 2) >= probability {
                    continue;
                }
                let fragile = wall_index.as_ref().is_some_and(|index| {
                    let start = Vec3 {
                        x: x - normal.x * 1e-4,
                        y: y - normal.y * 1e-4,
                        z: z - normal.z * 1e-4,
                    };
                    let end = Vec3 {
                        x: x - normal.x * config.minimum_wall_thickness_mm,
                        y: y - normal.y * config.minimum_wall_thickness_mm,
                        z: z - normal.z * config.minimum_wall_thickness_mm,
                    };
                    index.any_hit(start, end, 0.0, |other| {
                        segment_intersects_triangle(start, end, other)
                    })
                });
                let risk = if fragile {
                    -0.5
                } else {
                    (severity + global_load_factor * 0.25).clamp(0.0, 2.0)
                };
                grid.insert(key, (p, normal, risk));
            }
        }
    }
    let mut contacts = grid
        .into_values()
        .map(|(p, surface_normal, risk)| CandidateContact {
            point: SupportPoint {
                contact_mm: [p.x, p.y, p.z],
                base_z_mm: None,
            },
            surface_normal,
            automatic: true,
            mandatory: false,
            risk,
        })
        .collect::<Vec<_>>();
    if let (Some(boundary), Some(workshop)) = (&boundary, &config.workshop) {
        contacts.extend(boundary.sample(model, config, workshop.border_anchor_distance_mm.max(0.1)));
    }
    contacts.sort_by(|a, b| {
        (a.point.contact_mm[2] * 1e6)
            .round()
            .total_cmp(&(b.point.contact_mm[2] * 1e6).round())
            .then_with(|| a.point.contact_mm[0].total_cmp(&b.point.contact_mm[0]))
            .then_with(|| a.point.contact_mm[1].total_cmp(&b.point.contact_mm[1]))
    });
    contacts
}

fn overhang_severity(normal_z: f64, threshold_normal_z: f64) -> f64 {
    ((threshold_normal_z - normal_z) / (threshold_normal_z + 1.0).max(1.0e-6)).clamp(0.0, 1.0)
}

fn effective_contact_spacing(config: &SupportConfig) -> f64 {
    (100.0 / config.density_per_cm2.max(1e-6)).sqrt().clamp(
        config.minimum_support_spacing_mm,
        config.maximum_support_spacing_mm,
    )
}

fn append_support_platform(
    output: &mut Vec<Triangle>,
    model: &Mesh,
    columns: &[SupportColumn],
    config: &SupportConfig,
    build_volume_mm: [f64; 3],
) -> Result<Vec<RaftHole>> {
    if config.platform_thickness_mm > build_volume_mm[2] {
        return Err(Error::InvalidModel(format!(
            "support platform thickness {:.3} mm exceeds the {:.3} mm build height",
            config.platform_thickness_mm, build_volume_mm[2]
        )));
    }
    // FUN_180039d60 receives the ground-root vector separately from the
    // projected model. The Rectangle / Convex Hull / Minimum Area paths
    // consume the roots. Project Area also consumes the projected model.
    let root_footprint = !columns.is_empty()
        && config
            .workshop
            .as_ref()
            .is_some_and(|w| w.base_plate_type != WorkshopBasePlateType::ProjectArea);
    let (mut minimum, mut maximum) = if root_footprint {
        let [first, ..] = columns else { unreachable!() };
        (first.center, first.center)
    } else {
        model.bounds()
    };
    // Every load-bearing base must remain on the selected plate type, even
    // when a collision-free root lies outside the model projection.
    let foot_radius = config.base_diameter_mm * 0.5 + 0.05;
    for column in columns {
        minimum.x = minimum.x.min(column.center.x - foot_radius);
        minimum.y = minimum.y.min(column.center.y - foot_radius);
        maximum.x = maximum.x.max(column.center.x + foot_radius);
        maximum.y = maximum.y.max(column.center.y + foot_radius);
    }
    let half_x = build_volume_mm[0] * 0.5;
    let half_y = build_volume_mm[1] * 0.5;
    let min_x = (minimum.x - config.platform_outset_mm).max(-half_x);
    let max_x = (maximum.x + config.platform_outset_mm).min(half_x);
    let min_y = (minimum.y - config.platform_outset_mm).max(-half_y);
    let max_y = (maximum.y + config.platform_outset_mm).min(half_y);
    if max_x <= min_x || max_y <= min_y {
        return Err(Error::InvalidModel(
            "support platform has no usable area inside the build plate".into(),
        ));
    }
    if config
        .workshop
        .as_ref()
        .is_some_and(|workshop| workshop.base_plate_type == WorkshopBasePlateType::Rectangle)
    {
        let rect = |bevel: f64| {
            let left = (min_x - bevel).max(-half_x);
            let right = (max_x + bevel).min(half_x);
            let bottom = (min_y - bevel).max(-half_y);
            let top = (max_y + bevel).min(half_y);
            vec![
                Vec2 { x: left, y: bottom },
                Vec2 {
                    x: right,
                    y: bottom,
                },
                Vec2 { x: right, y: top },
                Vec2 { x: left, y: top },
            ]
        };
        return append_workshop_raft(
            output,
            rect(0.0),
            rect(config.raft_edge_bevel_mm),
            columns,
            config,
        );
    }
    if config
        .workshop
        .as_ref()
        .is_some_and(|workshop| workshop.base_plate_type == WorkshopBasePlateType::MinimumArea)
    {
        // FUN_18003fc10 emits disks at ground roots. FUN_18003f9a0 walks
        // nearest unvisited roots and the caller adds a strip for each edge.
        let height = config.platform_thickness_mm;
        let radius = foot_radius.max(config.platform_outset_mm);
        for column in columns {
            append_tiered_solid(
                output,
                column.center.x,
                column.center.y,
                &[(0.0, radius + config.raft_edge_bevel_mm), (height, radius)],
                32,
                0.0,
            );
        }
        let mut remaining = columns
            .iter()
            .map(|column| column.center)
            .collect::<Vec<_>>();
        remaining.sort_by(|a, b| a.x.total_cmp(&b.x).then_with(|| a.y.total_cmp(&b.y)));
        if !remaining.is_empty() {
            let mut current = remaining.swap_remove(0);
            while let Some((index, _)) = remaining.iter().enumerate().min_by(|(_, a), (_, b)| {
                let distance = |p: &Vec3| (p.x - current.x).powi(2) + (p.y - current.y).powi(2);
                distance(a).total_cmp(&distance(b))
            }) {
                super::live::check_cancelled()?;
                let next = remaining.swap_remove(index);
                if distance(current, next) > 1.0e-6 {
                    append_flat_raft_beam(output, current, next, radius * 2.0, height);
                }
                current = next;
            }
        }
        return Ok(Vec::new());
    }
    match config.raft_shape {
        super::SupportRaftShape::Grid => {
            let width = config
                .base_diameter_mm
                .max(config.reinforcement_thickness_mm * 2.0);
            let pitch = config.maximum_support_spacing_mm.max(width * 1.5);
            let mut x = min_x;
            while x <= max_x + 1.0e-9 {
                append_box_solid(
                    output,
                    Vec3 {
                        x: (x - width * 0.5).max(min_x),
                        y: min_y,
                        z: 0.0,
                    },
                    Vec3 {
                        x: (x + width * 0.5).min(max_x),
                        y: max_y,
                        z: config.platform_thickness_mm,
                    },
                );
                x += pitch;
            }
            let mut y = min_y;
            while y <= max_y + 1.0e-9 {
                append_box_solid(
                    output,
                    Vec3 {
                        x: min_x,
                        y: (y - width * 0.5).max(min_y),
                        z: 0.0,
                    },
                    Vec3 {
                        x: max_x,
                        y: (y + width * 0.5).min(max_y),
                        z: config.platform_thickness_mm,
                    },
                );
                y += pitch;
            }
            // Minimum-area/grid rafts intentionally contain holes, but never
            // below a load-bearing foot. Add a small local pad under every
            // emitted base so the complete base diameter is connected from
            // Z=0 through the configured platform thickness.
            let pad_radius = config.base_diameter_mm * 0.5 + 0.05;
            for column in columns {
                append_tiered_solid(
                    output,
                    column.center.x,
                    column.center.y,
                    &[
                        (0.0, pad_radius),
                        (config.platform_thickness_mm, pad_radius),
                    ],
                    config.radial_segments.max(12) as usize,
                    0.0,
                );
            }
        }
        super::SupportRaftShape::Contour if !columns.is_empty() => {
            let radius = config.base_diameter_mm * 0.5 + config.platform_outset_mm;
            for column in columns {
                append_tiered_solid(
                    output,
                    column.center.x,
                    column.center.y,
                    &[
                        (0.0, radius + config.raft_edge_bevel_mm),
                        (config.platform_thickness_mm, radius),
                    ],
                    config.radial_segments.max(12) as usize,
                    0.0,
                );
            }
            // A deterministic nearest-neighbour chain keeps the local pads
            // connected without filling the entire model bounding box.
            let mut connected = vec![false; columns.len()];
            connected[0] = true;
            for _ in 1..columns.len() {
                let mut best = None::<(f64, usize, usize)>;
                for (first, left) in columns.iter().enumerate().filter(|(i, _)| connected[*i]) {
                    for (second, right) in
                        columns.iter().enumerate().filter(|(i, _)| !connected[*i])
                    {
                        let distance =
                            (left.center.x - right.center.x).hypot(left.center.y - right.center.y);
                        if best.is_none_or(|old| distance < old.0) {
                            best = Some((distance, first, second));
                        }
                    }
                }
                let Some((_, first, second)) = best else {
                    break;
                };
                append_flat_raft_beam(
                    output,
                    columns[first].center,
                    columns[second].center,
                    radius * 1.2,
                    config.platform_thickness_mm,
                );
                connected[second] = true;
            }
        }
        _ => {
            let mut points = if root_footprint {
                Vec::with_capacity(columns.len() * 16)
            } else {
                model
                    .triangles
                    .iter()
                    .flat_map(|triangle| triangle.0)
                    .map(|point| Vec2 {
                        x: point.x,
                        y: point.y,
                    })
                    .collect::<Vec<_>>()
            };
            // The platform hull must include support roots, not only the model
            // projection. Otherwise an inclined/tree root near the margin can
            // leave part of its base hanging beyond the raft.
            const FOOT_SAMPLES: usize = 16;
            // Use a circumscribed polygon. Sampling the nominal circle would
            // leave a small chord-shaped overhang between hull vertices when
            // Plate margin is zero.
            let foot_radius = (config.base_diameter_mm * 0.5 + 0.05)
                / (std::f64::consts::PI / FOOT_SAMPLES as f64).cos();
            for column in columns {
                for index in 0..FOOT_SAMPLES {
                    let angle = index as f64 * std::f64::consts::TAU / FOOT_SAMPLES as f64;
                    points.push(Vec2 {
                        x: column.center.x + foot_radius * angle.cos(),
                        y: column.center.y + foot_radius * angle.sin(),
                    });
                }
            }
            let hull = convex_hull(&points);
            let hull = if hull.len() >= 3 {
                hull
            } else {
                vec![
                    Vec2 { x: min_x, y: min_y },
                    Vec2 { x: max_x, y: min_y },
                    Vec2 { x: max_x, y: max_y },
                    Vec2 { x: min_x, y: max_y },
                ]
            };
            if config.workshop.is_some() {
                let top = expand_raft_outline(&hull, config.platform_outset_mm, build_volume_mm);
                let bottom = expand_raft_outline(
                    &hull,
                    config.platform_outset_mm + config.raft_edge_bevel_mm,
                    build_volume_mm,
                );
                return append_workshop_raft(output, top, bottom, columns, config);
            }
            append_convex_raft(
                output,
                &hull,
                config.platform_outset_mm,
                config.raft_edge_bevel_mm,
                config.platform_thickness_mm,
                build_volume_mm,
            );
        }
    }
    Ok(Vec::new())
}

fn append_workshop_raft(
    output: &mut Vec<Triangle>,
    top: Vec<Vec2>,
    bottom: Vec<Vec2>,
    columns: &[SupportColumn],
    config: &SupportConfig,
) -> Result<Vec<RaftHole>> {
    let height = config.platform_thickness_mm;
    let holes = workshop_perforations(&top, columns, config)?;
    append_raft_walls(output, &bottom, &top, height);
    append_raft_cap(output, &top, &holes, height, false)?;
    append_raft_cap(output, &bottom, &holes, 0.0, true)?;
    Ok(holes)
}

fn append_raft_walls(output: &mut Vec<Triangle>, bottom: &[Vec2], top: &[Vec2], height: f64) {
    let vertex = |p: Vec2, z| Vec3 { x: p.x, y: p.y, z };
    for i in 0..bottom.len() {
        let next = (i + 1) % bottom.len();
        let a = vertex(bottom[i], 0.0);
        let b = vertex(bottom[next], 0.0);
        let c = vertex(top[next], height);
        let d = vertex(top[i], height);
        output.extend([Triangle([a, b, c]), Triangle([a, c, d])]);
    }
}

// Triangulate each horizontal slab with the even-odd fill rule. Internal
// walls are kept separately so the support slicer can still treat all other
// overlapping primitives as positive material.
fn append_raft_cap(
    output: &mut Vec<Triangle>,
    outer: &[Vec2],
    holes: &[RaftHole],
    z: f64,
    flip: bool,
) -> Result<()> {
    let mut edges = Vec::new();
    for contour in std::iter::once(outer).chain(holes.iter().map(|hole| hole.contour.as_slice())) {
        for (&a, &b) in contour.iter().zip(contour.iter().cycle().skip(1)) {
            if a.y != b.y {
                edges.push(if a.y < b.y { (a, b) } else { (b, a) });
            }
        }
    }
    let mut levels = edges
        .iter()
        .flat_map(|(a, b)| [a.y, b.y])
        .collect::<Vec<_>>();
    levels.sort_by(f64::total_cmp);
    levels.dedup_by(|a, b| (*a - *b).abs() < 1.0e-9);
    edges.sort_by(|a, b| a.0.y.total_cmp(&b.0.y));
    let mut edges = edges.into_iter().peekable();
    let mut active = Vec::<(Vec2, Vec2)>::new();
    let x_at = |(a, b): (Vec2, Vec2), y: f64| a.x + (b.x - a.x) * ((y - a.y) / (b.y - a.y));
    for slab in levels.windows(2) {
        super::live::check_cancelled()?;
        let (low, high) = (slab[0], slab[1]);
        let mid = (low + high) * 0.5;
        active.retain(|(_, b)| b.y > mid);
        while edges.peek().is_some_and(|(a, _)| a.y <= mid) {
            let edge = edges.next().unwrap();
            if edge.1.y > mid {
                active.push(edge);
            }
        }
        active.sort_by(|a, b| x_at(*a, mid).total_cmp(&x_at(*b, mid)));
        for pair in active.chunks_exact(2) {
            let a = Vec3 {
                x: x_at(pair[0], low),
                y: low,
                z,
            };
            let b = Vec3 {
                x: x_at(pair[1], low),
                y: low,
                z,
            };
            let c = Vec3 {
                x: x_at(pair[1], high),
                y: high,
                z,
            };
            let d = Vec3 {
                x: x_at(pair[0], high),
                y: high,
                z,
            };
            for mut face in [[a, b, c], [a, c, d]] {
                if flip {
                    face.swap(1, 2);
                }
                let triangle = Triangle(face);
                if triangle_area(triangle) > 1.0e-12 {
                    output.push(triangle);
                }
            }
        }
    }
    Ok(())
}

fn workshop_perforations(
    hull: &[Vec2],
    columns: &[SupportColumn],
    config: &SupportConfig,
) -> Result<Vec<RaftHole>> {
    let mut holes = Vec::new();
    let Some(workshop) = config.workshop.as_ref() else {
        return Ok(holes);
    };
    if !workshop.base_perforation_enabled || hull.len() < 3 {
        return Ok(holes);
    }
    let radius = workshop.base_hole_radius_mm;
    let interval = workshop.base_hole_interval_mm.max(0.0);
    let edge_clearance = radius + interval * 0.5;
    let sides = workshop.base_hole_edge_number;
    let sin_60 = 3.0_f64.sqrt() * 0.5;
    let apothem = radius * sin_60;
    let (pitch_x, offsets) = if workshop.honeycomb_perforation && sides == 6 {
        // Face the flat sides toward the six neighbouring centres. The rows
        // are staggered, and each pair of facing sides leaves the same web.
        // Keep the contours distinct through PWSZ float quantization even
        // when the configured interval is zero.
        (
            2.0 * apothem + interval.max(0.001),
            [
                (0.0, radius),
                (apothem, radius * 0.5),
                (apothem, -radius * 0.5),
                (0.0, -radius),
                (-apothem, -radius * 0.5),
                (-apothem, radius * 0.5),
            ]
            .to_vec(),
        )
    } else {
        (
            radius * 2.0 + interval,
            (0..sides)
                .map(|i| {
                    let angle = -std::f64::consts::TAU * f64::from(i) / f64::from(sides);
                    let (sin, cos) = angle.sin_cos();
                    (radius * cos, radius * sin)
                })
                .collect(),
        )
    };
    let pitch_y = pitch_x * sin_60;
    if pitch_x <= 1.0e-6 || pitch_y <= 1.0e-6 {
        return Ok(holes);
    }
    let minimum = Vec2 {
        x: hull
            .iter()
            .map(|point| point.x)
            .fold(f64::INFINITY, f64::min),
        y: hull
            .iter()
            .map(|point| point.y)
            .fold(f64::INFINITY, f64::min),
    };
    let maximum = Vec2 {
        x: hull
            .iter()
            .map(|point| point.x)
            .fold(f64::NEG_INFINITY, f64::max),
        y: hull
            .iter()
            .map(|point| point.y)
            .fold(f64::NEG_INFINITY, f64::max),
    };
    let foot_clearance = config.base_diameter_mm * 0.5 + radius + interval;
    let mut row = 0usize;
    let mut y = minimum.y + edge_clearance;
    while y <= maximum.y - edge_clearance + 1.0e-9 {
        super::live::check_cancelled()?;
        let mut x = minimum.x + edge_clearance + if row % 2 == 0 { 0.0 } else { pitch_x * 0.5 };
        while x <= maximum.x - edge_clearance + 1.0e-9 {
            let point = Vec2 { x, y };
            if point_inside_convex_with_clearance(point, hull, edge_clearance)
                && columns.iter().all(|column| {
                    (column.center.x - x).hypot(column.center.y - y) >= foot_clearance
                })
            {
                if holes.len() >= 12_000 {
                    return Err(Error::InvalidModel(
                        "support raft would exceed 12000 holes; increase hole radius or interval"
                            .into(),
                    ));
                }
                holes.push(RaftHole {
                    height: config.platform_thickness_mm,
                    contour: offsets
                        .iter()
                        .map(|&(dx, dy)| Vec2 {
                            x: x + dx,
                            y: y + dy,
                        })
                        .collect(),
                });
            }
            x += pitch_x;
        }
        row += 1;
        y += pitch_y;
    }
    Ok(holes)
}

fn point_inside_convex_with_clearance(point: Vec2, hull: &[Vec2], clearance: f64) -> bool {
    hull.iter().enumerate().all(|(index, first)| {
        let second = hull[(index + 1) % hull.len()];
        let dx = second.x - first.x;
        let dy = second.y - first.y;
        let cross = dx * (point.y - first.y) - dy * (point.x - first.x);
        let distance = cross / dx.hypot(dy).max(1.0e-9);
        distance >= clearance
    })
}

fn convex_hull(points: &[Vec2]) -> Vec<Vec2> {
    let mut points = points.to_vec();
    points.sort_by(|left, right| {
        left.x
            .total_cmp(&right.x)
            .then_with(|| left.y.total_cmp(&right.y))
    });
    points.dedup_by(|left, right| {
        (left.x - right.x).abs() < 1.0e-7 && (left.y - right.y).abs() < 1.0e-7
    });
    if points.len() <= 2 {
        return points;
    }
    let cross = |a: Vec2, b: Vec2, c: Vec2| (b.x - a.x) * (c.y - a.y) - (b.y - a.y) * (c.x - a.x);
    let mut lower = Vec::new();
    for point in points.iter().copied() {
        while lower.len() >= 2
            && cross(lower[lower.len() - 2], lower[lower.len() - 1], point) <= 0.0
        {
            lower.pop();
        }
        lower.push(point);
    }
    let mut upper = Vec::new();
    for point in points.iter().rev().copied() {
        while upper.len() >= 2
            && cross(upper[upper.len() - 2], upper[upper.len() - 1], point) <= 0.0
        {
            upper.pop();
        }
        upper.push(point);
    }
    lower.pop();
    upper.pop();
    lower.extend(upper);
    lower
}

fn expand_raft_outline(hull: &[Vec2], margin: f64, build_volume_mm: [f64; 3]) -> Vec<Vec2> {
    let centroid = Vec2 {
        x: hull.iter().map(|point| point.x).sum::<f64>() / hull.len() as f64,
        y: hull.iter().map(|point| point.y).sum::<f64>() / hull.len() as f64,
    };
    hull.iter()
        .copied()
        .map(|point| {
            let dx = point.x - centroid.x;
            let dy = point.y - centroid.y;
            let length = dx.hypot(dy).max(1.0e-9);
            Vec2 {
                x: (point.x + dx / length * margin)
                    .clamp(-build_volume_mm[0] * 0.5, build_volume_mm[0] * 0.5),
                y: (point.y + dy / length * margin)
                    .clamp(-build_volume_mm[1] * 0.5, build_volume_mm[1] * 0.5),
            }
        })
        .collect()
}

fn append_convex_raft(
    output: &mut Vec<Triangle>,
    hull: &[Vec2],
    margin: f64,
    bevel: f64,
    height: f64,
    build_volume_mm: [f64; 3],
) {
    let centroid = Vec2 {
        x: hull.iter().map(|point| point.x).sum::<f64>() / hull.len() as f64,
        y: hull.iter().map(|point| point.y).sum::<f64>() / hull.len() as f64,
    };
    let top = expand_raft_outline(hull, margin, build_volume_mm);
    let bottom = expand_raft_outline(hull, margin + bevel, build_volume_mm);
    let bottom_center = Vec3 {
        x: centroid.x,
        y: centroid.y,
        z: 0.0,
    };
    let top_center = Vec3 {
        x: centroid.x,
        y: centroid.y,
        z: height,
    };
    for index in 0..hull.len() {
        let next = (index + 1) % hull.len();
        let b0 = Vec3 {
            x: bottom[index].x,
            y: bottom[index].y,
            z: 0.0,
        };
        let b1 = Vec3 {
            x: bottom[next].x,
            y: bottom[next].y,
            z: 0.0,
        };
        let t0 = Vec3 {
            x: top[index].x,
            y: top[index].y,
            z: height,
        };
        let t1 = Vec3 {
            x: top[next].x,
            y: top[next].y,
            z: height,
        };
        output.extend([
            Triangle([bottom_center, b1, b0]),
            Triangle([top_center, t0, t1]),
            Triangle([b0, b1, t1]),
            Triangle([b0, t1, t0]),
        ]);
    }
}

fn append_flat_raft_beam(
    output: &mut Vec<Triangle>,
    first: Vec3,
    second: Vec3,
    width: f64,
    height: f64,
) {
    let dx = second.x - first.x;
    let dy = second.y - first.y;
    let length = dx.hypot(dy).max(1.0e-9);
    let nx = -dy / length * width * 0.5;
    let ny = dx / length * width * 0.5;
    let corners = [
        Vec2 {
            x: first.x + nx,
            y: first.y + ny,
        },
        Vec2 {
            x: second.x + nx,
            y: second.y + ny,
        },
        Vec2 {
            x: second.x - nx,
            y: second.y - ny,
        },
        Vec2 {
            x: first.x - nx,
            y: first.y - ny,
        },
    ];
    append_convex_raft(
        output,
        &corners,
        0.0,
        0.0,
        height,
        [f64::MAX, f64::MAX, height],
    );
}

fn append_box_solid(output: &mut Vec<Triangle>, minimum: Vec3, maximum: Vec3) {
    let bottom = [
        Vec3 {
            x: minimum.x,
            y: minimum.y,
            z: minimum.z,
        },
        Vec3 {
            x: maximum.x,
            y: minimum.y,
            z: minimum.z,
        },
        Vec3 {
            x: maximum.x,
            y: maximum.y,
            z: minimum.z,
        },
        Vec3 {
            x: minimum.x,
            y: maximum.y,
            z: minimum.z,
        },
    ];
    let top = bottom.map(|point| Vec3 {
        z: maximum.z,
        ..point
    });
    output.extend([
        Triangle([bottom[0], bottom[2], bottom[1]]),
        Triangle([bottom[0], bottom[3], bottom[2]]),
        Triangle([top[0], top[1], top[2]]),
        Triangle([top[0], top[2], top[3]]),
        Triangle([bottom[0], bottom[1], top[1]]),
        Triangle([bottom[0], top[1], top[0]]),
        Triangle([bottom[1], bottom[2], top[2]]),
        Triangle([bottom[1], top[2], top[1]]),
        Triangle([bottom[2], bottom[3], top[3]]),
        Triangle([bottom[2], top[3], top[2]]),
        Triangle([bottom[3], bottom[0], top[0]]),
        Triangle([bottom[3], top[0], top[3]]),
    ]);
}

fn append_reinforcements(
    output: &mut Vec<Triangle>,
    model: &Mesh,
    columns: &[SupportColumn],
    config: &SupportConfig,
) {
    if columns.len() < 2 {
        return;
    }
    let cell_size = config.reinforcement_max_span_mm;
    let maximum_span_squared = config.reinforcement_max_span_mm.powi(2);
    let mut candidates = Vec::<(f64, usize, usize, f64, f64)>::new();
    let mut cells = HashMap::<GridKey, Vec<usize>>::new();
    for (index, column) in columns.iter().enumerate() {
        cells
            .entry(GridKey(
                (column.center.x / cell_size).floor() as i64,
                (column.center.y / cell_size).floor() as i64,
            ))
            .or_default()
            .push(index);
    }
    for first in 0..columns.len() {
        let cell = GridKey(
            (columns[first].center.x / cell_size).floor() as i64,
            (columns[first].center.y / cell_size).floor() as i64,
        );
        for offset_x in -1_i64..=1 {
            for offset_y in -1_i64..=1 {
                let Some(nearby) = cells.get(&GridKey(cell.0 + offset_x, cell.1 + offset_y)) else {
                    continue;
                };
                for second in nearby.iter().copied().filter(|second| *second > first) {
                    let left = columns[first];
                    let right = columns[second];
                    let distance_squared = (left.center.x - right.center.x).powi(2)
                        + (left.center.y - right.center.y).powi(2);
                    let bottom = left.bottom_z.max(right.bottom_z);
                    let top = left.top_z.min(right.top_z);
                    if distance_squared <= maximum_span_squared
                        && top - bottom
                            >= config
                                .minimum_bracing_height_mm
                                .max(config.reinforcement_thickness_mm)
                    {
                        candidates.push((distance_squared, first, second, bottom, top));
                    }
                }
            }
        }
    }
    candidates.sort_by(|left, right| {
        left.0
            .total_cmp(&right.0)
            .then_with(|| left.1.cmp(&right.1))
            .then_with(|| left.2.cmp(&right.2))
    });

    let mut degree = vec![0_u8; columns.len()];
    let collision = CollisionIndex::new(model);
    let brace_thickness = config.reinforcement_thickness_mm;
    let brace_collision_radius = if config.workshop.is_some() {
        brace_thickness * 0.5
    } else {
        brace_thickness * std::f64::consts::FRAC_1_SQRT_2
    };
    for (_, first, second, bottom, top) in candidates {
        // A sparse degree-two graph stabilizes rows of pillars without
        // generating a dense cage which is difficult to remove after print.
        if degree[first] >= 2 || degree[second] >= 2 {
            continue;
        }
        let span_height = top - bottom;
        let horizontal_span = (columns[first].center.x - columns[second].center.x)
            .hypot(columns[first].center.y - columns[second].center.y);
        if let Some(workshop) = &config.workshop {
            // In Final_Print/13.11.pwscene every cell starts with two crossed
            // members. Its next lower endpoint follows the previous upper
            // endpoint plus crsInterval, independent of the angle.
            let rise = horizontal_span * workshop.cross_angle_deg.to_radians().tan();
            let mut low = (foundation_top(config) + workshop.cross_start_height_mm)
                .max(bottom + brace_collision_radius);
            let advance = (rise + workshop.cross_interval_mm)
                .max(brace_thickness)
                .max(0.05);
            let mut emitted = false;
            while low + rise <= top - brace_collision_radius {
                let high = low + rise;
                for (start_z, end_z) in [(low, high), (high, low)] {
                    let start = Vec3 {
                        z: start_z,
                        ..columns[first].center
                    };
                    let end = Vec3 {
                        z: end_z,
                        ..columns[second].center
                    };
                    if collision.capsule_clear(start, end, brace_collision_radius) {
                        append_workshop_strut(
                            output, start, end, brace_collision_radius,
                            brace_collision_radius, section_sides(config),
                        );
                        emitted = true;
                    }
                    // At 0 degrees the two members coincide.
                    if rise < 1.0e-7 {
                        break;
                    }
                }
                low += advance;
            }
            if emitted {
                degree[first] += 1;
                degree[second] += 1;
            }
            continue;
        }
        let preferred_cell_height =
            if config.reinforcement_pattern == ReinforcementPattern::Horizontal {
                config.reinforcement_interval_mm
            } else {
                let angle_height =
                    horizontal_span * config.bracing_angle_deg.to_radians().tan().max(0.05);
                (config.reinforcement_interval_mm + angle_height) * 0.5
            }
            .min(config.maximum_unsupported_length_mm);
        let requested_brace_count = (span_height / preferred_cell_height.max(0.1))
            .floor()
            .max(1.0) as usize;
        // A user may deliberately request a thick partition. Do not emit
        // overlapping rectangular solids: retain a full-thickness gap between
        // their centre planes while keeping one brace when exactly one fits.
        let non_overlapping_brace_count = if span_height < config.reinforcement_thickness_mm * 2.0 {
            1
        } else {
            (span_height / config.reinforcement_thickness_mm - 1.0)
                .floor()
                .max(1.0) as usize
        };
        let brace_count = requested_brace_count.min(non_overlapping_brace_count);
        let point = |column: SupportColumn, z| Vec3 {
            x: column.center.x,
            y: column.center.y,
            z,
        };
        let mut emitted = false;
        match config.reinforcement_pattern {
            ReinforcementPattern::Horizontal => {
                for brace in 1..=brace_count {
                    let z = bottom + span_height * brace as f64 / (brace_count + 1) as f64;
                    let start = point(columns[first], z);
                    let end = point(columns[second], z);
                    if collision.capsule_clear(start, end, brace_collision_radius) {
                        append_horizontal_partition(output, start, end, brace_thickness);
                        emitted = true;
                    }
                }
            }
            ReinforcementPattern::Diagonal | ReinforcementPattern::Cross => {
                // Keep the square beam cross-section inside both columns'
                // common height. Consecutive one-way cells alternate their
                // slope, reproducing Workshop's removable zig-zag lattice.
                let lower = bottom + brace_collision_radius;
                let upper = top - brace_collision_radius;
                if upper > lower {
                    for cell in 0..brace_count {
                        let low = lower + (upper - lower) * cell as f64 / brace_count as f64;
                        let high = lower + (upper - lower) * (cell + 1) as f64 / brace_count as f64;
                        let rising = cell % 2 == 0;
                        let start = point(columns[first], if rising { low } else { high });
                        let end = point(columns[second], if rising { high } else { low });
                        if collision.capsule_clear(start, end, brace_collision_radius) {
                            append_diagonal_partition(output, start, end, brace_thickness);
                            emitted = true;
                        }
                        if config.reinforcement_pattern == ReinforcementPattern::Cross {
                            let reverse_start =
                                point(columns[first], if rising { high } else { low });
                            let reverse_end =
                                point(columns[second], if rising { low } else { high });
                            if collision.capsule_clear(
                                reverse_start,
                                reverse_end,
                                brace_collision_radius,
                            ) {
                                append_diagonal_partition(
                                    output,
                                    reverse_start,
                                    reverse_end,
                                    brace_thickness,
                                );
                                emitted = true;
                            }
                        }
                    }
                }
            }
        }
        if emitted {
            degree[first] += 1;
            degree[second] += 1;
        }
    }
}

/// Appends a closed rectangular beam whose top and bottom are parallel to the
/// LCD. Unlike a round strut, each intersecting layer receives the same full
/// longitudinal strip instead of a progressively narrowing ellipse.
fn append_horizontal_partition(output: &mut Vec<Triangle>, start: Vec3, end: Vec3, thickness: f64) {
    let dx = end.x - start.x;
    let dy = end.y - start.y;
    let length = dx.hypot(dy);
    if length <= 1.0e-9 || thickness <= 0.0 {
        return;
    }
    let half = thickness * 0.5;
    let perpendicular_x = -dy / length * half;
    let perpendicular_y = dx / length * half;
    let bottom_z = start.z.min(end.z) - half;
    let top_z = start.z.max(end.z) + half;
    let bottom = [
        Vec3 {
            x: start.x - perpendicular_x,
            y: start.y - perpendicular_y,
            z: bottom_z,
        },
        Vec3 {
            x: end.x - perpendicular_x,
            y: end.y - perpendicular_y,
            z: bottom_z,
        },
        Vec3 {
            x: end.x + perpendicular_x,
            y: end.y + perpendicular_y,
            z: bottom_z,
        },
        Vec3 {
            x: start.x + perpendicular_x,
            y: start.y + perpendicular_y,
            z: bottom_z,
        },
    ];
    let top = bottom.map(|point| Vec3 { z: top_z, ..point });
    output.extend([
        Triangle([bottom[0], bottom[2], bottom[1]]),
        Triangle([bottom[0], bottom[3], bottom[2]]),
        Triangle([top[0], top[1], top[2]]),
        Triangle([top[0], top[2], top[3]]),
        Triangle([bottom[0], bottom[1], top[1]]),
        Triangle([bottom[0], top[1], top[0]]),
        Triangle([bottom[1], bottom[2], top[2]]),
        Triangle([bottom[1], top[2], top[1]]),
        Triangle([bottom[2], bottom[3], top[3]]),
        Triangle([bottom[2], top[3], top[2]]),
        Triangle([bottom[3], bottom[0], top[0]]),
        Triangle([bottom[3], top[0], top[3]]),
    ]);
}

/// Appends a closed square-section beam aligned with an arbitrary 3D segment.
/// Horizontal braces deliberately use `append_horizontal_partition` instead,
/// retaining their LCD-parallel top and bottom faces.
fn append_diagonal_partition(output: &mut Vec<Triangle>, start: Vec3, end: Vec3, thickness: f64) {
    let dx = end.x - start.x;
    let dy = end.y - start.y;
    let dz = end.z - start.z;
    let length = (dx * dx + dy * dy + dz * dz).sqrt();
    let horizontal_length = dx.hypot(dy);
    if length <= 1.0e-9 || thickness <= 0.0 {
        return;
    }
    let axis = Vec3 {
        x: dx / length,
        y: dy / length,
        z: dz / length,
    };
    let lateral_unit = if horizontal_length > 1.0e-9 {
        Vec3 {
            x: -dy / horizontal_length,
            y: dx / horizontal_length,
            z: 0.0,
        }
    } else {
        Vec3 {
            x: 1.0,
            y: 0.0,
            z: 0.0,
        }
    };
    let normal_unit = Vec3 {
        x: axis.y * lateral_unit.z - axis.z * lateral_unit.y,
        y: axis.z * lateral_unit.x - axis.x * lateral_unit.z,
        z: axis.x * lateral_unit.y - axis.y * lateral_unit.x,
    };
    let half = thickness * 0.5;
    let corners = |centre: Vec3| {
        let offset = |lateral: f64, normal: f64| Vec3 {
            x: centre.x + (lateral_unit.x * lateral + normal_unit.x * normal) * half,
            y: centre.y + (lateral_unit.y * lateral + normal_unit.y * normal) * half,
            z: centre.z + (lateral_unit.z * lateral + normal_unit.z * normal) * half,
        };
        [
            offset(-1.0, -1.0),
            offset(1.0, -1.0),
            offset(1.0, 1.0),
            offset(-1.0, 1.0),
        ]
    };
    let first = corners(start);
    let second = corners(end);
    output.extend([
        Triangle([first[0], first[2], first[1]]),
        Triangle([first[0], first[3], first[2]]),
        Triangle([second[0], second[1], second[2]]),
        Triangle([second[0], second[2], second[3]]),
        Triangle([first[0], first[1], second[1]]),
        Triangle([first[0], second[1], second[0]]),
        Triangle([first[1], first[2], second[2]]),
        Triangle([first[1], second[2], second[1]]),
        Triangle([first[2], first[3], second[3]]),
        Triangle([first[2], second[3], second[2]]),
        Triangle([first[3], first[0], second[0]]),
        Triangle([first[3], second[0], second[3]]),
    ]);
}

fn nearest_surface_normal(
    index: &super::spatial::TriangleIndex<'_>,
    contact: Vec3,
    tolerance: f64,
) -> Option<Vec3> {
    let mut nearest = None::<(f64, Vec3)>;
    index.any_hit(contact, contact, tolerance, |triangle| {
        let distance = point_triangle_distance_squared(contact, triangle);
        if distance <= tolerance * tolerance && nearest.is_none_or(|old| distance < old.0) {
            nearest = Some((distance, triangle_normal(triangle)));
        }
        false
    });
    nearest.map(|(_, normal)| normal)
}

fn highest_surface_below(
    index: &super::spatial::TriangleIndex<'_>,
    minimum_z: f64,
    x: f64,
    y: f64,
    contact_z: f64,
) -> Option<f64> {
    let top = contact_z - 0.5;
    if top < minimum_z {
        return None;
    }
    let mut highest: Option<f64> = None;
    index.any_hit(
        Vec3 { x, y, z: minimum_z },
        Vec3 { x, y, z: top },
        0.0,
        |triangle| {
            if let Some(z) = vertical_intersection(triangle, x, y).filter(|z| *z < top) {
                highest = Some(highest.map_or(z, |old| old.max(z)));
            }
            false // Visit every candidate; do not stop at the first surface.
        },
    );
    highest
}

fn vertical_intersection(triangle: Triangle, x: f64, y: f64) -> Option<f64> {
    let [a, b, c] = triangle.0;
    let denominator = (b.y - c.y) * (a.x - c.x) + (c.x - b.x) * (a.y - c.y);
    if denominator.abs() < 1.0e-12 {
        return None;
    }
    let first = ((b.y - c.y) * (x - c.x) + (c.x - b.x) * (y - c.y)) / denominator;
    let second = ((c.y - a.y) * (x - c.x) + (a.x - c.x) * (y - c.y)) / denominator;
    let third = 1.0 - first - second;
    if first >= -1.0e-8 && second >= -1.0e-8 && third >= -1.0e-8 {
        Some(first * a.z + second * b.z + third * c.z)
    } else {
        None
    }
}

fn find_inclined_pillar_root(
    collision: &CollisionIndex<'_>,
    contact: Vec3,
    surface_normal: Vec3,
    config: &SupportConfig,
    build_volume_mm: [f64; 3],
    base_z: f64,
) -> Option<Vec3> {
    if config.pillar_angle_deg <= 0.0 {
        return None;
    }
    let shoulder = contact_shoulder(contact, surface_normal, config);
    let base_top_z = base_z + config.base_height_mm;
    let available = shoulder.z - base_top_z;
    if available <= 0.0 {
        return None;
    }
    let maximum_radius = (available * config.pillar_angle_deg.to_radians().tan())
        .min(config.maximum_unsupported_length_mm)
        .max(0.0);
    let step = config
        .base_diameter_mm
        .max(config.minimum_support_spacing_mm);
    let rings = (maximum_radius / step).ceil() as usize;
    let base_radius = config.base_diameter_mm * 0.5;
    let capsule_radius = config.trunk_diameter_mm * 0.5 + config.collision_clearance_mm;
    for ring in 1..=rings.max(1) {
        let radius = (ring as f64 * step).min(maximum_radius);
        if radius <= 1.0e-9 {
            continue;
        }
        let samples = (std::f64::consts::TAU * radius / step).ceil().max(8.0) as usize;
        for sample in 0..samples {
            let angle = std::f64::consts::TAU * sample as f64 / samples as f64;
            let root = Vec3 {
                x: contact.x + radius * angle.cos(),
                y: contact.y + radius * angle.sin(),
                z: base_z,
            };
            if root.x - base_radius < -build_volume_mm[0] * 0.5
                || root.x + base_radius > build_volume_mm[0] * 0.5
                || root.y - base_radius < -build_volume_mm[1] * 0.5
                || root.y + base_radius > build_volume_mm[1] * 0.5
            {
                continue;
            }
            let base_top = Vec3 {
                z: base_top_z,
                ..root
            };
            if collision.capsule_clear(base_top, shoulder, capsule_radius) {
                return Some(root);
            }
        }
    }
    None
}

fn append_inclined_pillar(
    output: &mut Vec<Triangle>,
    root: Vec3,
    contact: Vec3,
    surface_normal: Vec3,
    config: &SupportConfig,
) {
    let sides = if config.shape == SupportShape::Square {
        4
    } else {
        config.radial_segments.max(6) as usize
    };
    let base_radius = config.base_diameter_mm * 0.5;
    let trunk_radius = config.trunk_diameter_mm * 0.5;
    let lower_radius = (trunk_radius * (1.0 + config.pillar_taper)).min(base_radius);
    let base_top = Vec3 {
        z: root.z + config.base_height_mm,
        ..root
    };
    append_tiered_solid(
        output,
        root.x,
        root.y,
        &[(root.z, base_radius), (base_top.z, base_radius)],
        sides,
        0.0,
    );
    let mut shoulder = contact_shoulder(contact, surface_normal, config);
    shoulder.z = shoulder.z.max(base_top.z);
    append_strut(
        output,
        base_top,
        shoulder,
        lower_radius,
        trunk_radius,
        sides,
    );
    append_workshop_top_joint(
        output,
        shoulder,
        base_top,
        contact,
        trunk_radius,
        config,
    );
    append_contact_tip(
        output,
        shoulder,
        contact,
        surface_normal,
        [trunk_radius, config.tip_diameter_mm * 0.5],
        config,
    );
}

#[cfg(test)]
fn append_pillar(output: &mut Vec<Triangle>, contact: Vec3, base_z: f64, config: &SupportConfig) {
    append_pillar_normal(output, contact, downward_normal(), base_z, config);
}

fn append_pillar_normal(
    output: &mut Vec<Triangle>,
    contact: Vec3,
    surface_normal: Vec3,
    base_z: f64,
    config: &SupportConfig,
) {
    let shoulder = contact_shoulder(contact, surface_normal, config);
    let base_on_platform = base_z <= foundation_top(config) + 1.0e-6;
    let mut lower_trunk_z = if base_on_platform {
        (base_z + config.base_height_mm).min(shoulder.z)
    } else {
        base_z
    };
    if !base_on_platform && let Some(workshop) = config.workshop.as_ref() {
        lower_trunk_z = (base_z + workshop.bottom_length_mm).min(shoulder.z);
    }
    let upper_trunk_z = shoulder.z.max(lower_trunk_z);
    let trunk_radius = config.trunk_diameter_mm * 0.5;
    let tip_radius = config.tip_diameter_mm * 0.5;
    let tip_start_radius = (tip_radius
        + effective_tip_length(config) * config.tip_angle_deg.to_radians().tan())
    .min(trunk_radius)
    .max(tip_radius);
    let base_radius = config.base_diameter_mm * 0.5;
    let lower_radius = match config.shape {
        SupportShape::Branch | SupportShape::Cylinder | SupportShape::Square => {
            (trunk_radius * (1.0 + config.pillar_taper)).min(base_radius)
        }
        SupportShape::Tapered => {
            (trunk_radius * (1.0 + config.pillar_taper.max(0.35))).min(base_radius)
        }
    };
    let sides = match config.shape {
        SupportShape::Square => 4,
        _ => config.radial_segments.max(6) as usize,
    };
    let rotation = if config.shape == SupportShape::Square {
        std::f64::consts::FRAC_PI_4
    } else {
        0.0
    };

    let mut tiers = Vec::<(f64, f64)>::new();
    if base_on_platform {
        tiers.push((base_z, base_radius));
        let platform_foot = config
            .workshop
            .as_ref()
            .is_some_and(|workshop| workshop.platform_connection_enabled);
        tiers.push((
            lower_trunk_z,
            if platform_foot {
                lower_radius
            } else {
                base_radius
            },
        ));
    } else {
        if let Some(workshop) = config.workshop.as_ref() {
            let embedded = (base_z - workshop.bottom_distance_in_model_mm).max(0.0);
            let bottom_tip_radius = workshop.bottom_top_width_mm * 0.5;
            let bottom_link_radius = workshop.bottom_contact_width_mm * 0.5;
            tiers.push((embedded, bottom_tip_radius));
            tiers.push((lower_trunk_z, bottom_link_radius));
        } else {
            tiers.push((base_z, lower_radius));
        }
    }
    let bottom_connection = !base_on_platform && config.workshop.is_some();
    if bottom_connection {
        let transition_z = (lower_trunk_z + config.trunk_diameter_mm).min(upper_trunk_z);
        if transition_z > lower_trunk_z + 1.0e-9 {
            tiers.push((transition_z, lower_radius));
        }
    } else if tiers
        .last()
        .is_none_or(|(z, radius)| (*z - lower_trunk_z).abs() > 1.0e-9 || *radius != lower_radius)
    {
        tiers.push((lower_trunk_z, lower_radius));
    }
    if tiers
        .last()
        .is_some_and(|(z, _)| upper_trunk_z > *z + 1.0e-9)
    {
        tiers.push((upper_trunk_z, tip_start_radius));
    } else if let Some(last) = tiers.last_mut() {
        last.1 = tip_start_radius;
    }
    append_tiered_solid(output, shoulder.x, shoulder.y, &tiers, sides, rotation);
    append_workshop_top_joint(
        output,
        shoulder,
        Vec3 { z: lower_trunk_z, ..shoulder },
        contact,
        tip_start_radius,
        config,
    );
    append_contact_tip(
        output,
        shoulder,
        contact,
        surface_normal,
        [tip_start_radius, config.tip_diameter_mm * 0.5],
        config,
    );
}

fn append_tiered_solid(
    output: &mut Vec<Triangle>,
    x: f64,
    y: f64,
    tiers: &[(f64, f64)],
    sides: usize,
    rotation: f64,
) {
    let rings = tiers
        .iter()
        .map(|(z, radius)| {
            (0..sides)
                .map(|index| {
                    let angle = rotation + index as f64 * std::f64::consts::TAU / sides as f64;
                    Vec3 {
                        x: x + radius * angle.cos(),
                        y: y + radius * angle.sin(),
                        z: *z,
                    }
                })
                .collect::<Vec<_>>()
        })
        .collect::<Vec<_>>();
    for pair in rings.windows(2) {
        for index in 0..sides {
            let next = (index + 1) % sides;
            output.push(Triangle([pair[0][index], pair[0][next], pair[1][next]]));
            output.push(Triangle([pair[0][index], pair[1][next], pair[1][index]]));
        }
    }
    let bottom = Vec3 {
        x,
        y,
        z: tiers[0].0,
    };
    let top = Vec3 {
        x,
        y,
        z: tiers.last().expect("pillar has tiers").0,
    };
    for index in 0..sides {
        let next = (index + 1) % sides;
        output.push(Triangle([bottom, rings[0][next], rings[0][index]]));
        let last = rings.last().expect("pillar has rings");
        output.push(Triangle([top, last[index], last[next]]));
    }
}

fn append_strut(
    output: &mut Vec<Triangle>,
    start: Vec3,
    end: Vec3,
    start_radius: f64,
    end_radius: f64,
    sides: usize,
) {
    append_strut_profile(
        output,
        start,
        end,
        &[(0.0, start_radius), (1.0, end_radius)],
        sides,
        false,
    );
}

fn append_workshop_strut(
    output: &mut Vec<Triangle>,
    start: Vec3,
    end: Vec3,
    lower_radius: f64,
    upper_radius: f64,
    sides: usize,
) {
    append_strut_profile(
        output, start, end, &[(0.0, lower_radius), (1.0, upper_radius)], sides, true,
    );
}

/// Sections start on local +X, then rotate through the shortest arc from +Z
/// to the segment direction, as in FUN_18004abb0.
fn workshop_section_axes(direction: Vec3) -> (Vec3, Vec3) {
    let Vec3 { x, y, z } = direction;
    if 1.0 + z < 1.0e-12 {
        return (Vec3 { x: -1.0, y: 0.0, z: 0.0 }, Vec3 { x: 0.0, y: 1.0, z: 0.0 });
    }
    let factor = 1.0 / (1.0 + z);
    let cross = -x * y * factor;
    (
        Vec3 { x: 1.0 - x * x * factor, y: cross, z: -x },
        Vec3 { x: cross, y: 1.0 - y * y * factor, z: -y },
    )
}

fn append_strut_profile(
    output: &mut Vec<Triangle>,
    start: Vec3,
    end: Vec3,
    profile: &[(f64, f64)],
    sides: usize,
    workshop: bool,
) {
    let axis = Vec3 {
        x: end.x - start.x,
        y: end.y - start.y,
        z: end.z - start.z,
    };
    let length = (axis.x * axis.x + axis.y * axis.y + axis.z * axis.z).sqrt();
    if length <= 1.0e-9 {
        return;
    }
    let direction = Vec3 {
        x: axis.x / length,
        y: axis.y / length,
        z: axis.z / length,
    };
    let reference = if direction.z.abs() < 0.9 {
        Vec3 {
            x: 0.0,
            y: 0.0,
            z: 1.0,
        }
    } else {
        Vec3 {
            x: 1.0,
            y: 0.0,
            z: 0.0,
        }
    };
    let (first, second, phase) = if workshop {
        let (first, second) = workshop_section_axes(direction);
        (first, second, 0.0)
    } else {
        let first = normalize(cross(direction, reference));
        (first, normalize(cross(direction, first)), 0.5)
    };
    let ring = |center: Vec3, radius: f64| {
        (0..sides)
            .map(|index| {
                let angle = (index as f64 + phase) * std::f64::consts::TAU / sides as f64;
                Vec3 {
                    x: center.x + radius * (first.x * angle.cos() + second.x * angle.sin()),
                    y: center.y + radius * (first.y * angle.cos() + second.y * angle.sin()),
                    z: center.z + radius * (first.z * angle.cos() + second.z * angle.sin()),
                }
            })
            .collect::<Vec<_>>()
    };
    let mut bottom = ring(start, profile[0].1);
    for index in 0..sides {
        let next = (index + 1) % sides;
        output.push(Triangle([start, bottom[next], bottom[index]]));
    }
    for &(fraction, radius) in &profile[1..] {
        let top = ring(add_scaled(start, axis, fraction), radius);
        for index in 0..sides {
            let next = (index + 1) % sides;
            output.push(Triangle([bottom[index], bottom[next], top[next]]));
            output.push(Triangle([bottom[index], top[next], top[index]]));
        }
        bottom = top;
    }
    for index in 0..sides {
        let next = (index + 1) % sides;
        output.push(Triangle([end, bottom[index], bottom[next]]));
    }
}

fn append_sphere(output: &mut Vec<Triangle>, center: Vec3, radius: f64, sides: usize) {
    let latitudes = (sides / 2).max(4);
    let rings = (1..latitudes)
        .map(|latitude| {
            let polar = latitude as f64 * std::f64::consts::PI / latitudes as f64;
            let ring_radius = radius * polar.sin();
            let z = center.z + radius * polar.cos();
            (0..sides)
                .map(|longitude| {
                    let azimuth = longitude as f64 * std::f64::consts::TAU / sides as f64;
                    Vec3 {
                        x: center.x + ring_radius * azimuth.cos(),
                        y: center.y + ring_radius * azimuth.sin(),
                        z,
                    }
                })
                .collect::<Vec<_>>()
        })
        .collect::<Vec<_>>();
    let north = Vec3 {
        z: center.z + radius,
        ..center
    };
    let south = Vec3 {
        z: center.z - radius,
        ..center
    };
    let first = &rings[0];
    let last = rings.last().expect("sphere has latitude rings");
    for longitude in 0..sides {
        let next = (longitude + 1) % sides;
        output.push(Triangle([north, first[longitude], first[next]]));
        output.push(Triangle([south, last[next], last[longitude]]));
    }
    for pair in rings.windows(2) {
        for longitude in 0..sides {
            let next = (longitude + 1) % sides;
            output.push(Triangle([
                pair[0][longitude],
                pair[1][longitude],
                pair[1][next],
            ]));
            output.push(Triangle([pair[0][longitude], pair[1][next], pair[0][next]]));
        }
    }
}

fn segment_triangle_distance_squared(start: Vec3, end: Vec3, triangle: Triangle) -> f64 {
    if segment_intersects_triangle(start, end, triangle) {
        return 0.0;
    }
    let [a, b, c] = triangle.0;
    point_triangle_distance_squared(start, triangle)
        .min(point_triangle_distance_squared(end, triangle))
        .min(segment_segment_distance_squared(start, end, a, b))
        .min(segment_segment_distance_squared(start, end, b, c))
        .min(segment_segment_distance_squared(start, end, c, a))
}

fn segment_intersects_triangle(start: Vec3, end: Vec3, triangle: Triangle) -> bool {
    triangle_intersection_fraction(start, end, triangle).is_some()
}

fn triangle_intersection_fraction(start: Vec3, end: Vec3, triangle: Triangle) -> Option<f64> {
    let [a, b, c] = triangle.0;
    let direction = subtract(end, start);
    let edge_ab = subtract(b, a);
    let edge_ac = subtract(c, a);
    let perpendicular = cross(direction, edge_ac);
    let determinant = dot(edge_ab, perpendicular);
    if determinant.abs() <= 1.0e-12 {
        return None;
    }
    let inverse = 1.0 / determinant;
    let from_a = subtract(start, a);
    let u = inverse * dot(from_a, perpendicular);
    if !(-1.0e-10..=1.0 + 1.0e-10).contains(&u) {
        return None;
    }
    let q = cross(from_a, edge_ab);
    let v = inverse * dot(direction, q);
    if v < -1.0e-10 || u + v > 1.0 + 1.0e-10 {
        return None;
    }
    let along_segment = inverse * dot(edge_ac, q);
    (-1.0e-10..=1.0 + 1.0e-10)
        .contains(&along_segment)
        .then_some(along_segment)
}

fn point_triangle_distance_squared(point: Vec3, triangle: Triangle) -> f64 {
    let [a, b, c] = triangle.0;
    let ab = subtract(b, a);
    let ac = subtract(c, a);
    if dot(cross(ab, ac), cross(ab, ac)) <= 1.0e-24 {
        return point_segment_distance_squared(point, a, b)
            .min(point_segment_distance_squared(point, b, c))
            .min(point_segment_distance_squared(point, c, a));
    }
    let ap = subtract(point, a);
    let d1 = dot(ab, ap);
    let d2 = dot(ac, ap);
    if d1 <= 0.0 && d2 <= 0.0 {
        return dot(ap, ap);
    }

    let bp = subtract(point, b);
    let d3 = dot(ab, bp);
    let d4 = dot(ac, bp);
    if d3 >= 0.0 && d4 <= d3 {
        return dot(bp, bp);
    }

    let edge_ab_region = d1 * d4 - d3 * d2;
    if edge_ab_region <= 0.0 && d1 >= 0.0 && d3 <= 0.0 {
        let fraction = d1 / (d1 - d3);
        return dot(
            subtract(point, add_scaled(a, ab, fraction)),
            subtract(point, add_scaled(a, ab, fraction)),
        );
    }

    let cp = subtract(point, c);
    let d5 = dot(ab, cp);
    let d6 = dot(ac, cp);
    if d6 >= 0.0 && d5 <= d6 {
        return dot(cp, cp);
    }

    let edge_ac_region = d5 * d2 - d1 * d6;
    if edge_ac_region <= 0.0 && d2 >= 0.0 && d6 <= 0.0 {
        let fraction = d2 / (d2 - d6);
        let closest = add_scaled(a, ac, fraction);
        let delta = subtract(point, closest);
        return dot(delta, delta);
    }

    let edge_bc_region = d3 * d6 - d5 * d4;
    if edge_bc_region <= 0.0 && d4 - d3 >= 0.0 && d5 - d6 >= 0.0 {
        let fraction = (d4 - d3) / ((d4 - d3) + (d5 - d6));
        let closest = add_scaled(b, subtract(c, b), fraction);
        let delta = subtract(point, closest);
        return dot(delta, delta);
    }

    let denominator = 1.0 / (edge_ab_region + edge_ac_region + edge_bc_region);
    let v = edge_ac_region * denominator;
    let w = edge_ab_region * denominator;
    let closest = Vec3 {
        x: a.x + ab.x * v + ac.x * w,
        y: a.y + ab.y * v + ac.y * w,
        z: a.z + ab.z * v + ac.z * w,
    };
    let delta = subtract(point, closest);
    dot(delta, delta)
}

fn segment_segment_distance_squared(
    first_start: Vec3,
    first_end: Vec3,
    second_start: Vec3,
    second_end: Vec3,
) -> f64 {
    let first = subtract(first_end, first_start);
    let second = subtract(second_end, second_start);
    let between = subtract(first_start, second_start);
    let first_length = dot(first, first);
    let second_length = dot(second, second);
    let epsilon = 1.0e-18;
    let (mut first_fraction, mut second_fraction);
    if first_length <= epsilon && second_length <= epsilon {
        return dot(between, between);
    }
    if first_length <= epsilon {
        first_fraction = 0.0;
        second_fraction = (dot(second, between) / second_length).clamp(0.0, 1.0);
    } else {
        let first_projection = dot(first, between);
        if second_length <= epsilon {
            second_fraction = 0.0;
            first_fraction = (-first_projection / first_length).clamp(0.0, 1.0);
        } else {
            let shared_projection = dot(first, second);
            let second_projection = dot(second, between);
            let denominator = first_length * second_length - shared_projection * shared_projection;
            first_fraction = if denominator.abs() > epsilon {
                ((shared_projection * second_projection - first_projection * second_length)
                    / denominator)
                    .clamp(0.0, 1.0)
            } else {
                0.0
            };
            second_fraction =
                (shared_projection * first_fraction + second_projection) / second_length;
            if second_fraction < 0.0 {
                second_fraction = 0.0;
                first_fraction = (-first_projection / first_length).clamp(0.0, 1.0);
            } else if second_fraction > 1.0 {
                second_fraction = 1.0;
                first_fraction =
                    ((shared_projection - first_projection) / first_length).clamp(0.0, 1.0);
            }
        }
    }
    let first_point = add_scaled(first_start, first, first_fraction);
    let second_point = add_scaled(second_start, second, second_fraction);
    let delta = subtract(first_point, second_point);
    dot(delta, delta)
}

fn point_segment_distance_squared(point: Vec3, start: Vec3, end: Vec3) -> f64 {
    let segment = subtract(end, start);
    let length_squared = dot(segment, segment);
    let fraction = if length_squared <= 1.0e-18 {
        0.0
    } else {
        (dot(subtract(point, start), segment) / length_squared).clamp(0.0, 1.0)
    };
    let delta = subtract(point, add_scaled(start, segment, fraction));
    dot(delta, delta)
}

fn subtract(first: Vec3, second: Vec3) -> Vec3 {
    Vec3 {
        x: first.x - second.x,
        y: first.y - second.y,
        z: first.z - second.z,
    }
}

fn add_scaled(origin: Vec3, direction: Vec3, scale: f64) -> Vec3 {
    Vec3 {
        x: origin.x + direction.x * scale,
        y: origin.y + direction.y * scale,
        z: origin.z + direction.z * scale,
    }
}

fn dot(first: Vec3, second: Vec3) -> f64 {
    first.x * second.x + first.y * second.y + first.z * second.z
}

fn cross(first: Vec3, second: Vec3) -> Vec3 {
    Vec3 {
        x: first.y * second.z - first.z * second.y,
        y: first.z * second.x - first.x * second.z,
        z: first.x * second.y - first.y * second.x,
    }
}

fn triangle_normal(triangle: Triangle) -> Vec3 {
    let [a, b, c] = triangle.0;
    let first = Vec3 {
        x: b.x - a.x,
        y: b.y - a.y,
        z: b.z - a.z,
    };
    let second = Vec3 {
        x: c.x - a.x,
        y: c.y - a.y,
        z: c.z - a.z,
    };
    normalize(Vec3 {
        x: first.y * second.z - first.z * second.y,
        y: first.z * second.x - first.x * second.z,
        z: first.x * second.y - first.y * second.x,
    })
}

fn triangle_area(triangle: Triangle) -> f64 {
    let normal = triangle_normal_unnormalized(triangle);
    (normal.x * normal.x + normal.y * normal.y + normal.z * normal.z).sqrt() * 0.5
}

fn triangle_normal_unnormalized(triangle: Triangle) -> Vec3 {
    let [a, b, c] = triangle.0;
    Vec3 {
        x: (b.y - a.y) * (c.z - a.z) - (b.z - a.z) * (c.y - a.y),
        y: (b.z - a.z) * (c.x - a.x) - (b.x - a.x) * (c.z - a.z),
        z: (b.x - a.x) * (c.y - a.y) - (b.y - a.y) * (c.x - a.x),
    }
}

fn normalize(point: Vec3) -> Vec3 {
    let length = (point.x * point.x + point.y * point.y + point.z * point.z).sqrt();
    if length == 0.0 {
        Vec3::default()
    } else {
        Vec3 {
            x: point.x / length,
            y: point.y / length,
            z: point.z / length,
        }
    }
}

fn distance(first: Vec3, second: Vec3) -> f64 {
    ((first.x - second.x).powi(2) + (first.y - second.y).powi(2) + (first.z - second.z).powi(2))
        .sqrt()
}

#[cfg(test)]
mod tests {
    #[test]
    fn indexed_polygon_predicate_matches_original_at_edges_and_interiors() {
        use super::*;
        for n in [3, 4, 31, 257] {
            let polygon = (0..n)
                .map(|i| {
                    let angle = i as f64 * std::f64::consts::TAU / n as f64;
                    let radius = if i % 2 == 0 { 8.0 } else { 4.0 };
                    Vec2 {
                        x: radius * angle.cos(),
                        y: radius * angle.sin(),
                    }
                })
                .collect::<Vec<_>>();
            for polygon in [polygon.clone(), polygon.into_iter().rev().collect()] {
                let query = PolygonQuery::new(&polygon);
                for p in polygon.iter().copied().chain((-45..=45).flat_map(|x| {
                    (-45..=45).map(move |y| Vec2 {
                        x: x as f64 * 0.2,
                        y: y as f64 * 0.2,
                    })
                })) {
                    assert_eq!(
                        query.contains(&polygon, p),
                        point_in_polygon(p, &polygon),
                        "{n} {p:?}"
                    );
                }
            }
        }
    }

    use super::*;

    #[test]
    fn workshop_tip_clears_its_contact_face_but_cannot_pass_through_another_wall() {
        let contact = Vec3 {
            x: 0.0,
            y: 0.0,
            z: 10.0,
        };
        let shoulder = Vec3 { z: 8.0, ..contact };
        let face = horizontal_triangle(contact.z, true);
        let bevel = Triangle([
            Vec3 {
                x: 0.15,
                y: -0.3,
                z: 9.95,
            },
            Vec3 {
                x: 0.15,
                y: 0.3,
                z: 9.95,
            },
            Vec3 {
                x: 0.0,
                y: 0.0,
                z: 10.0,
            },
        ]);
        let unobstructed = Mesh {
            triangles: vec![face, bevel],
        };
        assert!(CollisionIndex::new(&unobstructed).contact_link_clear(
            shoulder,
            contact,
            downward_normal(),
            [0.7, 0.25],
        ));
        for wall_z in [9.0, 9.95] {
            let blocked = Mesh {
                triangles: vec![face, horizontal_triangle(wall_z, false)],
            };
            assert!(!CollisionIndex::new(&blocked).contact_link_clear(
                shoulder,
                contact,
                downward_normal(),
                [0.7, 0.25],
            ));
        }
    }

    #[test]
    fn workshop_perimeter_samples_a_narrow_underside_between_grid_columns() {
        let mut triangles = Vec::new();
        append_box_solid(
            &mut triangles,
            Vec3 { x: 0.0, y: 0.0, z: 5.0 },
            Vec3 { x: 1.25, y: 20.0, z: 6.0 },
        );
        let model = Mesh { triangles };
        let mut config = SupportConfig::heavy().with_workshop_parameters();
        let contacts = auto_contacts(&model, &config, 0.0);
        assert!(contacts.len() >= 8);
        assert!(contacts.iter().all(|contact| {
            let [x, y, z] = contact.point.contact_mm;
            (0.5 - 1.0e-6..=0.75 + 1.0e-6).contains(&x)
                && (0.5 - 1.0e-6..=19.5 + 1.0e-6).contains(&y)
                && (z - 5.0).abs() < 1.0e-6
        }));
        config.workshop = None;
        assert!(auto_contacts(&model, &config, 0.0).is_empty());
    }

    #[test]
    fn support_obstacle_index_rejects_crossing_arms_across_cell_boundaries() {
        let p = |x, y, z| Vec3 { x, y, z };
        let mut obstacles = SupportObstacles::default();
        obstacles.insert(SupportSpan::new(p(-7.0, -7.0, 1.0), p(7.0, 7.0, 5.0), 0.5));
        let crossing = |z| SupportSpan::new(p(7.0, -7.0, z), p(-7.0, 7.0, z), 0.5);
        assert!(!obstacles.clear(crossing(3.0)));
        assert!(obstacles.clear(crossing(5.0)));
    }

    #[test]
    fn direct_workshop_trunk_has_a_structural_joint_without_ball_contact() {
        let config = SupportConfig::heavy().with_workshop_parameters();
        assert!(!config.workshop.as_ref().unwrap().top_ball_contact);
        let root = Vec3 {
            z: foundation_top(&config),
            ..Default::default()
        };
        let shoulder = Vec3 { z: 8.21, ..root };
        let anchor = SupportAnchor {
            contact: Vec3 {
                z: shoulder.z + config.tip_height_mm,
                ..root
            },
            surface_normal: downward_normal(),
            base_z: root.z,
            automatic: false,
            mandatory: false,
            risk: 0.0,
        };
        let route = TreeRoute {
            root,
            paths: vec![vec![shoulder]],
            contact_indices: vec![0],
            load: 1.0,
        };
        let model = Mesh {
            triangles: Vec::new(),
        };
        let mut output = Vec::new();
        emit_tree_route(
            &mut output,
            &route,
            &[anchor],
            &config,
            &CollisionIndex::new(&model),
        );
        let width = config.workshop.as_ref().unwrap().branch_top_width_mm;
        assert!(output.iter().flat_map(|triangle| triangle.0).any(|point| {
            (point.z - shoulder.z - width * 0.5 * (std::f64::consts::PI / 32.0).sin()).abs() < 1.0e-6
                && point.x.hypot(point.y) > width * 0.49
        }));
    }

    #[test]
    fn workshop_branch_junction_is_rounded_at_the_trunk_attachment() {
        let config = SupportConfig::heavy().with_workshop_parameters();
        let p = |x, y, z| Vec3 { x, y, z };
        let root = p(4.0, -5.0, foundation_top(&config));
        let join = p(root.x, root.y, 8.27);
        let shoulder = p(8.0, -1.0, 14.23);
        let route = TreeRoute {
            root,
            paths: vec![vec![join, shoulder]],
            contact_indices: vec![0],
            load: 1.0,
        };
        let anchors = [SupportAnchor {
            contact: p(
                shoulder.x,
                shoulder.y,
                shoulder.z + effective_tip_length(&config),
            ),
            surface_normal: downward_normal(),
            base_z: root.z,
            automatic: false,
            mandatory: false,
            risk: 0.0,
        }];
        let model = Mesh {
            triangles: Vec::new(),
        };
        let mut output = Vec::new();
        emit_tree_route(
            &mut output,
            &route,
            &anchors,
            &config,
            &CollisionIndex::new(&model),
        );
        let radius = branch_flare_radius(&config);
        for z in [join.z - radius, join.z + radius] {
            assert!(
                output
                    .iter()
                    .flat_map(|triangle| triangle.0)
                    .any(|point| { distance(point, p(join.x, join.y, z)) < 1.0e-8 })
            );
        }
        let direction = normalize(subtract(shoulder, join));
        let first_ring =
            distance(join, shoulder) * branch_flare_fraction(join, shoulder, radius) * 0.25;
        assert!(
            output.iter().flat_map(|triangle| triangle.0).any(|point| {
                (dot(subtract(point, join), direction) - first_ring).abs() < 1.0e-8
            })
        );
        let support = Mesh { triangles: output };
        let layers = super::super::geometry::slice_support_mesh(&support, 0.05, 0.001, 0.02, &[])
            .expect("closed trunk/branch transition");
        for layer in layers.iter().filter(|layer| (layer.z - join.z).abs() < 0.4) {
            let contact = add_scaled(join, direction, (layer.z - join.z).max(0.0) / direction.z);
            assert!(
                layer.contours.iter().any(|contour| {
                    point_in_polygon(
                        Vec2 {
                            x: contact.x,
                            y: contact.y,
                        },
                        contour,
                    )
                }),
                "empty branch core at layer {}",
                layer.index
            );
        }
    }

    #[test]
    fn close_branches_stay_exposed_where_they_leave_a_rounded_joint() {
        let joint = Vec3 {
            x: 0.0,
            y: 0.0,
            z: 2.0,
        };
        let mut triangles = Vec::new();
        for y in [0.0, 0.02] {
            let end = Vec3 { x: 2.0, y, z: 4.0 };
            append_workshop_strut(&mut triangles, joint, end, 0.6, 0.5, 6);
        }
        append_sphere(&mut triangles, joint, 0.5, 16);
        let layers = super::super::geometry::slice_support_mesh(
            &Mesh { triangles },
            0.05,
            0.0168,
            0.1984,
            &[],
        )
        .unwrap();
        for layer in &layers[47..53] {
            let branch = Vec2 {
                x: layer.z - joint.z,
                y: 0.003,
            };
            assert!(
                layer.contours.iter().any(|contour| point_in_polygon(branch, contour)),
                "unexposed branch at z={:.3} mm",
                layer.z,
            );
        }
    }

    #[test]
    fn bvh_capsule_checks_match_exhaustive_triangle_tests() {
        let mut state = 12345_u64;
        let mut coordinate = || {
            state = state.wrapping_mul(6364136223846793005).wrapping_add(1);
            ((state >> 32) as u32 as f64 / u32::MAX as f64 - 0.5) * 40.0
        };
        let mut point = || Vec3 {
            x: coordinate(),
            y: coordinate(),
            z: coordinate(),
        };
        let mesh = Mesh {
            triangles: (0..192)
                .map(|_| Triangle([point(), point(), point()]))
                .collect(),
        };
        let index = CollisionIndex::new(&mesh);
        for query in 0..512 {
            let start = point();
            let mut end = point();
            match query % 8 {
                0 => end = start,
                1 => end.x = start.x,
                2 => {
                    end.x = start.x;
                    end.y = start.y;
                }
                _ => {}
            }
            let radius = [0.0, 0.05, 0.5, 2.0][query % 4];
            let brute_clear = mesh
                .triangles
                .iter()
                .all(|t| segment_triangle_distance_squared(start, end, *t) > radius * radius);
            assert_eq!(
                index.capsule_clear(start, end, radius),
                brute_clear,
                "query {query}"
            );
        }
    }

    #[test]
    fn indexed_surface_lookup_preserves_edge_tolerance_and_highest_hit() {
        let model = Mesh {
            triangles: vec![
                horizontal_triangle(5.0, false),
                horizontal_triangle(12.0, false),
            ],
        };
        let index = super::super::spatial::TriangleIndex::new(&model);
        for (x, y) in [
            (0.0, 0.0),
            (10.0, -10.0),
            (10.0 + 1.0e-8, -10.0),
            (30.0, 0.0),
        ] {
            for top in [5.0, 5.5, 8.0, 12.5, 15.0] {
                let brute = model
                    .triangles
                    .iter()
                    .filter_map(|t| vertical_intersection(*t, x, y))
                    .filter(|z| *z < top - 0.5)
                    .max_by(f64::total_cmp);
                assert_eq!(highest_surface_below(&index, 5.0, x, y, top), brute);
            }
        }
    }

    fn horizontal_triangle(z: f64, downward: bool) -> Triangle {
        let points = [
            Vec3 {
                x: -10.0,
                y: -10.0,
                z,
            },
            Vec3 { x: 0.0, y: 10.0, z },
            Vec3 {
                x: 10.0,
                y: -10.0,
                z,
            },
        ];
        if downward {
            Triangle(points)
        } else {
            Triangle([points[0], points[2], points[1]])
        }
    }

    #[test]
    fn creates_closed_support_pillar() {
        let config = SupportConfig {
            enabled: true,
            ..SupportConfig::medium()
        };
        let mut triangles = Vec::new();
        append_pillar(
            &mut triangles,
            Vec3 {
                x: 0.0,
                y: 0.0,
                z: 10.0,
            },
            0.0,
            &config,
        );
        assert!(!triangles.is_empty());
        assert!(
            triangles
                .iter()
                .flat_map(|triangle| triangle.0.iter())
                .all(|point| point.z >= 0.0)
        );
    }

    #[test]
    fn contact_tip_axis_is_perpendicular_to_the_contact_surface() {
        let config = SupportConfig {
            tip_shape: SupportTipShape::Cone,
            penetration_mm: 0.2,
            ..SupportConfig::medium()
        };
        let normal = normalize(Vec3 {
            x: 0.6,
            y: 0.0,
            z: -0.8,
        });
        let contact = Vec3 {
            x: 4.0,
            y: 2.0,
            z: 12.0,
        };
        let shoulder = contact_shoulder(contact, normal, &config);
        let axis = normalize(Vec3 {
            x: contact.x - shoulder.x,
            y: contact.y - shoulder.y,
            z: contact.z - shoulder.z,
        });
        assert!((dot(axis, normal) + 1.0).abs() < 1.0e-9);

        // Manual XYZ contacts recover the same normal from the model BVH
        // instead of silently reverting to a vertical tip.
        let triangle = Triangle([
            Vec3 {
                x: 0.0,
                y: 0.0,
                z: 10.0,
            },
            Vec3 {
                x: 0.0,
                y: 5.0,
                z: 10.0,
            },
            Vec3 {
                x: 5.0,
                y: 0.0,
                z: 13.0,
            },
        ]);
        let mesh = Mesh {
            triangles: vec![triangle],
        };
        let index = super::super::spatial::TriangleIndex::new(&mesh);
        let point = Vec3 {
            x: triangle.0.iter().map(|point| point.x).sum::<f64>() / 3.0,
            y: triangle.0.iter().map(|point| point.y).sum::<f64>() / 3.0,
            z: triangle.0.iter().map(|point| point.z).sum::<f64>() / 3.0,
        };
        let recovered = nearest_surface_normal(&index, point, 0.05).unwrap();
        assert!(dot(recovered, triangle_normal(triangle)) > 1.0 - 1.0e-9);

        let mut triangles = Vec::new();
        append_contact_tip(
            &mut triangles,
            shoulder,
            contact,
            normal,
            [config.trunk_diameter_mm * 0.5, config.tip_diameter_mm * 0.5],
            &config,
        );
        let maximum_depth = triangles
            .iter()
            .flat_map(|triangle| triangle.0)
            .map(|point| {
                dot(
                    Vec3 {
                        x: point.x - contact.x,
                        y: point.y - contact.y,
                        z: point.z - contact.z,
                    },
                    axis,
                )
            })
            .fold(f64::NEG_INFINITY, f64::max);
        assert!(
            (maximum_depth - config.penetration_mm).abs() < 1.0e-7,
            "tip depth drifted along the surface normal: {maximum_depth}"
        );
    }

    #[test]
    fn support_platform_is_closed_and_expands_the_model_footprint() {
        let config = SupportConfig {
            platform_thickness_mm: 1.25,
            platform_outset_mm: 3.0,
            // This test predates Workshop perforation and verifies the basic
            // closed rectangular compatibility platform in isolation.
            workshop: None,
            ..SupportConfig::medium()
        };
        let model = Mesh {
            triangles: vec![horizontal_triangle(10.0, true)],
        };
        let mut triangles = Vec::new();
        append_support_platform(&mut triangles, &model, &[], &config, [100.0, 100.0, 100.0])
            .expect("platform should fit the build plate");
        assert_eq!(triangles.len(), 12);
        let points = triangles.iter().flat_map(|triangle| triangle.0);
        let (minimum, maximum) = points.fold(
            (
                Vec3 {
                    x: f64::INFINITY,
                    y: f64::INFINITY,
                    z: f64::INFINITY,
                },
                Vec3 {
                    x: f64::NEG_INFINITY,
                    y: f64::NEG_INFINITY,
                    z: f64::NEG_INFINITY,
                },
            ),
            |(minimum, maximum), point| {
                (
                    Vec3 {
                        x: minimum.x.min(point.x),
                        y: minimum.y.min(point.y),
                        z: minimum.z.min(point.z),
                    },
                    Vec3 {
                        x: maximum.x.max(point.x),
                        y: maximum.y.max(point.y),
                        z: maximum.z.max(point.z),
                    },
                )
            },
        );
        assert_eq!(minimum.z, 0.0);
        assert_eq!(maximum.z, 1.25);
        assert!(minimum.x < -12.0);
        assert!(maximum.x > 12.0);
        assert!(minimum.y < -10.0);
        assert!(maximum.y > 12.0);
    }

    #[test]
    fn workshop_perforation_without_honeycomb_setting_uses_legacy_layout() {
        let mut config = SupportConfig::medium().with_workshop_parameters();
        let mut saved = serde_json::to_value(config.workshop.as_ref().unwrap()).unwrap();
        saved.as_object_mut().unwrap().remove("honeycombPerforation");
        config.workshop = Some(serde_json::from_value(saved).unwrap());
        let workshop = config.workshop.as_ref().unwrap();
        assert!(!workshop.honeycomb_perforation);

        let hull = [(-20.0, -20.0), (20.0, -20.0), (20.0, 20.0), (-20.0, 20.0)]
            .map(|(x, y)| Vec2 { x, y });
        let holes = workshop_perforations(&hull, &[], &config).unwrap();
        let first = polygon_centroid(&holes[0].contour).unwrap();
        let second = polygon_centroid(&holes[1].contour).unwrap();
        let radius = workshop.base_hole_radius_mm;
        let pitch = 2.0 * radius + workshop.base_hole_interval_mm;
        assert!((second.x - first.x - pitch).abs() < 1.0e-8);
        assert!((second.y - first.y).abs() < 1.0e-8);
        assert!((holes[0].contour[0].x - first.x - radius).abs() < 1.0e-8);
        assert!((holes[0].contour[0].y - first.y).abs() < 1.0e-8);
    }

    #[test]
    fn workshop_hex_perforations_have_equal_webs_in_all_six_directions() {
        let mut config = SupportConfig::medium().with_workshop_parameters();
        config.workshop.as_mut().unwrap().honeycomb_perforation = true;
        let workshop = config.workshop.as_ref().unwrap();
        let hull = [(-20.0, -20.0), (20.0, -20.0), (20.0, 20.0), (-20.0, 20.0)]
            .map(|(x, y)| Vec2 { x, y });
        let holes = workshop_perforations(&hull, &[], &config).unwrap();
        let centers = holes
            .iter()
            .map(|hole| polygon_centroid(&hole.contour).unwrap())
            .collect::<Vec<_>>();
        let (middle, center) = centers
            .iter()
            .enumerate()
            .min_by(|(_, a), (_, b)| a.x.hypot(a.y).total_cmp(&b.x.hypot(b.y)))
            .unwrap();
        let pitch = 3.0_f64.sqrt() * workshop.base_hole_radius_mm + workshop.base_hole_interval_mm;
        let mut adjacent = 0;
        for (i, neighbor) in centers.iter().enumerate() {
            let dx = neighbor.x - center.x;
            let dy = neighbor.y - center.y;
            if ((dx.hypot(dy)) - pitch).abs() > 1.0e-8 {
                continue;
            }
            adjacent += 1;
            let project = |p: &Vec2| (dx * (p.x - center.x) + dy * (p.y - center.y)) / pitch;
            let near_side = holes[middle]
                .contour
                .iter()
                .map(project)
                .fold(f64::NEG_INFINITY, f64::max);
            let far_side = holes[i]
                .contour
                .iter()
                .map(project)
                .fold(f64::INFINITY, f64::min);
            assert!((far_side - near_side - workshop.base_hole_interval_mm).abs() < 1.0e-8);
        }
        assert_eq!(adjacent, 6);
    }

    #[test]
    fn workshop_perforation_produces_negative_inner_layer_contours() {
        let config = SupportConfig::medium().with_workshop_parameters();
        let model = Mesh {
            triangles: vec![horizontal_triangle(10.0, true)],
        };
        let mut triangles = Vec::new();
        let holes =
            append_support_platform(&mut triangles, &model, &[], &config, [100.0, 100.0, 100.0])
                .unwrap();
        let mesh = Mesh { triangles };
        let layers =
            super::super::geometry::slice_support_mesh(&mesh, 0.25, 1.0e-6, 1.0e-6, &holes)
                .unwrap();
        let solid =
            super::super::geometry::slice_support_mesh(&mesh, 0.25, 1.0e-6, 1.0e-6, &[]).unwrap();
        assert!(!holes.is_empty());
        for (perforated, solid) in layers.iter().zip(solid) {
            assert_eq!(
                perforated
                    .contours
                    .iter()
                    .filter(|c| signed_polygon_area(c) < 0.0)
                    .count(),
                holes.len()
            );
            assert!(perforated.area() < solid.area());
        }
    }

    #[test]
    fn workshop_minimum_area_plate_connects_root_pads() {
        let mut config = SupportConfig::medium().with_workshop_parameters();
        config.workshop.as_mut().unwrap().base_plate_type = WorkshopBasePlateType::MinimumArea;
        let model = Mesh {
            triangles: vec![horizontal_triangle(10.0, true)],
        };
        let columns = [-5.0, 5.0].map(|x| SupportColumn {
            center: Vec3 { x, y: 0.0, z: 0.0 },
            bottom_z: 0.5,
            top_z: 10.0,
        });
        let mut triangles = Vec::new();
        let holes = append_support_platform(
            &mut triangles,
            &model,
            &columns,
            &config,
            [100.0, 100.0, 100.0],
        )
        .unwrap();
        let layer = &super::super::geometry::slice_support_mesh(
            &Mesh { triangles },
            0.25,
            1.0e-6,
            1.0e-6,
            &holes,
        )
        .unwrap()[0];
        assert!(holes.is_empty());
        for x in [-5.0, 0.0, 5.0] {
            assert!(
                layer
                    .contours
                    .iter()
                    .any(|contour| point_in_polygon(Vec2 { x, y: 0.0 }, contour))
            );
        }
        assert!(
            !layer
                .contours
                .iter()
                .any(|contour| point_in_polygon(Vec2 { x: 0.0, y: 8.0 }, contour))
        );
    }

    #[test]
    fn minimum_area_raft_has_a_solid_pad_under_every_base() {
        let config = SupportConfig {
            raft_shape: super::super::SupportRaftShape::Grid,
            platform_thickness_mm: 1.2,
            base_diameter_mm: 3.0,
            maximum_support_spacing_mm: 10.0,
            ..SupportConfig::medium()
        };
        let model = Mesh {
            triangles: vec![horizontal_triangle(10.0, true)],
        };
        let column = SupportColumn {
            center: Vec3 {
                x: 1.234,
                y: 2.345,
                z: 0.0,
            },
            bottom_z: 2.0,
            top_z: 8.0,
        };
        let mut triangles = Vec::new();
        append_support_platform(
            &mut triangles,
            &model,
            &[column],
            &config,
            [100.0, 100.0, 100.0],
        )
        .unwrap();
        let required_radius = config.base_diameter_mm * 0.5 + 0.05;
        assert!(
            triangles
                .iter()
                .flat_map(|triangle| triangle.0)
                .any(|point| {
                    (point.z - config.platform_thickness_mm).abs() < 1.0e-9
                        && ((point.x - column.center.x).hypot(point.y - column.center.y)
                            - required_radius)
                            .abs()
                            < 1.0e-7
                })
        );
    }

    #[test]
    fn convex_raft_hull_contains_remote_support_foot() {
        let config = SupportConfig {
            raft_shape: super::super::SupportRaftShape::ConvexHull,
            platform_outset_mm: 0.0,
            base_diameter_mm: 4.0,
            ..SupportConfig::medium()
        };
        let model = Mesh {
            triangles: vec![horizontal_triangle(10.0, true)],
        };
        let column = SupportColumn {
            center: Vec3 {
                x: 15.0,
                y: 0.0,
                z: 0.0,
            },
            bottom_z: 2.0,
            top_z: 8.0,
        };
        let mut triangles = Vec::new();
        append_support_platform(
            &mut triangles,
            &model,
            &[column],
            &config,
            [100.0, 100.0, 100.0],
        )
        .unwrap();
        let maximum_x = triangles
            .iter()
            .flat_map(|triangle| triangle.0)
            .map(|point| point.x)
            .fold(f64::NEG_INFINITY, f64::max);
        assert!(maximum_x >= column.center.x + config.base_diameter_mm * 0.5 + 0.049);
    }

    #[test]
    fn lifted_model_allows_a_tree_root_below_its_footprint() {
        let config = SupportConfig::medium();
        let model = Mesh {
            triangles: vec![horizontal_triangle(10.0, true)],
        };
        let mut collision = CollisionIndex::new(&model);
        let roots = build_tree_root_pool(&mut collision, &model, &config, [100.0, 100.0, 100.0]);
        // The machine-centred lattice has an even number of cells for this
        // fixture, so its closest roots are at +/-2.4 mm rather than exactly
        // zero. They are still safely inside the model's projected footprint.
        assert!(
            roots
                .iter()
                .any(|root| root.x.abs() < 3.0 && root.y.abs() < 3.0)
        );
    }

    #[test]
    fn reinforcement_connects_nearby_tall_columns() {
        let config = SupportConfig {
            reinforcement_interval_mm: 10.0,
            reinforcement_max_span_mm: 12.0,
            ..SupportConfig::medium()
        };
        let model = Mesh {
            triangles: vec![horizontal_triangle(80.0, true)],
        };
        let columns = [
            SupportColumn {
                center: Vec3 {
                    x: -3.0,
                    y: 0.0,
                    z: 0.0,
                },
                bottom_z: 2.0,
                top_z: 42.0,
            },
            SupportColumn {
                center: Vec3 {
                    x: 3.0,
                    y: 0.0,
                    z: 0.0,
                },
                bottom_z: 2.0,
                top_z: 42.0,
            },
        ];
        let mut triangles = Vec::new();
        append_reinforcements(&mut triangles, &model, &columns, &config);
        assert!(!triangles.is_empty());
        assert!(triangles.iter().any(|triangle| {
            let minimum_x = triangle
                .0
                .iter()
                .map(|point| point.x)
                .fold(f64::INFINITY, f64::min);
            let maximum_x = triangle
                .0
                .iter()
                .map(|point| point.x)
                .fold(f64::NEG_INFINITY, f64::max);
            minimum_x < 0.0 && maximum_x > 0.0
        }));
    }

    #[test]
    fn workshop_reinforces_a_tall_isolated_tree_with_a_tipless_companion() {
        let config = SupportConfig::medium().with_workshop_parameters();
        let model = Mesh {
            triangles: Vec::new(),
        };
        let original = SupportColumn {
            center: Vec3 {
                x: 0.0,
                y: 0.0,
                z: 0.0,
            },
            bottom_z: config.platform_thickness_mm,
            top_z: config.platform_thickness_mm + 30.0,
        };
        let mut columns = vec![original];
        let mut triangles = Vec::new();
        append_single_tree_reinforcements(
            &mut triangles,
            &model,
            &mut columns,
            &config,
            [100.0, 100.0, 100.0],
        );
        assert_eq!(columns.len(), 2);
        let spacing = config
            .workshop
            .as_ref()
            .unwrap()
            .reinforce_single_support_spacing_mm;
        assert!(
            ((columns[1].center.x - original.center.x)
                .hypot(columns[1].center.y - original.center.y)
                - spacing)
                .abs()
                < 1.0e-9
        );
        assert!(!triangles.is_empty());
    }

    #[test]
    fn reinforcement_partition_has_flat_top_and_bottom() {
        let mut triangles = Vec::new();
        append_horizontal_partition(
            &mut triangles,
            Vec3 {
                x: -4.0,
                y: 2.0,
                z: 5.0,
            },
            Vec3 {
                x: 4.0,
                y: 2.0,
                z: 5.0,
            },
            0.8,
        );
        assert_eq!(triangles.len(), 12);
        let mut heights = triangles
            .iter()
            .flat_map(|triangle| triangle.0.iter().map(|point| point.z))
            .collect::<Vec<_>>();
        heights.sort_by(f64::total_cmp);
        heights.dedup_by(|left, right| (*left - *right).abs() < 1.0e-9);
        assert_eq!(heights.len(), 2);
        assert!((heights[0] - 4.6).abs() < 1.0e-9);
        assert!((heights[1] - 5.4).abs() < 1.0e-9);
    }

    #[test]
    fn diagonal_partition_is_a_closed_square_section_beam() {
        let mut triangles = Vec::new();
        append_diagonal_partition(
            &mut triangles,
            Vec3 {
                x: -4.0,
                y: 0.0,
                z: 3.0,
            },
            Vec3 {
                x: 4.0,
                y: 0.0,
                z: 11.0,
            },
            0.8,
        );
        assert_eq!(triangles.len(), 12);
        let mut heights = triangles
            .iter()
            .flat_map(|triangle| triangle.0.iter().map(|point| point.z))
            .collect::<Vec<_>>();
        heights.sort_by(f64::total_cmp);
        heights.dedup_by(|left, right| (*left - *right).abs() < 1.0e-9);
        assert_eq!(heights.len(), 4);
        assert!(heights[0] < 3.0 && heights[3] > 11.0);
    }

    #[test]
    fn cross_reinforcement_emits_both_diagonals_per_cell() {
        let model = Mesh {
            triangles: vec![horizontal_triangle(80.0, true)],
        };
        let columns = [
            SupportColumn {
                center: Vec3 {
                    x: -3.0,
                    y: 0.0,
                    z: 0.0,
                },
                bottom_z: 2.0,
                top_z: 42.0,
            },
            SupportColumn {
                center: Vec3 {
                    x: 3.0,
                    y: 0.0,
                    z: 0.0,
                },
                bottom_z: 2.0,
                top_z: 42.0,
            },
        ];
        let mut diagonal = Vec::new();
        append_reinforcements(
            &mut diagonal,
            &model,
            &columns,
            &SupportConfig {
                reinforcement_pattern: ReinforcementPattern::Diagonal,
                reinforcement_interval_mm: 10.0,
                reinforcement_max_span_mm: 12.0,
                workshop: None,
                ..SupportConfig::medium()
            },
        );
        let mut cross = Vec::new();
        append_reinforcements(
            &mut cross,
            &model,
            &columns,
            &SupportConfig {
                reinforcement_pattern: ReinforcementPattern::Cross,
                reinforcement_interval_mm: 10.0,
                reinforcement_max_span_mm: 12.0,
                workshop: None,
                ..SupportConfig::medium()
            },
        );
        assert!(!diagonal.is_empty());
        assert_eq!(cross.len(), diagonal.len() * 2);
    }

    #[test]
    fn thick_reinforcement_partitions_do_not_overlap_or_leave_common_height() {
        let config = SupportConfig {
            reinforcement_interval_mm: 4.0,
            reinforcement_max_span_mm: 12.0,
            reinforcement_thickness_mm: 12.0,
            workshop: None,
            ..SupportConfig::medium()
        };
        let model = Mesh {
            triangles: vec![horizontal_triangle(80.0, true)],
        };
        let columns = [
            SupportColumn {
                center: Vec3 {
                    x: -3.0,
                    y: 0.0,
                    z: 0.0,
                },
                bottom_z: 2.0,
                top_z: 42.0,
            },
            SupportColumn {
                center: Vec3 {
                    x: 3.0,
                    y: 0.0,
                    z: 0.0,
                },
                bottom_z: 2.0,
                top_z: 42.0,
            },
        ];
        let mut triangles = Vec::new();
        append_reinforcements(&mut triangles, &model, &columns, &config);
        assert_eq!(triangles.len(), 24);
        let ranges = triangles
            .chunks_exact(12)
            .map(|partition| {
                partition.iter().flat_map(|triangle| triangle.0).fold(
                    (f64::INFINITY, f64::NEG_INFINITY),
                    |(minimum, maximum), point| (minimum.min(point.z), maximum.max(point.z)),
                )
            })
            .collect::<Vec<_>>();
        assert!(ranges[0].0 >= 2.0 && ranges[1].1 <= 42.0);
        assert!(ranges[0].1 <= ranges[1].0);
    }

    #[test]
    fn workshop_crossbars_follow_saved_start_rise_and_interval() {
        let config = SupportConfig::heavy().with_workshop_parameters();
        let model = Mesh {
            triangles: vec![horizontal_triangle(80.0, true)],
        };
        let span = 1.096758;
        let columns = [0.0, span].map(|x| SupportColumn {
            center: Vec3 { x, y: 0.0, z: 0.0 },
            bottom_z: 0.8,
            top_z: 12.0,
        });
        let mut triangles = Vec::new();
        append_reinforcements(&mut triangles, &model, &columns, &config);
        let expected = [
            (3.8, 3.8 + span),
            (3.8 + span, 3.8),
            (8.8 + span, 8.8 + 2.0 * span),
            (8.8 + 2.0 * span, 8.8 + span),
        ];
        let sides = section_sides(&config);
        assert_eq!(triangles.len(), expected.len() * 4 * sides);
        for (beam, (start, end)) in triangles.chunks_exact(4 * sides).zip(expected) {
            let start_center = beam[0].0[0];
            let end_center = beam[3 * sides].0[0];
            assert!((start_center.z - start).abs() < 1.0e-6);
            assert!((end_center.z - end).abs() < 1.0e-6);
            for triangle in &beam[..sides] {
                for &point in &triangle.0[1..] {
                    let radius = distance(point, start_center);
                    assert!((radius - config.reinforcement_thickness_mm * 0.5).abs() < 1.0e-6);
                }
            }
        }
    }

    #[test]
    fn branch_supports_share_a_trunk_and_create_inclined_arms() {
        let config = SupportConfig {
            enabled: true,
            shape: SupportShape::Branch,
            ..SupportConfig::medium()
        };
        let supports = [
            SupportAnchor {
                contact: Vec3 {
                    x: -2.0,
                    y: 0.0,
                    z: 15.0,
                },
                surface_normal: downward_normal(),
                base_z: 0.0,
                automatic: true,
                mandatory: false,
                risk: 1.0,
            },
            SupportAnchor {
                contact: Vec3 {
                    x: 2.0,
                    y: 0.0,
                    z: 15.0,
                },
                surface_normal: downward_normal(),
                base_z: 0.0,
                automatic: true,
                mandatory: false,
                risk: 1.0,
            },
        ];
        let model = Mesh {
            triangles: vec![horizontal_triangle(15.0, true)],
        };
        let mut triangles = Vec::new();
        let mut reinforcement_columns = Vec::new();
        let count = append_branch_forest(
            &mut triangles,
            &model,
            &supports,
            &config,
            [100.0, 100.0, 100.0],
            0.05,
            &mut reinforcement_columns,
        );
        assert_eq!(count.0, 2);
        assert!(!triangles.is_empty());
        assert!(triangles.iter().any(|triangle| {
            let [first, second, _] = triangle.0;
            (first.x - second.x).abs() > 1.0e-4 && (first.z - second.z).abs() > 1.0e-4
        }));
    }

    #[test]
    fn low_clearance_contacts_use_roots_beneath_each_seed() {
        let config = SupportConfig {
            enabled: true,
            shape: SupportShape::Branch,
            ..SupportConfig::medium()
        };
        let contact_z = config.platform_thickness_mm
            + config.base_height_mm
            + config.trunk_diameter_mm
            + config.tip_height_mm
            + 0.45;
        let supports = [0.0, 8.0].map(|x| SupportAnchor {
            contact: Vec3 {
                x,
                y: 0.0,
                z: contact_z,
            },
            surface_normal: downward_normal(),
            base_z: config.platform_thickness_mm,
            automatic: true,
            mandatory: false,
            risk: 1.0,
        });
        // Keep the collision fixture well above the artificial low contacts.
        // The test exercises root placement rather than surface detection.
        let model = Mesh {
            triangles: vec![horizontal_triangle(100.0, true)],
        };
        let mut triangles = Vec::new();
        let mut reinforcement_columns = Vec::new();
        let count = append_branch_forest(
            &mut triangles,
            &model,
            &supports,
            &config,
            [100.0, 100.0, 150.0],
            0.05,
            &mut reinforcement_columns,
        );
        assert_eq!(count.0, 2);
        assert_eq!(reinforcement_columns.len(), 2);
    }

    #[test]
    fn graded_branch_segments_never_exceed_the_configured_angle() {
        let config = SupportConfig {
            overhang_angle_deg: 35.0,
            ..SupportConfig::medium()
        };
        let shoulder = Vec3 {
            x: 12.0,
            y: 0.0,
            z: 30.0,
        };
        let path = grade_branch_skeleton(
            vec![
                Vec3 {
                    x: 0.0,
                    y: 0.0,
                    z: 0.0,
                },
                Vec3 {
                    x: 4.0,
                    y: 3.0,
                    z: 0.0,
                },
                Vec3 {
                    x: 8.0,
                    y: 3.0,
                    z: 0.0,
                },
                shoulder,
            ],
            shoulder,
            2.0,
            &config,
            0.05,
        )
        .expect("the available height should allow an angle-limited branch");

        assert!(path_respects_branch_angle(&path, config.branch_angle_deg));
        for segment in path.windows(2) {
            let horizontal = (segment[1].x - segment[0].x).hypot(segment[1].y - segment[0].y);
            let vertical = segment[1].z - segment[0].z;
            let angle = horizontal.atan2(vertical).to_degrees();
            assert!(angle <= config.branch_angle_deg + 1.0e-6);
        }
    }

    #[test]
    fn branch_detour_limit_rejects_a_full_tour_around_the_model() {
        let config = SupportConfig {
            overhang_angle_deg: 60.0,
            branch_max_distance_mm: 2.0,
            ..SupportConfig::medium()
        };
        let shoulder = Vec3 {
            x: 5.0,
            y: 0.0,
            z: 40.0,
        };
        let path = grade_branch_skeleton(
            vec![
                Vec3 {
                    x: 0.0,
                    y: 0.0,
                    z: 0.0,
                },
                Vec3 {
                    x: 0.0,
                    y: 20.0,
                    z: 0.0,
                },
                shoulder,
            ],
            shoulder,
            2.0,
            &config,
            0.05,
        );
        assert!(path.is_none());
    }

    #[test]
    fn support_density_sets_physical_spacing_with_explicit_limits() {
        let sparse = SupportConfig {
            density_per_cm2: 0.0,
            ..SupportConfig::medium()
        };
        assert!((effective_contact_spacing(&sparse) - 3.0).abs() < 1.0e-9);

        let spacing_limited = SupportConfig {
            density_per_cm2: 100.0,
            ..SupportConfig::medium()
        };
        assert!((effective_contact_spacing(&spacing_limited) - 2.0).abs() < 1.0e-9);
    }

    fn sampling_fixture() -> (Mesh, SupportConfig) {
        let mut triangles = Vec::new();
        append_box_solid(
            &mut triangles,
            Vec3 {
                x: -10.0,
                y: -10.0,
                z: 20.0,
            },
            Vec3 {
                x: 10.0,
                y: 10.0,
                z: 22.0,
            },
        );
        (
            Mesh { triangles },
            SupportConfig {
                enabled: true,
                density_per_cm2: 25.0,
                minimum_support_spacing_mm: 0.1,
                maximum_support_spacing_mm: 20.0,
                contact_offset_mm: 0.0,
                adaptive_support_density: false,
                adaptive_support_diameter: false,
                detect_thin_features: false,
                avoid_visible_surfaces: false,
                edge_reinforcement: false,
                ..SupportConfig::medium()
            },
        )
    }

    fn contact_positions(model: &Mesh, config: &SupportConfig) -> Vec<[f64; 3]> {
        auto_contacts(model, config, 0.0)
            .iter()
            .map(|c| c.point.contact_mm)
            .collect()
    }

    #[test]
    fn area_density_and_random_seed_are_real_and_reproducible() {
        let (model, mut config) = sampling_fixture();
        config.workshop = None;
        let uniform = contact_positions(&model, &config);
        assert_eq!(uniform.len(), 100); // 4 cm² * 25 contacts/cm²
        config.density_per_cm2 = 6.25;
        assert_eq!(contact_positions(&model, &config).len(), 25);
        config.density_per_cm2 = 25.0;
        config.distribution = SupportDistribution::Random;
        let random = contact_positions(&model, &config);
        assert_eq!(random.len(), 100);
        assert_ne!(random, uniform);
        assert_eq!(random, contact_positions(&model, &config));
        config.distribution_seed += 1;
        assert_ne!(random, contact_positions(&model, &config));
        config.density_per_cm2 = 0.0;
        assert!(contact_positions(&model, &config).is_empty());
    }

    #[test]
    fn edge_inset_ignores_triangle_seams_and_unrelated_heights() {
        let (model, mut config) = sampling_fixture();
        config.workshop = None;
        config.contact_offset_mm = 2.0;
        let positions = contact_positions(&model, &config);
        assert_eq!(positions.len(), 64);
        assert!(
            positions
                .iter()
                .all(|p| p[0].abs() <= 8.0 && p[1].abs() <= 8.0)
        );
        // Retessellation must not create artificial contact-exclusion seams.
        let mut refined = Vec::new();
        for triangle in &model.triangles {
            let [a, b, c] = triangle.0;
            let m = Vec3 {
                x: (a.x + b.x + c.x) / 3.0,
                y: (a.y + b.y + c.y) / 3.0,
                z: (a.z + b.z + c.z) / 3.0,
            };
            refined.extend([
                Triangle([a, b, m]),
                Triangle([b, c, m]),
                Triangle([c, a, m]),
            ]);
        }
        let refined_positions = contact_positions(&Mesh { triangles: refined }, &config);
        assert_eq!(positions.len(), refined_positions.len());
        for (a, b) in positions
            .iter()
            .flatten()
            .zip(refined_positions.iter().flatten())
        {
            assert!((a - b).abs() < 1e-9);
        }
        let b = ContactBoundary::new(&model, -0.5, 2.0);
        assert!(!b.within(
            Vec3 {
                x: 10.0,
                y: 0.0,
                z: 30.0
            },
            2.0
        ));
    }

    #[test]
    fn straight_structure_never_enters_tree_routing_even_for_legacy_shape() {
        let (_, mut config) = sampling_fixture();
        config.shape = SupportShape::Branch;
        config.support_structure = SupportStructure::Straight;
        assert!(!uses_tree(&config));
        config.support_structure = SupportStructure::Branch;
        assert!(uses_tree(&config));
    }

    #[test]
    fn signed_contact_depth_controls_exact_tip_top_for_all_sections_and_tips() {
        let (_, mut config) = sampling_fixture();
        for shape in [
            SupportShape::Cylinder,
            SupportShape::Tapered,
            SupportShape::Square,
        ] {
            config.shape = shape;
            for tip in [
                SupportTipShape::Cone,
                SupportTipShape::Sphere,
                SupportTipShape::Tapered,
            ] {
                config.tip_shape = tip;
                for depth in [-1.0, 0.0, 1.0] {
                    config.penetration_mm = depth;
                    let mut mesh = Vec::new();
                    append_pillar(
                        &mut mesh,
                        Vec3 {
                            x: 0.0,
                            y: 0.0,
                            z: 20.0,
                        },
                        0.0,
                        &config,
                    );
                    let top = Mesh { triangles: mesh }.bounds().1.z;
                    assert!(
                        (top - (20.0 + depth)).abs() < 1e-6,
                        "{shape:?} {tip:?}: {top}"
                    );
                }
            }
        }
    }

    #[test]
    fn preview_uses_actual_section_geometry_and_identical_reinforcement_pair() {
        let (_, mut config) = sampling_fixture();
        // Exercise the legacy preview controls in isolation; Workshop's
        // independent crs* values are covered by preset/JSON tests.
        config.workshop = None;
        config.reinforcement_enabled = false;
        config.support_structure = SupportStructure::Branch;
        config.shape = SupportShape::Cylinder;
        let round = preview(&config);
        config.shape = SupportShape::Square;
        let square = preview(&config);
        assert!(!round["vertices"].as_array().unwrap().is_empty());
        assert_ne!(round["vertices"], square["vertices"]);
        config.support_structure = SupportStructure::Straight;
        config.base_type = SupportBaseType::IndividualFeet;
        let single = preview(&config);
        config.reinforcement_enabled = true;
        // Suppress braces only, so we can compare the complete copied solids.
        config.minimum_bracing_height_mm = 1000.0;
        config.max_height_mm = 30.0;
        let pair = preview(&config);
        let first = single["vertices"].as_array().unwrap();
        let second = pair["vertices"].as_array().unwrap();
        assert_eq!(second.len(), first.len() * 2);
        assert_eq!(&second[..first.len()], &first[..]);
        let shift = pair["shift"].as_f64().unwrap();
        for (i, (a, b)) in first.iter().zip(&second[first.len()..]).enumerate() {
            assert!(
                (b.as_f64().unwrap() - a.as_f64().unwrap() - if i % 3 == 0 { shift } else { 0.0 })
                    .abs()
                    < 1e-9
            );
        }
    }

    #[test]
    fn every_builtin_preset_preview_reaches_the_fixture_contact_surface() {
        for name in ["light", "medium", "heavy"] {
            let config = SupportConfig::named_preset(name).unwrap();
            let sample = preview(&config);
            let top = sample["vertices"]
                .as_array()
                .unwrap()
                .chunks_exact(3)
                .map(|p| p[2].as_f64().unwrap())
                .fold(f64::NEG_INFINITY, f64::max);
            assert!(
                top >= sample["height"].as_f64().unwrap() + config.penetration_mm - 1e-6,
                "{name}: preview contains no complete support; top={top}"
            );
        }
    }

    #[test]
    fn overhang_threshold_strongly_increases_horizontal_contact_probability() {
        let threshold = -45.0_f64.to_radians().cos();
        assert!(overhang_severity(threshold + 1.0e-4, threshold) == 0.0);
        assert!(overhang_severity(threshold - 1.0e-4, threshold) > 0.0);
        assert_eq!(overhang_severity(threshold, threshold), 0.0);
        assert_eq!(overhang_severity(-1.0, threshold), 1.0);
    }

    #[test]
    fn nearby_contacts_are_filtered_before_solids_are_built() {
        let point = |x| CandidateContact {
            point: SupportPoint {
                contact_mm: [x, 0.0, 10.0],
                base_z_mm: None,
            },
            surface_normal: downward_normal(),
            automatic: true,
            mandatory: false,
            risk: 0.5,
        };
        let filtered = separate_contacts(vec![point(0.0), point(0.1), point(3.0)], 1.0, None);
        assert_eq!(filtered.len(), 2);
    }

    #[test]
    fn automatic_contacts_leave_routing_to_the_tree_builder() {
        let model = Mesh {
            triangles: vec![horizontal_triangle(10.0, true)],
        };
        let contacts = auto_contacts(&model, &SupportConfig::medium(), 0.0);
        assert!(!contacts.is_empty());
        assert!(
            contacts
                .iter()
                .all(|contact| contact.point.base_z_mm.is_none())
        );
    }

    #[test]
    fn automatic_contacts_preserve_separate_overhang_heights() {
        let model = Mesh {
            triangles: vec![
                horizontal_triangle(10.0, true),
                horizontal_triangle(20.0, true),
            ],
        };
        let contacts = auto_contacts(&model, &SupportConfig::medium(), 0.0);
        assert!(
            contacts
                .iter()
                .any(|contact| (contact.point.contact_mm[2] - 10.0).abs() < 1.0e-6)
        );
        assert!(
            contacts
                .iter()
                .any(|contact| (contact.point.contact_mm[2] - 20.0).abs() < 1.0e-6)
        );
    }

    #[test]
    fn blocked_automatic_contacts_route_to_a_root_outside_the_model() {
        let model = Mesh {
            triangles: vec![
                horizontal_triangle(5.0, false),
                horizontal_triangle(15.0, true),
            ],
        };
        let config = SupportConfig {
            enabled: true,
            shape: SupportShape::Branch,
            ..SupportConfig::medium()
        };
        let generated = generate_supports(&model, &config, [100.0, 100.0, 100.0], 0.05)
            .expect("support generation should succeed");
        assert!(generated.count > 0);
        assert!(generated.mesh.triangles.iter().any(|triangle| {
            triangle.0.iter().any(|point| {
                point.z.abs() < 1.0e-8 && (point.x.abs() > 10.0 || point.y.abs() > 10.0)
            })
        }));
    }

    #[test]
    fn pillar_spacing_accounts_for_the_full_base_diameter() {
        let config = SupportConfig::medium();
        let point = |x| CandidateContact {
            point: SupportPoint {
                contact_mm: [x, 0.0, 10.0],
                base_z_mm: None,
            },
            surface_normal: downward_normal(),
            automatic: true,
            mandatory: false,
            risk: 0.5,
        };
        let clearance = (config.tip_diameter_mm * 0.5).max(0.3);
        let filtered = separate_contacts(
            vec![point(0.0), point(4.0), point(5.0)],
            config.base_diameter_mm + clearance,
            None,
        );
        assert_eq!(filtered.len(), 2);
    }

    #[test]
    fn planar_router_walks_around_an_occupied_wall() {
        let lower_left = Vec3 {
            x: 0.0,
            y: -3.0,
            z: 0.0,
        };
        let lower_right = Vec3 {
            x: 0.0,
            y: 3.0,
            z: 0.0,
        };
        let upper_left = Vec3 {
            x: 0.0,
            y: -3.0,
            z: 10.0,
        };
        let upper_right = Vec3 {
            x: 0.0,
            y: 3.0,
            z: 10.0,
        };
        let wall = Mesh {
            triangles: vec![
                Triangle([lower_left, lower_right, upper_right]),
                Triangle([lower_left, upper_right, upper_left]),
            ],
        };
        let grid = RoutingGrid::new(&wall, [20.0, 20.0, 20.0], 0.5, 4.0);
        let path = grid
            .planar_path(
                Vec3 {
                    x: -5.0,
                    y: 0.0,
                    z: 5.0,
                },
                Vec3 {
                    x: 5.0,
                    y: 0.0,
                    z: 5.0,
                },
                1_000,
            )
            .expect("a route should exist around the finite wall");
        assert!(path.iter().any(|point| point.y.abs() > 3.0));
    }

    #[test]
    fn branch_nodes_do_not_coincide_with_layer_sections() {
        let shifted = avoid_layer_section_plane(35.075, 40.0, 0.05);
        assert!((shifted - 35.085).abs() < 1.0e-9);
        assert_eq!(avoid_layer_section_plane(35.07, 40.0, 0.05), 35.07);
    }

    #[test]
    fn capsule_distance_detects_a_triangle_crossing() {
        let triangle = horizontal_triangle(5.0, false);
        assert_eq!(
            segment_triangle_distance_squared(
                Vec3 {
                    x: 0.0,
                    y: 0.0,
                    z: 0.0,
                },
                Vec3 {
                    x: 0.0,
                    y: 0.0,
                    z: 10.0,
                },
                triangle,
            ),
            0.0
        );
    }

    #[test]
    fn mandatory_layer_island_survives_zero_additional_density() {
        let model = Mesh {
            triangles: vec![horizontal_triangle(10.0, true)],
        };
        let contour = vec![
            Vec2 { x: -1.0, y: -1.0 },
            Vec2 { x: 1.0, y: -1.0 },
            Vec2 { x: 1.0, y: 1.0 },
            Vec2 { x: -1.0, y: 1.0 },
        ];
        let layer = LayerSlice {
            index: 199,
            z: 10.0,
            contours: vec![contour],
            segments: Vec::new(),
            signed_twice_area: 8.0,
            bounds: [-1.0, -1.0, 1.0, 1.0],
        };
        let config = SupportConfig {
            support_density_percent: 0.0,
            auto_island_detection: true,
            ..SupportConfig::default()
        };
        let analysis = analyze_layers(&model, &[layer], &config, 0.05);
        assert_eq!(analysis.contacts.len(), 1);
        assert!(analysis.contacts[0].mandatory);
    }

    #[test]
    fn workshop_layer_island_requires_a_real_downward_face() {
        let layer = super::super::geometry::layer_from_contours(
            199,
            10.0,
            vec![vec![
                Vec2 { x: -1.0, y: -1.0 },
                Vec2 { x: 1.0, y: -1.0 },
                Vec2 { x: 1.0, y: 1.0 },
                Vec2 { x: -1.0, y: 1.0 },
            ]],
        );
        let config = SupportConfig::heavy().with_workshop_parameters();
        assert!(config.auto_island_detection);
        let model = Mesh {
            triangles: vec![horizontal_triangle(10.0, false)],
        };
        let analysis = analyze_layers(&model, std::slice::from_ref(&layer), &config, 0.05);
        assert!(analysis.contacts.is_empty());
        assert_eq!(analysis.unresolved_islands, 1);
        let model = Mesh {
            triangles: vec![horizontal_triangle(10.0, true)],
        };
        let analysis = analyze_layers(&model, &[layer], &config, 0.05);
        assert!(analysis.contacts.iter().any(|contact| contact.mandatory));
        assert_eq!(analysis.unresolved_islands, 0);
    }

    #[test]
    fn cylinder_and_square_supports_emit_configured_base_tiers() {
        for shape in [
            SupportShape::Cylinder,
            SupportShape::Square,
            SupportShape::Tapered,
        ] {
            let config = SupportConfig {
                shape,
                support_structure: SupportStructure::Straight,
                base_type: SupportBaseType::IndividualFeet,
                base_diameter_mm: 6.0,
                base_height_mm: 1.2,
                ..SupportConfig::medium()
            };
            let mut triangles = Vec::new();
            append_pillar(
                &mut triangles,
                Vec3 {
                    x: 0.0,
                    y: 0.0,
                    z: 10.0,
                },
                0.0,
                &config,
            );
            let base_radius = triangles
                .iter()
                .flat_map(|triangle| triangle.0)
                .filter(|point| point.z.abs() < 1.0e-8)
                .map(|point| point.x.hypot(point.y))
                .fold(0.0, f64::max);
            assert!((base_radius - 3.0).abs() < 1.0e-6, "shape {shape:?}");
            assert!(
                triangles
                    .iter()
                    .flat_map(|triangle| triangle.0)
                    .any(|point| {
                        (point.z - config.base_height_mm).abs() < 1.0e-8
                            && (point.x.hypot(point.y) - 3.0).abs() < 1.0e-6
                    })
            );
        }
    }

    #[test]
    fn fractal_tree_adds_shared_nodes_and_limits_segment_length() {
        let model = Mesh {
            triangles: Vec::new(),
        };
        let mut collision = CollisionIndex::new(&model);
        let config = SupportConfig {
            branch_max_children: 2,
            branch_angle_deg: 55.0,
            maximum_branch_length_mm: 8.0,
            ..SupportConfig::medium()
        };
        let root = Vec3 {
            x: 0.0,
            y: 0.0,
            z: foundation_top(&config),
        };
        let paths = [-6.0, -2.0, 2.0, 6.0]
            .map(|x| vec![root, Vec3 { x, y: 0.0, z: 24.0 }])
            .to_vec();
        let routing = RoutingGrid::new(&model, [100.0, 100.0, 100.0], 0.4, 4.0);
        let fractal = fractalize_paths(
            root,
            &paths,
            &config,
            [100.0, 100.0, 100.0],
            &mut collision,
            &routing,
        )
        .expect("clear contacts should form a two-level tree");
        // A two-level tree is root node -> group node -> shoulder. Long
        // members may add further subdivision points, but short valid trees
        // deliberately keep the minimal three-node hierarchy.
        assert!(fractal.iter().all(|path| path.len() >= 3));
        assert!(
            fractal
                .iter()
                .flat_map(|path| path.windows(2))
                .all(|segment| {
                    distance(segment[0], segment[1]) <= config.maximum_branch_length_mm + 1.0e-6
                })
        );
        let shared_nodes = fractal
            .iter()
            .map(|path| point_key_for_test(path[1]))
            .collect::<HashSet<_>>();
        assert!(shared_nodes.len() <= config.branch_max_children as usize);
    }

    fn point_key_for_test(point: Vec3) -> [i64; 3] {
        [
            (point.x * 1_000.0).round() as i64,
            (point.y * 1_000.0).round() as i64,
            (point.z * 1_000.0).round() as i64,
        ]
    }
}
