mod projection;
mod sampling;

use std::{
    cmp::Reverse,
    collections::{BTreeMap, BinaryHeap, HashMap, HashSet},
};

use crate::{Error, Result};

use super::{
    ReinforcementPattern, SupportBaseType, SupportConfig, SupportDistribution, SupportPoint,
    SupportShape, SupportStructure, SupportTipShape, WorkshopBasePlateType, WorkshopSupportConfig,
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

const SUPPORT_JOIN_OVERLAP_MM: f64 = 0.02;
const WORKSHOP_SMALL_PILLAR_OVERLAP_MM: f64 = 0.01;

fn raft_foot_bottom(z: f64, config: &SupportConfig) -> f64 {
    let top = foundation_top(config);
    if config.base_type == SupportBaseType::Raft && (z - top).abs() <= 1.0e-6 {
        // Keep the closed foot cap behind the visible raft surface.
        z - SUPPORT_JOIN_OVERLAP_MM.min(top * 0.25)
    } else {
        z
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
        fixed_base_z: false,
        manual_root: None,
        manual_joint: None,
        adjusted_shoulder: None,
        ground_tip_clear: true,
        automatic: true,
        kind: ContactKind::Regular,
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
        workshop.min_spacing_from_model_mm,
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
            fixed_base_z: false,
            manual_root: None,
            manual_joint: None,
            adjusted_shoulder: None,
            ground_tip_clear: true,
            automatic: true,
            kind: ContactKind::Regular,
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
            &mut Vec::new(),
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
    pub automatic_points: Vec<SupportPoint>,
    /// Number of trailing triangles belonging to the Workshop base plate.
    pub base_triangle_count: usize,
    pub raft_holes: Vec<RaftHole>,
    pub(super) raft_plan: Option<RaftPlan>,
    pub count: usize,
    pub warnings: Vec<String>,
}

pub(super) fn render_saved_trees(
    model: &Mesh,
    group: &super::workshop::TreeGroup,
    settings: &SupportConfig,
    build_volume_mm: [f64; 3],
    point: impl Fn([f64; 3]) -> Vec3,
    contacts: Vec<SupportPoint>,
) -> Result<GeneratedSupports> {
    let config = settings.with_workshop_parameters();
    let workshop = config.workshop.as_ref().expect("saved trees have a Workshop profile");
    let sides = section_sides(&config);
    let mut output = Vec::new();
    let mut columns = Vec::new();
    for (_, tree) in group.tree_map.iter().filter(|(_, tree)| tree.is_valid) {
        super::live::check_cancelled()?;
        let nodes: HashMap<_, _> = tree.node_map.iter().map(|(id, node)| (*id, node)).collect();
        let scale = tree.extra.get("wholeScale").and_then(|v| v.as_f64()).unwrap_or(1.0).clamp(0.05, 5.0);
        let child_type = tree.extra.get("treeChildAttr").and_then(|v| v.as_i64());
        let small = tree.extra.get("isSmallPillar").and_then(|v| v.as_bool()).unwrap_or(false)
            || (child_type == Some(4) && tree.extra.get("treeAttribute").and_then(|v| v.as_i64()) == Some(1));
        let model_root = !tree.is_ground_tree;
        let reduction = tree
            .extra
            .get("retrogradeScale")
            .and_then(|value| value.as_f64())
            .unwrap_or(if model_root {
                workshop.auto_reduction_scale
            } else {
                1.0
            })
            .clamp(0.01, 1.0);
        // A reduced border tree uses the raw contact diameter. When merged,
        // its upper contact follows the minimum width of the normal branch.
        let reduced_border = reduction < 1.0 && child_type == Some(3);
        // An adaptive link can also be attached to a ground tree. Its
        // contact must still meet the profile minimum after all reductions.
        let adaptive = tree.extra.get("isAdaptivePara").and_then(|v| v.as_bool()).unwrap_or(false);
        let use_minimum = adaptive || (reduced_border && tree.is_merge_from)
            || (!reduced_border && model_root);
        // smallPillarWidth is the final diameter. wholeScale is already
        // reflected in the archived reduction for these short links.
        let radius = |width| {
            if small { workshop.small_pillar_width_mm * 0.5 } else { width * reduction * scale * 0.5 }
        };
        let trunk_bottom = radius(workshop.trunk_bottom_width_mm);
        let trunk_top = radius(workshop.trunk_top_width_mm);
        let branch_top = radius(workshop.branch_top_width_mm);
        let branch_bottom = radius(workshop.branch_bottom_width_mm);
        let min_z = foundation_top(&config);
        for edge in &tree.connects {
            let (Some(a), Some(b)) = (nodes.get(&edge.parent), nodes.get(&edge.child)) else { continue };
            let (start, end) = (point(a.point), point(b.point));
            match (a.attribute, b.attribute) {
                (5, 4) if tree.is_ground_tree && !tree.is_merge_from => {
                    // 5 -> 4 traverses the entire raft. In a perforation,
                    // the visible root wins over the negative hole winding.
                    if let Some(top) = tree.connects.iter().find(|e| e.parent == edge.child)
                        .and_then(|e| nodes.get(&e.child)).filter(|n| n.attribute == 3)
                    {
                        append_workshop_ground(&mut output, end, point(top.point),
                                               trunk_bottom, trunk_top, workshop, sides);
                    } else {
                        append_workshop_foot(&mut output, end, trunk_bottom, workshop, sides);
                    }
                    columns.push(SupportColumn { center: end, bottom_z: min_z, top_z: end.z });
                }
                (5, 4) if !tree.is_ground_tree && !tree.is_merge_from => {
                    let link = WorkshopBottomLink::new(
                        workshop, start, end, trunk_bottom, scale * reduction, small, use_minimum,
                    );
                    link.append(&mut output, sides);
                    if tree.connects.iter().any(|e| e.parent == edge.child && nodes.contains_key(&e.child)) {
                        append_workshop_joint(&mut output, end, trunk_bottom);
                    }
                }
                (4, 3) if tree.is_ground_tree && tree.connects.iter().any(|e|
                    e.child == edge.parent && nodes.get(&e.parent).is_some_and(|n| n.attribute == 5)
                ) => {} // already lofted together with the foot
                (4, 3) if !tree.is_merge_from => {
                    let start = if tree.is_ground_tree {
                        Vec3 { z: start.z.max(0.0), ..start }
                    } else { start };
                    append_workshop_strut(&mut output, start, end, trunk_bottom, trunk_top, sides);
                }
                (5, 4) | (4, 3) => {}
                (_, 0) => {
                    let depth = tree.extra.get("upEmbedDistanceInPart")
                        .and_then(|v| v.as_f64()).unwrap_or(config.penetration_mm).clamp(-1.0, 1.0);
                    let up_link_scale = tree.extra.get("upLinkScale").and_then(|v| v.as_f64())
                        .unwrap_or(1.0).clamp(0.05, 5.0);
                    let tip_scale = scale * reduction * up_link_scale;
                    let mut tip = WorkshopTip::new(workshop, branch_top, tip_scale, use_minimum, small);
                    if reduced_border && !small {
                        tip.embedded = if tree.is_merge_from {
                            workshop.top_width_mm * tip_scale * 0.5
                        } else {
                            tip.surface * 0.3
                        };
                    }
                    if tree.connects.iter().any(|e| e.child == edge.parent && nodes.contains_key(&e.parent)) {
                        let radius = if a.attribute == 3 && !tree.is_merge_from {
                            trunk_top.max(branch_top)
                        } else {
                            branch_top
                        };
                        append_workshop_joint(&mut output, start, radius);
                    }
                    tip.append(&mut output, start, end, depth, sides);
                }
                _ => {
                    if a.attribute == 3 && !tree.is_merge_from
                        && tree.connects.iter().any(|e| e.child == edge.parent && nodes.contains_key(&e.parent))
                    {
                        append_workshop_joint(&mut output, start, branch_bottom.max(trunk_top));
                    }
                    append_workshop_strut(&mut output, start, end, branch_bottom, branch_top, sides);
                }
            }
        }
    }
    let radius = workshop.cross_width_mm * 0.5;
    for (_, brace) in &group.cross_bar_map {
        append_workshop_strut(&mut output, point(brace.start_point), point(brace.end_point), radius, radius, sides);
    }
    output.retain(|triangle| triangle_area(*triangle) > 1.0e-12);
    let mut samples = Vec::new();
    if workshop.base_plate_type == WorkshopBasePlateType::ProjectArea
        && let Some(points) = group.project_points.as_array()
    {
        samples = points.iter().filter_map(|v| {
            let p = point([v.get(0)?.as_f64()?, v.get(1)?.as_f64()?, 0.0]);
            (p.x.is_finite() && p.y.is_finite()).then_some(Vec2 { x: p.x, y: p.y })
        }).collect();
    }
    // A saved part can be tilted after generating the raft. Close all
    // openings before applying that placement, including the inner walls.
    let first_base = output.len();
    let (holes, _) = finish_platform(
        &mut output, model, &columns, &config, build_volume_mm, &samples,
    )?;
    for hole in holes { hole.append_walls(&mut output); }
    let base_triangle_count = output.len() - first_base;
    Ok(GeneratedSupports {
        mesh: Mesh { triangles: output },
        count: contacts.len(),
        automatic_points: contacts,
        base_triangle_count,
        raft_holes: Vec::new(),
        raft_plan: None,
        warnings: Vec::new(),
    })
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

// TreeSupportLib 4.2.1 copies the sampling attribute into the tree before
// filtering short supports. Keep it independent of priority and risk.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum ContactKind {
    Regular,
    GroundOnly,
    NarrowBorder, // lip too thin for the full border offset
    Bridge,       // supplementary sample, only usable across a gap
    LowestFace,   // supportTip.attr 2
    LowestLine,   // supportTip.attr 3
    LowestVertex, // supportTip.attr 5
}

impl ContactKind {
    fn is_lowest(self) -> bool {
        matches!(self, Self::LowestFace | Self::LowestLine | Self::LowestVertex)
    }

    // TreeSupportLib 4.2.1 worker 0x85240 retries attributes 2, 3 and 5.
    // 0xb02d0, 0xb41c0 and 0xae070 use 0.1 mm instead of noSupportOffset
    // on that pass. The profile and support-to-support clearances stay intact.
    fn routing_clearances(self, configured: f64) -> impl Iterator<Item = f64> {
        std::iter::once(configured).chain((self.is_lowest() && configured > 0.1).then_some(0.1))
    }

    // FUN_1800939f0, model-root path. The ordinary route has treeChildAttr 2.
    // Measure between both actual attachment points after projecting the base.
    fn filter_model_link(self, w: &WorkshopSupportConfig, base: Vec3, contact: Vec3) -> bool {
        w.remove_short_supports
            && !self.is_lowest()
            && contact.z - base.z < w.short_support_length_mm
            && distance(base, contact) < w.short_support_length_mm
    }
}

#[derive(Debug, Clone, Copy)]
struct SupportAnchor {
    contact: Vec3,
    surface_normal: Vec3,
    adjusted_shoulder: Option<Vec3>,
    ground_tip_clear: bool,
    base_z: f64,
    fixed_base_z: bool,
    manual_root: Option<Vec3>,
    manual_joint: Option<Vec3>,
    automatic: bool,
    kind: ContactKind,
    mandatory: bool,
    risk: f64,
}

impl SupportAnchor {
    fn shoulder(self, config: &SupportConfig) -> Vec3 {
        self.adjusted_shoulder.unwrap_or_else(|| {
            contact_shoulder(self.contact, self.surface_normal, config)
        })
    }
}

fn automatic_contact(anchor: &SupportAnchor) -> SupportPoint {
    let Vec3 { x, y, z } = anchor.contact;
    let normal = anchor.surface_normal;
    SupportPoint {
        contact_mm: [x, y, z],
        base_z_mm: None,
        surface_normal: Some([normal.x, normal.y, normal.z]),
        profile: None,
    }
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
    kind: ContactKind,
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
    pub(super) cavity_start: Option<usize>,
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
    automatic_points: Vec<SupportPoint>,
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
    pub(super) fn for_geometry(cavity_start: Option<usize>) -> Self {
        Self { cavity_start, ..Default::default() }
    }

    pub fn bytes(&self) -> usize {
        self.index.as_ref().map_or(0, |index| index.bytes())
            + self.core.as_ref().map_or(0, |(_, c)| {
                c.triangles.capacity() * size_of::<Triangle>()
                    + c.columns.capacity() * size_of::<SupportColumn>()
                    + c.automatic_points.capacity() * size_of::<SupportPoint>()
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
        let key = serde_json::json!([legacy, lowest, config.automatic_points.is_none()]);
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
            config.workshop.as_ref().map(|w| (
                w.border_anchor_distance_mm,
                (
                    uses_tree(config), config.detect_unsupported_bridges, w.only_ground_supports,
                    w.self_support_offset_mm, w.top_tip_type, w.top_length_mm, w.bottom_length_mm,
                    w.bottom_max_angle_to_vertical_deg, w.trunk_bottom_width_mm, w.min_spacing_from_model_mm,
                ),
                w.lowest_anchor_distance_mm,
                w.reinforce_lowest_points,
                w.min_support_line_length_mm,
                w.anchor_distance_mm,
                w.reinforce_lowest_lines,
                w.reinforce_radius_mm,
            )),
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

    fn tapered_shaft_clear(&self, start: Vec3, end: Vec3, radii: [f64; 2], flat: bool) -> bool {
        let [lower, upper] = radii;
        if lower == upper {
            return if flat { self.flat_ended_shaft_clear(start, end, lower) }
                   else { self.capsule_clear(start, end, lower) };
        }
        let axis = end - start;
        let extent = dot(axis, axis);
        let shaft = SupportSpan::tapered(start, end, lower, upper);
        !self.tree.any_hit(start, end, lower.max(upper), |triangle| {
            if flat {
                let projection = triangle.0.map(|point| dot(point - start, axis));
                if projection.iter().all(|&v| v < 0.0) || projection.iter().all(|&v| v > extent) {
                    return false;
                }
            }
            // Where the closest point lies inside the face, distance to
            // the plane minus the radius is piecewise linear along the axis.
            // Its minimum is at an end, a plane crossing or a triangle edge.
            let [a, b, c] = triangle.0;
            segment_intersects_triangle(start, end, triangle)
                || point_triangle_distance_squared(start, triangle) < (lower - 1.0e-7).powi(2)
                || point_triangle_distance_squared(end, triangle) < (upper - 1.0e-7).powi(2)
                || [(a, b), (b, c), (c, a)].into_iter().any(|(a, b)|
                    shaft.intersects(SupportSpan::new(a, b, 0.0), -1.0e-7))
        })
    }

    fn flat_ended_shaft_clear(&self, start: Vec3, end: Vec3, radius: f64) -> bool {
        let axis = end - start;
        let extent = dot(axis, axis);
        let radius_sq = (radius - 1.0e-7).max(0.0).powi(2);
        !self.tree.any_hit(start, end, radius, |triangle| {
            let projection = triangle.0.map(|point| dot(point - start, axis));
            projection.iter().any(|&value| value >= 0.0)
                && projection.iter().any(|&value| value <= extent)
                && segment_triangle_distance_squared(start, end, triangle) < radius_sq
        })
    }

    fn model_link_clear(
        &self,
        shoulder: Vec3,
        contact: Vec3,
        normal: Vec3,
        [shaft_radius, contact_radius]: [f64; 2],
    ) -> bool {
        let facing = dot(shoulder - contact, normal);
        if facing <= 1.0e-7 {
            return false;
        }
        let axis = contact - shoulder;
        let length = axis.length_squared().sqrt();
        if length <= 1.0e-5 {
            return false;
        }
        if self.contact_link_clear(shoulder, contact, normal, [shaft_radius, contact_radius]) {
            return true;
        }
        let edge_tolerance = 1.0e-5 / length;
        if self.tree.any_hit(shoulder, contact, 0.0, |triangle| {
            triangle_intersection_fraction(shoulder, contact, triangle)
                .is_some_and(|fraction| fraction < 1.0 - edge_tolerance)
        }) {
            return false;
        }
        // Test the finite link. A capsule's two rounded ends would protrude
        // into the model on both sides of a shallow gap.
        let sin_angle = (1.0 - (facing / length).powi(2)).max(0.0).sqrt();
        let tan_angle = sin_angle * length / facing;
        let contact_zone = contact_radius * tan_angle;
        let step = ((length - contact_zone - 1.0e-5) / length).clamp(0.0, 1.0) * 0.25;
        if step <= 0.0 {
            return false;
        }
        (0..4).all(|part| {
            let a = part as f64 * step;
            let b = (part + 1) as f64 * step;
            let radius = shaft_radius + (contact_radius - shaft_radius)
                * if shaft_radius > contact_radius { a } else { b };
            self.flat_ended_shaft_clear(
                add_scaled(shoulder, axis, a), add_scaled(shoulder, axis, b), radius,
            )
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
        let spans: [_; 4] = std::array::from_fn(|part| {
            let a = exposed * part as f64 / parts as f64;
            let b = exposed * (part + 1) as f64 / parts as f64;
            let radius = shoulder_radius
                + (contact_radius - shoulder_radius)
                    * if shoulder_radius > contact_radius { a } else { b };
            (add_scaled(shoulder, axis, a), add_scaled(shoulder, axis, b), radius * radius)
        });
        let endpoint_tolerance = 1.0e-5 / length;
        !self.tree.any_hit(shoulder, contact, radius, |triangle| {
            let early_hit = triangle_intersection_fraction(shoulder, contact, triangle)
                .is_some_and(|fraction| fraction < 1.0 - endpoint_tolerance);
            early_hit
                || spans[..parts].iter().any(|&(a, b, radius_squared)| {
                    segment_triangle_distance_squared(a, b, triangle) < radius_squared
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

#[cfg(test)]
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
    if !config.wants_supports() {
        return Ok(GeneratedSupports {
            mesh: Mesh { triangles: vec![] },
            automatic_points: Vec::new(),
            base_triangle_count: 0,
            raft_holes: Vec::new(),
            raft_plan: None,
            count: 0,
            warnings: vec![],
        });
    }
    let effective_config = config.with_workshop_parameters();
    let config = &effective_config;
    let mut index = cache.index.take();
    let result = super::spatial::with_cached_index(model, &mut index, || {
        if config.manual_points.iter().all(|point| point.profile.is_none()) {
            return generate_supports_cached_inner(
                model, config, build_volume_mm, layer_height_mm, layers, cache, false,
            );
        }

        // Contacts with the same profile can share branches, braces and a
        // base. Different profiles route separately so a local parameter
        // change cannot overwrite another contact's settings.
        let profile_key = |config: &SupportConfig| {
            let mut value = serde_json::to_value(config).expect("serializable support profile");
            let fields = value.as_object_mut().unwrap();
            for name in ["enabled", "auto_generate", "manual_points", "automatic_points"] {
                fields.remove(name);
            }
            value
        };
        let mut inherited = config.clone();
        inherited.manual_points.clear();
        let inherited_key = profile_key(&inherited);
        let mut groups: Vec<(serde_json::Value, SupportConfig)> = Vec::new();
        for point in &config.manual_points {
            super::live::check_cancelled()?;
            let mut contact = point.clone();
            let Some(profile) = contact.profile.take() else {
                inherited.manual_points.push(contact);
                continue;
            };
            let mut profile = profile.with_workshop_parameters();
            profile.manual_points.clear();
            profile.automatic_points = None;
            let key = profile_key(&profile);
            if key == inherited_key {
                inherited.manual_points.push(contact);
                continue;
            }
            if let Some((_, group)) = groups.iter_mut().find(|(existing, _)| *existing == key) {
                group.manual_points.push(contact);
            } else {
                profile.enabled = true;
                profile.auto_generate = false;
                profile.manual_points.push(contact);
                groups.push((key, profile));
            }
        }

        let mut result = if inherited.wants_supports() {
            generate_supports_cached_inner(
                model, &inherited, build_volume_mm, layer_height_mm, layers, cache, false,
            )?
        } else {
            GeneratedSupports {
                mesh: Mesh { triangles: Vec::new() },
                automatic_points: Vec::new(),
                base_triangle_count: 0,
                raft_holes: Vec::new(),
                raft_plan: None,
                count: 0,
                warnings: Vec::new(),
            }
        };
        for (_, group) in groups {
            let mut generated = generate_supports_cached_inner(
                model, &group, build_volume_mm, layer_height_mm, layers, cache, true,
            )?;
            // Separate manual profiles can own distinct bases.
            result.raft_plan = None;
            // Keep signed projection meshes at the end for section_part.
            let split = result.mesh.triangles.len() - result.base_triangle_count;
            let mut bases = result.mesh.triangles.split_off(split);
            result.mesh.triangles.append(&mut generated.mesh.triangles);
            result.mesh.triangles.append(&mut bases);
            result.base_triangle_count += generated.base_triangle_count;
            result.raft_holes.append(&mut generated.raft_holes);
            result.count += generated.count;
            for warning in generated.warnings {
                if !result.warnings.contains(&warning) {
                    result.warnings.push(warning);
                }
            }
        }
        Ok(result)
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
    manual_profile: bool,
) -> Result<GeneratedSupports> {
    super::live::check_cancelled()?;
    if !config.enabled {
        return Ok(GeneratedSupports {
            mesh: Mesh {
                triangles: Vec::new(),
            },
            base_triangle_count: 0,
            automatic_points: Vec::new(),
            raft_holes: Vec::new(),
            raft_plan: None,
            count: 0,
            warnings: Vec::new(),
        });
    }

    let mut timings = super::timing::Timings::new("supports");
    let mut core_key = serde_json::to_value(config).expect("support config");
    core_key["manual_profile"] = serde_json::Value::Bool(manual_profile);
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
            kind: ContactKind::Regular,
            mandatory: true,
            risk: 1.0,
        })
        .collect::<Vec<_>>();
    if config.auto_generate && !manual_profile {
        if let Some(points) = &config.automatic_points {
            contacts.extend(points.iter().cloned().map(|point| CandidateContact {
                surface_normal: point.surface_normal.map(|[x, y, z]| Vec3 { x, y, z })
                    .unwrap_or_else(downward_normal),
                point,
                automatic: true,
                kind: ContactKind::Regular,
                mandatory: true,
                risk: 1.0,
            }));
        } else {
            let samples = cache.samples(model, config, analysis.load_factor)?;
            if let Some(w) = &config.workshop {
                sampling::align_island_minima(
                    &mut analysis.contacts,
                    &samples,
                    w.lowest_point_search_horizontal_error_mm,
                    layer_height_mm,
                );
            }
            contacts.append(&mut analysis.contacts);
            contacts.extend(samples);
            // sptInsideHollowed controls generated cavity contacts. An
            // exposed shelf on the exterior may still carry a lower link.
            // Keep the entire mesh in the collision index for both cases.
            if let Some(first) = cache.cavity_start
                && config.workshop.as_ref().is_some_and(|w| !w.support_inside_hollowed)
            {
                let tree = super::spatial::TriangleIndex::new(model);
                contacts.retain(|candidate| {
                    let [x, y, z] = candidate.point.contact_mm;
                    !candidate.automatic || tree.nearest_triangle(Vec3 { x, y, z }, f64::INFINITY)
                        .1.is_none_or(|face| face < first)
                });
            }
        }
    }
    let sampled_contact_count = contacts.len();
    timings.lap("sample contacts");
    contacts.sort_by(|left, right| {
        right
            .mandatory
            .cmp(&left.mandatory)
            .then_with(|| (left.kind == ContactKind::Bridge).cmp(&(right.kind == ContactKind::Bridge)))
            .then_with(|| right.risk.total_cmp(&left.risk))
            .then_with(|| left.point.contact_mm[2].total_cmp(&right.point.contact_mm[2]))
            .then_with(|| left.point.contact_mm[0].total_cmp(&right.point.contact_mm[0]))
            .then_with(|| left.point.contact_mm[1].total_cmp(&right.point.contact_mm[1]))
    });
    let support_clearance = (config.tip_diameter_mm * 0.5).max(config.collision_clearance_mm);
    let contact_spacing = effective_contact_spacing(config);
    let tree = uses_tree(config);
    let (minimum_distance, separation) = if let Some(workshop) = config.workshop.as_ref() {
        // Contacts on different levels of a hollow part can share the same XY.
        // Apply the 0x1325f0 inter-sample tolerance so a row of contacts
        // projected onto a curved lip survives a small chord shortening.
        ((sampling::PITCH_TOLERANCE * config.minimum_support_spacing_mm.min(workshop.anchor_distance_mm))
             .max(config.tip_diameter_mm * 1.5), ContactSeparation::Spatial)
    } else if tree {
        (config.minimum_support_spacing_mm.max(config.tip_diameter_mm * 1.5),
         ContactSeparation::Cylinder((config.tip_height_mm * 1.5).max(config.trunk_diameter_mm).max(1.0)))
    } else {
        (contact_spacing.max(config.base_diameter_mm + support_clearance), ContactSeparation::Planar)
    };
    // Keep alternative projections until we know which ones actually land.
    // Enforce the preset spacing on completed bridges in append_branch_forest.
    let bridges = contacts.split_off(contacts.partition_point(|c| c.kind != ContactKind::Bridge));
    contacts = separate_contacts(contacts, minimum_distance, separation);
    contacts.extend(separate_contacts(
        bridges, sampling::PITCH_TOLERANCE * sampling::MERGE_RADIUS_MM, ContactSeparation::Spatial,
    ));
    let mandatory_contact_count = contacts.iter().filter(|contact| contact.mandatory).count()
        + if config.auto_generate && !manual_profile && config.automatic_points.is_none() {
            analysis.unresolved_islands
        } else { 0 };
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
            point.surface_normal.and_then(|[x, y, z]| {
                let length = x.hypot(y).hypot(z);
                (length.is_finite() && length > 1.0e-8)
                    .then(|| Vec3 { x: x / length, y: y / length, z: z / length })
            }).or_else(|| surface_index
                .as_ref()
                .and_then(|index| {
                    nearest_surface_normal(
                        &index.tree,
                        contact,
                        (config.tip_diameter_mm * 0.5)
                            .max(config.collision_clearance_mm)
                            .max(0.05),
                    )
                }))
                .unwrap_or(support.surface_normal)
        };
        // A branch contact is routed against the spatial collision index later;
        // scanning every triangle here as well made dense meshes quadratic.
        let nominal_shoulder = contact_shoulder(contact, surface_normal, config);
        let mut shoulder = if support.kind == ContactKind::LowestLine
            && config.workshop.as_ref().is_some_and(|w| w.top_tip_type == 1)
        {
            add_scaled(contact, surface_normal, effective_tip_length(config))
        } else {
            nominal_shoulder
        };
        let mut adjusted_shoulder = (shoulder != nominal_shoulder).then_some(shoulder);
        let mut ground_tip_clear = true;
        // A short internal support has two finite links. Looking only below
        // the nominal shoulder would miss the floor when that shoulder is
        // already inside it. The model router checks both links below.
        let model_base = if !support.automatic && tree && config.workshop.is_some() {
            point.base_z_mm.or_else(|| {
                let index = surface_index.as_ref()?;
                workshop_model_root_surface(index, shoulder, minimum_z.max(platform_top), contact.z)
                    .map(|(floor, _)| floor.z)
            }).filter(|&z| z > platform_top + 1.0e-6)
        } else {
            None
        };
        if !support.automatic && model_base.is_none() && surface_index.as_ref().is_some_and(|index| {
            // Allow a small error at the clicked endpoint, but never send the
            // centre of the exposed tip through a different face on its way there.
            let length = distance(shoulder, contact);
            dot(subtract(shoulder, contact), surface_normal) <= 0.0 ||
                index.tree.any_hit(shoulder, contact, 0.0, |triangle| {
                    triangle_intersection_fraction(shoulder, contact, triangle)
                        .is_some_and(|fraction| (1.0 - fraction) * length > 2.0e-4)
                })
        }) {
            continue;
        }
        if support.automatic && support.kind != ContactKind::Bridge
            && let (Some(workshop), Some(index)) = (&config.workshop, &surface_index)
            && (workshop.only_ground_supports || point.base_z_mm.is_none_or(|z| z <= platform_top))
        {
            if let Some(clear) =
                workshop_clear_shoulder(index, contact, surface_normal, shoulder, config, workshop)
            {
                adjusted_shoulder = (clear != nominal_shoulder).then_some(clear);
                shoulder = clear;
            } else {
                // A model-root support can shorten the standard tip to fit the gap.
                if (workshop.only_ground_supports && support.kind != ContactKind::NarrowBorder)
                    || support.kind == ContactKind::GroundOnly
                {
                    continue;
                }
                ground_tip_clear = false;
            }
        }
        let obstructed = if tree && (support.automatic || config.workshop.is_some()) {
            model_base
        } else {
            surface_index.as_ref().and_then(|index| {
                let axis = if support.automatic { contact } else { shoulder };
                highest_surface_below(&index.tree, minimum_z, axis.x, axis.y, axis.z.min(contact.z))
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
            // A pinned automatic bridge retains its model landing when another
            // contact is edited. Unpinned samples have no requested base.
            point.base_z_mm.filter(|&z| {
                tree && z > platform_top && config.workshop.as_ref().is_some_and(|w| !w.only_ground_supports)
            }).unwrap_or(0.0)
        } else {
            point.base_z_mm.unwrap_or_else(|| obstructed.unwrap_or(0.0))
        };
        let mut base_z = if base_z <= 1.0e-6 {
            platform_top
        } else {
            base_z
        };
        let mut manual_root = None;
        let mut manual_joint = None;
        if !support.automatic && model_base.is_none() && let Some(index) = surface_index.as_ref() {
            let attached = base_z > platform_top + 1.0e-6;
            let base_top = if attached {
                base_z + config.workshop.as_ref().map_or(0.0, |w| w.bottom_length_mm)
            } else {
                base_z + config.base_height_mm
            };
            let radius = config.trunk_diameter_mm * 0.5 + config.collision_clearance_mm;
            if shoulder.z <= base_z || !index.capsule_clear(
                Vec3 { z: base_top.min(shoulder.z), ..shoulder }, shoulder, radius,
            ) {
                if point.base_z_mm.is_some_and(|z| z > platform_top + 1.0e-6) {
                    continue;
                }
                if let Some(joint) = find_manual_shoulder_joint(
                    index, shoulder, surface_normal, config, build_volume_mm, platform_top,
                ) {
                    manual_root = Some(Vec3 { z: platform_top, ..joint });
                    manual_joint = Some(joint);
                } else if let Some(detour) = find_inclined_pillar_root(
                    index, contact, surface_normal, config, build_volume_mm, platform_top,
                ) {
                    manual_root = Some(detour);
                } else {
                    continue;
                }
                base_z = platform_top;
            }
        }
        // Workshop applies filterShort only to model roots. For ground
        // trees the original rejects a vertical drop below 0.05 mm.
        let minimum_height = if config.workshop.is_none() {
            config.min_height_mm
        } else if base_z <= platform_top + 1.0e-6 {
            0.05
        } else {
            0.0
        };
        if base_z < -1.0e-6
            || contact.z - base_z < minimum_height
            || contact.z - base_z > config.max_height_mm
        {
            continue;
        }
        let base_z = base_z.max(0.0);
        if !tree {
            let scaled = support_config_for_risk(config, support.risk, analysis.load_factor);
            if let Some(root) = manual_root {
                append_inclined_pillar(&mut triangles, root, contact, surface_normal, &scaled, manual_joint);
            } else if support.automatic && (root.x - contact.x).hypot(root.y - contact.y) > 1.0e-7 {
                append_inclined_pillar(&mut triangles, root, contact, surface_normal, &scaled, None);
            } else {
                append_pillar_normal(&mut triangles, contact, surface_normal, base_z, &scaled);
            }
            if base_z <= platform_top + 1.0e-6 {
                let bottom_z = base_z + config.base_height_mm;
                reinforcement_columns.push(SupportColumn {
                    center: Vec3 { z: 0.0, ..manual_root.unwrap_or(root) },
                    bottom_z,
                    top_z: manual_joint.map_or_else(|| if manual_root.is_some() {
                        bottom_z
                    } else { shoulder.z.max(bottom_z) }, |joint| joint.z),
                });
            }
        }
        retained.push(SupportAnchor {
            contact,
            surface_normal,
            adjusted_shoulder,
            ground_tip_clear,
            base_z,
            fixed_base_z: point.base_z_mm.is_some() && (!support.automatic || base_z > platform_top),
            manual_root,
            manual_joint,
            automatic: support.automatic,
            kind: support.kind,
            mandatory: support.mandatory,
            risk: support.risk,
        });
    }
    timings.lap("filter contacts");
    let mut automatic_points = Vec::new();
    let (count, mandatory_routed) = if tree {
        let mut routed = append_branch_forest(
            &mut triangles, model, &retained, config, build_volume_mm, layer_height_mm,
            &mut reinforcement_columns, &mut automatic_points,
        );
        // A shelf-to-lip route may block the only path to a first-layer
        // island. Retry only when an optional bridge actually landed and a
        // required contact failed. Keep the plan covering more islands.
        if config.detect_unsupported_bridges && config.automatic_points.is_none()
            && routed.1 < retained.iter().filter(|s| s.mandatory).count()
            && automatic_points.iter().any(|point| point.base_z_mm.is_some())
        {
            super::live::check_cancelled()?;
            let mut fallback = config.clone();
            fallback.detect_unsupported_bridges = false;
            let (mut mesh, mut columns, mut points) = (Vec::new(), Vec::new(), Vec::new());
            let retry = append_branch_forest(
                &mut mesh, model, &retained, &fallback, build_volume_mm, layer_height_mm,
                &mut columns, &mut points,
            );
            if retry.1 > routed.1 {
                (triangles, reinforcement_columns, automatic_points) = (mesh, columns, points);
                routed = retry;
            }
        }
        routed
    } else {
        automatic_points.extend(retained.iter().filter(|anchor| anchor.automatic).map(automatic_contact));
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
        automatic_points,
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
    let mut warnings = core.warnings.clone();
    let count = core.count;
    let mandatory_routed = core.mandatory_routed;
    let mandatory_contact_count = core.mandatory_contact_count;
    if count > 0 {
        let mut braces = Vec::new();
        let connected = if config.reinforcement_enabled {
            append_reinforcements(&mut braces, model, &core.columns, config)
        } else {
            Vec::new()
        };
        append_single_tree_reinforcements(
            &mut triangles,
            model,
            &mut columns,
            &connected,
            config,
            build_volume_mm,
        );
        triangles.extend(braces);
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
    let first = triangles.len();
    let (raft_holes, base_triangle_count) = finish_platform(
        &mut triangles, model, &columns, config, build_volume_mm, &[],
    )?;
    let raft_plan = (first < triangles.len() && !columns.is_empty()
        && config.workshop.as_ref().is_some_and(|w| matches!(w.base_plate_type,
            WorkshopBasePlateType::Rectangle | WorkshopBasePlateType::ConvexHull)))
        .then_some(RaftPlan { first, columns });
    Ok(GeneratedSupports {
        count,
        mesh: Mesh { triangles },
        automatic_points: core.automatic_points.clone(),
        base_triangle_count,
        raft_plan,
        raft_holes,
        warnings,
    })
}

/// Add a grounded reinforcement only when the isolated tree can be braced
/// against it at distinct heights. Plan the connections before reserving
/// space on the raft or emitting the extra trunk.
fn append_single_tree_reinforcements(
    output: &mut Vec<Triangle>,
    model: &Mesh,
    columns: &mut Vec<SupportColumn>,
    connected: &[u8],
    config: &SupportConfig,
    build_volume_mm: [f64; 3],
) {
    let Some(workshop) = config.workshop.as_ref() else {
        return;
    };
    if !workshop.reinforce_single_support || workshop.reinforce_single_support_spacing_mm <= 0.0 {
        return;
    }
    let original_count = columns.len();
    let spacing = workshop.reinforce_single_support_spacing_mm;
    let spacing_squared = spacing * spacing;
    let root_radius = workshop.trunk_bottom_width_mm * 0.5;
    let top_radius = workshop.trunk_top_width_mm * 0.5;
    let trunk_radius = root_radius.max(top_radius);
    let collision_radius = trunk_radius + workshop.min_spacing_from_model_mm;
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
    let bottom = foundation_top(config);
    let brace_radius = workshop.cross_width_mm * 0.5;
    for index in 0..original_count {
        let column = columns[index];
        let height = column.top_z - column.bottom_z;
        if connected.get(index).is_some_and(|&degree| degree > 0)
            || height + 1.0e-9 < workshop.reinforce_single_support_height_mm
            || columns[..original_count].iter().enumerate().any(|(other_index, other)| {
                other_index != index
                    && (other.center.x - column.center.x).powi(2)
                        + (other.center.y - column.center.y).powi(2)
                        <= spacing_squared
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
            if center.x - trunk_radius < -half_x
                || center.x + trunk_radius > half_x
                || center.y - trunk_radius < -half_y
                || center.y + trunk_radius > half_y
                || columns.iter().any(|existing| {
                    (existing.center.x - center.x).hypot(existing.center.y - center.y)
                        < trunk_radius * 2.0
                })
            {
                continue;
            }
            let mut companion = SupportColumn {
                center,
                bottom_z: bottom,
                top_z: column.top_z.min(build_volume_mm[2]),
            };
            let mut braces = Vec::new();
            let mut lowest = [f64::INFINITY; 2];
            let mut highest = [f64::NEG_INFINITY; 2];
            for_each_workshop_brace(&collision, [column, companion], config, |start, end| {
                braces.push((start, end));
                for (i, z) in [start.z, end.z].into_iter().enumerate() {
                    lowest[i] = lowest[i].min(z);
                    highest[i] = highest[i].max(z);
                }
            });
            // A cluster of links only at the top still leaves a long, largely
            // unbraced post. Give both trunks a lower and upper attachment.
            if braces.len() < 2
                || [column.bottom_z, bottom].into_iter().enumerate().any(|(i, base)| {
                    let separation = highest[i] - lowest[i];
                    separation < workshop.cross_width_mm || lowest[i] - base > separation
                })
            {
                continue;
            }
            companion.top_z = highest[1] + brace_radius;
            let foot_z = raft_foot_bottom(bottom, config);
            let start = Vec3 { z: foot_z, ..center };
            let end = Vec3 { z: companion.top_z, ..center };
            if !collision.capsule_clear(start, end, collision_radius) {
                continue;
            }
            let sides = section_sides(config);
            append_tiered_solid(
                output,
                center.x,
                center.y,
                &[
                    (foot_z, root_radius),
                    (highest[1], top_radius),
                    (companion.top_z, top_radius.min(brace_radius)),
                ],
                sides,
                0.0,
            );
            for (start, end) in braces {
                append_workshop_strut(output, start, end, brace_radius, brace_radius, sides);
            }
            columns.push(companion);
            break;
        }
    }
}

#[derive(Clone, Copy)]
enum ContactSeparation {
    Planar,
    Cylinder(f64),
    Spatial,
}

fn separate_contacts(
    contacts: Vec<CandidateContact>,
    minimum_distance: f64,
    separation: ContactSeparation,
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
                        let [ox, oy, oz] = other.point.contact_mm;
                        let xy = (x - ox).powi(2) + (y - oy).powi(2);
                        match separation {
                            ContactSeparation::Planar => xy < minimum_squared,
                            ContactSeparation::Cylinder(height) => xy < minimum_squared && (z - oz).abs() < height,
                            ContactSeparation::Spatial => xy + (z - oz).powi(2) < minimum_squared,
                        }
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
    radii: [f64; 2],
    direct_on_raft: bool,
}

impl SupportSpan {
    const GAP_MM: f64 = 0.08;

    fn new(start: Vec3, end: Vec3, radius: f64) -> Self {
        Self::tapered(start, end, radius, radius)
    }

    fn tapered(start: Vec3, end: Vec3, lower: f64, upper: f64) -> Self {
        Self {
            start,
            end,
            radii: [lower, upper],
            direct_on_raft: false,
        }
    }

    fn on_common_raft(self, direct_on_raft: bool) -> Self {
        Self {
            direct_on_raft,
            ..self
        }
    }

    fn collides(self, other: Self) -> bool {
        if self.direct_on_raft && other.direct_on_raft {
            return false;
        }
        self.intersects(other, Self::GAP_MM)
    }

    // Minimise |p + su + tv|² - (r + sa + tb)² over the unit square.
    // Test the four edges and the interior stationary point. This handles
    // nearly parallel shafts and the endpoint balls of angled connections.
    fn intersects(self, other: Self, gap: f64) -> bool {
        let [r0, r1] = self.radii;
        let [q0, q1] = other.radii;
        let distance =
            segment_segment_distance_squared(self.start, self.end, other.start, other.end);
        if distance >= (r0.max(r1) + q0.max(q1) + gap).powi(2) {
            return false;
        }
        if distance < (r0.min(r1) + q0.min(q1) + gap).powi(2) {
            return true;
        }
        let p = self.start - other.start;
        let u = self.end - self.start;
        let v = other.start - other.end;
        let (r, a, b) = (r0 + q0 + gap, r1 - r0, q1 - q0);
        let uu = dot(u, u) - a * a;
        let vv = dot(v, v) - b * b;
        let uv = dot(u, v) - a * b;
        let pu = dot(p, u) - r * a;
        let pv = dot(p, v) - r * b;
        let at = |s: f64, t: f64| {
            let d = add_scaled(add_scaled(p, u, s), v, t);
            dot(d, d) < (r + s * a + t * b).powi(2)
        };
        for x in [0., 1.] {
            if at(x, 0.)
                || at(x, 1.)
                || (uu > 0. && at((-(pu + x * uv) / uu).clamp(0., 1.), x))
                || (vv > 0. && at(x, (-(pv + x * uv) / vv).clamp(0., 1.)))
            {
                return true;
            }
        }
        let determinant = uu * vv - uv * uv;
        if determinant <= 0.0 {
            return false;
        }
        let s = (pv * uv - pu * vv) / determinant;
        let t = (pu * uv - pv * uu) / determinant;
        (0.0..=1.0).contains(&s) && (0.0..=1.0).contains(&t) && at(s, t)
    }

    fn cells(self, extra: f64) -> impl Iterator<Item = [i64; 3]> {
        const CELL_MM: f64 = 5.0;
        let padding = self.radii[0].max(self.radii[1]) + extra;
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
    let [bottom, upper] = trunk_radii(config);
    [
        SupportSpan::new(root, foot_top, config.base_diameter_mm * 0.5),
        SupportSpan::tapered(foot_top, top, bottom, upper),
    ]
}

fn trunk_radii(config: &SupportConfig) -> [f64; 2] {
    config
        .workshop
        .as_ref()
        .map_or([config.branch_max_trunk_diameter_mm * 0.5; 2], |w| {
            [w.trunk_bottom_width_mm * 0.5, w.trunk_top_width_mm * 0.5]
        })
}

fn tip_span(shoulder: Vec3, anchor: SupportAnchor, config: &SupportConfig) -> SupportSpan {
    if let Some(w) = &config.workshop {
        let tip = WorkshopTip::new(w, w.branch_top_width_mm * 0.5, 1.0, false, false);
        return SupportSpan::tapered(
            shoulder,
            anchor.contact,
            tip.shoulder,
            tip.surface.max(tip.ball),
        );
    }
    SupportSpan::new(shoulder, anchor.contact, config.tip_diameter_mm * 0.5)
}

// Retain the routing allowance around junctions when evaluating collisions.
fn branch_flare_radius(config: &SupportConfig) -> f64 {
    config.trunk_diameter_mm.max(config.branch_diameter_mm) * 0.55
}

fn branch_flare_fraction(start: Vec3, end: Vec3, radius: f64) -> f64 {
    ((radius * 1.8) / distance(start, end)).min(0.65)
}

fn arm_spans(path: &[Vec3], anchor: SupportAnchor, config: &SupportConfig) -> Vec<SupportSpan> {
    let branch = config.workshop.as_ref().map_or_else(
        || config.branch_diameter_mm.min(config.trunk_diameter_mm),
        |w| w.branch_bottom_width_mm.max(w.branch_top_width_mm),
    ) * 0.5;
    let mut spans = Vec::with_capacity(path.len() + 1);
    if let [start, end, ..] = *path {
        let flare = branch_flare_radius(config);
        let flare_end = add_scaled(
            start,
            subtract(end, start),
            branch_flare_fraction(start, end, flare),
        );
        spans.push(SupportSpan::new(start, flare_end, flare.max(branch)));
        // Carry the conservative trunk clearance through the first arm.
        spans.push(SupportSpan::new(
            flare_end,
            end,
            (config.trunk_diameter_mm * 0.5).max(branch),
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

#[derive(Clone, Copy, PartialEq, Eq)]
enum TreePass {
    Manual,
    Mandatory,
    Remaining,
}

impl TreePass {
    fn accepts_seed(self, anchor: &SupportAnchor) -> bool {
        match self {
            Self::Manual => !anchor.automatic,
            Self::Mandatory => anchor.automatic && anchor.mandatory,
            Self::Remaining => anchor.automatic,
        }
    }
}

/// Manual contacts can share a trunk too. Reserve their paths before
/// the automatic pass so an added contact keeps its own profile and priority.
#[allow(clippy::too_many_arguments)]
fn merge_ground_trees(
    pass: TreePass,
    supports: &[SupportAnchor],
    config: &SupportConfig,
    build_volume_mm: [f64; 3],
    layer_height_mm: f64,
    collision: &CollisionIndex<'_>,
    used_roots: &mut Vec<Vec3>,
    obstacles: &mut SupportObstacles,
    assigned: &mut [bool],
    mut emit: impl FnMut(TreeRoute),
) {
    if let Some(workshop) = &config.workshop {
        let can_merge = |s: &SupportAnchor| {
            s.automatic == (pass != TreePass::Manual)
                && s.kind != ContactKind::Bridge
                && s.ground_tip_clear
                && s.base_z <= foundation_top(config) + 1.0e-6
                && s.manual_root.is_none()
        };
        if supports.iter().filter(|s| can_merge(s)).take(2).count() < 2 {
            return;
        }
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
            .map(|s| s.shoulder(config))
            .collect::<Vec<_>>();
        let mut neighbors = HashMap::<[i64; 3], Vec<usize>>::new();
        for (i, support) in supports.iter().enumerate() {
            if can_merge(support) {
                neighbors.entry(cell(shoulders[i])).or_default().push(i);
            }
        }
        for radius in radii {
            for (seed, &origin) in shoulders.iter().enumerate() {
                if super::live::is_cancelled() {
                    return;
                }
                if assigned[seed]
                    || !can_merge(&supports[seed])
                    || !pass.accepts_seed(&supports[seed])
                {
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
                // 4.2.1 collects up to 16 candidate attachments before
                // applying the branch limit to the winning junction.
                group.truncate(if pass == TreePass::Manual {
                    rules.maximum_branches as usize + 1
                } else {
                    16
                });
                if let Some(route) = workshop_local_merge(
                    &rules,
                    &group,
                    &shoulders,
                    supports,
                    config,
                    build_volume_mm,
                    collision,
                    used_roots,
                    obstacles,
                    layer_height_mm,
                ) {
                    // The pivot can differ from the seed. A proposed branch
                    // can also fail its collision test and leave only optional arms.
                    if pass == TreePass::Mandatory
                        && !route.contact_indices.iter().any(|&i| supports[i].mandatory)
                    {
                        continue;
                    }
                    for &i in &route.contact_indices {
                        assigned[i] = true;
                    }
                    register_workshop_route(obstacles, &route, supports, config);
                    used_roots.push(route.root);
                    emit(route);
                }
            }
        }
    }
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
    automatic_points: &mut Vec<SupportPoint>,
) -> (usize, usize) {
    let mut count = 0;
    let mut mandatory_routed = 0;
    let mut obstacles = SupportObstacles::default();
    let model_minimum_z = model.bounds().0.z;
    let mut collision = CollisionIndex::new(model);
    let mut used_roots = Vec::<Vec3>::new();
    let mut assigned = vec![false; supports.len()];
    merge_ground_trees(
        TreePass::Manual,
        supports,
        config,
        build_volume_mm,
        layer_height_mm,
        &collision,
        &mut used_roots,
        &mut obstacles,
        &mut assigned,
        |route| {
            for &i in &route.contact_indices {
                mandatory_routed += usize::from(supports[i].mandatory);
            }
            count += route.contact_indices.len();
            push_tree_route(
                output,
                &route,
                supports,
                config,
                reinforcement_columns,
                &collision,
            );
        },
    );
    // Emit manual pillars first so automatic branches can route around them.
    for (index, support) in supports.iter().enumerate() {
        if support.automatic || assigned[index] {
            continue;
        }
        if let Some(workshop) = &config.workshop
            && support.base_z > foundation_top(config) + 1.0e-6
        {
            // Manual Support Editing can promote a generated bridge to
            // an individual contact without changing its landing.
            let restored = support.fixed_base_z && append_lip_model_root(
                output, *support, config, &collision, model_minimum_z, &mut obstacles,
            ).is_some();
            if restored || append_workshop_model_root(
                output,
                *support,
                config,
                &collision,
                model_minimum_z,
                &mut obstacles,
                workshop.min_spacing_from_model_mm,
            ) {
                count += 1;
                mandatory_routed += usize::from(support.mandatory);
            }
            continue;
        }
        mandatory_routed += usize::from(support.mandatory);
        if let Some(root) = support.manual_root {
            append_inclined_pillar(
                output,
                root,
                support.contact,
                support.surface_normal,
                config,
                support.manual_joint,
            );
        } else {
            append_pillar_normal(
                output,
                support.contact,
                support.surface_normal,
                support.base_z,
                config,
            );
        }
        let shoulder = contact_shoulder(support.contact, support.surface_normal, config);
        let root = support.manual_root.unwrap_or(shoulder);
        if config.workshop.is_some() {
            for span in trunk_spans(
                Vec3 {
                    z: support.base_z,
                    ..root
                },
                support.manual_joint.unwrap_or(shoulder),
                config,
            ) {
                obstacles.insert(span);
            }
            if let Some(joint) = support.manual_joint {
                obstacles.insert(SupportSpan::new(
                    joint,
                    shoulder,
                    config.trunk_diameter_mm * 0.5,
                ));
            }
            obstacles.insert(tip_span(shoulder, *support, config));
        }
        if support.base_z <= foundation_top(config) + 1.0e-6 {
            let bottom_z = support.base_z + config.base_height_mm;
            reinforcement_columns.push(SupportColumn {
                center: Vec3 { z: 0.0, ..root },
                bottom_z,
                top_z: support.manual_joint.map_or_else(
                    || {
                        if support.manual_root.is_some() {
                            bottom_z
                        } else {
                            shoulder.z.max(bottom_z)
                        }
                    },
                    |joint| joint.z,
                ),
            });
        }
        count += 1;
    }

    let contact_spacing = effective_contact_spacing(config);
    let mut timings = super::timing::Timings::new("trees");
    timings.lap("collision index");
    let legacy_routes = if config.workshop.is_none() {
        let roots = build_tree_root_pool(&mut collision, model, config, build_volume_mm);
        if roots.is_empty() {
            return (count, mandatory_routed);
        }
        let clearance = (config.tip_diameter_mm * 0.5).max(config.collision_clearance_mm);
        let radius =
            (config.branch_diameter_mm * 0.5).max(config.tip_diameter_mm * 0.5) + clearance;
        Some((
            roots,
            RoutingGrid::new(model, build_volume_mm, radius, contact_spacing),
        ))
    } else {
        None
    };
    timings.lap("root search setup");
    // FUN_18007cec0 starts local merge discovery at 4*anchorDistance and
    // repeats at half radii.  `shpMergePosDropDis` is a vertical merge-drop
    // limit, not an XY grouping radius; the old reconstruction incorrectly
    // used it here and then admitted branch_max_children^2 contacts.
    let branch_radius = config
        .branch_max_distance_mm
        .min(contact_spacing * 4.0)
        .max(contact_spacing);
    let branch_radius_squared = branch_radius * branch_radius;
    let mut model_roots = 0;
    // NCSlicer discovers islands separately. Reserve paths for their first
    // printable layers before optional merges can obstruct a required tip.
    // Neighbours may still share the same tree. Keep the legacy router single-pass.
    let passes: &[TreePass] = if config.workshop.is_some()
        && supports.iter().any(|s| TreePass::Mandatory.accepts_seed(s))
    {
        &[TreePass::Mandatory, TreePass::Remaining]
    } else {
        &[TreePass::Remaining]
    };
    let reduced = std::cell::LazyCell::new(|| reduced_border_config(config));
    // A ground merge seeded by an island may also take optional arms.
    // Reserve opposing lips before that merge, keeping manual paths first.
    if config.workshop.as_ref().is_some_and(|w| !w.only_ground_supports) {
        let spacing = config.minimum_support_spacing_mm.max(1.0e-6);
        let mut placed = sampling::Neighbours::new(spacing);
        for (i, &anchor) in supports.iter().enumerate() {
            if super::live::is_cancelled() {
                break;
            }
            if assigned[i] || !anchor.automatic
                || (!config.detect_unsupported_bridges && !anchor.fixed_base_z)
                || !(anchor.fixed_base_z || matches!(anchor.kind, ContactKind::NarrowBorder | ContactKind::Bridge))
                || (!anchor.fixed_base_z && placed.contains_near(anchor.contact, spacing))
            {
                continue;
            }
            if let Some(z) = append_lip_model_root(
                output, anchor, config, &collision, model_minimum_z, &mut obstacles,
            ) {
                count += 1;
                mandatory_routed += usize::from(anchor.mandatory);
                placed.insert(anchor.contact);
                model_roots += 1;
                assigned[i] = true;
                let mut point = automatic_contact(&anchor);
                point.base_z_mm = Some(z);
                automatic_points.push(point);
            }
        }
    }
    for &pass in passes {
        merge_ground_trees(
            pass,
            supports,
            config,
            build_volume_mm,
            layer_height_mm,
            &collision,
            &mut used_roots,
            &mut obstacles,
            &mut assigned,
            |route| {
                for &i in &route.contact_indices {
                    mandatory_routed += usize::from(supports[i].mandatory);
                    automatic_points.push(automatic_contact(&supports[i]));
                }
                count += route.contact_indices.len();
                push_tree_route(
                    output,
                    &route,
                    supports,
                    config,
                    reinforcement_columns,
                    &collision,
                );
            },
        );
        let route_order = (0..supports.len())
            .filter(|&i| supports[i].ground_tip_clear)
            .chain((0..supports.len()).filter(|&i| !supports[i].ground_tip_clear));
        for seed in route_order {
            if super::live::is_cancelled() {
                break;
            }
            if assigned[seed] || supports[seed].kind == ContactKind::Bridge || !pass.accepts_seed(&supports[seed]) {
                continue;
            }
            let origin = supports[seed];
            // A failed required route was still eligible to join another
            // trunk in the second merge pass. Repeating its solo search
            // cannot help because the obstacle set only grows.
            if pass == TreePass::Remaining && config.workshop.is_some() && origin.mandatory {
                continue;
            }
            let mut route_config = config;
            let route = if let Some(workshop) = &config.workshop {
                let mut route = None;
                for clearance in origin.kind.routing_clearances(workshop.min_spacing_from_model_mm) {
                    if origin.ground_tip_clear {
                        route = find_workshop_ground_route(
                            seed, origin, clearance, config, build_volume_mm, &collision, &obstacles,
                            layer_height_mm,
                        );
                        if route.is_some() {
                            break;
                        }
                    }
                    if origin.automatic && origin.ground_tip_clear
                        && append_short_ground(
                            output, origin, config, build_volume_mm, &collision, &mut obstacles,
                            reinforcement_columns, clearance,
                        )
                    {
                        count += 1;
                        mandatory_routed += usize::from(origin.mandatory);
                        automatic_points.push(automatic_contact(&origin));
                        assigned[seed] = true;
                        break;
                    }
                    if origin.kind == ContactKind::NarrowBorder
                        && let Some(scaled) = reduced.as_ref()
                        && let Some(shoulder) = workshop_clear_shoulder(
                            &collision, origin.contact, origin.surface_normal,
                            contact_shoulder(origin.contact, origin.surface_normal, scaled),
                            scaled, scaled.workshop.as_ref().unwrap(),
                        )
                    {
                        let candidate = SupportAnchor { adjusted_shoulder: Some(shoulder), ..origin };
                        route = find_workshop_ground_route(
                            seed, candidate, clearance, scaled, build_volume_mm, &collision,
                            &obstacles, layer_height_mm,
                        );
                        if route.is_some() {
                            route_config = scaled;
                            break;
                        }
                    }
                    if !matches!(origin.kind, ContactKind::GroundOnly | ContactKind::NarrowBorder)
                        && append_workshop_model_root(
                            output, origin, config, &collision, model_minimum_z, &mut obstacles, clearance,
                        )
                    {
                        count += 1;
                        mandatory_routed += usize::from(origin.mandatory);
                        automatic_points.push(automatic_contact(&origin));
                        assigned[seed] = true;
                        model_roots += 1;
                        break;
                    }
                }
                route
            } else {
                let (roots, grid) = legacy_routes.as_ref().unwrap();
                let mut candidates = supports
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
                    .collect::<Vec<_>>();
                candidates.sort_by(|left, right| left.0.total_cmp(&right.0).then(left.1.cmp(&right.1)));
                let group = candidates
                    .into_iter()
                    .take(config.branch_max_children.max(1) as usize)
                    .map(|(_, index)| index)
                    .collect::<Vec<_>>();
                find_tree_route(
                    &group, supports, config, roots, build_volume_mm, &used_roots,
                    &mut collision, grid, layer_height_mm,
                )
            };
            if let Some(route) = route {
                for index in &route.contact_indices {
                    assigned[*index] = true;
                    mandatory_routed += usize::from(supports[*index].mandatory);
                    automatic_points.push(automatic_contact(&supports[*index]));
                }
                push_tree_route(
                    output,
                    &route,
                    supports,
                    route_config,
                    reinforcement_columns,
                    &collision,
                );
                if config.workshop.is_some() {
                    register_workshop_route(&mut obstacles, &route, supports, route_config);
                }
                used_roots.push(route.root);
                count += route.contact_indices.len();
            } else if config.workshop.is_none() {
                assigned[seed] = true;
            }
        }
    }
    if std::env::var_os("ANYCUBIC_SUPPORT_DIAGNOSTICS").is_some() {
        if model_roots > 0 {
            eprintln!("Workshop supports on model: {model_roots}");
        }
        for (i, anchor) in supports.iter().enumerate().filter(|(i, a)| !assigned[*i] && a.mandatory && a.automatic).take(4) {
            eprintln!("Unrouted island {i} ({:?}, clear tip {}): {:?}", anchor.kind, anchor.ground_tip_clear, anchor.contact);
        }
    }
    timings.lap("routes");
    (count, mandatory_routed)
}

// TreeSupportLib 4.2.1 FUN_1800500a0 and the type-2 path of FUN_180050d20.
// The shortest link bounds the lower diameter. Apply the same ratio to
// the upper diameter and both shoulders, preserving the configured taper.
fn workshop_model_scale(
    w: &WorkshopSupportConfig,
    base: Vec3,
    start: Vec3,
    shoulder: Vec3,
    contact: Vec3,
    small: bool,
) -> f64 {
    if small {
        return w.small_pillar_width_mm / w.trunk_bottom_width_mm;
    }
    let limiting_width = distance(base, start)
        .min(distance(start, shoulder))
        .min(distance(shoulder, contact))
        .min(w.trunk_top_width_mm);
    (limiting_width / w.trunk_bottom_width_mm).clamp(0.5, 1.0)
}

// An off-axis root is useful for a lip only if there really is a facing
// surface across the opening. This inexpensive test also avoids scanning
// hundreds of vertical rays along the outer silhouette of a solid part.
fn faces_opposite_wall(
    index: &super::spatial::TriangleIndex<'_>,
    shoulder: Vec3,
    normal: Vec3,
    w: &WorkshopSupportConfig,
) -> bool {
    if normal.z >= -1.0e-6 {
        return false;
    }
    let extent = w.bottom_length_mm.hypot(w.trunk_bottom_width_mm + w.min_spacing_from_model_mm);
    let end = add_scaled(shoulder, normal, extent);
    let limit = -w.bottom_max_angle_to_vertical_deg.to_radians().cos();
    index.any_hit(shoulder, end, 0.0, |t| {
        dot(triangle_normal(t), normal) <= limit
            && triangle_intersection_fraction(shoulder, end, t).is_some()
    })
}

// A point on a fillet can face the link and still have almost no material
// behind it. Reject a premature exit along the insertion axis. In particular,
// a lower cone must not stick through the far side of the rim.
fn has_embedding_depth(
    index: &super::spatial::TriangleIndex<'_>,
    point: Vec3,
    joint: Vec3,
    depth: f64,
) -> bool {
    if depth <= 1.0e-5 {
        return true;
    }
    let inward = normalize(point - joint);
    let start = add_scaled(point, inward, 1.0e-5);
    let end = add_scaled(point, inward, depth);
    !index.any_hit(start, end, 0.0, |t| {
        dot(triangle_normal(t), inward) > 1.0e-6
            && triangle_intersection_fraction(start, end, t).is_some()
    })
}

// TreeSupportLib 4.2.1, 0xb41c0 / 0xb520 / 0xb790. Project ten parallel
// rays per ring and keep progressively higher candidate landings. A ray
// through the centre of the shaft alone can miss the rim of a slot.
fn append_lip_model_root(
    output: &mut Vec<Triangle>,
    anchor: SupportAnchor,
    config: &SupportConfig,
    collision: &CollisionIndex<'_>,
    model_minimum_z: f64,
    obstacles: &mut SupportObstacles,
) -> Option<f64> {
    let w = config.workshop.as_ref()?;
    let shoulder = anchor.shoulder(config);
    let contact = anchor.contact;
    let clearance = w.min_spacing_from_model_mm;
    let lowest = model_minimum_z.max(foundation_top(config));
    let angle = w.bottom_max_angle_to_vertical_deg.to_radians();
    let radius = (w.bottom_length_mm * angle.sin())
        .min(w.trunk_bottom_width_mm.max(w.trunk_top_width_mm) + clearance)
        .min(w.max_offset_from_contact_mm);
    if w.only_ground_supports || radius <= 1.0e-6 || shoulder.z <= lowest + 0.1
        || !faces_opposite_wall(&collision.tree, shoulder, anchor.surface_normal, w)
        || !has_embedding_depth(
            &collision.tree, contact, shoulder, config.penetration_mm.min(w.thin_wall_min_distance_mm),
        )
    {
        return None;
    }

    static RAYS: std::sync::LazyLock<[(f64, f64); 10]> = std::sync::LazyLock::new(||
        std::array::from_fn(|i| (36.0 * i as f64).to_radians().sin_cos()));
    let min_dot = w.bottom_min_angle_to_surface_deg.to_radians().sin();
    let facing = -angle.cos();
    // Keep roots directly above a floor on the existing model router.
    // This supplementary search covers an opening where the axis misses.
    if workshop_model_root_surface(collision, shoulder, lowest, shoulder.z).is_some() {
        return None;
    }
    let mut highest = lowest;
    let mut landings = Vec::new();
    let mut r = radius;
    while r > 1.0e-6 {
        if super::live::is_cancelled() {
            return None;
        }
        let rise = r / angle.tan();
        let full = (w.bottom_length_mm.powi(2) - r * r).max(0.0).sqrt();
        for &(sin, cos) in RAYS.iter() {
            let at = Vec3 { x: shoulder.x + cos * r, y: shoulder.y + sin * r, ..shoulder };
            let Some((base, normal)) = workshop_model_root_surface(collision, at, highest, shoulder.z)
            else { continue };
            let available = shoulder.z - base.z;
            // Keep the existing short-pillar router for close surfaces.
            if rise + 0.1 >= available || dot(normal, anchor.surface_normal) > facing
                || (!anchor.fixed_base_z && contact.z - base.z < w.max_small_pillar_height_mm)
                || (anchor.fixed_base_z && (base.z - anchor.base_z).abs() > 1.0e-5)
            {
                continue;
            }
            for height in [full, rise] {
                if height > available - 0.1 || height <= 1.0e-6 {
                    continue;
                }
                let start = Vec3 { z: base.z + height, ..shoulder };
                if dot(normal, normalize(start - base)) < min_dot - 1.0e-6
                    || !has_embedding_depth(&collision.tree, base, start, w.bottom_distance_in_model_mm)
                {
                    continue;
                }
                highest = base.z;
                landings.push((base, normal, start));
                break;
            }
        }
        r -= if r <= 0.4 { 0.02 } else { 0.2 };
    }
    for (base, surface_normal, start) in landings.into_iter().rev() {
        let small = contact.z - base.z < w.max_small_pillar_height_mm;
        let scale = workshop_model_scale(w, base, start, shoulder, contact, small);
        let route = WorkshopModelRoute { base, start, shoulder, surface_normal, scale, small };
        if route.append(output, anchor, config, collision, obstacles, clearance) {
            return Some(base.z);
        }
    }
    None
}

fn append_workshop_model_root(
    output: &mut Vec<Triangle>,
    anchor: SupportAnchor,
    config: &SupportConfig,
    collision: &CollisionIndex<'_>,
    model_minimum_z: f64,
    obstacles: &mut SupportObstacles,
    clearance: f64,
) -> bool {
    let Some(w) = config.workshop.as_ref() else {
        return false;
    };
    if w.only_ground_supports {
        return false;
    }
    let contact = anchor.contact;
    let preferred = anchor.shoulder(config);
    let tip_axis = normalize(contact - preferred);
    let lowest = model_minimum_z.max(foundation_top(config));
    if contact.z <= lowest + 1.0e-5 || tip_axis.z <= 1.0e-6 {
        return false;
    }
    let lowest_allowed_angle = w.bottom_min_angle_to_surface_deg.to_radians().sin();
    let steepest_root = w.bottom_max_angle_to_vertical_deg.to_radians().cos();
    let offset = w.anchor_distance_mm.min(w.max_offset_from_contact_mm);
    for sample in 0..9 {
        let angle = std::f64::consts::TAU * (sample as f64 - 1.0) / 8.0;
        let (sin, cos) = angle.sin_cos();
        let delta = if sample == 0 { Vec3::default() } else { Vec3 {
            x: offset * cos,
            y: offset * sin,
            z: 0.0,
        } };
        let projected = add_scaled(preferred, delta, 1.0);
        let Some((mut base, mut surface_normal)) =
            workshop_model_root_surface(collision, projected, lowest, contact.z)
        else {
            continue;
        };
        let small = contact.z - base.z < w.max_small_pillar_height_mm;
        let shoulder = if small {
            // Workshop joins the two links halfway across the short gap.
            // Reproject the bottom endpoint on the floor along the actual tip axis.
            let projected = add_scaled(contact, delta, 1.0);
            let root = add_scaled(projected, tip_axis, (base.z - contact.z) / tip_axis.z);
            let Some((root, normal)) =
                workshop_model_root_surface(collision, root, lowest, contact.z)
            else {
                continue;
            };
            base = root;
            surface_normal = normal;
            add_scaled(base, contact - base, 0.5)
        } else {
            preferred
        };
        if anchor.fixed_base_z && (base.z - anchor.base_z).abs() > 1.0e-5 {
            continue;
        }
        let shaft_length = distance(base, shoulder);
        if shoulder.z <= base.z || shaft_length <= 1.0e-5 {
            continue;
        }
        let axis = normalize(shoulder - base);
        if axis.z < steepest_root - 1.0e-8
            || dot(surface_normal, axis) < lowest_allowed_angle - 1.0e-8
        {
            continue;
        }
        let start = if small {
            add_scaled(shoulder, axis, WORKSHOP_SMALL_PILLAR_OVERLAP_MM)
        } else if shaft_length + 1.0e-6 < w.bottom_length_mm + w.trunk_bottom_width_mm * 0.5 {
            // Reserve half the available length for each link in a narrow gap.
            add_scaled(base, axis, shaft_length * 0.5)
        } else {
            add_scaled(base, axis, w.bottom_length_mm)
        };
        let scale = workshop_model_scale(w, base, start, shoulder, contact, small);
        let route = WorkshopModelRoute {
            base,
            start,
            shoulder,
            surface_normal,
            scale,
            small,
        };
        if route.append(output, anchor, config, collision, obstacles, clearance)
            || (!small && scale > w.auto_reduction_scale
                && WorkshopModelRoute {
                    scale: w.auto_reduction_scale,
                    ..route
                }.append(output, anchor, config, collision, obstacles, clearance))
        {
            return true;
        }
    }

    // Some floors are reachable only diagonally. Workshop keeps the shaft
    // vertical and searches for the lower attachment around it at 36° steps.
    let (radial, down) = w.bottom_max_angle_to_vertical_deg.to_radians().sin_cos();
    let bottom_search = w.bottom_length_mm.min(w.max_offset_from_contact_mm / radial.max(1.0e-5));
    if bottom_search <= 1.0e-5 || radial <= 1.0e-5 {
        return false;
    }
    const DIRECTIONS: usize = 10;
    static AZIMUTHS: std::sync::OnceLock<[(f64, f64); DIRECTIONS]> = std::sync::OnceLock::new();
    let azimuths = AZIMUTHS.get_or_init(|| std::array::from_fn(|i| {
        (std::f64::consts::TAU * i as f64 / DIRECTIONS as f64).sin_cos()
    }));
    for fraction in [1.0, 0.75, 0.5] {
        let shoulder = add_scaled(contact, preferred - contact, fraction);
        if shoulder.z < lowest {
            continue;
        }
        let limit = (shoulder.z - lowest).min(w.bottom_length_mm);
        let reaches = [0.5, 0.75, 1.0, 1.5, 2.0];
        let drops = reaches.into_iter().filter(|&drop| drop < limit).chain([limit]);
        for drop in drops {
            let start = Vec3 { z: shoulder.z - drop, ..shoulder };
            for &(sin, cos) in azimuths {
                let ray = Vec3 { x: cos * radial, y: sin * radial, z: -down };
                let end = add_scaled(start, ray, bottom_search);
                let mut hit = None::<(f64, Triangle)>;
                collision.tree.any_hit(start, end, 0.0, |triangle| {
                    if let Some(distance) = triangle_intersection_fraction(start, end, triangle)
                        && hit.is_none_or(|(previous, _)| distance < previous)
                    {
                        hit = Some((distance, triangle));
                    }
                    false
                });
                let Some((fraction, triangle)) = hit else {
                    continue;
                };
                let surface_normal = triangle_normal(triangle);
                let base = add_scaled(start, end - start, fraction);
                if base.z < lowest - 1.0e-5
                    || (anchor.fixed_base_z && (base.z - anchor.base_z).abs() > 1.0e-5)
                    || -dot(surface_normal, ray) < lowest_allowed_angle - 1.0e-8
                {
                    continue;
                }
                // Archived isSmallPillar trees can contain all four node
                // types 5,4,3,0. A short gap still needs a shaft when the
                // bottom ray lands on an inclined face away from the axis.
                let small = contact.z - base.z < w.max_small_pillar_height_mm;
                let scale = workshop_model_scale(w, base, start, shoulder, contact, small);
                let route = WorkshopModelRoute {
                    base,
                    start,
                    shoulder,
                    surface_normal,
                    scale,
                    small,
                };
                if route.append(output, anchor, config, collision, obstacles, clearance) {
                    return true;
                }
            }
        }
    }
    false
}

#[derive(Clone, Copy)]
struct WorkshopModelRoute {
    base: Vec3,
    start: Vec3,
    shoulder: Vec3,
    surface_normal: Vec3,
    scale: f64,
    small: bool,
}

impl WorkshopModelRoute {
    fn append(
        self,
        output: &mut Vec<Triangle>,
        anchor: SupportAnchor,
        config: &SupportConfig,
        collision: &CollisionIndex<'_>,
        obstacles: &mut SupportObstacles,
        clearance: f64,
    ) -> bool {
        let w = config.workshop.as_ref().unwrap();
        let Self {
            base,
            start,
            shoulder,
            surface_normal,
            scale,
            small,
        } = self;
        let contact = anchor.contact;
        if anchor.kind.filter_model_link(w, base, contact) {
            return false;
        }
        let radius = |width| (if small { w.small_pillar_width_mm } else { width * scale }) * 0.5;
        let carrier_radius = radius(w.trunk_bottom_width_mm);
        let shoulder_radius = radius(w.trunk_top_width_mm);
        let tip = WorkshopTip::new(w, radius(w.branch_top_width_mm), scale, true, small);
        let link = WorkshopBottomLink::new(w, base, start, carrier_radius, scale, small, true);
        let near_radius = link.surface_radius.max(link.ball_radius);
        let has_shaft = start.z < shoulder.z - 1.0e-6;
        if (has_shaft && !collision.tapered_shaft_clear(
            start, shoulder, [carrier_radius, shoulder_radius].map(|r| r + clearance), true,
        ))
            || !collision.model_link_clear(start, base, surface_normal, [carrier_radius, near_radius])
            || !collision.model_link_clear(
                shoulder, contact, anchor.surface_normal, [tip.shoulder, tip.surface.max(tip.ball)],
            )
        {
            return false;
        }
        let spans = [
            SupportSpan::new(link.embedded, base, near_radius.max(link.tip_radius)),
            SupportSpan::tapered(base, start, near_radius, carrier_radius),
            SupportSpan::tapered(shoulder, contact, tip.shoulder, tip.surface.max(tip.ball)),
        ];
        let checked_spans = spans.into_iter()
            .chain(has_shaft.then(|| SupportSpan::tapered(start, shoulder, carrier_radius, shoulder_radius)));
        if !checked_spans.clone().all(|span| obstacles.clear(span)) {
            return false;
        }
        let sides = section_sides(config);
        link.append(output, sides);
        if has_shaft {
            append_workshop_strut(output, start, shoulder, carrier_radius, shoulder_radius, sides);
        }
        // A short pillar's two links overlap by 0.01 mm, so the vertical
        // shaft disappears. The two spherical nodes remain in the saved tree.
        if start != shoulder {
            append_workshop_joint(output, start, carrier_radius);
        }
        append_workshop_joint(output, shoulder, shoulder_radius.max(tip.shoulder));
        if small && anchor.automatic {
            tip.append(output, shoulder, contact, w.small_pillar_width_mm * 0.5, sides);
        } else {
            append_workshop_contact_tip(output, shoulder, anchor, tip, config, collision);
        }
        for span in checked_spans {
            obstacles.insert(span);
        }
        true
    }
}

fn workshop_model_root_surface(
    collision: &CollisionIndex<'_>,
    point: Vec3,
    lowest: f64,
    ceiling: f64,
) -> Option<(Vec3, Vec3)> {
    let top = ceiling - 1.0e-5;
    let mut surface = None::<(Vec3, Vec3)>;
    collision.tree.any_hit(Vec3 { z: lowest, ..point }, Vec3 { z: top, ..point }, 0.0, |triangle| {
        let normal = triangle_normal(triangle);
        if normal.z > 0.0
            && let Some(z) = vertical_intersection(triangle, point.x, point.y)
            && z >= lowest
            && z <= top
            && surface.is_none_or(|(previous, _)| z > previous.z)
        {
            surface = Some((Vec3 { z, ..point }, normal));
        }
        false
    });
    surface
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
    let join = shared_raft(config)
        && route
            .contact_indices
            .iter()
            .all(|&index| supports[index].automatic);
    for span in trunk_spans(route.root, top, config) {
        obstacles.insert(span.on_common_raft(join));
    }
    for (path, &index) in route.paths.iter().zip(&route.contact_indices) {
        for span in arm_spans(path, supports[index], config) {
            obstacles.insert(span.on_common_raft(join && path.len() == 1));
        }
    }
}

// The archived graphs contain overlapping straight ground shafts even
// for contacts on different faces. On a continuous plate these form one
// positive solid. Keep collision checks for separate feet, inclined arms,
// manual pillars and model-to-model links.
fn shared_raft(config: &SupportConfig) -> bool {
    config.base_type == SupportBaseType::Raft
        && config
            .workshop
            .as_ref()
            .is_some_and(|w| !w.platform_connection_enabled)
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
    if supports[group[0]].automatic {
        let points = group.iter().map(|&i| {
            let p = shoulders[i];
            [p.x as f32, p.y as f32, p.z as f32]
        }).collect::<Vec<_>>();
        let pivot = group[super::workshop::merge_pivot(&points)?];
        return workshop_shared_junction(
            rules, pivot, group, shoulders, supports, config, build, collision, obstacles,
            layer_height_mm,
        );
    }
    // A manual branch attaches to an existing shoulder (node 3).
    let pivot = group[0];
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
    let carrier = trunk_radii(config).map(|r| r + clearance);
    if upper.z <= lower.z + config.trunk_diameter_mm
        || root.x.abs() + foot > build[0] * 0.5
        || root.y.abs() + foot > build[1] * 0.5
        || used_roots.iter().any(|other| distance(root, *other) < foot * 2.0)
        || !collision.capsule_clear(root, lower, foot + clearance)
        || !collision.tapered_shaft_clear(lower, upper, carrier, false)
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
        let horizontal = (child.x - root.x).hypot(child.y - root.y);
        let geometric_z =
            child.z - horizontal * f64::from(rules.minimum_branch_angle_deg).to_radians().tan();
        // Keep the manual trunk at its original height.
        if geometric_z < upper.z || child.z <= upper.z {
            continue;
        }
        let joint = upper;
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

// TreeSupportLib 4.2.1, 0x94120 / worker 0x93b10. Sort the possible
// attachment heights high to low. Each height defines ONE junction for
// all the reachable arms, including the previous top of the carrier.
// mergePosDropDis limits the search down the carrier, not each arm.
#[allow(clippy::too_many_arguments)]
fn workshop_shared_junction(
    rules: &super::workshop::MergeRules,
    pivot: usize,
    group: &[usize],
    shoulders: &[Vec3],
    supports: &[SupportAnchor],
    config: &SupportConfig,
    build: [f64; 3],
    collision: &CollisionIndex<'_>,
    obstacles: &SupportObstacles,
    layer_height_mm: f64,
) -> Option<TreeRoute> {
    let w = config.workshop.as_ref()?;
    let upper = shoulders[pivot];
    let root = Vec3 { z: foundation_top(config), ..upper };
    let base = Vec3 { z: root.z + config.base_height_mm, ..root };
    let floor = base.z + config.trunk_diameter_mm;
    let foot = config.base_diameter_mm * 0.5;
    let clearance = config.collision_clearance_mm;
    let shared = shared_raft(config);
    let limit = rules.maximum_branches as usize;
    if limit < 2 || upper.z <= floor || upper.z > build[2]
        || root.x.abs() + foot > build[0] * 0.5 || root.y.abs() + foot > build[1] * 0.5
        || !collision.capsule_clear(root, base, foot + clearance)
    {
        return None;
    }
    let coords = |p: Vec3| [p.x as f32, p.y as f32, p.z as f32];
    let slope = f64::from(rules.minimum_branch_angle_deg).to_radians().tan();
    let mut candidates = vec![(upper.z, pivot)];
    for &i in group {
        if i == pivot { continue; }
        let child = shoulders[i];
        if let Some([_, _, z]) = rules.attachment(coords(upper), floor as f32, coords(child)) {
            let horizontal = (child.x - upper.x).hypot(child.y - upper.y);
            let z = f64::from(z).min(child.z - horizontal * slope).min(upper.z);
            if z >= floor && upper.z - z <= f64::from(rules.merge_position_drop_mm) {
                candidates.push((z, i));
            }
        }
    }
    candidates.sort_by(|a, b| b.0.total_cmp(&a.0));
    let mut best = None;
    let mut most = 1;
    let radii = trunk_radii(config).map(|r| r + clearance);
    let arm_radius = w.branch_bottom_width_mm * 0.5;
    for (n, &(z, _)) in candidates.iter().enumerate().skip(1) {
        if n + 1 <= most || candidates.get(n + 1).is_some_and(|next| next.0 == z) {
            continue;
        }
        let joint = if z == upper.z { upper } else {
            Vec3 { z: avoid_layer_section_plane_down(z, floor, layer_height_mm), ..root }
        };
        if !trunk_spans(root, joint, config)
            .into_iter().all(|s| obstacles.clear(s.on_common_raft(shared)))
            || !collision.tapered_shaft_clear(base, joint, radii, false)
        {
            continue;
        }
        let mut paths = Vec::new();
        let mut contact_indices = Vec::new();
        for &(_, i) in &candidates[..=n] {
            let child = shoulders[i];
            let path = if child == joint {
                vec![joint]
            } else {
                if child.z <= joint.z || child.z > build[2]
                    || distance(joint, child) > config.maximum_branch_length_mm
                    || child.x.abs() + arm_radius > build[0] * 0.5
                    || child.y.abs() + arm_radius > build[1] * 0.5
                    || !collision.capsule_clear(joint, child, arm_radius)
                {
                    if i == pivot { break; }
                    continue;
                }
                vec![joint, child]
            };
            // Siblings intentionally fuse. Test against the model and
            // previously emitted trees, never against the shared bundle.
            if !arm_spans(&path, supports[i], config).into_iter()
                .all(|s| obstacles.clear(s.on_common_raft(shared && path.len() == 1)))
            {
                if i == pivot { break; }
                continue;
            }
            paths.push(path);
            contact_indices.push(i);
            if paths.len() == limit { break; }
        }
        if paths.len() > most {
            most = paths.len();
            best = Some(TreeRoute { root, load: most as f64, paths, contact_indices });
            if most == limit { break; }
        }
    }
    best
}

// 0xb2180, reduced border (treeChildAttr 3). The contact, link and both
// ends of the trunk shrink together. Keep the platform and clearances.
fn reduced_border_config(config: &SupportConfig) -> Option<SupportConfig> {
    let mut w = config.workshop.clone()?;
    let scale = w.auto_reduction_scale;
    if !(0.0 < scale && scale < 1.0) {
        return None;
    }
    w.top_length_mm *= scale;
    w.trunk_bottom_width_mm *= scale;
    w.trunk_top_width_mm *= scale;
    w.branch_bottom_width_mm *= scale;
    w.branch_top_width_mm *= scale;
    w.top_contact_width_mm *= scale;
    w.top_ball_diameter_mm *= scale;
    w.top_width_mm = w.top_contact_width_mm * 0.3;
    let mut reduced = config.clone();
    reduced.workshop = Some(w);
    Some(reduced.with_workshop_parameters())
}

// A full shoulder must clear the raft/foot by the trunk radius.
// Below this threshold 0xb41c0 can still fit a shorter vertical tree.
fn ground_shoulder_floor(config: &SupportConfig, w: &WorkshopSupportConfig) -> f64 {
    (foundation_top(config) + config.base_height_mm).max(w.platform_connection_height_mm)
        + w.trunk_bottom_width_mm * 0.5
}

// 4.2.1, 0xb41c0 and 0xb6760. A low ground tree has three equal
// vertical intervals. Keep the taper when its section has to shrink.
#[allow(clippy::too_many_arguments)]
fn append_short_ground(
    output: &mut Vec<Triangle>,
    anchor: SupportAnchor,
    config: &SupportConfig,
    build: [f64; 3],
    collision: &CollisionIndex<'_>,
    obstacles: &mut SupportObstacles,
    columns: &mut Vec<SupportColumn>,
    clearance: f64,
) -> bool {
    let w = config.workshop.as_ref().unwrap();
    let p = anchor.contact;
    if p.z > w.platform_connection_height_mm + w.top_length_mm + w.trunk_bottom_width_mm * 0.5
        || w.platform_connection_enabled || p.z > build[2]
    {
        return false;
    }
    let third = p.z / 3.0;
    let start = Vec3 { z: third, ..p };
    let shoulder = Vec3 { z: 2.0 * third, ..p };
    if start.z < foundation_top(config) {
        return false;
    }
    let scale = (third.min(w.trunk_top_width_mm) / w.trunk_bottom_width_mm).clamp(0.5, 1.0);
    let [bottom, top] = trunk_radii(config).map(|r| r * scale);
    let root = Vec3 { z: 0.0, ..p };
    let tip = WorkshopTip::new(w, w.branch_top_width_mm * 0.5 * scale, scale, false, false);
    let radius = tip.surface.max(tip.ball);
    let shared = shared_raft(config);
    let spans = [
        SupportSpan::new(root, start, bottom),
        SupportSpan::tapered(start, shoulder, bottom, top),
        SupportSpan::tapered(shoulder, p, tip.shoulder, radius),
    ].map(|s| s.on_common_raft(shared));
    if p.x.abs() + bottom > build[0] * 0.5 || p.y.abs() + bottom > build[1] * 0.5
        || !spans.iter().all(|&s| obstacles.clear(s))
        || !collision.capsule_clear(root, start, bottom + clearance)
        || !collision.tapered_shaft_clear(start, shoulder, [bottom + clearance, top + clearance], false)
        || !collision.model_link_clear(shoulder, p, anchor.surface_normal, [tip.shoulder, radius])
    {
        return false;
    }
    append_workshop_ground(output, start, shoulder, bottom, top, w, section_sides(config));
    append_workshop_joint(output, shoulder, top.max(tip.shoulder));
    append_workshop_contact_tip(output, shoulder, anchor, tip, config, collision);
    columns.push(SupportColumn { center: root, bottom_z: start.z, top_z: shoulder.z });
    for span in spans {
        obstacles.insert(span);
    }
    true
}

#[allow(clippy::too_many_arguments)]
fn find_workshop_ground_route(
    index: usize,
    anchor: SupportAnchor,
    clearance: f64,
    config: &SupportConfig,
    build: [f64; 3],
    collision: &CollisionIndex<'_>,
    obstacles: &SupportObstacles,
    layer_height_mm: f64,
) -> Option<TreeRoute> {
    let try_from = |candidate| ground_route_from_shoulder(
        index, candidate, clearance, config, build, collision, obstacles, layer_height_mm,
    );
    let initial = try_from(anchor);
    let w = config.workshop.as_ref()?;
    if initial.is_some() || !anchor.automatic || w.top_tip_type == 0
        || !(anchor.mandatory || matches!(anchor.kind, ContactKind::GroundOnly | ContactKind::NarrowBorder))
    {
        return initial;
    }
    // A clear upper link alone does not guarantee that its arm can leave
    // a slot. Try other directions before discarding the contact.
    let p = anchor.contact;
    let nominal = contact_shoulder(p, anchor.surface_normal, config);
    let floor = ground_shoulder_floor(config, w);
    let radii = [w.branch_top_width_mm * 0.5,
        w.top_contact_width_mm.max(if w.top_ball_contact { w.top_ball_diameter_mm } else { 0.0 }) * 0.5];
    for mut ring in workshop_shoulder_rings(p, nominal) {
        ring.sort_by(|a, b| a.z.total_cmp(&b.z));
        if super::live::is_cancelled() {
            break;
        }
        for point in ring {
            if point.z <= floor || point.z >= p.z || point == anchor.shoulder(config)
                || (point.x - p.x).hypot(point.y - p.y) > w.max_offset_from_contact_mm
                || !collision.contact_link_clear(point, p, anchor.surface_normal, radii)
            {
                continue;
            }
            if let Some(route) = try_from(SupportAnchor { adjusted_shoulder: Some(point), ..anchor }) {
                return Some(route);
            }
        }
    }
    None
}

#[allow(clippy::too_many_arguments)]
fn ground_route_from_shoulder(
    index: usize,
    anchor: SupportAnchor,
    clearance: f64,
    config: &SupportConfig,
    build: [f64; 3],
    collision: &CollisionIndex<'_>,
    obstacles: &SupportObstacles,
    layer_height_mm: f64,
) -> Option<TreeRoute> {
    let workshop = config.workshop.as_ref()?;
    let shoulder = anchor.shoulder(config);
    let tip = tip_span(shoulder, anchor, config);
    let direct = shared_raft(config);
    if shoulder.z > build[2] || !obstacles.clear(tip.on_common_raft(direct)) {
        return None;
    }
    let foundation = foundation_top(config);
    let foot_radius = config.base_diameter_mm * 0.5;
    let trunk = trunk_radii(config).map(|r| r + clearance);
    let arm_radius = workshop.branch_bottom_width_mm * 0.5;
    let base_height = foundation + config.base_height_mm;
    let floor = ground_shoulder_floor(config, workshop);
    let (rise, run) = workshop.branch_min_angle_deg.to_radians().sin_cos();
    // Workshop walks one-millimetre link lengths in ten directions. At 45°
    // each step changes the horizontal radius and the height by sqrt(0.5).
    static DIRECTIONS: std::sync::OnceLock<[(f64, f64); 10]> = std::sync::OnceLock::new();
    let directions = DIRECTIONS
        .get_or_init(|| std::array::from_fn(|i| (36.0 * i as f64).to_radians().sin_cos()));
    let maximum_steps = if run > 1.0e-8 && rise > 1.0e-8 {
        ((shoulder.z - floor) / rise).min(workshop.max_offset_from_contact_mm / run) as usize
    } else {
        0
    };
    // Longer arms on the same ray contain each shorter segment. Once
    // blocked, skip the rest of the ray. A layer-plane adjustment changes
    // the ray, so test that endpoint independently.
    let mut blocked = [false; 10];
    for step in 0..=maximum_steps {
        if super::live::is_cancelled() {
            return None;
        }
        let radius = step as f64 * run;
        let joint_z = if step == 0 {
            shoulder.z
        } else {
            avoid_layer_section_plane_down(shoulder.z - step as f64 * rise, floor, layer_height_mm)
        };
        if joint_z <= floor {
            break;
        }
        if step == 1 && ((direct && !obstacles.clear(tip))
            || !collision.capsule_clear(shoulder, shoulder, arm_radius + clearance))
        {
            break;
        }
        let straight = joint_z == shoulder.z - step as f64 * rise;
        let count = if step == 0 { 1 } else { directions.len() };
        for (i, &(sin, cos)) in directions[..count].iter().enumerate() {
            if straight && blocked[i] {
                continue;
            }
            let root = Vec3 {
                x: shoulder.x + radius * cos,
                y: shoulder.y + radius * sin,
                z: foundation,
            };
            let joint = Vec3 { z: joint_z, ..root };
            if (root.x - anchor.contact.x).hypot(root.y - anchor.contact.y)
                > workshop.max_offset_from_contact_mm
            {
                continue;
            }
            if step > 0 && (!obstacles.clear(SupportSpan::new(joint, shoulder, arm_radius))
                || !collision.capsule_clear(joint, shoulder, arm_radius + clearance))
            {
                blocked[i] |= straight;
                continue;
            }
            let base_top = Vec3 {
                z: base_height,
                ..root
            };
            if root.x.abs() + foot_radius > build[0] * 0.5
                || root.y.abs() + foot_radius > build[1] * 0.5
                || !trunk_spans(root, joint, config)
                    .into_iter()
                    .all(|span| obstacles.clear(span.on_common_raft(direct)))
                || !collision.capsule_clear(root, base_top, foot_radius + clearance)
                || !collision.tapered_shaft_clear(
                    base_top,
                    joint,
                    trunk,
                    anchor.kind == ContactKind::LowestLine,
                )
            {
                continue;
            }
            let path = if step == 0 {
                vec![shoulder]
            } else {
                vec![joint, shoulder]
            };
            return Some(TreeRoute {
                root,
                paths: vec![path],
                contact_indices: vec![index],
                load: anchor.risk.max(1.0),
            });
        }
    }
    None
}

#[allow(clippy::too_many_arguments)]
fn find_tree_route(
    group: &[usize],
    supports: &[SupportAnchor],
    config: &SupportConfig,
    root_pool: &[Vec3],
    build_volume_mm: [f64; 3],
    used_roots: &[Vec3],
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
        .map(|&index| (index, supports[index].shoulder(config)))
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
    let root_spacing = config.base_diameter_mm + clearance;
    let seed_contact = supports[*group.first()?].contact;
    let seed_root = Vec3 {
        x: seed_contact.x,
        y: seed_contact.y,
        z: foundation_top(config),
    };
    let mut roots = Vec::with_capacity(root_pool.len() + 2);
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
    let branch_radius = (config.branch_diameter_mm * 0.5).max(config.tip_diameter_mm * 0.5);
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
        ) {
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
    if let Some(w) = &config.workshop {
        return w.polygon_edge_number.clamp(3, 128) as usize;
    }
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

/// Unit direction from the support shoulder into the model. Keep the
/// outward side fixed even when a manually selected face points upward.
fn contact_axis(surface_normal: Vec3, config: &SupportConfig) -> Vec3 {
    let normal = normalize(surface_normal);
    let vertical_sign = if normal.z > 0.0 { -1.0 } else { 1.0 };
    if config
        .workshop
        .as_ref()
        .is_some_and(|workshop| workshop.top_tip_type == 0)
        && normal.z.abs() > 1.0e-6
    {
        return Vec3 {
            x: 0.0,
            y: 0.0,
            z: vertical_sign,
        };
    }
    let axis = Vec3 { x: -normal.x, y: -normal.y, z: -normal.z };
    if config.workshop.is_some() {
        // FUN_18010ea80 clamps the approach to 75° from the vertical.
        let (horizontal, vertical) = 75.0_f64.to_radians().sin_cos();
        let projection = axis.x.hypot(axis.y);
        if axis.z.abs() < vertical && projection > 1.0e-6 {
            return Vec3 {
                x: axis.x / projection * horizontal,
                y: axis.y / projection * horizontal,
                z: vertical_sign * vertical,
            };
        }
    }
    if axis.length_squared() <= 1.0e-12 {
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

fn workshop_clear_shoulder(
    index: &CollisionIndex<'_>,
    contact: Vec3,
    normal: Vec3,
    shoulder: Vec3,
    config: &SupportConfig,
    workshop: &WorkshopSupportConfig,
) -> Option<Vec3> {
    let mut contact_width = workshop.top_contact_width_mm;
    if workshop.top_ball_contact {
        contact_width = contact_width.max(workshop.top_ball_diameter_mm);
    }
    let radii = [workshop.branch_top_width_mm * 0.5, contact_width * 0.5];
    let clear = |point| index.contact_link_clear(point, contact, normal, radii);
    if clear(shoulder) {
        return Some(shoulder);
    }
    if workshop.top_tip_type == 0 {
        return None;
    }

    workshop_shoulder_rings(contact, shoulder)
        .flatten()
        .find(|&p| p.z > ground_shoulder_floor(config, workshop)
            && p.z < contact.z && clear(p))
}

// 0xb790 rotates a circle in the XY plane into the tangent plane of the
// link. The possible contact positions stay fixed while its shoulder moves.
fn workshop_shoulder_rings(contact: Vec3, shoulder: Vec3) -> impl Iterator<Item = [Vec3; 12]> {
    let (x, y) = shoulder_search_axes(normalize(contact - shoulder));
    static OFFSETS: std::sync::LazyLock<[f64; 7]> = std::sync::LazyLock::new(||
        std::array::from_fn(|i| (10.0 * (i + 1) as f64).to_radians().tan()));
    static AZIMUTHS: std::sync::LazyLock<[(f64, f64); 12]> = std::sync::LazyLock::new(||
        std::array::from_fn(|i| (30.0 * i as f64).to_radians().sin_cos()));
    OFFSETS.iter().map(move |&offset| {
        AZIMUTHS.map(|(sin, cos)| add_scaled(add_scaled(shoulder, x, offset * cos), y, offset * sin))
    })
}

fn append_contact_tip(
    output: &mut Vec<Triangle>,
    shoulder: Vec3,
    contact: Vec3,
    surface_normal: Vec3,
    radii: [f64; 2],
    config: &SupportConfig,
) {
    if let Some(workshop) = &config.workshop {
        WorkshopTip::new(workshop, workshop.branch_top_width_mm * 0.5, 1.0, false, false)
            .append(output, shoulder, contact, config.penetration_mm, section_sides(config));
        return;
    }
    let sides = section_sides(config);
    let axis = contact_axis(surface_normal, config);
    let end = Vec3 {
        x: contact.x + axis.x * config.penetration_mm,
        y: contact.y + axis.y * config.penetration_mm,
        z: contact.z + axis.z * config.penetration_mm,
    };
    let [radius, tip_radius] = radii;
    if config.tip_shape == SupportTipShape::Sphere {
        let ball_radius = tip_radius;
        // The cap's highest point, not its centre, obeys contact_depth.
        let center = Vec3 {
            x: end.x - axis.x * ball_radius,
            y: end.y - axis.y * ball_radius,
            z: end.z - axis.z * ball_radius,
        };
        append_strut(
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
        append_strut(output, shoulder, end, radius, tip_radius, sides);
    }
}

// FUN_18004d5a0 emits the 5 -> 4 segment separately from the tapered
// 4 -> 3 trunk. The two share a ring unless a flared platform was requested.
fn append_workshop_foot(
    output: &mut Vec<Triangle>,
    top: Vec3,
    radius: f64,
    w: &WorkshopSupportConfig,
    sides: usize,
) {
    if top.z <= 1.0e-6 {
        return;
    }
    let [bottom, upper] = if w.platform_connection_enabled {
        w.platform_radii()
    } else {
        [radius; 2]
    };
    append_tiered_solid(
        output,
        top.x,
        top.y,
        &[(0.0, bottom), (top.z, upper)],
        sides,
        workshop_ring_phase(sides),
    );
}

// Loft the ground link and trunk as one solid. Separate closed frusta
// leave coincident caps at the raft surface, including on inclined trunks.
fn append_workshop_ground(
    output: &mut Vec<Triangle>,
    start: Vec3,
    top: Vec3,
    lower: f64,
    upper: f64,
    w: &WorkshopSupportConfig,
    sides: usize,
) {
    let tiers = workshop_ground_tiers(start.z.max(0.0), top.z, lower, upper, w);
    if tiers.len() < 2 {
        return;
    }
    let mut rings = Vec::with_capacity(tiers.len());
    for &(z, radius) in &tiers[..tiers.len() - 1] {
        rings.push(
            (0..sides)
                .map(|i| {
                    let (sin, cos) = (i as f64 * std::f64::consts::TAU / sides as f64 + workshop_ring_phase(sides)).sin_cos();
                    Vec3 {
                        x: start.x + radius * cos,
                        y: start.y + radius * sin,
                        z,
                    }
                })
                .collect(),
        );
    }
    let (u, v) = workshop_section_axes(normalize(top - start));
    rings.push(
        (0..sides)
            .map(|i| {
                let (sin, cos) = (i as f64 * std::f64::consts::TAU / sides as f64 + workshop_ring_phase(sides)).sin_cos();
                add_scaled(add_scaled(top, u, upper * cos), v, upper * sin)
            })
            .collect(),
    );
    loft_rings(output, &rings, Vec3 { z: 0.0, ..start }, top, sides);
}

fn workshop_ground_tiers(
    start: f64,
    end: f64,
    lower: f64,
    upper: f64,
    w: &WorkshopSupportConfig,
) -> Vec<(f64, f64)> {
    let mut tiers = Vec::with_capacity(4);
    if start > 0.0 {
        if w.platform_connection_enabled {
            let [bottom, top] = w.platform_radii();
            tiers.extend([(0.0, bottom), (start, top)]);
        } else {
            tiers.push((0.0, lower));
        }
    }
    tiers.extend([(start, lower), (end, upper)]);
    tiers.dedup();
    tiers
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
    let tiers = if let Some(workshop) = &config.workshop {
        workshop_ground_tiers(base_top, trunk_top, lower_radius, trunk_radius, workshop)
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
        if config.workshop.is_some() {
            workshop_ring_phase(section_sides(config))
        } else if config.shape == SupportShape::Square {
            std::f64::consts::FRAC_PI_4
        } else {
            0.0
        },
    );

    if let Some(workshop) = &config.workshop {
        let sides = section_sides(config);
        let branch_start = workshop.branch_bottom_width_mm * 0.5;
        let branch_end = workshop.branch_top_width_mm * 0.5;
        let tip = WorkshopTip::new(workshop, branch_end, 1.0, false, false);
        let key = |p: Vec3| [p.x.to_bits(), p.y.to_bits(), p.z.to_bits()];
        let mut edges = HashSet::new();
        let mut joints = HashSet::new();
        // The primary arm owns the top of the trunk. A merged arm starts
        // inside its carrier, so only its subsequent joints need spheres.
        for (path, &index) in route.paths.iter().zip(&route.contact_indices) {
            let anchor = supports[index];
            let Some((&join, arm)) = path.split_first() else {
                continue;
            };
            if join.z == trunk_top && joints.insert(key(join)) {
                let outgoing = if arm.is_empty() { branch_end } else { branch_start };
                append_workshop_joint(output, join, trunk_radius.max(outgoing));
            }
            for pair in path.windows(2) {
                let (a, b) = (pair[0], pair[1]);
                if edges.insert((key(a), key(b))) {
                    append_workshop_strut(output, a, b, branch_start, branch_end, sides);
                }
            }
            for (i, &node) in arm.iter().enumerate() {
                if joints.insert(key(node)) {
                    let radius = if i + 1 == arm.len() { branch_end } else { branch_start };
                    append_workshop_joint(output, node, radius);
                }
            }
            let shoulder = *path.last().expect("routed shoulder");
            append_workshop_contact_tip(output, shoulder, anchor, tip, config, collision);
        }
        return;
    }

    let branch_radius = config.branch_diameter_mm * 0.5;
    let shoulder_radius = (config.tip_diameter_mm * 0.5
        + config.tip_height_mm * config.tip_angle_deg.to_radians().tan())
        .min(branch_radius)
        .max(config.tip_diameter_mm * 0.5);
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
        let radius = (branch_radius * load_scale).min(trunk_radius);
        let (lower, upper) = if a.z <= b.z { (*a, *b) } else { (*b, *a) };
        for point in [lower, upper] {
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
        if let Some(last) = path.last() {
            nodes
                .entry(key(*last))
                .and_modify(|n| n.1 = shoulder_radius);
        }
    }
    for (a, b, _) in edges.values() {
        let ra = nodes[&key(*a)].1;
        let rb = nodes[&key(*b)].1;
        append_strut(output, *a, *b, ra, rb, section_sides(config));
    }
    for (path, index) in route.paths.iter().zip(&route.contact_indices) {
        let shoulder = *path.last().expect("routed shoulder");
        let anchor = supports[*index];
        append_contact_tip(output, shoulder, anchor.contact, anchor.surface_normal,
            [shoulder_radius, config.tip_diameter_mm * 0.5], config);
    }
    for (p, r) in nodes.into_values() {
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

// The Workshop print mesh differs from the angle-limited preview belt in
// TreeSupportLib. Windows PWSZ has a complete sphere around the joint,
// with meridians every 30° and parallels every 15° in the tree frame.
fn append_workshop_joint(output: &mut Vec<Triangle>, center: Vec3, radius: f64) {
    if center.z >= radius {
        append_workshop_sphere(output, center, radius);
    }
}

fn append_workshop_sphere(output: &mut Vec<Triangle>, center: Vec3, radius: f64) {
    if radius <= 1.0e-5 {
        return;
    }
    static UNIT: std::sync::LazyLock<Vec<Triangle>> = std::sync::LazyLock::new(|| {
        let mut mesh = Vec::new();
        append_sphere_sections(&mut mesh, Vec3::default(), 1.0, 12, 12);
        mesh
    });
    output.extend(UNIT.iter().map(|t| Triangle(t.0.map(|v| add_scaled(center, v, radius)))));
}

#[derive(Clone, Copy)]
struct WorkshopTip {
    shoulder: f64,
    surface: f64,
    embedded: f64,
    ball: f64,
}

impl WorkshopTip {
    fn new(w: &WorkshopSupportConfig, shoulder: f64, scale: f64, model_root: bool, small: bool) -> Self {
        let surface = if small {
            shoulder
        } else if model_root {
            (w.top_contact_width_mm * scale).max(w.min_contact_width_mm) * 0.5
        } else {
            w.top_contact_width_mm * scale * 0.5
        };
        let embedded = if small {
            surface * 0.5
        } else if model_root {
            surface * 0.3
        } else {
            w.top_width_mm * scale * 0.5
        };
        Self {
            shoulder, surface, embedded,
            ball: if w.top_ball_contact {
                let requested = surface * (w.top_ball_diameter_mm / w.top_contact_width_mm);
                if small {
                    shoulder
                } else if model_root {
                    requested.min(w.trunk_bottom_width_mm * scale * 0.5)
                } else {
                    requested
                }
            } else {
                0.0
            },
        }
    }

    fn append(self, output: &mut Vec<Triangle>, shoulder: Vec3, contact: Vec3, depth: f64, sides: usize) {
        let axis = normalize(contact - shoulder);
        let end = add_scaled(contact, axis, depth);
        if self.ball > 0.0 {
            let center = add_scaled(end, axis, -self.ball);
            append_workshop_sphere(output, center, self.ball);
        }
        if depth > 1.0e-9 {
            append_workshop_strut(output, shoulder, contact, self.shoulder, self.surface, sides);
            append_workshop_strut(output, contact, end, self.surface, self.embedded, sides);
        } else {
            append_workshop_strut(output, shoulder, end, self.shoulder, self.surface, sides);
        }
    }
}

fn append_workshop_contact_tip(
    output: &mut Vec<Triangle>,
    shoulder: Vec3,
    anchor: SupportAnchor,
    tip: WorkshopTip,
    config: &SupportConfig,
    collision: &CollisionIndex<'_>,
) {
    let mut penetration = config.penetration_mm;
    if let Some(w) = config.workshop.as_ref()
        && anchor.automatic
        && config.penetration_mm > 0.0
        && w.thin_wall_distance_scale > 0.0
    {
        // Probe the first opposite-facing wall along the actual insertion axis.
        // Allow less embedding when the shell is thinner than the requested
        // depth after applying the thin-wall scale.
        let axis = normalize(anchor.contact - shoulder);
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
        penetration = (thickness * w.thin_wall_distance_scale)
            .max(w.thin_wall_min_distance_mm)
            .min(thickness * 0.95)
            .min(config.penetration_mm);
    }
    tip.append(output, shoulder, anchor.contact, penetration, section_sides(config));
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
        if config.auto_island_detection && config.automatic_points.is_none() {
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
                        surface_normal: None,
                        profile: None,
                    },
                    surface_normal,
                    automatic: true,
                    kind: ContactKind::LowestFace,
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
                                    surface_normal: None,
                                    profile: None,
                                },
                                surface_normal: normal,
                                automatic: true,
                                kind: ContactKind::Regular,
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
            && config.automatic_points.is_none()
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
                            surface_normal: None,
                            profile: None,
                        },
                        surface_normal,
                        automatic: true,
                        kind: ContactKind::Regular,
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
        && config.automatic_points.is_none()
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
                    surface_normal: None,
                    profile: None,
                },
                surface_normal,
                automatic: true,
                kind: ContactKind::Regular,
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
    threshold: f64,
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
            threshold,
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

    // NCSlicer bridge detection. A narrow edge adjoining a critical region
    // can be just outside the angle threshold, especially on a fillet. Bound
    // the extra tilt by one expansion offset over the two link lengths.
    // These samples are separated independently and never seed a ground tree.
    fn bridge_samples(
        &self,
        model: &Mesh,
        index: &super::spatial::TriangleIndex<'_>,
        config: &SupportConfig,
        w: &WorkshopSupportConfig,
    ) -> Vec<CandidateContact> {
        if !uses_tree(config) || !config.detect_unsupported_bridges || w.only_ground_supports
            || self.segments.is_empty() || w.self_support_offset_mm <= 0.0
            || config.overhang_angle_deg >= 75.0 || w.bottom_max_angle_to_vertical_deg <= 0.0
        {
            return Vec::new();
        }
        let extra = w.self_support_offset_mm.atan2(w.top_length_mm + w.bottom_length_mm);
        let angle = (config.overhang_angle_deg + extra.to_degrees()).min(75.0);
        let outer = Self::new(model, -angle.to_radians().cos(), self.cell_size);
        // Retry the original border between anchors as well. A small shift
        // of a sampled point along a fillet can expose a different lower rim.
        let mut candidates = self.sample(index, config, sampling::MERGE_RADIUS_MM);
        candidates.extend(outer.sample(index, config, sampling::MERGE_RADIUS_MM)
            .into_iter().filter(|c| c.surface_normal.z >= self.threshold));
        candidates.retain_mut(|candidate| {
            let normal = candidate.surface_normal;
            if candidate.kind != ContactKind::NarrowBorder {
                return false;
            }
            let [x, y, z] = candidate.point.contact_mm;
            let p = Vec3 { x, y, z };
            let reach = (w.self_support_offset_mm + config.contact_offset_mm) / -normal.z;
            if !self.within(p, reach)
                || !faces_opposite_wall(index, contact_shoulder(p, normal, config), normal, w)
            {
                return false;
            }
            candidate.kind = ContactKind::Bridge;
            candidate.risk = 0.0;
            true
        });
        candidates
    }

    // Traverse welded perimeters in mesh winding order, then use 3D edge
    // lengths so a sloped narrow overhang can receive contacts between XY
    // grid columns. Project each inset back onto the local downward surface.
    fn sample(
        &self,
        index: &super::spatial::TriangleIndex<'_>,
        config: &SupportConfig,
        pitch: f64,
    ) -> Vec<CandidateContact> {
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
        let threshold = self.threshold;
        // 0x13b3f0 shrinks the projected outline and constructs successive
        // 0.2 mm contours for strips lost in that operation. 0x12b160 insets
        // the chosen contour by a further 0.01 mm before tracing upward.
        let inset = config.contact_offset_mm;
        let rings = ((inset / 0.2).ceil() as usize).min(41);
        let offsets = std::iter::once(inset)
            .chain((0..rings).rev().map(|i| i as f64 * 0.2))
            .map(|r| r + 0.01)
            .collect::<Vec<_>>();
        for first in first_edges.chain(0..self.segments.len()) {
            if first % 4096 == 0 && super::live::is_cancelled() {
                return Vec::new();
            }
            let mut current = Some(first);
            // The narrow part may be shorter than a border interval. Test
            // intermediate surface samples, keeping the regular interval on
            // areas that accept the full inset.
            let step = config.workshop.as_ref().map_or(pitch, |w| sampling::sample_pitch(w).min(pitch));
            let mut next = pitch * 0.5;
            let mut position = next;
            while let Some(i) = current.filter(|&i| !visited[i]) {
                let edge = &self.segments[i];
                visited[i] = true;
                let delta = subtract(edge.end, edge.start);
                let length = distance(edge.start, edge.end);
                // Downward faces wind clockwise in XY. Project the inset
                // onto the plane before querying the actual local surface.
                let mut inward = normalize(Vec3 { x: delta.y, y: -delta.x, z: 0.0 });
                inward.z = -dot(edge.normal, inward) / edge.normal.z;
                while position < length {
                    let border_point = add_scaled(edge.start, delta, position / length);
                    let mut ring_points = offsets.iter().filter_map(|&offset| {
                        let point = add_scaled(border_point, inward, offset);
                        let search = (offset * 0.5).max(0.05);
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
                        let (z, normal) = nearest?;
                        let point = Vec3 { z, ..point };
                        (z > effective_tip_length(config)
                            && !self.within(point, (offset - 1.0e-5).max(0.0)))
                        .then_some((point, normal, offset == offsets[0]))
                    });
                    if let Some((point, normal, full_inset)) = ring_points.next()
                        && (!full_inset || position == next)
                    {
                        contacts.push(CandidateContact {
                            point: SupportPoint { contact_mm: [point.x, point.y, point.z], base_z_mm: None, surface_normal: None, profile: None },
                            surface_normal: normal,
                            automatic: true,
                            // Narrow strips need a separate search for a facing shelf.
                            kind: if full_inset { ContactKind::Regular } else { ContactKind::NarrowBorder },
                            mandatory: false,
                            risk: overhang_severity(normal.z, threshold),
                        });
                    }
                    if position == next {
                        next += pitch;
                    }
                    position += step;
                    if position >= next - 1.0e-8 {
                        position = next;
                    }
                }
                next -= length;
                position -= length;
                current = successors.get(&boundary_vertex_key(edge.end))
                    .and_then(|edges| edges.iter().copied().find(|&next| !visited[next]));
            }
        }
        contacts
    }
}

// TreeSupportLib 4.2.1, 0x107a80. Test the two oriented half-edges
// against the downward direction and its projection normal to the edge.
// A third vertex can be below the high endpoint of a sloping ridge.
fn workshop_lower_ridge(axis: Vec3, left: Vec3, right: Vec3) -> bool {
    let down = downward_normal();
    let projected = normalize(cross(cross(axis, down), axis));
    let side = |n, vertical| dot(cross(n, vertical), axis);
    let limit = 10.0_f64.to_radians().cos();
    side(left, down) > 0.0001 && side(right, down) < -0.0001
        && side(left, projected) > 0.0001 && side(right, projected) < -0.0001
        && dot(cross(left, right), axis) >= 0.0
        && (172.0_f64.to_radians().cos()..=limit).contains(&dot(left, right))
        && [left, right].into_iter().all(|n| {
            dot(n, projected).abs() <= limit && dot(n, down) <= 3.0_f64.to_radians().cos()
        })
}

fn workshop_lowest_edges(
    model: &Mesh,
    config: &SupportConfig,
    workshop: &WorkshopSupportConfig,
    lowest_vertices: &[CandidateContact],
) -> Vec<CandidateContact> {
    struct Edge {
        start: Vec3,
        end: Vec3,
        face: usize,
        opposite_face: Option<usize>,
        face_count: usize,
    }

    let max_slope = 10.0_f64.to_radians().sin();
    let pitch = workshop.lowest_anchor_distance_mm;
    let minimum_length = workshop.min_support_line_length_mm.max(pitch);
    let minimum_spacing = pitch.min(workshop.anchor_distance_mm);
    let mut surface = None;
    let mut edges = HashMap::<_, Edge>::new();
    for (face, &triangle) in model.triangles.iter().enumerate() {
        if face % 4096 == 0 && super::live::is_cancelled() {
            return Vec::new();
        }
        let [a, b, c] = triangle.0;
        for (start, end) in [(a, b), (b, c), (c, a)] {
            let length = distance(start, end);
            if length <= minimum_length
                || (start.z - end.z).abs() > length * max_slope
                || start.z.max(end.z) <= effective_tip_length(config)
            {
                continue;
            }
            let a = boundary_vertex_key(start);
            let b = boundary_vertex_key(end);
            let key = [a.min(b), a.max(b)];
            edges.entry(key).and_modify(|edge| {
                edge.face_count += 1;
                if boundary_vertex_key(edge.end) == a {
                    edge.opposite_face = Some(face);
                }
            }).or_insert(Edge {
                start, end, face, opposite_face: None, face_count: 1,
            });
        }
    }

    let mut edges = edges.into_iter().filter(|(_, edge)| {
        edge.face_count == 2 && edge.opposite_face.is_some()
    }).collect::<Vec<_>>();
    edges.sort_by_key(|(key, edge)| (edge.face, *key));
    let mut contacts = Vec::new();
    let minima = lowest_vertices.iter().map(|contact| {
        let [x, y, z] = contact.point.contact_mm;
        boundary_vertex_key(Vec3 { x, y, z })
    }).collect::<HashSet<_>>();
    for (_, edge) in edges {
        let opposite = edge.opposite_face.unwrap();
        let first = model.triangles[edge.face];
        let second = model.triangles[opposite];
        if triangle_area(first) < 0.01 || triangle_area(second) < 0.01 {
            continue;
        }
        let first_normal = triangle_normal(first);
        let opposite_normal = triangle_normal(second);
        let vector = edge.end - edge.start;
        if !workshop_lower_ridge(normalize(vector), first_normal, opposite_normal) {
            continue;
        }
        let normal = add_scaled(first_normal, opposite_normal - first_normal, 0.5);
        let length = distance(edge.start, edge.end);
        let span = length - pitch;
        // The lowest-line pass trims half a pitch from each end, subdivides
        // the remainder at approximately 0.3 pitches, and skips neighbours.
        let divisions = (span / (pitch * 0.3) + 1.0e-8).floor() as usize + 1;
        let step = span / divisions as f64;
        let stride = (minimum_spacing / step).ceil() as usize;
        let line_start = contacts.len();
        // 0x111660 includes both ends of the trimmed segment. At a local
        // minimum the vertex pass has already occupied the first sample.
        let level = (edge.end.z - edge.start.z).abs() <= 0.00005;
        let occupied = |p| level || minima.contains(&boundary_vertex_key(p));
        let begin = usize::from(occupied(edge.start));
        let end = divisions + usize::from(!occupied(edge.end));
        for i in (begin..end).step_by(stride.max(1)) {
            let p = add_scaled(edge.start, vector, (pitch * 0.5 + step * i as f64) / length);
            if p.z <= effective_tip_length(config) {
                continue;
            }
            contacts.push(CandidateContact {
                point: SupportPoint {
                    contact_mm: [p.x, p.y, p.z],
                    base_z_mm: None,
                    surface_normal: None,
                    profile: None,
                },
                surface_normal: normal,
                automatic: true,
                kind: ContactKind::LowestLine,
                mandatory: false,
                risk: 2.1,
            });
        }
        if workshop.reinforce_lowest_lines && workshop.reinforce_radius_mm > 0.0 {
            let surface = surface.get_or_insert_with(|| super::spatial::TriangleIndex::new(model));
            let reinforcement = sampling::reinforce_line(
                surface, edge.start, edge.end, workshop, effective_tip_length(config),
                &contacts[line_start..],
            );
            contacts.extend(reinforcement);
        }
    }
    contacts
}

fn workshop_lowest_vertices(
    model: &Mesh,
    workshop: &WorkshopSupportConfig,
) -> Vec<CandidateContact> {
    struct Vertex {
        point: Vec3,
        normal: Vec3,
        has_lower_neighbour: bool,
        has_higher_neighbour: bool,
    }

    const Z_TOLERANCE_MM: f64 = 0.00005;
    let mut vertices = HashMap::new();
    for (index, triangle) in model.triangles.iter().enumerate() {
        if index % 4096 == 0 && super::live::is_cancelled() {
            return Vec::new();
        }
        let normal = triangle_normal(*triangle);
        for i in 0..3 {
            let point = triangle.0[i];
            let a = triangle.0[(i + 1) % 3].z;
            let b = triangle.0[(i + 2) % 3].z;
            let vertex = vertices.entry(boundary_vertex_key(point)).or_insert(Vertex {
                point,
                normal: Vec3::default(),
                has_lower_neighbour: false,
                has_higher_neighbour: false,
            });
            vertex.has_lower_neighbour |= a.min(b) < point.z - Z_TOLERANCE_MM;
            vertex.has_higher_neighbour |= a.max(b) > point.z + Z_TOLERANCE_MM;
            // attr 5 uses the unit sum of incident unit face normals. Taking
            // only the steepest face biases the tip on a rounded rim.
            vertex.normal = add_scaled(vertex.normal, normal, 1.0);
        }
    }

    // Workshop first visits lowest vertices of the welded mesh. Consolidate
    // the local minima at the preset's separate lowest-anchor spacing.
    let mut contacts: Vec<_> = vertices.into_values()
        .filter(|v| !v.has_lower_neighbour && v.has_higher_neighbour)
        .map(|mut v| {
            v.normal = normalize(v.normal);
            v
        })
        .filter(|v| v.normal.z < -75.0_f64.to_radians().cos())
        .map(|v| CandidateContact {
            point: SupportPoint {
                contact_mm: [v.point.x, v.point.y, v.point.z],
                base_z_mm: None,
                surface_normal: None,
                profile: None,
            },
            surface_normal: v.normal,
            automatic: true,
            kind: ContactKind::LowestVertex,
            mandatory: false,
            risk: 2.0,
        })
        .collect();
    contacts.sort_by(|a, b| {
        let [ax, ay, az] = a.point.contact_mm;
        let [bx, by, bz] = b.point.contact_mm;
        az.total_cmp(&bz).then(ax.total_cmp(&bx)).then(ay.total_cmp(&by))
    });
    separate_contacts(contacts, workshop.lowest_anchor_distance_mm.max(0.1), ContactSeparation::Spatial)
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

fn contact_risk(
    point: Vec3,
    normal: Vec3,
    wall_index: Option<&super::spatial::TriangleIndex<'_>>,
    minimum_wall_thickness: f64,
    severity: f64,
    global_load_factor: f64,
) -> f64 {
    let fragile = wall_index.is_some_and(|index| {
        let start = add_scaled(point, normal, -1.0e-4);
        let end = add_scaled(point, normal, -minimum_wall_thickness);
        index.any_hit(start, end, 0.0, |triangle| segment_intersects_triangle(start, end, triangle))
    });
    if fragile {
        -0.5
    } else {
        (severity + global_load_factor * 0.25).clamp(0.0, 2.0)
    }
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
    let boundary = (config.workshop.is_some() || config.contact_offset_mm > 0.0 || config.edge_reinforcement)
        .then(|| ContactBoundary::new(model, threshold, pitch.max(config.contact_offset_mm)));
    let wall_index = config
        .detect_thin_features
        .then(|| super::spatial::TriangleIndex::new(model));
    let area = if let (Some(boundary), Some(workshop)) = (&boundary, &config.workshop) {
        sampling::area_contacts(model, config, boundary, workshop)
            .into_iter()
            .map(|(point, normal)| {
                let risk = contact_risk(
                    point, normal, wall_index.as_ref(), config.minimum_wall_thickness_mm,
                    overhang_severity(normal.z, threshold), global_load_factor,
                );
                (point, normal, risk)
            })
            .collect()
    } else {
        grid_contacts(model, config, global_load_factor, boundary.as_ref(), wall_index.as_ref())
    };
    let mut contacts = area
        .into_iter()
        .map(|(p, surface_normal, risk)| CandidateContact {
            point: SupportPoint {
                contact_mm: [p.x, p.y, p.z],
                base_z_mm: None,
                surface_normal: None,
                profile: None,
            },
            surface_normal,
            automatic: true,
            kind: ContactKind::Regular,
            mandatory: false,
            risk,
        })
        .collect::<Vec<_>>();
    if let (Some(boundary), Some(workshop)) = (&boundary, &config.workshop) {
        let index = super::spatial::TriangleIndex::new(model);
        contacts.extend(boundary.sample(&index, config, workshop.border_anchor_distance_mm.max(0.1)));
        contacts.extend(boundary.bridge_samples(model, &index, config, workshop));
        let vertices = if workshop.reinforce_lowest_points {
            workshop_lowest_vertices(model, workshop)
        } else {
            Vec::new()
        };
        contacts.extend(workshop_lowest_edges(model, config, workshop, &vertices));
        contacts.extend(vertices);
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

fn grid_contacts(
    model: &Mesh,
    config: &SupportConfig,
    global_load_factor: f64,
    boundary: Option<&ContactBoundary>,
    wall_index: Option<&super::spatial::TriangleIndex<'_>>,
) -> Vec<(Vec3, Vec3, f64)> {
    let threshold = -config.overhang_angle_deg.to_radians().cos();
    let pitch = effective_contact_spacing(config);
    let origin = model.bounds().0;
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
                if boundary.is_some_and(|b| b.within(p, config.contact_offset_mm))
                {
                    continue;
                }
                let near_edge = boundary.is_some_and(|b| {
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
                if sample_fraction(ix, iy, config.distribution_seed, 2) >= probability
                {
                    continue;
                }
                let risk = contact_risk(
                    p, normal, wall_index, config.minimum_wall_thickness_mm,
                    severity, global_load_factor,
                );
                grid.insert(key, (p, normal, risk));
            }
        }
    }
    grid.into_values().collect()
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

// A linked copy can move the outer bevel off the plate even when every
// trunk still fits. Keep the root positions to rebuild just the raft and
// perforations in the copy's coordinates using the normal outline rules.
#[derive(Debug, Clone)]
pub(super) struct RaftPlan {
    first: usize,
    columns: Vec<SupportColumn>,
}

impl RaftPlan {
    pub(super) fn bytes(&self) -> usize {
        self.columns.capacity() * size_of::<SupportColumn>()
    }

    pub(super) fn transform(&mut self, place: impl Fn(f64, f64) -> [f64; 2]) {
        for column in &mut self.columns {
            let p = &mut column.center;
            [p.x, p.y] = place(p.x, p.y);
        }
    }

    pub(super) fn outside(&self, triangles: &[Triangle], build: [f64; 3]) -> bool {
        triangles[self.first..].iter().flat_map(|t| t.0)
            .any(|p| p.x.abs() > build[0] * 0.5 || p.y.abs() > build[1] * 0.5)
    }

    pub(super) fn rebuild(
        &self, triangles: &mut Vec<Triangle>, config: &super::SlicerConfig,
    ) -> Result<Vec<RaftHole>> {
        triangles.truncate(self.first);
        let roots: Vec<_> = self.columns.iter()
            .map(|column| Vec2 { x: column.center.x, y: column.center.y }).collect();
        let workshop = config.supports.workshop.as_ref().expect("Workshop raft profile");
        append_root_raft(triangles, &roots, &self.columns, &config.supports,
            workshop, config.machine.build_volume_mm)
    }
}

impl GeneratedSupports {
    pub(super) fn fit_raft(&mut self, config: &super::SlicerConfig) -> Result<()> {
        if let Some(plan) = &self.raft_plan
            && plan.outside(&self.mesh.triangles, config.machine.build_volume_mm)
        {
            self.raft_holes = plan.rebuild(&mut self.mesh.triangles, config)?;
        }
        Ok(())
    }
}

fn finish_platform(
    output: &mut Vec<Triangle>, model: &Mesh, columns: &[SupportColumn], config: &SupportConfig,
    build: [f64; 3], samples: &[Vec2],
) -> Result<(Vec<RaftHole>, usize)> {
    if config.base_type != SupportBaseType::Raft || columns.is_empty() {
        return Ok((Vec::new(), 0));
    }
    if config.workshop.as_ref().is_some_and(|w| w.base_plate_type == WorkshopBasePlateType::ProjectArea) {
        // Winding carries the projected openings as well as the perforations.
        // Keep this mesh separate from the positive-only tree primitives.
        let first = output.len();
        let holes = projection::append(output, model, columns, config, build, samples)?;
        for hole in holes { hole.append_walls(output); }
        return Ok((Vec::new(), output.len() - first));
    }
    let holes = append_support_platform(output, model, columns, config, build)?;
    Ok((holes, 0))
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
    if config.workshop.as_ref().is_some_and(|w| w.base_plate_type == WorkshopBasePlateType::ProjectArea) {
        return projection::append(output, model, columns, config, build_volume_mm, &[]);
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
    if let Some(workshop) = &config.workshop
        && (workshop.base_plate_type == WorkshopBasePlateType::Rectangle
            || (workshop.base_plate_type == WorkshopBasePlateType::ConvexHull
                && config.raft_shape == super::SupportRaftShape::ConvexHull))
    {
        let roots: Vec<_> = if columns.is_empty() {
            model.triangles.iter().flat_map(|t| t.0)
                .map(|p| Vec2 { x: p.x, y: p.y }).collect()
        } else {
            columns.iter().map(|c| Vec2 { x: c.center.x, y: c.center.y }).collect()
        };
        return append_root_raft(output, &roots, columns, config, workshop, build_volume_mm);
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

pub(super) fn workshop_raft_bevel(height: f64, angle_deg: f64) -> f64 {
    let run = height / angle_deg.to_radians().tan();
    if angle_deg > 0.0 && run >= 0.1 { run } else { 0.0 }
}

// A square join inserts a short edge tangent to the offset circle at
// each convex corner. Photon Workshop uses the hull of root centres.
fn workshop_square_offset(hull: &[Vec2], offset: f64, build: [f64; 3]) -> Vec<Vec2> {
    let normal = |a: Vec2, b: Vec2| {
        let [dx, dy] = [b.x - a.x, b.y - a.y];
        let length = dx.hypot(dy);
        Vec2 { x: dy / length, y: -dx / length }
    };
    (0..hull.len()).flat_map(|i| {
        let corner = hull[i];
        let p = normal(hull[(i + hull.len() - 1) % hull.len()], corner);
        let n = normal(corner, hull[(i + 1) % hull.len()]);
        let turn = (p.x * n.y - p.y * n.x).atan2(p.x * n.x + p.y * n.y);
        let d = (turn * 0.25).tan();
        [(p.x - p.y * d, p.y + p.x * d), (n.x + n.y * d, n.y - n.x * d)].map(|(x, y)| Vec2 {
            x: (corner.x + x * offset).clamp(-build[0] * 0.5, build[0] * 0.5),
            y: (corner.y + y * offset).clamp(-build[1] * 0.5, build[1] * 0.5),
        })
    }).collect()
}

fn workshop_raft_rectangle(roots: &[Vec2]) -> [Vec2; 4] {
    let (xmin, ymin, xmax, ymax) = roots.iter().fold(
        (f64::INFINITY, f64::INFINITY, f64::NEG_INFINITY, f64::NEG_INFINITY),
        |(xmin, ymin, xmax, ymax), p| {
            (xmin.min(p.x), ymin.min(p.y), xmax.max(p.x), ymax.max(p.y))
        },
    );
    let [left, right, front, back] = [xmin - 0.1, xmax + 0.1, ymin - 0.1, ymax + 0.1];
    [(left, front), (right, front), (right, back), (left, back)]
        .map(|(x, y)| Vec2 { x, y })
}

fn append_root_raft(
    output: &mut Vec<Triangle>,
    roots: &[Vec2],
    columns: &[SupportColumn],
    config: &SupportConfig,
    workshop: &WorkshopSupportConfig,
    build_volume_mm: [f64; 3],
) -> Result<Vec<RaftHole>> {
    let hull = convex_hull(roots);
    let lower_offset = workshop.base_plate_offset_mm + 0.1;
    let slope = workshop.base_plate_slope_deg;
    // FUN_180036bb0 / FUN_180039ed0 offset the upper ring only
    // when the slot projects at least 0.1 mm onto the XY plane.
    let bevel = workshop_raft_bevel(workshop.base_plate_height_mm, slope);
    let upper_offset = lower_offset + bevel;
    let outline = |offset| {
        if workshop.base_plate_type == WorkshopBasePlateType::ConvexHull && hull.len() >= 3 {
            workshop_square_offset(&hull, offset, build_volume_mm)
        } else {
            let rectangle = workshop_raft_rectangle(roots);
            workshop_square_offset(&rectangle, offset, build_volume_mm)
        }
    };
    append_workshop_raft(
        output, outline(upper_offset), outline(lower_offset), columns, config,
    )
}

fn append_workshop_raft(
    output: &mut Vec<Triangle>,
    top: Vec<Vec2>,
    bottom: Vec<Vec2>,
    columns: &[SupportColumn],
    config: &SupportConfig,
) -> Result<Vec<RaftHole>> {
    let height = config.platform_thickness_mm;
    let hole_outline = if signed_polygon_area(&top) <= signed_polygon_area(&bottom) {
        &top
    } else {
        &bottom
    };
    // A square join may collapse to one point at a nearly straight
    // corner or on the plate limit. A zero-length edge has no inward
    // normal and must not reject every hole in the plate. Rebuild the
    // half-planes from the distinct vertices in counter-clockwise order.
    let holes = workshop_perforations(&convex_hull(hole_outline), columns, config)?;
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
        if a != b {
            output.push(Triangle([a, b, c]));
        }
        if c != d {
            output.push(Triangle([a, c, d]));
        }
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
    append_raft_caps(output, std::slice::from_ref(&outer), holes, z, flip)
}

fn append_raft_caps(
    output: &mut Vec<Triangle>, outlines: &[impl AsRef<[Vec2]>],
    holes: &[RaftHole], z: f64, flip: bool,
) -> Result<()> {
    let mut edges = Vec::new();
    for contour in outlines.iter().map(AsRef::as_ref).chain(holes.iter().map(|hole| hole.contour.as_slice())) {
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
    // Test signed distances against each inward offset once per grid
    // point. The bound scales with edge length, including very short joins.
    let planes: Vec<_> = hull.iter().zip(hull.iter().cycle().skip(1))
        .filter_map(|(a, b)| {
            let (dx, dy) = (b.x - a.x, b.y - a.y);
            let length = dx.hypot(dy);
            (length > 1.0e-9).then_some((*a, dx, dy, length))
        })
        .collect();
    perforation_grid(hull, columns, config, |p, clearance| {
        planes.iter().all(|&(a, dx, dy, len)| {
            dx * (p.y - a.y) - dy * (p.x - a.x) >= len * clearance
        })
    })
}

fn perforation_grid(
    hull: &[Vec2], columns: &[SupportColumn], config: &SupportConfig,
    inside: impl Fn(Vec2, f64) -> bool,
) -> Result<Vec<RaftHole>> {
    let mut holes = Vec::new();
    let Some(workshop) = config.workshop.as_ref() else {
        return Ok(holes);
    };
    if !workshop.base_perforation_enabled || hull.len() < 3 {
        return Ok(holes);
    }
    let radius = workshop.base_hole_radius_mm;
    let interval = workshop.base_hole_interval_mm;
    let sides = workshop.base_hole_edge_number;
    let honeycomb = workshop.honeycomb_perforation && sides == 6;
    let sin_60 = 3.0_f64.sqrt() * 0.5;
    let pitch = if honeycomb {
        let x = 2.0 * radius * sin_60 + interval.max(0.001);
        [x, x * sin_60]
    } else {
        [2.0 * radius + interval; 2]
    };
    if pitch.iter().any(|&value| value <= 1.0e-6) {
        return Ok(holes);
    }
    let offsets: Vec<_> = (0..sides)
        .map(|i| {
            let angle = std::f64::consts::TAU * f64::from(i) / f64::from(sides);
            let (sin, cos) = angle.sin_cos();
            (radius * sin, radius * cos)
        })
        .collect();
    let (minimum, maximum) = hull.iter().fold(
        ([f64::INFINITY; 2], [f64::NEG_INFINITY; 2]),
        |(lo, hi), p| ([lo[0].min(p.x), lo[1].min(p.y)], [hi[0].max(p.x), hi[1].max(p.y)]),
    );
    let edge_clearance = if honeycomb { radius + interval * 0.5 } else { radius + 0.5 };
    // Standard Workshop perforations start from the padded AABB and
    // use square rows. The centre must clear the boundary and actual roots.
    let inset = if honeycomb { edge_clearance } else { -0.1 };
    let foot_clearance = if honeycomb {
        config.base_diameter_mm * 0.5 + radius + interval
    } else {
        radius
    };
    let cell = |x: f64, y: f64| {
        GridKey((x / foot_clearance).floor() as i64, (y / foot_clearance).floor() as i64)
    };
    let mut feet = HashMap::<GridKey, Vec<Vec3>>::new();
    for column in columns {
        let p = column.center;
        feet.entry(cell(p.x, p.y)).or_default().push(p);
    }
    let mut row = 0usize;
    let mut y = minimum[1] + inset;
    while y <= maximum[1] - inset + 1.0e-9 {
        super::live::check_cancelled()?;
        let mut x = minimum[0] + inset;
        if honeycomb && row % 2 != 0 {
            x += pitch[0] * 0.5;
        }
        while x <= maximum[0] - inset + 1.0e-9 {
            if inside(Vec2 { x, y }, edge_clearance) {
                let GridKey(i, j) = cell(x, y);
                let covered = (-1..=1).any(|dx| (-1..=1).any(|dy| {
                    feet.get(&GridKey(i + dx, j + dy)).is_some_and(|bucket| {
                        bucket.iter().any(|p| (p.x - x).powi(2) + (p.y - y).powi(2) <= foot_clearance.powi(2))
                    })
                }));
                if !covered {
                    if holes.len() >= 12_000 {
                        return Err(Error::InvalidModel(
                            "support raft would exceed 12000 holes; increase hole radius or interval".into(),
                        ));
                    }
                    holes.push(RaftHole {
                        height: config.platform_thickness_mm,
                        contour: offsets.iter().map(|&(dx, dy)| Vec2 { x: x + dx, y: y + dy }).collect(),
                    });
                }
            }
            x += pitch[0];
        }
        row += 1;
        y += pitch[1];
    }
    Ok(holes)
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

fn for_each_workshop_brace(
    collision: &CollisionIndex<'_>,
    [left, right]: [SupportColumn; 2],
    config: &SupportConfig,
    mut emit: impl FnMut(Vec3, Vec3),
) -> bool {
    let workshop = config.workshop.as_ref().expect("Workshop bracing profile");
    let span = (right.center.x - left.center.x).hypot(right.center.y - left.center.y);
    if span <= 1.0e-9 {
        return false;
    }
    let radius = workshop.cross_width_mm * 0.5;
    let rise = span * workshop.cross_angle_deg.to_radians().tan();
    let top = left.top_z.min(right.top_z) - radius;
    let bottom = left.bottom_z.max(right.bottom_z) + radius;
    let mut low = (foundation_top(config) + workshop.cross_start_height_mm).max(bottom);
    // Each Workshop cell has two crossing members. The space after a
    // cell is measured from its upper endpoint, independently of the angle.
    let advance = (rise + workshop.cross_interval_mm)
        .max(workshop.cross_width_mm)
        .max(0.05);
    let mut emitted = false;
    while low + rise <= top {
        let high = low + rise;
        for (start_z, end_z) in [(low, high), (high, low)] {
            let start = Vec3 { z: start_z, ..left.center };
            let end = Vec3 { z: end_z, ..right.center };
            if collision.capsule_clear(start, end, radius) {
                emit(start, end);
                emitted = true;
            }
            // At 0 degrees the two members coincide.
            if rise < 1.0e-7 {
                break;
            }
        }
        low += advance;
    }
    emitted
}

fn append_reinforcements(
    output: &mut Vec<Triangle>,
    model: &Mesh,
    columns: &[SupportColumn],
    config: &SupportConfig,
) -> Vec<u8> {
    if columns.len() < 2 {
        return Vec::new();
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
    let brace_collision_radius = brace_thickness * std::f64::consts::FRAC_1_SQRT_2;
    for (_, first, second, bottom, top) in candidates {
        // A sparse degree-two graph stabilizes rows of pillars without
        // generating a dense cage which is difficult to remove after print.
        if degree[first] >= 2 || degree[second] >= 2 {
            continue;
        }
        if let Some(workshop) = &config.workshop {
            let radius = workshop.cross_width_mm * 0.5;
            let sides = section_sides(config);
            if for_each_workshop_brace(
                &collision,
                [columns[first], columns[second]],
                config,
                |start, end| append_workshop_strut(output, start, end, radius, radius, sides),
            ) {
                degree[first] += 1;
                degree[second] += 1;
            }
            continue;
        }
        let span_height = top - bottom;
        let horizontal_span = (columns[first].center.x - columns[second].center.x)
            .hypot(columns[first].center.y - columns[second].center.y);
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
    degree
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
    nearest_surface(index, contact, tolerance).map(|(_, normal)| normal)
}

fn nearest_surface(
    index: &super::spatial::TriangleIndex<'_>,
    contact: Vec3,
    tolerance: f64,
) -> Option<(f64, Vec3)> {
    let mut nearest = None::<(f64, Vec3)>;
    index.any_hit(contact, contact, tolerance, |triangle| {
        let distance = point_triangle_distance_squared(contact, triangle);
        if distance <= tolerance * tolerance && nearest.is_none_or(|old| distance < old.0) {
            nearest = Some((distance, triangle_normal(triangle)));
        }
        false
    });
    nearest
}

pub(super) fn recover_legacy_manual_lift(mesh: &Mesh, points: &mut [SupportPoint], lift: f64) -> usize {
    let index = super::spatial::TriangleIndex::new(mesh);
    let mut fixed = 0;
    for point in points.iter_mut().filter(|point| point.surface_normal.is_none()) {
        let [x, y, z] = point.contact_mm;
        let old = nearest_surface(&index, Vec3 { x, y, z }, 0.05);
        let corrected = nearest_surface(&index, Vec3 { x, y, z: z - lift }, 0.05);
        if corrected.is_some_and(|(distance, _)| old.is_none_or(|old| distance + 1.0e-8 < old.0)) {
            point.contact_mm[2] -= lift;
            if let Some(base) = point.base_z_mm.as_mut() && *base > lift {
                *base -= lift;
            }
            fixed += 1;
        }
    }
    fixed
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

pub(super) fn vertical_intersection(triangle: Triangle, x: f64, y: f64) -> Option<f64> {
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

fn find_manual_shoulder_joint(
    collision: &CollisionIndex<'_>,
    shoulder: Vec3,
    normal: Vec3,
    config: &SupportConfig,
    build_volume_mm: [f64; 3],
    base_z: f64,
) -> Option<Vec3> {
    // Take a short branch away from the surface before dropping a vertical
    // trunk. A sloped trunk ending at the original shoulder can still hit
    // the part immediately below it.
    let base_top = base_z + config.base_height_mm;
    let angle = config.workshop.as_ref().map_or(45.0, |workshop| workshop.branch_min_angle_deg);
    let slope = angle.clamp(15.0, 75.0).to_radians().tan();
    let reach = ((shoulder.z - base_top - 0.25) / slope)
        .min(config.maximum_unsupported_length_mm);
    if reach <= 0.0 {
        return None;
    }
    let radius = config.trunk_diameter_mm * 0.5 + config.collision_clearance_mm;
    let base_radius = config.base_diameter_mm * 0.5;
    let heading = normal.y.atan2(normal.x);
    let step = (radius * 0.5).max(0.25).max(reach / 32.0);
    let rings = (reach / step).ceil() as usize;
    for ring in 1..=rings {
        let offset = (ring as f64 * step).min(reach);
        for sector in [0, 1, -1, 2, -2, 3, -3, 4, -4, 5, -5, 6, -6, 7, -7, 8] {
            let angle = heading + f64::from(sector) * std::f64::consts::TAU / 16.0;
            let joint = Vec3 {
                x: shoulder.x + offset * angle.cos(),
                y: shoulder.y + offset * angle.sin(),
                z: shoulder.z - offset * slope,
            };
            if joint.x.abs() + base_radius > build_volume_mm[0] * 0.5 ||
                joint.y.abs() + base_radius > build_volume_mm[1] * 0.5
            {
                continue;
            }
            if collision.capsule_clear(shoulder, joint, radius) &&
                collision.capsule_clear(joint, Vec3 { z: base_top, ..joint }, radius)
            {
                return Some(joint);
            }
        }
    }
    None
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
    joint: Option<Vec3>,
) {
    let sides = section_sides(config);
    let base_radius = config.base_diameter_mm * 0.5;
    let trunk_radius = config.trunk_diameter_mm * 0.5;
    let lower_radius = (trunk_radius * (1.0 + config.pillar_taper)).min(base_radius);
    let base_top = Vec3 {
        z: root.z + config.base_height_mm,
        ..root
    };
    let mut shoulder = contact_shoulder(contact, surface_normal, config);
    shoulder.z = shoulder.z.max(base_top.z);
    if let Some(w) = &config.workshop {
        let top = joint.unwrap_or(shoulder);
        let lower = w.trunk_bottom_width_mm * 0.5;
        let upper = w.trunk_top_width_mm * 0.5;
        let branch_start = w.branch_bottom_width_mm * 0.5;
        let branch_end = w.branch_top_width_mm * 0.5;
        append_workshop_ground(output, base_top, top, lower, upper, w, sides);
        if let Some(joint) = joint {
            append_workshop_strut(output, joint, shoulder, branch_start, branch_end, sides);
            append_workshop_joint(output, joint, upper.max(branch_start));
            append_workshop_joint(output, shoulder, branch_end);
        } else {
            append_workshop_joint(output, shoulder, upper.max(branch_end));
        }
    } else {
        let foot_bottom = raft_foot_bottom(root.z, config);
        let has_foot = base_top.z > root.z + 1.0e-9;
        if has_foot {
            append_tiered_solid(
                output,
                root.x,
                root.y,
                &[(foot_bottom, base_radius), (base_top.z, base_radius)],
                sides,
                0.0,
            );
        }
        let trunk_bottom = (foot_bottom < root.z).then(|| {
            if has_foot {
                base_top.z - SUPPORT_JOIN_OVERLAP_MM.min(config.base_height_mm * 0.25)
            } else {
                foot_bottom
            }
        });
        append_strut_profile(
            output,
            base_top,
            joint.unwrap_or(shoulder),
            &[(0.0, lower_radius), (1.0, trunk_radius)],
            sides,
            false,
            trunk_bottom,
        );
        if let Some(joint) = joint {
            append_strut(output, joint, shoulder, trunk_radius, trunk_radius, sides);
            append_sphere(output, joint, trunk_radius, sides);
        }
    }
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
    let lower_trunk_z = if base_on_platform {
        (base_z + config.base_height_mm).min(shoulder.z)
    } else {
        base_z
    };
    let upper_trunk_z = shoulder.z.max(lower_trunk_z);
    let trunk_radius = config.trunk_diameter_mm * 0.5;
    let tip_radius = config.tip_diameter_mm * 0.5;
    let tip_start_radius = (tip_radius
        + effective_tip_length(config) * config.tip_angle_deg.to_radians().tan())
    .min(trunk_radius)
    .max(tip_radius);
    let base_radius = config.base_diameter_mm * 0.5;
    if base_on_platform && uses_tree(config) && config.workshop.is_some() {
        append_inclined_pillar(
            output, Vec3 { z: base_z, ..shoulder }, contact, surface_normal, config, None,
        );
        return;
    }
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

    if !base_on_platform && let Some(w) = config.workshop.as_ref() {
        let base = Vec3 { z: base_z, ..shoulder };
        let available = shoulder.z - base_z;
        if available <= 1.0e-9 {
            return;
        }
        let small = contact.z - base_z <= w.max_small_pillar_height_mm;
        let length = w.bottom_length_mm.min(if small { available * 0.45 } else { available });
        let joint = Vec3 { z: base_z + length, ..base };
        let scale = w.auto_reduction_scale;
        let radius = |width| (if small { w.small_pillar_width_mm } else { width * scale }) * 0.5;
        let lower = radius(w.trunk_bottom_width_mm);
        let upper = radius(w.trunk_top_width_mm);
        let tip = WorkshopTip::new(w, radius(w.branch_top_width_mm), scale, true, small);
        let has_shaft = joint.z < shoulder.z - 1.0e-9;
        let link = WorkshopBottomLink::new(w, base, joint, if has_shaft { lower } else { upper }, scale, small, true);
        link.append(output, sides);
        if has_shaft {
            append_workshop_strut(output, joint, shoulder, lower, upper, sides);
            append_workshop_joint(output, joint, lower);
        }
        append_workshop_joint(output, shoulder, upper.max(tip.shoulder));
        tip.append(output, shoulder, contact, config.penetration_mm, sides);
        return;
    }

    let mut tiers = Vec::<(f64, f64)>::new();
    if base_on_platform {
        let foot_bottom = raft_foot_bottom(base_z, config);
        if lower_trunk_z > base_z + 1.0e-9 {
            if foot_bottom < base_z {
                tiers.push((foot_bottom, base_radius));
            }
            tiers.push((base_z, base_radius));
            tiers.push((lower_trunk_z, base_radius));
        } else if foot_bottom < base_z {
            tiers.push((foot_bottom, lower_radius));
        }
    } else {
        tiers.push((base_z, lower_radius));
    }
    if tiers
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
    if config.workshop.is_some() {
        append_workshop_joint(output, shoulder, tip_start_radius.max(trunk_radius));
    }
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
    loft_rings(output, &rings, bottom, top, sides);
}

fn loft_rings(
    output: &mut Vec<Triangle>, rings: &[Vec<Vec3>], bottom: Vec3, top: Vec3, sides: usize,
) {
    for pair in rings.windows(2) {
        for index in 0..sides {
            let next = (index + 1) % sides;
            output.push(Triangle([pair[0][index], pair[0][next], pair[1][next]]));
            output.push(Triangle([pair[0][index], pair[1][next], pair[1][index]]));
        }
    }
    for index in 0..sides {
        let next = (index + 1) % sides;
        output.push(Triangle([bottom, rings[0][next], rings[0][index]]));
        let last = rings.last().expect("pillar has rings");
        output.push(Triangle([top, last[index], last[next]]));
    }
}

pub(super) fn append_strut(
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
        None,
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
        output,
        start,
        end,
        &[(0.0, lower_radius), (1.0, upper_radius)],
        sides,
        true,
        None,
    );
}

struct WorkshopBottomLink {
    base: Vec3,
    joint: Vec3,
    embedded: Vec3,
    tip_radius: f64,
    surface_radius: f64,
    shaft_radius: f64,
    ball_radius: f64,
}

impl WorkshopBottomLink {
    fn new(
        w: &WorkshopSupportConfig,
        base: Vec3,
        joint: Vec3,
        shaft_radius: f64,
        scale: f64,
        small: bool,
        use_minimum: bool,
    ) -> Self {
        let axis = normalize(subtract(joint, base));
        let requested_depth = if small {
            w.small_pillar_width_mm * 0.5
        } else {
            w.bottom_distance_in_model_mm
        };
        let depth = requested_depth.min(if axis.z > 0.0 {
            (base.z / axis.z).max(0.0)
        } else {
            f64::INFINITY
        });
        let minimum = if use_minimum { w.min_contact_width_mm } else { 0.0 };
        let (surface_radius, tip_radius) = if small {
            (shaft_radius, shaft_radius * 0.5)
        } else {
            (
                (w.bottom_contact_width_mm * scale).max(minimum) * 0.5,
                (w.top_contact_width_mm * scale).max(minimum) * 0.15,
            )
        };
        Self {
            base,
            joint,
            embedded: add_scaled(base, axis, -depth),
            shaft_radius,
            tip_radius,
            surface_radius,
            ball_radius: if w.bottom_ball_contact {
                if small {
                    shaft_radius
                } else {
                    (surface_radius * (w.bottom_ball_diameter_mm / w.bottom_contact_width_mm))
                        .min(shaft_radius)
                }
            } else {
                0.0
            },
        }
    }

    fn append(&self, output: &mut Vec<Triangle>, sides: usize) {
        let length = distance(self.base, self.joint);
        if length <= 1.0e-9 {
            return;
        }
        let axis = normalize(subtract(self.joint, self.base));
        let mut start = self.embedded;
        if self.ball_radius > 0.0 {
            let center = add_scaled(self.embedded, axis, self.ball_radius);
            append_workshop_sphere(output, center, self.ball_radius);
            if dot(subtract(center, self.base), axis) < 0.0 {
                start = center;
            } else {
                start = self.base;
            }
        }
        let depth = distance(start, self.base);
        // Workshop has a narrow embedded tip and a second taper from the
        // surface contact to the full-width shaft at the lower junction.
        if depth > 1.0e-9 {
            append_strut_profile(
                output,
                start,
                self.joint,
                &[(0.0, self.tip_radius), (depth / (depth + length), self.surface_radius), (1.0, self.shaft_radius)],
                sides,
                true,
                None,
            );
        } else {
            append_workshop_strut(output, self.base, self.joint, self.surface_radius, self.shaft_radius, sides);
        }
    }
}

/// Sections start on local +X, then rotate through the shortest arc from +Z
/// to the segment direction, as in FUN_18004abb0.
fn shoulder_search_axes(direction: Vec3) -> (Vec3, Vec3) {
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

// The Workshop cylinder shader uses two cross products with the first
// non-parallel basis axis. For a unit vector, X and Y cover all cases.
// Factoring out the half-turn keeps the original ordering for even rings.
fn workshop_section_axes(direction: Vec3) -> (Vec3, Vec3) {
    let Vec3 { x, y, z } = direction;
    let v = normalize(if y * y + z * z > 0.001 {
        Vec3 { x: 0.0, y: z, z: -y }
    } else {
        Vec3 { x: -z, y: 0.0, z: x }
    });
    (cross(v, direction), v)
}

fn workshop_ring_phase(sides: usize) -> f64 {
    if sides % 2 == 0 { 0.0 } else { std::f64::consts::PI }
}

fn append_strut_profile(
    output: &mut Vec<Triangle>,
    start: Vec3,
    end: Vec3,
    profile: &[(f64, f64)],
    sides: usize,
    workshop: bool,
    bottom_plane_z: Option<f64>,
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
        (first, second, workshop_ring_phase(sides))
    } else {
        let first = normalize(cross(direction, reference));
        (first, normalize(cross(direction, first)), std::f64::consts::PI / sides as f64)
    };
    let ring = |center: Vec3, radius: f64| {
        (0..sides)
            .map(|index| {
                let angle = index as f64 * std::f64::consts::TAU / sides as f64 + phase;
                Vec3 {
                    x: center.x + radius * (first.x * angle.cos() + second.x * angle.sin()),
                    y: center.y + radius * (first.y * angle.cos() + second.y * angle.sin()),
                    z: center.z + radius * (first.z * angle.cos() + second.z * angle.sin()),
                }
            })
            .collect::<Vec<_>>()
    };
    let mut bottom = ring(start, profile[0].1);
    let mut cap_center = start;
    if let Some(z) = bottom_plane_z {
        // A flat start keeps even an inclined trunk's entire cap inside the base.
        cap_center.z = z;
        for vertex in &mut bottom {
            vertex.z = z;
        }
    }
    for index in 0..sides {
        let next = (index + 1) % sides;
        output.push(Triangle([cap_center, bottom[next], bottom[index]]));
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

pub(super) fn append_sphere(output: &mut Vec<Triangle>, center: Vec3, radius: f64, sides: usize) {
    append_sphere_sections(output, center, radius, sides, (sides / 2).max(4));
}

fn append_sphere_sections(
    output: &mut Vec<Triangle>,
    center: Vec3,
    radius: f64,
    sides: usize,
    latitudes: usize,
) {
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

pub(super) fn segment_triangle_distance_squared(start: Vec3, end: Vec3, triangle: Triangle) -> f64 {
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

pub(super) fn triangle_intersection_fraction(start: Vec3, end: Vec3, triangle: Triangle) -> Option<f64> {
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

pub(super) fn point_triangle_distance_squared(point: Vec3, triangle: Triangle) -> f64 {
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
        config.workshop.as_mut().unwrap().reinforce_lowest_points = false;
        let contacts = auto_contacts(&model, &config, 0.0);
        assert!(contacts.iter().filter(|contact| {
            let [x, y, z] = contact.point.contact_mm;
            (0.5 - 1.0e-6..=0.75 + 1.0e-6).contains(&x)
                && (0.5 - 1.0e-6..=19.5 + 1.0e-6).contains(&y)
                && (z - 5.0).abs() < 1.0e-6
        }).count() >= 8);

        let mut triangles = Vec::new();
        append_box_solid(
            &mut triangles,
            Vec3 { x: 0.0, y: 0.0, z: 5.0 },
            Vec3 { x: 0.3, y: 20.0, z: 6.0 },
        );
        let thin = auto_contacts(&Mesh { triangles }, &config, 0.0);
        assert!(thin.len() >= 8);
        assert!(thin.iter().all(|contact| {
            let [x, y, z] = contact.point.contact_mm;
            (0.0..=0.3).contains(&x) && (0.0..=20.0).contains(&y) && (z - 5.0).abs() < 1.0e-6
        }));
        config.workshop = None;
        assert!(auto_contacts(&model, &config, 0.0).is_empty());
    }

    #[test]
    fn workshop_lowest_edge_uses_measured_spacing_and_keeps_adjacent_raft_trees() {
        let points = [0.0, 20.0].into_iter().flat_map(|x| {
            [(0.0, 5.0), (4.0, 11.0), (-4.0, 11.0)]
                .map(|(y, z)| Vec3 { x, y, z })
        }).collect::<Vec<_>>();
        let faces = [
            [0, 2, 1], [0, 1, 4], [0, 4, 3], [1, 2, 5],
            [1, 5, 4], [2, 0, 3], [2, 3, 5], [3, 4, 5],
        ];
        let mesh = Mesh {
            triangles: faces.map(|face| Triangle(face.map(|i| points[i]))).into(),
        };
        let mut config = SupportConfig::heavy();
        config.enabled = true;
        let workshop = config.workshop.as_mut().unwrap();
        workshop.trunk_bottom_width_mm = 2.2;
        workshop.reinforce_lowest_points = false;
        workshop.reinforce_lowest_lines = false;
        let mut cache = SupportCache::default();
        let result = generate_supports_cached(
            &mesh, &config, [100.0, 100.0, 100.0], 0.05, None, &mut cache,
        ).unwrap();
        assert_eq!(result.count, 11);
        for i in 0..11 {
            let x = 25.0 / 21.0 + f64::from(i) * 37.0 / 21.0;
            assert!(result.automatic_points.iter().any(|point| {
                let [px, y, z] = point.contact_mm;
                (px - x).abs() < 1.0e-5 && y.abs() < 1.0e-6 && (z - 5.0).abs() < 1.0e-6
            }));
        }

        config.workshop.as_mut().unwrap().min_support_line_length_mm = 30.0;
        let filtered = generate_supports_cached(
            &mesh, &config, [100.0, 100.0, 100.0], 0.05, None, &mut cache,
        ).unwrap();
        assert_eq!(filtered.count, 0);
    }

    #[test]
    fn tapered_clearance_uses_the_local_radius_and_checks_the_interior() {
        let p = |x, y, z| Vec3 { x, y, z };
        let shaft = SupportSpan::tapered(p(0., 0., 0.), p(0., 0., 10.), 1.1, 0.8);
        let cross = |z| SupportSpan::new(p(-2., 1.1, z), p(2., 1.1, z), 0.2);
        for (z, hits) in [(0., true), (5., true), (10., false)] {
            assert_eq!(shaft.intersects(cross(z), 0.), hits);
            assert_eq!(cross(z).intersects(shaft, 0.), hits);
        }
        let mesh = Mesh { triangles: vec![Triangle([p(-1., 1., 9.), p(1., 1., 9.), p(0., 2., 9.)])] };
        let index = CollisionIndex::new(&mesh);
        assert!(index.tapered_shaft_clear(shaft.start, shaft.end, [1.1, 0.8], false));
        assert!(!index.tapered_shaft_clear(shaft.start, shaft.end, [0.8, 1.1], false));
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
    fn neighbouring_trunks_can_join_on_a_common_raft_without_exempting_arms() {
        let mut config = SupportConfig::named_preset("heavy").unwrap();
        let base = Vec3 {
            z: foundation_top(&config),
            ..Vec3::default()
        };
        let shaft = |x| {
            let root = Vec3 { x, ..base };
            trunk_spans(root, Vec3 { z: 8.0, ..root }, &config)[1]
        };
        let a = shaft(0.0);
        let b = shaft(1.3);
        assert!(shared_raft(&config));
        assert!(a.collides(b));
        assert!(a.on_common_raft(true).collides(b));
        assert!(!a.on_common_raft(true).collides(b.on_common_raft(true)));
        config
            .workshop
            .as_mut()
            .unwrap()
            .platform_connection_enabled = true;
        assert!(!shared_raft(&config));
        config
            .workshop
            .as_mut()
            .unwrap()
            .platform_connection_enabled = false;
        config.base_type = SupportBaseType::IndividualFeet;
        assert!(!shared_raft(&config));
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
            fixed_base_z: false,
            manual_root: None,
            manual_joint: None,
            adjusted_shoulder: None,
            ground_tip_clear: true,
            automatic: false,
            kind: ContactKind::Regular,
            mandatory: false,
            risk: 0.0,
        };
        let model = Mesh {
            triangles: Vec::new(),
        };
        let collision = CollisionIndex::new(&model);
        let workshop = config.workshop.as_ref().unwrap();
        let build = [200.0, 120.0, 100.0];
        let mut obstacles = SupportObstacles::default();
        let route = find_workshop_ground_route(
            0, anchor, workshop.min_spacing_from_model_mm, &config, build, &collision, &obstacles, 0.05,
        ).unwrap();
        assert_eq!(route.paths, [vec![shoulder]]);
        let mut output = Vec::new();
        emit_tree_route(
            &mut output,
            &route,
            &[anchor],
            &config,
            &collision,
        );
        let width = config.workshop.as_ref().unwrap().trunk_top_width_mm;
        for sign in [-1.0, 1.0] {
            let pole = Vec3 { z: shoulder.z + sign * width * 0.5, ..shoulder };
            assert!(output.iter().flat_map(|t| t.0).any(|p| distance(p, pole) < 1.0e-8));
        }

        obstacles.insert(SupportSpan::new(root, Vec3 { z: 2.0, ..root }, 0.8));
        let route = find_workshop_ground_route(
            0, anchor, workshop.min_spacing_from_model_mm, &config, build, &collision, &obstacles, 0.05,
        ).unwrap();
        let [joint, end] = route.paths[0].as_slice() else {
            panic!("a blocked vertical root needs one inclined branch");
        };
        let horizontal = (end.x - joint.x).hypot(end.y - joint.y);
        assert!((end.z - joint.z - horizontal).abs() < 1.0e-8);
        let length = distance(*end, *joint);
        assert!((length - length.round()).abs() < 1.0e-8);
    }

    #[test]
    fn workshop_model_roots_flare_from_the_surface_to_the_adaptive_shaft() {
        for config in [SupportConfig::medium(), SupportConfig::heavy()] {
            let config = config.with_workshop_parameters();
            let w = config.workshop.as_ref().unwrap();
            assert!(!w.bottom_ball_contact);
            let preview = preview_model_connection(&config).unwrap();
            let base = preview["base"].as_f64().unwrap();
            let points = preview["vertices"].as_array().unwrap();
            let has_ring = |z: f64, radius: f64| {
                points.chunks_exact(3).any(|p| {
                    let [x, y, height] = std::array::from_fn(|i| p[i].as_f64().unwrap());
                    (height - z).abs() < 1.0e-8 && (x.hypot(y) - radius).abs() < 1.0e-8
                })
            };
            // The six-mm preview leaves 1 mm for the shaft after the two
            // contact links, less than the configured trunk diameter.
            let scale = (1.0 / w.trunk_bottom_width_mm).max(0.5);
            let surface = (w.bottom_contact_width_mm * scale).max(w.min_contact_width_mm) * 0.5;
            let top_surface = (w.top_contact_width_mm * scale).max(w.min_contact_width_mm) * 0.5;
            assert!(has_ring(base - w.bottom_distance_in_model_mm, top_surface * 0.3));
            assert!(has_ring(base, surface));
            assert!(has_ring(base + w.bottom_length_mm, w.trunk_bottom_width_mm * scale * 0.5));

            let mut w = w.clone();
            w.bottom_ball_contact = true;
            let lower = Vec3 { z: base, ..Vec3::default() };
            let joint = Vec3 { z: base + w.bottom_length_mm, ..lower };
            let link = WorkshopBottomLink::new(&w, lower, joint, w.trunk_bottom_width_mm * 0.5, 1.0, false, true);
            let mut output = Vec::new();
            link.append(&mut output, section_sides(&config));
            let center = Vec3 { z: link.embedded.z + link.ball_radius, ..lower };
            assert!(output.iter().filter(|t| t.0.iter().all(|&p|
                (distance(center, p) - link.ball_radius).abs() < 1.0e-8)).count() > 100);
        }
    }

    fn model_root_fixture() -> super::super::workshop::TreeGroup {
        use super::super::workshop::{SupportTree, TreeEdge, TreeGroup, TreeNode};
        let nodes = [(5, [0.0, 0.0, 8.0]), (4, [1.0, 0.0, 10.0]), (3, [1.0, 0.0, 15.0])];
        let tree = SupportTree {
            id: 1,
            config_id: 0,
            support_tip_id: 1,
            is_valid: true,
            is_ground_tree: false,
            is_merge_from: false,
            is_merge_to: false,
            merge_to_tree_id: -1,
            node_map: nodes.into_iter().map(|(attribute, point)| {
                let id = i64::from(attribute);
                (id, TreeNode { id, attribute, point, extra: Default::default() })
            }).collect(),
            connects: [(5, 4), (4, 3)].map(|(parent, child)|
                TreeEdge { parent, child, extra: Default::default() }).into(),
            extra: Default::default(),
        };
        TreeGroup {
            base_config: 0,
            model_config_id: 0,
            config: serde_json::Value::Null,
            invert_matrix: [0.0; 16],
            tree_map: vec![(1, tree)],
            support_tip_map: Vec::new(),
            cross_bar_map: Vec::new(),
            project_points: serde_json::Value::Null,
            extra: Default::default(),
        }
    }

    #[test]
    fn short_and_reduced_supports_keep_the_printed_diameters() {
        let config = SupportConfig::named_preset("heavy").unwrap();
        let mut group = model_root_fixture();
        let tree = &mut group.tree_map[0].1;
        tree.node_map.push((0, super::super::workshop::TreeNode {
            id: 0, attribute: 0, point: [1.0, 0.0, 17.0], extra: Default::default(),
        }));
        tree.connects.push(super::super::workshop::TreeEdge {
            parent: 3, child: 0, extra: Default::default(),
        });
        tree.extra.insert("isAdaptivePara".into(), true.into());
        tree.extra.insert("upLinkScale".into(), 0.5.into());
        // Parameters from 13.11 (short internal column) and 9.11
        // (reduced branch on a ground tree). Values are full diameters.
        for (small, whole, reduction, contact, shaft) in [
            (true, 0.25, 0.90909088, 0.5, 0.5),
            (false, 0.5, 0.72727275, 0.35, 1.6 * 0.5 * 0.72727275),
        ] {
            let tree = &mut group.tree_map[0].1;
            tree.is_ground_tree = !small;
            tree.extra.insert("isSmallPillar".into(), small.into());
            tree.extra.insert("wholeScale".into(), whole.into());
            tree.extra.insert("retrogradeScale".into(), reduction.into());
            let result = render_saved_trees(
                &Mesh { triangles: Vec::new() }, &group, &config, [200.0, 120.0, 200.0],
                |[x, y, z]| Vec3 { x, y, z }, Vec::new(),
            ).unwrap();
            let width = |z: f64| {
                result.mesh.triangles.iter().flat_map(|t| t.0)
                    .filter(|p| (p.z - z).abs() < 1.0e-8)
                    .map(|p| 2.0 * (p.x - 1.0).hypot(p.y)).fold(0.0, f64::max)
            };
            assert!((width(17.0) - contact).abs() < 1.0e-7);
            assert!((width(15.0) - shaft).abs() < 1.0e-7);
        }
    }

    #[test]
    fn internal_profile_uses_shortest_link_and_limits_contact_balls() {
        let mut w = WorkshopSupportConfig::heavy();
        w.trunk_bottom_width_mm = 2.2;
        w.top_ball_contact = true;
        w.bottom_ball_contact = true;
        w.top_ball_diameter_mm = 5.0;
        w.bottom_ball_diameter_mm = 5.0;
        let at = |z| Vec3 { z, ..Default::default() };
        for (lengths, diameter) in [
            ([3.0, 6.0, 2.0], 1.6),
            ([1.3, 6.0, 2.0], 1.3),
            ([3.0, 1.4, 2.0], 1.4),
            ([3.0, 6.0, 1.2], 1.2),
            ([3.0, 0.5, 2.0], 1.1),
        ] {
            let [a, b, c] = lengths;
            let scale = workshop_model_scale(&w, at(0.0), at(a), at(a + b), at(a + b + c), false);
            assert!((scale * w.trunk_bottom_width_mm - diameter).abs() < 1.0e-8);
            let upper = WorkshopTip::new(&w, w.branch_top_width_mm * scale * 0.5, scale, true, false);
            let lower = WorkshopBottomLink::new(&w, at(2.0), at(2.0 + a), diameter * 0.5, scale, false, true);
            assert!((upper.ball * 2.0 - diameter).abs() < 1.0e-8);
            assert!((lower.ball_radius * 2.0 - diameter).abs() < 1.0e-8);
        }
    }

    #[test]
    fn workshop_restores_the_model_side_of_the_saved_root_edge() {
        let mut group = model_root_fixture();
        let point = |[x, y, z]: [f64; 3]| Vec3 { x, y, z };
        let root = point(group.tree_map[0].1.node_map[0].1.point);
        let upper = point(group.tree_map[0].1.node_map[2].1.point);
        let config = SupportConfig::medium();
        let w = config.workshop.as_ref().unwrap();
        let expected = (w.bottom_contact_width_mm * w.auto_reduction_scale).max(w.min_contact_width_mm) * 0.5;
        let geometry = render_saved_trees(&Mesh { triangles: Vec::new() }, &group, &config,
            [200.0, 120.0, 200.0], point, Vec::new()).unwrap();
        assert!(geometry.mesh.triangles.iter().flat_map(|t| t.0).any(|p|
            (distance(p, root) - expected).abs() < 1.0e-8));

        let tree = &mut group.tree_map[0].1;
        tree.is_ground_tree = true;
        tree.extra.insert("retrogradeScale".into(), serde_json::json!(0.5));
        let geometry = render_saved_trees(
            &Mesh { triangles: Vec::new() },
            &group,
            &config,
            [200.0, 120.0, 200.0],
            point,
            Vec::new(),
        ).unwrap();
        let upper_radius = geometry.mesh.triangles.iter().flat_map(|triangle| triangle.0)
            .filter(|point| point.z == upper.z)
            .map(|point| distance(point, upper))
            .fold(0.0, f64::max);
        assert!((upper_radius - w.trunk_top_width_mm * 0.25).abs() < 1.0e-8);
    }

    #[test]
    fn workshop_joint_is_a_closed_sphere_with_radial_shading() {
        let center = Vec3 { x: 2.0, y: 1.0, z: 5.0 };
        let mut triangles = Vec::new();
        append_workshop_joint(&mut triangles, center, 0.8);
        let normals = super::super::viewport_mesh::triangle_corner_normals(&triangles);
        let mut edges = HashMap::new();
        let key = |p: Vec3| [p.x.to_bits(), p.y.to_bits(), p.z.to_bits()];
        for (tri, shading) in triangles.iter().zip(normals) {
            assert!(triangle_area(*tri) > 1.0e-12);
            for (i, normal) in shading.iter().enumerate() {
                let p = tri.0[i];
                let radial = normalize(p - center);
                assert!((distance(p, center) - 0.8).abs() < 1.0e-9);
                assert!(dot(triangle_normal(*tri), radial) > 0.9);
                assert!(dot(*normal, radial) > 0.995);
                *edges.entry((key(p), key(tri.0[(i + 1) % 3]))).or_insert(0) += 1;
            }
        }
        for (&(a, b), &count) in &edges {
            assert_eq!(count, 1);
            assert_eq!(edges.get(&(b, a)), Some(&1));
        }
    }

    #[test]
    fn workshop_joint_matches_printed_sections_above_the_equator() {
        // Windows 01_16.11.pwsz, part 0, tree 7. A belt ends 0.078 mm
        // above the centre and exposes the narrow tip on all these layers.
        let mut triangles = Vec::new();
        let center = Vec3 { z: 3.01813675, ..Vec3::default() };
        append_workshop_joint(&mut triangles, center, 0.8);
        let layers = super::super::geometry::slice_support_mesh(
            &Mesh { triangles }, 0.05, 0.001, 0.02, &[],
        ).unwrap();
        for (index, expected) in [(62, 1.5717), (64, 1.5448), (67, 1.4207), (70, 1.2207)] {
            let layer = &layers[index];
            assert_eq!(layer.contours.len(), 1);
            let x = layer.contours[0].iter().map(|p| p.x);
            let width = x.clone().fold(f64::NEG_INFINITY, f64::max) - x.fold(f64::INFINITY, f64::min);
            assert!((width - expected).abs() < 0.0015, "layer {index} width {width}");
        }
    }

    #[test]
    fn inclined_workshop_cone_projects_the_same_meridian_at_both_ends() {
        let start = Vec3 { x: 1.0, y: 2.0, z: 3.0 };
        for axis in [
            Vec3 { x: 3.0, y: 4.0, z: 5.0 },
            Vec3 { x: 3.0, y: 4.0, z: -5.0 },
            Vec3 { x: 1.0, y: 0.0, z: 0.0 },
            Vec3 { x: 1.0, y: 0.01, z: 0.02 },
        ] {
            let mut mesh = Vec::new();
            let end = add_scaled(start, axis, 1.0);
            append_workshop_strut(&mut mesh, start, end, 0.8, 0.7, 6);
            let direction = normalize(axis);
            let reference = if axis.x == 1.0 {
                Vec3 { y: 1.0, ..Default::default() }
            } else {
                Vec3 { x: 1.0, ..Default::default() }
            };
            let u = normalize(add_scaled(reference, direction, -dot(direction, reference)));
            for (origin, radius) in [(start, 0.8), (end, 0.7)] {
                let target = add_scaled(origin, u, radius);
                assert!(mesh.iter().flat_map(|t| t.0).any(|p| distance(p, target) < 1.0e-8));
            }
            assert!(mesh.iter().all(|t| triangle_area(*t) > 1.0e-10));
        }
    }

    #[test]
    fn manual_workshop_tip_tapers_from_branch_width_with_or_without_an_arm() {
        let cfg = SupportConfig::medium().with_workshop_parameters();
        let w = cfg.workshop.as_ref().unwrap();
        let root = Vec3 { z: foundation_top(&cfg), ..Default::default() };
        let contact = Vec3 { z: 10.0, ..root };
        let shoulder = contact_shoulder(contact, downward_normal(), &cfg);
        for joint in [None, Some(Vec3 { x: 1.0, z: 5.0, ..root })] {
            let mut mesh = Vec::new();
            append_inclined_pillar(&mut mesh, root, contact, downward_normal(), &cfg, joint);
            let edges = mesh.iter().filter(|t| t.0.iter().any(|p| p.z == contact.z))
                .flat_map(|t| t.0).filter(|p| p.z == shoulder.z).collect::<Vec<_>>();
            assert!(!edges.is_empty());
            assert!(edges.iter().all(|p| (distance(*p, shoulder) - w.branch_top_width_mm * 0.5).abs() < 1.0e-8));
            let diameter = if joint.is_some() { w.branch_top_width_mm } else { w.trunk_top_width_mm };
            let pole = Vec3 { z: shoulder.z + diameter * 0.5, ..shoulder };
            assert!(mesh.iter().flat_map(|t| t.0).any(|p| distance(p, pole) < 1.0e-8));
        }
    }

    #[test]
    #[ignore = "requires test/test_first_print.pwscene"]
    fn charger_has_real_contacts_on_both_slot_lips_after_regeneration() {
        use crate::slicer::{WorkshopSupportSource, instance_config, prepare_uncached_model, workshop};
        let path = std::path::Path::new(env!("CARGO_MANIFEST_DIR")).join("test/test_first_print.pwscene");
        let scene = workshop::import_scene(&path).unwrap();
        let project = scene.project;
        let mut part = project.objects[5].clone();
        assert_eq!(scene.names[5], "Plastic_Insert_V6_Charger.stl");
        for i in [5, 9, 10] {
            let w = project.objects[i].supports.workshop.as_ref().unwrap();
            assert_eq!((w.trunk_bottom_width_mm, w.trunk_top_width_mm), (2.2, 1.6));
        }
        // Centre lines on the two rounded lips in the original build coordinates.
        let lips = [
            (Vec3 { x: -68.711, y: 17.943, z: 12.312 }, Vec3 { x: -65.072, y: 18.248, z: 9.197 }),
            (Vec3 { x: -64.047, y: 7.791, z: 25.706 }, Vec3 { x: -57.375, y: 8.349, z: 19.996 }),
        ];
        part.workshop_supports = Some(WorkshopSupportSource::Regenerate);
        for preset in ["heavy", "medium"] {
            part.supports = SupportConfig::named_preset(preset).unwrap();
            let config = instance_config(&project.config, &part).unwrap();
            let (model, generated) = prepare_uncached_model(&part, &config).unwrap();
            let surface = crate::slicer::spatial::TriangleIndex::new(&model.mesh);
            for (a, b) in lips {
                let mut hits = 0;
                for point in &generated.automatic_points {
                    let [x, y, z] = point.contact_mm;
                    let p = Vec3 { x, y, z };
                    if point_segment_distance_squared(p, a, b) < 0.35_f64.powi(2) {
                        assert!(surface.nearest_triangle(p, 0.001).1.is_some());
                        hits += 1;
                    }
                }
                assert!(hits >= 2, "{preset} has {hits} routed tips near {a:?}");
            }
            // The two openings flanking the centre bores, in build coordinates.
            // Check both the upper contact and a ring on the opposite lip.
            let windows = [
                (Vec3 { x: -71.10, y: 15.37, z: 15.05 }, Vec3 { x: -68.03, y: 16.63, z: 11.62 }),
                (Vec3 { x: -66.22, y: 10.20, z: 20.24 }, Vec3 { x: -63.24, y: 11.40, z: 16.84 }),
            ];
            let mut pinned = Vec::new();
            for (roof, lip) in windows {
                let point = generated.automatic_points.iter().find(|p| {
                    let [x, y, z] = p.contact_mm;
                    distance(Vec3 { x, y, z }, roof) < 0.6
                        && p.base_z_mm.is_some_and(|z| (z - lip.z).abs() < 0.4)
                }).unwrap_or_else(|| panic!("{preset} missing bridge at {roof:?}"));
                let [x, y, z] = point.contact_mm;
                assert!(surface.nearest_triangle(Vec3 { x, y, z }, 0.001).1.is_some());
                let base_z = point.base_z_mm.unwrap();
                let ring_vertices = generated.mesh.triangles.iter().flat_map(|t| t.0)
                    .filter(|&p| distance(p, lip) < 0.75 && (p.z - base_z).abs() < 0.25)
                    .count();
                assert!(ring_vertices >= 6, "{preset} missing lower link near {lip:?}");
                pinned.push(point.clone());
            }
            // Editing another point pins the remaining automatic contacts.
            let mut edit = part.supports.clone();
            edit.automatic_points = Some(pinned);
            let rerouted = generate_supports(&model.mesh, &edit, [200.0; 3], 0.05).unwrap();
            assert_eq!(rerouted.count, 2);
            assert!(rerouted.automatic_points.iter().all(|p| p.base_z_mm.is_some()));
            assert_eq!(rerouted.automatic_points.len(), 2);
            edit.manual_points = edit.automatic_points.take().unwrap();
            edit.auto_generate = false;
            let manual = generate_supports(&model.mesh, &edit, [200.0; 3], 0.05).unwrap();
            assert_eq!(manual.count, 2);
            // Regenerate an independently placed copy as well as the shared
            // source. An optional arm of an island tree used to take slot 2.
            let mut copy = project.objects[9].clone();
            copy.copy_source = None;
            copy.supports = part.supports.clone();
            copy.workshop_supports = Some(WorkshopSupportSource::Regenerate);
            let config = instance_config(&project.config, &copy).unwrap();
            let (_, shifted) = prepare_uncached_model(&copy, &config).unwrap();
            let offset = |i: usize| copy.transform.translation_mm[i] - part.transform.translation_mm[i];
            for (roof, lip) in windows {
                assert!(shifted.automatic_points.iter().any(|p| {
                    let [x, y, z] = p.contact_mm;
                    distance(Vec3 { x: x - offset(0), y: y - offset(1), z }, roof) < 1.1
                        && p.base_z_mm.is_some_and(|z| (z - lip.z).abs() < 0.6)
                }), "{preset} lost bridge near {roof:?} after translation");
            }
            let mut ground = part.supports.clone();
            ground.workshop.as_mut().unwrap().only_ground_supports = true;
            let ground = generate_supports(&model.mesh, &ground, [200.0; 3], 0.05).unwrap();
            assert!(ground.count > 0);
            assert!(ground.automatic_points.iter().all(|p| p.base_z_mm.is_none_or(|z| z == 0.0)));
        }
    }

    #[test]
    fn short_ground_preserves_the_preset_taper_on_a_three_interval_tree() {
        let config = SupportConfig::named_preset("heavy").unwrap();
        let z = 3.3732414;
        let p = Vec3 { x: 0.0, y: 0.0, z };
        let mut model = Mesh { triangles: Vec::new() };
        append_box_solid(&mut model.triangles,
            Vec3 { x: -2.0, y: -2.0, z }, Vec3 { x: 2.0, y: 2.0, z: z + 1.0 });
        let anchor = SupportAnchor {
            contact: p, surface_normal: downward_normal(), adjusted_shoulder: None,
            ground_tip_clear: true, base_z: foundation_top(&config), fixed_base_z: false,
            manual_root: None, manual_joint: None, automatic: true, kind: ContactKind::LowestVertex,
            mandatory: true, risk: 2.0,
        };
        let mut columns = Vec::new();
        let mut mesh = Vec::new();
        let routed = append_branch_forest(
            &mut mesh, &model, &[anchor], &config, [100.0; 3], 0.05, &mut columns, &mut Vec::new(),
        );
        assert_eq!(routed, (1, 1));
        assert_eq!(columns.len(), 1);
        let third = z / 3.0;
        assert!((columns[0].bottom_z - third).abs() < 1e-6);
        assert!((columns[0].top_z - 2.0 * third).abs() < 1e-6);
        let scale = third / 2.2;
        for (height, diameter) in [(third, 2.2), (2.0 * third, 1.6)] {
            let r = mesh.iter().flat_map(|t| t.0).filter(|v| (v.z - height).abs() < 1e-6)
                .map(|v| v.x.hypot(v.y)).fold(0.0, f64::max);
            assert!((r * 2.0 - diameter * scale).abs() < 1e-6, "r={r}");
        }
    }

    #[test]
    fn merged_arms_share_one_junction_and_drop_is_relative_to_carrier() {
        let config = SupportConfig::named_preset("heavy").unwrap();
        let model = Mesh { triangles: Vec::new() };
        let shoulders = [
            Vec3 { x: 0.0, y: 0.0, z: 20.0 },
            Vec3 { x: 3.0, y: 0.0, z: 15.0 },
            Vec3 { x: -3.0, y: 0.0, z: 24.0 },
        ];
        let anchors = shoulders.map(|s| SupportAnchor {
            contact: Vec3 { z: s.z + 2.0, ..s }, surface_normal: downward_normal(),
            adjusted_shoulder: Some(s), ground_tip_clear: true,
            base_z: foundation_top(&config), fixed_base_z: false,
            manual_root: None, manual_joint: None, automatic: true, kind: ContactKind::Regular,
            mandatory: false, risk: 1.0,
        });
        let merge = |drop| {
            let rules = crate::slicer::workshop::MergeRules {
                anchor_distance_mm: 3.0, minimum_branch_angle_deg: 45.0,
                maximum_branches: 8, merge_position_drop_mm: drop,
            };
            workshop_shared_junction(&rules, 0, &[0, 1, 2], &shoulders, &anchors, &config,
                [100.0; 3], &CollisionIndex::new(&model), &SupportObstacles::default(), 0.05).unwrap()
        };
        let route = merge(10.0);
        assert_eq!(route.paths.len(), 3);
        for (path, &i) in route.paths.iter().zip(&route.contact_indices) {
            assert_eq!(path[0], route.paths[0][0]);
            assert!((path[0].z - 12.0).abs() < 0.01);
            assert_eq!(path[1], shoulders[i]);
        }
        assert_eq!(merge(5.0).contact_indices, vec![0, 2]);
    }

    #[test]
    fn optional_merge_cannot_block_the_only_path_to_an_island() {
        let mut config = SupportConfig::heavy().with_workshop_parameters();
        let w = config.workshop.as_mut().unwrap();
        w.only_ground_supports = true;
        w.max_offset_from_contact_mm = 0.1;
        let mut model = Mesh { triangles: Vec::new() };
        let anchor = |x, z, mandatory| SupportAnchor {
            contact: Vec3 { x, y: 0.0, z },
            surface_normal: downward_normal(),
            adjusted_shoulder: None,
            ground_tip_clear: true,
            base_z: foundation_top(&config),
            fixed_base_z: false,
            manual_root: None,
            manual_joint: None,
            automatic: true,
            kind: ContactKind::LowestFace,
            mandatory,
            risk: 1.0,
        };
        // A diagonal joining the two lower tips crosses the only vertical
        // path to the top island, which is outside their merge radius.
        let island = anchor(0.0, 30.0, true);
        let left = anchor(-2.5, 14.0, false);
        let right = anchor(2.5, 14.0, false);
        for tip in [left, right, island] {
            let Vec3 { x, z, .. } = tip.contact;
            append_box_solid(
                &mut model.triangles,
                Vec3 { x: x - 0.3, y: -0.3, z },
                Vec3 { x: x + 0.3, y: 0.3, z: z + 1.0 },
            );
        }
        let run = |anchors: &[SupportAnchor]| {
            let mut columns = Vec::new();
            let mut points = Vec::new();
            let routed = append_branch_forest(
                &mut Vec::new(), &model, anchors, &config, [100.0; 3], 0.05,
                &mut columns, &mut points,
            );
            assert_eq!(points.len(), routed.0);
            (routed, columns.len())
        };
        assert_eq!(run(&[left, right]), ((2, 0), 1));
        assert_eq!(run(&[island, left, right]), ((3, 1), 3));
        assert_eq!(run(&[right, left, island]), ((3, 1), 3));
    }

    #[test]
    fn workshop_lowest_retry_keeps_the_trunk_clear_of_a_vertical_wall() {
        let mut config = SupportConfig::heavy().with_workshop_parameters();
        let w = config.workshop.as_mut().unwrap();
        w.min_spacing_from_model_mm = 0.5;
        w.max_offset_from_contact_mm = 0.1; // Only the vertical root can fit.
        w.only_ground_supports = true;
        let bottom_radius = w.trunk_bottom_width_mm * 0.5;
        let root = Vec3 { z: foundation_top(&config), ..Default::default() };
        let run = |kind, gap| {
            let mut model = Mesh { triangles: Vec::new() };
            append_box_solid(
                &mut model.triangles,
                Vec3 { x: bottom_radius + gap, y: -3.0, z: root.z },
                Vec3 { x: 4.0, y: 3.0, z: 7.0 },
            );
            let contact = SupportAnchor {
                kind,
                contact: Vec3 { z: 12.0, ..root },
                surface_normal: downward_normal(),
                base_z: root.z,
                fixed_base_z: false,
                manual_root: None,
                manual_joint: None,
                adjusted_shoulder: None,
                ground_tip_clear: true,
                automatic: true,
                mandatory: true,
                risk: 1.0,
            };
            let mut mesh = Vec::new();
            let (count, mandatory) = append_branch_forest(
                &mut mesh, &model, &[contact], &config, [100.0; 3], 0.05,
                &mut Vec::new(), &mut Vec::new(),
            );
            assert_eq!(mandatory, count);
            assert_eq!(mesh.is_empty(), count == 0);
            assert!(mesh.iter().flat_map(|t| t.0).all(|p| p.x < bottom_radius + gap));
            count
        };
        assert_eq!(run(ContactKind::Regular, 0.6), 1);
        assert_eq!(run(ContactKind::Regular, 0.2), 0);
        for kind in [ContactKind::LowestFace, ContactKind::LowestLine, ContactKind::LowestVertex] {
            assert_eq!(run(kind, 0.2), 1);
            assert_eq!(run(kind, 0.05), 0);
            assert_eq!(run(kind, -0.2), 0);
        }
        assert_eq!(config.workshop.unwrap().min_spacing_from_model_mm, 0.5);
    }

    #[test]
    fn workshop_short_filter_uses_projected_endpoints_and_the_sampling_class() {
        let mut w = SupportConfig::heavy().workshop.unwrap();
        w.remove_short_supports = true;
        w.short_support_length_mm = 1.0;
        let base = Vec3 { z: 8.0, ..Default::default() };
        let contact = Vec3 { z: 8.75, ..base };
        assert!(ContactKind::Regular.filter_model_link(&w, base, contact));
        for kind in [ContactKind::LowestFace, ContactKind::LowestLine, ContactKind::LowestVertex] {
            assert!(!kind.filter_model_link(&w, base, contact));
        }
        let inclined = Vec3 { x: 0.8, ..contact };
        assert!(!ContactKind::Regular.filter_model_link(&w, base, inclined));
        assert!(!ContactKind::Regular.filter_model_link(&w, base, Vec3 { z: 9.0, ..contact }));
        w.remove_short_supports = false;
        assert!(!ContactKind::Regular.filter_model_link(&w, base, contact));
    }

    #[test]
    fn bridge_rejects_a_rim_thinner_than_the_required_insertion() {
        let mut mesh = Mesh { triangles: Vec::new() };
        append_box_solid(&mut mesh.triangles,
            Vec3 { x: -1.0, y: -1.0, z: 8.98 },
            Vec3 { x: 1.0, y: 1.0, z: 9.0 },
        );
        let index = super::super::spatial::TriangleIndex::new(&mesh);
        let point = Vec3 { x: 0.1, y: 0.0, z: 9.0 };
        let joint = Vec3 { z: 10.0, ..point };
        assert!(has_embedding_depth(&index, point, joint, 0.01));
        assert!(!has_embedding_depth(&index, point, joint, 0.2));
    }

    #[test]
    fn narrow_lip_can_land_beside_an_empty_vertical_ray() {
        let mut cfg = SupportConfig::heavy().with_workshop_parameters();
        let contact = Vec3 { x: 0.0, y: 0.0, z: 12.0 };
        let normal = normalize(Vec3 { x: 1.0, y: 0.0, z: -1.0 });
        let anchor = SupportAnchor {
            contact, surface_normal: normal, adjusted_shoulder: None, ground_tip_clear: true,
            base_z: 0.0, fixed_base_z: false, manual_root: None, manual_joint: None,
            automatic: true, kind: ContactKind::NarrowBorder, mandatory: false, risk: 0.0,
        };
        let mut model = Mesh { triangles: Vec::new() };
        for z in [0.0, -5.8] {
            append_box_solid(&mut model.triangles,
                Vec3 { x: -0.85, y: -3.0, z }, Vec3 { x: 0.85, y: 3.0, z: z + 1.0 });
        }
        let tangent = Vec3 { x: -normal.z, y: 0.0, z: normal.x };
        for p in model.triangles.iter_mut().flat_map(|t| &mut t.0) {
            *p = add_scaled(add_scaled(Vec3 { y: p.y, ..contact }, tangent, p.x), normal, -p.z);
        }
        let index = CollisionIndex::new(&model);
        let shoulder = anchor.shoulder(&cfg);
        assert!(workshop_model_root_surface(&index, shoulder, 0.0, shoulder.z).is_none());
        let mut obstacles = SupportObstacles::default();
        let mut output = Vec::new();
        let route = |cfg: &SupportConfig, obstacles: &mut SupportObstacles, output: &mut Vec<Triangle>| {
            append_lip_model_root(output, anchor, cfg, &index, model.bounds().0.z, obstacles)
        };
        cfg.workshop.as_mut().unwrap().only_ground_supports = true;
        assert!(route(&cfg, &mut obstacles, &mut output).is_none());
        assert!(output.is_empty());
        cfg.workshop.as_mut().unwrap().only_ground_supports = false;
        let z = route(&cfg, &mut obstacles, &mut output).unwrap();
        let base = obstacles.spans[0].end;
        assert_eq!(base.z, z);
        assert!((dot(base - contact, normal) - 4.8).abs() < 1.0e-6);
        assert!(index.tree.nearest_triangle(base, 1.0e-5).1.is_some());
        assert!(dot(obstacles.spans[0].start - base, normal) > 0.0);
        assert!(output.iter().flat_map(|t| t.0).any(|p| dot(p - contact, normal) < -0.01));
        let original = output.len();
        assert!(route(&cfg, &mut obstacles, &mut output).is_none());
        assert_eq!(output.len(), original);
    }

    #[test]
    fn workshop_generates_model_roots_even_if_the_standard_tip_does_not_fit() {
        let mut config = SupportConfig::heavy();
        config.enabled = true;
        let workshop = config.workshop.as_mut().unwrap();
        workshop.trunk_bottom_width_mm = 2.2;
        workshop.min_contact_width_mm = 0.35;
        workshop.cross_connection_enabled = false;
        for (gap, below, lower_radius) in [(1.5, 0.75, 0.25), (2.5, 1.25, 0.25), (3.0, 0.5, 0.55), (5.0, 1.5, 0.75)] {
            let mut mesh = Mesh { triangles: Vec::new() };
            for z in [5.0, 10.0 + gap] {
                append_box_solid(&mut mesh.triangles,
                    Vec3 { x: -7.0, y: -7.0, z },
                    Vec3 { x: 7.0, y: 7.0, z: if z == 5.0 { 10.0 } else { z + 2.0 } });
            }
            config.automatic_points = Some(vec![SupportPoint {
                contact_mm: [0.0, 0.0, 10.0 + gap],
                base_z_mm: None,
                surface_normal: Some([0.0, 0.0, -1.0]),
                profile: None,
            }]);
            let generated = generate_supports(&mesh, &config, [100.0, 100.0, 100.0], 0.05).unwrap();
            assert_eq!(generated.count, 1, "gap {gap}");
            let vertices: Vec<_> = generated.mesh.triangles.iter().flat_map(|t| t.0).collect();
            assert!(vertices.iter().all(|p| p.z >= 9.75 - 1.0e-6), "gap {gap}");
            assert!(vertices.iter().any(|p| {
                (p.z - (10.0 + below)).abs() < 1.0e-6
                    && (p.x.hypot(p.y) - lower_radius).abs() < 1.0e-6
            }), "gap {gap}");
            if gap < 3.0 {
                for z in [10.0 + below, 10.0 + below + WORKSHOP_SMALL_PILLAR_OVERLAP_MM] {
                    let center = Vec3 { z, ..Vec3::default() };
                    let sphere = generated.mesh.triangles.iter().filter(|t| {
                        t.0.iter().all(|&p| (distance(center, p) - lower_radius).abs() < 1.0e-7)
                    }).count();
                    assert_eq!(sphere, 264, "gap {gap}, joint at {z}");
                }
            }

            for base_z in [None, Some(10.0), Some(9.0)] {
                let mut manual = config.clone();
                manual.auto_generate = false;
                manual.manual_points = manual.automatic_points.take().unwrap();
                manual.manual_points[0].base_z_mm = base_z;
                let result = generate_supports(&mesh, &manual, [100.0; 3], 0.05).unwrap();
                assert_eq!(result.count, usize::from(base_z != Some(9.0)), "gap {gap}, {base_z:?}");
                assert!(result.mesh.triangles.iter().flat_map(|t| t.0).all(|p| p.z >= 9.75 - 1.0e-6));
                if result.count > 0 {
                    assert!(result.mesh.triangles.iter().flat_map(|t| t.0).any(|p|
                        (p.z - (10.0 + below)).abs() < 1.0e-6
                            && (p.x.hypot(p.y) - lower_radius).abs() < 1.0e-6));
                }
            }

            let mut platform_only = config.clone();
            platform_only.workshop.as_mut().unwrap().only_ground_supports = true;
            let generated = generate_supports(&mesh, &platform_only, [100.0, 100.0, 100.0], 0.05).unwrap();
            assert_eq!(generated.count, 0, "ground-only gap {gap}");
        }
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
            fixed_base_z: false,
            manual_root: None,
            manual_joint: None,
            adjusted_shoulder: None,
            ground_tip_clear: true,
            automatic: false,
            kind: ContactKind::Regular,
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
        let workshop = config.workshop.as_ref().unwrap();
        let radius = workshop.trunk_top_width_mm.max(workshop.branch_bottom_width_mm) * 0.5;
        let direction = normalize(subtract(shoulder, join));
        assert!(
            output.iter().flat_map(|triangle| triangle.0).any(|point| {
                (distance(point, join) - radius).abs() < 1.0e-8
                    && dot(subtract(point, join), direction) < -1.0e-4
            })
        );
        assert!(output.iter().flat_map(|t| t.0).any(|point| {
            dot(subtract(point, shoulder), direction).abs() < 1.0e-8
                && (distance(point, shoulder) - workshop.branch_top_width_mm * 0.5).abs() < 1.0e-8
        }));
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
    fn manual_trunks_join_the_raft_without_faces_on_its_surface() {
        let config = SupportConfig {
            base_type: SupportBaseType::Raft,
            base_height_mm: 0.0,
            platform_thickness_mm: 0.8,
            ..SupportConfig::medium()
        };
        let raft_top = foundation_top(&config);
        let contact = Vec3 {
            x: 2.0,
            y: 0.0,
            z: 10.0,
        };
        let mut straight = Vec::new();
        let mut inclined = Vec::new();
        append_pillar(&mut straight, contact, raft_top, &config);
        append_inclined_pillar(
            &mut inclined,
            Vec3 {
                x: 0.0,
                y: 0.0,
                z: raft_top,
            },
            contact,
            downward_normal(),
            &config,
            None,
        );

        for triangles in [straight, inclined] {
            assert!(triangles.iter().any(|t| t.0.iter().all(|p| p.z == 0.0)));
            for triangle in triangles {
                assert!(triangle_area(triangle) > 1.0e-12);
                assert!(triangle.0.iter().all(|p| p.z >= 0.0));
                assert!(triangle.0.iter().any(|p| (p.z - raft_top).abs() > 1.0e-9));
            }
        }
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
    fn projection_keeps_inner_channels_and_disjoint_footprints() {
        let p = |x, y, z| Vec3 { x, y, z };
        let mut model = Mesh { triangles: Vec::new() };
        for (x0, x1, y0, y1) in [
            (-20., 20., -20., -12.), (-20., 20., 12., 20.),
            (-20., -12., -12., 12.), (12., 20., -12., 12.),
            (32., 40., -8., 8.),
        ] {
            append_box_solid(&mut model.triangles, p(x0, y0, 5.), p(x1, y1, 7.));
        }
        let mut config = SupportConfig::medium().with_workshop_parameters();
        let columns = [-15., 35.].map(|x| SupportColumn {
            center: p(x, 0., 0.), bottom_z: 0.5, top_z: 5.,
        });
        for slope in [60., 90.] {
            let w = config.workshop.as_mut().unwrap();
            w.base_plate_type = WorkshopBasePlateType::ProjectArea;
            w.base_plate_slope_deg = slope;
            let mut triangles = Vec::new();
            let (holes, base_count) = finish_platform(&mut triangles, &model, &columns, &config, [100.; 3], &[]).unwrap();
            assert!(holes.is_empty() && base_count == triangles.len());
            let layers = super::super::geometry::slice_support_base_contours(
                &Mesh { triangles }, 0.05, 0.001,
            ).unwrap();
            for layer in layers.iter().filter(|l| !l.contours.is_empty()) {
                let winding = |x| layer.contours.iter()
                    .filter(|ring| point_in_polygon(Vec2 { x, y: 0. }, ring))
                    .map(|ring| signed_polygon_area(ring).signum() as i32).sum::<i32>();
                assert_eq!(winding(0.), 0);
                assert_eq!(winding(26.), 0);
                assert_eq!(winding(-15.), 1);
                assert_eq!(winding(35.), 1);
                assert!(layer.contours.iter().filter(|c| signed_polygon_area(c) < 0.).count() > 1);
            }
            assert!(layers[0].area() > 0.);
        }
    }

    #[test]
    fn hollow_toggle_filters_cavity_faces_but_keeps_external_shelves() {
        let p = |x, y, z| Vec3 { x, y, z };
        let mut model = Mesh { triangles: Vec::new() };
        append_box_solid(&mut model.triangles, p(-10., -10., 5.), p(10., 10., 20.));
        let first = model.triangles.len();
        append_box_solid(&mut model.triangles, p(-8., -8., 8.), p(8., 8., 16.));
        for triangle in &mut model.triangles[first..] {
            triangle.0.swap(1, 2);
        }
        let mut cache = SupportCache::for_geometry(Some(first));
        let mut config = SupportConfig::named_preset("medium").unwrap();
        for enabled in [true, false, true] {
            config.workshop.as_mut().unwrap().support_inside_hollowed = enabled;
            let generated = generate_supports_cached(
                &model, &config, [100.; 3], 0.05, None, &mut cache,
            ).unwrap();
            assert!(generated.automatic_points.iter().any(|c| c.contact_mm[2] == 5.));
            assert_eq!(generated.automatic_points.iter().any(|c| c.contact_mm[2] == 16.), enabled);
        }
    }

    #[test]
    fn short_diagonal_model_link_retains_the_vertical_shaft() {
        let p = |x, y, z| Vec3 { x, y, z };
        let mut mesh = Mesh { triangles: Vec::new() };
        append_box_solid(&mut mesh.triangles, p(-5., -5., 1.), p(5., 5., 8.));
        for v in mesh.triangles.iter_mut().flat_map(|t| &mut t.0) {
            if v.z == 8. { v.z += v.x; }
        }
        let mut config = SupportConfig::named_preset("heavy").unwrap();
        config.auto_generate = false;
        config.add_manual_point([0., 0., 10.8], None);
        let w = config.workshop.as_mut().unwrap();
        w.max_offset_from_contact_mm = 2.;
        let result = generate_supports(&mesh, &config, [100.; 3], 0.05).unwrap();
        assert_eq!(result.count, 1);
        assert!(result.mesh.bounds().0.z > 7.0);
        // The small shaft is distinct from the inclined link at its foot.
        assert!(result.mesh.triangles.iter().any(|t| {
            t.0.iter().all(|v| (v.x.hypot(v.y) - 0.25).abs() < 1.0e-6)
                && (t.0[0].z - t.0[2].z).abs() > 0.1
        }));
    }

    #[test]
    fn collapsed_square_join_does_not_close_the_perforation_grid() {
        let config = SupportConfig::medium().with_workshop_parameters();
        let mut outline = vec![Vec2 { x: -20.0, y: -10.0 }, Vec2 { x: 20.0, y: -10.0 },
            Vec2 { x: 20.0, y: 10.0 }, Vec2 { x: -20.0, y: 10.0 }];
        let generate = |ring: Vec<Vec2>| {
            let mut triangles = Vec::new();
            let holes = append_workshop_raft(&mut triangles, ring.clone(), ring, &[], &config).unwrap();
            assert!(!holes.is_empty());
            assert!(triangles.iter().all(|t| triangle_area(*t) > 1.0e-12));
            holes.into_iter().map(|h| h.contour).collect::<Vec<_>>()
        };
        let expected = generate(outline.clone());
        outline.insert(2, outline[1]);
        assert_eq!(generate(outline.clone()), expected);
        outline.reverse();
        assert_eq!(generate(outline), expected);
    }

    #[test]
    fn plate_slope_and_platform_connection_have_distinct_dimensions() {
        assert!((workshop_raft_bevel(0.8, 30.0) - 0.8 * 3.0_f64.sqrt()).abs() < 1.0e-10);
        assert_eq!(workshop_raft_bevel(0.8, 85.0), 0.0);
        let mut w = SupportConfig::medium().workshop.unwrap();
        w.platform_connection_enabled = true;
        w.platform_connection_radius_mm = 7.0;
        w.platform_connection_height_mm = 0.8;
        w.platform_connection_slope_deg = 60.0;
        let tiers = workshop_ground_tiers(1.3, 10.0, 1.1, 0.8, &w);
        assert_eq!(tiers[0], (0.0, 3.5));
        assert!((tiers[1].1 - (3.5 + 0.8 / 3.0_f64.sqrt())).abs() < 1.0e-9);
        assert_eq!(tiers[2..], [(1.3, 1.1), (10.0, 0.8)]);
        w.platform_connection_enabled = false;
        assert_eq!(workshop_ground_tiers(0.5, 6.0, 1.1, 0.8, &w),
                   [(0.0, 1.1), (0.5, 1.1), (6.0, 0.8)]);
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
        assert!((holes[0].contour[0].x - first.x).abs() < 1.0e-8);
        assert!((holes[0].contour[0].y - first.y - radius).abs() < 1.0e-8);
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
    fn workshop_convex_raft_matches_wine_root_offset() {
        let config = SupportConfig::heavy().with_workshop_parameters();
        // Five ground roots from the regenerated 02.12.pwscene node 0.
        let roots = [
            (16.80545425415039, 9.19235610961914),
            (13.139727592468262, 10.068170547485352),
            (20.512027740478516, 9.258625984191895),
            (23.46938705444336, 10.35949993133545),
            (10.557206153869629, 11.399738311767578),
        ].map(|(x, y)| SupportColumn {
            center: Vec3 { x, y, z: 0.0 },
            bottom_z: 0.8,
            top_z: 5.0,
        });
        let mut mesh = Vec::new();
        append_support_platform(
            &mut mesh, &Mesh { triangles: Vec::new() }, &roots, &config, [100.0; 3],
        ).unwrap();
        let bounds_at = |z: f64| {
            mesh.iter().flat_map(|t| t.0).filter(|p| p.z == z)
                .fold((f64::INFINITY, f64::NEG_INFINITY), |(lo, hi), p| {
                    (lo.min(p.x), hi.max(p.x))
                })
        };
        let (bottom_lo, bottom_hi) = bounds_at(0.0);
        let (top_lo, top_hi) = bounds_at(config.platform_thickness_mm);
        for (observed, expected) in [(bottom_lo, 6.87876), (bottom_hi, 26.88210),
                                    (top_lo, 6.33070), (top_hi, 27.39057)] {
            assert!((observed - expected).abs() < 1.0e-4, "{observed} vs {expected}");
        }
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
            &[],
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
        let sides = section_sides(&config);
        let mut beams = triangles[6 * sides..].chunks_exact(4 * sides);
        let joint_heights: Vec<_> = beams.by_ref().map(|beam| beam[3 * sides].0[0].z).collect();
        assert!(beams.remainder().is_empty());
        assert!(joint_heights.len() > 2);
        let last = joint_heights.into_iter().max_by(f64::total_cmp).unwrap();
        let radius = config.workshop.as_ref().unwrap().cross_width_mm * 0.5;
        assert!((columns[1].top_z - last - radius).abs() < 1.0e-9);
        assert!(columns[1].top_z < original.top_z);
    }

    #[test]
    fn workshop_skips_a_companion_with_only_upper_connections() {
        let config = SupportConfig::medium().with_workshop_parameters();
        let column = SupportColumn {
            center: Vec3 { x: -3.0, y: 0.0, z: 0.0 },
            bottom_z: foundation_top(&config),
            top_z: 25.5,
        };
        let companion = SupportColumn {
            center: Vec3::default(),
            ..column
        };
        let [a, b, c, d] = [
            (-2.0, 0.0), (2.0, 0.0), (2.0, 19.5), (-2.0, 19.5),
        ].map(|(y, z)| Vec3 { x: -1.5, y, z });
        let model = Mesh {
            triangles: vec![Triangle([a, b, c]), Triangle([a, c, d])],
        };
        let mut allowed_braces = Vec::new();
        for_each_workshop_brace(
            &CollisionIndex::new(&model), [column, companion], &config,
            |start, end| allowed_braces.push(start.z.min(end.z)),
        );
        assert_eq!(allowed_braces.len(), 2);
        assert!(allowed_braces.iter().all(|&z| z > 19.0));

        let mut columns = vec![column];
        let mut triangles = Vec::new();
        // Width and depth leave only the unblocked vertical column at x = 0
        // inside the plate. Its two possible links are both near the top.
        append_single_tree_reinforcements(
            &mut triangles, &model, &mut columns, &[], &config, [8.0, 2.0, 100.0],
        );
        assert_eq!(columns.len(), 1);
        assert!(triangles.is_empty());
    }

    #[test]
    fn workshop_uses_existing_braced_trees_without_creating_companions() {
        let config = SupportConfig {
            base_type: SupportBaseType::IndividualFeet,
            ..SupportConfig::medium().with_workshop_parameters()
        };
        let model = Mesh { triangles: Vec::new() };
        let columns = [-2.5, 2.5].map(|x| SupportColumn {
            center: Vec3 { x, y: 0.0, z: 0.0 },
            bottom_z: 0.0,
            top_z: 35.0,
        });
        let core = SupportCore {
            triangles: Vec::new(),
            columns: columns.to_vec(),
            automatic_points: Vec::new(),
            count: 2,
            mandatory_routed: 2,
            mandatory_contact_count: 2,
            warnings: Vec::new(),
        };
        let mut braces = Vec::new();
        assert_eq!(append_reinforcements(&mut braces, &model, &columns, &config), [1, 1]);
        assert!(!braces.is_empty());
        let generated = finish_supports(&model, &config, [100.0, 100.0, 100.0], &core).unwrap();
        assert_eq!(generated.count, core.count);
        assert_eq!(generated.mesh.triangles.len(), braces.len());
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
                fixed_base_z: false,
                manual_root: None,
                manual_joint: None,
                adjusted_shoulder: None,
                ground_tip_clear: true,
                automatic: true,
                kind: ContactKind::Regular,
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
                fixed_base_z: false,
                manual_root: None,
                manual_joint: None,
                adjusted_shoulder: None,
                ground_tip_clear: true,
                automatic: true,
                kind: ContactKind::Regular,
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
            &mut Vec::new(),
        );
        assert_eq!(count.0, 2);
        assert!(!triangles.is_empty());
        assert!(triangles.iter().any(|triangle| {
            let [first, second, _] = triangle.0;
            (first.x - second.x).abs() > 1.0e-4 && (first.z - second.z).abs() > 1.0e-4
        }));
    }

    #[test]
    fn manual_branch_shares_a_shoulder_only_when_the_incline_allows_it() {
        let config = SupportConfig::medium();
        let model = Mesh {
            triangles: vec![horizontal_triangle(100.0, true)],
        };
        let anchor = |x, z| SupportAnchor {
            contact: Vec3 { x, y: 0.0, z },
            surface_normal: downward_normal(),
            base_z: foundation_top(&config),
            fixed_base_z: false,
            manual_root: None,
            manual_joint: None,
            adjusted_shoulder: None,
            ground_tip_clear: true,
            automatic: false,
            kind: ContactKind::Regular,
            mandatory: true,
            risk: 1.0,
        };
        for (height, expected_roots) in [(16.0, 1), (10.0, 2)] {
            let mut columns = Vec::new();
            let mut automatic = Vec::new();
            let counts = append_branch_forest(
                &mut Vec::new(),
                &model,
                &[anchor(0.0, 10.0), anchor(4.0, height)],
                &config,
                [100.0, 100.0, 150.0],
                0.05,
                &mut columns,
                &mut automatic,
            );
            assert_eq!(counts, (2, 2));
            assert_eq!(columns.len(), expected_roots);
            assert!(automatic.is_empty());
        }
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
            fixed_base_z: false,
            manual_root: None,
            manual_joint: None,
            adjusted_shoulder: None,
            ground_tip_clear: true,
            automatic: true,
            kind: ContactKind::Regular,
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
            &mut Vec::new(),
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
                surface_normal: None,
                profile: None,
            },
            surface_normal: downward_normal(),
            automatic: true,
            kind: ContactKind::Regular,
            mandatory: false,
            risk: 0.5,
        };
        let filtered = separate_contacts(vec![point(0.0), point(0.1), point(3.0)], 1.0, ContactSeparation::Planar);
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
                surface_normal: None,
                profile: None,
            },
            surface_normal: downward_normal(),
            automatic: true,
            kind: ContactKind::Regular,
            mandatory: false,
            risk: 0.5,
        };
        let clearance = (config.tip_diameter_mm * 0.5).max(0.3);
        let filtered = separate_contacts(
            vec![point(0.0), point(4.0), point(5.0)],
            config.base_diameter_mm + clearance,
            ContactSeparation::Planar,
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
