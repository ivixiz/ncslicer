//! Independent mesh-to-PWSZ slicer.
//!
//! The PWSZ container and vector layer encoder are based on the observable
//! Photon Workshop 4.1.8 file contract. STEP/IGES tessellation is delegated to
//! Gmsh; STL and the mesh subset of 3MF are decoded directly by this crate.

pub(crate) mod estimate;
mod ffi;
mod geometry;
mod import_parts;
pub mod live;
mod mesh;
mod parallel;
pub mod pcb;
mod render;
mod spatial;
mod support;
mod timing;
pub mod geometry_edit;
pub(crate) mod viewer_scene;
mod viewport_mesh;
pub mod workshop;
mod writer;

use std::{
    collections::{HashMap, HashSet},
    path::{Path, PathBuf},
};

use serde::{Deserialize, Serialize};

use crate::{Error, Result};

use self::{
    mesh::Mesh,
    render::RenderedImage,
    viewer_scene::{write_sliced_viewer_scene, write_viewer_scene},
    writer::{write_pwsz, write_pwsz_with_previews},
};

pub use ffi::{AnycubicSlicerConfig, AnycubicSupportPoint};

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct MachineConfig {
    pub name: String,
    pub resolution: [u32; 2],
    pub build_volume_mm: [f64; 3],
    pub pixel_size_um: [f64; 2],
    pub max_segments_per_layer: usize,
}

impl MachineConfig {
    /// Profile recovered from the supplied Photon Mono M7 Pro PWSZ sample.
    pub fn photon_mono_m7_pro() -> Self {
        Self {
            name: "Anycubic Photon Mono M7 Pro".into(),
            resolution: [13_312, 5_120],
            build_volume_mm: [223.64199829101563, 126.4800033569336, 230.0],
            pixel_size_um: [16.799999237060547, 24.799999237060547],
            max_segments_per_layer: 100_000,
        }
    }
}

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct MotionStep {
    pub height: f64,
    pub up_speed: f64,
    pub down_speed: f64,
}

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
#[serde(default)]
pub struct PrintConfig {
    pub layer_height_mm: f64,
    pub bottom_layers: u32,
    pub bottom_exposure_s: f64,
    pub exposure_s: f64,
    pub lift_height_mm: f64,
    pub lift_speed_mm_s: f64,
    pub off_time_s: f64,
    pub retract_speed_mm_s: Option<f64>,
    pub wait_before_lift_s: f64,
    pub wait_after_lift_s: f64,
    pub bottom_off_time_s: Option<f64>,
    pub bottom_wait_before_lift_s: f64,
    pub bottom_wait_after_lift_s: f64,
    pub two_stage_motion: bool,
    pub normal_motion: [MotionStep; 2],
    pub bottom_motion: [MotionStep; 2],
    pub transition_layers: u32,
    pub anti_alias: u32,
    pub random_erode_shell: bool,
    pub shrinkage_scale: [f64; 3],
    pub release_film: String,
    pub setting_name: String,
    pub resin_brand: String,
    pub resin_name: String,
    pub resin_density_g_ml: f64,
    pub resin_price: f64,
    pub resin_volume_ml: f64,
    pub currency: String,
}

impl Default for PrintConfig {
    fn default() -> Self {
        let step = |height, speed| MotionStep {
            height,
            up_speed: speed,
            down_speed: speed,
        };
        Self {
            layer_height_mm: 0.05,
            bottom_layers: 5,
            bottom_exposure_s: 28.0,
            exposure_s: 1.8,
            lift_height_mm: 8.0,
            lift_speed_mm_s: 6.0,
            off_time_s: 0.5,
            retract_speed_mm_s: None,
            wait_before_lift_s: 0.0,
            wait_after_lift_s: 0.0,
            bottom_off_time_s: None,
            bottom_wait_before_lift_s: 0.0,
            bottom_wait_after_lift_s: 0.0,
            two_stage_motion: false,
            normal_motion: [step(3.0, 3.0), step(4.0, 6.0)],
            bottom_motion: [step(5.0, 3.0), step(3.0, 3.0)],
            transition_layers: 0,
            anti_alias: 1,
            random_erode_shell: false,
            shrinkage_scale: [1.0; 3],
            release_film: "ACF".into(),
            setting_name: "normal_print".into(),
            resin_brand: "Anycubic".into(),
            resin_name: "abs_like_resin_v2".into(),
            resin_density_g_ml: 1.2,
            resin_price: 220.0,
            resin_volume_ml: 1000.0,
            currency: "$".into(),
        }
    }
}

impl PrintConfig {
    fn retract_speed(&self) -> f64 {
        self.retract_speed_mm_s.unwrap_or(self.lift_speed_mm_s)
    }

    fn bottom_off_time(&self) -> f64 {
        self.bottom_off_time_s.unwrap_or(self.off_time_s)
    }

    fn disable_resin_processing(&mut self) {
        self.wait_before_lift_s = 0.0;
        self.wait_after_lift_s = 0.0;
        self.bottom_off_time_s = Some(0.0);
        self.bottom_wait_before_lift_s = 0.0;
        self.bottom_wait_after_lift_s = 0.0;
        self.two_stage_motion = false;
        self.transition_layers = 0;
        self.anti_alias = 1;
        self.random_erode_shell = false;
        self.shrinkage_scale = [1.0; 3];
    }
}

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct Transform {
    pub translation_mm: [f64; 3],
    pub rotation_deg: [f64; 3],
    pub scale: [f64; 3],
    pub auto_center_xy: bool,
    pub place_on_bed: bool,
}

impl Default for Transform {
    fn default() -> Self {
        Self {
            translation_mm: [0.0; 3],
            rotation_deg: [0.0; 3],
            scale: [1.0; 3],
            auto_center_xy: true,
            place_on_bed: true,
        }
    }
}

#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum SupportShape {
    Branch,
    Cylinder,
    Tapered,
    Square,
}

#[derive(Debug, Clone, Copy, Default, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum SupportStrength {
    Light,
    Medium,
    Heavy,
    #[default]
    Auto,
}

#[derive(Debug, Clone, Copy, Default, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum SupportStructure {
    Straight,
    #[default]
    Branch,
    // Accepted for pre-v4 projects; both migrate to branch routing.
    Tree,
    Hybrid,
}

#[derive(Debug, Clone, Copy, Default, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum SupportDistribution {
    #[default]
    Uniform,
    Random,
}

#[derive(Debug, Clone, Copy, Default, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum SupportTipShape {
    #[default]
    Cone,
    Sphere,
    Tapered,
}

#[derive(Debug, Clone, Copy, Default, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum SupportBaseType {
    IndividualFeet,
    #[default]
    Raft,
}

#[derive(Debug, Clone, Copy, Default, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum SupportRaftShape {
    #[default]
    ConvexHull,
    Contour,
    Grid,
}

/// Topology used to reinforce a selected pair of neighbouring support trunks.
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum ReinforcementPattern {
    /// Flat partitions with LCD-parallel top and bottom faces (`|-|`).
    #[default]
    Horizontal,
    /// Alternating diagonal members form a removable zig-zag (`|/|`).
    Diagonal,
    /// Two diagonals per vertical cell form an X lattice (`|X|`).
    Cross,
}

/// The four base generators exposed by Photon Workshop 4.1.8.  These values
/// are kept separate from the legacy three-value `SupportRaftShape`: Project
/// Area and Convex Hull are not aliases in the Workshop DLL.
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum WorkshopBasePlateType {
    Rectangle,
    #[default]
    ConvexHull,
    MinimumArea,
    ProjectArea,
}

/// Parameter contract consumed by Anycubic's TreeSupportLib.  Field names in
/// JSON deliberately match the QML/runtime properties recovered from Photon
/// Workshop 4.1.8, including the vendor's `Brunch` spelling.  Keeping this as
/// one optional block lets old projects continue to use the former native
/// schema while new projects round-trip every Workshop control independently.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct WorkshopSupportConfig {
    #[serde(rename = "criticalAngle")]
    pub critical_angle_deg: f64,
    #[serde(rename = "anchorDistance")]
    pub anchor_distance_mm: f64,
    #[serde(rename = "borderAnchorDistance")]
    pub border_anchor_distance_mm: f64,
    #[serde(rename = "borderOffset")]
    pub border_offset_mm: f64,
    #[serde(rename = "reinforceLowestPts")]
    pub reinforce_lowest_points: bool,
    #[serde(default = "default_true", rename = "reinforceLowestLine")]
    pub reinforce_lowest_lines: bool,
    #[serde(rename = "lowestAnchorDistance")]
    pub lowest_anchor_distance_mm: f64,
    #[serde(rename = "reinforceHeight")]
    pub reinforce_radius_mm: f64,
    #[serde(rename = "sptInsideHollowed")]
    pub support_inside_hollowed: bool,
    #[serde(default, rename = "onlyGroundSupports")]
    pub only_ground_supports: bool,
    #[serde(rename = "reinforceHorizontalSurface")]
    pub reinforce_horizontal_surfaces: bool,
    #[serde(rename = "horizontalSurfaceAnchorDistance")]
    pub horizontal_surface_anchor_distance_mm: f64,
    #[serde(default = "default_lowest_point_search_error", rename = "lowestPointSearchHorizontalError")]
    pub lowest_point_search_horizontal_error_mm: f64,

    #[serde(rename = "topDistanceInPart")]
    pub top_distance_in_model_mm: f64,
    #[serde(rename = "topTopWidth")]
    pub top_width_mm: f64,
    #[serde(rename = "supportUpLinkUpWidth")]
    pub top_contact_width_mm: f64,
    #[serde(rename = "topBallContact")]
    pub top_ball_contact: bool,
    #[serde(rename = "topBallDiameter")]
    pub top_ball_diameter_mm: f64,
    #[serde(rename = "topLength")]
    pub top_length_mm: f64,
    /// 0 = vertical, 1 = perpendicular to the contacted surface.
    #[serde(rename = "topConnectTipType")]
    pub top_tip_type: u32,
    #[serde(rename = "btmDistanceInPart")]
    pub bottom_distance_in_model_mm: f64,
    #[serde(rename = "btmTopWidth")]
    pub bottom_top_width_mm: f64,
    #[serde(rename = "supportDownLinkDownWidth")]
    pub bottom_contact_width_mm: f64,
    #[serde(rename = "btmBallContact")]
    pub bottom_ball_contact: bool,
    #[serde(rename = "btmBallDiameter")]
    pub bottom_ball_diameter_mm: f64,
    #[serde(rename = "btmLength")]
    pub bottom_length_mm: f64,
    #[serde(rename = "downLinkToFaceMinAngle")]
    pub bottom_min_angle_to_surface_deg: f64,
    #[serde(rename = "downLinkMaxDegrees")]
    pub bottom_max_angle_to_vertical_deg: f64,
    #[serde(rename = "smallPillarHeight")]
    pub max_small_pillar_height_mm: f64,
    #[serde(rename = "smallPillarWidth")]
    pub small_pillar_width_mm: f64,
    #[serde(rename = "barFilterShort")]
    pub remove_short_supports: bool,
    #[serde(rename = "barFilterShortSupportLength")]
    pub short_support_length_mm: f64,
    #[serde(rename = "pltEnabled")]
    pub platform_connection_enabled: bool,
    #[serde(rename = "pltHeight")]
    pub platform_connection_height_mm: f64,
    #[serde(rename = "pltRadius")]
    pub platform_connection_radius_mm: f64,
    #[serde(rename = "pltSlotAngle")]
    pub platform_connection_slope_deg: f64,

    #[serde(rename = "shpPolygonEdgeNumber")]
    pub polygon_edge_number: u32,
    #[serde(rename = "shpBrunchMaxNum")]
    pub max_branch_number: u32,
    #[serde(rename = "shpBrunchTopWidth")]
    pub branch_top_width_mm: f64,
    #[serde(rename = "shpBrunchBottomWidth")]
    pub branch_bottom_width_mm: f64,
    #[serde(rename = "shpTrunkTopWidth")]
    pub trunk_top_width_mm: f64,
    #[serde(rename = "shpTrunkBottWidth")]
    pub trunk_bottom_width_mm: f64,
    #[serde(rename = "shpTrunkMaxBranchAngle")]
    pub branch_min_angle_deg: f64,
    #[serde(rename = "mergePosDropDis")]
    pub branch_max_start_height_mm: f64,
    #[serde(rename = "crsEnabled")]
    pub cross_connection_enabled: bool,
    #[serde(rename = "crsStartHeight")]
    pub cross_start_height_mm: f64,
    #[serde(rename = "crsWidth")]
    pub cross_width_mm: f64,
    #[serde(rename = "crsAngle")]
    pub cross_angle_deg: f64,
    #[serde(rename = "crsInterval")]
    pub cross_interval_mm: f64,

    #[serde(rename = "baseEnabled")]
    pub base_plate_enabled: bool,
    #[serde(rename = "baseOffset")]
    pub base_plate_offset_mm: f64,
    #[serde(rename = "baseHeight")]
    pub base_plate_height_mm: f64,
    #[serde(rename = "baseSlotAngle")]
    pub base_plate_slope_deg: f64,
    #[serde(rename = "basePlateType")]
    pub base_plate_type: WorkshopBasePlateType,
    #[serde(rename = "baseEnableHoles")]
    pub base_perforation_enabled: bool,
    #[serde(rename = "baseHoleRadius")]
    pub base_hole_radius_mm: f64,
    #[serde(rename = "baseHoleInterval")]
    pub base_hole_interval_mm: f64,
    #[serde(rename = "baseHoleEdgeNum")]
    pub base_hole_edge_number: u32,
    #[serde(default, rename = "honeycombPerforation")]
    pub honeycomb_perforation: bool,

    #[serde(rename = "noSupportOffset")]
    pub min_spacing_from_model_mm: f64,
    #[serde(rename = "stickMaxHorizontalLength")]
    pub max_offset_from_contact_mm: f64,
    #[serde(rename = "treeShrinkScale")]
    pub auto_reduction_scale: f64,
    #[serde(rename = "minSupportUpLinkUpWidth")]
    pub min_contact_width_mm: f64,
    #[serde(rename = "upEmbDistanceScaleInDepth")]
    pub thin_wall_distance_scale: f64,
    #[serde(rename = "minUpEmbDistanceInDepth")]
    pub thin_wall_min_distance_mm: f64,
    #[serde(rename = "supportFaceExpandOffset")]
    pub self_support_offset_mm: f64,
    #[serde(rename = "lowestFaceExpandOffset")]
    pub lowest_surface_self_support_offset_mm: f64,
    #[serde(rename = "minLineLength")]
    pub min_support_line_length_mm: f64,
    #[serde(rename = "supportFacesMinArea")]
    pub min_overhang_area_mm2: f64,
    #[serde(rename = "supportLowestFacesMinArea")]
    pub min_lowest_surface_mm2: f64,
    #[serde(rename = "isReinforceSingleTreeEnable")]
    pub reinforce_single_support: bool,
    #[serde(rename = "reinforceSingleTreeHeight")]
    pub reinforce_single_support_height_mm: f64,
    #[serde(rename = "reinforceSingleTreeMaxHorizontalDis")]
    pub reinforce_single_support_spacing_mm: f64,
}

fn default_lowest_point_search_error() -> f64 {
    f64::from(0.1_f32)
}

impl WorkshopSupportConfig {
    // FUN_180049d10 reads the historical pltRadius field as a full width.
    // The connection flares out towards the top by height / tan(angle).
    fn platform_radii(&self) -> [f64; 2] {
        let bottom = self.platform_connection_radius_mm * 0.5;
        let slope = self.platform_connection_slope_deg.to_radians();
        let run = if slope > 1.0e-6 { self.platform_connection_height_mm / slope.tan() } else { 0.0 };
        [bottom, bottom + run]
    }

    // Keep factory values for partially specified legacy scripts. The
    // editor defaults follow the user's PWSS and the Windows print plates.
    fn working_preset(name: &str) -> Option<Self> {
        Some(match name {
            "light" => Self { min_contact_width_mm: 0.2, ..Self::light() },
            "medium" => Self {
                trunk_bottom_width_mm: 2.2,
                min_contact_width_mm: 0.2,
                ..Self::medium()
            },
            "heavy" => Self {
                trunk_bottom_width_mm: 2.2,
                min_contact_width_mm: 0.35,
                ..Self::heavy()
            },
            _ => return None,
        })
    }

    fn archived_preset(&self) -> Option<&'static str> {
        let fields = serde_json::to_value(self).expect("Workshop support profile");
        [
            ("light", Self::light()),
            ("medium", Self::medium()),
            ("heavy", Self::heavy()),
            // Earlier Windows projects can contain straight Medium trunks.
            ("medium", Self { min_contact_width_mm: 0.2, ..Self::medium() }),
            ("light", Self::working_preset("light").unwrap()),
            ("medium", Self::working_preset("medium").unwrap()),
            ("heavy", Self::working_preset("heavy").unwrap()),
        ]
        .into_iter()
        .find_map(|(name, profile)| {
            let profile = serde_json::to_value(profile).expect("Workshop support profile");
            let matches = profile.as_object().unwrap().iter().all(|(key, expected)| {
                let actual = &fields[key];
                match (actual.as_f64(), expected.as_f64()) {
                    (Some(a), Some(b)) => (a as f32) == (b as f32),
                    _ => actual == expected,
                }
            });
            matches.then_some(name)
        })
    }
    fn validate(&self) -> Result<()> {
        for (name, value, allow_zero) in [
            ("anchorDistance", self.anchor_distance_mm, false),
            (
                "borderAnchorDistance",
                self.border_anchor_distance_mm,
                false,
            ),
            ("borderOffset", self.border_offset_mm, true),
            (
                "lowestAnchorDistance",
                self.lowest_anchor_distance_mm,
                false,
            ),
            ("reinforceHeight", self.reinforce_radius_mm, true),
            (
                "horizontalSurfaceAnchorDistance",
                self.horizontal_surface_anchor_distance_mm,
                false,
            ),
            (
                "lowestPointSearchHorizontalError",
                self.lowest_point_search_horizontal_error_mm,
                true,
            ),
            ("topTopWidth", self.top_width_mm, false),
            ("supportUpLinkUpWidth", self.top_contact_width_mm, false),
            ("topBallDiameter", self.top_ball_diameter_mm, false),
            ("topLength", self.top_length_mm, false),
            ("btmTopWidth", self.bottom_top_width_mm, false),
            (
                "supportDownLinkDownWidth",
                self.bottom_contact_width_mm,
                false,
            ),
            ("btmBallDiameter", self.bottom_ball_diameter_mm, false),
            ("btmLength", self.bottom_length_mm, false),
            ("smallPillarHeight", self.max_small_pillar_height_mm, true),
            ("smallPillarWidth", self.small_pillar_width_mm, false),
            (
                "barFilterShortSupportLength",
                self.short_support_length_mm,
                true,
            ),
            ("pltHeight", self.platform_connection_height_mm, true),
            ("pltRadius", self.platform_connection_radius_mm, false),
            ("shpBrunchTopWidth", self.branch_top_width_mm, false),
            ("shpBrunchBottomWidth", self.branch_bottom_width_mm, false),
            ("shpTrunkTopWidth", self.trunk_top_width_mm, false),
            ("shpTrunkBottWidth", self.trunk_bottom_width_mm, false),
            ("mergePosDropDis", self.branch_max_start_height_mm, true),
            ("crsStartHeight", self.cross_start_height_mm, true),
            ("crsWidth", self.cross_width_mm, false),
            ("crsInterval", self.cross_interval_mm, false),
            ("baseOffset", self.base_plate_offset_mm, true),
            ("baseHeight", self.base_plate_height_mm, false),
            ("baseHoleRadius", self.base_hole_radius_mm, false),
            ("baseHoleInterval", self.base_hole_interval_mm, true),
            ("noSupportOffset", self.min_spacing_from_model_mm, true),
            (
                "stickMaxHorizontalLength",
                self.max_offset_from_contact_mm,
                false,
            ),
            ("minSupportUpLinkUpWidth", self.min_contact_width_mm, true),
            (
                "upEmbDistanceScaleInDepth",
                self.thin_wall_distance_scale,
                true,
            ),
            (
                "minUpEmbDistanceInDepth",
                self.thin_wall_min_distance_mm,
                true,
            ),
            ("supportFaceExpandOffset", self.self_support_offset_mm, true),
            (
                "lowestFaceExpandOffset",
                self.lowest_surface_self_support_offset_mm,
                true,
            ),
            ("minLineLength", self.min_support_line_length_mm, true),
            ("supportFacesMinArea", self.min_overhang_area_mm2, true),
            (
                "supportLowestFacesMinArea",
                self.min_lowest_surface_mm2,
                true,
            ),
            (
                "reinforceSingleTreeHeight",
                self.reinforce_single_support_height_mm,
                true,
            ),
            (
                "reinforceSingleTreeMaxHorizontalDis",
                self.reinforce_single_support_spacing_mm,
                true,
            ),
        ] {
            if !value.is_finite() || value < 0.0 || (!allow_zero && value == 0.0) {
                return Err(Error::InvalidModel(format!(
                    "invalid Workshop support parameter {name}: {value}"
                )));
            }
        }
        for (name, value) in [
            ("criticalAngle", self.critical_angle_deg),
            (
                "downLinkToFaceMinAngle",
                self.bottom_min_angle_to_surface_deg,
            ),
            ("downLinkMaxDegrees", self.bottom_max_angle_to_vertical_deg),
            ("pltSlotAngle", self.platform_connection_slope_deg),
            ("shpTrunkMaxBranchAngle", self.branch_min_angle_deg),
            ("crsAngle", self.cross_angle_deg),
            ("baseSlotAngle", self.base_plate_slope_deg),
        ] {
            if !(0.0..=90.0).contains(&value) {
                return Err(Error::InvalidModel(format!(
                    "invalid Workshop support angle {name}: {value}"
                )));
            }
        }
        if !(-1.0..=1.0).contains(&self.top_distance_in_model_mm)
            || !(-1.0..=1.0).contains(&self.bottom_distance_in_model_mm)
        {
            return Err(Error::InvalidModel(
                "Workshop top/bottom distance in model must be between -1 and 1 mm".into(),
            ));
        }
        if self.top_tip_type > 1
            || !(3..=128).contains(&self.polygon_edge_number)
            || !(1..=32).contains(&self.max_branch_number)
            || !(3..=128).contains(&self.base_hole_edge_number)
            || !(0.0..=1.0).contains(&self.auto_reduction_scale)
        {
            return Err(Error::InvalidModel(
                "invalid Workshop tip type, polygon count, branch count, hole count, or reduction scale"
                    .into(),
            ));
        }
        if self.top_width_mm > self.top_contact_width_mm
            || self.min_contact_width_mm > self.top_contact_width_mm
            || self.bottom_top_width_mm > self.bottom_contact_width_mm
            || self.branch_top_width_mm > self.branch_bottom_width_mm
            || self.trunk_top_width_mm > self.trunk_bottom_width_mm
        {
            return Err(Error::InvalidModel(
                "Workshop widths must satisfy top/min contact and top/bottom taper ordering".into(),
            ));
        }
        Ok(())
    }

    pub fn medium() -> Self {
        Self {
            critical_angle_deg: 45.0,
            anchor_distance_mm: 3.0,
            border_anchor_distance_mm: 2.0,
            border_offset_mm: 0.5,
            reinforce_lowest_points: true,
            reinforce_lowest_lines: true,
            lowest_anchor_distance_mm: 2.0,
            reinforce_radius_mm: 2.3,
            support_inside_hollowed: true,
            only_ground_supports: false,
            reinforce_horizontal_surfaces: true,
            horizontal_surface_anchor_distance_mm: 3.0,
            lowest_point_search_horizontal_error_mm: default_lowest_point_search_error(),
            top_distance_in_model_mm: 0.3,
            top_width_mm: 0.35,
            top_contact_width_mm: 0.5,
            top_ball_contact: false,
            top_ball_diameter_mm: 0.8,
            top_length_mm: 2.0,
            top_tip_type: 1,
            bottom_distance_in_model_mm: 0.2,
            bottom_top_width_mm: 0.35,
            bottom_contact_width_mm: 0.6,
            bottom_ball_contact: false,
            bottom_ball_diameter_mm: 1.0,
            bottom_length_mm: 3.0,
            bottom_min_angle_to_surface_deg: 60.0,
            bottom_max_angle_to_vertical_deg: 45.0,
            max_small_pillar_height_mm: 3.0,
            small_pillar_width_mm: 0.5,
            remove_short_supports: true,
            short_support_length_mm: 1.0,
            platform_connection_enabled: false,
            platform_connection_height_mm: 0.8,
            platform_connection_radius_mm: 7.0,
            platform_connection_slope_deg: 60.0,
            polygon_edge_number: 6,
            max_branch_number: 8,
            branch_top_width_mm: 1.2,
            branch_bottom_width_mm: 1.5,
            trunk_top_width_mm: 1.5,
            trunk_bottom_width_mm: 1.5,
            branch_min_angle_deg: 45.0,
            branch_max_start_height_mm: 10.0,
            cross_connection_enabled: true,
            cross_start_height_mm: 3.0,
            cross_width_mm: 0.6,
            cross_angle_deg: 45.0,
            cross_interval_mm: 5.0,
            base_plate_enabled: true,
            base_plate_offset_mm: 3.0,
            base_plate_height_mm: 0.5,
            base_plate_slope_deg: 60.0,
            base_plate_type: WorkshopBasePlateType::ConvexHull,
            base_perforation_enabled: true,
            base_hole_radius_mm: 2.0,
            base_hole_interval_mm: 0.2,
            base_hole_edge_number: 6,
            honeycomb_perforation: false,
            min_spacing_from_model_mm: 0.5,
            max_offset_from_contact_mm: 15.0,
            auto_reduction_scale: 0.5,
            min_contact_width_mm: 0.1,
            thin_wall_distance_scale: 0.5,
            thin_wall_min_distance_mm: 0.1,
            self_support_offset_mm: 1.0,
            lowest_surface_self_support_offset_mm: 1.0,
            min_support_line_length_mm: 1.0,
            min_overhang_area_mm2: 1.0,
            min_lowest_surface_mm2: 1.0,
            reinforce_single_support: true,
            reinforce_single_support_height_mm: 20.0,
            reinforce_single_support_spacing_mm: 3.0,
        }
    }

    pub fn heavy() -> Self {
        Self {
            critical_angle_deg: 50.0,
            border_anchor_distance_mm: 2.5,
            lowest_anchor_distance_mm: 1.5,
            reinforce_radius_mm: 2.0,
            top_distance_in_model_mm: 0.4,
            top_contact_width_mm: 0.55,
            bottom_contact_width_mm: 0.65,
            bottom_ball_diameter_mm: 1.2,
            branch_top_width_mm: 1.4,
            branch_bottom_width_mm: 1.6,
            trunk_top_width_mm: 1.6,
            trunk_bottom_width_mm: 1.6,
            cross_width_mm: 0.8,
            base_plate_height_mm: 0.8,
            base_hole_interval_mm: 0.3,
            thin_wall_min_distance_mm: 0.2,
            ..Self::medium()
        }
    }

    pub fn light() -> Self {
        Self {
            border_anchor_distance_mm: 2.5,
            reinforce_radius_mm: 2.2,
            top_width_mm: 0.3,
            top_contact_width_mm: 0.4,
            top_ball_diameter_mm: 0.6,
            bottom_top_width_mm: 0.3,
            bottom_contact_width_mm: 0.45,
            bottom_ball_diameter_mm: 0.8,
            branch_top_width_mm: 1.0,
            branch_bottom_width_mm: 1.2,
            trunk_top_width_mm: 1.2,
            trunk_bottom_width_mm: 1.2,
            branch_max_start_height_mm: 7.0,
            base_plate_offset_mm: 2.0,
            platform_connection_radius_mm: 6.0,
            min_support_line_length_mm: 0.5,
            min_overhang_area_mm2: 0.5,
            min_lowest_surface_mm2: 0.5,
            reinforce_single_support_height_mm: 15.0,
            ..Self::medium()
        }
    }
}

impl Default for WorkshopSupportConfig {
    fn default() -> Self {
        Self::medium()
    }
}

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct SupportPoint {
    pub contact_mm: [f64; 3],
    /// `None` lets the generator find the nearest model surface below the
    /// contact, falling back to the build plate.
    pub base_z_mm: Option<f64>,
    /// Outward surface normal in the same support pose as `contact_mm`.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub surface_normal: Option<[f64; 3]>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub profile: Option<Box<SupportConfig>>,
}

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct SupportConfig {
    pub enabled: bool,
    pub auto_generate: bool,
    pub shape: SupportShape,
    #[serde(default)]
    pub support_type: SupportStrength,
    #[serde(default)]
    pub support_structure: SupportStructure,
    /// Exact Photon Workshop 4.1.8 support contract. `None` denotes a legacy
    /// project whose old independent fields must keep their previous meaning.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub workshop: Option<WorkshopSupportConfig>,
    /// Legacy metadata, ignored by generation. Use density_per_cm2.
    #[serde(default = "default_support_density_percent")]
    pub support_density_percent: f64,
    pub overhang_angle_deg: f64,
    pub spacing_mm: f64,
    #[serde(default = "default_minimum_support_spacing_mm")]
    pub minimum_support_spacing_mm: f64,
    #[serde(default = "default_maximum_support_spacing_mm")]
    pub maximum_support_spacing_mm: f64,
    #[serde(default = "default_true")]
    pub auto_island_detection: bool,
    #[serde(default = "default_island_size_threshold_mm2")]
    pub island_size_threshold_mm2: f64,
    /// Target optional contacts per cm² of XY-projected eligible surface.
    /// Pitch sqrt(100/density) is clamped to minimum/maximum spacing; required
    /// islands, collision rejection and adaptive density change actual counts.
    #[serde(default = "default_support_density_per_cm2")]
    pub density_per_cm2: f64,
    #[serde(default)]
    pub distribution: SupportDistribution,
    #[serde(default = "default_distribution_seed")]
    pub distribution_seed: u32,
    #[serde(default)]
    pub tip_shape: SupportTipShape,
    pub tip_diameter_mm: f64,
    pub trunk_diameter_mm: f64,
    pub base_diameter_mm: f64,
    pub tip_height_mm: f64,
    #[serde(default = "default_support_tip_angle_deg")]
    pub tip_angle_deg: f64,
    #[serde(default = "default_support_contact_offset_mm")]
    pub contact_offset_mm: f64,
    #[serde(default = "default_minimum_wall_thickness_mm")]
    pub minimum_wall_thickness_mm: f64,
    pub base_height_mm: f64,
    /// Thickness of the common support raft printed on the build plate.
    #[serde(default = "default_support_platform_thickness_mm")]
    pub platform_thickness_mm: f64,
    /// XY expansion of the rectangular raft beyond the model bounds.
    #[serde(default = "default_support_platform_outset_mm")]
    pub platform_outset_mm: f64,
    pub penetration_mm: f64,
    pub min_height_mm: f64,
    pub max_height_mm: f64,
    #[serde(default = "default_maximum_unsupported_length_mm")]
    pub maximum_unsupported_length_mm: f64,
    #[serde(default = "default_pillar_angle_deg")]
    pub pillar_angle_deg: f64,
    /// Fractional diameter increase at the pillar root (0.0 = cylinder).
    #[serde(default = "default_pillar_taper")]
    pub pillar_taper: f64,
    #[serde(default = "default_collision_clearance_mm")]
    pub collision_clearance_mm: f64,
    #[serde(default = "default_true")]
    pub enable_tree_supports: bool,
    #[serde(default = "default_branch_diameter_mm")]
    pub branch_diameter_mm: f64,
    #[serde(default = "default_branch_angle_deg")]
    pub branch_angle_deg: f64,
    #[serde(default = "default_maximum_branch_length_mm")]
    pub maximum_branch_length_mm: f64,
    #[serde(default = "default_branch_merge_distance_mm")]
    pub branch_merge_distance_mm: f64,
    #[serde(default = "default_true")]
    pub auto_trunk_scaling: bool,
    /// Maximum root zone outside the model's XY bounds and maximum additional
    /// detour beyond the direct root-to-contact route.
    #[serde(default = "default_branch_max_distance_mm")]
    pub branch_max_distance_mm: f64,
    /// Maximum number of contact arms emitted by one shared tree trunk.
    #[serde(default = "default_branch_max_children")]
    pub branch_max_children: u32,
    /// Diameter cap for the load-dependent shared trunk at the build plate.
    #[serde(default = "default_branch_max_trunk_diameter_mm")]
    pub branch_max_trunk_diameter_mm: f64,
    /// Join long neighbouring support columns with removable reinforcement.
    #[serde(default = "default_support_reinforcement_enabled")]
    pub reinforcement_enabled: bool,
    /// Geometry used between each reinforced pair of support trunks.
    #[serde(default)]
    pub reinforcement_pattern: ReinforcementPattern,
    /// Vertical interval between reinforcement partitions. Columns shorter
    /// than this free height do not receive one.
    #[serde(default = "default_support_reinforcement_interval_mm")]
    pub reinforcement_interval_mm: f64,
    /// Maximum XY span which may be bridged by one reinforcement partition.
    #[serde(default = "default_support_reinforcement_max_span_mm")]
    pub reinforcement_max_span_mm: f64,
    /// Width of the reinforcement beam. Horizontal beams also use this as Z
    /// thickness; diagonal and cross beams use it as their square section.
    #[serde(default = "default_support_reinforcement_thickness_mm")]
    pub reinforcement_thickness_mm: f64,
    #[serde(default = "default_bracing_angle_deg")]
    pub bracing_angle_deg: f64,
    #[serde(default = "default_minimum_bracing_height_mm")]
    pub minimum_bracing_height_mm: f64,
    #[serde(default)]
    pub base_type: SupportBaseType,
    #[serde(default)]
    pub raft_shape: SupportRaftShape,
    #[serde(default = "default_raft_edge_bevel_mm")]
    pub raft_edge_bevel_mm: f64,
    #[serde(default = "default_true")]
    pub enable_peel_force_estimation: bool,
    #[serde(default = "default_maximum_layer_area_mm2")]
    pub maximum_layer_area_mm2: f64,
    #[serde(default = "default_load_safety_factor")]
    pub load_safety_factor: f64,
    #[serde(default = "default_true")]
    pub adaptive_support_density: bool,
    #[serde(default = "default_true")]
    pub adaptive_support_diameter: bool,
    #[serde(default = "default_true")]
    pub center_of_load_balancing: bool,
    #[serde(default = "default_true")]
    pub detect_thin_features: bool,
    #[serde(default = "default_true")]
    pub detect_suction_cups: bool,
    #[serde(default = "default_true")]
    pub detect_unsupported_bridges: bool,
    #[serde(default = "default_minimum_feature_size_mm")]
    pub minimum_feature_size_mm: f64,
    #[serde(default = "default_true")]
    pub edge_reinforcement: bool,
    #[serde(default = "default_true")]
    pub avoid_visible_surfaces: bool,
    #[serde(default = "default_true")]
    pub validate_support_printability: bool,
    pub radial_segments: u32,
    #[serde(default)]
    pub manual_points: Vec<SupportPoint>,
    /// An edited set of automatic contacts. An empty list means the user
    /// deleted them all, whereas no list requests automatic sampling.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub automatic_points: Option<Vec<SupportPoint>>,
}

fn default_support_density_percent() -> f64 {
    55.0
}
fn default_minimum_support_spacing_mm() -> f64 {
    2.0
}
fn default_maximum_support_spacing_mm() -> f64 {
    6.0
}
fn default_island_size_threshold_mm2() -> f64 {
    0.25
}
fn default_support_tip_angle_deg() -> f64 {
    30.0
}
fn default_support_contact_offset_mm() -> f64 {
    0.15
}
fn default_minimum_wall_thickness_mm() -> f64 {
    0.4
}
fn default_maximum_unsupported_length_mm() -> f64 {
    20.0
}
fn default_pillar_angle_deg() -> f64 {
    12.0
}
fn default_pillar_taper() -> f64 {
    0.08
}
fn default_collision_clearance_mm() -> f64 {
    0.3
}
fn default_branch_diameter_mm() -> f64 {
    0.8
}
fn default_branch_angle_deg() -> f64 {
    45.0
}
fn default_maximum_branch_length_mm() -> f64 {
    20.0
}
fn default_branch_merge_distance_mm() -> f64 {
    8.0
}
fn default_bracing_angle_deg() -> f64 {
    45.0
}
fn default_minimum_bracing_height_mm() -> f64 {
    15.0
}
fn default_raft_edge_bevel_mm() -> f64 {
    0.4
}
fn default_maximum_layer_area_mm2() -> f64 {
    2500.0
}
fn default_load_safety_factor() -> f64 {
    1.5
}
fn default_minimum_feature_size_mm() -> f64 {
    0.25
}

fn default_support_density_per_cm2() -> f64 {
    6.25
}

fn default_distribution_seed() -> u32 {
    1
}

fn default_branch_max_distance_mm() -> f64 {
    30.0
}

fn default_branch_max_children() -> u32 {
    6
}

fn default_branch_max_trunk_diameter_mm() -> f64 {
    3.2
}

fn default_support_platform_thickness_mm() -> f64 {
    1.0
}

fn default_support_platform_outset_mm() -> f64 {
    3.0
}

fn default_support_reinforcement_enabled() -> bool {
    true
}

fn default_support_reinforcement_interval_mm() -> f64 {
    12.0
}

fn default_support_reinforcement_max_span_mm() -> f64 {
    15.0
}

fn default_support_reinforcement_thickness_mm() -> f64 {
    0.8
}

impl SupportConfig {
    fn wants_supports(&self) -> bool {
        self.enabled && (!self.manual_points.is_empty() || self.wants_automatic_contacts())
    }

    fn wants_automatic_contacts(&self) -> bool {
        self.auto_generate && self.automatic_points.as_ref().is_none_or(|points| !points.is_empty())
    }

    /// Produces the single native configuration used by validation, preview,
    /// live supports and final slicing.  The Workshop block remains attached
    /// so emitters can consume parameters which have no legacy equivalent.
    pub fn with_workshop_parameters(&self) -> Self {
        let Some(workshop) = self.workshop.as_ref() else {
            return self.clone();
        };
        let mut config = self.clone();
        config.overhang_angle_deg = workshop.critical_angle_deg;
        config.spacing_mm = workshop.anchor_distance_mm;
        config.minimum_support_spacing_mm = workshop
            .lowest_anchor_distance_mm
            .min(workshop.anchor_distance_mm);
        config.maximum_support_spacing_mm = workshop.anchor_distance_mm;
        config.density_per_cm2 = 100.0 / workshop.anchor_distance_mm.powi(2).max(1.0e-6);
        config.auto_island_detection = workshop.reinforce_lowest_points;
        config.island_size_threshold_mm2 = workshop.min_overhang_area_mm2;
        config.tip_shape = if workshop.top_ball_contact {
            SupportTipShape::Sphere
        } else {
            SupportTipShape::Cone
        };
        // Retain topTopWidth for the native settings. Workshop tree links
        // use their own endpoint radii in the mesh emitter.
        config.tip_diameter_mm = workshop.top_width_mm;
        config.tip_height_mm = workshop.top_length_mm;
        let radius_delta = ((workshop.top_contact_width_mm - workshop.top_width_mm) * 0.5).max(0.0);
        config.tip_angle_deg = (radius_delta / workshop.top_length_mm.max(1.0e-6))
            .atan()
            .to_degrees()
            .clamp(1.0, 88.0);
        config.penetration_mm = workshop.top_distance_in_model_mm.clamp(-1.0, 1.0);
        config.contact_offset_mm = workshop.border_offset_mm;
        config.minimum_wall_thickness_mm = workshop.thin_wall_min_distance_mm;
        config.trunk_diameter_mm = workshop.trunk_top_width_mm;
        config.branch_diameter_mm = workshop.branch_top_width_mm;
        config.branch_max_trunk_diameter_mm = workshop
            .trunk_bottom_width_mm
            .max(workshop.trunk_top_width_mm);
        config.base_height_mm = if workshop.platform_connection_enabled {
            workshop.platform_connection_height_mm
        } else {
            0.0
        };
        config.base_diameter_mm = if workshop.platform_connection_enabled {
            workshop.platform_radii()[1] * 2.0
        } else {
            workshop.trunk_bottom_width_mm
        }
        .max(config.branch_max_trunk_diameter_mm);
        config.min_height_mm = if workshop.remove_short_supports {
            workshop.short_support_length_mm
        } else {
            0.0
        };
        config.maximum_unsupported_length_mm = workshop.max_offset_from_contact_mm;
        config.collision_clearance_mm = workshop.min_spacing_from_model_mm;
        config.enable_tree_supports = true;
        config.support_structure = SupportStructure::Branch;
        // Workshop expresses this as the minimum angle above XY.  The native
        // router uses the complementary maximum angle away from vertical.
        config.branch_angle_deg = (90.0 - workshop.branch_min_angle_deg).clamp(0.001, 89.999);
        config.maximum_branch_length_mm = workshop.max_offset_from_contact_mm;
        config.branch_merge_distance_mm = workshop.branch_max_start_height_mm;
        config.branch_max_distance_mm = workshop.max_offset_from_contact_mm;
        config.branch_max_children = workshop.max_branch_number.clamp(1, 32);
        // Saved Workshop graphs expose `isCanTreeAdpative=true` separately
        // from `isReinforceSingleTreeEnable`; the latter is handled by the
        // synthetic companion-tree stage and must not toggle trunk scaling.
        config.auto_trunk_scaling = true;
        config.reinforcement_enabled = workshop.cross_connection_enabled;
        config.reinforcement_pattern = ReinforcementPattern::Cross;
        config.reinforcement_interval_mm = workshop.cross_interval_mm;
        config.reinforcement_max_span_mm = workshop.max_offset_from_contact_mm;
        config.reinforcement_thickness_mm = workshop.cross_width_mm;
        config.bracing_angle_deg = workshop.cross_angle_deg.clamp(0.001, 89.999);
        config.minimum_bracing_height_mm = workshop.cross_start_height_mm;
        config.base_type = if workshop.base_plate_enabled {
            SupportBaseType::Raft
        } else {
            SupportBaseType::IndividualFeet
        };
        config.platform_thickness_mm = workshop.base_plate_height_mm;
        config.platform_outset_mm = workshop.base_plate_offset_mm;
        // The exact four-way choice remains in `workshop`; the legacy enum is
        // only a compatibility fallback for projects without that block.
        config.raft_shape = SupportRaftShape::ConvexHull;
        config.raft_edge_bevel_mm = support::workshop_raft_bevel(
            workshop.base_plate_height_mm, workshop.base_plate_slope_deg,
        );
        config.detect_thin_features = true;
        config.minimum_feature_size_mm = workshop.thin_wall_min_distance_mm;
        config.edge_reinforcement = workshop.reinforce_lowest_points;
        config.radial_segments = workshop.polygon_edge_number.clamp(3, 128);
        config
    }

    /// The three Workshop profiles exposed by the editor.
    pub fn named_preset(name: &str) -> Option<Self> {
        let mut config = Self::factory_preset(name)?;
        if let Some(working) = WorkshopSupportConfig::working_preset(name) {
            config.workshop = Some(working);
            config = config.with_workshop_parameters();
        }
        Some(config)
    }

    fn factory_preset(name: &str) -> Option<Self> {
        let mut config = match name {
            "none" => Self::default(),
            "light" => Self::light(),
            "medium" => Self::medium(),
            "heavy" => Self::heavy(),
            _ => return None,
        };
        config.enabled = name != "none";
        config.support_structure = SupportStructure::Branch;
        config.shape = SupportShape::Cylinder;
        config.adaptive_support_diameter = false;
        // Match the precision of the public density editor, so selecting a
        // preset and saving it does not immediately turn it into "Custom".
        config.density_per_cm2 = (config.density_per_cm2 * 100.0).round() / 100.0;
        Some(config)
    }

    pub fn presets_json() -> serde_json::Value {
        serde_json::Value::Array(
            [("Light", "light"), ("Medium", "medium"), ("Heavy", "heavy")]
                .into_iter()
                .map(|(name, id)| {
                    serde_json::json!({
                        "name": name, "id": id, "settings": Self::named_preset(id).unwrap(),
                        "archived_profile": Self::factory_preset(id).unwrap().workshop
                    })
                })
                .collect(),
        )
    }

    pub fn light() -> Self {
        Self {
            enabled: false,
            auto_generate: true,
            shape: SupportShape::Cylinder,
            support_type: SupportStrength::Light,
            support_structure: SupportStructure::Branch,
            workshop: Some(WorkshopSupportConfig::light()),
            support_density_percent: 100.0,
            overhang_angle_deg: 45.0,
            spacing_mm: 3.0,
            minimum_support_spacing_mm: 2.0,
            maximum_support_spacing_mm: 3.0,
            auto_island_detection: true,
            island_size_threshold_mm2: 0.25,
            density_per_cm2: 100.0 / 9.0,
            distribution: SupportDistribution::Uniform,
            distribution_seed: 1,
            tip_shape: SupportTipShape::Cone,
            tip_diameter_mm: 0.4,
            trunk_diameter_mm: 1.2,
            base_diameter_mm: 3.5,
            tip_height_mm: 2.0,
            tip_angle_deg: 30.0,
            contact_offset_mm: 0.5,
            minimum_wall_thickness_mm: 0.1,
            base_height_mm: 0.8,
            platform_thickness_mm: 0.5,
            platform_outset_mm: 2.0,
            penetration_mm: 0.3,
            min_height_mm: 2.0,
            max_height_mm: 180.0,
            maximum_unsupported_length_mm: 15.0,
            pillar_angle_deg: 12.0,
            pillar_taper: 0.08,
            collision_clearance_mm: 0.5,
            enable_tree_supports: true,
            branch_diameter_mm: 1.0,
            branch_angle_deg: 45.0,
            maximum_branch_length_mm: 20.0,
            branch_merge_distance_mm: 7.0,
            auto_trunk_scaling: true,
            // advance_avoidance.stickMaxHorizontalLength
            branch_max_distance_mm: 15.0,
            branch_max_children: 8,
            branch_max_trunk_diameter_mm: 1.2,
            reinforcement_enabled: true,
            reinforcement_pattern: ReinforcementPattern::Horizontal,
            reinforcement_interval_mm: 5.0,
            reinforcement_max_span_mm: 15.0,
            reinforcement_thickness_mm: 0.6,
            bracing_angle_deg: 45.0,
            minimum_bracing_height_mm: 3.0,
            base_type: SupportBaseType::Raft,
            raft_shape: SupportRaftShape::ConvexHull,
            raft_edge_bevel_mm: 0.4,
            enable_peel_force_estimation: true,
            maximum_layer_area_mm2: 2500.0,
            load_safety_factor: 1.5,
            adaptive_support_density: true,
            adaptive_support_diameter: true,
            center_of_load_balancing: true,
            detect_thin_features: true,
            detect_suction_cups: true,
            detect_unsupported_bridges: true,
            minimum_feature_size_mm: 0.5,
            edge_reinforcement: true,
            avoid_visible_surfaces: true,
            validate_support_printability: true,
            radial_segments: 6,
            manual_points: Vec::new(),
            automatic_points: None,
        }
    }

    pub fn medium() -> Self {
        Self {
            support_type: SupportStrength::Medium,
            workshop: Some(WorkshopSupportConfig::medium()),
            support_density_percent: 100.0,
            tip_diameter_mm: 0.5,
            trunk_diameter_mm: 1.5,
            base_diameter_mm: 4.5,
            spacing_mm: 3.0,
            density_per_cm2: 100.0 / 9.0,
            branch_diameter_mm: 1.2,
            branch_merge_distance_mm: 10.0,
            branch_max_trunk_diameter_mm: 1.5,
            platform_outset_mm: 3.0,
            minimum_feature_size_mm: 1.0,
            ..Self::light()
        }
    }

    pub fn heavy() -> Self {
        Self {
            support_type: SupportStrength::Heavy,
            workshop: Some(WorkshopSupportConfig::heavy()),
            support_density_percent: 100.0,
            overhang_angle_deg: 50.0,
            tip_diameter_mm: 0.55,
            trunk_diameter_mm: 1.6,
            base_diameter_mm: 6.0,
            spacing_mm: 3.0,
            density_per_cm2: 100.0 / 9.0,
            tip_height_mm: 2.0,
            penetration_mm: 0.4,
            minimum_support_spacing_mm: 1.5,
            branch_diameter_mm: 1.4,
            branch_merge_distance_mm: 10.0,
            branch_max_trunk_diameter_mm: 1.6,
            reinforcement_thickness_mm: 0.8,
            platform_thickness_mm: 0.8,
            platform_outset_mm: 3.0,
            minimum_feature_size_mm: 1.0,
            ..Self::light()
        }
    }

    pub fn add_manual_point(&mut self, contact_mm: [f64; 3], base_z_mm: Option<f64>) {
        self.manual_points.push(SupportPoint {
            contact_mm,
            base_z_mm,
            surface_normal: None,
            profile: None,
        });
    }
}

impl Default for SupportConfig {
    fn default() -> Self {
        // The CLI also uses this for jobs without supports. Keep them
        // disabled until requested, with the same profile as a new project.
        Self { enabled: false, ..Self::named_preset("heavy").unwrap() }
    }
}

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct SlicerConfig {
    pub machine: MachineConfig,
    pub print: PrintConfig,
    pub transform: Transform,
    pub supports: SupportConfig,
    /// Reserved for a future robust polygon offset implementation.
    pub xy_offset_mm: f64,
    /// Reserved for a future hollowing implementation.
    pub hollow: bool,
    /// Executable used only for STEP/STP/IGES tessellation.
    pub gmsh_path: PathBuf,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum SceneObjectType {
    Model,
    Gerber,
    Drill,
    Svg,
}

/// One independently selectable source object in a plate. Every source uses
/// the same transform; only compatible optional settings are consumed.
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct SceneObjectConfig {
    pub input: PathBuf,
    /// Index of the editable source in the same project's object list.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub copy_source: Option<usize>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub workshop_node: Option<u32>,
    /// First triangle of a tagged hollow interior, before mesh repair.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub cavity_start: Option<usize>,
    /// First separately sliced solid infill triangle in the source mesh.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub lattice_start: Option<usize>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub workshop_supports: Option<WorkshopSupportSource>,
    /// Keep generating supports in this orientation and place them with the model.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub support_rotation_z_deg: Option<f64>,
    /// Plate position at which a copied set of supports was generated.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub support_source_xy_mm: Option<[f64; 2]>,
    pub source_type: SceneObjectType,
    #[serde(default = "default_true")]
    pub visible: bool,
    pub transform: Transform,
    #[serde(default)]
    pub supports: SupportConfig,
    #[serde(default)]
    pub pcb: pcb::PcbObjectConfig,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum WorkshopSupportSource {
    Saved,
    Regenerate,
}

impl SceneObjectConfig {
    fn support_geometry_config<'a>(&self, config: &'a SlicerConfig) -> std::borrow::Cow<'a, SlicerConfig> {
        let yaw = self.support_rotation_z_deg.unwrap_or(config.transform.rotation_deg[2]);
        let position = self.support_source_xy_mm.unwrap_or([
            config.transform.translation_mm[0],
            config.transform.translation_mm[1],
        ]);
        if config.supports.enabled
            && (yaw != config.transform.rotation_deg[2]
                || position != config.transform.translation_mm[..2])
        {
            let mut support_config = config.clone();
            support_config.transform.rotation_deg[2] = yaw;
            support_config.transform.translation_mm[..2].copy_from_slice(&position);
            return std::borrow::Cow::Owned(support_config);
        }
        std::borrow::Cow::Borrowed(config)
    }

    fn load_model(&self, gmsh_path: &Path, tessellation_error: f64) -> Result<Mesh> {
        if let Some(node) = self.workshop_node {
            workshop::load_scene_model(&self.input, node)
        } else {
            Mesh::load(&self.input, gmsh_path, tessellation_error)
        }
    }
}

/// Serializable plate description used by the GUI and host applications.
/// Machine/print settings are shared while every model retains its own
/// transform and support profile.
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct SceneProject {
    pub config: SlicerConfig,
    pub objects: Vec<SceneObjectConfig>,
}

const fn default_true() -> bool {
    true
}

impl Default for SlicerConfig {
    fn default() -> Self {
        Self {
            machine: MachineConfig::photon_mono_m7_pro(),
            print: PrintConfig::default(),
            transform: Transform::default(),
            supports: SupportConfig::default(),
            xy_offset_mm: 0.0,
            hollow: false,
            gmsh_path: PathBuf::from("gmsh"),
        }
    }
}

#[derive(Debug, Clone)]
pub struct SliceReport {
    pub triangle_count: usize,
    pub model_triangle_count: usize,
    pub support_triangle_count: usize,
    pub support_count: usize,
    pub layer_count: u32,
    pub bounds_mm: [f64; 6],
    pub estimated_volume_ml: f64,
    pub output_bytes: u64,
}

#[derive(Debug, Clone)]
pub struct ViewerSceneReport {
    pub model_triangle_count: usize,
    pub support_triangle_count: usize,
    pub support_count: usize,
    pub layer_count: u32,
    pub output_bytes: u64,
}

struct PreparedScene {
    config: SlicerConfig,
    model: Mesh,
    supports: Mesh,
    layers: Vec<geometry::LayerSlice>,
    support_count: usize,
    // Project index and contiguous model/support triangle counts, per
    // visible instance (including linked copies), in viewer export order.
    viewer_parts: Vec<[usize; 3]>,
    bounds: [f64; 6],
    volume_mm3: f64,
    previews: Option<Vec<RenderedImage>>,
    pcb_only: bool,
    warnings: Vec<String>,
}

#[derive(Clone)]
struct PreparedModel {
    mesh: Mesh,
    cavity_start: Option<usize>,
    lattice_start: Option<usize>,
    layers: Vec<geometry::LayerSlice>,
    planar_origin: [f64; 2],
}

/// Slices one STL, 3MF, STEP/STP or IGES model into a PWSZ file.
pub fn slice_file(
    input: impl AsRef<Path>,
    output: impl AsRef<Path>,
    config: &SlicerConfig,
) -> Result<SliceReport> {
    let input = input.as_ref();
    let output = output.as_ref();
    let scene = prepare_scene(input, config)?;
    let estimates = write_pwsz(
        output,
        input,
        &scene.config,
        &scene.model,
        &scene.supports,
        &scene.layers,
    )?;
    slice_report(&scene, output, estimates.resin_ml.unwrap_or_default())
}

/// Slices every visible object in a GUI/project plate into one PWSZ job.
pub fn slice_project(project: &SceneProject, output: impl AsRef<Path>) -> Result<SliceReport> {
    let output = output.as_ref();
    let scene = prepare_project(project)?;
    let input = &project
        .objects
        .iter()
        .find(|object| object.visible)
        .ok_or_else(|| Error::InvalidModel("scene project contains no visible objects".into()))?
        .input;
    let estimates = if let Some(previews) = &scene.previews {
        write_pwsz_with_previews(
            output,
            input,
            &scene.config,
            &scene.model,
            &scene.supports,
            &scene.layers,
            previews,
            scene.pcb_only.then_some(scene.volume_mm3),
        )?
    } else {
        write_pwsz(
            output,
            input,
            &scene.config,
            &scene.model,
            &scene.supports,
            &scene.layers,
        )?
    };
    slice_report(&scene, output, estimates.resin_ml.unwrap_or_default())
}

/// Slices a project and writes the matching viewer scene from the very same
/// prepared geometry.  The GUI uses this to avoid loading, tessellating and
/// slicing a large plate twice.
pub fn slice_project_with_viewer(
    project: &SceneProject,
    output: impl AsRef<Path>,
    viewer_output: impl AsRef<Path>,
) -> Result<(SliceReport, ViewerSceneReport)> {
    let output = output.as_ref();
    let viewer_output = viewer_output.as_ref();
    let scene = prepare_project(project)?;
    write_project_with_viewer(project, &scene, output, viewer_output, true)
}

fn write_project_with_viewer(
    project: &SceneProject,
    scene: &PreparedScene,
    output: &Path,
    viewer_output: &Path,
    include_viewer_models: bool,
) -> Result<(SliceReport, ViewerSceneReport)> {
    live::check_cancelled()?;
    let input = &project
        .objects
        .iter()
        .find(|object| object.visible)
        .ok_or_else(|| Error::InvalidModel("scene project contains no visible objects".into()))?
        .input;
    let estimates = if let Some(previews) = &scene.previews {
        write_pwsz_with_previews(
            output,
            input,
            &scene.config,
            &scene.model,
            &scene.supports,
            &scene.layers,
            previews,
            scene.pcb_only.then_some(scene.volume_mm3),
        )?
    } else {
        write_pwsz(
            output,
            input,
            &scene.config,
            &scene.model,
            &scene.supports,
            &scene.layers,
        )?
    };
    let empty_model = Mesh {
        triangles: Vec::new(),
    };
    write_sliced_viewer_scene(
        viewer_output,
        &scene.config,
        if include_viewer_models {
            &scene.model
        } else {
            &empty_model
        },
        &scene.supports,
        &scene.layers,
        &estimates,
        &scene.viewer_parts,
    )?;
    Ok((
        slice_report(scene, output, estimates.resin_ml.unwrap_or_default())?,
        viewer_report(scene, viewer_output)?,
    ))
}

/// Exports transformed triangles, generated supports, and every sliced contour
/// to the compact binary scene consumed by the Qt/OpenGL viewer.
pub fn export_viewer_scene(
    input: impl AsRef<Path>,
    output: impl AsRef<Path>,
    config: &SlicerConfig,
) -> Result<ViewerSceneReport> {
    let output = output.as_ref();
    let scene = prepare_scene(input.as_ref(), config)?;
    write_viewer_scene(output, &scene.config, &scene.model, &scene.supports, &scene.layers)?;
    Ok(ViewerSceneReport {
        model_triangle_count: scene.model.triangles.len(),
        support_triangle_count: scene.supports.triangles.len(),
        support_count: scene.support_count,
        layer_count: scene.layers.len() as u32,
        output_bytes: std::fs::metadata(output)?.len(),
    })
}

/// Exports a combined multi-model plate for sliced-layer inspection.
pub fn export_project_viewer_scene(
    project: &SceneProject,
    output: impl AsRef<Path>,
) -> Result<ViewerSceneReport> {
    let output = output.as_ref();
    let scene = prepare_project(project)?;
    write_viewer_scene(
        output,
        &scene.config,
        &scene.model,
        &scene.supports,
        &scene.layers,
    )?;
    viewer_report(&scene, output)
}

/// Exports one independently selectable object while using the complete PCB
/// source set as its alignment reference. Mesh objects are isolated directly;
/// Gerber/DRL objects keep the common KiCad source centre used by final slicing.
pub fn export_project_object_viewer_scene(
    project: &SceneProject,
    object_index: usize,
    output: impl AsRef<Path>,
) -> Result<ViewerSceneReport> {
    let target = project.objects.get(object_index).ok_or_else(|| {
        Error::InvalidModel(format!("scene object index {object_index} is out of range"))
    })?;
    if !target.visible {
        return Err(Error::InvalidModel(format!(
            "scene object index {object_index} is hidden"
        )));
    }
    let mut isolated = project.clone();
    let scene = if target.source_type == SceneObjectType::Model {
        for (index, object) in isolated.objects.iter_mut().enumerate() {
            object.visible = index == object_index;
        }
        prepare_project(&isolated)?
    } else {
        if isolated.objects[object_index].source_type == SceneObjectType::Drill {
            isolated.objects[object_index].pcb.drill_mode = pcb::DrillMode::Expose;
        }
        for object in &mut isolated.objects {
            if object.source_type == SceneObjectType::Model {
                object.visible = false;
            }
        }
        let artwork_index = isolated
            .objects
            .iter()
            .take(object_index)
            .filter(|object| object.visible && object.source_type != SceneObjectType::Model)
            .count();
        prepare_project_filtered(&isolated, Some(artwork_index))?
    };
    let output = output.as_ref();
    write_viewer_scene(
        output,
        &scene.config,
        &scene.model,
        &scene.supports,
        &scene.layers,
    )?;
    viewer_report(&scene, output)
}

/// Exports only one transformed mesh for interactive editing.  It deliberately
/// omits support generation and layer slicing; those expensive operations are
/// performed once, when the user explicitly presses Slice.
pub fn export_project_model_viewer_scene(
    project: &SceneProject,
    object_index: usize,
    output: impl AsRef<Path>,
) -> Result<ViewerSceneReport> {
    export_model_preview(project, object_index, output, false)
}

/// Optionally include a triangle-to-part map for the interactive import dialog.
pub fn export_model_preview(
    project: &SceneProject,
    object_index: usize,
    output: impl AsRef<Path>,
    detect_parts: bool,
) -> Result<ViewerSceneReport> {
    let object = project.objects.get(object_index).ok_or_else(|| {
        Error::InvalidModel(format!("scene object index {object_index} is out of range"))
    })?;
    if !object.visible || object.source_type != SceneObjectType::Model {
        return Err(Error::InvalidModel(format!(
            "scene object index {object_index} is not a visible mesh"
        )));
    }
    let mut config = project.config.clone();
    config.transform = object.transform.clone();
    config.supports = SupportConfig::default();
    validate_config(&config)?;
    let tessellation_error = tessellation_error_mm(&config);
    let mut mesh = object.load_model(&config.gmsh_path, tessellation_error)?;
    mesh.apply_transform(&config.transform)?;
    // The Workshop import preview uses the original indexed mesh. Keep its
    // triangle order and geometry when rebuilding the same preview. The
    // normal slice and live paths still perform sub-pixel repair.
    if object.workshop_node.is_none() {
        mesh.repair_for_slicing((tessellation_error * 0.01).max(1.0e-7))?;
    }
    let output = output.as_ref();
    let empty = Mesh {
        triangles: Vec::new(),
    };
    write_viewer_scene(output, &config, &mesh, &empty, &[])?;
    if detect_parts && object.workshop_node.is_none()
        && let Some((count, labels)) = import_parts::detect(&mesh)
    {
        viewer_scene::append_import_parts(output, count, &labels)?;
    }
    Ok(ViewerSceneReport {
        model_triangle_count: mesh.triangles.len(),
        support_triangle_count: 0,
        support_count: 0,
        layer_count: 0,
        output_bytes: std::fs::metadata(output)?.len(),
    })
}

fn slice_report(scene: &PreparedScene, output: &Path, estimated_volume_ml: f64) -> Result<SliceReport> {
    Ok(SliceReport {
        triangle_count: scene.model.triangles.len() + scene.supports.triangles.len(),
        model_triangle_count: scene.model.triangles.len(),
        support_triangle_count: scene.supports.triangles.len(),
        support_count: scene.support_count,
        layer_count: scene.layers.len() as u32,
        bounds_mm: scene.bounds,
        estimated_volume_ml,
        output_bytes: std::fs::metadata(output)?.len(),
    })
}

fn viewer_report(scene: &PreparedScene, output: &Path) -> Result<ViewerSceneReport> {
    Ok(ViewerSceneReport {
        model_triangle_count: scene.model.triangles.len(),
        support_triangle_count: scene.supports.triangles.len(),
        support_count: scene.support_count,
        layer_count: scene.layers.len() as u32,
        output_bytes: std::fs::metadata(output)?.len(),
    })
}

fn prepare_scene(input: &Path, config: &SlicerConfig) -> Result<PreparedScene> {
    let source_type = if input
        .extension()
        .and_then(|extension| extension.to_str())
        .is_some_and(|extension| extension.eq_ignore_ascii_case("svg"))
    {
        SceneObjectType::Svg
    } else {
        SceneObjectType::Model
    };
    prepare_project(&SceneProject {
        config: config.clone(),
        objects: vec![SceneObjectConfig {
            input: input.to_owned(),
            workshop_node: None,
            cavity_start: None,
            lattice_start: None,
            workshop_supports: None,
            support_rotation_z_deg: None,
            support_source_xy_mm: None,
            copy_source: None,
            source_type,
            visible: true,
            transform: config.transform.clone(),
            supports: config.supports.clone(),
            pcb: pcb::PcbObjectConfig::default(),
        }],
    })
}

fn prepare_project(project: &SceneProject) -> Result<PreparedScene> {
    prepare_project_filtered(project, None)
}

fn prepare_project_filtered(
    project: &SceneProject,
    artwork_filter: Option<usize>,
) -> Result<PreparedScene> {
    let scene = prepare_project_using(project, artwork_filter, |_, instance, config| {
        prepare_uncached_model(instance, config)
    })?;
    for warning in &scene.warnings {
        eprintln!("{warning}");
    }
    Ok(scene)
}

fn instance_config(config: &SlicerConfig, instance: &SceneObjectConfig) -> Result<SlicerConfig> {
    let mut config = config.clone();
    config.transform = instance.transform.clone();
    config.supports = instance.supports.with_workshop_parameters();
    if instance.support_rotation_z_deg.is_some_and(|yaw| !yaw.is_finite()) {
        return Err(Error::InvalidModel("support rotation must be finite".into()));
    }
    if instance
        .support_source_xy_mm
        .is_some_and(|xy| xy.iter().any(|value| !value.is_finite()))
    {
        return Err(Error::InvalidModel("support source position must be finite".into()));
    }
    validate_config(&config)?;
    Ok(config)
}

fn prepare_model_geometry(
    instance: &SceneObjectConfig,
    instance_config: &SlicerConfig,
) -> Result<(PreparedModel, f64, f64)> {
    let mut timings = timing::Timings::new("model");
    let tessellation_error = tessellation_error_mm(instance_config);
    let weld_tolerance = (tessellation_error * 0.01).max(1.0e-7);
    let stitch_tolerance = contour_tolerance_mm(instance_config);
    let mut instance_mesh = instance.load_model(&instance_config.gmsh_path, tessellation_error)?;
    live::check_cancelled()?;
    timings.lap("import");
    let planar_origin = instance_mesh.apply_transform(&instance_config.transform)?;
    live::check_cancelled()?;
    timings.lap("transform");
    let lattice_start = instance
        .lattice_start
        .filter(|&start| start > 0 && start < instance_mesh.triangles.len());
    let lattice = lattice_start.map(|start| Mesh {
        triangles: instance_mesh.triangles.split_off(start),
    });
    let source_boundary = instance.cavity_start
        .filter(|&i| i > 0 && i < instance_mesh.triangles.len());
    let mut cavity_start = instance_mesh.weld_partitioned(weld_tolerance, false, source_boundary)?;
    timings.lap("repair");
    // A support platform is a separate printable foundation, not a slab
    // fused through the first millimetres of the model. Lift only as much
    // as required to place the transformed model above the platform and
    // leave enough room for the configured foot/trunk/tip transition.
    // An explicit positive Z offset already contributes to that clearance.
    let supports_requested = instance_config.supports.wants_supports();
    let support_lift = if supports_requested {
        support_model_lift(
            &instance_config.supports,
            instance_config.print.layer_height_mm,
            &instance_config.transform,
            instance_mesh.bounds().0.z,
        )
    } else {
        0.0
    };
    if support_lift > 0.0 {
        translate_mesh_z(&mut instance_mesh, support_lift);
    }
    let topology_verified_cad = cfg!(anycubic_occt)
        && instance
            .input
            .extension()
            .and_then(|extension| extension.to_str())
            .is_some_and(|extension| {
                matches!(
                    extension.to_ascii_lowercase().as_str(),
                    "step" | "stp" | "iges" | "igs"
                )
            });
    let model_gap = model_gap_mm(
        &instance_mesh,
        topology_verified_cad,
        &instance_config,
        tessellation_error,
    );
    let layers = geometry::slice_model_contours(
        &instance_mesh,
        instance_config.print.layer_height_mm,
        stitch_tolerance,
        model_gap,
    );
    let instance_layers = match layers {
        Err(Error::InvalidModel(message)) if instance.workshop_node.is_some()
            && message.contains("open/non-manifold contour") => {
            // Workshop can save paired coincident triangles at a perforation seam.
            // Dropping just one of the pair changes the parity of that section.
            let mut saved_mesh = instance.load_model(&instance_config.gmsh_path, tessellation_error)?;
            saved_mesh.apply_transform(&instance_config.transform)?;
            if let Some(first) = lattice_start {
                saved_mesh.triangles.truncate(first);
            }
            cavity_start = saved_mesh.weld_partitioned(weld_tolerance, true, source_boundary)?;
            translate_mesh_z(&mut saved_mesh, support_lift);
            let layers = geometry::slice_model_contours(&saved_mesh,
                instance_config.print.layer_height_mm, stitch_tolerance, model_gap)?;
            instance_mesh = saved_mesh;
            layers
        }
        result => result?,
    };
    let (instance_layers, lattice_start) = if let Some(mut lattice_mesh) = lattice {
        if support_lift > 0.0 {
            translate_mesh_z(&mut lattice_mesh, support_lift);
        }
        let layer_height = instance_config.print.layer_height_mm;
        let lattice_layers = geometry::slice_infill_contours(&lattice_mesh, layer_height, stitch_tolerance)?;
        let layers = geometry::merge_layers(instance_layers, lattice_layers, layer_height)?;
        let start = instance_mesh.triangles.len();
        instance_mesh.triangles.extend(lattice_mesh.triangles);
        (layers, Some(start))
    } else {
        (instance_layers, None)
    };
    timings.lap("model analysis layers");
    Ok((
        PreparedModel {
            mesh: instance_mesh,
            cavity_start,
            lattice_start,
            layers: instance_layers,
            planar_origin,
        },
        support_lift,
        model_gap,
    ))
}

fn lifted_support_config(config: &SupportConfig, lift: f64) -> SupportConfig {
    let mut config = config.clone();
    if lift > 0.0 {
        for point in config.manual_points.iter_mut().chain(config.automatic_points.iter_mut().flatten()) {
            point.contact_mm[2] += lift;
            if let Some(base_z) = point.base_z_mm.as_mut()
                && *base_z > 1.0e-6
            {
                *base_z += lift;
            }
        }
    }
    config
}

fn restore_unsupported_model(
    mut model: PreparedModel,
    generated: &support::GeneratedSupports,
    lift: f64,
    gap: f64,
    config: &SlicerConfig,
) -> Result<PreparedModel> {
    if generated.count == 0 && lift > 0.0 {
        // Auto lift is only part of the final placement when a route exists.
        translate_mesh_z(&mut model.mesh, -lift);
        let layer_height = config.print.layer_height_mm;
        let tolerance = contour_tolerance_mm(config);
        if let Some(start) = model.lattice_start {
            let lattice = Mesh { triangles: model.mesh.triangles.split_off(start) };
            let shell = geometry::slice_model_contours(&model.mesh, layer_height, tolerance, gap)?;
            let infill = geometry::slice_infill_contours(&lattice, layer_height, tolerance)?;
            model.layers = geometry::merge_layers(shell, infill, layer_height)?;
            model.mesh.triangles.extend(lattice.triangles);
        } else {
            model.layers = geometry::slice_model_contours(&model.mesh, layer_height, tolerance, gap)?;
        }
    }
    Ok(model)
}

fn prepare_uncached_model(
    instance: &SceneObjectConfig,
    config: &SlicerConfig,
) -> Result<(PreparedModel, support::GeneratedSupports)> {
    let (model, lift, gap) = prepare_model_geometry(instance, config)?;
    let mut timings = timing::Timings::new("model");
    let support_config = instance.support_geometry_config(config);
    let generated = if let std::borrow::Cow::Owned(support_config) = support_config {
        let (source, support_lift, _) = prepare_model_geometry(instance, &support_config)?;
        let mut result = generate_uncached_supports(instance, &support_config, &source, support_lift)?;
        live::rotate_supports_xy(
            &mut result,
            source.planar_origin,
            model.planar_origin,
            config.transform.rotation_deg[2] - support_config.transform.rotation_deg[2],
        );
        result
    } else {
        generate_uncached_supports(instance, config, &model, lift)?
    };
    timings.lap("generate supports");
    Ok((
        restore_unsupported_model(model, &generated, lift, gap, config)?,
        generated,
    ))
}

fn generate_uncached_supports(
    instance: &SceneObjectConfig,
    config: &SlicerConfig,
    model: &PreparedModel,
    lift: f64,
) -> Result<support::GeneratedSupports> {
    Ok(match workshop::restore_scene_supports(instance, config, &model.mesh)? {
        Some(generated) => generated,
        None => support::generate_supports_cached(
            &model.mesh,
            &lifted_support_config(&config.supports, lift),
            config.machine.build_volume_mm,
            config.print.layer_height_mm,
            Some(&model.layers),
            &mut support::SupportCache::for_geometry(model.cavity_start),
        )?,
    })
}

struct PreparedPart {
    raft_plan: Option<support::RaftPlan>,
    model: Mesh,
    supports: Mesh,
    layers: Vec<Vec<geometry::LayerSlice>>,
    support_count: usize,
}

#[derive(Clone, Copy)]
struct CopyPlacement {
    yaw_deg: f64,
    sin: f64,
    cos: f64,
    translation: [f64; 2],
}

impl CopyPlacement {
    fn between(source: &Transform, copy: &Transform, model: &Mesh) -> Result<Self> {
        let from = source.translation_mm;
        let to = copy.translation_mm;
        let yaw_deg = (copy.rotation_deg[2] - source.rotation_deg[2]) % 360.0;
        if !yaw_deg.is_finite()
            || !to.iter().all(|value| value.is_finite())
            || from[2] != to[2]
            || source.scale != copy.scale
            || source.rotation_deg[..2] != copy.rotation_deg[..2]
        {
            return Err(Error::InvalidModel(
                "linked model shape or height differs from its source".into(),
            ));
        }
        let (sin, cos) = yaw_deg.to_radians().sin_cos();
        let mut placement = Self {
            yaw_deg,
            sin,
            cos,
            translation: [to[0] - from[0], to[1] - from[1]],
        };
        if yaw_deg != 0.0 {
            // The Move fields specify the XY centre of the rotated bounds.
            // Recenter the same mesh and apply that placement to its supports
            // and contours, including for asymmetric models.
            let (min, max) = model.bounds();
            let mut rotated_min = [f64::INFINITY; 2];
            let mut rotated_max = [f64::NEG_INFINITY; 2];
            for point in model.triangles.iter().flat_map(|triangle| triangle.0) {
                let [x, y] = placement.rotate(point.x, point.y);
                rotated_min = [rotated_min[0].min(x), rotated_min[1].min(y)];
                rotated_max = [rotated_max[0].max(x), rotated_max[1].max(y)];
            }
            placement.translation[0] += (min.x + max.x - rotated_min[0] - rotated_max[0]) * 0.5;
            placement.translation[1] += (min.y + max.y - rotated_min[1] - rotated_max[1]) * 0.5;
        }
        Ok(placement)
    }

    fn rotate(self, x: f64, y: f64) -> [f64; 2] {
        [self.cos * x - self.sin * y, self.sin * x + self.cos * y]
    }

    fn place(self, x: f64, y: f64) -> [f64; 2] {
        let [x, y] = self.rotate(x, y);
        [x + self.translation[0], y + self.translation[1]]
    }

    fn matrix(self) -> [f64; 16] {
        let Self {
            sin,
            cos,
            translation: [x, y],
            ..
        } = self;
        [
            cos, sin, 0.0, 0.0, -sin, cos, 0.0, 0.0, 0.0, 0.0, 1.0, 0.0, x, y, 0.0, 1.0,
        ]
    }
}

fn section_part(
    model: PreparedModel,
    mut supports: support::GeneratedSupports,
    config: &SlicerConfig,
    tolerance: f64,
    gap: f64,
) -> Result<PreparedPart> {
    supports.fit_raft(config)?;
    let height = config.print.layer_height_mm;
    let mut layers = vec![model.layers];
    if !supports.mesh.triangles.is_empty() {
        let base_start = supports.mesh.triangles.len() - supports.base_triangle_count;
        let base = Mesh {
            triangles: supports.mesh.triangles.split_off(base_start),
        };
        if !supports.mesh.triangles.is_empty() {
            layers.push(geometry::slice_support_mesh(
                &supports.mesh,
                height,
                tolerance,
                gap,
                &supports.raft_holes,
            )?);
        }
        if !base.triangles.is_empty() {
            layers.push(geometry::slice_support_base_contours(
                &base, height, tolerance,
            )?);
        }
        for hole in &supports.raft_holes {
            hole.append_walls(&mut supports.mesh.triangles);
        }
        supports.mesh.triangles.extend(base.triangles);
    }
    Ok(PreparedPart {
        raft_plan: supports.raft_plan,
        model: model.mesh,
        supports: supports.mesh,
        layers,
        support_count: supports.count,
    })
}

fn append_copy_placement(
    config: &SlicerConfig,
    gap: f64,
    part: &PreparedPart,
    placement: CopyPlacement,
    model: &mut Mesh,
    supports: &mut Mesh,
    layers: &mut Vec<Vec<geometry::LayerSlice>>,
) -> Result<()> {
    let start = supports.triangles.len();
    for (target, source) in [
        (&mut model.triangles, &part.model.triangles),
        (&mut supports.triangles, &part.supports.triangles),
    ] {
        for chunk in source.chunks(8192) {
            live::check_cancelled()?;
            target.extend(chunk.iter().copied().map(|mut triangle| {
                for point in &mut triangle.0 {
                    [point.x, point.y] = placement.place(point.x, point.y);
                }
                triangle
            }));
        }
    }
    let refit = part.raft_plan.as_ref().filter(|plan| {
        plan.outside(&supports.triangles[start..], config.machine.build_volume_mm)
    });
    let streams = if refit.is_some() { &part.layers[..1] } else { &part.layers };
    for stream in streams {
        live::check_cancelled()?;
        layers.push(
            stream
                .iter()
                .map(|layer| {
                    geometry::LayerSlice {
                        index: layer.index,
                        z: layer.z,
                        contours: layer
                            .contours
                            .iter()
                            .map(|contour| {
                                contour
                                    .iter()
                                    .map(|point| {
                                        let [x, y] = placement.place(point.x, point.y);
                                        geometry::Vec2 { x, y }
                                    })
                                    .collect()
                            })
                            .collect(),
                        // Encode segments once after combining the entire plate.
                        segments: Vec::new(),
                        signed_twice_area: layer.signed_twice_area,
                        bounds: layer.bounds,
                    }
                })
                .collect(),
        );
    }
    if let Some(plan) = refit {
        let mut plan = plan.clone();
        plan.transform(|x, y| placement.place(x, y));
        let mut copy = Mesh { triangles: supports.triangles.split_off(start) };
        let holes = plan.rebuild(&mut copy.triangles, config)?;
        let tolerance = contour_tolerance_mm(config);
        layers.push(geometry::slice_support_mesh(
            &copy, config.print.layer_height_mm, tolerance, gap, &holes,
        )?);
        for hole in holes {
            hole.append_walls(&mut copy.triangles);
        }
        supports.triangles.extend(copy.triangles);
    }
    Ok(())
}

fn prepare_project_using(
    project: &SceneProject,
    artwork_filter: Option<usize>,
    mut prepare_model: impl FnMut(
        usize,
        &SceneObjectConfig,
        &SlicerConfig,
    ) -> Result<(PreparedModel, support::GeneratedSupports)>,
) -> Result<PreparedScene> {
    if !project.objects.iter().any(|object| object.visible) {
        return Err(Error::InvalidModel(
            "scene project contains no visible objects".into(),
        ));
    }
    let visible_objects = project
        .objects
        .iter()
        .filter(|object| object.visible)
        .collect::<Vec<_>>();
    let visible_models = project
        .objects
        .iter()
        .enumerate()
        .filter(|(_, object)| object.visible && object.source_type == SceneObjectType::Model)
        .collect::<Vec<_>>();
    let visible_artwork = visible_objects
        .iter()
        .copied()
        .filter(|object| object.source_type != SceneObjectType::Model)
        .collect::<Vec<_>>();
    let mut effective_config = project.config.clone();
    if visible_models.is_empty() && !visible_artwork.is_empty() {
        let exposure = visible_artwork[0].pcb.exposure_s;
        if visible_artwork
            .iter()
            .any(|object| (object.pcb.exposure_s - exposure).abs() > 1.0e-9)
        {
            return Err(Error::InvalidModel(
                "all PCB objects in one exposure job must use the same exposure time".into(),
            ));
        }
        effective_config.print.bottom_layers = 1;
        effective_config.print.bottom_exposure_s = exposure;
        effective_config.print.exposure_s = exposure;
        effective_config.print.lift_height_mm = 0.0;
        effective_config.print.off_time_s = 0.0;
        effective_config.print.disable_resin_processing();
    }
    validate_config(&effective_config)?;
    let print_config = effective_config.clone();
    let scale = print_config.print.shrinkage_scale;
    if scale != [1.0; 3] {
        // Slice in the model's original coordinates, sampling Z at the
        // inverse-scaled step. Scale the assembled plate (including support
        // tips and holes) exactly once into printer coordinates afterwards.
        effective_config.print.layer_height_mm /= scale[2];
        for (size, factor) in effective_config
            .machine
            .build_volume_mm
            .iter_mut()
            .zip(scale)
        {
            *size /= factor;
        }
    }
    let mut model_mesh = Mesh {
        triangles: Vec::new(),
    };
    let mut model_layers = Vec::new();
    let mut supports = Mesh {
        triangles: Vec::new(),
    };
    let linked_sources = project
        .objects
        .iter()
        .filter(|object| object.visible)
        .filter_map(|object| object.copy_source)
        .collect::<HashSet<_>>();
    let mut copy_sources = HashMap::<usize, PreparedPart>::new();
    let mut remaining = HashMap::<usize, usize>::new();
    for &(index, instance) in &visible_models {
        *remaining
            .entry(instance.copy_source.unwrap_or(index))
            .or_default() += 1;
    }
    let mut support_count = 0;
    let stitch_tolerance = contour_tolerance_mm(&effective_config);
    let mut warnings = Vec::new();
    let gap = effective_config
        .machine
        .pixel_size_um
        .iter()
        .copied()
        .fold(0.0, f64::max)
        / 1000.0
        * 8.0;
    let mut viewer_parts = Vec::with_capacity(visible_models.len());
    for (index, instance) in visible_models {
        live::check_cancelled()?;
        let model_start = model_mesh.triangles.len();
        let support_start = supports.triangles.len();
        if let Some(source_index) = instance
            .copy_source
            .or_else(|| linked_sources.contains(&index).then_some(index))
        {
            let source = project
                .objects
                .get(source_index)
                .filter(|source| {
                    source.source_type == SceneObjectType::Model && source.copy_source.is_none()
                })
                .ok_or_else(|| Error::InvalidModel("invalid linked model source".into()))?;
            let part = match copy_sources.entry(source_index) {
                std::collections::hash_map::Entry::Occupied(entry) => entry.into_mut(),
                std::collections::hash_map::Entry::Vacant(entry) => {
                    let config = instance_config(&effective_config, source)?;
                    let (model, supports) = prepare_model(source_index, source, &config)?;
                    warnings.extend(
                        supports
                            .warnings
                            .iter()
                            .map(|warning| format!("Support warning: {warning}")),
                    );
                    entry.insert(section_part(
                        model,
                        supports,
                        &config,
                        stitch_tolerance,
                        gap,
                    )?)
                }
            };
            support_count += part.support_count;
            let placement =
                CopyPlacement::between(&source.transform, &instance.transform, &part.model)?;
            append_copy_placement(
                &instance_config(&effective_config, source)?,
                gap,
                part,
                placement,
                &mut model_mesh,
                &mut supports,
                &mut model_layers,
            )?;
            let remaining = remaining.get_mut(&source_index).unwrap();
            *remaining -= 1;
            if *remaining == 0 {
                copy_sources.remove(&source_index);
            }
        } else {
            let config = instance_config(&effective_config, instance)?;
            let (model, generated) = prepare_model(index, instance, &config)?;
            warnings.extend(
                generated
                    .warnings
                    .iter()
                    .map(|warning| format!("Support warning: {warning}")),
            );
            support_count += generated.count;
            let part = section_part(model, generated, &config, stitch_tolerance, gap)?;
            model_mesh.triangles.extend(part.model.triangles);
            supports.triangles.extend(part.supports.triangles);
            model_layers.extend(part.layers);
        }
        viewer_parts.push([
            index,
            model_mesh.triangles.len() - model_start,
            supports.triangles.len() - support_start,
        ]);
    }
    let pcb_only = model_layers.is_empty();
    let artwork = if visible_artwork.is_empty() {
        None
    } else {
        Some(if let Some(index) = artwork_filter {
            pcb::prepare_scene_artwork_object(&visible_artwork, &effective_config, index)?
        } else {
            pcb::prepare_scene_artwork(&visible_artwork, &effective_config)?
        })
    };
    let mut scene = if pcb_only {
        PreparedScene {
            config: effective_config.clone(),
            model: Mesh {
                triangles: Vec::new(),
            },
            supports,
            layers: Vec::new(),
            support_count,
            viewer_parts: Vec::new(),
            bounds: [0.0; 6],
            volume_mm3: 0.0,
            previews: None,
            pcb_only,
            warnings: Vec::new(),
        }
    } else {
        prepare_loaded_scene(
            model_mesh,
            model_layers,
            supports,
            support_count,
            &effective_config,
            stitch_tolerance,
        )?
    };
    scene.viewer_parts = viewer_parts;
    if let Some(artwork) = artwork {
        warnings.extend(
            artwork
                .warnings
                .iter()
                .map(|warning| format!("PCB warning: {warning}")),
        );
        let artwork_top = artwork.layers.len() as f64 * effective_config.print.layer_height_mm;
        scene.layers = geometry::merge_layers(
            scene.layers,
            artwork.layers,
            effective_config.print.layer_height_mm,
        )?;
        if pcb_only {
            scene.bounds = [
                artwork.bounds[0],
                artwork.bounds[1],
                0.0,
                artwork.bounds[2],
                artwork.bounds[3],
                artwork_top,
            ];
            scene.previews = Some(artwork.previews);
        } else {
            scene.bounds[0] = scene.bounds[0].min(artwork.bounds[0]);
            scene.bounds[1] = scene.bounds[1].min(artwork.bounds[1]);
            scene.bounds[2] = scene.bounds[2].min(0.0);
            scene.bounds[3] = scene.bounds[3].max(artwork.bounds[2]);
            scene.bounds[4] = scene.bounds[4].max(artwork.bounds[3]);
            scene.bounds[5] = scene.bounds[5].max(artwork_top);
        }
        // Recalculate from the final common layer stream. This also avoids
        // double-counting PCB and mesh contours when they occupy one layer.
        scene.volume_mm3 = scene
            .layers
            .iter()
            .map(|layer| layer.area() * effective_config.print.layer_height_mm)
            .sum();
    }
    let segment_limit = effective_config.machine.max_segments_per_layer;
    if scene
        .layers
        .iter()
        .any(|layer| layer.segments.len() > segment_limit)
    {
        let finest_pixel_mm = effective_config
            .machine
            .pixel_size_um
            .into_iter()
            .fold(f64::INFINITY, f64::min)
            / 1000.0;
        geometry::compact_over_budget(&mut scene.layers, segment_limit, finest_pixel_mm / 32.0)?;
        if let Some(layer) = scene
            .layers
            .iter()
            .find(|layer| layer.segments.len() > segment_limit)
        {
            return Err(Error::InvalidModel(format!(
                "layer {} contains {} segments after sub-pixel compaction, exceeding machine limit {}",
                layer.index,
                layer.segments.len(),
                segment_limit,
            )));
        }
        scene.volume_mm3 = scene
            .layers
            .iter()
            .map(|layer| layer.area() * effective_config.print.layer_height_mm)
            .sum();
    }
    if scale != [1.0; 3] {
        for triangle in scene
            .model
            .triangles
            .iter_mut()
            .chain(&mut scene.supports.triangles)
        {
            for point in &mut triangle.0 {
                point.x *= scale[0];
                point.y *= scale[1];
                point.z *= scale[2];
            }
        }
        for layer in &mut scene.layers {
            layer.scale_to_plate(scale);
        }
        for (bound, factor) in scene.bounds.iter_mut().zip(scale.into_iter().cycle()) {
            *bound *= factor;
        }
        scene.volume_mm3 *= scale.iter().product::<f64>();
    }
    scene.config = print_config;
    scene.warnings = warnings;
    Ok(scene)
}

fn required_support_model_minimum_z(supports: &SupportConfig, layer_height_mm: f64) -> f64 {
    let effective_supports = supports.with_workshop_parameters();
    let supports = &effective_supports;
    // Match the actual collision capsules in support::find_tree_route. A
    // branch's shared trunk may be wider than an individual arm; using only
    // tip_height left its capsule touching the model bottom even though the
    // rendered solids looked separated.
    let contact_clearance = (supports.tip_diameter_mm * 0.5).max(supports.collision_clearance_mm);
    let tree = support::uses_tree(supports);
    let trunk_collision_radius = if tree {
        supports.branch_max_trunk_diameter_mm * 0.5 + contact_clearance
    } else {
        supports.trunk_diameter_mm * 0.5 + contact_clearance
    };
    let geometry_clearance = supports.base_height_mm
        + supports.trunk_diameter_mm
        + supports.tip_height_mm.max(trunk_collision_radius)
        + layer_height_mm;
    let foundation = if supports.base_type == SupportBaseType::Raft {
        supports.platform_thickness_mm
    } else {
        0.0
    };
    foundation + supports.min_height_mm.max(geometry_clearance)
}

fn support_model_lift(
    supports: &SupportConfig,
    layer_height_mm: f64,
    transform: &Transform,
    transformed_minimum_z: f64,
) -> f64 {
    // The editor deliberately uses Z=0 as Auto. A positive Z offset is an
    // explicit absolute placement and must remain unchanged when supports are
    // generated or regenerated, even when it is below the automatic floor.
    if transform.translation_mm[2].abs() > 1.0e-9 {
        0.0
    } else {
        let clearance = required_support_model_minimum_z(supports, layer_height_mm);
        let default_lift = if supports.workshop.is_some() { 5.0 } else { 0.0 };
        (clearance.max(default_lift) - transformed_minimum_z).max(0.0)
    }
}

fn model_gap_mm(
    mesh: &Mesh,
    topology_verified_cad: bool,
    config: &SlicerConfig,
    tessellation_error: f64,
) -> f64 {
    let generic_gap = config
        .machine
        .pixel_size_um
        .iter()
        .copied()
        .fold(0.0_f64, f64::max)
        / 1000.0
        * 8.0;
    if topology_verified_cad {
        let (minimum, maximum) = mesh.bounds();
        let diagonal = (maximum - minimum).length_squared().sqrt();
        (8.0 * diagonal * tessellation_error)
            .sqrt()
            .clamp(generic_gap, 3.0)
    } else {
        generic_gap
    }
}

fn translate_mesh_z(mesh: &mut Mesh, delta_z: f64) {
    for point in mesh
        .triangles
        .iter_mut()
        .flat_map(|triangle| triangle.0.iter_mut())
    {
        point.z += delta_z;
    }
}

fn prepare_loaded_scene(
    model: Mesh,
    model_layers: Vec<Vec<geometry::LayerSlice>>,
    supports: Mesh,
    support_count: usize,
    config: &SlicerConfig,
    stitch_tolerance: f64,
) -> Result<PreparedScene> {
    let mut timings = timing::Timings::new("scene");
    if model.triangles.is_empty() {
        return Err(Error::InvalidModel(
            "scene contains no model triangles".into(),
        ));
    }
    let (mut minimum, mut maximum) = model.bounds();
    if !supports.triangles.is_empty() {
        let (support_min, support_max) = supports.bounds();
        minimum = minimum.min(support_min);
        maximum = maximum.max(support_max);
    }
    let size = [
        maximum.x - minimum.x,
        maximum.y - minimum.y,
        maximum.z - minimum.z,
    ];
    if size
        .iter()
        .zip(config.machine.build_volume_mm)
        .any(|(model, build)| *model > build + stitch_tolerance)
    {
        return Err(Error::InvalidModel(format!(
            "transformed model size {:.3} x {:.3} x {:.3} mm exceeds build volume {:.3} x {:.3} x {:.3} mm",
            size[0],
            size[1],
            size[2],
            config.machine.build_volume_mm[0],
            config.machine.build_volume_mm[1],
            config.machine.build_volume_mm[2]
        )));
    }
    let half_x = config.machine.build_volume_mm[0] * 0.5;
    let half_y = config.machine.build_volume_mm[1] * 0.5;
    if minimum.x < -half_x - stitch_tolerance
        || maximum.x > half_x + stitch_tolerance
        || minimum.y < -half_y - stitch_tolerance
        || maximum.y > half_y + stitch_tolerance
        || minimum.z < -stitch_tolerance
        || maximum.z > config.machine.build_volume_mm[2] + stitch_tolerance
    {
        return Err(Error::InvalidModel(format!(
            "transformed model bounds [{:.3}, {:.3}] x [{:.3}, {:.3}] x [{:.3}, {:.3}] mm lie outside the centered build volume",
            minimum.x, maximum.x, minimum.y, maximum.y, minimum.z, maximum.z
        )));
    }
    timings.lap("bounds and validation");
    let mut layers = geometry::combine_layers(model_layers, config.print.layer_height_mm)?;
    // The highest vertex may lie below the last candidate slice midpoint.
    // Keep interior gaps and the original Z indices, omit empty exposures at EOF.
    while layers.len() > 1 && layers.last().is_some_and(|layer| layer.segments.is_empty()) {
        layers.pop();
    }
    timings.lap("layers and merge");
    let volume_mm3 = layers
        .iter()
        .map(|layer| layer.area() * config.print.layer_height_mm)
        .sum::<f64>();
    Ok(PreparedScene {
        config: config.clone(),
        model,
        supports,
        layers,
        support_count,
        viewer_parts: Vec::new(),
        bounds: [
            minimum.x, minimum.y, minimum.z, maximum.x, maximum.y, maximum.z,
        ],
        volume_mm3,
        previews: None,
        pcb_only: false,
        warnings: Vec::new(),
    })
}

/// Surface tessellation targets half an XY pixel, capped at the printer's
/// practical 10 µm Z resolution. This value is a chordal-error goal; Gmsh's
/// scale- and curvature-aware edge sizing is derived from it.
fn tessellation_error_mm(config: &SlicerConfig) -> f64 {
    let half_xy_pixel = config
        .machine
        .pixel_size_um
        .iter()
        .copied()
        .fold(f64::INFINITY, f64::min)
        / 2000.0;
    half_xy_pixel.clamp(0.001, 0.01)
}

/// Endpoints closer than the smallest LCD pixel are physically indistinguishable
/// on the target machine. Keeping the cap at 25 µm repairs
/// float/tessellation cracks without silently bridging macroscopic shell gaps.
fn contour_tolerance_mm(config: &SlicerConfig) -> f64 {
    let xy_pixel = config
        .machine
        .pixel_size_um
        .iter()
        .copied()
        .fold(f64::INFINITY, f64::min)
        / 1000.0;
    xy_pixel.clamp(1.0e-5, 0.025)
}

fn validate_config(config: &SlicerConfig) -> Result<()> {
    if config.hollow {
        return Err(Error::UnsupportedSlicerOption(
            "model hollowing is not implemented yet",
        ));
    }
    if config.xy_offset_mm != 0.0 {
        return Err(Error::UnsupportedSlicerOption(
            "XY contour offset is not implemented yet",
        ));
    }
    if config
        .machine
        .build_volume_mm
        .iter()
        .any(|value| !value.is_finite() || *value <= 0.0)
    {
        return Err(Error::InvalidModel(
            "machine build-volume dimensions must be finite and positive".into(),
        ));
    }
    if config.machine.resolution.contains(&0)
        || config
            .machine
            .pixel_size_um
            .iter()
            .any(|value| !value.is_finite() || *value <= 0.0)
        || config.machine.max_segments_per_layer == 0
    {
        return Err(Error::InvalidModel(
            "machine resolution, pixel size, and segment limit must be positive".into(),
        ));
    }
    if let Some(workshop) = config.supports.workshop.as_ref() {
        workshop.validate()?;
    }
    let effective_supports = config.supports.with_workshop_parameters();
    let supports = &effective_supports;
    for (name, value, allow_zero) in [
        (
            "support overhang angle",
            supports.overhang_angle_deg,
            supports.workshop.is_some(),
        ),
        ("support spacing", supports.spacing_mm, false),
        ("support density", supports.density_per_cm2, true),
        (
            "minimum support spacing",
            supports.minimum_support_spacing_mm,
            false,
        ),
        (
            "maximum support spacing",
            supports.maximum_support_spacing_mm,
            false,
        ),
        (
            "island size threshold",
            supports.island_size_threshold_mm2,
            true,
        ),
        ("support tip diameter", supports.tip_diameter_mm, false),
        ("support trunk diameter", supports.trunk_diameter_mm, false),
        ("support base diameter", supports.base_diameter_mm, false),
        ("support tip height", supports.tip_height_mm, false),
        ("support tip angle", supports.tip_angle_deg, false),
        ("support contact offset", supports.contact_offset_mm, true),
        (
            "minimum wall thickness",
            supports.minimum_wall_thickness_mm,
            true,
        ),
        ("support base height", supports.base_height_mm, true),
        (
            "support platform thickness",
            supports.platform_thickness_mm,
            false,
        ),
        ("support platform outset", supports.platform_outset_mm, true),
        ("support minimum height", supports.min_height_mm, true),
        ("support maximum height", supports.max_height_mm, false),
        (
            "maximum unsupported length",
            supports.maximum_unsupported_length_mm,
            false,
        ),
        ("pillar angle", supports.pillar_angle_deg, true),
        ("pillar taper", supports.pillar_taper, true),
        (
            "support collision clearance",
            supports.collision_clearance_mm,
            true,
        ),
        ("branch diameter", supports.branch_diameter_mm, false),
        ("branch angle", supports.branch_angle_deg, false),
        (
            "maximum branch length",
            supports.maximum_branch_length_mm,
            false,
        ),
        (
            "branch merge distance",
            supports.branch_merge_distance_mm,
            false,
        ),
        (
            "branch maximum distance",
            supports.branch_max_distance_mm,
            false,
        ),
        (
            "branch maximum trunk diameter",
            supports.branch_max_trunk_diameter_mm,
            false,
        ),
        (
            "support reinforcement interval",
            supports.reinforcement_interval_mm,
            false,
        ),
        (
            "support reinforcement maximum span",
            supports.reinforcement_max_span_mm,
            false,
        ),
        (
            "support reinforcement thickness",
            supports.reinforcement_thickness_mm,
            false,
        ),
        ("bracing angle", supports.bracing_angle_deg, false),
        (
            "minimum bracing height",
            supports.minimum_bracing_height_mm,
            true,
        ),
        ("raft edge bevel", supports.raft_edge_bevel_mm, true),
        ("maximum layer area", supports.maximum_layer_area_mm2, false),
        ("load safety factor", supports.load_safety_factor, false),
        (
            "minimum feature size",
            supports.minimum_feature_size_mm,
            true,
        ),
    ] {
        if !value.is_finite() || value < 0.0 || (!allow_zero && value == 0.0) {
            return Err(Error::InvalidModel(format!("invalid {name}: {value}")));
        }
    }
    if !(-1.0..=1.0).contains(&supports.penetration_mm) {
        return Err(Error::InvalidModel(
            "contact depth must be between -1 and 1 mm".into(),
        ));
    }
    if supports.workshop.is_none()
        && (supports.overhang_angle_deg <= 1.0 || supports.overhang_angle_deg >= 89.0)
    {
        return Err(Error::InvalidModel(
            "support overhang angle must be between 1 and 89 degrees".into(),
        ));
    }
    if !(0.0..=100.0).contains(&supports.support_density_percent) {
        return Err(Error::InvalidModel(
            "support density must be between 0 and 100 percent".into(),
        ));
    }
    if supports.minimum_support_spacing_mm > supports.maximum_support_spacing_mm {
        return Err(Error::InvalidModel(
            "minimum support spacing must not exceed maximum support spacing".into(),
        ));
    }
    let routing_angles = if supports.workshop.is_some() {
        0.0..90.0
    } else {
        1.0..89.0
    };
    if !(1.0..89.0).contains(&supports.tip_angle_deg)
        || !routing_angles.contains(&supports.branch_angle_deg)
        || !routing_angles.contains(&supports.bracing_angle_deg)
        || !(0.0..89.0).contains(&supports.pillar_angle_deg)
    {
        return Err(Error::InvalidModel(
            "support tip/branch/bracing/pillar angles are outside their valid range".into(),
        ));
    }
    if supports.branch_diameter_mm < supports.tip_diameter_mm
        || supports.branch_diameter_mm > supports.branch_max_trunk_diameter_mm
    {
        return Err(Error::InvalidModel(
            "branch diameter must satisfy contact <= branch <= maximum trunk".into(),
        ));
    }
    if supports.workshop.is_none() && supports.raft_edge_bevel_mm > supports.platform_thickness_mm {
        return Err(Error::InvalidModel(
            "raft edge bevel must not exceed raft thickness".into(),
        ));
    }
    if supports.tip_diameter_mm > supports.trunk_diameter_mm
        || supports.trunk_diameter_mm > supports.base_diameter_mm
    {
        return Err(Error::InvalidModel(
            "support diameters must satisfy tip <= trunk <= base".into(),
        ));
    }
    if supports.min_height_mm > supports.max_height_mm {
        return Err(Error::InvalidModel(
            "support minimum height must not exceed maximum height".into(),
        ));
    }
    if supports.branch_max_children == 0 || supports.branch_max_children > 32 {
        return Err(Error::InvalidModel(
            "branch maximum children must be between 1 and 32".into(),
        ));
    }
    if supports.branch_max_trunk_diameter_mm < supports.trunk_diameter_mm
        || supports.branch_max_trunk_diameter_mm > supports.base_diameter_mm
    {
        return Err(Error::InvalidModel(
            "branch trunk diameters must satisfy trunk <= maximum trunk <= base".into(),
        ));
    }
    let minimum_segments = if supports.shape == SupportShape::Square {
        3
    } else {
        6
    };
    if !(minimum_segments..=128).contains(&supports.radial_segments) {
        return Err(Error::InvalidModel(format!(
            "support radial segment count must be between {minimum_segments} and 128"
        )));
    }
    let print = &config.print;
    for (name, value, allow_zero) in [
        ("layer height", print.layer_height_mm, false),
        ("bottom exposure", print.bottom_exposure_s, true),
        ("normal exposure", print.exposure_s, true),
        ("lift height", print.lift_height_mm, true),
        ("lift speed", print.lift_speed_mm_s, false),
        ("off time", print.off_time_s, true),
        ("retract speed", print.retract_speed(), false),
        ("wait before lift", print.wait_before_lift_s, true),
        ("wait after lift", print.wait_after_lift_s, true),
        ("bottom off time", print.bottom_off_time(), true),
        ("bottom wait before lift", print.bottom_wait_before_lift_s, true),
        ("bottom wait after lift", print.bottom_wait_after_lift_s, true),
    ] {
        if !value.is_finite() || value < 0.0 || (!allow_zero && value == 0.0) {
            return Err(Error::InvalidModel(format!("invalid {name}: {value}")));
        }
    }
    for step in print.normal_motion.iter().chain(&print.bottom_motion) {
        if !step.height.is_finite()
            || step.height < 0.0
            || [step.up_speed, step.down_speed].into_iter().any(|speed| {
                !speed.is_finite()
                    || speed < 0.0
                    || (print.two_stage_motion && step.height > 0.0 && speed == 0.0)
            })
        {
            return Err(Error::InvalidModel(
                "invalid two-stage lift or retract motion".into(),
            ));
        }
    }
    if !(1..=4).contains(&print.anti_alias) {
        return Err(Error::InvalidModel(
            "anti-alias level must be between 1 and 4".into(),
        ));
    }
    if print
        .shrinkage_scale
        .iter()
        .any(|factor| !(0.000_01..=9.99).contains(factor))
    {
        return Err(Error::InvalidModel(
            "shrinkage compensation must be between 0.001% and 999%".into(),
        ));
    }
    if [
        &print.release_film,
        &print.setting_name,
        &print.resin_brand,
        &print.resin_name,
    ]
    .into_iter()
    .any(|name| name.trim().is_empty() || name.contains('@'))
    {
        return Err(Error::InvalidModel(
            "invalid print profile name, resin or film".into(),
        ));
    }
    Ok(())
}

#[cfg(test)]
mod scene_tests {
    use super::*;

    #[test]
    fn linked_copies_section_a_hidden_source_once() {
        let mut source = object(fixture("test.stl"), SceneObjectType::Model);
        source.visible = false;
        source.supports.enabled = false;
        source.transform.translation_mm = [-35.0, 0.0, 0.0];
        let copies = [(-30.0, 0.0), (30.0, 0.0), (0.0, 67.0)].map(|(x, yaw)| {
            let mut copy = source.clone();
            copy.copy_source = Some(0);
            copy.input = PathBuf::new();
            copy.visible = true;
            copy.transform.translation_mm = [x, 0.0, 0.0];
            copy.transform.rotation_deg[2] = yaw;
            copy
        });
        let project = SceneProject {
            config: SlicerConfig::default(),
            objects: std::iter::once(source).chain(copies).collect(),
        };
        let mut prepared = Vec::new();
        let mut reference = None;
        let linked = prepare_project_using(&project, None, |index, source, config| {
            prepared.push(index);
            let (model, supports) = prepare_uncached_model(source, config)?;
            reference = Some(model.clone());
            Ok((model, supports))
        })
        .unwrap();
        assert_eq!(prepared, [0]);
        let reference = reference.unwrap();
        let (source_min, source_max) = reference.mesh.bounds();
        assert_eq!(
            linked.model.triangles.len(),
            reference.mesh.triangles.len() * 3
        );
        for (instance, pose) in linked
            .model
            .triangles
            .chunks_exact(reference.mesh.triangles.len())
            .zip(&project.objects[1..])
        {
            let bounds = Mesh {
                triangles: instance.to_vec(),
            }
            .bounds();
            let dx = pose.transform.translation_mm[0] - project.objects[0].transform.translation_mm[0];
            assert!(
                ((bounds.0.x + bounds.1.x - source_min.x - source_max.x) * 0.5 - dx).abs() < 1e-9
            );
            assert!(((bounds.0.y + bounds.1.y - source_min.y - source_max.y) * 0.5).abs() < 1e-9);
            let (sin, cos) = pose.transform.rotation_deg[2].to_radians().sin_cos();
            for (actual, original) in instance.iter().zip(&reference.mesh.triangles) {
                for (actual, original) in actual.0.iter().zip(original.0) {
                    assert!((actual.z - original.z).abs() < 1.0e-9);
                }
                let actual_edge = actual.0[1] - actual.0[0];
                let original_edge = original.0[1] - original.0[0];
                assert!((actual_edge.x - (cos * original_edge.x - sin * original_edge.y)).abs() < 1e-9);
                assert!((actual_edge.y - (sin * original_edge.x + cos * original_edge.y)).abs() < 1e-9);
            }
        }
        assert!((linked.layers[0].area() - 3.0 * reference.layers[0].area()).abs() < 1.0e-7);
        assert_eq!(linked.layers.len(), reference.layers.len());
    }

    fn fixture(name: &str) -> PathBuf {
        Path::new(env!("CARGO_MANIFEST_DIR"))
            .join("test")
            .join(name)
    }

    fn object(path: PathBuf, source_type: SceneObjectType) -> SceneObjectConfig {
        SceneObjectConfig {
            input: path,
            workshop_node: None,
            cavity_start: None,
            lattice_start: None,
            workshop_supports: None,
            support_rotation_z_deg: None,
            support_source_xy_mm: None,
            copy_source: None,
            source_type,
            visible: true,
            transform: Transform::default(),
            supports: SupportConfig::default(),
            pcb: pcb::PcbObjectConfig {
                auto_mirror_front_layers: false,
                ..pcb::PcbObjectConfig::default()
            },
        }
    }

    #[test]
    fn material_shrinkage_scales_plate_geometry_at_fixed_output_layer_height() {
        let mut project = SceneProject {
            config: SlicerConfig::default(),
            objects: vec![object(fixture("test.stl"), SceneObjectType::Model)],
        };
        project.objects[0].supports.enabled = false;
        project.config.print.layer_height_mm = 0.05 / 1.25;
        let base = prepare_project(&project).unwrap();
        project.config.print.layer_height_mm = 0.05;
        project.config.print.shrinkage_scale = [1.10, 0.90, 1.25];
        let compensated = prepare_project(&project).unwrap();

        for ((source, output), scale) in base.bounds.into_iter()
            .zip(compensated.bounds)
            .zip(project.config.print.shrinkage_scale.into_iter().cycle())
        {
            assert!((source * scale - output).abs() < 1.0e-7);
        }
        assert_eq!(compensated.config.print.layer_height_mm, 0.05);
        assert_eq!(compensated.layers.len(), base.layers.len());
        assert!((compensated.layers[0].z - base.layers[0].z * 1.25).abs() < 1.0e-9);
        assert!((compensated.volume_mm3 - base.volume_mm3 * (1.10 * 0.90 * 1.25)).abs() < 1.0e-6);
    }

    #[test]
    #[ignore = "requires the supplied BOSCH 3MF"]
    fn bosch_3mf_slices_with_automatic_workshop_supports() {
        let config = SlicerConfig {
            supports: SupportConfig::named_preset("heavy").unwrap(),
            ..Default::default()
        };
        let scene = prepare_scene(&fixture("BOSCH_12V_BATTERY_CHRG_5.3mf"), &config).unwrap();
        // Layer 1383 would expose an empty cross-section above the last face.
        assert_eq!(scene.layers.len(), 1382);
        assert!(scene.layers.last().unwrap().area() > 0.0);
        assert!(scene.support_count > 0);
    }

    #[test]
    #[ignore = "requires test/test_first_print.pwscene"]
    fn linked_button_refits_raft_without_moving_the_supports() {
        use super::mesh::Triangle;
        let mut project = workshop::import_scene(fixture("test_first_print.pwscene")).unwrap().project;
        let source = project.objects[4].clone();
        let mut copy = project.objects[8].clone();
        copy.copy_source = Some(0);
        let delta = copy.transform.translation_mm[1] - source.transform.translation_mm[1];
        project.objects = vec![source, copy];
        let scene = prepare_project(&project).unwrap();
        let half_depth = scene.config.machine.build_volume_mm[1] * 0.5;
        let n = scene.viewer_parts[0][2];
        let (original, placed) = scene.supports.triangles.split_at(n);
        let max_y = |mesh: &[Triangle]| mesh.iter().flat_map(|t| t.0)
            .map(|p| p.y).fold(f64::NEG_INFINITY, f64::max);
        assert!(max_y(original) + delta > half_depth);
        assert!((max_y(placed) - half_depth).abs() < 1e-6);
        let shafts = |mesh: &[Triangle]| mesh.iter().flat_map(|t| t.0)
            .filter(|p| p.z > 1.).map(|p| p.y).collect::<Vec<_>>();
        let (a, b) = (shafts(original), shafts(placed));
        assert!(!a.is_empty());
        assert_eq!(a.len(), b.len());
        assert!(a.iter().zip(b).all(|(y, moved)| (y + delta - moved).abs() < 1e-6));
    }

    #[test]
    #[ignore = "requires test/test_first_print.pwscene"]
    fn imported_bottom_retains_perforations_in_sliced_geometry() {
        let scene = workshop::import_scene(fixture("test_first_print.pwscene")).unwrap();
        let index = scene.names.iter().position(|name| name == "Bottom.STEP").unwrap();
        let mut project = scene.project;
        project.objects = vec![project.objects.swap_remove(index)];
        let prepared = prepare_project(&project).unwrap();
        assert_eq!(prepared.viewer_parts, [[0, prepared.model.triangles.len(), prepared.supports.triangles.len()]]);
        for layer in &prepared.layers[..2] {
            let negative = layer.contours.iter().filter(|c| {
                c.iter().zip(c.iter().cycle().skip(1)).map(|(a, b)| a.x * b.y - a.y * b.x)
                    .sum::<f64>() < 0.0
            }).count();
            assert!(negative > 0, "missing perforations at {}", layer.z);
        }
    }

    #[test]
    fn support_platform_clearance_lifts_the_model_above_the_raft() {
        let supports = SupportConfig::medium();
        let effective = supports.with_workshop_parameters();
        let floor = required_support_model_minimum_z(&supports, 0.05);
        let contact_clearance = (effective.tip_diameter_mm * 0.5).max(0.3);
        let trunk_collision_radius =
            effective.branch_max_trunk_diameter_mm * 0.5 + contact_clearance;
        let expected_clearance = effective.base_height_mm
            + effective.trunk_diameter_mm
            + effective.tip_height_mm.max(trunk_collision_radius)
            + 0.05;
        assert!((floor - (effective.platform_thickness_mm + expected_clearance)).abs() < 1.0e-9);
        assert!(floor > effective.platform_thickness_mm);
    }

    #[test]
    fn zero_z_selects_auto_lift_but_positive_z_is_fixed() {
        let supports = SupportConfig::medium();
        let automatic = Transform::default();
        let expected = required_support_model_minimum_z(&supports, 0.05).max(5.0);
        assert!((support_model_lift(&supports, 0.05, &automatic, 0.0) - expected).abs() < 1.0e-9);

        let explicit = Transform {
            translation_mm: [0.0, 0.0, 0.5],
            ..Transform::default()
        };
        assert_eq!(support_model_lift(&supports, 0.05, &explicit, 0.5), 0.0);
    }

    #[test]
    fn support_parameters_survive_json_c_abi_and_presets() {
        for name in ["none", "light", "medium", "heavy"] {
            let mut config = SlicerConfig::default();
            config.supports = SupportConfig::named_preset(name).unwrap();
            config.supports.distribution = SupportDistribution::Random;
            config.supports.distribution_seed = 12345;
            config.supports.penetration_mm = -0.5;
            validate_config(&config).unwrap();
            // JSON is the lossless contract used by the viewer and retains
            // every independent TreeSupportLib field.
            let json = serde_json::to_vec(&config).unwrap();
            let restored: SlicerConfig = serde_json::from_slice(&json).unwrap();
            assert_eq!(
                serde_json::to_value(&config.supports).unwrap(),
                serde_json::to_value(&restored.supports).unwrap(),
                "{name}"
            );

            // The stable, fixed-layout C struct is the explicitly supported
            // legacy subset. It must round-trip those fields without a hidden
            // Medium Workshop block overriding them.
            config.supports.workshop = None;
            let raw = ffi::AnycubicSlicerConfig::from(&config);
            let restored = SlicerConfig::from(raw);
            assert_eq!(
                serde_json::to_value(config.supports).unwrap(),
                serde_json::to_value(restored.supports).unwrap()
            );
        }
    }

    #[test]
    fn builtin_presets_use_verified_print_dimensions() {
        let medium = SupportConfig::named_preset("medium")
            .unwrap()
            .workshop
            .unwrap();
        assert_eq!(medium.critical_angle_deg, 45.0);
        assert_eq!(medium.trunk_bottom_width_mm, 2.2);
        assert_eq!(medium.trunk_top_width_mm, 1.5);
        assert_eq!(medium.border_anchor_distance_mm, 2.0);
        assert_eq!(medium.min_contact_width_mm, 0.2);
        assert_eq!(medium.base_plate_height_mm, 0.5);
        assert_eq!(medium.base_plate_type, WorkshopBasePlateType::ConvexHull);

        let heavy = SupportConfig::named_preset("heavy")
            .unwrap()
            .workshop
            .unwrap();
        assert_eq!(heavy.critical_angle_deg, 50.0);
        assert_eq!(heavy.top_contact_width_mm, 0.55);
        assert_eq!(heavy.trunk_bottom_width_mm, 2.2);
        assert_eq!(heavy.min_contact_width_mm, 0.35);
        assert_eq!(heavy.base_plate_height_mm, 0.8);

        let serialized = serde_json::to_value(heavy).unwrap();
        assert_eq!(serialized["shpTrunkBottWidth"], 2.2);
        assert_eq!(serialized["minSupportUpLinkUpWidth"], 0.35);
        assert_eq!(serialized["reinforceHeight"], 2.0);
        assert!(serialized.get("reinforceRadius").is_none());
    }

    #[test]
    fn pwsz_stores_exact_prepared_support_layer_segments() {
        let mut config = SlicerConfig::default();
        config.supports = SupportConfig::named_preset("medium").unwrap();
        config.print.layer_height_mm = 0.2;
        for structure in [SupportStructure::Straight, SupportStructure::Branch] {
            config.supports.support_structure = structure;
            for shape in [
                SupportShape::Cylinder,
                SupportShape::Tapered,
                SupportShape::Square,
            ] {
                config.supports.shape = shape;
                let input = fixture("test.stl");
                let scene = prepare_scene(&input, &config).unwrap();
                assert!(scene.support_count > 0);
                // This layer is below the lifted model: only support geometry.
                let layer = scene
                    .layers
                    .iter()
                    .find(|l| l.z > 2.0 && l.z < scene.model.bounds().0.z && !l.segments.is_empty())
                    .expect("support cross section below model");
                let output = std::env::temp_dir().join(format!(
                    "anycubic-support-roundtrip-{}.pwsz",
                    uuid::Uuid::new_v4()
                ));
                writer::write_pwsz(
                    &output,
                    &input,
                    &scene.config,
                    &scene.model,
                    &scene.supports,
                    &scene.layers,
                )
                .unwrap();
                let mut archive = crate::pwsz::PwszArchive::open(&output).unwrap();
                let archived = archive.read_layer(layer.index).unwrap().segments().unwrap();
                assert_eq!(archived.len(), layer.segments.len());
                for (actual, expected) in archived.iter().zip(&layer.segments) {
                    assert_eq!(
                        actual.start,
                        [expected.start.x as f32, expected.start.y as f32]
                    );
                    assert_eq!(actual.end, [expected.end.x as f32, expected.end.y as f32]);
                    assert_eq!(actual.direction, expected.direction);
                }
                drop(archive);
                std::fs::remove_file(output).unwrap();
            }
        }
    }

    #[test]
    fn project_pipeline_accepts_a_mixed_mesh_gerber_drill_scene() {
        let project = SceneProject {
            config: SlicerConfig::default(),
            objects: vec![
                object(fixture("test.stl"), SceneObjectType::Model),
                object(fixture("test.gbr"), SceneObjectType::Gerber),
                object(fixture("test.drl"), SceneObjectType::Drill),
            ],
        };
        let output = std::env::temp_dir().join(format!(
            "anycubic-unified-scene-{}.pwsz",
            uuid::Uuid::new_v4().simple()
        ));
        let report = slice_project(&project, &output).unwrap();
        assert!(report.model_triangle_count > 0);
        assert!(report.layer_count > 0);
        assert!(report.output_bytes > 0);
        std::fs::remove_file(output).unwrap();
    }

    #[test]
    fn project_slice_and_viewer_share_one_prepared_scene() {
        let project = SceneProject {
            config: SlicerConfig::default(),
            objects: vec![object(fixture("test.stl"), SceneObjectType::Model)],
        };
        let id = uuid::Uuid::new_v4().simple();
        let output = std::env::temp_dir().join(format!("anycubic-shared-scene-{id}.pwsz"));
        let viewer = std::env::temp_dir().join(format!("anycubic-shared-scene-{id}.acv"));
        let (slice_report, viewer_report) =
            slice_project_with_viewer(&project, &output, &viewer).unwrap();
        assert_eq!(
            slice_report.model_triangle_count,
            viewer_report.model_triangle_count
        );
        assert_eq!(
            slice_report.support_triangle_count,
            viewer_report.support_triangle_count
        );
        assert_eq!(slice_report.layer_count, viewer_report.layer_count);
        assert!(slice_report.output_bytes > 0);
        assert!(viewer_report.output_bytes > 0);
        let bytes = std::fs::read(&viewer).unwrap();
        let trailer = &bytes[bytes.len() - 24..];
        assert_eq!(&trailer[..8], b"ACVPART1");
        let fields: Vec<_> = trailer[8..].chunks_exact(4)
            .map(|n| u32::from_le_bytes(n.try_into().unwrap())).collect();
        assert_eq!(fields, [1, 0, viewer_report.model_triangle_count as u32,
                            viewer_report.support_triangle_count as u32]);
        std::fs::remove_file(output).unwrap();
        std::fs::remove_file(viewer).unwrap();
    }

    #[test]
    fn project_object_previews_keep_the_shared_pcb_coordinate_frame() {
        let mut drill = object(fixture("test.drl"), SceneObjectType::Drill);
        drill.pcb.drill_mode = pcb::DrillMode::Expose;
        let project = SceneProject {
            config: SlicerConfig::default(),
            objects: vec![object(fixture("test.gbr"), SceneObjectType::Gerber), drill],
        };
        let combined = prepare_project(&project).unwrap();
        let gerber = prepare_project_filtered(&project, Some(0)).unwrap();
        let drill = prepare_project_filtered(&project, Some(1)).unwrap();
        let union = [
            gerber.bounds[0].min(drill.bounds[0]),
            gerber.bounds[1].min(drill.bounds[1]),
            gerber.bounds[3].max(drill.bounds[3]),
            gerber.bounds[4].max(drill.bounds[4]),
        ];
        for (actual, expected) in union.into_iter().zip([
            combined.bounds[0],
            combined.bounds[1],
            combined.bounds[3],
            combined.bounds[4],
        ]) {
            assert!((actual - expected).abs() < 0.03, "{actual} != {expected}");
        }
        let drill_center = [
            (drill.bounds[0] + drill.bounds[3]) * 0.5,
            (drill.bounds[1] + drill.bounds[4]) * 0.5,
        ];
        assert!(drill_center[0].abs() > 1.0e-3 || drill_center[1].abs() > 1.0e-3);
    }

    #[cfg(anycubic_librsvg)]
    #[test]
    fn svg_uses_visible_artwork_as_its_transform_pivot() {
        let mut svg = object(fixture("test.svg"), SceneObjectType::Svg);
        svg.transform.translation_mm = [10.0, -5.0, 0.0];
        svg.transform.scale = [0.5, 0.5, 1.0];
        let scene = prepare_project(&SceneProject {
            config: SlicerConfig::default(),
            objects: vec![svg],
        })
        .unwrap();
        let center = [
            (scene.bounds[0] + scene.bounds[3]) * 0.5,
            (scene.bounds[1] + scene.bounds[4]) * 0.5,
        ];
        assert!(
            (center[0] - 10.0).abs() < 0.03,
            "unexpected X pivot: {center:?}"
        );
        assert!(
            (center[1] + 5.0).abs() < 0.03,
            "unexpected Y pivot: {center:?}"
        );
    }

    #[cfg(anycubic_librsvg)]
    #[test]
    fn svg_does_not_change_the_kicad_coordinate_frame() {
        let project = SceneProject {
            config: SlicerConfig::default(),
            objects: vec![
                object(fixture("test.svg"), SceneObjectType::Svg),
                object(fixture("test1.gbr"), SceneObjectType::Gerber),
                object(fixture("test2.drl"), SceneObjectType::Drill),
            ],
        };
        let scene = prepare_project(&project).unwrap();
        assert!(scene.bounds[0] >= -project.config.machine.build_volume_mm[0] * 0.5);
        assert!(scene.bounds[3] <= project.config.machine.build_volume_mm[0] * 0.5);
        assert!(scene.bounds[1] >= -project.config.machine.build_volume_mm[1] * 0.5);
        assert!(scene.bounds[4] <= project.config.machine.build_volume_mm[1] * 0.5);

        let mixed_gerber = prepare_project_filtered(&project, Some(1)).unwrap();
        let pcb_only = SceneProject {
            config: project.config.clone(),
            objects: project.objects[1..].to_vec(),
        };
        let pcb_only_gerber = prepare_project_filtered(&pcb_only, Some(0)).unwrap();
        for (mixed, pcb_only) in mixed_gerber.bounds.into_iter().zip(pcb_only_gerber.bounds) {
            assert!(
                (mixed - pcb_only).abs() < 0.03,
                "SVG displaced Gerber preview: {mixed} != {pcb_only}"
            );
        }
    }

    #[test]
    fn front_layer_auto_mirror_keeps_drill_and_gerber_in_one_group() {
        let front =
            std::env::temp_dir().join(format!("board-F_Cu-{}.gbr", uuid::Uuid::new_v4().simple()));
        std::fs::copy(fixture("test.gbr"), &front).unwrap();
        let mut gerber = object(front.clone(), SceneObjectType::Gerber);
        gerber.pcb.auto_mirror_front_layers = true;
        let mut drill = object(fixture("test.drl"), SceneObjectType::Drill);
        drill.pcb.auto_mirror_front_layers = true;
        drill.pcb.drill_mode = pcb::DrillMode::Expose;
        let automatic = SceneProject {
            config: SlicerConfig::default(),
            objects: vec![gerber, drill],
        };
        let automatic_drill = prepare_project_filtered(&automatic, Some(1)).unwrap();
        let mut explicit = automatic.clone();
        for object in &mut explicit.objects {
            object.pcb.auto_mirror_front_layers = false;
            object.transform.scale = [-1.0, 1.0, 1.0];
        }
        let explicit_drill = prepare_project_filtered(&explicit, Some(1)).unwrap();
        for (actual, expected) in automatic_drill
            .bounds
            .into_iter()
            .zip(explicit_drill.bounds)
        {
            assert!((actual - expected).abs() < 0.03, "{actual} != {expected}");
        }
        std::fs::remove_file(front).unwrap();
    }
}
