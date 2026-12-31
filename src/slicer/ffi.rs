//! Stable C ABI for embedding the slicer in native applications.

use std::{
    cell::RefCell,
    ffi::{CStr, CString, c_char},
    path::PathBuf,
};

use super::{
    ReinforcementPattern, SlicerConfig, SupportBaseType, SupportDistribution, SupportPoint,
    SupportRaftShape, SupportShape, SupportStrength, SupportStructure, SupportTipShape, slice_file,
};

thread_local! {
    static LAST_ERROR: RefCell<CString> = RefCell::new(CString::default());
    static SUPPORT_JSON: RefCell<CString> = RefCell::new(CString::default());
}

fn support_json_result(value: serde_json::Value) -> *const c_char {
    SUPPORT_JSON.with(|slot| {
        *slot.borrow_mut() = CString::new(value.to_string()).expect("JSON escapes null bytes");
        slot.borrow().as_ptr()
    })
}

/// The caller keeps this handle alive until every calculation has returned.
#[unsafe(no_mangle)]
pub extern "C" fn anycubic_live_create() -> *mut super::live::LiveSession {
    Box::into_raw(Box::new(super::live::LiveSession::default()))
}

#[unsafe(no_mangle)]
pub unsafe extern "C" fn anycubic_live_free(session: *mut super::live::LiveSession) {
    if !session.is_null() {
        drop(unsafe { Box::from_raw(session) });
    }
}

/// Lock-free cancellation; callable concurrently with calculate, never free.
#[unsafe(no_mangle)]
pub unsafe extern "C" fn anycubic_live_revision(
    session: *const super::live::LiveSession,
    revision: u64,
) {
    if let Some(session) = unsafe { session.as_ref() } {
        session.set_revision(revision);
    }
}

#[unsafe(no_mangle)]
pub unsafe extern "C" fn anycubic_live_calculate(
    session: *const super::live::LiveSession,
    request: *const c_char,
) -> *const c_char {
    #[derive(serde::Deserialize)]
    struct Request {
        #[serde(flatten)]
        live: super::live::LiveRequest,
        changed_object_ids: Option<Vec<u64>>,
    }
    unsafe {
        live_json_request(session, request, |session, request: Request| {
            super::parallel::with_preview_pool(|| {
                session.calculate_changed(request.live, request.changed_object_ids.as_deref())
            })
        })
    }
}

#[unsafe(no_mangle)]
pub unsafe extern "C" fn anycubic_live_slice(
    session: *const super::live::LiveSession,
    request: *const c_char,
) -> *const c_char {
    unsafe { live_json_request(session, request, super::live::LiveSession::slice) }
}

unsafe fn live_json_request<T: serde::de::DeserializeOwned>(
    session: *const super::live::LiveSession,
    request: *const c_char,
    run: impl FnOnce(&super::live::LiveSession, T) -> crate::Result<serde_json::Value>
    + std::panic::UnwindSafe,
) -> *const c_char {
    let result = std::panic::catch_unwind(|| -> crate::Result<serde_json::Value> {
        let session = unsafe { session.as_ref() }
            .ok_or_else(|| crate::Error::InvalidModel("null live session".into()))?;
        if request.is_null() {
            return Err(crate::Error::InvalidModel("null live request".into()));
        }
        let request = unsafe { CStr::from_ptr(request) }.to_bytes();
        let request = serde_json::from_slice(request)
            .map_err(|e| crate::Error::InvalidModel(format!("live request: {e}")))?;
        run(session, request)
    });
    support_json_result(match result {
        Ok(Ok(value)) => value,
        Ok(Err(error)) => serde_json::json!({"error":error.to_string()}),
        Err(_) => serde_json::json!({"error":"live calculation panicked; recreate session"}),
    })
}

/// UTF-8 JSON, valid until the next support JSON call on this thread.
#[unsafe(no_mangle)]
pub extern "C" fn anycubic_support_presets_json() -> *const c_char {
    support_json_result(super::SupportConfig::presets_json())
}

/// Factory print profiles in the same JSON shape as a project's print settings.
#[unsafe(no_mangle)]
pub extern "C" fn anycubic_print_presets_json() -> *const c_char {
    let result = crate::pwsz::workshop_factory_print_configs(super::writer::FACTORY_PROFILE)
        .and_then(|profiles| Ok(serde_json::to_value(profiles)?));
    support_json_result(match result {
        Ok(profiles) => profiles,
        Err(error) => serde_json::json!({"error":error.to_string()}),
    })
}

/// Parses a byte span containing a Workshop support script. The returned JSON
/// follows the same ownership rules as `anycubic_support_presets_json`.
#[unsafe(no_mangle)]
pub unsafe extern "C" fn anycubic_support_script_json(
    data: *const u8,
    size: usize,
) -> *const c_char {
    let result = std::panic::catch_unwind(|| -> crate::Result<serde_json::Value> {
        if data.is_null() || size > 2 * 1024 * 1024 {
            return Err(crate::Error::InvalidWorkshopReference(
                "missing support script or file exceeds 2 MiB".into(),
            ));
        }
        let data = unsafe { std::slice::from_raw_parts(data, size) };
        Ok(serde_json::to_value(super::workshop::parse_support_script(data)?)?)
    });
    support_json_result(match result {
        Ok(Ok(value)) => value,
        Ok(Err(error)) => serde_json::json!({"error": error.to_string()}),
        Err(_) => serde_json::json!({"error": "support script parser failed"}),
    })
}

/// Uses the same triangle emitters as the printable mesh. The returned string
/// belongs to the library; the caller copies it before invoking this again.
#[unsafe(no_mangle)]
pub unsafe extern "C" fn anycubic_support_preview_json(config: *const c_char) -> *const c_char {
    let result = std::panic::catch_unwind(|| -> crate::Result<serde_json::Value> {
        if config.is_null() {
            return Err(crate::Error::InvalidModel("null support config".into()));
        }
        let text = unsafe { CStr::from_ptr(config) }
            .to_str()
            .map_err(|e| crate::Error::InvalidModel(e.to_string()))?;
        let supports: super::SupportConfig =
            serde_json::from_str(text).map_err(|e| crate::Error::InvalidModel(e.to_string()))?;
        let mut full = SlicerConfig::default();
        full.supports = supports;
        super::validate_config(&full)?;
        Ok(super::support::preview(&full.supports))
    });
    support_json_result(match result {
        Ok(Ok(value)) => value,
        Ok(Err(error)) => serde_json::json!({"error":error.to_string()}),
        Err(_) => serde_json::json!({"error":"support preview generation failed"}),
    })
}

#[repr(C)]
#[derive(Debug, Clone, Copy)]
pub struct AnycubicSlicerConfig {
    pub layer_height_mm: f64,
    pub bottom_layers: u32,
    pub bottom_exposure_s: f64,
    pub exposure_s: f64,
    pub lift_height_mm: f64,
    pub lift_speed_mm_s: f64,
    pub off_time_s: f64,
    pub translation_mm: [f64; 3],
    pub rotation_deg: [f64; 3],
    pub scale: [f64; 3],
    pub auto_center_xy: u8,
    pub place_on_bed: u8,
    pub supports_enabled: u8,
    pub supports_auto_generate: u8,
    pub hollow: u8,
    pub support_shape: u32,
    pub support_overhang_angle_deg: f64,
    pub support_spacing_mm: f64,
    pub support_density_per_cm2: f64,
    pub support_tip_diameter_mm: f64,
    pub support_trunk_diameter_mm: f64,
    pub support_base_diameter_mm: f64,
    pub support_tip_height_mm: f64,
    pub support_base_height_mm: f64,
    pub support_platform_thickness_mm: f64,
    pub support_platform_outset_mm: f64,
    pub support_penetration_mm: f64,
    pub support_min_height_mm: f64,
    pub support_max_height_mm: f64,
    pub support_branch_max_distance_mm: f64,
    pub support_branch_max_children: u32,
    pub support_branch_max_trunk_diameter_mm: f64,
    pub support_reinforcement_enabled: u8,
    pub support_reinforcement_pattern: u32,
    pub support_reinforcement_interval_mm: f64,
    pub support_reinforcement_max_span_mm: f64,
    pub support_reinforcement_thickness_mm: f64,
    pub support_radial_segments: u32,
    pub xy_offset_mm: f64,
    pub support_type: u32,
    pub support_structure: u32,
    pub support_density_percent: f64,
    pub support_minimum_spacing_mm: f64,
    pub support_maximum_spacing_mm: f64,
    pub support_auto_island_detection: u8,
    pub support_island_size_threshold_mm2: f64,
    pub support_tip_shape: u32,
    pub support_tip_angle_deg: f64,
    pub support_contact_offset_mm: f64,
    pub support_minimum_wall_thickness_mm: f64,
    pub support_maximum_unsupported_length_mm: f64,
    pub support_pillar_angle_deg: f64,
    pub support_pillar_taper: f64,
    pub support_collision_clearance_mm: f64,
    pub support_enable_tree: u8,
    pub support_branch_diameter_mm: f64,
    pub support_branch_angle_deg: f64,
    pub support_maximum_branch_length_mm: f64,
    pub support_branch_merge_distance_mm: f64,
    pub support_auto_trunk_scaling: u8,
    pub support_bracing_angle_deg: f64,
    pub support_minimum_bracing_height_mm: f64,
    pub support_base_type: u32,
    pub support_raft_shape: u32,
    pub support_raft_edge_bevel_mm: f64,
    pub support_enable_peel_force_estimation: u8,
    pub support_maximum_layer_area_mm2: f64,
    pub support_load_safety_factor: f64,
    pub support_adaptive_density: u8,
    pub support_adaptive_diameter: u8,
    pub support_center_of_load_balancing: u8,
    pub support_detect_thin_features: u8,
    pub support_detect_suction_cups: u8,
    pub support_detect_unsupported_bridges: u8,
    pub support_minimum_feature_size_mm: f64,
    pub support_edge_reinforcement: u8,
    pub support_avoid_visible_surfaces: u8,
    pub support_validate_printability: u8,
    pub support_distribution: u32,
    pub support_distribution_seed: u32,
}

#[repr(C)]
#[derive(Debug, Clone, Copy)]
pub struct AnycubicSupportPoint {
    pub contact_mm: [f64; 3],
    /// Use NaN to find a base automatically; otherwise supplies an exact Z.
    pub base_z_mm: f64,
}

impl Default for AnycubicSlicerConfig {
    fn default() -> Self {
        Self::from(&SlicerConfig::default())
    }
}

impl From<&SlicerConfig> for AnycubicSlicerConfig {
    fn from(config: &SlicerConfig) -> Self {
        Self {
            layer_height_mm: config.print.layer_height_mm,
            bottom_layers: config.print.bottom_layers,
            bottom_exposure_s: config.print.bottom_exposure_s,
            exposure_s: config.print.exposure_s,
            lift_height_mm: config.print.lift_height_mm,
            lift_speed_mm_s: config.print.lift_speed_mm_s,
            off_time_s: config.print.off_time_s,
            translation_mm: config.transform.translation_mm,
            rotation_deg: config.transform.rotation_deg,
            scale: config.transform.scale,
            auto_center_xy: u8::from(config.transform.auto_center_xy),
            place_on_bed: u8::from(config.transform.place_on_bed),
            supports_enabled: u8::from(config.supports.enabled),
            supports_auto_generate: u8::from(config.supports.auto_generate),
            hollow: u8::from(config.hollow),
            support_shape: match config.supports.shape {
                SupportShape::Branch => 3,
                SupportShape::Cylinder => 0,
                SupportShape::Tapered => 1,
                SupportShape::Square => 2,
            },
            support_overhang_angle_deg: config.supports.overhang_angle_deg,
            support_spacing_mm: config.supports.spacing_mm,
            support_density_per_cm2: config.supports.density_per_cm2,
            support_tip_diameter_mm: config.supports.tip_diameter_mm,
            support_trunk_diameter_mm: config.supports.trunk_diameter_mm,
            support_base_diameter_mm: config.supports.base_diameter_mm,
            support_tip_height_mm: config.supports.tip_height_mm,
            support_base_height_mm: config.supports.base_height_mm,
            support_platform_thickness_mm: config.supports.platform_thickness_mm,
            support_platform_outset_mm: config.supports.platform_outset_mm,
            support_penetration_mm: config.supports.penetration_mm,
            support_min_height_mm: config.supports.min_height_mm,
            support_max_height_mm: config.supports.max_height_mm,
            support_branch_max_distance_mm: config.supports.branch_max_distance_mm,
            support_branch_max_children: config.supports.branch_max_children,
            support_branch_max_trunk_diameter_mm: config.supports.branch_max_trunk_diameter_mm,
            support_reinforcement_enabled: u8::from(config.supports.reinforcement_enabled),
            support_reinforcement_pattern: match config.supports.reinforcement_pattern {
                ReinforcementPattern::Horizontal => 0,
                ReinforcementPattern::Diagonal => 1,
                ReinforcementPattern::Cross => 2,
            },
            support_reinforcement_interval_mm: config.supports.reinforcement_interval_mm,
            support_reinforcement_max_span_mm: config.supports.reinforcement_max_span_mm,
            support_reinforcement_thickness_mm: config.supports.reinforcement_thickness_mm,
            support_radial_segments: config.supports.radial_segments,
            xy_offset_mm: config.xy_offset_mm,
            support_type: match config.supports.support_type {
                SupportStrength::Light => 0,
                SupportStrength::Medium => 1,
                SupportStrength::Heavy => 2,
                SupportStrength::Auto => 3,
            },
            support_structure: match config.supports.support_structure {
                SupportStructure::Straight => 0,
                SupportStructure::Branch => 1,
                SupportStructure::Tree => 1,
                SupportStructure::Hybrid => 2,
            },
            support_density_percent: config.supports.support_density_percent,
            support_minimum_spacing_mm: config.supports.minimum_support_spacing_mm,
            support_maximum_spacing_mm: config.supports.maximum_support_spacing_mm,
            support_auto_island_detection: u8::from(config.supports.auto_island_detection),
            support_island_size_threshold_mm2: config.supports.island_size_threshold_mm2,
            support_tip_shape: match config.supports.tip_shape {
                SupportTipShape::Cone => 0,
                SupportTipShape::Sphere => 1,
                SupportTipShape::Tapered => 2,
            },
            support_tip_angle_deg: config.supports.tip_angle_deg,
            support_contact_offset_mm: config.supports.contact_offset_mm,
            support_minimum_wall_thickness_mm: config.supports.minimum_wall_thickness_mm,
            support_maximum_unsupported_length_mm: config.supports.maximum_unsupported_length_mm,
            support_pillar_angle_deg: config.supports.pillar_angle_deg,
            support_pillar_taper: config.supports.pillar_taper,
            support_collision_clearance_mm: config.supports.collision_clearance_mm,
            support_enable_tree: u8::from(config.supports.enable_tree_supports),
            support_branch_diameter_mm: config.supports.branch_diameter_mm,
            support_branch_angle_deg: config.supports.branch_angle_deg,
            support_maximum_branch_length_mm: config.supports.maximum_branch_length_mm,
            support_branch_merge_distance_mm: config.supports.branch_merge_distance_mm,
            support_auto_trunk_scaling: u8::from(config.supports.auto_trunk_scaling),
            support_bracing_angle_deg: config.supports.bracing_angle_deg,
            support_minimum_bracing_height_mm: config.supports.minimum_bracing_height_mm,
            support_base_type: match config.supports.base_type {
                SupportBaseType::IndividualFeet => 0,
                SupportBaseType::Raft => 1,
            },
            support_raft_shape: match config.supports.raft_shape {
                SupportRaftShape::ConvexHull => 0,
                SupportRaftShape::Contour => 1,
                SupportRaftShape::Grid => 2,
            },
            support_raft_edge_bevel_mm: config.supports.raft_edge_bevel_mm,
            support_enable_peel_force_estimation: u8::from(
                config.supports.enable_peel_force_estimation,
            ),
            support_maximum_layer_area_mm2: config.supports.maximum_layer_area_mm2,
            support_load_safety_factor: config.supports.load_safety_factor,
            support_adaptive_density: u8::from(config.supports.adaptive_support_density),
            support_adaptive_diameter: u8::from(config.supports.adaptive_support_diameter),
            support_center_of_load_balancing: u8::from(config.supports.center_of_load_balancing),
            support_detect_thin_features: u8::from(config.supports.detect_thin_features),
            support_detect_suction_cups: u8::from(config.supports.detect_suction_cups),
            support_detect_unsupported_bridges: u8::from(
                config.supports.detect_unsupported_bridges,
            ),
            support_minimum_feature_size_mm: config.supports.minimum_feature_size_mm,
            support_edge_reinforcement: u8::from(config.supports.edge_reinforcement),
            support_avoid_visible_surfaces: u8::from(config.supports.avoid_visible_surfaces),
            support_validate_printability: u8::from(config.supports.validate_support_printability),
            support_distribution: u32::from(
                config.supports.distribution == SupportDistribution::Random,
            ),
            support_distribution_seed: config.supports.distribution_seed,
        }
    }
}

impl From<AnycubicSlicerConfig> for SlicerConfig {
    fn from(config: AnycubicSlicerConfig) -> Self {
        let mut result = Self::default();
        // The original fixed-layout ABI predates the one-to-one Workshop
        // parameter block.  Keeping the default Medium block here would make
        // `with_workshop_parameters()` silently overwrite values that the C
        // caller did provide (diameters, spacing, penetration, braces, ...).
        // JSON entry points carry the complete Workshop contract; this legacy
        // struct deliberately continues to drive the legacy fields directly.
        result.supports.workshop = None;
        result.print.layer_height_mm = config.layer_height_mm;
        result.print.bottom_layers = config.bottom_layers;
        result.print.bottom_exposure_s = config.bottom_exposure_s;
        result.print.exposure_s = config.exposure_s;
        result.print.lift_height_mm = config.lift_height_mm;
        result.print.lift_speed_mm_s = config.lift_speed_mm_s;
        result.print.off_time_s = config.off_time_s;
        result.transform.translation_mm = config.translation_mm;
        result.transform.rotation_deg = config.rotation_deg;
        result.transform.scale = config.scale;
        result.transform.auto_center_xy = config.auto_center_xy != 0;
        result.transform.place_on_bed = config.place_on_bed != 0;
        result.supports.enabled = config.supports_enabled != 0;
        result.supports.auto_generate = config.supports_auto_generate != 0;
        result.supports.shape = match config.support_shape {
            0 => SupportShape::Cylinder,
            2 => SupportShape::Square,
            3 => SupportShape::Branch,
            _ => SupportShape::Tapered,
        };
        result.supports.overhang_angle_deg = config.support_overhang_angle_deg;
        result.supports.spacing_mm = config.support_spacing_mm;
        result.supports.density_per_cm2 = config.support_density_per_cm2;
        result.supports.tip_diameter_mm = config.support_tip_diameter_mm;
        result.supports.trunk_diameter_mm = config.support_trunk_diameter_mm;
        result.supports.base_diameter_mm = config.support_base_diameter_mm;
        result.supports.tip_height_mm = config.support_tip_height_mm;
        result.supports.base_height_mm = config.support_base_height_mm;
        result.supports.platform_thickness_mm = config.support_platform_thickness_mm;
        result.supports.platform_outset_mm = config.support_platform_outset_mm;
        result.supports.penetration_mm = config.support_penetration_mm;
        result.supports.min_height_mm = config.support_min_height_mm;
        result.supports.max_height_mm = config.support_max_height_mm;
        result.supports.branch_max_distance_mm = config.support_branch_max_distance_mm;
        result.supports.branch_max_children = config.support_branch_max_children;
        result.supports.branch_max_trunk_diameter_mm = config.support_branch_max_trunk_diameter_mm;
        result.supports.reinforcement_enabled = config.support_reinforcement_enabled != 0;
        result.supports.reinforcement_pattern = match config.support_reinforcement_pattern {
            1 => ReinforcementPattern::Diagonal,
            2 => ReinforcementPattern::Cross,
            _ => ReinforcementPattern::Horizontal,
        };
        result.supports.reinforcement_interval_mm = config.support_reinforcement_interval_mm;
        result.supports.reinforcement_max_span_mm = config.support_reinforcement_max_span_mm;
        result.supports.reinforcement_thickness_mm = config.support_reinforcement_thickness_mm;
        result.supports.radial_segments = config.support_radial_segments;
        result.hollow = config.hollow != 0;
        result.xy_offset_mm = config.xy_offset_mm;
        result.supports.support_type = match config.support_type {
            0 => SupportStrength::Light,
            1 => SupportStrength::Medium,
            2 => SupportStrength::Heavy,
            _ => SupportStrength::Auto,
        };
        result.supports.support_structure = match config.support_structure {
            0 => SupportStructure::Straight,
            _ => SupportStructure::Branch,
        };
        result.supports.support_density_percent = config.support_density_percent;
        result.supports.minimum_support_spacing_mm = config.support_minimum_spacing_mm;
        result.supports.maximum_support_spacing_mm = config.support_maximum_spacing_mm;
        result.supports.auto_island_detection = config.support_auto_island_detection != 0;
        result.supports.island_size_threshold_mm2 = config.support_island_size_threshold_mm2;
        result.supports.tip_shape = match config.support_tip_shape {
            1 => SupportTipShape::Sphere,
            2 => SupportTipShape::Tapered,
            _ => SupportTipShape::Cone,
        };
        result.supports.tip_angle_deg = config.support_tip_angle_deg;
        result.supports.contact_offset_mm = config.support_contact_offset_mm;
        result.supports.minimum_wall_thickness_mm = config.support_minimum_wall_thickness_mm;
        result.supports.maximum_unsupported_length_mm =
            config.support_maximum_unsupported_length_mm;
        result.supports.pillar_angle_deg = config.support_pillar_angle_deg;
        result.supports.pillar_taper = config.support_pillar_taper;
        result.supports.collision_clearance_mm = config.support_collision_clearance_mm;
        result.supports.enable_tree_supports = config.support_enable_tree != 0;
        result.supports.branch_diameter_mm = config.support_branch_diameter_mm;
        result.supports.branch_angle_deg = config.support_branch_angle_deg;
        result.supports.maximum_branch_length_mm = config.support_maximum_branch_length_mm;
        result.supports.branch_merge_distance_mm = config.support_branch_merge_distance_mm;
        result.supports.auto_trunk_scaling = config.support_auto_trunk_scaling != 0;
        result.supports.bracing_angle_deg = config.support_bracing_angle_deg;
        result.supports.minimum_bracing_height_mm = config.support_minimum_bracing_height_mm;
        result.supports.base_type = if config.support_base_type == 0 {
            SupportBaseType::IndividualFeet
        } else {
            SupportBaseType::Raft
        };
        result.supports.raft_shape = match config.support_raft_shape {
            1 => SupportRaftShape::Contour,
            2 => SupportRaftShape::Grid,
            _ => SupportRaftShape::ConvexHull,
        };
        result.supports.raft_edge_bevel_mm = config.support_raft_edge_bevel_mm;
        result.supports.enable_peel_force_estimation =
            config.support_enable_peel_force_estimation != 0;
        result.supports.maximum_layer_area_mm2 = config.support_maximum_layer_area_mm2;
        result.supports.load_safety_factor = config.support_load_safety_factor;
        result.supports.adaptive_support_density = config.support_adaptive_density != 0;
        result.supports.adaptive_support_diameter = config.support_adaptive_diameter != 0;
        result.supports.center_of_load_balancing = config.support_center_of_load_balancing != 0;
        result.supports.detect_thin_features = config.support_detect_thin_features != 0;
        result.supports.detect_suction_cups = config.support_detect_suction_cups != 0;
        result.supports.detect_unsupported_bridges = config.support_detect_unsupported_bridges != 0;
        result.supports.minimum_feature_size_mm = config.support_minimum_feature_size_mm;
        result.supports.edge_reinforcement = config.support_edge_reinforcement != 0;
        result.supports.avoid_visible_surfaces = config.support_avoid_visible_surfaces != 0;
        result.supports.validate_support_printability = config.support_validate_printability != 0;
        result.supports.distribution = if config.support_distribution == 1 {
            SupportDistribution::Random
        } else {
            SupportDistribution::Uniform
        };
        result.supports.distribution_seed = config.support_distribution_seed;
        result
    }
}

/// Writes the ABI defaults into `output`. Returns zero on success.
#[unsafe(no_mangle)]
pub unsafe extern "C" fn anycubic_slicer_default_config(output: *mut AnycubicSlicerConfig) -> i32 {
    if output.is_null() {
        set_last_error("output configuration pointer is null");
        return -1;
    }
    // SAFETY: the caller supplied a non-null pointer and the C contract
    // requires it to reference writable AnycubicSlicerConfig storage.
    unsafe { output.write(AnycubicSlicerConfig::default()) };
    clear_last_error();
    0
}

/// Slices `input_path` to `output_path`. Both must be NUL-terminated UTF-8.
/// Returns zero on success; details for failures are available through
/// `anycubic_slicer_last_error` on the same thread.
#[unsafe(no_mangle)]
pub unsafe extern "C" fn anycubic_slicer_slice(
    input_path: *const c_char,
    output_path: *const c_char,
    configuration: *const AnycubicSlicerConfig,
) -> i32 {
    // SAFETY: this forwards the same validated C pointers and an empty manual
    // support array to the extended entry point.
    unsafe {
        anycubic_slicer_slice_with_supports(
            input_path,
            output_path,
            configuration,
            std::ptr::null(),
            0,
        )
    }
}

/// Extended entry point accepting explicit manual support contacts.
#[unsafe(no_mangle)]
pub unsafe extern "C" fn anycubic_slicer_slice_with_supports(
    input_path: *const c_char,
    output_path: *const c_char,
    configuration: *const AnycubicSlicerConfig,
    support_points: *const AnycubicSupportPoint,
    support_point_count: usize,
) -> i32 {
    if input_path.is_null() || output_path.is_null() || configuration.is_null() {
        set_last_error("input, output and configuration pointers must not be null");
        return -1;
    }
    if support_point_count != 0 && support_points.is_null() {
        set_last_error("manual support pointer is null while its count is non-zero");
        return -1;
    }
    // SAFETY: pointers were checked above; validity and NUL termination are
    // part of the exported C function contract.
    let input = unsafe { CStr::from_ptr(input_path) };
    // SAFETY: same contract as for input_path.
    let output = unsafe { CStr::from_ptr(output_path) };
    let input = match input.to_str() {
        Ok(value) => PathBuf::from(value),
        Err(error) => {
            set_last_error(&format!("input path is not UTF-8: {error}"));
            return -1;
        }
    };
    let output = match output.to_str() {
        Ok(value) => PathBuf::from(value),
        Err(error) => {
            set_last_error(&format!("output path is not UTF-8: {error}"));
            return -1;
        }
    };
    // SAFETY: the non-null pointer must reference a properly initialized
    // AnycubicSlicerConfig according to the exported C contract.
    let raw_config = unsafe { configuration.read() };
    if raw_config.support_shape > 3 {
        set_last_error(
            "support_shape must be 0 (cylinder), 1 (tapered), 2 (square), or 3 (branch)",
        );
        return -1;
    }
    let mut config = SlicerConfig::from(raw_config);
    if support_point_count != 0 {
        // SAFETY: the caller supplied a non-null array containing the declared
        // number of AnycubicSupportPoint records.
        let points = unsafe { std::slice::from_raw_parts(support_points, support_point_count) };
        config
            .supports
            .manual_points
            .extend(points.iter().map(|point| SupportPoint {
                contact_mm: point.contact_mm,
                base_z_mm: point.base_z_mm.is_finite().then_some(point.base_z_mm),
                surface_normal: None,
                profile: None,
            }));
        config.supports.enabled = true;
    }
    match slice_file(input, output, &config) {
        Ok(_) => {
            clear_last_error();
            0
        }
        Err(error) => {
            set_last_error(&error.to_string());
            -2
        }
    }
}

/// Returns a thread-local NUL-terminated error string. It remains valid until
/// the next slicer ABI call on the same thread.
#[unsafe(no_mangle)]
pub extern "C" fn anycubic_slicer_last_error() -> *const c_char {
    LAST_ERROR.with(|error| error.borrow().as_ptr())
}

fn set_last_error(message: &str) {
    let sanitized = message.replace('\0', " ");
    LAST_ERROR.with(|error| {
        *error.borrow_mut() = CString::new(sanitized).expect("interior NUL bytes were removed")
    });
}

fn clear_last_error() {
    LAST_ERROR.with(|error| *error.borrow_mut() = CString::default());
}
