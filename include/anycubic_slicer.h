#ifndef ANYCUBIC_SLICER_H
#define ANYCUBIC_SLICER_H

#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/* Persistent live geometry session. Same production generator as Slice.
 * JSON request: {revision, project:{config,objects}, object_ids:[u64...],
 * output_dir:"caller-owned existing directory", changed_object_ids:[u64...]}.
 * Omit changed_object_ids to return every model; otherwise only the listed
 * IDs are rendered. The project and object_ids still describe the full plate.
 * Returns per-object support
 * ACV paths, automatic model lift, warnings and cache statistics. Not PWSZ.
 * Set revision before calculate; increment it to cancel obsolete work.
 * revision may run concurrently with calculate; serialize calculations and
 * never free while any call is running. Copy returned thread-local UTF-8 JSON
 * before another support/live JSON function call on that thread.
 */
typedef struct AnycubicLiveSession AnycubicLiveSession;
AnycubicLiveSession *anycubic_live_create(void);
void anycubic_live_revision(const AnycubicLiveSession *, uint64_t revision);
const char *anycubic_live_calculate(const AnycubicLiveSession *, const char *request_json);
/* Same revision and project fields, with output and viewer_output paths.
 * Set include_viewer_models:false to omit the model triangles from the ACV.
 * model_lifts then supplies [object_id, lift_mm] for existing viewport meshes.
 * Both paths should point to caller-owned staging files. Publish them only
 * after success. The response reports layer counts, cache hits and warnings.
 */
const char *anycubic_live_slice(const AnycubicLiveSession *, const char *request_json);
void anycubic_live_free(AnycubicLiveSession *);

typedef struct AnycubicSlicerConfig {
    double layer_height_mm;
    uint32_t bottom_layers;
    double bottom_exposure_s;
    double exposure_s;
    double lift_height_mm;
    double lift_speed_mm_s;
    double off_time_s;
    double translation_mm[3];
    double rotation_deg[3];
    double scale[3];
    uint8_t auto_center_xy;
    uint8_t place_on_bed;
    uint8_t supports_enabled;
    uint8_t supports_auto_generate;
    uint8_t hollow;
    uint32_t support_shape; /* 0 cylinder, 1 tapered, 2 square, 3 branch */
    double support_overhang_angle_deg;
    double support_spacing_mm;
    double support_density_per_cm2;
    double support_tip_diameter_mm;
    double support_trunk_diameter_mm;
    double support_base_diameter_mm;
    double support_tip_height_mm;
    double support_base_height_mm;
    double support_platform_thickness_mm;
    double support_platform_outset_mm;
    double support_penetration_mm;
    double support_min_height_mm;
    double support_max_height_mm;
    double support_branch_max_distance_mm;
    uint32_t support_branch_max_children;
    double support_branch_max_trunk_diameter_mm;
    uint8_t support_reinforcement_enabled;
    /* 0 horizontal |-|, 1 diagonal |/|, 2 cross |X|. */
    uint32_t support_reinforcement_pattern;
    double support_reinforcement_interval_mm;
    double support_reinforcement_max_span_mm;
    /* Horizontal width/Z thickness or diagonal square-section width. */
    double support_reinforcement_thickness_mm;
    uint32_t support_radial_segments;
    double xy_offset_mm;
    uint32_t support_type; /* 0 light, 1 medium, 2 heavy, 3 auto */
    uint32_t support_structure; /* 0 straight, 1 branch; legacy 2 also branch */
    double support_density_percent;
    double support_minimum_spacing_mm;
    double support_maximum_spacing_mm;
    uint8_t support_auto_island_detection;
    double support_island_size_threshold_mm2;
    uint32_t support_tip_shape; /* 0 cone, 1 sphere, 2 tapered */
    double support_tip_angle_deg;
    double support_contact_offset_mm;
    double support_minimum_wall_thickness_mm;
    double support_maximum_unsupported_length_mm;
    double support_pillar_angle_deg;
    double support_pillar_taper;
    double support_collision_clearance_mm;
    uint8_t support_enable_tree;
    double support_branch_diameter_mm;
    double support_branch_angle_deg;
    double support_maximum_branch_length_mm;
    double support_branch_merge_distance_mm;
    uint8_t support_auto_trunk_scaling;
    double support_bracing_angle_deg;
    double support_minimum_bracing_height_mm;
    uint32_t support_base_type; /* 0 individual feet, 1 raft */
    uint32_t support_raft_shape; /* 0 convex hull, 1 contour, 2 grid */
    double support_raft_edge_bevel_mm;
    uint8_t support_enable_peel_force_estimation;
    double support_maximum_layer_area_mm2;
    double support_load_safety_factor;
    uint8_t support_adaptive_density;
    uint8_t support_adaptive_diameter;
    uint8_t support_center_of_load_balancing;
    uint8_t support_detect_thin_features;
    uint8_t support_detect_suction_cups;
    uint8_t support_detect_unsupported_bridges;
    double support_minimum_feature_size_mm;
    uint8_t support_edge_reinforcement;
    uint8_t support_avoid_visible_surfaces;
    uint8_t support_validate_printability;
    uint32_t support_distribution; /* 0 uniform, 1 seeded random */
    uint32_t support_distribution_seed;
} AnycubicSlicerConfig;

typedef struct AnycubicSupportPoint {
    double contact_mm[3];
    /* Set to NAN to find the nearest surface/build plate automatically. */
    double base_z_mm;
} AnycubicSupportPoint;

int32_t anycubic_slicer_default_config(AnycubicSlicerConfig *output);
int32_t anycubic_slicer_slice(
    const char *input_path,
    const char *output_path,
    const AnycubicSlicerConfig *configuration);
int32_t anycubic_slicer_slice_with_supports(
    const char *input_path,
    const char *output_path,
    const AnycubicSlicerConfig *configuration,
    const AnycubicSupportPoint *support_points,
    uintptr_t support_point_count);
const char *anycubic_slicer_last_error(void);
/* Library-owned JSON; copy before the next call on the same thread. */
const char *anycubic_support_presets_json(void);
const char *anycubic_support_script_json(const uint8_t *data, size_t size);
const char *anycubic_support_preview_json(const char *support_config_json);

#ifdef __cplusplus
}
#endif

#endif
