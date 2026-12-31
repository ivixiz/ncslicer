#pragma once

#include <QString>
#include <QJsonObject>
#include <QMatrix4x4>
#include <QPoint>
#include <QVector>
#include <QVector2D>
#include <QVector3D>

#include <array>
#include <memory>
#include <optional>
#include <tuple>
#include <utility>
#include <vector>

class QTemporaryDir;

constexpr double M7_BUILD_X = 223.64199829101563;
constexpr double M7_BUILD_Y = 126.4800033569336;
constexpr double M7_BUILD_Z = 230.0;

struct LayerData {
    float z = 0.0f;
    QVector<QVector<QVector2D>> contours;
};

struct ModelBoundsBlock {
    int first;
    int count;
    QVector3D minimum;
    QVector3D maximum;
};

struct PrintEstimates {
    QVector<quint64> layer_seconds;
    std::optional<double> resin_ml;
};

struct PreparedPartRange {
    int index;
    int model_vertices;
    int support_vertices;
};

struct SceneData {
    std::vector<PreparedPartRange> prepared_parts;
    std::vector<std::pair<quint64, double>> prepared_model_lifts;
    QVector<float> model_vertices;
    QVector<float> model_preview_vertices;
    QVector<float> model_motion_vertices;
    QVector<float> support_vertices;
    QVector<LayerData> layers;
    std::optional<PrintEstimates> print_estimates;
    QVector<ModelBoundsBlock> model_bounds_blocks;
    QVector3D build_volume{M7_BUILD_X, M7_BUILD_Y, M7_BUILD_Z};
    QVector3D minimum{-1.0f, -1.0f, 0.0f};
    QVector3D maximum{1.0f, 1.0f, 1.0f};
    QVector3D source_minimum = minimum;
    QVector3D source_maximum = maximum;
};

struct ManualSupport {
    QVector3D contact;
    std::optional<double> base_z;
    QJsonObject profile;
    std::optional<QVector3D> surface_normal;
};

struct SupportSurfaceHit {
    QVector3D contact;
    QVector3D outward_normal;
};

// One-to-one mirror of Photon Workshop 4.1.8's five support pages.  Do not
// collapse similarly named values: TreeSupportLib consumes each independently.
struct WorkshopSupportSettings {
    double critical_angle = 45.0;
    double anchor_distance = 3.0;
    double border_anchor_distance = 2.0; // retained although hidden by Workshop QML
    double border_offset = 0.5;
    bool reinforce_lowest_points = true;
    bool reinforce_lowest_lines = true;
    double lowest_anchor_distance = 2.0;
    double reinforce_radius = 2.3;
    bool support_inside_hollowed = true;
    bool only_ground_supports = false;
    bool reinforce_horizontal_surfaces = true; // hidden by 4.1.8 QML
    double horizontal_surface_anchor_distance = 3.0;
    double lowest_point_search_horizontal_error = 0.1f;

    double top_distance_in_model = 0.3;
    double top_width = 0.35;
    double top_contact_width = 0.5;
    bool top_ball_contact = false;
    double top_ball_diameter = 0.8;
    double top_length = 2.0;
    int top_tip_type = 1;
    double bottom_distance_in_model = 0.2;
    double bottom_top_width = 0.35;
    double bottom_contact_width = 0.6;
    bool bottom_ball_contact = false;
    double bottom_ball_diameter = 1.0;
    double bottom_length = 3.0;
    double bottom_min_angle_to_surface = 60.0;
    double bottom_max_angle_to_vertical = 45.0;
    double max_small_pillar_height = 3.0;
    double small_pillar_width = 0.5;
    bool remove_short_supports = true;
    double short_support_length = 1.0;
    bool platform_connection_enabled = false;
    double platform_connection_height = 0.8;
    double platform_connection_radius = 7.0;
    double platform_connection_slope = 60.0;

    int polygon_edge_number = 6;
    int max_branch_number = 8;
    double branch_top_width = 1.2;
    double branch_bottom_width = 1.5;
    double trunk_top_width = 1.5;
    double trunk_bottom_width = 1.5;
    double branch_min_angle = 45.0;
    double branch_max_start_height = 10.0;
    bool cross_connection_enabled = true;
    double cross_start_height = 3.0;
    double cross_width = 0.6;
    double cross_angle = 45.0;
    double cross_interval = 5.0;

    bool base_plate_enabled = true;
    double base_plate_offset = 3.0;
    double base_plate_height = 0.5;
    double base_plate_slope = 60.0;
    QString base_plate_type = "convex_hull";
    bool base_perforation_enabled = true;
    double base_hole_radius = 2.0;
    double base_hole_interval = 0.2;
    int base_hole_edge_number = 6;
    bool honeycomb_perforation = false;

    double min_spacing_from_model = 0.5;
    double max_offset_from_contact = 15.0;
    double auto_reduction_scale = 0.5;
    double min_contact_width = 0.1;
    double thin_wall_distance_scale = 0.5;
    double thin_wall_min_distance = 0.1;
    double self_support_offset = 1.0;
    double lowest_surface_self_support_offset = 1.0;
    double min_support_line_length = 1.0;
    double min_overhang_area = 1.0;
    double min_lowest_surface = 1.0;
    bool reinforce_single_support = true;
    double reinforce_single_support_height = 20.0;
    double reinforce_single_support_spacing = 3.0;
};

struct SupportSettings {
    bool enabled = false;
    bool automatic = true;
    QString shape = "cylinder";
    QString support_type = "auto";
    QString structure = "branch";
    bool workshop_enabled = true;
    WorkshopSupportSettings workshop;
    double angle = 45.0;
    double spacing = 4.0; // legacy compatibility target
    double minimum_spacing = 2.0;
    double maximum_spacing = 6.0;
    double density = 6.25; // contacts/cm² of projected downward surface
    QString distribution = "uniform";
    int distribution_seed = 1;
    bool auto_island_detection = true;
    double island_size_threshold = 0.25;
    QString tip_shape = "cone";
    double tip = 0.5;
    double trunk = 1.2;
    double base = 4.5;
    double tip_height = 1.5;
    double tip_angle = 30.0;
    double contact_offset = 0.15;
    double minimum_wall_thickness = 0.4;
    double base_height = 0.8;
    double platform_thickness = 1.0;
    double platform_outset = 3.0;
    double penetration = 0.15;
    double minimum_height = 2.0;
    double maximum_height = 180.0;
    double maximum_unsupported_length = 20.0;
    double pillar_angle = 12.0;
    double pillar_taper = 0.08;
    double collision_clearance = 0.3;
    bool tree_enabled = true;
    double branch_diameter = 0.8;
    double branch_angle = 45.0;
    double maximum_branch_length = 20.0;
    double branch_merge_distance = 8.0;
    bool auto_trunk_scaling = true;
    double branch_max_distance = 30.0;
    int branch_max_children = 6;
    double branch_max_trunk = 3.2;
    bool reinforcement = true;
    QString reinforcement_pattern = "horizontal";
    double reinforcement_interval = 12.0;
    double reinforcement_max_span = 15.0;
    double reinforcement_thickness = 0.8;
    double bracing_angle = 45.0;
    double minimum_bracing_height = 15.0;
    QString base_type = "raft";
    QString raft_shape = "convex_hull";
    double raft_edge_bevel = 0.4;
    bool peel_force_estimation = true;
    double maximum_layer_area = 2500.0;
    double load_safety_factor = 1.5;
    bool adaptive_density = true;
    bool adaptive_diameter = true;
    bool center_load_balancing = true;
    bool detect_thin_features = true;
    bool detect_suction_cups = true;
    bool detect_unsupported_bridges = true;
    double minimum_feature_size = 0.25;
    bool edge_reinforcement = true;
    bool avoid_visible_surfaces = true;
    bool validate_printability = true;
    int segments = 12;
    // Used by the support preview to apply the same automatic model-clearance
    // formula as the Rust scene builder. It is not a support preset field.
    double layer_height = 0.05;
    std::vector<ManualSupport> manual;
    std::optional<std::vector<ManualSupport>> automatic_contacts;
};

enum class SceneObjectType { Model, Gerber, Drill, Svg, ViewerScene, PrintJob };

struct LiveShapeKey {
    QString input;
    std::optional<quint32> workshop_node;
    bool saved_supports;
    QVector3D rotation;
    QVector3D scale;
    float z;
    std::array<double, 3> build_volume;
    double layer_height;
    quint64 settings_revision;

    bool operator==(const LiveShapeKey &other) const {
        return std::tie(input, workshop_node, saved_supports, rotation, scale, z,
                        build_volume, layer_height, settings_revision) ==
               std::tie(other.input, other.workshop_node, other.saved_supports,
                        other.rotation, other.scale, other.z, other.build_volume,
                        other.layer_height, other.settings_revision);
    }
};

struct PcbSettings {
    double exposure = 60.0;
    QString drill_mode = "clear";
    bool invert = false;
    bool auto_mirror = true;
    double invert_margin = 0.0;
    double simplify = 0.012;
};

struct LinearPattern {
    static constexpr int max_instances = 10000;
    double direction = 0.0;
    double offset_x = 0.0;
    double offset_y = 0.0;
    double angle = 0.0;
};

struct SceneObject {
    quint64 id = 0;
    quint64 copy_source_id = 0;
    float copy_yaw_offset = 0.0f;
    std::optional<LinearPattern> pattern; // Settings belong to the source.
    QPoint pattern_cell; // (0,0) for the source and for unrelated copies.
    SceneObjectType type = SceneObjectType::Model;
    QString path;
    // Keep imported mesh references stable when Save replaces their archive.
    QString workshop_source_backup;
    // Shared by clipboard copies and undo snapshots until the last reference is gone.
    std::shared_ptr<QTemporaryDir> edited_mesh_directory;
    QString edited_mesh_path;
    // The preview orders triangles by exterior, cavity and lattice.
    qsizetype cavity_first = 0;
    qsizetype lattice_first = 0;
    std::optional<quint32> workshop_node;
    bool workshop_saved_supports = false;
    float support_rotation_z = 0.0f;
    std::optional<QVector2D> support_source_xy;
    QString display_name;
    bool visible = true;
    bool selected = false;
    QVector3D move{0.0f, 0.0f, 0.0f};
    QVector3D rotate{0.0f, 0.0f, 0.0f};
    QVector3D scale{1.0f, 1.0f, 1.0f};
    bool mirror_x = false;
    bool mirror_y = false;
    bool mirror_z = false;
    bool editable = true;
    // Interactive transforms are kept on the GPU, like OrcaSlicer's
    // GLVolume::world_matrix(). Rust bakes the final transform only for Slice;
    // ordinary edits never re-import or re-upload the preview mesh.
    QMatrix4x4 display_transform;
    // Cache exact bounds for the current linear map. Moving the model only
    // changes its translation, so it doesn't walk the vertex buffer.
    std::optional<QMatrix4x4> model_linear_transform;
    QVector3D model_linear_minimum;
    QVector3D model_linear_maximum;
    SupportSettings supports;
    PcbSettings pcb;
    SceneData visual;
    qint64 visual_source_bytes = -1;
    qint64 visual_source_modified = 0;
    // Transient production geometry; never serialized as a printable job.
    QVector<float> live_supports;
    std::vector<ManualSupport> live_automatic_contacts;
    quint64 support_settings_revision = 0;
    std::optional<LiveShapeKey> live_key;
    QVector2D live_requested_xy;
    std::optional<QVector2D> live_source_xy;
    QVector2D live_support_origin;
    float live_support_rotation_z = 0.0f;
    QVector3D live_support_minimum;
    QVector3D live_support_maximum;
    double live_lift = 0.0;
    int live_support_count = 0;
    bool live_dirty = true;
    bool live_valid = false;

    QVector2D supportReferenceOrigin(const QVector2D &position) const;
    QMatrix4x4 supportPlacementTransform(const QVector2D &source_origin, float source_yaw) const {
        QMatrix4x4 transform;
        transform.translate(display_transform(0, 3), display_transform(1, 3), 0);
        transform.rotate(rotate.z() - source_yaw, 0, 0, 1);
        transform.translate(-source_origin.x(), -source_origin.y(), 0);
        return transform;
    }

    QMatrix4x4 liveSupportTransform() const {
        return supportPlacementTransform(live_support_origin, live_support_rotation_z);
    }
    QMatrix4x4 placementFrom(const SceneObject &other) const;
    QMatrix4x4 manualSupportTransform() const;

    QMatrix4x4 modelDisplayTransform() const {
        QMatrix4x4 lift;
        lift.translate(0.0f, 0.0f, float(live_lift));
        return lift * display_transform;
    }
    QVector3D displayedMinimum() const { return visual.minimum + QVector3D(0, 0, float(live_lift)); }
    QVector3D displayedMaximum() const { return visual.maximum + QVector3D(0, 0, float(live_lift)); }

    bool isModel() const { return type == SceneObjectType::Model; }
    const QString &sourcePath() const {
        if (!edited_mesh_path.isEmpty())
            return edited_mesh_path;
        return workshop_source_backup.isEmpty() ? path : workshop_source_backup;
    }
    void updateModelTransform(float uniform_scale_ratio = 0.0f);
    bool isArtwork() const {
        return type == SceneObjectType::Gerber || type == SceneObjectType::Drill ||
               type == SceneObjectType::Svg;
    }
};

struct ProcessResult {
    bool ok = false;
    QString output;
};

bool supportedModel(const QString &path);
bool supportedGerber(const QString &path);
bool supportedDrill(const QString &path);
bool supportedSvg(const QString &path);
bool supportedArtwork(const QString &path);
// Each entry lists the original triangle indices of one independent part.
using ImportParts = QVector<QVector<qsizetype>>;
bool loadScene(const QString &path, SceneData &scene, QString &error, ImportParts *parts = nullptr);
QString number(double value);
QString triplet(const QVector3D &value);
