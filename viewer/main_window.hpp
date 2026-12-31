#pragma once

#include "scene.hpp"

#include <QDeadlineTimer>
#include <QJsonArray>
#include <QJsonObject>
#include <QMainWindow>
#include <QSet>

#include <array>
#include <memory>
#include <optional>
#include <unordered_map>
#include <vector>

class QAction;
class QByteArray;
class QCheckBox;
class QCloseEvent;
class QComboBox;
class QDoubleSpinBox;
class QDragEnterEvent;
class QDropEvent;
class QDockWidget;
class QEvent;
class QFormLayout;
class QKeyEvent;
class QLabel;
class QLineEdit;
class QListWidget;
class QPlainTextEdit;
class QProcess;
class QPushButton;
class QSlider;
class QSpinBox;
class QTabWidget;
class QTemporaryDir;
class QTimer;
class QActionGroup;
class PrintView;
class LiveSlicer;
struct PunchSettings;
class SupportPreview;

class MainWindow final : public QMainWindow {
public:
    explicit MainWindow(const QStringList &initial_files = {}, QWidget *parent = nullptr,
                        bool non_interactive = false);
    ~MainWindow() override;
    std::size_t importedObjectCount() const noexcept { return m_objects.size(); }
    std::size_t importedSourceCount() const noexcept { return m_imported_sources; }
    bool runHistorySmokeTest(QString &error);
    bool runLinearPatternSmokeTest(QString &error);
    bool runNavigationSmokeTest(QString &error);
    bool runSupportPreviewSmokeTest(QString &error);
    bool runPwszWorkflowSmokeTest(QString &error);

protected:
    void closeEvent(QCloseEvent *event) override;
    void dragEnterEvent(QDragEnterEvent *event) override;
    void dropEvent(QDropEvent *event) override;
    void keyPressEvent(QKeyEvent *event) override;
    bool eventFilter(QObject *watched, QEvent *event) override;

private:
    enum class PrintState { Unknown, Idle, Active, Printing, Paused };

    struct NamedSupportPreset {
        QString name;
        SupportSettings settings;
        QJsonObject archived_profile{};
    };
    std::vector<NamedSupportPreset> m_builtin_support_presets;

    struct EditorSnapshot {
        quint64 support_buffer_generation = 0;
        std::vector<SceneObject> objects;
        SupportSettings default_supports;
        PcbSettings default_pcb;
        std::array<double, 3> zone{};
        QJsonObject print;
    };

    struct ManualSupportEdit {
        SceneObject *model;
        EditorSnapshot before;
        bool was_slice_overlay;
        QSet<quint64> changed_objects;
        int moving_anchor = -1;
        QJsonObject controls;
        std::vector<ManualSupport> automatic_rows;
    };

    void buildInterface();
    QWidget *buildCentre();
    QWidget *buildLayersPanel();
    QWidget *buildTransformPanel();
    SceneObject *patternSource() const;
    void loadPatternControls();
    void applyLinearPattern(const QWidget *changed);
    QJsonObject linearPatternsJson() const;
    void restoreLinearPatterns(const QJsonObject &patterns, std::size_t first);
    QWidget *buildHollowPanel(QWidget *parent);
    void updateHollowPanel();
    void applyHollow();
    PunchSettings punchSettings() const;
    void punchAt(int index, const QVector3D &contact, const QVector3D &normal);
    QWidget *buildSupportPanel();
    QWidget *buildPcbPanel();
    QWidget *buildPrintPanel();
    QWidget *buildCloudPanel();
    void connectActions();
    void loadSettings();
    void saveSettings() const;
    QJsonObject printSettingsJson() const;
    void setPrintSettings(const QJsonObject &print);
    void updatePrintPresetChoices();
    void applyFactoryPrintPreset(bool film_changed);

    void importDialog();
    void importPaths(const QStringList &paths);
    bool importPath(const QString &path);
    bool importSeparateParts(const SceneObject &source, const ImportParts &parts);
    bool importWorkshopScene(const QString &path);
    void saveProject(bool choose_path);
    bool writeWorkshopProject(const QString &output, QString &error);
    void deleteSelection(bool clipboard_cut = false);
    void copySelectedObjects(bool cut);
    void pasteObjects(const QPointF &position);
    SceneObject *linkedSource(SceneObject &object) const;
    std::vector<SceneObject *> selectedEditRepresentatives(bool visible_only = false);
    std::vector<SceneObject *> selectedModelEditTargets();
    bool moveModelXY(SceneObject &object, const QVector2D &delta);
    float boundedZOffset(const SceneObject &object, float requested) const;
    void setLocalModelYaw(SceneObject &object, float yaw);
    void syncLinkedCopy(SceneObject &copy, const SceneObject &source,
                        std::optional<QVector2D> source_origin_delta = std::nullopt);
    void syncLinkedCopies(const SceneObject &source,
                          std::optional<QVector2D> source_origin_delta = std::nullopt);
    bool breakCopyLink(SceneObject &object);
    void promoteLinkedCopy(SceneObject &source, bool deleting);
    QString partListName(const SceneObject &object) const;
    QStringList pcbSources() const;
    void autoLayout(const QString &title);
    void selectionFromList();
    void showPartsMenu(const QPoint &position);
    void renameSelectedPart();
    void applyPartNames(const QSet<quint64> &ids, const QString &name);
    void setSelectedPartsVisible(bool visible);
    void selectionFromView(int index, Qt::KeyboardModifiers modifiers);
    void selectionFromBox(const std::vector<int> &indices, Qt::KeyboardModifiers modifiers);
    std::vector<SceneObject *> selectedObjects();
    std::vector<const SceneObject *> selectedObjects() const;
    SceneObject *firstSelectedModel();
    SceneObject *firstSelectedArtwork();
    void refreshObjectList();
    void refreshView(bool reload_geometry = true);
    void refreshPropertyPanels(bool select_default_tab = true);
    void loadTransformControls();
    void loadSupportControls();
    void loadPcbControls();
    void applyTransformLive(const QWidget *changed);
    void applyZOffsetLive();
    bool constrainModelZ(SceneObject &object);
    bool constrainPlateZ(bool record_history = false);
    void applySupportsLive();
    SupportSettings supportSettingsFromControls(SupportSettings support) const;
    void loadManualSupportControls();
    void applyManualSupportProfile(const SupportSettings &support, bool replace);
    void applyPcbLive();
    void centreSelection();
    void snapArtworkSelection();
    void applySupportPreset(int index);
    void refreshSupportPresetCombo(const QString &selected_name = {});
    void addSupportPreset();
    void chooseSupportScript();
    bool importSupportScript(const QString &path, QString &error);
    void deleteCurrentSupportPreset();
    void applySupportSettingsToControls(const SupportSettings &support);
    void resetSupportControlLimits();
    void enforceSupportConstraints(QWidget *changed = nullptr);
    void updateSupportControlVisibility();
    double automaticSupportLift(const SceneObject &object, bool preview = false) const;
    void updateAutomaticSupportLift(SceneObject &object);
    void scheduleLive(const QSet<quint64> &requested = {});
    void syncSupportPreview();
    int supportPresetIndexFor(const SupportSettings &support) const;
    void removeManualSupport();
    void refreshManualSupports();
    void updateSelectionOrder(quint64 latest = 0);
    SceneObject *manualSupportTarget() const;
    void startManualSupportEdit();
    void finishManualSupportEdit(bool apply);
    void setupManualSupportEditor(bool active);
    void beginManualSupportChange();
    double manualSupportPreviewLift(const SceneObject &model) const;
    void updateManualSupportDraft(int anchor = -1);
    void editManualSupportAt(int anchor, const std::optional<SupportSurfaceHit> &hit,
                             Qt::KeyboardModifiers modifiers);
    void selectManualSupports(const std::vector<int> &anchors);
    void deleteManualSupports(std::vector<int> anchors);
    int storeManualSupport(const SupportSurfaceHit &hit, std::optional<double> base_z, int anchor = -1);
    const ManualSupport &supportEditorPoint(int row) const;
    std::vector<ManualSupport> &pinAutomaticSupportPoints();
    int makeManualSupportEditable(int row);
    void updateManualSupportMarkers();
    void gizmoTransform(int mode, const QVector3D &direction, float amount, const QVector3D &pivot);
    void updateGizmoScaleLimits();
    void transformVisual(SceneObject &object, int mode, const QVector3D &delta,
                         const std::optional<QVector3D> &pivot = std::nullopt);
    void rebuildArtworkPreviews(bool registered_layers_only = false);
    void updateArtworkPreviews(bool registered_layers_only);
    bool rebuildObject(SceneObject &object, bool show_error = true, ImportParts *parts = nullptr);

    void updateLayerControls();
    void updateLayerLabel(int layer);
    void showInspectionLayers(const SceneObject &object);
    void exitSliceOverlay();
    void printingZoneChanged();
    void printSettingsChanged();
    void recordPrintSettingsHistory();
    void syncPrintSettingsHistoryBaseline();
    void invalidateSlice(bool update_live = true);
    void updateActions();
    void sliceScene();
    void cancelSlice();
    void finishSlice(const QString &output, SceneData scene, const QString &command_output);
    void setOutputStatus(const QString &text, const QString &path = {}, const QString &detail = {});
    void togglePrinting();
    void runPrepared();
    bool uploadToCloud();
    void startPrinting();

    void browseCloudConfig();
    void loginToCloud();
    void connectToCloud(bool show_result);
    void finishCloudConnection(QProcess *process, bool show_result,
                               const QString &forced_error = {});
    void updatePrinterPrintCapabilities();
    bool validateCloudInputs(qulonglong &printer_id);
    void abortOperations();
    void resetPrintStatus();
    void pollPrintStatus();
    void applyPrintOrderResult(const ProcessResult &result, PrintState expected,
                               const QString &title);
    void requestPrinterStatus();
    void startBuiltinExposure();
    void stopBuiltinExposure();

    ProcessResult runRust(const QStringList &arguments, const QString &title,
                          int timeout_ms = 15 * 60 * 1000,
                          const QByteArray &standard_input = {});
    QString rustCli() const;
    QByteArray projectJson(const SceneObject *isolated = nullptr,
                           bool expose_isolated_drill = false) const;
    QString makeTemporaryPath(const QString &suffix) const;
    bool writeTemporaryProject(QString &path, QString &error,
                               const SceneObject *isolated = nullptr,
                               bool expose_isolated_drill = false) const;
    void appendLog(const QString &text);
    EditorSnapshot captureSnapshot() const;
    void restoreSnapshot(const EditorSnapshot &snapshot);
    void recordHistory(bool coalesce);
    void pushHistory(EditorSnapshot snapshot);
    void undo();
    void redo();
    void transformGestureFinished();
    void updateHistoryActions();

    PrintView *m_view = nullptr;
    QListWidget *m_object_list = nullptr;
    QTabWidget *m_tabs = nullptr;
    QWidget *m_parts_panel = nullptr;
    QWidget *m_transform_panel = nullptr;
    QWidget *m_support_panel = nullptr;
    QWidget *m_pcb_panel = nullptr;
    QWidget *m_layer_controls = nullptr;
    QSlider *m_layer_slider = nullptr;
    QSpinBox *m_layer_number = nullptr;
    QLabel *m_layer_label = nullptr;
    QLabel *m_printing_time_label = nullptr;
    QLabel *m_resin_usage_label = nullptr;
    QSlider *m_support_opacity = nullptr;
    QSlider *m_model_opacity = nullptr;
    QDockWidget *m_layer_dock = nullptr;
    QPushButton *m_break_copy_link = nullptr;
    QPlainTextEdit *m_log = nullptr;

    QDoubleSpinBox *m_move[3]{};
    QDoubleSpinBox *m_rotate[3]{};
    QDoubleSpinBox *m_scale[3]{};
    QSpinBox *m_pattern_count_x = nullptr;
    QSpinBox *m_pattern_count_y = nullptr;
    QLabel *m_pattern_total = nullptr;
    QDoubleSpinBox *m_pattern_direction = nullptr;
    QDoubleSpinBox *m_pattern_offset_x = nullptr;
    QDoubleSpinBox *m_pattern_offset_y = nullptr;
    QDoubleSpinBox *m_pattern_angle = nullptr;
    QWidget *m_hollow_panel = nullptr;
    QDoubleSpinBox *m_layout_spacing = nullptr;
    QDoubleSpinBox *m_layout_margin = nullptr;
    QSpinBox *m_layout_rotation_step = nullptr;
    QComboBox *m_layout_order = nullptr;
    QComboBox *m_layout_start_position = nullptr;
    QPushButton *m_layout_platform = nullptr;
    QPushButton *m_layout_all = nullptr;
    QDoubleSpinBox *m_hollow_thickness = nullptr;
    QDoubleSpinBox *m_hollow_accuracy = nullptr;
    QComboBox *m_hollow_filter = nullptr;
    QSpinBox *m_hollow_cavities = nullptr;
    QDoubleSpinBox *m_hollow_volume = nullptr;
    QComboBox *m_hollow_lattice = nullptr;
    QDoubleSpinBox *m_hollow_cell = nullptr;
    QDoubleSpinBox *m_hollow_radius = nullptr;
    QPushButton *m_punch_mode = nullptr;
    QDoubleSpinBox *m_punch_outer = nullptr;
    QDoubleSpinBox *m_punch_inner = nullptr;
    QDoubleSpinBox *m_punch_extension = nullptr;
    QDoubleSpinBox *m_punch_depth = nullptr;
    QCheckBox *m_punch_keep = nullptr;
    QCheckBox *m_constrain_positive_z = nullptr;
    QCheckBox *m_uniform_scaling = nullptr;
    QCheckBox *m_mirror[3]{};

    QComboBox *m_support_preset = nullptr;
    QCheckBox *m_support_enabled = nullptr;
    QCheckBox *m_support_auto = nullptr;
    QComboBox *m_support_shape = nullptr;
    QComboBox *m_support_distribution = nullptr;
    QSpinBox *m_support_seed = nullptr;
    QComboBox *m_support_structure = nullptr;
    QDoubleSpinBox *m_support_angle = nullptr;
    QDoubleSpinBox *m_support_spacing = nullptr;
    QDoubleSpinBox *m_support_min_spacing = nullptr;
    QDoubleSpinBox *m_support_max_spacing = nullptr;
    QDoubleSpinBox *m_support_density = nullptr;
    QCheckBox *m_support_auto_island = nullptr;
    QDoubleSpinBox *m_support_island_area = nullptr;
    QComboBox *m_support_tip_shape = nullptr;
    QDoubleSpinBox *m_support_tip = nullptr;
    QDoubleSpinBox *m_support_trunk = nullptr;
    QDoubleSpinBox *m_support_base = nullptr;
    QDoubleSpinBox *m_support_tip_height = nullptr;
    QDoubleSpinBox *m_support_tip_angle = nullptr;
    QDoubleSpinBox *m_support_contact_offset = nullptr;
    QDoubleSpinBox *m_support_min_wall = nullptr;
    QDoubleSpinBox *m_support_base_height = nullptr;
    QDoubleSpinBox *m_support_platform_thickness = nullptr;
    QDoubleSpinBox *m_support_platform_outset = nullptr;
    QDoubleSpinBox *m_support_penetration = nullptr;
    QDoubleSpinBox *m_support_min_height = nullptr;
    QDoubleSpinBox *m_support_max_height = nullptr;
    QDoubleSpinBox *m_support_max_unsupported = nullptr;
    QDoubleSpinBox *m_support_pillar_angle = nullptr;
    QDoubleSpinBox *m_support_pillar_taper = nullptr;
    QDoubleSpinBox *m_support_collision_clearance = nullptr;
    QCheckBox *m_support_tree_enabled = nullptr;
    QDoubleSpinBox *m_support_branch_diameter = nullptr;
    QDoubleSpinBox *m_support_branch_angle = nullptr;
    QDoubleSpinBox *m_support_branch_max_length = nullptr;
    QDoubleSpinBox *m_support_branch_merge_distance = nullptr;
    QCheckBox *m_support_auto_trunk_scaling = nullptr;
    QDoubleSpinBox *m_support_branch_max_distance = nullptr;
    QSpinBox *m_support_branch_max_children = nullptr;
    QDoubleSpinBox *m_support_branch_max_trunk = nullptr;
    QCheckBox *m_support_reinforcement = nullptr;
    QComboBox *m_support_reinforcement_pattern = nullptr;
    QDoubleSpinBox *m_support_reinforcement_interval = nullptr;
    QDoubleSpinBox *m_support_reinforcement_max_span = nullptr;
    QDoubleSpinBox *m_support_reinforcement_thickness = nullptr;
    QDoubleSpinBox *m_support_bracing_angle = nullptr;
    QDoubleSpinBox *m_support_min_bracing_height = nullptr;
    QComboBox *m_support_base_type = nullptr;
    QComboBox *m_support_raft_shape = nullptr;
    QDoubleSpinBox *m_support_raft_bevel = nullptr;
    QCheckBox *m_support_peel_estimation = nullptr;
    QDoubleSpinBox *m_support_max_layer_area = nullptr;
    QDoubleSpinBox *m_support_load_safety = nullptr;
    QCheckBox *m_support_adaptive_density = nullptr;
    QCheckBox *m_support_adaptive_diameter = nullptr;
    QCheckBox *m_support_center_balance = nullptr;
    QCheckBox *m_support_detect_thin = nullptr;
    QCheckBox *m_ws_only_ground = nullptr;
    QCheckBox *m_support_detect_suction = nullptr;
    QCheckBox *m_support_detect_bridges = nullptr;
    QDoubleSpinBox *m_support_min_feature = nullptr;
    QCheckBox *m_support_edge_reinforcement = nullptr;
    QCheckBox *m_support_avoid_visible = nullptr;
    QCheckBox *m_support_validate_printability = nullptr;
    QSpinBox *m_support_segments = nullptr;
    // Photon Workshop 4.1.8 controls which have no one-to-one field in the
    // legacy native support editor.
    QDoubleSpinBox *m_ws_reinforce_radius = nullptr;
    QDoubleSpinBox *m_ws_top_contact_width = nullptr;
    QCheckBox *m_ws_top_ball_contact = nullptr;
    QDoubleSpinBox *m_ws_top_ball_diameter = nullptr;
    QComboBox *m_ws_top_tip_type = nullptr;
    QDoubleSpinBox *m_ws_bottom_distance = nullptr;
    QDoubleSpinBox *m_ws_bottom_top_width = nullptr;
    QDoubleSpinBox *m_ws_bottom_contact_width = nullptr;
    QCheckBox *m_ws_bottom_ball_contact = nullptr;
    QDoubleSpinBox *m_ws_bottom_ball_diameter = nullptr;
    QDoubleSpinBox *m_ws_bottom_length = nullptr;
    QDoubleSpinBox *m_ws_bottom_min_surface_angle = nullptr;
    QDoubleSpinBox *m_ws_bottom_max_vertical_angle = nullptr;
    QDoubleSpinBox *m_ws_small_pillar_height = nullptr;
    QDoubleSpinBox *m_ws_small_pillar_width = nullptr;
    QCheckBox *m_ws_remove_short = nullptr;
    QDoubleSpinBox *m_ws_short_length = nullptr;
    QCheckBox *m_ws_platform_connection = nullptr;
    QDoubleSpinBox *m_ws_platform_height = nullptr;
    QDoubleSpinBox *m_ws_platform_radius = nullptr;
    QDoubleSpinBox *m_ws_platform_slope = nullptr;
    QDoubleSpinBox *m_ws_branch_bottom_width = nullptr;
    QCheckBox *m_ws_base_enabled = nullptr;
    QDoubleSpinBox *m_ws_base_slope = nullptr;
    QCheckBox *m_ws_base_perforation = nullptr;
    QDoubleSpinBox *m_ws_hole_radius = nullptr;
    QDoubleSpinBox *m_ws_hole_interval = nullptr;
    QSpinBox *m_ws_hole_edges = nullptr;
    QCheckBox *m_ws_honeycomb = nullptr;
    QDoubleSpinBox *m_ws_thin_wall_scale = nullptr;
    QDoubleSpinBox *m_ws_thin_wall_min_distance = nullptr;
    QDoubleSpinBox *m_ws_self_support_offset = nullptr;
    QDoubleSpinBox *m_ws_lowest_surface_offset = nullptr;
    QDoubleSpinBox *m_ws_min_line_length = nullptr;
    QDoubleSpinBox *m_ws_min_lowest_surface = nullptr;
    QListWidget *m_manual_supports = nullptr;
    QWidget *m_manual_support_list = nullptr;
    QPushButton *m_manual_edit_button = nullptr;
    QWidget *m_manual_edit_finish = nullptr;
    QWidget *m_manual_edit_tools = nullptr;
    QWidget *m_auto_support_actions = nullptr;
    QCheckBox *m_continuous_support_update = nullptr;
    QSet<quint64> m_explicit_support_updates;
    QTabWidget *m_support_parameter_tabs = nullptr;
    QSpinBox *m_manual_anchor_size = nullptr;
    QLabel *m_simplified_support_heading = nullptr;
    QActionGroup *m_gizmo_actions = nullptr;
    std::optional<ManualSupportEdit> m_manual_edit;
    std::vector<quint64> m_selection_order;
    QFormLayout *m_support_form = nullptr;
    std::vector<QFormLayout *> m_support_forms;
    std::vector<QWidget *> m_support_preview_controls;
    SupportPreview *m_support_preview = nullptr;

    QDoubleSpinBox *m_pcb_exposure = nullptr;
    QComboBox *m_pcb_drill_mode = nullptr;
    QCheckBox *m_pcb_invert = nullptr;
    QDoubleSpinBox *m_pcb_invert_margin = nullptr;
    QDoubleSpinBox *m_pcb_simplify = nullptr;
    QLabel *m_pcb_status = nullptr;

    QDoubleSpinBox *m_zone[3]{};
    QCheckBox *m_grid_snap = nullptr;
    QDoubleSpinBox *m_snap_step = nullptr;
    QDoubleSpinBox *m_layer_height = nullptr;
    QSpinBox *m_bottom_layers = nullptr;
    QDoubleSpinBox *m_bottom_exposure = nullptr;
    QDoubleSpinBox *m_exposure = nullptr;
    QDoubleSpinBox *m_lift_height = nullptr;
    QDoubleSpinBox *m_lift_speed = nullptr;
    QDoubleSpinBox *m_off_time = nullptr;
    QDoubleSpinBox *m_bottom_off_time = nullptr;
    QDoubleSpinBox *m_wait_before_lift[2]{};
    QDoubleSpinBox *m_wait_after_lift[2]{};
    QDoubleSpinBox *m_retract_speed = nullptr;
    QCheckBox *m_two_stage_motion = nullptr;
    QSpinBox *m_transition_layers = nullptr;
    struct MotionStepControls {
        QDoubleSpinBox *height = nullptr;
        QDoubleSpinBox *lift = nullptr;
        QDoubleSpinBox *retract = nullptr;
    };
    MotionStepControls m_motion[2][2]{};
    QComboBox *m_anti_alias = nullptr;
    QCheckBox *m_random_erode = nullptr;
    QDoubleSpinBox *m_shrinkage[3]{};
    QComboBox *m_release_film = nullptr;
    QComboBox *m_print_setting = nullptr;
    QJsonObject m_print_profile;
    QJsonArray m_factory_print_presets;
    QLabel *m_output_label = nullptr;

    QLineEdit *m_cloud_config = nullptr;
    QComboBox *m_printer_selector = nullptr;
    QLineEdit *m_printer_id = nullptr;
    QLabel *m_printer_model = nullptr;
    QLabel *m_connection_status = nullptr;
    QPlainTextEdit *m_printer_response = nullptr;
    QPushButton *m_cloud_connect_button = nullptr;
    QProcess *m_cloud_status_process = nullptr;
    QLabel *m_cloud_file_label = nullptr;
    QCheckBox *m_print_preheating = nullptr;
    QCheckBox *m_print_automatic_feed = nullptr;
    QCheckBox *m_print_stirring = nullptr;
    QSpinBox *m_print_stirring_minutes = nullptr;
    QCheckBox *m_print_intelligent_release = nullptr;
    QCheckBox *m_print_failure_detection = nullptr;
    QCheckBox *m_print_light_off_compensation = nullptr;
    QCheckBox *m_print_smart_speed = nullptr;
    QCheckBox *m_print_automatic_top_up = nullptr;
    QCheckBox *m_print_platform_offset = nullptr;
    QCheckBox *m_print_camera_timelapse = nullptr;
    QCheckBox *m_print_ai_detection = nullptr;
    QString m_cloud_printer_output;
    QString m_selected_printer_model;
    QString m_selected_printer_model_id;
    QComboBox *m_exposure_pattern = nullptr;
    QSpinBox *m_exposure_duration = nullptr;

    QAction *m_import_action = nullptr;
    QAction *m_open_recent_action = nullptr;
    QAction *m_layout_action = nullptr;
    QAction *m_undo_action = nullptr;
    QAction *m_redo_action = nullptr;
    QAction *m_slice_action = nullptr;
    QAction *m_print_action = nullptr;
    QAction *m_abort_action = nullptr;
    QAction *m_status_action = nullptr;
    QAction *m_fit_action = nullptr;
    QAction *m_move_action = nullptr;
    QAction *m_zoom_box_action = nullptr;
    QAction *m_save_action = nullptr;
    QAction *m_save_as_action = nullptr;
    QString m_project_save_path;
    std::vector<std::unique_ptr<QTemporaryDir>> m_workshop_source_backups;
    QTimer *m_history_timer = nullptr;
    QTimer *m_layer_timer = nullptr;
    QTimer *m_print_status_timer = nullptr;
    QProcess *m_print_status_process = nullptr;
    PrintState m_print_state = PrintState::Unknown;
    qulonglong m_print_project_id = 0;
    std::optional<PrintState> m_pending_print_state;
    qulonglong m_pending_print_project_id = 0;
    QDeadlineTimer m_print_state_deadline;
    quint64 m_print_status_revision = 0;
    QProcess *m_slice_process = nullptr;
    bool m_slice_running = false;
    bool m_slice_cancelled = false;
    bool m_slice_stale = false;
    LiveSlicer *m_live = nullptr;
    QLabel *m_live_status = nullptr;
    bool m_live_suspended = false;
    bool m_live_test = false;

    std::vector<std::unique_ptr<SceneObject>> m_objects;
    std::size_t m_imported_sources = 0;
    std::vector<NamedSupportPreset> m_custom_support_presets;
    SupportSettings m_default_supports;
    PcbSettings m_default_pcb;
    QVector<LayerData> m_sliced_layers;
    std::optional<PrintEstimates> m_print_estimates;
    QString m_last_pwsz;
    QString m_slice_output_path;
    // An imported job remains the explicit Run target while editable objects
    // are changed. Slice writes the new scene back to this same path.
    QString m_imported_pwsz_path;
    bool m_imported_pwsz_is_pcb = false;
    double m_imported_pwsz_exposure = 0.0;
    std::optional<qulonglong> m_cloud_file_id;
    bool m_last_job_is_pcb = false;
    double m_last_pcb_exposure = 0.0;
    bool m_loading_controls = false;
    bool m_non_interactive = false;
    bool m_history_enabled = false;
    bool m_restoring_history = false;
    bool m_history_coalescing = false;
    bool m_gizmo_history_recorded = false;
    std::unordered_map<quint64, float> m_gizmo_z_corrections;
    bool m_slice_overlay_active = false;
    int m_busy_depth = 0;
    std::vector<EditorSnapshot> m_undo_history;
    std::vector<EditorSnapshot> m_redo_history;
    std::array<double, 3> m_history_zone{};
    QJsonObject m_history_print;
    quint64 m_next_object_id = 1;
    quint64 m_next_support_settings_revision = 1;
    std::vector<SceneObject> m_object_clipboard;
    QStringList m_clipboard_pcb_sources;
};
