#pragma once

#include "scene.hpp"
#include "workshop_geometry.hpp"

#include <QLineF>
#include <QMatrix4x4>
#include <QOpenGLBuffer>
#include <QOpenGLFunctions>
#include <QOpenGLShaderProgram>
#include <QOpenGLVertexArrayObject>
#include <QOpenGLWidget>
#include <QPointF>
#include <QPolygonF>
#include <QRectF>
#include <QSet>
#include <QTimer>
#include <QVariantAnimation>
#include <QVector2D>

#include <array>
#include <functional>
#include <memory>
#include <optional>
#include <unordered_map>
#include <vector>

class QMouseEvent;
class QPainter;
class QWheelEvent;
class ViewContours;

class PrintView final : public QOpenGLWidget, protected QOpenGLFunctions {
public:
    enum class GizmoMode { Move, Rotate, Scale };
    enum class AxonometricView { Isometric, Dimetric, Trimetric };
    enum class DisplayStyle { ShadedEdges, Shaded, HiddenLinesVisible, Wireframe };
    using SelectionHandler = std::function<void(int, Qt::KeyboardModifiers)>;
    using BoxSelectionHandler =
        std::function<void(const std::vector<int> &, Qt::KeyboardModifiers)>;
    using TransformHandler = std::function<void(GizmoMode, QVector3D, float, const QVector3D &)>;
    using TransformFinishedHandler = std::function<void()>;
    using PunchHandler = std::function<void(int, const QVector3D &, const QVector3D &)>;
    using SupportEditHandler = std::function<void(int, const std::optional<SupportSurfaceHit> &,
                                                  Qt::KeyboardModifiers)>;
    using SupportSelectionHandler = std::function<void(const std::vector<int> &)>;

    explicit PrintView(QWidget *parent = nullptr);
    ~PrintView() override;

    int layerCount() const;
    float layerZ(int index) const;
    bool sliceOverlayEnabled() const { return m_slice_overlay; }
    void setSliceOverlay(bool enabled);
    void setLayer(int index);
    void setBuildVolume(const QVector3D &volume);
    void setGridSnapEnabled(bool enabled);
    void setGridSnapStep(float step_mm);
    void setModelOpacity(int percent);
    void setSupportOpacity(int percent);
    void setLayers(const QVector<LayerData> &layers);
    void setSlicedModel(const QVector<float> &vertices,
                        const std::vector<PreparedPartRange> &parts = {});
    void setSlicedSupports(const QVector<float> &vertices);
    void keepPreparedSupportsForMove(const std::vector<std::unique_ptr<SceneObject>> &objects);
    static bool runSupportPickingSmokeTest(QString &error);
    void setLiveSupports(const std::vector<std::unique_ptr<SceneObject>> &objects);
    void setObjects(const std::vector<std::unique_ptr<SceneObject>> &objects);
    void setArtwork(const std::vector<std::unique_ptr<SceneObject>> &objects);
    void cacheClipboardRanges(const std::vector<int> &indices);
    bool appendClipboardInstances(const std::vector<std::unique_ptr<SceneObject>> &objects);
    bool appendLinkedInstances(const std::vector<std::unique_ptr<SceneObject>> &objects,
                               quint64 source_id);
    void removeObjectInstances(const std::vector<int> &index_map);
    bool restoreObjectInstances(const std::vector<std::unique_ptr<SceneObject>> &previous,
                                const std::vector<std::unique_ptr<SceneObject>> &objects);
    quint64 supportBufferGeneration() const { return m_support_generation; }
    std::optional<QVector<float>> cachedSupports(quint64 id, quint64 generation) const;
    void updateObjectTransforms(const std::vector<std::unique_ptr<SceneObject>> &objects);
    void updateLiveSupportVisibility(const std::vector<std::unique_ptr<SceneObject>> &objects);
    void setHiddenLiveSupports(QSet<quint64> ids,
                               const std::vector<std::unique_ptr<SceneObject>> &objects);
    void setGizmoMode(GizmoMode mode);
    void setRotationZOnly(bool enabled);
    void setGizmoScaleLimits(float minimum, float maximum);
    void setSelectionHandler(SelectionHandler handler);
    void setBoxSelectionHandler(BoxSelectionHandler handler);
    void setTransformHandler(TransformHandler handler);
    void setTransformFinishedHandler(TransformFinishedHandler handler);
    void setPunchHandler(PunchHandler handler, std::function<bool(int)> eligible = {});
    void setPunchSettings(const PunchSettings &settings);
    void setSupportEditor(quint64 object_id, SupportEditHandler handler = {},
                          SupportSelectionHandler select = {});
    void setSupportEditMarkers(QVector<QVector3D> contacts, QSet<int> selected, int radius,
                               float preview_lift);
    void resetCamera();
    void zoomToFit();
    void setZoomBoxEnabled(bool enabled);
    void setAxonometricView(AxonometricView view);
    void setDisplayStyle(DisplayStyle style);
    void setPerspectiveEnabled(bool enabled);
    void setSectionView(bool enabled);
    std::optional<QPointF> platePositionAt(const QPointF &position) const;
    bool runNavigationSmokeTest(QString &error);

protected:
    void initializeGL() override;
    void resizeGL(int width, int height) override;
    void paintGL() override;
    bool event(QEvent *event) override;
    void leaveEvent(QEvent *event) override;
    void mousePressEvent(QMouseEvent *event) override;
    void mouseMoveEvent(QMouseEvent *event) override;
    void mouseReleaseEvent(QMouseEvent *event) override;
    void wheelEvent(QWheelEvent *event) override;

private:
    struct Range {
        int first = 0;
        int count = 0;
        int object_index = -1;
        bool selected = false;
        QMatrix4x4 transform;
        bool visible = true;
        bool live = false;
        int motion_first = 0;
        int motion_count = 0;
        QVector3D minimum{};
        QVector3D maximum{};
        QVector<float> live_vertices{};
        bool linked_source = false;
        mutable QVector<ModelBoundsBlock> pick_blocks{};
        QVector<float> preview_vertices{};
        QVector<float> motion_vertices{};
        int prepared_owner = -1;
        int part_first = 0;
        int part_count = 0;
        int owner() const { return object_index >= 0 ? object_index : prepared_owner; }
    };
    struct PickBounds {
        QVector3D minimum;
        QVector3D maximum;
        bool valid = false;
        bool selected = false;
    };
    struct ClipboardRanges {
        Range model;
        Range supports;
        Range artwork;
    };
    struct PackedInstance {
        ClipboardRanges ranges;
        QVector<float> preview_vertices;
        QVector<float> motion_vertices;
        QVector<float> support_vertices;
        QVector<LayerData> artwork_layers;
    };
    struct TriangleBlock {
        int first = 0;
        int count = 0;
        int object_index = -1;
        QVector3D minimum;
        QVector3D maximum;
        QMatrix4x4 transform;
    };
    struct DrawSpan {
        int first = 0;
        int count = 0;
    };
    struct GizmoHit {
        int axis;
        bool rotating;
        QPointF direction;
        float units_per_pixel;
    };
    enum class CubeSide { Top, Front, Left, Right, Bottom, Back };
    struct CubeFace {
        CubeSide side;
        QPolygonF polygon;
        QPointF center;
        double facing;
    };
    static constexpr int ring_segments = 96;
    struct RingPoint {
        std::optional<QPointF> position;
        float depth = 0.0f;
    };
    struct GizmoAxis {
        QLineF arrow;
        std::array<RingPoint, ring_segments + 1> ring;
        std::optional<QRectF> ring_bounds;
        float mm_per_pixel = 0.0f;
    };
    using GizmoAxes = std::array<GizmoAxis, 3>;
    struct AxisDrag {
        GizmoHit hit;
        QPointF start;
        QVector3D origin;
        float radius;
        QMatrix4x4 inverse_mvp;
        std::optional<float> last_angle;
        float amount = 0.0f;
    };
    struct SectionDrag {
        AxisDrag control;
        QVector3D normal;
        float angle = 0.0f;
    };
    struct AxonometricTransition {
        QVector2D start;
        QVector2D delta;
        QVector3D anchor;
        float target_offset = 0.0f;
    };
    struct FrontMarker {
        QVector4D left;
        QVector4D right;
        QVector4D label;
    };
    struct ModelDraw {
        const Range *range;
        int first;
        int count;
        bool motion;
        GLuint detail_buffer = 0;
        int detail_source = -1;
    };
    struct DetailModel {
        GLuint buffer = 0;
        int count = 0;
        quint64 last_used = 0;
        int uploaded = 0;
    };
    struct LiveSupportBuffer {
        QVector<float> vertices;
        GLuint buffer = 0;
        int uploaded = 0;
        bool failed = false;
        bool retained = false;
    };
    class DetailUploader;

    void uploadIfReady();
    void uploadSliceIfReady();
    void uploadBuffer(QOpenGLBuffer &buffer, const QVector<float> &values);
    void uploadBuffers();
    void appendLineVertex(QVector<float> &target, const QVector3D &point);
    void appendLine(QVector<float> &target, const QVector3D &first, const QVector3D &second);
    void appendArtwork(const SceneObject &object, int index);
    void cachePackedInstance(const SceneObject &object);
    bool appendInstances(const std::vector<std::unique_ptr<SceneObject>> &objects,
                         const ClipboardRanges *repeat);
    void remapDetailModels(const std::vector<int> &index_map);
    void makePlatform();
    void makeGizmo();
    void updateGizmoGeometry(const std::vector<std::unique_ptr<SceneObject>> &objects);
    bool showObjectGizmo() const;
    static constexpr double gizmo_stroke_width = 4.5;
    static constexpr double active_gizmo_stroke_width = 6.0;
    static const std::array<QVector3D, 3> transform_axis_colours;
    const QVector3D &objectGizmoCenter() const;
    float objectGizmoRadius() const;
    float sectionGizmoRadius() const;
    std::optional<QPointF> projectRingPoint(const QVector4D &clip) const;
    GizmoAxes projectGizmo(const QMatrix4x4 &mvp, bool section) const;
    std::optional<GizmoHit> pickGizmo(const GizmoAxes &axes, const QPointF &position) const;
    AxisDrag beginAxisDrag(const GizmoHit &hit, const QPointF &position, const QMatrix4x4 &mvp,
                           const QVector3D &origin, float radius) const;
    float updateAxisDrag(AxisDrag &drag, const QPointF &position) const;
    void beginObjectDrag(const QPointF &position, const std::optional<GizmoHit> &hit);
    void updateObjectDrag(const QPointF &position);
    void finishObjectDrag();
    void makeSliceOverlay();
    bool inspectingSupports() const;
    static constexpr int camera_settle_ms = 140;
    void cameraMoved(int settle_ms = camera_settle_ms);
    void cameraSettled();
    void cancelViewTransition();
    void focusCamera(const QVector3D &target, float distance);
    void orientCamera(float yaw, float pitch);
    void orientCamera(CubeSide side);
    void zoomToRectangle(const QRectF &rectangle);
    std::vector<CubeFace> cubeFaces() const;
    void drawSectionPlane(const QMatrix4x4 &mvp);
    void drawCanvasGuides(QPainter &painter, const QMatrix4x4 &mvp);
    void drawPunchPreview(QPainter &painter, const QMatrix4x4 &mvp) const;
    bool punchSurface(const QPointF &position, QVector3D &contact, QVector3D &normal, int &index) const;
    void drawGizmo(QPainter &painter, const GizmoAxes &axes, bool section) const;
    void drawGizmoFeedback(QPainter &painter, const QVector3D &position, const QString &detail = {}) const;
    void initializeFrontMarker();
    void releaseFrontMarker();
    std::optional<FrontMarker> frontMarker(const QMatrix4x4 &mvp) const;
    void drawFrontMarker(const FrontMarker &marker);
    bool beginViewInteraction(const QPointF &position);
    void dragSection(const QPointF &position, Qt::KeyboardModifiers modifiers);
    bool sectionContains(const QVector3D &point) const;
    static float pointSegmentDistance(const QPointF &point, const QPointF &a, const QPointF &b);
    std::vector<ModelDraw> modelDraws(const QMatrix4x4 &mvp, std::vector<int> &details) const;
    void updateDetailModels(const std::vector<int> &details, std::vector<ModelDraw> &draws);
    void updateLiveSupportBuffers(std::vector<const Range *> &draws);
    bool uploadMeshChunk(GLuint &buffer, const QVector<float> &vertices, int &uploaded);
    void clearDetailModels();
    void clearLiveSupportBuffers();
    void releaseDetailContext();
    bool usesPreparedSupports() const;
    bool supportRangeVisible(const Range &range) const;
    bool liveSupportVisible(const SceneObject &object) const;
    bool objectVisible(const SceneObject &object) const;
    Range liveSupportRange(const SceneObject &object, int index) const;
    void appendPreparedGeometry(std::vector<Range> &ranges, QVector<float> &buffer,
                                       const QVector<float> &vertices, bool selected = false);
    void drawRange(QOpenGLBuffer &buffer, int first, int count, const QVector3D &colour,
                   GLenum primitive, float alpha = 1.0f,
                   const QMatrix4x4 &model = QMatrix4x4());
    void drawRange(GLuint buffer, int first, int count, const QVector3D &colour,
                   GLenum primitive, float alpha, const QMatrix4x4 &model);
    QMatrix4x4 currentMvp(bool include_platform = false) const;
    QVector3D cameraForward() const;
    QVector3D cameraRight() const;
    float cameraDistance() const;
    float cameraDepthAt(const QVector3D &point) const;
    float unitsPerPixelAtDepth(float depth) const;
    float worldUnitsPerPixel() const;
    float panUnitsPerPixel(float depth) const;
    QPointF projectPoint(const QVector3D &point, const QMatrix4x4 &mvp) const;
    bool projectBounds(const QVector3D &minimum, const QVector3D &maximum,
                       const QMatrix4x4 &transform, const QMatrix4x4 &mvp,
                       QRectF &screen_bounds) const;
    bool unprojectToPlane(const QPointF &position, const QMatrix4x4 &inverse_mvp,
                          const QVector3D &center, const QVector3D &normal, QVector3D &point) const;
    bool screenRay(const QPointF &position, const QMatrix4x4 &mvp,
                   QVector3D &origin, QVector3D &direction) const;
    int pickGeometry(const QVector3D &origin, const QVector3D &direction, float &nearest) const;
    int pickModel(const QVector3D &origin, const QVector3D &direction, QVector3D *hit,
                  QVector3D *normal = nullptr) const;
    void pickRange(const Range &range, const QVector<float> &vertices,
                   const QVector3D &origin, const QVector3D &direction, float &nearest) const;
    QVector3D orbitPivot(const QPointF &position) const;
    int pickObject(const QPointF &position) const;
    std::vector<int> objectsInScreenRect(const QRectF &rect, bool crossing) const;

    QVector<float> m_model_cpu;
    QVector<float> m_motion_model_cpu;
    std::vector<QVector<float>> m_exact_models;
    std::vector<int> m_detail_sources;
    void updateDetailSources();
    void updateSourceTint(const std::vector<std::unique_ptr<SceneObject>> &objects);
    PunchHandler m_punch_handler;
    std::function<bool(int)> m_punch_eligible;
    PunchSettings m_punch_settings;
    std::optional<SupportSurfaceHit> m_punch_preview;
    SupportEditHandler m_support_edit_handler;
    SupportSelectionHandler m_support_selection_handler;
    quint64 m_support_edit_id = 0;
    QVector<QVector3D> m_support_edit_contacts;
    QSet<int> m_support_edit_selected;
    int m_support_edit_radius = 6;
    float m_support_edit_lift = 0.0f;
    int m_hovered_object = -1;
    std::vector<PreparedPartRange> m_prepared_parts;
    QVector<float> m_sliced_model_cpu;
    QVector<float> m_support_cpu;
    QVector<float> m_sliced_support_cpu;
    QVector<float> m_artwork_cpu;
    QVector<float> m_platform_cpu;
    QVector<float> m_gizmo_cpu;
    QVector<float> m_slice_cpu;
    QVector<float> m_slice_fill_cpu;
    std::vector<Range> m_model_ranges;
    std::vector<Range> m_support_ranges;
    QSet<quint64> m_hidden_live_supports;
    std::vector<Range> m_artwork_ranges;
    std::vector<ClipboardRanges> m_clipboard_ranges;
    std::unordered_map<quint64, PackedInstance> m_packed_instances;
    quint64 m_support_generation = 0;
    std::vector<TriangleBlock> m_model_pick_blocks;
    std::vector<DrawSpan> m_slice_fill_ranges;
    std::vector<PickBounds> m_pick_bounds;
    QVector<LayerData> m_layers;
    QVector3D m_build_volume{M7_BUILD_X, M7_BUILD_Y, M7_BUILD_Z};
    QVector3D m_minimum{-1.0f, -1.0f, 0.0f};
    QVector3D m_maximum{1.0f, 1.0f, 1.0f};
    QVector3D m_gizmo_center;
    QVector3D m_gizmo_position;
    float m_gizmo_radius = 0.0f;
    QOpenGLShaderProgram m_program;
    std::unique_ptr<QOpenGLShaderProgram> m_front_program;
    GLuint m_front_texture = 0;
    std::unique_ptr<ViewContours> m_contours;
    QOpenGLVertexArrayObject m_vao;
    QOpenGLBuffer m_model_vbo{QOpenGLBuffer::VertexBuffer};
    QOpenGLBuffer m_motion_model_vbo{QOpenGLBuffer::VertexBuffer};
    GLuint m_bound_buffer = 0;
    std::unique_ptr<DetailUploader> m_detail_uploader;
    std::vector<DetailModel> m_detail_models;
    std::unordered_map<const float *, LiveSupportBuffer> m_live_support_buffers;
    quint64 m_model_generation = 0;
    quint64 m_detail_generation = 0;
    quint64 m_detail_frame = 0;
    bool m_detail_request_pending = false;
    int m_model_uniform = -1;
    int m_normal_uniform = -1;
    int m_colour_uniform = -1;
    int m_alpha_uniform = -1;
    QOpenGLBuffer m_support_vbo{QOpenGLBuffer::VertexBuffer};
    QOpenGLBuffer m_artwork_vbo{QOpenGLBuffer::VertexBuffer};
    QOpenGLBuffer m_platform_vbo{QOpenGLBuffer::VertexBuffer};
    QOpenGLBuffer m_gizmo_vbo{QOpenGLBuffer::VertexBuffer};
    QOpenGLBuffer m_slice_vbo{QOpenGLBuffer::VertexBuffer};
    QOpenGLBuffer m_slice_fill_vbo{QOpenGLBuffer::VertexBuffer};
    QPointF m_last_mouse;
    QTimer m_camera_idle;
    QVariantAnimation m_view_animation;
    AxonometricTransition m_view_transition;
    std::optional<QVector3D> m_view_anchor;
    QTimer m_detail_upload_timer;
    QPointF m_press_mouse;
    QPointF m_gizmo_screen_center;
    QVector3D m_camera_target;
    std::optional<QVector3D> m_orbit_pivot;
    std::optional<QVector3D> m_zoom_pivot;
    std::optional<float> m_pan_depth;
    QPointF m_zoom_pivot_mouse;
    DisplayStyle m_display_style = DisplayStyle::Shaded;
    bool m_perspective = true;
    bool m_section_view = false;
    bool m_section_initialized = false;
    bool m_section_handles = false;
    bool m_cube_pressed = false;
    QVector3D m_section_origin;
    QVector3D m_section_normal{0, 0, -1};
    std::optional<SectionDrag> m_section_drag;
    float m_yaw = -35.0f;
    float m_pitch = 32.0f;
    float m_zoom = 1.0f;
    float m_camera_radius = 130.0f;
    float m_grid_snap_step = 1.0f;
    float m_model_overlay_opacity = 0.22f;
    float m_support_overlay_opacity = 0.22f;
    bool m_grid_snap_enabled = true;
    bool m_slice_overlay = false;
    bool m_box_selecting = false;
    bool m_zoom_box_enabled = false;
    bool m_zoom_box_dragging = false;
    bool m_dragging_object = false;
    bool m_drag_unproject_valid = false;
    bool m_drag_screen_rotation = false;
    bool m_rotation_z_only = false;
    bool m_moved = false;
    bool m_pick_on_rotate_click = false;
    int m_layer = 0;
    int m_slice_fill_quad_first = 0;
    QRectF m_selection_rect;
    Qt::KeyboardModifiers m_selection_modifiers{};
    QMatrix4x4 m_drag_inverse_mvp;
    QVector3D m_drag_plane_point;
    QVector3D m_drag_start_world;
    QVector3D m_drag_emitted_move;
    QVector3D m_drag_rotation_axis{0.0f, 0.0f, 1.0f};
    std::optional<AxisDrag> m_object_axis_drag;
    float m_drag_gizmo_radius = 0.0f;
    std::optional<GizmoHit> m_hovered_handle;
    GizmoAxes m_painted_gizmo;
    bool m_painted_section_gizmo = false;
    float m_drag_last_angle = 0.0f;
    float m_drag_angle_total = 0.0f;
    float m_drag_scale = 1.0f;
    float m_drag_scale_reference = 32.0f;
    QPointF m_drag_scale_direction;
    float m_minimum_scale_factor = 0.05f;
    float m_maximum_scale_factor = 8.0f;
    float m_drag_minimum_scale = 0.05f;
    float m_drag_maximum_scale = 8.0f;
    GizmoMode m_drag_mode = GizmoMode::Move;
    GizmoMode m_gizmo_mode = GizmoMode::Move;
    SelectionHandler m_selection_handler;
    BoxSelectionHandler m_box_selection_handler;
    TransformHandler m_transform_handler;
    TransformFinishedHandler m_transform_finished_handler;
};
