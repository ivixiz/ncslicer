#include "print_view.hpp"

#include <QCoreApplication>
#include <QMatrix4x4>
#include <QDebug>
#include <QElapsedTimer>
#include <QMessageBox>
#include <QMouseEvent>
#include <QOffscreenSurface>
#include <QOpenGLContext>
#include <QPainter>
#include <QLineF>
#include <QThread>
#include <QtMath>
#include <QVector4D>
#include <QWheelEvent>

#include <algorithm>
#include <array>
#include <cmath>
#include <condition_variable>
#include <limits>
#include <mutex>
#include <optional>
#include <utility>

namespace {
constexpr int detail_vertex_budget = 6'000'000;
constexpr int vertex_stride = 6 * sizeof(float);
constexpr float camera_distance_scale = 3.5f;
constexpr float minimum_zoom_distance_mm = 0.2f;
constexpr int wheel_settle_ms = 280;

float planeSpan(const QVector3D &normal, const QVector3D &half_size) {
    return std::abs(normal.x()) * half_size.x() + std::abs(normal.y()) * half_size.y()
           + std::abs(normal.z()) * half_size.z();
}

// Homogeneous side planes work even for a box that crosses the eye plane,
// where dividing the eight projected corners by w is not reliable.
bool inViewCone(const QMatrix4x4 &clip, const QVector3D &minimum, const QVector3D &maximum) {
    const QVector3D midpoint = (minimum + maximum) * 0.5f;
    const QVector3D half_size = (maximum - minimum) * 0.5f;
    for (int axis = 0; axis < 2; ++axis) {
        for (float side : {-1.0f, 1.0f}) {
            const QVector3D normal(clip(3, 0) + side * clip(axis, 0),
                                   clip(3, 1) + side * clip(axis, 1),
                                   clip(3, 2) + side * clip(axis, 2));
            const float distance = QVector3D::dotProduct(normal, midpoint)
                                   + clip(3, 3) + side * clip(axis, 3);
            if (distance + planeSpan(normal, half_size) < -0.001f)
                return false;
        }
    }
    return true;
}
}

// The widget's context stays on the GUI thread. A second context in its
// share group uploads one mesh at a time and publishes only finished buffers.
class PrintView::DetailUploader final : public QThread {
public:
    enum class Status { Starting, Idle, Busy, Unavailable };

    struct Job {
        int index;
        quint64 generation;
        QVector<float> vertices;
    };
    struct Result {
        int index;
        quint64 generation;
        GLuint buffer;
        int count;
    };

    DetailUploader(PrintView *view, QOpenGLContext *share)
        : m_view(view), m_share(share), m_surface(share->screen()) {
        m_surface.setFormat(share->format());
        if (QOpenGLContext::supportsThreadedOpenGL()) {
            m_surface.create();
            if (m_surface.isValid()) {
                m_format = m_surface.format();
                start();
                return;
            }
        }
        m_status = Status::Unavailable;
    }

    ~DetailUploader() override {
        {
            std::lock_guard lock(m_mutex);
            m_stopping = true;
        }
        m_changed.notify_one();
        wait();
    }

    Status status() {
        std::lock_guard lock(m_mutex);
        return m_status;
    }

    void submit(Job job) {
        {
            std::lock_guard lock(m_mutex);
            if (m_status != Status::Idle || m_stopping)
                return;
            m_status = Status::Busy;
            m_job.emplace(std::move(job));
        }
        m_changed.notify_one();
    }

    std::optional<Result> takeResult() {
        std::lock_guard lock(m_mutex);
        if (!m_result)
            return std::nullopt;
        m_status = Status::Idle;
        return std::exchange(m_result, std::nullopt);
    }

protected:
    void run() override {
        QOpenGLContext context;
        context.setFormat(m_format);
        context.setShareContext(m_share);
        if (!context.create() || !QOpenGLContext::areSharing(&context, m_share) ||
            !context.makeCurrent(&m_surface)) {
            std::lock_guard lock(m_mutex);
            m_status = Status::Unavailable;
            QMetaObject::invokeMethod(m_view, "update", Qt::QueuedConnection);
            return;
        }
        auto *gl = context.functions();
        std::unique_lock lock(m_mutex);
        m_status = Status::Idle;
        QMetaObject::invokeMethod(m_view, "update", Qt::QueuedConnection);
        while (true) {
            m_changed.wait(lock, [this] { return m_stopping || m_job.has_value(); });
            if (m_stopping)
                break;
            Job job = std::move(*m_job);
            m_job.reset();
            lock.unlock();
            GLuint buffer = 0;
            gl->glGenBuffers(1, &buffer);
            gl->glBindBuffer(GL_ARRAY_BUFFER, buffer);
            gl->glBufferData(GL_ARRAY_BUFFER, job.vertices.size() * sizeof(float),
                             job.vertices.constData(), GL_STATIC_DRAW);
            gl->glBindBuffer(GL_ARRAY_BUFFER, 0);
            if (gl->glGetError() != GL_NO_ERROR) {
                gl->glDeleteBuffers(1, &buffer);
                buffer = 0;
            }
            // Completion is waited for here, so the widget never waits for an
            // upload fence and the first draw can safely use the shared buffer.
            gl->glFinish();
            lock.lock();
            m_result = Result{job.index, job.generation, buffer, int(job.vertices.size() / 6)};
            QMetaObject::invokeMethod(m_view, "update", Qt::QueuedConnection);
        }
        if (m_result && m_result->buffer)
            gl->glDeleteBuffers(1, &m_result->buffer);
        context.doneCurrent();
    }

private:
    PrintView *m_view;
    QOpenGLContext *m_share;
    QOffscreenSurface m_surface;
    QSurfaceFormat m_format;
    std::mutex m_mutex;
    std::condition_variable m_changed;
    std::optional<Job> m_job;
    std::optional<Result> m_result;
    Status m_status = Status::Starting;
    bool m_stopping = false;
};

PrintView::PrintView(QWidget *parent) : QOpenGLWidget(parent) {
    setMinimumSize(640, 520);
    setFocusPolicy(Qt::StrongFocus);
    m_camera_idle.setSingleShot(true);
    m_camera_idle.setInterval(camera_settle_ms);
    connect(&m_camera_idle, &QTimer::timeout, this, &PrintView::cameraSettled);
    m_detail_upload_timer.setSingleShot(true);
    m_detail_upload_timer.setInterval(16);
    connect(&m_detail_upload_timer, &QTimer::timeout, this, [this] { update(); });
    resetCamera();
}

PrintView::~PrintView() {
    if (!context())
        return;
    disconnect(context(), &QOpenGLContext::aboutToBeDestroyed,
               this, &PrintView::releaseDetailContext);
    makeCurrent();
    m_detail_uploader.reset();
    clearDetailModels();
    m_model_vbo.destroy();
    m_motion_model_vbo.destroy();
    m_support_vbo.destroy();
    m_artwork_vbo.destroy();
    m_platform_vbo.destroy();
    m_gizmo_vbo.destroy();
    m_slice_vbo.destroy();
    m_slice_fill_vbo.destroy();
    m_vao.destroy();
    doneCurrent();
}

int PrintView::layerCount() const { return m_layers.size(); }

float PrintView::layerZ(int index) const {
    return index >= 0 && index < m_layers.size() ? m_layers[index].z : 0.0f;
}

void PrintView::setSliceOverlay(bool enabled) {
    m_slice_overlay = enabled && !m_layers.isEmpty();
    update();
}

void PrintView::setLayer(int index) {
    m_layer = std::clamp(index, 0, std::max(0, layerCount() - 1));
    makeSliceOverlay();
    uploadSliceIfReady();
    update();
}

void PrintView::setBuildVolume(const QVector3D &volume) {
    m_zoom_pivot.reset();
    m_build_volume = volume;
    makePlatform();
    makeGizmo();
    uploadIfReady();
    update();
}

void PrintView::setGridSnapEnabled(bool enabled) { m_grid_snap_enabled = enabled; }

void PrintView::setGridSnapStep(float step_mm) {
    m_grid_snap_step = std::max(0.001f, step_mm);
}

void PrintView::setModelOpacity(int percent) {
    m_model_overlay_opacity = std::clamp(percent, 0, 100) / 100.0f;
    update();
}

void PrintView::setSupportOpacity(int percent) {
    m_support_overlay_opacity = std::clamp(percent, 0, 100) / 100.0f;
    update();
}

void PrintView::setLayers(const QVector<LayerData> &layers) {
    m_layers = layers;
    m_layer = std::clamp(m_layer, 0, std::max(0, layerCount() - 1));
    if (m_layers.isEmpty())
        m_slice_overlay = false;
    makeSliceOverlay();
    uploadSliceIfReady();
    update();
}

void PrintView::setSlicedModel(const QVector<float> &vertices) {
    if (vertices.isEmpty() && m_sliced_model_cpu.isEmpty()) return;
    // The prepared ACV model has the exact Rust-side transform, healing and
    // automatic platform lift used by both the layer stream and the PWSZ.
    // Store it as a replaceable tail without rebuilding editable object data.
    const bool prepared_model_selected =
        std::any_of(m_model_ranges.begin(), m_model_ranges.end(), [](const Range &range) {
            return range.object_index >= 0 && range.selected;
        });
    while (!m_model_ranges.empty() && m_model_ranges.back().object_index < 0) {
        m_model_cpu.resize(m_model_ranges.back().first * 6);
        m_model_ranges.pop_back();
    }
    m_sliced_model_cpu = vertices;
    appendPreparedGeometry(m_model_ranges, m_model_cpu, m_sliced_model_cpu, prepared_model_selected);
    if (isValid()) {
        makeCurrent();
        uploadBuffer(m_model_vbo, m_model_cpu);
        doneCurrent();
    }
    update();
}

void PrintView::setSlicedSupports(const QVector<float> &vertices) {
    if (vertices.isEmpty() && m_sliced_support_cpu.isEmpty()) return;
    // The post-slice support mesh is a separate tail span. Remove/replace only
    // that span instead of forcing setObjects() to recopy and re-upload a very
    // large model whenever a support setting invalidates the prepared job.
    while (!m_support_ranges.empty() && m_support_ranges.back().object_index < 0) {
        m_support_cpu.resize(m_support_ranges.back().first * 6);
        m_support_ranges.pop_back();
    }
    m_sliced_support_cpu = vertices;
    appendPreparedGeometry(m_support_ranges, m_support_cpu, m_sliced_support_cpu);
    if (isValid()) {
        makeCurrent();
        uploadBuffer(m_support_vbo, m_support_cpu);
        doneCurrent();
    }
    update();
}

void PrintView::setGizmoMode(GizmoMode mode) {
    m_gizmo_mode = mode;
    update();
}

void PrintView::setLiveSupports(const std::vector<std::unique_ptr<SceneObject>> &objects) {
    m_support_cpu.clear();
    m_support_ranges.clear();
    for (int i = 0; i < int(objects.size()); ++i) {
        const auto &object = *objects[i];
        if (!object.visible) continue;
        const auto &vertices = object.isModel() ? object.live_supports : object.visual.support_vertices;
        m_support_ranges.push_back({int(m_support_cpu.size()/6), int(vertices.size()/6), i,
            object.selected, object.isModel() ? object.liveSupportTransform() : object.display_transform,
            !object.isModel() || object.live_valid, object.isModel()});
        setRangeBounds(m_support_ranges.back(), vertices.constData());
        m_support_cpu += vertices;
    }
    appendPreparedGeometry(m_support_ranges, m_support_cpu, m_sliced_support_cpu);
    if (isValid()) {
        makeCurrent();
        uploadBuffer(m_support_vbo, m_support_cpu);
        doneCurrent();
    }
    updateObjectTransforms(objects);
}

void PrintView::setRotationZOnly(bool enabled) { m_rotation_z_only = enabled; }

void PrintView::setMinimumSelectedScale(float scale) {
    m_minimum_selected_scale = std::max(1, int(std::lround(scale)));
}

void PrintView::setSelectionHandler(SelectionHandler handler) {
    m_selection_handler = std::move(handler);
}

void PrintView::setBoxSelectionHandler(BoxSelectionHandler handler) {
    m_box_selection_handler = std::move(handler);
}

void PrintView::setTransformHandler(TransformHandler handler) {
    m_transform_handler = std::move(handler);
}

void PrintView::setTransformFinishedHandler(TransformFinishedHandler handler) {
    m_transform_finished_handler = std::move(handler);
}

void PrintView::appendLineVertex(QVector<float> &target, const QVector3D &point) {
    target << point.x() << point.y() << point.z() << 0.0f << 0.0f << 1.0f;
}

void PrintView::appendLine(QVector<float> &target, const QVector3D &first,
                           const QVector3D &second) {
    appendLineVertex(target, first);
    appendLineVertex(target, second);
}

void PrintView::setObjects(const std::vector<std::unique_ptr<SceneObject>> &objects) {
    m_zoom_pivot.reset();
    m_model_cpu.clear();
    m_motion_model_cpu.clear();
    m_exact_models.assign(objects.size(), {});
    ++m_model_generation;
    m_support_cpu.clear();
    m_artwork_cpu.clear();
    m_model_ranges.clear();
    m_support_ranges.clear();
    m_artwork_ranges.clear();
    m_model_pick_blocks.clear();
    m_pick_bounds.assign(objects.size(), {});
    bool has_bounds = false;
    bool prepared_model_selected = false;
    QVector3D selected_minimum;
    QVector3D selected_maximum;
    bool has_selected_bounds = false;
    for (int index = 0; index < static_cast<int>(objects.size()); ++index) {
        const SceneObject &object = *objects[index];
        if (!object.visible)
            continue;
        prepared_model_selected =
            prepared_model_selected || (object.isModel() && object.selected);
        SceneData scene = object.visual; // QVector storage is implicitly shared.
        scene.minimum = object.displayedMinimum();
        scene.maximum = object.displayedMaximum();
        const auto &preview = scene.model_preview_vertices.isEmpty() ? scene.model_vertices
                                                                      : scene.model_preview_vertices;
        Range model_range{int(m_model_cpu.size() / 6), int(preview.size() / 6),
                          index, object.selected, object.modelDisplayTransform()};
        m_model_cpu += preview;
        if (!scene.model_motion_vertices.isEmpty()) {
            model_range.motion_first = m_motion_model_cpu.size() / 6;
            model_range.motion_count = scene.model_motion_vertices.size() / 6;
            m_motion_model_cpu += scene.model_motion_vertices;
        }
        m_exact_models[index] = scene.model_vertices;
        m_model_ranges.push_back(model_range);
        // Keep a small, immutable broad-phase index for selection. A single
        // imported STL may contain millions of triangles; projecting every one
        // on each box-selection release made the GUI appear frozen. Contiguous
        // blocks retain exact final triangle tests while cheaply rejecting the
        // overwhelming majority of the mesh.
        for (const ModelBoundsBlock &block : scene.model_bounds_blocks)
            m_model_pick_blocks.push_back({block.first, block.count,
                                           index, block.minimum, block.maximum,
                                           object.modelDisplayTransform()});
        const auto &support_vertices = object.isModel() ? object.live_supports : scene.support_vertices;
        Range support_range{int(m_support_cpu.size() / 6), int(support_vertices.size() / 6),
                            index, object.selected, object.isModel() ? object.liveSupportTransform() : object.display_transform,
                            !object.isModel() || object.live_valid, object.isModel()};
        setRangeBounds(support_range, support_vertices.constData());
        m_support_cpu += support_vertices;
        m_support_ranges.push_back(support_range);

        const int artwork_first = m_artwork_cpu.size() / 6;
        if (object.isArtwork()) {
            for (const LayerData &layer : scene.layers) {
                for (const QVector<QVector2D> &contour : layer.contours) {
                    if (contour.size() < 2)
                        continue;
                    for (qsizetype point = 0; point < contour.size(); ++point) {
                        const QVector2D first = contour[point];
                        const QVector2D second = contour[(point + 1) % contour.size()];
                        appendLine(m_artwork_cpu, QVector3D(first.x(), first.y(), layer.z),
                                   QVector3D(second.x(), second.y(), layer.z));
                    }
                }
            }
        }
        m_artwork_ranges.push_back(
            {artwork_first, int(m_artwork_cpu.size() / 6) - artwork_first, index,
             object.selected, object.display_transform});

        const bool object_has_bounds = !scene.model_vertices.isEmpty() ||
                                       !scene.support_vertices.isEmpty() ||
                                       !scene.layers.isEmpty();
        if (!object_has_bounds)
            continue;
        m_pick_bounds[index] = {scene.minimum, scene.maximum, true, object.selected};
        if (!has_bounds) {
            m_minimum = scene.minimum;
            m_maximum = scene.maximum;
            has_bounds = true;
        } else {
            m_minimum.setX(std::min(m_minimum.x(), scene.minimum.x()));
            m_minimum.setY(std::min(m_minimum.y(), scene.minimum.y()));
            m_minimum.setZ(std::min(m_minimum.z(), scene.minimum.z()));
            m_maximum.setX(std::max(m_maximum.x(), scene.maximum.x()));
            m_maximum.setY(std::max(m_maximum.y(), scene.maximum.y()));
            m_maximum.setZ(std::max(m_maximum.z(), scene.maximum.z()));
        }
        if (object.selected) {
            if (!has_selected_bounds) {
                selected_minimum = scene.minimum;
                selected_maximum = scene.maximum;
                has_selected_bounds = true;
            } else {
                selected_minimum.setX(std::min(selected_minimum.x(), scene.minimum.x()));
                selected_minimum.setY(std::min(selected_minimum.y(), scene.minimum.y()));
                selected_minimum.setZ(std::min(selected_minimum.z(), scene.minimum.z()));
                selected_maximum.setX(std::max(selected_maximum.x(), scene.maximum.x()));
                selected_maximum.setY(std::max(selected_maximum.y(), scene.maximum.y()));
                selected_maximum.setZ(std::max(selected_maximum.z(), scene.maximum.z()));
            }
        }
    }
    appendPreparedGeometry(m_model_ranges, m_model_cpu, m_sliced_model_cpu, prepared_model_selected);
    appendPreparedGeometry(m_support_ranges, m_support_cpu, m_sliced_support_cpu);
    if (!has_bounds) {
        m_minimum = QVector3D(-1.0f, -1.0f, 0.0f);
        m_maximum = QVector3D(1.0f, 1.0f, 1.0f);
    }
    m_gizmo_center = has_selected_bounds ? (selected_minimum + selected_maximum) * 0.5f
                                          : QVector3D();
    makeGizmo();
    uploadIfReady();
    update();
}

void PrintView::updateObjectTransforms(
    const std::vector<std::unique_ptr<SceneObject>> &objects) {
    m_zoom_pivot.reset();
    const auto update_ranges = [&](std::vector<Range> &ranges) {
        for (Range &range : ranges) {
            if (range.object_index < 0 || range.object_index >= static_cast<int>(objects.size()))
                continue;
            const SceneObject &object = *objects[range.object_index];
            range.selected = object.selected;
            range.transform = range.live ? object.liveSupportTransform() :
                (&ranges == &m_model_ranges ? object.modelDisplayTransform() : object.display_transform);
            range.visible = object.visible && (!range.live || object.live_valid);
        }
    };
    update_ranges(m_model_ranges);
    update_ranges(m_support_ranges);
    update_ranges(m_artwork_ranges);
    const bool prepared_model_selected =
        std::any_of(objects.begin(), objects.end(), [](const auto &object) {
            return object->visible && object->isModel() && object->selected;
        });
    for (Range &range : m_model_ranges)
        if (range.object_index < 0)
            range.selected = prepared_model_selected;
    for (TriangleBlock &block : m_model_pick_blocks) {
        if (block.object_index >= 0 &&
            block.object_index < static_cast<int>(objects.size()))
            block.transform = objects[block.object_index]->modelDisplayTransform();
    }

    m_pick_bounds.assign(objects.size(), {});
    bool has_bounds = false;
    bool has_selected_bounds = false;
    QVector3D selected_minimum;
    QVector3D selected_maximum;
    for (int index = 0; index < static_cast<int>(objects.size()); ++index) {
        const SceneObject &object = *objects[index];
        if (!object.visible)
            continue;
        SceneData scene = object.visual;
        scene.minimum = object.displayedMinimum();
        scene.maximum = object.displayedMaximum();
        const bool object_has_bounds = !scene.model_vertices.isEmpty() ||
                                       !scene.support_vertices.isEmpty() ||
                                       !scene.layers.isEmpty();
        if (!object_has_bounds)
            continue;
        m_pick_bounds[index] = {scene.minimum, scene.maximum, true, object.selected};
        if (!has_bounds) {
            m_minimum = scene.minimum;
            m_maximum = scene.maximum;
            has_bounds = true;
        } else {
            m_minimum.setX(std::min(m_minimum.x(), scene.minimum.x()));
            m_minimum.setY(std::min(m_minimum.y(), scene.minimum.y()));
            m_minimum.setZ(std::min(m_minimum.z(), scene.minimum.z()));
            m_maximum.setX(std::max(m_maximum.x(), scene.maximum.x()));
            m_maximum.setY(std::max(m_maximum.y(), scene.maximum.y()));
            m_maximum.setZ(std::max(m_maximum.z(), scene.maximum.z()));
        }
        if (!object.selected)
            continue;
        if (!has_selected_bounds) {
            selected_minimum = scene.minimum;
            selected_maximum = scene.maximum;
            has_selected_bounds = true;
        } else {
            selected_minimum.setX(std::min(selected_minimum.x(), scene.minimum.x()));
            selected_minimum.setY(std::min(selected_minimum.y(), scene.minimum.y()));
            selected_minimum.setZ(std::min(selected_minimum.z(), scene.minimum.z()));
            selected_maximum.setX(std::max(selected_maximum.x(), scene.maximum.x()));
            selected_maximum.setY(std::max(selected_maximum.y(), scene.maximum.y()));
            selected_maximum.setZ(std::max(selected_maximum.z(), scene.maximum.z()));
        }
    }
    if (!has_bounds) {
        m_minimum = QVector3D(-1.0f, -1.0f, 0.0f);
        m_maximum = QVector3D(1.0f, 1.0f, 1.0f);
    }
    m_gizmo_center = has_selected_bounds ? (selected_minimum + selected_maximum) * 0.5f
                                          : QVector3D();
    makeGizmo();
    if (isValid()) {
        makeCurrent();
        uploadBuffer(m_gizmo_vbo, m_gizmo_cpu);
        doneCurrent();
    }
    update();
}

void PrintView::resetCamera() {
    const float plate_radius = std::max(m_build_volume.x(), m_build_volume.y()) * 0.58f;
    const float model_radius = std::max(1.0f, (m_maximum - m_minimum).length() * 0.55f);
    m_camera_radius = std::max(plate_radius, model_radius);
    m_camera_target = {0.0f, 0.0f, std::max(0.0f, (m_minimum.z() + m_maximum.z()) * 0.5f)};
    m_yaw = -35.0f;
    m_pitch = 32.0f;
    m_zoom = 1.0f;
    m_orbit_pivot.reset();
    m_zoom_pivot.reset();
    m_pan_depth.reset();
    update();
}

void PrintView::focusCamera(const QVector3D &target, float distance) {
    m_camera_target = target;
    m_zoom = m_camera_radius * camera_distance_scale / std::max(distance, minimum_zoom_distance_mm);
    m_orbit_pivot.reset();
    m_zoom_pivot.reset();
    m_pan_depth.reset();
    cameraMoved();
}

void PrintView::zoomToFit() {
    QVector3D minimum, maximum;
    bool selected = false;
    for (const auto &bounds : m_pick_bounds) {
        if (!bounds.valid || !bounds.selected)
            continue;
        if (!selected) {
            minimum = bounds.minimum;
            maximum = bounds.maximum;
            selected = true;
        } else {
            for (int axis = 0; axis < 3; ++axis) {
                minimum[axis] = std::min(minimum[axis], bounds.minimum[axis]);
                maximum[axis] = std::max(maximum[axis], bounds.maximum[axis]);
            }
        }
    }
    if (!selected) {
        maximum = {m_build_volume.x() * 0.5f, m_build_volume.y() * 0.5f, m_build_volume.z()};
        minimum = {-maximum.x(), -maximum.y(), 0.0f};
    }
    const auto target = (minimum + maximum) * 0.5f;
    const auto forward = cameraForward();
    const auto right = cameraRight();
    const auto up = QVector3D::crossProduct(right, forward);
    const float vertical = std::tan(qDegreesToRadians(35.0f) * 0.5f) * 0.9f;
    const float horizontal = vertical * float(std::max(1, width())) / std::max(1, height());
    float distance = minimum_zoom_distance_mm;
    const auto dot = QVector3D::dotProduct;
    for (int corner = 0; corner < 8; ++corner) {
        const QVector3D offset = QVector3D(corner & 1 ? maximum.x() : minimum.x(),
                                          corner & 2 ? maximum.y() : minimum.y(),
                                          corner & 4 ? maximum.z() : minimum.z()) - target;
        const float required = std::max({std::abs(dot(offset, right)) / horizontal,
                                         std::abs(dot(offset, up)) / vertical,
                                         minimum_zoom_distance_mm});
        distance = std::max(distance, required - dot(offset, forward));
    }
    focusCamera(target, distance);
}

void PrintView::setZoomBoxEnabled(bool enabled) {
    m_zoom_box_enabled = enabled;
    m_zoom_box_dragging = false;
    if (enabled)
        setCursor(Qt::CrossCursor);
    else
        unsetCursor();
    update();
}

void PrintView::zoomToRectangle(const QRectF &rectangle) {
    const auto area = rectangle.normalized().intersected(QRectF(rect()));
    if (area.width() < 5.0 || area.height() < 5.0)
        return;
    const auto target = orbitPivot(area.center());
    const double fraction = std::max(area.width() / width(), area.height() / height());
    focusCamera(target, float(cameraDepthAt(target) * fraction * 1.04));
}

void PrintView::initializeGL() {
    initializeOpenGLFunctions();
    glEnable(GL_DEPTH_TEST);
    glEnable(GL_MULTISAMPLE);
    static const char *vertex_shader = R"(
        #version 330 core
        layout(location = 0) in vec3 position;
        layout(location = 1) in vec3 normal;
        uniform mat4 mvp;
        uniform mat4 model;
        uniform mat3 normal_matrix;
        out vec3 world_normal;
        void main() {
            gl_Position = mvp * model * vec4(position, 1.0);
            world_normal = normalize(normal_matrix * normal);
        }
    )";
    static const char *fragment_shader = R"(
        #version 330 core
        in vec3 world_normal;
        uniform vec3 base_colour;
        uniform float light_amount;
        uniform float alpha;
        out vec4 fragment;
        void main() {
            vec3 light = normalize(vec3(-0.35, -0.45, 1.0));
            float shaded = 0.35 + 0.65 * max(dot(normalize(world_normal), light), 0.0);
            fragment = vec4(base_colour * mix(1.0, shaded, light_amount), alpha);
        }
    )";
    if (!m_program.addShaderFromSourceCode(QOpenGLShader::Vertex, vertex_shader) ||
        !m_program.addShaderFromSourceCode(QOpenGLShader::Fragment, fragment_shader) ||
        !m_program.link()) {
        QMessageBox::critical(this, "OpenGL error", m_program.log());
        return;
    }
    m_vao.create();
    m_model_vbo.create();
    m_motion_model_vbo.create();
    m_detail_uploader = std::make_unique<DetailUploader>(this, context());
    connect(context(), &QOpenGLContext::aboutToBeDestroyed,
            this, &PrintView::releaseDetailContext, Qt::DirectConnection);
    m_support_vbo.create();
    m_artwork_vbo.create();
    m_platform_vbo.create();
    m_gizmo_vbo.create();
    m_slice_vbo.create();
    m_slice_fill_vbo.create();
    m_model_uniform = m_program.uniformLocation("model");
    m_normal_uniform = m_program.uniformLocation("normal_matrix");
    m_colour_uniform = m_program.uniformLocation("base_colour");
    m_alpha_uniform = m_program.uniformLocation("alpha");
    makePlatform();
    makeGizmo();
    uploadBuffers();
}

void PrintView::resizeGL(int width, int height) {
    m_zoom_pivot.reset();
    glViewport(0, 0, width, height);
}

QMatrix4x4 PrintView::currentMvp(bool include_platform) const {
    const QVector3D forward = cameraForward();
    const QVector3D up = QVector3D::crossProduct(cameraRight(), forward);
    const float distance = cameraDistance();
    const QVector3D eye = m_camera_target - forward * distance;
    QMatrix4x4 view;
    view.lookAt(eye, m_camera_target, up);
    const float aspect = float(width()) / std::max(1, height());
    QMatrix4x4 framing;
    framing.perspective(35.0f, aspect, 1.0f, 2.0f);
    const auto clip = framing * view;

    float nearest = std::numeric_limits<float>::infinity();
    float farthest = 0.0f;
    const auto include = [&](const QVector3D &minimum, const QVector3D &maximum,
                             const QMatrix4x4 &model = QMatrix4x4()) {
        if (!include_platform && !inViewCone(clip * model, minimum, maximum))
            return;
        const QMatrix4x4 model_view = view * model;
        const QVector3D normal(model_view(2, 0), model_view(2, 1), model_view(2, 2));
        const QVector3D half_size = (maximum - minimum) * 0.5f;
        const float depth = -QVector3D::dotProduct(normal, (maximum + minimum) * 0.5f)
                            - model_view(2, 3);
        const float span = planeSpan(normal, half_size);
        if (depth + span > 0.0f) {
            nearest = std::min(nearest, depth - span);
            farthest = std::max(farthest, depth + span);
        }
    };

    const bool prepared = !m_sliced_model_cpu.isEmpty();
    for (const Range &range : m_model_ranges) {
        if (!range.visible || range.count == 0 || ((range.object_index < 0) != prepared))
            continue;
        if (range.object_index < 0) {
            include(range.minimum, range.maximum, range.transform);
        } else {
            const auto &bounds = m_pick_bounds[range.object_index];
            if (bounds.valid)
                include(bounds.minimum, bounds.maximum);
        }
    }
    for (const Range &range : m_support_ranges)
        if (range.visible && range.count > 0 && !(range.live && (prepared || !m_sliced_support_cpu.isEmpty())))
            include(range.minimum, range.maximum, range.transform);

    if (include_platform || farthest == 0.0f) {
        const QVector3D half_bed(m_build_volume.x() * 0.5f, m_build_volume.y() * 0.5f, 0);
        include(-half_bed, half_bed + QVector3D(0, 0, m_build_volume.z()));
    }
    if (!m_gizmo_cpu.isEmpty()) {
        const float length = std::min(m_build_volume.x(), m_build_volume.y()) * 0.08f;
        include(m_gizmo_center, m_gizmo_center + QVector3D(length, length, length));
    }
    // Most models occupy only a small fraction of the camera's available
    // distance. Fit the depth interval to the actual scene instead of losing
    // depth precision on nearby surfaces to an almost fixed, tiny near plane.
    const float minimum_near = std::max(0.025f, distance * 0.002f);
    const float near_plane = std::isfinite(nearest) ? std::max(minimum_near, nearest * 0.95f)
                                                   : minimum_near;
    const float far_plane = std::max(near_plane + 1.0f, farthest * 1.05f);
    QMatrix4x4 projection;
    projection.perspective(35.0f, aspect, near_plane, far_plane);
    return projection * view;
}

QVector3D PrintView::cameraForward() const {
    const float yaw = qDegreesToRadians(m_yaw);
    const float pitch = qDegreesToRadians(m_pitch);
    return QVector3D(-std::sin(yaw) * std::cos(pitch),
                     std::cos(yaw) * std::cos(pitch), -std::sin(pitch));
}

float PrintView::unitsPerPixelAtDepth(float depth) const {
    return 2.0f * depth * std::tan(qDegreesToRadians(35.0f) * 0.5f) /
           std::max(1, height());
}

float PrintView::worldUnitsPerPixel() const { return unitsPerPixelAtDepth(cameraDistance()); }

QVector3D PrintView::cameraRight() const {
    const float yaw = qDegreesToRadians(m_yaw);
    return {std::cos(yaw), std::sin(yaw), 0.0f};
}

float PrintView::cameraDistance() const { return m_camera_radius * camera_distance_scale / m_zoom; }

float PrintView::cameraDepthAt(const QVector3D &point) const {
    return cameraDistance() + QVector3D::dotProduct(point - m_camera_target, cameraForward());
}

float PrintView::panUnitsPerPixel(float depth) const {
    // Base the drag on the grabbed surface, with the same close-up gain as zoom^-0.82.
    const float zoom = m_camera_radius * camera_distance_scale / depth;
    return unitsPerPixelAtDepth(depth) * std::pow(std::max(1.0f, zoom), 0.18f);
}

QPointF PrintView::projectPoint(const QVector3D &point, const QMatrix4x4 &mvp) const {
    const QVector4D clip = mvp * QVector4D(point, 1.0f);
    if (std::abs(clip.w()) < 1.0e-7f)
        return QPointF(width() * 0.5, height() * 0.5);
    const QVector3D ndc = clip.toVector3DAffine();
    return QPointF((ndc.x() * 0.5f + 0.5f) * width(),
                   (0.5f - ndc.y() * 0.5f) * height());
}

bool PrintView::projectBounds(const QVector3D &minimum, const QVector3D &maximum,
                              const QMatrix4x4 &transform, const QMatrix4x4 &mvp,
                              QRectF &screen_bounds) const {
    bool initialized = false;
    double left = 0.0;
    double right = 0.0;
    double top = 0.0;
    double bottom = 0.0;
    for (int mask = 0; mask < 8; ++mask) {
        const QVector3D local((mask & 1) ? maximum.x() : minimum.x(),
                              (mask & 2) ? maximum.y() : minimum.y(),
                              (mask & 4) ? maximum.z() : minimum.z());
        const QVector3D world = transform.map(local);
        const QVector4D clip = mvp * QVector4D(world, 1.0f);
        // A box crossing the eye/near plane cannot safely be culled using a
        // projected corner rectangle. Let the exact test handle this rare case.
        if (clip.w() <= 1.0e-7f)
            return false;
        const QPointF screen((clip.x() / clip.w() * 0.5f + 0.5f) * width(),
                             (0.5f - clip.y() / clip.w() * 0.5f) * height());
        if (!initialized) {
            left = right = screen.x();
            top = bottom = screen.y();
            initialized = true;
        } else {
            left = std::min(left, screen.x());
            right = std::max(right, screen.x());
            top = std::min(top, screen.y());
            bottom = std::max(bottom, screen.y());
        }
    }
    if (initialized)
        screen_bounds = QRectF(QPointF(left, top), QPointF(right, bottom));
    return initialized;
}

bool PrintView::unprojectToDragPlane(const QPointF &position, QVector3D &point) const {
    const float x = float(position.x() * 2.0 / std::max(1, width()) - 1.0);
    const float y = float(1.0 - position.y() * 2.0 / std::max(1, height()));
    QVector4D near_point = m_drag_inverse_mvp * QVector4D(x, y, -1.0f, 1.0f);
    QVector4D far_point = m_drag_inverse_mvp * QVector4D(x, y, 1.0f, 1.0f);
    if (std::abs(near_point.w()) < 1.0e-7f || std::abs(far_point.w()) < 1.0e-7f)
        return false;
    near_point /= near_point.w();
    far_point /= far_point.w();
    const QVector3D origin = near_point.toVector3D();
    const QVector3D direction = (far_point - near_point).toVector3D().normalized();
    const float denominator = QVector3D::dotProduct(direction, m_drag_plane_normal);
    if (std::abs(denominator) < 1.0e-6f)
        return false;
    const float distance = QVector3D::dotProduct(m_drag_plane_point - origin,
                                                  m_drag_plane_normal) /
                           denominator;
    point = origin + direction * distance;
    return std::isfinite(point.x()) && std::isfinite(point.y()) && std::isfinite(point.z());
}

bool PrintView::screenRay(const QPointF &position, const QMatrix4x4 &mvp, QVector3D &origin,
                          QVector3D &direction) const {
    bool invertible = false;
    const QMatrix4x4 inverse = mvp.inverted(&invertible);
    if (!invertible)
        return false;
    const float x = float(position.x() * 2.0 / std::max(1, width()) - 1.0);
    const float y = float(1.0 - position.y() * 2.0 / std::max(1, height()));
    QVector4D near_point = inverse * QVector4D(x, y, -1.0f, 1.0f);
    QVector4D far_point = inverse * QVector4D(x, y, 1.0f, 1.0f);
    if (std::abs(near_point.w()) < 1.0e-7f || std::abs(far_point.w()) < 1.0e-7f)
        return false;
    near_point /= near_point.w();
    far_point /= far_point.w();
    origin = near_point.toVector3D();
    direction = (far_point - near_point).toVector3D().normalized();
    return !direction.isNull();
}

bool PrintView::inspectingSupports() const {
    return m_slice_overlay || std::any_of(m_support_ranges.begin(), m_support_ranges.end(),
        [](const Range &range) { return range.live && range.visible && range.count > 0; });
}

std::vector<PrintView::ModelDraw> PrintView::modelDraws(const QMatrix4x4 &mvp, std::vector<int> &details) const {
    std::vector<ModelDraw> draws;
    draws.reserve(m_model_ranges.size());
    std::vector<std::pair<double, int>> candidates;
    const bool prepared = !m_sliced_model_cpu.isEmpty();
    const bool moving = m_camera_idle.isActive();
    const bool inspect_supports = inspectingSupports();
    const float motion_limit = moving && inspect_supports ? 180.0f : 115.0f;
    const QRectF viewport(-1.0, -1.0, width() + 2.0, height() + 2.0);
    details.clear();
    for (const auto &range : m_model_ranges) {
        if (!range.visible || ((range.object_index < 0) != prepared) ||
            (range.count == 0 && range.motion_count == 0))
            continue;
        float projected_size = std::numeric_limits<float>::infinity();
        if (range.object_index >= 0) {
            const auto &bounds = m_pick_bounds[range.object_index];
            QRectF screen;
            double visible_area = viewport.width() * viewport.height();
            if (bounds.valid && projectBounds(bounds.minimum, bounds.maximum, QMatrix4x4(), mvp, screen)) {
                if (!viewport.intersects(screen.adjusted(-0.5, -0.5, 0.5, 0.5)))
                    continue;
                projected_size = std::max(screen.width(), screen.height());
                const QRectF visible = viewport.intersected(screen);
                visible_area = visible.width() * visible.height();
            } else if (bounds.valid && !inViewCone(mvp, bounds.minimum, bounds.maximum)) {
                continue;
            }
            const auto exact_count = m_exact_models[range.object_index].size() / 6;
            if (!moving && projected_size > 180.0f && exact_count > range.count)
                candidates.emplace_back(visible_area, range.object_index);
        } else if (!inViewCone(mvp, range.minimum, range.maximum)) {
            continue;
        }
        const bool motion = range.motion_count > 0 && projected_size < motion_limit;
        draws.push_back({&range, motion ? range.motion_first : range.first,
                         motion ? range.motion_count : range.count, motion});
    }
    std::sort(candidates.begin(), candidates.end(), std::greater<>());
    // Spend a bounded amount of GPU memory on the close models that cover
    // the most screen area. A model half off-screen can't monopolize detail.
    // Transparent models take several geometry passes. Prefer originals for
    // the parts occupying the most screen area and use the intermediate
    // geometry for additional parts in the same close view.
    constexpr qsizetype transparent_detail_budget = 2'400'000;
    const bool translucent = m_model_overlay_opacity < 0.999f && inspect_supports;
    qsizetype budget = translucent ? transparent_detail_budget : detail_vertex_budget;
    for (const auto &[area, index] : candidates) {
        const auto vertices = m_exact_models[index].size() / 6;
        if (translucent && details.empty() && vertices > budget && vertices <= detail_vertex_budget) {
            details.push_back(index);
            break;
        }
        if (vertices <= budget) {
            details.push_back(index);
            budget -= vertices;
        }
    }
    return draws;
}

void PrintView::clearDetailModels() {
    for (auto &model : m_detail_models)
        if (model.buffer)
            glDeleteBuffers(1, &model.buffer);
    m_detail_models.clear();
}

void PrintView::releaseDetailContext() {
    makeCurrent();
    m_detail_uploader.reset();
    clearDetailModels();
    doneCurrent();
}

void PrintView::updateDetailModels(const std::vector<int> &details, std::vector<ModelDraw> &draws) {
    if (m_detail_generation != m_model_generation || m_detail_models.size() != m_exact_models.size()) {
        clearDetailModels();
        m_detail_models.resize(m_exact_models.size());
        m_detail_generation = m_model_generation;
    }
    if (!m_detail_uploader)
        return;
    if (const auto result = m_detail_uploader->takeResult()) {
        if (result->generation == m_detail_generation)
            m_detail_models[result->index] = {result->buffer, result->count, m_detail_frame, result->count};
        else if (result->buffer)
            glDeleteBuffers(1, &result->buffer);
    }
    if (details.empty())
        return;

    ++m_detail_frame;
    int next = -1;
    for (int index : details) {
        auto &model = m_detail_models[index];
        model.last_used = m_detail_frame;
        if ((model.count == 0 || model.uploaded < model.count) && next < 0)
            next = index;
    }
    for (auto &draw : draws) {
        if (draw.range->object_index < 0)
            continue;
        const auto &model = m_detail_models[draw.range->object_index];
        if (model.buffer && model.uploaded == model.count && model.last_used == m_detail_frame) {
            draw.first = 0;
            draw.count = model.count;
            draw.detail_buffer = model.buffer;
        }
    }
    if (next < 0 || m_detail_request_pending)
        return;
    const auto status = m_detail_uploader->status();
    const bool fallback = status == DetailUploader::Status::Unavailable;
    if (status != DetailUploader::Status::Idle && (!fallback || m_detail_upload_timer.isActive()))
        return;

    int occupied = 0;
    std::vector<DetailModel *> evictable;
    for (auto &model : m_detail_models) {
        if (!model.buffer)
            continue;
        occupied += model.count;
        if (model.last_used != m_detail_frame)
            evictable.push_back(&model);
    }
    const auto &vertices = m_exact_models[next];
    auto &target = m_detail_models[next];
    const int count = vertices.size() / 6;
    const int needed = target.buffer ? 0 : count;
    std::sort(evictable.begin(), evictable.end(), [](const auto *a, const auto *b) {
        return a->last_used < b->last_used;
    });
    for (auto *model : evictable) {
        if (occupied + needed <= detail_vertex_budget)
            break;
        glDeleteBuffers(1, &model->buffer);
        occupied -= model->count;
        *model = {};
    }
    if (!fallback) {
        m_detail_request_pending = true;
        // Let the settled preview frame finish before the driver's shared
        // context starts copying the first original mesh.
        QMetaObject::invokeMethod(this, [this, next, generation = m_detail_generation] {
            m_detail_request_pending = false;
            if (!m_detail_uploader || generation != m_model_generation || m_camera_idle.isActive())
                return;
            m_detail_uploader->submit({next, generation, m_exact_models[next]});
        }, Qt::QueuedConnection);
        return;
    }
    // A platform that cannot share a threaded context still keeps each upload
    // small. Keep showing the preview until every range of the VBO is populated.
    if (!target.buffer) {
        glGenBuffers(1, &target.buffer);
        glBindBuffer(GL_ARRAY_BUFFER, target.buffer);
        glBufferData(GL_ARRAY_BUFFER, count * vertex_stride, nullptr, GL_STATIC_DRAW);
        target.count = count;
    } else {
        glBindBuffer(GL_ARRAY_BUFFER, target.buffer);
    }
    constexpr int chunk_vertices = (1024 * 1024 / vertex_stride) / 3 * 3;
    const int uploaded = std::min(chunk_vertices, count - target.uploaded);
    glBufferSubData(GL_ARRAY_BUFFER, target.uploaded * vertex_stride, uploaded * vertex_stride,
                    vertices.constData() + target.uploaded * 6);
    glBindBuffer(GL_ARRAY_BUFFER, 0);
    target.uploaded += uploaded;
    if (glGetError() != GL_NO_ERROR) {
        glDeleteBuffers(1, &target.buffer);
        target = {0, count, m_detail_frame, count};
    }
    m_detail_upload_timer.start();
}

void PrintView::paintGL() {
    m_bound_buffer = 0;
    const qreal pixel_ratio = devicePixelRatioF();
    glViewport(0, 0, int(width() * pixel_ratio), int(height() * pixel_ratio));
    glColorMask(GL_TRUE, GL_TRUE, GL_TRUE, GL_TRUE);
    glDepthMask(GL_TRUE);
    glDepthFunc(GL_LESS);
    glStencilMask(0xff);
    glEnable(GL_DEPTH_TEST);
    glEnable(GL_MULTISAMPLE);
    glEnable(GL_CULL_FACE);
    glCullFace(GL_BACK);
    glFrontFace(GL_CCW);
    glDisable(GL_BLEND);
    glPolygonMode(GL_FRONT_AND_BACK, GL_FILL);
    glClearDepth(1.0);
    glClearColor(0.055f, 0.075f, 0.11f, 1.0f);
    glClear(GL_COLOR_BUFFER_BIT | GL_DEPTH_BUFFER_BIT | GL_STENCIL_BUFFER_BIT);
    if (!m_program.isLinked())
        return;

    const QMatrix4x4 mvp = currentMvp();
    std::vector<int> details;
    auto model_draws = modelDraws(mvp, details);
    updateDetailModels(details, model_draws);
    const bool use_prepared_supports = !m_sliced_support_cpu.isEmpty() || !m_sliced_model_cpu.isEmpty();
    const QRectF viewport(-1.0, -1.0, width() + 2.0, height() + 2.0);
    std::vector<const Range *> support_draws;
    support_draws.reserve(m_support_ranges.size());
    for (const Range &range : m_support_ranges) {
        if (!range.visible || range.count == 0 || (range.live && use_prepared_supports))
            continue;
        QRectF screen;
        const bool projected = projectBounds(range.minimum, range.maximum, range.transform, mvp, screen);
        if (projected ? viewport.intersects(screen.adjusted(-0.5, -0.5, 0.5, 0.5))
                      : inViewCone(mvp * range.transform, range.minimum, range.maximum))
            support_draws.push_back(&range);
    }

    m_program.bind();
    m_vao.bind();
    const auto guide_mvp = currentMvp(true);
    m_program.setUniformValue("mvp", guide_mvp);
    m_program.setUniformValue("normal_matrix", QMatrix3x3());
    m_program.setUniformValue("light_amount", 0.0f);
    m_program.setUniformValue("alpha", 1.0f);
    glDisable(GL_CULL_FACE);
    glLineWidth(1.25f);
    drawRange(m_platform_vbo, 0, m_platform_cpu.size() / 6,
              QVector3D(0.38f, 0.48f, 0.62f), GL_LINES);
    if (m_slice_overlay)
        glEnable(GL_BLEND);
    glBlendFunc(GL_SRC_ALPHA, GL_ONE_MINUS_SRC_ALPHA);
    glDepthMask(m_slice_overlay ? GL_FALSE : GL_TRUE);
    for (const Range &range : m_artwork_ranges) {
        if (!range.visible)
            continue;
        drawRange(m_artwork_vbo, range.first, range.count,
                  range.selected ? QVector3D(1.0f, 0.62f, 0.16f)
                                 : QVector3D(0.25f, 0.95f, 0.62f),
                  GL_LINES, m_slice_overlay ? 0.28f : 1.0f, range.transform);
    }
    m_program.setUniformValue("mvp", mvp);

    const bool inspect_supports = inspectingSupports();
    const float model_alpha = inspect_supports ? m_model_overlay_opacity : 1.0f;
    const float support_alpha = inspect_supports ? m_support_overlay_opacity : 1.0f;
    const QVector3D support_colour(0.12f, 0.42f, 0.95f);
    const QVector3D model_colour(0.18f, 0.76f, 0.73f);
    const QVector3D selected_colour(1.0f, 0.62f, 0.16f);
    constexpr GLuint support_is_front = 0x10;
    constexpr GLuint model_is_front = 0x20;

    // Classify the nearest solid for every sample before adding any colour.
    // A conventional "supports, then model" transparent pass lets the first
    // mesh write depth even at 1% opacity; a model behind it then disappears
    // completely. The upper stencil nibble records which mesh is actually in
    // front, allowing the two meshes to be blended back-to-front per pixel.
    const auto draw_mesh_ranges = [this, &model_draws, &support_draws](
                                      QOpenGLBuffer &buffer,
                                      const QVector3D &normal_colour,
                                      const QVector3D &selection_colour, float alpha,
                                      bool filter_prepared_model) {
        if (filter_prepared_model) {
            for (const ModelDraw &draw : model_draws) {
                const Range &range = *draw.range;
                const auto colour = range.selected ? selection_colour : normal_colour;
                if (draw.detail_buffer) {
                    drawRange(draw.detail_buffer, draw.first, draw.count,
                              colour, GL_TRIANGLES, alpha, range.transform);
                } else {
                    drawRange(draw.motion ? m_motion_model_vbo : buffer, draw.first, draw.count,
                              colour, GL_TRIANGLES, alpha, range.transform);
                }
            }
            return;
        }
        for (const Range *range : support_draws) {
            drawRange(buffer, range->first, range->count,
                      range->selected ? selection_colour : normal_colour,
                      GL_TRIANGLES, alpha, range->transform);
        }
    };

    const bool support_visible = support_alpha > 0.001f && !support_draws.empty();
    const bool model_visible = model_alpha > 0.001f && !model_draws.empty();
    const bool translucent = (model_visible && model_alpha < 0.999f) ||
                             (support_visible && support_alpha < 0.999f);
    if (!translucent) {
        // Opaque solids use the normal depth buffer and need only one draw.
        glDisable(GL_BLEND);
        glDepthMask(GL_TRUE);
        glClear(GL_DEPTH_BUFFER_BIT);
        m_program.setUniformValue("light_amount", 1.0f);
        if (model_visible)
            draw_mesh_ranges(m_model_vbo, model_colour, selected_colour, 1.0f, true);
        if (support_visible)
            draw_mesh_ranges(m_support_vbo, support_colour, selected_colour, 1.0f, false);
    } else {
        const auto classify = [&](QOpenGLBuffer &buffer, GLuint tag, bool filter_prepared_model) {
            glStencilFunc(GL_ALWAYS, GLint(tag), 0xff);
            glStencilOp(GL_KEEP, GL_KEEP, GL_REPLACE);
            draw_mesh_ranges(buffer, QVector3D(), QVector3D(), 1.0f,
                             filter_prepared_model);
        };

        glDisable(GL_BLEND);
        glDisable(GL_CULL_FACE);
        glEnable(GL_STENCIL_TEST);
        glStencilMask(0xff);
        glClearStencil(0);
        glColorMask(GL_FALSE, GL_FALSE, GL_FALSE, GL_FALSE);
        glDepthMask(GL_TRUE);
        glDepthFunc(GL_LESS);
        // Platform/artwork colour remains below translucent solids; their old
        // depth is intentionally discarded so it cannot corrupt this classifier.
        glClear(GL_DEPTH_BUFFER_BIT | GL_STENCIL_BUFFER_BIT);
        if (support_visible)
            classify(m_support_vbo, support_is_front, false);
        if (model_visible)
            classify(m_model_vbo, model_is_front, true);
        glClear(GL_DEPTH_BUFFER_BIT);

        const auto resolve_surface = [&](QOpenGLBuffer &buffer,
                                         float alpha,
                                         const QVector3D &normal_colour,
                                         GLuint visible_tag, bool filter_prepared_model) {
            // Resolve just the nearest surface of this mesh inside pixels assigned
            // to visible_tag. This avoids blending thousands of dense-mesh
            // triangles into the familiar grainy/over-bright transparency noise.
            glDisable(GL_BLEND);
            glStencilMask(0x00);
            glStencilFunc(GL_EQUAL, GLint(visible_tag), 0xf0);
            glStencilOp(GL_KEEP, GL_KEEP, GL_KEEP);
            glColorMask(GL_FALSE, GL_FALSE, GL_FALSE, GL_FALSE);
            glDepthMask(GL_TRUE);
            glDepthFunc(GL_LESS);
            draw_mesh_ranges(buffer, normal_colour, selected_colour, 1.0f,
                             filter_prepared_model);

            // Preserve the upper classification nibble and clear only the low
            // duplicate-fragment marker before the shaded GL_EQUAL pass.
            glStencilMask(0x0f);
            glClearStencil(0);
            glClear(GL_STENCIL_BUFFER_BIT);
            glColorMask(GL_TRUE, GL_TRUE, GL_TRUE, GL_TRUE);
            glDepthMask(GL_FALSE);
            glDepthFunc(GL_EQUAL);
            glStencilFunc(GL_EQUAL, GLint(visible_tag), 0xf1);
            glStencilOp(GL_KEEP, GL_KEEP, GL_INCR);
            if (alpha < 0.999f) {
                glEnable(GL_BLEND);
                glBlendFunc(GL_SRC_ALPHA, GL_ONE_MINUS_SRC_ALPHA);
            } else {
                glDisable(GL_BLEND);
            }
            draw_mesh_ranges(buffer, normal_colour, selected_colour,
                             alpha < 0.999f ? alpha : 1.0f, filter_prepared_model);
        };
        const auto resolve_mesh = [&](QOpenGLBuffer &buffer,
                                      float alpha,
                                      const QVector3D &normal_colour, GLuint visible_tag,
                                      bool show_interior_shell,
                                      bool filter_prepared_model) {
            if (show_interior_shell && alpha > 0.001f) {
                // Draw the inward-facing wall before the outer model shell. It
                // remains visible through a translucent model without being able
                // to erase a support or model which lies behind it.
                glEnable(GL_CULL_FACE);
                glCullFace(GL_FRONT);
                resolve_surface(buffer, std::min(0.42f, alpha * 0.65f),
                                normal_colour, visible_tag, filter_prepared_model);
                glCullFace(GL_BACK);
                resolve_surface(buffer, alpha, normal_colour, visible_tag,
                                filter_prepared_model);
                glDisable(GL_CULL_FACE);
            } else {
                glDisable(GL_CULL_FACE);
                resolve_surface(buffer, alpha, normal_colour, visible_tag,
                                filter_prepared_model);
            }
        };

        m_program.setUniformValue("light_amount", 1.0f);
        // Back surfaces first, selected independently for pixels where the other
        // mesh won the depth classification; then the corresponding front mesh.
        if (support_visible && model_visible) {
            resolve_mesh(m_support_vbo, support_alpha, support_colour, model_is_front, false, false);
            resolve_mesh(m_model_vbo, model_alpha, model_colour, support_is_front,
                         inspect_supports && model_alpha < 0.999f, true);
        }
        if (model_visible)
            resolve_mesh(m_model_vbo, model_alpha, model_colour, model_is_front,
                         inspect_supports && model_alpha < 0.999f, true);
        if (support_visible)
            resolve_mesh(m_support_vbo, support_alpha, support_colour, support_is_front, false, false);
    }

    glColorMask(GL_TRUE, GL_TRUE, GL_TRUE, GL_TRUE);
    glDepthMask(GL_TRUE);
    glDepthFunc(GL_LESS);
    glDisable(GL_STENCIL_TEST);
    if (m_slice_overlay) {
        m_program.setUniformValue("mvp", guide_mvp);
        glDisable(GL_DEPTH_TEST);
        glEnable(GL_BLEND);
        glBlendFunc(GL_SRC_ALPHA, GL_ONE_MINUS_SRC_ALPHA);
        m_program.setUniformValue("light_amount", 0.0f);
        if (!m_slice_fill_ranges.empty()) {
            // Build a non-zero-winding mask. Outer contours increment and hole
            // contours decrement, while overlapping support/model solids stay
            // filled instead of XOR-ing into artificial empty regions.
            glEnable(GL_STENCIL_TEST);
            glStencilMask(0xff);
            glClearStencil(0);
            glClear(GL_STENCIL_BUFFER_BIT);
            glColorMask(GL_FALSE, GL_FALSE, GL_FALSE, GL_FALSE);
            glStencilFunc(GL_ALWAYS, 0, 0xff);
            glStencilOpSeparate(GL_FRONT, GL_KEEP, GL_KEEP, GL_INCR_WRAP);
            glStencilOpSeparate(GL_BACK, GL_KEEP, GL_KEEP, GL_DECR_WRAP);
            for (const DrawSpan &span : m_slice_fill_ranges)
                drawRange(m_slice_fill_vbo, span.first, span.count,
                          QVector3D(0.20f, 1.0f, 0.92f), GL_TRIANGLE_FAN);
            glColorMask(GL_TRUE, GL_TRUE, GL_TRUE, GL_TRUE);
            glStencilFunc(GL_NOTEQUAL, 0, 0xff);
            glStencilOp(GL_KEEP, GL_KEEP, GL_KEEP);
            drawRange(m_slice_fill_vbo, m_slice_fill_quad_first, 6,
                      QVector3D(0.20f, 1.0f, 0.92f), GL_TRIANGLES, 0.5f);
            glDisable(GL_STENCIL_TEST);
            glStencilMask(0xff);
        }
        glEnable(GL_LINE_SMOOTH);
        glLineWidth(2.0f);
        drawRange(m_slice_vbo, 0, m_slice_cpu.size() / 6,
                  QVector3D(0.20f, 1.0f, 0.92f), GL_LINES, 1.0f);
        glDisable(GL_LINE_SMOOTH);
        glDisable(GL_BLEND);
        glEnable(GL_DEPTH_TEST);
    }
    glDisable(GL_CULL_FACE);
    glLineWidth(3.0f);
    if (!m_slice_overlay) {
        drawRange(m_gizmo_vbo, 0, 2, QVector3D(0.95f, 0.2f, 0.2f), GL_LINES);
        drawRange(m_gizmo_vbo, 2, 2, QVector3D(0.2f, 0.9f, 0.3f), GL_LINES);
        drawRange(m_gizmo_vbo, 4, 2, QVector3D(0.25f, 0.45f, 1.0f), GL_LINES);
    }
    m_vao.release();
    glBindBuffer(GL_ARRAY_BUFFER, 0);
    m_program.release();
    if (m_box_selecting || m_zoom_box_dragging) {
        QPainter painter(this);
        const bool crossing = m_selection_rect.width() >= 0.0;
        const QRectF rectangle = m_selection_rect.normalized();
        const QColor colour = m_zoom_box_dragging ? QColor(240, 187, 80)
            : crossing ? QColor(55, 185, 255) : QColor(92, 230, 135);
        painter.setPen(QPen(colour, 1.0));
        painter.setBrush(QColor(colour.red(), colour.green(), colour.blue(), 38));
        painter.drawRect(rectangle);
    }
}

namespace {

QVector3D vertexAt(const QVector<float> &vertices, int index) {
    const int offset = index * 6;
    return QVector3D(vertices[offset], vertices[offset + 1], vertices[offset + 2]);
}

QVector3D transformedVertexAt(const QVector<float> &vertices, int index,
                              const QMatrix4x4 &transform) {
    return transform.map(vertexAt(vertices, index));
}

bool rayTriangle(const QVector3D &origin, const QVector3D &direction, const QVector3D &a,
                 const QVector3D &b, const QVector3D &c, float &distance) {
    const QVector3D edge1 = b - a;
    const QVector3D edge2 = c - a;
    const QVector3D p = QVector3D::crossProduct(direction, edge2);
    const float determinant = QVector3D::dotProduct(edge1, p);
    if (std::abs(determinant) < 1.0e-8f)
        return false;
    const float inverse = 1.0f / determinant;
    const QVector3D t = origin - a;
    const float u = QVector3D::dotProduct(t, p) * inverse;
    if (u < 0.0f || u > 1.0f)
        return false;
    const QVector3D q = QVector3D::crossProduct(t, edge1);
    const float v = QVector3D::dotProduct(direction, q) * inverse;
    if (v < 0.0f || u + v > 1.0f)
        return false;
    distance = QVector3D::dotProduct(edge2, q) * inverse;
    return distance >= 0.0f;
}

struct PickRay {
    QVector3D origin;
    QVector3D direction;
    QVector3D reciprocal;

    PickRay(const QVector3D &point, const QVector3D &vector)
        : origin(point), direction(vector) {
        for (int axis = 0; axis < 3; ++axis)
            if (vector[axis] != 0.0f)
                reciprocal[axis] = 1.0f / vector[axis];
    }

    bool intersects(const QVector3D &minimum, const QVector3D &maximum, float limit) const {
        constexpr float padding = 0.0001f;
        float first = 0.0f;
        float last = limit;
        for (int axis = 0; axis < 3; ++axis) {
            const float low = minimum[axis] - padding - origin[axis];
            const float high = maximum[axis] + padding - origin[axis];
            if (direction[axis] == 0.0f) {
                if (low > 0.0f || high < 0.0f)
                    return false;
                continue;
            }
            const float a = low * reciprocal[axis];
            const float b = high * reciprocal[axis];
            first = std::max(first, std::min(a, b));
            last = std::min(last, std::max(a, b));
            if (first > last)
                return false;
        }
        return true;
    }
};

float pointSegmentDistance(const QPointF &point, const QPointF &a, const QPointF &b) {
    const QPointF segment = b - a;
    const double length_squared = segment.x() * segment.x() + segment.y() * segment.y();
    if (length_squared <= 1.0e-12)
        return float(QLineF(point, a).length());
    const QPointF relative = point - a;
    const double ratio = std::clamp((relative.x() * segment.x() + relative.y() * segment.y()) /
                                        length_squared,
                                    0.0, 1.0);
    return float(QLineF(point, a + segment * ratio).length());
}

bool pointInTriangle(const QPointF &point, const std::array<QPointF, 3> &triangle) {
    const auto sign = [](const QPointF &p1, const QPointF &p2, const QPointF &p3) {
        return (p1.x() - p3.x()) * (p2.y() - p3.y()) -
               (p2.x() - p3.x()) * (p1.y() - p3.y());
    };
    const double first = sign(point, triangle[0], triangle[1]);
    const double second = sign(point, triangle[1], triangle[2]);
    const double third = sign(point, triangle[2], triangle[0]);
    const bool negative = first < 0.0 || second < 0.0 || third < 0.0;
    const bool positive = first > 0.0 || second > 0.0 || third > 0.0;
    return !(negative && positive);
}

bool segmentIntersectsRect(const QPointF &a, const QPointF &b, const QRectF &rect) {
    if (rect.contains(a) || rect.contains(b))
        return true;
    const std::array<QLineF, 4> edges{
        QLineF(rect.topLeft(), rect.topRight()), QLineF(rect.topRight(), rect.bottomRight()),
        QLineF(rect.bottomRight(), rect.bottomLeft()), QLineF(rect.bottomLeft(), rect.topLeft())};
    const QLineF segment(a, b);
    return std::any_of(edges.begin(), edges.end(), [&](const QLineF &edge) {
        QPointF intersection;
        return segment.intersects(edge, &intersection) == QLineF::BoundedIntersection;
    });
}

bool triangleIntersectsRect(const std::array<QPointF, 3> &triangle, const QRectF &rect) {
    if (std::any_of(triangle.begin(), triangle.end(),
                    [&](const QPointF &point) { return rect.contains(point); }))
        return true;
    const std::array<QPointF, 4> corners{rect.topLeft(), rect.topRight(), rect.bottomRight(),
                                        rect.bottomLeft()};
    if (std::any_of(corners.begin(), corners.end(),
                    [&](const QPointF &point) { return pointInTriangle(point, triangle); }))
        return true;
    for (int index = 0; index < 3; ++index)
        if (segmentIntersectsRect(triangle[index], triangle[(index + 1) % 3], rect))
            return true;
    return false;
}

} // namespace

int PrintView::pickModel(const QPointF &position, const QMatrix4x4 &mvp, QVector3D *hit) const {
    QVector3D origin;
    QVector3D direction;
    if (!screenRay(position, mvp, origin, direction))
        return -1;
    return pickModel(origin, direction, hit);
}

int PrintView::pickModel(const QVector3D &origin, const QVector3D &direction, QVector3D *hit) const {
    const PickRay world_ray(origin, direction);
    std::optional<PickRay> local_ray;
    int object_index = -1;
    int best = -1;
    float best_distance = std::numeric_limits<float>::max();
    for (const TriangleBlock &block : m_model_pick_blocks) {
        // Blocks are grouped by object and use the same transform. Transform
        // the ray once so bounds and triangles can be tested in model space.
        if (block.object_index != object_index) {
            object_index = block.object_index;
            local_ray.reset();
            const auto &bounds = m_pick_bounds[object_index];
            if (!bounds.valid || !world_ray.intersects(bounds.minimum, bounds.maximum, best_distance))
                continue;
            bool invertible = false;
            const auto inverse = block.transform.inverted(&invertible);
            if (invertible)
                local_ray.emplace(inverse.map(origin), inverse.mapVector(direction));
        }
        if (!local_ray || !local_ray->intersects(block.minimum, block.maximum, best_distance))
            continue;
        const auto &vertices = m_exact_models[object_index];
        for (int vertex = block.first; vertex + 2 < block.first + block.count; vertex += 3) {
            float distance = 0.0f;
            if (rayTriangle(local_ray->origin, local_ray->direction, vertexAt(vertices, vertex),
                            vertexAt(vertices, vertex + 1), vertexAt(vertices, vertex + 2), distance) &&
                distance < best_distance) {
                best_distance = distance;
                best = object_index;
            }
        }
    }
    if (best >= 0 && hit)
        *hit = origin + direction * best_distance;
    return best;
}

QVector3D PrintView::orbitPivot(const QPointF &position) const {
    const auto forward = cameraForward();
    const auto right = cameraRight();
    const auto up = QVector3D::crossProduct(right, forward);
    const float units = unitsPerPixelAtDepth(1.0f);
    const QVector3D ray = forward + (right * float(position.x() - width() * 0.5)
                                  + up * float(height() * 0.5 - position.y())) * units;
    const float distance = cameraDistance();
    const QVector3D eye = m_camera_target - forward * distance;
    QVector3D hit;
    constexpr float minimum_pick_depth = 0.025f;
    if (pickModel(eye + ray * minimum_pick_depth, ray, &hit) >= 0)
        return hit;

    // Use the plate on empty areas, then the plane through the camera target.
    if (std::abs(ray.z()) > 1.0e-6f) {
        const float depth = -eye.z() / ray.z();
        const auto on_bed = eye + ray * depth;
        if (depth > minimum_pick_depth && std::abs(on_bed.x()) <= m_build_volume.x() * 0.5f
            && std::abs(on_bed.y()) <= m_build_volume.y() * 0.5f)
            return on_bed;
    }
    return eye + ray * distance;
}

int PrintView::pickObject(const QPointF &position) const {
    const QMatrix4x4 mvp = currentMvp();
    int best = pickModel(position, mvp);
    if (best >= 0)
        return best;

    float best_line_distance = 6.0f;
    float best_depth = std::numeric_limits<float>::max();
    for (const Range &range : m_artwork_ranges) {
        int crossings = 0;
        float range_depth = std::numeric_limits<float>::max();
        for (int vertex = range.first; vertex + 1 < range.first + range.count; vertex += 2) {
            const QVector3D first_world =
                transformedVertexAt(m_artwork_cpu, vertex, range.transform);
            const QVector3D second_world =
                transformedVertexAt(m_artwork_cpu, vertex + 1, range.transform);
            const QVector4D first_clip = mvp * QVector4D(first_world, 1.0f);
            const QVector4D second_clip = mvp * QVector4D(second_world, 1.0f);
            if (first_clip.w() <= 0.0f || second_clip.w() <= 0.0f)
                continue;
            const float distance = pointSegmentDistance(
                position, projectPoint(first_world, mvp), projectPoint(second_world, mvp));
            const float depth = (first_clip.z() / first_clip.w() + second_clip.z() / second_clip.w()) *
                                0.5f;
            range_depth = std::min(range_depth, depth);
            const QPointF a = projectPoint(first_world, mvp);
            const QPointF b = projectPoint(second_world, mvp);
            if ((a.y() > position.y()) != (b.y() > position.y())) {
                const double crossing_x =
                    a.x() + (b.x() - a.x()) * (position.y() - a.y()) / (b.y() - a.y());
                if (crossing_x > position.x())
                    ++crossings;
            }
            if (distance <= best_line_distance && depth < best_depth) {
                best_line_distance = distance;
                best_depth = depth;
                best = range.object_index;
            }
        }
        if ((crossings & 1) != 0 && range_depth < best_depth) {
            best_depth = range_depth;
            best = range.object_index;
        }
    }
    return best;
}

std::vector<int> PrintView::objectsInScreenRect(const QRectF &rect, bool crossing) const {
    const QRectF normalized = rect.normalized();
    const QMatrix4x4 mvp = currentMvp();
    std::vector<bool> found(m_pick_bounds.size(), false);
    std::vector<bool> inside(m_pick_bounds.size(), true);
    std::vector<bool> touched(m_pick_bounds.size(), false);
    const auto projected = [&](const QVector3D &point, QPointF &screen) {
        const QVector4D clip = mvp * QVector4D(point, 1.0f);
        if (clip.w() <= 0.0f)
            return false;
        screen = projectPoint(point, mvp);
        return true;
    };
    const auto overlaps = [](const QRectF &left, const QRectF &right) {
        return left.right() >= right.left() && left.left() <= right.right() &&
               left.bottom() >= right.top() && left.top() <= right.bottom();
    };
    const auto contains_rect = [](const QRectF &outer, const QRectF &inner) {
        return outer.contains(inner.topLeft()) && outer.contains(inner.bottomRight());
    };
    const auto test_triangles = [&](const std::vector<TriangleBlock> &blocks) {
        for (const TriangleBlock &block : blocks) {
            const int object_index = block.object_index;
            const auto &vertices = m_exact_models[object_index];
            found[object_index] = true;
            if ((crossing && touched[object_index]) || (!crossing && !inside[object_index]))
                continue;
            QRectF block_bounds;
            const bool bounded = projectBounds(block.minimum, block.maximum, block.transform,
                                               mvp, block_bounds);
            if (bounded && crossing && !overlaps(block_bounds, normalized))
                continue;
            if (bounded && contains_rect(normalized, block_bounds)) {
                if (crossing)
                    touched[object_index] = true;
                continue;
            }
            for (int vertex = block.first; vertex + 2 < block.first + block.count;
                 vertex += 3) {
                std::array<QPointF, 3> triangle;
                bool visible = true;
                for (int corner = 0; corner < 3; ++corner)
                    visible = projected(transformedVertexAt(vertices, vertex + corner,
                                                            block.transform),
                                        triangle[corner]) &&
                              visible;
                if (!visible) {
                    inside[object_index] = false;
                    continue;
                }
                if (crossing && triangleIntersectsRect(triangle, normalized))
                    touched[object_index] = true;
                if (!crossing &&
                    !std::all_of(triangle.begin(), triangle.end(), [&](const QPointF &point) {
                        return normalized.contains(point);
                    }))
                    inside[object_index] = false;
                if ((crossing && touched[object_index]) ||
                    (!crossing && !inside[object_index]))
                    break;
            }
        }
    };
    test_triangles(m_model_pick_blocks);
    for (const Range &range : m_artwork_ranges) {
        const auto contains_screen_point = [&](const QPointF &point) {
            int crossings = 0;
            for (int vertex = range.first; vertex + 1 < range.first + range.count; vertex += 2) {
                QPointF a;
                QPointF b;
                if (!projected(transformedVertexAt(m_artwork_cpu, vertex, range.transform), a) ||
                    !projected(transformedVertexAt(m_artwork_cpu, vertex + 1,
                                                   range.transform),
                               b))
                    continue;
                if ((a.y() > point.y()) != (b.y() > point.y())) {
                    const double crossing_x =
                        a.x() + (b.x() - a.x()) * (point.y() - a.y()) / (b.y() - a.y());
                    if (crossing_x > point.x())
                        ++crossings;
                }
            }
            return (crossings & 1) != 0;
        };
        for (int vertex = range.first; vertex + 1 < range.first + range.count; vertex += 2) {
            QPointF a;
            QPointF b;
            const bool visible =
                projected(transformedVertexAt(m_artwork_cpu, vertex, range.transform), a) &&
                projected(transformedVertexAt(m_artwork_cpu, vertex + 1, range.transform), b);
            found[range.object_index] = true;
            if (!visible) {
                inside[range.object_index] = false;
                continue;
            }
            if (crossing && segmentIntersectsRect(a, b, normalized))
                touched[range.object_index] = true;
            if (!crossing && (!normalized.contains(a) || !normalized.contains(b)))
                inside[range.object_index] = false;
        }
        if (crossing && !touched[range.object_index]) {
            const std::array<QPointF, 4> corners{normalized.topLeft(), normalized.topRight(),
                                                normalized.bottomRight(),
                                                normalized.bottomLeft()};
            touched[range.object_index] =
                std::any_of(corners.begin(), corners.end(), contains_screen_point);
        }
    }
    std::vector<int> result;
    for (int index = 0; index < static_cast<int>(found.size()); ++index)
        if (found[index] && (crossing ? touched[index] : inside[index]))
            result.push_back(index);
    return result;
}

void PrintView::mousePressEvent(QMouseEvent *event) {
    m_last_mouse = m_press_mouse = event->position();
    m_moved = false;
    m_pan_depth.reset();
    if (m_zoom_box_enabled && event->button() == Qt::LeftButton) {
        m_zoom_box_dragging = true;
        m_selection_rect = QRectF(m_press_mouse, m_press_mouse);
        update();
        return;
    }
    const bool orbit = event->button() == Qt::MiddleButton;
    if (orbit)
        m_orbit_pivot = orbitPivot(event->position());
    m_pressed_object = event->button() == Qt::LeftButton && !orbit
                           ? pickObject(event->position())
                           : -1;
    if (event->button() == Qt::LeftButton && m_selection_handler)
        if (m_pressed_object >= 0)
            m_selection_handler(m_pressed_object, event->modifiers());
    if (event->button() == Qt::LeftButton && m_pressed_object < 0 && !orbit &&
        !m_slice_overlay) {
        m_box_selecting = true;
        m_selection_rect = QRectF(m_press_mouse, m_press_mouse);
        m_selection_modifiers = event->modifiers();
        update();
    }
    m_dragging_object = m_pressed_object >= 0 && event->button() == Qt::LeftButton &&
                        !(event->modifiers() & (Qt::ControlModifier | Qt::ShiftModifier));
    if (!m_dragging_object)
        return;
    bool invertible = false;
    const QMatrix4x4 mvp = currentMvp();
    m_drag_inverse_mvp = mvp.inverted(&invertible);
    if (!invertible) {
        m_dragging_object = false;
        return;
    }
    m_drag_plane_point = m_gizmo_center;
    m_drag_plane_normal = m_gizmo_mode == GizmoMode::Move
                              ? QVector3D(0.0f, 0.0f, 1.0f)
                              : cameraForward().normalized();
    m_drag_unproject_valid = unprojectToDragPlane(event->position(), m_drag_start_world);
    if (m_gizmo_mode != GizmoMode::Move)
        m_drag_unproject_valid = true;
    m_drag_emitted_move = QVector3D();
    m_gizmo_screen_center = projectPoint(m_gizmo_center, mvp);
    const QPointF radial(event->position().x() - m_gizmo_screen_center.x(),
                         m_gizmo_screen_center.y() - event->position().y());
    m_drag_last_angle = std::atan2(float(radial.y()), float(radial.x()));
    m_drag_angle_total = 0.0f;
    m_drag_emitted_angle = 0.0f;
    m_drag_start_radius = float(std::hypot(radial.x(), radial.y()));
    m_drag_emitted_scale_steps = 0;
    if (m_rotation_z_only) {
        m_drag_rotation_axis = QVector3D(0.0f, 0.0f, 1.0f);
    } else {
        const QVector3D toward_camera = -m_drag_plane_normal;
        const QVector3D absolute(std::abs(toward_camera.x()), std::abs(toward_camera.y()),
                                 std::abs(toward_camera.z()));
        if (absolute.x() >= absolute.y() && absolute.x() >= absolute.z())
            m_drag_rotation_axis = QVector3D(std::copysign(1.0f, toward_camera.x()), 0, 0);
        else if (absolute.y() >= absolute.z())
            m_drag_rotation_axis = QVector3D(0, std::copysign(1.0f, toward_camera.y()), 0);
        else
            m_drag_rotation_axis = QVector3D(0, 0, std::copysign(1.0f, toward_camera.z()));
    }
}

void PrintView::mouseMoveEvent(QMouseEvent *event) {
    const QPointF delta = event->position() - m_last_mouse;
    m_moved = m_moved || (event->position() - m_press_mouse).manhattanLength() > 3.0;
    if ((m_box_selecting || m_zoom_box_dragging) && (event->buttons() & Qt::LeftButton)) {
        m_selection_rect = QRectF(m_press_mouse, event->position());
        update();
    } else if (m_dragging_object && (event->buttons() & Qt::LeftButton) &&
               m_transform_handler) {
        if (m_gizmo_mode == GizmoMode::Move) {
            QVector3D world;
            QVector3D total;
            if (m_drag_unproject_valid && unprojectToDragPlane(event->position(), world)) {
                total = world - m_drag_start_world;
            } else {
                const QPointF screen = event->position() - m_press_mouse;
                const float yaw = qDegreesToRadians(m_yaw);
                const QVector3D right(std::cos(yaw), std::sin(yaw), 0.0f);
                QVector3D forward = cameraForward();
                forward.setZ(0.0f);
                if (!forward.isNull())
                    forward.normalize();
                total = (right * float(screen.x()) + forward * float(-screen.y())) *
                        worldUnitsPerPixel();
            }
            total.setZ(0.0f);
            QVector3D snapped = total;
            if (m_grid_snap_enabled) {
                snapped.setX(std::round(total.x() / m_grid_snap_step) * m_grid_snap_step);
                snapped.setY(std::round(total.y() / m_grid_snap_step) * m_grid_snap_step);
            }
            const QVector3D increment = snapped - m_drag_emitted_move;
            if (!increment.isNull()) {
                m_transform_handler(m_gizmo_mode, increment);
                m_drag_emitted_move = snapped;
            }
        } else if (m_gizmo_mode == GizmoMode::Rotate) {
            const QPointF radial(event->position().x() - m_gizmo_screen_center.x(),
                                 m_gizmo_screen_center.y() - event->position().y());
            const float radius = float(std::hypot(radial.x(), radial.y()));
            float angle_increment = 0.0f;
            if (radius >= 10.0f && m_drag_start_radius >= 10.0f) {
                const float angle = std::atan2(float(radial.y()), float(radial.x()));
                angle_increment = std::remainder(angle - m_drag_last_angle,
                                                 2.0f * float(M_PI));
                m_drag_last_angle = angle;
            } else {
                angle_increment = float(delta.x()) * qDegreesToRadians(0.5f);
            }
            m_drag_angle_total += qRadiansToDegrees(angle_increment);
            const float snapped = std::round(m_drag_angle_total / 15.0f) * 15.0f;
            const float increment = snapped - m_drag_emitted_angle;
            if (std::abs(increment) >= 0.1f) {
                m_transform_handler(m_gizmo_mode, m_drag_rotation_axis * increment);
                m_drag_emitted_angle = snapped;
            }
        } else {
            const QPointF radial(event->position().x() - m_gizmo_screen_center.x(),
                                 m_gizmo_screen_center.y() - event->position().y());
            const float radius = float(std::hypot(radial.x(), radial.y()));
            const int raw_steps = std::lround((radius - m_drag_start_radius) / 28.0f);
            const int steps = std::max(1 - m_minimum_selected_scale, raw_steps);
            const int increment = steps - m_drag_emitted_scale_steps;
            if (increment != 0) {
                m_transform_handler(m_gizmo_mode,
                                    QVector3D(increment, increment, increment));
                m_drag_emitted_scale_steps = steps;
            }
        }
    } else {
        const bool pan = (event->buttons() & Qt::RightButton) ||
                         ((event->buttons() & Qt::LeftButton) &&
                          (event->modifiers() & Qt::ShiftModifier));
        if (pan) {
            m_zoom_pivot.reset();
            if (!m_pan_depth)
                m_pan_depth = std::max(minimum_zoom_distance_mm, cameraDepthAt(orbitPivot(m_last_mouse)));
            const float scale = panUnitsPerPixel(*m_pan_depth);
            const auto right = cameraRight();
            const auto up = QVector3D::crossProduct(right, cameraForward());
            m_camera_target += (-right * float(delta.x()) + up * float(delta.y())) * scale;
            cameraMoved();
        } else if (event->buttons() & Qt::MiddleButton) {
            m_zoom_pivot.reset();
            if (!m_orbit_pivot)
                m_orbit_pivot = orbitPivot(m_last_mouse);
            const auto forward = cameraForward();
            const auto right = cameraRight();
            const auto up = QVector3D::crossProduct(right, forward);
            const auto offset = m_camera_target - *m_orbit_pivot;
            m_yaw = std::remainder(m_yaw - float(delta.x()) * 0.5f, 360.0f);
            m_pitch = std::clamp(m_pitch + float(delta.y()) * 0.5f, -89.9f, 89.9f);
            const auto new_forward = cameraForward();
            const auto new_right = cameraRight();
            const auto new_up = QVector3D::crossProduct(new_right, new_forward);
            const auto dot = QVector3D::dotProduct;
            m_camera_target = *m_orbit_pivot + new_right * dot(right, offset)
                + new_up * dot(up, offset) + new_forward * dot(forward, offset);
            cameraMoved();
        }
    }
    m_last_mouse = event->position();
}

void PrintView::mouseReleaseEvent(QMouseEvent *event) {
    if (m_zoom_box_dragging && event->button() == Qt::LeftButton) {
        m_zoom_box_dragging = false;
        zoomToRectangle(QRectF(m_press_mouse, event->position()));
        update();
        return;
    }
    if (event->button() == Qt::MiddleButton)
        m_orbit_pivot.reset();
    const bool finished_transform = m_dragging_object;
    if (m_box_selecting && event->button() == Qt::LeftButton) {
        const bool crossing = event->position().x() >= m_press_mouse.x();
        const QRectF rectangle(m_press_mouse, event->position());
        // Remove the overlay before selection callbacks rebuild side panels or
        // repaint object state. With very large meshes the blue rectangle must
        // never remain visually stuck while the result is being committed.
        m_box_selecting = false;
        update();
        if ((event->position() - m_press_mouse).manhattanLength() <= 3.0) {
            if (m_selection_handler)
                m_selection_handler(-1, m_selection_modifiers);
        } else if (m_box_selection_handler) {
            m_box_selection_handler(objectsInScreenRect(rectangle, crossing),
                                    m_selection_modifiers);
        }
    }
    m_dragging_object = false;
    m_pressed_object = -1;
    if (finished_transform && m_transform_finished_handler)
        m_transform_finished_handler();
}

void PrintView::wheelEvent(QWheelEvent *event) {
    const int delta = event->angleDelta().y();
    if (delta == 0)
        return;

    // Keep the same surface across pauses and wheel direction changes. The
    // timer only controls rendering detail, never the camera's anchor.
    if (!m_zoom_pivot || (event->position() - m_zoom_pivot_mouse).manhattanLength() > 2.0) {
        m_zoom_pivot_mouse = event->position();
        m_zoom_pivot = orbitPivot(m_zoom_pivot_mouse);
    }
    const float depth = cameraDepthAt(*m_zoom_pivot);
    const float reference_distance = m_camera_radius * camera_distance_scale;
    const float next_depth = std::clamp(depth * std::exp(-float(delta) / 900.0f),
                                       std::min(minimum_zoom_distance_mm, depth),
                                       std::max(reference_distance / 0.05f, depth));
    if (next_depth == depth) {
        if (m_camera_idle.isActive())
            m_camera_idle.start(wheel_settle_ms);
        return;
    }

    // Scale the eye-to-anchor ray and keep the camera target in the plane of
    // that surface. The camera distance now tracks the visible magnification.
    const auto offset = m_camera_target - *m_zoom_pivot;
    const auto in_plane = offset + cameraForward() * (depth - cameraDistance());
    m_camera_target = *m_zoom_pivot + in_plane * (next_depth / depth);
    m_zoom = reference_distance / next_depth;
    m_pan_depth.reset();
    cameraMoved(wheel_settle_ms);
}

void PrintView::cameraMoved(int settle_ms) {
    m_camera_idle.start(settle_ms);
    update();
}

void PrintView::cameraSettled() {
    if (inspectingSupports())
        update();
    if (!m_detail_uploader || m_detail_request_pending || !isValid())
        return;
    std::vector<int> details;
    modelDraws(currentMvp(), details);
    if (details.empty())
        return;
    const auto status = m_detail_uploader->status();
    if (m_detail_generation != m_model_generation || m_detail_models.size() != m_exact_models.size()
        || status == DetailUploader::Status::Unavailable) {
        update();
        return;
    }

    int next = -1;
    for (int index : details) {
        const auto &model = m_detail_models[index];
        if (model.buffer && model.uploaded == model.count) {
            update();
            return;
        }
        if (model.count == 0 && next < 0)
            next = index;
    }
    if (next < 0 || status != DetailUploader::Status::Idle)
        return;

    int occupied = 0;
    for (const auto &model : m_detail_models)
        if (model.buffer)
            occupied += model.count;
    const auto &vertices = m_exact_models[next];
    if (occupied + vertices.size() / 6 <= detail_vertex_budget) {
        // The image on screen already uses the right preview. The upload
        // completion will request the first frame that has new geometry.
        m_detail_uploader->submit({next, m_detail_generation, vertices});
    } else {
        update(); // The paint pass can release unused GPU buffers.
    }
}

void PrintView::setRangeBounds(Range &range, const float *vertices) {
    if (range.count == 0)
        return;
    range.minimum = range.maximum = QVector3D(vertices[0], vertices[1], vertices[2]);
    for (qsizetype vertex = 6; vertex < qsizetype(range.count) * 6; vertex += 6) {
        for (int axis = 0; axis < 3; ++axis) {
            range.minimum[axis] = std::min(range.minimum[axis], vertices[vertex + axis]);
            range.maximum[axis] = std::max(range.maximum[axis], vertices[vertex + axis]);
        }
    }
}

void PrintView::appendPreparedGeometry(std::vector<Range> &ranges, QVector<float> &buffer,
                                       const QVector<float> &vertices, bool selected) {
    // Sliced geometry arrives ordered by model and support part. Give each
    // contiguous batch its own bounds so close-ups can skip off-screen meshes.
    constexpr int batch_vertices = 32'768 * 3;
    const int offset = buffer.size() / 6;
    const int count = vertices.size() / 6;
    for (int first = 0; first < count; first += batch_vertices) {
        const int size = std::min(batch_vertices, count - first);
        ranges.push_back({offset + first, size, -1, selected, QMatrix4x4()});
        setRangeBounds(ranges.back(), vertices.constData() + qsizetype(first) * 6);
    }
    buffer += vertices;
}

bool PrintView::runNavigationSmokeTest(QString &error) {
    if (!isValid() || grabFramebuffer().isNull() || !m_program.isLinked()) {
        error = "A working OpenGL viewport is required.";
        return false;
    }
    qsizetype exact_vertices = 0;
    for (const auto &vertices : m_exact_models)
        exact_vertices += vertices.size() / 6;

    std::array<double, 16> milliseconds{};
    qsizetype peak_vertices = 0;
    resetCamera();
    const QPointF from(width() * 0.56, height() * 0.53);
    const auto anchor = orbitPivot(from);
    QMouseEvent press(QEvent::MouseButtonPress, from, mapToGlobal(from.toPoint()),
                      Qt::MiddleButton, Qt::MiddleButton, Qt::NoModifier);
    mousePressEvent(&press);
    for (std::size_t frame = 0; frame < milliseconds.size(); ++frame) {
        const auto button = frame < milliseconds.size() / 2 ? Qt::MiddleButton : Qt::RightButton;
        const QPointF to = from + QPointF(9, 3);
        m_last_mouse = m_press_mouse = from;
        QMouseEvent move(QEvent::MouseMove, to, mapToGlobal(to.toPoint()), Qt::NoButton, button,
                         Qt::NoModifier);
        mouseMoveEvent(&move);
        if (button == Qt::MiddleButton && QLineF(projectPoint(anchor, currentMvp()), from).length() > 0.15) {
            error = "The orbit pivot moved away from the cursor anchor.";
            return false;
        }
        std::vector<int> details;
        qsizetype vertices = 0;
        for (const ModelDraw &draw : modelDraws(currentMvp(), details))
            vertices += draw.count;
        if (!details.empty() || vertices == 0 || vertices >= exact_vertices) {
            error = "The moving viewport did not choose reduced meshes.";
            return false;
        }
        peak_vertices = std::max(peak_vertices, vertices);
        QElapsedTimer timer;
        timer.start();
        if (grabFramebuffer().isNull()) {
            error = "The viewport failed to produce a frame during camera movement.";
            return false;
        }
        milliseconds[frame] = double(timer.nsecsElapsed()) / 1e6;
    }

    m_camera_idle.stop();
    resetCamera();
    const auto eye_position = [this] { return m_camera_target - cameraForward() * cameraDistance(); };
    const auto initial_eye = eye_position();
    const auto zoom_anchor = orbitPivot(from);
    const auto scroll = [this](const QPointF &position, int delta) {
        QWheelEvent wheel(position, mapToGlobal(position.toPoint()), QPoint(), QPoint(0, delta),
                          Qt::NoButton, Qt::NoModifier, Qt::NoScrollPhase, false);
        wheelEvent(&wheel);
    };
    for (int step = 0; step < 32; ++step) {
        scroll(from, 120);
        m_camera_idle.stop();
        scroll(from + QPointF(1.5, 0.0), -120);
        m_camera_idle.stop();
        if ((eye_position() - initial_eye).length() > 0.025f ||
            QLineF(projectPoint(zoom_anchor, currentMvp()), from).length() > 0.15) {
            error = "The camera drifted when alternating wheel direction between settled frames.";
            return false;
        }
    }

    resetCamera();
    m_zoom = 8.0f;
    std::vector<int> details;
    modelDraws(currentMvp(), details);
    m_camera_idle.start();
    QElapsedTimer timer;
    timer.start();
    if (details.empty() || grabFramebuffer().isNull()) {
        error = "The viewport did not produce the zoom preview frame.";
        return false;
    }
    const double zoom_ms = double(timer.nsecsElapsed()) / 1e6;
    m_camera_idle.stop();
    timer.restart();
    cameraSettled();
    const double settle_ms = double(timer.nsecsElapsed()) / 1e6;
    const auto detailed = [this, &details] {
        return std::all_of(details.begin(), details.end(), [this](int index) {
            const auto &model = m_detail_models[index];
            return model.buffer && model.uploaded == model.count;
        });
    };
    while (!detailed() && timer.elapsed() < 5000) {
        QCoreApplication::processEvents();
        QThread::msleep(1);
    }
    if (!detailed()) {
        error = "The shared OpenGL context did not finish loading the visible original meshes.";
        return false;
    }
    const GLuint cached_buffer = m_detail_models[details.front()].buffer;
    cameraMoved();
    if (grabFramebuffer().isNull()) {
        error = "The viewport did not produce a frame after resuming navigation.";
        return false;
    }
    m_camera_idle.stop();
    if (grabFramebuffer().isNull() || m_detail_models[details.front()].buffer != cached_buffer) {
        error = "The viewport uploaded an already cached mesh after navigation.";
        return false;
    }

    std::sort(milliseconds.begin(), milliseconds.end());
    qInfo().noquote() << QString("Navigation smoke test passed: %1 of %2 model triangles, "
                                 "p50 %3 ms, max %4 ms at %5×%6, zoom preview %7 ms "
                                 "including framebuffer readback, settle callback %8 ms.")
        .arg(peak_vertices / 3).arg(exact_vertices / 3)
        .arg(milliseconds[milliseconds.size() / 2], 0, 'f', 1)
        .arg(milliseconds.back(), 0, 'f', 1)
        .arg(qRound(width() * devicePixelRatioF())).arg(qRound(height() * devicePixelRatioF()))
        .arg(zoom_ms, 0, 'f', 1).arg(settle_ms, 0, 'f', 2);
    return true;
}

void PrintView::uploadIfReady() {
    if (!isValid())
        return;
    makeCurrent();
    uploadBuffers();
    doneCurrent();
}

void PrintView::uploadSliceIfReady() {
    if (!isValid())
        return;
    makeCurrent();
    uploadBuffer(m_slice_vbo, m_slice_cpu);
    uploadBuffer(m_slice_fill_vbo, m_slice_fill_cpu);
    doneCurrent();
}

void PrintView::uploadBuffer(QOpenGLBuffer &buffer, const QVector<float> &values) {
    buffer.bind();
    buffer.allocate(values.isEmpty() ? nullptr : values.constData(),
                    values.size() * int(sizeof(float)));
    buffer.release();
}

void PrintView::uploadBuffers() {
    if (!m_model_vbo.isCreated())
        return;
    uploadBuffer(m_model_vbo, m_model_cpu);
    uploadBuffer(m_motion_model_vbo, m_motion_model_cpu);
    uploadBuffer(m_support_vbo, m_support_cpu);
    uploadBuffer(m_artwork_vbo, m_artwork_cpu);
    uploadBuffer(m_platform_vbo, m_platform_cpu);
    uploadBuffer(m_gizmo_vbo, m_gizmo_cpu);
    uploadBuffer(m_slice_vbo, m_slice_cpu);
    uploadBuffer(m_slice_fill_vbo, m_slice_fill_cpu);
}

void PrintView::makePlatform() {
    m_platform_cpu.clear();
    const float hx = m_build_volume.x() * 0.5f;
    const float hy = m_build_volume.y() * 0.5f;
    const float z = m_build_volume.z();
    const QVector3D bottom[] = {{-hx, -hy, 0}, {hx, -hy, 0}, {hx, hy, 0}, {-hx, hy, 0}};
    const QVector3D top[] = {{-hx, -hy, z}, {hx, -hy, z}, {hx, hy, z}, {-hx, hy, z}};
    for (int index = 0; index < 4; ++index) {
        const int next = (index + 1) % 4;
        appendLine(m_platform_cpu, bottom[index], bottom[next]);
        appendLine(m_platform_cpu, top[index], top[next]);
        appendLine(m_platform_cpu, bottom[index], top[index]);
    }
    for (int division = 1; division < 10; ++division) {
        const float x = -hx + 2.0f * hx * division / 10.0f;
        const float y = -hy + 2.0f * hy * division / 10.0f;
        appendLine(m_platform_cpu, QVector3D(x, -hy, 0), QVector3D(x, hy, 0));
        appendLine(m_platform_cpu, QVector3D(-hx, y, 0), QVector3D(hx, y, 0));
    }
}

void PrintView::makeGizmo() {
    m_gizmo_cpu.clear();
    if (std::none_of(m_pick_bounds.begin(), m_pick_bounds.end(),
                     [](const PickBounds &bounds) { return bounds.selected; }))
        return;
    const float length = std::min(m_build_volume.x(), m_build_volume.y()) * 0.08f;
    appendLine(m_gizmo_cpu, m_gizmo_center, m_gizmo_center + QVector3D(length, 0, 0));
    appendLine(m_gizmo_cpu, m_gizmo_center, m_gizmo_center + QVector3D(0, length, 0));
    appendLine(m_gizmo_cpu, m_gizmo_center, m_gizmo_center + QVector3D(0, 0, length));
}

void PrintView::makeSliceOverlay() {
    m_slice_cpu.clear();
    m_slice_fill_cpu.clear();
    m_slice_fill_ranges.clear();
    m_slice_fill_quad_first = 0;
    if (m_layer < 0 || m_layer >= m_layers.size())
        return;
    const LayerData &layer = m_layers[m_layer];
    const float z = layer.z + 0.001f;
    QVector2D minimum(std::numeric_limits<float>::max(),
                      std::numeric_limits<float>::max());
    QVector2D maximum(-std::numeric_limits<float>::max(),
                      -std::numeric_limits<float>::max());
    for (const QVector<QVector2D> &contour : layer.contours) {
        if (contour.size() < 2)
            continue;
        for (qsizetype index = 0; index < contour.size(); ++index) {
            const QVector2D first = contour[index];
            const QVector2D second = contour[(index + 1) % contour.size()];
            appendLine(m_slice_cpu, QVector3D(first.x(), first.y(), z),
                       QVector3D(second.x(), second.y(), z));
            minimum.setX(std::min(minimum.x(), first.x()));
            minimum.setY(std::min(minimum.y(), first.y()));
            maximum.setX(std::max(maximum.x(), first.x()));
            maximum.setY(std::max(maximum.y(), first.y()));
        }
        if (contour.size() >= 3) {
            const int first = m_slice_fill_cpu.size() / 6;
            for (const QVector2D &point : contour)
                appendLineVertex(m_slice_fill_cpu, QVector3D(point.x(), point.y(), z));
            m_slice_fill_ranges.push_back({first, int(contour.size())});
        }
    }
    if (m_slice_fill_ranges.empty())
        return;
    m_slice_fill_quad_first = m_slice_fill_cpu.size() / 6;
    const QVector3D bottom_left(minimum.x(), minimum.y(), z);
    const QVector3D bottom_right(maximum.x(), minimum.y(), z);
    const QVector3D top_right(maximum.x(), maximum.y(), z);
    const QVector3D top_left(minimum.x(), maximum.y(), z);
    for (const QVector3D &point : {bottom_left, bottom_right, top_right,
                                   bottom_left, top_right, top_left})
        appendLineVertex(m_slice_fill_cpu, point);
}

void PrintView::drawRange(QOpenGLBuffer &buffer, int first, int count,
                          const QVector3D &colour, GLenum primitive, float alpha,
                          const QMatrix4x4 &model) {
    drawRange(buffer.bufferId(), first, count, colour, primitive, alpha, model);
}

void PrintView::drawRange(GLuint buffer, int first, int count,
                          const QVector3D &colour, GLenum primitive, float alpha,
                          const QMatrix4x4 &model) {
    if (buffer == 0 || count == 0)
        return;
    if (m_bound_buffer != buffer) {
        glBindBuffer(GL_ARRAY_BUFFER, buffer);
        m_program.enableAttributeArray(0);
        m_program.enableAttributeArray(1);
        m_program.setAttributeBuffer(0, GL_FLOAT, 0, 3, vertex_stride);
        m_program.setAttributeBuffer(1, GL_FLOAT, 3 * int(sizeof(float)), 3,
                                     vertex_stride);
        m_bound_buffer = buffer;
    }
    m_program.setUniformValue(m_model_uniform, model);
    m_program.setUniformValue(m_normal_uniform, model.normalMatrix());
    m_program.setUniformValue(m_colour_uniform, colour);
    m_program.setUniformValue(m_alpha_uniform, alpha);
    glDrawArrays(primitive, first, count);
}
