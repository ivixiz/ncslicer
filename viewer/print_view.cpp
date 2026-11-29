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
#include <QPainterPath>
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
constexpr int upload_chunk_vertices = (1024 * 1024 / vertex_stride) / 3 * 3;
constexpr float camera_distance_scale = 3.5f;
constexpr float minimum_zoom_distance_mm = 0.2f;
constexpr int wheel_settle_ms = 280;
constexpr int ring_segments = 96;
constexpr float rotation_dead_zone = 8.0f;
constexpr double ring_hit_distance = 7.0;
const std::array<QVector3D, 3> axis_colours{
    QVector3D(0.98f, 0.24f, 0.24f), QVector3D(0.24f, 0.93f, 0.34f), QVector3D(0.25f, 0.52f, 1.0f)};

const auto rotation_rings = [] {
    std::array<std::array<QVector3D, ring_segments + 1>, 3> rings;
    for (int axis = 0; axis < 3; ++axis) {
        for (int segment = 0; segment <= ring_segments; ++segment) {
            const float angle = qDegreesToRadians(360.0f * segment / ring_segments);
            auto &point = rings[axis][segment];
            point[(axis + 1) % 3] = std::cos(angle);
            point[(axis + 2) % 3] = std::sin(angle);
        }
    }
    return rings;
}();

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

const QVector<float> &previewVertices(const SceneObject &object) {
    const auto &scene = object.visual;
    return scene.model_preview_vertices.isEmpty() ? scene.model_vertices : scene.model_preview_vertices;
}

const QVector<float> &supportVertices(const SceneObject &object) {
    return object.isModel() ? object.live_supports : object.visual.support_vertices;
}

template<typename T>
bool shareStorage(const QVector<T> &left, const QVector<T> &right) {
    return left.size() == right.size() && (left.isEmpty() || left.constData() == right.constData());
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
        bool live_support = false;
    };
    struct Result {
        int index;
        quint64 generation;
        GLuint buffer;
        int count;
        QVector<float> live_vertices;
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
            const qsizetype bytes = job.vertices.size() * sizeof(float);
            if (job.live_support && bytes > 4 * 1024 * 1024) {
                // A single large upload can hold the driver's share-group
                // lock while the viewport is trying to draw another frame.
                constexpr qsizetype chunk = 4 * 1024 * 1024;
                gl->glBufferData(GL_ARRAY_BUFFER, bytes, nullptr, GL_STATIC_DRAW);
                const auto *data = reinterpret_cast<const char *>(job.vertices.constData());
                for (qsizetype offset = 0; offset < bytes; offset += chunk)
                    gl->glBufferSubData(GL_ARRAY_BUFFER, offset, std::min(chunk, bytes - offset),
                                        data + offset);
            } else {
                gl->glBufferData(GL_ARRAY_BUFFER, bytes, job.vertices.constData(), GL_STATIC_DRAW);
            }
            gl->glBindBuffer(GL_ARRAY_BUFFER, 0);
            if (gl->glGetError() != GL_NO_ERROR) {
                gl->glDeleteBuffers(1, &buffer);
                buffer = 0;
            }
            // Completion is waited for here, so the widget never waits for an
            // upload fence and the first draw can safely use the shared buffer.
            gl->glFinish();
            lock.lock();
            const int count = job.vertices.size() / 6;
            m_result = Result{job.index, job.generation, buffer, count,
                              job.live_support ? std::move(job.vertices) : QVector<float>{}};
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
    setMouseTracking(true);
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
    clearLiveSupportBuffers();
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
    if (m_build_volume == volume)
        return;
    m_zoom_pivot.reset();
    m_build_volume = volume;
    makePlatform();
    if (isValid()) {
        makeCurrent();
        uploadBuffer(m_platform_vbo, m_platform_cpu);
        doneCurrent();
    }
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
    if (isValid() && !vertices.isEmpty()) {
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
    if (isValid() && !vertices.isEmpty()) {
        makeCurrent();
        uploadBuffer(m_support_vbo, m_support_cpu);
        doneCurrent();
    }
    update();
}

void PrintView::setGizmoMode(GizmoMode mode) {
    finishObjectDrag();
    m_gizmo_mode = mode;
    m_hovered_ring = -1;
    update();
}

void PrintView::setLiveSupports(const std::vector<std::unique_ptr<SceneObject>> &objects) {
    ++m_support_generation;
    // Keep unchanged meshes in their existing GPU buffers. A Live result
    // replaces only the affected vertex data, with bounds from the decoder.
    for (Range &range : m_support_ranges) {
        if (!range.live || range.object_index < 0)
            continue;
        const auto &object = *objects[range.object_index];
        range = liveSupportRange(object, range.object_index);
        auto &packed = m_packed_instances[object.id];
        packed.ranges.supports = range;
        packed.support_vertices = range.live_vertices;
    }
    updateObjectTransforms(objects);
}

void PrintView::setRotationZOnly(bool enabled) { m_rotation_z_only = enabled; }

void PrintView::setGizmoScaleLimits(float minimum, float maximum) {
    m_minimum_scale_factor = std::clamp(minimum, 0.05f, 1.0f);
    m_maximum_scale_factor = std::clamp(maximum, 1.0f, 8.0f);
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

void PrintView::appendArtwork(const SceneObject &object, int index) {
    const int artwork_first = m_artwork_cpu.size() / 6;
    if (object.isArtwork()) {
        for (const LayerData &layer : object.visual.layers) {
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
}

void PrintView::setArtwork(const std::vector<std::unique_ptr<SceneObject>> &objects) {
    if (std::any_of(m_clipboard_ranges.begin(), m_clipboard_ranges.end(), [](const auto &ranges) {
            return ranges.artwork.count > 0;
        }))
        m_clipboard_ranges.clear();
    m_artwork_cpu.clear();
    m_artwork_ranges.clear();
    for (auto &[id, packed] : m_packed_instances) {
        packed.ranges.artwork = {};
        packed.artwork_layers.clear();
    }
    for (int index = 0; index < static_cast<int>(objects.size()); ++index) {
        const auto &object = *objects[index];
        if (!object.visible)
            continue;
        appendArtwork(object, index);
        if (object.isArtwork()) {
            auto &packed = m_packed_instances[object.id];
            packed.ranges.artwork = m_artwork_ranges.back();
            packed.artwork_layers = object.visual.layers;
        }
    }
    if (isValid()) {
        makeCurrent();
        uploadBuffer(m_artwork_vbo, m_artwork_cpu);
        doneCurrent();
    }
}

void PrintView::cachePackedInstance(const SceneObject &object) {
    m_packed_instances[object.id] = {
        {m_model_ranges.back(), m_support_ranges.back(), m_artwork_ranges.back()},
        previewVertices(object), object.visual.model_motion_vertices, supportVertices(object),
        object.isArtwork() ? object.visual.layers : QVector<LayerData>{}};
}

void PrintView::setObjects(const std::vector<std::unique_ptr<SceneObject>> &objects) {
    ++m_support_generation;
    m_zoom_pivot.reset();
    m_clipboard_ranges.clear();
    m_packed_instances.clear();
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
    for (int index = 0; index < static_cast<int>(objects.size()); ++index) {
        const SceneObject &object = *objects[index];
        if (!object.visible)
            continue;
        prepared_model_selected =
            prepared_model_selected || (object.isModel() && object.selected);
        SceneData scene = object.visual; // QVector storage is implicitly shared.
        scene.minimum = object.displayedMinimum();
        scene.maximum = object.displayedMaximum();
        const auto &preview = previewVertices(object);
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
        if (object.isModel()) {
            m_support_ranges.push_back(liveSupportRange(object, index));
        } else {
            const auto &vertices = object.visual.support_vertices;
            Range range{int(m_support_cpu.size() / 6), int(vertices.size() / 6),
                        index, object.selected, object.display_transform};
            setRangeBounds(range, vertices.constData());
            m_support_cpu += vertices;
            m_support_ranges.push_back(range);
        }

        appendArtwork(object, index);
        cachePackedInstance(object);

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
    }
    appendPreparedGeometry(m_model_ranges, m_model_cpu, m_sliced_model_cpu, prepared_model_selected);
    appendPreparedGeometry(m_support_ranges, m_support_cpu, m_sliced_support_cpu);
    if (!has_bounds) {
        m_minimum = QVector3D(-1.0f, -1.0f, 0.0f);
        m_maximum = QVector3D(1.0f, 1.0f, 1.0f);
    }
    updateGizmoGeometry(objects);
    uploadIfReady();
    update();
}

void PrintView::cacheClipboardRanges(const std::vector<int> &indices) {
    const auto range_at = [](const std::vector<Range> &ranges, int index) {
        const auto found = std::find_if(ranges.begin(), ranges.end(), [index](const auto &range) {
            return range.object_index == index;
        });
        return found != ranges.end() ? *found : Range{};
    };
    m_clipboard_ranges.clear();
    m_clipboard_ranges.reserve(indices.size());
    for (const int index : indices) {
        m_clipboard_ranges.push_back({range_at(m_model_ranges, index),
                                      range_at(m_support_ranges, index),
                                      range_at(m_artwork_ranges, index)});
    }
}

bool PrintView::appendClipboardInstances(const std::vector<std::unique_ptr<SceneObject>> &objects) {
    const auto first = m_exact_models.size();
    if (first > objects.size() || m_clipboard_ranges.size() != objects.size() - first ||
        !m_sliced_model_cpu.isEmpty() || !m_sliced_support_cpu.isEmpty())
        return false;
    for (std::size_t i = 0; i < m_clipboard_ranges.size(); ++i) {
        const auto &ranges = m_clipboard_ranges[i];
        if (objects[first + i]->visible && (ranges.model.object_index < 0 ||
            ranges.supports.object_index < 0 || ranges.artwork.object_index < 0))
            return false;
    }
    m_exact_models.resize(objects.size());
    const auto append = [](std::vector<Range> &ranges, Range copy, int index) {
        copy.object_index = index;
        ranges.push_back(copy);
    };
    for (std::size_t i = 0; i < m_clipboard_ranges.size(); ++i) {
        const int index = int(first + i);
        const auto &object = *objects[index];
        if (!object.visible)
            continue;
        const auto &ranges = m_clipboard_ranges[i];
        append(m_model_ranges, ranges.model, index);
        append(m_support_ranges, ranges.supports, index);
        append(m_artwork_ranges, ranges.artwork, index);
        cachePackedInstance(object);
        m_exact_models[index] = object.visual.model_vertices;
        for (const auto &block : object.visual.model_bounds_blocks)
            m_model_pick_blocks.push_back({block.first, block.count, index, block.minimum,
                                           block.maximum, object.modelDisplayTransform()});
    }
    return true;
}

void PrintView::removeObjectInstances(const std::vector<int> &index_map) {
    // The clipboard can still refer to packed vertices of removed instances.
    const auto remap = [&](auto &items) {
        items.erase(std::remove_if(items.begin(), items.end(), [&](const auto &item) {
            return item.object_index >= 0 && index_map[item.object_index] < 0;
        }), items.end());
        for (auto &item : items)
            if (item.object_index >= 0)
                item.object_index = index_map[item.object_index];
    };
    remap(m_model_ranges);
    remap(m_support_ranges);
    remap(m_artwork_ranges);
    remap(m_model_pick_blocks);
    std::vector<QVector<float>> remaining;
    remaining.reserve(m_exact_models.size());
    for (std::size_t i = 0; i < m_exact_models.size(); ++i)
        if (index_map[i] >= 0)
            remaining.push_back(std::move(m_exact_models[i]));
    m_exact_models = std::move(remaining);
    remapDetailModels(index_map);
}

void PrintView::remapDetailModels(const std::vector<int> &index_map) {
    if (m_detail_generation == m_model_generation) {
        std::vector<DetailModel> retained(m_exact_models.size());
        std::vector<GLuint> removed_buffers;
        for (std::size_t i = 0; i < m_detail_models.size(); ++i) {
            const int index = index_map[i];
            if (index >= 0)
                retained[index] = m_detail_models[i];
            else if (m_detail_models[i].buffer)
                removed_buffers.push_back(m_detail_models[i].buffer);
        }
        if (!removed_buffers.empty() && isValid()) {
            makeCurrent();
            glDeleteBuffers(static_cast<GLsizei>(removed_buffers.size()), removed_buffers.data());
            doneCurrent();
        }
        m_detail_models = std::move(retained);
        ++m_detail_generation;
    }
    // In-flight uploads still refer to the old object indices.
    ++m_model_generation;
}

bool PrintView::restoreObjectInstances(const std::vector<std::unique_ptr<SceneObject>> &previous,
                                       const std::vector<std::unique_ptr<SceneObject>> &objects) {
    std::vector<Range> models, supports, artwork;
    bool repack_supports = false;
    bool repack_artwork = false;
    const PackedInstance empty;
    for (int index = 0; index < static_cast<int>(objects.size()); ++index) {
        const auto &object = *objects[index];
        if (!object.visible)
            continue;
        const auto found = m_packed_instances.find(object.id);
        const auto &packed = found == m_packed_instances.end() ? empty : found->second;
        const auto &preview = previewVertices(object);
        const auto &motion = object.visual.model_motion_vertices;
        const auto &support = supportVertices(object);
        if ((!preview.isEmpty() || !motion.isEmpty()) &&
            (!shareStorage(preview, packed.preview_vertices) || !shareStorage(motion, packed.motion_vertices)))
            return false;

        const auto append = [index](std::vector<Range> &ranges, Range range) {
            range.object_index = index;
            ranges.push_back(range);
        };
        append(models, preview.isEmpty() && motion.isEmpty() ? Range{} : packed.ranges.model);
        append(supports, support.isEmpty() ? Range{} : packed.ranges.supports);
        supports.back().live = object.isModel();
        if (!support.isEmpty() && !shareStorage(support, packed.support_vertices)) {
            if (!object.isModel())
                return false;
            repack_supports = true;
        }
        const bool has_artwork = object.isArtwork() && !object.visual.layers.isEmpty();
        append(artwork, has_artwork ? packed.ranges.artwork : Range{});
        repack_artwork |= has_artwork && !shareStorage(object.visual.layers, packed.artwork_layers);
    }

    m_model_ranges = std::move(models);
    m_support_ranges = std::move(supports);
    m_artwork_ranges = std::move(artwork);
    std::unordered_map<quint64, int> old_indices;
    for (int index = 0; index < static_cast<int>(previous.size()); ++index)
        old_indices.emplace(previous[index]->id, index);
    std::vector<int> index_map(previous.size(), -1);
    std::vector<QVector<float>> exact(objects.size());
    m_model_pick_blocks.clear();
    for (int index = 0; index < static_cast<int>(objects.size()); ++index) {
        const auto &object = *objects[index];
        if (object.visible) {
            exact[index] = object.visual.model_vertices;
            for (const auto &block : object.visual.model_bounds_blocks)
                m_model_pick_blocks.push_back({block.first, block.count, index, block.minimum,
                                               block.maximum, object.modelDisplayTransform()});
        }
        const auto old = old_indices.find(object.id);
        if (old != old_indices.end() && shareStorage(exact[index], m_exact_models[old->second]))
            index_map[old->second] = index;
    }
    m_exact_models = std::move(exact);
    bool same_indices = previous.size() == objects.size();
    for (int index = 0; same_indices && index < static_cast<int>(index_map.size()); ++index)
        same_indices = index_map[index] == index;
    if (!same_indices)
        remapDetailModels(index_map);
    if (repack_artwork)
        setArtwork(objects);
    if (repack_supports)
        setLiveSupports(objects);
    return true;
}

std::optional<QVector<float>> PrintView::cachedSupports(quint64 id, quint64 generation) const {
    if (generation != m_support_generation)
        return std::nullopt;
    const auto found = m_packed_instances.find(id);
    if (found == m_packed_instances.end() || found->second.ranges.supports.object_index < 0)
        return std::nullopt;
    return found->second.support_vertices;
}

void PrintView::updateObjectTransforms(
    const std::vector<std::unique_ptr<SceneObject>> &objects) {
    m_zoom_pivot.reset();
    std::vector<QMatrix4x4> model_transforms;
    model_transforms.reserve(objects.size());
    for (const auto &object : objects)
        model_transforms.push_back(object->modelDisplayTransform());
    const auto update_ranges = [&](std::vector<Range> &ranges) {
        for (Range &range : ranges) {
            if (range.object_index < 0 || range.object_index >= static_cast<int>(objects.size()))
                continue;
            const SceneObject &object = *objects[range.object_index];
            range.selected = object.selected;
            range.transform = range.live ? object.liveSupportTransform() :
                (&ranges == &m_model_ranges ? model_transforms[range.object_index] : object.display_transform);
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
            block.transform = model_transforms[block.object_index];
    }

    m_pick_bounds.assign(objects.size(), {});
    bool has_bounds = false;
    for (int index = 0; index < static_cast<int>(objects.size()); ++index) {
        const SceneObject &object = *objects[index];
        if (!object.visible)
            continue;
        const auto &scene = object.visual;
        const bool object_has_bounds = !scene.model_vertices.isEmpty() ||
                                       !scene.support_vertices.isEmpty() ||
                                       !scene.layers.isEmpty();
        if (!object_has_bounds)
            continue;
        const auto minimum = object.displayedMinimum();
        const auto maximum = object.displayedMaximum();
        m_pick_bounds[index] = {minimum, maximum, true, object.selected};
        if (!has_bounds) {
            m_minimum = minimum;
            m_maximum = maximum;
            has_bounds = true;
        } else {
            m_minimum.setX(std::min(m_minimum.x(), minimum.x()));
            m_minimum.setY(std::min(m_minimum.y(), minimum.y()));
            m_minimum.setZ(std::min(m_minimum.z(), minimum.z()));
            m_maximum.setX(std::max(m_maximum.x(), maximum.x()));
            m_maximum.setY(std::max(m_maximum.y(), maximum.y()));
            m_maximum.setZ(std::max(m_maximum.z(), maximum.z()));
        }
    }
    if (!has_bounds) {
        m_minimum = QVector3D(-1.0f, -1.0f, 0.0f);
        m_maximum = QVector3D(1.0f, 1.0f, 1.0f);
    }
    updateGizmoGeometry(objects);
    update();
}

void PrintView::updateLiveSupportVisibility(const std::vector<std::unique_ptr<SceneObject>> &objects) {
    for (Range &range : m_support_ranges) {
        if (range.live && range.object_index >= 0 && range.object_index < static_cast<int>(objects.size())) {
            const auto &object = *objects[range.object_index];
            range.visible = object.visible && object.live_valid;
        }
    }
    update();
}

void PrintView::updateGizmoGeometry(const std::vector<std::unique_ptr<SceneObject>> &objects) {
    std::vector<std::pair<QVector3D, float>> bounds;
    m_gizmo_center = {};
    m_gizmo_radius = 0.0f;
    for (std::size_t index = 0; index < objects.size(); ++index) {
        const auto &object = *objects[index];
        if (!m_pick_bounds[index].valid || !object.selected || !object.editable)
            continue;
        // A pivot attached to the source geometry stays put under rotation.
        // The centre and diagonal of a world-aligned box generally change.
        const auto minimum = object.visual.source_minimum;
        const auto maximum = object.visual.source_maximum;
        const auto half = (maximum - minimum) * 0.5f;
        const auto transform = object.modelDisplayTransform();
        const QVector3D center = transform.map((minimum + maximum) * 0.5f);
        float radius_squared = 0.0f;
        for (int corner = 0; corner < 8; ++corner) {
            const QVector3D offset(corner & 1 ? half.x() : -half.x(),
                                   corner & 2 ? half.y() : -half.y(),
                                   corner & 4 ? half.z() : -half.z());
            radius_squared = std::max(radius_squared, transform.mapVector(offset).lengthSquared());
        }
        bounds.emplace_back(center, std::sqrt(radius_squared));
        m_gizmo_center += center;
    }
    if (bounds.empty())
        return;
    m_gizmo_center /= float(bounds.size());
    for (const auto &[center, radius] : bounds)
        m_gizmo_radius = std::max(m_gizmo_radius, (center - m_gizmo_center).length() + radius);
    m_gizmo_radius += std::max(1.0f, m_gizmo_radius * 0.10f);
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
    if (include_platform && showRotationRings()) {
        const float radius = rotationRingRadius();
        const QVector3D extents(radius, radius, radius);
        const auto &center = rotationRingCenter();
        include(center - extents, center + extents);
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

std::optional<QPointF> PrintView::platePositionAt(const QPointF &position) const {
    QVector3D origin, direction;
    if (!QRectF(rect()).contains(position) ||
        !screenRay(position, currentMvp(true), origin, direction) || std::abs(direction.z()) < 1.0e-6f)
        return std::nullopt;
    const float distance = -origin.z() / direction.z();
    if (distance < 0.0f)
        return std::nullopt;
    const auto point = (origin + direction * distance).toPointF();
    if (std::abs(point.x()) > m_build_volume.x() * 0.5 || std::abs(point.y()) > m_build_volume.y() * 0.5)
        return std::nullopt;
    return point;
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
    const bool moving = m_camera_idle.isActive() || (m_dragging_object && m_moved);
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

void PrintView::clearLiveSupportBuffers() {
    for (auto &[vertices, support] : m_live_support_buffers)
        if (support.buffer)
            glDeleteBuffers(1, &support.buffer);
    m_live_support_buffers.clear();
}

void PrintView::releaseDetailContext() {
    makeCurrent();
    m_detail_uploader.reset();
    clearDetailModels();
    clearLiveSupportBuffers();
    doneCurrent();
}

void PrintView::updateDetailModels(const std::vector<int> &details, std::vector<ModelDraw> &draws) {
    if (m_detail_generation != m_model_generation) {
        clearDetailModels();
        m_detail_generation = m_model_generation;
    }
    m_detail_models.resize(m_exact_models.size());
    if (!m_detail_uploader)
        return;
    if (const auto result = m_detail_uploader->takeResult()) {
        if (!result->live_vertices.isEmpty()) {
            const auto found = m_live_support_buffers.find(result->live_vertices.constData());
            if (found != m_live_support_buffers.end()) {
                auto &support = found->second;
                support.buffer = result->buffer;
                support.uploaded = result->count;
                support.failed = !result->buffer;
            } else if (result->buffer) {
                glDeleteBuffers(1, &result->buffer);
            }
        } else if (result->generation == m_detail_generation) {
            m_detail_models[result->index] = {result->buffer, result->count, m_detail_frame, result->count};
        } else if (result->buffer) {
            glDeleteBuffers(1, &result->buffer);
        }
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
    target.count = count;
    if (!uploadMeshChunk(target.buffer, vertices, target.uploaded))
        target = {0, count, m_detail_frame, count};
}

bool PrintView::uploadMeshChunk(GLuint &buffer, const QVector<float> &vertices, int &uploaded) {
    // The widget context also draws the viewport. Check this upload without
    // treating an error left by an earlier draw as a failed buffer transfer.
    while (const GLenum error = glGetError()) {
        if (error == GL_CONTEXT_LOST)
            return false;
    }
    if (!buffer) {
        glGenBuffers(1, &buffer);
        glBindBuffer(GL_ARRAY_BUFFER, buffer);
        glBufferData(GL_ARRAY_BUFFER, vertices.size() * sizeof(float), nullptr, GL_STATIC_DRAW);
    } else {
        glBindBuffer(GL_ARRAY_BUFFER, buffer);
    }
    const int count = std::min(upload_chunk_vertices, int(vertices.size() / 6) - uploaded);
    glBufferSubData(GL_ARRAY_BUFFER, uploaded * vertex_stride, count * vertex_stride,
                    vertices.constData() + uploaded * 6);
    glBindBuffer(GL_ARRAY_BUFFER, 0);
    uploaded += count;
    m_detail_upload_timer.start();
    if (glGetError() == GL_NO_ERROR)
        return true;
    glDeleteBuffers(1, &buffer);
    buffer = 0;
    return false;
}

void PrintView::updateLiveSupportBuffers(std::vector<const Range *> &draws) {
    for (auto &[vertices, support] : m_live_support_buffers)
        support.retained = false;
    for (const auto &range : m_support_ranges) {
        if (range.live_vertices.isEmpty())
            continue;
        auto [found, added] = m_live_support_buffers.try_emplace(range.live_vertices.constData());
        if (added)
            found->second.vertices = range.live_vertices;
        found->second.retained = true;
    }
    for (const auto &clipboard : m_clipboard_ranges) {
        const auto found = m_live_support_buffers.find(clipboard.supports.live_vertices.constData());
        if (found != m_live_support_buffers.end())
            found->second.retained = true;
    }
    for (auto item = m_live_support_buffers.begin(); item != m_live_support_buffers.end();) {
        if (item->second.retained) {
            ++item;
        } else {
            if (item->second.buffer)
                glDeleteBuffers(1, &item->second.buffer);
            item = m_live_support_buffers.erase(item);
        }
    }

    LiveSupportBuffer *next = nullptr;
    draws.erase(std::remove_if(draws.begin(), draws.end(), [&](const Range *range) {
        if (!range->live)
            return false;
        auto &support = m_live_support_buffers.at(range->live_vertices.constData());
        if (support.buffer && support.uploaded == range->count)
            return false;
        if (!next && !support.failed)
            next = &support;
        return true;
    }), draws.end());
    if (!next || !m_detail_uploader)
        return;
    const auto status = m_detail_uploader->status();
    if (status == DetailUploader::Status::Idle) {
        m_detail_uploader->submit({0, 0, next->vertices, true});
    } else if (status == DetailUploader::Status::Unavailable && !m_detail_upload_timer.isActive()) {
        // On platforms without shared OpenGL, upload one chunk per frame.
        next->failed = !uploadMeshChunk(next->buffer, next->vertices, next->uploaded);
    }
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
    const bool changing_shape = m_dragging_object && m_moved &&
        (m_drag_mode == GizmoMode::Scale ||
         (m_drag_mode == GizmoMode::Rotate &&
          (m_drag_rotation_axis.x() != 0.0f || m_drag_rotation_axis.y() != 0.0f)));
    for (const Range &range : m_support_ranges) {
        if (!range.visible || range.count == 0 || (range.live && use_prepared_supports))
            continue;
        if (range.live && range.selected && changing_shape)
            continue;
        QRectF screen;
        const bool projected = projectBounds(range.minimum, range.maximum, range.transform, mvp, screen);
        if (projected ? viewport.intersects(screen.adjusted(-0.5, -0.5, 0.5, 0.5))
                      : inViewCone(mvp * range.transform, range.minimum, range.maximum))
            support_draws.push_back(&range);
    }
    updateLiveSupportBuffers(support_draws);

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
            const GLuint id = range->live
                ? m_live_support_buffers.at(range->live_vertices.constData()).buffer
                : buffer.bufferId();
            drawRange(id, range->first, range->count,
                      range->selected ? selection_colour : normal_colour,
                      GL_TRIANGLES, alpha, range->transform);
        }
    };

    const bool support_visible = support_alpha > 0.001f && !support_draws.empty();
    const bool model_visible = model_alpha > 0.001f && !model_draws.empty();
    const bool translucent = (model_visible && model_alpha < 0.999f) ||
                             (support_visible && support_alpha < 0.999f);
    bool motion_preview = false;
    if (translucent && support_visible && !use_prepared_supports &&
        (m_camera_idle.isActive() || (m_dragging_object && m_moved))) {
        qsizetype vertices = 0;
        for (const auto *range : support_draws)
            vertices += range->count;
        if (model_visible)
            for (const auto &draw : model_draws)
                vertices += draw.count;
        motion_preview = vertices > 750'000;
    }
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
        if (!motion_preview) {
            if (support_visible)
                classify(m_support_vbo, support_is_front, false);
            if (model_visible)
                classify(m_model_vbo, model_is_front, true);
            glClear(GL_DEPTH_BUFFER_BIT);
        }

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
        if (motion_preview) {
            // Resolve one surface per mesh group while moving. This keeps
            // supports visible through the model and avoids processing inner
            // walls and both depth orders on every motion frame.
            resolve_surface(m_support_vbo, support_alpha, support_colour, 0, false);
            if (model_visible) {
                glDepthMask(GL_TRUE);
                glClear(GL_DEPTH_BUFFER_BIT);
                resolve_surface(m_model_vbo, model_alpha, model_colour, 0, true);
            }
        } else {
            // Back surfaces first, selected independently for pixels where
            // the other mesh won the depth classification, then front surfaces.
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
    if (m_gizmo_mode == GizmoMode::Scale && !m_slice_overlay &&
        m_gizmo_radius > 0.0f && !m_zoom_box_enabled) {
        m_program.setUniformValue("mvp", guide_mvp);
        m_program.setUniformValue("light_amount", 0.0f);
        glDisable(GL_DEPTH_TEST);
        QMatrix4x4 gizmo;
        gizmo.translate(m_gizmo_center);
        gizmo.scale(std::min(m_build_volume.x(), m_build_volume.y()) * 0.08f);
        glLineWidth(2.0f);
        for (int axis = 0; axis < 3; ++axis)
            drawRange(m_gizmo_vbo, axis * 2, 2, axis_colours[axis], GL_LINES, 1.0f, gizmo);
        glEnable(GL_DEPTH_TEST);
    }
    m_vao.release();
    glBindBuffer(GL_ARRAY_BUFFER, 0);
    m_program.release();
    const bool rings = showRotationRings();
    const bool feedback = m_dragging_object && m_drag_mode != GizmoMode::Move;
    if (!rings && !m_box_selecting && !m_zoom_box_dragging && !feedback)
        return;
    QPainter painter(this);
    painter.setRenderHint(QPainter::Antialiasing);
    if (rings)
        drawRotationRings(painter, guide_mvp);
    if (m_box_selecting || m_zoom_box_dragging) {
        const bool crossing = m_selection_rect.width() >= 0.0;
        const QRectF rectangle = m_selection_rect.normalized();
        const QColor colour = m_zoom_box_dragging ? QColor(240, 187, 80)
            : crossing ? QColor(55, 185, 255) : QColor(92, 230, 135);
        painter.setPen(QPen(colour, 1.0));
        painter.setBrush(QColor(colour.red(), colour.green(), colour.blue(), 38));
        painter.drawRect(rectangle);
    } else if (feedback) {
        const QString text = m_drag_mode == GizmoMode::Rotate
            ? QString::number(m_drag_angle_total, 'f', 1) + QStringLiteral("°")
            : QStringLiteral("×") + QString::number(m_drag_scale, 'f', 3);
        const qreal w = painter.fontMetrics().horizontalAdvance(text) + 16;
        const qreal h = painter.fontMetrics().height() + 8;
        const QRectF badge(std::clamp(m_last_mouse.x() + 14.0, 4.0, std::max(4.0, width() - w - 4.0)),
                           std::clamp(m_last_mouse.y() + 16.0, 4.0, std::max(4.0, height() - h - 4.0)),
                           w, h);
        painter.setPen(QColor(113, 133, 156));
        painter.setBrush(QColor(20, 28, 42, 240));
        painter.drawRoundedRect(badge, 4.0, 4.0);
        painter.setPen(Qt::white);
        painter.drawText(badge, Qt::AlignCenter, text);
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

int PrintView::pickModel(const QVector3D &origin, const QVector3D &direction, QVector3D *hit,
                         QVector3D *normal) const {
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
                if (normal) {
                    const auto a = vertexAt(vertices, vertex);
                    const auto b = block.transform.mapVector(vertexAt(vertices, vertex + 1) - a);
                    const auto c = block.transform.mapVector(vertexAt(vertices, vertex + 2) - a);
                    *normal = QVector3D::normal(b, c);
                    if (block.transform.determinant() < 0.0f)
                        *normal = -*normal;
                }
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

bool PrintView::showRotationRings() const {
    return m_gizmo_radius > 0.0f && m_gizmo_mode != GizmoMode::Scale &&
           !m_slice_overlay && !m_zoom_box_enabled;
}

const QVector3D &PrintView::rotationRingCenter() const {
    return m_dragging_object && m_drag_mode == GizmoMode::Rotate ? m_drag_plane_point : m_gizmo_center;
}

float PrintView::rotationRingRadius() const {
    if (m_dragging_object && m_drag_mode == GizmoMode::Rotate)
        return m_drag_ring_radius;
    return std::max(m_gizmo_radius, 24.0f * unitsPerPixelAtDepth(cameraDepthAt(m_gizmo_center)));
}

std::optional<QPointF> PrintView::projectRingPoint(const QVector4D &clip) const {
    if (clip.w() <= 0.0f || std::abs(clip.z()) > clip.w())
        return std::nullopt;
    return QPointF((clip.x() / clip.w() * 0.5 + 0.5) * width(),
                   (0.5 - clip.y() / clip.w() * 0.5) * height());
}

void PrintView::drawRotationRings(QPainter &painter, const QMatrix4x4 &mvp) const {
    const auto &center = rotationRingCenter();
    const float radius = rotationRingRadius();
    const int highlighted = m_drag_ring ? m_drag_ring->axis : m_hovered_ring;
    for (int axis = m_rotation_z_only ? 2 : 0; axis < 3; ++axis) {
        QPainterPath path;
        bool previous_visible = false;
        for (const auto &unit : rotation_rings[axis]) {
            const auto point = projectRingPoint(mvp * QVector4D(center + radius * unit, 1.0f));
            if (point) {
                if (previous_visible)
                    path.lineTo(*point);
                else
                    path.moveTo(*point);
            }
            previous_visible = point.has_value();
        }
        const bool active = axis == highlighted;
        const auto colour = active
            ? axis_colours[axis] * 0.75f + QVector3D(0.25f, 0.25f, 0.25f) : axis_colours[axis];
        painter.setPen(QPen(QColor::fromRgbF(colour.x(), colour.y(), colour.z()),
                            active ? 6.0 : 4.5, Qt::SolidLine, Qt::RoundCap, Qt::RoundJoin));
        painter.drawPath(path);
    }
}

std::optional<PrintView::RingHit> PrintView::pickRotationRing(const QPointF &position) const {
    if (!showRotationRings() || !QRectF(rect()).contains(position))
        return std::nullopt;
    const auto mvp = currentMvp(true);
    const float radius = rotationRingRadius();
    const auto &center = rotationRingCenter();
    double nearest = ring_hit_distance;
    float front = std::numeric_limits<float>::infinity();
    std::optional<RingHit> hit;
    for (int axis = m_rotation_z_only ? 2 : 0; axis < 3; ++axis) {
        std::optional<QPointF> previous;
        float previous_depth = 0.0f;
        for (const auto &unit : rotation_rings[axis]) {
            const auto clip = mvp * QVector4D(center + radius * unit, 1.0f);
            const auto point = projectRingPoint(clip);
            if (point && previous) {
                const auto span = *point - *previous;
                const double length = std::hypot(span.x(), span.y());
                if (length > 0.1) {
                    const QPointF tangent = span / length;
                    const double along = std::clamp(QPointF::dotProduct(position - *previous, tangent),
                                                    0.0, length);
                    const auto offset = position - (*previous + tangent * along);
                    const double distance = std::hypot(offset.x(), offset.y());
                    const float depth = previous_depth + (clip.w() - previous_depth) * float(along / length);
                    if (distance < ring_hit_distance &&
                        (distance < nearest - 0.25 || (std::abs(distance - nearest) <= 0.25 && depth < front))) {
                        nearest = distance;
                        front = depth;
                        hit = RingHit{axis, tangent, std::min(2.0f, 360.0f / (ring_segments * float(length)))};
                    }
                }
            }
            previous = point;
            previous_depth = clip.w();
        }
    }
    return hit;
}

void PrintView::beginObjectDrag(const QPointF &position, const std::optional<RingHit> &ring) {
    m_drag_ring_radius = rotationRingRadius();
    m_dragging_object = true;
    m_drag_mode = ring ? GizmoMode::Rotate : m_gizmo_mode;
    m_drag_ring = ring;
    m_drag_angle_total = 0.0f;
    m_drag_scale = 1.0f;
    m_drag_emitted_move = {};
    m_drag_plane_point = m_gizmo_center;
    const auto mvp = currentMvp(true);
    m_gizmo_screen_center = projectPoint(m_drag_plane_point, mvp);
    const auto radial = position - m_gizmo_screen_center;
    const double radius = std::hypot(radial.x(), radial.y());
    m_drag_screen_rotation = radius >= rotation_dead_zone;
    m_drag_last_angle = std::atan2(-radial.y(), radial.x());
    m_drag_unproject_valid = false;
    if (ring || m_drag_mode == GizmoMode::Move) {
        bool invertible = false;
        m_drag_inverse_mvp = mvp.inverted(&invertible);
        m_drag_plane_normal = {};
        m_drag_plane_normal[ring ? ring->axis : 2] = 1.0f;
        const auto eye = m_camera_target - cameraForward() * cameraDistance();
        const float facing = std::abs(QVector3D::dotProduct(
            (eye - m_drag_plane_point).normalized(), m_drag_plane_normal));
        m_drag_unproject_valid = invertible && (!ring || facing >= 0.12f) &&
            unprojectToDragPlane(position, m_drag_start_world);
    }
    if (ring) {
        m_drag_rotation_axis = m_drag_plane_normal;
        const auto start = m_drag_start_world - m_drag_plane_point;
        m_drag_last_angle = std::atan2(start[(ring->axis + 2) % 3], start[(ring->axis + 1) % 3]);
    } else if (m_drag_mode == GizmoMode::Rotate) {
        const auto toward_camera = -cameraForward();
        m_drag_rotation_axis = m_rotation_z_only
            ? QVector3D(0.0f, 0.0f, std::copysign(1.0f, toward_camera.z())) : toward_camera;
    } else if (m_drag_mode == GizmoMode::Scale) {
        m_drag_scale_reference = std::max(32.0, radius);
        m_drag_scale_direction = radius >= rotation_dead_zone ? radial / radius : QPointF();
        m_drag_minimum_scale = m_minimum_scale_factor;
        m_drag_maximum_scale = m_maximum_scale_factor;
    }
    update();
}

void PrintView::updateObjectDrag(const QPointF &position) {
    if (!m_transform_handler || !std::isfinite(position.x()) || !std::isfinite(position.y()))
        return;
    if (m_drag_mode == GizmoMode::Move) {
        QVector3D world;
        QVector3D total;
        if (m_drag_unproject_valid && unprojectToDragPlane(position, world)) {
            total = world - m_drag_start_world;
        } else {
            const QPointF screen = position - m_press_mouse;
            QVector3D forward = cameraForward();
            forward.setZ(0.0f);
            total = (cameraRight() * float(screen.x()) + forward.normalized() * float(-screen.y())) *
                    worldUnitsPerPixel();
        }
        total.setZ(0.0f);
        if (m_grid_snap_enabled) {
            total.setX(std::round(total.x() / m_grid_snap_step) * m_grid_snap_step);
            total.setY(std::round(total.y() / m_grid_snap_step) * m_grid_snap_step);
        }
        const auto increment = total - m_drag_emitted_move;
        if (!increment.isNull()) {
            m_transform_handler(m_drag_mode, increment, 0.0f, m_drag_plane_point);
            m_drag_emitted_move = total;
        }
        return;
    }
    if (m_drag_mode == GizmoMode::Rotate) {
        float increment = 0.0f;
        if (m_drag_ring && m_drag_unproject_valid) {
            QVector3D world;
            if (!unprojectToDragPlane(position, world))
                return;
            const int axis = m_drag_ring->axis;
            const auto radial = world - m_drag_plane_point;
            if (radial.lengthSquared() < m_drag_ring_radius * m_drag_ring_radius * 0.01f)
                return;
            const float angle = std::atan2(radial[(axis + 2) % 3], radial[(axis + 1) % 3]);
            increment = qRadiansToDegrees(std::remainder(angle - m_drag_last_angle, 2.0f * float(M_PI)));
            m_drag_last_angle = angle;
        } else if (m_drag_ring) {
            increment = QPointF::dotProduct(position - m_last_mouse, m_drag_ring->tangent) *
                        m_drag_ring->degrees_per_pixel;
        } else if (m_drag_screen_rotation) {
            const auto radial = position - m_gizmo_screen_center;
            if (std::hypot(radial.x(), radial.y()) < rotation_dead_zone)
                return;
            const float angle = std::atan2(-radial.y(), radial.x());
            increment = qRadiansToDegrees(std::remainder(angle - m_drag_last_angle, 2.0f * float(M_PI)));
            m_drag_last_angle = angle;
        } else {
            increment = float(position.x() - m_last_mouse.x()) * 0.5f;
        }
        if (increment != 0.0f) {
            m_drag_angle_total += increment;
            m_transform_handler(m_drag_mode, m_drag_rotation_axis, increment, m_drag_plane_point);
        }
    } else {
        // The mouse remains grabbed outside the viewport. Keep the last valid
        // factor there, and use the gesture's original point for every update.
        if (!QRectF(rect()).contains(position))
            return;
        const auto displacement = position - m_press_mouse;
        if (m_drag_scale_direction.isNull()) {
            const double length = std::hypot(displacement.x(), displacement.y());
            if (length < 1.0)
                return;
            m_drag_scale_direction = displacement / length;
        }
        const auto projected = QPointF::dotProduct(displacement, m_drag_scale_direction);
        const float factor = std::clamp(1.0f + float(projected) / m_drag_scale_reference,
                                        m_drag_minimum_scale, m_drag_maximum_scale);
        if (factor != m_drag_scale) {
            const float ratio = factor / m_drag_scale;
            m_drag_scale = factor;
            m_transform_handler(m_drag_mode, {}, ratio, m_drag_plane_point);
        }
    }
}

void PrintView::finishObjectDrag() {
    if (!m_dragging_object)
        return;
    m_dragging_object = false;
    m_drag_ring.reset();
    m_pick_on_rotate_click = false;
    if (m_transform_finished_handler)
        m_transform_finished_handler();
    update();
}

bool PrintView::event(QEvent *event) {
    if (event->type() == QEvent::UngrabMouse || event->type() == QEvent::WindowDeactivate)
        finishObjectDrag();
    return QOpenGLWidget::event(event);
}

void PrintView::leaveEvent(QEvent *event) {
    if (m_hovered_ring >= 0) {
        m_hovered_ring = -1;
        update();
    }
    QOpenGLWidget::leaveEvent(event);
}

void PrintView::setPunchHandler(PunchHandler handler) {
    m_punch_handler = std::move(handler);
    setCursor(m_punch_handler ? Qt::CrossCursor : Qt::ArrowCursor);
}

void PrintView::mousePressEvent(QMouseEvent *event) {
    if (m_dragging_object || !std::isfinite(event->position().x()) || !std::isfinite(event->position().y()))
        return;
    m_last_mouse = m_press_mouse = event->position();
    m_moved = false;
    m_pan_depth.reset();
    if (m_punch_handler && event->button() == Qt::LeftButton)
        return;
    if (m_zoom_box_enabled && event->button() == Qt::LeftButton) {
        m_zoom_box_dragging = true;
        m_selection_rect = QRectF(m_press_mouse, m_press_mouse);
        update();
        return;
    }
    const bool left = event->button() == Qt::LeftButton;
    const bool transform = left && !(event->modifiers() & (Qt::ControlModifier | Qt::ShiftModifier));
    if (transform && showRotationRings()) {
        const auto ring = pickRotationRing(event->position());
        if (ring || m_gizmo_mode == GizmoMode::Rotate) {
            m_pick_on_rotate_click = !ring;
            beginObjectDrag(event->position(), ring);
            return;
        }
    }
    if (event->button() == Qt::MiddleButton)
        m_orbit_pivot = orbitPivot(event->position());
    const int pressed_object = left ? pickObject(event->position()) : -1;
    if (pressed_object >= 0 && m_selection_handler)
        m_selection_handler(pressed_object, event->modifiers());
    if (left && pressed_object < 0 && !m_slice_overlay) {
        m_box_selecting = true;
        m_selection_rect = QRectF(m_press_mouse, m_press_mouse);
        m_selection_modifiers = event->modifiers();
        update();
    }
    if (pressed_object >= 0 && transform && m_gizmo_radius > 0.0f)
        beginObjectDrag(event->position(), std::nullopt);
}

void PrintView::mouseMoveEvent(QMouseEvent *event) {
    if (!std::isfinite(event->position().x()) || !std::isfinite(event->position().y()))
        return;
    const QPointF delta = event->position() - m_last_mouse;
    m_moved = m_moved || (event->position() - m_press_mouse).manhattanLength() > 3.0;
    if ((m_box_selecting || m_zoom_box_dragging) && (event->buttons() & Qt::LeftButton)) {
        m_selection_rect = QRectF(m_press_mouse, event->position());
        update();
    } else if (m_dragging_object) {
        if (!(event->buttons() & Qt::LeftButton))
            finishObjectDrag();
        else if (m_moved)
            updateObjectDrag(event->position());
        if (m_drag_mode != GizmoMode::Move)
            update();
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
        } else if (event->buttons() == Qt::NoButton) {
            const auto ring = pickRotationRing(event->position());
            const int axis = ring ? ring->axis : -1;
            if (axis != m_hovered_ring) {
                m_hovered_ring = axis;
                update();
            }
        }
    }
    m_last_mouse = event->position();
}

void PrintView::mouseReleaseEvent(QMouseEvent *event) {
    if (m_punch_handler && event->button() == Qt::LeftButton) {
        if ((event->position() - m_press_mouse).manhattanLength() <= 3.0) {
            QVector3D origin, direction, contact, normal;
            if (screenRay(event->position(), currentMvp(), origin, direction)) {
                const int index = pickModel(origin, direction, &contact, &normal);
                if (index >= 0 && !normal.isNull()) {
                    const auto handler = m_punch_handler;
                    handler(index, contact, normal);
                }
            }
        }
        return;
    }
    if (m_dragging_object && event->button() == Qt::LeftButton) {
        m_moved = m_moved || (event->position() - m_press_mouse).manhattanLength() > 3.0;
        if (m_moved && event->position() != m_last_mouse)
            updateObjectDrag(event->position());
        const bool pick = m_pick_on_rotate_click && !m_moved;
        finishObjectDrag();
        if (pick && m_selection_handler)
            m_selection_handler(pickObject(event->position()), event->modifiers());
        return;
    }
    if (m_zoom_box_dragging && event->button() == Qt::LeftButton) {
        m_zoom_box_dragging = false;
        zoomToRectangle(QRectF(m_press_mouse, event->position()));
        update();
        return;
    }
    if (event->button() == Qt::MiddleButton)
        m_orbit_pivot.reset();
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
}

void PrintView::wheelEvent(QWheelEvent *event) {
    if (m_dragging_object)
        return;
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

PrintView::Range PrintView::liveSupportRange(const SceneObject &object, int index) {
    Range range{0, int(object.live_supports.size() / 6), index, object.selected,
                object.liveSupportTransform(), object.live_valid, true};
    range.minimum = object.live_support_minimum;
    range.maximum = object.live_support_maximum;
    range.live_vertices = object.live_supports;
    return range;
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
    for (int axis = 0; axis < 3; ++axis) {
        QVector3D endpoint;
        endpoint[axis] = 1.0f;
        appendLine(m_gizmo_cpu, {}, endpoint);
    }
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
