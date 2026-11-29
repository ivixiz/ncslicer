#include "live_slicer.hpp"
#include "support_engine.hpp"
#include <QCoreApplication>
#include <QPointer>
#include <QTemporaryDir>
#include <QThreadPool>
#include <algorithm>
#include <atomic>
#ifdef Q_OS_LINUX
#include <sys/resource.h>
#endif

namespace {
QThreadPool &livePreviewPool() {
    static auto pool = [] {
        auto result = std::make_unique<QThreadPool>();
        result->setMaxThreadCount(1);
        result->setExpiryTimeout(-1);
        result->setThreadPriority(QThread::LowPriority);
        return result;
    }();
    return *pool;
}
}

struct LiveSlicer::Engine {
    using Create = void *(*)();
    using Free = void (*)(void *);
    using Revision = void (*)(void *, quint64);
    using Calculate = const char *(*)(void *, const char *);
    void *handle = nullptr;
    Free free = nullptr;
    Revision revision = nullptr;
    Calculate calculate = nullptr;
    Calculate slice = nullptr;
    std::atomic<quint64> current_revision{0};
    Engine() {
        auto &library = supportEngineLibrary();
        const auto create = reinterpret_cast<Create>(library.resolve("anycubic_live_create"));
        free = reinterpret_cast<Free>(library.resolve("anycubic_live_free"));
        revision = reinterpret_cast<Revision>(library.resolve("anycubic_live_revision"));
        calculate = reinterpret_cast<Calculate>(library.resolve("anycubic_live_calculate"));
        slice = reinterpret_cast<Calculate>(library.resolve("anycubic_live_slice"));
        if (create && free && revision && calculate) handle = create();
    }
    ~Engine() { if (handle) free(handle); }
    void setRevision(quint64 next) {
        current_revision.store(next, std::memory_order_relaxed);
        if (handle) revision(handle, next);
    }
};

LiveSlicer::LiveSlicer(QObject *parent) : QObject(parent), m_engine(std::make_shared<Engine>()) {
    // Start the dedicated worker before the first edit schedules a preview.
    livePreviewPool().start([] {
#ifdef Q_OS_LINUX
        // Linux niceness is per thread. Rayon and Wine inherit it when this
        // worker starts them. Full Slice uses its own, normal-priority queue.
        constexpr int preview_nice = 8;
        if (getpriority(PRIO_PROCESS, 0) < preview_nice)
            setpriority(PRIO_PROCESS, 0, preview_nice);
#endif
    });
    m_timer.setSingleShot(true);
    m_timer.setInterval(220);
    connect(&m_timer, &QTimer::timeout, this, [this] { start(); });
}
LiveSlicer::~LiveSlicer() { cancel(); }

void LiveSlicer::cancel() {
    ++m_revision;
    m_engine->setRevision(m_revision);
    m_timer.stop();
    m_ids.clear();
    m_targets.clear();
    m_models.clear();
    m_build_project = {};
}

void LiveSlicer::submit(std::vector<quint64> ids, std::vector<LiveTarget> targets,
                        std::vector<SceneObject> models, ProjectBuilder build_project) {
    if (ids == m_ids && targets == m_targets)
        return;
    m_ids = std::move(ids);
    m_targets = std::move(targets);
    ++m_revision;
    if (!m_engine->handle) {
        if (status) status("Live: rebuild libanycubicstudio.so (API unavailable)");
        return;
    }
    m_engine->setRevision(m_revision);
    m_models = std::move(models);
    m_build_project = std::move(build_project);
    m_timer.start();
    if (status) status("Live: updating supports…");
}

bool LiveSlicer::canExport() const {
    return m_engine->handle && m_engine->slice;
}

void LiveSlicer::exportSlice(QJsonObject project, QJsonArray ids, const QString &archive,
                             const QString &viewer_output, bool include_viewer_models,
                             std::function<void(ProcessResult, std::optional<SceneData>)> finished) {
    const auto revision = m_revision;
    const QJsonObject request{{"project", project}, {"object_ids", ids},
                              {"revision", qint64(revision)}, {"output", archive},
                              {"viewer_output", viewer_output}, {"include_viewer_models", include_viewer_models}};
    const auto input = QJsonDocument(request).toJson(QJsonDocument::Compact);
    const auto engine = m_engine;
    const QPointer<LiveSlicer> self(this);
    QThreadPool::globalInstance()->start([self, engine, input, viewer_output, include_viewer_models, revision,
                                         finished = std::move(finished)] {
        const auto report = QJsonDocument::fromJson(QByteArray(engine->slice(engine->handle, input.constData()))).object();
        ProcessResult result;
        std::optional<SceneData> scene;
        if (engine->current_revision.load(std::memory_order_relaxed) != revision) {
            result.output = "Slice cancelled.";
        } else if (report.contains("layer_count")) {
            scene.emplace();
            if (loadScene(viewer_output, *scene, result.output)) {
                if (!report.value("viewer_models_included").toBool(include_viewer_models)) {
                    for (const auto &placement : report.value("model_lifts").toArray()) {
                        const auto pair = placement.toArray();
                        scene->prepared_model_lifts.emplace_back(pair.at(0).toInteger(), pair.at(1).toDouble());
                    }
                }
                result.ok = true;
                result.output = QString("Slice: reused supports for %1 model(s), generated %2, "
                                        "reused geometry for %3 · %4 layers · %5 s")
                    .arg(report.value("reused_supports").toInt())
                    .arg(report.value("generated_supports").toInt())
                    .arg(report.value("reused_models").toInt())
                    .arg(report.value("layer_count").toInt())
                    .arg(report.value("elapsed_ms").toDouble() / 1000.0, 0, 'f', 2);
                for (const auto &warning : report.value("warnings").toArray())
                    result.output += '\n' + warning.toString();
            } else {
                scene.reset();
            }
        } else {
            result.output = report.value("error").toString("The slicer did not return a result.");
        }
        QMetaObject::invokeMethod(QCoreApplication::instance(),
            [self, finished, result = std::move(result), scene = std::move(scene)]() mutable {
                if (self) finished(std::move(result), std::move(scene));
            }, Qt::QueuedConnection);
    });
}

void LiveSlicer::start() {
    if (m_running || !m_build_project || !m_engine->handle) return;
    m_running = true;
    const auto revision = m_revision;
    const auto engine = m_engine;
    const QPointer<LiveSlicer> self(this);
    // No QWidget/GL calls in this worker. The shared engine remains alive even
    // if the window closes before the cooperative cancellation checkpoint.
    livePreviewPool().start([self, engine, revision, active = m_ids,
                             models = std::move(m_models),
                             build_project = std::exchange(m_build_project, {})] {
        QTemporaryDir directory(QDir::temp().filePath("anycubic-live-XXXXXX"));
        LiveResult result;
        if (!directory.isValid()) {
            result.metadata = {{"error", "Cannot create live calculation directory"}};
        } else {
            QJsonArray ids, changed;
            for (quint64 id : active)
                ids.append(qint64(id));
            for (const auto &model : models)
                changed.append(qint64(model.id));
            const QJsonObject request{{"project", build_project(active, models)},
                                      {"object_ids", ids}, {"changed_object_ids", changed},
                                      {"revision", qint64(revision)}, {"output_dir", directory.path()}};
            const auto input = QJsonDocument(request).toJson(QJsonDocument::Compact);
            result.metadata = QJsonDocument::fromJson(QByteArray(engine->calculate(engine->handle, input.constData()))).object();
            for (const auto &value : result.metadata.value("objects").toArray()) {
                if (engine->current_revision.load(std::memory_order_relaxed) != revision)
                    break;
                LiveObjectResult object;
                object.metadata = value.toObject();
                object.id = object.metadata.value("id").toInteger();
                const auto path = object.metadata.value("path").toString();
                if (!path.isEmpty()) {
                    SceneData scene;
                    QString error;
                    if (loadScene(path, scene, error)) {
                        object.supports = std::move(scene.support_vertices);
                        object.minimum = scene.minimum;
                        object.maximum = scene.maximum;
                        const auto reference = std::find_if(models.begin(), models.end(),
                            [id = object.id](const SceneObject &model) { return model.id == id; });
                        if (reference != models.end() && reference->rotate.z() != reference->support_rotation_z)
                            object.reference_origin =
                                reference->supportReferenceOrigin(reference->move.toVector2D());
                    } else {
                        object.metadata["error"] = error;
                    }
                }
                result.objects.push_back(std::move(object));
            }
        }
        QMetaObject::invokeMethod(QCoreApplication::instance(), [self, revision, result = std::move(result)]() {
            if (!self) return;
            self->m_running = false;
            if (revision == self->m_revision) {
                self->m_targets.clear();
                self->m_report = result.metadata;
                if (self->completed) self->completed(result);
            } else if (self->m_build_project && !self->m_timer.isActive()) {
                self->start();
            }
        }, Qt::QueuedConnection);
    });
}
