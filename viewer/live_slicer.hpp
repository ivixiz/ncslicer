#pragma once
#include "scene.hpp"
#include <QObject>
#include <QJsonObject>
#include <QTimer>
#include <functional>
#include <memory>

struct LiveObjectResult {
    quint64 id = 0;
    QJsonObject metadata;
    QVector<float> supports;
    QVector3D minimum;
    QVector3D maximum;
    std::optional<QVector2D> reference_origin;
};
struct LiveResult {
    QJsonObject metadata;
    std::vector<LiveObjectResult> objects;
};

struct LiveTarget {
    quint64 id;
    LiveShapeKey shape;
    QVector2D position;
    std::optional<QVector2D> source;

    bool operator==(const LiveTarget &other) const {
        return std::tie(id, shape, position, source) ==
               std::tie(other.id, other.shape, other.position, other.source);
    }
};

class LiveSlicer final : public QObject {
public:
    using ProjectBuilder = std::function<QJsonObject(const std::vector<quint64> &,
                                                      const std::vector<SceneObject> &)>;
    explicit LiveSlicer(QObject *parent);
    ~LiveSlicer() override;
    void submit(std::vector<quint64> ids, std::vector<LiveTarget> targets,
                std::vector<SceneObject> models, ProjectBuilder build_project);
    void cancel();
    bool canExport() const;
    void exportSlice(QJsonObject project, QJsonArray ids, const QString &archive,
                     const QString &viewer_output, bool include_viewer_models,
                     std::function<void(ProcessResult, std::optional<SceneData>)> finished);
    bool pending() const { return m_running || m_timer.isActive(); }
    QJsonObject lastReport() const { return m_report; }
    std::function<void(const LiveResult &)> completed;
    std::function<void(const QString &)> status;
private:
    struct Engine;
    std::shared_ptr<Engine> m_engine;
    QTimer m_timer;
    std::vector<quint64> m_ids;
    std::vector<LiveTarget> m_targets;
    std::vector<SceneObject> m_models;
    ProjectBuilder m_build_project;
    QJsonObject m_report;
    quint64 m_revision = 0;
    bool m_running = false;
    void start();
};
