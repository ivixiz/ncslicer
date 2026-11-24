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
    QVector2D minimum;
    QVector2D maximum;
};
struct LiveResult {
    QJsonObject metadata;
    std::vector<LiveObjectResult> objects;
};

// Only metadata crosses the GUI thread on submission. Mesh decoding and Rust
// calculations happen on one worker; a newer revision cancels the old one.
class LiveSlicer final : public QObject {
public:
    explicit LiveSlicer(QObject *parent);
    ~LiveSlicer() override;
    void submit(QJsonObject project, QJsonArray ids, QJsonArray changed_ids);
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
    QJsonObject m_request;
    QJsonObject m_report;
    QByteArray m_key;
    quint64 m_revision = 0;
    bool m_running = false;
    void start();
};
