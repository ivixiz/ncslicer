#pragma once

#include "scene.hpp"

#include <QWidget>
#include <QJsonObject>
#include <QImage>
#include <QTransform>

#include <optional>

class SupportPreview final : public QWidget {
public:
    explicit SupportPreview(QWidget *parent = nullptr);

    void setSettings(const SupportSettings &settings, const QByteArray &json);
    void setFocusedParameter(const QWidget *editor, const QString &label, const QString &region);
    bool ready() const { return !m_running && m_error.isEmpty() && !m_geometry.isEmpty(); }
    QString error() const { return m_error; }
    QJsonObject geometry() const { return m_geometry; }

protected:
    void paintEvent(QPaintEvent *event) override;

private:
    SupportSettings m_settings;
    const QWidget *m_focused_editor = nullptr;
    QString m_focused_parameter;
    QString m_region;
    QString m_framed_region;
    std::optional<QRectF> m_detail_frame;
    QByteArray m_requested;
    QByteArray m_rendered;
    QJsonObject m_geometry;
    QImage m_solid_cache;
    QTransform m_projection_to_viewport;
    QString m_error;
    bool m_running = false;
    void generate();
};
