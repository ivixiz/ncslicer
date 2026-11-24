#pragma once

#include "scene.hpp"

#include <QWidget>
#include <QJsonObject>
#include <QImage>

class SupportPreview final : public QWidget {
public:
    explicit SupportPreview(QWidget *parent = nullptr);

    void setSettings(const SupportSettings &settings, const QByteArray &json);
    void setFocusedParameter(const QString &parameter);
    bool ready() const { return !m_running && m_error.isEmpty() && !m_geometry.isEmpty(); }
    QString error() const { return m_error; }
    QJsonObject geometry() const { return m_geometry; }

protected:
    void paintEvent(QPaintEvent *event) override;

private:
    SupportSettings m_settings;
    QString m_focused_parameter;
    QByteArray m_requested;
    QByteArray m_rendered;
    QJsonObject m_geometry;
    QImage m_solid_cache;
    QString m_error;
    bool m_running = false;
    void generate();
};
