#include "support_preview.hpp"
#include "support_engine.hpp"
#include "support_preview_raster.hpp"
#include <QApplication>
#include <QJsonArray>
#include <QPainter>
#include <QPointer>
#include <QPolygonF>
#include <QRunnable>
#include <QThreadPool>
#include <QVector3D>
#include <algorithm>
#include <cmath>

namespace {
QPointF project(QVector3D point) {
    return {point.x() * 0.94 - point.y() * 0.34,
            point.x() * 0.116 + point.y() * 0.32 - point.z() * 0.94};
}

std::optional<QRectF> projectedRegion(const QJsonValue &region) {
    const auto bounds = region.toArray();
    if (bounds.size() != 6)
        return std::nullopt;
    QPolygonF corners;
    for (int i = 0; i < 8; ++i)
        corners << project({float(bounds[i & 1 ? 3 : 0].toDouble()),
                            float(bounds[i & 2 ? 4 : 1].toDouble()),
                            float(bounds[i & 4 ? 5 : 2].toDouble())});
    return corners.boundingRect();
}

QPolygonF contactPlane(float z, float half_x, float half_y, float shift = 0.0f) {
    return {project({-half_x, -half_y, z}), project({half_x + shift, -half_y, z}),
            project({half_x + shift, half_y, z}), project({-half_x, half_y, z})};
}
}

SupportPreview::SupportPreview(QWidget *parent)
    : QWidget(parent, Qt::Tool | Qt::FramelessWindowHint | Qt::WindowDoesNotAcceptFocus) {
    setObjectName("supportShapePreview");
    setAttribute(Qt::WA_ShowWithoutActivating);
    setAttribute(Qt::WA_TranslucentBackground);
    setFocusPolicy(Qt::NoFocus);
    setFixedSize(340, 390);
    hide();
}
void SupportPreview::setSettings(const SupportSettings &settings, const QByteArray &json) {
    m_settings = settings;
    if (m_requested == json) return;
    m_requested = json;
    generate();
}
void SupportPreview::generate() {
    if (m_running || m_requested == m_rendered) return;
    const auto function = supportPreviewFunction();
    if (!function) {
        m_error = "Rebuild libanycubicstudio to enable the support preview.";
        update();
        return;
    }
    m_running = true;
    const QByteArray request = m_requested;
    const QPointer<SupportPreview> guard(this);
    QThreadPool::globalInstance()->start(QRunnable::create([guard, function, request] {
        const QJsonObject result =
            QJsonDocument::fromJson(QByteArray(function(request.constData()))).object();
        QMetaObject::invokeMethod(qApp, [guard, request, result] {
            if (!guard) return;
            guard->m_running = false;
            guard->m_rendered = request;
            if (guard->m_requested == request) {
                guard->m_error = result.value("error").toString();
                guard->m_geometry = result;
                guard->m_solid_cache = {};
                guard->update();
            }
            guard->generate();
        }, Qt::QueuedConnection);
    }));
}
void SupportPreview::setFocusedParameter(const QWidget *editor, const QString &label, const QString &region) {
    if (m_focused_editor == editor && m_focused_parameter == label && m_region == region)
        return;
    m_focused_editor = editor;
    m_focused_parameter = label;
    m_region = region;
    m_detail_frame.reset();
    m_framed_region.clear();
    m_solid_cache = {};
    update();
}
void SupportPreview::paintEvent(QPaintEvent *) {
    QPainter painter(this);
    painter.setRenderHint(QPainter::Antialiasing);
    painter.setPen(QPen(QColor(76,99,132), 1));
    painter.setBrush(QColor(14,20,31,248));
    painter.drawRoundedRect(rect().adjusted(1,1,-1,-1),8,8);
    painter.setPen(QColor(226,234,246));
    painter.drawText(QRectF(14,10,width()-28,20), "Support preview");
    painter.setPen(QColor(142,157,180));
    painter.drawText(QRectF(14,32,width()-28,32), Qt::TextWordWrap, m_focused_parameter);
    if (!m_error.isEmpty() || m_geometry.isEmpty()) {
        painter.drawText(QRectF(20,100,width()-40,100), Qt::TextWordWrap,
                         m_error.isEmpty() ? "Preparing support geometry…" : m_error);
        return;
    }
    const auto model_connection = m_geometry.value("model_connection").toObject();
    const bool local_connection = !model_connection.isEmpty() && (m_region == "bottom" || m_region == "short");
    const auto &sample = local_connection ? model_connection : m_geometry;
    const auto regions = sample.value("regions").toObject();
    const bool missing_holes = m_region.startsWith("hole") &&
        regions.value(m_region).isNull() && !regions.isEmpty();
    const QString framed_region = missing_holes ? QStringLiteral("base_edge") : m_region;
    const auto target = projectedRegion(regions.value(framed_region));
    const float height = sample.value("height").toDouble();
    const float shift = sample.value("shift").toDouble();
    const auto roof = local_connection ? contactPlane(height, 4.0f, 4.0f)
                                       : contactPlane(height, 12.0f, 10.0f, shift);
    const QRectF viewport(14, 68, width() - 28, 253);
    const double supersampling = std::max(2.0, devicePixelRatioF());
    const QSize render_size(qCeil(viewport.width() * supersampling), qCeil(viewport.height() * supersampling));
    const auto array = sample.value("vertices").toArray();
    if (m_solid_cache.size() != render_size) {
        if (m_framed_region != framed_region) {
            m_detail_frame.reset();
            m_framed_region = framed_region;
        }
        QRectF frame;
        if (target) {
            // Leave room for successive edits. Refit only if the actual region
            // leaves the frame, so changing a diameter is visible on screen.
            if (!m_detail_frame || !m_detail_frame->contains(*target)) {
                const QSizeF padded(std::max(3.0, target->width() * 1.35),
                                    std::max(3.0, target->height() * 1.35));
                frame = QRectF(QPointF(), m_detail_frame ? padded.expandedTo(m_detail_frame->size()) : padded);
                frame.moveCenter(target->center());
                // While generation runs, the previous geometry is only a
                // placeholder. It must not lock the new editor's framing.
                if (m_requested == m_rendered)
                    m_detail_frame = frame;
            } else {
                frame = *m_detail_frame;
            }
        } else {
            frame = roof.boundingRect();
            for (qsizetype i = 0; i + 2 < array.size(); i += 3) {
                const auto point = project({float(array[i].toDouble()), float(array[i+1].toDouble()),
                                            float(array[i+2].toDouble())});
                frame.setCoords(std::min(frame.left(), point.x()), std::min(frame.top(), point.y()),
                                std::max(frame.right(), point.x()), std::max(frame.bottom(), point.y()));
            }
            const QPointF center = frame.center();
            frame.setSize(frame.size().expandedTo(QSizeF(48.0, 42.0)));
            frame.moveCenter(center);
        }
        const double scale = std::min(viewport.width() / frame.width(), viewport.height() / frame.height());
        m_projection_to_viewport = QTransform();
        m_projection_to_viewport.translate(viewport.width() * 0.5, viewport.height() * 0.5);
        m_projection_to_viewport.scale(scale, scale);
        m_projection_to_viewport.translate(-frame.center().x(), -frame.center().y());
        const QVector3D view(0.32f, 0.88f, 0.34f);
        const QVector3D light_direction(-0.3f, -0.5f, 0.81f);
        SupportPreviewRaster raster(render_size);
        for (qsizetype i = 0; i + 8 < array.size(); i += 9) {
            std::array<QVector3D, 3> points;
            std::array<QVector3D, 3> vertices;
            for (int j = 0; j < 3; ++j) {
                const auto k = i + j * 3;
                points[j] = {float(array[k].toDouble()), float(array[k+1].toDouble()), float(array[k+2].toDouble())};
                const QPointF screen = m_projection_to_viewport.map(project(points[j])) * supersampling;
                vertices[j] = {float(screen.x()), float(screen.y()), QVector3D::dotProduct(points[j], view)};
            }
            const auto normal = QVector3D::crossProduct(points[1] - points[0], points[2] - points[0]).normalized();
            const double light = 0.30 + 0.70 * std::abs(QVector3D::dotProduct(normal, light_direction));
            raster.triangle(vertices, QColor::fromRgbF(0.16 * light, 0.47 * light, 0.98 * light).rgba());
        }
        m_solid_cache = std::move(raster.image);
    }
    // Supersample the depth-resolved image so shared edges have no seams.
    painter.setRenderHint(QPainter::SmoothPixmapTransform);
    painter.drawImage(viewport, m_solid_cache);
    painter.save();
    painter.setClipRect(viewport);
    painter.translate(viewport.topLeft());
    painter.setPen(QPen(QColor(65, 226, 207, 200), 1.0));
    painter.setBrush(QColor(39, 184, 166, 65));
    painter.drawPolygon(m_projection_to_viewport.map(roof));
    if (local_connection)
        painter.drawPolygon(m_projection_to_viewport.map(contactPlane(sample.value("base").toDouble(), 4.0f, 4.0f)));
    painter.setBrush(QColor(75, 255, 225, 190));
    for (const auto &value : sample.value("contacts").toArray()) {
        const auto point = value.toArray();
        if (point.size() != 3)
            continue;
        const auto p = project({float(point[0].toDouble()), float(point[1].toDouble()), float(point[2].toDouble())});
        painter.drawEllipse(m_projection_to_viewport.map(p), 2.0, 2.0);
    }
    painter.restore();
    if (missing_holes || (local_connection && array.isEmpty())) {
        painter.setPen(QColor(163, 180, 203));
        painter.drawText(viewport.adjusted(8, 8, -8, -4), Qt::AlignBottom | Qt::AlignHCenter,
                         missing_holes ? "No perforations in this sample" : "No model-to-model support in this sample");
    }
    painter.setPen(QColor(163,180,203));
    painter.drawText(QRectF(12,335,width()-24,48), Qt::TextWordWrap,
        QString("%1 · %2 · %3 /cm² · %4\nBase Ø%5 × %6 mm · contact depth %7 mm")
            .arg(m_geometry.value("structure").toString(),m_settings.shape)
            .arg(m_settings.density,0,'f',2).arg(m_settings.distribution)
            .arg(m_settings.base,0,'f',2).arg(m_settings.base_height,0,'f',2)
            .arg(m_settings.penetration,0,'f',2));
}
