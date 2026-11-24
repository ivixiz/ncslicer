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
void SupportPreview::setFocusedParameter(const QString &parameter) {
    m_focused_parameter = parameter;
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
    const auto project = [](QVector3D p) {
        return QPointF(p.x()*0.94-p.y()*0.34,p.x()*0.116+p.y()*0.32-p.z()*0.94);
    };
    const QVector3D view(0.32f,0.88f,0.34f);
    const auto array = m_geometry.value("vertices").toArray();
    struct Face { QPolygonF points; std::array<float, 3> depth; QColor colour; };
    std::vector<Face> faces;
    faces.reserve(array.size()/9);
    QRectF bounds;
    bool first = true;
    for (int i=0; i+8<array.size(); i+=9) {
        QVector3D p[3];
        QPolygonF polygon;
        for (int j=0;j<3;++j) {
            p[j]=QVector3D(array[i+j*3].toDouble(),array[i+j*3+1].toDouble(),
                           array[i+j*3+2].toDouble());
            polygon << project(p[j]);
        }
        const auto normal=QVector3D::crossProduct(p[1]-p[0],p[2]-p[0]).normalized();
        const double light=0.30+0.70*std::abs(QVector3D::dotProduct(normal,
                                                    QVector3D(-0.3f,-0.5f,0.81f)));
        faces.push_back({polygon,{QVector3D::dotProduct(p[0],view),
                                 QVector3D::dotProduct(p[1],view),
                                 QVector3D::dotProduct(p[2],view)},
                         QColor::fromRgbF(0.16*light,0.47*light,0.98*light)});
        bounds=first ? polygon.boundingRect() : bounds.united(polygon.boundingRect());
        first=false;
    }
    const double height=m_geometry.value("height").toDouble();
    const double shift=m_geometry.value("shift").toDouble();
    QPolygonF plane;
    for (QVector3D p : {QVector3D(-12,-10,height), QVector3D(12+shift,-10,height),
                        QVector3D(12+shift,10,height), QVector3D(-12,10,height)})
        plane << project(p);
    bounds=bounds.united(plane.boundingRect());
    // Isotropic scale and a stable reference volume: no per-diameter fit.
    const double scale=std::min((width()-28)/std::max(48.0,bounds.width()+4.0),
                               260.0/std::max(42.0,bounds.height()+4.0));
    const double supersampling = std::max(2.0, devicePixelRatioF());
    const QSize render_size(qCeil(width()*supersampling),qCeil(this->height()*supersampling));
    if (m_solid_cache.size() != render_size) {
        SupportPreviewRaster raster(render_size);
        for (const auto &face:faces) {
            std::array<QVector3D, 3> vertices;
            for (int i=0;i<3;++i) {
                const QPointF screen = (face.points[i]-bounds.center())*scale + QPointF(width()*0.5,196.0);
                vertices[i] = QVector3D(screen.x()*supersampling, screen.y()*supersampling, face.depth[i]);
            }
            raster.triangle(vertices, face.colour.rgba());
        }
        m_solid_cache = std::move(raster.image);
    }
    // Supersample the complete depth-resolved image, not each separate face:
    // independent antialiasing revealed dark internal diagonals in flat bases.
    painter.setRenderHint(QPainter::SmoothPixmapTransform);
    painter.drawImage(rect(),m_solid_cache);
    painter.save();
    painter.translate(width()*0.5, 196.0);
    painter.scale(scale,scale);
    painter.translate(-bounds.center());
    painter.setPen(QPen(QColor(65,226,207,200),1.0/scale));
    painter.setBrush(QColor(39,184,166,65));
    painter.drawPolygon(plane);
    painter.setBrush(QColor(75,255,225,190));
    for (const auto &value:m_geometry.value("contacts").toArray()) {
        const auto point=value.toArray();
        if (point.size()!=3) continue;
        const auto p=project(QVector3D(point[0].toDouble(),point[1].toDouble(),point[2].toDouble()));
        painter.drawEllipse(p,0.18,0.18);
    }
    painter.restore();
    painter.setPen(QColor(163,180,203));
    painter.drawText(QRectF(12,335,width()-24,48), Qt::TextWordWrap,
        QString("%1 · %2 · %3 /cm² · %4\nBase Ø%5 × %6 mm · contact depth %7 mm")
            .arg(m_geometry.value("structure").toString(),m_settings.shape)
            .arg(m_settings.density,0,'f',2).arg(m_settings.distribution)
            .arg(m_settings.base,0,'f',2).arg(m_settings.base_height,0,'f',2)
            .arg(m_settings.penetration,0,'f',2));
}
