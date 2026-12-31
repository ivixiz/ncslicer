#include "print_view.hpp"

#include <QDebug>
#include <QImage>
#include <QPainter>
#include <QPainterPath>
#include <QQuaternion>
#include <QtMath>

#include <algorithm>
#include <cmath>
#include <limits>

namespace {

const std::array<QColor, 3> handle_colours{
    QColor(255, 0, 0), QColor(0, 255, 0), QColor(0, 0, 255)};
constexpr float section_plane_half_pixels = 108.0f;
constexpr int front_label_width = 46;
constexpr int front_label_height = 16;

QVector3D axisVector(int axis) {
    QVector3D direction;
    direction[axis] = 1.0f;
    return direction;
}

} // namespace

const std::array<QVector3D, 3> PrintView::transform_axis_colours{
    QVector3D(0.98f, 0.24f, 0.24f), QVector3D(0.24f, 0.93f, 0.34f), QVector3D(0.25f, 0.52f, 1.0f)};

void PrintView::orientCamera(float yaw, float pitch) {
    cancelViewTransition();
    m_yaw = yaw;
    m_pitch = pitch;
    m_orbit_pivot.reset();
    m_zoom_pivot.reset();
    m_pan_depth.reset();
    cameraMoved();
}

void PrintView::setAxonometricView(AxonometricView view) {
    m_view_animation.stop();
    QVector2D target;
    switch (view) {
    case AxonometricView::Isometric: target = {-45.0f, 35.26439f}; break;
    case AxonometricView::Dimetric: target = {-20.70481f, 19.47122f}; break;
    case AxonometricView::Trimetric: target = {-34.0f, 24.0f}; break;
    }
    const QVector2D delta(std::remainder(target.x() - m_yaw, 360.0f), target.y() - m_pitch);
    if (delta.isNull())
        return;

    // Keep the surface under the centre of the viewport at the same depth.
    // Rotating the view about a fixed eye sent that surface out of the frame.
    if (!m_view_anchor)
        m_view_anchor = orbitPivot(QPointF(width() * 0.5, height() * 0.5));
    const auto &anchor = *m_view_anchor;
    m_view_transition = {{m_yaw, m_pitch}, delta, anchor,
        QVector3D::dotProduct(m_camera_target - anchor, cameraForward())};
    m_orbit_pivot.reset();
    m_zoom_pivot.reset();
    m_pan_depth.reset();
    m_view_animation.start();
}

void PrintView::cancelViewTransition() {
    m_view_animation.stop();
    m_view_anchor.reset();
}

void PrintView::orientCamera(CubeSide side) {
    switch (side) {
    case CubeSide::Top: orientCamera(0, 90); break;
    case CubeSide::Front: orientCamera(0, 0); break;
    case CubeSide::Left: orientCamera(-90, 0); break;
    case CubeSide::Right: orientCamera(90, 0); break;
    case CubeSide::Bottom: orientCamera(0, -90); break;
    case CubeSide::Back: orientCamera(180, 0); break;
    }
}

void PrintView::setDisplayStyle(DisplayStyle style) {
    m_display_style = style;
    update();
}

void PrintView::setPerspectiveEnabled(bool enabled) {
    if (m_perspective == enabled)
        return;
    cancelViewTransition();
    m_perspective = enabled;
    m_orbit_pivot.reset();
    m_zoom_pivot.reset();
    m_pan_depth.reset();
    cameraMoved();
}

void PrintView::setSectionView(bool enabled) {
    if (m_section_view == enabled)
        return;
    m_section_view = enabled;
    m_section_handles = enabled;
    m_section_drag.reset();
    m_hovered_handle.reset();
    m_zoom_pivot.reset();
    if (enabled && !m_section_initialized) {
        m_section_initialized = true;
        m_section_origin = (m_minimum + m_maximum) * 0.5f;
        const auto center = projectRingPoint(currentMvp(true) * QVector4D(m_section_origin, 1));
        if (!center || !QRectF(rect()).adjusted(60, 70, -60, -60).contains(*center))
            m_section_origin = m_camera_target;
    }
    update();
}

bool PrintView::sectionContains(const QVector3D &point) const {
    return !m_section_view || QVector3D::dotProduct(m_section_normal, point - m_section_origin) >= -1.0e-5f;
}

std::vector<PrintView::CubeFace> PrintView::cubeFaces() const {
    const std::array<QVector3D, 6> normals{
        QVector3D(0, 0, 1), QVector3D(0, -1, 0), QVector3D(-1, 0, 0),
        QVector3D(1, 0, 0), QVector3D(0, 0, -1), QVector3D(0, 1, 0)};
    const QPointF origin(width() - 57.0, 58.0);
    constexpr double scale = 26.0;
    const auto forward = cameraForward();
    const auto right = cameraRight();
    const auto up = QVector3D::crossProduct(right, forward);
    const auto project = [&](const QVector3D &p) {
        return origin + QPointF(QVector3D::dotProduct(right, p), -QVector3D::dotProduct(up, p)) * scale;
    };
    std::vector<CubeFace> faces;
    for (std::size_t i = 0; i < normals.size(); ++i) {
        const auto n = normals[i];
        const float facing = -QVector3D::dotProduct(forward, n);
        if (facing <= 0.001f)
            continue;
        const auto x = n.z() != 0 ? QVector3D(1, 0, 0) : QVector3D::crossProduct({0, 0, 1}, n);
        const auto y = QVector3D::crossProduct(n, x);
        faces.push_back({static_cast<CubeSide>(i),
                         QPolygonF{project(n - x - y), project(n + x - y),
                                   project(n + x + y), project(n - x + y)},
                         project(n), facing});
    }
    std::sort(faces.begin(), faces.end(), [](const auto &a, const auto &b) { return a.facing < b.facing; });
    return faces;
}

float PrintView::sectionGizmoRadius() const {
    return unitsPerPixelAtDepth(cameraDepthAt(m_section_origin)) * 58.0f;
}

PrintView::GizmoAxes PrintView::projectGizmo(const QMatrix4x4 &mvp, bool section) const {
    static const auto unit_rings = [] {
        std::array<std::array<QVector3D, ring_segments + 1>, 3> rings;
        for (int axis = 0; axis < 3; ++axis) {
            for (int i = 0; i <= ring_segments; ++i) {
                const float angle = qDegreesToRadians(360.0f * i / ring_segments);
                auto &point = rings[axis][i];
                point[(axis + 1) % 3] = std::cos(angle);
                point[(axis + 2) % 3] = std::sin(angle);
            }
        }
        return rings;
    }();
    GizmoAxes axes;
    const auto &origin = section ? m_section_origin : objectGizmoCenter();
    const float depth = cameraDepthAt(origin);
    const auto center = projectRingPoint(mvp * QVector4D(origin, 1));
    if (!center || (m_perspective && depth <= 0.0f))
        return axes;

    const float arrow_length = unitsPerPixelAtDepth(depth) * 94.0f;
    const float radius = section ? sectionGizmoRadius() : objectGizmoRadius();
    const std::array<QPointF, 3> end_on_directions{QPointF(0.7, -0.7), QPointF(-0.7, -0.7), QPointF(0.7, 0.7)};
    for (int axis = 0; axis < 3; ++axis) {
        auto &shape = axes[axis];
        const auto endpoint = projectRingPoint(mvp * QVector4D(origin + axisVector(axis) * arrow_length, 1));
        shape.arrow = QLineF(*center, endpoint.value_or(*center));
        if (shape.arrow.length() < 15.0)
            shape.arrow.setP2(*center + end_on_directions[axis] * 82.0);
        shape.mm_per_pixel = arrow_length / shape.arrow.length();
        if (!section && m_rotation_z_only && axis != 2)
            continue;
        for (int i = 0; i <= ring_segments; ++i) {
            const auto clip = mvp * QVector4D(origin + unit_rings[axis][i] * radius, 1);
            auto &point = shape.ring[i];
            point.position = projectRingPoint(clip);
            if (point.position) {
                point.depth = clip.z() / clip.w();
                const auto p = *point.position;
                if (!shape.ring_bounds) {
                    shape.ring_bounds = QRectF(p, p);
                } else {
                    auto &bounds = *shape.ring_bounds;
                    bounds.setLeft(std::min(bounds.left(), p.x()));
                    bounds.setRight(std::max(bounds.right(), p.x()));
                    bounds.setTop(std::min(bounds.top(), p.y()));
                    bounds.setBottom(std::max(bounds.bottom(), p.y()));
                }
            }
        }
    }
    return axes;
}

std::optional<PrintView::GizmoHit> PrintView::pickGizmo(const GizmoAxes &axes, const QPointF &position) const {
    constexpr double hit_radius = 7.0;
    double nearest = hit_radius;
    float front = std::numeric_limits<float>::infinity();
    std::optional<GizmoHit> hit;
    for (int axis = 0; axis < 3; ++axis) {
        const auto &shape = axes[axis];
        const auto &arrow = shape.arrow;
        if (arrow.length() >= 15.0) {
            const auto direction = arrow.unitVector().p2() - arrow.p1();
            const auto start = arrow.p1() + direction * 13.0;
            const float distance = pointSegmentDistance(position, start, arrow.p2());
            if (distance < nearest) {
                nearest = distance;
                front = -std::numeric_limits<float>::infinity();
                hit = GizmoHit{axis, false, direction, shape.mm_per_pixel};
            }
        }
        if (!shape.ring_bounds || !shape.ring_bounds->adjusted(-hit_radius, -hit_radius, hit_radius, hit_radius).contains(position))
            continue;
        for (int i = 1; i <= ring_segments; ++i) {
            const auto &a = shape.ring[i - 1];
            const auto &b = shape.ring[i];
            if (!a.position || !b.position)
                continue;
            const QPointF span = *b.position - *a.position;
            const double length = std::hypot(span.x(), span.y());
            if (length <= 0.1)
                continue;
            const auto direction = span / length;
            const double along = std::clamp(QPointF::dotProduct(position - *a.position, direction), 0.0, length);
            const auto offset = position - (*a.position + direction * along);
            const double distance = std::hypot(offset.x(), offset.y());
            const float depth = a.depth + (b.depth - a.depth) * float(along / length);
            if (distance < hit_radius &&
                (distance < nearest - 0.25 || (std::abs(distance - nearest) <= 0.25 && depth < front))) {
                nearest = distance;
                front = depth;
                hit = GizmoHit{axis, true, direction, std::min(2.0f, 360.0f / (ring_segments * float(length)))};
            }
        }
    }
    return hit;
}

PrintView::AxisDrag PrintView::beginAxisDrag(const GizmoHit &hit, const QPointF &position, const QMatrix4x4 &mvp,
                                             const QVector3D &origin, float radius) const {
    AxisDrag drag{hit, position, origin, radius, {}, std::nullopt};
    if (!hit.rotating)
        return drag;
    const auto axis = axisVector(hit.axis);
    const auto forward = cameraForward();
    const auto eye = m_camera_target - forward * cameraDistance();
    const auto toward_camera = m_perspective ? (eye - origin).normalized() : -forward;
    if (std::abs(QVector3D::dotProduct(toward_camera, axis)) < 0.12f)
        return drag;
    bool invertible = false;
    drag.inverse_mvp = mvp.inverted(&invertible);
    QVector3D point;
    if (invertible && unprojectToPlane(position, drag.inverse_mvp, origin, axis, point)) {
        const auto relative = point - origin;
        drag.last_angle = std::atan2(relative[(hit.axis + 2) % 3], relative[(hit.axis + 1) % 3]);
    }
    return drag;
}

float PrintView::updateAxisDrag(AxisDrag &drag, const QPointF &position) const {
    const int axis = drag.hit.axis;
    if (drag.last_angle) {
        QVector3D point;
        if (unprojectToPlane(position, drag.inverse_mvp, drag.origin, axisVector(axis), point)) {
            const auto relative = point - drag.origin;
            if (relative.lengthSquared() >= drag.radius * drag.radius * 0.01f) {
                const float angle = std::atan2(relative[(axis + 2) % 3], relative[(axis + 1) % 3]);
                drag.amount += qRadiansToDegrees(std::remainder(angle - *drag.last_angle, 2.0f * float(M_PI)));
                drag.last_angle = angle;
            }
        }
    } else {
        drag.amount = float(QPointF::dotProduct(position - drag.start, drag.hit.direction)) * drag.hit.units_per_pixel;
    }
    return drag.amount;
}

void PrintView::drawSectionPlane(const QMatrix4x4 &mvp) {
    const float depth = cameraDepthAt(m_section_origin);
    if (m_perspective && depth <= 0.0f)
        return;
    QMatrix4x4 plane;
    plane.translate(m_section_origin);
    plane.rotate(QQuaternion::rotationTo(QVector3D(0, 0, 1), m_section_normal));
    plane.scale(unitsPerPixelAtDepth(depth) * section_plane_half_pixels);
    m_program.setUniformValue("mvp", mvp);
    m_program.setUniformValue("light_amount", 0.0f);
    glDisable(GL_DEPTH_TEST);
    glDisable(GL_CULL_FACE);
    glDepthMask(GL_FALSE);
    glEnable(GL_BLEND);
    const QVector3D tint(0.55f, 0.70f, 1.0f);
    drawRange(m_gizmo_vbo, 6, 6, tint, GL_TRIANGLES, 0.14f, plane);
    glLineWidth(1.0f);
    drawRange(m_gizmo_vbo, 12, 4, tint, GL_LINE_LOOP, 0.8f, plane);
    glDisable(GL_BLEND);
    glDepthMask(GL_TRUE);
    glEnable(GL_DEPTH_TEST);
}

void PrintView::initializeFrontMarker() {
    static const char *vertex_shader = R"(
        #version 330 core
        uniform vec4 line_start;
        uniform vec4 line_end;
        uniform vec4 label_center;
        uniform vec2 label_scale;
        uniform bool textured;
        out vec2 uv;
        void main() {
            uv = vec2(gl_VertexID % 2, gl_VertexID / 2);
            vec4 clip = textured ? label_center : (gl_VertexID == 0 ? line_start : line_end);
            if (textured)
                clip.xy += (uv - vec2(0.5)) * label_scale * clip.w;
            // The marker can lie outside the tight depth range of the loaded models.
            clip.z = clamp(clip.z, -clip.w, clip.w);
            gl_Position = clip;
        }
    )";
    static const char *fragment_shader = R"(
        #version 330 core
        uniform sampler2D label;
        uniform bool textured;
        in vec2 uv;
        out vec4 fragment;
        void main() { fragment = textured ? texture(label, uv) : vec4(0.96, 0.72, 0.39, 1.0); }
    )";
    m_front_program = std::make_unique<QOpenGLShaderProgram>();
    if (!m_front_program->addShaderFromSourceCode(QOpenGLShader::Vertex, vertex_shader) ||
        !m_front_program->addShaderFromSourceCode(QOpenGLShader::Fragment, fragment_shader) ||
        !m_front_program->link()) {
        qWarning() << "Could not initialize the front marker:" << m_front_program->log();
        m_front_program.reset();
        return;
    }

    QImage label(front_label_width * 2, front_label_height * 2, QImage::Format_RGBA8888);
    label.fill(Qt::transparent);
    QPainter painter(&label);
    painter.setRenderHint(QPainter::Antialiasing);
    QFont font = painter.font();
    font.setPixelSize(20);
    font.setBold(true);
    painter.setFont(font);
    painter.setPen(Qt::NoPen);
    painter.setBrush(QColor(20, 28, 40, 220));
    painter.drawRoundedRect(label.rect(), 6, 6);
    painter.setPen(QColor(255, 206, 138));
    painter.drawText(label.rect(), Qt::AlignCenter, "FRONT");
    painter.end();
    label = label.mirrored();

    glGenTextures(1, &m_front_texture);
    glBindTexture(GL_TEXTURE_2D, m_front_texture);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MIN_FILTER, GL_LINEAR);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MAG_FILTER, GL_LINEAR);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_S, GL_CLAMP_TO_EDGE);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_T, GL_CLAMP_TO_EDGE);
    glTexImage2D(GL_TEXTURE_2D, 0, GL_RGBA8, label.width(), label.height(), 0, GL_RGBA,
                 GL_UNSIGNED_BYTE, label.constBits());
    glBindTexture(GL_TEXTURE_2D, 0);
}

void PrintView::releaseFrontMarker() {
    if (m_front_texture)
        glDeleteTextures(1, &m_front_texture);
    m_front_texture = 0;
    m_front_program.reset();
}

std::optional<PrintView::FrontMarker> PrintView::frontMarker(const QMatrix4x4 &mvp) const {
    if (!m_front_texture)
        return std::nullopt;
    const float front = -m_build_volume.y() * 0.5f;
    const float tick = m_build_volume.x() * 0.09f;
    const auto left = mvp * QVector4D(-tick, front, 0, 1);
    const auto right = mvp * QVector4D(tick, front, 0, 1);
    auto label = mvp * QVector4D(0, front, 0, 1);
    if (left.w() <= 0 || right.w() <= 0 || label.w() <= 0)
        return std::nullopt;
    const QPointF midpoint = projectPoint({0, front, 0}, mvp);
    const QPointF inside = projectPoint({0, front + 4.0f, 0}, mvp);
    const QPointF delta = midpoint - inside;
    const double length = std::hypot(delta.x(), delta.y());
    const QPointF outward = length > 0.5 ? delta * (13.0 / length) : QPointF(0, 13);
    const QSizeF size(front_label_width, front_label_height);
    const QRectF label_bounds(midpoint + outward - QPointF(size.width(), size.height()) * 0.5, size);
    const QRectF line_bounds(projectPoint({-tick, front, 0}, mvp), projectPoint({tick, front, 0}, mvp));
    if (!QRectF(rect()).intersects(label_bounds.united(line_bounds.normalized().adjusted(-2, -2, 2, 2))))
        return std::nullopt;
    label.setX(label.x() + float(outward.x() * 2 / std::max(1, width())) * label.w());
    label.setY(label.y() - float(outward.y() * 2 / std::max(1, height())) * label.w());
    return FrontMarker{left, right, label};
}

void PrintView::drawFrontMarker(const FrontMarker &marker) {
    if (!m_front_program->bind())
        return;
    glEnable(GL_DEPTH_TEST);
    glDepthFunc(GL_LEQUAL);
    glDepthMask(GL_FALSE);
    glDisable(GL_CULL_FACE);
    glEnable(GL_BLEND);
    m_front_program->setUniformValue("line_start", marker.left);
    m_front_program->setUniformValue("line_end", marker.right);
    m_front_program->setUniformValue("textured", false);
    glLineWidth(2.0f);
    glDrawArrays(GL_LINES, 0, 2);
    m_front_program->setUniformValue("textured", true);
    m_front_program->setUniformValue("label_center", marker.label);
    m_front_program->setUniformValue("label_scale", QVector2D(2.0f * front_label_width / std::max(1, width()),
                                                             2.0f * front_label_height / std::max(1, height())));
    m_front_program->setUniformValue("label", 0);
    glActiveTexture(GL_TEXTURE0);
    glBindTexture(GL_TEXTURE_2D, m_front_texture);
    glDrawArrays(GL_TRIANGLE_STRIP, 0, 4);
    glBindTexture(GL_TEXTURE_2D, 0);
    glDisable(GL_BLEND);
    glDepthMask(GL_TRUE);
    glDepthFunc(GL_LESS);
    m_program.bind();
}

void PrintView::drawGizmo(QPainter &painter, const GizmoAxes &axes, bool section) const {
    const auto active = section && m_section_drag ? std::optional<GizmoHit>(m_section_drag->control.hit)
        : !section && m_object_axis_drag ? std::optional<GizmoHit>(m_object_axis_drag->hit) : m_hovered_handle;
    const auto pen = [&](int axis, bool rotating) {
        const bool highlighted = active && active->axis == axis && active->rotating == rotating;
        auto rgb = transform_axis_colours[axis];
        if (highlighted && !section)
            rgb = rgb * 0.75f + QVector3D(0.25f, 0.25f, 0.25f);
        const QColor colour = section ? handle_colours[axis] : QColor::fromRgbF(rgb.x(), rgb.y(), rgb.z());
        return QPen(colour, highlighted ? active_gizmo_stroke_width : gizmo_stroke_width,
                    Qt::SolidLine, Qt::RoundCap, Qt::RoundJoin);
    };
    painter.save();
    QFont font = painter.font();
    font.setBold(true);
    font.setPixelSize(11);
    painter.setFont(font);
    for (int axis = 0; axis < 3; ++axis) {
        QPainterPath path;
        bool previous_visible = false;
        for (const auto &point : axes[axis].ring) {
            if (point.position) {
                if (previous_visible)
                    path.lineTo(*point.position);
                else
                    path.moveTo(*point.position);
            }
            previous_visible = point.position.has_value();
        }
        painter.setBrush(Qt::NoBrush);
        painter.setPen(pen(axis, true));
        painter.drawPath(path);
    }
    for (int axis = 0; axis < 3; ++axis) {
        const auto &arrow = axes[axis].arrow;
        if (arrow.isNull())
            continue;
        const auto direction = arrow.unitVector().p2() - arrow.p1();
        const auto tip = arrow.p2();
        const auto side = QPointF(-direction.y(), direction.x()) * 5.5;
        const auto arrow_pen = pen(axis, false);
        painter.setPen(arrow_pen);
        painter.drawLine(arrow);
        painter.setBrush(arrow_pen.color());
        painter.setPen(Qt::NoPen);
        painter.drawPolygon(QPolygonF{tip, tip - direction * 13 + side, tip - direction * 13 - side});
        painter.setPen(arrow_pen.color());
        const QRectF label(tip + direction * 13 - QPointF(7, 7), QSizeF(14, 14));
        painter.drawText(label, Qt::AlignCenter, QString(QChar('X' + axis)));
    }
    painter.restore();
}

void PrintView::drawPunchPreview(QPainter &painter, const QMatrix4x4 &mvp) const {
    if (!m_punch_preview)
        return;
    const auto &hit = *m_punch_preview;
    const auto axis = -hit.outward_normal;
    const auto reference = std::abs(axis.z()) < 0.9f ? QVector3D(0, 0, 1) : QVector3D(0, 1, 0);
    const auto u = QVector3D::crossProduct(reference, axis).normalized();
    const auto v = QVector3D::crossProduct(axis, u);
    const auto &settings = m_punch_settings;
    constexpr int sides = 64;
    const auto ring = [&](float offset, float radius) {
        std::array<std::optional<QPointF>, sides> points;
        for (int i = 0; i < sides; ++i) {
            const float angle = float(2.0 * std::acos(-1.0) * i / sides);
            const auto point = hit.contact + axis * offset
                + radius * (u * std::cos(angle) + v * std::sin(angle));
            points[i] = projectRingPoint(mvp * QVector4D(point, 1.0f));
        }
        return points;
    };
    const auto entry = ring(-settings.extension, settings.outer_radius);
    const auto end = ring(settings.depth, settings.inner_radius);
    const float opening_radius = settings.outer_radius + (settings.inner_radius - settings.outer_radius)
        * settings.extension / (settings.extension + settings.depth);
    const auto opening = ring(0.0f, opening_radius);
    painter.save();
    painter.setRenderHint(QPainter::Antialiasing);
    painter.setPen(Qt::NoPen);
    painter.setBrush(QColor(48, 214, 242, 25));
    for (int i = 0; i < sides; ++i) {
        const int next = (i + 1) % sides;
        if (entry[i] && entry[next] && end[next] && end[i])
            painter.drawConvexPolygon(QPolygonF{*entry[i], *entry[next], *end[next], *end[i]});
    }
    painter.setBrush(Qt::NoBrush);
    painter.setPen(QPen(QColor(90, 213, 237, 200), 1.15, Qt::DashLine));
    for (int i = 0; i < sides; ++i) {
        const int next = (i + 1) % sides;
        if (entry[i] && entry[next])
            painter.drawLine(*entry[i], *entry[next]);
        if (end[i] && end[next])
            painter.drawLine(*end[i], *end[next]);
        if (i % 16 == 0 && entry[i] && end[i])
            painter.drawLine(*entry[i], *end[i]);
    }
    painter.setPen(QPen(QColor(135, 245, 255), 2.0));
    for (int i = 0; i < sides; ++i) {
        const int next = (i + 1) % sides;
        if (opening[i] && opening[next])
            painter.drawLine(*opening[i], *opening[next]);
    }
    painter.restore();
}

void PrintView::drawCanvasGuides(QPainter &painter, const QMatrix4x4 &mvp) {
    m_painted_section_gizmo = m_section_handles;
    if (m_section_handles || showObjectGizmo()) {
        m_painted_gizmo = projectGizmo(mvp, m_section_handles);
        drawGizmo(painter, m_painted_gizmo, m_section_handles);
    }

    drawPunchPreview(painter, mvp);

    static const std::array<const char *, 6> labels{"TOP", "FRONT", "LEFT", "RIGHT", "BOTTOM", "BACK"};
    for (const auto &face : cubeFaces()) {
        const QColor fill = QColor::fromRgbF(0.18 + face.facing * 0.29, 0.28 + face.facing * 0.30,
                                             0.39 + face.facing * 0.29);
        painter.setPen(QPen(QColor(134, 168, 201), 1.0));
        painter.setBrush(fill);
        painter.drawPolygon(face.polygon);
        if (face.facing > 0.2) {
            QFont font = painter.font();
            font.setBold(true);
            font.setPixelSize(face.facing > 0.75 ? 10 : 8);
            painter.setFont(font);
            painter.setPen(QColor(245, 249, 253));
            painter.drawText(QRectF(face.center - QPointF(29, 9), QSizeF(58, 18)), Qt::AlignCenter,
                             labels[static_cast<std::size_t>(face.side)]);
        }
    }
    if (m_section_drag) {
        const auto &hit = m_section_drag->control.hit;
        const auto angle = hit.rotating
            ? QString("Δ%1 %2°").arg(QChar('X' + hit.axis)).arg(m_section_drag->angle, 0, 'f', 1) : QString();
        drawGizmoFeedback(painter, m_section_origin, angle);
    } else if (m_dragging_object && m_moved) {
        QString detail;
        if (m_drag_mode == GizmoMode::Rotate) {
            const QString axis = m_object_axis_drag ? QString(QChar('X' + m_object_axis_drag->hit.axis)) : QString();
            detail = QString("Δ%1 %2°").arg(axis).arg(m_drag_angle_total, 0, 'f', 1);
        } else if (m_drag_mode == GizmoMode::Scale) {
            detail = QString("×%1").arg(m_drag_scale, 0, 'f', 3);
        }
        drawGizmoFeedback(painter, m_gizmo_position, detail);
    }
}

void PrintView::drawGizmoFeedback(QPainter &painter, const QVector3D &position, const QString &detail) const {
    QStringList rows;
    if (!detail.isEmpty())
        rows.append(detail);
    rows.append(QString("X %1   Y %2   Z %3 mm").arg(position.x(), 0, 'f', 3)
        .arg(position.y(), 0, 'f', 3).arg(position.z(), 0, 'f', 3));
    QFont font = painter.font();
    font.setPixelSize(11);
    font.setBold(false);
    painter.setFont(font);
    const QFontMetrics metrics(font);
    int widest = 0;
    for (const auto &row : rows)
        widest = std::max(widest, metrics.horizontalAdvance(row));
    const int row_height = metrics.height() + 2;
    const double w = widest + 16;
    const double h = rows.size() * row_height + 8;
    const QRectF badge(std::clamp(m_last_mouse.x() + 16.0, 0.0, std::max(0.0, width() - w)),
                       std::clamp(m_last_mouse.y() + 18.0, 0.0, std::max(0.0, height() - h)), w, h);
    painter.setPen(QColor(121, 145, 173));
    painter.setBrush(QColor(19, 28, 43, 235));
    painter.drawRoundedRect(badge, 4, 4);
    painter.setPen(Qt::white);
    for (qsizetype i = 0; i < rows.size(); ++i)
        painter.drawText(badge.topLeft() + QPointF(8, 4 + i * row_height + metrics.ascent()), rows[i]);
}

bool PrintView::beginViewInteraction(const QPointF &position) {
    const auto faces = cubeFaces();
    for (auto face = faces.rbegin(); face != faces.rend(); ++face) {
        if (face->polygon.containsPoint(position, Qt::WindingFill)) {
            m_cube_pressed = true;
            m_section_handles = false;
            orientCamera(face->side);
            return true;
        }
    }
    if (!m_section_handles || m_zoom_box_enabled)
        return false;

    const auto mvp = currentMvp(true);
    if (const auto hit = pickGizmo(projectGizmo(mvp, true), position)) {
        m_section_drag = SectionDrag{beginAxisDrag(*hit, position, mvp, m_section_origin, sectionGizmoRadius()),
                                     m_section_normal};
        update();
        return true;
    }
    m_section_handles = false;
    m_hovered_handle.reset();
    update();
    return false;
}

void PrintView::dragSection(const QPointF &position, Qt::KeyboardModifiers modifiers) {
    auto &drag = *m_section_drag;
    const auto &hit = drag.control.hit;
    const float delta = updateAxisDrag(drag.control, position);
    const bool snap = modifiers.testFlag(Qt::ControlModifier);
    if (hit.rotating) {
        constexpr float angle_step = 15.0f;
        drag.angle = snap ? std::round(delta / angle_step) * angle_step : delta;
        const auto turn = QQuaternion::fromAxisAndAngle(axisVector(hit.axis), drag.angle);
        m_section_normal = turn.rotatedVector(drag.normal).normalized();
    } else {
        m_section_origin = drag.control.origin;
        const float coordinate = drag.control.origin[hit.axis] + delta;
        m_section_origin[hit.axis] = snap ? std::round(coordinate / m_grid_snap_step) * m_grid_snap_step : coordinate;
    }
    m_zoom_pivot.reset();
    cameraMoved();
}

float PrintView::pointSegmentDistance(const QPointF &point, const QPointF &a, const QPointF &b) {
    const QPointF segment = b - a;
    const double length_squared = QPointF::dotProduct(segment, segment);
    if (length_squared <= 1.0e-12)
        return float(QLineF(point, a).length());
    const double ratio = std::clamp(QPointF::dotProduct(point - a, segment) / length_squared, 0.0, 1.0);
    return float(QLineF(point, a + segment * ratio).length());
}
