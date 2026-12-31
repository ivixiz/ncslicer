#include "view_contours.hpp"

#include <QDebug>
#include <QHash>
#include <QVector3D>
#include <QWidget>

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <limits>
#include <utility>

namespace {

struct Point {
    std::array<float, 3> coordinates;
    bool operator==(const Point &other) const { return coordinates == other.coordinates; }
    friend std::size_t qHash(const Point &point, std::size_t seed) noexcept {
        return qHashMulti(seed, point.coordinates[0], point.coordinates[1], point.coordinates[2]);
    }
};

constexpr auto no_face = std::numeric_limits<quint32>::max();
struct IncidentFace {
    quint32 other_vertex;
    quint32 next;
    quint32 face_and_winding;
};

constexpr float crease_cos = 0.819152f; // 35 degrees
constexpr qsizetype frame_upload_bytes = 4 * 1024 * 1024;
constexpr int parallel_meshes = 2;
constexpr qsizetype parallel_vertex_budget = 2'000'000;

quint32 packNormal(const QVector3D &normal) {
    const auto pack = [](float component) { return quint32(std::lround(component * 511.0f)) & 1023u; };
    return pack(normal.x()) | (pack(normal.y()) << 10) | (pack(normal.z()) << 20);
}

QVector3D unpackNormal(quint32 packed) {
    const auto component = [packed](int shift) {
        const int bits = (packed >> shift) & 1023u;
        return (bits < 512 ? bits : bits - 1024) / 511.0f;
    };
    return {component(0), component(10), component(20)};
}

constexpr auto edge_shader = R"(
    #version 330 core
    layout(location = 0) in vec3 first_point;
    layout(location = 1) in vec3 last_point;
    layout(location = 2) in vec4 first_normal;
    layout(location = 3) in vec3 last_normal;
    out vec3 endpoint;
    out vec4 normal_and_crease;
    out vec3 neighbour_normal;
    void main() {
        gl_Position = vec4(first_point, 1.0);
        endpoint = last_point;
        normal_and_crease = first_normal;
        neighbour_normal = last_normal;
    }
)";

constexpr auto edge_geometry_shader = R"(
    #version 330 core
    layout(points) in;
    layout(line_strip, max_vertices = 2) out;
    in vec3 endpoint[];
    in vec4 normal_and_crease[];
    in vec3 neighbour_normal[];
    uniform mat4 mvp;
    uniform vec4 camera;
    uniform vec4 section_plane;
    uniform mat3 normal_matrix;
    uniform bool nonuniform_scale;

    void emit_endpoint(vec3 point) {
        vec4 local = vec4(point, 1.0);
        gl_Position = mvp * local;
        gl_Position.z -= 0.00004 * gl_Position.w;
        gl_ClipDistance[0] = dot(section_plane, local);
        EmitVertex();
    }

    void main() {
        vec3 a = gl_in[0].gl_Position.xyz;
        vec3 b = endpoint[0];
        vec3 n = normal_and_crease[0].xyz;
        vec3 m = neighbour_normal[0];
        bool visible = dot(n, n) == 0.0 || (!nonuniform_scale && normal_and_crease[0].w > 0.0);
        if (!visible) {
            vec3 toward_camera = camera.xyz - camera.w * 0.5 * (a + b);
            visible = (dot(n, toward_camera) < 0.0) != (dot(m, toward_camera) < 0.0);
            if (!visible && nonuniform_scale && normal_and_crease[0].w >= 0.0) {
                n = normal_matrix * n;
                m = normal_matrix * m;
                float alignment = dot(n, m);
                visible = alignment < 0.0 || alignment * alignment < 0.67101 * dot(n,n) * dot(m,m);
            }
        }
        if (visible) {
            emit_endpoint(a);
            emit_endpoint(b);
            EndPrimitive();
        }
    }
)";

constexpr auto section_vertex_shader = R"(
    #version 330 core
    layout(location = 0) in vec3 a;
    layout(location = 1) in vec3 b;
    layout(location = 2) in vec3 c;
    out vec3 corner_b;
    out vec3 corner_c;
    void main() {
        gl_Position = vec4(a, 1.0);
        corner_b = b;
        corner_c = c;
    }
)";

constexpr auto section_geometry_shader = R"(
    #version 330 core
    layout(points) in;
    layout(line_strip, max_vertices = 2) out;
    in vec3 corner_b[];
    in vec3 corner_c[];
    uniform mat4 mvp;
    uniform vec4 section_plane;
    void main() {
        vec3 corners[3] = vec3[3](gl_in[0].gl_Position.xyz, corner_b[0], corner_c[0]);
        float previous = dot(section_plane, vec4(corners[2], 1.0));
        for (int i = 0; i < 3; ++i) {
            float current = dot(section_plane, vec4(corners[i], 1.0));
            if ((previous < 0.0) != (current < 0.0)) {
                vec3 endpoint = mix(corners[(i + 2) % 3], corners[i], previous / (previous - current));
                gl_Position = mvp * vec4(endpoint, 1.0);
                gl_Position.z -= 0.00004 * gl_Position.w;
                gl_ClipDistance[0] = 1.0;
                EmitVertex();
            }
            previous = current;
        }
        EndPrimitive();
    }
)";

constexpr auto fragment_shader = R"(
    #version 330 core
    uniform vec3 colour;
    uniform float opacity;
    out vec4 fragment;
    void main() { fragment = vec4(colour, opacity); }
)";

} // namespace

ViewContours::ViewContours(QWidget &view) : m_view(view) {
    initializeOpenGLFunctions();
    m_worker.setMaxThreadCount(parallel_meshes);
    m_worker.setThreadPriority(QThread::LowPriority);
    if (!m_program.addShaderFromSourceCode(QOpenGLShader::Vertex, edge_shader) ||
        !m_program.addShaderFromSourceCode(QOpenGLShader::Geometry, edge_geometry_shader) ||
        !m_program.addShaderFromSourceCode(QOpenGLShader::Fragment, fragment_shader) || !m_program.link())
        qWarning() << "Could not initialize the viewport contour shader:" << m_program.log();
    if (m_section_program.addShaderFromSourceCode(QOpenGLShader::Vertex, section_vertex_shader) &&
        m_section_program.addShaderFromSourceCode(QOpenGLShader::Geometry, section_geometry_shader) &&
        m_section_program.addShaderFromSourceCode(QOpenGLShader::Fragment, fragment_shader) && m_section_program.link())
        m_section_vao.create();
    else
        qWarning() << "Could not initialize the viewport cut contour shader:" << m_section_program.log();
}

ViewContours::~ViewContours() {
    m_stopping = true;
    m_worker.waitForDone();
    for (const auto &[source, mesh] : m_meshes)
        releaseMesh(mesh);
}

void ViewContours::releaseMesh(const MeshEdges &mesh) {
    if (mesh.vao)
        glDeleteVertexArrays(1, &mesh.vao);
    if (mesh.buffer)
        glDeleteBuffers(1, &mesh.buffer);
}

bool ViewContours::begin(const QMatrix4x4 &mvp, const QVector4D &camera, const QVector4D &plane) {
    if (!m_program.isLinked() || !m_program.bind())
        return false;
    ++m_frame;
    m_mvp = mvp;
    m_camera = camera;
    m_plane = plane;
    m_upload_budget = frame_upload_bytes;
    m_upload_pending = false;
    m_rendering_section = false;
    return true;
}

void ViewContours::uploadEdges(MeshEdges &mesh) {
    if (!mesh.buffer) {
        glGenVertexArrays(1, &mesh.vao);
        glBindVertexArray(mesh.vao);
        glGenBuffers(1, &mesh.buffer);
        glBindBuffer(GL_ARRAY_BUFFER, mesh.buffer);
        glBufferData(GL_ARRAY_BUFFER, qsizetype(mesh.count) * sizeof(Edge), nullptr, GL_STATIC_DRAW);
        glVertexAttribPointer(0, 3, GL_FLOAT, GL_FALSE, sizeof(Edge), nullptr);
        glVertexAttribPointer(1, 3, GL_FLOAT, GL_FALSE, sizeof(Edge), reinterpret_cast<void *>(offsetof(Edge, finish)));
        glVertexAttribPointer(2, 4, GL_INT_2_10_10_10_REV, GL_TRUE, sizeof(Edge), reinterpret_cast<void *>(offsetof(Edge, normal)));
        glVertexAttribPointer(3, 4, GL_INT_2_10_10_10_REV, GL_TRUE, sizeof(Edge), reinterpret_cast<void *>(offsetof(Edge, other_normal)));
        for (GLuint attribute = 0; attribute < 4; ++attribute)
            glEnableVertexAttribArray(attribute);
    } else {
        glBindBuffer(GL_ARRAY_BUFFER, mesh.buffer);
    }
    const int count = std::min(mesh.count - mesh.uploaded, int(m_upload_budget / sizeof(Edge)));
    const auto bytes = qsizetype(count) * sizeof(Edge);
    glBufferSubData(GL_ARRAY_BUFFER, qsizetype(mesh.uploaded) * sizeof(Edge), bytes,
                    mesh.geometry.segments.data() + mesh.uploaded);
    mesh.uploaded += count;
    m_upload_budget -= bytes;
    if (mesh.uploaded == mesh.count)
        std::vector<Edge>().swap(mesh.geometry.segments);
}

void ViewContours::draw(const QVector<float> &mesh, int first, int count, const QMatrix4x4 &transform,
                        const QVector3D &colour, float opacity, bool smooth_support_joints) {
    if (count < 3)
        return;
    const auto *source = mesh.constData() + qsizetype(first) * 6;
    auto found = m_meshes.find(source);
    if (found == m_meshes.end()) {
        // Build small visible meshes concurrently. A large mesh runs alone to
        // bound the temporary adjacency data kept by the workers.
        if (!m_pending.contains(source) && m_pending.size() < parallel_meshes &&
            (m_pending.isEmpty() || m_pending_vertices + count <= parallel_vertex_budget)) {
            m_pending.insert(source);
            m_pending_vertices += count;
            m_worker.start([this, mesh, source, count, smooth_support_joints] {
                auto edges = makeEdges(source, count, smooth_support_joints);
                if (!m_stopping) {
                    QMetaObject::invokeMethod(this, [this, mesh, source, count, edges = std::move(edges)]() mutable {
                        m_pending.remove(source);
                        m_pending_vertices -= count;
                        const int edge_count = edges.segments.size();
                        m_meshes.emplace(source, MeshEdges{mesh, std::move(edges), 0, 0, edge_count, 0, m_frame});
                        m_view.update();
                    }, Qt::QueuedConnection);
                }
            });
        }
        return;
    }

    auto &data = found->second;
    data.used = m_frame;
    if (data.uploaded < data.count && m_upload_budget >= qsizetype(sizeof(Edge)))
        uploadEdges(data);
    m_upload_pending |= data.uploaded < data.count;
    if (data.uploaded == 0)
        return;

    if (m_rendering_section) {
        m_program.bind();
        m_rendering_section = false;
    }
    // Classify silhouettes in mesh coordinates. Only nonuniform scale can
    // change the angle of a crease, so ordinary transforms need no normal work.
    const float sx = transform.column(0).toVector3D().lengthSquared();
    const float sy = transform.column(1).toVector3D().lengthSquared();
    const float sz = transform.column(2).toVector3D().lengthSquared();
    const float largest = std::max({sx, sy, sz});
    const bool nonuniform = largest - std::min({sx, sy, sz}) > largest * 0.00001f;
    m_program.setUniformValue("mvp", m_mvp * transform);
    const QVector4D camera = transform.inverted() * m_camera;
    m_program.setUniformValue("camera", camera);
    m_program.setUniformValue("section_plane", transform.transposed() * m_plane);
    m_program.setUniformValue("nonuniform_scale", nonuniform);
    if (nonuniform)
        m_program.setUniformValue("normal_matrix", transform.normalMatrix());
    m_program.setUniformValue("colour", colour);
    m_program.setUniformValue("opacity", opacity);
    glBindVertexArray(data.vao);
    if (nonuniform || data.geometry.silhouettes.empty()) {
        glDrawArrays(GL_POINTS, 0, data.uploaded);
        return;
    }

    // Reject a batch if both incident faces of every edge lie on the same
    // side of the camera. The ranges bound the same packed normals the GPU uses.
    std::array<GLint, normal_bins + 1> starts;
    std::array<GLsizei, normal_bins + 1> counts;
    GLsizei runs = 0;
    const auto append_run = [&](int start, int count) {
        if (count <= 0)
            return;
        if (runs > 0 && starts[runs - 1] + counts[runs - 1] == start) {
            counts[runs - 1] += count;
        } else {
            starts[runs] = start;
            counts[runs++] = count;
        }
    };
    append_run(0, std::min(data.geometry.fixed_count, data.uploaded));
    const QVector4D positive(std::max(camera.x(), 0.0f), std::max(camera.y(), 0.0f),
                            std::max(camera.z(), 0.0f), camera.w());
    const auto negative = camera - positive;
    const float tolerance = 0.00002f * (std::abs(camera.x()) + std::abs(camera.y()) + std::abs(camera.z()) + 1.0f);
    for (const auto &run : data.geometry.silhouettes) {
        if (run.first >= data.uploaded)
            break;
        const float minimum = QVector4D::dotProduct(positive, run.minimum) + QVector4D::dotProduct(negative, run.maximum);
        const float maximum = QVector4D::dotProduct(positive, run.maximum) + QVector4D::dotProduct(negative, run.minimum);
        const float epsilon = tolerance + camera.w() * run.distance_tolerance;
        if (minimum <= epsilon && maximum >= -epsilon)
            append_run(run.first, std::min(run.count, data.uploaded - run.first));
    }
    if (runs)
        glMultiDrawArrays(GL_POINTS, starts.data(), counts.data(), runs);
}

void ViewContours::drawSection(GLuint mesh, int first, int count, const QMatrix4x4 &transform,
                               const QVector3D &colour, float opacity) {
    if (!mesh || count < 3 || !m_section_vao.isCreated())
        return;
    if (!m_rendering_section) {
        m_section_program.bind();
        m_rendering_section = true;
    }
    m_section_vao.bind();
    m_section_program.setUniformValue("mvp", m_mvp * transform);
    m_section_program.setUniformValue("section_plane", transform.transposed() * m_plane);
    m_section_program.setUniformValue("colour", colour);
    m_section_program.setUniformValue("opacity", opacity);
    glBindBuffer(GL_ARRAY_BUFFER, mesh);
    constexpr int stride = 6 * sizeof(float);
    for (int corner = 0; corner < 3; ++corner) {
        glEnableVertexAttribArray(corner);
        glVertexAttribPointer(corner, 3, GL_FLOAT, GL_FALSE, 3 * stride,
                              reinterpret_cast<void *>(quintptr(first + corner) * stride));
    }
    glDrawArrays(GL_POINTS, 0, count / 3);
}

void ViewContours::end() {
    glBindBuffer(GL_ARRAY_BUFFER, 0);
    glBindVertexArray(0);
    m_program.release();
    if (m_upload_pending)
        m_view.update();
    for (auto item = m_meshes.begin(); item != m_meshes.end();) {
        if (m_frame - item->second.used <= 240) {
            ++item;
        } else {
            releaseMesh(item->second);
            item = m_meshes.erase(item);
        }
    }
}

ViewContours::PreparedEdges ViewContours::makeEdges(const float *vertices, int count,
                                                    bool smooth_support_joints) const {
    QHash<Point, quint32> ids;
    std::vector<Point> points;
    std::vector<quint32> outgoing;
    std::vector<QVector3D> normals(count / 3);
    std::vector<IncidentFace> faces;
    ids.reserve(count / 6);
    points.reserve(count / 6);
    outgoing.reserve(count / 6);
    faces.reserve(count);
    for (qsizetype i = 0; i + 2 < count; i += 3) {
        if (m_stopping.load(std::memory_order_relaxed))
            return {};
        const auto *triangle = vertices + i * 6;
        const QVector3D a(triangle[0], triangle[1], triangle[2]);
        const QVector3D b(triangle[6], triangle[7], triangle[8]);
        const QVector3D c(triangle[12], triangle[13], triangle[14]);
        const auto cross = QVector3D::crossProduct(b - a, c - a);
        const float length = std::sqrt(cross.lengthSquared());
        if (!(length > 0) || !std::isfinite(length))
            continue;
        std::array<quint32, 3> corners;
        for (int j = 0; j < 3; ++j) {
            const auto *p = triangle + j * 6;
            const Point point{{p[0], p[1], p[2]}};
            auto &id = ids[point];
            if (id == 0) {
                points.push_back(point);
                outgoing.push_back(no_face);
                id = points.size();
            }
            corners[j] = id - 1;
        }
        for (int j = 0; j < 3; ++j) {
            const auto from = corners[j], to = corners[(j + 1) % 3];
            auto &head = outgoing[std::min(from, to)];
            faces.push_back({std::max(from, to), head, quint32(i / 3 * 2) | quint32(from > to)});
            head = quint32(faces.size() - 1);
        }
        normals[i / 3] = cross / length;
    }
    ids.clear();

    // Group incidences by their smaller endpoint, then bucket its neighbours.
    // Each face enters exactly one bucket for each of its three edges.
    std::vector<quint32> incident(points.size(), no_face);
    std::vector<quint32> neighbours;
    PreparedEdges result;
    struct SilhouetteBin {
        std::vector<Edge> edges;
        EdgeRun bounds;
    };
    std::array<SilhouetteBin, normal_bins> bins;
    const auto normal_at = [&](quint32 face, quint32 vertex) {
        const auto *triangle = vertices + qsizetype(face) * 18;
        const auto &p = points[vertex].coordinates;
        for (int corner = 0; corner < 3; ++corner) {
            const auto *v = triangle + corner * 6;
            if (v[0] == p[0] && v[1] == p[1] && v[2] == p[2])
                return QVector3D(v[3], v[4], v[5]);
        }
        return QVector3D();
    };
    const auto add_silhouette = [&](const Edge &edge, const QVector3D &normal, const QVector3D &other) {
        int dominant = 0;
        for (int axis = 1; axis < 3; ++axis)
            if (std::abs(normal[axis]) > std::abs(normal[dominant]))
                dominant = axis;
        const auto index_at = [&](int axis) {
            const float ratio = normal[axis] / std::abs(normal[dominant]);
            return std::clamp(int((ratio + 1.0f) * (normal_divisions * 0.5f)), 0, normal_divisions - 1);
        };
        const int side = 2 * dominant + (normal[dominant] < 0.0f);
        const int index = (side * normal_divisions + index_at((dominant + 1) % 3)) * normal_divisions +
                          index_at((dominant + 2) % 3);
        auto &bin = bins[index];
        const QVector3D middle((edge.start[0] + edge.finish[0]) * 0.5f,
                               (edge.start[1] + edge.finish[1]) * 0.5f,
                               (edge.start[2] + edge.finish[2]) * 0.5f);
        if (bin.edges.empty())
            bin.bounds.minimum = bin.bounds.maximum = QVector4D(normal, -QVector3D::dotProduct(normal, middle));
        for (const auto &n : {normal, other}) {
            const QVector4D plane(n, -QVector3D::dotProduct(n, middle));
            for (int axis = 0; axis < 4; ++axis) {
                bin.bounds.minimum[axis] = std::min(bin.bounds.minimum[axis], plane[axis]);
                bin.bounds.maximum[axis] = std::max(bin.bounds.maximum[axis], plane[axis]);
            }
        }
        const float magnitude = std::abs(middle.x()) + std::abs(middle.y()) + std::abs(middle.z());
        bin.bounds.distance_tolerance = std::max(bin.bounds.distance_tolerance, magnitude * 0.000002f);
        bin.edges.push_back(edge);
    };
    for (std::size_t vertex = 0; vertex < points.size(); ++vertex) {
        if (m_stopping.load(std::memory_order_relaxed))
            return {};
        neighbours.clear();
        for (quint32 edge = outgoing[vertex]; edge != no_face;) {
            auto &face = faces[edge];
            const auto next = face.next;
            face.next = std::exchange(incident[face.other_vertex], edge);
            if (face.next == no_face)
                neighbours.push_back(face.other_vertex);
            edge = next;
        }
        for (const auto neighbour : neighbours) {
            const auto &head = faces[std::exchange(incident[neighbour], no_face)];
            const auto &normal = normals[head.face_and_winding >> 1];
            QVector3D other_normal;
            quint32 other_face = no_face;
            float alignment = -2.0f;
            for (quint32 next = head.next; next != no_face; next = faces[next].next) {
                const auto &face = faces[next];
                const bool opposite_winding = ((head.face_and_winding ^ face.face_and_winding) & 1u) != 0;
                const auto candidate = (opposite_winding ? 1.0f : -1.0f) * normals[face.face_and_winding >> 1];
                const float dot = QVector3D::dotProduct(normal, candidate);
                // Copied triangles on the same side of an edge describe the same face.
                if (dot > -0.99999f && dot > alignment) {
                    alignment = dot;
                    other_normal = candidate;
                    other_face = opposite_winding ? face.face_and_winding >> 1 : no_face;
                }
            }
            const bool boundary = alignment < -1.0f;
            if (boundary || alignment < 0.99999f) {
                const bool geometric_crease = alignment < crease_cos;
                const auto agrees = [&](quint32 endpoint) {
                    return QVector3D::dotProduct(normal_at(head.face_and_winding >> 1, endpoint),
                                                 normal_at(other_face, endpoint)) > 0.99999f;
                };
                const bool smooth_rim = smooth_support_joints && geometric_crease &&
                                        other_face != no_face && agrees(vertex) && agrees(neighbour);
                const bool crease = geometric_crease && !smooth_rim;
                // Negative W preserves the smooth rim under nonuniform scaling.
                const quint32 crease_flag = smooth_rim ? 3u << 30 : crease ? 1u << 30 : 0u;
                const Edge edge{points[vertex].coordinates, points[neighbour].coordinates,
                                boundary ? 0u : packNormal(normal) | crease_flag,
                                packNormal(other_normal)};
                if (boundary || crease || count < 8192)
                    result.segments.push_back(edge);
                else
                    add_silhouette(edge, unpackNormal(edge.normal), unpackNormal(edge.other_normal));
            }
        }
    }
    result.fixed_count = result.segments.size();
    std::size_t edge_count = result.fixed_count;
    for (const auto &bin : bins)
        edge_count += bin.edges.size();
    result.segments.reserve(edge_count);
    for (auto &bin : bins) {
        if (bin.edges.empty())
            continue;
        bin.bounds.first = result.segments.size();
        bin.bounds.count = bin.edges.size();
        result.silhouettes.push_back(bin.bounds);
        result.segments.insert(result.segments.end(), bin.edges.begin(), bin.edges.end());
        std::vector<Edge>().swap(bin.edges);
    }
    return result;
}
