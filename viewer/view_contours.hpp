#pragma once

#include <QMatrix4x4>
#include <QOpenGLFunctions_3_3_Core>
#include <QOpenGLShaderProgram>
#include <QOpenGLVertexArrayObject>
#include <QSet>
#include <QThreadPool>

#include <array>
#include <atomic>
#include <unordered_map>
#include <vector>

class QWidget;

class ViewContours final : public QObject, protected QOpenGLFunctions_3_3_Core {
public:
    explicit ViewContours(QWidget &view);
    ~ViewContours() override;

    bool begin(const QMatrix4x4 &mvp, const QVector4D &camera, const QVector4D &plane);
    void draw(const QVector<float> &mesh, int first, int count, const QMatrix4x4 &transform,
              const QVector3D &colour, float opacity, bool smooth_support_joints = false);
    void drawSection(GLuint mesh, int first, int count, const QMatrix4x4 &transform,
                     const QVector3D &colour, float opacity);
    void end();

private:
    static constexpr int normal_divisions = 4;
    static constexpr int normal_bins = 6 * normal_divisions * normal_divisions;
    struct Edge {
        std::array<float, 3> start, finish;
        quint32 normal, other_normal;
    };
    struct EdgeRun {
        int first = 0;
        int count = 0;
        QVector4D minimum;
        QVector4D maximum;
        float distance_tolerance = 0.0f;
    };
    struct PreparedEdges {
        std::vector<Edge> segments;
        std::vector<EdgeRun> silhouettes;
        int fixed_count = 0;
    };
    struct MeshEdges {
        QVector<float> source;
        PreparedEdges geometry;
        GLuint buffer = 0;
        GLuint vao = 0;
        int count = 0;
        int uploaded = 0;
        quint64 used = 0;
    };

    PreparedEdges makeEdges(const float *vertices, int count, bool smooth_support_joints) const;
    void releaseMesh(const MeshEdges &mesh);
    void uploadEdges(MeshEdges &mesh);

    QWidget &m_view;
    QOpenGLShaderProgram m_program;
    QOpenGLShaderProgram m_section_program;
    QOpenGLVertexArrayObject m_section_vao;
    QThreadPool m_worker;
    std::atomic<bool> m_stopping{false};
    QSet<const float *> m_pending;
    qsizetype m_pending_vertices = 0;
    bool m_rendering_section = false;
    bool m_upload_pending = false;
    qsizetype m_upload_budget = 0;
    quint64 m_frame = 0;
    QMatrix4x4 m_mvp;
    QVector4D m_camera;
    QVector4D m_plane;
    std::unordered_map<const float *, MeshEdges> m_meshes;
};
