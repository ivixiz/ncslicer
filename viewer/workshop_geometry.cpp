#include "workshop_geometry.hpp"

#include <QCoreApplication>
#include <QDataStream>
#include <QElapsedTimer>
#include <QFile>
#include <QFileInfo>
#include <QProcess>
#include <QProgressDialog>
#include <QTemporaryDir>

#include <algorithm>
#include <cmath>
#include <unordered_map>

namespace {
constexpr qint64 max_exchange_bytes = 512 * 1024 * 1024;
constexpr qsizetype floats_per_face = 18;

void configure(QDataStream &stream) {
    stream.setByteOrder(QDataStream::LittleEndian);
    stream.setFloatingPointPrecision(QDataStream::SinglePrecision);
}

QVector3D point(const QVector<float> &mesh, qsizetype offset) {
    return {mesh.at(offset), mesh.at(offset + 1), mesh.at(offset + 2)};
}

bool finite(const QVector3D &value) {
    return std::isfinite(value.x()) && std::isfinite(value.y()) && std::isfinite(value.z());
}

struct PointHash {
    size_t operator()(const std::array<float, 3> &point) const {
        const std::hash<float> hash;
        return (hash(point[0]) * 31 + hash(point[1])) * 31 + hash(point[2]);
    }
};

bool writeRequest(const QString &path, const SceneObject &object, qsizetype first, qsizetype end,
                  qsizetype exterior, const HollowSettings &hollow, const PunchSettings *punch,
                  QString &error) {
    const auto faces = end - first;
    if (faces <= 0 || faces > max_exchange_bytes / 48 || exterior > faces) {
        error = "Model exceeds the geometry exchange limit or has no triangles.";
        return false;
    }
    QVector<QVector3D> vertices;
    QVector<qint32> indices;
    indices.reserve(faces * 3);
    std::unordered_map<std::array<float, 3>, qint32, PointHash> welded;
    const auto &mesh = object.visual.model_vertices;
    const auto &transform = object.display_transform;
    const bool mirrored = transform.determinant() < 0.0f;
    for (qsizetype face = first; face < end; ++face) {
        for (int vertex = 0; vertex < 3; ++vertex) {
            const int order = mirrored && vertex > 0 ? 3 - vertex : vertex;
            const auto p = transform.map(point(mesh, face * floats_per_face + order * 6));
            if (!finite(p)) {
                error = "The model contains invalid vertex coordinates.";
                return false;
            }
            const auto entry = welded.try_emplace({p.x(), p.y(), p.z()}, qint32(vertices.size()));
            if (entry.second)
                vertices.append(p);
            indices.append(entry.first->second);
        }
    }
    QFile file(path);
    if (!file.open(QIODevice::WriteOnly)) {
        error = file.errorString();
        return false;
    }
    QDataStream stream(&file);
    configure(stream);
    stream << quint32(0x31475357) << quint32(punch != nullptr) << quint32(vertices.size()) << quint32(faces)
           << hollow.thickness << hollow.accuracy << hollow.cell << hollow.radius << hollow.cavity_volume
           << qint32(hollow.filter) << qint32(hollow.cavities) << qint32(hollow.lattice);
    const PunchSettings defaults;
    const auto &hole = punch ? *punch : defaults;
    stream << hole.contact.x() << hole.contact.y() << hole.contact.z()
           << hole.inward.x() << hole.inward.y() << hole.inward.z()
           << hole.inner_radius << hole.outer_radius << hole.depth << hole.extension
           << quint32(hole.keep_plug) << quint32(exterior);
    for (const auto &vertex : vertices)
        stream << vertex.x() << vertex.y() << vertex.z();
    for (auto index : indices)
        stream << index;
    if (stream.status() == QDataStream::Ok && file.flush())
        return true;
    error = "Could not write geometry request.";
    return false;
}

bool readMesh(const QString &path, QVector<QVector3D> &mesh, QString &error) {
    QFile file(path);
    if (!file.open(QIODevice::ReadOnly)) {
        error = file.errorString();
        return false;
    }
    QDataStream stream(&file);
    configure(stream);
    quint32 vertex_count = 0, face_count = 0;
    stream >> vertex_count >> face_count;
    if (stream.status() != QDataStream::Ok || file.size() > max_exchange_bytes ||
        file.size() != 8 + 12 * (qint64(vertex_count) + face_count)) {
        error = "Invalid mesh from the geometry backend.";
        return false;
    }
    QVector<QVector3D> vertices(vertex_count);
    for (auto &vertex : vertices) {
        float x, y, z;
        stream >> x >> y >> z;
        vertex = {x, y, z};
        if (!finite(vertex)) {
            error = "Invalid vertex from the geometry backend.";
            return false;
        }
    }
    mesh.reserve(mesh.size() + qsizetype(face_count) * 3);
    for (qsizetype i = 0; i < qsizetype(face_count) * 3; ++i) {
        quint32 index = 0;
        stream >> index;
        if (index >= vertex_count || stream.status() != QDataStream::Ok) {
            error = "Invalid triangle indices from the geometry backend.";
            return false;
        }
        mesh.append(vertices.at(index));
    }
    return true;
}

bool cavityFlags(const QString &path, qsizetype faces, QVector<bool> &inner, QString &error) {
    QFile file(path);
    if (!file.open(QIODevice::ReadOnly) || file.size() % 4 != 0 || file.size() > faces * 4) {
        error = "Invalid cavity face list from the geometry backend.";
        return false;
    }
    inner.fill(false, faces);
    QDataStream stream(&file);
    configure(stream);
    for (qint64 i = 0, count = file.size() / 4; i < count; ++i) {
        quint32 face = 0;
        stream >> face;
        if (face >= faces || stream.status() != QDataStream::Ok) {
            error = "Invalid cavity face index from the geometry backend.";
            return false;
        }
        inner[face] = true;
    }
    return true;
}

bool readUnchangedFaces(const QString &path, qsizetype faces, qsizetype original,
                        QVector<qsizetype> &sources, QString &error) {
    QFile file(path);
    if (!file.open(QIODevice::ReadOnly) || file.size() % 8 != 0 || file.size() > faces * 8) {
        error = "Invalid unchanged face list from the geometry backend.";
        return false;
    }
    sources.fill(-1, faces);
    QDataStream stream(&file);
    configure(stream);
    for (qint64 i = 0, count = file.size() / 8; i < count; ++i) {
        quint32 face, source;
        stream >> face >> source;
        if (stream.status() != QDataStream::Ok || face >= faces || source >= original) {
            error = "Invalid unchanged face index from the geometry backend.";
            return false;
        }
        sources[face] = source;
    }
    return true;
}

GeometryEditResult run(QWidget *parent, const QString &executable, const QTemporaryDir &directory,
                       const QString &name, bool punching, QString &error) {
    if (executable.isEmpty()) {
        error = "Could not locate the NCSlicer Rust backend.";
        return GeometryEditResult::Failed;
    }
    QProcess process;
    process.setWorkingDirectory(directory.path());
    process.setStandardOutputFile(QProcess::nullDevice());
    process.start(executable, {"geometry-edit", directory.filePath("request.bin"), directory.path()});
    QProgressDialog progress((punching ? "Punching " : "Hollowing ") + name, "Cancel", 0, 0, parent);
    progress.setWindowModality(Qt::WindowModal);
    progress.setMinimumDuration(0);
    progress.show();
    QElapsedTimer timer;
    timer.start();
    while (process.state() != QProcess::NotRunning) {
        process.waitForFinished(50);
        QCoreApplication::processEvents();
        if (progress.wasCanceled() || timer.elapsed() > 600'000) {
            process.kill();
            process.waitForFinished(3000);
            if (progress.wasCanceled())
                return GeometryEditResult::Cancelled;
            error = "Geometry calculation timed out.";
            return GeometryEditResult::Failed;
        }
    }
    if (!punching && process.exitStatus() == QProcess::NormalExit && process.exitCode() == 2)
        return GeometryEditResult::NoCavity;
    if (process.exitStatus() != QProcess::NormalExit || process.exitCode() != 0 ||
        process.error() == QProcess::FailedToStart) {
        error = QString::fromLocal8Bit(process.readAllStandardError().left(2000)).trimmed();
        if (error.isEmpty())
            error = "Geometry backend failed: " + process.errorString();
        return GeometryEditResult::Failed;
    }
    return GeometryEditResult::Changed;
}

void appendLocal(QVector<QVector3D> &target, const QVector<float> &mesh, qsizetype first, qsizetype end) {
    for (auto i = first * floats_per_face; i < end * floats_per_face; i += 6)
        target.append(point(mesh, i));
}

void appendResult(QVector<QVector3D> &target, const QVector<QVector3D> &mesh, qsizetype offset,
                  const QMatrix4x4 &inverse, bool mirrored) {
    for (int vertex = 0; vertex < 3; ++vertex) {
        const int order = mirrored && vertex > 0 ? 3 - vertex : vertex;
        target.append(inverse.map(mesh.at(offset + order)));
    }
}

bool saveGeometry(SceneObject &object, const QVector<QVector3D> &mesh,
                  const std::shared_ptr<QTemporaryDir> &directory, const QString &name, QString &error,
                  const QVector<qsizetype> &original_faces = {}) {
    if (mesh.isEmpty() || mesh.size() / 3 > 20'000'000) {
        error = "The resulting model is empty or too large to display.";
        return false;
    }
    const auto path = directory->filePath(name);
    QFile file(path);
    if (!file.open(QIODevice::WriteOnly) || file.write(QByteArray(80, '\0')) != 80) {
        error = file.errorString();
        return false;
    }
    QDataStream output(&file);
    configure(output);
    output << quint32(mesh.size() / 3);
    SceneData visual;
    visual.build_volume = object.visual.build_volume;
    visual.model_vertices.reserve(mesh.size() * 6);
    visual.minimum = visual.maximum = mesh.front();
    constexpr int block_size = 256 * 3;
    for (qsizetype i = 0; i < mesh.size(); i += 3) {
        if (i % block_size == 0)
            visual.model_bounds_blocks.append({int(i), 0, mesh.at(i), mesh.at(i)});
        auto &block = visual.model_bounds_blocks.last();
        const auto normal = QVector3D::normal(mesh.at(i + 1) - mesh.at(i), mesh.at(i + 2) - mesh.at(i));
        output << normal.x() << normal.y() << normal.z();
        const auto source = original_faces.value(i / 3, -1);
        for (int v = 0; v < 3; ++v) {
            const auto &p = mesh.at(i + v);
            output << p.x() << p.y() << p.z();
            const auto shading_normal = source >= 0
                ? point(object.visual.model_vertices, source * floats_per_face + v * 6 + 3) : normal;
            visual.model_vertices << p.x() << p.y() << p.z()
                                  << shading_normal.x() << shading_normal.y() << shading_normal.z();
            for (int axis = 0; axis < 3; ++axis) {
                block.minimum[axis] = std::min(block.minimum[axis], p[axis]);
                block.maximum[axis] = std::max(block.maximum[axis], p[axis]);
                visual.minimum[axis] = std::min(visual.minimum[axis], p[axis]);
                visual.maximum[axis] = std::max(visual.maximum[axis], p[axis]);
            }
        }
        block.count += 3;
        output << quint16(0);
    }
    if (output.status() != QDataStream::Ok || !file.flush()) {
        error = "Could not save edited geometry.";
        return false;
    }
    visual.source_minimum = visual.minimum;
    visual.source_maximum = visual.maximum;
    const auto previous_origin = object.display_transform.column(3).toVector3D();
    object.visual = std::move(visual);
    const QFileInfo source(path);
    object.visual_source_bytes = source.size();
    object.visual_source_modified = source.lastModified().toMSecsSinceEpoch();
    object.edited_mesh_directory = directory;
    object.edited_mesh_path = path;
    object.workshop_node.reset();
    object.workshop_saved_supports = false;
    object.model_linear_transform.reset();
    object.updateModelTransform();
    object.move += previous_origin - object.display_transform.column(3).toVector3D();
    object.updateModelTransform();
    object.live_key.reset();
    object.live_supports.clear();
    object.live_automatic_contacts.clear();
    object.supports.automatic_contacts.reset();
    object.live_valid = false;
    object.live_dirty = true;
    object.live_support_count = 0;
    return true;
}
} // namespace

bool extractModelPart(SceneObject &object, const QVector<qsizetype> &faces,
                      const std::shared_ptr<QTemporaryDir> &directory, qsizetype number, QString &error) {
    // Use the full mesh, including its original per-corner normals. saveGeometry
    // moves the pivot to the part while preserving its placement on the plate.
    QVector<QVector3D> vertices;
    vertices.reserve(faces.size() * 3);
    for (const qsizetype face : faces)
        appendLocal(vertices, object.visual.model_vertices, face, face + 1);
    return saveGeometry(object, vertices, directory, QString("part-%1.stl").arg(number), error, faces);
}

GeometryEditResult editGeometry(QWidget *parent, const QString &executable, SceneObject &object,
                                const HollowSettings &hollow, const PunchSettings *punch,
                                SceneObject &plug, QString &error) {
    auto directory = std::make_shared<QTemporaryDir>();
    if (!directory->isValid()) {
        error = directory->errorString();
        return GeometryEditResult::Failed;
    }
    bool invertible = false;
    const auto inverse = object.display_transform.inverted(&invertible);
    if (!invertible) {
        error = "Cannot edit a model with a singular transform.";
        return GeometryEditResult::Failed;
    }
    const bool mirrored = object.display_transform.determinant() < 0.0f;
    const auto &source = object.visual.model_vertices;
    const auto total_faces = source.size() / floats_per_face;
    const auto exterior_faces = object.cavity_first ? object.cavity_first : total_faces;
    const auto shell_faces = object.lattice_first ? object.lattice_first : total_faces;
    if (!writeRequest(directory->filePath("request.bin"), object, 0, punch ? shell_faces : exterior_faces,
                      exterior_faces, hollow, punch, error) ||
        (punch && shell_faces < total_faces &&
         !writeRequest(directory->filePath("lattice-input.bin"), object, shell_faces, total_faces,
                       total_faces - shell_faces, hollow, punch, error)))
        return GeometryEditResult::Failed;
    const auto status = run(parent, executable, *directory, object.display_name, punch != nullptr, error);
    if (status != GeometryEditResult::Changed)
        return status;
    QVector<QVector3D> result, extra, combined;
    if (!readMesh(directory->filePath("result.bin"), result, error) ||
        !readMesh(directory->filePath("extra.bin"), extra, error))
        return GeometryEditResult::Failed;
    if (!punch && result.isEmpty() && exterior_faces == total_faces)
        return GeometryEditResult::NoCavity;
    if (punch && result.isEmpty()) {
        error = "Punching returned an empty model.";
        return GeometryEditResult::Failed;
    }
    qsizetype cavity_first = exterior_faces;
    qsizetype lattice_first = 0;
    QVector<qsizetype> original_faces;
    if (punch) {
        QVector<bool> inner;
        QVector<qsizetype> unchanged;
        if (!cavityFlags(directory->filePath("inner.bin"), result.size() / 3, inner, error) ||
            !readUnchangedFaces(directory->filePath("unchanged.bin"), result.size() / 3, shell_faces, unchanged, error))
            return GeometryEditResult::Failed;
        const auto append_face = [&](qsizetype i) {
            const qsizetype original = unchanged.at(i);
            original_faces.append(original);
            if (original >= 0)
                appendLocal(combined, source, original, original + 1);
            else
                appendResult(combined, result, i * 3, inverse, mirrored);
        };
        for (qsizetype i = 0; i < inner.size(); ++i)
            if (!inner.at(i))
                append_face(i);
        cavity_first = combined.size() / 3;
        for (qsizetype i = 0; i < inner.size(); ++i)
            if (inner.at(i))
                append_face(i);
        lattice_first = combined.size() / 3;
        const auto lattice_path = directory->filePath("lattice.bin");
        const auto plug_shell_faces = extra.size() / 3;
        if (QFileInfo::exists(lattice_path)) {
            QVector<QVector3D> lattice;
            if (!readMesh(lattice_path, lattice, error) ||
                !readMesh(directory->filePath("plug-lattice.bin"), extra, error))
                return GeometryEditResult::Failed;
            for (qsizetype i = 0; i < lattice.size(); i += 3)
                appendResult(combined, lattice, i, inverse, mirrored);
        } else {
            appendLocal(combined, source, shell_faces, total_faces);
            for (auto face = shell_faces; face < total_faces; ++face)
                original_faces.append(face);
        }
        if (!extra.isEmpty()) {
            // The plug is an independent part at its original position in the plate.
            plug.path = object.path;
            plug.display_name = object.display_name + " (plug)";
            for (auto &vertex : extra)
                vertex.setZ(vertex.z() + float(object.live_lift));
            if (!saveGeometry(plug, extra, directory, "plug.stl", error))
                return GeometryEditResult::Failed;
            if (plug_shell_faces > 0 && plug_shell_faces < extra.size() / 3)
                plug.cavity_first = plug.lattice_first = plug_shell_faces;
        }
    } else {
        appendLocal(combined, source, 0, exterior_faces);
        for (qsizetype face = 0; face < exterior_faces; ++face)
            original_faces.append(face);
        for (qsizetype i = 0; i < result.size(); i += 3)
            appendResult(combined, result, i, inverse, mirrored);
        lattice_first = combined.size() / 3;
        for (qsizetype i = 0; i < extra.size(); i += 3)
            appendResult(combined, extra, i, inverse, mirrored);
    }
    const bool automatic_z = std::abs(object.move.z()) <= 1.0e-6f;
    if (!saveGeometry(object, combined, directory, "model.stl", error, original_faces))
        return GeometryEditResult::Failed;
    if (automatic_z) {
        object.move.setZ(0.0f);
        object.updateModelTransform();
    }
    object.cavity_first = cavity_first;
    object.lattice_first = lattice_first;
    for (const auto *name : {"request.bin", "result.bin", "extra.bin", "inner.bin", "unchanged.bin",
                            "lattice-input.bin", "lattice.bin", "plug-lattice.bin"})
        QFile::remove(directory->filePath(name));
    return GeometryEditResult::Changed;
}
