#include "workshop_geometry.hpp"

#include <QCoreApplication>
#include <QCryptographicHash>
#include <QDataStream>
#include <QDir>
#include <QElapsedTimer>
#include <QFile>
#include <QFileInfo>
#include <QProcess>
#include <QProgressDialog>
#include <QStandardPaths>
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

bool writeRequest(const QString &path, const SceneObject &object, qsizetype faces,
                  qsizetype exterior, const HollowSettings &hollow, const PunchSettings *punch,
                  QString &error) {
    if (faces <= 0 || faces > max_exchange_bytes / 48 || exterior > faces) {
        error = "Model exceeds the Workshop geometry exchange limit or has no triangles.";
        return false;
    }
    QVector<QVector3D> vertices;
    QVector<qint32> indices;
    indices.reserve(faces * 3);
    std::unordered_map<std::array<float, 3>, qint32, PointHash> welded;
    const auto &mesh = object.visual.model_vertices;
    const auto &transform = object.display_transform;
    const bool mirrored = transform.determinant() < 0.0f;
    for (qsizetype face = 0; face < faces; ++face) {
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
    error = "Could not write Workshop geometry request.";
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
        error = "Invalid mesh from Photon Workshop.";
        return false;
    }
    QVector<QVector3D> vertices(vertex_count);
    for (auto &vertex : vertices) {
        float x, y, z;
        stream >> x >> y >> z;
        vertex = {x, y, z};
        if (!finite(vertex)) {
            error = "Invalid vertex from Photon Workshop.";
            return false;
        }
    }
    mesh.reserve(qsizetype(face_count) * 3);
    for (qsizetype i = 0; i < qsizetype(face_count) * 3; ++i) {
        quint32 index = 0;
        stream >> index;
        if (index >= vertex_count || stream.status() != QDataStream::Ok) {
            error = "Invalid triangle indices from Photon Workshop.";
            return false;
        }
        mesh.append(vertices.at(index));
    }
    return true;
}

bool cavityFlags(const QString &path, qsizetype faces, QVector<bool> &inner, QString &error) {
    QFile file(path);
    if (!file.open(QIODevice::ReadOnly) || file.size() % 4 != 0 || file.size() > faces * 4) {
        error = "Invalid cavity face list from Photon Workshop.";
        return false;
    }
    inner.fill(false, faces);
    QDataStream stream(&file);
    configure(stream);
    for (qint64 i = 0, count = file.size() / 4; i < count; ++i) {
        quint32 face = 0;
        stream >> face;
        if (face >= faces || stream.status() != QDataStream::Ok) {
            error = "Invalid cavity face index from Photon Workshop.";
            return false;
        }
        inner[face] = true;
    }
    return true;
}

bool installedDll(const QDir &directory, const QString &name, const QByteArray &md5) {
    QFile file(directory.filePath(name));
    QCryptographicHash hash(QCryptographicHash::Md5);
    return file.open(QIODevice::ReadOnly) && hash.addData(&file) && hash.result().toHex() == md5;
}

GeometryEditResult run(QWidget *parent, const QTemporaryDir &directory, const QString &name,
                       bool punching, QString &error) {
    const auto wine = QStandardPaths::findExecutable("wine");
    const auto exe = QDir(QCoreApplication::applicationDirPath()).filePath("workshop_geometry.exe");
    if (wine.isEmpty() || !QFileInfo::exists(exe)) {
        error = "Hollow/Punching requires Wine and the Workshop geometry helper built with Clang/LLVM.";
        return GeometryEditResult::Failed;
    }
    const QDir installation(qEnvironmentVariable("ANYCUBIC_WORKSHOP_DIR",
        "/mnt/C/Program Files/AnycubicPhotonWorkshop"));
    const bool supported = punching
        ? installedDll(installation, "AcPerforate.dll", "e5c4f37ea72f12c8f3978c88f9de980e")
        : installedDll(installation, "VoxMeshData.dll", "32cb5deb04f7835143b445319eada5f1") &&
          installedDll(installation, "VoxSDKTriangleHollow.dll", "5e91faef758548bca1e6e4459b13a794");
    if (!supported) {
        error = "Photon Workshop 4.1.8 geometry DLLs were not found in " + installation.absolutePath();
        return GeometryEditResult::Failed;
    }
    auto environment = QProcessEnvironment::systemEnvironment();
    environment.remove("DISPLAY");
    environment.remove("WAYLAND_DISPLAY");
    environment.insert("WINEDEBUG", "-all");
    const auto overrides = environment.value("WINEDLLOVERRIDES");
    // Wine's built-in OpenMP runtime leaves incomplete octree nodes in Hollow.
    environment.insert("WINEDLLOVERRIDES", "vcomp140=n,b;winedbg.exe=d" +
                       (overrides.isEmpty() ? QString{} : ";" + overrides));
    environment.insert("ANYCUBIC_WORKSHOP_WINDOWS_DIR",
                       "Z:" + QDir::cleanPath(installation.absolutePath()).replace('/', '\\'));
    QProcess process;
    process.setWorkingDirectory(directory.path());
    process.setProcessEnvironment(environment);
    process.setStandardOutputFile(QProcess::nullDevice());
    process.start(wine, {exe});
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
            error = "Photon Workshop geometry calculation timed out.";
            return GeometryEditResult::Failed;
        }
    }
    if (!punching && process.exitStatus() == QProcess::NormalExit && process.exitCode() == 2)
        return GeometryEditResult::NoCavity;
    if (process.exitStatus() != QProcess::NormalExit || process.exitCode() != 0 ||
        process.error() == QProcess::FailedToStart) {
        error = QString::fromLocal8Bit(process.readAllStandardError().left(2000)).trimmed();
        if (error.isEmpty())
            error = "Photon Workshop geometry helper failed: " + process.errorString();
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
                  const std::shared_ptr<QTemporaryDir> &directory, const QString &name, QString &error) {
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
        for (int v = 0; v < 3; ++v) {
            const auto &p = mesh.at(i + v);
            output << p.x() << p.y() << p.z();
            visual.model_vertices << p.x() << p.y() << p.z() << normal.x() << normal.y() << normal.z();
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
    object.live_valid = false;
    object.live_dirty = true;
    object.live_support_count = 0;
    return true;
}
} // namespace

GeometryEditResult editWorkshopGeometry(QWidget *parent, SceneObject &object,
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
    if (!writeRequest(directory->filePath("request.bin"), object, punch ? shell_faces : exterior_faces,
                      exterior_faces, hollow, punch, error))
        return GeometryEditResult::Failed;
    const auto status = run(parent, *directory, object.display_name, punch != nullptr, error);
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
    if (punch) {
        QVector<bool> inner;
        if (!cavityFlags(directory->filePath("inner.bin"), result.size() / 3, inner, error))
            return GeometryEditResult::Failed;
        for (qsizetype i = 0; i < inner.size(); ++i)
            if (!inner.at(i))
                appendResult(combined, result, i * 3, inverse, mirrored);
        cavity_first = combined.size() / 3;
        for (qsizetype i = 0; i < inner.size(); ++i)
            if (inner.at(i))
                appendResult(combined, result, i * 3, inverse, mirrored);
        lattice_first = combined.size() / 3;
        appendLocal(combined, source, shell_faces, total_faces);
        if (!extra.isEmpty()) {
            // The plug is an independent part at its original position in the plate.
            plug.path = object.path;
            plug.display_name = object.display_name + " (plug)";
            for (auto &vertex : extra)
                vertex.setZ(vertex.z() + float(object.live_lift));
            if (!saveGeometry(plug, extra, directory, "plug.stl", error))
                return GeometryEditResult::Failed;
        }
    } else {
        appendLocal(combined, source, 0, exterior_faces);
        for (qsizetype i = 0; i < result.size(); i += 3)
            appendResult(combined, result, i, inverse, mirrored);
        lattice_first = combined.size() / 3;
        for (qsizetype i = 0; i < extra.size(); i += 3)
            appendResult(combined, extra, i, inverse, mirrored);
    }
    if (!saveGeometry(object, combined, directory, "model.stl", error))
        return GeometryEditResult::Failed;
    object.cavity_first = cavity_first;
    object.lattice_first = lattice_first;
    for (const auto *name : {"request.bin", "result.bin", "extra.bin", "inner.bin"})
        QFile::remove(directory->filePath(name));
    return GeometryEditResult::Changed;
}
