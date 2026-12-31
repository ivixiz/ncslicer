#include "scene.hpp"

#include <QDataStream>
#include <QFile>
#include <QFileInfo>

#include <algorithm>
#include <cmath>
#include <limits>

bool supportedModel(const QString &path) {
    const QString extension = QFileInfo(path).suffix().toLower();
    return extension == "stl" || extension == "3mf" || extension == "step" ||
           extension == "stp" || extension == "iges" || extension == "igs";
}

bool supportedGerber(const QString &path) {
    const QString extension = QFileInfo(path).suffix().toLower();
    static const QStringList extensions{
        "gbr", "ger", "pho", "gtl", "gbl", "gts", "gbs", "gto",
        "gbo", "gm1", "gm2", "gko", "gml", "gp1", "gp2"};
    return extensions.contains(extension);
}

bool supportedDrill(const QString &path) {
    const QString extension = QFileInfo(path).suffix().toLower();
    return extension == "drl" || extension == "xln" || extension == "exc";
}

bool supportedSvg(const QString &path) {
    return QFileInfo(path).suffix().compare("svg", Qt::CaseInsensitive) == 0;
}

bool supportedArtwork(const QString &path) {
    return supportedGerber(path) || supportedDrill(path) || supportedSvg(path);
}

static bool readVec3(QDataStream &stream, QVector3D &result) {
    float x, y, z;
    stream >> x >> y >> z;
    result = QVector3D(x, y, z);
    return stream.status() == QDataStream::Ok;
}

static void appendTriangle(QVector<float> &target, const QVector3D (&points)[3]) {
    QVector3D normal = QVector3D::normal(points[1] - points[0], points[2] - points[0]);
    if (normal.lengthSquared() == 0.0f)
        normal = QVector3D(0.0f, 0.0f, 1.0f);
    for (const QVector3D &point : points) {
        target << point.x() << point.y() << point.z();
        target << normal.x() << normal.y() << normal.z();
    }
}

bool loadScene(const QString &path, SceneData &scene, QString &error, ImportParts *import_parts) {
    if (import_parts)
        import_parts->clear();
    QFile file(path);
    if (!file.open(QIODevice::ReadOnly)) {
        error = file.errorString();
        return false;
    }
    if (file.read(8) != QByteArray("ACVSCN1\0", 8)) {
        error = "Not an Anycubic viewer scene";
        return false;
    }
    QDataStream stream(&file);
    stream.setByteOrder(QDataStream::LittleEndian);
    stream.setFloatingPointPrecision(QDataStream::SinglePrecision);
    quint32 version, model_count, support_count, layer_count;
    float build_x, build_y, build_z;
    stream >> version >> build_x >> build_y >> build_z;
    stream >> model_count >> support_count >> layer_count;
    if ((version < 1 || version > 3) || model_count > 20'000'000 || support_count > 20'000'000 ||
        layer_count > 100'000) {
        error = "Unsupported or unreasonable viewer scene header";
        return false;
    }
    scene = SceneData{};
    scene.build_volume = QVector3D(build_x, build_y, build_z);
    scene.model_vertices.reserve(static_cast<qsizetype>(model_count) * 18);
    scene.support_vertices.reserve(static_cast<qsizetype>(support_count) * 18);
    QVector3D minimum(std::numeric_limits<float>::max(), std::numeric_limits<float>::max(),
                      std::numeric_limits<float>::max());
    QVector3D maximum = -minimum;
    bool has_point = false;
    auto readTriangles = [&](quint32 count, QVector<float> &vertices, bool index_model) {
        constexpr int block_triangles = 256;
        const bool has_normals = index_model ? version == 2 : version == 3;
        QVector3D block_minimum, block_maximum;
        for (quint32 index = 0; index < count; ++index) {
            QVector3D points[3];
            QVector3D normals[3];
            bool first_in_block = index % block_triangles == 0;
            for (int i = 0; i < 3; ++i) {
                auto &point = points[i];
                if (!readVec3(stream, point) || (has_normals && !readVec3(stream, normals[i])))
                    return false;
                has_point = true;
                minimum.setX(std::min(minimum.x(), point.x()));
                minimum.setY(std::min(minimum.y(), point.y()));
                minimum.setZ(std::min(minimum.z(), point.z()));
                maximum.setX(std::max(maximum.x(), point.x()));
                maximum.setY(std::max(maximum.y(), point.y()));
                maximum.setZ(std::max(maximum.z(), point.z()));
                if (index_model) {
                    if (first_in_block) {
                        block_minimum = block_maximum = point;
                        first_in_block = false;
                    } else {
                        for (int axis = 0; axis < 3; ++axis) {
                            block_minimum[axis] = std::min(block_minimum[axis], point[axis]);
                            block_maximum[axis] = std::max(block_maximum[axis], point[axis]);
                        }
                    }
                }
            }
            if (has_normals) {
                for (int i = 0; i < 3; ++i) {
                    const auto &p = points[i];
                    const auto &n = normals[i];
                    vertices << p.x() << p.y() << p.z() << n.x() << n.y() << n.z();
                }
            } else {
                appendTriangle(vertices, points);
            }
            if (index_model && ((index + 1) % block_triangles == 0 || index + 1 == count)) {
                const int first = int(index) / block_triangles * block_triangles;
                scene.model_bounds_blocks.append(
                    {first * 3, (int(index) - first + 1) * 3, block_minimum, block_maximum});
            }
        }
        return true;
    };
    if (!readTriangles(model_count, scene.model_vertices, true) ||
        !readTriangles(support_count, scene.support_vertices, false)) {
        error = "Viewer scene ended inside a triangle array";
        return false;
    }
    if (has_point) {
        scene.minimum = minimum;
        scene.maximum = maximum;
    }

    scene.layers.reserve(layer_count);
    quint64 total_points = 0;
    for (quint32 layer_index = 0; layer_index < layer_count; ++layer_index) {
        LayerData layer;
        quint32 contour_count;
        stream >> layer.z >> contour_count;
        if (contour_count > 1'000'000) {
            error = "Unreasonable contour count in viewer scene";
            return false;
        }
        layer.contours.reserve(contour_count);
        for (quint32 contour_index = 0; contour_index < contour_count; ++contour_index) {
            quint32 point_count;
            stream >> point_count;
            total_points += point_count;
            if (point_count > 10'000'000 || total_points > 100'000'000) {
                error = "Unreasonable point count in viewer scene";
                return false;
            }
            QVector<QVector2D> contour;
            contour.reserve(point_count);
            for (quint32 point_index = 0; point_index < point_count; ++point_index) {
                float x, y;
                stream >> x >> y;
                contour.append(QVector2D(x, y));
                has_point = true;
                minimum.setX(std::min(minimum.x(), x));
                minimum.setY(std::min(minimum.y(), y));
                minimum.setZ(std::min(minimum.z(), layer.z));
                maximum.setX(std::max(maximum.x(), x));
                maximum.setY(std::max(maximum.y(), y));
                maximum.setZ(std::max(maximum.z(), layer.z + 0.05f));
            }
            layer.contours.append(std::move(contour));
        }
        scene.layers.append(std::move(layer));
    }
    if (stream.status() != QDataStream::Ok) {
        error = "Viewer scene is truncated";
        return false;
    }
    const auto trailer = file.read(8);
    if (import_parts && trailer == "ACVSPLT1") {
        quint32 count;
        stream >> count;
        if (stream.status() != QDataStream::Ok || count < 2 || count > model_count ||
            file.bytesAvailable() != qint64(model_count) * 4) {
            error = "Invalid model part count";
            return false;
        }
        for (quint32 face = 0; face < model_count; ++face) {
            quint32 id;
            stream >> id;
            // Part IDs are assigned in order of first appearance.
            if (stream.status() != QDataStream::Ok || id >= count || id > import_parts->size()) {
                error = "Invalid model part index";
                return false;
            }
            if (id == import_parts->size())
                import_parts->emplaceBack();
            (*import_parts)[id].append(face);
        }
        if (import_parts->size() != count) {
            error = "Incomplete model part list";
            return false;
        }
    } else if (trailer == "ACVSTAT1") {
        double resin_ml;
        quint32 count;
        stream.setFloatingPointPrecision(QDataStream::DoublePrecision);
        stream >> resin_ml >> count;
        if (stream.status() != QDataStream::Ok || count != layer_count) {
            error = "Invalid viewer print estimates";
            return false;
        }
        PrintEstimates estimates;
        if (std::isfinite(resin_ml) && resin_ml >= 0.0)
            estimates.resin_ml = resin_ml;
        estimates.layer_seconds.resize(count);
        for (quint64 &seconds : estimates.layer_seconds)
            stream >> seconds;
        if (stream.status() != QDataStream::Ok) {
            error = "Viewer print estimates are truncated";
            return false;
        }
        scene.print_estimates = std::move(estimates);
        if (file.read(8) == QByteArray("ACVPART1", 8)) {
            quint32 parts;
            stream >> parts;
            if (stream.status() != QDataStream::Ok || parts > 100'000) {
                error = "Invalid viewer part count";
                return false;
            }
            for (quint32 i = 0; i < parts; ++i) {
                quint32 index, body, supports;
                stream >> index >> body >> supports;
                if (stream.status() != QDataStream::Ok || index > INT_MAX ||
                    body > model_count || supports > support_count ||
                    (i && int(index) <= scene.prepared_parts.back().index)) {
                    error = "Invalid viewer part range";
                    return false;
                }
                model_count -= body;
                support_count -= supports;
                scene.prepared_parts.push_back({int(index), int(body * 3), int(supports * 3)});
            }
            if (model_count || support_count) {
                error = "Incomplete viewer part ranges";
                return false;
            }
        }
    }
    if (has_point) {
        scene.minimum = minimum;
        scene.maximum = maximum;
    }
    scene.source_minimum = scene.minimum;
    scene.source_maximum = scene.maximum;
    return true;
}

QVector2D SceneObject::supportReferenceOrigin(const QVector2D &position) const {
    auto origin = display_transform.column(3).toVector2D();
    if (rotate.z() != support_rotation_z) {
        SceneObject reference = *this;
        reference.rotate.setZ(support_rotation_z);
        reference.updateModelTransform();
        origin = reference.display_transform.column(3).toVector2D();
    }
    return origin + (position - move.toVector2D());
}

QMatrix4x4 SceneObject::placementFrom(const SceneObject &other) const {
    QMatrix4x4 placement;
    if (this != &other) {
        placement.translate(display_transform.column(3).toVector3D());
        placement.rotate(rotate.z() - other.rotate.z(), 0, 0, 1);
        placement.translate(-other.display_transform.column(3).toVector3D());
    }
    return placement;
}

QMatrix4x4 SceneObject::manualSupportTransform() const {
    if (rotate.z() == support_rotation_z && !support_source_xy)
        return {};
    return supportPlacementTransform(
        supportReferenceOrigin(support_source_xy.value_or(move.toVector2D())),
        support_rotation_z);
}

void SceneObject::updateModelTransform(float uniform_scale_ratio) {
    if (visual.model_vertices.isEmpty())
        return;

    // QMatrix4x4 post-multiplies. Rust applies signed scale, then X/Y/Z
    // rotations, then centres the transformed XY bounds and grounds Z.
    QMatrix4x4 linear;
    linear.rotate(rotate.z(), 0, 0, 1);
    linear.rotate(rotate.y(), 0, 1, 0);
    linear.rotate(rotate.x(), 1, 0, 0);
    linear.scale(mirror_x ? -scale.x() : scale.x(),
                 mirror_y ? -scale.y() : scale.y(),
                 mirror_z ? -scale.z() : scale.z());
    if (model_linear_transform && uniform_scale_ratio > 0.0f) {
        // A positive uniform scale preserves which vertices are extrema.
        model_linear_minimum *= uniform_scale_ratio;
        model_linear_maximum *= uniform_scale_ratio;
        model_linear_transform = linear;
    } else if (!model_linear_transform || *model_linear_transform != linear) {
        const QMatrix4x4 &matrix = linear;
        const float *vertices = visual.model_vertices.constData();
        model_linear_minimum = model_linear_maximum =
            matrix.mapVector({vertices[0], vertices[1], vertices[2]});
        for (const auto &block : visual.model_bounds_blocks) {
            // A transformed block AABB can rule out all its vertices as
            // extrema. The remaining vertices give exact bounds for this
            // orientation, including non-rectangular and asymmetric parts.
            int active = 0;
            for (int axis = 0; axis < 3; ++axis) {
                double low = 0.0, high = 0.0;
                for (int input = 0; input < 3; ++input) {
                    const double a = double(matrix(axis, input)) * block.minimum[input];
                    const double b = double(matrix(axis, input)) * block.maximum[input];
                    low += std::min(a, b);
                    high += std::max(a, b);
                }
                // Allow for the float multiply-adds in QMatrix4x4.
                const double epsilon = 1.0e-6 * std::max({1.0, std::abs(low), std::abs(high)});
                if (low - epsilon < model_linear_minimum[axis] ||
                    high + epsilon > model_linear_maximum[axis])
                    active |= 1 << axis;
            }
            if (!active)
                continue;
            for (int i = block.first; i < block.first + block.count; ++i) {
                const float *p = vertices + qsizetype(i) * 6;
                for (int axis = 0; axis < 3; ++axis) {
                    if (!(active & (1 << axis)))
                        continue;
                    const float value = matrix(axis, 0) * p[0] + matrix(axis, 1) * p[1]
                                        + matrix(axis, 2) * p[2];
                    model_linear_minimum[axis] = std::min(model_linear_minimum[axis], value);
                    model_linear_maximum[axis] = std::max(model_linear_maximum[axis], value);
                }
            }
        }
        model_linear_transform = linear;
    }
    const QVector3D centre = (model_linear_minimum + model_linear_maximum) * 0.5f;
    const QVector3D translation = move - QVector3D(centre.x(), centre.y(), model_linear_minimum.z());
    display_transform = linear;
    display_transform.setColumn(3, QVector4D(translation, 1.0f));
    visual.minimum = model_linear_minimum + translation;
    visual.maximum = model_linear_maximum + translation;
}

QString number(double value) { return QString::number(value, 'g', 15); }

QString triplet(const QVector3D &value) {
    return number(value.x()) + "," + number(value.y()) + "," + number(value.z());
}
