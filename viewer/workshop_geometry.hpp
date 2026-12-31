#pragma once

#include "scene.hpp"

class QWidget;

struct HollowSettings {
    float thickness = 2.0f;
    float accuracy = 1.0f;
    int filter = 0;
    int cavities = 1;
    float cavity_volume = 0.1f;
    int lattice = 2;
    float cell = 5.0f;
    float radius = 1.0f;
};

struct PunchSettings {
    QVector3D contact, inward;
    float inner_radius = 1.5f;
    float outer_radius = 1.5f;
    float depth = 3.0f;
    float extension = 2.0f;
    bool keep_plug = false;
};

enum class GeometryEditResult { Changed, NoCavity, Cancelled, Failed };

bool extractModelPart(SceneObject &object, const QVector<qsizetype> &faces,
                      const std::shared_ptr<QTemporaryDir> &directory, qsizetype number, QString &error);

GeometryEditResult editGeometry(QWidget *parent, const QString &executable, SceneObject &object,
                                const HollowSettings &hollow, const PunchSettings *punch,
                                SceneObject &plug, QString &error);
