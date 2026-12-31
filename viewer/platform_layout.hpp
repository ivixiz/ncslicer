#pragma once

#include <QPointF>
#include <QSizeF>

#include <optional>
#include <vector>

struct SceneObject;

enum class LayoutStartPosition { TopRight, TopLeft, BottomRight, BottomLeft, Center };

struct PlatformLayoutOptions {
    QSizeF platform;
    double spacing;
    double margin;
    int rotation_step;
    bool order_by_height;
    LayoutStartPosition start_position;
};

struct PlatformPlacement {
    QPointF pivot;
    int rotation;
};

QPointF layoutPivot(const SceneObject &object);

// The result follows the input order. A missing result leaves the scene unchanged.
std::optional<std::vector<PlatformPlacement>> layoutPlatform(
    const std::vector<SceneObject *> &objects, const PlatformLayoutOptions &options);
