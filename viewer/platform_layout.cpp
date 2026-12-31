#include "platform_layout.hpp"

#include "scene.hpp"

#include <QLineF>
#include <QRectF>
#include <QtMath>

#include <algorithm>
#include <cmath>
#include <numeric>
#include <tuple>
#include <utility>

namespace {

using Polygon = std::vector<QPointF>;
constexpr double tolerance = 1e-7;

double cross(const QPointF &a, const QPointF &b) {
    return a.x() * b.y() - a.y() * b.x();
}

template<class F>
void forEdges(const Polygon &polygon, F visit) {
    for (std::size_t i = 0; i < polygon.size(); ++i)
        visit(polygon[i], polygon[(i + 1) % polygon.size()]);
}

Polygon convexHull(Polygon points) {
    std::sort(points.begin(), points.end(), [](const QPointF &a, const QPointF &b) {
        return std::pair(a.x(), a.y()) < std::pair(b.x(), b.y());
    });
    points.erase(std::unique(points.begin(), points.end(), [](const QPointF &a, const QPointF &b) {
        return a.x() == b.x() && a.y() == b.y();
    }), points.end());
    if (points.size() <= 2)
        return points;

    Polygon result;
    const auto append = [&result](const QPointF &point, std::size_t first) {
        while (result.size() >= first + 2 &&
               cross(result.back() - result[result.size() - 2], point - result.back()) <= 0)
            result.pop_back();
        result.push_back(point);
    };
    for (const auto &point : points)
        append(point, 0);
    const auto first = result.size() - 1;
    for (auto point = points.rbegin() + 1; point != points.rend(); ++point)
        append(*point, first);
    result.pop_back();
    return result;
}

struct Footprint {
    Polygon polygon;
    QRectF bounds;
};

Footprint withBounds(Polygon polygon) {
    QPointF low = polygon.front();
    QPointF high = low;
    for (const auto &point : polygon) {
        low = {std::min(low.x(), point.x()), std::min(low.y(), point.y())};
        high = {std::max(high.x(), point.x()), std::max(high.y(), point.y())};
    }
    return {std::move(polygon), QRectF(low, high)};
}

Polygon project(const SceneObject &object, const QPointF &pivot) {
    Polygon points;
    const auto include = [&](const QVector3D &world) {
        if (!std::isfinite(world.x()) || !std::isfinite(world.y()))
            return;
        points.push_back(world.toPointF() - pivot);
        // Reduce large triangle soups in batches. Only the hull vertices can
        // contribute to the hull of the complete mesh.
        if (points.size() % 8192 == 0) {
            auto hull = convexHull(std::move(points));
            if (hull.size() < hull.capacity() / 2)
                hull.shrink_to_fit();
            points = std::move(hull);
        }
    };
    const auto vertices = [&](const QVector<float> &data, const QMatrix4x4 &transform) {
        for (qsizetype i = 0; i + 2 < data.size(); i += 6)
            include(transform.map({data[i], data[i + 1], data[i + 2]}));
    };
    if (object.isModel()) {
        vertices(object.visual.model_vertices, object.display_transform);
        if (object.live_valid)
            vertices(object.live_supports, object.liveSupportTransform());
    } else {
        for (const auto &layer : object.visual.layers)
            for (const auto &contour : layer.contours)
                for (const auto &point : contour)
                    include(object.display_transform.map(QVector3D(point, layer.z)));
    }
    if (points.size() < 3) {
        for (const auto x : {object.visual.minimum.x(), object.visual.maximum.x()})
            for (const auto y : {object.visual.minimum.y(), object.visual.maximum.y()})
                include({x, y, 0});
    }
    auto hull = convexHull(std::move(points));
    if (hull.size() >= 3 || hull.empty())
        return hull;

    // Give vertical planes and lines a negligible thickness in the projection.
    Polygon expanded;
    for (const auto &point : hull)
        for (const double x : {-0.0001, 0.0001})
            for (const double y : {-0.0001, 0.0001})
                expanded.push_back(point + QPointF(x, y));
    return convexHull(std::move(expanded));
}

double area(const Polygon &polygon) {
    double result = 0.0;
    forEdges(polygon, [&](const auto &a, const auto &b) { result += cross(a, b); });
    return std::abs(result) * 0.5;
}

// The sum of convex polygons has the edge directions of both inputs.
Polygon minkowskiSum(const Polygon &a, const Polygon &b) {
    struct Edge { QPointF direction; double angle; };
    std::vector<Edge> edges;
    edges.reserve(a.size() + b.size());
    const auto collect = [&](const QPointF &start, const QPointF &end) {
        const auto direction = end - start;
        double angle = std::atan2(direction.y(), direction.x());
        if (angle < 0)
            angle += qDegreesToRadians(360.0);
        edges.push_back({direction, angle});
    };
    forEdges(a, collect);
    forEdges(b, collect);
    std::sort(edges.begin(), edges.end(), [](const auto &left, const auto &right) {
        return left.angle < right.angle;
    });
    const auto lowest = [](const Polygon &polygon) {
        return *std::min_element(polygon.begin(), polygon.end(), [](const auto &left, const auto &right) {
            return std::pair(left.y(), left.x()) < std::pair(right.y(), right.x());
        });
    };
    QPointF point = lowest(a) + lowest(b);
    Polygon result;
    result.reserve(edges.size());
    for (const auto &edge : edges) {
        result.push_back(point);
        point += edge.direction;
    }
    return convexHull(std::move(result));
}

Polygon clearance(double radius) {
    // Circumscribe a circle so spacing is respected also on slanted edges.
    constexpr int sides = 16;
    const double corner_radius = radius / std::cos(qDegreesToRadians(180.0 / sides));
    Polygon result;
    for (int index = 0; index < sides; ++index) {
        const double angle = qDegreesToRadians((index + 0.5) * 360.0 / sides);
        result.emplace_back(std::cos(angle) * corner_radius, std::sin(angle) * corner_radius);
    }
    return result;
}

bool strictlyInside(const Footprint &footprint, const QPointF &point) {
    if (!footprint.bounds.contains(point))
        return false;
    const auto &polygon = footprint.polygon;
    for (std::size_t i = 0; i < polygon.size(); ++i) {
        const auto &start = polygon[i];
        const auto edge = polygon[(i + 1) % polygon.size()] - start;
        if (cross(edge, point - start) <= tolerance * std::hypot(edge.x(), edge.y()))
            return false;
    }
    return true;
}

double squaredDistance(const QPointF &a, const QPointF &b) {
    const auto delta = a - b;
    return QPointF::dotProduct(delta, delta);
}

QPointF nearestOnSegment(const QPointF &point, const QPointF &a, const QPointF &b) {
    const auto edge = b - a;
    const double length_squared = QPointF::dotProduct(edge, edge);
    if (length_squared == 0.0)
        return a;
    const double fraction = QPointF::dotProduct(point - a, edge) / length_squared;
    return a + edge * std::clamp(fraction, 0.0, 1.0);
}

std::optional<QPointF> firstPosition(const Footprint &part, const QSizeF &bed,
                                     const std::vector<Footprint> &occupied, bool centered) {
    const QPointF low = -part.bounds.topLeft();
    QPointF high(bed.width() - part.bounds.right(), bed.height() - part.bounds.bottom());
    if (high.x() < low.x() - tolerance || high.y() < low.y() - tolerance)
        return std::nullopt;
    high.setX(std::max(high.x(), low.x()));
    high.setY(std::max(high.y(), low.y()));
    const QRectF allowed(low, high);
    const QPointF start = centered ? allowed.center() : allowed.topLeft();
    Polygon reflected;
    reflected.reserve(part.polygon.size());
    for (const auto &point : part.polygon)
        reflected.push_back(-point);

    // A no-fit polygon describes the translations that would overlap a
    // placed footprint, including its spacing buffer.
    std::vector<Footprint> obstacles;
    for (const auto &placed : occupied) {
        auto obstacle = withBounds(minkowskiSum(placed.polygon, reflected));
        if (obstacle.bounds.right() >= low.x() && obstacle.bounds.left() <= high.x() &&
            obstacle.bounds.bottom() >= low.y() && obstacle.bounds.top() <= high.y())
            obstacles.push_back(std::move(obstacle));
    }

    std::optional<QPointF> best;
    double best_distance = 0.0;
    const auto consider = [&](QPointF position) {
        if (position.x() < low.x() - tolerance || position.x() > high.x() + tolerance ||
            position.y() < low.y() - tolerance || position.y() > high.y() + tolerance)
            return;
        position.setX(std::clamp(position.x(), low.x(), high.x()));
        position.setY(std::clamp(position.y(), low.y(), high.y()));
        const double distance = centered ? squaredDistance(position, start) : 0.0;
        if (best) {
            const bool later = position.y() > best->y() + tolerance ||
                (std::abs(position.y() - best->y()) <= tolerance && position.x() >= best->x());
            if (centered ? distance >= best_distance : later)
                return;
        }
        if (std::none_of(obstacles.begin(), obstacles.end(), [&](const auto &obstacle) {
                return strictlyInside(obstacle, position);
            })) {
            best = position;
            best_distance = distance;
        }
    };

    consider(start);
    if (best)
        return best;
    const auto edgeCanImprove = [&](const QPointF &a, const QPointF &b) {
        if (!best)
            return true;
        return centered ? squaredDistance(start, nearestOnSegment(start, a, b)) <= best_distance + tolerance
                        : std::min(a.y(), b.y()) <= best->y() + tolerance;
    };
    const Polygon boundary{allowed.topLeft(), allowed.topRight(),
                           allowed.bottomRight(), allowed.bottomLeft()};
    for (const auto &corner : boundary)
        consider(corner);
    const auto intersect = [&](const QLineF &edge, const QPointF &a, const QPointF &b) {
        QPointF position;
        if (edge.intersects(QLineF(a, b), &position) == QLineF::BoundedIntersection)
            consider(position);
    };
    for (const auto &obstacle : obstacles) {
        forEdges(obstacle.polygon, [&](const auto &a, const auto &b) {
            consider(a);
            // The closest free position can lie along an edge between vertices.
            if (centered)
                consider(nearestOnSegment(start, a, b));
            if (!edgeCanImprove(a, b))
                return;
            const QLineF edge(a, b);
            forEdges(boundary, [&](const auto &p, const auto &q) { intersect(edge, p, q); });
        });
    }
    if (!centered && best && best->y() <= low.y() + tolerance)
        return best;

    for (std::size_t i = 0; i < obstacles.size(); ++i) {
        forEdges(obstacles[i].polygon, [&](const auto &a, const auto &b) {
            if (!edgeCanImprove(a, b))
                return;
            const QLineF edge(a, b);
            for (std::size_t j = 0; j < i; ++j) {
                const auto &other = obstacles[j];
                if (std::max(a.x(), b.x()) < other.bounds.left() ||
                    std::min(a.x(), b.x()) > other.bounds.right() ||
                    std::max(a.y(), b.y()) < other.bounds.top() ||
                    std::min(a.y(), b.y()) > other.bounds.bottom())
                    continue;
                forEdges(other.polygon, [&](const auto &p, const auto &q) { intersect(edge, p, q); });
            }
        });
    }
    return best;
}

} // namespace

QPointF layoutPivot(const SceneObject &object) {
    return object.isModel() ? object.move.toPointF()
                            : ((object.visual.minimum + object.visual.maximum) * 0.5f).toPointF();
}

std::optional<std::vector<PlatformPlacement>> layoutPlatform(
    const std::vector<SceneObject *> &objects, const PlatformLayoutOptions &options) {
    const QSizeF bed(options.platform.width() - 2 * options.margin,
                     options.platform.height() - 2 * options.margin);
    if (bed.isEmpty())
        return std::nullopt;
    const bool centered = options.start_position == LayoutStartPosition::Center;
    const bool right = options.start_position == LayoutStartPosition::TopRight ||
                       options.start_position == LayoutStartPosition::BottomRight;
    const bool top = options.start_position == LayoutStartPosition::TopRight ||
                     options.start_position == LayoutStartPosition::TopLeft;
    // In the overhead view +X points right and +Y points toward the top.
    const auto fromCorner = [right, top](const QPointF &point) {
        return QPointF(right ? -point.x() : point.x(), top ? -point.y() : point.y());
    };
    const QPointF bed_center(bed.width() * 0.5, bed.height() * 0.5);
    const QPointF corner = -fromCorner(bed_center);

    std::vector<Polygon> projections;
    std::vector<double> order_values;
    for (const auto *object : objects) {
        auto polygon = project(*object, layoutPivot(*object));
        if (polygon.empty())
            return std::nullopt;
        order_values.push_back(options.order_by_height ? object->visual.maximum.z() - object->visual.minimum.z()
                                                       : area(polygon));
        projections.push_back(std::move(polygon));
    }
    std::vector<std::size_t> order(objects.size());
    std::iota(order.begin(), order.end(), 0);
    std::stable_sort(order.begin(), order.end(), [&](std::size_t a, std::size_t b) {
        return order_values[a] > order_values[b];
    });

    std::vector<PlatformPlacement> result(objects.size());
    std::vector<Footprint> occupied;
    const auto spacing = clearance(options.spacing);
    const int step = options.rotation_step > 0 ? options.rotation_step : 360;
    for (const auto index : order) {
        std::optional<std::tuple<double, double, double, double, int>> best_score;
        QPointF best_position;
        Polygon best_polygon;
        int best_rotation = 0;
        for (int angle = 0; angle < 360; angle += step) {
            const double cosine = std::cos(qDegreesToRadians(double(angle)));
            const double sine = std::sin(qDegreesToRadians(double(angle)));
            Polygon rotated;
            rotated.reserve(projections[index].size());
            for (const auto &point : projections[index])
                rotated.push_back(fromCorner({cosine * point.x() - sine * point.y(),
                                              sine * point.x() + cosine * point.y()}));
            if (right != top)
                std::reverse(rotated.begin(), rotated.end());
            const auto part = withBounds(std::move(rotated));
            const auto position = firstPosition(part, bed, occupied, centered);
            if (!position)
                continue;
            // Rank by the requested start point before comparing orientations.
            const double primary = centered ? squaredDistance(*position + part.bounds.center(), bed_center)
                                            : position->y() + part.bounds.top();
            const double secondary = centered ? 0.0 : position->x() + part.bounds.left();
            const auto score = std::tuple(std::round(primary * 1e6),
                                          std::round(secondary * 1e6),
                                          std::round(part.bounds.height() * 1e6),
                                          std::round(part.bounds.width() * 1e6), angle);
            if (!best_score || score < *best_score) {
                best_score = score;
                best_position = *position;
                best_rotation = angle;
                best_polygon = part.polygon;
            }
        }
        if (!best_score)
            return std::nullopt;

        result[index] = {corner + fromCorner(best_position), best_rotation};
        if (options.spacing > 0)
            best_polygon = minkowskiSum(best_polygon, spacing);
        for (auto &point : best_polygon)
            point += best_position;
        occupied.push_back(withBounds(std::move(best_polygon)));
    }
    return result;
}
