#include "main_window.hpp"
#include "print_view.hpp"

#include <QDoubleSpinBox>
#include <QJsonArray>
#include <QLabel>
#include <QListWidget>
#include <QPushButton>
#include <QSignalBlocker>
#include <QSpinBox>
#include <QStatusBar>
#include <QtMath>

#include <algorithm>
#include <cmath>

namespace {
LinearPattern defaultPattern(const SceneObject &source) {
    const auto size = source.visual.maximum - source.visual.minimum;
    return {0.0, size.x(), size.y(), 0.0};
}

// Grid coordinates stay with the instance even when it is dragged away.
// Count occupied lines so removing the last object in a row or column reduces
// the corresponding field without moving or recreating detached instances.
struct PatternGrid {
    std::vector<SceneObject *> members;
    QList<int> columns{0}, rows{0};

    PatternGrid(const std::vector<std::unique_ptr<SceneObject>> &objects, const SceneObject *source) {
        if (!source || !source->pattern)
            return;
        QSet<int> xs{0}, ys{0};
        for (const auto &item : objects) {
            const auto cell = item->pattern_cell;
            if (item->copy_source_id != source->id || cell.isNull())
                continue;
            members.push_back(item.get());
            xs.insert(cell.x());
            ys.insert(cell.y());
        }
        columns = xs.values();
        rows = ys.values();
        std::sort(columns.begin(), columns.end());
        std::sort(rows.begin(), rows.end());
    }

    QPoint rank(QPoint cell) const {
        return {int(std::lower_bound(columns.begin(), columns.end(), cell.x()) - columns.begin()),
                int(std::lower_bound(rows.begin(), rows.end(), cell.y()) - rows.begin())};
    }
};

bool fitsPlate(const SceneObject &copy, const QVector2D &half) {
    const auto inside = [&](const QVector3D &point) {
        return std::abs(point.x()) <= half.x() && std::abs(point.y()) <= half.y();
    };
    if (!inside(copy.visual.minimum) || !inside(copy.visual.maximum))
        return false;
    if (!copy.live_valid || copy.live_supports.isEmpty())
        return true;
    const auto transform = copy.liveSupportTransform();
    const auto lo = copy.live_support_minimum;
    const auto hi = copy.live_support_maximum;
    // A rotated bounding box can overestimate the footprint of a raft.
    // Only check its vertices when the box actually crosses the boundary.
    for (float x : {lo.x(), hi.x()})
        for (float y : {lo.y(), hi.y()})
            if (!inside(transform.map(QVector3D(x, y, 0)))) {
                const auto &v = copy.live_supports;
                for (qsizetype i = 0; i + 5 < v.size(); i += 6)
                    if (!inside(transform.map(QVector3D(v[i], v[i + 1], v[i + 2]))))
                        return false;
                return true;
            }
    return true;
}
} // namespace

SceneObject *MainWindow::patternSource() const {
    SceneObject *selected = nullptr;
    for (const auto &object : m_objects) {
        if (!object->selected)
            continue;
        if (selected || !object->editable || !object->isModel() || object->visual.model_vertices.isEmpty())
            return nullptr;
        selected = object.get();
    }
    if (!selected || !selected->copy_source_id)
        return selected;
    // A normal paste shares its source, but never joins that source's grid.
    return selected->pattern_cell.isNull() ? nullptr : linkedSource(*selected);
}

void MainWindow::loadPatternControls() {
    const auto *source = patternSource();
    const PatternGrid grid(m_objects, source);
    const auto settings = source ? source->pattern.value_or(defaultPattern(*source)) : LinearPattern{};
    const auto load = [source](auto *field, auto value) {
        const QSignalBlocker blocker(field);
        field->setEnabled(source != nullptr);
        field->setValue(value);
    };
    load(m_pattern_count_x, int(grid.columns.size()));
    load(m_pattern_count_y, int(grid.rows.size()));
    const int total = int(grid.members.size()) + 1;
    m_pattern_total->setText(tr("Total instances: %1").arg(total));
    m_pattern_total->setVisible(grid.rows.size() > 1 && grid.columns.size() > 1);
    load(m_pattern_direction, settings.direction);
    load(m_pattern_offset_x, settings.offset_x);
    load(m_pattern_offset_y, settings.offset_y);
    load(m_pattern_angle, settings.angle);
}

void MainWindow::applyLinearPattern(const QWidget *changed) {
    if (m_loading_controls || m_restoring_history)
        return;
    auto *source = patternSource();
    if (!source || m_manual_edit || m_busy_depth > 0) {
        loadPatternControls();
        return;
    }

    const PatternGrid grid(m_objects, source);
    const int columns = int(grid.columns.size()), rows = int(grid.rows.size());
    const bool edit_x = changed == m_pattern_count_x;
    const bool count_changed = edit_x || changed == m_pattern_count_y;
    const int requested_x = m_pattern_count_x->value(), requested_y = m_pattern_count_y->value();
    if (count_changed && requested_x == columns && requested_y == rows)
        return;
    LinearPattern settings = source->pattern.value_or(defaultPattern(*source));
    if (!count_changed) {
        // Keep the exact, unrounded bounding box while editing other fields.
        if (changed == m_pattern_direction)
            settings.direction = m_pattern_direction->value();
        if (changed == m_pattern_angle)
            settings.angle = m_pattern_angle->value();
        if (changed == m_pattern_offset_x)
            settings.offset_x = m_pattern_offset_x->value();
        if (changed == m_pattern_offset_y)
            settings.offset_y = m_pattern_offset_y->value();
    }
    const double theta = qDegreesToRadians(settings.direction);
    const auto axis = [](double value) { return std::abs(value) < 1e-12 ? 0.0f : float(value); };
    const float cos = axis(std::cos(theta)), sin = axis(std::sin(theta));
    const auto step_x = QVector2D(cos, sin) * float(settings.offset_x);
    const auto step_y = QVector2D(-sin, cos) * float(settings.offset_y);
    const QVector2D half(float(m_zone[0]->value() * 0.5 + 0.0001),
                         float(m_zone[1]->value() * 0.5 + 0.0001));
    // Instances of the same yaw share the exact transformed mesh bounds.
    // Only distinct, newly requested angles need a vertex scan.
    QHash<int, const SceneObject *> poses;
    poses.insert(0, source);
    const auto place = [&](SceneObject &copy, QPoint cell) {
        if ((cell.x() && step_x.isNull()) || (cell.y() && step_y.isNull()))
            return false;
        // Cell orientation is independent of the order in which the axes grew.
        const int angle = int(std::llround(settings.angle * 100) * (cell.x() + cell.y()) % 36000);
        const auto xy = source->move.toVector2D() + step_x * float(cell.x()) + step_y * float(cell.y());
        copy.pattern_cell = cell;
        copy.move = QVector3D(xy, source->move.z());
        copy.copy_yaw_offset = float(angle) / 100.0f;
        const float yaw = source->rotate.z() + copy.copy_yaw_offset;
        copy.rotate.setZ(std::abs(yaw) > 360 ? std::fmod(yaw, 360.0f) : yaw);
        if (const auto *same = poses.value(angle)) {
            copy.model_linear_transform = same->model_linear_transform;
            copy.model_linear_minimum = same->model_linear_minimum;
            copy.model_linear_maximum = same->model_linear_maximum;
        }
        copy.updateModelTransform();
        poses.insert(angle, &copy);
        return fitsPlate(copy, half);
    };

    int keep_x = std::min(requested_x, columns), keep_y = std::min(requested_y, rows);
    bool added = false;
    bool limit_reached = false;
    if (!count_changed) {
        recordHistory(true);
        source->pattern = settings;
        // After a rotation or spacing change, find the largest rectangle
        // anchored at the source that contains no out-of-bounds instance.
        QVector<int> row_limits(rows, columns);
        for (auto *member : grid.members) {
            const auto cell = grid.rank(member->pattern_cell);
            member->pattern_cell = cell;
            if (!place(*member, cell))
                row_limits[cell.y()] = std::min(row_limits[cell.y()], cell.x());
        }
        int width = columns;
        keep_x = keep_y = 1;
        for (int y = 0; y < rows; ++y) {
            width = std::min(width, row_limits[y]);
            if (width * (y + 1) > keep_x * keep_y) {
                keep_x = width;
                keep_y = y + 1;
            }
        }
    } else if (keep_x < columns || keep_y < rows) {
        recordHistory(false);
    } else {
        // Stage a whole column or row before committing it. A single failed
        // corner must not leave a partial row or disturb the previous grid.
        const auto &along = edit_x ? grid.columns : grid.rows;
        const auto &across = edit_x ? grid.rows : grid.columns;
        int &keep = edit_x ? keep_x : keep_y;
        const int requested = edit_x ? requested_x : requested_y;
        std::vector<std::unique_ptr<SceneObject>> strip;
        strip.reserve(across.size());
        for (; keep < requested; ++keep) {
            if ((keep + 1) * across.size() > LinearPattern::max_instances) {
                limit_reached = true;
                break;
            }
            const int next = along.back() + 1 + keep - int(along.size());
            for (int i : across) {
                auto copy = std::make_unique<SceneObject>();
                copy->display_name = source->display_name;
                syncLinkedCopy(*copy, *source);
                if (!place(*copy, edit_x ? QPoint(next, i) : QPoint(i, next)))
                    break;
                strip.push_back(std::move(copy));
            }
            if (strip.size() != std::size_t(across.size()))
                break;
            if (!added) {
                recordHistory(false);
                source->pattern = settings;
                added = true;
            }
            for (auto &copy : strip) {
                copy->id = m_next_object_id++;
                m_objects.push_back(std::move(copy));
            }
            strip.clear();
        }
    }

    const bool shrunk = keep_x < columns || keep_y < rows;
    if (shrunk) {
        QSet<quint64> remove;
        for (auto *member : grid.members) {
            const auto cell = count_changed ? grid.rank(member->pattern_cell) : member->pattern_cell;
            if (cell.x() < keep_x && cell.y() < keep_y)
                continue;
            remove.insert(member->id);
            if (member->selected)
                source->selected = true;
        }
        std::vector<int> index_map;
        index_map.reserve(m_objects.size());
        int next = 0;
        for (const auto &item : m_objects)
            index_map.push_back(remove.contains(item->id) ? -1 : next++);
        m_objects.erase(std::remove_if(m_objects.begin(), m_objects.end(),
            [&](const auto &item) { return remove.contains(item->id); }), m_objects.end());
        m_view->removeObjectInstances(index_map);
        if (count_changed && keep_x == 1 && keep_y == 1)
            source->pattern.reset();
    }

    if (added || shrunk || (!count_changed && !grid.members.empty())) {
        invalidateSlice(false);
        if (added || shrunk)
            refreshObjectList();
        const bool reload = added && !m_view->appendLinkedInstances(m_objects, source->id);
        refreshView(reload);
        if (shrunk)
            refreshPropertyPanels(false);
        else
            loadTransformControls();
    } else {
        loadPatternControls();
    }
    if (limit_reached)
        statusBar()->showMessage(tr("Linear Pattern supports up to %1 instances.")
                                 .arg(LinearPattern::max_instances), 6000);
    else if (keep_x < requested_x || keep_y < requested_y) {
        const bool zero_step = (requested_x > 1 && step_x.isNull()) || (requested_y > 1 && step_y.isNull());
        statusBar()->showMessage(zero_step
            ? tr("Linear Pattern needs a nonzero offset along each active axis.")
            : tr("Linear Pattern limited to %1 × %2 at the edge of the platform.")
                .arg(m_pattern_count_x->value()).arg(m_pattern_count_y->value()), 6000);
    }
}

// PWSCENE node numbers follow the editable project objects, not runtime IDs.
// Keep membership separate from copy_source so ordinary pastes stay ordinary.
QJsonObject MainWindow::linearPatternsJson() const {
    QHash<quint64, QJsonObject> members;
    int node = 0;
    for (const auto &item : m_objects) {
        if (!item->editable)
            continue;
        const auto cell = item->pattern_cell;
        if (item->copy_source_id && !cell.isNull())
            members[item->copy_source_id].insert(QString::number(node), QJsonArray{cell.x(), cell.y()});
        ++node;
    }
    QJsonObject result;
    node = 0;
    for (const auto &item : m_objects) {
        if (!item->editable)
            continue;
        if (item->pattern && !item->copy_source_id) {
            const auto &p = *item->pattern;
            result.insert(QString::number(node), QJsonObject{
                {"direction", p.direction}, {"offset_x", p.offset_x}, {"offset_y", p.offset_y},
                {"angle", p.angle}, {"members", members.value(item->id)}});
        }
        ++node;
    }
    return result;
}

void MainWindow::restoreLinearPatterns(const QJsonObject &patterns, std::size_t first) {
    if (patterns.isEmpty())
        return;
    QHash<quint32, SceneObject *> nodes;
    for (auto i = first; i < m_objects.size(); ++i)
        if (const auto node = m_objects[i]->workshop_node)
            nodes.insert(*node, m_objects[i].get());
    for (auto it = patterns.begin(); it != patterns.end(); ++it) {
        bool ok = false;
        auto *source = nodes.value(it.key().toUInt(&ok));
        if (!ok || !source || source->copy_source_id)
            continue;
        const auto data = it.value().toObject();
        LinearPattern p{data.value("direction").toDouble(-1), data.value("offset_x").toDouble(-1),
                        data.value("offset_y").toDouble(-1), data.value("angle").toDouble()};
        if (p.direction < 0 || p.direction > 360 || p.offset_x < 0 || p.offset_y < 0 ||
            p.offset_x > 10000 || p.offset_y > 10000 || std::abs(p.angle) > 360)
            continue;
        const auto members = data.value("members").toObject();
        QSet<QPoint> cells;
        bool legacy_row = false;
        for (auto entry = members.begin(); entry != members.end(); ++entry) {
            auto *copy = nodes.value(entry.key().toUInt(&ok));
            const auto coords = entry.value().toArray();
            const auto cell = coords.size() == 2 ? QPoint(coords[0].toInt(-1), coords[1].toInt(-1))
                                                 : QPoint(entry.value().toInt(-1), 0);
            if (!ok || !copy || copy->copy_source_id != source->id || cell.isNull() ||
                cell.x() < 0 || cell.y() < 0 || cell.x() > 1000000 || cell.y() > 1000000 ||
                cells.contains(cell) || cells.size() >= LinearPattern::max_instances - 1)
                continue;
            cells.insert(cell);
            copy->pattern_cell = cell;
            legacy_row |= entry.value().isDouble();
        }
        if (legacy_row) {
            // The old single row used the projected spacing along Direction.
            // Retain its pitch when extending a previously saved row.
            const double theta = qDegreesToRadians(p.direction);
            p.offset_x = std::min(10000.0, std::abs(std::cos(theta)) * p.offset_x +
                                            std::abs(std::sin(theta)) * p.offset_y);
        }
        source->pattern = p;
    }
}

bool MainWindow::runLinearPatternSmokeTest(QString &error) {
    const auto fail = [&error](const char *why) { error = why; return false; };
    if (m_objects.size() != 1 || !patternSource())
        return fail("Select a single model for this test.");
    const auto select = [this](int i) {
        m_object_list->setCurrentRow(i, QItemSelectionModel::ClearAndSelect);
    };
    auto &source = *m_objects.front();
    const auto size = source.visual.maximum - source.visual.minimum;
    const float span = std::max(size.x(), size.y());
    if (size.x() <= 0 || size.y() <= 0)
        return fail("The test model needs nonzero width and depth.");
    source.scale *= 10.0f / span;
    source.move = {};
    source.updateModelTransform();
    loadTransformControls();
    const auto step = source.visual.maximum - source.visual.minimum;
    const auto cell = [this](int x, int y) -> SceneObject * {
        for (const auto &item : m_objects)
            if (item->pattern_cell == QPoint(x, y))
                return item.get();
        return nullptr;
    };
    m_pattern_count_x->setValue(4);
    m_pattern_count_y->setValue(2);
    auto *corner = cell(3, 1);
    if (m_objects.size() != 8 || !corner || corner->copy_source_id != source.id ||
        corner->visual.model_vertices.constData() != source.visual.model_vertices.constData() ||
        std::abs(corner->move.x() - 3 * step.x()) > 0.001 || std::abs(corner->move.y() - step.y()) > 0.001)
        return fail("Linked instances or default XY spacing are incorrect.");
    select(5);
    m_move[1]->setValue(15);
    m_rotate[2]->setValue(-25);
    select(0);
    m_pattern_count_x->setValue(3);
    if (m_objects.size() != 6 || cell(3, 0) || cell(3, 1) || !cell(1, 1) ||
        cell(1, 1)->move.y() != 15 || cell(1, 1)->rotate.z() != -25)
        return fail("Removing a column changed a surviving instance.");
    m_pattern_offset_x->setValue(12);
    m_pattern_offset_y->setValue(16);
    m_pattern_direction->setValue(90);
    m_pattern_angle->setValue(15);
    if (m_objects.size() != 6 || !cell(2, 1) || cell(2, 1)->move.x() != -16 ||
        cell(2, 1)->move.y() != 24 || cell(2, 1)->rotate.z() != 45 || cell(1, 1)->move.y() != 12)
        return fail("Changing the grid did not replace manual placements.");
    select(1);
    m_break_copy_link->click();
    select(0);
    m_pattern_count_y->setValue(3);
    if (m_objects.size() != 9 || cell(1, 0) || !cell(1, 2) || m_objects[1]->copy_source_id)
        return fail("Growing the grid recreated a detached instance.");
    select(8);
    m_move[0]->setValue(13);
    m_pattern_count_y->setValue(1);
    if (m_objects.size() != 3 || m_objects[1]->copy_source_id || !m_objects[0]->selected ||
        m_pattern_count_x->value() != 2 || !cell(2, 0))
        return fail("Removing rows lost the source, detached instance or surviving column.");
    undo();
    if (m_objects.size() != 9 || !cell(2, 2) || cell(2, 2)->move.x() != 13 ||
        m_pattern_count_x->value() != 3 || m_pattern_count_y->value() != 3)
        return fail("Undo lost the manually moved instance.");
    redo();
    m_pattern_count_x->setValue(1);
    m_pattern_count_y->setValue(3);
    m_pattern_count_x->setValue(2);
    if (m_objects.size() != 7 || !cell(1, 2))
        return fail("Growing Y before X failed.");
    m_pattern_offset_y->setValue(m_zone[1]->value());
    m_pattern_count_y->setValue(10);
    if (m_pattern_count_y->value() != 1 || m_objects.size() != 3)
        return fail("A row exceeded the build plate.");
    m_pattern_offset_x->setValue(m_zone[0]->value());
    m_pattern_count_x->setValue(10);
    if (m_pattern_count_x->value() != 1 || m_objects.size() != 2)
        return fail("A column exceeded the build plate.");
    return true;
}
