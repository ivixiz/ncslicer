#include "main_window.hpp"

#include "live_slicer.hpp"
#include "print_view.hpp"

#include <QActionGroup>
#include <QCheckBox>
#include <QComboBox>
#include <QItemSelectionModel>
#include <QListWidget>
#include <QPushButton>
#include <QSignalBlocker>
#include <QSpinBox>
#include <QStandardItemModel>
#include <QStatusBar>
#include <QTabWidget>

#include <algorithm>
#include <utility>

void MainWindow::updateSelectionOrder(quint64 latest) {
    QSet<quint64> selected;
    for (const auto &object : m_objects)
        if (object->selected)
            selected.insert(object->id);
    m_selection_order.erase(std::remove_if(m_selection_order.begin(), m_selection_order.end(),
        [&](quint64 id) { return id == latest || !selected.remove(id); }), m_selection_order.end());
    for (const auto &object : m_objects)
        if (object->id != latest && selected.contains(object->id))
            m_selection_order.push_back(object->id);
    if (selected.contains(latest))
        m_selection_order.push_back(latest);
}

SceneObject *MainWindow::manualSupportTarget() const {
    const auto eligible = [](const auto &object) {
        return object->selected && object->isModel() && object->editable && object->visible &&
               !object->visual.model_vertices.isEmpty();
    };
    for (auto id = m_selection_order.rbegin(); id != m_selection_order.rend(); ++id) {
        const auto target = std::find_if(m_objects.begin(), m_objects.end(), [&](const auto &object) {
            return object->id == *id && eligible(object);
        });
        if (target != m_objects.end())
            return target->get();
    }
    const auto target = std::find_if(m_objects.rbegin(), m_objects.rend(), eligible);
    return target == m_objects.rend() ? nullptr : target->get();
}

void MainWindow::startManualSupportEdit() {
    if (m_manual_edit || m_busy_depth > 0 || m_slice_running)
        return;
    updateSelectionOrder();
    auto *target = manualSupportTarget();
    if (!target)
        return;

    auto before = captureSnapshot();
    for (std::size_t index = 0; index < before.objects.size(); ++index)
        before.objects[index].live_supports = m_objects[index]->live_supports;
    m_manual_edit.emplace(ManualSupportEdit{target, std::move(before), m_slice_overlay_active, {}, -1, {}, {}});
    exitSliceOverlay();
    m_punch_mode->setChecked(false);
    m_zoom_box_action->setChecked(false);
    m_view->setSupportEditor(target->id, [this](int anchor, const auto &contact, auto modifiers) {
        editManualSupportAt(anchor, contact, modifiers);
    }, [this](const auto &anchors) { selectManualSupports(anchors); });
    setupManualSupportEditor(true);
    loadSupportControls();
    loadManualSupportControls();
    m_view->updateObjectTransforms(m_objects);
    m_view->setFocus(Qt::OtherFocusReason);
    scheduleLive();
    updateActions();
}

void MainWindow::finishManualSupportEdit(bool apply) {
    if (!m_manual_edit)
        return;
    auto edit = std::move(*m_manual_edit);
    m_manual_edit.reset();
    const bool changed = !edit.changed_objects.isEmpty();
    if (changed && !apply) {
        // Reject results from the draft and restore its original placement and buffers.
        m_live->cancel();
        for (std::size_t index = 0; index < edit.before.objects.size(); ++index)
            if (edit.changed_objects.contains(edit.before.objects[index].id))
                *m_objects[index] = std::move(edit.before.objects[index]);
    } else if (changed) {
        for (SceneObject &object : edit.before.objects)
            object.live_supports.clear();
        pushHistory(std::move(edit.before));
    }

    m_view->setSupportEditor(0);
    setupManualSupportEditor(false);
    refreshObjectList();
    refreshPropertyPanels(false);
    if (apply && changed) {
        invalidateSlice(false);
    } else if (edit.was_slice_overlay) {
        m_slice_overlay_active = true;
        m_view->setSliceOverlay(true);
    }
    if (changed)
        m_view->setLiveSupports(m_objects);
    refreshView(false);
    updateActions();
}

void MainWindow::setupManualSupportEditor(bool active) {
    m_manual_edit_button->setVisible(!active);
    m_manual_edit_finish->setVisible(active);
    m_manual_edit_tools->setVisible(active);
    m_manual_support_list->setVisible(active);
    m_auto_support_actions->setVisible(!active);
    m_support_parameter_tabs->setTabVisible(0, !active);
    m_support_parameter_tabs->setEnabled(!active);
    m_support_preset->setEnabled(!active);
    if (auto *presets = qobject_cast<QStandardItemModel *>(m_support_preset->model()))
        for (int index = m_support_preset->count() - 2; index < m_support_preset->count(); ++index)
            if (auto *item = presets->item(index))
                item->setEnabled(!active);
    m_gizmo_actions->setEnabled(!active);
    if (active)
        m_tabs->setCurrentWidget(m_support_panel);
    for (int index = 0; index < m_tabs->count(); ++index)
        if (m_tabs->widget(index) != m_support_panel)
            m_tabs->setTabEnabled(index, !active && m_tabs->isTabVisible(index));
    updateSupportControlVisibility();
}

void MainWindow::beginManualSupportChange() {
    auto &edit = *m_manual_edit;
    auto &target = *edit.model;
    if (edit.changed_objects.contains(target.id))
        return;
    edit.changed_objects.insert(target.id);
    if (breakCopyLink(target))
        return;

    // Promote one unchanged instance so a support edit on the source does
    // not propagate to the other copies. Keep their existing reference poses.
    for (const auto &object : m_objects)
        if (object->copy_source_id == target.id)
            edit.changed_objects.insert(object->id);
    promoteLinkedCopy(target, false);
}

double MainWindow::manualSupportPreviewLift(const SceneObject &model) const {
    if (model.live_lift > 0)
        return model.live_lift;
    return automaticSupportLift(model, true);
}

void MainWindow::updateManualSupportDraft(int anchor) {
    auto &model = *m_manual_edit->model;
    model.workshop_saved_supports = false;
    model.support_settings_revision = m_next_support_settings_revision++;
    updateAutomaticSupportLift(model);
    {
        const QSignalBlocker enabled(m_support_enabled);
        const QSignalBlocker automatic(m_support_auto);
        m_support_enabled->setChecked(model.supports.enabled);
        m_support_auto->setChecked(model.supports.automatic);
    }
    refreshManualSupports();
    if (anchor >= 0)
        selectManualSupports({anchor});
    m_view->updateObjectTransforms(m_objects);
    scheduleLive();
}

void MainWindow::editManualSupportAt(int anchor, const std::optional<SupportSurfaceHit> &hit,
                                     Qt::KeyboardModifiers modifiers) {
    switch (modifiers) {
    case Qt::ControlModifier:
        if (hit && anchor < 0)
            storeManualSupport(*hit, std::nullopt);
        break;
    case Qt::ShiftModifier:
        if (anchor >= 0)
            deleteManualSupports({anchor});
        break;
    case Qt::AltModifier:
        if (anchor >= 0) {
            selectManualSupports({anchor});
            m_manual_edit->moving_anchor = anchor;
        } else if (hit && m_manual_edit->moving_anchor >= 0) {
            const int row = m_manual_edit->moving_anchor;
            const auto base_z = supportEditorPoint(row).base_z;
            const int edited = storeManualSupport(*hit, base_z, row);
            if (edited >= 0)
                m_manual_edit->moving_anchor = edited;
        }
        break;
    default:
        selectManualSupports(anchor >= 0 ? std::vector<int>{anchor} : std::vector<int>{});
        break;
    }
}

void MainWindow::selectManualSupports(const std::vector<int> &anchors) {
    m_manual_edit->moving_anchor = -1;
    {
        const QSignalBlocker blocker(m_manual_supports);
        m_manual_supports->clearSelection();
        m_manual_supports->setCurrentRow(anchors.empty() ? -1 : anchors.front(), QItemSelectionModel::NoUpdate);
        for (int index : anchors)
            if (auto *item = m_manual_supports->item(index))
                item->setSelected(true);
    }
    loadManualSupportControls();
}

void MainWindow::removeManualSupport() {
    if (!m_manual_edit)
        return;
    std::vector<int> anchors;
    for (auto *item : m_manual_supports->selectedItems())
        anchors.push_back(m_manual_supports->row(item));
    deleteManualSupports(std::move(anchors));
}

void MainWindow::deleteManualSupports(std::vector<int> anchors) {
    if (anchors.empty())
        return;
    auto &model = *m_manual_edit->model;
    const int manual_count = int(model.supports.manual.size());
    std::sort(anchors.begin(), anchors.end());
    auto remaining = std::vector<int>{};
    for (auto *item : m_manual_supports->selectedItems()) {
        const int row = m_manual_supports->row(item);
        const auto deleted = std::lower_bound(anchors.begin(), anchors.end(), row);
        if (deleted == anchors.end() || *deleted != row)
            remaining.push_back(row - int(deleted - anchors.begin()));
    }
    beginManualSupportChange();
    if (anchors.back() >= manual_count)
        pinAutomaticSupportPoints();
    for (auto index = anchors.rbegin(); index != anchors.rend(); ++index) {
        if (*index >= manual_count) {
            auto &automatic = *model.supports.automatic_contacts;
            automatic.erase(automatic.begin() + (*index - manual_count));
        } else {
            model.supports.manual.erase(model.supports.manual.begin() + *index);
        }
    }
    if (model.supports.manual.empty() && !model.supports.automatic)
        model.supports.enabled = false;
    updateManualSupportDraft();
    selectManualSupports(remaining);
}

const ManualSupport &MainWindow::supportEditorPoint(int row) const {
    const auto &edit = *m_manual_edit;
    const auto &manual = edit.model->supports.manual;
    const int count = int(manual.size());
    return row < count ? manual[row] : edit.automatic_rows[row - count];
}

std::vector<ManualSupport> &MainWindow::pinAutomaticSupportPoints() {
    auto &edit = *m_manual_edit;
    auto &model = *edit.model;
    if (!model.supports.automatic_contacts) {
        if (!model.support_source_xy)
            model.support_source_xy = model.move.toVector2D();
        model.supports.automatic_contacts = edit.automatic_rows;
    }
    return *model.supports.automatic_contacts;
}

int MainWindow::makeManualSupportEditable(int row) {
    auto &manual = m_manual_edit->model->supports.manual;
    if (row < int(manual.size()))
        return row;
    auto &automatic = pinAutomaticSupportPoints();
    const auto point = automatic.begin() + (row - int(manual.size()));
    manual.push_back(std::move(*point));
    automatic.erase(point);
    return int(manual.size()) - 1;
}

int MainWindow::storeManualSupport(const SupportSurfaceHit &hit, std::optional<double> base_z, int anchor) {
    auto &model = *m_manual_edit->model;
    const float lift = manualSupportPreviewLift(model);
    if (hit.contact.z() <= (base_z && *base_z > 0 ? *base_z + lift : 0.0)) {
        statusBar()->showMessage("The support contact must be above its base.", 3000);
        return -1;
    }
    beginManualSupportChange();
    if (!model.support_source_xy)
        model.support_source_xy = model.move.toVector2D();
    if (!model.supports.enabled)
        model.supports.automatic = false;
    model.supports.enabled = true;
    const auto to_support_pose = model.manualSupportTransform().inverted();
    // Rust adds Auto lift after loading the mesh. Store the point before lift.
    const auto local = to_support_pose.map(hit.contact - QVector3D(0, 0, lift));
    const auto normal = to_support_pose.mapVector(hit.outward_normal).normalized();
    if (anchor < 0) {
        anchor = int(model.supports.manual.size());
        model.supports.manual.push_back({local, base_z, {}, normal});
    } else {
        anchor = makeManualSupportEditable(anchor);
        auto &point = model.supports.manual[anchor];
        point.contact = local;
        point.surface_normal = normal;
    }
    updateManualSupportDraft(anchor);
    return anchor;
}

void MainWindow::refreshManualSupports() {
    if (!m_manual_edit) {
        m_manual_supports->clear();
        return;
    }
    QSet<int> selected;
    for (auto *item : m_manual_supports->selectedItems())
        selected.insert(m_manual_supports->row(item));
    const int current = m_manual_supports->currentRow();
    auto &edit = *m_manual_edit;
    const auto &model = *edit.model;
    const auto placement = model.manualSupportTransform();
    const float lift = manualSupportPreviewLift(model);
    auto previous_automatic = std::exchange(edit.automatic_rows, {});
    if (model.supports.enabled && model.supports.automatic) {
        if (model.supports.automatic_contacts) {
            edit.automatic_rows = *model.supports.automatic_contacts;
        } else if (model.live_valid) {
            edit.automatic_rows = model.live_automatic_contacts;
            const auto to_reference = placement.inverted() * model.liveSupportTransform();
            for (auto &point : edit.automatic_rows) {
                point.contact = to_reference.map(point.contact);
                if (point.surface_normal)
                    point.surface_normal = to_reference.mapVector(*point.surface_normal).normalized();
            }
        }
    }
    {
        const QSignalBlocker blocker(m_manual_supports);
        m_manual_supports->clear();
        const int manual_count = int(model.supports.manual.size());
        const int count = manual_count + int(edit.automatic_rows.size());
        for (int index = 0; index < count; ++index) {
            const auto point = placement.map(supportEditorPoint(index).contact);
            QString text = QString("%1  %2  %3  %4").arg(index + 1)
                .arg(point.x(), 0, 'f', 3).arg(point.y(), 0, 'f', 3)
                .arg(point.z() + lift, 0, 'f', 3);
            const int automatic = index - manual_count;
            if (automatic >= 0)
                text += "  Auto";
            auto *row = new QListWidgetItem(text, m_manual_supports);
            const bool same_point = automatic < 0 || (automatic < int(previous_automatic.size()) &&
                previous_automatic[automatic].contact == edit.automatic_rows[automatic].contact);
            row->setSelected(same_point && selected.contains(index));
        }
        m_manual_supports->setCurrentRow(std::min(current, count - 1), QItemSelectionModel::NoUpdate);
    }
    if (selected.size() != m_manual_supports->selectedItems().size())
        loadManualSupportControls();
    else
        updateManualSupportMarkers();
}

void MainWindow::updateManualSupportMarkers() {
    if (!m_manual_edit)
        return;
    const auto &model = *m_manual_edit->model;
    const auto placement = model.manualSupportTransform();
    const float lift = manualSupportPreviewLift(model);
    QVector<QVector3D> points;
    const int count = int(model.supports.manual.size() + m_manual_edit->automatic_rows.size());
    points.reserve(count);
    for (int index = 0; index < count; ++index)
        points.append(placement.map(supportEditorPoint(index).contact) + QVector3D(0, 0, lift));
    QSet<int> selected;
    for (auto *item : m_manual_supports->selectedItems())
        selected.insert(m_manual_supports->row(item));
    m_view->setSupportEditMarkers(std::move(points), std::move(selected),
                                  m_manual_anchor_size->value(), lift - model.live_lift);
}
