#include "main_window.hpp"
#include "print_view.hpp"
#include "workshop_geometry.hpp"

#include <QCheckBox>
#include <QComboBox>
#include <QDoubleSpinBox>
#include <QFormLayout>
#include <QFrame>
#include <QHBoxLayout>
#include <QLabel>
#include <QMessageBox>
#include <QPushButton>
#include <QScopeGuard>
#include <QSettings>
#include <QStatusBar>
#include <QVBoxLayout>

#include <algorithm>

namespace {
QIcon hollowIcon(const QString &name) {
    return QIcon(":/icons/icons/" + name + "_40.png");
}

QLabel *iconLabel(const QString &asset, const QString &name, QWidget *parent) {
    auto *label = new QLabel(parent);
    label->setPixmap(hollowIcon(asset).pixmap(24, 24));
    label->setToolTip(name);
    return label;
}

QDoubleSpinBox *millimetres(QWidget *parent, const QString &key, double minimum, double maximum,
                           double initial, const QString &suffix = " mm") {
    auto *field = new QDoubleSpinBox(parent);
    field->setDecimals(3);
    field->setRange(minimum, maximum);
    field->setSingleStep(0.1);
    field->setSuffix(suffix);
    field->setKeyboardTracking(false);
    field->setValue(QSettings().value(key, initial).toDouble());
    QObject::connect(field, &QDoubleSpinBox::valueChanged, field, [key](double value) {
        QSettings().setValue(key, value);
    });
    return field;
}

void rememberCombo(QComboBox *combo, const QString &key) {
    combo->setCurrentIndex(std::clamp(QSettings().value(key, 0).toInt(), 0, combo->count() - 1));
    QObject::connect(combo, &QComboBox::currentIndexChanged, combo, [key](int index) {
        QSettings().setValue(key, index);
    });
}

bool eligibleModel(const SceneObject *object) {
    return object->isModel() && object->editable && object->visible &&
           !object->visual.model_vertices.isEmpty();
}

bool canEditGeometry(const std::vector<SceneObject *> &selection) {
    return std::all_of(selection.begin(), selection.end(), [](const auto *object) {
               return object->isModel() && object->editable;
           }) && std::any_of(selection.begin(), selection.end(), eligibleModel);
}
} // namespace

QWidget *MainWindow::buildHollowPanel(QWidget *parent) {
    auto *panel = new QWidget(parent);
    panel->setObjectName("hollowPunchingPanel");
    auto *layout = new QVBoxLayout(panel);
    layout->setContentsMargins(0, 0, 0, 0);
    layout->setSpacing(4);
    auto *separator = new QFrame(panel);
    separator->setFrameShape(QFrame::HLine);
    layout->addWidget(separator);
    auto *heading = new QHBoxLayout;
    heading->addWidget(iconLabel("featureShell", "Hollow/Punching", panel));
    auto *title = new QLabel("Hollow/Punching", panel);
    title->setStyleSheet("font-weight: 600;");
    heading->addWidget(title, 1);
    layout->addLayout(heading);

    auto *form = new QFormLayout;
    form->setContentsMargins(0, 0, 0, 0);
    form->setVerticalSpacing(3);
    form->setFieldGrowthPolicy(QFormLayout::AllNonFixedFieldsGrow);
    form->setRowWrapPolicy(QFormLayout::WrapLongRows);
    layout->addLayout(form);
    const auto addIconField = [panel, form](const QString &asset, const QString &name, QWidget *field) {
        auto *label = new QWidget(panel);
        auto *row = new QHBoxLayout(label);
        row->setContentsMargins(0, 0, 0, 0);
        row->addWidget(iconLabel(asset, name, label));
        auto *text = new QLabel(name, label);
        text->setBuddy(field);
        row->addWidget(text, 1);
        field->setAccessibleName(name);
        form->addRow(label, field);
    };
    m_hollow_thickness = millimetres(panel, "hollow/thickness", 0.01, 99, 2);
    addIconField("wallThickness", "Wall Thickness", m_hollow_thickness);
    m_hollow_accuracy = millimetres(panel, "hollow/accuracy", 0.01, 10, 1);
    addIconField("accuracy", "Accuracy", m_hollow_accuracy);
    m_hollow_filter = new QComboBox(panel);
    m_hollow_filter->setObjectName("hollowFilterType");
    m_hollow_filter->addItem(hollowIcon("number"), "Number");
    m_hollow_filter->addItem(hollowIcon("viewShadedEdges"), "Volume");
    m_hollow_filter->addItem(hollowIcon("none"), "None");
    rememberCombo(m_hollow_filter, "hollow/filter");
    addIconField("filter", "Filter Type", m_hollow_filter);
    m_hollow_cavities = new QSpinBox(panel);
    m_hollow_cavities->setRange(1, 9999);
    m_hollow_cavities->setValue(QSettings().value("hollow/maxCavities", 1).toInt());
    connect(m_hollow_cavities, &QSpinBox::valueChanged, panel, [](int count) {
        QSettings().setValue("hollow/maxCavities", count);
    });
    form->addRow("Max Cavity Number", m_hollow_cavities);
    m_hollow_volume = millimetres(panel, "hollow/cavityVolume", 0.001, 9999, 0.1, " mm³");
    form->addRow("Filter Small Cavity", m_hollow_volume);
    const auto filterRows = [this, form](int index) {
        m_hollow_cavities->setVisible(index == 0);
        form->labelForField(m_hollow_cavities)->setVisible(index == 0);
        m_hollow_volume->setVisible(index == 1);
        form->labelForField(m_hollow_volume)->setVisible(index == 1);
    };
    connect(m_hollow_filter, &QComboBox::currentIndexChanged, panel, filterRows);
    filterRows(m_hollow_filter->currentIndex());

    auto *infill = new QWidget(panel);
    auto *infill_heading = new QHBoxLayout(infill);
    infill_heading->setContentsMargins(0, 0, 0, 0);
    infill_heading->setSpacing(4);
    infill_heading->addWidget(iconLabel("infill", "Infill", infill));
    auto *infill_title = new QLabel("Infill", infill);
    infill_title->setStyleSheet("font-weight: 600;");
    infill_heading->addWidget(infill_title);
    infill_heading->addStretch();
    form->addRow(infill);
    m_hollow_lattice = new QComboBox(panel);
    m_hollow_lattice->setObjectName("hollowInfillStructure");
    m_hollow_lattice->addItem(hollowIcon("none"), "None", 2);
    m_hollow_lattice->addItem(hollowIcon("bodyCenteredCubic"), "BCC", 0);
    m_hollow_lattice->addItem(hollowIcon("faceCenteredCubic"), "FCC", 1);
    rememberCombo(m_hollow_lattice, "hollow/lattice");
    form->addRow("Infill Structure", m_hollow_lattice);
    m_hollow_cell = millimetres(panel, "hollow/cellSize", 1, 99, 5);
    form->addRow("Cell Size", m_hollow_cell);
    m_hollow_radius = millimetres(panel, "hollow/structureRadius", 0.1, 99, 1);
    form->addRow("Structure radius", m_hollow_radius);
    const auto latticeFields = [this](int index) {
        m_hollow_cell->setEnabled(index != 0);
        m_hollow_radius->setEnabled(index != 0);
    };
    connect(m_hollow_lattice, &QComboBox::currentIndexChanged, panel, latticeFields);
    latticeFields(m_hollow_lattice->currentIndex());

    auto *actions = new QHBoxLayout;
    auto *apply = new QPushButton("Apply", panel);
    apply->setObjectName("applyHollow");
    connect(apply, &QPushButton::clicked, this, &MainWindow::applyHollow);
    actions->addWidget(apply, 1);
    m_punch_mode = new QPushButton("Punching", panel);
    m_punch_mode->setCheckable(true);
    actions->addWidget(m_punch_mode, 1);
    layout->addLayout(actions);

    auto *punch_panel = new QWidget(panel);
    auto *punch_rows = new QFormLayout(punch_panel);
    punch_rows->setContentsMargins(0, 0, 0, 0);
    punch_rows->setRowWrapPolicy(QFormLayout::WrapLongRows);
    punch_rows->setFieldGrowthPolicy(QFormLayout::AllNonFixedFieldsGrow);
    m_punch_outer = millimetres(punch_panel, "punch/outerDiameter", 0.5, 10, 3);
    m_punch_inner = millimetres(punch_panel, "punch/innerDiameter", 0.5, 10, 3);
    m_punch_extension = millimetres(punch_panel, "punch/extension", 1, 10, 2);
    m_punch_depth = millimetres(punch_panel, "punch/depth", 1, 99, 3);
    punch_rows->addRow("Outer Diameter", m_punch_outer);
    punch_rows->addRow("Inner Diameter", m_punch_inner);
    punch_rows->addRow("Extended Length", m_punch_extension);
    punch_rows->addRow("Groove Depth", m_punch_depth);
    m_punch_keep = new QCheckBox("Keep removed plug", punch_panel);
    m_punch_keep->setChecked(QSettings().value("punch/keepPlug", false).toBool());
    connect(m_punch_keep, &QCheckBox::toggled, panel, [](bool keep) {
        QSettings().setValue("punch/keepPlug", keep);
    });
    punch_rows->addRow(m_punch_keep);
    for (auto *field : {m_punch_outer, m_punch_inner, m_punch_extension, m_punch_depth})
        connect(field, &QDoubleSpinBox::valueChanged, this, [this] { m_view->setPunchSettings(punchSettings()); });
    layout->addWidget(punch_panel);
    punch_panel->hide();
    connect(m_punch_mode, &QPushButton::toggled, this, [this, punch_panel, apply](bool enabled) {
        punch_panel->setVisible(enabled);
        apply->setDisabled(enabled);
        if (enabled) {
            m_zoom_box_action->setChecked(false);
            if (m_slice_overlay_active)
                exitSliceOverlay();
            m_view->setPunchHandler([this](int index, const QVector3D &point, const QVector3D &normal) {
                punchAt(index, point, normal);
            }, [this](int index) {
                if (m_busy_depth || size_t(index) >= m_objects.size())
                    return false;
                const auto &object = m_objects[index];
                return object->selected && eligibleModel(object.get());
            });
            m_view->setPunchSettings(punchSettings());
            statusBar()->showMessage("Hover over a selected model to preview the hole. Click to punch. Esc exits.");
        } else {
            m_view->setPunchHandler({});
            statusBar()->clearMessage();
        }
    });
    panel->hide();
    return panel;
}

void MainWindow::updateHollowPanel() {
    const auto selection = selectedObjects();
    const bool has_model = std::any_of(selection.begin(), selection.end(), [](const auto *object) {
        return object->isModel();
    });
    const bool enabled = canEditGeometry(selection);
    if (!enabled || m_slice_running)
        m_punch_mode->setChecked(false);
    m_hollow_panel->setVisible(has_model);
    m_hollow_panel->setEnabled(enabled && !m_slice_running && m_busy_depth == 0);
}

void MainWindow::applyHollow() {
    const auto selection = selectedObjects();
    if (m_busy_depth || m_slice_running || !canEditGeometry(selection))
        return;
    HollowSettings options;
    options.thickness = float(m_hollow_thickness->value());
    options.accuracy = float(m_hollow_accuracy->value());
    options.filter = m_hollow_filter->currentIndex();
    options.cavities = m_hollow_cavities->value();
    options.cavity_volume = float(m_hollow_volume->value());
    options.lattice = m_hollow_lattice->currentData().toInt();
    options.cell = float(m_hollow_cell->value());
    options.radius = float(m_hollow_radius->value());

    ++m_busy_depth;
    updateActions();
    const auto busy = qScopeGuard([this] { --m_busy_depth; updateActions(); });
    std::vector<std::pair<SceneObject *, SceneObject>> edited;
    QStringList issues;
    for (auto *object : selectedModelEditTargets()) {
        if (object->visual.model_vertices.isEmpty())
            continue;
        SceneObject result = *object;
        SceneObject unused_plug;
        QString error;
        switch (editGeometry(this, rustCli(), result, options, nullptr, unused_plug, error)) {
        case GeometryEditResult::Cancelled:
            return;
        case GeometryEditResult::Changed:
            edited.emplace_back(object, std::move(result));
            break;
        case GeometryEditResult::NoCavity:
            issues.append(object->display_name + " — no cavity fits the current settings.");
            break;
        case GeometryEditResult::Failed:
            issues.append(object->display_name + " — " + error);
            break;
        }
    }
    if (!edited.empty()) {
        recordHistory(false);
        for (auto &edit : edited) {
            *edit.first = std::move(edit.second);
            syncLinkedCopies(*edit.first, QVector2D{});
        }
        refreshObjectList();
        invalidateSlice(false);
        refreshView();
        loadTransformControls();
        statusBar()->showMessage(QString("Hollowing applied to %1 model(s).").arg(edited.size()), 5000);
    }
    if (!issues.isEmpty())
        QMessageBox::warning(this, "Hollow/Punching", issues.join('\n'));
}

PunchSettings MainWindow::punchSettings() const {
    PunchSettings options;
    options.inner_radius = float(m_punch_inner->value() * 0.5);
    options.outer_radius = float(m_punch_outer->value() * 0.5);
    options.depth = float(m_punch_depth->value());
    options.extension = float(m_punch_extension->value());
    options.keep_plug = m_punch_keep->isChecked();
    return options;
}

void MainWindow::punchAt(int index, const QVector3D &contact, const QVector3D &normal) {
    if (m_busy_depth || m_slice_running || m_slice_overlay_active || index < 0 ||
        size_t(index) >= m_objects.size() || !canEditGeometry(selectedObjects()))
        return;
    auto &representative = *m_objects[index];
    if (!representative.selected || !eligibleModel(&representative))
        return;
    auto &object = *linkedSource(representative);
    const auto to_source = object.placementFrom(representative);
    auto options = punchSettings();
    options.contact = to_source.map(contact - QVector3D(0, 0, float(representative.live_lift)));
    options.inward = to_source.mapVector(-normal).normalized();
    ++m_busy_depth;
    updateActions();
    const auto busy = qScopeGuard([this] { --m_busy_depth; updateActions(); });
    SceneObject result = object, plug;
    QString error;
    const auto status = editGeometry(this, rustCli(), result, {}, &options, plug, error);
    if (status == GeometryEditResult::Cancelled)
        return;
    if (status != GeometryEditResult::Changed) {
        QMessageBox::warning(this, "Punching", error);
        return;
    }
    recordHistory(false);
    object = std::move(result);
    syncLinkedCopies(object, QVector2D{});
    if (!plug.edited_mesh_path.isEmpty()) {
        plug.id = m_next_object_id++;
        plug.visible = object.visible;
        const auto origin = plug.display_transform.column(3).toVector3D();
        std::vector<std::unique_ptr<SceneObject>> copies;
        for (const auto &member : m_objects) {
            if (member->copy_source_id != object.id)
                continue;
            auto copy = std::make_unique<SceneObject>(plug);
            copy->id = m_next_object_id++;
            copy->copy_yaw_offset = member->copy_yaw_offset;
            copy->display_name = member->display_name + " (plug)";
            copy->visible = member->visible;
            syncLinkedCopy(*copy, plug);
            const auto target = member->placementFrom(object).map(origin);
            copy->move += QVector3D(target.toVector2D() - copy->display_transform.column(3).toVector2D());
            copy->updateModelTransform();
            copies.push_back(std::move(copy));
        }
        m_objects.push_back(std::make_unique<SceneObject>(std::move(plug)));
        for (auto &copy : copies)
            m_objects.push_back(std::move(copy));
    }
    refreshObjectList();
    invalidateSlice(false);
    refreshView();
    loadTransformControls();
}
