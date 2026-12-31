#include "main_window.hpp"

#include "platform_layout.hpp"
#include "print_view.hpp"
#include "support_engine.hpp"
#include "support_preview.hpp"
#include "support_preview_raster.hpp"
#include "live_slicer.hpp"
#include "workshop_geometry.hpp"
#include <QAbstractSpinBox>
#include <QAbstractItemView>
#include <QWheelEvent>
#include <QScrollBar>
#include <QStatusBar>

#include <QAction>
#include <QActionGroup>
#include <QApplication>
#include <QCheckBox>
#include <QCloseEvent>
#include <QComboBox>
#include <QCursor>
#include <QDateTime>
#include <QDesktopServices>
#include <QDebug>
#include <QDir>
#include <QDockWidget>
#include <QDoubleSpinBox>
#include <QDragEnterEvent>
#include <QDropEvent>
#include <QElapsedTimer>
#include <QFile>
#include <QFileDialog>
#include <QFileInfo>
#include <QFormLayout>
#include <QFrame>
#include <QGroupBox>
#include <QGridLayout>
#include <QGridLayout>
#include <QHBoxLayout>
#include <QIcon>
#include <QInputDialog>
#include <QItemSelectionModel>
#include <QJsonArray>
#include <QJsonDocument>
#include <QJsonObject>
#include <QKeyEvent>
#include <QKeySequence>
#include <QLabel>
#include <QLineEdit>
#include <QListWidget>
#include <QMessageBox>
#include <QMenu>
#include <QMenuBar>
#include <QMimeData>
#include <QMouseEvent>
#include <QPalette>
#include <QPlainTextEdit>
#include <QProcess>
#include <QProgressDialog>
#include <QPushButton>
#include <QRegularExpression>
#include <QScrollArea>
#include <QSettings>
#include <QScopeGuard>
#include <QScreen>
#include <QSignalBlocker>
#include <QSlider>
#include <QSpinBox>
#include <QSplitter>
#include <QStandardPaths>
#include <QStyledItemDelegate>
#include <QStyleOptionSpinBox>
#include <QStylePainter>
#include <QTabBar>
#include <QTabWidget>
#include <QTextEdit>
#include <QTemporaryFile>
#include <QTemporaryDir>
#include <QTimer>
#include <QToolBar>
#include <QToolButton>
#include <QUrl>
#include <QVBoxLayout>

#include <algorithm>
#include <cmath>
#include <filesystem>
#include <functional>
#include <limits>
#include <utility>
#include <tuple>

#ifdef Q_OS_UNIX
#include <signal.h>
#include <unistd.h>
#endif

namespace {

constexpr auto recent_imports_key = "import/recentFiles";
constexpr qsizetype recent_imports_limit = 12;
constexpr int minimum_right_dock_width = 256;

float limitPlatformOffset(float delta, float minimum, float maximum, float size) {
    const float lower = -size * 0.5f - minimum;
    const float upper = size * 0.5f - maximum;
    return lower <= upper ? std::clamp(delta, lower, upper) : (lower + upper) * 0.5f;
}

bool fitsPlatformXY(const SceneObject &object, const std::array<double, 3> &zone) {
    constexpr double tolerance = 0.001;
    for (int axis = 0; axis < 2; ++axis) {
        const double half = zone[axis] * 0.5 + tolerance;
        if (object.visual.minimum[axis] < -half || object.visual.maximum[axis] > half)
            return false;
    }
    return true;
}

bool rebaseOffPlatformSupportSource(SceneObject &object, const std::array<double, 3> &zone) {
    if (!object.support_source_xy || !fitsPlatformXY(object, zone))
        return false;
    SceneObject reference = object;
    reference.move.setX(object.support_source_xy->x());
    reference.move.setY(object.support_source_xy->y());
    reference.rotate.setZ(object.support_rotation_z);
    reference.updateModelTransform();
    if (fitsPlatformXY(reference, zone))
        return false;

    // Keep edited contacts attached to the model when replacing a reference
    // pose inherited from an out-of-platform placement in an older project.
    const auto placement = object.manualSupportTransform();
    const auto rebase = [&](auto &points) {
        for (auto &point : points) {
            point.contact = placement.map(point.contact);
            if (point.surface_normal)
                point.surface_normal = placement.mapVector(*point.surface_normal).normalized();
        }
    };
    rebase(object.supports.manual);
    if (object.supports.automatic_contacts)
        rebase(*object.supports.automatic_contacts);
    object.support_source_xy.reset();
    object.support_rotation_z = object.rotate.z();
    return true;
}

class ViewComboBox final : public QComboBox {
public:
    explicit ViewComboBox(QWidget *parent) : QComboBox(parent) {
        setIconSize(QSize(22, 22));
        setFixedSize(32, 30);
        setStyleSheet("QComboBox { background-color: rgba(149, 176, 206, 44); "
                      "border: 1px solid rgba(151, 177, 206, 85); border-radius: 4px; padding-left: 3px; }"
                      "QComboBox:hover { background-color: rgba(149, 176, 206, 75); }"
                      "QComboBox::drop-down { width: 0px; border: 0; }");
    }

    void showPopup() override {
        view()->setMinimumWidth(view()->sizeHintForColumn(modelColumn()) + 24);
        QComboBox::showPopup();
    }

protected:
    void paintEvent(QPaintEvent *) override {
        QStyleOptionComboBox option;
        initStyleOption(&option);
        option.currentText.clear();
        QStylePainter painter(this);
        painter.drawComplexControl(QStyle::CC_ComboBox, option);
        painter.drawControl(QStyle::CE_ComboBoxLabel, option);
    }
};

class PartsList final : public QListWidget {
protected:
    QItemSelectionModel::SelectionFlags selectionCommand(const QModelIndex &index,
                                                        const QEvent *event) const override {
        if (event && (event->type() == QEvent::MouseButtonPress ||
                      event->type() == QEvent::MouseButtonRelease) &&
            static_cast<const QMouseEvent *>(event)->button() == Qt::RightButton)
            return QItemSelectionModel::NoUpdate;
        return QListWidget::selectionCommand(index, event);
    }
};

class PartListDelegate final : public QStyledItemDelegate {
public:
    using RenameHandler = std::function<void(const QSet<quint64> &, const QString &)>;

    PartListDelegate(QListWidget *list, RenameHandler rename)
        : QStyledItemDelegate(list), m_list(list), m_rename(std::move(rename)) {}

    void clearRenameHandler() { m_rename = {}; }

    QWidget *createEditor(QWidget *parent, const QStyleOptionViewItem &,
                          const QModelIndex &) const override {
        auto *editor = new NameEditor(parent);
        // Focus loss can change the selection. Apply to the parts that were
        // selected when this editor opened.
        for (const auto *item : m_list->selectedItems())
            editor->part_ids.insert(item->data(Qt::UserRole).toULongLong());
        return editor;
    }

    void setModelData(QWidget *widget, QAbstractItemModel *, const QModelIndex &) const override {
        const auto *editor = static_cast<const NameEditor *>(widget);
        if (m_rename)
            m_rename(editor->part_ids, editor->text());
    }

protected:
    void initStyleOption(QStyleOptionViewItem *option, const QModelIndex &index) const override {
        QStyledItemDelegate::initStyleOption(option, index);
        const auto foreground = index.data(Qt::ForegroundRole);
        if (foreground.isValid())
            option->palette.setBrush(QPalette::HighlightedText, foreground.value<QBrush>());
    }

private:
    class NameEditor final : public QLineEdit {
    public:
        using QLineEdit::QLineEdit;
        QSet<quint64> part_ids;
    };

    QListWidget *m_list;
    RenameHandler m_rename;
};

void stopBackgroundCli(QProcess *process) {
#ifdef Q_OS_UNIX
    const auto pid = static_cast<pid_t>(process->processId());
    if (pid > 0 && ::kill(-pid, SIGKILL) == 0)
        return;
#endif
    process->kill();
}

void startBackgroundCli(QProcess *process, const QString &executable,
                        const QStringList &arguments, int timeout_ms,
                        std::function<void(ProcessResult)> completed) {
    auto callback = std::make_shared<std::function<void(ProcessResult)>>(std::move(completed));
    const auto finish = [process, callback](ProcessResult result) {
        auto done = std::exchange(*callback, nullptr);
        if (!done)
            return;
        process->deleteLater();
        done(std::move(result));
    };
    process->setProcessChannelMode(QProcess::MergedChannels);
#ifdef Q_OS_UNIX
    // Cancellation also covers external mesh importers started by the CLI.
    process->setChildProcessModifier([] { ::setpgid(0, 0); });
#endif
    QObject::connect(process, &QProcess::finished, process,
                     [process, finish](int code, QProcess::ExitStatus status) {
        const bool timed_out = process->property("cliTimedOut").toBool();
        const bool ok = !timed_out && status == QProcess::NormalExit && code == 0;
        QString output = QString::fromUtf8(process->readAll()).trimmed();
        if (timed_out)
            output = "Rust API timed out.";
        else if (output.isEmpty() && !ok)
            output = "Rust API failed without output.";
        finish({ok, output});
    });
    QObject::connect(process, &QProcess::errorOccurred, process,
                     [process, finish](QProcess::ProcessError error) {
        if (error == QProcess::FailedToStart)
            finish({false, process->errorString()});
    });
    QTimer::singleShot(timeout_ms, process, [process] {
        if (process->state() == QProcess::NotRunning)
            return;
        process->setProperty("cliTimedOut", true);
        stopBackgroundCli(process);
    });
    process->start(executable, arguments);
}

class ScaleSpinBox final : public QDoubleSpinBox {
protected:
    void wheelEvent(QWheelEvent *event) override {
        // Keep the same scale increment when a selection modifier is held.
        QWheelEvent step(event->position(), event->globalPosition(), event->pixelDelta(),
                         event->angleDelta(), event->buttons(), Qt::NoModifier,
                         event->phase(), event->inverted());
        QDoubleSpinBox::wheelEvent(&step);
        event->setAccepted(step.isAccepted());
    }
};

void scrollSpinBoxPrecisely(QAbstractSpinBox &spinbox, QWheelEvent &wheel) {
    auto *decimal = qobject_cast<QDoubleSpinBox *>(&spinbox);
    const double original_step = decimal ? decimal->singleStep() : 0.0;
    const auto restore = qScopeGuard([decimal, original_step] {
        if (decimal)
            decimal->setSingleStep(original_step);
    });
    QPoint angle = wheel.angleDelta();
    QPoint pixels = wheel.pixelDelta();
    if (decimal) {
        const double fine_step = original_step / 10.0;
        const double digits = fine_step * std::pow(10.0, decimal->decimals());
        if (std::abs(digits - std::round(digits)) > 1.0e-8)
            decimal->setDecimals(decimal->decimals() + 1);
        decimal->setSingleStep(fine_step);
    } else {
        // Counts and layer numbers advance only when a whole step accumulates.
        const QPoint total = angle + spinbox.property("fineWheelRemainder").toPoint();
        angle = {total.x() / 10, total.y() / 10};
        spinbox.setProperty("fineWheelRemainder", total - angle * 10);
        pixels /= 10.0;
    }
    QWheelEvent precise(spinbox.mapFromGlobal(wheel.globalPosition()), wheel.globalPosition(),
                        pixels, angle, wheel.buttons(), Qt::NoModifier,
                        wheel.phase(), wheel.inverted(), wheel.source(), wheel.pointingDevice());
    QApplication::sendEvent(&spinbox, &precise);
}

template<class SpinBox = QDoubleSpinBox>
QDoubleSpinBox *spin(double minimum, double maximum, double value, int decimals = 3,
                     double step = 1.0) {
    auto *result = new SpinBox;
    result->setFocusPolicy(Qt::StrongFocus);
    result->setRange(minimum, maximum);
    result->setDecimals(decimals);
    result->setSingleStep(step);
    result->setValue(value);
    result->setKeyboardTracking(true);
    return result;
}

QWidget *rowOf(std::initializer_list<QWidget *> widgets) {
    auto *container = new QWidget;
    auto *layout = new QHBoxLayout(container);
    layout->setContentsMargins(0, 0, 0, 0);
    layout->setSpacing(4);
    for (QWidget *widget : widgets)
        layout->addWidget(widget);
    return container;
}

void fitNumericField(QAbstractSpinBox *field) {
    QString suffix;
    if (const auto *decimal = qobject_cast<QDoubleSpinBox *>(field))
        suffix = decimal->suffix();
    else if (const auto *integer = qobject_cast<QSpinBox *>(field))
        suffix = integer->suffix();
    const auto metrics = field->fontMetrics();
    const QSize entry(metrics.horizontalAdvance(QStringLiteral("0000000") + suffix) + 6,
                      metrics.height());
    QStyleOptionSpinBox option;
    option.initFrom(field);
    option.frame = field->hasFrame();
    option.buttonSymbols = field->buttonSymbols();
    option.subControls = QStyle::SC_All;
    field->setMinimumWidth(field->style()->sizeFromContents(QStyle::CT_SpinBox, &option, entry, field).width());
    field->setSizePolicy(QSizePolicy::Ignored, QSizePolicy::Fixed);
}

class SettingsFormLayout final : public QFormLayout {
public:
    using QFormLayout::QFormLayout;

    void setGeometry(const QRect &area) override {
        QFormLayout::setGeometry(area);
        const auto content = contentsRect();
        constexpr int indent = 12;
        for (int row = 0; row < rowCount(); ++row) {
            const auto *label = itemAt(row, LabelRole);
            auto *field = itemAt(row, FieldRole);
            if (!label || !field || label->isEmpty() || field->isEmpty())
                continue;
            const auto current = field->geometry();
            if (current.top() <= label->geometry().bottom())
                continue;
            const int width = content.width() - indent;
            if (width >= field->minimumSize().width())
                field->setGeometry({content.left() + indent, current.top(), width, current.height()});
        }
    }
};

QWidget *settingsPage(QWidget *content) {
    for (auto *field : content->findChildren<QAbstractSpinBox *>())
        fitNumericField(field);
    for (auto *combo : content->findChildren<QComboBox *>()) {
        combo->setMinimumContentsLength(10);
        combo->setSizeAdjustPolicy(QComboBox::AdjustToMinimumContentsLengthWithIcon);
    }
    for (auto *form : content->findChildren<QFormLayout *>()) {
        form->setFieldGrowthPolicy(QFormLayout::AllNonFixedFieldsGrow);
        form->setRowWrapPolicy(QFormLayout::WrapLongRows);
        form->setLabelAlignment(Qt::AlignLeft);
        for (int row = 0; row < form->rowCount(); ++row) {
            const auto *item = form->itemAt(row, QFormLayout::LabelRole);
            if (auto *label = item ? qobject_cast<QLabel *>(item->widget()) : nullptr) {
                label->setWordWrap(true);
                if (!label->text().endsWith(':'))
                    label->setText(label->text() + ':');
            }
        }
    }
    auto *scroll = new QScrollArea;
    scroll->setFrameShape(QFrame::NoFrame);
    scroll->setWidgetResizable(true);
    scroll->setWidget(content);
    return scroll;
}

void setContextTabAvailable(QTabWidget *tabs, QWidget *page, bool available) {
    const int index = tabs->indexOf(page);
    // Qt's wheel navigation skips disabled tabs, including hidden pages.
    tabs->setTabEnabled(index, available);
    tabs->setTabVisible(index, available);
}

struct PrintFunctionCapabilities {
    bool preheating = true;
    bool automatic_feed = true;
    bool stirring = true;
    bool intelligent_release = true;
    bool failure_detection = true;
    bool light_off_compensation = true;
    bool smart_speed = true;
    bool automatic_top_up = true;
    bool platform_offset = true;
    bool camera_timelapse = true;
    bool ai_detection = true;
    bool model_profile_known = false;
};

PrintFunctionCapabilities capabilitiesForPrinterModel(const QString &model) {
    QString normalized = model.toLower();
    normalized.remove(QRegularExpression("[^a-z0-9]"));
    if (!normalized.contains("photonmonom7pro"))
        return {};

    // The captured M7 Pro metadata marks exactly these six task options as
    // editable: autoTop, dynamicRelease, failDetection,
    // offLightCompensation, resinAutoLoad and resinHeat. Keep the remaining
    // generic Workshop controls visible, but prevent selecting them.
    PrintFunctionCapabilities result;
    result.stirring = false;
    result.smart_speed = false;
    result.platform_offset = false;
    result.camera_timelapse = false;
    result.ai_detection = false;
    result.model_profile_known = true;
    return result;
}

QJsonArray tripleJson(const QVector3D &value) {
    return {value.x(), value.y(), value.z()};
}

bool filenameSuggestsFrontMirror(const QString &path) {
    QString normalized;
    const QString name = QFileInfo(path).fileName().toLower();
    for (const QChar character : name) {
        if (character.isLetterOrNumber())
            normalized.append(character);
        else if (!normalized.endsWith('_'))
            normalized.append('_');
    }
    const QString padded = '_' + normalized + '_';
    for (const QString &marker : {QStringLiteral("f_cu"), QStringLiteral("f_mask"),
                                  QStringLiteral("f_paste"),
                                  QStringLiteral("f_silkscreen")}) {
        if (padded.contains('_' + marker + '_'))
            return true;
    }
    return false;
}

bool usesAutomaticFrontMirror(const SceneObject &object, bool gerber_front_group) {
    if (!object.isArtwork() || !object.pcb.auto_mirror)
        return false;
    // Gerber and Excellon layers belong to one KiCad coordinate frame, so a
    // front-side Gerber mirrors the associated drill layer as well. An SVG has
    // its own viewport/coordinate frame and must never change that PCB group.
    return object.type == SceneObjectType::Svg
               ? filenameSuggestsFrontMirror(object.path)
               : gerber_front_group;
}

bool usesSharedPcbOrigin(const SceneObject &object) {
    return object.type == SceneObjectType::Gerber || object.type == SceneObjectType::Drill;
}

QVector3D rotateInWorld(const QVector3D &previous, const QVector3D &axis, float degrees) {
    if (axis.x() == 0.0f && axis.y() == 0.0f)
        return {previous.x(), previous.y(), std::remainder(previous.z() + axis.z() * degrees, 360.0f)};

    // The project stores Rz * Ry * Rx. Pre-multiply the increment to rotate
    // about the actual world axis, including when the model is already tilted.
    QMatrix4x4 matrix;
    matrix.rotate(degrees, axis);
    matrix.rotate(previous.z(), 0, 0, 1);
    matrix.rotate(previous.y(), 0, 1, 0);
    matrix.rotate(previous.x(), 1, 0, 0);
    const float cos_y = std::hypot(matrix(0, 0), matrix(1, 0));
    const float y = qRadiansToDegrees(std::atan2(-matrix(2, 0), cos_y));
    const float x = cos_y > 1.0e-6f
        ? qRadiansToDegrees(std::atan2(matrix(2, 1), matrix(2, 2))) : previous.x();
    const float z = cos_y > 1.0e-6f
        ? qRadiansToDegrees(std::atan2(matrix(1, 0), matrix(0, 0)))
        : qRadiansToDegrees(std::atan2(-matrix(0, 1), matrix(1, 1))) + (y >= 0.0f ? x : -x);
    // Use the equivalent Euler representation nearest the previous one so
    // that a small drag across 90° does not flip the other controls by 180°.
    QVector3D primary(x, y, z);
    QVector3D alternate(x + 180.0f, 180.0f - y, z + 180.0f);
    for (int coordinate = 0; coordinate < 3; ++coordinate) {
        primary[coordinate] = std::remainder(primary[coordinate] - previous[coordinate], 360.0f);
        alternate[coordinate] = std::remainder(alternate[coordinate] - previous[coordinate], 360.0f);
    }
    QVector3D result = previous + (primary.lengthSquared() <= alternate.lengthSquared() ? primary : alternate);
    for (int coordinate = 0; coordinate < 3; ++coordinate)
        result[coordinate] = std::remainder(result[coordinate], 360.0f);
    return result;
}

QString typeName(SceneObjectType type) {
    switch (type) {
    case SceneObjectType::Model:
        return "3D";
    case SceneObjectType::Gerber:
        return "Gerber";
    case SceneObjectType::Drill:
        return "Drill";
    case SceneObjectType::Svg:
        return "SVG mask";
    case SceneObjectType::ViewerScene:
        return "Scene";
    case SceneObjectType::PrintJob:
        return "PWSZ";
    }
    return "Object";
}

QString sourceTypeJson(SceneObjectType type) {
    switch (type) {
    case SceneObjectType::Gerber:
        return "gerber";
    case SceneObjectType::Drill:
        return "drill";
    case SceneObjectType::Svg:
        return "svg";
    default:
        return "model";
    }
}

QVector3D signedScale(const SceneObject &object, bool automatic_front = false) {
    return {object.mirror_x || automatic_front ? -object.scale.x() : object.scale.x(),
            object.mirror_y ? -object.scale.y() : object.scale.y(),
            object.mirror_z ? -object.scale.z() : object.scale.z()};
}

QJsonObject transformJson(const SceneObject &object, bool gerber_front_group) {
    QVector3D scale = signedScale(object, usesAutomaticFrontMirror(object, gerber_front_group));
    if (object.isArtwork()) {
        const float uniform = std::abs(scale.x());
        scale.setY(std::copysign(uniform, scale.y()));
        scale.setZ(1.0f);
    }
    return {{"translation_mm", tripleJson(object.move)},
            {"rotation_deg", tripleJson(object.rotate)},
            {"scale", tripleJson(scale)},
            {"auto_center_xy", true},
            {"place_on_bed", true}};
}

QJsonObject workshopSupportJson(const WorkshopSupportSettings &w) {
    return {{"criticalAngle", w.critical_angle},
            {"anchorDistance", w.anchor_distance},
            {"borderAnchorDistance", w.border_anchor_distance},
            {"borderOffset", w.border_offset},
            {"reinforceLowestPts", w.reinforce_lowest_points},
            {"reinforceLowestLine", w.reinforce_lowest_lines},
            {"lowestAnchorDistance", w.lowest_anchor_distance},
            {"reinforceHeight", w.reinforce_radius},
            {"sptInsideHollowed", w.support_inside_hollowed},
            {"onlyGroundSupports", w.only_ground_supports},
            {"reinforceHorizontalSurface", w.reinforce_horizontal_surfaces},
            {"horizontalSurfaceAnchorDistance", w.horizontal_surface_anchor_distance},
            {"lowestPointSearchHorizontalError", w.lowest_point_search_horizontal_error},
            {"topDistanceInPart", w.top_distance_in_model},
            {"topTopWidth", w.top_width},
            {"supportUpLinkUpWidth", w.top_contact_width},
            {"topBallContact", w.top_ball_contact},
            {"topBallDiameter", w.top_ball_diameter},
            {"topLength", w.top_length},
            {"topConnectTipType", w.top_tip_type},
            {"btmDistanceInPart", w.bottom_distance_in_model},
            {"btmTopWidth", w.bottom_top_width},
            {"supportDownLinkDownWidth", w.bottom_contact_width},
            {"btmBallContact", w.bottom_ball_contact},
            {"btmBallDiameter", w.bottom_ball_diameter},
            {"btmLength", w.bottom_length},
            {"downLinkToFaceMinAngle", w.bottom_min_angle_to_surface},
            {"downLinkMaxDegrees", w.bottom_max_angle_to_vertical},
            {"smallPillarHeight", w.max_small_pillar_height},
            {"smallPillarWidth", w.small_pillar_width},
            {"barFilterShort", w.remove_short_supports},
            {"barFilterShortSupportLength", w.short_support_length},
            {"pltEnabled", w.platform_connection_enabled},
            {"pltHeight", w.platform_connection_height},
            {"pltRadius", w.platform_connection_radius},
            {"pltSlotAngle", w.platform_connection_slope},
            {"shpPolygonEdgeNumber", w.polygon_edge_number},
            {"shpBrunchMaxNum", w.max_branch_number},
            {"shpBrunchTopWidth", w.branch_top_width},
            {"shpBrunchBottomWidth", w.branch_bottom_width},
            {"shpTrunkTopWidth", w.trunk_top_width},
            {"shpTrunkBottWidth", w.trunk_bottom_width},
            {"shpTrunkMaxBranchAngle", w.branch_min_angle},
            {"mergePosDropDis", w.branch_max_start_height},
            {"crsEnabled", w.cross_connection_enabled},
            {"crsStartHeight", w.cross_start_height},
            {"crsWidth", w.cross_width},
            {"crsAngle", w.cross_angle},
            {"crsInterval", w.cross_interval},
            {"baseEnabled", w.base_plate_enabled},
            {"baseOffset", w.base_plate_offset},
            {"baseHeight", w.base_plate_height},
            {"baseSlotAngle", w.base_plate_slope},
            {"basePlateType", w.base_plate_type},
            {"baseEnableHoles", w.base_perforation_enabled},
            {"baseHoleRadius", w.base_hole_radius},
            {"baseHoleInterval", w.base_hole_interval},
            {"baseHoleEdgeNum", w.base_hole_edge_number},
            {"honeycombPerforation", w.honeycomb_perforation},
            {"noSupportOffset", w.min_spacing_from_model},
            {"stickMaxHorizontalLength", w.max_offset_from_contact},
            {"treeShrinkScale", w.auto_reduction_scale},
            {"minSupportUpLinkUpWidth", w.min_contact_width},
            {"upEmbDistanceScaleInDepth", w.thin_wall_distance_scale},
            {"minUpEmbDistanceInDepth", w.thin_wall_min_distance},
            {"supportFaceExpandOffset", w.self_support_offset},
            {"lowestFaceExpandOffset", w.lowest_surface_self_support_offset},
            {"minLineLength", w.min_support_line_length},
            {"supportFacesMinArea", w.min_overhang_area},
            {"supportLowestFacesMinArea", w.min_lowest_surface},
            {"isReinforceSingleTreeEnable", w.reinforce_single_support},
            {"reinforceSingleTreeHeight", w.reinforce_single_support_height},
            {"reinforceSingleTreeMaxHorizontalDis", w.reinforce_single_support_spacing}};
}

double platformTopDiameter(double diameter, double height, double slope) {
    const double radians = slope * M_PI / 180.0;
    return diameter + (radians > 1.0e-6 ? 2.0 * height / std::tan(radians) : 0.0);
}

void synchronizeNativeFromWorkshop(SupportSettings &support) {
    const WorkshopSupportSettings &w = support.workshop;
    support.angle = w.critical_angle;
    support.spacing = w.anchor_distance;
    support.minimum_spacing = std::min(w.lowest_anchor_distance, w.anchor_distance);
    support.maximum_spacing = w.anchor_distance;
    support.density = 100.0 / std::max(1.0e-6, w.anchor_distance * w.anchor_distance);
    support.auto_island_detection = w.reinforce_lowest_points;
    support.island_size_threshold = w.min_overhang_area;
    support.tip_shape = w.top_ball_contact ? "sphere" : "cone";
    support.tip = w.top_width;
    support.tip_height = w.top_length;
    support.penetration = std::clamp(w.top_distance_in_model, -1.0, 1.0);
    support.contact_offset = w.border_offset;
    support.minimum_wall_thickness = w.thin_wall_min_distance;
    support.trunk = w.trunk_top_width;
    support.branch_diameter = w.branch_top_width;
    support.branch_max_trunk = std::max(w.trunk_top_width, w.trunk_bottom_width);
    support.base_height = w.platform_connection_enabled ? w.platform_connection_height : 0.0;
    support.base = w.platform_connection_enabled
                       ? std::max(platformTopDiameter(w.platform_connection_radius, w.platform_connection_height,
                                                      w.platform_connection_slope),
                                  support.branch_max_trunk)
                       : support.branch_max_trunk;
    support.minimum_height = w.remove_short_supports ? w.short_support_length : 0.0;
    support.maximum_unsupported_length = w.max_offset_from_contact;
    support.collision_clearance = w.min_spacing_from_model;
    support.tree_enabled = true;
    support.structure = "branch";
    support.branch_angle = std::clamp(90.0 - w.branch_min_angle, 1.0, 89.0);
    support.maximum_branch_length = w.max_offset_from_contact;
    support.branch_merge_distance = w.branch_max_start_height;
    support.branch_max_distance = w.max_offset_from_contact;
    support.branch_max_children = std::clamp(w.max_branch_number, 1, 32);
    // Workshop's saved graph keeps adaptive trunk sizing separate from the
    // isReinforceSingleTree companion-trunk option.
    support.auto_trunk_scaling = true;
    support.reinforcement = w.cross_connection_enabled;
    support.reinforcement_pattern = "cross";
    support.reinforcement_interval = w.cross_interval;
    support.reinforcement_max_span = w.max_offset_from_contact;
    support.reinforcement_thickness = w.cross_width;
    support.bracing_angle = w.cross_angle;
    support.minimum_bracing_height = w.cross_start_height;
    support.base_type = w.base_plate_enabled ? "raft" : "individual_feet";
    support.platform_thickness = w.base_plate_height;
    support.platform_outset = w.base_plate_offset;
    support.raft_shape = w.base_plate_type == "convex_hull" ? "convex_hull"
                         : w.base_plate_type == "project_area" ? "contour"
                                                                 : "grid";
    const double bevel = w.base_plate_slope > 0.0
        ? w.base_plate_height / std::tan(w.base_plate_slope * M_PI / 180.0) : 0.0;
    support.raft_edge_bevel = bevel >= 0.1 ? bevel : 0.0;
    support.detect_thin_features = true;
    support.minimum_feature_size = w.thin_wall_min_distance;
    support.edge_reinforcement = w.reinforce_lowest_points;
    support.segments = std::clamp(w.polygon_edge_number, 3, 128);
}

QJsonArray supportPointsJson(const std::vector<ManualSupport> &points) {
    QJsonArray result;
    for (const ManualSupport &point : points) {
        QJsonObject value{{"contact_mm", tripleJson(point.contact)}};
        value.insert("base_z_mm",
                     point.base_z ? QJsonValue(*point.base_z)
                                  : QJsonValue(QJsonValue::Null));
        if (!point.profile.isEmpty())
            value.insert("profile", point.profile);
        if (point.surface_normal)
            value.insert("surface_normal", tripleJson(*point.surface_normal));
        result.append(value);
    }
    return result;
}

QJsonObject supportJson(const SupportSettings &support) {
    QJsonObject value{{"enabled", support.enabled},
            {"auto_generate", support.automatic},
            {"shape", support.shape},
            {"support_type", support.support_type},
            {"support_structure", support.structure},
            {"support_density_percent", 100.0},
            {"density_per_cm2", support.density},
            {"distribution", support.distribution},
            {"distribution_seed", support.distribution_seed},
            {"overhang_angle_deg", support.angle},
            {"spacing_mm", support.spacing},
            {"minimum_support_spacing_mm", support.minimum_spacing},
            {"maximum_support_spacing_mm", support.maximum_spacing},
            {"auto_island_detection", support.auto_island_detection},
            {"island_size_threshold_mm2", support.island_size_threshold},
            {"tip_shape", support.tip_shape},
            {"tip_diameter_mm", support.tip},
            {"trunk_diameter_mm", support.trunk},
            {"base_diameter_mm", support.base},
            {"tip_height_mm", support.tip_height},
            {"tip_angle_deg", support.tip_angle},
            {"contact_offset_mm", support.contact_offset},
            {"minimum_wall_thickness_mm", support.minimum_wall_thickness},
            {"base_height_mm", support.base_height},
            {"platform_thickness_mm", support.platform_thickness},
            {"platform_outset_mm", support.platform_outset},
            {"penetration_mm", support.penetration},
            {"min_height_mm", support.minimum_height},
            {"max_height_mm", support.maximum_height},
            {"maximum_unsupported_length_mm", support.maximum_unsupported_length},
            {"pillar_angle_deg", support.pillar_angle},
            {"pillar_taper", support.pillar_taper},
            {"collision_clearance_mm", support.collision_clearance},
            {"enable_tree_supports", support.tree_enabled},
            {"branch_diameter_mm", support.branch_diameter},
            {"branch_angle_deg", support.branch_angle},
            {"maximum_branch_length_mm", support.maximum_branch_length},
            {"branch_merge_distance_mm", support.branch_merge_distance},
            {"auto_trunk_scaling", support.auto_trunk_scaling},
            {"branch_max_distance_mm", support.branch_max_distance},
            {"branch_max_children", support.branch_max_children},
            {"branch_max_trunk_diameter_mm", support.branch_max_trunk},
            {"reinforcement_enabled", support.reinforcement},
            {"reinforcement_pattern", support.reinforcement_pattern},
            {"reinforcement_interval_mm", support.reinforcement_interval},
            {"reinforcement_max_span_mm", support.reinforcement_max_span},
            {"reinforcement_thickness_mm", support.reinforcement_thickness},
            {"bracing_angle_deg", support.bracing_angle},
            {"minimum_bracing_height_mm", support.minimum_bracing_height},
            {"base_type", support.base_type},
            {"raft_shape", support.raft_shape},
            {"raft_edge_bevel_mm", support.raft_edge_bevel},
            {"enable_peel_force_estimation", support.peel_force_estimation},
            {"maximum_layer_area_mm2", support.maximum_layer_area},
            {"load_safety_factor", support.load_safety_factor},
            {"adaptive_support_density", support.adaptive_density},
            {"adaptive_support_diameter", support.adaptive_diameter},
            {"center_of_load_balancing", support.center_load_balancing},
            {"detect_thin_features", support.detect_thin_features},
            {"detect_suction_cups", support.detect_suction_cups},
            {"detect_unsupported_bridges", support.detect_unsupported_bridges},
            {"minimum_feature_size_mm", support.minimum_feature_size},
            {"edge_reinforcement", support.edge_reinforcement},
            {"avoid_visible_surfaces", support.avoid_visible_surfaces},
            {"validate_support_printability", support.validate_printability},
            {"radial_segments", support.segments},
            {"manual_points", supportPointsJson(support.manual)}};
    if (support.automatic_contacts)
        value["automatic_points"] = supportPointsJson(*support.automatic_contacts);
    if (support.workshop_enabled)
        value["workshop"] = workshopSupportJson(support.workshop);
    return value;
}

const QJsonObject &defaultProjectTransform() {
    static const QJsonObject transform{{"translation_mm", QJsonArray{0.0, 0.0, 0.0}},
                                       {"rotation_deg", QJsonArray{0.0, 0.0, 0.0}},
                                       {"scale", QJsonArray{1.0, 1.0, 1.0}},
                                       {"auto_center_xy", true}, {"place_on_bed", true}};
    return transform;
}

QJsonObject projectConfigJson(const std::array<double, 3> &zone, const QJsonObject &print) {
    const QJsonObject machine{{"name", "Anycubic Photon Mono M7 Pro"},
        {"resolution", QJsonArray{13312, 5120}}, {"build_volume_mm", QJsonArray{zone[0], zone[1], zone[2]}},
        {"pixel_size_um", QJsonArray{16.799999237060547, 24.799999237060547}},
        {"max_segments_per_layer", 100000}};
    static const QJsonObject no_supports = supportJson(SupportSettings{});
    return {{"machine", machine}, {"print", print}, {"transform", defaultProjectTransform()},
            {"supports", no_supports}, {"xy_offset_mm", 0.0}, {"hollow", false}, {"gmsh_path", "gmsh"}};
}

QJsonObject projectObjectJson(const SceneObject &object, const QJsonObject &transform,
                              const SupportSettings &supports, const QString &drill_mode, bool visible) {
    const QJsonObject pcb{{"exposure_s", object.pcb.exposure}, {"auto_mirror_front_layers", false},
                         {"invert", object.pcb.invert}, {"drill_mode", drill_mode},
                         {"invert_margin_mm", object.pcb.invert_margin},
                         {"simplify_tolerance_mm", object.pcb.simplify}};
    QJsonObject data{{"input", object.sourcePath()}, {"source_type", sourceTypeJson(object.type)},
                     {"visible", visible}, {"transform", transform},
                     {"supports", supportJson(supports)}, {"pcb", pcb}};
    if (object.workshop_node)
        data["workshop_node"] = qint64(*object.workshop_node);
    if (object.isModel()) {
        if (object.cavity_first > 0 && object.cavity_first < object.visual.model_vertices.size() / 18)
            data["cavity_start"] = qint64(object.cavity_first);
        if (object.lattice_first > 0 && object.lattice_first < object.visual.model_vertices.size() / 18)
            data["lattice_start"] = qint64(object.lattice_first);
        data["workshop_supports"] = object.workshop_saved_supports ? "saved" : "regenerate";
        data["support_rotation_z_deg"] = object.support_rotation_z;
        if (object.support_source_xy) {
            const auto source = *object.support_source_xy;
            data["support_source_xy_mm"] = QJsonArray{source.x(), source.y()};
        }
    }
    return data;
}

QJsonObject liveProjectJson(const std::vector<quint64> &ids, const std::vector<SceneObject> &models,
                            const std::array<double, 3> &zone, double height) {
    QJsonArray objects;
    auto next = models.begin();
    const QJsonObject unchanged{{"input", QString()}, {"source_type", "model"}, {"visible", false},
                                 {"transform", defaultProjectTransform()}};
    for (quint64 id : ids) {
        // Keep the complete ID list for cache pruning. Only dirty models
        // need input paths and support parameters in a Live calculation.
        if (next != models.end() && next->id == id) {
            auto transform = transformJson(*next, false);
            transform["rotation_deg"] = QJsonArray{next->rotate.x(), next->rotate.y(), next->support_rotation_z};
            objects.append(projectObjectJson(*next, transform, next->supports, next->pcb.drill_mode, true));
            ++next;
        } else {
            objects.append(unchanged);
        }
    }
    return {{"config", projectConfigJson(zone, QJsonObject{{"layer_height_mm", height}})},
            {"objects", objects}};
}

WorkshopSupportSettings workshopSupportFromJson(const QJsonObject &object,
                                                WorkshopSupportSettings result = {}) {
    const auto number = [&object](const char *key, double fallback) {
        return object.value(QLatin1String(key)).toDouble(fallback);
    };
    const auto boolean = [&object](const char *key, bool fallback) {
        return object.value(QLatin1String(key)).toBool(fallback);
    };
    const auto integer = [&object](const char *key, int fallback) {
        return object.value(QLatin1String(key)).toInt(fallback);
    };
    result.critical_angle = number("criticalAngle", result.critical_angle);
    result.anchor_distance = number("anchorDistance", result.anchor_distance);
    result.border_anchor_distance = number("borderAnchorDistance", result.border_anchor_distance);
    result.border_offset = number("borderOffset", result.border_offset);
    result.reinforce_lowest_points = boolean("reinforceLowestPts", result.reinforce_lowest_points);
    result.reinforce_lowest_lines = boolean("reinforceLowestLine", result.reinforce_lowest_lines);
    result.lowest_anchor_distance = number("lowestAnchorDistance", result.lowest_anchor_distance);
    result.reinforce_radius = number("reinforceHeight", result.reinforce_radius);
    result.support_inside_hollowed = boolean("sptInsideHollowed", result.support_inside_hollowed);
    result.only_ground_supports = boolean("onlyGroundSupports", result.only_ground_supports);
    result.reinforce_horizontal_surfaces = boolean("reinforceHorizontalSurface", result.reinforce_horizontal_surfaces);
    result.horizontal_surface_anchor_distance = number("horizontalSurfaceAnchorDistance", result.horizontal_surface_anchor_distance);
    result.lowest_point_search_horizontal_error = number("lowestPointSearchHorizontalError", result.lowest_point_search_horizontal_error);
    result.top_distance_in_model = number("topDistanceInPart", result.top_distance_in_model);
    result.top_width = number("topTopWidth", result.top_width);
    result.top_contact_width = number("supportUpLinkUpWidth", result.top_contact_width);
    result.top_ball_contact = boolean("topBallContact", result.top_ball_contact);
    result.top_ball_diameter = number("topBallDiameter", result.top_ball_diameter);
    result.top_length = number("topLength", result.top_length);
    result.top_tip_type = integer("topConnectTipType", result.top_tip_type);
    result.bottom_distance_in_model = number("btmDistanceInPart", result.bottom_distance_in_model);
    result.bottom_top_width = number("btmTopWidth", result.bottom_top_width);
    result.bottom_contact_width = number("supportDownLinkDownWidth", result.bottom_contact_width);
    result.bottom_ball_contact = boolean("btmBallContact", result.bottom_ball_contact);
    result.bottom_ball_diameter = number("btmBallDiameter", result.bottom_ball_diameter);
    result.bottom_length = number("btmLength", result.bottom_length);
    result.bottom_min_angle_to_surface = number("downLinkToFaceMinAngle", result.bottom_min_angle_to_surface);
    result.bottom_max_angle_to_vertical = number("downLinkMaxDegrees", result.bottom_max_angle_to_vertical);
    result.max_small_pillar_height = number("smallPillarHeight", result.max_small_pillar_height);
    result.small_pillar_width = number("smallPillarWidth", result.small_pillar_width);
    result.remove_short_supports = boolean("barFilterShort", result.remove_short_supports);
    result.short_support_length = number("barFilterShortSupportLength", result.short_support_length);
    result.platform_connection_enabled = boolean("pltEnabled", result.platform_connection_enabled);
    result.platform_connection_height = number("pltHeight", result.platform_connection_height);
    result.platform_connection_radius = number("pltRadius", result.platform_connection_radius);
    result.platform_connection_slope = number("pltSlotAngle", result.platform_connection_slope);
    result.polygon_edge_number = integer("shpPolygonEdgeNumber", result.polygon_edge_number);
    result.max_branch_number = integer("shpBrunchMaxNum", result.max_branch_number);
    result.branch_top_width = number("shpBrunchTopWidth", result.branch_top_width);
    result.branch_bottom_width = number("shpBrunchBottomWidth", result.branch_bottom_width);
    result.trunk_top_width = number("shpTrunkTopWidth", result.trunk_top_width);
    result.trunk_bottom_width = number("shpTrunkBottWidth", result.trunk_bottom_width);
    result.branch_min_angle = number("shpTrunkMaxBranchAngle", result.branch_min_angle);
    result.branch_max_start_height = number("mergePosDropDis", result.branch_max_start_height);
    result.cross_connection_enabled = boolean("crsEnabled", result.cross_connection_enabled);
    result.cross_start_height = number("crsStartHeight", result.cross_start_height);
    result.cross_width = number("crsWidth", result.cross_width);
    result.cross_angle = number("crsAngle", result.cross_angle);
    result.cross_interval = number("crsInterval", result.cross_interval);
    result.base_plate_enabled = boolean("baseEnabled", result.base_plate_enabled);
    result.base_plate_offset = number("baseOffset", result.base_plate_offset);
    result.base_plate_height = number("baseHeight", result.base_plate_height);
    result.base_plate_slope = number("baseSlotAngle", result.base_plate_slope);
    result.base_plate_type = object.value("basePlateType").toString(result.base_plate_type);
    result.base_perforation_enabled = boolean("baseEnableHoles", result.base_perforation_enabled);
    result.base_hole_radius = number("baseHoleRadius", result.base_hole_radius);
    result.base_hole_interval = number("baseHoleInterval", result.base_hole_interval);
    result.base_hole_edge_number = integer("baseHoleEdgeNum", result.base_hole_edge_number);
    result.honeycomb_perforation = boolean("honeycombPerforation", result.honeycomb_perforation);
    result.min_spacing_from_model = number("noSupportOffset", result.min_spacing_from_model);
    result.max_offset_from_contact = number("stickMaxHorizontalLength", result.max_offset_from_contact);
    result.auto_reduction_scale = number("treeShrinkScale", result.auto_reduction_scale);
    result.min_contact_width = number("minSupportUpLinkUpWidth", result.min_contact_width);
    result.thin_wall_distance_scale = number("upEmbDistanceScaleInDepth", result.thin_wall_distance_scale);
    result.thin_wall_min_distance = number("minUpEmbDistanceInDepth", result.thin_wall_min_distance);
    result.self_support_offset = number("supportFaceExpandOffset", result.self_support_offset);
    result.lowest_surface_self_support_offset = number("lowestFaceExpandOffset", result.lowest_surface_self_support_offset);
    result.min_support_line_length = number("minLineLength", result.min_support_line_length);
    result.min_overhang_area = number("supportFacesMinArea", result.min_overhang_area);
    result.min_lowest_surface = number("supportLowestFacesMinArea", result.min_lowest_surface);
    result.reinforce_single_support = boolean("isReinforceSingleTreeEnable", result.reinforce_single_support);
    result.reinforce_single_support_height = number("reinforceSingleTreeHeight", result.reinforce_single_support_height);
    result.reinforce_single_support_spacing = number("reinforceSingleTreeMaxHorizontalDis", result.reinforce_single_support_spacing);
    return result;
}

std::vector<ManualSupport> supportPointsFromJson(const QJsonArray &values) {
    std::vector<ManualSupport> points;
    points.reserve(values.size());
    for (const QJsonValue &entry : values) {
        const QJsonObject point_object = entry.toObject();
        const QJsonArray coordinates = point_object.value("contact_mm").toArray();
        if (coordinates.size() != 3)
            continue;
        ManualSupport point;
        point.contact = QVector3D(coordinates[0].toDouble(), coordinates[1].toDouble(),
                                  coordinates[2].toDouble());
        const QJsonValue base_z = point_object.value("base_z_mm");
        if (base_z.isDouble())
            point.base_z = base_z.toDouble();
        point.profile = point_object.value("profile").toObject();
        point.profile.remove("manual_points");
        point.profile.remove("automatic_points");
        const auto normal = point_object.value("surface_normal").toArray();
        if (normal.size() == 3) {
            const QVector3D direction(normal[0].toDouble(), normal[1].toDouble(), normal[2].toDouble());
            if (!direction.isNull())
                point.surface_normal = direction.normalized();
        }
        points.push_back(std::move(point));
    }
    return points;
}

SupportSettings supportFromJson(const QJsonObject &object) {
    SupportSettings support;
    const bool has_workshop = object.value("workshop").isObject();
    support.workshop_enabled = has_workshop;
    if (has_workshop)
        support.workshop = workshopSupportFromJson(object.value("workshop").toObject());
    support.enabled = object.value("enabled").toBool(support.enabled);
    support.automatic = object.value("auto_generate").toBool(support.automatic);
    support.shape = object.value("shape").toString(support.shape);
    // Legacy strength is metadata only; presets specify actual dimensions.
    support.support_type = object.value("support_type").toString(support.support_type);
    support.structure = object.value("support_structure").toString(support.structure);
    support.angle = object.value("overhang_angle_deg").toDouble(support.angle);
    support.spacing = object.value("spacing_mm").toDouble(support.spacing);
    support.minimum_spacing = object.value("minimum_support_spacing_mm")
                                  .toDouble(support.minimum_spacing);
    support.maximum_spacing = object.value("maximum_support_spacing_mm")
                                  .toDouble(support.maximum_spacing);
    if (object.contains("distribution") || !object.contains("support_density_percent")) {
        support.density = object.value("density_per_cm2").toDouble(support.density);
    } else {
        // v3 used percent and wrote an unrelated legacy density. Convert its
        // actual effective spacing, rather than silently using that stale key.
        const double percent = std::clamp(object.value("support_density_percent").toDouble(55), 0.0, 100.0);
        const double pitch = support.maximum_spacing +
            (support.minimum_spacing - support.maximum_spacing) * percent / 100.0;
        support.density = percent == 0.0 ? 0.0 : 100.0 / (pitch * pitch);
    }
    support.distribution = object.value("distribution").toString("uniform");
    support.distribution_seed = object.value("distribution_seed").toInt(1);
    if (support.structure != "straight") support.structure = "branch";
    if (support.shape == "branch") support.shape = "cylinder";
    support.auto_island_detection =
        object.value("auto_island_detection").toBool(support.auto_island_detection);
    support.island_size_threshold = object.value("island_size_threshold_mm2")
                                        .toDouble(support.island_size_threshold);
    support.tip_shape = object.value("tip_shape").toString(support.tip_shape);
    if (support.tip_shape == "tapered") support.tip_shape = "cone";
    support.tip = object.value("tip_diameter_mm").toDouble(support.tip);
    support.trunk = object.value("trunk_diameter_mm").toDouble(support.trunk);
    support.base = object.value("base_diameter_mm").toDouble(support.base);
    support.tip_height = object.value("tip_height_mm").toDouble(support.tip_height);
    support.tip_angle = object.value("tip_angle_deg").toDouble(support.tip_angle);
    support.contact_offset =
        object.value("contact_offset_mm").toDouble(support.contact_offset);
    support.minimum_wall_thickness = object.value("minimum_wall_thickness_mm")
                                         .toDouble(support.minimum_wall_thickness);
    support.base_height = object.value("base_height_mm").toDouble(support.base_height);
    support.platform_thickness =
        object.value("platform_thickness_mm").toDouble(support.platform_thickness);
    support.platform_outset =
        object.value("platform_outset_mm").toDouble(support.platform_outset);
    support.penetration = std::clamp(object.value("penetration_mm").toDouble(support.penetration), -1.0, 1.0);
    support.minimum_height = object.value("min_height_mm").toDouble(support.minimum_height);
    support.maximum_height = object.value("max_height_mm").toDouble(support.maximum_height);
    support.maximum_unsupported_length = object.value("maximum_unsupported_length_mm")
                                             .toDouble(support.maximum_unsupported_length);
    support.pillar_angle = object.value("pillar_angle_deg").toDouble(support.pillar_angle);
    support.pillar_taper = object.value("pillar_taper").toDouble(support.pillar_taper);
    support.collision_clearance = object.value("collision_clearance_mm")
                                      .toDouble(support.collision_clearance);
    support.tree_enabled = object.value("enable_tree_supports").toBool(support.tree_enabled);
    support.branch_diameter =
        object.value("branch_diameter_mm").toDouble(support.branch_diameter);
    support.branch_angle = object.value("branch_angle_deg").toDouble(support.branch_angle);
    support.maximum_branch_length = object.value("maximum_branch_length_mm")
                                        .toDouble(support.maximum_branch_length);
    support.branch_merge_distance = object.value("branch_merge_distance_mm")
                                        .toDouble(support.branch_merge_distance);
    support.auto_trunk_scaling =
        object.value("auto_trunk_scaling").toBool(support.auto_trunk_scaling);
    support.branch_max_distance =
        object.value("branch_max_distance_mm").toDouble(support.branch_max_distance);
    support.branch_max_children =
        object.value("branch_max_children").toInt(support.branch_max_children);
    support.branch_max_trunk = object.value("branch_max_trunk_diameter_mm")
                                   .toDouble(support.branch_max_trunk);
    support.reinforcement =
        object.value("reinforcement_enabled").toBool(support.reinforcement);
    support.reinforcement_pattern =
        object.value("reinforcement_pattern").toString(support.reinforcement_pattern);
    if (support.reinforcement_pattern != "horizontal" &&
        support.reinforcement_pattern != "diagonal" &&
        support.reinforcement_pattern != "cross")
        support.reinforcement_pattern = "horizontal";
    support.reinforcement_interval = object.value("reinforcement_interval_mm")
                                         .toDouble(support.reinforcement_interval);
    support.reinforcement_max_span = object.value("reinforcement_max_span_mm")
                                         .toDouble(support.reinforcement_max_span);
    support.reinforcement_thickness = object.value("reinforcement_thickness_mm")
                                          .toDouble(support.reinforcement_thickness);
    support.bracing_angle = object.value("bracing_angle_deg").toDouble(support.bracing_angle);
    support.minimum_bracing_height = object.value("minimum_bracing_height_mm")
                                         .toDouble(support.minimum_bracing_height);
    support.base_type = object.value("base_type").toString(support.base_type);
    support.raft_shape = object.value("raft_shape").toString(support.raft_shape);
    support.raft_edge_bevel =
        object.value("raft_edge_bevel_mm").toDouble(support.raft_edge_bevel);
    support.peel_force_estimation = object.value("enable_peel_force_estimation")
                                        .toBool(support.peel_force_estimation);
    support.maximum_layer_area =
        object.value("maximum_layer_area_mm2").toDouble(support.maximum_layer_area);
    support.load_safety_factor =
        object.value("load_safety_factor").toDouble(support.load_safety_factor);
    support.adaptive_density =
        object.value("adaptive_support_density").toBool(support.adaptive_density);
    support.adaptive_diameter =
        object.value("adaptive_support_diameter").toBool(support.adaptive_diameter);
    support.center_load_balancing =
        object.value("center_of_load_balancing").toBool(support.center_load_balancing);
    support.detect_thin_features =
        object.value("detect_thin_features").toBool(support.detect_thin_features);
    support.detect_suction_cups =
        object.value("detect_suction_cups").toBool(support.detect_suction_cups);
    support.detect_unsupported_bridges = object.value("detect_unsupported_bridges")
                                             .toBool(support.detect_unsupported_bridges);
    support.minimum_feature_size =
        object.value("minimum_feature_size_mm").toDouble(support.minimum_feature_size);
    support.edge_reinforcement =
        object.value("edge_reinforcement").toBool(support.edge_reinforcement);
    support.avoid_visible_surfaces =
        object.value("avoid_visible_surfaces").toBool(support.avoid_visible_surfaces);
    support.validate_printability = object.value("validate_support_printability")
                                        .toBool(support.validate_printability);
    support.segments = object.value("radial_segments").toInt(support.segments);
    support.manual = supportPointsFromJson(object.value("manual_points").toArray());
    const auto automatic = object.value("automatic_points");
    if (automatic.isArray())
        support.automatic_contacts = supportPointsFromJson(automatic.toArray());
    if (has_workshop)
        synchronizeNativeFromWorkshop(support);
    return support;
}

bool sameSupportSettings(const SupportSettings &left, const SupportSettings &right) {
    return supportJson(left) == supportJson(right);
}

bool sameWorkshopProfile(const QJsonObject &actual, const QJsonObject &expected) {
    if (actual.size() != expected.size())
        return false;
    for (auto field = expected.constBegin(); field != expected.constEnd(); ++field) {
        const auto value = actual.value(field.key());
        if (value.isDouble() && field.value().isDouble()) {
            if (float(value.toDouble()) != float(field.value().toDouble()))
                return false;
        } else if (value != field.value()) {
            return false;
        }
    }
    return true;
}

} // namespace

MainWindow::MainWindow(const QStringList &initial_files, QWidget *parent, bool non_interactive)
    : QMainWindow(parent), m_non_interactive(non_interactive) {
    setWindowTitle("NCSlicer");
    setWindowIcon(QIcon(":/icons/applogo.svg"));
    resize(1500, 900);
    setAcceptDrops(true);
    buildInterface();
    for (auto *editor : findChildren<QAbstractSpinBox *>())
        editor->setFocusPolicy(Qt::StrongFocus);
    for (auto *editor : findChildren<QComboBox *>())
        editor->setFocusPolicy(Qt::StrongFocus);
    qApp->installEventFilter(this);
    connect(qApp, &QApplication::focusChanged, this, [this] {
        // Run after the editor's valueChanged/selection handlers, not with
        // values belonging to the previously selected object.
        QTimer::singleShot(0, this, [this] { syncSupportPreview(); });
    });
    connectActions();
    m_print_status_timer = new QTimer(this);
    m_print_status_timer->setSingleShot(true);
    connect(m_print_status_timer, &QTimer::timeout, this, [this] { pollPrintStatus(); });
    connect(m_cloud_config, &QLineEdit::textChanged, this, [this] { resetPrintStatus(); });
    connect(m_printer_id, &QLineEdit::textChanged, this, [this] { resetPrintStatus(); });
    m_live = new LiveSlicer(this);
    m_output_label = new QLabel;
    m_output_label->setTextFormat(Qt::PlainText);
    m_output_label->setSizePolicy(QSizePolicy::Ignored, QSizePolicy::Preferred);
    statusBar()->addWidget(m_output_label, 1);
    setOutputStatus("No prepared PWSZ. Press Slice.");
    m_live_status = new QLabel(m_continuous_support_update->isChecked() ?
        "Live supports: ready" : "Live supports: paused", this);
    statusBar()->addPermanentWidget(m_live_status);
    m_live->status = [this](const QString &text) { m_live_status->setText(text); };
    m_live->completed = [this](const LiveResult &result) {
        if (m_live_suspended || m_slice_overlay_active) return;
        m_explicit_support_updates.clear();
        QStringList warnings;
        if (result.metadata.contains("error")) warnings.append(result.metadata.value("error").toString());
        for (const auto &item : result.objects) {
            const auto found = std::find_if(m_objects.begin(), m_objects.end(), [&](const auto &object) {
                return object->id == item.id;
            });
            if (found == m_objects.end()) continue;
            auto &object = **found;
            object.live_dirty = false;
            object.live_valid = !item.metadata.contains("error");
            object.live_supports = item.supports;
            object.live_automatic_contacts = supportPointsFromJson(item.metadata.value("automatic_points").toArray());
            object.live_support_minimum = item.minimum;
            object.live_support_maximum = item.maximum;
            if (item.reference_origin)
                object.live_support_origin = *item.reference_origin;
            const auto source_xy = item.metadata.value("support_source_xy_mm").toArray();
            object.live_source_xy = source_xy.size() == 2
                ? std::optional(QVector2D(source_xy[0].toDouble(), source_xy[1].toDouble()))
                : std::nullopt;
            // A failed/superseded background job must not drop the model back
            // onto the plate.  Auto lift is deterministic and is applied by
            // the UI before the expensive support calculation starts.
            if (object.live_valid)
                object.live_lift = item.metadata.value("lift_mm").toDouble();
            else
                updateAutomaticSupportLift(object);
            object.live_support_count = object.live_valid ? item.metadata.value("count").toInt() : 0;
            syncLinkedCopies(object);
            if (!object.live_valid) warnings.append(object.display_name + ": " + item.metadata.value("error").toString());
            for (const auto &warning : item.metadata.value("warnings").toArray())
                warnings.append(object.display_name + ": " + warning.toString());
        }
        if (!result.objects.empty() && m_manual_edit)
            refreshManualSupports();
        if (!result.objects.empty())
            m_view->setLiveSupports(m_objects);
        int count = 0;
        for (const auto &object : m_objects)
            if (object->visible && object->live_valid)
                count += object->live_support_count;
        m_live_status->setText(QString("%1: %2 supports · %3 updated · %4 s%5")
            .arg(m_continuous_support_update->isChecked() ? "Live" : "Manual update")
            .arg(count).arg(result.objects.size())
            .arg(result.metadata.value("elapsed_ms").toDouble()/1000.0, 0, 'f', 2)
            .arg(warnings.isEmpty() ? "" : " · review warnings"));
        m_live_status->setToolTip(warnings.isEmpty() ?
            "Production support geometry. Slice is still required to prepare a printable PWSZ." : warnings.join('\n'));
        if (!warnings.isEmpty()) appendLog("Live supports (not a prepared job):\n" + warnings.join('\n'));
        updateLayerControls();
    };
    loadSettings();
    printingZoneChanged();
    if (!initial_files.isEmpty())
        importPaths(initial_files);
    updateActions();
    syncPrintSettingsHistoryBaseline();
    m_history_enabled = true;
    updateHistoryActions();
    if (!m_non_interactive && QFileInfo(m_cloud_config->text()).isFile())
        QTimer::singleShot(0, this, [this] { connectToCloud(false); });
}

MainWindow::~MainWindow() {
    // Qt can close editors and release the mouse grab during destruction.
    static_cast<PartListDelegate *>(m_object_list->itemDelegate())->clearRenameHandler();
    m_view->setTransformFinishedHandler({});
    if (m_slice_process)
        stopBackgroundCli(m_slice_process);
    // Destroy controller before widgets: a queued result must never access a
    // half-destructed window. The worker owns its engine until it returns.
    delete m_live;
    m_live = nullptr;
}

void MainWindow::syncSupportPreview() {
    if (!m_support_preview) return;
    QWidget *focused = QApplication::focusWidget();
    QWidget *editor = nullptr;
    for (QWidget *field : m_support_preview_controls)
        if (field != m_support_preset && focused &&
            (focused == field || field->isAncestorOf(focused))) {
            editor = field;
            break;
        }
    SceneObject *model = firstSelectedModel();
    if (!isVisible() || !m_support_panel->isVisible() || !editor ||
        !editor->isVisible() || !editor->isEnabled() || !model) {
        m_support_preview->hide();
        m_support_preview->setFocusedParameter(nullptr, {}, {});
        return;
    }
    SupportSettings settings = m_manual_edit ? supportSettingsFromControls(model->supports)
                                              : model->supports;
    if (m_manual_edit) {
        settings.manual.clear();
        settings.automatic_contacts.reset();
    }
    settings.layer_height = m_layer_height->value();
    m_support_preview->setSettings(settings, QJsonDocument(supportJson(settings)).toJson(QJsonDocument::Compact));
    QString label;
    for (QFormLayout *form : m_support_forms)
        if (auto *text = qobject_cast<QLabel *>(form->labelForField(editor))) label = text->text();
    if (label.isEmpty())
        if (const auto *checkbox = qobject_cast<const QCheckBox *>(editor))
            label = checkbox->text();
    m_support_preview->setFocusedParameter(editor, label, editor->property("supportPreviewRegion").toString());
    // Leave the focused field AND its label unobscured. Fit to the current
    // monitor; the tool window must never activate itself or steal wheel focus.
    QPoint position = editor->mapToGlobal(QPoint(editor->width() + 12, editor->height() + 8));
    const QRect available = editor->screen()->availableGeometry();
    position.setX(std::clamp(position.x(), available.left(),
        std::max(available.left(), available.right() - m_support_preview->width() + 1)));
    position.setY(std::clamp(position.y(), available.top(),
        std::max(available.top(), available.bottom() - m_support_preview->height() + 1)));
    m_support_preview->move(position);
    m_support_preview->show();
}

void MainWindow::scheduleLive(const QSet<quint64> &requested) {
    if (!m_live || (m_non_interactive && !m_live_test) || m_live_suspended ||
        m_slice_overlay_active || m_gizmo_history_recorded)
        return;
    const bool continuous = m_continuous_support_update->isChecked();
    const bool had_explicit_work = !m_explicit_support_updates.isEmpty();
    if (!continuous)
        m_explicit_support_updates.unite(requested);
    const std::array<double, 3> zone{m_zone[0]->value(), m_zone[1]->value(), m_zone[2]->value()};
    const double height = m_layer_height->value();
    std::vector<quint64> ids;
    std::vector<LiveTarget> targets;
    std::vector<SceneObject> models;
    bool visibility_changed = false;
    bool lift_changed = false;
    QSet<quint64> visible_sources;
    for (const auto &object : m_objects)
        if (object->visible && object->copy_source_id)
            visible_sources.insert(object->copy_source_id);
    for (auto &object : m_objects) {
        if (!object->editable || !object->isModel() || object->copy_source_id ||
            (!object->visible && !visible_sources.contains(object->id)))
            continue;
        ids.push_back(object->id);
        const auto position = object->move.toVector2D();
        const bool position_changed = position != object->live_requested_xy;
        LiveShapeKey key{object->sourcePath(), object->workshop_node, object->workshop_saved_supports,
                         {object->rotate.x(), object->rotate.y(), object->support_rotation_z},
                         signedScale(*object), object->move.z(), zone, height,
                         object->support_settings_revision};
        bool shape_changed = !object->live_key || !(*object->live_key == key);
        if ((shape_changed || position_changed || !object->live_valid) && rebaseOffPlatformSupportSource(*object, zone)) {
            key.rotation.setZ(object->support_rotation_z);
            shape_changed = true;
        }
        const bool auto_contacts = object->supports.enabled && object->supports.automatic &&
                                   !object->supports.automatic_contacts;
        bool moved_needs_work = position_changed && (!object->live_valid ||
            (auto_contacts && object->live_supports.isEmpty()));
        if (!object->support_source_xy && position_changed) {
            moved_needs_work |= !object->supports.manual.empty();
            if (!moved_needs_work && !object->live_supports.isEmpty()) {
                const auto placement = object->liveSupportTransform();
                const auto lo = object->live_support_minimum;
                const auto hi = object->live_support_maximum;
                const double half_x = zone[0] * 0.5;
                const double half_y = zone[1] * 0.5;
                for (float x : {lo.x(), hi.x()}) {
                    for (float y : {lo.y(), hi.y()}) {
                        const auto point = placement.map(QVector3D(x, y, 0));
                        moved_needs_work |= std::abs(point.x()) > half_x || std::abs(point.y()) > half_y;
                    }
                }
            }
        }
        if (shape_changed || moved_needs_work) {
            if (!continuous && !requested.contains(object->id))
                m_explicit_support_updates.remove(object->id);
            object->live_key = key;
            object->live_dirty = true;
            visibility_changed |= object->live_valid;
            object->live_valid = false;
            if (shape_changed) {
                const double previous_lift = object->live_lift;
                updateAutomaticSupportLift(*object);
                lift_changed |= previous_lift != object->live_lift;
            }
            syncLinkedCopies(*object);
        }
        if (object->live_dirty && (continuous || m_explicit_support_updates.contains(object->id))) {
            object->live_requested_xy = position;
            // Live returns plate-space triangles at the requested XY and yaw.
            // Match that pose using the preview mesh's origin, which can differ
            // from the origin of the raw 3MF/STL mesh used by the backend.
            if (object->rotate.z() == object->support_rotation_z)
                object->live_support_origin = object->display_transform.column(3).toVector2D();
            object->live_support_rotation_z = object->support_rotation_z;
            targets.push_back({object->id, key, position, object->support_source_xy});
            models.push_back(*object);
        }
    }
    if (lift_changed)
        m_view->updateObjectTransforms(m_objects);
    else if (visibility_changed)
        m_view->updateLiveSupportVisibility(m_objects);
    // Only reveal the drag preview once the final support keys have been checked.
    m_view->setHiddenLiveSupports({}, m_objects);
    if (!continuous && targets.empty()) {
        if (had_explicit_work)
            m_live->cancel();
        m_explicit_support_updates.clear();
        m_live_status->setText("Live supports: paused");
        return;
    }
    m_live->submit(std::move(ids), std::move(targets), std::move(models),
                   [zone, height](const auto &active, const auto &dirty) {
                       return liveProjectJson(active, dirty, zone, height);
                   });
}

void MainWindow::buildInterface() {
    auto *file_menu = menuBar()->addMenu("&File");
    m_save_action = file_menu->addAction(QIcon(":/icons/save.png"), "Save project");
    m_save_action->setShortcut(QKeySequence::Save);
    m_save_as_action = file_menu->addAction("Save project as…");
    m_save_as_action->setShortcut(QKeySequence::SaveAs);
    connect(m_save_action, &QAction::triggered, this, [this] { saveProject(false); });
    connect(m_save_as_action, &QAction::triggered, this, [this] { saveProject(true); });
    auto *edit_menu = menuBar()->addMenu("&Edit");
    m_undo_action = edit_menu->addAction(QIcon(":/icons/undo.png"), "Undo");
    m_undo_action->setShortcut(QKeySequence::Undo);
    m_redo_action = edit_menu->addAction(QIcon(":/icons/redo.png"), "Redo");
    m_redo_action->setShortcut(QKeySequence("Ctrl+Shift+Z"));
    connect(m_undo_action, &QAction::triggered, this, [this] { undo(); });
    connect(m_redo_action, &QAction::triggered, this, [this] { redo(); });

    auto *toolbar = addToolBar("Workflow");
    toolbar->setObjectName("workflowToolbar");
    toolbar->setToolButtonStyle(Qt::ToolButtonIconOnly);
    const QSize button_size(32, 32);
    toolbar->setIconSize(button_size);
    toolbar->setStyleSheet("QToolButton { padding: 0; margin: 0; border: 0; }"
                           "QToolButton:enabled:hover { background: palette(midlight); }"
                           "QToolButton:checked, QToolButton:pressed { background: palette(mid); }"
                           "QToolButton:focus { outline: 1px solid palette(highlight); }"
                           "QToolButton::menu-indicator { image: none; width: 0; }");
    toolbar->setMovable(false);
    // The supplied artwork is deliberately the only icon source. Do not mix it
    // with platform-dependent QStyle icons: they vary between desktops and can
    // misleadingly depict a different operation.
    m_import_action = toolbar->addAction(QIcon(":/icons/import.png"), "Import…");
    toolbar->addAction(m_save_action);
    m_open_recent_action = toolbar->addAction(QIcon(":/icons/recent.png"), "Open Recent");
    auto *recent_menu = new QMenu("Open Recent", toolbar);
    recent_menu->setToolTipsVisible(true);
    m_open_recent_action->setMenu(recent_menu);
    if (auto *button = qobject_cast<QToolButton *>(toolbar->widgetForAction(m_open_recent_action)))
        button->setPopupMode(QToolButton::InstantPopup);
    connect(recent_menu, &QMenu::aboutToShow, this, [this, recent_menu] {
        recent_menu->clear();
        const auto paths = QSettings().value(recent_imports_key).toStringList();
        for (const QString &path : paths) {
            const QFileInfo file(path);
            QString label = file.fileName().replace('&', "&&");
            const bool available = file.isFile();
            if (!available)
                label += tr(" (missing)");
            auto *action = recent_menu->addAction(label);
            action->setToolTip(path);
            action->setEnabled(available);
            connect(action, &QAction::triggered, this, [this, path] { importPaths({path}); });
        }
        if (recent_menu->isEmpty())
            recent_menu->addAction(tr("No recent imports"))->setEnabled(false);
    });
    toolbar->addAction(m_undo_action);
    toolbar->addAction(m_redo_action);
    m_layout_action = toolbar->addAction(QIcon(":/icons/layout.png"), "Auto layout");
    toolbar->addSeparator();
    m_slice_action = toolbar->addAction(QIcon(":/icons/slice.png"), "Slice…");
    m_print_action = toolbar->addAction(QIcon(":/icons/run.png"), "Run…");
    m_abort_action = toolbar->addAction(QIcon(":/icons/abort.png"), "Abort");
    toolbar->addSeparator();
    auto *gizmo_group = new QActionGroup(this);
    m_gizmo_actions = gizmo_group;
    gizmo_group->setExclusive(true);
    m_move_action = toolbar->addAction(QIcon(":/icons/move.png"), "Move");
    QAction *rotate = toolbar->addAction(QIcon(":/icons/rotate.png"), "Rotate");
    QAction *scale = toolbar->addAction(QIcon(":/icons/scale.png"), "Scale");
    for (QAction *action : {m_move_action, rotate, scale}) {
        action->setCheckable(true);
        gizmo_group->addAction(action);
    }
    m_move_action->setChecked(true);
    toolbar->addSeparator();
    m_status_action = toolbar->addAction(QIcon(":/icons/status.png"), "Printer status");
    for (auto *action : toolbar->actions()) {
        if (auto *button = qobject_cast<QToolButton *>(toolbar->widgetForAction(action)))
            button->setFixedSize(button_size);
    }

    connect(m_import_action, &QAction::triggered, this, [this] { importDialog(); });
    auto *delete_action = new QAction(this);
    delete_action->setShortcut(QKeySequence::Delete);
    delete_action->setShortcutContext(Qt::WindowShortcut);
    addAction(delete_action);
    connect(delete_action, &QAction::triggered, this, [this] {
        if (m_manual_edit)
            removeManualSupport();
        else
            deleteSelection();
    });
    connect(m_layout_action, &QAction::triggered, this, [this] { autoLayout("Layout All"); });
    connect(m_slice_action, &QAction::triggered, this, [this] { sliceScene(); });
    connect(m_print_action, &QAction::triggered, this, [this] { togglePrinting(); });
    connect(m_abort_action, &QAction::triggered, this, [this] { abortOperations(); });
    connect(m_move_action, &QAction::triggered, this,
            [this] { m_view->setGizmoMode(PrintView::GizmoMode::Move); });
    connect(rotate, &QAction::triggered, this,
            [this] { m_view->setGizmoMode(PrintView::GizmoMode::Rotate); });
    connect(scale, &QAction::triggered, this,
            [this] { m_view->setGizmoMode(PrintView::GizmoMode::Scale); });
    connect(m_status_action, &QAction::triggered, this, [this] { requestPrinterStatus(); });

    setDockOptions(QMainWindow::AnimatedDocks | QMainWindow::AllowNestedDocks |
                   QMainWindow::AllowTabbedDocks);
    setCentralWidget(buildCentre());
    connect(m_fit_action, &QAction::triggered, this, [this] {
        m_zoom_box_action->setChecked(false);
        m_view->zoomToFit();
    });
    connect(m_zoom_box_action, &QAction::toggled, m_view, &PrintView::setZoomBoxEnabled);
    connect(gizmo_group, &QActionGroup::triggered, this,
            [this] { m_zoom_box_action->setChecked(false); });

    m_parts_panel = new QWidget;
    auto *object_layout = new QVBoxLayout(m_parts_panel);
    m_object_list = new PartsList;
    m_object_list->setIconSize(QSize(20, 20));
    m_object_list->setSelectionMode(QAbstractItemView::ExtendedSelection);
    m_object_list->setEditTriggers(QAbstractItemView::NoEditTriggers);
    m_object_list->setContextMenuPolicy(Qt::CustomContextMenu);
    m_object_list->setItemDelegate(new PartListDelegate(m_object_list,
        [this](const QSet<quint64> &ids, const QString &name) { applyPartNames(ids, name); }));
    object_layout->addWidget(m_object_list, 1);
    auto *hint = new QLabel("Right-click to manage parts. "
                            "Double-click a part to open Transform.");
    hint->setWordWrap(true);
    hint->setStyleSheet("color: #8e9bad;");
    object_layout->addWidget(hint);
    m_tabs = new QTabWidget;
    m_tabs->setUsesScrollButtons(true);
    m_transform_panel = buildTransformPanel();
    connect(m_tabs, &QTabWidget::currentChanged, this, [this] {
        if (m_tabs->currentWidget() != m_transform_panel)
            m_punch_mode->setChecked(false);
    });
    m_support_panel = buildSupportPanel();
    m_pcb_panel = buildPcbPanel();
    m_tabs->addTab(m_parts_panel, QIcon(":/icons/part.png"), "Parts");
    m_tabs->addTab(m_transform_panel, QIcon(":/icons/move.png"), "Transform");
    m_tabs->addTab(m_support_panel, QIcon(":/icons/supports.png"), "Support");
    m_tabs->addTab(m_pcb_panel, QIcon(":/icons/settings.png"), "Layer");
    m_tabs->addTab(buildPrintPanel(), QIcon(":/icons/zoneSize.png"), "Print Zone");
    m_tabs->addTab(buildCloudPanel(), QIcon(":/icons/cloud.png"), "Device");
    auto *settings_dock = new QDockWidget("Settings", this);
    settings_dock->setObjectName("settingsDock");
    settings_dock->setWidget(m_tabs);
    auto *hidden_title = new QWidget(settings_dock);
    hidden_title->setFixedHeight(0);
    settings_dock->setTitleBarWidget(hidden_title);
    connect(settings_dock, &QDockWidget::topLevelChanged, settings_dock,
            [settings_dock, hidden_title](bool floating) {
                settings_dock->setTitleBarWidget(floating ? nullptr : hidden_title);
            });
    settings_dock->setMinimumWidth(minimum_right_dock_width);
    addDockWidget(Qt::RightDockWidgetArea, settings_dock);
    for (auto *page : {m_transform_panel, m_support_panel, m_pcb_panel})
        setContextTabAvailable(m_tabs, page, false);

    m_layer_dock = new QDockWidget("Layers", this);
    m_layer_dock->setObjectName("layersDock");
    QFont layers_title_font = m_layer_dock->font();
    layers_title_font.setBold(true);
    m_layer_dock->setFont(layers_title_font);
    auto *layers_panel = buildLayersPanel();
    QFont layers_content_font = layers_panel->font();
    layers_content_font.setBold(false);
    layers_panel->setFont(layers_content_font);
    m_layer_dock->setWidget(layers_panel);
    m_layer_dock->setMinimumWidth(minimum_right_dock_width);
    addDockWidget(Qt::RightDockWidgetArea, m_layer_dock);
    splitDockWidget(settings_dock, m_layer_dock, Qt::Vertical);
    resizeDocks({settings_dock}, {minimum_right_dock_width}, Qt::Horizontal);
    resizeDocks({settings_dock, m_layer_dock}, {710, 155}, Qt::Vertical);

    auto *dock = new QDockWidget("Rust API output", this);
    dock->setObjectName("rustApiOutputDock");
    m_log = new QPlainTextEdit;
    m_log->setReadOnly(true);
    m_log->setMaximumBlockCount(2000);
    dock->setWidget(m_log);
    dock->setMinimumHeight(120);
    addDockWidget(Qt::BottomDockWidgetArea, dock);
    dock->hide();

    auto *view_menu = menuBar()->addMenu("&View");
    view_menu->addAction(settings_dock->toggleViewAction());
    view_menu->addAction(m_layer_dock->toggleViewAction());
    view_menu->addAction(dock->toggleViewAction());

    m_history_timer = new QTimer(this);
    m_history_timer->setSingleShot(true);
    m_history_timer->setInterval(400);
    connect(m_history_timer, &QTimer::timeout, this, [this] {
        m_history_coalescing = false;
    });
    appendLog("Unified scene ready. Slice prepares a PWSZ; Run only uploads and starts it.");
}

QWidget *MainWindow::buildCentre() {
    auto *container = new QWidget;
    auto *layout = new QVBoxLayout(container);
    layout->setContentsMargins(0, 0, 0, 0);
    m_view = new PrintView;
    layout->addWidget(m_view, 1);

    auto *view_tools = new QToolBar("View", m_view);
    view_tools->setObjectName("canvasViewTools");
    view_tools->setMovable(false);
    view_tools->setFloatable(false);
    view_tools->setIconSize(QSize(22, 22));
    view_tools->setStyleSheet("QToolBar#canvasViewTools { background: rgba(34, 46, 62, 185); "
                              "border: 1px solid rgba(105, 127, 154, 145); border-radius: 6px; padding: 2px; }");
    auto *overlay = new QGridLayout(m_view);
    overlay->setContentsMargins(10, 10, 10, 0);
    overlay->addWidget(view_tools, 0, 0, Qt::AlignHCenter | Qt::AlignTop);
    m_fit_action = view_tools->addAction(QIcon(":/icons/fit.png"), "Zoom to Fit");
    m_zoom_box_action = view_tools->addAction(QIcon(":/icons/zoomBox.png"), "Zoom Box");
    m_zoom_box_action->setCheckable(true);

    const auto view_icon = [](const QString &name) { return QIcon(":/icons/icons/" + name + "_40.png"); };
    auto *orientation = new ViewComboBox(view_tools);
    orientation->setAccessibleName("Axonometric view");
    orientation->setToolTip("Change the camera orientation");
    orientation->addItem(view_icon("viewIsometric"), "Isometric", int(PrintView::AxonometricView::Isometric));
    orientation->addItem(view_icon("viewDiametric"), "Dimetric", int(PrintView::AxonometricView::Dimetric));
    orientation->addItem(view_icon("viewTrimetric"), "Trimetric", int(PrintView::AxonometricView::Trimetric));
    connect(orientation, &QComboBox::activated, m_view, [view = m_view, orientation](int index) {
        view->setAxonometricView(static_cast<PrintView::AxonometricView>(orientation->itemData(index).toInt()));
    });
    view_tools->addWidget(orientation);

    auto *style = new ViewComboBox(view_tools);
    style->setAccessibleName("Display style");
    style->addItem(view_icon("viewShadedEdges"), "Shaded with Edges", int(PrintView::DisplayStyle::ShadedEdges));
    style->addItem(view_icon("viewShaded"), "Shaded", int(PrintView::DisplayStyle::Shaded));
    style->addItem(view_icon("viewHLV"), "Hidden Lines Visible", int(PrintView::DisplayStyle::HiddenLinesVisible));
    style->addItem(view_icon("viewWireframe"), "Wireframe", int(PrintView::DisplayStyle::Wireframe));
    style->setCurrentIndex(style->findData(int(PrintView::DisplayStyle::Shaded)));
    connect(style, &QComboBox::currentIndexChanged, m_view, [view = m_view, style](int index) {
        view->setDisplayStyle(static_cast<PrintView::DisplayStyle>(style->itemData(index).toInt()));
    });
    view_tools->addWidget(style);

    auto *perspective = view_tools->addAction(view_icon("viewPerspective"), "Perspective");
    perspective->setCheckable(true);
    perspective->setChecked(true);
    perspective->setToolTip("Toggle Perspective / Orthographic projection");
    connect(perspective, &QAction::toggled, m_view, &PrintView::setPerspectiveEnabled);

    auto *section = view_tools->addAction(view_icon("sectionView"), "Section View");
    section->setCheckable(true);
    section->setToolTip("Section View. Drag the arrows to move the plane or the rings to rotate it. "
                        "Hold Ctrl to snap to the grid step or 15°.");
    connect(section, &QAction::toggled, m_view, [this](bool enabled) {
        if (enabled)
            m_zoom_box_action->setChecked(false);
        m_view->setSectionView(enabled);
    });

    auto *help = new QLabel(
        "3D: click object to select; drag selected object with the active Move/Rotate/Scale "
        "gizmo. Drag empty space for CAD box selection (right = crossing, left = enclosed); "
        "Middle-button drag orbits; right/Shift-left drag pans. Slice overlays the selected layer in 3D; "
        "Esc or Ctrl+Z exits that overlay.");
    help->setWordWrap(true);
    help->setStyleSheet("color: #8e9bad;");
    layout->addWidget(help);
    return container;
}

QWidget *MainWindow::buildLayersPanel() {
    m_layer_controls = new QWidget;
    auto *layout = new QVBoxLayout(m_layer_controls);
    auto *estimates = new QVBoxLayout;
    estimates->setSpacing(2);
    m_printing_time_label = new QLabel("Print time: —");
    m_printing_time_label->setWordWrap(true);
    m_printing_time_label->setToolTip(
        "Total time, with the estimated time through the selected layer in parentheses.");
    estimates->addWidget(m_printing_time_label);
    m_resin_usage_label = new QLabel("Resin usage: —");
    estimates->addWidget(m_resin_usage_label);
    layout->addLayout(estimates);
    m_layer_number = new QSpinBox;
    m_layer_number->setAccessibleName("Layer number");
    m_layer_number->setToolTip("Layer number");
    m_layer_number->setRange(1, 1);
    m_layer_number->setKeyboardTracking(false);
    m_layer_number->setEnabled(false);
    fitNumericField(m_layer_number);
    auto *layer_row = new QHBoxLayout;
    m_layer_label = new QLabel("0 layers Z=0.000 mm");
    layer_row->addWidget(m_layer_label);
    layer_row->addWidget(m_layer_number, 1);
    layout->addLayout(layer_row);
    m_layer_slider = new QSlider(Qt::Horizontal);
    m_layer_slider->setRange(0, 0);
    m_layer_slider->setEnabled(false);
    layout->addWidget(m_layer_slider);
    auto *opacity = new QGroupBox("Opacity");
    QFont opacity_title_font = opacity->font();
    opacity_title_font.setBold(true);
    opacity->setFont(opacity_title_font);
    auto *opacity_grid = new QGridLayout(opacity);
    opacity_grid->setColumnStretch(2, 1);
    const auto add_opacity = [this, opacity, opacity_grid](int row, const QString &name,
                                                  const QString &icon, QSlider *&slider,
                                                  auto setter) {
        auto *icon_label = new QLabel;
        icon_label->setPixmap(QIcon(icon).pixmap(QSize(20, 20)));
        auto *name_label = new QLabel(name);
        auto *value_label = new QLabel;
        QFont content_font = opacity->font();
        content_font.setBold(false);
        name_label->setFont(content_font);
        value_label->setFont(content_font);
        value_label->setMinimumWidth(38);
        value_label->setAlignment(Qt::AlignRight | Qt::AlignVCenter);
        slider = new QSlider(Qt::Horizontal);
        slider->setFont(content_font);
        slider->setAccessibleName(name + " opacity");
        slider->setMinimumWidth(54);
        slider->setRange(0, 100);
        slider->setValue(22);
        slider->setEnabled(false);
        opacity_grid->addWidget(icon_label, row, 0);
        opacity_grid->addWidget(name_label, row, 1);
        opacity_grid->addWidget(slider, row, 2);
        opacity_grid->addWidget(value_label, row, 3);
        connect(slider, &QSlider::valueChanged, this,
                [setter, value_label](int value) {
                    value_label->setText(QString::number(value) + "%");
                    setter(value);
                });
        value_label->setText(QString::number(slider->value()) + "%");
    };
    add_opacity(0, "Supports", ":/icons/supportsOpacity.png", m_support_opacity,
                [this](int value) { m_view->setSupportOpacity(value); });
    add_opacity(1, "Model", ":/icons/partVisibility.png", m_model_opacity,
                [this](int value) { m_view->setModelOpacity(value); });
    layout->addWidget(opacity);
    layout->addStretch();

    m_layer_timer = new QTimer(this);
    m_layer_timer->setSingleShot(true);
    m_layer_timer->setInterval(20);
    m_layer_timer->setTimerType(Qt::PreciseTimer);
    connect(m_layer_slider, &QSlider::valueChanged, this, [this](int value) {
        const QSignalBlocker blocker(m_layer_number);
        m_layer_number->setValue(value + 1);
        updateLayerLabel(value);
        if (!m_layer_timer->isActive())
            m_layer_timer->start();
    });
    connect(m_layer_number, &QSpinBox::valueChanged, this,
            [this](int value) { m_layer_slider->setValue(value - 1); });
    connect(m_layer_slider, &QSlider::sliderReleased, this, [this] {
        m_layer_timer->stop();
        m_view->setLayer(m_layer_slider->value());
    });
    connect(m_layer_timer, &QTimer::timeout, this,
            [this] { m_view->setLayer(m_layer_slider->value()); });
    return m_layer_controls;
}

QWidget *MainWindow::buildTransformPanel() {
    auto *panel = new QWidget;
    panel->setObjectName("transformPanel");
    auto *layout = new QVBoxLayout(panel);
    layout->setContentsMargins(6, 6, 6, 6);
    layout->setSpacing(4);
    m_break_copy_link = new QPushButton(QIcon(":/icons/abort.png"), "Break Copy Link", panel);
    m_break_copy_link->hide();
    layout->addWidget(m_break_copy_link);
    connect(m_break_copy_link, &QPushButton::clicked, this, [this] {
        if (m_busy_depth > 0)
            return;
        recordHistory(false);
        for (auto *object : selectedObjects())
            breakCopyLink(*object);
        refreshObjectList();
        loadTransformControls();
        invalidateSlice();
        m_view->updateObjectTransforms(m_objects);
    });
    const auto section = [panel, layout](const QString &title, const QString &icon = {}) {
        if (layout->count() > 0) {
            auto *separator = new QFrame(panel);
            separator->setFrameShape(QFrame::HLine);
            layout->addWidget(separator);
        }
        auto *heading = new QWidget(panel);
        auto *heading_layout = new QHBoxLayout(heading);
        heading_layout->setContentsMargins(0, 0, 0, 0);
        heading_layout->setSpacing(6);
        if (!icon.isEmpty()) {
            auto *icon_label = new QLabel(heading);
            icon_label->setPixmap(QIcon(":/icons/" + icon + ".png").pixmap(24, 24));
            icon_label->setFixedSize(24, 24);
            icon_label->setAlignment(Qt::AlignCenter);
            icon_label->setToolTip(title);
            heading_layout->addWidget(icon_label);
        }
        auto *heading_text = new QLabel(title, heading);
        heading_layout->addWidget(heading_text);
        heading_layout->addStretch();
        auto heading_font = heading_text->font();
        heading_font.setWeight(QFont::DemiBold);
        heading_text->setFont(heading_font);
        heading->setStyleSheet("font-weight: 600;");
        layout->addWidget(heading);
        auto *rows = new QGridLayout;
        rows->setContentsMargins(0, 0, 0, 0);
        rows->setHorizontalSpacing(6);
        rows->setVerticalSpacing(3);
        layout->addLayout(rows);
        return rows;
    };
    const auto add_icon = [](QGridLayout *rows, int row, int column,
                            const QString &asset, const QString &description) {
        auto *label = new QLabel;
        label->setPixmap(QIcon(":/icons/icons/" + asset + "_40.png").pixmap(24, 24));
        label->setSizePolicy(QSizePolicy::Fixed, QSizePolicy::Fixed);
        label->setToolTip(description);
        label->setAlignment(Qt::AlignCenter);
        rows->addWidget(label, row, column);
    };

    auto *move_rows = section("Move", "move");
    auto *rotate_rows = section("Rotate/Mirror", "rotate");
    auto *scale_rows = section("Scale", "scale");
    auto *pattern_rows = section("Linear Pattern", "linearPattern");
    pattern_rows->setColumnStretch(2, 1);
    m_pattern_count_x = new QSpinBox(panel);
    m_pattern_count_y = new QSpinBox(panel);
    m_pattern_count_x->setToolTip(tr("Number of columns, including the source column."));
    m_pattern_count_y->setToolTip(tr("Number of rows, including the source row."));
    m_pattern_direction = spin(0, 360, 0, 2, 15);
    m_pattern_direction->setToolTip(tr("Rotate both grid axes counterclockwise from +X."));
    m_pattern_offset_x = spin(0, 10000, 0, 3, 0.1);
    m_pattern_offset_y = spin(0, 10000, 0, 3, 0.1);
    m_pattern_offset_x->setToolTip(tr("Spacing along X. Defaults to the source width."));
    m_pattern_offset_y->setToolTip(tr("Spacing along Y. Defaults to the source depth."));
    m_pattern_angle = spin(-360, 360, 0, 2, 15);
    m_pattern_angle->setToolTip(tr("Extra rotation around Z per step along either grid axis."));
    for (auto *angle : {m_pattern_direction, m_pattern_angle})
        angle->setSuffix("°");
    for (auto *offset : {m_pattern_offset_x, m_pattern_offset_y})
        offset->setSuffix(" mm");
    const auto pattern_field = [&](int row, const QString &title, QAbstractSpinBox *field,
                                   const QString &asset) {
        add_icon(pattern_rows, row, 0, asset, title);
        auto *label = new QLabel(title, panel);
        label->setWordWrap(true);
        label->setBuddy(field);
        pattern_rows->addWidget(label, row, 1);
        pattern_rows->addWidget(field, row, 2);
        field->setObjectName(asset);
        field->setAccessibleName(title);
        // A partially typed count must never remove manually placed instances.
        field->setKeyboardTracking(false);
    };
    pattern_field(0, tr("Instance number X:"), m_pattern_count_x, "linearPatternInstanceNumX");
    pattern_field(1, tr("Instance number Y:"), m_pattern_count_y, "linearPatternInstanceNumY");
    pattern_field(2, tr("Direction:"), m_pattern_direction, "linearPatternDir");
    pattern_field(3, tr("Offset X:"), m_pattern_offset_x, "linearPatternDimY");
    pattern_field(4, tr("Offset Y:"), m_pattern_offset_y, "linearPatternDimX");
    pattern_field(5, tr("Angle:"), m_pattern_angle, "linearPatternAngle");
    m_pattern_total = new QLabel(panel);
    pattern_rows->addWidget(m_pattern_total, 6, 0, 1, 3);
    for (auto *field : {m_pattern_count_x, m_pattern_count_y}) {
        field->setRange(1, LinearPattern::max_instances);
        connect(field, &QSpinBox::valueChanged, this, [this, field] { applyLinearPattern(field); });
    }
    for (auto *field : {m_pattern_direction, m_pattern_offset_x, m_pattern_offset_y, m_pattern_angle})
        connect(field, &QDoubleSpinBox::valueChanged, this, [this, field] { applyLinearPattern(field); });
    m_hollow_panel = buildHollowPanel(panel);
    layout->addWidget(m_hollow_panel);
    auto *layout_rows = section("Layout", "layoutSection");
    layout_rows->setColumnStretch(2, 1);
    m_layout_spacing = spin(0, 99, 1, 3, 0.1);
    m_layout_spacing->setSuffix(" mm");
    m_layout_margin = spin(0, 99, 1, 3, 0.1);
    m_layout_margin->setSuffix(" mm");
    m_layout_rotation_step = new QSpinBox(panel);
    m_layout_rotation_step->setRange(0, 360);
    m_layout_rotation_step->setValue(90);
    m_layout_rotation_step->setSuffix("°");
    m_layout_rotation_step->setToolTip("Angle between candidate orientations. Set to 0 to keep the current rotation.");
    const auto layout_field = [&](int row, const QString &title, QWidget *field, const QString &icon = {}) {
        if (!icon.isEmpty())
            add_icon(layout_rows, row, 0, icon, title);
        auto *label = new QLabel(title, panel);
        label->setWordWrap(true);
        label->setBuddy(field);
        layout_rows->addWidget(label, row, icon.isEmpty() ? 0 : 1, 1, icon.isEmpty() ? 2 : 1);
        layout_rows->addWidget(field, row, 2);
    };
    layout_field(0, "Model Spacing:", m_layout_spacing, "distBwt");
    layout_field(1, "Platform Margins:", m_layout_margin, "margins");
    layout_field(2, "Rotation Step Z:", m_layout_rotation_step, "dimAngleZ");

    auto *placement_order = new QLabel("Placement Order Settings", panel);
    auto placement_font = placement_order->font();
    placement_font.setWeight(QFont::DemiBold);
    placement_order->setFont(placement_font);
    layout_rows->addWidget(placement_order, 3, 0, 1, 3);
    m_layout_order = new QComboBox(panel);
    m_layout_order->addItems({"Area", "Height"});
    layout_field(4, "Order (large->small):", m_layout_order);
    m_layout_start_position = new QComboBox(panel);
    m_layout_start_position->addItem(QIcon(":/icons/icons/topRight_40.png"), "Top right", int(LayoutStartPosition::TopRight));
    m_layout_start_position->addItem(QIcon(":/icons/icons/topLeft_40.png"), "Top left", int(LayoutStartPosition::TopLeft));
    m_layout_start_position->addItem(QIcon(":/icons/icons/bottomRight_40.png"), "Bottom Right", int(LayoutStartPosition::BottomRight));
    m_layout_start_position->addItem(QIcon(":/icons/icons/bottomLeft_40.png"), "Bottom Left", int(LayoutStartPosition::BottomLeft));
    m_layout_start_position->addItem(QIcon(":/icons/icons/centerPoint_40.png"), "Center", int(LayoutStartPosition::Center));
    layout_field(5, "Start Position:", m_layout_start_position);
    m_layout_platform = new QPushButton("Layout Platform", panel);
    m_layout_platform->setToolTip("Arrange visible objects on the current platform.");
    m_layout_all = new QPushButton(QIcon(":/icons/layout.png"), "Layout All", panel);
    m_layout_all->setToolTip("Arrange all visible objects. The editor works with one platform at a time.");
    layout_rows->addWidget(rowOf({m_layout_platform, m_layout_all}), 6, 0, 1, 3);
    connect(m_layout_platform, &QPushButton::clicked, this, [this] { autoLayout("Layout Platform"); });
    connect(m_layout_all, &QPushButton::clicked, this, [this] { autoLayout("Layout All"); });

    auto *other_rows = section("Other");
    move_rows->setColumnStretch(1, 1);
    rotate_rows->setColumnStretch(1, 1);
    scale_rows->setColumnStretch(1, 1);
    for (int axis = 0; axis < 3; ++axis) {
        const QString name(QChar('X' + axis));
        const QString position = axis == 2 ? "Z offset" : "Move " + name;
        const QString angle = "Rotate " + name;
        const QString scale = "Scale " + name;
        const QString mirror = "Mirror " + name;
        m_move[axis] = spin(-1000.0, 1000.0, 0.0, 3, 1.0);
        m_move[axis]->setSuffix(" mm");
        m_move[axis]->setAccessibleName(position);
        m_move[axis]->setToolTip(position);
        add_icon(move_rows, axis, 0, "dimDelta" + name, position);
        move_rows->addWidget(m_move[axis], axis, 1);

        m_rotate[axis] = spin(-360.0, 360.0, 0.0, 1, 15.0);
        m_rotate[axis]->setSuffix("°");
        m_rotate[axis]->setAccessibleName(angle);
        m_rotate[axis]->setToolTip(angle);
        add_icon(rotate_rows, axis, 0, "dimAngle" + name, angle);
        rotate_rows->addWidget(m_rotate[axis], axis, 1);
        add_icon(rotate_rows, axis, 2, "mirror" + name, mirror);
        m_mirror[axis] = new QCheckBox;
        m_mirror[axis]->setAccessibleName(mirror);
        m_mirror[axis]->setToolTip(mirror);
        rotate_rows->addWidget(m_mirror[axis], axis, 3);

        m_scale[axis] = spin<ScaleSpinBox>(0.001, 1000.0, 1.0, 3, 0.1);
        m_scale[axis]->setStepType(QAbstractSpinBox::DefaultStepType);
        m_scale[axis]->setAccessibleName(scale);
        m_scale[axis]->setToolTip(scale);
        add_icon(scale_rows, axis, 0, "dimScale" + name, scale);
        scale_rows->addWidget(m_scale[axis], axis, 1);
    }
    m_uniform_scaling = new QCheckBox("Uniform scaling");
    m_uniform_scaling->setObjectName("uniformScaling");
    m_uniform_scaling->setChecked(true);
    m_uniform_scaling->setToolTip("Editing any scale axis sets the same factor on X, Y and Z.");
    scale_rows->addWidget(m_uniform_scaling, 3, 0, 1, 2);
    m_constrain_positive_z = new QCheckBox("Constrain Z positive");
    m_constrain_positive_z->setObjectName("constrainPositiveZ");
    m_constrain_positive_z->setChecked(true);
    m_constrain_positive_z->setToolTip("Reset negative model Z offsets to zero.");
    move_rows->addWidget(m_constrain_positive_z, 3, 0, 1, 2);
    m_move[2]->setMinimum(0.0);
    m_move[2]->setToolTip(
        "0 mm = Auto clearance from the support base/raft. Nonzero values are fixed Z offsets.");
    auto *centre = new QPushButton(QIcon(":/icons/icons/center_40.png"), "Center X/Y");
    auto *snap_pcb = new QPushButton(QIcon(":/icons/icons/alignLayers_40.png"), "Align PCB layers");
    centre->setIconSize({20, 20});
    snap_pcb->setIconSize({20, 20});
    other_rows->addWidget(centre, 0, 0);
    other_rows->addWidget(snap_pcb, 0, 1);
    layout->addStretch();
    for (int axis = 0; axis < 3; ++axis) {
        if (axis == 2)
            connect(m_move[axis], &QDoubleSpinBox::valueChanged, this,
                    [this] { applyZOffsetLive(); });
        else
            connect(m_move[axis], &QDoubleSpinBox::valueChanged, this,
                    [this, axis] { applyTransformLive(m_move[axis]); });
        connect(m_rotate[axis], &QDoubleSpinBox::valueChanged, this,
                [this, axis] { applyTransformLive(m_rotate[axis]); });
        connect(m_scale[axis], &QDoubleSpinBox::valueChanged, this,
                [this, axis] { applyTransformLive(m_scale[axis]); });
        connect(m_mirror[axis], &QCheckBox::toggled, this,
                [this, axis] { applyTransformLive(m_mirror[axis]); });
    }
    connect(centre, &QPushButton::clicked, this, [this] { centreSelection(); });
    connect(snap_pcb, &QPushButton::clicked, this, [this] { snapArtworkSelection(); });
    connect(m_constrain_positive_z, &QCheckBox::toggled, this, [this] {
        if (constrainPlateZ(true)) {
            invalidateSlice(false);
            refreshView(false);
        }
        loadTransformControls();
    });
    return settingsPage(panel);
}

QWidget *MainWindow::buildSupportPanel() {
    auto *content = new QWidget;
    auto *layout = new QVBoxLayout(content);
    m_manual_edit_button = new QPushButton("Manual Support Editing", content);
    layout->addWidget(m_manual_edit_button);
    auto *finish = new QPushButton(QIcon(":/icons/apply.png"), "Apply", content);
    auto *cancel = new QPushButton(QIcon(":/icons/abort.png"), "Cancel", content);
    m_manual_edit_finish = rowOf({finish, cancel});
    layout->addWidget(m_manual_edit_finish);
    m_manual_edit_finish->hide();
    connect(m_manual_edit_button, &QPushButton::clicked, this, &MainWindow::startManualSupportEdit);
    connect(finish, &QPushButton::clicked, this, [this] { finishManualSupportEdit(true); });
    connect(cancel, &QPushButton::clicked, this, [this] { finishManualSupportEdit(false); });

    auto *generate_supports = new QPushButton("Generate support");
    generate_supports->setToolTip("Find new automatic support contacts and replace any edits to that set.");
    auto *remove_supports = new QPushButton("Remove");
    auto *reset_supports = new QPushButton("Reset defaults");
    m_auto_support_actions = new QWidget(content);
    auto *auto_actions = new QVBoxLayout(m_auto_support_actions);
    auto_actions->setContentsMargins(0, 0, 0, 0);
    auto_actions->addWidget(generate_supports);
    auto_actions->addWidget(rowOf({remove_supports, reset_supports}));
    layout->addWidget(m_auto_support_actions);
    m_continuous_support_update = new QCheckBox("Continuous update", m_auto_support_actions);
    m_continuous_support_update->setToolTip(
        "Update enabled supports as models and settings change. "
        "When unchecked, use Generate support or Slice to calculate supports.");
    m_continuous_support_update->setChecked(QSettings().value("supports/continuousUpdate", true).toBool());
    auto_actions->addWidget(m_continuous_support_update);
    connect(m_continuous_support_update, &QCheckBox::toggled, this, [this](bool enabled) {
        QSettings().setValue("supports/continuousUpdate", enabled);
        m_explicit_support_updates.clear();
        if (!m_live)
            return;
        if (enabled)
            scheduleLive();
        else {
            if (!m_slice_running)
                m_live->cancel();
            m_live_status->setText("Live supports: paused");
        }
    });

    const auto support_heading = [content](const QString &title) {
        auto *label = new QLabel(title, content);
        auto font = label->font();
        font.setBold(true);
        label->setFont(font);
        return label;
    };
    m_manual_support_list = new QWidget(content);
    auto *contacts = new QVBoxLayout(m_manual_support_list);
    contacts->setContentsMargins(0, 0, 0, 0);
    contacts->addWidget(support_heading("Manual contact points"));
    m_manual_supports = new QListWidget(m_manual_support_list);
    m_manual_supports->setSelectionMode(QAbstractItemView::ExtendedSelection);
    m_manual_supports->setContextMenuPolicy(Qt::CustomContextMenu);
    connect(m_manual_supports, &QListWidget::itemSelectionChanged,
            this, &MainWindow::loadManualSupportControls);
    connect(m_manual_supports, &QListWidget::customContextMenuRequested, this, [this](const QPoint &pos) {
        auto *hit = m_manual_supports->itemAt(pos);
        if (hit && !hit->isSelected()) {
            selectManualSupports({m_manual_supports->row(hit)});
        }
        QMenu menu(this);
        auto *remove = menu.addAction("Delete");
        remove->setEnabled(!m_manual_supports->selectedItems().isEmpty());
        if (menu.exec(m_manual_supports->viewport()->mapToGlobal(pos)) == remove)
            removeManualSupport();
    });
    contacts->addWidget(m_manual_supports);
    layout->addWidget(m_manual_support_list);
    m_manual_support_list->hide();

    m_manual_edit_tools = new QWidget(content);
    auto *tools = new SettingsFormLayout(m_manual_edit_tools);
    tools->setContentsMargins(0, 0, 0, 0);
    auto *hint = new QLabel("Drag to select contacts. Ctrl+click to add, Shift+click to delete. "
                            "Alt+click a contact to edit it, then Alt+click the model to move it.",
                            m_manual_edit_tools);
    hint->setWordWrap(true);
    tools->addRow(hint);
    m_manual_anchor_size = new QSpinBox(m_manual_edit_tools);
    m_manual_anchor_size->setRange(3, 16);
    m_manual_anchor_size->setValue(6);
    m_manual_anchor_size->setSuffix(" px");
    tools->addRow("Anchor display size", m_manual_anchor_size);
    connect(m_manual_anchor_size, &QSpinBox::valueChanged, this, &MainWindow::updateManualSupportMarkers);
    layout->addWidget(m_manual_edit_tools);
    m_manual_edit_tools->hide();

    m_support_forms.clear();
    auto *form = new SettingsFormLayout;
    layout->addLayout(form);
    m_support_forms.push_back(form);
    m_support_form = form;
    m_support_preset = new QComboBox;
    for (const QJsonValue &value : supportEnginePresets()) {
        const auto entry = value.toObject();
        m_builtin_support_presets.push_back(
            {entry.value("name").toString(), supportFromJson(entry.value("settings").toObject()),
             entry.value("archived_profile").toObject()});
    }
    refreshSupportPresetCombo();
    m_support_preset->setContextMenuPolicy(Qt::CustomContextMenu);
    m_support_enabled = new QCheckBox("Generate supports");
    m_support_auto = new QCheckBox("Automatic placement");
    m_support_distribution = new QComboBox;
    m_support_distribution->addItems({"uniform", "random"});
    m_support_seed = new QSpinBox;
    m_support_seed->setRange(0, 2147483647);
    m_support_seed->setValue(1);
    m_support_structure = new QComboBox;
    m_support_structure->addItems({"straight", "branch"});
    m_support_shape = new QComboBox;
    m_support_shape->addItems({"cylinder", "tapered", "square"});
    m_support_angle = spin(0.0, 90.0, 45.0, 3, 1.0);
    m_support_spacing = spin(0.1, 10.0, 3.0, 3, 0.1);
    m_support_min_spacing = spin(0.1, 10.0, 2.0, 3, 0.1);
    m_support_max_spacing = spin(0.1, 100.0, 6.0, 2, 0.1);
    m_support_density = spin(0.0, 10000.0, 6.25, 2, 1.0);
    m_support_auto_island = new QCheckBox;
    m_support_auto_island->setChecked(true);
    m_support_island_area = spin(0.0, 10000.0, 0.25, 3, 0.05);
    m_support_tip_shape = new QComboBox;
    m_support_tip_shape->addItems({"cone", "sphere"});
    m_support_tip = spin(0.05, 20.0, 0.5, 3, 0.1);
    m_support_trunk = spin(0.05, 30.0, 1.2, 3, 0.1);
    m_support_base = spin(0.05, 50.0, 4.5, 3, 0.1);
    m_support_tip_height = spin(0.01, 50.0, 1.5, 3, 0.1);
    m_support_tip_angle = spin(1.0, 89.0, 30.0, 1, 1.0);
    m_support_contact_offset = spin(0.0, 20.0, 0.15, 3, 0.1);
    m_support_min_wall = spin(0.0, 20.0, 0.4, 3, 0.1);
    m_support_base_height = spin(0.01, 50.0, 0.8, 3, 0.1);
    m_support_platform_thickness = spin(0.1, 10.0, 0.5, 3, 0.1);
    m_support_platform_outset = spin(0.0, 10.0, 3.0, 3, 0.1);
    m_support_penetration = spin(-1.0, 1.0, 0.15, 3, 0.1);
    m_support_min_height = spin(0.0, 500.0, 2.0, 3, 0.1);
    m_support_max_height = spin(0.01, 1000.0, 180.0, 3, 0.1);
    m_support_max_unsupported = spin(0.1, 500.0, 20.0, 2, 0.1);
    m_support_pillar_angle = spin(0.0, 60.0, 12.0, 1, 1.0);
    m_support_pillar_taper = spin(0.1, 1.0, 0.5, 3, 0.01);
    m_support_collision_clearance = spin(0.0, 20.0, 0.3, 3, 0.1);
    m_support_tree_enabled = new QCheckBox;
    m_support_tree_enabled->setChecked(true);
    m_support_branch_diameter = spin(0.05, 30.0, 0.8, 3, 0.1);
    m_support_branch_angle = spin(0.0, 90.0, 45.0, 3, 1.0);
    m_support_branch_max_length = spin(0.1, 500.0, 20.0, 2, 0.1);
    m_support_branch_merge_distance = spin(1.0, 20.0, 10.0, 3, 0.1);
    m_support_auto_trunk_scaling = new QCheckBox;
    m_support_auto_trunk_scaling->setChecked(true);
    m_support_branch_max_distance = spin(0.1, 500.0, 30.0, 2, 0.1);
    m_support_branch_max_children = new QSpinBox;
    m_support_branch_max_children->setRange(1, 20);
    m_support_branch_max_children->setValue(6);
    m_support_branch_max_trunk = spin(0.05, 50.0, 3.2, 3, 0.1);
    m_support_reinforcement = new QCheckBox;
    m_support_reinforcement->setChecked(true);
    m_support_reinforcement_pattern = new QComboBox;
    m_support_reinforcement_pattern->addItem("Flat  |-|", "horizontal");
    m_support_reinforcement_pattern->addItem("Diagonal  |/|", "diagonal");
    m_support_reinforcement_pattern->addItem("Cross  |X|", "cross");
    m_support_reinforcement_interval = spin(0.1, 500.0, 12.0, 3, 0.1);
    m_support_reinforcement_max_span = spin(0.1, 500.0, 15.0, 3, 0.1);
    m_support_reinforcement_thickness = spin(0.05, 20.0, 0.8, 3, 0.1);
    m_support_bracing_angle = spin(0.0, 90.0, 45.0, 3, 1.0);
    m_support_min_bracing_height = spin(0.1, 20.0, 3.0, 3, 0.1);
    m_support_base_type = new QComboBox;
    m_support_base_type->addItems({"individual_feet", "raft"});
    m_support_base_type->setCurrentText("raft");
    m_support_raft_shape = new QComboBox;
    m_support_raft_shape->addItem("Rectangle", "rectangle");
    m_support_raft_shape->addItem("Convex hull", "convex_hull");
    m_support_raft_shape->addItem("Min. area", "minimum_area");
    m_support_raft_shape->addItem("Project area", "project_area");
    m_support_raft_bevel = spin(0.0, 10.0, 0.4, 3, 0.1);
    m_support_peel_estimation = new QCheckBox;
    m_support_peel_estimation->setChecked(true);
    m_support_max_layer_area = spin(1.0, 100000.0, 2500.0, 1, 10.0);
    m_support_load_safety = spin(1.0, 10.0, 1.5, 2, 0.1);
    m_support_adaptive_density = new QCheckBox;
    m_support_adaptive_density->setChecked(true);
    m_support_adaptive_diameter = new QCheckBox;
    m_support_adaptive_diameter->setChecked(true);
    m_support_center_balance = new QCheckBox;
    m_support_center_balance->setChecked(true);
    m_support_detect_thin = new QCheckBox;
    m_support_detect_thin->setChecked(true);
    m_ws_only_ground = new QCheckBox;
    m_ws_only_ground->setToolTip("Restrict automatic supports to the build plate. Clear to allow bases on the model.");
    m_support_detect_suction = new QCheckBox;
    m_support_detect_suction->setChecked(true);
    m_support_detect_bridges = new QCheckBox;
    m_support_detect_bridges->setChecked(true);
    m_support_min_feature = spin(0.0, 20.0, 0.25, 3, 0.05);
    m_support_edge_reinforcement = new QCheckBox;
    m_support_edge_reinforcement->setChecked(true);
    m_support_avoid_visible = new QCheckBox;
    m_support_avoid_visible->setChecked(true);
    m_support_validate_printability = new QCheckBox;
    m_support_validate_printability->setChecked(true);
    m_support_segments = new QSpinBox;
    m_support_segments->setRange(6, 20);
    m_support_segments->setValue(12);
    m_ws_reinforce_radius = spin(0.0, 100.0, 2.3, 3, 0.1);
    m_ws_top_contact_width = spin(0.01, 20.0, 0.5, 3, 0.05);
    m_ws_top_ball_contact = new QCheckBox;
    m_ws_top_ball_diameter = spin(0.01, 20.0, 0.8, 3, 0.1);
    m_ws_top_tip_type = new QComboBox;
    m_ws_top_tip_type->addItem("Vertical", 0);
    m_ws_top_tip_type->addItem("Perpendicular to surface", 1);
    m_ws_bottom_distance = spin(-1.0, 1.0, 0.2, 3, 0.05);
    m_ws_bottom_top_width = spin(0.01, 20.0, 0.35, 3, 0.05);
    m_ws_bottom_contact_width = spin(0.01, 20.0, 0.6, 3, 0.05);
    m_ws_bottom_ball_contact = new QCheckBox;
    m_ws_bottom_ball_diameter = spin(0.01, 20.0, 1.0, 3, 0.1);
    m_ws_bottom_length = spin(0.01, 100.0, 3.0, 3, 0.1);
    m_ws_bottom_min_surface_angle = spin(0.0, 90.0, 60.0, 3, 1.0);
    m_ws_bottom_max_vertical_angle = spin(0.0, 90.0, 45.0, 3, 1.0);
    m_ws_small_pillar_height = spin(0.0, 100.0, 3.0, 3, 0.1);
    m_ws_small_pillar_width = spin(0.01, 20.0, 0.5, 3, 0.05);
    m_ws_remove_short = new QCheckBox;
    m_ws_remove_short->setChecked(true);
    m_ws_short_length = spin(0.0, 100.0, 1.0, 3, 0.1);
    m_ws_platform_connection = new QCheckBox;
    m_ws_platform_height = spin(0.0, 100.0, 0.8, 3, 0.1);
    m_ws_platform_radius = spin(0.01, 100.0, 7.0, 3, 0.1);
    m_ws_platform_slope = spin(30.0, 90.0, 60.0, 3, 1.0);
    m_ws_branch_bottom_width = spin(0.01, 30.0, 1.5, 3, 0.1);
    m_ws_base_enabled = new QCheckBox;
    m_ws_base_enabled->setChecked(true);
    m_ws_base_slope = spin(10.0, 90.0, 60.0, 3, 1.0);
    m_ws_base_perforation = new QCheckBox;
    m_ws_base_perforation->setChecked(true);
    m_ws_hole_radius = spin(0.1, 10.0, 2.0, 3, 0.1);
    m_ws_hole_interval = spin(0.1, 10.0, 0.2, 3, 0.1);
    m_ws_hole_edges = new QSpinBox;
    m_ws_hole_edges->setRange(6, 20);
    m_ws_hole_edges->setValue(6);
    m_ws_honeycomb = new QCheckBox("Honeycomb perforation");
    m_ws_honeycomb->setToolTip("Use equal spacing between the facing sides of six-sided raft holes.");
    m_ws_thin_wall_scale = spin(0.0, 10.0, 0.5, 3, 0.1);
    m_ws_thin_wall_min_distance = spin(0.0, 100.0, 0.1, 3, 0.1);
    m_ws_self_support_offset = spin(0.0, 100.0, 1.0, 3, 0.1);
    m_ws_lowest_surface_offset = spin(0.0, 100.0, 1.0, 3, 0.1);
    m_ws_min_line_length = spin(0.0, 100.0, 1.0, 3, 0.1);
    m_ws_min_lowest_surface = spin(0.0, 100000.0, 1.0, 3, 0.1);
    // Immediate small fixture feedback complements the debounced full-plate
    // production calculation; neither path slices/export a print job.
    m_support_preview = new SupportPreview(this);
    m_support_preview_controls = {
        m_support_preset, m_support_enabled, m_support_auto,
        m_support_angle, m_support_spacing, m_support_contact_offset,
        m_support_auto_island, m_support_min_spacing, m_ws_reinforce_radius,
        m_ws_only_ground, m_support_detect_suction, m_support_penetration, m_support_tip,
        m_ws_top_contact_width, m_ws_top_ball_contact, m_ws_top_ball_diameter,
        m_support_tip_height, m_ws_top_tip_type, m_ws_bottom_distance,
        m_ws_bottom_top_width, m_ws_bottom_contact_width,
        m_ws_bottom_ball_contact, m_ws_bottom_ball_diameter, m_ws_bottom_length,
        m_ws_bottom_min_surface_angle, m_ws_bottom_max_vertical_angle,
        m_ws_small_pillar_height, m_ws_small_pillar_width, m_ws_remove_short,
        m_ws_short_length, m_ws_platform_connection, m_ws_platform_height,
        m_ws_platform_radius, m_ws_platform_slope, m_support_segments,
        m_support_branch_max_children, m_support_branch_diameter,
        m_ws_branch_bottom_width, m_support_trunk, m_support_branch_max_trunk,
        m_support_branch_angle, m_support_branch_merge_distance,
        m_support_reinforcement, m_support_min_bracing_height,
        m_support_reinforcement_thickness, m_support_bracing_angle,
        m_support_reinforcement_interval, m_ws_base_enabled,
        m_support_platform_outset, m_support_platform_thickness,
        m_ws_base_slope, m_support_raft_shape, m_ws_base_perforation,
        m_ws_hole_radius, m_ws_hole_interval, m_ws_hole_edges, m_ws_honeycomb,
        m_support_collision_clearance, m_support_max_unsupported,
        m_support_pillar_taper, m_support_min_wall, m_ws_thin_wall_scale,
        m_ws_thin_wall_min_distance, m_ws_self_support_offset,
        m_ws_lowest_surface_offset, m_ws_min_line_length,
        m_support_island_area, m_ws_min_lowest_surface,
        m_support_auto_trunk_scaling, m_support_branch_max_distance,
        m_support_reinforcement_max_span,
    };
    // Photon Workshop exposes one script selector and five configuration
    // pages.  Keep the legacy controls alive for project compatibility, but do
    // not expose the experimental UI which never existed in Workshop.
    form->addRow("Support script", m_support_preset);
    auto *pages = new QTabWidget;
    m_support_parameter_tabs = pages;
    pages->setDocumentMode(true);
    pages->setUsesScrollButtons(true);
    auto tab_font = pages->tabBar()->font();
    tab_font.setBold(true);
    pages->tabBar()->setFont(tab_font);
    const auto page = [this, pages](const QString &name) {
        auto *widget = new QWidget;
        auto *page_form = new SettingsFormLayout(widget);
        page_form->setFieldGrowthPolicy(QFormLayout::AllNonFixedFieldsGrow);
        m_support_forms.push_back(page_form);
        pages->addTab(widget, name);
        return page_form;
    };

    const auto detail_row = [](QFormLayout *form, const QString &label, QWidget *field, const char *region) {
        form->addRow(label, field);
        field->setProperty("supportPreviewRegion", region);
    };

    auto *anchors = page("Anchors");
    detail_row(anchors, "Support angle (°)", m_support_angle, "anchors");
    detail_row(anchors, "Anchor distance (mm)", m_support_spacing, "anchors");
    detail_row(anchors, "Border offset (mm)", m_support_contact_offset, "border");
    detail_row(anchors, "Reinforce lowest points", m_support_auto_island, "anchors");
    detail_row(anchors, "Lowest anchor distance (mm)", m_support_min_spacing, "anchors");
    detail_row(anchors, "Reinforce radius (mm)", m_ws_reinforce_radius, "anchors");
    detail_row(anchors, "Only ground supports", m_ws_only_ground, "anchors");
    detail_row(anchors, "Support inside hollowed model", m_support_detect_suction, "anchors");

    auto *connection = page("Connection");
    connection->addRow(support_heading("Top model connection"));
    detail_row(connection, "Distance in model (mm)", m_support_penetration, "tip");
    detail_row(connection, "Top width (mm)", m_support_tip, "tip");
    detail_row(connection, "Contact width (mm)", m_ws_top_contact_width, "tip");
    detail_row(connection, "Ball contact", m_ws_top_ball_contact, "tip");
    detail_row(connection, "Ball diameter (mm)", m_ws_top_ball_diameter, "tip");
    detail_row(connection, "Top length (mm)", m_support_tip_height, "tip");
    detail_row(connection, "Tip type", m_ws_top_tip_type, "tip");
    connection->addRow(support_heading("Bottom model connection"));
    detail_row(connection, "Distance in model (mm)", m_ws_bottom_distance, "bottom");
    detail_row(connection, "Top width (mm)", m_ws_bottom_top_width, "bottom");
    detail_row(connection, "Contact width (mm)", m_ws_bottom_contact_width, "bottom");
    detail_row(connection, "Ball contact", m_ws_bottom_ball_contact, "bottom");
    detail_row(connection, "Ball diameter (mm)", m_ws_bottom_ball_diameter, "bottom");
    detail_row(connection, "Length (mm)", m_ws_bottom_length, "bottom");
    detail_row(connection, "Min angle to surface (°)", m_ws_bottom_min_surface_angle, "bottom");
    detail_row(connection, "Max angle to vertical (°)", m_ws_bottom_max_vertical_angle, "bottom");
    connection->addRow(support_heading("Filter supports"));
    detail_row(connection, "Max small pillar height (mm)", m_ws_small_pillar_height, "short");
    detail_row(connection, "Small pillar width (mm)", m_ws_small_pillar_width, "short");
    detail_row(connection, "Remove short supports", m_ws_remove_short, "short");
    detail_row(connection, "Short support length (mm)", m_ws_short_length, "short");
    connection->addRow(support_heading("Platform connection"));
    detail_row(connection, "Enable platform connection", m_ws_platform_connection, "foot");
    detail_row(connection, "Height (mm)", m_ws_platform_height, "foot");
    detail_row(connection, "Bottom diameter (mm)", m_ws_platform_radius, "foot");
    detail_row(connection, "Slope angle (°)", m_ws_platform_slope, "foot");

    auto *bar = page("Bar");
    detail_row(bar, "Polygon edge number", m_support_segments, "trunk");
    detail_row(bar, "Max. branch number", m_support_branch_max_children, "branch");
    detail_row(bar, "Branch top width (mm)", m_support_branch_diameter, "branch");
    detail_row(bar, "Branch bottom width (mm)", m_ws_branch_bottom_width, "branch");
    detail_row(bar, "Trunk top width (mm)", m_support_trunk, "trunk");
    detail_row(bar, "Trunk bottom width (mm)", m_support_branch_max_trunk, "trunk");
    detail_row(bar, "Branch min. angle (°)", m_support_branch_angle, "branch");
    detail_row(bar, "Branch max start height (mm)", m_support_branch_merge_distance, "branch");
    detail_row(bar, "Enable cross connection", m_support_reinforcement, "bracing");
    detail_row(bar, "Start height (mm)", m_support_min_bracing_height, "bracing");
    detail_row(bar, "Cross bar width (mm)", m_support_reinforcement_thickness, "bracing");
    detail_row(bar, "Cross bar angle (°)", m_support_bracing_angle, "bracing");
    detail_row(bar, "Interval height (mm)", m_support_reinforcement_interval, "bracing");

    auto *base = page("Base");
    detail_row(base, "Enable base plate", m_ws_base_enabled, "base");
    detail_row(base, "Plate offset (mm)", m_support_platform_outset, "base");
    detail_row(base, "Plate height (mm)", m_support_platform_thickness, "base_edge");
    detail_row(base, "Slot angle (°)", m_ws_base_slope, "base_edge");
    detail_row(base, "Plate type", m_support_raft_shape, "base");
    detail_row(base, "Enable perforation", m_ws_base_perforation, "hole");
    detail_row(base, "Hole radius (mm)", m_ws_hole_radius, "hole");
    detail_row(base, "Hole interval (mm)", m_ws_hole_interval, "hole_spacing");
    detail_row(base, "Hole edge number", m_ws_hole_edges, "hole");

    auto *advanced = page("Advance");
    detail_row(advanced, "Min. spacing from model (mm)", m_support_collision_clearance, "branch");
    detail_row(advanced, "Max. offset from contact (mm)", m_support_max_unsupported, "branch");
    detail_row(advanced, "Auto-reduction scale", m_support_pillar_taper, "trunk");
    detail_row(advanced, "Min. contact width (mm)", m_support_min_wall, "tip");
    advanced->addRow(support_heading("Thin-wall detection"));
    detail_row(advanced, "Scale of distance in thin-wall", m_ws_thin_wall_scale, "anchors");
    detail_row(advanced, "Min. distance in thin-wall (mm)", m_ws_thin_wall_min_distance, "anchors");
    m_simplified_support_heading = support_heading("Simplified support");
    advanced->addRow(m_simplified_support_heading);
    detail_row(advanced, "Self-support offset (mm)", m_ws_self_support_offset, "anchors");
    detail_row(advanced, "Lowest surface self-support offset (mm)", m_ws_lowest_surface_offset, "anchors");
    detail_row(advanced, "Min. support line length (mm)", m_ws_min_line_length, "anchors");
    detail_row(advanced, "Min. overhang area (mm²)", m_support_island_area, "anchors");
    detail_row(advanced, "Min. lowest surface (mm²)", m_ws_min_lowest_surface, "anchors");
    advanced->addRow(support_heading("Reinforce single support"));
    detail_row(advanced, "Reinforce single support", m_support_auto_trunk_scaling, "trunk");
    detail_row(advanced, "Reinforce support height (mm)", m_support_branch_max_distance, "trunk");
    detail_row(advanced, "Spacing from reinforce support (mm)", m_support_reinforcement_max_span, "trunk");
    advanced->addRow(m_ws_honeycomb);
    m_ws_honeycomb->setProperty("supportPreviewRegion", "hole");
    layout->addWidget(pages);
    layout->addStretch();

    connect(m_support_preset, &QComboBox::activated, this,
            [this](int index) { applySupportPreset(index); });
    connect(m_support_preset, &QComboBox::customContextMenuRequested, this,
            [this](const QPoint &position) {
                if (m_manual_edit)
                    return;
                QMenu menu(this);
                QAction *remove = menu.addAction("Delete current preset");
                const int custom_index = m_support_preset->currentIndex() - 1 - static_cast<int>(m_builtin_support_presets.size());
                remove->setEnabled(custom_index >= 0 &&
                                   custom_index <
                                       static_cast<int>(m_custom_support_presets.size()));
                if (menu.exec(m_support_preset->mapToGlobal(position)) == remove &&
                    remove->isEnabled())
                    deleteCurrentSupportPreset();
            });
    connect(generate_supports, &QPushButton::clicked, this, [this] {
        const auto targets = selectedModelEditTargets();
        if (targets.empty())
            return;
        recordHistory(false);
        QSet<quint64> requested;
        for (SceneObject *object : targets) {
            requested.insert(object->id);
            if (!object->supports.manual.empty()) {
                const auto placement = object->manualSupportTransform();
                for (auto &point : object->supports.manual) {
                    point.contact = placement.map(point.contact);
                    if (point.surface_normal)
                        point.surface_normal = placement.mapVector(*point.surface_normal).normalized();
                }
            }
            object->support_rotation_z = object->rotate.z();
            object->workshop_saved_supports = false;
            object->support_source_xy.reset();
            object->supports.enabled = true;
            object->supports.automatic = true;
            object->supports.automatic_contacts.reset();
            object->support_settings_revision = m_next_support_settings_revision++;
            syncLinkedCopies(*object);
        }
        loadSupportControls();
        invalidateSlice(false);
        scheduleLive(requested);
    });
    connect(remove_supports, &QPushButton::clicked, this, [this] {
        m_support_enabled->setChecked(false);
        for (SceneObject *object : selectedModelEditTargets()) {
            object->visual.support_vertices.clear();
            syncLinkedCopies(*object);
        }
        invalidateSlice();
        refreshView();
    });
    connect(reset_supports, &QPushButton::clicked, this, [this] {
        const int heavy = m_support_preset->findText("Heavy");
        if (heavy > 0)
            applySupportPreset(heavy);
    });
    for (QCheckBox *box : {m_support_enabled,
                           m_support_auto,
                           m_support_auto_island,
                           m_ws_top_ball_contact,
                           m_ws_bottom_ball_contact,
                           m_ws_remove_short,
                           m_ws_platform_connection,
                           m_ws_base_enabled,
                           m_ws_base_perforation,
                           m_ws_honeycomb,
                           m_support_tree_enabled,
                           m_support_auto_trunk_scaling,
                           m_support_reinforcement,
                           m_support_peel_estimation,
                           m_support_adaptive_density,
                           m_support_adaptive_diameter,
                           m_support_center_balance,
                           m_support_detect_thin,
                           m_ws_only_ground,
                           m_support_detect_suction,
                           m_support_detect_bridges,
                           m_support_edge_reinforcement,
                           m_support_avoid_visible,
                           m_support_validate_printability})
        connect(box, &QCheckBox::toggled, this, [this] {
            updateSupportControlVisibility();
            applySupportsLive();
        });
    connect(m_support_reinforcement, &QCheckBox::toggled, this,
            [this] { updateSupportControlVisibility(); });
    for (QComboBox *combo : {m_support_distribution, m_support_structure, m_support_shape,
                             m_support_tip_shape, m_support_reinforcement_pattern,
                             m_support_base_type, m_support_raft_shape,
                             m_ws_top_tip_type})
        connect(combo, &QComboBox::currentIndexChanged, this, [this] {
            updateSupportControlVisibility();
            applySupportsLive();
        });
    for (QDoubleSpinBox *value : {m_support_angle,
                                  m_support_spacing,
                                  m_support_min_spacing,
                                  m_support_max_spacing,
                                  m_support_density,
                                  m_support_island_area,
                                  m_support_tip,
                                  m_support_trunk,
                                  m_support_base,
                                  m_support_tip_height,
                                  m_support_tip_angle,
                                  m_support_contact_offset,
                                  m_support_min_wall,
                                  m_support_base_height,
                                  m_support_platform_thickness,
                                  m_support_platform_outset,
                                  m_support_penetration,
                                  m_support_min_height,
                                  m_support_max_height,
                                  m_support_max_unsupported,
                                  m_support_pillar_angle,
                                  m_support_pillar_taper,
                                  m_support_collision_clearance,
                                  m_support_branch_diameter,
                                  m_support_branch_angle,
                                  m_support_branch_max_length,
                                  m_support_branch_merge_distance,
                                  m_support_branch_max_distance,
                                  m_support_branch_max_trunk,
                                  m_support_reinforcement_interval,
                                  m_support_reinforcement_max_span,
                                  m_support_reinforcement_thickness,
                                  m_support_bracing_angle,
                                  m_support_min_bracing_height,
                                  m_support_raft_bevel,
                                  m_support_max_layer_area,
                                  m_support_load_safety,
                                  m_support_min_feature})
        connect(value, &QDoubleSpinBox::valueChanged, this,
                [this, value] {
                    if (value == m_support_spacing) {
                        const QSignalBlocker blocker(m_support_density);
                        const double distance = m_support_spacing->value();
                        m_support_density->setValue(
                            std::round((100.0 / (distance * distance)) * 100.0) / 100.0);
                    }
                    enforceSupportConstraints(value);
                    applySupportsLive();
                });
    for (QDoubleSpinBox *value : {m_ws_reinforce_radius,
                                  m_ws_top_contact_width,
                                  m_ws_top_ball_diameter,
                                  m_ws_bottom_distance,
                                  m_ws_bottom_top_width,
                                  m_ws_bottom_contact_width,
                                  m_ws_bottom_ball_diameter,
                                  m_ws_bottom_length,
                                  m_ws_bottom_min_surface_angle,
                                  m_ws_bottom_max_vertical_angle,
                                  m_ws_small_pillar_height,
                                  m_ws_small_pillar_width,
                                  m_ws_short_length,
                                  m_ws_platform_height,
                                  m_ws_platform_radius,
                                  m_ws_platform_slope,
                                  m_ws_branch_bottom_width,
                                  m_ws_base_slope,
                                  m_ws_hole_radius,
                                  m_ws_hole_interval,
                                  m_ws_thin_wall_scale,
                                  m_ws_thin_wall_min_distance,
                                  m_ws_self_support_offset,
                                  m_ws_lowest_surface_offset,
                                  m_ws_min_line_length,
                                  m_ws_min_lowest_surface})
        connect(value, &QDoubleSpinBox::valueChanged, this,
                [this, value] {
                    enforceSupportConstraints(value);
                    applySupportsLive();
                });
    connect(m_support_branch_max_children, &QSpinBox::valueChanged, this,
            [this] { applySupportsLive(); });
    connect(m_support_seed, &QSpinBox::valueChanged, this, [this] { applySupportsLive(); });
    connect(m_support_segments, &QSpinBox::valueChanged, this,
            [this] { applySupportsLive(); });
    connect(m_ws_hole_edges, &QSpinBox::valueChanged, this,
            [this] {
                updateSupportControlVisibility();
                applySupportsLive();
            });
    m_support_density->setToolTip("Target contacts per cm² of projected downward surface. Pitch = sqrt(100 / density) mm, limited by spacing. Mandatory islands are additional.");
    m_support_contact_offset->setToolTip("Minimum distance from the boundary of eligible downward surfaces. Internal STL triangle seams are ignored. Mandatory island contacts can override this inset.");
    m_support_detect_suction->setToolTip("Allow contacts on the inner shell produced by Hollow.");
    m_support_raft_shape->setToolTip("Minimum Area connects pads beneath the support roots. Project Area currently uses a convex envelope of the projection.");
    for (QWidget *field : {m_ws_self_support_offset, m_ws_lowest_surface_offset, m_ws_min_line_length, m_ws_min_lowest_surface})
        field->setToolTip("Saved with the support script. The original simplified-support filter is pending.");
    m_support_penetration->setToolTip("Signed tip depth, -1 to +1 mm. Positive overlaps the model; negative deliberately leaves a gap.");
    m_support_structure->setToolTip("Straight: one unbranched load-bearing shaft per contact. Branch: shared trunks and rounded tree nodes.");
    m_support_distribution->setToolTip("Uniform: regular physical lattice. Random: seeded jitter of the same density cells; repeated slices with the same seed are reproducible.");
    m_support_preset->setToolTip(
        "Select a profile or import a Photon Workshop .pwss support script.");
    m_support_max_unsupported->setToolTip("Caps the brace interval and inclined Straight root search. Not a mechanical buckling limit for a solitary trunk.");
    m_support_avoid_visible->setToolTip("Prefers horizontal undersides over sloped faces. This is a geometric preference, not visibility from the current camera.");
    m_support_adaptive_diameter->setToolTip("Adapts Straight dimensions and Branch trunk thickness to the geometric risk estimate. The preview shows a small unloaded fixture, not the complete model load.");
    enforceSupportConstraints();
    updateSupportControlVisibility();
    return settingsPage(content);
}

QWidget *MainWindow::buildPcbPanel() {
    auto *content = new QWidget;
    auto *layout = new QVBoxLayout(content);
    auto *form = new SettingsFormLayout;
    m_pcb_exposure = spin(0.01, 3600.0, 60.0, 2, 1.0);
    m_pcb_drill_mode = new QComboBox;
    m_pcb_drill_mode->addItems({"clear", "expose", "ignore"});
    m_pcb_drill_mode->setEnabled(false);
    m_pcb_drill_mode->setToolTip(
        "Deprecated: drill composition is kept for project compatibility; use polarity/invert.");
    m_pcb_invert = new QCheckBox("Invert inside artwork bounds");
    m_pcb_invert_margin = spin(0.0, 1000.0, 0.0);
    m_pcb_simplify = spin(0.0, 10.0, 0.012, 4, 0.002);
    form->addRow("Exposure (s)", m_pcb_exposure);
    form->addRow("Drill pixels (deprecated)", m_pcb_drill_mode);
    form->addRow("Polarity", m_pcb_invert);
    form->addRow("Invert margin (mm)", m_pcb_invert_margin);
    form->addRow("Contour simplify (mm)", m_pcb_simplify);
    layout->addLayout(form);
    m_pcb_status = new QLabel;
    m_pcb_status->setWordWrap(true);
    layout->addWidget(m_pcb_status);
    auto *note = new QLabel(
        "Move/Rotate/Mirror/Scale are in the common Transform tab. Exact LCD output appears "
        "as a 3D cross-section overlay after Slice; Run uses that prepared PWSZ.");
    note->setWordWrap(true);
    note->setStyleSheet("color: #8e9bad;");
    layout->addWidget(note);
    layout->addStretch();
    connect(m_pcb_exposure, &QDoubleSpinBox::valueChanged, this,
            [this] { applyPcbLive(); });
    connect(m_pcb_drill_mode, &QComboBox::currentIndexChanged, this,
            [this] { applyPcbLive(); });
    connect(m_pcb_invert, &QCheckBox::toggled, this, [this] { applyPcbLive(); });
    connect(m_pcb_invert_margin, &QDoubleSpinBox::valueChanged, this,
            [this] { applyPcbLive(); });
    connect(m_pcb_simplify, &QDoubleSpinBox::valueChanged, this,
            [this] { applyPcbLive(); });
    return settingsPage(content);
}

QWidget *MainWindow::buildPrintPanel() {
    auto *content = new QWidget;
    auto *layout = new QVBoxLayout(content);
    auto *zone = new QGroupBox("Printing zone");
    auto *zone_form = new SettingsFormLayout(zone);
    m_zone[0] = spin(1.0, 2000.0, M7_BUILD_X);
    m_zone[1] = spin(1.0, 2000.0, M7_BUILD_Y);
    m_zone[2] = spin(1.0, 2000.0, M7_BUILD_Z);
    for (int axis = 0; axis < 3; ++axis)
        zone_form->addRow(QString(QChar('X' + axis)) + " (mm)", m_zone[axis]);
    m_grid_snap = new QCheckBox("Enabled");
    m_grid_snap->setChecked(true);
    m_snap_step = spin(0.001, 1000.0, 1.0, 3, 0.1);
    m_snap_step->setSuffix(" mm");
    zone_form->addRow("Grid snap", m_grid_snap);
    zone_form->addRow("Snap step", m_snap_step);
    auto *lcd = new QLabel("Photon Mono M7 Pro · 13312 × 5120 px · 16.8 × 24.8 µm");
    lcd->setWordWrap(true);
    zone_form->addRow(lcd);
    layout->addWidget(zone);
    const auto section = [layout](const QString &title) {
        auto *box = new QGroupBox(title);
        layout->addWidget(box);
        return new SettingsFormLayout(box);
    };
    const auto number_field = [this](double min, double max, double value, const QString &suffix,
                                      double step = 0.1) {
        auto *field = spin(min, max, value, 3, step);
        field->setSuffix(suffix);
        connect(field, &QDoubleSpinBox::valueChanged, this, &MainWindow::printSettingsChanged);
        return field;
    };
    auto *profile = section("Print profile");
    m_release_film = new QComboBox;
    m_print_setting = new QComboBox;
    profile->addRow("Release film", m_release_film);
    profile->addRow("Print setting", m_print_setting);

    auto *normal = section("Normal layers");
    auto *bottom = section("Bottom layers");
    m_layer_height = spin(0.001, 1.0, 0.05, 3, 0.01);
    m_bottom_layers = new QSpinBox;
    m_bottom_layers->setRange(0, 10'000'000);
    m_layer_height->setSuffix(" mm");
    normal->addRow("Layer thickness", m_layer_height);
    bottom->addRow("Layer count", m_bottom_layers);
    m_exposure = number_field(0, 1000, 1.8, " s");
    m_bottom_exposure = number_field(0, 1000, 28.0, " s", 1.0);
    m_off_time = number_field(0, 1000, 0.5, " s");
    m_bottom_off_time = number_field(0, 1000, 30.0, " s");
    normal->addRow("Exposure", m_exposure);
    normal->addRow("Off time", m_off_time);
    bottom->addRow("Exposure", m_bottom_exposure);
    bottom->addRow("Off time", m_bottom_off_time);
    for (int group = 0; group < 2; ++group) {
        auto *form = group == 0 ? normal : bottom;
        m_wait_before_lift[group] = number_field(0, 1000, 0, " s");
        m_wait_after_lift[group] = number_field(0, 1000, 0, " s");
        form->addRow("Wait before lift", m_wait_before_lift[group]);
        form->addRow("Wait after lift", m_wait_after_lift[group]);
    }

    auto *motion = section("Print control");
    m_two_stage_motion = new QCheckBox("Two-stage motion");
    motion->addRow(m_two_stage_motion);
    m_transition_layers = new QSpinBox;
    m_transition_layers->setRange(0, 10'000'000);
    motion->addRow("Transition layers", m_transition_layers);
    auto *simple = new QWidget;
    auto *simple_form = new SettingsFormLayout(simple);
    simple_form->setContentsMargins(0, 0, 0, 0);
    m_lift_height = number_field(0, 100, 8, " mm");
    m_lift_speed = number_field(0.001, 1000, 6, " mm/s");
    m_retract_speed = number_field(0.001, 1000, 6, " mm/s");
    simple_form->addRow("Lift distance", m_lift_height);
    simple_form->addRow("Lift speed", m_lift_speed);
    simple_form->addRow("Retract speed", m_retract_speed);
    motion->addRow(simple);

    auto *staged = new QWidget;
    auto *staged_layout = new QVBoxLayout(staged);
    staged_layout->setContentsMargins(0, 0, 0, 0);
    const double heights[2][2]{{3, 4}, {5, 3}};
    const double speeds[2][2]{{3, 6}, {3, 3}};
    for (int group = 0; group < 2; ++group) {
        auto *box = new QGroupBox(group == 0 ? "Normal layers" : "Bottom layers");
        auto *form = new SettingsFormLayout(box);
        form->addRow(rowOf({new QLabel("Step 0"), new QLabel("Step 1")}));
        for (int step = 0; step < 2; ++step) {
            auto &fields = m_motion[group][step];
            fields.height = number_field(0, 99, heights[group][step], " mm");
            fields.lift = number_field(0, 99, speeds[group][step], " mm/s");
            fields.retract = number_field(0, 99, speeds[group][step], " mm/s");
            const auto step_label = QString("Step %1 ").arg(step);
            fields.height->setAccessibleName(step_label + "lift distance");
            fields.lift->setAccessibleName(step_label + "lift speed");
            fields.retract->setAccessibleName(step_label + "retract speed");
        }
        form->addRow("Lift distance", rowOf({m_motion[group][0].height, m_motion[group][1].height}));
        form->addRow("Lift speed", rowOf({m_motion[group][0].lift, m_motion[group][1].lift}));
        form->addRow("Retract speed", rowOf({m_motion[group][0].retract, m_motion[group][1].retract}));
        staged_layout->addWidget(box);
    }
    motion->addRow(staged);
    staged->hide();
    connect(m_two_stage_motion, &QCheckBox::toggled, this, [this, simple, staged](bool active) {
        simple->setVisible(!active);
        staged->setVisible(active);
        printSettingsChanged();
    });

    auto *image = section("Anti-aliasing");
    m_anti_alias = new QComboBox;
    for (int level = 1; level <= 4; ++level)
        m_anti_alias->addItem(QString::number(level), level);
    m_random_erode = new QCheckBox("Use random erode shell");
    image->addRow("Anti-alias level", m_anti_alias);
    image->addRow(m_random_erode);
    auto *shrinkage = section("Shrinkage compensation");
    for (int axis = 0; axis < 3; ++axis) {
        m_shrinkage[axis] = number_field(0.001, 999, 100, " %");
        shrinkage->addRow(QString(QChar('X' + axis)), m_shrinkage[axis]);
    }
    auto *note = new QLabel(
        "Any scene/settings change invalidates the prepared file. Run never slices implicitly.");
    note->setWordWrap(true);
    note->setStyleSheet("color: #8e9bad;");
    layout->addWidget(note);
    layout->addStretch();
    for (QDoubleSpinBox *value : m_zone)
        connect(value, &QDoubleSpinBox::valueChanged, this,
                [this] { printingZoneChanged(); });
    const auto update_snap = [this] {
        m_view->setGridSnapEnabled(m_grid_snap->isChecked());
        m_view->setGridSnapStep(m_snap_step->value());
        m_move[0]->setSingleStep(m_snap_step->value());
        m_move[1]->setSingleStep(m_snap_step->value());
        // Z offset is a model/platform clearance control, not an XY grid
        // operation. Keep wheel and arrow-key changes predictably at 1 mm.
        m_move[2]->setSingleStep(1.0);
        m_snap_step->setEnabled(m_grid_snap->isChecked());
    };
    connect(m_grid_snap, &QCheckBox::toggled, this,
            [update_snap](bool) { update_snap(); });
    connect(m_snap_step, &QDoubleSpinBox::valueChanged, this,
            [update_snap](double) { update_snap(); });
    connect(m_layer_height, &QDoubleSpinBox::valueChanged, this, &MainWindow::printSettingsChanged);
    for (auto *field : {m_bottom_layers, m_transition_layers})
        connect(field, &QSpinBox::valueChanged, this, &MainWindow::printSettingsChanged);
    connect(m_anti_alias, &QComboBox::currentIndexChanged, this, &MainWindow::printSettingsChanged);
    connect(m_random_erode, &QCheckBox::toggled, this, &MainWindow::printSettingsChanged);
    connect(m_release_film, &QComboBox::activated, this, [this] { applyFactoryPrintPreset(true); });
    connect(m_print_setting, &QComboBox::activated, this, [this] { applyFactoryPrintPreset(false); });
    return settingsPage(content);
}

QWidget *MainWindow::buildCloudPanel() {
    auto *content = new QWidget;
    auto *layout = new QVBoxLayout(content);
    layout->setContentsMargins(6, 9, 6, 9);
    auto *form = new SettingsFormLayout;
    m_cloud_config = new QLineEdit;
    m_cloud_config->setPlaceholderText("Anycubic global_config.ini");
    auto *browse = new QPushButton("Browse…");
    m_cloud_config->setAccessibleName("Account config");
    form->addRow(new QLabel("Account config:"));
    auto *account = rowOf({m_cloud_config, browse});
    account->layout()->setContentsMargins(12, 0, 0, 0);
    form->addRow(account);
    auto *login = new QPushButton("Log in to Anycubic…");
    form->addRow("OAuth account", login);
    m_cloud_connect_button = new QPushButton("Connect / detect printer");
    form->addRow("Cloud", m_cloud_connect_button);
    m_connection_status = new QLabel("Not checked");
    m_connection_status->setStyleSheet("font-weight: 600; color: #8e9bad;");
    form->addRow("Connection", m_connection_status);
    m_printer_selector = new QComboBox;
    m_printer_selector->addItem("No detected printers");
    m_printer_selector->setEnabled(false);
    form->addRow("Detected printer", m_printer_selector);
    m_printer_id = new QLineEdit;
    form->addRow("Printer ID", m_printer_id);
    m_printer_model = new QLabel("Not detected — generic capability profile");
    m_printer_model->setWordWrap(true);
    m_printer_model->setStyleSheet("color: #8e9bad;");
    form->addRow("Detected model", m_printer_model);
    layout->addLayout(form);

    auto *print_functions = new QGroupBox("Workshop print functions");
    auto *functions = new QVBoxLayout(print_functions);
    functions->setContentsMargins(6, 9, 6, 9);
    m_print_preheating = new QCheckBox("Preprint heating");
    m_print_automatic_feed = new QCheckBox("Automatic resin feed");
    m_print_stirring = new QCheckBox("Resin stirring");
    m_print_stirring_minutes = new QSpinBox;
    m_print_stirring_minutes->setRange(1, 60);
    m_print_stirring_minutes->setValue(3);
    m_print_stirring_minutes->setSuffix(" min");
    m_print_stirring_minutes->setEnabled(false);
    m_print_intelligent_release = new QCheckBox("Intelligent release");
    m_print_failure_detection = new QCheckBox("Failure detection");
    m_print_failure_detection->setChecked(true);
    m_print_light_off_compensation = new QCheckBox("Light-off compensation");
    m_print_light_off_compensation->setChecked(true);
    m_print_smart_speed = new QCheckBox("Smart speed");
    m_print_automatic_top_up = new QCheckBox("Automatic resin top-up");
    m_print_platform_offset = new QCheckBox("Platform offset");
    m_print_camera_timelapse = new QCheckBox("Camera timelapse");
    m_print_ai_detection = new QCheckBox("AI camera detection");

    const auto describe = [](QWidget *widget, const QString &description) {
        widget->setProperty("printFunctionDescription", description);
        widget->setToolTip(description);
        widget->setToolTipDuration(20000);
    };
    describe(m_print_preheating,
             "<qt><b>Preprint heating</b><br>Warms the resin before the first layer and "
             "lets printer firmware wait for its target temperature. Requires a printer "
             "with resin heating.<br><i>Workshop field: task_settings.resinHeat</i></qt>");
    describe(m_print_automatic_feed,
             "<qt><b>Automatic resin feed</b><br>Allows the printer's resin sensor and "
             "pump to add resin automatically when required. The feed tube and reservoir "
             "must be installed correctly.<br><i>Workshop field: "
             "task_settings.resinAutoLoad</i></qt>");
    const QString stirring_description =
        "<qt><b>Resin stirring</b><br>Requests a printer equipped with a stirring or "
        "circulation mechanism to prepare the resin for the selected number of minutes "
        "before printing. This is not a delay-only setting.<br><i>Workshop field: "
        "task_settings.stir_settings.stirTime</i></qt>";
    describe(m_print_stirring, stirring_description);
    describe(m_print_stirring_minutes, stirring_description);
    describe(m_print_intelligent_release,
             "<qt><b>Intelligent release</b><br>Lets supported firmware adapt the "
             "layer-separation/release phase instead of relying only on fixed motion from "
             "the sliced file. It can change release behaviour and cycle time.<br><i>Workshop "
             "field: task_settings.dynamicRelease</i></qt>");
    describe(m_print_failure_detection,
             "<qt><b>Failure detection</b><br>Enables the printer's supported sensors and "
             "firmware checks for print anomalies. A detected failure may be reported or "
             "pause the job; this cannot guarantee detection of every failure.<br><i>Workshop "
             "field: task_settings.failDetection</i></qt>");
    describe(m_print_light_off_compensation,
             "<qt><b>Light-off compensation</b><br>Enables the printer firmware's "
             "compensation for the non-exposure portion of the layer cycle. The exact timing "
             "algorithm is model/firmware controlled and is separate from the sliced exposure "
             "time.<br><i>Workshop field: task_settings.offLightCompensation</i></qt>");
    describe(m_print_smart_speed,
             "<qt><b>Smart speed</b><br>Allows supported printer firmware to choose or adapt "
             "motion speed for the current job. The algorithm and limits are model-specific."
             "<br><i>Workshop field: task_settings.smartSpeed</i></qt>");
    describe(m_print_automatic_top_up,
             "<qt><b>Automatic resin top-up</b><br>Allows equipped printer firmware to top "
             "up the vat through its resin-management hardware. This option is distinct from "
             "the low-resin automatic-feed request.<br><i>Workshop field: "
             "task_settings.autoTop</i></qt>");
    describe(m_print_platform_offset,
             "<qt><b>Platform offset compensation</b><br>Applies the supported printer's "
             "stored build-platform offset compensation during the job. The compensation "
             "algorithm is implemented by firmware, not by the slicer.<br><i>Workshop field: "
             "task_settings.platformOffsetComp</i></qt>");
    describe(m_print_camera_timelapse,
             "<qt><b>Camera timelapse</b><br>Requests timelapse capture on printers equipped "
             "with a supported camera. It has no effect without compatible camera hardware "
             "and firmware.<br><i>Workshop field: task_settings.camera_timelapse</i></qt>");
    describe(m_print_ai_detection,
             "<qt><b>AI camera detection</b><br>Enables camera-based print monitoring on "
             "printers that expose the corresponding AI detection service. It requires a "
             "compatible camera and firmware.<br><i>Workshop field: "
             "task_settings.ai_detect</i></qt>");

    functions->addWidget(m_print_preheating);
    functions->addWidget(m_print_automatic_feed);
    functions->addWidget(rowOf({m_print_stirring, m_print_stirring_minutes}));
    for (auto *option : {m_print_intelligent_release, m_print_failure_detection,
                         m_print_light_off_compensation, m_print_smart_speed,
                         m_print_automatic_top_up, m_print_platform_offset,
                         m_print_camera_timelapse, m_print_ai_detection})
        functions->addWidget(option);
    layout->addWidget(print_functions);
    layout->addWidget(new QLabel("Printer response"));
    m_printer_response = new QPlainTextEdit;
    m_printer_response->setReadOnly(true);
    m_printer_response->setPlaceholderText("Connect / detect printer to read the cloud response.");
    m_printer_response->setMaximumHeight(155);
    layout->addWidget(m_printer_response);
    m_cloud_file_label = new QLabel("Cloud file: not uploaded");
    m_cloud_file_label->setWordWrap(true);
    layout->addWidget(m_cloud_file_label);
    auto *warning = new QLabel(
        "Run/Pause/Resume and Abort control real hardware. Starting or aborting a print "
        "requires confirmation. PCB jobs "
        "still use firmware's normal print-start path and may home Z.");
    warning->setWordWrap(true);
    warning->setStyleSheet("color: #d27b68;");
    layout->addWidget(warning);
    auto *exposure = new QGroupBox("Built-in LCD service test");
    auto *exposure_form = new SettingsFormLayout(exposure);
    m_exposure_pattern = new QComboBox;
    m_exposure_pattern->addItem("Pattern 1", 1);
    m_exposure_pattern->addItem("Pattern 2", 2);
    m_exposure_pattern->addItem("Pattern 3", 4);
    m_exposure_duration = new QSpinBox;
    m_exposure_duration->setRange(1, 300);
    m_exposure_duration->setSuffix(" s");
    auto *start = new QPushButton("Run built-in LCD test…");
    auto *stop = new QPushButton("STOP LCD test");
    exposure_form->addRow("Pattern", m_exposure_pattern);
    exposure_form->addRow("Duration", m_exposure_duration);
    exposure_form->addRow(start);
    exposure_form->addRow(stop);
    layout->addWidget(exposure);
    layout->addStretch();
    connect(browse, &QPushButton::clicked, this, [this] { browseCloudConfig(); });
    connect(login, &QPushButton::clicked, this, [this] { loginToCloud(); });
    connect(m_cloud_connect_button, &QPushButton::clicked, this,
            [this] { connectToCloud(true); });
    connect(m_print_stirring, &QCheckBox::toggled, this, [this](bool enabled) {
        m_print_stirring_minutes->setEnabled(enabled && m_print_stirring->isEnabled());
    });
    connect(m_printer_id, &QLineEdit::editingFinished, this,
            [this] { updatePrinterPrintCapabilities(); });
    connect(m_printer_selector, &QComboBox::currentIndexChanged, this, [this](int index) {
        const QString printer_id = m_printer_selector->itemData(index).toString();
        if (printer_id.isEmpty())
            return;
        m_printer_id->setText(printer_id);
        updatePrinterPrintCapabilities();
        saveSettings();
    });
    connect(start, &QPushButton::clicked, this, [this] { startBuiltinExposure(); });
    connect(stop, &QPushButton::clicked, this, [this] { stopBuiltinExposure(); });
    return settingsPage(content);
}

void MainWindow::connectActions() {
    connect(m_object_list, &QListWidget::itemSelectionChanged, this,
            [this] { selectionFromList(); });
    connect(m_object_list, &QListWidget::currentItemChanged, this, [this](QListWidgetItem *item) {
        if (!m_loading_controls && !m_manual_edit && item && item->isSelected())
            updateSelectionOrder(item->data(Qt::UserRole).toULongLong());
    });
    connect(m_object_list, &QListWidget::customContextMenuRequested, this, &MainWindow::showPartsMenu);
    connect(m_object_list, &QListWidget::itemDoubleClicked, this,
            [this] { m_tabs->setCurrentWidget(m_transform_panel); });
    m_view->setSelectionHandler(
        [this](int index, Qt::KeyboardModifiers modifiers) {
            selectionFromView(index, modifiers);
        });
    m_view->setBoxSelectionHandler(
        [this](const std::vector<int> &indices, Qt::KeyboardModifiers modifiers) {
            selectionFromBox(indices, modifiers);
        });
    m_view->setTransformHandler([this](PrintView::GizmoMode mode, QVector3D direction, float amount,
                                      const QVector3D &pivot) {
        gizmoTransform(static_cast<int>(mode), direction, amount, pivot);
    });
    m_view->setTransformFinishedHandler([this] { transformGestureFinished(); });
}

void MainWindow::loadSettings() {
    QSettings settings;
    m_layout_spacing->setValue(settings.value("layout/spacing", 1.0).toDouble());
    m_layout_margin->setValue(settings.value("layout/margin", 1.0).toDouble());
    m_layout_rotation_step->setValue(settings.value("layout/rotationStep", 90).toInt());
    m_layout_order->setCurrentIndex(settings.value("layout/orderByHeight", false).toBool() ? 1 : 0);
    const int layout_start_position = m_layout_start_position->findData(
        settings.value("layout/corner", int(LayoutStartPosition::BottomLeft)).toInt());
    m_layout_start_position->setCurrentIndex(layout_start_position >= 0 ? layout_start_position :
                                             m_layout_start_position->findData(int(LayoutStartPosition::BottomLeft)));
    const QByteArray geometry = settings.value("window/geometry").toByteArray();
    const QByteArray state = settings.value("window/state").toByteArray();
    if (!geometry.isEmpty())
        restoreGeometry(geometry);
    // Layout v2 introduced the current right-side Settings dock.
    if (!state.isEmpty() && settings.value("window/layoutVersion", 0).toInt() >= 2)
        restoreState(state);
    m_zone[0]->setValue(settings.value("print/zoneX", M7_BUILD_X).toDouble());
    m_zone[1]->setValue(settings.value("print/zoneY", M7_BUILD_Y).toDouble());
    m_zone[2]->setValue(settings.value("print/zoneZ", M7_BUILD_Z).toDouble());
    m_grid_snap->setChecked(settings.value("view/gridSnap", true).toBool());
    m_uniform_scaling->setChecked(settings.value("view/uniformScaling", true).toBool());
    m_constrain_positive_z->setChecked(settings.value("view/constrainPositiveZ", true).toBool());
    m_snap_step->setValue(settings.value("view/snapStep", 1.0).toDouble());
    m_view->setGridSnapEnabled(m_grid_snap->isChecked());
    m_view->setGridSnapStep(m_snap_step->value());
    m_snap_step->setEnabled(m_grid_snap->isChecked());
    m_move[0]->setSingleStep(m_snap_step->value());
    m_move[1]->setSingleStep(m_snap_step->value());
    m_move[2]->setSingleStep(1.0);
    const auto opacity_setting = [&settings](const char *opacity_key,
                                             const char *legacy_transparency_key) {
        if (settings.contains(opacity_key))
            return std::clamp(settings.value(opacity_key).toInt(), 0, 100);
        // Migrate the previous inverted control without changing the user's
        // saved appearance: opacity = 100 - transparency.
        return 100 - std::clamp(settings.value(legacy_transparency_key, 78).toInt(),
                                0, 100);
    };
    m_support_opacity->setValue(
        opacity_setting("view/supportOpacity", "view/supportTransparency"));
    m_model_opacity->setValue(
        opacity_setting("view/modelOpacity", "view/modelTransparency"));
    using Presets = const char *(*)();
    if (const auto presets = reinterpret_cast<Presets>(
            supportEngineLibrary().resolve("anycubic_print_presets_json")))
        m_factory_print_presets = QJsonDocument::fromJson(QByteArray(presets())).array();
    auto print = QJsonDocument::fromJson(settings.value("print/settings").toByteArray()).object();
    if (print.isEmpty()) {
        print = {{"layer_height_mm", settings.value("print/layerHeight", 0.05).toDouble()},
                 {"bottom_layers", settings.value("print/bottomLayers", 5).toInt()},
                 {"bottom_exposure_s", settings.value("print/bottomExposure", 28.0).toDouble()},
                 {"exposure_s", settings.value("print/exposure", 1.8).toDouble()},
                 {"lift_height_mm", settings.value("print/liftHeight", 8.0).toDouble()},
                 {"lift_speed_mm_s", settings.value("print/liftSpeed", 6.0).toDouble()},
                 {"off_time_s", settings.value("print/offTime", 0.5).toDouble()}};
        if (!settings.contains("print/offTime")) {
            print["bottom_off_time_s"] = 30.0;
            print["transition_layers"] = 15;
        }
    }
    setPrintSettings(print);
    m_default_supports.enabled = settings.value("supports/enabled", false).toBool();
    m_default_supports.automatic = settings.value("supports/automatic", true).toBool();
    if (settings.value("supports/shapeVersion", 0).toInt() < 2)
        m_default_supports.shape = "branch";
    else
        m_default_supports.shape = settings.value("supports/shape", "branch").toString();
    m_default_supports.angle = settings.value("supports/angle", 45.0).toDouble();
    m_default_supports.spacing = settings.value("supports/spacing", 4.0).toDouble();
    const int support_config_version = settings.value("supports/configVersion", 0).toInt();
    const double stored_density = settings.value("supports/density", 6.25).toDouble();
    // V3 used percent; both earlier versions and V4 use contacts/cm².
    const double legacy_pitch = 6.0 - 3.5 * std::clamp(stored_density / 100.0, 0.0, 1.0);
    m_default_supports.density = support_config_version == 3
        ? (stored_density <= 0 ? 0 : 100.0 / (legacy_pitch * legacy_pitch)) : stored_density;
    m_default_supports.tip = settings.value("supports/tip", 0.5).toDouble();
    m_default_supports.trunk = settings.value("supports/trunk", 1.2).toDouble();
    m_default_supports.base = settings.value("supports/base", 4.5).toDouble();
    m_default_supports.tip_height = settings.value("supports/tipHeight", 1.5).toDouble();
    m_default_supports.base_height = settings.value("supports/baseHeight", 0.8).toDouble();
    m_default_supports.platform_thickness =
        settings.value("supports/platformThickness", 1.0).toDouble();
    m_default_supports.platform_outset =
        settings.value("supports/platformOutset", 3.0).toDouble();
    m_default_supports.penetration = settings.value("supports/penetration", 0.15).toDouble();
    m_default_supports.minimum_height = settings.value("supports/minHeight", 2.0).toDouble();
    m_default_supports.maximum_height = settings.value("supports/maxHeight", 180.0).toDouble();
    m_default_supports.branch_max_distance =
        settings.value("supports/branchMaxDistance", 30.0).toDouble();
    m_default_supports.branch_max_children =
        settings.value("supports/branchMaxChildren", 6).toInt();
    m_default_supports.branch_max_trunk =
        settings.value("supports/branchMaxTrunk", 3.2).toDouble();
    m_default_supports.reinforcement =
        settings.value("supports/reinforcement", true).toBool();
    m_default_supports.reinforcement_pattern =
        settings.value("supports/reinforcementPattern", "horizontal").toString();
    if (m_default_supports.reinforcement_pattern != "horizontal" &&
        m_default_supports.reinforcement_pattern != "diagonal" &&
        m_default_supports.reinforcement_pattern != "cross")
        m_default_supports.reinforcement_pattern = "horizontal";
    m_default_supports.reinforcement_interval =
        settings.value("supports/reinforcementInterval", 12.0).toDouble();
    m_default_supports.reinforcement_max_span =
        settings.value("supports/reinforcementMaxSpan", 15.0).toDouble();
    m_default_supports.reinforcement_thickness =
        settings.value("supports/reinforcementThickness", 0.8).toDouble();
    m_default_supports.segments = settings.value("supports/segments", 12).toInt();
    // V3 persists the complete support object. The individual keys above are
    // intentionally retained as a migration fallback for existing installs.
    const QJsonDocument default_support_document = QJsonDocument::fromJson(
        settings.value("supports/defaultV4", settings.value("supports/defaultV3")).toByteArray());
    if (default_support_document.isObject()) {
        m_default_supports = supportFromJson(default_support_document.object());
        // The application default may have been based on the old built-in
        // profile. Migrate only the dimensions of an unmodified profile.
        if (support_config_version < 8 && m_default_supports.workshop_enabled) {
            for (const auto &preset : m_builtin_support_presets) {
                auto previous = preset.archived_profile;
                if (support_config_version == 7) {
                    if (preset.settings.support_type != "medium")
                        continue;
                    previous = workshopSupportJson(preset.settings.workshop);
                    previous["shpTrunkBottWidth"] = 1.5;
                }
                if (sameWorkshopProfile(workshopSupportJson(m_default_supports.workshop), previous)) {
                    m_default_supports.workshop = preset.settings.workshop;
                    m_default_supports.support_type = preset.settings.support_type;
                    synchronizeNativeFromWorkshop(m_default_supports);
                    break;
                }
            }
        }
    } else {
        settings.beginGroup("supports");
        const QStringList keys = settings.childKeys();
        settings.endGroup();
        const bool legacy = std::any_of(keys.cbegin(), keys.cend(), [](const QString &key) {
            return key != "customPresets" && key != "continuousUpdate" &&
                   key != "defaultV4" && key != "defaultV3";
        });
        if (legacy) {
            // Early releases only saved individual keys, without a Workshop profile.
            m_default_supports.workshop_enabled = false;
        } else {
            for (const auto &preset : m_builtin_support_presets) {
                if (preset.name == "Heavy") {
                    m_default_supports = preset.settings;
                    break;
                }
            }
        }
    }
    m_default_supports.trunk =
        std::max(m_default_supports.tip, m_default_supports.trunk);
    m_default_supports.base =
        std::max(m_default_supports.trunk, m_default_supports.base);
    m_default_supports.branch_max_trunk =
        std::clamp(m_default_supports.branch_max_trunk, m_default_supports.trunk,
                   m_default_supports.base);
    m_default_supports.maximum_height =
        std::max(m_default_supports.minimum_height, m_default_supports.maximum_height);
    m_default_supports.platform_thickness =
        std::max(0.05, m_default_supports.platform_thickness);
    m_default_supports.platform_outset = std::max(0.0, m_default_supports.platform_outset);
    m_default_supports.reinforcement_interval =
        std::max(0.1, m_default_supports.reinforcement_interval);
    m_default_supports.reinforcement_max_span =
        std::max(0.1, m_default_supports.reinforcement_max_span);
    m_default_supports.reinforcement_thickness =
        std::max(0.05, m_default_supports.reinforcement_thickness);
    m_default_supports.density = std::max(0.0, m_default_supports.density);
    m_default_supports.branch_max_children =
        std::clamp(m_default_supports.branch_max_children, 1, 32);
    const QJsonDocument preset_document = QJsonDocument::fromJson(
        settings.value("supports/customPresets").toByteArray());
    for (const QJsonValue &entry : preset_document.array()) {
        const QJsonObject object = entry.toObject();
        const QString name = object.value("name").toString().trimmed();
        if (!name.isEmpty() && object.value("settings").isObject())
            m_custom_support_presets.push_back(
                {name, supportFromJson(object.value("settings").toObject())});
    }
    refreshSupportPresetCombo();
    m_default_pcb.exposure = settings.value("pcb/exposure", 60.0).toDouble();
    // The GUI selector is deprecated; keep deterministic KiCad drill subtraction.
    m_default_pcb.drill_mode = "clear";
    m_default_pcb.invert = settings.value("pcb/invert", false).toBool();
    m_default_pcb.auto_mirror = settings.value("pcb/autoMirror", true).toBool();
    m_default_pcb.invert_margin = settings.value("pcb/invertMargin", 0.0).toDouble();
    m_default_pcb.simplify = settings.value("pcb/simplify", 0.012).toDouble();
    const QString environment_config = qEnvironmentVariable("ANYCUBIC_CONFIG").trimmed();
    if (!environment_config.isEmpty())
        m_cloud_config->setText(environment_config);
    const QString configured = settings.value("cloud/configPath").toString();
    if (m_cloud_config->text().isEmpty() && !configured.isEmpty())
        m_cloud_config->setText(configured);
    if (m_cloud_config->text().isEmpty()) {
        for (const QString &candidate : {
                 QDir::current().filePath("global_config.ini"),
                 QDir(QCoreApplication::applicationDirPath()).absoluteFilePath(
                     "../../global_config.ini")}) {
            if (QFileInfo(candidate).isFile()) {
                m_cloud_config->setText(QFileInfo(candidate).absoluteFilePath());
                break;
            }
        }
    }
    m_printer_id->setText(settings.value("cloud/printerId").toString());
    m_selected_printer_model_id = m_printer_id->text().trimmed();
    m_selected_printer_model = settings.value("cloud/printerModel").toString();
    m_print_preheating->setChecked(
        settings.value("cloud/printPreheating", false).toBool());
    m_print_automatic_feed->setChecked(
        settings.value("cloud/printAutomaticFeed", false).toBool());
    m_print_stirring->setChecked(
        settings.value("cloud/printStirring", false).toBool());
    m_print_stirring_minutes->setValue(
        settings.value("cloud/printStirringMinutes", 3).toInt());
    m_print_stirring_minutes->setEnabled(m_print_stirring->isChecked());
    m_print_intelligent_release->setChecked(
        settings.value("cloud/printIntelligentRelease", false).toBool());
    m_print_failure_detection->setChecked(
        settings.value("cloud/printFailureDetection", true).toBool());
    m_print_light_off_compensation->setChecked(
        settings.value("cloud/printLightOffCompensation", true).toBool());
    m_print_smart_speed->setChecked(
        settings.value("cloud/printSmartSpeed", false).toBool());
    m_print_automatic_top_up->setChecked(
        settings.value("cloud/printAutomaticTopUp", false).toBool());
    m_print_platform_offset->setChecked(
        settings.value("cloud/printPlatformOffset", false).toBool());
    m_print_camera_timelapse->setChecked(
        settings.value("cloud/printCameraTimelapse", false).toBool());
    m_print_ai_detection->setChecked(
        settings.value("cloud/printAiDetection", false).toBool());
    m_exposure_pattern->setCurrentIndex(settings.value("cloud/exposurePattern", 0).toInt());
    m_exposure_duration->setValue(settings.value("cloud/exposureDuration", 5).toInt());
    updatePrinterPrintCapabilities();
}

void MainWindow::saveSettings() const {
    QSettings settings;
    settings.setValue("layout/spacing", m_layout_spacing->value());
    settings.setValue("layout/margin", m_layout_margin->value());
    settings.setValue("layout/rotationStep", m_layout_rotation_step->value());
    settings.setValue("layout/orderByHeight", m_layout_order->currentIndex() == 1);
    settings.setValue("layout/corner", m_layout_start_position->currentData());
    settings.setValue("window/geometry", saveGeometry());
    settings.setValue("window/state", saveState());
    settings.setValue("window/layoutVersion", 2);
    settings.setValue("print/zoneX", m_zone[0]->value());
    settings.setValue("print/zoneY", m_zone[1]->value());
    settings.setValue("print/zoneZ", m_zone[2]->value());
    settings.setValue("view/gridSnap", m_grid_snap->isChecked());
    settings.setValue("view/uniformScaling", m_uniform_scaling->isChecked());
    settings.setValue("view/constrainPositiveZ", m_constrain_positive_z->isChecked());
    settings.setValue("view/snapStep", m_snap_step->value());
    settings.setValue("view/supportOpacity", m_support_opacity->value());
    settings.setValue("view/modelOpacity", m_model_opacity->value());
    settings.setValue("print/layerHeight", m_layer_height->value());
    settings.setValue("print/bottomLayers", m_bottom_layers->value());
    settings.setValue("print/bottomExposure", m_bottom_exposure->value());
    settings.setValue("print/exposure", m_exposure->value());
    settings.setValue("print/liftHeight", m_lift_height->value());
    settings.setValue("print/liftSpeed", m_lift_speed->value());
    settings.setValue("print/offTime", m_off_time->value());
    settings.setValue("print/settings", QJsonDocument(printSettingsJson()).toJson(QJsonDocument::Compact));
    settings.setValue("supports/enabled", m_default_supports.enabled);
    settings.setValue("supports/configVersion", 8);
    settings.setValue(
        "supports/defaultV4",
        QJsonDocument(supportJson(m_default_supports)).toJson(QJsonDocument::Compact));
    settings.setValue("supports/automatic", m_default_supports.automatic);
    settings.setValue("supports/shape", m_default_supports.shape);
    settings.setValue("supports/shapeVersion", 2);
    settings.setValue("supports/angle", m_default_supports.angle);
    settings.setValue("supports/spacing", m_default_supports.spacing);
    settings.setValue("supports/density", m_default_supports.density);
    settings.setValue("supports/tip", m_default_supports.tip);
    settings.setValue("supports/trunk", m_default_supports.trunk);
    settings.setValue("supports/base", m_default_supports.base);
    settings.setValue("supports/tipHeight", m_default_supports.tip_height);
    settings.setValue("supports/baseHeight", m_default_supports.base_height);
    settings.setValue("supports/platformThickness",
                      m_default_supports.platform_thickness);
    settings.setValue("supports/platformOutset", m_default_supports.platform_outset);
    settings.setValue("supports/penetration", m_default_supports.penetration);
    settings.setValue("supports/minHeight", m_default_supports.minimum_height);
    settings.setValue("supports/maxHeight", m_default_supports.maximum_height);
    settings.setValue("supports/branchMaxDistance",
                      m_default_supports.branch_max_distance);
    settings.setValue("supports/branchMaxChildren",
                      m_default_supports.branch_max_children);
    settings.setValue("supports/branchMaxTrunk", m_default_supports.branch_max_trunk);
    settings.setValue("supports/reinforcement", m_default_supports.reinforcement);
    settings.setValue("supports/reinforcementPattern",
                      m_default_supports.reinforcement_pattern);
    settings.setValue("supports/reinforcementInterval",
                      m_default_supports.reinforcement_interval);
    settings.setValue("supports/reinforcementMaxSpan",
                      m_default_supports.reinforcement_max_span);
    settings.setValue("supports/reinforcementThickness",
                      m_default_supports.reinforcement_thickness);
    settings.setValue("supports/segments", m_default_supports.segments);
    QJsonArray custom_presets;
    for (const NamedSupportPreset &preset : m_custom_support_presets)
        custom_presets.append(
            QJsonObject{{"name", preset.name}, {"settings", supportJson(preset.settings)}});
    settings.setValue("supports/customPresets",
                      QJsonDocument(custom_presets).toJson(QJsonDocument::Compact));
    settings.setValue("pcb/exposure", m_default_pcb.exposure);
    settings.setValue("pcb/drillMode", m_default_pcb.drill_mode);
    settings.setValue("pcb/invert", m_default_pcb.invert);
    settings.setValue("pcb/autoMirror", m_default_pcb.auto_mirror);
    settings.setValue("pcb/invertMargin", m_default_pcb.invert_margin);
    settings.setValue("pcb/simplify", m_default_pcb.simplify);
    settings.setValue("cloud/configPath", m_cloud_config->text().trimmed());
    settings.setValue("cloud/printerId", m_printer_id->text().trimmed());
    settings.setValue("cloud/printerModel",
                      m_printer_id->text().trimmed() == m_selected_printer_model_id
                          ? m_selected_printer_model
                          : QString());
    settings.setValue("cloud/printPreheating", m_print_preheating->isChecked());
    settings.setValue("cloud/printAutomaticFeed", m_print_automatic_feed->isChecked());
    settings.setValue("cloud/printStirring", m_print_stirring->isChecked());
    settings.setValue("cloud/printStirringMinutes", m_print_stirring_minutes->value());
    settings.setValue("cloud/printIntelligentRelease",
                      m_print_intelligent_release->isChecked());
    settings.setValue("cloud/printFailureDetection",
                      m_print_failure_detection->isChecked());
    settings.setValue("cloud/printLightOffCompensation",
                      m_print_light_off_compensation->isChecked());
    settings.setValue("cloud/printSmartSpeed", m_print_smart_speed->isChecked());
    settings.setValue("cloud/printAutomaticTopUp", m_print_automatic_top_up->isChecked());
    settings.setValue("cloud/printPlatformOffset", m_print_platform_offset->isChecked());
    settings.setValue("cloud/printCameraTimelapse",
                      m_print_camera_timelapse->isChecked());
    settings.setValue("cloud/printAiDetection", m_print_ai_detection->isChecked());
    settings.setValue("cloud/exposurePattern", m_exposure_pattern->currentIndex());
    settings.setValue("cloud/exposureDuration", m_exposure_duration->value());
    settings.sync();
}

void MainWindow::closeEvent(QCloseEvent *event) {
    if (m_manual_edit)
        finishManualSupportEdit(false);
    cancelSlice();
    saveSettings();
    QMainWindow::closeEvent(event);
}

void MainWindow::dragEnterEvent(QDragEnterEvent *event) {
    if (m_manual_edit || !event->mimeData()->hasUrls())
        return;
    for (const QUrl &url : event->mimeData()->urls()) {
        const QString path = url.toLocalFile();
        if (supportedModel(path) || supportedArtwork(path) ||
            QFileInfo(path).suffix().compare("pwscene", Qt::CaseInsensitive) == 0 ||
            QFileInfo(path).suffix().compare("pwss", Qt::CaseInsensitive) == 0 ||
            QFileInfo(path).suffix().compare("acv", Qt::CaseInsensitive) == 0 ||
            QFileInfo(path).suffix().compare("pwsz", Qt::CaseInsensitive) == 0) {
            event->acceptProposedAction();
            return;
        }
    }
}

void MainWindow::dropEvent(QDropEvent *event) {
    if (m_manual_edit)
        return;
    QStringList paths;
    for (const QUrl &url : event->mimeData()->urls())
        if (url.isLocalFile())
            paths.append(url.toLocalFile());
    importPaths(paths);
    event->acceptProposedAction();
}

void MainWindow::keyPressEvent(QKeyEvent *event) {
    if (event->key() == Qt::Key_Delete) {
        if (m_manual_edit)
            removeManualSupport();
        else
            deleteSelection();
        event->accept();
        return;
    }
    QMainWindow::keyPressEvent(event);
}

bool MainWindow::eventFilter(QObject *watched, QEvent *event) {
    if ((event->type() == QEvent::ShortcutOverride || event->type() == QEvent::KeyPress)
        && QApplication::activeWindow() == this) {
        auto *key = static_cast<QKeyEvent *>(event);
        const auto *focus = QApplication::focusWidget();
        const auto *line_edit = qobject_cast<const QLineEdit *>(focus);
        if (m_manual_edit && key->key() == Qt::Key_Escape) {
            if (event->type() == QEvent::KeyPress && !key->isAutoRepeat())
                selectManualSupports({});
            key->accept();
            return true;
        }
        const auto shortcut = QKeySequence(key->keyCombination());
        const bool undo_shortcut = shortcut == m_undo_action->shortcut();
        if (undo_shortcut || shortcut == m_redo_action->shortcut()) {
            // Handle history before Qt dispatches a shortcut to the menu or focused editor.
            if (event->type() == QEvent::ShortcutOverride) {
                key->accept();
                return true;
            }
            if (line_edit && m_object_list->isAncestorOf(line_edit))
                return QMainWindow::eventFilter(watched, event);
            if (m_manual_edit) {
                key->accept();
                return true;
            }
            if (!undo_shortcut)
                redo();
            else if (m_undo_history.empty() && m_slice_overlay_active)
                exitSliceOverlay();
            else
                undo();
            key->accept();
            return true;
        }
        const auto *combo = qobject_cast<const QComboBox *>(focus);
        const bool input_focused = line_edit ||
                                   qobject_cast<const QPlainTextEdit *>(focus) ||
                                   qobject_cast<const QTextEdit *>(focus) ||
                                   qobject_cast<const QAbstractSpinBox *>(focus) ||
                                   (combo && combo->isEditable());
        if (!input_focused) {
            if (key->key() == Qt::Key_F2 && key->modifiers() == Qt::NoModifier) {
                if (!m_manual_edit && event->type() == QEvent::KeyPress && !key->isAutoRepeat())
                    renameSelectedPart();
                event->accept();
                return true;
            }
            const bool copy = key->matches(QKeySequence::Copy);
            const bool cut = key->matches(QKeySequence::Cut);
            const bool paste = key->matches(QKeySequence::Paste);
            if (copy || cut || paste) {
                if (!m_manual_edit && event->type() == QEvent::KeyPress && !key->isAutoRepeat()) {
                    if (paste)
                        pasteObjects(m_view->mapFromGlobal(QCursor::pos()));
                    else
                        copySelectedObjects(cut);
                }
                event->accept();
                return true;
            }
        }
        if (!input_focused && key->matches(QKeySequence::SelectAll)) {
            if (event->type() == QEvent::KeyPress) {
                if (m_manual_edit) {
                    m_manual_supports->selectAll();
                } else {
                    for (auto &object : m_objects)
                        object->selected = object->visible && object->editable;
                    refreshObjectList();
                    refreshView(false);
                    refreshPropertyPanels(focus != m_object_list);
                    updateActions();
                }
            }
            event->accept();
            return true;
        }
    }
    if (event->type() == QEvent::Wheel) {
        auto *wheel = static_cast<QWheelEvent *>(event);
        QWidget *editor = qobject_cast<QWidget *>(watched);
        while (editor && !qobject_cast<QAbstractSpinBox *>(editor) &&
               !qobject_cast<QComboBox *>(editor))
            editor = editor->parentWidget();
        QWidget *focused = QApplication::focusWidget();
        if (editor && !(focused == editor || (focused && editor->isAncestorOf(focused)))) {
            // Qt's WheelFocus used to focus the widget before its wheelEvent.
            // StrongFocus prevents that; forward scrolling to the viewport.
            for (QWidget *parent = editor->parentWidget(); parent; parent = parent->parentWidget()) {
                if (auto *scroll = qobject_cast<QScrollArea *>(parent)) {
                    const QPointF pos = scroll->viewport()->mapFromGlobal(wheel->globalPosition().toPoint());
                    QWheelEvent forwarded(pos, wheel->globalPosition(), wheel->pixelDelta(),
                        wheel->angleDelta(), wheel->buttons(), wheel->modifiers(),
                        wheel->phase(), wheel->inverted());
                    QApplication::sendEvent(scroll->viewport(), &forwarded);
                    break;
                }
            }
            return true;
        }
        if (auto *spinbox = qobject_cast<QAbstractSpinBox *>(editor);
            spinbox && spinbox->isEnabled() && !spinbox->isReadOnly() &&
            wheel->modifiers() == Qt::ShiftModifier &&
            (!wheel->angleDelta().isNull() || !wheel->pixelDelta().isNull())) {
            scrollSpinBoxPrecisely(*spinbox, *wheel);
            event->accept();
            return true;
        }
    }
    if (event->type() == QEvent::KeyPress && QApplication::activeWindow() == this) {
        const auto *line_edit = qobject_cast<const QLineEdit *>(QApplication::focusWidget());
        if (line_edit && m_object_list->isAncestorOf(line_edit))
            return QMainWindow::eventFilter(watched, event);
        auto *key = static_cast<QKeyEvent *>(event);
        if (m_zoom_box_action->isChecked() && key->key() == Qt::Key_Escape) {
            m_zoom_box_action->setChecked(false);
            return true;
        }
        if (m_punch_mode->isChecked() && key->key() == Qt::Key_Escape) {
            m_punch_mode->setChecked(false);
            return true;
        }
        if (m_slice_overlay_active && key->key() == Qt::Key_Escape) {
            exitSliceOverlay();
            return true;
        }
    }
    return QMainWindow::eventFilter(watched, event);
}

void MainWindow::importDialog() {
    importPaths(QFileDialog::getOpenFileNames(
        this, "Import", QString(),
        "Supported (*.stl *.3mf *.step *.stp *.iges *.igs *.gbr *.ger *.pho *.gtl *.gbl "
        "*.gts *.gbs *.gto *.gbo *.gm1 *.gko *.drl *.xln *.exc *.svg *.pwsz *.pwscene *.pwss);;All files (*)"));
}

void MainWindow::saveProject(bool choose_path) {
    if (m_busy_depth > 0 || m_slice_running)
        return;
    QString path = m_project_save_path;
    if (choose_path || path.isEmpty()) {
        if (path.isEmpty()) {
            const auto model = std::find_if(m_objects.begin(), m_objects.end(),
                                            [](const auto &object) { return object->isModel(); });
            if (model == m_objects.end())
                return;
            const QFileInfo source((*model)->path);
            path = source.absoluteDir().filePath(source.completeBaseName() + ".pwscene");
        }
        path = QFileDialog::getSaveFileName(this, "Save project", path,
                                            "Photon Workshop project (*.pwscene)");
        if (path.isEmpty())
            return;
        if (!path.endsWith(".pwscene", Qt::CaseInsensitive))
            path += ".pwscene";
    }
    QString error;
    if (!writeWorkshopProject(QFileInfo(path).absoluteFilePath(), error)) {
        QMessageBox::warning(this, "Save project", error);
        return;
    }
    m_project_save_path = QFileInfo(path).absoluteFilePath();
    statusBar()->showMessage("Saved project " + QFileInfo(path).fileName(), 5000);
}

bool MainWindow::writeWorkshopProject(const QString &output, QString &error) {
    const QFileInfo destination(output);
    QTemporaryDir stage(destination.absoluteDir().filePath(".anycubic-save-XXXXXX"));
    if (!stage.isValid()) {
        error = stage.errorString();
        return false;
    }
    auto project = QJsonDocument::fromJson(projectJson()).object();
    QJsonArray names;
    QJsonObject geometry_partitions;
    for (const auto &object : m_objects) {
        if (!object->editable)
            continue;
        const auto face_count = object->visual.model_vertices.size() / 18;
        if (object->cavity_first > 0 && object->cavity_first < face_count)
            geometry_partitions.insert(QString::number(names.size()),
                                       QJsonArray{object->cavity_first, object->lattice_first});
        names.append(object->display_name);
    }
    project.insert("names", names);
    const auto patterns = linearPatternsJson();
    if (!patterns.isEmpty())
        project.insert("linear_patterns", patterns);
    if (!geometry_partitions.isEmpty())
        project.insert("geometry_partitions", geometry_partitions);
    const QString request = stage.filePath("project.json");
    {
        QFile file(request);
        const auto data = QJsonDocument(project).toJson(QJsonDocument::Compact);
        if (!file.open(QIODevice::WriteOnly) || file.write(data) != data.size() || !file.flush()) {
            error = file.errorString();
            return false;
        }
    }

    // The source nodes are still used by slicing, support generation and Undo
    // after Save replaces the original archive. Keep their original bytes.
    const QString replaced_source = destination.canonicalFilePath();
    const auto references_output = [&](const SceneObject &object) {
        return object.workshop_node && !replaced_source.isEmpty() &&
               QFileInfo(object.sourcePath()).canonicalFilePath() == replaced_source;
    };
    const auto source_references = [&] {
        std::vector<SceneObject *> references;
        for (auto &object : m_objects)
            if (references_output(*object))
                references.push_back(object.get());
        for (auto &object : m_object_clipboard)
            if (references_output(object))
                references.push_back(&object);
        for (auto *history : {&m_undo_history, &m_redo_history})
            for (auto &snapshot : *history)
                for (auto &object : snapshot.objects)
                    if (references_output(object))
                        references.push_back(&object);
        return references;
    };

    std::unique_ptr<QTemporaryDir> backup;
    QString backup_path;
    if (!source_references().empty()) {
        backup = std::make_unique<QTemporaryDir>();
        backup_path = backup->filePath(destination.fileName());
        if (!backup->isValid() || !QFile::copy(replaced_source, backup_path)) {
            error = "Could not preserve the source geometry for the open project.";
            return false;
        }
    }

    const auto staged = stage.filePath("project.pwscene");
    const auto saved = runRust({"workshop-scene-save", request, staged},
                               "Saving " + destination.fileName(), 60 * 60 * 1000);
    if (!saved.ok) {
        error = saved.output;
        return false;
    }
    const auto references = backup ? source_references() : std::vector<SceneObject *>{};
    std::error_code rename_error;
    std::filesystem::rename(QFile::encodeName(staged).constData(),
                            QFile::encodeName(output).constData(), rename_error);
    if (rename_error) {
        error = QString::fromStdString(rename_error.message());
        return false;
    }
    if (backup) {
        const QFileInfo preserved(backup_path);
        for (auto *object : references) {
            object->workshop_source_backup = backup_path;
            object->visual_source_bytes = preserved.size();
            object->visual_source_modified = preserved.lastModified().toMSecsSinceEpoch();
        }
        m_workshop_source_backups.push_back(std::move(backup));
    }
    QStringList warnings;
    const QString warning_prefix = "PWSCENE warning: ";
    for (const auto &line : saved.output.split('\n'))
        if (line.startsWith(warning_prefix))
            warnings.append(line.mid(warning_prefix.size()));
    if (!warnings.isEmpty() && !m_non_interactive)
        QMessageBox::information(this, "PWSCENE support compatibility", warnings.join('\n'));
    return true;
}

void MainWindow::importPaths(const QStringList &paths) {
    if (m_manual_edit)
        return;
    if (m_busy_depth > 0) {
        appendLog("Import ignored while another operation is running.");
        return;
    }
    std::optional<EditorSnapshot> before;
    if (m_history_enabled && !m_restoring_history)
        before = captureSnapshot();
    QStringList imported;
    for (const QString &path : paths) {
        if (QFileInfo(path).suffix().compare("pwss", Qt::CaseInsensitive) == 0) {
            QString error;
            if (importSupportScript(path, error))
                ++m_imported_sources;
            else if (!error.isEmpty()) {
                if (m_non_interactive)
                    appendLog(error);
                else
                    QMessageBox::warning(this, "Import support script", error);
            }
            continue;
        }
        if (importPath(path))
            imported.append(QDir::cleanPath(QFileInfo(path).absoluteFilePath()));
    }
    if (imported.isEmpty())
        return;
    m_imported_sources += imported.size();
    QSettings settings;
    auto recent = settings.value(recent_imports_key).toStringList();
    for (const QString &path : imported) {
        recent.removeAll(path);
        recent.prepend(path);
    }
    settings.setValue(recent_imports_key, recent.mid(0, recent_imports_limit));
    if (before)
        pushHistory(std::move(*before));
    constrainPlateZ();
    for (auto &object : m_objects)
        object->selected = false;
    m_objects.back()->selected = true;
    refreshObjectList();
    refreshView();
    m_view->resetCamera();
    refreshPropertyPanels();
    if (std::count_if(m_objects.begin(), m_objects.end(), [](const auto &object) {
            return object->visible && object->isArtwork();
        }) > 1)
        rebuildArtworkPreviews();
    invalidateSlice();
    // A standalone ACV or the most recently imported PWSZ is already a sliced
    // inspection scene. PWSZ remains the explicit Run target even when
    // editable models are also present and not yet sliced.
    const SceneObject &last = *m_objects.back();
    const SceneObject *inspection = nullptr;
    if (!m_imported_pwsz_path.isEmpty()) {
        const auto imported = std::find_if(
            m_objects.rbegin(), m_objects.rend(), [this](const auto &object) {
                return object->visible && object->type == SceneObjectType::PrintJob &&
                       object->path == m_imported_pwsz_path;
            });
        if (imported != m_objects.rend())
            inspection = imported->get();
    }
    if (!inspection && last.type == SceneObjectType::ViewerScene)
        inspection = &last;
    if (inspection && !inspection->visual.layers.isEmpty()) {
        showInspectionLayers(*inspection);
        if (inspection->type == SceneObjectType::PrintJob) {
            m_last_pwsz = inspection->path;
            m_cloud_file_id.reset();
            setOutputStatus("Imported PWSZ", m_last_pwsz);
            m_cloud_file_label->setText("Cloud file: not uploaded");
        }
        updateActions();
    }
}

bool MainWindow::importPath(const QString &source) {
    const QFileInfo info(source);
    if (!info.isFile()) {
        const QString message = "File does not exist:\n" + source;
        if (m_non_interactive)
            appendLog(message);
        else
            QMessageBox::warning(this, "Import", message);
        return false;
    }
    if (info.suffix().compare("pwscene", Qt::CaseInsensitive) == 0)
        return importWorkshopScene(info.absoluteFilePath());
    auto object = std::make_unique<SceneObject>();
    object->id = m_next_object_id++;
    object->path = info.absoluteFilePath();
    object->display_name = info.fileName();
    object->supports = m_default_supports;
    object->pcb = m_default_pcb;
    if (supportedModel(object->path))
        object->type = SceneObjectType::Model;
    else if (supportedGerber(object->path))
        object->type = SceneObjectType::Gerber;
    else if (supportedDrill(object->path))
        object->type = SceneObjectType::Drill;
    else if (supportedSvg(object->path))
        object->type = SceneObjectType::Svg;
    else if (info.suffix().compare("pwsz", Qt::CaseInsensitive) == 0) {
        object->type = SceneObjectType::PrintJob;
        object->editable = false;
        const QString scene_path = makeTemporaryPath(".acv");
        const ProcessResult result = runRust(
            {"pwsz-viewer-scene", object->path, scene_path},
            "Reading " + object->display_name, 60 * 60 * 1000);
        QString error;
        const bool loaded = result.ok && loadScene(scene_path, object->visual, error);
        QFile::remove(scene_path);
        if (!loaded) {
            const QString message = result.ok ? error : result.output;
            if (m_non_interactive)
                appendLog(message);
            else
                QMessageBox::critical(this, "PWSZ import", message);
            return false;
        }
        // The ACV contains exact layer geometry and Z values.  Import the
        // common printer/exposure values separately so the Print Zone panel
        // describes the opened job as well.  Per-layer values remain in the
        // original PWSZ and are deliberately not flattened here.
        bool single_layer_job = object->visual.layers.size() == 1;
        double imported_exposure = m_exposure->value();
        const QString settings_prefix = QStringLiteral("PWSZ_SETTINGS ");
        for (const QString &line : result.output.split('\n')) {
            const QString trimmed = line.trimmed();
            if (!trimmed.startsWith(settings_prefix))
                continue;
            const QJsonDocument document =
                QJsonDocument::fromJson(trimmed.mid(settings_prefix.size()).toUtf8());
            if (!document.isObject()) {
                appendLog("Warning: could not parse PWSZ print settings.");
                break;
            }
            const QJsonObject settings = document.object();
            const QJsonArray build = settings.value("build_volume_mm").toArray();
            const bool was_restoring = m_restoring_history;
            m_restoring_history = true;
            if (build.size() == 3)
                for (int axis = 0; axis < 3; ++axis)
                    m_zone[axis]->setValue(build.at(axis).toDouble(m_zone[axis]->value()));
            auto print = settings.value("print").toObject();
            for (const auto *key : {"layer_height_mm", "bottom_layers", "bottom_exposure_s",
                                    "exposure_s", "lift_height_mm", "off_time_s"})
                if (settings.value(key).isDouble())
                    print.insert(key, settings.value(key));
            if (settings.value("lift_speed_mm_s").toDouble() > 0.0)
                print["lift_speed_mm_s"] = settings.value("lift_speed_mm_s");
            setPrintSettings(print);
            imported_exposure = m_exposure->value();
            single_layer_job = settings.value("single_layer_job").toBool(false);
            m_restoring_history = was_restoring;
            m_view->setBuildVolume(
                QVector3D(m_zone[0]->value(), m_zone[1]->value(), m_zone[2]->value()));
            syncPrintSettingsHistoryBaseline();
            break;
        }
        m_last_pwsz = object->path;
        // A one-layer imported job receives the same fail-closed start path as
        // a generated PCB mask: idle-state validation plus every confirmed
        // editable preparation feature disabled. This is safer even if that
        // one layer did not originate from PCB artwork.
        m_last_job_is_pcb = single_layer_job;
        m_last_pcb_exposure = imported_exposure;
        object->pcb.exposure = imported_exposure;
        m_imported_pwsz_path = object->path;
        m_imported_pwsz_is_pcb = single_layer_job;
        m_imported_pwsz_exposure = imported_exposure;
        // Slice deliberately replaces the imported job rather than opening a
        // second Save dialog. Until Slice succeeds, Run keeps using the
        // unmodified imported file.
        m_slice_output_path = object->path;
        m_cloud_file_id.reset();
        setOutputStatus("Imported PWSZ", m_last_pwsz);
        m_cloud_file_label->setText("Cloud file: not uploaded");
    }
    else if (info.suffix().compare("acv", Qt::CaseInsensitive) == 0) {
        object->type = SceneObjectType::ViewerScene;
        object->editable = false;
        QString error;
        if (!loadScene(object->path, object->visual, error)) {
            if (m_non_interactive)
                appendLog(error);
            else
                QMessageBox::critical(this, "Import", error);
            return false;
        }
    } else {
        const QString message = "Unsupported format:\n" + object->path;
        if (m_non_interactive)
            appendLog(message);
        else
            QMessageBox::warning(this, "Import", message);
        return false;
    }
    if ((object->type == SceneObjectType::Gerber || object->type == SceneObjectType::Svg) &&
        object->pcb.auto_mirror &&
        filenameSuggestsFrontMirror(object->path)) {
        appendLog("Auto-mirror X enabled for front-side KiCad layer " + object->display_name);
    }
    ImportParts parts;
    if (object->editable && !rebuildObject(*object, !m_non_interactive,
                                          object->isModel() && !m_non_interactive ? &parts : nullptr)) {
        appendLog("Import failed for " + object->path);
        return false;
    }
    if (parts.size() > 1) {
        QMessageBox choice(QMessageBox::Question, tr("Import model"), QString(),
                           QMessageBox::NoButton, this);
        choice.setTextFormat(Qt::PlainText);
        choice.setText(tr("%1 contains %2 separate parts.").arg(info.fileName()).arg(parts.size()));
        choice.setInformativeText(tr("How would you like to import them? Their relative positions will be preserved."));
        auto *one = choice.addButton(tr("One object"), QMessageBox::AcceptRole);
        auto *separate = choice.addButton(tr("Separate objects"), QMessageBox::ActionRole);
        choice.addButton(QMessageBox::Cancel);
        choice.setDefaultButton(one);
        choice.exec();
        if (choice.clickedButton() == separate)
            return importSeparateParts(*object, parts);
        if (choice.clickedButton() != one)
            return false;
    }
    appendLog("Imported " + typeName(object->type) + " object " + object->path);
    m_objects.push_back(std::move(object));
    return true;
}

bool MainWindow::importSeparateParts(const SceneObject &source, const ImportParts &parts) {
    ++m_busy_depth;
    updateActions();
    const auto busy = qScopeGuard([this] { --m_busy_depth; updateActions(); });
    auto directory = std::make_shared<QTemporaryDir>();
    if (!directory->isValid()) {
        QMessageBox::critical(this, tr("Import model"), directory->errorString());
        return false;
    }
    // Stage all meshes first. Cancelling or failing must leave the plate intact.
    std::vector<std::unique_ptr<SceneObject>> objects;
    objects.reserve(parts.size());
    QProgressDialog progress(tr("Separating %1").arg(source.display_name), tr("Cancel"),
                             0, int(parts.size()), this);
    progress.setWindowModality(Qt::WindowModal);
    progress.setMinimumDuration(500);
    for (qsizetype i = 0; i < parts.size(); ++i) {
        progress.setValue(int(i));
        if (progress.wasCanceled())
            return false;
        auto part = std::make_unique<SceneObject>(source);
        part->display_name = tr("%1 — Part %2").arg(source.display_name).arg(i + 1);
        QString error;
        if (!extractModelPart(*part, parts.at(i), directory, i + 1, error)) {
            QMessageBox::critical(this, tr("Import model"), error);
            return false;
        }
        objects.push_back(std::move(part));
    }
    for (std::size_t i = 0; i < objects.size(); ++i) {
        objects[i]->id = i == 0 ? source.id : m_next_object_id++;
        m_objects.push_back(std::move(objects[i]));
    }
    appendLog(tr("Imported %1 as %2 separate objects.").arg(source.path).arg(parts.size()));
    return true;
}

bool MainWindow::importWorkshopScene(const QString &path) {
    const auto failed = [this](const QString &error) {
        if (m_non_interactive)
            appendLog(error);
        else
            QMessageBox::critical(this, "PWSCENE import", error);
        return false;
    };
    QTemporaryDir previews;
    if (!previews.isValid())
        return failed(previews.errorString());
    const QString manifest_path = previews.filePath("scene.json");
    QStringList arguments{"workshop-scene-import", path, manifest_path,
                          "--preview-dir", previews.path()};
    const QString title = "Reading " + QFileInfo(path).fileName();
    auto result = runRust(arguments, title, 60 * 60 * 1000);
    if (!result.ok && !m_non_interactive && result.output.contains("multiple populated build plates")) {
        const auto listing = runRust({"workshop-scene-plates", path}, title, 10000);
        if (!listing.ok)
            return failed(listing.output);
        const auto plates = QJsonDocument::fromJson(listing.output.toUtf8()).array();
        QStringList labels;
        for (const auto &entry : plates) {
            const auto plate = entry.toObject();
            labels.append(tr("Plate %1 %2 (%3 models)")
                .arg(plate.value("id").toInteger())
                .arg(plate.value("name").toString())
                .arg(plate.value("saved_node_ids").toArray().size()));
        }
        if (labels.isEmpty())
            return failed("Workshop archive returned no populated build plates.");
        bool confirmed = false;
        const QString label = QInputDialog::getItem(this, "Import PWSCENE", "Build plate", labels,
                                                     0, false, &confirmed);
        if (!confirmed)
            return false;
        arguments << "--plate" << QString::number(plates.at(labels.indexOf(label)).toObject().value("id").toInteger());
        result = runRust(arguments, title, 60 * 60 * 1000);
    }
    if (!result.ok)
        return failed(result.output);
    QFile manifest(manifest_path);
    if (!manifest.open(QIODevice::ReadOnly))
        return failed(manifest.errorString());
    const auto imported = QJsonDocument::fromJson(manifest.readAll()).object();
    const auto entries = imported.value("objects").toArray();
    const auto names = imported.value("names").toArray();
    const auto geometry_partitions = imported.value("geometry_partitions").toObject();
    if (entries.isEmpty() || entries.size() != names.size())
        return failed("Workshop import returned no model instances.");
    const QFileInfo source(path);
    std::vector<std::unique_ptr<SceneObject>> objects;
    for (qsizetype i = 0; i < entries.size(); ++i) {
        const auto data = entries.at(i).toObject();
        const auto translation = data.value("transform").toObject().value("translation_mm").toArray();
        const qint64 node = data.value("workshop_node").toInteger(-1);
        if (node < 0 || node > std::numeric_limits<quint32>::max() || translation.size() != 3)
            return failed("Invalid Workshop model placement.");
        auto object = std::make_unique<SceneObject>();
        object->path = path;
        object->visual_source_bytes = source.size();
        object->visual_source_modified = source.lastModified().toMSecsSinceEpoch();
        object->workshop_node = quint32(node);
        object->visible = data.value("visible").toBool(true);
        object->workshop_saved_supports = data.value("workshop_supports").toString() == "saved";
        object->display_name = names.at(i).toString(QFileInfo(path).fileName());
        object->move = QVector3D(translation[0].toDouble(), translation[1].toDouble(),
                                 translation[2].toDouble());
        object->supports = supportFromJson(data.value("supports").toObject());
        QString error;
        const QString base = previews.filePath(QString::number(node));
        const auto shared_source = data.value("copy_source").toInteger(-1);
        const bool linked = shared_source >= 0 && shared_source < entries.size() &&
            shared_source != i && !entries.at(shared_source).toObject().contains("copy_source");
        if (!linked && !loadScene(base + ".acv", object->visual, error))
            return failed(error);
        const auto partitions = geometry_partitions.value(QString::number(node)).toArray();
        if (partitions.size() == 2) {
            object->cavity_first = partitions[0].toInteger();
            object->lattice_first = partitions[1].toInteger();
        }
        const auto read_preview = [&](const QString &suffix, QVector<float> &vertices) {
            const QString file = base + suffix;
            if (!QFileInfo::exists(file))
                return true;
            SceneData preview;
            if (!loadScene(file, preview, error))
                return false;
            vertices = std::move(preview.model_vertices);
            return true;
        };
        if (!linked && (!read_preview(".preview.acv", object->visual.model_preview_vertices) ||
            !read_preview(".motion.acv", object->visual.model_motion_vertices)))
            return failed(error);
        object->updateModelTransform();
        objects.push_back(std::move(object));
    }
    if (m_objects.empty()) {
        const auto config = imported.value("config").toObject();
        const auto print = config.value("print").toObject();
        const auto build = config.value("machine").toObject().value("build_volume_mm").toArray();
        const bool was_restoring = m_restoring_history;
        m_restoring_history = true;
        if (build.size() == 3)
            for (int axis = 0; axis < 3; ++axis)
                m_zone[axis]->setValue(build[axis].toDouble(m_zone[axis]->value()));
        if (!print.isEmpty())
            setPrintSettings(print);
        m_restoring_history = was_restoring;
        m_view->setBuildVolume(QVector3D(m_zone[0]->value(), m_zone[1]->value(), m_zone[2]->value()));
        syncPrintSettingsHistoryBaseline();
    }
    const auto first_imported = m_objects.size();
    const quint64 first_id = m_next_object_id;
    QSet<quint64> sources;
    for (qsizetype i = 0; i < entries.size(); ++i) {
        auto &object = objects[i];
        object->id = m_next_object_id++;
        const auto source = entries.at(i).toObject().value("copy_source").toInteger(-1);
        if (source >= 0 && source < entries.size() && source != i &&
            !entries.at(source).toObject().contains("copy_source")) {
            object->copy_source_id = first_id + source;
            const auto rotation = entries.at(i).toObject().value("transform").toObject()
                .value("rotation_deg").toArray();
            if (rotation.size() == 3)
                object->copy_yaw_offset = rotation.at(2).toDouble();
            sources.insert(object->copy_source_id);
        }
        m_objects.push_back(std::move(object));
    }
    restoreLinearPatterns(imported.value("linear_patterns").toObject(), first_imported);
    for (const auto &object : m_objects)
        if (sources.contains(object->id))
            syncLinkedCopies(*object);
    return true;
}

std::vector<SceneObject *> MainWindow::selectedObjects() {
    std::vector<SceneObject *> result;
    for (auto &object : m_objects)
        if (object->selected)
            result.push_back(object.get());
    return result;
}

std::vector<const SceneObject *> MainWindow::selectedObjects() const {
    std::vector<const SceneObject *> result;
    for (const auto &object : m_objects)
        if (object->selected)
            result.push_back(object.get());
    return result;
}

SceneObject *MainWindow::firstSelectedModel() {
    if (m_manual_edit)
        return m_manual_edit->model;
    for (SceneObject *object : selectedObjects())
        if (object->isModel())
            return object;
    return nullptr;
}

SceneObject *MainWindow::firstSelectedArtwork() {
    for (SceneObject *object : selectedObjects())
        if (object->isArtwork())
            return object;
    return nullptr;
}

void MainWindow::selectionFromList() {
    if (m_loading_controls || m_manual_edit)
        return;
    const int current = m_object_list->currentRow();
    quint64 latest = 0;
    for (int index = 0; index < static_cast<int>(m_objects.size()); ++index) {
        const bool selected = m_object_list->item(index)->isSelected();
        if (index == current && selected && !m_objects[index]->selected)
            latest = m_objects[index]->id;
        m_objects[index]->selected = selected;
    }
    updateSelectionOrder(latest);
    refreshView(false);
    refreshPropertyPanels(false);
    updateActions();
}

void MainWindow::showPartsMenu(const QPoint &position) {
    if (m_busy_depth > 0)
        return;
    auto *item = m_object_list->itemAt(position);
    if (item)
        m_object_list->setCurrentItem(item, item->isSelected() ? QItemSelectionModel::NoUpdate
                                                              : QItemSelectionModel::ClearAndSelect);
    const auto parts = selectedObjects();
    if (parts.empty())
        return;
    const auto is_visible = [](const SceneObject *part) { return part->visible; };
    QMenu menu(m_object_list);
    const auto *hide_parts = std::any_of(parts.begin(), parts.end(), is_visible)
        ? menu.addAction("Hide") : nullptr;
    const auto *show_parts = std::all_of(parts.begin(), parts.end(), is_visible)
        ? nullptr : menu.addAction("Show");
    menu.addSeparator();
    auto *rename_part = menu.addAction(parts.size() == 1 ? QStringLiteral("Rename")
                                                       : QString("Rename %1 parts").arg(parts.size()));
    rename_part->setShortcut(QKeySequence(Qt::Key_F2));
    rename_part->setShortcutVisibleInContextMenu(true);
    const auto *delete_parts = menu.addAction(QIcon(":/icons/abort.png"), "Delete");
    const auto *action = menu.exec(m_object_list->viewport()->mapToGlobal(position));
    if (action == rename_part)
        renameSelectedPart();
    else if (action == delete_parts)
        deleteSelection();
    else if (action && (action == hide_parts || action == show_parts))
        setSelectedPartsVisible(action == show_parts);
}

void MainWindow::renameSelectedPart() {
    const auto items = m_object_list->selectedItems();
    if (m_busy_depth > 0 || items.empty())
        return;
    auto *item = m_object_list->currentItem();
    if (!item || !item->isSelected())
        item = items.front();
    m_tabs->setCurrentWidget(m_parts_panel);
    if (auto *dock = qobject_cast<QDockWidget *>(m_tabs->parentWidget())) {
        dock->show();
        dock->raise();
    }
    m_object_list->setCurrentItem(item, QItemSelectionModel::NoUpdate);
    m_object_list->editItem(item);
}

void MainWindow::applyPartNames(const QSet<quint64> &ids, const QString &text) {
    const QString base = (text.startsWith("(s) ") ? text.mid(4) : text).trimmed();
    if (m_loading_controls || ids.isEmpty() || base.isEmpty())
        return;
    QSet<QString> occupied;
    for (const auto &object : m_objects)
        if (!ids.contains(object->id))
            occupied.insert(object->display_name.toCaseFolded());

    const bool group = ids.size() > 1;
    int suffix = 1;
    bool changed = false;
    for (int row = 0; row < static_cast<int>(m_objects.size()); ++row) {
        auto &object = *m_objects[row];
        if (!ids.contains(object.id) || (!group && object.display_name == base))
            continue;
        QString name = base;
        if (group || occupied.contains(name.toCaseFolded())) {
            do {
                name = base + '_' + QString::number(suffix++);
            } while (occupied.contains(name.toCaseFolded()));
        }
        if (name == object.display_name)
            continue;
        if (!changed) {
            recordHistory(false);
            changed = true;
        }
        object.display_name = name;
        m_object_list->item(row)->setText(partListName(object));
    }
}

void MainWindow::setSelectedPartsVisible(bool visible) {
    auto parts = selectedObjects();
    parts.erase(std::remove_if(parts.begin(), parts.end(), [visible](const SceneObject *part) {
        return part->visible == visible;
    }), parts.end());
    if (parts.empty() || m_busy_depth > 0)
        return;
    recordHistory(false);
    const SceneObject *inspection = nullptr;
    bool artwork_changed = false;
    for (auto *part : parts) {
        part->visible = visible;
        artwork_changed |= part->isArtwork();
        if (visible && !part->editable && !part->visual.layers.isEmpty())
            inspection = part;
    }
    invalidateSlice();
    refreshObjectList();
    if (artwork_changed)
        rebuildArtworkPreviews();
    else
        refreshView();
    if (inspection)
        showInspectionLayers(*inspection);
    refreshPropertyPanels(false);
}

void MainWindow::selectionFromView(int index, Qt::KeyboardModifiers modifiers) {
    if (m_manual_edit)
        return;
    const bool extend = modifiers & (Qt::ControlModifier | Qt::ShiftModifier);
    const bool keep_group = !extend && index >= 0 &&
                            index < static_cast<int>(m_objects.size()) &&
                            m_objects[index]->selected;
    if (!extend && !keep_group)
        for (auto &object : m_objects)
            object->selected = false;
    if (index >= 0 && index < static_cast<int>(m_objects.size())) {
        if (extend)
            m_objects[index]->selected = !m_objects[index]->selected;
        else
            m_objects[index]->selected = true;
    }
    updateSelectionOrder(index >= 0 && index < int(m_objects.size()) ? m_objects[index]->id : 0);
    refreshObjectList();
    refreshView(false);
    refreshPropertyPanels();
    updateActions();
}

void MainWindow::selectionFromBox(const std::vector<int> &indices,
                                  Qt::KeyboardModifiers modifiers) {
    if (m_manual_edit)
        return;
    const bool extend = modifiers & (Qt::ControlModifier | Qt::ShiftModifier);
    if (!extend)
        for (auto &object : m_objects)
            object->selected = false;
    quint64 latest = 0;
    for (int index : indices)
        if (index >= 0 && index < static_cast<int>(m_objects.size()) && !m_objects[index]->selected) {
            m_objects[index]->selected = true;
            latest = m_objects[index]->id;
        }
    updateSelectionOrder(latest);
    refreshObjectList();
    refreshView(false);
    refreshPropertyPanels();
    updateActions();
}

void MainWindow::refreshObjectList() {
    updateSelectionOrder();
    m_loading_controls = true;
    m_object_list->clear();
    const QIcon model_icon(":/icons/part.png");
    const QIcon artwork_icon(":/icons/part2D.png");
    QSet<quint64> sources;
    for (const auto &object : m_objects)
        if (object->copy_source_id)
            sources.insert(object->copy_source_id);
    QListWidgetItem *first_selected = nullptr;
    for (const auto &object : m_objects) {
        const auto &icon = object->isArtwork() ? artwork_icon : model_icon;
        auto *item = new QListWidgetItem(
            icon, sources.contains(object->id) ? "(s) " + object->display_name : object->display_name);
        item->setFlags(item->flags() | Qt::ItemIsEditable);
        item->setData(Qt::UserRole, QVariant::fromValue(object->id));
        m_object_list->addItem(item);
        item->setSelected(object->selected);
        if (object->selected && (!first_selected || object->id == m_selection_order.back()))
            first_selected = item;
        item->setToolTip(object->path);
        if (!object->visible)
            item->setForeground(m_object_list->palette().brush(QPalette::Disabled, QPalette::Text));
    }
    if (first_selected) {
        m_object_list->setCurrentItem(first_selected, QItemSelectionModel::NoUpdate);
        m_object_list->scrollToItem(first_selected);
    }
    m_loading_controls = false;
}

void MainWindow::refreshView(bool reload_geometry) {
    if (reload_geometry) {
        m_view->setObjects(m_objects);
        m_view->setLayers(m_sliced_layers);
    } else {
        m_view->updateObjectTransforms(m_objects);
    }
    const auto selected = selectedObjects();
    m_view->setRotationZOnly(std::none_of(selected.begin(), selected.end(), [](const auto *object) {
        return object->editable && object->visible && object->isModel();
    }));
    updateGizmoScaleLimits();
    updateLayerControls();
    scheduleLive();
}

void MainWindow::refreshPropertyPanels(bool select_default_tab) {
    const auto selected = selectedObjects();
    const bool any = !selected.empty();
    const bool models = std::any_of(selected.begin(), selected.end(),
                                    [](const SceneObject *object) { return object->isModel(); });
    const bool artwork = std::any_of(selected.begin(), selected.end(),
                                     [](const SceneObject *object) { return object->isArtwork(); });
    const bool can_layout = std::any_of(m_objects.begin(), m_objects.end(), [](const auto &object) {
        return object->visible && object->editable;
    });
    setContextTabAvailable(m_tabs, m_transform_panel, any || can_layout);
    setContextTabAvailable(m_tabs, m_support_panel, models);
    setContextTabAvailable(m_tabs, m_pcb_panel, artwork);
    if (select_default_tab || !any)
        m_tabs->setCurrentWidget(any ? m_transform_panel : m_parts_panel);
    loadTransformControls();
    loadSupportControls();
    loadPcbControls();
}

void MainWindow::loadTransformControls() {
    const auto selected = selectedObjects();
    const SceneObject *object = selected.empty() ? nullptr : selected.front();
    m_break_copy_link->setVisible(std::any_of(selected.begin(), selected.end(),
        [](const SceneObject *item) { return item->copy_source_id != 0; }));
    const bool gerber_front_group = std::any_of(
        m_objects.begin(), m_objects.end(), [](const auto &candidate) {
            return candidate->visible && candidate->type == SceneObjectType::Gerber &&
                   candidate->pcb.auto_mirror &&
                   filenameSuggestsFrontMirror(candidate->path);
        });
    m_loading_controls = true;
    const bool has_model = std::any_of(selected.begin(), selected.end(),
        [](const SceneObject *candidate) { return candidate->editable && candidate->isModel(); });
    m_uniform_scaling->setEnabled(has_model);
    m_move[2]->setMinimum(has_model && !m_constrain_positive_z->isChecked() ? -1000.0 : 0.0);
    for (int axis = 0; axis < 3; ++axis) {
        m_move[axis]->setEnabled(object && object->editable);
        m_rotate[axis]->setEnabled(object && object->editable);
        m_scale[axis]->setEnabled(object && object->editable);
        m_mirror[axis]->setEnabled(object && object->editable);
        m_move[axis]->setValue(object ? object->move[axis] : 0.0);
        m_rotate[axis]->setValue(object ? object->rotate[axis] : 0.0);
        m_scale[axis]->setValue(object ? object->scale[axis] : 1.0);
        bool mirror = false;
        if (object) {
            mirror = axis == 0   ? object->mirror_x ||
                                      usesAutomaticFrontMirror(*object, gerber_front_group)
                     : axis == 1 ? object->mirror_y
                                 : object->mirror_z;
        }
        m_mirror[axis]->setChecked(mirror);
    }
    const bool artwork_only = object && std::all_of(selected.begin(), selected.end(),
                                                    [](const SceneObject *value) {
                                                        return value->isArtwork();
                                                    });
    if (artwork_only) {
        m_rotate[0]->setEnabled(false);
        m_rotate[1]->setEnabled(false);
        m_scale[1]->setEnabled(false);
        m_scale[2]->setEnabled(false);
        m_mirror[2]->setEnabled(false);
    }
    loadPatternControls();
    m_loading_controls = false;
    updateHollowPanel();
}

void MainWindow::resetSupportControlLimits() {
    // Drop the previous profile's dynamic bounds before assigning dimensions.
    m_support_min_spacing->setRange(0.1, 100.0);
    m_support_max_spacing->setRange(0.1, 100.0);
    m_support_branch_diameter->setRange(0.05, 50.0);
    m_support_raft_bevel->setRange(0.0, 50.0);
    m_support_tip->setRange(0.05, 20.0);
    m_support_trunk->setRange(0.05, 30.0);
    m_support_base->setRange(0.05, 50.0);
    m_support_min_height->setRange(0.0, 500.0);
    m_support_max_height->setRange(0.01, 1000.0);
    m_support_branch_max_trunk->setRange(0.05, 50.0);
    m_ws_top_contact_width->setMinimum(0.01);
    m_ws_bottom_contact_width->setMinimum(0.01);
    m_ws_branch_bottom_width->setMinimum(0.01);
    m_support_min_wall->setMaximum(20.0);
}

void MainWindow::loadSupportControls() {
    SceneObject *model = firstSelectedModel();
    m_loading_controls = true;
    resetSupportControlLimits();
    QList<QWidget *> widgets;
    for (QWidget *widget : m_support_preview_controls)
        widgets.append(widget);
    widgets.append(m_manual_supports);
    for (QWidget *widget : widgets)
        widget->setEnabled(model != nullptr || widget == m_support_preset);
    if (model) {
        const SupportSettings &support = model->supports;
        m_support_preset->setCurrentIndex(supportPresetIndexFor(support));
        m_support_enabled->setChecked(support.enabled);
        m_support_auto->setChecked(support.automatic);
        m_support_structure->setCurrentText(support.structure);
        m_support_shape->setCurrentText(support.shape);
        m_support_angle->setValue(support.angle);
        m_support_spacing->setValue(support.spacing);
        m_support_min_spacing->setValue(support.minimum_spacing);
        m_support_max_spacing->setValue(support.maximum_spacing);
        m_support_density->setValue(support.density);
        m_support_distribution->setCurrentText(support.distribution);
        m_support_seed->setValue(support.distribution_seed);
        m_support_auto_island->setChecked(support.auto_island_detection);
        m_support_island_area->setValue(support.island_size_threshold);
        m_support_tip_shape->setCurrentText(support.tip_shape);
        m_support_tip->setValue(support.tip);
        m_support_trunk->setValue(support.trunk);
        m_support_base->setValue(support.base);
        m_support_tip_height->setValue(support.tip_height);
        m_support_tip_angle->setValue(support.tip_angle);
        m_support_contact_offset->setValue(support.contact_offset);
        m_support_min_wall->setValue(support.minimum_wall_thickness);
        m_support_base_height->setValue(support.base_height);
        m_support_platform_thickness->setValue(support.platform_thickness);
        m_support_platform_outset->setValue(support.platform_outset);
        m_support_penetration->setValue(support.penetration);
        m_support_min_height->setValue(support.minimum_height);
        m_support_max_height->setValue(support.maximum_height);
        m_support_max_unsupported->setValue(support.maximum_unsupported_length);
        m_support_pillar_angle->setValue(support.pillar_angle);
        m_support_pillar_taper->setValue(support.pillar_taper);
        m_support_collision_clearance->setValue(support.collision_clearance);
        m_support_tree_enabled->setChecked(support.tree_enabled);
        m_support_branch_diameter->setValue(support.branch_diameter);
        m_support_branch_angle->setValue(support.branch_angle);
        m_support_branch_max_length->setValue(support.maximum_branch_length);
        m_support_branch_merge_distance->setValue(support.branch_merge_distance);
        m_support_auto_trunk_scaling->setChecked(support.auto_trunk_scaling);
        m_support_branch_max_distance->setValue(support.branch_max_distance);
        m_support_branch_max_children->setValue(support.branch_max_children);
        m_support_branch_max_trunk->setValue(support.branch_max_trunk);
        m_support_reinforcement->setChecked(support.reinforcement);
        m_support_reinforcement_pattern->setCurrentIndex(std::max(
            0, m_support_reinforcement_pattern->findData(support.reinforcement_pattern)));
        m_support_reinforcement_interval->setValue(support.reinforcement_interval);
        m_support_reinforcement_max_span->setValue(support.reinforcement_max_span);
        m_support_reinforcement_thickness->setValue(support.reinforcement_thickness);
        m_support_bracing_angle->setValue(support.bracing_angle);
        m_support_min_bracing_height->setValue(support.minimum_bracing_height);
        m_support_base_type->setCurrentText(support.base_type);
        {
            const int index = m_support_raft_shape->findData(support.raft_shape);
            m_support_raft_shape->setCurrentIndex(index < 0 ? 1 : index);
        }
        m_support_raft_bevel->setValue(support.raft_edge_bevel);
        m_support_peel_estimation->setChecked(support.peel_force_estimation);
        m_support_max_layer_area->setValue(support.maximum_layer_area);
        m_support_load_safety->setValue(support.load_safety_factor);
        m_support_adaptive_density->setChecked(support.adaptive_density);
        m_support_adaptive_diameter->setChecked(support.adaptive_diameter);
        m_support_center_balance->setChecked(support.center_load_balancing);
        m_support_detect_thin->setChecked(support.detect_thin_features);
        m_support_detect_suction->setChecked(support.detect_suction_cups);
        m_support_detect_bridges->setChecked(support.detect_unsupported_bridges);
        m_support_min_feature->setValue(support.minimum_feature_size);
        m_support_edge_reinforcement->setChecked(support.edge_reinforcement);
        m_support_avoid_visible->setChecked(support.avoid_visible_surfaces);
        m_support_validate_printability->setChecked(support.validate_printability);
        m_support_segments->setValue(support.segments);
        const WorkshopSupportSettings &w = support.workshop;
        m_support_angle->setValue(w.critical_angle);
        m_support_spacing->setValue(w.anchor_distance);
        m_support_contact_offset->setValue(w.border_offset);
        m_support_auto_island->setChecked(w.reinforce_lowest_points);
        m_support_min_spacing->setValue(w.lowest_anchor_distance);
        m_ws_reinforce_radius->setValue(w.reinforce_radius);
        m_ws_only_ground->setChecked(w.only_ground_supports);
        m_support_detect_suction->setChecked(w.support_inside_hollowed);
        m_support_penetration->setValue(w.top_distance_in_model);
        m_support_tip->setValue(w.top_width);
        m_ws_top_contact_width->setValue(w.top_contact_width);
        m_ws_top_ball_contact->setChecked(w.top_ball_contact);
        m_ws_top_ball_diameter->setValue(w.top_ball_diameter);
        m_support_tip_height->setValue(w.top_length);
        m_ws_top_tip_type->setCurrentIndex(std::max(0, m_ws_top_tip_type->findData(w.top_tip_type)));
        m_ws_bottom_distance->setValue(w.bottom_distance_in_model);
        m_ws_bottom_top_width->setValue(w.bottom_top_width);
        m_ws_bottom_contact_width->setValue(w.bottom_contact_width);
        m_ws_bottom_ball_contact->setChecked(w.bottom_ball_contact);
        m_ws_bottom_ball_diameter->setValue(w.bottom_ball_diameter);
        m_ws_bottom_length->setValue(w.bottom_length);
        m_ws_bottom_min_surface_angle->setValue(w.bottom_min_angle_to_surface);
        m_ws_bottom_max_vertical_angle->setValue(w.bottom_max_angle_to_vertical);
        m_ws_small_pillar_height->setValue(w.max_small_pillar_height);
        m_ws_small_pillar_width->setValue(w.small_pillar_width);
        m_ws_remove_short->setChecked(w.remove_short_supports);
        m_ws_short_length->setValue(w.short_support_length);
        m_ws_platform_connection->setChecked(w.platform_connection_enabled);
        m_ws_platform_height->setValue(w.platform_connection_height);
        m_ws_platform_radius->setValue(w.platform_connection_radius);
        m_ws_platform_slope->setValue(w.platform_connection_slope);
        m_support_segments->setValue(w.polygon_edge_number);
        m_support_branch_max_children->setValue(w.max_branch_number);
        m_support_branch_diameter->setValue(w.branch_top_width);
        m_ws_branch_bottom_width->setValue(w.branch_bottom_width);
        m_support_trunk->setValue(w.trunk_top_width);
        m_support_branch_max_trunk->setValue(w.trunk_bottom_width);
        m_support_branch_angle->setValue(w.branch_min_angle);
        m_support_branch_merge_distance->setValue(w.branch_max_start_height);
        m_support_reinforcement->setChecked(w.cross_connection_enabled);
        m_support_min_bracing_height->setValue(w.cross_start_height);
        m_support_reinforcement_thickness->setValue(w.cross_width);
        m_support_bracing_angle->setValue(w.cross_angle);
        m_support_reinforcement_interval->setValue(w.cross_interval);
        m_ws_base_enabled->setChecked(w.base_plate_enabled);
        m_support_platform_outset->setValue(w.base_plate_offset);
        m_support_platform_thickness->setValue(w.base_plate_height);
        m_ws_base_slope->setValue(w.base_plate_slope);
        m_support_raft_shape->setCurrentIndex(std::max(0, m_support_raft_shape->findData(w.base_plate_type)));
        m_ws_base_perforation->setChecked(w.base_perforation_enabled);
        m_ws_hole_radius->setValue(w.base_hole_radius);
        m_ws_hole_interval->setValue(w.base_hole_interval);
        m_ws_hole_edges->setValue(w.base_hole_edge_number);
        m_ws_honeycomb->setChecked(w.honeycomb_perforation);
        m_support_collision_clearance->setValue(w.min_spacing_from_model);
        m_support_max_unsupported->setValue(w.max_offset_from_contact);
        m_support_pillar_taper->setValue(w.auto_reduction_scale);
        m_support_min_wall->setValue(w.min_contact_width);
        m_ws_thin_wall_scale->setValue(w.thin_wall_distance_scale);
        m_ws_thin_wall_min_distance->setValue(w.thin_wall_min_distance);
        m_ws_self_support_offset->setValue(w.self_support_offset);
        m_ws_lowest_surface_offset->setValue(w.lowest_surface_self_support_offset);
        m_ws_min_line_length->setValue(w.min_support_line_length);
        m_support_island_area->setValue(w.min_overhang_area);
        m_ws_min_lowest_surface->setValue(w.min_lowest_surface);
        m_support_auto_trunk_scaling->setChecked(w.reinforce_single_support);
        m_support_branch_max_distance->setValue(w.reinforce_single_support_height);
        m_support_reinforcement_max_span->setValue(w.reinforce_single_support_spacing);
    }
    refreshManualSupports();
    m_loading_controls = false;
    enforceSupportConstraints();
    updateSupportControlVisibility();
}

void MainWindow::loadPcbControls() {
    SceneObject *object = firstSelectedArtwork();
    m_loading_controls = true;
    const QList<QWidget *> pcb_widgets{m_pcb_exposure, m_pcb_invert, m_pcb_invert_margin,
                                       m_pcb_simplify};
    for (QWidget *widget : pcb_widgets)
        widget->setEnabled(object != nullptr);
    m_pcb_drill_mode->setEnabled(false);
    if (object) {
        m_pcb_exposure->setValue(object->pcb.exposure);
        m_pcb_drill_mode->setCurrentText(object->pcb.drill_mode);
        m_pcb_invert->setChecked(object->pcb.invert);
        m_pcb_invert_margin->setValue(object->pcb.invert_margin);
        m_pcb_simplify->setValue(object->pcb.simplify);
        const auto selected = selectedObjects();
        const int count = std::count_if(selected.begin(), selected.end(),
                                        [](const SceneObject *value) { return value->isArtwork(); });
        m_pcb_status->setText(
            QString("%1 PCB object(s) selected. Settings affect only them. Drill pixels is "
                    "deprecated; DRL polarity follows Invert.")
                .arg(count));
    } else {
        m_pcb_status->setText("Select an SVG/Gerber/DRL object to edit PCB settings.");
    }
    m_loading_controls = false;
}

void MainWindow::applyTransformLive(const QWidget *changed) {
    if (m_loading_controls)
        return;
    recordHistory(true);
    const auto scale_field = std::find(std::begin(m_scale), std::end(m_scale), changed);
    const bool uniform_scale_edit = scale_field != std::end(m_scale) &&
                                    m_uniform_scaling->isEnabled() && m_uniform_scaling->isChecked();
    if (uniform_scale_edit) {
        const double value = (*scale_field)->value();
        for (auto *field : m_scale) {
            if (field == changed)
                continue;
            const QSignalBlocker blocker(field);
            field->setValue(value);
        }
    }
    const bool gerber_front_group = std::any_of(
        m_objects.begin(), m_objects.end(), [](const auto &candidate) {
            return candidate->visible && candidate->type == SceneObjectType::Gerber &&
                   candidate->pcb.auto_mirror &&
                   filenameSuggestsFrontMirror(candidate->path);
        });
    const bool move_xy = changed == m_move[0] || changed == m_move[1];
    const bool rotate_z = changed == m_rotate[2];
    const bool local_placement = move_xy || rotate_z;
    bool constrained = false;
    for (SceneObject *representative : local_placement ? selectedObjects() : selectedEditRepresentatives()) {
        if (!representative->editable)
            continue;
        SceneObject *object = local_placement ? representative : linkedSource(*representative);
        if (object->isModel()) {
            if (move_xy) {
                const int axis = changed == m_move[0] ? 0 : 1;
                QVector2D delta;
                delta[axis] = float(m_move[axis]->value()) - object->move[axis];
                constrained |= moveModelXY(*object, delta);
                continue;
            }
            if (rotate_z) {
                setLocalModelYaw(*object, float(m_rotate[2]->value()));
                object->updateModelTransform();
                continue;
            }
            bool *mirrors[]{&object->mirror_x, &object->mirror_y, &object->mirror_z};
            for (int axis = 0; axis < 3; ++axis) {
                if (axis < 2 && changed == m_rotate[axis])
                    object->rotate[axis] = m_rotate[axis]->value();
                if (changed == m_scale[axis] || uniform_scale_edit)
                    object->scale[axis] = m_scale[axis]->value();
                if (changed == m_mirror[axis])
                    *mirrors[axis] = m_mirror[axis]->isChecked();
            }
            if (constrainModelZ(*object)) {
                constrained = true;
            } else {
                object->updateModelTransform();
                updateAutomaticSupportLift(*object);
            }
            syncLinkedCopies(*object);
            continue;
        }
        const QVector3D old_move = object->move;
        const QVector3D old_rotate = object->rotate;
        QVector3D old_signed_scale = object->scale;
        if (object->mirror_x || usesAutomaticFrontMirror(*object, gerber_front_group))
            old_signed_scale.setX(-old_signed_scale.x());
        if (object->mirror_y)
            old_signed_scale.setY(-old_signed_scale.y());
        if (object->mirror_z)
            old_signed_scale.setZ(-old_signed_scale.z());

        const QVector3D new_move(m_move[0]->value(), m_move[1]->value(),
                                 std::max(0.0, m_move[2]->value()));
        const QVector3D new_rotate =
            QVector3D(object->isArtwork() ? 0.0 : m_rotate[0]->value(),
                      object->isArtwork() ? 0.0 : m_rotate[1]->value(),
                      m_rotate[2]->value());
        QVector3D new_scale;
        if (object->isArtwork()) {
            const float uniform = m_scale[0]->value();
            new_scale = QVector3D(uniform, uniform, 1.0f);
        } else {
            new_scale = QVector3D(m_scale[0]->value(), m_scale[1]->value(),
                                  m_scale[2]->value());
        }
        const bool new_mirror_x = m_mirror[0]->isChecked();
        const bool new_mirror_y = m_mirror[1]->isChecked();
        const bool new_mirror_z = object->isModel() && m_mirror[2]->isChecked();
        QVector3D new_signed_scale = new_scale;
        if (new_mirror_x)
            new_signed_scale.setX(-new_signed_scale.x());
        if (new_mirror_y)
            new_signed_scale.setY(-new_signed_scale.y());
        if (new_mirror_z)
            new_signed_scale.setZ(-new_signed_scale.z());

        const QVector3D scale_ratio(new_signed_scale.x() / old_signed_scale.x(),
                                    new_signed_scale.y() / old_signed_scale.y(),
                                    new_signed_scale.z() / old_signed_scale.z());
        if ((scale_ratio - QVector3D(1.0f, 1.0f, 1.0f)).lengthSquared() > 1.0e-12f)
            transformVisual(*object, static_cast<int>(PrintView::GizmoMode::Scale),
                            scale_ratio);
        const QVector3D rotation_delta = new_rotate - old_rotate;
        if (rotation_delta.lengthSquared() > 1.0e-12f)
            transformVisual(*object, static_cast<int>(PrintView::GizmoMode::Rotate),
                            rotation_delta);
        const QVector3D move_delta = new_move - old_move;
        if (move_delta.lengthSquared() > 1.0e-12f)
            transformVisual(*object, static_cast<int>(PrintView::GizmoMode::Move), move_delta);

        object->move = new_move;
        object->rotate = new_rotate;
        object->scale = new_scale;
        object->mirror_x = new_mirror_x;
        object->mirror_y = new_mirror_y;
        object->mirror_z = new_mirror_z;
        if (old_move.z() != new_move.z() || rotation_delta.lengthSquared() > 1.0e-12f ||
            (scale_ratio - QVector3D(1.0f, 1.0f, 1.0f)).lengthSquared() > 1.0e-12f)
            updateAutomaticSupportLift(*object);
        if (object->isArtwork())
            object->pcb.auto_mirror = false;
    }
    invalidateSlice();
    m_view->updateObjectTransforms(m_objects);
    if (constrained)
        loadTransformControls();
    else if (!move_xy)
        loadPatternControls();
    updateGizmoScaleLimits();
    if (local_placement)
        refreshManualSupports();
}

void MainWindow::applyZOffsetLive() {
    if (m_loading_controls)
        return;
    recordHistory(true);
    const float requested_z = m_move[2]->value();
    bool changed = false;
    bool constrained = false;
    for (SceneObject *representative : selectedEditRepresentatives()) {
        SceneObject *object = linkedSource(*representative);
        const float target_z = boundedZOffset(*object, requested_z);
        constrained |= target_z != requested_z;
        const float delta_z = target_z - object->move.z();
        if (delta_z == 0.0f)
            continue;
        object->move.setZ(target_z);
        transformVisual(*object, static_cast<int>(PrintView::GizmoMode::Move),
                        QVector3D(0.0f, 0.0f, delta_z));
        updateAutomaticSupportLift(*object);
        syncLinkedCopies(*object);
        changed = true;
    }
    if (constrained)
        loadTransformControls();
    if (!changed)
        return;
    invalidateSlice();
    m_view->updateObjectTransforms(m_objects);
}

float MainWindow::boundedZOffset(const SceneObject &object, float requested) const {
    if (!object.isModel())
        return std::max(0.0f, requested);
    const float minimum = m_constrain_positive_z->isChecked() ? 0.0f : float(m_move[2]->minimum());
    const float height = object.visual.maximum.z() - object.visual.minimum.z();
    const float maximum = std::max(0.0f, float(m_zone[2]->value()) - height);
    return std::clamp(requested, minimum, maximum);
}

bool MainWindow::constrainModelZ(SceneObject &object) {
    if (!m_constrain_positive_z->isChecked() || !object.editable ||
        !object.isModel() || object.move.z() >= 0.0f)
        return false;
    object.move.setZ(0.0f);
    object.updateModelTransform();
    updateAutomaticSupportLift(object);
    return true;
}

bool MainWindow::constrainPlateZ(bool record_history) {
    if (!m_constrain_positive_z->isChecked())
        return false;
    bool changed = false;
    for (auto &object : m_objects) {
        if (!object->editable || !object->isModel() || object->move.z() >= 0.0f)
            continue;
        if (!changed && record_history)
            recordHistory(false);
        if (constrainModelZ(*object)) {
            changed = true;
            auto *source = linkedSource(*object);
            if (source == object.get())
                syncLinkedCopies(*source);
            else
                syncLinkedCopy(*object, *source);
        }
    }
    return changed;
}

SupportSettings MainWindow::supportSettingsFromControls(SupportSettings support) const {
    support.enabled = m_support_enabled->isChecked();
    support.automatic = m_support_auto->isChecked();
    support.workshop_enabled = true;
    WorkshopSupportSettings &w = support.workshop;
    w.critical_angle = m_support_angle->value();
    w.anchor_distance = m_support_spacing->value();
    w.border_offset = m_support_contact_offset->value();
    w.reinforce_lowest_points = m_support_auto_island->isChecked();
    w.lowest_anchor_distance = m_support_min_spacing->value();
    w.reinforce_radius = m_ws_reinforce_radius->value();
    w.only_ground_supports = m_ws_only_ground->isChecked();
    w.support_inside_hollowed = m_support_detect_suction->isChecked();
    w.top_distance_in_model = m_support_penetration->value();
    w.top_width = m_support_tip->value();
    w.top_contact_width = m_ws_top_contact_width->value();
    w.top_ball_contact = m_ws_top_ball_contact->isChecked();
    w.top_ball_diameter = m_ws_top_ball_diameter->value();
    w.top_length = m_support_tip_height->value();
    w.top_tip_type = m_ws_top_tip_type->currentData().toInt();
    w.bottom_distance_in_model = m_ws_bottom_distance->value();
    w.bottom_top_width = m_ws_bottom_top_width->value();
    w.bottom_contact_width = m_ws_bottom_contact_width->value();
    w.bottom_ball_contact = m_ws_bottom_ball_contact->isChecked();
    w.bottom_ball_diameter = m_ws_bottom_ball_diameter->value();
    w.bottom_length = m_ws_bottom_length->value();
    w.bottom_min_angle_to_surface = m_ws_bottom_min_surface_angle->value();
    w.bottom_max_angle_to_vertical = m_ws_bottom_max_vertical_angle->value();
    w.max_small_pillar_height = m_ws_small_pillar_height->value();
    w.small_pillar_width = m_ws_small_pillar_width->value();
    w.remove_short_supports = m_ws_remove_short->isChecked();
    w.short_support_length = m_ws_short_length->value();
    w.platform_connection_enabled = m_ws_platform_connection->isChecked();
    w.platform_connection_height = m_ws_platform_height->value();
    w.platform_connection_radius = m_ws_platform_radius->value();
    w.platform_connection_slope = m_ws_platform_slope->value();
    w.polygon_edge_number = m_support_segments->value();
    w.max_branch_number = m_support_branch_max_children->value();
    w.branch_top_width = m_support_branch_diameter->value();
    w.branch_bottom_width = m_ws_branch_bottom_width->value();
    w.trunk_top_width = m_support_trunk->value();
    w.trunk_bottom_width = m_support_branch_max_trunk->value();
    w.branch_min_angle = m_support_branch_angle->value();
    w.branch_max_start_height = m_support_branch_merge_distance->value();
    w.cross_connection_enabled = m_support_reinforcement->isChecked();
    w.cross_start_height = m_support_min_bracing_height->value();
    w.cross_width = m_support_reinforcement_thickness->value();
    w.cross_angle = m_support_bracing_angle->value();
    w.cross_interval = m_support_reinforcement_interval->value();
    w.base_plate_enabled = m_ws_base_enabled->isChecked();
    w.base_plate_offset = m_support_platform_outset->value();
    w.base_plate_height = m_support_platform_thickness->value();
    w.base_plate_slope = m_ws_base_slope->value();
    w.base_plate_type = m_support_raft_shape->currentData().toString();
    w.base_perforation_enabled = m_ws_base_perforation->isChecked();
    w.base_hole_radius = m_ws_hole_radius->value();
    w.base_hole_interval = m_ws_hole_interval->value();
    w.base_hole_edge_number = m_ws_hole_edges->value();
    w.honeycomb_perforation = m_ws_honeycomb->isChecked();
    w.min_spacing_from_model = m_support_collision_clearance->value();
    w.max_offset_from_contact = m_support_max_unsupported->value();
    w.auto_reduction_scale = m_support_pillar_taper->value();
    w.min_contact_width = m_support_min_wall->value();
    w.thin_wall_distance_scale = m_ws_thin_wall_scale->value();
    w.thin_wall_min_distance = m_ws_thin_wall_min_distance->value();
    w.self_support_offset = m_ws_self_support_offset->value();
    w.lowest_surface_self_support_offset = m_ws_lowest_surface_offset->value();
    w.min_support_line_length = m_ws_min_line_length->value();
    w.min_overhang_area = m_support_island_area->value();
    w.min_lowest_surface = m_ws_min_lowest_surface->value();
    w.reinforce_single_support = m_support_auto_trunk_scaling->isChecked();
    w.reinforce_single_support_height = m_support_branch_max_distance->value();
    w.reinforce_single_support_spacing = m_support_reinforcement_max_span->value();
    synchronizeNativeFromWorkshop(support);
    return support;
}

void MainWindow::applySupportsLive() {
    if (m_loading_controls)
        return;
    if (m_manual_edit) {
        if (!m_manual_supports->selectedItems().isEmpty())
            applyManualSupportProfile(supportSettingsFromControls(m_manual_edit->model->supports), false);
        return;
    }
    recordHistory(true);
    for (SceneObject *object : selectedModelEditTargets()) {
        auto &support = object->supports;
        support = supportSettingsFromControls(std::move(support));
        object->support_settings_revision = m_next_support_settings_revision++;
        updateAutomaticSupportLift(*object);
        syncLinkedCopies(*object);
        m_default_supports = support;
        m_default_supports.manual.clear();
        m_default_supports.automatic_contacts.reset();
    }
    if (const SceneObject *model = firstSelectedModel())
        m_support_preset->setCurrentIndex(supportPresetIndexFor(model->supports));
    invalidateSlice();
    m_view->updateObjectTransforms(m_objects);
    syncSupportPreview();
}

void MainWindow::loadManualSupportControls() {
    if (!m_manual_edit)
        return;
    auto &edit = *m_manual_edit;
    const auto selected = m_manual_supports->selectedItems();
    m_support_parameter_tabs->setEnabled(!selected.isEmpty());
    m_support_preset->setEnabled(!selected.isEmpty());
    if (!selected.isEmpty()) {
        auto *item = m_manual_supports->currentItem();
        if (!item || !item->isSelected())
            item = selected.front();
        const auto &point = supportEditorPoint(m_manual_supports->row(item));
        SupportSettings support = point.profile.isEmpty() ? edit.model->supports : supportFromJson(point.profile);
        support.manual.clear();
        support.automatic_contacts.reset();
        applySupportSettingsToControls(support);
        {
            const QSignalBlocker blocker(m_support_preset);
            m_support_preset->setCurrentIndex(supportPresetIndexFor(support));
        }
        edit.controls = workshopSupportJson(supportSettingsFromControls(std::move(support)).workshop);
        if (selected.size() != 1 || m_manual_supports->row(selected.front()) != edit.moving_anchor)
            edit.moving_anchor = -1;
    } else {
        edit.moving_anchor = -1;
    }
    updateManualSupportMarkers();
    syncSupportPreview();
}

void MainWindow::applyManualSupportProfile(const SupportSettings &support, bool replace) {
    const auto selected = m_manual_supports->selectedItems();
    if (selected.isEmpty())
        return;
    auto &edit = *m_manual_edit;
    const auto values = workshopSupportJson(support.workshop);
    QJsonObject changes;
    for (auto value = values.begin(); value != values.end(); ++value)
        if (value.value() != edit.controls.value(value.key()))
            changes.insert(value.key(), value.value());
    if (!replace && changes.isEmpty())
        return;

    beginManualSupportChange();
    auto inherited = edit.model->supports;
    inherited.manual.clear();
    inherited.automatic_contacts.reset();
    auto preset = support;
    preset.manual.clear();
    preset.automatic_contacts.reset();
    const auto inherited_json = supportJson(inherited);
    const auto preset_json = supportJson(preset);
    std::vector<int> rows;
    for (auto *item : selected)
        rows.push_back(m_manual_supports->row(item));
    std::sort(rows.rbegin(), rows.rend());
    const int manual_count = int(edit.model->supports.manual.size());
    int converted = 0;
    for (int &row : rows) {
        if (row >= manual_count)
            row = makeManualSupportEditable(row + converted++);
        auto &point = edit.model->supports.manual[row];
        if (replace) {
            point.profile = preset_json;
        } else {
            auto profile = point.profile.isEmpty() ? inherited_json : point.profile;
            auto settings = workshopSupportJson(supportFromJson(profile).workshop);
            for (auto change = changes.begin(); change != changes.end(); ++change)
                settings.insert(change.key(), change.value());
            profile.insert("workshop", settings);
            point.profile = supportJson(supportFromJson(profile));
        }
    }
    edit.controls = values;
    updateManualSupportDraft();
    if (converted)
        selectManualSupports(rows);
    else if (replace)
        loadManualSupportControls();
    syncSupportPreview();
}

void MainWindow::applyPcbLive() {
    if (m_loading_controls)
        return;
    recordHistory(true);
    for (SceneObject *object : selectedObjects()) {
        if (!object->isArtwork())
            continue;
        object->pcb.exposure = m_pcb_exposure->value();
        object->pcb.drill_mode = m_pcb_drill_mode->currentText();
        object->pcb.invert = m_pcb_invert->isChecked();
        object->pcb.invert_margin = m_pcb_invert_margin->value();
        object->pcb.simplify = m_pcb_simplify->value();
        m_default_pcb = object->pcb;
    }
    invalidateSlice();
}

void MainWindow::centreSelection() {
    const auto selected = selectedObjects();
    if (std::none_of(selected.begin(), selected.end(), [](const SceneObject *object) {
        return object->editable && !object->move.toVector2D().isNull();
    }))
        return;
    recordHistory(false);
    for (SceneObject *object : selected) {
        const auto delta = -object->move.toVector2D();
        if (!object->editable || delta.isNull())
            continue;
        if (object->isModel()) {
            moveModelXY(*object, delta);
        } else {
            object->move += QVector3D(delta);
            transformVisual(*object, static_cast<int>(PrintView::GizmoMode::Move), QVector3D(delta));
        }
    }
    loadTransformControls();
    refreshManualSupports();
    invalidateSlice();
    m_view->updateObjectTransforms(m_objects);
}

void MainWindow::snapArtworkSelection() {
    if (m_busy_depth > 0)
        return;
    std::vector<SceneObject *> targets;
    for (SceneObject *object : selectedObjects())
        if (object->isArtwork() && object->editable)
            targets.push_back(object);
    if (targets.empty()) {
        QMessageBox::information(this, "Align PCB layers",
                                 "Select an SVG, Gerber or drill layer to align.");
        return;
    }
    const SceneObject *preferred = targets.size() == 1 ? targets.front() : nullptr;
    if (preferred) {
        targets.clear();
        for (auto &object : m_objects)
            if (object->visible && object->isArtwork() && object->editable)
                targets.push_back(object.get());
    }
    if (targets.size() < 2) {
        QMessageBox::information(this, "Align PCB layers",
                                 "Import at least two SVG/Gerber/DRL layers to align them.");
        return;
    }
    const auto order = [preferred](const SceneObject *object) {
        return std::tuple{object->move.z(), object != preferred, object->type == SceneObjectType::Drill};
    };
    const auto *anchor = *std::min_element(targets.begin(), targets.end(),
        [&](const SceneObject *a, const SceneObject *b) { return order(a) < order(b); });
    const bool gerber_front_group = std::any_of(
        m_objects.begin(), m_objects.end(), [](const auto &object) {
            return object->visible && object->type == SceneObjectType::Gerber &&
                   object->pcb.auto_mirror && filenameSuggestsFrontMirror(object->path);
        });
    const bool mirror_x = anchor->mirror_x ||
                          usesAutomaticFrontMirror(*anchor, gerber_front_group);
    const QVector3D target_move = anchor->move;
    const QVector3D target_rotate(0.0f, 0.0f, anchor->rotate.z());
    const QVector3D target_scale(anchor->scale.x(), anchor->scale.x(), 1.0f);
    const bool target_mirror_y = anchor->mirror_y;
    // Each file has different contour bounds. Regenerate the preview from
    // the common PCB origin with the exact transform used for slicing.
    std::vector<SceneObject> previews;
    previews.reserve(targets.size());
    QSet<quint64> aligned_ids;
    for (const SceneObject *object : targets) {
        aligned_ids.insert(object->id);
        auto &preview = previews.emplace_back(*object);
        preview.move = target_move;
        preview.rotate = target_rotate;
        preview.scale = target_scale;
        preview.mirror_x = mirror_x;
        preview.mirror_y = target_mirror_y;
        preview.mirror_z = false;
        preview.pcb.auto_mirror &= mirror_x;
        if (!rebuildObject(preview, true))
            return;
    }
    recordHistory(false);
    // An explicit unmirror can turn off the automatic front-side group.
    // Preserve the effective mirror of layers outside this operation.
    if (gerber_front_group && !mirror_x &&
        std::none_of(m_objects.begin(), m_objects.end(), [&](const auto &object) {
            return !aligned_ids.contains(object->id) && object->visible &&
                   object->type == SceneObjectType::Gerber && object->pcb.auto_mirror &&
                   filenameSuggestsFrontMirror(object->path);
        })) {
        for (auto &object : m_objects)
            if (!aligned_ids.contains(object->id) && usesSharedPcbOrigin(*object) && object->pcb.auto_mirror)
                object->mirror_x = true;
    }
    for (std::size_t index = 0; index < targets.size(); ++index)
        *targets[index] = std::move(previews[index]);
    appendLog(QString("Snapped %1 PCB layers to %2.")
                  .arg(targets.size())
                  .arg(anchor->display_name));
    loadTransformControls();
    invalidateSlice(false);
    m_view->setArtwork(m_objects);
    refreshView(false);
}

void MainWindow::applySupportPreset(int index) {
    if (m_loading_controls || index == 0)
        return;
    const int first_custom = 1 + static_cast<int>(m_builtin_support_presets.size());
    const int add_index = first_custom + static_cast<int>(m_custom_support_presets.size());
    if (m_manual_edit && index >= add_index) {
        m_support_preset->setCurrentIndex(supportPresetIndexFor(m_manual_edit->model->supports));
        return;
    }
    if (index == add_index) { addSupportPreset(); return; }
    if (index == add_index + 1) { chooseSupportScript(); return; }
    SupportSettings support;
    if (index >= first_custom && index < add_index)
        support = m_custom_support_presets[index - first_custom].settings;
    else if (index > 0 && index < first_custom)
        support = m_builtin_support_presets[index - 1].settings;
    else
        return;
    if (m_manual_edit) {
        applyManualSupportProfile(support, true);
        return;
    }
    recordHistory(false);
    for (SceneObject *object : selectedModelEditTargets()) {
        object->supports = support;
        object->support_settings_revision = m_next_support_settings_revision++;
        updateAutomaticSupportLift(*object);
        syncLinkedCopies(*object);
    }
    m_default_supports = support;
    m_default_supports.manual.clear();
    m_default_supports.automatic_contacts.reset();
    applySupportSettingsToControls(support);
    refreshManualSupports();
    invalidateSlice();
    m_view->updateObjectTransforms(m_objects);
    const QSignalBlocker blocker(m_support_preset);
    m_support_preset->setCurrentIndex(index);
}

void MainWindow::applySupportSettingsToControls(const SupportSettings &support) {
    m_loading_controls = true;
    resetSupportControlLimits();
    m_support_enabled->setChecked(support.enabled);
    m_support_auto->setChecked(support.automatic);
    m_support_structure->setCurrentText(support.structure);
    m_support_shape->setCurrentText(support.shape);
    m_support_angle->setValue(support.angle);
    m_support_spacing->setValue(support.spacing);
    m_support_min_spacing->setValue(support.minimum_spacing);
    m_support_max_spacing->setValue(support.maximum_spacing);
    m_support_density->setValue(support.density);
        m_support_distribution->setCurrentText(support.distribution);
        m_support_seed->setValue(support.distribution_seed);
    m_support_auto_island->setChecked(support.auto_island_detection);
    m_support_island_area->setValue(support.island_size_threshold);
    m_support_tip_shape->setCurrentText(support.tip_shape);
    m_support_tip->setValue(support.tip);
    m_support_trunk->setValue(support.trunk);
    m_support_base->setValue(support.base);
    m_support_tip_height->setValue(support.tip_height);
    m_support_tip_angle->setValue(support.tip_angle);
    m_support_contact_offset->setValue(support.contact_offset);
    m_support_min_wall->setValue(support.minimum_wall_thickness);
    m_support_base_height->setValue(support.base_height);
    m_support_platform_thickness->setValue(support.platform_thickness);
    m_support_platform_outset->setValue(support.platform_outset);
    m_support_penetration->setValue(support.penetration);
    m_support_min_height->setValue(support.minimum_height);
    m_support_max_height->setValue(support.maximum_height);
    m_support_max_unsupported->setValue(support.maximum_unsupported_length);
    m_support_pillar_angle->setValue(support.pillar_angle);
    m_support_pillar_taper->setValue(support.pillar_taper);
    m_support_collision_clearance->setValue(support.collision_clearance);
    m_support_tree_enabled->setChecked(support.tree_enabled);
    m_support_branch_diameter->setValue(support.branch_diameter);
    m_support_branch_angle->setValue(support.branch_angle);
    m_support_branch_max_length->setValue(support.maximum_branch_length);
    m_support_branch_merge_distance->setValue(support.branch_merge_distance);
    m_support_auto_trunk_scaling->setChecked(support.auto_trunk_scaling);
    m_support_branch_max_distance->setValue(support.branch_max_distance);
    m_support_branch_max_children->setValue(support.branch_max_children);
    m_support_branch_max_trunk->setValue(support.branch_max_trunk);
    m_support_reinforcement->setChecked(support.reinforcement);
    m_support_reinforcement_pattern->setCurrentIndex(std::max(
        0, m_support_reinforcement_pattern->findData(support.reinforcement_pattern)));
    m_support_reinforcement_interval->setValue(support.reinforcement_interval);
    m_support_reinforcement_max_span->setValue(support.reinforcement_max_span);
    m_support_reinforcement_thickness->setValue(support.reinforcement_thickness);
    m_support_bracing_angle->setValue(support.bracing_angle);
    m_support_min_bracing_height->setValue(support.minimum_bracing_height);
    m_support_base_type->setCurrentText(support.base_type);
    {
        const int index = m_support_raft_shape->findData(support.raft_shape);
        m_support_raft_shape->setCurrentIndex(index < 0 ? 1 : index);
    }
    m_support_raft_bevel->setValue(support.raft_edge_bevel);
    m_support_peel_estimation->setChecked(support.peel_force_estimation);
    m_support_max_layer_area->setValue(support.maximum_layer_area);
    m_support_load_safety->setValue(support.load_safety_factor);
    m_support_adaptive_density->setChecked(support.adaptive_density);
    m_support_adaptive_diameter->setChecked(support.adaptive_diameter);
    m_support_center_balance->setChecked(support.center_load_balancing);
    m_support_detect_thin->setChecked(support.detect_thin_features);
    m_support_detect_suction->setChecked(support.detect_suction_cups);
    m_support_detect_bridges->setChecked(support.detect_unsupported_bridges);
    m_support_min_feature->setValue(support.minimum_feature_size);
    m_support_edge_reinforcement->setChecked(support.edge_reinforcement);
    m_support_avoid_visible->setChecked(support.avoid_visible_surfaces);
    m_support_validate_printability->setChecked(support.validate_printability);
    m_support_segments->setValue(support.segments);
    const WorkshopSupportSettings &w = support.workshop;
    m_support_angle->setValue(w.critical_angle);
    m_support_spacing->setValue(w.anchor_distance);
    m_support_contact_offset->setValue(w.border_offset);
    m_support_auto_island->setChecked(w.reinforce_lowest_points);
    m_support_min_spacing->setValue(w.lowest_anchor_distance);
    m_ws_reinforce_radius->setValue(w.reinforce_radius);
    m_ws_only_ground->setChecked(w.only_ground_supports);
    m_support_detect_suction->setChecked(w.support_inside_hollowed);
    m_support_penetration->setValue(w.top_distance_in_model);
    m_support_tip->setValue(w.top_width);
    m_ws_top_contact_width->setValue(w.top_contact_width);
    m_ws_top_ball_contact->setChecked(w.top_ball_contact);
    m_ws_top_ball_diameter->setValue(w.top_ball_diameter);
    m_support_tip_height->setValue(w.top_length);
    m_ws_top_tip_type->setCurrentIndex(std::max(0, m_ws_top_tip_type->findData(w.top_tip_type)));
    m_ws_bottom_distance->setValue(w.bottom_distance_in_model);
    m_ws_bottom_top_width->setValue(w.bottom_top_width);
    m_ws_bottom_contact_width->setValue(w.bottom_contact_width);
    m_ws_bottom_ball_contact->setChecked(w.bottom_ball_contact);
    m_ws_bottom_ball_diameter->setValue(w.bottom_ball_diameter);
    m_ws_bottom_length->setValue(w.bottom_length);
    m_ws_bottom_min_surface_angle->setValue(w.bottom_min_angle_to_surface);
    m_ws_bottom_max_vertical_angle->setValue(w.bottom_max_angle_to_vertical);
    m_ws_small_pillar_height->setValue(w.max_small_pillar_height);
    m_ws_small_pillar_width->setValue(w.small_pillar_width);
    m_ws_remove_short->setChecked(w.remove_short_supports);
    m_ws_short_length->setValue(w.short_support_length);
    m_ws_platform_connection->setChecked(w.platform_connection_enabled);
    m_ws_platform_height->setValue(w.platform_connection_height);
    m_ws_platform_radius->setValue(w.platform_connection_radius);
    m_ws_platform_slope->setValue(w.platform_connection_slope);
    m_support_segments->setValue(w.polygon_edge_number);
    m_support_branch_max_children->setValue(w.max_branch_number);
    m_support_branch_diameter->setValue(w.branch_top_width);
    m_ws_branch_bottom_width->setValue(w.branch_bottom_width);
    m_support_trunk->setValue(w.trunk_top_width);
    m_support_branch_max_trunk->setValue(w.trunk_bottom_width);
    m_support_branch_angle->setValue(w.branch_min_angle);
    m_support_branch_merge_distance->setValue(w.branch_max_start_height);
    m_support_reinforcement->setChecked(w.cross_connection_enabled);
    m_support_min_bracing_height->setValue(w.cross_start_height);
    m_support_reinforcement_thickness->setValue(w.cross_width);
    m_support_bracing_angle->setValue(w.cross_angle);
    m_support_reinforcement_interval->setValue(w.cross_interval);
    m_ws_base_enabled->setChecked(w.base_plate_enabled);
    m_support_platform_outset->setValue(w.base_plate_offset);
    m_support_platform_thickness->setValue(w.base_plate_height);
    m_ws_base_slope->setValue(w.base_plate_slope);
    m_support_raft_shape->setCurrentIndex(std::max(0, m_support_raft_shape->findData(w.base_plate_type)));
    m_ws_base_perforation->setChecked(w.base_perforation_enabled);
    m_ws_hole_radius->setValue(w.base_hole_radius);
    m_ws_hole_interval->setValue(w.base_hole_interval);
    m_ws_hole_edges->setValue(w.base_hole_edge_number);
    m_ws_honeycomb->setChecked(w.honeycomb_perforation);
    m_support_collision_clearance->setValue(w.min_spacing_from_model);
    m_support_max_unsupported->setValue(w.max_offset_from_contact);
    m_support_pillar_taper->setValue(w.auto_reduction_scale);
    m_support_min_wall->setValue(w.min_contact_width);
    m_ws_thin_wall_scale->setValue(w.thin_wall_distance_scale);
    m_ws_thin_wall_min_distance->setValue(w.thin_wall_min_distance);
    m_ws_self_support_offset->setValue(w.self_support_offset);
    m_ws_lowest_surface_offset->setValue(w.lowest_surface_self_support_offset);
    m_ws_min_line_length->setValue(w.min_support_line_length);
    m_support_island_area->setValue(w.min_overhang_area);
    m_ws_min_lowest_surface->setValue(w.min_lowest_surface);
    m_support_auto_trunk_scaling->setChecked(w.reinforce_single_support);
    m_support_branch_max_distance->setValue(w.reinforce_single_support_height);
    m_support_reinforcement_max_span->setValue(w.reinforce_single_support_spacing);
    m_loading_controls = false;
    m_support_density->setToolTip("Target contacts per cm² of projected downward surface. Pitch = sqrt(100 / density) mm, limited by spacing. Mandatory islands are additional.");
    m_support_contact_offset->setToolTip("Minimum distance from the boundary of eligible downward surfaces. Internal STL triangle seams are ignored. Mandatory island contacts can override this inset.");
    m_support_penetration->setToolTip("Signed tip depth, -1 to +1 mm. Positive overlaps the model; negative deliberately leaves a gap.");
    m_support_structure->setToolTip("Straight: one unbranched load-bearing shaft per contact. Branch: shared trunks and rounded tree nodes.");
    m_support_distribution->setToolTip("Uniform: regular physical lattice. Random: seeded jitter of the same density cells; repeated slices with the same seed are reproducible.");
    m_support_preset->setToolTip(
        "Select a profile or import a Photon Workshop .pwss support script.");
    enforceSupportConstraints();
    updateSupportControlVisibility();
}

void MainWindow::enforceSupportConstraints(QWidget *changed) {
    if (!m_support_tip || (m_loading_controls && changed))
        return;
    const bool previous_loading = m_loading_controls;
    m_loading_controls = true;

    if (changed == m_support_tip && m_support_tip->value() > m_ws_top_contact_width->value())
        m_ws_top_contact_width->setValue(m_support_tip->value());
    if (changed == m_ws_top_contact_width &&
        m_ws_top_contact_width->value() < m_support_tip->value())
        m_support_tip->setValue(m_ws_top_contact_width->value());
    if (changed == m_ws_bottom_top_width &&
        m_ws_bottom_top_width->value() > m_ws_bottom_contact_width->value())
        m_ws_bottom_contact_width->setValue(m_ws_bottom_top_width->value());
    if (changed == m_ws_bottom_contact_width &&
        m_ws_bottom_contact_width->value() < m_ws_bottom_top_width->value())
        m_ws_bottom_top_width->setValue(m_ws_bottom_contact_width->value());
    if (changed == m_support_branch_diameter &&
        m_support_branch_diameter->value() > m_ws_branch_bottom_width->value())
        m_ws_branch_bottom_width->setValue(m_support_branch_diameter->value());
    if (changed == m_ws_branch_bottom_width &&
        m_ws_branch_bottom_width->value() < m_support_branch_diameter->value())
        m_support_branch_diameter->setValue(m_ws_branch_bottom_width->value());
    if (changed == m_support_trunk &&
        m_support_trunk->value() > m_support_branch_max_trunk->value())
        m_support_branch_max_trunk->setValue(m_support_trunk->value());
    if (changed == m_support_branch_max_trunk &&
        m_support_branch_max_trunk->value() < m_support_trunk->value())
        m_support_trunk->setValue(m_support_branch_max_trunk->value());
    if (!m_ws_platform_connection->isChecked())
        m_support_base->setValue(m_support_branch_max_trunk->value());
    else
        m_support_base->setValue(std::max(m_support_branch_max_trunk->value(),
                                          platformTopDiameter(m_ws_platform_radius->value(),
                                              m_ws_platform_height->value(), m_ws_platform_slope->value())));

    // Resolve programmatic transitions first, then publish hard spin-box
    // bounds. Keyboard entry and mouse-wheel stepping can no longer construct
    // tip > branch > base or min-height > max-height configurations.
    if (changed == m_support_tip && m_support_tip->value() > m_support_trunk->value())
        m_support_trunk->setValue(m_support_tip->value());
    if (changed == m_support_trunk) {
        if (m_support_tip->value() > m_support_trunk->value())
            m_support_tip->setValue(m_support_trunk->value());
        if (m_support_trunk->value() > m_support_base->value())
            m_support_base->setValue(m_support_trunk->value());
    }
    if (changed == m_support_base && m_support_trunk->value() > m_support_base->value()) {
        m_support_trunk->setValue(m_support_base->value());
        m_support_tip->setValue(std::min(m_support_tip->value(), m_support_trunk->value()));
    }
    if (m_support_branch_max_trunk->value() < m_support_trunk->value())
        m_support_branch_max_trunk->setValue(m_support_trunk->value());
    if (changed == m_support_min_height &&
        m_support_min_height->value() > m_support_max_height->value())
        m_support_max_height->setValue(m_support_min_height->value());
    if (changed == m_support_max_height &&
        m_support_max_height->value() < m_support_min_height->value())
        m_support_min_height->setValue(m_support_max_height->value());
    if (changed == m_support_min_spacing &&
        m_support_min_spacing->value() > m_support_max_spacing->value())
        m_support_max_spacing->setValue(m_support_min_spacing->value());
    if (changed == m_support_max_spacing &&
        m_support_max_spacing->value() < m_support_min_spacing->value())
        m_support_min_spacing->setValue(m_support_max_spacing->value());
    if (m_support_branch_diameter->value() < m_support_tip->value())
        m_support_branch_diameter->setValue(m_support_tip->value());
    if (m_support_branch_diameter->value() > m_support_branch_max_trunk->value())
        m_support_branch_max_trunk->setValue(m_support_branch_diameter->value());
    if (changed == m_support_raft_bevel &&
        m_support_raft_bevel->value() > m_support_platform_thickness->value())
        m_support_platform_thickness->setValue(m_support_raft_bevel->value());
    if (changed == m_support_platform_thickness &&
        m_support_raft_bevel->value() > m_support_platform_thickness->value())
        m_support_raft_bevel->setValue(m_support_platform_thickness->value());

    m_support_tip->setRange(0.05, m_support_trunk->value());
    m_support_trunk->setRange(m_support_tip->value(), m_support_branch_max_trunk->value());
    m_support_base->setRange(m_support_trunk->value(), 50.0);
    m_support_branch_max_trunk->setRange(
        std::max(m_support_trunk->value(), m_support_branch_diameter->value()), 10.0);
    m_support_min_height->setRange(0.0, m_support_max_height->value());
    m_support_max_height->setRange(std::max(0.01, m_support_min_height->value()), 1000.0);
    m_support_min_spacing->setRange(0.1, m_support_max_spacing->value());
    m_support_max_spacing->setRange(m_support_min_spacing->value(), 100.0);
    m_support_branch_diameter->setRange(m_support_tip->value(),
                                        m_support_branch_max_trunk->value());
    m_support_raft_bevel->setRange(0.0, m_support_platform_thickness->value());
    m_ws_top_contact_width->setMinimum(m_support_tip->value());
    m_ws_bottom_contact_width->setMinimum(m_ws_bottom_top_width->value());
    m_ws_branch_bottom_width->setMinimum(m_support_branch_diameter->value());
    m_support_branch_max_trunk->setMinimum(m_support_trunk->value());
    m_support_min_wall->setMaximum(m_ws_top_contact_width->value());
    m_loading_controls = previous_loading;
}

void MainWindow::updateSupportControlVisibility() {
    if (!m_support_form || !m_support_shape)
        return;
    const auto show = [this](QWidget *field, bool visible) {
        // Legacy fields are retained for loading older project files.  A
        // widget which is not attached to one of the visible Workshop forms
        // has no parent; calling show() on it creates the tiny floating editor
        // windows which used to appear after toggling support options.
        for (QFormLayout *form : m_support_forms) {
            if (QWidget *label = form->labelForField(field)) {
                field->setVisible(visible);
                label->setVisible(visible);
                return;
            }
        }
    };
    const bool branch = m_support_tree_enabled->isChecked() &&
                        m_support_structure->currentText() != "straight";
    for (QWidget *field : {static_cast<QWidget *>(m_support_branch_diameter),
                           static_cast<QWidget *>(m_support_branch_angle),
                           static_cast<QWidget *>(m_support_branch_max_length),
                           static_cast<QWidget *>(m_support_branch_merge_distance),
                           static_cast<QWidget *>(m_support_branch_max_distance),
                           static_cast<QWidget *>(m_support_branch_max_children),
                           static_cast<QWidget *>(m_support_branch_max_trunk),
                           static_cast<QWidget *>(m_support_auto_trunk_scaling)})
        show(field, branch);
    const bool reinforcement = m_support_reinforcement->isChecked();
    for (QWidget *field : {static_cast<QWidget *>(m_support_reinforcement_pattern),
                           static_cast<QWidget *>(m_support_reinforcement_interval),
                           static_cast<QWidget *>(m_support_reinforcement_max_span),
                           static_cast<QWidget *>(m_support_reinforcement_thickness),
                           static_cast<QWidget *>(m_support_bracing_angle),
                           static_cast<QWidget *>(m_support_min_bracing_height)})
        show(field, reinforcement);
    const bool raft = m_ws_base_enabled->isChecked();
    for (QWidget *field : {static_cast<QWidget *>(m_support_platform_thickness),
                           static_cast<QWidget *>(m_support_platform_outset),
                           static_cast<QWidget *>(m_support_raft_shape),
                           static_cast<QWidget *>(m_support_raft_bevel)})
        show(field, raft);
    show(m_ws_base_slope, raft);
    const bool minimum_area = m_support_raft_shape->currentData().toString() == "minimum_area";
    show(m_ws_base_perforation, raft && !minimum_area);
    const bool holes = raft && !minimum_area && m_ws_base_perforation->isChecked();
    m_ws_honeycomb->setEnabled(holes && m_ws_hole_edges->value() == 6 && firstSelectedModel());
    for (QWidget *field : {static_cast<QWidget *>(m_ws_hole_radius),
                           static_cast<QWidget *>(m_ws_hole_interval),
                           static_cast<QWidget *>(m_ws_hole_edges)})
        show(field, holes);
    show(m_ws_top_ball_diameter, m_ws_top_ball_contact->isChecked());
    show(m_ws_bottom_ball_diameter, m_ws_bottom_ball_contact->isChecked());
    show(m_ws_short_length, m_ws_remove_short->isChecked());
    const bool platform_connection = m_ws_platform_connection->isChecked();
    for (QWidget *field : {static_cast<QWidget *>(m_ws_platform_height),
                           static_cast<QWidget *>(m_ws_platform_radius),
                           static_cast<QWidget *>(m_ws_platform_slope)})
        show(field, platform_connection);
    const bool reinforce_single = m_support_auto_trunk_scaling->isChecked();
    show(m_support_branch_max_distance, reinforce_single);
    show(m_support_reinforcement_max_span, reinforce_single);
    show(m_ws_only_ground, !m_manual_edit);
    show(m_support_min_spacing, m_support_auto_island->isChecked());
    show(m_ws_reinforce_radius, m_support_auto_island->isChecked());
    show(m_support_tip_angle, m_support_tip_shape->currentText() != "sphere");
    show(m_support_seed, m_support_distribution->currentText() == "random");
    const bool load_analysis = m_support_peel_estimation->isChecked();
    show(m_support_max_layer_area, load_analysis);
    show(m_support_load_safety, load_analysis);
    for (QWidget *field : {m_ws_self_support_offset, m_ws_lowest_surface_offset,
                           m_ws_min_line_length, m_support_island_area, m_ws_min_lowest_surface})
        show(field, !m_manual_edit);
    m_simplified_support_heading->setVisible(!m_manual_edit);
}

double MainWindow::automaticSupportLift(const SceneObject &object, bool preview) const {
    const SupportSettings &supports = object.supports;
    const bool automatic_contacts = supports.automatic &&
        (!supports.automatic_contacts || !supports.automatic_contacts->empty());
    if (!object.isModel() ||
        (!preview && (!supports.enabled || (!automatic_contacts && supports.manual.empty()))))
        return 0.0;

    // Z=0 is the explicit Auto sentinel. Any user-supplied offset is an
    // absolute placement request and must not be topped up after regeneration.
    if (std::abs(object.move.z()) > 1.0e-6f)
        return 0.0;

    const double contact_clearance =
        std::max(supports.tip * 0.5, supports.collision_clearance);
    const bool tree = supports.tree_enabled && supports.structure != "straight";
    const double trunk_collision_radius = tree
        ? supports.branch_max_trunk * 0.5 + contact_clearance
        : supports.trunk * 0.5 + contact_clearance;
    const double layer_height = m_layer_height ? m_layer_height->value()
                                                : supports.layer_height;
    const double geometry_clearance = supports.base_height + supports.trunk +
        std::max(supports.tip_height, trunk_collision_radius) + layer_height;
    const double foundation = supports.base_type == "raft"
        ? supports.platform_thickness
        : 0.0;
    const double clearance = foundation + std::max(supports.minimum_height, geometry_clearance);
    return supports.workshop_enabled ? std::max(5.0, clearance) : clearance;
}

void MainWindow::updateAutomaticSupportLift(SceneObject &object) {
    object.live_lift = automaticSupportLift(object);
}


int MainWindow::supportPresetIndexFor(const SupportSettings &support) const {
    const int current = m_support_preset->currentIndex();
    const int first_custom = 1 + static_cast<int>(m_builtin_support_presets.size());
    if (current >= first_custom && current - first_custom < static_cast<int>(m_custom_support_presets.size()) &&
        sameSupportSettings(support, m_custom_support_presets[current - first_custom].settings))
        return current;
    for (int i = 0; i < static_cast<int>(m_builtin_support_presets.size()); ++i)
        if (sameSupportSettings(support, m_builtin_support_presets[i].settings))
            return i + 1;
    for (int i = 0; i < static_cast<int>(m_custom_support_presets.size()); ++i)
        if (sameSupportSettings(support, m_custom_support_presets[i].settings))
            return first_custom + i;
    if (support.workshop_enabled) {
        const auto profile = workshopSupportJson(support.workshop);
        for (int i = 0; i < static_cast<int>(m_builtin_support_presets.size()); ++i) {
            const auto &preset = m_builtin_support_presets[i];
            if (sameWorkshopProfile(profile, workshopSupportJson(preset.settings.workshop)) ||
                sameWorkshopProfile(profile, preset.archived_profile))
                return i + 1;
        }
    }
    return 0;
}

void MainWindow::refreshSupportPresetCombo(const QString &selected_name) {
    const QString wanted = selected_name.isEmpty() ? m_support_preset->currentText() : selected_name;
    const QSignalBlocker blocker(m_support_preset);
    m_support_preset->clear();
    m_support_preset->addItem("Custom");
    for (const auto &preset : m_builtin_support_presets)
        m_support_preset->addItem(preset.name);
    for (const auto &preset : m_custom_support_presets)
        m_support_preset->addItem(preset.name);
    m_support_preset->addItem("+ Add new preset");
    m_support_preset->addItem("Import .pwss…");
    m_support_preset->setCurrentIndex(std::max(0, m_support_preset->findText(wanted)));
}

void MainWindow::addSupportPreset() {
    SceneObject *model = firstSelectedModel();
    if (!model) {
        m_support_preset->setCurrentIndex(supportPresetIndexFor(m_default_supports));
        return;
    }
    bool accepted = false;
    QString name = QInputDialog::getText(this, "New support preset", "Preset name:",
                                         QLineEdit::Normal, {}, &accepted)
                       .trimmed();
    if (!accepted || name.isEmpty()) {
        const QSignalBlocker blocker(m_support_preset);
        m_support_preset->setCurrentIndex(supportPresetIndexFor(model->supports));
        return;
    }
    const bool duplicate = std::any_of(
        m_custom_support_presets.begin(), m_custom_support_presets.end(),
        [&name](const NamedSupportPreset &preset) {
            return preset.name.compare(name, Qt::CaseInsensitive) == 0;
        });
    if (duplicate || m_support_preset->findText(name, Qt::MatchFixedString) >= 0) {
        QMessageBox::warning(this, "New support preset",
                             "A preset with this name already exists.");
        const QSignalBlocker blocker(m_support_preset);
        m_support_preset->setCurrentIndex(supportPresetIndexFor(model->supports));
        return;
    }
    m_custom_support_presets.push_back({name, model->supports});
    refreshSupportPresetCombo(name);
    saveSettings();
    appendLog("Saved support preset: " + name);
}

void MainWindow::chooseSupportScript() {
    const auto *model = firstSelectedModel();
    m_support_preset->setCurrentIndex(supportPresetIndexFor(model ? model->supports
                                                                 : m_default_supports));
    const QString path = QFileDialog::getOpenFileName(
        this, "Import support script", QString(), "Photon Workshop support script (*.pwss)");
    if (!path.isEmpty())
        importPaths({path});
}

bool MainWindow::importSupportScript(const QString &path, QString &error) {
    QFile file(path);
    if (!file.open(QIODevice::ReadOnly)) {
        error = file.errorString();
        return false;
    }
    const auto document = supportEngineScript(file.read(2 * 1024 * 1024 + 1));
    const auto profiles = document.array();
    if (profiles.isEmpty()) {
        error = document.object().value("error").toString("Invalid Photon Workshop support script.");
        return false;
    }
    qsizetype profile = 0;
    if (profiles.size() > 1 && !m_non_interactive) {
        QStringList names;
        for (const auto &value : profiles)
            names.append(value.toObject().value("name").toString());
        bool accepted = false;
        const QString chosen = QInputDialog::getItem(this, "Import support script",
            "Profile", names, 0, false, &accepted);
        if (!accepted)
            return false;
        profile = names.indexOf(chosen);
        if (profile < 0)
            return false;
    }
    const QString stem = QFileInfo(path).completeBaseName();
    QString name = stem;
    for (int suffix = 1; m_support_preset->findText(name, Qt::MatchFixedString) >= 0; ++suffix)
        name = stem + "_" + QString::number(suffix);
    const auto settings = profiles.at(profile).toObject().value("settings").toObject();
    m_custom_support_presets.push_back({name, supportFromJson(settings)});
    refreshSupportPresetCombo();
    saveSettings();
    appendLog("Imported support preset: " + name);
    return true;
}

void MainWindow::deleteCurrentSupportPreset() {
    const int custom_index = m_support_preset->currentIndex() - 1 - static_cast<int>(m_builtin_support_presets.size());
    if (custom_index < 0 ||
        custom_index >= static_cast<int>(m_custom_support_presets.size()))
        return;
    const QString name = m_custom_support_presets[custom_index].name;
    m_custom_support_presets.erase(m_custom_support_presets.begin() + custom_index);
    refreshSupportPresetCombo();
    if (SceneObject *model = firstSelectedModel())
        m_support_preset->setCurrentIndex(supportPresetIndexFor(model->supports));
    saveSettings();
    appendLog("Deleted support preset: " + name);
}

QStringList MainWindow::pcbSources() const {
    QStringList sources;
    bool front = false;
    for (const auto &object : m_objects) {
        if (!object->visible || !usesSharedPcbOrigin(*object))
            continue;
        sources.append(object->sourcePath());
        front |= object->type == SceneObjectType::Gerber && object->pcb.auto_mirror &&
                 filenameSuggestsFrontMirror(object->path);
    }
    sources.removeDuplicates();
    sources.sort();
    // Source paths are absolute. An empty entry records the front-side mirror.
    if (front)
        sources.prepend(QString());
    return sources;
}

SceneObject *MainWindow::linkedSource(SceneObject &object) const {
    if (object.copy_source_id)
        for (const auto &candidate : m_objects)
            if (candidate->id == object.copy_source_id)
                return candidate.get();
    return &object;
}

std::vector<SceneObject *> MainWindow::selectedEditRepresentatives(bool visible_only) {
    std::vector<SceneObject *> representatives;
    QSet<quint64> sources;
    for (auto *object : selectedObjects()) {
        if (!object->editable || (visible_only && !object->visible))
            continue;
        const auto id = object->copy_source_id ? object->copy_source_id : object->id;
        if (!sources.contains(id)) {
            sources.insert(id);
            representatives.push_back(object);
        }
    }
    return representatives;
}

std::vector<SceneObject *> MainWindow::selectedModelEditTargets() {
    if (m_manual_edit)
        return {m_manual_edit->model};
    std::vector<SceneObject *> targets;
    for (auto *representative : selectedEditRepresentatives())
        if (representative->isModel())
            targets.push_back(linkedSource(*representative));
    return targets;
}

bool MainWindow::moveModelXY(SceneObject &object, const QVector2D &delta) {
    if (!std::isfinite(delta.x()) || !std::isfinite(delta.y()))
        return true;
    const auto previous = object.move.toVector2D();
    const auto requested = previous + delta;
    auto bounded = requested;
    const auto dimensions = object.model_linear_transform
        ? object.model_linear_maximum - object.model_linear_minimum
        : object.visual.maximum - object.visual.minimum;
    for (int axis = 0; axis < 2; ++axis) {
        const float limit = std::max(0.0f, (float(m_zone[axis]->value()) - dimensions[axis]) * 0.5f);
        bounded[axis] = std::clamp(requested[axis], -limit, limit);
    }
    if (bounded == previous)
        return bounded != requested;
    if (!object.support_source_xy && (!object.supports.manual.empty() || object.supports.automatic_contacts)) {
        object.support_source_xy = object.move.toVector2D();
        for (auto &copy : m_objects)
            if (copy->copy_source_id == object.id)
                copy->support_source_xy = object.support_source_xy;
    }
    object.move.setX(bounded.x());
    object.move.setY(bounded.y());
    object.updateModelTransform();
    return bounded != requested;
}

void MainWindow::setLocalModelYaw(SceneObject &object, float yaw) {
    if (yaw == object.rotate.z())
        return;
    if (object.copy_source_id) {
        object.copy_yaw_offset = yaw - linkedSource(object)->rotate.z();
    } else {
        // Keep every other instance at its current absolute angle.
        for (auto &copy : m_objects)
            if (copy->copy_source_id == object.id)
                copy->copy_yaw_offset = copy->rotate.z() - yaw;
    }
    object.rotate.setZ(yaw);
}

void MainWindow::syncLinkedCopy(SceneObject &copy, const SceneObject &source,
                               std::optional<QVector2D> source_origin_delta) {
    const float yaw = copy.copy_yaw_offset;
    const auto pattern_cell = copy.pattern_cell;
    const auto placement = copy.move;
    const auto origin = copy.display_transform.column(3).toVector2D();
    const auto id = copy.id;
    const auto name = copy.display_name;
    const bool visible = copy.visible;
    const bool selected = copy.selected;
    const bool keep_rotated_bounds = yaw != 0.0f &&
        copy.visual.model_vertices.constData() == source.visual.model_vertices.constData();
    const auto linear = copy.model_linear_transform;
    const auto minimum = copy.model_linear_minimum;
    const auto maximum = copy.model_linear_maximum;
    // Qt's implicitly shared buffers retain their allocation across instances.
    copy = source;
    copy.id = id;
    copy.copy_source_id = source.id;
    copy.pattern = {};
    copy.pattern_cell = pattern_cell;
    copy.copy_yaw_offset = yaw;
    const float rotation = source.rotate.z() + yaw;
    copy.rotate.setZ(std::abs(rotation) <= 360.0f ? rotation : std::fmod(rotation, 360.0f));
    copy.display_name = name;
    copy.visible = visible;
    copy.selected = selected;
    copy.move = placement;
    copy.move.setZ(source.move.z());
    copy.support_source_xy = source.support_source_xy.value_or(source.live_valid
        ? source.live_source_xy.value_or(source.live_requested_xy) : source.move.toVector2D());
    if (keep_rotated_bounds) {
        copy.model_linear_transform = linear;
        copy.model_linear_minimum = minimum;
        copy.model_linear_maximum = maximum;
    }
    copy.updateModelTransform();
    if (source_origin_delta) {
        // Changes to the local origin follow the orientation of each instance.
        const auto displacement = copy.placementFrom(source)
            .mapVector(QVector3D(*source_origin_delta));
        copy.move += QVector3D(origin - copy.display_transform.column(3).toVector2D()) + displacement;
        copy.updateModelTransform();
    }
}

void MainWindow::syncLinkedCopies(const SceneObject &source, std::optional<QVector2D> source_origin_delta) {
    for (auto &copy : m_objects)
        if (copy->copy_source_id == source.id)
            syncLinkedCopy(*copy, source, source_origin_delta);
}

bool MainWindow::breakCopyLink(SceneObject &object) {
    if (!object.copy_source_id)
        return false;
    // Keep the immutable mesh and current support reference for planar edits.
    object.copy_source_id = 0;
    object.pattern_cell = {};
    object.copy_yaw_offset = 0.0f;
    return true;
}

// Keep the grid anchored to its first surviving pattern member, even if an
// unrelated Ctrl+V copy appears earlier in the Parts list.
void MainWindow::promoteLinkedCopy(SceneObject &source, bool deleting) {
    SceneObject *next = nullptr;
    int columns = 1;
    for (const auto &candidate : m_objects) {
        if (candidate->copy_source_id != source.id || (deleting && candidate->selected))
            continue;
        const auto cell = candidate->pattern_cell;
        columns = std::max(columns, cell.x() + 1);
        const auto order = [](QPoint p) { return std::pair{p.y(), p.x()}; };
        if (!next || (!cell.isNull() &&
                      (next->pattern_cell.isNull() || order(cell) < order(next->pattern_cell))))
            next = candidate.get();
    }
    if (!next)
        return;

    const float yaw = next->copy_yaw_offset;
    const auto first = next->pattern_cell;
    breakCopyLink(*next);
    next->pattern = std::exchange(source.pattern, std::nullopt);
    for (auto &copy : m_objects) {
        if (copy->copy_source_id != source.id)
            continue;
        copy->copy_source_id = next->id;
        copy->copy_yaw_offset -= yaw;
        if (!copy->pattern_cell.isNull() && !(deleting && copy->selected)) {
            // Wrap earlier columns in later rows without moving any objects.
            const auto cell = copy->pattern_cell - first;
            copy->pattern_cell = QPoint((cell.x() + columns) % columns, cell.y());
        }
    }
    if (!deleting)
        return;
    for (auto &item : m_object_clipboard)
        if (item.copy_source_id == source.id || item.id == source.id) {
            item.copy_source_id = next->id;
            item.copy_yaw_offset -= yaw;
        }
    syncLinkedCopies(*next);
}

QString MainWindow::partListName(const SceneObject &object) const {
    if (object.isModel() && std::any_of(m_objects.begin(), m_objects.end(), [&](const auto &copy) {
            return copy->copy_source_id == object.id;
        }))
        return "(s) " + object.display_name;
    return object.display_name;
}

void MainWindow::copySelectedObjects(bool cut) {
    if (m_busy_depth > 0)
        return;
    std::vector<SceneObject> copied;
    std::vector<int> indices;
    for (int index = 0; index < int(m_objects.size()); ++index) {
        const auto &object = *m_objects[index];
        if (object.selected && object.editable) {
            copied.push_back(object);
            indices.push_back(index);
        }
    }
    if (copied.empty())
        return;
    m_object_clipboard = std::move(copied);
    m_clipboard_pcb_sources = pcbSources();
    m_view->cacheClipboardRanges(indices);
    if (cut)
        deleteSelection(true);
}

void MainWindow::pasteObjects(const QPointF &position) {
    if (m_busy_depth > 0 || m_object_clipboard.empty())
        return;
    QRectF group;
    for (const auto &object : m_object_clipboard)
        group = group.united(QRectF(object.visual.minimum.toPointF(), object.visual.maximum.toPointF()));
    const auto center = group.center();
    const QVector3D shift(m_view->platePositionAt(position).value_or(center) - center);
    const auto pcb_before = pcbSources();

    recordHistory(false);
    for (auto &object : m_objects)
        object->selected = false;
    std::vector<int> indices;
    bool pasted_pcb = false;
    bool clipboard_geometry_matches = true;
    for (auto &source : m_object_clipboard) {
        auto copy = std::make_unique<SceneObject>(source);
        copy->pattern = {};
        copy->pattern_cell = {};
        copy->id = m_next_object_id++;
        copy->selected = true;
        if (copy->isModel()) {
            const auto found = std::find_if(m_objects.begin(), m_objects.end(), [&](const auto &item) {
                return item->id == (source.copy_source_id ? source.copy_source_id : source.id);
            });
            if (found != m_objects.end()) {
                const auto &root = *linkedSource(**found);
                copy->copy_source_id = root.id;
                copy->copy_yaw_offset = copy->rotate.z() - root.rotate.z();
                clipboard_geometry_matches &= source.visual.model_vertices.constData() ==
                    root.visual.model_vertices.constData();
            } else {
                copy->copy_source_id = 0;
                const float yaw = copy->copy_yaw_offset;
                copy->copy_yaw_offset = 0.0f;
                const quint64 missing_source = source.copy_source_id ? source.copy_source_id : source.id;
                for (auto &item : m_object_clipboard)
                    if ((item.copy_source_id ? item.copy_source_id : item.id) == missing_source) {
                        item.copy_source_id = copy->id;
                        item.copy_yaw_offset -= yaw;
                    }
            }
            if (!copy->support_source_xy && (copy->supports.enabled || !copy->supports.manual.empty())) {
                copy->support_source_xy = source.live_valid
                    ? source.live_source_xy.value_or(source.live_requested_xy)
                    : source.move.toVector2D();
            }
            if (!copy->live_valid && copy->supports.enabled)
                copy->live_dirty = true;
        }
        if (copy->isModel()) {
            moveModelXY(*copy, shift.toVector2D());
        } else {
            copy->move += shift;
            transformVisual(*copy, static_cast<int>(PrintView::GizmoMode::Move), shift);
        }
        constrainModelZ(*copy);
        pasted_pcb |= copy->visible && usesSharedPcbOrigin(*copy);
        indices.push_back(int(m_objects.size()));
        if (copy->copy_source_id)
            syncLinkedCopy(*copy, *linkedSource(*copy));
        m_objects.push_back(std::move(copy));
    }
    invalidateSlice(false);
    refreshObjectList();
    const auto pcb_after = pcbSources();
    if ((!pcb_before.isEmpty() && pcb_before != pcb_after) ||
        (pasted_pcb && m_clipboard_pcb_sources != pcb_after)) {
        rebuildArtworkPreviews(true);
    } else if (clipboard_geometry_matches && m_view->appendClipboardInstances(m_objects)) {
        refreshView(false);
    } else {
        refreshView();
        m_view->cacheClipboardRanges(indices);
    }
    m_move_action->trigger();
    refreshPropertyPanels();
    m_view->setFocus();
}

void MainWindow::deleteSelection(bool clipboard_cut) {
    if (m_busy_depth > 0 || m_manual_edit)
        return;
    const auto removing = [clipboard_cut](const auto &object) {
        return object->selected && (!clipboard_cut || object->editable);
    };
    if (std::none_of(m_objects.begin(), m_objects.end(), removing))
        return;
    recordHistory(false);
    const bool removing_pcb_layer = std::any_of(
        m_objects.begin(), m_objects.end(), [&](const auto &object) {
            return removing(object) && object->visible && usesSharedPcbOrigin(*object);
        });
    const auto pcb_before = removing_pcb_layer ? pcbSources() : QStringList{};
    std::vector<int> index_map;
    index_map.reserve(m_objects.size());
    int index = 0;
    for (const auto &object : m_objects)
        index_map.push_back(removing(object) ? -1 : index++);
    const bool deleting_imported_job = std::any_of(
        m_objects.begin(), m_objects.end(), [&](const auto &object) {
            return removing(object) && object->type == SceneObjectType::PrintJob &&
                   object->path == m_imported_pwsz_path;
        });
    for (const auto &source : m_objects) {
        if (source->copy_source_id || !removing(source))
            continue;
        promoteLinkedCopy(*source, true);
    }
    m_objects.erase(std::remove_if(m_objects.begin(), m_objects.end(), removing), m_objects.end());
    if (deleting_imported_job) {
        const QString deleted_path = m_imported_pwsz_path;
        m_imported_pwsz_path.clear();
        m_imported_pwsz_is_pcb = false;
        m_imported_pwsz_exposure = 0.0;
        const auto previous = std::find_if(
            m_objects.rbegin(), m_objects.rend(), [](const auto &object) {
                return object->type == SceneObjectType::PrintJob;
            });
        if (previous != m_objects.rend()) {
            m_imported_pwsz_path = (*previous)->path;
            m_imported_pwsz_is_pcb = (*previous)->visual.layers.size() == 1;
            m_imported_pwsz_exposure = (*previous)->pcb.exposure;
            m_slice_output_path = m_imported_pwsz_path;
        } else if (m_slice_output_path == deleted_path) {
            m_slice_output_path.clear();
        }
    }
    refreshObjectList();
    m_view->removeObjectInstances(index_map);
    invalidateSlice(false);
    if (removing_pcb_layer) {
        const auto pcb_after = pcbSources();
        if (!pcb_after.isEmpty() && pcb_before != pcb_after) {
            m_view->updateObjectTransforms(m_objects);
            updateArtworkPreviews(true);
            m_view->setArtwork(m_objects);
        }
    }
    refreshView(false);
    refreshPropertyPanels();
}

void MainWindow::autoLayout(const QString &title) {
    if (m_busy_depth > 0 || m_slice_running)
        return;
    std::vector<SceneObject *> objects;
    for (auto &object : m_objects)
        if (object->editable && object->visible)
            objects.push_back(object.get());
    if (objects.empty())
        return;

    const PlatformLayoutOptions options{
        {m_zone[0]->value(), m_zone[1]->value()}, m_layout_spacing->value(),
        m_layout_margin->value(), m_layout_rotation_step->value(),
        m_layout_order->currentIndex() == 1,
        static_cast<LayoutStartPosition>(m_layout_start_position->currentData().toInt())};
    QApplication::setOverrideCursor(Qt::WaitCursor);
    const auto placements = layoutPlatform(objects, options);
    QApplication::restoreOverrideCursor();
    if (!placements) {
        QMessageBox::warning(this, title,
                             "No layout was found on the current platform with these settings.");
        return;
    }

    bool changed = false;
    for (std::size_t index = 0; index < objects.size(); ++index) {
        auto &object = *objects[index];
        const auto &placement = (*placements)[index];
        const auto pivot = layoutPivot(object);
        const QVector2D delta(placement.pivot - pivot);
        if (placement.rotation == 0 && delta.lengthSquared() < 1e-8f)
            continue;
        if (!changed) {
            recordHistory(false);
            changed = true;
        }

        const float yaw = std::remainder(object.rotate.z() + placement.rotation, 360.0f);
        const QVector3D turn(0, 0, float(placement.rotation));
        if (object.isModel()) {
            if (placement.rotation == 0) {
                moveModelXY(object, delta);
                continue;
            }
            // Changing yaw recentres the mesh bounds around object.move.
            // Align its mesh origin with the rotation computed by the layout.
            const auto old_origin = object.display_transform.column(3).toVector2D();
            QMatrix4x4 rotation;
            rotation.rotate(turn.z(), 0, 0, 1);
            const auto target_origin = QVector2D(placement.pivot) +
                rotation.mapVector(QVector3D(old_origin - QVector2D(pivot))).toVector2D();
            setLocalModelYaw(object, yaw);
            object.updateModelTransform();
            moveModelXY(object, target_origin - object.display_transform.column(3).toVector2D());
        } else {
            if (placement.rotation != 0) {
                transformVisual(object, static_cast<int>(PrintView::GizmoMode::Rotate), turn);
                object.rotate.setZ(yaw);
            }
            object.move += QVector3D(delta);
            transformVisual(object, static_cast<int>(PrintView::GizmoMode::Move), QVector3D(delta));
        }
    }
    if (!changed)
        return;
    loadTransformControls();
    refreshManualSupports();
    invalidateSlice();
    m_view->updateObjectTransforms(m_objects);
}

void MainWindow::updateGizmoScaleLimits() {
    float minimum = 0.0f;
    float maximum = std::numeric_limits<float>::max();
    for (const auto *object : selectedObjects()) {
        if (!object->editable || !object->visible)
            continue;
        for (int axis = 0; axis < (object->isModel() ? 3 : 2); ++axis) {
            minimum = std::max(minimum, float(m_scale[axis]->minimum()) / object->scale[axis]);
            maximum = std::min(maximum, float(m_scale[axis]->maximum()) / object->scale[axis]);
        }
    }
    m_view->setGizmoScaleLimits(minimum, maximum);
}

void MainWindow::gizmoTransform(int mode, const QVector3D &direction, float amount, const QVector3D &pivot) {
    if (m_busy_depth > 0)
        return;
    const bool moving = mode == static_cast<int>(PrintView::GizmoMode::Move);
    const bool rotating = mode == static_cast<int>(PrintView::GizmoMode::Rotate);
    const bool rotate_z = rotating && direction.x() == 0.0f && direction.y() == 0.0f;
    const bool local_placement = moving || rotate_z;
    const auto targets = local_placement ? selectedObjects() : selectedEditRepresentatives(true);
    QVector3D bounded_direction = direction;
    if (moving) {
        for (int axis = 0; axis < 2; ++axis) {
            if (direction[axis] == 0.0f)
                continue;
            float minimum = std::numeric_limits<float>::max(), maximum = -minimum;
            for (const auto *object : targets) {
                if (object->visible && object->editable && object->isModel()) {
                    minimum = std::min(minimum, object->visual.minimum[axis]);
                    maximum = std::max(maximum, object->visual.maximum[axis]);
                }
            }
            const float size = m_zone[axis]->value();
            if (minimum <= maximum && maximum - minimum <= size)
                bounded_direction[axis] = limitPlatformOffset(direction[axis], minimum, maximum, size);
        }
    }
    if (!m_gizmo_history_recorded) {
        recordHistory(false);
        m_gizmo_history_recorded = true;
        m_gizmo_z_corrections.clear();
        const bool shape_changes = !local_placement || (moving && direction.z() != 0.0f);
        if (!shape_changes)
            m_view->keepPreparedSupportsForMove(m_objects);
        invalidateSlice(false);
        QSet<quint64> affected_sources;
        QSet<quint64> hidden_supports;
        for (const auto *object : targets) {
            if (!object->editable || !object->visible || !object->isModel())
                continue;
            if (shape_changes)
                affected_sources.insert(object->copy_source_id ? object->copy_source_id : object->id);
        }
        if (!affected_sources.isEmpty()) {
            for (const auto &object : m_objects)
                if (affected_sources.contains(object->copy_source_id ? object->copy_source_id : object->id))
                    hidden_supports.insert(object->id);
            if (m_live && m_live->pending())
                m_live->cancel();
        }
        m_view->setHiddenLiveSupports(std::move(hidden_supports), m_objects);
    }
    QSet<quint64> moved_z;
    for (SceneObject *representative : targets) {
        if (!representative->visible || !representative->editable)
            continue;
        SceneObject *object = local_placement ? representative : linkedSource(*representative);
        QVector3D applied = bounded_direction;
        if (moving) {
            if (object->isModel()) {
                if (!applied.toVector2D().isNull())
                    moveModelXY(*object, applied.toVector2D());
                if (applied.z() == 0.0f)
                    continue;
                object = linkedSource(*object);
                if (moved_z.contains(object->id))
                    continue;
                moved_z.insert(object->id);
                object->move.setZ(boundedZOffset(*object, object->move.z() + applied.z()));
                updateAutomaticSupportLift(*object);
            } else {
                if (object->isArtwork() && object->move.z() + applied.z() < 0.0f)
                    applied.setZ(-object->move.z());
                object->move += applied;
            }
        } else if (rotating) {
            if (object->isArtwork() && !rotate_z)
                continue;
            const auto to_source = object->placementFrom(*representative);
            const auto axis = to_source.mapVector(direction);
            const auto source_pivot = to_source.map(pivot);
            QMatrix4x4 turn;
            turn.translate(source_pivot);
            turn.rotate(amount, axis);
            turn.translate(-source_pivot);
            if (object->isModel() && rotate_z) {
                const float delta = axis.z() * amount;
                setLocalModelYaw(*object, std::fmod(object->rotate.z() + delta, 360.0f));
            } else {
                object->rotate = rotateInWorld(object->rotate, axis, amount);
            }
            if (object->isModel()) {
                const auto previous_origin = object->display_transform.column(3).toVector2D();
                auto origin = object->modelDisplayTransform().column(3).toVector3D();
                if (!rotate_z) {
                    const auto extra = m_gizmo_z_corrections.find(object->id);
                    if (extra != m_gizmo_z_corrections.end())
                        origin.setZ(origin.z() - extra->second);
                }
                const auto target = turn.map(origin);
                const auto old_position = object->move.toVector2D();
                // Keep placement in the same representation used by slicing.
                // Compensate for the centring and grounding of the new bounds.
                object->updateModelTransform();
                auto correction = target - object->display_transform.column(3).toVector3D();
                if (rotate_z) {
                    if (!object->support_source_xy && correction.toVector2D().lengthSquared() > 1.0e-12f &&
                        (object->supports.enabled || !object->supports.manual.empty())) {
                        object->support_source_xy = object->live_valid
                            ? object->live_source_xy.value_or(object->live_requested_xy) : old_position;
                    }
                    moveModelXY(*object, correction.toVector2D());
                    continue;
                }
                // A tilt places the mesh in Z explicitly. Keep the visible
                // lift in that placement so the support refresh agrees.
                object->live_lift = 0.0;
                object->move += correction;
                const float unconstrained_z = object->move.z();
                if (constrainModelZ(*object)) {
                    // Keep the floor correction out of the next rotation
                    // increment so reversing a drag cannot ratchet upward.
                    m_gizmo_z_corrections[object->id] = float(object->live_lift) - unconstrained_z;
                } else {
                    m_gizmo_z_corrections.erase(object->id);
                    object->updateModelTransform();
                }
                syncLinkedCopies(*object, object->display_transform.column(3).toVector2D() - previous_origin);
            } else {
                const auto center = turn.map(object->move);
                object->move.setX(center.x());
                object->move.setY(center.y());
                transformVisual(*object, mode, direction * amount, pivot);
            }
            continue;
        } else {
            if (object->isModel()) {
                object->scale *= amount;
                object->updateModelTransform(amount);
                constrainModelZ(*object);
                syncLinkedCopies(*object);
                continue;
            }
            applied = {amount, amount, 1.0f};
            object->scale *= applied;
        }
        if (!constrainModelZ(*object))
            transformVisual(*object, mode, applied);
        if (object->isModel())
            syncLinkedCopies(*object);
    }
    loadTransformControls();
    m_view->updateObjectTransforms(m_objects);
}

void MainWindow::transformGestureFinished() {
    if (!m_gizmo_history_recorded)
        return;
    m_gizmo_history_recorded = false;
    m_gizmo_z_corrections.clear();
    updateGizmoScaleLimits();
    refreshManualSupports();
    scheduleLive();
    if (m_non_interactive && !m_live_test)
        m_view->setHiddenLiveSupports({}, m_objects);
}

void MainWindow::transformVisual(SceneObject &object, int mode, const QVector3D &delta,
                                 const std::optional<QVector3D> &pivot) {
    if (object.isModel()) {
        object.updateModelTransform();
        return;
    }
    const QVector3D centre = pivot.value_or((object.visual.minimum + object.visual.maximum) * 0.5f);
    QMatrix4x4 matrix;
    if (mode == static_cast<int>(PrintView::GizmoMode::Move)) {
        matrix.translate(delta);
    } else {
        matrix.translate(centre);
        if (mode == static_cast<int>(PrintView::GizmoMode::Rotate)) {
            matrix.rotate(delta.x(), 1.0f, 0.0f, 0.0f);
            matrix.rotate(delta.y(), 0.0f, 1.0f, 0.0f);
            matrix.rotate(delta.z(), 0.0f, 0.0f, 1.0f);
        } else {
            matrix.scale(delta);
        }
        matrix.translate(-centre);
    }
    object.display_transform = matrix * object.display_transform;

    if (object.isArtwork() && mode == static_cast<int>(PrintView::GizmoMode::Rotate)) {
        // Bound the rotated contours themselves. Rotating their previous
        // axis-aligned bounds repeatedly accumulates empty corners.
        QVector2D minimum(std::numeric_limits<float>::max(), std::numeric_limits<float>::max());
        QVector2D maximum = -minimum;
        for (const auto &layer : std::as_const(object.visual.layers)) {
            for (const auto &contour : layer.contours) {
                for (const auto &point : contour) {
                    const auto world = object.display_transform.map(QVector3D(point, layer.z));
                    minimum.setX(std::min(minimum.x(), world.x()));
                    minimum.setY(std::min(minimum.y(), world.y()));
                    maximum.setX(std::max(maximum.x(), world.x()));
                    maximum.setY(std::max(maximum.y(), world.y()));
                }
            }
        }
        if (minimum.x() <= maximum.x()) {
            object.visual.minimum.setX(minimum.x());
            object.visual.minimum.setY(minimum.y());
            object.visual.maximum.setX(maximum.x());
            object.visual.maximum.setY(maximum.y());
            return;
        }
    }

    // Axis-aligned scale and translation can transform the previous bounds.
    const QVector3D old_minimum = object.visual.minimum;
    const QVector3D old_maximum = object.visual.maximum;
    QVector3D minimum(std::numeric_limits<float>::max(), std::numeric_limits<float>::max(),
                      std::numeric_limits<float>::max());
    QVector3D maximum = -minimum;
    const auto include = [&](const QVector3D &point) {
        const QVector3D transformed = matrix.map(point);
        minimum.setX(std::min(minimum.x(), transformed.x()));
        minimum.setY(std::min(minimum.y(), transformed.y()));
        minimum.setZ(std::min(minimum.z(), transformed.z()));
        maximum.setX(std::max(maximum.x(), transformed.x()));
        maximum.setY(std::max(maximum.y(), transformed.y()));
        maximum.setZ(std::max(maximum.z(), transformed.z()));
    };
    for (int x = 0; x < 2; ++x)
        for (int y = 0; y < 2; ++y)
            for (int z = 0; z < 2; ++z)
                include(QVector3D(x ? old_maximum.x() : old_minimum.x(),
                                  y ? old_maximum.y() : old_minimum.y(),
                                  z ? old_maximum.z() : old_minimum.z()));
    object.visual.minimum = minimum;
    object.visual.maximum = maximum;
}

void MainWindow::rebuildArtworkPreviews(bool registered_layers_only) {
    updateArtworkPreviews(registered_layers_only);
    refreshView();
}

void MainWindow::updateArtworkPreviews(bool registered_layers_only) {
    for (auto &object : m_objects)
        if (object->editable && object->visible && object->isArtwork() &&
            (!registered_layers_only || usesSharedPcbOrigin(*object)) &&
            !rebuildObject(*object, false))
            appendLog("PCB preview rebuild failed for " + object->display_name);
}

bool MainWindow::rebuildObject(SceneObject &object, bool show_error, ImportParts *parts) {
    QString project_path;
    QString error;
    if (!writeTemporaryProject(project_path, error, &object,
                               object.type == SceneObjectType::Drill)) {
        if (show_error)
            QMessageBox::critical(this, "Preview", error);
        return false;
    }
    const QString scene_path = makeTemporaryPath(".acv");
    const QString operation = object.isArtwork() ? "project-object-viewer-scene"
                                                 : "project-model-viewer-scene";
    QStringList arguments{operation, project_path};
    arguments.append("0");
    arguments.append(scene_path);
    if (parts)
        arguments.append("--detect-parts");
    const ProcessResult result = runRust(arguments, "Preparing " + object.display_name,
                                         60 * 60 * 1000);
    QFile::remove(project_path);
    if (!result.ok) {
        QFile::remove(scene_path);
        if (show_error)
            QMessageBox::critical(this, "Preview", result.output);
        return false;
    }
    SceneData visual;
    const bool loaded = loadScene(scene_path, visual, error, parts);
    QFile::remove(scene_path);
    if (!loaded) {
        if (show_error)
            QMessageBox::critical(this, "Preview", error);
        return false;
    }
    object.visual = std::move(visual);
    const QFileInfo source(object.path);
    object.visual_source_bytes = source.size();
    object.visual_source_modified = source.lastModified().toMSecsSinceEpoch();
    object.display_transform.setToIdentity();
    if (object.isModel()) {
        object.model_linear_transform.reset();
        object.updateModelTransform();
    }
    return true;
}

void MainWindow::updateLayerControls() {
    const int count = m_view->layerCount();
    const int maximum = std::max(0, count - 1);
    const bool sliced = m_slice_overlay_active && count > 0;
    if (m_layer_slider->minimum() != 0 || m_layer_slider->maximum() != maximum)
        m_layer_slider->setRange(0, maximum);
    m_layer_slider->setEnabled(sliced);
    {
        const QSignalBlocker blocker(m_layer_number);
        m_layer_number->setRange(1, std::max(1, count));
        m_layer_number->setValue(std::clamp(m_layer_slider->value() + 1, 1,
                                            std::max(1, count)));
    }
    m_layer_number->setEnabled(sliced);
    const bool live = std::any_of(m_objects.begin(), m_objects.end(), [](const auto &object) {
        return object->live_valid && !object->live_supports.isEmpty();
    });
    m_support_opacity->setEnabled(sliced || live);
    m_model_opacity->setEnabled(sliced || live);
    updateLayerLabel(m_layer_slider->value());
}

void MainWindow::updateLayerLabel(int layer) {
    if (m_view->layerCount() == 0) {
        m_layer_label->setText("0 layers Z=0.000 mm");
    } else {
        m_layer_label->setText(QString("%1 layers Z=%2 mm")
                                   .arg(m_view->layerCount())
                                   .arg(m_view->layerZ(layer), 0, 'f', 3));
    }
    QString time = "—";
    QString resin = "—";
    if (m_print_estimates) {
        const auto &seconds = m_print_estimates->layer_seconds;
        const auto duration = [](quint64 value) {
            return QString("%1h%2m%3s").arg(value / 3600).arg(value / 60 % 60).arg(value % 60);
        };
        if (!seconds.isEmpty()) {
            time = duration(seconds.last());
            if (m_slice_overlay_active && layer >= 0 && layer < seconds.size())
                time += QString(" (%1)").arg(duration(seconds[layer]));
        }
        if (m_print_estimates->resin_ml)
            resin = QString("%1ml").arg(*m_print_estimates->resin_ml, 0, 'f', 3);
    }
    m_printing_time_label->setText(QString("Print time: %1").arg(time));
    m_resin_usage_label->setText(QString("Resin usage: %1").arg(resin));
}

void MainWindow::showInspectionLayers(const SceneObject &object) {
    m_sliced_layers = object.visual.layers;
    m_print_estimates = object.visual.print_estimates;
    m_slice_overlay_active = true;
    m_view->setLayers(m_sliced_layers);
    m_view->setSliceOverlay(true);
    m_layer_slider->setValue(0);
    updateLayerControls();
}

void MainWindow::exitSliceOverlay() {
    if (!m_slice_overlay_active)
        return;
    m_slice_overlay_active = false;
    m_view->setSliceOverlay(false);
    updateLayerControls();
    appendLog("Exited sliced-layer overlay. The prepared PWSZ remains available.");
}

void MainWindow::printingZoneChanged() {
    if (m_restoring_history)
        return;
    if (!m_view || !m_zone[0])
        return;
    recordPrintSettingsHistory();
    m_view->setBuildVolume(
        QVector3D(m_zone[0]->value(), m_zone[1]->value(), m_zone[2]->value()));
    invalidateSlice();
}

void MainWindow::printSettingsChanged() {
    if (m_restoring_history)
        return;
    recordPrintSettingsHistory();
    invalidateSlice();
}

QJsonObject MainWindow::printSettingsJson() const {
    QJsonObject print = m_print_profile;
    print["layer_height_mm"] = m_layer_height->value();
    print["bottom_layers"] = m_bottom_layers->value();
    print["bottom_exposure_s"] = m_bottom_exposure->value();
    print["exposure_s"] = m_exposure->value();
    print["lift_height_mm"] = m_lift_height->value();
    print["lift_speed_mm_s"] = m_lift_speed->value();
    print["retract_speed_mm_s"] = m_retract_speed->value();
    print["off_time_s"] = m_off_time->value();
    print["bottom_off_time_s"] = m_bottom_off_time->value();
    print["wait_before_lift_s"] = m_wait_before_lift[0]->value();
    print["wait_after_lift_s"] = m_wait_after_lift[0]->value();
    print["bottom_wait_before_lift_s"] = m_wait_before_lift[1]->value();
    print["bottom_wait_after_lift_s"] = m_wait_after_lift[1]->value();
    print["two_stage_motion"] = m_two_stage_motion->isChecked();
    print["transition_layers"] = m_transition_layers->value();
    print["anti_alias"] = m_anti_alias->currentData().toInt();
    print["random_erode_shell"] = m_random_erode->isChecked();
    QJsonArray shrinkage;
    for (auto *axis : m_shrinkage)
        shrinkage.append(axis->value() / 100.0);
    print["shrinkage_scale"] = shrinkage;
    for (int group = 0; group < 2; ++group) {
        QJsonArray motion;
        for (const auto &step : m_motion[group])
            motion.append(QJsonObject{{"height", step.height->value()}, {"up_speed", step.lift->value()},
                                      {"down_speed", step.retract->value()}});
        print[group == 0 ? "normal_motion" : "bottom_motion"] = motion;
    }
    return print;
}

void MainWindow::setPrintSettings(const QJsonObject &print) {
    const bool previously_restoring = m_restoring_history;
    m_restoring_history = true;
    const auto reset_guard = qScopeGuard([this, previously_restoring] {
        m_restoring_history = previously_restoring;
    });
    m_print_profile = {
        {"resin_brand", print.value("resin_brand").toString("Anycubic")},
        {"resin_name", print.value("resin_name").toString("abs_like_resin_v2")},
        {"release_film", print.value("release_film").toString("ACF")},
        {"setting_name", print.value("setting_name").toString("normal_print")},
        {"resin_density_g_ml", print.value("resin_density_g_ml").toDouble(1.2)},
        {"resin_price", print.value("resin_price").toDouble(220.0)},
        {"resin_volume_ml", print.value("resin_volume_ml").toDouble(1000.0)},
        {"currency", print.value("currency").toString("$")}
    };
    updatePrintPresetChoices();
    m_layer_height->setValue(print.value("layer_height_mm").toDouble(0.05));
    m_bottom_layers->setValue(print.value("bottom_layers").toInt(5));
    m_bottom_exposure->setValue(print.value("bottom_exposure_s").toDouble(28.0));
    m_exposure->setValue(print.value("exposure_s").toDouble(1.8));
    m_lift_height->setValue(print.value("lift_height_mm").toDouble(8.0));
    m_lift_speed->setValue(print.value("lift_speed_mm_s").toDouble(6.0));
    m_retract_speed->setValue(print.value("retract_speed_mm_s").toDouble(m_lift_speed->value()));
    m_off_time->setValue(print.value("off_time_s").toDouble(0.5));
    m_bottom_off_time->setValue(print.value("bottom_off_time_s").toDouble(m_off_time->value()));
    m_wait_before_lift[0]->setValue(print.value("wait_before_lift_s").toDouble());
    m_wait_after_lift[0]->setValue(print.value("wait_after_lift_s").toDouble());
    m_wait_before_lift[1]->setValue(print.value("bottom_wait_before_lift_s").toDouble());
    m_wait_after_lift[1]->setValue(print.value("bottom_wait_after_lift_s").toDouble());
    m_two_stage_motion->setChecked(print.value("two_stage_motion").toBool());
    m_transition_layers->setValue(print.value("transition_layers").toInt());
    m_anti_alias->setCurrentIndex(std::max(0, m_anti_alias->findData(print.value("anti_alias").toInt())));
    m_random_erode->setChecked(print.value("random_erode_shell").toBool());
    const auto shrinkage = print.value("shrinkage_scale").toArray();
    for (int axis = 0; axis < 3; ++axis)
        m_shrinkage[axis]->setValue(100.0 * shrinkage.at(axis).toDouble(1.0));
    const double heights[2][2]{{3, 4}, {5, 3}};
    const double speeds[2][2]{{3, 6}, {3, 3}};
    for (int group = 0; group < 2; ++group) {
        const auto stages = print.value(group == 0 ? "normal_motion" : "bottom_motion").toArray();
        for (int index = 0; index < 2; ++index) {
            const auto value = stages.at(index).toObject();
            auto &step = m_motion[group][index];
            step.height->setValue(value.value("height").toDouble(heights[group][index]));
            step.lift->setValue(value.value("up_speed").toDouble(speeds[group][index]));
            step.retract->setValue(value.value("down_speed").toDouble(speeds[group][index]));
        }
    }
}

void MainWindow::updatePrintPresetChoices() {
    const auto film = m_print_profile.value("release_film").toString();
    const auto setting = m_print_profile.value("setting_name").toString();
    const auto add_film = [this](const QString &name) {
        if (m_release_film->findData(name) < 0)
            m_release_film->addItem(name + " Film", name);
    };
    const auto add_setting = [this](const QString &name) {
        if (m_print_setting->findData(name) >= 0)
            return;
        QString label = name;
        if (name == "normal_print") label = "Normal Print";
        if (name == "fast_print") label = "Fast Print";
        if (name == "high_quality_print") label = "High Quality Print";
        m_print_setting->addItem(label, name);
    };
    m_release_film->clear();
    m_print_setting->clear();
    for (const auto &item : m_factory_print_presets) {
        const auto preset = item.toObject();
        if (preset.value("resin_brand") != m_print_profile.value("resin_brand") ||
            preset.value("resin_name") != m_print_profile.value("resin_name"))
            continue;
        const auto available_film = preset.value("release_film").toString();
        add_film(available_film);
        if (film == available_film)
            add_setting(preset.value("setting_name").toString());
    }
    add_film(film);
    add_setting(setting);
    m_release_film->setCurrentIndex(m_release_film->findData(film));
    m_print_setting->setCurrentIndex(m_print_setting->findData(setting));
}

void MainWindow::applyFactoryPrintPreset(bool film_changed) {
    const auto film = m_release_film->currentData().toString();
    const auto setting = m_print_setting->currentData().toString();
    QJsonObject fallback;
    for (const auto &item : m_factory_print_presets) {
        const auto preset = item.toObject();
        if (preset.value("resin_brand") != m_print_profile.value("resin_brand") ||
            preset.value("resin_name") != m_print_profile.value("resin_name") ||
            preset.value("release_film").toString() != film)
            continue;
        const auto candidate = preset.value("setting_name").toString();
        if (candidate == setting) {
            setPrintSettings(preset);
            printSettingsChanged();
            return;
        }
        if (fallback.isEmpty() || candidate == "normal_print")
            fallback = preset;
    }
    if (film_changed && !fallback.isEmpty()) {
        setPrintSettings(fallback);
    } else {
        m_print_profile["release_film"] = film;
        m_print_profile["setting_name"] = setting;
        updatePrintPresetChoices();
    }
    printSettingsChanged();
}

void MainWindow::recordPrintSettingsHistory() {
    if (!m_history_enabled || m_restoring_history) {
        syncPrintSettingsHistoryBaseline();
        return;
    }
    if (!m_history_coalescing) {
        EditorSnapshot before = captureSnapshot();
        before.zone = m_history_zone;
        before.print = m_history_print;
        pushHistory(std::move(before));
        m_history_coalescing = true;
    }
    m_history_timer->start();
    syncPrintSettingsHistoryBaseline();
}

void MainWindow::syncPrintSettingsHistoryBaseline() {
    if (!m_zone[0])
        return;
    for (int axis = 0; axis < 3; ++axis)
        m_history_zone[axis] = m_zone[axis]->value();
    m_history_print = printSettingsJson();
}

void MainWindow::invalidateSlice(bool update_live) {
    if (m_slice_running && !m_slice_stale) {
        m_slice_stale = true;
        if (m_slice_process)
            stopBackgroundCli(m_slice_process);
        else if (m_live)
            m_live->cancel();
    }
    const bool had_layer_geometry = !m_sliced_layers.isEmpty() || m_slice_overlay_active;
    const bool had_prepared_job = !m_last_pwsz.isEmpty() || m_cloud_file_id.has_value();
    const bool imported_job_available =
        !m_imported_pwsz_path.isEmpty() &&
        std::any_of(m_objects.begin(), m_objects.end(), [this](const auto &object) {
            return object->type == SceneObjectType::PrintJob &&
                   object->path == m_imported_pwsz_path;
        });
    if (!m_last_pwsz.isEmpty() && !imported_job_available)
        appendLog("Scene changed: prepared PWSZ invalidated.");
    m_cloud_file_id.reset();
    m_sliced_layers.clear();
    m_print_estimates.reset();
    m_slice_overlay_active = false;
    if (m_view) {
        m_view->setSlicedModel({});
        m_view->setSlicedSupports({});
        if (had_layer_geometry) {
            m_view->setLayers({});
            m_view->setSliceOverlay(false);
        }
    }
    if (imported_job_available) {
        m_last_pwsz = m_imported_pwsz_path;
        m_last_job_is_pcb = m_imported_pwsz_is_pcb;
        m_last_pcb_exposure = m_imported_pwsz_exposure;
        if (m_output_label)
            setOutputStatus("Imported PWSZ selected for Run", m_last_pwsz);
    } else {
        m_last_pwsz.clear();
        if (m_output_label && (had_prepared_job || had_layer_geometry))
            setOutputStatus("No prepared PWSZ. Press Slice.");
    }
    if (m_cloud_file_label && had_prepared_job)
        m_cloud_file_label->setText("Cloud file: not uploaded");
    if (had_layer_geometry)
        updateLayerControls();
    updateActions();
    if (update_live)
        scheduleLive();
}

void MainWindow::updateActions() {
    if (!m_slice_action)
        return;
    const bool sliceable = std::any_of(m_objects.begin(), m_objects.end(), [](const auto &object) {
        return object->editable && object->visible;
    });
    const bool idle = m_busy_depth == 0 && !m_manual_edit;
    m_manual_edit_button->setEnabled(idle && !m_slice_running && manualSupportTarget());
    const bool can_save = idle && !m_slice_running && std::any_of(m_objects.begin(), m_objects.end(),
        [](const auto &object) { return object->editable && object->isModel(); });
    m_save_action->setEnabled(can_save);
    m_save_as_action->setEnabled(can_save);
    m_import_action->setEnabled(idle);
    m_open_recent_action->setEnabled(idle);
    const bool can_layout = idle && sliceable && !m_slice_running;
    m_layout_action->setEnabled(can_layout);
    m_layout_platform->setEnabled(can_layout);
    m_layout_all->setEnabled(can_layout);
    m_slice_action->setEnabled(idle && sliceable && !m_slice_running);
    const bool has_config = QFileInfo(m_cloud_config->text()).isFile();
    const bool has_target = has_config && m_printer_id->text().trimmed().toULongLong() != 0;
    const auto displayed = m_pending_print_state.value_or(m_print_state);
    const bool can_control = displayed == PrintState::Printing || displayed == PrintState::Paused;
    const bool can_run = (displayed == PrintState::Idle || !has_target) &&
                         !m_last_pwsz.isEmpty() && !m_slice_running;
    QString text = "Run…";
    QString icon = ":/icons/run.png";
    if (displayed == PrintState::Printing || displayed == PrintState::Active) {
        text = "Pause";
        icon = ":/icons/pause.png";
    } else if (displayed == PrintState::Paused) {
        text = "Resume";
        icon = ":/icons/resume.png";
    }
    if (m_print_action->text() != text) {
        m_print_action->setText(text);
        m_print_action->setIcon(QIcon(icon));
    }
    m_print_action->setToolTip(m_pending_print_state ? "Waiting for printer status…" : text);
    if (!m_pending_print_state && has_target && displayed == PrintState::Unknown)
        m_print_action->setToolTip("Waiting for the selected printer to report its state");
    if (!m_pending_print_state && displayed == PrintState::Active)
        m_print_action->setToolTip("Pause state unavailable for the active print");
    m_print_action->setEnabled(idle && !m_pending_print_state &&
                               ((has_target && can_control) || can_run));
    m_abort_action->setEnabled((m_slice_running && !m_slice_cancelled) ||
                               (idle && has_target && m_print_project_id != 0 &&
                                m_pending_print_state != PrintState::Idle));
    m_status_action->setEnabled(idle && has_config);
    updateHollowPanel();
    updateHistoryActions();
}

void MainWindow::sliceScene() {
    if (!m_slice_action->isEnabled())
        return;
    QString output = m_slice_output_path;
    if (output.isEmpty()) {
        const auto first_model = std::find_if(m_objects.begin(), m_objects.end(),
            [](const auto &object) { return object->editable && object->isModel(); });
        const auto source = first_model != m_objects.end() ? first_model :
            std::find_if(m_objects.begin(), m_objects.end(),
                [](const auto &object) { return object->editable; });
        QDir directory = QDir::current();
        QString stem = "plate";
        if (source != m_objects.end()) {
            const QFileInfo file((*source)->path);
            directory = file.absoluteDir();
            if (source == first_model) {
                const QFileInfo name((*source)->workshop_node ? (*source)->display_name : file.fileName());
                const QString filename = name.fileName();
                const QString model_stem = supportedModel(filename) ? name.completeBaseName() : filename;
                if (!model_stem.isEmpty())
                    stem = model_stem;
            }
        }
        const QString suggested = directory.filePath(stem + ".pwsz");
        output = QFileDialog::getSaveFileName(this, "Write sliced job", suggested,
                                              "Anycubic print job (*.pwsz)");
        if (output.isEmpty())
            return;
        if (QFileInfo(output).suffix().isEmpty())
            output += ".pwsz";
        m_slice_output_path = QFileInfo(output).absoluteFilePath();
    }
    const bool cached_export = m_live && m_live->canExport() && !qEnvironmentVariableIsSet("ANYCUBICSTUDIO_CLI");
    const QString executable = cached_export ? QString() : rustCli();
    if (!cached_export && executable.isEmpty()) {
        QMessageBox::critical(this, "Slice", "Could not locate the anycubicstudio Rust CLI.");
        return;
    }
    // Stage locally on the destination filesystem so the job can be replaced
    // atomically once both the archive and its preview have been generated.
    auto stage = std::make_shared<QTemporaryDir>(
        QFileInfo(output).absoluteDir().filePath(".anycubic-slice-XXXXXX"));
    if (!stage->isValid()) {
        QMessageBox::critical(this, "Slice", stage->errorString());
        return;
    }
    const QString project_path = stage->filePath("project.json");
    if (constrainPlateZ(true)) {
        invalidateSlice(false);
        loadTransformControls();
        m_view->updateObjectTransforms(m_objects);
    }
    const QByteArray snapshot = projectJson();
    if (!cached_export) {
        QFile project(project_path);
        if (!project.open(QIODevice::WriteOnly) || project.write(snapshot) != snapshot.size() ||
            !project.flush()) {
            QMessageBox::critical(this, "Slice", project.errorString());
            return;
        }
    }
    const QString archive = stage->filePath("job.pwsz");
    const QString scene_path = stage->filePath("scene.acv");
    auto *progress = new QProgressDialog("Slicing unified scene", "Cancel", 0, 0, this);
    progress->setWindowTitle("Slice");
    progress->setWindowModality(Qt::NonModal);
    progress->setMinimumDuration(0);
    connect(progress, &QProgressDialog::canceled, this, [this] { cancelSlice(); });
    m_slice_running = true;
    m_slice_cancelled = false;
    m_slice_stale = false;
    m_live_suspended = true;
    if (m_live)
        m_live->cancel();
    updateActions();
    progress->show();
    const auto finished = [this, progress, stage, output, archive, scene_path]
        (ProcessResult sliced, std::optional<SceneData> scene) {
        m_slice_process = nullptr;
        m_slice_running = false;
        progress->hide();
        progress->deleteLater();
        bool retry = false;
        const auto resume_live = qScopeGuard([this, &retry] {
            m_live_suspended = false;
            updateActions();
            if (!retry && !m_slice_overlay_active)
                scheduleLive();
        });
        if (m_slice_cancelled || m_slice_stale) {
            const QString message = m_slice_cancelled ? "Slice cancelled."
                : "Scene changed during slicing. Press Slice to prepare the current scene.";
            appendLog(message);
            statusBar()->showMessage(message, 5000);
            return;
        }
        appendLog(sliced.output);
        if (!sliced.ok) {
            QMessageBox::critical(this, "Slice", sliced.output);
            return;
        }
        if (!scene) {
            QString error;
            scene.emplace();
            if (!loadScene(scene_path, *scene, error)) {
                QMessageBox::warning(this, "Slice preview", error);
                return;
            }
        }
        if (constrainPlateZ(true)) {
            // Keep the archive and preview tied to the same model placement.
            // If anything still needed correction, export that placement.
            invalidateSlice(false);
            loadTransformControls();
            m_view->updateObjectTransforms(m_objects);
            retry = true;
            QTimer::singleShot(0, this, &MainWindow::sliceScene);
            return;
        }
        std::error_code rename_error;
        std::filesystem::rename(QFile::encodeName(archive).constData(),
                                QFile::encodeName(output).constData(), rename_error);
        if (rename_error) {
            QMessageBox::critical(this, "Slice",
                "Could not save " + output + ": " + QString::fromStdString(rename_error.message()));
            return;
        }
        finishSlice(output, std::move(*scene), sliced.output);
    };
    if (cached_export) {
        QJsonArray ids;
        bool include_viewer_models = false;
        for (const auto &object : m_objects) {
            if (!object->editable) continue;
            ids.append(qint64(object->id));
            if (object->isModel() && !include_viewer_models) {
                const QFileInfo source(object->sourcePath());
                include_viewer_models = source.size() != object->visual_source_bytes ||
                    source.lastModified().toMSecsSinceEpoch() != object->visual_source_modified;
            }
        }
        m_live->exportSlice(QJsonDocument::fromJson(snapshot).object(), ids, archive, scene_path,
                            include_viewer_models, finished);
    } else {
        const QStringList arguments{"project-slice-with-viewer", project_path, archive, scene_path};
        appendLog("$ " + executable + " " + arguments.join(' '));
        m_slice_process = new QProcess(this);
        startBackgroundCli(m_slice_process, executable, arguments, 60 * 60 * 1000,
                           [finished](ProcessResult result) { finished(std::move(result), std::nullopt); });
    }
}

void MainWindow::cancelSlice() {
    if (!m_slice_running || m_slice_cancelled)
        return;
    m_slice_cancelled = true;
    if (m_slice_process)
        stopBackgroundCli(m_slice_process);
    else if (m_live)
        m_live->cancel();
    updateActions();
}

void MainWindow::finishSlice(const QString &output, SceneData scene, const QString &command_output) {
    m_last_pwsz = QFileInfo(output).absoluteFilePath();
    m_cloud_file_id.reset();
    m_sliced_layers = scene.layers;
    m_print_estimates = scene.print_estimates;
    const bool has_model = std::any_of(m_objects.begin(), m_objects.end(), [](const auto &object) {
        return object->visible && object->isModel();
    });
    m_last_job_is_pcb = !has_model;
    m_last_pcb_exposure = 0.0;
    for (const auto &object : m_objects)
        if (object->visible && object->isArtwork()) {
            m_last_pcb_exposure = object->pcb.exposure;
            break;
        }
    if (!m_imported_pwsz_path.isEmpty() &&
        QFileInfo(m_imported_pwsz_path).absoluteFilePath() == m_last_pwsz) {
        // The imported archive is the selected output target. Keep its scene
        // object and safe-start metadata synchronized with the replacement so
        // later model edits can still Run that last explicitly sliced file.
        m_imported_pwsz_is_pcb = m_last_job_is_pcb;
        m_imported_pwsz_exposure = m_last_pcb_exposure;
        for (auto &object : m_objects) {
            if (object->type != SceneObjectType::PrintJob ||
                QFileInfo(object->path).absoluteFilePath() != m_last_pwsz)
                continue;
            // A PWSZ scene object represents final layers only. Do not copy
            // the prepared model/support mesh into it: the editable objects
            // plus PrintView's sliced tails already render those meshes and a
            // copy here would draw the same geometry twice.
            object->visual.layers = scene.layers;
            object->visual.print_estimates = scene.print_estimates;
            object->visual.build_volume = scene.build_volume;
            object->visual.minimum = scene.minimum;
            object->visual.maximum = scene.maximum;
            object->visual.model_vertices.clear();
            object->visual.support_vertices.clear();
            object->pcb.exposure = m_last_pcb_exposure;
            break;
        }
    }
    // Project indices omit read-only print jobs and inspection layers.
    std::vector<int> editable;
    for (int i = 0; i < int(m_objects.size()); ++i)
        if (m_objects[i]->editable)
            editable.push_back(i);
    for (auto &part : scene.prepared_parts) {
        part.index = part.index >= 0 && part.index < int(editable.size()) ? editable[part.index] : -1;
    }
    m_view->setSlicedModel(scene.model_vertices, scene.prepared_parts);
    m_view->setSlicedSupports(scene.support_vertices);
    for (const auto &[id, lift] : scene.prepared_model_lifts) {
        const auto object = std::find_if(m_objects.begin(), m_objects.end(), [id](const auto &item) {
            return item->id == id;
        });
        if (object != m_objects.end()) {
            (*object)->live_lift = lift;
            syncLinkedCopies(**object);
        }
    }
    m_view->setLayers(m_sliced_layers);
    m_slice_overlay_active = !m_sliced_layers.isEmpty();
    m_view->setSliceOverlay(m_slice_overlay_active);
    m_layer_slider->setValue(0);
    setOutputStatus("Prepared PWSZ", m_last_pwsz);
    m_cloud_file_label->setText("Cloud file: not uploaded");
    refreshView(scene.prepared_model_lifts.empty());
    updateActions();
    appendLog("Slice complete: " + m_last_pwsz);
    if (command_output.contains("Support warning: support validation: only ")) {
        setOutputStatus("Support review required", m_last_pwsz,
                        "Some mandatory island contacts could not be routed. Inspect the support warnings and layers before printing.");
        if (auto *dock = findChild<QDockWidget *>("rustApiOutputDock")) {
            dock->show();
            dock->raise();
        }
        statusBar()->showMessage("Slice completed with unsupported islands — inspect Rust API output before printing.", 10000);
    }
}

void MainWindow::setOutputStatus(const QString &text, const QString &path, const QString &detail) {
    m_output_label->setText(path.isEmpty() ? text : text + ": " + QFileInfo(path).fileName());
    m_output_label->setToolTip(detail.isEmpty() ? path : path + '\n' + detail);
}

void MainWindow::runPrepared() {
    if (m_last_pwsz.isEmpty()) {
        QMessageBox::warning(this, "Run", "Press Slice first. Run never re-slices implicitly.");
        return;
    }
    if (!uploadToCloud())
        return;
    startPrinting();
}

void MainWindow::togglePrinting() {
    if (!m_print_action->isEnabled())
        return;
    const bool resume = m_print_state == PrintState::Paused;
    if (!resume && m_print_state != PrintState::Printing) {
        runPrepared();
        return;
    }
    qulonglong id = 0;
    if (!m_print_project_id || !validateCloudInputs(id))
        return;
    const QString title = resume ? "Resume" : "Pause";
    ++m_print_status_revision;
    const auto result = runRust(
        {resume ? "cloud-resume-project" : "cloud-pause-project", m_cloud_config->text(),
         QString::number(id), QString::number(m_print_project_id)},
        resume ? "Resuming print" : "Pausing print");
    applyPrintOrderResult(result, resume ? PrintState::Printing : PrintState::Paused, title);
}

bool MainWindow::uploadToCloud() {
    qulonglong printer_id = 0;
    if (!validateCloudInputs(printer_id))
        return false;
    const ProcessResult result = runRust(
        {"cloud-upload", m_cloud_config->text(), QString::number(printer_id), m_last_pwsz},
        "Uploading prepared PWSZ", 60 * 60 * 1000);
    if (!result.ok) {
        QMessageBox::critical(this, "Cloud upload", result.output);
        return false;
    }
    const QRegularExpression expression("Cloud file\\s+(\\d+)");
    const auto match = expression.match(result.output);
    if (!match.hasMatch()) {
        QMessageBox::critical(this, "Cloud upload",
                              "Upload response contained no cloud file ID. Start was blocked.\n" +
                                  result.output);
        return false;
    }
    m_cloud_file_id = match.captured(1).toULongLong();
    m_cloud_file_label->setText("Cloud file ID: " + QString::number(*m_cloud_file_id));
    return true;
}

void MainWindow::startPrinting() {
    if (!m_cloud_file_id)
        return;
    qulonglong printer_id = 0;
    if (!validateCloudInputs(printer_id))
        return;
    QString warning;
    if (m_last_job_is_pcb) {
        warning = QString("Start a REAL PCB exposure for %1 s on printer %2? The sliced LCD "
                          "pattern is ready, but firmware may still home/move Z. Remove the "
                          "platform and use UV eye/skin protection. All Workshop preparation "
                          "and automation options will be forced off for this job.")
                      .arg(number(m_last_pcb_exposure), QString::number(printer_id));
    } else {
        QStringList enabled_functions;
        const auto add_enabled = [&enabled_functions](const QCheckBox *option,
                                                       const QString &name) {
            if (option->isEnabled() && option->isChecked())
                enabled_functions.append(name);
        };
        add_enabled(m_print_preheating, "preprint heating");
        add_enabled(m_print_automatic_feed, "automatic resin feed");
        if (m_print_stirring->isEnabled() && m_print_stirring->isChecked())
            enabled_functions.append(
                QString("resin stirring (%1 min)").arg(m_print_stirring_minutes->value()));
        add_enabled(m_print_intelligent_release, "intelligent release");
        add_enabled(m_print_failure_detection, "failure detection");
        add_enabled(m_print_light_off_compensation, "light-off compensation");
        add_enabled(m_print_smart_speed, "smart speed");
        add_enabled(m_print_automatic_top_up, "automatic resin top-up");
        add_enabled(m_print_platform_offset, "platform offset compensation");
        add_enabled(m_print_camera_timelapse, "camera timelapse");
        add_enabled(m_print_ai_detection, "AI camera detection");
        warning = "Start a real resin print on printer " + QString::number(printer_id) +
                  "? Verify vat, resin, platform and the sliced layers.\n\nEnabled Workshop "
                  "functions: " +
                  (enabled_functions.isEmpty() ? QString("none")
                                               : enabled_functions.join(", ")) +
                  ".";
    }
    if (QMessageBox::warning(this, "Start real printer", warning,
                             QMessageBox::Yes | QMessageBox::Cancel,
                             QMessageBox::Cancel) != QMessageBox::Yes)
        return;
    const auto preflight = runRust(
        {"cloud-print-session", m_cloud_config->text(), QString::number(printer_id)},
        "Checking printer before start", 30 * 1000);
    if (!preflight.ok || QJsonDocument::fromJson(preflight.output.toUtf8()).object()
                             .value("state").toString() != "idle") {
        resetPrintStatus();
        QMessageBox::warning(this, "Run", "The printer did not report an idle state.\n" + preflight.output);
        return;
    }
    const QString operation = m_last_job_is_pcb ? "cloud-start-pcb" : "cloud-start";
    QStringList arguments{operation, m_cloud_config->text(), QString::number(printer_id),
                          QString::number(*m_cloud_file_id)};
    if (!m_last_job_is_pcb) {
        const auto state = [](const QCheckBox *option) {
            return option->isEnabled() && option->isChecked() ? QStringLiteral("on")
                                                               : QStringLiteral("off");
        };
        arguments.append({"--resin-preheating", state(m_print_preheating),
                          "--automatic-resin-feed", state(m_print_automatic_feed),
                          "--stirring-minutes",
                          QString::number(m_print_stirring->isEnabled() &&
                                                  m_print_stirring->isChecked()
                                              ? m_print_stirring_minutes->value()
                                              : 0),
                          "--intelligent-release", state(m_print_intelligent_release),
                          "--failure-detection", state(m_print_failure_detection),
                          "--light-off-compensation",
                          state(m_print_light_off_compensation), "--smart-speed",
                          state(m_print_smart_speed), "--automatic-top-up",
                          state(m_print_automatic_top_up),
                          "--platform-offset-compensation", state(m_print_platform_offset),
                          "--camera-timelapse", state(m_print_camera_timelapse),
                          "--ai-detection", state(m_print_ai_detection)});
    }
    ++m_print_status_revision;
    m_print_state = PrintState::Idle;
    m_print_project_id = 0;
    const ProcessResult result = runRust(arguments, "Starting prepared job");
    applyPrintOrderResult(result, PrintState::Printing, "Run");
}

void MainWindow::browseCloudConfig() {
    const QString path = QFileDialog::getOpenFileName(
        this, "Workshop account config", m_cloud_config->text(),
        "Configuration (*.ini);;All files (*)");
    if (!path.isEmpty()) {
        m_cloud_config->setText(QFileInfo(path).absoluteFilePath());
        saveSettings();
        updateActions();
    }
}

void MainWindow::loginToCloud() {
    QString config = m_cloud_config->text().trimmed();
    if (config.isEmpty()) {
        config = QFileDialog::getSaveFileName(this, "Store Anycubic token",
                                              QDir::home().filePath("anycubic-cloud.ini"),
                                              "Configuration (*.ini)");
        if (config.isEmpty())
            return;
        if (QFileInfo(config).suffix().isEmpty())
            config += ".ini";
    }
    const QUrl url(
        "https://uc.makeronline.com/login/oauth/authorize?client_id=25ec844d72180b556acc&"
        "response_type=code&scope=read&application=ac_slicer_lcd&redirect_uri=acpws%3A%2F%2Flogin");
    QDesktopServices::openUrl(url);
    bool accepted = false;
    const QString callback = QInputDialog::getText(
        this, "Complete Anycubic login",
        "After browser login, paste the acpws://login?... callback (or code):",
        QLineEdit::Normal, QString(), &accepted);
    if (!accepted || callback.trimmed().isEmpty())
        return;
    const ProcessResult result = runRust(
        {"cloud-login-complete", QFileInfo(config).absoluteFilePath()},
        "Completing OAuth login", 60 * 1000, callback.trimmed().toUtf8());
    if (!result.ok) {
        QMessageBox::critical(this, "Login", result.output);
        return;
    }
    m_cloud_config->setText(QFileInfo(config).absoluteFilePath());
    connectToCloud(true);
}

void MainWindow::connectToCloud(bool show_result) {
    if (!QFileInfo(m_cloud_config->text()).isFile()) {
        m_connection_status->setText("Fail");
        m_connection_status->setStyleSheet("font-weight: 700; color: #e66b6b;");
        m_printer_response->setPlainText("Account config does not exist or is not a file.");
        return;
    }
    if (m_cloud_status_process) {
        m_connection_status->setText("Reading…");
        return;
    }
    const QString executable = rustCli();
    if (executable.isEmpty()) {
        m_connection_status->setText("Fail");
        m_connection_status->setStyleSheet("font-weight: 700; color: #e66b6b;");
        m_printer_response->setPlainText("Could not locate the anycubicstudio Rust CLI.");
        if (show_result)
            QMessageBox::critical(this, "Cloud", m_printer_response->toPlainText());
        return;
    }
    const QStringList arguments{"cloud-status", m_cloud_config->text()};
    appendLog("$ " + executable + " " + arguments.join(' '));
    m_connection_status->setText("Reading…");
    m_connection_status->setStyleSheet("font-weight: 700; color: #d6ad5c;");
    m_printer_response->setPlainText(
        "Reading Cloud printers in the background. The editor remains available.");
    m_cloud_connect_button->setEnabled(false);

    auto *process = new QProcess(this);
    m_cloud_status_process = process;
    process->setProcessChannelMode(QProcess::MergedChannels);
    connect(process, &QProcess::finished, this,
            [this, process, show_result](int, QProcess::ExitStatus) {
                finishCloudConnection(process, show_result);
            });
    connect(process, &QProcess::errorOccurred, this,
            [this, process, show_result](QProcess::ProcessError error) {
                if (error == QProcess::FailedToStart)
                    finishCloudConnection(process, show_result, process->errorString());
            });
    QTimer::singleShot(60 * 1000, process, [this, process] {
        if (process != m_cloud_status_process ||
            process->state() == QProcess::NotRunning)
            return;
        process->setProperty("anycubicCloudTimedOut", true);
        process->kill();
    });
    process->start(executable, arguments);
}

void MainWindow::finishCloudConnection(QProcess *process, bool show_result,
                                       const QString &forced_error) {
    // FailedToStart and finished may both be delivered for one process. Only
    // the first completion is allowed to update the GUI and dispose the child.
    if (!process || process != m_cloud_status_process)
        return;
    const bool timed_out = process->property("anycubicCloudTimedOut").toBool();
    QString output = QString::fromUtf8(process->readAll()).trimmed();
    if (!forced_error.isEmpty())
        output = forced_error;
    else if (timed_out)
        output = "Reading Cloud printers timed out after 60 seconds.";
    const bool ok = !timed_out && forced_error.isEmpty() &&
                    process->exitStatus() == QProcess::NormalExit &&
                    process->exitCode() == 0;
    if (output.isEmpty())
        output = ok ? "Done." : "Cloud status command failed without output.";

    m_cloud_status_process = nullptr;
    m_cloud_connect_button->setEnabled(true);
    process->deleteLater();
    appendLog(output);
    m_printer_response->setPlainText(output);
    if (!ok) {
        m_connection_status->setText("Fail");
        m_connection_status->setStyleSheet("font-weight: 700; color: #e66b6b;");
        if (show_result)
            QMessageBox::critical(this, "Cloud", output);
        return;
    }
    QRegularExpression expression("id=Some\\(\\\"?(\\d+)\\\"?\\)");
    auto match = expression.match(output);
    if (!match.hasMatch()) {
        expression.setPattern("id=(\\d+)");
        match = expression.match(output);
    }
    if (!match.hasMatch()) {
        m_connection_status->setText("Fail");
        m_connection_status->setStyleSheet("font-weight: 700; color: #e66b6b;");
        return;
    }
    if (m_printer_id->text().trimmed().isEmpty())
        m_printer_id->setText(match.captured(1));
    m_cloud_printer_output = output;
    {
        const QSignalBlocker blocker(m_printer_selector);
        m_printer_selector->clear();
        const QRegularExpression id_expression("id=Some\\(\\\"?(\\d+)\\\"?\\)");
        const QRegularExpression name_expression("name=Some\\(\\\"([^\\\"]+)\\\"\\)");
        const QRegularExpression model_expression("model=Some\\(\\\"([^\\\"]+)\\\"\\)");
        int selected_index = -1;
        for (const QString &line : output.split('\n')) {
            if (!line.trimmed().startsWith("printer #"))
                continue;
            const auto id_match = id_expression.match(line);
            if (!id_match.hasMatch())
                continue;
            const QString id = id_match.captured(1);
            const auto name_match = name_expression.match(line);
            const auto model_match = model_expression.match(line);
            const QString name = name_match.hasMatch() ? name_match.captured(1) : QString();
            const QString model =
                model_match.hasMatch() ? model_match.captured(1) : QString();
            QString label = !name.isEmpty() ? name : model;
            if (label.isEmpty())
                label = "Anycubic printer";
            if (!model.isEmpty() && model != label)
                label += " — " + model;
            label += " [" + id + "]";
            m_printer_selector->addItem(label, id);
            if (id == m_printer_id->text().trimmed())
                selected_index = m_printer_selector->count() - 1;
        }
        if (m_printer_selector->count() == 0) {
            m_printer_selector->addItem("No detected printers");
            m_printer_selector->setEnabled(false);
        } else {
            m_printer_selector->setEnabled(true);
            m_printer_selector->setCurrentIndex(selected_index);
        }
    }
    updatePrinterPrintCapabilities();
    saveSettings();
    updateActions();
    m_connection_status->setText("Success");
    m_connection_status->setStyleSheet("font-weight: 700; color: #61c98b;");
}

void MainWindow::updatePrinterPrintCapabilities() {
    const QString requested_id = m_printer_id->text().trimmed();
    QString detected_name;
    QString detected_model;
    QString detected_id;
    const QRegularExpression id_expression("id=Some\\(\\\"?(\\d+)\\\"?\\)");
    const QRegularExpression name_expression("name=Some\\(\\\"([^\\\"]+)\\\"\\)");
    const QRegularExpression model_expression("model=Some\\(\\\"([^\\\"]+)\\\"\\)");
    for (const QString &line : m_cloud_printer_output.split('\n')) {
        if (!line.trimmed().startsWith("printer #"))
            continue;
        const auto id_match = id_expression.match(line);
        if (!id_match.hasMatch())
            continue;
        const QString candidate_id = id_match.captured(1);
        if (!requested_id.isEmpty() && candidate_id != requested_id)
            continue;
        detected_id = candidate_id;
        const auto name_match = name_expression.match(line);
        const auto model_match = model_expression.match(line);
        if (name_match.hasMatch())
            detected_name = name_match.captured(1);
        if (model_match.hasMatch())
            detected_model = model_match.captured(1);
        break;
    }

    QString profile_model = !detected_model.isEmpty() ? detected_model : detected_name;
    bool using_saved_profile = false;
    if (!detected_id.isEmpty() && !profile_model.isEmpty()) {
        m_selected_printer_model = profile_model;
        m_selected_printer_model_id = detected_id;
    }
    if (detected_id.isEmpty() && m_cloud_printer_output.isEmpty() &&
        !requested_id.isEmpty() && requested_id == m_selected_printer_model_id &&
        !m_selected_printer_model.isEmpty()) {
        detected_id = requested_id;
        profile_model = m_selected_printer_model;
        using_saved_profile = true;
    }
    const PrintFunctionCapabilities capabilities =
        capabilitiesForPrinterModel(profile_model);
    if (detected_id.isEmpty()) {
        m_printer_model->setText(m_cloud_printer_output.isEmpty()
                                     ? "Not detected — generic capability profile"
                                     : "Selected printer was not found — generic profile");
        m_printer_model->setStyleSheet("color: #8e9bad;");
    } else if (capabilities.model_profile_known) {
        m_printer_model->setText(profile_model +
                                 (using_saved_profile ? " — saved capability profile"
                                                      : " — verified capability profile"));
        m_printer_model->setStyleSheet("color: #61c98b;");
    } else {
        m_printer_model->setText(profile_model + " — generic capability profile");
        m_printer_model->setStyleSheet("color: #d6ad5c;");
    }

    const auto apply = [&](QCheckBox *option, bool supported) {
        option->setEnabled(supported);
        if (!supported)
            option->setChecked(false);
        QString tooltip = option->property("printFunctionDescription").toString();
        if (tooltip.endsWith("</qt>"))
            tooltip.chop(5);
        if (capabilities.model_profile_known) {
            tooltip += supported
                           ? "<br><br><b>Available for the detected " + profile_model +
                                 ".</b></qt>"
                           : "<br><br><b>Unavailable for the detected " + profile_model +
                                 ": its captured Photon Workshop metadata does not expose this "
                                 "setting as editable.</b></qt>";
        } else {
            tooltip +=
                "<br><br><b>Availability is not verified for the selected/generic printer "
                "profile.</b></qt>";
        }
        option->setToolTip(tooltip);
    };
    apply(m_print_preheating, capabilities.preheating);
    apply(m_print_automatic_feed, capabilities.automatic_feed);
    apply(m_print_stirring, capabilities.stirring);
    apply(m_print_intelligent_release, capabilities.intelligent_release);
    apply(m_print_failure_detection, capabilities.failure_detection);
    apply(m_print_light_off_compensation, capabilities.light_off_compensation);
    apply(m_print_smart_speed, capabilities.smart_speed);
    apply(m_print_automatic_top_up, capabilities.automatic_top_up);
    apply(m_print_platform_offset, capabilities.platform_offset);
    apply(m_print_camera_timelapse, capabilities.camera_timelapse);
    apply(m_print_ai_detection, capabilities.ai_detection);

    QString stirring_tooltip =
        m_print_stirring_minutes->property("printFunctionDescription").toString();
    if (stirring_tooltip.endsWith("</qt>"))
        stirring_tooltip.chop(5);
    stirring_tooltip += capabilities.stirring
                            ? "<br><br><b>Availability follows the detected printer "
                              "profile.</b></qt>"
                            : "<br><br><b>Unavailable for the detected printer "
                              "profile.</b></qt>";
    m_print_stirring_minutes->setToolTip(stirring_tooltip);
    m_print_stirring_minutes->setEnabled(capabilities.stirring &&
                                         m_print_stirring->isChecked());
}

bool MainWindow::validateCloudInputs(qulonglong &printer_id) {
    if (!QFileInfo(m_cloud_config->text()).isFile()) {
        QMessageBox::warning(this, "Cloud", "Select a valid account config first.");
        return false;
    }
    bool ok = false;
    printer_id = m_printer_id->text().trimmed().toULongLong(&ok);
    if (!ok || printer_id == 0) {
        QMessageBox::warning(this, "Cloud", "Enter or detect a numeric printer ID.");
        return false;
    }
    return true;
}

void MainWindow::abortOperations() {
    cancelSlice();
    if (m_busy_depth > 0 || !m_print_project_id || m_pending_print_state == PrintState::Idle)
        return;
    qulonglong id = 0;
    if (!validateCloudInputs(id))
        return;
    const QString config = m_cloud_config->text();
    const qulonglong project = m_print_project_id;
    if (QMessageBox::warning(this, "Abort print",
                             QString("Abort the active print on printer %1?").arg(id),
                             QMessageBox::Yes | QMessageBox::No,
                             QMessageBox::No) != QMessageBox::Yes)
        return;
    if (project != m_print_project_id || config != m_cloud_config->text() ||
        id != m_printer_id->text().trimmed().toULongLong()) {
        statusBar()->showMessage("The active print changed while confirming Abort.", 5000);
        return;
    }
    ++m_print_status_revision;
    const auto result = runRust(
        {"cloud-stop-project", config, QString::number(id), QString::number(project)},
        "Aborting print");
    applyPrintOrderResult(result, PrintState::Idle, "Abort");
}

void MainWindow::resetPrintStatus() {
    ++m_print_status_revision;
    m_print_state = PrintState::Unknown;
    m_print_project_id = 0;
    m_pending_print_state.reset();
    updateActions();
    if (!m_non_interactive)
        m_print_status_timer->start(250);
}

void MainWindow::pollPrintStatus() {
    const QString config = m_cloud_config->text();
    const auto id = m_printer_id->text().trimmed().toULongLong();
    if (id == 0 || !QFileInfo(config).isFile())
        return;
    if (m_busy_depth > 0 || m_print_status_process || m_cloud_status_process) {
        m_print_status_timer->start(1000);
        return;
    }
    const QString executable = rustCli();
    if (executable.isEmpty())
        return;
    const quint64 revision = m_print_status_revision;
    m_print_status_process = new QProcess(this);
    startBackgroundCli(m_print_status_process, executable,
                       {"cloud-print-session", config, QString::number(id)}, 30 * 1000,
                       [this, revision](ProcessResult result) {
        m_print_status_process = nullptr;
        if (revision != m_print_status_revision || m_busy_depth > 0) {
            if (!m_print_status_timer->isActive())
                m_print_status_timer->start(1000);
            return;
        }
        const QJsonObject report = QJsonDocument::fromJson(result.output.toUtf8()).object();
        const auto state = result.ok ? report.value("state").toString() : QString();
        const auto project = report.value("project_id").toInteger();
        m_print_state = PrintState::Unknown;
        m_print_project_id = 0;
        if (state == "idle") {
            m_print_state = PrintState::Idle;
        } else if (project > 0 && (state == "active" || state == "printing" || state == "paused")) {
            m_print_project_id = static_cast<qulonglong>(project);
            m_print_state = state == "printing" ? PrintState::Printing :
                            state == "paused" ? PrintState::Paused : PrintState::Active;
        }
        if (m_pending_print_state) {
            const bool changed_project = m_pending_print_project_id != 0 && m_print_project_id != 0 &&
                                         m_pending_print_project_id != m_print_project_id;
            const bool ended = m_pending_print_project_id != 0 && m_print_state == PrintState::Idle;
            if (m_print_state == *m_pending_print_state || changed_project || ended) {
                m_pending_print_state.reset();
            } else if (m_print_state_deadline.hasExpired()) {
                m_pending_print_state.reset();
                statusBar()->showMessage("The printer has not confirmed the last command.", 10000);
            }
        }
        updateActions();
        m_print_status_timer->start(m_pending_print_state ? 5000 : 15000);
    });
}

void MainWindow::applyPrintOrderResult(const ProcessResult &result, PrintState expected,
                                       const QString &title) {
    if (!result.ok) {
        resetPrintStatus();
        QMessageBox::critical(this, title, result.output);
        return;
    }
    m_pending_print_state = expected;
    m_pending_print_project_id = m_print_project_id;
    m_print_state_deadline.setRemainingTime(45000);
    statusBar()->showMessage(result.output, 5000);
    updateActions();
    if (!m_non_interactive)
        m_print_status_timer->start(5000);
}

void MainWindow::requestPrinterStatus() {
    const auto result = runRust({"cloud-status-detail", m_cloud_config->text()},
                                "Reading printer status", 60 * 1000);
    if (result.ok)
        QMessageBox::information(this, "Printer status", result.output);
    else
        QMessageBox::critical(this, "Printer status", result.output);
}

void MainWindow::startBuiltinExposure() {
    qulonglong id = 0;
    if (!validateCloudInputs(id))
        return;
    if (QMessageBox::warning(this, "LCD UV test", "Turn on the built-in UV test pattern?",
                             QMessageBox::Yes | QMessageBox::Cancel,
                             QMessageBox::Cancel) != QMessageBox::Yes)
        return;
    const auto result = runRust(
        {"cloud-exposure-start", m_cloud_config->text(), QString::number(id),
         QString::number(m_exposure_pattern->currentData().toInt()),
         QString::number(m_exposure_duration->value())},
        "Starting LCD test");
    if (!result.ok)
        QMessageBox::critical(this, "LCD test", result.output);
}

void MainWindow::stopBuiltinExposure() {
    qulonglong id = 0;
    if (!validateCloudInputs(id))
        return;
    const auto result = runRust(
        {"cloud-exposure-stop", m_cloud_config->text(), QString::number(id)},
        "Stopping LCD test");
    if (!result.ok)
        QMessageBox::critical(this, "LCD test", result.output);
}

ProcessResult MainWindow::runRust(const QStringList &arguments, const QString &title,
                                  int timeout_ms, const QByteArray &standard_input) {
    ++m_busy_depth;
    updateActions();
    const auto busy_guard = qScopeGuard([this] {
        m_busy_depth = std::max(0, m_busy_depth - 1);
        updateActions();
    });
    const QString executable = rustCli();
    if (executable.isEmpty())
        return {false, "Could not locate the anycubicstudio Rust CLI."};
    QStringList safe = arguments;
    if (!safe.isEmpty() && safe.front() == "cloud-login-complete")
        safe.append("<code via stdin>");
    appendLog("$ " + executable + " " + safe.join(' '));
    QProgressDialog progress(title, "Cancel", 0, 0, this);
    progress.setWindowModality(Qt::WindowModal);
    progress.setMinimumDuration(0);
    progress.setAutoClose(false);
    progress.show();
    // Paint the busy state before process creation/import work begins. Without
    // this explicit event turn Qt showed no feedback during CLI startup.
    QApplication::processEvents(QEventLoop::ExcludeUserInputEvents);
    QProcess process;
    process.setProcessChannelMode(QProcess::MergedChannels);
    process.start(executable, arguments);
    if (!process.waitForStarted(5000))
        return {false, process.errorString()};
    if (!standard_input.isEmpty()) {
        process.write(standard_input);
        process.closeWriteChannel();
    }
    QElapsedTimer timer;
    timer.start();
    while (process.state() != QProcess::NotRunning) {
        process.waitForFinished(80);
        QApplication::processEvents(QEventLoop::AllEvents, 50);
        if (progress.wasCanceled() || timer.elapsed() > timeout_ms) {
            process.kill();
            process.waitForFinished(3000);
            return {false, progress.wasCanceled() ? "Operation cancelled."
                                                  : "Rust API timed out."};
        }
    }
    const QString output = QString::fromUtf8(process.readAll()).trimmed();
    if (!output.isEmpty())
        appendLog(output);
    const bool ok = process.exitStatus() == QProcess::NormalExit && process.exitCode() == 0;
    return {ok, output.isEmpty() ? (ok ? "Done." : "Rust API failed without output.")
                                 : output};
}

QString MainWindow::rustCli() const {
    const QString environment = qEnvironmentVariable("ANYCUBICSTUDIO_CLI");
    if (!environment.isEmpty() && QFileInfo::exists(environment))
        return QFileInfo(environment).absoluteFilePath();
    for (const QString &candidate : {
             QDir(QCoreApplication::applicationDirPath()).filePath("anycubicstudio"),
             QDir::current().filePath("target/release/anycubicstudio"),
             QDir::current().filePath("target/debug/anycubicstudio")})
        if (QFileInfo::exists(candidate))
            return QFileInfo(candidate).absoluteFilePath();
    return {};
}

QByteArray MainWindow::projectJson(const SceneObject *isolated, bool expose_isolated_drill) const {
    const std::array<double, 3> zone{m_zone[0]->value(), m_zone[1]->value(), m_zone[2]->value()};
    const auto print = isolated ? QJsonObject{{"layer_height_mm", m_layer_height->value()}}
                                : printSettingsJson();
    const auto config = projectConfigJson(zone, print);
    const SupportSettings disabled;
    const bool gerber_front_group =
        (isolated && isolated->type == SceneObjectType::Gerber &&
         isolated->pcb.auto_mirror && filenameSuggestsFrontMirror(isolated->path)) ||
        std::any_of(m_objects.begin(), m_objects.end(), [](const auto &candidate) {
            return candidate->visible && candidate->type == SceneObjectType::Gerber &&
                   candidate->pcb.auto_mirror &&
                   filenameSuggestsFrontMirror(candidate->path);
        });
    QJsonArray objects;
    QHash<quint64, int> index_by_id;
    if (!isolated)
        for (const auto &owned : m_objects)
            if (owned->editable)
                index_by_id.insert(owned->id, index_by_id.size());
    const auto append_object = [&](const SceneObject *object) {
        if (!object || !object->editable)
            return;
        QString drill_mode = object->pcb.drill_mode;
        if (isolated == object && expose_isolated_drill)
            drill_mode = "expose";
        const auto transform = isolated && object->isModel() ? defaultProjectTransform()
                                                             : transformJson(*object, gerber_front_group);
        const auto &supports = isolated ? disabled : object->supports;
        auto data = projectObjectJson(*object, transform, supports, drill_mode,
                                      isolated || object->visible);
        if (object->copy_source_id && index_by_id.contains(object->copy_source_id))
            data["copy_source"] = index_by_id.value(object->copy_source_id);
        objects.append(data);
    };
    if (isolated) {
        // A newly imported object is previewed before ownership is transferred
        // to m_objects, so it must be serialized directly rather than found in
        // the current scene collection.
        append_object(isolated);
        if (isolated->isArtwork())
            for (const auto &owned : m_objects)
                if (owned->id != isolated->id && owned->visible && owned->isArtwork())
                    append_object(owned.get());
    } else {
        for (const auto &owned : m_objects)
            append_object(owned.get());
    }
    return QJsonDocument(QJsonObject{{"config", config}, {"objects", objects}})
        .toJson(QJsonDocument::Indented);
}

QString MainWindow::makeTemporaryPath(const QString &suffix) const {
    QTemporaryFile file(QDir::temp().filePath("anycubic-gui-XXXXXX" + suffix));
    file.setAutoRemove(false);
    if (!file.open())
        return {};
    const QString path = file.fileName();
    file.close();
    QFile::remove(path);
    return path;
}

bool MainWindow::writeTemporaryProject(QString &path, QString &error,
                                       const SceneObject *isolated,
                                       bool expose_isolated_drill) const {
    path = makeTemporaryPath(".json");
    if (path.isEmpty()) {
        error = "Could not allocate a temporary project file.";
        return false;
    }
    QFile file(path);
    if (!file.open(QIODevice::WriteOnly | QIODevice::Truncate)) {
        error = file.errorString();
        return false;
    }
    if (file.write(projectJson(isolated, expose_isolated_drill)) < 0) {
        error = file.errorString();
        file.remove();
        return false;
    }
    return true;
}

MainWindow::EditorSnapshot MainWindow::captureSnapshot() const {
    EditorSnapshot snapshot;
    snapshot.support_buffer_generation = m_view->supportBufferGeneration();
    snapshot.objects.reserve(m_objects.size());
    for (const auto &object : m_objects) {
        snapshot.objects.push_back(*object);
        // Retain support placement and only borrow vertices from the same packed buffer.
        snapshot.objects.back().live_supports.clear();
    }
    snapshot.default_supports = m_default_supports;
    snapshot.default_pcb = m_default_pcb;
    for (int axis = 0; axis < 3; ++axis)
        snapshot.zone[axis] = m_zone[axis]->value();
    snapshot.print = printSettingsJson();
    return snapshot;
}

void MainWindow::restoreSnapshot(const EditorSnapshot &snapshot) {
    m_restoring_history = true;
    m_loading_controls = true;
    auto previous = std::move(m_objects);
    m_objects.clear();
    m_objects.reserve(snapshot.objects.size());
    quint64 maximum_id = 0;
    for (const SceneObject &object : snapshot.objects) {
        auto restored = std::make_unique<SceneObject>(object);
        const auto cached_supports = object.live_valid
            ? m_view->cachedSupports(object.id, snapshot.support_buffer_generation) : std::nullopt;
        const auto ready = std::find_if(previous.begin(), previous.end(), [&](const auto &candidate) {
            return candidate->live_valid && candidate->id == object.id &&
                   candidate->sourcePath() == object.sourcePath() &&
                   candidate->workshop_node == object.workshop_node &&
                   candidate->support_source_xy == object.support_source_xy;
        });
        // scheduleLive checks the shape key before painting the restored plate.
        // An undo of a planar edit can keep the current support mesh in memory.
        if (cached_supports) {
            restored->live_supports = *cached_supports;
        } else if (ready != previous.end()) {
            auto &cached = **ready;
            restored->live_supports = std::move(cached.live_supports);
            restored->live_automatic_contacts = std::move(cached.live_automatic_contacts);
            restored->live_key = std::move(cached.live_key);
            restored->live_requested_xy = cached.live_requested_xy;
            restored->live_source_xy = cached.live_source_xy;
            restored->live_support_origin = cached.live_support_origin;
            restored->live_support_rotation_z = cached.live_support_rotation_z;
            restored->live_support_minimum = cached.live_support_minimum;
            restored->live_support_maximum = cached.live_support_maximum;
            restored->live_lift = cached.live_lift;
            restored->live_support_count = cached.live_support_count;
            restored->live_dirty = false;
            restored->live_valid = true;
        } else {
            restored->live_key.reset();
            restored->live_lift = 0.0;
            restored->live_support_count = 0;
            restored->live_dirty = true;
            restored->live_valid = false;
        }
        constrainModelZ(*restored);
        m_objects.push_back(std::move(restored));
        maximum_id = std::max(maximum_id, object.id);
    }
    m_next_object_id = std::max(m_next_object_id, maximum_id + 1);
    for (auto &object : m_objects)
        if (object->copy_source_id)
            syncLinkedCopy(*object, *linkedSource(*object));
    const QString previous_imported_path = m_imported_pwsz_path;
    m_imported_pwsz_path.clear();
    m_imported_pwsz_is_pcb = false;
    m_imported_pwsz_exposure = 0.0;
    const auto imported = std::find_if(
        m_objects.rbegin(), m_objects.rend(), [](const auto &object) {
            return object->type == SceneObjectType::PrintJob;
        });
    if (imported != m_objects.rend()) {
        m_imported_pwsz_path = (*imported)->path;
        m_imported_pwsz_is_pcb = (*imported)->visual.layers.size() == 1;
        m_imported_pwsz_exposure = (*imported)->pcb.exposure;
        m_slice_output_path = m_imported_pwsz_path;
    } else if (!previous_imported_path.isEmpty() &&
               m_slice_output_path == previous_imported_path) {
        m_slice_output_path.clear();
    }
    m_default_supports = snapshot.default_supports;
    m_default_pcb = snapshot.default_pcb;
    for (int axis = 0; axis < 3; ++axis)
        m_zone[axis]->setValue(snapshot.zone[axis]);
    setPrintSettings(snapshot.print);
    m_loading_controls = false;
    m_restoring_history = false;
    syncPrintSettingsHistoryBaseline();
    m_view->setBuildVolume(
        QVector3D(snapshot.zone[0], snapshot.zone[1], snapshot.zone[2]));
    invalidateSlice(false);
    refreshObjectList();
    refreshView(!m_view->restoreObjectInstances(previous, m_objects));
    refreshPropertyPanels();
}

void MainWindow::pushHistory(EditorSnapshot snapshot) {
    if (!m_history_enabled || m_restoring_history)
        return;
    m_history_coalescing = false;
    if (m_history_timer)
        m_history_timer->stop();
    m_undo_history.push_back(std::move(snapshot));
    // Scene previews can contain millions of contour/vertex values; keep a
    // bounded but useful history instead of allowing snapshots to exhaust RAM.
    if (m_undo_history.size() > 20)
        m_undo_history.erase(m_undo_history.begin());
    m_redo_history.clear();
    updateHistoryActions();
}

void MainWindow::recordHistory(bool coalesce) {
    if (!m_history_enabled || m_restoring_history)
        return;
    if (coalesce && m_history_coalescing) {
        m_history_timer->start();
        return;
    }
    pushHistory(captureSnapshot());
    if (coalesce) {
        m_history_coalescing = true;
        m_history_timer->start();
    }
}

void MainWindow::undo() {
    if (m_busy_depth > 0 || m_undo_history.empty())
        return;
    m_history_coalescing = false;
    m_history_timer->stop();
    m_redo_history.push_back(captureSnapshot());
    EditorSnapshot snapshot = std::move(m_undo_history.back());
    m_undo_history.pop_back();
    restoreSnapshot(snapshot);
    updateHistoryActions();
}

void MainWindow::redo() {
    if (m_busy_depth > 0 || m_redo_history.empty())
        return;
    m_history_coalescing = false;
    m_history_timer->stop();
    m_undo_history.push_back(captureSnapshot());
    EditorSnapshot snapshot = std::move(m_redo_history.back());
    m_redo_history.pop_back();
    restoreSnapshot(snapshot);
    updateHistoryActions();
}

void MainWindow::updateHistoryActions() {
    if (m_undo_action)
        m_undo_action->setEnabled(m_busy_depth == 0 && !m_manual_edit && !m_undo_history.empty());
    if (m_redo_action)
        m_redo_action->setEnabled(m_busy_depth == 0 && !m_manual_edit && !m_redo_history.empty());
}

bool MainWindow::runNavigationSmokeTest(QString &error) {
    show();
    QApplication::processEvents();
    return m_view->runNavigationSmokeTest(error);
}

bool MainWindow::runHistorySmokeTest(QString &error) {
    SceneObject *object = nullptr;
    for (auto &candidate : m_objects)
        if (candidate->editable) {
            object = candidate.get();
            break;
        }
    if (!object) {
        error = "history smoke test needs one editable scene object";
        return false;
    }
    for (auto &candidate : m_objects)
        candidate->selected = candidate.get() == object;
    refreshObjectList();
    refreshPropertyPanels();

    const QVector3D original_minimum = object->visual.minimum;
    const QVector3D original_maximum = object->visual.maximum;
    const float original_first_vertex = object->visual.model_vertices.isEmpty()
                                            ? 0.0f
                                            : object->visual.model_vertices.front();
    object->move.setX(object->move.x() + 1.0f);
    transformVisual(*object, static_cast<int>(PrintView::GizmoMode::Move),
                    QVector3D(1.0f, 0.0f, 0.0f));
    if ((!object->visual.model_vertices.isEmpty() &&
         object->visual.model_vertices.front() != original_first_vertex) ||
        std::abs(object->visual.minimum.x() - (original_minimum.x() + 1.0f)) > 1.0e-5f) {
        error = "GPU transform path rewrote model vertices or failed to update bounds";
        return false;
    }
    object->move.setX(object->move.x() - 1.0f);
    transformVisual(*object, static_cast<int>(PrintView::GizmoMode::Move),
                    QVector3D(-1.0f, 0.0f, 0.0f));
    if ((object->visual.minimum - original_minimum).length() > 1.0e-4f ||
        (object->visual.maximum - original_maximum).length() > 1.0e-4f) {
        error = "GPU transform round-trip did not restore bounds";
        return false;
    }
    m_view->updateObjectTransforms(m_objects);

    const bool original_uniform_scaling = m_uniform_scaling->isChecked();
    m_uniform_scaling->setChecked(false);
    if (object->isModel()) {
        const auto original_rotation = object->rotate;
        const auto original_position = object->move;
        const float original_z = object->move.z();
        const float original_y_scale = object->scale.y();
        m_rotate[0]->setValue(37.0);
        m_rotate[1]->setValue(-26.0);
        m_rotate[2]->setValue(19.0);
        m_scale[1]->setValue(0.8);
        if ((object->move - original_position).length() > 1.0e-6f) {
            error = "Editing rotation or scale changed the saved model placement";
            return false;
        }
        m_move[2]->setValue(4.0);
        QString project_path;
        if (!writeTemporaryProject(project_path, error)) return false;
        const QString scene_path = makeTemporaryPath(".acv");
        const auto result = runRust({"project-model-viewer-scene", project_path, "0", scene_path},
                                    "Checking rotated geometry", 60000);
        QFile::remove(project_path);
        SceneData rust_scene;
        const bool loaded = result.ok && loadScene(scene_path, rust_scene, error);
        QFile::remove(scene_path);
        if (!loaded) {
            if (!result.ok) error = result.output;
            return false;
        }
        const auto &viewer_vertices = object->visual.model_vertices;
        const auto &rust_vertices = rust_scene.model_vertices;
        if (viewer_vertices.size() != rust_vertices.size() ||
            (object->visual.minimum - rust_scene.minimum).length() > 0.001f ||
            (object->visual.maximum - rust_scene.maximum).length() > 0.001f) {
            error = "rotated Viewer's bounds disagree with Rust";
            return false;
        }
        for (qsizetype i = 0; i < viewer_vertices.size(); i += 6) {
            const QVector3D in_viewer = object->display_transform.map(
                {viewer_vertices[i], viewer_vertices[i + 1], viewer_vertices[i + 2]});
            const QVector3D in_rust{rust_vertices[i], rust_vertices[i + 1], rust_vertices[i + 2]};
            if ((in_viewer - in_rust).length() > 0.001f) {
                error = "rotated Viewer's vertices disagree with Rust";
                return false;
            }
        }
        m_move[2]->setValue(original_z);
        m_scale[1]->setValue(original_y_scale);
        for (int axis = 0; axis < 3; ++axis)
            m_rotate[axis]->setValue(original_rotation[axis]);
    }

    const auto original_scale = object->scale;
    m_uniform_scaling->setChecked(true);
    m_scale[0]->setValue(0.5);
    if (std::abs(object->scale.x() - 0.5f) > 1.0e-5f ||
        (object->isModel() && object->scale != QVector3D(0.5f, 0.5f, 0.5f))) {
        error = "Uniform scaling did not accept a fractional value on all axes";
        return false;
    }
    m_uniform_scaling->setChecked(false);
    for (int axis = 0; axis < 3; ++axis)
        m_scale[axis]->setValue(original_scale[axis]);
    m_uniform_scaling->setChecked(original_uniform_scaling);

    m_history_coalescing = false;
    m_history_timer->stop();
    const float original_x = object->move.x();
    m_move[0]->setValue(original_x + 1.0f);
    const float edited_x = m_move[0]->value();
    m_history_coalescing = false;
    m_history_timer->stop();
    undo();
    if (m_objects.empty() || std::abs(m_objects.front()->move.x() - original_x) > 1.0e-5f) {
        error = "Ctrl+Z transform state was not restored";
        return false;
    }
    redo();
    if (m_objects.empty() ||
        std::abs(m_objects.front()->move.x() - edited_x) > 1.0e-5f) {
        error = "Ctrl+Shift+Z transform state was not restored";
        return false;
    }
    const auto original_print = printSettingsJson();
    m_exposure->setValue(m_exposure->value() + 0.1);
    m_wait_before_lift[1]->setValue(m_wait_before_lift[1]->value() + 0.1);
    m_motion[0][1].retract->setValue(m_motion[0][1].retract->value() + 0.1);
    m_shrinkage[2]->setValue(m_shrinkage[2]->value() + 0.1);
    const auto edited_print = printSettingsJson();
    m_history_coalescing = false;
    m_history_timer->stop();
    undo();
    if (printSettingsJson() != original_print) {
        error = "Ctrl+Z print setting was not restored";
        return false;
    }
    redo();
    if (printSettingsJson() != edited_print) {
        error = "Ctrl+Shift+Z print setting was not restored";
        return false;
    }
    return true;
}

bool MainWindow::runSupportPreviewSmokeTest(QString &error) {
    if (!PrintView::runSupportPickingSmokeTest(error))
        return false;
    if (!supportPreviewDepthRegression()) {
        error = "Support preview depth ordering or coplanar seam regression";
        return false;
    }
    const QSignalBlocker continuous_signals(m_continuous_support_update);
    const bool continuous = m_continuous_support_update->isChecked();
    m_continuous_support_update->setChecked(true);
    const auto restore_continuous = qScopeGuard([&] {
        m_continuous_support_update->setChecked(continuous);
    });
    SceneObject *model = nullptr;
    for (auto &candidate : m_objects) {
        candidate->selected = false;
        if (!model && candidate->isModel())
            model = candidate.get();
    }
    if (!model) {
        error = "support preview smoke test needs one imported model";
        return false;
    }
    model->selected = true;
    refreshObjectList();
    refreshPropertyPanels();
    m_tabs->setCurrentWidget(m_support_panel);
    if (model->workshop_saved_supports) {
        const auto preset = std::find_if(
            m_builtin_support_presets.begin(), m_builtin_support_presets.end(),
            [&](const NamedSupportPreset &entry) {
                return entry.settings.support_type == model->supports.support_type;
            });
        if (preset != m_builtin_support_presets.end() && m_support_preset->currentText() != preset->name) {
            error = "imported support preset did not appear in the selector: " + preset->name;
            return false;
        }
    }
    // Exercise the worker and UI events without requiring a GL context.
    m_view->hide();
    setAttribute(Qt::WA_DontShowOnScreen, true);
    show();
    QApplication::setActiveWindow(this);
    QApplication::processEvents();

    // Exercise real wheel delivery (including the spinbox's child editor).
    m_support_tip->setFocus();
    QApplication::processEvents();
    const double untouched_base = m_support_base->value();
    const int untouched_structure = m_support_structure->currentIndex();
    QWidget *focused_before = QApplication::focusWidget();
    for (QWidget *target : {static_cast<QWidget *>(m_support_base),
                            static_cast<QWidget *>(m_support_base->findChild<QLineEdit *>()),
                            static_cast<QWidget *>(m_support_structure)}) {
        if (!target) continue;
        QWheelEvent wheel(QPointF(4, 4), target->mapToGlobal(QPoint(4, 4)),
                          QPoint(), QPoint(0, -120), Qt::NoButton, Qt::NoModifier,
                          Qt::NoScrollPhase, false);
        QApplication::sendEvent(target, &wheel);
    }
    if (m_support_base->value() != untouched_base ||
        m_support_structure->currentIndex() != untouched_structure ||
        QApplication::focusWidget() != focused_before) {
        error = "unfocused wheel changed the field or stole focus";
        hide();
        return false;
    }
    // Every library preset must survive the editor limits and serialization.
    for (const auto &preset : m_builtin_support_presets) {
        applySupportPreset(m_support_preset->findText(preset.name));
        applySupportsLive();
        if (!sameSupportSettings(model->supports, preset.settings)) {
            error = "preset changed while loading controls: " + preset.name;
            const QJsonObject expected = supportJson(preset.settings);
            const QJsonObject actual = supportJson(model->supports);
            for (auto it = expected.begin(); it != expected.end(); ++it)
                if (actual.value(it.key()) != it.value())
                    error += QString("; %1: %2 -> %3").arg(it.key(),
                        QString::fromUtf8(QJsonDocument(QJsonArray{it.value()}).toJson(QJsonDocument::Compact)),
                        QString::fromUtf8(QJsonDocument(QJsonArray{actual.value(it.key())}).toJson(QJsonDocument::Compact)));
            hide();
            return false;
        }
    }
    if (m_builtin_support_presets.empty()) {
        error = "Rust support preset API is unavailable; rebuild the shared library";
        hide();
        return false;
    }
    // Z=0 must be stable Auto placement. Invalidating the live cache may hide
    // stale support triangles, but must not reset the model lift while the
    // worker is calculating. A positive field value switches to exact/fixed Z.
    m_move[2]->setValue(0.0);
    updateAutomaticSupportLift(*model);
    const double automatic_lift = model->live_lift;
    if (automatic_lift <= 0.0) {
        error = "support Auto Z produced no model lift";
        hide();
        return false;
    }
    model->live_key.reset();
    scheduleLive();
    if (std::abs(model->live_lift - automatic_lift) > 1.0e-9) {
        error = "live invalidation reset the stable automatic model lift";
        hide();
        return false;
    }
    m_move[2]->setValue(0.5);
    if (std::abs(model->live_lift) > 1.0e-9) {
        error = "positive Z offset did not disable automatic support lift";
        hide();
        return false;
    }
    m_move[2]->setValue(0.0);
    if (std::abs(model->live_lift - automatic_lift) > 1.0e-9) {
        error = "returning Z offset to zero did not restore Auto lift";
        hide();
        return false;
    }

    // Cross-bar settings are inline. The legacy brace shape selector is
    // intentionally absent from the Workshop editor.
    m_support_reinforcement->setChecked(false);
    m_support_reinforcement->setChecked(true);
    QApplication::processEvents();
    if (m_support_reinforcement_pattern->isVisible() ||
        !m_support_reinforcement_thickness->parentWidget() ||
        m_support_reinforcement_thickness->isHidden()) {
        error = "conditional support editor escaped its form as a floating mini-window";
        hide();
        return false;
    }
    // Offscreen Qt can deactivate the parent when its tool popup is raised.
    // Establish real focus immediately before delivering the wheel event.
    QApplication::setActiveWindow(this);
    m_support_spacing->setFocus();
    const double distance_before = m_support_spacing->value();
    QWheelEvent distance_wheel(QPointF(4, 4), m_support_spacing->mapToGlobal(QPoint(4, 4)),
                               QPoint(), QPoint(0, 120), Qt::NoButton, Qt::NoModifier,
                               Qt::NoScrollPhase, false);
    QApplication::sendEvent(m_support_spacing, &distance_wheel);
    if (std::abs(m_support_spacing->value() - distance_before - 0.1) > 1e-9 ||
        std::abs(model->supports.spacing - m_support_spacing->value()) > 1e-9) {
        error = QString("focused anchor-distance wheel did not change by 0.1 mm or did not synchronize (%1 -> %2, model %3, focus %4)")
            .arg(distance_before).arg(m_support_spacing->value()).arg(model->supports.spacing)
            .arg(QApplication::focusWidget() ? QApplication::focusWidget()->metaObject()->className() : "none");
        hide();
        return false;
    }
    m_support_spacing->setValue(distance_before);
    m_live_test = true;
    scheduleLive();
    int heartbeats = 0;
    QTimer heartbeat;
    heartbeat.setInterval(10);
    connect(&heartbeat, &QTimer::timeout, this, [&] { ++heartbeats; });
    heartbeat.start();
    const auto await_live = [&]() {
        QElapsedTimer timer;
        timer.start();
        while (m_live->pending() && timer.elapsed() < 180000)
            QApplication::processEvents(QEventLoop::AllEvents, 10);
        if (m_live->pending() || !model->live_valid || model->live_supports.isEmpty()) {
            error = "Live support generation failed: " + m_live_status->text() + "\n" + m_live_status->toolTip();
            return false;
        }
        if (model->rotate.z() == model->support_rotation_z &&
            model->move.toVector2D() == model->live_requested_xy &&
            !model->liveSupportTransform().isIdentity()) {
            error = "Live supports shifted away from their generated plate position";
            return false;
        }
        return true;
    };
    if (!await_live()) { hide(); return false; }
    const auto initial = model->live_supports;
    const auto original_placement = model->liveSupportTransform();
    const double original_yaw = m_rotate[2]->value();
    const auto report_before_yaw = m_live->lastReport();
    m_rotate[2]->setValue(original_yaw > 300.0 ? original_yaw - 30.0 : original_yaw + 30.0);
    if (m_live->pending() || !model->live_valid || model->live_supports != initial ||
        m_live->lastReport() != report_before_yaw || model->liveSupportTransform() == original_placement) {
        error = "Rotate Z did not move the existing support mesh in place";
        hide(); return false;
    }
    m_rotate[0]->setValue(25.0);
    m_rotate[1]->setValue(15.0);
    if (!await_live()) { hide(); return false; }
    if (model->live_supports == initial ||
        m_live->lastReport().value("objects").toArray().first().toObject().value("geometry_hit").toBool()) {
        error = "Live supports reused the previous model orientation";
        hide(); return false;
    }
    if ((model->live_support_origin -
         model->supportReferenceOrigin(model->live_requested_xy)).lengthSquared() > 1.0e-8f) {
        error = "Live supports lost their reference pose after a combined yaw and tilt";
        hide(); return false;
    }
    m_rotate[2]->setValue(original_yaw);
    m_support_reinforcement->setChecked(true);
    // Several rapid edits must coalesce to the last configuration.
    const double thickness = m_support_reinforcement_thickness->value();
    m_support_reinforcement_thickness->setValue(thickness + 0.1);
    m_support_reinforcement_thickness->setValue(thickness + 0.2);
    m_support_reinforcement_thickness->setValue(thickness + 0.3);
    if (model->live_valid) {
        error = "Changed object retained stale live geometry as current";
        hide(); return false;
    }
    if (!await_live()) { hide(); return false; }
    if (!m_live->lastReport().value("objects").toArray().first().toObject().value("geometry_hit").toBool()) {
        error = "Brace edit did not reuse model/layer cache";
        hide(); return false;
    }
    if (heartbeats < 2) {
        error = "UI event loop did not progress during calculation";
        hide(); return false;
    }
    QElapsedTimer preview_timer;
    preview_timer.start();
    QApplication::setActiveWindow(this);
    m_support_spacing->setFocus();
    QApplication::processEvents();
    syncSupportPreview();
    while (!m_support_preview->ready() && m_support_preview->error().isEmpty() && preview_timer.elapsed() < 15000)
        QApplication::processEvents(QEventLoop::AllEvents, 10);
    if (!m_support_preview->ready() || !m_support_preview->isVisible()) {
        error = "Focused support preview failed: " + m_support_preview->error();
        hide(); return false;
    }
    m_object_list->setFocus();
    QApplication::processEvents();
    syncSupportPreview();
    if (m_support_preview->isVisible()) {
        error = "Support preview did not hide when focus left support editors";
        hide(); return false;
    }
    qInfo() << "Live test: UI heartbeats" << heartbeats << "final report" << m_live->lastReport();
    // Cancellation must also work with a queued debounce when the window closes.
    m_support_spacing->setValue(m_support_spacing->value() + 0.1);
    m_live->cancel();
    hide();
    return true;
}

bool MainWindow::runPwszWorkflowSmokeTest(QString &error) {
    const auto imported = std::find_if(
        m_objects.rbegin(), m_objects.rend(), [](const auto &object) {
            return object->type == SceneObjectType::PrintJob;
        });
    if (imported == m_objects.rend()) {
        error = "test needs one imported PWSZ";
        return false;
    }
    const QString expected = (*imported)->path;
    if (m_last_pwsz != expected || m_slice_output_path != expected) {
        error = "imported PWSZ is not the current Run and Slice output target";
        return false;
    }

    QMimeData mime;
    mime.setUrls({QUrl::fromLocalFile(expected)});
    QDragEnterEvent drag(QPoint(4, 4), Qt::CopyAction, &mime, Qt::LeftButton,
                         Qt::NoModifier);
    dragEnterEvent(&drag);
    if (!drag.isAccepted()) {
        error = "PWSZ drag-and-drop was not accepted";
        return false;
    }

    invalidateSlice();
    if (m_last_pwsz != expected || !m_print_action->isEnabled()) {
        error = "an unsliced scene edit discarded the imported PWSZ Run target";
        return false;
    }
    return true;
}

void MainWindow::appendLog(const QString &text) {
    const QString message = text.trimmed();
    if (message.isEmpty())
        return;
    if (m_log)
        m_log->appendPlainText(message);
    if (m_non_interactive)
        qInfo().noquote() << message;
}
