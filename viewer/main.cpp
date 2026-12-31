#include "main_window.hpp"

#include <QApplication>
#include <QCoreApplication>
#include <QDebug>
#include <QFileInfo>
#include <QIcon>
#include <QOpenGLContext>
#include <QOpenGLFunctions>
#include <QPixmap>
#include <QSettings>
#include <QSurfaceFormat>
#include <QWindow>

#ifdef Q_OS_LINUX
#include <unistd.h>
#endif

namespace {
// Qt can crash in QPlatformBackingStore::rhiFlush on the first expose
// after context creation fails. Check before constructing a QOpenGLWidget.
bool checkViewportContext() {
    QOpenGLContext context;
    context.setFormat(QSurfaceFormat::defaultFormat());
    if (!context.create() || context.isOpenGLES() || context.format().version() < qMakePair(3, 3))
        return false;
    // Use a hidden window. Hybrid GLX can render to windows even if
    // offscreen pbuffers on the same display are unavailable.
    QWindow surface;
    surface.setSurfaceType(QSurface::OpenGLSurface);
    surface.setFormat(context.format());
    surface.resize(1, 1);
    surface.create();
    if (!surface.handle() || !context.makeCurrent(&surface))
        return false;
    const auto *renderer = context.functions()->glGetString(GL_RENDERER);
    if (renderer)
        qInfo() << "OpenGL renderer:" << reinterpret_cast<const char *>(renderer);
    context.doneCurrent();
    return renderer != nullptr;
}

#ifdef Q_OS_LINUX
// GLX has already selected a vendor by the time Qt reports failure.
// Retry in a fresh process image, once per fallback, before opening files.
void retryX11Graphics(QList<QByteArray> &arguments) {
    if (QGuiApplication::platformName() != "xcb")
        return;
    if (qgetenv("__GLX_VENDOR_LIBRARY_NAME") != "mesa") {
        if (!qputenv("__GLX_VENDOR_LIBRARY_NAME", "mesa"))
            return;
        if (!qEnvironmentVariableIsSet("DRI_PRIME"))
            qputenv("DRI_PRIME", "1");
        qWarning() << "OpenGL unavailable. Retrying with Mesa on the alternate GPU.";
    } else if (qgetenv("LIBGL_ALWAYS_SOFTWARE") != "1") {
        if (!qputenv("LIBGL_ALWAYS_SOFTWARE", "1"))
            return;
        qunsetenv("DRI_PRIME");
        qWarning() << "Retrying with Mesa software rendering.";
    } else {
        return;
    }
    QList<char *> args;
    for (auto &arg : arguments)
        args.append(arg.data());
    args.append(nullptr);
    execv("/proc/self/exe", args.data());
    qErrnoWarning("Could not restart NCSlicer");
}
#endif
} // namespace

int main(int argc, char *argv[]) {
    Q_INIT_RESOURCE(icons);

    QSurfaceFormat format;
    format.setRenderableType(QSurfaceFormat::OpenGL);
    format.setVersion(3, 3);
    format.setProfile(QSurfaceFormat::CoreProfile);
    format.setDepthBufferSize(24);
    format.setStencilBufferSize(8);
    format.setSamples(4);
    QSurfaceFormat::setDefaultFormat(format);

#ifdef Q_OS_LINUX
    // QApplication consumes Qt-specific flags and can reorder argv.
    QList<QByteArray> originalArguments;
    for (int i = 0; i < argc; ++i)
        originalArguments.append(QByteArray(argv[i]));
#endif
    QApplication application(argc, argv);
    QCoreApplication::setApplicationName("NCSlicer");
    QCoreApplication::setOrganizationName("NCSlicer");
    const QIcon application_icon(":/icons/applogo.svg");
    application.setWindowIcon(application_icon);
    {
        QSettings settings;
        if (settings.allKeys().isEmpty()) {
            const QSettings previous("AnycubicStudioCommunity", "Anycubic Studio");
            for (const auto &key : previous.allKeys())
                settings.setValue(key, previous.value(key));
        }
    }
    const QStringList required_icons = {
        ":/icons/abort.png",  ":/icons/redo.png",   ":/icons/undo.png",
        ":/icons/scale.png",  ":/icons/move.png",   ":/icons/pause.png",
        ":/icons/status.png", ":/icons/resume.png", ":/icons/run.png",
        ":/icons/slice.png",  ":/icons/fit.png",    ":/icons/import.png",
        ":/icons/rotate.png", ":/icons/layout.png", ":/icons/recent.png",
        ":/icons/save.png", ":/icons/zoomBox.png", ":/icons/applogo.svg",
        ":/icons/icons/layout_40.png", ":/icons/icons/infill_40.png",
        ":/icons/icons/filter_40.png",
    };
    for (const QString &path : required_icons) {
        if (QPixmap(path).isNull()) {
            qCritical().noquote() << "Embedded toolbar icon is missing or invalid:" << path;
            return 4;
        }
    }
    QStringList initial_files;
    const QStringList arguments = application.arguments();
    bool smoke_import = false;
    bool smoke_history = false;
    bool smoke_pattern = false;
    bool smoke_navigation = false;
    bool smoke_support_preview = false;
    bool smoke_pwsz_workflow = false;
    for (int index = 1; index < arguments.size(); ++index) {
        if (arguments[index] == "--smoke-import") {
            smoke_import = true;
            continue;
        }
        if (arguments[index] == "--smoke-history") {
            smoke_import = true;
            smoke_history = true;
            continue;
        }
        if (arguments[index] == "--smoke-pattern") {
            smoke_import = true;
            smoke_pattern = true;
            continue;
        }
        if (arguments[index] == "--smoke-navigation") {
            smoke_import = true;
            smoke_navigation = true;
            continue;
        }
        if (arguments[index] == "--smoke-support-preview" || arguments[index] == "--smoke-live") {
            smoke_import = true;
            smoke_support_preview = true;
            continue;
        }
        if (arguments[index] == "--smoke-pwsz-workflow") {
            smoke_import = true;
            smoke_pwsz_workflow = true;
            continue;
        }
        initial_files.append(QFileInfo(arguments[index]).absoluteFilePath());
    }
    // Import and backend smoke tests run without exposing the viewport.
    if ((!smoke_import || smoke_navigation) && !checkViewportContext()) {
#ifdef Q_OS_LINUX
        retryX11Graphics(originalArguments);
#endif
        qCritical() << "NCSlicer requires desktop OpenGL 3.3. Check your graphics driver"
                       " and restart the system if it was recently updated.";
        return 8;
    }
    MainWindow window(initial_files, nullptr, smoke_import);
    if (smoke_import) {
        const auto expected = static_cast<std::size_t>(initial_files.size());
        if (window.importedSourceCount() != expected) {
            qCritical().noquote()
                << QString("Import smoke test failed: imported %1 of %2 file(s).")
                       .arg(window.importedSourceCount())
                       .arg(expected);
            return 2;
        }
        qInfo().noquote()
            << QString("Import smoke test passed: %1 file(s), %2 object(s).")
                   .arg(expected).arg(window.importedObjectCount());
        if (smoke_navigation) {
            QString error;
            if (!window.runNavigationSmokeTest(error)) {
                qCritical().noquote() << "Navigation smoke test failed:" << error;
                return 7;
            }
        }
        if (smoke_pattern) {
            QString error;
            if (!window.runLinearPatternSmokeTest(error)) {
                qCritical().noquote() << "Linear pattern smoke test failed:" << error;
                return 9;
            }
            qInfo() << "Linear pattern smoke test passed.";
        }
        if (smoke_history) {
            QString error;
            if (!window.runHistorySmokeTest(error)) {
                qCritical().noquote() << "History smoke test failed:" << error;
                return 3;
            }
            qInfo().noquote() << "History smoke test passed: transform and setting undo/redo.";
        }
        if (smoke_support_preview) {
            QString error;
            if (!window.runSupportPreviewSmokeTest(error)) {
                qCritical().noquote() << "Live supports smoke test failed:" << error;
                return 5;
            }
            qInfo().noquote()
                << "Live supports smoke test passed: background calculation, cache, edit coalescing, UI events.";
        }
        if (smoke_pwsz_workflow) {
            QString error;
            if (!window.runPwszWorkflowSmokeTest(error)) {
                qCritical().noquote() << "PWSZ workflow smoke test failed:" << error;
                return 6;
            }
            qInfo().noquote()
                << "PWSZ workflow smoke test passed: drop acceptance and Run/Slice target.";
        }
        return 0;
    }
    window.show();
    return application.exec();
}
