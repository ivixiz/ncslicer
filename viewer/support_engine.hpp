#pragma once

#include <QCoreApplication>
#include <QDir>
#include <QLibrary>
#include <QJsonArray>
#include <QJsonDocument>
#include <QJsonObject>
#include <cstddef>
#include <cstdint>

// A single library provides both presets and preview geometry. The GUI never
// carries a second implementation of support dimensions or topology.
inline QLibrary &supportEngineLibrary() {
    static QLibrary library(QDir(QCoreApplication::applicationDirPath())
                                .filePath("libanycubicstudio"));
    library.setLoadHints(QLibrary::PreventUnloadHint);
    if (!library.isLoaded())
        library.load();
    return library;
}

using SupportPreviewFunction = const char *(*)(const char *);
inline SupportPreviewFunction supportPreviewFunction() {
    return reinterpret_cast<SupportPreviewFunction>(
        supportEngineLibrary().resolve("anycubic_support_preview_json"));
}

inline QJsonArray supportEnginePresets() {
    using Function = const char *(*)();
    const auto function = reinterpret_cast<Function>(
        supportEngineLibrary().resolve("anycubic_support_presets_json"));
    return function ? QJsonDocument::fromJson(QByteArray(function())).array() : QJsonArray{};
}

inline QJsonDocument supportEngineScript(const QByteArray &data) {
    using Function = const char *(*)(const std::uint8_t *, std::size_t);
    const auto function = reinterpret_cast<Function>(
        supportEngineLibrary().resolve("anycubic_support_script_json"));
    if (!function)
        return QJsonDocument(QJsonObject{{"error", "Support script importer is unavailable."}});
    return QJsonDocument::fromJson(QByteArray(function(
        reinterpret_cast<const std::uint8_t *>(data.constData()), data.size())));
}
