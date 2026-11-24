#pragma once

#include <QImage>
#include <QVector3D>
#include <algorithm>
#include <array>
#include <cmath>
#include <limits>
#include <vector>

// Small orthographic depth buffer for the support popup. It needs no OpenGL
// context and, unlike centroid-sorted QPainter polygons, correctly resolves
// intersecting solids, foot caps and coplanar triangle seams.
class SupportPreviewRaster {
public:
    explicit SupportPreviewRaster(QSize size)
        : image(size, QImage::Format_ARGB32_Premultiplied),
          depth(static_cast<std::size_t>(size.width()) * size.height(),
                -std::numeric_limits<float>::infinity()) {
        image.fill(Qt::transparent);
    }

    void triangle(const std::array<QVector3D, 3> &p, QRgb colour) {
        const auto edge = [](const QVector3D &a, const QVector3D &b, double x, double y) {
            return (b.x()-a.x())*(y-a.y()) - (b.y()-a.y())*(x-a.x());
        };
        const double area = edge(p[0], p[1], p[2].x(), p[2].y());
        if (!std::isfinite(area) || std::abs(area) < 1e-10) return;
        const int min_x = std::max(0, static_cast<int>(std::floor(std::min({p[0].x(), p[1].x(), p[2].x()}))));
        const int max_x = std::min(image.width()-1, static_cast<int>(std::ceil(std::max({p[0].x(), p[1].x(), p[2].x()}))));
        const int min_y = std::max(0, static_cast<int>(std::floor(std::min({p[0].y(), p[1].y(), p[2].y()}))));
        const int max_y = std::min(image.height()-1, static_cast<int>(std::ceil(std::max({p[0].y(), p[1].y(), p[2].y()}))));
        for (int y=min_y; y<=max_y; ++y) {
            auto *pixels = reinterpret_cast<QRgb *>(image.scanLine(y));
            auto *row = depth.data() + static_cast<std::size_t>(y)*image.width();
            for (int x=min_x; x<=max_x; ++x) {
                const double a = edge(p[1], p[2], x+0.5, y+0.5) / area;
                const double b = edge(p[2], p[0], x+0.5, y+0.5) / area;
                const double c = 1.0-a-b;
                if (a < -1e-7 || b < -1e-7 || c < -1e-7) continue;
                const float z = a*p[0].z() + b*p[1].z() + c*p[2].z();
                if (z > row[x]) {
                    row[x] = z;
                    pixels[x] = colour;
                }
            }
        }
    }

    QImage image;
private:
    std::vector<float> depth;
};

inline bool supportPreviewDepthRegression() {
    const std::array<QVector3D, 3> slope = {QVector3D(0,0,0), QVector3D(64,0,64), QVector3D(0,64,0)};
    const std::array<QVector3D, 3> flat = {QVector3D(0,0,32), QVector3D(64,0,32), QVector3D(0,64,32)};
    SupportPreviewRaster first(QSize(64,64)), reversed(QSize(64,64));
    first.triangle(slope,qRgb(255,0,0)); first.triangle(flat,qRgb(0,0,255));
    reversed.triangle(flat,qRgb(0,0,255)); reversed.triangle(slope,qRgb(255,0,0));
    if (first.image != reversed.image || first.image.pixel(8,8) != qRgb(0,0,255) ||
        first.image.pixel(45,8) != qRgb(255,0,0)) return false;
    SupportPreviewRaster seam(QSize(64,64));
    seam.triangle({QVector3D(0,0,1),QVector3D(64,0,1),QVector3D(0,64,1)},qRgb(25,75,200));
    seam.triangle({QVector3D(64,0,1),QVector3D(64,64,1),QVector3D(0,64,1)},qRgb(25,75,200));
    for (int y=0; y<64; ++y) for (int x=0; x<64; ++x)
        if (seam.image.pixel(x,y) != qRgb(25,75,200)) return false;
    return true;
}
