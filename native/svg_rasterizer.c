#include <cairo.h>
#include <librsvg/rsvg.h>

#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

static void set_error(char *target, size_t capacity, const char *message) {
    if (target == NULL || capacity == 0)
        return;
    snprintf(target, capacity, "%s", message == NULL ? "unknown SVG error" : message);
}

int anycubic_svg_dimensions(const char *path, double *width, double *height,
                            char *error, size_t error_capacity) {
    GError *svg_error = NULL;
    RsvgHandle *handle = rsvg_handle_new_from_file(path, &svg_error);
    if (handle == NULL) {
        set_error(error, error_capacity, svg_error == NULL ? NULL : svg_error->message);
        if (svg_error != NULL)
            g_error_free(svg_error);
        return 1;
    }
    const gboolean valid = rsvg_handle_get_intrinsic_size_in_pixels(handle, width, height);
    g_object_unref(handle);
    if (!valid || !(*width > 0.0) || !(*height > 0.0)) {
        set_error(error, error_capacity,
                  "SVG needs finite intrinsic width and height (or a viewBox with dimensions)");
        return 2;
    }
    set_error(error, error_capacity, "");
    return 0;
}

int anycubic_svg_mask(const char *path, uint32_t width, uint32_t height,
                      uint8_t **output, size_t *output_length,
                      char *error, size_t error_capacity) {
    if (path == NULL || output == NULL || output_length == NULL || width == 0 || height == 0) {
        set_error(error, error_capacity, "invalid SVG rasterization arguments");
        return 1;
    }
    if ((size_t) width > SIZE_MAX / (size_t) height) {
        set_error(error, error_capacity, "SVG raster dimensions overflow this platform");
        return 2;
    }
    GError *svg_error = NULL;
    RsvgHandle *handle = rsvg_handle_new_from_file(path, &svg_error);
    if (handle == NULL) {
        set_error(error, error_capacity, svg_error == NULL ? NULL : svg_error->message);
        if (svg_error != NULL)
            g_error_free(svg_error);
        return 3;
    }
    cairo_surface_t *surface = cairo_image_surface_create(CAIRO_FORMAT_ARGB32,
                                                          (int) width, (int) height);
    if (cairo_surface_status(surface) != CAIRO_STATUS_SUCCESS) {
        set_error(error, error_capacity, cairo_status_to_string(cairo_surface_status(surface)));
        cairo_surface_destroy(surface);
        g_object_unref(handle);
        return 4;
    }
    cairo_t *context = cairo_create(surface);
    const RsvgRectangle viewport = {0.0, 0.0, (double) width, (double) height};
    if (!rsvg_handle_render_document(handle, context, &viewport, &svg_error)) {
        set_error(error, error_capacity, svg_error == NULL ? NULL : svg_error->message);
        if (svg_error != NULL)
            g_error_free(svg_error);
        cairo_destroy(context);
        cairo_surface_destroy(surface);
        g_object_unref(handle);
        return 5;
    }
    cairo_destroy(context);
    g_object_unref(handle);
    cairo_surface_flush(surface);

    const size_t count = (size_t) width * (size_t) height;
    uint8_t *mask = (uint8_t *) malloc(count);
    if (mask == NULL) {
        set_error(error, error_capacity, "not enough memory for SVG exposure mask");
        cairo_surface_destroy(surface);
        return 6;
    }
    const uint8_t *pixels = cairo_image_surface_get_data(surface);
    const int stride = cairo_image_surface_get_stride(surface);
    for (uint32_t y = 0; y < height; ++y) {
        const uint8_t *row = pixels + (size_t) y * (size_t) stride;
        for (uint32_t x = 0; x < width; ++x) {
            // Cairo ARGB32 is native-endian premultiplied BGRA on the supported
            // little-endian Linux build. Transparent and white pixels are off;
            // every other visible colour is on. A tolerance of one handles
            // premultiplication rounding at antialiased white edges.
            const uint8_t *pixel = row + (size_t) x * 4;
            const uint8_t alpha = pixel[3];
            const int white = alpha != 0 && pixel[0] + 1 >= alpha &&
                              pixel[1] + 1 >= alpha && pixel[2] + 1 >= alpha;
            mask[(size_t) y * width + x] = alpha != 0 && !white;
        }
    }
    cairo_surface_destroy(surface);
    *output = mask;
    *output_length = count;
    set_error(error, error_capacity, "");
    return 0;
}

void anycubic_svg_free(void *data) { free(data); }
