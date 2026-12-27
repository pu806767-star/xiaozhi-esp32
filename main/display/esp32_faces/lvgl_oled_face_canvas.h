#ifndef _LVGL_OLED_FACE_CANVAS_H_
#define _LVGL_OLED_FACE_CANVAS_H_

#include "FaceCanvas.h"

#include <algorithm>
#include <cstdint>
#include <cstring>
#include <lvgl.h>

/**
 * Monochrome 1-bit LVGL canvas adapter for ESP32_Faces on SSD1306/SH1106 OLEDs.
 *
 * Uses LV_COLOR_FORMAT_I1 (only width * height / 8 bytes + 8-byte palette):
 *   - Palette index 0 = white (OLED OFF / dark background in esp_lvgl_port)
 *   - Palette index 1 = black (OLED ON / bright eye pixels in esp_lvgl_port)
 *
 * NOTE: In Xiaozhi's OledDisplay (esp_lvgl_port monochrome mode), default screen
 * background is lv_color_white() (unlit) and text_color is lv_color_black() (lit).
 */
class LvglOledFaceCanvas : public FaceCanvas {
private:
    lv_obj_t* canvas_ = nullptr;
    int16_t width_ = 0;
    int16_t height_ = 0;
    uint8_t* pixels_ = nullptr;
    int32_t stride_ = 0;

    inline void SetPixelFast(int16_t x, int16_t y, bool on) {
        if (!pixels_) return;
        uint8_t& byte = pixels_[y * stride_ + (x >> 3)];
        uint8_t mask = static_cast<uint8_t>(0x80u >> (x & 7));
        if (on) byte |= mask;
        else byte &= static_cast<uint8_t>(~mask);
    }

    inline void DrawHLineFast(int16_t x0, int16_t x1, int16_t y, bool on) {
        if (!pixels_ || y < 0 || y >= height_) return;
        if (x0 > x1) std::swap(x0, x1);
        if (x0 < 0) x0 = 0;
        if (x1 >= width_) x1 = width_ - 1;
        if (x0 > x1) return;

        uint8_t* row = pixels_ + y * stride_;
        int16_t first_byte = x0 >> 3;
        int16_t last_byte = x1 >> 3;
        uint8_t start_mask = static_cast<uint8_t>(0xFFu >> (x0 & 7));
        uint8_t end_mask = static_cast<uint8_t>(0xFFu << (7 - (x1 & 7)));

        if (first_byte == last_byte) {
            uint8_t mask = static_cast<uint8_t>(start_mask & end_mask);
            if (on) row[first_byte] |= mask;
            else row[first_byte] &= static_cast<uint8_t>(~mask);
            return;
        }

        if (on) {
            row[first_byte] |= start_mask;
            if (last_byte > first_byte + 1) {
                std::memset(row + first_byte + 1, 0xFF, static_cast<size_t>(last_byte - first_byte - 1));
            }
            row[last_byte] |= end_mask;
        } else {
            row[first_byte] &= static_cast<uint8_t>(~start_mask);
            if (last_byte > first_byte + 1) {
                std::memset(row + first_byte + 1, 0x00, static_cast<size_t>(last_byte - first_byte - 1));
            }
            row[last_byte] &= static_cast<uint8_t>(~end_mask);
        }
    }

public:
    void Attach(lv_obj_t* canvas, int16_t width, int16_t height) {
        canvas_ = canvas;
        width_ = width;
        height_ = height;
        RefreshPointer();
    }

    void RefreshPointer() {
        if (!canvas_) {
            pixels_ = nullptr;
            stride_ = 0;
            return;
        }
        lv_draw_buf_t* draw_buf = lv_canvas_get_draw_buf(canvas_);
        if (!draw_buf || !draw_buf->data) {
            pixels_ = nullptr;
            stride_ = 0;
            return;
        }
        // Skip LVGL's 2 x 4-byte ARGB32 palette header in LV_COLOR_FORMAT_I1
        pixels_ = draw_buf->data + 8;
        stride_ = static_cast<int32_t>(draw_buf->header.stride);
    }

    void clear(uint16_t color) override {
        if (!pixels_) RefreshPointer();
        if (!pixels_) return;
        std::memset(pixels_, color != 0 ? 0xFF : 0x00, static_cast<size_t>(stride_ * height_));
    }

    void fillRect(int16_t x, int16_t y, int16_t w, int16_t h, uint16_t color) override {
        if (!pixels_) RefreshPointer();
        if (!pixels_) return;
        if (!FaceCanvas::clipRect(x, y, w, h, width_, height_)) return;
        bool on = (color != 0);
        int16_t x1 = static_cast<int16_t>(x + w - 1);
        for (int16_t row = y; row < y + h; ++row) {
            DrawHLineFast(x, x1, row, on);
        }
    }

    void fillTriangle(int16_t x0, int16_t y0, int16_t x1, int16_t y1,
                      int16_t x2, int16_t y2, uint16_t color) override {
        if (!pixels_) RefreshPointer();
        if (!pixels_) return;
        bool on = (color != 0);

        if (y0 > y1) { std::swap(y0, y1); std::swap(x0, x1); }
        if (y1 > y2) { std::swap(y1, y2); std::swap(x1, x2); }
        if (y0 > y1) { std::swap(y0, y1); std::swap(x0, x1); }

        if (y0 == y2) {
            int16_t a = std::min({x0, x1, x2});
            int16_t b = std::max({x0, x1, x2});
            DrawHLineFast(a, b, y0, on);
            return;
        }

        int32_t dx01 = x1 - x0, dy01 = y1 - y0;
        int32_t dx02 = x2 - x0, dy02 = y2 - y0;
        int32_t dx12 = x2 - x1, dy12 = y2 - y1;
        int32_t sa = 0, sb = 0;

        int16_t last = (y1 == y2) ? y1 : static_cast<int16_t>(y1 - 1);
        int16_t y;
        for (y = y0; y <= last; ++y) {
            int16_t a = static_cast<int16_t>(x0 + (dy01 ? sa / dy01 : 0));
            int16_t b = static_cast<int16_t>(x0 + (dy02 ? sb / dy02 : 0));
            sa += dx01;
            sb += dx02;
            DrawHLineFast(a, b, y, on);
        }

        sa = static_cast<int32_t>(dx12) * (y - y1);
        sb = static_cast<int32_t>(dx02) * (y - y0);
        for (; y <= y2; ++y) {
            int16_t a = static_cast<int16_t>(x1 + (dy12 ? sa / dy12 : 0));
            int16_t b = static_cast<int16_t>(x0 + (dy02 ? sb / dy02 : 0));
            sa += dx12;
            sb += dx02;
            DrawHLineFast(a, b, y, on);
        }
    }

    void flush() override {
        if (canvas_) {
            lv_obj_invalidate(canvas_);
        }
    }
};

#endif // _LVGL_OLED_FACE_CANVAS_H_
