#include "tft.h"
#include "glcd_font.h"

#include <string.h>

#include <zephyr/device.h>
#include <zephyr/drivers/display.h>
#include <zephyr/sys/byteorder.h>
#include <zephyr/sys/util.h>

#define SCREEN_WIDTH DT_PROP(DT_CHOSEN(zephyr_display), width)
#define SCREEN_HEIGHT DT_PROP(DT_CHOSEN(zephyr_display), height)
#define BUFFER_ROWS 8

static const struct device *const display = DEVICE_DT_GET(DT_CHOSEN(zephyr_display));
static uint16_t buffer[SCREEN_WIDTH * BUFFER_ROWS] __aligned(4);

static void sendBuffer(int x, int y, int w, int h) {
    struct display_buffer_descriptor desc = {};
    desc.buf_size = w * h * sizeof(buffer[0]);
    desc.width = w;
    desc.height = h;
    desc.pitch = w;
    display_write(display, x, y, &desc, buffer);
}

void Tft::begin() {
    display_blanking_off(display);
}

void Tft::fillScreen(uint16_t color) {
    fillRect(0, 0, SCREEN_WIDTH, SCREEN_HEIGHT, color);
}

void Tft::fillRect(int x, int y, int w, int h, uint16_t color) {
    for (int i = 0; i < w * BUFFER_ROWS; i++) {
        buffer[i] = sys_cpu_to_be16(color);
    }

    for (int row = 0; row < h; row += BUFFER_ROWS) {
        sendBuffer(x, y + row, w, MIN(BUFFER_ROWS, h - row));
    }
}

int Tft::textWidth(const char *text) const {
    return strlen(text) * GLCD_CELL_WIDTH * textSize;
}

void Tft::drawString(const char *text, int x, int y) {
    const int w = textWidth(text);

    for (int fontRow = 0; fontRow < GLCD_CELL_HEIGHT; fontRow++) {
        for (int i = 0; i < w * textSize; i++) {
            const int fontCol = (i % w) / textSize;
            const int glyphCol = fontCol % GLCD_CELL_WIDTH;
            const char c = text[fontCol / GLCD_CELL_WIDTH];
            const bool lit = glyphCol < GLCD_GLYPH_WIDTH &&
                             (glcdFont[c - GLCD_FIRST_CHAR][glyphCol] & BIT(fontRow));

            buffer[i] = sys_cpu_to_be16(lit ? textColor : TFT_BLACK);
        }
        sendBuffer(x, y + fontRow * textSize, w, textSize);
    }
}

void Tft::drawBitmap(int x, int y, const uint8_t *bitmap, int w, int h, uint16_t color) {
    const int rowBytes = (w + 7) / 8;

    for (int row = 0; row < h; row++) {
        for (int col = 0; col < w; col++) {
            const bool lit = bitmap[row * rowBytes + col / 8] & (0x80 >> (col % 8));
            buffer[col] = sys_cpu_to_be16(lit ? color : TFT_BLACK);
        }
        sendBuffer(x, y + row, w, 1);
    }
}
