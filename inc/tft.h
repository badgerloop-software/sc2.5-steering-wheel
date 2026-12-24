#ifndef TFT_H
#define TFT_H

#include <stdint.h>

#define TFT_BLACK 0x0000
#define TFT_WHITE 0xFFFF
#define TFT_DARKGREY 0x7BEF

// Stand-in for the parts of TFT_eSPI that the display code uses, drawn through
// Zephyr's display API. Method names and coordinates match TFT_eSPI.
//
// Nothing is checked. Callers must:
//  - keep everything on screen (there is no clipping)
//  - use text sizes 1 to 8 and printable ASCII only
//  - draw from a single thread, since all drawing shares one buffer
//
// Text and bitmaps paint their background black. Orientation is set in app.overlay.
class Tft {
    public:
        void begin();

        void fillScreen(uint16_t color);
        void fillRect(int x, int y, int w, int h, uint16_t color);

        void setTextColor(uint16_t color) { textColor = color; }
        void setTextSize(int size) { textSize = size; }
        int textWidth(const char *text) const;
        void drawString(const char *text, int x, int y);

        // 1 bit per pixel, most significant bit first, rows padded to whole bytes
        void drawBitmap(int x, int y, const uint8_t *bitmap, int w, int h, uint16_t color);

    private:
        uint16_t textColor = TFT_WHITE;
        int textSize = 1;
};

#endif
