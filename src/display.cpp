#include "display.h"
#include "IOManagement.h"
#include "canSteering.h"
#include "dashboardGraphics.h"
#include "directionStatus.h"
#include "odometer.h"
#include <cmath>
#include <cstdio>
#include <cstring>

TFT_eSPI tft;

namespace {

using namespace DashboardGraphics;

constexpr uint16_t rgb565(uint8_t red, uint8_t green, uint8_t blue) {
    return ((red & 0xF8U) << 8) | ((green & 0xFCU) << 3) | (blue >> 3);
}

constexpr uint16_t TRACK_GRAY = rgb565(41, 50, 58);
constexpr uint16_t UNAVAILABLE_TRACK_GRAY = rgb565(24, 30, 35);
constexpr uint16_t DIM_GRAY = rgb565(83, 96, 106);
constexpr uint16_t SECONDARY_TEXT = rgb565(165, 181, 193);
constexpr uint16_t REGEN_GREEN = rgb565(57, 230, 128);
constexpr uint16_t THROTTLE_BLUE = rgb565(74, 181, 255);
constexpr uint16_t WARNING_RED = rgb565(255, 65, 71);
constexpr uint16_t LOGO_RED = rgb565(205, 0, 15);
constexpr uint16_t CRUISE_ACCENT = rgb565(204, 247, 95);

constexpr uint32_t STARTUP_DURATION_MS = 2000;
constexpr uint32_t COMMAND_TIMEOUT_MS = 500;
constexpr int TFT_CHIP_SELECT_PIN = 15;

constexpr int SCREEN_CENTER = WIDTH / 2;
constexpr int METER_GAP = 8;
constexpr int METER_WIDTH = (WIDTH - METER_GAP) / 2;
constexpr int METER_Y = 0;
constexpr int METER_HEIGHT = 39;
constexpr int REGEN_METER_X = 0;
constexpr int THROTTLE_METER_X = METER_WIDTH + METER_GAP;
constexpr int STATUS_ICON_CENTER_Y = 93;
constexpr int TURN_ARROW_CENTER_Y = 174;
constexpr int SPEED_X = 88;
constexpr int SPEED_Y = 135;
constexpr int SPEED_WIDTH = WIDTH - 2 * SPEED_X;
constexpr int SPEED_HEIGHT = 94;

enum class Alert { None, Battery, Estop };
enum class TextAlign { Left, Center, Right };

struct DashboardInputs {
    PdcCommand throttle_command;
    PdcCommand regen_command;
    bool cruise_is_active;
    float cruise_target_mph;
    bool direction_received;
    uint32_t direction_received_ms;
    bool commanded_reverse;
    bool requested_reverse;
    bool park_brake_engaged;
    bool headlights_on;
    bool left_signal_on;
    bool right_signal_on;
    bool hazards_on;
    Alert alert;
    float battery_soc_percent;
    float pack_voltage;
    float high_cell_voltage;
    float low_cell_voltage;
    float high_temperature;
    float low_temperature;
    float pack_current;
    bool power_mode;
};

DashboardInputs readDashboardInputs() {
    DashboardInputs inputs;
    portENTER_CRITICAL(&stateMux);
    inputs.throttle_command = pdc_throttle_command;
    inputs.regen_command = pdc_regen_command;
    inputs.cruise_is_active = cruise_active;
    inputs.cruise_target_mph = cruise_set_speed_mph;
    inputs.direction_received = pdc_direction_received;
    inputs.direction_received_ms = pdc_direction_received_ms;
    inputs.commanded_reverse = pdc_direction_reverse;
    inputs.requested_reverse = digital_data.direction_switch;
    inputs.park_brake_engaged = pdc_park_brake_engaged;
    inputs.headlights_on = digital_data.headlight;
    inputs.left_signal_on = digital_data.left_blink;
    inputs.right_signal_on = digital_data.right_blink;
    inputs.hazards_on = hazards;
    inputs.alert = battery_fault_active ? Alert::Battery
        : (powertrain_estop_active ? Alert::Estop : Alert::None);
    inputs.battery_soc_percent = battery_soc;
    inputs.pack_voltage = battery_est_pack_v;
    inputs.high_cell_voltage = battery_high_cell_v;
    inputs.low_cell_voltage = battery_low_cell_v;
    inputs.high_temperature = battery_high_temp_c;
    inputs.low_temperature = battery_low_temp_c;
    inputs.pack_current = battery_pack_abs_current_a;
    inputs.power_mode = drive_mode != 0;
    portEXIT_CRITICAL(&stateMux);
    return inputs;
}

struct TextCache {
    char value[24];
    uint16_t color;
};

struct DashboardCache {
    bool drawn;
    int regen_pixels;
    int throttle_pixels;
    char cruise_text[24];
    bool park_brake_lit;
    bool hazard_lit;
    bool headlights_lit;
    bool battery_lit;
    bool left_arrow_lit;
    bool right_arrow_lit;
    Alert alert;
    bool power_mode;
    TextCache direction;
    TextCache direction_note;
    TextCache speed;
    TextCache soc;
    TextCache pack_voltage;
    TextCache high_cell;
    TextCache low_cell;
    TextCache high_temp;
    TextCache low_temp;
    TextCache current;
    TextCache odometer;
};

struct StartupAnimation {
    bool started;
    bool finished;
    uint32_t started_ms;
    int sun_rows;
    int car_columns;
    int rays;
    bool team_name_drawn;
    bool subtitle_drawn;
};

DashboardCache dashboard{};
StartupAnimation startup{};

void drawText(const char* text, int anchor_x, int top, uint8_t text_scale,
              uint16_t color, TextAlign alignment = TextAlign::Left) {
    tft.setTextSize(text_scale);
    tft.setTextColor(color);
    const int text_width = tft.textWidth(text);
    if (alignment == TextAlign::Center) {
        anchor_x -= text_width / 2;
    } else if (alignment == TextAlign::Right) {
        anchor_x -= text_width;
    }
    tft.drawString(text, anchor_x, top);
}

void drawCenteredBitmap(const Bitmap& bitmap, int center_x, int center_y, uint16_t color) {
    tft.drawBitmap(center_x - bitmap.width / 2, center_y - bitmap.height / 2,
                   bitmap.pixels, bitmap.width, bitmap.height, color);
}

void updateText(TextCache& cache, const char* text, int left, int top, int width,
                uint8_t text_scale, uint16_t color, TextAlign alignment = TextAlign::Left) {
    if (cache.color == color && strcmp(cache.value, text) == 0) {
        return;
    }

    tft.fillRect(left, top, width, 8 * text_scale, TFT_BLACK);
    const int anchor_x = alignment == TextAlign::Center ? left + width / 2
        : (alignment == TextAlign::Right ? left + width : left);
    drawText(text, anchor_x, top, text_scale, color, alignment);
    snprintf(cache.value, sizeof(cache.value), "%s", text);
    cache.color = color;
}

void drawSun(uint32_t elapsed_ms) {
    constexpr int RADIUS = 108;
    constexpr int BASELINE = 205;
    constexpr uint32_t SUN_REVEAL_MS = 600;
    const int visible_rows = elapsed_ms >= SUN_REVEAL_MS
        ? RADIUS : static_cast<int>(elapsed_ms * RADIUS / SUN_REVEAL_MS);

    while (startup.sun_rows < visible_rows) {
        const int distance_from_baseline = RADIUS - startup.sun_rows - 1;
        const int half_width = static_cast<int>(
            sqrtf(RADIUS * RADIUS - distance_from_baseline * distance_from_baseline));
        tft.fillRect(SCREEN_CENTER - half_width, BASELINE - distance_from_baseline - 1,
                     2 * half_width + 1, 1, LOGO_RED);
        ++startup.sun_rows;
    }
}

void drawSolarCar(uint32_t elapsed_ms) {
    constexpr int CAR_WIDTH = sizeof(solar_car_columns) / sizeof(solar_car_columns[0]);
    constexpr uint32_t CAR_REVEAL_START_MS = 600;
    constexpr uint32_t CAR_REVEAL_END_MS = 1150;
    if (elapsed_ms < CAR_REVEAL_START_MS) {
        return;
    }

    const int visible_columns = elapsed_ms >= CAR_REVEAL_END_MS ? CAR_WIDTH
        : static_cast<int>((elapsed_ms - CAR_REVEAL_START_MS) * CAR_WIDTH /
                           (CAR_REVEAL_END_MS - CAR_REVEAL_START_MS));
    while (startup.car_columns < visible_columns) {
        const auto& column = solar_car_columns[startup.car_columns];
        for (int span = 0; span < 6 && column[span + 1] > column[span]; span += 2) {
            tft.fillRect(SCREEN_CENTER - CAR_WIDTH / 2 + startup.car_columns,
                         128 + column[span], 1, column[span + 1] - column[span], TFT_WHITE);
        }
        ++startup.car_columns;
    }
}

void drawSunRays(uint32_t elapsed_ms) {
    struct Ray { int inner_x, inner_y, outer_x, outer_y; };
    constexpr Ray rays[] = {
        {0, -121, 0, -140},
        {-46, -112, -54, -130}, {46, -112, 54, -130},
        {-86, -86, -99, -99}, {86, -86, 99, -99},
        {-112, -46, -130, -54}, {112, -46, 130, -54},
        {-122, -3, -141, -3}, {122, -3, 141, -3},
    };
    constexpr uint32_t RAY_REVEAL_START_MS = 1100;
    constexpr uint32_t RAY_INTERVAL_MS = 45;
    if (elapsed_ms < RAY_REVEAL_START_MS) {
        return;
    }

    const int revealed_rays = 1 + (elapsed_ms - RAY_REVEAL_START_MS) / RAY_INTERVAL_MS;
    while (startup.rays < revealed_rays &&
           startup.rays < static_cast<int>(sizeof(rays) / sizeof(rays[0]))) {
        const Ray& ray = rays[startup.rays++];
        constexpr int RAY_STEPS = 20;
        for (int step = 0; step <= RAY_STEPS; ++step) {
            const int x = ray.inner_x + (ray.outer_x - ray.inner_x) * step / RAY_STEPS;
            const int y = ray.inner_y + (ray.outer_y - ray.inner_y) * step / RAY_STEPS;
            tft.fillRect(SCREEN_CENTER + x - 2, 205 + y - 2, 5, 5, LOGO_RED);
        }
    }
}

void drawStartupAnimation(uint32_t elapsed_ms) {
    drawSun(elapsed_ms);
    drawSolarCar(elapsed_ms);
    drawSunRays(elapsed_ms);
    if (!startup.team_name_drawn && elapsed_ms >= 1475) {
        drawText("BADGER", SCREEN_CENTER, 177, 3, TFT_WHITE, TextAlign::Center);
        startup.team_name_drawn = true;
    }
    if (!startup.subtitle_drawn && elapsed_ms >= 1625) {
        drawText("S O L A R   R A C I N G", SCREEN_CENTER, 219, 2, SECONDARY_TEXT,
                 TextAlign::Center);
        startup.subtitle_drawn = true;
    }
}

int commandPixels(const PdcCommand& command, uint32_t now_ms) {
    if (!command.received || now_ms - command.received_ms >= COMMAND_TIMEOUT_MS) {
        return -1;
    }
    return static_cast<int>(lroundf(command.fraction * METER_WIDTH));
}

void paintMeterRange(int left, int width, uint16_t color) {
    if (width > 0) {
        tft.fillRect(left, METER_Y, width, METER_HEIGHT, color);
    }
}

void drawMeter(bool regen, int pixels, int previous_pixels, bool full_redraw) {
    if (!full_redraw && pixels == previous_pixels) {
        return;
    }

    const int left = regen ? REGEN_METER_X : THROTTLE_METER_X;
    const int right = left + METER_WIDTH;
    const uint16_t fill = regen ? REGEN_GREEN : THROTTLE_BLUE;

    const int visible_pixels = pixels > 0 ? pixels : 0;
    const int previous_visible_pixels = previous_pixels > 0 ? previous_pixels : 0;
    if (full_redraw || (pixels < 0) != (previous_pixels < 0)) {
        const uint16_t background = pixels < 0 ? UNAVAILABLE_TRACK_GRAY : TRACK_GRAY;
        paintMeterRange(left, METER_WIDTH, background);
        paintMeterRange(regen ? right - visible_pixels : left, visible_pixels, fill);
    } else if (visible_pixels > previous_visible_pixels) {
        paintMeterRange(regen ? right - visible_pixels : left + previous_visible_pixels,
                        visible_pixels - previous_visible_pixels, fill);
    } else {
        paintMeterRange(regen ? right - previous_visible_pixels : left + visible_pixels,
                        previous_visible_pixels - visible_pixels, TRACK_GRAY);
    }
}

void drawCruiseOverlay(const char* text) {
    constexpr uint8_t TEXT_SCALE = 2;
    constexpr int ICON_GAP = 10;
    constexpr int CENTER_Y = METER_Y + METER_HEIGHT / 2;
    constexpr int TEXT_TOP = CENTER_Y - TEXT_SCALE * 4;

    tft.setTextSize(TEXT_SCALE);
    const int content_width = cruise_bitmap.width + ICON_GAP + tft.textWidth(text);
    const int left = THROTTLE_METER_X + (METER_WIDTH - content_width) / 2;
    const int icon_center_x = left + cruise_bitmap.width / 2;
    const int text_left = left + cruise_bitmap.width + ICON_GAP;

    drawCenteredBitmap(cruise_bitmap, icon_center_x, CENTER_Y, CRUISE_ACCENT);
    drawText(text, text_left, TEXT_TOP, TEXT_SCALE, TFT_WHITE);
}

void drawMeters(const DashboardInputs& inputs, uint32_t now_ms) {
    const int regen_pixels = commandPixels(inputs.regen_command, now_ms);
    const int throttle_pixels = commandPixels(inputs.throttle_command, now_ms);
    char cruise_text[sizeof(dashboard.cruise_text)] = "";
    if (inputs.cruise_is_active) {
        if (std::isfinite(inputs.cruise_target_mph) && inputs.cruise_target_mph >= 0.0f &&
            inputs.cruise_target_mph <= 999.9f) {
            snprintf(cruise_text, sizeof(cruise_text), "CRUISE %.1f", inputs.cruise_target_mph);
        } else {
            strcpy(cruise_text, "CRUISE --.-");
        }
    }

    const bool cruise_changed = strcmp(dashboard.cruise_text, cruise_text) != 0;
    const bool redraw_throttle = !dashboard.drawn || cruise_changed;
    drawMeter(true, regen_pixels, dashboard.regen_pixels, !dashboard.drawn);
    drawMeter(false, throttle_pixels, dashboard.throttle_pixels, redraw_throttle);
    if (inputs.cruise_is_active && (redraw_throttle || throttle_pixels != dashboard.throttle_pixels)) {
        drawCruiseOverlay(cruise_text);
    }
    if (cruise_changed) {
        strcpy(dashboard.cruise_text, cruise_text);
    }

    dashboard.regen_pixels = regen_pixels;
    dashboard.throttle_pixels = throttle_pixels;
}

void updateIcon(bool& previous, bool lit, int center_x, int center_y, const Bitmap& bitmap,
                uint16_t active_color) {
    if (!dashboard.drawn || previous != lit) {
        drawCenteredBitmap(bitmap, center_x, center_y, lit ? active_color : DIM_GRAY);
        previous = lit;
    }
}

void drawIndicators(const DashboardInputs& inputs, bool direction_fresh) {
    const bool blink_phase = getBlinkPhase();
    const bool park_brake_lit = direction_fresh && inputs.park_brake_engaged;
    updateIcon(dashboard.park_brake_lit, park_brake_lit,
               52, STATUS_ICON_CENTER_Y, park_brake_bitmap, WARNING_RED);
    updateIcon(dashboard.hazard_lit, inputs.hazards_on && blink_phase,
               133, STATUS_ICON_CENTER_Y, warning_bitmap, WARNING_RED);
    updateIcon(dashboard.headlights_lit, inputs.headlights_on,
               353, STATUS_ICON_CENTER_Y, headlight_bitmap, REGEN_GREEN);
    updateIcon(dashboard.battery_lit, inputs.alert == Alert::Battery,
               430, STATUS_ICON_CENTER_Y, battery_bitmap, WARNING_RED);
    updateIcon(dashboard.left_arrow_lit, (inputs.left_signal_on || inputs.hazards_on) && blink_phase,
               48, TURN_ARROW_CENTER_Y, left_arrow_bitmap, REGEN_GREEN);
    updateIcon(dashboard.right_arrow_lit, (inputs.right_signal_on || inputs.hazards_on) && blink_phase,
               432, TURN_ARROW_CENTER_Y, right_arrow_bitmap, REGEN_GREEN);
}

void drawDirection(const DashboardInputs& inputs, uint32_t now_ms, bool direction_fresh) {
    if (!dashboard.drawn || dashboard.power_mode != inputs.power_mode) {
        constexpr int MODE_CENTER_Y = 61;
        tft.fillRect(SCREEN_CENTER - power_mode_bitmap.width / 2,
                     MODE_CENTER_Y - power_mode_bitmap.height / 2,
                     power_mode_bitmap.width, power_mode_bitmap.height, TFT_BLACK);
        drawCenteredBitmap(inputs.power_mode ? power_mode_bitmap : eco_mode_bitmap, SCREEN_CENTER,
                           MODE_CENTER_Y, inputs.power_mode ? WARNING_RED : THROTTLE_BLUE);
        dashboard.power_mode = inputs.power_mode;
    }

    const char* direction = direction_fresh ? (inputs.commanded_reverse ? "R" : "D") : "-";
    constexpr int DIRECTION_TEXT_SCALE = 6;
    constexpr int DIRECTION_TEXT_WIDTH = 66;
    // Exclude the GLCD font's trailing blank column when centering the visible letter
    constexpr int DIRECTION_TEXT_LEFT = SCREEN_CENTER - DIRECTION_TEXT_WIDTH / 2
        + DIRECTION_TEXT_SCALE / 2;
    updateText(dashboard.direction, direction, DIRECTION_TEXT_LEFT, 71,
               DIRECTION_TEXT_WIDTH, DIRECTION_TEXT_SCALE,
               direction_fresh ? TFT_WHITE : DIM_GRAY, TextAlign::Center);

    const bool show_note = !direction_fresh || inputs.commanded_reverse != inputs.requested_reverse;
    const char* direction_note = show_note
        ? directionStatusText(inputs.direction_received, inputs.direction_received_ms, now_ms,
                              inputs.commanded_reverse, inputs.requested_reverse)
        : "";
    updateText(dashboard.direction_note, direction_note, 151, 123, 178, 1, SECONDARY_TEXT,
               TextAlign::Center);
}

void drawSpeedOrAlert(float speed_mph, Alert alert) {
    if (!dashboard.drawn || alert != dashboard.alert) {
        tft.fillRect(SPEED_X, SPEED_Y, SPEED_WIDTH, SPEED_HEIGHT, TFT_BLACK);
        dashboard.speed = {};

        if (alert == Alert::None) {
            drawText("MPH", SCREEN_CENTER, 208, 2, SECONDARY_TEXT, TextAlign::Center);
        } else {
            tft.fillRect(SPEED_X, SPEED_Y + 5, SPEED_WIDTH, SPEED_HEIGHT - 10, WARNING_RED);
            drawCenteredBitmap(warning_bitmap, SPEED_X + 33, SPEED_Y + 45, TFT_BLACK);
            drawText("PULL OVER", SCREEN_CENTER + 16, SPEED_Y + 18, 3, TFT_BLACK,
                     TextAlign::Center);
            drawText(alert == Alert::Battery ? "BPS FAULT" : "E-STOP", SCREEN_CENTER + 16,
                     SPEED_Y + 55, 2, TFT_BLACK, TextAlign::Center);
        }
        dashboard.alert = alert;
    }

    if (alert == Alert::None) {
        char speed_text[12] = "--.-";
        if (std::isfinite(speed_mph) && speed_mph >= -999.9f && speed_mph <= 999.9f) {
            snprintf(speed_text, sizeof(speed_text), "%.1f", speed_mph == 0.0f ? 0.0f : speed_mph);
        }
        updateText(dashboard.speed, speed_text, SPEED_X, 142, SPEED_WIDTH, 8, TFT_WHITE,
                   TextAlign::Center);
    }
}

void drawTelemetry(const DashboardInputs& inputs) {
    constexpr int FIRST_ROW = 243;
    constexpr int ROW_HEIGHT = 18;
    constexpr int LEFT_LABEL = 14;
    constexpr int LEFT_VALUE = 66;
    constexpr int RIGHT_LABEL = 239;
    constexpr int RIGHT_VALUE = 302;
    constexpr int VALUE_WIDTH = 144;

    if (!dashboard.drawn) {
        tft.fillRect(14, 233, WIDTH - 28, 1, TRACK_GRAY);
        drawText("SOC", LEFT_LABEL, FIRST_ROW, 2, SECONDARY_TEXT);
        drawText("PACK", RIGHT_LABEL, FIRST_ROW, 2, SECONDARY_TEXT);
        drawText("HiC", LEFT_LABEL, FIRST_ROW + ROW_HEIGHT, 2, SECONDARY_TEXT);
        drawText("LoC", RIGHT_LABEL, FIRST_ROW + ROW_HEIGHT, 2, SECONDARY_TEXT);
        drawText("HiT", LEFT_LABEL, FIRST_ROW + 2 * ROW_HEIGHT, 2, SECONDARY_TEXT);
        drawText("LoT", RIGHT_LABEL, FIRST_ROW + 2 * ROW_HEIGHT, 2, SECONDARY_TEXT);
        drawText("I", LEFT_LABEL, FIRST_ROW + 3 * ROW_HEIGHT, 2, SECONDARY_TEXT);
    }

    char value[24];
    snprintf(value, sizeof(value), "%.0f%%", inputs.battery_soc_percent);
    updateText(dashboard.soc, value, LEFT_VALUE, FIRST_ROW, VALUE_WIDTH, 2, TFT_WHITE);
    snprintf(value, sizeof(value), "%.1f V", inputs.pack_voltage);
    updateText(dashboard.pack_voltage, value, RIGHT_VALUE, FIRST_ROW, VALUE_WIDTH, 2, TFT_WHITE);
    snprintf(value, sizeof(value), "%.3f V", inputs.high_cell_voltage);
    updateText(dashboard.high_cell, value, LEFT_VALUE, FIRST_ROW + ROW_HEIGHT, VALUE_WIDTH, 2, TFT_WHITE);
    snprintf(value, sizeof(value), "%.3f V", inputs.low_cell_voltage);
    updateText(dashboard.low_cell, value, RIGHT_VALUE, FIRST_ROW + ROW_HEIGHT, VALUE_WIDTH, 2, TFT_WHITE);
    snprintf(value, sizeof(value), "%.0f C", inputs.high_temperature);
    updateText(dashboard.high_temp, value, LEFT_VALUE, FIRST_ROW + 2 * ROW_HEIGHT, VALUE_WIDTH, 2, TFT_WHITE);
    snprintf(value, sizeof(value), "%.0f C", inputs.low_temperature);
    updateText(dashboard.low_temp, value, RIGHT_VALUE, FIRST_ROW + 2 * ROW_HEIGHT, VALUE_WIDTH, 2, TFT_WHITE);
    snprintf(value, sizeof(value), "%.1f A", inputs.pack_current);
    updateText(dashboard.current, value, LEFT_VALUE, FIRST_ROW + 3 * ROW_HEIGHT, VALUE_WIDTH, 2, TFT_WHITE);
    snprintf(value, sizeof(value), "%lu mi", static_cast<unsigned long>(getOdometerMiles()));
    updateText(dashboard.odometer, value, RIGHT_LABEL, FIRST_ROW + 3 * ROW_HEIGHT,
               WIDTH - RIGHT_LABEL - 14, 2, SECONDARY_TEXT, TextAlign::Right);
}

} // namespace

void initDisplay(bool SD_enable) {
    digitalWrite(TFT_CHIP_SELECT_PIN, HIGH);
    tft.begin();
    tft.setRotation(1);
    tft.fillScreen(TFT_BLACK);
    startup = {};
    dashboard = {};

    if (!SD_enable) {
        return;
    }
    if (!SD.begin(5, tft.getSPIinstance())) {
#ifdef DEBUG_PRINTS
        Serial.println("Card mount failed");
#endif
        return;
    }
#ifdef DEBUG_PRINTS
    Serial.printf("SD card type: %u\n", static_cast<unsigned>(SD.cardType()));
#endif
}

void renderMinimalDisplay(float speed) {
    const DashboardInputs inputs = readDashboardInputs();
    const uint32_t now_ms = millis();

    if (!startup.finished) {
        if (!startup.started) {
            startup.started = true;
            startup.started_ms = now_ms;
        }

        const uint32_t startup_elapsed_ms = now_ms - startup.started_ms;
        if (inputs.alert == Alert::None && startup_elapsed_ms < STARTUP_DURATION_MS) {
            drawStartupAnimation(startup_elapsed_ms);
            return;
        }

        tft.fillScreen(TFT_BLACK);
        startup.finished = true;
    }

    const bool direction_fresh = inputs.direction_received &&
        now_ms - inputs.direction_received_ms <= PDC_DIRECTION_STATUS_TIMEOUT_MS;
    drawMeters(inputs, now_ms);
    drawIndicators(inputs, direction_fresh);
    drawDirection(inputs, now_ms, direction_fresh);
    drawSpeedOrAlert(speed, inputs.alert);
    drawTelemetry(inputs);
    dashboard.drawn = true;
}
