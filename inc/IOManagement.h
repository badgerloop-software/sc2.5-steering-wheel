#ifndef __IO_MANAGEMENT_H__
#define __IO_MANAGEMENT_H__

#include <stdint.h>
#include <zephyr/kernel.h>
#include <zephyr/drivers/adc.h>
#include <zephyr/drivers/gpio.h>

// Uncomment to enable debug prints. Comment out for production
// to save CPU cycles and reduce latency.
// #define DEBUG_PRINTS

#define ZEPHYR_USER_NODE DT_PATH(zephyr_user)

// Order matches signal-gpios in app.overlay
static const struct gpio_dt_spec IO35 = GPIO_DT_SPEC_GET_BY_IDX(ZEPHYR_USER_NODE, signal_gpios, 0);
static const struct gpio_dt_spec IO16 = GPIO_DT_SPEC_GET_BY_IDX(ZEPHYR_USER_NODE, signal_gpios, 1);
static const struct gpio_dt_spec IO17 = GPIO_DT_SPEC_GET_BY_IDX(ZEPHYR_USER_NODE, signal_gpios, 2);
static const struct gpio_dt_spec IO18 = GPIO_DT_SPEC_GET_BY_IDX(ZEPHYR_USER_NODE, signal_gpios, 3);
static const struct gpio_dt_spec IO8 = GPIO_DT_SPEC_GET_BY_IDX(ZEPHYR_USER_NODE, signal_gpios, 4);
static const struct gpio_dt_spec IO15 = GPIO_DT_SPEC_GET_BY_IDX(ZEPHYR_USER_NODE, signal_gpios, 5);
static const struct gpio_dt_spec IO47 = GPIO_DT_SPEC_GET_BY_IDX(ZEPHYR_USER_NODE, signal_gpios, 6);
static const struct gpio_dt_spec IO4 = GPIO_DT_SPEC_GET_BY_IDX(ZEPHYR_USER_NODE, signal_gpios, 7);
static const struct gpio_dt_spec IO36 = GPIO_DT_SPEC_GET_BY_IDX(ZEPHYR_USER_NODE, signal_gpios, 8);
static const struct gpio_dt_spec IO37 = GPIO_DT_SPEC_GET_BY_IDX(ZEPHYR_USER_NODE, signal_gpios, 9);
static const struct gpio_dt_spec IO38 = GPIO_DT_SPEC_GET_BY_IDX(ZEPHYR_USER_NODE, signal_gpios, 10);
static const struct adc_dt_spec IO1 = ADC_DT_SPEC_GET(ZEPHYR_USER_NODE);

// Inputs. TODO: placeholder pins, replace with the real ESP32-S3 wiring
#define REGEN_BRAKE_PIN       &IO35
#define HEADLIGHT_PIN         &IO16
#define LEFT_BLINK_PIN        &IO17
#define RIGHT_BLINK_PIN       &IO18
#define DIRECTION_SWITCH_PIN  &IO8
#define HORN_PIN              &IO15
#define HAZARDS_PIN           &IO47
#define DRIVE_MODE_PIN        &IO4
#define CRZ_MAIN_PIN          &IO36
#define CRZ_INC_PIN           &IO37
#define CRZ_DEC_PIN           &IO38
#define THROTTLE_PIN          &IO1

#define IO_UPDATE_PERIOD      10 // ms

// Throttle pedal calibration (12-bit ADC counts)
// TODO: measured with Arduino analogRead() on the old ESP32. Zephyr scales its
// counts differently, so measure REST and FULL again on the ESP32-S3.
#define THROTTLE_ADC_MAX  4095U
#define THROTTLE_ADC_REST 721U   // idle pedal position -> 0% output
#define THROTTLE_ADC_FULL 2078U  // full pedal press -> 100% output
#define THROTTLE_SENT_MAX THROTTLE_ADC_MAX

static inline float calibratePedal(uint16_t raw_adc) {
    if (raw_adc <= THROTTLE_ADC_REST) {
        return 0.0f;
    }

    float normalized = (float)(raw_adc - THROTTLE_ADC_REST) /
                       (float)(THROTTLE_ADC_FULL - THROTTLE_ADC_REST);
    if (normalized > 1.0f) {
        normalized = 1.0f;
    }

    return normalized * (float)THROTTLE_ADC_MAX;
}

struct Digital_Data {
  bool headlight : 1;        // input
  bool left_blink : 1;       // input
  bool right_blink : 1;      // input
  bool direction_switch : 1; // input
  bool horn : 1;             // input
};

extern volatile Digital_Data digital_data;
extern volatile float regen_brake;
extern volatile uint8_t regen_brake_percent;
extern volatile float throttle;
extern volatile bool hazards;
extern volatile uint8_t drive_mode;
extern volatile bool regen_button_pressed;
extern volatile bool paddle_cancel_requested;
extern volatile bool crz_main;
extern volatile bool crz_inc;
extern volatile bool crz_dec;
extern volatile uint16_t number_reads;

extern struct k_spinlock stateMux;

// initialize digital and analog pins, then sample them every IO_UPDATE_PERIOD
void initIO();

#endif
