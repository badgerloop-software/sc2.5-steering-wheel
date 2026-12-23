#include "odometer.h"
#include "EEPROM.h"
#include <zephyr/logging/log.h>

LOG_MODULE_REGISTER(odometer, LOG_LEVEL_INF);

static constexpr int ODO_EEPROM_MAGIC_ADDRESS = 0;
static constexpr int ODO_EEPROM_TENTHS_ADDRESS = 1; // 4 bytes, low byte first
static constexpr uint8_t ODO_EEPROM_MAGIC = 0x0D;

static uint32_t odoTenths = 0;      // stored value: tenths of a mile
static double   accumulator = 0.0;  // fractional distance not yet committed

static void saveTenths() {
    for (int i = 0; i < 4; i++) {
        EEPROM.update(ODO_EEPROM_TENTHS_ADDRESS + i, (uint8_t)(odoTenths >> (8 * i)));
    }
}

void initOdometer() {
    if (EEPROM.getEEPROMStatus() != EEPROM_OK) {
        LOG_ERR("EEPROM init failed");
        return;
    }

    // default 0 on first boot
    if (EEPROM.read(ODO_EEPROM_MAGIC_ADDRESS) != ODO_EEPROM_MAGIC) {
        saveTenths();
        EEPROM.update(ODO_EEPROM_MAGIC_ADDRESS, ODO_EEPROM_MAGIC);
        return;
    }

    for (int i = 0; i < 4; i++) {
        odoTenths |= (uint32_t)EEPROM.read(ODO_EEPROM_TENTHS_ADDRESS + i) << (8 * i);
    }
}

void updateOdometer(float speedMph, uint32_t deltaMs) {
    if (speedMph <= 0.0f || deltaMs == 0) {
        return;
    }

    // distance in miles = speed (mi/h) * time (ms) / 3,600,000 (ms/h)
    double distanceMiles = (double)speedMph * (double)deltaMs / 3600000.0;

    // convert to tenths-of-a-mile and add to accumulator
    accumulator += distanceMiles * 10.0;

    // flush whole tenths from the accumulator into NVS
    if (accumulator >= 1.0) {
        uint32_t wholeTenths = (uint32_t)accumulator;
        odoTenths += wholeTenths;
        accumulator -= (double)wholeTenths;
        saveTenths();
    }
}

uint32_t getOdometerMiles() {
    return odoTenths / 10;
}

uint32_t getOdometerTenths() {
    return odoTenths;
}
