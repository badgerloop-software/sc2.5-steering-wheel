#ifndef __CONST_H__
#define __CONST_H__

#include <stdint.h>
#include <zephyr/device.h>
#include <zephyr/devicetree.h>

// CAN IDs received
#define BATTERY_TEMPS_ID             0x108
#define BATTERY_CELL_PACK_ID         0x109
#define STUFF_ID                     0x200
#define PDC_REGEN_BRAKE_ID           0x201 // not used on display currently
#define PDC_DIRECTION_ID             0x207
#define SPEEDSIG_ID                  0x208
#define CRUISE_STATUS_ID             0x210
#define BATTERY_FAULT_ACTIVE_ID      0x505

// CAN IDs sent (0x302 is also in the receive list)
#define BPS_LIGHT_ID                 0x103
#define CONTROL_PAYLOAD_ID           0x300
#define REGEN_BRAKE_NORMALIZED_ID    0x301
#define THROTTLE_RAW_ID              0x302
#define DRIVE_MODE_ID                0x303
#define HAZARD_BLINK_ID              0x304
#define STEERING_ON_ID               0x399

static const struct device * const canDev = DEVICE_DT_GET(DT_CHOSEN(zephyr_canbus));

// Only these IDs reach CANSteering::readHandler()
static const uint32_t CAN_IDS[] = {BATTERY_TEMPS_ID, BATTERY_CELL_PACK_ID, STUFF_ID, PDC_REGEN_BRAKE_ID,
                                    PDC_DIRECTION_ID, SPEEDSIG_ID, CRUISE_STATUS_ID, THROTTLE_RAW_ID,
                                    BATTERY_FAULT_ACTIVE_ID};

#endif
