#ifndef __CAN_STEERING_H__
#define __CAN_STEERING_H__

#include "zephyrcan.h"
#include "const.h"
#include "IOManagement.h"

#define BLINK_DELAY_MS       400

inline bool getBlinkPhase() {
    return ((k_uptime_get_32() / BLINK_DELAY_MS) % 2) != 0;
}

class CANSteering : public ZephyrCAN {
    public:
        CANSteering(const struct device *canDevice, const uint32_t targetIDList[], size_t targetIDListSize, uint32_t frequency = CAN_FREQUENCY);
        void readHandler(struct can_frame * msg);
        void sendSteeringData();
};

extern volatile uint32_t can_messages_read;
extern volatile uint16_t can_last_id;
extern volatile uint8_t can_last_dlc;
extern volatile bool battery_fault_active;
extern volatile float battery_soc;
extern volatile float battery_low_temp_c;
extern volatile float battery_high_temp_c;
extern volatile float battery_high_cell_v;
extern volatile float battery_low_cell_v;
extern volatile float battery_pack_abs_current_a;
extern volatile float battery_est_pack_v;
extern volatile float speedsig;
extern volatile bool cruise_active;
extern volatile float cruise_set_speed_mph;

extern volatile bool pdc_direction_reverse;
extern volatile bool pdc_direction_received;
extern volatile uint32_t pdc_direction_received_ms;

#endif
