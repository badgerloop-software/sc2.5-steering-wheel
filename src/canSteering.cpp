#include <Arduino.h>
#include <cmath>
#include "canSteering.h"

static const uint32_t CAN_SEND_TIMEOUT_MS = 10;
static const uint32_t CRUISE_STATUS_INPUT_ID = 0x210;
static const uint32_t PDC_THROTTLE_COMMAND_ID = 0x200;
static const uint32_t PDC_REGEN_COMMAND_ID = 0x201;
static const uint8_t PDC_DIRECTION_MASK = 1U << 0;
static const uint8_t PDC_PARK_BRAKE_MASK = 1U << 4;
volatile float speedsig = 0.0f;

bool send_success;
volatile uint32_t can_messages_read = 0;
volatile uint16_t can_last_id = 0;
volatile uint8_t can_last_dlc = 0;
volatile bool battery_fault_active = false;
volatile bool powertrain_estop_active = false;
volatile float battery_soc = 0.0f;
volatile float battery_low_temp_c = 0.0f;
volatile float battery_high_temp_c = 0.0f;
volatile float battery_high_cell_v = 0.0f;
volatile float battery_low_cell_v = 0.0f;
volatile float battery_pack_abs_current_a = 0.0f;
volatile float battery_est_pack_v = 0.0f;
volatile bool pdc_direction_reverse = false;
volatile bool pdc_park_brake_engaged = false;
volatile bool pdc_direction_received = false;
volatile uint32_t pdc_direction_received_ms = 0;
volatile bool cruise_active = false;
volatile float cruise_set_speed_mph = 0.0f;

PdcCommand pdc_throttle_command{};
PdcCommand pdc_regen_command{};

enum class PowertrainFaultUpdate {
    None,
    Clear,
    Estop,
    Battery,
};

static PowertrainFaultUpdate decodePowertrainFault(const CanFrame& message) {
    const uint8_t length = message.data_length_code;
    if (message.extd || message.rtr || (length != 1 && length != 3)) {
        return PowertrainFaultUpdate::None;
    }

    const uint8_t fault_code = message.data[0];
    if (fault_code == 0x00) {
        return PowertrainFaultUpdate::Clear;
    }
    if (fault_code == 0x01) {
        // The simulator's one-byte message reports a battery fault
        return length == 1 ? PowertrainFaultUpdate::Battery : PowertrainFaultUpdate::Estop;
    }
    if (length == 3 && fault_code >= 0x02 && fault_code <= 0x05) {
        return PowertrainFaultUpdate::Battery;
    }
    return PowertrainFaultUpdate::None;
}

static inline uint16_t readBeUint16(const uint8_t *data) {
    return (uint16_t)(((uint16_t)data[0] << 8) | data[1]);
}

// Matches sc2-powertrain BPS_PACK_CURRENT_* : midscale 0x8000 = 0 A, 0.1 A/bit
static const uint16_t PACK_CURRENT_ZERO_RAW = 0x8000U;
static const float PACK_CURRENT_SCALE_A = 0.1f;
static const float CELL_VOLTAGE_SCALE_V = 0.0001f;

// OCV curve: cell V at SOC 0,5,10,...,100 (matches streamlit app)
static const float CELL_VOLTAGES[] = {
    2.500f, 2.871f, 3.043f, 3.160f, 3.269f,
    3.371f, 3.429f, 3.476f, 3.521f, 3.572f,
    3.629f, 3.680f, 3.726f, 3.765f, 3.804f,
    3.865f, 3.923f, 3.955f, 3.975f, 3.998f, 4.111f
};
static const int CELL_VOLTAGE_COUNT = sizeof(CELL_VOLTAGES) / sizeof(CELL_VOLTAGES[0]);
static const float SERIES_COUNT = 29.0f;

static float socFromPackVoltage(float pack_voltage) {
    float cell_voltage = pack_voltage / SERIES_COUNT;

    if (cell_voltage <= CELL_VOLTAGES[0]) {
        return 0.0f;
    }
    if (cell_voltage >= CELL_VOLTAGES[CELL_VOLTAGE_COUNT - 1]) {
        return 100.0f;
    }

    for (int i = 0; i < CELL_VOLTAGE_COUNT - 1; i++) {
        float low_v = CELL_VOLTAGES[i];
        float high_v = CELL_VOLTAGES[i + 1];
        if (low_v <= cell_voltage && cell_voltage <= high_v) {
            float fraction = (cell_voltage - low_v) / (high_v - low_v);
            return (float)(i * 5) + fraction * 5.0f;
        }
    }

    return 0.0f;
}

static float decodePackAbsCurrentA(uint16_t raw_current) {
    uint16_t magnitude = (raw_current >= PACK_CURRENT_ZERO_RAW)
        ? (uint16_t)(raw_current - PACK_CURRENT_ZERO_RAW)
        : (uint16_t)(PACK_CURRENT_ZERO_RAW - raw_current);
    return (float)magnitude * PACK_CURRENT_SCALE_A;
}

CANSteering::CANSteering(int8_t tx, int8_t rx, uint16_t tx_queue, uint16_t rx_queue, uint16_t frequency) : ESP32CANManager(tx, rx, tx_queue, rx_queue, frequency) {};
void CANSteering::readHandler(CanFrame msg) {
    // 1. Prepare local variables to update under spinlock
    const uint32_t can_id = msg.identifier & 0x7FFu;
    uint16_t local_last_id = (uint16_t)can_id;
    uint8_t local_last_dlc = msg.data_length_code;

    float local_battery_soc = 0.0f;
    float local_low_temp_c = 0.0f;
    float local_high_temp_c = 0.0f;
    bool update_temps = false;
    float local_high_cell_v = 0.0f;
    float local_low_cell_v = 0.0f;
    float local_pack_abs_current_a = 0.0f;
    float local_est_pack_v = 0.0f;
    bool update_cell_pack = false;
    float command_fraction = 0.0f;
    PdcCommand* received_command = nullptr;
    float local_speedsig = 0.0f;
    bool update_speedsig = false;
    bool local_cruise_active = false;
    float local_cruise_set_speed_mph = 0.0f;
    bool update_cruise = false;
    bool update_direction = false;
    bool local_direction_reverse = false;
    bool local_park_brake_engaged = false;
    PowertrainFaultUpdate powertrain_fault_update = PowertrainFaultUpdate::None;

    switch (can_id){
        case 0x108:{
            // Low/High Temperature: big-endian uint16, 1 C (matches powertrain)
            if (msg.data_length_code >= 4) {
                local_low_temp_c = (float)readBeUint16(&msg.data[0]);
                local_high_temp_c = (float)readBeUint16(&msg.data[2]);
                update_temps = true;
            }
            break;
        }
        case 0x109:{
            // High/Low cell V (0.0001 V), Pack Abs Current (0x8000 midscale, 0.1 A)
            if (msg.data_length_code >= 6) {
                local_high_cell_v = (float)readBeUint16(&msg.data[0]) * CELL_VOLTAGE_SCALE_V;
                local_low_cell_v = (float)readBeUint16(&msg.data[2]) * CELL_VOLTAGE_SCALE_V;
                local_pack_abs_current_a = decodePackAbsCurrentA(readBeUint16(&msg.data[4]));
                local_est_pack_v = ((local_high_cell_v + local_low_cell_v) / 2.0f) * SERIES_COUNT;
                local_battery_soc = socFromPackVoltage(local_est_pack_v);
                update_cell_pack = true;
            }
            break;
        }
        case PDC_THROTTLE_COMMAND_ID:
        case PDC_REGEN_COMMAND_ID: {
            if (!msg.extd && !msg.rtr && msg.data_length_code == sizeof(float)) {
                memcpy(&command_fraction, msg.data, sizeof(command_fraction));
                if (std::isfinite(command_fraction) && command_fraction >= 0.0f &&
                    command_fraction <= 1.0f) {
                    received_command = can_id == PDC_THROTTLE_COMMAND_ID
                        ? &pdc_throttle_command : &pdc_regen_command;
                }
            }
            break;
        }
        case 0x207: {
            if (!msg.extd && !msg.rtr && msg.data_length_code >= 1) {
                local_direction_reverse = (msg.data[0] & PDC_DIRECTION_MASK) != 0;
                local_park_brake_engaged = (msg.data[0] & PDC_PARK_BRAKE_MASK) != 0;
                update_direction = true;
            }
            break;
        }
        case 0x208:{
            // mph from PCD (matches canPDC.cpp sendMessage(0x208, &mph, ...))
            if (msg.data_length_code >= sizeof(float)) {
                memcpy(&local_speedsig, msg.data, sizeof(float));
                update_speedsig = true;
            }
            break;
        }
        case CRUISE_STATUS_INPUT_ID: {
            // The PDC reports changes to cruise state and target MPH
            if (!msg.extd && !msg.rtr && msg.data_length_code >= 1 + sizeof(float)) {
                local_cruise_active = msg.data[0] != 0;
                memcpy(&local_cruise_set_speed_mph, &msg.data[1],
                       sizeof(local_cruise_set_speed_mph));
                update_cruise = true;
            }
            break;
        }
        case 0x302: {
            if (msg.data_length_code >= sizeof(uint16_t)) {
                uint16_t throttle_raw = 0;
                memcpy(&throttle_raw, msg.data, sizeof(uint16_t));

                const uint16_t ADC_MIN = 869;   // ~0.7V at rest
                const uint16_t ADC_MAX = 3228;  // ~2.6V at full press

                float acc_in = 0.0f;
                if (throttle_raw <= ADC_MIN) {
                    acc_in = 0.0f;
                } else if (throttle_raw >= ADC_MAX) {
                    acc_in = 1.0f;
                } else {
                    acc_in = (float)(throttle_raw - ADC_MIN) / (float)(ADC_MAX - ADC_MIN);
                }

#ifdef DEBUG_PRINTS
                Serial.printf("CAN 0x302: raw=%u normalized=%.3f\n", throttle_raw, acc_in);
#endif
            }
            break;
        }
        case 0x505:
            powertrain_fault_update = decodePowertrainFault(msg);
            break;
        default:
            break;
    }

    // 2. Commit updates under the spinlock critical section
    portENTER_CRITICAL(&stateMux);
    if (update_direction) {
        pdc_direction_reverse = local_direction_reverse;
        pdc_park_brake_engaged = local_park_brake_engaged;
        pdc_direction_received = true;
        pdc_direction_received_ms = millis();
    }
    can_messages_read++;
    can_last_id = local_last_id;
    can_last_dlc = local_last_dlc;
    if (update_temps) {
        battery_low_temp_c = local_low_temp_c;
        battery_high_temp_c = local_high_temp_c;
    }
    if (update_cell_pack) {
        battery_high_cell_v = local_high_cell_v;
        battery_low_cell_v = local_low_cell_v;
        battery_pack_abs_current_a = local_pack_abs_current_a;
        battery_est_pack_v = local_est_pack_v;
        battery_soc = local_battery_soc;
    }
    switch (powertrain_fault_update) {
        case PowertrainFaultUpdate::Clear:
            battery_fault_active = false;
            powertrain_estop_active = false;
            break;
        case PowertrainFaultUpdate::Estop:
            powertrain_estop_active = true;
            break;
        case PowertrainFaultUpdate::Battery:
            battery_fault_active = true;
            break;
        case PowertrainFaultUpdate::None:
            break;
    }
    if (received_command != nullptr) {
        *received_command = {command_fraction, millis(), true};
    }
    if (update_speedsig) {
        speedsig = local_speedsig;
    }
    if (update_cruise) {
        cruise_active = local_cruise_active;
        cruise_set_speed_mph = local_cruise_set_speed_mph;
    }
    portEXIT_CRITICAL(&stateMux);
}

void CANSteering::sendSteeringData() {
    // Drain pending RX before TX so BMS frames are less likely to overflow the queue
    this->runQueue(2);

    // 1. Copy shared volatile variables under critical section
    portENTER_CRITICAL(&stateMux);
    uint8_t local_regen_brake_percent = regen_brake_percent;
    float local_throttle = throttle;
    Digital_Data local_digital_data = const_cast<Digital_Data&>(digital_data);
    uint8_t local_drive_mode = drive_mode;
    bool local_hazards = hazards;
    bool local_regen_button_pressed = regen_button_pressed;
    bool local_crz_main = crz_main;
    bool local_crz_inc = crz_inc;
    bool local_crz_dec = crz_dec;
    bool local_powertrain_fault_active = battery_fault_active || powertrain_estop_active;
    portEXIT_CRITICAL(&stateMux);

    send_success = true;

    // Compute blink phase from steering wheel clock — all boards will be in sync
    bool blink_phase = getBlinkPhase();
    bool left_lamp = (local_digital_data.left_blink || local_hazards) && blink_phase;
    bool right_lamp = (local_digital_data.right_blink || local_hazards) && blink_phase;
    float regen_brake_normalized = (float)local_regen_brake_percent / 100.0f;
    uint16_t throttle_raw = (local_throttle < 0.0f) ? 0U
        : (local_throttle > (float)THROTTLE_SENT_MAX ? THROTTLE_SENT_MAX : (uint16_t)local_throttle);
    uint8_t digital_payload = 0;

    digital_payload |= (local_digital_data.headlight ? 1U : 0U) << 0;
    digital_payload |= (left_lamp ? 1U : 0U) << 1;
    digital_payload |= (right_lamp ? 1U : 0U) << 2;
    digital_payload |= (local_digital_data.direction_switch ? 1U : 0U) << 3;
    digital_payload |= (local_digital_data.horn ? 1U : 0U) << 4;
    digital_payload |= (local_crz_main ? 1U : 0U) << 5;
    digital_payload |= (local_crz_inc ? 1U : 0U) << 6;
    digital_payload |= (local_crz_dec ? 1U : 0U) << 7;

    uint8_t control_payload[2] = {
        digital_payload, static_cast<uint8_t>(local_regen_button_pressed ? 1U : 0U)
    };
    bool tx_ok = this->sendMessage(0x300, control_payload, sizeof(control_payload), CAN_SEND_TIMEOUT_MS);
    send_success &= tx_ok;

    tx_ok = this->sendMessage(0x301, (void*)&regen_brake_normalized, sizeof(float), CAN_SEND_TIMEOUT_MS);
    send_success &= tx_ok;

    tx_ok = this->sendMessage(0x302, (void*)&throttle_raw, sizeof(throttle_raw), CAN_SEND_TIMEOUT_MS);
#ifdef DEBUG_PRINTS
    if (!tx_ok) {
        Serial.printf("Failed to send CAN 0x302: raw=%u\n", throttle_raw);
    } else {
        Serial.printf("Sent CAN 0x302: raw=%u\n", throttle_raw);
    }
#endif
    send_success &= tx_ok;

    tx_ok = this->sendMessage(0x303, (void*)&local_drive_mode, sizeof(uint8_t), CAN_SEND_TIMEOUT_MS);
    send_success &= tx_ok;

    bool hazard_blink = local_hazards && blink_phase;
    tx_ok = this->sendMessage(0x304, (void*)&hazard_blink, sizeof(bool), CAN_SEND_TIMEOUT_MS);
    send_success &= tx_ok;

    // Lightings BPS fault: CAN 0x103 bit 0
    uint8_t bps_light = local_powertrain_fault_active ? 1U : 0U;
    tx_ok = this->sendMessage(0x103, (void*)&bps_light, sizeof(bps_light), CAN_SEND_TIMEOUT_MS);
    send_success &= tx_ok;
}
