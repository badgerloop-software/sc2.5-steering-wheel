#include "canSteering.h"
#include "IOManagement.h"
#include "display.h"
#include "odometer.h"
#include "const.h"
#include <zephyr/kernel.h>
#include <zephyr/logging/log.h>

LOG_MODULE_REGISTER(main, LOG_LEVEL_INF);

#define CAN_SEND_PERIOD       20 // ms (50 Hz)
#define DISPLAY_DELAY         50 // ms (20 Hz)

// Lower number = higher priority. ZephyrCAN's receive thread is 7.
#define CAN_TX_PRIORITY       7
#define DISPLAY_PRIORITY      10

#define CAN_TX_STACK_SIZE     2048
#define DISPLAY_STACK_SIZE    4096

K_THREAD_STACK_DEFINE(can_tx_stack, CAN_TX_STACK_SIZE);
K_THREAD_STACK_DEFINE(display_stack, DISPLAY_STACK_SIZE);
static struct k_thread can_tx_thread;
static struct k_thread display_thread;

K_TIMER_DEFINE(can_tx_timer, NULL, NULL);

static void canTxTask(void *p1, void *p2, void *p3) {
    CANSteering *canBus = static_cast<CANSteering *>(p1);

    k_timer_start(&can_tx_timer, K_MSEC(CAN_SEND_PERIOD), K_MSEC(CAN_SEND_PERIOD));
    while (1) {
        canBus->sendSteeringData();
        // Keeps a fixed rate, and does not send a burst to catch up if the bus was stuck
        k_timer_status_sync(&can_tx_timer);
    }
}

static void displayTask(void *p1, void *p2, void *p3) {
    uint32_t lastLoopMs = k_uptime_get_32();

    while (1) {
        uint32_t nowLoop = k_uptime_get_32();
        uint32_t deltaMs = nowLoop - lastLoopMs;
        lastLoopMs = nowLoop;

        // Copy speedsig under critical section
        k_spinlock_key_t key = k_spin_lock(&stateMux);
        float speed = speedsig;
        k_spin_unlock(&stateMux, key);

        updateOdometer(speed, deltaMs);
        renderMinimalDisplay(speed);

        k_msleep(DISPLAY_DELAY);
    }
}

int main() {
    initIO();
    initDisplay();
    initOdometer();

    static CANSteering canBus(canDev, CAN_IDS, sizeof(CAN_IDS)/sizeof(CAN_IDS[0]));
    canBus.begin();
    if (canBus.canStatus() != CAN_OK) {
        // Keep going so the display still works
        LOG_ERR("CAN init failed: %d", canBus.canStatus());
    }

    k_thread_create(&can_tx_thread, can_tx_stack, K_THREAD_STACK_SIZEOF(can_tx_stack),
                    canTxTask, &canBus, NULL, NULL,
                    CAN_TX_PRIORITY, 0, K_NO_WAIT);
    k_thread_create(&display_thread, display_stack, K_THREAD_STACK_SIZEOF(display_stack),
                    displayTask, NULL, NULL, NULL,
                    DISPLAY_PRIORITY, 0, K_NO_WAIT);
    LOG_INF("Setup done");

    return 0;
}
