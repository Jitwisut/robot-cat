#pragma once

#include <stdint.h>

enum JamMode : uint8_t {
    MODE_IDLE,
    MODE_BT_SWEEP,
    MODE_WIFI_SINGLE,
    MODE_WIFI_SWEEP,
    MODE_NOISE,
    MODE_PULSE,
    MODE_BROADBAND,
    MODE_PINPOINT,
    MODE_COUNT
};

// Active-low buttons. On AX-WiFi, D3 is the built-in FLASH switch.
#define BTN_MODE_GPIO 2
#define BTN_PWR_GPIO 0
#define BTN_LONG_PRESS_MS 1000
#define SERIAL_BAUD 115200
