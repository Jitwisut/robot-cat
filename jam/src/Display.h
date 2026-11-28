#pragma once

#include <Arduino.h>
#include "config.h"

#ifdef JAM_AX_WIFI_OLED
#include <Adafruit_SSD1306.h>
#include <Wire.h>
#endif

class Display {
public:
    void begin(Stream& stream);
    void showStatus(const char* state, JamMode mode, uint32_t runMs = 0);

private:
    Stream* _stream = nullptr;
#ifdef JAM_AX_WIFI_OLED
    void showOledStatus(const char* state, const char* modeName, uint32_t seconds);

    Adafruit_SSD1306 _oled{128, 64, &Wire, -1};
    bool _oledReady = false;
    char _lastOledState[16] = {};
    const char* _lastOledMode = nullptr;
    uint32_t _lastOledDraw = 0;
#endif
};
