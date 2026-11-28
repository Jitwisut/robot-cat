/**
 * ButtonHandler.h — อ่านปุ่ม + debounce + long press
 */
#pragma once
#include <Arduino.h>
#include "config.h"

class ButtonHandler {
public:
    explicit ButtonHandler(int gpio, uint16_t longMs = BTN_LONG_PRESS_MS);
    void begin();
    void update();
    bool wasPressed() const;
    bool wasLongPressed() const;

private:
    int      _gpio;
    uint16_t _longMs;
    bool     _pressed     = false;
    bool     _longPressed = false;
    bool     _wasDown     = false;
    uint32_t _downTime    = 0;
    uint32_t _lastCheck   = 0;
    bool     _longFired   = false;
};
