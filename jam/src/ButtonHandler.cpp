/**
 * ButtonHandler.cpp — Active-low, debounce 50ms
 */
#include "ButtonHandler.h"

ButtonHandler::ButtonHandler(int gpio, uint16_t longMs)
    : _gpio(gpio), _longMs(longMs) {}

void ButtonHandler::begin() {
    pinMode(_gpio, INPUT_PULLUP);
    _wasDown = (digitalRead(_gpio) == LOW);
}

void ButtonHandler::update() {
    static const uint16_t DEBOUNCE_MS = 50;

    _pressed     = false;
    _longPressed = false;

    uint32_t now = millis();
    if (now - _lastCheck < DEBOUNCE_MS) return;
    _lastCheck = now;

    bool raw = (digitalRead(_gpio) == LOW);

    if (raw && !_wasDown) {
        _downTime  = now;
        _longFired = false;
        _pressed   = true;
    } else if (raw && _wasDown) {
        if (!_longFired && (now - _downTime) >= _longMs) {
            _longFired = true;
            _longPressed = true;
        }
    }

    _wasDown = raw;
}

bool ButtonHandler::wasPressed() const { return _pressed; }
bool ButtonHandler::wasLongPressed() const { return _longPressed; }
