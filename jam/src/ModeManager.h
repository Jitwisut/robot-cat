#pragma once

#include <Arduino.h>
#include "config.h"

class ModeManager {
public:
    explicit ModeManager(Stream& commands) : _commands(commands) {}

    bool setMode(JamMode mode);
    bool nextMode();
    bool start();
    bool stop();

    JamMode getMode() const { return _mode; }
    bool isRunning() const { return _running; }
    bool hasStopFailure() const { return _stopFailed; }
    uint32_t getRunTimeMs() const;

private:
    Stream& _commands;
    JamMode _mode = MODE_IDLE;
    bool _running = false;
    bool _stopFailed = false;
    uint32_t _runStart = 0;
};
