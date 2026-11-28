#include "ModeManager.h"

bool ModeManager::setMode(JamMode mode) {
    if (mode >= MODE_COUNT || !stop()) return false;
    _mode = mode;
    return true;
}

bool ModeManager::nextMode() {
    return setMode(static_cast<JamMode>((_mode + 1) % MODE_COUNT));
}

bool ModeManager::start() {
    if (_running || _stopFailed || _mode == MODE_IDLE) return false;
    _runStart = millis();
    _running = true;
    return true;
}

bool ModeManager::stop() {
    if (!_running && !_stopFailed) return true;

    _running = false;
    _stopFailed = false;
    for (int pending = _commands.available(); pending > 0; --pending) {
        if (_commands.read() == 'f') _stopFailed = true;
    }
    return !_stopFailed;
}

uint32_t ModeManager::getRunTimeMs() const {
    return _running ? millis() - _runStart : 0;
}
