#include <Arduino.h>
#include "ButtonHandler.h"
#include "Display.h"
#include "ModeManager.h"
#include "config.h"

static ModeManager modes(Serial);
static ButtonHandler modeButton(BTN_MODE_GPIO);
static ButtonHandler powerButton(BTN_PWR_GPIO);
static Display display;

static const char* statusLabel() {
    if (modes.hasStopFailure()) return "STOP ERROR";
    if (modes.isRunning()) return "RUNNING";
    return modes.getMode() == MODE_IDLE ? "IDLE" : "READY";
}

void setup() {
    Serial.begin(SERIAL_BAUD);
    Serial.println("\n=== UI TEST (RF OFF) ===");
    Serial.println("Select a mode with BTN_MODE, then press BTN_PWR to start the simulation.");
    Serial.println("Send f over Serial before stopping to simulate a failed stop.");
    modeButton.begin();
    powerButton.begin();
    display.begin(Serial);
    display.showStatus(statusLabel(), modes.getMode());
}

void loop() {
    modeButton.update();
    powerButton.update();

    if (modeButton.wasPressed() && modes.nextMode()) {
        display.showStatus(statusLabel(), modes.getMode());
    }
    if (modeButton.wasLongPressed() && modes.setMode(MODE_IDLE)) {
        display.showStatus(statusLabel(), modes.getMode());
    }

    if (powerButton.wasPressed()) {
        if (modes.isRunning() || modes.hasStopFailure()) {
            const bool stopped = modes.stop();
            display.showStatus(stopped ? "STOPPED" : "STOP ERROR", modes.getMode());
        } else if (modes.start()) {
            display.showStatus("RUNNING", modes.getMode());
        }
    }
    if (powerButton.wasLongPressed() && modes.stop()) {
        ESP.restart();
    }

    static uint32_t lastDraw = 0;
    const uint32_t now = millis();
    if (now - lastDraw >= 100) {
        lastDraw = now;
        display.showStatus(statusLabel(), modes.getMode(), modes.getRunTimeMs());
    }
}
