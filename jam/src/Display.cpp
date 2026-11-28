#include "Display.h"
#include <inttypes.h>

#ifdef JAM_AX_WIFI_OLED
#include <string.h>

static constexpr uint8_t OLED_ADDRESS = 0x3C;
static constexpr uint8_t OLED_SDA = 4; // D2
static constexpr uint8_t OLED_SCL = 5; // D1
static constexpr uint32_t OLED_REFRESH_MS = 250;
static constexpr uint32_t OLED_STOPPED_HOLD_MS = 1200;
#endif

static constexpr const char* MODE_NAMES[] = {
    "IDLE", "BT_SWEEP", "WIFI_SINGLE", "WIFI_SWEEP",
    "NOISE", "PULSE", "BROADBAND", "PINPOINT"
};
static_assert(sizeof(MODE_NAMES) / sizeof(MODE_NAMES[0]) == MODE_COUNT, "Mode names are out of sync");

void Display::begin(Stream& stream) {
    _stream = &stream;
#ifdef JAM_AX_WIFI_OLED
    Wire.begin(OLED_SDA, OLED_SCL);
    Wire.beginTransmission(OLED_ADDRESS);
    if (Wire.endTransmission() != 0) {
        _stream->println("OLED not detected at I2C address 0x3C");
        return;
    }

    _oledReady = _oled.begin(SSD1306_SWITCHCAPVCC, OLED_ADDRESS, false, false);
    if (!_oledReady) _stream->println("OLED initialization failed");
#endif
}

void Display::showStatus(const char* state, JamMode mode, uint32_t runMs) {
    if (!_stream) return;

    const char* modeName = mode < MODE_COUNT ? MODE_NAMES[mode] : "???";
    const uint32_t seconds = runMs / 1000;
    _stream->printf("[SIM] [%s] %-12s | %03" PRIu32 ".%03" PRIu32 "s\n",
                    state, modeName, seconds, runMs % 1000);
#ifdef JAM_AX_WIFI_OLED
    if (_oledReady) showOledStatus(state, modeName, seconds);
#endif
}

#ifdef JAM_AX_WIFI_OLED
void Display::showOledStatus(const char* state, const char* modeName, uint32_t seconds) {
    const uint32_t now = millis();
    const bool modeChanged = modeName != _lastOledMode;
    if (!modeChanged && strcmp(state, "READY") == 0 &&
        strcmp(_lastOledState, "STOPPED") == 0 && now - _lastOledDraw < OLED_STOPPED_HOLD_MS) {
        return;
    }

    if (!modeChanged && strcmp(state, _lastOledState) == 0 && now - _lastOledDraw < OLED_REFRESH_MS) {
        return;
    }
    snprintf(_lastOledState, sizeof(_lastOledState), "%s", state);
    _lastOledMode = modeName;
    _lastOledDraw = now;

    _oled.clearDisplay();
    _oled.setTextColor(SSD1306_WHITE);
    _oled.setTextWrap(false);
    _oled.setTextSize(1);
    _oled.setCursor(0, 0);
    _oled.print(F("AX-WIFI UI"));
    _oled.setCursor(92, 0);
    _oled.print(F("RF OFF"));
    _oled.drawFastHLine(0, 10, _oled.width(), SSD1306_WHITE);
    _oled.setTextSize(2);
    _oled.setCursor(0, 14);
    _oled.print(state);
    _oled.setTextSize(1);
    _oled.setCursor(0, 36);
    _oled.printf("MODE %s", modeName);
    _oled.setCursor(0, 52);
    _oled.printf("TIME %02" PRIu32 ":%02" PRIu32, seconds / 60, seconds % 60);
    _oled.display();
}
#endif
