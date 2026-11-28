# Jam UI simulator

This PlatformIO project exercises the buttons, status display, and stop recovery with the radio off. The selected modes are labels in the simulator.

| Hardware | Build environment | Output |
| --- | --- | --- |
| INEX AX-WiFi with NodeMCU ESP8266 | `ax_wifi_oled_test` | OLED and Serial |
| ESP32 Dev Module | `esp32dev_ui_test` | Serial |

Run from the repository root:

```sh
pio run -d jam -e ax_wifi_oled_test
pio run -d jam -e esp32dev_ui_test
```

The AX-WiFi OLED uses I²C address `0x3C`, SDA on D2 (GPIO4), and SCL on D1 (GPIO5). The mode switch uses GPIO2 and the power switch uses GPIO0. On AX-WiFi, GPIO0 is the built-in FLASH button. Use Serial at 115200 baud. To test stop recovery, select a test mode, start the simulation, send `f` over Serial, and press Power. The next Power press retries the stop.
