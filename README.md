# mature_blinds

ESPHome external cover component for ESP32 blinds with TMC2209 StallGuard homing.

Use ESPHome 2026.11.2 or newer with the native ESP-IDF toolchain and the Arduino framework. [example.yaml](example.yaml) loads the component from this checkout. Supply `wifi_ssid`, `wifi_password`, `blinds_api_key` and `blinds_fallback_password` in your local secrets file. Keep that file outside version control.

## Wiring and calibration

- The two example drivers share UART and use different hardware addresses. Match each `address` to the driver wiring and connect its DIAG output to the configured input.
- The example uses GPIO2 for the status LED and GPIO5 for UART RX. Both are strapping pins on the classic ESP32. Verify cold boot and serial flashing on your board with the driver connected before suppressing their warnings.
- The example asserts the shared active-low ENN before either cover starts and releases it once both covers stop. With ENN released, the motors draw no holding current and the driver outputs float. The blinds must hold their position mechanically while idle. If each driver has separate wiring, assigning a dedicated `en_pin` to each cover lets the stepper library manage the enables independently.
- During installation, use `cover.move_down` to jog before calibration. Positive steps close the blind and negative steps open it. During a jog, another command adds steps to the current target. Before homing, jogs run without configured travel limits. Watch the blind and use **Stop** as needed.
- Run **Home** to enable absolute positioning or after a failed or cancelled homing run. Homing looks for a DIAG edge after a one-second startup interval and backs off by `homing_gap_in_steps`. The search is limited to the full travel plus the gap and the whole routine is limited by `homing_timeout` (default 180 s). Set an appropriate timeout and tune StallGuard for the motor and load.
- After calibration, a relative move with a target outside the calibrated travel is rejected. Home again if the blind moved without power or lost steps.

## OTA

The example enables encrypted native OTA using the API key. For an installed device whose firmware predates OTA encryption, follow the [ESPHome migration steps](https://esphome.io/components/ota/esphome/#enabling-encryption-on-an-existing-device) before requiring encryption. The example keeps captive-portal recovery on the fallback access point.
