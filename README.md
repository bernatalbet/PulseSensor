# PulseSensor

ESP32-S3 firmware for a 3 × 3 radial-pulse sensor with 3 motorized pressure branches
(Cun / Guan / Chi).

- [docs/System.md](docs/System.md): system description, pinout, behavior
- [docs/Hardware_Review.md](docs/Hardware_Review.md): pre-assembly pinout/circuit review
- [docs/Firmware_Plan.md](docs/Firmware_Plan.md): architecture and phases
- [docs/Bringup.md](docs/Bringup.md): first power-on procedure
- [docs/Measurement.md](docs/Measurement.md): force calibration, pulse sweep, arterial pressure

## Build

ESP-IDF **v6.0.x**, target `esp32s3`.

```
idf.py set-target esp32s3
idf.py build flash monitor
```

## Layout

```
components/
  board/         pin map, safe pin states, rail switch, deep sleep
  pbus/          9-lane parallel bit-banged I2C (shared SCL)
  motor/         TMI8118 over MCPWM, 20 kHz
  battery/       BATT_GATE pulse + ADC
  leds/          LEDC pattern engine
  imu/           LSM6DSV (hardware I2C), flip-wake mode
  lps28dfw/ tmag5273/   lane-parallel sensor drivers
main/            app_main, sys (power/LEDs/sleep), sense (200 Hz sampling), ctrl (control +
                 safety + calibration), stream, proto (commands), console_usb, link_wifi, flip
Tools/           Python host tools (pip install -r Tools/requirements.txt)
                 ps_gui.py = control panel: live plots, motors, calibration, WiFi setup
                 tests/ = calibration math + simulated-device tests
```

## Status

All firmware phases are implemented and build: fixed 200 Hz sampling, motor control with
safety guards, calibration, power management, flip wake, WiFi. Host tests: calibration
math, simulated calibration runs, and the firmware control loop compiled on the PC
(`Tools/tests`). Nothing has run on hardware yet; start with [docs/Bringup.md](docs/Bringup.md).
