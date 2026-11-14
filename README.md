# PulseSensor

ESP32-S3 firmware for a 3 × 3 radial-pulse sensor with 3 motorized pressure branches
(Cun / Guan / Chi).

- [docs/System.md](docs/System.md): system description, pinout, behavior
- [docs/Hardware_Review.md](docs/Hardware_Review.md): pre-assembly pinout/circuit review
- [docs/Firmware_Plan.md](docs/Firmware_Plan.md): architecture and phases
- [docs/Bringup.md](docs/Bringup.md): first power-on procedure

## Build

ESP-IDF **v6.0.x**, target `esp32s3`.

```
idf.py set-target esp32s3
idf.py build flash monitor
```

## Layout

```
main/            app_main, rail sequencing (sys), ASCII protocol (proto), USB console
components/
  board/         pin map, safe pin states, rail switch, deep sleep
  pbus/          9-lane parallel bit-banged I2C (shared SCL)
  motor/         TMI8118 over MCPWM, 20 kHz
  battery/       BATT_GATE pulse + ADC
  leds/          LEDC pattern engine
  imu/           LSM6DSO (hardware I2C)
Tools/           Python host tools (pip install -r Tools/requirements.txt)
                 ps_gui.py = control panel: live plots, motors, calibration
                 tests/ = calibration math + simulated-device tests
```

## Status

Phases 0–3 (bring-up, sensors, slot-scheduled sampling, host GUI). See the plan for what comes next.
