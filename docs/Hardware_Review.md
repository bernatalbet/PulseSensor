# Hardware / Pinout Review (pre-assembly)

Review of the pinout and the circuits described in [System.md](System.md), from the
firmware side. I have not seen the schematic. Items marked **(verify)** depend on
details I don't have.

Severity: 🔴 change the board before assembly · 🟠 strongly recommended · 🟢 OK / note only

## Decisions (2026-11-13)

The board goes to assembly **unchanged**:

- **#1 USB_PRESENT**: 2.5 V is accepted as enough for V_IH. If detection turns out flaky on
  real cables, GPIO2 is also ADC1_CH1, so firmware can confirm VBUS with the ADC while
  awake (the digital EXT1 wake stays as is).
- **#2 Charge state**: "full" = V_BAT ≥ 4.1 V with USB present. That's accurate enough for
  full-ish/empty-ish LEDs (no fuel gauge intended).
- **#3 VCC_EN**: already has a 200 k pull-up to 3.1 V, so the rail stays off during
  reset/boot ✔. Firmware also holds IO4 high in deep sleep.
- **#4**: DC-DC is a **TPS628438DRLR**. Motors are low-current coreless 6 mm gear motors
  (NFP-612-531-MG), within the DC-DC rating. Firmware still staggers motor starts and ramps
  duty so motor starts don't stack on top of WiFi TX peaks.
- **#5**: BOOT (IO0) has a 10 k pull-up + test point. EN has 10 k / 1 µF + test point ✔.
- **#6**: LSM6DSO + pull-ups are on the always-on 3.1 V rail ✔.
- LPS28DFW SA0 = 0 on all sensors → address **0x5C**.
- Parallel I²C runs at **100 kHz** with interrupts masked per byte (regular clock).
  Bus load ≈ 2.7 ms per 5 ms frame at 200 Hz.

No open hardware items remain from the firmware side.

---

## Summary

| # | Sev | Item |
|---|-----|------|
| 1 | 🔴 | `USB_PRESENT` divider gives 2.5 V, barely above V_IH (0.75 × 3.1 V = 2.33 V) |
| 2 | 🟠 | "Charged" cannot be detected reliably from V_BAT; route BQ24040 `CHG` (and `PG`) to GPIOs |
| 3 | 🟠 | `VCC_EN` needs an external gate pull-up so the sensor rail stays off during reset, boot and flashing **(verify)** |
| 4 | 🟠 | 3 motors on the 3.1 V rail that also feeds the ESP32: brownout and noise risk |
| 5 | 🟠 | Add a BOOT (GPIO0) pad/button and an EN RC/reset pad (recovery when firmware sleeps or crashes) |
| 6 | 🟠 | LSM6DSO, its I²C pull-ups and its INT must be on the **always-on** rail **(verify)** |
| 7 | 🟢 | Parallel bit-bang I²C: all 10 pins sit in GPIO bank 1. This design works well |
| 8 | 🟢 | Wake pins IO1/IO2 are RTC GPIOs → EXT1 "any high" works |
| 9 | 🟢 | ADC pins IO6/IO7 are on ADC1 (works with WiFi) |
| 10 | 🟢 | No strapping pins used (0, 3, 45, 46) ✔ · USB on 19/20 ✔ · JTAG pins 39–42 used as GPIO: fine with USB-JTAG |
| 11 | 🟢 | `BATT_GATE` AC-coupled level shifter works; check P-MOS V_GS(th) |
| 12 | 🟢 | PWM resources: MCPWM for motors, LEDC for LEDs |
| 13 | 🟢 | 3.1 V supply: within spec (3.0–3.6 V), but small margin |
| 14 | — | Naming/part-number inconsistencies to confirm |
| 15 | — | Mechanical/magnetic notes (not board changes) |

---

## 1. 🔴 USB_PRESENT threshold margin

The 10 k/10 k divider from VBUS gives 2.50 V at 5.00 V. With VDD = 3.1 V the ESP32-S3
V_IH(min) is 0.75 × VDD = **2.33 V**, so a "high" needs VBUS ≥ 4.65 V. USB allows VBUS down
to 4.40–4.75 V at the device, and cable drop during charging (BQ24040 drawing up to
800 mA) can pull it lower. Detection would then fail intermittently, and wake-on-USB would
fail with it.

**Fix (pick one):**
- Change the ratio, e.g. **R_top = 6.8 k, R_bot = 10 k**: 4.4 V → 2.62 V, 5.0 V → 2.98 V,
  5.5 V → 3.27 V (stays below VDD + 0.3 V). Or
- Better: use the BQ24040 **`PG`** pin (open-drain, low when the input is valid) with a
  pull-up to 3.1 V. It is driven by the charger's own input-detection logic. Polarity is
  inverted (low = USB present), and EXT1 on the S3 supports `ANY_LOW` only when **all** EXT1
  pins wake on low. Since `ACCEL_WU` is active high, use EXT1 (any-high) for one source and
  **EXT0** (single pin, either level) for the other, or set the LSM6DSO INT to active-low
  (`H_LACTIVE`). Both work.

## 2. ✔ Charge status: use the charger's CHG pin

**Done in the final routing:** CHG → IO18 (firmware enables the internal pull-up).

The LED behavior "red breathing below 4.1 V, green when charged" can't be done reliably
with a voltage threshold. During charging the measured V_BAT is the charger output: it
reaches ~4.2 V early in the CC phase and then sits at 4.2 V through the whole CV phase
while the current tapers. A threshold would show "charged" well before termination.

**Fix:** connect BQ24040 **`CHG`** (open-drain, low while charging) to a free GPIO with a
pull-up to 3.1 V. Free pins that are good candidates: **IO18, IO21** (RTC-capable), IO47, IO48.
Together with `PG`, this replaces item 1 as well:

| PG | CHG | State |
|----|-----|-------|
| H  | x   | No USB |
| L  | L   | Charging |
| L  | H   | Charge done (or fault/TS disabled) |

(Pull-ups on the always-on rail. With no USB, both pins are Hi-Z, so the pull-ups draw no current.)

## 3. 🟠 VCC_EN default state

The rail is on when IO4 is **low**. During power-on, reset, brownout, flashing and the
first ~100 ms of boot, IO4 floats (the GPIO is not driven until firmware configures it).
Without an external pull-up on the P-MOS gate, the sensor rail and the 3 H-bridges can turn
on uncontrolled while the motor inputs also float.

**Fix:** 100 k gate-to-source pull-up (to 3.1 V) on the VCC_EN P-MOS, if it isn't already
there. Firmware will also hold IO4 high in deep sleep (`gpio_hold_en` + `gpio_deep_sleep_hold_en`).

Also consider a **soft-start** on that P-MOS (e.g. series gate resistor plus a gate-drain
cap, or a load switch with controlled slew). Switching ~15 sensors' decoupling and 3
H-bridges' bulk caps onto the rail that also feeds the ESP32 can dip it enough to trigger a
brownout reset at the moment the rail turns on.

## 4. 🟠 Motors on the ESP32 rail

The 3 gear motors are powered from the switched 3.1 V rail, which comes from the same
DC-DC as the ESP32. Concerns:

- **Peak current:** 3 stall currents + WiFi TX peaks (~350 mA) + sensors. What is the DC-DC
  part and its current rating? (The text says "ultra-low Iq DCDC (BQ24040DSQR)", but the
  BQ24040 is the charger. Which part is the DC-DC?)
- **Noise:** motor commutation noise on the same rail as the LPS28DFW pressure sensors,
  whose AC pulse signal is tiny compared to the DC.
- **Motor voltage:** is a 3.1 V motor supply what you want? What is the motor's rated voltage?

**Options:** power the H-bridges from **V_BAT** through their own switch (if the TMI8118
V_M range allows it; check that IN thresholds are OK with 3.1 V logic), or at least add bulk
capacitance and a ferrite/RC between the motor section and the sensor section. Firmware will
also limit max duty, ramp the PWM and avoid starting the 3 motors at the same instant.

## 5. 🟠 Recovery / programming access

The firmware spends most of its time in deep sleep, and deep sleep shuts down the
USB-Serial-JTAG. As long as USB_PRESENT works, the firmware stays awake when USB is
plugged in. But a firmware bug (crash loop, USB pin misconfiguration, early sleep) could
make the board hard to reflash.

**Fix:** a **BOOT button or test pad on GPIO0** (to GND) and an **EN** reset pad/button with the
usual RC (10 k / 1 µF). TX0/RX0 test pads (module pins 39/40) are a cheap extra.

## 6. 🟠 Accelerometer power domain (verify)

To wake the device, the LSM6DSO, **its SDA/SCL pull-ups** and its INT line must be on the
always-on 3.1 V rail, not on the VCC_EN-switched rail. If the pull-ups were on the switched
rail, IO8/IO9 would be back-powered. Please confirm.

Suggestion: route LSM6DSO **INT2** to a free GPIO as well (not required). One INT can stay
dedicated to wake and the other to data-ready during streaming.

## 7. 🟢 Parallel bit-bang I²C: why the pinout is good

SCL = IO33 and SDA = IO34…IO42 all live in **GPIO bank 1** (GPIO32–48). In practice:

- **One register read** (`GPIO_IN1_REG`) samples all 9 SDA lines at once.
- **One register write** (`GPIO_ENABLE1_W1TS/W1TC`, open-drain emulated by toggling
  output-enable with output = 0) drives all 9 lines at once, **each with its own bit**.

All 9 devices with the same address are therefore accessed **in the same transaction**: a
write can send different data per line, a read returns 9 independent bytes, and ACKs are
checked per line. The address collision becomes an advantage, because **all 9 pressure
sensors are sampled at the same instant**. Estimated bus load at 400 kHz: TMAG read at
1 kHz + pressure read at 200 Hz ≈ 30 % of the bus. That's enough.

Electrical notes:
- SCL push-pull + 200 Ω: no clock stretching is possible, and none of these sensors needs it. ✔
- SDA 4.7 k with ~2 devices + trace per line: rise time ≈ 150 ns, OK for 400 kHz. ✔
- GPIO33–37 belong to the **VDD_SPI** power domain. They are free on the N8 module only
  because it has no octal PSRAM. Don't swap to an octal-PSRAM module. (The MINI-1 has no
  such variant; the N4R2 uses quad PSRAM and is fine too.)
- The LPS28DFW has an SA0 pin (0x5C/0x5D). Please tell me which level you tied it to.
  The TMAG5273**A**2 uses 0x35.

## 8–10. 🟢 Wake, ADC, strapping

- RTC GPIOs on the S3 are GPIO0–21. IO1 and IO2 can both be EXT1 wake sources (any-high). ✔
- IO6 = ADC1_CH5, IO7 = ADC1_CH6. ADC2 is unusable while WiFi is active, so ADC1 is the
  right choice. ✔
- Strapping pins 0, 3, 45, 46 are unused. ✔ USB D−/D+ on GPIO19/20 = module pins 23/24. ✔
- GPIO39–42 (MTCK/MTDO/MTDI/MTMS) as SDA: JTAG goes through USB by default, so no conflict. ✔

## 11. 🟢 BATT_GATE level shifter

The scheme works. At rest IO5 = 3.1 V and gate = V_BAT. A falling edge drops the gate by
~3.1 V (V_GS ≈ −3.1 V), and the gate then relaxes back toward V_BAT with τ = 200 k × 220 nF = 44 ms.

- After a ~2 ms window V_GS is still ≈ −2.95 V, so the P-MOS stays fully on if |V_GS(th)| ≲ 1.5 V
  **(verify the part)**.
- On the rising edge the gate is kicked up to V_BAT + 3.1 × (1 − e^(−t/τ)). That's tiny for short
  pulses and at most V_BAT + 3.1 V if IO5 stays low for a long time (V_GS = +3.1 V, harmless).
- Divider settling: 5 k × 10 nF = 50 µs → wait ≥ 0.5 ms before sampling. Firmware: 1 ms.
- No DC drain when idle. ✔ IO7 TS-pin trick: matches my understanding of BQ2404x (pulling
  TS low inhibits charging). Firmware keeps IO7 as input with **no** internal pulls.

## 12. 🟢 PWM resources

LEDC on the S3 has 8 channels: 6 motor + 2 LED would use all of them. Better: put the
**motors on MCPWM unit 0** (3 operators × 2 generators = 6 outputs, 20 kHz, ~9-bit resolution
at 10 MHz, with force-level support for brake/coast) and the **LEDs on LEDC** (hardware
fade for breathing).

## 13. 🟢 3.1 V supply

ESP32-S3 VDD range is 3.0–3.6 V, so 3.1 V is in spec but leaves 100 mV for WiFi TX transients.
Keep ≥ 22 µF bulk near the module, and the firmware will set the brownout level as low as
safe. Also, as the battery approaches ~3.2 V the buck enters dropout and the rail drops
below 3.1 V. Firmware will treat V_BAT < ~3.3 V as "shut down, don't wake".

## 14. Inconsistencies to confirm

- DC-DC part number (text says BQ24040DSQR, which is the charger).
- Accelerometer part: "LSM6DSOETR3". I'll assume an **LSM6DSO** register map (WHO_AM_I 0x6C).
- LED polarity (active high?) and whether the LEDs are on the always-on rail.

## 15. Mechanical / magnetic notes (no board change)

- Each branch has several magnets close to both TMAGs: the shaft magnet, the platform/height
  magnet, the 2 breakaway magnets, the return magnet, plus the motor's own magnets, and the
  neighboring branch is 18.4 mm away. The shaft-angle reading may depend on platform height
  (and vice versa). Calibration will be designed so this coupling can be measured and, if
  needed, compensated with a 2-D table.
- The breakaway check compares measured height with the height predicted from the shaft
  angle. The platform-vs-shaft curve can be calibrated **without any external reference**
  by running the motor with no wrist present.
