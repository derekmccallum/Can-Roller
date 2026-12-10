# Can-Roller

A motorised belt-driven rack that rolls up to 12 drink cans in unison, so they can be filmed turning through a full revolution. Stepper motors drive the belts, and planned runs stop only when the can label is back at the face it started on.

> **Platform status**
>
> - **Current direction: ESP32 + TMC2209.** A port of v7 exists at [`esp32/can-roller-esp32/can-roller-esp32.ino`](esp32/can-roller-esp32/can-roller-esp32.ino); it compiles but is **not yet tested on the rig**. It has no physical controls: everything is operated from a web page served by the ESP32. See [ESP32 / TMC2209 (in development)](#esp32--tmc2209-in-development).
> - **Legacy: Arduino Uno + CNC Shield v3 + DRV8825.** This platform is frozen at the tag [`uno-v7-final`](https://github.com/derekmccallum/Can-Roller/tree/uno-v7-final), whose firmware is [`can-roller-v7.ino`](can-roller-v7.ino). Earlier versions (v1–v6) are kept as historical snapshots. See [Arduino Uno / CNC Shield / DRV8825 (legacy)](#arduino-uno--cnc-shield--drv8825-legacy).
>
> The ESP32 version is intended to keep v7's behaviour (same motion logic; only the input source changes from buttons, pots and a switch to a web page). The shared sections below describe that behaviour in terms of controls, not pins.

## Contents

- [Shared: both platforms](#shared-both-platforms)
  - [Mechanics](#mechanics)
  - [Can sizes and motion maths](#can-sizes-and-motion-maths)
  - [Controls](#controls)
  - [How a planned run works](#how-a-planned-run-works)
  - [v7 behaviour notes](#v7-behaviour-notes)
- [Arduino Uno / CNC Shield / DRV8825 (legacy)](#arduino-uno--cnc-shield--drv8825-legacy)
  - [Parts list](#parts-list)
  - [Pin assignments](#pin-assignments)
  - [Wiring notes](#wiring-notes)
  - [Quick start](#quick-start)
  - [Arduino motion figures](#arduino-motion-figures)
  - [DRV8825 current setting](#drv8825-current-setting)
  - [Potentiometer filter](#potentiometer-filter)
  - [Version history](#version-history)
- [ESP32 / TMC2209 (in development)](#esp32--tmc2209-in-development)
  - [Parts](#parts-chosen-not-yet-tested-on-the-rig)
  - [Pin map](#pin-map-chosen-not-yet-tested-on-the-rig)
  - [Wiring](#wiring-chosen-not-yet-tested-on-the-rig)
  - [Driver settings](#driver-settings-chosen-not-yet-tested-on-the-rig)
  - [Driver safety checks in the firmware](#driver-safety-checks-in-the-firmware)
  - [Web interface](#web-interface-not-yet-tested-on-the-rig)
  - [Network and wifi_secrets.h](#network-and-wifi_secretsh-not-yet-tested-on-the-rig)
  - [Firmware update over Wi-Fi](#firmware-update-over-wi-fi-not-yet-tested-on-the-rig)
  - [Safety notes](#safety-notes)
  - [Build and flash](#build-and-flash)
  - [First power-up checklist](#first-power-up-checklist-not-yet-done)
  - [Still to decide or check](#still-to-decide-or-check)
- [Repository contents](#repository-contents)
- [License](#license)

## Shared: both platforms

Everything in this part is independent of the electronics. The behaviour described is the v7 behaviour, which the ESP32 version is meant to match. Figures given in steps or steps/s are v7 values, which assume 1/8 microstepping (1600 steps/rev). The ESP32 build is configured for the same 1/8 microstepping, so they carry over; see [Arduino motion figures](#arduino-motion-figures).

### Mechanics

The rack uses two closed-loop GT2 timing belts (2 mm pitch, 6 mm wide) with GT2 drive pulleys (20-tooth on the legacy Arduino build, 30-tooth on the ESP32 rig). Belt travel turns the cans (see [Can sizes and motion maths](#can-sizes-and-motion-maths)).

| Qty | Part |
|----:|------|
| 2 | Machifit GT2 timing pulley, 20 teeth, 5 mm bore, 6 mm belt (as built for the Arduino version; the ESP32 rig now uses 30-tooth drive pulleys) |
| 4 | GT2 idler pulley, 20 teeth |
| 2 | GT2 closed-loop timing belt, 2 mm pitch, 6 mm wide, 750 teeth (1500 mm) |

The base plate (`can roller base.dxf`) and 3D-printed parts (`3d_printed_parts/`) are included in this repo.

The stepper motors, drivers and controller are platform-specific. For the legacy build see the [Parts list](#parts-list); for the ESP32 build see [ESP32 / TMC2209 (in development)](#esp32--tmc2209-in-development). The motors and mechanics are the same on both.

### Can sizes and motion maths

Cans roll without slipping and are constrained from translating, so can rotation is belt travel divided by can circumference.

| Can size | Diameter | Circumference | Motor revs per can rev (20T, Arduino) | Motor revs per can rev (30T, ESP32) |
|----------|---------:|--------------:|------------------------------------:|------------------------------------:|
| 400 ml standard | 66.04 mm | 207.5 mm | 5.187 | 3.458 |
| 250 ml slim | 53 mm | 166.5 mm | 4.163 | 2.775 |

```
belt travel per motor rev = 2 mm × pulley teeth       = 40 mm (20T) / 48 mm (24T) / 60 mm (30T)
can circumference         = π × diameter              = 207.5 mm (66.04 mm) / 166.5 mm (53 mm)
motor revs per can rev    = can circumference / belt travel per motor rev
steps per can rev         = motor revs per can rev × steps per motor rev
```

Position-aligned stops depend on steps per can rev, so the steps per motor rev (motor full steps × microstepping) must match the real driver setting. If you change the pulleys, belt travel per motor rev changes and so does steps per can rev; both sketches have a `PULLEY_TEETH` constant for this (20 in v7, 30 in the ESP32 sketch).

For the Arduino build (1/8 microstepping, 1600 steps per motor rev, 20T pulleys) this gives 8299 steps per can rev (standard) and 6660 (slim). The ESP32 build uses the same 1/8 microstepping (see [ESP32 / TMC2209 (in development)](#esp32--tmc2209-in-development)) but 30T pulleys, which gives 5533 steps per can rev (standard) and 4440 (slim). The v7 step constants for ramps and speed range carry over; the steps-per-can-rev figures do not.

### Controls

The behaviour of every control is the same on both platforms; only the way you operate it differs.

- **Arduino build:** physical controls (two buttons, two pots, a 3-position switch). Pin numbers are in [Pin assignments](#pin-assignments).
- **ESP32 build:** no physical controls. Everything is a control on a web page served by the ESP32 (see [Web interface](#web-interface-not-yet-tested-on-the-rig)). The pots, buttons, CAN SIZE switch and RC filters are not fitted.

| Control | Function (both platforms) | Arduino | ESP32 web page |
|---------|---------------------------|---------|----------------|
| Start / stop | **Idle:** start a run. **Running:** cancel; ramps down smoothly from the current speed and stops (not position-aligned). | One START button that toggles | Separate **START** (idle only) and **STOP** (running, also during the reverse pause) buttons |
| Reverse | **Idle:** set the direction for the next run. **Running:** ramp down, flip direction, pause 130 ms, ramp back up, then finish the run on a whole-rotation boundary relative to the original START position. | One REVERSE button that does either, depending on state | Direction (Forward / Reverse) chosen on the page, changeable only while idle; separate **REVERSE NOW** button, only while running |
| SPEED | Cruise step rate, 1000–9500 steps/s (Arduino) or 1000–7000 steps/s (ESP32; this cap was set while the rig had 20T pulleys and has not been revisited for 30T). Read continuously during a run (filtered, so it can be adjusted mid-run). | Pot | Slider; also shows the can RPM |
| RUNTIME | Minimum run time, 3–10 s. Read once when the run starts. | Pot | Slider |
| CAN SIZE | Standard 400 ml (66.04 mm) and slim 250 ml (53 mm): position-aligned stop. Time-based: stop on elapsed time, no alignment (the v5 behaviour). Read once when the run starts. | 3-position centre-off switch | Selector: Standard 400 ml / Slim 250 ml / Time-based |
| Saved settings | | Pot and switch positions are the settings | SPEED, RUNTIME, CAN SIZE and direction are saved across power cycles (defaults: 2000 steps/s, 8 s, standard, forward) |

Differences on the ESP32 build, spelled out: START and STOP are separate buttons (v7's single START button toggled), the direction for the next run is chosen on the page instead of by pressing REVERSE while idle, REVERSE NOW is a separate button that does nothing while idle, and the settings survive a power cycle. START also needs both TMC2209 drivers to be configured; otherwise the page shows an error. Nothing else differs: the ramps, filtering, position alignment and reverse handling are the same code as v7.

SPEED changes are filtered with an 8-sample moving average and a rate limiter (max 3000 steps/s² change), so the response stays smooth. This applies to the web SPEED slider exactly as it did to the pot.

### How a planned run works

SPEED and RUNTIME together set a *minimum* amount of motion. In the standard and slim positions, the firmware rounds that up to the next whole number of can rotations for the selected diameter. It counts the step pulses it actually emits, so the label ends where it began. Rotation count is tracked as a signed position, so a mid-run reverse still ends on a whole rotation of the original START position.

The ramp is 0.5 s up and 0.5 s down. The slim can uses a longer 1.0 s ramp (`RAMP_MS_SLIM` in v7) instead of 0.5 s (`RAMP_MS`). The lighter can slips about 3 mm during a fast ramp-up otherwise. If a shortfall reappears after belt wear or retensioning, increase the slim ramp.

In the time-based position there is no alignment: the ramp-down starts one ramp length before the RUNTIME set at START has elapsed, so the run lasts about that long.

### v7 behaviour notes

**Ramp-down always gets its full distance (v7).** The ramp-down distance is `(rate + 200) × ramp ms / 2000` steps, about 4850 steps for the slim can at 9500 steps/s. v6 only started looking for the stop within the last 3000 steps, which is too late for the slim can above about 5800 steps/s, so the stop could arrive while still at speed. v7 starts looking early enough for any SPEED setting and either ramp length. If SPEED was turned up just before the ramp-down, the ramp starts from the highest rate that fits the distance left (at most 300 steps/s lower), so the stop stays gentle.

**Reverse near the end of a run (v7).** After a reverse, the next aligned position can be closer than the distance needed to ramp up and ramp down again. When the run resumes, v7 adds whole can rotations to the planned motion until there is room for a full ramp up plus a full ramp down. The room for the ramp-down assumes SPEED may be turned up to maximum, so the stop is still gentle if you do. The stop still lands on a whole rotation of the original START position. The cost is extra rotation after a reverse: with a single reverse, about 7% of standard-can runs and 32% of slim-can runs gain more than half a rotation, and in the worst case about 1 (standard) or 3 (slim) rotations. At low SPEED an extra rotation takes several seconds.

## Arduino Uno / CNC Shield / DRV8825 (legacy)

**Frozen** at tag [`uno-v7-final`](https://github.com/derekmccallum/Can-Roller/tree/uno-v7-final) with `can-roller-v7.ino`. This is the last build for this platform. Nothing in this part is expected to change.

### Parts list

| Qty | Part |
|----:|------|
| 1 | Elegoo Uno R3 |
| 1 | Arduino CNC Shield v3 |
| 2 | DRV8825 stepper drivers |
| 2 | HANPOSE 17HS4401-S NEMA 17 stepper motor (1.7 A, 40 N·cm, 4-lead) |
| 2 | Potentiometers (SPEED, RUNTIME), each with a 1.5 kΩ resistor and 100 nF ceramic capacitor for filtering |
| 2 | Momentary push buttons (START, REVERSE) |
| 1 | 3-position centre-off switch (CAN SIZE) |
| 1 | 12 V power supply for the CNC shield |

The timing pulleys, idlers and belts are listed under [Mechanics](#mechanics).

### Pin assignments

| Signal | Pin | Notes |
|--------|-----|-------|
| START button | A0 | `INPUT_PULLUP`, pressed = LOW |
| REVERSE button | A1 | `INPUT_PULLUP`, pressed = LOW |
| SPEED pot | A2 | Wiper via the [filter](#potentiometer-filter) |
| RUNTIME pot | A3 | Wiper via the [filter](#potentiometer-filter) |
| CAN SIZE switch, slim position | A4 | `INPUT_PULLUP`; closed to GND = 250 ml slim can |
| CAN SIZE switch, time-based position | A5 | `INPUT_PULLUP`; closed to GND = time-based stop, no alignment. Centre (both open) = 400 ml standard can |
| X_STEP | D2 | Step output (CNC shield X) |
| X_DIR | D5 | Direction output (CNC shield X) |
| EN | D8 | Driver enable, active LOW |

`A_STEP` and `A_DIR` are not configured; see [Wiring notes](#wiring-notes).

### Wiring notes

<img width="600" alt="CNC Shield v3" src="https://europe1.discourse-cdn.com/arduino/original/4X/c/f/9/cf988326f7e0baaa42da84e9b4440201e97f966a.jpeg" />

**Inputs:** buttons and switch contacts go between the pin and GND (`INPUT_PULLUP`, pressed = LOW). Pots go 5 V → one end, wiper → pin (via the filter below), GND → other end. The CAN SIZE switch common goes to GND.

**Microstepping (both drivers):** MS1 ON, MS2 ON, MS3 OFF = 1/8 step → 200 × 8 = **1600 steps/rev**, on a 12 V supply.

**Second motor (A slaved to X):** place a jumper from **A → X** on the CNC shield. This ties `A_STEP` to `X_STEP` and `A_DIR` to `X_DIR`, so both motors receive identical signals and the Arduino only drives X. The sketch deliberately leaves `A_STEP` and `A_DIR` unconfigured; driving both tied pins from the Arduino would put two outputs at different levels on the same net. The second motor turns the opposite way because of how it is mounted, so no extra code is needed.

### Quick start

1. Assemble the hardware and wiring above, and set the DRV8825 jumpers and Vref.
2. Open `can-roller-v7.ino` in the Arduino IDE (board: *Arduino Uno*) and upload it. The sketch uses only `Arduino.h`; no libraries to install. `arduino-cli` works too.
3. Set the **CAN SIZE** switch to match the cans being rolled.
4. Set **SPEED** and **RUNTIME**, then press **START**.

### Arduino motion figures

These figures depend on 1/8 microstepping (1600 steps/rev). The ESP32 build is configured for the same setting, so they apply to both; if its microstep setting is ever changed they do not. The general formulas are in [Can sizes and motion maths](#can-sizes-and-motion-maths).

```
steps per motor rev  = 200 × 8                    = 1600
belt travel per rev  = 2 mm × pulley teeth        = 40 mm (20T) / 48 mm (24T)
motor rev/s          = step rate / 1600
belt speed (mm/s)    = motor rev/s × belt travel per rev
can circumference    = π × diameter               = 207.5 mm (66.04 mm) / 166.5 mm (53 mm)
can rev/s            = belt speed / can circumference
```

The v7 sketch uses `PULLEY_TEETH = 20`; the ESP32 sketch uses `PULLEY_TEETH = 30`. If you change the pulleys, update that constant, as the position-aligned stop depends on it. The ESP32 SPEED slider stops at 7000 steps/s, which with 30T is 75.9 RPM (standard) / 94.6 RPM (slim), 262.5 mm/s of belt speed.

Resulting can speeds across the SPEED range:

| Pulley | Can | 1000 steps/s | 9500 steps/s |
|--------|-----|--------------|--------------|
| 20T | 66.04 mm standard | 7.2 RPM (8.30 s/rev) | 68.7 RPM (0.87 s/rev) |
| 20T | 53 mm slim | 9.0 RPM (6.66 s/rev) | 85.6 RPM (0.70 s/rev) |
| 30T (ESP32) | 66.04 mm standard | 10.8 RPM (5.53 s/rev) | 103.0 RPM (0.58 s/rev) |
| 30T (ESP32) | 53 mm slim | 13.5 RPM (4.44 s/rev) | 128.4 RPM (0.47 s/rev) |
| 24T | 66.04 mm standard | 8.7 RPM (6.92 s/rev) | 82.4 RPM (0.73 s/rev) |
| 24T | 53 mm slim | 10.8 RPM (5.55 s/rev) | 102.7 RPM (0.58 s/rev) |

### DRV8825 current setting

The DRV8825 chopper current limit is set by the Vref trimpot and the board's sense resistors:

```
I_limit = Vref / (5 × R_sense)
```

On standard DRV8825 boards `R_sense` = 0.100 Ω, which gives **I_limit = 2 × Vref**. Check the resistor marking on your boards: if they read `R200` (0.2 Ω) the figure is half as much. (The `Vref / (8 × R_sense)` formula is for the A4988, not the DRV8825.)

| | |
|---|---|
| Motor | HANPOSE 17HS4401-S, 1.7 A/phase, 40 N·cm |
| Measured Vref | 0.7 V (multimeter between the trimpot's metal top and GND) |
| Resulting limit | 0.7 V ÷ (5 × 0.1 Ω) = **1.4 A** (about 82 % of rated) |

#### Choosing a setting

| Target | Vref (0.1 Ω) | Notes |
|--------|-------------|-------|
| 70 % of rated (1.19 A) | 0.60 V | Cooler running; try first if the motors get hot |
| 80 % of rated (1.36 A) | 0.68 V | Close to the current 0.7 V setting; this is the practical upper limit without extra cooling |
| 100 % of rated (1.7 A) | 0.85 V | Do not exceed; needs a heatsink and fan, and the motor will be very hot |

**0.7 V is a good setting for this build.** Only raise it if the belts slip or the motors skip steps under load, and then only in small steps while monitoring motor temperature. Rolling cans do not need much torque.

#### Adjusting Vref

1. Power off.
2. Connect the multimeter: black probe → GND, red probe → the metal top of the trimpot (touch with the probe or a screwdriver).
3. Power on (the motors do not need to move) and turn the trimpot slowly: clockwise increases, counter-clockwise decreases.
4. Power off before removing the multimeter.

#### Temperature check

After 5–10 minutes of running, the motors should feel:

- Warm (40–50 °C): normal
- Hot but holdable for 2 s or more (50–70 °C): acceptable
- Too hot to hold (> 70 °C): reduce Vref

### Potentiometer filter

Noise on the SPEED and RUNTIME pot inputs is reduced with an RC low-pass filter on each pot (A2 and A3).

![Pot filter circuit](pot-filter.png)

1. Pot wiper → one leg of the resistor.
2. Other resistor leg → the Arduino pin (A2 or A3) **and** one leg of the capacitor.
3. Other capacitor leg → GND.

The junction of the resistor, Arduino pin, and capacitor is where the filtered signal sits. Ceramic capacitors are non-polarised, so orientation doesn't matter.

Cutoff frequency = 1 / (2π × R × C). With 100 nF:

| R | Cutoff |
|---|--------|
| 1 kΩ | ~1.6 kHz |
| 1.5 kΩ (fitted) | ~1.06 kHz |

**Why a resistor as well as a capacitor?**

- It makes the filter behave consistently; with a capacitor alone the cutoff would depend on the pot's position.
- It isolates the capacitor from the ADC input, which has its own source-impedance limits.
- It limits the current when the capacitor charges and discharges.

The sketch also filters in software: an 8-sample moving average and a rate limiter (max 3000 steps/s² change) on the SPEED reading, so the filter does not make the response sluggish.

### Version history

Each version is a separate sketch in this repo. v7 is the final version for this platform; v1–v6 are historical snapshots, kept for reference.

| Version | What changed |
|---------|--------------|
| v1 | UNO + CNC Shield + 2× DRV8825. START (run or graceful cancel), REVERSE (direction for next run), SPEED pot read once at start. 0.5 s soft start/stop, DDS (phase-accumulator) stepping. Fixed 8 s run. |
| v2 | Added RUNTIME pot on A3 (3–10 s, latched at START). |
| v3 | Live cruise-speed changes during a run: 5-sample moving average, rate limiting, and 50 ms sampling to filter pot noise. |
| v4 | REVERSE during a run: ramp down, flip direction, wait, ramp back up. |
| v5 | Drives only `X_STEP`/`X_DIR` to suit the A→X shield jumper (avoids driving two tied pins). |
| v6 | Position-aligned stops via CAN SIZE switch (A4/A5). Counts emitted step pulses and rounds the planned motion up to whole can rotations; mid-run reverse preserves the original START reference. Longer ramp for slim cans. A5 position keeps v5's time-based stop. |
| **v7** | Fixes abrupt planned stops found in v6. (1) The ramp-down check now starts early enough for the slim can's long ramp at high SPEED (v6 could stop while still at speed). (2) After a mid-run REVERSE, whole can rotations are added to the planned motion until there is room for a full ramp up and ramp down. (3) If SPEED is raised just before the ramp-down, the ramp starts from the rate that fits the distance left. A5 time-based stop and START cancel are unchanged. Intended as the last Uno / CNC Shield / DRV8825 version. |

## ESP32 / TMC2209 (in development)

**Status: chosen, not yet tested on the rig.** The firmware [`esp32/can-roller-esp32/can-roller-esp32.ino`](esp32/can-roller-esp32/can-roller-esp32.ino) is a port of `can-roller-v7.ino` and compiles for `esp32:esp32:esp32`. Everything below is the design decision; none of it has been run on hardware yet. The motion logic (state machine, DDS stepping, position counting, ramps, cruise gate, reverse-resume, time-based mode, filtering) is copied from v7 unchanged, so the [shared sections](#shared-both-platforms) describe it exactly. Only the platform layer and the input source differ: pins, driver enable, TMC2209 setup over UART, and a web page instead of buttons, pots and a switch.

**Why this platform.** An ESP32 paired with TMC2209 stepper drivers is a better fit than the Arduino Uno / CNC Shield / DRV8825 combination. The TMC2209 offers much quieter operation (StealthChop), UART-configurable current and microstepping (no Vref trimmer or MS jumpers), and interpolation to 256 microsteps, while the ESP32 brings a faster CPU.

### Parts (chosen, not yet tested on the rig)

| Qty | Part |
|----:|------|
| 1 | ESP32 DevKit: 30-pin, CH340 USB-serial, USB-C (classic ESP32-WROOM-32, the same board as the camera-boom driver); FQBN `esp32:esp32:esp32`. Powered from USB, not from the 12 V brick |
| 2 | TMC2209 stepper driver modules |
| 2 | HANPOSE 17HS4401-S NEMA 17 stepper motor (1.7 A), same as the legacy build |
| 2 | GT2 timing pulley, 30 teeth, for 6 mm belt (drive pulleys; replace the 20-tooth ones in [Mechanics](#mechanics)) |
| 4 | GT2 idler pulley, 20 teeth (unchanged) |
| 2 | GT2 closed-loop timing belt, 2 mm pitch, 6 mm wide, 750 teeth (1500 mm) (unchanged) |
| 1 | 12 V DC brick for the motors (VM); check its label for voltage, current and polarity before connecting |
| 1 | 470 µF electrolytic capacitor, rated above 25 V, across the 12 V input supply (VM and GND, after the fuse and E-stop) |
| 1 | Fuse, about 3 A, in the 12 V + line (planned; confirm the rating for two motors) |
| 1 | E-stop switch, normally closed, in the 12 V + line after the fuse (planned) |
| 1 | 10 kΩ resistor (EN pull-up to 3.3 V) |
| 2 | 10 kΩ resistor (optional DIAG X and DIAG A pull-downs to GND) |
| 1 | 1 kΩ resistor (UART TX) |

There are no pots, buttons, switches or RC filters on the ESP32 build; the controls are on a web page, so a phone, tablet or laptop with Wi-Fi is needed to operate it.

The ESP32 rig uses the 30-tooth drive pulleys listed above; the shared [Mechanics](#mechanics) table still shows the 20-tooth pulley as built for the Arduino version.

### Pin map (chosen, not yet tested on the rig)

Strapping pins (0/2/5/12/15) and flash pins (6-11) are avoided.

| Signal | GPIO | Notes |
|--------|-----:|-------|
| STEP (both drivers) | 26 | Output |
| DIR (both drivers) | 27 | Output |
| EN (both drivers) | 25 | Output, active LOW. External 10 kΩ pull-up to 3.3 V so the drivers stay disabled during boot |
| TMC UART RX | 16 | Serial2 RX, connects to the joined PDN_UART line directly |
| TMC UART TX | 17 | Serial2 TX, connects to the joined PDN_UART line through a 1 kΩ resistor |
| DIAG X (optional) | 34 | Input only, no internal pull: external 10 kΩ pull-down to GND. From driver X's DIAG pin |
| DIAG A (optional) | 35 | Input only, no internal pull: external 10 kΩ pull-down to GND. From driver A's DIAG pin |

There are no control inputs: GPIO 18, 19, 21 and 22 (used by the buttons, switch and pots in the earlier design) are unused. The only inputs are the two optional DIAG fault pins on GPIO 34 and 35 (see [DIAG fault pins](#diag-fault-pins-optional)). Wi-Fi uses the ESP32's internal radio and no GPIO.

GPIO 16 and 17 are free on the WROOM-32; they are used for PSRAM on WROVER modules, so do not use a WROVER board.

### Wiring (chosen, not yet tested on the rig)

![ESP32 / TMC2209 wiring diagram](esp32/wiring-esp32.svg)

**One set of control lines for both drivers.** STEP, DIR and EN are each a single GPIO wired to the matching pin on BOTH TMC2209 modules. This replaces the CNC shield's A→X jumper: both motors get identical signals, and the second motor turns the opposite way because of how it is mounted, so no mirroring is needed in code. If that ever needs to change, set `INVERT_SECOND_MOTOR = true` in the sketch; it sets `GCONF.shaft` on driver address 1 over UART. The default is `false`.

**UART.** Both PDN_UART pins are joined on one line. ESP32 GPIO 16 (Serial2 RX) goes to that line directly, and GPIO 17 (Serial2 TX) goes to it through a 1 kΩ resistor. Driver addresses come from the MS1/MS2 pins:

| Driver | Address | MS1 | MS2 |
|--------|--------:|-----|-----|
| X | 0 | GND | GND |
| A | 1 | VIO | GND |

VIO is 3.3 V from the ESP32, VM is 12 V, and all grounds are common. Because `mstep_reg_select` is on, MS1/MS2 only select the address; microstepping comes from UART.

**Power** (same arrangement as the camera-boom driver). The 12 V brick's + goes through the fuse and the normally-closed E-stop (both planned) to VM on both drivers; its − goes to both drivers' GND and to the ESP32 GND (common ground). A single 470 µF electrolytic capacitor, rated above 25 V, sits across the 12 V input supply (VM and GND) after the fuse and E-stop (+ to VM, − to GND). The ESP32 DevKit is powered from USB, not from the brick, so the E-stop cuts the motor supply only.

**Motor coils.** On the camera boom's 17HS4401S, red + green are one coil and blue + black the other (about 2.5 Ω per coil, measured). Confirm on these motors with a multimeter, then connect each coil pair to one driver coil (A1/A2 or B1/B2; the names vary by module, so go by the silkscreen).

**Inputs.** There is nothing to wire for the controls; use the [web page](#web-interface-not-yet-tested-on-the-rig). The only optional input wiring is the two DIAG fault pins below.

#### DIAG fault pins (optional)

Each TMC2209 module's DIAG pin can go to its own ESP32 input so a driver error stops the run at once:

- Driver X DIAG to GPIO 34, driver A DIAG to GPIO 35.
- Fit a 10 kΩ pull-down from each of GPIO 34 and 35 to GND. These pins are input-only and have no internal pull resistor, so without it an unplugged module reads as a random level.
- Check that your modules bring DIAG out to a pin. Some do not.
- In the sketch, `FAULT_PINS_WIRED = true` (enabled now that both pins and pull-downs are fitted). Set it to `false` for a board without them, so nothing floating can stop a run.

The BTT and Fysetc module documentation describes DIAG as going high on a stall or a driver error, and as cleared by EN going high. The sketch does not set up stall detection, so in practice it is the driver error (overtemperature shutdown or short circuit). Whether other conditions, such as charge-pump undervoltage, also raise it has not been checked against the datasheet; the Drivers card flags show the cause after a stop.

While a run is active, `loop()` reads both pins on every pass. A pin that stays high for 1 ms (`FAULT_CONFIRM_US`) ends the run immediately: EN goes high, there is no ramp-down (a driver that has raised DIAG has already cut its outputs), and the planned position stop is abandoned, because the can position can no longer be trusted. DIAG is ignored for 50 ms (`FAULT_ARM_MS`) after the drivers are enabled. The reason is printed on Serial and shown on the page, and the next START goes through the usual fault-flag check, which refuses it once and clears the flags.

DIAG is not a detector for the 12 V being cut: what it does when VM disappears is unknown (see [Safety notes](#safety-notes)). DIAG does not detect a missing or disconnected motor either: that is neither a driver error nor a stall, and the open-load flags (`OLA` / `OLB`) are not a DIAG source and are only valid while moving, so a run with a motor unplugged looks normal to the firmware. The fault-pin stop has been tested on the rig.

### Driver settings (chosen, not yet tested on the rig)

Written to both drivers over UART (TMCStepper 0.7.3) at boot and checked again before each START. All are named constants at the top of the sketch.

| Setting | Value | Notes |
|---------|-------|-------|
| `R_SENSE` | 0.11 Ω | Common on TMC2209 modules; **must be checked** on the actual boards, as it sets the real motor current |
| Run current | 1000 mA RMS (about 1.41 A peak) | Matches the old DRV8825 Vref setting; motor is rated 1.7 A |
| Hold current | 50 % of run current | Drivers are disabled (EN high) between runs anyway |
| Microsteps | 8, interpolation on | Keeps 1600 steps/rev, so every v7 step constant stays valid (5533 steps per can rev standard, 4440 slim with the 30T pulleys; 8299 / 6660 with 20T) |
| `pdn_disable` / `mstep_reg_select` | on | PDN_UART pin is the UART line; microsteps come from the register |
| `I_scale_analog` | off | Current comes from the UART setting, not the VREF pot on the module |
| `toff` / `blank_time` | 4 / 24 | |
| Chopper mode | StealthChop up to `STEALTH_MAX_STEPS_PER_SEC` = 7200 steps/s, SpreadCycle above it | `en_spreadCycle` off, `pwm_autoscale` on, `TPWMTHRS` 52 (computed from the constant; the switch speed is approximate because the driver's clock is). StealthChop is quiet for filming, but at 12 V it hummed and then buzzed above about 7400 steps/s on the rig, belts on or off: it controls coil voltage, not current, and runs out of supply voltage there. SpreadCycle regulates the current, like the DRV8825. Set the constant to 0 for SpreadCycle at every speed, or to 9500 or more for StealthChop at every speed. Step counting and position alignment are unaffected |
| `INVERT_SECOND_MOTOR` | false | See Wiring |
| STEP pulse | 4 µs | The TMC2209 needs about 100 ns |

### Driver safety checks in the firmware

The drivers only answer over UART when VM (12 V) is on.

- At boot the sketch configures both drivers and reads back GCONF and CHOPCONF (and confirms the current register write was accepted via IFCNT).
- While either driver is not configured, EN stays high, **START is ignored**, and configuration is retried about once a second while idle.
- Before each START both drivers are checked again. A driver that has reset (`GSTAT.reset`) or lost its settings is reconfigured; if that fails, or a fault flag is set, the run is refused.
- Problems are reported on Serial (115200 baud), **only while idle**. Nothing is printed and there is no UART traffic during ramp-up, cruise or ramp-down.
- A START from the web page goes through the same check; if it fails, the page shows the reason and no run starts.
- While idle, both drivers' registers are read about once a second, and once straight after each run (never during a run). A driver that stops answering, or that has reset since it was configured (12 V removed and restored, for example by the E-stop), is marked not ready and reconfigured by the once-a-second retry, so the page shows it at once instead of at the next START.
- With the optional [DIAG fault pins](#diag-fault-pins-optional) wired, a driver error during a run stops it immediately.
- Bluetooth is switched off at boot. Wi-Fi runs on core 0 (next section).

### Web interface (not yet tested on the rig)

One self-contained page (HTML, CSS and JavaScript stored in the firmware; no internet, CDN or extra libraries needed), designed for a phone with large touch targets. It polls `/status` about every 300 ms.

| Control | Behaviour |
|---------|-----------|
| SPEED slider, 1000–7000 steps/s | Adjustable during a run (sent at most every 100 ms while dragging, and on release); goes through the v7 filter and rate limiter. Shows the can RPM for the selected can (30T pulleys, 1600 steps/rev: about 10.8 RPM per 1000 steps/s standard, 13.5 slim; same maths as [Arduino motion figures](#arduino-motion-figures), computed from the steps-per-can-rev values the sketch reports); "n/a" in time-based mode |
| RUNTIME slider, 3–10 s | Applies to the next run |
| CAN SIZE: Standard 400 ml / Slim 250 ml / Time-based | Applies to the next run |
| Direction: Forward / Reverse | For the next run; can only be changed while idle |
| START | Only when idle and the drivers are ready; otherwise an error message is returned and shown |
| STOP | Cancels a run gracefully (ramps down from the current speed), also during the reverse pause |
| REVERSE NOW | Only while running; same as REVERSE during a run on the Arduino build, except that it is refused while a STOP ramp-down is in progress (`stopping` in `/status`, HTTP 409 "stopping: wait until idle"). v7 would resume the cancelled run, and the resumed run would no longer be position-aligned. The firmware drops the request itself, so a stale page cannot trigger it. REVERSE NOW during the normal planned ramp-down at the end of a run is unchanged from v7 |

**Drivers card.** For each driver: status, when the registers were last read (and whether that was straight after a run), temperature (below 120 °C, or the highest of the 120 / 143 / 150 / 157 °C flags; pre-warning and overtemperature), faults (coil shorts to GND or VM, driver error, charge-pump undervoltage, reset since setup), the EN pin level (should read high, disabled, while idle: this confirms the pull-up), the address read from MS1/MS2 (flagged if it is not 0 for X and 1 for A), DIAG and DIR pin levels, the learned StealthChop tuning (`PWM_OFS_AUTO`, `PWM_GRAD_AUTO`) and the chip version (0x21). Open-load flags are not shown: they are only meaningful while moving in SpreadCycle. `/status` carries the same data as `regs_x` and `regs_a`.

Each button is disabled whenever it cannot act. The page also shows the run state, direction, can rotations done / planned, current rate, driver status for X and A, the DIAG fault pins (not wired, none, or which driver stopped the last run), a bench row with the raw GPIO 34 / 35 levels (now, and whether each has been seen high since boot, latched on idle passes so a brief touch of 3.3 V shows), the Wi-Fi mode and IP, and a timing diagnostic for the last run: the largest gap between consecutive `loop()` passes (in µs) and the peak commanded rate. Use it on the bench to check that Wi-Fi traffic does not disturb the stepping (see [Still to decide or check](#still-to-decide-or-check)).

Endpoints (values are validated and clamped on the server; replies are JSON with `ok` or `error`): `GET /`, `GET /status`, `POST /settings` (`speed` in steps/s, `runtime` in ms, `can` = `standard`/`slim`/`time`, `dir` = `fwd`/`rev`, any subset), `POST /start`, `POST /stop`, `POST /reverse`. **Every POST must carry the header `X-CanRoller: 1`**, otherwise it gets `403 {"ok":false,"error":"missing X-CanRoller header"}`; `GET /` and `GET /status` do not need it. The page adds it itself. A custom header forces any cross-origin browser request to do a CORS preflight, which the sketch never answers (it sends no `Access-Control-Allow-*` headers), so another web site cannot start the rig from a visitor's browser. It is not authentication: anyone on the Wi-Fi who sends the header can control the rig. Example:

```
curl -X POST -H 'X-CanRoller: 1' http://canroller.local/start
curl -X POST -H 'X-CanRoller: 1' -d 'speed=3000&can=slim' http://canroller.local/settings
```

Several browsers can be connected; the last command wins. If the browser disconnects mid-run, the run continues to its normal planned stop.

**Core split.** `loop()` runs on core 1 and does all the stepping; it is the only code that touches the motion variables, the TMC2209 drivers (Serial2) and the EN/STEP/DIR pins. Wi-Fi, mDNS and the web server run in a FreeRTOS task pinned to core 0. The web side sets the setpoints and one-shot START / STOP / REVERSE flags behind a spinlock; `loop()` reads and clears them at the places where v7 read the buttons. `loop()` publishes a small status snapshot (at most every 100 ms) for the web side to read. Settings are written to flash (Preferences) only while idle, 2 s after the last change, never during a run or the reverse pause, because a flash write stalls the cache on both cores.

### Network and wifi_secrets.h (not yet tested on the rig)

- **Default:** a SoftAP named `CanRoller` (WPA2). Join it with a phone, then open `http://canroller.local` or `http://192.168.4.1` (the IP is also printed on Serial at boot).
- **Optional credentials:** copy `esp32/can-roller-esp32/wifi_secrets.example.h` to `wifi_secrets.h` (same folder) and edit it. Every line in the example file is commented out, so copying it unedited changes nothing: the SoftAP keeps the placeholder password (with the Serial warning) and no home network is tried. Uncomment and edit the lines you need. The file is detected at build time, is listed in `.gitignore`, and must never be committed. It may define `WIFI_AP_PASSWORD` (SoftAP password, 8–63 characters) and/or `WIFI_STA_SSID` and `WIFI_STA_PASSWORD` (home Wi-Fi).
- **Station mode:** if station credentials are present, the ESP32 tries to join the home network for 10 s at boot, then falls back to the SoftAP.
- **No AP password defined:** the sketch uses a public placeholder password and prints a warning on Serial at boot. The same warning is printed if `WIFI_AP_PASSWORD` still has the example text (`change-me-please`). Set your own in `wifi_secrets.h` before using it anywhere other than on the bench.
- mDNS name: `canroller.local` (may not resolve on some Android phones; use the IP then).

### Firmware update over Wi-Fi (not yet tested on the rig)

New firmware can be uploaded from a browser with [ElegantOTA](https://github.com/ayushsharma82/ElegantOTA) 4.0.0 (synchronous `WebServer`, no AsyncWebServer). The default partition scheme has two 1.25 MB app slots (1,310,720 bytes each), so the sketch (about 78 % of a slot with OTA) fits with room to spare.

- **The first flash is still over USB** (see [Build and flash](#build-and-flash)). OTA only replaces a firmware that is already running.
- **Credentials.** Define `OTA_USERNAME` and `OTA_PASSWORD` (at least 8 characters) in `wifi_secrets.h`; the example file has them commented out. They come from that file only. If either is missing, or the password still has the example text, OTA is disabled entirely: no routes are registered, and Serial says so at boot. OTA also needs your own `WIFI_AP_PASSWORD`: the build fails if the OTA credentials are set while the SoftAP password is missing or still the example text, because the board falls back to the SoftAP whenever the home network cannot be joined and the OTA login crosses the Wi-Fi unencrypted. The page shows a small "Firmware update" link only when OTA is enabled.
- **Update.** Join the `CanRoller` Wi-Fi (or your home network) and open `http://canroller.local/update` (or the IP), log in with the OTA username and password, and choose the `.bin` file. Export it with `arduino-cli compile --fqbn esp32:esp32:esp32 --output-dir build esp32/can-roller-esp32`, then upload `build/can-roller-esp32.ino.bin` (not the `bootloader`, `partitions` or `merged` files).
- **Refused while running.** The `/update` page, the start of an update and the upload are refused with HTTP 409 unless the rig is idle and no START was requested in the last 1.5 s. While an update is in progress `/start` returns 409 "firmware update in progress", the firmware drops START requests, the drivers stay disabled, and no settings are written to flash. A stalled upload is aborted after 20 s so the rig is not locked out.
- **After a successful update** the board reboots by itself (about 2 s later) and the saved settings (speed, runtime, can size, direction) are kept: they live in a separate flash area that the update does not touch. A failed or aborted update leaves the old firmware running.
- **Security.** The OTA routes use HTTP Basic authentication over plain HTTP, which is **not encrypted**: the password can be read by anyone who can see the Wi-Fi traffic. Use OTA only on the SoftAP (with a real AP password) or on a trusted network. The `X-CanRoller` header rule applies to the rig's own POST endpoints only, not to ElegantOTA's routes. ElegantOTA does not stop an upload whose login fails, so the firmware only accepts an upload from the client (IP address) that logged in at the start of the update. ElegantOTA also offers a filesystem mode that this firmware does not use.

### Safety notes

- **EN needs the external 10 kΩ pull-up to 3.3 V**, so the drivers stay disabled while the ESP32 boots and its pins float.
- **Never connect or disconnect a motor while VM is on.** It can destroy the driver.
- **Common GND** between the ESP32, both drivers and the 12 V supply.
- **470 µF across the 12 V input supply (VM and GND)**, after the fuse and E-stop, observing polarity (+ to VM, − to GND) to absorb supply spikes.
- **12 V and USB can come on in either order:** the firmware retries the driver setup every second while idle.
- **E-stop during a run** (planned switch): the firmware does not notice the 12 V dropping out, and the drivers restart with default settings when it comes back. Press STOP and wait for idle before releasing the E-stop; the check before the next START reconfigures both drivers.
- **DIAG fault pins do not replace the E-stop.** They only see a fault the driver reports itself, and only if wired and enabled. Keep the physical E-stop.
- Check `R_SENSE` against the boards before trusting the motor current setting.

### Build and flash

The core `esp32:esp32` (3.3.12 used) and the library TMCStepper 0.7.3 are required. Wi-Fi, WebServer, ESPmDNS, Preferences and Update are part of the core. **ElegantOTA 4.0.0** is the only other library and is needed only when `wifi_secrets.h` defines `OTA_USERNAME` and `OTA_PASSWORD` (otherwise it is not compiled in); install it with `arduino-cli lib install ElegantOTA@4.0.0`. No ESPAsyncWebServer or ArduinoJson.

```
arduino-cli core install esp32:esp32       # needs https://espressif.github.io/arduino-esp32/package_esp32_index.json in board_manager.additional_urls
arduino-cli lib install TMCStepper@0.7.3
cp esp32/can-roller-esp32/wifi_secrets.example.h esp32/can-roller-esp32/wifi_secrets.h   # optional; edit it (see Network above)
arduino-cli compile --fqbn esp32:esp32:esp32 --warnings all esp32/can-roller-esp32
arduino-cli board list                     # find the serial port
arduino-cli upload -p <port> --fqbn esp32:esp32:esp32 esp32/can-roller-esp32
arduino-cli monitor -p <port> -c baudrate=115200
```

The sketch folder name must match the sketch name (`can-roller-esp32`). On some dev kits you must hold the BOOT button while the upload starts. The sketch builds with or without `wifi_secrets.h`. Last compile (app slot 1,310,720 bytes): 994,492 bytes (75 %) without `wifi_secrets.h`; 1,023,272 bytes (78 %) with an AP password and the two OTA macros; 1,023,736 bytes (78 %) with the station macros as well. RAM globals: 50,428 bytes without OTA, 50,948 bytes with it.

### First power-up checklist (not yet done)

1. With VM **off**: power the ESP32 over USB and check Serial reports the drivers as not responding and START does nothing (the page shows "drivers not ready").
2. Power off, then connect motors, then turn VM on: Serial should report both drivers OK.
3. Confirm `R_SENSE` on the boards and the actual motor current.
4. Connect to the `CanRoller` Wi-Fi (or the home network if `wifi_secrets.h` has station credentials) and open `http://canroller.local` or the IP shown on Serial. Check that the page loads with no internet, shows both drivers OK, and enables START.
5. Run once at low SPEED from the page: check that the direction is correct and that the two motors drive the belts the same way (the second one is mirrored by its mounting).
6. Check STOP, REVERSE NOW and the direction setting (including during a run, and that Direction is disabled while running), and that the settings are still there after a power cycle.
7. Check the stops land on a whole can rotation (standard, slim) and that the time-based option still works.
8. Try fast ramps and the slim can; if the motors skip steps, set `STEALTH_MAX_STEPS_PER_SEC = 0` (SpreadCycle at every speed).
9. Check the timing diagnostic with the page open on a phone during runs (see "Still to decide or check").
10. With OTA credentials set: open `/update`, log in, and upload a build; check that the board reboots, the settings are kept, and that the page and `/update` are refused while a run is going (and that a run cannot be started during an update).
11. DIAG fault pins (wired with the 10 kΩ pull-downs, `FAULT_PINS_WIRED = true`): check the page shows "none"; start a run and briefly connect one DIAG pin to 3.3 V through 1 kΩ; the run should stop at once and the page should name that driver. Repeat for the other driver, then check that normal runs still finish and align.

The nominal "forward" is DIR = HIGH, as in v7. If the rack runs backwards compared with the Arduino build, swap one coil pair on both motor connectors (or if only one motor runs the wrong way, set `INVERT_SECOND_MOTOR = true`).

### Still to decide or check

| Item | Status |
|------|--------|
| `R_SENSE` value of the actual driver boards | To check |
| Driver address wiring (MS1/MS2) | To check on the rig |
| Direction on first power-up (both motors) | To check |
| Hybrid chopper: tried at 6000 steps/s on the rig; the change in noise level at the switch-over is audible but tolerable, so the switch was raised to 7200 steps/s to keep more of the range in StealthChop. Checked at 7200 on the rig: no hum just below the switch (StealthChop alone began to hum at about 7400 steps/s, and the switch speed is only accurate to a few percent) | Passed |
| Timing diagnostic: with a phone polling the page, run at 7000 steps/s (slim can too) and read the last-run largest loop gap and peak rate on the page. A gap that is large compared with the step period (143 µs at 7000 steps/s) means Wi-Fi is disturbing the stepping. Passed on the rig | Passed |
| Page works on the phones in use; `canroller.local` resolves (otherwise use the IP) | To check |
| Station-mode join and fallback to the SoftAP after 10 s | To check |
| Settings survive a power cycle and no flash write happens during a run | To check |
| OTA: update works end to end from a phone and a laptop; refused while running; stalled upload aborts after 20 s; no disturbance of a run when the page is merely open | To check |
| OTA: `canroller.local/update` login prompt works with the OTA credentials; disabled when they are missing | To check |
| Full parts list (enclosure, connectors, supply rating) | TBD |
| Fuse rating for two motors at 1.0 A RMS each (the camera boom uses about 3 A for one) | To check |
| Firmware: detect a 12 V dropout (E-stop) during a run and stop the run | To decide |
| DIAG fault pins: pins are wired with pull-downs and `FAULT_PINS_WIRED = true`; checklist test passed on the rig (the run stops at once and the page names the driver). Which other conditions raise DIAG has not been checked | Passed |

## Repository contents

| Path | Platform | Description |
|------|----------|-------------|
| `can-roller-v7.ino` | Arduino (legacy, frozen) | Final Arduino Uno firmware; matches tag `uno-v7-final` |
| `can-roller-v1.ino` … `v6.ino` | Arduino (legacy, frozen) | Earlier Arduino firmware versions, historical snapshots |
| `esp32/can-roller-esp32/can-roller-esp32.ino` | ESP32 / TMC2209 (in development) | ESP32 / TMC2209 port of v7, controlled from a web page; compiles, not yet tested on the rig |
| `esp32/can-roller-esp32/wifi_secrets.example.h` | ESP32 | Template for the optional, git-ignored `wifi_secrets.h` (Wi-Fi credentials; all lines commented out) |
| `esp32/wiring-esp32.svg` | ESP32 / TMC2209 | Wiring diagram: ESP32, both TMC2209 drivers, motors and 12 V supply |
| `.gitignore` | Shared | Ignores `wifi_secrets.h` and `.DS_Store` |
| `can roller base.dxf` | Shared | Base plate drawing |
| `3d_printed_parts/` | Shared | `.skp` (SketchUp) and `.stl` files: chassis halves (53 mm and 66 mm cans), end wheel, anchor plate and guide, belt guide |
| `pot-filter.png` | Arduino only (legacy) | Pot RC filter schematic; the ESP32 build has no pots |

## License

MIT. See [`LICENSE`](LICENSE).
