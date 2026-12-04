# Can-Roller

A motorised belt-driven rack that rolls up to 12 drink cans in unison, so they can be filmed turning through a full revolution. Stepper motors drive the belts, and planned runs stop only when the can label is back at the face it started on.

> **Platform status**
>
> - **Current direction: ESP32 + TMC2209.** No firmware exists yet. See [ESP32 / TMC2209 (in development)](#esp32--tmc2209-in-development).
> - **Legacy: Arduino Uno + CNC Shield v3 + DRV8825.** This platform is frozen at the tag [`uno-v7-final`](https://github.com/derekmccallum/Can-Roller/tree/uno-v7-final), whose firmware is [`can-roller-v7.ino`](can-roller-v7.ino). Earlier versions (v1–v6) are kept as historical snapshots. See [Arduino Uno / CNC Shield / DRV8825 (legacy)](#arduino-uno--cnc-shield--drv8825-legacy).
>
> The ESP32 version is intended to keep v7's behaviour. The shared sections below describe that behaviour in terms of controls, not pins.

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
- [Repository contents](#repository-contents)
- [License](#license)

## Shared: both platforms

Everything in this part is independent of the electronics. The behaviour described is the v7 behaviour, which the ESP32 version is meant to match. Figures given in steps or steps/s are v7 values, which assume the Arduino build's 1/8 microstepping (1600 steps/rev); see [Arduino motion figures](#arduino-motion-figures).

### Mechanics

The rack uses two closed-loop GT2 timing belts (2 mm pitch, 6 mm wide) with 20-tooth GT2 pulleys. Belt travel turns the cans (see [Can sizes and motion maths](#can-sizes-and-motion-maths)).

| Qty | Part |
|----:|------|
| 2 | Machifit GT2 timing pulley, 20 teeth, 5 mm bore, 6 mm belt |
| 4 | GT2 idler pulley, 20 teeth |
| 2 | GT2 closed-loop timing belt, 2 mm pitch, 6 mm wide, 750 teeth (1500 mm) |

The base plate (`can roller base.dxf`) and 3D-printed parts (`3d_printed_parts/`) are included in this repo.

The stepper motors, drivers and controller are platform-specific. For the legacy build see the [Parts list](#parts-list); for the ESP32 build they are TBD.

### Can sizes and motion maths

Cans roll without slipping and are constrained from translating, so can rotation is belt travel divided by can circumference.

| Can size | Diameter | Circumference | Motor revs per can rev (20T pulley) |
|----------|---------:|--------------:|------------------------------------:|
| 400 ml standard | 66.04 mm | 207.5 mm | 5.187 |
| 250 ml slim | 53 mm | 166.5 mm | 4.163 |

```
belt travel per motor rev = 2 mm × pulley teeth       = 40 mm (20T) / 48 mm (24T)
can circumference         = π × diameter              = 207.5 mm (66.04 mm) / 166.5 mm (53 mm)
motor revs per can rev    = can circumference / belt travel per motor rev
steps per can rev         = motor revs per can rev × steps per motor rev
```

Position-aligned stops depend on steps per can rev, so the steps per motor rev (motor full steps × microstepping) must match the real driver setting. If you fit 24T pulleys, belt travel per motor rev changes and so does steps per can rev; the v7 sketch has a `PULLEY_TEETH` constant for this.

For the Arduino build (1/8 microstepping, 1600 steps per motor rev, 20T pulleys) this gives 8299 steps per can rev (standard) and 6660 (slim). The ESP32 build's steps per motor rev is TBD, so no step figure for it is given here.

### Controls

Behaviour is the same on both platforms. Pin numbers for the Arduino build are in [Pin assignments](#pin-assignments).

| Control | Function |
|---------|----------|
| START button | **Idle:** start a run. **Running:** cancel; ramps down smoothly from the current speed and stops (not position-aligned). |
| REVERSE button | **Idle:** toggle direction for the next run. **Running:** ramp down, flip direction, pause 130 ms, ramp back up, then finish the run on a whole-rotation boundary relative to the original START position. |
| SPEED pot | Cruise step rate, 1000–9500 steps/s in v7. Read continuously during a run (filtered, so it can be adjusted mid-run). |
| RUNTIME pot | Minimum run time, 3–10 s. Read once when START is pressed. |
| CAN SIZE switch | 3-position, centre-off. Centre: 400 ml standard can (66.04 mm), position-aligned stop. Slim position: 250 ml slim can (53 mm), position-aligned stop. Third position: time-based stop, no alignment (the v5 behaviour). |

SPEED changes are filtered with an 8-sample moving average and a rate limiter (max 3000 steps/s² change), so the response stays smooth.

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

These figures depend on the Arduino build's 1/8 microstepping, and do not apply to the ESP32 build unless its settings match. The general formulas are in [Can sizes and motion maths](#can-sizes-and-motion-maths).

```
steps per motor rev  = 200 × 8                    = 1600
belt travel per rev  = 2 mm × pulley teeth        = 40 mm (20T) / 48 mm (24T)
motor rev/s          = step rate / 1600
belt speed (mm/s)    = motor rev/s × belt travel per rev
can circumference    = π × diameter               = 207.5 mm (66.04 mm) / 166.5 mm (53 mm)
can rev/s            = belt speed / can circumference
```

The sketch uses `PULLEY_TEETH = 20`. If you fit 24T pulleys, update that constant, as the position-aligned stop depends on it.

Resulting can speeds across the SPEED range:

| Pulley | Can | 1000 steps/s | 9500 steps/s |
|--------|-----|--------------|--------------|
| 20T | 66.04 mm standard | 7.2 RPM (8.30 s/rev) | 68.7 RPM (0.87 s/rev) |
| 20T | 53 mm slim | 9.0 RPM (6.66 s/rev) | 85.6 RPM (0.70 s/rev) |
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

**Current direction.** No firmware exists yet. The ESP32 version should keep v7's behaviour: the controls, ramp profiles, position-aligned stops on whole can rotations, reverse-resume from the original START reference, the time-based mode, and the v7 abrupt-stop fixes (see the [shared sections](#shared-both-platforms)).

**Why this platform.** An ESP32 paired with TMC2209 stepper drivers is a better fit than the Arduino Uno / CNC Shield / DRV8825 combination. The TMC2209 offers much quieter operation (StealthChop), UART-configurable current and microstepping (no Vref trimmer or MS jumpers), and interpolation to 256 microsteps, while the ESP32 brings a faster CPU, hardware timers/RMT for jitter-free step generation, and built-in Wi-Fi/Bluetooth.

Still to be decided or documented (nothing below is settled):

| Item | Status |
|------|--------|
| Board (ESP32 model/variant) | TBD |
| Pin map (step, dir, enable, buttons, pots, CAN SIZE switch) | TBD |
| TMC2209 UART wiring and driver addresses | TBD |
| Motor current (mA) | TBD |
| Microstep setting (and therefore steps per motor rev and steps per can rev) | TBD |
| Step-generation method | TBD |
| 3.3 V input / pot considerations (levels, ADC, filtering) | TBD |
| Parts list (motors, supply, other electronics) | TBD |
| Build / flash instructions | TBD |
| Firmware location in the repo | TBD (see [Repository contents](#repository-contents)) |

## Repository contents

| Path | Platform | Description |
|------|----------|-------------|
| `can-roller-v7.ino` | Arduino (legacy, frozen) | Final Arduino Uno firmware; matches tag `uno-v7-final` |
| `can-roller-v1.ino` … `v6.ino` | Arduino (legacy, frozen) | Earlier Arduino firmware versions, historical snapshots |
| ESP32 firmware (location TBD) | ESP32 / TMC2209 | Planned; not yet in the repo |
| `can roller base.dxf` | Shared | Base plate drawing |
| `3d_printed_parts/` | Shared | `.skp` (SketchUp) and `.stl` files: chassis halves (53 mm and 66 mm cans), end wheel, anchor plate and guide, belt guide |
| `pot-filter.png` | Arduino (legacy) | Pot filter schematic |

## License

MIT. See [`LICENSE`](LICENSE).
