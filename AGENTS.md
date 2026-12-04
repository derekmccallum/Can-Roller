# Can-Roller

Device to roll up to 12 drink cans in unison for filming. It is moving from an Arduino Uno platform (legacy, frozen) to an ESP32 + TMC2209 platform (current, in development).

## Active work

**The active work is the ESP32 / TMC2209 port.** Its firmware location and build system are **TBD**; none exists yet. Do not assume a folder, framework or library for it. The port must match the behaviour described under [Reference behaviour (both platforms)](#reference-behaviour-both-platforms).

**`can-roller-v1.ino` … `can-roller-v7.ino` are frozen legacy Arduino firmware and must not be edited.** The last Arduino build is the annotated tag `uno-v7-final` (`can-roller-v7.ino`). Do not start a new Arduino version by copying v7. `can-roller-v7.ino` is the reference to read when checking behaviour, not a file to change.

## Build / flash

### Arduino (legacy, frozen)

No build system (no PlatformIO, Makefile, or CI). Open `.ino` files directly in **Arduino IDE** or flash via `arduino-cli`. Sketch uses only the standard `Arduino.h` library — no external dependencies. To check that the legacy sketch still compiles: `arduino-cli compile --fqbn arduino:avr:uno`.

### ESP32 (TBD)

Build system, toolchain, libraries and flash procedure are TBD.

## Hardware

### Arduino Uno / CNC Shield / DRV8825 (legacy, frozen)

| Component | Detail |
|---|---|
| Board | Elegoo Uno R3 |
| Shield | CNC Shield v3 |
| Drivers | 2× DRV8825, Vref = 0.7V (→ ~1.4A per phase via Vref / (5 × 0.1Ω); verify sense resistor value on the boards), 1/8 microstepping (MS1=ON, MS2=ON, MS3=OFF → 1600 steps/rev) |
| Motors | 2× NEMA 17 (HANPOSE 17HS4401-S, 1.7A rated) |
| Slave link | Jumper A→X on CNC shield (A_STEP/A_DIR electrically tied to X_STEP/X_DIR; code drives X only) |
| Inputs | START (A0, INPUT_PULLUP), REVERSE (A1, INPUT_PULLUP), SPEED pot (A2), RUNTIME pot (A3), CAN SIZE 3-position switch (A4/A5, INPUT_PULLUP) |

### ESP32 / TMC2209 (current, in development)

All TBD: board, pin map, TMC2209 UART wiring and addresses, motor current, microstep setting, step-generation method, 3.3 V input / pot considerations. Do not invent values; ask or leave a TBD. See the TBD list in `README.md`.

The steps-per-can-rotation figures and step-rate figures below (for example 1000–9500 steps/s, 4850 steps) are v7 values at 1/8 microstepping (1600 steps/rev). The ESP32 microstep setting is TBD, so a port must recompute any step-based constant from its own steps per motor rev rather than copying v7's numbers.

## Legacy v7 firmware design (Arduino only)

These patterns describe `can-roller-v7.ino`. An ESP32 implementation may use different mechanisms provided the behaviour under [Reference behaviour](#reference-behaviour-both-platforms) is kept.

- **State machine**: `IDLE → RAMP_UP → CRUISE → RAMP_DOWN` (RunState enum in `can-roller-v7.ino`)
- **DDS stepping**: Phase-accumulator in `loop()` for smooth, low-jitter pulses; emitted pulses are counted for position-aligned planned stops
- **Button debouncing**: `DebouncedButton` struct with 30ms debounce window; buttons are active-low (INPUT_PULLUP, pressed = LOW)
- **Speed filtering**: 8-sample moving average + rate limiter (3000 steps/s² max change)
- **Ramp profile**: 500ms ramp up / 500ms ramp down (`RAMP_MS`; 1000ms via `RAMP_MS_SLIM` for the slim can); v6+ rounds planned motion up to a whole number of selected-can rotations

## Reference behaviour (both platforms)

The v6/v7 behaviour below, and the v7 changes after it, are the behavioural spec the ESP32 port must match. Pin names (A0–A5, `X_STEP`, `X_DIR`) and code identifiers refer to `can-roller-v7.ino`.

The control ranges and profile in v7 are also part of the spec, expressed in v7 units: SPEED pot 1000–9500 steps/s, RUNTIME pot 3–10 s (latched at START), ramps of 500 ms (1000 ms for the slim can), SPEED filtering (8-sample moving average, 3000 steps/s² limit), 130 ms reverse pause. Step-based values must be recomputed for the ESP32 microstep setting so belt speed and can rotation stay the same. Mechanisms such as DDS stepping and the debounce window are not required.

### v6/v7 behavior

Pressing REVERSE during a run: ramp down, toggle direction, wait 130ms (`REVERSE_RESTART_DELAY_MS`), then ramp back up while preserving the original START position reference. The resumed run continues until the minimum planned motion has completed and the signed can position is back on a whole-rotation boundary relative to the original label position. REVERSE while idle toggles direction for next run only.

Arduino only: code drives only `X_STEP` and `X_DIR`. The CNC shield jumper carries those signals to A, so `A_STEP` and `A_DIR` are left unconfigured.

Planned runs use the A4/A5 can-size switch (Arduino pins) to select the stop mode:

- Centre/open: 400 ml standard can, 66.04 mm diameter
- A4 closed to GND: 250 ml slim can, 53 mm diameter
- A5 closed to GND: time-based stop, no rotation alignment (v5 behaviour). `CAN_DIAMETER_OPTION_3_UM` in the sketch is an unused leftover constant.

Manual START cancellation still stops gracefully rather than forcing a position-aligned stop.

### v7 changes (over v6)

- **Cruise gate** (`commandedRate()`): the check that starts the planned ramp-down is gated by `stepsThisRun + MAX_RAMP_STEPS >= targetRunSteps`. `MAX_RAMP_STEPS` is the longest possible ramp distance (9500 steps/s, `RAMP_MS_SLIM`; 4850 steps). v6 used a fixed 3000, smaller than the slim-can ramp-down distance above about 5800 steps/s, so the end-of-`loop()` check could stop the motor at speed. The gate must never be smaller than the ramp-down distance.
- **Reverse resume** (`ensureRampRoomAfterReverse()`, called from `resumeRunAfterReverse()`): adds whole `selectedStepsPerCanRev` to `targetRunSteps` until `remainingAlignedStopSteps()` covers a ramp up at the current speed plus a ramp down at maximum SPEED. Alignment is unchanged because only whole rotations are added. Skipped in A5 mode.
- `rampStepEstimate()` uses 32-bit arithmetic (identical results, cheaper on AVR) because it now runs on every `loop()` pass during the last `MAX_RAMP_STEPS` of a planned run.
- **Pot raised just before the ramp-down** (in `commandedRate()`, after `beginRampDownFromCurrent()`): the cruise rate rises in steps every 100 ms (up to 300 steps/s), so the ramp-down could need up to about 75 (standard) / 150 (slim) steps more than were left. `rampDownStartRate` is now capped to the highest rate whose `rampStepEstimate()` fits the remaining aligned distance (inverse of that formula), a step down of at most 300 steps/s. Without it the stop came at up to about 1600 steps/s.

Host-side simulation of the actual sketch (9750 planned runs, both can sizes, full SPEED and RUNTIME ranges, single/double REVERSE, pot jumps, random fuzz): the stop rate at every planned stop is at most about 530 steps/s in v7 (v6: up to about 9400), every stop is whole-rotation aligned, none hang. The remaining 400-530 steps/s stops are the standard can ending a few steps before its ramp finishes (also present in v6). A reverse late in a run adds whole rotations: after a single reverse about 7% (standard) / 32% (slim) of runs gain more than half a rotation, worst case about 1 / 3 rotations.

Any change to ramp, gate or reverse logic (on either platform) should be checked with a host-side simulation of the state machine (both can sizes, full SPEED and RUNTIME ranges, REVERSE at many points). The `arduino-cli compile --fqbn arduino:avr:uno` check applies only to the legacy Arduino sketch, which is frozen; the ESP32 build check is TBD.

## Documentation

`README.md` is split into shared (platform-independent) material, the legacy Arduino Uno / CNC Shield / DRV8825 build (wiring, pulley speed calculations, DRV8825 current setting, potentiometer RC filter design) and the ESP32 / TMC2209 section (placeholders). The schematic image `pot-filter.png` shows the Arduino build's RC low-pass filter circuit.

## License

MIT (see `LICENSE`).
