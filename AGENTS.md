# Can-Roller

Arduino-driven device to roll up to 12 drink cans in unison for filming.

## Active file

Edit **`can-roller-v7.ino`** — that is the current, actively developed version. Earlier versions (v1–v6) are historical snapshots in the same repo; to start a new version, copy the current file and edit only the copy.

## Build / flash

No build system (no PlatformIO, Makefile, or CI). Open `.ino` files directly in **Arduino IDE** or flash via `arduino-cli`. Sketch uses only the standard `Arduino.h` library — no external dependencies.

## Hardware

| Component | Detail |
|---|---|
| Board | Elegoo Uno R3 |
| Shield | CNC Shield v3 |
| Drivers | 2× DRV8825, Vref = 0.7V (→ ~1.4A per phase via Vref / (5 × 0.1Ω); verify sense resistor value on the boards), 1/8 microstepping (MS1=ON, MS2=ON, MS3=OFF → 1600 steps/rev) |
| Motors | 2× NEMA 17 (HANPOSE 17HS4401-S, 1.7A rated) |
| Slave link | Jumper A→X on CNC shield (A_STEP/A_DIR electrically tied to X_STEP/X_DIR; code drives X only) |
| Inputs | START (A0, INPUT_PULLUP), REVERSE (A1, INPUT_PULLUP), SPEED pot (A2), RUNTIME pot (A3), CAN SIZE 3-position switch (A4/A5, INPUT_PULLUP) |

## Key design patterns

- **State machine**: `IDLE → RAMP_UP → CRUISE → RAMP_DOWN` (RunState enum in `can-roller-v7.ino`)
- **DDS stepping**: Phase-accumulator in `loop()` for smooth, low-jitter pulses; emitted pulses are counted for position-aligned planned stops
- **Button debouncing**: `DebouncedButton` struct with 30ms debounce window; buttons are active-low (INPUT_PULLUP, pressed = LOW)
- **Speed filtering**: 8-sample moving average + rate limiter (3000 steps/s² max change)
- **Ramp profile**: 500ms ramp up / 500ms ramp down (`RAMP_MS`; 1000ms via `RAMP_MS_SLIM` for the slim can); v6+ rounds planned motion up to a whole number of selected-can rotations

## v6/v7 behavior

Pressing REVERSE during a run: ramp down, toggle direction, wait 130ms (`REVERSE_RESTART_DELAY_MS`), then ramp back up while preserving the original START position reference. The resumed run continues until the minimum planned motion has completed and the signed can position is back on a whole-rotation boundary relative to the original label position. REVERSE while idle toggles direction for next run only.

Code drives only `X_STEP` and `X_DIR`. The CNC shield jumper carries those signals to A, so `A_STEP` and `A_DIR` are left unconfigured.

Planned runs use the A4/A5 can-size switch to select the stop mode:

- Centre/open: 400 ml standard can, 66.04 mm diameter
- A4 closed to GND: 250 ml slim can, 53 mm diameter
- A5 closed to GND: time-based stop, no rotation alignment (v5 behaviour). `CAN_DIAMETER_OPTION_3_UM` in the sketch is an unused leftover constant.

Manual START cancellation still stops gracefully rather than forcing a position-aligned stop.

## v7 changes (over v6)

- **Cruise gate** (`commandedRate()`): the check that starts the planned ramp-down is gated by `stepsThisRun + MAX_RAMP_STEPS >= targetRunSteps`. `MAX_RAMP_STEPS` is the longest possible ramp distance (9500 steps/s, `RAMP_MS_SLIM`; 4850 steps). v6 used a fixed 3000, smaller than the slim-can ramp-down distance above about 5800 steps/s, so the end-of-`loop()` check could stop the motor at speed. The gate must never be smaller than the ramp-down distance.
- **Reverse resume** (`ensureRampRoomAfterReverse()`, called from `resumeRunAfterReverse()`): adds whole `selectedStepsPerCanRev` to `targetRunSteps` until `remainingAlignedStopSteps()` covers a ramp up at the current speed plus a ramp down at maximum SPEED. Alignment is unchanged because only whole rotations are added. Skipped in A5 mode.
- `rampStepEstimate()` uses 32-bit arithmetic (identical results, cheaper on AVR) because it now runs on every `loop()` pass during the last `MAX_RAMP_STEPS` of a planned run.
- **Pot raised just before the ramp-down** (in `commandedRate()`, after `beginRampDownFromCurrent()`): the cruise rate rises in steps every 100 ms (up to 300 steps/s), so the ramp-down could need up to about 75 (standard) / 150 (slim) steps more than were left. `rampDownStartRate` is now capped to the highest rate whose `rampStepEstimate()` fits the remaining aligned distance (inverse of that formula), a step down of at most 300 steps/s. Without it the stop came at up to about 1600 steps/s.

Host-side simulation of the actual sketch (9750 planned runs, both can sizes, full SPEED and RUNTIME ranges, single/double REVERSE, pot jumps, random fuzz): the stop rate at every planned stop is at most about 530 steps/s in v7 (v6: up to about 9400), every stop is whole-rotation aligned, none hang. The remaining 400-530 steps/s stops are the standard can ending a few steps before its ramp finishes (also present in v6). A reverse late in a run adds whole rotations: after a single reverse about 7% (standard) / 32% (slim) of runs gain more than half a rotation, worst case about 1 / 3 rotations.

Any change to ramp, gate or reverse logic should be checked with a host-side simulation of the state machine (both can sizes, full SPEED and RUNTIME ranges, REVERSE at many points) and compiled with `arduino-cli compile --fqbn arduino:avr:uno`.

## Documentation

`README.md` contains full hardware wiring, pulley speed calculations, DRV8825 current setting, and potentiometer RC filter design. The schematic image `pot-filter.png` shows the RC low-pass filter circuit.

## License

MIT (see `LICENSE`).
