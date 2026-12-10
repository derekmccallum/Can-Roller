# Can-Roller

Device to roll up to 12 drink cans in unison for filming. It is moving from an Arduino Uno platform (legacy, frozen) to an ESP32 + TMC2209 platform (current, in development).

## Active work

**The active work is the ESP32 / TMC2209 port, in `esp32/can-roller-esp32/can-roller-esp32.ino`** (single-file Arduino sketch; the folder name must match the sketch name). It is a port of `can-roller-v7.ino` with **no physical controls**: everything is controlled from a web page served by the ESP32. It compiles, but it is **not yet tested on the rig**. It must match the behaviour described under [Reference behaviour (both platforms)](#reference-behaviour-both-platforms).

**The ESP32 sketch keeps v7's motion logic unchanged** (state machine, DDS stepping, step/position counting, `alignedTargetSteps()`, `remainingAlignedStopSteps()`, `ensureRampRoomAfterReverse()`, the `MAX_RAMP_STEPS` cruise gate, the ramp-down start-rate cap, reverse flow, cancel, time-based mode, filtering, rate limiting and all timing/range constants). Only the platform layer and the input sources differ: pins, driver enable, TMC2209 UART setup and driver checks, and the web page that replaces the buttons, pots and CAN SIZE switch (SPEED/RUNTIME/CAN SIZE are web setpoints, START/STOP/REVERSE are one-shot web request flags consumed at the places where v7 read the buttons). v7's host-simulation results carry over only while that logic stays identical, so if a change to ramp, gate, reverse or counting logic seems necessary, stop and ask first, and re-run a host-side simulation afterwards.

**`can-roller-v1.ino` … `can-roller-v7.ino` are frozen legacy Arduino firmware and must not be edited.** The last Arduino build is the annotated tag `uno-v7-final` (`can-roller-v7.ino`). Do not start a new Arduino version by copying v7. `can-roller-v7.ino` is the reference to read when checking behaviour, not a file to change.

## Build / flash

### Arduino (legacy, frozen)

No build system (no PlatformIO, Makefile, or CI). Open `.ino` files directly in **Arduino IDE** or flash via `arduino-cli`. Sketch uses only the standard `Arduino.h` library — no external dependencies. To check that the legacy sketch still compiles: `arduino-cli compile --fqbn arduino:avr:uno` (run it on a copy of `can-roller-v7.ino` in a temporary folder, since arduino-cli wants the folder name to match the sketch name).

### ESP32 (current)

- Board: ESP32-WROOM-32 dev kit ("DevKit V1" / DevKitC). FQBN `esp32:esp32:esp32`. Core `esp32:esp32` 3.3.12.
- Libraries: **TMCStepper 0.7.3** plus the libraries bundled with the esp32 core: `WiFi`, `WebServer`, `ESPmDNS`, `Preferences`, `Update`. **ElegantOTA 4.0.0** is the one allowed extra library (requested by the user), used with the synchronous `WebServer` and compiled in only when `wifi_secrets.h` defines `OTA_USERNAME` and `OTA_PASSWORD`. Do not add other libraries (no ESPAsyncWebServer, no ArduinoJson, no CDN or other internet resources: the page must work with no internet).
- Optional `esp32/can-roller-esp32/wifi_secrets.h` (detected with `__has_include`; defines `WIFI_AP_PASSWORD` and/or `WIFI_STA_SSID` + `WIFI_STA_PASSWORD`). It is in `.gitignore` and must never be committed; only `wifi_secrets.example.h` (placeholders) is. Never put real passwords in any committed file. Without an AP password (or with the example text `change-me-please`, checked by `strcmp` in `setup()`) the sketch uses/warns about a placeholder and prints a warning on Serial. Every line of `wifi_secrets.example.h` is commented out, so an unedited copy changes nothing; `.gitignore` also covers `.DS_Store`. The compile check must pass in three configurations, with no warnings in the sketch: (1) no `wifi_secrets.h`; (2) a temporary one with `WIFI_AP_PASSWORD`, `OTA_USERNAME` and `OTA_PASSWORD`; (3) the same plus `WIFI_STA_SSID` and `WIFI_STA_PASSWORD`. Delete the temporary file afterwards and confirm with `git status`. Flash use: about 75 % (no OTA) / 78 % (OTA) of the 1,310,720-byte app slot (default partition table, two OTA slots); keep it under 90 %.
- Compile check (must produce no warnings in the sketch): `arduino-cli compile --fqbn esp32:esp32:esp32 --warnings all esp32/can-roller-esp32`
- Flash: `arduino-cli upload -p <port> --fqbn esp32:esp32:esp32 esp32/can-roller-esp32`; Serial monitor at 115200.
- Arduino's prototype generator puts function prototypes above types declared later in the file, so any enum/struct used in a function signature must be declared near the top of the sketch (before the first function).

## Hardware

### Arduino Uno / CNC Shield / DRV8825 (legacy, frozen)

| Component | Detail |
|---|---|
| Board | Elegoo Uno R3 |
| Shield | CNC Shield v3 |
| Drivers | 2× DRV8825, Vref = 0.7V (→ ~1.4A per phase via Vref / (5 × 0.1Ω); verify sense resistor value on the boards), 1/8 microstepping (MS1=ON, MS2=ON, MS3=OFF → 1600 steps/rev) |
| Motors | 2× NEMA 17 (HANPOSE 17HS4401-S, 1.7A rated) |
| Slave link | Jumper A→X on CNC shield (A_STEP/A_DIR electrically tied to X_STEP/X_DIR; code drives X only) |
| Inputs | START (A0, INPUT_PULLUP), REVERSE (A1, INPUT_PULLUP), SPEED pot (A2), RUNTIME pot (A3), CAN SIZE 3-position switch (A4/A5, INPUT_PULLUP). Arduino only; the RC filter schematic `pot-filter.png` belongs to this build only |

### ESP32 / TMC2209 (current, in development; chosen, not yet tested on the rig)

| Component | Detail |
|---|---|
| Mechanics | Same rack and belts; GT2 drive pulleys are now 30T (the legacy Arduino build had 20T), `PULLEY_TEETH = 30`: 5533 steps per standard can rev, 4440 slim |
| Board | ESP32-WROOM-32 dev kit (not WROVER: GPIO 16/17 are used for PSRAM there) |
| Motors / supply | 2× NEMA 17 (HANPOSE 17HS4401-S, 1.7A rated); 12 V supply (VM) |
| Drivers | 2× TMC2209 modules, configured over UART. One STEP, one DIR and one EN GPIO are wired to BOTH drivers (replaces the CNC shield's A→X jumper); the second motor turns the opposite way because of its mirrored mounting, so there is no mirroring in code. `INVERT_SECOND_MOTOR = false` (true sets GCONF.shaft on driver address 1) |
| UART | Serial2, 115200. Both PDN_UART pins joined on one line; RX = GPIO16 direct to the line, TX = GPIO17 through 1 kΩ. Addresses from MS1/MS2: driver X = 0 (MS1 GND, MS2 GND), driver A = 1 (MS1 VIO, MS2 GND). VIO = 3.3 V from the ESP32, VM = 12 V, common GND |
| Pins | STEP 26, DIR 27, EN 25 (active LOW, external 10 kΩ pull-up to 3.3 V so drivers stay disabled during boot), no input pins. Strapping pins (0/2/5/12/15) and flash pins (6–11) are avoided |
| Controls | **None physical.** The START and REVERSE buttons, SPEED and RUNTIME pots (and their RC filters) and the CAN SIZE switch are removed. Control is a web page (SoftAP `CanRoller`, WPA2, or home Wi-Fi from `wifi_secrets.h`; mDNS `canroller.local`). SPEED 1000–7000 steps/s (cap set while the rig had 20T pulleys; not yet revisited for 30T), RUNTIME 3–10 s, CAN SIZE standard / slim / time-based, direction (idle only), START (idle + drivers ready), STOP, REVERSE NOW (running only). Settings are saved in Preferences (defaults 2000 steps/s, 8 s, standard, forward) |
| Driver settings (named constants at the top of the sketch) | `R_SENSE` = 0.11 Ω (common on TMC2209 modules; **must be checked** on the actual boards), `TMC_RMS_CURRENT_MA` = 1000 (≈1.41 A peak, matches the DRV8825 Vref setting), hold current 50 %, microsteps 8 + interpolation (`MICROSTEPS`, keeps 1600 steps/rev so every v7 step constant stays valid), `pdn_disable` and `mstep_reg_select` on, `I_scale_analog` off (current comes from UART, not the module's VREF pot), toff 4, blank_time 24, hybrid chopper: StealthChop up to `STEALTH_MAX_STEPS_PER_SEC` (7200; 6000 was tried first, and the switch-over was audible but tolerable), SpreadCycle above (`TPWMTHRS` = 12,000,000 / (steps/s × 256 / `MICROSTEPS`) = 52 at 7200, written with an IFCNT check because it cannot be read back; 0 = SpreadCycle at every speed, ≥ 9500 = StealthChop at every speed; `USE_STEALTHCHOP` is derived from it; `en_spreadCycle` off, `pwm_autoscale` on). Reason: on the rig at 12 V, StealthChop alone hummed then buzzed above about 7400 steps/s (belts on or off, loop gap 25 µs, so voltage headroom, not step timing). Position alignment is open-loop, so if the motors skip steps on fast ramps, try SpreadCycle at every speed first |
| Step generation | Same as v7: DDS phase accumulator in `loop()`, 4 µs STEP pulse (`STEP_PULSE_US`). Bluetooth is off; Wi-Fi runs on core 0 (see the web/concurrency rules) |
| Safety | Never connect or disconnect a motor while VM is on. Common GND. EN pull-up required |

Step-based figures: with 1/8 microstepping the ESP32 build has the same 1600 steps/rev as v7, so v7's step constants (for example 1000–9500 steps/s, 4850 steps) are valid as written. If the microstep setting ever changes, recompute every step-based constant from the new steps per motor rev instead of copying v7's numbers.

## ESP32 web / concurrency rules

- **Core split.** `loop()` runs on core 1 and is the **only** code that touches motion variables, `Serial`, `Serial2` / the TMC2209 drivers and the EN/STEP/DIR pins. Wi-Fi and the web server run in one FreeRTOS task (`webTask`) pinned to core 0; `WiFi.mode()/begin()/softAP()` are called from inside that task so the Wi-Fi interrupts are allocated on core 0. No web handler may call a motion function or touch a motion variable. The web task must not use `Serial` either (network info is passed to `loop()`, which prints it while IDLE).
- **Web → motion.** Setpoints (speed, runtime, can size) and one-shot flags (start, stop, reverse, idle-direction request) live in `webCtl` behind the `sharedMux` portMUX spinlock. `loop()` reads them (`readSpeedSetpoint()`, `readRuntimeSetpoint()`, `selectedCanDiameterFromSetting()`) and takes/clears the flags in one critical section per pass (`takeRequests()`), then consumes them at the places where v7 read the buttons. START acts only when IDLE, STOP only when not IDLE (also during the reverse pause), REVERSE only when not IDLE, direction only when IDLE; stale flags are dropped.
- **STOP ramp-down guard.** `loop()` owns `cancelRampDown`: set where STOP calls `beginRampDownFromCurrent()`, cleared at the top of `loop()` once the run is IDLE (every way a run ends, and when STOP cancels the reverse pause). While it is set, a REVERSE request is dropped in `loop()` (v7 would resume the cancelled run, no longer position-aligned). The status snapshot publishes it as `stopping` (`/status`, `can_reverse` false, `/reverse` returns 409 "stopping: wait until idle"). The loop-side drop is required because the snapshot can be 100 ms old. REVERSE during the normal planned ramp-down is unchanged (v7). Do not implement this by changing motion functions.
- **Header rule.** Every POST (`/settings`, `/start`, `/stop`, `/reverse`) must have `X-CanRoller: 1` (collected with `server.collectHeaders`), else 403 `{"ok":false,"error":"missing X-CanRoller header"}`; GET `/` and `/status` do not. This forces a CORS preflight on cross-origin requests, which the sketch never answers. Never add `Access-Control-Allow-*` headers or an OPTIONS handler. The page's `post()` sends the header. It is not authentication.
- **OTA rules (ElegantOTA).** `OTA_USERNAME` and `OTA_PASSWORD` (password at least 8 characters, not the example text) come ONLY from `wifi_secrets.h`; if either is missing OTA is disabled entirely (no routes registered, note on Serial). With OTA credentials set, the build must fail (`#error` / `static_assert`) unless `WIFI_AP_PASSWORD` is defined and is not the example text. With OTA credentials set, the build must fail (`#error` / `static_assert`) unless `WIFI_AP_PASSWORD` is defined and not the example text. `ElegantOTA.begin()` / `.loop()` and its callbacks run only in `webTask` (core 0), never in `loop()`. OTA writes flash, so an update must never overlap a run: `otaActive` (in `webCtl`, behind `sharedMux`) is set by the web side in `onStart`, read by `loop()` through `takeRequests()`; while it is set `/start` returns 409 "firmware update in progress", `loop()` drops START and keeps EN high, and the Preferences save is skipped. ElegantOTA's callbacks cannot refuse an update, so `OtaGuard` (a `RequestHandler` registered BEFORE `ElegantOTA.begin()`, because WebServer uses the first handler whose `canHandle()` is true) refuses `/update`, `/ota/start` and `/ota/upload` per request with 409: `/update` and `/ota/start` unless the snapshot is idle (`/ota/start` also needs no START request in the last 1.5 s and no update running), `/ota/upload` unless an update was accepted and the request comes from the client IP that passed the login at `/ota/start` (`otaClientIp`, set in `onStart`; ElegantOTA writes upload data even when its login check fails, and `canHandle()` runs before headers are parsed, so the login cannot be checked there). Flash is written only by `Update.write()` after `Update.begin()` succeeded in `/ota/start`, so refusing that route means no flash write. `serviceOta()` aborts a stalled update (20 s, ElegantOTA never does) and clears `otaActive` on failure; on success it stays set until ElegantOTA's auto-reboot. The `X-CanRoller` rule does not apply to ElegantOTA's routes (HTTP basic auth over plain HTTP, not encrypted: SoftAP or trusted network only).
- **Motion → web.** `loop()` publishes a `StatusSnapshot` under the same spinlock at most every 100 ms (`publishStatusIfDue()`); the web task only reads it. Keep critical sections tiny (loads/stores or one small struct copy); build the snapshot outside the lock.
- **No flash writes during a run or the reverse pause.** A flash write stalls the cache on both cores and would disturb stepping. Preferences are written only by `webTask`, only when the snapshot says IDLE, 2 s after the last change, and never within 1.5 s of a START request. `loadSettings()` runs in `setup()` before the task exists.
- **Timing diagnostic.** `loop()` records the largest gap between consecutive passes and the peak commanded rate for each run (shown for the last run in `/status` and on the page). It reads `micros()` only and must stay free of motion logic.
- **Types used in function signatures** (including those shared across cores) must be declared near the top of the sketch because of the prototype generator.
- **v7 diff check:** after any edit, diff against `can-roller-v7.ino` (map `STEP_PIN`/`DIR_PIN` back to `X_STEP`/`X_DIR`, with `perl`, since BSD `sed` has no `\b`) and confirm no hunk touches motion logic.

## ESP32 driver handling (platform layer)

- `setup()` configures both drivers over UART and verifies them (`test_connection()`, GCONF and CHOPCONF read back, IFCNT increment for the IHOLD_IRUN write, GSTAT.reset clear). The drivers only answer when VM (12 V) is on.
- While either driver is unconfigured: EN stays high, START is refused (the web page shows the reason), configuration is retried about once a second **while IDLE**.
- Before each START both drivers are checked again; one that has reset (GSTAT.reset) or lost its settings is reconfigured, otherwise the run is refused.
- Serial (115200) output and all UART traffic happen **only while IDLE** (`uartAllowed()`); never print or talk UART during RAMP_UP / CRUISE / RAMP_DOWN or the pause inside a reverse. TMCStepper uses blocking `delay()` internally, so these calls must stay out of the run states.
- **Driver register panel.** `serviceDriverDiagIdle()` (called from the idle branch of `loop()`, after `serviceDriversIdle()`) reads IOIN, GSTAT, DRV_STATUS and PWM_AUTO from each driver about once a second while `uartAllowed()` and not during OTA, and once on the first idle pass after a run (`driverDiagAfterRunPending`, set in `diagPass()`). Drivers whose result is `DRV_NO_RESPONSE` are skipped. The raw registers go into `StatusSnapshot.drv[]`; the web side decodes them (`driverDiagJson()`, `regs_x` / `regs_a` in `/status`). A failed read (CRC error or IOIN.VERSION ≠ 0x21) or a set GSTAT.reset marks the driver unconfigured and `driversReady` false, so `serviceDriversIdle()` reconfigures it. Never read the drivers during a run.
- Never call `delay()` in `loop()`.

## Legacy v7 firmware design (Arduino only)

These patterns describe `can-roller-v7.ino`; the ESP32 sketch carries the same logic. An ESP32 implementation may use different mechanisms provided the behaviour under [Reference behaviour](#reference-behaviour-both-platforms) is kept.

- **State machine**: `IDLE → RAMP_UP → CRUISE → RAMP_DOWN` (RunState enum in `can-roller-v7.ino`)
- **DDS stepping**: Phase-accumulator in `loop()` for smooth, low-jitter pulses; emitted pulses are counted for position-aligned planned stops
- **Button debouncing**: `DebouncedButton` struct with 30ms debounce window; buttons are active-low (INPUT_PULLUP, pressed = LOW). Not present in the ESP32 sketch (no buttons)
- **Speed filtering**: 8-sample moving average + rate limiter (3000 steps/s² max change)
- **Ramp profile**: 500ms ramp up / 500ms ramp down (`RAMP_MS`; 1000ms via `RAMP_MS_SLIM` for the slim can); v6+ rounds planned motion up to a whole number of selected-can rotations

## Reference behaviour (both platforms)

The v6/v7 behaviour below, and the v7 changes after it, are the behavioural spec the ESP32 port must match. Pin names (A0–A5, `X_STEP`, `X_DIR`) and code identifiers refer to `can-roller-v7.ino`.

The control ranges and profile in v7 are also part of the spec, expressed in v7 units: SPEED pot 1000–9500 steps/s, RUNTIME pot 3–10 s (latched at START), ramps of 500 ms (1000 ms for the slim can), SPEED filtering (8-sample moving average, 3000 steps/s² limit), 130 ms reverse pause. Step-based values must be recomputed for the ESP32 microstep setting so belt speed and can rotation stay the same. Mechanisms such as DDS stepping and the debounce window are not required.

**On the ESP32 the controls come from the web page, not from the Arduino pins/pots/buttons named below.** The behaviour is the same, with these input mappings: START button while idle = START; START button while running = STOP; REVERSE while running = REVERSE NOW; REVERSE while idle = the direction setting (idle only); SPEED / RUNTIME pots = the web sliders; CAN SIZE switch = the web selector. The web runtime unit is ms, clamped 3000–10000.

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

Any change to ramp, gate or reverse logic (on either platform) should be checked with a host-side simulation of the state machine (both can sizes, full SPEED and RUNTIME ranges, REVERSE at many points). The `arduino-cli compile --fqbn arduino:avr:uno` check applies only to the legacy Arduino sketch, which is frozen; the ESP32 build check is `arduino-cli compile --fqbn esp32:esp32:esp32 --warnings all esp32/can-roller-esp32`. After a port or platform-layer edit, diff the ESP32 sketch against `can-roller-v7.ino` and confirm no hunk touches motion logic.

## Documentation

`README.md` is split into shared (platform-independent) material, the legacy Arduino Uno / CNC Shield / DRV8825 build (wiring, pulley speed calculations, DRV8825 current setting, potentiometer RC filter design) and the ESP32 / TMC2209 section (parts, pin map, wiring, driver settings, safety checks, web interface, network and `wifi_secrets.h`, build/flash, first power-up checklist, still-to-check list; everything marked "chosen, not yet tested on the rig" until it has been run on hardware). The schematic image `pot-filter.png` shows the RC low-pass filter circuit of the **Arduino build only**; the ESP32 build has no pots or filters. Keep README internal links working when editing.

## License

MIT (see `LICENSE`).
