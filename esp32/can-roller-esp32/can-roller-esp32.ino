/*
  can-roller ESP32 / TMC2209 port of can-roller v7 (can-roller-v7.ino, Arduino Uno, frozen).
  Motion behaviour is identical to v7; only the platform layer and the input sources differ.
  Status: written, not yet tested on the rig.

  Hardware: ESP32-WROOM-32 dev kit (FQBN esp32:esp32:esp32) + 2x TMC2209 + 2x NEMA 17, 12 V supply.
  One STEP, one DIR and one EN GPIO are wired to BOTH drivers (this replaces the CNC shield's A->X jumper).
  The second motor turns the opposite way because of how it is mounted, so there is no mirroring in code
  (set INVERT_SECOND_MOTOR below if that ever needs to change).
  There are NO physical controls: no buttons, pots or switches. Everything is controlled from a web page
  served by the ESP32 (SoftAP "CanRoller" by default, or home Wi-Fi if wifi_secrets.h provides it).

  Behaviour (same as v7, with the web page as the input source):
  - START (web): only when idle and the drivers are ready; starts a run of the RUNTIME setting.
  - STOP (web): cancels a run gracefully, ramping down from the CURRENT speed (v7 "START while running").
    Also cancels during the pause inside a reverse.
  - REVERSE NOW (web): only while running: ramp down, toggle direction, wait REVERSE_RESTART_DELAY_MS,
    then ramp up again while preserving the original position reference.
  - Direction for the next run is chosen on the page (idle only; v7 "REVERSE while idle").
  - SPEED setpoint: continuously applied during a run through the v7 filter and rate limiter.
  - RUNTIME setpoint: latched at start, 3-10 seconds.
  - CAN SIZE: standard 400 ml (66.04 mm), slim 250 ml (53 mm) or time-based (no rotation alignment, v5),
    latched at start.
  - Position-aligned stop, v7 cruise gate, reverse resume and ramp-down start-rate cap: unchanged.
  - Soft start/stop: 0.5s ramp up / 0.5s ramp down (1.0s for slim can to reduce belt slip)
  - DDS/phase-accumulator stepping (smooth, low jitter)

  Core split (see the "Shared state" section):
  - loop() runs on core 1 and is the ONLY code that touches motion variables, Serial, Serial2 / the
    TMC2209 drivers and the EN / STEP / DIR pins.
  - Wi-Fi, mDNS and the web server run in one FreeRTOS task pinned to core 0 (webTask). It never touches
    motion variables or those pins. It talks to loop() only through setpoints and one-shot request flags
    (web -> motion) and a status snapshot (motion -> web), all behind one portMUX spinlock.
  - Flash (Preferences/NVS) is written only from webTask while the snapshot says IDLE, 2 s after the last
    change, and never within 1.5 s of a START request, so a flash write cannot overlap a run.

  Driver behaviour:
  - Both TMC2209 drivers are configured over UART in setup() and checked again before every START.
    The drivers only answer when VM (12 V) is on. While either driver is not configured, EN stays high,
    START is refused and configuration is retried about once a second while IDLE.
  - Serial (115200) is used only while IDLE. Nothing is printed and no UART traffic happens during
    RAMP_UP / CRUISE / RAMP_DOWN (or the short pause inside a reverse).
  - Fault pins (optional, FAULT_PINS_WIRED): each TMC2209 DIAG output goes to its own input-only GPIO. loop() polls
    them during a run; a driver error (overtemperature shutdown or short circuit) that stays high for
    FAULT_CONFIRM_US stops the run at once (EN high, no ramp-down: the driver has already cut its outputs).
    The planned position stop is abandoned, because the can position can no longer be trusted.
*/

#include <Arduino.h>
#include <WiFi.h>          // all four bundled with the esp32 core
#include <WebServer.h>
#include <ESPmDNS.h>
#include <Preferences.h>
#include <TMCStepper.h>

// ---- Optional credentials (not committed; see wifi_secrets.example.h) ----
#if __has_include("wifi_secrets.h")
#include "wifi_secrets.h"
#endif
#ifndef WIFI_STA_SSID
#define WIFI_STA_SSID ""
#endif
#ifndef WIFI_STA_PASSWORD
#define WIFI_STA_PASSWORD ""
#endif
#ifdef WIFI_AP_PASSWORD
#define AP_PASSWORD_IS_PLACEHOLDER 0
#else
#define AP_PASSWORD_IS_PLACEHOLDER 1
#define WIFI_AP_PASSWORD "CHANGE-ME-canroller"   // PLACEHOLDER, public in the repository: set your own in wifi_secrets.h
#endif

// The text of the commented-out example line in wifi_secrets.example.h; a password equal to it was never changed.
const char* const EXAMPLE_AP_PASSWORD = "change-me-please";
// Over-the-air firmware update (ElegantOTA, synchronous WebServer). OTA_USERNAME and OTA_PASSWORD come ONLY from
// wifi_secrets.h. If either is missing, OTA is compiled out: no routes, no library code.
#if defined(OTA_USERNAME) && defined(OTA_PASSWORD)
#define OTA_COMPILED 1
#include <ElegantOTA.h>
#include <Update.h>
static_assert(sizeof(OTA_USERNAME) - 1 >= 1, "OTA_USERNAME must not be empty");
static_assert(sizeof(OTA_PASSWORD) - 1 >= 8, "OTA_PASSWORD must be at least 8 characters");
// The OTA login crosses the Wi-Fi in clear text (Basic auth over HTTP), and the board falls back to the SoftAP
// whenever the home network cannot be joined. So OTA needs a SoftAP password of your own: with the public
// placeholder (or the example text) anyone could join "CanRoller" and read the OTA login.
#if AP_PASSWORD_IS_PLACEHOLDER
#error "OTA_USERNAME/OTA_PASSWORD are set but WIFI_AP_PASSWORD is not: define your own WIFI_AP_PASSWORD in wifi_secrets.h"
#endif
#else
#define OTA_COMPILED 0
#endif
// Text of the commented-out example line in wifi_secrets.example.h; a password equal to it was never changed
// and (like a missing one) leaves OTA disabled at run time.
const char* const OTA_EXAMPLE_PASSWORD = "change-me-ota";

const char* const AP_SSID = "CanRoller";
const char* const MDNS_HOSTNAME = "canroller";
const uint32_t STA_CONNECT_TIMEOUT_MS = 10000;

// ---- Pins (GPIO numbers) ----
// One STEP / DIR / EN line goes to BOTH TMC2209 drivers.
// Avoids strapping pins (0/2/5/12/15) and flash pins (6-11).
const uint8_t STEP_PIN = 26;
const uint8_t DIR_PIN  = 27;
const uint8_t EN_PIN   = 25;   // active LOW; needs an external 10k pull-up to 3.3 V so the drivers stay disabled during boot

// TMC2209 UART (Serial2). Both PDN_UART pins are joined on one line:
// RX goes to the line directly, TX goes to the line through a 1k resistor.
const uint8_t TMC_RX_PIN = 16;
const uint8_t TMC_TX_PIN = 17;

// TMC2209 DIAG outputs, one GPIO per driver. DIAG goes high on a driver error (overtemperature shutdown or short
// circuit); it is cleared by EN going high. GPIO 34 and 35 are input-only and have no strapping or flash role,
// but also no internal pull resistor: fit an external 10k pull-down from each to GND so an unplugged module reads low.
// Both DIAG pins are wired with the 10k pull-downs, so this is true. Set it false for a board without them,
// otherwise unwired inputs float and could stop runs.
const bool     FAULT_PINS_WIRED = true;
const uint8_t  FAULT_PIN_X = 34;
const uint8_t  FAULT_PIN_A = 35;
const uint32_t FAULT_CONFIRM_US = 1000;   // DIAG must stay high this long (a real fault is latched; a glitch is not)
const uint16_t FAULT_ARM_MS = 50;         // ignore DIAG for this long after EN goes low (drivers enabling)

// ---- TMC2209 configuration (written over UART) ----
const bool INVERT_SECOND_MOTOR = false;     // true: set GCONF.shaft on driver A (address 1) to reverse that motor
// Chopper mode: StealthChop (quiet, for filming) up to STEALTH_MAX_STEPS_PER_SEC, SpreadCycle above it.
// On the rig at 12 V, StealthChop hummed and then buzzed above about 7400 steps/s (belts on or off): it controls
// the coil voltage rather than the current, and near the supply limit it loses current control. SpreadCycle
// regulates the current (like the DRV8825), so the drivers switch over automatically above this speed.
//   0                 = SpreadCycle at every speed
//   >= 7000 (SPEED max) = StealthChop at every speed (the original setting)
// Only the drivers' chopper changes: step counting and position alignment are unaffected.
const uint16_t STEALTH_MAX_STEPS_PER_SEC = 7200;
const bool USE_STEALTHCHOP = STEALTH_MAX_STEPS_PER_SEC > 0;

// MUST BE CHECKED against the sense resistors on the actual modules (0.11 ohm is common, but some are 0.10 or 0.15).
// A wrong value makes the real motor current differ from TMC_RMS_CURRENT_MA.
const float R_SENSE = 0.11f;                // ohms

const uint8_t  DRIVER_ADDR_X = 0;           // MS1 = GND, MS2 = GND
const uint8_t  DRIVER_ADDR_A = 1;           // MS1 = VIO, MS2 = GND
const uint32_t TMC_UART_BAUD = 115200;
const uint16_t TMC_RMS_CURRENT_MA = 1000;   // about 1.41 A peak, matching the old DRV8825 Vref setting
const float    TMC_HOLD_MULTIPLIER = 0.5f;  // hold current = 50 % of run current
const uint8_t  TMC_TOFF = 4;
const uint8_t  TMC_BLANK_TIME = 24;         // clock cycles (16/24/36/54)
// Microsteps: MICROSTEPS (8) in the position geometry below is written to the drivers, so every
// step-based v7 constant stays valid (1600 steps/rev).
const uint16_t DRIVER_RETRY_MS = 1000;      // retry interval while a driver is unconfigured (IDLE only)

// Result of a driver check (declared here so the Arduino prototype generator sees it before any function).
enum DriverResult : uint8_t { DRV_OK, DRV_NO_RESPONSE, DRV_CONFIG_FAILED, DRV_FAULT_FLAG, DRV_UNKNOWN };

// Timing / profile
const uint16_t RAMP_MS = 500;
const uint16_t RAMP_MS_SLIM = 1000;  // Gentler ramp for slim can; reduces belt slip at high speed
const uint16_t MIN_STEPS_PER_SEC = 200;

// Runtime mapping (milliseconds)
const uint32_t MIN_RUNTIME_MS = 3000;   // 3 seconds
const uint32_t MAX_RUNTIME_MS = 10000;  // 10 seconds

// SPEED setpoint range (was the pot mapping in v7)
const uint16_t SPEED_MIN_STEPS_PER_SEC = 1000;
const uint16_t SPEED_MAX_STEPS_PER_SEC = 7000;

// Real-time speed reading - NON-BLOCKING
const uint16_t SPEED_READ_INTERVAL_MS = 100;  // Read the SPEED setpoint every 100ms
const uint8_t SPEED_FILTER_SAMPLES = 8;       // Moving average window

// Speed change rate limiting (steps/sec per second)
const uint16_t MAX_SPEED_CHANGE_RATE = 3000; // Max 3000 steps/sec change per second

// STEP pulse width (TMC2209 needs only ~100 ns; a few us is plenty)
const uint8_t STEP_PULSE_US = 4;

// Reverse direction pause between ramp-down and restart
const uint16_t REVERSE_RESTART_DELAY_MS = 130;

// Position-aligned stop geometry
const uint16_t MOTOR_STEPS_PER_REV = 200;
const uint8_t MICROSTEPS = 8;
const uint16_t STEPS_PER_MOTOR_REV = MOTOR_STEPS_PER_REV * MICROSTEPS;
const uint8_t PULLEY_TEETH = 20;
const uint16_t GT2_PITCH_UM = 2000; // 2 mm
const uint32_t BELT_TRAVEL_PER_MOTOR_REV_UM = (uint32_t)PULLEY_TEETH * GT2_PITCH_UM;
const uint32_t CAN_DIAMETER_SLIM_UM = 53000;      // 53.00 mm, 250 ml slim can
const uint32_t CAN_DIAMETER_STANDARD_UM = 66040;  // 66.04 mm, 400 ml standard can
const uint32_t CAN_DIAMETER_OPTION_3_UM = 58000;  // Update when the third can size is measured
const uint32_t PI_MICRO = 3141593;                // pi * 1,000,000

// Longest possible ramp distance in steps: fastest SPEED setting, longest ramp.
// Same formula as rampStepEstimate(); used as a compile-time bound so the cruise gate in
// commandedRate() can never be smaller than the real ramp-down distance.
const uint32_t MAX_RAMP_STEPS =
  ((uint32_t)(SPEED_MAX_STEPS_PER_SEC + MIN_STEPS_PER_SEC) *
   (RAMP_MS_SLIM > RAMP_MS ? RAMP_MS_SLIM : RAMP_MS) + 1000UL) / 2000UL;

// State machine
enum RunState : uint8_t { IDLE, RAMP_UP, CRUISE, RAMP_DOWN };
RunState state = IDLE;

bool nextRunForward = true;
bool reverseRestartPending = false;     // Reverse pressed while running; waiting to finish ramp-down
bool reverseWaitActive = false;         // Pause after direction toggle before restart
uint32_t reverseWaitStartMs = 0;

uint16_t targetStepsPerSec = 2000;     // Target speed (filtered from the SPEED setpoint)
uint16_t rampDownStartRate = 0;        // Captured instantaneous rate at ramp-down start
uint32_t plannedRunMs = 8000;          // Latched runtime at start

uint32_t selectedCanDiameterUm = CAN_DIAMETER_STANDARD_UM;
uint16_t activeRampMs = RAMP_MS;
uint32_t selectedStepsPerCanRev = 0;
uint32_t targetRunSteps = 0;           // Minimum total pulses before the aligned stop is allowed
uint32_t stepsThisRun = 0;             // Total emitted pulses since original START
int32_t positionSteps = 0;             // Signed position from original START
uint32_t posModRev = 0;                // positionSteps % selectedStepsPerCanRev, maintained without division
bool positionStopActive = false;       // Normal planned stop should land on an aligned position
bool aligningToPositionStop = false;   // Current ramp-down is the planned aligned stop

uint32_t runStartMs = 0;               // When run began
uint32_t phaseStartMs = 0;             // When current phase began
uint32_t lastMicros = 0;
uint32_t lastSpeedReadMs = 0;          // Last time we read the SPEED setpoint

uint64_t accumUnits = 0;               // DDS accumulator

// Speed filtering - simple moving average
uint32_t speedAccumulator = 0;         // Running sum for average
uint16_t speedHistory[SPEED_FILTER_SAMPLES];
uint8_t speedHistoryIndex = 0;
bool speedHistoryFilled = false;

// ===== Shared state: web task (core 0) <-> loop() (core 1) =====
//
// Everything below is the ONLY data both cores touch, and every access goes through sharedMux
// (a portMUX spinlock; critical sections are a few loads/stores or one small struct copy).
//   web -> motion: webCtl   (setpoints + one-shot request flags). The web task writes, loop() reads/clears.
//   motion -> web: statusSnap (published by loop() at most every STATUS_PUBLISH_MS). The web task reads.
//   web -> motion log: netInfo (written once the network is up by the web task, printed by loop() while idle).
// No other variable is shared. The web task never reads or writes the motion variables above directly.

// Result of reading a numeric POST argument (declared here so the Arduino prototype generator sees it).
enum ArgResult : uint8_t { ARG_ABSENT, ARG_OK, ARG_BAD };

enum CanMode : uint8_t { CAN_STANDARD = 0, CAN_SLIM = 1, CAN_TIME = 2 };

const uint16_t STATUS_PUBLISH_MS = 100;

struct WebControl {
  uint16_t speed;             // SPEED setpoint, steps/s, 1000..7000
  uint32_t runtimeMs;         // RUNTIME setting, 3000..10000
  uint8_t canMode;            // CanMode
  bool dirRequestPending;     // one-shot: set the idle direction
  bool dirRequestForward;
  bool startRequest;          // one-shot
  bool stopRequest;           // one-shot
  bool reverseRequest;        // one-shot
  bool otaActive;             // a firmware update is in progress (set by the web side; loop() refuses to start)
};

// Raw TMC2209 registers read by loop() while idle (decoded on the web side). Read about once a second while
// idle, and straight after each run ends; never during a run (UART reads block for a few ms each).
struct DriverDiag {
  bool valid;                 // all reads passed CRC and IOIN.VERSION was 0x21
  bool afterRun;              // this reading was taken straight after a run ended
  uint32_t readMs;            // millis() when read
  uint32_t ioin;              // IOIN 0x06: pin levels + VERSION
  uint32_t drvStatus;         // DRV_STATUS 0x6F: temperature, short and open-load flags
  uint32_t pwmAuto;           // PWM_AUTO 0x72: learned StealthChop offset / gradient
  uint8_t gstat;              // GSTAT 0x01: reset / drv_err / uv_cp latches (read, not cleared)
};

struct StatusSnapshot {
  uint32_t seq;               // increments on every publish
  uint8_t state;              // RunState
  bool reversePause;          // reverseWaitActive (state is IDLE during this pause)
  bool reversing;             // reverseRestartPending || reverseWaitActive
  bool stopping;              // cancelRampDown: a STOP ramp-down is in progress (REVERSE NOW is refused)
  bool forward;               // nextRunForward (current direction)
  uint8_t canMode;            // latched can size while running, the setting while idle
  uint16_t speedSetpoint;     // SPEED setpoint as seen by the motion code
  uint16_t rate;              // current commanded rate, steps/s
  uint32_t stepsThisRun;
  uint32_t targetRunSteps;
  uint32_t stepsPerCanRev;    // 0 in time-based mode
  bool positionStop;          // planned run will stop on a whole can rotation
  bool driversReady;
  uint8_t driverResult[2];    // DriverResult for X and A
  uint8_t driverFault;        // bit 0 = X, bit 1 = A: DIAG stopped the last run (cleared when the next run starts)
  uint8_t faultPinNow;          // bit 0 = GPIO of DIAG X, bit 1 = DIAG A: raw level at the last publish
  uint8_t faultPinEver;         // same bits: level was seen high on any idle pass since boot (bench test of the wiring)
  bool diagValid;             // a run has completed since boot
  uint32_t diagMaxGapUs;      // last run: largest gap between loop() passes
  uint16_t diagPeakRate;      // last run: peak commanded rate
  DriverDiag drv[2];          // last idle register reading, X and A
};

struct NetInfo {
  bool ready;                 // network is up (or fell back to SoftAP)
  bool printed;               // loop() has printed it on Serial
  bool stationMode;
  bool staFailed;             // station credentials were given but the connection failed
  char ssid[33];
  char ip[16];
};

struct Requests {
  bool otaActive;             // level, not a one-shot: copied, not cleared
  bool start;
  bool stop;
  bool reverse;
  bool dirPending;
  bool dirForward;
};

portMUX_TYPE sharedMux = portMUX_INITIALIZER_UNLOCKED;
WebControl webCtl = { 2000, 8000, CAN_STANDARD, false, true, false, false, false, false };
StatusSnapshot statusSnap = {};
NetInfo netInfo = {};

// ---- core 1 side: input sources for the motion code (replace the pots, buttons and switch of v7) ----

// SPEED setpoint, clamped to the v7 SPEED range (1000..7000 steps/s). Called at start and every SPEED_READ_INTERVAL_MS in CRUISE;
// the v7 moving average and rate limiter still apply to it.
uint16_t readSpeedSetpoint() {
  portENTER_CRITICAL(&sharedMux);
  uint16_t v = webCtl.speed;
  portEXIT_CRITICAL(&sharedMux);
  if (v < SPEED_MIN_STEPS_PER_SEC) v = SPEED_MIN_STEPS_PER_SEC;
  if (v > SPEED_MAX_STEPS_PER_SEC) v = SPEED_MAX_STEPS_PER_SEC;
  return v;
}

// RUNTIME setting in ms, clamped 3000..10000. Read once at start.
uint32_t readRuntimeSetpoint() {
  portENTER_CRITICAL(&sharedMux);
  uint32_t v = webCtl.runtimeMs;
  portEXIT_CRITICAL(&sharedMux);
  if (v < MIN_RUNTIME_MS) v = MIN_RUNTIME_MS;
  if (v > MAX_RUNTIME_MS) v = MAX_RUNTIME_MS;
  return v;
}

static uint8_t canModeSetting() {
  portENTER_CRITICAL(&sharedMux);
  uint8_t m = webCtl.canMode;
  portEXIT_CRITICAL(&sharedMux);
  return (m == CAN_SLIM || m == CAN_TIME) ? m : (uint8_t)CAN_STANDARD;
}

// CAN SIZE setting as a diameter in um; 0 = time-based stop, no alignment. Read once at start.
uint32_t selectedCanDiameterFromSetting() {
  switch (canModeSetting()) {
    case CAN_SLIM: return CAN_DIAMETER_SLIM_UM;
    case CAN_TIME: return 0;
    default:       return CAN_DIAMETER_STANDARD_UM;
  }
}

// One-shot requests, taken and cleared in ONE critical section per loop() pass.
static void takeRequests(Requests &out) {
  portENTER_CRITICAL(&sharedMux);
  out.otaActive = webCtl.otaActive;
  out.start = webCtl.startRequest;
  out.stop = webCtl.stopRequest;
  out.reverse = webCtl.reverseRequest;
  out.dirPending = webCtl.dirRequestPending;
  out.dirForward = webCtl.dirRequestForward;
  webCtl.startRequest = false;
  webCtl.stopRequest = false;
  webCtl.reverseRequest = false;
  webCtl.dirRequestPending = false;
  portEXIT_CRITICAL(&sharedMux);
}

// ---- core 0 side: used by the web task only ----

static void webGetStatus(StatusSnapshot &out) {
  portENTER_CRITICAL(&sharedMux);
  out = statusSnap;
  portEXIT_CRITICAL(&sharedMux);
}
static void webGetSettings(uint16_t &speed, uint32_t &runtimeMs, uint8_t &can) {
  portENTER_CRITICAL(&sharedMux);
  speed = webCtl.speed;
  runtimeMs = webCtl.runtimeMs;
  can = webCtl.canMode;
  portEXIT_CRITICAL(&sharedMux);
}
static void webPutSettings(const uint16_t *speed, const uint32_t *runtimeMs, const uint8_t *can) {
  portENTER_CRITICAL(&sharedMux);
  if (speed) webCtl.speed = *speed;
  if (runtimeMs) webCtl.runtimeMs = *runtimeMs;
  if (can) webCtl.canMode = *can;
  portEXIT_CRITICAL(&sharedMux);
}
static void webRequestDirection(bool forward) {
  portENTER_CRITICAL(&sharedMux);
  webCtl.dirRequestForward = forward;
  webCtl.dirRequestPending = true;
  portEXIT_CRITICAL(&sharedMux);
}
static inline void webSetOtaActive(bool active) {
  portENTER_CRITICAL(&sharedMux);
  webCtl.otaActive = active;
  portEXIT_CRITICAL(&sharedMux);
}
static bool webOtaActive() {
  portENTER_CRITICAL(&sharedMux);
  bool a = webCtl.otaActive;
  portEXIT_CRITICAL(&sharedMux);
  return a;
}
static void webRequestStart() {
  portENTER_CRITICAL(&sharedMux);
  webCtl.startRequest = true;
  portEXIT_CRITICAL(&sharedMux);
}
static void webRequestStop() {
  portENTER_CRITICAL(&sharedMux);
  webCtl.stopRequest = true;
  portEXIT_CRITICAL(&sharedMux);
}
static void webRequestReverse() {
  portENTER_CRITICAL(&sharedMux);
  webCtl.reverseRequest = true;
  portEXIT_CRITICAL(&sharedMux);
}
static void webPublishNet(const NetInfo &n) {
  portENTER_CRITICAL(&sharedMux);
  netInfo = n;
  portEXIT_CRITICAL(&sharedMux);
}

// ---- helpers ----
uint32_t stepsPerCanRev(uint32_t diameterUm) {
  uint32_t circumferenceUm = (uint32_t)(((uint64_t)diameterUm * PI_MICRO + 500000ULL) / 1000000ULL);
  return (uint32_t)(((uint64_t)circumferenceUm * STEPS_PER_MOTOR_REV +
                     (BELT_TRAVEL_PER_MOTOR_REV_UM / 2)) /
                    BELT_TRAVEL_PER_MOTOR_REV_UM);
}

uint32_t rampStepEstimate(uint16_t fromRate) {
  // 32-bit is enough here ((65535 + 200) * 1000 + 1000 < 2^32) and much cheaper than 64-bit on AVR;
  // this now runs every loop() pass during the last MAX_RAMP_STEPS of a planned run.
  return (((uint32_t)fromRate + MIN_STEPS_PER_SEC) * activeRampMs + 1000UL) / 2000UL;
}

uint32_t plannedStepEstimate(uint16_t cruiseRate, uint32_t runtimeMs) {
  uint32_t cruiseMs = (runtimeMs > (2UL * activeRampMs)) ? (runtimeMs - (2UL * activeRampMs)) : 0;
  uint64_t total = (uint64_t)rampStepEstimate(cruiseRate) * 2ULL;
  total += ((uint64_t)cruiseRate * cruiseMs + 500ULL) / 1000ULL;
  if (total > 0xFFFFFFFFULL) return 0xFFFFFFFFUL;
  return (uint32_t)total;
}

uint32_t alignedTargetSteps(uint16_t cruiseRate, uint32_t runtimeMs, uint32_t stepsPerRev) {
  if (stepsPerRev == 0) return 0;

  uint32_t plannedSteps = plannedStepEstimate(cruiseRate, runtimeMs);
  uint32_t rotations = (plannedSteps + stepsPerRev - 1) / stepsPerRev;
  if (rotations < 1) rotations = 1;

  uint64_t target = (uint64_t)rotations * stepsPerRev;
  if (target > 0xFFFFFFFFULL) return 0xFFFFFFFFUL;
  return (uint32_t)target;
}

uint32_t stepsToNextAlignedPosition() {
  if (selectedStepsPerCanRev == 0) return 0;
  if (posModRev == 0) return 0;
  return nextRunForward ? (selectedStepsPerCanRev - posModRev) : posModRev;
}

uint32_t remainingAlignedStopSteps() {
  if (!positionStopActive) return 0;
  if (selectedStepsPerCanRev == 0) return 0;

  // Fast path: clearly more than one rotation away from target — skip division entirely.
  if (stepsThisRun + selectedStepsPerCanRev < targetRunSteps)
    return targetRunSteps - stepsThisRun;

  uint32_t toAligned = stepsToNextAlignedPosition();
  uint32_t minRemaining = (stepsThisRun < targetRunSteps) ? (targetRunSteps - stepsThisRun) : 0;
  if (toAligned >= minRemaining) return toAligned;

  uint32_t extra = minRemaining - toAligned;
  uint32_t extraRotations = (extra + selectedStepsPerCanRev - 1) / selectedStepsPerCanRev;
  uint64_t remaining = (uint64_t)toAligned + ((uint64_t)extraRotations * selectedStepsPerCanRev);
  if (remaining > 0xFFFFFFFFULL) return 0xFFFFFFFFUL;
  return (uint32_t)remaining;
}

static inline void stepOnce() {
  digitalWrite(STEP_PIN, HIGH);
  delayMicroseconds(STEP_PULSE_US);
  digitalWrite(STEP_PIN, LOW);
}

static inline uint16_t lerp_u16(uint16_t a, uint16_t b, uint32_t num, uint32_t den) {
  if (den == 0) return b;
  int32_t diff = (int32_t)b - (int32_t)a;
  int32_t val  = (int32_t)a + (diff * (int32_t)num) / (int32_t)den;
  if (val < 1) val = 1;
  return (uint16_t)val;
}

// Initialize speed filter with a value
void initSpeedFilter(uint16_t initialSpeed) {
  speedAccumulator = (uint32_t)initialSpeed * SPEED_FILTER_SAMPLES;
  for (uint8_t i = 0; i < SPEED_FILTER_SAMPLES; i++) {
    speedHistory[i] = initialSpeed;
  }
  speedHistoryIndex = 0;
  speedHistoryFilled = true;
}

// Add sample to moving average filter - OPTIMIZED
uint16_t filterSpeed(uint16_t newSpeed) {
  // Subtract oldest value from accumulator
  speedAccumulator -= speedHistory[speedHistoryIndex];

  // Add new value
  speedHistory[speedHistoryIndex] = newSpeed;
  speedAccumulator += newSpeed;

  speedHistoryIndex = (speedHistoryIndex + 1) % SPEED_FILTER_SAMPLES;
  if (speedHistoryIndex == 0) speedHistoryFilled = true;

  // Return average
  return (uint16_t)(speedAccumulator / SPEED_FILTER_SAMPLES);
}

// Apply rate limiting to speed changes
uint16_t rateLimitSpeed(uint16_t target, uint16_t current, uint32_t dtMs) {
  if (dtMs == 0) return current;

  int32_t diff = (int32_t)target - (int32_t)current;
  int32_t maxChange = ((int32_t)MAX_SPEED_CHANGE_RATE * (int32_t)dtMs) / 1000;

  if (diff > maxChange) {
    return current + (uint16_t)maxChange;
  } else if (diff < -maxChange) {
    return current - (uint16_t)maxChange;
  } else {
    return target;
  }
}

// Update target speed from the SPEED setpoint during cruise (called periodically)
void updateTargetSpeed(uint32_t nowMs) {
  if (state != CRUISE) return;
  if (nowMs - lastSpeedReadMs < SPEED_READ_INTERVAL_MS) return;

  uint32_t dtMs = nowMs - lastSpeedReadMs;
  lastSpeedReadMs = nowMs;

  uint16_t rawSpeed = readSpeedSetpoint();

  // Apply moving average filter
  uint16_t filteredSpeed = filterSpeed(rawSpeed);

  // Apply rate limiting
  targetStepsPerSec = rateLimitSpeed(filteredSpeed, targetStepsPerSec, dtMs);
}

// Fault-pin state. Only loop() touches these. driverFaultMask: bit 0 = driver X, bit 1 = driver A; it stays set
// until the next run starts, so the page can show why the last run ended.
static uint8_t  driverFaultMask = 0;
static uint32_t faultPinArmMs = 0;
static uint32_t faultPinSinceUs[2] = { 0, 0 };
static bool     faultPinHigh[2] = { false, false };
static uint8_t  faultPinEver = 0;   // idle-pass latch, only for the bench readout on the page

void enableDrivers()  { digitalWrite(EN_PIN, LOW); faultPinArmMs = millis(); }
void disableDrivers() { digitalWrite(EN_PIN, HIGH); }

// ---- TMC2209 driver management (platform layer; nothing here touches motion logic) ----
//
// All UART traffic happens only while IDLE (setup(), the 1 s retry in loop(), and the check done when
// START is pressed while IDLE). TMCStepper uses blocking reads/delay() internally (a few ms per register,
// about 20 ms when a driver does not answer), which is fine there but must never run during a run.

// GSTAT bits
const uint8_t GSTAT_RESET   = 0x01;   // driver has reset since the flag was last cleared
const uint8_t GSTAT_DRV_ERR = 0x02;   // overtemperature or short circuit
const uint8_t GSTAT_UV_CP   = 0x04;   // charge-pump undervoltage

// GCONF bits (read back to verify the configuration)
const uint32_t GCONF_I_SCALE_ANALOG   = 1UL << 0;
const uint32_t GCONF_EN_SPREADCYCLE   = 1UL << 2;
const uint32_t GCONF_SHAFT            = 1UL << 3;
const uint32_t GCONF_PDN_DISABLE      = 1UL << 6;
const uint32_t GCONF_MSTEP_REG_SELECT = 1UL << 7;

TMC2209Stepper driverX(&Serial2, R_SENSE, DRIVER_ADDR_X);
TMC2209Stepper driverA(&Serial2, R_SENSE, DRIVER_ADDR_A);
TMC2209Stepper* const drivers[2] = { &driverX, &driverA };
const char* const driverNames[2] = { "X", "A" };
const uint8_t driverAddrs[2] = { DRIVER_ADDR_X, DRIVER_ADDR_A };
const bool driverInvertShaft[2] = { false, INVERT_SECOND_MOTOR };

bool driverConfigured[2] = { false, false };
DriverResult driverLastResult[2] = { DRV_UNKNOWN, DRV_UNKNOWN };   // what was last reported on Serial
DriverResult driverResult[2] = { DRV_NO_RESPONSE, DRV_NO_RESPONSE };
bool driversReady = false;             // both drivers configured and verified
uint32_t lastDriverTryMs = 0;

// Serial and UART are allowed only while idle and not in the pause inside a reverse.
static inline bool uartAllowed() {
  return state == IDLE && !reverseWaitActive && !reverseRestartPending;
}

static const char* driverResultText(DriverResult r) {
  switch (r) {
    case DRV_OK:            return "OK";
    case DRV_NO_RESPONSE:   return "no response (is 12 V on? check UART wiring and address)";
    case DRV_CONFIG_FAILED: return "configuration did not verify";
    case DRV_FAULT_FLAG:    return "fault flag (overtemp / short / undervoltage) cleared; try again";
    default:                return "unknown";
  }
}

// CHOPCONF.TBL field for a blank time in clock cycles (same mapping TMCStepper::blank_time() uses).
static uint8_t tblFromBlankTime(uint8_t clocks) {
  switch (clocks) {
    case 16: return 0;
    case 24: return 1;
    case 36: return 2;
    default: return 3;   // 54
  }
}

// Read back GCONF and CHOPCONF and compare with what configureDriver() writes.
static bool verifyDriverRegs(uint8_t i) {
  TMC2209Stepper& d = *drivers[i];
  uint32_t g = d.GCONF();
  uint32_t c = d.CHOPCONF();

  if ((g & GCONF_PDN_DISABLE) == 0) return false;
  if ((g & GCONF_MSTEP_REG_SELECT) == 0) return false;
  if ((g & GCONF_I_SCALE_ANALOG) != 0) return false;                         // current comes from UART, not VREF
  if (((g & GCONF_EN_SPREADCYCLE) != 0) == USE_STEALTHCHOP) return false;
  if (((g & GCONF_SHAFT) != 0) != driverInvertShaft[i]) return false;

  uint8_t toff = c & 0x0F;
  uint8_t tbl  = (c >> 15) & 0x03;
  uint8_t mres = (c >> 24) & 0x0F;
  bool intpol  = ((c >> 28) & 0x01) != 0;
  uint16_t microsteps = (mres <= 8) ? (uint16_t)(256U >> mres) : 0;
  if (toff != TMC_TOFF) return false;
  if (tbl != tblFromBlankTime(TMC_BLANK_TIME)) return false;
  if (microsteps != MICROSTEPS) return false;
  if (!intpol) return false;
  return true;
}

// TPWMTHRS for STEALTH_MAX_STEPS_PER_SEC. The driver switches StealthChop -> SpreadCycle when TSTEP < TPWMTHRS.
// TSTEP is the time between 1/256 microsteps in internal clock cycles (about 12 MHz), and one STEP pulse at
// MICROSTEPS = 8 is 32 of them: TPWMTHRS = 12,000,000 / (steps/s * 256 / MICROSTEPS). 7200 steps/s -> 52.
// The internal clock is approximate, so the real switch speed can differ by a few percent.
static uint32_t tpwmthrsValue() {
  if (STEALTH_MAX_STEPS_PER_SEC == 0) return 0;                          // SpreadCycle only (en_spreadCycle set)
  if (STEALTH_MAX_STEPS_PER_SEC >= SPEED_MAX_STEPS_PER_SEC) return 0;    // StealthChop at every speed
  const uint32_t microstepRate = (uint32_t)STEALTH_MAX_STEPS_PER_SEC * (256U / MICROSTEPS);
  return (12000000UL + microstepRate / 2) / microstepRate;
}

// Write the full configuration, clear the GSTAT flags, and confirm it took.
static bool configureDriver(uint8_t i) {
  TMC2209Stepper& d = *drivers[i];

  d.pdn_disable(true);               // PDN_UART pin is the UART line
  d.mstep_reg_select(true);          // microsteps from the MRES register, not the MS1/MS2 pins (which pick the address)
  d.I_scale_analog(false);           // run current from IRUN (UART), not the VREF pin
  d.en_spreadCycle(!USE_STEALTHCHOP);
  d.shaft(driverInvertShaft[i]);
  d.pwm_autoscale(true);
  d.TPWMTHRS(tpwmthrsValue());       // StealthChop -> SpreadCycle above STEALTH_MAX_STEPS_PER_SEC (0 = no switch-over)
  d.toff(TMC_TOFF);
  d.blank_time(TMC_BLANK_TIME);
  d.microsteps(MICROSTEPS);
  d.intpol(true);
  d.rms_current(TMC_RMS_CURRENT_MA, TMC_HOLD_MULTIPLIER);
  d.GSTAT(0x07);                     // clear reset / drv_err / uv_cp

  // IHOLD_IRUN and TPWMTHRS cannot be read back, so confirm that a write of each was accepted:
  // IFCNT counts good writes.
  uint8_t ifcntBefore = d.IFCNT();
  d.IHOLD_IRUN(d.IHOLD_IRUN());
  d.TPWMTHRS(tpwmthrsValue());
  uint8_t ifcntAfter = d.IFCNT();
  if ((uint8_t)(ifcntAfter - ifcntBefore) != 2) return false;

  if (!verifyDriverRegs(i)) return false;
  if ((d.GSTAT() & GSTAT_RESET) != 0) return false;
  return true;
}

// Make sure one driver is answering and configured; reconfigure it if it has reset or lost its settings.
static DriverResult ensureDriver(uint8_t i) {
  TMC2209Stepper& d = *drivers[i];

  if (d.test_connection() != 0) {
    driverConfigured[i] = false;
    return DRV_NO_RESPONSE;
  }

  uint8_t gstat = d.GSTAT();
  bool needConfig = !driverConfigured[i] || (gstat & GSTAT_RESET) != 0;
  if (!needConfig && !verifyDriverRegs(i)) needConfig = true;

  if (!needConfig && (gstat & (GSTAT_DRV_ERR | GSTAT_UV_CP)) != 0) {
    d.GSTAT(0x07);
    return DRV_FAULT_FLAG;   // refuse this run; the flags are now cleared, so the next START re-checks
  }

  if (needConfig) {
    driverConfigured[i] = false;
    if (!configureDriver(i)) return DRV_CONFIG_FAILED;
    driverConfigured[i] = true;
  }
  return DRV_OK;
}

// Check (and if needed configure) both drivers. EN is forced high unless both are good.
static void ensureAllDrivers() {
  bool allOk = true;
  for (uint8_t i = 0; i < 2; i++) {
    driverResult[i] = ensureDriver(i);
    if (driverResult[i] != DRV_OK) allOk = false;
  }
  driversReady = allOk;
  if (!driversReady) disableDrivers();
}

// Print driver status on Serial, only while idle. Quiet unless a result changed (or force is set).
static void reportDrivers(bool force) {
  if (!uartAllowed()) return;
  for (uint8_t i = 0; i < 2; i++) {
    if (!force && driverResult[i] == driverLastResult[i]) continue;
    driverLastResult[i] = driverResult[i];
    Serial.print("TMC2209 ");
    Serial.print(driverNames[i]);
    Serial.print(" (addr ");
    Serial.print(driverAddrs[i]);
    Serial.print("): ");
    Serial.println(driverResultText(driverResult[i]));
  }
}

// Called from loop() while IDLE: retry configuration about once a second until both drivers are good.
static void serviceDriversIdle(uint32_t nowMs) {
  if (driversReady) return;
  disableDrivers();
  if (nowMs - lastDriverTryMs < DRIVER_RETRY_MS) return;
  lastDriverTryMs = nowMs;
  ensureAllDrivers();
  reportDrivers(false);
  if (driversReady) Serial.println("Drivers ready.");
}

// Called when START is pressed while IDLE. Returns true if the run may begin.
static bool driversReadyForStart() {
  if (!driversReady) {
    Serial.println("START ignored: TMC2209 drivers are not configured (retrying every second).");
    return false;
  }
  ensureAllDrivers();   // reconfigures a driver that has reset; refuses the run if that fails
  if (!driversReady) {
    reportDrivers(true);
    Serial.println("START refused: TMC2209 driver check failed (retrying every second).");
    return false;
  }
  return true;
}

// ---- loop()-side bookkeeping for the web interface (core 1; no motion logic here) ----

static bool otaBlockStart = false;        // a firmware update is in progress: START is dropped, EN stays high
static Requests pendingReq = {};          // loop-owned latch of web requests, consumed at the v7 button places
static bool cancelRampDown = false;       // true from a STOP until the run is IDLE (loop-owned; REVERSE is dropped meanwhile)
static uint16_t lastCommandedRate = 0;    // rate returned by commandedRate() in the last stepping pass
static uint32_t lastPublishMs = 0;

// Timing diagnostic: largest gap between consecutive loop() passes during a run, and the peak commanded rate.
static bool diagRunActive = false;
static bool diagHavePrev = false;
static uint32_t diagPrevPassUs = 0;
static uint32_t diagMaxGapUs = 0;
static uint16_t diagPeakRate = 0;
static bool diagLastValid = false;
static uint32_t diagLastMaxGapUs = 0;
static uint16_t diagLastPeakRate = 0;

// ---- Driver register panel (read while idle only; shown on the web page) ----
const uint16_t DRIVER_DIAG_INTERVAL_MS = 1000;
const uint8_t TMC2209_VERSION = 0x21;
static DriverDiag driverDiag[2] = {};
static uint32_t lastDriverDiagMs = 0;
static bool driverDiagAfterRunPending = false;   // set by diagPass() when a run ends

static void readDriverDiag(uint8_t i, bool afterRun, uint32_t nowMs) {
  TMC2209Stepper& d = *drivers[i];
  DriverDiag r = {};
  r.afterRun = afterRun;
  r.readMs = nowMs;
  r.ioin = d.IOIN();
  bool ok = !d.CRCerror && (uint8_t)(r.ioin >> 24) == TMC2209_VERSION;
  if (ok) { r.gstat = d.GSTAT();      ok = !d.CRCerror; }
  if (ok) { r.drvStatus = d.DRV_STATUS(); ok = !d.CRCerror; }
  if (ok) { r.pwmAuto = d.PWM_AUTO(); ok = !d.CRCerror; }
  r.valid = ok;
  driverDiag[i] = r;

  // A driver that stopped answering, or reset since it was configured (12 V removed and restored, e.g. by the
  // E-stop), needs configuring again: hand it back to serviceDriversIdle(), which keeps EN high and retries.
  if (!ok) {
    driverResult[i] = DRV_NO_RESPONSE;
    driverConfigured[i] = false;
    driversReady = false;
  } else if ((r.gstat & GSTAT_RESET) != 0) {
    driverConfigured[i] = false;
    driversReady = false;
  }
}

// Called from loop() while IDLE, after serviceDriversIdle(). A driver that is known not to answer is skipped
// (serviceDriversIdle() is already probing it), so a missing 12 V does not cost a read timeout every second.
static void serviceDriverDiagIdle(uint32_t nowMs) {
  if (!uartAllowed() || otaBlockStart) return;
  bool afterRun = driverDiagAfterRunPending;
  if (!afterRun && nowMs - lastDriverDiagMs < DRIVER_DIAG_INTERVAL_MS) return;
  driverDiagAfterRunPending = false;
  lastDriverDiagMs = nowMs;
  for (uint8_t i = 0; i < 2; i++) {
    if (driverResult[i] == DRV_NO_RESPONSE) { driverDiag[i].valid = false; continue; }
    readDriverDiag(i, afterRun, nowMs);
  }
}

// Called at the top of every loop() pass. A run lasts from START until the final IDLE (the pause inside a
// reverse counts as part of the run). Reads micros() only; it does not touch any motion variable.
static void diagPass() {
  bool running = (state != IDLE) || reverseWaitActive;
  if (running) {
    uint32_t nowUs = micros();
    if (!diagRunActive) {
      diagRunActive = true;
      diagHavePrev = false;
      diagMaxGapUs = 0;
      diagPeakRate = 0;
    }
    if (diagHavePrev) {
      uint32_t gap = nowUs - diagPrevPassUs;
      if (gap > diagMaxGapUs) diagMaxGapUs = gap;
    }
    diagPrevPassUs = nowUs;
    diagHavePrev = true;
  } else if (diagRunActive) {
    diagRunActive = false;
    diagLastValid = true;
    diagLastMaxGapUs = diagMaxGapUs;
    diagLastPeakRate = diagPeakRate;
    driverDiagAfterRunPending = true;   // read the driver registers on the first idle pass
  }
}

static void pollRequests() {
  Requests n;
  takeRequests(n);
  otaBlockStart = n.otaActive;
  if (n.start) pendingReq.start = true;
  if (n.stop) pendingReq.stop = true;
  if (n.reverse) pendingReq.reverse = true;
  if (n.dirPending) {
    pendingReq.dirPending = true;
    pendingReq.dirForward = n.dirForward;
  }
}

// Publish the status snapshot, at most every STATUS_PUBLISH_MS. The snapshot is built outside the lock.
static void publishStatusIfDue(uint32_t nowMs) {
  if (nowMs - lastPublishMs < STATUS_PUBLISH_MS) return;
  lastPublishMs = nowMs;

  StatusSnapshot s;
  s.seq = statusSnap.seq + 1;   // only loop() writes statusSnap, so reading it here is safe
  s.state = (uint8_t)state;
  s.reversePause = reverseWaitActive;
  s.reversing = reverseRestartPending || reverseWaitActive;
  s.stopping = cancelRampDown;
  s.forward = nextRunForward;
  bool running = (state != IDLE) || reverseWaitActive;
  if (running) {
    s.canMode = (selectedCanDiameterUm == 0) ? CAN_TIME
              : (selectedCanDiameterUm == CAN_DIAMETER_SLIM_UM) ? CAN_SLIM : CAN_STANDARD;
  } else {
    s.canMode = canModeSetting();
  }
  s.speedSetpoint = readSpeedSetpoint();
  s.rate = (state == IDLE) ? 0 : lastCommandedRate;
  s.stepsThisRun = stepsThisRun;
  s.targetRunSteps = targetRunSteps;
  s.stepsPerCanRev = selectedStepsPerCanRev;
  s.positionStop = positionStopActive;
  s.driversReady = driversReady;
  s.driverResult[0] = (uint8_t)driverResult[0];
  s.driverResult[1] = (uint8_t)driverResult[1];
  s.driverFault = driverFaultMask;
  s.faultPinNow = FAULT_PINS_WIRED ? (uint8_t)((digitalRead(FAULT_PIN_X) ? 1U : 0U) | (digitalRead(FAULT_PIN_A) ? 2U : 0U)) : 0;
  s.faultPinEver = faultPinEver;
  s.diagValid = diagLastValid;
  s.diagMaxGapUs = diagLastMaxGapUs;
  s.diagPeakRate = diagLastPeakRate;
  s.drv[0] = driverDiag[0];
  s.drv[1] = driverDiag[1];

  portENTER_CRITICAL(&sharedMux);
  statusSnap = s;
  portEXIT_CRITICAL(&sharedMux);
}

// Print the network mode / IP / URL once, only while idle (Serial is never used during a run).
static void reportNetworkIdle() {
  if (!uartAllowed()) return;
  NetInfo n;
  portENTER_CRITICAL(&sharedMux);
  n = netInfo;
  portEXIT_CRITICAL(&sharedMux);
  if (!n.ready || n.printed) return;

  if (n.staFailed) Serial.println("Wi-Fi: could not join the home network within 10 s; using SoftAP instead.");
  Serial.print("Wi-Fi mode: ");
  Serial.print(n.stationMode ? "station (home network)" : "SoftAP");
  Serial.print(", SSID: ");
  Serial.println(n.ssid);
  Serial.print("IP: ");
  Serial.println(n.ip);
  Serial.print("Web page: http://");
  Serial.print(MDNS_HOSTNAME);
  Serial.print(".local  or  http://");
  Serial.println(n.ip);

  portENTER_CRITICAL(&sharedMux);
  netInfo.printed = true;
  portEXIT_CRITICAL(&sharedMux);
}

// Returns the instantaneous commanded rate *for the current state* without changing state.
uint16_t instantaneousRateNow(uint32_t nowMs) {
  switch (state) {
    case RAMP_UP: {
      uint32_t t = nowMs - phaseStartMs;
      if (t >= activeRampMs) return targetStepsPerSec;
      return lerp_u16(MIN_STEPS_PER_SEC, targetStepsPerSec, t, activeRampMs);
    }
    case CRUISE:
      return targetStepsPerSec;

    case RAMP_DOWN: {
      // ramp from rampDownStartRate -> MIN over activeRampMs
      uint32_t t = nowMs - phaseStartMs;
      if (t >= activeRampMs) return 0;
      return lerp_u16(MIN_STEPS_PER_SEC, rampDownStartRate, (activeRampMs - t), activeRampMs);
    }

    case IDLE:
    default:
      return 0;
  }
}

void beginRun() {
  targetStepsPerSec = readSpeedSetpoint();
  plannedRunMs = readRuntimeSetpoint();
  selectedCanDiameterUm = selectedCanDiameterFromSetting();
  activeRampMs = (selectedCanDiameterUm == CAN_DIAMETER_SLIM_UM) ? RAMP_MS_SLIM : RAMP_MS;
  if (selectedCanDiameterUm == 0) {
    selectedStepsPerCanRev = 0;
    targetRunSteps = 0;
    positionStopActive = false;
  } else {
    selectedStepsPerCanRev = stepsPerCanRev(selectedCanDiameterUm);
    targetRunSteps = alignedTargetSteps(targetStepsPerSec, plannedRunMs, selectedStepsPerCanRev);
    positionStopActive = true;
  }
  stepsThisRun = 0;
  driverFaultMask = 0;
  faultPinHigh[0] = faultPinHigh[1] = false;
  positionSteps = 0;
  posModRev = 0;
  aligningToPositionStop = false;

  // Initialize speed filter with starting speed
  initSpeedFilter(targetStepsPerSec);

  digitalWrite(DIR_PIN, nextRunForward ? HIGH : LOW);

  enableDrivers();

  runStartMs = millis();
  phaseStartMs = runStartMs;
  lastMicros = micros();
  lastSpeedReadMs = runStartMs;
  accumUnits = 0;

  state = RAMP_UP;
}

// After a reverse, the next aligned stop can be closer than a full ramp up + ramp down.
// Add whole can rotations to the target until there is room for both, so the planned stop
// still lands on a whole rotation of the original START position but never mid-ramp.
// Ramp-down room assumes the SPEED setting may be raised to maximum before the stop.
void ensureRampRoomAfterReverse() {
  if (!positionStopActive || selectedStepsPerCanRev == 0) return;

  uint32_t needed = rampStepEstimate(targetStepsPerSec) + rampStepEstimate(SPEED_MAX_STEPS_PER_SEC);
  while (remainingAlignedStopSteps() < needed) {
    targetRunSteps += selectedStepsPerCanRev;
  }
}

void resumeRunAfterReverse() {
  ensureRampRoomAfterReverse();

  digitalWrite(DIR_PIN, nextRunForward ? HIGH : LOW);

  enableDrivers();

  uint32_t nowMs = millis();
  phaseStartMs = nowMs;
  lastMicros = micros();
  lastSpeedReadMs = nowMs;
  accumUnits = 0;

  state = RAMP_UP;
}

void beginRampDownFromCurrent(bool alignToTarget = false, bool preservePositionStop = false) {
  if (state == IDLE) return;

  uint32_t nowMs = millis();
  uint16_t current = instantaneousRateNow(nowMs);

  // Make sure we don't start below MIN (keeps ramp math sensible)
  if (current < MIN_STEPS_PER_SEC) current = MIN_STEPS_PER_SEC;

  rampDownStartRate = current;
  state = RAMP_DOWN;
  phaseStartMs = nowMs;
  aligningToPositionStop = alignToTarget;
  if (!alignToTarget && !preservePositionStop) positionStopActive = false;
}

void endRun(bool preservePositionStop = false) {
  disableDrivers();   // comment out if you want hold torque
  state = IDLE;
  if (!preservePositionStop) positionStopActive = false;
  aligningToPositionStop = false;
}

// Advances state machine and returns commanded rate for this moment.
// This may transition from RAMP_UP->CRUISE or CRUISE->RAMP_DOWN automatically.
uint16_t commandedRate() {
  uint32_t nowMs = millis();

  switch (state) {
    case RAMP_UP: {
      uint32_t t = nowMs - phaseStartMs;
      if (t >= activeRampMs) {
        state = CRUISE;
        phaseStartMs = nowMs;
        lastSpeedReadMs = nowMs;  // Reset speed read timer
        return targetStepsPerSec;
      }
      return lerp_u16(MIN_STEPS_PER_SEC, targetStepsPerSec, t, activeRampMs);
    }

    case CRUISE: {
      updateTargetSpeed(nowMs);

      // Gate on step count first — avoids any division overhead during the vast majority of the run.
      // The gate must never be smaller than the ramp-down distance (MAX_RAMP_STEPS covers every speed/ramp).
      if (positionStopActive && stepsThisRun + MAX_RAMP_STEPS >= targetRunSteps) {
        uint32_t remaining = remainingAlignedStopSteps();
        if (remaining <= rampStepEstimate(targetStepsPerSec)) {
          beginRampDownFromCurrent(remaining > 0);
          // If the SPEED setting was raised since the last check, ramping down from the new rate needs
          // more distance than is left. Start from the highest rate that fits instead (inverse of
          // rampStepEstimate()); this is a step down of at most 300 steps/s.
          if (remaining > 0 && rampStepEstimate(rampDownStartRate) > remaining) {
            uint32_t fit = (remaining * 2000UL) / activeRampMs;
            fit = (fit > 2UL * MIN_STEPS_PER_SEC) ? (fit - MIN_STEPS_PER_SEC) : MIN_STEPS_PER_SEC;
            if (fit < rampDownStartRate) rampDownStartRate = (uint16_t)fit;
          }
          return rampDownStartRate;
        }
      } else if (!positionStopActive) {
        // Time-based CAN SIZE: stop by elapsed time, same as v5
        uint32_t elapsed = nowMs - runStartMs;
        uint32_t cruiseUntil = (plannedRunMs > activeRampMs) ? (plannedRunMs - activeRampMs) : 0;
        if (elapsed >= cruiseUntil) {
          beginRampDownFromCurrent(false);
          return targetStepsPerSec;
        }
      }

      return targetStepsPerSec;
    }

    case RAMP_DOWN: {
      uint32_t t = nowMs - phaseStartMs;
      if (aligningToPositionStop && stepsThisRun >= targetRunSteps && posModRev == 0) {
        endRun();
        return 0;
      }
      if (aligningToPositionStop && t >= activeRampMs) {
        return MIN_STEPS_PER_SEC;
      }
      if (t >= activeRampMs) {
        endRun(reverseRestartPending);
        return 0;
      }
      return lerp_u16(MIN_STEPS_PER_SEC, rampDownStartRate, (activeRampMs - t), activeRampMs);
    }

    case IDLE:
    default:
      return 0;
  }
}

// ===== Wi-Fi + web server: FreeRTOS task pinned to core 0 =====
//
// Rules for everything below this line down to setup():
//  - it runs on core 0 only (webTask), except loadSettings() which setup() calls before any motion
//  - it never touches motion variables, Serial, Serial2, the TMC2209 drivers or the EN/STEP/DIR pins
//  - it talks to loop() only through the web*() functions of the shared-state section
//  - it writes flash (Preferences) only while the snapshot says IDLE (see serviceSettingsSave())

static_assert(sizeof(WIFI_AP_PASSWORD) - 1 >= 8 && sizeof(WIFI_AP_PASSWORD) - 1 <= 63,
              "WIFI_AP_PASSWORD must be 8..63 characters (WPA2)");
#if OTA_COMPILED
// Declared here, after all types: Arduino inserts its function prototypes above the first function in the file.
constexpr bool otaStrEq(const char *a, const char *b) {
  return (*a == *b) && (*a == '\0' || otaStrEq(a + 1, b + 1));
}
static_assert(!otaStrEq(WIFI_AP_PASSWORD, "change-me-please"),
              "OTA is enabled but WIFI_AP_PASSWORD is still the example text: set your own in wifi_secrets.h");
#endif

const uint16_t DEFAULT_SPEED = 2000;
const uint32_t DEFAULT_RUNTIME_MS = 8000;
const uint32_t SAVE_DELAY_MS = 2000;            // quiet time after the last change before flash is written
const uint32_t SAVE_AFTER_START_BLOCK_MS = 1500; // never write flash this soon after a START request
const char* const PREFS_NAMESPACE = "canroller";

static WebServer server(80);
static bool netStationMode = false;
static char netSsid[33] = "";
static char netIp[16] = "";
static uint8_t webCoreId = 255;
static bool otaEnabled = false;   // OTA routes registered (credentials usable); web task only

// Settings last written to flash (web task only)
static uint16_t savedSpeed = DEFAULT_SPEED;
static uint32_t savedRuntimeMs = DEFAULT_RUNTIME_MS;
static uint8_t savedCan = CAN_STANDARD;
static bool savedForward = true;
// Last values seen by serviceSettingsSave(), used to time the quiet period
static uint16_t obsSpeed = DEFAULT_SPEED;
static uint32_t obsRuntimeMs = DEFAULT_RUNTIME_MS;
static uint8_t obsCan = CAN_STANDARD;
static bool obsForward = true;
static uint32_t lastChangeMs = 0;
static uint32_t lastStartRequestMs = 0;
static bool startRequestedEver = false;

static uint16_t clampSpeed(long v) {
  if (v < SPEED_MIN_STEPS_PER_SEC) return SPEED_MIN_STEPS_PER_SEC;
  if (v > SPEED_MAX_STEPS_PER_SEC) return SPEED_MAX_STEPS_PER_SEC;
  return (uint16_t)v;
}
static uint32_t clampRuntimeMs(long v) {
  if (v < (long)MIN_RUNTIME_MS) return MIN_RUNTIME_MS;
  if (v > (long)MAX_RUNTIME_MS) return MAX_RUNTIME_MS;
  return (uint32_t)v;
}

// Called from setup() BEFORE webTask exists and before any motion, so nothing else is running yet.
// Restores speed, runtime and can size into webCtl and returns the saved direction.
static bool loadSettings() {
  Preferences prefs;
  uint16_t speed = DEFAULT_SPEED;
  uint32_t runtimeMs = DEFAULT_RUNTIME_MS;
  uint8_t can = CAN_STANDARD;
  bool forward = true;
  if (prefs.begin(PREFS_NAMESPACE, true)) {
    speed = clampSpeed(prefs.getUShort("speed", DEFAULT_SPEED));
    runtimeMs = clampRuntimeMs((long)prefs.getUInt("runtime", DEFAULT_RUNTIME_MS));
    can = prefs.getUChar("can", CAN_STANDARD);
    if (can > CAN_TIME) can = CAN_STANDARD;
    forward = prefs.getBool("fwd", true);
    prefs.end();
  }
  webPutSettings(&speed, &runtimeMs, &can);
  savedSpeed = obsSpeed = speed;
  savedRuntimeMs = obsRuntimeMs = runtimeMs;
  savedCan = obsCan = can;
  savedForward = obsForward = forward;
  return forward;
}

// Save speed, runtime, can size and direction, only while IDLE (never during a run or the reverse pause),
// SAVE_DELAY_MS after the last change, and never right after a START request. A flash write stalls the
// cache on both cores, so it must not be possible during a run: runs only begin from a START request,
// which comes through this same task, and the snapshot is checked here.
static void serviceSettingsSave(uint32_t nowMs) {
  StatusSnapshot snap;
  webGetStatus(snap);
  uint16_t speed;
  uint32_t runtimeMs;
  uint8_t can;
  webGetSettings(speed, runtimeMs, can);
  bool forward = snap.forward;   // the direction is owned by loop(); a reverse during a run flips it

  if (snap.seq == 0) return;     // nothing published yet
  if (speed != obsSpeed || runtimeMs != obsRuntimeMs || can != obsCan || forward != obsForward) {
    obsSpeed = speed;
    obsRuntimeMs = runtimeMs;
    obsCan = can;
    obsForward = forward;
    lastChangeMs = nowMs;
  }
  bool dirty = speed != savedSpeed || runtimeMs != savedRuntimeMs || can != savedCan || forward != savedForward;
  if (!dirty) return;

  bool idle = snap.state == IDLE && !snap.reversePause && !snap.reversing;
  if (!idle) return;
  if (webOtaActive()) return;   // an update is writing flash
  if (nowMs - lastChangeMs < SAVE_DELAY_MS) return;
  if (startRequestedEver && nowMs - lastStartRequestMs < SAVE_AFTER_START_BLOCK_MS) return;

  Preferences prefs;
  if (prefs.begin(PREFS_NAMESPACE, false)) {
    prefs.putUShort("speed", speed);
    prefs.putUInt("runtime", runtimeMs);
    prefs.putUChar("can", can);
    prefs.putBool("fwd", forward);
    prefs.end();
  }
  savedSpeed = speed;
  savedRuntimeMs = runtimeMs;
  savedCan = can;
  savedForward = forward;
}

// Bring the network up from inside webTask so the Wi-Fi interrupts are allocated on core 0.
// Station credentials (wifi_secrets.h) are tried for STA_CONNECT_TIMEOUT_MS, then SoftAP is used.
static void startNetwork() {
  NetInfo n = {};
  bool haveSta = (WIFI_STA_SSID)[0] != '\0';
  bool connected = false;

  if (haveSta) {
    WiFi.mode(WIFI_STA);
    WiFi.setHostname(MDNS_HOSTNAME);
    WiFi.begin(WIFI_STA_SSID, WIFI_STA_PASSWORD);
    uint32_t t0 = millis();
    while (WiFi.status() != WL_CONNECTED && millis() - t0 < STA_CONNECT_TIMEOUT_MS) {
      vTaskDelay(pdMS_TO_TICKS(100));
    }
    connected = WiFi.status() == WL_CONNECTED;
    if (!connected) {
      WiFi.disconnect(true, false);
      n.staFailed = true;
    }
  }

  if (connected) {
    netStationMode = true;
    snprintf(netSsid, sizeof(netSsid), "%s", WIFI_STA_SSID);
    snprintf(netIp, sizeof(netIp), "%s", WiFi.localIP().toString().c_str());
  } else {
    WiFi.mode(WIFI_AP);
    WiFi.softAP(AP_SSID, WIFI_AP_PASSWORD);
    netStationMode = false;
    snprintf(netSsid, sizeof(netSsid), "%s", AP_SSID);
    snprintf(netIp, sizeof(netIp), "%s", WiFi.softAPIP().toString().c_str());
  }
  WiFi.setSleep(false);   // modem sleep adds up to a few hundred ms of latency to the page

  if (MDNS.begin(MDNS_HOSTNAME)) MDNS.addService("http", "tcp", 80);

  n.ready = true;
  n.stationMode = netStationMode;
  snprintf(n.ssid, sizeof(n.ssid), "%s", netSsid);
  snprintf(n.ip, sizeof(n.ip), "%s", netIp);
  webPublishNet(n);
}

static void registerRoutes();   // defined with the endpoints
static void startOta();         // defined with the endpoints (OTA guard needs snapIdle())
static void serviceOta(uint32_t nowMs);

static void webTask(void *) {
  webCoreId = (uint8_t)xPortGetCoreID();
  startNetwork();
  registerRoutes();
  startOta();
  server.begin();

  uint32_t lastSaveCheckMs = 0;
  for (;;) {
    server.handleClient();
    uint32_t nowMs = millis();
    serviceOta(nowMs);
    if (nowMs - lastSaveCheckMs >= 100) {
      lastSaveCheckMs = nowMs;
      serviceSettingsSave(nowMs);
    }
    vTaskDelay(pdMS_TO_TICKS(2));
  }
}

// ---- The web page: one self-contained document, no external resources, stored in flash ----
static const char PAGE_HTML[] PROGMEM = R"HTML(<!DOCTYPE html>
<html lang="en"><head><meta charset="utf-8">
<meta name="viewport" content="width=device-width,initial-scale=1,user-scalable=no">
<title>Can Roller</title>
<style>
*{box-sizing:border-box;-webkit-tap-highlight-color:transparent}
body{margin:0;padding:12px;font-family:-apple-system,Segoe UI,Roboto,sans-serif;background:#14171c;color:#e8eaed;max-width:560px;margin:0 auto}
h1{font-size:20px;margin:4px 0 10px}
.card{background:#1f242c;border-radius:12px;padding:14px;margin-bottom:12px}
.row{display:flex;gap:10px}
button{flex:1;min-height:64px;border:0;border-radius:12px;font-size:20px;font-weight:700;color:#fff;background:#3a4452;touch-action:manipulation}
button:disabled{opacity:.3}
#start{background:#1e8e3e}#stop{background:#d93025}#rev{background:#e37400}
.seg button{min-height:52px;font-size:16px;font-weight:600}
.seg button.on{background:#1a73e8}
.lbl{display:flex;justify-content:space-between;align-items:baseline;margin:2px 0 8px;font-size:15px;color:#9aa0a6}
.lbl b{font-size:22px;color:#e8eaed}
input[type=range]{width:100%;height:44px;margin:0 0 6px}
#state{display:inline-block;padding:4px 12px;border-radius:14px;background:#3a4452;font-weight:700}
#msg{min-height:22px;margin:8px 2px 0;font-size:15px;color:#f28b82}
#msg.good{color:#81c995}
table{width:100%;border-collapse:collapse;font-size:15px}
td{padding:4px 0;border-bottom:1px solid #2c333d}td+td{text-align:right}
.sub{font-size:13px;color:#9aa0a6;margin-top:6px}
</style></head><body>
<h1>Can Roller <span id="state">...</span></h1>

<div class="card">
<div class="row"><button id="start" disabled>START</button><button id="stop" disabled>STOP</button></div>
<div class="row" style="margin-top:10px"><button id="rev" disabled>REVERSE NOW</button></div>
<div id="msg"></div>
</div>

<div class="card">
<div class="lbl"><span>SPEED</span><b><span id="spdv">-</span> steps/s</b></div>
<input type="range" id="spd" min="1000" max="7000" step="50" value="2000">
<div class="sub" id="rpm">-</div>
<div class="lbl" style="margin-top:14px"><span>RUNTIME (next run)</span><b><span id="rtv">-</span> s</b></div>
<input type="range" id="rt" min="3" max="10" step="0.5" value="8">
</div>

<div class="card">
<div class="lbl"><span>CAN SIZE (next run)</span></div>
<div class="row seg" id="can">
<button data-v="standard">Standard 400 ml</button><button data-v="slim">Slim 250 ml</button><button data-v="time">Time-based</button>
</div>
<div class="lbl" style="margin-top:14px"><span>DIRECTION (idle only)</span></div>
<div class="row seg" id="dir"><button data-v="fwd">Forward</button><button data-v="rev">Reverse</button></div>
</div>

<div class="card"><table>
<tr><td>State</td><td id="s_state">-</td></tr>
<tr><td>Direction</td><td id="s_dir">-</td></tr>
<tr><td>Can rotations (done / planned)</td><td id="s_rot">-</td></tr>
<tr><td>Current rate</td><td id="s_rate">-</td></tr>
<tr><td>Wi-Fi</td><td id="s_net">-</td></tr>
<tr><td>Driver fault pins (DIAG)</td><td id="s_fault">-</td></tr>
<tr><td>DIAG GPIO 34 / 35 level (now, seen high since boot)</td><td id="s_pins">-</td></tr>
<tr><td>Last run: largest loop gap</td><td id="s_gap">-</td></tr>
<tr><td>Last run: peak rate</td><td id="s_peak">-</td></tr>
</table>
<div class="sub" id="otaRow" style="display:none"><a id="otaLink" href="/update" style="color:#8ab4f8">Firmware update</a></div></div>

<div class="card"><div class="lbl"><span>DRIVERS (registers read while idle)</span></div><table>
<tr><td></td><td><b>X</b></td><td><b>A</b></td></tr>
<tr><td>Status</td><td id="dx_st">-</td><td id="da_st">-</td></tr>
<tr><td>Reading</td><td id="dx_age">-</td><td id="da_age">-</td></tr>
<tr><td>Temperature</td><td id="dx_t">-</td><td id="da_t">-</td></tr>
<tr><td>Faults</td><td id="dx_f">-</td><td id="da_f">-</td></tr>
<tr><td>EN pin</td><td id="dx_en">-</td><td id="da_en">-</td></tr>
<tr><td>Address (MS1/MS2)</td><td id="dx_ad">-</td><td id="da_ad">-</td></tr>
<tr><td>DIAG / DIR pins</td><td id="dx_p">-</td><td id="da_p">-</td></tr>
<tr><td>StealthChop tuning</td><td id="dx_pw">-</td><td id="da_pw">-</td></tr>
<tr><td>Chip version</td><td id="dx_v">-</td><td id="da_v">-</td></tr>
</table><div class="sub">Read about once a second while idle and straight after each run; never during a run.</div></div>

<script>
var $=function(i){return document.getElementById(i)};
var S=null,hold={},lastSend={},timers={},fails=0;
function holdOn(k,ms){hold[k]=Date.now()+(ms||900)}
function held(k){return hold[k]&&Date.now()<hold[k]}
function msg(t,good){var m=$('msg');m.textContent=t||'';m.className=good?'good':''}
function post(path,p){
  var c=new AbortController(),t=setTimeout(function(){c.abort()},3000);
  return fetch(path,{method:'POST',headers:{'Content-Type':'application/x-www-form-urlencoded','X-CanRoller':'1'},body:new URLSearchParams(p||{}),signal:c.signal})
    .then(function(r){clearTimeout(t);return r.json()})
    .then(function(j){if(!j.ok)msg(j.error||'Request failed');else msg('');return j})
    .catch(function(){clearTimeout(t);msg('No connection to the Can Roller');return {ok:false}});
}
function sendThrottled(key,params){
  var now=Date.now(),wait=100-(now-(lastSend[key]||0));
  clearTimeout(timers[key]);
  if(wait<=0){lastSend[key]=now;post('/settings',params())}
  else timers[key]=setTimeout(function(){lastSend[key]=Date.now();post('/settings',params())},wait);
}
function sendNow(key,params){clearTimeout(timers[key]);lastSend[key]=Date.now();post('/settings',params())}
function stepsPerRev(){
  if(!S)return 0;
  var c=S.busy?S.run_can:S.can;
  return c==='slim'?S.steps_rev_slim:c==='standard'?S.steps_rev_standard:0;
}
function showRpm(){
  var v=+$('spd').value,s=stepsPerRev();
  $('spdv').textContent=v;
  $('rpm').textContent=s?('Can: '+(v/s*60).toFixed(1)+' RPM ('+(s/v).toFixed(2)+' s per rev)'):'Can RPM: n/a in time-based mode';
}
function seg(id,val,enabled){
  var bs=$(id).getElementsByTagName('button');
  for(var i=0;i<bs.length;i++){bs[i].className=bs[i].getAttribute('data-v')===val?'on':'';bs[i].disabled=!enabled}
}
function render(){
  var s=S;
  $('state').textContent=s.pause?'REVERSING':s.state;
  if(!held('spd')){$('spd').value=s.speed}
  if(!held('rt')){$('rt').value=s.runtime_ms/1000;$('rtv').textContent=(s.runtime_ms/1000).toFixed(1)}
  showRpm();
  if(!held('can'))seg('can',s.can,true);
  if(!held('dir'))seg('dir',s.dir,s.can_dir);
  $('start').disabled=!s.can_start;$('stop').disabled=!s.can_stop;$('rev').disabled=!s.can_reverse;
  $('s_state').textContent=s.pause?'reverse pause':s.state;
  $('s_dir').textContent=s.dir==='fwd'?'forward':'reverse';
  $('s_rot').textContent=s.busy?(s.rot_planned>=0?s.rot_done.toFixed(2)+' / '+s.rot_planned.toFixed(2):s.rot_done.toFixed(2)+' / time-based'):'-';
  $('s_rate').textContent=s.rate+' steps/s';
  regs('dx',s.drv_x,s.regs_x,0);regs('da',s.drv_a,s.regs_a,1);
  $('s_net').textContent=s.net_mode+' '+s.net_ssid+'  '+s.net_ip;
  $('s_fault').textContent=!s.fault_pins?'not wired':s.fault?('FAULT: driver '+(s.fault===3?'X and A':s.fault===1?'X':'A')+' stopped the last run'):'none';
  $('s_pins').textContent=!s.fault_pins?'not wired':'X '+(s.pin_now&1)+' ('+(s.pin_ever&1?'seen high':'never')+'), A '+((s.pin_now>>1)&1)+' ('+(s.pin_ever&2?'seen high':'never')+')';
  $('s_gap').textContent=s.diag_valid?s.diag_gap_us+' us':'no run yet';
  $('otaRow').style.display=s.ota_enabled?'block':'none';
  if(s.ota_active)$('state').textContent='UPDATING';
  $('s_peak').textContent=s.diag_valid?s.diag_peak+' steps/s':'no run yet';
}
function regs(p,st,r,addr){
  var set=function(k,t){$(p+'_'+k).textContent=t};
  set('st',st);
  if(!r||!r.ok){['age','t','f','en','ad','p','pw','v'].forEach(function(k){set(k,'-')});return}
  set('age',r.age_s+' s ago'+(r.after_run?' (after run)':''));
  set('t',r.ot?'OVERTEMP':r.temp?'\u2265 '+r.temp+' \u00b0C':r.otpw?'pre-warning':'below 120 \u00b0C');
  var f=[];
  if(r.s2ga)f.push('coil A short to GND');if(r.s2gb)f.push('coil B short to GND');
  if(r.s2vsa)f.push('coil A short to VM');if(r.s2vsb)f.push('coil B short to VM');
  if(r.drv_err)f.push('driver error');if(r.uv_cp)f.push('charge pump undervoltage');
  if(r.reset)f.push('reset since setup');
  set('f',f.length?f.join(', '):'none');
  set('en',r.enn?'high (disabled)':'LOW (enabled)');
  var a=r.ms1+2*r.ms2;set('ad',a+(a===addr?'':' (expected '+addr+')'));
  set('p','DIAG '+r.diag+', DIR '+r.dirpin);
  set('pw','offset '+r.ofs+', gradient '+r.grad);
  set('v','0x'+r.ver.toString(16));
}
function offline(){
  $('state').textContent='OFFLINE';
  $('start').disabled=$('stop').disabled=$('rev').disabled=true;
}
function poll(){
  var c=new AbortController(),t=setTimeout(function(){c.abort()},2000);
  fetch('/status',{signal:c.signal,cache:'no-store'}).then(function(r){return r.json()}).then(function(j){
    clearTimeout(t);fails=0;S=j;render();
  }).catch(function(){clearTimeout(t);if(++fails>=2)offline()}).then(function(){setTimeout(poll,300)});
}
$('spd').addEventListener('input',function(){
  holdOn('spd',1200);showRpm();
  sendThrottled('spd',function(){return {speed:$('spd').value}});
});
$('spd').addEventListener('change',function(){holdOn('spd',900);sendNow('spd',{speed:$('spd').value})});
$('rt').addEventListener('input',function(){
  holdOn('rt',1200);$('rtv').textContent=(+$('rt').value).toFixed(1);
  sendThrottled('rt',function(){return {runtime:Math.round($('rt').value*1000)}});
});
$('rt').addEventListener('change',function(){holdOn('rt',900);sendNow('rt',{runtime:Math.round($('rt').value*1000)})});
function segClick(id,name){
  $(id).addEventListener('click',function(e){
    var v=e.target.getAttribute&&e.target.getAttribute('data-v');if(!v||e.target.disabled)return;
    holdOn(id,900);seg(id,v,true);var p={};p[name]=v;post('/settings',p);
  });
}
segClick('can','can');segClick('dir','dir');
$('start').addEventListener('click',function(){post('/start')});
$('stop').addEventListener('click',function(){post('/stop')});
$('rev').addEventListener('click',function(){post('/reverse')});
poll();
</script></body></html>)HTML";

// ---- Endpoints ----

static const char* runStateName(uint8_t s) {
  switch (s) {
    case RAMP_UP:   return "RAMP_UP";
    case CRUISE:    return "CRUISE";
    case RAMP_DOWN: return "RAMP_DOWN";
    default:        return "IDLE";
  }
}
static const char* canModeName(uint8_t m) {
  return m == CAN_SLIM ? "slim" : (m == CAN_TIME ? "time" : "standard");
}
static const char* driverShortText(uint8_t r) {
  switch (r) {
    case DRV_OK:            return "OK";
    case DRV_NO_RESPONSE:   return "no response";
    case DRV_CONFIG_FAILED: return "config failed";
    case DRV_FAULT_FLAG:    return "fault flag";
    default:                return "unknown";
  }
}

static void sendJson(int code, const char *body) {
  server.sendHeader("Cache-Control", "no-store");
  server.send(code, "application/json", body);
}
static void sendError(int code, const char *message) {
  char buf[200];
  snprintf(buf, sizeof(buf), "{\"ok\":false,\"error\":\"%s\"}", message);
  sendJson(code, buf);
}

// "idle" for the page: no run, no reverse pause. Before the first snapshot nothing is allowed.
static bool snapIdle(const StatusSnapshot &s) {
  return s.seq != 0 && s.state == IDLE && !s.reversePause && !s.reversing;
}

// One driver's register reading as JSON (decoded here, on the web side, from the raw registers in the snapshot).
// Bits: IOIN enn0 ms1 2 ms2 3 diag4 pdn_uart6 step7 spread_en8 dir9 version24-31; DRV_STATUS otpw0 ot1 s2ga2
// s2gb3 s2vsa4 s2vsb5 t120 8 t143 9 t150 10 t157 11; PWM_AUTO ofs0-7 grad16-23; GSTAT reset0 drv_err1 uv_cp2.
// Open-load flags (ola/olb) are left out: they are only meaningful while moving in SpreadCycle.
static int driverDiagJson(char *out, size_t n, const DriverDiag &d, uint32_t nowMs) {
  if (!d.valid) return snprintf(out, n, "{\"ok\":false}");
  auto b = [](uint32_t v, uint8_t bit) { return (unsigned)((v >> bit) & 1U); };
  const uint32_t io = d.ioin, ds = d.drvStatus;
  unsigned temp = b(ds, 11) ? 157 : b(ds, 10) ? 150 : b(ds, 9) ? 143 : b(ds, 8) ? 120 : 0;   // highest flag set
  return snprintf(out, n,
    "{\"ok\":true,\"after_run\":%u,\"age_s\":%lu,\"ver\":%u,"
    "\"temp\":%u,\"otpw\":%u,\"ot\":%u,\"s2ga\":%u,\"s2gb\":%u,\"s2vsa\":%u,\"s2vsb\":%u,"
    "\"reset\":%u,\"drv_err\":%u,\"uv_cp\":%u,"
    "\"enn\":%u,\"ms1\":%u,\"ms2\":%u,\"diag\":%u,\"pdn\":%u,\"step\":%u,\"spread\":%u,\"dirpin\":%u,"
    "\"ofs\":%u,\"grad\":%u}",
    d.afterRun ? 1U : 0U, (unsigned long)((nowMs - d.readMs) / 1000UL), (unsigned)(io >> 24),
    temp, b(ds, 0), b(ds, 1), b(ds, 2), b(ds, 3), b(ds, 4), b(ds, 5),
    b(d.gstat, 0), b(d.gstat, 1), b(d.gstat, 2),
    b(io, 0), b(io, 2), b(io, 3), b(io, 4), b(io, 6), b(io, 7), b(io, 8), b(io, 9),
    (unsigned)(d.pwmAuto & 0xFF), (unsigned)((d.pwmAuto >> 16) & 0xFF));
}

static void sendStatus(bool ok) {
  StatusSnapshot s;
  webGetStatus(s);
  uint16_t speed;
  uint32_t runtimeMs;
  uint8_t can;
  webGetSettings(speed, runtimeMs, can);

  bool idle = snapIdle(s);
  bool busy = s.seq != 0 && !idle;
  bool canStart = idle && s.driversReady;
  bool canStop = s.seq != 0 && (s.state != IDLE || s.reversePause);
  bool canReverse = s.seq != 0 && s.state != IDLE && !s.reversing && !s.stopping;
  float rotDone = s.stepsPerCanRev ? (float)s.stepsThisRun / (float)s.stepsPerCanRev : 0.0f;
  float rotPlanned = (s.stepsPerCanRev && s.positionStop) ? (float)s.targetRunSteps / (float)s.stepsPerCanRev : -1.0f;

  static char buf[2048];   // web task only; static keeps it off the task stack
  int len = snprintf(buf, sizeof(buf),
    "{\"ok\":%s,\"state\":\"%s\",\"busy\":%s,\"pause\":%s,\"reversing\":%s,\"stopping\":%s,\"dir\":\"%s\","
    "\"speed\":%u,\"runtime_ms\":%lu,\"can\":\"%s\",\"run_can\":\"%s\","
    "\"rate\":%u,\"steps\":%lu,\"target_steps\":%lu,\"steps_rev\":%lu,"
    "\"steps_rev_standard\":%lu,\"steps_rev_slim\":%lu,"
    "\"rot_done\":%.3f,\"rot_planned\":%.3f,"
    "\"drivers_ready\":%s,\"drv_x\":\"%s\",\"drv_a\":\"%s\",\"fault_pins\":%s,\"fault\":%u,\"pin_now\":%u,\"pin_ever\":%u,"
    "\"can_start\":%s,\"can_stop\":%s,\"can_reverse\":%s,\"can_dir\":%s,"
    "\"diag_valid\":%s,\"diag_gap_us\":%lu,\"diag_peak\":%u,"
    "\"net_mode\":\"%s\",\"net_ssid\":\"%s\",\"net_ip\":\"%s\","
    "\"ota_enabled\":%s,\"ota_active\":%s,\"web_core\":%u,\"uptime_s\":%lu,",
    ok ? "true" : "false", runStateName(s.state), busy ? "true" : "false",
    s.reversePause ? "true" : "false", s.reversing ? "true" : "false", s.stopping ? "true" : "false", s.forward ? "fwd" : "rev",
    (unsigned)speed, (unsigned long)runtimeMs, canModeName(can), canModeName(s.canMode),
    (unsigned)s.rate, (unsigned long)s.stepsThisRun, (unsigned long)s.targetRunSteps, (unsigned long)s.stepsPerCanRev,
    (unsigned long)stepsPerCanRev(CAN_DIAMETER_STANDARD_UM), (unsigned long)stepsPerCanRev(CAN_DIAMETER_SLIM_UM),
    (double)rotDone, (double)rotPlanned,
    s.driversReady ? "true" : "false", driverShortText(s.driverResult[0]), driverShortText(s.driverResult[1]),
    FAULT_PINS_WIRED ? "true" : "false", (unsigned)s.driverFault, (unsigned)s.faultPinNow, (unsigned)s.faultPinEver,
    canStart ? "true" : "false", canStop ? "true" : "false", canReverse ? "true" : "false", idle ? "true" : "false",
    s.diagValid ? "true" : "false", (unsigned long)s.diagMaxGapUs, (unsigned)s.diagPeakRate,
    netStationMode ? "station" : "SoftAP", netSsid, netIp,
    otaEnabled ? "true" : "false", webOtaActive() ? "true" : "false",
    (unsigned)webCoreId, (unsigned long)(millis() / 1000UL));
  uint32_t nowMs = millis();
  for (uint8_t i = 0; i < 2 && len > 0 && (size_t)len < sizeof(buf); i++) {
    len += snprintf(buf + len, sizeof(buf) - len, "\"%s\":", i == 0 ? "regs_x" : "regs_a");
    if ((size_t)len >= sizeof(buf)) break;
    len += driverDiagJson(buf + len, sizeof(buf) - len, s.drv[i], nowMs);
    if ((size_t)len >= sizeof(buf)) break;
    len += snprintf(buf + len, sizeof(buf) - len, i == 0 ? "," : "}");
  }
  if (len <= 0 || (size_t)len >= sizeof(buf)) { sendError(500, "status too long"); return; }
  sendJson(200, buf);
}

static ArgResult argLong(const char *name, long &value) {
  if (!server.hasArg(name)) return ARG_ABSENT;
  String a = server.arg(name);
  const char *c = a.c_str();
  char *end = nullptr;
  value = strtol(c, &end, 10);
  if (end == c || *end != '\0') return ARG_BAD;
  return ARG_OK;
}

// Every POST must carry "X-CanRoller: 1". A custom header makes a cross-origin browser request need a CORS
// preflight (OPTIONS), which this server never answers (and no Access-Control-Allow-* header is ever sent),
// so another web site cannot start or change the rig from a visitor's browser. WebServer clears collected
// header values at the start of every request, so a value cannot carry over from an earlier request.
static bool postHeaderOk() {
  if (server.header("X-CanRoller") == "1") return true;
  sendError(403, "missing X-CanRoller header");
  return false;
}

// POST /settings: speed (steps/s), runtime (ms), can (standard|slim|time), dir (fwd|rev). All optional,
// at least one required. Numbers are clamped; anything unparseable is an error and nothing is applied.
// 'dir' is accepted only while idle.
static void handleSettings() {
  if (!postHeaderOk()) return;
  long speedIn = 0, runtimeIn = 0;
  ArgResult spA = argLong("speed", speedIn);
  ArgResult rtA = argLong("runtime", runtimeIn);
  if (spA == ARG_BAD) { sendError(400, "speed must be a number"); return; }
  if (rtA == ARG_BAD) { sendError(400, "runtime must be a number (milliseconds)"); return; }

  bool haveCan = server.hasArg("can");
  uint8_t canIn = CAN_STANDARD;
  if (haveCan) {
    String c = server.arg("can");
    if (c == "standard") canIn = CAN_STANDARD;
    else if (c == "slim") canIn = CAN_SLIM;
    else if (c == "time") canIn = CAN_TIME;
    else { sendError(400, "can must be standard, slim or time"); return; }
  }

  bool haveDir = server.hasArg("dir");
  bool dirForward = true;
  if (haveDir) {
    String d = server.arg("dir");
    if (d == "fwd") dirForward = true;
    else if (d == "rev") dirForward = false;
    else { sendError(400, "dir must be fwd or rev"); return; }
  }

  if (spA == ARG_ABSENT && rtA == ARG_ABSENT && !haveCan && !haveDir) {
    sendError(400, "no settings given");
    return;
  }
  if (haveDir) {
    StatusSnapshot s;
    webGetStatus(s);
    if (!snapIdle(s)) { sendError(409, "direction can only be changed while idle"); return; }
  }

  uint16_t speed = clampSpeed(speedIn);
  uint32_t runtimeMs = clampRuntimeMs(runtimeIn);
  webPutSettings(spA == ARG_OK ? &speed : nullptr, rtA == ARG_OK ? &runtimeMs : nullptr, haveCan ? &canIn : nullptr);
  if (haveDir) webRequestDirection(dirForward);
  sendStatus(true);
}

static void handleStart() {
  if (!postHeaderOk()) return;
  StatusSnapshot s;
  webGetStatus(s);
  if (webOtaActive()) { sendError(409, "firmware update in progress"); return; }
  if (!snapIdle(s)) { sendError(409, "already running (or reversing): use STOP"); return; }
  if (!s.driversReady) {
    char m[160];
    snprintf(m, sizeof(m), "drivers not ready (X: %s, A: %s); is 12 V on? retrying every second",
             driverShortText(s.driverResult[0]), driverShortText(s.driverResult[1]));
    sendError(409, m);
    return;
  }
  lastStartRequestMs = millis();
  startRequestedEver = true;
  webRequestStart();
  sendStatus(true);
}

static void handleStop() {
  if (!postHeaderOk()) return;
  StatusSnapshot s;
  webGetStatus(s);
  if (s.seq == 0 || (s.state == IDLE && !s.reversePause)) { sendError(409, "not running"); return; }
  webRequestStop();
  sendStatus(true);
}

static void handleReverse() {
  if (!postHeaderOk()) return;
  StatusSnapshot s;
  webGetStatus(s);
  if (s.seq == 0 || s.state == IDLE) { sendError(409, "reverse works only while running (use the direction setting while idle)"); return; }
  if (s.stopping) { sendError(409, "stopping: wait until idle"); return; }
  if (s.reversing) { sendError(409, "already reversing"); return; }
  webRequestReverse();
  sendStatus(true);
}

// ---- Firmware update over Wi-Fi (ElegantOTA 4.0.0, synchronous WebServer) ----
//
// OTA writes flash, which stalls the cache on both cores, so an update must never overlap a run. ElegantOTA's
// callbacks cannot refuse an update, so a guard handler is registered BEFORE ElegantOTA's routes. WebServer uses
// the first handler whose canHandle() is true, so the guard refuses per request (HTTP 409) and otherwise lets
// ElegantOTA's own route run:
//   GET  /update       refused unless the snapshot says idle
//   GET  /ota/start    refused unless idle, no START request in the last 1.5 s (the Preferences rule) and no
//                      update already running. This is where ElegantOTA calls Update.begin(); flash is only
//                      written by Update.write(), which does nothing unless Update.begin() succeeded.
//   POST /ota/upload   refused unless an update was accepted at /ota/start (otaActive) and the request comes from the
//                      client that logged in there (ElegantOTA does not stop an upload whose login fails). Without this a bare POST
//                      would make ElegantOTA reboot the board.
// While otaActive: /start returns 409, loop() drops START and keeps EN high, the Preferences save is skipped.
// ElegantOTA never aborts a broken upload by itself, so serviceOta() aborts a stalled one and clears otaActive.
// The X-CanRoller header rule does not apply here: ElegantOTA's routes are protected by HTTP Basic auth only
// (plain HTTP, not encrypted).

static inline bool otaConfigured() {
#if OTA_COMPILED
  return strcmp(OTA_PASSWORD, OTA_EXAMPLE_PASSWORD) != 0;
#else
  return false;
#endif
}

#if OTA_COMPILED
const uint32_t OTA_STALL_MS = 20000;         // no progress for this long while Update is running: abort
const uint32_t OTA_NOT_RUNNING_MS = 3000;    // otaActive but Update never began / has ended without success: clear

static uint32_t otaLastEventMs = 0;
static bool otaSucceeded = false;            // update written, waiting for ElegantOTA's reboot
static IPAddress otaClientIp;                 // client that passed the login at /ota/start (web task only)

class OtaGuard : public RequestHandler {
public:
  bool canHandle(WebServer &srv, HTTPMethod method, const String &uri) override {
    _reason = nullptr;
    StatusSnapshot s;
    if (method == HTTP_GET && uri == "/update") {
      webGetStatus(s);
      if (!snapIdle(s)) _reason = "refused: the rig is not idle";
    } else if (method == HTTP_GET && uri == "/ota/start") {
      webGetStatus(s);
      if (webOtaActive()) _reason = "refused: a firmware update is already in progress";
      else if (!snapIdle(s)) _reason = "refused: the rig is not idle";
      else if (startRequestedEver && millis() - lastStartRequestMs < SAVE_AFTER_START_BLOCK_MS) _reason = "refused: a run was just requested, try again in a moment";
    } else if (method == HTTP_POST && uri == "/ota/upload") {
      // ElegantOTA checks the login at UPLOAD_FILE_START but does not stop on failure, so it would still write
      // the data. The login cannot be checked here (canHandle() runs before the headers are parsed), so the
      // upload is tied to the client that logged in at /ota/start (otaClientIp, set in onStart). A refused
      // request's body never reaches Update.write().
      if (!webOtaActive()) _reason = "refused: no firmware update was started";
      else if (srv.client().remoteIP() != otaClientIp) _reason = "refused: upload must come from the client that started the update";
    }
    return _reason != nullptr;
  }
  bool handle(WebServer &srv, HTTPMethod method, const String &uri) override {
    (void)method;
    (void)uri;
    if (!srv.authenticate(OTA_USERNAME, OTA_PASSWORD)) {   // do not reveal the state to unauthenticated clients
      srv.requestAuthentication();
      return true;
    }
    srv.sendHeader("Cache-Control", "no-store");
    srv.send(409, "text/plain", _reason ? _reason : "refused");
    return true;
  }
private:
  const char *_reason = nullptr;
};

static OtaGuard otaGuard;
#endif

static void startOta() {
#if OTA_COMPILED
  if (!otaConfigured()) return;
  server.addHandler(&otaGuard);                       // must come before ElegantOTA.begin()
  ElegantOTA.setAutoReboot(true);
  ElegantOTA.onStart([]() {
    otaClientIp = server.client().remoteIP();         // onStart runs inside /ota/start, after its login check
    otaSucceeded = false;
    otaLastEventMs = millis();
    webSetOtaActive(true);
  });
  ElegantOTA.onProgress([](size_t current, size_t total) {
    (void)current;
    (void)total;
    otaLastEventMs = millis();
  });
  ElegantOTA.onEnd([](bool success) {
    if (success) otaSucceeded = true;                 // stay "active" until the reboot
    else webSetOtaActive(false);
  });
  ElegantOTA.begin(&server, OTA_USERNAME, OTA_PASSWORD);
  otaEnabled = true;
#endif
}

static void serviceOta(uint32_t nowMs) {
#if OTA_COMPILED
  if (!otaEnabled) return;
  ElegantOTA.loop();                                  // performs the reboot after a successful update
  if (otaSucceeded || !webOtaActive()) return;
  uint32_t quiet = nowMs - otaLastEventMs;
  if (Update.isRunning()) {
    if (quiet > OTA_STALL_MS) {
      Update.abort();                                 // broken upload: ElegantOTA never aborts it
      webSetOtaActive(false);
    }
  } else if (quiet > OTA_NOT_RUNNING_MS) {
    webSetOtaActive(false);
  }
#else
  (void)nowMs;
#endif
}

static void registerRoutes() {
  static const char *collected[] = { "X-CanRoller" };
  server.collectHeaders(collected, 1);
  server.on("/", HTTP_GET, []() {
    server.sendHeader("Cache-Control", "no-store");
    server.send_P(200, "text/html", PAGE_HTML);
  });
  server.on("/status", HTTP_GET, []() { sendStatus(true); });
  server.on("/settings", HTTP_POST, handleSettings);
  server.on("/start", HTTP_POST, handleStart);
  server.on("/stop", HTTP_POST, handleStop);
  server.on("/reverse", HTTP_POST, handleReverse);
  server.onNotFound([]() { sendError(404, "not found"); });
}

void setup() {
  // EN must be high before it becomes an output so the drivers never see a low glitch
  // (the external 10k pull-up covers the time before this runs).
  digitalWrite(EN_PIN, HIGH);
  pinMode(EN_PIN, OUTPUT);
  pinMode(STEP_PIN, OUTPUT);
  pinMode(DIR_PIN, OUTPUT);
  if (FAULT_PINS_WIRED) {
    pinMode(FAULT_PIN_X, INPUT);
    pinMode(FAULT_PIN_A, INPUT);
  }

  disableDrivers();

  // Bluetooth is not used. Wi-Fi is started later, inside webTask on core 0.
  btStop();

  Serial.begin(115200);
  Serial2.begin(TMC_UART_BAUD, SERIAL_8N1, TMC_RX_PIN, TMC_TX_PIN);

  Serial.println();
  Serial.println("can-roller ESP32 / TMC2209 (port of v7, web controlled)");
  Serial.print("loop() runs on core ");
  Serial.println(xPortGetCoreID());
#if AP_PASSWORD_IS_PLACEHOLDER
  Serial.println("WARNING: no WIFI_AP_PASSWORD in wifi_secrets.h; the SoftAP uses the PLACEHOLDER password from the sketch.");
  Serial.println("         Copy wifi_secrets.example.h to wifi_secrets.h and set your own.");
#else
  if (strcmp(WIFI_AP_PASSWORD, EXAMPLE_AP_PASSWORD) == 0) {
    Serial.println("WARNING: WIFI_AP_PASSWORD still has the example text from wifi_secrets.example.h; set your own.");
  }
#endif

#if OTA_COMPILED
  if (otaConfigured()) {
    Serial.println("Firmware update over Wi-Fi: enabled at /update (HTTP basic auth, not encrypted).");
  } else {
    Serial.println("Firmware update over Wi-Fi: DISABLED, OTA_PASSWORD still has the example text from wifi_secrets.example.h.");
  }
#else
  Serial.println("Firmware update over Wi-Fi: disabled (define OTA_USERNAME and OTA_PASSWORD in wifi_secrets.h to enable it).");
#endif

  // Restore the saved settings before any motion and before the web task exists.
  nextRunForward = loadSettings();

  xTaskCreatePinnedToCore(webTask, "web", 10240, nullptr, 1, nullptr, 0);

  ensureAllDrivers();
  reportDrivers(true);
  if (!driversReady) Serial.println("Drivers not ready: START is refused; retrying every second (needs 12 V on VM).");
  lastDriverTryMs = millis();
}

// Poll the two DIAG inputs while a run is active. True once either has stayed high for FAULT_CONFIRM_US.
// Cheap enough for every loop() pass: two GPIO reads and no division.
static bool driverFaultSeen() {
  if (!FAULT_PINS_WIRED) return false;
  if ((uint32_t)(millis() - faultPinArmMs) < FAULT_ARM_MS) {
    faultPinHigh[0] = faultPinHigh[1] = false;
    return false;
  }
  const uint8_t pins[2] = { FAULT_PIN_X, FAULT_PIN_A };
  uint32_t nowUs = micros();
  bool fault = false;
  for (uint8_t i = 0; i < 2; i++) {
    if (digitalRead(pins[i]) == HIGH) {
      if (!faultPinHigh[i]) {
        faultPinHigh[i] = true;
        faultPinSinceUs[i] = nowUs;
      } else if ((uint32_t)(nowUs - faultPinSinceUs[i]) >= FAULT_CONFIRM_US) {
        driverFaultMask |= (uint8_t)(1U << i);
        fault = true;
      }
    } else {
      faultPinHigh[i] = false;
    }
  }
  return fault;
}

// A driver that raised DIAG has already shut its outputs down, so a ramp-down would do nothing: end the run now.
// endRun() sets EN high (which also clears the driver's error latch) and drops the planned position stop.
static void driverFaultStop() {
  const uint8_t pins[2] = { FAULT_PIN_X, FAULT_PIN_A };
  for (uint8_t i = 0; i < 2; i++) {
    if (digitalRead(pins[i]) == HIGH) driverFaultMask |= (uint8_t)(1U << i);   // catch the other driver too
  }
  endRun();
  reverseRestartPending = false;
  reverseWaitActive = false;
  cancelRampDown = false;
  accumUnits = 0;
  faultPinHigh[0] = faultPinHigh[1] = false;
  Serial.printf("DRIVER FAULT: DIAG high on %s%s%s. Run stopped; the can position is no longer aligned.\n",
                (driverFaultMask & 1U) ? "X" : "",
                (driverFaultMask == 3U) ? " and " : "",
                (driverFaultMask & 2U) ? "A" : "");
}

void loop() {
  // The STOP ramp-down is over once the run is IDLE (covers every way a run ends). Not during the reverse
  // pause, which also reads as IDLE, but a STOP never leads into that pause.
  if (state == IDLE && !reverseWaitActive) cancelRampDown = false;

  uint32_t passMs = millis();
  diagPass();
  publishStatusIfDue(passMs);
  pollRequests();

  // Handle delayed restart after reverse-while-running workflow
  if (reverseWaitActive) {
    if (pendingReq.stop) {
      pendingReq.stop = false;
      pendingReq.start = false;   // a START is meaningless here and must not start a run right after the cancel
      cancelRampDown = false;     // this cancel ends the run immediately, no ramp-down
      reverseWaitActive = false;
      reverseRestartPending = false;
      endRun();
      return;
    }

    if (millis() - reverseWaitStartMs >= REVERSE_RESTART_DELAY_MS) {
      reverseWaitActive = false;
      resumeRunAfterReverse();
    } else {
      return;
    }
  }

  // Reverse behavior:
  // - if idle: nothing (the direction for the next run is set on the page; "REVERSE NOW" needs a running run)
  // - if running: ramp down, toggle, pause, then resume from the original position reference
  if (pendingReq.reverse) {
    pendingReq.reverse = false;
    // Dropped while a STOP ramp-down is running: v7 would resume the cancelled run, and the resumed run is
    // no longer position-aligned. Needed even though the page disables the button: the snapshot is up to 100 ms old.
    if (state != IDLE && !reverseRestartPending && !cancelRampDown) {
      reverseRestartPending = true;
      beginRampDownFromCurrent(false, true);
    }
  }

  // Direction for the next run: applied only while idle (like v7's REVERSE button while idle)
  if (pendingReq.dirPending) {
    pendingReq.dirPending = false;
    if (state == IDLE) nextRunForward = pendingReq.dirForward;
  }

  // START: starts a run if idle (a START while running is dropped; use STOP).
  // STOP: cancels gracefully if running (v7 "START while running"); dropped if idle.
  if (state == IDLE) {
    pendingReq.stop = false;
    if (pendingReq.start) {
      pendingReq.start = false;
      if (otaBlockStart) {
        Serial.println("START refused: firmware update in progress.");
      } else if (driversReadyForStart()) {
        beginRun();
      }
    }
  } else {
    pendingReq.start = false;
    if (pendingReq.stop) {
      pendingReq.stop = false;
      reverseRestartPending = false;
      reverseWaitActive = false;
      cancelRampDown = true;
      beginRampDownFromCurrent();
    }
  }

  if (state == IDLE) {
    if (otaBlockStart) disableDrivers();   // EN stays high during a firmware update
    if (FAULT_PINS_WIRED) {   // idle only: latch any high level so a brief touch on the pin shows on the page
      if (digitalRead(FAULT_PIN_X)) faultPinEver |= 1U;
      if (digitalRead(FAULT_PIN_A)) faultPinEver |= 2U;
    }
    reportNetworkIdle();
    serviceDriversIdle(millis());
    serviceDriverDiagIdle(millis());
    return;
  }

  // A driver error stops the run immediately (see driverFaultStop). Only reached while a run is active.
  if (driverFaultSeen()) {
    driverFaultStop();
    return;
  }

  // Get commanded rate for this moment (may advance state)
  uint16_t rate = commandedRate();
  lastCommandedRate = rate;
  if (rate > diagPeakRate) diagPeakRate = rate;
  if (state == IDLE || rate == 0) {
    if (state == IDLE && reverseRestartPending) {
      reverseRestartPending = false;
      nextRunForward = !nextRunForward;
      reverseWaitActive = true;
      reverseWaitStartMs = millis();
    }
    return;
  }

  // DDS stepping using elapsed micros
  uint32_t nowUs = micros();
  uint32_t dtUs = (uint32_t)(nowUs - lastMicros);
  lastMicros = nowUs;

  accumUnits += (uint64_t)rate * (uint64_t)dtUs;

  while (accumUnits >= 1000000ULL) {
    accumUnits -= 1000000ULL;
    stepOnce();
    stepsThisRun++;
    if (nextRunForward) {
      positionSteps++;
      if (++posModRev >= selectedStepsPerCanRev) posModRev = 0;
    } else {
      positionSteps--;
      posModRev = (posModRev == 0) ? selectedStepsPerCanRev - 1 : posModRev - 1;
    }
  }

  if (positionStopActive && !reverseRestartPending && stepsThisRun >= targetRunSteps && posModRev == 0) {
    endRun();
    accumUnits = 0;
  }
}
