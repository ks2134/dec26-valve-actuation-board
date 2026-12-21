/*
 * Servo Actuation Board firmware
 * Target : ESP32-S3-DevKitC-1 (N16R8 clone), Arduino-ESP32 core 3.x
 * Board  : "ESP32S3 Dev Module" in the Arduino IDE
 *
 * What it does
 *   - Drives up to 4 servos (50 Hz, 500-2500 us) through the 74AHCT125 buffer.
 *   - Two-step arming: the laptop must send ARM over CAN *and* the physical key
 *     must be on. Servo power is only switched on after both, and the PWM
 *     buffer is only enabled once the rail-sense ADC confirms servo power.
 *   - Heartbeat failsafe: if no heartbeat arrives from the laptop for
 *     HEARTBEAT_TIMEOUT_MS while armed, every servo moves to its FAILSAFE
 *     position and stays there (latched) until the operator clears the fault.
 *   - Low-battery failsafe: if the rail stays below LOW_BATT_CRIT_MV while
 *     armed, the same failsafe is triggered while there is still power to move.
 *   - Key turned off / rail lost while armed -> buffer disabled, board disarmed.
 *   - Task watchdog: a firmware hang resets the board, which boots DISARMED
 *     (servo power off) and reports BOOT_ABNORMAL until cleared.
 *
 * CAN protocol (125 kbit/s, 11-bit IDs, multi-byte values little-endian)
 *   Laptop -> board
 *     0x100 HEARTBEAT  DLC>=1  [0] counter (any value). Send every 100 ms.
 *     0x101 COMMAND    DLC=3   [0] cmd, [1] 0xA5, [2] 0x5A (magic bytes)
 *                              cmd: 0x01 ARM, 0x02 DISARM, 0x03 CLEAR_FAULTS
 *     0x102 SERVO_SET  DLC=8   4 x uint16 pulse width in us (ch1..ch4).
 *                              0xFFFF = leave that channel unchanged.
 *                              Only accepted in ARMED state; clamped to limits.
 *   Board -> laptop (10 Hz)
 *     0x180 STATUS     DLC=8   [0] state (0 DISARMED, 1 ARMING, 2 ARMED, 3 FAILSAFE)
 *                              [1] latched fault bits (see FAULT_*)
 *                              [2..3] rail voltage, mV
 *                              [4] heartbeat age in 10 ms units (255 = none / >2.5 s)
 *                              [5] result of last command (see RES_*)
 *                              [6] status counter
 *                              [7] live flag bits (see LIVE_*)
 *     0x181 SERVO_POS  DLC=8   4 x uint16 currently commanded pulse width, us
 */

#include <Arduino.h>
#include "driver/twai.h"
#include "esp_task_wdt.h"
#include "esp_system.h"

// ============================================================================
// 1. PIN ASSIGNMENTS (GPIO numbers, from the board schematic)
//    PIN_ARM_EN is on GPIO3, a strapping pin. That is harmless on the ESP32-S3
//    unless the JTAG-select eFuse has been burned, but GPIO3 floats during reset,
//    so the 2N7002 gate needs its pull-down resistor fitted to keep power off.
// ============================================================================
//                                     GPIO       U2 pad  Function
constexpr int PIN_SERVO[4]   = {4, 5, 6, 7}; // pads 4/5/6/7: servo 1-4 PWM -> 74AHCT125 inputs (J1..J4)
constexpr int PIN_SERVO_OE   = 2;   // pad 40: 74AHCT125 /OE (pulled up to 3.3 V). HIGH = outputs off
constexpr int PIN_ARM_EN     = 3;   // pad 13: servo power enable, 2N7002 gate. HIGH = power on (key must also be on)
constexpr int PIN_RAIL_SENSE = 1;   // pad 41: servo rail sense divider -> ADC1_CH0
constexpr int PIN_CAN_TX     = 16;  // pad 9 : ESP32 TX -> SN65HVD230 pin 1 (D)
constexpr int PIN_CAN_RX     = 15;  // pad 8 : ESP32 RX <- SN65HVD230 pin 4 (R)
constexpr int PIN_STATUS_LED = -1;  // on-board RGB LED: 48 (v1.0) or 38 (v1.1). -1 = don't use

// Rail-sense divider: rail -> R_TOP -> ADC pin -> R_BOTTOM -> GND. Use your fitted values.
constexpr float RAIL_R_TOP    = 100000.0f;
constexpr float RAIL_R_BOTTOM = 47000.0f;

// ============================================================================
// 2. SERVO CONFIGURATION - SET THESE FOR YOUR VALVES BEFORE FIRST USE
// ============================================================================
constexpr bool     CH_ENABLED[4]     = {true, true, true, false}; // 4th port is the spare
constexpr uint16_t CH_MIN_US[4]      = {500, 500, 500, 500};      // mechanical limits per valve
constexpr uint16_t CH_MAX_US[4]      = {2500, 2500, 2500, 2500};
constexpr uint16_t CH_SAFE_US[4]     = {1500, 1500, 1500, 1500};  // position applied when arming
constexpr uint16_t CH_FAILSAFE_US[4] = {1500, 1500, 1500, 1500};  // position on comms loss / low battery

// Change to 1 once CH_SAFE_US and CH_FAILSAFE_US are set for your valves
// (e.g. propellant valves closed, vent open). 1500 us is NOT automatically safe.
#ifndef SAFE_POSITIONS_CONFIGURED
#define SAFE_POSITIONS_CONFIGURED 0
#endif

// ============================================================================
// 3. TIMING AND THRESHOLDS
// ============================================================================
constexpr uint32_t HEARTBEAT_TIMEOUT_MS   = 500;   // comms loss -> failsafe
constexpr uint32_t ARM_RAIL_TIMEOUT_MS    = 1500;  // rail must come up within this after ARM
constexpr uint32_t ARM_RAIL_SETTLE_MS     = 50;    // rail must stay up this long before PWM enable
constexpr uint32_t RAIL_LOST_DEBOUNCE_MS  = 300;   // rail below RAIL_PRESENT_MV this long while armed = lost
constexpr uint32_t LOW_BATT_CRIT_DEBOUNCE_MS = 2000;
constexpr uint16_t RAIL_PRESENT_MV        = 5500;
constexpr uint16_t LOW_BATT_WARN_MV       = 7000;  // 3.5 V/cell
constexpr uint16_t LOW_BATT_CRIT_MV       = 6400;  // 3.2 V/cell
constexpr uint32_t STATUS_PERIOD_MS       = 100;
constexpr uint32_t ADC_PERIOD_MS          = 10;
constexpr uint32_t WDT_TIMEOUT_MS         = 1000;

// ============================================================================
// Build-time checks
// ============================================================================
static_assert(PIN_SERVO_OE >= 0, "Set PIN_SERVO_OE");
static_assert(PIN_ARM_EN >= 0, "Set PIN_ARM_EN");
static_assert(PIN_CAN_TX >= 0 && PIN_CAN_RX >= 0, "Set PIN_CAN_TX and PIN_CAN_RX");
static_assert(!CH_ENABLED[0] || PIN_SERVO[0] >= 0, "Set PIN_SERVO[0]");
static_assert(!CH_ENABLED[1] || PIN_SERVO[1] >= 0, "Set PIN_SERVO[1]");
static_assert(!CH_ENABLED[2] || PIN_SERVO[2] >= 0, "Set PIN_SERVO[2]");
static_assert(!CH_ENABLED[3] || PIN_SERVO[3] >= 0, "Set PIN_SERVO[3]");
#if !SAFE_POSITIONS_CONFIGURED
#error "Set CH_SAFE_US / CH_FAILSAFE_US for your valves, then set SAFE_POSITIONS_CONFIGURED to 1"
#endif

// ============================================================================
// Protocol constants
// ============================================================================
constexpr uint32_t ID_HEARTBEAT = 0x100;
constexpr uint32_t ID_COMMAND   = 0x101;
constexpr uint32_t ID_SERVO_SET = 0x102;
constexpr uint32_t ID_STATUS    = 0x180;
constexpr uint32_t ID_SERVO_POS = 0x181;

constexpr uint8_t CMD_ARM = 0x01, CMD_DISARM = 0x02, CMD_CLEAR_FAULTS = 0x03;
constexpr uint8_t MAGIC1 = 0xA5, MAGIC2 = 0x5A;

enum State : uint8_t { ST_DISARMED = 0, ST_ARMING = 1, ST_ARMED = 2, ST_FAILSAFE = 3 };

// Latched faults (cleared only by CLEAR_FAULTS with a live heartbeat)
constexpr uint8_t FAULT_COMMS_LOST    = 1 << 0;
constexpr uint8_t FAULT_ARM_TIMEOUT   = 1 << 1;  // ARM sent but no servo power: key off?
constexpr uint8_t FAULT_RAIL_LOST     = 1 << 2;  // servo power vanished while armed
constexpr uint8_t FAULT_LOW_BATT      = 1 << 3;  // critical battery while armed
constexpr uint8_t FAULT_BOOT_ABNORMAL = 1 << 4;  // last reset was watchdog / panic / brownout
constexpr uint8_t FAULT_CAN_BUS_OFF   = 1 << 5;

// Live (non-latched) flags
constexpr uint8_t LIVE_RAIL_PRESENT   = 1 << 0;
constexpr uint8_t LIVE_LOW_BATT_WARN  = 1 << 1;
constexpr uint8_t LIVE_HEARTBEAT_OK   = 1 << 2;
constexpr uint8_t LIVE_PWM_ENABLED    = 1 << 3;
constexpr uint8_t LIVE_CAN_ERR_PASSIVE= 1 << 4;

// Command results
constexpr uint8_t RES_NONE = 0, RES_OK = 1, RES_BAD_MAGIC = 2, RES_NO_HEARTBEAT = 3,
                  RES_FAULTS_ACTIVE = 4, RES_WRONG_STATE = 5, RES_UNKNOWN_CMD = 6;

// ============================================================================
// Globals
// ============================================================================
static State    state = ST_DISARMED;
static uint8_t  faults = 0;
static uint8_t  liveFlags = 0;
static uint8_t  lastResult = RES_NONE;
static uint8_t  statusCounter = 0;

static uint16_t servoUs[4];
static bool     heartbeatSeen = false;
static uint32_t lastHeartbeatMs = 0;

static float    railMvFiltered = 0.0f;
static uint32_t armStartMs = 0;
static uint32_t railUpSinceMs = 0;      // 0 = rail not currently up
static uint32_t railLowSinceMs = 0;     // 0 = rail not currently low (armed states)
static uint32_t battCritSinceMs = 0;    // 0 = not currently critical

static bool     canRunning = false;

// ============================================================================
// Helpers
// ============================================================================
static const char *stateName(State s) {
  switch (s) {
    case ST_DISARMED: return "DISARMED";
    case ST_ARMING:   return "ARMING";
    case ST_ARMED:    return "ARMED";
    case ST_FAILSAFE: return "FAILSAFE";
  }
  return "?";
}

static inline bool heartbeatFresh(uint32_t now) {
  return heartbeatSeen && (now - lastHeartbeatMs) < HEARTBEAT_TIMEOUT_MS;
}

static inline uint16_t railMv() { return (uint16_t)constrain(railMvFiltered, 0.0f, 65535.0f); }

// 50 Hz, 14-bit: one count = 20000/16384 = 1.22 us
constexpr uint32_t PWM_FREQ = 50;
constexpr uint8_t  PWM_BITS = 14;
constexpr uint32_t PWM_PERIOD_US = 1000000UL / PWM_FREQ;

static void writeServo(int ch, uint16_t us) {
  if (!CH_ENABLED[ch]) return;
  us = constrain(us, CH_MIN_US[ch], CH_MAX_US[ch]);
  servoUs[ch] = us;
  uint32_t duty = ((uint32_t)us << PWM_BITS) / PWM_PERIOD_US;
  ledcWrite(PIN_SERVO[ch], duty);
}

static void writeAll(const uint16_t us[4]) {
  for (int ch = 0; ch < 4; ch++) writeServo(ch, us[ch]);
}

static void pwmEnable(bool on) {
  digitalWrite(PIN_SERVO_OE, on ? LOW : HIGH);   // /OE is active low
  if (on) liveFlags |= LIVE_PWM_ENABLED; else liveFlags &= ~LIVE_PWM_ENABLED;
}

static void servoPower(bool on) {
  digitalWrite(PIN_ARM_EN, on ? HIGH : LOW);
}

static void setState(State s, const char *why) {
  if (s == state) return;
  Serial.printf("[%lu] %s -> %s (%s)\n", (unsigned long)millis(), stateName(state), stateName(s), why);
  state = s;
}

// Turn everything off, in the safe order: signals first, then power.
static void goDisarmed(const char *why) {
  pwmEnable(false);
  servoPower(false);
  railUpSinceMs = railLowSinceMs = battCritSinceMs = 0;
  setState(ST_DISARMED, why);
}

static void goFailsafe(uint8_t fault, const char *why) {
  faults |= fault;
  writeAll(CH_FAILSAFE_US);     // power and buffer stay on so the valves actually move
  setState(ST_FAILSAFE, why);
}

// ============================================================================
// CAN
// ============================================================================
static void canStart() {
  twai_general_config_t g = TWAI_GENERAL_CONFIG_DEFAULT((gpio_num_t)PIN_CAN_TX,
                                                         (gpio_num_t)PIN_CAN_RX,
                                                         TWAI_MODE_NORMAL);
  g.tx_queue_len = 10;
  g.rx_queue_len = 20;
  twai_timing_config_t t = TWAI_TIMING_CONFIG_125KBITS();
  twai_filter_config_t f = TWAI_FILTER_CONFIG_ACCEPT_ALL();

  if (twai_driver_install(&g, &t, &f) == ESP_OK && twai_start() == ESP_OK) {
    canRunning = true;
    Serial.println("CAN started at 125 kbit/s");
  } else {
    Serial.println("CAN start FAILED - check PIN_CAN_TX / PIN_CAN_RX");
  }
}

static void canSend(uint32_t id, const uint8_t *data, uint8_t len) {
  if (!canRunning) return;
  twai_message_t m = {};
  m.identifier = id;
  m.data_length_code = len;
  memcpy(m.data, data, len);
  twai_transmit(&m, 0);   // never block: if nobody ACKs (cable unplugged) the frame is dropped
}

static void handleCommand(const twai_message_t &m, uint32_t now) {
  if (m.data_length_code < 3 || m.data[1] != MAGIC1 || m.data[2] != MAGIC2) {
    lastResult = RES_BAD_MAGIC;
    return;
  }
  const uint8_t cmd = m.data[0];

  switch (cmd) {
    case CMD_ARM:
      if (!heartbeatFresh(now))        { lastResult = RES_NO_HEARTBEAT;  return; }
      if (faults)                      { lastResult = RES_FAULTS_ACTIVE; return; }
      if (state != ST_DISARMED)        { lastResult = RES_WRONG_STATE;   return; }
      writeAll(CH_SAFE_US);            // preload safe positions; buffer still disabled
      pwmEnable(false);
      servoPower(true);
      armStartMs = now;
      railUpSinceMs = 0;
      setState(ST_ARMING, "ARM command");
      lastResult = RES_OK;
      return;

    case CMD_DISARM:                   // always accepted, even without heartbeat
      goDisarmed("DISARM command");
      lastResult = RES_OK;
      return;

    case CMD_CLEAR_FAULTS:
      if (!heartbeatFresh(now))        { lastResult = RES_NO_HEARTBEAT; return; }
      faults = 0;
      if (state == ST_FAILSAFE) {      // stay powered, holding failsafe positions
        setState(ST_ARMED, "faults cleared");
      }
      lastResult = RES_OK;
      return;

    default:
      lastResult = RES_UNKNOWN_CMD;
      return;
  }
}

static void handleServoSet(const twai_message_t &m) {
  if (state != ST_ARMED || m.data_length_code < 8) return;   // ignored in all other states
  for (int ch = 0; ch < 4; ch++) {
    uint16_t us = (uint16_t)m.data[2 * ch] | ((uint16_t)m.data[2 * ch + 1] << 8);
    if (us != 0xFFFF) writeServo(ch, us);
  }
}

static void canReceiveAll(uint32_t now) {
  if (!canRunning) return;
  twai_message_t m;
  while (twai_receive(&m, 0) == ESP_OK) {
    if (m.extd || m.rtr) continue;
    switch (m.identifier) {
      case ID_HEARTBEAT: heartbeatSeen = true; lastHeartbeatMs = now; break;
      case ID_COMMAND:   handleCommand(m, now); break;
      case ID_SERVO_SET: handleServoSet(m); break;
      default: break;
    }
  }
}

static void canHealth() {
  if (!canRunning) return;
  twai_status_info_t st;
  if (twai_get_status_info(&st) != ESP_OK) return;
  if (st.state == TWAI_STATE_BUS_OFF) {
    faults |= FAULT_CAN_BUS_OFF;
    twai_initiate_recovery();
  } else if (st.state == TWAI_STATE_STOPPED) {
    twai_start();                       // recovery finished
  }
  bool passive = st.tx_error_counter > 127 || st.rx_error_counter > 127;
  if (passive) liveFlags |= LIVE_CAN_ERR_PASSIVE; else liveFlags &= ~LIVE_CAN_ERR_PASSIVE;
}

static void sendStatus(uint32_t now) {
  uint8_t d[8];
  uint16_t mv = railMv();
  uint32_t age = heartbeatSeen ? (now - lastHeartbeatMs) / 10 : 255;
  d[0] = state;
  d[1] = faults;
  d[2] = mv & 0xFF;
  d[3] = mv >> 8;
  d[4] = age > 255 ? 255 : (uint8_t)age;
  d[5] = lastResult;
  d[6] = statusCounter++;
  d[7] = liveFlags;
  canSend(ID_STATUS, d, 8);

  uint8_t p[8];
  for (int ch = 0; ch < 4; ch++) {
    uint16_t us = CH_ENABLED[ch] ? servoUs[ch] : 0;
    p[2 * ch] = us & 0xFF;
    p[2 * ch + 1] = us >> 8;
  }
  canSend(ID_SERVO_POS, p, 8);
}

// ============================================================================
// Rail sense
// ============================================================================
static void updateRail() {
  uint32_t sum = 0;
  for (int i = 0; i < 4; i++) sum += analogReadMilliVolts(PIN_RAIL_SENSE);
  float pinMv = sum / 4.0f;
  float mv = pinMv * (RAIL_R_TOP + RAIL_R_BOTTOM) / RAIL_R_BOTTOM;
  railMvFiltered += 0.3f * (mv - railMvFiltered);   // light IIR, ~30 ms time constant

  if (railMv() >= RAIL_PRESENT_MV) liveFlags |= LIVE_RAIL_PRESENT;
  else                             liveFlags &= ~LIVE_RAIL_PRESENT;

  bool warn = (liveFlags & LIVE_RAIL_PRESENT) && railMv() < LOW_BATT_WARN_MV;
  if (warn) liveFlags |= LIVE_LOW_BATT_WARN; else liveFlags &= ~LIVE_LOW_BATT_WARN;
}

// ============================================================================
// State machine
// ============================================================================
static void runStateMachine(uint32_t now) {
  bool hbOk = heartbeatFresh(now);
  if (hbOk) liveFlags |= LIVE_HEARTBEAT_OK; else liveFlags &= ~LIVE_HEARTBEAT_OK;
  bool railUp = liveFlags & LIVE_RAIL_PRESENT;

  switch (state) {
    case ST_DISARMED:
      break;

    case ST_ARMING:
      if (!hbOk) { faults |= FAULT_COMMS_LOST; goDisarmed("heartbeat lost while arming"); break; }
      if (railUp) {
        if (railUpSinceMs == 0) railUpSinceMs = now;
        if (now - railUpSinceMs >= ARM_RAIL_SETTLE_MS) {
          pwmEnable(true);                 // power confirmed -> now send pulses
          railLowSinceMs = battCritSinceMs = 0;
          setState(ST_ARMED, "servo power confirmed");
        }
      } else {
        railUpSinceMs = 0;
        if (now - armStartMs >= ARM_RAIL_TIMEOUT_MS) {
          faults |= FAULT_ARM_TIMEOUT;
          goDisarmed("no servo power - is the key on?");
        }
      }
      break;

    case ST_ARMED:
    case ST_FAILSAFE: {
      // 1. Servo power lost (key turned off, fuse blown): stop driving signals into unpowered servos
      if (!railUp) {
        if (railLowSinceMs == 0) railLowSinceMs = now;
        if (now - railLowSinceMs >= RAIL_LOST_DEBOUNCE_MS) {
          faults |= FAULT_RAIL_LOST;
          goDisarmed("servo power lost");
          break;
        }
      } else {
        railLowSinceMs = 0;
      }

      if (state == ST_FAILSAFE) break;     // already latched; hold failsafe positions

      // 2. Comms loss
      if (!hbOk) { goFailsafe(FAULT_COMMS_LOST, "heartbeat timeout"); break; }

      // 3. Critical battery (debounced so servo current spikes don't trigger it)
      if (railUp && railMv() < LOW_BATT_CRIT_MV) {
        if (battCritSinceMs == 0) battCritSinceMs = now;
        if (now - battCritSinceMs >= LOW_BATT_CRIT_DEBOUNCE_MS) {
          goFailsafe(FAULT_LOW_BATT, "battery critical");
        }
      } else {
        battCritSinceMs = 0;
      }
      break;
    }
  }
}

// ============================================================================
// Status LED (optional)
// ============================================================================
static void updateLed(uint32_t now) {
  if (PIN_STATUS_LED < 0) return;
  static uint32_t lastMs = 0;
  if (now - lastMs < 100) return;
  lastMs = now;
  bool blink = (now / 250) % 2;
  uint8_t r = 0, g = 0, b = 0;
  switch (state) {
    case ST_DISARMED: if (faults) { r = blink ? 40 : 0; g = blink ? 15 : 0; } else { g = 15; } break;
    case ST_ARMING:   r = 40; g = 30; break;
    case ST_ARMED:    r = 60; break;
    case ST_FAILSAFE: if (blink) r = 60; else b = 60; break;
  }
  rgbLedWrite(PIN_STATUS_LED, r, g, b);
}

// ============================================================================
// Setup / loop
// ============================================================================
void setup() {
  // Safe outputs first, before anything else can go wrong.
  pinMode(PIN_SERVO_OE, OUTPUT);
  digitalWrite(PIN_SERVO_OE, HIGH);    // buffer off
  pinMode(PIN_ARM_EN, OUTPUT);
  digitalWrite(PIN_ARM_EN, LOW);       // servo power off

  Serial.begin(115200);
  delay(50);
  Serial.println("\nServo Actuation Board starting");

  esp_reset_reason_t rr = esp_reset_reason();
  if (rr == ESP_RST_TASK_WDT || rr == ESP_RST_INT_WDT || rr == ESP_RST_WDT ||
      rr == ESP_RST_PANIC || rr == ESP_RST_BROWNOUT) {
    faults |= FAULT_BOOT_ABNORMAL;
    Serial.printf("Abnormal reset (reason %d) - CLEAR_FAULTS needed before arming\n", (int)rr);
  }

  for (int ch = 0; ch < 4; ch++) {
    if (!CH_ENABLED[ch]) { servoUs[ch] = 0; continue; }
    if (!ledcAttach(PIN_SERVO[ch], PWM_FREQ, PWM_BITS)) {
      Serial.printf("ledcAttach failed on channel %d\n", ch + 1);
    }
    writeServo(ch, CH_SAFE_US[ch]);    // buffer is off, so nothing reaches the servos yet
  }

  analogReadResolution(12);
  analogSetPinAttenuation(PIN_RAIL_SENSE, ADC_11db);   // 0 - ~3.1 V at the pin
  for (int i = 0; i < 20; i++) updateRail();           // settle the filter

  canStart();

  // Task watchdog on the Arduino loop task
  esp_task_wdt_config_t wdt = {};
  wdt.timeout_ms = WDT_TIMEOUT_MS;
  wdt.idle_core_mask = 0;
  wdt.trigger_panic = true;
  if (esp_task_wdt_reconfigure(&wdt) != ESP_OK) esp_task_wdt_init(&wdt);
  esp_task_wdt_add(NULL);

  Serial.println("Ready: DISARMED");
}

void loop() {
  esp_task_wdt_reset();
  const uint32_t now = millis();

  canReceiveAll(now);

  static uint32_t lastAdc = 0;
  if (now - lastAdc >= ADC_PERIOD_MS) { lastAdc = now; updateRail(); }

  runStateMachine(now);

  static uint32_t lastStatus = 0;
  if (now - lastStatus >= STATUS_PERIOD_MS) {
    lastStatus = now;
    canHealth();
    sendStatus(now);
  }

  updateLed(now);
  delay(1);
}