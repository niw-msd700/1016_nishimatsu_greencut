#include <Arduino.h>
#include <math.h>
#include <string.h>
#include <stdlib.h>
#include <EEPROM.h>
#include "sbus.h"
#include "BumperSensor.h"


// Message structs
// Latest values set by the PC (@T/@R/@L/@P/@E); each stays until changed
struct PcCmd {
  float vx;       // forward, m/s
  float wz;       // turn, rad/s, positive = counter-clockwise (left)
  int rotary;     // -100..100
  int linear;     // -1, 0, 1
  bool polisher;
  bool estop;
};

struct LinakReading {
  uint16_t raw_filt;
  float pos_mm;
};

// One GA500 Modbus read: first register and how many
struct Ga500Read {
  uint16_t reg;
  uint8_t count;
};

struct CmdVel {
  float vx;
  float wz;
  bool valid;
  bool exact;  // true = real units from the PC (no stick deadband/rescale)
};


// Pin definitions
#define DE_RE_PIN 42
#define polisher_S1 46
#define polisher_S2 48
#define emergency_pin 35

#define mRightFWD 30
#define mRightREV 31
#define stopModeR 32
#define m0R 33
#define mbFreeR 34
#define mmRPin 4

#define linak_fwd_pin 36
#define linak_bwd_pin 39
#define linak_feedback A13
// LINAK end-of-stroke signals (24 V, divided 10k/2k on the board)
#define PIN_END_IN 44   // green: fully retracted
#define PIN_END_OUT 45  // yellow: fully extended

// Named by where the ARM is when the switch is hit (seen from above, robot
// facing forward). Positive rotary command turns the arm left.
#define limit_left A15   // bottom sensor, arm turned fully LEFT
#define limit_right A14  // arm turned fully RIGHT
const int LIMIT_HIT_LEVEL = LOW;  // set HIGH if the switches are normally-closed

#define voltage_reader_top A0
#define voltage_reader_bot A1

#define ENC_A 2
#define ENC_B 3
#define ENC_Z 18

// Bumper contact switch: D10 (PB4 / PCINT4), LOW = contact. See BumperSensor.h.
// Debounce: a bump counts after the line was quiet for this long.
const uint16_t BUMPER_DEBOUNCE_MS = 30;
BumperSensor g_bumper(BUMPER_DEBOUNCE_MS);


// Tuning parameters
float left_motor_trim = 1.0f;
float right_motor_trim = 1.0f;

int max_speed = 3800;
int deadband_percent = 5;

const float TH_DB = 8.0f;
const float ST_DB = 8.0f;

const int32_t ACC_NORM = 80;
const int32_t DEC_RUN = 60;
const int32_t ACC_BRAKE = 10;
const int32_t DEC_BRAKE = 10;

// Smooth speed shaping (wheel drive)
// RC stick expo: 0 = linear, 1 = fully cubic (finer control near center).
const float RC_EXPO = 0.5f;
// Exponential ramp toward the target RPM, evaluated every control tick.
// TAU = time constant (~63% of the remaining gap per TAU); MAX_* caps the
// initial kick of the exponential so the start is a linear ramp, not a jump.
const float RAMP_TAU_ACC_MS = 300.0f;
const float RAMP_TAU_DEC_MS = 200.0f;
const float RAMP_MAX_ACC_RPM_S = 6000.0f;
const float RAMP_MAX_DEC_RPM_S = 9000.0f;
const float RAMP_SNAP_RPM = 15.0f;  // close enough: jump to target
// Stick back to neutral = immediate STOP + brake (no ramp down). Partial
// slow-downs while still commanding motion keep using the ramp.
const bool INSTANT_BRAKE_ON_NEUTRAL = true;

const int32_t TORQUE_NORMAL = 1500;
const int32_t TORQUE_ROTATE = 2100;
const int32_t TORQUE_BRAKE = 1500;

bool wasNeutral = false;
bool enable_right = true;
bool enable_left = true;

// Drivetrain geometry (from CAD, 2026-11-02). Used to turn @T m/s and rad/s
// into motor rpm. Effective diameter = wheel seat 221 mm + track body 10 mm.
const float WHEEL_DIAMETER_M = 0.231f;
const float GEAR_RATIO = 100.0f;           // motor turns per drive wheel turn
const float TRACK_WIDTH_M = 0.60112f;      // crawler center to center (701.12 - 100)
// Crawlers skid when turning, so the robot turns slower than geometry says.
// Raise above 1.0 after a spin test (commanded angle / measured angle).
const float TURN_SLIP_FACTOR = 1.0f;
const float TRACK_WIDTH_EFF_M = TRACK_WIDTH_M * TURN_SLIP_FACTOR;

// Full speed of the robot at max_speed motor rpm (~0.46 m/s, ~1.53 rad/s).
float MAX_VX_MPS = (float)max_speed / GEAR_RATIO * PI * WHEEL_DIAMETER_M / 60.0f;
float MAX_WZ_RPS = 2.0f * MAX_VX_MPS / TRACK_WIDTH_EFF_M;

// Drive convention (ROS REP-103): vx > 0 = forward (arm side), wz > 0 = turn
// left (counter-clockwise from above). The motor INVERT flags below make the
// drive output follow it; the RC flags only map the sticks onto it.
// (Checked 2026-11-16: before, the motor signs were reversed and the RC flags
// compensated, so the PC's @T drove backward.)
const bool RC_FORWARD_IS_NEGATIVE = false;
const bool RC_RIGHT_IS_POSITIVE = false;
// Stick right while reversing turns the robot the other way (like a car).
const bool INVERT_STEER_WHEN_REVERSE = true;
// RC only: flips the steer direction when throttle is neutral (rotate on
// point). Not needed since the motor signs follow the drive convention.
const bool INVERT_STEER_IN_PLACE = false;

// Prints "[LIMIT] ..." when a rotary limit switch changes, and every
// second. Set to false when wiring is checked.
const bool DEBUG_LIMITS = false;
// Prints "[LINAK] ..." every 500 ms: raw ADC of the feedback pin plus all
// analog pins A0..A15, to find which pin really follows the actuator.
const bool DEBUG_LINAK = false;
// Prints "[GA500] ..." after every polisher inverter poll (10 per second):
// bytes received, raw hex, and the decoded values or why the reply was rejected.
const bool DEBUG_GA500 = false;
// Prints "[BUMPER] hit ..." for every accepted bump, for the sensitivity test.
const bool DEBUG_BUMPER = true;

const bool INVERT_LEFT_MOTOR = false;  // left driver: + rpm = crawler forward
const bool INVERT_RIGHT_MOTOR = true;  // right driver: - rpm = crawler forward (mirrored)

// Mode selection
// CH8 (index 7) high = MANUAL (RC), low = AUTO (PC). Only the RC switch can
// hand control to the PC.
static constexpr int MODE_CH_INDEX = 7;
static constexpr int SBUS_MID_PULSE = 992;

enum RobotMode : uint8_t { MODE_MANUAL, MODE_AUTO, MODE_SAFE };

// RC link: no SBUS frame for this long, or receiver failsafe = RC lost.
const unsigned long RC_TIMEOUT_MS = 200;
// RC lost while in AUTO: false = keep AUTO as long as PC commands stay fresh,
// true = drop to SAFE (stop everything).
const bool STOP_AUTO_ON_RC_LOSS = false;
unsigned long lastSbusFrameMs = 0;


// PC link (protocol: see PROTOCOL.md)
#define PROTOCOL_VERSION 2
// Every PC command must end with *CS (XOR checksum). The USB serial line to the
// PC damages about 3-4 % of incoming lines while @status is streaming (test
// 2026-11-16), so unchecked lines could run with wrong values.
const bool PC_REQUIRE_CHECKSUM = true;
const unsigned long PC_CMD_TIMEOUT_MS = 300;

PcCmd g_pcCmd = { 0.0f, 0.0f, 0, 0, false, false };
unsigned long g_pcCmdMs = 0;
// Link quality, reported as pcRx / pcErr: valid commands and rejected lines (wrap at 65535)
uint16_t g_pcRxCount = 0;
// @status period set by @S (0 = off); default every control tick (25 Hz)
unsigned long g_statusPeriodMs = 40;
uint16_t g_pcErrCount = 0;

// Last applied outputs, reported in the @status line
RobotMode g_mode = MODE_SAFE;
int32_t g_tgtLeftRpm = 0, g_tgtRightRpm = 0;
int32_t g_cmdLeftRpm = 0, g_cmdRightRpm = 0;
int g_rotaryPct = 0;
int g_linearDir = 0;
bool g_polisherOn = false;
bool g_estopActive = true;


// Encoder state — declared here so EEPROM functions below can reference it
volatile long encoderCount = 0;
volatile bool zPulse = false;

// EEPROM encoder persistence
#define EEPROM_ADDR_ENCODER 0  // 4 bytes (long)
#define EEPROM_ADDR_VALID 4    // 1 byte  (magic)
#define EEPROM_MAGIC 0xA5

const unsigned long EEPROM_SAVE_INTERVAL_MS = 5000;  // save every 5 seconds

void loadEncoderFromEEPROM() {
  uint8_t magic;
  EEPROM.get(EEPROM_ADDR_VALID, magic);

  if (magic == EEPROM_MAGIC) {
    long saved;
    EEPROM.get(EEPROM_ADDR_ENCODER, saved);
    noInterrupts();
    encoderCount = saved;
    interrupts();
    Serial.print("[EEPROM] Encoder restored: ");
    Serial.println(saved);
  } else {
    Serial.println("[EEPROM] No saved encoder — starting from 0");
  }
}

void saveEncoderToEEPROM() {
  noInterrupts();
  long count = encoderCount;
  interrupts();

  EEPROM.put(EEPROM_ADDR_ENCODER, count);
  EEPROM.put(EEPROM_ADDR_VALID, (uint8_t)EEPROM_MAGIC);
}

void resetEncoderEEPROM() {
  long zero = 0L;
  EEPROM.put(EEPROM_ADDR_ENCODER, zero);
  EEPROM.put(EEPROM_ADDR_VALID, (uint8_t)EEPROM_MAGIC);
  noInterrupts();
  encoderCount = 0;
  interrupts();
  Serial.println("[EEPROM] Encoder reset to 0");
}


// Linear actuator feedback
const uint8_t N_SAMPLES = 16;
const float EMA_ALPHA = 0.25f;
float emaRaw = 0;

const uint16_t RAW_MIN = 0;
const uint16_t RAW_MAX = 1017;
const float STROKE_CM = 15.5f;

LinakReading g_linak;
unsigned long g_linak_ms = 0;

float g_rpm = 0.0f;
float g_angle = 0.0f;


// Helpers
static inline float clampf(float v, float lo, float hi) {
  if (v < lo) return lo;
  if (v > hi) return hi;
  return v;
}

float clamp01(float x) {
  if (x < 0.0f) return 0.0f;
  if (x > 1.0f) return 1.0f;
  return x;
}

static inline float applyDeadband(float v, float db) {
  return (fabs(v) < db) ? 0.0f : v;
}

static inline float clampAbs(float v, float maxAbs) {
  if (v > maxAbs) return maxAbs;
  if (v < -maxAbs) return -maxAbs;
  return v;
}

void serial_tx_pump();  // defined below with the PC serial output

// The ADC loops are the slowest part of loop(), so they also keep the PC
// status line flowing (the UART TX buffer holds only 64 bytes).
uint16_t readAvg(uint8_t pin) {
  uint32_t s = 0;
  for (uint8_t i = 0; i < N_SAMPLES; i++) {
    s += analogRead(pin);
    serial_tx_pump();
    delayMicroseconds(400);
  }
  return (uint16_t)(s / N_SAMPLES);
}

uint16_t readAvgN(uint8_t pin, uint8_t n) {
  uint32_t s = 0;
  for (uint8_t i = 0; i < n; i++) {
    s += analogRead(pin);
    serial_tx_pump();
    delayMicroseconds(100);
  }
  return (uint16_t)(s / n);
}


// Linear actuator
void updateLinakFast() {
  uint16_t raw = readAvg(linak_feedback);
  emaRaw = EMA_ALPHA * raw + (1.0f - EMA_ALPHA) * emaRaw;
  g_linak.raw_filt = (uint16_t)(emaRaw + 0.5f);

  float pos01 = (float)((int)g_linak.raw_filt - (int)RAW_MIN)
                / (float)((int)RAW_MAX - (int)RAW_MIN);
  pos01 = clamp01(pos01);
  g_linak.pos_mm = pos01 * STROKE_CM * 10.0f;
  g_linak_ms = millis();
}

LinakReading readLinakPosition() {
  LinakReading r;
  uint16_t raw = readAvg(linak_feedback);
  emaRaw = EMA_ALPHA * raw + (1.0f - EMA_ALPHA) * emaRaw;
  r.raw_filt = (uint16_t)(emaRaw + 0.5f);

  float pos01 = (float)((int)r.raw_filt - (int)RAW_MIN)
                / (float)((int)RAW_MAX - (int)RAW_MIN);
  pos01 = clamp01(pos01);
  r.pos_mm = pos01 * STROKE_CM * 10.0f;
  return r;
}


// Voltage reader
const float VREF = 5.0f;
const float R_TOP = 47000.0f;
const float R_BOT = 10000.0f;
const float DIV_GAIN = (R_TOP + R_BOT) / R_BOT;
const uint8_t VIN_SAMPLES = 8;
const float VIN_EMA_ALPHA = 0.2f;

static float vinEmaTop = 0.0f;
static float vinEmaBot = 0.0f;

float readBattery(uint8_t adcPin, float &emaState) {
  uint16_t adc = readAvgN(adcPin, VIN_SAMPLES);
  if (emaState == 0.0f) emaState = adc;
  emaState = VIN_EMA_ALPHA * adc + (1.0f - VIN_EMA_ALPHA) * emaState;
  float vout = emaState * (VREF / 1023.0f);
  return vout * DIV_GAIN;
}

float readBatteryTop() {
  return readBattery(voltage_reader_top, vinEmaTop);
}
float readBatteryBottom() {
  return readBattery(voltage_reader_bot, vinEmaBot);
}


// Encoder

const int PPR = 1000;
const int CPR = PPR * 4;

void onEncoderA() {
  if (digitalRead(ENC_A) == digitalRead(ENC_B)) encoderCount++;
  else encoderCount--;
}

void onEncoderB() {
  if (digitalRead(ENC_A) != digitalRead(ENC_B)) encoderCount++;
  else encoderCount--;
}

void onEncoderZ() {
  zPulse = true;
}

void setupEncoder() {
  pinMode(ENC_A, INPUT_PULLUP);
  pinMode(ENC_B, INPUT_PULLUP);
  pinMode(ENC_Z, INPUT_PULLUP);
  attachInterrupt(digitalPinToInterrupt(ENC_A), onEncoderA, CHANGE);
  attachInterrupt(digitalPinToInterrupt(ENC_B), onEncoderB, CHANGE);
  attachInterrupt(digitalPinToInterrupt(ENC_Z), onEncoderZ, RISING);
}

float getAngleDeg() {
  noInterrupts();
  long count = encoderCount;
  interrupts();
  return (float)(count % CPR) / (float)CPR * 360.0f;
}

void updateEncoderData() {
  static long lastCount = 0;
  static unsigned long lastMs = 0;

  unsigned long now = millis();
  unsigned long dt = now - lastMs;
  if (dt < 20) return;

  noInterrupts();
  long count = encoderCount;
  interrupts();

  g_angle = (float)(count % CPR) / (float)CPR * 360.0f;
  g_rpm = (float)(count - lastCount) / (float)CPR * (60000.0f / (float)dt);
  lastCount = count;
  lastMs = now;
}


// SBUS
static constexpr bool SBUS_INVERTED = false;
bfs::SbusRx sbus_rx(&Serial1, SBUS_INVERTED);
bfs::SbusData sbus_data;

int sbusChannels[16];
bool sbusFrameLost = false;
bool sbusFailsafe = false;
float percent[16];

static constexpr int SBUS_14_MIN = 368;
static constexpr int SBUS_14_MID = 1024;
static constexpr int SBUS_14_MAX = 1680;
static constexpr int SBUS_5_16_MIN = 144;
static constexpr int SBUS_5_16_MID = 1024;
static constexpr int SBUS_5_16_MAX = 1904;
static constexpr float SBUS_ZERO_DZ = 3.0f;

float sbusToPercentNormalized(int raw, int minP, int midP, int maxP,
                              float dz = 3.0f) {
  raw = constrain(raw, minP, maxP);
  float p = 0.0f;
  if (raw < midP) p = -100.0f * ((float)(midP - raw) / (float)(midP - minP));
  else if (raw > midP) p = 100.0f * ((float)(raw - midP) / (float)(maxP - midP));
  if (fabs(p) < dz) p = 0.0f;
  return clampf(p, -100.0f, 100.0f);
}

void readAllChannels(float out[16]) {
  for (int i = 0; i < 16; i++) {
    if (i < 4)
      out[i] = sbusToPercentNormalized(sbusChannels[i],
                                       SBUS_14_MIN, SBUS_14_MID, SBUS_14_MAX, SBUS_ZERO_DZ);
    else
      out[i] = sbusToPercentNormalized(sbusChannels[i],
                                       SBUS_5_16_MIN, SBUS_5_16_MID, SBUS_5_16_MAX, SBUS_ZERO_DZ);
  }
}


// Modbus RS-485
#define MB_SERIAL Serial2
#define MB_BAUD 230400
#define SLAVE_1 0x01
#define SLAVE_2 0x02

static bool son1 = false;
static bool son2 = false;

uint16_t crc16_modbus(const uint8_t *data, int len) {
  uint16_t crc = 0xFFFF;
  for (int i = 0; i < len; i++) {
    crc ^= data[i];
    for (int b = 0; b < 8; b++) {
      if (crc & 1) crc = (crc >> 1) ^ 0xA001;
      else crc >>= 1;
    }
  }
  return crc;
}

static inline void rs485_tx() {
  digitalWrite(DE_RE_PIN, HIGH);
  delayMicroseconds(150);
}
static inline void rs485_rx() {
  MB_SERIAL.flush();
  delayMicroseconds(150);
  digitalWrite(DE_RE_PIN, LOW);
  delayMicroseconds(100);
}

static inline void put_i32_be(uint8_t *p, int32_t v) {
  p[0] = (v >> 24) & 0xFF;
  p[1] = (v >> 16) & 0xFF;
  p[2] = (v >> 8) & 0xFF;
  p[3] = v & 0xFF;
}

void modbus_send(const uint8_t *pdu, int lenNoCrc) {
  uint8_t buf[128];
  if (lenNoCrc + 2 > (int)sizeof(buf)) return;
  memcpy(buf, pdu, lenNoCrc);
  uint16_t crc = crc16_modbus(buf, lenNoCrc);
  buf[lenNoCrc] = crc & 0xFF;
  buf[lenNoCrc + 1] = (crc >> 8) & 0xFF;
  delayMicroseconds(400);
  while (MB_SERIAL.available()) MB_SERIAL.read();
  rs485_tx();
  MB_SERIAL.write(buf, lenNoCrc + 2);
  MB_SERIAL.flush();
  rs485_rx();
  delayMicroseconds(300);
  while (MB_SERIAL.available()) MB_SERIAL.read();
  delay(4);
}

static inline uint16_t sonBit(uint8_t id) {
  return (id == SLAVE_1) ? (son1 ? 1 : 0) : (son2 ? 1 : 0);
}

void write_cmd2_lower(uint8_t slaveId, uint16_t lower) {
  uint8_t f[] = {
    slaveId, 0x10, 0x00, 0x7C, 0x00, 0x02, 0x04,
    0x00, 0x00,
    (uint8_t)((lower >> 8) & 0xFF),
    (uint8_t)(lower & 0xFF)
  };
  modbus_send(f, sizeof(f));
}

void set_son(uint8_t slaveId, bool on) {
  if (slaveId == SLAVE_1) son1 = on;
  if (slaveId == SLAVE_2) son2 = on;
  write_cmd2_lower(slaveId, on ? 0x0001 : 0x0000);
}

void stop_pulse(uint8_t slaveId) {
  const uint16_t STOP_BIT = (1u << 5);
  uint16_t keep = sonBit(slaveId);
  write_cmd2_lower(slaveId, keep | STOP_BIT);
  delay(5);
  write_cmd2_lower(slaveId, keep);
}

// Direct data operation trigger (0066h, HP-5142E p.79):
//  1  = normal start, acc/dec in the driver's parameter unit (default ms)
//  16 = unit specified start, velocity r/min, acc/dec as rate (r/min)/s
const int32_t DD_TRIGGER_NORMAL = 1;
const int32_t DD_TRIGGER_RPM_RATE = 16;

void direct_velocity(uint8_t slaveId, int32_t rpm, int32_t acc, int32_t dec,
                     int32_t torqueLimit = TORQUE_NORMAL,
                     int32_t trigger = DD_TRIGGER_NORMAL) {
  uint8_t f[35];
  int i = 0;
  f[i++] = slaveId;
  f[i++] = 0x10;
  f[i++] = 0x00;
  f[i++] = 0x5A;
  f[i++] = 0x00;
  f[i++] = 0x0E;
  f[i++] = 0x1C;
  uint8_t *d = &f[i];
  put_i32_be(d + 0, 0x00000030);
  put_i32_be(d + 4, 0);
  put_i32_be(d + 8, rpm);
  put_i32_be(d + 12, acc);
  put_i32_be(d + 16, dec);
  put_i32_be(d + 20, torqueLimit);
  put_i32_be(d + 24, trigger);
  modbus_send(f, sizeof(f));
}

void write_param_32(uint8_t slaveId, uint16_t regAddr, int32_t value) {
  uint8_t f[] = {
    slaveId, 0x10,
    (uint8_t)((regAddr >> 8) & 0xFF), (uint8_t)(regAddr & 0xFF),
    0x00, 0x02, 0x04,
    (uint8_t)((value >> 24) & 0xFF), (uint8_t)((value >> 16) & 0xFF),
    (uint8_t)((value >> 8) & 0xFF), (uint8_t)(value & 0xFF)
  };
  modbus_send(f, sizeof(f));
  delay(10);
}

void brake_blv_both_now() {
  stop_pulse(SLAVE_1);
  delay(5);
  stop_pulse(SLAVE_2);
  delay(5);
  direct_velocity(SLAVE_1, 0, ACC_BRAKE, DEC_BRAKE, TORQUE_BRAKE);
  delay(5);
  direct_velocity(SLAVE_2, 0, ACC_BRAKE, DEC_BRAKE, TORQUE_BRAKE);
  delay(5);
}

void hold_zero_blv() {
  direct_velocity(SLAVE_1, 0, ACC_BRAKE, DEC_BRAKE, TORQUE_BRAKE);
  delay(5);
  direct_velocity(SLAVE_2, 0, ACC_BRAKE, DEC_BRAKE, TORQUE_BRAKE);
  delay(5);
}


// Limit switch & rotary motor
void stop_rotary() {
  digitalWrite(mRightFWD, LOW);
  digitalWrite(mRightREV, LOW);
  digitalWrite(mbFreeR, LOW);
  analogWrite(mmRPin, 0);
}

int max_speed_rotary = 100;

static inline bool limitHit(uint8_t pin) {
  return digitalRead(pin) == LIMIT_HIT_LEVEL;
}

// Positive rotary command: arm turns left until the left limit.
void rotary_turn_left(int speed) {
  if (!limitHit(limit_left)) {
    digitalWrite(mbFreeR, HIGH);
    digitalWrite(mRightFWD, LOW);
    digitalWrite(mRightREV, HIGH);
    analogWrite(mmRPin, speed);
  } else {
    stop_rotary();
  }
}

void rotary_turn_right(int speed) {
  if (!limitHit(limit_right)) {
    digitalWrite(mbFreeR, HIGH);
    digitalWrite(mRightFWD, HIGH);
    digitalWrite(mRightREV, LOW);
    analogWrite(mmRPin, speed);
  } else {
    stop_rotary();
  }
}

void rotary_from_percent(float p) {
  int speed_rotary = abs((int)(p / 100.0f * max_speed_rotary));
  g_rotaryPct = (fabs(p) > 30) ? (int)p : 0;
  if (p > 30) rotary_turn_left(speed_rotary);
  else if (p < -30) rotary_turn_right(speed_rotary);
  else stop_rotary();
}

void linear_from_percent(float p) {
  g_linearDir = (p > 30) ? 1 : (p < -30) ? -1 : 0;
  if (p < -30) {
    digitalWrite(linak_fwd_pin, HIGH);
    digitalWrite(linak_bwd_pin, LOW);
  } else if (p > 30) {
    digitalWrite(linak_bwd_pin, HIGH);
    digitalWrite(linak_fwd_pin, LOW);
  } else {
    digitalWrite(linak_fwd_pin, LOW);
    digitalWrite(linak_bwd_pin, LOW);
  }
}


// PC serial output without blocking: the status line is copied to a buffer
// and loop() hands the UART only as many bytes as fit in its TX buffer, so a
// long line never stalls SBUS reading or motor control. Anything else printed
// to Serial must call serial_tx_finish() first so lines never interleave.
static char g_txBuf[512];
static uint16_t g_txLen = 0, g_txPos = 0;

void serial_tx_pump() {
  while (g_txPos < g_txLen) {
    int room = Serial.availableForWrite();
    if (room <= 0) return;
    uint16_t n = min((uint16_t)room, (uint16_t)(g_txLen - g_txPos));
    Serial.write((const uint8_t *)g_txBuf + g_txPos, n);
    g_txPos += n;
  }
}

void serial_tx_finish() {
  while (g_txPos < g_txLen) serial_tx_pump();
}


// GA500 inverter (polisher) monitor — own RS-485 bus on Serial3
// (TX 14, RX 15, DE/RE 43). GA500 settings: H5-01 = 3 (slave), H5-02 = 8
// (115.2k), H5-03 = 1 (even parity). Current scaling was checked against
// the GA500 keypad (0.99 A).
// Non-blocking: the request is sent, and the reply is collected on later
// loop() passes, so a missing GA500 never delays the wheel motors.
#define GA_SERIAL Serial3
#define GA_BAUD 115200
#define GA500_DE_RE_PIN 43
#define GA500_SLAVE 0x03
// Reads (GA500 Technical Reference, Table 6.16 and the U monitors).
// The fast block goes every other slot (5 per second); the slow ones take
// turns in the slots between, so each is refreshed about every 0.8 s.
const Ga500Read GA500_FAST = { 0x0020, 8 };  // 0020 status 1, 0021 fault bits, 0022 -, 0023 freq ref,
                                             // 0024 output freq (0.01 Hz), 0025 voltage (0.1 V),
                                             // 0026 current (0.1 A), 0027 output power (0.01 kW)
const Ga500Read GA500_SLOW[] = {
  { 0x0031, 1 },  // U1-07 DC bus voltage (1 V)
  { 0x0068, 1 },  // U4-08 heatsink temperature (1 °C)
  { 0x007F, 2 },  // 007F minor fault (alarm) code, 0080 U2-01 current fault code
  { 0x0098, 2 },  // U4-01 cumulative operation time: 0098 = hours / 10, 0099 = last digit
};
const uint8_t GA500_MAX_COUNT = 8;
const unsigned long GA500_SLOT_MS = 100;
const unsigned long GA500_REPLY_TIMEOUT_MS = 50;
const uint8_t GA500_MAX_MISSES = 4;  // polOk = 0 after this many lost replies in a row

float g_polisherHz = 0.0f;
float g_polisherV = 0.0f;
float g_polisherA = 0.0f;
float g_polisherKW = 0.0f;
uint16_t g_polisherStatus = 0;     // 0020h: bit0 run, bit2 ready, bit3 fault
uint16_t g_polisherFaultBits = 0;  // 0021h
uint16_t g_polisherDcV = 0;
int16_t g_polisherTempC = 0;
uint16_t g_polisherAlarmCode = 0;  // 0 = none
uint16_t g_polisherFaultCode = 0;  // 0 = none
uint32_t g_polisherHours = 0;
bool g_polisherOk = false;

void ga500_begin() {
  pinMode(GA500_DE_RE_PIN, OUTPUT);
  digitalWrite(GA500_DE_RE_PIN, LOW);
  GA_SERIAL.begin(GA_BAUD, SERIAL_8E1);
}

static void ga500_store(const Ga500Read &r, const uint8_t *data) {
  uint16_t w[GA500_MAX_COUNT];
  for (uint8_t i = 0; i < r.count; i++) w[i] = ((uint16_t)data[2 * i] << 8) | data[2 * i + 1];
  switch (r.reg) {
    case 0x0020:
      g_polisherStatus = w[0];
      g_polisherFaultBits = w[1];
      g_polisherHz = w[4] / 100.0f;
      g_polisherV = w[5] / 10.0f;
      g_polisherA = w[6] / 10.0f;
      g_polisherKW = w[7] / 100.0f;
      break;
    case 0x0031: g_polisherDcV = w[0]; break;
    case 0x0068: g_polisherTempC = (int16_t)w[0]; break;
    case 0x007F: g_polisherAlarmCode = w[0]; g_polisherFaultCode = w[1]; break;
    case 0x0098: g_polisherHours = (uint32_t)w[0] * 10 + w[1]; break;
  }
}

void ga500_poll() {
  static bool waiting = false;
  static unsigned long sentMs = 0;
  static uint8_t slot = 0, slowIdx = 0;
  static Ga500Read cur = GA500_FAST;
  static uint8_t rx[5 + 2 * GA500_MAX_COUNT];
  static uint8_t rxLen = 0;
  static uint8_t misses = GA500_MAX_MISSES;
  unsigned long now = millis();

  if (!waiting) {
    if (now - sentMs < GA500_SLOT_MS) return;
    if (slot++ % 2 == 0) cur = GA500_FAST;
    else cur = GA500_SLOW[slowIdx++ % (sizeof(GA500_SLOW) / sizeof(GA500_SLOW[0]))];
    uint8_t req[8] = { GA500_SLAVE, 0x03, (uint8_t)(cur.reg >> 8), (uint8_t)(cur.reg & 0xFF), 0x00, cur.count, 0, 0 };
    uint16_t crc = crc16_modbus(req, 6);
    req[6] = crc & 0xFF;
    req[7] = crc >> 8;
    while (GA_SERIAL.available()) GA_SERIAL.read();
    digitalWrite(GA500_DE_RE_PIN, HIGH);
    delayMicroseconds(100);
    GA_SERIAL.write(req, sizeof(req));
    GA_SERIAL.flush();
    delayMicroseconds(100);
    digitalWrite(GA500_DE_RE_PIN, LOW);
    sentMs = now;
    rxLen = 0;
    waiting = true;
    return;
  }

  const uint8_t want = 5 + 2 * cur.count;
  while (GA_SERIAL.available() && rxLen < want) rx[rxLen++] = GA_SERIAL.read();
  if (rxLen < want && now - sentMs < GA500_REPLY_TIMEOUT_MS) return;  // still waiting
  waiting = false;

  uint16_t crc = crc16_modbus(rx, want - 2);
  bool good = rxLen == want && rx[0] == GA500_SLAVE && rx[1] == 0x03 && rx[2] == 2 * cur.count &&
              rx[want - 2] == (crc & 0xFF) && rx[want - 1] == (crc >> 8);
  if (DEBUG_GA500) {
    serial_tx_finish();
    Serial.print("[GA500] reg=");
    Serial.print(cur.reg, HEX);
    Serial.print(" rx=");
    Serial.print(rxLen);
    Serial.print('/');
    Serial.print(want);
    Serial.print(" :");
    for (uint8_t i = 0; i < rxLen; i++) {
      Serial.print(' ');
      if (rx[i] < 0x10) Serial.print('0');
      Serial.print(rx[i], HEX);
    }
    if (good) Serial.print(" OK");
    else if (rxLen == 0) Serial.print(" NO REPLY (wiring, DE/RE, baud/parity or H5-01 slave address)");
    else if (rxLen >= 2 && rx[1] == 0x83) Serial.print(" EXCEPTION (GA500 rejected the register read)");
    else if (rxLen < want) Serial.print(" SHORT REPLY");
    else Serial.print(" BAD CRC/ADDRESS");
    Serial.println();
  }
  if (good) {
    ga500_store(cur, rx + 3);
    misses = 0;
  } else if (misses < GA500_MAX_MISSES) {
    misses++;
  }
  g_polisherOk = misses < GA500_MAX_MISSES;
  if (!g_polisherOk) {
    g_polisherHz = g_polisherV = g_polisherA = g_polisherKW = 0.0f;
    g_polisherStatus = g_polisherFaultBits = g_polisherDcV = 0;
    g_polisherTempC = 0;
  }
}


// Polisher & emergency
void polish_start() {
  digitalWrite(polisher_S1, HIGH);
  digitalWrite(polisher_S2, HIGH);
  g_polisherOn = true;
}

void polish_stop() {
  digitalWrite(polisher_S1, LOW);
  digitalWrite(polisher_S2, LOW);
  g_polisherOn = false;
  delay(2);
}

void polisher_from_percent(float p) {
  if (p > 52) polish_start();
  else if (p < -50) polish_stop();
}

void emergency_from_percent(float p) {
  static bool emergencyState = false;
  if (p > 60.0f) emergencyState = true;
  else if (p < 40.0f) emergencyState = false;
  digitalWrite(emergency_pin, emergencyState ? LOW : HIGH);
  g_estopActive = emergencyState;
}

void emergency_set(bool active) {
  digitalWrite(emergency_pin, active ? LOW : HIGH);
  g_estopActive = active;
}

void emergency_force_active() {
  emergency_set(true);
}


// Drive
int32_t rpmFromPercent(float p) {
  const float db = (float)deadband_percent;
  if (fabs(p) < db) return 0;
  float sign = (p > 0) ? 1.0f : -1.0f;
  float abs_p = fabs(p);
  float scaled = (abs_p - db) / (100.0f - db) * 100.0f;
  scaled = clampf(scaled, 0.0f, 100.0f);
  return (int32_t)(sign * scaled / 100.0f * (float)max_speed);
}

// Stick expo, pct in -100..100: (1-e)*x + e*x^3.
static inline float expoCurve(float pct, float expo) {
  float x = pct / 100.0f;
  return 100.0f * ((1.0f - expo) * x + expo * x * x * x);
}

// One control tick of the RPM ramp: exponential approach toward target,
// with the per-tick change capped by the max accel/decel rate.
static float rampToward(float cur, float target, float dtMs) {
  bool speedingUp = (fabs(target) > fabs(cur)) && (target * cur >= 0.0f);
  float tau = speedingUp ? RAMP_TAU_ACC_MS : RAMP_TAU_DEC_MS;
  float maxRate = speedingUp ? RAMP_MAX_ACC_RPM_S : RAMP_MAX_DEC_RPM_S;
  float step = (target - cur) * (1.0f - expf(-dtMs / tau));
  float maxStep = maxRate * dtMs / 1000.0f;
  cur += clampf(step, -maxStep, maxStep);
  if (fabs(target - cur) < RAMP_SNAP_RPM) cur = target;
  return cur;
}

CmdVel rc_to_cmdvel() {
  float th_cmd = percent[1];
  float st_cmd = percent[3];
  if (RC_FORWARD_IS_NEGATIVE) th_cmd = -th_cmd;
  if (!RC_RIGHT_IS_POSITIVE) st_cmd = -st_cmd;
  th_cmd = applyDeadband(th_cmd, TH_DB);
  st_cmd = applyDeadband(st_cmd, ST_DB);
  th_cmd = expoCurve(th_cmd, RC_EXPO);
  st_cmd = expoCurve(st_cmd, RC_EXPO);
  if (INVERT_STEER_IN_PLACE && th_cmd == 0.0f) st_cmd = -st_cmd;
  CmdVel cmd;
  cmd.vx = (th_cmd / 100.0f) * MAX_VX_MPS;
  cmd.wz = (st_cmd / 100.0f) * MAX_WZ_RPS;
  cmd.valid = true;
  cmd.exact = false;
  if (INVERT_STEER_WHEN_REVERSE && cmd.vx < 0.0f) cmd.wz = -cmd.wz;
  return cmd;
}

void drive_from_cmdvel(const CmdVel &cmdIn) {
  if (!cmdIn.valid) return;

  CmdVel cmd = cmdIn;
  cmd.vx = clampAbs(cmd.vx, MAX_VX_MPS);
  cmd.wz = clampAbs(cmd.wz, MAX_WZ_RPS);

  float th_cmd = 0.0f, st_cmd = 0.0f;
  if (fabs(MAX_VX_MPS) > 1e-6f) th_cmd = (cmd.vx / MAX_VX_MPS) * 100.0f;
  if (fabs(MAX_WZ_RPS) > 1e-6f) st_cmd = (cmd.wz / MAX_WZ_RPS) * 100.0f;
  th_cmd = clampf(th_cmd, -100.0f, 100.0f);
  st_cmd = clampf(st_cmd, -100.0f, 100.0f);

  bool neutralNow = (fabs(th_cmd) < 0.5f && fabs(st_cmd) < 0.5f);
  bool isRotating = (fabs(th_cmd) < 0.5f && fabs(st_cmd) > 0.5f);
  int32_t torque = isRotating ? TORQUE_ROTATE : TORQUE_NORMAL;

  // With MAX_WZ_RPS = 2*MAX_VX_MPS/W, this is exact differential-drive
  // kinematics: wheel % = (vx -/+ wz*W/2) / MAX_VX_MPS.
  float left = (th_cmd - st_cmd) * left_motor_trim;
  float right = (th_cmd + st_cmd) * right_motor_trim;

  int32_t targetLeft, targetRight;
  if (cmd.exact) {
    // PC: scale both wheels down together so the curve radius is kept.
    float peak = max(fabs(left), fabs(right));
    if (peak > 100.0f) {
      left *= 100.0f / peak;
      right *= 100.0f / peak;
    }
    targetLeft = (int32_t)(left / 100.0f * (float)max_speed);
    targetRight = (int32_t)(right / 100.0f * (float)max_speed);
  } else {
    targetLeft = rpmFromPercent(clampf(left, -100.0f, 100.0f));
    targetRight = rpmFromPercent(clampf(right, -100.0f, 100.0f));
  }
  if (INVERT_LEFT_MOTOR) targetLeft = -targetLeft;
  if (INVERT_RIGHT_MOTOR) targetRight = -targetRight;

  // Ramp the actual commanded RPM toward the target (stick release ramps
  // down too, instead of an instant stop).
  static float curLeft = 0.0f;
  static float curRight = 0.0f;
  static unsigned long lastRampMs = 0;
  unsigned long now = millis();
  float dtMs = clampf((float)(now - lastRampMs), 1.0f, 100.0f);
  lastRampMs = now;
  if (neutralNow && INSTANT_BRAKE_ON_NEUTRAL) {
    curLeft = 0.0f;
    curRight = 0.0f;
  } else {
    curLeft = rampToward(curLeft, (float)targetLeft, dtMs);
    curRight = rampToward(curRight, (float)targetRight, dtMs);
  }
  g_tgtLeftRpm = targetLeft;
  g_tgtRightRpm = targetRight;
  g_cmdLeftRpm = (int32_t)curLeft;
  g_cmdRightRpm = (int32_t)curRight;

  // Fully stopped: brake/hold once, then stay quiet until moving again.
  if (neutralNow && curLeft == 0.0f && curRight == 0.0f) {
    if (!wasNeutral) {
      brake_blv_both_now();
      wasNeutral = true;
    }
    return;
  }
  wasNeutral = false;

  int32_t leftRpm = (int32_t)curLeft;
  int32_t rightRpm = (int32_t)curRight;

  static int32_t lastLeftRpm = 0;
  static int32_t lastRightRpm = 0;
  static unsigned long lastSentMs = 0;
  const unsigned long REFRESH_MS = 200;

  bool changed = (leftRpm != lastLeftRpm || rightRpm != lastRightRpm);
  bool timeout = (now - lastSentMs >= REFRESH_MS);
  if (!changed && !timeout) return;

  lastLeftRpm = leftRpm;
  lastRightRpm = rightRpm;
  lastSentMs = now;

  // Driver ramps between ticks at the same max rate (r/min/s), so each
  // software step is interpolated instead of applied as a jump.
  direct_velocity(SLAVE_1, leftRpm, (int32_t)RAMP_MAX_ACC_RPM_S, (int32_t)RAMP_MAX_DEC_RPM_S,
                  torque, DD_TRIGGER_RPM_RATE);
  delay(5);
  direct_velocity(SLAVE_2, rightRpm, (int32_t)RAMP_MAX_ACC_RPM_S, (int32_t)RAMP_MAX_DEC_RPM_S,
                  torque, DD_TRIGGER_RPM_RATE);
}


// PC link protocol (full spec: PROTOCOL.md)
// PC -> robot, one command per line, typeable in the Serial Monitor:
//   @T vx wz | @R pct | @L dir | @P on | @E on | @Z
// Values may be separated by spaces or commas. An optional "*CS" suffix
// (XOR of the bytes between '@' and '*', 2 hex digits) is checked if present.
// Robot -> PC: one @status line with name=value fields every control tick,
// plus @boot, @ok and @error.

static uint8_t xorChecksum(const char *s, size_t len) {
  uint8_t cs = 0;
  for (size_t i = 0; i < len; i++) cs ^= (uint8_t)s[i];
  return cs;
}

static void send_error(const char *what, const char *line) {
  char buf[128];
  g_pcErrCount++;
  serial_tx_finish();
  int len = snprintf(buf, sizeof(buf), "@error,%s,%s\n", what, line);
  if (len > 0 && len < (int)sizeof(buf)) Serial.write(buf, len);
}

static bool parseFloat(char *tok, float &out) {
  if (!tok) return false;
  char *end = nullptr;
  out = (float)strtod(tok, &end);
  return end != tok && *end == '\0';
}

// Handles one complete line (without '\n').
void handle_pc_line(char *line) {
  if (line[0] != '@') return;

  char *star = strchr(line, '*');
  if (star) {
    uint8_t want = (uint8_t)strtoul(star + 1, nullptr, 16);
    if (strlen(star) != 3 || xorChecksum(line + 1, star - line - 1) != want) {
      send_error("checksum", line);
      return;
    }
    *star = '\0';
  } else if (PC_REQUIRE_CHECKSUM) {
    send_error("checksum required", line);
    return;
  }

  char echo[48];
  strncpy(echo, line, sizeof(echo) - 1);
  echo[sizeof(echo) - 1] = '\0';

  const char *SEP = " ,\t";
  char *name = strtok(line, SEP);
  if (!name || strlen(name) != 2) {
    send_error("unknown command", echo);
    return;
  }
  char cmd = toupper(name[1]);

  if (cmd == 'Z') {
    serial_tx_finish();
    resetEncoderEEPROM();
    Serial.println("@ok,Z");
    g_pcCmdMs = millis();
    g_pcRxCount++;
    return;
  }

  float a, b;
  if (!parseFloat(strtok(nullptr, SEP), a)) {
    send_error("missing value", echo);
    return;
  }

  switch (cmd) {
    case 'T':
      if (!parseFloat(strtok(nullptr, SEP), b)) {
        send_error("missing value", echo);
        return;
      }
      g_pcCmd.vx = clampAbs(a, MAX_VX_MPS);
      g_pcCmd.wz = clampAbs(b, MAX_WZ_RPS);
      break;
    case 'R': g_pcCmd.rotary = constrain((int)a, -100, 100); break;
    case 'L': g_pcCmd.linear = (a > 0.5f) ? 1 : (a < -0.5f) ? -1 : 0; break;
    case 'P': g_pcCmd.polisher = (a > 0.5f); break;
    case 'E': g_pcCmd.estop = (a > 0.5f); break;
    case 'S':  // status rate in Hz, 0 = off, 1..25
      g_statusPeriodMs = (a < 0.5f) ? 0 : (unsigned long)(1000.0f / clampf(a, 1.0f, 25.0f));
      break;
    default:
      send_error("unknown command", echo);
      return;
  }
  g_pcCmdMs = millis();
  g_pcRxCount++;
}

// Drains the USB serial RX buffer; called every loop in every mode so the PC
// link state is always known (commands are only applied in AUTO).
void read_pc_serial() {
  static char line[96];
  static uint8_t idx = 0;
  static bool overflow = false;

  while (Serial.available() > 0) {
    char c = (char)Serial.read();
    if (c == '\r' || c == '\n') {
      if (overflow) send_error("line too long", "");
      else if (idx > 0) {
        line[idx] = '\0';
        handle_pc_line(line);
      }
      idx = 0;
      overflow = false;
    } else if (idx < sizeof(line) - 1) {
      line[idx++] = c;
    } else {
      overflow = true;
    }
  }
}


// Telemetry — one @status line of name=value fields per control tick
// Build full line into buffer then send in one write
void sendStatus(bool rcOk, bool pcOk) {
  static const char *const MODE_NAMES[] = { "MANUAL", "AUTO", "SAFE" };

  noInterrupts();
  long encSnap = encoderCount;
  interrupts();

  // AVR snprintf does not support %f — use dtostrf to convert floats first
  // Robot speed from the commanded (ramped) wheel rpm — not measured.
  float rpmL = INVERT_LEFT_MOTOR ? -g_cmdLeftRpm : g_cmdLeftRpm;
  float rpmR = INVERT_RIGHT_MOTOR ? -g_cmdRightRpm : g_cmdRightRpm;
  const float MPS_PER_RPM = PI * WHEEL_DIAMETER_M / (60.0f * GEAR_RATIO);
  float vL = rpmL * MPS_PER_RPM, vR = rpmR * MPS_PER_RPM;

  char sPos[10], sAngle[10], sRpm[10], sBatT[10], sBatB[10], sVx[10], sWz[10];
  if (g_txPos < g_txLen) return;  // previous line still going out: skip this tick

  char sPolA[8], sPolHz[8], sPolV[8], sPolKW[10];
  dtostrf(g_polisherKW, 1, 2, sPolKW);
  dtostrf(g_polisherA, 1, 1, sPolA);
  dtostrf(g_polisherHz, 1, 2, sPolHz);
  dtostrf(g_polisherV, 1, 1, sPolV);
  dtostrf((vL + vR) / 2.0f, 1, 3, sVx);
  dtostrf((vR - vL) / TRACK_WIDTH_EFF_M, 1, 3, sWz);
  dtostrf(g_linak.pos_mm, 1, 1, sPos);
  dtostrf(g_angle, 1, 1, sAngle);
  dtostrf(g_rpm, 1, 1, sRpm);
  dtostrf(readBatteryTop(), 1, 2, sBatT);
  dtostrf(readBatteryBottom(), 1, 2, sBatB);

  int len = snprintf(g_txBuf, sizeof(g_txBuf),
    "@status,mode=%s,rc=%d,pc=%d,estop=%d"
    ",tgtL=%ld,tgtR=%ld,cmdL=%ld,cmdR=%ld"
    ",rotary=%d,linear=%d,polisher=%d,linak=%s"
    ",limR=%d,limL=%d,enc=%ld,deg=%s,rpm=%s,batT=%s,batB=%s"
    ",vx=%s,wz=%s,polOk=%d,polA=%s,polHz=%s,polV=%s"
    ",linakRaw=%u,endIn=%d,endOut=%d"
    ",polRun=%d,polReady=%d,polFault=%d,polFaultCode=%u,polAlarmCode=%u"
    ",polKW=%s,polDcV=%u,polTemp=%d,polHours=%lu,pcRx=%u,pcErr=%u"
    ",bumper=%d,bumpN=%u\n",
    MODE_NAMES[g_mode], rcOk ? 1 : 0, pcOk ? 1 : 0, g_estopActive ? 1 : 0,
    (long)g_tgtLeftRpm, (long)g_tgtRightRpm, (long)g_cmdLeftRpm, (long)g_cmdRightRpm,
    g_rotaryPct, g_linearDir, g_polisherOn ? 1 : 0, sPos,
    limitHit(limit_right) ? 1 : 0, limitHit(limit_left) ? 1 : 0,
    encSnap, sAngle, sRpm, sBatT, sBatB, sVx, sWz,
    g_polisherOk ? 1 : 0, sPolA, sPolHz, sPolV,
    g_linak.raw_filt, digitalRead(PIN_END_IN), digitalRead(PIN_END_OUT),
    (g_polisherStatus & 0x01) ? 1 : 0, (g_polisherStatus & 0x04) ? 1 : 0, (g_polisherStatus & 0x08) ? 1 : 0,
    g_polisherFaultCode, g_polisherAlarmCode,
    sPolKW, g_polisherDcV, g_polisherTempC, (unsigned long)g_polisherHours, g_pcRxCount, g_pcErrCount,
    g_bumper.isPressed() ? 1 : 0, g_bumper.triggerCount());
  if (len > 0 && len < (int)sizeof(g_txBuf)) {
    g_txLen = len;
    g_txPos = 0;
    serial_tx_pump();
  }
}


void setup() {
  // 250000 is exact on a 16 MHz AVR (230400 runs 3.5 % slow and lost ~5 % of PC
  // commands with the board's USB-serial chip, test 2026-11-16).
  Serial.begin(250000);
  delay(300);

  MB_SERIAL.begin(MB_BAUD, SERIAL_8E1);
  sbus_rx.Begin();

  pinMode(DE_RE_PIN, OUTPUT);
  digitalWrite(DE_RE_PIN, LOW);
  pinMode(linak_fwd_pin, OUTPUT);
  pinMode(linak_bwd_pin, OUTPUT);
  pinMode(polisher_S1, OUTPUT);
  pinMode(polisher_S2, OUTPUT);
  pinMode(mRightFWD, OUTPUT);
  pinMode(mRightREV, OUTPUT);
  pinMode(stopModeR, OUTPUT);
  pinMode(m0R, OUTPUT);
  pinMode(mbFreeR, OUTPUT);
  pinMode(mmRPin, OUTPUT);
  pinMode(emergency_pin, OUTPUT);
  pinMode(limit_right, INPUT_PULLUP);
  pinMode(limit_left, INPUT_PULLUP);

  // Force pins 20 & 21 LOW to avoid interfering with limit switches
  // (hardware fix preferred — disconnect these pins)
  pinMode(20, OUTPUT);
  digitalWrite(20, LOW);
  pinMode(21, OUTPUT);
  digitalWrite(21, LOW);

  digitalWrite(mRightFWD, LOW);
  digitalWrite(mRightREV, LOW);
  digitalWrite(stopModeR, LOW);
  digitalWrite(m0R, HIGH);
  digitalWrite(mbFreeR, HIGH);
  digitalWrite(mmRPin, LOW);
  digitalWrite(linak_fwd_pin, LOW);
  digitalWrite(linak_bwd_pin, LOW);
  polish_stop();
  digitalWrite(emergency_pin, HIGH);

  ga500_begin();

  pinMode(PIN_END_IN, INPUT);
  pinMode(PIN_END_OUT, INPUT);
  pinMode(voltage_reader_top, INPUT);
  pinMode(voltage_reader_bot, INPUT);

  // Init linear actuator EMA
  uint16_t r0 = readAvg(linak_feedback);
  emaRaw = r0;

  // Setup encoder and restore position from EEPROM
  setupEncoder();
  loadEncoderFromEEPROM();

  g_bumper.begin();

  set_son(SLAVE_1, true);
  delay(200);
  set_son(SLAVE_2, true);
  delay(300);

  write_param_32(SLAVE_1, 0x0296, 1);
  write_param_32(SLAVE_2, 0x0296, 1);

  brake_blv_both_now();

  Serial.print("[BOOT] Robot ready. Build ");
  Serial.print(__DATE__);
  Serial.print(' ');
  Serial.println(__TIME__);
  Serial.print("@boot,GREENCUT,protocol=");
  Serial.println(PROTOCOL_VERSION);
}


void debug_linak() {
  static unsigned long lastPrintMs = 0;
  if (millis() - lastPrintMs < 500) return;
  lastPrintMs = millis();
  serial_tx_finish();
  Serial.print("[LINAK] A13 raw=");
  Serial.print(analogRead(linak_feedback));
  Serial.print(" filt=");
  Serial.print(g_linak.raw_filt);
  Serial.print(" mm=");
  Serial.print(g_linak.pos_mm, 1);
  Serial.print(" | all:");
  for (uint8_t i = 0; i < 16; i++) {
    Serial.print(" A");
    Serial.print(i);
    Serial.print('=');
    Serial.print(analogRead(A0 + i));
  }
  Serial.println();
}

void debug_limits() {
  static int lastR = -1, lastL = -1;
  static unsigned long lastPrintMs = 0;
  int r = digitalRead(limit_right);
  int l = digitalRead(limit_left);
  bool changed = (r != lastR || l != lastL);
  if (!changed && millis() - lastPrintMs < 1000) return;
  lastR = r;
  lastL = l;
  lastPrintMs = millis();
  serial_tx_finish();
  Serial.print(changed ? "[LIMIT] CHANGE" : "[LIMIT]");
  Serial.print(" R(A14)=");
  Serial.print(r == HIGH ? "HIGH" : "LOW");
  Serial.print(r == LIMIT_HIT_LEVEL ? "/hit" : "/free");
  Serial.print(" L(A15)=");
  Serial.print(l == HIGH ? "HIGH" : "LOW");
  Serial.print(l == LIMIT_HIT_LEVEL ? "/hit" : "/free");
  Serial.print(" rotary=");
  Serial.println(g_rotaryPct);
}

// Bumper event, called from loop() outside the ISR, once per accepted bump.
// Only logs for now. The response (e.g. reverse the rotary arm so the
// polisher is not damaged, or stop the drive) goes here later.
void on_bumper_hit() {
  if (DEBUG_BUMPER) {
    serial_tx_finish();
    Serial.print("[BUMPER] hit #");
    Serial.print(g_bumper.triggerCount());
    Serial.print(" at ");
    Serial.print(millis());
    Serial.print(" ms, still pressed=");
    Serial.println(g_bumper.isPressed() ? 1 : 0);
  }
}

void loop() {
  serial_tx_pump();

  // Bumper: the PCINT4 ISR only sets a flag; it is handled here
  if (g_bumper.consumeTrigger()) on_bumper_hit();

  // Read SBUS
  if (sbus_rx.Read()) {
    sbus_data = sbus_rx.data();
    for (int i = 0; i < 16; i++) {
      sbusChannels[i] = sbus_data.ch[i];
    }
    sbusFrameLost = sbus_data.lost_frame;
    sbusFailsafe = sbus_data.failsafe;
    lastSbusFrameMs = millis();
    readAllChannels(percent);
  }

  // PC commands are read in every mode (applied only in AUTO)
  read_pc_serial();

  // if (DEBUG_LIMITS) debug_limits();
  // if (DEBUG_LINAK) debug_linak();

  // Update sensor data
  updateEncoderData();
  updateLinakFast();
  ga500_poll();

  // Save encoder to EEPROM every 5 seconds
  static unsigned long lastEepromSave = 0;
  if (millis() - lastEepromSave >= EEPROM_SAVE_INTERVAL_MS) {
    lastEepromSave = millis();
    saveEncoderToEEPROM();
  }

  // Main control loop at 25 Hz
  static unsigned long lastTick = 0;
  const unsigned long PERIOD_MS = 40;
  if (millis() - lastTick < PERIOD_MS) return;
  lastTick = millis();

  // Link health
  bool rcOk = lastSbusFrameMs != 0
              && (millis() - lastSbusFrameMs) <= RC_TIMEOUT_MS
              && !sbusFailsafe;
  bool pcOk = g_pcCmdMs != 0 && (millis() - g_pcCmdMs) <= PC_CMD_TIMEOUT_MS;
  // Link lost: forget every PC value, so a reconnect never resumes old motion
  if (!pcOk) g_pcCmd = PcCmd{ 0.0f, 0.0f, 0, 0, false, false };

  // Mode: RC CH8 decides while RC is alive
  static RobotMode lastRcMode = MODE_SAFE;
  if (rcOk) {
    g_mode = (percent[MODE_CH_INDEX] > 0.0f) ? MODE_MANUAL : MODE_AUTO;
    lastRcMode = g_mode;
  } else {
    g_mode = (lastRcMode == MODE_AUTO && !STOP_AUTO_ON_RC_LOSS) ? MODE_AUTO : MODE_SAFE;
  }

  // Build command
  CmdVel cmd = { 0.0f, 0.0f, true, false };

  if (g_mode == MODE_MANUAL) {
    cmd = rc_to_cmdvel();
    rotary_from_percent(percent[0]);
    linear_from_percent(percent[2]);
    polisher_from_percent(percent[4]);
    emergency_from_percent(percent[5]);

  } else if (g_mode == MODE_AUTO && pcOk) {
    // PC frame (ROS REP-103): vx m/s forward, wz rad/s counter-clockwise
    cmd.vx = g_pcCmd.vx;
    cmd.wz = g_pcCmd.wz;
    cmd.exact = true;
    rotary_from_percent((float)g_pcCmd.rotary);
    linear_from_percent(g_pcCmd.linear * 100.0f);
    if (g_pcCmd.polisher) polish_start();
    else polish_stop();
    emergency_set(g_pcCmd.estop);

  } else {
    // SAFE, or AUTO without fresh PC commands — full safe state
    rotary_from_percent(0.0f);
    linear_from_percent(0.0f);
    polish_stop();
    emergency_force_active();
  }

  // Drive output
  drive_from_cmdvel(cmd);

  static unsigned long lastStatusMs = 0;
  if (g_statusPeriodMs && millis() - lastStatusMs >= g_statusPeriodMs - 2) {
    lastStatusMs = millis();
    sendStatus(rcOk, pcOk);
  }
}
