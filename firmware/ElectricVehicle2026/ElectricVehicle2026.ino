#include <Servo.h>
#include <EEPROM.h>
#include <avr/pgmspace.h>
#include <math.h>
#include <stddef.h>
#include <ctype.h>

// ================= USER SETTINGS =================

float FRONT_TARGET_M = 11.0f;  // Bottle target: 9–12 m
float REAR_TARGET_M  = 8.0f;   // Rear finish target: 6–9 m
float CAR_LENGTH_M   = 0.50f;  // Rear measuring point -> pusher face
float TARGET_TIME_S  = 10.0f;  // 0 = immediate calibration run

const float BOTTLE_START_M = 4.0f;
// Distance from pusher face to the bottle point measured by the rules.
// Positive means ahead of the face. Measure with bottle touching the pusher.
const float BOTTLE_REFERENCE_OFFSET_M = 0.0f;
const float MIN_BOTTLE_PASS_M = 0.010f;
const float PUSH_PAST_M = 0.020f; // aim 2 cm beyond the bottle line
const float FINAL_TOLERANCE_M = 0.010f;

// ================= SPEED PROFILE =================

// Faster only once the bottle/car is already moving.
const float APPROACH_SPEED = 1.6f;
const float PUSH_SPEED = 2.2f;
const float RETURN_SPEED = 1.3f;

// Contact speed is an experimental request; verify actual contact speed in log.
const float CONTACT_SPEED = 0.65f;
const float PASS_SPEED = 0.16f;
const float FINAL_SPEED = 0.16f;
const float PRECISION_SPEED = 0.12f;

// Faster initial ramp; retain the established gentle slowdown.
const float ACCEL = 1.10f;
const float DECEL = 0.85f;
const float LOOKAHEAD_DECEL = 0.55f;
const float BOTTLE_APPROACH_DECEL = 0.40f;

// Faster acceleration after bottle engagement / reverse launch.
const float PUSH_ACCEL = 1.30f;
const float PUSH_ACCEL_AFTER_M = 0.08f;
const float RETURN_ACCEL = 1.40f;
const float RETURN_FAST_CLEARANCE_M = 0.75f;

// Faster take-up below the observed reverse movement threshold.
const float REVERSE_TAKEUP_US = 25.0f;
const float REVERSE_TAKEUP_SLEW = 300.0f;

const float CONTACT_BEFORE_M = 0.04f;
const float CONTACT_AFTER_M = 0.05f;
const float PASS_SLOW_ZONE_M = 0.015f;
const float FINAL_SLOW_ZONE_M = 0.08f;

const float COAST_FWD = 1.60f;
const float COAST_REV = 1.90f;
const float COMMAND_LAG_S = 0.03f;
// Coast predictions at 1 m/s caused large misses. Slow continuously first;
// release into the final coast only once speed is small enough to limit error.
const float ENDPOINT_RELEASE_SPEED = 0.35f;

const bool LEARN_TIME = true;

// ================= HARDWARE =================

const byte ENC_A = 2;
const byte ENC_B = 3;
const byte ESC_PIN = 9;
const byte BUTTON_PIN = 12;
const byte LED_PIN = 13;

const int ENC_DIR = 1;
const int MOTOR_DIR = 1;

const int NEUTRAL_US = 1500;
const int FORWARD_US = 2000;
const int REVERSE_US = 1000;
const float MAX_THROTTLE_PERCENT = 80.0f;

// KEEP YOUR EXISTING CALIBRATED VALUE IF DIFFERENT.
const float COUNTS_PER_M =
  1200.0f / (PI * 0.073025f);

// ================= CONTROLLER =================

const float KP = 50.0f;
const float KI = 10.0f;
const float FF = 35.0f;
const float ROLL_FWD = 44.0f;
const float ROLL_REV = 44.0f;

const float I_LIMIT = 100.0f;
const float UP_SLEW = 120.0f;
const float DOWN_SLEW = 300.0f;
const float FILTER_S = 0.04f;
const float STILL_SPEED = 0.012f;

const uint32_t TICK_MS = 10;
const uint32_t ARM_MS = 3000;
const uint32_t SETTLE_MS = 300;       // Final stop
const uint32_t TURN_CONFIRM_MS = 120;
const uint32_t TURN_MS = 0;

const uint32_t NO_PROGRESS_MS = 2000;
const uint32_t STOP_TIMEOUT_MS = 5000;
const uint32_t MAX_RUN_MS = 180000;

const uint32_t PRECISION_ATTEMPT_MS = 4500;
const uint32_t PRECISION_TOTAL_MS = 18000;
const byte MAX_PRECISION_ATTEMPTS = 2;
const float PRECISION_MAX_US = 70.0f;
const uint32_t PRECISION_SETTLE_MS = 400;
const float MAX_PRECISION_ERROR_M = 0.35f;

const float HARD_SPEED = 2.5f;

// ================= TYPES =================

enum State : uint8_t {
  READY,
  WAIT_START,
  FORWARD,
  STOP_FORWARD,
  TURN_WAIT,
  RETURNING,
  STOP_FINAL,
  PRECISION,
  ABORT_STOP
};

enum Reason : uint8_t {
  FINISHED,
  USER_STOP,
  CONFIG_ERROR,
  CONTROL_LATE,
  NO_PROGRESS,
  WRONG_DIRECTION,
  EXCESS_SPEED,
  STOP_TIMEOUT,
  RUN_TIMEOUT,
  PUSH_NOT_PASSED,
  ACCURACY_NOT_REACHED
};

struct Sample {
  uint16_t t;
  int16_t mm, vel, us;
  uint8_t state;
};

const byte LOG_N = 64;

struct Header {
  uint16_t magic, crc;
  uint32_t signature;

  float frontTarget, rearTarget, length;
  float targetTime, waitTime, modelTime;
  float motionTime, totalTime;
  float contactRear, turnRear;
  float finalRear, targetRear;
  float maxPusher, contactPeak, timeBias;
  float bottleOffset, bottleMargin;
  float forwardCutRear, forwardCutSpeed;
  uint8_t forwardAdvances;

  uint8_t nLog, scale, reason;
  uint8_t passed, precisions, learnValid;
};

const uint16_t MAGIC = 0xBC18;
const uint16_t PENDING = 0xBC19;

static_assert(
  sizeof(Header) + LOG_N * sizeof(Sample) <= 1024,
  "Log exceeds Uno EEPROM"
);

// ================= RUNTIME STATE =================

Servo esc;
volatile long encoder = 0;

State state = READY;
Reason pendingReason = FINISHED;

Header saved = {};
Sample logs[LOG_N];

byte nLog = 0;
byte logScale = 1;

uint32_t bootAt = 0;
uint32_t buttonAt = 0;
uint32_t motionAt = 0;
uint32_t lastTick = 0;
uint32_t stateAt = 0;
uint32_t lastMoveAt = 0;
uint32_t lastLog = 0;
uint32_t progressAt = 0;
uint32_t inputAt = 0;
uint32_t pressAt = 0;
uint32_t precisionAt = 0;
uint32_t precisionBegin = 0;
uint32_t wrongAt = 0;
uint32_t speedAt = 0;

long prevTicks = 0;
long settleTicks = 0;
long progressTicks = 0;
long precisionStartTicks = 0;

bool active = false;
bool movingStarted = false;
bool wrongTiming = false;
bool speedTiming = false;
bool passed = false;
bool abortRequested = false;

int moveDir = 1;
byte precisionAttempts = 0;

float frontTarget = 0;
float rearTarget = 0;
float lengthM = 0;

float contactX = 0;
float contactLo = 0;
float contactHi = 0;
float forwardTarget = 0;
float finalTarget = 0;

float velocity = 0;
float rawVelocity = 0;
float reference = 0;
float integral = 0;
float output = 0;

float turnRear = 0;
float maxPusher = 0;
float contactPeak = 0;
float modelTime = 0;
float timeBias = 0;
float waitS = 0;
// Endpoint-only recovery, never a relay governor during the moving leg.
float forwardCutRear = 0, forwardCutSpeed = 0;
byte forwardRetries = 0;
const byte MAX_FORWARD_RETRIES = 1;

char input[32];
byte inputUsed = 0;
bool discardInput = false;

// ================= BASIC HELPERS =================

float bound(float x, float lo, float hi) {
  return x < lo ? lo : (x > hi ? hi : x);
}

float toward(float x, float goal, float amount) {
  return x + bound(goal - x, -amount, amount);
}

void encoderISR() {
  encoder +=
    (digitalRead(ENC_A) == digitalRead(ENC_B)) ? 1 : -1;
}

long readTicks() {
  noInterrupts();
  long p = encoder;
  interrupts();
  return p * ENC_DIR;
}

float rearPosition() {
  return readTicks() / COUNTS_PER_M;
}

void neutral() {
  esc.writeMicroseconds(NEUTRAL_US);
  output = 0;
}

void resetDrive(uint32_t now) {
  reference = 0;
  integral = 0;
  output = 0;

  progressTicks = readTicks();
  progressAt = now;
  wrongTiming = false;
}

bool withinFinalTolerance(float error) {
  return fabs(error) <=
    FINAL_TOLERANCE_M + 1.0f / COUNTS_PER_M;
}

float coastDistance(float speed, int dir) {
  float a = dir > 0 ? COAST_FWD : COAST_REV;

  return
    speed * speed / (2 * a) +
    speed * COMMAND_LAG_S;
}

// Geometric estimate only: no independent bottle-position sensor is installed.
float bottleReference(float x) {
  return x + lengthM + BOTTLE_REFERENCE_OFFSET_M;
}

float forwardDemand(float x) {
  float cap =
    x <= contactHi ? APPROACH_SPEED : PUSH_SPEED;

  if (x < contactLo) {
    cap = fminf(
      cap,
      sqrtf(
        CONTACT_SPEED * CONTACT_SPEED +
        2 * LOOKAHEAD_DECEL * fmaxf(0, contactLo - x)
      )
    );
  } else if (x <= contactHi) {
    cap = fminf(cap, CONTACT_SPEED);
  }

  cap = fminf(
    cap,
    sqrtf(
      PASS_SPEED * PASS_SPEED +
      2 * BOTTLE_APPROACH_DECEL *
      fmaxf(0, forwardTarget - x - PASS_SLOW_ZONE_M)
    )
  );

  return cap;
}

float returnDemand(float remaining) {
  return fminf(
    RETURN_SPEED,
    sqrtf(
      FINAL_SPEED * FINAL_SPEED +
      2 * LOOKAHEAD_DECEL *
      fmaxf(0, remaining - FINAL_SLOW_ZONE_M)
    )
  );
}

float accelerationAt(int dir, float x) {
  if (dir > 0 &&
      x > contactHi + PUSH_ACCEL_AFTER_M) {
    return PUSH_ACCEL;
  }

  if (dir < 0 &&
      x < forwardTarget - 0.30f &&
      x > finalTarget + RETURN_FAST_CLEARANCE_M) {
    return RETURN_ACCEL;
  }

  return ACCEL;
}

float estimateMotion() {
  const float dt = 0.02f;
  float x = 0, v = 0, t = 0;

  for (int i = 0; i < 6000 && x < forwardTarget; ++i) {
    if (v <= ENDPOINT_RELEASE_SPEED &&
        x + coastDistance(v, 1) >= forwardTarget) break;

    float goal = forwardDemand(x);

    v = toward(
      v,
      goal,
      (goal > v ? accelerationAt(1, x) : DECEL) * dt
    );

    x += v * dt;
    t += dt;
  }

  t +=
    v / COAST_FWD +
    (TURN_CONFIRM_MS + TURN_MS) * 0.001f;

  x += v * v / (2 * COAST_FWD);
  v = 0;

  for (int i = 0; i < 6000 && x > finalTarget; ++i) {
    float rem = x - finalTarget;

    if (v <= ENDPOINT_RELEASE_SPEED &&
        rem <= coastDistance(v, -1) + 0.001f) break;

    float goal = returnDemand(rem);

    v = toward(
      v,
      goal,
      (goal > v ? accelerationAt(-1, x) : DECEL) * dt
    );

    x -= v * dt;
    t += dt;
  }

  return t + v / COAST_REV;
}

// ================= CALIBRATION SIGNATURE =================

uint32_t configurationSignature() {
  static const float values[] PROGMEM = {
    APPROACH_SPEED, PUSH_SPEED, RETURN_SPEED,
    CONTACT_SPEED, PASS_SPEED, FINAL_SPEED,
    PRECISION_SPEED, ACCEL, DECEL, LOOKAHEAD_DECEL,
    CONTACT_BEFORE_M, CONTACT_AFTER_M,
    PASS_SLOW_ZONE_M, FINAL_SLOW_ZONE_M,
    COAST_FWD, COAST_REV, COMMAND_LAG_S, ENDPOINT_RELEASE_SPEED, BOTTLE_APPROACH_DECEL,
    COUNTS_PER_M, KP, KI, FF, ROLL_FWD, ROLL_REV,
    UP_SLEW, DOWN_SLEW, FILTER_S,
    RETURN_ACCEL, RETURN_FAST_CLEARANCE_M,
    PUSH_ACCEL, PUSH_ACCEL_AFTER_M,
    REVERSE_TAKEUP_US, REVERSE_TAKEUP_SLEW,
    (float)ENC_DIR, (float)MOTOR_DIR,
    PUSH_PAST_M, BOTTLE_START_M, FINAL_TOLERANCE_M,
    BOTTLE_REFERENCE_OFFSET_M, MIN_BOTTLE_PASS_M,
    (float)TURN_CONFIRM_MS, (float)MAX_PRECISION_ATTEMPTS,
    (float)MAX_FORWARD_RETRIES, 17.0f
  };

  uint32_t h = 2166136261UL;
  const byte* p = (const byte*)values;

  for (unsigned int i = 0; i < sizeof(values); ++i) {
    h ^= pgm_read_byte(p + i);
    h *= 16777619UL;
  }

  float geometry[] = {
    FRONT_TARGET_M,
    REAR_TARGET_M,
    CAR_LENGTH_M
  };

  p = (const byte*)geometry;

  for (unsigned int i = 0; i < sizeof(geometry); ++i) {
    h ^= p[i];
    h *= 16777619UL;
  }

  return h;
}

// ================= EEPROM =================

uint16_t crcByte(uint16_t c, byte b) {
  c ^= b;

  for (byte i = 0; i < 8; ++i) {
    c = (c & 1) ? (c >> 1) ^ 0xA001 : c >> 1;
  }

  return c;
}

uint16_t logCRC() {
  uint16_t c = 0xFFFF;
  const byte* p = (const byte*)&saved;

  for (unsigned int i = sizeof(saved.magic);
       i < sizeof(saved); ++i) {
    bool field =
      i >= offsetof(Header, crc) &&
      i < offsetof(Header, crc) + sizeof(saved.crc);

    c = crcByte(c, field ? 0 : p[i]);
  }

  p = (const byte*)logs;

  for (unsigned int i = 0;
       i < saved.nLog * sizeof(Sample); ++i) {
    c = crcByte(c, p[i]);
  }

  return c;
}

bool loadLog() {
  EEPROM.get(0, saved);

  if (saved.magic != MAGIC || saved.nLog > LOG_N) {
    return false;
  }

  for (byte i = 0; i < saved.nLog; ++i) {
    EEPROM.get(
      sizeof(saved) + i * sizeof(Sample),
      logs[i]
    );
  }

  return saved.crc == logCRC();
}

void saveLog() {
  saved.magic = 0;
  saved.crc = logCRC();

  uint16_t invalid = 0;
  EEPROM.put(0, invalid);
  EEPROM.put(0, saved);

  for (byte i = 0; i < saved.nLog; ++i) {
    EEPROM.put(
      sizeof(saved) + i * sizeof(Sample),
      logs[i]
    );
  }

  EEPROM.put(0, MAGIC);
  saved.magic = MAGIC;
}

const __FlashStringHelper* reasonName(byte r) {
  switch (r) {
    case FINISHED:
      return F("FINISHED WITHIN POSITION TOLERANCE");
    case USER_STOP:
      return F("USER STOP");
    case CONFIG_ERROR:
      return F("INVALID SETTINGS");
    case CONTROL_LATE:
      return F("CONTROL TIMING FAULT");
    case NO_PROGRESS:
      return F("NO ENCODER PROGRESS");
    case WRONG_DIRECTION:
      return F("WRONG DIRECTION");
    case EXCESS_SPEED:
      return F("EXCESS SPEED");
    case STOP_TIMEOUT:
      return F("STOP TIMEOUT");
    case RUN_TIMEOUT:
      return F("RUN TIMEOUT");
    case PUSH_NOT_PASSED:
      return F("PUSHER DID NOT PASS REQUIRED TARGET");
    case ACCURACY_NOT_REACHED:
      return F("FINAL ACCURACY NOT REACHED");
  }

  return F("UNKNOWN");
}

void summary() {
  Serial.print(F("SAVED END: "));
  Serial.println(reasonName(saved.reason));

  Serial.print(F("front_target_m="));
  Serial.print(saved.frontTarget, 3);
  Serial.print(F(" rear_target_m="));
  Serial.print(saved.rearTarget, 3);
  Serial.print(F(" length_m="));
  Serial.println(saved.length, 3);

  Serial.print(F("target_s="));
  Serial.print(saved.targetTime, 3);
  Serial.print(F(" actual_stop_s="));
  Serial.print(saved.totalTime, 3);
  Serial.print(F(" motion_s="));
  Serial.print(saved.motionTime, 3);
  Serial.print(F(" initial_wait_s="));
  Serial.println(saved.waitTime, 3);

  Serial.print(F("rear_at_contact_m="));
  Serial.print(saved.contactRear, 3);
  Serial.print(F(" rear_at_turn_m="));
  Serial.println(saved.turnRear, 4);

  Serial.print(F("max_pusher_m="));
  Serial.print(saved.maxPusher, 4);
  Serial.print(F(" estimated_bottle_error_mm="));
  Serial.print(
    (saved.maxPusher + saved.bottleOffset - saved.frontTarget) * 1000, 1
  );
  Serial.print(F(" geometric_pass_confirmed="));
  Serial.print(saved.passed);
  Serial.print(F(" contact_peak_m_s="));
  Serial.println(saved.contactPeak, 3);

  Serial.print(F("final_rear_m="));
  Serial.print(saved.finalRear, 4);
  Serial.print(F(" target_rear_m="));
  Serial.print(saved.targetRear, 4);
  Serial.print(F(" error_mm="));
  Serial.println(
    (saved.finalRear - saved.targetRear) * 1000,
    1
  );

  Serial.println(F(
    "Bottle position is inferred from encoder/contact geometry, not a bottle sensor."
  ));

  Serial.print(F("forward_cut_rear_m="));
  Serial.print(saved.forwardCutRear, 4);
  Serial.print(F(" cut_speed_m_s="));
  Serial.print(saved.forwardCutSpeed, 3);
  Serial.print(F(" endpoint_advances="));
  Serial.println(saved.forwardAdvances);

  Serial.print(F("precision_attempts="));
  Serial.print(saved.precisions);
  Serial.print(F(" timing_bias_s="));
  Serial.println(saved.timeBias, 3);

  if (saved.targetTime > 0 &&
      fabs(saved.totalTime - saved.targetTime) > 1) {
    Serial.println(F(
      "TIME OUTSIDE 1 s: bottle/position accuracy took priority."
    ));
  }
}

void dumpLog() {
  uint16_t marker;
  EEPROM.get(0, marker);

  if (marker == PENDING) {
    Serial.println(F(
      "Run interrupted before a result was saved."
    ));
    return;
  }

  if (!loadLog()) {
    Serial.println(F(
      "No valid completed bottle-controller log."
    ));
    return;
  }

  summary();
  Serial.println(F(
    "t_s,state,rear_mm,vel_mm_s,offset_us"
  ));

  for (byte i = 0; i < saved.nLog; ++i) {
    Sample &s = logs[i];

    Serial.print(s.t * 0.01f, 2);
    Serial.print(',');
    Serial.print(s.state);
    Serial.print(',');
    Serial.print(s.mm);
    Serial.print(',');
    Serial.print(s.vel);
    Serial.print(',');
    Serial.println(s.us);
  }
}

void record(uint32_t now, bool force) {
  if (!force &&
      (uint32_t)(now - lastLog) < 100UL * logScale) {
    return;
  }

  lastLog = now;

  if (nLog >= LOG_N) {
    for (byte i = 0; i < LOG_N / 2; ++i) {
      logs[i] = logs[2 * i];
    }

    nLog = LOG_N / 2;
    if (logScale < 128) logScale *= 2;
  }

  Sample &s = logs[nLog++];

  s.t = (uint32_t)(now - buttonAt) / 10;
  s.mm = (int16_t)bound(
    rearPosition() * 1000, -32767, 32767
  );
  s.vel = (int16_t)bound(
    velocity * 1000, -32767, 32767
  );
  s.us = (int16_t)(output * moveDir * MOTOR_DIR);
  s.state = state;
}

// ================= FINISH AND STOP =================

void finish(Reason why, uint32_t stoppedAt) {
  neutral();

  float x = rearPosition();
  if (why == FINISHED && !withinFinalTolerance(x - finalTarget)) {
    why = ACCURACY_NOT_REACHED;
  }
  record((uint32_t)millis(), true);

  float motion = movingStarted
    ? (uint32_t)(stoppedAt - motionAt) * 0.001f
    : 0;

  bool learn =
    why == FINISHED &&
    passed &&
    withinFinalTolerance(x - finalTarget);

  if (learn) {
    timeBias = bound(motion - modelTime, -10, 30);
  }

  saved = {};
  saved.signature = configurationSignature();
  saved.frontTarget = frontTarget;
  saved.rearTarget = rearTarget;
  saved.length = lengthM;
  saved.targetTime = TARGET_TIME_S;
  saved.waitTime = waitS;
  saved.modelTime = modelTime;
  saved.motionTime = motion;
  saved.totalTime =
    (uint32_t)(stoppedAt - buttonAt) * 0.001f;
  saved.contactRear = contactX;
  saved.turnRear = turnRear;
  saved.finalRear = x;
  saved.targetRear = finalTarget;
  saved.maxPusher = maxPusher;
  saved.contactPeak = contactPeak;
  saved.timeBias = timeBias;
  saved.nLog = nLog;
  saved.scale = logScale;
  saved.reason = why;
  saved.passed = passed;
  saved.precisions = precisionAttempts;
  saved.learnValid = learn;
  saved.bottleOffset = BOTTLE_REFERENCE_OFFSET_M;
  saved.bottleMargin = PUSH_PAST_M;
  saved.forwardCutRear = forwardCutRear;
  saved.forwardCutSpeed = forwardCutSpeed;
  saved.forwardAdvances = forwardRetries;

  active = false;
  state = READY;

  saveLog();
  summary();

  Serial.println(F(
    "Saved. d retrieves this after reconnecting."
  ));
}

void stopRequest(Reason why, uint32_t now) {
  neutral();
  reference = 0;
  integral = 0;

  if (!active) return;

  if (!movingStarted) {
    finish(why, now);
    return;
  }

  if (!abortRequested) {
    pendingReason = why;
    abortRequested = true;
    state = ABORT_STOP;
    stateAt = now;
  }
}

bool stoppedFor(uint32_t now, uint32_t confirmationMs) {
  return
    fabs(velocity) < STILL_SPEED &&
    (uint32_t)(now - lastMoveAt) >= confirmationMs;
}

bool stopped(uint32_t now) {
  return stoppedFor(now, SETTLE_MS);
}

void startPrecision(uint32_t now, float error) {
  if (precisionAttempts == 0) precisionBegin = now;

  if (fabs(error) > MAX_PRECISION_ERROR_M ||
      precisionAttempts >= MAX_PRECISION_ATTEMPTS ||
      (uint32_t)(now - precisionBegin) > PRECISION_TOTAL_MS) {
    finish(ACCURACY_NOT_REACHED, lastMoveAt);
    return;
  }

  ++precisionAttempts;
  moveDir = error > 0 ? 1 : -1;
  precisionAt = now;
  precisionStartTicks = readTicks();

  resetDrive(now);
  state = PRECISION;
  stateAt = now;
}

// ================= CONTINUOUS DRIVE =================

void drive(
  int dir,
  float desired,
  bool precision,
  uint32_t now,
  float dt
) {
  moveDir = dir;
  bool slowing = desired < reference;

  reference = toward(
    reference,
    desired,
    (slowing ? DECEL :
      accelerationAt(dir, rearPosition())) * dt
  );

  if (slowing) {
    integral *= fmaxf(0, 1 - 2.5f * dt);
  }

  float ref = reference;
  float along = velocity * dir;
  long p = readTicks();

  if (labs(p - progressTicks) >= COUNTS_PER_M * 0.002f) {
    progressTicks = p;
    progressAt = now;
  }

  float error = ref - along;

  float trial = bound(
    integral + KI * error * dt,
    -I_LIMIT,
    I_LIMIT
  );

  float base =
    (dir > 0 ? ROLL_FWD : ROLL_REV) *
    bound(ref / 0.06f, 0, 1);

  float span = dir * MOTOR_DIR > 0
    ? FORWARD_US - NEUTRAL_US
    : NEUTRAL_US - REVERSE_US;

  float limit = span * MAX_THROTTLE_PERCENT * 0.01f;

  if (precision) {
    limit = fminf(limit, PRECISION_MAX_US);
  } else if (desired <= 0.20f) {
    limit = fminf(limit, 90);
  }

  // A fixed 46-us floor prevented genuine deceleration in the real log.
  // Keep the command above neutral while moving, but allow it below the
  // ESC's drive threshold so inertia can carry the car through a slowdown.
  float floorUs = 2.0f * bound(ref / 0.04f, 0, 1);
  if (along > ref + 0.03f) {
    integral = fminf(integral, 0);
    trial = fminf(trial, 0);
  }

  float trialOutput =
    base + FF * ref + KP * error + trial;

  if ((trialOutput >= floorUs && trialOutput <= limit) ||
      (trialOutput > limit && error < 0) ||
      (trialOutput < floorUs && error > 0)) {
    integral = trial;
  }

  float demand = bound(
    base + FF * ref + KP * error + integral,
    floorUs,
    limit
  );

  float slew = demand > output ? UP_SLEW : DOWN_SLEW;
  float step = slew * dt;

  if (state == RETURNING &&
      dir < 0 &&
      demand > output &&
      output < REVERSE_TAKEUP_US) {
    step = fminf(
      REVERSE_TAKEUP_SLEW * dt,
      REVERSE_TAKEUP_US - output
    );
  }

  output = toward(output, demand, step);

  esc.writeMicroseconds(
    NEUTRAL_US +
    MOTOR_DIR * dir * (int)lroundf(output)
  );

  if (output > 48 &&
      (uint32_t)(now - progressAt) > NO_PROGRESS_MS) {
    stopRequest(NO_PROGRESS, now);
  }

  if (along < -0.06f) {
    if (!wrongTiming) {
      wrongTiming = true;
      wrongAt = now;
    } else if ((uint32_t)(now - wrongAt) > 200) {
      stopRequest(WRONG_DIRECTION, now);
    }
  } else {
    wrongTiming = false;
  }
}

// ================= START =================

bool validSettings() {
  return
    isfinite(FRONT_TARGET_M) &&
    isfinite(REAR_TARGET_M) &&
    isfinite(CAR_LENGTH_M) &&
    isfinite(TARGET_TIME_S) &&
    FRONT_TARGET_M > BOTTLE_START_M &&
    REAR_TARGET_M >= 0 &&
    CAR_LENGTH_M > 0 &&
    isfinite(BOTTLE_REFERENCE_OFFSET_M) &&
    CAR_LENGTH_M + BOTTLE_REFERENCE_OFFSET_M < BOTTLE_START_M &&
    MIN_BOTTLE_PASS_M > 0 && PUSH_PAST_M >= MIN_BOTTLE_PASS_M &&
    FRONT_TARGET_M + PUSH_PAST_M - CAR_LENGTH_M - BOTTLE_REFERENCE_OFFSET_M >
      REAR_TARGET_M + 0.05f &&
    ((TARGET_TIME_S >= 10 && TARGET_TIME_S <= 20) ||
     TARGET_TIME_S == 0);
}

void start(uint32_t eventAt) {
  uint32_t now = (uint32_t)millis();

  if ((uint32_t)(now - bootAt) < ARM_MS) {
    Serial.println(F("Wait 3 s for ESC arming."));
    return;
  }

  if (!validSettings()) {
    Serial.println(F(
      "Invalid settings: check bottle/pusher geometry, rear target, and time (0 or 10..20 s)."
    ));
    return;
  }

  frontTarget = FRONT_TARGET_M;
  rearTarget = REAR_TARGET_M;
  lengthM = CAR_LENGTH_M;

  contactX = BOTTLE_START_M - lengthM - BOTTLE_REFERENCE_OFFSET_M;
  contactLo = contactX - CONTACT_BEFORE_M;
  contactHi = contactX + CONTACT_AFTER_M;

  forwardTarget = frontTarget + PUSH_PAST_M - lengthM - BOTTLE_REFERENCE_OFFSET_M;
  finalTarget = rearTarget;

  timeBias = 0;

  if (LEARN_TIME &&
      loadLog() &&
      saved.learnValid &&
      saved.signature == configurationSignature()) {
    timeBias = saved.timeBias;
  }

  modelTime = estimateMotion();

  waitS = TARGET_TIME_S > 0
    ? fmaxf(0, TARGET_TIME_S - modelTime - timeBias)
    : 0;

  neutral();
  EEPROM.put(0, PENDING);

  noInterrupts();
  encoder = 0;
  interrupts();

  prevTicks = 0;
  settleTicks = 0;
  velocity = 0;
  rawVelocity = 0;
  passed = false;
  maxPusher = lengthM;
  contactPeak = 0;
  turnRear = 0;
  precisionAttempts = 0;
  forwardRetries = 0;
  forwardCutRear = forwardCutSpeed = 0;
  abortRequested = false;
  pendingReason = FINISHED;
  nLog = 0;
  logScale = 1;

  active = true;
  movingStarted = false;
  buttonAt = eventAt;
  lastLog = eventAt;

  state = WAIT_START;
  stateAt = now;
  moveDir = 1;
  speedTiming = false;

  resetDrive(now);

  Serial.print(F("Rear contacts bottle at "));
  Serial.print(contactX, 3);
  Serial.print(F(" m; push endpoint rear="));
  Serial.print(forwardTarget, 3);
  Serial.print(F(" m; final rear="));
  Serial.println(finalTarget, 3);

  Serial.print(F("Initial wait_s="));
  Serial.print(waitS, 3);
  Serial.print(F(" predicted motion_s="));
  Serial.println(modelTime + timeBias, 3);

  if (TARGET_TIME_S > 0 &&
      modelTime + timeBias > TARGET_TIME_S + 1) {
    Serial.println(F(
      "Predicted late: starting without delay; accuracy and bottle stability first."
    ));
  }
}

// ================= CONTROL =================

void control(uint32_t now) {
  uint32_t elapsed = now - lastTick;
  lastTick = now;

  if (elapsed > 50 && !abortRequested) {
    stopRequest(CONTROL_LATE, now);
  }

  float dt = fmaxf(0.001f, elapsed * 0.001f);

  long p = readTicks();
  long delta = p - prevTicks;
  prevTicks = p;

  rawVelocity = delta / COUNTS_PER_M / dt;

  velocity +=
    dt / (FILTER_S + dt) *
    (rawVelocity - velocity);

  if (labs(p - settleTicks) >= 3) {
    settleTicks = p;
    lastMoveAt = now;
  }

  float x = p / COUNTS_PER_M;

  if (state == FORWARD || state == STOP_FORWARD) {
    maxPusher = fmaxf(maxPusher, x + lengthM);

    if (bottleReference(x) >= frontTarget + MIN_BOTTLE_PASS_M) {
      passed = true;
    }

    if (x >= contactX - 0.05f && x <= contactHi) {
      contactPeak = fmaxf(
        contactPeak,
        fmaxf(0, rawVelocity)
      );
    }
  }

  if (fabs(velocity) > HARD_SPEED) {
    if (!speedTiming) {
      speedTiming = true;
      speedAt = now;
    } else if ((uint32_t)(now - speedAt) > 150) {
      stopRequest(EXCESS_SPEED, now);
    }
  } else {
    speedTiming = false;
  }

  if (!abortRequested &&
      (uint32_t)(now - buttonAt) > MAX_RUN_MS) {
    stopRequest(RUN_TIMEOUT, now);
  }

  if (state == ABORT_STOP) {
    neutral();

    if (stopped(now)) {
      finish(pendingReason, lastMoveAt);
      return;
    }

    if ((uint32_t)(now - stateAt) > STOP_TIMEOUT_MS) {
      finish(STOP_TIMEOUT, now);
      return;
    }

  } else if (state == FORWARD) {
    float speed = fmaxf(0, fmaxf(velocity, rawVelocity));

    // Remove torque BEFORE the line: include measured-speed stopping travel.
    // Crossing is checked after coasting, never assumed from prediction alone.
    if ((speed <= ENDPOINT_RELEASE_SPEED &&
         x + coastDistance(speed, 1) >= forwardTarget) || x >= forwardTarget) {
      forwardCutRear = x;
      forwardCutSpeed = speed;
      neutral();
      state = STOP_FORWARD;
      stateAt = now;
      reference = 0;
      integral = 0;
    } else {
      float demand = forwardRetries > 0 ? PASS_SPEED : forwardDemand(x);
      drive(1, demand, forwardRetries > 0, now, dt);
    }

  } else if (state == STOP_FORWARD) {
    neutral();

    if (stoppedFor(now, TURN_CONFIRM_MS)) {
      if (!passed || bottleReference(x) < frontTarget + MIN_BOTTLE_PASS_M) {
        // A conservative coast estimate may stop short. Recover only at this
        // endpoint, with at most one slow advance; never reverse short of line.
        if (forwardRetries >= MAX_FORWARD_RETRIES) {
          finish(PUSH_NOT_PASSED, lastMoveAt);
          return;
        }
        ++forwardRetries;
        resetDrive(now);
        state = FORWARD;
        stateAt = now;
        return;
      }

      turnRear = x;
      state = TURN_WAIT;
      stateAt = now;

    } else if (
      (uint32_t)(now - stateAt) > STOP_TIMEOUT_MS
    ) {
      finish(STOP_TIMEOUT, now);
      return;
    }

  } else if (state == TURN_WAIT) {
    neutral();

    if (!stoppedFor(now, TURN_CONFIRM_MS)) {
      state = STOP_FORWARD;
      stateAt = now;

    } else if (
      (uint32_t)(now - stateAt) >= TURN_MS
    ) {
      resetDrive(now);
      state = RETURNING;
      stateAt = now;
      moveDir = -1;
    }

  } else if (state == RETURNING) {
    float remaining = x - finalTarget;

    float speed = fmaxf(
      0,
      fmaxf(-velocity, -rawVelocity)
    );

    if ((speed <= ENDPOINT_RELEASE_SPEED &&
         remaining <= coastDistance(speed, -1) + 0.001f) || remaining <= 0) {
      neutral();
      state = STOP_FINAL;
      stateAt = now;
      reference = 0;
      integral = 0;
    } else {
      drive(-1, returnDemand(remaining), false, now, dt);
    }

  } else if (state == STOP_FINAL) {
    neutral();
    uint32_t settle = precisionAttempts > 0 ? PRECISION_SETTLE_MS : SETTLE_MS;

    if (stoppedFor(now, settle)) {
      float error = finalTarget - x;

      if (withinFinalTolerance(error)) {
        finish(FINISHED, lastMoveAt);
        return;
      }

      startPrecision(now, error);

    } else if (
      (uint32_t)(now - stateAt) > STOP_TIMEOUT_MS
    ) {
      finish(STOP_TIMEOUT, now);
      return;
    }

  } else if (state == PRECISION) {
    float remaining = (finalTarget - x) * moveDir;

    float speed = fmaxf(
      0,
      fmaxf(velocity * moveDir, rawVelocity * moveDir)
    );

    float moved =
      (p - precisionStartTicks) /
      COUNTS_PER_M * moveDir;

    if (moved < -0.003f) {
      stopRequest(WRONG_DIRECTION, now);

    } else if (
      remaining <= coastDistance(speed, moveDir) + 0.003f
    ) {
      neutral();
      state = STOP_FINAL;
      stateAt = now;
      reference = 0;
      integral = 0;

    } else if (
      (uint32_t)(now - precisionAt) >= PRECISION_ATTEMPT_MS ||
      (uint32_t)(now - precisionBegin) >= PRECISION_TOTAL_MS
    ) {
      // Stop and remeasure; allow the next bounded correction if needed.
      neutral();
      state = STOP_FINAL;
      stateAt = now;
      reference = 0;
      integral = 0;

    } else {
      float goal = fminf(PRECISION_SPEED,
        sqrtf(2 * LOOKAHEAD_DECEL * fmaxf(0, remaining - 0.004f)));
      drive(moveDir, goal, true, now, dt);
    }
  }

  if (active) record(now, false);
}

// ================= INPUT =================

bool pressed() {
  static bool raw = HIGH;
  static bool stable = HIGH;
  static uint32_t changed = 0;

  uint32_t now = (uint32_t)millis();
  bool r = digitalRead(BUTTON_PIN);

  if (r != raw) {
    raw = r;
    changed = now;
  }

  if (raw != stable &&
      (uint32_t)(now - changed) >= 30) {
    stable = raw;

    if (stable == LOW) {
      pressAt = changed;
      return true;
    }
  }

  return false;
}

void command() {
  input[inputUsed] = 0;
  char* p = input;

  while (isspace((unsigned char)*p)) ++p;

  char* end = p;
  while (*end) ++end;

  while (end > p &&
         isspace((unsigned char)end[-1])) {
    *--end = 0;
  }

  if (!*p || active) return;

  if ((p[0] == 's' || p[0] == 'S') && !p[1]) {
    start((uint32_t)millis());
    return;
  }

  if ((p[0] == 'd' || p[0] == 'D') && !p[1]) {
    dumpLog();
    return;
  }

  if ((p[0] == 'c' || p[0] == 'C') && !p[1]) {
    if (loadLog()) {
      saved.learnValid = 0;
      saveLog();
    }

    Serial.println(F("Timing learning cleared."));
    return;
  }

  if ((p[0] == 'p' || p[0] == 'P') && !p[1]) {
    Serial.print(F("count="));
    Serial.print(readTicks());
    Serial.print(F(" rear_m="));
    Serial.println(rearPosition(), 4);
    return;
  }

  if ((p[0] == 'z' || p[0] == 'Z') && !p[1]) {
    noInterrupts();
    encoder = 0;
    interrupts();

    Serial.println(F("Encoder zeroed."));
    return;
  }

  Serial.println(F(
    "Button/s=start; x=stop; d=saved log; c=clear timing learning. Edit settings at top."
  ));
}

void serialInput() {
  if (discardInput &&
      (uint32_t)((uint32_t)millis() - inputAt) > 500) {
    discardInput = false;
  }

  for (byte budget = 0;
       budget < 16 && Serial.available();
       ++budget) {
    char c = Serial.read();
    inputAt = (uint32_t)millis();

    if (c == 'x' || c == 'X') {
      inputUsed = 0;
      discardInput = true;
      stopRequest(USER_STOP, inputAt);
      return;
    }

    if (c == '\r' || c == '\n') {
      if (!discardInput) command();

      inputUsed = 0;
      discardInput = false;

    } else if (!discardInput) {
      if (inputUsed < sizeof(input) - 1) {
        input[inputUsed++] = c;
      } else {
        inputUsed = 0;
        discardInput = true;
      }
    }
  }

  if (inputUsed &&
      (uint32_t)((uint32_t)millis() - inputAt) > 400) {
    command();
    inputUsed = 0;
  }
}

// ================= SETUP / LOOP =================

void setup() {
  Serial.begin(115200);

  pinMode(ENC_A, INPUT_PULLUP);
  pinMode(ENC_B, INPUT_PULLUP);
  pinMode(BUTTON_PIN, INPUT_PULLUP);
  pinMode(LED_PIN, OUTPUT);

  esc.writeMicroseconds(NEUTRAL_US);
  esc.attach(ESC_PIN);
  neutral();

  attachInterrupt(
    digitalPinToInterrupt(ENC_A),
    encoderISR,
    CHANGE
  );

  bootAt = (uint32_t)millis();

  Serial.println(F(
    "BOTTLE EV17 one bottle / two rear corrections: Wait 3 s. Button/s=start, d=saved log, x=stop."
  ));
}

void loop() {
  if (pressed()) {
    if (active) {
      stopRequest(USER_STOP, (uint32_t)millis());
      inputUsed = 0;
      discardInput = true;
    } else {
      start(pressAt);
    }
  }

  serialInput();
  uint32_t now = (uint32_t)millis();

  if (!active) {
    neutral();

    digitalWrite(
      LED_PIN,
      (uint32_t)(now - bootAt) < ARM_MS
        ? ((now / 250) % 2)
        : HIGH
    );

    return;
  }

  digitalWrite(
    LED_PIN,
    state == WAIT_START ? ((now / 250) % 2) : LOW
  );

  if (state == WAIT_START) {
    neutral();

    if ((uint32_t)(now - buttonAt) >= waitS * 1000) {
      movingStarted = true;
      motionAt = now;
      lastTick = now;
      lastMoveAt = now;
      prevTicks = readTicks();
      settleTicks = prevTicks;

      resetDrive(now);
      state = FORWARD;
      stateAt = now;
    }

    return;
  }

  if ((uint32_t)(now - lastTick) >= TICK_MS) {
    control(now);
  }
}
