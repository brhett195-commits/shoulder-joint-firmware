// Shoulder joint — speed + angle control via a browser slider UI hosted on the ESP32.
//
// HARDWARE:
//   GPIO25 -> BTS7960 RPWM (forward)
//   GPIO26 -> BTS7960 LPWM (reverse)
//   GPIO21 <-> AS5600 SDA
//   GPIO22  -> AS5600 SCL
//   ESP32 5V/VIN -> BTS7960 VCC, R_EN, and L_EN.
//   ESP32 3V3 -> AS5600 VCC. All grounds must be shared.
//   Not connected: the old AS5048A, GPIO4 encoder input, SPI, PWM capture,
//                  R_IS/L_IS current sense, or a hardware e-stop.
//
// ANGLE mode is closed-loop control from the AS5600 12-bit absolute angle over
// I2C. Every read validates I2C transfer and magnet status before the value is
// allowed into automatic control. Bad data commands zero rather than feeding
// garbage into the position controller.
//
// Three control modes, selected from the web page:
//   MANUAL — speed slider directly sets duty (jog control), like tonight's serial test.
//   ANGLE  — choose a target and speed, then press Move. Firmware drives
//            toward it with a proportional controller
//            reading the AS5600, stopping once within
//            the deadband. Single-turn absolute sensor — see angleError()
//            for how wraparound at 0/360 is handled.
//   SWEEP  — locks a fixed test-home angle, returns there before every run,
//            moves by a requested signed angle, pauses for measurement, then
//            returns to the same home. This prevents run-to-run reference drift.
// Serial control (type a number -255..255 + Enter) still works exactly as before,
// for debugging without the web UI, and always forces MANUAL mode.
//
// SAFETY NOTES — READ BEFORE RUNNING:
//   - No e-stop is wired in yet. BTS7960 VCC/R_EN/L_EN are intentionally tied
//     to USB-derived ESP32 5V/VIN. Keep a hand near the motor-power disconnect.
//   - MAX_DUTY below was originally capped at ~40% of full PWM range for a
//     reason (motor stalls at 89A, 40A breaker inline, unvalidated first-print
//     drivetrain) — raised to true full range (255) at explicit user request.
//     That risk didn't go away, the cap enforcing it just did. Be deliberate
//     about full-speed commands until the drivetrain and breaker have proven
//     themselves under load.
//   - This firmware adds a client watchdog: if no browser has polled /status
//     recently, the motor is forced to stop. This protects against a closed
//     laptop lid or dropped WiFi link leaving the motor driving unattended. It
//     is NOT a substitute for a real e-stop — it only helps once the software
//     is already running and WiFi is already up.

#include <WiFi.h>
#include <WebServer.h>
#include <Wire.h>
#include <math.h>
#include <stdlib.h>
#include "web_page.h"

// ---------- WiFi AP config ----------
const char *AP_SSID = "ShoulderJoint";
const char *AP_PASSWORD = "change-me-123";   // WPA2 min length is 8 chars
// Page will be at http://192.168.4.1/ once connected to this AP.

// ---------- Motor driver pins (unchanged from tonight) ----------
const int RPWM = 25;
const int LPWM = 26;

// LEDC (PWM) channels — the installed core (arduino-esp32 2.0.17, per this
// project's platformio.ini) only has the OLD channel-based LEDC API
// (ledcSetup + ledcAttachPin + ledcWrite-by-channel), not the newer
// pin-based ledcAttach()/ledcWrite()-by-pin from core 3.x. See the note in
// tonight's original sketch about checking the core version before assuming
// API compatibility — this is that check.
const int RPWM_CHANNEL = 0;
const int LPWM_CHANNEL = 1;

// ---------- AS5600 encoder (I2C) ----------
const int AS5600_SDA_PIN = 21;
const int AS5600_SCL_PIN = 22;
const uint8_t AS5600_I2C_ADDRESS = 0x36;
const uint8_t AS5600_REG_STATUS = 0x0B;
const uint8_t AS5600_REG_RAW_ANGLE = 0x0C;
const uint8_t AS5600_STATUS_MAGNET_DETECTED = 1 << 5;
const uint8_t AS5600_STATUS_MAGNET_WEAK = 1 << 4;
const uint8_t AS5600_STATUS_MAGNET_STRONG = 1 << 3;
const uint32_t AS5600_I2C_CLOCK_HZ = 100000;     // standard-mode I2C for noise margin
const uint8_t AS5600_READ_ATTEMPTS = 2;          // one immediate retry, without blocking WiFi
const unsigned int AS5600_RETRY_DELAY_US = 300;
const unsigned long AS5600_STATUS_INTERVAL_MS = 200;
const unsigned long AS5600_STATUS_STALE_MS = 1000;
const unsigned long ENCODER_AUTOMATIC_CANCEL_MS = 350;
const unsigned long ENCODER_DISCONNECT_MS = 750;
const unsigned long ENCODER_STALE_MS = 500;
const float ENCODER_MAX_JUMP_DEG = 25.0;       // impossible one-sample joint jump = bad read
const float ENCODER_FILTER_ALPHA_STILL = 0.18; // steady at rest without excessive lag
const float ENCODER_FILTER_ALPHA_MOVING = 0.75;// track motion quickly to prevent overshoot
const float ENCODER_MOVING_THRESHOLD_DEG = 0.15;
const unsigned long SHAFT_PRINT_INTERVAL_MS = 200;  // throttle Serial spam, ~5Hz is plenty to read by eye

unsigned long lastValidEncoderReadMillis = 0;
unsigned long lastSuccessfulEncoderI2cMillis = 0;
unsigned long lastEncoderStatusAttemptMillis = 0;
unsigned long lastValidEncoderStatusMillis = 0;
uint32_t encoderValidReadCount = 0;
uint32_t encoderRejectedReadCount = 0;
uint32_t encoderRetryCount = 0;
uint8_t encoderConsecutiveReadFailures = 0;
bool encoderBusConfigured = false;
bool encoderDeviceDetected = false;
bool encoderLatestReadValid = false;
bool encoderStatusKnown = false;
bool encoderMagnetDetected = false;
uint16_t encoderRawCount = 0;
uint8_t encoderStatus = 0;
float encoderRawAngleDeg = 0.0;
String encoderFaultReason = "not initialized";
String encoderMagnetMessage = "magnet status not read";
float encoderSampleWindow[3] = {0.0, 0.0, 0.0};
uint8_t encoderSampleCount = 0;
uint8_t encoderSampleIndex = 0;

float shaftAngleDeg = 0.0;
float shaftVelocityDegPerSec = 0.0;
bool shaftReadOk = false;
unsigned long lastShaftReadMillis = 0;
unsigned long lastShaftPrintMillis = 0;

// ---------- Hard safety caps ----------
// Raised to true full range (255/255) at explicit user request, knowingly
// removing the safety margin that was here: motor stalls at 89A, there's a
// 40A breaker inline, no e-stop is wired in yet, and this is an unvalidated
// first-print drivetrain. If any of that changes back (e.g. drivetrain
// damage, breaker trips, e-stop still not in), drop this back down.
const int MAX_DUTY = 255;
const unsigned long CLIENT_TIMEOUT_MS = 2000;  // stop motor if no page has polled us in this long
const unsigned long SERIAL_MANUAL_ONLY = 1;    // serial always forces MANUAL mode

// Target Angle and Sweep use a fixed 180-degree workspace centered on the
// user-set joint zero. Put the mechanism at its physical middle and press
// "Set Current Position as Middle (0°)"; automatic motion then spans
// -90..+90 degrees around that point. Manual mode deliberately ignores this
// range so it remains a true open-loop motor/driver test.
const float ANGLE_MIN_DEG = -90.0;
const float ANGLE_MAX_DEG = 90.0;

// Position controller shared by Target Angle and Sweep. Duty scales with
// distance to the target but never exceeds the speed selected for that move.
const float ANGLE_KP = 4.0;              // duty units per degree of error
const float ANGLE_DEADBAND_DEG = 0.20;   // about two AS5600 raw counts
const int POSITION_BREAKAWAY_DUTY = 60;  // minimum useful motor drive
const float POSITION_FINE_ZONE_DEG = 4.0;
const float POSITION_FINE_MAX_VELOCITY_DEG_PER_SEC = 8.0;
const unsigned long POSITION_FINE_PULSE_ON_MS = 25;
const unsigned long POSITION_FINE_PULSE_PERIOD_MS = 120;
const float POSITION_PROGRESS_EPSILON_DEG = 0.08;
const float POSITION_WRONG_WAY_DEG = 0.75;
const unsigned long POSITION_WRONG_WAY_MS = 200;
const unsigned long POSITION_NO_PROGRESS_MS = 3000;
const unsigned long SWEEP_RETURN_SETTLE_MS = 500;
const uint8_t MAX_SWEEP_REPEATS = 50;
volatile int angleMoveDuty = 100;
volatile float sweepTravelDeg = 30.0;
volatile int sweepMoveDuty = 80;
volatile unsigned long sweepTurnaroundPauseMs = 2000;
volatile uint8_t sweepRepeatTotal = 1;
volatile uint8_t sweepRepeatCurrent = 0;
volatile uint8_t sweepRepeatCompleted = 0;
// The AS5600's installed angle direction is opposite the old encoder setup,
// so start with the direct motor mapping. The guard below can learn the other
// polarity automatically if the physical installation differs.
int automaticDirectionSign = 1;
bool automaticDirectionCorrectionUsed = false;
uint32_t automaticDirectionCorrectionCount = 0;
bool positionGuardActive = false;
float positionGuardTargetDeg = 0.0;
float positionBestErrorDeg = 0.0;
unsigned long positionLastProgressMillis = 0;
String positionFault = "";
String positionNotice = "";

// ---------- Runtime state ----------
enum ControlMode { MODE_MANUAL, MODE_ANGLE, MODE_SWEEP };
enum SweepPhase {
  SWEEP_IDLE,
  SWEEP_HOMING_START,
  SWEEP_SETTLE_START,
  SWEEP_OUTBOUND,
  SWEEP_SETTLE_OUTBOUND,
  SWEEP_RETURN,
  SWEEP_SETTLE_RETURN
};
volatile ControlMode mode = MODE_MANUAL;
volatile SweepPhase sweepPhase = SWEEP_IDLE;
unsigned long sweepPhaseStartMillis = 0;
float sweepStartAngleDeg = 0.0;
float sweepOutboundTargetDeg = 0.0;
bool sweepHomeSet = false;
float sweepHomeAngleDeg = 0.0;
bool sweepLastReturnValid = false;
float sweepLastReturnErrorDeg = 0.0;
bool centerZeroSet = false;
volatile int manualDuty = 0;          // -255..255, used in MANUAL mode
volatile float targetAngleDeg = 0.0;  // used in ANGLE mode, zero-referenced joint degrees
volatile float shaftAngleOffsetDeg = 0.0;  // set at the physical middle: raw AS5600 reading treated as 0
int appliedDuty = 0;                  // what's actually being sent to the driver right now

unsigned long lastClientMillis = 0;   // last time any web request came in
uint64_t lastControlCommandId = 0;    // rejects late browser requests that would undo a newer command

WebServer server(80);

// ---------- Helpers ----------
int clampDuty(int d) {
  if (d > MAX_DUTY) return MAX_DUTY;
  if (d < -MAX_DUTY) return -MAX_DUTY;
  return d;
}

// Separate browser fetches can reach the ESP32 in a different order from the
// order in which the slider generated them. New pages attach a monotonic
// command ID so an old forward/stop request cannot overwrite a newer reverse
// request (or vice versa). Missing IDs remain accepted for Serial and older
// cached versions of the page.
bool acceptControlCommand() {
  if (!server.hasArg("cmd")) return true;

  String commandText = server.arg("cmd");
  char *end = nullptr;
  uint64_t commandId = strtoull(commandText.c_str(), &end, 10);
  if (end == commandText.c_str() || *end != '\0') {
    server.send(400, "text/plain", "invalid command id");
    return false;
  }
  if (commandId <= lastControlCommandId) {
    server.send(409, "text/plain", "superseded by a newer control command");
    return false;
  }
  lastControlCommandId = commandId;
  return true;
}

// Current position relative to the last zero point, wrapped into (-180, 180].
// The AS5600 is a single-turn absolute sensor (0-360 raw), so this doesn't
// track multi-turn — fine for this joint's -90..+90 degree range, not
// meant for continuous multi-revolution tracking.
float jointAngleDeg() {
  float a = shaftAngleDeg - shaftAngleOffsetDeg;
  a = fmod(a, 360.0);
  if (a > 180.0) a -= 360.0;
  if (a <= -180.0) a += 360.0;
  return a;
}

// Shortest signed angular distance from current to target, handling the
// 0/360 wraparound (e.g. target=170, current=-170 is 20 deg apart, not 340).
float angleError(float target, float current) {
  float e = fmod(target - current, 360.0);
  if (e > 180.0) e -= 360.0;
  if (e < -180.0) e += 360.0;
  return e;
}

float wrapAngle360(float angle) {
  angle = fmod(angle, 360.0);
  if (angle < 0.0) angle += 360.0;
  return angle;
}

float medianOfThree(float a, float b, float c) {
  if (a > b) { float t = a; a = b; b = t; }
  if (b > c) { float t = b; b = c; c = t; }
  if (a > b) { float t = a; a = b; b = t; }
  return b;
}

void applyDuty(int duty) {
  duty = clampDuty(duty);
  appliedDuty = duty;
  if (duty >= 0) {
    ledcWrite(RPWM_CHANNEL, duty);
    ledcWrite(LPWM_CHANNEL, 0);
  } else {
    ledcWrite(RPWM_CHANNEL, 0);
    ledcWrite(LPWM_CHANNEL, -duty);
  }
}

bool readAS5600Register(uint8_t registerAddress, uint8_t *destination, size_t length) {
  Wire.beginTransmission(AS5600_I2C_ADDRESS);
  Wire.write(registerAddress);
  // A STOP here matches the manufacturer's reference sequence and avoids
  // leaving the bus in a repeated-start state when a noisy transfer fails.
  uint8_t transmissionResult = Wire.endTransmission(true);
  if (transmissionResult != 0) {
    encoderFaultReason = "I2C error " + String(transmissionResult) + " selecting register 0x" + String(registerAddress, HEX);
    return false;
  }

  size_t received = Wire.requestFrom((int)AS5600_I2C_ADDRESS, (int)length, (int)true);
  if (received != length) {
    encoderFaultReason = "I2C short read at register 0x" + String(registerAddress, HEX);
    while (Wire.available()) Wire.read();
    return false;
  }

  for (size_t i = 0; i < length; ++i) destination[i] = Wire.read();
  lastSuccessfulEncoderI2cMillis = millis();
  encoderDeviceDetected = true;
  return true;
}

bool readAS5600RegisterReliable(
    uint8_t registerAddress, uint8_t *destination, size_t length) {
  for (uint8_t attempt = 0; attempt < AS5600_READ_ATTEMPTS; ++attempt) {
    if (attempt > 0) {
      encoderRetryCount++;
      delayMicroseconds(AS5600_RETRY_DELAY_US);
    }
    if (readAS5600Register(registerAddress, destination, length)) return true;
  }
  return false;
}

bool refreshAS5600Status() {
  lastEncoderStatusAttemptMillis = millis();
  uint8_t statusByte;
  if (!readAS5600RegisterReliable(AS5600_REG_STATUS, &statusByte, 1)) {
    return false;
  }

  encoderStatus = statusByte;
  encoderStatusKnown = true;
  lastValidEncoderStatusMillis = millis();
  encoderMagnetDetected = (statusByte & AS5600_STATUS_MAGNET_DETECTED) != 0;

  if (!encoderMagnetDetected) {
    encoderMagnetMessage = "magnet not detected";
  } else if (statusByte & AS5600_STATUS_MAGNET_WEAK) {
    encoderMagnetMessage = "ok; warning: magnet weak/far";
  } else if (statusByte & AS5600_STATUS_MAGNET_STRONG) {
    encoderMagnetMessage = "ok; warning: magnet strong/close";
  } else {
    encoderMagnetMessage = "ok";
  }
  return true;
}

bool readAS5600(float &angleDeg) {
  unsigned long now = millis();
  bool statusRefreshMissed = false;
  if (!encoderStatusKnown ||
      now - lastEncoderStatusAttemptMillis >= AS5600_STATUS_INTERVAL_MS) {
    if (!refreshAS5600Status()) statusRefreshMissed = true;
  }

  if (!encoderStatusKnown ||
      now - lastValidEncoderStatusMillis > AS5600_STATUS_STALE_MS) {
    encoderFaultReason = "AS5600 status unavailable";
    return false;
  }
  if (!encoderMagnetDetected) {
    encoderFaultReason = "magnet not detected";
    return false;
  }

  // RAW ANGLE is a special two-byte register. Set its high-byte address
  // directly, then read exactly high+low; do not cross into it from STATUS.
  uint8_t angleBytes[2];
  if (!readAS5600RegisterReliable(
          AS5600_REG_RAW_ANGLE, angleBytes, sizeof(angleBytes))) {
    return false;
  }

  encoderRawCount = ((uint16_t)(angleBytes[0] & 0x0F) << 8) | angleBytes[1];
  encoderRawAngleDeg = encoderRawCount * (360.0 / 4096.0);
  angleDeg = encoderRawAngleDeg;
  encoderFaultReason = statusRefreshMissed
                         ? "ok; using last magnet status"
                         : encoderMagnetMessage;
  return true;
}

// Reads the AS5600, rejects isolated glitches with a three-sample median,
// then applies a wrap-safe adaptive low-pass filter. At rest the stronger
// filtering settles decimal-place jitter; while moving it responds faster.
void updateShaftEncoder() {
  unsigned long now = millis();
  if (!encoderBusConfigured) {
    encoderLatestReadValid = false;
    shaftReadOk = false;
    encoderFaultReason = "ESP32 I2C bus is not initialized";
    return;
  }

  float rawAngleDeg;
  if (!readAS5600(rawAngleDeg)) {
    encoderLatestReadValid = false;
    encoderRejectedReadCount++;
    if (encoderConsecutiveReadFailures < 255) encoderConsecutiveReadFailures++;
    if (lastSuccessfulEncoderI2cMillis == 0 ||
        now - lastSuccessfulEncoderI2cMillis > ENCODER_DISCONNECT_MS) {
      encoderDeviceDetected = false;
    }
    if (lastValidEncoderReadMillis == 0 || now - lastValidEncoderReadMillis > ENCODER_STALE_MS) {
      shaftReadOk = false;
    }
    return;
  }

  encoderSampleWindow[encoderSampleIndex] = rawAngleDeg;
  encoderSampleIndex = (encoderSampleIndex + 1) % 3;
  if (encoderSampleCount < 3) encoderSampleCount++;

  float candidateAngleDeg = rawAngleDeg;
  if (encoderSampleCount == 3 && shaftReadOk) {
    // Map all three samples near the current angle before taking the median,
    // so the 359/0-degree boundary cannot confuse the filter.
    float a = shaftAngleDeg + angleError(encoderSampleWindow[0], shaftAngleDeg);
    float b = shaftAngleDeg + angleError(encoderSampleWindow[1], shaftAngleDeg);
    float c = shaftAngleDeg + angleError(encoderSampleWindow[2], shaftAngleDeg);
    candidateAngleDeg = wrapAngle360(medianOfThree(a, b, c));
  }

  if (!shaftReadOk || lastShaftReadMillis == 0) {
    shaftAngleDeg = candidateAngleDeg;
    shaftVelocityDegPerSec = 0.0;
  } else {
    float candidateDelta = angleError(candidateAngleDeg, shaftAngleDeg);
    if (fabs(candidateDelta) > ENCODER_MAX_JUMP_DEG) {
      // A shoulder joint cannot physically move this far in one 20 ms loop.
      // Ignore the spike and let the stale timer handle sustained bad data.
      encoderLatestReadValid = false;
      encoderRejectedReadCount++;
      if (encoderConsecutiveReadFailures < 255) encoderConsecutiveReadFailures++;
      encoderFaultReason = "implausible angle jump rejected";
      if (now - lastValidEncoderReadMillis > ENCODER_STALE_MS) shaftReadOk = false;
      return;
    }

    bool moving = appliedDuty != 0 ||
                  fabs(candidateDelta) >= ENCODER_MOVING_THRESHOLD_DEG;
    float alpha = moving
                    ? ENCODER_FILTER_ALPHA_MOVING
                    : ENCODER_FILTER_ALPHA_STILL;
    float filteredDelta = candidateDelta * alpha;
    shaftAngleDeg = wrapAngle360(shaftAngleDeg + filteredDelta);

    float dtSec = (now - lastShaftReadMillis) / 1000.0;
    if (dtSec > 0) {
      float measuredVelocity = filteredDelta / dtSec;
      shaftVelocityDegPerSec += 0.25 * (measuredVelocity - shaftVelocityDegPerSec);
    }
  }

  lastShaftReadMillis = now;
  lastValidEncoderReadMillis = now;
  encoderValidReadCount++;
  encoderConsecutiveReadFailures = 0;
  encoderLatestReadValid = true;
  shaftReadOk = true;
}

bool positionAtTarget(float targetDeg) {
  return fabs(angleError(targetDeg, jointAngleDeg())) <= ANGLE_DEADBAND_DEG;
}

int computePositionDuty(float targetDeg, int selectedSpeedDuty) {
  if (!shaftReadOk || !encoderLatestReadValid) return 0;
  float error = angleError(targetDeg, jointAngleDeg());
  if (fabs(error) <= ANGLE_DEADBAND_DEG) return 0;

  int speedLimit = constrain(selectedSpeedDuty, 1, MAX_DUTY);
  int floorDuty = min(POSITION_BREAKAWAY_DUTY, speedLimit);
  float absoluteError = fabs(error);
  int magnitude;

  if (absoluteError <= POSITION_FINE_ZONE_DEG) {
    // Near the target, continuous breakaway duty makes this high-torque joint
    // jump past the setpoint. Let existing motion coast down, then apply one
    // short breakaway pulse per period to creep in by small increments.
    if (fabs(shaftVelocityDegPerSec) > POSITION_FINE_MAX_VELOCITY_DEG_PER_SEC ||
        millis() % POSITION_FINE_PULSE_PERIOD_MS >= POSITION_FINE_PULSE_ON_MS) {
      return 0;
    }
    magnitude = floorDuty;
  } else {
    magnitude = constrain(
        (int)round(ANGLE_KP * absoluteError), floorDuty, speedLimit);
  }

  int logicalDuty = error > 0.0 ? magnitude : -magnitude;
  return logicalDuty * automaticDirectionSign;
}

void resetPositionGuard() {
  positionGuardActive = false;
  automaticDirectionCorrectionUsed = false;
  positionFault = "";
  positionNotice = "";
}

void failAutomaticMotion(const String &message) {
  positionFault = message;
  positionGuardActive = false;
  mode = MODE_MANUAL;
  manualDuty = 0;
  sweepPhase = SWEEP_IDLE;
}

int computeGuardedPositionDuty(float targetDeg, int selectedSpeedDuty) {
  if (!shaftReadOk || !encoderLatestReadValid) {
    if (lastValidEncoderReadMillis != 0 &&
        millis() - lastValidEncoderReadMillis <= ENCODER_AUTOMATIC_CANCEL_MS) {
      // Do not drive from stale data, but do not destroy the whole move over
      // one short dropout either. A recovered sample resumes the move.
      return 0;
    }
    failAutomaticMotion("AS5600 invalid; move cancelled: " + encoderFaultReason);
    return 0;
  }

  float currentError = fabs(angleError(targetDeg, jointAngleDeg()));
  if (currentError <= ANGLE_DEADBAND_DEG) {
    positionGuardActive = false;
    return 0;
  }

  unsigned long now = millis();
  if (!positionGuardActive || fabs(angleError(targetDeg, positionGuardTargetDeg)) > 0.1) {
    positionGuardActive = true;
    positionGuardTargetDeg = targetDeg;
    positionBestErrorDeg = currentError;
    positionLastProgressMillis = now;
  }

  if (currentError < positionBestErrorDeg - POSITION_PROGRESS_EPSILON_DEG) {
    positionBestErrorDeg = currentError;
    positionLastProgressMillis = now;
  }

  unsigned long noProgressMs = now - positionLastProgressMillis;
  if (currentError > positionBestErrorDeg + POSITION_WRONG_WAY_DEG &&
      noProgressMs >= POSITION_WRONG_WAY_MS) {
    if (!automaticDirectionCorrectionUsed) {
      // Learn this joint's actual motor/encoder polarity instead of aborting
      // the move and asking the user to guess. Stop for this loop, reverse the
      // automatic mapping, and give the corrected direction one clean chance.
      automaticDirectionSign *= -1;
      automaticDirectionCorrectionUsed = true;
      automaticDirectionCorrectionCount++;
      positionBestErrorDeg = currentError;
      positionLastProgressMillis = now;
      positionNotice = "Automatic motor direction corrected; continuing move";
      return 0;
    }
    failAutomaticMotion("Stopped: motion still moved away after automatic direction correction");
    return 0;
  }
  if (noProgressMs >= POSITION_NO_PROGRESS_MS) {
    failAutomaticMotion("Stopped: no progress toward target");
    return 0;
  }

  return computePositionDuty(targetDeg, selectedSpeedDuty);
}

int computeAngleModeDuty() {
  return computeGuardedPositionDuty(targetAngleDeg, angleMoveDuty);
}

// Encoder-based repeated out-and-back sweep. At every turnaround it holds zero
// duty for the user-selected measurement pause, then returns and settles at
// the same fixed home. A repetition is counted only after that return settles.
int computeSweepDuty() {
  unsigned long now = millis();

  if (!shaftReadOk || !encoderLatestReadValid) {
    if (lastValidEncoderReadMillis != 0 &&
        now - lastValidEncoderReadMillis <= ENCODER_AUTOMATIC_CANCEL_MS) {
      return 0;
    }
    failAutomaticMotion("AS5600 invalid; sweep cancelled: " + encoderFaultReason);
    return 0;
  }

  if (sweepPhase == SWEEP_HOMING_START) {
    if (positionAtTarget(sweepStartAngleDeg)) {
      sweepPhase = SWEEP_SETTLE_START;
      sweepPhaseStartMillis = now;
      return 0;
    }
    return computeGuardedPositionDuty(sweepStartAngleDeg, sweepMoveDuty);
  }

  if (sweepPhase == SWEEP_SETTLE_START) {
    if (!positionAtTarget(sweepStartAngleDeg)) {
      sweepPhase = SWEEP_HOMING_START;
      return computeGuardedPositionDuty(sweepStartAngleDeg, sweepMoveDuty);
    }
    if (now - sweepPhaseStartMillis >= SWEEP_RETURN_SETTLE_MS) {
      sweepPhase = SWEEP_OUTBOUND;
      return computeGuardedPositionDuty(sweepOutboundTargetDeg, sweepMoveDuty);
    }
    return 0;
  }

  if (sweepPhase == SWEEP_OUTBOUND) {
    if (positionAtTarget(sweepOutboundTargetDeg)) {
      sweepPhase = SWEEP_SETTLE_OUTBOUND;
      sweepPhaseStartMillis = now;
      return 0;
    }
    return computeGuardedPositionDuty(sweepOutboundTargetDeg, sweepMoveDuty);
  }

  if (sweepPhase == SWEEP_SETTLE_OUTBOUND) {
    if (!positionAtTarget(sweepOutboundTargetDeg)) {
      sweepPhase = SWEEP_OUTBOUND;
      return computeGuardedPositionDuty(sweepOutboundTargetDeg, sweepMoveDuty);
    }
    if (now - sweepPhaseStartMillis >= sweepTurnaroundPauseMs) {
      sweepPhase = SWEEP_RETURN;
      return computeGuardedPositionDuty(sweepStartAngleDeg, sweepMoveDuty);
    }
    return 0;
  }

  if (sweepPhase == SWEEP_RETURN) {
    if (positionAtTarget(sweepStartAngleDeg)) {
      sweepPhase = SWEEP_SETTLE_RETURN;
      sweepPhaseStartMillis = now;
      return 0;
    }
    return computeGuardedPositionDuty(sweepStartAngleDeg, sweepMoveDuty);
  }

  if (sweepPhase == SWEEP_SETTLE_RETURN) {
    if (!positionAtTarget(sweepStartAngleDeg)) {
      sweepPhase = SWEEP_RETURN;
      return computeGuardedPositionDuty(sweepStartAngleDeg, sweepMoveDuty);
    }
    if (now - sweepPhaseStartMillis >= SWEEP_RETURN_SETTLE_MS) {
      sweepLastReturnErrorDeg = angleError(sweepStartAngleDeg, jointAngleDeg());
      sweepLastReturnValid = true;
      sweepRepeatCompleted = sweepRepeatCurrent;
      if (sweepRepeatCurrent < sweepRepeatTotal) {
        sweepRepeatCurrent++;
        sweepPhase = SWEEP_OUTBOUND;
        sweepPhaseStartMillis = now;
      } else {
        sweepPhase = SWEEP_IDLE;
      }
    }
    return 0;
  }

  return 0;  // SWEEP_IDLE
}

// ---------- Web page ----------
// PAGE_HTML lives in web_page.h (see that file for why it's not inline here).

// ---------- HTTP handlers ----------
void handleRoot() {
  lastClientMillis = millis();
  server.sendHeader("Cache-Control", "no-store, no-cache, must-revalidate");
  server.send_P(200, "text/html", PAGE_HTML);
}

void handleManual() {
  lastClientMillis = millis();
  if (!acceptControlCommand()) return;
  if (!server.hasArg("duty")) {
    server.send(400, "text/plain", "missing duty");
    return;
  }

  mode = MODE_MANUAL;
  sweepPhase = SWEEP_IDLE;
  resetPositionGuard();
  // Open-loop on purpose: do not inspect, clamp against, or react to joint
  // angle here. The sign alone chooses RPWM (+) or LPWM (-).
  manualDuty = clampDuty(server.arg("duty").toInt());
  applyDuty(manualDuty);  // update GPIO25/26 before acknowledging the command
  server.sendHeader("Cache-Control", "no-store");
  server.send(200, "text/plain", String(manualDuty));
}

// Kept for compatibility with an older cached copy of the control page.
void handleSet() {
  lastClientMillis = millis();
  if (!acceptControlCommand()) return;
  String m = server.arg("mode");
  String v = server.arg("val");

  if (m == "manual") {
    mode = MODE_MANUAL;
    sweepPhase = SWEEP_IDLE;  // switching modes cancels any in-progress sweep
    manualDuty = clampDuty(v.toInt());
  }
  server.send(200, "text/plain", "ok");
}

void handleStop() {
  lastClientMillis = millis();
  if (!acceptControlCommand()) return;
  mode = MODE_MANUAL;
  manualDuty = 0;
  sweepPhase = SWEEP_IDLE;
  resetPositionGuard();
  applyDuty(0);
  server.sendHeader("Cache-Control", "no-store");
  server.send(200, "text/plain", "ok");
}

void handleMoveToAngle() {
  lastClientMillis = millis();
  if (!acceptControlCommand()) return;
  if (!centerZeroSet) {
    server.send(409, "text/plain", "Set the current physical middle as 0 degrees before automatic movement");
    return;
  }
  if (!shaftReadOk || !encoderLatestReadValid) {
    server.send(503, "text/plain", "AS5600 unavailable: " + encoderFaultReason);
    return;
  }

  float requestedAngle = server.arg("angle").toFloat();
  if (requestedAngle < ANGLE_MIN_DEG || requestedAngle > ANGLE_MAX_DEG) {
    server.send(400, "text/plain", "Target must be inside the -90 to +90 degree workspace around the middle");
    return;
  }

  targetAngleDeg = requestedAngle;
  angleMoveDuty = constrain(server.arg("speed").toInt(), 1, MAX_DUTY);
  automaticDirectionSign = server.arg("reverse") == "1" ? -1 : 1;
  resetPositionGuard();
  manualDuty = 0;
  sweepPhase = SWEEP_IDLE;
  mode = MODE_ANGLE;
  server.send(200, "text/plain", "ok");
}

void handleSetSweepHome() {
  lastClientMillis = millis();
  if (!acceptControlCommand()) return;
  if (!centerZeroSet) {
    server.send(409, "text/plain", "Set the current physical middle as 0 degrees before setting a sweep home");
    return;
  }
  if (!shaftReadOk || !encoderLatestReadValid) {
    server.send(503, "text/plain", "AS5600 unavailable: " + encoderFaultReason);
    return;
  }

  mode = MODE_MANUAL;
  manualDuty = 0;
  sweepPhase = SWEEP_IDLE;
  resetPositionGuard();
  applyDuty(0);
  sweepHomeAngleDeg = jointAngleDeg();
  sweepHomeSet = true;
  sweepLastReturnValid = false;
  sweepRepeatCurrent = 0;
  sweepRepeatCompleted = 0;
  server.send(200, "text/plain", String(sweepHomeAngleDeg, 2));
}

void handleStartSweep() {
  lastClientMillis = millis();
  if (!acceptControlCommand()) return;
  if (!centerZeroSet) {
    server.send(409, "text/plain", "Set the current physical middle as 0 degrees before automatic movement");
    return;
  }
  if (!shaftReadOk || !encoderLatestReadValid) {
    server.send(503, "text/plain", "AS5600 unavailable: " + encoderFaultReason);
    return;
  }

  float requestedTravel = server.arg("travel").toFloat();
  if (fabs(requestedTravel) < 0.5 || fabs(requestedTravel) > 180.0) {
    server.send(400, "text/plain", "Sweep travel must be between -180 and 180 degrees and at least 0.5 degree");
    return;
  }

  if (!sweepHomeSet) {
    sweepHomeAngleDeg = jointAngleDeg();
    sweepHomeSet = true;
  }

  float startAngle = sweepHomeAngleDeg;
  if (startAngle < ANGLE_MIN_DEG || startAngle > ANGLE_MAX_DEG) {
    server.send(400, "text/plain", "Saved sweep home is outside -90 to +90 degrees; set a new sweep home");
    return;
  }
  float outboundTarget = startAngle + requestedTravel;
  if (outboundTarget < ANGLE_MIN_DEG || outboundTarget > ANGLE_MAX_DEG) {
    server.send(400, "text/plain", "Sweep would leave the -90 to +90 degree workspace around the middle");
    return;
  }

  sweepTravelDeg = requestedTravel;
  sweepMoveDuty = constrain(server.arg("speed").toInt(), 1, MAX_DUTY);
  long requestedPauseMs = server.hasArg("pauseMs")
                            ? server.arg("pauseMs").toInt()
                            : (long)sweepTurnaroundPauseMs;
  if (requestedPauseMs < 0 || requestedPauseMs > 60000) {
    server.send(400, "text/plain", "Turnaround pause must be between 0 and 60 seconds");
    return;
  }
  sweepTurnaroundPauseMs = (unsigned long)requestedPauseMs;
  int requestedRepeats = server.hasArg("repeats")
                           ? server.arg("repeats").toInt()
                           : 1;
  if (requestedRepeats < 1 || requestedRepeats > MAX_SWEEP_REPEATS) {
    server.send(400, "text/plain", "Sweep repetitions must be between 1 and 50");
    return;
  }
  sweepRepeatTotal = (uint8_t)requestedRepeats;
  sweepRepeatCurrent = 1;
  sweepRepeatCompleted = 0;
  automaticDirectionSign = server.arg("reverse") == "1" ? -1 : 1;
  resetPositionGuard();
  sweepStartAngleDeg = startAngle;
  sweepOutboundTargetDeg = outboundTarget;
  targetAngleDeg = outboundTarget;
  manualDuty = 0;
  mode = MODE_SWEEP;
  sweepPhase = positionAtTarget(sweepStartAngleDeg)
                 ? SWEEP_SETTLE_START
                 : SWEEP_HOMING_START;
  sweepPhaseStartMillis = millis();
  server.send(200, "text/plain", "ok");
}

void handleZero() {
  lastClientMillis = millis();
  if (!acceptControlCommand()) return;
  if (!shaftReadOk || !encoderLatestReadValid) {
    server.send(503, "text/plain", "AS5600 unavailable: " + encoderFaultReason);
    return;
  }
  mode = MODE_MANUAL;
  manualDuty = 0;
  sweepPhase = SWEEP_IDLE;
  resetPositionGuard();
  applyDuty(0);
  shaftAngleOffsetDeg = shaftAngleDeg;  // current physical middle becomes the new 0 reference
  centerZeroSet = true;
  targetAngleDeg = 0.0;
  sweepHomeSet = false;  // zeroing changes the coordinate system; re-latch intentionally
  sweepLastReturnValid = false;
  sweepRepeatCurrent = 0;
  sweepRepeatCompleted = 0;
  server.send(200, "text/plain", "middle set to 0 degrees");
}

void handleStatus() {
  lastClientMillis = millis();
  long encoderReadAgeMs = lastValidEncoderReadMillis == 0
                            ? -1
                            : (long)(millis() - lastValidEncoderReadMillis);
  bool encoderDropoutGrace = !encoderLatestReadValid && encoderReadAgeMs >= 0 &&
                             encoderReadAgeMs <= (long)ENCODER_AUTOMATIC_CANCEL_MS;
  String modeStr = (mode == MODE_MANUAL) ? "manual" : (mode == MODE_ANGLE) ? "angle" : "sweep";
  String sweepPhaseStr = "idle";
  if (sweepPhase == SWEEP_HOMING_START) sweepPhaseStr = "returning to fixed home";
  else if (sweepPhase == SWEEP_SETTLE_START) sweepPhaseStr = "settling at fixed home";
  else if (sweepPhase == SWEEP_OUTBOUND) sweepPhaseStr = "moving out";
  else if (sweepPhase == SWEEP_SETTLE_OUTBOUND) sweepPhaseStr = "measurement pause";
  else if (sweepPhase == SWEEP_RETURN) sweepPhaseStr = "returning";
  else if (sweepPhase == SWEEP_SETTLE_RETURN) sweepPhaseStr = "settling at start";
  unsigned long sweepPauseRemainingMs = 0;
  if (sweepPhase == SWEEP_SETTLE_OUTBOUND) {
    unsigned long pauseElapsedMs = millis() - sweepPhaseStartMillis;
    if (pauseElapsedMs < sweepTurnaroundPauseMs) {
      sweepPauseRemainingMs = sweepTurnaroundPauseMs - pauseElapsedMs;
    }
  }

  float activeTargetDeg = targetAngleDeg;
  if (mode == MODE_SWEEP) {
    activeTargetDeg = (sweepPhase == SWEEP_HOMING_START ||
                       sweepPhase == SWEEP_SETTLE_START ||
                       sweepPhase == SWEEP_RETURN ||
                       sweepPhase == SWEEP_SETTLE_RETURN)
                        ? sweepStartAngleDeg
                        : sweepOutboundTargetDeg;
  }
  bool positionErrorValid = mode != MODE_MANUAL && shaftReadOk && encoderLatestReadValid;
  float positionErrorDeg = positionErrorValid
                             ? angleError(activeTargetDeg, jointAngleDeg())
                             : 0.0;

  String json = "{\"mode\":\"" + modeStr + "\",\"duty\":" + String(appliedDuty) +
                ",\"manualDuty\":" + String(manualDuty) +
                ",\"rpwmDuty\":" + String(appliedDuty > 0 ? appliedDuty : 0) +
                ",\"lpwmDuty\":" + String(appliedDuty < 0 ? -appliedDuty : 0) +
                ",\"angle\":" + String(jointAngleDeg(), 2) +
                ",\"target\":" + String(targetAngleDeg, 2) +
                ",\"activeTarget\":" + String(activeTargetDeg, 2) +
                ",\"positionErrorValid\":" + (positionErrorValid ? "true" : "false") +
                ",\"positionError\":" + String(positionErrorDeg, 2) +
                ",\"minDeg\":" + String(ANGLE_MIN_DEG, 2) +
                ",\"maxDeg\":" + String(ANGLE_MAX_DEG, 2) +
                ",\"centerZeroSet\":" + (centerZeroSet ? "true" : "false") +
                ",\"angleMoveDuty\":" + String(angleMoveDuty) +
                ",\"automaticDirectionSign\":" + String(automaticDirectionSign) +
                ",\"automaticDirectionCorrected\":" + (automaticDirectionCorrectionUsed ? "true" : "false") +
                ",\"automaticDirectionCorrectionCount\":" + String(automaticDirectionCorrectionCount) +
                ",\"positionFault\":\"" + positionFault + "\"" +
                ",\"positionNotice\":\"" + positionNotice + "\"" +
                ",\"shaftOk\":" + (shaftReadOk ? "true" : "false") +
                ",\"shaftAngle\":" + String(shaftAngleDeg, 2) +
                ",\"shaftVelocity\":" + String(shaftVelocityDegPerSec, 1) +
                ",\"encoderBusOk\":" + (encoderBusConfigured ? "true" : "false") +
                ",\"encoderDeviceDetected\":" + (encoderDeviceDetected ? "true" : "false") +
                ",\"encoderLatestReadValid\":" + (encoderLatestReadValid ? "true" : "false") +
                ",\"encoderDropoutGrace\":" + (encoderDropoutGrace ? "true" : "false") +
                ",\"encoderReadAgeMs\":" + String(encoderReadAgeMs) +
                ",\"encoderValidReads\":" + String(encoderValidReadCount) +
                ",\"encoderRejectedReads\":" + String(encoderRejectedReadCount) +
                ",\"encoderRetries\":" + String(encoderRetryCount) +
                ",\"encoderConsecutiveFailures\":" + String(encoderConsecutiveReadFailures) +
                ",\"encoderRawCount\":" + String(encoderRawCount) +
                ",\"encoderRawAngle\":" + String(encoderRawAngleDeg, 2) +
                ",\"encoderStatus\":" + String(encoderStatus) +
                ",\"encoderFaultReason\":\"" + encoderFaultReason + "\"" +
                ",\"sweepPhase\":\"" + sweepPhaseStr + "\"" +
                ",\"sweepTravel\":" + String(sweepTravelDeg, 1) +
                ",\"sweepMoveDuty\":" + String(sweepMoveDuty) +
                ",\"sweepPauseMs\":" + String(sweepTurnaroundPauseMs) +
                ",\"sweepPauseRemainingMs\":" + String(sweepPauseRemainingMs) +
                ",\"sweepRepeatTotal\":" + String(sweepRepeatTotal) +
                ",\"sweepRepeatCurrent\":" + String(sweepRepeatCurrent) +
                ",\"sweepRepeatCompleted\":" + String(sweepRepeatCompleted) +
                ",\"sweepHomeSet\":" + (sweepHomeSet ? "true" : "false") +
                ",\"sweepHome\":" + String(sweepHomeAngleDeg, 2) +
                ",\"sweepLastReturnValid\":" + (sweepLastReturnValid ? "true" : "false") +
                ",\"sweepLastReturnError\":" + String(sweepLastReturnErrorDeg, 2) +
                ",\"sweepStart\":" + String(sweepStartAngleDeg, 2) +
                ",\"sweepTarget\":" + String(sweepOutboundTargetDeg, 2) + "}";
  server.sendHeader("Cache-Control", "no-store");
  server.send(200, "application/json", json);
}

// ---------- Setup / loop ----------
void setup() {
  ledcSetup(RPWM_CHANNEL, 20000, 8);   // 20kHz PWM, 8-bit resolution (0-255) — same as tonight's code
  ledcAttachPin(RPWM, RPWM_CHANNEL);
  ledcSetup(LPWM_CHANNEL, 20000, 8);
  ledcAttachPin(LPWM, LPWM_CHANNEL);
  ledcWrite(RPWM_CHANNEL, 0);
  ledcWrite(LPWM_CHANNEL, 0);

  Serial.begin(115200);
  Serial.println("Shoulder joint control starting...");

  encoderBusConfigured = Wire.begin(
      AS5600_SDA_PIN, AS5600_SCL_PIN, AS5600_I2C_CLOCK_HZ);
  if (!encoderBusConfigured) {
    encoderFaultReason = "ESP32 I2C bus initialization failed";
    Serial.println("ERROR: ESP32 I2C bus initialization failed");
  } else {
    Wire.setTimeOut(10);
    Wire.beginTransmission(AS5600_I2C_ADDRESS);
    uint8_t probeResult = Wire.endTransmission();
    encoderDeviceDetected = probeResult == 0;
    if (encoderDeviceDetected) {
      Serial.println("AS5600 detected at 0x36 (SDA GPIO21, SCL GPIO22, I2C 100 kHz)");
    } else {
      encoderFaultReason = "no I2C response at address 0x36 (error " + String(probeResult) + ")";
      Serial.println("ERROR: AS5600 did not answer at I2C address 0x36");
    }
  }

  WiFi.softAP(AP_SSID, AP_PASSWORD);
  Serial.print("AP started. Connect to WiFi \"");
  Serial.print(AP_SSID);
  Serial.print("\" then open http://");
  Serial.println(WiFi.softAPIP());

  server.on("/", handleRoot);
  server.on("/manual", handleManual);
  server.on("/set", handleSet);
  server.on("/stop", handleStop);
  server.on("/moveToAngle", handleMoveToAngle);
  server.on("/zero", handleZero);
  server.on("/setSweepHome", handleSetSweepHome);
  server.on("/startSweep", handleStartSweep);
  server.on("/status", handleStatus);
  server.begin();

  Serial.println("Also accepting serial duty commands (-255..255), same as before.");
  lastClientMillis = millis();
}

void loop() {
  server.handleClient();

  // Read and validate fresh AS5600 feedback before calculating motor output.
  // Any bad current read immediately holds automatic motion at zero duty.
  updateShaftEncoder();

  // Serial jog control (unchanged behavior from tonight, always forces MANUAL)
  if (Serial.available()) {
    int val = Serial.parseInt();
    while (Serial.available()) Serial.read();
    mode = MODE_MANUAL;
    manualDuty = clampDuty(val);
    lastClientMillis = millis();  // serial counts as an active client too
    Serial.print("Duty set to: ");
    Serial.println(manualDuty);
  }

  // Safety watchdog: if no web/serial client has checked in recently, force stop.
  // This is a software backstop only — it is NOT a substitute for the e-stop
  // that isn't wired in yet.
  bool clientAlive = (millis() - lastClientMillis) < CLIENT_TIMEOUT_MS;

  int desiredDuty;
  if (!clientAlive) {
    desiredDuty = 0;
    mode = MODE_MANUAL;
    manualDuty = 0;
    sweepPhase = SWEEP_IDLE;  // don't resume an automatic move when the client comes back
  } else if (mode == MODE_MANUAL) {
    desiredDuty = manualDuty;
  } else if (mode == MODE_ANGLE) {
    desiredDuty = computeAngleModeDuty();
  } else {
    desiredDuty = computeSweepDuty();
  }

  applyDuty(desiredDuty);

  unsigned long now = millis();
  if (now - lastShaftPrintMillis >= SHAFT_PRINT_INTERVAL_MS) {
    lastShaftPrintMillis = now;
    float activeTargetDeg = targetAngleDeg;
    if (mode == MODE_SWEEP) {
      activeTargetDeg = (sweepPhase == SWEEP_HOMING_START ||
                         sweepPhase == SWEEP_SETTLE_START ||
                         sweepPhase == SWEEP_RETURN ||
                         sweepPhase == SWEEP_SETTLE_RETURN)
                          ? sweepStartAngleDeg
                          : sweepOutboundTargetDeg;
    }

    Serial.print("raw: ");
    Serial.print(encoderRawCount);
    Serial.print(" -> raw angle: ");
    Serial.print(encoderRawAngleDeg, 2);
    Serial.print(" deg -> filtered: ");
    Serial.print(shaftAngleDeg, 2);
    Serial.print(" deg -> joint: ");
    Serial.print(jointAngleDeg(), 2);
    Serial.print(" deg -> target: ");
    if (mode == MODE_MANUAL) Serial.print("n/a");
    else Serial.print(activeTargetDeg, 2);
    Serial.print(" -> error: ");
    if (mode == MODE_MANUAL || !shaftReadOk || !encoderLatestReadValid) Serial.print("n/a");
    else Serial.print(angleError(activeTargetDeg, jointAngleDeg()), 2);
    Serial.print(" deg -> duty: ");
    Serial.print(appliedDuty);
    Serial.print(" | status: 0x");
    if (encoderStatus < 0x10) Serial.print('0');
    Serial.print(encoderStatus, HEX);
    Serial.print(" | AS5600: ");
    Serial.print(encoderFaultReason);
    Serial.print(" | retries: ");
    Serial.print(encoderRetryCount);
    Serial.print(" | consecutive failures: ");
    Serial.println(encoderConsecutiveReadFailures);
  }

  delay(20);  // ~50Hz control loop
}
