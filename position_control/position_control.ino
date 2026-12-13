/*
 * EEZYbotARM MK3 — ESP32 Potentiometer Control (3x 28BYJ-48 + ULN2003 & 1x Claw Servo)
 *
 * Hardware:
 *   - ESP32 DevKit (30-pin or 38-pin), powered via USB (5V)
 *   - 4x 10k Ohm linear potentiometers connected to ESP32 3.3V, GND, and ADC1 pins
 *   - 3x 28BYJ-48 (5V) stepper motors + 3x ULN2003 driver boards
 *   - 1x SG90 / MG90S claw/gripper servo motor
 *   - 1x External 5V DC power supply (2A-3A) powering ALL THREE ULN2003 boards
 *     AND the claw servo together (common GND connected to ESP32 GND)
 *
 * Required Libraries (install via Arduino IDE Library Manager):
 *   1. AccelStepper  (by Mike McCauley)
 *   2. ESP32Servo    (by Kevin Harrington / John K. Bennett)
 */

#include <AccelStepper.h>
#include <ESP32Servo.h>

// ============================================================================
// 1. USER CALIBRATION — ADJUST THESE FOR YOUR BUILD
// ============================================================================

// --- Claw / Gripper Servo Angles (0 to 180 degrees) ---
// Set these based on how your servo horn is mounted on the MK3 claw.
// Works whether CLAW_OPEN_ANGLE is smaller OR larger than CLAW_CLOSE_ANGLE.
int CLAW_OPEN_ANGLE  = 30;   // Servo angle when claw is fully OPEN
int CLAW_CLOSE_ANGLE = 110;  // Servo angle when claw is fully CLOSED

// Servo pulse limits in microseconds (500-2500 covers most SG90/MG90S servos;
// tighten to 900-2100 if your SG90 buzzes at the mechanical endpoints)
const int SERVO_MIN_US = 500;
const int SERVO_MAX_US = 2500;

// --- 28BYJ-48 Travel Limits (FULL4WIRE = ~2048 steps per 360 deg shaft rev) ---
// Start conservatively and tune to your arm's physical travel stops:
//   ~512 steps = 90 deg, ~1024 steps = 180 deg (at the 28BYJ-48 output shaft)
const long BASE_MAX_STEPS      = 1024;  // Base rotation range (~180 deg)
const long LOWER_ARM_MAX_STEPS = 512;   // Lower / main arm range (~90 deg)
const long UPPER_ARM_MAX_STEPS = 512;   // Upper / horizontal arm range (~90 deg)

// Flip to true if a motor moves opposite to your potentiometer direction
const bool INVERT_BASE      = false;
const bool INVERT_LOWER_ARM = false;
const bool INVERT_UPPER_ARM = false;

// --- Low-Speed, High-Torque Motion Settings (steps/sec & steps/sec^2) ---
// 28BYJ-48 delivers noticeably stronger torque at slower speeds in FULL4WIRE
// (two-phase-on) mode. Lowering MAX_SPEED further (e.g., 150) increases torque;
// raising above ~400-500 steps/sec risks skipped steps under arm weight.
const float BASE_MAX_SPEED      = 220.0f;  // ~6.4 RPM
const float BASE_ACCEL          = 140.0f;

const float LOWER_MAX_SPEED     = 180.0f;  // ~5.3 RPM (heaviest load -> slower for torque)
const float LOWER_ACCEL         = 110.0f;

const float UPPER_MAX_SPEED     = 180.0f;  // ~5.3 RPM
const float UPPER_ACCEL         = 110.0f;

// --- Noise Filtering & Startup Safety ---
// Exponential moving average factor (0.05 = smoother/slower, 0.25 = snappier)
const float POT_SMOOTHING = 0.15f;

// Deadband ignores tiny ADC fluctuations when potentiometers are stationary
const long STEP_DEADBAND  = 6;  // Minimum step change to move
const int  SERVO_DEADBAND = 2;  // Minimum degree change to move

// When true, the arm treats its power-on physical position as matching the
// current potentiometer readings so it will NOT jump violently on boot.
// Park the arm and set all potentiometers to their neutral midpoint before power-on.
const bool SYNC_POSITION_ON_BOOT = true;

// Set to true to print live potentiometer, step, and claw angle readings over USB
const bool ENABLE_SERIAL_DEBUG = true;

// ============================================================================
// 2. PIN ASSIGNMENTS (17 safe, non-strapping GPIOs on 30-pin & 38-pin ESP32)
// ============================================================================

// Potentiometer inputs — ADC1 pins ONLY (safe even if Wi-Fi is added later)
const int POT_BASE_PIN      = 34;  // Input-only ADC1_CH6
const int POT_LOWER_ARM_PIN = 35;  // Input-only ADC1_CH7
const int POT_UPPER_ARM_PIN = 32;  // ADC1_CH4
const int POT_CLAW_PIN      = 33;  // ADC1_CH5

// Stepper 1: Base rotation (ULN2003 #1)
const int BASE_IN1 = 25;
const int BASE_IN2 = 26;
const int BASE_IN3 = 27;
const int BASE_IN4 = 14;

// Stepper 2: Lower / Main arm joint (ULN2003 #2)
const int LOWER_IN1 = 23;
const int LOWER_IN2 = 22;
const int LOWER_IN3 = 21;
const int LOWER_IN4 = 19;

// Stepper 3: Upper / Horizontal arm joint (ULN2003 #3)
const int UPPER_IN1 = 18;
const int UPPER_IN2 = 17;
const int UPPER_IN3 = 16;
const int UPPER_IN4 = 4;

// Claw / Gripper Servo signal pin (powered from external 5V PSU + common GND)
const int CLAW_SERVO_PIN = 13;

// ============================================================================
// 3. OBJECTS & RUNTIME STATE
// ============================================================================

// IMPORTANT for 28BYJ-48 + ULN2003:
//   - FULL4WIRE energizes two coils at a time for maximum holding & running torque.
//   - Pin order MUST be (IN1, IN3, IN2, IN4) for proper bidirectional stepping!
AccelStepper stepperBase(AccelStepper::FULL4WIRE,  BASE_IN1,  BASE_IN3,  BASE_IN2,  BASE_IN4);
AccelStepper stepperLower(AccelStepper::FULL4WIRE, LOWER_IN1, LOWER_IN3, LOWER_IN2, LOWER_IN4);
AccelStepper stepperUpper(AccelStepper::FULL4WIRE, UPPER_IN1, UPPER_IN3, UPPER_IN2, UPPER_IN4);

Servo clawServo;

float smoothPotBase  = 0.0f;
float smoothPotLower = 0.0f;
float smoothPotUpper = 0.0f;
float smoothPotClaw  = 0.0f;

long lastTargetBase  = 0;
long lastTargetLower = 0;
long lastTargetUpper = 0;
int  lastClawAngle   = -1;

unsigned long lastPotReadMs = 0;
unsigned long lastDebugMs   = 0;

const unsigned long POT_READ_INTERVAL_MS = 15;   // ~66 Hz input polling
const unsigned long DEBUG_INTERVAL_MS    = 500;  // 2 Hz serial telemetry

// ============================================================================
// 4. HELPER FUNCTIONS
// ============================================================================

long mapPotToSteps(float potValue, long maxSteps, bool invert) {
  long clamped = constrain((long)potValue, 0L, 4095L);
  if (invert) {
    return map(clamped, 0L, 4095L, maxSteps, 0L);
  }
  return map(clamped, 0L, 4095L, 0L, maxSteps);
}

int mapPotToClawAngle(float potValue) {
  long clamped = constrain((long)potValue, 0L, 4095L);
  int rawAngle = (int)map(clamped, 0L, 4095L, CLAW_OPEN_ANGLE, CLAW_CLOSE_ANGLE);
  int minAngle = min(CLAW_OPEN_ANGLE, CLAW_CLOSE_ANGLE);
  int maxAngle = max(CLAW_OPEN_ANGLE, CLAW_CLOSE_ANGLE);
  return constrain(rawAngle, minAngle, maxAngle);
}

// ============================================================================
// 5. SETUP
// ============================================================================

void setup() {
  if (ENABLE_SERIAL_DEBUG) {
    Serial.begin(115200);
    delay(200);
    Serial.println(F("\n=== EEZYbotARM MK3 — ESP32 28BYJ-48 (ULN2003) + Claw Servo ==="));
  }

  // Configure ESP32 12-bit ADC (0..4095 across ~0..3.3V)
  analogReadResolution(12);
  analogSetAttenuation(ADC_11db);

  pinMode(POT_BASE_PIN, INPUT);
  pinMode(POT_LOWER_ARM_PIN, INPUT);
  pinMode(POT_UPPER_ARM_PIN, INPUT);
  pinMode(POT_CLAW_PIN, INPUT);

  // Configure AccelStepper high-torque low-speed profiles
  stepperBase.setMaxSpeed(BASE_MAX_SPEED);
  stepperBase.setAcceleration(BASE_ACCEL);

  stepperLower.setMaxSpeed(LOWER_MAX_SPEED);
  stepperLower.setAcceleration(LOWER_ACCEL);

  stepperUpper.setMaxSpeed(UPPER_MAX_SPEED);
  stepperUpper.setAcceleration(UPPER_ACCEL);

  // Allocate PWM timer and attach claw servo
  ESP32PWM::allocateTimer(0);
  clawServo.setPeriodHertz(50);
  clawServo.attach(CLAW_SERVO_PIN, SERVO_MIN_US, SERVO_MAX_US);

  // Pre-fill EMA filters so startup readings are stable
  smoothPotBase  = analogRead(POT_BASE_PIN);
  smoothPotLower = analogRead(POT_LOWER_ARM_PIN);
  smoothPotUpper = analogRead(POT_UPPER_ARM_PIN);
  smoothPotClaw  = analogRead(POT_CLAW_PIN);

  for (int i = 0; i < 20; i++) {
    smoothPotBase  += POT_SMOOTHING * (analogRead(POT_BASE_PIN)      - smoothPotBase);
    smoothPotLower += POT_SMOOTHING * (analogRead(POT_LOWER_ARM_PIN) - smoothPotLower);
    smoothPotUpper += POT_SMOOTHING * (analogRead(POT_UPPER_ARM_PIN) - smoothPotUpper);
    smoothPotClaw  += POT_SMOOTHING * (analogRead(POT_CLAW_PIN)      - smoothPotClaw);
    delay(5);
  }

  lastTargetBase  = mapPotToSteps(smoothPotBase,  BASE_MAX_STEPS,      INVERT_BASE);
  lastTargetLower = mapPotToSteps(smoothPotLower, LOWER_ARM_MAX_STEPS, INVERT_LOWER_ARM);
  lastTargetUpper = mapPotToSteps(smoothPotUpper, UPPER_ARM_MAX_STEPS, INVERT_UPPER_ARM);
  lastClawAngle   = mapPotToClawAngle(smoothPotClaw);

  if (SYNC_POSITION_ON_BOOT) {
    stepperBase.setCurrentPosition(lastTargetBase);
    stepperLower.setCurrentPosition(lastTargetLower);
    stepperUpper.setCurrentPosition(lastTargetUpper);
  } else {
    stepperBase.moveTo(lastTargetBase);
    stepperLower.moveTo(lastTargetLower);
    stepperUpper.moveTo(lastTargetUpper);
  }

  clawServo.write(lastClawAngle);

  if (ENABLE_SERIAL_DEBUG) {
    Serial.printf("Claw calibration: OPEN=%d deg, CLOSE=%d deg\n",
                  CLAW_OPEN_ANGLE, CLAW_CLOSE_ANGLE);
    Serial.println(F("Ready. Turn potentiometers to move the arm."));
  }
}

// ============================================================================
// 6. MAIN LOOP (NON-BLOCKING)
// ============================================================================

void loop() {
  unsigned long now = millis();

  // Poll potentiometers at a fixed interval without blocking stepper pulses
  if (now - lastPotReadMs >= POT_READ_INTERVAL_MS) {
    lastPotReadMs = now;

    smoothPotBase  += POT_SMOOTHING * (analogRead(POT_BASE_PIN)      - smoothPotBase);
    smoothPotLower += POT_SMOOTHING * (analogRead(POT_LOWER_ARM_PIN) - smoothPotLower);
    smoothPotUpper += POT_SMOOTHING * (analogRead(POT_UPPER_ARM_PIN) - smoothPotUpper);
    smoothPotClaw  += POT_SMOOTHING * (analogRead(POT_CLAW_PIN)      - smoothPotClaw);

    long targetBase  = mapPotToSteps(smoothPotBase,  BASE_MAX_STEPS,      INVERT_BASE);
    long targetLower = mapPotToSteps(smoothPotLower, LOWER_ARM_MAX_STEPS, INVERT_LOWER_ARM);
    long targetUpper = mapPotToSteps(smoothPotUpper, UPPER_ARM_MAX_STEPS, INVERT_UPPER_ARM);
    int  targetClaw  = mapPotToClawAngle(smoothPotClaw);

    // Apply deadband before updating targets to keep motors quiet when idle
    if (abs(targetBase - lastTargetBase) >= STEP_DEADBAND) {
      lastTargetBase = targetBase;
      stepperBase.moveTo(lastTargetBase);
    }

    if (abs(targetLower - lastTargetLower) >= STEP_DEADBAND) {
      lastTargetLower = targetLower;
      stepperLower.moveTo(lastTargetLower);
    }

    if (abs(targetUpper - lastTargetUpper) >= STEP_DEADBAND) {
      lastTargetUpper = targetUpper;
      stepperUpper.moveTo(lastTargetUpper);
    }

    if (abs(targetClaw - lastClawAngle) >= SERVO_DEADBAND) {
      lastClawAngle = targetClaw;
      clawServo.write(lastClawAngle);
    }
  }

  // Must run as frequently as possible for smooth simultaneous stepping
  stepperBase.run();
  stepperLower.run();
  stepperUpper.run();

  // Optional Serial Monitor output for calibration
  if (ENABLE_SERIAL_DEBUG && (now - lastDebugMs >= DEBUG_INTERVAL_MS)) {
    lastDebugMs = now;
    Serial.printf(
      "Base: %ld/%ld | Lower: %ld/%ld | Upper: %ld/%ld | Claw: %d deg (Pot4=%d)\n",
      stepperBase.currentPosition(),  lastTargetBase,
      stepperLower.currentPosition(), lastTargetLower,
      stepperUpper.currentPosition(), lastTargetUpper,
      lastClawAngle, (int)smoothPotClaw
    );
  }
}