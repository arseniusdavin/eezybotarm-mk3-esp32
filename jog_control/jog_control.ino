/*
 * EEZYbotARM MK3 — ESP32 Continuous Jog Control (3x 28BYJ-48 + ULN2003 & 1x Claw Servo)
 *
 * Control Behavior:
 *   - Pots 1-3 (Base, Lower Arm, Upper Arm): Center-stop continuous velocity control
 *       * 1800 .. 2200 -> STOP (holds position)
 *       * < 1800       -> Move ANTI-CLOCKWISE continuously (faster further from center)
 *       * > 2200       -> Move CLOCKWISE continuously (faster further from center)
 *   - Pot 4 (Claw): Direct angle mapping between CLAW_OPEN_ANGLE and CLAW_CLOSE_ANGLE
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

// --- Potentiometer Center Deadzone (ESP32 12-bit ADC: 0 to 4095) ---
// Steppers STOP when potentiometer reading is between LOW and HIGH.
// Below LOW  -> Anti-clockwise (CCW)
// Above HIGH -> Clockwise (CW)
const int POT_DEADZONE_LOW  = 1800;
const int POT_DEADZONE_HIGH = 2200;

// Flip to true if a motor's physical CW/CCW direction is opposite to your wiring
const bool INVERT_BASE      = false;
const bool INVERT_LOWER_ARM = false;
const bool INVERT_UPPER_ARM = false;

// --- Low-Speed, High-Torque Motion Settings (steps/sec) ---
// 28BYJ-48 delivers stronger torque at slower speeds in FULL4WIRE (two-phase-on) mode.
// Speed scales smoothly from MIN_SPEED (just outside deadzone) to MAX_SPEED (at 0 or 4095).
// Set MIN_SPEED equal to MAX_SPEED if you prefer a single fixed speed.
const float STEPPER_MIN_SPEED = 45.0f;

const float BASE_MAX_SPEED    = 220.0f;  // ~6.4 RPM
const float LOWER_MAX_SPEED   = 180.0f;  // ~5.3 RPM (heaviest load -> slower for torque)
const float UPPER_MAX_SPEED   = 180.0f;  // ~5.3 RPM

// --- Noise Filtering & Holding Torque ---
// Exponential moving average factor (0.05 = smoother, 0.25 = snappier)
const float POT_SMOOTHING = 0.20f;
const int   SERVO_DEADBAND = 2;  // Minimum degree change to update claw servo

// Keep true so steppers hold the arm against gravity when pots are centered.
// Set false if you want coils to de-energize (stay cool) when stopped.
const bool HOLD_TORQUE_WHEN_STOPPED = true;

// Set to true to print live potentiometer readings, speeds, and claw angle over USB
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
//   - Pin order MUST be (IN1, IN3, IN2, IN4) for proper bidirectional stepping.
AccelStepper stepperBase(AccelStepper::FULL4WIRE,  BASE_IN1,  BASE_IN3,  BASE_IN2,  BASE_IN4);
AccelStepper stepperLower(AccelStepper::FULL4WIRE, LOWER_IN1, LOWER_IN3, LOWER_IN2, LOWER_IN4);
AccelStepper stepperUpper(AccelStepper::FULL4WIRE, UPPER_IN1, UPPER_IN3, UPPER_IN2, UPPER_IN4);

Servo clawServo;

float smoothPotBase  = 2048.0f;
float smoothPotLower = 2048.0f;
float smoothPotUpper = 2048.0f;
float smoothPotClaw  = 2048.0f;

float speedBase  = 0.0f;
float speedLower = 0.0f;
float speedUpper = 0.0f;
int   lastClawAngle = -1;

unsigned long lastPotReadMs = 0;
unsigned long lastDebugMs   = 0;

const unsigned long POT_READ_INTERVAL_MS = 15;   // ~66 Hz input polling
const unsigned long DEBUG_INTERVAL_MS    = 500;  // 2 Hz serial telemetry

// ============================================================================
// 4. HELPER FUNCTIONS
// ============================================================================

// Converts a 0..4095 potentiometer reading into a continuous stepper speed:
//   - 1800..2200 -> 0.0 (STOP)
//   - < 1800     -> negative speed (anti-clockwise / CCW)
//   - > 2200     -> positive speed (clockwise / CW)
float computeStepperSpeed(float potValue, float maxSpeed, bool invert) {
  int val = constrain((int)potValue, 0, 4095);
  float speed = 0.0f;

  if (val < POT_DEADZONE_LOW) {
    // Anti-clockwise: map 1799..0 -> MIN_SPEED..maxSpeed, then negate
    float ratio = (float)(POT_DEADZONE_LOW - val) / (float)POT_DEADZONE_LOW;
    speed = -(STEPPER_MIN_SPEED + ratio * (maxSpeed - STEPPER_MIN_SPEED));
  } else if (val > POT_DEADZONE_HIGH) {
    // Clockwise: map 2201..4095 -> MIN_SPEED..maxSpeed
    float ratio = (float)(val - POT_DEADZONE_HIGH) / (float)(4095 - POT_DEADZONE_HIGH);
    speed = STEPPER_MIN_SPEED + ratio * (maxSpeed - STEPPER_MIN_SPEED);
  } else {
    // Inside center deadzone (1800..2200): stop
    return 0.0f;
  }

  return invert ? -speed : speed;
}

int mapPotToClawAngle(float potValue) {
  long clamped = constrain((long)potValue, 0L, 4095L);
  int rawAngle = (int)map(clamped, 0L, 4095L, CLAW_OPEN_ANGLE, CLAW_CLOSE_ANGLE);
  int minAngle = min(CLAW_OPEN_ANGLE, CLAW_CLOSE_ANGLE);
  int maxAngle = max(CLAW_OPEN_ANGLE, CLAW_CLOSE_ANGLE);
  return constrain(rawAngle, minAngle, maxAngle);
}

void applyStepperSpeed(AccelStepper &stepper, float speed) {
  stepper.setSpeed(speed);
  if (speed == 0.0f && !HOLD_TORQUE_WHEN_STOPPED) {
    stepper.disableOutputs();
  }
}

// ============================================================================
// 5. SETUP
// ============================================================================

void setup() {
  if (ENABLE_SERIAL_DEBUG) {
    Serial.begin(115200);
    delay(200);
    Serial.println(F("\n=== EEZYbotARM MK3 — Continuous Jog (28BYJ-48 + Claw Servo) ==="));
  }

  // Configure ESP32 12-bit ADC (0..4095 across ~0..3.3V)
  analogReadResolution(12);
  analogSetAttenuation(ADC_11db);

  pinMode(POT_BASE_PIN, INPUT);
  pinMode(POT_LOWER_ARM_PIN, INPUT);
  pinMode(POT_UPPER_ARM_PIN, INPUT);
  pinMode(POT_CLAW_PIN, INPUT);

  // Configure maximum allowed speeds for AccelStepper::runSpeed()
  stepperBase.setMaxSpeed(BASE_MAX_SPEED);
  stepperLower.setMaxSpeed(LOWER_MAX_SPEED);
  stepperUpper.setMaxSpeed(UPPER_MAX_SPEED);

  stepperBase.setSpeed(0.0f);
  stepperLower.setSpeed(0.0f);
  stepperUpper.setSpeed(0.0f);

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

  lastClawAngle = mapPotToClawAngle(smoothPotClaw);
  clawServo.write(lastClawAngle);

  if (ENABLE_SERIAL_DEBUG) {
    Serial.printf("Deadzone: %d..%d | Claw: OPEN=%d deg, CLOSE=%d deg\n",
                  POT_DEADZONE_LOW, POT_DEADZONE_HIGH,
                  CLAW_OPEN_ANGLE, CLAW_CLOSE_ANGLE);
    Serial.println(F("Center pots (1800-2200) to stop, <1800 CCW, >2200 CW."));
  }
}

// ============================================================================
// 6. MAIN LOOP (NON-BLOCKING CONTINUOUS STEPPING)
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

    speedBase  = computeStepperSpeed(smoothPotBase,  BASE_MAX_SPEED,  INVERT_BASE);
    speedLower = computeStepperSpeed(smoothPotLower, LOWER_MAX_SPEED, INVERT_LOWER_ARM);
    speedUpper = computeStepperSpeed(smoothPotUpper, UPPER_MAX_SPEED, INVERT_UPPER_ARM);

    applyStepperSpeed(stepperBase,  speedBase);
    applyStepperSpeed(stepperLower, speedLower);
    applyStepperSpeed(stepperUpper, speedUpper);

    int targetClaw = mapPotToClawAngle(smoothPotClaw);
    if (abs(targetClaw - lastClawAngle) >= SERVO_DEADBAND) {
      lastClawAngle = targetClaw;
      clawServo.write(lastClawAngle);
    }
  }

  // Continuously step each motor at its current speed (no angle limit)
  if (speedBase  != 0.0f) stepperBase.runSpeed();
  if (speedLower != 0.0f) stepperLower.runSpeed();
  if (speedUpper != 0.0f) stepperUpper.runSpeed();

  // Optional Serial Monitor output for testing and calibration
  if (ENABLE_SERIAL_DEBUG && (now - lastDebugMs >= DEBUG_INTERVAL_MS)) {
    lastDebugMs = now;
    Serial.printf(
      "Base: Pot=%4d Spd=%6.1f | Lower: Pot=%4d Spd=%6.1f | Upper: Pot=%4d Spd=%6.1f | Claw: %d deg\n",
      (int)smoothPotBase,  speedBase,
      (int)smoothPotLower, speedLower,
      (int)smoothPotUpper, speedUpper,
      lastClawAngle
    );
  }
}
