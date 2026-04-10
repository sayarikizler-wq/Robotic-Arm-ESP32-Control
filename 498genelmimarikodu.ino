#include <Arduino.h>

// ====================== PIN DEFINITIONS ======================
const int ENA_PIN = 25;
const int IN1_PIN = 26;
const int IN2_PIN = 27;

const int ENB_PIN = 14;
const int IN3_PIN = 12;
const int IN4_PIN = 13;

const int ENC1_A = 34;
const int ENC1_B = 35;
const int ENC2_A = 32;
const int ENC2_B = 33;

const int SERVO_PIN = 4;   // Change if needed

// ====================== PWM DEFINITIONS ======================
const int PWM_FREQ_MOTOR = 20000;
const int PWM_RES_MOTOR  = 8;

const int PWM_FREQ_SERVO = 50;
const int PWM_RES_SERVO  = 16;

// ====================== ROBOT CALIBRATION ======================
float targetShoulder = 90.0;
float targetElbow = 90.0;

const float KP_SHOULDER = 3.5;
const float KP_ELBOW = 3.5;

const float SHOULDER_COUNTS_PER_DEG = 10.0;   // calibrate
const float ELBOW_COUNTS_PER_DEG = 10.0;      // calibrate

const float ANGLE_TOL = 2.0;

// ====================== ENCODERS ======================
volatile long enc1Count = 0;
volatile long enc2Count = 0;

void IRAM_ATTR enc1ISR() {
  if (digitalRead(ENC1_A) == digitalRead(ENC1_B)) enc1Count++;
  else enc1Count--;
}

void IRAM_ATTR enc2ISR() {
  if (digitalRead(ENC2_A) == digitalRead(ENC2_B)) enc2Count++;
  else enc2Count--;
}

// ====================== HELPER ======================
float getShoulderAngle() {
  return 90.0 + ((float)enc1Count / SHOULDER_COUNTS_PER_DEG);
}

float getElbowAngle() {
  return 90.0 + ((float)enc2Count / ELBOW_COUNTS_PER_DEG);
}

// ====================== MOTOR CONTROL ======================
void motor1Drive(int pwm) {
  pwm = constrain(pwm, -255, 255);

  if (pwm > 0) {
    digitalWrite(IN1_PIN, HIGH);
    digitalWrite(IN2_PIN, LOW);
    analogWrite(ENA_PIN, pwm);
  } else if (pwm < 0) {
    digitalWrite(IN1_PIN, LOW);
    digitalWrite(IN2_PIN, HIGH);
    analogWrite(ENA_PIN, -pwm);
  } else {
    digitalWrite(IN1_PIN, LOW);
    digitalWrite(IN2_PIN, LOW);
    analogWrite(ENA_PIN, 0);
  }
}

void motor2Drive(int pwm) {
  pwm = constrain(pwm, -255, 255);

  if (pwm > 0) {
    digitalWrite(IN3_PIN, HIGH);
    digitalWrite(IN4_PIN, LOW);
    analogWrite(ENB_PIN, pwm);
  } else if (pwm < 0) {
    digitalWrite(IN3_PIN, LOW);
    digitalWrite(IN4_PIN, HIGH);
    analogWrite(ENB_PIN, -pwm);
  } else {
    digitalWrite(IN3_PIN, LOW);
    digitalWrite(IN4_PIN, LOW);
    analogWrite(ENB_PIN, 0);
  }
}

// ====================== SERVO CONTROL WITHOUT LIBRARY ======================
void setServoAngle(int angle) {
  angle = constrain(angle, 0, 180);

  int pulseUs = map(angle, 0, 180, 500, 2400);
  int duty = (pulseUs * 65535L) / 20000L;

  analogWrite(SERVO_PIN, duty / 257);  // fallback compatible style
}

// ====================== CLOSED LOOP CONTROL ======================
void controlArm() {
  float shoulderError = targetShoulder - getShoulderAngle();
  float elbowError = targetElbow - getElbowAngle();

  int pwm1 = (int)(KP_SHOULDER * shoulderError);
  int pwm2 = (int)(KP_ELBOW * elbowError);

  if (abs(shoulderError) < ANGLE_TOL) pwm1 = 0;
  if (abs(elbowError) < ANGLE_TOL) pwm2 = 0;

  pwm1 = constrain(pwm1, -255, 255);
  pwm2 = constrain(pwm2, -255, 255);

  motor1Drive(pwm1);
  motor2Drive(pwm2);
}

bool armReachedTarget() {
  return (abs(targetShoulder - getShoulderAngle()) < ANGLE_TOL &&
          abs(targetElbow - getElbowAngle()) < ANGLE_TOL);
}

void moveToAngles(float shoulderDeg, float elbowDeg) {
  targetShoulder = shoulderDeg;
  targetElbow = elbowDeg;

  unsigned long startTime = millis();
  while (!armReachedTarget() && millis() - startTime < 6000) {
    controlArm();
    delay(5);
  }

  motor1Drive(0);
  motor2Drive(0);
}

// ====================== PICK AND PLACE ======================
void openGripper() {
  setServoAngle(20);
  delay(700);
}

void closeGripper() {
  setServoAngle(90);
  delay(700);
}

void pickAndPlaceRightToLeft() {
  moveToAngles(90, 90);
  openGripper();

  // Move to right pickup area
  moveToAngles(45, 120);
  delay(400);

  closeGripper();

  // Lift slightly
  moveToAngles(70, 100);
  delay(400);

  // Move to left place area
  moveToAngles(135, 120);
  delay(400);

  openGripper();

  // Return home
  moveToAngles(90, 90);
}

// ====================== SETUP ======================
void setup() {
  Serial.begin(115200);

  pinMode(ENA_PIN, OUTPUT);
  pinMode(IN1_PIN, OUTPUT);
  pinMode(IN2_PIN, OUTPUT);

  pinMode(ENB_PIN, OUTPUT);
  pinMode(IN3_PIN, OUTPUT);
  pinMode(IN4_PIN, OUTPUT);

  pinMode(SERVO_PIN, OUTPUT);

  pinMode(ENC1_A, INPUT);
  pinMode(ENC1_B, INPUT);
  pinMode(ENC2_A, INPUT);
  pinMode(ENC2_B, INPUT);

  attachInterrupt(digitalPinToInterrupt(ENC1_A), enc1ISR, CHANGE);
  attachInterrupt(digitalPinToInterrupt(ENC2_A), enc2ISR, CHANGE);

  enc1Count = 0;
  enc2Count = 0;

  delay(2000);

  pickAndPlaceRightToLeft();
}

// ====================== LOOP ======================
void loop() {
  controlArm();
}