/*
 * Laser-dot tracker (Arduino Nano 33 BLE - Motor Controller)
 */

#include <Arduino.h>

// --- MOTOR DRIVE PINS (L293D) ---
const int L_IN1 = D2;
const int L_IN2 = D3;
const int L_EN  = D6;
const int R_IN1 = D4;
const int R_IN2 = D5;
const int R_EN  = D7;

// Motor forward polarity (keeps forward driving straight)
const bool L_INVERT = true;
const bool R_INVERT = true;

// Flip this if the car curves AWAY from the dot instead of steering TOWARD it
const bool STEER_INVERT = true;

// --- TUNING PARAMETERS ---
const int BASE_SPEED = 145;       // Cruising PWM (0 - 255)
const int MIN_PWM = 95;           // Minimum PWM to overcome L293D voltage drop
const float KP = 120.0f;          // Proportional steering gain
const float KD = 30.0f;           // Derivative damping gain
const float DEADZONE = 0.08f;     // Straight-ahead tolerance
const float PIVOT_THRESH = 0.70f; // Error threshold to spin in place

// --- PROXIMITY STOP LIMITS (QVGA 320x240) ---
const int MAX_Y_BUMPER = 232;     // Stop when dot is right at the bottom edge
const int MAX_BLOB_WALL = 320;    // Stop when close-up core+halo fills a large area

unsigned long lastPacketTime = 0;
unsigned long lastControlTime = 0;
const unsigned long TIMEOUT_MS = 350;

float prevErr = 0.0f;
char rxBuf[48];
uint8_t rxIdx = 0;

void setSingleMotor(int in1, int in2, int en, int speed, bool invert) {
  if (invert) speed = -speed;

  if (speed > 15) {
    digitalWrite(in1, HIGH);
    digitalWrite(in2, LOW);
    analogWrite(en, constrain(max(speed, MIN_PWM), 0, 255));
  } else if (speed < -15) {
    digitalWrite(in1, LOW);
    digitalWrite(in2, HIGH);
    analogWrite(en, constrain(max(-speed, MIN_PWM), 0, 255));
  } else {
    digitalWrite(in1, LOW);
    digitalWrite(in2, LOW);
    analogWrite(en, 0);
  }
}

void driveMotors(int leftSpeed, int rightSpeed) {
  setSingleMotor(L_IN1, L_IN2, L_EN, leftSpeed, L_INVERT);
  setSingleMotor(R_IN1, R_IN2, R_EN, rightSpeed, R_INVERT);
}

void stopCar() {
  driveMotors(0, 0);
}

void processPacket(char *line) {
  // Expected format: "S,err,cy,n,found"
  if (strncmp(line, "S,", 2) != 0) return;

  char *tok = strtok(line + 2, ",");
  if (!tok) return;
  float err = atof(tok);
  if (STEER_INVERT) err = -err;

  tok = strtok(NULL, ",");
  if (!tok) return;
  int cy = atoi(tok);

  tok = strtok(NULL, ",");
  if (!tok) return;
  int n = atoi(tok);

  tok = strtok(NULL, ",");
  if (!tok) return;
  int found = atoi(tok);

  unsigned long now = millis();
  float dt = (now - lastControlTime) / 1000.0f;
  if (dt <= 0.0f || dt > 0.5f) dt = 0.033f;
  lastControlTime = now;
  lastPacketTime = now;

  if (found != 1 || cy >= MAX_Y_BUMPER || n >= MAX_BLOB_WALL) {
    prevErr = 0.0f;
    stopCar();
    return;
  }

  float derivative = (err - prevErr) / dt;
  prevErr = err;

  if (abs(err) <= DEADZONE && abs(derivative) < 0.5f) {
    driveMotors(BASE_SPEED, BASE_SPEED);
    return;
  }

  float turn = (KP * err) + (KD * derivative);

  if (abs(err) > PIVOT_THRESH) {
    int pivotSpeed = constrain((int)abs(turn), MIN_PWM, 175);
    driveMotors(err > 0 ? pivotSpeed : -pivotSpeed,
                err > 0 ? -pivotSpeed : pivotSpeed);
  } else {
    driveMotors(BASE_SPEED + (int)turn, BASE_SPEED - (int)turn);
  }
}

void setup() {
  pinMode(L_IN1, OUTPUT); pinMode(L_IN2, OUTPUT); pinMode(L_EN, OUTPUT);
  pinMode(R_IN1, OUTPUT); pinMode(R_IN2, OUTPUT); pinMode(R_EN, OUTPUT);
  stopCar();

  Serial.begin(115200);
  Serial1.begin(115200);
}

void loop() {
  while (Serial1.available() > 0) {
    char c = (char)Serial1.read();
    if (c == '\n') {
      rxBuf[rxIdx] = '\0';
      processPacket(rxBuf);
      rxIdx = 0;
    } else if (c != '\r' && rxIdx < sizeof(rxBuf) - 1) {
      rxBuf[rxIdx++] = c;
    }
  }

  if (millis() - lastPacketTime > TIMEOUT_MS) {
    stopCar();
  }
}