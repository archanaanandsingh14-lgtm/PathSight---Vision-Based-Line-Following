/*
 * Project 10: Vision-Based Line Following — Motor Driver Firmware
 * Target: Arduino Uno / Nano / ESP32 with L298N Dual H-Bridge Driver
 * Serial Protocol (115200 baud): "L:<left_pwm>,R:<right_pwm>\n"
 * where PWM is signed [-255, 255]. Includes watchdog failsafe stop.
 */

const int ENA = 5;   // Left motor PWM
const int IN1 = 6;
const int IN2 = 7;

const int ENB = 10;  // Right motor PWM
const int IN3 = 8;
const int IN4 = 9;

const unsigned long WATCHDOG_MS = 500;
unsigned long lastCmdMillis = 0;
String inputBuffer = "";

void setMotor(int pwmPin, int dirA, int dirB, int pwm) {
  pwm = constrain(pwm, -255, 255);
  if (pwm > 0) {
    digitalWrite(dirA, HIGH);
    digitalWrite(dirB, LOW);
    analogWrite(pwmPin, pwm);
  } else if (pwm < 0) {
    digitalWrite(dirA, LOW);
    digitalWrite(dirB, HIGH);
    analogWrite(pwmPin, -pwm);
  } else {
    digitalWrite(dirA, LOW);
    digitalWrite(dirB, LOW);
    analogWrite(pwmPin, 0);
  }
}

void stopMotors() {
  setMotor(ENA, IN1, IN2, 0);
  setMotor(ENB, IN3, IN4, 0);
}

void parseCommand(const String& line) {
  int lIdx = line.indexOf("L:");
  int commaIdx = line.indexOf(',');
  int rIdx = line.indexOf("R:");
  if (lIdx < 0 || commaIdx < 0 || rIdx < 0) return;

  int leftPwm = line.substring(lIdx + 2, commaIdx).toInt();
  int rightPwm = line.substring(rIdx + 2).toInt();

  setMotor(ENA, IN1, IN2, leftPwm);
  setMotor(ENB, IN3, IN4, rightPwm);
  lastCmdMillis = millis();
}

void setup() {
  pinMode(ENA, OUTPUT);
  pinMode(IN1, OUTPUT);
  pinMode(IN2, OUTPUT);
  pinMode(ENB, OUTPUT);
  pinMode(IN3, OUTPUT);
  pinMode(IN4, OUTPUT);

  stopMotors();
  Serial.begin(115200);
  lastCmdMillis = millis();
}

void loop() {
  while (Serial.available() > 0) {
    char c = (char)Serial.read();
    if (c == '\n') {
      inputBuffer.trim();
      if (inputBuffer.length() > 0) {
        parseCommand(inputBuffer);
      }
      inputBuffer = "";
    } else if (inputBuffer.length() < 48) {
      inputBuffer += c;
    }
  }

  // Failsafe: halt robot if vision host stops sending frames
  if (millis() - lastCmdMillis > WATCHDOG_MS) {
    stopMotors();
  }
}
