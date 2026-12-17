// ============================================================
// TB6612FNG Dual Motor Test Code
// Board: Arduino Nano (ATmega328P)
//
// Right Motor (AO1, AO2): AIN1 = D7, AIN2 = D8, PWMA = D6
// Left  Motor (BO1, BO2): BIN1 = D4, BIN2 = D3, PWMB = D5
// STBY: wired to 5V
// ============================================================

// Right Motor (Channel A)
const uint8_t AIN1 = 7;
const uint8_t AIN2 = 8;
const uint8_t PWMA = 6;

// Left Motor (Channel B)
const uint8_t BIN1 = 4;
const uint8_t BIN2 = 3;
const uint8_t PWMB = 5;

const int TEST_SPEED = 100; // Gentle speed (0-255, safe for 6V N20 on 7V VM)

void setLeftMotor(int speed) {
  speed = constrain(speed, -255, 255);
  if (speed > 0) {
    digitalWrite(BIN1, HIGH);
    digitalWrite(BIN2, LOW);
    analogWrite(PWMB, speed);
  } else if (speed < 0) {
    digitalWrite(BIN1, LOW);
    digitalWrite(BIN2, HIGH);
    analogWrite(PWMB, -speed);
  } else {
    digitalWrite(BIN1, LOW);
    digitalWrite(BIN2, LOW);
    analogWrite(PWMB, 0);
  }
}

void setRightMotor(int speed) {
  speed = constrain(speed, -255, 255);
  if (speed > 0) {
    digitalWrite(AIN1, HIGH);
    digitalWrite(AIN2, LOW);
    analogWrite(PWMA, speed);
  } else if (speed < 0) {
    digitalWrite(AIN1, LOW);
    digitalWrite(AIN2, HIGH);
    analogWrite(PWMA, -speed);
  } else {
    digitalWrite(AIN1, LOW);
    digitalWrite(AIN2, LOW);
    analogWrite(PWMA, 0);
  }
}

void stopMotors() {
  setLeftMotor(0);
  setRightMotor(0);
}

void setup() {
  Serial.begin(115200);

  pinMode(AIN1, OUTPUT);
  pinMode(AIN2, OUTPUT);
  pinMode(PWMA, OUTPUT);
  pinMode(BIN1, OUTPUT);
  pinMode(BIN2, OUTPUT);
  pinMode(PWMB, OUTPUT);

  stopMotors();
  Serial.println(F("=== Motor Test Starting in 3 seconds ==="));
  delay(3000);
}

void loop() {
  Serial.println(F("1. LEFT motor ONLY (Forward)"));
  setLeftMotor(TEST_SPEED);
  setRightMotor(0);
  delay(2500);

  stopMotors();
  delay(1500);

  Serial.println(F("2. RIGHT motor ONLY (Forward)"));
  setLeftMotor(0);
  setRightMotor(TEST_SPEED);
  delay(2500);

  stopMotors();
  delay(1500);

  Serial.println(F("3. BOTH motors FORWARD"));
  setLeftMotor(TEST_SPEED);
  setRightMotor(TEST_SPEED);
  delay(2500);

  stopMotors();
  delay(1500);

  Serial.println(F("4. BOTH motors BACKWARD"));
  setLeftMotor(-TEST_SPEED);
  setRightMotor(-TEST_SPEED);
  delay(2000);

  stopMotors();
  Serial.println(F("--- Cycle complete, pausing 3s ---"));
  delay(3000);
}
