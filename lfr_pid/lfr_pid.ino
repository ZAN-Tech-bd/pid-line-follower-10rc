// ============================================================
// 10-Sensor PID Line Follower Robot (LFR)
// Board:        Arduino Nano (ATmega328P)
// Sensor Array: TechShopBD Digital IR Sensor Array TCRT-10RC
//               (Rise-Time Mode: LOW -> HIGH with LED ON = HIGH)
// Motor Driver: Dual TB6612FNG (STBY -> 5V, VCC -> 5V, VM -> 7V)
// Motors:       2x N20 6V 500RPM
// ============================================================

// -------------------- PIN CONFIGURATION --------------------
const uint8_t NUM_SENSORS = 10;

// Sensor 1 (Left) -> Sensor 10 (Right)
const uint8_t sensorPins[NUM_SENSORS] = {
  A0,  // Sensor 1 (Far Left)
  A1,  // Sensor 2
  A2,  // Sensor 3
  A3,  // Sensor 4
  A4,  // Sensor 5 (Center Left)
  A5,  // Sensor 6 (Center Right)
  11,  // Sensor 7
  12,  // Sensor 8
  9,   // Sensor 9
  10   // Sensor 10 (Far Right)
};

const uint8_t LED_ON_PIN = 2;   // IR Emitter control pin -> D2
const uint8_t STATUS_LED = 13;  // Built-in Nano LED (Calibration indicator)

// Right Motor (Channel A: AO1, AO2)
const uint8_t AIN1 = 7;
const uint8_t AIN2 = 8;
const uint8_t PWMA = 6;

// Left Motor (Channel B: BO1, BO2)
const uint8_t BIN1 = 4;
const uint8_t BIN2 = 3;
const uint8_t PWMB = 5;

// -------------------- TUNING PARAMETERS --------------------
// If the robot turns AWAY from the black line, change this to true:
const bool INVERT_SENSOR_ORDER = true;

// Set true for Black Line on White Surface, false for White Line on Black
const bool BLACK_LINE_ON_WHITE = true;

// Speed settings (0 - 255). Safe range for 6V N20 on 7V VM is up to ~215
const int BASE_SPEED = 115;       // Straight-line cruising speed (start 100-120, then raise)
const int MAX_SPEED  = 185;       // Max forward PWM limit (increase up to 215 after tuning)
const int MIN_SPEED  = -130;      // Max reverse PWM for inner wheel on sharp turns
const int SEARCH_SPEED = 120;     // Pivot speed when recovering a lost line / 90-deg turn

// PID Gains (error range: -4500 to +4500)
float Kp = 0.045;                 // Proportional gain (steering strength)
float Ki = 0.000;                 // Integral gain (keep 0.0 for most tracks)
float Kd = 0.350;                 // Derivative gain (damping / stops wobbling)

// Sensor timing & loop rate
const uint16_t MAX_COUNT = 2000;          // Rise-time poll timeout
const uint16_t NOISE_FLOOR = 120;         // Ignore normalized values below 120/1000
const uint16_t CALIBRATION_MS = 4000;     // 4 seconds startup auto-calibration
const uint16_t LOOP_PERIOD_US = 2500;     // Fixed 400 Hz PID loop for stable Kd

// -------------------- RUNTIME STATE --------------------
uint16_t sensorRaw[NUM_SENSORS];
uint16_t sensorMin[NUM_SENSORS];
uint16_t sensorMax[NUM_SENSORS];
uint16_t sensorNorm[NUM_SENSORS];

// Cached port registers for fast sensor reading
uint8_t sensorBitMask[NUM_SENSORS];
volatile uint8_t *sensorInReg[NUM_SENSORS];

float lastError = 0.0;
float integral  = 0.0;
int8_t lastTurnDir = 1;           // -1 = line last seen on Left, +1 = Right

// -------------------- MOTOR FUNCTIONS --------------------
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

void setMotors(int leftSpeed, int rightSpeed) {
  setLeftMotor(leftSpeed);
  setRightMotor(rightSpeed);
}

// -------------------- SENSOR FUNCTIONS --------------------
uint16_t readSingleSensor(uint8_t idx) {
  uint8_t pin = sensorPins[idx];
  uint8_t bit = sensorBitMask[idx];
  volatile uint8_t *inReg = sensorInReg[idx];

  // Discharge to 0V, then measure rise time (0 -> 1)
  pinMode(pin, OUTPUT);
  digitalWrite(pin, LOW);
  delayMicroseconds(50);

  pinMode(pin, INPUT);

  uint16_t count = 0;
  while ((*inReg & bit) == 0) {
    count++;
    if (count >= MAX_COUNT) {
      break;
    }
  }
  return count;
}

void readRawSensors() {
  for (uint8_t i = 0; i < NUM_SENSORS; i++) {
    uint8_t targetIdx = INVERT_SENSOR_ORDER ? (NUM_SENSORS - 1 - i) : i;
    sensorRaw[targetIdx] = readSingleSensor(i);
  }
}

// Sweep the robot side-to-side over both black line and white surface for 4s
void calibrateSensors() {
  for (uint8_t i = 0; i < NUM_SENSORS; i++) {
    sensorMin[i] = 65535;
    sensorMax[i] = 0;
  }

  unsigned long startMs = millis();
  unsigned long lastBlink = 0;
  bool ledState = false;

  while (millis() - startMs < CALIBRATION_MS) {
    readRawSensors();
    for (uint8_t i = 0; i < NUM_SENSORS; i++) {
      if (sensorRaw[i] < sensorMin[i]) sensorMin[i] = sensorRaw[i];
      if (sensorRaw[i] > sensorMax[i]) sensorMax[i] = sensorRaw[i];
    }

    // Fast blink LED during calibration
    if (millis() - lastBlink >= 80) {
      lastBlink = millis();
      ledState = !ledState;
      digitalWrite(STATUS_LED, ledState);
    }
  }

  // Fallback safeguard if a sensor never saw both black and white
  for (uint8_t i = 0; i < NUM_SENSORS; i++) {
    if (sensorMax[i] <= sensorMin[i] + 15) {
      sensorMin[i] = 15;
      sensorMax[i] = 100;
    }
  }

  // Solid LED for 1.5s = Calibration done, place robot on line!
  digitalWrite(STATUS_LED, HIGH);
  delay(1500);
  digitalWrite(STATUS_LED, LOW);
}

// Returns weighted line position 0..9000 (4500 = dead center)
// Sets onLine = true if at least one sensor sees the line
int readLinePosition(bool &onLine, uint8_t &activeCount) {
  readRawSensors();

  unsigned long weightedSum = 0;
  unsigned long sum = 0;
  activeCount = 0;

  for (uint8_t i = 0; i < NUM_SENSORS; i++) {
    long val = map(sensorRaw[i], sensorMin[i], sensorMax[i], 0, 1000);
    val = constrain(val, 0, 1000);

    if (!BLACK_LINE_ON_WHITE) {
      val = 1000 - val;
    }

    if (val < NOISE_FLOOR) {
      val = 0;
    }

    sensorNorm[i] = (uint16_t)val;

    if (val > 400) {
      activeCount++;
    }

    weightedSum += (unsigned long)val * (i * 1000UL);
    sum += (unsigned long)val;
  }

  if (sum == 0) {
    onLine = false;
    return (lastTurnDir < 0) ? 0 : 9000;
  }

  onLine = true;
  return (int)(weightedSum / sum);
}

// -------------------- SETUP & MAIN LOOP --------------------
void setup() {
  pinMode(STATUS_LED, OUTPUT);
  digitalWrite(STATUS_LED, LOW);

  // Motor pins
  pinMode(AIN1, OUTPUT);
  pinMode(AIN2, OUTPUT);
  pinMode(PWMA, OUTPUT);
  pinMode(BIN1, OUTPUT);
  pinMode(BIN2, OUTPUT);
  pinMode(PWMB, OUTPUT);
  setMotors(0, 0);

  // Pre-cache sensor port registers for fast polling
  for (uint8_t i = 0; i < NUM_SENSORS; i++) {
    sensorBitMask[i] = digitalPinToBitMask(sensorPins[i]);
    uint8_t port = digitalPinToPort(sensorPins[i]);
    sensorInReg[i] = portInputRegister(port);
  }

  // Turn IR LEDs ON
  pinMode(LED_ON_PIN, OUTPUT);
  digitalWrite(LED_ON_PIN, HIGH);
  delay(20);

  // Run 4-second auto-calibration before starting
  calibrateSensors();
}

void loop() {
  unsigned long loopStart = micros();

  bool onLine = false;
  uint8_t activeCount = 0;
  int position = readLinePosition(onLine, activeCount);

  if (!onLine) {
    // Lost line (sharp 90-degree turn or overshoot): pivot toward last known side
    integral = 0.0;
    if (lastTurnDir < 0) {
      setMotors(-SEARCH_SPEED, SEARCH_SPEED);   // Pivot Left
    } else {
      setMotors(SEARCH_SPEED, -SEARCH_SPEED);   // Pivot Right
    }
  } else if (activeCount >= 8) {
    // All-black intersection / cross / checkpoint: drive straight across
    setMotors(BASE_SPEED, BASE_SPEED);
  } else {
    // Normal PID line tracking
    // Center of 10 sensors (0..9000) is 4500
    float error = (float)(position - 4500);

    // Remember which side the line is heading toward for sharp turn recovery
    if (sensorNorm[0] > 500 || sensorNorm[1] > 500) {
      lastTurnDir = -1;  // Line seen on Far Left
    } else if (sensorNorm[8] > 500 || sensorNorm[9] > 500) {
      lastTurnDir = 1;   // Line seen on Far Right
    } else if (error < -1200) {
      lastTurnDir = -1;
    } else if (error > 1200) {
      lastTurnDir = 1;
    }

    // PID calculation
    integral = constrain(integral + error, -10000.0f, 10000.0f);
    float derivative = error - lastError;
    lastError = error;

    float correction = (Kp * error) + (Ki * integral) + (Kd * derivative);

    int leftSpeed  = constrain((int)(BASE_SPEED + correction), MIN_SPEED, MAX_SPEED);
    int rightSpeed = constrain((int)(BASE_SPEED - correction), MIN_SPEED, MAX_SPEED);

    setMotors(leftSpeed, rightSpeed);
  }

  // Maintain fixed loop timing (~400 Hz) so Kd stays consistent
  while (micros() - loopStart < LOOP_PERIOD_US) {
    // wait
  }
}
