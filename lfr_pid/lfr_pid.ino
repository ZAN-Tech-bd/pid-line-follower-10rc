// ============================================================
// 10-Sensor Competition PID Line Follower Robot (LFR)
// Target Track: 3rd Ibn Ahmad Al-Biruni Science Fest 2026 (Robodemy)
//               & ZAN Tech 6x4 ft Challenge Practice Track (3 cm line)
//
// Board:        Arduino Nano (ATmega328P)
// Sensor Array: TechShopBD Digital IR Sensor Array TCRT-10RC
//               (Rise-Time Mode: LOW -> HIGH with LED ON = HIGH)
// Motor Driver: Dual TB6612FNG (STBY -> 5V, VCC -> 5V, VM -> 7V)
// Motors:       2x N20 6V 500RPM
//
// Handled Obstacles:
//   1. Staggered / Offset Dashed Lines (straight gap coasting + center-reset)
//   2. 90-deg & Acute (35-60 deg) Zig-Zag Corners (edge memory + active brake)
//   3. Dead-End Stems & Oval Whiskers (Reverse-to-line + 180-deg U-Turn)
//   4. 4-Petal Flower & Flared Oval Y-Splits (priority-side masking + X crossing)
//   5. Electronic Diode Symbols (|>| : T-junction + 60-deg + '+' cross)
//   6. Double Figure-8 & Teardrop Crossing Loops (skew-tolerant '+' cross)
//   7. Checkpoint-Friendly Non-Locking All-Black Stop (no recalibration needed)
// ============================================================

// -------------------- PIN CONFIGURATION --------------------
const uint8_t NUM_SENSORS = 10;

// Physical Sensor 1 -> Sensor 10 pin mapping
const uint8_t sensorPins[NUM_SENSORS] = {
  A0,  // Sensor 1
  A1,  // Sensor 2
  A2,  // Sensor 3
  A3,  // Sensor 4
  A4,  // Sensor 5
  A5,  // Sensor 6
  11,  // Sensor 7
  12,  // Sensor 8
  9,   // Sensor 9
  10   // Sensor 10
};

const uint8_t LED_ON_PIN = 2;   // IR Emitter control pin -> D2
const uint8_t STATUS_LED = 13;  // Built-in Nano LED (Calibration / All-Black Stop indicator)

// Right Motor (Channel A: AO1, AO2)
const uint8_t AIN1 = 7;
const uint8_t AIN2 = 8;
const uint8_t PWMA = 6;

// Left Motor (Channel B: BO1, BO2)
const uint8_t BIN1 = 4;
const uint8_t BIN2 = 3;
const uint8_t PWMB = 5;

// -------------------- TUNING PARAMETERS --------------------
// Sensor PCB orientation: true = S10 is Left (idx 0), S1 is Right (idx 9)
const bool INVERT_SENSOR_ORDER = true;

// Set true for Black Line on White Surface, false for White Line on Black
const bool BLACK_LINE_ON_WHITE = true;

// Maze / Loop Turn Priority: -1 = Left-Hand Rule (Recommended), +1 = Right-Hand Rule
const int8_t PRIORITY_DIR = -1;

// Speed settings (0 - 255). Safe range for 6V N20 on 7V VM is up to ~215
const int BASE_SPEED   = 95;      // Controlled competition speed for technical obstacles
const int MAX_SPEED    = 175;     // Max forward PWM limit
const int MIN_SPEED    = -135;    // Max reverse PWM for inner wheel during PID curves
const int TURN_SPEED   = 100;     // Crisp, low-overshoot pivot speed for corners/diodes/loops
const int GAP_SPEED    = 95;      // Straight coast speed across staggered dashed-line gaps
const int REV_SPEED    = 90;      // Reverse speed when backing out of a dead-end stub

// PID Gains (error range: -4500 to +4500, tuned for 3 cm wide black line)
float Kp = 0.050;                 // Proportional steering strength
float Ki = 0.000;                 // Integral gain (keep 0.0 for technical tracks)
float Kd = 0.420;                 // Derivative damping

// Obstacle & Junction Timings (ms)
const uint16_t CORNER_MEMORY_MS   = 500;  // Outer edge memory window for acute V-turns
const uint16_t CORNER_LOCK_MS     = 180;  // Prevent opposite-edge noise from flipping corner dir
const uint16_t CENTER_CLEAR_MS    = 55;   // Clean centered tracking clears cornerMemory (staggered dashes!)
const uint16_t JUNCTION_STEP_MS   = 85;   // Forward step (~2.5 cm) to clear 3 cm bar & verify '+' cross
const uint16_t ACUTE_CLEAR_MS     = 85;   // Extra clear window on fat acute V-wedges
const uint16_t CROSS_VERIFY_MS    = 50;   // Extra step at T/+ to distinguish T-junction vs '+' cross
const uint16_t ALL_BLACK_STOP_MS  = 280;  // Continuous ALL-BLACK time before non-locking stop
const uint16_t START_IGNORE_MS    = 4000; // Ignore Finish-Box stop during first 4s (leaving Start Box)
const uint16_t GAP_STRAIGHT_MS    = 250;  // Max straight coast for staggered dashed-line gaps (~6-7 cm)
const uint16_t DEAD_END_REV_MS    = 380;  // Max reverse time to re-acquire a dead-end stub before U-turn
const uint16_t TURN_MIN_KICK_MS   = 120;  // Min blind kick-off when turning off a continuing straight line
const uint16_t TURN_TIMEOUT_MS    = 1400; // Safety timeout for committed pivot (covers 180-deg U-turns)
const uint16_t BRAKE_MS           = 35;   // Active short-brake after turn to stop dead-center

// Sensor acquisition & loop timing
const uint8_t  OVERSAMPLE     = 4;
const uint16_t MAX_COUNT      = 1500;
const uint16_t NOISE_FLOOR    = 150;      // Below 150/1000 treated as pure white
const uint16_t LINE_TH        = 400;      // Binary black threshold (0..1000)
const uint16_t CALIBRATION_MS = 5000;     // 5 seconds startup auto-calibration
const uint16_t LOOP_PERIOD_US = 3000;     // Fixed 333 Hz PID loop

// -------------------- RUNTIME STATE --------------------
uint16_t sensorRaw[NUM_SENSORS];
uint16_t sensorMin[NUM_SENSORS];
uint16_t sensorMax[NUM_SENSORS];
uint16_t sensorNorm[NUM_SENSORS];
bool     sensorBin[NUM_SENSORS];

uint8_t sensorBitMask[NUM_SENSORS];
volatile uint8_t *sensorInReg[NUM_SENSORS];

float lastError = 0.0;
float integral  = 0.0;

// Locked outer-edge memory for sharp acute V-turns
int8_t cornerMemory = 0;               // -1 = Left edge seen, +1 = Right edge seen, 0 = none
unsigned long cornerMemoryTime = 0;

// Clean-centered timer (resets cornerMemory on staggered dashed bars!)
bool isCleanCentered = false;
unsigned long centeredStartMs = 0;

// Dashed-line gap tracking
bool inGap = false;
unsigned long gapStartMs = 0;

// Start timestamp (ignores Start Box during first 4s)
unsigned long runStartMs = 0;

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

// TB6612FNG active short-brake (stops wheels crisply without coasting)
void brakeMotors(uint16_t durationMs) {
  digitalWrite(AIN1, HIGH);
  digitalWrite(AIN2, HIGH);
  analogWrite(PWMA, 255);
  digitalWrite(BIN1, HIGH);
  digitalWrite(BIN2, HIGH);
  analogWrite(PWMB, 255);
  if (durationMs > 0) {
    delay(durationMs);
  }
}

// -------------------- SENSOR FUNCTIONS --------------------
uint16_t readSingleSample(uint8_t idx) {
  uint8_t pin = sensorPins[idx];
  uint8_t bit = sensorBitMask[idx];
  volatile uint8_t *inReg = sensorInReg[idx];

  pinMode(pin, OUTPUT);
  digitalWrite(pin, LOW);
  delayMicroseconds(35);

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

uint16_t readSensorOversampled(uint8_t idx) {
  uint16_t total = 0;
  for (uint8_t s = 0; s < OVERSAMPLE; s++) {
    total += readSingleSample(idx);
  }
  return total;
}

void readRawSensors() {
  for (uint8_t i = 0; i < NUM_SENSORS; i++) {
    uint8_t targetIdx = INVERT_SENSOR_ORDER ? (NUM_SENSORS - 1 - i) : i;
    sensorRaw[targetIdx] = readSensorOversampled(i);
  }
}

void updateNormalizedSensors(uint8_t &activeCount) {
  readRawSensors();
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
    sensorBin[i]  = (val > LINE_TH);
    if (sensorBin[i]) {
      activeCount++;
    }
  }
}

// Sweep the robot side-to-side over both 3 cm black line and white surface for 5s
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

    if (millis() - lastBlink >= 80) {
      lastBlink = millis();
      ledState = !ledState;
      digitalWrite(STATUS_LED, ledState);
    }
  }

  // Printed-track-friendly safeguard
  for (uint8_t i = 0; i < NUM_SENSORS; i++) {
    if (sensorMax[i] <= sensorMin[i] + 12) {
      if (sensorMin[i] > 400) sensorMin[i] = 40;
      sensorMax[i] = sensorMin[i] + 100;
    }
  }

  // Solid LED for 1.5s = Ready, place robot centered on the Start line
  digitalWrite(STATUS_LED, HIGH);
  delay(1500);
  digitalWrite(STATUS_LED, LOW);
}

// -------------------- COMMITTED TURN, U-TURN & STOP --------------------
void resetTrackingState() {
  lastError = 0.0;
  integral = 0.0;
  cornerMemory = 0;
  isCleanCentered = false;
  inGap = false;
}

// dir: -1 = Left pivot, +1 = Right pivot
// leaveOldLine: true when turning off a continuing straight line (Oval/Diode exit or U-turn)
void executeTurn(int8_t dir, bool leaveOldLine) {
  int leftSpd  = (dir < 0) ? -TURN_SPEED : TURN_SPEED;
  int rightSpd = (dir < 0) ? TURN_SPEED  : -TURN_SPEED;

  brakeMotors(20);
  setMotors(leftSpd, rightSpd);

  unsigned long tStart = millis();
  uint8_t activeCount = 0;

  // Phase 1: Ensure center sensors completely leave the old line before re-locking
  uint16_t minKick = leaveOldLine ? TURN_MIN_KICK_MS : 60;
  while (millis() - tStart < TURN_TIMEOUT_MS) {
    updateNormalizedSensors(activeCount);
    unsigned long elapsed = millis() - tStart;
    if (elapsed >= minKick && !sensorBin[4] && !sensorBin[5]) {
      break;
    }
  }

  // Phase 2: Keep pivoting until the center sensors lock onto the target branch
  while (millis() - tStart < TURN_TIMEOUT_MS) {
    updateNormalizedSensors(activeCount);
    if (sensorBin[4] || sensorBin[5]) {
      break;
    }
  }

  // Phase 3: Active short-brake to stop rotation dead-center on the new line
  brakeMotors(BRAKE_MS);
  resetTrackingState();
}

// Dead-End Recovery (for Zig-Zag vertical stems, Oval whiskers, Diagonal box stub):
// Backs straight up onto the dead-end tip, then performs a clean 180-deg U-turn.
void handleDeadEndRecovery() {
  brakeMotors(25);
  setMotors(-REV_SPEED, -REV_SPEED);

  unsigned long tRev = millis();
  uint8_t activeCount = 0;
  bool foundStub = false;

  while (millis() - tRev < DEAD_END_REV_MS) {
    updateNormalizedSensors(activeCount);
    if (activeCount > 0) {
      foundStub = true;
      break;
    }
  }

  // Step back slightly more so wheels sit solidly on the stub before U-turn
  if (foundStub) {
    delay(35);
  }
  executeTurn(PRIORITY_DIR, foundStub);
}

// Non-locking All-Black Stop:
// Stops ONLY while ALL sensors stay continuously black (Finish Box or lifted in air).
// Automatically resumes immediately (NO recalibration!) when placed back on a checkpoint!
void waitWhileAllBlack() {
  brakeMotors(60);
  setMotors(0, 0);
  digitalWrite(STATUS_LED, HIGH);

  uint8_t activeCount = 10;
  while (activeCount >= 8) {
    updateNormalizedSensors(activeCount);
    delay(15);
  }

  // Placed back on track / checkpoint -> brief settle then auto-resume!
  delay(250);
  digitalWrite(STATUS_LED, LOW);
  resetTrackingState();
}

// Handles all-black events: '+' Cross (Top Loops / Flower X / Diode Cathode),
// T-Junction (Diode Base / Oval Entry), or Finish Box / Lifted in Air
void handleAllBlackJunction() {
  setMotors(BASE_SPEED, BASE_SPEED);
  unsigned long tStart = millis();
  uint8_t activeCount = 0;
  bool exitedAllBlack = false;

  while (millis() - tStart < ALL_BLACK_STOP_MS) {
    updateNormalizedSensors(activeCount);
    if (activeCount < 9) {
      exitedAllBlack = true;
      break;
    }
  }

  if (!exitedAllBlack && (millis() - runStartMs > START_IGNORE_MS)) {
    waitWhileAllBlack();
    return;
  }

  // Step forward briefly to clearly inspect what lies past the bar
  unsigned long stepEnd = millis() + CROSS_VERIFY_MS;
  while (millis() < stepEnd) {
    updateNormalizedSensors(activeCount);
  }

  if (activeCount == 0) {
    // T-Junction (e.g. Diode flat base or Oval top entry): take PRIORITY_DIR!
    executeTurn(PRIORITY_DIR, false);
  } else {
    // '+' Cross (Top Figure-8 / Teardrop loops, Flower X-center, Diode cathode):
    // Keep driving straight across!
    resetTrackingState();
  }
}

// Handles a wide 90-deg / T-branch on side `dir` (-1 = Left, +1 = Right)
void handleWideBranch(int8_t dir) {
  setMotors(BASE_SPEED, BASE_SPEED);
  unsigned long tStep = millis();
  uint8_t activeCount = 0;
  bool sawOppositeToo = false;

  // Step ~2.5 cm to clear 3 cm bar & check outer 3 sensors on opposite side
  // (protects curved '+' crosses on Top Figure-8 & Teardrop loops!)
  while (millis() - tStep < JUNCTION_STEP_MS) {
    updateNormalizedSensors(activeCount);
    if (dir < 0) {
      if (sensorBin[7] || sensorBin[8] || sensorBin[9]) {
        sawOppositeToo = true;
      }
    } else {
      if (sensorBin[0] || sensorBin[1] || sensorBin[2]) {
        sawOppositeToo = true;
      }
    }
    if (activeCount == 0) {
      break;  // Cleared corner vertex early -> turn immediately!
    }
  }

  if (sawOppositeToo) {
    handleAllBlackJunction();
    return;
  }

  bool straightStillThere = (sensorBin[4] || sensorBin[5]);

  // If this is our Priority side (e.g. Left on Left-Hand Rule):
  // ALWAYS turn (handles 90-deg Left, Acute Left, Oval Exit Left-T, Diode Left-T)!
  if (dir == PRIORITY_DIR) {
    executeTurn(dir, straightStillThere);
    return;
  }

  // Non-priority side (e.g. Right on Left-Hand Rule):
  // Turn ONLY if there is NO continuing straight line!
  if (!straightStillThere) {
    executeTurn(dir, false);
    return;
  }

  // If still on a fat acute V-wedge, step up to ACUTE_CLEAR_MS more to see if tip ends
  unsigned long tExtra = millis();
  while (millis() - tExtra < ACUTE_CLEAR_MS) {
    updateNormalizedSensors(activeCount);
    if (activeCount == 0 || (!sensorBin[4] && !sensorBin[5])) {
      executeTurn(dir, false);
      return;
    }
  }

  // Straight path genuinely continues (non-priority T) -> keep going straight
  cornerMemory = dir;
  cornerMemoryTime = millis();
}

// -------------------- SETUP & MAIN LOOP --------------------
void setup() {
  pinMode(STATUS_LED, OUTPUT);
  digitalWrite(STATUS_LED, LOW);

  pinMode(AIN1, OUTPUT);
  pinMode(AIN2, OUTPUT);
  pinMode(PWMA, OUTPUT);
  pinMode(BIN1, OUTPUT);
  pinMode(BIN2, OUTPUT);
  pinMode(PWMB, OUTPUT);
  setMotors(0, 0);

  for (uint8_t i = 0; i < NUM_SENSORS; i++) {
    sensorBitMask[i] = digitalPinToBitMask(sensorPins[i]);
    uint8_t port = digitalPinToPort(sensorPins[i]);
    sensorInReg[i] = portInputRegister(port);
  }

  pinMode(LED_ON_PIN, OUTPUT);
  digitalWrite(LED_ON_PIN, HIGH);
  delay(20);

  calibrateSensors();
  runStartMs = millis();
}

void loop() {
  unsigned long loopStart = micros();

  uint8_t activeCount = 0;
  updateNormalizedSensors(activeCount);

  bool farLeft  = sensorBin[0] || sensorBin[1];
  bool farRight = sensorBin[8] || sensorBin[9];
  bool center   = sensorBin[4] || sensorBin[5];

  uint8_t leftHalfCount  = sensorBin[0] + sensorBin[1] + sensorBin[2] + sensorBin[3] + sensorBin[4];
  uint8_t rightHalfCount = sensorBin[5] + sensorBin[6] + sensorBin[7] + sensorBin[8] + sensorBin[9];

  // Clear expired acute-corner memory
  if (cornerMemory != 0 && (millis() - cornerMemoryTime > CORNER_MEMORY_MS)) {
    cornerMemory = 0;
  }

  // ---- 1. ALL-BLACK: '+' Cross, T-Junction, Flower X-Center, or Finish Box ----
  if (activeCount >= 9 || (farLeft && farRight && center)) {
    handleAllBlackJunction();
    return;
  }

  // ---- 2. WIDE LEFT BRANCH (Requires center black so staggered offset dashes don't false-trigger!) ----
  if (farLeft && center && leftHalfCount >= 4 && !farRight) {
    handleWideBranch(-1);
    return;
  }

  // ---- 3. WIDE RIGHT BRANCH (Requires center black so staggered offset dashes don't false-trigger!) ----
  if (farRight && center && rightHalfCount >= 4 && !farLeft) {
    handleWideBranch(1);
    return;
  }

  // ---- 4. ALL WHITE (Acute V-Turn Vertex OR Staggered Dashed Gap OR Dead-End Stub) ----
  if (activeCount == 0) {
    isCleanCentered = false;

    // Fresh outer-edge memory -> Acute V-turn vertex -> pivot immediately!
    if (cornerMemory != 0) {
      executeTurn(cornerMemory, false);
      return;
    }

    // No outer edge seen -> Drive straight across Staggered Dashed-Line gap!
    if (!inGap) {
      inGap = true;
      gapStartMs = millis();
      integral = 0.0;
    }

    if (millis() - gapStartMs < GAP_STRAIGHT_MS) {
      setMotors(GAP_SPEED, GAP_SPEED);
    } else {
      // Still all-white after GAP_STRAIGHT_MS -> Dead-End Stub! Reverse & U-turn!
      handleDeadEndRecovery();
    }
    return;
  }

  inGap = false;

  // ---- 5. CLEAN-CENTERED RESET (CRITICAL FOR STAGGERED OFFSET DASHED LINE!) ----
  // Once centered on a staggered dash bar for >= 55 ms, clear cornerMemory so the
  // next white gap glides dead-straight instead of falsely spinning!
  if (center && !farLeft && !farRight && activeCount <= 4) {
    if (!isCleanCentered) {
      isCleanCentered = true;
      centeredStartMs = millis();
    } else if (millis() - centeredStartMs >= CENTER_CLEAR_MS) {
      cornerMemory = 0;
    }
  } else {
    isCleanCentered = false;
  }

  // ---- 6. LOCK OUTER EDGE FOR SHARP ACUTE (35-60 deg) V-TURNS ----
  bool memoryFreshLock = (cornerMemory != 0 && (millis() - cornerMemoryTime < CORNER_LOCK_MS));
  if (!memoryFreshLock) {
    if (farLeft && !farRight) {
      cornerMemory = -1;
      cornerMemoryTime = millis();
    } else if (farRight && !farLeft) {
      cornerMemory = 1;
      cornerMemoryTime = millis();
    }
  }

  // ---- 7. Y-SPLIT HANDLER (4-Petal Flower, Flared Oval, Reverse Diode) ----
  // When center is white while BOTH left and right sides see black,
  // mask out the non-priority half so PID hugs the priority leg cleanly!
  bool leftHasLine  = sensorBin[0] || sensorBin[1] || sensorBin[2] || sensorBin[3];
  bool rightHasLine = sensorBin[6] || sensorBin[7] || sensorBin[8] || sensorBin[9];
  bool isYSplit     = (!center && leftHasLine && rightHasLine);

  unsigned long weightedSum = 0;
  unsigned long sum = 0;
  uint8_t startIdx = (isYSplit && PRIORITY_DIR > 0) ? 5 : 0;
  uint8_t endIdx   = (isYSplit && PRIORITY_DIR < 0) ? 5 : NUM_SENSORS;

  for (uint8_t i = startIdx; i < endIdx; i++) {
    weightedSum += (unsigned long)sensorNorm[i] * (i * 1000UL);
    sum += (unsigned long)sensorNorm[i];
  }

  if (sum == 0) {
    setMotors(BASE_SPEED, BASE_SPEED);
    return;
  }

  int position = (int)(weightedSum / sum);
  float error = (float)(position - 4500);

  // ---- 8. STANDARD PID CONTROL ----
  integral = constrain(integral + error, -10000.0f, 10000.0f);
  float derivative = error - lastError;
  lastError = error;

  float correction = (Kp * error) + (Ki * integral) + (Kd * derivative);

  int leftSpeed  = constrain((int)(BASE_SPEED + correction), MIN_SPEED, MAX_SPEED);
  int rightSpeed = constrain((int)(BASE_SPEED - correction), MIN_SPEED, MAX_SPEED);

  setMotors(leftSpeed, rightSpeed);

  // Maintain fixed loop timing (~333 Hz)
  while (micros() - loopStart < LOOP_PERIOD_US) {
    // wait
  }
}
