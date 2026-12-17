// ============================================================
// Digital IR Sensor Array TCRT-10RC - Sensor Test Code
// Board: Arduino Nano (ATmega328P)
// Note: This board charges LOW -> HIGH via phototransistor
//       when LED ON (D2) = HIGH:
//         Fast rise (low value)  = White surface
//         Slow rise (high value) = Black surface
// ============================================================

const uint8_t NUM_SENSORS = 10;

// Sensor 1 -> 10 pin mapping (Sensor 7 = D11, Sensor 8 = D12)
const uint8_t sensorPins[NUM_SENSORS] = {
  A0,  // Sensor 1
  A1,  // Sensor 2
  A2,  // Sensor 3
  A3,  // Sensor 4
  A4,  // Sensor 5
  A5,  // Sensor 6
  11,  // Sensor 7  (moved from A6)
  12,  // Sensor 8  (moved from A7)
  9,   // Sensor 9
  10   // Sensor 10
};

const uint8_t LED_ON_PIN = 2;        // Sensor LED ON pin -> D2
const uint16_t MAX_COUNT = 4000;     // Max poll count (timeout)
const uint16_t THRESHOLD = 80;       // Visual preview threshold (> = Black '#')

uint16_t sensorValues[NUM_SENSORS];

// Fast high-resolution rise-time read (0 -> 1)
uint16_t readSingleSensor(uint8_t pin) {
  uint8_t bit = digitalPinToBitMask(pin);
  uint8_t port = digitalPinToPort(pin);
  volatile uint8_t *inReg = portInputRegister(port);

  // 1. Discharge capacitor to LOW (0V) for 50 microseconds
  pinMode(pin, OUTPUT);
  digitalWrite(pin, LOW);
  delayMicroseconds(50);

  // 2. Switch pin to INPUT (high-impedance, pull-up OFF)
  pinMode(pin, INPUT);

  // 3. Count fast loop ticks until pin rises to HIGH
  uint16_t count = 0;
  while ((*inReg & bit) == 0) {
    count++;
    if (count >= MAX_COUNT) {
      break;
    }
  }
  return count;
}

void readSensors() {
  for (uint8_t i = 0; i < NUM_SENSORS; i++) {
    sensorValues[i] = readSingleSensor(sensorPins[i]);
  }
}

void setup() {
  Serial.begin(115200);

  // Turn IR LEDs ON
  pinMode(LED_ON_PIN, OUTPUT);
  digitalWrite(LED_ON_PIN, HIGH);
  delay(20);

  Serial.println(F("=== TCRT-10RC Sensor Test (Rise-Time Mode) ==="));
  Serial.println(F("Low = White | High = Black"));
  Serial.println(F("S1\tS2\tS3\tS4\tS5\tS6\tS7\tS8\tS9\tS10\t| Line"));
}

void loop() {
  readSensors();

  for (uint8_t i = 0; i < NUM_SENSORS; i++) {
    Serial.print(sensorValues[i]);
    Serial.print('\t');
  }

  Serial.print(F("| "));
  for (uint8_t i = 0; i < NUM_SENSORS; i++) {
    Serial.print(sensorValues[i] > THRESHOLD ? '#' : '.');
    Serial.print(' ');
  }
  Serial.println();

  delay(150);
}
