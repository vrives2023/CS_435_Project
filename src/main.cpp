
#include <Arduino.h>
#include <Wire.h>

// ==========================================
// SIX ULTRASONIC SENSORS
// ==========================================

const int SENSOR_COUNT = 6;

const PinName trigPins[SENSOR_COUNT] = {
  PB_13, PB_14, PB_15, PB_1, PB_2, PB_12
};

const PinName echoPins[SENSOR_COUNT] = {
  PB_5, PB_4, PB_10, PA_8, PA_9, PA_7
};

long distances[SENSOR_COUNT] = {0};

const unsigned long SENSOR_INTERVAL = 60;

int currentSensor = 0;
unsigned long lastSensorRead = 0;
unsigned long lastPrint = 0;

// ==========================================
// HAPTIC DRIVER CONFIGURATION
// ==========================================

const uint8_t MUX_ADDR = 0x70;
const uint8_t DRV_ADDR = 0x5A;

const uint8_t LEFT_CHANNEL = 0;
const uint8_t RIGHT_CHANNEL = 1;

// Start with the tested amplitude as the limit
const uint8_t MAX_AMPLITUDE = 0x40;

bool driverReady[2] = {false, false};
bool hardwareFault = false;

// ==========================================
// ACTUATOR STATE
// ==========================================

struct Actuator {
  bool vibrating;
  unsigned long lastChange;
  uint8_t amplitude;
  unsigned long pulseDuration;
  unsigned long pauseDuration;
};

Actuator actuators[2] = {
  {false, 0, 0, 0, 0},
  {false, 0, 0, 0, 0}
};

// ==========================================
// I2C COMMUNICATION
// ==========================================

uint8_t checkDevice(uint8_t address) {
  Wire.beginTransmission(address);
  return Wire.endTransmission();
}

bool selectChannel(uint8_t channel) {
  Wire.beginTransmission(MUX_ADDR);
  Wire.write(1 << channel);
  return Wire.endTransmission() == 0;
}

bool writeHaptic(uint8_t reg, uint8_t value) {
  Wire.beginTransmission(DRV_ADDR);
  Wire.write(reg);
  Wire.write(value);

  return Wire.endTransmission() == 0;
}

// ==========================================
// TAC HAMMER CONFIGURATION
// Preserved from working hardware test
// ==========================================

bool configureActuator() {
  if (!writeHaptic(0x01, 0x00)) {
    return false;
  }

  delay(5);

  return writeHaptic(0x02, 0x00) &&
         writeHaptic(0x1A, 0x80) &&
         writeHaptic(0x1D, 0x01) &&
         writeHaptic(0x17, 0x20) &&
         writeHaptic(0x20, 107) &&
         writeHaptic(0x01, 0x05);
}

bool stopActuator(uint8_t channel) {
  if (!selectChannel(channel)) {
    return false;
  }

  bool zero = writeHaptic(0x02, 0x00);
  bool standby = writeHaptic(0x01, 0x40);

  return zero && standby;
}

bool startActuator(uint8_t channel, uint8_t amplitude) {
  if (!selectChannel(channel)) {
    return false;
  }

  amplitude = constrain(amplitude, 0, MAX_AMPLITUDE);

  return writeHaptic(0x02, 0x00) &&
         writeHaptic(0x01, 0x05) &&
         writeHaptic(0x02, amplitude);
}

void emergencyStop() {
  hardwareFault = true;

  stopActuator(LEFT_CHANNEL);
  stopActuator(RIGHT_CHANNEL);

  Serial.println("HARDWARE FAULT - DISCONNECT ACTUATOR POWER");
}

bool initializeActuator(uint8_t channel) {
  if (!selectChannel(channel)) {
    return false;
  }

  if (checkDevice(DRV_ADDR) != 0) {
    return false;
  }

  if (!configureActuator()) {
    return false;
  }

  return stopActuator(channel);
}

// ==========================================
// ULTRASONIC DISTANCE MEASUREMENT
// ==========================================

long measureDistance(PinName trig, PinName echo) {
  digitalWrite(trig, LOW);
  delayMicroseconds(2);

  digitalWrite(trig, HIGH);
  delayMicroseconds(10);
  digitalWrite(trig, LOW);

  unsigned long duration = pulseIn(
    echo, HIGH, 20000
  );

  if (duration == 0) {
    return 0;
  }

  return duration * 0.0343 / 2.0;
}

// Read one sensor at a time to reduce interference
void updateSensors() {
  unsigned long now = millis();

  if (now - lastSensorRead < SENSOR_INTERVAL) {
    return;
  }

  lastSensorRead = now;

  distances[currentSensor] = measureDistance(
    trigPins[currentSensor],
    echoPins[currentSensor]
  );

  currentSensor++;

  if (currentSensor >= SENSOR_COUNT) {
    currentSensor = 0;
  }
}

// ==========================================
// FIND CLOSEST VALID OBSTACLE
// ==========================================

long closestDistance(int first, int last) {
  long closest = 0;

  for (int i = first; i <= last; i++) {
    long distance = distances[i];

    if (distance > 0 &&
        (closest == 0 || distance < closest)) {
      closest = distance;
    }
  }

  return closest;
}

// ==========================================
// DISTANCE-BASED VIBRATION PATTERNS
// Adapted from Instructables
// ==========================================

void mapPulse(long distance, Actuator &motor) {
  if (distance <= 0 || distance >= 90) {
    motor.amplitude = 0;
    motor.pulseDuration = 0;
    motor.pauseDuration = 0;
  }

  else if (distance < 30) {
    // Close obstacle: strong, rapid pulses
    motor.amplitude = 0x40;
    motor.pulseDuration = 150;
    motor.pauseDuration = 80;
  }

  else if (distance < 60) {
    // Medium distance: moderate pulses
    motor.amplitude = 0x30;
    motor.pulseDuration = 120;
    motor.pauseDuration = 250;
  }

  else {
    // Far obstacle: weaker, slower pulses
    motor.amplitude = 0x20;
    motor.pulseDuration = 100;
    motor.pauseDuration = 500;
  }
}

// ==========================================
// INDEPENDENT ACTUATOR CONTROL
// ==========================================

void updateActuator(uint8_t channel, long distance) {
  if (hardwareFault || !driverReady[channel]) {
    return;
  }

  Actuator &motor = actuators[channel];
  unsigned long now = millis();

  uint8_t previousAmplitude = motor.amplitude;

  mapPulse(distance, motor);

  // No obstacle: turn actuator off
  if (motor.amplitude == 0) {
    if (motor.vibrating) {
      if (!stopActuator(channel)) {
        emergencyStop();
        return;
      }
    }

    motor.vibrating = false;
    motor.lastChange = now;
    return;
  }

  // Start immediately when an obstacle appears
  if (previousAmplitude == 0) {
    if (!startActuator(channel, motor.amplitude)) {
      emergencyStop();
      return;
    }

    motor.vibrating = true;
    motor.lastChange = now;
    return;
  }

  // Update amplitude if obstacle distance changes
  if (motor.vibrating &&
      previousAmplitude != motor.amplitude) {
    if (!selectChannel(channel) ||
        !writeHaptic(0x02, motor.amplitude)) {
      emergencyStop();
      return;
    }
  }

  // End current vibration pulse
  if (motor.vibrating) {
    if (now - motor.lastChange >= motor.pulseDuration) {
      if (!stopActuator(channel)) {
        emergencyStop();
        return;
      }

      motor.vibrating = false;
      motor.lastChange = now;
    }
  }

  // Start next vibration pulse
  else {
    if (now - motor.lastChange >= motor.pauseDuration) {
      if (!startActuator(channel, motor.amplitude)) {
        emergencyStop();
        return;
      }

      motor.vibrating = true;
      motor.lastChange = now;
    }
  }
}

// ==========================================
// SERIAL MONITOR
// ==========================================

void printDistances(long left, long center, long right) {
  if (millis() - lastPrint < 500) {
    return;
  }

  lastPrint = millis();

  for (int i = 0; i < SENSOR_COUNT; i++) {
    Serial.print("S");
    Serial.print(i + 1);
    Serial.print(": ");

    if (distances[i] == 0) {
      Serial.print("No echo");
    } else {
      Serial.print(distances[i]);
      Serial.print(" cm");
    }

    Serial.print(" | ");
  }

  Serial.println();

  Serial.print("LEFT: ");
  Serial.print(left);

  Serial.print(" | CENTER: ");
  Serial.print(center);

  Serial.print(" | RIGHT: ");
  Serial.println(right);

  Serial.print("Left amplitude: ");
  Serial.print(actuators[0].amplitude);

  Serial.print(" | Right amplitude: ");
  Serial.println(actuators[1].amplitude);

  Serial.println("--------------------------------");
}

// ==========================================
// SETUP
// ==========================================

void setup() {
  Serial.begin(115200);

  Wire.setSDA(PB9);
  Wire.setSCL(PB8);
  Wire.begin();
  Wire.setClock(100000);

  for (int i = 0; i < SENSOR_COUNT; i++) {
    pinMode(trigPins[i], OUTPUT);
    pinMode(echoPins[i], INPUT);

    digitalWrite(trigPins[i], LOW);
  }

  delay(1000);

  Serial.println("SIX SENSOR NAVIGATION SYSTEM");

  driverReady[0] = initializeActuator(LEFT_CHANNEL);
  driverReady[1] = initializeActuator(RIGHT_CHANNEL);

  Serial.print("Left actuator: ");
  Serial.println(driverReady[0] ? "READY" : "FAILED");

  Serial.print("Right actuator: ");
  Serial.println(driverReady[1] ? "READY" : "FAILED");

  if (!driverReady[0] || !driverReady[1]) {
    emergencyStop();
  }
}

// ==========================================
// MAIN LOOP
// ==========================================

void loop() {
  if (hardwareFault) {
    delay(100);
    return;
  }

  updateSensors();

  // Determine closest obstacle in each direction
  long left = closestDistance(0, 1);
  long center = closestDistance(2, 3);
  long right = closestDistance(4, 5);

  // Center obstacles activate both actuators
  long leftTarget = left;
  long rightTarget = right;

  if (center > 0) {
    if (leftTarget == 0 || center < leftTarget) {
      leftTarget = center;
    }

    if (rightTarget == 0 || center < rightTarget) {
      rightTarget = center;
    }
  }

  updateActuator(LEFT_CHANNEL, leftTarget);
  updateActuator(RIGHT_CHANNEL, rightTarget);

  printDistances(left, center, right);
}
