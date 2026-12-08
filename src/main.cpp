#include <Arduino.h>
#include <Wire.h>

// Left ultrasonic sensor pins
const PinName trig1 = PB_13;
const PinName echo1 = PB_5;

const PinName trig2 = PB_14;
const PinName echo2 = PB_4;

// Measure distance in centimeters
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


const uint8_t MUX_ADDR = 0x70;
const uint8_t DRV_ADDR = 0x5A;

// Check if an I2C device responds
uint8_t checkDevice(uint8_t address) {
  Wire.beginTransmission(address);
  return Wire.endTransmission();
}

// Select a multiplexer channel
bool selectChannel(uint8_t channel) {
  Wire.beginTransmission(MUX_ADDR);
  Wire.write(1 << channel);

  uint8_t status = Wire.endTransmission();

  if (status != 0) {
    Serial.print("MUX error: ");
    Serial.println(status);
    return false;
  }

  return true;
}

// Test communication with both haptic drivers
void testHapticDrivers() {
  Serial.println("--- HAPTIC TEST ---");

  uint8_t status = checkDevice(MUX_ADDR);

  Serial.print("Multiplexer: ");
  Serial.println(status == 0 ? "CONNECTED" : "FAILED");

  if (status != 0) {
    Serial.print("I2C status: ");
    Serial.println(status);
    return;
  }

  for (uint8_t channel = 0; channel < 2; channel++) {
    Serial.print(channel == 0 ? "Left driver: " : "Right driver: ");

    if (!selectChannel(channel)) {
      continue;
    }

    uint8_t result = checkDevice(DRV_ADDR);

    Serial.println(result == 0 ? "CONNECTED" : "FAILED");

    if (result != 0) {
      Serial.print("I2C status: ");
      Serial.println(result);
    }
  }

  Wire.beginTransmission(MUX_ADDR);
  Wire.write(0);
  Wire.endTransmission();
}


// Write a command to the selected haptic driver
bool writeHaptic(uint8_t reg, uint8_t value) {
  Wire.beginTransmission(DRV_ADDR);
  Wire.write(reg);
  Wire.write(value);

  uint8_t status = Wire.endTransmission();

  if (status != 0) {
    Serial.print("Driver write failed: ");
    Serial.println(status);
    return false;
  }

  return true;
}

// Stop the actuator and put the driver in standby
bool stopActuator() {
  bool zero = writeHaptic(0x02, 0x00);
  bool standby = writeHaptic(0x01, 0x40);
  return zero && standby;
}

// Configure the driver for the TacHammer LF
bool configureActuator() {
  if (!writeHaptic(0x01, 0x00)) return false;
  delay(5);

  return writeHaptic(0x02, 0x00) &&
         writeHaptic(0x1A, 0x80) &&
         writeHaptic(0x1D, 0x01) &&
         writeHaptic(0x17, 0x20) &&
         writeHaptic(0x20, 107) &&
         writeHaptic(0x01, 0x05);
}

// Test one actuator at a time
bool testActuator(uint8_t channel) {
  Serial.println(channel == 0 ?
    "Testing LEFT actuator" :
    "Testing RIGHT actuator");

  if (!selectChannel(channel) ||
      checkDevice(DRV_ADDR) != 0) {
    Serial.println("Driver unavailable. Skipping.");
    return true;
  }

  if (!configureActuator()) {
    Serial.println("Configuration failed.");
    return stopActuator();
  }

  // Send a short, low-amplitude vibration command
  if (!writeHaptic(0x02, 0x40)) {
    return stopActuator();
  }

  Serial.println("Vibration command ON");
  delay(200);

  if (!stopActuator()) {
    Serial.println("STOP FAILED - DISCONNECT POWER");
    return false;
  }

  Serial.println("Vibration command OFF");
  delay(1000);
  return true;
}

// Test both actuators independently
void testBothActuators() {
  Serial.println("--- PHYSICAL ACTUATOR TEST ---");

  if (!testActuator(0) || !testActuator(1)) {
    Serial.println("Test aborted. Disconnect power.");
    while (true) {
      delay(1000);
    }
  }

  Serial.println("Actuator test commands completed.");
}

void setup() {
  Serial.begin(115200);

  Wire.setSDA(PB9);
  Wire.setSCL(PB8);
  Wire.begin();
  Wire.setClock(100000);

  pinMode(trig1, OUTPUT);
  pinMode(echo1, INPUT);

  pinMode(trig2, OUTPUT);
  pinMode(echo2, INPUT);

  digitalWrite(trig1, LOW);
  digitalWrite(trig2, LOW);

  delay(1000);

  Serial.println("LEFT SENSOR TEST");
}

void loop() {
  if (Serial.available()) {
    char command = Serial.read();

    if (command == 't') {
      testBothActuators();
    }
  }

  static unsigned long lastTest = 0;

  if (millis() - lastTest >= 5000) {
    lastTest = millis();
    testHapticDrivers();
  }

  long distance1 = measureDistance(trig1, echo1);

  delay(60);

  long distance2 = measureDistance(trig2, echo2);

  Serial.print("Left Sensor 1: ");

  if (distance1 == 0) {
    Serial.print("No echo");
  } else {
    Serial.print(distance1);
    Serial.print(" cm");
  }

  Serial.print(" | Left Sensor 2: ");

  if (distance2 == 0) {
    Serial.println("No echo");
  } else {
    Serial.print(distance2);
    Serial.println(" cm");
  }

  delay(500);
}
