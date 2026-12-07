#include <Arduino.h>
#include <Wire.h>

// =============================================
// HAPTIC NAVIGATION DEVICE
// CS 435 Project
// =============================================

// ---------------- PIN CONFIGURATION ----------------

// We are using 6 ultrasonic sensors to detect
// obstacles in three different directions.
const int NUM_SENSORS = 6;

// Sensors 0 and 1 = Left
// Sensors 2 and 3 = Center
// Sensors 4 and 5 = Right
const int trigPins[NUM_SENSORS] = {
  PB13, PB14, PB15, PB1, PB2, PB12
};

const int echoPins[NUM_SENSORS] = {
  PB5, PB4, PB10, PA8, PA9, PA7
};

// Potentiometer controls vibration intensity.
const int analogPin = A1;

// Each LED represents a different intensity level.
const int ledPins[4] = {5, 6, 7, 8};
const bool ENABLE_LEDS = false;

// ---------------- I2C ADDRESSES ----------------

// Both haptic drivers have the same address.
// We use a multiplexer to communicate with them separately.
const uint8_t DRV = 0x5A;
const uint8_t MUX_ADDR = 0x70;

// Channel 0 = Left haptic driver
// Channel 1 = Right haptic driver
bool driverConnected[2] = {false, false};

// ---------------- SENSOR VARIABLES ----------------

// Stores the distance measured by each sensor.
long sensorDistances[NUM_SENSORS] = {0};

// Stores the closest obstacle in each direction.
long leftDistance = 0;
long centerDistance = 0;
long rightDistance = 0;

// We only want to warn the user about obstacles
// that are within 90 cm.
const int DETECTION_RANGE = 90;

// These variables help us read one sensor at a time
// without using a long delay between measurements.
int currentSensor = 0;
unsigned long lastSensorTime = 0;
const unsigned long SENSOR_INTERVAL = 60;

bool scanComplete = false;

// ---------------- HAPTIC VARIABLES ----------------

// These values represent the requested vibration
// intensity on a scale from 0 to 1.
float leftIntensity = 0.0;
float rightIntensity = 0.0;

bool leftHaptic = false;
bool rightHaptic = false;

// ---------------- POTENTIOMETER ----------------

int potVal = 0;
int sensitivityLevel = 0;
float mappedVal = 0.0;

// ---------------- SERIAL TIMING ----------------

// We do not need to print every time the loop runs.
// Printing too often can slow down the program.
unsigned long lastPrintTime = 0;
const unsigned long PRINT_INTERVAL = 500;

// ---------------- I2C COMMUNICATION ----------------

// Select the multiplexer channel that connects
// to the haptic driver we want to communicate with.
bool selectMuxPort(uint8_t port) {

  if (port > 7) return false;

  Wire.beginTransmission(MUX_ADDR);
  Wire.write((uint8_t)(1 << port));

  uint8_t status = Wire.endTransmission();

  if (status != 0) {
    Serial.print("MUX channel ");
    Serial.print(port);
    Serial.print(" failed. Status: ");
    Serial.println(status);
    return false;
  }

  return true;
}

// Check if the haptic driver is actually responding.
bool checkHapticDriver(uint8_t channel) {

  if (!selectMuxPort(channel)) return false;

  Wire.beginTransmission(DRV);
  uint8_t status = Wire.endTransmission();

  Serial.print("Driver channel ");
  Serial.print(channel);
  Serial.print(" I2C status: ");
  Serial.println(status);

  return status == 0;
}


// ---------------- HAPTIC DRIVER CONTROL ----------------

// DRV2605L register addresses.
const uint8_t MODE_REGISTER = 0x01;
const uint8_t RTP_REGISTER = 0x02;

// Write a value to a specific haptic driver register.
// The multiplexer lets us select either actuator.
bool writeDriverRegister(uint8_t channel,
                         uint8_t reg,
                         uint8_t value) {

  if (channel > 1 || !selectMuxPort(channel)) {
    return false;
  }

  Wire.beginTransmission(DRV);
  Wire.write(reg);
  Wire.write(value);

  return Wire.endTransmission() == 0;
}

// Put the selected driver into standby mode.
// This prevents the actuator from being driven.
bool stopHapticDriver(uint8_t channel) {

  return writeDriverRegister(
    channel, MODE_REGISTER, 0x40
  );
}

// Keep both actuators disabled until we verify
// their electrical specifications and driver settings.
extern float leftOutput;
extern float rightOutput;


bool initializeHapticDriver(uint8_t channel) {

  if (!checkHapticDriver(channel)) {
    return false;
  }

  // Wake up the driver and clear the output.
  if (!writeDriverRegister(channel, 0x01, 0x00))
    return false;

  delay(2);

  return
    writeDriverRegister(channel, 0x02, 0x00) &&
    writeDriverRegister(channel, 0x1A, 0x80) &&
    writeDriverRegister(channel, 0x17, 0x20) &&
    writeDriverRegister(channel, 0x1D, 0x09) &&
    writeDriverRegister(channel, 0x20, 107) &&
    writeDriverRegister(channel, 0x01, 0x05);
}

// Start with physical output locked for safety.
// Enable only after electrical bench verification.
const bool ENABLE_ACTUATORS = false;




void updatePhysicalHaptics() {

  static unsigned long lastRetry[2] = {0, 0};
  static int lastValue[2] = {-1, -1};

  const uint8_t MAX_OUTPUT = 15;

  float outputs[2] = {leftOutput, rightOutput};

  for (uint8_t channel = 0; channel < 2; channel++) {

    // Retry communication if a driver was disconnected.
    if (!driverConnected[channel]) {

      if (millis() - lastRetry[channel] >= 5000) {

        lastRetry[channel] = millis();

        driverConnected[channel] =
          initializeHapticDriver(channel);

        lastValue[channel] = -1;

        Serial.print("Driver reconnect channel ");
        Serial.print(channel);
        Serial.println(driverConnected[channel]
          ? " successful" : " failed");
      }

      continue;
    }

    uint8_t value = ENABLE_ACTUATORS
      ? (uint8_t)(constrain(outputs[channel],
                            0.0f, 1.0f) * MAX_OUTPUT)
      : 0;

    // Only transmit when the output changes.
    if (value == lastValue[channel]) continue;

    if (writeDriverRegister(channel,
                            RTP_REGISTER, value)) {

      lastValue[channel] = value;

    } else {

      Serial.print("Driver communication lost: ");
      Serial.println(channel);

      stopHapticDriver(channel);

      driverConnected[channel] = false;
      lastValue[channel] = -1;
      lastRetry[channel] = millis();
    }
  }
}


// ---------------- DISTANCE MEASUREMENT ----------------

// This function sends out an ultrasonic pulse
// and measures how long it takes to return.
long measureDistance(int trig, int echo) {

  // Start with a clean LOW signal.
  digitalWrite(trig, LOW);
  delayMicroseconds(2);

  // Send a 10 microsecond trigger pulse.
  digitalWrite(trig, HIGH);
  delayMicroseconds(10);
  digitalWrite(trig, LOW);

  // Measure how long the echo pin stays HIGH.
  // Stop waiting after 20 milliseconds.
  unsigned long duration = pulseIn(echo, HIGH, 20000);

  // No echo was received before the timeout.
  if (duration == 0) {
    return 0;
  }

  // Convert the travel time into centimeters.
  // Divide by 2 because the sound travels to
  // the obstacle and then back to the sensor.
  return duration * 0.0343 / 2.0;
}

// Read one sensor at a time so the ultrasonic
// signals are less likely to interfere with each other.
void updateSensors() {

  unsigned long currentTime = millis();

  if (currentTime - lastSensorTime < SENSOR_INTERVAL) {
    return;
  }

  lastSensorTime = currentTime;

  sensorDistances[currentSensor] = measureDistance(
    trigPins[currentSensor],
    echoPins[currentSensor]
  );

  // Move on to the next sensor.
  currentSensor++;

  // Once all 6 sensors have been read,
  // start over from the first sensor.
  if (currentSensor >= NUM_SENSORS) {
    currentSensor = 0;
    scanComplete = true;
  }
}

// Compare two sensors facing the same direction.
// We want to prioritize the closest valid obstacle.
long getClosestDistance(long distance1, long distance2) {

  // A reading of 0 means no echo was received.
  if (distance1 <= 0) {
    return distance2;
  }

  if (distance2 <= 0) {
    return distance1;
  }

  return min(distance1, distance2);
}

// Group our 6 sensors into 3 detection zones.
void updateDirections() {

  leftDistance = getClosestDistance(
    sensorDistances[0], sensorDistances[1]
  );

  centerDistance = getClosestDistance(
    sensorDistances[2], sensorDistances[3]
  );

  rightDistance = getClosestDistance(
    sensorDistances[4], sensorDistances[5]
  );
}

// ---------------- SENSITIVITY CONTROL ----------------

// Read the potentiometer and determine how strong
// the user wants the vibration to feel.
void updateSensitivity() {

  potVal = analogRead(analogPin);

  if (potVal < 5) {
    sensitivityLevel = 0;
    mappedVal = 0.0;
  }
  else if (potVal < 344) {
    sensitivityLevel = 1;
    mappedVal = 0.25;
  }
  else if (potVal < 684) {
    sensitivityLevel = 2;
    mappedVal = 1.0;
  }
  else {
    sensitivityLevel = 3;
    mappedVal = 1.75;
  }

  // Only turn on the LED that matches
  // the current sensitivity level.
  for (int i = 0; ENABLE_LEDS && i < 4; i++) {
    digitalWrite(
      ledPins[i],
      i == sensitivityLevel ? HIGH : LOW
    );
  }
}

// ---------------- HAPTIC FEEDBACK ----------------

// Calculate how strong the vibration should be
// based on how close the obstacle is.
float calculateIntensity(long distance) {

  // No valid echo or obstacle outside our range.
  if (distance <= 0 || distance >= DETECTION_RANGE) {
    return 0.0;
  }

  float intensity;

  // Close obstacles need stronger feedback.
  if (distance < 30) {
    intensity = 1.0;
  }
  else if (distance < 60) {
    intensity = 0.5;
  }
  else {
    intensity = 0.1;
  }

  // Adjust the intensity using the potentiometer.
  intensity *= mappedVal;

  // Keep the requested intensity between 0 and 1.
  return constrain(intensity, 0.0f, 1.0f);
}

// Decide which actuator should vibrate
// and how strong the vibration should be.
void updateHapticFeedback() {

  float left = calculateIntensity(leftDistance);
  float center = calculateIntensity(centerDistance);
  float right = calculateIntensity(rightDistance);

  // Left obstacle = left actuator.
  // Right obstacle = right actuator.
  // Center obstacle = both actuators.
  //
  // Use the stronger intensity if multiple
  // obstacles are detected at the same time.
  leftIntensity = max(left, center);
  rightIntensity = max(right, center);

  leftHaptic = leftIntensity > 0;
  rightHaptic = rightIntensity > 0;

  // These are calculated vibration requests only.
  // Physical actuator output will be added after
  // we verify the driver settings and voltage limits.
}

// ---------------- TEST MODE ----------------

// Set this to false when we connect the real sensors.
const bool TEST_MODE = false;

// Simulated distances for testing different obstacles.
const long testDistances[][6] = {
  {120, 120, 120, 120, 120, 120},
  {20, 25, 120, 120, 120, 120},
  {120, 120, 45, 50, 120, 120},
  {120, 120, 120, 120, 75, 80},
  {20, 25, 40, 45, 15, 20}
};

const char* testNames[] = {
  "No nearby obstacles",
  "Left obstacle",
  "Center obstacle",
  "Right obstacle",
  "Multiple obstacles"
};

int testScenario = 0;
unsigned long lastTestTime = 0;
const unsigned long TEST_INTERVAL = 5000;

// Change the simulated obstacle every 5 seconds.
void updateTestSensors() {

  if (millis() - lastTestTime >= TEST_INTERVAL) {
    lastTestTime = millis();
    testScenario = (testScenario + 1) % 5;
  }

  for (int i = 0; i < NUM_SENSORS; i++) {
    sensorDistances[i] = testDistances[testScenario][i];
  }

  scanComplete = true;
}

// ---------------- VIBRATION PATTERNS ----------------

float leftOutput = 0.0;
float rightOutput = 0.0;

// Calculate the time between vibration pulses.
// Closer obstacles produce faster pulses.
unsigned long getPulseInterval(long distance) {

  if (distance <= 0 || distance >= DETECTION_RANGE) {
    return 0;
  }

  if (distance < 30) {
    return 150;
  }

  if (distance < 60) {
    return 350;
  }

  return 700;
}

// Determine if the actuator should currently be
// vibrating or waiting for the next pulse.
float calculatePulse(long distance, float intensity) {

  unsigned long interval = getPulseInterval(distance);

  if (interval == 0 || intensity <= 0) {
    return 0.0;
  }

  // Vibrate during the first half of each cycle.
  if (millis() % interval < interval / 2) {
    return intensity;
  }

  return 0.0;
}

// Calculate independent vibration patterns
// for the left and right actuators.
void updateVibrationPatterns() {

  long leftClosest = getClosestDistance(
    leftDistance, centerDistance
  );

  long rightClosest = getClosestDistance(
    rightDistance, centerDistance
  );

  leftOutput = calculatePulse(
    leftClosest, leftIntensity
  );

  rightOutput = calculatePulse(
    rightClosest, rightIntensity
  );

  // These values are ready to be sent to the drivers.
  // Physical output remains disabled until hardware
  // specifications and safe drive limits are verified.
}


// ---------------- SERIAL MONITOR ----------------

// Display our results so we can test each part
// of the device and find any wiring problems.
void printResults() {

  unsigned long currentTime = millis();

  if (currentTime - lastPrintTime < PRINT_INTERVAL) {
    return;
  }

  lastPrintTime = currentTime;

  Serial.println("----------------------------");

  for (int i = 0; i < NUM_SENSORS; i++) {

    Serial.print("Sensor ");
    Serial.print(i + 1);

    if (i < 2) {
      Serial.print(" (Left): ");
    }
    else if (i < 4) {
      Serial.print(" (Center): ");
    }
    else {
      Serial.print(" (Right): ");
    }

    if (sensorDistances[i] == 0) {
      Serial.println("No echo");
    }
    else {
      Serial.print(sensorDistances[i]);
      Serial.println(" cm");
    }
  }

  Serial.println("--- Directional Detection ---");

  Serial.print("Left: ");
  Serial.println(leftDistance);

  Serial.print("Center: ");
  Serial.println(centerDistance);

  Serial.print("Right: ");
  Serial.println(rightDistance);

  Serial.println("--- Requested Haptic Feedback ---");

  Serial.print("Left actuator: ");
  Serial.println(leftHaptic ? "ON" : "OFF");

  Serial.print("Left intensity: ");
  Serial.println(leftIntensity, 2);

  Serial.print("Right actuator: ");
  Serial.println(rightHaptic ? "ON" : "OFF");

  Serial.print("Right intensity: ");
  Serial.println(rightIntensity, 2);

  Serial.print("Potentiometer: ");
  Serial.println(potVal);
  Serial.print("Sensitivity: ");
  Serial.println(mappedVal);

  if (TEST_MODE) {
    Serial.print("Test scenario: ");
    Serial.println(testNames[testScenario]);
  }

  Serial.print("Left driver: ");
  Serial.println(driverConnected[0] ? "Ready" : "Not detected");

  Serial.print("Right driver: ");
  Serial.println(driverConnected[1] ? "Ready" : "Not detected");

  Serial.print("Physical output: ");
  Serial.println(ENABLE_ACTUATORS ? "Enabled" : "Locked");

  Serial.print("Left pulse output: ");
  Serial.println(leftOutput, 2);

  Serial.print("Right pulse output: ");
  Serial.println(rightOutput, 2);

  
}

// ---------------- SETUP ----------------



void scanI2C() {

  Serial.println("Scanning I2C bus...");

  int devices = 0;

  for (int address = 8; address < 120; address++) {

    Wire.beginTransmission(address);
    uint8_t status = Wire.endTransmission();

    if (status == 0) {
      Serial.print("Device found at 0x");
      Serial.println(address, HEX);
      devices++;
    }
  }

  if (devices == 0) {
    Serial.println("No I2C devices detected");
  }

  Serial.println("I2C scan complete");
}

void setup() {

  // Start serial and I2C communication.
  Serial.begin(115200);
  Wire.setSDA(PB9);
  Wire.setSCL(PB8);
  Wire.begin();
  Wire.setClock(100000);
  delay(1000);
  scanI2C();

  // Use a 10-bit ADC reading from 0 to 1023.
  analogReadResolution(10);

  // Set up all 6 ultrasonic sensors.
  for (int i = 0; i < NUM_SENSORS; i++) {
    pinMode(trigPins[i], OUTPUT);
    pinMode(echoPins[i], INPUT);
    digitalWrite(trigPins[i], LOW);
  }

  // Set up the 4 sensitivity LEDs.
  for (int i = 0; ENABLE_LEDS && i < 4; i++) {
    pinMode(ledPins[i], OUTPUT);
    digitalWrite(ledPins[i], LOW);
  }

  // Check if both haptic drivers are connected.
  // We are only checking communication for now.
  for (int i = 0; i < 2; i++) {

    driverConnected[i] = initializeHapticDriver(i);

    Serial.print("Haptic driver ");
    Serial.print(i);

    Serial.println(
      driverConnected[i] ? " connected" : " not detected"
    );
  }

  // Disconnect all multiplexer channels
  // after checking the drivers.
  Wire.beginTransmission(MUX_ADDR);
  Wire.write((uint8_t)0);
  Wire.endTransmission();

  Serial.println("Navigation device started");
}

// ---------------- MAIN LOOP ----------------

void loop() {

  // Read the user's sensitivity setting.
  updateSensitivity();

  // Read the next ultrasonic sensor when it is time.
  if (TEST_MODE) {

    // Use simulated readings and medium sensitivity.
    mappedVal = 1.0;
    updateTestSensors();

  } else {

    // Read the actual ultrasonic sensors.
    updateSensors();
  }

  // Wait until we have completed our first full scan.
  if (!scanComplete) {
    return;
  }

  // Find the closest obstacle in each direction.
  updateDirections();

  // Calculate the requested vibration feedback.
  updateHapticFeedback();

  // Calculate the vibration pulse for each actuator.
  updateVibrationPatterns();

  // Handle physical haptic output.
  updatePhysicalHaptics();

  // Display the results for testing.
  printResults();
}
