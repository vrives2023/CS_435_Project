#include <Arduino.h>
#include <Wire.h>

// ==================================================
// SENSOR CONFIGURATION
// ==================================================

const int NUMSENSORS = 6;

const int trigPins[NUMSENSORS] = {
    PA11, PB12, PB2, PB1, PB15, PB14
};

const int echoPins[NUMSENSORS] = {
    PA6, PA7, PA9, PA8, PB10, PB4
};

volatile uint32_t startTime[NUMSENSORS] = {0};
volatile uint32_t pulseDurations[NUMSENSORS] = {0};
volatile bool pulseComplete[NUMSENSORS] = {false};
volatile bool echoStarted[NUMSENSORS] = {false};

float distances[NUMSENSORS] = {0};

HardwareTimer *timer = new HardwareTimer(TIM2);

// ==================================================
// SENSOR INTERRUPTS
// ==================================================

void echoHigh(int sensorIndex);

void isr0() { echoHigh(0); }
void isr1() { echoHigh(1); }
void isr2() { echoHigh(2); }
void isr3() { echoHigh(3); }
void isr4() { echoHigh(4); }
void isr5() { echoHigh(5); }

void (*isrTable[NUMSENSORS])() = {
    isr0, isr1, isr2, isr3, isr4, isr5
};

// ==================================================
// ACTUATOR CONFIGURATION
// ==================================================

const uint8_t MUX_ADDR = 0x70;
const uint8_t DRV_ADDR = 0x5A;

const uint8_t LEFT = 0;
const uint8_t RIGHT = 1;

// Keep disabled until hardware settings are verified.
const bool ENABLE_ACTUATORS = false;

const uint8_t MAX_OUTPUT = 15;

bool leftReady = false;
bool rightReady = false;
bool hardwareFault = false;

uint8_t lastLeftOutput = 0;
uint8_t lastRightOutput = 0;
// ==================================================
// ACTUATOR SAFETY CONFIGURATION
// ==================================================

// Periodically resend actuator commands.
const unsigned long COMMAND_REFRESH_MS = 50;

// Maximum permitted continuous ON time.
const unsigned long MAX_CONTINUOUS_ON_MS = 200;

// Mandatory cooldown after exceeding ON time.
const unsigned long COOLDOWN_MS = 200;

// Maximum age of a valid sensor measurement.
const unsigned long SENSOR_TIMEOUT_MS = 500;

// Track actuator command timing.
unsigned long lastLeftCommand = 0;
unsigned long lastRightCommand = 0;

// Track continuous vibration time.
unsigned long leftOnSince = 0;
unsigned long rightOnSince = 0;

// Track forced cooldown periods.
unsigned long leftCooldownStart = 0;
unsigned long rightCooldownStart = 0;

bool leftCoolingDown = false;
bool rightCoolingDown = false;

// Track the freshness of sensor readings.
unsigned long lastSensorReading[NUMSENSORS] = {0};

// ==================================================
// I2C COMMUNICATION
// ==================================================

bool selectChannel(uint8_t channel) {
    Wire.beginTransmission(MUX_ADDR);
    Wire.write((uint8_t)(1 << channel));
    return Wire.endTransmission() == 0;
}

bool writeRegister(uint8_t channel,
                   uint8_t reg,
                   uint8_t value) {

    if (!selectChannel(channel)) {
        return false;
    }

    Wire.beginTransmission(DRV_ADDR);
    Wire.write(reg);
    Wire.write(value);

    return Wire.endTransmission() == 0;
}

bool checkDriver(uint8_t channel) {

    if (!selectChannel(channel)) {
        return false;
    }

    Wire.beginTransmission(DRV_ADDR);

    return Wire.endTransmission() == 0;
}

// ==================================================
// ACTUATOR INITIALIZATION
// ==================================================

bool initializeDriver(uint8_t channel) {

    if (!writeRegister(channel, 0x01, 0x00)) {
        return false;
    }

    delay(2);

    return
        writeRegister(channel, 0x02, 0x00) &&
        writeRegister(channel, 0x1A, 0x80) &&
        writeRegister(channel, 0x17, 0x20) &&
        writeRegister(channel, 0x1D, 0x09) &&
        writeRegister(channel, 0x20, 107) &&
        writeRegister(channel, 0x01, 0x05);
}

void stopActuators() {

    writeRegister(LEFT, 0x02, 0);
    writeRegister(RIGHT, 0x02, 0);

    writeRegister(LEFT, 0x01, 0x40);
    writeRegister(RIGHT, 0x01, 0x40);

    lastLeftOutput = 0;
    lastRightOutput = 0;
}

// ==================================================
// SENSOR INTERRUPT HANDLER
// ==================================================

void echoHigh(int sensorIndex) {

    uint32_t now = timer->getCount();

    if (digitalRead(echoPins[sensorIndex]) == HIGH) {

        startTime[sensorIndex] = now;
        echoStarted[sensorIndex] = true;

    } else if (echoStarted[sensorIndex]) {

        pulseDurations[sensorIndex] =
            now - startTime[sensorIndex];

        pulseComplete[sensorIndex] = true;
        echoStarted[sensorIndex] = false;
    }
}

// ==================================================
// SEQUENTIAL SENSOR MEASUREMENT
// ==================================================

int currentSensor = 0;

unsigned long lastSensorTime = 0;

const unsigned long SENSOR_INTERVAL = 60;

void updateSensors() {

    if (millis() - lastSensorTime < SENSOR_INTERVAL) {
        return;
    }

    lastSensorTime = millis();

    // Collect the previous sensor's measurement.
    int previousSensor =
        (currentSensor + NUMSENSORS - 1) % NUMSENSORS;

    uint32_t duration = 0;

    noInterrupts();

    if (pulseComplete[previousSensor]) {
        duration = pulseDurations[previousSensor];
    }

    pulseComplete[previousSensor] = false;
    echoStarted[previousSensor] = false;

    // Clear stale measurements before triggering.
    pulseComplete[currentSensor] = false;
    echoStarted[currentSensor] = false;

    interrupts();

    if (duration > 0 && duration <= 38000) {

    distances[previousSensor] =
        (duration * 0.0343f) / 2.0f;

    lastSensorReading[previousSensor] = millis();

} else {

    distances[previousSensor] = 0;
    lastSensorReading[previousSensor] = 0;
}

    // Trigger only one ultrasonic sensor at a time.
    digitalWrite(trigPins[currentSensor], LOW);
    delayMicroseconds(2);

    digitalWrite(trigPins[currentSensor], HIGH);
    delayMicroseconds(10);

    digitalWrite(trigPins[currentSensor], LOW);

    currentSensor =
        (currentSensor + 1) % NUMSENSORS;
}

// ==================================================
// DISTANCE PROCESSING
// ==================================================

float closestDistance(float first, float second) {

    if (first <= 0) return second;
    if (second <= 0) return first;

    return min(first, second);
}

float getFreshDistance(int sensorIndex) {

    if (distances[sensorIndex] <= 0) {
        return 0;
    }

    if (millis() - lastSensorReading[sensorIndex]
        >= SENSOR_TIMEOUT_MS) {
        return 0;
    }

    return distances[sensorIndex];
}

float getLeftDistance() {
    return closestDistance(
        getFreshDistance(0),
        getFreshDistance(1)
    );
}

float getCenterDistance() {
    return closestDistance(
        getFreshDistance(2),
        getFreshDistance(3)
    );
}

float getRightDistance() {
    return closestDistance(
        getFreshDistance(4),
        getFreshDistance(5)
    );
}

// ==================================================
// VIBRATION PATTERNS
// ==================================================

uint8_t calculateOutput(float distance) {

    if (distance <= 0 || distance >= 90) {
        return 0;
    }

    uint8_t intensity;
    unsigned long interval;

    if (distance < 30) {

        intensity = MAX_OUTPUT;
        interval = 150;

    } else if (distance < 60) {

        intensity = 8;
        interval = 350;

    } else {

        intensity = 3;
        interval = 700;
    }

    // Alternate between vibration and silence.
    if (millis() % interval < interval / 2) {
        return intensity;
    }

    return 0;
}

// ==================================================
// ACTUATOR CONTROL
// ==================================================

bool applySafeOutput(
    uint8_t channel,
    uint8_t requestedOutput,
    uint8_t &lastOutput,
    unsigned long &lastCommand,
    unsigned long &onSince,
    unsigned long &cooldownStart,
    bool &coolingDown
) {
    unsigned long now = millis();

    // Enforce maximum continuous vibration time.
    if (lastOutput > 0 &&
        now - onSince >= MAX_CONTINUOUS_ON_MS) {

        coolingDown = true;
        cooldownStart = now;
    }

    // Enforce mandatory cooldown.
    if (coolingDown) {

        if (now - cooldownStart < COOLDOWN_MS) {
            requestedOutput = 0;
        } else {
            coolingDown = false;
        }
    }

    // Send changed commands and periodically refresh output.
    if (requestedOutput != lastOutput ||
        now - lastCommand >= COMMAND_REFRESH_MS) {

        if (!writeRegister(channel, 0x02, requestedOutput)) {
            return false;
        }

        if (requestedOutput > 0 && lastOutput == 0) {
            onSince = now;
        }

        if (requestedOutput == 0) {
            onSince = 0;
        }

        lastOutput = requestedOutput;
        lastCommand = now;
    }

    return true;
}

void updateActuators() {

    if (!ENABLE_ACTUATORS || hardwareFault) {
        return;
    }

    float centerDistance = getCenterDistance();

    float leftDistance = closestDistance(
        getLeftDistance(), centerDistance
    );

    float rightDistance = closestDistance(
        getRightDistance(), centerDistance
    );

    uint8_t leftOutput = calculateOutput(leftDistance);
    uint8_t rightOutput = calculateOutput(rightDistance);

    bool leftOK = applySafeOutput(
        LEFT,
        leftOutput,
        lastLeftOutput,
        lastLeftCommand,
        leftOnSince,
        leftCooldownStart,
        leftCoolingDown
    );

    if (!leftOK) {
        hardwareFault = true;
        stopActuators();
        Serial.println("LEFT ACTUATOR FAULT");
        Serial.println("TURN OFF ACTUATOR POWER");
        return;
    }

    bool rightOK = applySafeOutput(
        RIGHT,
        rightOutput,
        lastRightOutput,
        lastRightCommand,
        rightOnSince,
        rightCooldownStart,
        rightCoolingDown
    );

    if (!rightOK) {
        hardwareFault = true;
        stopActuators();
        Serial.println("RIGHT ACTUATOR FAULT");
        Serial.println("TURN OFF ACTUATOR POWER");
    }
}

// ==================================================
// SERIAL MONITOR
// ==================================================

void printDistance(float distance) {

    if (distance <= 0) {
        Serial.print("No echo");
    } else {
        Serial.print(distance, 1);
        Serial.print(" cm");
    }
}

void printStatus() {

    static unsigned long lastPrint = 0;

    if (millis() - lastPrint < 500) {
        return;
    }

    lastPrint = millis();

    Serial.println("--------------------------");

    for (int i = 0; i < NUMSENSORS; i++) {

        Serial.print("Sensor ");
        Serial.print(i);
        Serial.print(": ");

        printDistance(distances[i]);

        Serial.println();
    }

    float leftDistance = closestDistance(
        getLeftDistance(), getCenterDistance()
    );

    float rightDistance = closestDistance(
        getRightDistance(), getCenterDistance()
    );

    Serial.print("Left requested output: ");
    Serial.println(calculateOutput(leftDistance));

    Serial.print("Right requested output: ");
    Serial.println(calculateOutput(rightDistance));

    Serial.print("Physical actuators: ");

    if (hardwareFault) {
        Serial.println("FAULT");
    } else if (ENABLE_ACTUATORS) {
        Serial.println("ENABLED");
    } else {
        Serial.println("DISABLED - TEST MODE");
    }
}

// ==================================================
// SETUP
// ==================================================

void setup() {

    Serial.begin(115200);

    delay(1000);

    Serial.println("SIX SENSOR NAVIGATION SYSTEM");

    // Configure TIM2 for 1 microsecond ticks.
    timer->setPrescaleFactor(
        timer->getTimerClkFreq() / 1000000
    );

    timer->setOverflow(0xFFFFFFFF);
    timer->resume();

    // Initialize ultrasonic sensors.
    for (int i = 0; i < NUMSENSORS; i++) {

        pinMode(trigPins[i], OUTPUT);
        digitalWrite(trigPins[i], LOW);

        pinMode(echoPins[i], INPUT);

        attachInterrupt(
            digitalPinToInterrupt(echoPins[i]),
            isrTable[i],
            CHANGE
        );
    }

    // Initialize I2C.
    Wire.setSDA(PB9);
    Wire.setSCL(PB8);
    Wire.begin();
    Wire.setClock(100000);

    // Check both actuator drivers.
    leftReady = checkDriver(LEFT);
    rightReady = checkDriver(RIGHT);

    Serial.print("Left driver: ");
    Serial.println(leftReady ? "DETECTED" : "FAILED");

    Serial.print("Right driver: ");
    Serial.println(rightReady ? "DETECTED" : "FAILED");

    // Attempt to stop both drivers, even if one fails.
    bool leftZero = writeRegister(LEFT, 0x02, 0);
    bool rightZero = writeRegister(RIGHT, 0x02, 0);

    bool leftStandby = writeRegister(LEFT, 0x01, 0x40);
    bool rightStandby = writeRegister(RIGHT, 0x01, 0x40);

    if (!leftReady || !rightReady ||
        !leftZero || !rightZero ||
        !leftStandby || !rightStandby) {

        hardwareFault = true;

        Serial.println("ACTUATOR STARTUP FAULT");
        Serial.println("TURN OFF ACTUATOR POWER");
        Serial.println("Sensor testing will continue");

    } else {

        Serial.println("Both drivers commanded into standby");

        if (ENABLE_ACTUATORS) {

            bool leftOK = initializeDriver(LEFT);
            bool rightOK = initializeDriver(RIGHT);

            if (!leftOK || !rightOK) {

                hardwareFault = true;
                stopActuators();

                Serial.println("ACTUATOR INITIALIZATION FAULT");
                Serial.println("TURN OFF ACTUATOR POWER");

            } else {

                Serial.println("Both actuators initialized");
            }
        }
    }

    Serial.println("SYSTEM STARTED");
}

// ==================================================
// MAIN LOOP
// ==================================================

void loop() {

    updateSensors();
    updateActuators();
    printStatus();
}