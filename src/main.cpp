#include <Arduino.h>
#include <Wire.h>

const uint8_t MUX_ADDR = 0x70;
const uint8_t DRV_ADDR = 0x5A;

const uint8_t LEFT = 0;
const uint8_t RIGHT = 1;
const uint8_t TEST_POWER = 15;

bool selectChannel(uint8_t channel) {
    Wire.beginTransmission(MUX_ADDR);
    Wire.write((uint8_t)(1 << channel));
    return Wire.endTransmission() == 0;
}

bool writeRegister(uint8_t channel,
                   uint8_t reg,
                   uint8_t value) {

    if (!selectChannel(channel))
        return false;

    Wire.beginTransmission(DRV_ADDR);
    Wire.write(reg);
    Wire.write(value);

    return Wire.endTransmission() == 0;
}

bool initializeDriver(uint8_t channel) {

    if (!writeRegister(channel, 0x01, 0x00))
        return false;

    delay(2);

    return
        writeRegister(channel, 0x02, 0x00) &&
        writeRegister(channel, 0x1A, 0x80) &&
        writeRegister(channel, 0x17, 0x20) &&
        writeRegister(channel, 0x1D, 0x09) &&
        writeRegister(channel, 0x20, 107) &&
        writeRegister(channel, 0x01, 0x05);
}

bool stopBoth() {
    bool leftOK = writeRegister(LEFT, 0x02, 0);
    bool rightOK = writeRegister(RIGHT, 0x02, 0);

    return leftOK && rightOK;
}

void fault() {
    stopBoth();

    writeRegister(LEFT, 0x01, 0x40);
    writeRegister(RIGHT, 0x01, 0x40);

    Serial.println("HARDWARE FAULT");
    Serial.println("TURN OFF ACTUATOR POWER");

    while (true) {
        delay(1000);
    }
}

void setup() {
    Serial.begin(115200);

    Wire.setSDA(PB9);
    Wire.setSCL(PB8);
    Wire.begin();
    Wire.setClock(100000);

    delay(1000);

    Serial.println("ACTUATOR ONLY TEST");

    bool leftOK = initializeDriver(LEFT);
    bool rightOK = initializeDriver(RIGHT);

    Serial.print("Left driver: ");
    Serial.println(leftOK ? "READY" : "FAILED");

    Serial.print("Right driver: ");
    Serial.println(rightOK ? "READY" : "FAILED");

    if (!leftOK || !rightOK)
        fault();

    if (!stopBoth())
        fault();

    Serial.println("Type t to start actuator test");
}

void loop() {

    if (!Serial.available())
        return;

    char command = Serial.read();

    if (command != 't')
        return;

    // TEST 1: LEFT ONLY
    Serial.println("TEST 1: LEFT ONLY");

    if (!writeRegister(LEFT, 0x02, TEST_POWER))
        fault();

    delay(1000);

    if (!stopBoth()) fault();
    delay(2000);

    // TEST 2: RIGHT ONLY
    Serial.println("TEST 2: RIGHT ONLY");

    if (!writeRegister(RIGHT, 0x02, TEST_POWER))
        fault();

    delay(1000);

    if (!stopBoth()) fault();
    delay(2000);

    // TEST 3: BOTH ACTUATORS
    Serial.println("TEST 3: BOTH ACTUATORS");

    if (!writeRegister(LEFT, 0x02, TEST_POWER))
        fault();

    if (!writeRegister(RIGHT, 0x02, TEST_POWER))
        fault();

    delay(1000);

    if (!stopBoth()) fault();

    Serial.println("TEST COMPLETE");
    Serial.println("Type t to repeat");
}