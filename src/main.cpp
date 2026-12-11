#include <Arduino.h>

const int NUM_SENSORS = 6;

const int trigPins[NUM_SENSORS] = {
    PB13, PB14, PB15, PB1, PB2, PB12
};

const int echoPins[NUM_SENSORS] = {
    PB5, PB4, PB10, PA8, PA9, PA7
};

void setup() {
    Serial.begin(115200);

    for (int i = 0; i < NUM_SENSORS; i++) {
        pinMode(trigPins[i], OUTPUT);
        pinMode(echoPins[i], INPUT);
        digitalWrite(trigPins[i], LOW);
    }

    Serial.println("SIX SENSOR HARDWARE TEST");
}

void loop() {
    for (int i = 0; i < NUM_SENSORS; i++) {

        digitalWrite(trigPins[i], LOW);
        delayMicroseconds(2);

        digitalWrite(trigPins[i], HIGH);
        delayMicroseconds(10);
        digitalWrite(trigPins[i], LOW);

        unsigned long duration =
            pulseIn(echoPins[i], HIGH, 30000);

        Serial.print("Sensor ");
        Serial.print(i + 1);
        Serial.print(": ");

        if (duration == 0) {
            Serial.println("NO ECHO");
        } else {
            float distance = duration * 0.0343 / 2.0;

            Serial.print(distance);
            Serial.println(" cm");
        }

        delay(100);
    }

    Serial.println("----------------------");
    delay(500);
}
