#include <Arduino.h>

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

void setup() {
  Serial.begin(115200);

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
