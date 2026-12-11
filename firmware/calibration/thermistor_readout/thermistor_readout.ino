// Read-only measurement utility for the final heater Arduino.
// Disconnect heater power before running this sketch.
#include <Arduino.h>
#include <math.h>

void setup() {
  digitalWrite(6, LOW);
  pinMode(6, OUTPUT);
  pinMode(A1, INPUT);
  Serial.begin(115200);
}

void loop() {
  const int adc = analogRead(A1);
  if (adc <= 1 || adc >= 1022) {
    Serial.println(F("Invalid ADC: inspect thermistor wiring"));
  } else {
    const double r = 10000.0 / (1023.0 / adc - 1.0);
    const double c = 1.0 / (1.0 / 298.15 + log(r / 100000.0) / 3950.0) - 273.15;
    Serial.print(F("ADC=")); Serial.print(adc);
    Serial.print(F(", R(ohm)=")); Serial.print(r, 2);
    Serial.print(F(", T(C)=")); Serial.println(c, 2);
  }
  delay(500);
}
