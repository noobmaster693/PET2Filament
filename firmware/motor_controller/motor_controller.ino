// Legacy Arduino fallback (L298N, channel A only).
// Recovered from 2025-04-14; second channel was an error in the original code.
// The ESP32-C3 target uses a single MOSFET instead.
const uint8_t motorIn1 = 6, motorIn2 = 7, enablePin = 10;
const uint8_t analogPin = A0;

void setup() {
  digitalWrite(enablePin, LOW);
  pinMode(enablePin, OUTPUT);
  analogWrite(enablePin, 0);
  pinMode(motorIn1, OUTPUT);
  pinMode(motorIn2, OUTPUT);
  Serial.begin(9600);
}

void loop() {
  int potValue = analogRead(analogPin);
  int speed = map(potValue, 0, 1023, 0, 255);
  int rpm = map(speed, 0, 255, 0, 110); // Estimate, not tachometer feedback.
  if (speed == 0) {
    analogWrite(enablePin, 0);
    digitalWrite(motorIn1, LOW);
    digitalWrite(motorIn2, LOW);
  } else {
    digitalWrite(motorIn1, HIGH);
    digitalWrite(motorIn2, LOW);
    analogWrite(enablePin, speed);
  }
  Serial.print("Pot Value: ");
  Serial.print(potValue);
  Serial.print(" | Speed: ");
  Serial.print(speed);
  Serial.print(" | Estimated RPM: ");
  Serial.println(rpm);
  delay(100);
}
