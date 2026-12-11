// Recovered from arduino_motor_code_final_2.ino, 2025-04-14.
// Independent Arduino; L298N dual DC motor driver.
const uint8_t motor1pin1 = 6, motor1pin2 = 7;
const uint8_t motor2pin1 = 8, motor2pin2 = 9;
const uint8_t enablePinA = 10, enablePinB = 11;
const uint8_t analogPin = A0;

void setup() {
  pinMode(enablePinA, OUTPUT);
  pinMode(enablePinB, OUTPUT);
  analogWrite(enablePinA, 0);
  analogWrite(enablePinB, 0);
  pinMode(motor1pin1, OUTPUT);
  pinMode(motor1pin2, OUTPUT);
  pinMode(motor2pin1, OUTPUT);
  pinMode(motor2pin2, OUTPUT);
  Serial.begin(9600);
}

void loop() {
  int potValue = analogRead(analogPin);
  int speed = map(potValue, 0, 1023, 0, 255);
  int rpm = map(speed, 0, 255, 0, 110); // Estimate, not tachometer feedback.
  if (speed == 0) {
    analogWrite(enablePinA, 0);
    analogWrite(enablePinB, 0);
    digitalWrite(motor1pin1, LOW);
    digitalWrite(motor1pin2, LOW);
    digitalWrite(motor2pin1, LOW);
    digitalWrite(motor2pin2, LOW);
  } else {
    digitalWrite(motor1pin1, HIGH);
    digitalWrite(motor1pin2, LOW);
    digitalWrite(motor2pin1, HIGH);
    digitalWrite(motor2pin2, LOW);
    analogWrite(enablePinA, speed);
    analogWrite(enablePinB, speed);
  }
  Serial.print("Pot Value: ");
  Serial.print(potValue);
  Serial.print(" | Speed: ");
  Serial.print(speed);
  Serial.print(" | Estimated RPM: ");
  Serial.println(rpm);
  delay(100);
}
