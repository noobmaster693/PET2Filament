/*
 * Based on heater-with-display.ino, recovered 2025-04-14.
 * Original heater project: Copyright 2020 Victor Chew
 * https://github.com/victor-chew/filament-joiner
 * Licensed under Apache-2.0; see licenses/filament-joiner-Apache-2.0.txt.
 * Modified for PET2Filament: recovered wiring and calibration, display
 * migration, explicit thermistor conversion and latched fault handling.
 */
#include <Arduino.h>
#include <Wire.h>
#include <OneBitDisplay.h>
#include <TimerOne.h>
#include <ClickEncoder.h>
#include <PID_v1.h>
#include <math.h>

constexpr uint8_t MOSFET_GATE_PIN = 6;
constexpr uint8_t THERMISTOR_PIN = A1;
constexpr uint8_t KY040_CLK = 10;
constexpr uint8_t KY040_DT = 9;
constexpr uint8_t KY040_SW = 8;
constexpr uint8_t KY040_STEPS_PER_NOTCH = 2;

// Recovered calibration. Do not substitute generic thermistor parameters.
constexpr double NTC_BETA_K = 3950.0;
constexpr double NTC_R_REF = 10000.0;
constexpr double NTC_R_NOM = 100000.0;
constexpr double NTC_T_NOM_C = 25.0;
constexpr double ADC_FULL_SCALE = 1023.0;
constexpr int SMOOTHING_FACTOR = 5;
constexpr double KP = 24.27, KI = 1.50, KD = 97.83;
constexpr int TEMP_LIMIT_C = 300; // Original absolute software cutoff.

bool heaterOn = false, pOnM = false;
bool fault = false, displayOK = false, haveTemp = false;
double pwmOut = 0, curTemp = 0, setTemp = 0, smoothedTemp = 0;
PID pid(&curTemp, &pwmOut, &setTemp, KP, KI, KD, P_ON_E, DIRECT);
ClickEncoder encoder(KY040_CLK, KY040_DT, KY040_SW, KY040_STEPS_PER_NOTCH);
OBDISP oled = {};

// Same divider, beta equation and exponential smoothing as recovered
// NTC_Thermistor/SmoothThermistor 2.x. Check raw readings before smoothing.
bool readTemperature() {
  const int adc = analogRead(THERMISTOR_PIN);
  if (adc <= 1 || adc >= 1022) return false;
  const double resistance = NTC_R_REF / (ADC_FULL_SCALE / adc - 1.0);
  const double rawC = 1.0 / (1.0 / (NTC_T_NOM_C + 273.15)
                    + log(resistance / NTC_R_NOM) / NTC_BETA_K) - 273.15;
  if (!isfinite(rawC) || rawC < -40.0 || rawC >= TEMP_LIMIT_C) return false;
  smoothedTemp = smoothedTemp == 0 ? rawC :
      (smoothedTemp * (SMOOTHING_FACTOR - 1) + rawC) / SMOOTHING_FACTOR;
  curTemp = (int)smoothedTemp; // Preserve original PID input quantization.
  haveTemp = true;
  return true;
}

void stopHeating() {
  analogWrite(MOSFET_GATE_PIN, 0);
  pid.SetMode(MANUAL);
  pwmOut = 0;
  heaterOn = false;
  pOnM = false;
  pid.SetTunings(KP, KI, KD, P_ON_E);
}

void latchFault() {
  stopHeating();
  fault = true;
  haveTemp = false;
  digitalWrite(LED_BUILTIN, LOW);
  Serial.println(F("Heater fault: reset only after inspecting hardware."));
}

void refreshDisplay() {
  if (!displayOK) return;
  obdFill(&oled, 0, 1);
  char msg[24];
  if (haveTemp) snprintf(msg, sizeof(msg), "Hotend: %dc", (int)curTemp);
  else snprintf(msg, sizeof(msg), "Hotend: --");
  obdWriteString(&oled, 0, 0, 1, msg, FONT_NORMAL, OBD_BLACK, 1);
  snprintf(msg, sizeof(msg), "Target: %dc", (int)setTemp);
  obdWriteString(&oled, 0, 0, 3, msg, FONT_NORMAL, OBD_BLACK, 1);
  snprintf(msg, sizeof(msg), "%s", fault ? "FAULT - reset" :
      (heaterOn ? "Heating..." : "- Heater off -"));
  obdWriteString(&oled, 0, 0, 6, msg, FONT_NORMAL, OBD_BLACK, 1);
}

void encoderISR() { encoder.service(); }

void setup() {
  digitalWrite(MOSFET_GATE_PIN, LOW);
  pinMode(MOSFET_GATE_PIN, OUTPUT);
  analogWrite(MOSFET_GATE_PIN, 0);
  pinMode(THERMISTOR_PIN, INPUT);
  pinMode(LED_BUILTIN, OUTPUT);
  digitalWrite(LED_BUILTIN, LOW);
  Serial.begin(115200);
  pid.SetMode(MANUAL);
  encoder.setAccelerationEnabled(true);
  Timer1.initialize(1000);
  Timer1.attachInterrupt(encoderISR);
  Wire.begin();
#if defined(WIRE_HAS_TIMEOUT)
  Wire.setWireTimeout(25000, true);
#endif
  displayOK = obdI2CInit(&oled, OLED_128x64, -1, 0, 0, 1,
                         -1, -1, -1, 400000L) != OLED_NOT_FOUND;
  if (!displayOK) latchFault();
  refreshDisplay();
}

void loop() {
  const double oldTemp = curTemp, oldSet = setTemp;
  const bool oldOn = heaterOn, oldFault = fault, oldHaveTemp = haveTemp;
  if (!fault && !readTemperature()) latchFault();

  const int change = encoder.getValue();
  const auto button = encoder.getButton();
  if (!fault) {
    // Preserve original reversed encoder direction and 5 C steps.
    setTemp = constrain((long)setTemp - (long)change * 5L, 0L, (long)TEMP_LIMIT_C);
    if (button == ClickEncoder::Clicked) {
      if (heaterOn) {
        stopHeating();
        setTemp = 0;
      } else {
        heaterOn = true;
      }
    }

    if (heaterOn && setTemp > 0) {
      pid.SetMode(AUTOMATIC);
      if (!pOnM && fabs(curTemp - setTemp) <= max(curTemp, setTemp) * 0.2) {
        pOnM = true;
        pid.SetTunings(KP, KI, KD, P_ON_M);
        Serial.println(F("P_ON_M activated."));
      }
      pid.Compute();
      analogWrite(MOSFET_GATE_PIN, (int)constrain(pwmOut, 0.0, 255.0));
    } else {
      pid.SetMode(MANUAL);
      pwmOut = 0;
      analogWrite(MOSFET_GATE_PIN, 0);
    }
    digitalWrite(LED_BUILTIN, heaterOn && setTemp > 0 &&
                 fabs(curTemp - setTemp) / setTemp <= 0.01);
  } else {
    analogWrite(MOSFET_GATE_PIN, 0);
  }

  if (curTemp != oldTemp || setTemp != oldSet || heaterOn != oldOn ||
      fault != oldFault || haveTemp != oldHaveTemp) refreshDisplay();
  delay(200);
}
