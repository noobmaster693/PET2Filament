/*
 * PET2Filament - ESP32-C3 Super Mini, one DC motor, one hotend.
 * Heater control adapted from Victor Chew's filament-joiner (Apache-2.0);
 * see licenses/filament-joiner-Apache-2.0.txt.
 * No TimerOne, ClickEncoder, L298N or second motor in this target.
 */
#include <Arduino.h>
#include <Wire.h>
#include <OneBitDisplay.h>
#include <PID_v1.h>
#include <math.h>

constexpr uint8_t MOTOR_PWM = 3;
constexpr uint8_t HEATER_PWM = 10;
constexpr uint8_t ENC_A = 0, ENC_B = 1, ENC_SW = 4;
constexpr uint8_t SDA_PIN = 5, SCL_PIN = 6;
constexpr uint8_t ADS_ADDR = 0x48; // ADS1115 ADDR connected to ground.
constexpr uint8_t NTC_CHANNEL = 0, SUPPLY_CHANNEL = 1, POT_CHANNEL = 2;
constexpr uint32_t MOTOR_HZ = 500, HEATER_HZ = 1000;
constexpr uint8_t PWM_BITS = 8;
constexpr int ENCODER_EDGES_PER_STEP = 2;
constexpr int MAX_TEMP_C = 300; // Absolute legacy cutoff, not a process target.
constexpr bool HEATER_COMMISSIONED = false; // Verify wiring, sensor and thermal protection first.

// Original thermistor parameters and PID gains; do not replace with defaults.
constexpr double NTC_BETA_K = 3950.0;
constexpr double NTC_R_REF = 10000.0;
constexpr double NTC_R_NOM = 100000.0;
constexpr double NTC_T_NOM_K = 298.15;
constexpr double KP = 24.27, KI = 1.50, KD = 97.83;
constexpr int SMOOTHING_FACTOR = 5;
constexpr uint32_t TEMP_PERIOD_MS = 200, MOTOR_PERIOD_MS = 100;
constexpr uint32_t DISPLAY_PERIOD_MS = 400;
constexpr uint32_t TEMP_STALE_MS = 600;

OBDISP oled = {};
bool motorPwmOK = false, heaterPwmOK = false, displayOK = false;
bool fault = false, haveTemp = false, heaterOn = false, pOnM = false;
bool motorArmed = false;
const char *faultReason = "";
double curTemp = 0, setTemp = 0, pwmOut = 0, smoothTemp = 0;
double rawTemp = 0, supplyV = 0, ntcV = 0, ntcResistance = 0;
uint8_t motorDuty = 0;
uint32_t lastTemp = 0, lastMotor = 0, lastDisplay = 0, lastPrint = 0;
uint32_t lastGoodTemp = 0;
PID pid(&curTemp, &pwmOut, &setTemp, KP, KI, KD, P_ON_E, DIRECT);

// Decode the rotary encoder on both edges, independent of ADC/OLED timing.
portMUX_TYPE encoderMux = portMUX_INITIALIZER_UNLOCKED;
volatile int32_t encoderEdges = 0;
volatile uint8_t encoderPrevious = 0;
void ARDUINO_ISR_ATTR encoderISR() {
  portENTER_CRITICAL_ISR(&encoderMux);
  uint8_t next = (digitalRead(ENC_A) << 1) | digitalRead(ENC_B);
  uint8_t transition = (encoderPrevious << 2) | next;
  switch (transition) {
    case 1: case 7: case 14: case 8: ++encoderEdges; break;
    case 2: case 11: case 13: case 4: --encoderEdges; break;
    default: break;
  }
  encoderPrevious = next;
  portEXIT_CRITICAL_ISR(&encoderMux);
}

int32_t takeEncoderSteps() {
  portENTER_CRITICAL(&encoderMux);
  int32_t steps = encoderEdges / ENCODER_EDGES_PER_STEP;
  encoderEdges -= steps * ENCODER_EDGES_PER_STEP;
  portEXIT_CRITICAL(&encoderMux);
  return steps;
}

// ADS1115 single-ended, +/-4.096 V full-scale, single-shot, 860 SPS.
// Both divider excitation and NTC voltage are measured by the same ADC.
bool adsWrite(uint8_t reg, uint16_t value) {
  Wire.beginTransmission(ADS_ADDR);
  Wire.write(reg);
  Wire.write(uint8_t(value >> 8));
  Wire.write(uint8_t(value));
  return Wire.endTransmission() == 0;
}

bool adsRead(uint8_t reg, uint16_t &value) {
  Wire.beginTransmission(ADS_ADDR);
  Wire.write(reg);
  if (Wire.endTransmission(false) != 0) return false;
  if (Wire.requestFrom(ADS_ADDR, uint8_t(2)) != 2) return false;
  uint8_t hi = Wire.read(), lo = Wire.read();
  value = (uint16_t(hi) << 8) | lo;
  return true;
}

bool adcVoltage(uint8_t channel, double &volts) {
  if (channel > 3) return false;
  const uint16_t config = 0x8000 | (uint16_t(channel + 4) << 12)
                          | 0x0200 | 0x0100 | 0x00E0 | 0x0003;
  if (!adsWrite(1, config)) return false;
  uint32_t start = millis();
  uint16_t result = 0;
  do {
    if (!adsRead(1, result)) return false;
    // Confirm configuration as well as conversion-ready status.
    if ((result & 0x7FFF) != (config & 0x7FFF)) return false;
    if (result & 0x8000) {
      if (!adsRead(0, result)) return false;
      volts = int16_t(result) * 0.000125; // V/count at +/-4.096 V.
      return volts >= -0.003 && volts <= 3.6;
    }
    delay(1); // Bounded wait; no busy-spin or loop-wide delay.
  } while (millis() - start < 15);
  return false;
}

void heaterOff() {
  if (heaterPwmOK) ledcWrite(HEATER_PWM, 0);
  else digitalWrite(HEATER_PWM, LOW);
  pid.SetMode(MANUAL);
  pwmOut = 0;
  heaterOn = false;
  pOnM = false;
  pid.SetTunings(KP, KI, KD, P_ON_E);
}

void motorOff() {
  if (motorPwmOK) ledcWrite(MOTOR_PWM, 0);
  else digitalWrite(MOTOR_PWM, LOW);
  motorDuty = 0;
}

void latchFault(const char *reason) {
  heaterOff();
  motorOff();
  motorArmed = false;
  haveTemp = false;
  if (!fault) {
    faultReason = reason;
    fault = true;
    Serial.print("FAULT: ");
    Serial.println(reason);
  }
}

bool readTemperature() {
  if (!adcVoltage(SUPPLY_CHANNEL, supplyV) ||
      !adcVoltage(NTC_CHANNEL, ntcV)) return false;
  if (supplyV < 2.9 || supplyV > 3.45 || ntcV < 0.005 ||
      ntcV >= supplyV * 0.998) return false;
  // Same divider orientation and beta equation as the AVR sketch.
  ntcResistance = NTC_R_REF * ntcV / (supplyV - ntcV);
  rawTemp = 1.0 / (1.0 / NTC_T_NOM_K +
            log(ntcResistance / NTC_R_NOM) / NTC_BETA_K) - 273.15;
  if (!isfinite(rawTemp) || rawTemp < -40.0 || rawTemp >= MAX_TEMP_C)
    return false;
  smoothTemp = !haveTemp || smoothTemp == 0 ? rawTemp :
      (smoothTemp * (SMOOTHING_FACTOR - 1) + rawTemp) / SMOOTHING_FACTOR;
  curTemp = int(smoothTemp); // Original PID input quantization.
  haveTemp = true;
  lastGoodTemp = millis();
  return true;
}

void serviceHeater() {
  if (!HEATER_COMMISSIONED || !heaterOn || setTemp <= 0) {
    ledcWrite(HEATER_PWM, 0);
    pid.SetMode(MANUAL);
    pwmOut = 0;
    return;
  }
  pid.SetMode(AUTOMATIC);
  if (!pOnM && fabs(curTemp - setTemp) <= max(curTemp, setTemp) * 0.2) {
    pOnM = true;
    pid.SetTunings(KP, KI, KD, P_ON_M);
  }
  pid.Compute();
  if (!ledcWrite(HEATER_PWM, int(constrain(pwmOut, 0.0, 255.0))))
    latchFault("Heater PWM");
}

void serviceMotor() {
  double potV = 0;
  if (!adcVoltage(POT_CHANNEL, potV) || supplyV < 2.9 ||
      potV < -0.003 || potV > supplyV + 0.05) {
    latchFault("Motor ADC");
    return;
  }
  double fraction = constrain(potV / supplyV, 0.0, 1.0);
  // Zero-speed deadband and zero-position arming at boot.
  if (fraction <= 0.02) {
    motorArmed = true;
    motorOff();
    return;
  }
  if (!motorArmed) return;
  motorDuty = uint8_t(lround(fraction * 255.0));
  if (!ledcWrite(MOTOR_PWM, motorDuty)) latchFault("Motor PWM");
}

void serviceControls(uint32_t now) {
  const int32_t steps = takeEncoderSteps();
  if (steps)
    setTemp = constrain((long)setTemp - long(steps) * 5L, 0L, (long)MAX_TEMP_C - 5L);

  // Debounced click on release, same on/off function as the old encoder.
  static bool rawPrevious = HIGH, stable = HIGH, pressed = false;
  static uint32_t changed = 0;
  const bool raw = digitalRead(ENC_SW);
  if (raw != rawPrevious) {
    rawPrevious = raw;
    changed = now;
  }
  if (raw != stable && now - changed >= 25) {
    stable = raw;
    if (stable == LOW) pressed = true;
    else if (pressed) {
      pressed = false;
      if (heaterOn) {
        heaterOff();
        setTemp = 0;
      } else if (HEATER_COMMISSIONED && haveTemp && setTemp > 0) {
        heaterOn = true;
      }
    }
  }
}

void writeLine(uint8_t row, const char *value) {
  char line[17];
  snprintf(line, sizeof(line), "%-16.16s", value);
  obdWriteString(&oled, 0, 0, row, line, FONT_NORMAL, OBD_BLACK, 1);
}

void refreshDisplay() {
  if (!displayOK) return;
  char msg[32];
  if (haveTemp) snprintf(msg, sizeof(msg), "Hotend: %d C", int(curTemp));
  else snprintf(msg, sizeof(msg), "Hotend: --");
  writeLine(0, msg);
  snprintf(msg, sizeof(msg), "Target: %d C", int(setTemp));
  writeLine(2, msg);
  snprintf(msg, sizeof(msg), "Motor: %u%%", unsigned(motorDuty) * 100 / 255);
  writeLine(4, msg);
  writeLine(6, fault ? "FAULT - reset" : !HEATER_COMMISSIONED ? "Heater locked" :
            !motorArmed ? "Set pot to zero" : heaterOn ? "Heating" : "Heater off");
}

void setup() {
  digitalWrite(MOTOR_PWM, LOW);
  digitalWrite(HEATER_PWM, LOW);
  pinMode(MOTOR_PWM, OUTPUT);
  pinMode(HEATER_PWM, OUTPUT);
  Serial.begin(115200);
  pid.SetMode(MANUAL);
  motorPwmOK = ledcAttach(MOTOR_PWM, MOTOR_HZ, PWM_BITS);
  heaterPwmOK = ledcAttach(HEATER_PWM, HEATER_HZ, PWM_BITS);
  motorOff();
  heaterOff();
  if (!motorPwmOK || !heaterPwmOK) {
    latchFault("PWM setup");
    return;
  }

  pinMode(ENC_A, INPUT_PULLUP);
  pinMode(ENC_B, INPUT_PULLUP);
  pinMode(ENC_SW, INPUT_PULLUP);
  encoderPrevious = (digitalRead(ENC_A) << 1) | digitalRead(ENC_B);
  attachInterrupt(digitalPinToInterrupt(ENC_A), encoderISR, CHANGE);
  attachInterrupt(digitalPinToInterrupt(ENC_B), encoderISR, CHANGE);
  if (!Wire.begin(SDA_PIN, SCL_PIN, 400000)) {
    latchFault("I2C setup");
    return;
  }
  Wire.setTimeOut(20);
  displayOK = obdI2CInit(&oled, OLED_128x64, -1, 0, 0, 1,
                         SDA_PIN, SCL_PIN, -1, 400000L) != OLED_NOT_FOUND;
  Wire.setTimeOut(20);
  if (!displayOK) latchFault("OLED missing");
  if (!fault && !readTemperature()) latchFault("NTC or ADC");
  refreshDisplay();
}

void loop() {
  const uint32_t now = millis();
  if (!fault) {
    if (!haveTemp || now - lastGoodTemp >= TEMP_STALE_MS)
      latchFault("Temperature stale");
    if (!fault && now - lastTemp >= TEMP_PERIOD_MS) {
      lastTemp = now;
      if (!readTemperature()) latchFault("NTC or ADC");
      else serviceHeater();
    }
    if (!fault && now - lastMotor >= MOTOR_PERIOD_MS) {
      lastMotor = now;
      serviceMotor();
    }
    if (!fault) {
      serviceControls(now);
      // A zero target or off click must not wait for the next PID sample.
      if (setTemp <= 0 && heaterOn) heaterOff();
    }
  }
  if (now - lastDisplay >= DISPLAY_PERIOD_MS) {
    lastDisplay = now;
    refreshDisplay();
  }
  if (now - lastPrint >= 1000) {
    lastPrint = now;
    Serial.printf("T=%.2f C filtered=%.0f R=%.1f ohm NTC=%.4f V rail=%.4f V target=%.0f motor=%u heater=%u fault=%s\n",
                  rawTemp, curTemp, ntcResistance, ntcV, supplyV, setTemp,
                  unsigned(motorDuty), unsigned(pwmOut), fault ? faultReason : "none");
  }
  delay(1); // Yield to FreeRTOS; the control schedule has no 200 ms delay.
}
