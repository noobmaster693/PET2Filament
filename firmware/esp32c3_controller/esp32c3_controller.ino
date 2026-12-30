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

constexpr uint8_t MOTOR_PWM = 7;
constexpr uint8_t HEATER_PWM = 10;
constexpr uint8_t ENC_A = 3, ENC_B = 1, ENC_SW = 4;
constexpr uint8_t SDA_PIN = 5, SCL_PIN = 6;
constexpr uint8_t RUNOUT_PIN = 2; // Active LOW; disconnected reads HIGH.
constexpr uint32_t RUNOUT_DEBOUNCE_MS = 100;
// Original two-component divider, with reversible GPIO excitation:
// GPIO20 -- 10k reference -- GPIO0 (ADC1) -- NTC -- GPIO21.
constexpr uint8_t NTC_PIN = 0, REF_DRIVE = 20, NTC_DRIVE = 21;
constexpr double EXCITATION_MV = 3300.0; // Measure and calibrate actual GPIO high level.
constexpr int ADC_SAMPLES = 16;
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
constexpr uint32_t TEMP_PERIOD_MS = 200;
constexpr uint32_t LONG_PRESS_MS = 600;
constexpr int SPEED_STEP_PERCENT = 1;
constexpr uint32_t DISPLAY_PERIOD_MS = 400;
constexpr uint32_t TEMP_STALE_MS = 600;

OBDISP oled = {};
bool motorPwmOK = false, heaterPwmOK = false, displayOK = false;
bool fault = false, haveTemp = false, heaterOn = false, pOnM = false;
bool motorOn = false;
bool runout = false;
bool editTemperature = true;
int motorTargetPercent = 0;
const char *faultReason = "";
double curTemp = 0, setTemp = 0, pwmOut = 0, smoothTemp = 0;
double rawTemp = 0, forwardMV = 0, reverseMV = 0, ntcResistance = 0;
uint8_t motorDuty = 0;
uint32_t lastTemp = 0, lastDisplay = 0, lastPrint = 0;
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

// Read the lower-voltage side of the same divider in either polarity.
// The C3's calibrated 11 dB range ends near 2500 mV; one polarity
// is always below half the excitation voltage for an intact divider.
double averageMillivolts() {
  uint32_t sum = 0;
  for (int i = 0; i < ADC_SAMPLES; ++i) sum += analogReadMilliVolts(NTC_PIN);
  return double(sum) / ADC_SAMPLES;
}

double readDivider(bool reverse) {
  digitalWrite(REF_DRIVE, LOW);
  digitalWrite(NTC_DRIVE, LOW);
  analogSetPinAttenuation(NTC_PIN, ADC_11db);
  digitalWrite(reverse ? NTC_DRIVE : REF_DRIVE, HIGH);
  delay(2); // Let the divider and ADC input settle.
  double mv = averageMillivolts();
  if (mv >= 0 && mv < 600) {
    // Use the more sensitive calibrated range for small hot-end voltages.
    analogSetPinAttenuation(NTC_PIN, ADC_0db);
    delay(2);
    mv = averageMillivolts();
  }
  digitalWrite(REF_DRIVE, LOW);
  digitalWrite(NTC_DRIVE, LOW);
  return mv;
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
  motorOn = false;
}

// A disconnected optional sensor is intentionally treated as no runout.
void serviceRunout(uint32_t now) {
  const bool raw = digitalRead(RUNOUT_PIN) == LOW;
  static bool previous = false;
  static uint32_t changedAt = 0;
  if (raw != previous) {
    previous = raw;
    changedAt = now;
  }
  if (raw != runout && now - changedAt >= RUNOUT_DEBOUNCE_MS) {
    runout = raw;
    if (runout) {
      motorOff();
      heaterOff();
      Serial.println("PET runout: outputs stopped");
    } else {
      Serial.println("PET runout cleared: manual restart required");
    }
  }
}

void latchFault(const char *reason) {
  heaterOff();
  motorOff();
  haveTemp = false;
  if (!fault) {
    faultReason = reason;
    fault = true;
    Serial.print("FAULT: ");
    Serial.println(reason);
  }
}

bool readTemperature() {
  forwardMV = readDivider(false);
  reverseMV = readDivider(true);
  const bool forward = forwardMV <= reverseMV;
  const double lowMV = forward ? forwardMV : reverseMV;
  // A short/open gives near-zero in at least one polarity. Reject
  // implausible readings and inconsistent complementary readings.
  if (!isfinite(forwardMV) || !isfinite(reverseMV) ||
      lowMV < 10 || lowMV > EXCITATION_MV * 0.55) return false;
  if (forwardMV < 2400 && reverseMV < 2400 &&
      fabs(forwardMV + reverseMV - EXCITATION_MV) > 250) return false;
  // Use only the reading inside the calibrated range, never a clipped high reading.
  ntcResistance = forward
      ? NTC_R_REF * lowMV / (EXCITATION_MV - lowMV)
      : NTC_R_REF * (EXCITATION_MV - lowMV) / lowMV;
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
  if (!motorOn || motorTargetPercent == 0) {
    motorOff();
    return;
  }
  const uint8_t requested = uint8_t((motorTargetPercent * 255 + 50) / 100);
  if (requested == motorDuty) return;
  if (!ledcWrite(MOTOR_PWM, requested)) {
    latchFault("Motor PWM");
    return;
  }
  motorDuty = requested;
}

void serviceControls(uint32_t now) {
  const int32_t steps = takeEncoderSteps();
  if (steps) {
    if (editTemperature) {
      setTemp = constrain((long)setTemp - long(steps) * 5L, 0L,
                          (long)MAX_TEMP_C - 5L);
      if (setTemp <= 0 && heaterOn) heaterOff();
    } else {
      motorTargetPercent = int(constrain((long)motorTargetPercent -
          long(steps) * SPEED_STEP_PERCENT, 0L, 100L));
      if (motorTargetPercent == 0 && motorOn) motorOff();
    }
  }

  // Short click selects the parameter. Hold >=600 ms to toggle its output.
  // Initialize from physical switch state: a held button at boot cannot start anything.
  static bool rawPrevious = digitalRead(ENC_SW);
  static bool stable = rawPrevious, pressed = false;
  static uint32_t changed = 0, pressedAt = 0;
  const bool raw = digitalRead(ENC_SW);
  if (raw != rawPrevious) {
    rawPrevious = raw;
    changed = now;
  }
  if (raw != stable && now - changed >= 25) {
    stable = raw;
    if (stable == LOW) {
      pressed = true;
      pressedAt = now;
    } else if (pressed) {
      pressed = false;
      if (now - pressedAt < LONG_PRESS_MS) {
        editTemperature = !editTemperature;
      } else if (editTemperature) {
        if (heaterOn) heaterOff();
        else if (!runout && HEATER_COMMISSIONED && haveTemp && setTemp > 0) heaterOn = true;
      } else {
        if (motorOn) motorOff();
        else if (!runout && motorTargetPercent > 0) motorOn = true;
      }
    }
  }
}

void writeLine(uint8_t row, const char *value) {
  char line[17];
  snprintf(line, sizeof(line), "%-16.16s", value);
  obdWriteString(&oled, 0, 0, row * 8, line, FONT_NORMAL, OBD_BLACK, 1); // OneBitDisplay 3.x uses pixel Y coordinates.
}

void refreshDisplay() {
  if (!displayOK) return;
  char msg[32];
  if (haveTemp) snprintf(msg, sizeof(msg), "Hotend: %d C", int(curTemp));
  else snprintf(msg, sizeof(msg), "Hotend: --");
  writeLine(0, msg);
  snprintf(msg, sizeof(msg), "%cTgt:%3dC %s", editTemperature ? '>' : ' ',
           int(setTemp), heaterOn ? "ON" : "OFF");
  writeLine(2, msg);
  snprintf(msg, sizeof(msg), "%cSpd:%3d%% %s", !editTemperature ? '>' : ' ',
           motorTargetPercent, motorOn ? "ON" : "OFF");
  writeLine(4, msg);
  writeLine(6, fault ? "FAULT - reset" : runout ? "PET runout" :
      (editTemperature && !HEATER_COMMISSIONED) ? "Heater locked" : "Hold: start/stop");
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

  digitalWrite(REF_DRIVE, LOW);
  digitalWrite(NTC_DRIVE, LOW);
  pinMode(REF_DRIVE, OUTPUT);
  pinMode(NTC_DRIVE, OUTPUT);
  pinMode(NTC_PIN, INPUT);
  analogReadResolution(12);
  analogSetPinAttenuation(NTC_PIN, ADC_11db);
  pinMode(ENC_A, INPUT_PULLUP);
  pinMode(ENC_B, INPUT_PULLUP);
  pinMode(ENC_SW, INPUT_PULLUP);
  pinMode(RUNOUT_PIN, INPUT_PULLUP);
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
  if (displayOK) obdFill(&oled, 0x00, 1); // Clear OLED display RAM before the initial text.
  refreshDisplay();
}

void loop() {
  const uint32_t now = millis();
  if (!fault) {
    serviceRunout(now);
    if (!haveTemp || now - lastGoodTemp >= TEMP_STALE_MS)
      latchFault("Temperature stale");
    if (!fault && now - lastTemp >= TEMP_PERIOD_MS) {
      lastTemp = now;
      if (!readTemperature()) latchFault("NTC or ADC");
      else serviceHeater();
    }
    if (!fault) {
      serviceControls(now);
      serviceMotor();
    }
  }
  if (now - lastDisplay >= DISPLAY_PERIOD_MS) {
    lastDisplay = now;
    refreshDisplay();
  }
  if (now - lastPrint >= 1000) {
    lastPrint = now;
    Serial.printf("T=%.2f C filtered=%.0f R=%.1f ohm NTC forward=%.1f mV reverse=%.1f mV target=%.0f speed=%d%% motor=%u heater=%u runout=%u fault=%s\n",
                  rawTemp, curTemp, ntcResistance, forwardMV, reverseMV, setTemp,
                  motorTargetPercent, unsigned(motorDuty), unsigned(pwmOut), unsigned(runout), fault ? faultReason : "none");
  }
  delay(1); // Yield to FreeRTOS; the control schedule has no 200 ms delay.
}
