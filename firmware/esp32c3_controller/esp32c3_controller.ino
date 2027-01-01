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
#include <string.h>

constexpr uint8_t MOTOR_PWM = 7;
constexpr uint8_t HALL_PIN = 8; // Active-low, 3.3V logic only.
constexpr uint16_t MAGNETS_PER_REV = 12;
constexpr int MAX_RPM_TENTHS = 250, RPM_STEP_TENTHS = 5;
constexpr float RPM_KP = 5.0f, RPM_KI = 2.0f, RPM_FEEDFORWARD_MAX = 25.0f;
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
constexpr uint32_t OLED_I2C_HZ = 100000; // Conservative speed for perfboard wiring.
constexpr uint32_t TEMP_STALE_MS = 600;

OBDISP oled = {};
uint8_t oledFrame[128 * 8] = {};
uint8_t oledSent[128 * 8] = {};
uint8_t oledAddress = 0;
bool motorPwmOK = false, heaterPwmOK = false, displayOK = false;
bool fault = false, haveTemp = false, heaterOn = false, pOnM = false;
bool motorOn = false;
bool runout = false;
uint8_t editMode = 0; // 0=heat, 1=RPM, 2=manual PWM
bool motorClosedLoop = true, rpmValid = false, tracking = false;
int motorTargetTenths = 0;
float actualRPM = 0, rpmIntegral = 0;
uint32_t motorStartedMs = 0, rampAtMs = 0, lastRegulatedPulse = 0, lastMeasuredPulse = 0;
portMUX_TYPE hallMux = portMUX_INITIALIZER_UNLOCKED;
volatile uint32_t hallPulses = 0, hallLastUs = 0, hallPeriodUs = 0;
void ARDUINO_ISR_ATTR hallISR() {
  const uint32_t now = micros();
  portENTER_CRITICAL_ISR(&hallMux);
  const uint32_t elapsed = now - hallLastUs;
  if (hallPulses == 0 || elapsed >= 20000U) {
    hallPeriodUs = hallPulses ? elapsed : 0;
    hallLastUs = now;
    ++hallPulses;
  }
  portEXIT_CRITICAL_ISR(&hallMux);
}
void resetHall() {
  portENTER_CRITICAL(&hallMux);
  hallPulses = 0; hallLastUs = 0; hallPeriodUs = 0;
  portEXIT_CRITICAL(&hallMux);
  rpmValid = false; actualRPM = 0; lastMeasuredPulse = 0; lastRegulatedPulse = 0;
}
int motorTargetPercent = 0;
const char *faultReason = "";
double curTemp = 0, setTemp = 0, pwmOut = 0, smoothTemp = 0;
double rawTemp = 0, forwardMV = 0, reverseMV = 0, ntcResistance = 0;
double forwardWideMV = 0, reverseWideMV = 0;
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

// Arduino-ESP32 4.0.0 only recreates its millivolt calibration handle
// when the GLOBAL attenuation changes. GPIO0 is our only ADC channel.
// A per-pin change would leave the previous calibration in use.
void setNtcAdcRange(adc_attenuation_t range) {
  static adc_attenuation_t active = ADC_11db;
  if (range == active) return;
  analogSetAttenuation(range);
  active = range;
}

double readDivider(bool reverse, double &wideMV) {
  digitalWrite(REF_DRIVE, LOW);
  digitalWrite(NTC_DRIVE, LOW);
  setNtcAdcRange(ADC_11db);
  digitalWrite(reverse ? NTC_DRIVE : REF_DRIVE, HIGH);
  delay(2); // Let the divider and ADC input settle.
  wideMV = averageMillivolts();
  double mv = wideMV;
  if (mv >= 0 && mv < 600) {
    // Switch hardware range AND the calibration used by analogReadMilliVolts.
    setNtcAdcRange(ADC_0db);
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
  tracking = false;
  rpmIntegral = 0;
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
  forwardMV = readDivider(false, forwardWideMV);
  reverseMV = readDivider(true, reverseWideMV);
  const bool forward = forwardMV <= reverseMV;
  const double lowMV = forward ? forwardMV : reverseMV;
  // A short/open gives near-zero in at least one polarity. Reject
  // implausible readings and inconsistent complementary readings.
  if (!isfinite(forwardMV) || !isfinite(reverseMV) ||
      lowMV < 10 || lowMV > EXCITATION_MV * 0.55) return false;
  // Clipping can reduce the measured sum but cannot make it exceed excitation.
  if (forwardMV + reverseMV > EXCITATION_MV + 250) return false;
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
  if (!heaterOn || setTemp <= 0) {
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

void setMotorDuty(uint8_t requested) {
  if (requested == motorDuty) return;
  if (!ledcWrite(MOTOR_PWM, requested)) { latchFault("Motor PWM"); return; }
  motorDuty = requested;
}

void serviceMotor() {
  const uint32_t now = millis();
  uint32_t count, lastUs, periodUs;
  portENTER_CRITICAL(&hallMux);
  count = hallPulses; lastUs = hallLastUs; periodUs = hallPeriodUs;
  portEXIT_CRITICAL(&hallMux);
  const uint32_t ageUs = micros() - lastUs;
  const uint32_t validAgeUs = periodUs > 10000000U ? 30000000U : max(uint32_t(2000000), periodUs * 3U);
  if (count != lastMeasuredPulse && periodUs && ageUs <= validAgeUs) {
    const float measured = 60000000.0f / (float(MAGNETS_PER_REV) * periodUs);
    actualRPM = rpmValid ? actualRPM * 0.65f + measured * 0.35f : measured;
    rpmValid = true; lastMeasuredPulse = count;
  }
  if (!periodUs || ageUs > validAgeUs) { actualRPM = 0; rpmValid = false; }
  if (!motorOn) return;
  if (!motorClosedLoop) { // Explicit manual fallback; never automatic on feedback loss.
    if (!motorTargetPercent) { motorOff(); return; }
    setMotorDuty(uint8_t((motorTargetPercent * 255 + 50) / 100));
    return;
  }
  if (!motorTargetTenths) { motorOff(); return; }
  const float target = motorTargetTenths / 10.0f;
  const float ff = constrain(255.0f * target / RPM_FEEDFORWARD_MAX, 0.0f, 255.0f);
  if (!tracking) {
    resetHall();
    tracking = true; motorStartedMs = rampAtMs = now; rpmIntegral = 0;
    setMotorDuty(uint8_t(max(45.0f, ff)));
    return;
  }
  const uint32_t timeoutMs = uint32_t(constrain(180000.0f / (target * MAGNETS_PER_REV) + 2000.0f, 5000.0f, 30000.0f));
  if ((!count && now - motorStartedMs > timeoutMs) ||
      (count && ageUs / 1000U > timeoutMs)) {
    latchFault("Hall/stall");
    return;
  }
  if (!rpmValid) {
    if (now - rampAtMs >= 300) {
      rampAtMs = now; setMotorDuty(uint8_t(min(255, int(motorDuty) + 5)));
    }
    return;
  }
  if (count == lastRegulatedPulse) return;
  lastRegulatedPulse = count;
  const float error = target - actualRPM;
  const float dt = min(3.0f, periodUs / 1000000.0f);
  const float candidate = constrain(rpmIntegral + RPM_KI * error * dt, -255.0f, 255.0f);
  const float output = ff + RPM_KP * error + candidate;
  if ((output <= 255.0f || error < 0.0f) && (output >= 0.0f || error > 0.0f)) rpmIntegral = candidate;
  setMotorDuty(uint8_t(lroundf(constrain(ff + RPM_KP * error + rpmIntegral, 0.0f, 255.0f))));
}

void serviceControls(uint32_t now) {
  const int32_t steps = takeEncoderSteps();
  if (steps) {
    if (editMode == 0) {
      setTemp = constrain((long)setTemp - long(steps) * 5L, 0L,
                          (long)MAX_TEMP_C - 5L);
      if (setTemp <= 0 && heaterOn) heaterOff();
    } else if (editMode == 1) {
      motorTargetTenths = int(constrain((long)motorTargetTenths - long(steps) * RPM_STEP_TENTHS, 0L, (long)MAX_RPM_TENTHS));
      if (!motorTargetTenths && motorOn && motorClosedLoop) motorOff();
    } else {
      motorTargetPercent = int(constrain((long)motorTargetPercent - long(steps) * SPEED_STEP_PERCENT, 0L, 100L));
      if (!motorTargetPercent && motorOn && !motorClosedLoop) motorOff();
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
        if (motorOn) editMode = editMode == 0 ? (motorClosedLoop ? 1 : 2) : 0;
        else editMode = (editMode + 1) % 3;
      } else if (editMode == 0) {
        if (heaterOn) heaterOff();
        else if (!runout && haveTemp && setTemp > 0) heaterOn = true;
      } else {
        if (motorOn) motorOff();
        else if (!runout && ((editMode == 1 && motorTargetTenths > 0) ||
                            (editMode == 2 && motorTargetPercent > 0))) {
          motorClosedLoop = editMode == 1; motorOn = true;
        }
      }
    }
  }
}

// Use OneBitDisplay only to render glyphs to RAM; send complete OLED pages
// through Wire ourselves so every command/data transaction is checked.
bool oledTransfer(uint8_t control, const uint8_t *data, size_t count) {
  Wire.beginTransmission(oledAddress);
  const bool headerOK = Wire.write(control) == 1;
  const bool dataOK = Wire.write(data, count) == count;
  const uint8_t result = Wire.endTransmission();
  return headerOK && dataOK && result == 0;
}

bool oledWritePage(uint8_t page, const uint8_t *pixels) {
  // SSD1306 page addressing, 128 columns. Explicitly reset page/column
  // before every page to avoid relying on the controller's previous cursor.
  const uint8_t position[] = {uint8_t(0xB0 | page), 0x00, 0x10};
  if (!oledTransfer(0x00, position, sizeof(position))) return false;
  for (size_t x = 0; x < 128; x += 16) {
    if (!oledTransfer(0x40, pixels + x, 16)) return false;
  }
  return true;
}

bool initOled() {
  delay(100); // Allow the module supply and internal reset to settle.
  for (uint8_t address = 0x3C; address <= 0x3D; ++address) {
    Wire.beginTransmission(address);
    if (Wire.endTransmission() == 0) {
      oledAddress = address;
      break;
    }
  }
  if (!oledAddress) return false;

  // SSD1306, 128x64, internal charge pump, normal display, page mode.
  const uint8_t init[] = {
    0xAE, 0xD5, 0x80, 0xA8, 0x3F, 0xD3, 0x00, 0x40,
    0x8D, 0x14, 0x20, 0x02, 0xA1, 0xC8, 0xDA, 0x12,
    0x81, 0x7F, 0xD9, 0xF1, 0xDB, 0x40, 0xA4, 0xA6, 0x2E
  };
  if (!oledTransfer(0x00, init, sizeof(init))) return false;
  obdCreateVirtualDisplay(&oled, 128, 64, oledFrame);
  // Clear all eight pages BEFORE turning the display on.
  memset(oledFrame, 0, sizeof(oledFrame));
  memset(oledSent, 0, sizeof(oledSent));
  for (uint8_t page = 0; page < 8; ++page) {
    if (!oledWritePage(page, oledFrame + page * 128)) return false;
  }
  const uint8_t on = 0xAF;
  if (!oledTransfer(0x00, &on, 1)) return false;
  Serial.printf("OLED ready: 0x%02X, SSD1306 page mode, 100 kHz\n", unsigned(oledAddress));
  return true;
}

void writeLine(uint8_t row, const char *value) {
  char line[17];
  snprintf(line, sizeof(line), "%-16.16s", value);
  obdWriteString(&oled, 0, 0, row * 8, line, FONT_NORMAL, OBD_BLACK, 0); // RAM-only, Y in pixels.
}

void refreshDisplay() {
  if (!displayOK) return;
  memset(oledFrame, 0, sizeof(oledFrame));
  char msg[32];
  if (haveTemp) snprintf(msg, sizeof(msg), "Hotend: %d C", int(curTemp));
  else snprintf(msg, sizeof(msg), "Hotend: --");
  writeLine(0, msg);
  snprintf(msg, sizeof(msg), "%cTgt:%3dC %s", editMode == 0 ? '>' : ' ',
           int(setTemp), heaterOn ? "ON" : "OFF");
  writeLine(2, msg);
  const bool showRPM = editMode == 1 || (editMode == 0 && motorClosedLoop);
  if (showRPM) snprintf(msg, sizeof(msg), "%cRPM:%4.1f %s", editMode == 1 ? '>' : ' ',
                        motorTargetTenths / 10.0f, motorOn ? "ON" : "OFF");
  else snprintf(msg, sizeof(msg), "%cPWM:%3d%% %s", editMode == 2 ? '>' : ' ',
                motorTargetPercent, motorOn ? "ON" : "OFF");
  writeLine(4, msg);
  if (rpmValid) snprintf(msg, sizeof(msg), "Now:%4.1f %3u%%", actualRPM, unsigned(motorDuty)*100U/255U);
  else snprintf(msg, sizeof(msg), "Now: --  %3u%%", unsigned(motorDuty)*100U/255U);
  writeLine(5, msg);
  writeLine(6, fault ? "FAULT - reset" : runout ? "PET runout" : "Hold: start/stop");

  // Update only changed pages, and stop outputs on an I2C transfer error.
  for (uint8_t page = 0; page < 8; ++page) {
    const size_t offset = page * 128;
    if (memcmp(oledFrame + offset, oledSent + offset, 128) == 0) continue;
    if (!oledWritePage(page, oledFrame + offset)) {
      displayOK = false;
      latchFault("OLED I2C");
      return;
    }
    memcpy(oledSent + offset, oledFrame + offset, 128);
  }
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
  analogSetAttenuation(ADC_11db);
  pinMode(ENC_A, INPUT_PULLUP);
  pinMode(ENC_B, INPUT_PULLUP);
  pinMode(ENC_SW, INPUT_PULLUP);
  pinMode(RUNOUT_PIN, INPUT_PULLUP);
  pinMode(HALL_PIN, INPUT_PULLUP);
  attachInterrupt(digitalPinToInterrupt(HALL_PIN), hallISR, FALLING);
  encoderPrevious = (digitalRead(ENC_A) << 1) | digitalRead(ENC_B);
  attachInterrupt(digitalPinToInterrupt(ENC_A), encoderISR, CHANGE);
  attachInterrupt(digitalPinToInterrupt(ENC_B), encoderISR, CHANGE);
  if (!Wire.begin(SDA_PIN, SCL_PIN, OLED_I2C_HZ)) {
    latchFault("I2C setup");
    return;
  }
  Wire.setTimeOut(20);
  displayOK = initOled();
  if (!displayOK) latchFault("OLED missing");
  if (!fault && !readTemperature()) latchFault("NTC or ADC");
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
    Serial.printf("T=%.2f C filtered=%.0f R=%.1f ohm NTC forward=%.1f mV reverse=%.1f mV wideForward=%.1f mV wideReverse=%.1f mV target=%.0f targetRPM=%.1f actualRPM=%.2f rpmValid=%u manualPWM=%d%% motor=%u heater=%u runout=%u mode=%s encoderSW=%d hallLevel=%d hallPulses=%lu fault=%s\n",
                  rawTemp, curTemp, ntcResistance, forwardMV, reverseMV, forwardWideMV, reverseWideMV, setTemp,
                  motorTargetTenths / 10.0f, actualRPM, unsigned(rpmValid), motorTargetPercent, unsigned(motorDuty), unsigned(pwmOut), unsigned(runout), editMode == 0 ? "heat" : editMode == 1 ? "rpm" : "pwm", digitalRead(ENC_SW), digitalRead(HALL_PIN), (unsigned long)hallPulses, fault ? faultReason : "none");
  }
  delay(1); // Yield to FreeRTOS; the control schedule has no 200 ms delay.
}
