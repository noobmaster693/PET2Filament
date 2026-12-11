# Calibration

Recovered from every PET heater sketch in the consolidated source archive:
```cpp
NTC_Thermistor(THERMISTOR_PIN, 10000, 100000, 25, 3950);
```

| Parameter | Value |
|---|---:|
| Beta coefficient B | 3950 K |
| Reference resistor | 10000 ohms |
| Nominal NTC resistance | 100000 ohms |
| Nominal temperature | 25 C |
| ADC maximum (AVR) | 1023 |
| Exponential smoothing factor | 5 |
| Latest Kp / Ki / Kd | 24.27 / 1.50 / 97.83 |
| Earlier Kp / Ki / Kd | 17.07 / 0.75 / 96.57 |

The source archive did not contain a separate experimental calibration worksheet. 3950 K is the recorded beta, not independently verified as the experimentally fitted value. Do not overwrite it with a generic default. PID coefficients are distinct from beta.

The recovered 2.x thermistor library uses:
- R = Rref / (1023 / ADC - 1)
- T(C) = 1 / (1 / (25 + 273.15) + ln(R / 100000) / 3950) - 273.15
- Smoothing: first reading initializes the result; subsequent readings use (4 * previous + current) / 5; the library also reinitializes if previous is zero.

The active heater reproduces these operations explicitly instead of depending on two conflicting SmoothThermistor headers. The original loop converts the smoothed reading to an integer for control/display; this is retained. Raw readings are checked for faults before smoothing. The original historical NTC 1.0 uses INPUT_PULLUP and multiple ADC readings; the explicit implementation follows the recovered 2.x source (INPUT, one ADC reading per loop). The original installed library at the date of calibration could not be established.

Divider orientation implied by the equation: fixed 10 kOhm resistor to ADC reference supply, thermistor to ground, midpoint to A1. Verify actual hardware, measured resistance, ADC reference, and temperature against an independent instrument before energizing heater.

Historical autotune sketches used pin D3/A0, unlike the final D6/A1 layout. They are retained in the original consolidated archive, not treated as production firmware. Do not run these old sketches on the current heater wiring.

The read-only calibration sketch uses the same current pin and equation and keeps the heater output low. No new tuning values have been inferred.

## Current ESP32-C3 target

The AVR equation above is retained for historical reference. The ESP32-C3 uses its internal ADC1 (GPIO0) with the original 10 kOhm reference and 100 kOhm thermistor. GPIO20 and GPIO21 alternately excite the two ends of the divider. The lower calibrated reading is used to calculate resistance using R = Rref * V / (Vexc - V) in forward polarity, or R = Rref * (Vexc - V) / V in reverse polarity. Beta 3950 K, nominal resistance 100 kOhm, nominal temperature 25 C, smoothing factor 5 and PID gains 24.27 / 1.50 / 97.83 remain unchanged. The nominal excitation is 3300 mV and needs physical verification; new ADC readings are not yet experimentally calibrated. Serial prints both voltages and temperature with heating disabled by default. See [ESP32-C3 wiring and commissioning](ESP32C3.md).
