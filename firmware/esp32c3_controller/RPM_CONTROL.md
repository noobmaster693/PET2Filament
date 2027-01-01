# Stepper motor alternative
This branch replaces the DC motor PWM output with STEP/DIR-driver timing; it retains the heater, OLED, encoder, NTC calibration and optional runout input. The ESP32 must NOT drive motor windings directly. Disconnect the original DC motor MOSFET gate/control wiring and Hall input before changing hardware.

## Driver assumptions
Generic A4988/DRV8825-style STEP/DIR driver, active-low ENABLE. Motor previously discussed: QMot QSH4218-41-10-035 (200 full steps/revolution, 1 A/phase, confirm nameplate). The firmware assumes 1/8 microstepping (set driver mode accordingly) and the confirmed 84-tooth output gear / 19-tooth motor pinion (4.42105:1 reduction). Displayed commanded RPM corresponds to the large output gear. Max setpoint 25.0 RPM; 0.5 RPM increments; acceleration initially 2 RPM/s at the output. Tune after actual gearing/load is known.

| Driver | Connection |
| --- | --- |
| STEP | GPIO7 |
| ENABLE (active low) | GPIO8, external 10 kΩ pull-up to 3.3 V for disabled state at boot |
| DIR | Fixed HIGH or LOW for required direction |
| Logic power | Follow actual driver documentation; 3.3 V logic compatible |
| Motor supply | 12 V if supported by driver |
| GND | Common ground |
| Motor outputs | Two bipolar winding pairs, identified with an ohmmeter with power off |

Set the current limit per actual driver instructions and motor rating before connecting the motor. Observe required supply decoupling and do not connect/disconnect a powered motor. Keep sleep/reset and microstep pins in appropriate defined states according to the particular driver. Do not connect the DC motor or Hall sensor to the stepper STEP/ENABLE signals.

## Operation
Short click switches Heat and RPM; rotate selects setpoint; hold ≥600 ms and release starts/stops. Hardware LEDC outputs 50% duty STEP pulses; frequency ramps to the setpoint and remains constant, independently of ADC/OLED timing. Frequency = output RPM × GEAR_RATIO × 200 × MICROSTEPS / 60. Display says Cmd, not actual measured RPM. A stepper can lose steps or stall under load; this version has no Hall feedback and cannot confirm the shaft is moving. Runout and thermal/sensor faults stop motor and heater. Driver output is disabled on stop.

Confirm the driver type and microstepping before operating. Confirmed gear pair: 84/19 teeth, module 1.25, 20° pressure angle, pitch diameters 105 and 23.75 mm, outside diameters 107.5 and 26.25 mm, theoretical center distance 64.375 mm. At 5–10 output RPM this ratio requires 22.11–44.21 motor RPM and approximately 589–1179 STEP pulses/s at 1/8 microstepping. Print clearance, actual shaft center spacing, and available torque remains to be verified.

References: https://www.pololu.com/product/1182/specs ; https://www.ti.com/lit/ds/symlink/drv8825.pdf
