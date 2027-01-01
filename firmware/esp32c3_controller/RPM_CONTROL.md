# Stepper motor alternative
This branch replaces the DC motor PWM output with STEP/DIR-driver timing; it retains the heater, OLED, encoder, NTC calibration and optional runout input. The ESP32 must NOT drive motor windings directly. Disconnect the original DC motor MOSFET gate/control wiring and Hall input before changing hardware.

## Driver assumptions
Generic A4988/DRV8825-style STEP/DIR driver, active-low ENABLE. Motor previously discussed: QMot QSH4218-41-10-035 (200 full steps/revolution, 1 A/phase, confirm nameplate). The provisional code assumes 1/8 microstepping (set driver mode accordingly) and GEAR_RATIO = 1.0, so displayed RPM is motor shaft RPM until final gear teeth are determined. For external reduction use GEAR_RATIO = large gear tooth count / motor pinion tooth count, then the displayed commanded RPM corresponds to the output gear. Max setpoint 25.0 RPM; 0.5 RPM increments; acceleration initially 2 RPM/s at the output. Tune after actual gearing/load is known.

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

Confirm the driver type, microstepping and tooth counts before operating. Gear ratio deliberation is still open; 84/19 teeth (module 1.25, 4.42:1) is one option given earlier 105/24 mm pitch-diameter limits, not the final ratio. At 5–10 output RPM that ratio requires ~22–44 motor RPM.

References: https://www.pololu.com/product/1182/specs ; https://www.ti.com/lit/ds/symlink/drv8825.pdf
