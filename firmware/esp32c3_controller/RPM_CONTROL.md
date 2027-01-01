# DC motor: Hall feedback or manual PWM
The main branch retains the original heater, NTC calibration, OLED, encoder, and optional runout wiring. Motor MOSFET PWM remains GPIO7; Hall input is GPIO8. No Hall sensor is required in manual PWM mode.

## HW-477 V0.2
The module commonly contains a digital A3144E (open-collector, active LOW); verify the markings and the module output before connecting. A genuine A3144 is specified for 4.5–24 V, so supply the module from 5 V and use a 5 V-to-3.3 V logic level shifter on S. Alternatively, only if the existing module pull-up to 5 V is disconnected and the output is confirmed open-collector, pull S up to 3.3 V. Common ground is required. Never feed an ESP32 input 5 V. GPIO8 must be high for reliable download boot: move the magnet away or disconnect the signal when flashing if needed. Other HW-477 boards may be entirely different devices.
- +: 5 V (if A3144E)
- -: common GND
- S: GPIO8 through verified 3.3 V-compatible signal interface
- 12 equally spaced magnets on the output wheel, 30° between centers, same active pole, one falling edge per pass.

## Operation
When stopped, short-click cycles Heat → RPM → manual PWM → Heat. Turn to set value, hold ≥600 ms and release to start/stop. While running, click toggles between heat and the active motor mode. RPM mode: set 0–25.0 RPM (0.5 RPM increments); zero stops. Now shows measured RPM (or -- until two pulses) and applied PWM. PI feedback updates on new Hall pulses; gains and estimated 25 RPM feedforward are preliminary and require loaded tuning. Startup ramps while waiting for pulses; missing pulses/stall latches a fault and stops both outputs. Reset before retrying. No automatic change to uncontrolled PWM on feedback loss. Manual PWM is explicitly selectable and still works with the sensor disconnected. Power off for wiring changes. Start by spinning the wheel by hand and check hallLevel/hallPulses/actualRPM in serial monitor; verify 12 pulses per full turn before powered tests.

The stepper alternative is on branch variant/stepper-rpm. Do not flash that branch while the Hall sensor or motor MOSFET is connected to its reassigned pins.

## References
- A3144 datasheet: https://www.allegromicro.com/~/media/Files/Datasheets/A3141-2-3-4-Datasheet.ashx?la=en
- ESP32-C3 boot pins: https://docs.espressif.com/projects/esptool/en/latest/esp32c3/advanced-topics/boot-mode-selection.html
