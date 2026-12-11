# ESP32-C3 Super Mini migration

**Current development target:** one ESP32-C3, one fixed-direction brushed DC motor, one hotend heater. The original L298N sketch mistakenly declared two motor channels; there is only one physical motor. The new controller does not use an L298N. The former AVR sketches are legacy fallback only.

## Pin assignment (GPIO numbers, not physical header positions)

| ESP32-C3 | Connection |
|---|---|
| GPIO7 | Motor low-side MOSFET driver PWM, 500 Hz |
| GPIO10 | Heater low-side MOSFET driver PWM, 1 kHz |
| GPIO3 | KY-040 encoder CLK |
| GPIO1 | KY-040 encoder DT |
| GPIO2 | Optional PET runout sensor (active LOW) |
| GPIO4 | KY-040 encoder switch |
| GPIO5 | I2C SDA |
| GPIO6 | I2C SCL |
| GPIO0 | Thermistor divider midpoint (ADC1) |
| GPIO20 | 10 kOhm resistor excitation |
| GPIO21 | NTC excitation |

11 GPIOs assigned (10 without the optional sensor). GPIO20/21 are repurposed from UART0; use native USB CDC for serial, not UART0. GPIO8 and GPIO9 remain unused. GPIO2 is a strapping pin: test cold boot and reset with the sensor connected in both states. GPIO18/19 are native USB. Verify your exact Super Mini board revision and labels. All logic is 3.3 V, not 5 V.

## Optional PET runout sensor

Three-pin connector: 3V3, GPIO2 (signal), GND. Firmware configures GPIO2 as INPUT_PULLUP. A disconnected sensor reads HIGH and normal manual operation is unchanged. The sensor must pull GPIO2 LOW when PET is absent and release it or drive it HIGH when PET is present. For a microswitch held pressed by PET, connect COM to GND and NC to GPIO2 (not NO); verify the switch action with a meter. For an IR module, verify 3.3 V operation and active-LOW runout polarity. Never apply 5 V to GPIO2.

A LOW lasting 100 ms stops the heater and motor, prevents starting either while runout is active, and displays PET runout on the OLED. A stable HIGH clears the indication but never restarts either output automatically. The internal pull-up cannot distinguish a disconnected or broken sensor wire from PET present: this is intentionally optional, not a fail-safe interlock. GPIO2 is sampled at reset before the firmware configures its pull-up; verify boot in both sensor states.

## Analog inputs (no external ADC)

The original 10 kOhm reference resistor and 100 kOhm NTC / 3950 K beta are retained. The ESP32-C3 internal ADC1 is used directly. No external ADC or additional components are required for the measurement topology.

Wire the original two parts as follows:

```
GPIO20 ---- 10 kOhm ----+---- NTC ---- GPIO21
                        |
                      GPIO0
```

Neither end of this divider is permanently tied to 3V3 or ground. Firmware alternates which GPIO supplies HIGH and which supplies LOW, samples both polarities and uses the smaller calibrated voltage (always below half of the excitation voltage for an intact divider). This avoids the 2.5 V calibrated ADC range limit when cold and retains sensitivity when hot. Both excitation pins are driven low between measurements. The encoder CLK moves to GPIO3 to free GPIO0 for ADC1. Do not connect any other load to GPIO20/21; GPIO21 can emit boot UART activity.

Resistance is calculated using the original 10 kOhm and measured low voltage: forward R = Rref * V / (Vexc - V); reverse R = Rref * (Vexc - V) / V. The nominal 3300 mV excitation is an initial estimate, not a measured calibration. Verify actual high/low GPIO voltages and temperature readings against an independent instrument. Firmware uses calibrated analogReadMilliVolts, averages 16 readings, and uses 0 dB attenuation for small voltages. Sensor open/short and inconsistent readings latch the outputs off. The approach is unvalidated on physical hardware and heater commissioning remains disabled.

OLED I2C wiring remains unchanged; pull-ups must go to 3.3 V only. Keep analog leads away from switching current paths. No potentiometer.

## Single motor MOSFET

For a fixed-direction brushed DC motor: motor positive to its rated DC supply, motor negative to the drain of an appropriately rated N-channel MOSFET, source to supply ground. Use a correctly rated flyback diode across the motor (cathode to positive, anode to motor negative), local supply decoupling, common logic ground and a gate pulldown to keep the MOSFET off during reset. Choose a device specified for low on-resistance at 2.5/3.3 V gate drive, or a suitable gate driver; threshold voltage alone is not a suitable selection criterion. Size for motor stall current and inductive transients. Do not connect motor or heater power to GPIO or the 3.3 V regulator.

The heater uses its own appropriately rated active-high MOSFET power stage, also with a hardware gate pulldown. Use separate fusing, independent thermal cutoff and an emergency power disconnect. MOSFETs, supplies and thermal ratings must be checked against the actual machine; no specific parts are assumed.

## Firmware and behavior

- One sketch: `firmware/esp32c3_controller/esp32c3_controller.ino`.
- ESP32 LEDC PWM replaces AVR analogWrite and TimerOne. GPIO interrupts decode the encoder; elapsed-time scheduling preserves the 200 ms temperature sample without a blocking 200 ms loop delay; motor PWM updates when its command changes.
- OneBitDisplay and PID dependencies retained; no ClickEncoder, TimerOne or L298N dependency.
- Short click switches the selected parameter (temperature or motor speed); the OLED shows a > marker next to the selected value.
- Turn to adjust temperature in 5 C steps or motor duty in 1% steps. Temperature target is limited to 295 C, below the original absolute 300 C shutdown threshold; neither limit is a recommended process temperature.
- Hold the encoder button for at least 600 ms and release to start/stop the selected output. Both outputs and targets start at zero/off after reset. Changing selection does not stop the other output. A target of zero disables the corresponding output; a new nonzero target requires explicit start. Heater start also requires commissioning enabled and a valid temperature.
- Motor speed is open-loop PWM duty, not measured RPM. There is no potentiometer or second motor.
- Invalid ADC readings, thermistor fault, stale temperature or PWM failure latch both outputs off; reset after inspection. These software protections are not independent hardware safety mechanisms.
- Wi-Fi control is not implemented. Local controls are preserved and PWM remains local.

## Installation and first test

1. Install Espressif Arduino core 3.3.13 (pinned, known 3.x API). Arduino IDE Boards Manager URL: https://espressif.github.io/arduino-esp32/package_esp32_index.json .
2. Board: ESP32C3 Dev Module, USB CDC On Boot: Enabled; use the actual board's flash settings. CI targets the generic ESP32-C3 profile. Install OneBitDisplay 3.0.0, pinned BitBang_I2C 2.2.2 and PID 1.2.1 using links in the dependency audit / legacy installation guide.
3. Disconnect motor and heater power, verify compilation, upload and check USB serial at 115200 baud. Serial prints raw/filtered temperature, NTC resistance and both polarity voltages, target, motor speed command, PWM duty, runout state and faults.
4. Verify temperature at multiple known temperatures, check short/open sensor shutdown, confirm MOSFET gates are low during reset, test the motor PWM using a dummy load and verify independent physical shutdowns.
5. Heater output is deliberately locked by `HEATER_COMMISSIONED = false` in the sketch. Only set it to true after physical verification of the full temperature measurement and protection chain. The retained PID gains are starting values; actual hotend response must be verified before use. Verify PWM switching losses, motor current and temperature on the physical machine.

## References

- Espressif C3 ADC: https://docs.espressif.com/projects/esp-idf/en/stable/esp32c3/api-reference/peripherals/adc.html
- ESP32 Arduino LEDC: https://docs.espressif.com/projects/arduino-esp32/en/latest/api/ledc.html
- C3 GPIO constraints: https://docs.espressif.com/projects/esp-idf/en/stable/esp32c3/api-reference/peripherals/gpio.html

No physical test has been performed. The pin assignment, reversible divider and PWM frequencies are proposed design decisions, not measurements of the existing hardware.
