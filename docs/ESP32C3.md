# ESP32-C3 Super Mini migration

**Current development target:** one ESP32-C3, one fixed-direction brushed DC motor, one hotend heater. The original L298N sketch mistakenly declared two motor channels; there is only one physical motor. The new controller does not use an L298N. The former AVR sketches are legacy fallback only.

## Pin assignment (GPIO numbers, not physical header positions)

| ESP32-C3 | Connection |
|---|---|
| GPIO3 | Motor low-side MOSFET driver PWM, 500 Hz |
| GPIO10 | Heater low-side MOSFET driver PWM, 1 kHz |
| GPIO0 | KY-040 encoder CLK |
| GPIO1 | KY-040 encoder DT |
| GPIO4 | KY-040 encoder switch |
| GPIO5 | I2C SDA |
| GPIO6 | I2C SCL |

7 GPIOs used; GPIO7, GPIO20 and GPIO21 remain available (20/21 also UART). Leave boot strapping pins GPIO2, GPIO8 and GPIO9 alone. GPIO18/19 are native USB. Verify your exact Super Mini board revision and labels. All logic is 3.3 V, not 5 V.

## Analog inputs

The proposed board uses one small ADS1115 ADC shared with the OLED on I2C. This is a hardware change, not a second MCU. It retains the original 10 kOhm series resistor and 100 kOhm NTC / 3950 K beta. At 25 C the original divider would give about 3.0 V on a 3.3 V supply, exceeding the C3 ADC's documented calibrated 2.5 V range. An external ADC avoids saturation without changing the existing divider. A native ADC alternative is possible with a redesigned analog front end, but is not implemented here.

Connect ADS1115 VDD to 3.3 V, GND to common ground, ADDR to GND (0x48), SDA/SCL to GPIO5/6. OLED I2C on the same bus; pull-ups must go to 3.3 V only. Keep the 3.3 V rail and all ADC inputs within ADS1115 supply limits.

| ADS1115 input | Connection |
|---|---|
| AIN0 | NTC divider midpoint: 3.3 V -> original 10 kOhm resistor -> AIN0 -> original NTC -> GND |
| AIN1 | Same 3.3 V rail that excites the divider |
| AIN2, AIN3 | Spare |

No potentiometer is used. Keep analog leads away from motor/heater switching currents. The ADC uses its internal reference with +/-4.096 V full-scale (125 uV/count), not a 4.096 V input allowance when powered at 3.3 V. Measuring the excitation and NTC voltages lets the code calculate R = 10000 * Vntc / (Vrail - Vntc). Original beta, nominal resistance, nominal temperature, smoothing factor and PID gains are unchanged. Recheck actual readings with an independent thermometer; the original AVR calibration is not proof of ESP32 accuracy.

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
3. Disconnect motor and heater power, verify compilation, upload and check USB serial at 115200 baud. Serial prints raw/filtered temperature, NTC resistance and voltage, rail voltage, target, motor speed command, PWM duty and faults.
4. Verify temperature at multiple known temperatures, check short/open sensor shutdown, confirm MOSFET gates are low during reset, test the motor PWM using a dummy load and verify independent physical shutdowns.
5. Heater output is deliberately locked by `HEATER_COMMISSIONED = false` in the sketch. Only set it to true after physical verification of the full temperature measurement and protection chain. The retained PID gains are starting values; actual hotend response must be verified before use. Verify PWM switching losses, motor current and temperature on the physical machine.

## References

- Espressif C3 ADC: https://docs.espressif.com/projects/esp-idf/en/stable/esp32c3/api-reference/peripherals/adc.html
- ESP32 Arduino LEDC: https://docs.espressif.com/projects/arduino-esp32/en/latest/api/ledc.html
- C3 GPIO constraints: https://docs.espressif.com/projects/esp-idf/en/stable/esp32c3/api-reference/peripherals/gpio.html
- ADS1115: https://www.ti.com/product/ADS1115

No physical test has been performed. The pin assignment, ADC hardware and PWM frequencies are proposed design decisions, not measurements of the existing hardware.
