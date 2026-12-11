# PET2Filament

PET bottle recycling machine designed to turn discarded PET bottles into 1.75 mm 3D-printing filament.

## Firmware

Legacy design: two independent Arduinos. Flash separately. The active design is now the ESP32-C3; this document is historical fallback only.

| Board | Sketch | Function |
|---|---|---|
| Motor Arduino | [motor_controller.ino](../firmware/motor_controller/motor_controller.ino) | One L298N motor channel, potentiometer speed control |
| Heater Arduino | [heater_controller.ino](../firmware/heater_controller/heater_controller.ino) | NTC thermistor, PID, heater MOSFET, OLED, rotary encoder |

Restored from 14 April 2025 source, with the erroneous second motor channel removed. The build target is Arduino Uno (ATmega328P, 5 V, 10-bit ADC) as a working assumption; the exact physical board model must be confirmed. A classic ATmega328P Nano uses the same listed pin numbers, but its upload bootloader may differ. No other board has been validated.

## Wiring recovered from the sketches

These are logic pin assignments, not a verified power schematic.

### Motor Arduino

| Arduino | L298N / input |
|---|---|
| D6 | IN1 |
| D7 | IN2 |
| D10 (PWM) | ENA |
| A0 | Potentiometer wiper |

Set the potentiometer to zero before powering. Remove the ENA jumper when using PWM input; leave unused channel B disabled. Use an appropriately rated external motor supply and common signal ground. Do not power motors from Arduino I/O. Serial monitor: 9600 baud; RPM is an estimate based on PWM, not a tachometer reading.

### Heater Arduino

| Arduino | Peripheral |
|---|---|
| D6 (PWM) | Active-high heater MOSFET driver input |
| A1 | NTC divider midpoint |
| D10 | KY-040 CLK |
| D9 | KY-040 DT |
| D8 | KY-040 SW |
| A4 / SDA | OLED SDA (Uno/classic Nano) |
| A5 / SCL | OLED SCL (Uno/classic Nano) |

Display: 128x64 I2C OLED, auto address detection, 400 kHz as recovered. Use compatible logic voltages. NTC divider: 10 kOhm fixed resistor toward reference supply, 100 kOhm NTC toward ground, midpoint A1 (verify physically). Heater output is off at boot. Turn the encoder to set the target in 5 C steps; click to enable or disable. Disabling resets the target to zero. Sensor fault or raw temperature >=300 C latches heater off until reset. The original software maximum is not a recommended operating temperature.

## Installation

1. Install Arduino IDE 2 or Arduino CLI and the Arduino AVR Boards core (CI uses 1.8.6).
2. Motor controller requires no third-party libraries.
3. For the heater, install OneBitDisplay 3.0.0 through Library Manager. Install the four pinned GitHub libraries from the ZIP links below. Extract ClickEncoder into the Arduino sketchbook libraries folder if IDE's Add ZIP Library rejects its legacy layout. Remove duplicate copies of these libraries from the sketchbook.
   - [BitBang_I2C 2.2.2 source ZIP](https://github.com/bitbank2/BitBang_I2C/archive/4bca3bd8a0c4cd63f7e69a69ad6036b2f37cdb94.zip)
   - [PID 1.2.1 source ZIP](https://github.com/br3ttb/Arduino-PID-Library/archive/524a4268fc01e6ea397e7fc5b5d820741e9b662f.zip)
   - [TimerOne 1.2 source ZIP](https://github.com/PaulStoffregen/TimerOne/archive/953f2407e313c1866509c1fddff98630071fa3b3.zip)
   - [ClickEncoder source ZIP](https://github.com/0xPIT/encoder/archive/25bf194ddf88131f6f62a370527e0e7da2c5197d.zip)
4. Open each sketch independently, select the correct board and port, Verify, then upload with the motor and heater power disconnected.
5. For temperature verification, use the [read-only calibration utility](../firmware/calibration/thermistor_readout/thermistor_readout.ino) at 115200 baud. Reflash the heater controller afterward.

[Calibration and recovered coefficients](CALIBRATION.md) | [Dependency audit](DEPENDENCIES.md) | [Builds](../../actions)

## Commissioning and safety

Development firmware, not yet validated on the physical machine. Do not energize the heater until:
- The actual wiring, supply ratings, MOSFET polarity, external gate pulldown, fusing, independent thermal cutoff and emergency power disconnect are checked.
- The thermistor reading is compared against an independent instrument at ambient and relevant temperatures; verify that disconnect/short leaves the output low.
- The PWM and switch/encoder behavior are checked with a meter or dummy load.
- The hotend is correctly rated for the intended temperature and securely mounted.

Software fault handling is not a substitute for independent overtemperature protection; it cannot protect against a stuck MOSFET, a detached but electrically intact sensor, or every firmware hang. Keep the machine attended. Neither filament diameter nor PET process settings have been verified in this restoration.

## Provenance

Heater logic adapted from Victor Chew's [filament-joiner](https://github.com/victor-chew/filament-joiner) (Copyright 2020, Apache-2.0; [upstream license](../licenses/filament-joiner-Apache-2.0.txt)). Original historical firmware, CAD and electronics files remain in the consolidated source archive. Only the active firmware and read-only calibration tool are included here. No new license is asserted for the original machine design.
