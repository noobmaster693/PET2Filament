# PET2Filament

PET bottle recycling machine designed to turn discarded PET bottles into 1.75 mm 3D-printing filament.

## Current development target

One **ESP32-C3 Super Mini**, one fixed-direction DC motor controlled by a MOSFET, one hotend heater controlled by a separate MOSFET, one OLED, and one rotary encoder for both temperature and motor speed. No L298N, second motor, or potentiometer is required. Wi-Fi control is a future option, not implemented.

[Active firmware](firmware/esp32c3_controller/esp32c3_controller.ino) | [Wiring and installation](docs/ESP32C3.md) | [Calibration](docs/CALIBRATION.md) | [Dependency audit](docs/DEPENDENCIES.md) | [Builds](../../actions)

### User interface

- Turn: adjust the selected temperature (5 C steps) or motor speed (1% PWM steps).
- Short click: switch between temperature and motor speed.
- Hold for at least 600 ms and release: start/stop the selected output.
- Both outputs are off and targets are zero at power-up. The display indicates the selected parameter and on/off state. Selecting the other parameter does not stop the first.

- Optional active-low PET runout sensor: stops both outputs after 100 ms of confirmed runout. Unplugged sensor permits normal operation; reconnecting or clearing runout never restarts outputs automatically.

### Hardware

Eleven GPIOs are assigned (ten without the optional sensor): GPIO7 motor PWM, GPIO10 heater PWM, GPIO3/1 encoder A/B, GPIO4 encoder switch, GPIO5/6 I2C SDA/SCL, GPIO0 internal ADC1, GPIO20/21 divider excitation, GPIO2 optional runout sensor. The original 3950 K beta, 100 kOhm thermistor and 10 kOhm reference resistor are retained, with reversible GPIO excitation to keep the selected ADC voltage in range. No external ADC or potentiometer is used. All logic is 3.3 V. See the [complete wiring guide](docs/ESP32C3.md).

The original PID gains (24.27, 1.50, 97.83) and exponential smoothing factor (5) remain starting values. Hardware validation and temperature comparison are required after changing the ADC and MCU. Firmware is deliberately shipped with heater commissioning disabled; do not enable heating until wiring, sensor readings, independent thermal protection, MOSFET ratings and physical shutdown have been verified. This is not a production-ready heater controller.

### Build

Install Espressif Arduino core 3.3.13, select ESP32C3 Dev Module, enable USB CDC On Boot, and install the pinned OneBitDisplay, BitBang_I2C and PID libraries from the [wiring and installation guide](docs/ESP32C3.md). The ESP32 GitHub Actions build checks the new target independently of the older AVR firmware.

## Legacy AVR design

The earlier two-Arduino sketches remain as a fallback and historical reference. The original motor sketch mistakenly contained two motor channels; the legacy sketch now uses only L298N channel A. See [legacy AVR instructions](docs/LEGACY_AVR.md). These do not describe the new hardware.

## Provenance

Heater logic adapted from Victor Chew's [filament-joiner](https://github.com/victor-chew/filament-joiner), Apache-2.0; see [upstream license](licenses/filament-joiner-Apache-2.0.txt). Original hardware and historical source are preserved in the consolidated archive.
