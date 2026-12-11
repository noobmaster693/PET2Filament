# Dependency audit (2026-12-11)

| Recovered dependency | Upstream | Selected version / decision |
|---|---|---|
| ss_oled 4.3.1 | https://github.com/bitbank2/ss_oled | Replaced with OneBitDisplay 3.0.0 (latest release found; released 2025-10-14). C API verified at tag 3.0.0. |
| BitBang_I2C 2.2.1 | https://github.com/bitbank2/BitBang_I2C | 2.2.2, pinned commit 4bca3bd8a0c4cd63f7e69a69ad6036b2f37cdb94 (upstream version not available through Library Manager). Required by OneBitDisplay. |
| PID 1.2.0 | https://github.com/br3ttb/Arduino-PID-Library | Upstream 1.2.1, commit 524a4268fc01e6ea397e7fc5b5d820741e9b662f. Gains preserved; not yet hardware validated. |
| TimerOne 1.1.1 | https://github.com/PaulStoffregen/TimerOne | Upstream 1.2, commit 953f2407e313c1866509c1fddff98630071fa3b3. Timer1 drives encoder only. |
| ClickEncoder (unversioned) | https://github.com/0xPIT/encoder | Pinned upstream commit 25bf194ddf88131f6f62a370527e0e7da2c5197d. Older AVR project, retained to preserve UI behavior. |
| NTC_Thermistor 1.0 / 2.1.0 | https://github.com/YuriiSalimov/NTC_Thermistor and https://github.com/bobwolff68/NTC_Thermistor | Replaced with explicit recovered formula and smoothing. The fork contains an unguarded ESP32-specific ADC function. |
| SmoothThermistor 1.3.0 | https://github.com/giannivh/SmoothThermistor | Not installed: conflicting name with the NTC library. |
| PID AutoTune | https://github.com/br3ttb/Arduino-PID-AutoTune-Library | Historical calibration only; not required for active firmware. No new tuning run. |

OneBitDisplay replaces the older ss_oled calls (SSOLED -> OBDISP, oledInit -> obdI2CInit, oledFill -> obdFill, oledWriteString -> obdWriteString). Version 3.0.0 header and metadata were checked directly. PID and TimerOne version numbers come from upstream library.properties; these may be newer than their Arduino Library Manager releases, so source revisions are pinned instead of asking the manager for unlisted releases.

The firmware is derived from the recovered 2025-04-14 separate motor and heater sketches. The earlier combined sketch is obsolete for this two-Arduino design. Other libraries in the original Arduino ZIP (e.g. car display libraries) are not firmware dependencies. No CAD or unrelated files are included here.

Original heater algorithm attributed to Victor Chew's Apache-2.0 filament-joiner project (https://github.com/victor-chew/filament-joiner). See the upstream license in licenses/. Library licenses remain with their upstream packages.

## ESP32-C3 migration

The active ESP32-C3 sketch uses the same pinned OneBitDisplay, BitBang_I2C and PID libraries, with Espressif Arduino core 3.3.13. Native LEDC PWM and GPIO interrupts replace TimerOne and ClickEncoder, which are required only by the legacy AVR build. Thermistor measurement uses the ESP32 core's internal ADC1 with calibrated analogReadMilliVolts and reversible GPIO excitation. No external ADC or ADC library. There is one motor PWM output, no L298N and no potentiometer. See [ESP32-C3 guide](ESP32C3.md).
