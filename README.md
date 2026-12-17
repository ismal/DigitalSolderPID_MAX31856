# StarTec ST-801 – digital PID soldering station

A digital controller for the **StarTec ST-801** soldering station. The original
analog temperature control is replaced by an ESP32 running a PID loop: a
MAX31856 thermocouple amplifier reads the tip, an SSD1306 OLED shows the
temperature, and a rotary encoder sets the target.

| Prototype inside the ST-801 | OLED fitted to the front panel |
|:---:|:---:|
| <img src="media/st801-heatup.gif" width="420" alt="Opened ST-801 with the ESP32 controller, OLED and rotary encoder, tip heating up to the setpoint"> | <img src="media/st801-front-panel.gif" width="420" alt="StarTec ST-801 front panel with the OLED display reaching and holding the setpoint"> |

## Features

- PID temperature control with a time-proportional heater output
- Thermocouple input through a MAX31856 (type E selected in the sketch)
- 128×64 SSD1306 OLED: large tip temperature, setpoint, heater-demand bar,
  cold-junction temperature and a "ready" indicator
- Rotary encoder to set the temperature, push button for quick steps and OFF
- Automatic standby (150 °C) after 15 minutes without input, heater off
  after a further 30 minutes
- Setpoint (0–480 °C) saved in flash, restored at power-up
- Safety:
  - heater off on any thermocouple fault (open circuit, out of range, missing
    MAX31856 chip)
  - latching over-temperature cutoff at 530 °C
  - thermal-runaway detection: a fault latches if the heater runs near full
    power and the tip does not warm up
  - watchdog reset if the firmware hangs
- Optional mode for tips whose thermocouple is wired in series with the heater

## Controls

| Input | Action |
|---|---|
| Turn encoder | Setpoint ± 5 °C |
| Short press | Setpoint + 50 °C |
| Long press (1 s) | Heater OFF (setpoint 0), clears a latched fault |
| Any input in standby / auto-off | Wake up and return to the previous setpoint |

## Hardware

| Function | ESP32 GPIO |
|---|---|
| OLED SDA / SCL (I²C, 0x3C) | 8 / 9 |
| Encoder A / B | 0 / 1 |
| Push button (to GND) | 2 |
| MAX31856 SDI / CLK / SDO / CS | 3 / 4 / 5 / 7 |
| Heater driver output | 10 |

Fit a pull-down resistor on the heater driver input (MOSFET gate or SSR) so
the heater stays off while the ESP32 is resetting or being flashed.

## Building

Arduino IDE with the Arduino-ESP32 core and these libraries:

- Adafruit SSD1306
- Adafruit GFX Library
- Adafruit MAX31856 library
- Adafruit BusIO

Open `DigitalSolderPID_MAX31856_Claude.ino`, select your ESP32 board and upload.
Set the thermocouple type in the sketch to match your tip before first use.

## Safety

This project switches mains-powered heating equipment. Build and use it at your
own risk, and never leave the station unattended while it is heating.

## License

Released under the [MIT License](LICENSE).
