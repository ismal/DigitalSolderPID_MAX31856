# StarTec ST-801 – digital PID soldering station

A digital controller for the **StarTec ST-801** soldering station. The original
analog temperature control is replaced by an ESP32 running a PID loop: a
MAX31856 thermocouple amplifier reads the tip, an SSD1306 OLED shows the
temperature, and a rotary encoder sets the target.

| Prototype inside the ST-801 | OLED fitted to the front panel |
|:---:|:---:|
| <img src="media/st801-heatup.gif" width="370" alt="Opened ST-801 with the ESP32 controller, OLED and rotary encoder, tip heating up to the setpoint"> | <img src="media/st801-front-panel.gif" width="370" alt="StarTec ST-801 front panel with the OLED display reaching and holding the setpoint"> |

## Features

- PID temperature control; the heater output is decided once per mains cycle
  by a hardware timer, so the heater pulses are spread evenly
- Web interface over WiFi: live temperature chart, event log, setpoint,
  PID gains and a one-click PID autotune, password protected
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
  - watchdog reset if the firmware hangs, and the heater stops by itself if
    the main loop stalls for more than 0.5 s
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
| Heater driver output (MOC3041 LED, about 15 mA) | 10 |

The ST-801 heater runs on the 24 V AC secondary of its transformer through a
series diode (positive half-waves only) and a BT137 triac. The triac is fired
by a MOC3041 zero-crossing optotriac, which the ESP32 now drives in place of
the original LM358 comparator. Because the MOC3041 only switches at a
zero-crossing, the firmware decides per 20 ms mains cycle whether that cycle's
pulse reaches the heater (pulse-density modulation from a hardware timer).

Fit a pull-down resistor on the heater driver input so the heater stays off
while the ESP32 is resetting or being flashed.

## Web interface

1. Copy `secrets.example.h` to `secrets.h` in the sketch folder.
2. Fill in your WiFi network, an access-point password and a web login.
   `secrets.h` is in `.gitignore`, so it never ends up on GitHub.
3. Upload. Once connected, the OLED shows the IP address in large text for
   10 s; the station is also reachable at `http://st801.local`.

If the station cannot join your network within 20 s after power-up, it starts
its own access point `st801` (password `AP_PASSWORD`) at `http://192.168.4.1`
until the next power cycle. Without a `secrets.h` the sketch builds without
WiFi.

<img src="media/web-interface.png" width="700" alt="Web interface: tip temperature, live chart of temperature, setpoint and heater output, setpoint and PID gain controls, event log">

*Screenshot with simulated data: heat-up to 350 °C, a few soldered joints
(the dips), 380 °C, then an autotune run (the swings at the right) with its
suggested gains.*

The page shows the tip temperature, setpoint, heater output and fault status,
a 10-minute chart and the event log, updated every second. You can set the
temperature, switch the heater off, and change the PID gains (saved in the
station). A latched fault can only be cleared with a long press on the station
itself, not from the web.

### PID autotune

The **Start autotune** button tunes the PID at the current setpoint (at least
100 °C) with the relay method:

1. The heater is switched fully on below the setpoint and fully off above it
   (±1 °C), so the temperature swings around the setpoint.
2. After one start-up cycle, three swings are measured: their period *Pu* and
   amplitude *a* give the ultimate gain *Ku* = 4·50 % / (π·*a*).
3. The page then suggests three gain sets: **gentle**, **medium** and
   **fast**. Click **Use** to copy one into the Kp/Ki/Kd fields, then
   **Apply & save**.

It usually takes 2–5 minutes. Turning the knob, pressing the button, changing
the setpoint or any fault cancels it; it also stops after 10 minutes or if the
temperature overshoots the setpoint by more than 40 °C. The OLED shows
`TUNE` and the number of measured swings while it runs.

To check the result, heat up from cold and solder a large joint while
watching the chart: little overshoot, a steady hold, and a quick recovery
after the dip are what you want.

#### Autotune on the real station

<img src="media/autotune-real.png" width="700" alt="Web interface on the real ST-801: autotune runs at 100 °C and 200 °C, then a steady hold at 200 °C with the suggested medium gains">

*Screenshot from the ST-801 itself. The zig-zags at 100 °C and 200 °C are
autotune runs. At 200 °C it measured Ku 14.2, Pu 8.9 s and a swing of
±4.5 °C; with the suggested "medium" gains (Kp 4.69, Ki 1.05, Kd 13.9)
the station then holds 200 °C steadily and reports READY.*

## Building

Arduino IDE with the Arduino-ESP32 core and these libraries:

- Adafruit SSD1306
- Adafruit GFX Library
- Adafruit MAX31856 library
- Adafruit BusIO

Open `DigitalSolderPID_MAX31856_Claude.ino`, select your ESP32 board and upload.
With WiFi enabled the firmware uses about 92% of the default 1.2 MB app
partition; select **Tools → Partition Scheme → Huge APP** for more headroom.
Set the thermocouple type in the sketch to match your tip before first use.

## Safety

This project switches mains-powered heating equipment. Build and use it at your
own risk, and never leave the station unattended while it is heating.

## License

Released under the [MIT License](LICENSE).
