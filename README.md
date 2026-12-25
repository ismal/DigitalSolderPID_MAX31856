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
- Firmware updates over WiFi from the web page (OTA), with automatic return to
  the old firmware if the new one crashes
- Thermocouple input through a MAX31856 (type E selected in the sketch)
- 128×64 SSD1306 OLED: large tip temperature, setpoint, heater-demand bar,
  cold-junction temperature and a "ready" indicator
- Rotary encoder to set the temperature, push button for quick steps and OFF
- Automatic standby (150 °C) after 15 minutes without input, heater off
  after a further 30 minutes
- Setpoint (0–480 °C) saved in flash. **At a normal power-up the station
  resumes heating to it**; see [Restart behaviour](#restart-behaviour)
- Safety:
  - heater off on any thermocouple fault (open circuit, out of range, missing
    MAX31856 chip, lost configuration); after 5 s, or three errors within a
    minute, it stays off until you touch a control
  - latching over-temperature cutoff at 530 °C
  - thermal-runaway detection: a fault latches if the tip does not warm up
    near full power for 20 s, or stays far too cold for the power it gets
    (checked every 60 s, at any setpoint and gains)
  - stuck-heater detection: a fault latches if the tip gets hotter while the
    output is 0 (shorted triac). The firmware cannot cut the power then:
    unplug the station
  - watchdog reset if the firmware hangs, and the heater stops by itself if
    the main loop stalls for more than 0.5 s; the web server runs in its own
    task, so a slow browser cannot stall it
- Optional mode for tips whose thermocouple is wired in series with the heater

## Controls

| Input | Action |
|---|---|
| Turn encoder | Setpoint ± 5 °C |
| Short press | Setpoint + 50 °C |
| Long press (1 s) | Heater OFF (setpoint 0), clears a latched fault |
| Turn or short press in standby / auto-off | Wake up and return to the previous setpoint |
| Turn or short press during autotune | Cancel autotune, setpoint unchanged |

In standby and auto-off the OLED keeps showing the tip temperature while the
tip is hot (with `zzz` or `HOT`); once it is below 50 °C, auto-off shows `OFF`.

### Restart behaviour

- After a normal power-up the station heats to the saved setpoint. Set
  `HEAT_ON_POWER_UP` to 0 in the sketch to always start with the heater off.
- It starts with the heater **off** and waits for an input if it was in standby
  or auto-off when the power went, or after a crash, watchdog or brownout reset.
- A latched fault is stored in flash. It survives a restart and is only cleared
  with a long press.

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

The pin numbers suit an **ESP32-C3** or **ESP32-S3**. They do not work on the
original ESP32, where GPIO 7–10 belong to the flash chip and 1 and 3 to the
serial port. Some of these pins are strapping pins (C3: GPIO 2, 8, 9; S3: GPIO 0
and 3): a button or encoder contact that is closed during a reset can stop the
board from starting. If that happens, turn the knob one click or release the
button and reset again.

The pulse timing and the thermocouple filter are made for 50 Hz mains.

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
While nobody is connected to it, it looks for your network again every minute.
Leave `WIFI_SSID` empty to always use the access point. Without a `secrets.h` the sketch builds without
WiFi.

<img src="media/web-interface.png" width="700" alt="Web interface: tip temperature, live chart of temperature, setpoint and heater output, setpoint and PID gain controls, autotune suggestions, firmware update, event log">

*Screenshot with simulated data: heat-up to 350 °C, a few soldered joints
(the dips), 380 °C, then an autotune run (the swings at the right) with its
suggested gains.*

The page shows the tip temperature, setpoint, heater output and fault status,
a 10-minute chart and the event log, updated every second. You can set the
temperature, switch the heater off, and change the PID gains (saved in the
station). A latched fault can only be cleared with a long press on the station
itself, not from the web. The web login is not encrypted, so use the interface
on a trusted network only. The server handles one browser connection at a time;
on a weak signal it can take several seconds to respond, so the real OFF switch
is the long press on the station.

### Firmware update over WiFi

The first upload has to go over USB, with a partition scheme that has OTA. The
default one works; **Minimal SPIFFS (1.9MB APP with OTA)** leaves more room.
*Huge APP* has no OTA. After that:

1. In the Arduino IDE choose **Sketch → Export Compiled Binary**, with the same
   board and partition scheme as before.
2. On the web page, under **Firmware update**, choose the file ending in
   `.ino.bin` from the `build` folder in the sketch folder (not the `merged`,
   `bootloader` or `partitions` file) and click **Upload**.
3. The station switches the heater off, installs the file, restarts and stays
   off until you press **Heat up** on the page or touch a control on the station.
   "Running" on the page shows the build time.

If the upload is interrupted, the old firmware keeps running. If the new
firmware crashes before it has run for 20 s and is reachable over WiFi, the next
restart brings the old one back, so leave the station on for a minute after an
update. If an update ever goes wrong, USB always works.

The `.bin` file contains your WiFi and web passwords: do not share it. The
`build` folder is in `.gitignore`.

### PID autotune

The **Start autotune** button tunes the PID at the current setpoint (at least
100 °C) with the relay method. Tune at the temperature you normally solder at:

1. The heater is switched fully on below the setpoint and fully off above it
   (±1 °C), so the temperature swings around the setpoint.
2. After one start-up cycle, three swings are measured: their period *Pu* and
   amplitude *a* give the ultimate gain *Ku* = 4·50 % / (π·*a*).
3. The heater-on fraction *D* of each swing corrects *Pu* for the derivative
   gain. The tip heats much faster than it cools, which would otherwise make
   Kd far too large, especially at low temperatures.
4. The page then suggests three gain sets: **gentle**, **medium** and
   **fast**. Click **Use** to copy one into the Kp/Ki/Kd fields, then
   **Apply & save**.

It usually takes 2–5 minutes. Turning the knob, pressing the button, changing
the setpoint or any fault cancels it (knob and button leave the setpoint as it
was); it also stops after 10 minutes or if the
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
the station then holds 200 °C and reports READY. It was taken with an older
firmware version: the output spikes with small temperature dips came from
heater pulses that were lost at some mains phases, which has been fixed, and the
current version suggests a smaller Kd.*

## Building

Arduino IDE with the Arduino-ESP32 core **3.0 or newer** (tested with 4.0.0)
and these libraries:

- Adafruit SSD1306
- Adafruit GFX Library
- Adafruit MAX31856 library
- Adafruit BusIO

Open `DigitalSolderPID_MAX31856_Claude.ino`, select your ESP32-C3 or ESP32-S3 board and upload.
With WiFi enabled the firmware uses about 94% of the default 1.2 MB app
partition; select **Tools → Partition Scheme → Minimal SPIFFS (1.9MB APP with
OTA)** for more headroom.
Set the thermocouple type in the sketch to match your tip before first use.

## Safety

This project switches mains-powered heating equipment. Build and use it at your
own risk, and never leave the station unattended while it is heating.

## License

Released under the [MIT License](LICENSE).
