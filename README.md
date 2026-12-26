# Desk Police

A wearable that tells you when you're slouching or sitting too close to your screen.

![The wearable, powered on](images/wearable.jpg)

## How it works

**Posture.** The IMU learns your good posture over 3 seconds, then measures how far you tilt from it. Past 10°, a timer starts:

| Time past 10° | Light | Buzzer |
| --- | --- | --- |
| Under 2 s | Green | Off |
| 2 to 3.6 s | Yellow | Off |
| Over 3.6 s | Red | On |

**Screen distance.** The distance sensor checks how far you are from the screen every half second. The OLED shows SAFE, WARNING! or TOO CLOSE. You pick a mode with the buttons:

| Button | Mode | Minimum distance |
| --- | --- | --- |
| A | Phone | 355 mm |
| B | Computer | 559 mm |
| C | TV | 1.35 x the screen's diagonal |

The buzzer is quiet when one thing is wrong and louder when both are. The baseline and mode are saved to flash, so they survive a restart.

**Live plots.** The board sends readings over USB serial, and a Python script plots the last 60 seconds as they come in. When you close the window, it saves a graph of the whole session with your time in each zone and your longest bad streak.

![Live plots of tilt and eye distance](images/live-plot.png)

The tilt zones are now under 10°, 10° to 23°, and over 23°. This screenshot was taken with earlier limits of 15° and 30°.

## Hardware

- Adafruit Feather ESP32 V2, using its onboard NeoPixel as the status light
- BNO085 IMU
- VL53L0X time-of-flight distance sensor
- SH1107 128x64 OLED FeatherWing (buttons A, B and C)
- Buzzer
- LiPo battery
- 3D-printed mounts

![Parts laid out on a table](images/parts.jpg)

## Mounts

I went through 4+ versions of the 3D-printed mounts that hold the electronics. The final STEP files are in `cad/`:

- `imu-housing.step`
- `esp32-mount.step`
- `distance-sensor-mount.step`
- `oled-screen-mount.step`

![The four mounts in CAD](images/cad-mounts.jpg)

## Running the firmware

1. Open `firmware/desk_police/desk_police.ino` in the Arduino IDE with the ESP32 board package installed (version 3 or newer).
2. Install these libraries: Adafruit VL53L0X, Adafruit GFX, Adafruit SH110X, Adafruit BNO08x and Adafruit NeoPixel.
3. Upload it, then hold still in good posture for 3 seconds while the light is blue.
4. Press A, B or C to pick a mode. For TV mode, send `t` in the Serial Monitor at 115200 baud first and enter the screen size.

## Running the live plots

1. Install the requirements: `pip install -r python/requirements.txt`
2. Set `PORT` at the top of `python/posture_monitor.py` to your board's port (`COM3` by default).
3. Close the Serial Monitor, then run `python python/posture_monitor.py`.

Session graphs are saved to a `PostureGraphs` folder on your desktop. The distance zones are set for computer mode.

### Serial output

| Line | Meaning |
| --- | --- |
| `P,<ms>,<degrees>` | Tilt from your baseline |
| `D,<ms>,<mm>` | Distance to the screen |

## What's in this repo

| Folder | Contents |
| --- | --- |
| `firmware/` | C++ code for the ESP32 |
| `python/` | Live plotting script |
| `cad/` | STEP files for the printed mounts |
| `images/` | Photos and screenshots |

## Author

Srijan Singh, mechanical engineering at Columbia University. [LinkedIn](https://www.linkedin.com/in/srijan-singh-k)
