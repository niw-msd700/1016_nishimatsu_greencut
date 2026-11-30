# GREENCUT

Firmware and PC tools for the GREENCUT robot: a crawler robot that polishes
concrete floors. The polisher hangs at the end of an arm that can turn left and
right. A LINAK cylinder raises the polisher or lowers it onto the floor.

- **Robot controller:** Arduino Mega 2560
- **Remote control:** RC transmitter (SBUS)
- **PC control:** USB serial, so you can drive the robot from Python or ROS 2

```
GREENCUT/
├── src/main.cpp             Robot firmware (main program)
├── src/BumperSensor.cpp     Bumper sensor around the polisher
├── include/BumperSensor.h
├── platformio.ini           Build settings (board, libraries, serial speed)
├── docs/PROTOCOL.md         PC ⇄ robot serial protocol (English)
├── docs/PROTOCOL_ja.md      Same, in Japanese
└── pc/                      PC tools (Python)
    ├── greencut_link.py     Library to talk to the robot
    ├── example_control.py   Short example: read data and drive the robot
    ├── serial_test.py       Guided test of every function on the real robot
    ├── speed_test.py        Measures arm and crawler speeds
    ├── twin_server.py       Starts the digital twin (live 3D dashboard)
    └── twin/                Digital twin web page
```

---

## 1. Upload the firmware

The firmware is built with **PlatformIO**. It is still normal Arduino code; only
the build tool is different from the Arduino IDE.

**Option A: VS Code (easiest)**

1. Install [VS Code](https://code.visualstudio.com/) and the **PlatformIO IDE** extension.
2. Open the `GREENCUT` folder.
3. Connect the Arduino Mega with USB.
4. Click **✓** (build) and then **→** (upload) in the bottom bar.

**Option B: Terminal**

```bash
pip install platformio
cd GREENCUT
pio run -t upload        # build and upload
pio device monitor       # serial monitor (250000 baud)
```

PlatformIO downloads the SBUS library by itself, so there is nothing else to install.

---

## 2. Operating modes

Switch **CH8** on the RC transmitter decides who controls the robot.

| Mode | When | Who controls the robot |
|---|---|---|
| `MANUAL` | CH8 up | RC transmitter. PC commands are ignored. |
| `AUTO` | CH8 down | PC, over USB serial |
| `SAFE` | RC transmitter off or out of range | Nobody. Everything stops. |

The PC can never switch to AUTO by itself. To take control back, flip CH8 to MANUAL.

---

## 3. Control the robot from a PC

```bash
pip install pyserial
cd pc
python greencut_link.py /dev/ttyACM0           # print live data from the robot
python example_control.py /dev/ttyACM0         # example: read data and drive
```

Port names: Linux `/dev/ttyACM0`, macOS `/dev/cu.usbmodem...`, Windows `COM3`.

Use `greencut_link.py` in your own program:

```python
import time
from greencut_link import GreencutLink

link = GreencutLink("/dev/ttyACM0")
link.start()             # start reading and resending in the background
time.sleep(3)            # opening the port resets the Arduino (~2 s)

link.drive(0.2, 0.0)     # forward 0.2 m/s (same units as ROS cmd_vel)
link.rotary(60)          # turn the arm left
link.polisher(True)      # start the polisher
print(link.status.get("linak"), link.status.get("polA"))

link.stop()              # stop everything and close the port
```

The library takes care of the protocol rules: the checksum on every command, and
resending all values every 100 ms. If no command arrives for 300 ms, the robot
stops by itself.

All commands and data fields are described in **[docs/PROTOCOL.md](docs/PROTOCOL.md)**
(Japanese: [docs/PROTOCOL_ja.md](docs/PROTOCOL_ja.md)).

**Commands (PC → robot):**

| Command | What it does |
|---|---|
| `@T vx wz` | Drive: forward speed in m/s (max ±0.46), turn speed in rad/s (max ±1.53, left = +) |
| `@R value` | Arm rotation: `-100…100` (+ = left, between −30 and 30 = stop) |
| `@L value` | Cylinder: `1` = polisher down, `-1` = polisher up, `0` = stop |
| `@P value` | Polisher: `1` = on, `0` = off |
| `@E value` | Emergency output: `1` = active |

**Data (robot → PC):** one `@status` line, 25 times per second, with the mode,
motor speeds, arm encoder and limit switches, cylinder position, polisher
current and inverter state, battery voltages and the bumper.

---

## 4. Digital twin (live dashboard)

A web page that shows the robot in 3D with all its live data. Japanese by
default, with a button to switch to English.

```bash
cd pc
python twin_server.py /dev/ttyACM0     # with the robot
python twin_server.py --demo           # without the robot (simulated data)
```

The browser opens at <http://localhost:8000>. Click a part of the robot or a
card to see its details.

Only one program can use the serial port at a time. Close the Serial Monitor
before starting the twin.

---

## 5. Test tools

| Script | Use |
|---|---|
| `pc/serial_test.py PORT` | Guided test of every function (drive, arm, cylinder, polisher, limit switches, link quality). Asks you to confirm what you see and saves a log. |
| `pc/speed_test.py PORT` | Measures the arm speed in °/s at each `@R` level, and the lowest crawler speed that still moves. |

Lift the robot so the crawlers are off the floor before running a test, and keep
the RC transmitter in your hand.

---

## 6. Hardware overview

| Part | Connection |
|---|---|
| Crawler motors (2 × BLV drivers) | RS-485 Modbus on Serial2, DE/RE pin 42 |
| Polisher inverter (Yaskawa GA500) | RS-485 Modbus on Serial3 (TX 14 / RX 15), DE/RE pin 43, 115200 8E1, slave 3 |
| RC receiver (SBUS) | Serial1 (RX 19) |
| Arm rotary motor | Direction pins 30 / 31, PWM pin 4 |
| Arm encoder | A = 2, B = 3, Z = 18 |
| Arm limit switches | Left A15, right A14 (LOW = hit) |
| LINAK cylinder | Extend 36, retract 39, position A13, end signals 44 / 45 |
| Polisher run signals | 46, 48 |
| Bumper sensor | D10 (LOW = contact) |
| Emergency output | 35 |
| Battery voltage | Top A0, bottom A1 |

Note: the 24 V ground must be connected to the 5 V ground, otherwise the
analog readings (battery, cylinder position) are wrong.

---

## 7. Robot dimensions used in the code

| Value | Size |
|---|---|
| Wheel diameter, including the track | 231 mm |
| Distance between the two crawlers (center to center) | 601 mm |
| Gear ratio | 100 : 1 |
| Maximum motor speed | 3800 rpm (0.46 m/s) |
| Arm range between the limit switches | about 30° left and 30° right (estimate, not yet measured) |
