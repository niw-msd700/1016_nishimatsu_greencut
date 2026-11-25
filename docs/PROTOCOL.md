# GREENCUT robot ⇄ PC serial protocol (v2)

The Arduino Mega talks to the PC over its USB serial port: **250000 baud, 8N1** (exact on the 16 MHz Mega; 230400 is 3.5 % off and garbles commands).
Every message is one text line ending with `\n`. You can type commands directly
in the Arduino Serial Monitor (set line ending to "Newline").

## Modes

The **RC transmitter decides the mode** with switch **CH8**. The PC can never
take control by itself.

| Mode | When | Who drives |
|---|---|---|
| `MANUAL` | CH8 high | RC transmitter. PC commands are ignored. |
| `AUTO` | CH8 low | PC, with the commands below. |
| `SAFE` | RC not connected (or lost while in MANUAL) | Nobody. Everything stopped. |

**Watchdog (AUTO):** the PC must send **at least one command every 300 ms**
(any command counts — `@T 0 0` is fine when standing still). If nothing
arrives for 300 ms, the robot brakes, stops all tools, activates the
emergency output, and **resets every value below to its default**. After
reconnecting, the PC must send the values it wants again.

## Commands (PC → robot)

| Command | Meaning | Values | Default |
|---|---|---|---|
| `@T vx wz` | Drive (same as ROS `cmd_vel`) | `vx` forward speed in **m/s** (max ±0.46), `wz` turn speed in **rad/s** (max ±1.53). `vx > 0` = forward, `wz > 0` = turn left (counter-clockwise, seen from above). | `0 0` |
| `@R value` | Rotary unit | `-100 … 100`. Positive = arm turns left (counter-clockwise seen from above), negative = arm turns right, `-30 … 30` = stop. The arm turns about ±30° (estimate) between its limit switches. | `0` |
| `@L value` | Linear actuator (cylinder) | `1` = extend, polisher goes down (`linak` increases), `-1` = retract, polisher goes up (`linak` decreases), `0` = stop. | `0` |
| `@P value` | Polisher | `1` = on, `0` = off. | `0` |
| `@E value` | Emergency output | `1` = active, `0` = normal. | `0` |
| `@Z` | Reset encoder count to 0 | – | – |
| `@S hz` | `@status` rate: `1 … 25` Hz (rounded to the 40 ms control tick), `0` = off | | `25` |

Examples:

```
@T 0.2 0        drive forward at 0.2 m/s
@T 0 0.5        turn left in place at 0.5 rad/s
@T 0.3 -0.4     drive forward while turning right
@T 0 0          stop (brakes immediately)
@P 1            polisher on
@R 80           arm turns left
```

Notes:
- Each value stays until it is changed (or until the watchdog resets it).
- The examples are shown without their `*CS` checksum, which every real command needs.
- Values may be separated by spaces or commas (`@T 0.5 0` = `@T,0.5,0`).
- Out-of-range values are clamped.
- The robot ramps speed changes smoothly; `@T 0 0` brakes immediately.
- If `vx` and `wz` together ask a wheel for more than full speed, both
  wheels are slowed by the same factor, so the robot keeps the same curve.
- Conversion uses: drive wheel effective diameter 231 mm, gear ratio 100:1,
  crawler track width 601 mm, max motor speed 3800 rpm. Crawlers skid when
  turning, so the real turn rate may be lower than `wz` until the turn
  factor is calibrated with a spin test.
- **ROS 2 bridge:** ROS only publishes `cmd_vel` when something changes, so
  the bridge must resend the latest `cmd_vel` as `@T` every ~100 ms
  (watchdog above), and send `@T 0 0` if `cmd_vel` stops arriving.
- The rotary unit stops by itself at its limit switches.

### Checksum (required) and resending

Every command must end with `*CS`, where `CS` is the XOR of all characters
between `@` and `*`, as 2 hex digits (e.g. `@T 0.5 0*4F`). Lines without it are
rejected with `@error,checksum required,...`.

Why: the USB serial link damages or loses about 3-4 % of the lines the robot
receives while `@status` is streaming (measured 2026-11-16). Damaged lines are
rejected by the checksum. So that a lost line does not matter, the PC must
**resend every value it wants (`@T`, `@R`, `@L`, `@P`, `@E`) every 100 ms**,
not only when it changes. `pc/greencut_link.py` does exactly this.

```python
def with_checksum(cmd: str) -> str:   # cmd like "@T 0.5 0"
    cs = 0
    for ch in cmd[1:].encode("ascii"):
        cs ^= ch
    return f"{cmd}*{cs:02X}"
```

## Replies (robot → PC)

| Line | When |
|---|---|
| `@boot,GREENCUT,protocol=2` | Once after power-up/reset. |
| `@ok,Z` | After `@Z`. |
| `@error,<reason>,<your line>` | A command was not understood (`unknown command`, `missing value`, `checksum`, `line too long`). |

Lines starting with `[` (e.g. `[BOOT] Robot ready.`) are human-readable logs.
Commands are **not** acknowledged individually — check the status lines instead.

## Status (robot → PC, every 40 ms = 25 Hz)

One line, `@status,key=value,key=value,...` — all values from the same moment:

```
@status,mode=AUTO,rc=1,pc=1,estop=0,tgtL=958,tgtR=-958,cmdL=600,cmdR=-600,rotary=0,linear=1,polisher=1,linak=77.5,limR=0,limL=1,enc=-1234,deg=123.4,rpm=0.0,batT=24.31,batB=24.18,vx=0.152,wz=0.000,polOk=1,polA=0.9,polHz=60.00,polV=198.4,linakRaw=512,endIn=0,endOut=0,polRun=1,polReady=1,polFault=0,polFaultCode=0,polAlarmCode=0,polKW=0.85,polDcV=312,polTemp=38,polHours=1234
```

| Group | Key | Meaning |
|---|---|---|
| State | `mode` | `MANUAL`, `AUTO` or `SAFE` |
| | `rc` | `1` = RC receiver connected |
| | `pc` | `1` = PC command received within the last 300 ms |
| | `estop` | `1` = emergency output active |
| Wheels | `tgtL`, `tgtR` | Target wheel speed, rpm (motor shaft) |
| | `cmdL`, `cmdR` | Wheel speed actually sent this tick, after ramping, rpm |
| | `vx`, `wz` | Robot speed in m/s and rad/s, calculated from `cmdL`/`cmdR` (commanded, not measured — not yet real odometry) |
| Tools | `rotary` | Rotary command applied, % (0 = stopped) |
| | `linear` | Linear actuator command applied: `-1`, `0`, `1` |
| | `polisher` | `1` = polisher running |
| | `linak` | Linear actuator position, mm (0 … 155) |
| | `linakRaw` | Linear actuator position, raw ADC value (0 … 1023), for calibration |
| | `endIn`, `endOut` | `1` = cylinder fully retracted / fully extended (LINAK end-stop signals) |
| Sensors | `limR`, `limL` | `1` = arm turned fully right / fully left (limit switch reached) |
| | `enc` | Encoder count (4000 per revolution), kept across power cycles |
| | `deg` | Encoder angle within one revolution, ° |
| | `rpm` | Encoder speed, rpm |
| | `batT`, `batB` | Battery voltages (top / bottom), V |
| Polisher inverter (GA500) | `polOk` | `1` = GA500 answering. When `0`, the three values below are `0`. |
| | `polA` | Output current, A (0.1 A steps), updated every 200 ms |
| | `polHz` | Output frequency, Hz |
| | `polV` | Output voltage, V |
| | `polKW` | Output power, kW |
| | `polRun` | `1` = inverter running |
| | `polReady` | `1` = inverter ready to run |
| | `polFault` | `1` = inverter stopped by a fault |
| | `polFaultCode` | Current fault code (GA500 U2-01, see table below), `0` = none |
| | `polAlarmCode` | Current minor fault / warning code (GA500 register 007Fh), `0` = none |
| | `polDcV` | DC bus voltage, V |
| | `polTemp` | Heatsink temperature, °C |
| | `polHours` | Inverter cumulative operation time, h |
| Bumper | `bumper` | `1` = bumper switch pressed now (D10 LOW) |
| | `bumpN` | Bumps detected since power-up (debounced, one per contact; wraps at 65535) |

New keys may be added to the end of the line in later versions — parse by key
name, not by position.

Wheel rpm signs follow each motor's mounting (left and right are mirrored):
driving forward shows `cmdL` positive and `cmdR` negative.

### GA500 codes

Values update every 0.2 s (current, frequency, voltage, power, run/fault state)
or every ~0.8 s (DC bus, temperature, codes, hours).

Common `polFaultCode` values: 2 Uv1 DC bus undervoltage, 6 GF ground fault,
7 oC overcurrent, 8 ov overvoltage, 9/10 oH/oH1 heatsink overheat,
11 oL1 motor overload, 12 oL2 drive overload, 13 oL3 overtorque,
27 PF input phase loss, 28 LF output phase loss, 33 CE Modbus communication error.

Common `polAlarmCode` values: 1 Uv undervoltage, 2 ov overvoltage, 3 oH heatsink
overheat, 5 oL3 overtorque, 8 bb baseblock, 20 CE Modbus communication error,
23 oL1 motor overload, 24 oL2 drive overload, 52 HCA high current.

Full lists: GA500 Technical Reference (SIEPC71061752), Table 6.18.

## Reference client

`../pc/greencut_link.py` is a small Python implementation (pyserial) that adds the
checksum and resends every value every 100 ms; `../pc/example_control.py` shows how
to use it. Both are a reference for a ROS 2 bridge:

```bash
pip install pyserial
python greencut_link.py /dev/cu.usbmodem1101             # print live status
python greencut_link.py /dev/cu.usbmodem1101 --drive 0.2  # AUTO: forward 0.2 m/s for 2 s
```
