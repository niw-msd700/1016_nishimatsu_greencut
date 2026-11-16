"""
GREENCUT — example: read the robot's data and control it from a PC.

    pip install pyserial
    python example_control.py /dev/ttyACM0        (Windows: COM3, macOS: /dev/cu.usbmodem...)

Before running:
  * The robot obeys the PC only in AUTO mode (RC transmitter switch CH8).
  * For a first try, lift the robot so the crawlers are off the floor.
  * The RC transmitter always wins: switch CH8 to MANUAL to take over.

greencut_link.GreencutLink does the protocol work (PROTOCOL.md):
  * adds the required checksum to every command,
  * resends every wanted value every 100 ms (the robot stops by itself if
    nothing arrives for 300 ms),
  * keeps the latest @status values in link.status (a dict).

For ROS 2: call link.drive(msg.linear.x, msg.angular.z) from a cmd_vel
subscriber (same units and signs as cmd_vel) and publish values from
link.status on a timer.
"""

import sys
import time

from greencut_link import GreencutLink


def show(s):
    """One line with the most used @status values."""
    print(f"mode={s.get('mode')}  vx={s.get('vx')} m/s  wz={s.get('wz')} rad/s  "
          f"arm enc={s.get('enc')} limL={s.get('limL')} limR={s.get('limR')}  "
          f"cylinder={s.get('linak')} mm  polisher={s.get('polA')} A {s.get('polHz')} Hz  "
          f"battery={s.get('batT')}/{s.get('batB')} V")


def run_for(link, seconds):
    """Prints the status a few times per second while a command is active."""
    end = time.time() + seconds
    while time.time() < end:
        show(link.status)
        time.sleep(0.25)


def main():
    port = sys.argv[1] if len(sys.argv) > 1 else "/dev/ttyACM0"
    link = GreencutLink(port)
    link.start()
    try:
        # 1. Wait for data. Opening the port can reset the Arduino (~2 s).
        t0 = time.time()
        while not link.status and time.time() - t0 < 5:
            time.sleep(0.1)
        if not link.status:
            print("No @status from the robot. Check the port and the cable.")
            return
        show(link.status)
        if link.status.get("mode") != "AUTO":
            print("The robot is not in AUTO. Switch RC CH8 to AUTO and run again.")
            return

        # 2. Drive: forward 0.1 m/s for 2 s, then turn left in place 0.3 rad/s for 2 s.
        #    Units and signs are the same as ROS cmd_vel (vx forward, wz > 0 = left).
        link.drive(0.1, 0.0)
        run_for(link, 2.0)
        link.drive(0.0, 0.3)
        run_for(link, 2.0)
        link.drive(0.0, 0.0)          # stops at once (brakes)

        # 3. Arm: turn left for 1 s (positive = left, negative = right, stops at the limits).
        link.rotary(60)
        run_for(link, 1.0)
        link.rotary(0)

        # 4. Cylinder: retract for 1 s (polisher goes up), then stop.
        #    1 = extend (polisher goes down), -1 = retract (polisher goes up), 0 = stop.
        link.linear(-1)
        run_for(link, 1.0)
        link.linear(0)

        # 5. Polisher: run for 5 s and read the inverter data.
        link.polisher(True)
        run_for(link, 5.0)
        s = link.status            # read while still running
        link.polisher(False)
        print(f"GA500: ok={s.get('polOk')} run={s.get('polRun')} fault={s.get('polFault')} "
              f"fault code={s.get('polFaultCode')} power={s.get('polKW')} kW temp={s.get('polTemp')} °C "
              f"hours={s.get('polHours')} h")

        # Any @error lines the robot sent (unknown command, checksum, ...)
        for e in link.errors:
            print("robot reported:", e)
    except KeyboardInterrupt:
        pass
    finally:
        link.stop()   # everything back to 0 (stop, tools off), then closes the port


if __name__ == "__main__":
    main()
