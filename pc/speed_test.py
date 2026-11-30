"""
GREENCUT speed test — measures the arm rotation speed (deg/s) at several
command levels, and finds the lowest base (crawler) speed that still moves.

    python speed_test.py /dev/cu.usbmodem1101

Before you start:
  * Robot lifted (crawlers off the floor), RC transmitter in your hand.
  * Arm roughly in the middle: each level turns it left, then right again.
  * Close the Serial Monitor, twin_server.py and other programs on the port.

Works with the current firmware as it is (no changes on the robot side):
arm deg/s is calculated here from the encoder count `enc` in @status. The scale
(ARM_COUNTS_PER_DEG, 73 counts/deg) assumes ~60 deg between the limit
switches; if the real range differs, every deg/s value scales with it.
The base has no speed sensor: its values are the commanded speed.
"""

import argparse
import datetime
import os
import time

from serial_test import Report, Robot, ask, confirm
import serial_test

ROTARY_LEVELS = [31, 35, 40, 50, 60, 70, 80, 90, 100]   # @R accepts |value| > 30
RUN_S = 1.2           # per direction and level
SETTLE_S = 0.5        # skip the start-up part before averaging
# 4378 encoder counts between the limit switches (measured 2026-11-16) over an
# estimated ~60 deg of arm travel. Change when the real range is measured.
ARM_COUNTS_PER_DEG = 73.0
BASE_VX = [0.002, 0.005, 0.01, 0.02, 0.05]               # m/s
BASE_WZ = [0.01, 0.02, 0.05, 0.1]                        # rad/s

# Base limits from the firmware (src/main.cpp): 3800 rpm motor max, 100:1 gear,
# 231 mm effective wheel, 601 mm crawler track width. BLVD-KBRD speed range: 1-4000 r/min.
MPS_PER_RPM = 3.14159 * 0.231 / (60 * 100)
VX_MAX = 3800 * MPS_PER_RPM
WZ_MAX = 2 * VX_MAX / 0.601


def run_arm(bot, level):
    """Turns the arm with @R level for RUN_S (less if a limit is reached);
    returns (mean deg/s, counts/s), or None if there was no steady part to measure."""
    limit = "limL" if level > 0 else "limR"
    bot.set(R=level)
    t0 = time.time()
    e_first = t_first = None
    e_last = t_last = None
    while time.time() - t0 < RUN_S:
        s = dict(bot.status)
        if s.get(limit) == 1:
            break
        if time.time() - t0 >= SETTLE_S and "enc" in s:   # steady part only
            if e_first is None:
                e_first, t_first = s["enc"], bot.status_t
            e_last, t_last = s["enc"], bot.status_t
        time.sleep(0.05)
    bot.set(R=0)
    time.sleep(0.6)   # let it stop before the next run
    if e_first is None or t_last - t_first < 0.25:   # reached the limit before a steady speed
        return None
    counts_s = (e_last - e_first) / (t_last - t_first)
    # The count goes down when the arm turns left; left is reported positive
    return -counts_s / ARM_COUNTS_PER_DEG, abs(counts_s)


def recenter(bot, target, timeout=5.0):
    """Turns the arm back to the encoder count it started from (within ~40 counts)."""
    diff = bot.status.get("enc", target) - target
    if abs(diff) <= 40:
        return
    level = 50 if diff > 0 else -50          # count goes down when turning left (+)
    bot.set(R=level)
    t0 = time.time()
    while time.time() - t0 < timeout:
        s = bot.status
        d = s.get("enc", target) - target
        if d * diff <= 0 or s.get("limL") or s.get("limR"):   # crossed the start point
            break
        time.sleep(0.02)
    bot.set(R=0)
    time.sleep(0.5)


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("port")
    args = ap.parse_args()

    stamp = datetime.datetime.now().strftime("%Y%m%d_%H%M%S")
    rep = Report(os.path.join(os.path.dirname(os.path.abspath(__file__)), f"speed_test_{stamp}.log"))
    rep.write(f"GREENCUT speed test {stamp}, port {args.port}")
    print(__doc__.split("Before you start:")[1].split("Arm deg/s")[0])

    bot = serial_test.BOT = Robot(args.port)
    try:
        time.sleep(3.0)
        if "enc" not in bot.status:
            rep.write("No @status from the robot. Check the port and the cable.")
            return
        input("\n>>> Switch RC CH8 to AUTO (arm near the middle), then press Enter ")
        if not bot.wait_for(lambda s: s.get("mode") == "AUTO", 5):
            rep.write("Not in AUTO, stopping.")
            return
        bot.set()

        # Arm rotation
        rep.write("\n[1] Arm rotation speed (@R level, left then right)")
        rows = []
        if ask(f"Turn the arm left/right at {len(ROTARY_LEVELS)} levels ({RUN_S} s each way)"):
            home = bot.status.get("enc")
            for level in ROTARY_LEVELS:
                left = run_arm(bot, level)
                recenter(bot, home)
                right = run_arm(bot, -level)
                recenter(bot, home)
                rows.append((level, left, right))
                fmt = lambda r: "limit hit" if r is None else f"{abs(r[0]):5.2f} deg/s ({r[1]:5.0f} counts/s)"
                rep.write(f"  @R ±{level:3}: left {fmt(left)}   right {fmt(right)}")
            rep.write("")
            for side, idx in (("left", 1), ("right", 2)):
                moved = [(r[0], abs(r[idx][0])) for r in rows if r[idx] and abs(r[idx][0]) > 0.3]
                if moved:
                    rep.write(f"  Arm {side:5}: slowest {moved[0][1]:.2f} deg/s at @R {'' if side == 'left' else '-'}{moved[0][0]}, "
                              f"fastest {max(v for _, v in moved):.2f} deg/s at @R {'' if side == 'left' else '-'}{max(moved, key=lambda m: m[1])[0]}")
                else:
                    rep.write(f"  Arm {side}: no clear movement at any level")

        # Base
        rep.write("\n[2] Base (crawler) speed")
        rep.write(f"  Max (firmware limit, commanded): {VX_MAX:.3f} m/s forward/back, "
                  f"{WZ_MAX:.2f} rad/s = {WZ_MAX * 57.3:.0f} deg/s turning in place (theory; crawlers skid, real is lower)")
        if ask("Find the lowest forward speed that visibly moves the crawlers"):
            low = None
            for vx in BASE_VX:
                bot.set(T=f"{vx} 0")
                time.sleep(2.0)
                st = bot.status
                seen = confirm(f"@T {vx} 0 (motor {st.get('cmdL')} / {st.get('cmdR')} rpm): do the crawlers move?")
                bot.set(T="0 0")
                time.sleep(0.5)
                rep.write(f"  vx {vx:.3f} m/s = motor {abs(st.get('cmdL', 0))} rpm -> {'moves' if seen else 'no' if seen is False else '?'}")
                if seen:
                    low = vx
                    break
            rep.write(f"  Lowest forward speed that moves: {low} m/s" if low else "  None of the tested speeds moved the crawlers.")
        if ask("Find the lowest turn-in-place speed that visibly moves the crawlers"):
            low = None
            for wz in BASE_WZ:
                bot.set(T=f"0 {wz}")
                time.sleep(2.0)
                st = bot.status
                seen = confirm(f"@T 0 {wz} (motor {st.get('cmdL')} / {st.get('cmdR')} rpm): do the crawlers move?")
                bot.set(T="0 0")
                time.sleep(0.5)
                rep.write(f"  wz {wz:.3f} rad/s = motor {abs(st.get('cmdL', 0))} rpm -> {'moves' if seen else 'no' if seen is False else '?'}")
                if seen:
                    low = wz
                    break
            rep.write(f"  Lowest turn speed that moves: {low} rad/s ({low * 57.3:.1f} deg/s)" if low else "  None of the tested speeds moved the crawlers.")

    except KeyboardInterrupt:
        rep.write("\nStopped by the operator.")
    except ConnectionError as e:
        rep.write(f"\nStopped: {e}")
    finally:
        bot.close()
        print(f"\nLog saved: {rep.log.name}")


if __name__ == "__main__":
    main()
