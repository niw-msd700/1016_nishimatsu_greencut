"""
GREENCUT serial control test — walks through every PC command in PROTOCOL.md
on the real robot and records PASS / FAIL / SKIP for each step.

    python serial_test.py /dev/cu.usbmodem1101

Before you start:
  * Lift the robot so both crawlers are off the floor (blocks under the body).
  * Keep the RC transmitter in your hand. Flipping CH8 to MANUAL (or E-stop)
    takes control away from the PC at any moment.
  * Nothing else may have the serial port open (close the Serial Monitor and
    twin_server.py).

Every step that moves something asks first; answer "s" to skip it.
The results are also saved to serial_test_<date>.log next to this script.

Like a real PC bridge should, the test keeps the wanted value of every command
and resends all of them every 100 ms with a checksum. A single lost or damaged
line then changes nothing.
"""

import argparse
import datetime
import os
import threading
import time

import serial

from greencut_link import BAUD, parse_line


def checksum(cmd):
    cs = 0
    for ch in cmd[1:].encode("ascii"):
        cs ^= ch
    return f"{cmd}*{cs:02X}"


SAFE_STATE = {"T": "0 0", "R": "0", "L": "0", "P": "0", "E": "0"}


class Robot:
    """Serial link: the latest @status, all @error lines, and a state resent every 100 ms."""

    def __init__(self, port):
        self.ser = serial.Serial(port, BAUD, timeout=0.1)
        self.status = {}
        self.status_t = 0.0
        self.status_count = 0
        self.errors = []          # (time, line)
        self.lines = []           # every non-status line, for the log
        self.state = None         # {"T": "0.1 0", "R": "60", ...} resent every 100 ms, or None (silent)
        self.dead = None          # reason, once the serial port has failed
        self._lock = threading.Lock()
        self._run = True
        threading.Thread(target=self._rx, daemon=True).start()
        threading.Thread(target=self._hb, daemon=True).start()

    def set(self, **values):
        """Changes wanted values, e.g. set(T="0.1 0", R=60). Starts the heartbeat if needed."""
        state = dict(self.state or SAFE_STATE)
        state.update({k: str(v) for k, v in values.items()})
        self.state = state

    def close(self):
        self.state = None
        for k, v in SAFE_STATE.items():
            self.send(checksum(f"@{k} {v}"))
        time.sleep(0.2)
        self._run = False
        try:
            self.ser.close()
        except (serial.SerialException, OSError):
            pass

    def send(self, line):
        if self.dead:
            return
        try:
            with self._lock:
                self.ser.write((line + "\n").encode("ascii"))
        except (serial.SerialException, OSError) as e:
            # USB unplugged, or the Mega reset (e.g. a power dip when the motors start)
            self.dead = f"serial write failed: {e}"
            print(f"\n!!! {self.dead}")

    def _hb(self):
        while self._run:
            state = self.state
            if state:
                for k, v in state.items():
                    self.send(checksum(f"@{k} {v}"))
            time.sleep(0.1)

    def _rx(self):
        while self._run:
            try:
                raw = self.ser.readline()
            except (serial.SerialException, OSError) as e:
                if self._run and not self.dead:
                    self.dead = f"serial read failed: {e}"
                    print(f"\n!!! {self.dead}")
                return
            if not raw:
                continue
            text = raw.decode("ascii", errors="replace").strip()
            parsed = parse_line(text)
            if parsed and parsed[0] == "status":
                self.status, self.status_t = parsed[1], time.time()
                self.status_count += 1
                continue
            self.lines.append(text)
            if text.startswith("@error"):
                self.errors.append((time.time(), text))

    def wait_for(self, check, timeout=2.0):
        """Waits until check(status) is true; returns the status that matched, or None."""
        end = time.time() + timeout
        while time.time() < end:
            s = dict(self.status)
            if s and check(s):
                return s
            time.sleep(0.04)
        return None

    def errors_since(self, t0):
        return [line for t, line in self.errors if t >= t0]


class Report:
    def __init__(self, path):
        self.rows = []
        self.log = open(path, "w", encoding="utf-8")

    def write(self, text):
        print(text)
        self.log.write(text + "\n")
        self.log.flush()

    def result(self, name, ok, detail=""):
        tag = {True: "PASS", False: "FAIL", None: "SKIP"}[ok]
        self.rows.append((tag, name, detail))
        self.write(f"  [{tag}] {name}" + (f" — {detail}" if detail else ""))

    def summary(self):
        self.write("\n===== SUMMARY =====")
        for tag, name, detail in self.rows:
            self.write(f"{tag:4}  {name}" + (f" — {detail}" if detail else ""))
        n = {t: sum(1 for r in self.rows if r[0] == t) for t in ("PASS", "FAIL", "SKIP")}
        self.write(f"\nPASS {n['PASS']}  FAIL {n['FAIL']}  SKIP {n['SKIP']}")


BOT = None   # set in main(); ask() stops the run when its serial link has died


def ask(prompt):
    """y = go, s = skip, q = quit."""
    if BOT and BOT.dead:
        raise ConnectionError(BOT.dead)
    while True:
        a = input(f"\n>>> {prompt} [y = run / s = skip / q = quit] ").strip().lower()
        if a in ("y", "s", "q"):
            if a == "q":
                raise KeyboardInterrupt
            return a == "y"


def confirm(question):
    """Asks the operator what they saw. Returns True / False / None (not sure). Empty input asks again."""
    while True:
        a = input(f"    ? {question} [y / n / ?] ").strip().lower()
        if a in ("y", "n", "?"):
            return True if a == "y" else False if a == "n" else None


def link_quality(bot, rep, n=300, gap=0.02, quiet=False):
    """Sends n checksummed commands and compares with the robot's pcRx / pcErr counters.
    quiet=True stops the @status stream (@S 0) while sending, to see if the load of the
    robot's own output causes the losses."""
    keep = bot.state
    bot.state = None
    time.sleep(0.4)
    s0 = dict(bot.status)
    if "pcRx" not in s0:
        rep.result("link quality (needs firmware with pcRx/pcErr)", None, "pcRx not in @status — upload the latest firmware (pio run -t upload)")
        bot.state = keep
        return
    extra = 0   # @S lines sent; they count in pcRx too
    if quiet:
        for _ in range(5):   # make sure the stream really stopped
            bot.send(checksum("@S 0"))
            extra += 1
            c = bot.status_count
            time.sleep(0.5)
            if bot.status_count == c:
                break
    line = checksum("@T 0 0")
    for _ in range(n):
        bot.send(line)
        time.sleep(gap)
    if quiet:
        for _ in range(5):   # stream back on
            bot.send(checksum("@S 25"))
            extra += 1
            c = bot.status_count
            time.sleep(0.5)
            if bot.status_count > c + 3:
                break
    time.sleep(0.5)
    s1 = dict(bot.status)
    rx = (s1["pcRx"] - s0["pcRx"]) % 65536 - extra
    err = (s1["pcErr"] - s0["pcErr"]) % 65536
    lost = n - rx - err
    label = "with @status stopped" if quiet else "with @status at 25 Hz"
    # The firmware requires checksums and the PC resends every value every 100 ms, so a few %
    # lost or damaged lines are harmless; this flags only a link that got much worse.
    bad = (n - rx) / n * 100
    rep.result(f"{n} commands at {1 / gap:.0f}/s {label}: {bad:.1f} % lost/damaged (limit 10 %)", bad <= 10,
               f"received {rx}, rejected {err} (damaged), missing {lost}")
    bot.state = keep


def main():
    global BOT
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("port")
    args = ap.parse_args()

    stamp = datetime.datetime.now().strftime("%Y%m%d_%H%M%S")
    rep = Report(os.path.join(os.path.dirname(os.path.abspath(__file__)), f"serial_test_{stamp}.log"))
    rep.write(f"GREENCUT serial test {stamp}, port {args.port}")
    print(__doc__.split("Before you start:")[1].split("Every step")[0])

    bot = BOT = Robot(args.port)
    try:
        # 1. Link
        rep.write("\n[1] Link and status line")
        time.sleep(3.0)   # the Mega may reset when the port opens
        n0, t0 = bot.status_count, time.time()
        time.sleep(2.0)
        hz = (bot.status_count - n0) / (time.time() - t0)
        rep.result("@status received at ~25 Hz", 20 <= hz <= 27, f"{hz:.1f} Hz")
        need = ("mode rc pc estop tgtL tgtR cmdL cmdR rotary linear polisher linak limR limL enc deg rpm "
                "batT batB vx wz polOk polA polHz polV linakRaw endIn endOut polRun polReady polFault "
                "polFaultCode polAlarmCode polKW polDcV polTemp polHours pcRx pcErr").split()
        missing = [k for k in need if k not in bot.status]
        rep.result(f"all {len(need)} status keys present", not missing, "missing: " + ", ".join(missing) if missing else "")
        boot = [l for l in bot.lines if l.startswith("@boot")]
        rep.result("@boot line seen after reset", bool(boot) or None, boot[0] if boot else "port opened without a reset (OK)")
        link_quality(bot, rep)
        link_quality(bot, rep, quiet=True)
        link_quality(bot, rep, gap=0.1)   # slower: 10 commands/s, like a 100 ms heartbeat

        # 2. Mode
        rep.write("\n[2] AUTO mode")
        input("\n>>> Switch RC CH8 to AUTO, then press Enter ")
        s = bot.wait_for(lambda s: s.get("mode") == "AUTO", 5)
        rep.result("mode = AUTO from CH8", bool(s), f"mode={bot.status.get('mode')}")
        if not s:
            rep.write("Cannot continue without AUTO mode.")
            return

        # 3. Heartbeat and watchdog
        rep.write("\n[3] Heartbeat and 300 ms watchdog")
        bot.set()
        s = bot.wait_for(lambda s: s.get("pc") == 1 and s.get("estop") == 0, 2)
        rep.result("heartbeat -> pc=1, estop=0", bool(s), f"pc={bot.status.get('pc')} estop={bot.status.get('estop')}")
        bot.state = None
        t_stop = time.time()
        s = bot.wait_for(lambda s: s.get("pc") == 0 and s.get("estop") == 1, 2)
        rep.result("no command for 300 ms -> pc=0, estop=1", bool(s), f"after {time.time() - t_stop:.2f} s")
        bot.set()
        s = bot.wait_for(lambda s: s.get("pc") == 1 and s.get("estop") == 0, 2)
        rep.result("link back -> pc=1, estop=0", bool(s))
        link_quality(bot, rep)   # again, now with the robot in AUTO

        # 4. Parser, errors, checksum (no motion)
        rep.write("\n[4] Command parser")
        for cmd, expect, name in [
            (checksum("@X 1"), "unknown command", "unknown command rejected"),
            (checksum("@T 0.1"), "missing value", "missing value rejected"),
            ("@T 0 0*00", "checksum", "wrong checksum rejected"),
        ]:
            t0 = time.time()
            for _ in range(3):   # the link drops a few % of lines; one retry is enough to tell
                bot.send(cmd)
                time.sleep(0.3)
                if any(expect in e for e in bot.errors_since(t0)):
                    break
            errs = bot.errors_since(t0)
            rep.result(name, any(expect in e for e in errs), next((e for e in errs if expect in e), errs[0] if errs else "no @error"))
        t0 = time.time()
        bot.send("@T 0 0")
        time.sleep(0.3)
        errs = bot.errors_since(t0)
        rep.result("line without checksum rejected", any("checksum required" in e for e in errs), errs[0] if errs else "no @error")
        t0 = time.time()
        bot.send(checksum("@T,0,0"))
        time.sleep(0.3)
        rep.result("comma separators accepted (@T,0,0 with checksum)", not bot.errors_since(t0))

        # 5. Drive
        rep.write("\n[5] Drive (@T)  — crawlers must be off the floor")
        if ask("Drive forward 0.10 m/s for 2 s"):
            bot.set(T="0.1 0")
            time.sleep(1.5)   # let the ramp finish
            st = bot.status
            sym = abs(abs(st.get("cmdL", 0)) - abs(st.get("cmdR", 0))) <= 0.05 * max(1, abs(st.get("cmdL", 0)))
            rep.result("vx follows @T 0.1 0 (both sides equal)", abs(st.get("vx", 0) - 0.1) < 0.015 and sym,
                       f"vx={st.get('vx')} cmdL={st.get('cmdL')} cmdR={st.get('cmdR')}")
            rep.result("both crawlers turn FORWARD", confirm("Did both crawlers turn in the forward direction (arm side)?"))
            bot.set(T="0 0")
            s = bot.wait_for(lambda s: s.get("cmdL") == 0 and s.get("cmdR") == 0, 1)
            rep.result("@T 0 0 stops immediately", bool(s))
        else:
            rep.result("drive forward", None)

        if ask("Turn LEFT in place 0.3 rad/s for 2 s"):
            bot.set(T="0 0.3")
            time.sleep(1.5)
            st = bot.status
            rep.result("wz follows @T 0 0.3", abs(st.get("wz", 0) - 0.3) < 0.04, f"wz={st.get('wz')} cmdL={st.get('cmdL')} cmdR={st.get('cmdR')}")
            rep.result("left turn: LEFT crawler backward, RIGHT crawler forward",
                       confirm("Left crawler backward and right crawler forward (= robot turns left / counter-clockwise)?"))
            bot.set(T="0 0")
            time.sleep(0.5)
        else:
            rep.result("turn left in place", None)

        if ask("Speed limit: send @T 1.0 0 (asks more than max) for 2 s"):
            bot.set(T="1.0 0")
            time.sleep(2.0)
            vx = bot.status.get("vx", 0)
            rep.result("vx clamped to max ~0.46 m/s", 0.40 <= vx <= 0.47, f"vx={vx}")
            bot.set(T="0 0")
            time.sleep(0.5)
        else:
            rep.result("speed limit", None)

        # 6. Arm rotation
        rep.write("\n[6] Arm rotation (@R)")
        for val, side, sign in ((60, "LEFT", -1), (-60, "RIGHT", 1)):
            if ask(f"Turn the arm {side} with @R {val} for 1.5 s"):
                e0 = bot.status.get("enc")
                bot.set(R=val)
                s = bot.wait_for(lambda s: s.get("rotary") == val, 1)
                time.sleep(1.5)
                e1 = bot.status.get("enc")
                bot.set(R=0)
                rep.result(f"rotary={val} reported", bool(s))
                moved = e0 is not None and e1 is not None and (e1 - e0) * sign > 20
                rep.result(f"encoder count goes {'DOWN' if sign < 0 else 'UP'} when turning {side.lower()}", moved, f"enc {e0} -> {e1}")
                rep.result(f"arm turned {side}", confirm(f"Did the arm turn to the robot's {side}?"))
            else:
                rep.result(f"arm {side.lower()}", None)
        if ask("Limit stop: @R 60 until the LEFT limit (max 8 s)"):
            bot.set(R=60)
            s = bot.wait_for(lambda s: s.get("limL") == 1, 8)
            bot.set(R=0)
            rep.result("limL=1 at the left end", bool(s), f"enc={bot.status.get('enc')}")
            rep.result("arm stopped by itself at the limit", confirm("Did the arm stop at the limit switch without help?"))
        else:
            rep.result("left limit stop", None)

        # 7. Cylinder
        rep.write("\n[7] Cylinder (@L)  — start with the pad clear of the floor")
        seen = {}   # command -> "up" / "down" as the operator saw it
        for val in (1, -1):
            name = f"@L {val}"
            if ask(f"Move the cylinder with {name} for 1.5 s"):
                m0 = bot.status.get("linak")
                bot.set(L=val)
                time.sleep(1.5)
                m1 = bot.status.get("linak")
                bot.set(L=0)
                moved = m0 is not None and m1 is not None and abs(m1 - m0) > 2
                rep.result(f"{name}: linak changes", moved, f"linak {m0} -> {m1} mm")
                up = confirm(f"With {name}, did the polisher go UP? (y = up, n = down)")
                if up is not None:
                    seen[name] = "up" if up else "down"
            else:
                rep.result(f"cylinder {name}", None)
        if len(seen) == 2:
            # Not right or wrong by itself: it is what the document must say. The two must differ.
            rep.result("@L 1 and @L -1 move opposite ways", seen["@L 1"] != seen["@L -1"],
                       f"@L 1 = polisher {seen['@L 1']}, @L -1 = polisher {seen['@L -1']}")

        # 8. Polisher
        rep.write("\n[8] Polisher (@P) and GA500 data")
        if ask("Run the polisher with @P 1 for 6 s (pad clear of people and cables)"):
            bot.set(P=1)
            s = bot.wait_for(lambda s: s.get("polisher") == 1, 1)
            rep.result("polisher=1 reported", bool(s))
            time.sleep(5.0)   # let the inverter reach its set speed
            st = bot.status
            rep.result("GA500: polRun=1 and current > 0 at speed", st.get("polRun") == 1 and st.get("polA", 0) > 0.2,
                       f"polA={st.get('polA')} A, polHz={st.get('polHz')} Hz, polKW={st.get('polKW')} kW, polTemp={st.get('polTemp')} °C")
            rep.result("GA500 values match the keypad (U1-02 Hz, U1-03 A, U1-08 kW, U4-08 °C)",
                       confirm(f"Keypad vs here: {st.get('polHz')} Hz, {st.get('polA')} A, {st.get('polKW')} kW, {st.get('polTemp')} °C — match?"))
            bot.set(P=0)
            s = bot.wait_for(lambda s: s.get("polisher") == 0, 2)
            rep.result("@P 0 stops the polisher", bool(s))
        else:
            rep.result("polisher", None)

        # 9. Emergency output
        rep.write("\n[9] Emergency output (@E)")
        if ask("Activate the emergency output with @E 1 for 2 s"):
            bot.set(E=1)
            s = bot.wait_for(lambda s: s.get("estop") == 1, 1)
            rep.result("estop=1 after @E 1", bool(s))
            rep.result("emergency output acts on the robot", confirm("Did the emergency output do what it should (lamp / relay / stop)?"))
            bot.set(E=0)
            s = bot.wait_for(lambda s: s.get("estop") == 0, 1)
            rep.result("estop=0 after @E 0", bool(s))
        else:
            rep.result("emergency output", None)

        # 10. RC has priority
        rep.write("\n[10] RC override")
        if ask("PC keeps sending @T 0.1 0 while you switch CH8 to MANUAL"):
            bot.set(T="0.1 0")
            input("    Switch CH8 to MANUAL (sticks centred), then press Enter ")
            s = bot.wait_for(lambda s: s.get("mode") == "MANUAL" and s.get("tgtL") == 0 and s.get("tgtR") == 0, 2)
            rep.result("MANUAL ignores PC drive commands", bool(s), f"mode={bot.status.get('mode')} tgtL={bot.status.get('tgtL')}")
            bot.set(T="0 0")
        else:
            rep.result("RC override", None)

    except KeyboardInterrupt:
        rep.write("\nStopped by the operator.")
    except ConnectionError as e:
        rep.write(f"\nStopped: {e}. Check the USB cable and whether the Arduino reset ([BOOT] in the Serial Monitor).")
    finally:
        st = bot.status
        if "pcRx" in st:
            rep.write(f"\nLink counters at the end: pcRx={st.get('pcRx')} pcErr={st.get('pcErr')}")
        bot.close()
        rep.summary()
        print(f"\nLog saved: {rep.log.name}")


if __name__ == "__main__":
    main()
