"""
GREENCUT robot serial link — reference client for PROTOCOL.md (v2).

Library use:
    link = GreencutLink("/dev/ttyACM0")
    link.start()
    link.drive(0.3, 0.0)          # @T vx m/s, wz rad/s; every value is resent every 100 ms
    link.polisher(True)           # @P 1
    print(link.status["mode"], link.status["cmdL"])
    link.stop()

CLI:
    python greencut_link.py PORT              # print live status
    python greencut_link.py PORT --drive 0.2  # AUTO test: forward 0.2 m/s for 2 s
"""

import argparse
import threading
import time
from typing import Callable, Dict, Optional

import serial

BAUD = 250000   # exact on the 16 MHz Mega; 230400 garbled ~5 % of commands
HEARTBEAT_S = 0.1  # robot watchdog is 300 ms


def checksum(cmd: str) -> str:
    """'@T 0.5 0' -> '@T 0.5 0*4F' (XOR of the characters between '@' and '*')."""
    cs = 0
    for ch in cmd[1:].encode("ascii"):
        cs ^= ch
    return f"{cmd}*{cs:02X}"


def parse_line(line: str):
    """'@drive,tgtL=958,cmdL=600' -> ('drive', {'tgtL': 958, 'cmdL': 600}).

    Values are converted to int or float when possible, else kept as text.
    Returns None for lines that are not '@name,...'.
    """
    line = line.strip()
    if not line.startswith("@"):
        return None
    name, *parts = line[1:].split(",")
    values = {}
    for part in parts:
        if "=" not in part:
            values.setdefault("args", []).append(part)
            continue
        key, val = part.split("=", 1)
        for conv in (int, float):
            try:
                val = conv(val)
                break
            except ValueError:
                pass
        values[key] = val
    return name, values


class GreencutLink:
    """Keeps the latest status lines and resends ALL wanted values every 100 ms.

    The robot requires a checksum on every command, and the USB link loses or
    damages a few percent of lines; resending the full state makes that harmless.
    """

    def __init__(self, port: str, on_line: Optional[Callable[[str, dict], None]] = None):
        self.ser = serial.Serial(port, BAUD, timeout=0.1)
        self.on_line = on_line
        self.status: Dict[str, object] = {}  # latest @status fields, e.g. status["mode"]
        self.errors = []                    # recent @error lines from the robot
        self._state = {"T": "0 0", "R": "0", "L": "0", "P": "0", "E": "0"}
        self._lock = threading.Lock()
        self._wlock = threading.Lock()
        self._running = False
        self._threads = []

    def start(self):
        self._running = True
        self._threads = [threading.Thread(target=self._rx_loop, daemon=True),
                         threading.Thread(target=self._heartbeat_loop, daemon=True)]
        for t in self._threads:
            t.start()

    def stop(self):
        """Stops the robot (@T 0 0, tools off), then closes the port."""
        with self._lock:
            self._state = {"T": "0 0", "R": "0", "L": "0", "P": "0", "E": "0"}
        self._send_state()
        self._running = False
        for t in self._threads:
            t.join(timeout=1.0)
        self.ser.close()

    # Commands
    def send(self, cmd: str):
        """Sends one command once (checksum added). Prefer the setters below."""
        line = (checksum(cmd) + "\n").encode("ascii")
        with self._wlock:   # the heartbeat thread writes too; keep lines whole
            self.ser.write(line)

    def _set(self, key: str, value: str):
        with self._lock:
            self._state[key] = value
        self.send(f"@{key} {value}")   # now, and again with every heartbeat

    def drive(self, vx: float, wz: float):
        self._set("T", f"{vx:.3f} {wz:.3f}")

    def rotary(self, value: int):
        self._set("R", str(int(value)))

    def linear(self, direction: int):
        self._set("L", str(int(direction)))

    def polisher(self, on: bool):
        self._set("P", str(int(bool(on))))

    def emergency(self, active: bool):
        self._set("E", str(int(bool(active))))

    def status_rate(self, hz: int):
        """@status rate, 0 = off, 1..25 Hz."""
        self.send(f"@S {int(hz)}")

    def reset_encoder(self):
        self.send("@Z")

    # Background threads
    def _send_state(self):
        with self._lock:
            state = dict(self._state)
        for key, value in state.items():
            self.send(f"@{key} {value}")

    def _heartbeat_loop(self):
        while self._running:
            self._send_state()
            time.sleep(HEARTBEAT_S)

    def _rx_loop(self):
        while self._running:
            raw = self.ser.readline()
            if not raw:
                continue
            parsed = parse_line(raw.decode("ascii", errors="replace"))
            if parsed is None:
                continue
            name, values = parsed
            if name == "status":
                self.status = values
            elif name == "error":
                self.errors = (self.errors + [raw.decode(errors="replace").strip()])[-20:]
            if self.on_line:
                self.on_line(name, values)


def _fmt(s: Dict[str, object]) -> str:
    g = s.get
    return (f"{g('mode', '?'):6} rc={g('rc')} pc={g('pc')} estop={g('estop')} | "
            f"wheel L {g('cmdL')}/{g('tgtL')} R {g('cmdR')}/{g('tgtR')} rpm v={g('vx')} w={g('wz')} | "
            f"arm deg={g('deg')} enc={g('enc')} rot={g('rotary')} lim R{g('limR')} L{g('limL')} | "
            f"cyl {g('linak')}mm raw={g('linakRaw')} lin={g('linear')} end in{g('endIn')} out{g('endOut')} | "
            f"pol={g('polisher')} ok={g('polOk')} {g('polA')}A {g('polHz')}Hz | "
            f"bat {g('batT')}/{g('batB')}V")


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("port")
    ap.add_argument("--drive", type=float, metavar="VX",
                    help="send vx (m/s) for 2 s (robot must be in AUTO via RC CH8), then stop")
    args = ap.parse_args()

    link = GreencutLink(args.port)
    link.start()
    try:
        if args.drive is not None:
            link.drive(args.drive, 0.0)
            end = time.monotonic() + 2.0
            while time.monotonic() < end:
                print(_fmt(link.status))
                time.sleep(0.2)
            link.drive(0.0, 0.0)
            time.sleep(0.5)
        else:
            while True:
                print(_fmt(link.status))
                for e in link.errors:
                    print("  ", e)
                link.errors = []
                time.sleep(0.2)
    except KeyboardInterrupt:
        pass
    finally:
        link.stop()


if __name__ == "__main__":
    main()
