"""
GREENCUT digital twin — live robot view in the browser.

Reads the robot's @status lines (PROTOCOL.md) and streams them to the page in
twin/ over Server-Sent Events. It only LISTENS: it never sends commands, so it
cannot move the robot or keep the PC watchdog alive.

    python twin_server.py --demo                      # simulated robot, no hardware
    python twin_server.py /dev/cu.usbmodem1101        # read the Arduino directly
    python twin_server.py --udp 5005                  # receive lines from another program

Then open http://localhost:8000 (add --lan to view it from a tablet on the same network)

Only one program can open the serial port. When the ROS bridge owns the port,
let it forward every line it reads as a UDP packet to this server (--udp).
Opening the port may reset the Arduino Mega (USB DTR).
"""

import argparse
import collections
import json
import math
import os
import random
import socket
import threading
import time
import webbrowser
from http.server import SimpleHTTPRequestHandler, ThreadingHTTPServer

from greencut_link import BAUD, parse_line

WEB_DIR = os.path.join(os.path.dirname(os.path.abspath(__file__)), "twin")


class Hub:
    """Latest status plus recent log lines, each with a sequence number."""

    def __init__(self):
        self._cond = threading.Condition()
        self._seq = 0
        self._status = None                          # (seq, json text)
        self._logs = collections.deque(maxlen=100)   # (seq, json text)

    def _next(self, msg: dict):
        self._seq += 1
        return self._seq, json.dumps(msg, separators=(",", ":"))

    def status(self, values: dict, source: str):
        with self._cond:
            self._status = self._next({"type": "status", "t": time.time(), "source": source, "data": values})
            self._cond.notify_all()

    def log(self, line: str):
        with self._cond:
            self._logs.append(self._next({"type": "log", "t": time.time(), "line": line}))
            self._cond.notify_all()

    def since(self, last_seq: int, timeout: float):
        """New log lines and the newest status after last_seq (a slow browser skips old statuses)."""
        with self._cond:
            self._cond.wait_for(lambda: self._seq != last_seq, timeout)
            items = [it for it in self._logs if it[0] > last_seq]
            if self._status and self._status[0] > last_seq:
                items.append(self._status)
            items.sort()
            return self._seq, [text for _, text in items]


def handle_line(hub: Hub, line: str, source: str):
    line = line.strip()
    if not line:
        return
    parsed = parse_line(line)
    if parsed and parsed[0] == "status":
        hub.status(parsed[1], source)
    else:
        hub.log(line)


def serial_reader(hub: Hub, port: str, baud: int):
    import serial

    while True:
        try:
            ser = serial.Serial()
            ser.port, ser.baudrate, ser.timeout = port, baud, 0.5
            ser.dtr = False  # avoid resetting the Mega where the OS allows it
            ser.open()
            hub.log(f"[twin] serial {port} opened")
            while True:
                raw = ser.readline()
                if raw:
                    handle_line(hub, raw.decode("ascii", errors="replace"), "serial")
        except Exception as e:  # unplugged, busy, wrong name...
            hub.log(f"[twin] serial {port}: {e} (retry in 2 s)")
            time.sleep(2.0)


def udp_reader(hub: Hub, port: int):
    sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    sock.bind(("0.0.0.0", port))
    hub.log(f"[twin] listening for UDP lines on port {port}")
    while True:
        data, _ = sock.recvfrom(4096)
        for line in data.decode("ascii", errors="replace").splitlines():
            handle_line(hub, line, "udp")


def demo_robot(hub: Hub):
    """Plausible fake @status values, so the page can be tried without the robot."""
    hub.log("[twin] demo mode: simulated data")
    hub.log("@boot,GREENCUT,protocol=2")
    t0 = time.time()
    enc = 7587.0   # arm centre (measured counts: left limit 5496, right limit 9874)
    while True:
        t = time.time() - t0
        phase = int(t // 20) % 3  # 20 s each: MANUAL drive, AUTO polish, SAFE
        mode = ["MANUAL", "AUTO", "SAFE"][phase]
        moving = phase != 2
        vx = 0.25 * math.sin(t * 0.4) if moving else 0.0
        wz = 0.5 * math.sin(t * 0.23) if moving else 0.0
        mps_per_rpm = math.pi * 0.231 / (60 * 100)
        vl, vr = vx - wz * 0.601 / 2, vx + wz * 0.601 / 2
        cmd_l, cmd_r = int(vl / mps_per_rpm), int(-vr / mps_per_rpm)  # right motor mirrored
        rotary = int(60 * math.copysign(1, math.sin(t * 0.3))) if moving and math.cos(t * 0.3) > 0.2 else 0
        enc = max(5496.0, min(9874.0, enc - rotary * 1.5))  # turning left lowers the count
        deg = enc / 4000 * 360
        linak = 77.5 + 70 * math.sin(t * 0.15)
        polishing = phase == 1
        pol_a = (4.2 + 0.4 * math.sin(t * 2.1) + random.uniform(-0.15, 0.15)) if polishing else 0.0
        hub.status({
            "mode": mode, "rc": 1, "pc": 1 if phase == 1 else 0, "estop": 1 if phase == 2 else 0,
            "tgtL": int(cmd_l * 1.1), "tgtR": int(cmd_r * 1.1), "cmdL": cmd_l, "cmdR": cmd_r,
            "rotary": rotary, "linear": 1 if math.cos(t * 0.15) > 0.1 else (-1 if math.cos(t * 0.15) < -0.1 else 0),
            "polisher": int(polishing), "linak": round(linak, 1),
            "limR": int(enc >= 9874), "limL": int(enc <= 5496),
            "enc": int(enc), "deg": round(deg % 360, 1), "rpm": round(rotary * 0.8 / 4000 * 60 * 25, 1),
            "batT": round(25.1 - t * 0.0005 - pol_a * 0.05, 2), "batB": round(25.0 - t * 0.0005, 2),
            "vx": round(vx, 3), "wz": round(wz, 3),
            "polOk": 1, "polA": round(pol_a, 1), "polHz": 60.0 if polishing else 0.0,
            "polV": 198.0 if polishing else 0.0,
            "linakRaw": int(linak / 155 * 1017), "endIn": int(linak < 8), "endOut": int(linak > 147),
            "polRun": int(polishing), "polReady": 1, "polFault": 0, "polFaultCode": 0,
            "polAlarmCode": 0, "polKW": round(pol_a * 0.19, 2), "polDcV": 312,
            "bumper": int(polishing and t % 20 > 14 and t % 20 < 15.5),   # bumper touch near the end of the polish phase
            "bumpN": int(t // 60) + int(polishing and t % 20 > 14),
            "polTemp": int(34 + 8 * min(t, 600) / 600 + (3 if polishing else 0)), "polHours": 1234 + int(t // 3600),
        }, "demo")
        time.sleep(0.04)


class Handler(SimpleHTTPRequestHandler):
    hub: Hub = None

    def __init__(self, *args, **kwargs):
        super().__init__(*args, directory=WEB_DIR, **kwargs)

    def log_message(self, fmt, *args):
        pass

    def do_GET(self):
        if self.path != "/events":
            return super().do_GET()
        self.send_response(200)
        self.send_header("Content-Type", "text/event-stream")
        self.send_header("Cache-Control", "no-cache")
        self.end_headers()
        seq = 0
        try:
            while True:
                seq, items = self.hub.since(seq, timeout=10.0)
                payload = "".join(f"data: {text}\n\n" for text in items) or ": keepalive\n\n"
                self.wfile.write(payload.encode())
                self.wfile.flush()
        except (BrokenPipeError, ConnectionResetError):
            pass


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("port", nargs="?", help="Arduino serial port, e.g. /dev/cu.usbmodem1101")
    ap.add_argument("--baud", type=int, default=BAUD)
    ap.add_argument("--udp", type=int, metavar="PORT", help="also accept status lines as UDP packets")
    ap.add_argument("--demo", action="store_true", help="simulated robot, no hardware")
    ap.add_argument("--http", type=int, default=8000, metavar="PORT", help="web page port (default 8000)")
    ap.add_argument("--lan", action="store_true", help="also allow other devices on the network to open the page")
    ap.add_argument("--no-browser", action="store_true")
    args = ap.parse_args()
    if not (args.port or args.udp or args.demo):
        ap.error("give a serial PORT, --udp PORT or --demo")

    hub = Hub()
    Handler.hub = hub
    if args.port:
        threading.Thread(target=serial_reader, args=(hub, args.port, args.baud), daemon=True).start()
    if args.udp:
        threading.Thread(target=udp_reader, args=(hub, args.udp), daemon=True).start()
    if args.demo:
        threading.Thread(target=demo_robot, args=(hub,), daemon=True).start()

    server = ThreadingHTTPServer(("0.0.0.0" if args.lan else "127.0.0.1", args.http), Handler)
    server.daemon_threads = True
    url = f"http://localhost:{args.http}"
    print(f"GREENCUT twin: {url}  (Ctrl+C to stop)")
    if not args.no_browser:
        webbrowser.open(url)
    try:
        server.serve_forever()
    except KeyboardInterrupt:
        pass


if __name__ == "__main__":
    main()
