#!/usr/bin/env python3
"""Live view of the real firmware driving a simulated robot on the table.

Renode runs the firmware ELF on the simulated board (motor_board_robot.resc):
the SERVO42D speeds move a differential robot, its casters turn the encoder
counters and its yaw rate reaches the MPU6050. This script advances the
emulation, serves a page that draws the table (ground truth and the table pose the
firmware estimates, from its estimate_pose and correction frames of the CAN
catalogue), and forwards the bench console.

    python3 renode/viewer.py [--renode renode] [--port 8080] [--start 0.25 0.25 0]
    then open http://localhost:8080

    python3 renode/viewer.py --check     headless closed-loop test, no page
"""
import argparse
import http.server
import importlib.util
import json
import math
import os
import re
import subprocess
import sys
import threading
import time

HERE = os.path.dirname(os.path.abspath(__file__))
REPO = os.path.abspath(os.path.join(HERE, "..", "..", "..", ".."))
ROBOT_YAML = os.path.join(REPO, "software", "ros2_ws", "src", "galileo_config", "config", "robot.yaml")

_spec = importlib.util.spec_from_file_location("renode_harness", os.path.join(HERE, "run_renode_tests.py"))
harness = importlib.util.module_from_spec(_spec)
_spec.loader.exec_module(harness)

# Disturbances the page may set: name -> (plant property, kind).
DISTURBANCES = {
    "blocked": ("Blocked", bool),
    "left_slip": ("LeftSlip", float),
    "gyro_bias_dps": ("GyroBiasDps", float),
    "gyro_scale": ("GyroScale", float),
}
FRAME = 0.02  # s of virtual time per frame of the live view
SNAPSHOT = re.compile(
    r"t=([-\d.]+) truth=([-\d.]+) ([-\d.]+) ([-\d.]+) "
    r"rpm=(-?\d+) (-?\d+) v=([-\d.]+) w=([-\d.]+) border=(\d)")


def robot_geometry(path):
    """Plant properties from robot.yaml (the single source of truth)."""
    gen = os.path.join(HERE, "..", "tools", "gen_robot_params.py")
    spec = importlib.util.spec_from_file_location("gen_robot_params", gen)
    mod = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(mod)
    robot = mod.load(path)["robot"]
    return {
        "FootprintLength": robot["footprint"]["length_x"],
        "FootprintWidth": robot["footprint"]["width_y"],
        "DriveWheelRadius": robot["drive"]["wheel_radius"],
        "DriveSeparation": robot["drive"]["wheel_separation"],
        "OdoWheelDiameter": robot["odometry"]["wheel_diameter"],
        "OdoSeparation": robot["odometry"]["wheel_separation"],
        "TicksPerRev": robot["odometry"]["encoder_ticks_per_rev"],
    }


def estimate(pose, correction):
    """Table pose the firmware estimates: its correction composed with its odometry."""
    if pose is None or correction is None:
        return [math.nan] * 3
    c, s = math.cos(correction["theta"]), math.sin(correction["theta"])
    return [
        correction["x"] + c * pose["x"] - s * pose["y"],
        correction["y"] + s * pose["x"] + c * pose["y"],
        math.remainder(correction["theta"] + pose["theta"], 2 * math.pi),
    ]


class Simulation:
    """Owns Renode; every access to the monitor goes through its lock."""

    def __init__(self, renode, elf, start, robot_yaml):
        self.proc = subprocess.Popen(
            [renode, "--disable-gui", "--plain", "--port", str(harness.MONITOR_PORT)],
            stdout=subprocess.DEVNULL, stderr=subprocess.STDOUT)
        self.lock = threading.Lock()
        self.mon = harness.Monitor(harness.MONITOR_PORT)
        self.mon.cmd(f"$elf=@{os.path.abspath(elf)}")
        out = self.mon.cmd(f"include @{os.path.join(HERE, 'motor_board_robot.resc')}")
        if "rror" in out:
            raise RuntimeError(out)
        for name, value in robot_geometry(robot_yaml).items():
            self.mon.cmd(f"sysbus.plant {name} {value}")
        x, y, th_deg = start
        self.mon.cmd(f"sysbus.plant X {x}")
        self.mon.cmd(f"sysbus.plant Y {y}")
        self.mon.cmd(f"sysbus.plant Theta {math.radians(th_deg)}")
        self.bus = harness.RobotBus(self.mon, harness.load_catalog())
        self.con = harness.Console(harness.UART_PORT)
        self.con.s.settimeout(0.001)  # drain without waiting: the frame loop polls
        self.log = ""
        self.state = {}
        self.trail_truth = []
        self.trail_est = []
        self.disturbances = {k: (False if t is bool else 0.0) for k, (_, t) in DISTURBANCES.items()}
        self.pending = []
        # Boot and self-test, then declare the start pose and a long lease
        # so console motions are not cut while someone watches.
        self.step(1.5)
        self.send(f"pose {x} {y} {th_deg}")
        self.send("lease 10000")
        self.step(0.05)
        self.trail_truth.clear()
        self.trail_est.clear()

    def send(self, line):
        self.pending.append(line)

    def disturb(self, name, value):
        prop, kind = DISTURBANCES[name]
        value = kind(value) if kind is float else bool(value)
        self.disturbances[name] = value
        with self.lock:
            self.mon.cmd(f"sysbus.plant {prop} {str(value).lower() if kind is bool else value}")

    def step(self, seconds):
        with self.lock:
            while self.pending:
                self.con.send(self.pending.pop(0))
            snap, pose, correction = self.mon.run_for_then(seconds, [
                "sysbus.plant Snapshot",
                self.bus.last_query("estimate_pose"),
                self.bus.last_query("correction"),
            ])
        est = estimate(self.bus.decode("estimate_pose", pose), self.bus.decode("correction", correction))
        self.log = self.con.drain()  # whole console since boot
        m = SNAPSHOT.search(snap)
        if m:
            g = [float(v) for v in m.groups()]
            self.state = {
                "t": g[0], "truth": g[1:4], "est": est, "rpm": g[4:6], "v": g[6], "w": g[7],
                "border": bool(g[8]), "disturbances": self.disturbances,
            }
            self.trail_truth = (self.trail_truth + [g[1:3]])[-2000:]
            if not math.isnan(est[0]):
                self.trail_est = (self.trail_est + [est[:2]])[-2000:]

    def snapshot(self):
        return {**self.state, "log": self.log[-6000:], "trail_truth": self.trail_truth, "trail_est": self.trail_est}

    def close(self):
        try:
            with self.lock:
                self.mon.cmd("quit")
        except Exception:
            pass
        self.proc.terminate()
        try:
            self.proc.wait(timeout=10)
        except subprocess.TimeoutExpired:
            self.proc.kill()


def run_loop(sim, stop):
    """Keep virtual time on the wall clock: one frame of FRAME seconds each
    time the emulation is FRAME behind the wall time elapsed since the start.
    Every frame is the same monitor line, so Renode's command history stays as
    it is (Monitor.run_for_then). Overheads never accumulate; on a machine too
    slow for real time the frames follow each other and the lost seconds are
    dropped."""
    wall0 = time.monotonic()
    virt0 = sim.state.get("t", 0.0)
    while not stop.is_set():
        behind = (time.monotonic() - wall0) - (sim.state.get("t", virt0) - virt0)
        if behind < FRAME:
            time.sleep(FRAME - behind)
            continue
        sim.step(FRAME)
        if behind > 1.0:
            # Too slow for real time: stop owing the lost seconds.
            wall0 += behind - FRAME


def make_handler(sim):
    page = open(os.path.join(HERE, "viewer.html"), "rb").read()

    class Handler(http.server.BaseHTTPRequestHandler):
        def log_message(self, *args):
            pass

        def _json(self, obj, code=200):
            body = json.dumps(obj).encode()
            self.send_response(code)
            self.send_header("Content-Type", "application/json")
            self.send_header("Content-Length", str(len(body)))
            self.end_headers()
            self.wfile.write(body)

        def do_GET(self):
            if self.path == "/":
                self.send_response(200)
                self.send_header("Content-Type", "text/html; charset=utf-8")
                self.send_header("Content-Length", str(len(page)))
                self.end_headers()
                self.wfile.write(page)
            elif self.path == "/state":
                self._json(sim.snapshot())
            else:
                self._json({"error": "not found"}, 404)

        def do_POST(self):
            length = int(self.headers.get("Content-Length", 0))
            try:
                body = json.loads(self.rfile.read(length) or b"{}")
            except ValueError:
                return self._json({"error": "bad json"}, 400)
            if self.path == "/cmd":
                line = str(body.get("line", ""))[:60]
                # One console line, printable ASCII only.
                if not re.fullmatch(r"[ -~]*", line):
                    return self._json({"error": "bad line"}, 400)
                sim.send(line)
                return self._json({"ok": True})
            if self.path == "/disturb":
                name = body.get("name")
                if name not in DISTURBANCES:
                    return self._json({"error": "unknown disturbance"}, 400)
                try:
                    sim.disturb(name, body.get("value"))
                except (TypeError, ValueError):
                    return self._json({"error": "bad value"}, 400)
                return self._json({"ok": True})
            return self._json({"error": "not found"}, 404)

    return Handler


def check(sim):
    """Closed loop on the real binary: goto, then the border blocks."""
    failures = 0

    def expect(cond, what, detail=""):
        nonlocal failures
        print(f"[{'PASS' if cond else 'FAIL'}] {what}" + (f"  ({detail})" if detail and not cond else ""))
        failures += 0 if cond else 1

    def wait(marker, seconds):
        start = len(sim.log)
        end = sim.state.get("t", 0) + seconds
        while sim.state.get("t", 0) < end:
            sim.send("alive")  # what the page does every second
            sim.step(0.1)
            if marker in sim.log[start:]:
                return True
        return False

    sim.send("goto 1.0 0.6 90")
    expect(wait("motion done", 15), "goto finishes on the real binary", sim.log[-300:])
    sim.send("goto 2.6 1.6 -90")  # long move: lasts longer than the 10 s lease, renewed by alive
    expect(wait("motion done", 25), "long goto kept alive to its end", sim.log[-300:])
    sim.send("goto 1.0 0.6 90")
    expect(wait("motion done", 25), "and back", sim.log[-300:])
    x, y, th = sim.state["truth"]
    expect(abs(x - 1.0) < 0.03 and abs(y - 0.6) < 0.03, "robot really at (1.0, 0.6)", f"{x:.3f} {y:.3f}")
    expect(abs(math.remainder(th - math.pi / 2, 2 * math.pi)) < math.radians(3), "heading 90 deg",
           f"{math.degrees(th):.1f}")
    ex, ey, eth = sim.state["est"]
    expect(math.hypot(ex - x, ey - y) < 0.01, "firmware estimate within 1 cm of the truth", f"{ex:.3f} {ey:.3f}")
    sim.send("tr 2.0")  # straight into the table border at y = 2
    expect(wait("motion blocked", 10), "table border reported as blocked", sim.log[-300:])
    y = sim.state["truth"][1]
    expect(y > 2.0 - 0.125 - 0.01, "robot stopped against the border (front at y = 2 m)", f"y={y:.3f}")
    return failures


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--renode", default="renode")
    ap.add_argument("--elf", default=os.path.join(HERE, "..", "build", "fw", "app", "motors_g473.elf"))
    ap.add_argument("--robot-yaml", default=ROBOT_YAML)
    ap.add_argument("--port", type=int, default=8080)
    ap.add_argument("--start", type=float, nargs=3, default=[0.25, 0.25, 0.0], metavar=("X", "Y", "DEG"))
    ap.add_argument("--check", action="store_true", help="headless closed-loop test")
    args = ap.parse_args()

    sim = Simulation(args.renode, args.elf, args.start, args.robot_yaml)
    try:
        if args.check:
            failures = check(sim)
            print("\nclosed loop OK" if failures == 0 else f"\n{failures} check(s) failed")
            return 1 if failures else 0
        stop = threading.Event()
        threading.Thread(target=run_loop, args=(sim, stop), daemon=True).start()
        server = http.server.ThreadingHTTPServer(("0.0.0.0", args.port), make_handler(sim))
        print(f"viewer on http://localhost:{args.port}  (Ctrl+C to stop)")
        try:
            server.serve_forever()
        except KeyboardInterrupt:
            pass
        stop.set()
        return 0
    finally:
        sim.close()


if __name__ == "__main__":
    sys.exit(main())
