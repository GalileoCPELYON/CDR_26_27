#!/usr/bin/env python3
"""Run the real firmware ELF in Renode and check its behaviour.

The board is the STM32G473 platform of this folder (stm32g473.repl) with a
simulated MPU6050 and two simulated MKS SERVO42D on FDCAN2. The script drives
Renode through its monitor (TCP) and talks to the firmware through the bench
console (USART1, TCP), advancing virtual time explicitly so every run is
deterministic.

    python3 renode/run_renode_tests.py --renode /path/to/renode [--elf build/fw/app/motors_g473.elf]
"""
import argparse
import math
import os
import re
import socket
import subprocess
import sys
import time

HERE = os.path.dirname(os.path.abspath(__file__))
REPO = os.path.abspath(os.path.join(HERE, "..", "..", "..", ".."))
CATALOG_PACKAGE = os.path.join(REPO, "software", "ros2_ws", "src", "galileo_can_catalog")
MONITOR_PORT = 12345
UART_PORT = 3456


def load_catalog():
    """The CAN catalogue the firmware is built from, read by the Pi's own package (PyYAML)."""
    if CATALOG_PACKAGE not in sys.path:
        sys.path.insert(0, CATALOG_PACKAGE)
    from galileo_can_catalog import load_catalog as load  # noqa: PLC0415

    return load(os.path.join(CATALOG_PACKAGE, "config", "catalog.yaml"))


class Monitor:
    def __init__(self, port):
        deadline = time.time() + 60
        while True:
            try:
                self.s = socket.create_connection(("127.0.0.1", port), timeout=120)
                break
            except OSError:
                if time.time() > deadline:
                    raise
                time.sleep(0.5)
        self.buf = b""
        # The monitor only prints its prompt after the first command.
        self.cmd("version")

    def _until_prompt(self, line):
        # Wait for the echo of this command followed by a prompt, so a stray
        # prompt left by an earlier command cannot be taken as the answer.
        echo = line.encode()
        while True:
            at = self.buf.rfind(echo)
            if at >= 0 and re.search(rb"\([\w-]+\) $", self.buf[at:]):
                break
            chunk = self.s.recv(4096)
            if not chunk:
                raise RuntimeError("monitor closed")
            self.buf += re.sub(rb"\xff[\xfb-\xfe].", b"", chunk)  # telnet negotiation
        out, self.buf = self.buf[at + len(echo):], b""
        return out.decode(errors="replace")

    def cmd(self, line):
        self.s.sendall(line.encode() + b"\r\n")
        out = self._until_prompt(line)
        lines = [l for l in out.replace("\r", "").split("\n")
                 if l.strip() and not re.match(r"\([\w-]+\)", l)]
        text = "\n".join(lines)
        if "error" in text.lower():
            print(f"  monitor> {line}\n{text}")
        return text

    def value(self, line, bits=32):
        """Return a property or method result, printed by the monitor in hex."""
        text = self.cmd(line).strip().split("\n")[-1].strip()
        if text in ("True", "False"):
            return text == "True"
        v = int(text, 0)
        if bits and v >= 1 << (bits - 1) and v < 1 << bits:
            v -= 1 << bits  # signed 32-bit result
        return v

    def run_for(self, seconds):
        self.cmd(f'emulation RunFor "{seconds}"')

    def run_for_then(self, seconds, queries):
        """Run for seconds, then return what each query printed, all on one
        monitor line. The monitor's shell keeps every line that differs from
        the one before it in a history it rewrites whole to disk after each
        command: a loop that repeats this same line leaves that history as it
        is, where separate commands make it grow without end."""
        line = "; ".join([f'emulation RunFor "{seconds}"', *queries])
        self.s.sendall(line.encode() + b"\r\n")
        # From the echo to the first prompt, one line per query, an empty
        # result included; RunFor prints nothing.
        lines = self._until_prompt(line).replace("\r", "").split("\n")[1:]
        lines = lines[:next(i for i, l in enumerate(lines) if re.match(r"\([\w-]+\) ", l))]
        if len(lines) != len(queries):
            raise RuntimeError(f"monitor> {line}\n" + "\n".join(lines))
        return lines


class Console:
    def __init__(self, port):
        deadline = time.time() + 30
        while True:
            try:
                self.s = socket.create_connection(("127.0.0.1", port), timeout=0.2)
                break
            except OSError:
                if time.time() > deadline:
                    raise
                time.sleep(0.3)
        self.text = ""

    def drain(self):
        while True:
            try:
                chunk = self.s.recv(65536)
            except socket.timeout:
                break
            if not chunk:
                break
            self.text += chunk.decode(errors="replace")
        return self.text

    def send(self, line):
        self.s.sendall(line.encode() + b"\r")


class RobotBus:
    """FDCAN3 seen from the Pi: frames encoded and decoded by the catalogue."""

    def __init__(self, mon, catalog):
        self.mon = mon
        self.catalog = catalog

    def send(self, name, **values):
        message = self.catalog.message(name)
        self.mon.cmd(f'sysbus.fdcan3 InjectFrame {message.identifier:#x} "{message.encode(values).hex()}"')

    def last_query(self, name):
        """The monitor command printing the last frame of this message the board sent."""
        return f"sysbus.fdcan3 LastFrame {self.catalog.message(name).identifier:#x}"

    def decode(self, name, text):
        """What last_query printed, decoded; None if the board never sent it."""
        text = text.strip().strip('"')
        return self.catalog.message(name).decode(bytes.fromhex(text)) if re.fullmatch(r"(?:[0-9A-Fa-f]{2})+", text) else None

    def last(self, name):
        """The last frame of this message the board sent, decoded; None if none."""
        return self.decode(name, self.mon.cmd(self.last_query(name)))


class Checker:
    def __init__(self):
        self.failures = 0
        self.count = 0

    def check(self, cond, what, detail=""):
        self.count += 1
        status = "PASS" if cond else "FAIL"
        print(f"[{status}] {what}" + (f"  ({detail})" if detail and not cond else ""))
        if not cond:
            self.failures += 1


def verdict(text, item):
    m = None
    for m in re.finditer(rf"^{item}\s+(\w+)\s*(.*)$", text, re.M):
        pass
    return (m.group(1), m.group(2).strip()) if m else (None, "")


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--renode", required=True)
    ap.add_argument("--elf", default=os.path.join(HERE, "..", "build", "fw", "app", "motors_g473.elf"))
    args = ap.parse_args()

    proc = subprocess.Popen(
        [args.renode, "--disable-gui", "--plain", "--port", str(MONITOR_PORT)],
        stdout=subprocess.DEVNULL, stderr=subprocess.STDOUT)
    ck = Checker()
    try:
        mon = Monitor(MONITOR_PORT)
        out = mon.cmd(f"$elf=@{os.path.abspath(args.elf)}")
        out = mon.cmd(f"include @{os.path.join(HERE, 'motor_board.resc')}")
        if "rror" in out:
            print(out)
            return 2
        con = Console(UART_PORT)

        # Boot and self-test (the gyro calibration takes 200 x 2 ms).
        mon.run_for("1.5")
        text = con.drain()
        ck.check("Galileo motor board G473" in text, "banner printed on USART1", text[:200])
        ck.check("--- self-test ---" in text, "self-test report printed")
        expected = {
            "CLOCK_HSE": "PASS", "VDDA": "PASS", "VBAT": "PASS", "IMU_ID": "PASS", "IMU_DATA": "PASS",
            "IMU_GYRO_BIAS": "PASS", "CAN_MOT_LOOP": "PASS", "CAN_SYS_LOOP": "PASS",
            "MKS_LEFT": "PASS", "MKS_RIGHT": "PASS", "ENC_LEFT": "WARN", "ENC_RIGHT": "WARN",
        }
        for item, want in expected.items():
            got, detail = verdict(text, item)
            ck.check(got == want, f"self-test {item} = {want}", f"got {got} {detail}")
        got, detail = verdict(text, "VBAT")
        m = re.search(r"([\d.]+) V", detail)
        ck.check(m is not None and abs(float(m.group(1)) - 24.0) < 0.2, "VBAT measured 24 V through VREFINT", detail)
        ck.check("watchdog" not in text, "no watchdog reset")

        ck.check("RNG failed" not in text, "boot identifier drawn by the RNG")

        # The catalogue's periodic frames on the robot bus, at their rates;
        # dock_result is only repeated once a docking concluded, none yet.
        catalog = load_catalog()
        bus = RobotBus(mon, catalog)
        rate = sum(1.0 / m.period for name, m in catalog.messages.items()
                   if m.sender == "board" and m.period and name != "dock_result")
        before = mon.value("sysbus.fdcan3 TxFrames", bits=0)
        mon.run_for("1")
        after = mon.value("sysbus.fdcan3 TxFrames", bits=0)
        ck.check(abs(after - before - rate) <= 3, f"catalogue frames at {rate:.0f} per second", f"{after - before}")
        beat = bus.last("motors_heartbeat")
        ck.check(beat is not None and beat["boot_id"] != 0 and "link_open" not in beat["status"],
                 "heartbeat with a boot identifier, link closed", f"{beat}")

        # Motors: enabled from the console, speed held by the lease.
        con.send("lease 1000")
        con.send("en all 1")
        mon.run_for("0.1")
        ck.check(mon.value("sysbus.fdcan2 MksEnabled 1") is True, "left SERVO42D enabled")
        con.send("spd all 120")
        mon.run_for("0.1")
        left = mon.value("sysbus.fdcan2 MksSpeed 1")
        right = mon.value("sysbus.fdcan2 MksSpeed 2")
        ck.check(left == 120, "left motor at +120 rpm", f"{left}")
        ck.check(right == -120, "right motor mirrored at -120 rpm", f"{right}")
        mon.run_for("1.2")
        left = mon.value("sysbus.fdcan2 MksSpeed 1")
        ck.check(left == 0, "lease expiry stopped the motors", f"{left}")
        ck.check("lease expired" in con.drain(), "lease expiry reported on the console")

        # Encoders: one caster turn on each side = straight line of pi * D.
        mon.cmd("sysbus WriteDoubleWord 0x40000024 8000")   # TIM2 CNT (ENC1, left)
        mon.cmd("sysbus WriteDoubleWord 0x40000824 8000")   # TIM4 CNT (ENC2, right)
        mon.run_for("0.6")
        con.send("status")
        mon.run_for("0.05")
        text = con.drain()
        m = re.findall(r"table x=([-\d.]+) y=([-\d.]+) th=([-\d.]+)deg", text)
        ck.check(bool(m), "status prints the pose")
        if m:
            x, y, th = map(float, m[-1])
            ck.check(abs(x - math.pi * 0.060) < 0.002, "odometry x = pi * 60 mm after one turn", f"x={x}")
            ck.check(abs(y) < 0.002 and abs(th) < 0.5, "no lateral drift or rotation", f"y={y} th={th}")
        ck.check("enc1 pos=8000" in text and "enc2 pos=8000" in text, "both counters read through TIM2/TIM4")

        # Gyro: a rate on the simulated IMU appears in the status line.
        mon.cmd("sysbus.i2c3.mpu6050 GyroZ 20.0")
        mon.run_for("0.1")
        con.send("status")
        mon.run_for("0.05")
        text = con.drain()
        m = re.findall(r"gz=([-\d.]+)dps", text)
        ck.check(bool(m) and abs(float(m[-1]) - 20.0) < 0.2, "MPU6050 rate read over I2C3", m[-1] if m else "")
        mon.cmd("sysbus.i2c3.mpu6050 GyroZ 0.0")

        # Motion machine + velocity loop on the real binary. Renode has no
        # robot: the casters never turn, so the translation must start the
        # wheels, then stop them as BLOCKED after the stall window.
        con.drain()
        con.send("tr 0.5")
        mon.run_for("0.3")
        left = mon.value("sysbus.fdcan2 MksSpeed 1")
        right = mon.value("sysbus.fdcan2 MksSpeed 2")
        # The right motor is mirrored; the heading loop may trim a wheel by 1 rpm.
        ck.check(left > 0 and right < 0 and abs(left + right) <= 3, "translation drives both wheels forward",
                 f"{left} {right}")
        mon.run_for("0.6")
        text = con.drain()
        ck.check("motion blocked" in text, "no caster progress reported as BLOCKED", text[-200:])
        ck.check(mon.value("sysbus.fdcan2 MksSpeed 1") == 0 and mon.value("sysbus.fdcan2 MksSpeed 2") == 0,
                 "wheels stopped after BLOCKED")

        # The Pi link on the real binary (ADR-048).
        mon.cmd('sysbus.fdcan3 InjectFrame 0x123 "0102"')  # another node's frame
        bus.send("link_open", nonce=0x4242, fingerprint=catalog.fingerprint)
        mon.run_for("0.01")
        ack = bus.last("link_ack")
        ck.check(ack is not None and ack["verdict"] == "open" and ack["nonce"] == 0x4242
                 and ack["boot_id"] == beat["boot_id"], "link_open answered: open, same nonce and boot", f"{ack}")
        ident = bus.last("motors_identity")
        ck.check(ident is not None and ident["fingerprint"] == catalog.fingerprint, "identity: same catalogue")
        profile = bus.last("motors_profile")
        ck.check(profile is not None and abs(profile["linear_speed"] - 0.4) < 1e-3, "profile sent after the ack",
                 f"{profile}")
        bus.send("pose_bounds", req=1, x=0.01, y=0.01, theta=0.01)
        bus.send("pose_declare", req=1, x=1.0, y=1.0, theta=0.0)
        mon.run_for("0.03")
        declared = bus.last("pose_declared")
        ck.check(declared is not None and declared["verdict"] == "accepted", "declaration accepted", f"{declared}")
        twist = bus.last("estimate_twist")
        bounds = bus.last("estimate_bounds")
        ck.check(twist is not None and declared is not None and twist["revision"] == declared["revision"],
                 "estimates carry the declared revision", f"{twist}")
        ck.check(bounds is not None and abs(bounds["x"] - 0.01) < 0.002, "envelope set to the declared bounds",
                 f"{bounds}")
        con.drain()
        con.send("tr 0.5")
        mon.run_for("0.05")
        ck.check("the Pi link is open" in con.drain(), "the console no longer drives")

        bus.send("motion_caps", txn=1, linear_speed=0.3, angular_speed=1.0, linear_acceleration=0.5,
                 angular_acceleration=2.0)
        bus.send("motion_translate", txn=1, distance=0.5)
        for _ in range(15):
            bus.send("drive_grant", txn=1, allowed=True, duration=0.1)
            mon.run_for("0.02")
        status = bus.last("motion_status")
        left = mon.value("sysbus.fdcan2 MksSpeed 1")
        ck.check(status is not None and status["txn"] == 1 and status["state"] == "running" and left > 0,
                 "translation driven under the Pi's grants", f"{status} rpm={left}")
        mon.run_for("0.15")  # the grants stop: the board stops on its own
        status = bus.last("motion_status")
        ck.check(status is not None and status["state"] == "stopped" and status["cause"] == "expired",
                 "grant expired on the board: stopped", f"{status}")
        ck.check(mon.value("sysbus.fdcan2 MksSpeed 1") == 0 and mon.value("sysbus.fdcan2 MksSpeed 2") == 0,
                 "wheels stopped once the grant expired")

        # The core is not stuck in a fault handler.
        pc = mon.cmd("cpu PC")
        fault = mon.cmd("sysbus GetSymbolAddress \"HardFault_Handler\"")
        ck.check(pc.split()[-1] != fault.split()[-1] if pc and fault else True, "CPU running, not in HardFault", pc)
        con.send("help")
        mon.run_for("0.05")
        ck.check("spd <l|r|all>" in con.drain(), "console still responsive")
    finally:
        try:
            mon.cmd("quit")
        except Exception:
            pass
        proc.terminate()
        try:
            proc.wait(timeout=10)
        except subprocess.TimeoutExpired:
            proc.kill()

    print(f"\n{ck.count - ck.failures}/{ck.count} checks passed")
    return 1 if ck.failures else 0


if __name__ == "__main__":
    sys.exit(main())
