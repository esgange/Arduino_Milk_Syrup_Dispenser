"""PC-side SSH and input validation. All transport work happens off the Tk thread."""

import base64
import json
import queue
import re
import threading
import time
import zlib
from pathlib import Path

import paramiko

HOST = "192.168.169.120"
USER = "barnspi"


def quantity(text, label, low, high):
    text = text.strip()
    if not re.fullmatch(r"[0-9]{1,4}(\.[0-9])?", text) or not low <= float(text) <= high:
        raise ValueError(f"{label} must be {low}–{high} with at most one decimal place.")
    return float(text)


def wand_command(mode, values):
    if mode == "init":
        return {"op": "wand_init", "seconds": quantity(values["init_time"], "Duration", 0.1, 600)}
    if mode == "froth":
        return {
            "op": "wand_froth",
            "target": quantity(values["target"], "Temperature (°C)", 0.1, 6553.5),
            "timeout": quantity(values["froth_time"], "Timeout", 0.1, 600),
        }
    if mode == "clean":
        times = {
            k: quantity(values[k], k.title() + " time", 0, 600)
            for k in ("valve", "steam", "standby")
        }
        if not any(times.values()):
            raise ValueError("Set at least one cleaning interval above zero.")
        return {"op": "wand_clean", **times}
    raise ValueError("Unknown wand operation")


def command(mode, line, values):
    if mode == "rinse":
        return {"op": mode, "seconds": quantity(values["seconds"], "Rinse seconds", 0.1, 600)}
    if not re.fullmatch(r"Sauce(1[0-5]|[1-9])|Milk[1-7]", line):
        raise ValueError("Choose a sauce or milk line.")
    if mode == "trigger":
        return {
            "op": mode,
            "line": line,
            "seconds": quantity(values["seconds"], "Run seconds", 0.1, 600),
            "high": values["speed"] == "HIGH",
        }
    if mode != "dispense":
        raise ValueError("Unknown mode")
    return {
        "op": mode,
        "line": line,
        "grams": quantity(values["grams"], "Target grams", 0.1, 999),
        "slow": quantity(values["slow"], "Slowdown %", 0, 100),
        "soft": quantity(values["soft"], "Soft cutoff %", 0, 100),
        "timeout": quantity(values["timeout"], "Timeout seconds", 1, 600),
    }


def line_label(n):
    if n == 23:
        return "Rinser"
    if 1 <= n <= 22:
        return f"Sauce{n}" if n < 16 else f"Milk{n - 15}"
    return "—"


class Connection(threading.Thread):
    def __init__(self, password=None, host=HOST):
        super().__init__(daemon=True)
        self.password = password
        self.host = host
        self.events = queue.Queue()
        self.outbound = queue.Queue()
        self.exit = threading.Event()
        self.last_ui = time.monotonic()
        self.serial = 0

    def send(self, op, **kw):
        self.serial += 1
        self.outbound.put(dict(op=op, id=self.serial, **kw))

    def run(self):
        ssh = paramiko.SSHClient()
        try:
            keys = Path.home() / ".ssh/known_hosts"
            if keys.is_file():
                ssh.load_host_keys(str(keys))
            if not ssh.get_host_keys().lookup(self.host):
                raise ValueError("Unknown Pi host. Verify its SSH key in a terminal first.")
            ssh.connect(
                self.host,
                username=USER,
                password=self.password,
                timeout=5,
                look_for_keys=not self.password,
                allow_agent=not self.password,
                auth_timeout=6,
                banner_timeout=6,
            )
            self.password = None
            # Only static program text goes in the command. Requests use SSH stdin.
            source = Path(__file__).with_name("panel_session.py").read_bytes()
            body = base64.b64encode(zlib.compress(source)).decode("ascii")
            cmd = f"""python3 -B -u -c 'import zlib,base64;exec(zlib.decompress(base64.b64decode("{body}")))'"""
            channel = ssh.get_transport().open_session(timeout=5)
            channel.settimeout(3)
            channel.exec_command(cmd)
            self.pump(channel)
        except paramiko.BadHostKeyException:
            self.events.put(
                {
                    "kind": "lost",
                    "error": "Pi host key changed. Check the host before reconnecting.",
                }
            )
        except (paramiko.AuthenticationException, paramiko.PasswordRequiredException):
            self.events.put({"kind": "password"})
        except paramiko.SSHException as exc:
            if not self.password and "authentication" in str(exc).lower():
                self.events.put({"kind": "password"})
            else:
                self.events.put({"kind": "lost", "error": str(exc)})
        except Exception as exc:  # noqa: BLE001 - report any SSH worker failure to the UI
            self.events.put({"kind": "lost", "error": str(exc) or "SSH connection lost"})
        finally:
            self.password = None
            ssh.close()

    def pump(self, channel):
        pending = b""
        stderr = b""
        ping = 0
        last_packet = time.monotonic()
        while not self.exit.wait(0.035):
            now = time.monotonic()
            if now - self.last_ui > 5:
                raise TimeoutError("Control window stopped responding.")
            if now - last_packet > 11:
                raise TimeoutError("No response from the Pi.")
            if now - ping > 1:
                channel.sendall(b'{"op":"ping"}\n')
                ping = now
            while not self.outbound.empty():
                channel.sendall(
                    json.dumps(self.outbound.get_nowait(), allow_nan=False).encode() + b"\n"
                )
            if channel.recv_stderr_ready():
                stderr = (stderr + channel.recv_stderr(4096))[-1500:]
            if channel.recv_ready():
                pending += channel.recv(16384)
                last_packet = now
                while b"\n" in pending:
                    line, pending = pending.split(b"\n", 1)
                    event = json.loads(line)
                    if event["kind"] != "pong":
                        self.events.put(event)
            elif channel.exit_status_ready() or channel.closed:
                detail = stderr.decode(errors="replace").strip().splitlines()
                raise ConnectionError(detail[-1][:190] if detail else "Pi session closed.")
        channel.sendall(b'{"op":"close"}\n')
