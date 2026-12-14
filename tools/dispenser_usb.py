#!/usr/bin/env python3
"""Persistent, non-pipelined USB console for Motor Board Controller 2.

No board is opened on import. All tests use simulated serial/time.
See motor_board_controller_2/USB_TESTING.md for upload and bench instructions.
"""

import argparse
from dataclasses import dataclass
from decimal import Decimal
import math
import os
import re
import signal
import sys
import time


ERRORS = ("None", "Busy", "MotorFault", "LeakFault", "ScaleFault", "Timeout",
          "BadArgs", "InvalidCommand", "Aborted", "HardwareLocked", "NotReady",
          "SequenceError", "LinkFault", "Interrupted", "OverLoad")
STATES = ("idle", "active", "motor fault", "leak fault", "scale fault", "timeout", "aborted",
          "reserved", "serial link fault", "interrupted operation", "overload")
PHASES = ("idle", "taring", "motor off delay", "relay settling", "running", "finishing", "fault")
PINS = (2, 3, 4, 5, 6, 7, 8, 9, 10, 11, 12, 25, 27, 29, 31, 33, 35, 37, 39, 41, 43, 45)
SAUCE_COUNT = 15
MILK_COUNT = len(PINS) - SAUCE_COUNT
NUMERIC_FIELDS = ("rc", "error", "status", "phase", "channel", "scale",
                  "weight_x10", "elapsed_x10", "commissioned", "usb")
HELP = """Commands (one at a time):
  list                              show motor names and channels
  status                            show controller, scales and last recorded weight
  beep                              test the idle Mega buzzer with one short beep
  clear                             clear recovered faults; never starts a motor
  abort                             stop and latch Aborted
  trigger Milk1 0.5                  timed LOW (0.1..600 seconds)
  trigger Sauce1 0.5 speed           timed HIGH; 'high' is also accepted here
  rinse 2.0                         timed HIGH rinser (0.1..600 seconds)
  dispense Milk1 120 50 50 45         grams, slowdown %, legacy soft %, timeout s
  help | quit
For grams, percentages and seconds, 20 and 20.0 mean the same. You can also use 20.5.
Starts wait for completion. Ctrl-C requests abort; an outstanding reply is read
first (up to --reply-timeout). This is not an independent emergency stop.
Use Sauce1..15 or Milk1..7. Trigger defaults to LOW speed.
"""


class SessionError(Exception):
    """An uncertain or incompatible session; do not send further commands."""


@dataclass(frozen=True)
class Request:
    wire: str
    command: str
    channel: int = 0
    wait_seconds: float = 0

    @property
    def starts(self):
        return self.command in ("trigger", "rinse", "dispense")


def motor_name(channel):
    if 1 <= channel <= SAUCE_COUNT:
        return f"Sauce{channel}"
    if SAUCE_COUNT < channel <= len(PINS):
        return f"Milk{channel - SAUCE_COUNT}"
    return "Rinser" if channel == 23 else "none"


def motor(text):
    match = re.fullmatch(r"(milk|m|sauce|s)([0-9]{1,2})", text.lower())
    if match:
        group, number = match[1], int(match[2])
        if group in ("sauce", "s") and 1 <= number <= SAUCE_COUNT:
            return number
        if group in ("milk", "m") and 1 <= number <= MILK_COUNT:
            return SAUCE_COUNT + number
    elif text.isascii() and text.isdecimal() and len(text) <= 2:
        pin = int(text)
        if pin in PINS:
            return PINS.index(pin) + 1
    raise ValueError("Use Sauce1..15 (s1..s15) or Milk1..7 (m1..m7).")


def number(text, minimum, maximum):
    if not re.fullmatch(r"[0-9]{1,4}(?:\.[0-9])?", text):
        raise ValueError("Use a whole number or one decimal place, for example 20 or 20.5.")
    value = Decimal(text)
    if not Decimal(str(minimum)) <= value <= Decimal(str(maximum)):
        raise ValueError(f"Value must be between {minimum} and {maximum}.")
    return float(value)


def parse_request(line):
    if len(line) > 119 or any(ord(ch) < 32 and ch != "\t" or ord(ch) > 126 for ch in line):
        raise ValueError("Enter one ASCII command, without control characters (maximum 119 characters).")
    parts = line.split()
    if not parts:
        raise ValueError("Enter a command; use help for syntax.")
    command = parts[0].lower()
    if command in ("status", "clear", "abort", "help", "list", "beep") and len(parts) == 1:
        return Request(command, command)
    if command == "trigger" and len(parts) in (3, 4):
        channel = motor(parts[1])
        duration = number(parts[2], 0.1, 600)
        rail = parts[3].lower() if len(parts) == 4 else "low"
        if rail not in ("low", "high", "speed", "s"):
            raise ValueError("Choose low or high motor speed. The speed option also selects HIGH.")
        wire = f"trigger {motor_name(channel)} {parts[2]}" + (" speed" if rail != "low" else "")
        return Request(wire, command, channel, duration + 5)
    if command == "rinse" and len(parts) == 2:
        duration = number(parts[1], 0.1, 600)
        return Request(f"rinse {parts[1]}", command, 23, duration + 5)
    if command == "dispense" and len(parts) == 6:
        channel = motor(parts[1])
        number(parts[2], 0.1, 999)
        number(parts[3], 0, 100)
        number(parts[4], 0, 100)
        timeout = number(parts[5], 1, 600)
        # Earlier Mega firmware accepts whole-second timeouts only as digits.
        wire = " ".join((command, motor_name(channel), *parts[2:5], f"{timeout:g}"))
        return Request(wire, command, channel, timeout + 5)
    raise ValueError("Unknown command or wrong argument count; use help for syntax.")


def parse_response(line):
    fields = {}
    for token in line.split():
        key, sep, value = token.partition("=")
        if not sep or not key or not value or key in fields:
            raise SessionError("Malformed board reply; session stopped.")
        fields[key] = value
    if "rc" in fields and "usb" not in fields:
        raise SessionError("Older USB firmware detected. Upload the complete updated sketch manually; no start was sent.")
    required = {*NUMERIC_FIELDS, "kind", "cmd", "ack"}
    if not required <= fields.keys():
        raise SessionError("Incomplete board reply; session stopped.")
    for key in NUMERIC_FIELDS:
        if not re.fullmatch(r"[0-9]{1,5}", fields[key]):
            raise SessionError(f"Invalid {key} in board reply.")
        fields[key] = int(fields[key])
    limits = {"rc": 1, "error": len(ERRORS) - 1, "status": len(STATES) - 1, "phase": 6, "channel": 23,
              "scale": 2, "weight_x10": 9990, "elapsed_x10": 65535, "commissioned": 1}
    if fields["usb"] != 2 or any(fields[k] > limit for k, limit in limits.items()):
        raise SessionError("Unsupported USB version or out-of-range board reply.")
    if fields["kind"] not in ("boot", "reply") or fields["ack"] not in ("state", "ok", "accepted", "rejected"):
        raise SessionError("Unknown reply kind or acknowledgement.")
    if fields["rc"] != int(fields["error"] != 0):
        raise SessionError("Inconsistent command result.")
    state, phase = fields["status"], fields["phase"]
    if (state == 0 and phase != 0 or state == 1 and phase not in range(1, 6)
            or state == 7 or state >= 2 and phase != 6):
        raise SessionError("Inconsistent controller state.")
    return fields


def describe(response):
    r = response
    fields = [PHASES[r["phase"]] if r["status"] == 1 else STATES[r["status"]]]
    if r["channel"]:
        fields.append(motor_name(r["channel"]))
    if r["status"] == 10:
        fields.append("weight >999.0 g")
    elif r["weight_x10"]:
        fields.append(f"last weight {r['weight_x10'] / 10:.1f} g")
    if r["channel"] or r["elapsed_x10"]:
        fields.append(f"elapsed {r['elapsed_x10'] / 10:.1f} s")
    if r["error"]:
        fields.append(f"error {ERRORS[r['error']]} ({r['error']})")
    for name in ("sauce", "milk"):
        state = r.get(name + "_scale")
        if state:
            fields.append(f"{name.title()} scale={state.replace('_', ' ')}")
    if not r["commissioned"]:
        fields.append("motor commands locked")
    return " | ".join(fields)


class Client:
    def __init__(self, port, reply_timeout=1.5, startup_wait=3.0, poll_interval=0.25,
                 clock=time.monotonic, sleep=time.sleep, emit=print, cancelled=lambda: False):
        for name, value, low, high in (("reply timeout", reply_timeout, 0.1, 10),
                                      ("startup wait", startup_wait, 1, 15),
                                      ("poll interval", poll_interval, 0.05, 2)):
            if not math.isfinite(value) or not low <= value <= high:
                raise ValueError(f"{name} must be {low}..{high} seconds.")
        self.port, self.clock, self.sleep, self.emit = port, clock, sleep, emit
        self.reply_timeout, self.startup_wait, self.poll_interval = reply_timeout, startup_wait, poll_interval
        self.cancelled = cancelled
        self.buffer = bytearray()
        self._prefix = ""
        self.ready = False
        self.in_flight = False

    def _line(self, deadline):
        while self.clock() < deadline:
            self.port.timeout = min(0.05, max(0, deadline - self.clock()))
            byte = self.port.read(1)
            if not byte:
                continue
            self.buffer.extend(byte)
            if len(self.buffer) > 1024:
                raise SessionError("Overlong serial reply; session stopped.")
            if byte == b"\n":
                try:
                    line = self.buffer.decode("ascii").strip("\r\n")
                except UnicodeDecodeError as error:
                    raise SessionError("Non-ASCII serial reply; check firmware and baud rate.") from error
                self.buffer.clear()
                if line:
                    return line
        return None

    def _exchange(self, wire, expected):
        if self.in_flight:
            raise SessionError("A command is already awaiting its reply.")
        self.in_flight = True
        try:
            data = (self._prefix + wire + "\n").encode("ascii")
            if self.port.write(data) != len(data):
                raise SessionError("Partial serial write; command outcome unknown. Do not retry a start.")
            deadline = self.clock() + self.reply_timeout
            # No flush(): pySerial flush can wait indefinitely for a broken link.
            while True:
                line = self._line(deadline)
                if line is None:
                    raise SessionError(f"No complete reply to {expected}; command outcome unknown. Do not retry a start.")
                if line.startswith("Boot | ") or (expected != "help" and line.startswith("Motor Board Controller 2")):
                    raise SessionError("Board reset during the session. Outcome unknown. No restart was sent.")
                # A Serial Monitor notice can already be on the wire when CAN
                # switches the Mega to reply-only mode. Only allow it at sync.
                if wire == "\x18" and (line.startswith("[event] ")
                                        or line in ("Manual speed=HIGH", "Manual speed=LOW")):
                    self.emit(line)
                    continue
                if expected in ("help", "list") and not line.startswith(("kind=", "rc=")):
                    self.emit(line)
                    continue
                response = parse_response(line)
                if response["kind"] == "boot":
                    raise SessionError("Board reset during the session; operation outcome unknown. No restart was sent.")
                if response["cmd"] != expected:
                    raise SessionError(f"Unexpected reply to {response['cmd']} while awaiting {expected}; session stopped.")
                if expected == "abort":
                    # 0x0202 reports the resulting fault. Older builds acknowledged
                    # the stop with error=0 and only identified the fault in status.
                    fault = {2: 2, 3: 3, 4: 4, 5: 5, 6: 8, 8: 12, 9: 13, 10: 14}.get(response["status"])
                    if fault is None or response["error"] not in (0, fault):
                        raise SessionError("Abort reply does not confirm a latched fault.")
                    ack = "state" if response["rc"] else "ok"
                else:
                    ack = ("state" if expected == "status" else "rejected" if response["rc"] else
                           "accepted" if expected in ("trigger", "rinse", "dispense") else "ok")
                if response["ack"] != ack:
                    raise SessionError("Unexpected acknowledgement; session stopped.")
                return response
        except (OSError, SessionError) as error:
            self.ready = False
            if isinstance(error, SessionError):
                raise
            raise SessionError(f"Serial I/O failed: {error}. Outcome unknown; no reconnect or retry.") from error
        finally:
            self.in_flight = False

    def connect(self):
        self.ready = False
        self._prefix = ""
        self.emit("Waiting for possible Mega reset/startup; no motor command will be sent.")
        try:
            deadline = self.clock() + self.startup_wait
            while self._line(deadline) is not None:
                pass  # Old output/boot banners cannot acknowledge a new command.
            if self.buffer:
                raise SessionError("Partial startup output; session not synchronized.")
            # Poison an unfinished command from a prior terminal session. A bare
            # newline could accidentally complete a partly transmitted start.
            sync = self._exchange("\x18", "invalid")
            if sync["error"] != 6:
                raise SessionError("USB synchronization was not acknowledged as BadArgs.")
            # Existing USB v2 boards use machine replies unconditionally.
            # New boards advertise the per-command prefix in the sync reply.
            prefix = sync.get("prefix", "")
            if prefix not in ("", "@"):
                raise SessionError("Unsupported USB command prefix.")
            self._prefix = prefix
            response = self._exchange("status", "status")
        except OSError as error:
            raise SessionError(f"Serial startup failed: {error}.") from error
        self.ready = True
        self.emit("Connected: " + describe(response))
        return response

    def command(self, request):
        if not self.ready:
            raise SessionError("Session is not synchronized. Reconnect manually; do not repeat an uncertain dose.")
        response = self._exchange(request.wire, request.command)
        if request.command == "abort":
            self.emit("ABORT ACKNOWLEDGED: " + describe(response))
            return response
        if response["rc"]:
            self.emit(("STATE: " if request.command == "status" else "REJECTED: ") + describe(response))
            return response
        if request.command == "beep":
            self.emit("Buzzer test | 1 short beep")
        elif request.starts:
            if response["status"] != 1 or response["channel"] != request.channel:
                self.ready = False
                raise SessionError("Start reply does not identify the requested active operation; outcome unknown.")
            self.emit("ACCEPTED (not completed): " + describe(response))
        else:
            self.emit("STATE: " + describe(response))
        return response

    def run(self, request):
        if request.starts and self.cancelled():
            self.emit("Start cancelled locally before transmission.")
            return self.command(parse_request("abort"))
        started = self.clock()
        response = self.command(request)
        if self.cancelled() and request.command != "abort":
            return self.command(parse_request("abort"))
        if not request.starts or response["rc"]:
            return response
        deadline = started + request.wait_seconds
        previous = response
        while True:
            if self.cancelled():
                # Only reached after the outstanding response was consumed.
                return self.command(parse_request("abort"))
            if self.clock() >= deadline:
                self.ready = False
                raise SessionError("Completion wait expired; operation outcome unknown. No start was retried.")
            self.sleep(min(self.poll_interval, max(0, deadline - self.clock())))
            if self.cancelled():
                continue
            response = self._exchange("status", "status")
            if self.cancelled():
                return self.command(parse_request("abort"))
            if response["status"] >= 2:
                self.emit("STOPPED: " + describe(response))
                return response
            if (response["channel"] != request.channel or response["scale"] != previous["scale"]
                    or response["elapsed_x10"] < previous["elapsed_x10"]):
                self.ready = False
                raise SessionError("Operation changed or was reset/cleared; completion cannot be attributed to this start.")
            if response["status"] == 0:
                self.emit("COMPLETED (controller idle): " + describe(response))
                return response
            if response["phase"] != previous["phase"]:
                self.emit("PROGRESS: " + describe(response))
            previous = response


def bounded_float(low, high):
    def parse(text):
        try:
            value = float(text)
        except ValueError as error:
            raise argparse.ArgumentTypeError("Expected seconds.") from error
        if not math.isfinite(value) or not low <= value <= high:
            raise argparse.ArgumentTypeError(f"Must be {low}..{high} seconds.")
        return value
    return parse


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--port", required=True, help="Explicit port, e.g. /dev/ttyACM0 or COM5; never auto-discovered")
    parser.add_argument("--reply-timeout", type=bounded_float(0.1, 10), default=1.5)
    parser.add_argument("--startup-wait", type=bounded_float(1, 15), default=3.0)
    parser.add_argument("--poll-interval", type=bounded_float(0.05, 2), default=0.25)
    args = parser.parse_args(argv)
    if not sys.stdin.isatty():
        parser.error("Use an interactive terminal. Piped start sequences are deliberately unsupported.")
    try:
        import serial
    except ImportError:
        print("Install pySerial: python3 -m pip install -r tools/requirements-usb.txt", file=sys.stderr)
        return 2
    port = None
    want_abort = False
    at_prompt = False

    def interrupt(_signum, _frame):
        nonlocal want_abort
        want_abort = True
        if at_prompt:
            raise KeyboardInterrupt

    old_handler = signal.signal(signal.SIGINT, interrupt)
    try:
        options = dict(port=args.port, baudrate=115200, bytesize=serial.EIGHTBITS,
                       parity=serial.PARITY_NONE, stopbits=serial.STOPBITS_ONE,
                       timeout=0.05, write_timeout=args.reply_timeout,
                       xonxoff=False, rtscts=False, dsrdtr=False)
        if os.name == "posix":
            options["exclusive"] = True
        port = serial.Serial(**options)
        client = Client(port, args.reply_timeout, args.startup_wait, args.poll_interval,
                        cancelled=lambda: want_abort)
        client.connect()
        print(HELP)
        while True:
            if want_abort:
                client.command(parse_request("abort"))
                want_abort = False
            try:
                at_prompt = True
                line = input("dispenser> ").strip()
            except KeyboardInterrupt:
                print()
                continue
            except EOFError:
                break
            finally:
                at_prompt = False
            if not line:
                continue
            if line.lower() in ("quit", "exit"):
                break
            try:
                request = parse_request(line)
            except ValueError as error:
                print(f"INPUT: {error}")
                continue
            if request.command == "help":
                print(HELP)
                continue
            client.run(request)
            want_abort = False
        print("Disconnected. Closing a serial connection is not a confirmed abort.")
        return 0
    except (OSError, SessionError) as error:
        print(f"SESSION STOPPED: {error}", file=sys.stderr)
        print("No automatic reconnect, clear, or start retry. A motor may still be running; "
              "use the independent stop if needed. Reconcile the dose before another start.", file=sys.stderr)
        if want_abort:
            print("Requested abort could not be confirmed.", file=sys.stderr)
        return 2
    finally:
        signal.signal(signal.SIGINT, old_handler)
        if port is not None:
            try:
                port.close()
            except OSError:
                pass  # A disconnected port must not hide the original result.


if __name__ == "__main__":
    raise SystemExit(main())
