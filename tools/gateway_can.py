#!/usr/bin/env python3
"""One SocketCAN request, one matched reply. Never resend a start."""
import argparse
from decimal import Decimal, InvalidOperation
import secrets
import struct
import time

import can

GATEWAY = ("OK", "Modbus timeout", "CRC error", "unsupported function",
           "invalid request", "Modbus exception", "busy", "unexpected reply or sequence",
           "writes disabled", "internal communication error")
FAULTS = ("None", "Busy", "MotorFault", "LeakFault", "ScaleFault", "Timeout",
          "BadArgs", "InvalidCommand", "Aborted", "HardwareLocked", "NotReady",
          "SequenceError", "LinkFault", "Interrupted", "OverLoad")
PHASES = ("idle", "taring", "motor off delay", "relay settling", "running", "finishing", "fault")
SCALES = ("unchecked", "online", "no reply", "invalid reply", "bus timeout",
          "sensor fault", "in use", "waiting", "taring", "ready")
COUNTERS = ("ok", "failed", "timeouts", "CRC", "CAN overflow", "bus off", "lost", "log drops")
COMMANDS = ("help", "list", "stats", "c.help", "status", "clear", "abort", "beep", "dispense", "trigger", "rinse",
            "c.status", "c.clear", "c.abort", "c.off", "c.init", "c.froth", "c.clean")


def integer(s):
    return int(s, 0)


def tenths(text):
    try:
        value = Decimal(text)
        if not value.is_finite() or not 0 <= value <= Decimal("6553.5"):
            raise ValueError("out of range")
        scaled = value * 10
        if int(scaled) != scaled:
            raise ValueError("use one decimal place")
        return int(scaled)
    except InvalidOperation as exc:
        raise ValueError("expected a number") from exc


def motor(token):
    token = token.lower()
    for name, base, count in (("sauce", 20, 15), ("milk", 10, 7), ("s", 20, 15), ("m", 10, 7)):
        if token.startswith(name) and token[len(name):].isdigit():
            index = int(token[len(name):])
            if 1 <= index <= count:
                return index + base
    raise ValueError("use Sauce1..15 or Milk1..7")


def frames(command, args, tid, unit=None, seq=None):
    """Return a list of complete data frames. FC17 staging has no intermediate ACK."""
    if command != "raw" and command not in COMMANDS:
        raise ValueError("unknown command")
    wand = command.startswith("c.")
    if unit is None:
        unit = 2 if wand else 1
    if not 1 <= unit <= 247 or not 0 <= tid <= 255:
        raise ValueError("invalid slave or transaction ID")
    if command == "raw":
        if len(args) != 3:
            raise ValueError("raw FUNCTION ADDRESS QUANTITY_OR_VALUE")
        fc, address, value = map(integer, args)
        if fc not in range(1, 7):
            raise ValueError("raw supports functions 1..6")
        return [struct.pack(">BBBHHB", tid, unit, fc, address, value, 0)]
    if unit != (2 if wand else 1):
        raise ValueError("use unit 1 for Mega or 2 for c.*")
    cmd = command.removeprefix("c.")

    def packet(op, a=0, b=0):
        return struct.pack(">BBBBHH", tid, unit, 0x17, op, a, b)

    if cmd == "help" and not args:
        return [packet(5)]
    if cmd in ("list", "stats") and len(args) <= 1:
        index = integer(args[0]) if args else 0
        if not 0 <= index <= (23 if cmd == "list" else 7):
            raise ValueError("invalid query index")
        return [packet(6 if cmd == "list" else 7, index)]
    if cmd == "status" and len(args) <= 1:
        page = integer(args[0]) if args else 0
        if not 0 <= page <= (2 if wand else 4):
            raise ValueError("invalid page")
        return [packet(1, page << 8)]
    if cmd in ("clear", "abort", "beep", "off") and not args:
        return [packet({"clear": 2, "abort": 3, "beep": 4, "off": 4}[cmd])]
    if wand:
        values = list(map(tenths, args))
        if cmd == "init" and len(values) == 1:
            return [packet(10, *values)]
        if cmd == "froth" and len(values) == 2:
            return [packet(11, *values)]
        if cmd == "clean" and len(values) == 3:
            return [packet(0x8C, *values[:2]), packet(12, values[2])]
    elif cmd in ("trigger", "dispense", "rinse"):
        if not seq or not 1 <= seq <= 65535:
            raise ValueError("read status 2 first, supply --seq NEXT_ID once")
        if cmd == "rinse" and len(args) == 1:
            return [packet(11, seq, tenths(args[0]))]
        if cmd == "trigger" and (len(args) == 2 or
                                 (len(args) == 3 and args[2] in ("speed", "s"))):
            flags = int(len(args) == 3)
            return [packet(0x8C, seq, motor(args[0]) << 8 | flags), packet(12, tenths(args[1]))]
        if cmd == "dispense" and len(args) == 5:
            grams, slow, soft, timeout = map(tenths, args[1:])
            return [packet(0x8A, seq, motor(args[0]) << 8), packet(0x4A, grams, slow),
                    packet(10, soft, timeout)]
    raise ValueError("invalid arguments, see --help")


def exchange(bus, requests, timeout=1.0, request_id=0x200, response_id=0x201):
    first = requests[0]
    for i, payload in enumerate(requests):
        if i:
            time.sleep(0.003)  # allow the two receive buffers to drain
        bus.send(can.Message(arbitration_id=request_id, data=payload, is_extended_id=False),
                 timeout=timeout)
    deadline = time.monotonic() + timeout
    while (remaining := deadline - time.monotonic()) > 0:
        msg = bus.recv(remaining)
        if msg is None:
            break
        data = bytes(msg.data)
        if (msg.arbitration_id == response_id and not msg.is_extended_id and
                not msg.is_remote_frame and not msg.is_error_frame and not msg.is_fd and
                len(data) == 8 and data[0] == first[0] and data[2:4] == first[1:3]):
            return data
    raise TimeoutError("no matching CAN reply, outcome unknown. Check status before any new action.")


def label(labels, n):
    return labels[n] if n < len(labels) else f"unknown({n})"


def decode(request, data):
    _, status, unit, fc, a, b, c, d = data
    if status:
        return label(GATEWAY, status) + (f" code={a}" if status == 5 else "")
    x, y = struct.unpack(">HH", data[4:])
    if fc in (5, 6):
        return f"address={x} value=0x{y:04X}"
    if fc in (1, 2):
        bits = int.from_bytes(data[4:], "little")
        return "bits=" + "".join(str(bits >> i & 1) for i in range(request[6]))
    if fc in (3, 4):
        return f"registers={[x, y][:request[6]]}"
    if request[3] == 5:
        names = {1: "status", 2: "clear", 3: "abort", 5: "help"}
        if unit == 1:
            names.update({4: "beep", 6: "list", 7: "stats", 10: "dispense", 11: "rinse", 12: "trigger"})
        else:
            names.update({4: "off", 10: "init", 11: "froth", 12: "clean"})
        enabled = [names[n] for n in sorted(names) if y & (1 << n)]
        return f"CAN revision={a} status pages=0..{b} commands=" + ", ".join(enabled)
    if request[3] == 6:
        if not a:
            return f"Sauce1..{b} Milk1..{c} Rinser={d}"
        if b == 3:
            return f"channel={a} Rinser (use rinse)"
        return f"channel={a} {label(('?', 'Milk', 'Sauce'), b)}{c} Modbus ID={d}"
    if request[3] == 7:
        return f"{COUNTERS[request[5]]}={int.from_bytes(data[4:], 'big')}"
    page = request[4] if request[3] == 1 else 0
    if page == 1:
        reading = f"weight={x / 10:.1f} g" if unit == 1 else f"raw_temperature={x / 10:.1f} C (unverified, use c.status 2)"
        return f"{reading} elapsed={y / 10:.1f} s"
    if page == 2 and unit == 2:
        if y == 3:
            return f"temperature={x / 10:.1f} C temperature_valid=true"
        if y == 2:
            return "temperature=invalid/open temperature_valid=false"
        return "temperature=unavailable temperature_valid=unknown"
    if page == 2:
        return f"next={x} last={y}"
    if page == 3:
        return f"firmware=0x{x:04X} enabled={c} scale={d}"
    if page == 4:
        return (f"Milk={label(SCALES, a)} Sauce={label(SCALES, b)} issue={c} "
                f"speed={'HIGH' if d & 1 else 'LOW'} extension={bool(d & 2)} weight_valid={bool(d & 4)}")
    summary = f"error={label(FAULTS, a)} system={b}"
    if unit == 1:
        summary += f" phase={label(PHASES, c)} channel={d}"
    return summary


def main():
    parser = argparse.ArgumentParser(description=__doc__,
        epilog="help | list [CHANNEL] | stats [INDEX] | raw FC ADDR VALUE | status [PAGE] | "
               "--seq ID dispense MOTOR G SLOW SOFT SEC | "
               "--seq ID trigger MOTOR SEC [speed] | --seq ID rinse SEC | "
               "c.init SEC | c.froth C SEC | c.clean VALVE STEAM STANDBY")
    parser.add_argument("--channel", default="can0")
    parser.add_argument("--tid", type=integer)
    parser.add_argument("--unit", type=integer)
    parser.add_argument("--seq", type=integer)
    parser.add_argument("--timeout", type=float, default=1)
    parser.add_argument("--request-id", type=integer, default=0x200)
    parser.add_argument("--response-id", type=integer, default=0x201)
    parser.add_argument("--dry-run", action="store_true")
    parser.add_argument("command", choices=("raw",) + COMMANDS)
    parser.add_argument("values", nargs="*")
    opts = parser.parse_args()
    try:
        tid = opts.tid if opts.tid is not None else secrets.randbelow(256)
        packets = frames(opts.command, opts.values, tid, opts.unit, opts.seq)
        for packet in packets:
            print(f"TX {opts.request_id:03X}", packet.hex(" ").upper())
        if opts.dry_run:
            return 0
        with can.Bus(interface="socketcan", channel=opts.channel) as bus:
            reply = exchange(bus, packets, opts.timeout, opts.request_id, opts.response_id)
        print(f"RX {opts.response_id:03X}", reply.hex(" ").upper(), decode(packets[-1], reply))
        if reply[1]:
            return 1
        # Link success alone does not confirm application acceptance.
        if packets[-1][2] == 0x17 and packets[-1][3] in (2, 3, 4, 10, 11, 12):
            error, state = reply[4:6]
            if opts.command in ("abort", "c.abort"):
                return int((error, state) != (8, 6))
            expected = 1 if packets[-1][3] >= 10 else 7 if opts.command == "c.off" else 0
            return int(error != 0 or state != expected)
        return 0
    except (can.CanError, OSError, ValueError, struct.error) as exc:
        parser.exit(2, f"{exc}\n")


if __name__ == "__main__":
    raise SystemExit(main())
