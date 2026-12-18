"""In-memory SSH helper for the Barns panel. No files, listeners or services installed."""

import asyncio
import importlib
import json
import os
import re
import socket
import sys
import time
from pathlib import Path

MOTION = ("dispense", "trigger", "rinse")
WAND = {
    "wand_init": ("initializeSteamWand", ("seconds",)),
    "wand_froth": ("froth", ("target", "timeout")),
    "wand_clean": ("cleanSteamWand", ("valve", "steam", "standby")),
    "wand_clear": ("clearSteamWandFault", ()),
    "wand_abort": ("abortSteamWand", ()),
    "wand_off": ("steamWandOff", ()),
}
STOPS = ("abort", "wand_abort", "wand_off")


def arguments(request):
    """Allow only the named panel operations, never an arbitrary gateway method."""
    op = request["op"]
    if op in WAND:
        method, fields = WAND[op]
        return method, [request[k] for k in fields]
    if op in ("beep", "clear", "abort"):
        return {"beep": "beep", "clear": "clearDispenserFault", "abort": "abortDispenser"}[op], []
    if op == "rinse":
        return "rinse", [request["seconds"]]
    match = re.fullmatch(r"(Sauce)(1[0-5]|[1-9])|(Milk)([1-7])", request["line"])
    if not match or op not in ("trigger", "dispense"):
        raise ValueError("Choose Sauce1–15 or Milk1–7")
    line = [int(match[2] or match[4])]
    if op == "trigger":
        line.extend([request["seconds"], request["high"]])
    else:
        line.extend(request[k] for k in ("grams", "slow", "soft", "timeout"))
    return op + (match[1] or match[3]), line


def emit(kind, **data):
    print(json.dumps(dict(kind=kind, **data), allow_nan=False), flush=True)


def check_frame(addr, size, data):
    if addr != 0x200 or size != 8 or data[2] != 0x17:
        raise ValueError("Unexpected frame")
    unit, opcode = data[1], data[3]
    # Both units share the command numbers. Only the Mega has dose fragments.
    if unit == 1 and opcode in (0x8A, 0x4A):
        return
    if unit not in (1, 2) or opcode not in (1, 2, 3, 4, 10, 11, 12, 0x8C):
        raise ValueError("Unexpected panel command")


def board():
    folder = Path.home() / "barns-api/automations_can_api"
    entry = (folder / "can2_protocol.py").read_text()
    package = re.search(
        r"^from (barns_gateway_[0-9a-f]+)\.gateway_bridge import open_gateway", entry, re.MULTILINE
    )
    if not package:
        raise RuntimeError("No compatible Barns gateway installed on the Pi")
    sys.path.insert(0, str(folder))
    g = importlib.import_module(package[1] + ".gateway")

    class Bus(g.SocketCAN):
        started = False

        async def send(self, packet):
            addr, size, data = g.CAN_FRAME.unpack(packet)
            check_frame(addr, size, data)
            await super().send(packet)
            if data[3] in (10, 11, 12):
                self.started = True

    class Link(g.Transport):
        async def exchange(self, unit, *parts):
            result = await super().exchange(unit, *parts)
            if unit == 1 and result.get("gateway") == 0 and "state" in result:
                emit("state", value=result)
            return result

    return g.Devices(Link(Bus("can0")))


class Session:
    def __init__(self, devices):
        self.dev = devices
        self.lock = None
        self.job = self.stop = self.query = None
        self.review = False
        self.last_read = 0.0
        self.wand = {}
        self.wand_read = 0.0
        self.wand_review = False
        self.running = None
        self.serial = 0

    def arm(self):
        if self.lock is None:
            # Abstract Linux address, no file on disk. Excludes other panel operators.
            lock = socket.socket(socket.AF_UNIX, socket.SOCK_STREAM)
            try:
                lock.bind("\0barns-test-panel-" + str(os.getuid()))
            except OSError:
                lock.close()
                raise ValueError("Another test panel already has manual control")
            self.lock = lock

    def release(self):
        if self.lock:
            self.lock.close()
            self.lock = None

    async def read_mega(self):
        try:
            state = await self.dev.getDispenserStatus()
            if state.get("gateway") != 0:
                self.last_read = 0
                emit("unavailable", nano=state.get("gateway") is not None, error=state.get("error"))
                return
            pages = {}
            for page in (1, 4, 3, 2):
                if self.stop and not self.stop.done():
                    return
                value = await self.dev.getDispenserStatus(page)
                if value.get("gateway") != 0:
                    self.last_read = 0
                    emit("unavailable", nano=True, error=value.get("error"))
                    return
                pages[str(page)] = value
            self.last_read = time.monotonic()
            emit("snapshot", state=state, pages=pages, review=self.review)
        except Exception as exc:  # noqa: BLE001 - never strand the panel on a driver error
            self.last_read = 0
            emit("unavailable", nano=False, error=str(exc))

    async def read_wand(self):
        watching_froth = self.running == "wand_froth" and self.dev.link.bus.started
        try:
            value = dict(await self.dev.getSteamWandStatus())
            if value.get("gateway") == 0 and "state" in value:
                elapsed = await self.dev.getSteamWandStatus(1)
                if self.stop and not self.stop.done():
                    return
                sample = await self.dev.getSteamWandTemperature()
                # Page 1 has no validity flag. Never substitute its raw temperature.
                value["elapsed"] = elapsed.get("elapsed")
                if sample.get("success"):
                    value["temperature_valid"] = sample["temperature_valid"]
                    value["temperature"] = sample["temperature"]
                else:
                    value["sensor_error"] = sample.get("error", "No temperature reply")
        except Exception as exc:  # noqa: BLE001 - the dispenser can still be online
            value = {"error": str(exc)}
        self.wand = value
        self.wand_read = time.monotonic() if "state" in value else 0
        emit("wand", value=value, review=self.wand_review)
        if (
            watching_froth
            and self.running == "wand_froth"
            and value.get("temperature_valid") is not True
            and self.stop is None
        ):
            emit("protect", error="Temperature lost during frothing. Requesting Wand OFF.")
            self.stop = asyncio.create_task(self.action("wand_off", "steamWandOff", []))

    async def refresh(self, wand=False, mega=True):
        try:
            if mega:
                await self.read_mega()
            if wand and not (self.stop and not self.stop.done()):
                await self.read_wand()
        finally:
            emit("refresh_done")

    def job_active(self):
        return any(t and not t.done() for t in (self.job, self.stop))

    async def action(self, op, method, args):
        if op not in STOPS:
            self.dev.link.bus.started = False
            self.running = op
        try:
            result = await getattr(self.dev, method)(*args)
        except Exception as exc:  # noqa: BLE001 - never strand the panel on a driver error
            result = {"success": False, "error": str(exc)}
        ok = result.get("success") and result.get("completed")
        if op not in STOPS:
            self.running = None
        if op in WAND:
            if op == "wand_clear" and ok:
                self.wand_review = False
            elif not ok or op == "wand_abort":
                self.wand_review = True
            self.wand_read = 0
            emit("result", op=op, value=result, review=self.wand_review)
            return
        if op == "clear" and ok:
            self.review = False
        if not ok and op in MOTION + ("abort",):
            self.review = True
        self.last_read = 0
        emit("result", op=op, value=result, review=self.review)

    def request(self, req):
        op = req["op"]
        if op == "ping":
            emit("pong")
            return
        if op == "refresh":
            if not (self.query and not self.query.done()):
                self.query = asyncio.create_task(
                    self.refresh(req.get("wand", False), req.get("mega", True))
                )
            return
        if op in ("arm", "release"):
            if self.job_active():
                raise ValueError("Wait for the current operation to finish")
            if op == "arm":
                self.arm()
            else:
                self.release()
            emit("mode", armed=bool(self.lock))
            return
        if not self.lock:
            raise ValueError("Enable manual tests first")
        if type(req.get("id")) is not int or req["id"] <= self.serial:
            raise ValueError("Duplicate command refused")
        self.serial = req["id"]
        method, args = arguments(req)
        if op in STOPS:
            if self.stop and not self.stop.done():
                raise ValueError("Stop pending")
            if self.running and (op in WAND) != (self.running in WAND):
                raise ValueError("Stop must address the running device")
            # Abort drives the wand motors. OFF is available even without status.
            if op == "wand_abort" and not (
                self.wand_read
                and self.wand.get("state") == 1
                and time.monotonic() - self.wand_read < 8
            ):
                raise ValueError("Abort requires an active wand. Use Wand OFF to disable outputs.")
            self.stop = asyncio.create_task(self.action(op, method, args))
            return
        if self.job_active():
            raise ValueError("Only one command at a time")
        last_read = self.wand_read if op in WAND else self.last_read
        if not last_read or time.monotonic() - last_read > 8:
            raise ValueError("Refresh before sending a command")
        if op in WAND:
            if self.wand.get("state") == 1:
                raise ValueError("Wand active")
            if op != "wand_clear" and (
                self.wand_review or self.wand.get("state") != 0 or not self.wand.get("success")
            ):
                raise ValueError("Inspect the wand and clear its state first")
            if op == "wand_froth" and self.wand.get("temperature_valid") is not True:
                raise ValueError("Frothing requires a valid thermocouple reading")
        elif self.review and op != "clear":
            raise ValueError("Inspect delivery and clear the fault first")
        self.stop = None
        self.job = asyncio.create_task(self.action(op, method, args))

    async def shutdown(self):
        try:
            if self.job and not self.job.done() and self.dev.busy:
                # Prevent a pending preflight from starting after the PC disappears.
                self.dev.busy[1].set()
                if self.dev.link.bus.started and not self.dev.stopping and not self.stop:
                    if self.dev.busy[0] == 2:
                        await self.dev.steamWandOff()
                    else:
                        await self.dev.abortDispenser()
            if self.stop and not self.stop.done():
                await self.stop
        finally:
            for task in (self.job, self.stop, self.query):
                if task and not task.done():
                    task.cancel()
            self.release()
            self.dev.link.bus.close()

    async def serve(self, reader):
        emit("ready")
        try:
            while True:
                line = await asyncio.wait_for(reader.readline(), timeout=6)
                if not line:
                    break
                req = json.loads(line)
                if req.get("op") == "close":
                    break
                try:
                    self.request(req)
                except (KeyError, TypeError, ValueError) as exc:
                    emit("refused", op=req.get("op"), error=str(exc))
                await asyncio.sleep(0)  # Admit this command before processing a later abort.
        finally:
            await self.shutdown()


async def main():
    reader = asyncio.StreamReader(limit=4096)
    await asyncio.get_running_loop().connect_read_pipe(
        lambda: asyncio.StreamReaderProtocol(reader), sys.stdin
    )
    await Session(board()).serve(reader)


if __name__ == "__main__":
    asyncio.run(main())
