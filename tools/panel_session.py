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


def arguments(request):
    """Whitelist only the Mega operations and named lines in the panel."""
    op = request["op"]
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
            if addr != 0x200 or size != 8 or data[2] != 0x17:
                raise ValueError("Unexpected frame")
            if data[1] != 1 and not (data[1] == 2 and data[3] == 1):
                raise ValueError("Only dispenser controls are allowed")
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

    async def refresh(self, wand=False):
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
            if wand and not self.job_active():
                value = await self.dev.getSteamWandStatus()
                emit("wand", value=value)
        except Exception as exc:  # noqa: BLE001 - never strand the panel on a driver error
            self.last_read = 0
            emit("unavailable", nano=False, error=str(exc))
        finally:
            emit("refresh_done")

    def job_active(self):
        return any(t and not t.done() for t in (self.job, self.stop))

    async def action(self, op, method, args):
        if op != "abort":
            self.dev.link.bus.started = False
        try:
            result = await getattr(self.dev, method)(*args)
        except Exception as exc:  # noqa: BLE001 - never strand the panel on a driver error
            result = {"success": False, "error": str(exc)}
        ok = result.get("success") and result.get("completed")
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
                self.query = asyncio.create_task(self.refresh(req.get("wand", False)))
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
        if op == "abort":
            if self.stop and not self.stop.done():
                raise ValueError("Abort pending")
            self.stop = asyncio.create_task(self.action(op, method, args))
            return
        if self.job_active():
            raise ValueError("Only one command at a time")
        if not self.last_read or time.monotonic() - self.last_read > 8:
            raise ValueError("Refresh before sending a command")
        if self.review and op != "clear":
            raise ValueError("Inspect delivery and clear the fault first")
        self.job = asyncio.create_task(self.action(op, method, args))

    async def shutdown(self):
        try:
            if self.job and not self.job.done() and self.dev.busy:
                # Prevent a pending preflight from starting after the PC disappears.
                self.dev.busy[1].set()
                if self.dev.link.bus.started and not self.dev.stopping:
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
