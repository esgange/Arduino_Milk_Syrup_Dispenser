"""Dispenser panel tests. No SSH login, connected CAN devices or orders."""

import asyncio
import os
import queue
import time
import unittest
from types import SimpleNamespace
from unittest.mock import AsyncMock, Mock, patch

from tools import panel_link as pc
from tools import panel_session as remote

DOSE = {"grams": "100", "slow": "90", "soft": "98", "timeout": "20"}


class Commands(unittest.TestCase):
    def test_named_lines(self):
        for i in range(1, 23):
            name = pc.line_label(i)
            call, args = remote.arguments(pc.command("dispense", name, DOSE))
            self.assertEqual(call, "dispenseSauce" if i <= 15 else "dispenseMilk")
            self.assertEqual(args, [i if i <= 15 else i - 15, 100, 90, 98, 20])
        for name in ("Motor1", "Milk8", "Sauce0", "Rinser", "23", "Sauce16"):
            with self.assertRaises(ValueError):
                pc.command("dispense", name, DOSE)
            with self.assertRaises(ValueError):
                remote.arguments(dict(op="dispense", line=name, **DOSE))

    def test_ranges(self):
        for field, value in (
            ("grams", "0"),
            ("grams", "999.1"),
            ("timeout", "0.9"),
            ("soft", "100.1"),
            ("slow", "-1"),
            ("timeout", "20.12"),
            ("grams", "NaN"),
            ("timeout", "601"),
        ):
            with self.assertRaises(ValueError):
                pc.command("dispense", "Milk1", {**DOSE, field: value})
        self.assertEqual(
            pc.command("dispense", "Milk1", {**DOSE, "timeout": "20.5"})["timeout"], 20.5
        )
        self.assertEqual(
            remote.arguments(pc.command("rinse", "", {"seconds": "0.5"})), ("rinse", [0.5])
        )
        for speed in ("LOW", "HIGH"):
            self.assertEqual(
                remote.arguments(pc.command("trigger", "Milk7", {"seconds": "1", "speed": speed})),
                ("triggerMilk", [7, 1, speed == "HIGH"]),
            )


class SessionTests(unittest.IsolatedAsyncioTestCase):
    def setUp(self):
        self.sent = patch.object(remote, "emit").start()
        self.addCleanup(patch.stopall)
        self.devices = SimpleNamespace(
            link=SimpleNamespace(bus=Mock(started=False)), busy=None, stopping=None
        )
        self.devices.getDispenserStatus = AsyncMock(return_value={"gateway": 0})
        self.devices.getSteamWandStatus = AsyncMock(return_value={"gateway": 1})
        self.devices.abortDispenser = AsyncMock(return_value={"success": True, "completed": True})
        self.devices.clearDispenserFault = AsyncMock(
            return_value={"success": True, "completed": True}
        )
        self.devices.dispenseSauce = AsyncMock(return_value={"success": False, "error": "No reply"})
        self.s = remote.Session(self.devices)
        self.addAsyncCleanup(self.s.shutdown)
        self.cmd = dict(id=1, **pc.command("dispense", "Sauce4", DOSE))

    async def test_no_start_unless_armed_and_fresh(self):
        await self.s.refresh(True)
        self.assertEqual(self.devices.getDispenserStatus.await_count, 5)
        with self.assertRaises(ValueError):
            self.s.request(self.cmd)
        self.s.lock = Mock()
        self.s.last_read = time.monotonic() - 10
        with self.assertRaises(ValueError):
            self.s.request(self.cmd)
        self.devices.dispenseSauce.assert_not_awaited()

    async def test_lost_reply_no_replay(self):
        self.s.lock = Mock()
        await self.s.refresh()
        self.s.request(self.cmd)
        with self.assertRaises(ValueError):
            self.s.request({**self.cmd, "id": 2})
        await self.s.job
        await self.s.refresh()
        self.assertTrue(self.s.review)
        with self.assertRaises(ValueError):
            self.s.request(self.cmd)
        with self.assertRaises(ValueError):
            self.s.request({**self.cmd, "id": 3})
        self.devices.dispenseSauce.assert_awaited_once_with(4, 100, 90, 98, 20)
        self.devices.clearDispenserFault.assert_not_awaited()
        self.s.request({"op": "clear", "id": 4})
        await self.s.job
        self.assertFalse(self.s.review)

    async def test_abort_does_not_wait_for_operation(self):
        self.s.lock = Mock()
        started = asyncio.Event()
        stop = asyncio.Event()

        async def dose(*args):
            started.set()
            await stop.wait()
            return {"success": False}

        self.devices.dispenseSauce.side_effect = dose
        await self.s.refresh()
        self.s.request(self.cmd)
        await asyncio.wait_for(started.wait(), 1)
        self.s.request({"op": "abort", "id": 2})
        await self.s.stop
        self.devices.abortDispenser.assert_awaited_once()
        stop.set()
        await self.s.job

    async def test_disconnect_aborts_only_an_issued_panel_start(self):
        for sent in (False, True):
            self.s.job = asyncio.create_task(asyncio.sleep(10))
            flag = asyncio.Event()
            self.devices.busy = (1, flag)
            self.devices.link.bus.started = sent
            await self.s.shutdown()
            self.assertTrue(flag.is_set())
            self.assertEqual(self.devices.abortDispenser.await_count, int(sent))
            await asyncio.gather(self.s.job, return_exceptions=True)
            self.devices.busy = None

    async def test_lost_mega_invalidates_snapshot(self):
        await self.s.refresh()
        self.devices.getDispenserStatus.return_value = {"gateway": 1, "error": "Modbus timeout"}
        await self.s.refresh()
        self.assertFalse(self.s.last_read)
        self.sent.assert_any_call("unavailable", nano=True, error="Modbus timeout")


@unittest.skipUnless(os.environ.get("DISPLAY"), "needs a display")
class WindowTests(unittest.TestCase):
    def test_confirm_and_abort(self):
        import tkinter as tk

        from tools.dispenser_panel import Panel

        root = tk.Tk()
        root.withdraw()
        self.addCleanup(root.destroy)
        ui = Panel(root)
        ui.link = Mock(events=queue.Queue())
        ui.connected = True

        def sample():
            ui.event(
                {
                    "kind": "snapshot",
                    "review": False,
                    "state": {
                        "success": True,
                        "state_text": "Idle",
                        "state": 0,
                        "phase": 0,
                        "phase_text": "Idle",
                        "channel": 0,
                        "command_error": 0,
                    },
                    "pages": {
                        "1": {"recorded_weight": 0, "elapsed": 0},
                        "2": {"last_id": 0, "next_id": 2},
                        "3": {"enabled": True, "firmware": 0x300},
                        "4": {
                            "sauce": 1,
                            "milk": 1,
                            "sauce_text": "Online",
                            "milk_text": "Online",
                            "issue": 0,
                            "high": False,
                            "extension": False,
                            "weight_valid": False,
                        },
                    },
                }
            )

        sample()
        self.assertEqual(ui.run["state"], "disabled")
        ui.event({"kind": "mode", "armed": True})
        sample()
        self.assertEqual(ui.run["state"], "normal")
        with patch("tkinter.messagebox.askokcancel", return_value=False):
            ui.run.invoke()
        self.assertFalse(ui.busy)
        with patch("tkinter.messagebox.askokcancel", return_value=True):
            ui.run.invoke()
        ui.link.send.assert_called_with(**pc.command("dispense", "Sauce4", DOSE))
        self.assertEqual(ui.run["state"], "disabled")
        ui.abort.invoke()
        ui.link.send.assert_called_with("abort")
        ui.event({"kind": "lost", "error": "Test loss"})
        self.assertTrue(ui.review)
        self.assertFalse(ui.manual)
        self.assertEqual(ui.run["state"], "disabled")
