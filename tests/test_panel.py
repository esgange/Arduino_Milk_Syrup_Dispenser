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
WAND_FIELDS = {
    "init_time": "1.2",
    "target": "65",
    "froth_time": "20.5",
    "valve": "0",
    "steam": "2.1",
    "standby": "3",
}


class Commands(unittest.TestCase):
    def test_wand_api(self):
        for mode, method, args in (
            ("init", "initializeSteamWand", [1.2]),
            ("froth", "froth", [65, 20.5]),
            ("clean", "cleanSteamWand", [0, 2.1, 3]),
        ):
            self.assertEqual(remote.arguments(pc.wand_command(mode, WAND_FIELDS)), (method, args))
        for mode, method in (
            ("off", "steamWandOff"),
            ("abort", "abortSteamWand"),
            ("clear", "clearSteamWandFault"),
        ):
            self.assertEqual(remote.arguments({"op": "wand_" + mode}), (method, []))

    def test_wand_field_limits(self):
        for mode, changes in (
            ("init", {"init_time": "0"}),
            ("init", {"init_time": "600.1"}),
            ("froth", {"target": "0"}),
            ("froth", {"target": "6553.6"}),
            ("froth", {"froth_time": "1.33"}),
            ("clean", {"standby": "-1"}),
            ("clean", {"steam": "0", "standby": "0"}),
            ("clean", {"valve": "601"}),
            ("unknown", {}),
        ):
            with self.subTest(mode=mode, changes=changes), self.assertRaises(ValueError):
                pc.wand_command(mode, {**WAND_FIELDS, **changes})

    def test_wand_frames_are_limited_to_supported_commands(self):
        for op in (1, 2, 3, 4, 10, 11, 0x8C, 12):
            remote.check_frame(0x200, 8, bytes([1, 2, 0x17, op, 0, 0, 0, 0]))
        for unit, fc, op in ((3, 0x17, 1), (2, 6, 1), (2, 0x17, 0x8A), (2, 0x17, 13)):
            with self.assertRaises(ValueError):
                remote.check_frame(0x200, 8, bytes([1, unit, fc, op, 0, 0, 0, 0]))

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

    def mock_wand(self, valid=True, state=0):
        self.devices.getSteamWandStatus.side_effect = lambda page=0: (
            {"gateway": 0, "elapsed": 4.2, "raw_temperature": 99}
            if page == 1
            else {"gateway": 0, "state": state, "success": state in (0, 1)}
        )
        self.devices.getSteamWandTemperature = AsyncMock(
            return_value={
                "success": True,
                "temperature_valid": valid,
                "temperature": 0 if valid else None,
            }
        )
        for method, _ in remote.WAND.values():
            setattr(
                self.devices, method, AsyncMock(return_value={"success": True, "completed": True})
            )

    async def test_wand_does_not_depend_on_mega(self):
        self.mock_wand()
        self.devices.getDispenserStatus.return_value = {"gateway": 1, "error": "No Mega"}
        await self.s.refresh(wand=True)
        self.assertFalse(self.s.last_read)
        self.assertEqual(self.s.wand["temperature"], 0)
        self.assertEqual(self.s.wand["elapsed"], 4.2)
        req = dict(id=1, **pc.wand_command("froth", WAND_FIELDS))
        with self.assertRaises(ValueError):
            self.s.request(req)
        self.s.lock = Mock()
        self.s.request(req)
        await self.s.job
        self.devices.froth.assert_awaited_once_with(65, 20.5)
        with self.assertRaises(ValueError):
            self.s.request({**req, "id": 2})

    async def test_invalid_sample_blocks_only_froth(self):
        self.s.lock = Mock()
        for i, valid in enumerate((False, None)):
            self.mock_wand(valid=valid)
            await self.s.refresh(wand=True, mega=False)
            self.assertIsNone(self.s.wand["temperature"])
            with self.assertRaises(ValueError):
                self.s.request(dict(id=i + 1, **pc.wand_command("froth", WAND_FIELDS)))
            self.devices.froth.assert_not_awaited()
            self.devices.steamWandOff.assert_not_awaited()
        self.s.request(dict(id=3, **pc.wand_command("clean", WAND_FIELDS)))
        await self.s.job
        self.devices.cleanSteamWand.assert_awaited_once_with(0, 2.1, 3)
        self.devices.getDispenserStatus.assert_not_awaited()

    async def test_wand_off_can_interrupt_even_without_status(self):
        self.mock_wand()
        self.s.lock = Mock()
        with self.assertRaises(ValueError):
            self.s.request({"op": "wand_abort", "id": 1})
        self.s.request({"op": "wand_off", "id": 2})
        await self.s.stop
        self.devices.steamWandOff.assert_awaited_once()
        self.devices.abortSteamWand.assert_not_awaited()
        self.devices.abortDispenser.assert_not_awaited()

    async def test_wand_unconfirmed_start_is_never_replayed_or_auto_cleared(self):
        self.mock_wand()
        self.s.lock = Mock()
        self.devices.initializeSteamWand.return_value = {"success": False, "error": "No reply"}
        req = pc.wand_command("init", WAND_FIELDS)
        await self.s.read_wand()
        self.s.request(dict(id=1, **req))
        await self.s.job
        await self.s.read_wand()
        for serial in (1, 2):
            with self.assertRaises(ValueError):
                self.s.request(dict(id=serial, **req))
        self.devices.initializeSteamWand.assert_awaited_once_with(1.2)
        self.devices.clearSteamWandFault.assert_not_awaited()
        self.assertTrue(self.s.wand_review)
        self.assertFalse(self.s.review)

    async def test_wand_abort_latches_independently(self):
        self.s.lock = Mock()
        self.mock_wand(state=1)
        await self.s.read_wand()
        self.s.request({"op": "wand_abort", "id": 1})
        await self.s.stop
        self.devices.abortSteamWand.assert_awaited_once()
        self.assertTrue(self.s.wand_review)
        self.assertFalse(self.s.review)
        self.mock_wand(state=6)
        await self.s.read_wand()
        self.s.request({"op": "wand_clear", "id": 2})
        await self.s.job
        self.devices.clearSteamWandFault.assert_awaited_once()
        self.assertFalse(self.s.wand_review)

    async def test_thermocouple_loss_only_stops_our_active_froth(self):
        self.mock_wand()
        self.s.lock = Mock()
        running, finish = asyncio.Event(), asyncio.Event()

        async def froth(*args):
            self.devices.link.bus.started = True
            running.set()
            await finish.wait()
            return {"success": False}

        self.devices.froth.side_effect = froth
        await self.s.read_wand()
        self.s.request(dict(id=1, **pc.wand_command("froth", WAND_FIELDS)))
        await asyncio.wait_for(running.wait(), 1)
        with self.assertRaises(ValueError):
            self.s.request({"op": "abort", "id": 2})
        self.devices.getSteamWandTemperature.return_value = {
            "success": True,
            "temperature_valid": False,
            "temperature": None,
        }
        await self.s.read_wand()
        await self.s.stop
        self.devices.steamWandOff.assert_awaited_once()
        self.devices.abortDispenser.assert_not_awaited()
        finish.set()
        await self.s.job
        self.assertTrue(self.s.wand_review)

    async def test_wand_disconnect_requests_off_only_for_a_sent_start(self):
        self.mock_wand()
        for sent in (False, True):
            self.s.job = asyncio.create_task(asyncio.sleep(20))
            self.devices.busy = (2, asyncio.Event())
            self.devices.link.bus.started = sent
            await self.s.shutdown()
            self.assertTrue(self.devices.busy[1].is_set())
            self.assertEqual(self.devices.steamWandOff.await_count, int(sent))
            self.devices.abortDispenser.assert_not_awaited()
            self.devices.abortSteamWand.assert_not_awaited()
            await asyncio.gather(self.s.job, return_exceptions=True)
            self.devices.busy = None


@unittest.skipUnless(os.environ.get("DISPLAY"), "needs a display")
class WindowTests(unittest.TestCase):
    def test_wand_controls_and_checked_zero(self):
        import tkinter as tk

        from tools.dispenser_panel import Panel

        root = tk.Tk()
        root.withdraw()
        self.addCleanup(root.destroy)
        ui = Panel(root)
        ui.link = Mock(events=queue.Queue())
        ui.connected = True
        ui.tabs["wand"].invoke()
        ui.link.send.assert_called_with("refresh", wand=True, mega=False)

        def sample(valid, state=0):
            ui.event(
                {
                    "kind": "wand",
                    "value": {
                        "gateway": 0,
                        "state": state,
                        "state_text": "Active" if state else "Idle",
                        "success": True,
                        "temperature_valid": valid,
                        "temperature": 0 if valid else None,
                    },
                }
            )

        sample(True)
        self.assertEqual(ui.wand_off["state"], "disabled")
        self.assertEqual(ui.run["state"], "disabled")
        ui.event({"kind": "mode", "armed": True})
        sample(False)
        self.assertEqual(ui.run["state"], "normal")
        self.assertEqual(ui.temperature["text"], "—")
        ui.wand_tabs["clean"].invoke()
        self.assertEqual(ui.run["state"], "normal")
        ui.wand_tabs["froth"].invoke()
        self.assertEqual(ui.run["state"], "disabled")
        sample(True)
        self.assertEqual(ui.temperature["text"], "0.0 °C")
        self.assertEqual(ui.run["state"], "normal")
        with patch("tkinter.messagebox.askokcancel", return_value=False):
            ui.run.invoke()
        self.assertFalse(ui.busy)
        with patch("tkinter.messagebox.askokcancel", return_value=True):
            ui.run.invoke()
        ui.link.send.assert_called_with(op="wand_froth", target=65, timeout=20)
        self.assertEqual(ui.tabs["dispense"]["state"], "disabled")
        self.assertEqual(ui.abort["state"], "disabled")
        sample(True, state=1)
        self.assertEqual(ui.wand_abort["state"], "normal")
        ui.wand_off.invoke()
        ui.link.send.assert_called_with("wand_off")
        ui.event({"kind": "lost", "error": "Test disconnect"})
        self.assertTrue(ui.wand_review)
        self.assertFalse(ui.review)
        self.assertFalse(ui.manual)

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
