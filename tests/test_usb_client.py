"""USB client regressions. No real serial ports, motors, or pySerial required."""

import unittest

from tools.dispenser_usb import HELP, Client, SessionError, describe, parse_request, parse_response


def reply(cmd="status", **values):
    data = dict(kind="reply", cmd=cmd, ack="state" if cmd == "status" else "ok", usb=2,
                rc=0, error=0, status=0, phase=0, channel=0, scale=0,
                weight_x10=0, elapsed_x10=0, commissioned=1)
    data.update(values)
    if data["error"]:
        data["rc"] = 1
        data["ack"] = "state" if cmd in ("status", "abort") else "rejected"
    return (" ".join(f"{key}={value}" for key, value in data.items()) + "\r\n").encode()


def active(cmd="status", **values):
    data = dict(status=1, phase=2, channel=16, scale=1)
    if cmd != "status":
        data["ack"] = "accepted"
    data.update(values)
    return reply(cmd, **data)


class Clock:
    now = 0.0

    def __call__(self):
        return self.now

    def sleep(self, duration):
        self.now += duration


class FakeSerial:
    """Script complete writes; deliver replies one byte at a time with delays."""
    timeout = 0.05

    def __init__(self, clock, script=(), startup=b""):
        self.clock = clock
        self.script = list(script)
        self.buffer = bytearray(startup)
        self.writes = []
        self.on_read = lambda: None
        self.read_error = None
        self.partial_write = False
        self.read_delay = 0

    def write(self, data):
        if self.buffer:
            raise AssertionError("Client pipelined a command before consuming the previous reply")
        self.writes.append(data)
        if not self.script:
            raise AssertionError(f"Unexpected write: {data!r}")
        expected, result = self.script.pop(0)
        if expected != data:
            raise AssertionError(f"Expected {expected!r}; got {data!r}")
        if isinstance(result, Exception):
            raise result
        self.buffer.extend(result)
        return len(data) - 1 if self.partial_write else len(data)

    def read(self, _size):
        self.on_read()
        if self.read_error:
            raise self.read_error
        if self.read_delay:
            step = min(self.read_delay, self.timeout)
            self.clock.sleep(step)
            self.read_delay -= step
            return b""
        if not self.buffer:
            self.clock.sleep(self.timeout)
            return b""
        self.clock.sleep(0.00001)
        return bytes((self.buffer.pop(0),))


class UsbClientTests(unittest.TestCase):
    def rig(self, script=(), startup=b"", connected=True, **kwargs):
        clock = Clock()
        port = FakeSerial(clock, script, startup)
        messages = []
        client = Client(port, clock=clock, sleep=clock.sleep, emit=messages.append, **kwargs)
        client.ready = connected
        return client, port, clock, messages

    def test_startup_drains_old_output_and_only_synchronizes_and_reads_status(self):
        old = (b"Motor Board Controller 2 - USB debug (115200 baud)\r\n"
               b"help | list | status | clear | abort\r\n"
               + reply(kind="boot", cmd="none") + active("trigger"))
        client, port, clock, _ = self.rig([
            (b"\x18\n", reply("invalid", error=6)), (b"status\n", reply())
        ], startup=old, connected=False)
        self.assertEqual(client.connect()["status"], 0)
        self.assertEqual(port.writes, [b"\x18\n", b"status\n"])
        self.assertGreaterEqual(clock(), 3)
        self.assertTrue(client.ready)

    def test_operator_console_negotiates_structured_replies(self):
        client, port, _, messages = self.rig([
            (b"\x18\n", reply("invalid", error=6, prefix="@")),
            (b"@status\n", reply()),
            (b"@rinse 0.1\n", active("rinse", channel=23, scale=0)),
            (b"@status\n", reply(channel=23, elapsed_x10=2)),
            (b"@help\n", b"Motor Board Controller 2 (115200 baud)\r\nBoot | IDLE\r\n")
        ], startup=b"Boot | IDLE\r\nManual speed=HIGH\r\n", connected=False)
        self.assertEqual(client.connect()["status"], 0)
        self.assertEqual(client.run(parse_request("rinse 0.1"))["status"], 0)
        self.assertIn("Rinser | elapsed 0.2 s", messages[-1])
        self.assertNotIn("weight", messages[-1])
        with self.assertRaisesRegex(SessionError, "Board reset"):
            client.command(parse_request("help"))
        self.assertFalse(client.ready)
        self.assertEqual(port.script, [])

    def test_event_already_transmitting_during_sync_is_not_an_acknowledgement(self):
        client, port, _, messages = self.rig([
            (b"\x18\n", b"[event] FAULT MotorFault | motor fault input\r\n" +
             reply("invalid", error=6, prefix="@")),
            (b"@status\n", reply(error=2, status=2, phase=6)),
            (b"@status\n", b"[event] unexpected after sync\r\n"),
        ], connected=False)
        self.assertEqual(client.connect()["error"], 2)
        self.assertTrue(any("[event] FAULT MotorFault" in line for line in messages))
        with self.assertRaises(SessionError):
            client.command(parse_request("status"))
        self.assertFalse(client.ready)
        self.assertFalse(port.script)

    def test_beep_uses_one_usb_request_and_no_run_or_status_poll(self):
        client, port, _, messages = self.rig([
            (b"\x18\n", reply("invalid", error=6, prefix="@")),
            (b"@status\n", reply()),
            (b"@beep\n", reply("beep")),
            (b"@beep\n", reply("beep", error=1)),
        ], connected=False)
        client.connect()
        request = parse_request("Beep")
        self.assertFalse(request.starts)
        self.assertEqual(client.run(request)["rc"], 0)
        self.assertEqual(messages[-1], "Buzzer test | 1 short beep")
        self.assertEqual(client.run(request)["error"], 1)
        self.assertTrue(messages[-1].startswith("REJECTED"))
        self.assertEqual(port.script, [])
        with self.assertRaises(ValueError):
            parse_request("beep 5")

    def test_unknown_prefix_refused_before_status(self):
        client, port, _, _ = self.rig([
            (b"\x18\n", reply("invalid", error=6, prefix="unknown"))
        ], connected=False)
        with self.assertRaisesRegex(SessionError, "prefix"):
            client.connect()
        self.assertEqual(port.writes, [b"\x18\n"])
        self.assertFalse(client.ready)

    def test_startup_does_not_clear_a_fault_or_run_a_motor(self):
        client, port, _, _ = self.rig([
            (b"\x18\n", reply("invalid", error=6, status=2, phase=6)),
            (b"status\n", reply(error=2, status=2, phase=6))
        ], connected=False)
        self.assertEqual(client.connect()["error"], 2)
        self.assertEqual(len(port.writes), 2)

    def test_old_firmware_is_rejected_before_any_start(self):
        client, port, _, _ = self.rig([(b"\x18\n", b"rc=1 error=6 status=0\r\n")], connected=False)
        with self.assertRaisesRegex(SessionError, "Older USB firmware"):
            client.connect()
        self.assertEqual(port.writes, [b"\x18\n"])
        self.assertFalse(client.ready)

    def test_startup_silence_is_bounded_and_not_retried(self):
        client, port, clock, _ = self.rig([(b"\x18\n", b"")], connected=False)
        with self.assertRaises(SessionError):
            client.connect()
        self.assertLess(clock(), 5)
        self.assertEqual(len(port.writes), 1)

    def test_startup_disconnect_and_partial_banner(self):
        client, port, _, _ = self.rig(connected=False)
        port.read_error = OSError("unplugged")
        with self.assertRaisesRegex(SessionError, "startup failed"):
            client.connect()
        self.assertEqual(port.writes, [])
        client, port, _, _ = self.rig(startup=b"kind=boot", connected=False)
        with self.assertRaisesRegex(SessionError, "Partial startup"):
            client.connect()
        self.assertEqual(port.writes, [])

    def test_acceptance_is_not_completion(self):
        client, port, _, messages = self.rig([
            (b"trigger Milk1 0.5\n", active("trigger")),
            (b"status\n", active(phase=4, elapsed_x10=3)),
            (b"status\n", reply(channel=16, scale=1, elapsed_x10=6))
        ])
        result = client.run(parse_request("trigger Milk1 0.5"))
        self.assertEqual(result["status"], 0)
        self.assertTrue(messages[0].startswith("ACCEPTED (not completed)"))
        self.assertTrue(messages[-1].startswith("COMPLETED"))
        self.assertEqual(port.writes.count(b"trigger Milk1 0.5\n"), 1)

    def test_short_operation_can_complete_before_first_poll(self):
        client, _, _, messages = self.rig([
            (b"rinse 0.1\n", active("rinse", channel=23, scale=0)),
            (b"status\n", reply(channel=23, elapsed_x10=2))
        ])
        client.run(parse_request("rinse 0.1"))
        self.assertTrue(messages[-1].startswith("COMPLETED"))

    def test_dispense_tare_and_final_recorded_weight(self):
        client, _, _, messages = self.rig([
            (b"dispense Sauce1 120 50 50 45\n", active("dispense", channel=1, scale=2, phase=1)),
            (b"status\n", active(channel=1, scale=2, phase=5, weight_x10=1201, elapsed_x10=50)),
            (b"status\n", reply(channel=1, scale=2, weight_x10=1202, elapsed_x10=55))
        ])
        client.run(parse_request("dispense Sauce1 120 50 50 45"))
        self.assertIn("taring", messages[0])
        self.assertIn("last weight 120.2 g", messages[-1])

    def test_missing_start_reply_is_never_retried_and_session_is_closed(self):
        client, port, _, messages = self.rig([(b"trigger Milk1 0.5\n", b"")])
        with self.assertRaisesRegex(SessionError, "outcome unknown"):
            client.run(parse_request("trigger Milk1 0.5"))
        with self.assertRaisesRegex(SessionError, "not synchronized"):
            client.run(parse_request("trigger Milk1 0.5"))
        self.assertEqual(port.writes, [b"trigger Milk1 0.5\n"])
        self.assertEqual(messages, [])

    def test_partial_write_and_write_disconnect_are_uncertain(self):
        for result in (b"", OSError("unplugged")):
            with self.subTest(result=result):
                client, port, _, _ = self.rig([(b"trigger Milk1 1\n", result)])
                port.partial_write = True
                with self.assertRaises(SessionError):
                    client.run(parse_request("trigger Milk1 1"))
                self.assertEqual(len(port.writes), 1)
                self.assertFalse(client.ready)

    def test_read_disconnect(self):
        client, port, _, _ = self.rig([(b"status\n", b"")])
        port.read_error = OSError("unplugged")
        with self.assertRaisesRegex(SessionError, "no reconnect or retry"):
            client.command(parse_request("status"))
        self.assertEqual(port.writes, [b"status\n"])
        self.assertFalse(client.ready)

    def test_reset_is_never_reported_as_successful_completion(self):
        for wire in (reply(kind="boot", cmd="none"), reply()):
            client, port, _, messages = self.rig([
                (b"trigger Milk1 1\n", active("trigger")), (b"status\n", wire)
            ])
            with self.assertRaises(SessionError):
                client.run(parse_request("trigger Milk1 1"))
            self.assertFalse(any(text.startswith("COMPLETED") for text in messages))
            self.assertEqual(len(port.writes), 2)
            self.assertFalse(client.ready)

    def test_fault_and_timeout_stop_without_clear_or_restart(self):
        for state, error in ((2, 2), (3, 3), (4, 4), (5, 5), (6, 8)):
            client, port, _, messages = self.rig([
                (b"trigger Milk1 1\n", active("trigger")),
                (b"status\n", reply(error=error, status=state, phase=6, channel=16, scale=1))
            ])
            self.assertEqual(client.run(parse_request("trigger Milk1 1"))["error"], error)
            self.assertTrue(messages[-1].startswith("STOPPED"))
            self.assertEqual(len(port.writes), 2)

    def test_overload_stops_and_preserves_fault_on_abort(self):
        fault = dict(error=14, status=10, phase=6, channel=4, scale=2, weight_x10=123)
        client, port, _, messages = self.rig([
            (b"dispense Sauce4 999 90 98 20\n", active("dispense", channel=4, scale=2)),
            (b"status\n", reply(**fault)),
            (b"abort\n", reply("abort", **fault)),
        ])
        self.assertEqual(client.run(parse_request("dispense s4 999 90 98 20"))["error"], 14)
        self.assertTrue(messages[-1].startswith("STOPPED"))
        self.assertIn("Sauce4 | weight >999.0 g", messages[-1])
        self.assertIn("OverLoad (14)", messages[-1])
        self.assertEqual(client.run(parse_request("abort"))["status"], 10)
        self.assertFalse(port.script)

    def test_busy_rejection_is_not_queued_or_polled(self):
        client, port, _, messages = self.rig([
            (b"rinse 2\n", active("rinse", error=1, ack="rejected"))
        ])
        self.assertEqual(client.run(parse_request("rinse 2"))["error"], 1)
        self.assertTrue(messages[0].startswith("REJECTED"))
        self.assertEqual(port.writes, [b"rinse 2\n"])

    def test_cancel_during_poll_reads_that_reply_before_aborting(self):
        cancelled = [False]
        client, port, _, messages = self.rig([
            (b"trigger Milk1 5\n", active("trigger")),
            (b"status\n", active(phase=4, elapsed_x10=3)),
            (b"abort\n", reply("abort", error=8, status=6, phase=6, channel=16, scale=1))
        ], cancelled=lambda: cancelled[0])
        def on_read():
            if len(port.writes) == 2 and len(port.buffer) < 80:
                cancelled[0] = True
        port.on_read = on_read
        result = client.run(parse_request("trigger Milk1 5"))
        self.assertEqual(result["status"], 6)
        self.assertEqual(port.writes[-1], b"abort\n")
        self.assertTrue(messages[-1].startswith("ABORT ACKNOWLEDGED"))
        self.assertIn("error Aborted (8)", messages[-1])

    def test_abort_reports_the_first_fault_and_accepts_legacy_ack(self):
        for error, state in ((2, 2), (3, 3), (4, 4), (5, 5), (8, 6), (0, 6)):
            with self.subTest(error=error):
                client, port, _, messages = self.rig([
                    (b"abort\n", reply("abort", error=error, status=state, phase=6))
                ])
                result = client.run(parse_request("abort"))
                self.assertEqual(result["error"], error)
                self.assertTrue(messages[-1].startswith("ABORT ACKNOWLEDGED"))
                self.assertEqual(port.writes, [b"abort\n"])

    def test_abort_requires_a_matching_fault_state(self):
        for data in (reply("abort"), active("abort"), reply("abort", error=8, status=3, phase=6)):
            client, _, _, messages = self.rig([(b"abort\n", data)])
            with self.assertRaises(SessionError):
                client.command(parse_request("abort"))
            self.assertFalse(client.ready)
            self.assertEqual(messages, [])

    def test_cancel_during_start_reply_or_rejection_still_aborts(self):
        for start_reply in (active("trigger"), active("trigger", error=1, ack="rejected")):
            cancelled = [False]
            client, port, _, _ = self.rig([
                (b"trigger Milk1 5\n", start_reply),
                (b"abort\n", reply("abort", status=6, phase=6, channel=16, scale=1))
            ], cancelled=lambda: cancelled[0])
            port.on_read = lambda: cancelled.__setitem__(0, True)
            self.assertEqual(client.run(parse_request("trigger Milk1 5"))["status"], 6)
            self.assertEqual(len(port.writes), 2)

    def test_cancel_before_start_sends_only_explicit_abort(self):
        client, port, _, _ = self.rig([
            (b"abort\n", reply("abort", status=6, phase=6))
        ], cancelled=lambda: True)
        client.run(parse_request("trigger Milk1 5"))
        self.assertEqual(port.writes, [b"abort\n"])

    def test_no_completion_claim_after_missing_poll_or_incomplete_reply(self):
        for response in (b"", b"kind=reply cmd=status"):
            client, port, _, messages = self.rig([
                (b"trigger Milk1 1\n", active("trigger")), (b"status\n", response)
            ])
            with self.assertRaises(SessionError):
                client.run(parse_request("trigger Milk1 1"))
            self.assertFalse(any(text.startswith("COMPLETED") for text in messages))
            self.assertEqual(len(port.writes), 2)

    def test_overall_completion_wait_is_bounded(self):
        script = [(b"trigger Milk1 0.1\n", active("trigger"))]
        script.extend((b"status\n", active()) for _ in range(30))
        client, port, clock, _ = self.rig(script)
        with self.assertRaisesRegex(SessionError, "Completion wait expired"):
            client.run(parse_request("trigger Milk1 0.1"))
        self.assertLess(clock(), 6)
        self.assertFalse(client.ready)
        self.assertEqual(port.writes.count(b"trigger Milk1 0.1\n"), 1)

    def test_mismatched_reply_and_unexpected_ack_fail_closed(self):
        for data in (reply("abort", status=6, phase=6), reply(ack="accepted")):
            client, _, _, _ = self.rig([(b"status\n", data)])
            with self.assertRaises(SessionError):
                client.command(parse_request("status"))
            self.assertFalse(client.ready)

    def test_chunked_or_delayed_reply_and_multiline_help(self):
        client, port, _, messages = self.rig([
            (b"help\n", b"help text\r\nsecond line\r\n" + reply("help"))
        ])
        port.read_delay = 0.2
        self.assertEqual(client.command(parse_request("help"))["rc"], 0)
        self.assertEqual(messages[:2], ["help text", "second line"])

    def test_link_fault_and_interrupted_dose(self):
        for state, error in ((8, 12), (9, 13)):
            data = reply("abort", error=error, status=state, phase=6)
            client, _, _, _ = self.rig([(b"abort\n", data)])
            self.assertEqual(client.command(parse_request("abort"))["error"], error)
            self.assertIn(str(error), describe(parse_response(data.decode())))

    def test_bad_reply_formats(self):
        valid = reply().decode().strip()
        for data in ("", "junk", valid + " rc=0", valid.replace("usb=2", "usb=3"),
                     reply(status=11, phase=6).decode(), reply(error=15).decode(),
                     valid.replace("channel=0", "channel=24"), valid.replace("status=0", "status=7"),
                     valid.replace("phase=0", "phase=4"), valid.replace("rc=0", "rc=1"),
                     valid.replace("elapsed_x10=0", "elapsed_x10=-1")):
            with self.subTest(data=data), self.assertRaises(SessionError):
                parse_response(data)

    def test_overlong_and_non_ascii_serial_output(self):
        for data in (b"x" * 1025, b"\xff\n"):
            client, _, _, _ = self.rig([(b"status\n", data)])
            with self.assertRaises(SessionError):
                client.command(parse_request("status"))

    def test_operator_help_and_errors_use_motor_names(self):
        self.assertIn("Sauce1..15 or Milk1..7", HELP)
        with self.assertRaisesRegex(ValueError, "Sauce1.*Milk1") as error:
            parse_request("trigger Milk8 1")
        self.assertNotRegex(HELP + str(error.exception), r"(?i)\bpins?\b|\bD[0-9]+\b")

    def test_numeric_validation_and_selection(self):
        for text, wire, channel in (
            ("trigger m7 0.1", "trigger Milk7 0.1", 22),
            ("trigger Sauce15 600 high", "trigger Sauce15 600 speed", 15),
            ("trigger 25 1 low", "trigger Sauce12 1", 12),
            ("trigger 11 1", "trigger Sauce10 1", 10),
            ("trigger 31 1", "trigger Sauce15 1", 15),
            ("trigger 33 1", "trigger Milk1 1", 16),
            ("trigger 45 1", "trigger Milk7 1", 22),
            ("rinse 2.5", "rinse 2.5", 23),
            ("DISPENSE s1 120 50 50 45", "dispense Sauce1 120 50 50 45", 1)
        ):
            request = parse_request(text)
            self.assertEqual((request.wire, request.channel), (wire, channel))
        for text in ("trigger Sauce16 1", "trigger Milk8 1", "trigger 47 1", "trigger Milk1 0", "rinse 600.1",
                     "trigger m1 nan", "trigger m1 1e2", "trigger m1 -1", "trigger m1 1.01",
                     "dispense m1 120 101 50 45", "dispense m1 120 50 50 1.55",
                     "dispense m1 120 50 50 0.9", "dispense m1 120 50 50 600.1",
                     "dispense m1 1000 50 50 45", "status\ntrigger Milk1 1", "status extra",
                     "abort\x00", "", "trigger m1 1 turbo", "rinse +1", "rinse ١"):
            with self.subTest(text=text), self.assertRaises(ValueError):
                parse_request(text)

    def test_optional_decimal_for_all_usb_units(self):
        request = parse_request("dispense sauce4 100 90 98 20")
        self.assertEqual(request, parse_request("dispense sauce4 100 90 98 20.0"))
        self.assertEqual(request.wait_seconds, 25)
        self.assertEqual(request.wire, "dispense Sauce4 100 90 98 20")
        fractional = parse_request("dispense s4 100.5 90.1 98.9 20.5")
        self.assertEqual(fractional.wire, "dispense Sauce4 100.5 90.1 98.9 20.5")
        self.assertEqual(fractional.wait_seconds, 25.5)
        self.assertEqual(parse_request("dispense s4 999.0 0.0 100.0 600.0").wait_seconds, 605)
        for prefix in ("trigger s4", "rinse"):
            self.assertEqual(parse_request(prefix + " 20").wait_seconds,
                             parse_request(prefix + " 20.0").wait_seconds)

    def test_timeout_configuration_is_bounded(self):
        for kwargs in ({"reply_timeout": float("nan")}, {"startup_wait": float("inf")},
                       {"poll_interval": 0}, {"reply_timeout": 60}):
            with self.assertRaises(ValueError):
                self.rig(**kwargs)

    def test_status_labels_recorded_weight_not_live_measurement(self):
        text = describe(parse_response(reply(weight_x10=123).decode()))
        self.assertIn("last weight 12.3 g", text)

    def test_scale_status(self):
        text = describe(parse_response(reply(sauce_scale="online", milk_scale="no_reply").decode()))
        self.assertIn("Sauce scale=online | Milk scale=no reply", text)


if __name__ == "__main__":
    unittest.main()
