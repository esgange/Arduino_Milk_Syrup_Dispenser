import threading
import unittest

import can
from tools.gateway_can import frames, exchange, decode


class CanTest(unittest.TestCase):
    def test_virtual_exchange(self):
        request = frames("raw", ["3", "0", "1"], 1)
        self.assertEqual(request, [bytes.fromhex("01 01 03 00 00 00 01 00")])
        with can.Bus(interface="virtual", channel="barns") as gateway, \
                can.Bus(interface="virtual", channel="barns") as client:
            seen = []
            def receive():
                msg = gateway.recv(1)
                seen.append((msg.arbitration_id, msg.is_extended_id, bytes(msg.data)))
                for tid in (2, 1):
                    gateway.send(can.Message(arbitration_id=0x201, is_extended_id=False,
                                             data=[tid, 0, 1, 3, 0x12, 0x34, 0, 0]))
            worker = threading.Thread(target=receive)
            worker.start()
            response = exchange(client, request)
            worker.join()
            self.assertEqual(seen, [(0x200, False, request[0])])
            self.assertEqual(decode(request[0], response), "registers=[4660]")

    def test_no_replay(self):
        with can.Bus(interface="virtual", channel="test") as sender, \
                can.Bus(interface="virtual", channel="test") as peer:
            with self.assertRaises(TimeoutError):
                exchange(sender, frames("rinse", ["1"], 9, seq=3), timeout=.02)
            self.assertIsNotNone(peer.recv(.01))
            self.assertIsNone(peer.recv(.01))

    def test_local_queries(self):
        cases = (
            ("help", [], "0101170500000000", "0100011701041cfe", "dispense, rinse, trigger"),
            ("c.help", [], "0102170500000000", "0100021701021c3e", "init, froth, clean"),
            ("list", [], "0101170600000000", "01000117000f0717", "Sauce1..15 Milk1..7 Rinser=23"),
            ("list", ["4"], "0101170600040000", "0100011704020418", "Sauce4 Modbus ID=24"),
            ("list", ["16"], "0101170600100000", "010001171001010b", "Milk1 Modbus ID=11"),
            ("list", ["23"], "0101170600170000", "0100011717030000", "Rinser (use rinse)"),
            ("stats", ["3"], "0101170700030000", "0100011700010001", "CRC=65537"),
        )
        for command, args, request, reply, expected in cases:
            with self.subTest(command=command, args=args):
                packet, = frames(command, args, 1)
                self.assertEqual(packet.hex(), request)
                self.assertIn(expected, decode(packet, bytes.fromhex(reply)))
        for command, args in (("list", ["24"]), ("stats", ["8"]), ("c.beep", []),
                              ("off", []), ("c.list", []), ("help", ["1"])):
            with self.assertRaises(ValueError):
                frames(command, args, 1)

    def test_wand_temperature(self):
        request, = frames("c.status", ["2"], 49)
        self.assertEqual(request.hex(), "3102170102000000")
        for data, text in (("00000003", "temperature=0.0 C temperature_valid=true"),
                           ("028d0003", "temperature=65.3 C temperature_valid=true"),
                           ("00000002", "temperature=invalid/open temperature_valid=false"),
                           ("028d0000", "temperature=unavailable temperature_valid=unknown")):
            self.assertEqual(decode(request, bytes.fromhex("31000217" + data)), text)
        with self.assertRaises(ValueError):
            frames("c.status", ["3"], 49)
        legacy, = frames("c.status", ["1"], 2)
        self.assertIn("unverified", decode(legacy, bytes.fromhex("0200021700000000")))

    def test_appliances(self):
        self.assertEqual(frames("dispense", ["sauce4", "100", "90", "98", "20"], 4, seq=2),
                         [bytes.fromhex(s) for s in ("04 01 17 8A 00 02 18 00",
                                                    "04 01 17 4A 03 E8 03 84",
                                                    "04 01 17 0A 03 D4 00 C8")])
        self.assertEqual(frames("c.clean", ["1","2","3"], 10),
                         [bytes.fromhex(s) for s in ("0A 02 17 8C 00 0A 00 14",
                                                    "0A 02 17 0C 00 1E 00 00")])
        self.assertEqual(frames("trigger", ["milk7","2.5","speed"], 3, seq=1)[0][-2:],
                         bytes([17, 1]))
        with self.assertRaises(ValueError):
            frames("trigger", ["s1","1"], 1)
        with self.assertRaises(ValueError):
            frames("c.init", ["1.21"], 1)
        self.assertEqual(decode(frames("status", ["2"], 9)[0],
                                bytes.fromhex("09 00 01 17 00 08 00 07")), "next=8 last=7")
