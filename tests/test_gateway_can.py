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
