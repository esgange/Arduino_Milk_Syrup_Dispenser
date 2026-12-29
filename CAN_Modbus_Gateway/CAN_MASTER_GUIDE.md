# Barns CAN master guide

Use this guide to connect a CAN client to the Barns Nano Every, read the steam wand temperature and run a dispenser cycle. The client can run independently of Hamra.

## 1. Connect and check the link

Your controller sends CAN requests. The Nano Every is the only Modbus master on the RS-485 bus. It routes each appliance request to the Mega dispenser or the steam wand.

| Connection | Setting |
| --- | --- |
| Client to Nano | Classic CAN, 500 kbit/s, standard 11-bit IDs, 8 data bytes |
| Frame IDs | Send `0x200` and receive `0x201` |
| Nano to appliances | Modbus RTU, 19200 baud, 8N1, function `0x17` |
| Unit numbers | `01` Mega dispenser · `02` steam wand |
| Optional Nano USB | Serial Monitor, 115200 baud, New Line |

Keep steam and actuator power isolated during initial checks. Connect CANH to CANH and CANL to CANL. Check the common reference and termination at both ends of each bus. Give one client exclusive command ownership. Stop other automatic senders and leave manual controls released.

### First requests

The kit includes a Python 3.10+ example. From the extracted folder, install the dependency. The dry run prints a request without opening a CAN interface.

```sh
python3 -m pip install -r tools/requirements-can.txt
python3 tools/gateway_can.py --dry-run --tid 0x31 c.status 2
```

On an active SocketCAN interface named `can0`, run these read-only checks one at a time. Use `--channel can1` before the command if your adapter has a different name.

```sh
python3 tools/gateway_can.py c.help
python3 tools/gateway_can.py c.status
python3 tools/gateway_can.py c.status 2
python3 tools/gateway_can.py status
```

**What a reply proves.** The Nano answers `c.help` locally. Look for wand pages `0..2`. The two `c.status` requests check the actual wand and its sensor. The last request needs the Mega. Skip it on a wand-only bench.

> On the Nano's USB console, use `help`, `list`, `stats`, `status` and `c.status`. USB `c.status` already includes the temperature check. Page numbers belong to the CAN client.

---

## 2. Read a trustworthy temperature

Use **wand page 2** for temperature. The wand sends the value and the validity of the same sample. Page 1 exists for older clients and elapsed time. Its raw zero is ambiguous.

### Read one sample

Send this standard CAN frame. All frame dumps in this guide are hexadecimal. The three digits before the spaces are the CAN ID.

```text
200  31 02 17 01 02 00 00 00
```

Expect **one** matching reply. The examples below cover four possible outcomes.

| Reply on 0x201 | Interpretation | Display |
| --- | --- | --- |
| `31 00 02 17 00 00 00 02` | No valid sample or open sensor | Invalid/open |
| `31 00 02 17 00 00 00 03` | Valid zero | 0.0 °C |
| `31 00 02 17 02 8D 00 03` | Valid, `0x028D` = 653 | 65.3 °C |
| `31 00 02 17 00 00 00 00` | Older wand with no flag | Unknown |

### Decode it in your client

After matching the reply ID, length, transaction, unit and function, check gateway status in byte 1. The code below uses zero-based byte positions and unsigned big-endian words.

```python
def temperature(reply):
    if reply[1] != 0:
        raise RuntimeError(f"Gateway error {reply[1]}")
    flags = int.from_bytes(reply[6:8], "big")
    if flags == 3:
        return int.from_bytes(reply[4:6], "big") / 10, True
    if flags == 2:
        return None, False
    return None, None
```

A failed exchange or missing response makes the current reading unavailable. Clear any previous value from the live display. Never combine the page 1 number with a later page 2 flag.

### What the wand reports

The wand samples its thermocouple about every 220 ms. The Nano reads seven words from `0x0100`. Word `0x0104` holds tenths of °C and `0x0106` holds the flags. Bit 1 indicates support and bit 0 indicates validity. Older gateways can reject page 2 with code `04`.

> **Before frothing**, check for a valid temperature. The new flag reports the sensor condition. The wand can still run to timeout if the sensor is open.

---

## 3. Send commands to the steam wand

Use the `c.` prefix in the CAN client. In your own controller, send the frames below with unit `02`. Only the status requests and help query are read-only. The other commands can change outputs.

| Client command | Request data on 0x200 | Purpose |
| --- | --- | --- |
| `c.help` | `20 02 17 05 00 00 00 00` | Discover commands |
| `c.status` | `21 02 17 01 00 00 00 00` | Read state and error |
| `c.status 1` | `22 02 17 01 01 00 00 00` | Read elapsed time |
| `c.status 2` | `23 02 17 01 02 00 00 00` | Read checked temperature |
| `c.init 2` | `24 02 17 0A 00 14 00 00` | Initialize for 2 s |
| `c.froth 65 20` | `25 02 17 0B 02 8A 00 C8` | Target 65 °C, limit 20 s |
| `c.clean 1 2 3` | `26 02 17 8C 00 0A 00 14` | Stage 1 s valve, 2 s steam |
| Same clean request | `26 02 17 0C 00 1E 00 00` | Add 3 s standby and start |
| `c.abort` | `27 02 17 03 00 00 00 00` | Abort to powered standby |
| `c.off` | `28 02 17 04 00 00 00 00` | Disable outputs |
| `c.clear` | `29 02 17 02 00 00 00 00` | Reset state to idle |

For a multi-frame request, keep the same transaction byte and unit. Send fragments in order about 3 ms apart, within 350 ms total. Expect one final reply. This also applies to Mega dispense and trigger.

### Follow one froth cycle

1. Read page 0. Require error 0 and state 0 (idle) or 7 (off). The wand accepts a new cycle from either state. Read page 2 and require valid temperature. Resolve any fault before issuing a start.
2. Send `c.froth` once. For the example above, reply `25 00 02 17 00 01 00 00` means the wand accepted the command and is active.
3. Poll page 0 about every 250 ms while active. Read page 2 for temperature. Page 1 elapsed time updates at operation transitions.
4. Wand v2.6 and later limit FROTH to the requested timeout or 90 seconds, whichever is shorter. A timeout commands standby locally and latches state 5. The controller has no valve position feedback.
5. Finish only after observing a return to idle without error. State 5 is timeout, 6 aborted and 7 off. Check state even if the command error reads zero. OFF alone does not prove a previous cycle completed.

Wand v2.7 starts OFF and automatically releases its motor control signals after
90 seconds of standby inactivity. Status polls do not extend that timer.
Active operations retain their existing durations. After automatic OFF,
timeout/abort states remain 5/6; a successful cycle becomes state 7. No gateway
firmware or CAN frame changes are needed for this behavior.

> **Abort and off differ.** Abort closes the solenoid and drives the motors to standby. Use `c.off` for disabled outputs and confirm state 7. Use `c.clear` deliberately to return to idle. The wand has no persistent start ID. After a lost reply, inspect the operation before proceeding.

---

## 4. Dispense, trigger and rinse

Use named lines in recipes. The Nano accepts **Sauce1–15**, **Milk1–7** and a dedicated `rinse` command. The channel returned in status differs from the line identifier used to start a pump.

| Line | Status channel | Line ID in decimal |
| --- | --- | --- |
| Sauce1–15 | 1–15 | 21–35 |
| Milk1–7 | 16–22 | 11–17 |
| Rinser | 23 | Use `rinse` with no line ID |

### Get ready

Read Mega `status` for idle and error 0. Read `status 3` for firmware `0x0300` and enabled 1. Then read `status 2` for the **next start ID**. Use this ID once for dispense, trigger or rinse. The Nano obtains it automatically when using USB.

### Example dose on Sauce4

This example assumes the next start ID is 2. Print the three frames offline with the following command. The final frame would start dispensing if sent to the board.

```sh
python3 tools/gateway_can.py --dry-run --tid 4 --seq 2 dispense Sauce4 100 90 98 20
```

```text
200  04 01 17 8A 00 02 18 00    Start ID 2, Sauce4 (24 decimal)
200  04 01 17 4A 03 E8 03 84    100.0 g, slow at 90.0%
200  04 01 17 0A 03 D4 00 C8    Soft cutoff 98.0%, timeout 20.0 s
```

A successful start reports error 0, active state 1 and channel 4. Poll pages 0 and 2 until idle with error 0 and the same last start ID. A dose may get one automatic LOW-speed extension of up to 3 s. The client sends no continue command.

| Other client commands | Use |
| --- | --- |
| `--seq 3 trigger Milk1 1.5 speed` | Example ID 3, run HIGH for 1.5 s. Omit `speed` for LOW |
| `--seq 4 rinse 2` | Example ID 4, run the rinser at HIGH for 2 s |
| `beep` · `abort` · `clear` | Test buzzer, latch aborted, or reset after inspection |
| `list` · `list 4` · `stats 2` | Inventory, Sauce4 lookup, or timeout counter |

> **Guard against a second dose.** If the ID changes, the board resets or a reply is lost, the delivered amount may be unknown. Inspect the cup and machine. Never automatically clear, repeat or resume a dispense.

---

## 5. Match replies and troubleshoot

Track one request at a time. Use a fresh transaction byte T for each exchange. It wraps after 255 and is separate from the Mega's 16-bit start ID. All two-byte values use the most significant byte first.

| Frame | Bytes 0–3 | Bytes 4–7 |
| --- | --- | --- |
| Request `0x200` | T, unit, `17`, opcode | Two words A and B |
| Reply `0x201` | T, gateway code, unit, `17` | Four result bytes |

Accept only 8-byte standard data replies with matching T, unit and function. Allow 1 s for a reply. The reply omits the requested page, so keep the original request. Check gateway code before decoding the result.

### Status pages

Send opcode `01`, put the page in byte 4 and zero bytes 5–7. Control replies have the page 0 layout. Separate status requests can sample different moments.

| Page | Mega dispenser | Steam wand |
| --- | --- | --- |
| 0 | Error, state, phase, channel | Error, state, zero, zero |
| 1 | Recorded weight and elapsed time | Raw temperature and elapsed time |
| 2 | Next and last start IDs | Temperature and validity flags |
| 3 | Firmware, enabled, scale | Unavailable |
| 4 | Milk state, Sauce state, issue, flags | Unavailable |

Weight, temperature and time are in tenths of g, °C and s. For Mega page 4, flag bits 0, 1 and 2 mean HIGH speed, LOW extension and recorded weight valid, respectively. Check bit 2 before displaying recorded weight.

### When something goes wrong

| Symptom | What to check |
| --- | --- |
| No CAN reply | Check CAN IDs, bitrate, wiring, termination and power. Try `help` to isolate the Nano. |
| Gateway `01` or `02` | Modbus timeout or CRC error. Check slave power, address, A/B/GND and 19200 8N1. |
| Gateway `04` or `05` | Check page and arguments. For a Modbus exception, byte 4 carries the exception code. |
| Codes `06`–`08` | Busy, unexpected result or locked. Query state before any further action. |
| Invalid/open | Check the wand's local `status` and the thermocouple connection. Do not display 0 °C. |

See the [CAN frame reference](CAN_API.md) for all opcodes, ranges, fault numbers, scale states and communication counters. The sample client runs one transaction per invocation. Your application owns completion polling.
