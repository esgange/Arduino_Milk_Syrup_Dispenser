# Barns dispenser CAN interface, revision 1

Start with the [CAN master user guide](CAN_MASTER_GUIDE.md) for a walkthrough.

A client can control the dispenser and steam wand directly over CAN. No Hamra,
MQTT or USB session is required. The Nano Every translates each completed
request to Modbus RTU on RS-485. The default bus uses **500 kbit/s** Classic CAN.
Use **0x200** for requests and **0x201** for replies. Slave **1** is the Mega
and slave **2** is the steam wand. Use a single command owner at a time.

## First read-only check

On an already configured SocketCAN interface, monitor replies in a separate
terminal with `candump can0,201:7FF`. Wait for the matching response before
sending another request.

```sh
cansend can0 200#0101170500000000   # interface and supported Mega commands
# Expected 201#0100011701041CFE with installation defaults
cansend can0 200#0201170600040000   # look up Sauce4
# Expected 201#0200011704020418
cansend can0 200#0301170100000000   # actual Mega state
# Example  201#0300011700000000 on a freshly reset idle Mega
```

Match T, slave and function. Ignore unrelated, remote, extended, error, FD
and wrong-length frames. Use a bounded timeout such as 1 second. The client
must distinguish gateway errors, device faults, start acceptance and completion.

## Transport

All payloads contain exactly 8 bytes. All multi-byte quantities are big-endian.
Only standard data frames on the configured request ID are processed.
Use one requester and a fresh 8-bit transaction identifier T per request.
One RTU transaction may be in progress. Additional CAN requests receive BUSY.
A USB abort or steam off can wait for the current frame exchange. No write
is retried. A failed request can have an unknown physical outcome.

## Generic Modbus

| Bytes | Request on 0x200 | Reply on 0x201 |
| --- | --- | --- |
| 0 | T | T |
| 1 | Slave 1–247 | Gateway status |
| 2 | Function | Slave |
| 3 | Address high | Function |
| 4 | Address low | Data 0 |
| 5–6 | Quantity or value | Data 1 and 2 |
| 7 | Zero | Data 3 |

The installation build enables FC01–04. Generic FC05/06 writes are disabled
by default and return gateway status 08. All appliance controls below use
function 0x17 and remain enabled.

FC01/02 read 1–32 coils or discrete inputs packed least-significant bit
first in each byte. FC03/04 read 1–2 holding or input registers. The
start address is zero-based. Unused data bytes are zero. FC05 writes
0x0000 or 0xFF00 and FC06 writes one 16-bit register. A successful write
echoes its validated address and value. The two appliance slaves implement
FC17 hex only. Use a generic test slave for this example.

```text
CAN request  200  01 01 03 00 00 00 01 00
RTU request       01 03 00 00 00 01 84 0A
CAN reply    201  01 00 01 03 12 34 00 00     for register 0 = 0x1234
```

## Appliance extension, function 0x17

The generic payload cannot carry a seven-word dose. The extension uses
`T slave 17 opcode A_hi A_lo B_hi B_lo`. Values below are hexadecimal
opcodes. A and B are 16-bit words. The reserved bytes of generic requests
are unchanged. For multi-frame commands send the rows left to right with
the same T and slave within 350 ms. Allow about 3 ms between frames.
Only a complete, ordered command reaches RTU. Expect one final reply.
A missing fragment expires. An abort cancels incomplete staging.

| Target | Operation | Opcode and operands (A, B) |
| --- | --- | --- |
| Both | Status | `01(page << 8, 0)` |
| Both | Clear, abort | `02(0,0)`, `03(0,0)` |
| Mega | Beep | `04(0,0)` |
| Mega | Dispense | `8A(seq, motor << 8)` → `4A(grams10, slow10)` → `0A(soft10, timeout10)` |
| Mega | Rinse | `0B(seq, seconds10)` |
| Mega | Trigger | `8C(seq, (motor << 8) + high)` → `0C(seconds10, 0)` |
| Wand | Off | `04(0,0)` |
| Wand | Init | `0A(seconds10, 0)` |
| Wand | Froth | `0B(tempC10, timeout10)` |
| Wand | Clean | `8C(valve10, steam10)` → `0C(standby10, 0)` |

A suffix 10 means tenths of the indicated unit. Motor means **Modbus ID**.
Use a dedicated rinse request for the rinser. A motor byte of 23 decimal
selects Sauce3. It cannot start a rinse.

| Line | Channel in status | Motor byte in request, decimal |
| --- | --- | --- |
| Sauce1–15 | 1–15 | 21–35 |
| Milk1–7 | 16–22 | 11–17 |
| Rinser | 23 | No motor byte |

Target is 0.1–999.0 g. Slowdown and soft parameters are 0–100%.
Dose timeout is 1–600 s. Trigger, rinse and init are 0.1–600 s.
The gateway accepts froth timeouts of 0.1–600 s. Wand v2.6 and later honor shorter
requests and cap frothing at 90 s locally, including during bus silence.
Each clean interval can be 0–600 s and at least one must be positive.
The wand uses a positive target in tenths of a degree Celsius.

Wand v2.7 starts in OFF (state 7) and accepts new operations from OFF or IDLE.
After 90 seconds of standby inactivity it releases its motor control signals;
status polling does not restart this timer. Active cycles are not interrupted.
Successful standby becomes OFF, while timeout/abort states 5/6 remain latched
after automatic OFF. The CAN/Modbus register layout is unchanged.

High is 0 for LOW or 1 for HIGH. Rinse always uses HIGH. For a whole-second timeout the master uses RTU opcode 10
decimal, otherwise 13 decimal. The wand uses its own command definitions.

Replies use the generic envelope with function 0x17. Gateway status 0 means a
validated exchange. Check the application error and system state separately.
All controls return page 0. Status selects one page per request.

| Page | Bytes 4–7 |
| --- | --- |
| 0 | Command error, system status, phase, channel. The last two bytes are zero for the wand |
| 1 | Recorded weight or unverified raw wand temperature, then elapsed time, both 16-bit tenths |
| 2, Wand | Temperature in tenths of °C, then sensor flags, both 16-bit. Use this page for temperature |
| 2, Mega | Next start ID, last accepted Modbus ID, both 16-bit |
| 3, Mega | 16-bit firmware version, actuation enabled, scale number |
| 4, Mega | Milk state, Sauce state, scale issue, flags. See the tables below |

### Status values

| Field | Values in decimal |
| --- | --- |
| System | 0 idle, 1 active, 2 motor fault, 3 leak, 4 scale fault, 5 timeout, 6 aborted, 7 wand off, 8 serial fault, 9 interrupted, 10 overload |
| Command error | 0 none, 1 busy, 2 motor, 3 leak, 4 scale, 5 timeout, 6 bad arguments, 7 invalid command, 8 aborted, 9 locked, 10 not ready, 11 sequence, 12 link, 13 interrupted, 14 overload |
| Phase | 0 idle, 1 taring, 2 motor off delay, 3 relay settling, 4 running, 5 finishing, 6 fault |
| Scale number | 0 none, 1 Milk, 2 Sauce |
| Scale state | 0 unchecked, 1 online, 2 no reply, 3 invalid reply, 4 bus timeout, 5 sensor fault, 6 in use, 7 waiting, 8 taring, 9 ready |
| Scale issue | 0 none, 1 tare request, 2 tare timeout, 3 read failed, 4 dose mismatch, 5 measurement, 6 stale, 7 cutoff before start, 8 no reply, 9 invalid reply, 10 bus timeout, 11 sensor fault |
| Flags | Bit 0 HIGH speed, bit 1 automatic LOW extension, bit 2 recorded weight valid. Ignore other bits |

Each status page samples the slave independently. Use page 4 for scale
details. Page 1 reports the recorded dose weight, which can be unavailable.
Mega page 2 contains start IDs, separate from both the line ID and CAN transaction T.
The gateway checks the Modbus sequence echo and result word internally.
CAN status is polled. USB event text is local to the Mega.

For the wand, consult system status even if the command error is zero.
Status 5 is Timeout, 6 Aborted and 7 Off. Its elapsed field is updated by
the wand at specific transitions.

### Wand temperature

Ask `c.help` for the highest supported page. The gateway replies with
`01 02 1C 3E` in bytes 4–7 by default. Older gateways may advertise only
pages 0–1 or reject page 2. Report temperature as unknown in that case.
Wand page 2 uses a single seven-word Modbus STATUS exchange. Bytes 4–5
contain register `0x0104` (tenths of °C) and bytes 6–7 contain `0x0106`
(flags). Bit 1 indicates validity support and bit 0 indicates a valid
sample. **Use the number only for `0x0003` and a successful exchange.**

```text
200  31 02 17 01 02 00 00 00    Request wand page 2
201  31 00 02 17 00 00 00 02    Invalid/open or no valid sample yet
201  31 00 02 17 00 00 00 03    Valid 0.0 °C
201  31 00 02 17 02 8D 00 03    Valid 65.3 °C
201  31 00 02 17 00 00 00 00    Unknown, legacy wand
```

Unexpected flags produce gateway error 07. A communication failure gives
no usable measurement. Discard any cached temperature on failure. Do not
combine the legacy page 1 number with another page's flags. This feature
reports sensor state only. It does not change the wand's frothing logic.

### Mega start and completion

Read pages 0, 3 and 2 before a start. Require IDLE, no error, firmware
`0x0300` and actuation enabled. Supply exactly the next ID (1–65535).
The gateway verifies the version, idle state, enable and ID before any start.
On USB it obtains the ID for you. Acceptance is separate from completion.
Poll pages 0 and 2 until idle with the same last ID. A healthy dose may
use one automatic LOW extension of up to 3 seconds. Keep the same ID. An abort normally
reports error 8 and system 6. A reset, lost response or changed ID can
leave the amount unknown. Inspect the delivery and clear deliberately
before starting again. Never replay a dispense after an error. The wand
does not persist operation IDs. Use one command source at a time.

```text
01 01 17 01 00 00 00 00    Mega status
05 01 17 01 03 00 00 00    Mega firmware and enable
02 02 17 01 00 00 00 00    Steam wand status
03 01 17 01 02 00 00 00    Mega next and last IDs
04 01 17 8A 00 02 18 00    Example only if next ID is 2, Sauce4
04 01 17 4A 03 E8 03 84    100.0 g, 90.0%
04 01 17 0A 03 D4 00 C8    98.0%, 20.0 s, starts the dose
```

## Local discovery and counters

These read-only operations use the same function 0x17 envelope. The Nano
answers them without touching RS-485, changing the next start ID or probing
a scale. They work with the Nano alone. Use actual status to test the slave.
All query indexes are 16-bit A values. B must be zero.

| Query | Slave | Opcode (hex) | A | Reply bytes 4–7 |
| --- | --- | --- | --- | --- |
| help | 1 or 2 | 05 | 0 | CAN revision, last status page, 16-bit operation mask |
| list | 1 | 06 | 0 | 0, Sauce count, Milk count, rinser channel |
| list | 1 | 06 | 1–23 | channel, group, line within group, Modbus ID |
| stats | 1 | 07 | 0–7 | One unsigned 32-bit big-endian counter since reset |

In the mask, bit N describes base operation N. For fragmented operations,
use the final opcode. Fractional dispense is included in bit 10. Default
masks are `0x1CFE` for Mega and `0x1C3E` for wand. Read-only builds omit
control bits. List group 1 means Milk, 2 Sauce and 3 Rinser. The rinser
returns zero for line and ID. Counter indices 0–7 select successful RTU
exchanges, failed or rejected requests, timeouts, CRC errors, CAN overflows,
bus-off events, lost CAN frames and dropped log lines. Counters wrap at 32 bits.
Earlier gateway firmware may return invalid request for these local queries.

## Gateway status and recovery

| Hex | Meaning |
| --- | --- |
| 00 | Successful local query or validated RTU response |
| 01 | Response timeout |
| 02 | CRC error |
| 03 | Unsupported function |
| 04 | Invalid request |
| 05 | Modbus exception, code in byte 4 |
| 06 | Busy |
| 07 | Unexpected reply, stale start ID or unresolved outcome |
| 08 | Writes disabled or actuation locked |
| 09 | Communication failure |

The master drains late traffic and waits a full 200 ms after a failed
exchange or a late byte before reusing the bus. Set LateGuardMs above the
maximum expected late-response interval. Generic RTU reads do not carry
a transaction ID. An arbitrarily late identical reply cannot be distinguished.
FC17 replies additionally echo a sequence.

## Example client

Use Python 3.10+ and install `python-can==4.6.1`. The first commands read
the gateway and slaves. The last commands only print example frames.
Run from the firmware repository root.

```sh
python3 tools/gateway_can.py help
python3 tools/gateway_can.py list 16
python3 tools/gateway_can.py stats 2
python3 tools/gateway_can.py status 4
python3 tools/gateway_can.py c.status
python3 tools/gateway_can.py c.status 2
python3 tools/gateway_can.py --dry-run --tid 4 --seq 2 dispense sauce4 100 90 98 20
python3 tools/gateway_can.py --dry-run --seq 3 trigger milk1 1.5 speed
python3 tools/gateway_can.py --dry-run --seq 4 rinse 2
python3 tools/gateway_can.py --dry-run c.clean 1 2 3
```

The tool sends one request per invocation. A successful start exits after
acceptance. Check pages 0 and 2 for completion, with the same last start ID.
A successful status read can report a fault. An abort normally returns an
Aborted fault and requires explicit clear. No client should automatically
clear or replay a dose after a timeout or uncertain outcome.
