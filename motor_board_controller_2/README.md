# Motor Board Controller 2

Arduino Mega 2560 firmware for the restored Dispenser Motor Controller: **22 motor outputs (Sauce1–15 + Milk1–7), plus one rinser**. Only one of these 23 outputs can be commanded on at a time. This is a new sketch; the original firmware remains unchanged.

For the current USB workflow, start with [USB control, manual Arduino IDE upload, and testing](USB_TESTING.md). The optional [Python console](../tools/dispenser_usb.py) keeps one serial session open and distinguishes acceptance, completion, and faults.

The [14 December Mega upload](BOARD-REFERENCE-20261214.md#zero-check-retries-and-overload-detection)
includes zero check retries and the `OverLoad` fault. Both scales answered at
15:21. After the [repeat upload at 15:25](BOARD-REFERENCE-20261214.md#repeat-upload-at-1525),
Sauce answered both checks and Milk returned `no reply`.

The previous Mega One-Shot firmware used the same motor pins with 14 Sauce and 8 Milk channels.
Check the physical connections from channel 15 onward before powered tests.
Channel 15 on D31 is now Sauce15 and Milk1 starts on D33.

## Status and motor enable

**Version 0x0300 requires a coordinated upgrade.** See the
[release notes and recovery procedure](RELIABILITY.md) before using this
build. They cover the new scale protocol, transaction IDs, watchdogs,
reset handling and the remaining hardware checks from the
[continuous operation audit](CONTINUOUS-OPERATION-AUDIT-20261214.md).

`BoardConfig.h` now sets `kHardwareCommissioned = true`, at the user's request for a motor-enabled build. Dispense, trigger, and rinse are available over Modbus and USB, subject to normal argument validation, healthy inputs, fault latches, and the single-actuator interlock. This flag is software permission, **not proof of electrical qualification**.

Setting the flag back to `false` and rebuilding restores communications-only operation: starts return `HardwareLocked` (error 9, unless another validation/fault condition takes precedence). The firmware has no remote command to change this setting.

Before applying external motor power, complete the checklist below. A successful build/test does not qualify the board's electrical safety. In particular, the restored schematic connects the **5 V relay coil to LOW**, and its power-input connector and fault-bus logic still require verification. This firmware does not change the PCB, buck converter, or auxiliary supplies.

## Hardware mapping

The authoritative table is [hardware-map.csv](hardware-map.csv), derived from the restored schematic, not the older hardware files committed upstream. Motor outputs are active HIGH, high-side switches; no reverse/PWM control is implemented.

| Function | Mega connection |
| --- | --- |
| Channels 1–15, Sauce1–15, Modbus IDs 21–35 | D2, D3, D4, D5, D6, D7, D8, D9, D10, D11, D12, D25, D27, D29, D31 |
| Channels 16–22, Milk1–7, Modbus IDs 11–17 | D33, D35, D37, D39, D41, D43, D45 |
| Channel 23, rinser | D49 |
| Relay/supply selection | D23; optocoupler/transistor drive |
| Shared motor fault | D51, asserted LOW; input pull-up enabled |
| Leak 1 input / excitation | A5 / A6; leak inferred HIGH from legacy design |
| Leak 2 input / excitation | A8 / A9; leak inferred HIGH from legacy design |
| MAX485 direction, DE + /RE tied | D17; HIGH transmit, LOW receive |
| RS-485 UART | Serial1: TX D18, RX D19; CN5.1=A, CN5.2=B |
| I2C | D20=SDA, D21=SCL; Milk scale 0x2A, Sauce scale 0x2B |
| Status indicator | D13 through R12 to CN32; HIGH while busy |
| Buzzer | A4 active-HIGH driver input, LOW when silent |

D47 is unused and never driven by this sketch. CN2/CN3: pin 1=GND, 2=SCL, 3=SDA, 4=LOW (not 5 V). Mega VIN is also LOW. Driver logic uses the board 5 V rail from the Mega as wired.

## Manual buttons and the startup relay

The operator confirmed that the manual motor buttons and Mega outputs drive
the motor controller inputs in parallel. Either can run a motor. The Mega
cannot read the buttons, stop a motor held on by a button or enforce the
one-motor limit across the two control paths. The restored CN31 netlist shows
no onward connection for RINSBUTTON.

| Time from controller startup or reset | D23 with healthy inputs and no commands |
| --- | --- |
| First 500 ms | LOW while the Mega checks the inputs |
| 500 ms through just before 20 s | HIGH for manual operation |
| 20 s onward | LOW while idle |

The reset button, a power drop that resets the Mega, a watchdog reset and
a reset on opening USB all start the same way. The Mega switches all 23
load outputs off, forgets the previous operation and clears all past faults.
It keeps the next transaction ID to reject duplicate starts. The previous
operation never resumes. At boot an asserted input keeps speed LOW
while its [debounce timer](#fault-debounce) runs. A brief pulse can
delay manual HIGH until the inputs have been healthy for 500 ms.
The 20-second window still ends at the original time.

`help`, `list`, `status` and Modbus status polls leave the timer alone.
Invalid or rejected starts do too. An accepted start, `clear`, `abort` or
a new fault ends the window. Only another reset opens it again. A build
with motor commands locked never selects HIGH.

An accepted command takes over speed selection. A HIGH trigger or rinse can
keep HIGH without an extra relay cycle. A dispense returns to LOW for tare.
The 20 s boundary never changes the speed of a commanded run. When an
operation completes or faults, the Mega leaves its motor outputs off for
100 ms before returning HIGH to LOW, unless a new command takes control.

**LOW still runs a motor when its button is pressed.** A button held during
a relay change can keep the driver under load. All buttons also share HIGH
during a commanded HIGH operation. Keep buttons released during transitions,
resets and automatic operation. Verify the relay supply, contact polarity
and independent shutdown with the actual wiring before powered tests.

## Mega buzzer codes

The Mega drives an active-HIGH buzzer module on A4. Each short beep lasts
50 ms, matching the scale. A long beep lasts 300 ms. Beeps in a pattern
are 150 ms apart from the end of one beep to the start of the next.

| Event | Sound |
| --- | --- |
| Startup selects manual HIGH | 2 short |
| Manual HIGH expires at 20 s | 1 long |
| Dispense, trigger or rinse finishes successfully | 1 short |
| `clear` successfully releases a fault | 2 short |
| Abort | 2 long |
| Scale fault or `OverLoad` | 3 short |
| Timeout | 4 short |
| Motor fault | 5 short |
| Leak fault | 3 long |

The two startup sounds follow actual speed selection. A command taking
over speed ends the startup timer silently. An accepted run stops earlier
sounds. The Mega stays quiet through tare, motor operation and settling.
The separate scale can still beep when it finishes tare. The completion
beep confirms the controller finished its sequence. Check the delivered
amount separately.

Each error code sounds **once** until a successful `clear` or reset.
A steady or returning input, status polls, failed clear attempts and repeated
aborts do not restart the pattern. The two leak sensors share one sound.
A new leak can still sound after a motor fault. When both inputs are
confirmed together, the leak takes priority. The Mega keeps the first fault
latched and [logs input changes](USB_TESTING.md#live-events) even after
the buzzer falls silent.

Send `beep` over USB or Modbus opcode 4 for one short test beep while idle. It leaves the
speed timer, motor outputs, scales and transaction ID alone. A run or
another sound returns `Busy`. A latched fault returns its error. There is
no sound for status polls, help, list, rejected commands or clearing an
already idle controller. Timing uses unsigned elapsed milliseconds and
runs alongside the controller without a delay loop or sound queue.

## Fault debounce

| Input | Continuous assertion required | Result |
| --- | --- | --- |
| Motor controller | 1 second | `MotorFault` |
| Leak sensor 1 | 3 seconds | `LeakFault` |
| Leak sensor 2 | 3 seconds | `LeakFault` |

Each timer starts on the first active sample. A healthy sample resets only
that input's timer. Time on one leak sensor never counts toward the other.
The controller stops its outputs and latches the fault on the first
active sample at or beyond the threshold. A simultaneous motor and leak
trip reports the leak first.

**An already running output can stay on during debounce.** Normal cutoff,
scale checks, timeouts and immediate `abort` still apply. Timing continues
across phases and into idle. A shorter pulse causes no latched input fault
or alarm. It still blocks new starts, motor restarts and `clear` until all
inputs have been healthy for 500 ms. An accepted operation keeps its
original deadlines while waiting. A timed start that cannot run within
one second will still time out.

## Operating behavior

- All motor/rinser output latches are set LOW before their pin direction is enabled. D23 starts LOW, then follows the startup window above. External enable pull-downs and interlocks are still required during bootloader and reset intervals.
- Faults stop dispensing, triggering, rinsing, and pending starts. Even from idle, `abort` turns off the outputs and latches `Aborted` (status 6, error 8). A prior fault keeps priority. New starts remain blocked until `clear` succeeds or the board resets. Clearing requires no active operation and 500 ms of continuously healthy fault inputs. It never restarts a motor.
- At startup of an operation the controller holds the motor OFF for 100 ms, selects the supply and waits 50 ms for the relay before starting the motor. The HIGH to LOW transition during dispensing uses a longer rest as described below. These bench timings still need physical verification.
- `kHighRailRelayLevel = true` retains the old assumption that D23 HIGH selects raw 24 V. Confirm contact polarity on the physical relay before enabling outputs; change this setting if needed. LOW is the existing LM2596 rail, intended approximately 7.5–12 V, with no hardware adjustment made here.
- Trigger defaults to LOW. `speed` selects HIGH. Rinse selects HIGH. A trigger or rinse that has not started within 1 s of acceptance latches Timeout (5), even during serial traffic. The requested 0.1–600.0 s duration counts actual output-on time after relay settling.
- Place the cup on the **Milk scale** (`0x2A`) for Sauce1–3 and Milk1–7. Use the **Sauce scale** (`0x2B`) for Sauce4–15. The Mega selects the scale by motor channel for every USB and Modbus dispense, including requests from the CAN gateway.
- Each dispense tares and reads only the selected scale. The Nano averages 20 conversions with the cup and any previous ingredients in place. The Mega waits for three consecutive fresh readings from **0.0 through 0.5 g**, each below the cutoff, then begins relay sequencing.
- A reading of 0.6 g or more before the first motor start resets the three-reading check, even during relay settling. The Mega keeps the pump off and preserves the original tare, so any drips still count. Once the readings settle, the full motor-off and relay delays apply again. All retries share one **5 s** window from command acceptance. If the scale still cannot confirm zero, the Mega latches `ScaleFault` with `tare timed out`. The recipe timeout can expire first. A target hit or cutoff before startup still stops the command immediately, even for targets of 0.5 g or less.
- Initial start and LOW restart each require a fresh sample after relay settling. Once the motor has started, the controller never repeats the zero check for that dose.
- Dispense starts HIGH unless the slowdown threshold rounds to zero, including `slowPct=0`, which starts LOW. Targets must be positive and at most 999.0 g.
- At `target * slowPct / 100`, a running HIGH motor turns OFF for **500 ms** before the relay selects LOW. The motor stays OFF for another 50 ms while the relay settles, so the earliest LOW restart is 550 ms after stopping. Scale polling, fault checks, abort and the original timeout remain active. Reaching the cutoff or receiving a scale hit during either wait cancels the restart and enters finishing.
- `softPct` keeps the legacy *implemented* viscosity curve: early offset = `max(0, 0.25 - 0.005 * softPct)` grams, rounded to 0.1 g (0–0.3 g). The old README's “1.5 g” statement was incorrect. A target/soft threshold or scale hit stops the output; after 500 ms settling the operation completes, even if final weight is slightly below target. There is **no automatic top-up**. Recalibrate recipes and check reported final weight.
- The 1–600 s dispense timeout starts at command acceptance and includes tare and relay delays. An active dose can receive [one automatic LOW extension](#dispense-timeout). The Mega never resends a start or repeats tare.
- I2C uses 100 kHz, with Wire timeout/reset enabled (5 ms per timed wait). Reads are scheduled every 50 ms. Short/invalid/failed reads stop immediately on return. No read for 250 ms after tare stops dispensing, including when serial traffic starves polling. A repeated sample counter also trips ScaleFault after 250 ms, even if I²C still responds. Replies that finish after the deadline cannot refresh it.
- USB output and RS-485 transmission are serviced without long blocking prints/flushes. Fault/deadline checks continue while transmitting. Both boards use watchdogs. Independent output shutdown and current monitoring require hardware.

### Dispense timeout

When a dispense that has already started reaches its requested time below
cutoff, the Mega gives the same dose **up to 3 seconds of LOW pumping once**.
It keeps the original tare, channel, target, cutoff, elapsed clock and transaction
ID. The controller requires healthy inputs and valid scale feedback throughout
the transition. A timeout during tare or before the first motor start keeps
the motor off and latches `Timeout`.

- An already LOW pump stays on for up to 3 more seconds.
- A HIGH pump stops for 500 ms before the relay switches to LOW. After 50 ms
  of relay settling, a fresh sample below cutoff permits LOW to start. An
  existing slowdown finishes its remaining wait. The Mega allows at most
  1 second from the requested timeout to start LOW.
- Cutoff or a scale hit immediately stops pumping, including during the
  switch. The usual 500 ms motor-off settling period can finish across
  either deadline. Feedback faults, overload, physical faults and `abort`
  still stop the operation.
- If the dose is still short after the extra 3 seconds, the motor stops,
  the Mega sounds four short beeps and `Timeout` latches (error and status 5).
  Inspect delivery before `clear`. There is no further attempt.

For `dispense Sauce4 100 90 98 20`, a pump already running LOW at 20 s
can run until 23 s. From HIGH, the earliest LOW start is 20.55 s, so the
3 seconds can end at 23.55 s or slightly later while waiting for a fresh
reading. Keep polling the same operation. Modbus reports ACTIVE until
completion or a fault. A lost reply never authorizes a new dispense.

## Commands and compatibility

Use **115200 baud** and end each line with CR or LF. Startup prints the
same command guide as `help`, followed by `Boot | IDLE` or a named fault.
The guide goes only to the USB console.

```text
help
list
status
beep
clear
abort
trigger Milk1 1.0
trigger Sauce15 1.0 speed
rinse 1.0
dispense Milk1 120.0 50.0 50.0 45
```

Names are case-insensitive; `m1` / `s1` aliases work. Numeric motor selectors in the **local CLI are Mega pin numbers**, preserving legacy behavior: `trigger 25 1` means Sauce12. On the reference master's `d.*` interface, numeric selectors are **Modbus motor IDs** instead. Use names to avoid ambiguity.

USB accepts whole numbers or one decimal place for grams, percentages and
seconds, including the dispense timeout. `dispense Sauce4 100 90 98 20`
and `dispense Sauce4 100.0 90.0 98.0 20.0` are equivalent. A timeout of
`20.5` means 20 seconds and 500 ms. Extra decimal places are rejected.
Send one line and wait for its reply.
Overlong lines, control characters and malformed numbers are rejected.
A received `abort` still executes while the previous reply drains.

Serial Monitor displays short replies such as `rinse accepted | duration=1.0 s`.
It automatically prints [events](USB_TESTING.md#live-events) when a run changes
state, a fault latches or a confirmed alarm input changes. These messages
also cover runs started by the Modbus master. Use `status` at any time to
check the current state or a fault that happened before you connected. An accepted
command or a reset alone cannot confirm delivery. Weight is the most recent
sample from the dose. When idle or faulted, USB `status` checks each scale over I²C
without requesting a tare. For example, `IDLE | speed=LOW | Sauce scale=online | Milk scale=no reply`
means the Sauce board answered with a valid frame. The Milk board did
not answer. With Milk offline, only Sauce4–15 can dispense by weight. During a
dose, `status` uses only the selected scale’s existing feedback. The Modbus
status registers and polling behavior are unchanged.

For scripts, prefix each command with `@` to get the structured USB v2
reply, for example `@status`. Structured requests silence automatic messages
until the next valid plain command or reset. The [Python console](../tools/dispenser_usb.py)
detects the format automatically. See the [USB guide](USB_TESTING.md) for
examples, reset detection and command ordering.

### Modbus RTU

Slave 1, Serial1, **19200 8N1**, function **0x17** only. Broadcast writes are ignored. Every request must write the **entire command starting at 0x0000**, and read 1–13 registers wholly inside `0x0100..0x010C`. Only STATUS also permits an exact 15-register read from `0x0100`. Invalid lengths/counts/ranges are checked before execution. Start and reconciliation requests read all 13 registers. The original 11 remain in place. Exceptions: 1=unsupported function, 2=address, 3=quantity/format; bad CRC is silently discarded.

| Opcode | Complete command register values | Quantity |
| --- | --- | --- |
| STATUS 1 | `1, seq` | 2 |
| CLEAR 2 | `2, seq` | 2 |
| ABORT 3 | `3, seq` | 2 |
| BEEP 4 | `4, seq` (idle buzzer test) | 2 |
| DISPENSE 10 | `10, seq, motorId, target_x10, slowPct_x10, softPct_x10, timeout_s` | 7 |
| RINSE 11 | `11, seq, seconds_x10` | 3 |
| TRIGGER 12 | `12, seq, motorId, seconds_x10, flags` | 5 |
| DISPENSE 13 | Same as 10 with final timeout in tenths of a second | 7 |

Opcode 10 still takes whole seconds from 1 to 600. Use 13 for fractional
timeouts (10–6000 tenths). Both share the same validation and sequence rules.
The [Nano Every gateway](../CAN_Modbus_Gateway/README.md) uses these additive
extensions. Existing v3 transactions and firmware ID remain unchanged.
Older v3 builds reject the longer STATUS read, BEEP and fractional timeouts.

Only trigger flag bit 0 is defined (HIGH rail). Other bits are rejected.

| Result address | Meaning |
| --- | --- |
| 0x0100 | Result: 0=OK, 1=FAIL |
| 0x0101 | Command error. STATUS and ABORT report the latched fault |
| 0x0102 | System: 0=idle, 1=active, 2=motor fault, 3=leak fault, 4=scale fault, 5=timeout, 6=aborted, 8=serial fault, 9=interrupted, 10=overload |
| 0x0103 | Sequence echo |
| 0x0104 | Last weight, g ×10 |
| 0x0105 | Elapsed time from operation acceptance, seconds ×10; frozen on stop |
| 0x0106 | Last selected scale: 0=none/rinse, 1=Milk, 2=Sauce |
| 0x0107 | Phase: 0=idle, 1=taring, 2=dead time, 3=relay settling, 4=running, 5=finishing, 6=fault |
| 0x0108 | Last selected physical channel: 1–22=motor, 23=rinser, 0=none |
| 0x0109 | Firmware version 0x0300 |
| 0x010A | Actuation-enable flag (USB field `commissioned`): 0=locked, 1=enabled; not electrical certification |
| 0x010B | Next valid start ID (1–65535) |
| 0x010C | Latest Modbus start ID, zero after boot, clear or a USB start |

An explicit STATUS with a 15-word read appends two words. The first
(`0x010D`) has Milk in the high byte and Sauce in the low byte. Values
0–9 follow `ScaleState` in Controller.h. The second (`0x010E`) has
`ScaleIssue` in the high byte and flags HIGH (bit 0), timeout extension
(bit 1) and valid dose weight (bit 2). This uses the same guarded scale
check as USB status. Regular 13-word polls never probe either scale.

Errors: 0=None, 1=Busy, 2=MotorFault, 3=LeakFault, 4=ScaleFault, 5=Timeout, 6=BadArgs, 7=InvalidCommand, 8=Aborted, 9=HardwareLocked, 10=NotReady, 11=SequenceError, 12=LinkFault, 13=Interrupted, 14=OverLoad.

Starting with `0x0202`, ABORT immediately returns the resulting fault on both USB and Modbus. Normally the result is 1, error 8, system status 6 and phase 6. Structured USB replies use `ack=state` to confirm the stop. A previously latched fault retains its own error and status. Firmware `0x0201` returned result 0 and error 0 for the stop itself.

Read STATUS, check version 0x0300 and IDLE, then submit exactly one start
with the value from 0x010B as its sequence. The controller advances the ID
before starting. Sequence zero, duplicates and out-of-order starts fail.
Non-start commands continue to echo the supplied sequence. Check 0x010C
on completion polls. Never resend an uncertain start with a new ID. The
[Nano Every gateway](../CAN_Modbus_Gateway/README.md) implements this flow.

### Scale protocol

Use the [current scale sketch and message format](../dispenser_slave_scale_feedback/README.md).
The Mega refuses the legacy three-byte protocol, a mismatched request,
invalid CRC or sensor failure. A responding scale must
continue to produce distinct measurements. Repeated weights are allowed.

During a dispense, exactly 999.0 g after tare is valid. Above 999.0 g the
Nano sends its over-range flag along with the clipped value. The Mega
stops the motor and latches `OverLoad` even if the same reply indicates
the target was reached. The fault persists until `clear` succeeds or the
Mega resets. Register 0x0104 retains the last valid reading, or zero if
there was none. Use status 10 and error 14 to identify the overload.

Sauce and Milk report negative averages as 0.0 g, matching the display.
The Mega ignores the retained negative-weight flag from earlier v2 scales
and uses each fresh reading, including subsequent positive weights.
Slowdown and cutoff keep 0.1 g precision even when the three-digit
display rounds to whole grams. If the weight stays at zero after the motor
starts, the dose can use its LOW extension before latching `Timeout`.

## Build and tests

Verified with Arduino CLI **1.5.1**, Arduino AVR core **1.8.6**, FQBN `arduino:avr:mega:cpu=atmega2560`; no third-party libraries. Wire comes with the core.

On this workstation the toolchain is project-local in ignored `.tools/`; it does not alter the global Arduino installation:

```sh
cd "$HOME/Barns Dispenser"
make test
make stress
make compile
```

For another workstation, install [Arduino CLI](https://docs.arduino.cc/arduino-cli/installation/), then:

```sh
arduino-cli core update-index
arduino-cli core install arduino:avr@1.8.6
arduino-cli compile --fqbn arduino:avr:mega:cpu=atmega2560 --warnings all motor_board_controller_2
make test
```

Host tests require `g++`/make with AddressSanitizer and UndefinedBehaviorSanitizer, plus Python 3.8+. They exercise the same `Controller.cpp`, `Protocol.cpp`, and `UsbConsole.cpp` used in the Mega sketch, with simulated hardware/time. Tests include channel mapping, the optional commissioning lock, mutual exclusion, relay timing, faults/cancelled starts, scale failures, tare/timeout/soft-cut behavior, timer wrap, malformed CLI input, and 60,000 malformed/random Modbus frames. USB tests cover reply preservation, abort while transmitting, Busy rejection, and completion/fault reporting; Python tests use simulated serial to check synchronization, timeouts, disconnects, reset detection, no retries, and serialized abort/poll handling. No pySerial dependency or physical serial port is needed for tests. They do not simulate electrical behavior or qualify physical UART/I2C timing.

Build output is ignored under `build/mega/`. `make compile` does not upload. On 2026-11-05 the user requested an upload, confirmed external motor power was disconnected, and the locked build was uploaded and verified on the connected Mega. See [UPLOAD-20261105.md](UPLOAD-20261105.md) for the firmware hash, backups, and live serial checks. Motor-powered commissioning remains pending.

## Before applying motor power

1. Verify the restored design and assembled board match [hardware-map.csv](hardware-map.csv). Start with motor power disconnected and check all enables remain LOW on boot, reset, communications, and faults. Check external pull-downs and manual-button behavior.
2. Resolve the restored 5 V relay coil on LOW; confirm coil voltage and D23 HIGH/LOW contact polarity. Verify a relay change occurs with zero load current, including motor coast/flyback. Increase off/settle intervals if measured behavior requires it.
3. Qualify the 24 V barrel connection, fuse, wiring, switch current limits, buck thermal/current capacity, and Mega VIN/5 V loading. One 3 A motor does not leave 3 A of additional capacity in an LM2596. No software setting fixes those ratings.
4. Measure D51 logic levels with an actual driver fault and A5/A8 dry/wet levels. Check faults with every operation, missing-scale/SDA-held-low cases, and commands issued at a pending-start boundary. Confirm no automatic restart.
5. Check each stored calibration against the 500 g reference. Verify tare/filter timing, correct address/group, volume/weight accuracy, early cutoff, response to sensor faults, and time limits. Confirm the motor stops on a frozen sample counter.
6. The source enable flag is already true at the user's request. First verify the uploaded firmware's `commissioned=1`/register 0x010A=1 and test GPIO behavior with external motor power disconnected. Only after the hardware checks, perform supervised current-limited, one-load-at-a-time motor tests. Enabling firmware is not a certification or permission to skip hardware fixes.

For a USB-only logic test, send `status`, then `trigger Milk1 0.1` from the local USB console, or `d.trigger Milk1 0.1` through the repository's reference Modbus master. This requests LOW rail and a 100 ms D33 enable pulse after relay timing; it does not require a scale. With motor power disconnected, observe D33 with a logic probe/scope rather than expecting motor movement. `abort` / `d.abort` cancels operation and latches the abort fault; use `clear` / `d.clear` afterward only when inputs are healthy. These are operator test instructions, not commands automatically issued during upload.

See [AUDIT.md](AUDIT.md) for original defects, evidence, and scope.
