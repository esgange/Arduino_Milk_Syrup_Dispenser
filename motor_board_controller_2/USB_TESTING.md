# USB control and testing

Run the commands below from the repository root on `main`.
The source enables motor commands (`kHardwareCommissioned = true`); fault protection
and the one-actuator restriction remain in force. This does **not** electrically
qualify the board. The [November upload](UPLOAD-20261105.md) used a motor-disabled
build. The [December board notes](BOARD-REFERENCE-20261214.md) show a different
console with a `Mega One-Shot` banner. The instructions below describe Controller 2,
which was compiled and tested locally.

Read the [v3 upgrade checklist](RELIABILITY.md) first. Use the matching Nano
Every scale firmware on both units and update the reference master if used.
A reset with an unfinished operation or uncleared fault inhibits startup HIGH
and new starts. Check the dose and fault inputs before an explicit clear.

## Manual Arduino IDE upload

1. Disconnect external motor power for the initial upload/checks. Close other
   programs using the board's USB port, including the Python console.
2. In Arduino IDE, choose **File → Open** and select:
   `motor_board_controller_2/motor_board_controller_2.ino`.
   Keep it in its complete `motor_board_controller_2` folder. Do not paste the `.ino`
   into an empty sketch or copy that file alone: it requires `BoardConfig.h`,
   `Controller.h/.cpp`, `Protocol.h/.cpp`, `UsbConsole.h/.cpp`, `OperationJournal.h` and `ScaleProtocol.h` alongside it.
3. In Boards Manager, install/select **Arduino AVR Boards 1.8.6**. Choose
   **Arduino Mega or Mega 2560**, processor **ATmega2560 (Mega 2560)** if shown,
   and the port corresponding to your connected Mega.
4. Click **Verify**, then **Upload**. Wait for the successful upload message.
5. Open **Serial Monitor**. Set **115200 baud** and **Newline** (CRLF also works).
   Opening the port may reset the board and reopen the [manual HIGH window](README.md#manual-buttons-and-the-startup-relay).
   Startup prints the available reset flags, then the same
   command guide as `help`, followed by the `kind=boot` status line. Wait about
   three seconds, then send
   `status`. This build reports `kind=reply cmd=status`, `usb=2`, and `commissioned=1`.
   A `kind=boot` line is a startup snapshot, not acknowledgement of your command.

The IDE compiles the sketch folder, including the accompanying C++ files; no
third-party Arduino libraries are needed. See the official
[Arduino upload instructions](https://support.arduino.cc/hc/en-us/articles/4733418441116-Upload-a-sketch-in-Arduino-IDE)
for the IDE board selection and upload controls.

## Serial Monitor: start here with external motor power disconnected

Send each line separately and wait for its complete reply:

```text
status
help
list
```

These commands do not request an actuator start. A dry/healthy board should report
`status=0 phase=0`; an asserted fault is reported and latched. Investigate the
input or wiring rather than disabling protection. `commissioned=0` means the
uploaded firmware is locked. Missing `usb=2` means it predates this USB update.

The startup guide and `help` describe the manual speed setting.

```text
Motor speed is HIGH for manual use from 0.5 to 20 s after boot
or until the first command or fault.
```

The Mega leaves motor outputs off during this window. Pressing a manual
button can run a motor. If the controller stays idle, manual speed returns
to LOW at 20 seconds.

The Serial Monitor displays reset flags, the startup guide, boot status and
command replies. Send `help` to display the guide again
if you opened the monitor after startup and missed it. Printing the guide
does not execute any commands. Sending `help`, `list` or `status` ends the manual
HIGH window. The Python console sends `status` on connection.

The Mega reuses a fixed 640-byte reply buffer and holds at most one further
complete line. Neither board stores a growing log. The Mega rotates a fixed recovery record in EEPROM. The Python console writes
to the terminal without creating files. The scale disables periodic and
per-dose debug output by default. If a separate program records serial output
to disk, set a size or rotation limit in that program.

There are no unsolicited completion/fault lines: send `status` to observe progress,
completion, or a latched fault. A long gap in polling does not disable the firmware's
fault and timeout checks. Do not paste a batch of commands; this is not a pipelined
console. `help` and `list` finish with their own `kind=reply` line.

Useful response fields:

| Field | Meaning |
| --- | --- |
| `kind=boot` / `kind=reply` | Startup snapshot / command response |
| `cmd` | Command being acknowledged; `invalid` means parsing failed |
| `ack=accepted` | A start was accepted; **not** evidence of completion or fluid delivery |
| `ack=rejected` | Command failed; inspect `error` / `error_name` |
| `ack=state` | Status snapshot or the resulting fault after an executed abort |
| `ack=ok` | Non-start command acknowledged; inspect status too |
| `rc` / `error` / `error_name` | Command result and numeric/named error |
| `status` | 0 idle, 1 active, 2 motor fault, 3 leak fault, 4 scale fault, 5 timeout, 6 aborted, 8 serial link fault, 9 interrupted |
| `phase` / `phase_name` | Idle, taring, motor-off delay, relay settling, running, finishing, fault |
| `channel` | 1–15 Sauce1–15, 16–22 Milk1–7, 23 rinser, 0 none |
| `weight_x10` | Last recorded grams ×10; **not a fresh idle scale reading** |
| `elapsed_x10` | Time since acceptance, seconds ×10; freezes when stopped |
| `commissioned` | Software motor permission, not electrical qualification |

For a successful start, expect `ack=accepted status=1`. Poll `status` until
`status=0 phase=0` with the selected channel retained, or until a fault/abort state.
A boot/reset or a clear is not proof of completion.

Starting with firmware `0x0202`, an executed `abort` reports the latched fault
immediately, even from idle. The usual reply includes
`cmd=abort ack=state usb=2 rc=1 error=8 error_name=Aborted status=6 phase=6 phase_name=fault`.
If there was an earlier fault, the reply identifies that fault instead.
Subsequent `status` reports the same error. After the inputs have been healthy
for 500 ms, `clear` returns to idle without starting anything. `clear` while
busy returns Busy. Use the updated Python console with this firmware. It also
recognizes the older `ack=ok rc=0 error=0` abort reply with a fault status.

## Optional Python console

Use the console and Mega firmware from the same revision. Check that `list`
shows Sauce1–15 on channels 1–15, Milk1–7 on channels 16–22 and the rinser
on channel 23. Use names or aliases such as `Sauce15` or `m1` in commands.
Channel numbers identify status entries. Bare numbers retain the
[legacy selector mapping](README.md#commands-and-compatibility).

Python 3.8+ and pySerial are sufficient; no GUI or framework. Close Arduino Serial
Monitor before starting it. Use the port you selected in the IDE; the utility
does not scan ports or upload firmware. On Linux/macOS:

```sh
cd "$HOME/Barns Dispenser"
python3 -m venv .venv-usb
.venv-usb/bin/python -m pip install -r tools/requirements-usb.txt
.venv-usb/bin/python tools/dispenser_usb.py --port /dev/ttyACM0
```

Replace `/dev/ttyACM0` with your actual port. On Windows, install the same
requirements with your Python interpreter and use `--port COM5` (your actual COM
number). The utility only accepts an interactive terminal; it has no startup
motor command, piped dosing sequence, automatic reconnect, or start retry.

Opening a Mega serial port may reset it and interrupt a current operation. Keep one
session open for a test sequence. The client waits three seconds (configurable with
`--startup-wait 1..15`), discards startup/old output, sends an invalid control-byte
line to discard any unfinished command from a previous terminal, and queries
`status`. The invalid line cannot start an actuator; its expected BadArgs response
establishes synchronization. No automatic `clear` is sent. This client requires the
updated `usb=2` replies; the earlier uploaded firmware remains usable through the
Serial Monitor, but must be updated before using this client.

At `dispenser>` enter the same commands as in Serial Monitor. The client also
accepts explicit `low`/`high` for trigger, translating them into the existing wire
syntax. For example, `trigger Sauce1 0.5 high` sends `trigger Sauce1 0.5 speed`.
Its `help` describes its commands; `quit` closes the connection.

After a start, the console prints **ACCEPTED (not completed)**, polls status every
0.25 s, and reports **COMPLETED (controller idle)** or **STOPPED** with fault details.
Press **Ctrl-C** to request `abort`. There is only one reader and one command in
flight: a current reply is consumed before sending abort, so a status reply cannot
be mistaken for the abort acknowledgement. The default reply timeout is 1.5 s
(`--reply-timeout 0.1..10`); abort can be delayed by this interval. This is not a
hardware emergency stop. If that reply is missing or the cable disconnects, the
client stops and reports that abort could not be confirmed.

Reads and writes have time limits. The total completion wait is the requested
duration/dispense timeout plus five seconds, with at most one final reply timeout.
The client reports resets, malformed/partial replies, short writes, missing replies,
and disconnects as uncertain outcomes and ends the session. A motor may still be
running after communications fail; firmware time limits remain in force. Use the
independent stop when needed, inspect the vessel/last result, and reconcile the dose
before issuing another start. **Never repeat a start merely because its reply was
lost.** Closing a serial connection is not confirmation of abort.

Use one controlling application and no Modbus master during these USB tests.
USB replies have command labels. Channel and elapsed checks cannot distinguish
every intervening command from another controller. Modbus starts use a separate
[transaction ID check](README.md#modbus-rtu). A partial USB line expires
after 2 s and is discarded through its terminator. Use Serial Monitor with
Newline and send complete lines. Receive saturation or a stuck RS-485
transmitter latches LinkFault. Investigate communication before clearing.

pySerial's documented [timeouts, reads/writes, and port opening behavior](https://pyserial.readthedocs.io/en/latest/pyserial_api.html)
are the basis for the bounded I/O and startup handling. Actual USB/reset timing
still needs the operator checks below.

## USB-only output logic checks — external motor power disconnected

These commands **do assert output GPIOs**. First verify the motor supply is isolated;
use a logic probe/scope on the GPIOs. Healthy fault inputs remain required. Do not
bypass a physical fault to make a test run.

| Operator action | Expected behavior |
| --- | --- |
| `trigger Milk1 0.1` | D33 HIGH for 0.1 s after motor-off/relay delays; LOW supply selected; no scale needed |
| `trigger Sauce1 0.5 speed` | D2 HIGH for 0.5 s; HIGH supply selected; no scale needed |
| `rinse 0.3` | D49 HIGH for 0.3 s after settling; confirms rinse duration is adjustable |
| `trigger Milk1 5`, then `rinse 1` while active in Serial Monitor | Wait for the trigger reply first; rinse is rejected Busy and is not queued |
| `abort` from idle, during an operation or during the speed change | Outputs off, pending start cancelled, Aborted error 8 latched until cleared |
| `clear` after recovery | Idle, outputs remain off |
| Clean reset with no incoming commands | All motor and rinser pins LOW. With healthy inputs, D23 goes HIGH at 500 ms and LOW at 20 s. |
| Send `status` during startup HIGH | D23 returns LOW and stays LOW until a command requests HIGH or the Mega resets. |
| Command a HIGH run across 20 s | The motor runs for the requested time. D23 returns LOW after completion and the 100 ms motor-off wait. |

The manual buttons can hold driver enables active even during a software
abort. Keep them released. A timed start delayed for 1 s after acceptance
must latch Timeout (5) and stay stopped when communications resume.

The Python console waits after a start, so use Ctrl-C to abort there. Use Serial
Monitor for the explicit Busy check. Do not open both applications simultaneously.
Check that every other motor output stays LOW and D47 remains unused. A scope
can measure the 100 ms motor-off interval at initial start, the 500 ms rest
before selecting LOW during dispensing and the 50 ms relay settling interval
after each selection. Serial replies alone do not measure electrical timing.

Without an attached suitable scale, `dispense` is expected to fail with ScaleFault
or time out; it is not the first output test. With powered scales but motor power
isolated, test tare preparation, target readings, and missing-scale shutdowns.
Do not hold an I2C line or inject electrical fault levels without a verified test
fixture compatible with the board's logic voltages.

## Motor-powered checks — separate supervised step

Complete the [README hardware checks](README.md#before-applying-motor-power) first.
Unresolved issues include relay-coil supply, D23 contact polarity, supply/connector/
driver ratings, and D51/leak input logic levels. Use current limiting, a catch vessel,
and an independent stop with one actuator connected/tested at a time.

Only after those checks, explicitly enter suitable short commands, one at a time:

```text
trigger Milk1 0.5
trigger Sauce1 0.5 speed
rinse 2.0
dispense Milk1 120 50 50 45
```

`trigger` defaults LOW; `speed` selects HIGH. `rinse` always selects HIGH and accepts
0.1–600 seconds, as does trigger. LOW is the existing adjustable LM2596 output
(intended approximately 7.5–12 V); HIGH is raw 24 V. Firmware switches supplies;
it does not adjust voltage or provide PWM speed control.

The dispense example tares the Milk scale at 0x2A, targets 120 g and starts HIGH.
At 60 g the motor turns OFF for 500 ms, then the relay selects LOW and settles
for 50 ms before the motor can resume. A target reading or scale hit during
either wait keeps the motor off. Legacy soft setting 50 requests no early cutoff.
The 45 s timeout includes tare, the rest and relay delays. Completion includes
settling without automatic top-up. Sauce uses 0x2B. Verify final delivered weight independently.
A new sample must arrive after relay settling. If the scale cannot produce
fresh measurements, the controller latches ScaleFault and keeps the motor off.

## Repeatable local verification (no board required)

```sh
cd "$HOME/Barns Dispenser"
make test
make stress
make compile
```

The C++ suite runs 23 test groups against Controller, Protocol and UsbConsole
under ASan/UBSan. These cover 60,000 malformed/random Modbus frames, USB reply
preservation, the slowdown rest, immediate abort, Busy rejection and fault cases.
The integrated simulation runs the Mega and Nano sketches together with simulated
GPIO, I²C, EEPROM and HX711 readings. The optional `make stress` target runs
a million dispensing cycles with simulated feedback. The Python suite uses simulated serial/time to check startup, parsing, acceptance
versus completion, bounded waits, no retries, resets/disconnects, and Ctrl-C ordering.
Neither suite opens a real serial port. `make compile` builds for Mega 2560 with
the local `.tools/` toolchain; it does not upload.
