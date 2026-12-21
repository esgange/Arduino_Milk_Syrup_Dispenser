# USB control and testing

Run the commands below from the repository root on `main`.
The source enables motor commands (`kHardwareCommissioned = true`); fault protection
and the one-actuator restriction remain in force. This does **not** electrically
qualify the board. The [November upload](UPLOAD-20261105.md) used a motor-disabled
build. The [December upload record](BOARD-REFERENCE-20261214.md#buzzer-and-fault-debounce-upload)
includes the Mega's USB acknowledgement of `beep`. Audible patterns and
physical fault timing still need a bench check.

Read the [v3 upgrade checklist](RELIABILITY.md) first. Use the matching Nano
Every scale firmware on both units and update the reference master if used.
A reset clears prior faults and discards the previous operation. Check the
amount already delivered before sending any new request. A persistent leak or
motor fault at startup will trip again after [debounce](README.md#fault-debounce).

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
   Startup prints the same command guide as `help` and a boot line.
   Wait about three seconds and send `status`. With healthy inputs and no
   run or stop command, expect `IDLE | speed=HIGH` followed by both scale results.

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

These commands leave the manual speed timer alone. On a healthy board the
startup guide is followed by these messages over the first 20 seconds.

```text
Boot | IDLE
Manual speed=HIGH
Manual speed=LOW
```

The first speed change occurs at 0.5 s and the second at 20 s from
controller startup. The speed describes the Mega's selection. There is no
feedback from the relay contacts. Motor and rinser outputs remain off.
A parallel button can still run a motor. A new run takes over the speed.
`clear`, `abort` or a new fault ends the manual window. An asserted input
at boot keeps speed LOW. The boot line can show `Boot | IDLE` while a
fault is pending. After 1 s of continuous motor fault or 3 s on either
individual leak sensor, expect a fault such as
`[event] FAULT LeakFault | Manual HIGH blocked | leak sensor 1`. A new start during qualification
returns `NotReady`. Use `status` to check the current latched fault.

The reset button, a power interruption that restarts the board and a
watchdog reset all start a fresh session. An old `Aborted` or `Interrupted`
cannot block HIGH. A stopped or interrupted dose never resumes.

### Buzzer test

With external motor power disconnected and the active-HIGH driver connected,
listen for two short beeps when the Mega selects manual HIGH. Wait until the
startup beeps finish. Send `beep` in Serial Monitor or the Python console.
Expect `Buzzer test | 1 short beep` and one 50 ms beep. Check `status`
again. The controller should stay idle. At 20 seconds from startup, expect
one long beep when manual speed returns to LOW.

A busy controller or a sound in progress rejects the test with `Busy`.
Faults keep their own alarm. The test never starts a motor, changes speed,
clears a fault or starts a scale reading. `@beep` requests the structured
USB reply. See [all beep patterns](README.md#mega-buzzer-codes).

### Reading replies

The startup guide explains the number format. For grams, percentages and
seconds, the Mega treats `20` and `20.0` identically. You can also use one
decimal place, as in `20.5`. A USB dispense timeout can be 1.0–600.0 s.
Motor selectors still use whole numbers.

For example, `dispense Sauce4 100 90 98 20` and
`dispense Sauce4 100.0 90.0 98.0 20.0` represent the same request.
Send one command only. The acceptance reply should read
`dispense accepted | motor=Sauce4 | target=100.0 g | timeout=20.0 s`.
Look for the automatic completion or fault message. Use `status` to check the current state.

| Example reply | Meaning |
| --- | --- |
| `IDLE \| speed=LOW \| Sauce scale=online \| Milk scale=no reply` | The controller is idle. Only the Sauce scale answered. |
| `rinse accepted \| duration=10.0 s` | The Mega accepted a ten-second rinse. Poll `status` for progress. |
| `RUNNING \| speed=HIGH \| motor=Milk1 \| weight=12.3 g \| elapsed=3.3 s \| Sauce scale=not checked \| Milk scale=ready` | Current motor, latest recorded dose weight and time since acceptance. |
| `FAULT Aborted \| motor=Rinser \| elapsed=7.8 s` | The operator stopped the rinse 7.8 seconds after acceptance. |
| `rinse rejected \| Aborted` | The stop is still latched in this session. |
| `Cleared \| IDLE` | The controller cleared the fault. Manual HIGH only reopens on reset. |

### Checking the scales with `status`

When idle or faulted, `status` reads Sauce (`0x2B`) and Milk (`0x2A`)
without starting a motor, taring a scale or clearing a fault. Each result
describes the current I²C check. `online` means a protocol v2 reply with
valid length and checksum. Calibration and fresh weight still need separate
verification. `no reply`, `bus timeout` and `invalid reply` distinguish a
missing reply, a stalled transfer and malformed data. `sensor fault` means
the scale replied with a sensor failure.

Place the cup on the Milk scale for Sauce1–3 and Milk1–7. Use the Sauce
scale for Sauce4–15. For example, Sauce1 starts with
`[event] TARING | Milk scale | motor=Sauce1 | elapsed=0.0 s`.

During a dispense, only the selected scale receives a tare request and
regular polls. `status` uses that feedback and reports `waiting` until the
scale answers with the correct dose ID, `taring` while it measures zero,
and `ready` after valid readings begin. The Mega checks three distinct
near-zero readings, relay settling and a fresh reading before starting.
The other scale shows `not checked`. Trigger and rinse skip both probes.
If a scale reports an old dose while idle (`in use`), diagnostic reads of
that address pause for 1.2 s to let the Nano expire the dose.

For a 100 g dose, a 0.6 g reading just before motor start returns the Mega
to `TARING`. Leave the cup still. Three fresh readings such as 0.5, 0.4
and 0.5 g pass the check. The Mega repeats the relay delays and requires
a fresh reading at or below 0.5 g before it can start. It keeps the
original tare, so drips still count. The scale can show `ready` during
the check because it is already providing valid weights.

If zero is still unconfirmed 5 s after command acceptance, look for
`ScaleFault` and `tare timed out`. Each retry uses the remaining time.
A shorter recipe timeout can stop the operation earlier. A pre-start
target hit or cutoff reports `cutoff reached before motor start`.

A failed tare request can produce
`dispense rejected | ScaleFault | Sauce scale tare request failed`.
Another start while that fault is latched reports `(latched)`. A later
`status` can show the earlier fault and a scale that has since come online.
Reconnection alone cannot resume the dose.

If the selected scale reports more than 999.0 g after tare, the Mega stops
and reports, for example, `FAULT OverLoad | motor=Sauce4 | weight>999.0 g`.
The reading can return to zero and the scale can show `online` while the
fault remains latched. Inspect the dose before using `clear`. Structured
replies use error 14 and status 10. The numeric weight field retains the last
valid reading. Update clients that limit error or status codes to the previous range.

The Mega reports weight only when a dose has produced a valid sample. It
keeps the last recorded value and elapsed time after stopping. Check
`status` for an idle result with the expected last motor or a named fault.
A reset or `clear` discards those details and cannot confirm completion.
`abort` immediately latches `Aborted` even from idle. An earlier active fault
keeps priority. `clear` requires stopped outputs and 500 ms of healthy inputs.

For an active dispense still below cutoff at the requested timeout,
`status` can show `RUNNING | speed=LOW | timeout extension`. Keep the same
cup in place. The Mega allows [one automatic LOW extension](README.md#dispense-timeout)
of up to 3 seconds, with the normal motor-off pause when changing speed.
No command is needed. The elapsed time includes the entire dose. If cutoff
is still missing at the end, expect `FAULT Timeout` and four short beeps.
Inspect delivery before clearing. Trigger and rinse timing are unchanged.

### Live events

Open Serial Monitor at **115200 baud**. Each new event prints automatically,
including events from Modbus operations. For example, a Sauce4 dispense
that loses scale communication while running might show these lines.

```text
[event] TARING | Sauce scale | motor=Sauce4 | elapsed=0.0 s
[event] Tare ready | motor=Sauce4 | weight=0.0 g | elapsed=0.5 s
[event] Relay settling | speed=HIGH | motor=Sauce4 | weight=0.0 g | elapsed=0.6 s
[event] RUNNING | speed=HIGH | motor=Sauce4 | weight=0.0 g | elapsed=0.7 s
[event] FAULT ScaleFault | Sauce scale no reply | motor=Sauce4 | weight=32.1 g | elapsed=3.2 s
```

The weight on a communication fault is the last valid sample. A successful
run shows cutoff, settling and `Completed | IDLE`. Zero checks, the slowdown
pause, timeout extension, return to standby, and Modbus command results also
produce messages. Plain USB commands such as `abort` and `clear` have their
own immediate replies. The parallel motor buttons have no feedback to
the Mega, so the monitor cannot report individual button presses.

A motor or leak fault prints once after debounce. Later changes identify
the confirmed inputs, including leak sensor 1 or 2, and preserve the first
latched fault. For example, if the motor alarm sounds first, then sensor 2
trips, and both inputs subsequently recover, the monitor shows

```text
[event] FAULT MotorFault | motor fault input
[event] Alarm inputs changed | latched=MotorFault | motor fault input | leak sensor 2
[event] Alarm inputs inactive | latched=MotorFault
```

Each error code sounds once until a successful `clear` or reset. Both leak
sensors share the same beep pattern. Each sensor still appears separately
in the log. Steady readings and routine Modbus polls produce no extra
lines. An inactive input does not clear the fault. Type
`status` if you connected after an alarm. The scale also has its own short
tare beep. The Mega reports tare readiness from the scale measurements.

The Mega reuses a 640-byte output buffer and queues up to 16 event snapshots
in RAM. Commands take priority. A delayed message marked `Earlier` happened
before the latest command. If the queue fills, the Mega keeps the newest
events and warns `Earlier events dropped | check status`. The controller
never waits for the terminal to read a message. Neither board keeps a
growing log. Limit retention in any external recorder.

### Structured replies for software

Prefix each command with `@`, for example `@status`. These requests use
the USB v2 `kind=reply` fields. `@status` adds `sauce_scale` and `milk_scale`
with underscores in multiword values. `@help` and `@list` print their
guide before the structured acknowledgement. The first `@` request or client
synchronization discards queued notices and suppresses automatic messages.
A line already transmitting finishes first. A valid plain command such as
`status` restores live events. Machine clients should keep polling for
completion. A new `Boot |` line always marks a fresh session.

| USB v2 field | Meaning |
| --- | --- |
| `cmd` / `ack` | Command name and `accepted`, `rejected`, `state` or `ok`. An accepted start still requires polling. |
| `rc` / `error` / `error_name` | Result and error. An executed abort normally returns `ack=state` with `error=8`. |
| `status` / `phase` / `phase_name` | [Controller state and phase](README.md#modbus-rtu) |
| `channel` / `scale` | Channel 1–22 or rinser 23, scale 1 Milk or 2 Sauce. Zero means none. |
| `weight_x10` / `elapsed_x10` | Tenths of grams and seconds. Divide by ten, so `elapsed_x10=78` means 7.8 seconds. |
| `commissioned` | 1 enables motor commands in software, 0 locks them. |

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
`status`. The invalid line cannot start an actuator. Its expected BadArgs
response advertises `prefix=@` on this build. The client then adds `@` to
each command automatically. It also accepts earlier USB v2 firmware that
always returns structured replies. It sends no automatic `clear`.

At `dispenser>` enter the same commands as in Serial Monitor. The client also
accepts explicit `low`/`high` for trigger, translating them into the existing wire
syntax. For example, `trigger Sauce1 0.5 high` sends `@trigger Sauce1 0.5 speed` on this build.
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
Structured USB replies have command labels. Channel and elapsed checks cannot distinguish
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
| `abort` from idle, during an operation or during the speed change | Outputs off, pending start cancelled, Aborted error 8 latched until clear or reset |
| `clear` after recovery | Idle, outputs remain off |
| Reset after an abort or interrupted run | All motor and rinser pins LOW. With healthy inputs, D23 goes HIGH at 500 ms and LOW at 20 s. |
| Send `status` during startup HIGH | Reports `IDLE \| speed=HIGH`. The timer continues to 20 s. |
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
The 45 s timer includes tare, the rest and relay delays. If still short
while running LOW at 45 s, this dose may run until 48 s. Once cutoff
stops the pump it stays off during settling. Verify final delivered weight independently.
A new sample must arrive after relay settling. If the scale cannot produce
fresh measurements, the controller latches ScaleFault and keeps the motor off.

## Repeatable local verification (no board required)

```sh
cd "$HOME/Barns Dispenser"
make test
make stress
make compile
```

The C++ suite runs 37 test groups against Controller, Protocol and UsbConsole
under ASan/UBSan. These cover 60,000 malformed/random Modbus frames, USB reply
preservation, scale status, tare completion and zero retries, the slowdown rest,
immediate abort, Busy rejection, beep timing, one-shot alarms, alarm priority,
independent input debounce, timer wrap and fault cases.
The integrated simulation runs the Mega and Nano sketches together with simulated
GPIO, I²C, EEPROM and HX711 readings. The optional `make stress` target runs
a million dispensing cycles with simulated feedback. The Python suite uses simulated serial/time to check startup, parsing, acceptance
versus completion, bounded waits, no retries, resets/disconnects, and Ctrl-C ordering.
Neither suite opens a real serial port. `make compile` builds for Mega 2560 with
the local `.tools/` toolchain; it does not upload.
