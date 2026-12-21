# Single-file Arduino IDE sketch

Open `motor_board_controller_2_single/motor_board_controller_2_single.ino` in
Arduino IDE, or copy the entire file into a new sketch. This is a complete raw
`.ino`; it does not need companion headers or C++ files. Keep it separate from
the modular sketch so definitions are not compiled twice.

Read the [upgrade checklist](../motor_board_controller_2/RELIABILITY.md).
The matching scales and a transaction-aware Modbus master are required for
their respective functions. Regenerate the export from the repository root
with `python3 tools/export_firmware.py --scales` to prepare both scale folders too.

This export (`0x0300`) assigns channels 1–15 to Sauce1–15, channels 16–22 to
Milk1–7, and channel 23 to the rinser. Sauce1–3 and Milk1–7 dispense on the
Milk scale. Sauce4–15 dispense on the Sauce scale. It embeds the `BoardConfig`, `Controller`, `Protocol`,
`ScaleProtocol`, `OperationJournal`, `UsbConsole` and Mega sketch sources. Motor commands are enabled with
`kHardwareCommissioned = true`. Physical fault shutdowns, timeouts, abort, relay
delays, the one-actuator restriction, and Modbus fault reporting remain active.
Each reset clears prior faults and discards the previous operation. With
healthy inputs, manual speed is HIGH from 0.5 s to 20 s unless a run, `clear`,
`abort` or a new fault intervenes. Status polls leave the timer alone.
At startup the Mega leaves motor and rinser outputs off. A manual
button can run a motor independently, even during abort. Read the
[manual button and relay notes](../motor_board_controller_2/README.md#manual-buttons-and-the-startup-relay)
before testing. A timed trigger or rinse must start within 1 s of acceptance.

[Fault debounce](../motor_board_controller_2/README.md#fault-debounce) requires
1 second of continuous motor fault or 3 seconds on either individual leak
sensor. Running outputs may continue during debounce. New starts, restarts
and `clear` require all inputs healthy for 500 ms.

`abort` immediately reports the latched fault (normally Aborted, error 8)
and blocks new starts until `clear` succeeds or the board resets. During dispensing, the motor
stops for 500 ms before the relay selects LOW and remains off for another
50 ms while the relay settles.

Disconnect external motor power before uploading. Select Arduino Mega or Mega
2560 / ATmega2560, using Arduino AVR Boards 1.8.6. The standalone sketch compiled
with 26,800 bytes of flash and 4,653 bytes of static RAM. See the
[Mega upload records](../motor_board_controller_2/BOARD-REFERENCE-20261214.md)
for the versions verified on the board.

After a successful manual upload, open Serial Monitor at 115200 baud / New Line.
Startup prints the command guide and `Boot | IDLE` or a named fault.
Serial Monitor reports [live events](../motor_board_controller_2/USB_TESTING.md#live-events)
as the controller runs, including scale faults, leak inputs and completion.
A plain `status` restores live messages after a structured `@` request.
On a healthy idle board, expect `Manual speed=HIGH` at 0.5 s and
`Manual speed=LOW` at 20 s. `help` repeats the guide. `status` shows
the selected speed and both scale connections when idle. During a dispense
it shows the selected scale’s feedback, elapsed seconds and recorded grams
when available. Only the selected scale tares. The Mega starts relay
sequencing after three fresh near-zero readings for that dose.
For grams, percentages and seconds, USB accepts whole numbers or one decimal
place. A dispense timeout of `20` or `20.0` sets a 20-second timer.
If an active dispense is still short, the Mega allows
[one automatic LOW extension](../motor_board_controller_2/README.md#dispense-timeout)
of up to 3 seconds of pumping with the same tare. Speed switching time is
separate. The Mega stops at cutoff or latches `Timeout` if still short.
Use `@status` for detailed USB v2 fields. Send `beep` while idle for a
single short test beep from the active-HIGH driver on A4. See the
[Mega buzzer codes](../motor_board_controller_2/README.md#mega-buzzer-codes)
for startup, completion and fault sounds. Each error code sounds once
until a successful `clear` or reset.

See [USB testing instructions](../motor_board_controller_2/USB_TESTING.md) for
commands and the separate logic/powered test procedures. The electrical hardware
is not qualified by this software flag. The canonical development sources remain
in `motor_board_controller_2/`; this single-file export is a snapshot.
