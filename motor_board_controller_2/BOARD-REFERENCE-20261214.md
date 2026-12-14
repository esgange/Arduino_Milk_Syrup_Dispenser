# Mega serial reference · 14 December 2026

## Repeat upload at 15:25

At 15:25 Dubai time on 14 December 2026 the Mega 2560 received the same
`4249617` image again with motor power off and controls idle. All 23,854
firmware bytes matched before and after the write. The programmer verified
all 4,096 EEPROM bytes against the new backup. Only the Mega was flashed.

Both `status` checks showed Sauce online. Milk had answered at 15:21 but
returned zero bytes at `0x2A` on both checks after the repeat upload.
The cause is unconfirmed. No motor command was sent.

```text
IDLE | speed=HIGH | Sauce scale=online | Milk scale=no reply
IDLE | speed=LOW | Sauce scale=online | Milk scale=no reply
```

Local logs and the EEPROM backup are in
`.tools/backups/mega-reflash-20261214-6dLiRJ/`.

## Zero check retries and overload detection

At 15:21 Dubai time on 14 December 2026 the Mega 2560 received
[`4249617`](https://github.com/esgange/Arduino_Milk_Syrup_Dispenser/commit/4249617430e8aefb7f9665cbe468d1bc50aa78a2).
The operator confirmed motor power off and controls idle. The previous
firmware matched `bb2bc59`. The programmer verified all 23,854 firmware
bytes and confirmed all 4,096 EEPROM bytes matched the backup. Both
Nano Every scales kept their existing firmware.

The Mega now repeats the three-reading zero check if the weight drifts
before motor start. A valid over-range report above 999.0 g after tare
latches `OverLoad` (error 14, status 10). Simulation covered both behaviors.
The live check sent only `status` at 115200 baud. No dispense was requested.

```text
Boot | IDLE
Manual speed=HIGH
> status
IDLE | speed=HIGH | Sauce scale=online | Milk scale=online
Manual speed=LOW
> status
IDLE | speed=LOW | Sauce scale=online | Milk scale=online
```

Local backups, the firmware image and verification logs are in
`.tools/backups/mega-before-upload-20261214-ySfE85/`.

## Negative weight update

At 14:52 Dubai time on 14 December 2026 the Mega 2560 received
[`bb2bc59`](https://github.com/esgange/Arduino_Milk_Syrup_Dispenser/commit/bb2bc593d64157de455b04fb23303433ab60bcb1).
Motor power was off and controls were idle. The previous application matched
`1d510a7`. The programmer verified all 23,658 firmware bytes and confirmed
that all 4,096 EEPROM bytes matched the backup. Both Nano Every boards kept
their installed v2 firmware.

The Mega now accepts the zero reported by either scale for a negative
reading. It uses subsequent positive weights at 0.1 g precision even when
the scale retains its negative-weight flag. Simulated dispensing covered
this behavior with the installed Nano code. The live check used only
`status` at 115200 baud and left the motors off.

```text
Boot | IDLE
Manual speed=HIGH
> status
IDLE | speed=HIGH | Sauce scale=online | Milk scale=online
Manual speed=LOW
> status
IDLE | speed=LOW | Sauce scale=online | Milk scale=online
```

The local backup, firmware image and verification logs are in
`.tools/backups/mega-before-upload-20261214-Q3KVH7/`.

## USB decimal update and both scales online

At 14:41 Dubai time on 14 December 2026 the Mega 2560 received
[`1d510a7`](https://github.com/esgange/Arduino_Milk_Syrup_Dispenser/commit/1d510a7a7ce6f799ab78e1f7607c666a1be2ed18).
The operator confirmed motor power off and controls idle. The previous
application matched `c24ad10`. The programmer verified all 23,658 firmware
bytes and confirmed that all 4,096 EEPROM bytes matched the backup.

The startup guide and both 115200 baud status checks showed the following.

```text
For g, % and s, 20 = 20.0. Check status for completion.
Boot | IDLE
Manual speed=HIGH
> status
IDLE | speed=HIGH | Sauce scale=online | Milk scale=online
Manual speed=LOW
> status
IDLE | speed=LOW | Sauce scale=online | Milk scale=online
```

Both scales returned valid I²C frames. Only the Mega was programmed.
The host tests covered whole and fractional timeouts. The live check sent
only `status` and did not test tare, weight accuracy or motor operation.
Backups, the firmware image and logs are stored locally in
`.tools/backups/mega-before-upload-20261214-L2RW8m/`.

## Sauce connection verified

On 14 December 2026 at 14:25 Dubai time, after the operator corrected
the crossed signal wires, the Mega received **20 valid Sauce replies in
20 consecutive `status` checks** at one-second intervals. All replies
from `0x2B` passed the nine-byte length, protocol version and checksum
checks. The controller stayed idle for all 18 checks at HIGH and the
last two at LOW.

```text
IDLE | speed=LOW | Sauce scale=online | Milk scale=no reply
```

Only the Sauce link was under test. The Mega and Nano Every ran their
restored firmware. No firmware or calibration changes were needed.
This check covered I²C reads only. It did not exercise a tare, weight
accuracy, dispensing or motor operation.

## Sauce I²C diagnosis

On 14 December 2026, with motor power disconnected, the Mega and Sauce
Nano Every were connected to the PC. USB identified both boards. The
Nano loaded its calibration, but two sets of 20 Mega `status` checks
returned `Sauce scale=no reply`. Milk was outside this test.

- Both Nano Every builds (`arduino:megaavr:nona4809` with register emulation
  on and off) matched the Sauce flash readback byte for byte. The compiled
  address was `0x2B`. The Mega ran `c24ad10`.
- With the motor outputs disabled, the temporary Mega test saw both lines
  HIGH at rest. At 100 kHz and 50 kHz, all ten address checks per rate
  returned address NACK and all reads returned zero bytes without a bus
  timeout. Three slower software checks also returned NACK.
- With the original Mega code restored, a temporary Nano program sampled
  signal transitions during six `status` requests. **The clock reached A4
  and data reached A5.** Using A4 as the clock decoded `0x55` then `0x57`
  in all six captures, the expected read bytes for `0x2A` then `0x2B`.
  Using A5 as clock decoded neither address. In a separate test the Nano
  I²C peripheral received zero callbacks across five requests at `0x2B`.
  This localizes the reversal to the path between the boards. The exact
  connector, cable or trace responsible was not determined.

With power and USB disconnected, verify the two signal paths end to end.

| Signal | Mega | Four-pin scale socket | Scale CN1 | Nano Every |
| --- | --- | --- | --- | --- |
| SDA (data) | D20 | Pin 3 | Pin 3 | A4 |
| SCL (clock) | D21 | Pin 2 | Pin 2 | A5 |

The restored motor design labels the four-pin sockets CN2 and CN3. The
older PCB in the repository uses CN2 and CN4. Pin 1 is ground and pin 4
carries the supply. Leave both unchanged. Check actual pin numbers and
continuity at the board headers as connector views can be mirrored.

Both boards were restored. The Mega verified all 23,628 program bytes
and 4,096 EEPROM bytes. The Nano verified all 10,950 program bytes and
256 EEPROM bytes against the fresh backup, preserving the current calibration.
No motor, dispense or remote tare command was sent. Temporary images,
captures and backups remain local in
`.tools/backups/sauce-link-check-20261214-h4Tc0K/`.

## Scale status and tare update

On 14 December 2026 at 14:05 Dubai time, the Mega 2560 received the modular
firmware from [`c24ad10`](https://github.com/esgange/Arduino_Milk_Syrup_Dispenser/commit/c24ad10ab7d9a069b415e22926ea0711bdaf7c36).
The operator confirmed motor power off, controls idle and scales powered.
This update adds [scale feedback to USB `status`](USB_TESTING.md#checking-the-scales-with-status)
and starts relay sequencing after the selected scale confirms tare and the
Mega verifies three fresh near-zero readings.

- The controller, integrated Mega and Nano simulation and Python tests passed.
  The Mega reported signature `0x1e9801`. Flash and EEPROM backups passed
  Intel HEX checks. The previous application matched `1308bca`.
- Arduino CLI wrote and verified 23,628 application bytes. The HEX SHA-256
  was `3f7bf101cc1e018d00e17dcbd097c5d152c3969176490b526d30005c5b328f1d`.
  Backups, firmware image, checksums and logs are stored locally in
  `.tools/backups/mega-before-upload-20261214-JTvAQp/`.

After a USB reset the Mega reported the following at 115200 baud. The
host sent only the two requests marked with `>`.

```text
Boot | IDLE
Manual speed=HIGH
> status
IDLE | speed=HIGH | Sauce scale=no reply | Milk scale=no reply
Manual speed=LOW
> status
IDLE | speed=LOW | Sauce scale=no reply | Milk scale=no reply
```

The speed reports arrived 19.58 seconds apart. Neither Sauce (`0x2B`)
nor Milk (`0x2A`) returned any bytes on either check. The cause remains
unconfirmed. Neither scale was programmed. No motor or tare command was
sent, so dispensing and tare timing on the physical boards remain unverified.

## Buzzer and fault debounce upload

On 14 December 2026 at 13:36 Dubai time, the Mega 2560 received the modular
firmware from [`1308bca`](https://github.com/esgange/Arduino_Milk_Syrup_Dispenser/commit/1308bca649290a0c12bce1d6fd07008a85da05e0).
This build includes the [buzzer codes](README.md#mega-buzzer-codes) and
[fault debounce](README.md#fault-debounce) of 1 s for the motor controller
and 3 s independently for each leak sensor. The operator confirmed USB
power only and idle controls. Neither scale was programmed.

- The controller, integrated firmware and Python tests passed before upload.
  The bootloader reported device signature `0x1e9801`. Both read-only backups
  passed Intel HEX checks. The previous application matched `90bd9f5`.
- Arduino CLI wrote and verified all 21,972 application bytes. The HEX
  SHA-256 was `be4cd0f1a8a2fe15b1fa225f6c7a23df15742328a976447e655a04bd507007e9`.
  The captures, firmware image, checksums and logs are stored locally in
  `.tools/backups/mega-before-upload-20261214-q4Tt5j/`.

After a USB reset, the startup guide included `beep`. At 115200 baud
the host sent only the three requests marked with `>` below.

```text
Boot | IDLE
Manual speed=HIGH
> status
IDLE | speed=HIGH
> beep
Buzzer test | 1 short beep
Manual speed=LOW
> status
IDLE | speed=LOW
```

The two speed reports arrived 19.58 seconds apart. USB confirmed the
buzzer command was accepted. Sound, relay contacts and fault timing on
physical inputs remain unverified. No motor commands were sent.

## Reset and manual speed update

On 14 December 2026 at 13:16 Dubai time, the Mega 2560 received the modular
sketch from [`90bd9f5`](https://github.com/esgange/Arduino_Milk_Syrup_Dispenser/commit/90bd9f5db2dc09dda84262c9c6fcad4af3667899).
The operator confirmed USB power only, manual buttons released and automatic
commands stopped. The scales were unchanged.

- The host tests passed. The bootloader reported signature `0x1e9801`.
  Read-only flash and EEPROM captures passed Intel HEX validation. The
  previous application bytes matched the earlier `2ec8d22` upload.
- Arduino CLI wrote and verified 20,456 application bytes. The uploaded
  HEX SHA-256 was
  `bf1c2161bb635da59f8e953b0d846ee6b1e1d3b72b0d9833d19b9a805c263b72`.
  The local folder `.tools/backups/mega-before-upload-20261214-fIHLRa/`
  holds the captures, firmware image, checksums and logs.

After a USB reset the board printed the command guide at 115200 baud.
Two `status` requests checked the selected speed during and after startup.
No `clear`, motor, dispense or rinse command was sent.

```text
Boot | IDLE
Manual speed=HIGH
IDLE | speed=HIGH
Manual speed=LOW
IDLE | speed=LOW
```

The host received the HIGH and LOW notices 19.58 seconds apart. The first
status request left HIGH active. This check observed firmware reports only.
The reset button, relay contacts, motor voltage and powered operation were
not tested.

## Mega 0x0300 upload

On 14 December 2026 at 12:49 Dubai time, the Mega 2560 received the
modular Controller 2 sketch from [`2ec8d22`](https://github.com/esgange/Arduino_Milk_Syrup_Dispenser/commit/2ec8d2286868a8a60fcf6607ebda47b0e2a096b2).
External motor power was disconnected and the manual controls were idle.
Only the Mega was programmed. The [matching scale firmware and Modbus
changes](RELIABILITY.md) are required before automatic dispensing.

- Arduino CLI 1.5.1 and Arduino AVR Boards 1.8.6 built the sketch for
  `arduino:avr:mega:cpu=atmega2560`. The host regression tests passed.
- The bootloader reported signature `0x1e9801`. Before programming, avrdude
  read the previous flash and EEPROM with writes disabled. Both Intel HEX
  files passed checksum and address checks. The flash contained the
  `Mega One-Shot Dispenser` banner. All 4,096 EEPROM bytes read as `0xFF`.
- The local backup folder `.tools/backups/mega-before-upload-20261214-b3zOOa/`
  holds both readbacks, the new HEX, checksums and verification logs.
  The old flash is a binary backup. Its source revision remains unknown.
- The programmer wrote and verified all 19,028 application bytes.
  The new HEX SHA-256 is
  `6ef524753edea23a1509c3324352b3ede711c3b8d3d10ec6a5a3b9cf8965d5f8`.

At 115200 baud the board printed help automatically. The `list` reply
confirmed Sauce1–15, Milk1–7 and the rinser on D49. A second `status`
after 21 seconds showed the same idle state with no intervening reset.

```text
kind=reply cmd=status ack=state usb=2 rc=0 error=0 error_name=None status=0 phase=0 phase_name=idle channel=0 scale=0 weight_x10=0 elapsed_x10=0 commissioned=1
```

Only `status` and `list` were sent. In that earlier build, status ended startup HIGH.
Relay timing, GPIO levels, scale feedback and powered operation remain untested.

## Previous Mega One-Shot firmware

The operator reported that the Mega was connected by USB with external motor
power disconnected. These notes preserve the operator's Serial Monitor
transcript. The installed build is unidentified.
The [November upload record](UPLOAD-20261105.md) describes an earlier build.

### Serial Monitor transcript

The operator confirmed that the banner and full command guide appear
automatically at startup, through the line ending in `omit for low speed`.
The operator did not have to type `help`. The `status` reply follows the
guide, then the `list` reply begins at `=== Motors ===`.

```text
Mega One-Shot Dispenser + Leak Monitor + Modbus RTU ready. Type 'help'.
Commands:
  list
  status
  clear
  abort
  dispense <motor> <target_g> <slowPct0-100> <softCut0-100> <timeout_s>
  rinse <seconds>
  trigger <motor> <seconds> [s|speed]
  Motor selectors: motor1..motor22, sauce1..sauce14, milk1..milk8, sN, mN
  s|speed selects high speed; omit for low speed
systemStatus: IDLE (code=0)  faultFlag=OFF
=== Motors ===
MOTOR1 (Sauce1) -> pin 2 : OFF
MOTOR2 (Sauce2) -> pin 3 : OFF
MOTOR3 (Sauce3) -> pin 4 : OFF
MOTOR4 (Sauce4) -> pin 5 : OFF
MOTOR5 (Sauce5) -> pin 6 : OFF
MOTOR6 (Sauce6) -> pin 7 : OFF
MOTOR7 (Sauce7) -> pin 8 : OFF
MOTOR8 (Sauce8) -> pin 9 : OFF
MOTOR9 (Sauce9) -> pin 10 : OFF
MOTOR10 (Sauce10) -> pin 11 : OFF
MOTOR11 (Sauce11) -> pin 12 : OFF
MOTOR12 (Sauce12) -> pin 25 : OFF
MOTOR13 (Sauce13) -> pin 27 : OFF
MOTOR14 (Sauce14) -> pin 29 : OFF
MOTOR15 (Milk1) -> pin 31 : OFF
MOTOR16 (Milk2) -> pin 33 : OFF
MOTOR17 (Milk3) -> pin 35 : OFF
MOTOR18 (Milk4) -> pin 37 : OFF
MOTOR19 (Milk5) -> pin 39 : OFF
MOTOR20 (Milk6) -> pin 41 : OFF
MOTOR21 (Milk7) -> pin 43 : OFF
MOTOR22 (Milk8) -> pin 45 : OFF
[clear] system state reset; outputs off; speed=LOW (standby, coil OFF); faultFlag=OFF
[event] ABORTED t=0.000 s
Unknown command. Type 'help'.
```

The firmware reported idle, no flagged fault and all 22 listed motors OFF.
The status line has two spaces between `(code=0)` and `faultFlag`. Help
advertises `rinse`, but the list gives no rinser channel, pin or state.
The transcript does not establish electrical output levels or scale health.

The last three lines appeared after the motor list. The `clear` reply reports
LOW speed, coil OFF and a cleared fault flag. The `abort` event shows a time
of `0.000 s`. The only `status` reply precedes both commands, so the state
and fault flag after the abort remain unknown. The transcript omits the
input that produced the unknown-command reply.

### Comparison for future firmware work

| Feature | Installed firmware, as shown | Controller 2 at `7345b6f` (version `0x0201`) |
| --- | --- | --- |
| Startup | Mega One-Shot banner and automatic command guide | Automatic command guide followed by a structured boot reply |
| Status | Human-readable state, code and fault flag | Structured USB reply with status, error, phase, channel and scale |
| List | One row per motor with number, ingredient name, pin and state | Pins grouped by ingredient, rinser pin and structured USB reply |
| Clear | Reports a reset, outputs off, LOW speed, coil OFF and fault flag OFF | A successful clear turns off the motors and rinser and leaves the speed relay selection unchanged |
| Abort | Prints an `ABORTED` event with elapsed seconds | From healthy idle, replies `cmd=abort ack=ok` with `status=6` and `phase_name=fault` |
| Unknown command | Prompts the user to type `help` | Replies `cmd=invalid ack=rejected` with `error_name=BadArgs` |
| Motor selection | Help lists `motor1` through `motor22`, ingredient names and short aliases | Ingredient names, short aliases and numeric Mega pins. No `motorN` selector |
| Ingredients | Motors 1–14 are Sauce1–14. Motors 15–22 are Milk1–8 | Channels 1–15 are Sauce1–15. Channels 16–22 are Milk1–7. Channel 23 is the rinser on D49 |
| Trigger speed | Help lists `s` and `speed` for high speed, low speed by default | Parser accepts both forms and defaults to low speed |

All 22 motor numbers match the pins in [BoardConfig.h](BoardConfig.h) and
the [agreed Controller 2 mapping](hardware-map.csv). Names match through
MOTOR14. MOTOR15 (D31) is Milk1 on the installed board and Sauce15 in
Controller 2. MOTOR16–22 (D33 through D45, odd pins) are Milk2–8 on the
board and Milk1–7 in Controller 2. Keep the agreed 15 sauce and 7 milk
layout when reproducing the console. In particular, `milk1` refers to a
different pin in each layout.

The [legacy sketch](../dispenser_I2C_master_modbusRTU_slave/dispenser_I2C_master_modbusRTU_slave.ino)
matches the banner, core command list, idle status, `clear` and unknown-command
replies. Its `logEvent()` adds an extra `g,` after the event label. For an
abort immediately after a clear, it prints `[event] ABORTED g, t=0.000 s`.
The installed board prints `[event] ABORTED t=0.000 s`. The legacy sketch
also waits for `help`, lacks the final two help lines and lists 8 milk names
before 15 sauce names without the `MOTOR` numbers.

An offline test of the [Controller 2 USB console](UsbConsole.cpp) with
simulated hardware confirmed that an unknown command leaves the abort
fault latched. The [controller](Controller.cpp) accepts `clear` only when
no operation is active and the inputs have been healthy for at least
500 ms. Copying the installed board's `coil OFF` message would be misleading
unless the relay state is known.

For future work, distinguish a physical channel (`motorN`), a short milk name
(`mN`) and a bare Mega pin number. Preserve the structured replies used by
the [USB client](../tools/dispenser_usb.py) when considering a human-readable
status display.

Exact serial line endings, active and faulted `status` replies, Modbus IDs
and scale routing remain unverified on the installed build. The comparison
used the supplied transcript and offline checks. No firmware image was
read or written.
