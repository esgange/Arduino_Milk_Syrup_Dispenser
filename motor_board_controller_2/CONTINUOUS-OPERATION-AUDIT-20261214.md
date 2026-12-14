# Continuous operation audit · Mega and Nano Every

> **Historical findings.** See the [Mega 0x0300 upgrade and recovery notes](RELIABILITY.md)
> for implemented fixes, compatibility changes and remaining hardware checks.

**Hold unattended dispensing.** A stale weight can keep a dose running, and
a timed command can start after a long communications delay. Both problems
can occur on day one. The normal motor timers passed rollover testing.

Audited on 14 December 2026 at [`9e88fa5`](https://github.com/esgange/Arduino_Milk_Syrup_Dispenser/tree/9e88fa5d921b333854471683c2267d853300d284).
Scope covers Mega Controller 2 `0x0202`, its USB and Modbus interfaces and
the Nano Every scale sketch. Results describe repository code and offline
tests. The [installed Mega firmware](BOARD-REFERENCE-20261214.md) differs.
No port was opened, board flashed or real motor energized.

**Follow-up in [Mega 0x0203](AUDIT.md#manual-speed-and-log-volume).**
An accepted trigger or rinse now times out if it cannot start within 1 s.
The results below describe the earlier build. The stale scale and other
findings were still open at 0x0203.

## Fix before unattended use

### 1. Require fresh scale data and distinguish overload

The [scale compatibility tests](SCALE-COMPATIBILITY-20261214.md) showed a
motor starting 3.25 s into an unfinished tare and restarting LOW on a cached
reading. The Mega checks that the scale answers, but a new reply can contain
the same old sample. Startup tare, local tare and calibration can wait
indefinitely for [HX711 data](https://github.com/esgange/Arduino_Milk_Syrup_Dispenser/blob/9e88fa5d921b333854471683c2267d853300d284/dispenser_slave_scale_feedback/dispenser_slave_scale_feedback.ino#L215-L249).
The separate timeout helper above that loop is unused by these operations.

In simulation, the [scale filter](https://github.com/esgange/Arduino_Milk_Syrup_Dispenser/blob/9e88fa5d921b333854471683c2267d853300d284/dispenser_slave_scale_feedback/dispenser_slave_scale_feedback.ino#L773-L823)
reported 999.0 g for both 999.0 g and 1,100.0 g. Only the local display knew
the second was over range. With a 999.0 g target, the Mega stopped the motor
and then reported normal completion at 999.0 g. A negative test reading of
−10 g became zero. This clipping hides out-of-range weights. A valid
in-range weight alone also cannot establish whether a
particular cup has room for the dose.

**Change both sketches together.** Include a dose identifier, tare status,
sample counter, sensor health and range flags. Require new, valid samples
before initial start and LOW restart. Stop and latch a fault on stale or
invalid feedback. Keep local tare and calibration out of active doses. Set
recipe-specific maximum mass and time limits using measured flow and container
capacity. The firmware maximum of 600 s is too broad to serve as a fill limit
for every recipe.

### 2. Expire old motor commands

The [Mega loop](https://github.com/esgange/Arduino_Milk_Syrup_Dispenser/blob/9e88fa5d921b333854471683c2267d853300d284/motor_board_controller_2/motor_board_controller_2.ino#L127-L144) services fault and
deadline checks while an RTU frame is pending. New output transitions can
wait indefinitely because [timed-run deadlines](https://github.com/esgange/Arduino_Milk_Syrup_Dispenser/blob/9e88fa5d921b333854471683c2267d853300d284/motor_board_controller_2/Controller.cpp#L108-L124)
start only in `Running`. Dispense has an overall deadline from acceptance.

| Offline test | Observed behavior |
| --- | --- |
| Accept a 0.1 s trigger or rinse over USB, then feed one zero byte per millisecond to the simulated RTU port for 60 s with no frame gap and no intervening commands | The first output turned on 60.053 s after acceptance. It then ran for 0.1 s. |
| Same input load, but already running | The timed output stopped on schedule. |
| Poll status while the delayed start is pending | [Command handling](https://github.com/esgange/Arduino_Milk_Syrup_Dispenser/blob/9e88fa5d921b333854471683c2267d853300d284/motor_board_controller_2/Controller.cpp#L52-L62) can advance the pending start by calling a full tick. |
| Leave a USB trigger line without its terminator for 60 s | The [line receiver](https://github.com/esgange/Arduino_Milk_Syrup_Dispenser/blob/9e88fa5d921b333854471683c2267d853300d284/motor_board_controller_2/Protocol.cpp#L90-L99) still accepted the late newline and started the operation. |
| Repeat an identical Modbus timed command after it finished, with the same sequence | Two output starts. The [sequence is echoed](https://github.com/esgange/Arduino_Milk_Syrup_Dispenser/blob/9e88fa5d921b333854471683c2267d853300d284/motor_board_controller_2/Protocol.cpp#L68-L80) without duplicate suppression. |

Add an acceptance-to-start deadline enforced even during restricted ticks
and before processing status. Expire partial USB lines and discard the
remainder through the next delimiter. Test that old commands cannot run when
traffic clears. For automatic dosing, agree on unique transaction IDs with
the master and reconcile uncertain completions before retrying.

### 3. Bound communication failures and plan for resets

- **Scale receive buffer.** The [scale callback](https://github.com/esgange/Arduino_Milk_Syrup_Dispenser/blob/9e88fa5d921b333854471683c2267d853300d284/dispenser_slave_scale_feedback/dispenser_slave_scale_feedback.ino#L584-L603)
  accepts a target with trailing data and leaves the extra byte unread.
  The [Arduino megaAVR 1.8.8 Wire implementation](https://github.com/arduino/ArduinoCore-megaavr/blob/1.8.8/libraries/Wire/src/Wire.cpp#L272-L291)
  then skips receive callbacks. In a host test with these routines, the next
  ten correctly sized writes went unprocessed. The current Mega sends exactly
  three bytes. Validate length and drain the whole transaction on every path.
- **Missed read deadline.** The [poll timer](https://github.com/esgange/Arduino_Milk_Syrup_Dispenser/blob/9e88fa5d921b333854471683c2267d853300d284/motor_board_controller_2/Controller.cpp#L141-L160)
  was enforced at 250 ms without service. A read begun at 249 ms that took
  4 ms succeeded at 253 ms because the controller updated the timestamp before
  the second check. Compare completion against the previous timestamp first.
- **RS-485 transmission.** With the transmit-complete bit held low in
  simulation, the [transmit path](https://github.com/esgange/Arduino_Milk_Syrup_Dispenser/blob/9e88fa5d921b333854471683c2267d853300d284/motor_board_controller_2/motor_board_controller_2.ino#L127-L136)
  still serviced local stop deadlines but left USB abort unread at 60 s.
  Add a transmit deadline, release the bus and enter a fault on expiry.
  The fault was injected. Its frequency on hardware is unknown.
- **Stalls and power loss.** Neither sketch configures a watchdog. A stalled
  Mega loop cannot service its software timeout. [Controller startup](https://github.com/esgange/Arduino_Milk_Syrup_Dispenser/blob/9e88fa5d921b333854471683c2267d853300d284/motor_board_controller_2/Controller.cpp#L4-L11)
  initializes outputs off and forgets the interrupted dose and previous
  fault. A reboot cannot confirm delivery. Verify independent output shutdown
  during a stall or reset, record reset cause, and require reconciliation
  before accepting another dose after an interruption.

## Counter rollover and arithmetic

The AVR time counters wrap after about 49.71 days for
[`millis()`](https://github.com/arduino/reference-en/blob/master/Language/Functions/Time/millis.adoc)
and 71.58 minutes for
[`micros()`](https://github.com/arduino/reference-en/blob/master/Language/Functions/Time/micros.adoc).
Two long-lived timestamps need changes.

| Finding | Impact | Correction |
| --- | --- | --- |
| [Scale buzzer](https://github.com/esgange/Arduino_Milk_Syrup_Dispenser/blob/9e88fa5d921b333854471683c2267d853300d284/dispenser_slave_scale_feedback/dispenser_slave_scale_feedback.ino#L937-L941) retains the expired deadline and tests a signed 32-bit difference | After 24.86 days without a new buzzer deadline the output can turn HIGH again for up to another 24.86 days. A deadline that lands exactly on zero suppresses the beep. | Use an active flag, measure unsigned elapsed time from the beep start and clear the flag at 50 ms. |
| [Mega healthy-input timer](https://github.com/esgange/Arduino_Milk_Syrup_Dispenser/blob/9e88fa5d921b333854471683c2267d853300d284/motor_board_controller_2/Controller.cpp#L21-L32) continues to age after qualification | After 49.71 days of uninterrupted healthy inputs, new starts and clear can report `NotReady` for 500 ms. The [checks](https://github.com/esgange/Arduino_Milk_Syrup_Dispenser/blob/9e88fa5d921b333854471683c2267d853300d284/motor_board_controller_2/Controller.cpp#L63-L79) do not interrupt an existing run. | Remember that the healthy interval completed. Reset qualification only at boot or when an input becomes unhealthy. |

The largest slowdown numerator is 9,990,500 and the maximum run limit
is 600,000 ms. Both use 32-bit arithmetic. Even 32 full-scale
[24-bit HX711 samples](https://cdn.sparkfun.com/datasheets/Sensors/ForceFlex/hx711_english.pdf)
sum to at most 268,435,456 in magnitude. The tare routine uses a 64-bit sum.
The six-sample filter resets its count and accumulator each window. No
growing total was found in these paths.

## Memory and test evidence

| Compiled target | Flash used | Static SRAM | Remaining for runtime and stack |
| --- | ---: | ---: | ---: |
| Mega 2560, AVR 1.8.6 | 15,728 B | 2,824 / 8,192 B | 5,368 B |
| Nano Every, megaAVR 1.8.8 | 13,022 B | 746 / 6,144 B | 5,398 B |

No per-dose dynamic allocation was found in either sketch. Scale EEPROM writes
occur on calibration save. The Mega checks its fixed [RTU and USB input buffers](https://github.com/esgange/Arduino_Milk_Syrup_Dispenser/blob/9e88fa5d921b333854471683c2267d853300d284/motor_board_controller_2/Protocol.h#L12-L40).
A conservative combination of the longest response fields and help occupies
579 bytes plus a terminator in the [640-byte output buffer](https://github.com/esgange/Arduino_Milk_Syrup_Dispenser/blob/9e88fa5d921b333854471683c2267d853300d284/motor_board_controller_2/UsbConsole.h#L19-L24).
Serial receive capacity is separate. The [AVR serial driver](https://github.com/arduino/ArduinoCore-avr/blob/1.8.6/cores/arduino/HardwareSerial_private.h#L99-L118)
can drop bytes when its ring buffer fills. Static memory figures do not
measure peak stack use or prove sustained serial throughput.

Both board builds succeeded. `make test` passed 14 controller groups, including
60,000 Modbus frames, and 28 Python USB tests. Additional temporary C++ host
tests used simulated time, GPIO, serial ports and scale samples with address
and undefined-behavior sanitizers. The scale model used 32-bit AVR widths for
the buzzer comparison and HX711 sign handling. The compiled Nano instruction
sequence also tests bit 31 of the buzzer difference.

| Accelerated check | Result |
| --- | --- |
| 1,000,000 Mega dispenses rotating through 22 channels, 4.4 s per dose and 5.6 s idle | 115.74 simulated days, two clock wraps, 29 million reads, two expected motor starts per dose and no unexpected starts. This schedule missed the 500 ms readiness window, which a separate boundary test reproduced. |
| 4,401 rollover positions in a dispense, including the 500 ms slowdown rest and 50 ms relay wait | All completed with the expected output sequence. |
| 600 s maximum timed runs and a 600 s dispense timeout across rollover | All stopped as expected. |
| 2,100 RTU gap rollover positions, scale display scan and 60 s idle timer | Passed. |
| 10,000 simulated leak, stop, recovery and clear cycles | Outputs stayed off after clear until the next explicit command. |
| 1,000,000 six-sample scale windows | Filter count, sum reset and expected test weights passed. |

For a regression test, set the simulated clock to the first healthy reading
plus 2³² ms. Check new starts and clear at offsets of 0, 499 and 500 ms.
The current code refuses the first two and accepts the third. For the scale,
advance to 2³¹ ms after an expired, nonzero beep deadline without another
tare. The buzzer should stay off. In both tests use a 32-bit clock and
keep the original controller and scale state across the time jump.

## Evidence still needed on hardware

After fixes, repeat these fault cases with motor power isolated and capture
the output pins. Verify startup, reset, brownout and disconnected sensor
behavior. Measure worst-case stack headroom, serial backlog, scale update
intervals and shutdown latency. Capture the [scale clock pulses](https://github.com/esgange/Arduino_Milk_Syrup_Dispenser/blob/9e88fa5d921b333854471683c2267d853300d284/dispenser_slave_scale_feedback/dispenser_slave_scale_feedback.ino#L168-L190)
under peak I²C load and compare them with the HX711 timing limits.
Use an attended soak at the expected peak
duty and longest idle period to check drift, actual delivered mass, overrun
after shutoff, temperatures and relay cycling. Track resets, missed readings,
timeouts, duplicate commands and unexpected output transitions. Simulated
time cannot establish physical reliability or continuous motor duty ratings.
