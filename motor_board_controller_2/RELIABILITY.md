# Mega 0x0300 upgrade and recovery

**Install matching firmware on the Mega and both scales before dispensing.**
The 500 g calibration procedure is unchanged. Each `dispense` uses its
requested target and its own timeout of 1–600 seconds. USB accepts whole
seconds or tenths. Modbus opcode 10 uses whole seconds and opcode 13 accepts tenths.
The timer begins at acceptance and includes tare and relay delays.
A running dose can take [up to 3 additional seconds at LOW](README.md#dispense-timeout).
Allow up to 1 second for the transition and 500 ms for motor-off settling
after cutoff. There is no additional cup capacity setting or per-recipe timeout.

## Prepare the boards

1. Keep motor power isolated, release manual buttons and stop automatic
   command sources. Save any existing firmware and EEPROM data you need
   before programming. This build uses the Mega's entire 4 KiB EEPROM
   for the transaction counter. Each Nano stores its calibration in its own EEPROM.
2. Run `python3 tools/export_firmware.py --scales` from the repository
   root. Use Arduino megaAVR Boards 1.8.8 for each Nano Every. Keep each
   sketch with its generated header. The two addresses must differ.

   | Board | Arduino IDE folder | Channels |
   | --- | --- | --- |
   | Sauce | `build/arduino/Scale_Sauce_0x2B/` | 4–15 (Sauce4–15) |
   | Milk | `build/arduino/Scale_Milk_0x2A/` | 1–3 (Sauce1–3) and 16–22 (Milk1–7) |
   | Mega 2560 | `motor_board_controller_2/` or [single-file export](../standalone/README.md) | All outputs including rinser 23 |
   | Optional Modbus master | `CAN_Modbus_Gateway/` | Dispenser slave 1 and cleaner slave 2 |

3. Check each scale unloaded, then with the 500 g block, including after
   power cycling. Verify that it loaded the correct signed calibration.
   A missing or invalid record falls back to 420 counts/g. Recalibrate if
   necessary. Check the actual HX711 sample rate. The [PCB design](SCALE-COMPATIBILITY-20261214.md#timing-and-verification)
   calls for 80 conversions/s. A six-sample window takes about 75 ms
   at that rate. At 10 conversions/s it takes 600 ms and dispensing will
   fault under the 250 ms freshness check.
4. Use Arduino AVR Boards 1.8.6 for the Mega. Follow the [USB checks](USB_TESTING.md).
   The previous three-byte scale replies fail validation. A timed trigger
   or rinse does not test the scale connection. With motor power isolated, use
   [USB `status`](USB_TESTING.md#checking-the-scales-with-status) to check
   both addresses before a supervised powered test.
5. For Modbus, update the [Nano Every gateway](../CAN_Modbus_Gateway/README.md)
   or implement the [13-register handshake](README.md#modbus-rtu). The
   master's status polls leave manual startup HIGH unchanged. Use one command
   source at a time.

## How the firmware handles faults

| Condition | Response |
| --- | --- |
| Tare pending | Motors stay off. A reading above 0.5 g but below cutoff before the motor starts resets the three-reading check, including during relay settling. The original tare stays in effect. The 5 s tare deadline and command timeout continue to run. |
| Cutoff reached before motor start | A target hit from the Nano or weight at or above the cutoff stops the command with ScaleFault. The Mega keeps the motor off. |
| Negative weight | A fresh negative average counts as 0.0 g, including after tare. A sustained negative reading can keep a dose running through the LOW extension. |
| Over 999.0 g after tare | The Nano reports over-range. The Mega stops its outputs and latches `OverLoad` (status 10, error 14) even during final settling. Check the actual contents before clearing. |
| Lost or invalid feedback | A bad frame, wrong dose ID, unhealthy sensor or frozen counter causes ScaleFault. A new measurement is required for both the initial start and LOW restart. A stable weight is valid when the sample counter advances. |
| HIGH to LOW | The motor stays off for 500 ms before switching the relay, then at least 50 ms for the relay to settle. Reaching cutoff during the rest prevents restart. |
| Dispense timer expires | A healthy dose that has already started gets one automatic LOW extension. The same tare and transaction remain active. If the pump cannot start LOW within 1 s or still has not reached cutoff after 3 s at LOW, the Mega stops and latches `Timeout`. The master only polls. |
| Scale button during a dose | Local tare and calibration are locked until cancellation or 1 s without polls. The [scale protocol](../dispenser_slave_scale_feedback/README.md) reports sensor faults and preserves the target hit across reads. |
| Late or incomplete commands | A pending trigger or rinse expires at 1 s. An incomplete USB line expires at 2 s and is discarded through its delimiter. A saturated Mega receive ring or 50 ms RS-485 transmit stall latches LinkFault. |
| Repeated Modbus start | The Mega requires the next ID from 0x010B. USB starts also advance it. Check 0x010C on every completion poll. IDs wrap from 65535 to 1. Discard old queued requests on restart and never replay a saved command. |
| Motor and leak inputs | The motor fault needs 1 s of continuous assertion. Each leak sensor needs 3 s independently. A running output may continue during this time. New starts, restarts and clear require 500 ms of healthy inputs. See [fault debounce](README.md#fault-debounce). |
| Abort or fault | The Mega stops its outputs and blocks new runs until `clear` succeeds or the board resets. |
| Reset during or after a run | The Mega clears old faults, starts idle and never resumes a run. Active inputs block manual HIGH while their debounce timers run. With healthy inputs manual speed goes HIGH at 0.5 s and returns to LOW at 20 s unless a run or stop intervenes. |

### After a stop or lost reply

- Inspect the actual delivery and resolve the fault. A missing reply leaves
  delivery uncertain. A motor can still be running. Use the independent
  stop when needed. Never issue a second dose to find out what happened.
- Check `status`. After a stop in the current session, wait for 500 ms
  of healthy inputs before `clear` or `d.clear`. Every Mega restart clears
  prior faults, including `Aborted`. A new boot may therefore report idle
  after a partial delivery. Check the actual amount before any new request.
  The reference master's unknown-outcome flag is local to its session.
- The Mega rotates the next transaction ID through 512 EEPROM slots.
  It verifies one record before a start and makes no additional write
  on completion or abort. At boot it uses the latest valid ID, including
  from an older pending record. It ignores invalid records and defaults to
  ID 1 if none are valid. An unverified write during a new start blocks it
  with `Interrupted` (status 9, error 13). `clear` retries the write.
  Investigate repeated write failures. EEPROM has finite write endurance.
- The Mega and scales feed their watchdogs only when the foreground loop
  and millisecond clock advance. The settings are 500 ms on the Mega and
  512 watchdog clock cycles on the Nano Every. See the [AVR watchdog API](https://avrdudes.github.io/avr-libc/avr-libc-user-manual/group__avr__watchdog.html)
  and [Microchip initialization notes](https://onlinedocs.microchip.com/oxy/GUID-A033CDA8-8724-46BD-B29F-D830FF21A623-en-US-12/GUID-08A8296A-2723-4625-AC23-DA4BB6B4F57F.html).
  Watchdog, power and button resets follow the same startup sequence.

## Continuous operation checks

The boards keep no growing event log. The Mega queues up to 16
[live events](USB_TESTING.md#live-events) for Serial Monitor. If transmission
falls behind, the oldest events give way to newer ones and a warning appears.
No event writes to EEPROM. The Mega uses fixed buffers and
the Nano disables routine diagnostic prints by default. If a computer
captures serial output, configure retention on that computer. The transaction
record has fixed capacity and overwrites old slots.

Run `make test` for simulated controller, scale, serial and recovery
checks, then `make stress` for 1,000,000 doses and 9,000,000 event snapshots over 115.74 simulated days,
two millisecond counter wraps and 4,401 rollover positions. The stress
test uses simulated scale data and storage. Separate tests exercise the
actual firmware loops with simulated GPIO and I²C, and the EEPROM journal
through 66,000 transactions including interrupted writes.

**Hardware verification remains open.** Check D23 polarity and relay
supply, motor enable levels during reset, the independent stop, watchdog
and brownout behavior, actual sensor intervals and shutdown latency under
traffic. Verify calibration drift, temperatures, output timing and delivery
during an attended soak. The [parallel buttons](README.md#manual-buttons-and-the-startup-relay)
can run a motor even when the Mega has turned every output off. Each boot
with healthy inputs and no run or stop commands selects HIGH from 0.5 s to 20 s, then
LOW. Either speed can run a motor held on by a button.
