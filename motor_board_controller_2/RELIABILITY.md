# Mega 0x0300 upgrade and recovery

**Install matching firmware on the Mega and both scales before dispensing.**
The USB commands and 500 g calibration procedure are unchanged. Each
`dispense` uses the requested target and its own `timeout_s` (1–600 whole
seconds). This includes tare, the speed change and final settling. There
is no additional cup capacity setting or per-recipe timeout.

## Prepare the boards

1. Keep motor power isolated, release manual buttons and stop automatic
   command sources. Save any existing firmware and EEPROM data you need
   before programming. This build uses the Mega's entire 4 KiB EEPROM
   for recovery. Each Nano stores its calibration in its own EEPROM.
2. Run `python3 tools/export_firmware.py --scales` from the repository
   root. Use Arduino megaAVR Boards 1.8.8 for each Nano Every. Keep each
   sketch with its generated header. The two addresses must differ.

   | Board | Arduino IDE folder | Channels |
   | --- | --- | --- |
   | Sauce | `build/arduino/Scale_Sauce_0x2B/` | 1–15 |
   | Milk | `build/arduino/Scale_Milk_0x2A/` | 16–22 |
   | Mega 2560 | `motor_board_controller_2/` or [single-file export](../standalone/README.md) | All outputs including rinser 23 |
   | Optional Modbus master | `rtu_master_tcp_slave_translator/` | Dispenser slave 1 and cleaner slave 2 |

3. Check each scale unloaded, then with the 500 g block, including after
   power cycling. Verify that it loaded the correct signed calibration.
   A missing or invalid record falls back to 420 counts/g. Recalibrate if
   necessary. Check the actual HX711 sample rate. The [PCB design](SCALE-COMPATIBILITY-20261214.md#timing-and-verification)
   calls for 80 conversions/s. A six-sample window takes about 75 ms
   at that rate. At 10 conversions/s it takes 600 ms and dispensing will
   fault under the 250 ms freshness check.
4. Use Arduino AVR Boards 1.8.6 for the Mega. Follow the [USB checks](USB_TESTING.md).
   The previous three-byte scale replies fail validation. A timed trigger
   or rinse does not test the scale connection. Check both addresses with
   motor power isolated before a supervised powered test.
5. For Modbus, update the [reference master](../rtu_master_tcp_slave_translator/README.md)
   or implement the [13-register handshake](README.md#modbus-rtu). The
   master's boot status probe ends the manual HIGH window. Use one command
   source at a time.

## How the firmware handles faults

| Condition | Response |
| --- | --- |
| Tare pending | Outputs stay off. After 3 s the Mega needs three different near-zero samples from the current dose. An unfinished tare faults at 5 s or at the command timeout if earlier. |
| Lost or invalid feedback | A bad frame, wrong dose ID, unhealthy sensor, out-of-range measurement or frozen counter causes ScaleFault. A new measurement is required for both the initial start and LOW restart. A stable weight is valid when the sample counter advances. |
| HIGH to LOW | The motor stays off for 500 ms before switching the relay, then at least 50 ms for the relay to settle. Reaching cutoff during the rest prevents restart. |
| Scale button during a dose | Local tare and calibration are locked until cancellation or 1 s without polls. The [scale protocol](../dispenser_slave_scale_feedback/README.md) reports sensor faults and preserves the target hit across reads. |
| Late or incomplete commands | A pending trigger or rinse expires at 1 s. An incomplete USB line expires at 2 s and is discarded through its delimiter. A saturated Mega receive ring or 50 ms RS-485 transmit stall latches LinkFault. |
| Repeated Modbus start | The Mega requires the next ID from 0x010B. USB starts also advance it. Check 0x010C on every completion poll. IDs wrap from 65535 to 1. Discard old queued requests on restart and never replay a saved command. |
| Abort, fault or interrupted operation | Mega load outputs go off. A pending recovery record suppresses startup HIGH and blocks starts after reboot. The controller never resumes a dose on its own. |

### After a stop or lost reply

- Inspect the actual delivery and resolve the fault. A missing reply leaves
  delivery uncertain. A motor can still be running. Use the independent
  stop when needed. Never issue a second dose to find out what happened.
- Check `status`. A reset during a dose or with an uncleared fault normally
  reports `Interrupted` (status 9, error 13). A present physical fault
  can take priority. After the inputs have been healthy for 500 ms and the
  operation is stopped, explicitly send `clear` or `d.clear` and confirm
  idle. Start another dose only as a new request. The reference master's
  unknown-outcome flag is local to the current session.
- The Mega rotates through 512 EEPROM slots. It verifies a pending record
  with the next ID before starting and marks it clean after completion or
  explicit clear. A failed write blocks starts. An invalid record can cause
  another interruption warning at reboot. Investigate repeated warnings
  before returning to service. EEPROM has finite write endurance.
- The Mega and scales feed their watchdogs only when the foreground loop
  and millisecond clock advance. The settings are 500 ms on the Mega and
  512 watchdog clock cycles on the Nano Every. See the [AVR watchdog API](https://avrdudes.github.io/avr-libc/avr-libc-user-manual/group__avr__watchdog.html)
  and [Microchip initialization notes](https://onlinedocs.microchip.com/oxy/GUID-A033CDA8-8724-46BD-B29F-D830FF21A623-en-US-12/GUID-08A8296A-2723-4625-AC23-DA4BB6B4F57F.html).
  Startup reports the available reset flags. The [Mega bootloader](https://github.com/arduino/ArduinoCore-avr/blob/1.8.6/bootloaders/stk500v2/stk500boot.c#L564-L575)
  can clear MCUSR. A zero value cannot confirm a clean shutdown.

## Continuous operation checks

The boards keep no growing event log. The Mega uses fixed buffers and
the Nano disables routine diagnostic prints by default. If a computer
captures serial output, configure retention on that computer. The recovery
record has fixed capacity and overwrites old slots.

Run `make test` for simulated controller, scale, serial and recovery
checks, then `make stress` for 1,000,000 doses over 115.74 simulated days,
two millisecond counter wraps and 4,401 rollover positions. The stress
test uses simulated scale data and storage. Separate tests exercise the
actual firmware loops with simulated GPIO and I²C, and the EEPROM journal
through 66,000 transactions including interrupted writes.

**Hardware verification remains open.** Check D23 polarity and relay
supply, motor enable levels during reset, the independent stop, watchdog
and brownout behavior, actual sensor intervals and shutdown latency under
traffic. Verify calibration drift, temperatures, output timing and delivery
during an attended soak. The [parallel buttons](README.md#manual-buttons-and-the-startup-relay)
can run a motor even when the Mega has turned every output off. A clean boot
with healthy inputs and no commands selects HIGH from 0.5 s to 20 s, then
LOW. Either speed can run a motor held on by a button.
