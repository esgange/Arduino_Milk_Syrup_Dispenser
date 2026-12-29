# Steam Wand Cleaner (Modbus RTU Slave ID 2)

Nano Every v2.7 firmware for steam-wand cleaning cycles with thermocouple feedback. Non-blocking INIT/FROTH/CLEAN so ABORT can preempt at any time.

## Bus and Protocol
- RS-485 on Serial1, 19200 8N1
- `RE`: A1, `DE`: A2
- Slave ID: 2
- Function: 0x17 (Read/Write Multiple Registers)
- Command block at 0x0000, result block at 0x0100

### Opcodes
- `STATUS(1)`, `CLEAR(2)`, `ABORT(3)`, `OFF(4)`
- `INIT(10)`: arg `seconds_x10`
- `FROTH(11)`: args `targetC_x10`, `timeout_s_x10`
- `CLEAN(12)`: args `tValve_x10`, `tSteam_x10`, `tStandby_x10`

### Result block fields
- `0100`: `resultCode` (`0=OK`, `1=FAIL`)
- `0101`: `errorCode` (`NONE, BUSY, TIMEOUT, BAD_ARGS, INVALID_CMD, ABORTED`)
- `0102`: `systemStatus` (`IDLE, ACTIVE, TIMEOUT_FAULT, ABORTED_FAULT, OFF`)
- `0103`: `seq` echo
- `0104`: `tempC_x10` (0 if invalid)
- `0105`: `elapsed_s_x10` (when set by operations)
- `0106`: thermocouple flags (v2.5 and later)

### Reading temperature over Modbus

Use slave 2, function `0x17`. Write two registers at `0x0000` containing
`[1, sequence]` for STATUS and read **seven** registers from `0x0100` in the
same exchange. Verify result, error and echoed sequence. Check the system
state independently. Read the flags before interpreting register `0x0104`.

| Flags | Meaning | What to display |
| --- | --- | --- |
| `0x0003` | Valid sample | `0x0104` divided by 10 in °C, including zero |
| `0x0002` | No valid sample yet or thermocouple open | Invalid/open |
| `0x0000` | Legacy firmware without validity | Unknown |

Bit 1 indicates support and bit 0 indicates a valid reading. Treat any
unrecognized combination as unavailable. The wand checks the MAX6675
approximately every 220 ms. The two registers describe the same cached
sample. A six-register client can still read the original fields but
cannot detect an invalid zero. See [CAN page 2](../CAN_Modbus_Gateway/CAN_API.md#wand-temperature)
for the corresponding gateway request. This telemetry does not interlock
FROTH. With no valid measurement, an active froth cycle can run until timeout.

## Hardware Map
- Solenoid: 2
- Motor driver (L298): `M1_IN1=3`, `M1_IN2=4`, `M2_IN1=5`, `M2_IN2=6`, `ENA=7`, `ENB=8`
- Thermocouple (bit-banged MAX6675): `SO=12`, `CS=10`, `SCK=13`
- RS-485: `RE=A1`, `DE=A2`

## Behavior

At power-up or reset the controller starts **OFF (7)**, with the solenoid off
and motor control pins released to their pull-downs. INIT, FROTH and CLEAN can
start directly from OFF; no separate enable command is needed.

After an operation finishes, times out or is aborted, the controller first
commands the existing standby posture. After **90 seconds in standby without
another operation**, it automatically releases the motor control pins and
logs `[event] AUTO_OFF idle_s=90` once. A successful cycle then reports OFF (7).
After timeout or abort, the fault remains latched while the mode becomes OFF;
the stored elapsed time is preserved. STATUS still reports that fault until
an explicit CLEAR, ABORT or technician OFF changes it as before.

USB/Modbus status polling, HELP, invalid requests and rejected requests do not
restart the idle timer. An accepted operation runs with its existing duration
and starts a fresh 90-second standby period when it ends. The idle timer does
not interrupt an active INIT, FROTH or CLEAN, and handles `millis()` rollover.
Manual override buttons are not sensed by this timer.

The Nano starts its timer when it accepts FROTH over USB or Modbus.
It honors shorter requests in 0.1 s steps and caps longer ones at 90 s.
For example, a 20.5 s request stays at 20.5 s and a 180 s request runs for
at most 90 s. A zero timeout is invalid. Bus silence does not restart the timer
or trigger an immediate abort. The Nano continues checking time and temperature
while powered and running. INIT and the three CLEAN phases keep their existing timing.

| Event | Actuator command | System status |
| --- | --- | --- |
| Power-up or reset | Solenoid off, motor control pins high impedance | OFF (7) |
| INIT or CLEAN finishes, or FROTH reaches its target | Powered standby | IDLE (0) |
| FROTH times out, including with an open probe | Powered standby | TIMEOUT_FAULT (5) |
| ABORT | Powered standby | ABORTED_FAULT (6) |
| Standby idle for 90 seconds | Solenoid off, motor control pins high impedance | OFF (7), or existing latched fault |
| Technician OFF | Solenoid off, motor outputs high impedance | OFF (7) |
| CLEAR after inspection | Solenoid off, motor drive disabled | IDLE (0) |

Powered standby turns the solenoid off, drives Motor 2 forward and Motor 1
in reverse. The actuator end switches stop travel locally. The Nano has no
valve position feedback. Verify that steam has stopped before clearing a fault.

On the saved carrier PCB, the L298P enable inputs are wired directly to 5 V;
Nano D7/D8 are unconnected on the carrier. OFF releases D3–D6 to the carrier's
pull-downs and turns the solenoid off. It does **not** disconnect L298P power
or prevent the independent manual buttons from driving the motors.

TIMEOUT rejects new cycles and stays latched on status reads. Read the system
state even when STATUS returns command error zero. An explicit ABORT or OFF
replaces the previous state. OFF cancels the running timer so its old deadline
cannot take control away from the technician.

## Local Serial CLI (115200)
- `help`
- `status`, `clear`, `abort`, `off`
- `init <seconds>`
- `froth <targetC> <timeout_s>` reports the effective timeout in seconds at FROTH_BEGIN.
- `clean <tValve> <tSteam> <tStandby>`
