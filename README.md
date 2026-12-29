# Arduino Milk/Syrup Dispenser System

## PC dispenser and steam wand tests

Run `python3 tools/dispenser_panel.py` to open the [Tkinter panel](tools/DISPENSER_PANEL.md).
Pause automatic orders before enabling manual tests. The **Steam wand** tab
shows checked temperature and provides Initialize, Froth, Clean, Clear wand,
Abort and WAND OFF. Abort drives the wand to standby. WAND OFF disables outputs.

## Nano Every CAN and Modbus master

Open [CAN_Modbus_Gateway](CAN_Modbus_Gateway/README.md) for the current master board.
Start with the [CAN master user guide](CAN_Modbus_Gateway/CAN_MASTER_GUIDE.md).
The [CAN frame reference](CAN_Modbus_Gateway/CAN_API.md) covers every operation.
The Nano accepts Serial Monitor commands and standard CAN frames, using one RS-485 bus
at 19200 8N1 for the Mega (slave 1) and steam wand (slave 2). On the installed
board the master sends on **D0** to MAX485 DI and receives on **D1** from RO.
D4 controls direction. D2 is the MCP2515 interrupt. For standard UART wiring
set `RS485_TX_ON_D0=0` in the [gateway config](CAN_Modbus_Gateway/config.h).
Try `stats`, `status` and `c.status` at 115200 baud.
The [v2.7 steam wand](steam_wand_modbusRTU_slave/README.md) starts OFF and returns
to OFF after 90 seconds of standby inactivity. Status polling does not extend
the idle timer; timeout/abort faults remain latched after automatic OFF.
It limits frothing to 90 seconds, honors shorter requests and commands standby on timeout while
retaining fault 5. These checks run locally even if the bus goes silent.
CAN wand status page 2 distinguishes a real zero from an invalid or open thermocouple.
The old USB-only master uses D2 for direction and belongs on the old board only.
The new Mega firmware adds the remote buzzer test, scale details and fractional
dispense timeouts. Existing whole-second commands still work with earlier v3 builds.

## Motor Board Controller 2 — restored 22-motor hardware

The current Mega 2560 sketch is [motor_board_controller_2.ino](motor_board_controller_2/motor_board_controller_2.ino).
Keep its companion files in the same folder. At startup it prints the command guide
and boot status over USB at 115200 baud. Serial Monitor prints
[live events](motor_board_controller_2/USB_TESTING.md#live-events) automatically,
including motor starts, speed changes, completion and faults. Active doses
show the motor, elapsed seconds and the latest available weight in grams.
Use `@status` for the detailed USB v2 reply. Send `beep` for a single short
buzzer test while idle. See [Mega buzzer codes](motor_board_controller_2/README.md#mega-buzzer-codes),
the [USB guide](motor_board_controller_2/USB_TESTING.md)
and the [standalone Arduino IDE export](standalone/README.md).

**Upgrade the boards together.** Mega firmware `0x0300` requires the new
[scale firmware](dispenser_slave_scale_feedback/README.md) on both Nano Every
boards for dispensing. The [Nano Every master](CAN_Modbus_Gateway/README.md)
also changed. Older Modbus masters sending start sequence zero are rejected.
See the [upgrade and recovery checklist](motor_board_controller_2/RELIABILITY.md).
USB command syntax and the 500 g calibration procedure remain unchanged.

**Dispense timeout.** If a healthy dose is still short when its timer expires,
the Mega gives it [one automatic LOW extension](motor_board_controller_2/README.md#dispense-timeout)
of up to 3 seconds. The scale keeps its tare. The master only polls the same
operation. An unresolved timeout stops the pump and latches error 5.

**RESET starts a new session.** The Mega discards the previous run and all
past faults, including an abort, on every reset or power restart. With healthy
inputs it starts idle, selects HIGH speed for manual buttons at 0.5 s and
returns to LOW at 20 s. Status polls leave this timing alone. A run takes
over speed selection. A new fault, `abort` or `clear` ends the manual window.
The Mega leaves all motor and rinser enables off at startup. A held button
can run a motor independently of the Mega, even during an abort.
See [manual operation](motor_board_controller_2/README.md#manual-buttons-and-the-startup-relay).

Channels **1–15** drive Sauce1–15, **16–22** drive Milk1–7, and **23** drives the rinser.
For a dispense, place the cup on the **Milk scale** for Sauce1–3 or Milk1–7, and on the **Sauce scale** for Sauce4–15.
See the [Mega pin and Modbus ID table](motor_board_controller_2/hardware-map.csv). D47 stays unused.
Read the [audit and remaining hardware limitations](motor_board_controller_2/AUDIT.md) before use.
The source now **enables motor commands at the user's request**, while retaining fault shutdowns, timeouts, and the one-motor interlock. Hardware qualification remains pending.
The [December Mega serial observations](motor_board_controller_2/BOARD-REFERENCE-20261214.md)
show a different console from this build and the [November upload](motor_board_controller_2/UPLOAD-20261105.md).
Run `make test` for host regression tests and `make compile` for the Mega build; see the [build instructions](motor_board_controller_2/README.md#build-and-tests) for tool setup.

The current scale firmware is incompatible with the legacy three-byte controller.
The [original four sketches](https://github.com/esgange/Arduino_Milk_Syrup_Dispenser/tree/9d6420103e18c97ad0af7508a2139b955e76a568) remain available in Git history.
The following instructions apply only to the legacy system.

## Legacy system

Multi-board setup for portioned dispensing with weigh-scale feedback, a steam wand cleaning module, and an optional Modbus master CLI.

## Components
- Dispenser controller (Mega 2560, Modbus RTU slave ID 1)
- Steam wand cleaner (Nano Every, Modbus RTU slave ID 2)
- Scale module (Nano Every + HX711, I2C address 0x2A or 0x2B)
- Reference Modbus master / USB CLI (Nano Every, drives both slaves on one RS-485 bus)

## Bus and Protocol
- RS-485, 19200 8N1, Modbus RTU function 0x17 (Read/Write Multiple Registers)
- Shared register model: command block at 0x0000, result block at 0x0100
- Motor IDs: Milk 11–18, Sauce 21–35
- Turnaround guards: both master and slaves hold DE low whenever idle and keep a character-time settle after replies to avoid header corruption.

## Quick Start
1) Flash boards: dispenser → cleaner → scale(s) → master (optional).  
2) Power scale modules first so they auto-tare.  
3) Calibrate each scale: long-press (~3 s) to enter CAL, place known weight (default 500 g), short-press to store.  
4) Wire RS-485 with termination/bias; set slave IDs as above; master/slaves default to 19200 8N1.  
5) From the master USB CLI (`115200`): run `d.status` and `c.status` to verify Modbus replies.  
6) Dry tests: `d.trigger Sauce2 1` and `c.init 5`.  
7) Wet test example: `d.dispense Milk1 120 50 20 45`.

## Fault Model
- Dispenser: motor, leak, scale, timeout, aborted (latched until `CLEAR`)
- Cleaner: timeout, aborted, off status (off is not a fault)
- ABORT is always available and latches `ABORTED_FAULT`

## Command Cheat Sheet (master CLI)
- Dispenser: `d.status`, `d.clear`, `d.abort`, `d.rinse <s>`, `d.trigger <motor|name> <s> [s|speed]`, `d.dispense <motor|name> <target_g> <slowPct0-100> <softCutPct0-100> <timeout_s>`
- Cleaner: `c.status`, `c.clear`, `c.abort`, `c.off`, `c.init <s>`, `c.froth <targetC> <timeout_s>`, `c.clean <tValve_s> <tSteam_s> <tStandby_s>`

## User Guide (reliability tips)
- Keep only one master on the RS-485 bus; slaves release DE/RE to RX whenever idle.
- If you see “bad header” or timeouts, verify termination/bias and ensure both sides have a full char-time settle after replies; current firmware does this by default.
- During long triggers or dispenses, Modbus should stay responsive (STATUS/ABORT). If a fault latches, use `clear` to resume.

## Directory Guide
- `dispenser_I2C_master_modbusRTU_slave/` — Dispenser firmware (ID 1). See its README for wiring and API details.
- `steam_wand_modbusRTU_slave/` — Steam wand cleaner firmware (ID 2).
- `dispenser_slave_scale_feedback/` — Scale module firmware and I2C protocol.
- `rtu_master_tcp_slave_translator/` — Reference Modbus master + USB CLI.
- `EasyEDA PCB/` — Hardware design assets.

Detailed behavior, pinouts, and register layouts are documented in each subfolder README.
