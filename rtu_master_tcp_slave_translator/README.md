> **Legacy D2 direction board only.** For the new Nano Every master use
> [CAN_Modbus_Gateway](../CAN_Modbus_Gateway/README.md). It keeps the `d.*` and
> `c.*` controls, moves MAX485 direction to D4 and reserves D2 for CAN INT.

# Modbus Master + USB CLI (Reference)

Nano Every firmware that drives both slaves on one RS-485 bus and provides a USB CLI for testing/operation. Uses Modbus RTU function 0x17 with background polling. Dispenser starts require Mega firmware 0x0300.

## Bus
- RS-485 on Serial1, 19200 8N1
- MAX485 wiring: `RO->D0(RX1)`, `DI->D1(TX1)`, `RE+DE->D2` (HIGH=TX, LOW=RX)

## Targets
- Dispenser: slave ID 1 (see dispenser README)
- Cleaner: slave ID 2 (see steam wand README)

## Behavior
- The master requests status before each dispenser start. It uses register 0x010B as the sequence and checks the accepted ID at 0x010C on each poll. The updated Mega keeps manual startup HIGH active during status probes. A reset clears 0x010C, so an interrupted run cannot be confirmed from idle alone.
- A lost or inconsistent dispenser reply leaves the outcome unknown. The master blocks new dispenser starts in that session until a successful `d.clear`. Inspect delivery first. It never treats another active command as confirmation and never resends a start. The cleaner protocol remains unchanged.
- At the requested dispense timeout, the Mega can keep the same transaction ACTIVE for [one LOW extension](../motor_board_controller_2/README.md#dispense-timeout) of up to 3 seconds of pumping plus the speed transition. Keep polling the same ID. The Mega stops at cutoff or latches error 5 if time runs out. No master command or retry is needed.
- Submit one newline-terminated USB command at a time. An incomplete line expires after two seconds.
- `abort` requests can be issued while an op is pending.
- RS-485 timing: pre/post TX guards around DE/RE to avoid header corruption; RX is purged before each transaction.

## USB CLI (115200)
- Dispenser (`d.*`):  
  `d.status`, `d.clear`, `d.abort`, `d.rinse <seconds>`,  
  `d.trigger <motorId|name> <seconds> [s|speed]`,  
  `d.dispense <motorId|name> <target_g> <slowPct0-100> <viscousPct0-100> <timeout_s>`
- Cleaner (`c.*`):  
  `c.status`, `c.clear`, `c.abort`, `c.off`,  
  `c.init <seconds>`, `c.froth <targetC> <timeout_s>`,  
  `c.clean <tValve_s> <tSteam_s> <tStandby_s>`
- Motor tokens: `Milk1..Milk7` (`m1..m7`) map to IDs 11–17; `Sauce1..Sauce15` (`s1..s15`) map to IDs 21–35; numeric IDs accepted.

## Notes
- RESULT block from slaves is printed briefly on replies (`result=..., error=..., status=...`).
- A dispenser overload prints `OVERLOAD` for error 14 and status 10. The Mega stops the dose when the selected scale reports more than 999.0 g after tare.
- Pending operations print a single completion line: `[cmd] done.` or `[cmd] ended: <STATUS>`.
