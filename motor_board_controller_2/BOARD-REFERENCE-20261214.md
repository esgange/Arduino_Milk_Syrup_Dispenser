# Mega serial reference · 14 December 2026

The operator reported that the Mega was connected by USB with external motor
power disconnected. These notes preserve the operator's Serial Monitor
transcript. The installed build is unidentified.
The [November upload record](UPLOAD-20261105.md) describes an earlier build.

## Serial Monitor transcript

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
```

The firmware reported idle, no flagged fault and all 22 listed motors OFF.
The status line has two spaces between `(code=0)` and `faultFlag`. Help
advertises `rinse`, but the list gives no rinser channel, pin or state.
The transcript does not establish electrical output levels or scale health.

## Comparison for future firmware work

| Feature | Installed firmware, as shown | Controller 2 at `7345b6f` (version `0x0201`) |
| --- | --- | --- |
| Startup | Mega One-Shot banner and automatic command guide | Automatic command guide followed by a structured boot reply |
| Status | Human-readable state, code and fault flag | Structured USB reply with status, error, phase, channel and scale |
| List | One row per motor with number, ingredient name, pin and state | Pins grouped by ingredient, rinser pin and structured USB reply |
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
matches the banner, core command list and idle status format. It waits
for `help`, lacks the final two help lines and lists 8 milk names before
15 sauce names without the `MOTOR` numbers. Neither tracked sketch matches
the full transcript.

For future work, distinguish a physical channel (`motorN`), a short milk name
(`mN`) and a bare Mega pin number. Preserve the structured replies used by
the [USB client](../tools/dispenser_usb.py) when considering a human-readable
status display.

Exact serial line endings, active and faulted replies, Modbus IDs and
scale routing remain unverified on the installed build. No firmware image
was read or written, and no actuator commands were issued for these notes.
