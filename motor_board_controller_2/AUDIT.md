# Motor Board Controller 2 — audit and implementation record

> **Historical findings.** See the [Mega 0x0300 upgrade and recovery notes](RELIABILITY.md)
> for implemented fixes, compatibility changes and remaining hardware checks.

See the [continuous operation audit](CONTINUOUS-OPERATION-AUDIT-20261214.md)
for the December rollover, overflow, communications and fault recovery tests
on the Mega and Nano Every.

## Manual speed and log volume

Firmware `0x0203` (14 December 2026) adds the [D23 startup window](README.md#manual-buttons-and-the-startup-relay)
and returns to LOW after commanded runs. The manual buttons and Mega can
each operate the driver independently. No software stop can override a held
button. The Mega still starts with every motor and rinser output LOW.

A 60 s simulated RTU stream previously let an accepted rinse hold the rail
HIGH without starting, then start when traffic stopped. A pending trigger or
rinse now expires at 1 s with Timeout. In the repeat test both D23 and D49
were LOW at 60 s and stayed LOW when traffic stopped. This deadline covers
accepted requests. Partial USB lines, duplicate transactions and stale scale
feedback remain separate issues in the continuous operation audit.

The scale omits routine status and per-dose serial prints by default.
The 19 controller groups include 10,000 back-to-back USB help/status pairs,
startup rollover, idle faults and command handoff. All 28 Python USB tests
passed. Temporary host simulations also checked the Mega loop with a blocked
USB transmitter, one million doses and one million scale filter windows.
The modular and standalone Mega builds each used 16,276 bytes flash and
2,878 bytes static RAM. The Nano Every build used 12,524 and 742 bytes
respectively. No board was flashed or motor powered for this revision.

## Original audit

Date: 2026-11-05. Upstream: [esgange/Arduino_Milk_Syrup_Dispenser](https://github.com/esgange/Arduino_Milk_Syrup_Dispenser), base commit `9d64201` (`major update`). Local branch: `motor-board-controller-2`.

Scope: controller firmware and the interfaces needed to adapt it to the restored hardware. Original controller, reference master, scale, steam-wand sketches, and upstream PCB assets remain unchanged. This is not a complete audit of every peripheral firmware or an electrical certification.

The channel assignments and relay timing below describe the November 2026 audit.
Since `0x0201`, channels 1–15 are Sauce, 16–22 are Milk and 23 is the rinser.
Firmware `0x0202` reports the latched fault in the abort reply and extends the
motor-off interval before a dispensing speed change to 500 ms. The initial
100 ms wait and 50 ms relay settling interval remain unchanged.
See the [current hardware map](hardware-map.csv) for the updated names and IDs.

## Hardware evidence

The user's chosen rollback is `Dispenser Motor Controller.before-implementation-20261104.epro2`, SHA-256:

```text
0b43182693756edf7ba94def7794a1f8ae321330189b092d31c973bfa0eb6221
```

Local location: `~/Desktop/EasyEDA-Pro/implementation-20261104/`. Previously verified baseline netlist: `~/Desktop/EasyEDA-Pro/backups/rollback-20261104/session-artifacts/implementation-20261104/c0-sch.json`, `result.netlist`. U5's pin map was re-read during this implementation: MOTOR1–22 end at D45, D47 is unconnected, RINSER=D49, SPEED=D23, FAULTBUS=D51, VIN=LOW. CN2/CN3 pin 4 and RLY1 pin 4 are LOW. No live EasyEDA connection or board mutation was required for this firmware task.

User-confirmed assignment: Milk1–8 = physical channels 1–8; Sauce1–14 = channels 9–22. The precise driver/connector mapping is in `hardware-map.csv`. Do not use an older exported audit CSV that labels Motor2/3 as CN34/CN35; this baseline uses **CN4/CN6**.

## Findings in the original controller

Line references below refer to the unchanged `dispenser_I2C_master_modbusRTU_slave/dispenser_I2C_master_modbusRTU_slave.ino` at the base commit.

| Severity | Evidence | Consequence | Controller 2 change |
| --- | --- | --- | --- |
| High | `startDiagTrigger`, line 632; `startRinseSeconds`, line 578 | Local CLI repeated triggers can leave an earlier pin on; independent operation flags allow overlaps. Modbus's outer busy check does not protect local CLI paths. | One shared command/state machine for both transports; one active output; reject all overlapping starts. |
| High | `sampleLeaksIfDue`, line 305 | Leak detection only turns outputs off when state is DISPENSING, not when rinsing/triggering. | Unified fault shutdown and cancellation in every active/pending phase. |
| High | `readScaleOnce`, line 230; `handleDispensing`, line 467, especially 499–504 | Scale failure can set IDLE/outputs-off, but the caller continues into a due pending motor start. | Every scale failure exits the operation immediately; tests inject failure at the start boundary. |
| High | `handleDispensing`, line 471 | Timeout starts/restarts the motor for another three seconds instead of stopping at the limit. | Strict stop and latched timeout; no retry or top-up. |
| High | `setSpeedLow` in dispensing, line 541; rinse/trigger startup | Relay can change rails with a motor already energized; startup has no relay settling. | OFF → 100 ms dead time → relay → 50 ms settling → ON. Timing must be bench-qualified. |
| High | Modbus parser, lines 1201–1233 | Truncated byte-count arithmetic allows an excessive write quantity; writes can read outside the frame. Command execution precedes response-count validation. Address wrap/partial writes can reuse stale command registers. | Exact packet/opcode length, bounded counts/addresses/output capacity, complete command decoded into a fresh object before execution. |
| Medium | `clearSystem`, line 717 | Clears fault state and debounce history without requiring the input to recover. | Explicit clear only after 500 ms continuously healthy inputs; clear rejected while busy. |
| Medium | Sauce array, line 79 | Sauce15 drives unconnected D47 on this restored board. | Exactly 8 Milk + 14 Sauce; reject ID35, Sauce15, and pin47. |
| Medium | CLI parsing around lines 817–935 | Permissive numeric conversions and capped strings permit malformed/truncated commands. | Bounded line receiver; discard entire invalid/overlong line; strict fixed-point numeric parser. |
| Medium | Modbus receive, line 1166 | Overlong frames discard excess bytes but retain a prefix that can be processed as a complete frame. | Overflow discards the whole frame until the next idle gap. |
| Medium | I2C setup/reads and tare scheduling around lines 371–435 | No Wire timeout; 0.5 s start delay can be shorter than asynchronous scale tare/filtering. | Timed I2C waits, conservative tare wait/zero checks, fail-closed scale reads and polling-starvation deadline. Legacy freshness limitation remains. |
| Medium | Blocking serial flush/print paths | Communication can defer fault/deadline servicing. | Bounded parser work, queued USB output, UART TX-complete servicing while checking faults/deadlines. Physical timing still needs measurement. |
| Low | Soft-cut math, lines 411–416, versus original README | Documented maximum early offset does not match implemented curve; soft-cut can wait until timeout and then restart. | Document actual rounded 0–0.3 g legacy curve; terminal cutoff after settling, never restart. |

## Remaining limitations outside this firmware change

- **Restored power hardware:** 5 V relay coil on adjustable LOW; original barrel input not qualified for this 24 V motor application; LM2596 motor-plus-electronics budget and Mega VIN/5 V thermal budget unqualified. The user explicitly declined another buck modification; none was made. The source's actuation lock was subsequently removed at the user's explicit request for testing; these electrical limitations remain unresolved.
- **Fault network:** driver fault outputs reach FAULTBUS through LED circuitry. Logic LOW margins are not established by a netlist or a debounce timer. Check under real faults.
- **External buttons:** connections into driver-enable circuitry can bypass software ownership. A software one-motor invariant is not a hardware interlock.
- **Scale freshness.** The [December scale compatibility audit](SCALE-COMPATIBILITY-20261214.md) reproduced a motor start and a LOW restart using cached readings. The three-byte hit and weight reply cannot prove a fresh tare or measurement.
- **Replay:** the reference master uses sequence zero. Sequence echo is preserved, not a transaction cache; a resent request after completion can cause a new dispense. Query/reconcile before retrying; exactly-once operation would require a coordinated protocol change.
- **No independent protection:** current sensing, thermal qualification, reset-time enable pull-downs, emergency stop, and watchdog recovery are not implemented by this change. No electrical bench measurement or motor-powered test was performed. A subsequent user-authorized locked-firmware upload and USB communication check is recorded in [UPLOAD-20261105.md](UPLOAD-20261105.md).

## Verification

- `make test`: host regression suite using production core/parser with AddressSanitizer + UndefinedBehaviorSanitizer; 10 groups, including 50,000 random/CRC-repaired frames and 10,000 structurally malformed start frames, plus targeted state/IO/CLI cases.
- `make compile`: Arduino Mega 2560, AVR core 1.8.6, Arduino CLI 1.5.1; compiler warnings enabled. Initial build reports only the core's four unused `std::nothrow_t tag` warnings, not sketch warnings.
- Initial locked build: 14,946 bytes flash, 1,967 bytes static RAM (6,225 bytes remain for stack/runtime). Requested motor-enabled build: 14,948 flash bytes, same static RAM.
- All 23 `hardware-map.csv` entries were checked against the baseline netlist: U5 pin/net → series resistor → driver EN/IN, and driver OUT/VOUT → connector pin 1 with pin 2=GND. D47 is unconnected. This check is repeatable with `tests/verify_hardware.py`.
- CLI release tarball SHA-256 was checked against the official GitHub release asset digest: `28a8e119c498a25607821c36cb2dc49e8463941b261a0d99091baa7bc692dd2b`.
- Tests cover enabled operation and the optional disabled configuration, including the actual default-constructor enable flag. The source is now **enabled** at the user's request. A passing software suite does not discharge the electrical and scale-protocol limitations above.
- Initial audit involved no upload; the subsequent locked-build upload is recorded separately. No GitHub push or PCB/buck changes. Next step is the README's supervised commissioning checklist, not unattended dispensing.

## USB workflow update — 2026-11-05

Concrete issues found in the local Controller 2 USB implementation:

- `handleUsb()` replaced `usbOutput` even when its previous reply was only partly transmitted. An arriving command could truncate/overwrite an acknowledgement.
- Startup and command responses had identical unlabelled numeric fields; a host could mistake startup output for acceptance of its command.
- No completion event or PC client existed. The distinction between acceptance and terminal state, and the meaning of retained weight, needed an explicit operator workflow.

The focused update moves USB receive/reply handling into host-testable `UsbConsole`.
It retains the old numeric fields and adds USB-only reply/command/acknowledgement
labels and error/phase names. The current outgoing reply and one pending result
are bounded separately. Commands execute upon complete receipt; a conflicting
start captures Busy immediately, and abort never waits for the outgoing reply.
This remains a non-pipelined console, not a motor-command queue. Status polling
provides completion/fault reporting without unsolicited lines competing with replies.

The Python console uses a single command/response loop, startup draining and an
invalid-line synchronization exchange, bounded I/O and completion waits, no automatic
clear/reconnect/start, and no retry after uncertain acceptance. Ctrl-C waits for the
current reply before requesting abort; if communication fails, abort is unconfirmed.
Boot banners and channel/elapsed checks catch some resets/interference, but USB has
no unique operation identity or exactly-once guarantee. Use one controller during
USB tests. See [USB_TESTING.md](USB_TESTING.md) for the operator procedure and limits.

`Controller.h/.cpp`, `Protocol.h/.cpp`, `BoardConfig.h`, the hardware map, and all
original sketches/PCB files are unchanged by this update. In particular, motor
permission stays enabled and all Modbus opcodes, units, errors, register meanings,
sequence-echo behavior, and the shared control state machine remain intact.

Verification: `make test` passes 13 C++ groups (ASan/UBSan, including the existing
60,000 malformed/random Modbus frames) and 26 Python simulated-serial tests.
`make compile` passes for `arduino:avr:mega:cpu=atmega2560`, AVR core 1.8.6:
15,566 bytes flash and 2,703 bytes static RAM (5,489 bytes remaining). No physical
serial port was opened, no firmware was uploaded, no powered test was performed,
and nothing was pushed. Existing hardware and scale-freshness limitations remain.

Subsequent user-requested startup help: boot now queues the same command guide as
`help`, followed by its labelled boot status. The standalone `.ino` export was
updated too. USB-only text output uses the existing bounded transmitter; no
actuation or Modbus behavior changes. All 13 C++ groups and 26 Python tests pass;
both modular and standalone Mega builds pass at 15,680 bytes flash and 2,817 bytes
static RAM. The startup-help revision has not been uploaded by the assistant.
