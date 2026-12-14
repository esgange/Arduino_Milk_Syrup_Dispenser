# Scale compatibility with Mega Controller 2 · 14 December 2026

> **Historical findings.** See the [Mega 0x0300 upgrade and recovery notes](RELIABILITY.md)
> for implemented fixes, compatibility changes and remaining hardware checks.

**The I²C messages match. Automatic dispensing can start or resume using an
old weight.** I recommend fixing the feedback checks on both boards before
relying on automatic weight cutoff.

This audit covers [`75b702b`](https://github.com/esgange/Arduino_Milk_Syrup_Dispenser/tree/75b702bc9bd94f9c34a915115a1e1953d4b011ea),
Mega firmware `0x0202` and the [Nano Every scale sketch](https://github.com/esgange/Arduino_Milk_Syrup_Dispenser/blob/75b702bc9bd94f9c34a915115a1e1953d4b011ea/dispenser_slave_scale_feedback/dispenser_slave_scale_feedback.ino).
The [installed Mega](BOARD-REFERENCE-20261214.md)
has different motor names, and the installed scale addresses are unknown.

## What matches

| Mega output | Scale number | I²C address | Required scale build |
| --- | --- | --- | --- |
| 1–15, Sauce1–15 | 2 | `0x2B` | Committed default |
| 16–22, Milk1–7 | 1 | `0x2A` | Set `I2C_ADDR` to `0x2A` on the Milk unit |
| 23, rinser | None | — | No scale transaction |

Only `dispense` uses feedback. `trigger` and `rinse` run by time. Two scales on
the bus need distinct addresses. Two copies of the default build would both
answer Sauce requests and leave Milk without a responder.

The [Mega I²C routines](https://github.com/esgange/Arduino_Milk_Syrup_Dispenser/blob/75b702bc9bd94f9c34a915115a1e1953d4b011ea/motor_board_controller_2/motor_board_controller_2.ino#L35-L59) and
[scale callbacks](https://github.com/esgange/Arduino_Milk_Syrup_Dispenser/blob/75b702bc9bd94f9c34a915115a1e1953d4b011ea/dispenser_slave_scale_feedback/dispenser_slave_scale_feedback.ino#L584-L626)
agree on three bytes in each direction. For 120.0 g the Mega sends
`52 B0 04` in hex (`R` and 1200, low byte first). The scale returns
`01 B0 04` for a hit at exactly 120.0 g. That read clears the hit latch.
Both use tenths of a gram and a 999.0 g ceiling.

## Findings by priority

### High · A motor can start before tare finishes

The [20-sample tare](https://github.com/esgange/Arduino_Milk_Syrup_Dispenser/blob/75b702bc9bd94f9c34a915115a1e1953d4b011ea/dispenser_slave_scale_feedback/dispenser_slave_scale_feedback.ino#L215-L249)
can wait indefinitely for HX711 data. In
[calibration mode](https://github.com/esgange/Arduino_Milk_Syrup_Dispenser/blob/75b702bc9bd94f9c34a915115a1e1953d4b011ea/dispenser_slave_scale_feedback/dispenser_slave_scale_feedback.ino#L719-L765),
the scale queues an arm request without processing it. Both paths can keep
answering I²C with a cached zero. The [Mega](https://github.com/esgange/Arduino_Milk_Syrup_Dispenser/blob/75b702bc9bd94f9c34a915115a1e1953d4b011ea/motor_board_controller_2/Controller.cpp#L148-L165) accepted
three such replies at 3000, 3050 and 3100 ms and enabled the simulated motor
at 3250 ms. In both cases the scale had yet to arm the target.

Give each dispense a request ID. Require the scale to confirm that ID, completed
tare, a healthy sensor and fresh near-zero samples before starting. Bound the
HX711 wait and signal when calibration prevents a new dose.

### High · A motor can keep running or restart on stale feedback

The [250 ms deadline](https://github.com/esgange/Arduino_Milk_Syrup_Dispenser/blob/75b702bc9bd94f9c34a915115a1e1953d4b011ea/motor_board_controller_2/Controller.cpp#L108-L119) catches missing reads.
A [successful reply](https://github.com/esgange/Arduino_Milk_Syrup_Dispenser/blob/75b702bc9bd94f9c34a915115a1e1953d4b011ea/motor_board_controller_2/Controller.cpp#L154-L165) resets the timer even when
the sensor stops producing measurements. With no new conversions after tare,
the simulated motor ran until the configured 9 s timeout. With a cached 60 g
reading it restarted LOW after 550 ms.

Include a sample counter that advances on every completed filter window even
when weight is unchanged. Stop on stale data. Require a fresh reading below
cutoff after the motor stops before resuming LOW. Keep the overall timeout.

### High · The scale button can reset the weight during dispensing

The [button handler](https://github.com/esgange/Arduino_Milk_Syrup_Dispenser/blob/75b702bc9bd94f9c34a915115a1e1953d4b011ea/dispenser_slave_scale_feedback/dispenser_slave_scale_feedback.ino#L521-L578)
can tare or enter calibration during a dose. In simulation a short tare at
60 g reset the reading to zero and disarmed the target. The Mega still
expected 120 g and resumed LOW.

Block local tare and calibration during an active dose, or explicitly signal an
interrupted measurement and stop the Mega.

### Medium · Target state can cross doses

[Arming](https://github.com/esgange/Arduino_Milk_Syrup_Dispenser/blob/75b702bc9bd94f9c34a915115a1e1953d4b011ea/dispenser_slave_scale_feedback/dispenser_slave_scale_feedback.ino#L391-L423)
compares the previous filtered value before a fresh result exists. A previous
150 g reading tripped a new 120 g target immediately. The first read then
returned a hit at 0 g. The Mega ignores that hit during tare and still checks
weight independently. An [abort followed by clear](https://github.com/esgange/Arduino_Milk_Syrup_Dispenser/blob/75b702bc9bd94f9c34a915115a1e1953d4b011ea/motor_board_controller_2/Controller.cpp#L52-L75)
left the motor off but the unfinished scale target armed.

Clear the old hit and invalidate cached weight on a new request. Arm only on a
fresh post-tare sample. Cancel the scale target on abort, fault or completion
after stopping the motor locally. Never delay motor shutdown for I²C.

### Conditional · A negative calibration factor changes sign on reload

[Calibration](https://github.com/esgange/Arduino_Milk_Syrup_Dispenser/blob/75b702bc9bd94f9c34a915115a1e1953d4b011ea/dispenser_slave_scale_feedback/dispenser_slave_scale_feedback.ino#L628-L647)
accepts a negative factor. [EEPROM load](https://github.com/esgange/Arduino_Milk_Syrup_Dispenser/blob/75b702bc9bd94f9c34a915115a1e1953d4b011ea/dispenser_slave_scale_feedback/dispenser_slave_scale_feedback.ino#L134-L158)
forces it positive, and [negative weights](https://github.com/esgange/Arduino_Milk_Syrup_Dispenser/blob/75b702bc9bd94f9c34a915115a1e1953d4b011ea/dispenser_slave_scale_feedback/dispenser_slave_scale_feedback.ino#L773-L786)
clamp to zero. With reversed input polarity, the same simulated 500 g signal
read 0 g after reloading the saved factor.

Preserve the sign consistently or reject reversed calibration. Verify a known
mass before and after a power cycle on each unit.

## Timing and verification

The [scale PCB](../EasyEDA%20PCB/Dispenser%20Scale%20Feedback.eprj) connects
U4 RATE to DVDD and XI to GND. This selects a nominal 80 samples per second
according to the [HX711 datasheet, pages 2–3](https://cdn.sparkfun.com/datasheets/Sensors/ForceFlex/hx711_english.pdf).
The design connects DOUT to A2, clock to A3, CN1 pin 2 to SCL and pin 3 to SDA.
These are design records. The actual hardware and sampling rate were not measured.

At 80 samples per second, 20 conversions take about 250 ms and a six-sample
filter window takes about 75 ms before software overhead. The Mega polls every
50 ms, so repeated values are expected. On a 10-sample-per-second variant a
window takes about 600 ms, longer than the 500 ms motor rest plus the 50 ms
relay delay. Even the faster design needs a way to distinguish an unchanged
weight from a stalled sensor.

- Compiled the Mega 2560 with Arduino AVR 1.8.6 and the Nano Every with
  Arduino megaAVR 1.8.8 at both addresses. Only a temporary Milk copy changed
  the address. All 14 controller test groups and 28 USB tests passed.
- A temporary host simulation connected the actual Mega controller and I²C
  routines to the scale callbacks and loop with simulated Wire, GPIO, time,
  EEPROM and HX711 samples. It exercised 13 scenarios per address, including
  Sauce15 and Milk1. No serial port was opened and no firmware was uploaded.
- With fresh feedback, a 120 g target and 50% slowdown stopped the motor at
  60 g and allowed LOW after 550 ms. A hit received during the pause prevented
  restart. A missing device or bus disconnect raised `ScaleFault`. The failures
  above occurred when a scale continued to answer. Physical dose accuracy,
  bus timing, installed calibration and electrical behavior remain unverified.

For a coordinated update, keep the existing channel mapping and introduce a
versioned feedback reply. A Mega expecting the new reply should refuse a
weight-controlled start if the scale only supplies the old three bytes.
