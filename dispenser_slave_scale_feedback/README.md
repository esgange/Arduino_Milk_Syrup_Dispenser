# Scale Module (I2C HX711)

Nano Every firmware for a 3-digit 7-seg display + HX711 load cell. Provides tare/cal UI and an I2C protocol for the dispenser controller.

For [Mega 0x0300](../motor_board_controller_2/RELIABILITY.md) use 0x2B
for Sauce and 0x2A for Milk. The default is Sauce. Keep ScaleProtocol.h
beside the sketch. From the repo root, `python3 tools/export_firmware.py --scales`
prepares both named folders under `build/arduino/`. Do not install two
copies of the same address. The previous three-byte protocol is incompatible.

## Hardware
- HX711: `DOUT=A2`, `SCK=A3`
- Button: `A1` (active-LOW, pull-up)
- 7-seg: digits 2,3,4 (active HIGH); segments 5..12 (active HIGH)
- LEDs: Green=RX(0), Red=TX(1)
- Buzzer: A0
- I2C address: set `I2C_ADDR` (0x2A or 0x2B)

## Modes
- IDLE: display blank, green LED off
- READING: live weight, green LED on
- CAL: shows `CAL`; enter via long press (~3 s)
- Overflow shows `HI` and sets the I²C over-range flag. Sensor failure also shows `HI` with a separate failure flag.

## UI Actions
- Startup: auto-tare (20-sample average), enters READING
- Short press: tare (20-sample average), clears red LED and target
- Long press with the scale empty to enter CAL. Wait for the tare beep, place the 500 g block, then short press to store the factor in EEPROM.

## I²C protocol v2

All multibyte fields are little endian. The last byte of each frame is
CRC-8 with polynomial 0x07 and initial value 0 over all preceding bytes.

| Direction | Bytes in transmission order |
| --- | --- |
| Arm or cancel (7 bytes) | `A2` hex, ASCII A or C, dose ID (2), target in tenths of a gram (2), CRC |
| Read (9 bytes) | `A2` hex, flags, dose ID (2), sample number (2), weight in tenths of a gram (2), CRC |

Arm requires a nonzero dose ID and target 1–9990. Cancel requires a
matching dose ID and target zero. Each valid arm clears the prior readings
and hit latch. Tare averages 20 conversions. Calibration uses 32 conversions
for the reference. A missing conversion for 250 ms, ADC saturation, a
stuck data line or a job lasting 4 s raises a sensor failure.
The local button is ignored during an active dose, including while taring.
A request during calibration or another job is refused. The scale releases
the dose after cancellation or 1 s without polls.

Flags are 1 ready, 2 healthy, 4 target hit, 8 over 999 g and 32 sensor
failure. Zero flags indicate no valid measurement. A normal reply needs
both ready and healthy. The sample counter advances on every new
six-conversion average. The hit and overload flags persist for the dose.
The red LED stays on after a hit until the next tare. During a dispense,
the Mega checks the over-range flag before the target hit. A valid
over-range report latches `OverLoad`. Exactly 999.0 g remains in range.

The display, target check and I²C reply use the same filtered weight.
Each finite negative average becomes a fresh 0.0 g reading, including
during the zero check after tare. The next positive reading counts normally.
The display shows tenths through 99.9 g and rounds larger readings to whole
grams. For example, the display shows 100 at 100.4 g. Dispensing still uses
100.4 g and waits for 100.5 g if that is the cutoff.

Earlier v2 Nanos also send zero for negative weights but retain flag 16
after a reading below −0.2 g. The updated Mega ignores that flag for the
entire dose and uses each reported weight. Updating the Mega alone supports
both of those installed v2 scales.

## Notes
- `kScaleDebugLog = false` suppresses the five status lines per second and the
  per-dose I²C tare message. Startup and local button or calibration messages
  remain available. Set this flag to true only when collecting bench diagnostics.
  There is no stored event history. EEPROM holds calibration data.
- The signed EEPROM factor and original 500 g calibration procedure are preserved. A missing or invalid record uses the original 420 counts/g default. Verify each scale against the reference after upload.
- Auto-idle after 60 s without a ≥1 g change while in READING.

## Milk scale upload on 14 December 2026

At 12:52 Dubai time the Nano Every received the Milk build at `0x2A`
from [`53e55ca`](https://github.com/esgange/Arduino_Milk_Syrup_Dispenser/commit/53e55ca8e9e89ad48d094ce56c458e13179eac79).
The generated sketch uses scale protocol v2 for [Mega 0x0300](../motor_board_controller_2/RELIABILITY.md).
Only the Milk scale was programmed.

- The programmer verified 10,950 bytes. An additional flash readback matched
  the Milk binary byte for byte. The HEX file SHA-256 is
  `b6ad237bdc5ea94cdfec3a294129182038b137a5e40c639f93dff5d79b5a1202`.
- All 256 EEPROM bytes matched the pre-upload backup. The calibration
  checksum passed and startup reported `EEPROM: loaded scale.` at 115200 baud.
- Backups and logs stay local in `.tools/backups/milk-0x2A-before-upload-20261214-8Ne4WY/`.
  Check the unloaded zero, the 500 g reference and live I²C readings on
  the assembled system before dispensing.

## Sauce scale upload on 14 December 2026

At 12:54 Dubai time a second Nano Every received the Sauce build at `0x2B`
from [`08289e2`](https://github.com/esgange/Arduino_Milk_Syrup_Dispenser/commit/08289e28f3a3211adb6d254ba1b70473f6d48435).
Both scales now use protocol v2 for [Mega 0x0300](../motor_board_controller_2/RELIABILITY.md).

- The programmer verified all 10,950 bytes. A separate flash readback matched
  the Sauce binary byte for byte. The HEX file SHA-256 is
  `25d5755144d09c2525ebaab7cb888ffbbdf47715395c5ba9d1727fefba6b36df`.
- All 256 EEPROM bytes matched the pre-upload backup. The calibration
  checksum passed and startup reported `EEPROM: loaded scale.` at 115200 baud.
- Backups and logs stay local in `.tools/backups/sauce-0x2B-before-upload-20261214-V05GBv/`.
  Physical weighing and communication with the Mega still need verification.
