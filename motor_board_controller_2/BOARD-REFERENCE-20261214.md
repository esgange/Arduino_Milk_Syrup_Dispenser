# Mega serial reference · 14 December 2026

The operator reported that the Mega was connected by USB with external motor
power disconnected. These notes preserve the text from the operator's Serial
Monitor screenshot and idle status message. The installed build is unidentified.
The [November upload record](UPLOAD-20261105.md) describes an earlier build.

## Banner and command guide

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
```

The screenshot shows the banner and help together. It does not establish
whether the command guide appeared automatically or followed a `help` request.

## Idle status

The operator reported this exact reply to `status`, including two spaces
between `(code=0)` and `faultFlag`.

```text
systemStatus: IDLE (code=0)  faultFlag=OFF
```

At that moment the firmware reported idle and no flagged fault. This sample
does not establish the output levels, scale health or motor enable state.

## Comparison for future firmware work

| Feature | Installed firmware, as shown | Controller 2 at `7345b6f` (version `0x0201`) |
| --- | --- | --- |
| Startup | Mega One-Shot banner | Command guide followed by a structured boot reply |
| Status | Human-readable state, code and fault flag | Structured USB reply with status, error, phase, channel and scale |
| Motor selection | Help lists `motor1` through `motor22`, ingredient names and short aliases | Ingredient names, short aliases and numeric Mega pins. No `motorN` selector |
| Ingredients | Help lists 14 sauce and 8 milk names | Channels 1–15 are Sauce1–15. Channels 16–22 are Milk1–7. Channel 23 is the rinser on D49 |
| Trigger speed | Help lists `s` and `speed` for high speed, low speed by default | Parser accepts both forms and defaults to low speed |

The [legacy sketch](../dispenser_I2C_master_modbusRTU_slave/dispenser_I2C_master_modbusRTU_slave.ino)
matches the banner, core command list and idle status format. It lacks the
last two help lines and defines 15 sauce and 8 milk names. Neither tracked
sketch is an exact match for the screenshot.

For future work, distinguish a physical channel (`motorN`), a short milk name
(`mN`) and a bare Mega pin number. The installed help alone does not identify
the pin for each motor. The [agreed Controller 2 mapping](hardware-map.csv)
remains the target for this project. Preserve the structured replies used by
the [USB client](../tools/dispenser_usb.py) when considering a human-readable
status display.

The original `list` reply, exact serial line endings, and responses during
active or faulted states have not been captured. The screenshot documents
the advertised commands only. No firmware image was read or written, and no
actuator commands were issued for these notes.
