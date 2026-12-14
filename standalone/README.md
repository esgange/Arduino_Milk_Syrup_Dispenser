# Single-file Arduino IDE sketch

Open `motor_board_controller_2_single/motor_board_controller_2_single.ino` in
Arduino IDE, or copy the entire file into a new sketch. This is a complete raw
`.ino`; it does not need companion headers or C++ files. Keep it separate from
the modular sketch so definitions are not compiled twice.

This 2026-12-14 export assigns channels 1–15 to Sauce1–15, channels 16–22 to
Milk1–7, and channel 23 to the rinser. It embeds the `BoardConfig`, `Controller`, `Protocol`,
`UsbConsole`, and Mega sketch sources. Motor commands are enabled with
`kHardwareCommissioned = true`. Physical fault shutdowns, timeouts, abort, relay
delays, the one-actuator restriction, and Modbus compatibility remain active.
No actuator starts automatically at boot.

Disconnect external motor power before uploading. Select Arduino Mega or Mega
2560 / ATmega2560, using Arduino AVR Boards 1.8.6. The standalone sketch compiled
with 15,684 bytes of flash and 2,821 bytes of static RAM. This build has not
been uploaded to the Mega.

After a successful manual upload, open Serial Monitor at 115200 baud / New Line,
startup prints the same command guide as `help`, followed by boot status. Wait
about three seconds and send `status`. Expect `usb=2 commissioned=1`. If you missed
startup output, send `help` to show the guide again. Nothing starts automatically.
`commissioned=0` or `Hardware lock: ON` means the earlier disabled firmware is
still running. A 662-byte build is not this controller sketch.

See [USB testing instructions](../motor_board_controller_2/USB_TESTING.md) for
commands and the separate logic/powered test procedures. The electrical hardware
is not qualified by this software flag. The canonical development sources remain
in `motor_board_controller_2/`; this single-file export is a snapshot.
