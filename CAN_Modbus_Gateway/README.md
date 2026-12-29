# Nano Every CAN and Modbus master

Use this sketch on the board with D4 direction and D2 CAN interrupt.
It replaces the USB-only master for this installation. The Nano Every
accepts standard Classic CAN requests and explicit USB commands. It is the only
RTU master. The [Mega](../motor_board_controller_2/README.md#modbus-rtu)
is slave 1 and the [steam wand](../steam_wand_modbusRTU_slave/README.md)
is slave 2. Both use 19200 8N1 and application commands over FC17 hex.

## First checks

Open Serial Monitor at **115200 baud** with New Line or Both NL & CR. Try
`help`, `list`, `stats`, `status`, then `c.status`, waiting for each reply.
The first three work without slaves. The last two query separate devices.
A bus timeout with only the master attached is expected. The master sends no
startup commands. Automatic polling is off. Only connect one master to RS-485.

| Nano Every | Connection |
| --- | --- |
| D13 SCK | MCP2515 SCK |
| D11 MOSI | MCP2515 SI |
| D12 MISO | MCP2515 SO |
| D8 | MCP2515 CS |
| D2 | MCP2515 INT, active LOW |
| D0 (PC5) | MAX485 DI, transmit on this board |
| D1 (PC4) | MAX485 RO, receive on this board |
| D4 | MAX485 DE and /RE tied together. HIGH sends, LOW receives |
| USB Serial | Console and optional debug output |
| Regulated 5 V and common GND | Nano Every, MCP2515/TJA1050 module and MAX485 |

The table describes the assembled Barns master. Its startup banner should
show `RS485 TX=D0 RX=D1 DE=D4`. For a board wired D1 to DI and D0 to RO,
set `RS485_TX_ON_D0=0` and build again. That profile uses standard Serial1.
The pin choice is fixed at compile time. Both profiles use the same RTU
packets, commands, bus addresses, timeout and retry rules.

Match CANH/CANL and RS-485 A/B polarity to the respective peers. Check
the signal reference and termination at the two ends of each bus. Check
the MCP2515 crystal marking. A successful SPI initialization alone cannot
verify the oscillator setting, bus wiring or acknowledgment by a CAN peer.
The legacy master drives D2 as an output. Keep it off this board.

## Configuration and builds

Edit [config.h](config.h) or pass the macros as Arduino CLI C++ build flags.
The installation profile uses **19200** because both checked-in slave sketches
require it. `BENCH_MODE=1` selects the supplied **9600** read-only example.
Each profile uses 8N1, 200 ms reply timeout, no read retries and no automatic
write retries. Settings apply to the entire RS-485 bus.

| Setting | Default | Meaning |
| --- | --- | --- |
| RS485_TX_ON_D0 | 1 | 1 uses fitted D0 TX and D1 RX wiring. 0 uses D1 TX and D0 RX |
| CAN_OSC_MHZ | 8 | 8 or 16 MHz crystal |
| CAN_KBPS | 500 | 125, 250 or 500 kbps |
| RequestId / ResponseId | 0x200 / 0x201 | Standard 11-bit identifiers |
| Mega / Wand | 1 / 2 | Slave addresses. Keep the Python tool in sync if changed |
| ENABLE_MODBUS_WRITES | 0 | Enables generic FC05 and FC06 only when set to 1 |
| ENABLE_APPLIANCE_CONTROL | 1 in installation, 0 on bench | Enables explicit FC17 Mega and wand commands on USB and CAN. Set to 0 to allow status only |
| MODBUS_BAUD | 19200 or 9600 | D0 transmission supports 19200 and 9600 |
| READ_RETRIES | 0 | Extra attempts for reads and status, up to 10 |
| ACTIVE_POLL_MS | 0 | Set e.g. 500 to poll accepted operations until terminal status and print replies on USB |
| DEBUG_FRAMES | 0 | Set to 1 for CAN and RTU hex frames, timing, CRC and timeout counts |
| CAN_LOOPBACK | 0 | Set to 1 to run one internal MCP2515 probe at boot. This probe is never forwarded to RTU |

Tested with Arduino CLI 1.5.1, Arduino megaAVR Boards 1.8.8 and
autowp-mcp2515 1.3.1. SPI and Serial1 come with the core. No additional
serial or Modbus library is required.

```sh
arduino-cli core install arduino:megaavr@1.8.8
arduino-cli lib install autowp-mcp2515@1.3.1
arduino-cli compile --fqbn arduino:megaavr:nona4809 CAN_Modbus_Gateway
# Example alternate build for a 16 MHz CAN module on the read-only bench
arduino-cli compile --fqbn arduino:megaavr:nona4809 \
  --build-property 'compiler.cpp.extra_flags=-DBENCH_MODE=1 -DCAN_OSC_MHZ=16' CAN_Modbus_Gateway
```

Select **Arduino Nano Every** in the IDE or check `arduino-cli board list`.
For the installation build, compile the default profile again before uploading
to the confirmed master port. The scale boards also identify as Nano Every.
Use `arduino-cli upload --verify --fqbn arduino:megaavr:nona4809 -p PORT CAN_Modbus_Gateway`.
The matching Mega sketch builds separately with `make compile`. Resetting
the Mega can select HIGH speed for the manual controls. Isolate motor power
and release the controls before programming that device.

## Serial Monitor

| Command | Meaning |
| --- | --- |
| `help`, `list`, `stats` | Local command guide, motor groups and communication counters |
| `status` | Mega state, error, motor, recorded dose weight, elapsed time, IDs, speed and scale details |
| `clear`, `abort`, `beep` | Request fault clear, stop and latch Aborted, or test the idle Mega buzzer |
| `dispense sauce4 100 90 98 20` | Example dose in grams, slowdown %, soft parameter % and seconds |
| `trigger milk1 1.5`, `trigger m1 1.5 speed` | Timed LOW or HIGH run. `s` also selects HIGH |
| `rinse 2` | Run the rinser at HIGH speed |
| `c.status`, `c.clear`, `c.abort`, `c.off` | Steam wand state, clear, abort, off |
| `c.init 2`, `c.froth 65 20`, `c.clean 1 2 3` | Init seconds, froth °C and seconds, clean valve/steam/standby seconds |

The motor and steam examples operate hardware. Use the read-only checks first.
Type one complete line at a time. A partial line expires after 2 seconds.
The console accepts whole numbers and one decimal place. Dose targets are
0.1–999.0 g, percentages 0–100, dispense timeout 1–600 s, trigger and rinse
duration 0.1–600 s. The Mega tares only the selected scale.

Use Sauce1–15 (s1–s15) or Milk1–7 (m1–m7). Unprefixed numeric selectors
follow the [Mega pin table](../motor_board_controller_2/hardware-map.csv).
With the old `d.` prefix, numbers are Modbus IDs 21–35 for sauces and 11–17
for milk. For example `trigger sauce4 1`, `trigger 5 1` and `d.trigger 24 1`
select the same output. Channel 23 requires `rinse`.

The new Mega sketch adds remote beep, fractional dispense timeout and the
two extra status words for scale states and speed. Earlier v3 boards keep
the six original commands. USB status falls back to the 13-word reply on
a length/address exception. An old Mega rejects beep and fractional timeout.
Those Mega extensions require no scale or wand changes.

Use wand v2.5 or later and this gateway for temperature validity. Wand v2.6
also limits frothing to 90 seconds and commands standby on timeout. Wand v2.7
adds OFF at startup and after 90 seconds of standby inactivity, without clearing
timeout/abort faults. Status polls do not extend the idle timer, and this gateway
needs no firmware update for that behavior. USB `c.status`
reports a temperature in °C, `invalid/open` or `unknown`. The same check
is available on CAN wand page 2. Page 1 alone cannot verify a temperature.
USB is a human console. The Mega's separate `@...` machine framing and
unsolicited USB event stream remain on its own USB port.

## Classic CAN protocol

Follow the [CAN master user guide](CAN_MASTER_GUIDE.md) for setup and testing.
The [standalone CAN reference](CAN_API.md) covers the frame layout, every
Mega and steam wand command, status pages, fault codes and worked examples.
The default IDs are 0x200 and 0x201 at 500 kbit/s. CAN `help`, `list` and
`stats` are read-only gateway queries and work with both slaves disconnected.
Use `status` to check the actual Mega and `c.status` to check the wand.

## Serial timing on the assembled board

The [ATmega4809 one-wire mode](https://ww1.microchip.com/downloads/en/DeviceDoc/ATmega4808-09-DataSheet-DS40002173C.pdf#page=296)
routes USART1 reception to PC4 (D1). The hardware transmitter stays disabled
and D1 remains an input. Serial1 handles incoming bytes. Timer TCB0 clocks
out a fixed 8N1 frame on PC5 (D0) with a short interrupt per bit. It releases
D0 and drops D4 after the full stop bit. The timer runs only for a request.
This build reserves TCB0, its level 1 interrupt priority and D6 PWM. The
Arduino core uses TCB3 for the timebase. The standard pin profile uses
hardware UART transmit completion for turnaround.

The CAN interrupt only signals CAN activity. In the foreground the gateway
drains the MCP2515, counts overflow flags and reinitializes after bus-off
or stalled transmission. Lost CAN replies never trigger an RTU replay.
Under sustained overload the fixed CAN and USB queues can drop messages.
Use `stats` to inspect link errors, counters and dropped output.

## Testing

From the repository root, run the host simulations and Python virtual bus tests.

```sh
make test test-gateway
python3 -m pip install -r tools/requirements-can.txt
python3 -m unittest discover -s tests -p 'test_gateway_can.py' -v
python3 tools/gateway_can.py --dry-run --tid 1 raw 3 0 1
python3 tools/gateway_can.py --dry-run --tid 4 --seq 2 dispense sauce4 100 90 98 20
```

With a SocketCAN adapter configured for the actual bus, the following
read-only checks need no pump or heater command.

```sh
python3 tools/gateway_can.py --channel can0 status
python3 tools/gateway_can.py --channel can0 status 2
python3 tools/gateway_can.py --channel can0 status 4
python3 tools/gateway_can.py --channel can0 c.status
python3 tools/gateway_can.py --channel can0 c.status 2
```

| Check | Expected result |
| --- | --- |
| Simulated D0 transmit | Decode every byte value on D0, verify D1 stays input, D4 covers the stop bit and a stalled timer releases the bus |
| Simulated FC01–06 | Packed coils, both register types, correct write echo or disabled status |
| Wrong ID, short DLC, invalid fields, consecutive frames | Ignore unrelated frames, reject malformed data, return busy during RTU |
| Corrupt CRC, wrong slave, exception, late response | Error 02, 07, 05 with exception, quarantine and recovery |
| Simulated Mega and wand requests | Real Mega parser and controller on mocked hardware, wand command bytes and synthetic responses |
| MCP2515 loopback build | `MCP2515 loopback passed` from the onboard probe. Rebuild normally afterwards |
| Physical CAN adapter | Confirm 0x200 requests and 0x201 responses with a second active node |
| Disconnected RTU slave | Timeout after 200 ms, no automatic write replay. Restore the link and request status again |
| Simulated overflow and bus-off | Counter increments and CAN reinitializes within the configured recovery period |

If CAN stays offline, inspect SPI, CS and the module supply. If initialization
succeeds but no traffic passes, check the crystal, bitrate, standard IDs, INT
and termination. On RTU timeout, check slave power, address, 19200 8N1,
A/B, common ground, D4 to both enable pins and absence of another master.
For CRC errors, check termination and direction timing. The USB `stats`
command and optional `DEBUG_FRAMES` traces help isolate the link.
