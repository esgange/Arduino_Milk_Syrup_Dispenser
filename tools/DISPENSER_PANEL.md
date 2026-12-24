# Barns dispenser and steam wand test panel

Open **Barns Dispenser** on the PC desktop, or run this from the repository root.

```sh
python3 tools/dispenser_panel.py
```

Use Python 3.10 or newer with Tkinter and the dependency in
`tools/requirements-panel.txt`. The PC needs SSH access to
`barnspi@192.168.169.120` with the Pi's verified host key in
`~/.ssh/known_hosts`. The panel tries the local SSH agent and keys first.
It prompts for the Pi password if needed. Passwords are never saved by the panel.

## Test a dispenser line

1. Open the panel. It starts read-only. **Refresh** checks the Nano, the Mega,
   both scales and the steam wand through the Pi. The main status includes the
   Mega's last selected line, phase, recorded dose weight, speed and start IDs.
   A missing wand is independent of a dispenser test.
2. Pause orders and every other automatic command source. Release manual buttons.
   **Manual control** only enables this PC. It cannot block the Pi's automation.
   Use one operator at a time and keep physical stop controls accessible.
3. Choose **Beep** to check the Mega buzzer, or select a test. Put a suitable
   container in position before confirming a motor command.
4. For **Dispense**, place the cup on the Milk scale for Sauce1–3 and Milk1–7
   or on the Sauce scale for Sauce4–15. This requires the updated Mega
   firmware. Earlier builds tare the Sauce scale for all Sauce motors.
   **Trigger** runs by time without a weight cutoff. It defaults to LOW.
   **Rinse** uses the dedicated rinser at HIGH. Integers and tenths are accepted.
5. Watch the activity log for completion. **Abort** immediately requests an
   abort, which latches a fault. It needs working communications. Inspect the
   machine and use **Clear fault** deliberately before starting again.
6. Turn off manual control and disconnect before resuming automatic orders.

The read-only view takes a snapshot on connection, on device selection and on
Refresh. Manual mode polls the selected device about every 5 seconds for the
Mega or 2 seconds for the wand, and more frequently during a test.
The weight is the Mega's recorded measurement. A dash indicates unavailable data.

## Test the steam wand

Select **Steam wand** and check the controller state and thermocouple. The
wand uses Modbus unit 2 and works independently of the Mega and scales. The
temperature comes from the wand's checked reading on CAN page 2. The recorded
time changes at operation transitions. It can show the previous cycle while
the current one is running.

Pause automatic orders and other controllers before enabling **Manual control**.
Check the container or drain, keep clear of steam and moving parts and keep
physical shutoffs accessible. Select a test, enter the values and confirm the
request. Only one panel operation can run at a time.

| Control | What happens |
| --- | --- |
| **Initialize** | Drive the mechanism for 0.1–600 s, then return to powered standby. |
| **Froth** | Enter a target in °C and a timeout in seconds. The panel accepts 0.1–600 s. Wand v2.6 caps it at 90 s and commands standby on timeout. Requires a verified temperature. A real zero displays as 0.0 °C. Invalid, open and unverified readings block the start. |
| **Clean** | Set valve, steam and standby times in order. Each accepts 0–600 s and at least one must be positive. The firmware briefly switches the solenoid on even if steam time is zero. |
| **Abort** | During an active cycle, close the solenoid, drive the motors to standby and latch Aborted. |
| **WAND OFF** | Request disabled motor and solenoid outputs immediately. Check for the Wand off reply. This command is available in manual mode even after a missed status reply. |
| **Clear wand** | After inspection, reset the wand state and recorded time. Use this to return from Off, Aborted or Timeout to Idle. |

Times and temperatures accept one decimal place. The panel sends the existing
[wand firmware commands](../steam_wand_modbusRTU_slave/README.md). It has no
independent valve or motor switches. If a poll loses the checked temperature
during a froth cycle started by this panel, the helper requests **WAND OFF**.
The firmware itself can run to timeout without a valid temperature.

Check the activity log and controller state after each test. A successful
cycle returns to powered standby. To disable outputs, use **WAND OFF** and
verify the reply. Leave manual control before resuming automatic orders.

## Connection handling

The panel runs a temporary Python helper over SSH using the installed
`barns_gateway_*` package in the Pi's `barns-api/automations_can_api` folder.
It opens no network listening port, installs no Pi files and leaves services running.
Each manual session holds a Linux abstract socket lock to exclude another copy
of this panel. That lock does not affect MQTT or other CAN clients.

If the SSH stream closes or the PC stops checking in for six seconds, the
helper tries to stop an operation it started that is still running. It uses
Abort for the dispenser and OFF for the wand. Loss of power or communications
can prevent delivery. If a reply is lost, stop locally if needed and inspect
the machine. The panel never automatically retries a command, clears a fault
or resumes an interrupted cycle.

Use the [CAN reference](../CAN_Modbus_Gateway/CAN_API.md) for operations,
limits, timeouts and error meanings.
