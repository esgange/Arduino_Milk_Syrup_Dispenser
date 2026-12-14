"""Read-only check of firmware/CSV mappings against an exported baseline netlist.

Usage: python3 tests/verify_hardware.py /path/to/c0-sch.json
Accepts the bridge envelope (result.netlist) or a bare netlist JSON object.
No EasyEDA connection or hardware/file mutation is performed.
"""

import csv
import json
from pathlib import Path
import re
import sys


def main():
    if len(sys.argv) != 2:
        raise SystemExit(__doc__)
    with open(sys.argv[1], encoding="utf-8") as stream:
        netlist = json.load(stream)
    if "result" in netlist:
        netlist = netlist["result"]["netlist"]
    if isinstance(netlist, str):
        netlist = json.loads(netlist)
    components = {
        component["props"].get("Designator"): component
        for component in netlist["components"].values()
    }
    root = Path(__file__).resolve().parents[1] / "motor_board_controller_2"
    with (root / "hardware-map.csv").open(newline="", encoding="utf-8") as stream:
        rows = list(csv.DictReader(stream))
    config = (root / "BoardConfig.h").read_text(encoding="utf-8")
    pins_text = re.search(r"kMotorPins\[22\]\s*=\s*\{([^}]+)\}", config).group(1)
    pins = [int(number) for number in re.findall(r"\d+", pins_text)]
    assert pins == [int(row["mega_pin"]) for row in rows[:22]], "Firmware/CSV mismatch"
    assert len(rows) == 23 and len(set(pins)) == 22
    mega = components["U5"]["pinInfoMap"]
    for row in rows:
        assert mega[row["mega_pin"]]["net"] == row["net"], row
        driver = components[row["driver"]]["pinInfoMap"]
        enable = next(pin["net"] for pin in driver.values() if pin["name"] in ("EN", "IN"))
        output = next(pin["net"] for pin in driver.values() if pin["name"] in ("OUT", "VOUT"))
        connector = components[row["connector"]]["pinInfoMap"]
        assert connector["1"]["net"] == output and connector["2"]["net"] == "GND", row
        assert any(
            name and name.startswith("R")
            and {pin["net"] for pin in part["pinInfoMap"].values()} == {row["net"], enable}
            for name, part in components.items()
        ), ("Missing series resistor to enable", row)
    assert mega["47"]["net"] == "", "Unexpected D47 connection"
    print("PASS: firmware pins + all 23 Mega/resistor/driver/connector paths; D47 unused")


if __name__ == "__main__":
    main()
