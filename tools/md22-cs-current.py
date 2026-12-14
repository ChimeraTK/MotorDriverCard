#!/usr/bin/env python3
"""Print the coil current encoded by the CS field of an MD22 XML configuration.

CS is the low 5 bits of the stallGuardControlData register (TMC260 SGCSCONF).
The nominal peak current follows the TMC260 datasheet:

    I_peak = (CS + 1) / 32 * V_FS / R_sense

with V_FS = 0.165 V for VSENSE=1 and 0.310 V for VSENSE=0. VSENSE is bit 6 of
driverConfigData when the configuration contains that register (default: 1, the
MD22 value). R_sense is not stored in the XML, so it is given on the command
line.

With --imax the printed CS is chosen the way ParametersCalculator does it,
from the requested maximum coil current using the library's 1.1 A full-scale
current:

    CS = floor(min(1.1 A, iMax) / 1.1 A * 32) - 1, clamped to 0

For every CS the script prints two currents: the datasheet value from the sense
setup and the library's value, which assumes a 1.1 A full scale regardless of
VSENSE and R_sense.
"""

import argparse
import sys
import xml.etree.ElementTree as ET

FULL_SCALE_VOLTAGE = {1: 0.165, 0: 0.310}
CS_MASK = 0x1F
VSENSE_BIT = 6
LIBRARY_FULL_SCALE_CURRENT = 1.1
LIBRARY_CURRENT_SCALE_STEPS = 32


def library_current_scale(i_max):
    """Return the CS value ParametersCalculator picks for a maximum coil current."""
    max_possible = min(LIBRARY_FULL_SCALE_CURRENT, i_max)
    cs = int(max_possible / LIBRARY_FULL_SCALE_CURRENT * LIBRARY_CURRENT_SCALE_STEPS) - 1
    return max(cs, 0)


def parse_register_value(text):
    try:
        return int(text, 0)
    except ValueError:
        return None


def iter_motor_configs(root):
    for controler in root.iter("MotorControlerConfig"):
        motor_id = controler.get("motorID", "?")
        registers = {}
        for register in controler.iter("Register"):
            name = register.get("name")
            value = register.get("value")
            if name is not None and value is not None:
                parsed = parse_register_value(value)
                if parsed is not None:
                    registers[name] = parsed
        yield motor_id, registers


def print_currents(label, cs, vsense, rsense):
    """Print the datasheet and the library current for one CS value."""
    datasheet_peak = (cs + 1) / 32.0 * FULL_SCALE_VOLTAGE[vsense] / rsense
    library_peak = (cs + 1) / 32.0 * LIBRARY_FULL_SCALE_CURRENT
    datasheet_rms = datasheet_peak / 2.0 ** 0.5
    library_rms = library_peak / 2.0 ** 0.5
    difference = library_peak - datasheet_peak
    relative = 100.0 * difference / datasheet_peak

    print(f"{label}: CS={cs}")
    print(f"  datasheet (VSENSE={vsense}, R_sense={rsense:g} ohm): "
          f"I_peak={datasheet_peak:.4f} A, I_rms={datasheet_rms:.4f} A")
    print(f"  library   (1.1 A full scale):             "
          f"I_peak={library_peak:.4f} A, I_rms={library_rms:.4f} A")
    print(f"  difference: {difference:+.4f} A ({relative:+.2f} %)")
def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("xml", nargs="?", help="MD22 XML configuration file")
    parser.add_argument("--imax", type=float, default=None,
                        help="requested maximum coil current in A; derive CS as ParametersCalculator does")
    parser.add_argument("--vsense", type=int, choices=(0, 1), default=None,
                        help="VSENSE bit of the setup (default: from driverConfigData, else 1)")
    parser.add_argument("--rsense", type=float, default=0.15,
                        help="sense resistor in ohm (default: 0.15)")
    args = parser.parse_args()

    if args.rsense <= 0.0:
        parser.error("--rsense must be positive")
    if (args.xml is None) == (args.imax is None):
        parser.error("give either an XML configuration or --imax")

    if args.imax is not None:
        vsense = 1 if args.vsense is None else args.vsense
        print_currents(f"iMax={args.imax:.4f} A", library_current_scale(args.imax), vsense, args.rsense)
        return

    try:
        root = ET.parse(args.xml).getroot()
    except (OSError, ET.ParseError) as error:
        sys.exit(f"cannot read {args.xml}: {error}")

    for motor_id, registers in iter_motor_configs(root):
        if "stallGuardControlData" not in registers:
            print(f"motor {motor_id}: no stallGuardControlData register")
            continue
        cs = registers["stallGuardControlData"] & CS_MASK
        vsense = args.vsense
        if vsense is None:
            vsense = (registers.get("driverConfigData", 0x40) >> VSENSE_BIT) & 1
        peak = (cs + 1) / 32.0 * FULL_SCALE_VOLTAGE[vsense] / args.rsense
        rms = peak / 2.0 ** 0.5
        print_currents(f"motor {motor_id}", cs, vsense, args.rsense)


if __name__ == "__main__":
    main()
