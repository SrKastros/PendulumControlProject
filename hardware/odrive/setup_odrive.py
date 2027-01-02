#!/usr/bin/env python3
"""Identify the ODrive over USB, then check or write the settings for this rig.

This script never moves a motor. It stops at the first thing it does not recognise.

    python3 setup_odrive.py --identify                                     # which board is this?
    python3 setup_odrive.py --meter-volts 24.1 --brake-ohms 2.0            # check only
    python3 setup_odrive.py --meter-volts 24.1 --brake-ohms 2.0 --apply    # write and restart
    ... --stage final       # 5 A and 10 turn/s, after the first runs at 4 A and 4 turn/s
    ... --watchdog          # once the Pi program sends frames

--meter-volts is the supply voltage read with a multimeter at the ODrive terminals.
--brake-ohms is the measured brake resistor, cable included.
Needs the "odrive" Python package. The board is a Makerbase XDrive 3.6, a copy of the ODrive 3.6 that
ODrive does not support. Knows firmware 0.5.1, as Makerbase ships it, and 0.5.6.
"""
import argparse
import json
import math
import sys
from pathlib import Path

# Same numbers in both firmware versions (tools/odrive/enums.py at each tag).
MOTOR_TYPE_HIGH_CURRENT = 0
ENCODER_MODE_SPI_ABS_AMS = 257
CONTROL_MODE_TORQUE = 1
INPUT_MODE_PASSTHROUGH = 1
GPIO_DIGITAL, GPIO_ANALOG_IN = 0, 3
AXIS_IDLE = 1

CAN_BAUD = 1_000_000
STAGES = {"first": (4.0, 4.0), "final": (5.0, 10.0)}  # current [A], speed [turn/s of the motor]
CURRENT_MARGIN = 3.0  # [A]

# One 10 kohm NTC (B about 3950 to 3984 K) per motor, from AVCC to its GPIO, and 3.3 kohm from that
# GPIO to AGND. The numbers are the drive's cubic from voltage/3.3 V to temperature, fitted from 0 to
# 90 C with an error below 1.5 C. test_setup_odrive.py checks them against the thermistor's equation.
THERMISTOR_POLYNOMIAL = (-17.23704, 229.54396, -295.58331, 226.20429)
MOTOR_WARM, MOTOR_HOT = 50.0, 60.0  # Current falls from full to zero [C]; the drive trips 5 C later.
ROOM = (5.0, 45.0)  # A broken wire reads about -17 C and a short about 143 C.


# GPIO 3, 4 and 5 are the only ones without a noise filter, which would slow the edges of a chip select.
AXES = {"axis0": {"node": 0, "chip_select": 4, "thermistor": 3},   # motor 1, upper link
        "axis1": {"node": 1, "chip_select": 5, "thermistor": 2}}   # motor 2, lower link


# Gains of the loops inside the drive. The simulated drive reads them from the same file.
DRIVE_FILE = Path(__file__).resolve().parents[2] / "config" / "drive.json"
LOOPS = json.loads(DRIVE_FILE.read_text(encoding="utf-8"))["drive_loops"]


class Refused(Exception):
    """The board is not what this script expects."""


def describe(odrv):
    """Lists what the board says about itself. Reads only, on any firmware."""
    names = [f"{kind}_version_{part}" for kind, parts in
             (("fw", ("major", "minor", "revision", "unreleased")), ("hw", ("major", "minor", "variant")))
             for part in parts]
    names += ["serial_number", "vbus_voltage", "can.config.baud_rate"]
    names += [f"{axis}.{path}" for axis in AXES for path in
              ("current_state", "error", "motor.error", "encoder.error", "motor.is_calibrated",
               "motor.config.phase_resistance", "encoder.config.mode", "encoder.config.cpr",
               "encoder.config.abs_spi_cs_gpio_pin")]
    lines = []
    for name in names:
        try:
            value = getattr(*resolve(odrv, name))
        except AttributeError:
            value = "not in this firmware"
        lines.append(f"{name}: {value}")
    return lines


def identify(odrv, meter_volts):
    """Returns the firmware version, or raises Refused."""
    firmware = (odrv.fw_version_major, odrv.fw_version_minor, odrv.fw_version_revision)
    board = (odrv.hw_version_major, odrv.hw_version_minor, odrv.hw_version_variant)
    bus = odrv.vbus_voltage
    print(f"Firmware {'.'.join(map(str, firmware))}, reports board "
          f"v{board[0]}.{board[1]}-{board[2]}V, bus {bus:.2f} V")
    if firmware not in ((0, 5, 1), (0, 5, 6)):
        raise Refused("only firmware 0.5.1 and 0.5.6 have been studied for this rig")
    if board[:2] not in ((3, 5), (3, 6)) or board[2] not in (24, 48, 56):
        raise Refused("this is not an ODrive 3.5 or 3.6")
    # A clone may report only what its firmware was built for, so the meter decides.
    if not math.isfinite(bus) or not math.isfinite(meter_volts):
        raise Refused("the supply readings must be finite")
    if abs(bus - meter_volts) > 0.5:
        raise Refused(f"the board reads {bus:.2f} V and the meter {meter_volts:.2f} V. "
                      "The firmware is probably for the other board voltage")
    if not 22.0 <= meter_volts <= 24.6:
        raise Refused("the supply must be between 22.0 and 24.6 V for these limits")
    for name in ("axis0", "axis1"):
        if getattr(odrv, name).current_state != AXIS_IDLE:
            raise Refused(f"{name} is not idle")
    return firmware


def thermistor_path(axis, firmware):
    return f"{axis}.motor_thermistor" if firmware == (0, 5, 1) else f"{axis}.motor.motor_thermistor"


def check_thermistors(odrv, firmware):
    """Refuses a reading that no resting motor has. The drive takes a broken wire for a cold motor."""
    for number, axis in enumerate(AXES, 1):
        celsius = getattr(*resolve(odrv, thermistor_path(axis, firmware) + ".temperature"))
        print(f"Temperature of motor {number}: {celsius:.0f} C")
        if not ROOM[0] <= celsius <= ROOM[1]:
            raise Refused(f"the temperature sensor of motor {number} is not connected, shorted or "
                          "wired wrongly, or the motor is still warm")


def axis_settings(axis, firmware, stage, watchdog):
    current, speed = STAGES[stage]
    pins = AXES[axis]
    loop = LOOPS["axes"][list(AXES).index(axis)]
    result = {
        "motor.config.motor_type": MOTOR_TYPE_HIGH_CURRENT,
        "motor.config.pole_pairs": 7,
        "motor.config.torque_constant": 8.27 / 360,
        "motor.config.current_lim": current,
        "motor.config.current_lim_margin": CURRENT_MARGIN,
        "motor.config.requested_current_range": 25.0,
        "motor.config.calibration_current": 3.0,
        "encoder.config.mode": ENCODER_MODE_SPI_ABS_AMS,
        "encoder.config.cpr": 2**14,
        "encoder.config.abs_spi_cs_gpio_pin": pins["chip_select"],
        "controller.config.control_mode": CONTROL_MODE_TORQUE,
        "controller.config.input_mode": INPUT_MODE_PASSTHROUGH,
        "controller.config.vel_limit": min(speed, LOOPS["vel_limit_turn_s"]),
        "controller.config.vel_limit_tolerance": 1.2,
        "controller.config.pos_gain": loop["pos_gain"],
        "controller.config.vel_gain": loop["vel_gain"],
        "controller.config.vel_integrator_gain": loop["vel_integrator_gain"],
        "controller.config.enable_vel_limit": True,
        "controller.config.enable_overspeed_error": True,
        "config.startup_motor_calibration": False,
        "config.startup_encoder_index_search": False,
        "config.startup_encoder_offset_calibration": False,
        "config.startup_homing": False,
        "config.startup_closed_loop_control": False,
        "config.watchdog_timeout": 0.02,
        "config.enable_watchdog": watchdog,
    }
    if firmware == (0, 5, 1):
        result.update({
            "controller.config.enable_current_mode_vel_limit": True,
            "config.startup_sensorless_control": False,
            "config.can_node_id": pins["node"],
            "config.can_heartbeat_rate_ms": 10,
        })
    else:
        result.update({
            "controller.config.enable_torque_mode_vel_limit": True,
            "config.can.node_id": pins["node"],
            "config.can.heartbeat_rate_ms": 10,
            "config.can.encoder_rate_ms": 0,
            "config.can.encoder_count_rate_ms": 2,
            "config.can.iq_rate_ms": 4,
            "config.can.bus_vi_rate_ms": 10 if axis == "axis0" else 0,
        })
    result = {f"{axis}.{path}": value for path, value in result.items()}
    thermistor = thermistor_path(axis, firmware)
    result.update({f"{thermistor}.config.poly_coefficient_{i}": value
                   for i, value in enumerate(THERMISTOR_POLYNOMIAL)})
    result.update({
        f"{thermistor}.config.gpio_pin": pins["thermistor"],
        f"{thermistor}.config.temp_limit_lower": MOTOR_WARM,
        f"{thermistor}.config.temp_limit_upper": MOTOR_HOT,
        f"{thermistor}.config.enabled": True,
    })
    return result


def settings(firmware, brake_ohms, stage, watchdog):
    """Returns {attribute path: value}. No path here can start a motor."""
    result = {
        "config.brake_resistance": brake_ohms,
        "config.dc_bus_undervoltage_trip_level": 18.0,
        "config.dc_bus_overvoltage_trip_level": 28.0,
        "config.dc_bus_overvoltage_ramp_start": 25.0,
        "config.dc_bus_overvoltage_ramp_end": 26.5,
        "config.enable_dc_bus_overvoltage_ramp": True,
        "config.max_regen_current": 0.0,
        "config.dc_max_positive_current": 5.0,
        "config.dc_max_negative_current": -0.1,
    }
    if firmware == (0, 5, 1):
        result["config.enable_uart"] = False  # The UART would take GPIO 1 and 2.
    else:
        result.update({
            "config.enable_uart_a": False,
            "config.enable_brake_resistor": True,
        })
        for pins in AXES.values():
            result[f"config.gpio{pins['thermistor']}_mode"] = GPIO_ANALOG_IN
            result[f"config.gpio{pins['chip_select']}_mode"] = GPIO_DIGITAL
    for axis in AXES:
        result.update(axis_settings(axis, firmware, stage, watchdog))
    return result


def resolve(root, path):
    *parents, leaf = path.split(".")
    for name in parents:
        root = getattr(root, name)
    return root, leaf


def same(found, wanted):
    if isinstance(wanted, bool) or isinstance(wanted, int):
        return int(found) == int(wanted)
    return math.isclose(found, wanted, rel_tol=1e-4, abs_tol=1e-6)


def differences(odrv, wanted):
    """Lists settings on the board that differ from the wanted ones."""
    found = {path: getattr(*resolve(odrv, path)) for path in wanted}
    text = [f"{p}: {found[p]} instead of {v}" for p, v in wanted.items() if not same(found[p], v)]
    if odrv.can.config.baud_rate != CAN_BAUD:
        text.append(f"can.config.baud_rate: {odrv.can.config.baud_rate} instead of {CAN_BAUD}")
    return text


def write(odrv, firmware, wanted):
    """Writes the settings, saves them and restarts the drive."""
    for path, value in wanted.items():
        setattr(*resolve(odrv, path), value)
    if firmware == (0, 5, 1):
        odrv.can.set_baud_rate(CAN_BAUD)  # config.baud_rate is read-only in 0.5.1
    else:
        odrv.can.config.baud_rate = CAN_BAUD
    left = differences(odrv, wanted)
    if left:
        raise Refused("the board did not accept: " + "; ".join(left))
    try:
        if odrv.save_configuration() is False:  # 0.5.6 may restart here
            raise Refused("the drive rejected the save")
        if firmware == (0, 5, 1):
            odrv.reboot()
    except Refused:
        raise
    except Exception as error:
        # A link drop on restart and a failed write are indistinguishable here.
        raise Refused(f"save/restart unconfirmed ({type(error).__name__}). "
                      "Only a readback after restart can confirm persistence.") from error


def main():
    parser = argparse.ArgumentParser(description=__doc__,
                                     formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--identify", action="store_true")
    parser.add_argument("--meter-volts", type=float)
    parser.add_argument("--brake-ohms", type=float)
    parser.add_argument("--stage", choices=STAGES, default="first")
    parser.add_argument("--watchdog", action="store_true")
    parser.add_argument("--apply", action="store_true")
    args = parser.parse_args()
    if not args.identify and (args.meter_volts is None or args.brake_ohms is None):
        parser.error("measure first: --meter-volts and --brake-ohms are needed")

    # The firmware asks for supply voltage / resistance above the motor current limit.
    if not args.identify and not 0.4 <= args.brake_ohms <= 22.0 / (STAGES["final"][0] + CURRENT_MARGIN):
        print("REFUSED: the brake resistor must measure between 0.4 and 2.75 ohm")
        return 1

    import odrive  # Imported late so that --help works without it.
    print("Looking for the ODrive on USB ...")
    odrv = odrive.find_any(timeout=15)
    if odrv is None:
        print("REFUSED: no ODrive found")
        return 1
    if args.identify:
        print("\n".join(describe(odrv)))
        print("Read the name printed on the board too: only the XDrive 3.6 has two motor outputs, "
              "M0 and M1. An XDrive-S or XDrive Mini may answer with two axes, but drives one motor.")
        return 0
    try:
        firmware = identify(odrv, args.meter_volts)
        wanted = settings(firmware, args.brake_ohms, args.stage, args.watchdog)
        if args.apply:
            write(odrv, firmware, wanted)
            print("Save requested. Persistence still requires readback after restart without --apply.")
            return 0
        left = differences(odrv, wanted)
        if not left:
            check_thermistors(odrv, firmware)
    except Refused as reason:
        print(f"REFUSED: {reason}")
        return 1
    print("\n".join(left) if left else "All settings match.")
    return 1 if left else 0


if __name__ == "__main__":
    sys.exit(main())
