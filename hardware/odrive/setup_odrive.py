#!/usr/bin/env python3
"""Identify the ODrive over USB, then check or write the settings for this rig.

This script never moves the motor. It stops at the first thing it does not recognise.

    python3 setup_odrive.py --meter-volts 24.1 --brake-ohms 2.0            # check only
    python3 setup_odrive.py --meter-volts 24.1 --brake-ohms 2.0 --apply    # write and restart
    ... --stage final       # 5 A and 4 turn/s, after the first runs at 3 A and 1 turn/s
    ... --watchdog          # once the Pi program sends frames

--meter-volts is the supply voltage read with a multimeter at the ODrive terminals.
--brake-ohms is the measured brake resistor, cable included.
Needs the "odrive" Python package. Knows firmware 0.5.1 (as Makerbase ships it) and 0.5.6.
"""
import argparse
import math
import sys

# Same numbers in both firmware versions (tools/odrive/enums.py at each tag).
MOTOR_TYPE_HIGH_CURRENT = 0
ENCODER_MODE_SPI_ABS_AMS = 257
CONTROL_MODE_TORQUE = 1
INPUT_MODE_PASSTHROUGH = 1
GPIO_DIGITAL, GPIO_DIGITAL_PULL_UP, GPIO_ANALOG_IN = 0, 1, 3
AXIS_IDLE = 1

CAN_BAUD = 1_000_000
STAGES = {"first": (3.0, 1.0), "final": (5.0, 4.0)}  # current [A], speed [turn/s]
CURRENT_MARGIN = 3.0  # [A]

# Vishay NTCALUG03A103H (10 kohm at 25 C, B = 3984 K) from AVCC to GPIO3, and 3.3 kohm from GPIO3 to
# AGND. The numbers are the drive's cubic from voltage/3.3 V to temperature, fitted from 0 to 90 C
# with an error below 1 C. test_setup_odrive.py checks them against the thermistor's own equation.
THERMISTOR_POLYNOMIAL = (-17.23704, 229.54396, -295.58331, 226.20429)
MOTOR_WARM, MOTOR_HOT = 50.0, 60.0  # Current falls from full to zero [C]; the drive trips 5 C later.
ROOM = (5.0, 45.0)  # A broken wire reads about -17 C and a short about 143 C.


class Refused(Exception):
    """The board is not what this script expects."""


def identify(odrv, meter_volts):
    """Returns the firmware version, or raises Refused."""
    firmware = (odrv.fw_version_major, odrv.fw_version_minor, odrv.fw_version_revision)
    board = (odrv.hw_version_major, odrv.hw_version_minor, odrv.hw_version_variant)
    print(f"Firmware {'.'.join(map(str, firmware))}, reports board "
          f"v{board[0]}.{board[1]}-{board[2]}V, bus {odrv.vbus_voltage:.2f} V")
    if firmware not in ((0, 5, 1), (0, 5, 6)):
        raise Refused("only firmware 0.5.1 and 0.5.6 have been studied for this rig")
    if board[:2] not in ((3, 5), (3, 6)) or board[2] not in (24, 48, 56):
        raise Refused("this is not an ODrive 3.5 or 3.6")
    # A clone may report only what its firmware was built for, so the meter decides.
    if abs(odrv.vbus_voltage - meter_volts) > 0.5:
        raise Refused(f"the board reads {odrv.vbus_voltage:.2f} V and the meter {meter_volts:.2f} V. "
                      "The firmware is probably for the other board voltage")
    if not 22.0 <= meter_volts <= 24.6:
        raise Refused("the supply must be between 22.0 and 24.6 V for these limits")
    for name in ("axis0", "axis1"):
        if getattr(odrv, name).current_state != AXIS_IDLE:
            raise Refused(f"{name} is not idle")
    return firmware


def thermistor_path(firmware):
    return "axis0.motor_thermistor" if firmware == (0, 5, 1) else "axis0.motor.motor_thermistor"


def check_thermistor(odrv, firmware):
    """Refuses a reading that no resting motor has. The drive takes a broken wire for a cold motor."""
    celsius = getattr(*resolve(odrv, thermistor_path(firmware) + ".temperature"))
    print(f"Motor temperature {celsius:.0f} C")
    if not ROOM[0] <= celsius <= ROOM[1]:
        raise Refused("the motor's temperature sensor is not connected, shorted or wired wrongly, "
                      "or the motor is still warm")


def settings(firmware, brake_ohms, stage, watchdog):
    """Returns {attribute path: value}. No path here can start the motor."""
    current, speed = STAGES[stage]
    old = firmware == (0, 5, 1)
    result = {
        "config.brake_resistance": brake_ohms,
        "config.dc_bus_undervoltage_trip_level": 18.0,
        "config.dc_bus_overvoltage_trip_level": 25.68,
        "config.dc_bus_overvoltage_ramp_start": 24.8,
        "config.dc_bus_overvoltage_ramp_end": 25.5,
        "config.enable_dc_bus_overvoltage_ramp": True,
        "config.max_regen_current": 0.0,
        "config.dc_max_positive_current": 5.0,
        "config.dc_max_negative_current": -0.1,
        "axis0.motor.config.motor_type": MOTOR_TYPE_HIGH_CURRENT,
        "axis0.motor.config.pole_pairs": 7,
        "axis0.motor.config.torque_constant": 8.27 / 360,
        "axis0.motor.config.current_lim": current,
        "axis0.motor.config.current_lim_margin": CURRENT_MARGIN,
        "axis0.motor.config.requested_current_range": 25.0,
        "axis0.motor.config.calibration_current": 3.0,
        "axis0.encoder.config.mode": ENCODER_MODE_SPI_ABS_AMS,
        "axis0.encoder.config.cpr": 2**14,
        "axis0.encoder.config.abs_spi_cs_gpio_pin": 4,
        "axis0.controller.config.control_mode": CONTROL_MODE_TORQUE,
        "axis0.controller.config.input_mode": INPUT_MODE_PASSTHROUGH,
        "axis0.controller.config.vel_limit": speed,
        "axis0.controller.config.vel_limit_tolerance": 1.2,
        "axis0.controller.config.vel_gain": 0.10,
        "axis0.controller.config.enable_vel_limit": True,
        "axis0.controller.config.enable_overspeed_error": True,
        "axis0.min_endstop.config.gpio_num": 6,
        "axis0.min_endstop.config.is_active_high": True,
        "axis0.min_endstop.config.debounce_ms": 5,
        "axis0.min_endstop.config.enabled": True,
        "axis0.config.startup_motor_calibration": False,
        "axis0.config.startup_encoder_index_search": False,
        "axis0.config.startup_encoder_offset_calibration": False,
        "axis0.config.startup_homing": False,
        "axis0.config.startup_closed_loop_control": False,
        "axis1.config.startup_motor_calibration": False,
        "axis1.config.startup_encoder_index_search": False,
        "axis1.config.startup_encoder_offset_calibration": False,
        "axis1.config.startup_homing": False,
        "axis1.config.startup_closed_loop_control": False,
        "axis0.config.watchdog_timeout": 0.02,
        "axis0.config.enable_watchdog": watchdog,
    }
    thermistor = thermistor_path(firmware)
    result.update({f"{thermistor}.config.poly_coefficient_{i}": value
                   for i, value in enumerate(THERMISTOR_POLYNOMIAL)})
    result.update({
        f"{thermistor}.config.gpio_pin": 3,
        f"{thermistor}.config.temp_limit_lower": MOTOR_WARM,
        f"{thermistor}.config.temp_limit_upper": MOTOR_HOT,
        f"{thermistor}.config.enabled": True,
    })
    if old:
        result.update({
            "axis0.controller.config.enable_current_mode_vel_limit": True,
            "axis0.min_endstop.config.pullup": True,
            "axis0.config.startup_sensorless_control": False,
            "axis1.config.startup_sensorless_control": False,
            "axis0.config.can_node_id": 0,
            "axis0.config.can_heartbeat_rate_ms": 10,
            "axis1.config.can_node_id": 1,
            "axis1.config.can_heartbeat_rate_ms": 0,
        })
    else:
        result.update({
            "config.enable_brake_resistor": True,
            "config.gpio3_mode": GPIO_ANALOG_IN,
            "config.gpio4_mode": GPIO_DIGITAL,
            "config.gpio6_mode": GPIO_DIGITAL_PULL_UP,
            "axis0.controller.config.enable_torque_mode_vel_limit": True,
            "axis0.config.can.node_id": 0,
            "axis0.config.can.heartbeat_rate_ms": 10,
            "axis0.config.can.encoder_rate_ms": 0,
            "axis0.config.can.encoder_count_rate_ms": 2,
            "axis0.config.can.iq_rate_ms": 10,
            "axis0.config.can.bus_vi_rate_ms": 10,
            "axis1.config.can.node_id": 1,
            "axis1.config.can.heartbeat_rate_ms": 0,
            "axis1.config.can.encoder_rate_ms": 0,
        })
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
        odrv.save_configuration()  # 0.5.6 restarts here
        if firmware == (0, 5, 1):
            odrv.reboot()
    except Exception as error:  # The USB link drops at a restart, with a different error per version.
        print(f"Connection closed by the restart ({type(error).__name__}).")


def main():
    parser = argparse.ArgumentParser(description=__doc__,
                                     formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--meter-volts", type=float, required=True)
    parser.add_argument("--brake-ohms", type=float, required=True)
    parser.add_argument("--stage", choices=STAGES, default="first")
    parser.add_argument("--watchdog", action="store_true")
    parser.add_argument("--apply", action="store_true")
    args = parser.parse_args()

    # The firmware asks for supply voltage / resistance above the motor current limit.
    if not 0.4 <= args.brake_ohms <= 22.0 / (STAGES["final"][0] + CURRENT_MARGIN):
        print("REFUSED: the brake resistor must measure between 0.4 and 2.75 ohm")
        return 1

    import odrive  # Imported late so that --help works without it.
    print("Looking for the ODrive on USB ...")
    odrv = odrive.find_any(timeout=15)
    if odrv is None:
        print("REFUSED: no ODrive found")
        return 1
    try:
        firmware = identify(odrv, args.meter_volts)
        wanted = settings(firmware, args.brake_ohms, args.stage, args.watchdog)
        if args.apply:
            write(odrv, firmware, wanted)
            print("Saved. Run the same command without --apply to check it after the restart.")
            return 0
        left = differences(odrv, wanted)
        if not left:
            check_thermistor(odrv, firmware)
    except Refused as reason:
        print(f"REFUSED: {reason}")
        return 1
    print("\n".join(left) if left else "All settings match.")
    return 1 if left else 0


if __name__ == "__main__":
    sys.exit(main())
