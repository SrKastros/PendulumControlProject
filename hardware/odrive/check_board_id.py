#!/usr/bin/env python3
"""Say whether the official ODrive 0.5.6 firmware will start on this board.

Reads a dump of the STM32 one-time-programmable (OTP) memory; it changes nothing.
With the board in DFU mode and no motor connected:

    dfu-util --list                                   # find the "alt" of OTP Memory
    dfu-util -a <alt> -s 0x1FFF7800:512 -U otp.bin
    python3 check_board_id.py otp.bin 56              # voltage of the build: 24 or 56

The rule is the one in system_init(), Firmware/Board/v3/board.cpp at tag fw-v0.5.6.
"""
import sys


def verdict(otp: bytes, voltage: int) -> tuple[bool, str]:
    if len(otp) < 6:
        raise ValueError("the dump is too short, expected 512 bytes")
    if otp[0] == 0xFF:
        return True, "OTP is blank: the official build starts, but it cannot check the board voltage"
    found = tuple(otp[3:6])
    if found == (3, 6, voltage):
        return True, f"OTP says v3.6-{voltage}V: the official build starts"
    return False, (f"OTP says v{found[0]}.{found[1]}-{found[2]}V, not v3.6-{voltage}V: the official "
                   "build would hang at start. Check the voltage first, then see the README")


def main() -> int:
    if len(sys.argv) != 3 or sys.argv[2] not in ("24", "56"):
        print(__doc__)
        return 2
    with open(sys.argv[1], "rb") as dump:
        starts, text = verdict(dump.read(), int(sys.argv[2]))
    print(text)
    return 0 if starts else 1


if __name__ == "__main__":
    sys.exit(main())
