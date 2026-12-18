"""Flash fly1 firmware with pyOCD.

Supports any probe pyOCD knows about: CMSIS-DAP v1/v2 (including Horco DAPLink),
ST-Link, J-Link. The CMSIS device pack cache lives on E: so nothing lands on C:.

Usage:
    python tools/flash.py build/clion-arm-debug-ninja/fly1.elf
    python tools/flash.py build/arm-release/fly1.elf --freq 1000000 --connect-mode under-reset
"""

import argparse
import os
import sys
import traceback

import appdirs

CACHE = os.environ.get("PYOCD_CACHE_DIR", r"E:\pyocd-cache\data")
os.makedirs(CACHE, exist_ok=True)
appdirs.user_data_dir = lambda *a, **k: CACHE  # noqa: E731 - redirect pack cache

from pyocd.core.helpers import ConnectHelper  # noqa: E402
from pyocd.flash.file_programmer import FileProgrammer  # noqa: E402


def flash(elf: str, freq: int, connect_mode: str, probe_uid: str | None) -> int:
    print(f"Firmware: {elf}")
    session = ConnectHelper.session_with_chosen_probe(
        unique_id=probe_uid,
        target_override="stm32f411re",
        frequency=freq,
        connect_mode=connect_mode,
    )
    if session is None:
        print("ERROR: no debug probe detected")
        print("       check the SWD wiring and that the probe shows up in Windows.")
        return 1

    with session:
        probe = session.probe.product_name if session.probe else "?"
        print(f"Probe : {probe}")
        print(f"Target: {session.target.part_number}")
        FileProgrammer(session, chip_erase="sector").program(elf)
        session.target.reset()
        print("FLASH OK")
    return 0


def main() -> int:
    parser = argparse.ArgumentParser(description="Flash STM32F411RE firmware via pyOCD")
    parser.add_argument("firmware", help="path to firmware .elf/.bin/.hex")
    parser.add_argument(
        "--freq",
        type=int,
        default=100000,
        help="SWD clock frequency in Hz (default: 100000; raise once SWD wiring is short)",
    )
    parser.add_argument(
        "--connect-mode",
        choices=("halt", "pre-reset", "under-reset", "attach"),
        default="halt",
        help="pyOCD connect mode (default: halt; use under-reset if target is stuck)",
    )
    parser.add_argument("--probe", default=None, help="optional probe unique ID / serial")
    args = parser.parse_args()

    elf = os.path.abspath(args.firmware)
    if not os.path.isfile(elf):
        print(f"ERROR: firmware not found: {elf}")
        return 2

    try:
        return flash(elf, args.freq, args.connect_mode, args.probe)
    except Exception as exc:  # noqa: BLE001 - report probe/flash errors plainly
        print(f"ERROR: {type(exc).__name__}: {exc}")
        if os.environ.get("FLASH_DEBUG"):
            traceback.print_exc()
        return 1


if __name__ == "__main__":
    sys.exit(main())
