"""Inspect debug connectivity and interact with the F411 UART bench console."""
import argparse
from pathlib import Path
import subprocess
import sys
import threading
import time

import serial
from serial.tools import list_ports


DIAGNOSTIC_COMMANDS = ("imu_status", "status", "stream off", "stream on")


def print_ports(ports):
    if not ports:
        print("No Windows COM ports found.")
    for port in ports:
        print(f"{port.device}: {port.description} [{port.hwid}]")


def default_usb_port(ports):
    usb_ports = [p.device for p in ports if "USB" in (p.hwid or "").upper()]
    return usb_ports[0] if len(usb_ports) == 1 else None


def list_probes():
    print("\npyOCD probe discovery:", flush=True)
    try:
        result = subprocess.run(
            [sys.executable, "-m", "pyocd", "list", "--probes"],
            check=False,
            timeout=25,
        )
    except subprocess.TimeoutExpired:
        print("Probe discovery timed out.")
        return 1
    return result.returncode


def check_swd(speed_khz):
    config = Path(__file__).resolve().parents[1] / "cmake" / "daplink-linkcheck.cfg"
    try:
        return subprocess.run(
            ["openocd", "-f", str(config), "-c", f"adapter speed {speed_khz}",
             "-c", "init", "-c", "linkcheck.dap dpreg 0", "-c", "shutdown"],
            check=False,
            timeout=15,
        ).returncode
    except FileNotFoundError:
        print("OpenOCD is not on PATH.", file=sys.stderr)
    except subprocess.TimeoutExpired:
        print("SWD link check timed out.", file=sys.stderr)
    return 1


def listen(port, command=None):
    if command is None:
        print(f"Listening on {port} at 115200 8N1. Press Ctrl+C to stop.", flush=True)
    else:
        print(f"Querying {port} at 115200 8N1 (2 s window)...", flush=True)
    got_data = False
    try:
        with serial.Serial(baudrate=115200, timeout=0.25, write_timeout=0.5) as uart:
            uart.dtr = False
            uart.rts = False
            uart.port = port
            uart.open()
            deadline = None
            if command is not None:
                time.sleep(0.05)
                uart.reset_input_buffer()
                print(f"> {command}", flush=True)
                uart.write((command + "\n").encode("ascii"))
                uart.flush()
                deadline = time.monotonic() + 2.0
            while deadline is None or time.monotonic() < deadline:
                data = uart.read(uart.in_waiting or 1)
                if data:
                    got_data = True
                    sys.stdout.write(data.decode("ascii", errors="replace"))
                    sys.stdout.flush()
            if command is not None and not got_data:
                print("No UART data received within 2 seconds.", file=sys.stderr)
                return 1
    except KeyboardInterrupt:
        print("\nUART listener stopped.")
    except (serial.SerialException, OSError) as error:
        print(f"Could not read {port}: {error}", file=sys.stderr)
        return 1
    return 0


def interactive_console(port):
    print(
        f"Connected to {port} at 115200 8N1. Type commands (help, status, imu_status, "
        "imu_cal, att_reset, stream off/on, cam_status); type quit or Ctrl+C to exit.",
        flush=True,
    )
    stop_event = threading.Event()
    rx_error = []
    try:
        with serial.Serial(baudrate=115200, timeout=0.1, write_timeout=0.5) as uart:
            uart.dtr = False
            uart.rts = False
            uart.port = port
            uart.open()
            time.sleep(0.05)
            uart.reset_input_buffer()

            def reader():
                try:
                    while not stop_event.is_set():
                        data = uart.read(uart.in_waiting or 1)
                        if data:
                            sys.stdout.write(data.decode("ascii", errors="replace"))
                            sys.stdout.flush()
                except (serial.SerialException, OSError) as exc:
                    if not stop_event.is_set():
                        rx_error.append(exc)
                        stop_event.set()

            rx_thread = threading.Thread(target=reader, daemon=True)
            rx_thread.start()
            try:
                while not stop_event.is_set():
                    line = input()
                    cmd = line.strip()
                    if cmd.lower() in ("quit", "exit"):
                        break
                    if not cmd:
                        continue
                    uart.write((cmd + "\n").encode("ascii", errors="ignore"))
                    uart.flush()
            except (EOFError, KeyboardInterrupt):
                pass
            finally:
                stop_event.set()
                rx_thread.join(timeout=0.5)
    except (serial.SerialException, OSError) as error:
        print(f"Could not open {port}: {error}", file=sys.stderr)
        return 1
    if rx_error:
        print(f"\nUART disconnected: {rx_error[0]}", file=sys.stderr)
        return 1
    print("\nUART console closed.")
    return 0


def select_port(ports, explicit_port):
    if not ports:
        print_ports(ports)
        return None
    if explicit_port is None:
        print_ports(ports)
        suggested = default_usb_port(ports)
        prompt = (
            f"COM port [{suggested}] (Enter for {suggested}, q to cancel): "
            if suggested
            else "COM port to open (blank to cancel): "
        )
        try:
            chosen = input(prompt).strip()
        except (EOFError, KeyboardInterrupt):
            return ""
        if chosen.lower() == "q":
            return ""
        port = chosen if chosen else (suggested or "")
        if not port:
            return ""
    else:
        port = explicit_port.strip()
    available = {item.device.upper(): item.device for item in ports}
    if port.upper() not in available:
        print(f"{port} is not in the Windows COM port list.", file=sys.stderr)
        return None
    return available[port.upper()]


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    mode = parser.add_mutually_exclusive_group()
    mode.add_argument("--listen", action="store_true", help="passively monitor a COM port")
    mode.add_argument("--console", action="store_true", help="open interactive TX/RX UART console")
    mode.add_argument("--query", choices=DIAGNOSTIC_COMMANDS, help="send one diagnostic command")
    mode.add_argument("--swd-check", action="store_true", help="check the USB CMSIS-DAP SWD link")
    parser.add_argument("--port", help="COM port for --listen, --console, or --query")
    parser.add_argument("--swd-khz", type=int, help="SWD link-check clock, default 50")
    args = parser.parse_args()
    if args.swd_khz is not None and (not args.swd_check or args.swd_khz < 1):
        parser.error("--swd-khz requires --swd-check and a positive clock")
    if args.port is not None and not (args.listen or args.console or args.query):
        parser.error("--port requires --listen, --console, or --query")
    if args.swd_check:
        return check_swd(args.swd_khz or 50)

    ports = sorted(list_ports.comports())
    if not args.listen and not args.console and not args.query:
        print_ports(ports)
        return list_probes()

    port = select_port(ports, args.port)
    if port is None:
        return 1
    if port == "":
        return 0
    if args.console:
        return interactive_console(port)
    return listen(port, args.query)


if __name__ == "__main__":
    sys.exit(main())
