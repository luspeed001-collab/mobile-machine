"""Calibrate the four steering zeros through the board's USB serial port.

Put all wheels exactly straight, keep the permit switch off, then run:
    python tools/steer_calibrate.py --port COM5
The command stages four fresh CAN positions, saves them to MCU flash and reads
the record back. It never writes Pr0.15 or any drive parameter.
"""
import argparse
import re
import sys
import time

try:
    import serial
except ImportError as exc:
    raise SystemExit("pyserial is required: python -m pip install pyserial") from exc


def exchange(port, command, timeout=2.0):
    port.reset_input_buffer()
    port.write((command + "\r\n").encode("ascii"))
    deadline = time.monotonic() + timeout
    lines = []
    while time.monotonic() < deadline:
        raw = port.readline()
        if raw:
            line = raw.decode("ascii", errors="replace").strip()
            if line:
                lines.append(line)
                if line.startswith(("OK ", "ERR ", "ZERO ", "LIVE ", "STAGED ", "JOG3 ")):
                    break
    if not lines:
        raise RuntimeError(f"no reply to {command!r}")
    print("\n".join(lines))
    if any(line.startswith("ERR ") for line in lines):
        raise RuntimeError(lines[-1])
    return lines


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--port", required=True, help="board USB serial port, for example COM5")
    parser.add_argument("--baud", type=int, default=115200)
    parser.add_argument("--show", action="store_true", help="only show live and saved positions")
    parser.add_argument("--jog3", action="store_true", help="interactively jog left-rear node 3, one wheel degree per command")
    args = parser.parse_args()
    with serial.Serial(args.port, args.baud, timeout=0.15, write_timeout=1) as port:
        time.sleep(0.2)
        exchange(port, "STEER READ")
        if args.jog3:
            print("Node 3 maintenance: + / - = one wheel degree, s = stop, c = calibrate and save, q = quit")
            while True:
                choice = input("jog3> ").strip().lower()
                if choice in ("+", "-"):
                    exchange(port, "STEER JOG3 " + choice, timeout=4.0)
                    time.sleep(0.5)
                    exchange(port, "STEER JOG3 STATUS")
                elif choice == "s":
                    exchange(port, "STEER JOG3 STOP", timeout=4.0)
                elif choice == "c":
                    exchange(port, "STEER JOG3 STOP", timeout=4.0)
                    time.sleep(2.0)
                    staged = exchange(port, "STEER CALIBRATE")
                    if len(re.findall(r"N[1-4]=-?\d+", " ".join(staged))) != 4:
                        raise RuntimeError("firmware did not return four staged positions")
                    exchange(port, "STEER SAVE", timeout=4.0)
                    exchange(port, "STEER SHOW")
                    return
                elif choice == "q":
                    try:
                        exchange(port, "STEER JOG3 STOP", timeout=4.0)
                    except RuntimeError:
                        pass
                    return
                else:
                    print("Use +, -, s, c or q")
            return
        if not args.show:
            staged = exchange(port, "STEER CALIBRATE")
            text = " ".join(staged)
            if len(re.findall(r"N[1-4]=-?\d+", text)) != 4:
                raise RuntimeError("firmware did not return four staged positions")
            exchange(port, "STEER SAVE", timeout=4.0)
        exchange(port, "STEER SHOW")


if __name__ == "__main__":
    try:
        main()
    except (OSError, RuntimeError, serial.SerialException) as exc:
        print(f"ERROR: {exc}", file=sys.stderr)
        raise SystemExit(1)
