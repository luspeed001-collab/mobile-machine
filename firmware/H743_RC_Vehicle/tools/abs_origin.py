"""Probe or establish all four steering drives' multiturm absolute origins."""
from pathlib import Path
import argparse, re, subprocess, time

ROOT = Path(__file__).resolve().parents[1]
MAP = ROOT / "MDK-ARM" / "RC_Vehicle.map"
PYOCD = Path.home() / ".vscode/extensions/arm.vscode-cmsis-debugger-1.10.1-win32-x64/tools/pyocd/pyocd.exe"
PROBE, TARGET, KEY = "ATK-03262021", "stm32h743xx", 0x4142534F


def address():
    text = MAP.read_text(encoding="utf-8", errors="replace")
    match = re.search(r"^\s*g_abs_origin\s+(0x[0-9a-fA-F]+)\s+Data\b", text, re.M)
    if not match:
        raise SystemExit("g_abs_origin is missing from the current map")
    return int(match.group(1), 16)


def commander(*commands):
    done = subprocess.run([str(PYOCD), "commander", "-t", TARGET, "-u", PROBE,
                           "-O", "connect_mode=attach"],
                          input="\n".join((*commands, "exit", "")), text=True,
                          capture_output=True, timeout=20)
    if done.returncode:
        raise RuntimeError((done.stdout + done.stderr).strip())
    return done.stdout + done.stderr


def read(addr, count=40):
    output = commander(f"read32 {addr:#x} {count * 4}")
    values = []
    for line in output.splitlines():
        if re.search(r"\b[0-9a-fA-F]{8}:", line):
            values += [int(x, 16) for x in re.findall(r"\b[0-9a-fA-F]{8}\b",
                       line.split(":", 1)[1].split("|", 1)[0])]
    if len(values) < count:
        raise RuntimeError("mailbox read failed")
    return values[:count]


def signed(value):
    return value if value < 0x80000000 else value - 0x100000000


def show(v):
    print(f"ack={v[3]} result={v[4]:#x} active={v[5]} node={v[6]} step={v[7]}")
    for i in range(4):
        print(f"node {i+1}: before mode={v[8+i]} fault={v[12+i]:#x} status={v[16+i]:#x} "
              f"pos={signed(v[20+i])} vel={signed(v[24+i])}; final mode={v[28+i]} "
              f"fault={v[32+i]:#x} pos={signed(v[36+i])} vel={signed(v[40+i]) if len(v)>43 else 0}")


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("command", choices=("probe", "commit", "status"))
    parser.add_argument("--node", type=int, choices=range(1, 5),
                        help="with commit, establish only this steering node's origin")
    args = parser.parse_args()
    if args.node and args.command != "commit":
        parser.error("--node is valid only with commit")
    addr = address()
    before = read(addr, 44)
    if args.command == "status":
        show(before); return
    command = 1 if args.command == "probe" else (args.node + 2 if args.node else 2)
    sequence = max(before[2], before[3]) + 1
    key = KEY ^ sequence ^ command
    commander(f"write32 {addr:#x} {command}", f"write32 {addr+4:#x} {key:#x}",
              f"write32 {addr+8:#x} {sequence:#x}")
    deadline = time.monotonic() + (8 if command == 1 else 30)
    while time.monotonic() < deadline:
        time.sleep(.2)
        current = read(addr, 44)
        if current[3] == sequence and current[5] == 0:
            show(current)
            raise SystemExit(0 if current[4] == 0 else 2)
    show(read(addr, 44))
    raise SystemExit("operation timed out")


if __name__ == "__main__":
    main()
