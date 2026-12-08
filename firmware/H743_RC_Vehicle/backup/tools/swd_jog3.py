"""Safely request a one-degree left-rear steering jog through the SWD probe."""
from __future__ import annotations

import argparse
from pathlib import Path
import re
import subprocess
import time

ROOT = Path(__file__).resolve().parents[1]
MAP = ROOT / "MDK-ARM" / "RC_Vehicle.map"
PYOCD = Path.home() / ".vscode/extensions/arm.vscode-cmsis-debugger-1.10.1-win32-x64/tools/pyocd/pyocd.exe"
PROBE = "ATK-03262021"
TARGET = "stm32h743xx"
KEY = 0x4A334D42


def symbol_address(name: str) -> int:
    text = MAP.read_text(encoding="utf-8", errors="replace")
    match = re.search(rf"^\s*{re.escape(name)}\s+(0x[0-9a-fA-F]+)\s+Data\b", text, re.MULTILINE)
    if not match:
        raise RuntimeError(f"symbol {name} not found in {MAP}")
    return int(match.group(1), 16)


def commander(*commands: str) -> str:
    if not PYOCD.exists():
        raise RuntimeError(f"pyOCD not found: {PYOCD}")
    payload = "\n".join((*commands, "exit", ""))
    done = subprocess.run(
        [str(PYOCD), "commander", "-t", TARGET, "-u", PROBE,
         "-O", "connect_mode=attach"],
        input=payload, text=True, capture_output=True, timeout=20,
    )
    if done.returncode:
        raise RuntimeError((done.stdout + done.stderr).strip())
    return done.stdout + done.stderr


def read_words(address: int, count: int) -> list[int]:
    output = commander(f"read32 {address:#x} {count * 4}")
    values = []
    for line in output.splitlines():
        if re.search(r"\b[0-9a-fA-F]{8}:", line):
            values.extend(int(word, 16) for word in
                          re.findall(r"\b[0-9a-fA-F]{8}\b", line.split(":", 1)[1].split("|", 1)[0]))
    if len(values) < count:
        raise RuntimeError(f"could not parse mailbox: {output}")
    return values[:count]


def main() -> int:
    parser = argparse.ArgumentParser()
    parser.add_argument("command", choices=("+", "-", "stop", "remote", "save", "status"))
    args = parser.parse_args()
    address = symbol_address("g_swd_jog3")
    before = read_words(address, 8)
    if args.command == "status":
        print(f"request={before[2]} ack={before[3]} result={before[4]} "
              f"position={before[5] if before[5] < 0x80000000 else before[5]-0x100000000} "
              f"active={before[6]} state={before[7]}")
        return 0

    command = {"+": 1, "-": -1, "stop": 0, "save": 2, "remote": 3}[args.command]
    sequence = (max(before[2], before[3]) + 1) & 0xFFFFFFFF or 1
    key = KEY ^ sequence ^ (command & 0xFFFFFFFF)
    # Command and key first; request_sequence is the atomic commit word.
    commander(f"write32 {address:#x} {command & 0xFFFFFFFF:#x}",
              f"write32 {address + 4:#x} {key:#x}",
              f"write32 {address + 8:#x} {sequence:#x}")
    deadline = time.monotonic() + 2.0
    while time.monotonic() < deadline:
        time.sleep(0.05)
        after = read_words(address, 8)
        if after[3] == sequence:
            position = after[5] if after[5] < 0x80000000 else after[5] - 0x100000000
            print(f"ack={after[3]} result={after[4]} position={position} "
                  f"active={after[6]} state={after[7]}")
            return 0 if after[4] == 0 else 2
    raise RuntimeError("firmware did not acknowledge the SWD request")


if __name__ == "__main__":
    raise SystemExit(main())
