"""Read or configure the running vehicle firmware through the debug probe.

The probe attaches without halting the board. Examples:
    python tools\\vehicle_monitor.py                  one snapshot
    python tools\\vehicle_monitor.py --watch 30       thirty snapshots
    python tools\\vehicle_monitor.py --set hub_rpm=15 axis_mask=5
    python tools\\vehicle_monitor.py --home-offset 1=134.8 3=135.2   sensor to straight ahead, wheel degrees
Configuration is accepted only while the firmware waits for the permit switch
(state 0 or 1) and is lost when the board resets. The board must run the build
whose RC_Vehicle.axf lies in MDK-ARM\\Objects.
"""
from pathlib import Path
import argparse
import os
import re
import struct
import subprocess
import sys
import time

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / "tmp" / "homing_test_deps"))
from elftools.elf.elffile import ELFFile

ELF = Path(__file__).resolve().parents[1] / "MDK-ARM" / "Objects" / "RC_Vehicle.axf"
SOURCE = Path(__file__).resolve().parents[1] / "Bsp" / "Src" / "rc_vehicle.c"
PYOCD = ROOT / "tmp" / "dap_deps" / "bin" / "pyocd.exe"
PROBE = "ATK-03262021"
STATES = {0: "wait stop+centre", 1: "wait permit", 2: "preflight", 3: "FINDING CENTRE", 4: "RUN",
          5: "stopping", 6: "LOCKED"}
ERRORS = {0: "-", 1: "RC signal lost", 2: "bad configuration", 3: "CAN bus", 4: "SDO timeout",
          5: "SDO error", 6: "no usable axis", 7: "preflight timeout", 8: "drive fault",
          9: "axis lost enable", 10: "limit input", 11: "position envelope", 12: "overspeed",
          13: "set-point not acknowledged", 14: "move timeout", 15: "following error",
          16: "drive restarted", 17: "stop sequence failed", 18: "enable sequence failed",
          19: "centre finding failed", 20: "wheel drive"}
HOMING = {0: "-", 1: "leaving sensor", 2: "running to sensor", 3: "stopped on sensor", 4: "approaching sensor",
          5: "stepping off sensor", 6: "returning to centre"}
HUB_STATES = {0: "off", 1: "waiting for steering and resting sticks", 2: "preflight", 3: "enabling", 4: "RUN",
              5: "stopping", 6: "LEFT OUT", 7: "LOCKED"}
SPIN = {0: "-", 1: "steering into the X", 2: "TURNING ON THE SPOT", 3: "wheels stopping",
        4: "steering back to straight ahead"}
HUB_ERRORS = {0: "-", 1: "no reply", 2: "SDO error", 3: "unexpected value", 4: "speed feedback too high",
              5: "did not release", 6: "steering not complete"}
PHASES = {0: "off", 1: "preflight", 2: "run", 3: "stopping", 4: "EXCLUDED"}
REASONS = {0: "-", 1: "no reply", 2: "SDO error", 3: "2001 not 8 (not CANopen control)",
           4: "foreign heartbeat consumer", 5: "stayed enabled", 6: "NMT not operational",
           7: "alarm not cleared", 8: "limit input active", 9: "parameter differs",
           10: "read-back differs", 11: "outside stored centre range",
           12: "on end sensor, clear direction unknown"}
CONFIG = ("range_units", "speed_units", "axis_mask", "invert_mask", "hold", "end_positive_mask", "home_mask",
          "home_speed_units", "home_travel_units", "home_offset_1", "home_offset_2", "home_offset_3",
          "home_offset_4", "hub_on", "hub_rpm", "home_span_units", "spin_units", "spin_rpm", "accel_units",
          "hub_accel", "hub_decel", "car", "steer_ff")
LIMITS = {"range_units": (20, 125000), "speed_units": (50, 750000), "axis_mask": (0, 15),
          "invert_mask": (0, 15), "hold": (0, 1), "end_positive_mask": (0, 15), "home_mask": (0, 15),
          "home_speed_units": (50, 25000), "home_travel_units": (1389, 500000),
          "home_offset_1": (1389, 500000), "home_offset_2": (1389, 500000),
          "home_offset_3": (1389, 500000), "home_offset_4": (1389, 500000), "hub_on": (0, 1),
          "hub_rpm": (1, 300), "home_span_units": (1389, 500000), "spin_units": (0, 125000),
          "spin_rpm": (1, 300), "accel_units": (13889, 1875000), "hub_accel": (10, 600), "hub_decel": (50, 600),
          "car": (0, 1), "steer_ff": (-2000, 2000)}
GEAR = 50  # actual steering gearbox ratio; gearbox output to steering shaft is 1:1
UNITS_PER_WHEEL_DEGREE = GEAR * 10000 / 360
AXIS_WORDS = 38
BLOCKS = (("g_rc", 32), ("g_steer_cfg", 4 * len(CONFIG)), ("g_steer", 4 * (20 + len(CONFIG))),
          ("g_axis", 4 * 4 * AXIS_WORDS), ("g_hub", 96))


def built_version():
    match = re.search(r"#define FIRMWARE_VERSION (\d+)U", SOURCE.read_text(encoding="utf-8"))
    return int(match.group(1))


def symbols():
    with ELF.open("rb") as file:
        table = ELFFile(file).get_section_by_name(".symtab")
        return {name: table.get_symbol_by_name(name)[0]["st_value"] for name, _ in BLOCKS}


def commander(commands):
    args = [str(PYOCD), "commander", "-u", PROBE, "-t", "stm32h743xx", "-M", "attach", "-W"]
    for command in commands:
        args += ["-c", command]
    env = dict(os.environ, PYTHONPATH=str(ROOT / "tmp" / "dap_deps"))
    done = subprocess.run(args, capture_output=True, text=True, errors="replace", env=env)
    if done.returncode:
        raise SystemExit((done.stdout + done.stderr).strip() or "probe command failed")
    return done.stdout


def parse(text):
    memory = {}
    for line in text.splitlines():
        match = re.match(r"^([0-9a-f]{8}):\s+((?:[0-9a-f]{8}\s+)+)", line)
        if match:
            base = int(match.group(1), 16)
            for i, word in enumerate(match.group(2).split()):
                memory[base + 4 * i] = int(word, 16)
    return memory


def snapshot(address):
    memory = parse(commander(f"read32 {address[name]:#x} {size}" for name, size in BLOCKS))
    data = {}
    for name, size in BLOCKS:
        try:
            data[name] = [memory[address[name] + offset] for offset in range(0, size, 4)]
        except KeyError:
            raise SystemExit(f"incomplete read of {name}")
    return data


def signed(value):
    return struct.unpack("<i", struct.pack("<I", value))[0]


def show(data):
    rc, cfg, st, axes, hub = data["g_rc"], data["g_steer_cfg"], data["g_steer"], data["g_axis"], data["g_hub"]
    tail = 8 + len(CONFIG)  # arm_count, stop_count, sdo_timeouts, unexpected, lock_ms, end_node, end_stops
    print(f"{time.strftime('%H:%M:%S')} RC frames={rc[0]} bad={rc[2]} uart_err={rc[3]} "
          f"CH1={rc[4] & 0xFFFF} CH3={rc[4] >> 16} CH4={rc[6] & 0xFFFF} SWA={rc[5] & 0xFFFF} CH6={rc[5] >> 16}")
    if st[3] != built_version():
        print(f"  WARNING: board reports version {st[3]}, this build is {built_version()}; the values below are not valid")
    print(f"  state={st[0]} ({STATES.get(st[0], '?')}) error={st[1]} ({ERRORS.get(st[1], '?')}) "
          f"node={st[2]} version={st[3]} ready={st[4]:04b} excluded={st[5]:04b} heartbeat={st[6]} "
          f"demand={signed(st[7])} arms={st[tail]} stops={st[tail + 1]} sdo_timeouts={st[tail + 2]} "
          f"unexpected={st[tail + 3]} end_stops={st[tail + 6]} last_end_node={st[tail + 5]}")
    # What the last operator stop and the last lock interrupted.
    if st[tail + 1] or st[0] == 5:
        print(f"  last stop: from state {st[tail + 8]} ({STATES.get(st[tail + 8], '?')}) with SWA reading {st[tail + 9]}")
    if st[0] == 6:
        age = "no frame yet" if st[tail + 11] == 0xFFFFFFFF else f"{st[tail + 11]}ms"
        print(f"  LOCKED from state {st[tail + 10]} ({STATES.get(st[tail + 10], '?')}) at {st[tail + 4]}ms after power-up, "
              f"last good RC frame {age} before")
    print(f"  ramps: steering accel={cfg[18]} ({cfg[18] / UNITS_PER_WHEEL_DEGREE:.0f} wheel deg/s2) "
          f"wheels speeding up={signed(cfg[19])}rpm/s slowing down={signed(cfg[20])}rpm/s")
    # In crab mode demand is the common wheel direction in steering units.
    car_now = st[8 + 21]
    crab_angle = signed(st[7]) / UNITS_PER_WHEEL_DEGREE
    print(f"  crab mode: setting={cfg[21]} | armed with: {car_now}"
          + (f" | common wheel angle={crab_angle:+.1f}deg" if car_now and st[0] == 4 else "")
          + " | wheel targets rpm " + " ".join(f"{name}={signed(hub[20 + i]):+d}"
                                                for i, name in enumerate(("RF", "RR", "LR", "LF"))))
    print(f"  config now: range={signed(cfg[0])} ({signed(cfg[0]) / UNITS_PER_WHEEL_DEGREE:.2f} wheel deg) "
          f"speed={cfg[1]} ({cfg[1] / UNITS_PER_WHEEL_DEGREE:.2f} wheel deg/s) axis_mask={cfg[2]:04b} "
          f"invert={cfg[3]:04b} hold={cfg[4]} end_positive={cfg[5]:04b} | armed with: range={signed(st[8])} speed={st[9]} "
          f"axis_mask={st[10]:04b} invert={st[11]:04b} hold={st[12]}")
    print(f"  centre finding: home_mask={cfg[6]:04b} speed={cfg[7]} ({cfg[7] / UNITS_PER_WHEEL_DEGREE:.2f} wheel deg/s) "
          f"travel={signed(cfg[8]) / UNITS_PER_WHEEL_DEGREE:.1f}deg sensor->straight nodes 1..4: "
          + " ".join(f"{signed(value) / UNITS_PER_WHEEL_DEGREE:.2f}" for value in cfg[9:13])
          + f" deg | furthest from sensor={signed(cfg[15]) / UNITS_PER_WHEEL_DEGREE:.1f}deg"
          + f" | armed with: home_mask={st[14]:04b}")
    # Wheel speeds as the wheel turns, forwards positive: the right-hand channels are reversed.
    wheels = (("RF", -signed(hub[14])), ("LF", signed(hub[15])), ("LR", signed(hub[16])), ("RR", -signed(hub[17])))
    print(f"  turning on the spot: X angle={signed(cfg[16]) / UNITS_PER_WHEEL_DEGREE:.1f}deg speed={signed(cfg[17])}rpm "
          f"| now: {SPIN.get(st[tail + 7], '?')}")
    print(f"  wheels: hub_on={cfg[13]} hub_rpm={signed(cfg[14])} | state={hub[0]} ({HUB_STATES.get(hub[0], '?')}) "
          f"error={hub[1]} ({HUB_ERRORS.get(hub[1], '?')}) node={hub[2]} step={hub[3]} sticks_released={hub[6]} "
          f"cycles={hub[7]} command left={signed(hub[8]):+d} right={signed(hub[9]):+d} rpm | "
          f"node 5 status={hub[10]:#010x} fault={hub[12]:#x} node 6 status={hub[11]:#010x} fault={hub[13]:#x} | "
          "feedback rpm " + " ".join(f"{name}={value / 10:+.1f}" for name, value in wheels)
          + f" | last_reply={hub[5]:#x} abort={hub[4]:#x}")
    for node in range(1, 5):
        a = axes[AXIS_WORDS * (node - 1):AXIS_WORDS * node]
        position, base = signed(a[7]), signed(a[9])
        line = (f"  node {node}: {PHASES.get(a[0], '?')} step={a[1]} reason={a[2]} ({REASONS.get(a[2], '?')}) "
                f"status={a[3]:#06x} fault={a[4]:#06x} inputs={a[5]:#010x} nmt={a[6]} "
                f"pos={position} wheel_offset={(position - base) * 360 / 131072 / GEAR:+.3f}deg "
                f"wheel_cmd={signed(a[10]) * 360 / 10000 / GEAR:+.3f}deg vel={signed(a[8])} moves={a[12]} "
                f"start_status={a[13]:#06x} start_fault={a[14]:#06x} resets={a[15]}")
        # Edge positions are only meaningful once this arming has seen an edge.
        on_at = f"{(signed(a[23]) - base) * 360 / 131072 / GEAR:+.2f}deg" if a[22] and a[23] else "n/a"
        off_at = f"{(signed(a[24]) - base) * 360 / 131072 / GEAR:+.2f}deg" if a[22] and a[24] else "n/a"
        line += (f" | sensor={a[21]} edges={a[22]} on_at={on_at} off_at={off_at} "
                 f"end_known={a[25]} end_dir={signed(a[26])} end_at={signed(a[27]) * 360 / 10000 / GEAR:+.2f}deg"
                 f" far_at={signed(a[32]) * 360 / 10000 / GEAR:+.2f}deg"
                 f" | centre: {HOMING.get(a[28], '?')} homed={a[29]}")
        if a[30]:
            # The run towards the sensor: longest time without a sensor reading, and where it stopped.
            line += f" run: sensor_gap={a[30]}ms stopped_at={(signed(a[31]) - base) * 360 / 131072 / GEAR:+.2f}deg"
        if a[29]:
            # What the offset would have to be for the wheel's present position to be the centre.
            here = signed(st[17 + node - 1]) / UNITS_PER_WHEEL_DEGREE - (position - base) * 360 / 131072 / GEAR
            line += f" sensor->here={here:.2f}deg"
        if st[0] == 6:
            # Kept from the moment of the lock; the values above are still being refreshed.
            line += (f" | AT LOCK: wheel_offset={(signed(a[33]) - base) * 360 / 131072 / GEAR:+.3f}deg "
                     f"move_target={(signed(a[34]) - base) * 360 / 131072 / GEAR:+.3f}deg vel={signed(a[35])} "
                     f"status={a[36]:#06x} fault={a[37]:#06x}")
        if a[16]:
            line += (f" | object {a[16]:#06x}:{a[17]} read {a[18]:#x} expected {a[19]:#x}"
                     f" abort={a[20]:#x}")
        print(line)


def configure(address, pairs):
    values = {}
    for pair in pairs:
        name, _, text = pair.partition("=")
        if name not in CONFIG or not text:
            raise SystemExit(f"unknown setting {pair!r}; use {', '.join(CONFIG)}")
        value = int(text, 0)
        low, high = LIMITS[name]
        if not low <= value <= high:
            raise SystemExit(f"{name} must be {low}..{high}")
        values[name] = value
    status = snapshot(address)["g_steer"]
    state = status[0]
    if status[3] != built_version():
        raise SystemExit(f"board reports version {status[3]}, this build is {built_version()}; nothing written")
    if state not in (0, 1):
        raise SystemExit(f"state is {state}; change settings only while waiting for the permit switch")
    commander(f"write32 {address['g_steer_cfg'] + 4 * CONFIG.index(name):#x} {value:#x}"
              for name, value in values.items())


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--watch", type=int, default=1, metavar="N", help="number of snapshots")
    parser.add_argument("--set", nargs="+", default=[], metavar="NAME=VALUE")
    parser.add_argument("--wheel-range", type=float, metavar="DEG",
                        help="full-stick wheel angle each way, converted with the 100:1 ratio")
    parser.add_argument("--wheel-speed", type=float, metavar="DEG_PER_S", help="wheel speed")
    parser.add_argument("--home-offset", nargs="+", default=[], metavar="NODE=DEG",
                        help="wheel angle from the end sensor to straight ahead for a node")
    parser.add_argument("--home-speed", type=float, metavar="DEG_PER_S", help="wheel speed while seeking the sensor")
    parser.add_argument("--home-travel", type=float, metavar="DEG", help="furthest search for the sensor")
    parser.add_argument("--home-span", type=float, metavar="DEG", help="furthest any axis may go from its sensor")
    parser.add_argument("--wheel-accel", type=float, metavar="DEG_PER_S2", help="steering acceleration at the wheel")
    options = parser.parse_args()
    for pair in options.home_offset:
        node, _, degrees = pair.partition("=")
        if node not in ("1", "2", "3", "4") or not degrees:
            raise SystemExit(f"bad --home-offset {pair!r}; use NODE=DEG with node 1..4")
        options.set.append(f"home_offset_{node}={round(float(degrees) * UNITS_PER_WHEEL_DEGREE)}")
    if options.home_speed is not None:
        options.set.append(f"home_speed_units={round(options.home_speed * UNITS_PER_WHEEL_DEGREE)}")
    if options.home_span is not None:
        options.set.append(f"home_span_units={round(options.home_span * UNITS_PER_WHEEL_DEGREE)}")
    if options.home_travel is not None:
        options.set.append(f"home_travel_units={round(options.home_travel * UNITS_PER_WHEEL_DEGREE)}")
    if options.wheel_range is not None:
        options.set.append(f"range_units={round(options.wheel_range * UNITS_PER_WHEEL_DEGREE)}")
    if options.wheel_speed is not None:
        options.set.append(f"speed_units={round(options.wheel_speed * UNITS_PER_WHEEL_DEGREE)}")
    if options.wheel_accel is not None:
        options.set.append(f"accel_units={round(options.wheel_accel * UNITS_PER_WHEEL_DEGREE)}")
    address = symbols()
    if options.set:
        configure(address, options.set)
    for i in range(options.watch):
        try:
            show(snapshot(address))
        except SystemExit as failure:
            # One failed probe read must not end a long recording.
            if options.watch == 1:
                raise
            print(f"{time.strftime('%H:%M:%S')} READ FAILED: {str(failure).splitlines()[-1] if str(failure) else 'probe'}")
        if i + 1 < options.watch:
            time.sleep(0.5)


if __name__ == "__main__":
    main()
