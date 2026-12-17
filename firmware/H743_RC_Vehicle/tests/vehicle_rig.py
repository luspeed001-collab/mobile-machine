"""Run the compiled vehicle firmware against simulated iBUS, four 2LD2-CAN
steering drives and two ZLAC8015D wheel drives.

The drive models follow the objects and statusword values recorded from the
bench axis and from the vehicle. A logic check only: no CAN hardware, motor or
mechanism.
"""
from pathlib import Path
import struct
import sys
import zlib

# Optional local packages for the original bench workspace and its Git checkout.
project = Path(__file__).resolve().parents[1]
workspace = project.parents[2] if project.parent.name == "firmware" else project.parent
deps = workspace / "tmp" / "homing_test_deps"
if deps.is_dir():
    sys.path.append(str(deps))
from elftools.elf.elffile import ELFFile
from unicorn import Uc, UC_ARCH_ARM, UC_HOOK_CODE, UC_MODE_MCLASS, UC_MODE_THUMB
from unicorn.arm_const import UC_ARM_REG_LR, UC_ARM_REG_PC, UC_ARM_REG_R0
from unicorn.arm_const import UC_ARM_REG_R1, UC_ARM_REG_R2, UC_ARM_REG_R3, UC_ARM_REG_SP
from unicorn.arm_const import UC_ARM_REG_C1_C0_2, UC_ARM_REG_FPEXC

ELF = Path(__file__).resolve().parents[1] / "MDK-ARM" / "Objects" / "RC_Vehicle.axf"
CONFIG = ("range_units speed_units axis_mask invert_mask hold end_positive_mask home_mask "
          "home_speed_units home_travel_units home_offset_1 home_offset_2 home_offset_3 home_offset_4 "
          "hub_on hub_rpm home_span_units spin_units spin_rpm accel_units hub_accel hub_decel car steer_ff").split()
STATUS = ("state error error_node version ready_mask excluded_mask heartbeat_on demand_units".split() + CONFIG +
          "arm_count stop_count sdo_timeouts unexpected lock_ms end_node end_stops spin "
          "stop_state stop_permit lock_state lock_rc_age".split())
AXIS = ("phase step error statusword fault_code inputs nmt_state position velocity base "
        "command_units last_ms moves startup_statusword startup_fault reset_attempts "
        "fail_index fail_sub fail_value fail_expected abort_code home_active home_edges "
        "home_on_position home_off_position end_known end_dir end_units home_state homed "
        "home_gap_ms home_halt_position far_units lock_position lock_expected lock_velocity "
        "lock_statusword lock_fault").split()
HUB = ("state error error_node step abort_code last_reply released cycles left_rpm right_rpm "
       "status_5 status_6 fault_5 fault_6 speed_5_1 speed_5_2 speed_6_1 speed_6_2 seen_ms_5 seen_ms_6 "
       "wheel_rpm_1 wheel_rpm_2 wheel_rpm_3 wheel_rpm_4").split()
SIGNED = {"demand_units", "range_units", "position", "velocity", "base", "command_units",
          "home_on_position", "home_off_position", "end_dir", "end_units", "home_halt_position", "far_units",
          "left_rpm", "right_rpm", "speed_5_1", "speed_5_2", "speed_6_1", "speed_6_2",
          "wheel_rpm_1", "wheel_rpm_2", "wheel_rpm_3", "wheel_rpm_4", "lock_position", "lock_expected", "lock_velocity"}
CONSUMER = 0x007F01F4
COUNTS_PER_UNIT = 131072 / 10000


class Drive:
    def __init__(self, node):
        self.node = node
        self.obj = {}
        for index, sub, value, width in (
                (0x2001, 0, 8, 2), (0x2008, 0, 0, 4), (0x608F, 1, 131072, 4), (0x608F, 2, 1, 4),
                (0x6091, 1, 1, 4), (0x6091, 2, 1, 4), (0x6092, 1, 10000, 4), (0x6092, 2, 1, 4),
                (0x100C, 0, 0, 2), (0x100D, 0, 0, 1), (0x1016, 1, 0, 4), (0x6040, 0, 0, 2),
                (0x6060, 0, 6, 1), (0x6081, 0, 0, 4), (0x6083, 0, 0, 4), (0x6084, 0, 0, 4),
                (0x6085, 0, 10000000, 4), (0x605A, 0, 2, 2), (0x605D, 0, 1, 2),
                (0x605E, 0, 0, 2), (0x607A, 0, 0, 4)):
            self.obj[index, sub] = (value, width)
        self.obj[0x2015, 0] = (1, 4)
        self.obj[0x1010, 4] = (1, 4)
        self.pos = 50000.0 * node
        self.start = self.pos
        self.demand = self.pos
        self.target = self.pos
        self.speed = 0.0
        self.velocity = 0
        self.direction = 1
        self.state = "off"
        self.nmt = 127
        self.fault_code = 0
        self.mode_display = 0
        self.inputs = 0x1000000
        self.moving = self.stopping = False
        self.reached = True
        self.ack = self.bit4 = False
        self.guard_from = None
        self.last_hb = None
        self.writes = []
        self.max_offset = 0.0
        self.highest = 0.0
        # Fault injection.
        self.answer = True
        self.answer_node = True
        self.abort = set()
        self.drop_once = set()
        self.reset_works = True
        self.set_ack = True
        self.stall = False
        self.jitter = False
        self.overshoot = 0.0
        self.bias = 0.0
        self.relative_to_actual = False
        self.limit_above = None
        self.home_between = None
        self.home_hysteresis = 0.0
        self.home_dead = False
        self.slow_write = {}  # (index, value) -> extra milliseconds before that write is answered
        self.enable_jump = 0.0

    def fault(self, code):
        self.fault_code = code
        self.state = "off"
        self.moving = self.stopping = False
        self.speed = 0.0
        self.velocity = 0

    def statusword(self):
        if self.fault_code:
            return 0x0418 if self.nmt == 5 else 0x0400
        if self.state == "off":
            return 0x0440 if self.nmt == 5 else 0x0400
        if self.state == "ready":
            return 0x0421
        if self.state == "on":
            return 0x0423
        if self.state == "quick":
            return 0x0207
        return 0x0237 | (0x400 if self.reached else 0) | (0x1000 if self.ack else 0)

    def tick(self, now, dt):
        consumer = self.obj[0x1016, 1][0]
        if consumer and self.nmt == 5 and not self.fault_code:
            start = max(x for x in (self.guard_from, self.last_hb) if x is not None)
            if now - start > (consumer & 0xFFFF):
                self.fault(0x8130)
        if self.stopping:
            before = self.speed
            self.speed = max(0.0, before - self.obj[0x6085, 0][0] * dt / 1000)
            self.pos += self.direction * (before + self.speed) / 2 * COUNTS_PER_UNIT * dt / 1000
            self.velocity = int(self.direction * self.speed)
            if self.speed == 0:
                self.stopping = self.moving = False
        elif self.moving and not self.stall:
            remaining = abs(self.target - self.pos) / COUNTS_PER_UNIT
            self.speed = min(self.obj[0x6081, 0][0], self.speed + self.obj[0x6083, 0][0] * dt / 1000,
                             max(1.0, (2 * self.obj[0x6084, 0][0] * remaining) ** 0.5))
            step = min(abs(self.target - self.pos), self.speed * COUNTS_PER_UNIT * dt / 1000)
            self.pos += self.direction * step
            self.velocity = int(self.direction * self.speed)
            if abs(self.target - self.pos) < 0.01:
                self.pos = self.target + self.direction * self.overshoot + self.bias
                self.demand = self.pos if self.relative_to_actual else self.target
                self.speed = 0.0
                self.velocity = 0
                self.moving = False
                self.reached = True
        elif self.jitter and self.state == "enabled":
            self.velocity = 166 if (now // 20) % 2 else -166
        if self.limit_above is not None:
            self.inputs = 0x1000102 if self.pos > self.limit_above else 0x1000000
        if self.home_between is not None:
            low, high = self.home_between
            # Once on, the sensor stays on until the axis has come back by the hysteresis.
            if self.inputs & 4:
                low -= self.home_hysteresis
            on = low <= self.pos - self.start <= high and not self.home_dead
            self.inputs = 0x3000004 if on else 0x3000000

    def nmt_start(self):
        self.nmt = 5

    def write(self, now, index, sub, value, width):
        self.writes.append((index, sub, value))
        if (index, sub) not in self.obj:
            return 0x06020000
        if self.obj[index, sub][1] != width:
            return 0x06070010
        self.obj[index, sub] = (value, width)
        if (index, sub) == (0x2015, 0) and value == 9:
            # The real drive clears the multiturm count and automatically
            # returns from command 9 to its enabled absolute mode.
            self.obj[index, sub] = (1, width)
            self.pos = self.pos % 131072
            self.start = self.pos
            self.demand = self.target = self.pos
            self.fault_code = 0
            return None
        if (index, sub) == (0x1016, 1):
            self.guard_from = now
        if index != 0x6040:
            return None
        if value == 0x80:
            if self.fault_code and self.reset_works:
                self.fault_code = 0
        elif self.fault_code:
            pass
        elif value == 0:
            self.state = "off"
            self.moving = self.stopping = False
            self.speed = 0.0
            self.velocity = 0
        elif value == 6 and self.state in ("off", "on"):
            self.state = "ready"
        elif value == 7 and self.state in ("ready", "enabled"):
            self.state = "on"
        elif value == 0x4F and self.state in ("on", "enabled"):
            if self.state == "on":
                self.pos += self.enable_jump
                self.demand = self.target = self.pos
                self.mode_display = self.obj[0x6060, 0][0]
                self.reached = True
            self.state = "enabled"
            self.bit4 = False
        elif value == 0x5F and self.state == "enabled" and not self.bit4:
            self.bit4 = True
            delta = struct.unpack("<i", struct.pack("<I", self.obj[0x607A, 0][0]))[0]
            self.target = self.demand + delta * COUNTS_PER_UNIT
            self.direction = -1 if self.target < self.pos else 1
            self.speed = 0.0
            self.moving = True
            self.reached = False
            self.ack = self.set_ack
        elif value == 0x0B and self.state == "enabled":
            self.state = "quick"
            self.stopping = self.moving
        return None

    def read(self, index, sub):
        if index == 0x6041:
            return self.statusword(), 2
        if index == 0x603F:
            return self.fault_code, 2
        if index == 0x6061:
            return self.mode_display, 1
        if index == 0x6063:
            return int(self.pos) & 0xFFFFFFFF, 4
        if index == 0x606C:
            return self.velocity & 0xFFFFFFFF, 4
        if index == 0x60FD:
            return self.inputs, 4
        return self.obj.get((index, sub))


class HubDrive:
    """ZLAC8015D as far as the firmware uses it. One value carries both channels:
    sub-index 1 (low half) and 2 (high half)."""
    WIDTH = {(0x6041, 0): 4, (0x603F, 0): 4, (0x606C, 1): 4, (0x606C, 2): 4, (0x60FF, 1): 4,
             (0x60FF, 2): 4, (0x60FF, 3): 4, (0x6071, 1): 2, (0x6071, 2): 2, (0x6061, 0): 1,
             (0x6060, 0): 1, (0x200F, 0): 2, (0x2026, 5): 2, (0x2000, 0): 2, (0x6040, 0): 2}

    def __init__(self, node):
        self.node = node
        self.low = 0x00          # 0x1400 as powered up, 21/23/27 on the way to enabled, 07 quick-stopped
        self.mode = 4
        self.sync = 0
        self.watchdog = 0
        self.fault = 0
        self.target = [0, 0]     # rpm
        self.speed = [0.0, 0.0]  # rpm
        self.rate = 1.5          # rpm per millisecond
        self.writes = []
        self.max_speed = 0.0
        self.released_at = None  # fastest wheel, rpm, when 06 took the drive out of operation
        # Fault injection.
        self.answer = True
        self.abort = set()
        self.no_release = False
        self.lost_stops = 0      # quick stops and zero targets that never reach the drive

    def status(self):
        return (0x1400 | self.low) * 0x10001

    def tick(self, dt):
        for i in (0, 1):
            goal = self.target[i] if self.low == 0x27 else 0
            step = self.rate * dt
            self.speed[i] += max(-step, min(step, goal - self.speed[i]))
            self.max_speed = max(self.max_speed, abs(self.speed[i]))

    def read(self, index, sub):
        if index == 0x6041:
            return self.status()
        if index == 0x603F:
            return self.fault
        if index == 0x606C:
            return int(round(self.speed[sub - 1] * 10)) & 0xFFFFFFFF
        if index == 0x60FF:
            return self.target[sub - 1] & 0xFFFFFFFF
        if index == 0x6071:
            return 0
        if index == 0x6061:
            return self.mode
        if index == 0x200F:
            return self.sync
        if index == 0x2026:
            return 1
        if index == 0x2000:
            return self.watchdog
        raise AssertionError((hex(index), sub))

    def write(self, index, sub, value):
        self.writes.append((index, sub, value))
        if index == 0x2000:
            self.watchdog = value
        elif index == 0x200F:
            assert self.low == 0x21
            self.sync = value
        elif index == 0x6060:
            assert self.low == 0x21
            self.mode = value
        elif index == 0x60FF:
            assert sub == 3
            self.target = list(struct.unpack("<hh", struct.pack("<I", value)))
        elif index == 0x6040:
            if value == 2:
                self.low = 0x07
            elif value == 0x80:
                self.fault = 0
            elif self.low == 0x07 and value == 15:
                self.low = 0x27
            elif self.low == 0x07:
                pass
            elif value == 6:
                if self.low == 0x27:
                    self.released_at = max(abs(speed) for speed in self.speed)
                if not (self.no_release and self.low == 0x27):
                    self.low = 0x21
            elif value == 7 and self.low in (0x21, 0x27):
                self.low = 0x23
            elif value == 15 and self.low == 0x23:
                self.low = 0x27
        else:
            raise AssertionError((hex(index), sub))


class Rig:
    def __init__(self, shipped=False):
        self.u = Uc(UC_ARCH_ARM, UC_MODE_THUMB | UC_MODE_MCLASS)
        self.u.mem_map(0x08000000, 0x200000)
        self.u.mem_map(0x20000000, 0x20000)
        with ELF.open("rb") as file:
            elf = ELFFile(file)
            for segment in elf.iter_segments():
                if segment["p_type"] == "PT_LOAD" and segment["p_filesz"]:
                    self.u.mem_write(segment["p_vaddr"], segment.data())
            for section in elf.iter_sections():
                if section["sh_flags"] & 2 and section["sh_type"] == "SHT_PROGBITS" and section["sh_size"]:
                    self.u.mem_write(section["sh_addr"], section.data())
            self.symbols = {s.name: s["st_value"] for s in elf.get_section_by_name(".symtab").iter_symbols()}
        self.u.mem_write(0x2001F000, b"\x00\xbe")
        self.now = 0
        self.frames = []
        self.rx = []
        self.reply_delay = 0
        self.bus_off = False
        self.rc_on = True
        self.heartbeats = 0
        self.drives = {node: Drive(node) for node in (1, 2, 3, 4)}
        self.hubs = {node: HubDrive(node) for node in (5, 6)}
        self.wheel_frames = []
        self.hooks = {
            self.symbols[name] & ~1: name for name in (
                "HAL_GetTick", "HAL_FDCAN_GetRxFifoFillLevel", "HAL_FDCAN_GetRxMessage",
                "HAL_FDCAN_GetProtocolStatus", "HAL_FDCAN_GetTxFifoFreeLevel",
                "HAL_FDCAN_AddMessageToTxFifoQ", "HAL_FDCAN_AbortTxRequest")
        }
        self.u.hook_add(UC_HOOK_CODE, self.hook)
        # The car model uses the FPU, which the start-up code (not run here) switches on.
        self.u.reg_write(UC_ARM_REG_C1_C0_2, self.u.reg_read(UC_ARM_REG_C1_C0_2) | (0xF << 20))
        self.u.reg_write(UC_ARM_REG_FPEXC, 0x40000000)
        if not shipped:
            # Most tests use a short angle-following setup; shipped defaults are checked separately.
            self.config(range_units=6944, speed_units=6944, invert_mask=0, hold=0, end_positive_mask=0,
                        home_mask=0, hub_on=0, spin_units=0, hub_accel=60, car=0)
            # Normal firmware deliberately refuses permit without saved absolute
            # zeros.  Match each simulated drive's initial absolute position so
            # ordinary motion tests exercise the production arming path.
            body = struct.pack("<III4i", 0x4C5A4552, 1, 1, 50000, 100000, 150000, 200000)
            self.u.mem_write(0x081E0000, body + struct.pack("<I", zlib.crc32(body)))
            self.call("SteerCalibration_Init")

    def hook(self, u, address, size, data):
        name = self.hooks.get(address)
        if not name:
            return
        r1 = u.reg_read(UC_ARM_REG_R1)
        r2 = u.reg_read(UC_ARM_REG_R2)
        r3 = u.reg_read(UC_ARM_REG_R3)
        result = 0
        if name == "HAL_GetTick":
            result = self.now
        elif name == "HAL_FDCAN_GetRxFifoFillLevel":
            result = sum(1 for ready, _, _ in self.rx if ready <= self.now)
        elif name == "HAL_FDCAN_GetRxMessage":
            entry = next(item for item in self.rx if item[0] <= self.now)
            self.rx.remove(entry)
            _, ident, payload = entry
            length = 0x80000 if len(payload) == 8 else 0x10000
            u.mem_write(r2, struct.pack("<10I", ident, 0, 0, length, 0, 0, 0, 0, 0, 0))
            u.mem_write(r3, payload.ljust(8, b"\x00"))
        elif name == "HAL_FDCAN_GetProtocolStatus":
            u.mem_write(r1, struct.pack("<11I", 7, 0, 0, 0, 0, int(self.bus_off), 0, 0, 0, 0, 0))
        elif name == "HAL_FDCAN_GetTxFifoFreeLevel":
            result = 1
        elif name == "HAL_FDCAN_AddMessageToTxFifoQ":
            ident, id_type, frame_type, length = struct.unpack("<4I", u.mem_read(r1, 16))
            assert id_type == 0
            self.transmit(ident, frame_type != 0, length >> 16, bytes(u.mem_read(r2, 8)))
        u.reg_write(UC_ARM_REG_R0, result)
        u.reg_write(UC_ARM_REG_PC, u.reg_read(UC_ARM_REG_LR))

    def inject(self, ident, payload, extra=0):
        self.rx.append((self.now + self.reply_delay + extra, ident, payload))

    def transmit(self, ident, remote, length, data):
        self.frames.append((self.now, ident, remote, data[:length]))
        if ident == 0:
            # NMT must address exactly one steering node, never broadcast.
            assert not remote and length == 2 and data[0] == 1 and data[1] in self.drives
            self.drives[data[1]].nmt_start()
            return
        if ident == 0x77F:
            assert not remote and length == 1 and data[0] == 5
            self.heartbeats += 1
            for drive in self.drives.values():
                drive.last_hb = self.now
            return
        if 0x701 <= ident <= 0x704:
            assert remote and length == 0
            drive = self.drives[ident - 0x700]
            if drive.answer and drive.answer_node:
                self.inject(ident, bytes([drive.nmt]))
            return
        assert 0x601 <= ident <= 0x606 and not remote and length == 8, hex(ident)
        index, sub = struct.unpack("<HB", data[1:4])
        if ident >= 0x605:
            self.wheel_request(ident, index, sub, data)
            return
        drive = self.drives[ident - 0x600]
        if not drive.answer:
            return
        head = data[1:4]
        if (index, sub) in drive.abort:
            self.inject(ident - 0x80, b"\x80" + head + struct.pack("<I", 0x06020000))
        elif data[0] == 0x40:
            found = drive.read(index, sub)
            if found is None:
                self.inject(ident - 0x80, b"\x80" + head + struct.pack("<I", 0x06020000))
            else:
                value, width = found
                self.inject(ident - 0x80, bytes([0x43 | ((4 - width) << 2)]) + head +
                            struct.pack("<I", value))
        else:
            width = 4 - ((data[0] >> 2) & 3)
            assert data[0] & 0xF3 == 0x23
            error = drive.write(self.now, index, sub, int.from_bytes(data[4:4 + width], "little"), width)
            if (index, sub) in drive.drop_once:
                drive.drop_once.discard((index, sub))
            elif error:
                self.inject(ident - 0x80, b"\x80" + head + struct.pack("<I", error))
            else:
                value = int.from_bytes(data[4:4 + width], "little")
                self.inject(ident - 0x80, b"\x60" + head + bytes(4), drive.slow_write.get((index, value), 0))

    def wheel_request(self, ident, index, sub, data):
        hub = self.hubs[ident - 0x600]
        head = data[1:4]
        if not hub.answer:
            return
        self.wheel_frames.append((self.now, ident, bytes(data)))
        if hub.lost_stops and data[:5] in (bytes.fromhex("2b40600002"), bytes.fromhex("23ff600300")):
            hub.lost_stops -= 1
            return
        if (index, sub) in hub.abort:
            self.inject(ident - 0x80, b"\x80" + head + struct.pack("<I", 0x06020000))
            return
        width = HubDrive.WIDTH[index, sub]
        if data[0] == 0x40:
            self.inject(ident - 0x80, bytes([0x43 | ((4 - width) << 2)]) + head +
                        struct.pack("<I", hub.read(index, sub)))
        else:
            assert data[0] == 0x23 | ((4 - width) << 2), (hex(data[0]), hex(index))
            hub.write(index, sub, int.from_bytes(data[4:4 + width], "little"))
            self.inject(ident - 0x80, b"\x60" + head + bytes(4))

    def call(self, symbol, r0=0, r1=0):
        self.u.reg_write(UC_ARM_REG_R0, r0)
        self.u.reg_write(UC_ARM_REG_R1, r1)
        self.u.reg_write(UC_ARM_REG_SP, 0x2001E000)
        self.u.reg_write(UC_ARM_REG_LR, 0x2001F001)
        self.u.emu_start(self.symbols[symbol] | 1, 0x2001F000, count=400000)
        assert self.u.reg_read(UC_ARM_REG_PC) == 0x2001F000
        return self.u.reg_read(UC_ARM_REG_R0)

    def feed(self, steer, permit, corrupt=False, drive=1500, turn=1500):
        channels = [1500] * 14
        channels[0], channels[2], channels[3], channels[4] = steer, drive, turn, permit
        frame = bytearray(b"\x20\x40" + struct.pack("<14H", *channels))
        frame += struct.pack("<H", ((0xFFFF - sum(frame)) & 0xFFFF) ^ int(corrupt))
        for byte in frame:
            self.call("RC_FeedByte", byte, self.now)

    def run(self, duration, steer=1500, permit=1000, until=None, drive=1500, turn=1500):
        end = self.now + duration
        while self.now < end:
            self.now += 2
            if self.rc_on and self.now % 20 == 0:
                self.feed(steer, permit, drive=drive, turn=turn)
            for hub in self.hubs.values():
                hub.tick(2)
            for axis in self.drives.values():
                axis.tick(self.now, 2)
                axis.max_offset = max(axis.max_offset, abs(axis.pos - axis.start))
                axis.highest = max(axis.highest, axis.pos - axis.start)
            self.call("Probe_Poll")
            if until and until():
                return True
        return until is None

    def word(self, address, signed=False):
        return struct.unpack("<i" if signed else "<I", self.u.mem_read(address, 4))[0]

    def get(self, name):
        return self.word(self.symbols["g_steer"] + 4 * STATUS.index(name), name in SIGNED)

    def hub(self, name):
        return self.word(self.symbols["g_hub"] + 4 * HUB.index(name), name in SIGNED)

    def axis(self, node, name):
        return self.word(self.symbols["g_axis"] + 4 * len(AXIS) * (node - 1) + 4 * AXIS.index(name),
                         name in SIGNED)

    def config(self, **values):
        for name, value in values.items():
            self.u.mem_write(self.symbols["g_steer_cfg"] + 4 * CONFIG.index(name),
                             struct.pack("<i", value))

    def arm(self, wait=8000):
        self.run(700)
        assert self.get("state") == 1, self.get("state")
        ok = self.run(wait, permit=2000, until=lambda: self.get("state") in (4, 6))
        if ok and self.get("state") == 4:
            # Production firmware keeps a fresh permit straight and centred
            # for 500 ms before accepting steering input.
            self.run(600, permit=2000)
        return ok and self.get("state") == 4

    def sdo_writes(self, node):
        return self.drives[node].writes

    def offset(self, node):
        """Motor travel from the drive's starting point, in command units."""
        return (self.drives[node].pos - self.drives[node].start) / COUNTS_PER_UNIT
