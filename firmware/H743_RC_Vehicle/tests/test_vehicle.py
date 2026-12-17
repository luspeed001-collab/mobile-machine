"""Logic tests for the compiled vehicle firmware. Run: python tests\\test_vehicle.py"""
from vehicle_rig import CONSUMER, COUNTS_PER_UNIT, Rig, STATUS
import struct
import zlib

NODES = (1, 2, 3, 4)
RANGE = SPEED = 6944  # test setup written by the rig: 5 degrees and 5 degrees/s at the wheel
MARGIN = 4167  # 3 degrees kept clear of an end sensor
ARM_WRITES = [
    (0x6040, 0, 0), (0x6060, 0, 1), (0x6081, 0, SPEED), (0x6083, 0, SPEED * 5), (0x6084, 0, SPEED * 5),
    (0x6085, 0, SPEED * 5), (0x605A, 0, 6), (0x605D, 0, 1), (0x605E, 0, 2), (0x1016, 1, CONSUMER),
    (0x6040, 0, 6), (0x6040, 0, 7), (0x6040, 0, 0x4F),
]


def controlwords(rig, node, value):
    return sum(1 for write in rig.sdo_writes(node) if write == (0x6040, 0, value))


def hub_controlwords(rig, node, value):
    want = bytes([0x2B, 0x40, 0x60, 0x00]) + struct.pack("<H", value)
    return sum(1 for _, ident, data in rig.wheel_frames if ident == 0x600 + node and data[:6] == want)


HOME_OFFSETS = {1: 20000, 2: 9000, 3: 16000, 4: 12000}


def install_absolute_zeros(rig, zeros):
    body = struct.pack("<III4i", 0x4C5A4552, 1, 1, *zeros)
    rig.u.mem_write(0x081E0000, body + struct.pack("<I", zlib.crc32(body)))
    rig.call("SteerCalibration_Init")


def test_valid_absolute_zeros_skip_sensor_homing_and_keep_each_axis_reference():
    rig = Rig()
    zeros = [int(rig.drives[node].pos) for node in NODES]
    install_absolute_zeros(rig, zeros)
    rig.config(home_mask=15, hold=1)
    assert rig.arm()
    assert rig.get("state") == 4
    assert all(rig.axis(node, "base") == zeros[node - 1] for node in NODES)
    assert all(rig.axis(node, "homed") == 1 for node in NODES)
    assert all(not any(write[0] == 0x2015 for write in rig.sdo_writes(node)) for node in NODES)


def place_sensors(rig, first, width=3000):
    """End sensors `first`, `first` + 2000 ... units ahead of where nodes 1..4 start."""
    for node in NODES:
        low = (first + 2000 * (node - 1)) * COUNTS_PER_UNIT
        rig.drives[node].home_between = (low, low + width * COUNTS_PER_UNIT)


def homing_rig(first=6000, **extra):
    rig = Rig()
    rig.config(home_mask=15, home_speed_units=13889, home_travel_units=40000, hold=1, range_units=30000,
               speed_units=27778, **{f"home_offset_{node}": HOME_OFFSETS[node] for node in NODES})
    rig.config(**extra)
    place_sensors(rig, first)
    return rig


def angle(rig, node):
    """Motor position from the firmware's centre, in command units."""
    return (rig.drives[node].pos - rig.axis(node, "base")) / COUNTS_PER_UNIT


def edge(rig, node):
    """Where the sensor starts, from the drive's starting point, in command units."""
    return rig.drives[node].home_between[0] / COUNTS_PER_UNIT


def test_boot_with_permit_high_stays_silent():
    rig = Rig()
    rig.run(3000, permit=2000)
    assert rig.get("state") == 0 and not rig.frames


def test_stop_state_only_reads_steering_drives_before_the_permit_switch():
    rig = Rig()
    rig.run(3000)
    assert rig.get("state") == 1
    requests = [(ident, remote, data) for _, ident, remote, data in rig.frames]
    assert requests
    assert all(not remote and 0x601 <= ident <= 0x604 and data[0] == 0x40
               for ident, remote, data in requests)
    assert all(not rig.sdo_writes(node) for node in NODES)
    assert all(rig.drives[node].state == "off" and rig.drives[node].nmt == 127
               for node in NODES)
    assert all(rig.axis(node, "position") == int(rig.drives[node].pos) for node in NODES)


def test_usb_maintenance_jog_moves_only_left_rear_and_times_out_disabled():
    rig = Rig()
    rig.run(700)
    assert rig.get("state") == 1 and rig.call("RC_Jog3", 1) == 0
    assert rig.run(8000, until=lambda: rig.get("state") in (4, 6))
    assert rig.get("state") == 4 and rig.call("RC_Jog3Active") == 1
    rig.run(3000)
    assert abs(rig.offset(3) - 1389) < 2
    assert all(rig.offset(node) == 0 for node in (1, 2, 4))
    assert all(not rig.sdo_writes(node) for node in (1, 2, 4))
    assert all(not hub.writes for hub in rig.hubs.values())
    assert rig.call("RC_Jog3", 1) == 0
    rig.run(3000)
    assert abs(rig.offset(3) - 2778) < 2
    rig.run(12000, until=lambda: rig.get("state") in (0, 1, 6))
    assert rig.get("state") in (0, 1) and rig.call("RC_Jog3Active") == 0
    assert rig.drives[3].state == "off"


def test_usb_maintenance_jog_rejects_unsafe_request_and_stop_disables_node3():
    rig = Rig()
    rig.run(700, steer=2000)
    assert rig.call("RC_Jog3", 1) == 3 and not rig.frames
    rig.run(700)
    assert rig.call("RC_Jog3", -1) == 0
    assert rig.run(8000, until=lambda: rig.get("state") == 4)
    assert rig.call("RC_Jog3", 0) == 0


def test_swd_mailbox_requires_valid_key_and_preserves_jog_safety_checks():
    rig = Rig()
    mailbox = rig.symbols["g_swd_jog3"]
    command, sequence = 1, 7
    # A committed request with the wrong key is acknowledged but cannot move.
    rig.u.mem_write(mailbox, struct.pack("<iII", command, 0, sequence))
    rig.call("RC_SwdJog3Poll")
    assert rig.word(mailbox + 12) == sequence
    assert rig.word(mailbox + 16) == 0xE1
    assert not rig.frames
    # Even a correctly keyed request is rejected until the normal safe state.
    sequence += 1
    key = 0x4A334D42 ^ sequence ^ (command & 0xFFFFFFFF)
    rig.u.mem_write(mailbox, struct.pack("<iII", command, key, sequence))
    rig.call("RC_SwdJog3Poll")
    assert rig.word(mailbox + 16) == 3
    assert not rig.frames
    # With fresh RC, stop switch and centred sticks it uses the same safe path.
    rig.run(700)
    sequence += 1
    key = 0x4A334D42 ^ sequence ^ command
    rig.u.mem_write(mailbox, struct.pack("<iII", command, key, sequence))
    rig.call("RC_SwdJog3Poll")
    assert rig.word(mailbox + 12) == sequence and rig.word(mailbox + 16) == 0
    assert rig.run(8000, until=lambda: rig.get("state") in (4, 6))
    assert rig.call("RC_Jog3Active") == 1


def test_swd_mailbox_save_is_rejected_while_jog_is_active():
    rig = Rig()
    rig.run(700)
    assert rig.call("RC_Jog3", 1) == 0
    assert rig.run(8000, until=lambda: rig.get("state") in (4, 6))
    assert rig.get("state") == 4
    mailbox = rig.symbols["g_swd_jog3"]
    command, sequence = 2, 1
    key = 0x4A334D42 ^ sequence ^ command
    rig.u.mem_write(mailbox, struct.pack("<iII", command, key, sequence))
    rig.call("RC_SwdJog3Poll")
    assert rig.word(mailbox + 12) == sequence
    assert rig.word(mailbox + 16) != 0


def test_remote_calibration_controls_only_node3_without_homing_or_wheel_drives():
    rig = Rig()
    rig.config(home_mask=15, hub_on=1)
    rig.run(700)
    assert rig.call("RC_Jog3RemoteEnable") == 0
    assert rig.run(8000, permit=2000, until=lambda: rig.get("state") in (4, 6))
    assert rig.get("state") == 4 and rig.call("RC_Jog3Active") == 1
    rig.run(2500, permit=2000, steer=2000)
    assert rig.offset(3) > 5000
    assert all(rig.offset(node) == 0 for node in (1, 2, 4))
    assert all(not rig.sdo_writes(node) for node in (1, 2, 4))
    assert all(not hub.writes for hub in rig.hubs.values())
    assert rig.axis(3, "homed") == 0
    rig.run(8000, permit=1000, until=lambda: rig.get("state") in (0, 1, 6))
    assert rig.get("state") in (0, 1)
    assert rig.call("RC_Jog3Active") == 0
    assert rig.drives[3].state == "off"


def test_remote_calibration_rearm_rebases_at_current_position_without_return_motion():
    rig = Rig()
    rig.run(700)
    assert rig.call("RC_Jog3RemoteEnable") == 0
    assert rig.run(8000, permit=2000, until=lambda: rig.get("state") == 4)
    rig.run(3000, permit=2000, steer=1000)
    rig.run(8000, permit=1000, until=lambda: rig.get("state") in (0, 1, 6))
    assert rig.get("state") in (0, 1)
    stopped = rig.drives[3].pos
    rig.run(700)
    assert rig.call("RC_Jog3RemoteEnable") == 0
    assert rig.run(8000, permit=2000, until=lambda: rig.get("state") == 4)
    rig.run(1500, permit=2000)
    assert abs(rig.drives[3].pos - stopped) < 2
    assert abs(rig.axis(3, "command_units")) < 2


def test_remote_calibration_stops_at_ninety_degree_limit_only_on_node3():
    rig = Rig()
    rig.run(700)
    assert rig.call("RC_Jog3RemoteEnable") == 0
    assert rig.run(8000, permit=2000, until=lambda: rig.get("state") == 4)
    rig.run(30000, permit=2000, steer=2000)
    assert rig.get("state") == 4
    assert rig.get("demand_units") == 125000
    assert 124500 < rig.offset(3) <= 125001
    assert all(rig.offset(node) == 0 and not rig.sdo_writes(node) for node in (1, 2, 4))
    assert all(not hub.writes for hub in rig.hubs.values())


def test_immutable_positive_and_negative_ninety_degree_command_limits():
    for steer, sign in ((2000, 1), (1000, -1)):
        rig = Rig()
        rig.config(range_units=125000, speed_units=250000)
        assert rig.arm()
        rig.run(4000, permit=2000, steer=steer)
        assert rig.get("state") == 4 and rig.get("error") == 0
        for node in NODES:
            command = rig.axis(node, "command_units")
            assert sign * 124500 < command * sign <= 125000, (steer, node, command)
            assert abs(rig.offset(node)) <= 125001


def test_actual_position_beyond_ninety_degree_guard_locks_immediately():
    rig = Rig()
    rig.config(range_units=125000, speed_units=250000)
    assert rig.arm()
    # More than the allowed 0.25-degree feedback tolerance beyond +90.
    rig.drives[1].pos = rig.drives[1].start + 126000 * COUNTS_PER_UNIT
    rig.run(1000, permit=2000)
    assert rig.get("state") == 6
    assert rig.get("error") == 10 and rig.get("error_node") == 1


def test_normal_preparation_requires_centred_controls_and_fresh_run_starts_straight():
    rig = Rig()
    install_absolute_zeros(rig, (50000, 100000, 150000, 200000))
    rig.call("SteerCalibration_Init")
    rig.run(700)
    assert rig.run(1000, permit=2000, until=lambda: rig.get("state") == 2)
    # Any deliberate steering input while drives are being prepared cancels
    # this permit cycle instead of becoming its first position command.
    rig.run(100, permit=2000, steer=2000)
    assert rig.get("state") in (0, 5)
    assert rig.run(8000, permit=1000, until=lambda: rig.get("state") in (0, 1, 6))
    assert rig.get("state") in (0, 1)

    rig = Rig()
    install_absolute_zeros(rig, (50000, 100000, 150000, 200000))
    rig.call("SteerCalibration_Init")
    rig.run(700)
    assert rig.run(1000, permit=2000, until=lambda: rig.get("state") == 2)
    # Even if a stale demand appears in shared status during preparation,
    # start_run must replace it and all car targets with straight ahead.
    demand = rig.symbols["g_steer"] + 4 * STATUS.index("demand_units")
    rig.u.mem_write(demand, struct.pack("<i", 200000))
    assert rig.run(8000, permit=2000, until=lambda: rig.get("state") in (4, 6))
    rig.run(500, permit=2000)
    assert rig.get("state") == 4 and rig.get("demand_units") == 0
    assert all(abs(rig.offset(node)) < 1 for node in NODES)


def test_crab_right_stick_horizontal_sets_one_parallel_wheel_angle():
    # Receiver channel below centre is the physical right stick to the left.
    rig = Rig()
    rig.config(car=1, hold=1, range_units=125000, invert_mask=15)
    assert rig.arm()
    rig.run(4000, permit=2000, steer=1000)
    left = [rig.axis(node, "command_units") for node in NODES]
    assert all(abs(value - 125000) <= 1 for value in left), left

    # A fresh vehicle with the physical stick right mirrors the common angle.
    rig = Rig()
    rig.config(car=1, hold=1, range_units=125000, invert_mask=15)
    assert rig.arm()
    rig.run(4000, permit=2000, steer=2000)
    right = [rig.axis(node, "command_units") for node in NODES]
    assert all(abs(value - 125000) <= 1 for value in right), right


def test_crab_stick_release_keeps_angle_and_stops_wheels():
    rig = Rig()
    rig.config(car=1, hold=1, range_units=125000, hub_on=1)
    assert rig.arm() and wheels_running(rig)
    rig.run(2500, permit=2000, steer=1000, drive=1900)
    assert any(abs(rig.axis(node, "command_units")) > 10000 for node in NODES)
    assert any(abs(value) > 0 for value in targets(rig))

    demand = rig.get("demand_units")
    angles = tuple(rig.axis(node, "command_units") for node in NODES)
    assert abs(demand) > 10000 and all(abs(a) > 10000 for a in angles)
    rig.run(20000, permit=2000, steer=1500, drive=1500)
    assert rig.get("state") == 4 and rig.get("demand_units") == demand
    assert tuple(rig.axis(node, "command_units") for node in NODES) == angles
    assert targets(rig) == (0, 0, 0, 0)


def test_remote_calibration_small_stick_uses_complete_steps_without_move_timeout():
    rig = Rig()
    rig.run(700)
    assert rig.call("RC_Jog3RemoteEnable") == 0
    assert rig.run(8000, permit=2000, until=lambda: rig.get("state") == 4)
    rig.run(15000, permit=2000, steer=1660)
    assert rig.get("state") == 4 and rig.get("error") == 0
    assert rig.offset(3) > 2778
    assert all(rig.offset(node) == 0 for node in (1, 2, 4))
    rig.run(5000, until=lambda: rig.get("state") in (0, 1, 6))
    assert rig.get("state") in (0, 1) and rig.drives[3].state == "off"
    assert all(not rig.sdo_writes(node) for node in (1, 2, 4))


def test_arming_prepares_and_enables_four_axes_without_motion():
    rig = Rig()
    assert rig.arm()
    assert rig.get("ready_mask") == 15 and rig.get("excluded_mask") == 0 and rig.get("error") == 0
    for node in NODES:
        drive = rig.drives[node]
        assert drive.state == "enabled" and drive.nmt == 5 and drive.mode_display == 1
        assert drive.writes == ARM_WRITES, (node, drive.writes)
        assert abs(rig.offset(node)) < 0.01
        assert sum(1 for _, ident, _, data in rig.frames if ident == 0 and data[1] == node) == 1
    assert rig.heartbeats > 5


def test_stick_moves_all_axes_within_range_and_back():
    rig = Rig()
    assert rig.arm()
    for steer, target in ((2000, RANGE), (1500, 0), (1000, -RANGE), (1815, RANGE // 2), (1500, 0)):
        rig.run(4000, steer=steer, permit=2000)
        assert rig.get("state") == 4, (rig.get("error"), rig.get("error_node"))
        for node in NODES:
            assert abs(rig.offset(node) - target) < 1.0, (steer, node, rig.offset(node))
            assert rig.axis(node, "command_units") == target
    for node in NODES:
        assert rig.drives[node].max_offset <= RANGE * COUNTS_PER_UNIT + 1
        targets = [value for index, _, value in rig.sdo_writes(node) if index == 0x607A]
        assert targets and all(value <= 2 * RANGE + 2 or value >= 2 ** 32 - 2 * RANGE - 2 for value in targets)


def test_steering_stick_resting_off_centre_neither_blocks_arming_nor_turns_the_wheels():
    # The stick on the vehicle was seen resting between 1395 and 1440.
    for rest in (1395, 1428, 1620):
        rig = Rig()
        rig.config(hold=1, range_units=40000)
        rig.run(700, steer=rest)
        assert rig.run(8000, steer=rest, permit=2000, until=lambda: rig.get("state") in (4, 6))
        rig.run(4000, steer=rest, permit=2000)
        assert rig.get("state") == 4 and rig.get("demand_units") == 0, rest
        assert all(rig.offset(node) == 0 and not any(w[0] == 0x607A for w in rig.sdo_writes(node)) for node in NODES)
    # Just outside the dead band the wheels turn slowly, starting from nothing.
    rig = Rig()
    rig.config(hold=1, range_units=40000)
    assert rig.arm()
    rig.run(4000, steer=1360, permit=2000)
    assert -1200 < rig.get("demand_units") < -200


def test_shipped_defaults_without_absolute_zeros_refuse_permit_and_never_home():
    rig = Rig(shipped=True)
    assert [rig.word(rig.symbols["g_steer_cfg"] + 4 * i, True) for i in range(23)] == [
        125000, 750000, 15, 15, 1, 15, 15, 13889, 333333, 187500, 62500, 187500, 62500, 1, 300, 233333,
        62500, 300, 1875000, 150, 600, 1, 1000]
    rig.run(700)
    rig.run(30000, permit=2000)
    assert rig.get("state") == 1
    assert not any(rig.sdo_writes(node) for node in NODES)
    assert all(not hub.writes for hub in rig.hubs.values())
    assert all(rig.drives[node].state == "off" for node in NODES)


def test_crab_model_translates_right_diagonally_and_backwards_then_returns_straight():
    rig = Rig()
    install_absolute_zeros(rig, [int(rig.drives[node].pos) for node in NODES])
    rig.config(range_units=125000, speed_units=250000, hub_on=1, hub_rpm=300,
               car=1, hold=1, invert_mask=15, hub_accel=600, hub_decel=600)
    assert rig.arm(wait=30000), (rig.get("state"), rig.get("error"), rig.get("error_node"))
    assert wheels_running(rig, wait=4000)
    # Pure right: all four modules are parallel at +90 degrees.  Wheel drive
    # waits for steering alignment, then all four reach the same rolling rpm.
    rig.run(5000, steer=2000, permit=2000)
    turned = [angle(rig, node) / 1388.889 for node in NODES]
    assert all(abs(value - 90.0) < 0.1 for value in turned), turned
    assert targets(rig) == (-300, 300, 300, -300), targets(rig)
    # Forward-right diagonal is +45 degrees with the same speed on every wheel.
    rig.run(5000, steer=2000, drive=2000, permit=2000)
    diagonal = [angle(rig, node) / 1388.889 for node in NODES]
    assert all(abs(value - 45.0) < 0.1 for value in diagonal), diagonal
    assert targets(rig) == (-300, 300, 300, -300), targets(rig)
    # Backwards uses the equivalent zero-degree steering angle and reverses
    # wheel rotation instead of rotating the modules through 180 degrees.
    rig.run(5000, steer=1500, drive=1000, permit=2000)
    backward = [angle(rig, node) / 1388.889 for node in NODES]
    assert all(abs(value) < 0.1 for value in backward), backward
    assert targets(rig) == (300, -300, -300, 300), targets(rig)
    rig.run(5000, permit=2000)
    assert all(abs(angle(rig, node)) < 20 for node in NODES)
    assert targets(rig) == (0, 0, 0, 0)


def test_hold_mode_keeps_the_angle_across_stop_and_rearm_and_clamps_at_range():
    rig = Rig()
    rig.config(hold=1, range_units=40000)
    assert rig.arm()
    rig.run(2000, steer=2000, permit=2000)
    rig.run(2500, permit=2000)
    before = [rig.offset(node) for node in NODES]
    assert all(offset > 10000 for offset in before)
    rig.run(5000, until=lambda: rig.get("state") in (0, 6))
    assert rig.get("state") == 0
    assert rig.arm()
    rig.run(2000, permit=2000)
    assert all(abs(rig.offset(node) - offset) < 300 for node, offset in zip(NODES, before))
    rig.run(8000, steer=2000, permit=2000)
    rig.run(3000, permit=2000)
    assert rig.get("state") == 4
    for node in NODES:
        assert abs(rig.offset(node) - 40000) < 300
        assert rig.drives[node].max_offset <= 40000 * COUNTS_PER_UNIT + 1


def test_axis_mask_invert_mask_and_larger_range():
    rig = Rig()
    rig.config(axis_mask=0b0101, invert_mask=0b0100, range_units=20000, speed_units=10000)
    assert rig.arm()
    assert rig.get("ready_mask") == 0b0101
    rig.run(6000, steer=2000, permit=2000)
    assert rig.get("state") == 4, (rig.get("error"), rig.get("error_node"))
    assert abs(rig.offset(1) - 20000) < 1.0 and abs(rig.offset(3) + 20000) < 1.0
    for node in (2, 4):
        assert rig.offset(node) == 0 and not rig.sdo_writes(node)
    assert not any(ident in (0x602, 0x604, 0x702, 0x704) for _, ident, _, _ in rig.frames)


def test_invalid_configuration_locks_without_any_write_or_motion_frame():
    for bad in ({"range_units": 10}, {"range_units": 250001}, {"speed_units": 49},
                {"speed_units": 750001}, {"axis_mask": 0}, {"axis_mask": 16}, {"invert_mask": 16},
                {"hold": 2}, {"end_positive_mask": 16}, {"home_mask": 16},
                {"home_mask": 1, "home_speed_units": 50}, {"home_mask": 1, "home_travel_units": 1000},
                {"home_mask": 4, "home_offset_3": 100}, {"home_mask": 4, "home_offset_3": 1000001},
                {"hub_on": 2}, {"hub_on": 1, "hub_rpm": 0}, {"hub_on": 1, "hub_rpm": 351},
                {"home_span_units": 1000}, {"home_span_units": 1000001},
                {"home_mask": 2, "home_offset_2": 30000, "home_span_units": 30000},
                {"spin_units": 250001}, {"spin_units": -1}, {"spin_rpm": 0}, {"spin_rpm": 351},
                {"accel_units": 13888}, {"accel_units": 1875001}, {"hub_accel": 9}, {"hub_accel": 601},
                {"hub_decel": 49}, {"hub_decel": 601}):
        rig = Rig()
        rig.config(**bad)
        assert not rig.arm()
        assert rig.get("state") == 6 and rig.get("error") == 2, bad
        assert all(not remote and 0x601 <= ident <= 0x604 and data[0] == 0x40
                   for _, ident, remote, data in rig.frames), bad
        assert all(not rig.sdo_writes(node) for node in NODES), bad


def test_unsuitable_axis_is_excluded_before_enable_and_others_run():
    def foreign(drive):
        drive.obj[0x1016, 1] = (0x00050064, 4)

    cases = (
        (lambda d: setattr(d, "answer", False), 1),
        (lambda d: d.abort.add((0x605E, 0)), 2),
        (lambda d: d.obj.__setitem__((0x2001, 0), (1, 2)), 3),
        (foreign, 4),
        (lambda d: setattr(d, "answer_node", False), 6),
        (lambda d: setattr(d, "inputs", 0x1000102), 8),
        (lambda d: d.obj.__setitem__((0x6092, 1), (131072, 4)), 9),
    )
    for inject, reason in cases:
        rig = Rig()
        inject(rig.drives[3])
        assert rig.arm(), reason
        assert rig.get("ready_mask") == 0b1011 and rig.get("excluded_mask") == 0b0100, reason
        assert rig.axis(3, "phase") == 4 and rig.axis(3, "error") == reason
        rig.run(3000, steer=2000, permit=2000)
        assert rig.get("state") == 4, reason
        assert rig.drives[3].state == "off" and rig.offset(3) == 0
        assert not any(controlwords(rig, 3, value) for value in (6, 7, 0x4F, 0x5F)), reason
        assert all(abs(rig.offset(node) - RANGE) < 1.0 for node in (1, 2, 4)), reason


def test_no_usable_axis_locks_with_nothing_enabled():
    rig = Rig()
    for drive in rig.drives.values():
        drive.answer = False
    assert not rig.arm()
    assert rig.get("state") == 6 and rig.get("error") == 6
    assert all(data[0] == 0x40 for _, ident, _, data in rig.frames if 0x601 <= ident <= 0x604)


def test_existing_alarm_gets_one_reset_and_persistent_alarm_is_excluded():
    rig = Rig()
    drive = rig.drives[2]
    drive.obj[0x1016, 1] = (CONSUMER, 4)
    drive.guard_from = 0
    drive.nmt = 5
    drive.fault(0x8130)
    assert rig.arm()
    assert rig.get("ready_mask") == 15 and rig.axis(2, "reset_attempts") == 1
    assert rig.axis(2, "startup_fault") == 0x8130 and controlwords(rig, 2, 0x80) == 1
    rig = Rig()
    rig.drives[2].fault(0x8611)
    rig.drives[2].reset_works = False
    assert rig.arm()
    assert rig.get("excluded_mask") == 0b0010 and rig.axis(2, "error") == 7
    assert controlwords(rig, 2, 0x80) == 1 and controlwords(rig, 2, 6) == 0


def test_switch_stop_disables_cleanly_and_rearms_around_the_same_centre():
    rig = Rig()
    rig.config(range_units=2000, speed_units=1667)
    assert rig.arm()
    rig.run(700, steer=2000, permit=2000)
    assert any(drive.moving for drive in rig.drives.values())
    rig.run(5000, steer=2000, permit=1000, until=lambda: rig.get("state") in (0, 6))
    assert rig.get("state") == 0 and rig.get("error") == 0 and rig.get("stop_count") == 1
    assert rig.get("heartbeat_on") == 0
    for node in NODES:
        drive = rig.drives[node]
        assert drive.state == "off" and not drive.fault_code and drive.obj[0x1016, 1][0] == 0
        assert 100 < rig.offset(node) < 2000
    sent = len(rig.frames)
    writes = {node: len(rig.sdo_writes(node)) for node in NODES}
    rig.run(2000)
    assert all(not remote and 0x601 <= ident <= 0x604 and data[0] == 0x40
               for _, ident, remote, data in rig.frames[sent:])
    assert all(len(rig.sdo_writes(node)) == writes[node] for node in NODES)
    assert not any(d.fault_code for d in rig.drives.values())
    assert rig.arm()
    rig.run(4000, permit=2000)
    assert rig.get("state") == 4 and rig.get("arm_count") == 2
    assert all(abs(rig.offset(node)) < 1.0 for node in NODES)


def test_restarted_drive_takes_a_new_centre():
    rig = Rig()
    rig.config(range_units=2000, speed_units=1667)
    assert rig.arm()
    rig.run(4000, steer=2000, permit=2000)
    rig.run(5000, steer=2000, permit=1000, until=lambda: rig.get("state") in (0, 6))
    assert rig.get("state") == 0 and all(abs(rig.offset(node) - 2000) < 1.0 for node in NODES)
    rig.drives[1].nmt = 127
    rig.inject(0x702, b"\x00")
    assert rig.arm()
    rig.run(4000, permit=2000)
    assert rig.get("state") == 4
    assert abs(rig.offset(1) - 2000) < 1.0 and abs(rig.offset(2) - 2000) < 1.0
    assert abs(rig.offset(3)) < 1.0 and abs(rig.offset(4)) < 1.0


def test_permit_dropped_during_preflight_stops_cleanly():
    rig = Rig()
    rig.run(700)
    rig.run(400, permit=2000)
    assert rig.get("state") == 2
    rig.run(5000, until=lambda: rig.get("state") in (0, 6))
    assert rig.get("state") == 0 and rig.get("error") == 0
    for drive in rig.drives.values():
        assert drive.state == "off" and drive.obj[0x1016, 1][0] == 0 and not drive.fault_code


def test_consumer_is_removed_when_its_write_reply_is_outstanding_or_lost():
    rig = Rig()
    rig.reply_delay = 6
    rig.run(700)
    assert rig.run(5000, permit=2000, until=lambda: rig.drives[1].obj[0x1016, 1][0] == CONSUMER)
    rig.feed(1500, 1000)
    rig.run(6000, until=lambda: rig.get("state") in (0, 6))
    assert rig.get("state") == 0
    rig.run(1500)
    assert all(d.obj[0x1016, 1][0] == 0 and not d.fault_code for d in rig.drives.values())
    rig = Rig()
    rig.drives[2].drop_once.add((0x1016, 1))
    assert rig.arm()
    assert rig.get("excluded_mask") == 0b0010 and rig.axis(2, "error") == 1
    assert rig.drives[2].obj[0x1016, 1][0] == CONSUMER
    rig.run(1000, permit=2000)
    assert not rig.drives[2].fault_code
    rig.run(5000, until=lambda: rig.get("state") in (0, 6))
    assert rig.get("state") == 0
    rig.run(1500)
    assert all(d.obj[0x1016, 1][0] == 0 and not d.fault_code for d in rig.drives.values())


def test_signal_loss_while_stopping_locks():
    rig = Rig()
    rig.config(range_units=2000, speed_units=1667)
    assert rig.arm()
    rig.run(700, steer=2000, permit=2000)
    rig.run(20)
    assert rig.get("state") == 5
    rig.rc_on = False
    rig.run(400)
    assert rig.get("state") == 6 and rig.get("error") == 1


def test_restart_before_enable_only_excludes_that_axis():
    rig = Rig()
    rig.run(700)
    rig.run(40, permit=2000)
    assert rig.get("state") == 2 and controlwords(rig, 4, 6) == 0
    rig.inject(0x704, b"\x00")
    assert rig.run(8000, permit=2000, until=lambda: rig.get("state") in (4, 6))
    assert rig.get("state") == 4 and rig.get("excluded_mask") == 0b1000
    assert rig.axis(4, "error") == 6 and controlwords(rig, 4, 6) == 0


def test_encoder_wrap_and_holding_error_do_not_accumulate():
    for relative_to_actual in (False, True):
        rig = Rig()
        rig.config(range_units=139, speed_units=1667)
        first = rig.drives[1]
        first.pos = first.start = first.demand = first.target = float(2 ** 31 - 500)
        for drive in rig.drives.values():
            drive.bias = 40.0
            drive.relative_to_actual = relative_to_actual
        assert rig.arm()
        for i in range(12):
            rig.run(1200, steer=1000 if i % 2 else 2000, permit=2000)
        rig.run(1500, permit=2000)
        assert rig.get("state") == 4, (rig.get("error"), rig.get("error_node"))
        assert all(abs(rig.offset(node)) < 8 for node in NODES), relative_to_actual


def test_end_sensor_stops_all_axes_and_blocks_that_side_afterwards():
    rig = Rig()
    rig.config(hold=1, range_units=40000)
    third = rig.drives[3]
    third.home_between = (150000, 400000)
    assert rig.arm()
    assert rig.axis(3, "home_active") == 0
    rig.run(6000, steer=2000, permit=2000, until=lambda: rig.get("state") in (0, 6))
    assert rig.get("state") == 0 and rig.get("error") == 0
    assert rig.get("end_node") == 3 and rig.get("end_stops") == 1
    assert all(drive.state == "off" and not drive.fault_code for drive in rig.drives.values())
    assert 150000 <= third.pos - third.start <= 175000
    assert 142000 <= rig.axis(3, "home_on_position") - rig.axis(3, "base") <= 175000
    stopped = {node: rig.offset(node) for node in NODES}
    assert rig.arm()
    bound = rig.axis(3, "end_units")
    assert rig.get("ready_mask") == 15 and rig.axis(3, "end_known") == 1 and rig.axis(3, "end_dir") == 1
    rig.run(3000, steer=2000, permit=2000)
    rig.run(2000, permit=2000)
    # The axis that found its end stays clear of it, and the others turn no further than it can.
    assert rig.get("state") == 4 and rig.get("end_stops") == 1
    assert abs(rig.offset(3) - bound) < 300 and third.max_offset <= 175000
    back = rig.offset(3) - stopped[3]
    assert back < -7000 and all(abs(rig.offset(node) - stopped[node] - back) < 300 for node in (1, 2, 4))
    rig.run(7000, steer=1000, permit=2000)
    rig.run(2000, permit=2000)
    assert rig.get("state") == 4 and rig.offset(3) < bound - 5000


def test_axis_found_on_its_end_sensor_is_excluded_until_the_clear_side_is_known():
    rig = Rig()
    rig.drives[2].inputs = 0x3000004
    assert rig.arm()
    assert rig.get("excluded_mask") == 0b0010 and rig.axis(2, "error") == 12
    assert controlwords(rig, 2, 6) == 0
    # With the end side configured the axis backs off the sensor and only moves away.
    rig = Rig()
    rig.config(hold=1, range_units=40000, end_positive_mask=0b0010)
    rig.drives[2].inputs = 0x3000004
    assert rig.arm()
    assert rig.get("ready_mask") == 15 and rig.axis(2, "end_known") == 1 and rig.axis(2, "end_dir") == 1
    rig.run(3000, steer=2000, permit=2000)
    rig.run(2000, permit=2000)
    # It backs off, the others turn by the same amount, and none goes further towards that side.
    assert rig.get("state") == 4 and all(-MARGIN - 150 < rig.offset(node) < -MARGIN + 150 for node in NODES)
    rig.run(5000, steer=1000, permit=2000)
    rig.run(2000, permit=2000)
    assert rig.get("state") == 4 and rig.offset(2) < -8000


def test_homing_centres_each_axis_from_its_own_sensor_and_keeps_clear_of_it():
    rig = homing_rig()
    rig.run(700)
    assert rig.run(8000, permit=2000, until=lambda: rig.get("state") == 3)
    # A pushed stick is ignored until every axis is centred.
    assert rig.run(30000, steer=1000, permit=2000, until=lambda: rig.get("state") in (4, 6))
    assert rig.get("state") == 4 and rig.get("error") == 0 and rig.get("ready_mask") == 15
    for node in NODES:
        drive = rig.drives[node]
        # The centre is the node's offset back from where the sensor went off, found within one small step.
        assert -285 < rig.offset(node) - (edge(rig, node) - HOME_OFFSETS[node]) < 5, (node, rig.offset(node))
        assert abs(angle(rig, node)) < 20 and rig.axis(node, "command_units") == 0
        assert rig.axis(node, "homed") == 1 and rig.axis(node, "home_state") == 0
        assert rig.axis(node, "end_known") == 1 and rig.axis(node, "end_dir") == 1
        assert rig.axis(node, "end_units") == HOME_OFFSETS[node] - MARGIN
        # One run towards the sensor, stopped within a degree of the edge by one quick stop of its own.
        assert drive.highest < (edge(rig, node) + 2778) * COUNTS_PER_UNIT
        assert controlwords(rig, node, 0x0B) == 1 and controlwords(rig, node, 6) == 2
        assert 0 < rig.axis(node, "home_gap_ms") <= 60
        assert [value for index, _, value in rig.sdo_writes(node) if index == 0x6081] == [13889, 27778]
        # The quick stop is four times as firm for the run than afterwards.
        assert [value for index, _, value in rig.sdo_writes(node) if index == 0x6085] == [13889 * 20, 27778 * 5]
        steps = [value - 2 ** 32 * (value >= 2 ** 31) for index, _, value in rig.sdo_writes(node) if index == 0x607A]
        assert abs(steps[0] - 40000) <= 1 and max(steps[1:]) <= 1400
        # Away in degrees, back in half degrees, then off the sensor in tenths.
        assert steps[1] == -2778 and 1380 < max(steps[1:]) and sum(1 for step in steps if -285 < step < -270) >= 1
    assert rig.get("end_stops") == 0
    # Towards the sensors all four stop where the first comes within three degrees of its own.
    nearest = min(HOME_OFFSETS.values()) - MARGIN
    rig.run(4000, steer=2000, permit=2000)
    rig.run(2500, permit=2000)
    assert rig.get("state") == 4
    for node in NODES:
        assert abs(angle(rig, node) - nearest) < 300, (node, angle(rig, node))
        assert rig.drives[node].inputs == 0x3000000
    # A stop and a new permit keep the centre without another search.
    rig.run(5000, until=lambda: rig.get("state") in (0, 6))
    assert rig.get("state") == 0
    assert rig.arm()
    for node in NODES:
        assert controlwords(rig, node, 0x0B) == 2 and rig.axis(node, "homed") == 1
        assert abs(angle(rig, node) - nearest) < 300
    rig.run(6000, steer=1000, permit=2000)
    rig.run(2500, permit=2000)
    assert rig.get("state") == 4 and all(abs(angle(rig, node) + 30000) < 300 for node in NODES)


def test_no_axis_goes_further_from_its_sensor_than_the_span():
    rig = homing_rig(home_span_units=25000)
    assert rig.arm(wait=30000), (rig.get("state"), rig.get("error"), rig.get("error_node"))
    limits = {node: HOME_OFFSETS[node] - 25000 for node in NODES}
    assert all(rig.axis(node, "far_units") == limits[node] for node in NODES)
    # Away from the sensors as far as the stick will take them.
    rig.run(5000, steer=1000, permit=2000)
    rig.run(2500, permit=2000)
    assert rig.get("state") == 4 and rig.get("error") == 0
    for node in NODES:
        # All four stop where the first reaches its limit.
        assert abs(angle(rig, node) - max(limits.values())) < 300, (node, angle(rig, node))
        # Measured from where the sensor released: never more than the span.
        lowest = min((rig.drives[node].pos - rig.drives[node].start) / COUNTS_PER_UNIT, rig.offset(node))
        assert edge(rig, node) - lowest < 25000 + 300, node
    # Back towards the sensors they stop together, three degrees short of the nearest.
    rig.run(5000, steer=2000, permit=2000)
    rig.run(2500, permit=2000)
    assert all(abs(angle(rig, node) - (min(HOME_OFFSETS.values()) - MARGIN)) < 300 for node in NODES)
    # An axis that met its sensor without centre finding gets the same limit from there.
    rig = Rig()
    rig.config(hold=1, range_units=60000, home_span_units=50000)
    third = rig.drives[3]
    third.home_between = (150000, 400000)
    assert rig.arm()
    rig.run(6000, steer=2000, permit=2000, until=lambda: rig.get("state") in (0, 6))
    assert rig.get("state") == 0 and rig.get("end_node") == 3
    met = rig.axis(3, "end_units") + MARGIN
    stopped = {node: rig.offset(node) for node in NODES}
    assert rig.arm() and rig.axis(3, "far_units") == met - 50000
    rig.run(14000, steer=1000, permit=2000)
    rig.run(2500, permit=2000)
    assert rig.get("state") == 4 and abs(rig.offset(3) - (met - 50000)) < 300, rig.offset(3)
    # The others turn by the same amount and stop when it stops.
    back = rig.offset(3) - stopped[3]
    assert all(abs(rig.offset(node) - stopped[node] - back) < 300 for node in (1, 2, 4))


def test_homing_axis_found_on_its_sensor_leaves_it_and_meets_the_edge_again():
    rig = homing_rig()
    second = rig.drives[2]
    second.home_between = (-4000 * COUNTS_PER_UNIT, 3000 * COUNTS_PER_UNIT)
    assert rig.arm(wait=20000), (rig.get("state"), rig.get("error"), rig.get("error_node"))
    assert rig.axis(2, "home_edges") >= 2
    assert -285 < rig.offset(2) - (-4000 - HOME_OFFSETS[2]) < 5, rig.offset(2)
    assert all(abs(angle(rig, node)) < 20 and rig.axis(node, "homed") == 1 for node in NODES)
    # It never went further onto the sensor than where it started, and needed no quick stop.
    assert second.highest == 0 and controlwords(rig, 2, 0x0B) == 0
    assert rig.axis(2, "end_units") == HOME_OFFSETS[2] - MARGIN


def test_homing_takes_the_point_where_the_sensor_releases_and_locks_if_it_vanishes():
    rig = homing_rig()
    for drive in rig.drives.values():
        drive.home_hysteresis = 1500 * COUNTS_PER_UNIT
    assert rig.arm(wait=30000), (rig.get("state"), rig.get("error"), rig.get("error_node"))
    for node in NODES:
        assert -285 < rig.offset(node) - (edge(rig, node) - 1500 - HOME_OFFSETS[node]) < 5, (node, rig.offset(node))
    # A sensor that is no longer on after the stop on it gives no reference.
    rig = homing_rig()
    rig.run(700)
    assert rig.run(8000, permit=2000, until=lambda: controlwords(rig, 3, 0x0B) == 1)
    rig.drives[3].home_dead = True
    rig.run(3000, permit=2000)
    assert rig.get("state") == 6 and rig.get("error") == 19 and rig.get("error_node") == 3
    assert rig.axis(3, "homed") == 0


def test_run_past_a_sensor_zone_too_narrow_to_stop_in_locks():
    rig = homing_rig(home_speed_units=27778)
    third = rig.drives[3]
    low = third.home_between[0]
    third.home_between = (low, low + 1000 * COUNTS_PER_UNIT)
    assert not rig.arm(wait=30000)
    assert rig.get("state") == 6 and rig.get("error") == 19 and rig.get("error_node") == 3
    # It was seen, and the axis was stopped a degree or so further on.
    assert rig.axis(3, "home_edges") >= 1 and controlwords(rig, 3, 0x0B) >= 1
    assert third.highest < low + 4000 * COUNTS_PER_UNIT


def test_sensor_coming_on_before_the_search_starts_is_left_backwards():
    rig = homing_rig()
    rig.drives[4].answer_node = False
    rig.run(700)
    assert rig.run(4000, permit=2000, until=lambda: rig.axis(1, "phase") == 2)
    assert rig.get("state") == 2 and rig.axis(1, "home_state") == 2
    # Node 1 is ready and waits for node 4; meanwhile it ends up on its sensor.
    first = rig.drives[1]
    first.home_between = (-100 * COUNTS_PER_UNIT, 3000 * COUNTS_PER_UNIT)
    rig.run(300, permit=2000)
    assert rig.get("state") == 2 and rig.axis(1, "home_active") == 1
    rig.drives[4].answer_node = True
    assert rig.run(30000, permit=2000, until=lambda: rig.get("state") in (4, 6))
    assert rig.get("state") == 4, (rig.get("error"), rig.get("error_node"))
    # No run towards the mechanical end: it backed off and came back only as far as it had stood.
    assert first.highest < 1 and controlwords(rig, 1, 0x0B) == 0
    assert -285 < rig.offset(1) - (-100 - HOME_OFFSETS[1]) < 5, rig.offset(1)


def test_sensor_not_read_often_enough_stops_the_run_before_it_gets_there():
    rig = homing_rig()
    rig.reply_delay = 30
    assert not rig.arm(wait=60000)
    assert rig.get("state") == 6 and rig.get("error") == 19
    for node in NODES:
        assert rig.drives[node].highest < edge(rig, node) * COUNTS_PER_UNIT, node
    rig.run(1000)
    assert all(drive.state == "off" and drive.fault_code == 0x8130 for drive in rig.drives.values())


def test_run_is_watched_from_the_moment_the_start_command_leaves():
    # The fastest allowed run, a late answer to its start command, the sensor just ahead.
    rig = homing_rig(home_speed_units=50000, home_travel_units=400000)
    first = rig.drives[1]
    first.slow_write[0x6040, 0x5F] = 140
    first.home_between = (1500 * COUNTS_PER_UNIT, 4278 * COUNTS_PER_UNIT)
    assert not rig.arm(wait=20000)
    # Locked by this axis, or by another whose sensor could not be read while the answer was awaited.
    assert rig.get("state") == 6 and rig.get("error") == 19
    rig.run(500)
    # Stopped well short of the far side of the zone, not carried past it.
    assert first.highest < 4278 * COUNTS_PER_UNIT, first.highest / COUNTS_PER_UNIT
    # With prompt answers the same run finds its sensor.
    rig = homing_rig(home_speed_units=50000, home_travel_units=400000)
    assert rig.arm(wait=20000), (rig.get("state"), rig.get("error"), rig.get("error_node"))
    assert all(rig.axis(node, "homed") == 1 and 0 < rig.axis(node, "home_gap_ms") <= 41 for node in NODES)


def test_homing_gives_up_when_the_sensor_never_comes():
    rig = homing_rig(home_travel_units=15000)
    rig.drives[3].home_between = None
    assert not rig.arm(wait=20000)
    assert rig.get("state") == 6 and rig.get("error") == 19 and rig.get("error_node") == 3
    assert rig.axis(3, "homed") == 0
    # It went the allowed travel and no further.
    assert 14900 * COUNTS_PER_UNIT < rig.drives[3].max_offset < 15100 * COUNTS_PER_UNIT
    rig.run(1000)
    assert all(drive.state == "off" and drive.fault_code == 0x8130 for drive in rig.drives.values())


def test_permit_dropped_while_homing_stops_and_the_search_starts_again():
    for moment in (lambda rig: rig.axis(1, "home_state") == 2 and rig.drives[1].moving,
                   lambda rig: rig.axis(1, "home_state") == 6 and rig.drives[1].moving):
        rig = homing_rig()
        rig.run(700)
        assert rig.run(20000, permit=2000, until=lambda: moment(rig))
        assert rig.get("state") == 3
        rig.run(6000, until=lambda: rig.get("state") in (0, 6))
        assert rig.get("state") == 0 and rig.get("error") == 0
        assert all(drive.state == "off" and not drive.fault_code and drive.obj[0x1016, 1][0] == 0
                   for drive in rig.drives.values())
        assert rig.axis(1, "homed") == 0
        assert rig.arm(wait=20000), (rig.get("state"), rig.get("error"), rig.get("error_node"))
        for node in NODES:
            assert -285 < rig.offset(node) - (edge(rig, node) - HOME_OFFSETS[node]) < 5, (node, rig.offset(node))
            assert rig.axis(node, "homed") == 1


def test_restarted_drive_is_homed_again_and_the_others_are_not():
    rig = homing_rig()
    assert rig.arm(wait=20000)
    rig.run(5000, until=lambda: rig.get("state") in (0, 6))
    assert rig.get("state") == 0
    rig.drives[1].nmt = 127
    rig.inject(0x701, b"\x00")
    assert rig.arm(wait=20000), (rig.get("state"), rig.get("error"), rig.get("error_node"))
    assert controlwords(rig, 1, 0x0B) == 3 and all(controlwords(rig, node, 0x0B) == 2 for node in (2, 3, 4))
    assert all(abs(angle(rig, node)) < 20 and rig.axis(node, "homed") == 1 for node in NODES)


def test_axis_left_out_of_homing_keeps_its_place_and_trouble_while_homing_locks():
    rig = homing_rig(home_mask=0b0101)
    assert rig.arm(wait=20000)
    assert rig.offset(2) == 0 and rig.offset(4) == 0
    assert rig.axis(1, "homed") == 1 and rig.axis(2, "homed") == 0 and rig.get("ready_mask") == 15
    rig = homing_rig()
    rig.run(700)
    assert rig.run(8000, permit=2000, until=lambda: controlwords(rig, 2, 0x0B) == 1)
    rig.drives[2].answer = False
    rig.run(1500, permit=2000)
    # The silent axis, or another one whose sensor could not be read meanwhile.
    assert rig.get("state") == 6 and rig.get("error") in (4, 19)
    assert all(rig.drives[node].state == "off" and rig.drives[node].fault_code == 0x8130 for node in (1, 3, 4))


WHEEL_START = [(0x6040, 0, 6), (0x6060, 0, 3), (0x200F, 0, 1), (0x2000, 0, 500), (0x6040, 0, 7), (0x6040, 0, 15)]


def wheel_rig(**extra):
    rig = Rig()
    rig.config(**dict({"hub_on": 1, "hub_rpm": 30}, **extra))
    return rig


def wheels_running(rig, wait=3000):
    """Wait for the wheel drives to be enabled, then let the resting sticks be seen once."""
    if not rig.run(wait, permit=2000, until=lambda: rig.hub("state") in (4, 6, 7)) or rig.hub("state") != 4:
        return False
    rig.run(100, permit=2000)
    return rig.hub("released") == 1


def targets(rig):
    """Commanded rpm as (right front, left front, left rear, right rear)."""
    return tuple(rig.hubs[5].target) + tuple(rig.hubs[6].target)


def test_wheels_are_enabled_once_steering_runs_and_follow_the_drive_sticks():
    rig = wheel_rig()
    assert rig.arm() and wheels_running(rig)
    for hub in rig.hubs.values():
        assert hub.writes[:6] == WHEEL_START and set(hub.writes[6:]) == {(0x60FF, 3, 0)}
        assert hub.low == 0x27 and hub.mode == 3 and hub.sync == 1 and hub.watchdog == 500
    # Forward: every wheel forwards, the mirror-mounted right-hand motors run negative.
    rig.run(400, permit=2000, drive=2000)
    assert 15 <= rig.hub("left_rpm") <= 24 and rig.hub("left_rpm") == rig.hub("right_rpm")
    rig.run(1600, permit=2000, drive=2000)
    assert targets(rig) == (-30, 30, 30, -30) and rig.hub("left_rpm") == 30
    assert rig.hub("speed_5_1") == -300 and rig.hub("speed_6_1") == 300 and rig.hub("status_5") == 0x14271427
    # A centred stick slows the wheels down, at 50 rpm/s; the drives stay enabled.
    rig.run(100, permit=2000)
    assert 24 <= rig.hub("left_rpm") <= 26 and targets(rig)[1] == rig.hub("left_rpm")
    rig.run(600, permit=2000)
    assert targets(rig) == (0, 0, 0, 0) and all(hub.low == 0x27 for hub in rig.hubs.values())
    rig.run(1600, permit=2000, drive=1000)
    assert targets(rig) == (30, -30, -30, 30)
    rig.run(100, permit=2000)
    # With steering in service the other stick never mixes into the drive, moving or standing
    # (turning on the spot is switched off in this set-up).
    rig.run(1600, permit=2000, drive=2000, turn=2000)
    assert targets(rig) == (-30, 30, 30, -30)
    rig.run(100, permit=2000)
    rig.run(2500, permit=2000, turn=2000)
    assert targets(rig) == (0, 0, 0, 0) and rig.get("spin") == 0
    # Steering and driving at the same time.
    rig.run(3000, permit=2000, steer=2000, drive=2000)
    assert rig.get("state") == 4 and rig.hub("state") == 4 and rig.get("error") == 0
    assert all(abs(rig.offset(node) - RANGE) < 1.0 for node in NODES) and targets(rig) == (-30, 30, 30, -30)
    assert all(hub.max_speed <= 30.01 for hub in rig.hubs.values())
    assert not any(write == (0x6040, 0, 2) for hub in rig.hubs.values() for write in hub.writes)


def test_wheels_speed_up_and_slow_down_at_the_chosen_rates():
    rig = wheel_rig(hub_rpm=300, hub_accel=100, hub_decel=200)
    assert rig.arm() and wheels_running(rig)
    mark = len(rig.wheel_frames)
    rig.run(1500, permit=2000, drive=2000)
    assert 135 <= rig.hub("left_rpm") <= 150
    rig.run(2000, permit=2000, drive=2000)
    assert targets(rig) == (-300, 300, 300, -300)
    # Released at full speed: down at 200 rpm/s, not at once.
    rig.run(500, permit=2000)
    assert 195 <= rig.hub("left_rpm") <= 215
    rig.run(1300, permit=2000)
    assert targets(rig) == (0, 0, 0, 0)
    # Full reverse from full forward: down to a stop first, then up the other way.
    rig.run(3500, permit=2000, drive=2000)
    rig.run(1000, permit=2000, drive=1000)
    assert 90 <= rig.hub("left_rpm") <= 115
    rig.run(1000, permit=2000, drive=1000)
    assert -55 <= rig.hub("left_rpm") <= -38
    # No target ever jumps: 200 rpm/s is 8 rpm in a 40 ms cycle.
    sent = [int.from_bytes(data[4:6], "little", signed=True) for _, ident, data in rig.wheel_frames[mark:]
            if ident == 0x605 and data[:4] == bytes.fromhex("23ff6003")]
    assert len(sent) > 200 and max(abs(b - a) for a, b in zip(sent, sent[1:])) <= 10
    assert rig.get("state") == 4 and rig.get("error") == 0 and rig.hub("state") == 4


def test_steering_acceleration_setting_and_a_long_slow_move():
    rig = Rig()
    rig.config(accel_units=27778)
    assert rig.arm()
    for index, value in ((0x6083, 27778), (0x6084, 27778), (0x6085, 69445)):
        assert [v for i, _, v in rig.sdo_writes(1) if i == index][-1] == value
    rig.run(4000, steer=2000, permit=2000)
    assert rig.get("state") == 4 and all(abs(rig.offset(node) - RANGE) < 1.0 for node in NODES)
    # 90 degrees at 10 degrees/s2 takes six seconds although the profile speed is 180 degrees/s:
    # the time allowed for a move counts the acceleration.
    rig = Rig()
    rig.config(range_units=250000, speed_units=500000, accel_units=27778)
    assert rig.arm()
    rig.run(8000, steer=2000, permit=2000)
    assert rig.get("state") == 4 and rig.get("error") == 0
    assert all(abs(rig.offset(node) - 250000) < 1.0 for node in NODES)
    assert [v for i, _, v in rig.sdo_writes(1) if i == 0x6085][-1] == 69445
    # A switch stop near the top of the way back: the quick stop takes 1.7 s at this
    # setting, and that is not mistaken for an axis that does not stop.
    rig.run(4200, steer=1000, permit=2000)
    assert max(abs(rig.drives[node].velocity) for node in NODES) > 100000
    started = rig.now
    rig.run(8000, until=lambda: rig.get("state") in (0, 6))
    assert rig.get("state") == 0 and rig.get("error") == 0 and rig.now - started > 1600


def test_stop_and_lock_record_what_they_interrupted():
    rig = Rig()
    assert rig.arm()
    rig.run(2000, permit=1300, until=lambda: rig.get("state") == 0)
    assert rig.get("state") == 0 and rig.get("stop_state") == 4 and rig.get("stop_permit") == 1300
    assert rig.arm()
    rig.rc_on = False
    rig.run(400, permit=2000)
    assert rig.get("state") == 6 and rig.get("error") == 1 and rig.get("lock_state") == 4
    assert 100 <= rig.get("lock_rc_age") <= 125


def test_wheel_speed_limit_setting():
    rig = wheel_rig(hub_rpm=12)
    assert rig.arm() and wheels_running(rig)
    rig.run(1500, permit=2000, drive=2000)
    assert targets(rig) == (-12, 12, 12, -12)
    rig.run(100, permit=2000)
    rig.run(1500, permit=2000, drive=1750)
    assert targets(rig) == (-6, 6, 6, -6)


def test_wheels_wait_for_resting_drive_sticks_and_start_from_zero():
    rig = wheel_rig()
    rig.run(700)
    rig.run(100, permit=2000)
    assert rig.get("state") == 2
    assert rig.run(8000, permit=2000, drive=2000, until=lambda: rig.get("state") == 4)
    # Pushed before the wheel drives were prepared: nothing is sent to them.
    rig.run(1500, permit=2000, drive=2000)
    assert rig.hub("state") == 1 and not any(0x605 <= ident <= 0x606 for _, ident, _, _ in rig.frames)
    rig.run(60, permit=2000)
    assert rig.hub("state") in (2, 3)
    # Pushed while they are being enabled: they stay at zero until the sticks rest once.
    assert rig.run(3000, permit=2000, drive=2000, until=lambda: rig.hub("state") == 4)
    rig.run(1000, permit=2000, drive=2000)
    assert targets(rig) == (0, 0, 0, 0) and rig.hub("released") == 0
    rig.run(100, permit=2000)
    rig.run(1500, permit=2000, drive=2000)
    assert targets(rig) == (-30, 30, 30, -30)


def test_switch_stop_brings_the_wheels_to_rest_releases_them_and_rearms():
    rig = wheel_rig()
    assert rig.arm() and wheels_running(rig)
    rig.run(1600, permit=2000, drive=2000)
    rig.run(6000, drive=2000, until=lambda: rig.get("state") in (0, 6))
    assert rig.get("state") == 0 and rig.get("error") == 0 and rig.hub("state") == 0
    for hub in rig.hubs.values():
        # Zero target first, 06 only with the wheels standing, no quick stop.
        assert hub.writes[-2:] == [(0x60FF, 3, 0), (0x6040, 0, 6)] and hub.low == 0x21
        assert hub.released_at <= 2.0 and not any(write == (0x6040, 0, 2) for write in hub.writes)
    assert all(drive.state == "off" and not drive.fault_code for drive in rig.drives.values())
    sent = len(rig.frames)
    writes = {node: len(rig.sdo_writes(node)) for node in NODES}
    rig.run(2000)
    assert all(not remote and 0x601 <= ident <= 0x604 and data[0] == 0x40
               for _, ident, remote, data in rig.frames[sent:])
    assert all(len(rig.sdo_writes(node)) == writes[node] for node in NODES)
    assert rig.arm() and wheels_running(rig)
    rig.run(1600, permit=2000, drive=1000)
    assert targets(rig) == (30, -30, -30, 30)
    # Wheels that keep turning are not released: they get the quick stop and everything locks.
    for hub in rig.hubs.values():
        hub.rate = 0.002
    started = rig.now
    rig.run(6000, until=lambda: rig.get("state") in (0, 6))
    assert rig.get("state") == 6 and rig.get("error") == 20 and rig.hub("error") == 5
    assert 2500 < rig.now - started < 3200
    rig.run(200)
    assert all(hub.low == 0x07 and (0x6040, 0, 6) not in hub.writes[-3:] for hub in rig.hubs.values())


def test_wheels_are_left_out_when_they_or_the_steering_are_not_fit():
    # Still enabled after an interrupted run: with zero fault, speed, target
    # and torque it is first returned to 06, then prepared normally.
    rig = wheel_rig()
    rig.hubs[6].low = 0x07
    assert rig.arm() and wheels_running(rig)
    assert (0x6040, 0, 6) in rig.hubs[6].writes
    # An enabled drive that is still moving is never written or recovered.
    rig = wheel_rig()
    rig.hubs[6].low = 0x07
    rig.hubs[6].speed[0] = 10
    rig.hubs[6].rate = 0
    assert rig.arm()
    rig.run(1500, permit=2000)
    assert rig.get("state") == 4 and rig.hub("state") == 6 and rig.hub("error") == 3 and rig.hub("error_node") == 6
    assert not any(write[0] == 0x6040 for hub in rig.hubs.values() for write in hub.writes)
    # Not answering, or refusing an object, before anything was switched on.
    for spoil, error in ((lambda hub: setattr(hub, "answer", False), 1), (lambda hub: hub.abort.add((0x200F, 0)), 2),
                         (lambda hub: setattr(hub, "fault", 0x0004), 3)):
        rig = wheel_rig()
        spoil(rig.hubs[5])
        assert rig.arm()
        rig.run(1500, permit=2000, drive=2000)
        assert rig.get("state") == 4 and rig.hub("state") == 6 and rig.hub("error") == error, error
        assert not any(write in ((0x6040, 0, 7), (0x6040, 0, 15)) for hub in rig.hubs.values() for write in hub.writes)
    # A steering axis left out: the wheel drives are not even asked.
    rig = wheel_rig()
    rig.drives[3].answer = False
    assert rig.arm()
    rig.run(1500, permit=2000)
    assert rig.get("state") == 4 and rig.hub("state") == 6 and rig.hub("error") == 6
    assert not any(0x605 <= ident <= 0x606 for _, ident, _, _ in rig.frames)


def test_wheel_trouble_while_enabled_stops_everything():
    def racing(hub):
        hub.target = [50, 0]
        hub.write = lambda index, sub, value: None

    cases = ((lambda hub: setattr(hub, "answer", False), 1), (lambda hub: setattr(hub, "fault", 0x0004), 3),
             (lambda hub: setattr(hub, "low", 0x23), 3), (racing, 4))
    for spoil, error in cases:
        rig = wheel_rig()
        assert rig.arm() and wheels_running(rig)
        rig.run(1600, permit=2000, drive=2000)
        spoil(rig.hubs[6])
        rig.run(1500, permit=2000, drive=2000)
        assert rig.get("state") == 6 and rig.get("error") == 20 and rig.get("error_node") == 6, error
        assert rig.hub("state") == 7 and rig.hub("error") == error and rig.hub("error_node") == 6
        # The wheel drives are stopped before the steering axes.
        after = [(ident, data) for at, ident, _, data in rig.frames
                 if at >= rig.get("lock_ms") and 0x601 <= ident <= 0x606 and data[0] != 0x40]
        assert [ident for ident, _ in after][:8] == [0x605, 0x606, 0x601, 0x602, 0x603, 0x604, 0x605, 0x606], error
        assert all(data[:5] == bytes.fromhex("2b40600002") for _, data in after[:2])
        assert all(data[:5] == bytes.fromhex("2b4060000b") for _, data in after[2:6])
        assert all(data == bytes.fromhex("23ff600300000000") for _, data in after[6:8])
        assert rig.hubs[5].low == 0x07 and rig.hubs[5].target == [0, 0]
        rig.run(1000)
        assert all(drive.fault_code == 0x8130 for drive in rig.drives.values())


def test_wheel_feedback_above_400_rpm_locks():
    rig = wheel_rig(hub_rpm=300)
    assert rig.arm() and wheels_running(rig)
    rig.hubs[6].target = [410, 0]
    rig.hubs[6].write = lambda index, sub, value: None
    rig.run(1500, permit=2000)
    assert rig.get("state") == 6 and rig.get("error") == 20
    assert rig.hub("error") == 4 and rig.hub("error_node") == 6


def test_steering_trouble_or_signal_loss_stops_the_wheels_too():
    for spoil in (lambda rig: rig.drives[2].fault(0x8611), lambda rig: setattr(rig, "rc_on", False)):
        rig = wheel_rig()
        assert rig.arm() and wheels_running(rig)
        rig.run(1600, permit=2000, drive=2000)
        spoil(rig)
        rig.run(1000, permit=2000, drive=2000)
        assert rig.get("state") == 6 and rig.get("error") in (1, 8) and rig.hub("state") == 7
        assert all(hub.low == 0x07 and hub.target == [0, 0] and hub.writes[-2:] == [(0x6040, 0, 2), (0x60FF, 3, 0)]
                   for hub in rig.hubs.values())
        # Nothing but the locked-state read-out afterwards, and no way back without a reset.
        rig.rc_on = True
        rig.run(1500)
        rig.run(1500, permit=2000, drive=2000)
        assert rig.get("state") == 6 and all(hub.low == 0x07 for hub in rig.hubs.values())


def test_locked_wheel_drive_that_missed_its_stop_is_stopped_again_or_left_to_its_own_watchdog():
    rig = wheel_rig()
    assert rig.arm() and wheels_running(rig)
    rig.run(1600, permit=2000, drive=2000)
    rig.hubs[6].lost_stops = 2
    rig.drives[2].fault(0x8611)
    rig.run(1500, permit=2000, drive=2000)
    assert rig.get("state") == 6 and rig.hubs[5].low == 0x07
    # Node 6 was read as still enabled and stopped a second time.
    assert rig.hubs[6].low == 0x07 and rig.hubs[6].target == [0, 0]
    rig = wheel_rig()
    assert rig.arm() and wheels_running(rig)
    rig.run(1600, permit=2000, drive=2000)
    rig.hubs[6].lost_stops = 1000
    rig.drives[2].fault(0x8611)
    rig.run(3000, permit=2000, drive=2000)
    assert rig.get("state") == 6 and rig.hubs[6].low == 0x27
    # Three attempts, then silence towards that drive; the other is still read.
    to_six = [at for at, ident, _ in rig.wheel_frames if ident == 0x606 and at >= rig.get("lock_ms")]
    assert rig.hubs[6].lost_stops == 1000 - 6 and to_six[-1] < rig.now - 1500
    assert any(ident == 0x605 and at > rig.now - 1500 for at, ident, _ in rig.wheel_frames)


def test_wheels_that_do_not_release_lock():
    rig = wheel_rig()
    assert rig.arm() and wheels_running(rig)
    rig.hubs[5].no_release = True
    rig.run(4000, until=lambda: rig.get("state") in (0, 6))
    assert rig.get("state") == 6 and rig.get("error") == 20 and rig.hub("error") == 5 and rig.hub("error_node") == 5
    rig.run(200)
    assert rig.hubs[5].low == 0x07 and rig.hubs[6].writes[-2:] == [(0x6040, 0, 2), (0x60FF, 3, 0)]


def test_wheels_start_only_after_centre_finding():
    rig = homing_rig(hub_on=1, hub_rpm=30)
    rig.run(700)
    rig.run(100, permit=2000)
    assert rig.run(30000, permit=2000, drive=2000, until=lambda: rig.get("state") in (4, 6))
    assert rig.get("state") == 4 and not any(0x605 <= ident <= 0x606 for _, ident, _, _ in rig.frames)
    assert wheels_running(rig)
    rig.run(1600, permit=2000, drive=2000)
    assert targets(rig) == (-30, 30, 30, -30)
    # Arming needs all three sticks at rest.
    rig = wheel_rig()
    rig.run(700)
    rig.run(3000, permit=2000, turn=1000)
    assert rig.get("state") == 0
    assert all(not remote and 0x601 <= ident <= 0x604 and data[0] == 0x40
               for _, ident, remote, data in rig.frames)
    assert all(not rig.sdo_writes(node) for node in NODES)


SPIN = 30000


def spin_rig(**extra):
    return wheel_rig(**dict({"hold": 1, "range_units": 40000, "speed_units": 27778, "spin_units": SPIN,
                             "spin_rpm": 20}, **extra))


def x_error(rig):
    """Largest distance of any wheel from its place in the X, which is the same for both
    directions of turning (nodes not inverted in the rig: positive is to the right, so
    right front and left rear, which go left, are negative)."""
    return max(abs(rig.offset(node) - (SPIN if node in (1, 3) else -SPIN)) for node in NODES)


def test_turning_on_the_spot_steers_into_the_x_before_the_wheels_run_and_back_after_they_stop():
    rig = spin_rig()
    assert rig.arm() and wheels_running(rig)
    rig.run(1000, permit=2000)
    # Left stick to the left. Nothing reaches the wheels until all four stand in the X.
    assert rig.run(6000, permit=2000, turn=1000, until=lambda: any(hub.target != [0, 0] for hub in rig.hubs.values()))
    assert rig.get("spin") == 2 and x_error(rig) < 1.0, [rig.offset(node) for node in NODES]
    rig.run(1500, permit=2000, turn=1000)
    # Turning left: left side backwards, right side forwards, at the turning speed.
    assert rig.hub("left_rpm") == -20 and rig.hub("right_rpm") == 20 and targets(rig) == (-20, -20, -20, -20)
    # Meanwhile the steering stick and the drive stick do nothing.
    rig.run(1500, permit=2000, turn=1000, steer=2000, drive=2000)
    assert x_error(rig) < 1.0 and targets(rig) == (-20, -20, -20, -20) and rig.get("demand_units") == 0
    # Released: the wheels stop first; the steering only moves once they stand.
    assert rig.run(6000, permit=2000, until=lambda: any(drive.moving for drive in rig.drives.values()))
    assert rig.get("spin") == 4 and targets(rig) == (0, 0, 0, 0)
    assert all(abs(speed) < 0.2 for hub in rig.hubs.values() for speed in hub.speed)
    assert rig.run(6000, permit=2000, until=lambda: rig.get("spin") == 0)
    assert all(abs(rig.offset(node)) < 1.0 for node in NODES) and rig.get("state") == 4
    # Then the steering stick works again from straight ahead, and driving is plain.
    rig.run(1000, permit=2000, steer=2000)
    rig.run(2500, permit=2000)
    held = rig.offset(1)
    assert 8000 < held < 20000 and all(abs(rig.offset(node) - held) < 300 for node in NODES)
    rig.run(1600, permit=2000, drive=2000)
    assert targets(rig) == (-30, 30, 30, -30) and rig.get("spin") == 0
    # The other way round the X is the same and the wheels run the other way.
    rig.run(1500, permit=2000)
    rig.run(4000, permit=2000, turn=2000)
    assert rig.get("spin") == 2 and x_error(rig) < 1.0 and targets(rig) == (20, 20, 20, 20)


def test_full_speed_spin_slows_to_rest_before_steering_back():
    rig = Rig(shipped=True)
    place_sensors(rig, 3000)
    assert rig.arm(wait=30000) and wheels_running(rig)
    rig.run(1000, permit=2000)
    assert rig.run(15000, permit=2000, turn=1000, until=lambda: rig.get("spin") == 2)
    rig.run(3000, permit=2000, turn=1000)
    assert targets(rig) == (-148, -148, -148, -148)
    aligned = [angle(rig, node) for node in NODES]
    rig.run(1000, permit=2000)
    assert rig.get("spin") == 3 and -110 <= rig.hub("left_rpm") <= -90
    assert all(abs(angle(rig, node) - offset) < 300 for node, offset in zip(NODES, aligned))
    assert rig.run(7000, permit=2000, until=lambda: rig.get("spin") == 4)
    assert targets(rig) == (0, 0, 0, 0)
    assert all(abs(speed) < 0.2 for hub in rig.hubs.values() for speed in hub.speed)
    assert rig.get("state") == 4 and rig.get("error") == 0


def test_turn_stick_does_nothing_while_driving_and_turning_starts_only_from_rest():
    rig = spin_rig()
    assert rig.arm() and wheels_running(rig)
    rig.run(1600, permit=2000, drive=2000)
    rig.run(3000, permit=2000, drive=2000, turn=1000)
    assert rig.get("spin") == 0 and targets(rig) == (-30, 30, 30, -30)
    assert all(abs(rig.offset(node)) < 1.0 for node in NODES)
    # Drive stick released with the turn stick still held: first the wheels stand, then the X.
    slow = rig.hubs[5]
    slow.rate = 0.02
    assert rig.run(8000, permit=2000, turn=1000, until=lambda: rig.get("spin") == 1)
    assert all(abs(speed) < 0.3 for hub in rig.hubs.values() for speed in hub.speed)
    # Let go while still steering into the X: back to straight ahead, the wheels never ran.
    rig.run(200, permit=2000, turn=1000)
    writes = [len(hub.writes) for hub in rig.hubs.values()]
    assert rig.run(6000, permit=2000, until=lambda: rig.get("spin") == 0)
    assert all(abs(rig.offset(node)) < 1.0 for node in NODES)
    assert all(set(hub.writes[count:]) <= {(0x60FF, 3, 0)} for hub, count in zip(rig.hubs.values(), writes))


def test_stop_in_the_x_straightens_the_wheels_at_the_next_permit():
    rig = spin_rig()
    assert rig.arm() and wheels_running(rig)
    rig.run(1000, permit=2000)
    rig.run(5000, permit=2000, turn=2000)
    assert rig.get("spin") == 2 and x_error(rig) < 1.0
    rig.run(6000, turn=2000, until=lambda: rig.get("state") in (0, 6))
    assert rig.get("state") == 0 and all(hub.low == 0x21 for hub in rig.hubs.values())
    assert x_error(rig) < 600
    assert rig.arm()
    assert rig.get("spin") == 4
    assert rig.run(6000, permit=2000, steer=2000, until=lambda: rig.get("spin") == 0)
    assert all(abs(rig.offset(node)) < 1.0 for node in NODES)


def test_wheel_pushed_out_of_the_x_stops_the_turning_until_it_is_back():
    rig = spin_rig()
    assert rig.arm() and wheels_running(rig)
    rig.run(1000, permit=2000)
    rig.run(4000, permit=2000, turn=1000)
    assert rig.get("spin") == 2 and targets(rig) == (-20, -20, -20, -20)
    first = rig.drives[1]
    first.pos += 6000 * COUNTS_PER_UNIT
    rig.run(1500, permit=2000, turn=1000)
    assert rig.get("spin") == 1 and targets(rig) == (0, 0, 0, 0) and rig.get("state") == 4
    first.pos -= 6000 * COUNTS_PER_UNIT
    rig.run(2500, permit=2000, turn=1000)
    assert rig.get("spin") == 2 and targets(rig) == (-20, -20, -20, -20)


def test_wheels_that_keep_turning_after_a_spin_get_the_quick_stop():
    rig = spin_rig()
    assert rig.arm() and wheels_running(rig)
    rig.run(1000, permit=2000)
    rig.run(4000, permit=2000, turn=1000)
    assert rig.get("spin") == 2
    for hub in rig.hubs.values():
        hub.rate = 0.0005
    started = rig.now
    assert rig.run(8000, permit=2000, until=lambda: rig.get("state") == 6)
    assert rig.get("error") == 20 and rig.hub("error") == 5 and 3000 < rig.now - started < 3600
    # The steering never moved while the wheels were still turning.
    assert x_error(rig) < 600
    rig.run(200)
    assert all(hub.low == 0x07 for hub in rig.hubs.values())


def test_wheel_left_in_the_x_and_then_out_of_service_keeps_the_wheel_drives_off():
    rig = spin_rig()
    assert rig.arm() and wheels_running(rig)
    rig.run(1000, permit=2000)
    rig.run(4000, permit=2000, turn=1000)
    assert rig.get("spin") == 2
    rig.run(6000, turn=1000, until=lambda: rig.get("state") in (0, 6))
    assert rig.get("state") == 0
    # Armed again without node 4, which still stands in the X.
    rig.config(axis_mask=0b0111)
    assert rig.arm()
    assert rig.run(6000, permit=2000, until=lambda: rig.get("spin") == 0)
    rig.run(2000, permit=2000, drive=2000)
    assert rig.hub("state") == 6 and rig.hub("error") == 6 and targets(rig) == (0, 0, 0, 0)
    assert all(abs(rig.offset(node)) < 1.0 for node in (1, 2, 3)) and abs(rig.offset(4) - SPIN) < 600
    rig.run(6000, until=lambda: rig.get("state") in (0, 6))
    # With all four back in service it is straightened and the wheel drives come on again.
    rig.config(axis_mask=0b1111)
    assert rig.arm() and rig.get("spin") == 4
    assert rig.run(6000, permit=2000, until=lambda: rig.get("spin") == 0)
    assert all(abs(rig.offset(node)) < 1.0 for node in NODES) and wheels_running(rig)


def test_no_turning_on_the_spot_when_a_wheel_cannot_reach_its_place_in_the_x():
    # The range is smaller than the X angle: the wheels go as far as allowed and never run.
    rig = spin_rig(range_units=20000)
    assert rig.arm() and wheels_running(rig)
    rig.run(1000, permit=2000)
    rig.run(5000, permit=2000, turn=1000)
    assert rig.get("spin") == 1 and targets(rig) == (0, 0, 0, 0) and rig.get("state") == 4
    assert all(abs(abs(rig.offset(node)) - 20000) < 1.0 for node in NODES)
    assert rig.run(6000, permit=2000, until=lambda: rig.get("spin") == 0)
    # Nor with a steering axis out of service: the wheel drives are then not even enabled.
    rig = spin_rig()
    rig.drives[2].answer = False
    assert rig.arm()
    rig.run(3000, permit=2000, turn=1000)
    assert rig.get("spin") == 0 and rig.hub("state") == 6


def test_wheels_alone():
    rig = wheel_rig(axis_mask=0)
    assert rig.arm() and wheels_running(rig)
    rig.run(1600, permit=2000, drive=2000)
    assert targets(rig) == (-30, 30, 30, -30)
    # Without steering axes the old differential mix remains: left stick to the right
    # runs the left side forwards and the right side backwards.
    rig.run(100, permit=2000)
    rig.run(1600, permit=2000, turn=2000)
    assert targets(rig) == (30, 30, 30, 30) and rig.hub("left_rpm") == 30 and rig.hub("right_rpm") == -30
    rig.run(100, permit=2000)
    rig.run(1600, permit=2000, drive=2000, turn=2000)
    assert targets(rig) == (0, 30, 30, 0)
    rig.run(100, permit=2000)
    assert not any(ident == 0 for _, ident, _, _ in rig.frames)
    assert all(not rig.sdo_writes(node) for node in NODES)
    rig.run(4000, until=lambda: rig.get("state") in (0, 6))
    assert rig.get("state") == 0 and all(hub.low == 0x21 for hub in rig.hubs.values())


def test_signal_loss_locks_quick_stops_and_never_rearms():
    rig = Rig()
    rig.config(range_units=2000, speed_units=1667)
    assert rig.arm()
    rig.run(700, steer=2000, permit=2000)
    rig.rc_on = False
    assert rig.run(400, until=lambda: rig.get("state") == 6)
    rig.run(300)
    assert rig.get("error") == 1 and rig.get("heartbeat_on") == 0
    for node in NODES:
        assert controlwords(rig, node, 0x0B) == 1 and rig.drives[node].state == "quick"
    after = [frame for frame in rig.frames if frame[0] >= rig.get("lock_ms")]
    writes = [data for _, ident, _, data in after if 0x601 <= ident <= 0x604 and data[0] != 0x40]
    assert len(writes) == 4 and all(data[:5] == bytes.fromhex("2b4060000b") for data in writes)
    assert not any(ident in (0, 0x77F) for _, ident, _, _ in after)
    rig.run(1000)
    assert all(drive.fault_code == 0x8130 for drive in rig.drives.values())
    assert rig.axis(1, "fault_code") == 0x8130
    rig.rc_on = True
    # Returning signal alone must not clear the lock; the manual clear path
    # also requires all sticks centred.
    rig.run(1500, steer=1700)
    rig.run(1500, steer=1700, permit=2000)
    assert rig.get("state") == 6 and all(controlwords(rig, node, 6) == 1 for node in NODES)


def test_locked_state_can_clear_faults_once_after_stop_then_permit():
    rig = Rig()
    assert rig.arm()
    rig.run(500, steer=2000, permit=2000)
    rig.drives[1].fault(0x8611)
    rig.hubs[5].fault = 0x00080000
    assert rig.run(1200, permit=2000, until=lambda: rig.get("state") == 6)
    # One manual stop->permit cycle while locked performs one clear attempt only.
    rig.run(600, permit=1000)
    rig.run(800, permit=2000)
    assert rig.run(2000, permit=2000, until=lambda: rig.get("state") == 0)
    assert rig.get("state") == 0 and rig.get("error") == 0 and rig.hub("error") == 0
    assert all(controlwords(rig, node, 0x80) >= 1 and controlwords(rig, node, 0) >= 1 for node in NODES)
    assert all(rig.drives[node].obj[0x1016, 1][0] == 0 for node in NODES)
    assert all(hub_controlwords(rig, node, 0x80) >= 1 for node in (5, 6))
    # Clearing does not auto-run; it still needs a fresh stop->permit arming cycle.
    rig.run(700, permit=1000)
    assert rig.run(3000, permit=2000, until=lambda: rig.get("state") == 4)
    assert rig.get("state") == 4 and rig.get("arm_count") == 2


def test_single_corrupt_frame_is_tolerated():
    rig = Rig()
    assert rig.arm()
    rig.feed(1500, 2000, corrupt=True)
    rig.run(500, permit=2000)
    assert rig.get("state") == 4 and rig.word(rig.symbols["g_rc"] + 8) == 1


def test_drive_fault_limit_or_lost_enable_stops_every_axis():
    cases = (
        (lambda d: d.fault(0x8611), 8),
        (lambda d: setattr(d, "inputs", 0x1000101), 10),
        (lambda d: setattr(d, "state", "on"), 9),
        (lambda d: setattr(d, "answer", False), 4),
    )
    for inject, error in cases:
        rig = Rig()
        assert rig.arm()
        rig.run(300, permit=2000)
        inject(rig.drives[4])
        rig.run(1000, permit=2000)
        assert rig.get("state") == 6 and rig.get("error") == error and rig.get("error_node") == 4
        # Quick stop first; the drives' own heartbeat consumer then disables them.
        assert all(controlwords(rig, node, 0x0B) == 1 and rig.drives[node].state == "off" and
                   rig.drives[node].fault_code == 0x8130 for node in (1, 2, 3)), error


def test_missing_setpoint_acknowledge_locks_without_repeating_the_start():
    rig = Rig()
    assert rig.arm()
    rig.drives[1].set_ack = False
    rig.run(2000, steer=2000, permit=2000)
    assert rig.get("state") == 6 and rig.get("error") == 13 and rig.get("error_node") == 1
    assert controlwords(rig, 1, 0x5F) == 1


def test_stalled_move_overshoot_and_enable_jump_lock():
    rig = Rig()
    assert rig.arm()
    rig.drives[2].stall = True
    rig.run(7000, steer=2000, permit=2000)
    assert rig.get("state") == 6 and rig.get("error") == 14 and rig.get("error_node") == 2
    rig = Rig()
    assert rig.arm()
    rig.drives[3].overshoot = 12000
    rig.run(3000, steer=2000, permit=2000)
    assert rig.get("state") == 6 and rig.get("error") == 11 and rig.get("error_node") == 3
    rig = Rig()
    rig.drives[1].enable_jump = 1000
    assert not rig.arm()
    assert rig.get("state") == 6 and rig.get("error") == 11 and rig.get("error_node") == 1
    rig = Rig()
    rig.drives[1].enable_jump = 109
    assert rig.arm()


def test_bus_off_and_drive_reboot_lock():
    rig = Rig()
    assert rig.arm()
    rig.bus_off = True
    rig.run(100, permit=2000)
    assert rig.get("state") == 6 and rig.get("error") == 3
    rig = Rig()
    assert rig.arm()
    rig.inject(0x703, b"\x00")
    rig.run(100, permit=2000)
    assert rig.get("state") == 6 and rig.get("error") == 16 and rig.get("error_node") == 3


def test_standstill_speed_jitter_does_not_block_or_lock():
    rig = Rig()
    for drive in rig.drives.values():
        drive.jitter = True
    assert rig.arm()
    rig.run(4000, steer=2000, permit=2000)
    rig.run(4000, steer=1000, permit=2000)
    assert rig.get("state") == 4
    assert all(abs(rig.offset(node) + RANGE) < 1.0 for node in NODES)


def test_stick_held_during_preflight_cancels_the_permit_cycle():
    rig = Rig()
    install_absolute_zeros(rig, (50000, 100000, 150000, 200000))
    rig.call("SteerCalibration_Init")
    rig.run(700)
    rig.run(100, permit=2000)
    assert rig.get("state") == 2
    rig.run(100, steer=2000, permit=2000)
    assert rig.get("state") in (0, 5)
    assert rig.run(8000, steer=2000, permit=1000, until=lambda: rig.get("state") in (0, 1, 6))
    assert rig.get("state") in (0, 1)
    assert all(rig.offset(node) == 0 for node in NODES)


if __name__ == "__main__":
    for name, test in list(globals().items()):
        if name.startswith("test_"):
            test()
            print("PASS", name)
