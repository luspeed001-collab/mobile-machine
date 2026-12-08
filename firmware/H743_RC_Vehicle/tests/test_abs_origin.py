from vehicle_rig import Rig
import struct

KEY = 0x4142534F


def words(rig, address, count):
    return struct.unpack("<" + "I" * count, rig.u.mem_read(address, count * 4))


def request(rig, command, sequence=1):
    address = rig.symbols["g_abs_origin"]
    key = KEY ^ sequence ^ command
    rig.u.mem_write(address, struct.pack("<4I", command, key, sequence, 0))
    rig.call("RC_AbsOriginPoll")
    return address


def test_rejects_before_safe_wait_state():
    rig = Rig()
    address = request(rig, 2)
    data = words(rig, address, 8)
    assert data[3] == 1 and data[4] == 0xE3 and data[5] == 0
    assert not any(write[0] == 0x2015 for node in (1, 2, 3, 4) for write in rig.drives[node].writes)


def test_probes_without_writing():
    rig = Rig()
    rig.run(700)
    address = request(rig, 1)
    assert rig.run(5000, until=lambda: words(rig, address, 8)[5] == 0)
    data = words(rig, address, 28)
    assert data[4] == 0 and data[8:12] == (1, 1, 1, 1)
    assert not any(write[0] == 0x2015 for node in (1, 2, 3, 4) for write in rig.drives[node].writes)


def test_commits_each_axis_disabled_then_verifies():
    rig = Rig()
    rig.run(700)
    before = [int(rig.drives[n].pos) for n in (1, 2, 3, 4)]
    address = request(rig, 2)
    assert rig.run(20000, until=lambda: words(rig, address, 8)[5] == 0)
    data = words(rig, address, 40)
    assert data[4] == 0
    assert data[28:32] == (1, 1, 1, 1)
    assert data[32:36] == (0, 0, 0, 0)
    for node, old in zip((1, 2, 3, 4), before):
        assert rig.drives[node].state == "off"
        assert [w for w in rig.drives[node].writes if w[0] == 0x2015] == [(0x2015, 0, 9)]
        assert int(rig.drives[node].pos) == old % 131072


def test_incremental_mode_is_saved_before_origin_clear():
    rig = Rig()
    for node in (1, 2, 3, 4):
        rig.drives[node].obj[0x2015, 0] = (0, 4)
    rig.run(700)
    address = request(rig, 2)
    assert rig.run(40000, until=lambda: words(rig, address, 8)[5] == 0)
    data = words(rig, address, 40)
    assert data[4] == 0
    assert data[28:32] == (1, 1, 1, 1)
    for node in (1, 2, 3, 4):
        writes = rig.drives[node].writes
        assert [w for w in writes if w[0] in (0x2015, 0x1010)] == [
            (0x2015, 0, 1), (0x1010, 4, 0x65766173), (0x2015, 0, 9)]


if __name__ == "__main__":
    for test in (test_rejects_before_safe_wait_state, test_probes_without_writing,
                 test_commits_each_axis_disabled_then_verifies,
                 test_incremental_mode_is_saved_before_origin_clear):
        test()
        print("PASS", test.__name__)
