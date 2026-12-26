from e0509_gripper_driver.core import GripperCore
from e0509_gripper_driver.motion import MoveParams, execute_move
from e0509_gripper_driver.sim import SimGripperTransport

# 20 ms per transaction at 12x time = 240 ms of gripper motion per read, like the flange
FAST = dict(latency_s=0.02, time_scale=12.0)
PARAMS = MoveParams(min_stall_time=0.8 / 12, timeout=2.0)


def make(obj=None, current=150):
    t = SimGripperTransport(object_position=obj, **FAST)
    c = GripperCore(t)
    c.set_goal_current(current)
    c.set_torque(True)
    return t, c


def test_free_close_and_open_reach():
    _, c = make()
    r = execute_move(c, 740, PARAMS)
    assert r.outcome == 'reached' and abs(r.position - 740) <= 3
    r = execute_move(c, 0, PARAMS)
    assert r.outcome == 'reached' and abs(r.position) <= 3


def test_grasp_detected_and_hold_goal_set():
    t, c = make(obj=420)
    r = execute_move(c, 740, PARAMS)
    assert r.outcome == 'grasped' and r.stalled and not r.reached
    assert 420 <= r.position <= 425
    assert abs(r.current) >= 140                       # at the 150 mA clamp
    assert c.read_u32(282, signed=True) == r.position + PARAMS.hold_offset


def test_torque_off_refused_and_unsupported_fc_ignored():
    t = SimGripperTransport(**FAST)
    c = GripperCore(t)
    assert execute_move(c, 740, PARAMS).outcome == 'error'
    from e0509_gripper_driver.modbus import with_crc
    from e0509_gripper_driver.transport import TransportError
    try:
        t.transact(with_crc([1, 0x17, 1, 0x1A, 0, 2, 1, 0x1E, 0, 2, 4, 0, 0, 0, 0]), 9)
        assert False
    except TransportError:
        assert t.unsupported_calls == 1


def test_cancel_holds_position():
    _, c = make()
    calls = {'n': 0}

    def cancel():
        calls['n'] += 1
        return calls['n'] > 2

    r = execute_move(c, 740, PARAMS, should_cancel=cancel)
    assert r.outcome == 'canceled' and 0 < r.position < 740
    assert c.read_u32(282, signed=True) == r.position


def test_given_start_state_skips_first_read():
    for given in (True, False):
        t, c = make(obj=420)
        start = c.read_state() if given else None
        fcs = []
        orig = t.transact

        def logging(tx, expected, orig=orig, fcs=fcs):
            fcs.append(bytes(tx)[1])
            return orig(tx, expected)
        t.transact = logging
        r = execute_move(c, 740, PARAMS, start=start)
        assert r.outcome == 'grasped' and 420 <= r.position <= 425
        # with a start state the goal-position write (FC 0x10) is the very first frame
        assert fcs[0] == (0x10 if given else 0x03)
