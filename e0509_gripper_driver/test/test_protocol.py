from e0509_gripper_driver import modbus
from e0509_gripper_driver import registers as R
from e0509_gripper_driver.calibration import WidthModel


def test_crc_known_frame():
    # read model number (reg 0, count 1) from device 1: 01 03 00 00 00 01 84 0A
    assert modbus.read_request(1, 0, 1) == bytes.fromhex('010300000001840a')


def test_read_roundtrip_and_errors():
    rx = modbus.with_crc([1, 3, 2, 0x89, 0x02])
    assert modbus.parse_read_response(1, 1, rx) == [35074]
    bad = bytearray(rx)
    bad[-1] ^= 0xFF
    for frame in (bytes(bad), modbus.with_crc([1, 0x83, 2])):
        try:
            modbus.parse_read_response(1, 1, frame)
            assert False, 'should raise'
        except modbus.ModbusError:
            pass


def test_write_multiple_low_word_first():
    lo, hi = R.split_u32(740)
    tx = modbus.write_multiple_request(1, R.REG_GOAL_POS, [lo, hi])
    assert tx[:11] == bytes([1, 0x10, 0x01, 0x1A, 0, 2, 4, 0x02, 0xE4, 0, 0])
    modbus.parse_write_multiple_response(1, R.REG_GOAL_POS, 2, modbus.with_crc(tx[:6]))


def test_state_decode():
    v = [0] * R.STATE_COUNT
    v[R.REG_TORQUE - 256] = 1
    v[R.REG_GOAL_CURRENT - 256] = 150
    v[R.REG_MOVING - 256] = 0x31 << 8
    v[R.REG_PRESENT_CURRENT - 256] = (-44) & 0xFFFF
    v[R.REG_PRESENT_POS - 256], v[R.REG_PRESENT_POS - 255] = R.split_u32(420)
    v[R.REG_VOLTAGE - 256] = 238
    v[R.REG_TEMPERATURE - 256] = 47
    st = R.GripperState.from_block(v)
    assert st.torque and st.goal_current == 150 and st.current == -44 and st.position == 420
    assert st.moving_status == 0x31 and st.moving == 0 and abs(st.voltage - 23.8) < 1e-9
    assert st.temperature == 47


def test_width_model_matches_ruler_checks():
    m = WidthModel()
    assert abs(m.width_mm(734)) < 0.01             # stock tips touch at 734 pulses
    for c, w in ((52, 101.0), (223, 81.0), (427, 51.0), (549, 31.0), (666, 11.0)):
        assert abs(m.width_mm(c) - w) < 0.5        # ruler sweep 2026-12-26
    for w in (100.0, 50.0, 25.0, 10.0, 0.0):
        assert abs(m.width_mm(m.pulse_for_width(w)) - w) < 0.2
    assert m.pulse_for_width(0.0) == 734
