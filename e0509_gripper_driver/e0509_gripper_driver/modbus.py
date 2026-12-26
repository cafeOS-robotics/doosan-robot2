"""Modbus RTU framing for the function codes the gripper supports (0x03, 0x06, 0x10).

FC 0x17 (read/write multiple) is NOT supported by the RH-P12-RN(A): it is silently
ignored (no reply, no exception), measured on our unit.
"""


class ModbusError(Exception):
    pass


def crc16(data):
    crc = 0xFFFF
    for b in data:
        crc ^= b
        for _ in range(8):
            crc = (crc >> 1) ^ 0xA001 if crc & 1 else crc >> 1
    return crc


def with_crc(body):
    body = bytes(body)
    c = crc16(body)
    return body + bytes([c & 0xFF, c >> 8])


def crc_ok(frame):
    frame = bytes(frame)
    return len(frame) >= 4 and crc16(frame[:-2]) == (frame[-2] | frame[-1] << 8)


def _check(dev, fc, rx):
    rx = bytes(rx)
    if len(rx) >= 5 and rx[0] == dev and rx[1] == (fc | 0x80) and crc_ok(rx[:5]):
        raise ModbusError(f'exception response, code 0x{rx[2]:02x}')
    if not crc_ok(rx):
        raise ModbusError(f'bad CRC or short frame: {rx.hex(" ")}')
    if rx[0] != dev or rx[1] != fc:
        raise ModbusError(f'unexpected device/function: {rx.hex(" ")}')
    return rx


def read_request(dev, start, count):
    if not 1 <= count <= 125:
        raise ValueError('count must be 1..125')
    return with_crc([dev, 0x03, start >> 8, start & 0xFF, count >> 8, count & 0xFF])


def read_response_size(count):
    return 5 + 2 * count


def parse_read_response(dev, count, rx):
    rx = _check(dev, 0x03, rx)
    if rx[2] != 2 * count or len(rx) != read_response_size(count):
        raise ModbusError(f'unexpected byte count: {rx.hex(" ")}')
    return [rx[3 + 2 * i] << 8 | rx[4 + 2 * i] for i in range(count)]


def write_single_request(dev, reg, value):
    value &= 0xFFFF
    return with_crc([dev, 0x06, reg >> 8, reg & 0xFF, value >> 8, value & 0xFF])


def parse_write_single_response(dev, tx, rx):
    rx = _check(dev, 0x06, rx)
    if rx != bytes(tx):
        raise ModbusError(f'echo mismatch: {rx.hex(" ")}')


def write_multiple_request(dev, reg, values):
    body = [dev, 0x10, reg >> 8, reg & 0xFF, 0, len(values), 2 * len(values)]
    for v in values:
        body += [(v >> 8) & 0xFF, v & 0xFF]
    return with_crc(body)


def parse_write_multiple_response(dev, reg, count, rx):
    rx = _check(dev, 0x10, rx)
    if len(rx) != 8 or rx[2:6] != bytes([reg >> 8, reg & 0xFF, 0, count]):
        raise ModbusError(f'unexpected write response: {rx.hex(" ")}')
