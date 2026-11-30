"""CRC16 已知答案、组帧与解析测试。"""
import unittest

from rtu_lab import modbus


class ModbusFrameTests(unittest.TestCase):
    def test_crc_known_vectors(self):
        # 01 03 00 00 00 02 -> CRC C4 0B（低字节在前）
        self.assertEqual(modbus.crc16(bytes.fromhex("010300000002")), 0x0BC4)
        # 01 06 00 40 00 00 -> 实测自洽校验 + 反向验证坏 CRC
        frame = modbus.build_write_request(1, 64, 0)
        self.assertTrue(modbus.check_crc(frame))
        self.assertEqual(len(frame), 8)
        bad = frame[:-2] + b"\x00\x00"
        self.assertFalse(modbus.check_crc(bad))

    def test_build_and_parse_read(self):
        req = modbus.build_read_request(1, 10, 3)
        self.assertEqual(req[:6], bytes.fromhex("0103000a0003"))
        self.assertEqual(len(req), 8)
        self.assertTrue(modbus.check_crc(req))
        # 应答长度：3 + 2*3 + 2 = 11
        self.assertEqual(modbus.read_response_length(req), 11)
        resp = modbus.append_crc(bytes.fromhex("010306006400c8012c"))
        parsed = modbus.parse_response(resp)
        self.assertIsInstance(parsed, modbus.ReadResponse)
        self.assertEqual(parsed.values, (100, 200, 300))

    def test_parse_write_echo(self):
        req = modbus.build_write_request(1, 64, 0)
        parsed = modbus.parse_response(req)  # FC06 回执与请求同构
        self.assertIsInstance(parsed, modbus.WriteResponse)
        self.assertEqual((parsed.address, parsed.value), (64, 0))

    def test_parse_exception(self):
        frame = modbus.exception_response(1, 3, modbus.EXC_ILLEGAL_ADDRESS)
        parsed = modbus.parse_response(frame)
        self.assertIsInstance(parsed, modbus.ExceptionResponse)
        self.assertEqual((parsed.function, parsed.code), (3, 2))

    def test_bad_crc_returns_none(self):
        frame = modbus.append_crc(bytes.fromhex("010306006400c8012c"))
        frame = frame[:-1] + bytes((frame[-1] ^ 0xFF,))
        self.assertIsNone(modbus.parse_response(frame))


if __name__ == "__main__":
    unittest.main()
