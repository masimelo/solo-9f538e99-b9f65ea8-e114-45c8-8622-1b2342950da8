"""Modbus RTU 报文工具：CRC16、FC03/FC06 组帧与解析、异常码。

所有多字节字段均为大端（Modbus 规范），CRC 低字节在前。
"""
from __future__ import annotations

import struct
from dataclasses import dataclass

# Modbus 标准异常码
EXC_ILLEGAL_FUNCTION = 0x01
EXC_ILLEGAL_ADDRESS = 0x02
EXC_ILLEGAL_VALUE = 0x03
EXC_SLAVE_FAILURE = 0x04

# 应用层约定：写该保持寄存器即触发整表读数清零（样例表专用控制地址）
CLEAR_REGISTER = 64
REGISTER_COUNT = 64
MAX_READ_QTY = 16
MAX_REQUESTS = 12


def crc16(data: bytes) -> int:
    """Modbus CRC16，多项式 0xA001，返回 16 位无符号整数。"""
    crc = 0xFFFF
    for byte in data:
        crc ^= byte
        for _ in range(8):
            if crc & 0x0001:
                crc = (crc >> 1) ^ 0xA001
            else:
                crc >>= 1
    return crc & 0xFFFF


def append_crc(frame: bytes) -> bytes:
    crc = crc16(frame)
    return frame + bytes((crc & 0xFF, crc >> 8))


def check_crc(frame: bytes) -> bool:
    if len(frame) < 3:
        return False
    payload, crc_bytes = frame[:-2], frame[-2:]
    expected = crc_bytes[0] | (crc_bytes[1] << 8)
    return crc16(payload) == expected


def build_read_request(slave_id: int, start: int, qty: int) -> bytes:
    """FC03 读保持寄存器请求，固定 8 字节。"""
    return append_crc(struct.pack(">BBHH", slave_id, 0x03, start, qty))


def build_write_request(slave_id: int, address: int, value: int) -> bytes:
    """FC06 写单个寄存器请求，固定 8 字节。"""
    return append_crc(struct.pack(">BBHH", slave_id, 0x06, address, value))


@dataclass
class ReadResponse:
    slave_id: int
    values: tuple[int, ...]
    raw: bytes


@dataclass
class WriteResponse:
    slave_id: int
    address: int
    value: int
    raw: bytes


@dataclass
class ExceptionResponse:
    slave_id: int
    function: int          # 原始功能码（不含 0x80 位）
    code: int
    raw: bytes


def parse_response(frame: bytes):
    """解析从站应答；CRC 错误或结构非法时返回 None。"""
    if len(frame) < 5 or not check_crc(frame):
        return None
    slave_id = frame[0]
    func = frame[1]

    if func == 0x03:
        byte_count = frame[2]
        if len(frame) != 3 + byte_count + 2 or byte_count % 2:
            return None
        values = struct.unpack(">" + "H" * (byte_count // 2), frame[3:3 + byte_count])
        return ReadResponse(slave_id, values, frame)

    if func == 0x06:
        if len(frame) != 8:
            return None
        address, value = struct.unpack(">HH", frame[2:6])
        return WriteResponse(slave_id, address, value, frame)

    if func & 0x80:
        return ExceptionResponse(slave_id, func & 0x7F, frame[2], frame)

    return None


def exception_response(slave_id: int, function: int, code: int) -> bytes:
    return append_crc(bytes((slave_id, function | 0x80, code)))


def read_response_length(frame: bytes) -> int | None:
    """根据 FC03 请求帧计算预期应答字节数（含 CRC），非法时返回 None。"""
    if len(frame) != 8 or not check_crc(frame):
        return None
    slave_id, func, start, qty = struct.unpack(">BBHH", frame[:6])
    if func != 0x03 or not 1 <= qty <= 0x7D:
        return None
    return 3 + 2 * qty + 2
