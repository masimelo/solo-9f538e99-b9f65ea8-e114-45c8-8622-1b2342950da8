"""样例 Modbus RTU 电表（从站），经本地伪终端收发真实 RTU 报文。

- 64 个保持寄存器（地址 0..63）为读数区，每批开始重填非零读数；
- 控制寄存器 64：FC06 写入任意值即把读数区全部清零，正常模式原样回执；
- no_reply 模式下该 FC06 不回执且不清零（模拟链路/从站故障），
  主站收不到应答，读数保留，后续读取停止下发；
- 一次性读故障注入（configure_fault）：仅对武装后的**第一笔 FC03** 生效，
  "late" 延迟发送首包应答、"lost" 直接丢弃首包应答，用后自动解除；
- 从站线程按 Modbus 长度规则收帧（FC03/FC06 主站请求固定 8 字节），
  带 CRC16 校验，坏帧直接丢弃。
"""
from __future__ import annotations

import os
import pty
import select
import termios
import threading
import time

from . import modbus
from .fdserial import FdSerial

_FRAME_GAP = 0.05          # RTU 帧间静默，单位秒
_READ_REQUEST_LEN = 8     # FC03 请求固定长度
_WRITE_REQUEST_LEN = 8    # FC06 请求固定长度


class SampleMeter:
    def __init__(self, slave_id: int = 1, baudrate: int = 9600, seed: int = 100):
        self.slave_id = slave_id
        self.baudrate = baudrate
        self._seed = seed
        self._lock = threading.Lock()
        self._send_lock = threading.Lock()  # 串行化 pty 写入（含迟到定时器线程）
        self._stop = threading.Event()
        self._timers: list[threading.Thread] = []
        self.registers = [0] * modbus.REGISTER_COUNT
        self.no_reply = False
        self.cleared = False
        # 一次性读故障注入（仅作用于武装后的第一笔 FC03）
        self.fault_mode = "off"        # off / late / lost
        self.fault_delay = 0.0
        self.late_injected = 0         # 已触发的“首包迟到”次数
        self.lost_injected = 0         # 已触发的“首包丢失”次数
        # 从站侧统计
        self.frames_seen = 0          # 收到的有效请求帧数（CRC 正确且寻址本机）
        self.crc_errors = 0           # CRC 错误丢弃的帧数
        self.clears_received = 0      # 清零命令到达次数
        self.clears_acknowledged = 0  # 实际回执次数
        self.reset_readings()

        self.master_fd, self.slave_fd = pty.openpty()
        self._configure_raw_tty(self.slave_fd)
        self.port = FdSerial(self.master_fd, baudrate=baudrate,
                             bytesize=8, parity="N", stopbits=1, timeout=0.6)
        self._thread = threading.Thread(
            target=self._run, name="sample-meter", daemon=True
        )
        self._thread.start()

    @staticmethod
    def _configure_raw_tty(fd: int) -> None:
        attrs = termios.tcgetattr(fd)
        attrs[0] = 0  # iflag：关闭回显、换行转换等全部输入处理
        attrs[1] = 0  # oflag：关闭输出处理
        attrs[2] = termios.CS8 | termios.CREAD  # 8 数据位、启用接收
        attrs[3] = 0  # lflag：关闭规范模式与信号
        termios.tcsetattr(fd, termios.TCSANOW, attrs)
        termios.tcflush(fd, termios.TCIOFLUSH)

    def reset_readings(self) -> None:
        """每批开始调用：读数区重填确定性非零值 (i+1)*seed。"""
        with self._lock:
            self.registers = [(i + 1) * self._seed
                              for i in range(modbus.REGISTER_COUNT)]
            self.cleared = False
            self.frames_seen = 0
            self.crc_errors = 0
            self.clears_received = 0
            self.clears_acknowledged = 0
            self.late_injected = 0
            self.lost_injected = 0
        # 清理已结束的迟到定时器线程引用（保留仍在等待的）
        self._timers = [t for t in self._timers if t.is_alive()]

    def set_no_reply(self, value: bool) -> None:
        self.no_reply = bool(value)

    def configure_fault(self, mode: str, delay: float = 0.0) -> None:
        """武装一次性首包故障：mode 为 off/late/lost，用后自动解除。

        late：首笔 FC03 的应答延迟 delay 秒再发（模拟首包迟到）；
        lost：首笔 FC03 的应答直接丢弃（模拟首包丢失）。
        """
        if mode not in ("off", "late", "lost"):
            raise ValueError(f"未知故障模式：{mode}")
        delay = float(delay)
        if delay < 0:
            raise ValueError("故障延迟不能为负")
        with self._lock:
            self.fault_mode = mode
            self.fault_delay = delay if mode == "late" else 0.0

    def disarm_fault(self) -> None:
        """解除尚未触发的故障武装（普通批次入口调用，避免故障泄漏到普通批次）。"""
        with self._lock:
            self.fault_mode = "off"
            self.fault_delay = 0.0

    def snapshot(self) -> dict:
        with self._lock:
            return {
                "slave_id": self.slave_id,
                "baudrate": self.baudrate,
                "no_reply": self.no_reply,
                "cleared": self.cleared,
                "fault_mode": self.fault_mode,
                "fault_delay": self.fault_delay,
                "late_injected": self.late_injected,
                "lost_injected": self.lost_injected,
                "registers": list(self.registers),
                "stats": {
                    "frames_seen": self.frames_seen,
                    "crc_errors": self.crc_errors,
                    "clears_received": self.clears_received,
                    "clears_acknowledged": self.clears_acknowledged,
                },
            }

    def close(self) -> None:
        self._stop.set()
        for timer in list(self._timers):
            timer.join(timeout=2)
        try:
            self.port.close()
        except Exception:
            pass
        try:
            os.close(self.slave_fd)
        except OSError:
            pass
        self._thread.join(timeout=2)

    # ------------------------------------------------------------------
    # 从站主循环
    # ------------------------------------------------------------------
    def _read_exact(self, n: int) -> bytes | None:
        """在从站 fd 上读满 n 字节；停止或超时返回 None。"""
        buf = bytearray()
        deadline = time.monotonic() + 1.0
        while len(buf) < n:
            timeout = max(0.0, deadline - time.monotonic())
            try:
                ready, _, _ = select.select([self.slave_fd], [], [], timeout)
            except (OSError, ValueError):
                return None
            if not ready:
                return None
            try:
                chunk = os.read(self.slave_fd, n - len(buf))
            except OSError:
                return None
            if not chunk:
                return None
            buf.extend(chunk)
        return bytes(buf)

    def _run(self) -> None:
        while not self._stop.is_set():
            try:
                ready, _, _ = select.select([self.slave_fd], [], [], 0.2)
            except (OSError, ValueError):
                break
            if not ready:
                continue
            frame = self._read_exact(_READ_REQUEST_LEN)
            if frame is None:
                if self._stop.is_set():
                    break
                continue
            self._handle(frame)

    def _handle(self, frame: bytes) -> None:
        if not modbus.check_crc(frame):
            with self._lock:
                self.crc_errors += 1
            return
        if frame[0] != self.slave_id:
            return  # 非本机地址，忽略

        func = frame[1]
        with self._lock:
            self.frames_seen += 1

        if func == 0x03:
            self._handle_read(frame)
        elif func == 0x06:
            self._handle_write(frame)
        else:
            self._send(modbus.exception_response(
                self.slave_id, func, modbus.EXC_ILLEGAL_FUNCTION))

    def _handle_read(self, frame: bytes) -> None:
        start, qty = (frame[2] << 8) | frame[3], (frame[4] << 8) | frame[5]
        if not 1 <= qty <= modbus.MAX_READ_QTY or start + qty > modbus.REGISTER_COUNT:
            self._send(modbus.exception_response(
                self.slave_id, 0x03, modbus.EXC_ILLEGAL_ADDRESS))
            return
        with self._lock:
            values = list(self.registers[start:start + qty])
        body = bytes((self.slave_id, 0x03, 2 * qty))
        body += b"".join(v.to_bytes(2, "big") for v in values)
        response = modbus.append_crc(body)

        # 一次性首包故障：仅对武装后的第一笔 FC03 生效，用后自动解除
        with self._lock:
            mode = self.fault_mode
            delay = self.fault_delay
            if mode in ("late", "lost"):
                self.fault_mode = "off"
                self.fault_delay = 0.0
                if mode == "late":
                    self.late_injected += 1
                else:
                    self.lost_injected += 1
        if mode == "lost":
            return  # 模拟首包丢失：不发应答
        if mode == "late":
            # 模拟首包迟到：用独立定时器线程延迟发送，避免阻塞从站主循环，
            # 使主站在迟到窗口内发出的续读请求仍能被即时处理（贴近真实链路：
            # 迟到的首包与新事务可在链路上并存）。
            timer = threading.Thread(
                target=self._delayed_send, args=(response, delay),
                name="late-first-packet", daemon=True,
            )
            self._timers.append(timer)
            timer.start()
            return
        self._send(response)

    def _delayed_send(self, frame: bytes, delay: float) -> None:
        time.sleep(delay)
        if self._stop.is_set():
            return
        self._send(frame)

    def _handle_write(self, frame: bytes) -> None:
        address = (frame[2] << 8) | frame[3]
        value = (frame[4] << 8) | frame[5]
        if address != modbus.CLEAR_REGISTER:
            self._send(modbus.exception_response(
                self.slave_id, 0x06, modbus.EXC_ILLEGAL_ADDRESS))
            return

        with self._lock:
            self.clears_received += 1
            if self.no_reply:
                # 模拟故障：不回执、不清零，读数保留
                return
            self.registers = [0] * modbus.REGISTER_COUNT
            self.cleared = True
            self.clears_acknowledged += 1
        self._send(modbus.append_crc(bytes((self.slave_id, 0x06)) + frame[2:6]))
        _ = value  # 清零不关心写入值

    def _send(self, frame: bytes) -> None:
        # 加发送锁：迟到定时器线程与主循环线程都可能写 pty，保证一帧不被截断
        with self._send_lock:
            try:
                os.write(self.slave_fd, frame)
                time.sleep(_FRAME_GAP)
            except OSError:
                pass
