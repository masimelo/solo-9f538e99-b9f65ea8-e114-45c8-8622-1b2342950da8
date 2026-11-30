"""让 pyserial 接管已打开的伪终端主 fd。

新版 pyserial 的 Serial.open() 只接受端口名字符串并自行 os.open，
而本项目的串口由 pty.openpty() 预先创建，因此子类化覆写 open()。
"""
from __future__ import annotations

import fcntl
import os

import serial


class FdSerial(serial.Serial):
    def __init__(self, fd: int, *args, **kwargs):
        self._existing_fd = fd
        super().__init__(port=None, *args, **kwargs)
        self.open()

    def open(self):
        if self.is_open:
            raise serial.SerialException("port is already open")
        self.fd = self._existing_fd
        self.pipe_abort_read_r, self.pipe_abort_read_w = os.pipe()
        self.pipe_abort_write_r, self.pipe_abort_write_w = os.pipe()
        fcntl.fcntl(self.pipe_abort_read_r, fcntl.F_SETFL, os.O_NONBLOCK)
        fcntl.fcntl(self.pipe_abort_write_r, fcntl.F_SETFL, os.O_NONBLOCK)
        # 波特率/8N1/raw 等参数照常下发（pty 会接受 termios 设置）
        self._reconfigure_port(force_update=True)
        self._reset_input_buffer()
        self._port = f"fd://{self.fd}"
        self.is_open = True
