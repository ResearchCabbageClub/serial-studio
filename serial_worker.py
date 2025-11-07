from __future__ import annotations

import struct
import time
from typing import Optional

from PyQt6 import QtCore


class SerialReader(QtCore.QThread):
    data_received = QtCore.pyqtSignal(bytes)
    parsed_values = QtCore.pyqtSignal(object)  # list[float]
    error = QtCore.pyqtSignal(str)

    def __init__(self, ser, parent: Optional[QtCore.QObject] = None):
        super().__init__(parent)
        self._ser = ser  # pyserial Serial instance (already opened)
        self._stop = False
        self._parse_enabled = True
        self._little_endian = True
        self._tail: bytes = b"\x00\x00\x80\x7F"  # 默认包尾：00 00 80 7F（示例）
        self._channels: int = 3
        # 流解析缓冲
        self._buf = bytearray()

    def stop(self):
        self._stop = True

    @QtCore.pyqtSlot(bool)
    def set_parse_enabled(self, enabled: bool):
        self._parse_enabled = bool(enabled)

    @QtCore.pyqtSlot(bool)
    def set_little_endian(self, little: bool):
        self._little_endian = bool(little)

    @QtCore.pyqtSlot(bytes, int, bool)
    def set_parse_config(self, tail: bytes, channels: int, little_endian: bool):
        self._tail = bytes(tail or b"")
        self._channels = max(1, int(channels))
        self._little_endian = bool(little_endian)

    def run(self):
        buf = bytearray()
        try:
            while not self._stop:
                if not self._ser or not self._ser.is_open:
                    break
                try:
                    n = self._ser.in_waiting
                    data = self._ser.read(n if n else 1)
                except Exception as e:
                    self.error.emit(str(e))
                    break

                if data:
                    self.data_received.emit(bytes(data))
                    buf.extend(data)
                    if self._parse_enabled:
                        self._process_tail_framed(buf)
                else:
                    # 短暂休眠，降低 CPU 占用但保持低延迟
                    QtCore.QThread.msleep(1)
        finally:
            pass

    def _process_tail_framed(self, buf: bytearray):
        # 连续 float(4B) ... + tail(可多字节) 模式
        tail = self._tail
        fmt = "<f" if self._little_endian else ">f"

        # 防止缓冲爆炸
        if len(buf) > 131072:
            del buf[:-2048]

        while True:
            idx = buf.find(tail) if tail else -1
            if idx == -1:
                return

            payload = bytes(buf[:idx])
            # 对齐到 4 字节边界（尽量少丢弃前导噪声）
            if len(payload) < 4:
                # 丢弃无效片段（只有噪声），连同尾一起移除
                del buf[: idx + len(tail)]
                continue
            shift = len(payload) % 4
            start = shift  # 丢弃前导 shift 字节以 4 对齐

            values = []
            p = start
            while p + 4 <= len(payload):
                fbytes = payload[p : p + 4]
                try:
                    (val,) = struct.unpack(fmt, fbytes)
                    values.append(float(val))
                except Exception:
                    # 遇到异常，放弃该帧
                    values = []
                    break
                p += 4

            if values:
                self.parsed_values.emit(values)

            # 移除已处理 + 包尾
            del buf[: idx + len(tail)]
