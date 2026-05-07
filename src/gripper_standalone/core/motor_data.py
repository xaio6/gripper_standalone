from __future__ import annotations

import struct
from typing import Optional


class NativeMotorData:
    @staticmethod
    def parse_temperature(data: bytes) -> Optional[float]:
        if not data or len(data) < 2:
            return None
        sign = data[0]
        temp = float(data[1])
        return -temp if sign == 1 else temp

    @staticmethod
    def parse_voltage(data: bytes) -> Optional[float]:
        if not data or len(data) < 2:
            return None
        try:
            mv = struct.unpack(">H", data[:2])[0]
            return mv / 1000.0
        except struct.error:
            return None

    @staticmethod
    def parse_current(data: bytes) -> Optional[float]:
        if not data or len(data) < 2:
            return None
        try:
            ma = struct.unpack(">H", data[:2])[0]
            return ma / 1000.0
        except struct.error:
            return None
