from __future__ import annotations

import struct
from typing import Optional

from .constants import UcpStatus
from .motor_data import NativeMotorData
from . import opcodes


class ZDTMotorController:
    """
    夹爪场景最小控制器，仅保留单电机必需能力。
    """

    def __init__(self, motor_id: int, port: str = "COM31", baudrate: int = 115200, **kwargs):
        self.motor_id = int(motor_id)
        self.port = str(port)
        self.baudrate = int(baudrate)
        self.parser = NativeMotorData()
        self.client = None
        self._connected = False
        self._use_connection_pool = bool(kwargs.get("shared_interface", True))

    def _request(self, opcode: int, args: bytes = b"", timeout_ms: int = 1000):
        if not self.client:
            raise RuntimeError("电机未连接")
        return self.client.request(
            motor_id=self.motor_id,
            opcode=int(opcode),
            args=args,
            timeout_ms=int(timeout_ms),
        )

    def connect(self) -> None:
        if self._connected:
            return
        if self._use_connection_pool:
            from .connection_pool import UcpConnectionPool

            self.client = UcpConnectionPool.instance().connect(self.port, self.baudrate)
        else:
            from .ucp_client import UcpClient

            self.client = UcpClient(port=self.port, baud=self.baudrate)
            self.client.connect()
        self._connected = True

    def disconnect(self) -> None:
        if not self._connected:
            return
        if self._use_connection_pool:
            UcpConnectionPool.instance().release(self.port, self.baudrate)
        elif self.client:
            self.client.disconnect()
        self.client = None
        self._connected = False

    def enable(self, **kwargs) -> None:
        _ = kwargs
        resp = self._request(opcodes.ENABLE, struct.pack("<B", 1))
        if resp.status != UcpStatus.OK:
            raise RuntimeError(f"使能失败: status={resp.status}")

    def disable(self, **kwargs) -> None:
        _ = kwargs
        resp = self._request(opcodes.ENABLE, struct.pack("<B", 0))
        if resp.status != UcpStatus.OK:
            raise RuntimeError(f"失能失败: status={resp.status}")

    def stop(self, **kwargs) -> None:
        _ = kwargs
        resp = self._request(opcodes.STOP)
        if resp.status != UcpStatus.OK:
            raise RuntimeError(f"停止失败: status={resp.status}")

    def set_torque(self, current: int, slope: int = 1000, **kwargs) -> None:
        _ = kwargs
        args = struct.pack("<hHB", int(current), int(slope), 0)
        resp = self._request(opcodes.TORQUE_MODE, args=args)
        if resp.status != UcpStatus.OK:
            raise RuntimeError(f"力矩控制失败: status={resp.status}")

    def release_stall_protection(self) -> None:
        resp = self._request(opcodes.RELEASE_STALL_PROTECTION)
        if resp.status != UcpStatus.OK:
            raise RuntimeError(f"解除堵转失败: status={resp.status}")

    def get_temperature(self) -> float:
        resp = self._request(opcodes.READ_TEMPERATURE)
        if resp.status != UcpStatus.OK:
            raise RuntimeError(f"读取温度失败: status={resp.status}")
        return float(self.parser.parse_temperature(resp.data) or 0.0)

    def get_bus_voltage(self) -> float:
        resp = self._request(opcodes.READ_BUS_VOLTAGE)
        if resp.status != UcpStatus.OK:
            raise RuntimeError(f"读取电压失败: status={resp.status}")
        return float(self.parser.parse_voltage(resp.data) or 0.0)

    def get_current(self) -> float:
        resp = self._request(opcodes.READ_PHASE_CURRENT)
        if resp.status != UcpStatus.OK:
            raise RuntimeError(f"读取电流失败: status={resp.status}")
        return float(self.parser.parse_current(resp.data) or 0.0)

    def get_bus_current(self) -> float:
        resp = self._request(opcodes.READ_BUS_CURRENT)
        if resp.status != UcpStatus.OK:
            raise RuntimeError(f"读取总线电流失败: status={resp.status}")
        return float(self.parser.parse_current(resp.data) or 0.0)
