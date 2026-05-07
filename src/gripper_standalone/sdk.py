#!/usr/bin/env python3
# -*- coding: utf-8 -*-

from __future__ import annotations

from typing import Any, Callable, Dict, Optional
import time

from .core import create_motor_controller

DEFAULT_CURRENT_MA = 1200
MAX_SAFE_CURRENT_MA = 2000


def _clamp_safe_current_ma(value: int) -> int:
    try:
        safe_value = abs(int(value))
    except Exception:
        safe_value = DEFAULT_CURRENT_MA
    return min(MAX_SAFE_CURRENT_MA, safe_value)


def _create_default_motor(motor_id: int, port: str, baudrate: int) -> Any:
    return create_motor_controller(
        motor_id=int(motor_id),
        port=str(port),
        baudrate=int(baudrate),
    )


class GripperSDK:
    """
    独立夹爪 SDK。

    默认 motor_id 固定为 7，外部可按需改写。
    """

    def __init__(
        self,
        *,
        motor: Optional[Any] = None,
        motor_factory: Optional[Callable[[int, str, int], Any]] = None,
        port: Optional[str] = None,
        baudrate: int = 115200,
        motor_id: int = 7,
        default_current_ma: int = DEFAULT_CURRENT_MA,
    ) -> None:
        self.motor_id = int(motor_id)
        self.current_ma = _clamp_safe_current_ma(default_current_ma)
        self._owns_motor = False

        if motor is not None:
            self._motor = motor
            self._owns_motor = False
        else:
            if not port:
                raise ValueError("未提供 motor 时必须传入串口 port。")
            factory = motor_factory or _create_default_motor
            self._motor = factory(self.motor_id, str(port), int(baudrate))
            self._owns_motor = True

    def connect(self) -> None:
        if self._owns_motor and hasattr(self._motor, "connect"):
            self._motor.connect()

    def disconnect(self) -> None:
        if self._owns_motor and hasattr(self._motor, "disconnect"):
            self._motor.disconnect()

    def is_connected(self) -> bool:
        try:
            if hasattr(self._motor, "_connected"):
                return bool(getattr(self._motor, "_connected"))
            if hasattr(self._motor, "client"):
                return getattr(self._motor, "client", None) is not None
        except Exception:
            return False
        return True

    def set_force_current(self, current_ma: int) -> int:
        self.current_ma = _clamp_safe_current_ma(current_ma)
        return self.current_ma

    def _safe_enable(self) -> None:
        try:
            self._motor.enable()
        except Exception:
            if hasattr(self._motor, "control_actions"):
                self._motor.control_actions.enable()

    def _safe_disable(self) -> None:
        try:
            self._motor.disable()
        except Exception:
            if hasattr(self._motor, "control_actions"):
                self._motor.control_actions.disable()

    def _safe_stop(self) -> None:
        try:
            self._motor.stop()
        except Exception:
            if hasattr(self._motor, "control_actions"):
                self._motor.control_actions.stop()

    def _release_stall_protection(self) -> None:
        try:
            if hasattr(self._motor, "release_stall_protection"):
                self._motor.release_stall_protection()
            elif hasattr(self._motor, "trigger_actions") and hasattr(
                self._motor.trigger_actions, "release_stall_protection"
            ):
                self._motor.trigger_actions.release_stall_protection()
        except Exception:
            pass

    def read_telemetry(self) -> Dict[str, float]:
        voltage_v = float("nan")
        current_a = float("nan")
        temperature_c = float("nan")

        try:
            if hasattr(self._motor, "get_bus_voltage"):
                voltage_v = float(self._motor.get_bus_voltage())
        except Exception:
            pass

        try:
            if hasattr(self._motor, "get_current"):
                current_a = float(self._motor.get_current())
        except Exception:
            pass

        try:
            if hasattr(self._motor, "get_temperature"):
                temperature_c = float(self._motor.get_temperature())
        except Exception:
            pass

        return {
            "voltage_v": voltage_v,
            "current_a": current_a,
            "temperature_c": temperature_c,
        }

    def clamp(self, current_ma: Optional[int] = None, *, slope_ma_s: int = 1000) -> None:
        current = self.current_ma if current_ma is None else _clamp_safe_current_ma(current_ma)
        self._release_stall_protection()
        self._safe_enable()
        time.sleep(0.05)
        self._motor.set_torque(int(+current), slope=int(slope_ma_s))

    def open(
        self,
        current_ma: Optional[int] = None,
        *,
        slope_ma_s: int = 1000,
        settle_s: float = 0.0,
    ) -> None:
        current = self.current_ma if current_ma is None else _clamp_safe_current_ma(current_ma)
        self._release_stall_protection()

        self._safe_stop()
        time.sleep(max(0.0, float(settle_s)))
        self._safe_enable()
        time.sleep(0.02)

        self._motor.set_torque(int(-current), slope=int(slope_ma_s))
        time.sleep(0.05)
        self._motor.set_torque(int(-current), slope=int(slope_ma_s))
        time.sleep(1.0)

        self._safe_stop()
        time.sleep(max(0.0, float(settle_s)))
        self._safe_disable()
        time.sleep(max(0.0, float(settle_s)))
        self._safe_enable()
        self._release_stall_protection()

