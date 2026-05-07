from __future__ import annotations

from .motor_controller import ZDTMotorController


def create_motor_controller(motor_id: int, port: str = "COM31", baudrate: int = 115200, **kwargs):
    return ZDTMotorController(motor_id=motor_id, port=port, baudrate=baudrate, **kwargs)
