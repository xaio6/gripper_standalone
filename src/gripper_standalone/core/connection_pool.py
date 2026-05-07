from __future__ import annotations

from threading import Lock
from typing import Dict

from .ucp_client import UcpClient


class UcpConnectionPool:
    _instance = None
    _lock = Lock()

    def __new__(cls):
        if cls._instance is None:
            with cls._lock:
                if cls._instance is None:
                    cls._instance = super().__new__(cls)
                    cls._instance._initialized = False
        return cls._instance

    def __init__(self):
        if getattr(self, "_initialized", False):
            return
        self._connections: Dict[str, UcpClient] = {}
        self._ref_counts: Dict[str, int] = {}
        self._connection_lock = Lock()
        self._initialized = True

    @classmethod
    def instance(cls) -> "UcpConnectionPool":
        return cls()

    @staticmethod
    def get_connection_key(port: str, baudrate: int) -> str:
        return f"{port}:{baudrate}"

    def get_or_create(self, port: str, baudrate: int) -> UcpClient:
        key = self.get_connection_key(port, baudrate)
        with self._connection_lock:
            if key not in self._connections:
                self._connections[key] = UcpClient(port=port, baud=baudrate)
                self._ref_counts[key] = 0
            self._ref_counts[key] += 1
            return self._connections[key]

    def connect(self, port: str, baudrate: int) -> UcpClient:
        client = self.get_or_create(port, baudrate)
        if not client.is_connected():
            with self._connection_lock:
                if not client.is_connected():
                    client.connect()
        return client

    def release(self, port: str, baudrate: int) -> None:
        key = self.get_connection_key(port, baudrate)
        with self._connection_lock:
            if key not in self._connections:
                return
            self._ref_counts[key] -= 1
            if self._ref_counts[key] <= 0:
                client = self._connections.pop(key)
                self._ref_counts.pop(key, None)
                try:
                    client.disconnect()
                except Exception:
                    pass
