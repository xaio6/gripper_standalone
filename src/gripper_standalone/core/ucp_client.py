from __future__ import annotations

import struct
import time
from dataclasses import dataclass
from threading import Lock
from typing import Optional

import serial
from serial.tools import list_ports

from .constants import DriverType, TlvTags, UCP_TYPE_REQUEST, UCP_TYPE_RESPONSE, UCP_VERSION


@dataclass
class UcpResponse:
    status: int
    err_code: int
    data: bytes
    diag: bytes


def crc16_ibm(data: bytes) -> int:
    crc = 0xFFFF
    for b in data:
        crc ^= b
        for _ in range(8):
            lsb = crc & 1
            crc >>= 1
            if lsb:
                crc ^= 0xA001
    return crc & 0xFFFF


def tlv(tag: int, value: bytes) -> bytes:
    return bytes([tag]) + struct.pack("<H", len(value)) + value


def build_ucp_request(seq: int, payload_tlvs: bytes) -> bytes:
    header = struct.pack("<BBHH", UCP_VERSION, UCP_TYPE_REQUEST, seq, len(payload_tlvs))
    crc = crc16_ibm(header + payload_tlvs)
    return b"\x55\xAA" + header + payload_tlvs + struct.pack("<H", crc)


def parse_tlvs(buf: bytes) -> dict[int, bytes]:
    out: dict[int, bytes] = {}
    i = 0
    while i + 3 <= len(buf):
        tag = buf[i]
        length = buf[i + 1] | (buf[i + 2] << 8)
        i += 3
        if i + length > len(buf):
            break
        out[tag] = buf[i : i + length]
        i += length
    return out


def read_ucp_frame(ser: serial.Serial, timeout_s: float = 2.0) -> tuple[int, int, bytes]:
    ser.timeout = 0.02
    start = time.time()
    data = bytearray()

    def try_extract() -> Optional[tuple[int, int, bytes]]:
        for j in range(len(data) - 1):
            if data[j] == 0x55 and data[j + 1] == 0xAA:
                if len(data) < j + 8:
                    return None
                frame_type = data[j + 3]
                seq = data[j + 4] | (data[j + 5] << 8)
                payload_len = data[j + 6] | (data[j + 7] << 8)
                total = 2 + 6 + payload_len + 2
                if len(data) < j + total:
                    return None
                frame = bytes(data[j : j + total])
                header = frame[2 : 2 + 6]
                payload = frame[2 + 6 : 2 + 6 + payload_len]
                got_crc = frame[-2] | (frame[-1] << 8)
                calc_crc = crc16_ibm(header + payload)
                if got_crc != calc_crc:
                    del data[: j + 1]
                    return None
                del data[: j + total]
                return frame_type, seq, payload
        if len(data) > 2048:
            del data[:-2]
        return None

    while time.time() - start < timeout_s:
        try:
            n = int(getattr(ser, "in_waiting", 0) or 0)
        except Exception:
            n = 0
        chunk = ser.read(min(512, n) if n > 0 else 1)
        if chunk:
            data.extend(chunk)
            frame = try_extract()
            if frame is not None:
                return frame
        else:
            time.sleep(0.001)
    raise TimeoutError("等待 UCP 响应超时")


class UcpClient:
    def __init__(self, port: str = "COM31", baud: int = 115200, driver_type: int = DriverType.ZDT):
        self.port = port
        self.baud = baud
        self.driver_type = driver_type
        self.ser: Optional[serial.Serial] = None
        self.seq = 1
        self._io_lock = Lock()

    def connect(self) -> None:
        if self.ser and self.ser.is_open:
            return
        self.ser = serial.Serial(
            port=self.port,
            baudrate=self.baud,
            bytesize=serial.EIGHTBITS,
            parity=serial.PARITY_NONE,
            stopbits=serial.STOPBITS_ONE,
            timeout=None,
            write_timeout=2.0,
            xonxoff=False,
            rtscts=False,
            dsrdtr=False,
        )
        self.ser.reset_input_buffer()
        self.ser.reset_output_buffer()
        time.sleep(0.05)
        self.seq = 1

    def disconnect(self) -> None:
        if self.ser:
            try:
                self.ser.close()
            finally:
                self.ser = None

    def is_connected(self) -> bool:
        return self.ser is not None and self.ser.is_open

    def request(
        self,
        motor_id: int,
        opcode: int,
        args: bytes = b"",
        timeout_ms: int = 1000,
        driver_type: Optional[int] = None,
    ) -> UcpResponse:
        if not self.ser:
            raise RuntimeError("未连接串口，请先调用 connect()")

        with self._io_lock:
            try:
                n0 = int(getattr(self.ser, "in_waiting", 0) or 0)
                if n0 > 0:
                    _ = self.ser.read(n0)
            except Exception:
                pass

            driver = driver_type if driver_type is not None else self.driver_type
            payload = b"".join(
                [
                    tlv(TlvTags.MOTOR_ID, struct.pack("<B", motor_id)),
                    tlv(TlvTags.DRIVER, struct.pack("<B", driver)),
                    tlv(TlvTags.OPCODE, struct.pack("<B", opcode)),
                    tlv(TlvTags.TIMEOUT_MS, struct.pack("<H", timeout_ms)),
                    tlv(TlvTags.ARGS, args),
                ]
            )

            frame = build_ucp_request(self.seq, payload)
            self.ser.write(frame)
            self.ser.flush()
            read_timeout = max(0.6, timeout_ms / 1000.0 + 0.5)
            frame_type, rseq, rpayload = read_ucp_frame(self.ser, timeout_s=read_timeout)

        if frame_type != UCP_TYPE_RESPONSE or rseq != self.seq:
            raise RuntimeError(
                f"响应不匹配: type=0x{frame_type:02X} seq={rseq}, "
                f"期望 type=0x{UCP_TYPE_RESPONSE:02X} seq={self.seq}"
            )

        tlvs = parse_tlvs(rpayload)
        status = tlvs.get(TlvTags.STATUS, b"\xFF")[0]
        err_bytes = tlvs.get(TlvTags.ERR_CODE, b"\x00\x00")
        err_code = err_bytes[0] | (err_bytes[1] << 8) if len(err_bytes) == 2 else 0
        data = tlvs.get(TlvTags.DATA, b"")
        diag = tlvs.get(TlvTags.DIAG, b"")

        self.seq = (self.seq + 1) & 0xFFFF
        if self.seq == 0:
            self.seq = 1

        return UcpResponse(status=status, err_code=err_code, data=data, diag=diag)

    @staticmethod
    def list_ports() -> list[str]:
        return [p.device for p in list_ports.comports()]
