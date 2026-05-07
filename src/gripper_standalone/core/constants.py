UCP_VERSION = 0x01
UCP_TYPE_REQUEST = 0x01
UCP_TYPE_RESPONSE = 0x81


class TlvTags:
    MOTOR_ID = 0x01
    DRIVER = 0x02
    OPCODE = 0x03
    TIMEOUT_MS = 0x04
    ARGS = 0x10
    STATUS = 0x80
    ERR_CODE = 0x81
    DATA = 0x82
    DIAG = 0x83


class DriverType:
    ZDT = 0x01


class UcpStatus:
    OK = 0
