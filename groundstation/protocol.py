"""STM32 paket protokolünün Pi tarafı (firmware/core/protocol.c ile aynı format)."""
from __future__ import annotations

import math
import struct
from dataclasses import dataclass

SYNC = b"\xaa\x55"
MAX_PAYLOAD = 64
TYPE_TELEMETRY = 1
TYPE_COMMAND = 2
TYPE_ACK = 3
TELEMETRY_SIZE = 32
ACK_SIZE = 4
STATUS_OK = 0

CMD_SET_MODE = 1
CMD_SET_GAINS = 2
CMD_SET_LEAD = 3
CMD_SET_REF = 4
CMD_SET_SHAKE = 5
CMD_SET_FILTER = 6

FILTERS = {"complementary": 0, "madgwick": 1}
FLAG_FILTER_MADGWICK = 16

MODES = {"off": 0, "fb": 1, "ff": 2, "park": 3}
MODE_NAMES = {**{value: name for name, value in MODES.items()}, 4: "calibrating", 5: "fault"}

FLAG_NAMES = {1: "platform_imu", 2: "base_imu", 4: "overrun", 8: "watchdog_reset"}

# Sınırlar firmware/core/protocol.h ile aynı olmalıdır.
MAX_SHAKE_AMP_DEG = 15.0
MAX_SHAKE_FREQ_HZ = 5.0
MAX_REF_DEG = 30.0
MAX_GAIN = 1000.0
MAX_LEAD_S = 0.5

_TELEMETRY = struct.Struct("<IBB8hHhhHH")
_ACK = struct.Struct("<BBH")


def _build_crc_table() -> list[int]:
    table = []
    for value in range(256):
        crc = value << 8
        for _ in range(8):
            crc = ((crc << 1) ^ 0x1021) & 0xFFFF if crc & 0x8000 else (crc << 1) & 0xFFFF
        table.append(crc)
    return table


# Tablo yöntemi: Pi 1'de bit bit hesaplamaktan çok daha az işlemci harcar.
_CRC_TABLE = _build_crc_table()


def crc16(data: bytes) -> int:
    crc = 0xFFFF
    for byte in data:
        crc = ((crc << 8) & 0xFFFF) ^ _CRC_TABLE[(crc >> 8) ^ byte]
    return crc


def _check_range(name: str, value: float, low: float, high: float) -> float:
    if not math.isfinite(value) or not low <= value <= high:
        raise ValueError(f"{name} {low} ile {high} arasinda olmali")
    return value


def cmd_mode(name: str) -> bytes:
    if name not in MODES:
        raise ValueError(f"bilinmeyen mod: {name}")
    return struct.pack("<BB", CMD_SET_MODE, MODES[name])


def cmd_filter(name: str) -> bytes:
    if name not in FILTERS:
        raise ValueError(f"bilinmeyen filtre: {name}")
    return struct.pack("<BB", CMD_SET_FILTER, FILTERS[name])


def cmd_gains(kp: float, ki: float, kd: float) -> bytes:
    for label, value in (("kp", kp), ("ki", ki), ("kd", kd)):
        _check_range(label, value, 0.0, MAX_GAIN)
    return struct.pack("<Bfff", CMD_SET_GAINS, kp, ki, kd)


def cmd_lead(seconds: float) -> bytes:
    return struct.pack("<Bf", CMD_SET_LEAD, _check_range("lead", seconds, 0.0, MAX_LEAD_S))


def cmd_ref(roll_deg: float, pitch_deg: float) -> bytes:
    _check_range("roll", roll_deg, -MAX_REF_DEG, MAX_REF_DEG)
    _check_range("pitch", pitch_deg, -MAX_REF_DEG, MAX_REF_DEG)
    return struct.pack("<Bhh", CMD_SET_REF, round(roll_deg * 100), round(pitch_deg * 100))


def cmd_shake(amp_deg: float, freq_hz: float) -> bytes:
    _check_range("genlik", amp_deg, 0.0, MAX_SHAKE_AMP_DEG)
    _check_range("frekans", freq_hz, 0.0, MAX_SHAKE_FREQ_HZ)
    return struct.pack("<BHH", CMD_SET_SHAKE, round(amp_deg * 100), round(freq_hz * 100))


def encode(frame_type: int, seq: int, payload: bytes = b"") -> bytes:
    if len(payload) > MAX_PAYLOAD:
        raise ValueError("payload too long")
    body = struct.pack("<BHB", frame_type, seq & 0xFFFF, len(payload)) + payload
    return SYNC + body + struct.pack("<H", crc16(body))


@dataclass(frozen=True)
class Frame:
    type: int
    seq: int
    payload: bytes


@dataclass(frozen=True)
class Telemetry:
    time_ms: int
    mode: int
    flags: int
    platform_roll: float
    platform_pitch: float
    base_roll: float
    base_pitch: float
    ref_roll: float
    ref_pitch: float
    cmd_roll: float
    cmd_pitch: float
    loop_us: int
    alt_roll: float
    alt_pitch: float
    comp_cycles: int
    madgwick_cycles: int


@dataclass(frozen=True)
class Ack:
    command_id: int
    status: int
    command_seq: int


def decode_ack(payload: bytes) -> Ack:
    return Ack(*_ACK.unpack(payload))


def decode_telemetry(payload: bytes) -> Telemetry:
    values = _TELEMETRY.unpack(payload)
    return Telemetry(*values[:3], *(a / 100.0 for a in values[3:11]), values[11], values[12] / 100.0,
                     values[13] / 100.0, values[14], values[15])


class Parser:
    """Bayt akışını çerçevelere ayırır, kayıp ve bozuk paketleri sayar."""

    def __init__(self) -> None:
        self._buf = bytearray()
        self._last_seq: int | None = None
        self.crc_errors = 0
        self.lost_frames = 0

    def feed(self, data: bytes) -> list[Frame]:
        self._buf += data
        frames = []
        while True:
            start = self._buf.find(SYNC)
            if start < 0:
                # Parçalı gelen senkronu kaçırmamak için son baytı koru.
                del self._buf[: max(0, len(self._buf) - 1)]
                return frames
            del self._buf[:start]
            if len(self._buf) < 6:
                return frames
            length = self._buf[5]
            if length > MAX_PAYLOAD:
                self.crc_errors += 1
                del self._buf[:2]
                continue
            total = length + 8
            if len(self._buf) < total:
                return frames
            body = bytes(self._buf[2:total - 2])
            received = struct.unpack_from("<H", self._buf, total - 2)[0]
            if crc16(body) != received:
                self.crc_errors += 1
                del self._buf[:2]
                continue
            del self._buf[:total]
            frame_type, seq, _ = struct.unpack_from("<BHB", body)
            self._count_lost(seq)
            frames.append(Frame(frame_type, seq, body[4:]))

    def _count_lost(self, seq: int) -> None:
        if self._last_seq is not None:
            self.lost_frames += (seq - self._last_seq - 1) & 0xFFFF
        self._last_seq = seq
