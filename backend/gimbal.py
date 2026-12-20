"""MATLAB v4.2-compatible gimbal wire protocol, servo controller and virtual MCU.

This module is the Python counterpart of the MATLAB ``+gimbal`` package.  It is
pure (no pyserial/FastAPI dependency) so every byte and control step can be
tested without hardware.  The two serial links stay separate: LD2450 frames
are handled by ``backend.radar``; gimbal frames use the custom v1 protocol
below at 115200 8N1.
"""
from __future__ import annotations

import math
import struct
from dataclasses import dataclass

SOF = b"\xA5\x5A"
PROTOCOL_VERSION = 1
CMD_PAN_SET = 0x01
CMD_STOP = 0x02
CMD_ACK = 0x81
PAYLOAD_MAX = 64
CRC_POLY = 0x1021


class GimbalError(ValueError):
    """Base error for malformed gimbal configuration or protocol data."""


class GimbalProtocolError(GimbalError):
    """A gimbal frame or command violates the MATLAB v4.2 protocol."""


def _is_int(value) -> bool:
    return isinstance(value, int) and not isinstance(value, bool)


def _finite_number(value) -> bool:
    return isinstance(value, (int, float)) and not isinstance(value, bool) and math.isfinite(value)


def round_half_away(value: float) -> int:
    """Round like MATLAB round() for the non-negative values used here."""
    return int(math.floor(value + 0.5)) if value >= 0 else int(math.ceil(value - 0.5))


def crc16_ccitt_false(data: bytes | bytearray | list[int]) -> int:
    """CRC-16/CCITT-FALSE: poly 0x1021, init 0xFFFF, no reflection/final xor."""
    crc = 0xFFFF
    for byte in bytes(data):
        crc ^= byte << 8
        for _ in range(8):
            crc = ((crc << 1) ^ CRC_POLY) & 0xFFFF if crc & 0x8000 else (crc << 1) & 0xFFFF
    return crc


def hex_bytes(data: bytes | bytearray | list[int]) -> str:
    return " ".join(f"{b:02X}" for b in bytes(data))


def encode_frame(type_code: int, seq: int, payload: bytes | bytearray = b"") -> bytes:
    """A5 5A | VER | TYPE | SEQ(u16LE) | LEN(u16LE) | payload | CRC16(u16LE)."""
    if not _is_int(type_code) or not 0 <= type_code <= 255:
        raise GimbalProtocolError("type 必须为 0..255 整数")
    if not _is_int(seq) or not 0 <= seq <= 65535:
        raise GimbalProtocolError("seq 必须为 0..65535 整数")
    payload = bytes(payload)
    if len(payload) > PAYLOAD_MAX:
        raise GimbalProtocolError("payload 超过 64 字节上限")
    body = bytes([PROTOCOL_VERSION, type_code]) + struct.pack("<HH", seq, len(payload)) + payload
    return SOF + body + struct.pack("<H", crc16_ccitt_false(body))


def decode_frame(data: bytes | bytearray) -> dict:
    """Strictly validate one complete frame, mirroring gimbal.decodeFrame."""
    b = bytes(data)
    if len(b) < 10:
        raise GimbalProtocolError("帧过短（至少 10 字节）")
    if b[:2] != SOF:
        raise GimbalProtocolError("SOF 应为 A5 5A")
    if b[2] != PROTOCOL_VERSION:
        raise GimbalProtocolError(f"协议版本不支持：{b[2]}")
    type_code = b[3]
    seq, length = struct.unpack("<HH", b[4:8])
    if length > PAYLOAD_MAX:
        raise GimbalProtocolError("LEN 超过 64 字节上限")
    total = 10 + length
    if len(b) != total:
        raise GimbalProtocolError(f"帧长度不符：LEN={length} 期望总长{total}，实际{len(b)}")
    received_crc = struct.unpack("<H", b[-2:])[0]
    calculated_crc = crc16_ccitt_false(b[2:-2])
    if received_crc != calculated_crc:
        raise GimbalProtocolError(
            f"CRC16 不匹配：帧内0x{received_crc:04X}，计算0x{calculated_crc:04X}"
        )
    return {
        "version": b[2], "type": type_code, "seq": seq, "payload_length": length,
        "payload": b[8:8 + length], "crc16": calculated_crc,
    }


def build_pan_frame(angle_cdeg: int, ttl_ms: int, enable: bool = True, seq: int = 0) -> bytes:
    """PAN_SET (0x01, LEN=6): travel cdeg, flags bit0 enable, TTL ms, reserved."""
    if not _is_int(angle_cdeg) or not 0 <= angle_cdeg <= 27000:
        raise GimbalProtocolError("angle_cdeg 必须为 0..27000 的整数（0.01°单位）")
    if not _is_int(ttl_ms) or not 0 <= ttl_ms <= 65535:
        raise GimbalProtocolError("ttl_ms 必须为 0..65535 整数")
    payload = struct.pack("<HBHB", angle_cdeg, 1 if enable else 0, ttl_ms, 0)
    return encode_frame(CMD_PAN_SET, seq, payload)


def build_stop_frame(seq: int = 0) -> bytes:
    return encode_frame(CMD_STOP, seq, b"")


def build_ack_frame(seq: int, acked_type: int = CMD_PAN_SET, status_code: int = 0,
                    angle_cdeg: int = 0) -> bytes:
    if not _is_int(acked_type) or not 0 <= acked_type <= 255:
        raise GimbalProtocolError("ackedType 无效")
    if not _is_int(status_code) or not 0 <= status_code <= 255:
        raise GimbalProtocolError("statusCode 无效")
    if not _is_int(angle_cdeg) or not 0 <= angle_cdeg <= 27000:
        raise GimbalProtocolError("applied_angle_cdeg 无效")
    return encode_frame(CMD_ACK, seq, struct.pack("<BBH", acked_type, status_code, angle_cdeg))


def decode_pan_command(frame_bytes: bytes | bytearray) -> dict:
    """Decode the MCU-side PAN_SET command and validate angle/reserved."""
    f = decode_frame(frame_bytes)
    if f["type"] != CMD_PAN_SET:
        raise GimbalProtocolError(f"期望 SET_PAN(0x01)，收到0x{f['type']:02X}")
    if f["payload_length"] != 6:
        raise GimbalProtocolError("SET_PAN 载荷长度应为6")
    p = f["payload"]
    angle_cdeg, flags, ttl_ms, reserved = struct.unpack("<HBHB", p)
    if angle_cdeg > 27000:
        raise GimbalProtocolError("舵机行程命令超出 0..27000（0..270.00°）")
    if reserved != 0:
        raise GimbalProtocolError("reserved 必须为0")
    return {
        "seq": f["seq"], "angle_cdeg": angle_cdeg, "servo_travel_deg": angle_cdeg / 100.0,
        "flags": flags, "enable": bool(flags & 1), "ttl_ms": ttl_ms,
        "reserved": reserved, "crc16": f["crc16"],
    }


def decode_ack_frame(frame_bytes: bytes | bytearray) -> dict:
    f = decode_frame(frame_bytes)
    if f["type"] != CMD_ACK:
        raise GimbalProtocolError(f"期望 ACK(0x81)，收到0x{f['type']:02X}")
    if f["payload_length"] != 4:
        raise GimbalProtocolError("ACK 载荷长度应为4")
    acked_type, status, angle = struct.unpack("<BBH", f["payload"])
    return {
        "seq": f["seq"], "acked_type": acked_type, "status": status,
        "ok": status == 0, "applied_angle_cdeg": angle,
        "applied_travel_deg": angle / 100.0, "crc16": f["crc16"],
    }


class FrameStreamParser:
    """Incremental ACK/reply parser for the gimbal serial stream."""

    def __init__(self) -> None:
        self.buffer = bytearray()
        self.frames_decoded = 0
        self.invalid_frames = 0
        self.discarded_bytes = 0

    def feed(self, data: bytes | bytearray) -> list[dict]:
        self.buffer.extend(data)
        frames = []
        while True:
            index = self.buffer.find(SOF)
            if index < 0:
                keep = 1 if self.buffer.endswith(SOF[:1]) else 0
                drop = len(self.buffer) - keep
                if drop > 0:
                    self.discarded_bytes += drop
                    del self.buffer[:drop]
                break
            if index > 0:
                self.discarded_bytes += index
                del self.buffer[:index]
            if len(self.buffer) < 8:
                break
            length = struct.unpack("<H", self.buffer[6:8])[0]
            if self.buffer[2] != PROTOCOL_VERSION or length > PAYLOAD_MAX:
                self.invalid_frames += 1
                self.discarded_bytes += 1
                del self.buffer[:1]
                continue
            total = 10 + length
            if len(self.buffer) < total:
                break
            candidate = bytes(self.buffer[:total])
            try:
                frame = decode_frame(candidate)
            except GimbalProtocolError:
                self.invalid_frames += 1
                self.discarded_bytes += 1
                del self.buffer[:1]
                continue
            frames.append(frame)
            self.frames_decoded += 1
            del self.buffer[:total]
        return frames


@dataclass(frozen=True)
class GimbalConfig:
    """Control/serial parameters; defaults follow +gimbal/defaultConfig.m."""
    enabled: bool = False
    port: str = "auto"
    baudrate: int = 115200
    loopback: bool = False
    detect_interval_s: float = 2.0
    port_hints: tuple[str, ...] = ()
    control_hz: float = 10.0
    ack_timeout_ms: int = 120
    ack_retries: int = 1
    target_timeout_ms: int = 1000
    servo_travel_deg: float = 270.0
    center_travel_deg: float = 135.0
    bearing_range_deg: tuple[float, float] = (-135.0, 135.0)
    direction: int = 1
    pwm_min_us: float = 500.0
    pwm_max_us: float = 2500.0
    max_rate_deg_s: float = 180.0
    initial_travel_deg: float = 135.0
    lookahead_s: float = 0.18
    ttl_ms: int = 350
    release_dtr: bool = True
    release_rts: bool = True
    boot_delay_s: float = 1.5

    @classmethod
    def from_mapping(cls, raw: dict | None) -> "GimbalConfig":
        raw = dict(raw or {})
        defaults = cls()
        flags = ("enabled", "loopback", "release_dtr", "release_rts")
        for key in flags:
            if key in raw and not isinstance(raw[key], bool):
                raise GimbalError(f"gimbal.{key} 必须为 true 或 false")
        hints = raw.get("port_hints", [])
        if isinstance(hints, str):
            hints = [hints]
        if not isinstance(hints, (list, tuple)) or not all(isinstance(h, str) for h in hints):
            raise GimbalError("gimbal.port_hints 必须是字符串列表")
        hints = tuple(h.strip() for h in hints if h.strip())
        port = raw.get("port", "auto")
        if not isinstance(port, str) or not port.strip():
            raise GimbalError("gimbal.port 必须是路径/auto 的非空字符串")

        def number(key, low, high):
            value = raw.get(key, getattr(defaults, key))
            if not _finite_number(value) or not low <= value <= high:
                raise GimbalError(f"gimbal.{key} 必须在 {low}..{high} 内且为有限数值")
            return float(value)

        def integer(key, low, high):
            value = raw.get(key, getattr(defaults, key))
            if not _is_int(value) or not low <= value <= high:
                raise GimbalError(f"gimbal.{key} 必须在 {low}..{high} 内且为整数")
            return value

        direction = integer("direction", -1, 1)
        if direction == 0:
            raise GimbalError("gimbal.direction 只能为 -1 或 1")
        bearing = raw.get("bearing_range_deg", list(defaults.bearing_range_deg))
        if (not isinstance(bearing, (list, tuple)) or len(bearing) != 2
                or not all(_finite_number(v) for v in bearing) or not bearing[0] < bearing[1]):
            raise GimbalError("gimbal.bearing_range_deg 必须是递增的两个数值")
        return cls(
            enabled=raw.get("enabled", defaults.enabled),
            port=port.strip(),
            baudrate=integer("baudrate", 1, 4000000),
            loopback=raw.get("loopback", defaults.loopback),
            detect_interval_s=number("detect_interval_s", 0.1, 3600),
            port_hints=hints,
            control_hz=number("control_hz", 1.0, 100.0),
            ack_timeout_ms=integer("ack_timeout_ms", 10, 5000),
            ack_retries=integer("ack_retries", 0, 10),
            target_timeout_ms=integer("target_timeout_ms", 50, 600000),
            servo_travel_deg=number("servo_travel_deg", 1.0, 1000.0),
            center_travel_deg=number("center_travel_deg", 0.0, 1000.0),
            bearing_range_deg=(float(bearing[0]), float(bearing[1])),
            direction=direction,
            pwm_min_us=number("pwm_min_us", 0.0, 100000.0),
            pwm_max_us=number("pwm_max_us", 0.0, 100000.0),
            max_rate_deg_s=number("max_rate_deg_s", 0.1, 3600.0),
            initial_travel_deg=number("initial_travel_deg", 0.0, 1000.0),
            lookahead_s=number("lookahead_s", 0.0, 10.0),
            ttl_ms=integer("ttl_ms", 0, 65535),
            release_dtr=raw.get("release_dtr", defaults.release_dtr),
            release_rts=raw.get("release_rts", defaults.release_rts),
            boot_delay_s=number("boot_delay_s", 0.0, 10.0),
        )


@dataclass(frozen=True)
class ControllerState:
    travel_deg: float
    initialized: bool = False
    command_count: int = 0
    last_bearing_deg: float | None = None


def initial_controller(cfg: GimbalConfig | None = None) -> ControllerState:
    cfg = cfg or GimbalConfig()
    return ControllerState(travel_deg=cfg.initial_travel_deg)


def bearing_to_travel(bearing_deg: float, cfg: GimbalConfig | None = None) -> dict:
    cfg = cfg or GimbalConfig()
    if not _finite_number(bearing_deg):
        raise GimbalError("bearing_deg 必须为有限标量")
    low, high = cfg.bearing_range_deg
    limited = min(max(float(bearing_deg), low), high)
    travel = cfg.center_travel_deg + cfg.direction * limited
    travel = min(max(travel, 0.0), cfg.servo_travel_deg)
    return {
        "requested_bearing_deg": float(bearing_deg), "limited_bearing_deg": limited,
        "saturated": abs(limited - float(bearing_deg)) > 1e-9,
        "servo_travel_deg": travel, "direction": cfg.direction,
    }


def travel_to_pwm(travel_deg: float, cfg: GimbalConfig | None = None) -> float:
    cfg = cfg or GimbalConfig()
    if not _finite_number(travel_deg) or not 0.0 <= travel_deg <= cfg.servo_travel_deg:
        raise GimbalError("舵机行程必须在 0..servo_travel_deg 内")
    return cfg.pwm_min_us + (float(travel_deg) / cfg.servo_travel_deg) * (cfg.pwm_max_us - cfg.pwm_min_us)


def controller_step(ctrl: ControllerState | None, bearing_deg, dt_s: float,
                    cfg: GimbalConfig | None = None) -> tuple[ControllerState, dict]:
    """Port of +gimbal/controllerStep.m: clamp, rate-limit, PWM model."""
    cfg = cfg or GimbalConfig()
    if not _finite_number(dt_s) or dt_s <= 0:
        raise GimbalError("dt_s 必须为正有限标量")
    if ctrl is None:
        ctrl = initial_controller(cfg)
    sequence = ctrl.command_count % 65536
    if bearing_deg is None or not _finite_number(bearing_deg) or not math.isfinite(bearing_deg):
        cmd = {
            "valid": False, "reason": "no_tracked_target", "sequence": sequence,
            "servo_travel_deg": ctrl.travel_deg,
            "pwm_us": round_half_away(travel_to_pwm(ctrl.travel_deg, cfg)),
            "target_travel_deg": None, "requested_bearing_deg": None,
            "limited_bearing_deg": None, "saturated": False, "rate_limited": False,
            "max_rate_deg_s": cfg.max_rate_deg_s,
        }
        return ControllerState(ctrl.travel_deg, ctrl.initialized, ctrl.command_count, None), cmd
    mapping = bearing_to_travel(bearing_deg, cfg)
    max_step = cfg.max_rate_deg_s * dt_s
    requested_delta = mapping["servo_travel_deg"] - ctrl.travel_deg
    delta = min(max(requested_delta, -max_step), max_step)
    travel = ctrl.travel_deg + delta
    rate_limited = abs(requested_delta) > max_step + 1e-9
    state = ControllerState(travel, True, ctrl.command_count + 1, float(bearing_deg))
    cmd = {
        "valid": True, "reason": "tracking", "sequence": sequence,
        "servo_travel_deg": travel, "pwm_us": round_half_away(travel_to_pwm(travel, cfg)),
        "target_travel_deg": mapping["servo_travel_deg"],
        "requested_bearing_deg": float(bearing_deg),
        "limited_bearing_deg": mapping["limited_bearing_deg"],
        "saturated": mapping["saturated"], "rate_limited": rate_limited,
        "max_rate_deg_s": cfg.max_rate_deg_s,
    }
    return state, cmd


class VirtualServo:
    """No-hardware MCU loopback equivalent to gimbal.VirtualServo."""

    def __init__(self, cfg: GimbalConfig | None = None) -> None:
        self.cfg = cfg or GimbalConfig()
        self.travel_deg = self.cfg.center_travel_deg
        self.enabled = True
        self.last_seq = -1
        self.commands_accepted = 0
        self.stop_received = 0

    def apply_frame(self, frame_bytes: bytes | bytearray) -> bytes:
        frame = decode_frame(frame_bytes)
        if frame["type"] == CMD_PAN_SET:
            command = decode_pan_command(frame_bytes)
            self.travel_deg = command["servo_travel_deg"]
            self.enabled = command["enable"]
            self.last_seq = frame["seq"]
            self.commands_accepted += 1
            return build_ack_frame(frame["seq"], CMD_PAN_SET, 0, command["angle_cdeg"])
        if frame["type"] == CMD_STOP:
            self.enabled = False
            self.last_seq = frame["seq"]
            self.stop_received += 1
            return build_ack_frame(frame["seq"], CMD_STOP, 0, round_half_away(self.travel_deg * 100))
        raise GimbalProtocolError(f"不支持的命令类型0x{frame['type']:02X}")
