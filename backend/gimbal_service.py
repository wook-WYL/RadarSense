"""Gimbal runtime: automatic Linux serial port selection, ACK-checked transport
and a small control task compatible with MATLAB's v4.2 gimbal simulator.

No tracking algorithm is included here.  A future tracker (or the manual HTTP
API) supplies a desired bearing in degrees; this task applies the MATLAB
270-degree mapping, 180 deg/s rate limit, TTL and binary PAN_SET/STOP frames.
"""
from __future__ import annotations

import math
import os
import time
import threading
from collections import deque

import serial

from . import serial_detect
from .gimbal import (
    CMD_ACK, CMD_PAN_SET, CMD_STOP, GimbalConfig, GimbalError,
    FrameStreamParser, VirtualServo, build_pan_frame, build_stop_frame,
    controller_step, initial_controller, round_half_away, hex_bytes,
    decode_ack_frame,
)


class LoopbackTransport:
    """In-process virtual MCU implementing the same ACK semantics as MATLAB."""

    def __init__(self, cfg: GimbalConfig):
        self.cfg = cfg
        self.servo = VirtualServo(cfg)
        self.rx = bytearray()
        self.open_trace = ["loopback: virtual servo, no OS serial port opened"]
        self.handshake_warning = ""

    def open(self) -> None:
        return None

    def write(self, frame: bytes) -> None:
        self.rx.extend(self.servo.apply_frame(frame))

    def read_available(self) -> bytes:
        data = bytes(self.rx)
        self.rx.clear()
        return data

    def close(self) -> None:
        return None


class SerialTransport:
    """pyserial transport with the MATLAB v4.2 DTR/RTS safe-open sequence."""

    def __init__(self, cfg: GimbalConfig, port: str):
        self.cfg = cfg
        self.port_name = port
        self.port = None
        self.open_trace: list[str] = []
        self.handshake_warning = ""
        self._device_path = None
        self._device_identity = None

    def open(self) -> None:
        self.open_trace = []
        self.handshake_warning = ""
        # pyserial defaults are 8 data bits, no parity, 1 stop bit, no flow control.
        self.port = serial.Serial(self.port_name, self.cfg.baudrate, timeout=0, write_timeout=0.5)
        # Remember the node identity so a removed or re-enumerated USB device is
        # detected even while the process still holds the old (deleted) fd.
        self._device_path = os.path.realpath(self.port_name)
        try:
            st = os.stat(self._device_path)
            self._device_identity = (st.st_dev, st.st_ino, st.st_rdev)
        except OSError:
            self._device_identity = None
        self.open_trace.append("serial opened")
        # MATLAB v4.2: release DTR first, then RTS, flush, wait for MCU boot, flush.
        if self.cfg.release_dtr:
            try:
                self.port.dtr = False
                self.open_trace.append("setDTR(false)")
            except Exception as exc:  # some UART drivers do not expose modem lines
                self.handshake_warning = f"setDTR(false)失败：{exc}"
                self.open_trace.append(f"setDTR failed: {exc}")
        if self.cfg.release_rts:
            try:
                self.port.rts = False
                self.open_trace.append("setRTS(false)")
            except Exception as exc:
                if self.handshake_warning:
                    self.handshake_warning += " | "
                self.handshake_warning += f"setRTS(false)失败：{exc}"
                self.open_trace.append(f"setRTS failed: {exc}")
        try:
            self.port.reset_input_buffer()
            self.open_trace.append("flush(startup)")
        except Exception:
            pass
        if self.cfg.boot_delay_s > 0:
            time.sleep(self.cfg.boot_delay_s)
            self.open_trace.append(f"pause({self.cfg.boot_delay_s:.3f})")
            try:
                self.port.reset_input_buffer()
                self.open_trace.append("flush(after-boot)")
            except Exception:
                pass

    def write(self, frame: bytes) -> None:
        if self.port is None:
            raise OSError("gimbal serial port is not open")
        written = self.port.write(frame)
        if written != len(frame):
            raise OSError(f"short serial write: {written}/{len(frame)}")
        try:
            self.port.flush()
        except Exception:
            pass

    def read_available(self) -> bytes:
        if self.port is None:
            return b""
        return bytes(self.port.read(4096) or b"")

    def check_health(self) -> tuple[bool, str | None]:
        """Cheap Linux hot-unplug check, safe to call while idle.

        An open USB-serial fd can survive after the USB device is removed; the
        old code only noticed on the next write, so an idle gimbal stayed
        'connected'. Check the configured path, the fd and the original node
        identity so unplug and unplug/replug both invalidate the link.
        """
        if self.port is None or not getattr(self.port, "is_open", False):
            return False, "gimbal serial port is not open"
        if not os.path.exists(self.port_name):
            return False, f"gimbal serial path is gone: {self.port_name}"
        try:
            fd = self.port.fileno()
            if fd < 0:
                return False, "gimbal serial file descriptor is invalid"
            os.fstat(fd)
        except (OSError, ValueError) as exc:
            return False, f"gimbal serial descriptor is stale: {exc}"
        if self._device_path is not None:
            try:
                st = os.stat(self._device_path)
            except OSError as exc:
                return False, f"gimbal serial device disappeared: {self._device_path} ({exc.strerror})"
            if self._device_identity is not None and (st.st_dev, st.st_ino, st.st_rdev) != self._device_identity:
                return False, f"gimbal serial device changed or re-enumerated: {self._device_path}"
        try:
            self.port.in_waiting  # ioctl(FIONREAD): surfaces EIO/ENXIO on dead links
        except Exception as exc:
            return False, f"gimbal serial ioctl failed: {exc}"
        return True, None

    def close(self) -> None:
        port, self.port = self.port, None
        if port is not None:
            try:
                port.close()
            except Exception:
                pass


class GimbalService(threading.Thread):
    """Background owner of the gimbal port; independent of radar reader threads."""

    def __init__(self, raw_cfg: dict | None, radar_ports=None):
        super().__init__(name="gimbal", daemon=True)
        self.cfg = GimbalConfig.from_mapping(raw_cfg)
        self.radar_ports = [str(p) for p in (radar_ports or []) if p]
        self.stop_event = threading.Event()
        self._lock = threading.RLock()
        self._state = "disabled" if not self.cfg.enabled else "disconnected"
        self._error = None
        self._port = None
        self._transport = None
        self._parser = FrameStreamParser()
        self._detection = None
        self._open_trace: list[str] = []
        self._handshake_warning = ""
        self._ctrl = initial_controller(self.cfg)
        self._target_bearing = None
        self._target_updated = None
        self._target_until = 0.0
        self._stop_requested = False
        self._stop_done = threading.Event()
        self._stop_done.set()
        self._frames_sent = 0
        self._acks_ok = 0
        self._ack_timeouts = 0
        self._protocol_errors = 0
        self._last_seq = None
        self._last_command = None
        self._last_ack = None
        self._last_frame = None
        self._last_disconnect_reason = None
        # ACK-derived motion feedback for tracking layer 2 (anti gimbal-near
        # interference).  Each successful PAN_SET ACK appends (monotonic, applied
        # travel deg); a significant travel delta also timestamps the movement
        # command so the tracker can blank initiation after commands.
        self._motion_samples = deque(maxlen=16)
        self._last_motion_command_ns = None
        self._applied_travel_deg = self.cfg.initial_travel_deg

    # ---------------------------- public API ----------------------------
    def status(self) -> dict:
        with self._lock:
            now = time.monotonic()
            summary = None
            if self._detection is not None:
                summary = {k: self._detection.get(k) for k in ("status", "selected", "confidence", "note")}
            return {
                "state": self._state,
                "enabled": self.cfg.enabled,
                "mode": "loopback" if self.cfg.loopback else (
                    "auto" if self.cfg.port.lower() == "auto" else "serial"),
                "port": self._port,
                "configured_port": self.cfg.port,
                "error": self._error,
                "frames_sent": self._frames_sent,
                "acks_ok": self._acks_ok,
                "ack_timeouts": self._ack_timeouts,
                "protocol_errors": self._protocol_errors,
                "last_seq": self._last_seq,
                "last_command": dict(self._last_command) if self._last_command else None,
                "last_ack": dict(self._last_ack) if self._last_ack else None,
                "last_frame": self._last_frame,
                "travel_deg": round(self._ctrl.travel_deg, 4),
                "command_count": self._ctrl.command_count,
                "target_bearing_deg": self._target_bearing,
                "direction": self.cfg.direction,
                "target_age_s": (now - self._target_updated) if self._target_updated is not None else None,
                "ttl_ms": self.cfg.ttl_ms,
                "stop_pending": self._stop_requested,
                "detection": summary,
                "serial_open_trace": list(self._open_trace),
                "handshake_warning": self._handshake_warning,
                "last_disconnect_reason": self._last_disconnect_reason,
                "motion": self._motion_snapshot_locked(now, time.time_ns()),
            }

    def _motion_snapshot_locked(self, now_mono: float, now_ns: int | None) -> dict:
        samples = list(self._motion_samples)
        omega = 0.0
        if len(samples) >= 2:
            t1, a1 = samples[-1]
            t0, a0 = samples[-2]
            dt = t1 - t0
            if dt > 1e-4:
                omega = abs(a1 - a0) / dt
            # Old samples no longer describe present angular speed.  While a
            # stationary target lease keeps re-sending PAN_SET, the ACK samples
            # still arrive with ~zero delta and naturally yield omega≈0.
            stale_after = max(0.30, 2.5 / max(float(self.cfg.control_hz), 1.0))
            if now_mono - t1 > stale_after:
                omega = 0.0
        stamp_ns = int(now_ns) if isinstance(now_ns, int) and not isinstance(now_ns, bool) else time.time_ns()
        age_ms = None
        if self._last_motion_command_ns is not None:
            age_ms = max(0.0, (stamp_ns - self._last_motion_command_ns) / 1e6)
        last_sample_age = (now_mono - samples[-1][0]) if samples else None
        return {
            "omega_deg_s": round(float(omega), 4),
            "last_motion_command_age_ms": (round(age_ms, 2) if age_ms is not None else None),
            "last_motion_command_ns": self._last_motion_command_ns,
            "last_applied_travel_deg": round(float(self._applied_travel_deg), 4),
            "last_sample_age_s": (round(last_sample_age, 4) if last_sample_age is not None else None),
            "sample_count": len(samples),
        }

    def motion_snapshot(self, now_ns: int | None = None) -> dict:
        """Raw ACK/command motion state for TrackingService layer 2."""
        with self._lock:
            return self._motion_snapshot_locked(time.monotonic(), now_ns)

    def detect_ports(self) -> dict:
        result = serial_detect.discover_serial_ports(self.radar_ports, self.cfg.port_hints)
        with self._lock:
            self._detection = result
        return result

    def set_target_bearing(self, bearing_deg: float, hold_ms: int | None = None) -> dict:
        if not self.cfg.enabled:
            raise GimbalError("gimbal disabled")
        if isinstance(bearing_deg, bool) or not isinstance(bearing_deg, (int, float)) or not math.isfinite(bearing_deg):
            raise GimbalError("bearing_deg 必须为有限数值")
        hold = self.cfg.target_timeout_ms if hold_ms is None else hold_ms
        if isinstance(hold, bool) or not isinstance(hold, int) or not 50 <= hold <= 600000:
            raise GimbalError("hold_ms 必须为 50..600000 的整数毫秒")
        now = time.monotonic()
        with self._lock:
            self._target_bearing = float(bearing_deg)
            self._target_updated = now
            self._target_until = now + hold / 1000.0
        return self.status()

    def clear_target(self) -> None:
        with self._lock:
            self._target_bearing = None
            self._target_updated = None
            self._target_until = 0.0

    def request_stop(self) -> None:
        with self._lock:
            self._target_bearing = None
            self._target_updated = None
            self._target_until = 0.0
            self._stop_requested = True
            self._stop_done.clear()

    def wait_stop(self, timeout_s: float = 1.0) -> bool:
        """Wait until the task has attempted the requested STOP and ACK."""
        return self._stop_done.wait(timeout_s)

    # ------------------------- transport management -------------------------
    def _set_error(self, message: str, state: str = "error") -> None:
        with self._lock:
            self._error = message
            self._state = state

    def _connect(self) -> bool:
        self._stop_requested = False
        if self.cfg.loopback:
            transport = LoopbackTransport(self.cfg)
            transport.open()
            with self._lock:
                self._transport = transport
                self._port = "loopback"
                self._state = "connected"
                self._error = None
                self._parser = FrameStreamParser()
                self._ctrl = initial_controller(self.cfg)
                self._open_trace = list(transport.open_trace)
                self._handshake_warning = ""
            return True
        selected = None
        selected_device = None
        if self.cfg.port.lower() == "auto":
            result = self.detect_ports()
            if not result.get("selected"):
                with self._lock:
                    self._port = None
                    self._state = "disconnected"
                    self._error = result.get("note") or "no gimbal serial port detected"
                return False
            selected = result["selected"]
            selected_device = result.get("selected_device")
        else:
            selected = self.cfg.port
            selected_device = selected
        try:
            transport = SerialTransport(self.cfg, selected)
            transport.open()
        except Exception as exc:
            with self._lock:
                self._port = None
                self._state = "disconnected"
                self._error = f"open gimbal port {selected!r} failed: {exc}"
                self._open_trace = list(getattr(locals().get("transport"), "open_trace", []) or [])
            return False
        with self._lock:
            self._transport = transport
            self._port = selected
            self._state = "connected"
            self._error = None
            self._parser = FrameStreamParser()
            self._ctrl = initial_controller(self.cfg)
            self._open_trace = list(transport.open_trace)
            self._handshake_warning = transport.handshake_warning
            self._motion_samples.clear()
            self._last_motion_command_ns = None
            self._applied_travel_deg = self.cfg.initial_travel_deg
        return True

    def _drop_transport(self, message: str, state: str = "disconnected") -> None:
        transport = self._transport
        self._transport = None
        if transport is not None:
            try:
                transport.close()
            except Exception:
                pass
        with self._lock:
            self._port = None
            self._state = state
            self._error = message
            self._last_disconnect_reason = message
            self._parser = FrameStreamParser()
            self._motion_samples.clear()
            self._last_motion_command_ns = None
            self._applied_travel_deg = self.cfg.initial_travel_deg

    # ----------------------------- IO helpers -----------------------------
    def _record_command(self, frame: bytes, cmd: dict | None, kind: str) -> None:
        with self._lock:
            self._last_frame = hex_bytes(frame)
            self._last_seq = cmd["sequence"] if cmd else None
            self._last_command = {
                "type": kind, "seq": self._last_seq, "time_ns": time.time_ns(),
                "angle_cdeg": cmd.get("angle_cdeg") if cmd else None,
                "travel_deg": cmd.get("travel_deg") if cmd else None,
                "pwm_us": cmd.get("pwm_us") if cmd else None,
                "saturated": cmd.get("saturated") if cmd else None,
                "rate_limited": cmd.get("rate_limited") if cmd else None,
            }
            self._frames_sent += 1

    def _wait_ack(self, transport, expected_type: int, expected_seq: int,
                  expected_angle: int | None, timeout_s: float) -> dict | None:
        deadline = time.monotonic() + timeout_s
        while True:
            chunk = transport.read_available()
            if chunk:
                for frame in self._parser.feed(chunk):
                    if frame["type"] != CMD_ACK or frame["payload_length"] != 4:
                        with self._lock:
                            self._protocol_errors += 1
                        continue
                    acked_type = frame["payload"][0]
                    status = frame["payload"][1]
                    applied = int.from_bytes(frame["payload"][2:4], "little")
                    if frame["seq"] != expected_seq or acked_type != expected_type:
                        # A delayed ACK for another command is not accepted for this one.
                        continue
                    result = {
                        "ok": status == 0 and (
                            expected_angle is None or applied == expected_angle),
                        "seq": frame["seq"], "acked_type": acked_type, "status": status,
                        "applied_angle_cdeg": applied, "applied_travel_deg": applied / 100.0,
                        "crc16": frame["crc16"], "time_ns": time.time_ns(),
                    }
                    if not result["ok"]:
                        result["error"] = (
                            "MCU ACK status != 0" if status != 0
                            else f"applied angle mismatch: expected {expected_angle}, got {applied}")
                    return result
            if time.monotonic() >= deadline:
                return None
            time.sleep(0.002)

    def _exchange(self, frame: bytes, cmd: dict | None, expected_type: int,
                  expected_angle: int | None, kind: str) -> bool:
        transport = self._transport
        if transport is None:
            return False
        seq = int.from_bytes(frame[4:6], "little")
        timeout_s = self.cfg.ack_timeout_ms / 1000.0
        attempts = self.cfg.ack_retries + 1
        last_failure = "ACK timeout"
        for attempt in range(attempts):
            try:
                self._record_command(frame, {"sequence": seq, **(cmd or {})}, kind)
                transport.write(frame)
            except Exception as exc:
                self._drop_transport(f"gimbal serial write failed: {exc}")
                return False
            started = time.monotonic()
            try:
                result = self._wait_ack(transport, expected_type, seq, expected_angle, timeout_s)
            except Exception as exc:
                self._drop_transport(f"gimbal serial read failed: {exc}")
                return False
            if result is not None:
                result["latency_ms"] = round((time.monotonic() - started) * 1000.0, 3)
                result["attempt"] = attempt + 1
                with self._lock:
                    self._last_ack = result
                    if result["ok"]:
                        self._acks_ok += 1
                        self._state = "connected"
                        self._error = None
                    else:
                        self._protocol_errors += 1
                        self._state = "error"
                        self._error = result.get("error", "invalid gimbal ACK")
                return bool(result["ok"])
            with self._lock:
                self._ack_timeouts += 1
            last_failure = f"gimbal {kind} seq={seq} ACK timeout after {self.cfg.ack_timeout_ms} ms"
        with self._lock:
            self._last_ack = {"ok": False, "seq": seq, "acked_type": expected_type,
                              "error": last_failure, "attempts": attempts, "time_ns": time.time_ns()}
            self._state = "error"
            self._error = last_failure
        return False

    def _send_pan(self, cmd: dict) -> None:
        angle_cdeg = round_half_away(cmd["servo_travel_deg"] * 100)
        try:
            frame = build_pan_frame(angle_cdeg, self.cfg.ttl_ms, True, cmd["sequence"])
        except GimbalError as exc:
            self._set_error(f"invalid gimbal command: {exc}")
            return
        detail = dict(cmd, angle_cdeg=angle_cdeg)
        sent_ns = time.time_ns()
        with self._lock:
            previous_applied = float(self._applied_travel_deg)
        if abs(float(cmd["servo_travel_deg"]) - previous_applied) > 0.01:
            # Timestamp the *sent movement command* as well as ACK-derived
            # velocity: layer 2 blanks initiation for 300 ms after it even if
            # the ACK is delayed/lost.
            with self._lock:
                self._last_motion_command_ns = sent_ns
        self._exchange(frame, {"angle_cdeg": angle_cdeg, "travel_deg": cmd["servo_travel_deg"],
                               "pwm_us": cmd["pwm_us"], "saturated": cmd["saturated"],
                               "rate_limited": cmd["rate_limited"]}, CMD_PAN_SET, angle_cdeg, "pan")
        with self._lock:
            ack = dict(self._last_ack) if self._last_ack else None
            if (ack and ack.get("ok") and ack.get("acked_type") == CMD_PAN_SET
                    and ack.get("seq") == cmd.get("sequence")
                    and ack.get("applied_travel_deg") is not None):
                applied = float(ack["applied_travel_deg"])
                self._motion_samples.append((time.monotonic(), applied))
                self._applied_travel_deg = applied

    def _send_stop(self) -> None:
        if self._transport is None:
            return
        seq = self._ctrl.command_count % 65536
        frame = build_stop_frame(seq)
        self._exchange(frame, {"angle_cdeg": None, "travel_deg": None, "pwm_us": None,
                               "saturated": None, "rate_limited": None}, CMD_STOP, None, "stop")
        with self._lock:
            self._ctrl = type(self._ctrl)(self._ctrl.travel_deg, self._ctrl.initialized,
                                          self._ctrl.command_count, None)

    # ------------------------------ task loop ------------------------------
    def run(self) -> None:
        if not self.cfg.enabled:
            return
        cfg = self.cfg
        tick = 1.0 / cfg.control_hz
        next_detect = 0.0
        last_tick = time.monotonic()
        try:
            while not self.stop_event.is_set():
                now = time.monotonic()
                if self._transport is None:
                    if now >= next_detect:
                        self._connect()
                        next_detect = now + cfg.detect_interval_s
                    if self._transport is None:
                        with self._lock:
                            self._stop_requested = False
                            self._stop_done.set()
                            if self._target_bearing is not None and now > self._target_until:
                                self._target_bearing = None
                                self._target_updated = None
                        last_tick = time.monotonic()
                        self.stop_event.wait(min(tick, max(0.02, next_detect - time.monotonic())))
                        continue
                health_check = getattr(self._transport, "check_health", None)
                if callable(health_check):
                    try:
                        alive, reason = health_check()
                    except Exception as exc:
                        alive, reason = False, f"gimbal serial health check failed: {exc}"
                    if not alive:
                        self._drop_transport(reason or "gimbal serial link lost")
                        next_detect = 0.0
                        last_tick = time.monotonic()
                        continue
                now = time.monotonic()
                dt = max(now - last_tick, 1e-3)
                last_tick = now
                with self._lock:
                    stop_requested = self._stop_requested
                    self._stop_requested = False
                    fresh = self._target_bearing is not None and now <= self._target_until
                    bearing = self._target_bearing if fresh else None
                    if not fresh and self._target_bearing is not None:
                        self._target_bearing = None
                        self._target_updated = None
                if stop_requested:
                    self._send_stop()
                    self._stop_done.set()
                elif bearing is not None:
                    ctrl, cmd = controller_step(self._ctrl, bearing, dt, cfg)
                    self._ctrl = ctrl
                    if cmd["valid"]:
                        self._send_pan(cmd)
                else:
                    self._ctrl, _ = controller_step(self._ctrl, None, dt, cfg)
                self.stop_event.wait(tick)
        finally:
            try:
                if self._transport is not None:
                    self._send_stop()
            except Exception:
                pass
            transport, self._transport = self._transport, None
            if transport is not None:
                try:
                    transport.close()
                except Exception:
                    pass
            with self._lock:
                self._target_bearing = None
                self._target_updated = None
                self._target_until = 0.0
                self._stop_done.set()
                self._state = "disabled" if not self.cfg.enabled else "disconnected"
