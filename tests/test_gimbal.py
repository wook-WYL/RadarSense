import time
import unittest

from backend.gimbal import (
    CMD_ACK, CMD_PAN_SET, CMD_STOP, FrameStreamParser, GimbalConfig,
    GimbalError, GimbalProtocolError, VirtualServo, bearing_to_travel,
    build_ack_frame, build_pan_frame, build_stop_frame, controller_step,
    crc16_ccitt_false, decode_ack_frame, decode_frame, decode_pan_command,
    encode_frame, hex_bytes, initial_controller, travel_to_pwm,
)
from backend.gimbal_service import GimbalService


class GimbalProtocolTests(unittest.TestCase):
    def test_crc_standard_vector(self):
        self.assertEqual(crc16_ccitt_false(b"123456789"), 0x29B1)

    def test_matlab_fixed_vectors(self):
        pan = build_pan_frame(18000, 350, True, 1)
        ack = build_ack_frame(1, CMD_PAN_SET, 0, 18000)
        stop = build_stop_frame(2)
        self.assertEqual(hex_bytes(pan), "A5 5A 01 01 01 00 06 00 50 46 01 5E 01 00 78 1C")
        self.assertEqual(hex_bytes(ack), "A5 5A 01 81 01 00 04 00 01 00 50 46 96 CB")
        self.assertEqual(hex_bytes(stop), "A5 5A 01 02 02 00 00 00 5B E2")
        cmd = decode_pan_command(pan)
        self.assertEqual((cmd["seq"], cmd["angle_cdeg"], cmd["servo_travel_deg"], cmd["ttl_ms"], cmd["enable"]),
                         (1, 18000, 180.0, 350, True))
        result = decode_ack_frame(ack)
        self.assertTrue(result["ok"])
        self.assertEqual(result["applied_angle_cdeg"], 18000)

    def test_strict_frame_validation(self):
        frame = build_pan_frame(1000, 350, True, 0)
        with self.assertRaises(GimbalProtocolError):
            decode_frame(frame[:-1])
        bad = bytearray(frame)
        bad[-1] ^= 1
        with self.assertRaises(GimbalProtocolError):
            decode_frame(bytes(bad))
        with self.assertRaises(GimbalProtocolError):
            encode_frame(1, 65536)
        with self.assertRaises(GimbalProtocolError):
            build_pan_frame(27001, 350)
        with self.assertRaises(GimbalProtocolError):
            encode_frame(0x01, 0, b"x" * 65)
        # valid CRC but nonzero reserved byte must be rejected by PAN decoder
        payload = bytes(frame[8:14])
        bad_reserved = payload[:5] + b"\x01"
        rejected = encode_frame(CMD_PAN_SET, 0, bad_reserved)
        with self.assertRaises(GimbalProtocolError):
            decode_pan_command(rejected)

    def test_stream_parser_resync_and_split(self):
        a = build_ack_frame(1, CMD_PAN_SET, 0, 18000)
        b = build_ack_frame(2, CMD_STOP, 0, 18000)
        parser = FrameStreamParser()
        self.assertEqual(parser.feed(b"junk\xA5" + a[:4]), [])
        frames = parser.feed(a[4:] + b)
        self.assertEqual([f["seq"] for f in frames], [1, 2])
        self.assertEqual(parser.invalid_frames, 0)
        self.assertEqual(parser.discarded_bytes, 5)

    def test_controller_matches_matlab(self):
        cfg = GimbalConfig()
        ctrl = initial_controller(cfg)
        ctrl, cmd = controller_step(ctrl, 0, 0.1, cfg)
        self.assertEqual((cmd["servo_travel_deg"], cmd["pwm_us"], cmd["sequence"]), (135.0, 1500, 0))
        ctrl, cmd = controller_step(ctrl, 90, 0.1, cfg)
        self.assertEqual((cmd["servo_travel_deg"], cmd["pwm_us"], cmd["sequence"]), (153.0, 1633, 1))
        self.assertTrue(cmd["rate_limited"])
        ctrl, cmd = controller_step(ctrl, 200, 0.1, cfg)
        self.assertEqual(cmd["limited_bearing_deg"], 135.0)
        self.assertTrue(cmd["saturated"])
        self.assertEqual(cmd["servo_travel_deg"], 171.0)
        count = ctrl.command_count
        ctrl, cmd = controller_step(ctrl, None, 0.1, cfg)
        self.assertFalse(cmd["valid"])
        self.assertEqual(ctrl.travel_deg, 171.0)
        self.assertEqual(ctrl.command_count, count)
        self.assertEqual(bearing_to_travel(0)["servo_travel_deg"], 135.0)
        self.assertEqual(travel_to_pwm(270), 2500.0)

    def test_virtual_mcu(self):
        cfg = GimbalConfig()
        servo = VirtualServo(cfg)
        ack = servo.apply_frame(build_pan_frame(18000, 350, True, 7))
        decoded = decode_ack_frame(ack)
        self.assertTrue(decoded["ok"])
        self.assertEqual(servo.travel_deg, 180.0)
        self.assertEqual(servo.commands_accepted, 1)
        stop_ack = decode_ack_frame(servo.apply_frame(build_stop_frame(8)))
        self.assertEqual(stop_ack["acked_type"], CMD_STOP)
        self.assertFalse(servo.enabled)
        self.assertEqual(servo.stop_received, 1)

    def test_config_validation(self):
        cfg = GimbalConfig.from_mapping({"enabled": True, "direction": -1, "port_hints": "STM32"})
        self.assertEqual(cfg.direction, -1)
        self.assertEqual(cfg.port_hints, ("STM32",))
        with self.assertRaises(GimbalError):
            GimbalConfig.from_mapping({"direction": 0})
        with self.assertRaises(GimbalError):
            GimbalConfig.from_mapping({"ack_retries": True})


class GimbalLoopbackServiceTests(unittest.TestCase):
    def _wait(self, predicate, timeout=2.0):
        end = time.monotonic() + timeout
        while time.monotonic() < end:
            value = predicate()
            if value:
                return value
            time.sleep(0.01)
        self.fail("condition not reached before timeout")

    def test_aim_rate_limit_ack_and_stop(self):
        cfg = dict(enabled=True, loopback=True, control_hz=50, ack_timeout_ms=40,
                   ack_retries=0, target_timeout_ms=1000, ttl_ms=350)
        svc = GimbalService(cfg, radar_ports=[])
        svc.start()
        try:
            self._wait(lambda: svc.status()["state"] == "connected", 1.0)
            status = svc.set_target_bearing(90, hold_ms=1000)
            self.assertEqual(status["target_bearing_deg"], 90.0)
            self._wait(lambda: svc.status()["frames_sent"] >= 3, 1.0)
            status = svc.status()
            self.assertEqual(status["state"], "connected")
            self.assertEqual(status["acks_ok"], status["frames_sent"])
            self.assertTrue(status["last_ack"]["ok"])
            self.assertGreater(status["travel_deg"], 135.0)
            self.assertLessEqual(status["travel_deg"], 225.0)
            self.assertEqual(status["last_command"]["type"], "pan")
            svc.request_stop()
            self.assertTrue(svc.wait_stop(1.0))
            self._wait(lambda: (svc.status()["last_ack"] or {}).get("acked_type") == CMD_STOP, 1.0)
            status = svc.status()
            self.assertFalse(status["stop_pending"])
            self.assertTrue(status["last_ack"]["ok"])
            self.assertFalse(svc._transport.servo.enabled)
            # A later explicit PAN_SET with enable=1 re-enables the MATLAB-like MCU.
            svc.set_target_bearing(0, hold_ms=500)
            self._wait(lambda: (svc.status()["last_ack"] or {}).get("acked_type") == CMD_PAN_SET, 1.0)
            self.assertTrue(svc._transport.servo.enabled)
        finally:
            svc.stop_event.set()
            svc.join(timeout=2.0)
        self.assertFalse(svc.is_alive())
        self.assertEqual(svc.status()["state"], "disconnected")

    def test_disabled_and_invalid_requests(self):
        svc = GimbalService(dict(enabled=False), [])
        self.assertEqual(svc.status()["state"], "disabled")
        with self.assertRaises(GimbalError):
            svc.set_target_bearing(0)
        self.assertFalse(svc.is_alive())


if __name__ == "__main__":
    unittest.main()
