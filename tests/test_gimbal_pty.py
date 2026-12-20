import os
import pty
import select
import threading
import time
import tty
import unittest

from backend.gimbal import CMD_PAN_SET, CMD_STOP, GimbalConfig, VirtualServo, build_ack_frame
from backend.gimbal_service import GimbalService


class GimbalPtyTransportTests(unittest.TestCase):
    """Exercise the real pyserial path against a tiny virtual MCU on a PTY."""

    def test_serial_transport_ack_and_multiple_commands(self):
        master, slave = pty.openpty()
        tty.setraw(slave)
        path = os.ttyname(slave)
        servo = VirtualServo(GimbalConfig())
        stop = threading.Event()
        errors = []

        def mcu():
            while not stop.is_set():
                ready, _, _ = select.select([master], [], [], 0.02)
                if not ready:
                    continue
                try:
                    frame = os.read(master, 4096)
                    if frame:
                        os.write(master, servo.apply_frame(frame))
                except Exception as exc:  # surfaced by the assertion below
                    errors.append(str(exc))
                    break

        worker = threading.Thread(target=mcu, daemon=True)
        worker.start()
        cfg = dict(enabled=True, loopback=False, port=path, boot_delay_s=0.0,
                   control_hz=20, ack_timeout_ms=300, ack_retries=1,
                   target_timeout_ms=1000, release_dtr=True, release_rts=True)
        svc = GimbalService(cfg, radar_ports=[])
        svc.start()
        try:
            end = time.monotonic() + 2.0
            while time.monotonic() < end and svc.status()["state"] != "connected":
                time.sleep(0.01)
            self.assertEqual(svc.status()["state"], "connected")
            self.assertEqual(svc.status()["port"], path)
            svc.set_target_bearing(45.0, hold_ms=1000)
            end = time.monotonic() + 2.5
            while time.monotonic() < end and svc.status()["acks_ok"] < 2:
                time.sleep(0.01)
            status = svc.status()
            self.assertEqual(status["state"], "connected", status.get("error"))
            self.assertGreaterEqual(status["acks_ok"], 2)
            self.assertEqual(status["ack_timeouts"], 0)
            self.assertTrue(status["last_ack"]["ok"])
            self.assertEqual(status["last_ack"]["acked_type"], CMD_PAN_SET)
            self.assertGreater(servo.travel_deg, 135.0)
            self.assertTrue(servo.enabled)
            svc.request_stop()
            self.assertTrue(svc.wait_stop(1.0))
            self.assertEqual(svc.status()["last_ack"]["acked_type"], CMD_STOP)
            self.assertFalse(servo.enabled)
            self.assertEqual(errors, [])
        finally:
            svc.stop_event.set()
            svc.join(timeout=2.0)
            stop.set()
            worker.join(timeout=1.0)
            os.close(master)
            os.close(slave)
        self.assertFalse(svc.is_alive())


if __name__ == "__main__":
    unittest.main()
