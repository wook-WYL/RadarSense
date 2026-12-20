import unittest

from backend.serial_detect import rank_serial_ports


def candidate(device, by_id=None, **extra):
    value = {"device": device, "by_id": by_id, "by_path": [], "bus": "usb",
             "driver": "ch341", "vendor_id": "1a86", "product_id": "7523",
             "manufacturer": "QinHeng", "product": "USB Serial", "serial": ""}
    value.update(extra)
    return value


class SerialDetectionTests(unittest.TestCase):
    def test_two_radar_adapters_excluded_mcu_selected(self):
        stm = candidate("/dev/ttyACM0", "/dev/serial/by-id/usb-STMicro_STM32_VCP-if00",
                        vendor_id="0483", product_id="5740", product="STM32 VCP", driver="cdc_acm")
        radars = [candidate("/dev/ttyUSB0", "/dev/serial/by-id/usb-1a86_A"),
                  candidate("/dev/ttyUSB1", "/dev/serial/by-id/usb-1a86_B")]
        result = rank_serial_ports(radars + [stm], exclude_ports=["/dev/ttyUSB0", "/dev/ttyUSB1"])
        self.assertEqual(result["status"], "selected")
        self.assertEqual(result["selected"], "/dev/serial/by-id/usb-STMicro_STM32_VCP-if00")
        self.assertEqual(result["selected_device"], "/dev/ttyACM0")
        self.assertEqual(result["confidence"], "single_usb")
        excluded = [d for d in result["details"] if d["excluded"]]
        self.assertEqual({d["device"] for d in excluded}, {"/dev/ttyUSB0", "/dev/ttyUSB1"})
        self.assertTrue(all("LD2450" in d["reason"] for d in excluded))

    def test_exclusion_accepts_radar_by_id_symlink_path(self):
        radar = candidate("/dev/ttyUSB0", "/dev/serial/by-id/usb-radar-A")
        mcu = candidate("/dev/ttyUSB1", "/dev/serial/by-id/usb-mcu")
        result = rank_serial_ports([radar, mcu], exclude_ports=["/dev/serial/by-id/usb-radar-A"])
        self.assertEqual(result["selected"], "/dev/serial/by-id/usb-mcu")

    def test_multiple_physical_usb_is_ambiguous_without_hint(self):
        a = candidate("/dev/ttyUSB0", "/dev/serial/by-id/usb-A")
        b = candidate("/dev/ttyUSB1", "/dev/serial/by-id/usb-B")
        result = rank_serial_ports([a, b])
        self.assertEqual(result["status"], "ambiguous")
        self.assertIsNone(result["selected"])
        self.assertEqual(result["confidence"], "none")

    def test_unique_hint_selects_matching_mcu(self):
        a = candidate("/dev/ttyUSB0", "/dev/serial/by-id/usb-CH340-A")
        b = candidate("/dev/ttyUSB1", "/dev/serial/by-id/usb-STM32_VCP-B",
                      vendor_id="0483", product="STM32 Virtual COM Port", driver="cdc_acm")
        result = rank_serial_ports([a, b], hints=["stm32"])
        self.assertEqual(result["status"], "selected")
        self.assertEqual(result["selected"], "/dev/serial/by-id/usb-STM32_VCP-B")
        self.assertEqual(result["confidence"], "hint")
        self.assertEqual(result["details"][0]["hint_matched"], ["stm32"])

    def test_multiple_hint_matches_are_ambiguous(self):
        a = candidate("/dev/ttyUSB0", "/dev/serial/by-id/usb-MCU-A")
        b = candidate("/dev/ttyUSB1", "/dev/serial/by-id/usb-MCU-B")
        result = rank_serial_ports([a, b], hints=["MCU"])
        self.assertEqual(result["status"], "ambiguous")
        self.assertIsNone(result["selected"])

    def test_natural_numeric_order_for_equal_candidates(self):
        candidates = [candidate(f"/dev/ttyUSB{n}", f"/dev/serial/by-id/usb-{n}") for n in (1, 10, 2)]
        result = rank_serial_ports(candidates)
        devices = [d["device"] for d in result["details"]]
        self.assertEqual(devices, ["/dev/ttyUSB10", "/dev/ttyUSB2", "/dev/ttyUSB1"])

    def test_virtual_ports_are_not_selected(self):
        virtual = candidate("/dev/ttyUSB0", None, bus="", driver="", product="Virtual Serial", virtual=True)
        result = rank_serial_ports([virtual])
        self.assertIsNone(result["selected"])
        self.assertEqual(result["details"][0]["classification"], "virtual")

    def test_empty_discovery_shape(self):
        result = rank_serial_ports([])
        self.assertEqual(result["status"], "none")
        self.assertIsNone(result["selected"])
        self.assertEqual(result["details"], [])


if __name__ == "__main__":
    unittest.main()
