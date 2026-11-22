import sys
import unittest
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent.parent))

import profiles
from controller import ArrayController


class StartupTests(unittest.TestCase):
    # Checks that the configured FT232H pins match our expected assignments.
    def test_pin_assignments(self):
        expected = {
            "PIN_A": "C0", "PIN_B": "C1", "PIN_C": "C2",
            "PIN_TR": "C3", "PIN_VEN": "C4", "PIN_VPF": "C5",
            "PIN_DID": "C6", "PIN_G1": "C7",
            "PIN_CLK": "SCK", "PIN_MOSI": "MOSI", "PIN_MISO": "MISO",
        }
        for name, pin in expected.items():
            with self.subTest(name=name):
                self.assertEqual(getattr(profiles, name, None), pin)

    # Checks the RF channel-to-decoder mappings.
    def test_channel_mapping(self):
        self.assertEqual(profiles.PS_MUX, {0: 7, 1: 6, 2: 5, 3: 4})
        self.assertEqual(profiles.ATTN_MUX, {0: 0, 1: 1, 2: 2, 3: 3})

    # Check if the FT232H SPI connection opens and closes.
    def test_ft232h_connection(self):
        controller = ArrayController()
        try:
            controller.connect()
            import digitalio

            self.assertIsNotNone(controller.spi)

            # Checks that all eight GPIO objects were created.
            self.assertEqual(set(controller.gpio), {"g1", "vpf", "v_en", "tr", "a", "b", "c", "dev_id"})

            # Checks output direction and the reported initial LOW state.
            for name, pin in controller.gpio.items():
                with self.subTest(pin=name):
                    self.assertEqual(pin.direction, digitalio.Direction.OUTPUT)
                    self.assertFalse(pin.value)
        finally:
            controller.close()

        # Checks that the controller released its SPI and GPIO references.
        self.assertIsNone(controller.spi)
        self.assertEqual(controller.gpio, {})

    # Checks SPI commands, input validation, and decoder release on an isolated FT232H.
    def test_spi_commands(self):
        controller = ArrayController()
        try:
            controller.connect()

            # Checks that SPI commands are blocked before the rail enable is asserted.
            for command in (controller.send_phase, controller.send_attn):
                with self.subTest(command=command.__name__, state="power off"):
                    with self.assertRaises(RuntimeError):
                        command(0, 0)

            controller.power_on()

            for command, maximum in ((controller.send_phase, 63), (controller.send_attn, 127)):
                # Checks both valid endpoints on every channel.
                for channel in range(4):
                    for value in (0, maximum):
                        with self.subTest(command=command.__name__, channel=channel, value=value):
                            command(channel, value)
                            self.assertFalse(controller.gpio["g1"].value)

                # Checks invalid channels and values are rejected.
                for channel, value in ((-1, 0), (4, 0), (0, -1), (0, maximum + 1), (0, 1.5)):
                    with self.subTest(command=command.__name__, channel=channel, value=value):
                        with self.assertRaises(ValueError):
                            command(channel, value)
                        self.assertFalse(controller.gpio["g1"].value)
        finally:
            controller.close()

        # Checks cleanup and that closing twice is harmless.
        self.assertIsNone(controller.spi)
        self.assertEqual(controller.gpio, {})
        controller.close()
if __name__ == "__main__":
    unittest.main(verbosity=2)