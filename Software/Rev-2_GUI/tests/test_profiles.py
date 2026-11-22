"""Run from Rev-2_GUI with: python tests/test_profiles.py
    A test for a disconnected FT232H, used to test the connection to the device
"""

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
            self.assertIsNotNone(
                controller.spi,
                "connect() returned without creating an SPI connection",
            )
        finally:
            controller.close()

        self.assertIsNone(controller.spi)


if __name__ == "__main__":
    unittest.main(verbosity=2)