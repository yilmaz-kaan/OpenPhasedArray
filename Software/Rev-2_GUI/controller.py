import os 
os.environ["BLINKA_FT232H"] = "1"
import profiles 
import board 
import busio
import digitalio

class ArrayController: 
    def __init__(self):
        self.spi = None 
        self.gpio = {}

    def connect(self):
        if self.spi is not None: 
            return


        try:
            # SPI bus (held low until V_EN is asserted)
            clock = getattr(board, profiles.PIN_CLK)
            mosi = getattr(board, profiles.PIN_MOSI)
            miso = getattr(board, profiles.PIN_MISO)

            self.spi = busio.SPI(clock=clock, MOSI=mosi, MISO=miso)

            # Per datasheet power-up sequence: assert ALL lines low before DC is connected
            pins = {
                "g1": profiles.PIN_G1,
                "vpf": profiles.PIN_VPF,
                "v_en": profiles.PIN_VEN,
                "tr": profiles.PIN_TR,
                "a": profiles.PIN_A,
                "b": profiles.PIN_B,
                "c": profiles.PIN_C,
                "dev_id": profiles.PIN_DID,
            }
            for name, pin_name in pins.items(): 
                pin = digitalio.DigitalInOut(getattr(board, pin_name))
                self.gpio[name] = pin
                pin.switch_to_output(value=False) # Set GPIO to Output and assert LOW
        except Exception: 
            self.close()
            raise

    def close(self):
        try:
            if self.spi is not None:
                self.spi.deinit()
        finally:
            self.spi = None
            for pin in self.gpio.values():
                pin.deinit()
            self.gpio.clear()