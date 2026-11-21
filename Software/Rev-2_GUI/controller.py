import os 
import profiles 

class ArrayController: 
    def __init__(self):
        self.spi = None 

    def connect(self):
        if self.spi is not None: 
            return

        os.environ["BLINKA_FT232H"] = "1"
        import board 
        import busio

        # Get SPI pin names and open bus
        clock = getattr(board, profiles.PIN_CLK)
        mosi = getattr(board, profiles.PIN_MOSI)
        miso = getattr(board, profiles.PIN_MISO)

        self.spi = busio.SPI( 
            clock=clock, 
            MOSI=mosi, 
            MISO=miso
        )

    def close(self):
        if self.spi is not None: 
            self.spi.deinit()
            self.spi = None