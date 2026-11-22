import os 
import profiles 

class ArrayController: 
    def __init__(self):
        self.spi = None 
        self.gpio = {}

    def connect(self):
        os.environ["BLINKA_FT232H"] = "1"
        import board 
        import busio
        import digitalio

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

    def _require_connected(self):
        if self.spi is None:
            raise RuntimeError("Connect to the FT232H first.")

    @staticmethod
    def _raise_first(errors):
        """Raise the first collected error, noting any later ones."""
        if not errors:
            return
        for later in errors[1:]:
            errors[0].add_note(f"Also failed: {later!r}")
        raise errors[0]
        
    def _sleep_mux(self):
            """
            De-assert G1 — all demux Y outputs return HIGH.
            The rising edge on the selected line latches data into the RFIC.
            Leave the demux in this state when idle.
            """
            self.gpio["g1"].value = False

    # ------------------------------------------------------------------ #
    #  Power management  (follow datasheet power-up / power-down sequence)
    # ------------------------------------------------------------------ #

    def power_on(self):
        """
        Assert V_EN to enable +/- rail LDOs.
        DC barrel jack must already be connected before calling this.
        After this returns it is safe to use SPI, VPD_EN, and TR_CTRL.
        Default state after power-on is RX.
        """
        self._require_connected()
        self.gpio["v_en"].value = True

    def power_off(self):
        """
        Safe power-down per datasheet sequence:
        1. Stop SPI / pull demux to sleep
        2. Pull VPD_EN low
        3. Pull V_EN low
        """
        self._require_connected()
        # Attempt every disable in order
        errors = []
        try:
            self._sleep_mux()
        except Exception as e:
            errors.append(e)
        try:
            self.gpio["vpf"].value = False
        except Exception as e:
            errors.append(e)
        try:
            self.gpio["v_en"].value = False
        except Exception as e:
            errors.append(e)
        self._raise_first(errors)
        print("VPD_EN then V_EN de-asserted — ICs off. Safe to disconnect DC.")

    def amps_on(self):
        """Assert VPD_EN to enable forward power amplifiers. V_EN must be on first."""
        self._require_connected()
        if not self.gpio["v_en"].value:
            raise RuntimeError("Call power_on() before enabling the amplifiers.")
        self.gpio["vpf"].value = True
        print("VPD_EN asserted — power amplifiers enabled.")

    def amps_off(self):
        """De-assert VPD_EN to disable forward power amplifiers."""
        self._require_connected()
        self.gpio["vpf"].value = False
        print("VPD_EN de-asserted — power amplifiers disabled.")

    # ------------------------------------------------------------------ #
    #  Demux control
    # ------------------------------------------------------------------ #

    def _select_mux(self, index: int):
        """
        Drive A/B/C address lines and assert G1 to enable one demux output (active LOW).
        The selected Y output goes LOW, which holds CS low on the target RFIC
        for the duration of the SPI transaction.
        """
        self._require_connected()
        if type(index) is not int or not 0 <= index <= 7:
            raise ValueError("Decoder index must be an integer from 0 to 7.")

        # Disable the decoder before changing its address.
        self._sleep_mux()
        self.gpio["a"].value = bool(index & 0b001)
        self.gpio["b"].value = bool(index & 0b010)
        self.gpio["c"].value = bool(index & 0b100)

        #Turn on the decoder again, now that address is set
        self.gpio["g1"].value = True

    # ------------------------------------------------------------------ #
    #  SPI helpers
    # ------------------------------------------------------------------ #

    def _spi_write(self, data: bytearray):
        self._require_connected()
        if not self.spi.try_lock():
            raise RuntimeError("SPI bus is busy. Try again.")
        try:
            self.spi.write(data)
        finally:
            self.spi.unlock()

    @staticmethod
    def _reverse_bits(byte_val: int) -> int:
        """Reverse bit order for LSB-first devices (RFSA3713 attenuator)."""
        return int('{:08b}'.format(byte_val)[::-1], 2)

    # ------------------------------------------------------------------ #
    #  RFIC commands
    # ------------------------------------------------------------------ #

    def send_phase(self, channel: int, val: int):
        """
        Write to phase shifter on channel 0-3.
        MAPS-010164 is MSB-first - no bit reversal needed.
        val: 0-63  (6-bit, 64 states, 5.625 deg/LSB)
        The demux CS line is held LOW during the transaction; the rising
        edge from _sleep_mux() latches the data into the device.
        """
        self._require_connected()
        if type(channel) is not int or channel not in profiles.PS_MUX:
            raise ValueError("Phase channel must be an integer from 0 to 3.")
        if type(val) is not int or not 0 <= val <= 63:
            raise ValueError("Phase value must be an integer from 0 to 63.")
        if not self.gpio["v_en"].value:
            raise RuntimeError("Call power_on() before setting phase.")

        mux_idx = profiles.PS_MUX[channel]
        data = bytearray([val & 0x3F])
        try:
            self._select_mux(mux_idx)
            self._spi_write(data)
        finally:
            self._sleep_mux()

        print(f"  Phase ch{channel} (PS{channel}, mux Y{mux_idx}): {val}  "
              f"({val * 5.625:.3f} deg)")
        
    def send_attn(self, channel: int, val: int):
        """
        Write to attenuator on channel 0-3.
        RFSA3713 is LSB-first - bits are reversed before sending.
        Two-byte transfer: data byte (reversed) then address byte (0x00, reversed).
        val: 0-127  (7-bit, 128 states, 0.254 dB/LSB)
        The demux CS line is held LOW during the transaction; the rising
        edge from _sleep_mux() latches the data into the device.
        """
        self._require_connected()
        if type(channel) is not int or channel not in profiles.ATTN_MUX:
            raise ValueError("Attenuation channel must be an integer from 0 to 3.")
        if type(val) is not int or not 0 <= val <= 127:
            raise ValueError("Attenuation value must be an integer from 0 to 127.")
        if not self.gpio["v_en"].value:
            raise RuntimeError("Call power_on() before setting attenuation.")

        mux_idx = profiles.ATTN_MUX[channel]
        data = bytearray([
            self._reverse_bits(val & 0x7F),
            self._reverse_bits(0x00),
        ])
        try:
            self._select_mux(mux_idx)
            self._spi_write(data)
        finally:
            self._sleep_mux()

        print(f"  Attn  ch{channel} (AT{channel}, mux Y{mux_idx}): {val}  "
              f"({val * 0.254:.3f} dB)")
    
    def close(self):
        # Try every step, but raise only the first error 
        errors = []
        try:
            try:
                if self.spi is not None and all(name in self.gpio for name in ("g1", "vpf", "v_en")):
                    self.power_off()
            except Exception as e:
                errors.append(e)
            for pin in self.gpio.values():
                try:
                    pin.deinit()
                except Exception as e:
                    errors.append(e)
            try:
                if self.spi is not None:
                    self.spi.deinit()
            except Exception as e:
                errors.append(e)
        finally:
            self.gpio.clear()
            self.spi = None
        self._raise_first(errors)