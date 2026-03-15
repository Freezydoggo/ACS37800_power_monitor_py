"""
Python translation of the SparkFun ACS37800 Power Monitor Library
Original C++ library by Paul Clark @ SparkFun Electronics, January 21st, 2021
https://github.com/sparkfun/SparkFun_ACS37800_Power_Monitor_Arduino_Library

Translated to Python for use with smbus2 (Linux I2C interface).
Install dependency: pip install smbus2

Hardware: Allegro MicroSystems ACS37800 power monitor IC (I2C version)
"""

import time
import struct
import logging
from enum import IntEnum
from dataclasses import dataclass
from typing import Optional, Tuple

# ─── Try to import smbus2 (I2C library for Linux/Raspberry Pi) ───────────────
try:
    import smbus2
    SMBUS_AVAILABLE = True
except ImportError:
    SMBUS_AVAILABLE = False


# ─── Error codes ─────────────────────────────────────────────────────────────

class ACS37800ERR(IntEnum):
    SUCCESS                          = 0
    ERR_I2C_ERROR                    = 1
    ERR_REGISTER_INVALID             = 2
    ERR_REGISTER_READ_MODIFY_WRITE_FAILURE = 3


# ─── Register addresses ───────────────────────────────────────────────────────

class REG(IntEnum):
    # EEPROM registers
    EEPROM_0B = 0x0B
    EEPROM_0F = 0x0F
    # Shadow (RAM mirror of EEPROM) registers
    SHADOW_1B = 0x1B
    SHADOW_1F = 0x1F
    # Volatile registers
    VOLATILE_20 = 0x20
    VOLATILE_21 = 0x21
    VOLATILE_22 = 0x22
    VOLATILE_2A = 0x2A
    VOLATILE_2C = 0x2C
    VOLATILE_2D = 0x2D
    VOLATILE_2F = 0x2F


# ─── Constants ────────────────────────────────────────────────────────────────

CUSTOMER_ACCESS_CODE = 0x4F70656E   # Unlock code for protected writes

# Coarse current sense gain lookup table (indexed by crs_sns bits 0–3)
CRS_SNS_GAINS = [0.5, 1.0, 2.0, 4.0]

# EEPROM ECC status
EEPROM_ECC_NO_ERROR = 0

# Default I2C address
DEFAULT_I2C_ADDRESS = 0x60


# ─── Register bit-field helpers ───────────────────────────────────────────────
# In C++ the library uses packed bitfield unions. Here we use plain integer
# manipulation with helper functions for clarity.

def _extract_bits(value: int, lsb: int, width: int) -> int:
    """Extract 'width' bits starting at 'lsb' from 'value'."""
    mask = (1 << width) - 1
    return (value >> lsb) & mask

def _insert_bits(value: int, field_val: int, lsb: int, width: int) -> int:
    """Insert 'field_val' (masked to 'width' bits) into 'value' at bit 'lsb'."""
    mask = ((1 << width) - 1) << lsb
    return (value & ~mask) | ((field_val & ((1 << width) - 1)) << lsb)

def _signed16(u: int) -> int:
    """Reinterpret a 16-bit unsigned integer as a signed int16."""
    u = u & 0xFFFF
    return u if u < 0x8000 else u - 0x10000

def _signed11(u: int) -> int:
    """Reinterpret an 11-bit value as a signed integer (two's complement)."""
    u = u & 0x7FF
    return u if u < 0x400 else u - 0x800


# ─── Register field accessors (register 0B / 1B) ─────────────────────────────

def reg0B_crs_sns(raw: int) -> int:
    return _extract_bits(raw, 0, 2)   # bits [1:0]


# ─── Register field accessors (register 0F / 1F) ─────────────────────────────

def reg0F_n(raw: int) -> int:
    return _extract_bits(raw, 0, 10)  # bits [9:0]

def reg0F_set_n(raw: int, val: int) -> int:
    return _insert_bits(raw, val, 0, 10)

def reg0F_bypass_n_en(raw: int) -> int:
    return _extract_bits(raw, 10, 1)  # bit 10

def reg0F_set_bypass_n_en(raw: int, val: int) -> int:
    return _insert_bits(raw, val, 10, 1)

def reg0F_i2c_slv_addr(raw: int) -> int:
    return _extract_bits(raw, 16, 7)  # bits [22:16]

def reg0F_set_i2c_slv_addr(raw: int, val: int) -> int:
    return _insert_bits(raw, val, 16, 7)

def reg0F_i2c_dis_slv_addr(raw: int) -> int:
    return _extract_bits(raw, 23, 1)  # bit 23

def reg0F_set_i2c_dis_slv_addr(raw: int, val: int) -> int:
    return _insert_bits(raw, val, 23, 1)

def reg0F_ECC(raw: int) -> int:
    return _extract_bits(raw, 24, 6)  # bits [29:24]


# ─── Register field accessors (register 20) ──────────────────────────────────

def reg20_vrms(raw: int) -> int:
    return _extract_bits(raw, 0, 16)  # bits [15:0]

def reg20_irms(raw: int) -> int:
    return _extract_bits(raw, 16, 16) # bits [31:16]


# ─── Register field accessors (register 21) ──────────────────────────────────

def reg21_pactive(raw: int) -> int:
    return _extract_bits(raw, 0, 16)  # bits [15:0]

def reg21_pimag(raw: int) -> int:
    return _extract_bits(raw, 16, 16) # bits [31:16]


# ─── Register field accessors (register 22) ──────────────────────────────────

def reg22_papparent(raw: int) -> int:
    return _extract_bits(raw, 0, 16)  # bits [15:0]

def reg22_pfactor(raw: int) -> int:
    return _extract_bits(raw, 16, 11) # bits [26:16]

def reg22_posangle(raw: int) -> int:
    return _extract_bits(raw, 27, 1)  # bit 27

def reg22_pospf(raw: int) -> int:
    return _extract_bits(raw, 28, 1)  # bit 28


# ─── Register field accessors (register 2A) ──────────────────────────────────

def reg2A_vcodes(raw: int) -> int:
    return _extract_bits(raw, 0, 16)  # bits [15:0]

def reg2A_icodes(raw: int) -> int:
    return _extract_bits(raw, 16, 16) # bits [31:16]


# ─── Register field accessors (register 2C) ──────────────────────────────────

def reg2C_pinstant(raw: int) -> int:
    return _extract_bits(raw, 0, 16)  # bits [15:0]


# ─── Error flags dataclass ────────────────────────────────────────────────────

@dataclass
class ErrorFlags:
    """Parsed contents of volatile register 0x2D."""
    raw: int = 0

    @property
    def overvoltage(self) -> bool:
        return bool(_extract_bits(self.raw, 0, 1))

    @property
    def undervoltage(self) -> bool:
        return bool(_extract_bits(self.raw, 1, 1))

    @property
    def overcurrent(self) -> bool:
        return bool(_extract_bits(self.raw, 2, 1))

    @property
    def overpowerfactor(self) -> bool:
        return bool(_extract_bits(self.raw, 3, 1))


# ─── Main driver class ────────────────────────────────────────────────────────

class ACS37800:
    """
    Python driver for the Allegro ACS37800 power monitor IC over I2C.

    Usage (Raspberry Pi / Linux with smbus2):
        import smbus2
        bus = smbus2.SMBus(1)
        sensor = ACS37800()
        ok = sensor.begin(address=0x60, bus=bus)

    All 'read' methods return a tuple: (error_code, value_or_values).
    All 'set' / 'write' methods return an error_code (ACS37800ERR).
    ACS37800ERR.SUCCESS (0) means success.
    """

    def __init__(self):
        self._address: int = DEFAULT_I2C_ADDRESS
        self._bus = None                        # smbus2.SMBus instance
        self._debug: bool = False               # Enable debug logging
        self._sense_resistance: float = 0.001  # Ohms (default 1 mΩ)
        self._divider_resistance: float = 1000.0  # Ohms
        self._current_sensing_range: float = 30.0  # Amps (30A part default)
        self._current_coarse_gain: float = 1.0

        # Set up a logger for debug output (replaces Serial in C++)
        self._logger = logging.getLogger("ACS37800")

    # ── Initialisation ────────────────────────────────────────────────────────

    def begin(self, address: int = DEFAULT_I2C_ADDRESS, bus=None) -> bool:
        """
        Initialise I2C communication.

        Args:
            address: 7-bit I2C address of the ACS37800 (default 0x60).
            bus: An open smbus2.SMBus instance, e.g. smbus2.SMBus(1).

        Returns:
            True on success, False if communication fails.
        """
        self._address = address
        self._bus = bus

        err, gain = self.get_current_coarse_gain()
        if err == ACS37800ERR.SUCCESS:
            self._current_coarse_gain = gain
            self._debug_print(f"begin: success! _current_coarse_gain is: {gain:.1f}")
        else:
            self._debug_print(f"begin: failed! get_current_coarse_gain returned: {err}")

        return err == ACS37800ERR.SUCCESS

    def enable_debugging(self, level=logging.DEBUG):
        """Enable debug output via Python's logging module."""
        self._debug = True
        logging.basicConfig(level=level)

    # ── Low-level I2C register access ─────────────────────────────────────────

    def read_register(self, reg_addr: int) -> Tuple[ACS37800ERR, int]:
        """
        Read a 32-bit register (little-endian, 4 bytes) from the ACS37800.

        Returns:
            (error, 32-bit integer value)
        """
        if self._bus is None:
            return ACS37800ERR.ERR_I2C_ERROR, 0
        try:
            # Write register address then read 4 bytes
            data = self._bus.read_i2c_block_data(self._address, reg_addr, 4)
            # Little-endian: LSB first
            value = data[0] | (data[1] << 8) | (data[2] << 16) | (data[3] << 24)
            return ACS37800ERR.SUCCESS, value
        except Exception as e:
            self._debug_print(f"read_register: I2C error: {e}")
            return ACS37800ERR.ERR_I2C_ERROR, 0

    def write_register(self, reg_addr: int, data: int) -> ACS37800ERR:
        """
        Write a 32-bit value to a register (little-endian, 4 bytes).

        Returns:
            ACS37800ERR error code
        """
        if self._bus is None:
            return ACS37800ERR.ERR_I2C_ERROR
        try:
            # Pack as little-endian 32-bit
            bytes_to_write = [
                data & 0xFF,
                (data >> 8) & 0xFF,
                (data >> 16) & 0xFF,
                (data >> 24) & 0xFF,
            ]
            self._bus.write_i2c_block_data(self._address, reg_addr, bytes_to_write)
            return ACS37800ERR.SUCCESS
        except Exception as e:
            self._debug_print(f"write_register: I2C error: {e}")
            return ACS37800ERR.ERR_I2C_ERROR

    # ── Configuration setters ─────────────────────────────────────────────────

    def set_sense_resistance(self, ohms: float):
        """Set the sense resistor value in Ohms."""
        self._sense_resistance = ohms

    def set_divider_resistance(self, ohms: float):
        """Set the voltage-divider resistance in Ohms."""
        self._divider_resistance = ohms

    def set_current_range(self, amps: float):
        """
        Set the current sensing range in Amps.
        30.0 for the 30A part (ACS37800KMACTR-030B3-I2C).
        90.0 for the 90A part (ACS37800KMACTR-090B3-I2C).
        """
        self._current_sensing_range = amps

    # ── I2C address change ────────────────────────────────────────────────────

    def set_i2c_address(self, new_address: int) -> ACS37800ERR:
        """
        Permanently change the I2C address stored in EEPROM.

        Args:
            new_address: New 7-bit I2C address.

        Returns:
            ACS37800ERR error code.
        """
        # Unlock customer access
        err = self.write_register(REG.VOLATILE_2F, CUSTOMER_ACCESS_CODE)
        if err != ACS37800ERR.SUCCESS:
            self._debug_print(f"set_i2c_address: unlock returned: {err}")
            return err

        # Read EEPROM register 0F
        err, raw = self.read_register(REG.EEPROM_0F)
        if err != ACS37800ERR.SUCCESS:
            self._debug_print(f"set_i2c_address: read 0F returned: {err}")
            return err

        # Update address fields and write back
        raw = reg0F_set_i2c_slv_addr(raw, new_address & 0x7F)
        raw = reg0F_set_i2c_dis_slv_addr(raw, 1)
        err = self.write_register(REG.EEPROM_0F, raw)
        if err != ACS37800ERR.SUCCESS:
            self._debug_print(f"set_i2c_address: write 0F returned: {err}")
            return err

        # Lock customer access
        err = self.write_register(REG.VOLATILE_2F, 0)
        if err != ACS37800ERR.SUCCESS:
            return err

        time.sleep(0.1)  # Allow EEPROM write to complete

        # Verify
        err, raw = self.read_register(REG.EEPROM_0F)
        if err != ACS37800ERR.SUCCESS:
            return err

        if reg0F_i2c_slv_addr(raw) == new_address and reg0F_ECC(raw) == EEPROM_ECC_NO_ERROR:
            return ACS37800ERR.SUCCESS
        else:
            self._debug_print(
                f"set_i2c_address: verification failed. "
                f"addr=0x{reg0F_i2c_slv_addr(raw):02X}, ECC={reg0F_ECC(raw)}"
            )
            return ACS37800ERR.ERR_REGISTER_READ_MODIFY_WRITE_FAILURE

    # ── Number-of-samples configuration ──────────────────────────────────────

    def set_number_of_samples(self, n_samples: int, write_eeprom: bool = False) -> ACS37800ERR:
        """
        Set the number of samples used for RMS calculations.
        bypass_n_enable must be True for this to take effect.

        Args:
            n_samples: Number of samples (0–1023, 10-bit value).
            write_eeprom: If True, also persist to EEPROM.

        Returns:
            ACS37800ERR error code.
        """
        err = self.write_register(REG.VOLATILE_2F, CUSTOMER_ACCESS_CODE)
        if err != ACS37800ERR.SUCCESS:
            return err

        # Update shadow register 1F
        err, raw = self.read_register(REG.SHADOW_1F)
        if err != ACS37800ERR.SUCCESS:
            return err

        raw = reg0F_set_n(raw, n_samples & 0x3FF)
        err = self.write_register(REG.SHADOW_1F, raw)
        if err != ACS37800ERR.SUCCESS:
            return err

        if write_eeprom:
            err, raw = self.read_register(REG.EEPROM_0F)
            if err != ACS37800ERR.SUCCESS:
                return err
            raw = reg0F_set_n(raw, n_samples & 0x3FF)
            err = self.write_register(REG.EEPROM_0F, raw)
            if err != ACS37800ERR.SUCCESS:
                return err

        # Lock and wait
        self.write_register(REG.VOLATILE_2F, 0)
        time.sleep(0.1)
        return ACS37800ERR.SUCCESS

    def get_number_of_samples(self) -> Tuple[ACS37800ERR, int]:
        """
        Read the number of samples from shadow memory.

        Returns:
            (error, n_samples)
        """
        err, raw = self.read_register(REG.SHADOW_1F)
        if err != ACS37800ERR.SUCCESS:
            return err, 0
        return ACS37800ERR.SUCCESS, reg0F_n(raw)

    # ── Bypass-N-Enable flag ──────────────────────────────────────────────────

    def set_bypass_n_enable(self, bypass: bool, write_eeprom: bool = False) -> ACS37800ERR:
        """
        Set or clear the Bypass_N_Enable flag.
        When True, the custom number-of-samples value (set via set_number_of_samples)
        is used instead of the automatic value.

        Args:
            bypass: True to enable bypass, False to disable.
            write_eeprom: If True, also persist to EEPROM.

        Returns:
            ACS37800ERR error code.
        """
        err = self.write_register(REG.VOLATILE_2F, CUSTOMER_ACCESS_CODE)
        if err != ACS37800ERR.SUCCESS:
            return err

        err, raw = self.read_register(REG.SHADOW_1F)
        if err != ACS37800ERR.SUCCESS:
            return err

        raw = reg0F_set_bypass_n_en(raw, 1 if bypass else 0)
        err = self.write_register(REG.SHADOW_1F, raw)
        if err != ACS37800ERR.SUCCESS:
            return err

        if write_eeprom:
            err, raw = self.read_register(REG.EEPROM_0F)
            if err != ACS37800ERR.SUCCESS:
                return err
            raw = reg0F_set_bypass_n_en(raw, 1 if bypass else 0)
            self.write_register(REG.EEPROM_0F, raw)

        self.write_register(REG.VOLATILE_2F, 0)
        time.sleep(0.1)
        return ACS37800ERR.SUCCESS

    def get_bypass_n_enable(self) -> Tuple[ACS37800ERR, bool]:
        """
        Read the Bypass_N_Enable flag from shadow memory.

        Returns:
            (error, bypass_enabled)
        """
        err, raw = self.read_register(REG.SHADOW_1F)
        if err != ACS37800ERR.SUCCESS:
            return err, False
        return ACS37800ERR.SUCCESS, bool(reg0F_bypass_n_en(raw))

    # ── Gain ──────────────────────────────────────────────────────────────────

    def get_current_coarse_gain(self) -> Tuple[ACS37800ERR, float]:
        """
        Read the coarse current gain setting from shadow memory.

        Returns:
            (error, gain_multiplier)  — gain is one of 0.5, 1.0, 2.0, 4.0
        """
        err, raw = self.read_register(REG.SHADOW_1B)
        if err != ACS37800ERR.SUCCESS:
            self._debug_print(f"get_current_coarse_gain: read 1B returned: {err}")
            return err, 0.0

        crs_sns = reg0B_crs_sns(raw)
        gain = CRS_SNS_GAINS[crs_sns] if crs_sns < len(CRS_SNS_GAINS) else 1.0
        self._debug_print(f"get_current_coarse_gain: shadow gain is: {gain:.1f}")
        return ACS37800ERR.SUCCESS, gain

    # ── Measurement reads ─────────────────────────────────────────────────────

    def read_rms(self) -> Tuple[ACS37800ERR, float, float]:
        """
        Read RMS voltage and current from volatile register 0x20.

        Returns:
            (error, v_rms_volts, i_rms_amps)
        """
        err, raw = self.read_register(REG.VOLATILE_20)
        if err != ACS37800ERR.SUCCESS:
            self._debug_print(f"read_rms: read reg 20 returned: {err}")
            return err, 0.0, 0.0

        resistor_multiplier = (self._divider_resistance + self._sense_resistance) / self._sense_resistance

        # vrms: unsigned 16-bit (bits [15:0])
        vrms_raw = reg20_vrms(raw)
        volts = float(vrms_raw)
        volts /= 55000.0      # Fraction of ADC full scale (16-bit)
        volts *= 250.0        # mV (±250 mV differential range)
        volts /= 1000.0       # V
        volts *= resistor_multiplier

        # irms: signed 16-bit (bits [31:16])
        irms_raw = _signed16(reg20_irms(raw))
        amps = float(irms_raw)
        amps /= 55000.0       # Fraction of ADC full scale
        amps *= self._current_sensing_range  # Amps

        self._debug_print(f"read_rms: {volts:.4f} V, {amps:.4f} A")
        return ACS37800ERR.SUCCESS, volts, amps

    def read_power_active_reactive(self) -> Tuple[ACS37800ERR, float, float]:
        """
        Read active and reactive power from volatile register 0x21.

        Returns:
            (error, p_active_watts, p_reactive_var)
        """
        err, raw = self.read_register(REG.VOLATILE_21)
        if err != ACS37800ERR.SUCCESS:
            self._debug_print(f"read_power_active_reactive: read reg 21 returned: {err}")
            return err, 0.0, 0.0

        resistor_multiplier = (self._divider_resistance + self._sense_resistance) / self._sense_resistance
        lsb_per_mw = 3.08 * (30.0 / self._current_sensing_range)   # Corrected LSB/mW
        lsb_per_mvar = 6.15 * (30.0 / self._current_sensing_range)  # Corrected LSB/mVAR

        # pactive: signed 16-bit
        p_active_raw = _signed16(reg21_pactive(raw))
        p_active = float(p_active_raw) / lsb_per_mw * resistor_multiplier / 1000.0  # W

        # pimag: unsigned 16-bit
        p_reactive_raw = reg21_pimag(raw)
        p_reactive = float(p_reactive_raw) / lsb_per_mvar * resistor_multiplier / 1000.0  # VAR

        self._debug_print(f"read_power_active_reactive: {p_active:.4f} W, {p_reactive:.4f} VAR")
        return ACS37800ERR.SUCCESS, p_active, p_reactive

    def read_power_factor(self) -> Tuple[ACS37800ERR, float, float, bool, bool]:
        """
        Read apparent power and power factor from volatile register 0x22.

        Returns:
            (error, p_apparent_va, power_factor, pos_angle, pos_pf)
            - p_apparent_va:  Apparent power in VA
            - power_factor:   Power factor (–1 to ~+1)
            - pos_angle:      True if phase angle is positive (leading)
            - pos_pf:         True if power factor is positive
        """
        err, raw = self.read_register(REG.VOLATILE_22)
        if err != ACS37800ERR.SUCCESS:
            self._debug_print(f"read_power_factor: read reg 22 returned: {err}")
            return err, 0.0, 0.0, False, False

        resistor_multiplier = (self._divider_resistance + self._sense_resistance) / self._sense_resistance
        lsb_per_mva = 6.15 * (30.0 / self._current_sensing_range)

        # papparent: unsigned 16-bit
        p_apparent_raw = reg22_papparent(raw)
        p_apparent = float(p_apparent_raw) / lsb_per_mva * resistor_multiplier / 1000.0  # VA

        # pfactor: signed 11-bit fixed-point with 10 fractional bits
        # C++ shifts left by 5 into a signed int16, then divides by 32768
        pfactor_raw = reg22_pfactor(raw)
        # Reinterpret as signed 11-bit
        pfactor_signed = _signed11(pfactor_raw)
        power_factor = float(pfactor_signed) / 1024.0  # 2^10 fractional bits → range –1 to ~+1

        pos_angle = bool(reg22_posangle(raw))
        pos_pf = bool(reg22_pospf(raw))

        self._debug_print(
            f"read_power_factor: {p_apparent:.4f} VA, PF={power_factor:.4f}, "
            f"posangle={pos_angle}, pospf={pos_pf}"
        )
        return ACS37800ERR.SUCCESS, p_apparent, power_factor, pos_angle, pos_pf

    def read_instantaneous(self) -> Tuple[ACS37800ERR, float, float, float]:
        """
        Read instantaneous voltage, current and power from registers 0x2A / 0x2C.

        Returns:
            (error, v_inst_volts, i_inst_amps, p_inst_watts)
        """
        # Read 0x2A (vcodes, icodes)
        err, raw_2a = self.read_register(REG.VOLATILE_2A)
        if err != ACS37800ERR.SUCCESS:
            self._debug_print(f"read_instantaneous: read reg 2A returned: {err}")
            return err, 0.0, 0.0, 0.0

        resistor_multiplier = (self._divider_resistance + self._sense_resistance) / self._sense_resistance

        # vcodes: signed 16-bit — "Voltage Channel ADC Sensitivity: 110 LSB/mV"
        vcodes = _signed16(reg2A_vcodes(raw_2a))
        volts = float(vcodes)
        volts /= 27500.0    # Fraction of full scale (110 LSB/mV × 250 mV = 27500)
        volts *= 250.0      # mV
        volts /= 1000.0     # V
        volts *= resistor_multiplier

        # icodes: signed 16-bit
        icodes = _signed16(reg2A_icodes(raw_2a))
        amps = float(icodes)
        amps /= 27500.0
        amps *= self._current_sensing_range

        # Read 0x2C (pinstant)
        err, raw_2c = self.read_register(REG.VOLATILE_2C)
        if err != ACS37800ERR.SUCCESS:
            self._debug_print(f"read_instantaneous: read reg 2C returned: {err}")
            return err, 0.0, 0.0, 0.0

        lsb_per_mw = 3.08 * (30.0 / self._current_sensing_range)
        pinstant = _signed16(reg2C_pinstant(raw_2c))
        power = float(pinstant) / lsb_per_mw * resistor_multiplier / 1000.0  # W

        self._debug_print(f"read_instantaneous: {volts:.4f} V, {amps:.4f} A, {power:.4f} W")
        return ACS37800ERR.SUCCESS, volts, amps, power

    def read_error_flags(self) -> Tuple[ACS37800ERR, ErrorFlags]:
        """
        Read error/status flags from volatile register 0x2D.

        Returns:
            (error, ErrorFlags)
        """
        err, raw = self.read_register(REG.VOLATILE_2D)
        flags = ErrorFlags(raw=raw if err == ACS37800ERR.SUCCESS else 0)
        if err != ACS37800ERR.SUCCESS:
            self._debug_print(f"read_error_flags: read reg 2D returned: {err}")
        return err, flags

    # ── Internal helpers ──────────────────────────────────────────────────────

    def _debug_print(self, msg: str):
        if self._debug:
            self._logger.debug(msg)


# ─── Example / quick test ─────────────────────────────────────────────────────

if __name__ == "__main__":
    """
    Quick smoke-test when run directly.
    Requires smbus2 and a connected ACS37800 on I2C bus 1 at address 0x60.
    """
    logging.basicConfig(level=logging.DEBUG)

    if not SMBUS_AVAILABLE:
        print("smbus2 not installed. Run: pip install smbus2")
        exit(1)

    bus = smbus2.SMBus(1)  # I2C bus 1 (Raspberry Pi default)
    sensor = ACS37800()
    sensor.enable_debugging()

    # Configure for SparkFun Qwiic Power Monitor board
    sensor.set_sense_resistance(0.001)    # 1 mΩ
    sensor.set_divider_resistance(1000.0) # 1 kΩ
    sensor.set_current_range(30.0)        # 30 A part

    ok = sensor.begin(address=0x60, bus=bus)
    print(f"begin() returned: {ok}")

    if ok:
        err, v, i = sensor.read_rms()
        print(f"RMS → V={v:.3f} V, I={i:.3f} A  (err={err.name})")

        err, pa, pr = sensor.read_power_active_reactive()
        print(f"Power → Active={pa:.3f} W, Reactive={pr:.3f} VAR  (err={err.name})")

        err, papp, pf, posangle, pospf = sensor.read_power_factor()
        print(f"PF → Apparent={papp:.3f} VA, PF={pf:.3f}, posangle={posangle}  (err={err.name})")

        err, vi, ii, pi = sensor.read_instantaneous()
        print(f"Inst → V={vi:.3f} V, I={ii:.3f} A, P={pi:.3f} W  (err={err.name})")

        err, flags = sensor.read_error_flags()
        print(f"Errors → OV={flags.overvoltage}, UV={flags.undervoltage}, "
              f"OC={flags.overcurrent}  (err={err.name})")
