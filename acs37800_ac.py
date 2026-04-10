"""
ACS37800 AC Power Monitor Driver
=================================
Python driver for the Allegro ACS37800 configured for AC mains measurement
(120 VAC / 240 VAC / 480 VAC single-phase).

Based on the SparkFun ACS37800 Arduino Library translated to Python, then
extended with the AC-specific register settings described in the Allegro
ACS37800 datasheet (Rev. 4, "Configuring the Device for AC Applications").

Key differences from the DC-oriented SparkFun driver
-----------------------------------------------------
  bypass_n_en  = 0   Dynamic N: chip counts samples between voltage zero
                     crossings rather than using a fixed window.
  rms_avg_1    = 8   First-stage fast averager (datasheet AC recommendation).
  rms_avg_2    = 1   Second-stage averager window (≈ one mains cycle per
                     output update at 60 Hz; increase for slower/smoother output).
  halfcycle_en = 1   DIO_0 pulses on every voltage zero crossing (both edges).
  zerocrosschansel=0 Zero-crossing engine locked to the voltage channel.

Hardware dependency
-------------------
  pip install smbus2

Typical usage
-------------
  import smbus2
  from acs37800_ac import ACS37800AC, ACVoltageRange

  bus    = smbus2.SMBus(1)
  meter  = ACS37800AC(voltage_range=ACVoltageRange.V120)
  ok     = meter.begin(bus=bus)

  if ok:
      err, v_rms, i_rms = meter.read_rms()
      err, p_active, p_reactive = meter.read_power_active_reactive()
      err, p_apparent, pf, leading, consumed = meter.read_power_factor()
      err, flags = meter.read_error_flags()
"""

import time
import logging
from dataclasses import dataclass
from enum import IntEnum
from typing import Optional, Tuple

try:
    import smbus2
    SMBUS_AVAILABLE = True
except ImportError:
    SMBUS_AVAILABLE = False


# ══════════════════════════════════════════════════════════════════════════════
# Enums and constants
# ══════════════════════════════════════════════════════════════════════════════

class ACS37800ERR(IntEnum):
    SUCCESS                               = 0
    ERR_I2C_ERROR                         = 1
    ERR_REGISTER_READ_MODIFY_WRITE_FAILURE = 2


class ACVoltageRange(IntEnum):
    """
    Common AC mains voltage ranges.
    Used to select a matching resistor-divider ratio for the voltage input.
    These correspond to the three ranges on the Pololu / SparkFun carrier boards.
    """
    V120  = 120   # North American standard (120 VRMS)
    V240  = 240   # European / international (240 VRMS)
    V480  = 480   # Industrial three-phase line-to-neutral (480 VRMS)


class REG(IntEnum):
    """ACS37800 register addresses."""
    EEPROM_0B   = 0x0B
    EEPROM_0C   = 0x0C
    EEPROM_0D   = 0x0D
    EEPROM_0E   = 0x0E
    EEPROM_0F   = 0x0F
    SHADOW_1B   = 0x1B
    SHADOW_1C   = 0x1C
    SHADOW_1D   = 0x1D
    SHADOW_1E   = 0x1E
    SHADOW_1F   = 0x1F
    VOLATILE_20 = 0x20
    VOLATILE_21 = 0x21
    VOLATILE_22 = 0x22
    VOLATILE_25 = 0x25
    VOLATILE_26 = 0x26
    VOLATILE_27 = 0x27
    VOLATILE_28 = 0x28
    VOLATILE_29 = 0x29
    VOLATILE_2A = 0x2A
    VOLATILE_2C = 0x2C
    VOLATILE_2D = 0x2D
    VOLATILE_2F = 0x2F
    VOLATILE_30 = 0x30


# Unlock code for writing to protected registers
CUSTOMER_ACCESS_CODE = 0x4F70656E

# Default I2C address (DIO_0 and DIO_1 tied to GND)
DEFAULT_I2C_ADDRESS  = 0x60

# Default current sensing range (30 A part used on SparkFun Qwiic Power Meter)
DEFAULT_CURRENT_RANGE = 30.0

# Coarse-gain lookup table (crs_sns bits [2:0] → multiplier)
# { 1.0, 2.0, 3.0, 3.5, 4.0, 4.5, 5.5, 8.0 }
CRS_SNS_GAINS = [1.0, 2.0, 3.0, 3.5, 4.0, 4.5, 5.5, 8.0]

EEPROM_ECC_NO_ERROR = 0

# ── Datasheet-recommended AC averaging values ─────────────────────────────────
# rms_avg_1 : first-stage fast averager  (7-bit,  0–127)
# rms_avg_2 : second-stage slow averager (10-bit, 0–1023)
# At 60 Hz, rms_avg_2=1 gives one full cycle per output update.
# Increase rms_avg_2 for smoother/slower output (e.g. 60 = ~1 second).
AC_RMS_AVG_1_DEFAULT = 8
AC_RMS_AVG_2_DEFAULT = 1

# ── Resistor divider presets for common AC voltage ranges ─────────────────────
# Each entry is (R_ISO_total_ohms, R_SENSE_ohms).
# These match the SparkFun / Pololu carrier board jumper options.
# RISO is the sum of all isolation resistors in the voltage divider path.
# For a two-resistor network: RISO = RISO1 + RISO2.
# VIN = VLINE * RSENSE / (RISO + RSENSE)   must fit within ±250 mV at the IC.
_RESISTOR_PRESETS = {
    ACVoltageRange.V120: (1_000_000.0, 8200.0),   # 1 MΩ ISO + 8.2 kΩ sense
    ACVoltageRange.V240: (2_000_000.0, 8200.0),   # 2 MΩ ISO + 8.2 kΩ sense
    ACVoltageRange.V480: (4_000_000.0, 8200.0),   # 4 MΩ ISO + 8.2 kΩ sense
}


# ══════════════════════════════════════════════════════════════════════════════
# Bit-manipulation helpers
# ══════════════════════════════════════════════════════════════════════════════

def _get(raw: int, lsb: int, width: int) -> int:
    """Extract 'width' bits starting at 'lsb'."""
    return (raw >> lsb) & ((1 << width) - 1)

def _set(raw: int, val: int, lsb: int, width: int) -> int:
    """Insert 'val' (masked to 'width' bits) into 'raw' at bit 'lsb'."""
    mask = ((1 << width) - 1) << lsb
    return (raw & ~mask) | ((val & ((1 << width) - 1)) << lsb)

def _s16(u: int) -> int:
    """Reinterpret 16-bit unsigned as signed int16."""
    u &= 0xFFFF
    return u if u < 0x8000 else u - 0x10000

def _s11(u: int) -> int:
    """Reinterpret 11-bit value as signed (two's complement)."""
    u &= 0x7FF
    return u if u < 0x400 else u - 0x800


# ══════════════════════════════════════════════════════════════════════════════
# Register field accessors
# Bit positions taken directly from ACS37800 datasheet register map.
# ══════════════════════════════════════════════════════════════════════════════

# ── Reg 0x0B / 0x1B ──────────────────────────────────────────────────────────
# [8:0]   qvo_fine    9 bits
# [18:9]  sns_fine   10 bits
# [21:19] crs_sns     3 bits  ← coarse gain index
# [22]    iavgselen   1 bit
# [23]    pavgselen   1 bit
# [31:26] ECC         6 bits
def r0B_crs_sns(raw):          return _get(raw, 19, 3)
def r0B_ECC(raw):              return _get(raw, 26, 6)

# ── Reg 0x0C / 0x1C ──────────────────────────────────────────────────────────
# [6:0]   rms_avg_1          7 bits  ← fast averager stage 1
# [16:7]  rms_avg_2         10 bits  ← slow averager stage 2
# [24:17] vchan_offset_code  8 bits
# [31:26] ECC                6 bits
def r0C_rms_avg_1(raw):        return _get(raw, 0,  7)
def r0C_rms_avg_2(raw):        return _get(raw, 7,  10)
def r0C_set_rms_avg_1(raw, v): return _set(raw, v,  0,  7)
def r0C_set_rms_avg_2(raw, v): return _set(raw, v,  7,  10)

# ── Reg 0x0D / 0x1D ──────────────────────────────────────────────────────────
# [7]     ichan_del_en  1 bit   ← enable current channel phase delay
# [11:9]  chan_del_sel  3 bits  ← delay amount selector
# [20:13] fault         8 bits
# [23:21] fltdly        3 bits
# [31:26] ECC           6 bits
def r0D_ichan_del_en(raw):           return _get(raw, 7, 1)
def r0D_chan_del_sel(raw):           return _get(raw, 9, 3)
def r0D_set_ichan_del_en(raw, v):    return _set(raw, v, 7, 1)
def r0D_set_chan_del_sel(raw, v):    return _set(raw, v, 9, 3)

# ── Reg 0x0E / 0x1E ──────────────────────────────────────────────────────────
# [5:0]   vevent_cycs      6 bits
# [13:8]  overvreg         6 bits
# [19:14] undervreg        6 bits
# [20]    delaycnt_sel     1 bit
# [21]    halfcycle_en     1 bit  ← pulse on every zero crossing (both edges)
# [22]    squarewave_en    1 bit
# [23]    zerocrosschansel 1 bit  ← 0=voltage channel, 1=current channel
# [24]    zerocrossedgesel 1 bit
# [31:26] ECC              6 bits
def r0E_halfcycle_en(raw):           return _get(raw, 21, 1)
def r0E_set_halfcycle_en(raw, v):    return _set(raw, v, 21, 1)
def r0E_squarewave_en(raw):          return _get(raw, 22, 1)
def r0E_zerocrosschansel(raw):       return _get(raw, 23, 1)
def r0E_set_zerocrosschansel(raw,v): return _set(raw, v, 23, 1)
def r0E_zerocrossedgesel(raw):       return _get(raw, 24, 1)
def r0E_overvreg(raw):               return _get(raw, 8,  6)
def r0E_set_overvreg(raw, v):        return _set(raw, v,  8,  6)
def r0E_undervreg(raw):              return _get(raw, 14, 6)
def r0E_set_undervreg(raw, v):       return _set(raw, v,  14, 6)
def r0E_vevent_cycs(raw):            return _get(raw, 0,  6)
def r0E_ECC(raw):                    return _get(raw, 26, 6)

# ── Reg 0x0F / 0x1F ──────────────────────────────────────────────────────────
# [1:0]   reserved1
# [8:2]   i2c_slv_addr     7 bits
# [9]     i2c_dis_slv_addr 1 bit
# [11:10] dio_0_sel        2 bits
# [13:12] dio_1_sel        2 bits
# [23:14] n               10 bits  ← fixed sample count (DC mode)
# [24]    bypass_n_en      1 bit   ← 0=AC dynamic, 1=DC fixed
# [31:26] ECC              6 bits
def r0F_i2c_slv_addr(raw):            return _get(raw, 2,  7)
def r0F_set_i2c_slv_addr(raw, v):     return _set(raw, v,  2,  7)
def r0F_i2c_dis_slv_addr(raw):        return _get(raw, 9,  1)
def r0F_set_i2c_dis_slv_addr(raw, v): return _set(raw, v,  9,  1)
def r0F_n(raw):                        return _get(raw, 14, 10)
def r0F_set_n(raw, v):                 return _set(raw, v,  14, 10)
def r0F_bypass_n_en(raw):              return _get(raw, 24, 1)
def r0F_set_bypass_n_en(raw, v):       return _set(raw, v,  24, 1)
def r0F_ECC(raw):                      return _get(raw, 26, 6)

# ── Volatile measurement registers ────────────────────────────────────────────
# Reg 0x20 : vrms [15:0], irms [31:16]
def r20_vrms(raw):  return _get(raw, 0,  16)
def r20_irms(raw):  return _get(raw, 16, 16)

# Reg 0x21 : pactive [15:0], pimag [31:16]
def r21_pactive(raw): return _get(raw, 0,  16)
def r21_pimag(raw):   return _get(raw, 16, 16)

# Reg 0x22 : papparent [15:0], pfactor [26:16], posangle [27], pospf [28]
def r22_papparent(raw): return _get(raw, 0,  16)
def r22_pfactor(raw):   return _get(raw, 16, 11)
def r22_posangle(raw):  return _get(raw, 27, 1)
def r22_pospf(raw):     return _get(raw, 28, 1)

# Reg 0x25 : numptsout [9:0]
def r25_numptsout(raw): return _get(raw, 0, 10)

# Reg 0x26 : vrmsavgonesec [15:0], irmsavgonesec [31:16]
def r26_vrmsavgonesec(raw): return _get(raw, 0,  16)
def r26_irmsavgonesec(raw): return _get(raw, 16, 16)

# Reg 0x27 : vrmsavgonemin [15:0], irmsavgonemin [31:16]
def r27_vrmsavgonemin(raw): return _get(raw, 0,  16)
def r27_irmsavgonemin(raw): return _get(raw, 16, 16)

# Reg 0x28 : pactavgonesec [15:0]
def r28_pactavgonesec(raw): return _get(raw, 0, 16)

# Reg 0x29 : pactavgonemin [15:0]
def r29_pactavgonemin(raw): return _get(raw, 0, 16)

# Reg 0x2A : vcodes [15:0], icodes [31:16]
def r2A_vcodes(raw): return _get(raw, 0,  16)
def r2A_icodes(raw): return _get(raw, 16, 16)

# Reg 0x2C : pinstant [15:0]
def r2C_pinstant(raw): return _get(raw, 0, 16)

# Reg 0x2D : error / status flags
def r2D_vzerocrossout(raw): return bool(_get(raw, 0, 1))
def r2D_faultout(raw):      return bool(_get(raw, 1, 1))
def r2D_faultlatched(raw):  return bool(_get(raw, 2, 1))
def r2D_overvoltage(raw):   return bool(_get(raw, 3, 1))
def r2D_undervoltage(raw):  return bool(_get(raw, 4, 1))


# ══════════════════════════════════════════════════════════════════════════════
# Data containers
# ══════════════════════════════════════════════════════════════════════════════

@dataclass
class ErrorFlags:
    """Parsed contents of volatile register 0x2D."""
    raw: int = 0

    @property
    def vzerocrossout(self) -> bool: return r2D_vzerocrossout(self.raw)
    @property
    def faultout(self)      -> bool: return r2D_faultout(self.raw)
    @property
    def faultlatched(self)  -> bool: return r2D_faultlatched(self.raw)
    @property
    def overvoltage(self)   -> bool: return r2D_overvoltage(self.raw)
    @property
    def undervoltage(self)  -> bool: return r2D_undervoltage(self.raw)

    def __repr__(self):
        return (
            f"ErrorFlags(vzero={self.vzerocrossout}, fault={self.faultout}, "
            f"faultlatched={self.faultlatched}, OV={self.overvoltage}, "
            f"UV={self.undervoltage})"
        )


@dataclass
class ACMeasurement:
    """
    Snapshot of all AC power measurements from a single read cycle.
    All values are corrected for the resistor divider network.
    """
    v_rms:       float = 0.0   # VRMS  (Volts)
    i_rms:       float = 0.0   # IRMS  (Amps)
    p_active:    float = 0.0   # Active power    (Watts)
    p_reactive:  float = 0.0   # Reactive power  (VAR)
    p_apparent:  float = 0.0   # Apparent power  (VA)
    power_factor: float = 0.0  # Power factor    (–1 … +1)
    leading:     bool  = False  # True = leading phase (capacitive load)
    consumed:    bool  = True   # True = power consumed (not generated)
    frequency_hz: Optional[float] = None  # Estimated mains frequency (Hz)

    def __repr__(self):
        return (
            f"ACMeasurement("
            f"V={self.v_rms:.3f}Vrms, "
            f"I={self.i_rms:.3f}Arms, "
            f"P={self.p_active:.3f}W, "
            f"Q={self.p_reactive:.3f}VAR, "
            f"S={self.p_apparent:.3f}VA, "
            f"PF={self.power_factor:.3f}, "
            f"{'leading' if self.leading else 'lagging'}, "
            f"{'consumed' if self.consumed else 'generated'}"
            f")"
        )


# ══════════════════════════════════════════════════════════════════════════════
# Main AC driver class
# ══════════════════════════════════════════════════════════════════════════════

class ACS37800AC:
    """
    ACS37800 driver configured for AC mains power measurement.

    Compared to the SparkFun DC-oriented library, this driver:
      • Sets bypass_n_en = 0  (dynamic N from voltage zero crossings — AC mode)
      • Configures rms_avg_1 and rms_avg_2  (missing entirely from SparkFun lib)
      • Enables halfcycle_en  (DIO pulses on both zero crossing edges)
      • Locks zerocrosschansel = 0  (voltage channel drives N calculation)
      • Provides voltage-range presets for 120 / 240 / 480 VAC
      • Adds read_all() for a single-call full AC measurement snapshot
      • Adds read_rms_averaged() for the one-second and one-minute averages
      • Adds configure_overvoltage_threshold() and configure_undervoltage_threshold()
      • Exposes current-channel phase delay for power-factor correction

    Parameters
    ----------
    voltage_range : ACVoltageRange
        Selects the resistor divider preset matching your hardware (120 / 240 / 480 VAC).
        Override with set_resistors() if you use custom resistor values.
    current_range : float
        30.0 for the 030B3 part, 90.0 for the 090B3 part.
    rms_avg_1 : int
        First-stage fast averager (0–127). Datasheet AC recommendation: 8.
    rms_avg_2 : int
        Second-stage slow averager (0–1023). 1 = one mains cycle per update.
        Set to 60 for ~1-second averaging at 60 Hz.
    """

    def __init__(self,
                 voltage_range: ACVoltageRange = ACVoltageRange.V120,
                 current_range: float = DEFAULT_CURRENT_RANGE,
                 rms_avg_1: int = AC_RMS_AVG_1_DEFAULT,
                 rms_avg_2: int = AC_RMS_AVG_2_DEFAULT):

        self._address:               int   = DEFAULT_I2C_ADDRESS
        self._bus                          = None
        self._debug:                 bool  = False
        self._current_sensing_range: float = current_range
        self._current_coarse_gain:   float = 1.0
        self._rms_avg_1:             int   = rms_avg_1
        self._rms_avg_2:             int   = rms_avg_2
        self._voltage_range                = voltage_range

        # Set resistors from preset
        iso, sense = _RESISTOR_PRESETS[voltage_range]
        self._divider_resistance:  float = iso
        self._sense_resistance:    float = sense

        self._logger = logging.getLogger("ACS37800AC")

    # ── Public API: initialisation ────────────────────────────────────────────

    def begin(self,
              address: int = DEFAULT_I2C_ADDRESS,
              bus=None,
              write_eeprom: bool = False) -> bool:
        """
        Open I2C, read the coarse gain, then apply all AC register settings.

        Args:
            address:      7-bit I2C address (default 0x60).
            bus:          Open smbus2.SMBus instance, e.g. smbus2.SMBus(1).
            write_eeprom: If True, persist AC settings to EEPROM so they
                          survive a power cycle. Use with caution — EEPROM
                          write cycles are limited.

        Returns:
            True on success.
        """
        self._address = address
        self._bus     = bus

        # Read coarse gain so measurement conversions are correct
        err, gain = self._get_current_coarse_gain()
        if err != ACS37800ERR.SUCCESS:
            self._dbg(f"begin: failed to read coarse gain ({err.name})")
            return False
        self._current_coarse_gain = gain
        self._dbg(f"begin: coarse gain = {gain:.1f}×")

        # Apply AC-specific EEPROM/shadow settings
        err = self._apply_ac_settings(write_eeprom)
        if err != ACS37800ERR.SUCCESS:
            self._dbg(f"begin: _apply_ac_settings failed ({err.name})")
            return False

        self._dbg(
            f"begin: AC mode configured — "
            f"range={self._voltage_range.value}VAC  "
            f"rms_avg_1={self._rms_avg_1}  rms_avg_2={self._rms_avg_2}"
        )
        return True

    def enable_debugging(self, level: int = logging.DEBUG):
        """Route debug messages to Python's logging module."""
        self._debug = True
        logging.basicConfig(level=level, format="%(name)s %(levelname)s: %(message)s")

    # ── Public API: hardware configuration ───────────────────────────────────

    def set_resistors(self, iso_ohms: float, sense_ohms: float):
        """
        Override the voltage divider resistors with custom values.

        Args:
            iso_ohms:   Total isolation resistance (RISO1 + RISO2 + …) in Ohms.
            sense_ohms: Sense resistor (RSENSE) in Ohms.
        """
        self._divider_resistance = iso_ohms
        self._sense_resistance   = sense_ohms

    def set_current_range(self, amps: float):
        """
        Set the current sensing range.
          30.0 → ACS37800KMACTR-030B3-I2C (SparkFun Qwiic Power Meter)
          90.0 → ACS37800KMACTR-090B3-I2C
        """
        self._current_sensing_range = amps

    def set_averaging(self, rms_avg_1: int, rms_avg_2: int,
                      write_eeprom: bool = False) -> ACS37800ERR:
        """
        Adjust the two RMS averaging stages at runtime.

        rms_avg_1 (0–127):  Fast first-stage averager.
                            Datasheet AC recommendation: 8.
        rms_avg_2 (0–1023): Slow second-stage averager.
                            1  → one mains cycle per output (fastest, noisiest).
                            60 → ~1 second averaging at 60 Hz (smoother).
                            120 → ~2 seconds, etc.

        Returns:
            ACS37800ERR
        """
        self._rms_avg_1 = rms_avg_1
        self._rms_avg_2 = rms_avg_2
        return self._write_averaging(rms_avg_1, rms_avg_2, write_eeprom)

    def configure_overvoltage_threshold(self,
                                         threshold_lsb: int,
                                         write_eeprom: bool = False) -> ACS37800ERR:
        """
        Set the RMS overvoltage detection threshold (register 0x0E / 0x1E).
        The threshold is a 6-bit value (0–63) that spans the full vrms range.
        The chip asserts the overvoltage flag when VRMS exceeds this level.

        Convert from target VRMS to LSB:
            threshold_lsb = int(target_vrms / max_vrms * 63)

        Returns:
            ACS37800ERR
        """
        return self._write_reg0E_field(
            setter=r0E_set_overvreg,
            value=threshold_lsb & 0x3F,
            write_eeprom=write_eeprom,
        )

    def configure_undervoltage_threshold(self,
                                          threshold_lsb: int,
                                          write_eeprom: bool = False) -> ACS37800ERR:
        """
        Set the RMS undervoltage detection threshold (register 0x0E / 0x1E).
        The threshold is a 6-bit value (0–63) spanning the full vrms range.
        The chip asserts the undervoltage flag when VRMS drops below this level.

        Returns:
            ACS37800ERR
        """
        return self._write_reg0E_field(
            setter=r0E_set_undervreg,
            value=threshold_lsb & 0x3F,
            write_eeprom=write_eeprom,
        )

    def configure_current_phase_delay(self,
                                       enable: bool,
                                       delay_sel: int = 0,
                                       write_eeprom: bool = False) -> ACS37800ERR:
        """
        Enable/configure a phase delay on the current channel (reg 0x0D / 0x1D).

        Used in AC mode to compensate for phase shift introduced by external
        components (e.g., the resistor divider on the voltage input).
        Without compensation, power factor accuracy may be slightly degraded.

        Args:
            enable:    True to enable the current channel delay.
            delay_sel: 0–7 delay amount selector (see datasheet chan_del_sel table).
            write_eeprom: Persist to EEPROM if True.

        Returns:
            ACS37800ERR
        """
        err = self._unlock()
        if err != ACS37800ERR.SUCCESS:
            return err

        err, raw = self.read_register(REG.SHADOW_1D)
        if err != ACS37800ERR.SUCCESS:
            self._lock()
            return err

        raw = r0D_set_ichan_del_en(raw, 1 if enable else 0)
        raw = r0D_set_chan_del_sel(raw, delay_sel & 0x7)
        err = self.write_register(REG.SHADOW_1D, raw)

        if write_eeprom and err == ACS37800ERR.SUCCESS:
            err2, raw_e = self.read_register(REG.EEPROM_0D)
            if err2 == ACS37800ERR.SUCCESS:
                raw_e = r0D_set_ichan_del_en(raw_e, 1 if enable else 0)
                raw_e = r0D_set_chan_del_sel(raw_e, delay_sel & 0x7)
                self.write_register(REG.EEPROM_0D, raw_e)

        self._lock()
        return err

    # ── Public API: measurements ──────────────────────────────────────────────

    def read_all(self) -> Tuple[ACS37800ERR, ACMeasurement]:
        """
        Read all AC power measurements in one call and return an ACMeasurement.

        Reads registers 0x20, 0x21, 0x22 and 0x25 sequentially.
        0x25 (numptsout) is used to estimate the mains frequency.

        Returns:
            (ACS37800ERR, ACMeasurement)
        """
        result = ACMeasurement()

        # ── VRMS / IRMS (reg 0x20) ───────────────────────────────────────────
        err, raw = self.read_register(REG.VOLATILE_20)
        if err != ACS37800ERR.SUCCESS:
            return err, result

        rmult = self._resistor_multiplier()

        v = float(r20_vrms(raw))
        v /= 55000.0          # Fraction of ADC full scale (unsigned 16-bit)
        v *= 250.0            # mV  (±250 mV differential input range)
        v /= 1000.0           # V
        v *= rmult            # Correct for voltage divider
        result.v_rms = v

        i = float(_s16(r20_irms(raw)))
        i /= 55000.0
        i *= self._current_sensing_range
        result.i_rms = i

        # ── Active / Reactive power (reg 0x21) ───────────────────────────────
        err, raw = self.read_register(REG.VOLATILE_21)
        if err != ACS37800ERR.SUCCESS:
            return err, result

        lsb_per_mw   = 3.08 * (30.0 / self._current_sensing_range)
        lsb_per_mvar = 6.15 * (30.0 / self._current_sensing_range)

        pa = float(_s16(r21_pactive(raw)))
        pa /= lsb_per_mw
        pa *= rmult
        pa /= 1000.0
        result.p_active = pa

        pr = float(r21_pimag(raw))
        pr /= lsb_per_mvar
        pr *= rmult
        pr /= 1000.0
        result.p_reactive = pr

        # ── Apparent power / Power factor (reg 0x22) ─────────────────────────
        err, raw = self.read_register(REG.VOLATILE_22)
        if err != ACS37800ERR.SUCCESS:
            return err, result

        lsb_per_mva = 6.15 * (30.0 / self._current_sensing_range)

        papp = float(r22_papparent(raw))
        papp /= lsb_per_mva
        papp *= rmult
        papp /= 1000.0
        result.p_apparent = papp

        result.power_factor = float(_s11(r22_pfactor(raw))) / 1024.0
        result.leading  = bool(r22_posangle(raw))
        result.consumed = bool(r22_pospf(raw))

        # ── Frequency estimate from numptsout (reg 0x25) ─────────────────────
        # numptsout = number of samples in the last full RMS window.
        # At 32 kHz sample rate: f ≈ 32000 / numptsout
        err, raw = self.read_register(REG.VOLATILE_25)
        if err == ACS37800ERR.SUCCESS:
            npts = r25_numptsout(raw)
            if npts > 0:
                result.frequency_hz = round(32000.0 / npts, 1)

        self._dbg(f"read_all: {result}")
        return ACS37800ERR.SUCCESS, result

    def read_rms(self) -> Tuple[ACS37800ERR, float, float]:
        """
        Read RMS voltage and current (register 0x20).

        Returns:
            (ACS37800ERR, v_rms_volts, i_rms_amps)
        """
        err, raw = self.read_register(REG.VOLATILE_20)
        if err != ACS37800ERR.SUCCESS:
            return err, 0.0, 0.0

        rmult = self._resistor_multiplier()

        v = float(r20_vrms(raw))
        v /= 55000.0
        v *= 250.0
        v /= 1000.0
        v *= rmult

        i = float(_s16(r20_irms(raw)))
        i /= 55000.0
        i *= self._current_sensing_range

        self._dbg(f"read_rms: {v:.4f} V  {i:.4f} A")
        return ACS37800ERR.SUCCESS, v, i

    def read_power_active_reactive(self) -> Tuple[ACS37800ERR, float, float]:
        """
        Read active and reactive power (register 0x21).

        Returns:
            (ACS37800ERR, p_active_watts, p_reactive_var)
        """
        err, raw = self.read_register(REG.VOLATILE_21)
        if err != ACS37800ERR.SUCCESS:
            return err, 0.0, 0.0

        rmult        = self._resistor_multiplier()
        lsb_per_mw   = 3.08 * (30.0 / self._current_sensing_range)
        lsb_per_mvar = 6.15 * (30.0 / self._current_sensing_range)

        pa = float(_s16(r21_pactive(raw))) / lsb_per_mw * rmult / 1000.0
        pr = float(r21_pimag(raw))         / lsb_per_mvar * rmult / 1000.0

        self._dbg(f"read_power_active_reactive: active={pa:.4f} W  reactive={pr:.4f} VAR")
        return ACS37800ERR.SUCCESS, pa, pr

    def read_power_factor(self) -> Tuple[ACS37800ERR, float, float, bool, bool]:
        """
        Read apparent power and power factor (register 0x22).

        Returns:
            (ACS37800ERR, p_apparent_va, power_factor, leading, consumed)

            p_apparent_va : Apparent power in VA
            power_factor  : –1.0 … ~+1.0
            leading       : True = phase angle positive (capacitive / leading load)
            consumed      : True = power consumed (not generated back to grid)
        """
        err, raw = self.read_register(REG.VOLATILE_22)
        if err != ACS37800ERR.SUCCESS:
            return err, 0.0, 0.0, False, False

        rmult       = self._resistor_multiplier()
        lsb_per_mva = 6.15 * (30.0 / self._current_sensing_range)

        papp = float(r22_papparent(raw)) / lsb_per_mva * rmult / 1000.0
        pf   = float(_s11(r22_pfactor(raw))) / 1024.0
        leading  = bool(r22_posangle(raw))
        consumed = bool(r22_pospf(raw))

        self._dbg(
            f"read_power_factor: apparent={papp:.4f} VA  PF={pf:.4f}  "
            f"leading={leading}  consumed={consumed}"
        )
        return ACS37800ERR.SUCCESS, papp, pf, leading, consumed

    def read_instantaneous(self) -> Tuple[ACS37800ERR, float, float, float]:
        """
        Read instantaneous voltage, current and power (registers 0x2A / 0x2C).
        Useful for waveform capture at the 32 kHz ADC rate.

        Returns:
            (ACS37800ERR, v_inst_volts, i_inst_amps, p_inst_watts)
        """
        err, raw_2a = self.read_register(REG.VOLATILE_2A)
        if err != ACS37800ERR.SUCCESS:
            return err, 0.0, 0.0, 0.0

        rmult      = self._resistor_multiplier()
        lsb_per_mw = 3.08 * (30.0 / self._current_sensing_range)

        v = float(_s16(r2A_vcodes(raw_2a))) / 27500.0 * 250.0 / 1000.0 * rmult
        i = float(_s16(r2A_icodes(raw_2a))) / 27500.0 * self._current_sensing_range

        err, raw_2c = self.read_register(REG.VOLATILE_2C)
        if err != ACS37800ERR.SUCCESS:
            return err, 0.0, 0.0, 0.0

        p = float(_s16(r2C_pinstant(raw_2c))) / lsb_per_mw * rmult / 1000.0

        self._dbg(f"read_instantaneous: V={v:.4f} V  I={i:.4f} A  P={p:.4f} W")
        return ACS37800ERR.SUCCESS, v, i, p

    def read_rms_averaged(self) -> Tuple[ACS37800ERR, float, float, float, float]:
        """
        Read one-second and one-minute RMS averages (registers 0x26 / 0x27).
        These are populated by the chip's internal averaging engine.

        Returns:
            (ACS37800ERR, v_1sec, i_1sec, v_1min, i_1min)  — all in V or A
        """
        rmult = self._resistor_multiplier()

        err, raw26 = self.read_register(REG.VOLATILE_26)
        if err != ACS37800ERR.SUCCESS:
            return err, 0.0, 0.0, 0.0, 0.0

        err, raw27 = self.read_register(REG.VOLATILE_27)
        if err != ACS37800ERR.SUCCESS:
            return err, 0.0, 0.0, 0.0, 0.0

        def _to_v(raw_field):
            v = float(raw_field) / 55000.0 * 250.0 / 1000.0 * rmult
            return v

        def _to_i(raw_field):
            i = float(_s16(raw_field)) / 55000.0 * self._current_sensing_range
            return i

        v1s = _to_v(r26_vrmsavgonesec(raw26))
        i1s = _to_i(r26_irmsavgonesec(raw26))
        v1m = _to_v(r27_vrmsavgonemin(raw27))
        i1m = _to_i(r27_irmsavgonemin(raw27))

        self._dbg(
            f"read_rms_averaged: 1s V={v1s:.4f} I={i1s:.4f} | "
            f"1min V={v1m:.4f} I={i1m:.4f}"
        )
        return ACS37800ERR.SUCCESS, v1s, i1s, v1m, i1m

    def read_power_averaged(self) -> Tuple[ACS37800ERR, float, float]:
        """
        Read one-second and one-minute active power averages (regs 0x28 / 0x29).

        Returns:
            (ACS37800ERR, p_active_1sec_watts, p_active_1min_watts)
        """
        rmult      = self._resistor_multiplier()
        lsb_per_mw = 3.08 * (30.0 / self._current_sensing_range)

        err, raw28 = self.read_register(REG.VOLATILE_28)
        if err != ACS37800ERR.SUCCESS:
            return err, 0.0, 0.0

        err, raw29 = self.read_register(REG.VOLATILE_29)
        if err != ACS37800ERR.SUCCESS:
            return err, 0.0, 0.0

        p1s = float(_s16(r28_pactavgonesec(raw28))) / lsb_per_mw * rmult / 1000.0
        p1m = float(_s16(r29_pactavgonemin(raw29))) / lsb_per_mw * rmult / 1000.0

        self._dbg(f"read_power_averaged: 1s={p1s:.4f} W  1min={p1m:.4f} W")
        return ACS37800ERR.SUCCESS, p1s, p1m

    def read_frequency(self) -> Tuple[ACS37800ERR, float]:
        """
        Estimate the mains frequency from numptsout (register 0x25).
        numptsout is the number of 32 kHz samples in the last RMS window.
        Frequency = 32000 / numptsout.

        Returns:
            (ACS37800ERR, frequency_hz)
        """
        err, raw = self.read_register(REG.VOLATILE_25)
        if err != ACS37800ERR.SUCCESS:
            return err, 0.0
        npts = r25_numptsout(raw)
        freq = round(32000.0 / npts, 2) if npts > 0 else 0.0
        self._dbg(f"read_frequency: numptsout={npts}  f={freq} Hz")
        return ACS37800ERR.SUCCESS, freq

    def read_error_flags(self) -> Tuple[ACS37800ERR, ErrorFlags]:
        """
        Read error/status flags (register 0x2D).

        Returns:
            (ACS37800ERR, ErrorFlags)
        """
        err, raw = self.read_register(REG.VOLATILE_2D)
        flags = ErrorFlags(raw=raw if err == ACS37800ERR.SUCCESS else 0)
        if err != ACS37800ERR.SUCCESS:
            self._dbg(f"read_error_flags: read 0x2D failed ({err.name})")
        return err, flags

    # ── Low-level I2C ─────────────────────────────────────────────────────────

    def read_register(self, reg_addr: int) -> Tuple[ACS37800ERR, int]:
        """Read a 32-bit register (4 bytes, little-endian)."""
        if self._bus is None:
            return ACS37800ERR.ERR_I2C_ERROR, 0
        try:
            data  = self._bus.read_i2c_block_data(self._address, reg_addr, 4)
            value = data[0] | (data[1] << 8) | (data[2] << 16) | (data[3] << 24)
            return ACS37800ERR.SUCCESS, value
        except Exception as exc:
            self._dbg(f"read_register 0x{reg_addr:02X}: {exc}")
            return ACS37800ERR.ERR_I2C_ERROR, 0

    def write_register(self, reg_addr: int, data: int) -> ACS37800ERR:
        """Write a 32-bit value to a register (little-endian)."""
        if self._bus is None:
            return ACS37800ERR.ERR_I2C_ERROR
        try:
            payload = [
                data         & 0xFF,
                (data >>  8) & 0xFF,
                (data >> 16) & 0xFF,
                (data >> 24) & 0xFF,
            ]
            self._bus.write_i2c_block_data(self._address, reg_addr, payload)
            return ACS37800ERR.SUCCESS
        except Exception as exc:
            self._dbg(f"write_register 0x{reg_addr:02X}: {exc}")
            return ACS37800ERR.ERR_I2C_ERROR

    # ── Internal: AC configuration sequence ──────────────────────────────────

    def _apply_ac_settings(self, write_eeprom: bool) -> ACS37800ERR:
        """
        Write all AC-specific register settings as recommended by the datasheet.

        Steps:
          1. bypass_n_en = 0  (dynamic N from zero crossings)
          2. rms_avg_1, rms_avg_2 in reg 0x0C
          3. halfcycle_en = 1, zerocrosschansel = 0 in reg 0x0E
        """
        err = self._unlock()
        if err != ACS37800ERR.SUCCESS:
            return err

        # ── Step 1: bypass_n_en = 0 (AC dynamic mode) ────────────────────────
        err, raw = self.read_register(REG.SHADOW_1F)
        if err != ACS37800ERR.SUCCESS:
            self._lock(); return err
        raw = r0F_set_bypass_n_en(raw, 0)   # ← the key AC setting
        err = self.write_register(REG.SHADOW_1F, raw)
        if err != ACS37800ERR.SUCCESS:
            self._lock(); return err
        if write_eeprom:
            err, raw_e = self.read_register(REG.EEPROM_0F)
            if err == ACS37800ERR.SUCCESS:
                raw_e = r0F_set_bypass_n_en(raw_e, 0)
                self.write_register(REG.EEPROM_0F, raw_e)
        self._dbg("_apply_ac_settings: bypass_n_en = 0 (dynamic N)")

        # ── Step 2: rms_avg_1 and rms_avg_2 ──────────────────────────────────
        err, raw = self.read_register(REG.SHADOW_1C)
        if err != ACS37800ERR.SUCCESS:
            self._lock(); return err
        raw = r0C_set_rms_avg_1(raw, self._rms_avg_1)
        raw = r0C_set_rms_avg_2(raw, self._rms_avg_2)
        err = self.write_register(REG.SHADOW_1C, raw)
        if err != ACS37800ERR.SUCCESS:
            self._lock(); return err
        if write_eeprom:
            err, raw_e = self.read_register(REG.EEPROM_0C)
            if err == ACS37800ERR.SUCCESS:
                raw_e = r0C_set_rms_avg_1(raw_e, self._rms_avg_1)
                raw_e = r0C_set_rms_avg_2(raw_e, self._rms_avg_2)
                self.write_register(REG.EEPROM_0C, raw_e)
        self._dbg(
            f"_apply_ac_settings: rms_avg_1={self._rms_avg_1}  "
            f"rms_avg_2={self._rms_avg_2}"
        )

        # ── Step 3: halfcycle_en = 1, zerocrosschansel = 0 ───────────────────
        err, raw = self.read_register(REG.SHADOW_1E)
        if err != ACS37800ERR.SUCCESS:
            self._lock(); return err
        raw = r0E_set_halfcycle_en(raw, 1)       # pulse on both zero crossings
        raw = r0E_set_zerocrosschansel(raw, 0)   # voltage channel drives N
        err = self.write_register(REG.SHADOW_1E, raw)
        if err != ACS37800ERR.SUCCESS:
            self._lock(); return err
        if write_eeprom:
            err, raw_e = self.read_register(REG.EEPROM_0E)
            if err == ACS37800ERR.SUCCESS:
                raw_e = r0E_set_halfcycle_en(raw_e, 1)
                raw_e = r0E_set_zerocrosschansel(raw_e, 0)
                self.write_register(REG.EEPROM_0E, raw_e)
        self._dbg("_apply_ac_settings: halfcycle_en=1  zerocrosschansel=0")

        self._lock()
        time.sleep(0.1)   # Allow shadow memory to settle
        return ACS37800ERR.SUCCESS

    # ── Internal: register helpers ────────────────────────────────────────────

    def _write_averaging(self, avg1: int, avg2: int,
                          write_eeprom: bool) -> ACS37800ERR:
        err = self._unlock()
        if err != ACS37800ERR.SUCCESS:
            return err

        err, raw = self.read_register(REG.SHADOW_1C)
        if err != ACS37800ERR.SUCCESS:
            self._lock(); return err
        raw = r0C_set_rms_avg_1(raw, avg1 & 0x7F)
        raw = r0C_set_rms_avg_2(raw, avg2 & 0x3FF)
        err = self.write_register(REG.SHADOW_1C, raw)

        if write_eeprom and err == ACS37800ERR.SUCCESS:
            err2, raw_e = self.read_register(REG.EEPROM_0C)
            if err2 == ACS37800ERR.SUCCESS:
                raw_e = r0C_set_rms_avg_1(raw_e, avg1 & 0x7F)
                raw_e = r0C_set_rms_avg_2(raw_e, avg2 & 0x3FF)
                self.write_register(REG.EEPROM_0C, raw_e)

        self._lock()
        time.sleep(0.1)
        return err

    def _write_reg0E_field(self, setter, value: int,
                            write_eeprom: bool) -> ACS37800ERR:
        """Generic read-modify-write helper for register 0x0E / 0x1E."""
        err = self._unlock()
        if err != ACS37800ERR.SUCCESS:
            return err

        err, raw = self.read_register(REG.SHADOW_1E)
        if err != ACS37800ERR.SUCCESS:
            self._lock(); return err
        raw = setter(raw, value)
        err = self.write_register(REG.SHADOW_1E, raw)

        if write_eeprom and err == ACS37800ERR.SUCCESS:
            err2, raw_e = self.read_register(REG.EEPROM_0E)
            if err2 == ACS37800ERR.SUCCESS:
                raw_e = setter(raw_e, value)
                self.write_register(REG.EEPROM_0E, raw_e)

        self._lock()
        time.sleep(0.1)
        return err

    def _get_current_coarse_gain(self) -> Tuple[ACS37800ERR, float]:
        err, raw = self.read_register(REG.SHADOW_1B)
        if err != ACS37800ERR.SUCCESS:
            return err, 1.0
        idx  = r0B_crs_sns(raw)
        gain = CRS_SNS_GAINS[idx] if idx < len(CRS_SNS_GAINS) else 1.0
        return ACS37800ERR.SUCCESS, gain

    def _resistor_multiplier(self) -> float:
        """(RISO + RSENSE) / RSENSE — corrects for the voltage divider."""
        return (self._divider_resistance + self._sense_resistance) / self._sense_resistance

    def _unlock(self) -> ACS37800ERR:
        return self.write_register(REG.VOLATILE_2F, CUSTOMER_ACCESS_CODE)

    def _lock(self) -> ACS37800ERR:
        return self.write_register(REG.VOLATILE_2F, 0)

    def _dbg(self, msg: str):
        if self._debug:
            self._logger.debug(msg)


# ══════════════════════════════════════════════════════════════════════════════
# Quick smoke-test  (python acs37800_ac.py)
# ══════════════════════════════════════════════════════════════════════════════

if __name__ == "__main__":
    import sys

    logging.basicConfig(level=logging.DEBUG, format="%(name)s %(levelname)s: %(message)s")

    if not SMBUS_AVAILABLE:
        print("smbus2 not installed.  Run:  pip install smbus2")
        sys.exit(1)

    bus = smbus2.SMBus(1)

    # ── Configure for 120 VAC North American mains ────────────────────────────
    meter = ACS37800AC(
        voltage_range = ACVoltageRange.V120,   # 120 VRMS
        current_range = 30.0,                  # 30 A part
        rms_avg_1     = 8,                     # datasheet AC recommendation
        rms_avg_2     = 60,                    # ~1 second smoothing at 60 Hz
    )
    meter.enable_debugging()

    ok = meter.begin(bus=bus)
    print(f"\nbegin() → {'OK' if ok else 'FAILED'}\n")

    if ok:
        # ── Full snapshot ─────────────────────────────────────────────────────
        err, m = meter.read_all()
        print(f"Snapshot  [{err.name}]")
        print(f"  {m}")

        # ── Individual reads ──────────────────────────────────────────────────
        err, v, i = meter.read_rms()
        print(f"\nRMS           V={v:.4f} Vrms   I={i:.4f} Arms   [{err.name}]")

        err, pa, pr = meter.read_power_active_reactive()
        print(f"Power         active={pa:.4f} W   reactive={pr:.4f} VAR   [{err.name}]")

        err, papp, pf, leading, consumed = meter.read_power_factor()
        print(f"Power Factor  apparent={papp:.4f} VA   PF={pf:.4f}   "
              f"{'leading' if leading else 'lagging'}   "
              f"{'consumed' if consumed else 'generated'}   [{err.name}]")

        err, f_hz = meter.read_frequency()
        print(f"Frequency     {f_hz:.2f} Hz   [{err.name}]")

        err, v1s, i1s, v1m, i1m = meter.read_rms_averaged()
        print(f"Averages      1s: V={v1s:.4f} V  I={i1s:.4f} A   "
              f"1min: V={v1m:.4f} V  I={i1m:.4f} A   [{err.name}]")

        err, p1s, p1m = meter.read_power_averaged()
        print(f"Pact Averages 1s={p1s:.4f} W   1min={p1m:.4f} W   [{err.name}]")

        err, flags = meter.read_error_flags()
        print(f"Flags         {flags}   [{err.name}]")
