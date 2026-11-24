//! ADS124S08 register map and field encodings.
//!
//! From the register map in TI's datasheet (SBAS660). Every encoder here is a
//! `const fn`, so a board can declare its whole ADC configuration as
//! compile-time constants built from named fields instead of hand-assembled
//! bytes.
//!
//! Only the fields the UV cure controller uses are modelled; anything else is written as
//! its reset default (zero) by the encoders.

/// Register addresses.
#[repr(u8)]
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub enum Register {
    Id = 0x00,
    Status = 0x01,
    InpMux = 0x02,
    Pga = 0x03,
    DataRate = 0x04,
    Ref = 0x05,
    IdacMag = 0x06,
    IdacMux = 0x07,
    Vbias = 0x08,
    Sys = 0x09,
}

/// SPI command opcodes.
pub(super) mod command {
    pub const RESET: u8 = 0x06;
    pub const RDATA: u8 = 0x12;
    /// OR'd with the register address; followed by a (count - 1) byte.
    pub const RREG: u8 = 0x20;
    /// OR'd with the register address; followed by a (count - 1) byte.
    pub const WREG: u8 = 0x40;
}

/// An analog input pin, as both mux registers encode it.
#[repr(u8)]
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub enum Ain {
    Ain0 = 0,
    Ain1 = 1,
    Ain2 = 2,
    Ain3 = 3,
    Ain4 = 4,
    Ain5 = 5,
    Ain6 = 6,
    Ain7 = 7,
    Ain8 = 8,
    Ain9 = 9,
    Ain10 = 10,
    Ain11 = 11,
    AinCom = 12,
}

/// `INPMUX` (0x02): `MUXP[7:4] | MUXN[3:0]`.
pub const fn inpmux(positive: Ain, negative: Ain) -> u8 {
    (positive as u8) << 4 | negative as u8
}

/// `IDACMUX` (0x07): `I2MUX[7:4] | I1MUX[3:0]`. `None` is the 0xF
/// "disconnected" code.
pub const fn idacmux(idac1: Option<Ain>, idac2: Option<Ain>) -> u8 {
    const DISCONNECTED: u8 = 0xF;

    let i1 = match idac1 {
        Some(pin) => pin as u8,
        None => DISCONNECTED,
    };
    let i2 = match idac2 {
        Some(pin) => pin as u8,
        None => DISCONNECTED,
    };

    i2 << 4 | i1
}

/// PGA gain.
#[repr(u8)]
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub enum Gain {
    X1 = 0,
    X2 = 1,
    X4 = 2,
    X8 = 3,
    X16 = 4,
    X32 = 5,
    X64 = 6,
    X128 = 7,
}

impl Gain {
    /// The multiplication factor, for turning codes back into volts or ohms.
    pub const fn factor(self) -> u8 {
        1 << self as u8
    }
}

/// `PGA` (0x03): `DELAY[7:5] | PGA_EN[4:3] | GAIN[2:0]`, with the PGA enabled
/// (`PGA_EN = 01`) and the default conversion delay.
pub const fn pga(gain: Gain) -> u8 {
    0b01 << 3 | gain as u8
}

/// Output data rate.
#[repr(u8)]
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub enum DataRate {
    Sps2_5 = 0,
    Sps5 = 1,
    Sps10 = 2,
    Sps16_6 = 3,
    Sps20 = 4,
    Sps50 = 5,
    Sps60 = 6,
    Sps100 = 7,
    Sps200 = 8,
    Sps400 = 9,
    Sps800 = 10,
    Sps1000 = 11,
    Sps2000 = 12,
    Sps4000 = 13,
}

#[repr(u8)]
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub enum ConversionMode {
    Continuous = 0,
    SingleShot = 1,
}

#[repr(u8)]
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub enum Filter {
    Sinc3 = 0,
    LowLatency = 1,
}

/// `DATARATE` (0x04): `G_CHOP[7] | CLK[6] | MODE[5] | FILTER[4] | DR[3:0]`,
/// with global chop off and the internal oscillator.
pub const fn data_rate(rate: DataRate, mode: ConversionMode, filter: Filter) -> u8 {
    (mode as u8) << 5 | (filter as u8) << 4 | rate as u8
}

/// Which pair the conversion is referenced to (`REFSEL`).
#[repr(u8)]
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub enum ReferenceInput {
    Refp0Refn0 = 0b00,
    Refp1Refn1 = 0b01,
    Internal = 0b10,
}

/// Internal 2.5 V reference (`REFCON`).
///
/// Note the internal reference also biases the IDACs: with it off they source
/// no current, even when the conversion itself uses an external reference.
#[repr(u8)]
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub enum InternalReference {
    Off = 0b00,
    /// On, but powers down with the device.
    OnExceptPowerDown = 0b01,
    AlwaysOn = 0b10,
}

/// Reference monitor (`FL_REF_EN`). Only the setting in use so far is
/// modelled.
#[repr(u8)]
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub enum ReferenceMonitor {
    Off = 0b00,
    /// Raise `FL_REF_L0` when the reference falls below 0.3 V.
    Below0_3V = 0b01,
}

#[derive(Clone, Copy, PartialEq, Eq, Debug)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub enum Buffer {
    Enabled,
    Bypassed,
}

/// `REF` (0x05):
/// `FL_REF_EN[7:6] | nREFP_BUF[5] | nREFN_BUF[4] | REFSEL[3:2] | REFCON[1:0]`.
///
/// The buffer bits are *active low* ("n" = bypass when set), which is why
/// they are taken as [`Buffer`] rather than a bool that would read backwards.
pub const fn reference(
    monitor: ReferenceMonitor,
    positive_buffer: Buffer,
    negative_buffer: Buffer,
    input: ReferenceInput,
    internal: InternalReference,
) -> u8 {
    let bypass_p = matches!(positive_buffer, Buffer::Bypassed) as u8;
    let bypass_n = matches!(negative_buffer, Buffer::Bypassed) as u8;

    (monitor as u8) << 6 | bypass_p << 5 | bypass_n << 4 | (input as u8) << 2 | internal as u8
}

/// Excitation current per IDAC.
#[repr(u8)]
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub enum IdacMagnitude {
    Off = 0,
    Ua10 = 1,
    Ua50 = 2,
    Ua100 = 3,
    Ua250 = 4,
    Ua500 = 5,
    Ua750 = 6,
    Ua1000 = 7,
    Ua1500 = 8,
    Ua2000 = 9,
}

/// `IDACMAG` (0x06): `FL_RAIL_EN[7] | PSW[6] | IMAG[3:0]`, with the rail
/// monitor and low-side switch off.
pub const fn idac_magnitude(magnitude: IdacMagnitude) -> u8 {
    magnitude as u8
}

/// `STATUS` (0x01).
///
/// | 7 | 6 | 5 | 4 | 3 | 2 | 1 | 0 |
/// |---|---|---|---|---|---|---|---|
/// | FL_POR | nRDY | FL_P_RAILP | FL_P_RAILN | FL_N_RAILP | FL_N_RAILN | FL_REF_L1 | FL_REF_L0 |
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub struct Status(pub u8);

impl Status {
    /// Power-on reset flag. Sticky until written to zero: expected once at
    /// boot, and seen again later it means the device reset and lost its
    /// configuration.
    pub const fn power_on_reset(self) -> bool {
        self.0 & 0x80 != 0
    }

    /// Inverted ready flag: set means the device is *not* ready.
    pub const fn not_ready(self) -> bool {
        self.0 & 0x40 != 0
    }

    /// Either reference-low flag. With the reference developed by the
    /// excitation current, this means no current is flowing — no sensor.
    ///
    /// Both bits are checked together: register headers disagree on which
    /// one `FL_REF_L0` is, so this trusts neither.
    pub const fn reference_alarm(self) -> bool {
        self.0 & 0b11 != 0
    }
}
