//! A platform agnostic Rust driver for the INA230 current, voltage and power monitor with alert,
//! based on the [`embedded-hal`](https://github.com/rust-embedded/embedded-hal) traits.
//!
//! The INA230 measures the voltage across a shunt resistor (±81.92 mV, 2.5 µV per bit) and the
//! bus voltage (0 V to 36 V, 1.25 mV per bit). Once its Calibration register is programmed, it
//! also reports the current through the shunt and the power delivered to the load. Its ALERT pin
//! follows one limit (shunt voltage over or under, bus voltage over or under, power over) and/or
//! the end of each conversion.
//!
//! The values are integers: shunt voltages in nV or µV, bus voltages in µV or mV, currents in µA
//! or mA, power in µW or mW. [`Calibration`] computes the Calibration register from the shunt
//! resistance without floating point.
//!
//! ```
//! # fn main() -> Result<(), Box<dyn std::error::Error>> {
//! # #[cfg(feature = "sync")]
//! # {
//! # use embedded_hal_mock::eh1::i2c::{Mock, Transaction};
//! # let i2c = Mock::new(&[
//! #     Transaction::write_read(0x40, vec![0x00], vec![0x41, 0x27]),
//! #     Transaction::write_read(0x40, vec![0x06], vec![0x00, 0x00]),
//! #     Transaction::write(0x40, vec![0x00, 0x45, 0x27]),
//! #     Transaction::write(0x40, vec![0x05, 0x0A, 0x00]),
//! #     Transaction::write_read(0x40, vec![0x02], vec![0x25, 0x70]),
//! #     Transaction::write_read(0x40, vec![0x04], vec![0x27, 0x10]),
//! #     Transaction::write_read(0x40, vec![0x03], vec![0x12, 0xB8]),
//! #     Transaction::write(0x40, vec![0x07, 0x7D, 0x00]),
//! #     Transaction::write(0x40, vec![0x06, 0x80, 0x00]),
//! # ]);
//! use ina230::{Averaging, Calibration, INA230};
//!
//! // A1 and A0 tied to GND: address 0x40.
//! let mut ina230 = INA230::new(i2c)?;
//! ina230.set_averaging(Averaging::Avg16)?;
//! // 2 mΩ shunt, 1 mA per bit of the Current register.
//! ina230.set_calibration(Calibration::from_current_lsb(2_000, 1_000_000).unwrap())?;
//!
//! let bus = ina230.bus_voltage_uv()?; // 11.98 V
//! let current = ina230.current_ua()?; // 10 A
//! let power = ina230.power_uw()?; // 119.8 W
//! # assert_eq!((bus, current, power), (11_980_000, 10_000_000, 119_800_000));
//!
//! // ALERT asserted while the current exceeds 40 A.
//! ina230.set_current_over_limit_alert(40_000_000)?;
//! # ina230.release().done();
//! # }
//! # Ok(())
//! # }
//! ```

#![no_std]
pub(crate) mod fmt;

mod error;
pub use error::{Error, Result};

#[cfg(not(any(feature = "sync", feature = "async")))]
compile_error!("You should probably choose at least one of `sync` and `async` features.");

#[cfg(feature = "sync")]
use embedded_hal::delay::DelayNs;
#[cfg(feature = "sync")]
use embedded_hal::i2c::ErrorType;
#[cfg(feature = "sync")]
use embedded_hal::i2c::I2c;
#[cfg(feature = "sync")]
use embedded_hal::i2c::{Error as _, ErrorKind};
#[cfg(feature = "async")]
use embedded_hal_async::delay::DelayNs as AsyncDelayNs;
#[cfg(feature = "async")]
use embedded_hal_async::i2c::ErrorType as AsyncErrorType;
#[cfg(feature = "async")]
use embedded_hal_async::i2c::I2c as AsyncI2c;
#[cfg(not(feature = "sync"))]
use embedded_hal_async::i2c::{Error as _, ErrorKind};

/// I2C address with A1 and A0 tied to GND.
pub const DEFAULT_ADDRESS: u8 = 0b100_0000; // This is I2C address 0x40

/// SMBus Alert Response Address: a device asserting ALERT answers a read at this address with its
/// own address, see `alert_response`.
pub const ALERT_RESPONSE_ADDRESS: u8 = 0b000_1100; // This is I2C address 0x0C

/// Shunt Voltage register LSB, in nV.
pub const SHUNT_VOLTAGE_LSB_NV: u32 = 2_500;

/// Bus Voltage register LSB, in µV.
pub const BUS_VOLTAGE_LSB_UV: u32 = 1_250;

/// Power register LSB, in Current register LSBs.
pub const POWER_LSB_RATIO: u32 = 25;

/// Time to recover from power-down mode, in µs.
pub const POWER_DOWN_RECOVERY_US: u32 = 40;

/// `CAL = 0.00512 / (Current_LSB × R_SHUNT)`, with the current LSB in nA and the shunt in µΩ.
const CAL_NUMERATOR: u64 = 5_120_000_000_000;

/// `Current = Shunt × CAL / 2048`.
const CURRENT_DIVISOR: i64 = 2_048;

/// Largest Calibration register value (D15 is not used).
const CAL_MAX: u16 = 0x7FFF;

/// Largest Bus Voltage register value (D15 is always zero).
const BUS_VOLTAGE_MAX: u16 = 0x7FFF;

/// Configuration register: reset bit.
const CONFIG_RST: u16 = 1 << 15;
/// Configuration register: D14 reads 1 after reset and is written as 1.
const CONFIG_D14: u16 = 1 << 14;

/// Mask/Enable register: Shunt Voltage Over-Limit.
const SOL: u16 = 1 << 15;
/// Mask/Enable register: Shunt Voltage Under-Limit.
const SUL: u16 = 1 << 14;
/// Mask/Enable register: Bus Voltage Over-Limit.
const BOL: u16 = 1 << 13;
/// Mask/Enable register: Bus Voltage Under-Limit.
const BUL: u16 = 1 << 12;
/// Mask/Enable register: Power Over-Limit.
const POL: u16 = 1 << 11;
/// Mask/Enable register: Conversion Ready on the ALERT pin.
const CNVR: u16 = 1 << 10;
/// Mask/Enable register: Alert Function Flag.
const AFF: u16 = 1 << 4;
/// Mask/Enable register: Conversion Ready Flag.
const CVRF: u16 = 1 << 3;
/// Mask/Enable register: Math Overflow Flag.
const OVF: u16 = 1 << 2;
/// Mask/Enable register: Alert Polarity.
const APOL: u16 = 1 << 1;
/// Mask/Enable register: Alert Latch Enable.
const LEN: u16 = 1 << 0;

/// Level an address pin is tied to.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
#[repr(u8)]
pub enum AddressPin {
    Gnd = 0,
    Vs = 1,
    Sda = 2,
    Scl = 3,
}

/// I2C address of an INA230 whose A1 and A0 pins are tied to `a1` and `a0`.
///
/// ### Example
/// ```
/// use ina230::{address, AddressPin};
///
/// assert_eq!(address(AddressPin::Gnd, AddressPin::Gnd), 0x40);
/// assert_eq!(address(AddressPin::Vs, AddressPin::Sda), 0x46);
/// assert_eq!(address(AddressPin::Scl, AddressPin::Scl), 0x4F);
/// ```
pub const fn address(a1: AddressPin, a0: AddressPin) -> u8 {
    DEFAULT_ADDRESS | (a1 as u8) << 2 | a0 as u8
}

/// Registers of the INA230.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
#[repr(u8)]
enum Register {
    Configuration = 0x00,
    ShuntVoltage = 0x01,
    BusVoltage = 0x02,
    Power = 0x03,
    Current = 0x04,
    Calibration = 0x05,
    MaskEnable = 0x06,
    AlertLimit = 0x07,
    DieId = 0xFF,
}

impl From<Register> for u8 {
    fn from(r: Register) -> u8 {
        r as u8
    }
}

/// Number of samples averaged into each result.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
#[repr(u8)]
pub enum Averaging {
    /// Power-on default.
    Avg1 = 0,
    Avg4 = 1,
    Avg16 = 2,
    Avg64 = 3,
    Avg128 = 4,
    Avg256 = 5,
    Avg512 = 6,
    Avg1024 = 7,
}

impl Averaging {
    /// Number of samples averaged.
    pub const fn count(self) -> u32 {
        match self {
            Averaging::Avg1 => 1,
            Averaging::Avg4 => 4,
            Averaging::Avg16 => 16,
            Averaging::Avg64 => 64,
            Averaging::Avg128 => 128,
            Averaging::Avg256 => 256,
            Averaging::Avg512 => 512,
            Averaging::Avg1024 => 1024,
        }
    }

    const fn from_bits(bits: u16) -> Self {
        match bits & 0b111 {
            0 => Averaging::Avg1,
            1 => Averaging::Avg4,
            2 => Averaging::Avg16,
            3 => Averaging::Avg64,
            4 => Averaging::Avg128,
            5 => Averaging::Avg256,
            6 => Averaging::Avg512,
            _ => Averaging::Avg1024,
        }
    }
}

/// ADC conversion time of the shunt voltage or of the bus voltage.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
#[repr(u8)]
pub enum ConversionTime {
    Us140 = 0,
    Us204 = 1,
    Us332 = 2,
    Us588 = 3,
    /// Power-on default.
    Us1100 = 4,
    Us2116 = 5,
    Us4156 = 6,
    Us8244 = 7,
}

impl ConversionTime {
    /// Typical conversion time, in µs.
    pub const fn typical_us(self) -> u32 {
        match self {
            ConversionTime::Us140 => 140,
            ConversionTime::Us204 => 204,
            ConversionTime::Us332 => 332,
            ConversionTime::Us588 => 588,
            ConversionTime::Us1100 => 1_100,
            ConversionTime::Us2116 => 2_116,
            ConversionTime::Us4156 => 4_156,
            ConversionTime::Us8244 => 8_244,
        }
    }

    /// Maximum conversion time, in µs.
    pub const fn max_us(self) -> u32 {
        match self {
            ConversionTime::Us140 => 154,
            ConversionTime::Us204 => 224,
            ConversionTime::Us332 => 365,
            ConversionTime::Us588 => 646,
            ConversionTime::Us1100 => 1_210,
            ConversionTime::Us2116 => 2_328,
            ConversionTime::Us4156 => 4_572,
            ConversionTime::Us8244 => 9_068,
        }
    }

    const fn from_bits(bits: u16) -> Self {
        match bits & 0b111 {
            0 => ConversionTime::Us140,
            1 => ConversionTime::Us204,
            2 => ConversionTime::Us332,
            3 => ConversionTime::Us588,
            4 => ConversionTime::Us1100,
            5 => ConversionTime::Us2116,
            6 => ConversionTime::Us4156,
            _ => ConversionTime::Us8244,
        }
    }
}

/// Operating mode: what is measured, and whether once per trigger or continuously.
///
/// In a triggered mode, each write of the Configuration register starts one conversion (see
/// `trigger`). Each conversion measures the shunt voltage (then computes the current) and/or the
/// bus voltage (then computes the power).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
#[repr(u8)]
pub enum Mode {
    /// No conversion, lowest supply current, inputs turned off. Mode bits `0b100` also select
    /// power-down and read back as this variant.
    PowerDown = 0b000,
    ShuntTriggered = 0b001,
    BusTriggered = 0b010,
    ShuntBusTriggered = 0b011,
    ShuntContinuous = 0b101,
    BusContinuous = 0b110,
    /// Power-on default.
    ShuntBusContinuous = 0b111,
}

impl Mode {
    /// A single conversion is made for each write of the Configuration register.
    pub const fn is_triggered(self) -> bool {
        matches!(
            self,
            Mode::ShuntTriggered | Mode::BusTriggered | Mode::ShuntBusTriggered
        )
    }

    /// Conversions follow each other without a trigger.
    pub const fn is_continuous(self) -> bool {
        matches!(
            self,
            Mode::ShuntContinuous | Mode::BusContinuous | Mode::ShuntBusContinuous
        )
    }

    /// The shunt voltage is measured.
    pub const fn measures_shunt(self) -> bool {
        self as u8 & 0b001 != 0
    }

    /// The bus voltage is measured.
    pub const fn measures_bus(self) -> bool {
        self as u8 & 0b010 != 0
    }

    const fn from_bits(bits: u16) -> Self {
        match bits & 0b111 {
            0b001 => Mode::ShuntTriggered,
            0b010 => Mode::BusTriggered,
            0b011 => Mode::ShuntBusTriggered,
            0b101 => Mode::ShuntContinuous,
            0b110 => Mode::BusContinuous,
            0b111 => Mode::ShuntBusContinuous,
            _ => Mode::PowerDown,
        }
    }
}

/// Content of the Configuration register.
///
/// The default is the power-on value (`0x4127`).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub struct Config {
    /// Samples averaged into each result (AVG, bits 11–9).
    pub averaging: Averaging,
    /// Bus voltage conversion time (VBUSCT, bits 8–6).
    pub bus_conversion_time: ConversionTime,
    /// Shunt voltage conversion time (VSHCT, bits 5–3).
    pub shunt_conversion_time: ConversionTime,
    /// Operating mode (MODE, bits 2–0).
    pub mode: Mode,
}

impl Default for Config {
    fn default() -> Self {
        Self {
            averaging: Averaging::Avg1,
            bus_conversion_time: ConversionTime::Us1100,
            shunt_conversion_time: ConversionTime::Us1100,
            mode: Mode::ShuntBusContinuous,
        }
    }
}

impl Config {
    /// Decodes a Configuration register value.
    pub const fn from_bits(bits: u16) -> Self {
        Self {
            averaging: Averaging::from_bits(bits >> 9),
            bus_conversion_time: ConversionTime::from_bits(bits >> 6),
            shunt_conversion_time: ConversionTime::from_bits(bits >> 3),
            mode: Mode::from_bits(bits),
        }
    }

    /// Configuration register value.
    ///
    /// ### Example
    /// ```
    /// use ina230::{Averaging, Config, ConversionTime, Mode};
    ///
    /// assert_eq!(Config::default().bits(), 0x4127);
    /// let config = Config {
    ///     averaging: Averaging::Avg1,
    ///     bus_conversion_time: ConversionTime::Us140,
    ///     shunt_conversion_time: ConversionTime::Us1100,
    ///     mode: Mode::ShuntContinuous,
    /// };
    /// assert_eq!(config.bits(), 0x4025);
    /// ```
    pub const fn bits(&self) -> u16 {
        CONFIG_D14
            | (self.averaging as u16) << 9
            | (self.bus_conversion_time as u16) << 6
            | (self.shunt_conversion_time as u16) << 3
            | self.mode as u16
    }

    /// Typical time from the start of a conversion to the update of the results, in µs: the
    /// conversion times of the measured inputs, times the number of averages. 0 in power-down.
    pub const fn conversion_time_us(&self) -> u32 {
        let mut time = 0;
        if self.mode.measures_shunt() {
            time += self.shunt_conversion_time.typical_us();
        }
        if self.mode.measures_bus() {
            time += self.bus_conversion_time.typical_us();
        }
        time * self.averaging.count()
    }

    /// Maximum time from the start of a conversion to the update of the results, in µs.
    pub const fn max_conversion_time_us(&self) -> u32 {
        let mut time = 0;
        if self.mode.measures_shunt() {
            time += self.shunt_conversion_time.max_us();
        }
        if self.mode.measures_bus() {
            time += self.bus_conversion_time.max_us();
        }
        time * self.averaging.count()
    }
}

/// Function compared with the Alert Limit register.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub enum AlertFunction {
    /// Shunt voltage above the limit, after each shunt voltage conversion.
    ShuntOverVoltage,
    /// Shunt voltage below the limit, after each shunt voltage conversion.
    ShuntUnderVoltage,
    /// Bus voltage above the limit, after each bus voltage conversion.
    BusOverVoltage,
    /// Bus voltage below the limit, after each bus voltage conversion.
    BusUnderVoltage,
    /// Power above the limit, after each bus voltage conversion.
    PowerOverLimit,
}

impl AlertFunction {
    const fn bit(self) -> u16 {
        match self {
            AlertFunction::ShuntOverVoltage => SOL,
            AlertFunction::ShuntUnderVoltage => SUL,
            AlertFunction::BusOverVoltage => BOL,
            AlertFunction::BusUnderVoltage => BUL,
            AlertFunction::PowerOverLimit => POL,
        }
    }

    /// With several function bits set, the most significant one is the function monitored.
    const fn from_bits(bits: u16) -> Option<Self> {
        if bits & SOL != 0 {
            Some(AlertFunction::ShuntOverVoltage)
        } else if bits & SUL != 0 {
            Some(AlertFunction::ShuntUnderVoltage)
        } else if bits & BOL != 0 {
            Some(AlertFunction::BusOverVoltage)
        } else if bits & BUL != 0 {
            Some(AlertFunction::BusUnderVoltage)
        } else if bits & POL != 0 {
            Some(AlertFunction::PowerOverLimit)
        } else {
            None
        }
    }
}

/// Polarity of the open-drain ALERT pin.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub enum AlertPolarity {
    /// Pulled low when asserted (power-on default).
    #[default]
    ActiveLow,
    /// Released high when asserted.
    ActiveHigh,
}

/// Settings of the Mask/Enable register: what drives the ALERT pin, and how.
///
/// The default is the power-on value (`0x0000`): no function, transparent, active low.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub struct AlertConfig {
    /// Function compared with the Alert Limit register, if any (SOL, SUL, BOL, BUL, POL, bits
    /// 15–11).
    pub function: Option<AlertFunction>,
    /// The end of each conversion also asserts ALERT (CNVR, bit 10).
    pub conversion_ready: bool,
    /// Polarity of the ALERT pin (APOL, bit 1).
    pub polarity: AlertPolarity,
    /// Latch mode (LEN, bit 0): ALERT and the Alert Function Flag stay asserted until the
    /// Mask/Enable register is read or the Configuration register written. Otherwise
    /// (transparent mode) they follow the last conversion.
    pub latch: bool,
}

impl AlertConfig {
    /// Decodes the settings of a Mask/Enable register value.
    pub const fn from_bits(bits: u16) -> Self {
        Self {
            function: AlertFunction::from_bits(bits),
            conversion_ready: bits & CNVR != 0,
            polarity: if bits & APOL != 0 {
                AlertPolarity::ActiveHigh
            } else {
                AlertPolarity::ActiveLow
            },
            latch: bits & LEN != 0,
        }
    }

    /// Mask/Enable register value.
    pub const fn bits(&self) -> u16 {
        let mut bits = match self.function {
            Some(function) => function.bit(),
            None => 0,
        };
        if self.conversion_ready {
            bits |= CNVR;
        }
        if let AlertPolarity::ActiveHigh = self.polarity {
            bits |= APOL;
        }
        if self.latch {
            bits |= LEN;
        }
        bits
    }
}

/// Flags of the Mask/Enable register.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub struct Flags {
    /// The alert function exceeded its limit (AFF, bit 4). In latch mode it stays set until the
    /// Mask/Enable register is read or the Configuration register written; in transparent mode
    /// it clears after the next conversion within the limit.
    pub alert_function: bool,
    /// All conversions, averaging and multiplications are complete (CVRF, bit 3). Cleared by a
    /// write of the Configuration register (other than power-down) and by a read of the
    /// Mask/Enable register.
    pub conversion_ready: bool,
    /// An arithmetic operation overflowed (OVF, bit 2): current and power can be invalid.
    pub math_overflow: bool,
}

impl Flags {
    /// Decodes the flags of a Mask/Enable register value.
    pub const fn from_bits(bits: u16) -> Self {
        Self {
            alert_function: bits & AFF != 0,
            conversion_ready: bits & CVRF != 0,
            math_overflow: bits & OVF != 0,
        }
    }
}

/// Scaling of the Current and Power registers, set by the Calibration register.
///
/// `CAL = 0.00512 / (Current_LSB × R_SHUNT)` (in A and Ω). The Current register is
/// `Shunt × CAL / 2048`, in Current_LSB units; the Power register is `Current × Bus / 20000`,
/// whose LSB is 25 times the Current_LSB (25 mW for 1 mA). Here the Current_LSB is in nA and
/// R_SHUNT in µΩ, so no floating point is needed.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub struct Calibration {
    current_lsb_na: u32,
    register: u16,
}

impl Calibration {
    /// Calibration with the finest Current_LSB for `max_current_ua`: `max_current_ua / 2^15`,
    /// rounded up to a whole nA.
    ///
    /// `None` when an argument is zero, or when the Calibration register would fall outside 1 to
    /// `0x7FFF` (the shunt is too small for that current resolution).
    ///
    /// ### Example
    /// ```
    /// use ina230::Calibration;
    ///
    /// // 2 mΩ shunt, 15 A at most: 457.764 µA per bit.
    /// let cal = Calibration::from_max_current(2_000, 15_000_000).unwrap();
    /// assert_eq!(cal.current_lsb_na(), 457_764);
    /// assert_eq!(cal.register(), 5592);
    /// ```
    pub const fn from_max_current(shunt_uohm: u32, max_current_ua: u32) -> Option<Self> {
        let current_lsb_na = (max_current_ua as u64 * 1_000).div_ceil(1 << 15);
        if current_lsb_na > u32::MAX as u64 {
            return None;
        }
        Self::from_current_lsb(shunt_uohm, current_lsb_na as u32)
    }

    /// Calibration for a chosen Current_LSB, in nA per bit (a round value such as 1 mA per bit
    /// trades a little resolution for simpler conversions). The Calibration register is rounded
    /// down.
    ///
    /// `None` when an argument is zero, or when the Calibration register would fall outside 1 to
    /// `0x7FFF`.
    ///
    /// ### Example
    /// ```
    /// use ina230::Calibration;
    ///
    /// // 2 mΩ shunt, 1 mA per bit.
    /// let cal = Calibration::from_current_lsb(2_000, 1_000_000).unwrap();
    /// assert_eq!(cal.register(), 0x0A00);
    /// assert_eq!(cal.power_lsb_nw(), 25_000_000);
    /// ```
    pub const fn from_current_lsb(shunt_uohm: u32, current_lsb_na: u32) -> Option<Self> {
        if shunt_uohm == 0 || current_lsb_na == 0 {
            return None;
        }
        let register = CAL_NUMERATOR / (current_lsb_na as u64 * shunt_uohm as u64);
        Self::from_register(
            if register > CAL_MAX as u64 {
                0
            } else {
                register as u16
            },
            current_lsb_na,
        )
    }

    /// Calibration from a Calibration register value and the Current_LSB it gives, in nA per bit.
    ///
    /// `None` when `current_lsb_na` is zero or `register` is outside 1 to `0x7FFF`.
    pub const fn from_register(register: u16, current_lsb_na: u32) -> Option<Self> {
        if register == 0 || register > CAL_MAX || current_lsb_na == 0 {
            return None;
        }
        Some(Self {
            current_lsb_na,
            register,
        })
    }

    /// Calibration corrected for the system error: `trunc(CAL × measured / reported)`, where
    /// `measured_ua` is the current measured by an external ammeter and `reported_ua` the current
    /// reported with this calibration. The Current_LSB is kept.
    ///
    /// `None` when `reported_ua` is zero, the currents have opposite signs, or the corrected
    /// register falls outside 1 to `0x7FFF`.
    ///
    /// ### Example
    /// ```
    /// use ina230::Calibration;
    ///
    /// let cal = Calibration::from_current_lsb(2_000, 1_000_000).unwrap();
    /// // The ammeter reads 10 A while the INA230 reports 10.1 A.
    /// let corrected = cal.corrected(10_000_000, 10_100_000).unwrap();
    /// assert_eq!(corrected.register(), 2534);
    /// assert_eq!(corrected.current_lsb_na(), 1_000_000);
    /// ```
    pub const fn corrected(self, measured_ua: i32, reported_ua: i32) -> Option<Self> {
        if reported_ua == 0 {
            return None;
        }
        let register = self.register as i64 * measured_ua as i64 / reported_ua as i64;
        if register < 1 || register > CAL_MAX as i64 {
            return None;
        }
        Self::from_register(register as u16, self.current_lsb_na)
    }

    /// Calibration register value.
    pub const fn register(&self) -> u16 {
        self.register
    }

    /// Current register LSB, in nA.
    pub const fn current_lsb_na(&self) -> u32 {
        self.current_lsb_na
    }

    /// Power register LSB, in nW: 25 times the Current_LSB.
    pub const fn power_lsb_nw(&self) -> u64 {
        POWER_LSB_RATIO as u64 * self.current_lsb_na as u64
    }

    /// Current register value in µA, rounded toward zero (saturating at the limits of `i32`).
    pub const fn current_ua(&self, raw: i16) -> i32 {
        saturate_i32(raw as i64 * self.current_lsb_na as i64 / 1_000)
    }

    /// Current register value in mA, rounded toward zero (saturating at the limits of `i32`).
    pub const fn current_ma(&self, raw: i16) -> i32 {
        saturate_i32(raw as i64 * self.current_lsb_na as i64 / 1_000_000)
    }

    /// Power register value in µW, rounded down (saturating at `u32::MAX`).
    pub const fn power_uw(&self, raw: u16) -> u32 {
        saturate_u32(raw as u64 * self.power_lsb_nw() / 1_000)
    }

    /// Power register value in mW, rounded down (saturating at `u32::MAX`).
    pub const fn power_mw(&self, raw: u16) -> u32 {
        saturate_u32(raw as u64 * self.power_lsb_nw() / 1_000_000)
    }

    /// Shunt Voltage register value at which the Current register reaches `current_ua`
    /// (`Shunt = Current × 2048 / CAL`), rounded toward zero. `None` outside the register.
    const fn shunt_raw_for_current(&self, current_ua: i32) -> Option<i16> {
        let shunt = current_ua as i64 * 1_000 * CURRENT_DIVISOR
            / (self.current_lsb_na as i64 * self.register as i64);
        if shunt < i16::MIN as i64 || shunt > i16::MAX as i64 {
            None
        } else {
            Some(shunt as i16)
        }
    }

    /// Power register value of `power_uw`, rounded down. `None` outside the register.
    const fn power_raw_for(&self, power_uw: u32) -> Option<u16> {
        let power = power_uw as u64 * 1_000 / self.power_lsb_nw();
        if power > u16::MAX as u64 {
            None
        } else {
            Some(power as u16)
        }
    }
}

const fn saturate_i32(value: i64) -> i32 {
    if value > i32::MAX as i64 {
        i32::MAX
    } else if value < i32::MIN as i64 {
        i32::MIN
    } else {
        value as i32
    }
}

const fn saturate_u32(value: u64) -> u32 {
    if value > u32::MAX as u64 {
        u32::MAX
    } else {
        value as u32
    }
}

/// Shunt Voltage register value of `shunt_nv`, rounded toward zero. `None` outside the register.
const fn shunt_raw_for(shunt_nv: i32) -> Option<i16> {
    let shunt = shunt_nv / SHUNT_VOLTAGE_LSB_NV as i32;
    if shunt < i16::MIN as i32 || shunt > i16::MAX as i32 {
        None
    } else {
        Some(shunt as i16)
    }
}

/// Bus Voltage register value of `bus_uv`, rounded down. `None` above the full scale.
const fn bus_raw_for(bus_uv: u32) -> Option<u16> {
    let bus = bus_uv / BUS_VOLTAGE_LSB_UV;
    if bus > BUS_VOLTAGE_MAX as u32 {
        None
    } else {
        Some(bus as u16)
    }
}

/// Smallest wait between two reads of the Conversion Ready Flag, in µs.
const MIN_POLL_US: u32 = 25;

/// An INA230 on the I2C bus `I`.
///
/// The driver keeps a copy of the Configuration register and of the settings of the Mask/Enable
/// register, so that changing one field writes the register without reading it first (a read of
/// Mask/Enable clears its flags).
#[maybe_async_cfg2::maybe(
    sync(feature = "sync", self = "INA230"),
    async(feature = "async", keep_self)
)]
pub struct AsyncINA230<I> {
    i2c: I,
    address: u8,
    config: Config,
    alert: AlertConfig,
    calibration: Option<Calibration>,
}

#[maybe_async_cfg2::maybe(
    sync(
        feature = "sync",
        self = "INA230",
        idents(
            AsyncI2c(sync = "I2c"),
            AsyncDelayNs(sync = "DelayNs"),
            AsyncErrorType(sync = "ErrorType")
        )
    ),
    async(feature = "async", keep_self)
)]
impl<I: AsyncI2c + AsyncErrorType> AsyncINA230<I> {
    /// Initializes the INA230 driver for the device at `address` (see [`address`]).
    ///
    /// This consumes the I2C bus `I`. Reads the Configuration and Mask/Enable registers and
    /// writes nothing: the device keeps its settings. Reading Mask/Enable clears the Conversion
    /// Ready Flag and a latched alert. The Calibration register is not read: current and power
    /// need `set_calibration`.
    pub async fn with_address(i2c: I, address: u8) -> Result<Self, I::Error> {
        let mut ina230 = AsyncINA230 {
            i2c,
            address,
            config: Config::default(),
            alert: AlertConfig::default(),
            calibration: None,
        };
        trace!("new");
        ina230.config = Config::from_bits(ina230.read_reg(Register::Configuration).await?);
        ina230.alert = AlertConfig::from_bits(ina230.read_reg(Register::MaskEnable).await?);
        Ok(ina230)
    }

    /// Initializes the INA230 driver at `DEFAULT_ADDRESS` (A1 and A0 tied to GND), see
    /// `with_address`.
    pub async fn new(i2c: I) -> Result<Self, I::Error> {
        AsyncINA230::with_address(i2c, DEFAULT_ADDRESS).await
    }

    /// reset resets the device: every register returns to its power-on value, and the
    /// calibration is forgotten.
    pub async fn reset(&mut self) -> Result<&mut Self, I::Error> {
        trace!("reset");
        // Set Configuration[15] RST, which clears itself
        self.write_reg(Register::Configuration, CONFIG_RST).await?;
        self.config = Config::default();
        self.alert = AlertConfig::default();
        self.calibration = None;
        Ok(self)
    }

    /// config reads the Configuration register.
    pub async fn config(&mut self) -> Result<Config, I::Error> {
        trace!("config");
        self.config = Config::from_bits(self.read_reg(Register::Configuration).await?);
        Ok(self.config)
    }

    /// set_config writes the Configuration register.
    ///
    /// The write ends any conversion in progress and starts a new one with the new settings
    /// (one conversion in a triggered mode). It clears a latched alert, and the Conversion Ready
    /// Flag unless it selects power-down. Leaving power-down takes `POWER_DOWN_RECOVERY_US`.
    pub async fn set_config(&mut self, config: Config) -> Result<&mut Self, I::Error> {
        debug!("set_config={:?}", config);
        self.write_reg(Register::Configuration, config.bits())
            .await?;
        self.config = config;
        Ok(self)
    }

    /// set_averaging sets the number of samples averaged into each result.
    pub async fn set_averaging(&mut self, averaging: Averaging) -> Result<&mut Self, I::Error> {
        // Set Configuration[11:9] AVG
        self.set_config(Config {
            averaging,
            ..self.config
        })
        .await
    }

    /// set_bus_conversion_time sets the conversion time of the bus voltage.
    pub async fn set_bus_conversion_time(
        &mut self,
        time: ConversionTime,
    ) -> Result<&mut Self, I::Error> {
        // Set Configuration[8:6] VBUSCT
        self.set_config(Config {
            bus_conversion_time: time,
            ..self.config
        })
        .await
    }

    /// set_shunt_conversion_time sets the conversion time of the shunt voltage.
    pub async fn set_shunt_conversion_time(
        &mut self,
        time: ConversionTime,
    ) -> Result<&mut Self, I::Error> {
        // Set Configuration[5:3] VSHCT
        self.set_config(Config {
            shunt_conversion_time: time,
            ..self.config
        })
        .await
    }

    /// set_mode sets the operating mode. A triggered mode starts its first conversion.
    pub async fn set_mode(&mut self, mode: Mode) -> Result<&mut Self, I::Error> {
        // Set Configuration[2:0] MODE
        self.set_config(Config {
            mode,
            ..self.config
        })
        .await
    }

    /// power_down stops the conversions and lowers the supply current. The registers stay
    /// readable and writable; `set_mode` with an active mode leaves power-down, in
    /// `POWER_DOWN_RECOVERY_US`.
    pub async fn power_down(&mut self) -> Result<&mut Self, I::Error> {
        self.set_mode(Mode::PowerDown).await
    }

    /// trigger writes the Configuration register again: in a triggered mode, this starts one
    /// conversion (in a continuous mode, it restarts the conversion in progress).
    pub async fn trigger(&mut self) -> Result<&mut Self, I::Error> {
        trace!("trigger");
        self.write_reg(Register::Configuration, self.config.bits())
            .await?;
        Ok(self)
    }

    /// shunt_voltage_raw reads the Shunt Voltage register (signed, 2.5 µV per bit).
    pub async fn shunt_voltage_raw(&mut self) -> Result<i16, I::Error> {
        trace!("shunt_voltage_raw");
        Ok(self.read_reg(Register::ShuntVoltage).await? as i16)
    }

    /// shunt_voltage_nv reads the shunt voltage in nV.
    pub async fn shunt_voltage_nv(&mut self) -> Result<i32, I::Error> {
        Ok(i32::from(self.shunt_voltage_raw().await?) * SHUNT_VOLTAGE_LSB_NV as i32)
    }

    /// shunt_voltage_uv reads the shunt voltage in µV, rounded toward zero.
    pub async fn shunt_voltage_uv(&mut self) -> Result<i32, I::Error> {
        Ok(self.shunt_voltage_nv().await? / 1_000)
    }

    /// bus_voltage_raw reads the Bus Voltage register (1.25 mV per bit).
    pub async fn bus_voltage_raw(&mut self) -> Result<u16, I::Error> {
        trace!("bus_voltage_raw");
        self.read_reg(Register::BusVoltage).await
    }

    /// bus_voltage_uv reads the bus voltage in µV.
    pub async fn bus_voltage_uv(&mut self) -> Result<u32, I::Error> {
        Ok(u32::from(self.bus_voltage_raw().await?) * BUS_VOLTAGE_LSB_UV)
    }

    /// bus_voltage_mv reads the bus voltage in mV, rounded down.
    pub async fn bus_voltage_mv(&mut self) -> Result<u32, I::Error> {
        Ok(self.bus_voltage_uv().await? / 1_000)
    }

    /// current_raw reads the Current register (signed, in Current_LSB units). It reads 0 until
    /// the Calibration register is programmed.
    pub async fn current_raw(&mut self) -> Result<i16, I::Error> {
        trace!("current_raw");
        Ok(self.read_reg(Register::Current).await? as i16)
    }

    /// current_ua reads the current in µA, rounded toward zero. Needs `set_calibration`.
    pub async fn current_ua(&mut self) -> Result<i32, I::Error> {
        let calibration = self.calibration.ok_or(Error::NotCalibrated)?;
        Ok(calibration.current_ua(self.current_raw().await?))
    }

    /// current_ma reads the current in mA, rounded toward zero. Needs `set_calibration`.
    pub async fn current_ma(&mut self) -> Result<i32, I::Error> {
        let calibration = self.calibration.ok_or(Error::NotCalibrated)?;
        Ok(calibration.current_ma(self.current_raw().await?))
    }

    /// power_raw reads the Power register (in units of 25 Current_LSB). It reads 0 until the
    /// Calibration register is programmed.
    pub async fn power_raw(&mut self) -> Result<u16, I::Error> {
        trace!("power_raw");
        self.read_reg(Register::Power).await
    }

    /// power_uw reads the power in µW, rounded down. Needs `set_calibration`.
    pub async fn power_uw(&mut self) -> Result<u32, I::Error> {
        let calibration = self.calibration.ok_or(Error::NotCalibrated)?;
        Ok(calibration.power_uw(self.power_raw().await?))
    }

    /// power_mw reads the power in mW, rounded down. Needs `set_calibration`.
    pub async fn power_mw(&mut self) -> Result<u32, I::Error> {
        let calibration = self.calibration.ok_or(Error::NotCalibrated)?;
        Ok(calibration.power_mw(self.power_raw().await?))
    }

    /// set_calibration writes the Calibration register, which sets the scale of the Current and
    /// Power registers, and keeps the calibration for the conversions to µA and µW.
    pub async fn set_calibration(
        &mut self,
        calibration: Calibration,
    ) -> Result<&mut Self, I::Error> {
        debug!("set_calibration={:?}", calibration);
        self.write_reg(Register::Calibration, calibration.register())
            .await?;
        self.calibration = Some(calibration);
        Ok(self)
    }

    /// The calibration set by `set_calibration`, if any.
    pub fn calibration(&self) -> Option<Calibration> {
        self.calibration
    }

    /// calibration_register reads the Calibration register.
    pub async fn calibration_register(&mut self) -> Result<u16, I::Error> {
        trace!("calibration_register");
        self.read_reg(Register::Calibration).await
    }

    /// flags reads the Mask/Enable register.
    ///
    /// The read clears the Conversion Ready Flag and, in latch mode, the Alert Function Flag and
    /// the ALERT pin.
    pub async fn flags(&mut self) -> Result<Flags, I::Error> {
        trace!("flags");
        let bits = self.read_reg(Register::MaskEnable).await?;
        self.alert = AlertConfig::from_bits(bits);
        Ok(Flags::from_bits(bits))
    }

    /// conversion_ready reads the Conversion Ready Flag, see `flags`.
    pub async fn conversion_ready(&mut self) -> Result<bool, I::Error> {
        Ok(self.flags().await?.conversion_ready)
    }

    /// wait_conversion waits for the end of the conversion in progress: it waits the typical
    /// conversion time of the configuration, then reads the flags until the Conversion Ready Flag
    /// is set, giving up with `Error::Timeout` after the maximum conversion time. Returns the
    /// flags of the last read.
    ///
    /// In power-down mode no conversion runs: `Error::InvalidValue`.
    pub async fn wait_conversion<D: AsyncDelayNs>(
        &mut self,
        delay: &mut D,
    ) -> Result<Flags, I::Error> {
        trace!("wait_conversion");
        if self.config.mode == Mode::PowerDown {
            return Err(Error::InvalidValue);
        }
        let typical = self.config.conversion_time_us();
        let max = self.config.max_conversion_time_us();
        let step = ((max - typical) / 4).max(MIN_POLL_US);
        delay.delay_us(typical).await;
        let mut waited = typical;
        loop {
            let flags = self.flags().await?;
            if flags.conversion_ready {
                return Ok(flags);
            }
            if waited >= max {
                return Err(Error::Timeout);
            }
            delay.delay_us(step).await;
            waited += step;
        }
    }

    /// The settings of the Mask/Enable register, as last written or read.
    pub fn alert_config(&self) -> AlertConfig {
        self.alert
    }

    /// set_alert_config writes the settings of the Mask/Enable register.
    pub async fn set_alert_config(&mut self, alert: AlertConfig) -> Result<&mut Self, I::Error> {
        debug!("set_alert_config={:?}", alert);
        self.write_reg(Register::MaskEnable, alert.bits()).await?;
        self.alert = alert;
        Ok(self)
    }

    /// set_alert_function selects the function compared with the Alert Limit register, or none.
    pub async fn set_alert_function(
        &mut self,
        function: Option<AlertFunction>,
    ) -> Result<&mut Self, I::Error> {
        // Set Mask/Enable[15:11] SOL, SUL, BOL, BUL, POL
        self.set_alert_config(AlertConfig {
            function,
            ..self.alert
        })
        .await
    }

    /// set_conversion_ready_alert makes the end of each conversion assert ALERT too, or not.
    pub async fn set_conversion_ready_alert(
        &mut self,
        enable: bool,
    ) -> Result<&mut Self, I::Error> {
        // Set Mask/Enable[10] CNVR
        self.set_alert_config(AlertConfig {
            conversion_ready: enable,
            ..self.alert
        })
        .await
    }

    /// set_alert_polarity sets the polarity of the ALERT pin.
    pub async fn set_alert_polarity(
        &mut self,
        polarity: AlertPolarity,
    ) -> Result<&mut Self, I::Error> {
        // Set Mask/Enable[1] APOL
        self.set_alert_config(AlertConfig {
            polarity,
            ..self.alert
        })
        .await
    }

    /// set_alert_latch selects latch mode (`true`) or transparent mode (`false`) for ALERT and
    /// the Alert Function Flag.
    pub async fn set_alert_latch(&mut self, latch: bool) -> Result<&mut Self, I::Error> {
        // Set Mask/Enable[0] LEN
        self.set_alert_config(AlertConfig {
            latch,
            ..self.alert
        })
        .await
    }

    /// alert_limit_raw reads the Alert Limit register.
    pub async fn alert_limit_raw(&mut self) -> Result<u16, I::Error> {
        trace!("alert_limit_raw");
        self.read_reg(Register::AlertLimit).await
    }

    /// set_alert_limit_raw writes the Alert Limit register, in the format of the register the
    /// alert function compares it with.
    pub async fn set_alert_limit_raw(&mut self, limit: u16) -> Result<&mut Self, I::Error> {
        debug!("set_alert_limit_raw={:x}", limit);
        self.write_reg(Register::AlertLimit, limit).await?;
        Ok(self)
    }

    /// set_shunt_over_voltage_alert asserts ALERT when the shunt voltage exceeds `limit_nv` (nV,
    /// rounded toward zero to 2.5 µV, from -81.92 mV to 81.9175 mV).
    pub async fn set_shunt_over_voltage_alert(
        &mut self,
        limit_nv: i32,
    ) -> Result<&mut Self, I::Error> {
        let limit = shunt_raw_for(limit_nv).ok_or(Error::InvalidValue)?;
        self.set_limit_alert(AlertFunction::ShuntOverVoltage, limit as u16)
            .await
    }

    /// set_shunt_under_voltage_alert asserts ALERT when the shunt voltage drops below `limit_nv`
    /// (nV, rounded toward zero to 2.5 µV, from -81.92 mV to 81.9175 mV).
    pub async fn set_shunt_under_voltage_alert(
        &mut self,
        limit_nv: i32,
    ) -> Result<&mut Self, I::Error> {
        let limit = shunt_raw_for(limit_nv).ok_or(Error::InvalidValue)?;
        self.set_limit_alert(AlertFunction::ShuntUnderVoltage, limit as u16)
            .await
    }

    /// set_bus_over_voltage_alert asserts ALERT when the bus voltage exceeds `limit_uv` (µV,
    /// rounded down to 1.25 mV, up to 40.95875 V).
    pub async fn set_bus_over_voltage_alert(
        &mut self,
        limit_uv: u32,
    ) -> Result<&mut Self, I::Error> {
        let limit = bus_raw_for(limit_uv).ok_or(Error::InvalidValue)?;
        self.set_limit_alert(AlertFunction::BusOverVoltage, limit)
            .await
    }

    /// set_bus_under_voltage_alert asserts ALERT when the bus voltage drops below `limit_uv` (µV,
    /// rounded down to 1.25 mV, up to 40.95875 V).
    pub async fn set_bus_under_voltage_alert(
        &mut self,
        limit_uv: u32,
    ) -> Result<&mut Self, I::Error> {
        let limit = bus_raw_for(limit_uv).ok_or(Error::InvalidValue)?;
        self.set_limit_alert(AlertFunction::BusUnderVoltage, limit)
            .await
    }

    /// set_power_over_limit_alert asserts ALERT when the power exceeds `limit_uw` (µW, rounded
    /// down to the Power register LSB). Needs `set_calibration`.
    pub async fn set_power_over_limit_alert(
        &mut self,
        limit_uw: u32,
    ) -> Result<&mut Self, I::Error> {
        let calibration = self.calibration.ok_or(Error::NotCalibrated)?;
        let limit = calibration
            .power_raw_for(limit_uw)
            .ok_or(Error::InvalidValue)?;
        self.set_limit_alert(AlertFunction::PowerOverLimit, limit)
            .await
    }

    /// set_current_over_limit_alert asserts ALERT when the current exceeds `limit_ua` (µA): a
    /// shunt voltage over-limit at the shunt voltage that gives this current with the
    /// calibration, rounded toward zero to 2.5 µV. Needs `set_calibration`.
    pub async fn set_current_over_limit_alert(
        &mut self,
        limit_ua: i32,
    ) -> Result<&mut Self, I::Error> {
        let calibration = self.calibration.ok_or(Error::NotCalibrated)?;
        let limit = calibration
            .shunt_raw_for_current(limit_ua)
            .ok_or(Error::InvalidValue)?;
        self.set_limit_alert(AlertFunction::ShuntOverVoltage, limit as u16)
            .await
    }

    /// set_current_under_limit_alert asserts ALERT when the current drops below `limit_ua` (µA):
    /// a shunt voltage under-limit at the shunt voltage that gives this current with the
    /// calibration, rounded toward zero to 2.5 µV. Needs `set_calibration`.
    pub async fn set_current_under_limit_alert(
        &mut self,
        limit_ua: i32,
    ) -> Result<&mut Self, I::Error> {
        let calibration = self.calibration.ok_or(Error::NotCalibrated)?;
        let limit = calibration
            .shunt_raw_for_current(limit_ua)
            .ok_or(Error::InvalidValue)?;
        self.set_limit_alert(AlertFunction::ShuntUnderVoltage, limit as u16)
            .await
    }

    /// alert_response reads the SMBus Alert Response Address: the device asserting ALERT with the
    /// lowest address answers with its own address. `None` when no device answers.
    ///
    /// Other devices on the bus may answer too.
    pub async fn alert_response(&mut self) -> Result<Option<u8>, I::Error> {
        trace!("alert_response");
        let mut buf = [0x00];
        match self.i2c.read(ALERT_RESPONSE_ADDRESS, &mut buf).await {
            // The 7-bit address followed by a 0 bit
            Ok(()) => Ok(Some(buf[0] >> 1)),
            Err(e) if matches!(e.kind(), ErrorKind::NoAcknowledge(_)) => Ok(None),
            Err(e) => Err(Error::I2c(e)),
        }
    }

    /// die_id reads the Die ID register.
    pub async fn die_id(&mut self) -> Result<u16, I::Error> {
        trace!("die_id");
        self.read_reg(Register::DieId).await
    }

    /// set_limit_alert writes the Alert Limit register, then selects the alert function.
    async fn set_limit_alert(
        &mut self,
        function: AlertFunction,
        limit: u16,
    ) -> Result<&mut Self, I::Error> {
        self.set_alert_limit_raw(limit).await?;
        self.set_alert_function(Some(function)).await
    }

    /// read_reg reads a 16-bit register, most significant byte first.
    async fn read_reg(&mut self, reg: Register) -> Result<u16, I::Error> {
        let mut buf = [0x00; 2];
        let reg = u8::from(reg);
        self.i2c
            .write_read(self.address, &[reg], &mut buf)
            .await
            .map_err(Error::I2c)?;
        let value = u16::from_be_bytes(buf);
        debug!("R @0x{:x}={:x}", reg, value);
        Ok(value)
    }

    /// write_reg writes a 16-bit register, most significant byte first.
    async fn write_reg(&mut self, reg: Register, value: u16) -> Result<(), I::Error> {
        let reg = u8::from(reg);
        debug!("W @0x{:x}={:x}", reg, value);
        let [msb, lsb] = value.to_be_bytes();
        self.i2c
            .write(self.address, &[reg, msb, lsb])
            .await
            .map_err(Error::I2c)
    }

    /// Return the underlying I2C device
    pub fn release(self) -> I {
        self.i2c
    }
}

#[cfg(test)]
mod test {
    extern crate std;

    use super::*;
    #[cfg(feature = "sync")]
    use embedded_hal::i2c::NoAcknowledgeSource;
    #[cfg(not(feature = "sync"))]
    use embedded_hal_async::i2c::NoAcknowledgeSource;
    use embedded_hal_mock::eh1::delay::{CheckedDelay, Transaction as Delay};
    use embedded_hal_mock::eh1::i2c::{Mock, Transaction};
    use std::vec;
    use std::vec::Vec;

    const A: u8 = DEFAULT_ADDRESS;

    /// Reads of `new`: Configuration, then Mask/Enable.
    fn new_reads(config: u16, mask_enable: u16) -> Vec<Transaction> {
        vec![read(0x00, config), read(0x06, mask_enable)]
    }

    fn read(reg: u8, value: u16) -> Transaction {
        Transaction::write_read(A, vec![reg], value.to_be_bytes().to_vec())
    }

    fn write(reg: u8, value: u16) -> Transaction {
        let [msb, lsb] = value.to_be_bytes();
        Transaction::write(A, vec![reg, msb, lsb])
    }

    /// Expectations of `new` at power-on values, then `rest`.
    fn por_then(rest: &[Transaction]) -> Vec<Transaction> {
        let mut e = new_reads(0x4127, 0x0000);
        e.extend_from_slice(rest);
        e
    }

    /// 2 mΩ shunt, 1 mA per bit: CAL = 2560.
    fn cal_1ma() -> Calibration {
        Calibration::from_current_lsb(2_000, 1_000_000).unwrap()
    }

    /// Runs a future whose I/O completes at once.
    #[cfg(feature = "async")]
    fn block_on<F: core::future::Future>(future: F) -> F::Output {
        use core::task::{Context, Poll, Waker};
        use std::sync::Arc;
        use std::task::Wake;

        struct Noop;
        impl Wake for Noop {
            fn wake(self: Arc<Self>) {}
        }

        let waker = Waker::from(Arc::new(Noop));
        let mut cx = Context::from_waker(&waker);
        let mut future = core::pin::pin!(future);
        match future.as_mut().poll(&mut cx) {
            Poll::Ready(output) => output,
            Poll::Pending => panic!("the mocks never wait"),
        }
    }

    // Each case is written once as async code, and run through both drivers.
    #[maybe_async_cfg2::maybe(
        sync(
            feature = "sync",
            self = "sync_cases",
            idents(AsyncINA230(sync = "INA230"))
        ),
        async(feature = "async", self = "async_cases")
    )]
    mod cases {
        use super::*;

        pub async fn new_reads_the_configuration_and_alert_settings() {
            let e = new_reads(0x4A5B, 0x8403);
            let ina230 = AsyncINA230::new(Mock::new(&e)).await.unwrap();
            assert_eq!(ina230.config, Config::from_bits(0x4A5B));
            assert_eq!(
                ina230.alert_config(),
                AlertConfig {
                    function: Some(AlertFunction::ShuntOverVoltage),
                    conversion_ready: true,
                    polarity: AlertPolarity::ActiveHigh,
                    latch: true,
                }
            );
            assert_eq!(ina230.calibration(), None);
            ina230.release().done();
        }

        pub async fn with_address_talks_to_that_address() {
            let address = address(AddressPin::Scl, AddressPin::Vs);
            let e = [
                Transaction::write_read(address, vec![0x00], vec![0x41, 0x27]),
                Transaction::write_read(address, vec![0x06], vec![0x00, 0x00]),
                Transaction::write_read(address, vec![0xFF], vec![0x32, 0x33]),
            ];
            let mut ina230 = AsyncINA230::with_address(Mock::new(&e), address)
                .await
                .unwrap();
            assert_eq!(ina230.die_id().await.unwrap(), 0x3233);
            ina230.release().done();
        }

        pub async fn new_fails_on_a_bus_error() {
            let e = [Transaction::write_read(A, vec![0x00], vec![0x00, 0x00])
                .with_error(ErrorKind::Other)];
            let mut mock = Mock::new(&e);
            let result = AsyncINA230::new(mock.clone()).await;
            assert!(matches!(result, Err(Error::I2c(ErrorKind::Other))));
            mock.done();
        }

        pub async fn reset_restores_the_power_on_state() {
            let e = new_reads(0x4A5B, 0x8403);
            let e = [e, vec![write(0x05, 2560), write(0x00, 0x8000)]].concat();
            let mut ina230 = AsyncINA230::new(Mock::new(&e)).await.unwrap();
            ina230.set_calibration(cal_1ma()).await.unwrap();
            ina230.reset().await.unwrap();
            assert_eq!(ina230.config, Config::default());
            assert_eq!(ina230.alert_config(), AlertConfig::default());
            assert_eq!(ina230.calibration(), None);
            ina230.release().done();
        }

        pub async fn config_reads_the_configuration_register() {
            let e = por_then(&[read(0x00, 0x4FAD)]);
            let mut ina230 = AsyncINA230::new(Mock::new(&e)).await.unwrap();
            let config = ina230.config().await.unwrap();
            assert_eq!(
                config,
                Config {
                    averaging: Averaging::Avg1024,
                    bus_conversion_time: ConversionTime::Us4156,
                    shunt_conversion_time: ConversionTime::Us2116,
                    mode: Mode::ShuntContinuous,
                }
            );
            assert_eq!(ina230.config, config);
            ina230.release().done();
        }

        pub async fn configuration_setters_change_one_field() {
            let e = por_then(&[
                write(0x00, 0x4527),
                write(0x00, 0x44E7),
                write(0x00, 0x44D7),
                write(0x00, 0x44D5),
                write(0x00, 0x4025),
                write(0x00, 0x4005),
            ]);
            let mut ina230 = AsyncINA230::new(Mock::new(&e)).await.unwrap();
            ina230.set_averaging(Averaging::Avg16).await.unwrap();
            ina230
                .set_bus_conversion_time(ConversionTime::Us588)
                .await
                .unwrap();
            ina230
                .set_shunt_conversion_time(ConversionTime::Us332)
                .await
                .unwrap()
                .set_mode(Mode::ShuntContinuous)
                .await
                .unwrap();
            ina230
                .set_config(Config {
                    averaging: Averaging::Avg1,
                    bus_conversion_time: ConversionTime::Us140,
                    shunt_conversion_time: ConversionTime::Us1100,
                    mode: Mode::ShuntContinuous,
                })
                .await
                .unwrap();
            ina230
                .set_shunt_conversion_time(ConversionTime::Us140)
                .await
                .unwrap();
            ina230.release().done();
        }

        pub async fn power_down_and_back() {
            let e = por_then(&[write(0x00, 0x4120), write(0x00, 0x4127)]);
            let mut ina230 = AsyncINA230::new(Mock::new(&e)).await.unwrap();
            ina230.power_down().await.unwrap();
            assert_eq!(ina230.config.mode, Mode::PowerDown);
            ina230.set_mode(Mode::ShuntBusContinuous).await.unwrap();
            ina230.release().done();
        }

        pub async fn trigger_writes_the_configuration_again() {
            let e = por_then(&[write(0x00, 0x4123), write(0x00, 0x4123)]);
            let mut ina230 = AsyncINA230::new(Mock::new(&e)).await.unwrap();
            ina230.set_mode(Mode::ShuntBusTriggered).await.unwrap();
            ina230.trigger().await.unwrap();
            ina230.release().done();
        }

        pub async fn shunt_voltage_is_signed() {
            let e = por_then(&[
                read(0x01, 0x1F40),
                read(0x01, 0x1F40),
                read(0x01, 0x1F40),
                read(0x01, 0x8300),
                read(0x01, 0x8300),
                read(0x01, 0xFFFF),
            ]);
            let mut ina230 = AsyncINA230::new(Mock::new(&e)).await.unwrap();
            assert_eq!(ina230.shunt_voltage_raw().await.unwrap(), 8000);
            assert_eq!(ina230.shunt_voltage_nv().await.unwrap(), 20_000_000);
            assert_eq!(ina230.shunt_voltage_uv().await.unwrap(), 20_000);
            assert_eq!(ina230.shunt_voltage_raw().await.unwrap(), -32000);
            assert_eq!(ina230.shunt_voltage_nv().await.unwrap(), -80_000_000);
            assert_eq!(ina230.shunt_voltage_uv().await.unwrap(), -2);
            ina230.release().done();
        }

        pub async fn bus_voltage_is_unsigned() {
            let e = por_then(&[
                read(0x02, 0x2570),
                read(0x02, 0x2570),
                read(0x02, 0x2570),
                read(0x02, 0x7FFF),
            ]);
            let mut ina230 = AsyncINA230::new(Mock::new(&e)).await.unwrap();
            assert_eq!(ina230.bus_voltage_raw().await.unwrap(), 9584);
            assert_eq!(ina230.bus_voltage_uv().await.unwrap(), 11_980_000);
            assert_eq!(ina230.bus_voltage_mv().await.unwrap(), 11_980);
            assert_eq!(ina230.bus_voltage_mv().await.unwrap(), 40_958);
            ina230.release().done();
        }

        pub async fn current_and_power_need_a_calibration() {
            let e = por_then(&[read(0x04, 0x0000), read(0x03, 0x0000)]);
            let mut ina230 = AsyncINA230::new(Mock::new(&e)).await.unwrap();
            let result = ina230.current_ua().await;
            assert!(matches!(result, Err(Error::NotCalibrated)));
            let result = ina230.current_ma().await;
            assert!(matches!(result, Err(Error::NotCalibrated)));
            let result = ina230.power_uw().await;
            assert!(matches!(result, Err(Error::NotCalibrated)));
            let result = ina230.power_mw().await;
            assert!(matches!(result, Err(Error::NotCalibrated)));
            let result = ina230.set_power_over_limit_alert(1_000).await;
            assert!(matches!(result, Err(Error::NotCalibrated)));
            let result = ina230.set_current_over_limit_alert(1_000).await;
            assert!(matches!(result, Err(Error::NotCalibrated)));
            let result = ina230.set_current_under_limit_alert(1_000).await;
            assert!(matches!(result, Err(Error::NotCalibrated)));
            assert_eq!(ina230.current_raw().await.unwrap(), 0);
            assert_eq!(ina230.power_raw().await.unwrap(), 0);
            ina230.release().done();
        }

        pub async fn calibrated_current_and_power() {
            let e = por_then(&[
                write(0x05, 0x0A00),
                read(0x05, 0x0A00),
                read(0x04, 0x2710),
                read(0x04, 0x2710),
                read(0x04, 0x2710),
                read(0x04, 0xD8F0),
                read(0x03, 0x12B8),
                read(0x03, 0x12B8),
                read(0x03, 0x12B8),
            ]);
            let mut ina230 = AsyncINA230::new(Mock::new(&e)).await.unwrap();
            ina230.set_calibration(cal_1ma()).await.unwrap();
            assert_eq!(ina230.calibration(), Some(cal_1ma()));
            assert_eq!(ina230.calibration_register().await.unwrap(), 2560);
            assert_eq!(ina230.current_raw().await.unwrap(), 10_000);
            assert_eq!(ina230.current_ua().await.unwrap(), 10_000_000);
            assert_eq!(ina230.current_ma().await.unwrap(), 10_000);
            assert_eq!(ina230.current_ma().await.unwrap(), -10_000);
            assert_eq!(ina230.power_raw().await.unwrap(), 4792);
            assert_eq!(ina230.power_uw().await.unwrap(), 119_800_000);
            assert_eq!(ina230.power_mw().await.unwrap(), 119_800);
            ina230.release().done();
        }

        pub async fn flags_decode_and_refresh_the_alert_settings() {
            let e = por_then(&[read(0x06, 0x101C), read(0x06, 0x0008), read(0x06, 0x0000)]);
            let mut ina230 = AsyncINA230::new(Mock::new(&e)).await.unwrap();
            assert_eq!(
                ina230.flags().await.unwrap(),
                Flags {
                    alert_function: true,
                    conversion_ready: true,
                    math_overflow: true,
                }
            );
            assert_eq!(
                ina230.alert_config().function,
                Some(AlertFunction::BusUnderVoltage)
            );
            assert!(ina230.conversion_ready().await.unwrap());
            assert!(!ina230.conversion_ready().await.unwrap());
            ina230.release().done();
        }

        pub async fn wait_conversion_polls_after_the_conversion_time() {
            // Shunt and bus at 1.1 ms, no averaging: 2.2 ms typical, 2.42 ms at most.
            let e = por_then(&[read(0x06, 0x0000), read(0x06, 0x0008)]);
            let mut ina230 = AsyncINA230::new(Mock::new(&e)).await.unwrap();
            let mut delay = CheckedDelay::new(&[Delay::delay_us(2_200), Delay::delay_us(55)]);
            let flags = ina230.wait_conversion(&mut delay).await.unwrap();
            assert!(flags.conversion_ready);
            delay.done();
            ina230.release().done();
        }

        pub async fn wait_conversion_times_out() {
            // Shunt only at 140 µs, 4 averages: 560 µs typical, 616 µs at most.
            let e = por_then(&[
                write(0x00, 0x4201),
                read(0x06, 0x0000),
                read(0x06, 0x0000),
                read(0x06, 0x0000),
                read(0x06, 0x0000),
            ]);
            let mut ina230 = AsyncINA230::new(Mock::new(&e)).await.unwrap();
            ina230
                .set_config(Config {
                    averaging: Averaging::Avg4,
                    bus_conversion_time: ConversionTime::Us140,
                    shunt_conversion_time: ConversionTime::Us140,
                    mode: Mode::ShuntTriggered,
                })
                .await
                .unwrap();
            let mut delay = CheckedDelay::new(&[
                Delay::delay_us(560),
                Delay::delay_us(25),
                Delay::delay_us(25),
                Delay::delay_us(25),
            ]);
            let result = ina230.wait_conversion(&mut delay).await;
            assert!(matches!(result, Err(Error::Timeout)));
            delay.done();
            ina230.release().done();
        }

        pub async fn wait_conversion_refuses_power_down() {
            let e = por_then(&[write(0x00, 0x4120)]);
            let mut ina230 = AsyncINA230::new(Mock::new(&e)).await.unwrap();
            ina230.power_down().await.unwrap();
            let mut delay = CheckedDelay::new(&[]);
            let result = ina230.wait_conversion(&mut delay).await;
            assert!(matches!(result, Err(Error::InvalidValue)));
            delay.done();
            ina230.release().done();
        }

        pub async fn alert_settings_keep_the_other_fields() {
            let e = por_then(&[
                write(0x06, 0x2000),
                write(0x06, 0x2400),
                write(0x06, 0x2402),
                write(0x06, 0x2403),
                write(0x06, 0x0403),
                write(0x06, 0x0000),
            ]);
            let mut ina230 = AsyncINA230::new(Mock::new(&e)).await.unwrap();
            ina230
                .set_alert_function(Some(AlertFunction::BusOverVoltage))
                .await
                .unwrap()
                .set_conversion_ready_alert(true)
                .await
                .unwrap()
                .set_alert_polarity(AlertPolarity::ActiveHigh)
                .await
                .unwrap()
                .set_alert_latch(true)
                .await
                .unwrap()
                .set_alert_function(None)
                .await
                .unwrap();
            ina230
                .set_alert_config(AlertConfig::default())
                .await
                .unwrap();
            assert_eq!(ina230.alert_config(), AlertConfig::default());
            ina230.release().done();
        }

        pub async fn alert_limit_raw() {
            let e = por_then(&[write(0x07, 0x1234), read(0x07, 0x1234)]);
            let mut ina230 = AsyncINA230::new(Mock::new(&e)).await.unwrap();
            ina230.set_alert_limit_raw(0x1234).await.unwrap();
            assert_eq!(ina230.alert_limit_raw().await.unwrap(), 0x1234);
            ina230.release().done();
        }

        pub async fn shunt_voltage_alerts() {
            // 80 mV over-limit; -10 mV (rounded toward zero from -10.0012 mV) under-limit.
            let e = por_then(&[
                write(0x07, 0x7D00),
                write(0x06, 0x8000),
                write(0x07, 0xF060),
                write(0x06, 0x4000),
            ]);
            let mut ina230 = AsyncINA230::new(Mock::new(&e)).await.unwrap();
            ina230
                .set_shunt_over_voltage_alert(80_000_000)
                .await
                .unwrap();
            ina230
                .set_shunt_under_voltage_alert(-10_001_200)
                .await
                .unwrap();
            let result = ina230.set_shunt_over_voltage_alert(81_920_000).await;
            assert!(matches!(result, Err(Error::InvalidValue)));
            let result = ina230.set_shunt_under_voltage_alert(-81_922_500).await;
            assert!(matches!(result, Err(Error::InvalidValue)));
            ina230.release().done();
        }

        pub async fn bus_voltage_alerts() {
            // 13.2 V over-limit, 10.800999 V under-limit rounded down to 10.8 V.
            let e = por_then(&[
                write(0x07, 10_560),
                write(0x06, 0x2000),
                write(0x07, 8_640),
                write(0x06, 0x1000),
            ]);
            let mut ina230 = AsyncINA230::new(Mock::new(&e)).await.unwrap();
            ina230.set_bus_over_voltage_alert(13_200_000).await.unwrap();
            ina230
                .set_bus_under_voltage_alert(10_800_999)
                .await
                .unwrap();
            let result = ina230.set_bus_over_voltage_alert(40_960_000).await;
            assert!(matches!(result, Err(Error::InvalidValue)));
            ina230.release().done();
        }

        pub async fn power_alert() {
            // 100 W with 25 mW per bit.
            let e = por_then(&[write(0x05, 2560), write(0x07, 4000), write(0x06, 0x0800)]);
            let mut ina230 = AsyncINA230::new(Mock::new(&e)).await.unwrap();
            ina230.set_calibration(cal_1ma()).await.unwrap();
            ina230
                .set_power_over_limit_alert(100_000_000)
                .await
                .unwrap();
            let result = ina230.set_power_over_limit_alert(1_638_400_000).await;
            assert!(matches!(result, Err(Error::InvalidValue)));
            ina230.release().done();
        }

        pub async fn current_alerts() {
            // 40 A through 2 mΩ is 80 mV; -5 A is -10 mV.
            let e = por_then(&[
                write(0x05, 2560),
                write(0x07, 0x7D00),
                write(0x06, 0x8000),
                write(0x07, 0xF060),
                write(0x06, 0x4000),
            ]);
            let mut ina230 = AsyncINA230::new(Mock::new(&e)).await.unwrap();
            ina230.set_calibration(cal_1ma()).await.unwrap();
            ina230
                .set_current_over_limit_alert(40_000_000)
                .await
                .unwrap();
            ina230
                .set_current_under_limit_alert(-5_000_000)
                .await
                .unwrap();
            let result = ina230.set_current_over_limit_alert(41_000_000).await;
            assert!(matches!(result, Err(Error::InvalidValue)));
            ina230.release().done();
        }

        pub async fn alert_response_gives_the_alerting_address() {
            let e = por_then(&[
                Transaction::read(ALERT_RESPONSE_ADDRESS, vec![0x9A]),
                Transaction::read(ALERT_RESPONSE_ADDRESS, vec![0x00])
                    .with_error(ErrorKind::NoAcknowledge(NoAcknowledgeSource::Address)),
                Transaction::read(ALERT_RESPONSE_ADDRESS, vec![0x00])
                    .with_error(ErrorKind::ArbitrationLoss),
            ]);
            let mut ina230 = AsyncINA230::new(Mock::new(&e)).await.unwrap();
            assert_eq!(ina230.alert_response().await.unwrap(), Some(0x4D));
            assert_eq!(ina230.alert_response().await.unwrap(), None);
            let result = ina230.alert_response().await;
            assert!(matches!(
                result,
                Err(Error::I2c(ErrorKind::ArbitrationLoss))
            ));
            ina230.release().done();
        }

        pub async fn die_id() {
            let e = por_then(&[read(0xFF, 0x2300)]);
            let mut ina230 = AsyncINA230::new(Mock::new(&e)).await.unwrap();
            assert_eq!(ina230.die_id().await.unwrap(), 0x2300);
            ina230.release().done();
        }
    }

    /// One `#[test]` per driver for each case.
    macro_rules! cases {
        ($($case:ident),* $(,)?) => {
            $(
                mod $case {
                    #[cfg(feature = "sync")]
                    #[test]
                    fn sync() {
                        super::sync_cases::$case();
                    }

                    #[cfg(feature = "async")]
                    #[test]
                    fn r#async() {
                        super::block_on(super::async_cases::$case());
                    }
                }
            )*
        };
    }

    cases!(
        new_reads_the_configuration_and_alert_settings,
        with_address_talks_to_that_address,
        new_fails_on_a_bus_error,
        reset_restores_the_power_on_state,
        config_reads_the_configuration_register,
        configuration_setters_change_one_field,
        power_down_and_back,
        trigger_writes_the_configuration_again,
        shunt_voltage_is_signed,
        bus_voltage_is_unsigned,
        current_and_power_need_a_calibration,
        calibrated_current_and_power,
        flags_decode_and_refresh_the_alert_settings,
        wait_conversion_polls_after_the_conversion_time,
        wait_conversion_times_out,
        wait_conversion_refuses_power_down,
        alert_settings_keep_the_other_fields,
        alert_limit_raw,
        shunt_voltage_alerts,
        bus_voltage_alerts,
        power_alert,
        current_alerts,
        alert_response_gives_the_alerting_address,
        die_id,
    );

    #[test]
    fn addresses_follow_the_pins() {
        use AddressPin::*;
        let pins = [Gnd, Vs, Sda, Scl];
        let mut expected = 0x40;
        for a1 in pins {
            for a0 in pins {
                assert_eq!(address(a1, a0), expected);
                expected += 1;
            }
        }
    }

    #[test]
    fn config_bits_round_trip() {
        assert_eq!(Config::default().bits(), 0x4127);
        assert_eq!(Config::from_bits(0x4127), Config::default());
        for bits in 0..=0x0FFF_u16 {
            let config = Config::from_bits(bits | CONFIG_D14);
            if bits & 0b111 == 0b100 {
                assert_eq!(config.mode, Mode::PowerDown);
                assert_eq!(config.bits(), CONFIG_D14 | (bits & !0b111));
            } else {
                assert_eq!(config.bits(), bits | CONFIG_D14);
            }
        }
    }

    #[test]
    fn modes() {
        assert!(Mode::ShuntBusTriggered.is_triggered());
        assert!(!Mode::ShuntBusTriggered.is_continuous());
        assert!(Mode::BusContinuous.is_continuous());
        assert!(!Mode::BusContinuous.measures_shunt());
        assert!(Mode::BusContinuous.measures_bus());
        assert!(!Mode::PowerDown.is_triggered());
        assert!(!Mode::PowerDown.is_continuous());
    }

    #[test]
    fn conversion_times() {
        let mut config = Config {
            averaging: Averaging::Avg4,
            bus_conversion_time: ConversionTime::Us588,
            shunt_conversion_time: ConversionTime::Us588,
            mode: Mode::ShuntBusContinuous,
        };
        assert_eq!(config.conversion_time_us(), 4_704);
        assert_eq!(config.max_conversion_time_us(), 5_168);
        config.averaging = Averaging::Avg1;
        config.shunt_conversion_time = ConversionTime::Us4156;
        assert_eq!(config.conversion_time_us(), 4_744);
        config.mode = Mode::BusTriggered;
        assert_eq!(config.conversion_time_us(), 588);
        config.mode = Mode::PowerDown;
        assert_eq!(config.conversion_time_us(), 0);
        config = Config {
            averaging: Averaging::Avg1024,
            bus_conversion_time: ConversionTime::Us8244,
            shunt_conversion_time: ConversionTime::Us8244,
            mode: Mode::ShuntBusTriggered,
        };
        assert_eq!(config.max_conversion_time_us(), 18_571_264);
    }

    #[test]
    fn alert_config_bits() {
        let alert = AlertConfig {
            function: Some(AlertFunction::PowerOverLimit),
            conversion_ready: true,
            polarity: AlertPolarity::ActiveHigh,
            latch: false,
        };
        assert_eq!(alert.bits(), 0x0C02);
        assert_eq!(AlertConfig::from_bits(0x0C02), alert);
        // The most significant function bit wins, flags are ignored.
        assert_eq!(
            AlertConfig::from_bits(0xC01D).function,
            Some(AlertFunction::ShuntOverVoltage)
        );
        assert_eq!(AlertConfig::from_bits(0x001D).bits(), 0x0001);
    }

    #[test]
    fn calibration_of_the_worked_example() {
        // 10 A through 2 mΩ at 12 V: Shunt 8000, Bus 9584, CAL 2560, Current 10000, Power 4792.
        let cal = cal_1ma();
        assert_eq!(cal.register(), 2560);
        assert_eq!(cal.current_lsb_na(), 1_000_000);
        assert_eq!(cal.power_lsb_nw(), 25_000_000);
        let current = 8000 * i64::from(cal.register()) / CURRENT_DIVISOR;
        assert_eq!(current, 10_000);
        assert_eq!(cal.shunt_raw_for_current(10_000_000), Some(8000));
        assert_eq!(cal.current_ua(10_000), 10_000_000);
        assert_eq!(
            cal.power_uw((10_000_u32 * 9584 / 20_000) as u16),
            119_800_000
        );
    }

    #[test]
    fn calibration_from_the_maximum_current() {
        // 15 A at most through 2 mΩ: 457.7 µA per bit.
        let cal = Calibration::from_max_current(2_000, 15_000_000).unwrap();
        assert_eq!(cal.current_lsb_na(), 457_764);
        assert_eq!(cal.register(), 5592);
        // 1 mA at most: 30.52 nA rounded up.
        let cal = Calibration::from_max_current(10_000_000, 1_000).unwrap();
        assert_eq!(cal.current_lsb_na(), 31);
        assert_eq!(cal.register(), 16_516);
    }

    #[test]
    fn calibration_limits() {
        assert_eq!(Calibration::from_current_lsb(0, 1_000), None);
        assert_eq!(Calibration::from_current_lsb(2_000, 0), None);
        assert_eq!(Calibration::from_max_current(2_000, 0), None);
        // 100 µΩ and 30.5 µA per bit would need a CAL above 0x7FFF.
        assert_eq!(Calibration::from_max_current(100, 1_000_000), None);
        // A CAL below 1.
        assert_eq!(
            Calibration::from_current_lsb(4_000_000_000, 4_000_000),
            None
        );
        // Largest CAL.
        let cal = Calibration::from_current_lsb(1_000, 156_251).unwrap();
        assert_eq!(cal.register(), 0x7FFF);
        assert_eq!(Calibration::from_current_lsb(1_000, 156_250), None);
        assert_eq!(Calibration::from_register(0, 1), None);
        assert_eq!(Calibration::from_register(0x8000, 1), None);
        assert_eq!(Calibration::from_register(1, 0), None);
        assert_eq!(
            Calibration::from_register(0x0A00, 1_000_000),
            Some(cal_1ma())
        );
    }

    #[test]
    fn calibration_correction() {
        let cal = cal_1ma();
        assert_eq!(
            cal.corrected(10_000_000, 10_100_000).map(|c| c.register()),
            Some(2534)
        );
        assert_eq!(
            cal.corrected(-10_000_000, -9_900_000).map(|c| c.register()),
            Some(2585)
        );
        assert_eq!(cal.corrected(10_000_000, 0), None);
        assert_eq!(cal.corrected(10_000_000, -10_000_000), None);
        assert_eq!(cal.corrected(130_000_000, 10_000_000), None);
    }

    #[test]
    fn conversions_saturate() {
        let cal = Calibration::from_register(1, u32::MAX).unwrap();
        assert_eq!(cal.current_ua(i16::MAX), i32::MAX);
        assert_eq!(cal.current_ua(i16::MIN), i32::MIN);
        assert_eq!(cal.power_uw(u16::MAX), u32::MAX);
        assert_eq!(cal.power_mw(u16::MAX), u32::MAX);
        let cal = cal_1ma();
        assert_eq!(cal.current_ua(-1), -1_000);
        assert_eq!(cal.current_ma(i16::MIN), -32_768);
        assert_eq!(cal.power_mw(u16::MAX), 1_638_375);
    }

    #[test]
    fn limits_round_toward_zero() {
        assert_eq!(shunt_raw_for(2_499), Some(0));
        assert_eq!(shunt_raw_for(-2_499), Some(0));
        assert_eq!(shunt_raw_for(-81_920_000), Some(i16::MIN));
        assert_eq!(shunt_raw_for(81_917_500), Some(i16::MAX));
        assert_eq!(bus_raw_for(1_249), Some(0));
        assert_eq!(bus_raw_for(40_958_750), Some(0x7FFF));
        assert_eq!(bus_raw_for(40_960_000), None);
        let cal = cal_1ma();
        assert_eq!(cal.power_raw_for(24_999), Some(0));
        assert_eq!(cal.power_raw_for(1_638_375_000), Some(u16::MAX));
        assert_eq!(cal.shunt_raw_for_current(-40_960_000), Some(i16::MIN));
    }
}
