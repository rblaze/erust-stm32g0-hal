//! Integrated Interchip Sound (`I2S1` on `SPI1`, and `I2S2` on `SPI2` for `stm32g0b1`) driver.
//!
//! Supports half-duplex Master and Slave `TX` / `RX` across Philips `I2S`, MSB/LSB-justified,
//! and `PCM` short/long frame standards, with blocking and 16-bit `DMA` ([`dma::TxTarget`] /
//! [`dma::RxTarget`]) transfers over `i16` and `u16` sample buffers.
//!
//! # `SPI_DR` Framing for 24-Bit and 32-Bit Audio
//!
//! Hardware always accesses `SPIx_DR` as 16-bit half-words in `I2S` mode (RM0444 §35.7.2):
//! - [`DataFormat::Data16Channel16`] and [`DataFormat::Data16Channel32`] transfer **one**
//!   half-word per channel slot (`2` half-words per stereo frame, `1` per `PCM` frame; hardware
//!   automatically zero-pads the trailing 16 bits in `Data16Channel32`).
//! - [`DataFormat::Data24Channel32`] and [`DataFormat::Data32Channel32`] transfer **two**
//!   half-words per channel slot in **`[MSW, LSW]` order** (`4` half-words per stereo frame,
//!   `2` per `PCM` frame), which differs from native little-endian `i32` word layout in RAM.
//!
//! # Stereo Framing Scope
//!
//! STM32G0 `I2S` has no hardware mono-duplication bit in stereo modes (RM0444 §35.7.5 requires
//! both Left and Right slots per frame). The HAL performs no audio format conversion; callers
//! playing mono assets to a stereo `I2S` sink either store interleaved stereo frames or
//! duplicate samples in application code.
//!
//! # `DMA` Teardown
//!
//! Because `SPI_SR.BSY` stays asserted while `I2SE = 1` in Master `TX` mode (RM0444 §35.7.7),
//! `I2sTx` leaves `wait_tx_idle` as a no-op. After [`crate::dma::Transfer::wait`] returns, call
//! [`I2sTx::disable`] to drain the final slot and stop `CK`/`WS`.

use core::marker::PhantomData;

pub use crate::pac::spi1::i2scfgr::CKPOL as ClockPolarity;
pub use crate::pac::spi1::sr::CHSIDE as ChannelSide;
pub use crate::rcc::i2s::I2sClock;
use fugit::HertzU32;
use thiserror::Error;

use crate::dma::transfer::sealed as transfer_sealed;
use crate::dma::{self, Request};
#[cfg(feature = "stm32g0b1")]
use crate::gpio::gpioa::{PA0, PA3, PA8, PA9, PA10};
use crate::gpio::gpioa::{PA1, PA2, PA4, PA5, PA6, PA7, PA11, PA12, PA15};
use crate::gpio::gpiob::{PB0, PB3, PB4, PB5};
#[cfg(feature = "stm32g0b1")]
use crate::gpio::gpiob::{PB2, PB6, PB7, PB8, PB9, PB10, PB11, PB12, PB13, PB14, PB15};
#[cfg(feature = "stm32g0b1")]
use crate::gpio::gpioc::{PC2, PC3};
#[cfg(feature = "stm32g0b1")]
use crate::gpio::gpiod::{PD0, PD1, PD3, PD4};
use crate::gpio::gpiod::{PD5, PD6, PD8, PD9};
#[cfg(feature = "stm32g0b1")]
use crate::gpio::gpioe::{PE12, PE13, PE14, PE15};
use crate::gpio::{AltFunction, Pull, Speed};
use crate::pac::SPI1;
#[cfg(feature = "stm32g0b1")]
use crate::pac::SPI2;
use crate::rcc::Rcc;

/// Type tag for `I2S` transmitter direction (`MasterTx` / `SlaveTx`).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Tx;

/// Type tag for `I2S` receiver direction (`MasterRx` / `SlaveRx`).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Rx;

/// Alias for an `I2S` transmitter driver.
pub type I2sTx<I2S> = I2s<I2S, Tx>;

/// Alias for an `I2S` receiver driver.
pub type I2sRx<I2S> = I2s<I2S, Rx>;

/// Serial audio bus protocol standard (`SPI_I2SCFGR.{I2SSTD, PCMSYNC}`).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, Default)]
pub enum Standard {
    /// Standard Philips `I2S` (`WS` transitions 1 bit-clock before MSB; `WS = 0` is Left).
    #[default]
    Philips,
    /// MSB-justified / Left-justified (`WS` transitions simultaneously with MSB; `WS = 1` is Left).
    MsbJustified,
    /// LSB-justified / Right-justified (`WS = 1` is Left).
    LsbJustified,
    /// Single-slot `PCM` with 1-bit-clock short frame synchronization pulse on `WS`.
    PcmShort,
    /// Single-slot `PCM` with 13-bit-clock long frame synchronization pulse on `WS`.
    PcmLong,
}

impl Standard {
    /// Reports whether this standard is a single-slot `PCM` mode (`PcmShort` or `PcmLong`).
    #[must_use]
    pub const fn is_pcm(self) -> bool {
        matches!(self, Self::PcmShort | Self::PcmLong)
    }
}

/// Audio sample resolution and channel slot width (`SPI_I2SCFGR.{DATLEN, CHLEN}`).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, Default)]
pub enum DataFormat {
    /// 16-bit data packed in a 16-bit channel slot (`32 * f_S` `BCLK` in stereo, `1` `DR` write/slot).
    #[default]
    Data16Channel16,
    /// 16-bit data zero-padded by hardware into a 32-bit channel slot (`64 * f_S` `BCLK` in stereo,
    /// still **`1`** `DR` write/slot, RM0444 §35.7.2).
    Data16Channel32,
    /// 24-bit data in a 32-bit channel slot (`2` `DR` writes/slot in `[MSW, LSW]` order).
    Data24Channel32,
    /// 32-bit data in a 32-bit channel slot (`2` `DR` writes/slot in `[MSW, LSW]` order).
    Data32Channel32,
}

impl DataFormat {
    const fn is_32bit_channel(self) -> bool {
        !matches!(self, Self::Data16Channel16)
    }

    const fn slot_bits(self) -> u32 {
        if self.is_32bit_channel() { 32 } else { 16 }
    }

    /// Returns the number of 16-bit `SPI_DR` accesses per single channel slot (`1` or `2`).
    #[must_use]
    pub const fn slot_halfwords(self) -> usize {
        match self {
            Self::Data16Channel16 | Self::Data16Channel32 => 1,
            Self::Data24Channel32 | Self::Data32Channel32 => 2,
        }
    }

    /// Returns the number of 16-bit `SPI_DR` accesses per complete audio sample frame (`f_S`):
    /// - `Data16Channel16 | Data16Channel32`: `2` in stereo `I2S`/justified modes, `1` in `PCM`.
    /// - `Data24Channel32 | Data32Channel32`: `4` in stereo `I2S`/justified modes, `2` in `PCM`.
    #[must_use]
    pub const fn frame_halfwords(self, standard: Standard) -> usize {
        let per_slot = self.slot_halfwords();
        if standard.is_pcm() {
            per_slot
        } else {
            2 * per_slot
        }
    }
}

/// Master `I2S` linear prescaler specification (`SPI_I2SPR.{I2SDIV, ODD}`).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Prescaler {
    /// Selects the closest achievable divider (`2 * I2SDIV + ODD` in `4..=511`) to the target
    /// audio sample rate `f_S`.
    SampleRate(HertzU32),
    /// Selects the closest divider to `rate` and rejects configurations whose prescaler
    /// division error exceeds `max_error_ppm` (`10_000 ppm = 1.0%`; note oscillator tolerance
    /// such as `HSI16` `±1%` is separate from divider error).
    SampleRateWithin { rate: HertzU32, max_error_ppm: u32 },
    /// Programs `I2SDIV = div` (`2..=255`) and `ODD = odd` directly (RM0444 §35.9.9 forbids `div < 2`).
    Manual { div: u8, odd: bool },
}

/// Master-mode `I2S` configuration.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct MasterConfig {
    pub clock: I2sClock,
    pub prescaler: Prescaler,
    pub standard: Standard,
    pub data_format: DataFormat,
    pub clock_polarity: ClockPolarity,
}

impl MasterConfig {
    /// Creates a Master `I2S` configuration (`Philips`, `Data16Channel16`, `ClockPolarity::IdleLow`).
    #[must_use]
    pub const fn new(clock: I2sClock, prescaler: Prescaler) -> Self {
        Self {
            clock,
            prescaler,
            standard: Standard::Philips,
            data_format: DataFormat::Data16Channel16,
            clock_polarity: ClockPolarity::IdleLow,
        }
    }

    #[must_use]
    pub const fn standard(mut self, standard: Standard) -> Self {
        self.standard = standard;
        self
    }

    #[must_use]
    pub const fn data_format(mut self, data_format: DataFormat) -> Self {
        self.data_format = data_format;
        self
    }

    #[must_use]
    pub const fn clock_polarity(mut self, clock_polarity: ClockPolarity) -> Self {
        self.clock_polarity = clock_polarity;
        self
    }
}

/// Slave-mode `I2S` configuration.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct SlaveConfig {
    pub standard: Standard,
    pub data_format: DataFormat,
    pub clock_polarity: ClockPolarity,
    pub async_start: bool,
}

impl Default for SlaveConfig {
    fn default() -> Self {
        Self::new()
    }
}

impl SlaveConfig {
    /// Creates a Slave `I2S` configuration (`Philips`, `Data16Channel16`, `IdleLow`, `async_start = false`).
    #[must_use]
    pub const fn new() -> Self {
        Self {
            standard: Standard::Philips,
            data_format: DataFormat::Data16Channel16,
            clock_polarity: ClockPolarity::IdleLow,
            async_start: false,
        }
    }

    #[must_use]
    pub const fn standard(mut self, standard: Standard) -> Self {
        self.standard = standard;
        self
    }

    #[must_use]
    pub const fn data_format(mut self, data_format: DataFormat) -> Self {
        self.data_format = data_format;
        self
    }

    #[must_use]
    pub const fn clock_polarity(mut self, clock_polarity: ClockPolarity) -> Self {
        self.clock_polarity = clock_polarity;
        self
    }

    /// Controls `SPI_I2SCFGR.ASTRTEN` frame-sync detection in Slave mode (RM0444 §35.7.3).
    #[must_use]
    pub const fn async_start(mut self, async_start: bool) -> Self {
        self.async_start = async_start;
        self
    }
}

/// Errors returned when validating an `I2S` configuration during initialization.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Error)]
#[non_exhaustive]
pub enum ConfigError {
    #[error("requested I2S kernel clock source ({0:?}) is not enabled in RCC")]
    MissingKernelClock(I2sClock),
    #[error(
        "I2S kernel clock ({kernel_hz} Hz) must be >= APB PCLK ({pclk_hz} Hz) per RM0444 §35.7.4"
    )]
    KernelClockBelowPclk { kernel_hz: u32, pclk_hz: u32 },
    #[error("I2S prescaler divider must have I2SDIV >= 2 and non-zero sample rate")]
    InvalidPrescaler,
    #[error(
        "I2S achieved sample rate ({real_hz} Hz) exceeds tolerance from target ({target_hz} Hz)"
    )]
    SampleRateErrorTooLarge { target_hz: u32, real_hz: u32 },
}

impl core::hash::Hash for ConfigError {
    fn hash<H: core::hash::Hasher>(&self, state: &mut H) {
        core::mem::discriminant(self).hash(state);
        match *self {
            Self::MissingKernelClock(clock) => u8::from(clock).hash(state),
            Self::KernelClockBelowPclk { kernel_hz, pclk_hz } => {
                kernel_hz.hash(state);
                pclk_hz.hash(state);
            }
            Self::InvalidPrescaler => {}
            Self::SampleRateErrorTooLarge { target_hz, real_hz } => {
                target_hz.hash(state);
                real_hz.hash(state);
            }
        }
    }
}

/// Runtime `I2S` transfer error flags.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, Error)]
#[non_exhaustive]
pub enum Error {
    #[error("I2S receive overrun")]
    Overrun,
    /// Slave `TX` underrun (`SPI_SR.UDR`). Call `disable()` followed by `enable()` to
    /// resynchronize `CHSIDE` before resuming transmission (RM0444 §35.7.6, §35.7.8).
    #[error("I2S slave transmit underrun")]
    Underrun,
    #[error("I2S slave WS frame synchronization error")]
    FrameFormat,
}

/// `I2S` interrupt sources (`SPI_CR2.{TXEIE, RXNEIE, ERRIE}`).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub enum Event {
    TxEmpty,
    RxNotEmpty,
    Error,
}

pub(crate) mod sealed {
    use crate::dma::Request;
    use crate::dma::buffer::Word;
    use crate::pac::spi1;
    use crate::rcc::ResetEnable;
    use crate::rcc::i2s::I2sClockExt;

    pub trait Sample: Word {
        fn to_raw_u16(self) -> u16;
        fn from_raw_u16(raw: u16) -> Self;
    }

    impl Sample for u16 {
        #[inline(always)]
        fn to_raw_u16(self) -> u16 {
            self
        }
        #[inline(always)]
        fn from_raw_u16(raw: u16) -> Self {
            raw
        }
    }

    impl Sample for i16 {
        #[inline(always)]
        fn to_raw_u16(self) -> u16 {
            self as u16
        }
        #[inline(always)]
        fn from_raw_u16(raw: u16) -> Self {
            raw as i16
        }
    }

    pub trait Instance:
        core::ops::Deref<Target = spi1::RegisterBlock> + ResetEnable + I2sClockExt
    {
        const TX_REQUEST: Request;
        const RX_REQUEST: Request;
    }

    pub trait CkPin<I2S> {
        fn setup(&mut self);
    }

    pub trait WsPin<I2S> {
        fn setup(&mut self);
    }

    pub trait SdPin<I2S> {
        fn setup(&mut self);
    }

    pub trait MckPin<I2S> {
        const ENABLED: bool;
        fn setup(&mut self);
    }
}

/// Marker trait for 16-bit `I2S` `DMA` and blocking sample words (`i16` and `u16`).
pub trait Sample: sealed::Sample {}
impl Sample for u16 {}
impl Sample for i16 {}

/// Marker trait for `I2S`-capable peripheral instances (`SPI1`, and `SPI2` on `stm32g0b1`).
pub trait Instance: sealed::Instance {}

/// Marker trait for `I2Sx_CK` bit-clock pins.
pub trait CkPin<I2S>: sealed::CkPin<I2S> {}

/// Marker trait for `I2Sx_WS` word-select (`LRCLK` / frame-sync) pins.
pub trait WsPin<I2S>: sealed::WsPin<I2S> {}

/// Marker trait for `I2Sx_SD` serial-data pins.
pub trait SdPin<I2S>: sealed::SdPin<I2S> {}

/// Marker trait for `I2Sx_MCK` master-clock output pins (and [`NoMck`]).
pub trait MckPin<I2S>: sealed::MckPin<I2S> {}

/// Placeholder omitting the `I2Sx_MCK` master-clock output (`SPI_I2SPR.MCKOE = 0`).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, Default)]
pub struct NoMck;

impl<I2S> sealed::MckPin<I2S> for NoMck {
    const ENABLED: bool = false;
    fn setup(&mut self) {}
}
impl<I2S> MckPin<I2S> for NoMck {}

impl sealed::Instance for SPI1 {
    const TX_REQUEST: Request = Request::Spi1Tx;
    const RX_REQUEST: Request = Request::Spi1Rx;
}
impl Instance for SPI1 {}

#[cfg(feature = "stm32g0b1")]
impl sealed::Instance for SPI2 {
    const TX_REQUEST: Request = Request::Spi2Tx;
    const RX_REQUEST: Request = Request::Spi2Rx;
}
#[cfg(feature = "stm32g0b1")]
impl Instance for SPI2 {}

macro_rules! i2s_pins {
    ($I2S:ident, ck: [$(($ck_pin:ident, $ck_af:ident)),+ $(,)?], ws: [$(($ws_pin:ident, $ws_af:ident)),+ $(,)?], sd: [$(($sd_pin:ident, $sd_af:ident)),+ $(,)?], mck: [$(($mck_pin:ident, $mck_af:ident)),+ $(,)?]) => {
        $(
            impl<MODE> sealed::CkPin<$I2S> for $ck_pin<MODE> {
                fn setup(&mut self) {
                    self.setup_push_pull_af(
                        AltFunction::$ck_af,
                        Speed::VeryHighSpeed,
                        Pull::Floating,
                    );
                }
            }
            impl<MODE> CkPin<$I2S> for $ck_pin<MODE> {}
        )+
        $(
            impl<MODE> sealed::WsPin<$I2S> for $ws_pin<MODE> {
                fn setup(&mut self) {
                    self.setup_push_pull_af(
                        AltFunction::$ws_af,
                        Speed::VeryHighSpeed,
                        Pull::Floating,
                    );
                }
            }
            impl<MODE> WsPin<$I2S> for $ws_pin<MODE> {}
        )+
        $(
            impl<MODE> sealed::SdPin<$I2S> for $sd_pin<MODE> {
                fn setup(&mut self) {
                    self.setup_push_pull_af(
                        AltFunction::$sd_af,
                        Speed::VeryHighSpeed,
                        Pull::Floating,
                    );
                }
            }
            impl<MODE> SdPin<$I2S> for $sd_pin<MODE> {}
        )+
        $(
            impl<MODE> sealed::MckPin<$I2S> for $mck_pin<MODE> {
                const ENABLED: bool = true;
                fn setup(&mut self) {
                    self.setup_push_pull_af(
                        AltFunction::$mck_af,
                        Speed::VeryHighSpeed,
                        Pull::Floating,
                    );
                }
            }
            impl<MODE> MckPin<$I2S> for $mck_pin<MODE> {}
        )+
    };
}

// DS12232 Tables 13–16 (STM32G071) & DS13560 Tables 14–19 (STM32G0B1).
i2s_pins!(
    SPI1,
    ck: [(PA1, AF0), (PA5, AF0), (PB3, AF0), (PD8, AF1)],
    ws: [(PA4, AF0), (PA15, AF0), (PB0, AF0), (PD9, AF1)],
    sd: [(PA2, AF0), (PA7, AF0), (PA12, AF0), (PB5, AF0), (PD6, AF1)],
    mck: [(PA6, AF0), (PA11, AF0), (PB4, AF0), (PD5, AF1)]
);

#[cfg(feature = "stm32g0b1")]
i2s_pins!(
    SPI1,
    ck: [(PE13, AF0)],
    ws: [(PE12, AF0)],
    sd: [(PE15, AF0)],
    mck: [(PE14, AF0)]
);

#[cfg(feature = "stm32g0b1")]
i2s_pins!(
    SPI2,
    ck: [(PA0, AF0), (PB8, AF1), (PB10, AF5), (PB13, AF0), (PD1, AF1)],
    ws: [(PA8, AF1), (PB9, AF5), (PB12, AF0), (PD0, AF1)],
    sd: [(PA4, AF1), (PA10, AF0), (PB7, AF1), (PB11, AF0), (PB15, AF0), (PC3, AF1), (PD4, AF1)],
    mck: [(PA3, AF0), (PA9, AF4), (PB2, AF1), (PB6, AF4), (PB14, AF0), (PC2, AF1), (PD3, AF1)]
);

/// Returns the `f_I2SxCLK` per-frame multiplier `F` in `f_S = f_I2SxCLK / (F * (2 * I2SDIV + ODD))`
/// (RM0444 §35.7.4).
#[must_use]
const fn frame_clock_factor(standard: Standard, data_format: DataFormat, mck_enabled: bool) -> u64 {
    let chlen_mul = if data_format.is_32bit_channel() { 2 } else { 1 };
    if standard.is_pcm() {
        if mck_enabled { 128 } else { 16 * chlen_mul }
    } else if mck_enabled {
        256
    } else {
        32 * chlen_mul
    }
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
struct ResolvedPrescaler {
    div: u8,
    odd: bool,
    real_hz: u32,
}

/// Computes `(I2SDIV, ODD, real_hz)` using exact rational midpoint comparison across `4..=511`.
fn resolve_prescaler(
    kernel_clock: HertzU32,
    prescaler: Prescaler,
    standard: Standard,
    data_format: DataFormat,
    mck_enabled: bool,
) -> Result<ResolvedPrescaler, ConfigError> {
    let kernel_hz = u64::from(kernel_clock.to_Hz());
    let factor = frame_clock_factor(standard, data_format, mck_enabled);

    let (target_opt, div, odd) = match prescaler {
        Prescaler::Manual { div, odd } => {
            if div < 2 {
                return Err(ConfigError::InvalidPrescaler);
            }
            (None, div, odd)
        }
        Prescaler::SampleRate(rate) => {
            let target = rate.to_Hz();
            if target == 0 {
                return Err(ConfigError::InvalidPrescaler);
            }
            let (div, odd) = best_linear_divider(kernel_hz, factor, u64::from(target));
            (None, div, odd)
        }
        Prescaler::SampleRateWithin {
            rate,
            max_error_ppm,
        } => {
            let target = rate.to_Hz();
            if target == 0 {
                return Err(ConfigError::InvalidPrescaler);
            }
            let (div, odd) = best_linear_divider(kernel_hz, factor, u64::from(target));
            (Some((target, max_error_ppm)), div, odd)
        }
    };

    let linear_div = 2 * u64::from(div) + u64::from(odd);
    let denom = factor * linear_div;
    let real_hz = ((kernel_hz + denom / 2) / denom) as u32;

    if let Some((target_hz, max_error_ppm)) = target_opt {
        let k = u128::from(kernel_hz);
        let tfd = u128::from(target_hz) * u128::from(denom);
        let abs_diff = k.abs_diff(tfd);
        if abs_diff * 1_000_000 > u128::from(max_error_ppm) * tfd {
            return Err(ConfigError::SampleRateErrorTooLarge { target_hz, real_hz });
        }
    }

    Ok(ResolvedPrescaler { div, odd, real_hz })
}

/// Finds `linear_div = 2 * div + odd` in `4..=511` minimizing `|kernel_hz / (factor * d) - target_hz|`.
#[must_use]
const fn best_linear_divider(kernel_hz: u64, factor: u64, target_hz: u64) -> (u8, bool) {
    let ft = factor.saturating_mul(target_hz);
    let raw_lo = match kernel_hz.checked_div(ft) {
        Some(q) => q,
        None => 511,
    };
    let d_lo = if raw_lo < 4 {
        4
    } else if raw_lo > 511 {
        511
    } else {
        raw_lo
    };
    let d_hi = if d_lo < 511 { d_lo + 1 } else { 511 };

    let chosen = if d_lo == d_hi {
        d_lo
    } else {
        // Compare `K / (F * d_lo) - T` against `T - K / (F * d_hi)` without rounding:
        // `K / (F * d_lo) - T <= T - K / (F * d_hi)`  <=>  `K * (d_lo + d_hi) <= 2 * F * T * d_lo * d_hi`.
        let lhs = (kernel_hz as u128) * ((d_lo + d_hi) as u128);
        let rhs = 2u128 * (ft as u128) * (d_lo as u128) * (d_hi as u128);
        if lhs <= rhs { d_lo } else { d_hi }
    };

    ((chosen / 2) as u8, (chosen & 1) != 0)
}

/// Computes the minimum number of `SYSCLK` cycles spanning `bit_clocks` `I2S_CK` periods
/// (rounding up, RM0444 §35.7.4).
///
/// With `d = 2 * I2SDIV + ODD`:
/// - `MCKOE = 0`: `1` bit-clock = `d` cycles of `f_I2SxCLK`.
/// - `MCKOE = 1`: `1` bit-clock = `(8 / (CHLEN + 1)) * d` cycles of `f_I2SxCLK`
///   (`8 * d` for 16-bit channel slots, `4 * d` for 32-bit channel slots).
#[must_use]
const fn bit_clocks_to_sysclk_cycles(
    bit_clocks: u32,
    i2sdiv: u8,
    odd: bool,
    mckoe: bool,
    thirty_two_bit_channel: bool,
    kernel_clock: HertzU32,
    sysclk: HertzU32,
) -> u32 {
    let kernel_hz = kernel_clock.to_Hz() as u64;
    if bit_clocks == 0 || kernel_hz == 0 {
        return 0;
    }
    let d = 2 * (i2sdiv as u64) + (odd as u64);
    let mck_scale = if mckoe {
        if thirty_two_bit_channel { 4 } else { 8 }
    } else {
        1
    };
    let kernel_cycles = (bit_clocks as u64) * d * mck_scale;
    let sys_cycles = (kernel_cycles * (sysclk.to_Hz() as u64)).div_ceil(kernel_hz);
    if sys_cycles > (u32::MAX as u64) {
        u32::MAX
    } else {
        sys_cycles as u32
    }
}

/// Extension trait for initializing an `I2S`-capable `SPI` peripheral in half-duplex Master or Slave mode.
pub trait I2sExt: Instance + Sized {
    /// Configures `self` as an `I2S` Master transmitter (`I2SE` remains `0` until [`I2sTx::enable`],
    /// [`I2sTx::write`], or `DMA` `start_tx`).
    fn i2s_master_tx<CK, WS, SD, MCK>(
        self,
        ck: CK,
        ws: WS,
        sd: SD,
        mck: MCK,
        config: &MasterConfig,
        rcc: &mut Rcc,
    ) -> Result<I2sTx<Self>, ConfigError>
    where
        CK: CkPin<Self>,
        WS: WsPin<Self>,
        SD: SdPin<Self>,
        MCK: MckPin<Self>;

    /// Configures `self` as an `I2S` Master receiver (`I2SE` remains `0` until [`I2sRx::enable`],
    /// [`I2sRx::read`], or `DMA` `start_rx`).
    fn i2s_master_rx<CK, WS, SD, MCK>(
        self,
        ck: CK,
        ws: WS,
        sd: SD,
        mck: MCK,
        config: &MasterConfig,
        rcc: &mut Rcc,
    ) -> Result<I2sRx<Self>, ConfigError>
    where
        CK: CkPin<Self>,
        WS: WsPin<Self>,
        SD: SdPin<Self>,
        MCK: MckPin<Self>;

    /// Configures `self` as an `I2S` Slave transmitter (consuming external `CK` and `WS`).
    ///
    /// Selects [`I2sClock::Sysclk`] in `RCC_CCIPRx` to guarantee `f_I2SxCLK >= f_PCLK`
    /// (RM0444 §35.7.4). Leaves `I2SE = 0` until [`I2sTx::enable`], [`I2sTx::write`], or `DMA`
    /// `start_tx`.
    fn i2s_slave_tx<CK, WS, SD>(
        self,
        ck: CK,
        ws: WS,
        sd: SD,
        config: &SlaveConfig,
        rcc: &mut Rcc,
    ) -> I2sTx<Self>
    where
        CK: CkPin<Self>,
        WS: WsPin<Self>,
        SD: SdPin<Self>;

    /// Configures `self` as an `I2S` Slave receiver (consuming external `CK` and `WS`).
    ///
    /// Selects [`I2sClock::Sysclk`] in `RCC_CCIPRx` to guarantee `f_I2SxCLK >= f_PCLK`
    /// (RM0444 §35.7.4). Leaves `I2SE = 0` until [`I2sRx::enable`], [`I2sRx::read`], or `DMA`
    /// `start_rx`.
    fn i2s_slave_rx<CK, WS, SD>(
        self,
        ck: CK,
        ws: WS,
        sd: SD,
        config: &SlaveConfig,
        rcc: &mut Rcc,
    ) -> I2sRx<Self>
    where
        CK: CkPin<Self>,
        WS: WsPin<Self>,
        SD: SdPin<Self>;
}

impl<I2S: Instance> I2sExt for I2S {
    fn i2s_master_tx<CK, WS, SD, MCK>(
        self,
        ck: CK,
        ws: WS,
        sd: SD,
        mck: MCK,
        config: &MasterConfig,
        rcc: &mut Rcc,
    ) -> Result<I2sTx<Self>, ConfigError>
    where
        CK: CkPin<Self>,
        WS: WsPin<Self>,
        SD: SdPin<Self>,
        MCK: MckPin<Self>,
    {
        I2s::init_master(
            self,
            ck,
            ws,
            sd,
            mck,
            config,
            crate::pac::spi1::i2scfgr::I2SCFG::MasterTx,
            rcc,
        )
    }

    fn i2s_master_rx<CK, WS, SD, MCK>(
        self,
        ck: CK,
        ws: WS,
        sd: SD,
        mck: MCK,
        config: &MasterConfig,
        rcc: &mut Rcc,
    ) -> Result<I2sRx<Self>, ConfigError>
    where
        CK: CkPin<Self>,
        WS: WsPin<Self>,
        SD: SdPin<Self>,
        MCK: MckPin<Self>,
    {
        I2s::init_master(
            self,
            ck,
            ws,
            sd,
            mck,
            config,
            crate::pac::spi1::i2scfgr::I2SCFG::MasterRx,
            rcc,
        )
    }

    fn i2s_slave_tx<CK, WS, SD>(
        self,
        ck: CK,
        ws: WS,
        sd: SD,
        config: &SlaveConfig,
        rcc: &mut Rcc,
    ) -> I2sTx<Self>
    where
        CK: CkPin<Self>,
        WS: WsPin<Self>,
        SD: SdPin<Self>,
    {
        I2s::init_slave(
            self,
            ck,
            ws,
            sd,
            config,
            crate::pac::spi1::i2scfgr::I2SCFG::SlaveTx,
            rcc,
        )
    }

    fn i2s_slave_rx<CK, WS, SD>(
        self,
        ck: CK,
        ws: WS,
        sd: SD,
        config: &SlaveConfig,
        rcc: &mut Rcc,
    ) -> I2sRx<Self>
    where
        CK: CkPin<Self>,
        WS: WsPin<Self>,
        SD: SdPin<Self>,
    {
        I2s::init_slave(
            self,
            ck,
            ws,
            sd,
            config,
            crate::pac::spi1::i2scfgr::I2SCFG::SlaveRx,
            rcc,
        )
    }
}

/// Constrained `I2S` peripheral parameterized by transfer direction `DIR` ([`Tx`] or [`Rx`]).
#[derive(Debug)]
pub struct I2s<I2S, DIR> {
    i2s: I2S,
    kernel_clock: Option<HertzU32>,
    real_sample_rate: Option<HertzU32>,
    standard: Standard,
    data_format: DataFormat,
    disable_poll_limit: u32,
    disable_delay_cycles: u32,
    _dir: PhantomData<DIR>,
}

fn write_i2scfgr<I2S: Instance>(
    i2s: &I2S,
    mode: crate::pac::spi1::i2scfgr::I2SCFG,
    standard: Standard,
    data_format: DataFormat,
    clock_polarity: ClockPolarity,
    async_start: bool,
) {
    i2s.i2scfgr().write(|w| {
        let w = match standard {
            Standard::Philips => w.i2sstd().philips().pcmsync().short(),
            Standard::MsbJustified => w.i2sstd().msb().pcmsync().short(),
            Standard::LsbJustified => w.i2sstd().lsb().pcmsync().short(),
            Standard::PcmShort => w.i2sstd().pcm().pcmsync().short(),
            Standard::PcmLong => w.i2sstd().pcm().pcmsync().long(),
        };
        let w = match data_format {
            DataFormat::Data16Channel16 => w.datlen().sixteen_bit().chlen().sixteen_bit(),
            DataFormat::Data16Channel32 => w.datlen().sixteen_bit().chlen().thirty_two_bit(),
            DataFormat::Data24Channel32 => w.datlen().twenty_four_bit().chlen().thirty_two_bit(),
            DataFormat::Data32Channel32 => w.datlen().thirty_two_bit().chlen().thirty_two_bit(),
        };
        let w = w
            .ckpol()
            .variant(clock_polarity)
            .i2scfg()
            .variant(mode)
            .i2smod()
            .i2smode()
            .i2se()
            .disabled();
        #[cfg(feature = "stm32g0b1")]
        {
            w.astrten().bit(async_start)
        }
        #[cfg(feature = "stm32g071")]
        {
            let _ = async_start;
            w
        }
    });

    // TODO(https://github.com/stm32-rs/stm32-rs/pull/1323): Remove this raw bit-12 write and use
    // typed `w.astrten().bit(async_start)` unconditionally once PR #1323 adds `ASTRTEN` on G071.
    #[cfg(feature = "stm32g071")]
    if async_start {
        const I2SCFGR_ASTRTEN: u16 = 1 << 12;
        #[allow(unsafe_code)]
        i2s.i2scfgr()
            .modify(|r, w| unsafe { w.bits(r.bits() | I2SCFGR_ASTRTEN) });
    }
}

fn clear_cr2<I2S: Instance>(i2s: &I2S) {
    // TODO(https://github.com/stm32-rs/stm32-rs/pull/1323): `stm32g071` `CR2::RESET_VALUE` is `0`
    // pre-#1323 rather than `0x0700`; write fields explicitly rather than calling `.cr2().reset()`.
    i2s.cr2().write(|w| {
        w.txdmaen()
            .disabled()
            .rxdmaen()
            .disabled()
            .txeie()
            .masked()
            .rxneie()
            .masked()
            .errie()
            .masked()
    });
}

impl<I2S: Instance, DIR> I2s<I2S, DIR> {
    #[allow(clippy::too_many_arguments)]
    fn init_master<CK, WS, SD, MCK>(
        i2s: I2S,
        mut ck: CK,
        mut ws: WS,
        mut sd: SD,
        mut mck: MCK,
        config: &MasterConfig,
        mode: crate::pac::spi1::i2scfgr::I2SCFG,
        rcc: &mut Rcc,
    ) -> Result<Self, ConfigError>
    where
        CK: CkPin<I2S>,
        WS: WsPin<I2S>,
        SD: SdPin<I2S>,
        MCK: MckPin<I2S>,
    {
        // Validate clock availability, RM0444 §35.7.4 `f_I2SxCLK >= f_PCLK`, and prescaler bounds
        // before mutating RCC_CCIPRx, pin muxes, or resetting the peripheral.
        let kernel_clock = I2S::resolve_clock(config.clock, rcc)
            .ok_or(ConfigError::MissingKernelClock(config.clock))?;
        let pclk = rcc.pclk();
        if kernel_clock.to_Hz() < pclk.to_Hz() {
            return Err(ConfigError::KernelClockBelowPclk {
                kernel_hz: kernel_clock.to_Hz(),
                pclk_hz: pclk.to_Hz(),
            });
        }
        let resolved = resolve_prescaler(
            kernel_clock,
            config.prescaler,
            config.standard,
            config.data_format,
            MCK::ENABLED,
        )?;

        I2S::apply_clock(config.clock, rcc);
        ck.setup();
        ws.setup();
        sd.setup();
        mck.setup();

        I2S::enable(rcc);
        I2S::reset(rcc);
        clear_cr2(&i2s);

        // RM0444 §35.7.5: program I2SPR and I2SCFGR while I2SE == 0.
        // TODO(https://github.com/stm32-rs/stm32-rs/pull/1323): Avoid `.i2spr().reset()` on G071
        // where pre-#1323 `RESET_VALUE` is `0` instead of `0x0002` (forbidden `I2SDIV = 0`).
        #[allow(unsafe_code)]
        i2s.i2spr().write(|w| {
            let w = unsafe { w.i2sdiv().bits(resolved.div) };
            let w = if resolved.odd {
                w.odd().odd()
            } else {
                w.odd().even()
            };
            if MCK::ENABLED {
                w.mckoe().enabled()
            } else {
                w.mckoe().disabled()
            }
        });

        write_i2scfgr(
            &i2s,
            mode,
            config.standard,
            config.data_format,
            config.clock_polarity,
            false,
        );

        // Precompute `disable()` poll and drain cycle counts here while I2SE == 0 so `disable()`
        // never runs 64-bit software division (`__aeabi_uldivmod`) inside the active drain window.
        let sysclk = rcc.sysclk();
        let is_32bit_ch = config.data_format.is_32bit_channel();
        let (disable_poll_limit, disable_delay_cycles) = match mode {
            crate::pac::spi1::i2scfgr::I2SCFG::MasterTx => (
                bit_clocks_to_sysclk_cycles(
                    config.data_format.slot_bits() + 2,
                    resolved.div,
                    resolved.odd,
                    MCK::ENABLED,
                    is_32bit_ch,
                    kernel_clock,
                    sysclk,
                )
                .max(256),
                bit_clocks_to_sysclk_cycles(
                    tx_drain_bit_clocks(config.standard, config.data_format),
                    resolved.div,
                    resolved.odd,
                    MCK::ENABLED,
                    is_32bit_ch,
                    kernel_clock,
                    sysclk,
                ),
            ),
            crate::pac::spi1::i2scfgr::I2SCFG::MasterRx => (
                0,
                bit_clocks_to_sysclk_cycles(
                    rx_disable_bit_clocks(config.standard, config.data_format),
                    resolved.div,
                    resolved.odd,
                    MCK::ENABLED,
                    is_32bit_ch,
                    kernel_clock,
                    sysclk,
                ),
            ),
            _ => (0, 0),
        };

        Ok(Self {
            i2s,
            kernel_clock: Some(kernel_clock),
            real_sample_rate: Some(HertzU32::from_raw(resolved.real_hz)),
            standard: config.standard,
            data_format: config.data_format,
            disable_poll_limit,
            disable_delay_cycles,
            _dir: PhantomData,
        })
    }

    fn init_slave<CK, WS, SD>(
        i2s: I2S,
        mut ck: CK,
        mut ws: WS,
        mut sd: SD,
        config: &SlaveConfig,
        mode: crate::pac::spi1::i2scfgr::I2SCFG,
        rcc: &mut Rcc,
    ) -> Self
    where
        CK: CkPin<I2S>,
        WS: WsPin<I2S>,
        SD: SdPin<I2S>,
    {
        // RM0444 §35.7.4: even in Slave mode, `f_I2SxCLK >= f_PCLK` is mandatory; route
        // `Sysclk` (`SYSCLK >= PCLK`) so a stale Master-mode clock selection cannot break Slave I/O.
        I2S::apply_clock(I2sClock::Sysclk, rcc);

        ck.setup();
        ws.setup();
        sd.setup();

        I2S::enable(rcc);
        I2S::reset(rcc);
        clear_cr2(&i2s);

        #[allow(unsafe_code)]
        i2s.i2spr()
            .write(|w| unsafe { w.i2sdiv().bits(2).odd().even().mckoe().disabled() });

        write_i2scfgr(
            &i2s,
            mode,
            config.standard,
            config.data_format,
            config.clock_polarity,
            config.async_start,
        );

        let disable_poll_limit = match mode {
            crate::pac::spi1::i2scfgr::I2SCFG::SlaveTx => {
                crate::rcc::us_to_cycles(200, rcc.sysclk()).max(256)
            }
            _ => 0,
        };

        Self {
            i2s,
            kernel_clock: None,
            real_sample_rate: None,
            standard: config.standard,
            data_format: config.data_format,
            disable_poll_limit,
            disable_delay_cycles: 0,
            _dir: PhantomData,
        }
    }

    /// Enables the `I2S` serial engine (`SPI_I2SCFGR.I2SE = 1`).
    pub fn enable(&mut self) {
        if self.i2s.i2scfgr().read().i2se().is_disabled() {
            self.i2s.i2scfgr().modify(|_, w| w.i2se().enabled());
        }
    }

    /// Reports whether `SPI_I2SCFGR.I2SE` is currently enabled.
    #[must_use]
    pub fn is_enabled(&self) -> bool {
        self.i2s.i2scfgr().read().i2se().is_enabled()
    }

    /// Returns the achieved Master-mode sample rate `f_S` (`None` in Slave mode).
    #[must_use]
    pub fn real_sample_rate(&self) -> Option<HertzU32> {
        self.real_sample_rate
    }

    /// Returns the active Master-mode kernel clock frequency (`None` in Slave mode).
    #[must_use]
    pub fn kernel_clock(&self) -> Option<HertzU32> {
        self.kernel_clock
    }

    /// Returns the number of 16-bit half-words per complete audio sample frame (`1`, `2`, or `4`).
    #[must_use]
    pub fn frame_halfwords(&self) -> usize {
        self.data_format.frame_halfwords(self.standard)
    }

    /// Returns the `SPI_SR.CHSIDE` channel-side indicator (`Left` or `Right`; meaningless in `PCM` modes).
    #[must_use]
    pub fn channel_side(&self) -> ChannelSide {
        self.i2s.sr().read().chside().variant()
    }

    /// Unmasks `event` in `SPI_CR2`.
    pub fn listen(&mut self, event: Event) {
        self.i2s.cr2().modify(|_, w| match event {
            Event::TxEmpty => w.txeie().not_masked(),
            Event::RxNotEmpty => w.rxneie().not_masked(),
            Event::Error => w.errie().not_masked(),
        });
    }

    /// Masks `event` in `SPI_CR2`.
    pub fn unlisten(&mut self, event: Event) {
        self.i2s.cr2().modify(|_, w| match event {
            Event::TxEmpty => w.txeie().masked(),
            Event::RxNotEmpty => w.rxneie().masked(),
            Event::Error => w.errie().masked(),
        });
    }
}

/// Returns the Master-`TX` bit-clock drain delay after `SPI_SR.TXE == 1` before clearing `I2SE`.
///
/// The `I2S` shift register is always 16 bits wide (RM0444 §35.7.1 Figure 371):
/// - In `Data16Channel32` with `Philips`, `MsbJustified`, or `PCM`, `TXE` rises when the single
///   16-bit write enters the shift register before 16 data bits + 16 hardware-forced trailing
///   zeros shift out (`32 + 1 = 33` `CK` cycles; RM0444 §35.7.2 Figures 377, 380, 388).
/// - In `Data16Channel16`, `Data24Channel32`/`Data32Channel32` (2 writes per slot, `MSW` already
///   shifted when `LSW` sets `TXE`), and `LsbJustified` `Data16Channel32` (16 leading zeros sent
///   before `TXE` rises, Figure 386), only the final 16-bit half-word (`16 + 1 = 17` `CK` cycles)
///   remains.
#[must_use]
const fn tx_drain_bit_clocks(standard: Standard, data_format: DataFormat) -> u32 {
    match (data_format, standard) {
        (
            DataFormat::Data16Channel32,
            Standard::Philips | Standard::MsbJustified | Standard::PcmShort | Standard::PcmLong,
        ) => 33,
        _ => 17,
    }
}

/// Returns the Master-`RX` bit-clock holdoff when disabling `I2SE` after the final `RXNE(n)`.
///
/// Per RM0444 §35.7.5, only `Data16Channel32` in `Philips`, `MsbJustified`, or `PCM` modes
/// waits `1` `CK` cycle after the *last* `RXNE(n)` (which fires mid-slot before the 16 trailing
/// zeros). All other combinations (including `LsbJustified` `Data16Channel32`, whose `17`-`CK`
/// holdoff applies only after the *second-to-last* `RXNE(n - 1)`) have already finished slot `n`
/// when `RXNE(n)` fires and therefore clear `I2SE` immediately (`0` `CK` delay).
#[must_use]
const fn rx_disable_bit_clocks(standard: Standard, data_format: DataFormat) -> u32 {
    match (data_format, standard) {
        (
            DataFormat::Data16Channel32,
            Standard::Philips | Standard::MsbJustified | Standard::PcmShort | Standard::PcmLong,
        ) => 1,
        _ => 0,
    }
}

impl<I2S: Instance> I2sTx<I2S> {
    /// Transmits `words` (`i16` or `u16`) using blocking `TXE` polling, enabling `I2SE` if needed.
    ///
    /// Leaves `I2SE = 1` on return so consecutive writes stream continuously without clock gaps;
    /// call [`Self::disable`] to drain the final slot and stop `CK`/`WS`.
    pub fn write<W: Sample>(&mut self, words: &[W]) -> Result<(), Error> {
        if words.is_empty() {
            return Ok(());
        }
        self.enable();

        for &word in words {
            loop {
                let sr = self.i2s.sr().read();
                if sr.fre().is_error() {
                    return Err(Error::FrameFormat);
                }
                if sr.udr().is_underrun() {
                    return Err(Error::Underrun);
                }
                if sr.txe().is_empty() {
                    break;
                }
            }
            self.i2s.dr().write(|w| w.dr().set(word.to_raw_u16()));
        }
        Ok(())
    }

    /// Drains the last queued half-word and disables `I2SE` (`CK` and `WS` stop cleanly).
    ///
    /// In Master `TX` mode, `SPI_SR.BSY` stays asserted continuously while `I2SE = 1`
    /// (RM0444 §35.7.7), so this method performs a bounded wait for `TXE == 1`, delays for the
    /// exact remaining shift-register bits (`33` `CK`s in non-`LsbJustified` `Data16Channel32`,
    /// `17` `CK`s in all other formats), and clears `I2SE = 0`. In Slave `TX` mode, it performs a
    /// bounded (`~200 µs`) wait for `TXE == 1 && BSY == 0` so a stopped external master clock
    /// cannot hang the CPU.
    pub fn disable(&mut self) {
        transfer_sealed::TxTarget::<u16>::disable_tx_dma(self);

        let i2scfgr = self.i2s.i2scfgr().read();
        if i2scfgr.i2se().is_disabled() {
            return;
        }

        if i2scfgr.i2scfg().is_master_tx() {
            for _ in 0..self.disable_poll_limit {
                if self.i2s.sr().read().txe().is_empty() {
                    break;
                }
            }
            // Delay for the precomputed remaining bits of the active half-word/slot so we do not
            // clock an extra underflow half-slot into the next channel before clearing I2SE.
            if self.disable_delay_cycles > 0 {
                crate::rcc::delay_sysclk_cycles(self.disable_delay_cycles);
            }
        } else {
            for _ in 0..self.disable_poll_limit {
                let sr = self.i2s.sr().read();
                if sr.txe().is_empty() && sr.bsy().is_not_busy() {
                    break;
                }
            }
        }

        self.i2s.i2scfgr().modify(|_, w| w.i2se().disabled());
        // Reading SR clears any latched Slave-TX UDR flag (RM0444 §35.7.8).
        let _ = self.i2s.sr().read();
    }

    /// Disables `I2S` and releases the raw `SPI` peripheral.
    #[must_use]
    pub fn free(mut self) -> I2S {
        self.disable();
        self.i2s
    }
}

impl<I2S: Instance, W: Sample> transfer_sealed::TxTarget<W> for I2sTx<I2S> {
    const REQUEST: Request = I2S::TX_REQUEST;

    fn peripheral_address(&self) -> u32 {
        self.i2s.dr().as_ptr() as u32
    }

    fn enable_tx_dma(&mut self) {
        // RM0444 §35.7.5 steps 4 -> 5: arm TXDMAEN before asserting I2SE.
        self.i2s.cr2().modify(|_, w| w.txdmaen().enabled());
        self.enable();
    }

    fn disable_tx_dma(&mut self) {
        // Keep I2SE = 1 so circular-to-one-shot handoff and back-to-back transfers stay gapless;
        // read back CR2 so the APB bridge flushes TXDMAEN = 0 before CNDTR is sampled.
        self.i2s.cr2().modify(|_, w| w.txdmaen().disabled());
        let _ = self.i2s.cr2().read();
        data_sync_barrier();
    }

    fn quiesce_tx_dma(&self) {
        // Additional APB reads scale with PPRE and yield Round-Robin APB bridge turns so any
        // already-granted AHB->APB beat finishes writing SPI_DR before CNDTR is inspected.
        for _ in 0..3 {
            let _ = self.i2s.cr2().read();
        }
        data_sync_barrier();
    }

    fn wait_tx_idle(&self) {
        // No-op: in I2S Master TX mode, SR.BSY never clears while I2SE = 1 (RM0444 §35.7.7).
        // Call `I2sTx::disable()` when shutting down the audio stream after the last transfer.
    }
}

#[inline(always)]
fn data_sync_barrier() {
    #[cfg(target_arch = "arm")]
    cortex_m::asm::dsb();
    #[cfg(not(target_arch = "arm"))]
    core::sync::atomic::compiler_fence(core::sync::atomic::Ordering::SeqCst);
}

impl<I2S: Instance, W: Sample> dma::TxTarget<W> for I2sTx<I2S> {}

impl<I2S: Instance> I2sRx<I2S> {
    /// Receives `words` (`i16` or `u16`) using blocking `RXNE` polling, enabling `I2SE` if needed.
    ///
    /// Leaves `I2SE = 1` on return so consecutive reads stay gapless; call [`Self::disable`] to
    /// stop `CK`/`WS`.
    pub fn read<W: Sample>(&mut self, words: &mut [W]) -> Result<(), Error> {
        if words.is_empty() {
            return Ok(());
        }
        self.enable();

        for slot in words.iter_mut() {
            loop {
                let sr = self.i2s.sr().read();
                if sr.fre().is_error() {
                    return Err(Error::FrameFormat);
                }
                if sr.ovr().is_overrun() {
                    // RM0444 §35.7.8: clear OVR by reading DR followed by SR.
                    let _ = self.i2s.dr().read();
                    let _ = self.i2s.sr().read();
                    return Err(Error::Overrun);
                }
                if sr.rxne().is_not_empty() {
                    *slot = W::from_raw_u16(self.i2s.dr().read().dr().bits());
                    break;
                }
            }
        }
        Ok(())
    }

    /// Disables `I2SE` cleanly after reception completes and clears any residual `RXNE` / `OVR`.
    ///
    /// In Master `RX` mode, applies the RM0444 §35.7.5 `1`-`CK` holdoff when `Data16Channel32`
    /// is used in `Philips`, `MsbJustified`, or `PCM` mode (where `RXNE(n)` fires mid-slot).
    /// All other formats clear `I2SE` immediately since `RXNE(n)` already fired at slot end.
    pub fn disable(&mut self) {
        transfer_sealed::RxTarget::<u16>::disable_rx_dma(self);

        let i2scfgr = self.i2s.i2scfgr().read();
        if i2scfgr.i2se().is_disabled() {
            return;
        }

        if i2scfgr.i2scfg().is_master_rx() && self.disable_delay_cycles > 0 {
            crate::rcc::delay_sysclk_cycles(self.disable_delay_cycles);
        }

        self.i2s.i2scfgr().modify(|_, w| w.i2se().disabled());
        let _ = self.i2s.dr().read();
        let _ = self.i2s.sr().read();
    }

    /// Disables `I2S` and releases the raw `SPI` peripheral.
    #[must_use]
    pub fn free(mut self) -> I2S {
        self.disable();
        self.i2s
    }
}

impl<I2S: Instance, W: Sample> transfer_sealed::RxTarget<W> for I2sRx<I2S> {
    const REQUEST: Request = I2S::RX_REQUEST;

    fn peripheral_address(&self) -> u32 {
        self.i2s.dr().as_ptr() as u32
    }

    fn enable_rx_dma(&mut self) {
        self.i2s.cr2().modify(|_, w| w.rxdmaen().enabled());
        self.enable();
    }

    fn disable_rx_dma(&mut self) {
        self.i2s.cr2().modify(|_, w| w.rxdmaen().disabled());
        let _ = self.i2s.cr2().read();
    }
}

impl<I2S: Instance, W: Sample> dma::RxTarget<W> for I2sRx<I2S> {}

#[cfg(test)]
#[allow(unsafe_code)]
mod test {
    use core::mem::MaybeUninit;

    use super::*;
    use crate::dma::channel::{ChannelFlags, RawTransfer, sealed as channel_sealed};
    use crate::dma::{BytesBuf, CircularTransfer, DmaChannel, Half, OneshotTail, Priority};
    use crate::rcc::ResetEnable;
    use crate::rcc::i2s::I2sClockExt;

    #[test]
    fn test_frame_halfwords_stereo_and_pcm() {
        assert_eq!(
            DataFormat::Data16Channel16.frame_halfwords(Standard::Philips),
            2
        );
        assert_eq!(
            DataFormat::Data16Channel32.frame_halfwords(Standard::Philips),
            2
        );
        assert_eq!(
            DataFormat::Data24Channel32.frame_halfwords(Standard::Philips),
            4
        );
        assert_eq!(
            DataFormat::Data32Channel32.frame_halfwords(Standard::MsbJustified),
            4
        );

        assert_eq!(
            DataFormat::Data16Channel16.frame_halfwords(Standard::PcmShort),
            1
        );
        assert_eq!(
            DataFormat::Data16Channel32.frame_halfwords(Standard::PcmLong),
            1
        );
        assert_eq!(
            DataFormat::Data24Channel32.frame_halfwords(Standard::PcmShort),
            2
        );
        assert_eq!(
            DataFormat::Data32Channel32.frame_halfwords(Standard::PcmLong),
            2
        );
    }

    #[test]
    fn test_prescaler_matches_rm0444_table_207_48mhz() {
        let clk = HertzU32::MHz(48);
        // Selected rows from RM0444 Table 207 (48 MHz kernel clock):
        let cases = [
            (DataFormat::Data16Channel16, false, 96_000, 8, false),
            (DataFormat::Data32Channel32, false, 96_000, 4, false),
            (DataFormat::Data16Channel16, false, 48_000, 15, true),
            (DataFormat::Data32Channel32, false, 48_000, 8, false),
            (DataFormat::Data16Channel16, false, 44_100, 17, false),
            (DataFormat::Data32Channel32, false, 44_100, 8, true),
            (DataFormat::Data16Channel16, false, 32_000, 23, true),
            (DataFormat::Data32Channel32, false, 32_000, 11, true),
            (DataFormat::Data16Channel16, false, 16_000, 47, false),
            (DataFormat::Data16Channel16, false, 8_000, 94, false),
            (DataFormat::Data16Channel16, true, 48_000, 2, false),
            (DataFormat::Data16Channel16, true, 22_050, 4, true),
            (DataFormat::Data16Channel16, true, 11_025, 8, true),
            (DataFormat::Data16Channel16, true, 8_000, 11, true),
        ];

        for (fmt, mck, target_hz, exp_div, exp_odd) in cases {
            let res = resolve_prescaler(
                clk,
                Prescaler::SampleRate(HertzU32::from_raw(target_hz)),
                Standard::Philips,
                fmt,
                mck,
            )
            .unwrap();
            assert_eq!(
                (res.div, res.odd),
                (exp_div, exp_odd),
                "mismatch for fmt={fmt:?}, mck={mck}, target={target_hz}"
            );
        }
    }

    #[test]
    fn test_prescaler_86mhz_pllp_audio_accuracy_and_ppm_tolerance() {
        let pllp = HertzU32::MHz(86);

        // Under 86 MHz PLLPCLK (M = 4, N = 43, P = 2), 8..48 kHz and 96 kHz in Data16Channel16
        // stay well within 1_000 ppm (0.10%) divider error (`44.1 kHz` uses odd `d = 61`, `-966 ppm`).
        for rate in [8_000, 16_000, 32_000, 44_100, 48_000, 96_000] {
            let res = resolve_prescaler(
                pllp,
                Prescaler::SampleRateWithin {
                    rate: HertzU32::from_raw(rate),
                    max_error_ppm: 1_000,
                },
                Standard::Philips,
                DataFormat::Data16Channel16,
                false,
            );
            assert!(
                res.is_ok(),
                "rate {rate} Hz must fit within 1000 ppm: {res:?}"
            );
        }

        // 88.2 kHz in Data16Channel16 (half of odd `d = 61` -> `30.47`) has ~15_684 ppm (1.57%)
        // divider error at 86 MHz and must be rejected when `max_error_ppm = 5_000` (0.5%).
        assert!(matches!(
            resolve_prescaler(
                pllp,
                Prescaler::SampleRateWithin {
                    rate: HertzU32::from_raw(88_200),
                    max_error_ppm: 5_000,
                },
                Standard::Philips,
                DataFormat::Data16Channel16,
                false,
            ),
            Err(ConfigError::SampleRateErrorTooLarge {
                target_hz: 88_200,
                ..
            })
        ));

        // Data16Channel32 at 8 kHz also fits within 200 ppm (-0.019%), whereas 44.1 kHz
        // has ~15_684 ppm (1.57%) divider error and must be rejected at 5_000 ppm (0.5%).
        assert!(
            resolve_prescaler(
                pllp,
                Prescaler::SampleRateWithin {
                    rate: HertzU32::from_raw(8_000),
                    max_error_ppm: 200,
                },
                Standard::Philips,
                DataFormat::Data16Channel32,
                false,
            )
            .is_ok()
        );
        assert!(matches!(
            resolve_prescaler(
                pllp,
                Prescaler::SampleRateWithin {
                    rate: HertzU32::from_raw(44_100),
                    max_error_ppm: 5_000,
                },
                Standard::Philips,
                DataFormat::Data16Channel32,
                false,
            ),
            Err(ConfigError::SampleRateErrorTooLarge {
                target_hz: 44_100,
                ..
            })
        ));

        // Forbidden I2SDIV < 2 and zero sample rate are rejected.
        assert_eq!(
            resolve_prescaler(
                pllp,
                Prescaler::Manual { div: 1, odd: true },
                Standard::Philips,
                DataFormat::Data16Channel16,
                false,
            ),
            Err(ConfigError::InvalidPrescaler)
        );
        assert_eq!(
            resolve_prescaler(
                pllp,
                Prescaler::SampleRate(HertzU32::from_raw(0)),
                Standard::Philips,
                DataFormat::Data16Channel16,
                false,
            ),
            Err(ConfigError::InvalidPrescaler)
        );
    }

    #[test]
    fn test_bit_clocks_to_sysclk_cycles_with_and_without_mckoe() {
        // 86 MHz kernel, 57_333_333 Hz SYSCLK, d = 2 * 28 + 0 = 56 (48 kHz 16-bit NoMck):
        // 17 bit-clocks = 17 * 56 = 952 kernel cycles -> ceil(952 * 57_333_333 / 86_000_000) = 635 SYSCLK cycles.
        let cycles_no_mck = bit_clocks_to_sysclk_cycles(
            17,
            28,
            false,
            false,
            false,
            HertzU32::MHz(86),
            HertzU32::from_raw(57_333_333),
        );
        assert_eq!(cycles_no_mck, 635);

        // With MCKOE = 1 and 16-bit channel (`CHLEN = 0`), 1 bit-clock = 8 * d kernel cycles.
        let cycles_mck_16 = bit_clocks_to_sysclk_cycles(
            17,
            3,
            true,
            true,
            false,
            HertzU32::MHz(48),
            HertzU32::MHz(48),
        );
        // d = 7, mck_scale = 8 -> 17 * 7 * 8 = 952 cycles.
        assert_eq!(cycles_mck_16, 952);

        // With MCKOE = 1 and 32-bit channel (`CHLEN = 1`), 1 bit-clock = 4 * d kernel cycles.
        let cycles_mck_32 = bit_clocks_to_sysclk_cycles(
            33,
            3,
            true,
            true,
            true,
            HertzU32::MHz(48),
            HertzU32::MHz(48),
        );
        // d = 7, mck_scale = 4 -> 33 * 7 * 4 = 924 cycles.
        assert_eq!(cycles_mck_32, 924);
    }

    struct MockI2s {
        rb: MaybeUninit<crate::pac::spi1::RegisterBlock>,
    }

    impl Default for MockI2s {
        fn default() -> Self {
            Self {
                rb: MaybeUninit::zeroed(),
            }
        }
    }

    impl core::ops::Deref for MockI2s {
        type Target = crate::pac::spi1::RegisterBlock;
        fn deref(&self) -> &Self::Target {
            unsafe { self.rb.assume_init_ref() }
        }
    }

    impl ResetEnable for MockI2s {
        fn enable(_rcc: &mut Rcc) {}
        fn disable(_rcc: &mut Rcc) {}
        fn reset(_rcc: &mut Rcc) {}
    }

    impl I2sClockExt for MockI2s {
        fn resolve_clock(_clock: I2sClock, _rcc: &Rcc) -> Option<HertzU32> {
            Some(HertzU32::MHz(86))
        }

        fn apply_clock(_clock: I2sClock, _rcc: &mut Rcc) {}
    }

    impl sealed::Instance for MockI2s {
        const TX_REQUEST: Request = Request::Spi1Tx;
        const RX_REQUEST: Request = Request::Spi1Rx;
    }

    impl Instance for MockI2s {}

    #[derive(Debug, Default)]
    struct SimDmaCh {
        enabled: bool,
        last_transfer: Option<RawTransfer>,
        remaining: u16,
        htif: bool,
        tcif: bool,
        teif: bool,
    }

    impl channel_sealed::DmaChannel for SimDmaCh {
        unsafe fn configure_and_enable(&mut self, transfer: &RawTransfer) {
            self.last_transfer = Some(*transfer);
            self.remaining = transfer.count;
            self.enabled = true;
            self.htif = false;
            self.tcif = false;
            self.teif = false;
        }

        unsafe fn reconfigure_oneshot(
            &mut self,
            memory_addr: u32,
            count: u16,
            config: dma::Config,
        ) {
            let prev = self.last_transfer.unwrap();
            self.last_transfer = Some(RawTransfer {
                memory_addr,
                count,
                circular: false,
                config,
                ..prev
            });
            self.remaining = count;
            self.enabled = true;
            self.htif = false;
            self.tcif = false;
            self.teif = false;
        }

        fn disable_and_clear(&mut self) {
            self.enabled = false;
            self.htif = false;
            self.tcif = false;
            self.teif = false;
        }

        fn is_enabled(&self) -> bool {
            self.enabled
        }
        fn remaining(&self) -> u16 {
            self.remaining
        }
        fn flags(&self) -> ChannelFlags {
            ChannelFlags {
                htif: self.htif,
                tcif: self.tcif,
                teif: self.teif,
            }
        }
        fn clear_transfer_complete(&mut self) {
            self.tcif = false;
        }
        fn clear_half_transfer(&mut self) {
            self.htif = false;
        }
        fn clear_transfer_error(&mut self) {
            self.teif = false;
        }
        fn sim_set_state(&mut self, remaining: u16, htif: bool, tcif: bool) {
            self.remaining = remaining;
            self.htif = htif;
            self.tcif = tcif;
        }
    }

    impl DmaChannel for SimDmaCh {}

    fn mock_i2s_tx() -> I2sTx<MockI2s> {
        let i2s = MockI2s::default();
        write_i2scfgr(
            &i2s,
            crate::pac::spi1::i2scfgr::I2SCFG::MasterTx,
            Standard::Philips,
            DataFormat::Data16Channel16,
            ClockPolarity::IdleLow,
            false,
        );
        I2sTx {
            i2s,
            kernel_clock: Some(HertzU32::MHz(86)),
            real_sample_rate: Some(HertzU32::from_raw(47_991)),
            standard: Standard::Philips,
            data_format: DataFormat::Data16Channel16,
            disable_poll_limit: 672,
            disable_delay_cycles: 635,
            _dir: PhantomData,
        }
    }

    /// Simulates streaming stereo `i16` clips of arbitrary frame-aligned length from `SPI`
    /// `read_dma` / `read_dma_range` through `[[i16; N]; 2]` circular `I2S` `DMA` using both
    /// the zero-padded circular flow and the `into_oneshot_tx` handoff flow.
    #[test]
    fn test_end_to_end_spi_to_i2s_streaming_multi_lap_and_short_clips() {
        const N: usize = 8;
        static mut DOUBLE_BUF: [[i16; N]; 2] = [[0; N]; 2];
        let buf_ptr = &raw mut DOUBLE_BUF;
        let mut buf: &'static mut [[i16; N]; 2] = unsafe { &mut *buf_ptr };

        use crate::spi::SpiExt;

        let mut spi = MockI2s::default().constrain(
            NoPin,
            crate::spi::NoMiso,
            crate::spi::NoMosi,
            &crate::spi::Config::new(crate::spi::MODE_0, crate::spi::Prescaler::Div2),
            &mut dummy_rcc(),
        );
        let mut i2s_tx = mock_i2s_tx();
        let mut spi_tx_ch = SimDmaCh::default();
        let mut spi_rx_ch = SimDmaCh::default();
        let mut i2s_ch = SimDmaCh::default();

        // Test both short clips (`2`, `N - 2`, `N`, `N + 2`, `2 * N`) and multi-lap clips (`3 * N + 4`, `4 * N`).
        for &clip_len in &[2usize, N - 2, N, N + 2, 2 * N, 3 * N + 4, 4 * N] {
            let mut source = [0i16; 4 * N];
            for (idx, sample) in source[..clip_len].iter_mut().enumerate() {
                *sample = (idx as i16 + 1) * 10;
            }
            let mut played = [0i16; 6 * N];
            let mut played_len = 0usize;

            // Pre-fill up to `2 * N` samples via `spi.read_dma_range` and zero-pad any short remainder.
            let prefill_words = clip_len.min(2 * N);
            let prefill_bytes = prefill_words * 2;
            let mut rx_xfer = spi
                .read_dma_range(
                    spi_tx_ch,
                    spi_rx_ch,
                    BytesBuf::new(buf),
                    0..prefill_bytes,
                    dma::Config::default(),
                )
                .unwrap();
            unsafe {
                let (dst_ptr, _) = rx_xfer.buf_mut_for_test();
                core::ptr::copy_nonoverlapping(
                    source.as_ptr().cast::<u8>(),
                    dst_ptr,
                    prefill_bytes,
                );
            }
            rx_xfer.complete_for_test();
            let (recovered_spi, r_tx, r_rx, bytes_buf) = rx_xfer.wait().unwrap();
            spi = recovered_spi;
            spi_tx_ch = r_tx;
            spi_rx_ch = r_rx;
            buf = bytes_buf.into_inner();

            // Zero-fill any unused words beyond `prefill_words`.
            for idx in prefill_words..(2 * N) {
                buf[idx / N][idx % N] = 0;
            }
            let mut read_cursor = prefill_words;

            // Start circular I2S TX (verifying TXDMAEN = 1 and I2SE = 1).
            let mut circ = CircularTransfer::start_tx(
                i2s_ch,
                i2s_tx,
                buf,
                dma::Config::new()
                    .priority(Priority::VeryHigh)
                    .half_transfer_interrupt(true)
                    .transfer_complete_interrupt(true),
            );

            if clip_len <= 2 * N {
                // Short clip reached EOF during pre-fill: exercise `into_oneshot_tx` if `clip_len > N`,
                // or stop at HTIF after playing the first half when `clip_len <= N`.
                circ.simulate_i2s_half_played(Half::First, &mut played, &mut played_len);
                let first_half = circ.take_half().unwrap().unwrap();
                if clip_len <= N {
                    let (ch, mut target, rec_buf) = circ.stop_with(first_half);
                    target.disable();
                    assert!(!target.is_enabled());
                    assert_eq!(&played[..clip_len], &source[..clip_len]);
                    assert!(played[clip_len..played_len].iter().all(|&s| s == 0));
                    i2s_ch = ch;
                    i2s_tx = target;
                    buf = rec_buf;
                } else {
                    let tail_words = clip_len - N;
                    // Simulate 2 words already prefetched from Second half before handoff.
                    let prefetched = 2.min(tail_words);
                    circ.set_sim_remaining((N - prefetched) as u16);
                    match circ
                        .into_oneshot_tx(first_half, tail_words, dma::Config::default())
                        .map_err(|(_, e)| e)
                        .unwrap()
                    {
                        OneshotTail::Started(mut tail_xfer) => {
                            assert_eq!(usize::from(tail_xfer.remaining()), tail_words - prefetched);
                            tail_xfer.complete_sim_tx_for_test();
                            let (ch, mut target, rec_buf) = tail_xfer.wait().unwrap();
                            played[played_len..played_len + tail_words]
                                .copy_from_slice(&rec_buf[1][..tail_words]);
                            played_len += tail_words;
                            // I2SE stayed enabled across wait_tx_idle() (no-op); disable() stops it.
                            assert!(target.is_enabled());
                            target.disable();
                            assert!(!target.is_enabled());
                            i2s_ch = ch;
                            i2s_tx = target;
                            buf = rec_buf;
                        }
                        OneshotTail::AlreadyCompleted((ch, mut target, rec_buf)) => {
                            played[played_len..played_len + tail_words]
                                .copy_from_slice(&rec_buf[1][..tail_words]);
                            played_len += tail_words;
                            assert!(target.is_enabled());
                            target.disable();
                            i2s_ch = ch;
                            i2s_tx = target;
                            buf = rec_buf;
                        }
                    }
                    assert_eq!(played_len, clip_len);
                    assert_eq!(&played[..clip_len], &source[..clip_len]);
                }
            } else {
                // Multi-lap streaming loop using the zero-padded circular flow (including K == 0 early stop).
                let mut current_half = Half::First;
                let mut tail_scheduled_in: Option<Half> = None;
                let (ch, mut target, rec_buf) = loop {
                    circ.simulate_i2s_half_played(current_half, &mut played, &mut played_len);
                    let mut half_buf = circ.take_half().unwrap().unwrap();

                    if tail_scheduled_in == Some(current_half) {
                        break circ.stop_with(half_buf);
                    }

                    let rem = clip_len - read_cursor;
                    if rem == 0 && tail_scheduled_in.is_none() {
                        // Exact multiple of N (`K == 0`): opposite half is still playing the last
                        // valid full half; zero-fill this half and mark opposite half as the final one!
                        half_buf.fill(0);
                        let opposite = match current_half {
                            Half::First => Half::Second,
                            Half::Second => Half::First,
                        };
                        tail_scheduled_in = Some(opposite);
                        circ.return_half(half_buf).unwrap();
                    } else if tail_scheduled_in.is_some() {
                        // Keep silence in the non-tail half while the partial tail half finishes.
                        half_buf.fill(0);
                        circ.return_half(half_buf).unwrap();
                    } else if rem >= N {
                        let mut rx_xfer = spi
                            .read_dma(
                                spi_tx_ch,
                                spi_rx_ch,
                                half_buf.into_bytes(),
                                dma::Config::default(),
                            )
                            .unwrap();
                        unsafe {
                            let (dst_ptr, _) = rx_xfer.buf_mut_for_test();
                            core::ptr::copy_nonoverlapping(
                                source.as_ptr().add(read_cursor).cast::<u8>(),
                                dst_ptr,
                                N * 2,
                            );
                        }
                        rx_xfer.complete_for_test();
                        let (rec_spi, r_tx, r_rx, b_half) = rx_xfer.wait().unwrap();
                        spi = rec_spi;
                        spi_tx_ch = r_tx;
                        spi_rx_ch = r_rx;
                        read_cursor += N;
                        circ.return_half(b_half.into_inner()).unwrap();
                    } else {
                        // Partial EOF (`0 < rem < N`): read exact `rem * 2` bytes, then zero-fill `[rem..N]`.
                        let mut rx_xfer = spi
                            .read_dma_range(
                                spi_tx_ch,
                                spi_rx_ch,
                                half_buf.into_bytes(),
                                0..(rem * 2),
                                dma::Config::default(),
                            )
                            .unwrap();
                        unsafe {
                            let (dst_ptr, _) = rx_xfer.buf_mut_for_test();
                            core::ptr::copy_nonoverlapping(
                                source.as_ptr().add(read_cursor).cast::<u8>(),
                                dst_ptr,
                                rem * 2,
                            );
                        }
                        rx_xfer.complete_for_test();
                        let (rec_spi, r_tx, r_rx, b_half) = rx_xfer.wait().unwrap();
                        spi = rec_spi;
                        spi_tx_ch = r_tx;
                        spi_rx_ch = r_rx;
                        read_cursor += rem;
                        let mut tail_half = b_half.into_inner();
                        tail_half[rem..N].fill(0);
                        tail_scheduled_in = Some(current_half);
                        circ.return_half(tail_half).unwrap();
                    }

                    current_half = match current_half {
                        Half::First => Half::Second,
                        Half::Second => Half::First,
                    };
                };

                target.disable();
                assert!(!target.is_enabled());
                assert_eq!(&played[..clip_len], &source[..clip_len]);
                assert!(played[clip_len..played_len].iter().all(|&s| s == 0));
                i2s_ch = ch;
                i2s_tx = target;
                buf = rec_buf;
            }
        }
    }

    struct NoPin;
    impl crate::spi::sealed::SckPin<MockI2s> for NoPin {
        fn setup(&mut self, _pull: Pull) {}
    }
    impl crate::spi::SckPin<MockI2s> for NoPin {}

    impl crate::spi::sealed::Instance for MockI2s {
        const TX_REQUEST: Request = Request::Spi2Tx;
        const RX_REQUEST: Request = Request::Spi2Rx;
        fn cr1(&self) -> &crate::pac::spi1::CR1 {
            (**self).cr1()
        }
        fn cr2(&self) -> &crate::pac::spi1::CR2 {
            (**self).cr2()
        }
        fn dr(&self) -> &crate::pac::spi1::DR {
            (**self).dr()
        }
        fn dr8(&self) -> &crate::pac::spi1::DR8 {
            (**self).dr8()
        }
        fn status(&self) -> crate::spi::StatusFlags {
            crate::spi::StatusFlags {
                rxne: false,
                txe: true,
                modf: false,
                ovr: false,
                bsy: false,
                fre: false,
                frlvl_empty: true,
                ftlvl_empty: true,
            }
        }
        fn disable_i2s_mode(&self) {}
    }
    impl crate::spi::Instance for MockI2s {}

    fn dummy_rcc() -> Rcc {
        let raw_rcc = unsafe { MaybeUninit::<crate::pac::RCC>::zeroed().assume_init() };
        Rcc::new_for_test(raw_rcc, HertzU32::from_raw(57_333_333))
    }

    #[test]
    fn test_prescaler_pcm_short_and_long_factors() {
        let clk = HertzU32::MHz(48);

        // PCM 16-bit without MCK: factor = 16 -> 48 MHz / (16 * 48 kHz) = 62.5 -> d = 62 or 63.
        let pcm16 = resolve_prescaler(
            clk,
            Prescaler::SampleRate(HertzU32::kHz(48)),
            Standard::PcmShort,
            DataFormat::Data16Channel16,
            false,
        )
        .unwrap();
        let d16 = 2 * u32::from(pcm16.div) + u32::from(pcm16.odd);
        assert!(d16 == 62 || d16 == 63);
        assert_eq!(pcm16.real_hz, 48_000_000 / (16 * d16));

        // PCM 32-bit without MCK: factor = 32 -> 48 MHz / (32 * 48 kHz) = 31.25 -> d = 31 (div=15, odd=1).
        let pcm32 = resolve_prescaler(
            clk,
            Prescaler::SampleRate(HertzU32::kHz(48)),
            Standard::PcmLong,
            DataFormat::Data32Channel32,
            false,
        )
        .unwrap();
        assert_eq!((pcm32.div, pcm32.odd), (15, true));
        assert_eq!(pcm32.real_hz, 48_000_000 / (32 * 31));

        // PCM with MCKOE = 1: factor = 128 -> 48 MHz / (128 * 48 kHz) = 7.8125 -> d = 8 (div=4, odd=0).
        let pcm_mck = resolve_prescaler(
            clk,
            Prescaler::SampleRate(HertzU32::kHz(48)),
            Standard::PcmShort,
            DataFormat::Data16Channel16,
            true,
        )
        .unwrap();
        assert_eq!((pcm_mck.div, pcm_mck.odd), (4, false));
        assert_eq!(pcm_mck.real_hz, 48_000_000 / (128 * 8));
    }

    #[test]
    fn test_tx_drain_and_rx_disable_bit_clocks_matrix() {
        let standards = [
            Standard::Philips,
            Standard::MsbJustified,
            Standard::LsbJustified,
            Standard::PcmShort,
            Standard::PcmLong,
        ];
        let formats = [
            DataFormat::Data16Channel16,
            DataFormat::Data16Channel32,
            DataFormat::Data24Channel32,
            DataFormat::Data32Channel32,
        ];

        for std in standards {
            for fmt in formats {
                let is_16_in_32_non_lsb =
                    fmt == DataFormat::Data16Channel32 && std != Standard::LsbJustified;
                assert_eq!(
                    tx_drain_bit_clocks(std, fmt),
                    if is_16_in_32_non_lsb { 33 } else { 17 },
                    "TX drain mismatch for ({std:?}, {fmt:?})"
                );
                assert_eq!(
                    rx_disable_bit_clocks(std, fmt),
                    u32::from(is_16_in_32_non_lsb),
                    "RX disable mismatch for ({std:?}, {fmt:?})"
                );
            }
        }
    }

    struct DummyI2sPin;
    impl<I2S> sealed::CkPin<I2S> for DummyI2sPin {
        fn setup(&mut self) {}
    }
    impl<I2S> CkPin<I2S> for DummyI2sPin {}
    impl<I2S> sealed::WsPin<I2S> for DummyI2sPin {
        fn setup(&mut self) {}
    }
    impl<I2S> WsPin<I2S> for DummyI2sPin {}
    impl<I2S> sealed::SdPin<I2S> for DummyI2sPin {
        fn setup(&mut self) {}
    }
    impl<I2S> SdPin<I2S> for DummyI2sPin {}

    #[test]
    fn test_master_validation_errors_preserve_clock_mux_and_slave_selects_sysclk() {
        use core::sync::atomic::{AtomicU8, Ordering};

        static MASTER_APPLY_COUNT: AtomicU8 = AtomicU8::new(0);
        static SLAVE_APPLIED_CLOCK: AtomicU8 = AtomicU8::new(0xFF);

        struct MasterCheckI2s {
            rb: MaybeUninit<crate::pac::spi1::RegisterBlock>,
        }
        impl core::fmt::Debug for MasterCheckI2s {
            fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
                f.debug_struct("MasterCheckI2s").finish_non_exhaustive()
            }
        }
        impl Default for MasterCheckI2s {
            fn default() -> Self {
                Self {
                    rb: MaybeUninit::zeroed(),
                }
            }
        }
        impl core::ops::Deref for MasterCheckI2s {
            type Target = crate::pac::spi1::RegisterBlock;
            fn deref(&self) -> &Self::Target {
                unsafe { self.rb.assume_init_ref() }
            }
        }
        impl ResetEnable for MasterCheckI2s {
            fn enable(_rcc: &mut Rcc) {}
            fn disable(_rcc: &mut Rcc) {}
            fn reset(_rcc: &mut Rcc) {}
        }
        impl I2sClockExt for MasterCheckI2s {
            fn resolve_clock(clock: I2sClock, rcc: &Rcc) -> Option<HertzU32> {
                match clock {
                    I2sClock::Sysclk => Some(rcc.sysclk()),
                    I2sClock::Pllp => rcc.pllp_clk(),
                    I2sClock::Hsi16 => Some(crate::rcc::HSI_FREQ),
                    I2sClock::Ckin => rcc.i2s_ckin(),
                }
            }
            fn apply_clock(_clock: I2sClock, _rcc: &mut Rcc) {
                MASTER_APPLY_COUNT.fetch_add(1, Ordering::SeqCst);
            }
        }
        impl sealed::Instance for MasterCheckI2s {
            const TX_REQUEST: Request = Request::Spi1Tx;
            const RX_REQUEST: Request = Request::Spi1Rx;
        }
        impl Instance for MasterCheckI2s {}

        let mut rcc = dummy_rcc(); // PCLK = 57.333 MHz, PLLP = None

        // 1. Missing PLLP clock -> MissingKernelClock, apply_clock NOT called.
        let err = MasterCheckI2s::default()
            .i2s_master_tx(
                DummyI2sPin,
                DummyI2sPin,
                DummyI2sPin,
                NoMck,
                &MasterConfig::new(I2sClock::Pllp, Prescaler::SampleRate(HertzU32::kHz(48))),
                &mut rcc,
            )
            .unwrap_err();
        assert_eq!(err, ConfigError::MissingKernelClock(I2sClock::Pllp));
        assert_eq!(MASTER_APPLY_COUNT.load(Ordering::SeqCst), 0);

        // 2. HSI16 (16 MHz) < PCLK (57.333 MHz) -> KernelClockBelowPclk, apply_clock NOT called.
        let err = MasterCheckI2s::default()
            .i2s_master_tx(
                DummyI2sPin,
                DummyI2sPin,
                DummyI2sPin,
                NoMck,
                &MasterConfig::new(I2sClock::Hsi16, Prescaler::SampleRate(HertzU32::kHz(48))),
                &mut rcc,
            )
            .unwrap_err();
        assert_eq!(
            err,
            ConfigError::KernelClockBelowPclk {
                kernel_hz: 16_000_000,
                pclk_hz: 57_333_333,
            }
        );
        assert_eq!(MASTER_APPLY_COUNT.load(Ordering::SeqCst), 0);

        // 3. Prescaler error (0 Hz target) -> InvalidPrescaler, apply_clock NOT called.
        let err = MasterCheckI2s::default()
            .i2s_master_rx(
                DummyI2sPin,
                DummyI2sPin,
                DummyI2sPin,
                NoMck,
                &MasterConfig::new(
                    I2sClock::Sysclk,
                    Prescaler::SampleRate(HertzU32::from_raw(0)),
                ),
                &mut rcc,
            )
            .unwrap_err();
        assert_eq!(err, ConfigError::InvalidPrescaler);
        assert_eq!(MASTER_APPLY_COUNT.load(Ordering::SeqCst), 0);

        // 4. Slave mode unconditionally routes Sysclk (`f_I2SxCLK >= f_PCLK`).
        struct SlaveCheckI2s {
            rb: MaybeUninit<crate::pac::spi1::RegisterBlock>,
        }
        impl Default for SlaveCheckI2s {
            fn default() -> Self {
                Self {
                    rb: MaybeUninit::zeroed(),
                }
            }
        }
        impl core::ops::Deref for SlaveCheckI2s {
            type Target = crate::pac::spi1::RegisterBlock;
            fn deref(&self) -> &Self::Target {
                unsafe { self.rb.assume_init_ref() }
            }
        }
        impl ResetEnable for SlaveCheckI2s {
            fn enable(_rcc: &mut Rcc) {}
            fn disable(_rcc: &mut Rcc) {}
            fn reset(_rcc: &mut Rcc) {}
        }
        impl I2sClockExt for SlaveCheckI2s {
            fn resolve_clock(_clock: I2sClock, rcc: &Rcc) -> Option<HertzU32> {
                Some(rcc.sysclk())
            }
            fn apply_clock(clock: I2sClock, _rcc: &mut Rcc) {
                SLAVE_APPLIED_CLOCK.store(u8::from(clock), Ordering::SeqCst);
            }
        }
        impl sealed::Instance for SlaveCheckI2s {
            const TX_REQUEST: Request = Request::Spi1Tx;
            const RX_REQUEST: Request = Request::Spi1Rx;
        }
        impl Instance for SlaveCheckI2s {}

        let _slave_tx = SlaveCheckI2s::default().i2s_slave_tx(
            DummyI2sPin,
            DummyI2sPin,
            DummyI2sPin,
            &SlaveConfig::new(),
            &mut rcc,
        );
        assert_eq!(
            SLAVE_APPLIED_CLOCK.load(Ordering::SeqCst),
            u8::from(I2sClock::Sysclk)
        );
    }

    #[test]
    fn test_blocking_tx_write_and_rx_read_and_errors() {
        // Blocking TX write with TXE = 1 writes raw half-words and enables I2SE.
        let mut tx = mock_i2s_tx();
        let sr_ptr = tx.i2s.sr().as_ptr();
        unsafe { core::ptr::write_volatile(sr_ptr, 1 << 1) }; // TXE = 1
        tx.write(&[-1i16, 0x1234i16]).unwrap();
        assert!(tx.is_enabled());
        assert_eq!(tx.i2s.dr().read().dr().bits(), 0x1234);

        // TX UDR and FRE errors
        unsafe { core::ptr::write_volatile(sr_ptr, 1 << 3) }; // UDR = 1
        assert_eq!(tx.write(&[0u16]), Err(Error::Underrun));
        unsafe { core::ptr::write_volatile(sr_ptr, 1 << 8) }; // FRE = 1
        assert_eq!(tx.write(&[0u16]), Err(Error::FrameFormat));

        // Blocking RX read with RXNE = 1 reads DR into i16/u16 slice.
        let i2s = MockI2s::default();
        write_i2scfgr(
            &i2s,
            crate::pac::spi1::i2scfgr::I2SCFG::MasterRx,
            Standard::Philips,
            DataFormat::Data16Channel16,
            ClockPolarity::IdleLow,
            false,
        );
        let mut rx: I2sRx<MockI2s> = I2sRx {
            i2s,
            kernel_clock: Some(HertzU32::MHz(86)),
            real_sample_rate: Some(HertzU32::from_raw(47_991)),
            standard: Standard::Philips,
            data_format: DataFormat::Data16Channel16,
            disable_poll_limit: 0,
            disable_delay_cycles: 0,
            _dir: PhantomData,
        };
        let rx_sr_ptr = rx.i2s.sr().as_ptr();
        rx.i2s.dr().write(|w| w.dr().set(0xFFFE));
        unsafe { core::ptr::write_volatile(rx_sr_ptr, 1 << 0) }; // RXNE = 1
        let mut out = [0i16; 2];
        rx.read(&mut out).unwrap();
        assert!(rx.is_enabled());
        assert_eq!(out, [-2i16, -2i16]);

        // RX OVR and FRE errors
        unsafe { core::ptr::write_volatile(rx_sr_ptr, 1 << 6) }; // OVR = 1
        assert_eq!(rx.read(&mut out), Err(Error::Overrun));
        unsafe { core::ptr::write_volatile(rx_sr_ptr, 1 << 8) }; // FRE = 1
        assert_eq!(rx.read(&mut out), Err(Error::FrameFormat));
    }

    #[test]
    fn test_init_master_precomputes_disable_cycles() {
        let mut rcc = dummy_rcc(); // SYSCLK = PCLK = 57_333_333 Hz, MockI2s kernel = 86 MHz
        let tx = MockI2s::default()
            .i2s_master_tx(
                DummyI2sPin,
                DummyI2sPin,
                DummyI2sPin,
                NoMck,
                &MasterConfig::new(I2sClock::Pllp, Prescaler::SampleRate(HertzU32::kHz(48))),
                &mut rcc,
            )
            .unwrap();
        // 86 MHz / (32 * 48 kHz) = 55.99 -> d = 56 (div=28, odd=0):
        // 17 bit-clocks = 952 kernel cycles -> ceil(952 * 57_333_333 / 86_000_000) = 635 SYSCLK cycles.
        assert_eq!(tx.disable_delay_cycles, 635);
        assert_eq!(tx.disable_poll_limit, 672);

        // Master RX in Data16Channel32 Philips precomputes 1 bit-clock holdoff; LsbJustified = 0.
        let rx_philips = MockI2s::default()
            .i2s_master_rx(
                DummyI2sPin,
                DummyI2sPin,
                DummyI2sPin,
                NoMck,
                &MasterConfig::new(I2sClock::Pllp, Prescaler::SampleRate(HertzU32::kHz(48)))
                    .data_format(DataFormat::Data16Channel32),
                &mut rcc,
            )
            .unwrap();
        assert!(rx_philips.disable_delay_cycles > 0);
        assert_eq!(rx_philips.disable_poll_limit, 0);

        let rx_lsb = MockI2s::default()
            .i2s_master_rx(
                DummyI2sPin,
                DummyI2sPin,
                DummyI2sPin,
                NoMck,
                &MasterConfig::new(I2sClock::Pllp, Prescaler::SampleRate(HertzU32::kHz(48)))
                    .standard(Standard::LsbJustified)
                    .data_format(DataFormat::Data16Channel32),
                &mut rcc,
            )
            .unwrap();
        assert_eq!(rx_lsb.disable_delay_cycles, 0);
    }
}
