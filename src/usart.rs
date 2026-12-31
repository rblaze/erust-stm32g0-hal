//! Asynchronous `USART` driver (`USART1`–`USART4`, plus `USART5`/`USART6` on `stm32g0b1`).
//!
//! # Hardware Capability Tiers
//!
//! RM0444 Tables 183–184 split STM32G0 `USART` peripherals into two tiers:
//!
//! - **Full (`FullInstance`)**: `USART1` and `USART2` on `stm32g071`; `USART1`, `USART2`, and
//!   `USART3` on `stm32g0b1`. Support 8-byte `TX`/`RX` FIFOs, `USART_PRESC` input prescaling,
//!   and independent `RCC_CCIPR.USARTxSEL` kernel clock selection via
//!   [`FullUsartExt::constrain_full`].
//! - **Basic (`Instance`)**: `USART3` and `USART4` on `stm32g071`; `USART4`, `USART5`, and
//!   `USART6` on `stm32g0b1`. Clocked strictly from `PCLK` without FIFOs or `USART_PRESC`.
//!
//! # Ownership & Splitting
//!
//! [`Usart::split`] divides the peripheral into independent [`Tx`] and [`Rx`] handles that can
//! move into separate contexts (such as an interrupt handler and a main loop). Shared
//! read-modify-write control registers (`CR1` and `CR3`) are serialized inside
//! `critical_section::with`. Both [`Tx`] and [`Rx`] implement `embedded-io` traits and
//! `DMA` targets ([`dma::TxTarget<u8>`] and [`dma::RxTarget<u8>`]).

use core::convert::Infallible;
use core::fmt;
use core::marker::PhantomData;

use fugit::HertzU32;
use thiserror::Error;

use crate::dma::transfer::sealed as transfer_sealed;
use crate::dma::{self, Request};
#[cfg(not(feature = "stm32g0b1"))]
use crate::gpio::gpioa::PA5;
use crate::gpio::gpioa::{PA0, PA1, PA2, PA3, PA9, PA10, PA14, PA15};
#[cfg(feature = "stm32g0b1")]
use crate::gpio::gpioa::{PA4, PA5};
use crate::gpio::gpiob::{PB0, PB2, PB6, PB7, PB8, PB9, PB10, PB11};
#[cfg(feature = "stm32g0b1")]
use crate::gpio::gpiob::{PB1, PB3, PB4};
#[cfg(feature = "stm32g0b1")]
use crate::gpio::gpioc::{PC0, PC1, PC12};
use crate::gpio::gpioc::{PC4, PC5, PC10, PC11};
#[cfg(feature = "stm32g0b1")]
use crate::gpio::gpiod::{PD2, PD3};
use crate::gpio::gpiod::{PD5, PD6, PD8, PD9};
#[cfg(feature = "stm32g0b1")]
use crate::gpio::gpioe::{PE8, PE9, PE10, PE11};
#[cfg(feature = "stm32g0b1")]
use crate::gpio::gpiof::{PF9, PF10};
use crate::gpio::{AltFunction, Pull, Speed};
use crate::pac::usart1::cr1::{M0, M1};
use crate::pac::usart1::cr3::{RXFTCFG, TXFTCFG};
use crate::pac::usart1::presc::PRESCALER;
use crate::pac::usart1::{BRR, RDR, RegisterBlock as FullRegisterBlock, TDR};
#[cfg(feature = "stm32g071")]
use crate::pac::usart3::RegisterBlock as BasicRegisterBlock;
#[cfg(feature = "stm32g0b1")]
use crate::pac::usart4::RegisterBlock as BasicRegisterBlock;
use crate::pac::{USART1, USART2, USART3, USART4};
#[cfg(feature = "stm32g0b1")]
use crate::pac::{USART5, USART6};
use crate::rcc::Rcc;
use crate::rcc::usart::{UsartClock, UsartClockExt};

/// Payload data bits per frame (excluding parity).
///
/// Enabling [`Parity::Even`] or [`Parity::Odd`] automatically adds one parity bit to the
/// hardware word length (`M[1:0]` per RM0444 §33.5.12). In 7-bit + parity mode, bit 7 is
/// masked off on receive so only payload bits are returned.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, Default)]
pub enum DataBits {
    Bits7,
    #[default]
    Bits8,
}

/// Frame parity control (`USART_CR1.{PCE, PS}`).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, Default)]
pub enum Parity {
    #[default]
    None,
    Even,
    Odd,
}

/// Number of stop bits per frame (`USART_CR2.STOP`).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, Default)]
pub enum StopBits {
    #[default]
    Stop1,
    Stop2,
}

/// Receiver oversampling factor (`USART_CR1.OVER8`).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, Default)]
pub enum Oversampling {
    #[default]
    By16,
    By8,
}

/// Bit shift order within each frame (`USART_CR2.MSBFIRST`).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, Default)]
pub enum BitOrder {
    #[default]
    LsbFirst,
    MsbFirst,
}

/// Receive FIFO interrupt threshold (`USART_CR3.RXFTCFG`) on full-feature instances.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, Default)]
pub enum RxFifoThreshold {
    Eighth,
    Quarter,
    #[default]
    Half,
    ThreeQuarters,
    SevenEighths,
    Full,
}

impl From<RxFifoThreshold> for RXFTCFG {
    fn from(threshold: RxFifoThreshold) -> Self {
        match threshold {
            RxFifoThreshold::Eighth => Self::Depth1_8,
            RxFifoThreshold::Quarter => Self::Depth1_4,
            RxFifoThreshold::Half => Self::Depth1_2,
            RxFifoThreshold::ThreeQuarters => Self::Depth3_4,
            RxFifoThreshold::SevenEighths => Self::Depth7_8,
            RxFifoThreshold::Full => Self::Full,
        }
    }
}

/// Transmit FIFO interrupt threshold (`USART_CR3.TXFTCFG`) on full-feature instances.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, Default)]
pub enum TxFifoThreshold {
    Eighth,
    Quarter,
    #[default]
    Half,
    ThreeQuarters,
    SevenEighths,
    Empty,
}

impl From<TxFifoThreshold> for TXFTCFG {
    fn from(threshold: TxFifoThreshold) -> Self {
        match threshold {
            TxFifoThreshold::Eighth => Self::Depth1_8,
            TxFifoThreshold::Quarter => Self::Depth1_4,
            TxFifoThreshold::Half => Self::Depth1_2,
            TxFifoThreshold::ThreeQuarters => Self::Depth3_4,
            TxFifoThreshold::SevenEighths => Self::Depth7_8,
            TxFifoThreshold::Empty => Self::Empty,
        }
    }
}

/// Hardware FIFO configuration for full-feature instances (`USART_CR1.FIFOEN` and `USART_CR3`).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct FifoConfig {
    tx_threshold: TxFifoThreshold,
    rx_threshold: RxFifoThreshold,
}

impl Default for FifoConfig {
    fn default() -> Self {
        Self::new()
    }
}

impl FifoConfig {
    /// Creates a FIFO configuration with 1/2-depth thresholds for both `TX` and `RX`.
    #[must_use]
    pub const fn new() -> Self {
        Self {
            tx_threshold: TxFifoThreshold::Half,
            rx_threshold: RxFifoThreshold::Half,
        }
    }

    #[must_use]
    pub const fn tx_threshold(self, threshold: TxFifoThreshold) -> Self {
        Self {
            tx_threshold: threshold,
            ..self
        }
    }

    #[must_use]
    pub const fn rx_threshold(self, threshold: RxFifoThreshold) -> Self {
        Self {
            rx_threshold: threshold,
            ..self
        }
    }
}

/// Asynchronous `USART` frame, electrical, and pin configuration.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Config {
    baudrate: u32,
    data_bits: DataBits,
    parity: Parity,
    stop_bits: StopBits,
    oversampling: Oversampling,
    bit_order: BitOrder,
    swap_tx_rx: bool,
    invert_tx: bool,
    invert_rx: bool,
    invert_data: bool,
    one_bit_sampling: bool,
    overrun_detection: bool,
    dma_disable_on_rx_error: bool,
    rx_pull: Pull,
    tx_speed: Speed,
    tx_enabled: bool,
    rx_enabled: bool,
}

impl Config {
    /// Creates an 8N1 configuration with 16x oversampling, LSB-first order, floating `RX`,
    /// low-speed `TX`, overrun detection enabled, and both `TX` and `RX` enabled.
    #[must_use]
    pub const fn new(baudrate: u32) -> Self {
        Self {
            baudrate,
            data_bits: DataBits::Bits8,
            parity: Parity::None,
            stop_bits: StopBits::Stop1,
            oversampling: Oversampling::By16,
            bit_order: BitOrder::LsbFirst,
            swap_tx_rx: false,
            invert_tx: false,
            invert_rx: false,
            invert_data: false,
            one_bit_sampling: false,
            overrun_detection: true,
            dma_disable_on_rx_error: true,
            rx_pull: Pull::Floating,
            tx_speed: Speed::LowSpeed,
            tx_enabled: true,
            rx_enabled: true,
        }
    }

    #[must_use]
    pub const fn data_bits(self, data_bits: DataBits) -> Self {
        Self { data_bits, ..self }
    }

    #[must_use]
    pub const fn parity(self, parity: Parity) -> Self {
        Self { parity, ..self }
    }

    #[must_use]
    pub const fn stop_bits(self, stop_bits: StopBits) -> Self {
        Self { stop_bits, ..self }
    }

    #[must_use]
    pub const fn oversampling(self, oversampling: Oversampling) -> Self {
        Self {
            oversampling,
            ..self
        }
    }

    #[must_use]
    pub const fn bit_order(self, bit_order: BitOrder) -> Self {
        Self { bit_order, ..self }
    }

    /// Swaps the hardware `TX` and `RX` pin functions (`USART_CR2.SWAP`).
    ///
    /// When enabled, `rx_pull` and `tx_speed` follow the swapped functional directions.
    #[must_use]
    pub const fn swap_tx_rx(self, swap: bool) -> Self {
        Self {
            swap_tx_rx: swap,
            ..self
        }
    }

    #[must_use]
    pub const fn invert_tx(self, invert: bool) -> Self {
        Self {
            invert_tx: invert,
            ..self
        }
    }

    #[must_use]
    pub const fn invert_rx(self, invert: bool) -> Self {
        Self {
            invert_rx: invert,
            ..self
        }
    }

    #[must_use]
    pub const fn invert_data(self, invert: bool) -> Self {
        Self {
            invert_data: invert,
            ..self
        }
    }

    /// Selects single-sample mode (`USART_CR3.ONEBIT = 1`) instead of 3-sample majority vote.
    ///
    /// Single-sample mode increases clock-deviation tolerance on clean lines but disables
    /// noise-error (`NE`) detection (RM0444 §33.5.6).
    #[must_use]
    pub const fn one_bit_sampling(self, one_bit: bool) -> Self {
        Self {
            one_bit_sampling: one_bit,
            ..self
        }
    }

    /// Enables or disables overrun error detection (`!USART_CR3.OVRDIS`).
    #[must_use]
    pub const fn overrun_detection(self, enable: bool) -> Self {
        Self {
            overrun_detection: enable,
            ..self
        }
    }

    /// Controls whether hardware disables `RX` `DMA` requests after a reception error
    /// (`USART_CR3.DDRE`).
    #[must_use]
    pub const fn dma_disable_on_rx_error(self, disable: bool) -> Self {
        Self {
            dma_disable_on_rx_error: disable,
            ..self
        }
    }

    #[must_use]
    pub const fn rx_pull(self, pull: Pull) -> Self {
        Self {
            rx_pull: pull,
            ..self
        }
    }

    #[must_use]
    pub const fn tx_speed(self, speed: Speed) -> Self {
        Self {
            tx_speed: speed,
            ..self
        }
    }

    #[must_use]
    pub const fn tx_enabled(self, enable: bool) -> Self {
        Self {
            tx_enabled: enable,
            ..self
        }
    }

    #[must_use]
    pub const fn rx_enabled(self, enable: bool) -> Self {
        Self {
            rx_enabled: enable,
            ..self
        }
    }
}

/// Errors returned while validating `USART` configuration.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, Error)]
#[non_exhaustive]
pub enum ConfigError {
    #[error("USART baud rate must be non-zero")]
    ZeroBaudRate,
    #[error("USART baud rate is out of range for the active kernel clock")]
    BaudRateOutOfRange,
    #[error("USART requires at least one TX or RX pin")]
    NoPins,
}

/// `USART` reception error flags.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, Error)]
#[non_exhaustive]
pub enum Error {
    #[error("USART receive overrun")]
    Overrun,
    #[error("USART framing error")]
    Framing,
    #[error("USART noise error")]
    Noise,
    #[error("USART parity error")]
    Parity,
}

impl embedded_io::Error for Error {
    fn kind(&self) -> embedded_io::ErrorKind {
        match self {
            Self::Overrun => embedded_io::ErrorKind::Other,
            Self::Framing | Self::Noise | Self::Parity => embedded_io::ErrorKind::InvalidData,
        }
    }
}

/// Interrupt events associated with the `USART` transmitter.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub enum TxEvent {
    /// `TXE` / `TXFNF` (transmit data register empty or `TXFIFO` not full).
    TxEmpty,
    /// `TC` (last frame and stop bit shifted out onto the wire).
    TransferComplete,
}

/// Interrupt events associated with the `USART` receiver.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub enum RxEvent {
    /// `RXNE` / `RXFNE` (received data ready to read, or `ORE` when overrun is enabled).
    RxNotEmpty,
    /// `IDLE` (idle line detected).
    Idle,
    /// `PE` (parity error).
    ParityError,
    /// `EIE` (framing, noise, or overrun error in multibuffer / `DMA` reception).
    Error,
}

/// `TX` FIFO interrupt events available on [`FullInstance`] peripherals.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub enum TxFifoEvent {
    /// `TXFE` (`TXFIFO` completely empty).
    Empty,
    /// `TXFT` (`TXFIFO` reached `TXFTCFG` threshold).
    Threshold,
}

/// `RX` FIFO interrupt events available on [`FullInstance`] peripherals.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub enum RxFifoEvent {
    /// `RXFT` (`RXFIFO` reached `RXFTCFG` threshold).
    Threshold,
    /// `RXFF` (`RXFIFO` full).
    Full,
}

/// Placeholder omitting the `TX` pin when constructing an `RX`-only `USART` (or a swapped
/// `TX`-only configuration).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, Default)]
pub struct NoTx;

/// Placeholder omitting the `RX` pin when constructing a `TX`-only `USART` (or a swapped
/// `RX`-only configuration).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, Default)]
pub struct NoRx;

mod sealed {
    use core::ops::Deref;

    use super::{Config, FullRegisterBlock, Request, RxEvent, TxEvent};
    use crate::gpio::{Pull, Speed};
    use crate::pac::usart1::{BRR, RDR, TDR};
    use crate::rcc::{Rcc, ResetEnable};

    /// Snapshot of common `USART_ISR` status flags shared across full and basic instances.
    #[derive(Debug, Clone, Copy, PartialEq, Eq)]
    pub struct IsrFlags {
        pub tx_ready: bool,
        pub rx_ready: bool,
        pub tc: bool,
        pub idle: bool,
        pub ore: bool,
        pub fe: bool,
        pub pe: bool,
        pub ne: bool,
    }

    impl IsrFlags {
        #[inline(always)]
        pub(super) fn has_immediate_rx_error(self) -> bool {
            self.ore || (self.rx_ready && (self.fe || self.pe || self.ne))
        }
    }

    pub trait UsartRegs {
        fn brr(&self) -> &BRR;
        fn rdr(&self) -> &RDR;
        fn tdr(&self) -> &TDR;
        fn isr_flags(&self) -> IsrFlags;
        fn configure_basic(
            &self,
            config: &Config,
            brr: u16,
            enable_te: bool,
            enable_re: bool,
        ) -> u8;
        fn set_te(&self, enable: bool);
        fn is_te_enabled(&self) -> bool;
        fn set_re(&self, enable: bool);
        fn is_re_enabled(&self) -> bool;
        fn set_tx_event(&self, event: TxEvent, enable: bool);
        fn is_tx_event_enabled(&self, event: TxEvent) -> bool;
        fn set_rx_event(&self, event: RxEvent, enable: bool);
        fn is_rx_event_enabled(&self, event: RxEvent) -> bool;
        fn set_dmat(&self, enable: bool);
        fn set_dmar(&self, enable: bool);
        fn read_cr3_sync(&self);
        fn clear_tccf(&self);
        fn clear_orecf(&self);
        fn clear_idlecf(&self);
        fn clear_pecf(&self);
        fn clear_rx_frame_errors(&self);
        fn clear_all_rx_errors(&self);
        fn clear_multibuffer_errors(&self);
        fn send_break(&self);
        fn flush_rx(&self);
    }

    pub trait Instance: Deref<Target = Self::Regs> + ResetEnable {
        type Regs: UsartRegs;

        const TX_REQUEST: Request;
        const RX_REQUEST: Request;

        fn ptr() -> *const Self::Regs;
        fn select_pclk(_rcc: &mut Rcc) {}
    }

    pub trait FullInstance: Instance<Regs = FullRegisterBlock> {
        fn resolve_clock(clock: super::UsartClock, rcc: &Rcc) -> super::HertzU32;
        fn apply_clock(clock: super::UsartClock, rcc: &mut Rcc);
    }

    pub trait TxPin<U> {
        const IS_PRESENT: bool;
        fn setup(&mut self, speed: Speed, pull: Pull);
    }

    pub trait RxPin<U> {
        const IS_PRESENT: bool;
        fn setup(&mut self, speed: Speed, pull: Pull);
    }
}

/// Marker trait for `USART` peripheral instances (`USART1`–`USART4`, plus `USART5`/`USART6`
/// on `stm32g0b1`).
pub trait Instance: sealed::Instance {}

/// Marker trait for full-feature `USART` instances with FIFOs, `USART_PRESC`, and independent
/// kernel clocks (`USART1`–`USART2` on `stm32g071`, `USART1`–`USART3` on `stm32g0b1`).
pub trait FullInstance: sealed::FullInstance + Instance {}

/// Marker trait for GPIO pins usable on a `USART` `TX` pad (and [`NoTx`]).
pub trait TxPin<U>: sealed::TxPin<U> {}

/// Marker trait for GPIO pins usable on a `USART` `RX` pad (and [`NoRx`]).
pub trait RxPin<U>: sealed::RxPin<U> {}

impl<U> sealed::TxPin<U> for NoTx {
    const IS_PRESENT: bool = false;
    fn setup(&mut self, _speed: Speed, _pull: Pull) {}
}
impl<U> TxPin<U> for NoTx {}

impl<U> sealed::RxPin<U> for NoRx {
    const IS_PRESENT: bool = false;
    fn setup(&mut self, _speed: Speed, _pull: Pull) {}
}
impl<U> RxPin<U> for NoRx {}

macro_rules! impl_usart_regs {
    ($RB:ty, tx: $tx:ident, rx: $rx:ident, tier: $tier:ident) => {
        impl sealed::UsartRegs for $RB {
            #[inline(always)]
            fn brr(&self) -> &BRR {
                Self::brr(self)
            }

            #[inline(always)]
            fn rdr(&self) -> &RDR {
                Self::rdr(self)
            }

            #[inline(always)]
            fn tdr(&self) -> &TDR {
                Self::tdr(self)
            }

            #[inline(always)]
            fn isr_flags(&self) -> sealed::IsrFlags {
                let status = self.isr().read();
                sealed::IsrFlags {
                    tx_ready: status.$tx().is_not_full(),
                    rx_ready: status.$rx().is_data_ready(),
                    tc: status.tc().is_tx_complete(),
                    idle: status.idle().is_idle(),
                    ore: status.ore().is_overrun(),
                    fe: status.fe().is_error(),
                    pe: status.pe().is_error(),
                    ne: status.ne().is_noise(),
                }
            }

            fn configure_basic(
                &self,
                config: &Config,
                brr: u16,
                enable_te: bool,
                enable_re: bool,
            ) -> u8 {
                let (m1, m0, rx_mask) = encode_frame_bits(config.data_bits, config.parity);

                self.cr1().write(|w| {
                    let w = w.m1().variant(m1).m0().variant(m0);
                    let w = match config.parity {
                        Parity::None => w.pce().disabled(),
                        Parity::Even => w.pce().enabled().ps().even(),
                        Parity::Odd => w.pce().enabled().ps().odd(),
                    };
                    let w = match config.oversampling {
                        Oversampling::By16 => w.over8().oversampling16(),
                        Oversampling::By8 => w.over8().oversampling8(),
                    };
                    impl_usart_regs!(@disable_fifo w, $tier)
                });

                self.cr2().write(|w| {
                    let w = match config.stop_bits {
                        StopBits::Stop1 => w.stop().stop1(),
                        StopBits::Stop2 => w.stop().stop2(),
                    };
                    let w = match config.bit_order {
                        BitOrder::LsbFirst => w.msbfirst().lsb(),
                        BitOrder::MsbFirst => w.msbfirst().msb(),
                    };
                    w.swap()
                        .bit(config.swap_tx_rx)
                        .txinv()
                        .bit(config.invert_tx)
                        .rxinv()
                        .bit(config.invert_rx)
                        .datainv()
                        .bit(config.invert_data)
                });

                self.cr3().write(|w| {
                    let w = if config.one_bit_sampling {
                        w.onebit().sample1()
                    } else {
                        w.onebit().sample3()
                    };
                    let w = if config.overrun_detection {
                        w.ovrdis().enabled()
                    } else {
                        w.ovrdis().disabled()
                    };
                    if config.dma_disable_on_rx_error {
                        w.ddre().disabled()
                    } else {
                        w.ddre().not_disabled()
                    }
                });

                self.brr().write(|w| w.brr().set(brr));
                self.cr1().modify(|_, w| w.ue().enabled());
                if enable_te || enable_re {
                    self.cr1().modify(|_, w| {
                        let w = if enable_te { w.te().enabled() } else { w };
                        if enable_re { w.re().enabled() } else { w }
                    });
                }

                rx_mask
            }

            #[inline(always)]
            fn set_te(&self, enable: bool) {
                critical_section::with(|_| {
                    self.cr1().modify(|_, w| {
                        if enable {
                            w.te().enabled()
                        } else {
                            w.te().disabled()
                        }
                    });
                });
            }

            #[inline(always)]
            fn is_te_enabled(&self) -> bool {
                self.cr1().read().te().is_enabled()
            }

            #[inline(always)]
            fn set_re(&self, enable: bool) {
                critical_section::with(|_| {
                    self.cr1().modify(|_, w| {
                        if enable {
                            w.re().enabled()
                        } else {
                            w.re().disabled()
                        }
                    });
                });
            }

            #[inline(always)]
            fn is_re_enabled(&self) -> bool {
                self.cr1().read().re().is_enabled()
            }

            #[inline(always)]
            fn set_tx_event(&self, event: TxEvent, enable: bool) {
                critical_section::with(|_| {
                    self.cr1().modify(|_, w| match event {
                        TxEvent::TxEmpty => {
                            if enable {
                                w.txeie().enabled()
                            } else {
                                w.txeie().disabled()
                            }
                        }
                        TxEvent::TransferComplete => {
                            if enable {
                                w.tcie().enabled()
                            } else {
                                w.tcie().disabled()
                            }
                        }
                    });
                });
            }

            #[inline(always)]
            fn is_tx_event_enabled(&self, event: TxEvent) -> bool {
                let cr1 = self.cr1().read();
                match event {
                    TxEvent::TxEmpty => cr1.txeie().is_enabled(),
                    TxEvent::TransferComplete => cr1.tcie().is_enabled(),
                }
            }

            #[inline(always)]
            fn set_rx_event(&self, event: RxEvent, enable: bool) {
                critical_section::with(|_| match event {
                    RxEvent::RxNotEmpty => {
                        self.cr1().modify(|_, w| {
                            if enable {
                                w.rxneie().enabled()
                            } else {
                                w.rxneie().disabled()
                            }
                        });
                    }
                    RxEvent::Idle => {
                        self.cr1().modify(|_, w| {
                            if enable {
                                w.idleie().enabled()
                            } else {
                                w.idleie().disabled()
                            }
                        });
                    }
                    RxEvent::ParityError => {
                        self.cr1().modify(|_, w| {
                            if enable {
                                w.peie().enabled()
                            } else {
                                w.peie().disabled()
                            }
                        });
                    }
                    RxEvent::Error => {
                        self.cr3().modify(|_, w| {
                            if enable {
                                w.eie().enabled()
                            } else {
                                w.eie().disabled()
                            }
                        });
                    }
                });
            }

            #[inline(always)]
            fn is_rx_event_enabled(&self, event: RxEvent) -> bool {
                match event {
                    RxEvent::RxNotEmpty => self.cr1().read().rxneie().is_enabled(),
                    RxEvent::Idle => self.cr1().read().idleie().is_enabled(),
                    RxEvent::ParityError => self.cr1().read().peie().is_enabled(),
                    RxEvent::Error => self.cr3().read().eie().is_enabled(),
                }
            }

            #[inline(always)]
            fn set_dmat(&self, enable: bool) {
                critical_section::with(|_| {
                    self.cr3().modify(|_, w| {
                        if enable {
                            w.dmat().enabled()
                        } else {
                            w.dmat().disabled()
                        }
                    });
                });
            }

            #[inline(always)]
            fn set_dmar(&self, enable: bool) {
                critical_section::with(|_| {
                    self.cr3().modify(|_, w| {
                        if enable {
                            w.dmar().enabled()
                        } else {
                            w.dmar().disabled()
                        }
                    });
                });
            }

            #[inline(always)]
            fn read_cr3_sync(&self) {
                let _ = self.cr3().read();
            }

            #[inline(always)]
            fn clear_tccf(&self) {
                self.icr().write(|w| w.tccf().clear());
            }

            #[inline(always)]
            fn clear_orecf(&self) {
                self.icr().write(|w| w.orecf().clear());
            }

            #[inline(always)]
            fn clear_idlecf(&self) {
                self.icr().write(|w| w.idlecf().clear());
            }

            #[inline(always)]
            fn clear_pecf(&self) {
                self.icr().write(|w| w.pecf().clear());
            }

            #[inline(always)]
            fn clear_rx_frame_errors(&self) {
                self.icr()
                    .write(|w| w.fecf().clear().pecf().clear().necf().clear());
            }

            #[inline(always)]
            fn clear_all_rx_errors(&self) {
                self.icr()
                    .write(|w| w.orecf().clear().fecf().clear().pecf().clear().necf().clear());
            }

            #[inline(always)]
            fn clear_multibuffer_errors(&self) {
                self.icr()
                    .write(|w| w.orecf().clear().fecf().clear().necf().clear());
            }

            #[inline(always)]
            fn send_break(&self) {
                self.rqr().write(|w| w.sbkrq().break_());
            }

            #[inline(always)]
            fn flush_rx(&self) {
                self.rqr().write(|w| w.rxfrq().discard());
            }
        }
    };
    (@disable_fifo $w:ident, full) => {
        $w.fifoen().disabled()
    };
    (@disable_fifo $w:ident, basic) => {
        $w
    };
}

impl_usart_regs!(FullRegisterBlock, tx: txfnf, rx: rxfne, tier: full);
impl_usart_regs!(BasicRegisterBlock, tx: txe, rx: rxne, tier: basic);

#[inline(always)]
fn data_sync_barrier() {
    #[cfg(target_arch = "arm")]
    cortex_m::asm::dsb();
    #[cfg(not(target_arch = "arm"))]
    core::sync::atomic::compiler_fence(core::sync::atomic::Ordering::SeqCst);
}

const PRESCALERS: [(PRESCALER, u32); 12] = [
    (PRESCALER::Div1, 1),
    (PRESCALER::Div2, 2),
    (PRESCALER::Div4, 4),
    (PRESCALER::Div6, 6),
    (PRESCALER::Div8, 8),
    (PRESCALER::Div10, 10),
    (PRESCALER::Div12, 12),
    (PRESCALER::Div16, 16),
    (PRESCALER::Div32, 32),
    (PRESCALER::Div64, 64),
    (PRESCALER::Div128, 128),
    (PRESCALER::Div256, 256),
];

fn compute_baud_candidates(
    kernel_clk: HertzU32,
    baudrate: u32,
    oversampling: Oversampling,
    candidates: &[(PRESCALER, u32)],
) -> Result<(PRESCALER, u16), ConfigError> {
    if baudrate == 0 {
        return Err(ConfigError::ZeroBaudRate);
    }

    let num = match oversampling {
        Oversampling::By16 => u64::from(kernel_clk.to_Hz()),
        Oversampling::By8 => u64::from(kernel_clk.to_Hz()) * 2,
    };

    for &(prescaler, div) in candidates {
        let den = u64::from(baudrate) * u64::from(div);
        let usartdiv = (num + den / 2) / den;
        if usartdiv < 16 {
            // Larger prescalers only reduce USARTDIV further.
            return Err(ConfigError::BaudRateOutOfRange);
        }
        if usartdiv <= u64::from(u16::MAX) {
            let brr = match oversampling {
                Oversampling::By16 => usartdiv as u16,
                // RM0444 §33.5.7: BRR[2:0] = USARTDIV[3:0] >> 1, BRR[3] must remain 0.
                Oversampling::By8 => ((usartdiv & 0xFFF0) | ((usartdiv & 0x000F) >> 1)) as u16,
            };
            return Ok((prescaler, brr));
        }
    }

    Err(ConfigError::BaudRateOutOfRange)
}

/// Computes `USART_BRR` for `baudrate` from `kernel_clk` assuming no input prescaler (`Div1`,
/// RM0444 §33.5.7).
fn compute_brr_div1(
    kernel_clk: HertzU32,
    baudrate: u32,
    oversampling: Oversampling,
) -> Result<u16, ConfigError> {
    compute_baud_candidates(kernel_clk, baudrate, oversampling, &PRESCALERS[..1])
        .map(|(_, brr)| brr)
}

/// Computes `(USART_PRESC, USART_BRR)` for `baudrate` from `kernel_clk` (RM0444 §33.5.7).
///
/// Picks the smallest prescaler in `USART_PRESC` whose rounded `USARTDIV` satisfies
/// `16 <= USARTDIV <= 65535`.
fn compute_baud(
    kernel_clk: HertzU32,
    baudrate: u32,
    oversampling: Oversampling,
) -> Result<(PRESCALER, u16), ConfigError> {
    compute_baud_candidates(kernel_clk, baudrate, oversampling, &PRESCALERS)
}

/// Returns `(M1, M0, rx_mask)` for payload width `data_bits` and `parity` (RM0444 §33.5.12).
#[must_use]
const fn encode_frame_bits(data_bits: DataBits, parity: Parity) -> (M1, M0, u8) {
    match (data_bits, parity) {
        (DataBits::Bits7, Parity::None) => (M1::Bit7, M0::Bit8, 0x7F),
        (DataBits::Bits7, Parity::Even | Parity::Odd) => (M1::M0, M0::Bit8, 0x7F),
        (DataBits::Bits8, Parity::None) => (M1::M0, M0::Bit8, 0xFF),
        (DataBits::Bits8, Parity::Even | Parity::Odd) => (M1::M0, M0::Bit9, 0xFF),
    }
}

/// Resolves `(enable_te, enable_re)` from pin presence, `SWAP`, and config flags.
fn resolve_directions(
    tx_present: bool,
    rx_present: bool,
    config: &Config,
) -> Result<(bool, bool), ConfigError> {
    if !tx_present && !rx_present {
        return Err(ConfigError::NoPins);
    }
    let has_tx = if config.swap_tx_rx {
        rx_present
    } else {
        tx_present
    };
    let has_rx = if config.swap_tx_rx {
        tx_present
    } else {
        rx_present
    };
    Ok((has_tx && config.tx_enabled, has_rx && config.rx_enabled))
}

struct FullInitParams {
    prescaler: PRESCALER,
    brr: u16,
    fifo: Option<FifoConfig>,
    enable_te: bool,
    enable_re: bool,
}

fn configure_full_registers(
    rb: &FullRegisterBlock,
    config: &Config,
    params: &FullInitParams,
) -> u8 {
    let (m1, m0, rx_mask) = encode_frame_bits(config.data_bits, config.parity);

    rb.cr1().write(|w| {
        let w = w.m1().variant(m1).m0().variant(m0);
        let w = match config.parity {
            Parity::None => w.pce().disabled(),
            Parity::Even => w.pce().enabled().ps().even(),
            Parity::Odd => w.pce().enabled().ps().odd(),
        };
        let w = match config.oversampling {
            Oversampling::By16 => w.over8().oversampling16(),
            Oversampling::By8 => w.over8().oversampling8(),
        };
        if params.fifo.is_some() {
            w.fifoen().enabled()
        } else {
            w.fifoen().disabled()
        }
    });

    rb.cr2().write(|w| {
        let w = match config.stop_bits {
            StopBits::Stop1 => w.stop().stop1(),
            StopBits::Stop2 => w.stop().stop2(),
        };
        let w = match config.bit_order {
            BitOrder::LsbFirst => w.msbfirst().lsb(),
            BitOrder::MsbFirst => w.msbfirst().msb(),
        };
        w.swap()
            .bit(config.swap_tx_rx)
            .txinv()
            .bit(config.invert_tx)
            .rxinv()
            .bit(config.invert_rx)
            .datainv()
            .bit(config.invert_data)
    });

    rb.cr3().write(|w| {
        let w = if config.one_bit_sampling {
            w.onebit().sample1()
        } else {
            w.onebit().sample3()
        };
        let w = if config.overrun_detection {
            w.ovrdis().enabled()
        } else {
            w.ovrdis().disabled()
        };
        let w = if config.dma_disable_on_rx_error {
            w.ddre().disabled()
        } else {
            w.ddre().not_disabled()
        };
        if let Some(fifo_cfg) = params.fifo {
            w.txftcfg()
                .variant(fifo_cfg.tx_threshold.into())
                .rxftcfg()
                .variant(fifo_cfg.rx_threshold.into())
        } else {
            w
        }
    });

    rb.presc()
        .write(|w| w.prescaler().variant(params.prescaler));

    rb.brr().write(|w| w.brr().set(params.brr));
    rb.cr1().modify(|_, w| w.ue().enabled());
    if params.enable_te || params.enable_re {
        rb.cr1().modify(|_, w| {
            let w = if params.enable_te {
                w.te().enabled()
            } else {
                w
            };
            if params.enable_re {
                w.re().enabled()
            } else {
                w
            }
        });
    }

    rx_mask
}

/// Extension trait initializing a `USART` peripheral from `PCLK` without FIFO mode.
pub trait UsartExt: Instance + Sized {
    /// Enables and resets the peripheral, selects `PCLK` on full-feature instances, configures
    /// `tx` and `rx` while `UE = 0`, and applies `config`.
    fn constrain<TX, RX>(
        self,
        tx: TX,
        rx: RX,
        config: &Config,
        rcc: &mut Rcc,
    ) -> Result<Usart<Self>, ConfigError>
    where
        TX: TxPin<Self>,
        RX: RxPin<Self>;
}

/// Extension trait initializing a full-feature `USART` peripheral with kernel clock and optional
/// FIFO configuration.
pub trait FullUsartExt: FullInstance + Sized {
    /// Configures a full-feature `USART` using `clock`, automatic `USART_PRESC` scaling, and
    /// optional hardware FIFO thresholds.
    fn constrain_full<TX, RX>(
        self,
        tx: TX,
        rx: RX,
        config: &Config,
        clock: UsartClock,
        fifo: Option<FifoConfig>,
        rcc: &mut Rcc,
    ) -> Result<Usart<Self>, ConfigError>
    where
        TX: TxPin<Self>,
        RX: RxPin<Self>;
}

fn init_pins<U: Instance, TX: TxPin<U>, RX: RxPin<U>>(
    mut tx: TX,
    mut rx: RX,
    config: &Config,
    rcc: &mut Rcc,
) {
    U::enable(rcc);
    U::reset(rcc);

    // Match electrical pin setup to the active SWAP assignment while UE = 0.
    if config.swap_tx_rx {
        tx.setup(Speed::LowSpeed, config.rx_pull);
        rx.setup(config.tx_speed, Pull::Floating);
    } else {
        tx.setup(config.tx_speed, Pull::Floating);
        rx.setup(Speed::LowSpeed, config.rx_pull);
    }
}

impl<U: Instance> UsartExt for U {
    fn constrain<TX, RX>(
        self,
        tx: TX,
        rx: RX,
        config: &Config,
        rcc: &mut Rcc,
    ) -> Result<Usart<Self>, ConfigError>
    where
        TX: TxPin<Self>,
        RX: RxPin<Self>,
    {
        use sealed::UsartRegs as _;

        let (enable_te, enable_re) = resolve_directions(TX::IS_PRESENT, RX::IS_PRESENT, config)?;
        let brr = compute_brr_div1(rcc.pclk(), config.baudrate, config.oversampling)?;
        Self::select_pclk(rcc);
        init_pins::<Self, TX, RX>(tx, rx, config, rcc);
        let rx_mask = self.configure_basic(config, brr, enable_te, enable_re);
        Ok(Usart {
            tx: Tx {
                _usart: PhantomData,
            },
            rx: Rx {
                _usart: PhantomData,
                rx_mask,
            },
        })
    }
}

impl<U: FullInstance> FullUsartExt for U {
    fn constrain_full<TX, RX>(
        self,
        tx: TX,
        rx: RX,
        config: &Config,
        clock: UsartClock,
        fifo: Option<FifoConfig>,
        rcc: &mut Rcc,
    ) -> Result<Usart<Self>, ConfigError>
    where
        TX: TxPin<Self>,
        RX: RxPin<Self>,
    {
        let (enable_te, enable_re) = resolve_directions(TX::IS_PRESENT, RX::IS_PRESENT, config)?;
        let ker_clk = Self::resolve_clock(clock, rcc);
        let (prescaler, brr) = compute_baud(ker_clk, config.baudrate, config.oversampling)?;
        Self::apply_clock(clock, rcc);
        init_pins::<Self, TX, RX>(tx, rx, config, rcc);
        let params = FullInitParams {
            prescaler,
            brr,
            fifo,
            enable_te,
            enable_re,
        };
        let rx_mask = configure_full_registers(&self, config, &params);
        Ok(Usart {
            tx: Tx {
                _usart: PhantomData,
            },
            rx: Rx {
                _usart: PhantomData,
                rx_mask,
            },
        })
    }
}

/// Independent transmit half of a `USART` peripheral.
#[derive(Debug)]
pub struct Tx<U> {
    _usart: PhantomData<U>,
}

/// Independent receive half of a `USART` peripheral.
#[derive(Debug)]
pub struct Rx<U> {
    _usart: PhantomData<U>,
    rx_mask: u8,
}

/// Configured `USART` peripheral owning both [`Tx`] and [`Rx`] halves.
#[derive(Debug)]
pub struct Usart<U> {
    tx: Tx<U>,
    rx: Rx<U>,
}

impl<U> Usart<U> {
    /// Splits the `USART` into independently owned [`Tx`] and [`Rx`] handles.
    #[must_use]
    pub fn split(self) -> (Tx<U>, Rx<U>) {
        (self.tx, self.rx)
    }

    /// Recombines split [`Tx`] and [`Rx`] handles into a [`Usart`].
    #[must_use]
    pub fn join(tx: Tx<U>, rx: Rx<U>) -> Self {
        Self { tx, rx }
    }

    #[must_use]
    pub fn tx(&mut self) -> &mut Tx<U> {
        &mut self.tx
    }

    #[must_use]
    pub fn rx(&mut self) -> &mut Rx<U> {
        &mut self.rx
    }
}

// Register-level helpers extracted for host unit testing.

fn try_write_reg<R: sealed::UsartRegs>(rb: &R, byte: u8) -> bool {
    if rb.isr_flags().tx_ready {
        rb.tdr().write(|w| w.tdr().set(u16::from(byte)));
        true
    } else {
        false
    }
}

fn write_byte_reg<R: sealed::UsartRegs>(rb: &R, byte: u8) {
    while !rb.isr_flags().tx_ready {}
    rb.tdr().write(|w| w.tdr().set(u16::from(byte)));
}

fn write_slice_reg<R: sealed::UsartRegs>(rb: &R, buf: &[u8]) -> usize {
    let Some((&first, rest)) = buf.split_first() else {
        return 0;
    };
    write_byte_reg(rb, first);
    let mut written = 1;
    for &byte in rest {
        if !try_write_reg(rb, byte) {
            break;
        }
        written += 1;
    }
    written
}

fn flush_reg<R: sealed::UsartRegs>(rb: &R) {
    while !rb.isr_flags().tc {}
}

fn try_read_reg<R: sealed::UsartRegs>(rb: &R, rx_mask: u8) -> Result<Option<u8>, Error> {
    let status = rb.isr_flags();
    // Clear ORE without discarding buffered RDR/RXFIFO bytes (RM0444 §33.5.6).
    if status.ore {
        rb.clear_orecf();
        return Err(Error::Overrun);
    }
    if !status.rx_ready {
        return Ok(None);
    }
    if status.fe || status.pe || status.ne {
        rb.clear_rx_frame_errors();
        let _ = rb.rdr().read();
        if status.fe {
            return Err(Error::Framing);
        }
        if status.pe {
            return Err(Error::Parity);
        }
        return Err(Error::Noise);
    }
    Ok(Some((rb.rdr().read().rdr().bits() as u8) & rx_mask))
}

fn read_byte_reg<R: sealed::UsartRegs>(rb: &R, rx_mask: u8) -> Result<u8, Error> {
    loop {
        if let Some(byte) = try_read_reg(rb, rx_mask)? {
            return Ok(byte);
        }
    }
}

fn read_slice_reg<R: sealed::UsartRegs>(
    rb: &R,
    rx_mask: u8,
    buf: &mut [u8],
) -> Result<usize, Error> {
    let Some((first, rest)) = buf.split_first_mut() else {
        return Ok(0);
    };
    *first = read_byte_reg(rb, rx_mask)?;
    let mut read = 1;
    for slot in rest {
        let status = rb.isr_flags();
        // Stop before a pending error so it is reported in order on the next call.
        if !status.rx_ready || status.has_immediate_rx_error() {
            break;
        }
        *slot = (rb.rdr().read().rdr().bits() as u8) & rx_mask;
        read += 1;
    }
    Ok(read)
}

fn tx_listen_reg<R: sealed::UsartRegs>(rb: &R, event: TxEvent, enable: bool) {
    rb.set_tx_event(event, enable);
}

fn tx_is_listening_reg<R: sealed::UsartRegs>(rb: &R, event: TxEvent) -> bool {
    rb.is_tx_event_enabled(event)
}

fn tx_is_pending_reg<R: sealed::UsartRegs>(rb: &R, event: TxEvent) -> bool {
    let status = rb.isr_flags();
    match event {
        TxEvent::TxEmpty => status.tx_ready,
        TxEvent::TransferComplete => status.tc,
    }
}

fn tx_fifo_listen_reg(rb: &FullRegisterBlock, event: TxFifoEvent, enable: bool) {
    critical_section::with(|_| match event {
        TxFifoEvent::Empty => {
            rb.cr1().modify(|_, w| {
                if enable {
                    w.txfeie().enabled()
                } else {
                    w.txfeie().disabled()
                }
            });
        }
        TxFifoEvent::Threshold => {
            rb.cr3().modify(|_, w| {
                if enable {
                    w.txftie().enabled()
                } else {
                    w.txftie().disabled()
                }
            });
        }
    });
}

fn tx_fifo_is_listening_reg(rb: &FullRegisterBlock, event: TxFifoEvent) -> bool {
    match event {
        TxFifoEvent::Empty => rb.cr1().read().txfeie().is_enabled(),
        TxFifoEvent::Threshold => rb.cr3().read().txftie().is_enabled(),
    }
}

fn tx_fifo_is_pending_reg(rb: &FullRegisterBlock, event: TxFifoEvent) -> bool {
    let status = rb.isr().read();
    match event {
        TxFifoEvent::Empty => status.txfe().is_empty(),
        TxFifoEvent::Threshold => status.txft().is_reached(),
    }
}

fn rx_listen_reg<R: sealed::UsartRegs>(rb: &R, event: RxEvent, enable: bool) {
    rb.set_rx_event(event, enable);
}

fn rx_is_listening_reg<R: sealed::UsartRegs>(rb: &R, event: RxEvent) -> bool {
    rb.is_rx_event_enabled(event)
}

fn rx_is_pending_reg<R: sealed::UsartRegs>(rb: &R, event: RxEvent) -> bool {
    let status = rb.isr_flags();
    match event {
        RxEvent::RxNotEmpty => status.rx_ready,
        RxEvent::Idle => status.idle,
        RxEvent::ParityError => status.pe,
        RxEvent::Error => status.ore || status.fe || status.ne,
    }
}

fn rx_unpend_reg<R: sealed::UsartRegs>(rb: &R, event: RxEvent) {
    match event {
        RxEvent::RxNotEmpty => {}
        RxEvent::Idle => rb.clear_idlecf(),
        RxEvent::ParityError => rb.clear_pecf(),
        RxEvent::Error => rb.clear_multibuffer_errors(),
    }
}

fn rx_fifo_listen_reg(rb: &FullRegisterBlock, event: RxFifoEvent, enable: bool) {
    critical_section::with(|_| match event {
        RxFifoEvent::Threshold => {
            rb.cr3().modify(|_, w| {
                if enable {
                    w.rxftie().enabled()
                } else {
                    w.rxftie().disabled()
                }
            });
        }
        RxFifoEvent::Full => {
            rb.cr1().modify(|_, w| {
                if enable {
                    w.rxffie().enabled()
                } else {
                    w.rxffie().disabled()
                }
            });
        }
    });
}

fn rx_fifo_is_listening_reg(rb: &FullRegisterBlock, event: RxFifoEvent) -> bool {
    match event {
        RxFifoEvent::Threshold => rb.cr3().read().rxftie().is_enabled(),
        RxFifoEvent::Full => rb.cr1().read().rxffie().is_enabled(),
    }
}

fn rx_fifo_is_pending_reg(rb: &FullRegisterBlock, event: RxFifoEvent) -> bool {
    let status = rb.isr().read();
    match event {
        RxFifoEvent::Threshold => status.rxft().is_reached(),
        RxFifoEvent::Full => status.rxff().is_full(),
    }
}

impl<U: Instance> Tx<U> {
    #[allow(unsafe_code)]
    fn rb(&self) -> &U::Regs {
        // SAFETY: Constructing `Tx<U>` consumes the unique `U` peripheral token; shared
        // `CR1`/`CR3` read-modify-write updates are serialized inside `critical_section::with`.
        unsafe { &*U::ptr() }
    }

    /// Enables the transmitter (`USART_CR1.TE = 1`), sending an idle preamble frame.
    pub fn enable(&mut self) {
        use sealed::UsartRegs as _;
        self.rb().set_te(true);
    }

    /// Waits for any in-flight transmission to complete (`TC = 1`) and disables the transmitter
    /// (`USART_CR1.TE = 0`) so active frames are not corrupted (RM0444 §33.5.5).
    pub fn disable(&mut self) {
        use sealed::UsartRegs as _;
        let rb = self.rb();
        if rb.is_te_enabled() {
            flush_reg(rb);
        }
        rb.set_te(false);
    }

    #[must_use]
    pub fn is_enabled(&self) -> bool {
        use sealed::UsartRegs as _;
        self.rb().is_te_enabled()
    }

    #[must_use]
    pub fn is_tx_ready(&self) -> bool {
        use sealed::UsartRegs as _;
        self.rb().isr_flags().tx_ready
    }

    #[must_use]
    pub fn is_tx_complete(&self) -> bool {
        use sealed::UsartRegs as _;
        self.rb().isr_flags().tc
    }

    /// Writes `byte` to `USART_TDR` immediately if ready, returning `false` otherwise.
    pub fn try_write(&mut self, byte: u8) -> bool {
        try_write_reg(self.rb(), byte)
    }

    /// Blocks until `TX` is ready and writes `byte`.
    pub fn write_byte(&mut self, byte: u8) {
        write_byte_reg(self.rb(), byte);
    }

    /// Blocks until every byte in `bytes` has been accepted by `USART_TDR`.
    pub fn write_all(&mut self, bytes: &[u8]) {
        for &byte in bytes {
            write_byte_reg(self.rb(), byte);
        }
    }

    /// Blocks until all queued bytes and the final stop bit leave the shift register (`TC = 1`).
    pub fn flush(&mut self) {
        flush_reg(self.rb());
    }

    /// Queues a break character (`USART_RQR.SBKRQ = 1`).
    pub fn send_break(&mut self) {
        use sealed::UsartRegs as _;
        self.rb().send_break();
    }

    pub fn listen(&mut self, event: TxEvent) {
        tx_listen_reg(self.rb(), event, true);
    }

    pub fn unlisten(&mut self, event: TxEvent) {
        tx_listen_reg(self.rb(), event, false);
    }

    #[must_use]
    pub fn is_listening(&self, event: TxEvent) -> bool {
        tx_is_listening_reg(self.rb(), event)
    }

    #[must_use]
    pub fn is_pending(&self, event: TxEvent) -> bool {
        tx_is_pending_reg(self.rb(), event)
    }

    /// Clears the pending flag for [`TxEvent::TransferComplete`].
    ///
    /// No-ops for [`TxEvent::TxEmpty`], which clears only when writing `USART_TDR`.
    pub fn unpend(&mut self, event: TxEvent) {
        use sealed::UsartRegs as _;
        if event == TxEvent::TransferComplete {
            self.rb().clear_tccf();
        }
    }
}

impl<U: FullInstance> Tx<U> {
    pub fn listen_fifo(&mut self, event: TxFifoEvent) {
        tx_fifo_listen_reg(self.rb(), event, true);
    }

    pub fn unlisten_fifo(&mut self, event: TxFifoEvent) {
        tx_fifo_listen_reg(self.rb(), event, false);
    }

    #[must_use]
    pub fn is_listening_fifo(&self, event: TxFifoEvent) -> bool {
        tx_fifo_is_listening_reg(self.rb(), event)
    }

    #[must_use]
    pub fn is_fifo_pending(&self, event: TxFifoEvent) -> bool {
        tx_fifo_is_pending_reg(self.rb(), event)
    }

    /// Discards queued data in the transmit FIFO (`USART_RQR.TXFRQ = 1`).
    pub fn flush_tx_fifo(&mut self) {
        self.rb().rqr().write(|w| w.txfrq().discard());
    }
}

impl<U: Instance> Rx<U> {
    #[allow(unsafe_code)]
    fn rb(&self) -> &U::Regs {
        // SAFETY: Constructing `Rx<U>` consumes the unique `U` peripheral token; shared
        // `CR1`/`CR3` read-modify-write updates are serialized inside `critical_section::with`.
        unsafe { &*U::ptr() }
    }

    /// Enables the receiver (`USART_CR1.RE = 1`).
    pub fn enable(&mut self) {
        use sealed::UsartRegs as _;
        self.rb().set_re(true);
    }

    /// Disables the receiver (`USART_CR1.RE = 0`).
    pub fn disable(&mut self) {
        use sealed::UsartRegs as _;
        self.rb().set_re(false);
    }

    #[must_use]
    pub fn is_enabled(&self) -> bool {
        use sealed::UsartRegs as _;
        self.rb().is_re_enabled()
    }

    #[must_use]
    pub fn is_rx_ready(&self) -> bool {
        use sealed::UsartRegs as _;
        self.rb().isr_flags().rx_ready
    }

    /// Reads one byte if available without blocking.
    ///
    /// Clears `ORE` without discarding valid buffered data in `RDR`/`RXFIFO`. For `FE`, `PE`,
    /// or `NE`, clears the error flags and discards the corrupted head entry of `RDR`/`RXFIFO`
    /// so subsequent reads advance cleanly.
    pub fn try_read(&mut self) -> Result<Option<u8>, Error> {
        try_read_reg(self.rb(), self.rx_mask)
    }

    /// Blocks until a byte is received or a reception error is asserted.
    pub fn read_byte(&mut self) -> Result<u8, Error> {
        read_byte_reg(self.rb(), self.rx_mask)
    }

    /// Blocks until `buf` is filled or a reception error occurs.
    pub fn read_exact(&mut self, buf: &mut [u8]) -> Result<(), Error> {
        for slot in buf {
            *slot = read_byte_reg(self.rb(), self.rx_mask)?;
        }
        Ok(())
    }

    /// Clears `ORE`, `FE`, `NE`, and `PE` error flags in `USART_ICR`.
    pub fn clear_errors(&mut self) {
        use sealed::UsartRegs as _;
        self.rb().clear_all_rx_errors();
    }

    /// Discards the current entry in `USART_RDR` / head of `RXFIFO` (`USART_RQR.RXFRQ = 1`).
    pub fn flush_rx(&mut self) {
        use sealed::UsartRegs as _;
        self.rb().flush_rx();
    }

    pub fn listen(&mut self, event: RxEvent) {
        rx_listen_reg(self.rb(), event, true);
    }

    pub fn unlisten(&mut self, event: RxEvent) {
        rx_listen_reg(self.rb(), event, false);
    }

    #[must_use]
    pub fn is_listening(&self, event: RxEvent) -> bool {
        rx_is_listening_reg(self.rb(), event)
    }

    #[must_use]
    pub fn is_pending(&self, event: RxEvent) -> bool {
        rx_is_pending_reg(self.rb(), event)
    }

    /// Clears the pending flag for `event`.
    ///
    /// No-ops for [`RxEvent::RxNotEmpty`], which clears by reading `USART_RDR` or calling
    /// [`Self::flush_rx`].
    pub fn unpend(&mut self, event: RxEvent) {
        rx_unpend_reg(self.rb(), event);
    }
}

impl<U: FullInstance> Rx<U> {
    pub fn listen_fifo(&mut self, event: RxFifoEvent) {
        rx_fifo_listen_reg(self.rb(), event, true);
    }

    pub fn unlisten_fifo(&mut self, event: RxFifoEvent) {
        rx_fifo_listen_reg(self.rb(), event, false);
    }

    #[must_use]
    pub fn is_listening_fifo(&self, event: RxFifoEvent) -> bool {
        rx_fifo_is_listening_reg(self.rb(), event)
    }

    #[must_use]
    pub fn is_fifo_pending(&self, event: RxFifoEvent) -> bool {
        rx_fifo_is_pending_reg(self.rb(), event)
    }
}

impl<U: Instance> Usart<U> {
    pub fn write_byte(&mut self, byte: u8) {
        self.tx.write_byte(byte);
    }

    pub fn try_write(&mut self, byte: u8) -> bool {
        self.tx.try_write(byte)
    }

    pub fn write_all(&mut self, bytes: &[u8]) {
        self.tx.write_all(bytes);
    }

    pub fn flush(&mut self) {
        self.tx.flush();
    }

    pub fn try_read(&mut self) -> Result<Option<u8>, Error> {
        self.rx.try_read()
    }

    pub fn read_byte(&mut self) -> Result<u8, Error> {
        self.rx.read_byte()
    }

    pub fn read_exact(&mut self, buf: &mut [u8]) -> Result<(), Error> {
        self.rx.read_exact(buf)
    }
}

impl<U: Instance> fmt::Write for Tx<U> {
    fn write_str(&mut self, s: &str) -> fmt::Result {
        self.write_all(s.as_bytes());
        Ok(())
    }
}

impl<U: Instance> fmt::Write for Usart<U> {
    fn write_str(&mut self, s: &str) -> fmt::Result {
        self.tx.write_str(s)
    }
}

impl<U: Instance> embedded_io::ErrorType for Tx<U> {
    type Error = Infallible;
}

impl<U: Instance> embedded_io::Write for Tx<U> {
    fn write(&mut self, buf: &[u8]) -> Result<usize, Self::Error> {
        Ok(write_slice_reg(self.rb(), buf))
    }

    fn flush(&mut self) -> Result<(), Self::Error> {
        Tx::flush(self);
        Ok(())
    }
}

impl<U: Instance> embedded_io::WriteReady for Tx<U> {
    fn write_ready(&mut self) -> Result<bool, Self::Error> {
        Ok(self.is_tx_ready())
    }
}

impl<U: Instance> embedded_io::ErrorType for Rx<U> {
    type Error = Error;
}

impl<U: Instance> embedded_io::Read for Rx<U> {
    fn read(&mut self, buf: &mut [u8]) -> Result<usize, Self::Error> {
        read_slice_reg(self.rb(), self.rx_mask, buf)
    }
}

impl<U: Instance> embedded_io::ReadReady for Rx<U> {
    fn read_ready(&mut self) -> Result<bool, Self::Error> {
        use sealed::UsartRegs as _;
        let status = self.rb().isr_flags();
        Ok(status.rx_ready || status.has_immediate_rx_error())
    }
}

impl<U: Instance> embedded_io::ErrorType for Usart<U> {
    type Error = Error;
}

impl<U: Instance> embedded_io::Read for Usart<U> {
    fn read(&mut self, buf: &mut [u8]) -> Result<usize, Self::Error> {
        embedded_io::Read::read(&mut self.rx, buf)
    }
}

impl<U: Instance> embedded_io::ReadReady for Usart<U> {
    fn read_ready(&mut self) -> Result<bool, Self::Error> {
        embedded_io::ReadReady::read_ready(&mut self.rx)
    }
}

impl<U: Instance> embedded_io::Write for Usart<U> {
    fn write(&mut self, buf: &[u8]) -> Result<usize, Self::Error> {
        Ok(write_slice_reg(self.tx.rb(), buf))
    }

    fn flush(&mut self) -> Result<(), Self::Error> {
        self.tx.flush();
        Ok(())
    }
}

impl<U: Instance> embedded_io::WriteReady for Usart<U> {
    fn write_ready(&mut self) -> Result<bool, Self::Error> {
        Ok(self.tx.is_tx_ready())
    }
}

impl<U: Instance> transfer_sealed::TxTarget<u8> for Tx<U> {
    const REQUEST: Request = U::TX_REQUEST;

    fn peripheral_address(&self) -> u32 {
        use sealed::UsartRegs as _;
        self.rb().tdr().as_ptr() as u32
    }

    fn enable_tx_dma(&mut self) {
        use sealed::UsartRegs as _;
        let rb = self.rb();
        // RM0444 §33.5.19 step 6: clear TC before enabling DMAT.
        rb.clear_tccf();
        rb.set_dmat(true);
    }

    fn disable_tx_dma(&mut self) {
        use sealed::UsartRegs as _;
        let rb = self.rb();
        rb.set_dmat(false);
        rb.read_cr3_sync();
        data_sync_barrier();
    }

    fn quiesce_tx_dma(&self) {
        use sealed::UsartRegs as _;
        let rb = self.rb();
        for _ in 0..3 {
            rb.read_cr3_sync();
        }
        data_sync_barrier();
    }

    fn wait_tx_idle(&self) {
        use sealed::UsartRegs as _;
        let rb = self.rb();
        if rb.is_te_enabled() {
            flush_reg(rb);
        }
    }
}

impl<U: Instance> dma::TxTarget<u8> for Tx<U> {}

impl<U: Instance> transfer_sealed::RxTarget<u8> for Rx<U> {
    const REQUEST: Request = U::RX_REQUEST;

    fn peripheral_address(&self) -> u32 {
        use sealed::UsartRegs as _;
        self.rb().rdr().as_ptr() as u32
    }

    fn enable_rx_dma(&mut self) {
        use sealed::UsartRegs as _;
        self.rb().set_dmar(true);
    }

    fn disable_rx_dma(&mut self) {
        use sealed::UsartRegs as _;
        let rb = self.rb();
        rb.set_dmar(false);
        rb.read_cr3_sync();
        data_sync_barrier();
    }
}

impl<U: Instance> dma::RxTarget<u8> for Rx<U> {}

macro_rules! impl_usart_instance {
    ($USART:ident, $tx_req:ident, $rx_req:ident, full) => {
        impl sealed::Instance for $USART {
            type Regs = FullRegisterBlock;

            const TX_REQUEST: Request = Request::$tx_req;
            const RX_REQUEST: Request = Request::$rx_req;

            fn ptr() -> *const FullRegisterBlock {
                Self::ptr()
            }

            fn select_pclk(rcc: &mut Rcc) {
                Self::apply_clock(UsartClock::Pclk, rcc);
            }
        }
        impl Instance for $USART {}
        impl sealed::FullInstance for $USART {
            fn resolve_clock(clock: UsartClock, rcc: &Rcc) -> HertzU32 {
                <Self as UsartClockExt>::resolve_clock(clock, rcc)
            }

            fn apply_clock(clock: UsartClock, rcc: &mut Rcc) {
                <Self as UsartClockExt>::apply_clock(clock, rcc);
            }
        }
        impl FullInstance for $USART {}
    };
    ($USART:ident, $tx_req:ident, $rx_req:ident, basic) => {
        impl sealed::Instance for $USART {
            type Regs = BasicRegisterBlock;

            const TX_REQUEST: Request = Request::$tx_req;
            const RX_REQUEST: Request = Request::$rx_req;

            fn ptr() -> *const BasicRegisterBlock {
                Self::ptr()
            }
        }
        impl Instance for $USART {}
    };
}

impl_usart_instance!(USART1, Usart1Tx, Usart1Rx, full);
impl_usart_instance!(USART2, Usart2Tx, Usart2Rx, full);
#[cfg(feature = "stm32g071")]
impl_usart_instance!(USART3, Usart3Tx, Usart3Rx, basic);
#[cfg(feature = "stm32g0b1")]
impl_usart_instance!(USART3, Usart3Tx, Usart3Rx, full);
impl_usart_instance!(USART4, Usart4Tx, Usart4Rx, basic);
#[cfg(feature = "stm32g0b1")]
impl_usart_instance!(USART5, Usart5Tx, Usart5Rx, basic);
#[cfg(feature = "stm32g0b1")]
impl_usart_instance!(USART6, Usart6Tx, Usart6Rx, basic);

macro_rules! usart_pins {
    ($USART:ident, tx: [$(($PTX:ident, $FTX:ident),)+], rx: [$(($PRX:ident, $FRX:ident),)+]) => {
        $(
            impl<MODE> sealed::TxPin<$USART> for $PTX<MODE> {
                const IS_PRESENT: bool = true;
                fn setup(&mut self, speed: Speed, pull: Pull) {
                    self.setup_push_pull_af(AltFunction::$FTX, speed, pull);
                }
            }
            impl<MODE> TxPin<$USART> for $PTX<MODE> {}
        )+
        $(
            impl<MODE> sealed::RxPin<$USART> for $PRX<MODE> {
                const IS_PRESENT: bool = true;
                fn setup(&mut self, speed: Speed, pull: Pull) {
                    self.setup_push_pull_af(AltFunction::$FRX, speed, pull);
                }
            }
            impl<MODE> RxPin<$USART> for $PRX<MODE> {}
        )+
    };
}

// Alternate-function mappings verified against DS12232 Tables 13–17 and DS13560 Tables 13–20.
usart_pins!(USART1,
    tx: [
        (PA9, AF1),
        (PB6, AF0),
        (PC4, AF1),
    ],
    rx: [
        (PA10, AF1),
        (PB7, AF0),
        (PC5, AF1),
    ]
);

usart_pins!(USART2,
    tx: [
        (PA2, AF1),
        (PA14, AF1),
        (PD5, AF0),
    ],
    rx: [
        (PA3, AF1),
        (PA15, AF1),
        (PD6, AF0),
    ]
);

usart_pins!(USART3,
    tx: [
        (PA5, AF4),
        (PB2, AF4),
        (PB8, AF4),
        (PB10, AF4),
        (PC4, AF0),
        (PC10, AF0),
        (PD8, AF0),
    ],
    rx: [
        (PB0, AF4),
        (PB9, AF4),
        (PB11, AF4),
        (PC5, AF0),
        (PC11, AF0),
        (PD9, AF0),
    ]
);

#[cfg(feature = "stm32g071")]
usart_pins!(USART4,
    tx: [
        (PA0, AF4),
        (PC10, AF1),
    ],
    rx: [
        (PA1, AF4),
        (PC11, AF1),
    ]
);

#[cfg(feature = "stm32g0b1")]
usart_pins!(USART4,
    tx: [
        (PA0, AF4),
        (PC10, AF1),
        (PE8, AF0),
    ],
    rx: [
        (PA1, AF4),
        (PC11, AF1),
        (PE9, AF0),
    ]
);

#[cfg(feature = "stm32g0b1")]
usart_pins!(USART5,
    tx: [
        (PB0, AF8),
        (PB3, AF3),
        (PC12, AF3),
        (PD3, AF3),
        (PE10, AF3),
    ],
    rx: [
        (PB1, AF8),
        (PB4, AF3),
        (PD2, AF3),
        (PE11, AF3),
    ]
);

#[cfg(feature = "stm32g0b1")]
usart_pins!(USART6,
    tx: [
        (PA4, AF3),
        (PB8, AF8),
        (PC0, AF4),
        (PF9, AF3),
    ],
    rx: [
        (PA5, AF3),
        (PB9, AF8),
        (PC1, AF4),
        (PF10, AF3),
    ]
);

#[cfg(test)]
#[allow(unsafe_code)]
mod test {
    use core::mem::MaybeUninit;

    use super::*;

    const ISR_PE: u32 = 1 << 0;
    const ISR_FE: u32 = 1 << 1;
    const ISR_NE: u32 = 1 << 2;
    const ISR_ORE: u32 = 1 << 3;
    const ISR_IDLE: u32 = 1 << 4;
    const ISR_RXNE: u32 = 1 << 5;
    const ISR_TC: u32 = 1 << 6;
    const ISR_TXE: u32 = 1 << 7;
    const ISR_TXFE: u32 = 1 << 23;
    const ISR_RXFF: u32 = 1 << 24;
    const ISR_RXFT: u32 = 1 << 26;
    const ISR_TXFT: u32 = 1 << 27;

    fn zeroed_full_rb() -> FullRegisterBlock {
        // SAFETY: Host unit tests only access registers inside this stack-local struct.
        unsafe { MaybeUninit::<FullRegisterBlock>::zeroed().assume_init() }
    }

    fn zeroed_basic_rb() -> BasicRegisterBlock {
        // SAFETY: Host unit tests only access registers inside this stack-local struct.
        unsafe { MaybeUninit::<BasicRegisterBlock>::zeroed().assume_init() }
    }

    fn set_isr(rb: &FullRegisterBlock, val: u32) {
        // SAFETY: Stack-local mock register block owned exclusively by the test.
        unsafe { core::ptr::write_volatile(rb.isr().as_ptr(), val) };
    }

    fn set_basic_isr(rb: &BasicRegisterBlock, val: u32) {
        // SAFETY: Stack-local mock register block owned exclusively by the test.
        unsafe { core::ptr::write_volatile(rb.isr().as_ptr(), val) };
    }

    fn set_rdr(rb: &FullRegisterBlock, val: u16) {
        // SAFETY: Stack-local mock register block owned exclusively by the test.
        unsafe { core::ptr::write_volatile(rb.rdr().as_ptr(), u32::from(val)) };
    }

    fn set_basic_rdr(rb: &BasicRegisterBlock, val: u16) {
        // SAFETY: Stack-local mock register block owned exclusively by the test.
        unsafe { core::ptr::write_volatile(rb.rdr().as_ptr(), u32::from(val)) };
    }

    fn read_icr(rb: &FullRegisterBlock) -> u32 {
        // SAFETY: Stack-local mock register block owned exclusively by the test.
        unsafe { core::ptr::read_volatile(rb.icr().as_ptr()) }
    }

    fn read_basic_icr(rb: &BasicRegisterBlock) -> u32 {
        // SAFETY: Stack-local mock register block owned exclusively by the test.
        unsafe { core::ptr::read_volatile(rb.icr().as_ptr()) }
    }

    fn read_tdr(rb: &FullRegisterBlock) -> u32 {
        // SAFETY: Stack-local mock register block owned exclusively by the test.
        unsafe { core::ptr::read_volatile(rb.tdr().as_ptr()) }
    }

    fn read_basic_tdr(rb: &BasicRegisterBlock) -> u32 {
        // SAFETY: Stack-local mock register block owned exclusively by the test.
        unsafe { core::ptr::read_volatile(rb.tdr().as_ptr()) }
    }

    #[test]
    fn test_compute_baud_rm0444_examples() {
        // RM0444 §33.5.7 Example 1: 8 MHz, 9600 baud.
        assert_eq!(
            compute_brr_div1(HertzU32::MHz(8), 9_600, Oversampling::By16),
            Ok(0x0341)
        );
        assert_eq!(
            compute_brr_div1(HertzU32::MHz(8), 9_600, Oversampling::By8),
            Ok(0x0681)
        );

        // RM0444 §33.5.7 Example 2: 48 MHz, 921.6 kbaud.
        assert_eq!(
            compute_brr_div1(HertzU32::MHz(48), 921_600, Oversampling::By16),
            Ok(0x0034)
        );
        assert_eq!(
            compute_brr_div1(HertzU32::MHz(48), 921_600, Oversampling::By8),
            Ok(0x0064)
        );
    }

    #[test]
    fn test_compute_baud_common_rates_and_prescaler() {
        assert_eq!(
            compute_brr_div1(HertzU32::MHz(16), 115_200, Oversampling::By16),
            Ok(139)
        );
        assert_eq!(
            compute_brr_div1(HertzU32::MHz(16), 230_400, Oversampling::By16),
            Ok(69)
        );
        assert_eq!(
            compute_baud(HertzU32::MHz(64), 115_200, Oversampling::By16),
            Ok((PRESCALER::Div1, 556))
        );

        // 64 MHz / 300 = 213_333 > 65535 -> needs Div4 (64 MHz / 4 / 300 = 53_333).
        assert_eq!(
            compute_brr_div1(HertzU32::MHz(64), 300, Oversampling::By16),
            Err(ConfigError::BaudRateOutOfRange)
        );
        assert_eq!(
            compute_baud(HertzU32::MHz(64), 300, Oversampling::By16),
            Ok((PRESCALER::Div4, 53_333))
        );

        assert_eq!(
            compute_baud(HertzU32::MHz(16), 0, Oversampling::By16),
            Err(ConfigError::ZeroBaudRate)
        );
        // 16 MHz / 2_000_000 = 8 < 16.
        assert_eq!(
            compute_baud(HertzU32::MHz(16), 2_000_000, Oversampling::By16),
            Err(ConfigError::BaudRateOutOfRange)
        );
    }

    #[test]
    fn test_encode_frame_bits() {
        assert_eq!(
            encode_frame_bits(DataBits::Bits7, Parity::None),
            (M1::Bit7, M0::Bit8, 0x7F)
        );
        assert_eq!(
            encode_frame_bits(DataBits::Bits7, Parity::Even),
            (M1::M0, M0::Bit8, 0x7F)
        );
        assert_eq!(
            encode_frame_bits(DataBits::Bits7, Parity::Odd),
            (M1::M0, M0::Bit8, 0x7F)
        );
        assert_eq!(
            encode_frame_bits(DataBits::Bits8, Parity::None),
            (M1::M0, M0::Bit8, 0xFF)
        );
        assert_eq!(
            encode_frame_bits(DataBits::Bits8, Parity::Even),
            (M1::M0, M0::Bit9, 0xFF)
        );
        assert_eq!(
            encode_frame_bits(DataBits::Bits8, Parity::Odd),
            (M1::M0, M0::Bit9, 0xFF)
        );
    }

    #[test]
    fn test_resolve_directions_and_swap() {
        let cfg = Config::new(115_200);
        assert_eq!(
            resolve_directions(false, false, &cfg),
            Err(ConfigError::NoPins)
        );
        assert_eq!(resolve_directions(true, false, &cfg), Ok((true, false)));
        assert_eq!(resolve_directions(false, true, &cfg), Ok((false, true)));
        assert_eq!(resolve_directions(true, true, &cfg), Ok((true, true)));

        let swapped = cfg.swap_tx_rx(true);
        assert_eq!(resolve_directions(false, true, &swapped), Ok((true, false)));
        assert_eq!(resolve_directions(true, false, &swapped), Ok((false, true)));
        assert_eq!(
            resolve_directions(true, true, &swapped.rx_enabled(false)),
            Ok((true, false))
        );
    }

    #[test]
    fn test_configure_registers_full_and_basic() {
        use super::sealed::UsartRegs as _;

        let rb = zeroed_full_rb();
        let cfg = Config::new(230_400)
            .data_bits(DataBits::Bits7)
            .parity(Parity::Odd)
            .stop_bits(StopBits::Stop2)
            .oversampling(Oversampling::By8)
            .bit_order(BitOrder::MsbFirst)
            .swap_tx_rx(true)
            .invert_tx(true)
            .invert_rx(true)
            .invert_data(true)
            .one_bit_sampling(true)
            .overrun_detection(false)
            .dma_disable_on_rx_error(false);
        let fifo = FifoConfig::new()
            .tx_threshold(TxFifoThreshold::Quarter)
            .rx_threshold(RxFifoThreshold::SevenEighths);

        let params = FullInitParams {
            prescaler: PRESCALER::Div2,
            brr: 0x1234,
            fifo: Some(fifo),
            enable_te: true,
            enable_re: false,
        };
        let mask = configure_full_registers(&rb, &cfg, &params);
        assert_eq!(mask, 0x7F);

        let cr1 = rb.cr1().read();
        assert!(cr1.m1().is_m0());
        assert!(cr1.m0().is_bit8());
        assert!(cr1.pce().is_enabled());
        assert!(cr1.ps().is_odd());
        assert!(cr1.over8().is_oversampling8());
        assert!(cr1.fifoen().is_enabled());
        assert!(cr1.ue().is_enabled());
        assert!(cr1.te().is_enabled());
        assert!(cr1.re().is_disabled());

        let cr2 = rb.cr2().read();
        assert!(cr2.stop().is_stop2());
        assert!(cr2.msbfirst().is_msb());
        assert!(cr2.swap().bit_is_set());
        assert!(cr2.txinv().bit_is_set());
        assert!(cr2.rxinv().bit_is_set());
        assert!(cr2.datainv().bit_is_set());

        let cr3 = rb.cr3().read();
        assert!(cr3.onebit().is_sample1());
        assert!(cr3.ovrdis().is_disabled());
        assert!(cr3.ddre().is_not_disabled());
        assert_eq!(cr3.txftcfg().variant(), Some(TXFTCFG::Depth1_4));
        assert_eq!(cr3.rxftcfg().variant(), Some(RXFTCFG::Depth7_8));

        assert!(rb.presc().read().prescaler().is_div2());
        assert_eq!(rb.brr().read().brr().bits(), 0x1234);

        // Verify FullRegisterBlock::configure_basic disables FIFOEN.
        let full_basic = zeroed_full_rb();
        let mask = full_basic.configure_basic(&cfg, 0x0341, false, true);
        assert_eq!(mask, 0x7F);
        assert!(full_basic.cr1().read().fifoen().is_disabled());
        assert!(full_basic.cr1().read().ue().is_enabled());
        assert!(full_basic.cr1().read().te().is_disabled());
        assert!(full_basic.cr1().read().re().is_enabled());
        assert_eq!(full_basic.brr().read().brr().bits(), 0x0341);

        // Verify BasicRegisterBlock (usart3 on G071, usart4 on G0B1) configures cleanly.
        let basic = zeroed_basic_rb();
        let mask = basic.configure_basic(&cfg, 0x008B, true, true);
        assert_eq!(mask, 0x7F);
        let bcr1 = basic.cr1().read();
        assert!(bcr1.m1().is_m0());
        assert!(bcr1.m0().is_bit8());
        assert!(bcr1.pce().is_enabled());
        assert!(bcr1.ps().is_odd());
        assert!(bcr1.over8().is_oversampling8());
        assert!(bcr1.ue().is_enabled());
        assert!(bcr1.te().is_enabled());
        assert!(bcr1.re().is_enabled());
        let bcr2 = basic.cr2().read();
        assert!(bcr2.stop().is_stop2());
        assert!(bcr2.msbfirst().is_msb());
        assert!(bcr2.swap().bit_is_set());
        assert!(bcr2.txinv().bit_is_set());
        assert!(bcr2.rxinv().bit_is_set());
        assert!(bcr2.datainv().bit_is_set());
        let bcr3 = basic.cr3().read();
        assert!(bcr3.onebit().is_sample1());
        assert!(bcr3.ovrdis().is_disabled());
        assert!(bcr3.ddre().is_not_disabled());
        assert_eq!(basic.brr().read().brr().bits(), 0x008B);
    }

    #[test]
    fn test_try_read_and_error_handling() {
        let rb = zeroed_full_rb();
        assert_eq!(try_read_reg(&rb, 0xFF), Ok(None));

        // Clean byte with 7-bit mask.
        set_isr(&rb, ISR_RXNE);
        set_rdr(&rb, 0xAB);
        assert_eq!(try_read_reg(&rb, 0x7F), Ok(Some(0x2B)));

        // ORE clears ORECF and leaves buffered RDR unread.
        set_isr(&rb, ISR_ORE | ISR_RXNE);
        set_rdr(&rb, 0x42);
        assert_eq!(try_read_reg(&rb, 0xFF), Err(Error::Overrun));
        assert_eq!(read_icr(&rb), ISR_ORE);

        // FE/PE/NE clear all three frame-error flags and return in priority order.
        set_isr(&rb, ISR_RXNE | ISR_FE | ISR_PE | ISR_NE);
        assert_eq!(try_read_reg(&rb, 0xFF), Err(Error::Framing));
        assert_eq!(read_icr(&rb), ISR_FE | ISR_PE | ISR_NE);

        set_isr(&rb, ISR_RXNE | ISR_PE | ISR_NE);
        assert_eq!(try_read_reg(&rb, 0xFF), Err(Error::Parity));

        set_isr(&rb, ISR_RXNE | ISR_NE);
        assert_eq!(try_read_reg(&rb, 0xFF), Err(Error::Noise));

        // Verify the same TX/RX/ICR paths on BasicRegisterBlock.
        let basic = zeroed_basic_rb();
        set_basic_isr(&basic, ISR_TXE);
        assert!(try_write_reg(&basic, 0x5A));
        assert_eq!(read_basic_tdr(&basic), 0x5A);

        set_basic_isr(&basic, ISR_RXNE);
        set_basic_rdr(&basic, 0xC3);
        assert_eq!(try_read_reg(&basic, 0xFF), Ok(Some(0xC3)));

        set_basic_isr(&basic, ISR_RXNE | ISR_FE | ISR_PE | ISR_NE);
        assert_eq!(try_read_reg(&basic, 0xFF), Err(Error::Framing));
        assert_eq!(read_basic_icr(&basic), ISR_FE | ISR_PE | ISR_NE);
    }

    #[test]
    fn test_write_and_read_slice_helpers() {
        let rb = zeroed_full_rb();
        assert_eq!(write_slice_reg(&rb, &[]), 0);
        assert!(!try_write_reg(&rb, 0x55));

        set_isr(&rb, ISR_TXE);
        assert_eq!(write_slice_reg(&rb, &[0x11, 0x22, 0x33]), 3);
        assert_eq!(read_tdr(&rb), 0x33);

        let mut buf = [0u8; 4];
        assert_eq!(read_slice_reg(&rb, 0xFF, &mut []), Ok(0));

        // Burst stops before a pending error flag so the error is not lost.
        set_isr(&rb, ISR_RXNE);
        set_rdr(&rb, 0x7A);
        let mut single = [0u8; 1];
        assert_eq!(read_slice_reg(&rb, 0xFF, &mut single), Ok(1));
        assert_eq!(single, [0x7A]);

        set_isr(&rb, ISR_RXNE | ISR_ORE);
        assert_eq!(read_slice_reg(&rb, 0xFF, &mut buf), Err(Error::Overrun));
    }

    #[test]
    fn test_embedded_io_error_kinds() {
        use embedded_io::Error as _;
        assert_eq!(Error::Overrun.kind(), embedded_io::ErrorKind::Other);
        assert_eq!(Error::Framing.kind(), embedded_io::ErrorKind::InvalidData);
        assert_eq!(Error::Noise.kind(), embedded_io::ErrorKind::InvalidData);
        assert_eq!(Error::Parity.kind(), embedded_io::ErrorKind::InvalidData);
    }

    #[test]
    fn test_interrupt_events() {
        let rb = zeroed_full_rb();

        for ev in [TxEvent::TxEmpty, TxEvent::TransferComplete] {
            assert!(!tx_is_listening_reg(&rb, ev));
            tx_listen_reg(&rb, ev, true);
            assert!(tx_is_listening_reg(&rb, ev));
            tx_listen_reg(&rb, ev, false);
            assert!(!tx_is_listening_reg(&rb, ev));
        }

        for ev in [TxFifoEvent::Empty, TxFifoEvent::Threshold] {
            assert!(!tx_fifo_is_listening_reg(&rb, ev));
            tx_fifo_listen_reg(&rb, ev, true);
            assert!(tx_fifo_is_listening_reg(&rb, ev));
            tx_fifo_listen_reg(&rb, ev, false);
            assert!(!tx_fifo_is_listening_reg(&rb, ev));
        }

        for ev in [
            RxEvent::RxNotEmpty,
            RxEvent::Idle,
            RxEvent::ParityError,
            RxEvent::Error,
        ] {
            assert!(!rx_is_listening_reg(&rb, ev));
            rx_listen_reg(&rb, ev, true);
            assert!(rx_is_listening_reg(&rb, ev));
            rx_listen_reg(&rb, ev, false);
            assert!(!rx_is_listening_reg(&rb, ev));
        }

        for ev in [RxFifoEvent::Threshold, RxFifoEvent::Full] {
            assert!(!rx_fifo_is_listening_reg(&rb, ev));
            rx_fifo_listen_reg(&rb, ev, true);
            assert!(rx_fifo_is_listening_reg(&rb, ev));
            rx_fifo_listen_reg(&rb, ev, false);
            assert!(!rx_fifo_is_listening_reg(&rb, ev));
        }

        set_isr(
            &rb,
            ISR_TXE
                | ISR_TC
                | ISR_TXFE
                | ISR_TXFT
                | ISR_RXNE
                | ISR_IDLE
                | ISR_PE
                | ISR_FE
                | ISR_RXFT
                | ISR_RXFF,
        );
        assert!(tx_is_pending_reg(&rb, TxEvent::TxEmpty));
        assert!(tx_is_pending_reg(&rb, TxEvent::TransferComplete));
        assert!(tx_fifo_is_pending_reg(&rb, TxFifoEvent::Empty));
        assert!(tx_fifo_is_pending_reg(&rb, TxFifoEvent::Threshold));
        assert!(rx_is_pending_reg(&rb, RxEvent::RxNotEmpty));
        assert!(rx_is_pending_reg(&rb, RxEvent::Idle));
        assert!(rx_is_pending_reg(&rb, RxEvent::ParityError));
        assert!(rx_is_pending_reg(&rb, RxEvent::Error));
        assert!(rx_fifo_is_pending_reg(&rb, RxFifoEvent::Threshold));
        assert!(rx_fifo_is_pending_reg(&rb, RxFifoEvent::Full));

        rx_unpend_reg(&rb, RxEvent::Idle);
        assert_eq!(read_icr(&rb), ISR_IDLE);
        rx_unpend_reg(&rb, RxEvent::ParityError);
        assert_eq!(read_icr(&rb), ISR_PE);
        rx_unpend_reg(&rb, RxEvent::Error);
        assert_eq!(read_icr(&rb), ISR_ORE | ISR_FE | ISR_NE);

        // Verify common event mask and clear helpers on BasicRegisterBlock.
        let basic = zeroed_basic_rb();
        tx_listen_reg(&basic, TxEvent::TxEmpty, true);
        assert!(tx_is_listening_reg(&basic, TxEvent::TxEmpty));
        rx_listen_reg(&basic, RxEvent::Error, true);
        assert!(rx_is_listening_reg(&basic, RxEvent::Error));
        rx_unpend_reg(&basic, RxEvent::Error);
        assert_eq!(read_basic_icr(&basic), ISR_ORE | ISR_FE | ISR_NE);
    }

    #[test]
    fn test_dma_requests() {
        use super::sealed::Instance as _;

        assert_eq!(USART1::TX_REQUEST, Request::Usart1Tx);
        assert_eq!(USART1::RX_REQUEST, Request::Usart1Rx);
        assert_eq!(USART2::TX_REQUEST, Request::Usart2Tx);
        assert_eq!(USART2::RX_REQUEST, Request::Usart2Rx);
        assert_eq!(USART3::TX_REQUEST, Request::Usart3Tx);
        assert_eq!(USART3::RX_REQUEST, Request::Usart3Rx);
        assert_eq!(USART4::TX_REQUEST, Request::Usart4Tx);
        assert_eq!(USART4::RX_REQUEST, Request::Usart4Rx);
        #[cfg(feature = "stm32g0b1")]
        {
            assert_eq!(USART5::TX_REQUEST, Request::Usart5Tx);
            assert_eq!(USART5::RX_REQUEST, Request::Usart5Rx);
            assert_eq!(USART6::TX_REQUEST, Request::Usart6Tx);
            assert_eq!(USART6::RX_REQUEST, Request::Usart6Rx);
        }
    }
}
