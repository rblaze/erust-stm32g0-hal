//! Direct Memory Access (`DMA1` / `DMA2`) and `DMAMUX` request routing.
//!
//! # Architecture
//!
//! `DMAMUX` splits into controller-scoped tokens ([`DmaMux1`], and `DmaMux2` on
//! `stm32g0b1`) independently of `DMA1` and `DMA2`. Each controller's [`DmaExt::split`]
//! resets only its own channels and `DMAMUX` slots in software instead of asserting
//! `RCC_AHBRSTR.DMAxRST`, which hardware routes to the shared `DMAMUX` block
//! (RM0444 §5.4.10).
//!
//! # Transfer Tiers
//!
//! - Blocking memory transfers ([`Channel::memcpy`], [`Channel::memset`]) safely borrow
//!   stack slices because the channel stops before the call returns.
//! - One-shot non-blocking transfers ([`Transfer`]) require `'static` buffers implementing
//!   [`ReadBuffer`] or [`WriteBuffer`], preserving soundness even under `core::mem::forget`.
//! - Circular ping-pong transfers ([`CircularTransfer`]) own a `'static` double-buffer
//!   `[[W; N]; 2]`. They lease the inactive half via [`CircularTransfer::take_half`] and
//!   [`CircularTransfer::return_half`] so the CPU or another `DMA` channel can refill or
//!   drain it asynchronously.

pub(crate) mod buffer;
pub(crate) mod channel;
pub(crate) mod transfer;

use thiserror::Error;

pub use crate::pac::dma1::ch::cr::PL as Priority;
use crate::pac::dmamux::ccr::DMAREQ_ID;

pub use buffer::{BytesBuf, Half, HalfBuf, ReadBuffer, Word, WriteBuffer};
pub use channel::{Channel, Dma1Channels, DmaChannel, DmaExt, DmaMux1, DmaMuxExt, DmaMuxParts};
#[cfg(feature = "stm32g0b1")]
pub use channel::{Dma2Channels, DmaMux2};
pub use transfer::{
    CircularParts, CircularRx, CircularTransfer, CircularTx, OneshotTail, OneshotTailResult, Rx,
    RxTarget, RxTransfer, Transfer, TransferError, TransferParts, TransferResult, TransferTarget,
    Tx, TxTarget, TxTransfer,
};

/// `DMA` channel interrupt event flags (`DMA_ISR` / `DMA_IFCR`).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub enum Event {
    HalfTransfer,
    TransferComplete,
    TransferError,
}

/// Errors returned by `DMA` configuration and transfer operations.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, Error)]
#[non_exhaustive]
pub enum Error {
    #[error("DMA transfer bus error")]
    Transfer,
    #[error("DMA circular buffer overrun")]
    Overrun,
    #[error("DMA transfer length must be in 1..=65535")]
    InvalidLength,
    #[error("DMA transfer range is out of bounds")]
    OutOfBounds,
    #[error("DMA source and destination slice lengths differ")]
    LengthMismatch,
    #[error("circular DMA half-buffer is still checked out")]
    HalfStillLeased,
}

/// Channel priority and interrupt configuration applied before enabling a `DMA` transfer.
///
/// STM32G0 hardware forbids modifying `DMA_CCRx` interrupt-enable bits while `EN = 1`
/// (RM0444 §10.6.3), so interrupt selection happens through this configuration before
/// starting a transfer.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Config {
    priority: Priority,
    transfer_complete_interrupt: bool,
    half_transfer_interrupt: bool,
    transfer_error_interrupt: bool,
}

impl Default for Config {
    fn default() -> Self {
        Self::new()
    }
}

impl Config {
    /// Creates a configuration with [`Priority::Low`] and all interrupts disabled.
    #[must_use]
    pub const fn new() -> Self {
        Self {
            priority: Priority::Low,
            transfer_complete_interrupt: false,
            half_transfer_interrupt: false,
            transfer_error_interrupt: false,
        }
    }

    /// Sets the channel arbitration priority level (`DMA_CCRx.PL`).
    #[must_use]
    pub const fn priority(self, priority: Priority) -> Self {
        Self { priority, ..self }
    }

    /// Enables or disables the transfer-complete interrupt (`DMA_CCRx.TCIE`).
    #[must_use]
    pub const fn transfer_complete_interrupt(self, enable: bool) -> Self {
        Self {
            transfer_complete_interrupt: enable,
            ..self
        }
    }

    /// Enables or disables the half-transfer interrupt (`DMA_CCRx.HTIE`).
    #[must_use]
    pub const fn half_transfer_interrupt(self, enable: bool) -> Self {
        Self {
            half_transfer_interrupt: enable,
            ..self
        }
    }

    /// Enables or disables the transfer-error interrupt (`DMA_CCRx.TEIE`).
    #[must_use]
    pub const fn transfer_error_interrupt(self, enable: bool) -> Self {
        Self {
            transfer_error_interrupt: enable,
            ..self
        }
    }

    #[must_use]
    pub const fn get_priority(&self) -> Priority {
        self.priority
    }

    #[must_use]
    pub const fn is_transfer_complete_interrupt_enabled(&self) -> bool {
        self.transfer_complete_interrupt
    }

    #[must_use]
    pub const fn is_half_transfer_interrupt_enabled(&self) -> bool {
        self.half_transfer_interrupt
    }

    #[must_use]
    pub const fn is_transfer_error_interrupt_enabled(&self) -> bool {
        self.transfer_error_interrupt
    }
}

/// Peripheral request lines assignable to `DMAMUX_CxCR.DMAREQ_ID` (RM0444 §11.3.2).
#[repr(u8)]
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
#[non_exhaustive]
pub enum Request {
    /// No peripheral request (memory-to-memory transfers).
    MemToMem = 0,
    /// `DMAMUX` request generator 0.
    Generator0 = 1,
    /// `DMAMUX` request generator 1.
    Generator1 = 2,
    /// `DMAMUX` request generator 2.
    Generator2 = 3,
    /// `DMAMUX` request generator 3.
    Generator3 = 4,
    Adc = 5,
    Dac1Ch1 = 8,
    Dac1Ch2 = 9,
    I2c1Rx = 10,
    I2c1Tx = 11,
    I2c2Rx = 12,
    I2c2Tx = 13,
    LpUart1Rx = 14,
    LpUart1Tx = 15,
    Spi1Rx = 16,
    Spi1Tx = 17,
    Spi2Rx = 18,
    Spi2Tx = 19,
    Tim1Ch1 = 20,
    Tim1Ch2 = 21,
    Tim1Ch3 = 22,
    Tim1Ch4 = 23,
    Tim1TrigCom = 24,
    Tim1Up = 25,
    Tim2Ch1 = 26,
    Tim2Ch2 = 27,
    Tim2Ch3 = 28,
    Tim2Ch4 = 29,
    Tim2Trig = 30,
    Tim2Up = 31,
    Tim3Ch1 = 32,
    Tim3Ch2 = 33,
    Tim3Ch3 = 34,
    Tim3Ch4 = 35,
    Tim3Trig = 36,
    Tim3Up = 37,
    Tim6Up = 38,
    Tim7Up = 39,
    Tim15Ch1 = 40,
    Tim15Ch2 = 41,
    Tim15TrigCom = 42,
    Tim15Up = 43,
    Tim16Ch1 = 44,
    Tim16Com = 45,
    Tim16Up = 46,
    Tim17Ch1 = 47,
    Tim17Com = 48,
    Tim17Up = 49,
    Usart1Rx = 50,
    Usart1Tx = 51,
    Usart2Rx = 52,
    Usart2Tx = 53,
    Usart3Rx = 54,
    Usart3Tx = 55,
    Usart4Rx = 56,
    Usart4Tx = 57,
    Ucpd1Rx = 58,
    Ucpd1Tx = 59,
    Ucpd2Rx = 60,
    Ucpd2Tx = 61,
    #[cfg(feature = "stm32g0b1")]
    I2c3Rx = 62,
    #[cfg(feature = "stm32g0b1")]
    I2c3Tx = 63,
    #[cfg(feature = "stm32g0b1")]
    LpUart2Rx = 64,
    #[cfg(feature = "stm32g0b1")]
    LpUart2Tx = 65,
    #[cfg(feature = "stm32g0b1")]
    Spi3Rx = 66,
    #[cfg(feature = "stm32g0b1")]
    Spi3Tx = 67,
    #[cfg(feature = "stm32g0b1")]
    Tim4Ch1 = 68,
    #[cfg(feature = "stm32g0b1")]
    Tim4Ch2 = 69,
    #[cfg(feature = "stm32g0b1")]
    Tim4Ch3 = 70,
    #[cfg(feature = "stm32g0b1")]
    Tim4Ch4 = 71,
    #[cfg(feature = "stm32g0b1")]
    Tim4Trig = 72,
    #[cfg(feature = "stm32g0b1")]
    Tim4Up = 73,
    #[cfg(feature = "stm32g0b1")]
    Usart5Rx = 74,
    #[cfg(feature = "stm32g0b1")]
    Usart5Tx = 75,
    #[cfg(feature = "stm32g0b1")]
    Usart6Rx = 76,
    #[cfg(feature = "stm32g0b1")]
    Usart6Tx = 77,
}

impl From<Request> for DMAREQ_ID {
    fn from(request: Request) -> Self {
        match request {
            Request::MemToMem => Self::None,
            Request::Generator0 => Self::DmamuxReqGen0,
            Request::Generator1 => Self::DmamuxReqGen1,
            Request::Generator2 => Self::DmamuxReqGen2,
            Request::Generator3 => Self::DmamuxReqGen3,
            Request::Adc => Self::Adc,
            Request::Dac1Ch1 => Self::DacCh1,
            Request::Dac1Ch2 => Self::DacCh2,
            Request::I2c1Rx => Self::I2c1Rx,
            Request::I2c1Tx => Self::I2c1Tx,
            Request::I2c2Rx => Self::I2c2Rx,
            Request::I2c2Tx => Self::I2c2Tx,
            Request::LpUart1Rx => Self::Lpuart1Rx,
            Request::LpUart1Tx => Self::Lpuart1Tx,
            Request::Spi1Rx => Self::Spi1Rx,
            Request::Spi1Tx => Self::Spi1Tx,
            Request::Spi2Rx => Self::Spi2Rx,
            Request::Spi2Tx => Self::Spi2Tx,
            Request::Tim1Ch1 => Self::Tim1Ch1,
            Request::Tim1Ch2 => Self::Tim1Ch2,
            Request::Tim1Ch3 => Self::Tim1Ch3,
            Request::Tim1Ch4 => Self::Tim1Ch4,
            Request::Tim1TrigCom => Self::Tim1TrigCom,
            Request::Tim1Up => Self::Tim1Up,
            Request::Tim2Ch1 => Self::Tim2Ch1,
            Request::Tim2Ch2 => Self::Tim2Ch2,
            Request::Tim2Ch3 => Self::Tim2Ch3,
            Request::Tim2Ch4 => Self::Tim2Ch4,
            Request::Tim2Trig => Self::Tim2Trig,
            Request::Tim2Up => Self::Tim2Up,
            Request::Tim3Ch1 => Self::Tim3Ch1,
            Request::Tim3Ch2 => Self::Tim3Ch2,
            Request::Tim3Ch3 => Self::Tim3Ch3,
            Request::Tim3Ch4 => Self::Tim3Ch4,
            Request::Tim3Trig => Self::Tim3Trig,
            Request::Tim3Up => Self::Tim3Up,
            Request::Tim6Up => Self::Tim6Up,
            Request::Tim7Up => Self::Tim7Up,
            Request::Tim15Ch1 => Self::Tim15Ch1,
            Request::Tim15Ch2 => Self::Tim15Ch2,
            Request::Tim15TrigCom => Self::Tim15TrigCom,
            Request::Tim15Up => Self::Tim15Up,
            Request::Tim16Ch1 => Self::Tim16Ch1,
            Request::Tim16Com => Self::Tim16Com,
            Request::Tim16Up => Self::Tim16Up,
            Request::Tim17Ch1 => Self::Tim17Ch1,
            Request::Tim17Com => Self::Tim17Com,
            Request::Tim17Up => Self::Tim17Up,
            Request::Usart1Rx => Self::Usart1Rx,
            Request::Usart1Tx => Self::Usart1Tx,
            Request::Usart2Rx => Self::Usart2Rx,
            Request::Usart2Tx => Self::Usart2Tx,
            Request::Usart3Rx => Self::Usart3Rx,
            Request::Usart3Tx => Self::Usart3Tx,
            Request::Usart4Rx => Self::Usart4Rx,
            Request::Usart4Tx => Self::Usart4Tx,
            Request::Ucpd1Rx => Self::Ucpd1Rx,
            Request::Ucpd1Tx => Self::Ucpd1Tx,
            Request::Ucpd2Rx => Self::Ucpd2Rx,
            Request::Ucpd2Tx => Self::Ucpd2Tx,
            #[cfg(feature = "stm32g0b1")]
            Request::I2c3Rx => Self::I2c3Rx,
            #[cfg(feature = "stm32g0b1")]
            Request::I2c3Tx => Self::I2c3Tx,
            #[cfg(feature = "stm32g0b1")]
            Request::LpUart2Rx => Self::Lpuart2Rx,
            #[cfg(feature = "stm32g0b1")]
            Request::LpUart2Tx => Self::Lpuart2Tx,
            #[cfg(feature = "stm32g0b1")]
            Request::Spi3Rx => Self::Spi3Rx,
            #[cfg(feature = "stm32g0b1")]
            Request::Spi3Tx => Self::Spi3Tx,
            #[cfg(feature = "stm32g0b1")]
            Request::Tim4Ch1 => Self::Tim4Ch1,
            #[cfg(feature = "stm32g0b1")]
            Request::Tim4Ch2 => Self::Tim4Ch2,
            #[cfg(feature = "stm32g0b1")]
            Request::Tim4Ch3 => Self::Tim4Ch3,
            #[cfg(feature = "stm32g0b1")]
            Request::Tim4Ch4 => Self::Tim4Ch4,
            #[cfg(feature = "stm32g0b1")]
            Request::Tim4Trig => Self::Tim4Trig,
            #[cfg(feature = "stm32g0b1")]
            Request::Tim4Up => Self::Tim4Up,
            #[cfg(feature = "stm32g0b1")]
            Request::Usart5Rx => Self::Usart5Rx,
            #[cfg(feature = "stm32g0b1")]
            Request::Usart5Tx => Self::Usart5Tx,
            #[cfg(feature = "stm32g0b1")]
            Request::Usart6Rx => Self::Usart6Rx,
            #[cfg(feature = "stm32g0b1")]
            Request::Usart6Tx => Self::Usart6Tx,
        }
    }
}

#[cfg(test)]
mod test {
    use super::*;

    #[test]
    fn test_config_builder() {
        let default = Config::default();
        assert_eq!(default, Config::new());
        assert_eq!(default.get_priority(), Priority::Low);
        assert!(!default.is_transfer_complete_interrupt_enabled());
        assert!(!default.is_half_transfer_interrupt_enabled());
        assert!(!default.is_transfer_error_interrupt_enabled());

        let cfg = Config::new()
            .priority(Priority::VeryHigh)
            .transfer_complete_interrupt(true)
            .half_transfer_interrupt(true)
            .transfer_error_interrupt(true);
        assert_eq!(cfg.get_priority(), Priority::VeryHigh);
        assert!(cfg.is_transfer_complete_interrupt_enabled());
        assert!(cfg.is_half_transfer_interrupt_enabled());
        assert!(cfg.is_transfer_error_interrupt_enabled());
    }

    #[test]
    fn test_request_ids_match_rm0444() {
        let checks = [
            (Request::MemToMem, 0),
            (Request::Generator0, 1),
            (Request::Adc, 5),
            (Request::Dac1Ch1, 8),
            (Request::I2c1Rx, 10),
            (Request::LpUart1Rx, 14),
            (Request::Spi1Rx, 16),
            (Request::Spi1Tx, 17),
            (Request::Spi2Rx, 18),
            (Request::Spi2Tx, 19),
            (Request::Usart1Rx, 50),
            (Request::Usart1Tx, 51),
            #[cfg(feature = "stm32g0b1")]
            (Request::I2c3Rx, 62),
            #[cfg(feature = "stm32g0b1")]
            (Request::LpUart2Rx, 64),
            #[cfg(feature = "stm32g0b1")]
            (Request::Spi3Rx, 66),
            #[cfg(feature = "stm32g0b1")]
            (Request::Spi3Tx, 67),
            #[cfg(feature = "stm32g0b1")]
            (Request::Usart6Tx, 77),
        ];

        for (req, id) in checks {
            assert_eq!(req as u8, id);
            assert_eq!(u8::from(DMAREQ_ID::from(req)), id);
        }
    }
}
