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
//!   `[[W; N]; 2]` and hand out the inactive half via [`CircularTransfer::take_half`] and
//!   [`CircularTransfer::return_half`] so either the CPU or a second DMA channel (such as
//!   `SPI` Flash RX feeding `I2S` TX) can refill it asynchronously.

pub(crate) mod buffer;
pub(crate) mod channel;
pub(crate) mod transfer;

use thiserror::Error;

// TODO(https://github.com/stm32-rs/stm32-rs/pull/1327): Revise this PAC re-export once the
// upstream PR merges, as the trade-offs between re-exporting and a HAL-owned enum may change.
pub use crate::pac::dma1::ch::cr::PL as Priority;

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
        assert_eq!(Request::MemToMem as u8, 0);
        assert_eq!(Request::Adc as u8, 5);
        assert_eq!(Request::I2c1Rx as u8, 10);
        assert_eq!(Request::Spi1Rx as u8, 16);
        assert_eq!(Request::Spi1Tx as u8, 17);
        assert_eq!(Request::Spi2Rx as u8, 18);
        assert_eq!(Request::Spi2Tx as u8, 19);
        assert_eq!(Request::Usart1Rx as u8, 50);
        assert_eq!(Request::Usart1Tx as u8, 51);
        #[cfg(feature = "stm32g0b1")]
        {
            assert_eq!(Request::I2c3Rx as u8, 62);
            assert_eq!(Request::LpUart2Rx as u8, 64);
            assert_eq!(Request::Spi3Rx as u8, 66);
            assert_eq!(Request::Spi3Tx as u8, 67);
            assert_eq!(Request::Usart6Tx as u8, 77);
        }
    }
}
