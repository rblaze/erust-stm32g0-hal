//! `#![no_std]` Rust HAL for STM32G0 microcontrollers built on the `stm32g0` PAC ([`pac`]) and
//! `embedded-hal` v1.
//!
//! # MCU Features
//!
//! Select **exactly one** mutually exclusive device feature:
//!
//! - `stm32g071` — targets STM32G071 devices.
//! - `stm32g0b1` — targets STM32G0B1 devices and additionally enables `usb`, `TIM4`, `DMA2`,
//!   `GPIOE`, and extra `I2C`, `SPI`, `USART`, `LPUART`, and `FDCAN` instances.

#![no_std]
#![deny(unsafe_code)]

#[cfg(not(any(feature = "stm32g071", feature = "stm32g0b1")))]
compile_error!("Select an MCU feature: `stm32g071` or `stm32g0b1`.");

#[cfg(all(feature = "stm32g071", feature = "stm32g0b1"))]
compile_error!("Features `stm32g071` and `stm32g0b1` are mutually exclusive.");

pub mod adc;
pub mod dma;
pub mod exti;
pub mod gpio;
pub mod i2c;
pub mod i2s;
pub mod iwdg;
pub mod pwr;
pub mod rcc;
pub mod spi;
pub mod timer;
pub mod usart;
#[cfg(feature = "stm32g0b1")]
pub mod usb;

#[cfg(all(feature = "stm32g071", not(feature = "stm32g0b1")))]
pub use stm32g0::stm32g071 as pac;

#[cfg(feature = "stm32g0b1")]
pub use stm32g0::stm32g0b1 as pac;
