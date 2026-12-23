//! `I2S` kernel clock selection ([`I2sClock`]) and external `I2S_CKIN` pin marker trait.

use fugit::HertzU32;

use super::{HSI_FREQ, Rcc};
use crate::gpio::gpioa::PA12;
use crate::gpio::gpioc::PC9;
use crate::gpio::{AltFunction, Pull, Speed};
use crate::pac::SPI1;
#[cfg(feature = "stm32g0b1")]
use crate::pac::SPI2;

/// `I2S` kernel clock source selector (`RCC_CCIPR.I2S1SEL` on `stm32g071`,
/// `RCC_CCIPR2.I2SxSEL` on `stm32g0b1`; RM0444 §5.4.21–22).
#[cfg(feature = "stm32g071")]
pub use crate::pac::rcc::ccipr::I2S1SEL as I2sClock;
/// `I2S` kernel clock source selector (`RCC_CCIPR.I2S1SEL` on `stm32g071`,
/// `RCC_CCIPR2.I2SxSEL` on `stm32g0b1`; RM0444 §5.4.21–22).
#[cfg(feature = "stm32g0b1")]
pub use crate::pac::rcc::ccipr2::I2S1SEL as I2sClock;

pub(crate) mod sealed {
    use fugit::HertzU32;

    use super::{I2sClock, Rcc};

    pub trait I2sCkinPin {
        fn setup(&mut self);
    }

    pub trait I2sClockExt {
        /// Returns the active frequency of `clock` without modifying `RCC_CCIPRx`,
        /// or `None` if the requested source (`Pllp` or `Ckin`) was not configured.
        fn resolve_clock(clock: I2sClock, rcc: &Rcc) -> Option<HertzU32>;

        /// Programs `RCC_CCIPRx` to route `clock` to this `I2S` peripheral.
        fn apply_clock(clock: I2sClock, rcc: &mut Rcc);
    }
}

pub(crate) use sealed::I2sClockExt;

/// Marker trait for GPIO pins connectable to the external `I2S_CKIN` clock input
/// (`PA12` on `AF5` and `PC9` on `AF0`, DS12232 Tables 13 & 15 / DS13560 Tables 14 & 17).
pub trait I2sCkinPin: sealed::I2sCkinPin {}

impl<MODE> sealed::I2sCkinPin for PA12<MODE> {
    fn setup(&mut self) {
        self.setup_push_pull_af(AltFunction::AF5, Speed::LowSpeed, Pull::Floating);
    }
}

impl<MODE> I2sCkinPin for PA12<MODE> {}

impl<MODE> sealed::I2sCkinPin for PC9<MODE> {
    fn setup(&mut self) {
        self.setup_push_pull_af(AltFunction::AF0, Speed::LowSpeed, Pull::Floating);
    }
}

impl<MODE> I2sCkinPin for PC9<MODE> {}

fn resolve_i2s_clock_freq(clock: I2sClock, rcc: &Rcc) -> Option<HertzU32> {
    match clock {
        I2sClock::Sysclk => Some(rcc.sysclk()),
        I2sClock::Pllp => rcc.pllp_clk(),
        I2sClock::Hsi16 => Some(HSI_FREQ),
        I2sClock::Ckin => rcc.i2s_ckin(),
    }
}

impl I2sClockExt for SPI1 {
    fn resolve_clock(clock: I2sClock, rcc: &Rcc) -> Option<HertzU32> {
        resolve_i2s_clock_freq(clock, rcc)
    }

    fn apply_clock(clock: I2sClock, rcc: &mut Rcc) {
        #[cfg(feature = "stm32g071")]
        rcc.rcc.ccipr().modify(|_, w| w.i2s1sel().variant(clock));
        #[cfg(feature = "stm32g0b1")]
        rcc.rcc.ccipr2().modify(|_, w| w.i2s1sel().variant(clock));
    }
}

#[cfg(feature = "stm32g0b1")]
impl I2sClockExt for SPI2 {
    fn resolve_clock(clock: I2sClock, rcc: &Rcc) -> Option<HertzU32> {
        resolve_i2s_clock_freq(clock, rcc)
    }

    fn apply_clock(clock: I2sClock, rcc: &mut Rcc) {
        rcc.rcc.ccipr2().modify(|_, w| w.i2s2sel().variant(clock));
    }
}
