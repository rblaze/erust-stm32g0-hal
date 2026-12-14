pub mod config;
pub mod lptim;
mod reset_enable;

use self::config::Config;
use crate::pac::RCC;

use fugit::KilohertzU32;

/// Nominal `HSI16` oscillator frequency.
pub const HSI_FREQ: KilohertzU32 = KilohertzU32::MHz(16);
/// Nominal `LSI` oscillator frequency.
pub const LSI_FREQ: KilohertzU32 = KilohertzU32::kHz(32);

/// Extension trait for constraining and configuring the `RCC` peripheral.
pub trait RccExt {
    /// Configures system clocks according to `config` and returns the constrained `Rcc`.
    ///
    /// Forces `HSI16` on, switches `SYSCLK` to `HSISYS`, and resets the `AHB` (`HPRE`)
    /// and `APB` (`PPRE`) bus prescalers to `Div1` so peripheral clocks match `sysclk()`,
    /// even when entered from a bootloader that altered the clock tree.
    fn constrain(self, config: Config) -> Rcc;
}

impl RccExt for RCC {
    fn constrain(self, config: Config) -> Rcc {
        let sysclk = match config.hsisys_prescaler {
            config::Prescaler::Div1 => HSI_FREQ,
            config::Prescaler::Div2 => HSI_FREQ / 2,
            config::Prescaler::Div4 => HSI_FREQ / 4,
            config::Prescaler::Div8 => HSI_FREQ / 8,
            config::Prescaler::Div16 => HSI_FREQ / 16,
            config::Prescaler::Div32 => HSI_FREQ / 32,
            config::Prescaler::Div64 => HSI_FREQ / 64,
            config::Prescaler::Div128 => HSI_FREQ / 128,
        };

        // Enable HSI16 before switching SYSCLK in case a bootloader switched to HSE or PLL.
        self.cr().modify(|_, w| {
            w.hsion()
                .enabled()
                .hsidiv()
                .variant(config.hsisys_prescaler)
        });
        while self.cr().read().hsirdy().is_not_ready() {}

        self.cfgr()
            .modify(|_, w| w.hpre().div1().ppre().div1().sw().hsisys());
        while !self.cfgr().read().sws().is_hsisys() {}

        if config.lsi_enabled {
            self.csr().modify(|_, w| w.lsion().enabled());
            while self.csr().read().lsirdy().is_not_ready() {}
        } else {
            self.csr().modify(|_, w| w.lsion().disabled());
        }

        Rcc { rcc: self, sysclk }
    }
}

/// Peripheral clock enable, disable, and reset operations.
pub trait ResetEnable {
    fn enable(rcc: &mut Rcc);
    fn disable(rcc: &mut Rcc);
    fn reset(rcc: &mut Rcc);
}

/// Constrained `RCC` peripheral.
#[derive(Debug)]
pub struct Rcc {
    rcc: RCC,
    sysclk: KilohertzU32,
}

impl Rcc {
    /// Enables the `HSI48` `48 MHz` RC oscillator and waits until it stabilizes.
    #[cfg(feature = "stm32g0b1")]
    pub fn enable_hsi48(&mut self) {
        self.rcc.cr().modify(|_, w| w.hsi48on().enabled());
        while self.rcc.cr().read().hsi48rdy().is_not_ready() {}
    }

    /// Disables the `HSI48` oscillator.
    #[cfg(feature = "stm32g0b1")]
    pub fn disable_hsi48(&mut self) {
        self.rcc.cr().modify(|_, w| w.hsi48on().disabled());
    }

    /// Selects `HSI48` (`48 MHz`) as the independent `USB` kernel clock in `RCC_CCIPR2`.
    #[cfg(feature = "stm32g0b1")]
    pub(crate) fn select_usb_hsi48(&mut self) {
        self.rcc.ccipr2().modify(|_, w| w.usbsel().hsi48());
    }

    /// Returns the configured `SYSCLK` (and `HCLK`/`PCLK`) frequency.
    #[must_use]
    pub fn sysclk(&self) -> KilohertzU32 {
        self.sysclk
    }
}

/// Converts a duration in microseconds to the minimum number of `SYSCLK` cycles,
/// rounding up and saturating at `u32::MAX`.
#[must_use]
pub(crate) fn us_to_cycles(us: u32, sysclk: KilohertzU32) -> u32 {
    let cycles = (u64::from(us) * u64::from(sysclk.to_kHz())).div_ceil(1_000);
    u32::try_from(cycles).unwrap_or(u32::MAX)
}

/// Busy-waits for at least `us` microseconds at the given `sysclk` frequency.
pub(crate) fn delay_us(us: u32, sysclk: KilohertzU32) {
    let cycles = us_to_cycles(us, sysclk);
    // Guard against `cycles == 0` so `asm::delay` is never called with zero iterations.
    if cycles > 0 {
        cortex_m::asm::delay(cycles);
    }
}

#[cfg(test)]
mod test {
    use super::*;

    #[test]
    fn test_us_to_cycles() {
        assert_eq!(us_to_cycles(0, KilohertzU32::MHz(16)), 0);
        assert_eq!(us_to_cycles(20, KilohertzU32::MHz(16)), 320);
        // Sub-1-MHz clock (HSI16 / 128 = 125 kHz) must round up rather than truncate to zero.
        assert_eq!(us_to_cycles(1, KilohertzU32::kHz(125)), 1);
        assert_eq!(us_to_cycles(20, KilohertzU32::kHz(125)), 3);
        // Large delays saturate cleanly at u32::MAX instead of overflowing.
        assert_eq!(us_to_cycles(u32::MAX, KilohertzU32::MHz(64)), u32::MAX);
    }
}
