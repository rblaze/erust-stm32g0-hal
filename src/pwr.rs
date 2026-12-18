use crate::pac::{PWR, RCC};
use crate::rcc::{Rcc, ResetEnable};

pub(crate) mod sealed {
    pub trait PwrClock {
        fn enable_pwr_clock(&mut self);
    }
}

/// Clock controller capable of enabling the `PWR` APB interface clock.
///
/// Implemented for both raw [`RCC`] (so [`PWR`] can be constrained before
/// [`crate::rcc::RccExt::constrain`]) and constrained [`Rcc`].
pub trait PwrClock: sealed::PwrClock {}

impl sealed::PwrClock for RCC {
    fn enable_pwr_clock(&mut self) {
        self.apbenr1().modify(|_, w| w.pwren().set_bit());
        // RM0444 §5.2.17: enforce the 2-clock-cycle synchronization delay before
        // subsequent accesses to `PWR` registers.
        let _ = self.apbenr1().read();
        cortex_m::asm::dsb();
    }
}

impl PwrClock for RCC {}

impl sealed::PwrClock for Rcc {
    fn enable_pwr_clock(&mut self) {
        PWR::enable(self);
    }
}

impl PwrClock for Rcc {}

/// Extension trait for constraining and clocking the `PWR` peripheral.
pub trait PwrExt {
    /// Enables the `PWR` APB interface clock and returns the constrained peripheral.
    ///
    /// Does not reset `PWR` registers so active regulator scaling and backup-domain
    /// settings remain intact.
    fn constrain(self, rcc: &mut impl PwrClock) -> Pwr;
}

impl PwrExt for PWR {
    fn constrain(self, rcc: &mut impl PwrClock) -> Pwr {
        rcc.enable_pwr_clock();
        Pwr { pwr: self }
    }
}

/// Constrained `PWR` peripheral.
#[derive(Debug)]
pub struct Pwr {
    pwr: PWR,
}

impl Pwr {
    /// Exits Low-power run mode if active, promotes the main regulator to `VCORE` Range 1
    /// (`1.2 V`), and waits until `PWR_SR2.VOSF` clears (RM0444 §4.1.4, §4.3.2).
    pub(crate) fn ensure_range1(&mut self) {
        if self.pwr.cr1().read().lpr().bit_is_set() {
            self.pwr.cr1().modify(|_, w| w.lpr().clear_bit());
            while self.pwr.sr2().read().reglpf().is_low_power() {}
        }
        if !self.pwr.cr1().read().vos().is_range1() {
            self.pwr.cr1().modify(|_, w| w.vos().range1());
        }
        while self.pwr.sr2().read().vosf().is_change() {}
    }
}
