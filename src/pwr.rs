//! Power control (`PWR`) driver for Stop mode selection (`Stop 0`/`Stop 1`), Flash power-down,
//! and `VCORE` Range 1 scaling.

use crate::pac::pwr::RegisterBlock;
use crate::pac::pwr::cr1::{FPD_STOP, LPMS};
use crate::pac::{PWR, RCC};
use crate::rcc::{Rcc, ResetEnable};

/// Stop mode entered when the core executes deep sleep (`SCB.SCR.SLEEPDEEP = 1` + `WFI`/`WFE`).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum StopMode {
    /// Stop 0 (`PWR_CR1.LPMS = 000`): keeps the main regulator on for fastest wakeup.
    Stop0,
    /// Stop 1 (`PWR_CR1.LPMS = 001`): turns off the main regulator while the low-power regulator
    /// retains SRAM and peripheral registers (RM0444 §4.3.7).
    Stop1,
}

fn set_stop_mode_reg(pwr: &RegisterBlock, mode: StopMode) {
    let lpms = match mode {
        StopMode::Stop0 => LPMS::Stop0,
        StopMode::Stop1 => LPMS::Stop1,
    };
    pwr.cr1().modify(|_, w| w.lpms().variant(lpms));
    // Read back CR1 so the APB write finishes before deep sleep stops the bus clock.
    let _ = pwr.cr1().read();
}

#[must_use]
fn stop_mode_reg(pwr: &RegisterBlock) -> Option<StopMode> {
    match pwr.cr1().read().lpms().variant() {
        Some(LPMS::Stop0) => Some(StopMode::Stop0),
        Some(LPMS::Stop1) => Some(StopMode::Stop1),
        Some(LPMS::Standby | LPMS::Shutdown) | None => None,
    }
}

fn set_flash_power_down_in_stop_reg(pwr: &RegisterBlock, power_down: bool) {
    let state = if power_down {
        FPD_STOP::PowerDown
    } else {
        FPD_STOP::Idle
    };
    pwr.cr1().modify(|_, w| w.fpd_stop().variant(state));
    // Read back CR1 so the APB write finishes before deep sleep stops the bus clock.
    let _ = pwr.cr1().read();
}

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
    /// Selects the Stop mode entered on deep sleep (`SCB.SCR.SLEEPDEEP = 1` + `WFI`/`WFE`).
    ///
    /// Normal `Sleep` (`SLEEPDEEP = 0`) is unaffected. Per RM0444 Table 26, waking from `Stop 0`
    /// or `Stop 1` forces `SYSCLK` to `HSISYS` and turns off the `PLL`; callers running on `PLLR`
    /// must re-enable it after wakeup.
    pub fn set_stop_mode(&mut self, mode: StopMode) {
        set_stop_mode_reg(&self.pwr, mode);
        cortex_m::asm::dsb();
    }

    /// Returns the currently selected [`StopMode`], or `None` if `PWR_CR1.LPMS` selects `Standby`,
    /// `Shutdown`, or a reserved encoding.
    #[must_use]
    pub fn stop_mode(&self) -> Option<StopMode> {
        stop_mode_reg(&self.pwr)
    }

    /// Controls whether Flash memory powers down during Stop mode (`PWR_CR1.FPD_STOP`).
    ///
    /// `FPD_STOP` resets to `true` (power down enabled, RM0444 §4.4.1). Setting it to `false`
    /// keeps Flash idle for slightly faster wakeup at higher current draw.
    pub fn set_flash_power_down_in_stop(&mut self, power_down: bool) {
        set_flash_power_down_in_stop_reg(&self.pwr, power_down);
        cortex_m::asm::dsb();
    }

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

#[cfg(test)]
mod tests {
    use core::mem::MaybeUninit;

    use super::*;

    #[test]
    #[allow(unsafe_code)]
    fn test_pwr_stop_mode_and_flash_power_down_helpers() {
        const OTHER_BITS: u32 = (1 << 14) | (0b01 << 9) | (1 << 8);
        let regs = unsafe { MaybeUninit::<RegisterBlock>::zeroed().assume_init() };

        // Seed VOS = Range1, DBP = 1, LPR = 1, and FPD_STOP = 1 (reset default).
        regs.cr1()
            .write(|w| unsafe { w.bits(OTHER_BITS | (1 << 3)) });
        assert_eq!(stop_mode_reg(&regs), Some(StopMode::Stop0));

        set_stop_mode_reg(&regs, StopMode::Stop1);
        assert_eq!(stop_mode_reg(&regs), Some(StopMode::Stop1));
        assert_eq!(regs.cr1().read().bits(), OTHER_BITS | (1 << 3) | 1);

        set_stop_mode_reg(&regs, StopMode::Stop0);
        assert_eq!(stop_mode_reg(&regs), Some(StopMode::Stop0));
        assert_eq!(regs.cr1().read().bits(), OTHER_BITS | (1 << 3));

        // Standby (3) and Shutdown (4) are intentionally not mapped to StopMode.
        regs.cr1().write(|w| unsafe { w.bits(OTHER_BITS | 3) });
        assert_eq!(stop_mode_reg(&regs), None);
        regs.cr1().write(|w| unsafe { w.bits(OTHER_BITS | 4) });
        assert_eq!(stop_mode_reg(&regs), None);

        // Toggle FPD_STOP while preserving LPMS = Stop1 and all unrelated CR1 bits.
        regs.cr1()
            .write(|w| unsafe { w.bits(OTHER_BITS | (1 << 3) | 1) });
        set_flash_power_down_in_stop_reg(&regs, false);
        assert_eq!(regs.cr1().read().bits(), OTHER_BITS | 1);

        set_flash_power_down_in_stop_reg(&regs, true);
        assert_eq!(regs.cr1().read().bits(), OTHER_BITS | (1 << 3) | 1);
    }
}
