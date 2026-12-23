//! Independent Watchdog (`IWDG`) driver clocked from `LSI`.

use crate::pac::IWDG;

/// Independent watchdog clock prescaler (`LSI` divider).
pub use crate::pac::iwdg::pr::PR as IwdgPrescaler;

/// Maximum 12-bit reload counter value accepted by `IWDG_RLR`.
pub const MAX_RELOAD: u16 = 0x0FFF;

/// Extension trait for constraining the `IWDG` peripheral.
pub trait IwdgExt {
    /// Wraps `IWDG` without starting the hardware countdown.
    fn constrain(self) -> Iwdg;
}

impl IwdgExt for IWDG {
    fn constrain(self) -> Iwdg {
        Iwdg::new(self)
    }
}

/// Independent watchdog driver.
#[derive(Debug)]
pub struct Iwdg {
    iwdg: IWDG,
}

impl Iwdg {
    /// Wraps `IWDG` without starting the hardware countdown.
    #[must_use]
    pub fn new(iwdg: IWDG) -> Self {
        Self { iwdg }
    }

    /// Starts the watchdog with `prescaler` and a 12-bit `reload` count (`0..=0x0FFF`).
    ///
    /// Once started, hardware keeps the watchdog running until a system reset occurs
    /// (RM0444 §28.3.1). Blocks until the `VDD` domain applies both `PR` and `RLR`
    /// updates so entering a low-power mode immediately afterward is safe (RM0444 §28.4.4).
    ///
    /// # Panics
    ///
    /// Panics before arming the watchdog if `reload > MAX_RELOAD` (`0x0FFF`).
    pub fn start(&mut self, prescaler: IwdgPrescaler, reload: u16) {
        assert!(
            reload <= MAX_RELOAD,
            "IWDG reload value {reload:#x} exceeds 12-bit maximum ({MAX_RELOAD:#x})"
        );

        // RM0444 §28.3.2 non-windowed startup sequence.
        self.iwdg.kr().write(|w| w.key().start());
        self.iwdg.kr().write(|w| w.key().unlock());

        while self.iwdg.sr().read().pvu().bit_is_set() {}
        self.iwdg.pr().write(|w| w.pr().variant(prescaler));

        while self.iwdg.sr().read().rvu().bit_is_set() {}
        self.iwdg.rlr().write(|w| w.rl().set(reload));

        while {
            let sr = self.iwdg.sr().read();
            sr.pvu().bit_is_set() || sr.rvu().bit_is_set() || sr.wvu().bit_is_set()
        } {}

        // Reloads the downcounter from RLR and re-locks PR/RLR/WINR write access.
        self.feed();
    }

    /// Reloads the watchdog downcounter with the configured `RLR` value.
    pub fn feed(&mut self) {
        self.iwdg.kr().write(|w| w.key().feed());
    }
}
