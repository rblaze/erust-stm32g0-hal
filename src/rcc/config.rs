/// SYSCLK prescaler.
pub use crate::pac::rcc::cr::HSIDIV as Prescaler;

/// MCU clock configuration.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Config {
    pub(super) hsisys_prescaler: Prescaler,
    pub(super) lsi_enabled: bool,
}

impl Default for Config {
    fn default() -> Self {
        Self {
            hsisys_prescaler: Prescaler::Div1,
            lsi_enabled: false,
        }
    }
}

impl Config {
    /// Selects `HSISYS` as `SYSCLK` with the given `HSI16` prescaler and leaves `LSI` disabled.
    #[must_use]
    pub fn sysclk_hsi(prescaler: Prescaler) -> Self {
        Self {
            hsisys_prescaler: prescaler,
            ..Self::default()
        }
    }

    /// Enables the `LSI` low-speed internal oscillator (`32 kHz`).
    #[must_use]
    pub fn enable_lsi(self) -> Self {
        Self {
            lsi_enabled: true,
            ..self
        }
    }
}
