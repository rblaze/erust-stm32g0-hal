use crate::pac::PWR;
use crate::rcc::{Rcc, ResetEnable};

pub trait PwrExt {
    /// Enables the `PWR` APB interface clock and returns the constrained peripheral.
    ///
    /// Does not reset `PWR` registers so active regulator scaling and backup-domain
    /// settings remain intact.
    fn constrain(self, rcc: &mut Rcc) -> Pwr;
}

impl PwrExt for PWR {
    fn constrain(self, rcc: &mut Rcc) -> Pwr {
        PWR::enable(rcc);
        Pwr { pwr: self }
    }
}

/// Constrained PWR peripheral.
#[derive(Debug)]
pub struct Pwr {
    #[allow(dead_code)]
    pwr: PWR,
}
