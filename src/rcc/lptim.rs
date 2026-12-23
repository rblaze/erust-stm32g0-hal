//! Low-power timer (`LPTIM1`/`LPTIM2`) kernel clock source selector ([`LptimClock`]).

use super::Rcc;
use crate::pac::{LPTIM1, LPTIM2};

/// LPTIM kernel clock selector.
pub use crate::pac::rcc::ccipr::LPTIM1SEL as LptimClock;

pub(crate) trait LptimClockExt {
    fn set_clock(clock: LptimClock, rcc: &mut Rcc);
}

macro_rules! lptim_rcc {
    ($TIM:ident, $clock:ident) => {
        impl LptimClockExt for $TIM {
            fn set_clock(clock: LptimClock, rcc: &mut Rcc) {
                rcc.rcc.ccipr().modify(|_, w| w.$clock().variant(clock));
            }
        }
    };
}

lptim_rcc!(LPTIM1, lptim1sel);
lptim_rcc!(LPTIM2, lptim2sel);
