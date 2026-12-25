//! `USART` kernel clock selection ([`UsartClock`]) for full-feature instances.

use fugit::HertzU32;

use super::{HSI_FREQ, Rcc};
use crate::pac::USART1;
use crate::pac::USART2;
#[cfg(feature = "stm32g0b1")]
use crate::pac::USART3;
use crate::pac::rcc::ccipr::USART1SEL;

/// Kernel clock source for full-feature `USART` instances (`RCC_CCIPR.USARTxSEL`, RM0444 §5.4.21).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, Default)]
#[non_exhaustive]
pub enum UsartClock {
    #[default]
    Pclk,
    Sysclk,
    Hsi16,
}

impl From<UsartClock> for USART1SEL {
    fn from(clock: UsartClock) -> Self {
        match clock {
            UsartClock::Pclk => Self::Pclk,
            UsartClock::Sysclk => Self::Sysclk,
            UsartClock::Hsi16 => Self::Hsi16,
        }
    }
}

pub(crate) trait UsartClockExt {
    fn resolve_clock(clock: UsartClock, rcc: &Rcc) -> HertzU32;
    fn apply_clock(clock: UsartClock, rcc: &mut Rcc);
}

#[must_use]
fn resolve_usart_clock_freq(clock: UsartClock, rcc: &Rcc) -> HertzU32 {
    match clock {
        UsartClock::Pclk => rcc.pclk(),
        UsartClock::Sysclk => rcc.sysclk(),
        UsartClock::Hsi16 => HSI_FREQ,
    }
}

macro_rules! impl_usart_clock {
    ($USART:ident, $field:ident) => {
        impl UsartClockExt for $USART {
            fn resolve_clock(clock: UsartClock, rcc: &Rcc) -> HertzU32 {
                resolve_usart_clock_freq(clock, rcc)
            }

            fn apply_clock(clock: UsartClock, rcc: &mut Rcc) {
                rcc.rcc
                    .ccipr()
                    .modify(|_, w| w.$field().variant(clock.into()));
            }
        }
    };
}

impl_usart_clock!(USART1, usart1sel);
impl_usart_clock!(USART2, usart2sel);
#[cfg(feature = "stm32g0b1")]
impl_usart_clock!(USART3, usart3sel);

#[cfg(test)]
mod test {
    use super::*;
    use crate::pac::RCC;
    use core::mem::MaybeUninit;

    #[test]
    #[allow(unsafe_code)]
    fn test_resolve_clock() {
        // SAFETY: Test only reads cached clock frequency fields on `Rcc`, never dereferencing `RCC`.
        let raw_rcc = unsafe { MaybeUninit::<RCC>::zeroed().assume_init() };
        let mut rcc = Rcc::new_for_test(raw_rcc, HertzU32::MHz(32));
        rcc.sysclk = HertzU32::MHz(64);

        assert_eq!(
            USART1::resolve_clock(UsartClock::Pclk, &rcc),
            HertzU32::MHz(32)
        );
        assert_eq!(
            USART1::resolve_clock(UsartClock::Sysclk, &rcc),
            HertzU32::MHz(64)
        );
        assert_eq!(USART1::resolve_clock(UsartClock::Hsi16, &rcc), HSI_FREQ);

        assert_eq!(
            USART2::resolve_clock(UsartClock::Pclk, &rcc),
            HertzU32::MHz(32)
        );
        #[cfg(feature = "stm32g0b1")]
        assert_eq!(
            USART3::resolve_clock(UsartClock::Sysclk, &rcc),
            HertzU32::MHz(64)
        );
    }
}
