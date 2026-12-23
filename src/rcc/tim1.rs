//! Advanced timer (`TIM1`) kernel clock source selector ([`Tim1Clock`]).

use fugit::HertzU32;

use super::Rcc;

/// `TIM1` kernel clock selector (`RCC_CCIPR.TIM1SEL`, RM0444 §5.4.21).
pub use crate::pac::rcc::ccipr::TIM1SEL as Tim1Clock;

/// Resolves the `TIM1` kernel clock frequency for `clock`.
///
/// # Panics
///
/// Panics if [`Tim1Clock::Pllq`] is selected while `PLLQCLK` is disabled or violates
/// RM0444 §5.2.13 (`PCLK` must derive from `PLLRCLK`, and `PLLQCLK / PCLK` must be an integer
/// `>= 2`).
#[must_use]
pub(crate) const fn resolve_tim1_clock(
    clock: Tim1Clock,
    tim_pclk: HertzU32,
    pllq_clk: Option<HertzU32>,
    tim1_pllq_valid: bool,
) -> HertzU32 {
    match clock {
        Tim1Clock::Timp => tim_pclk,
        Tim1Clock::Pllq => {
            let Some(freq) = pllq_clk else {
                panic!("Tim1Clock::Pllq requires PLLQ output enabled via PllConfig::with_q");
            };
            assert!(
                tim1_pllq_valid,
                "Tim1Clock::Pllq requires PCLK derived from PLLRCLK and PLLQCLK an integer multiple >= 2 of PCLK (RM0444 §5.2.13)"
            );
            freq
        }
    }
}

/// Configures `RCC_CCIPR.TIM1SEL` to `clock` and returns the selected kernel clock frequency.
///
/// # Panics
///
/// Panics if [`Tim1Clock::Pllq`] is selected while `PLLQCLK` is disabled or violates
/// RM0444 §5.2.13.
pub(crate) fn select_tim1_clock(clock: Tim1Clock, rcc: &mut Rcc) -> HertzU32 {
    let freq = resolve_tim1_clock(clock, rcc.tim_pclk(), rcc.pllq_clk(), rcc.tim1_pllq_valid());
    rcc.rcc.ccipr().modify(|_, w| w.tim1sel().variant(clock));
    freq
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn test_resolve_tim1_clock_timp() {
        let tim_pclk = HertzU32::MHz(64);
        assert_eq!(
            resolve_tim1_clock(Tim1Clock::Timp, tim_pclk, None, false),
            tim_pclk
        );
        assert_eq!(
            resolve_tim1_clock(Tim1Clock::Timp, tim_pclk, Some(HertzU32::MHz(128)), true),
            tim_pclk
        );
    }

    #[test]
    fn test_resolve_tim1_clock_pllq_valid() {
        let pllq = HertzU32::MHz(128);
        assert_eq!(
            resolve_tim1_clock(Tim1Clock::Pllq, HertzU32::MHz(64), Some(pllq), true),
            pllq
        );
    }

    #[test]
    #[should_panic(expected = "Tim1Clock::Pllq requires PLLQ output enabled")]
    fn test_resolve_tim1_clock_pllq_disabled_panics() {
        let _ = resolve_tim1_clock(Tim1Clock::Pllq, HertzU32::MHz(64), None, false);
    }

    #[test]
    #[should_panic(expected = "Tim1Clock::Pllq requires PCLK derived from PLLRCLK")]
    fn test_resolve_tim1_clock_pllq_invalid_ratio_panics() {
        let _ = resolve_tim1_clock(
            Tim1Clock::Pllq,
            HertzU32::MHz(64),
            Some(HertzU32::MHz(64)),
            false,
        );
    }
}
