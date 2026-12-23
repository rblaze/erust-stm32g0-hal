//! System clock tree ([`Config`]) and `HSI16`-driven `PLL` ([`PllConfig`]) configuration builders.

use fugit::HertzU32;

/// `APB` bus clock (`PCLK`) prescaler.
pub use crate::pac::rcc::cfgr::PPRE as ApbPrescaler;
/// `HSI16` system clock (`HSISYS`) prescaler.
pub use crate::pac::rcc::cr::HSIDIV as Prescaler;

const HSI_HZ: u64 = 16_000_000;
const PLLIN_MIN_HZ: u64 = 2_660_000;
const PLLIN_MAX_HZ: u64 = 16_000_000;
const VCO_MIN_HZ: u64 = 96_000_000;
const VCO_MAX_HZ: u64 = 344_000_000;
const PLLP_MIN_HZ: u64 = 3_090_000;
const PLLP_MAX_HZ: u64 = 122_000_000;
const PLLQ_MIN_HZ: u64 = 12_000_000;
const PLLQ_MAX_HZ: u64 = 128_000_000;
const PLLR_MIN_HZ: u64 = 12_000_000;
const PLLR_MAX_HZ: u64 = 64_000_000;

/// Configuration for the `HSI16`-driven main `PLL` in `VCORE` Range 1
/// (RM0444 §5.4.4; DS12232 Table 43 / DS13560 Table 47).
///
/// All constructors are `const fn` and panic at compile time (when evaluated in a `const`
/// context) or runtime if any divider or frequency falls outside hardware limits:
/// - `f_PLLIN = 16 MHz / M` in `2.66..=16 MHz` (`M` in `1..=6` on `HSI16`)
/// - `f_VCO = f_PLLIN * N` in `96..=344 MHz` (`N` in `8..=86`)
/// - `f_PLLP = f_VCO / P` in `3.09..=122 MHz` (`P` in `2..=32`)
/// - `f_PLLQ = f_VCO / Q` in `12..=128 MHz` (`Q` in `2..=8`)
/// - `f_PLLR = f_VCO / R` in `12..=64 MHz` (`R` in `2..=8`)
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub struct PllConfig {
    pub(super) m: u8,
    pub(super) n: u8,
    pub(super) p: Option<u8>,
    pub(super) q: Option<u8>,
    pub(super) r: Option<u8>,
}

impl PllConfig {
    /// Creates a `PLL` VCO configuration (`f_VCO = 16 MHz * n / m`) with all outputs initially disabled.
    ///
    /// Enable one or more outputs with [`Self::with_p`], [`Self::with_q`], and [`Self::with_r`].
    ///
    /// # Panics
    ///
    /// Panics if `m` or `n` is out of range or if `f_PLLIN` or `f_VCO` violates Range 1 limits.
    #[must_use]
    pub const fn new(m: u8, n: u8) -> Self {
        assert!(m >= 1 && m <= 8, "PLL input divider M must be in 1..=8");
        let m_u64 = m as u64;
        assert!(
            HSI_HZ >= PLLIN_MIN_HZ * m_u64 && HSI_HZ <= PLLIN_MAX_HZ * m_u64,
            "PLL input frequency (16 MHz / M) must be between 2.66 MHz and 16 MHz (M in 1..=6)"
        );
        assert!(n >= 8 && n <= 86, "PLL multiplier N must be in 8..=86");
        let vco_num = HSI_HZ * (n as u64);
        assert!(
            vco_num >= VCO_MIN_HZ * m_u64 && vco_num <= VCO_MAX_HZ * m_u64,
            "PLL VCO frequency (16 MHz * N / M) must be between 96 MHz and 344 MHz"
        );

        Self {
            m,
            n,
            p: None,
            q: None,
            r: None,
        }
    }

    /// Enables the `PLLPCLK` output with divider `p` (`2..=32`, `3.09..=122 MHz`).
    ///
    /// `PLLPCLK` can feed the `I2S` kernel clock mux independently of `SYSCLK`.
    ///
    /// # Panics
    ///
    /// Panics if `p` is outside `2..=32` or `f_VCO / p` falls outside `3.09..=122 MHz`.
    #[must_use]
    pub const fn with_p(mut self, p: u8) -> Self {
        assert!(p >= 2 && p <= 32, "PLLP divider must be in 2..=32");
        let vco_num = HSI_HZ * (self.n as u64);
        let denom = (self.m as u64) * (p as u64);
        assert!(
            vco_num >= PLLP_MIN_HZ * denom && vco_num <= PLLP_MAX_HZ * denom,
            "PLLPCLK frequency must be between 3.09 MHz and 122 MHz"
        );
        self.p = Some(p);
        self
    }

    /// Enables the `PLLQCLK` output with divider `q` (`2..=8`, `12..=128 MHz`).
    ///
    /// # Panics
    ///
    /// Panics if `q` is outside `2..=8` or `f_VCO / q` falls outside `12..=128 MHz`.
    #[must_use]
    pub const fn with_q(mut self, q: u8) -> Self {
        assert!(q >= 2 && q <= 8, "PLLQ divider must be in 2..=8");
        let vco_num = HSI_HZ * (self.n as u64);
        let denom = (self.m as u64) * (q as u64);
        assert!(
            vco_num >= PLLQ_MIN_HZ * denom && vco_num <= PLLQ_MAX_HZ * denom,
            "PLLQCLK frequency must be between 12 MHz and 128 MHz"
        );
        self.q = Some(q);
        self
    }

    /// Enables the `PLLRCLK` output with divider `r` (`2..=8`, `12..=64 MHz`).
    ///
    /// Required when selecting the `PLL` as `SYSCLK` via [`Config::sysclk_pll`].
    ///
    /// # Panics
    ///
    /// Panics if `r` is outside `2..=8` or `f_VCO / r` falls outside `12..=64 MHz`.
    #[must_use]
    pub const fn with_r(mut self, r: u8) -> Self {
        assert!(r >= 2 && r <= 8, "PLLR divider must be in 2..=8");
        let vco_num = HSI_HZ * (self.n as u64);
        let denom = (self.m as u64) * (r as u64);
        assert!(
            vco_num >= PLLR_MIN_HZ * denom && vco_num <= PLLR_MAX_HZ * denom,
            "PLLRCLK frequency must be between 12 MHz and 64 MHz"
        );
        self.r = Some(r);
        self
    }

    /// Returns the nominal `VCO` output frequency (`16 MHz * N / M`).
    #[must_use]
    pub const fn vco_freq(&self) -> HertzU32 {
        let hz = (HSI_HZ * (self.n as u64)) / (self.m as u64);
        HertzU32::from_raw(hz as u32)
    }

    /// Returns the nominal `PLLPCLK` frequency if `P` is enabled.
    #[must_use]
    pub const fn p_freq(&self) -> Option<HertzU32> {
        match self.p {
            Some(p) => {
                let hz = (HSI_HZ * (self.n as u64)) / ((self.m as u64) * (p as u64));
                Some(HertzU32::from_raw(hz as u32))
            }
            None => None,
        }
    }

    /// Returns the nominal `PLLQCLK` frequency if `Q` is enabled.
    #[must_use]
    pub const fn q_freq(&self) -> Option<HertzU32> {
        match self.q {
            Some(q) => {
                let hz = (HSI_HZ * (self.n as u64)) / ((self.m as u64) * (q as u64));
                Some(HertzU32::from_raw(hz as u32))
            }
            None => None,
        }
    }

    /// Returns the nominal `PLLRCLK` frequency if `R` is enabled.
    #[must_use]
    pub const fn r_freq(&self) -> Option<HertzU32> {
        match self.r {
            Some(r) => {
                let hz = (HSI_HZ * (self.n as u64)) / ((self.m as u64) * (r as u64));
                Some(HertzU32::from_raw(hz as u32))
            }
            None => None,
        }
    }
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub(super) enum SysclkSource {
    Hsisys(Prescaler),
    Pllr,
}

/// MCU clock tree configuration.
///
/// Changing `SYSCLK` (for example via [`Self::sysclk_pll`]) or `PCLK` (via
/// [`Self::apb_prescaler`]) alters the `APB` peripheral clock frequency; peripherals that
/// accept precomputed timing registers (such as [`crate::i2c::Config`]'s `TIMINGR`) must use
/// values calculated for the resulting [`crate::rcc::Rcc::pclk`].
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Config {
    pub(super) sysclk_source: SysclkSource,
    pub(super) pll: Option<PllConfig>,
    pub(super) apb_prescaler: ApbPrescaler,
    pub(super) lsi_enabled: bool,
}

impl Default for Config {
    fn default() -> Self {
        Self::sysclk_hsi(Prescaler::Div1)
    }
}

impl Config {
    /// Selects `HSISYS` as `SYSCLK` with the given `HSI16` prescaler (`PPRE = Div1`, `PLL` and `LSI` off).
    #[must_use]
    pub const fn sysclk_hsi(prescaler: Prescaler) -> Self {
        Self {
            sysclk_source: SysclkSource::Hsisys(prescaler),
            pll: None,
            apb_prescaler: ApbPrescaler::Div1,
            lsi_enabled: false,
        }
    }

    /// Selects `PLLRCLK` from `pll` as `SYSCLK` (`PPRE = Div1`, `LSI` off).
    ///
    /// # Panics
    ///
    /// Panics if `pll` does not have the `R` output enabled via [`PllConfig::with_r`].
    #[must_use]
    pub const fn sysclk_pll(pll: PllConfig) -> Self {
        assert!(
            pll.r.is_some(),
            "Config::sysclk_pll requires PLLR output enabled via PllConfig::with_r"
        );
        Self {
            sysclk_source: SysclkSource::Pllr,
            pll: Some(pll),
            apb_prescaler: ApbPrescaler::Div1,
            lsi_enabled: false,
        }
    }

    /// Configures and enables the `PLL` (for example to drive `I2S` from `PLLPCLK`) without
    /// changing the selected `SYSCLK` source.
    ///
    /// # Panics
    ///
    /// Panics if no `PLL` output (`P`, `Q`, or `R`) is enabled, or if `SYSCLK` uses `PLLRCLK`
    /// and `pll` omits `R`.
    #[must_use]
    pub const fn with_pll(mut self, pll: PllConfig) -> Self {
        assert!(
            pll.p.is_some() || pll.q.is_some() || pll.r.is_some(),
            "Config::with_pll requires at least one PLL output (P, Q, or R)"
        );
        if matches!(self.sysclk_source, SysclkSource::Pllr) {
            assert!(
                pll.r.is_some(),
                "replacing PLL config while SYSCLK uses PLLRCLK requires PllConfig::with_r"
            );
        }
        self.pll = Some(pll);
        self
    }

    /// Sets the `APB` bus clock divider (`PPRE`, dividing `HCLK` to produce `PCLK`).
    #[must_use]
    pub const fn apb_prescaler(mut self, prescaler: ApbPrescaler) -> Self {
        self.apb_prescaler = prescaler;
        self
    }

    /// Enables the `LSI` low-speed internal oscillator (`32 kHz`).
    #[must_use]
    pub const fn enable_lsi(mut self) -> Self {
        self.lsi_enabled = true;
        self
    }
}
