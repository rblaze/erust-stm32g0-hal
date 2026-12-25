//! Reset and Clock Control (`RCC`) driver for system clocks, `PLL`, peripheral bus gating and
//! resets, and peripheral kernel clock selection.

pub mod config;
pub mod i2s;
pub mod lptim;
mod reset_enable;
pub mod tim1;
pub mod usart;

use self::config::{ApbPrescaler, Config, PllConfig, Prescaler, SysclkSource};
use crate::pac::rcc::pllcfgr::PLLSRC;
use crate::pac::{FLASH, RCC};
use crate::pwr::Pwr;

use fugit::HertzU32;

/// Nominal `HSI16` oscillator frequency (`16 MHz`).
pub const HSI_FREQ: HertzU32 = HertzU32::MHz(16);
/// Nominal `LSI` oscillator frequency (`32 kHz`).
pub const LSI_FREQ: HertzU32 = HertzU32::kHz(32);

/// Reset value of `RCC_PLLCFGR` (`PLLN = 16`, `PLLSRC = NoClock`, all outputs disabled).
const PLLCFGR_RESET: u32 = 16 << 8;

/// Extension trait for constraining and configuring the `RCC` peripheral.
pub trait RccExt {
    /// Configures system clocks, `PLL`, `APB` prescaler, and `FLASH` read latency according
    /// to `config` and returns the constrained [`Rcc`].
    ///
    /// Unconditionally promotes `VCORE` to Range 1 via `pwr`, switches temporarily to
    /// `HSISYS` while reconfiguring the `PLL`, and orders `FLASH_ACR.LATENCY` updates around
    /// `SYSCLK` transitions per RM0444 §3.3.4 so instruction fetches stay within timing limits
    /// regardless of prior bootloader state.
    fn constrain(self, config: Config, pwr: &mut Pwr, flash: &mut FLASH) -> Rcc;
}

impl RccExt for RCC {
    fn constrain(self, config: Config, pwr: &mut Pwr, flash: &mut FLASH) -> Rcc {
        let clocks = resolve_clocks(&config);

        // Ensure FLASH register interface clock is active and promote VCORE to Range 1 first.
        // RM0444 Table 13 caps 0 WS in Range 2 at 8 MHz, so reaching Range 1 (0 WS <= 24 MHz)
        // before modifying HSIDIV or FLASH_ACR.LATENCY prevents out-of-spec Flash reads.
        self.ahbenr().modify(|_, w| w.flashen().set_bit());
        let _ = self.ahbenr().read();
        cortex_m::asm::dsb();
        pwr.ensure_range1();

        // Enable HSI16 at 16 MHz (Div1) and switch SW to HSISYS before clearing HPRE.
        // Keeping HPRE intact until SWS confirms HSISYS prevents momentarily running a fast
        // bootloader clock (e.g., 64 MHz PLL with HPRE = Div4 at 0 WS) undivided at HCLK = 64 MHz,
        // and keeping HSIDIV = Div1 avoids running synchronization and PLL lock at 125 kHz.
        self.cr().modify(|_, w| w.hsion().enabled().hsidiv().div1());
        while self.cr().read().hsirdy().is_not_ready() {}

        self.cfgr().modify(|_, w| w.sw().hsisys());
        while !self.cfgr().read().sws().is_hsisys() {}

        // SYSCLK is now 16 MHz (valid at 0 WS in Range 1), so clearing HPRE/PPRE is safe.
        self.cfgr().modify(|_, w| w.hpre().div1().ppre().div1());

        // RM0444 §5.4.4: PLLCFGR fields may only be written while PLLON == 0 and PLLRDY == 0.
        self.cr().modify(|_, w| w.pllon().disabled());
        while self.cr().read().pllrdy().is_locked() {}

        let pllcfgr_bits = encode_pllcfgr(config.pll.as_ref());
        #[allow(unsafe_code)]
        self.pllcfgr().write(|w| unsafe { w.bits(pllcfgr_bits) });

        if config.pll.is_some() {
            self.cr().modify(|_, w| w.pllon().enabled());
            while self.cr().read().pllrdy().is_unlocked() {}
        }

        // RM0444 §3.3.4: raise Flash wait states before increasing HCLK, or lower them after
        // decreasing HCLK. Leave PRFTEN untouched (RM0444 §3.3.5 dual-bank note).
        let target_ws = flash_wait_states(clocks.sysclk);
        let current_ws = flash.acr().read().latency().bits();
        if target_ws > current_ws {
            set_flash_latency(flash, target_ws);
        }

        match config.sysclk_source {
            SysclkSource::Hsisys(div) => {
                self.cr().modify(|_, w| w.hsidiv().variant(div));
                self.cfgr()
                    .modify(|_, w| w.ppre().variant(config.apb_prescaler));
            }
            SysclkSource::Pllr => {
                self.cfgr()
                    .modify(|_, w| w.ppre().variant(config.apb_prescaler).sw().pllr());
                while !self.cfgr().read().sws().is_pllr() {}
            }
        }

        if target_ws < current_ws {
            set_flash_latency(flash, target_ws);
        }

        if config.lsi_enabled {
            self.csr().modify(|_, w| w.lsion().enabled());
            while self.csr().read().lsirdy().is_not_ready() {}
        } else {
            self.csr().modify(|_, w| w.lsion().disabled());
        }

        Rcc {
            rcc: self,
            sysclk: clocks.sysclk,
            pclk: clocks.pclk,
            tim_pclk: clocks.tim_pclk,
            pllp_clk: clocks.pllp_clk,
            pllq_clk: clocks.pllq_clk,
            tim1_pllq_valid: clocks.tim1_pllq_valid,
            i2s_ckin: None,
        }
    }
}

fn set_flash_latency(flash: &mut FLASH, wait_states: u8) {
    #[allow(unsafe_code)]
    flash
        .acr()
        .modify(|_, w| unsafe { w.latency().bits(wait_states) });
    while flash.acr().read().latency().bits() != wait_states {}
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
struct ResolvedClocks {
    sysclk: HertzU32,
    pclk: HertzU32,
    tim_pclk: HertzU32,
    pllp_clk: Option<HertzU32>,
    pllq_clk: Option<HertzU32>,
    tim1_pllq_valid: bool,
}

const fn hsisys_divider(prescaler: Prescaler) -> u32 {
    match prescaler {
        Prescaler::Div1 => 1,
        Prescaler::Div2 => 2,
        Prescaler::Div4 => 4,
        Prescaler::Div8 => 8,
        Prescaler::Div16 => 16,
        Prescaler::Div32 => 32,
        Prescaler::Div64 => 64,
        Prescaler::Div128 => 128,
    }
}

const fn apb_divider(prescaler: ApbPrescaler) -> u32 {
    match prescaler {
        ApbPrescaler::Div1 => 1,
        ApbPrescaler::Div2 => 2,
        ApbPrescaler::Div4 => 4,
        ApbPrescaler::Div8 => 8,
        ApbPrescaler::Div16 => 16,
    }
}

fn resolve_clocks(config: &Config) -> ResolvedClocks {
    let sysclk = match config.sysclk_source {
        SysclkSource::Hsisys(div) => HertzU32::from_raw(HSI_FREQ.to_Hz() / hsisys_divider(div)),
        SysclkSource::Pllr => config
            .pll
            .as_ref()
            .and_then(PllConfig::r_freq)
            .expect("SysclkSource::Pllr requires PLLR output"),
    };
    let apb_div = apb_divider(config.apb_prescaler);
    let pclk = HertzU32::from_raw(sysclk.to_Hz() / apb_div);
    // RM0444 §5.2.13: TIMPCLK equals PCLK for PPRE = Div1, else 2 * PCLK.
    // Dividing sysclk by (apb_div / 2) avoids losing 1 Hz when sysclk is odd.
    let tim_pclk = if apb_div == 1 {
        pclk
    } else {
        HertzU32::from_raw(sysclk.to_Hz() / (apb_div / 2))
    };
    let pllp_clk = config.pll.as_ref().and_then(PllConfig::p_freq);
    let pllq_clk = config.pll.as_ref().and_then(PllConfig::q_freq);
    // RM0444 §5.2.13: TIM1/TIM15 may select PLLQCLK only when PCLK derives from PLLRCLK
    // and PLLQCLK is an integer multiple >= 2 of PCLK. Check exact divider ratios to avoid
    // losing divisibility on truncated HertzU32 values (e.g., 57_333_333 / 28_666_666).
    let tim1_pllq_valid = match (config.sysclk_source, config.pll.as_ref()) {
        (SysclkSource::Pllr, Some(pll)) => match (pll.r, pll.q) {
            (Some(r), Some(q)) => {
                let r_apb = u32::from(r) * apb_div;
                let q_u32 = u32::from(q);
                r_apb.is_multiple_of(q_u32) && (r_apb / q_u32) >= 2
            }
            _ => false,
        },
        _ => false,
    };

    ResolvedClocks {
        sysclk,
        pclk,
        tim_pclk,
        pllp_clk,
        pllq_clk,
        tim1_pllq_valid,
    }
}

/// Returns the required `FLASH_ACR.LATENCY` wait-state count in `VCORE` Range 1 (RM0444 Table 13).
#[must_use]
const fn flash_wait_states(hclk: HertzU32) -> u8 {
    let hz = hclk.to_Hz();
    if hz <= 24_000_000 {
        0
    } else if hz <= 48_000_000 {
        1
    } else {
        2
    }
}

/// Encodes `RCC_PLLCFGR` for an optional `HSI16`-sourced [`PllConfig`] (RM0444 §5.4.4).
///
/// When `pll` is `None`, selects `PLLSRC = NoClock` (`00`) and leaves all outputs disabled
/// to minimize power consumption. Disabled output dividers write `1` (`/2`) rather than
/// reserved `0`.
#[must_use]
fn encode_pllcfgr(pll: Option<&PllConfig>) -> u32 {
    let Some(pll) = pll else {
        return PLLCFGR_RESET;
    };

    let pllsrc = PLLSRC::Hsi16 as u32;
    let pllm = u32::from(pll.m - 1) << 4;
    let plln = u32::from(pll.n) << 8;
    let (pllpen, pllp) = match pll.p {
        Some(p) => (1u32 << 16, u32::from(p - 1) << 17),
        None => (0, 1u32 << 17),
    };
    let (pllqen, pllq) = match pll.q {
        Some(q) => (1u32 << 24, u32::from(q - 1) << 25),
        None => (0, 1u32 << 25),
    };
    let (pllren, pllr) = match pll.r {
        Some(r) => (1u32 << 28, u32::from(r - 1) << 29),
        None => (0, 1u32 << 29),
    };

    pllsrc | pllm | plln | pllpen | pllp | pllqen | pllq | pllren | pllr
}

/// Peripheral clock enable, disable, and reset operations.
pub trait ResetEnable {
    /// Enables the peripheral bus clock and enforces the 2-clock-cycle synchronization readback
    /// and `dsb()` delay (RM0444 §5.2.17).
    fn enable(rcc: &mut Rcc);

    /// Disables the peripheral bus clock.
    fn disable(rcc: &mut Rcc);

    /// Pulses the peripheral reset bit in `RCC_*RSTR` to restore hardware reset defaults.
    ///
    /// Hardware shares some reset bits across peripherals: `DMA1` and `DMA2` reset `DMAMUX`,
    /// `SYSCFG` shares reset with `COMP` and `VREFBUF`, and `FDCAN1`/`FDCAN2` share one reset
    /// bit on `stm32g0b1`.
    fn reset(rcc: &mut Rcc);
}

/// Constrained `RCC` peripheral tracking configured bus and `PLL` frequencies.
#[derive(Debug)]
pub struct Rcc {
    rcc: RCC,
    sysclk: HertzU32,
    pclk: HertzU32,
    tim_pclk: HertzU32,
    pllp_clk: Option<HertzU32>,
    pllq_clk: Option<HertzU32>,
    tim1_pllq_valid: bool,
    i2s_ckin: Option<HertzU32>,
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

    /// Returns the configured `SYSCLK` (and `HCLK`, since `HPRE = Div1`) frequency.
    #[must_use]
    pub fn sysclk(&self) -> HertzU32 {
        self.sysclk
    }

    /// Returns the configured `APB` peripheral clock (`PCLK`) frequency.
    #[must_use]
    pub fn pclk(&self) -> HertzU32 {
        self.pclk
    }

    /// Returns the configured timer kernel clock (`TIMPCLK`) frequency.
    ///
    /// Equals `PCLK` when `PPRE` is `Div1`, or `2 * PCLK` otherwise (RM0444 §5.2.13).
    #[must_use]
    pub fn tim_pclk(&self) -> HertzU32 {
        self.tim_pclk
    }

    /// Returns the `PLL` `P` output (`PLLPCLK`) frequency, if enabled.
    #[must_use]
    pub fn pllp_clk(&self) -> Option<HertzU32> {
        self.pllp_clk
    }

    /// Returns the `PLL` `Q` output (`PLLQCLK`) frequency, if enabled.
    #[must_use]
    pub fn pllq_clk(&self) -> Option<HertzU32> {
        self.pllq_clk
    }

    /// Reports whether `PLLQCLK` satisfies RM0444 §5.2.13 constraints for `TIM1`
    /// (`PCLK` derived from `PLLRCLK`, and `PLLQCLK / PCLK` an integer `>= 2`).
    #[must_use]
    pub(crate) fn tim1_pllq_valid(&self) -> bool {
        self.tim1_pllq_valid
    }

    /// Configures `pin` (`PA12` or `PC9`) as the external `I2S_CKIN` clock input at `freq`.
    ///
    /// Consumes `pin` so the alternate-function assignment remains valid while [`i2s::I2sClock::Ckin`]
    /// is selected. Because obtaining `pin` requires `GPIOx::split(&mut rcc)`, port reset has
    /// already completed before this call configures the pin mux.
    ///
    /// # Panics
    ///
    /// Panics if `freq` is `0 Hz` or if an `I2S_CKIN` pin has already been configured.
    pub fn enable_i2s_ckin<PIN: i2s::I2sCkinPin>(&mut self, mut pin: PIN, freq: HertzU32) {
        assert!(freq.to_Hz() > 0, "I2S_CKIN frequency must be non-zero");
        assert!(
            self.i2s_ckin.is_none(),
            "I2S_CKIN pin is already configured"
        );
        pin.setup();
        self.i2s_ckin = Some(freq);
    }

    /// Returns the configured external `I2S_CKIN` clock frequency, if enabled via
    /// [`Self::enable_i2s_ckin`].
    #[must_use]
    pub fn i2s_ckin(&self) -> Option<HertzU32> {
        self.i2s_ckin
    }

    #[cfg(test)]
    pub(crate) fn new_for_test(rcc: RCC, pclk: HertzU32) -> Self {
        Self {
            rcc,
            sysclk: pclk,
            pclk,
            tim_pclk: pclk,
            pllp_clk: None,
            pllq_clk: None,
            tim1_pllq_valid: false,
            i2s_ckin: None,
        }
    }
}

/// Converts a duration in microseconds to the minimum number of `SYSCLK` cycles,
/// rounding up and saturating at `u32::MAX`.
#[must_use]
pub(crate) fn us_to_cycles(us: u32, sysclk: HertzU32) -> u32 {
    let cycles = (u64::from(us) * u64::from(sysclk.to_Hz())).div_ceil(1_000_000);
    u32::try_from(cycles).unwrap_or(u32::MAX)
}

/// Converts a duration in `SYSCLK` cycles to the iteration count passed to
/// `cortex_m::asm::delay`.
///
/// On Cortex-M0+, the 8-byte-aligned `subs; bne` loop in `cortex-m` fits in a single
/// 64-bit Flash buffer line and runs with zero wait states even at `64 MHz` (RM0444 §3.3.5),
/// taking `3` `SYSCLK` cycles per iteration. Rounding up with `div_ceil(3)` keeps the
/// return value non-zero for every `cycles > 0` (avoiding `asm::delay(0)`) while waiting
/// at least `cycles` and at most `cycles + 4` `SYSCLK` cycles on `cortex-m 0.7.10`.
#[must_use]
pub(crate) const fn sysclk_cycles_to_delay_arg(cycles: u32) -> u32 {
    cycles.div_ceil(3)
}

/// Busy-waits for at least `cycles` `SYSCLK` cycles on Cortex-M0+.
#[inline(always)]
pub(crate) fn delay_sysclk_cycles(cycles: u32) {
    let arg = sysclk_cycles_to_delay_arg(cycles);
    // Guard against `arg == 0` so `asm::delay` is never called with zero iterations.
    if arg > 0 {
        #[cfg(target_arch = "arm")]
        cortex_m::asm::delay(arg);
    }
}

/// Busy-waits for at least `us` microseconds at the given `sysclk` frequency.
pub(crate) fn delay_us(us: u32, sysclk: HertzU32) {
    delay_sysclk_cycles(us_to_cycles(us, sysclk));
}

#[cfg(test)]
mod test {
    use super::*;

    #[test]
    fn test_us_to_cycles() {
        assert_eq!(us_to_cycles(0, HertzU32::MHz(16)), 0);
        assert_eq!(us_to_cycles(20, HertzU32::MHz(16)), 320);
        // Sub-1-MHz clock (HSI16 / 128 = 125 kHz) must round up rather than truncate to zero.
        assert_eq!(us_to_cycles(1, HertzU32::kHz(125)), 1);
        assert_eq!(us_to_cycles(20, HertzU32::kHz(125)), 3);
        // Fractional-kHz PLL clock (57_333_333 Hz) must not truncate short on multi-ms delays.
        assert_eq!(us_to_cycles(2_000, HertzU32::from_raw(57_333_333)), 114_667);
        // Large delays saturate cleanly at u32::MAX instead of overflowing.
        assert_eq!(us_to_cycles(u32::MAX, HertzU32::MHz(64)), u32::MAX);
    }

    #[test]
    fn test_sysclk_cycles_to_delay_arg() {
        assert_eq!(sysclk_cycles_to_delay_arg(0), 0);
        for cycles in 1..=3 {
            assert_eq!(sysclk_cycles_to_delay_arg(cycles), 1);
        }
        for cycles in 4..=6 {
            assert_eq!(sysclk_cycles_to_delay_arg(cycles), 2);
        }
        assert_eq!(sysclk_cycles_to_delay_arg(635), 212);
        assert_eq!(sysclk_cycles_to_delay_arg(u32::MAX), u32::MAX.div_ceil(3));

        for cycles in [1u32, 2, 3, 4, 5, 6, 7, 8, 9, 10, 635, u32::MAX] {
            let arg = sysclk_cycles_to_delay_arg(cycles);
            let iter_cycles = u64::from(arg) * 3;
            assert!(iter_cycles >= u64::from(cycles));
            assert!(iter_cycles <= u64::from(cycles) + 2);
        }

        // Exercise host no-op entry points cleanly.
        delay_sysclk_cycles(0);
        delay_sysclk_cycles(635);
        delay_us(0, HertzU32::MHz(16));
        delay_us(20, HertzU32::MHz(16));
    }

    #[test]
    fn test_pll_audio_and_max_sysclk_frequencies() {
        // Mid-range VCO audio profile: M = 4, N = 43 -> VCO = 172 MHz, R = 3 -> 57.333 MHz, P = 2 -> 86 MHz.
        let audio_pll = const { PllConfig::new(4, 43).with_r(3).with_p(2) };
        assert_eq!(audio_pll.vco_freq(), HertzU32::MHz(172));
        assert_eq!(audio_pll.r_freq(), Some(HertzU32::from_raw(57_333_333)));
        assert_eq!(audio_pll.p_freq(), Some(HertzU32::MHz(86)));
        assert_eq!(audio_pll.q_freq(), None);

        let cfg = const { Config::sysclk_pll(PllConfig::new(4, 43).with_r(3).with_p(2)) };
        let resolved = resolve_clocks(&cfg);
        assert_eq!(resolved.sysclk, HertzU32::from_raw(57_333_333));
        assert_eq!(resolved.pclk, HertzU32::from_raw(57_333_333));
        assert_eq!(resolved.pllp_clk, Some(HertzU32::MHz(86)));
        assert_eq!(resolved.pllq_clk, None);

        // Non-integer 16 MHz / M input clocks (M = 3 and M = 6) must not suffer intermediate truncation.
        let pll_m3 = const { PllConfig::new(3, 36).with_r(3).with_q(4) };
        assert_eq!(pll_m3.vco_freq(), HertzU32::MHz(192));
        assert_eq!(pll_m3.r_freq(), Some(HertzU32::MHz(64)));
        assert_eq!(pll_m3.q_freq(), Some(HertzU32::MHz(48)));

        let pll_m6 = const { PllConfig::new(6, 36).with_r(2) };
        assert_eq!(pll_m6.vco_freq(), HertzU32::MHz(96));
        assert_eq!(pll_m6.r_freq(), Some(HertzU32::MHz(48)));

        // HSISYS SYSCLK with auxiliary PLLP + APB prescaler.
        let hsi_with_pllp = const {
            Config::sysclk_hsi(Prescaler::Div2)
                .with_pll(PllConfig::new(2, 12).with_p(2))
                .apb_prescaler(ApbPrescaler::Div4)
        };
        let resolved_hsi = resolve_clocks(&hsi_with_pllp);
        assert_eq!(resolved_hsi.sysclk, HertzU32::MHz(8));
        assert_eq!(resolved_hsi.pclk, HertzU32::MHz(2));
        assert_eq!(resolved_hsi.tim_pclk, HertzU32::MHz(4));
        assert_eq!(resolved_hsi.pllp_clk, Some(HertzU32::MHz(48)));
    }

    #[test]
    #[allow(unsafe_code)]
    fn test_tim_pclk_across_apb_prescalers() {
        let cases = [
            (ApbPrescaler::Div1, 64_000_000, 64_000_000),
            (ApbPrescaler::Div2, 32_000_000, 64_000_000),
            (ApbPrescaler::Div4, 16_000_000, 32_000_000),
            (ApbPrescaler::Div8, 8_000_000, 16_000_000),
            (ApbPrescaler::Div16, 4_000_000, 8_000_000),
        ];
        for (prescaler, expected_pclk, expected_tim_pclk) in cases {
            let cfg = Config::sysclk_pll(PllConfig::new(2, 16).with_r(2)).apb_prescaler(prescaler);
            let resolved = resolve_clocks(&cfg);
            assert_eq!(resolved.pclk, HertzU32::from_raw(expected_pclk));
            assert_eq!(resolved.tim_pclk, HertzU32::from_raw(expected_tim_pclk));
        }

        // Odd-Hz PLLR SYSCLK (57_333_333 Hz) must not lose 1 Hz via intermediate truncation.
        let odd_cfg = const {
            Config::sysclk_pll(PllConfig::new(4, 43).with_r(3)).apb_prescaler(ApbPrescaler::Div2)
        };
        let resolved_odd = resolve_clocks(&odd_cfg);
        assert_eq!(resolved_odd.pclk, HertzU32::from_raw(28_666_666));
        assert_eq!(resolved_odd.tim_pclk, HertzU32::from_raw(57_333_333));

        let raw_rcc = unsafe { core::mem::MaybeUninit::<RCC>::zeroed().assume_init() };
        let rcc = Rcc::new_for_test(raw_rcc, HertzU32::MHz(16));
        assert_eq!(rcc.tim_pclk(), HertzU32::MHz(16));
    }

    #[test]
    fn test_encode_pllcfgr_bits() {
        assert_eq!(encode_pllcfgr(None), 0x0000_1000);

        // M = 4 (PLLM = 3), N = 43, P = 2 (PLLPEN = 1, PLLP = 1), Q = None (PLLQEN = 0, PLLQ = 1),
        // R = 3 (PLLREN = 1, PLLR = 2), PLLSRC = HSI16 (2).
        let pll = PllConfig::new(4, 43).with_p(2).with_r(3);
        let bits = encode_pllcfgr(Some(&pll));
        assert_eq!(bits & 0b11, 0b10); // PLLSRC = HSI16
        assert_eq!((bits >> 4) & 0x7, 3); // PLLM = 4 - 1
        assert_eq!((bits >> 8) & 0x7F, 43); // PLLN = 43 (direct, not N - 1)
        assert_eq!((bits >> 16) & 1, 1); // PLLPEN = 1
        assert_eq!((bits >> 17) & 0x1F, 1); // PLLP = 2 - 1
        assert_eq!((bits >> 24) & 1, 0); // PLLQEN = 0
        assert_eq!((bits >> 25) & 0x7, 1); // PLLQ = non-reserved 1 when disabled
        assert_eq!((bits >> 28) & 1, 1); // PLLREN = 1
        assert_eq!((bits >> 29) & 0x7, 2); // PLLR = 3 - 1
        // Reserved bits [3:2], [7], [15], [23:22] must remain 0.
        assert_eq!(bits & 0x00C0_808C, 0);

        let pll_p32_q8 = PllConfig::new(1, 16).with_p(32).with_q(8);
        let bits2 = encode_pllcfgr(Some(&pll_p32_q8));
        assert_eq!((bits2 >> 4) & 0x7, 0); // PLLM = 1 - 1
        assert_eq!((bits2 >> 17) & 0x1F, 31); // PLLP = 32 - 1
        assert_eq!((bits2 >> 24) & 1, 1); // PLLQEN = 1
        assert_eq!((bits2 >> 25) & 0x7, 7); // PLLQ = 8 - 1
        assert_eq!((bits2 >> 28) & 1, 0); // PLLREN = 0
    }

    #[test]
    fn test_flash_wait_states_boundaries() {
        assert_eq!(flash_wait_states(HertzU32::kHz(125)), 0);
        assert_eq!(flash_wait_states(HertzU32::MHz(16)), 0);
        assert_eq!(flash_wait_states(HertzU32::MHz(24)), 0);
        assert_eq!(flash_wait_states(HertzU32::from_raw(24_000_001)), 1);
        assert_eq!(flash_wait_states(HertzU32::MHz(48)), 1);
        assert_eq!(flash_wait_states(HertzU32::from_raw(48_000_001)), 2);
        assert_eq!(flash_wait_states(HertzU32::from_raw(57_333_333)), 2);
        assert_eq!(flash_wait_states(HertzU32::MHz(64)), 2);
    }

    #[test]
    #[should_panic(expected = "PLL input divider M must be in 1..=8")]
    fn test_pll_m_zero_panics() {
        let _ = PllConfig::new(0, 16);
    }

    #[test]
    #[should_panic(expected = "PLL input frequency")]
    fn test_pll_m_too_large_for_hsi16_panics() {
        // 16 MHz / 7 = 2.286 MHz < 2.66 MHz minimum f_PLLIN.
        let _ = PllConfig::new(7, 48);
    }

    #[test]
    #[should_panic(expected = "PLL multiplier N must be in 8..=86")]
    fn test_pll_n_out_of_range_panics() {
        let _ = PllConfig::new(1, 87);
    }

    #[test]
    #[should_panic(expected = "PLL VCO frequency")]
    fn test_pll_vco_below_96mhz_panics() {
        // 16 MHz / 2 * 11 = 88 MHz < 96 MHz.
        let _ = PllConfig::new(2, 11);
    }

    #[test]
    #[should_panic(expected = "PLL VCO frequency")]
    fn test_pll_vco_above_344mhz_panics() {
        // 16 MHz / 1 * 22 = 352 MHz > 344 MHz.
        let _ = PllConfig::new(1, 22);
    }

    #[test]
    #[should_panic(expected = "PLLPCLK frequency")]
    fn test_pll_p_below_min_panics() {
        // VCO = 96 MHz, P = 32 -> 3.00 MHz < 3.09 MHz.
        let _ = PllConfig::new(2, 12).with_p(32);
    }

    #[test]
    #[should_panic(expected = "PLLPCLK frequency")]
    fn test_pll_p_above_max_panics() {
        // VCO = 256 MHz, P = 2 -> 128 MHz > 122 MHz.
        let _ = PllConfig::new(1, 16).with_p(2);
    }

    #[test]
    #[should_panic(expected = "PLLRCLK frequency")]
    fn test_pll_r_above_64mhz_panics() {
        // VCO = 144 MHz, R = 2 -> 72 MHz > 64 MHz.
        let _ = PllConfig::new(1, 9).with_r(2);
    }

    #[test]
    #[should_panic(expected = "Config::sysclk_pll requires PLLR")]
    fn test_sysclk_pll_without_r_panics() {
        let _ = Config::sysclk_pll(PllConfig::new(4, 43).with_p(2));
    }

    #[test]
    #[should_panic(expected = "Config::with_pll requires at least one PLL output")]
    fn test_with_pll_no_outputs_panics() {
        let _ = Config::default().with_pll(PllConfig::new(2, 12));
    }

    struct MockCkinPin;
    impl i2s::sealed::I2sCkinPin for MockCkinPin {
        fn setup(&mut self) {}
    }
    impl i2s::I2sCkinPin for MockCkinPin {}

    #[test]
    #[allow(unsafe_code)]
    #[should_panic(expected = "I2S_CKIN frequency must be non-zero")]
    fn test_enable_i2s_ckin_zero_hz_panics() {
        let raw_rcc = unsafe { core::mem::MaybeUninit::<RCC>::zeroed().assume_init() };
        let mut rcc = Rcc::new_for_test(raw_rcc, HertzU32::MHz(16));
        rcc.enable_i2s_ckin(MockCkinPin, HertzU32::from_raw(0));
    }

    #[test]
    #[allow(unsafe_code)]
    #[should_panic(expected = "I2S_CKIN pin is already configured")]
    fn test_enable_i2s_ckin_twice_panics() {
        let raw_rcc = unsafe { core::mem::MaybeUninit::<RCC>::zeroed().assume_init() };
        let mut rcc = Rcc::new_for_test(raw_rcc, HertzU32::MHz(16));
        rcc.enable_i2s_ckin(MockCkinPin, HertzU32::from_raw(12_288_000));
        assert_eq!(rcc.i2s_ckin(), Some(HertzU32::from_raw(12_288_000)));
        rcc.enable_i2s_ckin(MockCkinPin, HertzU32::from_raw(11_289_600));
    }

    #[test]
    fn test_tim1_pllq_valid_matrix() {
        // Non-PLLR PCLK with PLLQ enabled is forbidden.
        let hsi_cfg = Config::sysclk_hsi(Prescaler::Div1).with_pll(PllConfig::new(1, 16).with_q(2));
        assert!(!resolve_clocks(&hsi_cfg).tim1_pllq_valid);

        // 1x ratio (64 MHz / 64 MHz) is forbidden.
        let ratio_1x = Config::sysclk_pll(PllConfig::new(1, 8).with_r(2).with_q(2));
        assert!(!resolve_clocks(&ratio_1x).tim1_pllq_valid);

        // Sub-PCLK ratio (48 MHz / 64 MHz = 0.75x) is forbidden.
        let ratio_0_75x = Config::sysclk_pll(PllConfig::new(3, 36).with_r(3).with_q(4));
        assert!(!resolve_clocks(&ratio_0_75x).tim1_pllq_valid);

        // Non-integer ratio (64 MHz / 48 MHz = 4/3x) is forbidden.
        let ratio_4_3x = Config::sysclk_pll(PllConfig::new(1, 12).with_r(4).with_q(3));
        assert!(!resolve_clocks(&ratio_4_3x).tim1_pllq_valid);

        // Exact 2x ratio via R/Q (128 MHz / 64 MHz) is allowed.
        let ratio_2x_rq = Config::sysclk_pll(PllConfig::new(1, 16).with_r(4).with_q(2));
        assert!(resolve_clocks(&ratio_2x_rq).tim1_pllq_valid);

        // Exact 2x ratio via APB prescaler (64 MHz / 32 MHz) is allowed.
        let ratio_2x_apb = Config::sysclk_pll(PllConfig::new(1, 8).with_r(2).with_q(2))
            .apb_prescaler(ApbPrescaler::Div2);
        assert!(resolve_clocks(&ratio_2x_apb).tim1_pllq_valid);

        // Odd-Hz VCO (172 MHz): exact ratio is 2x even though truncated Hz differ by 1.
        let odd_vco = Config::sysclk_pll(PllConfig::new(4, 43).with_r(3).with_q(3))
            .apb_prescaler(ApbPrescaler::Div2);
        let odd_clocks = resolve_clocks(&odd_vco);
        assert_eq!(odd_clocks.pllq_clk, Some(HertzU32::from_raw(57_333_333)));
        assert_eq!(odd_clocks.pclk, HertzU32::from_raw(28_666_666));
        assert!(odd_clocks.tim1_pllq_valid);
    }
}
