//! Analog-to-Digital Converter (`ADC`) driver with hardware calibration, `VREFINT` supply
//! measurement, and automatic voltage-regulator power-down.

use crate::gpio::Analog;
use crate::gpio::gpioa::{PA0, PA1, PA2, PA3, PA4, PA5, PA6, PA7};
use crate::gpio::gpiob::{PB0, PB1, PB2, PB10, PB11, PB12};
use crate::gpio::gpioc::{PC4, PC5};
use crate::pac::ADC;
use crate::pac::adc::RegisterBlock;
use crate::rcc::{Rcc, ResetEnable};

use fugit::HertzU32;

/// Programmable `ADC` sampling duration in `f_ADC` clock cycles.
pub use crate::pac::adc::smpr::SMP1 as SampleTime;

/// Factory `VREFINT` raw 12-bit calibration value address in engineering bytes
/// (DS12232 / DS13560 Table 6).
const VREFINT_CAL_ADDR: usize = 0x1FFF_75AA;

/// Characterization `VDDA` / `VREF+` voltage in millivolts used during factory
/// `VREFINT` calibration (`3.0 V ± 10 mV`, DS12232 / DS13560 Table 6).
const VREFINT_CAL_MV: u32 = 3_000;

/// Maximum `ADC` internal voltage regulator startup time in microseconds
/// (`t_ADCVREG_STUP`, DS12232 Table 56 / DS13560 Table 63).
const T_ADCVREG_STUP_US: u32 = 20;

/// Maximum `VREFINT` buffer startup time in microseconds
/// (`t_start_vrefint`, DS12232 Table 24 / DS13560 Table 27).
const T_START_VREFINT_US: u32 = 12;

/// Minimum `PCLK` frequency (`280 kHz`) required for `f_ADC = PCLK / 2 >= 140 kHz`
/// (DS12760 Table 58 / DS12231 Table 58 / DS13560 Table 63).
const MIN_ADC_PCLK_HZ: u32 = 280_000;

/// Extension trait for constraining and initializing the `ADC` peripheral.
pub trait AdcExt {
    /// Enables and resets `ADC` and configures 12-bit single-channel conversions clocked at
    /// `PCLK / 2`.
    ///
    /// Leaves the internal voltage regulator off until [`Adc::calibrate`] or a conversion runs,
    /// and disables it automatically afterward to avoid quiescent current in `Stop` modes.
    ///
    /// External channels default to [`SampleTime::Cycles39_5`] on `SMP1`, while internal
    /// `VREFINT` (`Ch13`) is pinned to [`SampleTime::Cycles160_5`] on `SMP2` so `read_vref`
    /// always satisfies the `4 µs` minimum sampling time up to the `35 MHz` maximum `f_ADC`.
    ///
    /// # Panics
    ///
    /// Panics if `rcc.pclk()` is below `280 kHz`, which would clock `ADC` below its
    /// `140 kHz` minimum operating frequency under `CKMODE = PclkDiv2`.
    fn constrain(self, rcc: &mut Rcc) -> Adc;
}

fn enable_regulator_reg(adc: &RegisterBlock) -> bool {
    if adc.cr().read().advregen().is_disabled() {
        adc.cr().modify(|_, w| w.advregen().enabled());
        return true;
    }
    false
}

fn disable_regulator_reg(adc: &RegisterBlock) {
    // `ADC_CR::ONE_TO_MODIFY_FIELDS_BITMAP` masks ADEN/ADDIS/ADSTART/ADSTP/ADCAL during
    // modify(), so clearing ADVREGEN cannot trigger command bits.
    adc.cr().modify(|_, w| w.advregen().disabled());
    // Read back CR so the APB write finishes before deep sleep stops the bus clock.
    let _ = adc.cr().read();
}

fn assert_valid_adc_pclk(pclk: HertzU32) {
    assert!(
        pclk.to_Hz() >= MIN_ADC_PCLK_HZ,
        "ADC requires PCLK >= 280 kHz for f_ADC = PCLK / 2 >= 140 kHz (got {} Hz)",
        pclk.to_Hz()
    );
}

/// Constrained `ADC` driver.
#[derive(Debug)]
pub struct Adc {
    adc: ADC,
    sysclk: HertzU32,
    vref_cache: Option<u16>,
}

impl AdcExt for ADC {
    fn constrain(self, rcc: &mut Rcc) -> Adc {
        assert_valid_adc_pclk(rcc.pclk());
        let sysclk = rcc.sysclk();
        ADC::enable(rcc);
        ADC::reset(rcc);

        // Leave CFGR1.CHSELRMOD at its reset value (0 = BitPerInput) so all 19 channels
        // (Ch0..Ch18) remain addressable via CHSELR0.
        // Clock the analog block from PCLK/2 to guarantee a 50% duty cycle (RM0444 §15.3.5).
        self.cfgr2().write(|w| w.ckmode().pclk_div2());

        // Dedicate SMP2 (160.5 cycles >= 4.59 us at <= 35 MHz) to Ch13 (VREFINT) so user
        // changes to SMP1 for external pins cannot violate t_S_vrefint (>= 4 us).
        self.smpr()
            .write(|w| w.smp1().cycles39_5().smp2().cycles160_5().smpsel13().smp2());

        Adc {
            adc: self,
            sysclk,
            vref_cache: None,
        }
    }
}

impl Adc {
    /// Sets the sampling duration applied to external `ADC` channels (`SMP1`).
    ///
    /// Internal `VREFINT` (`Ch13`) remains bound to `SMP2` (`160.5` cycles) so `read_vref`
    /// stays within datasheet timing limits regardless of this setting.
    pub fn set_sample_time(&mut self, sample_time: SampleTime) {
        self.adc.smpr().modify(|_, w| w.smp1().variant(sample_time));
    }

    /// Runs hardware offset self-calibration and applies the RM0444 Rev 6 §15.3.3 factor fix.
    ///
    /// The resulting `CALFACT` value is retained when the internal regulator powers down and
    /// across `Stop 0`/`Stop 1` modes (RM0444 §15.3.3). Also invalidates any cached `VREF+`
    /// measurement so subsequent [`Adc::read_voltage`] calls re-sample `VREFINT` with the
    /// updated calibration factor.
    pub fn calibrate(&mut self) {
        self.ensure_regulator_on();
        self.adc.isr().write(|w| w.eocal().clear());
        self.adc.cr().modify(|_, w| w.adcal().start_calibration());
        while self.adc.cr().read().adcal().is_calibrating() {}
        self.adc.isr().write(|w| w.eocal().clear());

        // RM0444 Rev 6 §15.3.3 step 4: hardware stores `calfact - 1`; increment and clamp
        // to 7-bit 0x7F, then write CALFACT while ADEN = 1 and ADSTART = 0 (§15.12.15).
        let calfact = self
            .adc
            .calfact()
            .read()
            .calfact()
            .bits()
            .saturating_add(1)
            .min(0x7F);
        self.power_on();
        self.adc.calfact().write(|w| w.calfact().set(calfact));
        self.power_off();

        self.vref_cache = None;
    }

    fn ensure_regulator_on(&mut self) {
        // RM0444 §15.3.2: enable the internal voltage regulator and wait t_ADCVREG_STUP
        // before launching calibration or enabling the ADC.
        if enable_regulator_reg(&self.adc) {
            crate::rcc::delay_us(T_ADCVREG_STUP_US, self.sysclk);
        }
    }

    fn power_on(&mut self) {
        self.ensure_regulator_on();
        // RM0444 §15.3.4: clear ADRDY by writing 1 before setting ADEN.
        self.adc.isr().write(|w| w.adrdy().clear());
        self.adc.cr().modify(|_, w| w.aden().enabled());
        while self.adc.isr().read().adrdy().is_not_ready() {}
    }

    fn power_off(&mut self) {
        self.adc.cr().modify(|_, w| w.addis().disable());
        while self.adc.cr().read().aden().is_enabled() {}
        // RM0444 §15.3.2 & §15.3.3: disable ADVREGEN once ADEN = 0 to avoid regulator quiescent
        // current in Stop modes. Hardware retains CALFACT while ADVREGEN = 0.
        disable_regulator_reg(&self.adc);
    }

    /// Performs a single blocking 12-bit conversion on `pin` and returns the raw count (`0..=4095`).
    ///
    /// Enables the internal voltage regulator (`+20 µs`, `t_ADCVREG_STUP`) and `ADEN` for the
    /// conversion, then disables both before returning to avoid quiescent current in `Stop` modes.
    pub fn read<PIN>(&mut self, pin: &mut PIN) -> u16
    where
        PIN: AdcPin,
    {
        let _ = pin;
        self.power_on();

        self.adc.isr().write(|w| w.ccrdy().clear());
        self.adc
            .chselr0()
            .write(|w| w.chsel(PIN::CHANNEL).selected());
        while self.adc.isr().read().ccrdy().is_not_complete() {}

        self.adc
            .isr()
            .write(|w| w.eoc().clear().eos().clear().ovr().clear());
        self.adc.cr().modify(|_, w| w.adstart().start_conversion());
        while self.adc.isr().read().eos().is_not_complete() {}

        // Read DR before powering down; reading DR also clears EOC in hardware.
        let sample = self.adc.dr().read().data().bits();
        self.adc.isr().write(|w| w.eos().clear());
        self.power_off();
        sample
    }

    /// Measures `pin` and converts the reading to millivolts using the cached `VREF+` value.
    ///
    /// Samples and caches `VREFINT` on the first call (or after [`Adc::calibrate`]). Call
    /// [`Adc::read_vref`] directly to refresh the cached supply reference when `VDDA` changes.
    pub fn read_voltage<PIN>(&mut self, pin: &mut PIN) -> u16
    where
        PIN: AdcPin,
    {
        let vref = self.read_vref_cached();
        let raw = self.read(pin);
        raw_to_millivolts(raw, vref)
    }

    /// Measures the internal voltage reference (`VREFINT`) to compute `VREF+` / `VDDA` in millivolts.
    ///
    /// Updates the internal `VREF+` cache on success. Returns `0` without updating the cache if
    /// the raw `VREFINT` conversion unexpectedly yields `0`.
    pub fn read_vref(&mut self) -> u16 {
        self.adc.ccr().modify(|_, w| w.vrefen().enabled());
        crate::rcc::delay_us(T_START_VREFINT_US, self.sysclk);
        let val = self.read(&mut VRef);
        // Disable VREFINT before returning so Stop modes do not draw buffer quiescent current.
        self.adc.ccr().modify(|_, w| w.vrefen().disabled());

        #[allow(unsafe_code)]
        let vref_cal = unsafe { core::ptr::read_volatile(VREFINT_CAL_ADDR as *const u16) };

        let Some(vref) = calculate_vref_mv(vref_cal, val) else {
            return 0;
        };
        self.vref_cache = Some(vref);
        vref
    }

    /// Returns the cached `VREF+` voltage in millivolts, sampling [`Adc::read_vref`] if uncached.
    pub fn read_vref_cached(&mut self) -> u16 {
        if let Some(vref) = self.vref_cache {
            return vref;
        }

        self.read_vref()
    }
}

/// Computes `VREF+` in millivolts from factory `VREFINT_CAL` and measured `VREFINT_DATA`
/// (RM0444 §15.9). Returns `None` when `vref_data == 0`, and saturates at `u16::MAX`.
#[must_use]
fn calculate_vref_mv(vref_cal: u16, vref_data: u16) -> Option<u16> {
    if vref_data == 0 {
        return None;
    }
    let mv = (u32::from(vref_cal) * VREFINT_CAL_MV) / u32::from(vref_data);
    Some(u16::try_from(mv).unwrap_or(u16::MAX))
}

/// Converts a 12-bit right-aligned `ADC` sample to millivolts relative to `vref_mv`.
#[must_use]
fn raw_to_millivolts(raw: u16, vref_mv: u16) -> u16 {
    let mv = (u32::from(vref_mv) * u32::from(raw)) >> 12;
    u16::try_from(mv).unwrap_or(u16::MAX)
}

/// Internal `VREFINT` bandgap voltage reference channel (`ADC` channel 13).
#[derive(Debug)]
pub struct VRef;

mod sealed {
    pub trait AdcChannel {
        const CHANNEL: u8;
    }
}

/// Marker trait for analog inputs connected to an `ADC` channel (`Ch0..Ch18`).
pub trait AdcPin: sealed::AdcChannel {}

macro_rules! adc_pin {
    ($name:ident, $channel:literal) => {
        impl sealed::AdcChannel for $name<Analog> {
            const CHANNEL: u8 = $channel;
        }

        impl AdcPin for $name<Analog> {}
    };
}

// DS12232 Table 12 (STM32G071) & DS13560 Table 12 (STM32G0B1): 16 external analog inputs.
adc_pin!(PA0, 0);
adc_pin!(PA1, 1);
adc_pin!(PA2, 2);
adc_pin!(PA3, 3);
adc_pin!(PA4, 4);
adc_pin!(PA5, 5);
adc_pin!(PA6, 6);
adc_pin!(PA7, 7);
adc_pin!(PB0, 8);
adc_pin!(PB1, 9);
adc_pin!(PB2, 10);
adc_pin!(PB10, 11);
adc_pin!(PB11, 15);
adc_pin!(PB12, 16);
adc_pin!(PC4, 17);
adc_pin!(PC5, 18);

impl sealed::AdcChannel for VRef {
    const CHANNEL: u8 = 13;
}

impl AdcPin for VRef {}

#[cfg(test)]
mod test {
    use core::mem::MaybeUninit;

    use super::*;

    #[test]
    #[allow(unsafe_code)]
    fn test_adc_regulator_register_helpers() {
        const ADVREGEN: u32 = 1 << 28;
        const ADEN: u32 = 1 << 0;
        let regs = unsafe { MaybeUninit::<RegisterBlock>::zeroed().assume_init() };

        assert!(enable_regulator_reg(&regs));
        assert_eq!(regs.cr().read().bits(), ADVREGEN);
        // Second call sees ADVREGEN already enabled and skips startup delay.
        assert!(!enable_regulator_reg(&regs));

        disable_regulator_reg(&regs);
        assert_eq!(regs.cr().read().bits(), 0);

        // Verify ONE_TO_MODIFY_FIELDS_BITMAP masks ADEN when clearing ADVREGEN.
        regs.cr().write(|w| unsafe { w.bits(ADVREGEN | ADEN) });
        disable_regulator_reg(&regs);
        assert_eq!(regs.cr().read().bits(), 0);
    }

    #[test]
    fn test_calculate_vref_mv() {
        assert_eq!(calculate_vref_mv(1650, 0), None);
        assert_eq!(calculate_vref_mv(1650, 1650), Some(3_000));
        assert_eq!(calculate_vref_mv(1650, 1500), Some(3_300));
        // Abnormally small denominator saturates instead of wrapping u16.
        assert_eq!(calculate_vref_mv(1650, 1), Some(u16::MAX));
    }

    #[test]
    fn test_raw_to_millivolts() {
        assert_eq!(raw_to_millivolts(0, 3_300), 0);
        assert_eq!(raw_to_millivolts(2048, 3_300), 1_650);
        assert_eq!(raw_to_millivolts(4095, 3_300), 3_299);
        assert_eq!(raw_to_millivolts(4095, u16::MAX), 65_519);
    }

    #[test]
    fn test_assert_valid_adc_pclk_accepts_in_spec() {
        assert_valid_adc_pclk(HertzU32::from_raw(MIN_ADC_PCLK_HZ));
        assert_valid_adc_pclk(HertzU32::MHz(16));
        assert_valid_adc_pclk(HertzU32::MHz(64));
    }

    #[test]
    #[should_panic(expected = "ADC requires PCLK >= 280 kHz")]
    fn test_assert_valid_adc_pclk_rejects_below_min() {
        assert_valid_adc_pclk(HertzU32::from_raw(MIN_ADC_PCLK_HZ - 1));
    }

    #[test]
    #[should_panic(expected = "ADC requires PCLK >= 280 kHz")]
    fn test_assert_valid_adc_pclk_rejects_hsidiv64() {
        // HSI16 / 64 = 250 kHz gives f_ADC = 125 kHz < 140 kHz minimum.
        assert_valid_adc_pclk(HertzU32::kHz(250));
    }
}
