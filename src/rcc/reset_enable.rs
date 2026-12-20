use crate::pac::rcc::{AHBENR, AHBRSTR, APBENR1, APBENR2, APBRSTR1, APBRSTR2, IOPENR, IOPRSTR};
use crate::pac::{
    ADC, CRC, DAC, DBG, DMA1, GPIOA, GPIOB, GPIOC, GPIOD, GPIOF, HDMI_CEC, I2C1, I2C2, LPTIM1,
    LPTIM2, PWR, SPI1, SPI2, SYSCFG, TIM1, TIM2, TIM3, TIM6, TIM7, TIM14, TIM15, TIM16, TIM17,
    UCPD1, UCPD2, USART1, USART2, USART3, USART4,
};

#[cfg(feature = "stm32g071")]
use crate::pac::LPUART;

#[cfg(feature = "stm32g0b1")]
use crate::pac::{
    CRS, DMA2, FDCAN1, FDCAN2, GPIOE, I2C3, LPUART1, LPUART2, SPI3, TIM4, USART5, USART6, USB,
};

use super::{Rcc, ResetEnable};

macro_rules! reset_enable_bus {
    ($bus:ident, $enable_register:ident, $enable_type:ty, $reset_register:ident, $reset_type:ty) => {
        #[allow(clippy::upper_case_acronyms)]
        #[derive(Debug)]
        struct $bus;

        impl $bus {
            pub fn enr(rcc: &mut Rcc) -> &$enable_type {
                rcc.rcc.$enable_register()
            }

            pub fn rstr(rcc: &mut Rcc) -> &$reset_type {
                rcc.rcc.$reset_register()
            }
        }
    };
}

reset_enable_bus!(AHB, ahbenr, AHBENR, ahbrstr, AHBRSTR);
reset_enable_bus!(APB1, apbenr1, APBENR1, apbrstr1, APBRSTR1);
reset_enable_bus!(APB2, apbenr2, APBENR2, apbrstr2, APBRSTR2);
reset_enable_bus!(GPIO, iopenr, IOPENR, ioprstr, IOPRSTR);

macro_rules! reset_enable {
    ($dev:ident, $bus:ident, $enable:ident, $reset:ident) => {
        impl ResetEnable for $dev {
            fn enable(rcc: &mut Rcc) {
                $bus::enr(rcc).modify(|_, w| w.$enable().set_bit());
                // RM0444 §5.2.17: enforce the 2-clock-cycle synchronization delay before
                // subsequent accesses to the peripheral's registers.
                let _ = $bus::enr(rcc).read();
                cortex_m::asm::dsb();
            }

            fn disable(rcc: &mut Rcc) {
                $bus::enr(rcc).modify(|_, w| w.$enable().clear_bit());
            }

            fn reset(rcc: &mut Rcc) {
                $bus::rstr(rcc).modify(|_, w| w.$reset().set_bit());
                $bus::rstr(rcc).modify(|_, w| w.$reset().clear_bit());
            }
        }
    };
}

// Intentionally omitted peripherals without a safe standalone enable/reset pair:
// - FLASH: FLASHRST may only be set when Flash memory is in power-down mode (RM0444 §5.4.10).
// - RTC, WWDG: no APBRSTR1 reset bits.
// - COMP, VREFBUF: share SYSCFGEN/SYSCFGRST with SYSCFG (RM0444 §5.4.12).
// - DMAMUX: shares clock/reset with DMA1/DMA2 (RM0444 §5.4.10).
// - RCC, EXTI, IWDG, TAMP: no bus enable/reset pair.

// AHB devices (note: DMA1RST and DMA2RST also reset the shared DMAMUX block, RM0444 §5.4.10)
reset_enable!(DMA1, AHB, dma1en, dma1rst); // 0
#[cfg(feature = "stm32g0b1")]
reset_enable!(DMA2, AHB, dma2en, dma2rst); // 1
reset_enable!(CRC, AHB, crcen, crcrst); // 12

// APB1 devices
reset_enable!(TIM2, APB1, tim2en, tim2rst); // 0
reset_enable!(TIM3, APB1, tim3en, tim3rst); // 1
#[cfg(feature = "stm32g0b1")]
reset_enable!(TIM4, APB1, tim4en, tim4rst); // 2
reset_enable!(TIM6, APB1, tim6en, tim6rst); // 4
reset_enable!(TIM7, APB1, tim7en, tim7rst); // 5
#[cfg(feature = "stm32g0b1")]
reset_enable!(LPUART2, APB1, lpuart2en, lpuart2rst); // 7
#[cfg(feature = "stm32g0b1")]
reset_enable!(USART5, APB1, usart5en, usart5rst); // 8
#[cfg(feature = "stm32g0b1")]
reset_enable!(USART6, APB1, usart6en, usart6rst); // 9
#[cfg(feature = "stm32g0b1")]
reset_enable!(FDCAN1, APB1, fdcanen, fdcanrst); // 12 (shared with FDCAN2)
#[cfg(feature = "stm32g0b1")]
reset_enable!(FDCAN2, APB1, fdcanen, fdcanrst); // 12 (shared with FDCAN1)
#[cfg(feature = "stm32g0b1")]
reset_enable!(USB, APB1, usben, usbrst); // 13
reset_enable!(SPI2, APB1, spi2en, spi2rst); // 14
#[cfg(feature = "stm32g0b1")]
reset_enable!(SPI3, APB1, spi3en, spi3rst); // 15
#[cfg(feature = "stm32g0b1")]
reset_enable!(CRS, APB1, crsen, crsrst); // 16
reset_enable!(USART2, APB1, usart2en, usart2rst); // 17
reset_enable!(USART3, APB1, usart3en, usart3rst); // 18
reset_enable!(USART4, APB1, usart4en, usart4rst); // 19
#[cfg(feature = "stm32g071")]
reset_enable!(LPUART, APB1, lpuart1en, lpuart1rst); // 20
#[cfg(feature = "stm32g0b1")]
reset_enable!(LPUART1, APB1, lpuart1en, lpuart1rst); // 20
reset_enable!(I2C1, APB1, i2c1en, i2c1rst); // 21
reset_enable!(I2C2, APB1, i2c2en, i2c2rst); // 22
#[cfg(feature = "stm32g0b1")]
reset_enable!(I2C3, APB1, i2c3en, i2c3rst); // 23
reset_enable!(HDMI_CEC, APB1, cecen, cecrst); // 24
reset_enable!(UCPD1, APB1, ucpd1en, ucpd1rst); // 25
reset_enable!(UCPD2, APB1, ucpd2en, ucpd2rst); // 26
reset_enable!(DBG, APB1, dbgen, dbgrst); // 27
reset_enable!(PWR, APB1, pwren, pwrrst); // 28
reset_enable!(DAC, APB1, dac1en, dac1rst); // 29
reset_enable!(LPTIM2, APB1, lptim2en, lptim2rst); // 30
reset_enable!(LPTIM1, APB1, lptim1en, lptim1rst); // 31

// APB2 devices
reset_enable!(SYSCFG, APB2, syscfgen, syscfgrst); // 0 (shared with COMP and VREFBUF, RM0444 §5.4.12)
reset_enable!(TIM1, APB2, tim1en, tim1rst); // 11
reset_enable!(SPI1, APB2, spi1en, spi1rst); // 12
reset_enable!(USART1, APB2, usart1en, usart1rst); // 14
reset_enable!(TIM14, APB2, tim14en, tim14rst); // 15
reset_enable!(TIM15, APB2, tim15en, tim15rst); // 16
reset_enable!(TIM16, APB2, tim16en, tim16rst); // 17
reset_enable!(TIM17, APB2, tim17en, tim17rst); // 18
reset_enable!(ADC, APB2, adcen, adcrst); // 20

// GPIO devices
reset_enable!(GPIOA, GPIO, gpioaen, gpioarst); // 0
reset_enable!(GPIOB, GPIO, gpioben, gpiobrst); // 1
reset_enable!(GPIOC, GPIO, gpiocen, gpiocrst); // 2
reset_enable!(GPIOD, GPIO, gpioden, gpiodrst); // 3
#[cfg(feature = "stm32g0b1")]
reset_enable!(GPIOE, GPIO, gpioeen, gpioerst); // 4
reset_enable!(GPIOF, GPIO, gpiofen, gpiofrst); // 5
