use crate::pac::rcc::{AHBENR, AHBRSTR, APBENR1, APBENR2, APBRSTR1, APBRSTR2, IOPENR, IOPRSTR};
use crate::pac::{
    ADC, DMA1, GPIOA, GPIOB, GPIOC, GPIOD, GPIOF, I2C1, I2C2, LPTIM1, LPTIM2, PWR, TIM1, TIM2,
    TIM3, TIM6, TIM7, USART1, USART2, USART3, USART4,
};

#[cfg(feature = "stm32g0b1")]
use crate::pac::{CRS, GPIOE, I2C3, TIM4, USART5, USART6, USB};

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

// AHB devices
#[cfg(feature = "stm32g071")]
reset_enable!(DMA1, AHB, dmaen, dmarst); // 0
#[cfg(feature = "stm32g0b1")]
reset_enable!(DMA1, AHB, dma1en, dma1rst); // 0

// APB1 devices
reset_enable!(TIM2, APB1, tim2en, tim2rst); // 0
reset_enable!(TIM3, APB1, tim3en, tim3rst); // 1
#[cfg(feature = "stm32g0b1")]
reset_enable!(TIM4, APB1, tim4en, tim4rst); // 2
reset_enable!(TIM6, APB1, tim6en, tim6rst); // 4
reset_enable!(TIM7, APB1, tim7en, tim7rst); // 5
#[cfg(feature = "stm32g0b1")]
reset_enable!(USART5, APB1, usart5en, usart5rst); // 8
#[cfg(feature = "stm32g0b1")]
reset_enable!(USART6, APB1, usart6en, usart6rst); // 9
#[cfg(feature = "stm32g0b1")]
reset_enable!(USB, APB1, usben, usbrst); // 13
#[cfg(feature = "stm32g0b1")]
reset_enable!(CRS, APB1, crsen, crsrst); // 16
reset_enable!(USART2, APB1, usart2en, usart2rst); // 17
reset_enable!(USART3, APB1, usart3en, usart3rst); // 18
reset_enable!(USART4, APB1, usart4en, usart4rst); // 19
reset_enable!(I2C1, APB1, i2c1en, i2c1rst); // 21
reset_enable!(I2C2, APB1, i2c2en, i2c2rst); // 22
#[cfg(feature = "stm32g0b1")]
reset_enable!(I2C3, APB1, i2c3en, i2c3rst); // 23
reset_enable!(PWR, APB1, pwren, pwrrst); // 28
reset_enable!(LPTIM2, APB1, lptim2en, lptim2rst); // 30
reset_enable!(LPTIM1, APB1, lptim1en, lptim1rst); // 31

// APB2 devices
reset_enable!(TIM1, APB2, tim1en, tim1rst); // 11
reset_enable!(USART1, APB2, usart1en, usart1rst); // 14
reset_enable!(ADC, APB2, adcen, adcrst); // 20

// GPIO devices
#[cfg(feature = "stm32g071")]
reset_enable!(GPIOA, GPIO, iopaen, ioparst); // 0
#[cfg(feature = "stm32g071")]
reset_enable!(GPIOB, GPIO, iopben, iopbrst); // 1
#[cfg(feature = "stm32g071")]
reset_enable!(GPIOC, GPIO, iopcen, iopcrst); // 2
#[cfg(feature = "stm32g071")]
reset_enable!(GPIOD, GPIO, iopden, iopdrst); // 3
#[cfg(feature = "stm32g071")]
reset_enable!(GPIOF, GPIO, iopfen, iopfrst); // 5

#[cfg(feature = "stm32g0b1")]
reset_enable!(GPIOA, GPIO, gpioaen, gpioarst); // 0
#[cfg(feature = "stm32g0b1")]
reset_enable!(GPIOB, GPIO, gpioben, gpiobrst); // 1
#[cfg(feature = "stm32g0b1")]
reset_enable!(GPIOC, GPIO, gpiocen, gpiocrst); // 2
#[cfg(feature = "stm32g0b1")]
reset_enable!(GPIOD, GPIO, gpioden, gpiodrst); // 3
#[cfg(feature = "stm32g0b1")]
reset_enable!(GPIOE, GPIO, gpioeen, gpioerst); // 4
#[cfg(feature = "stm32g0b1")]
reset_enable!(GPIOF, GPIO, gpiofen, gpiofrst); // 5
