//! Basic (`TIM6`/`TIM7`), general-purpose (`TIM2`/`TIM3`, plus `TIM4` on `stm32g0b1`), advanced
//! (`TIM1`), and low-power (`LPTIM1`/`LPTIM2`) timer and PWM drivers.

mod lptim;
mod tim1;
mod timers;

pub use lptim::{
    Disabled, Enabled, LowPowerTimer, LptimCounter, LptimEvent, LptimExt, LptimPrescaler,
};
pub use tim1::{
    AdvancedPwmConfig, Alignment, ClockDivision, ComplementaryConfig, ComplementaryPin, DeadTime,
    IdleLevel, OffState, OutputConfig, OutputPolarity, Tim1Channel, Tim1Clock,
    Tim1ComplementaryPin, Tim1Control, Tim1Event, Tim1Pwm, Tim1PwmPin,
};
pub use timers::{
    BasicTimEvent, Channel1, Channel2, Channel3, Channel4, Counter, GpTimEvent, PwmChannel,
    PwmChannels, PwmPin, Timer, TimerExt, TimerPin,
};
