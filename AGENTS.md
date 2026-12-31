# AGENTS.md

Bootstrap guide for agent sessions working on `stm32g0-hal`.

## Project Overview

`stm32g0-hal` is a `#![no_std]`, `#![deny(unsafe_code)]` Rust HAL (edition 2024) for STM32G0 microcontrollers (`Cortex-M0+`, `thumbv6m-none-eabi`). It builds on the `stm32g0` PAC from `stm32-rs-nightlies` (re-exported as `crate::pac`) and `embedded-hal` v1.

Every `cargo` command requires **exactly one** mutually exclusive MCU feature (`src/lib.rs` rejects missing or combined features):

- `stm32g071` — targets STM32G071 devices.
- `stm32g0b1` — targets STM32G0B1 devices and enables `usb`, `TIM4`, `DMA2`, `GPIOE`, `LPUART1`/`LPUART2`, `FDCAN1`/`FDCAN2`, `bitfield`, and `usb-device`.

## Verification & CI Commands

Match `.github/workflows/cargo-build.yaml` and run the full matrix for both features before finishing code changes:

```sh
cargo fmt --all --check

cargo test --features stm32g071
cargo test --features stm32g0b1

cargo clippy --features stm32g071 --no-deps -- -D warnings
cargo clippy --features stm32g071 --release --no-deps -- -D warnings
cargo clippy --features stm32g0b1 --no-deps -- -D warnings
cargo clippy --features stm32g0b1 --release --no-deps -- -D warnings

cargo build --features stm32g071 --target thumbv6m-none-eabi
cargo build --features stm32g071 --release --target thumbv6m-none-eabi
cargo build --features stm32g0b1 --target thumbv6m-none-eabi
cargo build --features stm32g0b1 --release --target thumbv6m-none-eabi
```

Host `cargo test` runs unit tests and doctests on the host architecture using `critical-section/std`.

When changing docs or public APIs, also verify zero rustdoc warnings on both features (not yet run in CI):

```sh
RUSTDOCFLAGS="-D rustdoc::all" cargo doc --no-deps --features stm32g071
RUSTDOCFLAGS="-D rustdoc::all" cargo doc --no-deps --features stm32g0b1
```

## Module Map (`src/`)

| Module | Files | Responsibility |
| --- | --- | --- |
| `rcc` | `src/rcc.rs`, `src/rcc/{config,i2s,lptim,reset_enable,tim1,usart}.rs` | Clock tree (`RccExt`, `Config`, `PllConfig`), `ResetEnable` clock gating and reset, kernel clock selectors (`i2s`, `lptim`, `tim1`, `usart`), busy-wait `delay_us` |
| `pwr` | `src/pwr.rs` | `PwrExt`, `Pwr`, `PwrClock`, `StopMode::{Stop0, Stop1}`, `VOS` Range 1 promotion, Flash power-down in Stop mode |
| `gpio` | `src/gpio.rs` | `GpioExt`, typestate pins (`Input`, `Output`, `Analog`, `Alternate<AF>`), `AltFunction`, `SignalEdge` |
| `exti` | `src/exti.rs` | `ExtiExt`, `Event` trigger setup and pending flag handling |
| `dma` | `src/dma.rs`, `src/dma/{buffer,channel,transfer}.rs` | `DmaExt`, `DmaMuxExt`, typed channels, one-shot and circular double-buffered transfers (`TxTransfer`, `RxTransfer`, `CircularTransfer`) |
| `adc` | `src/adc.rs` | `AdcExt`, `Adc`, `AdcPin`, `VRef` (`VREFINT` calibration and caching), automatic `ADVREGEN` power-down |
| `spi` | `src/spi.rs` | `SpiExt`, `Spi` (blocking 8/16-bit and DMA TX/RX/full-duplex) |
| `i2s` | `src/i2s.rs` | `I2sTx`, `I2sRx`, master/slave configs, blocking and DMA audio streaming |
| `i2c` | `src/i2c.rs` | `I2cExt`, `I2c`, multi-chunk reload transfers (`embedded-hal` v1 `I2c`) |
| `iwdg` | `src/iwdg.rs` | `IwdgExt`, `Iwdg` independent watchdog |
| `timer` | `src/timer.rs`, `src/timer/{timers,tim1,lptim}.rs` | `TIM6`/`TIM7` basic counters; `TIM2`/`TIM3`/`TIM4` counters and pre-split `PwmChannels`/`PwmPin`; `TIM1` counter, standard PWM, and `advanced_pwm` (`Tim1Pwm`, `Tim1Control`, dead-time, complementary outputs); `LPTIM1`/`LPTIM2` low-power timers |
| `usart` | `src/usart.rs` | `UsartExt`, `FullUsartExt`, split `Tx`/`Rx`, `NoTx`/`NoRx`, FIFOs, `embedded-io` traits, and `DMA` TX/RX targets |
| `usb` | `src/usb.rs`, `src/usb/{btable,buffers,device,endpoint}.rs` | `stm32g0b1` only: `UsbExt`, `Bus` implementing `usb-device` |

## Design Conventions & Invariants

- **Extension traits and ownership:** Constrain peripherals with `*Ext::constrain` (or `split` for `GPIO`, `DMA`, and `DMAMUX`), passing `&mut Rcc` when clock gating or reset is required (`ResetEnable`). Seal pin and instance traits with `mod sealed` to prevent unsound external implementations.
- **`#![deny(unsafe_code)]`:** Keep production code safe wherever the PAC allows it. Every `#[allow(unsafe_code)]` block must carry a `// SAFETY:` comment stating ownership and concurrency invariants. Split handles that share registers (`GPIO`, `TIMx` `CCER`/`CCMRx`, `EXTI`) must serialize read-modify-write updates inside `critical_section::with`.
- **Upstream PAC first:** Do not work around missing or broken PAC enums or bitfields with raw `unsafe { w.bits(...) }` writes in production code. Check generated register definitions for **both** `stm32g071` and `stm32g0b1` in the `stm32g0` revision pinned in `Cargo.lock`, and fix defects upstream in `stm32-rs`.
- **Hardware reference verification:** Verify bitfields, reset values, write-clear semantics (`rc_w0`/`rc_w1`, `ONE_TO_MODIFY_FIELDS_BITMAP`), synchronization delays (`APBENR` 2-cycle readback + `dsb()`, `TIM1` `MOE` sync delay, `PWR_CR1` readback + `dsb()`), and alternate functions against **RM0444** (STM32G0x1 Reference Manual), **DS12232** (STM32G071), and **DS13560** (STM32G0B1).
- **Host unit testing pattern:** Extract pure math and register-level helpers (`fn foo_reg(regs: &RegisterBlock, ...)`) and test them under `#[cfg(test)]` with `MaybeUninit::<RegisterBlock>::zeroed().assume_init()`. Keep `cortex_m::asm::dsb()`, `nop()`, and delay calls in outer driver methods, never inside helpers called by host tests (`cortex-m` asm stubs panic on non-ARM targets).
- **Low-power (`Stop 1`) contracts:**
  - `Pwr::set_stop_mode` selects `Stop0` or `Stop1` (excluding `Standby`/`Shutdown`). Exiting Stop forces `SYSCLK` to `HSISYS` and disables the `PLL` (RM0444 Table 26).
  - `Adc` clears `ADVREGEN` in `power_off()` and enables it lazily (`+20 µs`) in `calibrate()` and `power_on()`. `CALFACT` persists while `ADVREGEN = 0` and across `Stop 0`/`Stop 1` (RM0444 §15.3.3).
  - Standard `PwmPin<TIM, CH, PIN>` (`TIM1`..`TIM4`) bypasses preload for `0` and `max_duty` using `CCRx` -> `OCxPE=0` -> `CCRx` -> `OCxPE=1` -> readback + `dsb()` so full-off/full-on latch before `WFI` without stale-preload glitches (RM0444 §21.4.16 / §22.4.16). `Tim1PwmPin` and `Tim1ComplementaryPin` (`advanced_pwm`) remain strictly preloaded.
- **Cross-feature pitfalls:** Watch for differences between `stm32g071` and `stm32g0b1` (available peripherals, `GPIOE`, alternate-function numbers, `LPUART1` on both chips vs `LPUART2` on `stm32g0b1`, `USART3` basic on `stm32g071` via `usart3::RegisterBlock` vs full-feature on `stm32g0b1` via `usart1::RegisterBlock`) and register widths inside shared macros (`TIM2` uses 32-bit `CNT`/`CCR`, whereas `TIM3` and `TIM4` use 16-bit registers).
- **Documentation:** Keep crate/module (`//!`) docs and non-trivial public API docs (`# Panics`, `# Safety`, preconditions, hardware quirks) up to date, and omit boilerplate docstrings on trivial getters, builder setters, and self-explanatory variants or fields. Do not write intra-doc links to `stm32g0b1`-only items in unconditional docs, and use `#[doc = concat!(...)]` instead of raw `$var` inside `macro_rules!` doc comments.
