//! Full-Speed `USB` device controller driver implementing `usb-device` (`stm32g0b1` only).

mod btable;
mod buffers;
mod device;
mod endpoint;

pub use device::Bus;
pub use device::UsbExt;
