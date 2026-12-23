use crate::pac::usb::chepr::{STATRXR, STATTXR, UTYPE};
use crate::pac::{CRS, USB};
use crate::rcc::{Rcc, ResetEnable};

use super::buffers::{Allocator, RxBuffer, TxBuffer};
use super::endpoint::Endpoint;

use critical_section::Mutex;
use fugit::HertzU32;
use usb_device::bus::{PollResult, UsbBus};
use usb_device::endpoint::{EndpointAddress, EndpointOut, EndpointType};
use usb_device::{Result, UsbDirection, UsbError};

/// Number of hardware bidirectional `USB_CHEPnR` endpoint registers (`0..8`).
pub const MAX_ENDPOINTS: usize = 8;

/// USB transceiver analog startup delay in microseconds (`t_STARTUP <= 1 µs`, DS13560 Table 68).
const T_STARTUP_US: u32 = 2;

/// `DP` pull-up disconnect duration in microseconds (`2 ms`, spanning two Full-Speed frames)
/// so USB hosts and hubs reliably detect `SE0` disconnect during [`UsbBus::force_reset`].
const FORCE_RESET_DISCONNECT_US: u32 = 2_000;

/// Extension trait that initializes the `USB` Full-Speed device controller and `CRS`.
pub trait UsbExt {
    /// Base address of the dedicated `USBSRAM` packet buffer memory.
    const MEMORY_BASE: *mut ();
    /// Total size of `USBSRAM` packet buffer memory in bytes.
    const MEMORY_SIZE: usize;

    /// Enables `HSI48`, selects it as the `USB` kernel clock, configures `CRS` automatic
    /// `1 kHz` USB `SOF` trimming, enables and resets `USB`, and returns the [`Bus`].
    fn constrain(self, crs: CRS, rcc: &mut Rcc) -> Bus<Self>
    where
        Self: Sized,
        Bus<Self>: UsbBus;
}

impl UsbExt for USB {
    const MEMORY_BASE: *mut () = 0x4000_9800 as *mut ();
    const MEMORY_SIZE: usize = 2048;

    fn constrain(self, crs: CRS, rcc: &mut Rcc) -> Bus<Self>
    where
        Self: Sized,
        Bus<Self>: UsbBus,
    {
        rcc.enable_hsi48();
        rcc.select_usb_hsi48();

        // CRS_CFGR resets to 0x2022_BB7F (48 MHz target synced to 1 kHz USB SOF, RM0444 §6.7.2);
        // enabling AUTOTRIMEN and CEN trims HSI48 within ±0.25% automatically in hardware.
        CRS::enable(rcc);
        CRS::reset(rcc);
        crs.cr()
            .modify(|_, w| w.autotrimen().enabled().cen().enabled());

        USB::enable(rcc);
        USB::reset(rcc);

        Bus(Mutex::new(BusData::new(
            self,
            Self::MEMORY_SIZE,
            rcc.sysclk(),
        )))
    }
}

/// Constrained `USB` Full-Speed device bus.
///
/// Operates in single-buffered mode and rejects `EndpointType::Isochronous` with
/// `UsbError::Unsupported` (RM0444 §37.5.5).
#[derive(Debug)]
pub struct Bus<USB>(Mutex<BusData<USB>>);

impl Bus<USB> {
    /// Unmasks `CTR`, `WKUP`, `SUSP`, and `RST_DCON` interrupt sources in `USB_CNTR`.
    pub fn enable_interrupts(&self) {
        critical_section::with(|cs| {
            self.0.borrow(cs).usb.cntr().modify(|_, w| {
                w.ctrm()
                    .set_bit()
                    .wkupm()
                    .set_bit()
                    .suspm()
                    .set_bit()
                    .rst_dconm()
                    .set_bit()
            });
        });
    }

    /// Masks `CTR`, `WKUP`, `SUSP`, and `RST_DCON` interrupt sources in `USB_CNTR`.
    pub fn disable_interrupts(&self) {
        critical_section::with(|cs| {
            self.0.borrow(cs).usb.cntr().modify(|_, w| {
                w.ctrm()
                    .clear_bit()
                    .wkupm()
                    .clear_bit()
                    .suspm()
                    .clear_bit()
                    .rst_dconm()
                    .clear_bit()
            });
        });
    }

    /// Powers up the analog USB transceiver, waits `t_STARTUP` without masking interrupts,
    /// releases `USBRST`, clears spurious flags, and connects the `DP` pull-up resistor.
    pub fn power_up(&self) {
        let sysclk = critical_section::with(|cs| {
            let bus = self.0.borrow(cs);
            bus.usb.cntr().modify(|_, w| w.pdwn().disabled());
            bus.sysclk
        });

        // Wait t_STARTUP outside the critical section (RM0444 §37.5.2).
        crate::rcc::delay_us(T_STARTUP_US, sysclk);

        critical_section::with(|cs| {
            let usb = &self.0.borrow(cs).usb;
            usb.cntr().modify(|_, w| w.usbrst().no_effect());
            usb.istr().reset();
            usb.bcdr().modify(|_, w| w.dppu_dpd().enabled());
        });
    }

    /// Disconnects the `DP` pull-up resistor and powers down the USB transceiver.
    pub fn power_down(&self) {
        critical_section::with(|cs| {
            let usb = &self.0.borrow(cs).usb;
            usb.bcdr().modify(|_, w| w.dppu_dpd().disabled());
            usb.cntr().modify(|_, w| w.pdwn().enabled());
        });
    }

    /// Pauses or unpauses an `OUT` endpoint.
    ///
    /// While paused, the endpoint remains in `NAK` after `read()` instead of re-arming `VALID`.
    pub fn set_paused(&self, ep: &EndpointOut<'_, Self>, paused: bool) {
        critical_section::with(|cs| self.0.borrow(cs).set_paused(ep.address(), paused))
    }
}

impl UsbBus for Bus<USB> {
    #[allow(unsafe_code)]
    fn alloc_ep(
        &mut self,
        ep_dir: UsbDirection,
        ep_addr: Option<EndpointAddress>,
        ep_type: EndpointType,
        max_packet_size: u16,
        interval: u8,
    ) -> Result<EndpointAddress> {
        // SAFETY: `USB::MEMORY_BASE` points to the dedicated 2048-byte 4-byte-aligned `USBSRAM`
        // peripheral region owned exclusively by this `Bus<USB>` singleton.
        unsafe {
            self.0.get_mut().alloc_ep_in_memory(
                ep_dir,
                ep_addr,
                ep_type,
                max_packet_size,
                interval,
                USB::MEMORY_BASE,
            )
        }
    }

    fn enable(&mut self) {
        self.power_up();
    }

    fn reset(&self) {
        critical_section::with(|cs| self.0.borrow(cs).reset());
    }

    fn set_device_address(&self, addr: u8) {
        critical_section::with(|cs| self.0.borrow(cs).set_device_address(addr));
    }

    fn write(&self, ep_addr: EndpointAddress, buf: &[u8]) -> Result<usize> {
        critical_section::with(|cs| self.0.borrow(cs).write(ep_addr, buf))
    }

    fn read(&self, ep_addr: EndpointAddress, buf: &mut [u8]) -> Result<usize> {
        critical_section::with(|cs| self.0.borrow(cs).read(ep_addr, buf))
    }

    fn set_stalled(&self, ep_addr: EndpointAddress, stalled: bool) {
        critical_section::with(|cs| self.0.borrow(cs).set_stalled(ep_addr, stalled));
    }

    fn is_stalled(&self, ep_addr: EndpointAddress) -> bool {
        critical_section::with(|cs| self.0.borrow(cs).is_stalled(ep_addr))
    }

    fn suspend(&self) {
        critical_section::with(|cs| self.0.borrow(cs).suspend());
    }

    fn resume(&self) {
        critical_section::with(|cs| self.0.borrow(cs).resume());
    }

    fn poll(&self) -> PollResult {
        critical_section::with(|cs| self.0.borrow(cs).poll())
    }

    fn force_reset(&self) -> Result<()> {
        let sysclk = critical_section::with(|cs| {
            let bus = self.0.borrow(cs);
            bus.usb.bcdr().modify(|_, w| w.dppu_dpd().disabled());
            bus.sysclk
        });

        // Hold DP pull-up disconnected outside the critical section so the host detects SE0.
        crate::rcc::delay_us(FORCE_RESET_DISCONNECT_US, sysclk);

        critical_section::with(|cs| {
            self.0
                .borrow(cs)
                .usb
                .bcdr()
                .modify(|_, w| w.dppu_dpd().enabled());
        });
        Ok(())
    }
}

#[derive(Debug)]
struct BusData<USB> {
    usb: USB,
    endpoints: [Endpoint<USB>; MAX_ENDPOINTS],
    allocator: Allocator<USB>,
    sysclk: HertzU32,
}

impl<USB> BusData<USB> {
    fn new(usb: USB, memory_size: usize, sysclk: HertzU32) -> Self {
        Self {
            usb,
            endpoints: Default::default(),
            allocator: Allocator::new(memory_size),
            sysclk,
        }
    }

    /// Selects a non-control `CHEPnR` slot (`1..MAX_ENDPOINTS`), preferring an existing slot
    /// of the same `EndpointType` whose requested `ep_dir` half is still unused so bidirectional
    /// traffic shares `CHEPnR` registers before consuming empty slots.
    fn find_free_endpoint(&self, ep_dir: UsbDirection, ep_type: EndpointType) -> Result<usize> {
        let mut first_empty = None;

        for (index, ep) in self.endpoints.iter().enumerate().skip(1) {
            match ep.ep_type {
                Some(existing_type) if existing_type == ep_type => {
                    let dir_free = match ep_dir {
                        UsbDirection::Out => ep.out_buffer.is_none(),
                        UsbDirection::In => ep.in_buffer.is_none(),
                    };
                    if dir_free {
                        return Ok(index);
                    }
                }
                None if first_empty.is_none() => {
                    first_empty = Some(index);
                }
                _ => {}
            }
        }

        first_empty.ok_or(UsbError::EndpointOverflow)
    }

    /// Allocates an endpoint direction and its `USBSRAM` buffer inside `packet_memory`.
    ///
    /// # Safety
    ///
    /// `packet_memory` must point to a 4-byte-aligned writable buffer of at least
    /// `allocator.total_bytes` bytes that outlives all buffers stored in `self.endpoints`.
    #[allow(unsafe_code)]
    unsafe fn alloc_ep_in_memory(
        &mut self,
        ep_dir: UsbDirection,
        ep_addr: Option<EndpointAddress>,
        ep_type: EndpointType,
        max_packet_size: u16,
        _interval: u8,
        packet_memory: *mut (),
    ) -> Result<EndpointAddress> {
        // STM32 USB hardware forces double-buffering across both TXRXBD and RXTXBD descriptor
        // entries for isochronous endpoints (RM0444 §37.5.5), which single-buffer mode does not implement.
        if matches!(ep_type, EndpointType::Isochronous { .. }) {
            return Err(UsbError::Unsupported);
        }

        let index = if let Some(addr) = ep_addr {
            if addr.direction() != ep_dir {
                return Err(UsbError::InvalidEndpoint);
            }
            let index = addr.index();
            if index == 0 && ep_type != EndpointType::Control {
                return Err(UsbError::InvalidEndpoint);
            }

            let ep = self.endpoints.get(index).ok_or(UsbError::InvalidEndpoint)?;
            if ep.ep_type.is_some_and(|t| t != ep_type) {
                return Err(UsbError::InvalidEndpoint);
            }

            let buffer_allocated = match ep_dir {
                UsbDirection::Out => ep.out_buffer.is_some(),
                UsbDirection::In => ep.in_buffer.is_some(),
            };
            if buffer_allocated {
                return Err(UsbError::InvalidEndpoint);
            }

            index
        } else {
            self.find_free_endpoint(ep_dir, ep_type)?
        };

        if ep_dir == UsbDirection::Out {
            self.endpoints[index].out_buffer = Some(unsafe {
                RxBuffer::new(
                    &mut self.allocator,
                    index,
                    usize::from(max_packet_size),
                    packet_memory,
                )?
            });
        } else {
            self.endpoints[index].in_buffer = Some(unsafe {
                TxBuffer::new(
                    &mut self.allocator,
                    index,
                    usize::from(max_packet_size),
                    packet_memory,
                )?
            });
        }

        self.endpoints[index].ep_type = Some(ep_type);

        Ok(EndpointAddress::from_parts(index, ep_dir))
    }
}

impl BusData<USB> {
    #[allow(unsafe_code)]
    fn set_statrx(&self, index: usize, state: STATRXR) {
        self.usb
            .chepr(index)
            .modify(|r, w| unsafe { w.statrx().bits(r.statrx().bits() ^ (state as u8)) });
    }

    fn set_paused(&self, ep_addr: EndpointAddress, out_nack: bool) {
        if !ep_addr.is_out() {
            return;
        }

        let index = ep_addr.index();
        let Some(ep) = self.endpoints.get(index) else {
            return;
        };
        if ep.out_buffer.is_none() || ep.out_nack.get() == out_nack {
            return;
        }

        ep.out_nack.set(out_nack);

        // Unpausing re-arms RX immediately only when no unread packet (`VTRX = 1`) is waiting.
        let chepr = self.usb.chepr(index).read();
        if !out_nack && chepr.statrx().is_nak() && chepr.vtrx().bit_is_clear() {
            self.set_statrx(index, STATRXR::Valid);
        }
    }

    fn reload_endpoints(&self) {
        for (index, ep) in self.endpoints.iter().enumerate() {
            match ep.ep_type {
                Some(ep_type) => {
                    let utype = match ep_type {
                        EndpointType::Bulk => UTYPE::Bulk,
                        EndpointType::Interrupt => UTYPE::Interrupt,
                        EndpointType::Isochronous { .. } => UTYPE::Iso,
                        EndpointType::Control => UTYPE::Control,
                    };

                    let rxtarget = if ep.out_buffer.is_some() {
                        if ep.out_nack.get() {
                            STATRXR::Nak
                        } else {
                            STATRXR::Valid
                        }
                    } else {
                        STATRXR::Disabled
                    };

                    let txtarget = if ep.in_buffer.is_some() {
                        STATTXR::Nak
                    } else {
                        STATTXR::Disabled
                    };

                    // Use `.modify()` so toggle fields (`DTOG*`, `STAT*`) are explicitly driven
                    // to `DATA0` and their target states in a single write.
                    #[allow(unsafe_code)]
                    self.usb.chepr(index).modify(|r, w| {
                        w.ea()
                            .set(index as u8)
                            .utype()
                            .variant(utype)
                            .epkind()
                            .clear_bit()
                            .vtrx()
                            .clear()
                            .vttx()
                            .clear();
                        if r.dtogrx().is_expect1() {
                            w.dtogrx().toggle();
                        }
                        if r.dtogtx().is_send1() {
                            w.dtogtx().toggle();
                        }
                        unsafe {
                            w.statrx()
                                .bits(r.statrx().bits() ^ (rxtarget as u8))
                                .stattx()
                                .bits(r.stattx().bits() ^ (txtarget as u8))
                        }
                    });
                }
                None => {
                    // `.reset()` writes 0, which is a no-op on toggle bits (`STAT*`, `DTOG*`);
                    // explicitly toggle unallocated slots back to `Disabled` and `DATA0`.
                    #[allow(unsafe_code)]
                    self.usb.chepr(index).modify(|r, w| {
                        w.ea()
                            .set(0)
                            .epkind()
                            .clear_bit()
                            .vtrx()
                            .clear()
                            .vttx()
                            .clear();
                        if r.dtogrx().is_expect1() {
                            w.dtogrx().toggle();
                        }
                        if r.dtogtx().is_send1() {
                            w.dtogtx().toggle();
                        }
                        unsafe {
                            w.statrx()
                                .bits(r.statrx().bits() ^ (STATRXR::Disabled as u8))
                                .stattx()
                                .bits(r.stattx().bits() ^ (STATTXR::Disabled as u8))
                        }
                    });
                }
            }
        }
    }

    fn reset(&self) {
        self.usb.daddr().reset();
        self.usb.cntr().modify(|_, w| w.usbrst().reset());
        self.usb.cntr().modify(|_, w| w.usbrst().no_effect());

        self.reload_endpoints();

        self.usb.istr().reset();
        self.usb.daddr().write(|w| w.ef().enabled());
    }

    fn set_device_address(&self, addr: u8) {
        self.usb.daddr().modify(|_, w| w.add().set(addr));
    }

    fn write(&self, ep_addr: EndpointAddress, buf: &[u8]) -> Result<usize> {
        if !ep_addr.is_in() {
            return Err(UsbError::InvalidEndpoint);
        }

        let index = ep_addr.index();
        let ep = self.endpoints.get(index).ok_or(UsbError::InvalidEndpoint)?;
        let status = self.usb.chepr(index).read();

        match status.stattx().variant() {
            STATTXR::Disabled | STATTXR::Stall => return Err(UsbError::InvalidState),
            STATTXR::Valid => return Err(UsbError::WouldBlock),
            STATTXR::Nak => {}
        }

        ep.write(buf)?;

        #[allow(unsafe_code)]
        self.usb.chepr(index).modify(|r, w| unsafe {
            w.vttx()
                .clear()
                .stattx()
                .bits(r.stattx().bits() ^ (STATTXR::Valid as u8))
        });

        Ok(buf.len())
    }

    fn read(&self, ep_addr: EndpointAddress, buf: &mut [u8]) -> Result<usize> {
        if !ep_addr.is_out() {
            return Err(UsbError::InvalidEndpoint);
        }

        let index = ep_addr.index();
        let ep = self.endpoints.get(index).ok_or(UsbError::InvalidEndpoint)?;
        let status = self.usb.chepr(index).read();

        if status.statrx().is_disabled() {
            return Err(UsbError::InvalidState);
        }

        if status.vtrx().bit_is_clear() {
            return Err(UsbError::WouldBlock);
        }

        let result = ep.read(buf);
        let arm_rx = !ep.out_nack.get();

        #[allow(unsafe_code)]
        self.usb.chepr(index).modify(|r, w| {
            w.vtrx().clear();
            if arm_rx {
                unsafe {
                    w.statrx().bits(r.statrx().bits() ^ (STATRXR::Valid as u8));
                }
            }
            w
        });

        result
    }

    fn set_stalled(&self, ep_addr: EndpointAddress, stalled: bool) {
        let index = ep_addr.index();
        let Some(ep) = self.endpoints.get(index) else {
            return;
        };
        let is_control = ep.ep_type == Some(EndpointType::Control);

        match ep_addr.direction() {
            UsbDirection::Out => {
                if ep.out_buffer.is_none() {
                    return;
                }

                #[allow(unsafe_code)]
                self.usb.chepr(index).modify(|r, w| {
                    if stalled {
                        if !r.statrx().is_stall() {
                            unsafe {
                                w.statrx().bits(r.statrx().bits() ^ (STATRXR::Stall as u8));
                            }
                        }
                    } else {
                        // USB 2.0 §9.4.5: ClearFeature(ENDPOINT_HALT) resets Bulk/Interrupt data
                        // toggles to DATA0 even if not stalled; Control pipes preserve hardware
                        // SETUP toggle management (RM0444 §37.5.2).
                        if !is_control && r.dtogrx().is_expect1() {
                            w.dtogrx().toggle();
                        }
                        if r.statrx().is_stall() {
                            let target = if ep.out_nack.get() || r.vtrx().bit_is_set() {
                                STATRXR::Nak
                            } else {
                                STATRXR::Valid
                            };
                            unsafe {
                                w.statrx().bits(r.statrx().bits() ^ (target as u8));
                            }
                        }
                    }
                    w
                });
            }
            UsbDirection::In => {
                if ep.in_buffer.is_none() {
                    return;
                }

                #[allow(unsafe_code)]
                self.usb.chepr(index).modify(|r, w| {
                    if stalled {
                        if !r.stattx().is_stall() {
                            unsafe {
                                w.stattx().bits(r.stattx().bits() ^ (STATTXR::Stall as u8));
                            }
                        }
                    } else {
                        if !is_control && r.dtogtx().is_send1() {
                            w.dtogtx().toggle();
                        }
                        // Transition unstalled IN endpoints to NAK rather than VALID so stale
                        // buffer contents are never transmitted before the next `write()`.
                        if r.stattx().is_stall() {
                            unsafe {
                                w.stattx().bits(r.stattx().bits() ^ (STATTXR::Nak as u8));
                            }
                        }
                    }
                    w
                });
            }
        }
    }

    fn is_stalled(&self, ep_addr: EndpointAddress) -> bool {
        let index = ep_addr.index();
        let Some(ep) = self.endpoints.get(index) else {
            return false;
        };

        match ep_addr.direction() {
            UsbDirection::Out => {
                ep.out_buffer.is_some() && self.usb.chepr(index).read().statrx().is_stall()
            }
            UsbDirection::In => {
                ep.in_buffer.is_some() && self.usb.chepr(index).read().stattx().is_stall()
            }
        }
    }

    fn suspend(&self) {
        self.usb.cntr().modify(|_, w| w.suspen().suspend());
        while self.usb.cntr().read().susprdy().is_normal() {}
    }

    fn resume(&self) {
        // Hardware clears SUSPEN simultaneously with WKUP; clear explicitly for host-less resume.
        self.usb.cntr().modify(|_, w| w.suspen().no_effect());
    }

    fn poll(&self) -> PollResult {
        let istr = self.usb.istr().read();

        if istr.wkup().is_wakeup() {
            self.usb.istr().write(|w| w.wkup().clear().susp().clear());
            PollResult::Resume
        } else if istr.rst_dcon().is_reset() {
            self.usb.istr().write(|w| w.rst_dcon().clear());
            PollResult::Reset
        } else if istr.ctr().is_completed() {
            // Drain completed endpoint transfers before servicing SUSP so unread packets are
            // not stranded when the bus goes idle after a transfer.
            let mut ep_out = 0;
            let mut ep_in_complete = 0;
            let mut ep_setup = 0;

            for index in 0..MAX_ENDPOINTS {
                let chepr = self.usb.chepr(index).read();

                if chepr.vttx().bit_is_set() {
                    ep_in_complete |= 1 << index;
                    self.usb.chepr(index).modify(|_, w| w.vttx().clear());
                }

                if chepr.vtrx().bit_is_set() {
                    if chepr.setup().bit_is_set() {
                        ep_setup |= 1 << index;
                    } else {
                        ep_out |= 1 << index;
                    }
                }
            }

            PollResult::Data {
                ep_out,
                ep_in_complete,
                ep_setup,
            }
        } else if istr.susp().is_suspend() {
            self.usb.istr().write(|w| w.susp().clear());
            PollResult::Suspend
        } else {
            PollResult::None
        }
    }
}

#[cfg(test)]
#[allow(unsafe_code)]
mod test {
    use super::*;
    use usb_device::endpoint::IsochronousSynchronizationType;
    use usb_device::endpoint::IsochronousUsageType;

    #[repr(C, align(4))]
    struct AlignedMemory([u8; 2048]);

    #[test]
    fn test_endpoint_slot_pairing_and_validation() {
        let mut mem = AlignedMemory([0u8; 2048]);
        let pma = mem.0.as_mut_ptr().cast::<()>();
        let mut bus = BusData::new((), 2048, HertzU32::MHz(16));

        // EP0 must only accept Control endpoints.
        assert_eq!(
            unsafe {
                bus.alloc_ep_in_memory(
                    UsbDirection::Out,
                    Some(EndpointAddress::from_parts(0, UsbDirection::Out)),
                    EndpointType::Bulk,
                    64,
                    0,
                    pma,
                )
            },
            Err(UsbError::InvalidEndpoint)
        );

        // Allocate bidirectional Control EP0.
        let ep0_out = unsafe {
            bus.alloc_ep_in_memory(
                UsbDirection::Out,
                Some(EndpointAddress::from_parts(0, UsbDirection::Out)),
                EndpointType::Control,
                64,
                0,
                pma,
            )
            .unwrap()
        };
        let ep0_in = unsafe {
            bus.alloc_ep_in_memory(
                UsbDirection::In,
                Some(EndpointAddress::from_parts(0, UsbDirection::In)),
                EndpointType::Control,
                64,
                0,
                pma,
            )
            .unwrap()
        };
        assert_eq!(ep0_out.index(), 0);
        assert_eq!(ep0_in.index(), 0);

        // Out-of-range explicit endpoint index (>= MAX_ENDPOINTS) returns InvalidEndpoint.
        assert_eq!(
            unsafe {
                bus.alloc_ep_in_memory(
                    UsbDirection::In,
                    Some(EndpointAddress::from_parts(8, UsbDirection::In)),
                    EndpointType::Bulk,
                    64,
                    0,
                    pma,
                )
            },
            Err(UsbError::InvalidEndpoint)
        );

        // Isochronous endpoints are rejected cleanly rather than corrupting single-buffer BTABLE.
        assert_eq!(
            unsafe {
                bus.alloc_ep_in_memory(
                    UsbDirection::In,
                    None,
                    EndpointType::Isochronous {
                        synchronization: IsochronousSynchronizationType::Asynchronous,
                        usage: IsochronousUsageType::Data,
                    },
                    64,
                    1,
                    pma,
                )
            },
            Err(UsbError::Unsupported)
        );

        // Bulk OUT goes to slot 1; Interrupt OUT must NOT pair with Bulk on slot 1 -> slot 2;
        // subsequent Bulk IN pairs onto slot 1 and Interrupt IN pairs onto slot 2!
        let bulk_out = unsafe {
            bus.alloc_ep_in_memory(UsbDirection::Out, None, EndpointType::Bulk, 64, 0, pma)
                .unwrap()
        };
        let intr_out = unsafe {
            bus.alloc_ep_in_memory(
                UsbDirection::Out,
                None,
                EndpointType::Interrupt,
                64,
                10,
                pma,
            )
            .unwrap()
        };
        let bulk_in = unsafe {
            bus.alloc_ep_in_memory(UsbDirection::In, None, EndpointType::Bulk, 64, 0, pma)
                .unwrap()
        };
        let intr_in = unsafe {
            bus.alloc_ep_in_memory(UsbDirection::In, None, EndpointType::Interrupt, 64, 10, pma)
                .unwrap()
        };
        assert_eq!(bulk_out.index(), 1);
        assert_eq!(bulk_in.index(), 1);
        assert_eq!(intr_out.index(), 2);
        assert_eq!(intr_in.index(), 2);

        // Remaining 5 slots (3..=7) can host 5 more IN + 5 more OUT endpoints (14 non-control total).
        for expected_slot in 3..MAX_ENDPOINTS {
            let out_ep = unsafe {
                bus.alloc_ep_in_memory(UsbDirection::Out, None, EndpointType::Bulk, 64, 0, pma)
                    .unwrap()
            };
            let in_ep = unsafe {
                bus.alloc_ep_in_memory(UsbDirection::In, None, EndpointType::Bulk, 64, 0, pma)
                    .unwrap()
            };
            assert_eq!(out_ep.index(), expected_slot);
            assert_eq!(in_ep.index(), expected_slot);
        }

        // All 7 non-control slots are now full in both directions.
        assert_eq!(
            unsafe {
                bus.alloc_ep_in_memory(UsbDirection::In, None, EndpointType::Bulk, 64, 0, pma)
            },
            Err(UsbError::EndpointOverflow)
        );
    }
}
