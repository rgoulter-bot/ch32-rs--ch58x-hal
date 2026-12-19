// Register wrappers for the USB device peripheral in this example.
// This module groups the endpoint, direction, and token types with pure helpers
// for control and status bits, plus typed wrappers around the device registers.

#[cfg(not(test))]
use ch58x_hal as hal;

#[cfg(not(test))]
use hal::peripherals;

// The receive handshake uses bits 2 and 3.
pub const UEP_R_RES_ACK: u8 = 0x00;
#[cfg(test)]
const UEP_R_RES_NAK: u8 = 0x08;
pub const UEP_R_RES_STALL: u8 = 0x0C;

// The expected data toggle for received packets selects DATA0 when clear
// and DATA1 when set.
pub const RB_UEP_R_TOG: u8 = 0x80;

// The prepared data toggle for transmitted packets selects DATA0 when clear
// and DATA1 when set.
pub const RB_UEP_T_TOG: u8 = 0x40;

// The transmit handshake response bits occupy the low two control bits,
// with a mask covering both bits.
pub const MASK_UEP_T_RES: u8 = 0x03;

// The receive handshake response mask covers both receive-response bits.
pub const MASK_UEP_R_RES: u8 = 0x0C;

// The transmit handshake uses the low two bits.
pub const UEP_T_RES_ACK: u8 = 0x00;
pub const UEP_T_RES_NAK: u8 = 0x02;
pub const UEP_T_RES_STALL: u8 = 0x03;

// The USB pull-down is disabled through this device-control bit.
pub const RB_UD_PD_DIS: u8 = 0x80;

// The setup, toggle, and token status bits report the transfer state,
// with masks covering the token and endpoint fields.
pub const RB_UIS_SETUP_ACT: u8 = 0x80;
pub const RB_UIS_TOG_OK: u8 = 0x40;
pub const MASK_UIS_TOKEN: u8 = 0x30;

// The token PID codes for device mode select OUT, SOF, IN, or SETUP.
pub const UIS_TOKEN_OUT: u8 = 0x00;
pub const UIS_TOKEN_SOF: u8 = 0x10;
pub const UIS_TOKEN_IN: u8 = 0x20;

// The transfer endpoint number is carried in the low four status bits.
pub const MASK_UIS_ENDP: u8 = 0x0F;

// An endpoint number, covering endpoints zero through four.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Endpoint {
    Ep0,
    Ep1,
    Ep2,
    Ep3,
    Ep4,
}

// An endpoint direction, with OUT for host-to-device packets
// and IN for device-to-host packets.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum EpDir {
    Out,
    In,
}

// A token PID code, covering OUT, SOF, IN, and SETUP packets.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Token {
    Out,
    Sof,
    In,
    Setup,
}

// The token is decoded by masking the token bits of the interrupt status,
// and the matching token variant is returned.
pub fn token_from_int_st(int_st: u8) -> Token {
    match int_st & MASK_UIS_TOKEN {
        UIS_TOKEN_OUT => Token::Out,
        UIS_TOKEN_SOF => Token::Sof,
        UIS_TOKEN_IN => Token::In,
        _ => Token::Setup,
    }
}

// The endpoint is decoded by masking the endpoint number of the interrupt status,
// with none returned for numbers above four.
pub fn endpoint_from_int_st(int_st: u8) -> Option<Endpoint> {
    match int_st & MASK_UIS_ENDP {
        0 => Some(Endpoint::Ep0),
        1 => Some(Endpoint::Ep1),
        2 => Some(Endpoint::Ep2),
        3 => Some(Endpoint::Ep3),
        4 => Some(Endpoint::Ep4),
        _ => None,
    }
}

// True is reported for idle token status, which covers the idle mask value
// for both idle and setup codes.
pub fn is_idle_token(int_st: u8) -> bool {
    (int_st & MASK_UIS_TOKEN) == MASK_UIS_TOKEN
}

// True is reported when the setup-active bit shows that a setup packet arrived.
pub fn is_setup_active(int_st: u8) -> bool {
    (int_st & RB_UIS_SETUP_ACT) != 0
}

// True is reported when the toggle-OK bit shows that the packet arrived in sync.
pub fn is_toggle_ok(int_st: u8) -> bool {
    (int_st & RB_UIS_TOG_OK) != 0
}

// The transmit response bits are replaced while all other control bits are preserved,
// and the updated control value is returned.
pub fn set_tx_response(ctrl: u8, resp: u8) -> u8 {
    (ctrl & !MASK_UEP_T_RES) | (resp & MASK_UEP_T_RES)
}

// The transmit toggle is cleared and the response bits are replaced,
// while all other control bits are preserved.
pub fn clear_tx_tog_and_set(ctrl: u8, resp: u8) -> u8 {
    (ctrl & !(RB_UEP_T_TOG | MASK_UEP_T_RES)) | (resp & MASK_UEP_T_RES)
}

// The receive toggle is cleared and the response bits are replaced,
// while all other control bits are preserved.
pub fn clear_rx_tog_and_set(ctrl: u8, resp: u8) -> u8 {
    (ctrl & !(RB_UEP_R_TOG | MASK_UEP_R_RES)) | (resp & MASK_UEP_R_RES)
}

// True is reported for transmit halt status, which is the STALL pattern
// with the toggle bit clear.
pub fn is_tx_halted(ctrl: u8) -> bool {
    (ctrl & (RB_UEP_T_TOG | MASK_UEP_T_RES)) == UEP_T_RES_STALL
}

// True is reported for receive halt status, which is the STALL pattern
// with the toggle bit clear.
pub fn is_rx_halted(ctrl: u8) -> bool {
    (ctrl & (RB_UEP_R_TOG | MASK_UEP_R_RES)) == UEP_R_RES_STALL
}

// A CLEAR_FEATURE endpoint address is decoded by matching the low byte of wIndex,
// with none returned for unsupported addresses.
pub fn decode_clear_feature(w_index: u16) -> Option<(Endpoint, EpDir)> {
    match (w_index & 0xFF) as u8 {
        0x83 => Some((Endpoint::Ep3, EpDir::In)),
        0x03 => Some((Endpoint::Ep3, EpDir::Out)),
        0x82 => Some((Endpoint::Ep2, EpDir::In)),
        0x02 => Some((Endpoint::Ep2, EpDir::Out)),
        0x81 => Some((Endpoint::Ep1, EpDir::In)),
        0x01 => Some((Endpoint::Ep1, EpDir::Out)),
        _ => None,
    }
}

// A strict endpoint address must match in full, so values above one byte
// return none while the rest reuse the low-byte table.
pub fn decode_strict_endpoint(w_index: u16) -> Option<(Endpoint, EpDir)> {
    if w_index > 0xFF {
        return None;
    }
    decode_clear_feature(w_index)
}

// An interrupt event, covering transfer, reset, and suspend,
// with any other flag combination carried in the last variant.
#[cfg(not(test))]
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum IntEvent {
    Transfer,
    Reset,
    Suspend,
    Other(u8),
}

// The USB device registers are initialised with the given endpoint DMA addresses,
// programming the modes, endpoints, control values, and interrupts in hardware order.
#[cfg(not(test))]
pub fn device_init(ep0_dma: u16, ep1_dma: u16, ep2_dma: u16, ep3_dma: u16) {
    let usb = unsafe { peripherals::USB::steal() };
    unsafe { usb.ctrl().write_with_zero(|w| w.bits(0x00)); }
    unsafe {
        usb.uep4_1_mod().write_with_zero(|w| {
            w.uep4_rx_en().set_bit();
            w.uep4_tx_en().set_bit();
            w.uep1_rx_en().set_bit();
            w.uep1_tx_en().set_bit()
        });
    }
    unsafe {
        usb.uep2_3_mod__uh_ep_mod().write_with_zero(|w| {
            w.uep2_rx_en__uh_ep_rx_en().set_bit();
            w.uep2_tx_en().set_bit();
            w.uep3_rx_en().set_bit();
            w.uep3_tx_en__uh_ep_tx_en().set_bit()
        });
    }
    unsafe { usb.uep0_dma().write_with_zero(|w| w.uep0_dma().bits(ep0_dma)); }
    unsafe { usb.uep1_dma().write_with_zero(|w| w.uep1_dma().bits(ep1_dma)); }
    unsafe {
        usb.uep2_dma__uh_rx_dma()
            .write_with_zero(|w| w.uep2_dma().bits(ep2_dma));
    }
    unsafe {
        usb.uep3_dma__uh_tx_dma()
            .write_with_zero(|w| w.uep3_dma().bits(ep3_dma));
    }
    unsafe {
        usb.uep0_ctrl().write_with_zero(|w| {
            w.bits(UEP_R_RES_ACK | UEP_T_RES_NAK)
        });
    }
    unsafe {
        usb.uep1_ctrl__uh_setup().write_with_zero(|w| {
            w.bits(UEP_R_RES_ACK | UEP_T_RES_NAK);
            w.uep_auto_tog().set_bit()
        });
    }
    unsafe {
        usb.uep2_ctrl_r8_uh_rx_ctrl().write_with_zero(|w| {
            w.bits(UEP_R_RES_ACK | UEP_T_RES_NAK);
            w.uep_auto_tog__uh_r_auto_tog().set_bit()
        });
    }
    unsafe {
        usb.uep3_ctrl__uh_tx_ctrl().write_with_zero(|w| {
            w.bits(UEP_R_RES_ACK | UEP_T_RES_NAK);
            w.uep_auto_tog_rb_uh_t_auto_tog().set_bit()
        });
    }
    unsafe {
        usb.uep4_ctrl().write_with_zero(|w| {
            w.bits(UEP_R_RES_ACK | UEP_T_RES_NAK)
        });
    }
    unsafe { usb.dev_ad().write_with_zero(|w| w.bits(0x00)); }
    unsafe {
        usb.ctrl().write_with_zero(|w| {
            w.uc_dev_pu_en().set_bit();
            w.uc_int_busy().set_bit();
            w.uc_dma_en().set_bit()
        });
    }
    let sys = unsafe { hal::pac::SYS::steal() };
    unsafe {
        sys.pin_analog_ie().modify(|_, w| {
            w.pin_usb_ie().set_bit();
            w.pin_usb_dp_pu().set_bit()
        });
    }
    unsafe { usb.int_fg().write_with_zero(|w| w.bits(0xFF)); }
    // The pull-down disable bit is written directly because the datasheet marks it
    // read-write while the SVD marks it read-only.
    unsafe {
        usb.udev_ctrl__uhost_ctrl().write_with_zero(|w| {
            w.bits(RB_UD_PD_DIS);
            w.ud_port_en__uh_port_en().set_bit()
        });
    }
    unsafe {
        usb.int_en().write_with_zero(|w| {
            w.uie_suspend().set_bit();
            w.uie_bus_rst__uie_detect().set_bit();
            w.uie_transfer().set_bit()
        });
    }
}

// The pending interrupt flags are read in transfer, reset, and suspend order,
// and the matching event variant is returned.
#[cfg(not(test))]
pub fn read_int_flags() -> IntEvent {
    let usb = unsafe { peripherals::USB::steal() };
    let flags = usb.int_fg().read();
    if flags.uif_transfer().bit_is_set() {
        IntEvent::Transfer
    } else if flags.uif_bus_rst__uif_detect().bit_is_set() {
        IntEvent::Reset
    } else if flags.uif_suspend().bit_is_set() {
        IntEvent::Suspend
    } else {
        IntEvent::Other(flags.bits())
    }
}

// Unhandled interrupt flags are cleared by writing the given bits.
#[cfg(not(test))]
pub fn clear_other_flags(bits: u8) {
    let usb = unsafe { peripherals::USB::steal() };
    unsafe {
        usb.int_fg().write_with_zero(|w| w.bits(bits));
    }
}

// The transfer interrupt flag is cleared by writing its bit.
#[cfg(not(test))]
pub fn clear_transfer_flag() {
    let usb = unsafe { peripherals::USB::steal() };
    unsafe { usb.int_fg().write_with_zero(|w| w.uif_transfer().set_bit()); }
}

// The bus-reset interrupt flag is cleared by writing its bit.
#[cfg(not(test))]
pub fn clear_reset_flag() {
    let usb = unsafe { peripherals::USB::steal() };
    unsafe {
        usb.int_fg()
            .write_with_zero(|w| w.uif_bus_rst__uif_detect().set_bit());
    }
}

// The suspend interrupt flag is cleared by writing its bit.
#[cfg(not(test))]
pub fn clear_suspend_flag() {
    let usb = unsafe { peripherals::USB::steal() };
    unsafe { usb.int_fg().write_with_zero(|w| w.uif_suspend().set_bit()); }
}

// The interrupt status byte is read and returned as raw status bits.
#[cfg(not(test))]
pub fn read_int_status() -> u8 {
    let usb = unsafe { peripherals::USB::steal() };
    usb.int_st().read().bits()
}

// The receive-length byte is read and returned as the packet length.
#[cfg(not(test))]
pub fn read_rx_len() -> u8 {
    let usb = unsafe { peripherals::USB::steal() };
    usb.rx_len().read().bits()
}

// True is reported when the suspend status bit shows that the bus is suspended.
#[cfg(not(test))]
pub fn bus_suspended() -> bool {
    let usb = unsafe { peripherals::USB::steal() };
    usb.mis_st().read().ums_suspend().bit_is_set()
}

// The transmit length for the given endpoint is written to its length register.
#[cfg(not(test))]
pub fn set_tx_len(ep: Endpoint, len: u8) {
    let usb = unsafe { peripherals::USB::steal() };
    match ep {
        Endpoint::Ep0 => {
            unsafe { usb.uep0_t_len().write(|w| w.bits(len)); }
        }
        Endpoint::Ep1 => {
            unsafe { usb.uep1_t_len().write(|w| w.bits(len)); }
        }
        Endpoint::Ep2 => {
            unsafe { usb.uep2_t_len_r8_uh_ep_pid().write(|w| w.bits(len)); }
        }
        Endpoint::Ep3 => {
            unsafe { usb.uep3_t_len__uh_tx_len().write(|w| w.bits(len)); }
        }
        Endpoint::Ep4 => {
            unsafe { usb.uep4_t_len().write(|w| w.bits(len)); }
        }
    }
}

// The transmit toggle bit for the given endpoint is flipped in one modify step.
#[cfg(not(test))]
pub fn toggle_tx(ep: Endpoint) {
    let usb = unsafe { peripherals::USB::steal() };
    match ep {
        Endpoint::Ep0 => {
            unsafe {
                usb.uep0_ctrl().modify(|r, w| {
                    w.uep_t_tog().bit(true ^ r.uep_t_tog().bit())
                });
            }
        }
        Endpoint::Ep1 => {
            unsafe {
                usb.uep1_ctrl__uh_setup().modify(|r, w| {
                    w.uep_t_tog__uh_sof_en()
                        .bit(r.uep_t_tog__uh_sof_en().bit() ^ true)
                });
            }
        }
        Endpoint::Ep2 => {
            unsafe {
                usb.uep2_ctrl_r8_uh_rx_ctrl().modify(|r, w| {
                    w.uep_t_tog().bit(r.uep_t_tog().bit() ^ true)
                });
            }
        }
        Endpoint::Ep3 => {
            unsafe {
                usb.uep3_ctrl__uh_tx_ctrl().modify(|r, w| {
                    w.uep_t_tog_rb_uh_t_tog()
                        .bit(r.uep_t_tog_rb_uh_t_tog().bit() ^ true)
                });
            }
        }
        Endpoint::Ep4 => {
            unsafe {
                usb.uep4_ctrl().modify(|r, w| {
                    w.uep_t_tog().bit(r.uep_t_tog().bit() ^ true)
                });
            }
        }
    }
}

// The receive toggle bit for the given endpoint is flipped in one modify step.
#[cfg(not(test))]
pub fn toggle_rx(ep: Endpoint) {
    let usb = unsafe { peripherals::USB::steal() };
    match ep {
        Endpoint::Ep0 => {
            unsafe {
                usb.uep0_ctrl().modify(|r, w| {
                    w.uep_r_tog().bit(r.uep_r_tog().bit() ^ true)
                });
            }
        }
        Endpoint::Ep1 => {
            unsafe {
                usb.uep1_ctrl__uh_setup().modify(|r, w| {
                    w.uep_r_tog__uh_pre_pid_en()
                        .bit(r.uep_r_tog__uh_pre_pid_en().bit() ^ true)
                });
            }
        }
        Endpoint::Ep2 => {
            unsafe {
                usb.uep2_ctrl_r8_uh_rx_ctrl().modify(|r, w| {
                    w.uep_r_tog__uh_r_tog()
                        .bit(r.uep_r_tog__uh_r_tog().bit() ^ true)
                });
            }
        }
        Endpoint::Ep3 => {
            unsafe {
                usb.uep3_ctrl__uh_tx_ctrl().modify(|r, w| {
                    w.uep_r_tog().bit(r.uep_r_tog().bit() ^ true)
                });
            }
        }
        Endpoint::Ep4 => {
            unsafe {
                usb.uep4_ctrl().modify(|r, w| {
                    w.uep_r_tog().bit(r.uep_r_tog().bit() ^ true)
                });
            }
        }
    }
}

// An IN transfer on the given endpoint is completed by flipping its transmit toggle
// and then arming NAK in a second modify step.
#[cfg(not(test))]
pub fn finish_in(ep: Endpoint) {
    let usb = unsafe { peripherals::USB::steal() };
    match ep {
        Endpoint::Ep0 => {
            unsafe {
                usb.uep0_ctrl().modify(|r, w| {
                    w.uep_t_tog().bit(true ^ r.uep_t_tog().bit())
                });
            }
            unsafe {
                usb.uep0_ctrl().modify(|r, w| {
                    w.bits(set_tx_response(r.bits(), UEP_T_RES_NAK))
                });
            }
        }
        Endpoint::Ep1 => {
            unsafe {
                usb.uep1_ctrl__uh_setup().modify(|r, w| {
                    w.uep_t_tog__uh_sof_en()
                        .bit(r.uep_t_tog__uh_sof_en().bit() ^ true)
                });
            }
            unsafe {
                usb.uep1_ctrl__uh_setup().modify(|r, w| {
                    w.bits(set_tx_response(r.bits(), UEP_T_RES_NAK))
                });
            }
        }
        Endpoint::Ep2 => {
            unsafe {
                usb.uep2_ctrl_r8_uh_rx_ctrl().modify(|r, w| {
                    w.uep_t_tog().bit(r.uep_t_tog().bit() ^ true)
                });
            }
            unsafe {
                usb.uep2_ctrl_r8_uh_rx_ctrl().modify(|r, w| {
                    w.bits(set_tx_response(r.bits(), UEP_T_RES_NAK))
                });
            }
        }
        Endpoint::Ep3 => {
            unsafe {
                usb.uep3_ctrl__uh_tx_ctrl().modify(|r, w| {
                    w.uep_t_tog_rb_uh_t_tog()
                        .bit(r.uep_t_tog_rb_uh_t_tog().bit() ^ true)
                });
            }
            unsafe {
                usb.uep3_ctrl__uh_tx_ctrl().modify(|r, w| {
                    w.bits(set_tx_response(r.bits(), UEP_T_RES_NAK))
                });
            }
        }
        Endpoint::Ep4 => {
            unsafe {
                usb.uep4_ctrl().modify(|r, w| {
                    w.uep_t_tog().bit(r.uep_t_tog().bit() ^ true)
                });
            }
            unsafe {
                usb.uep4_ctrl().modify(|r, w| {
                    w.bits(set_tx_response(r.bits(), UEP_T_RES_NAK))
                });
            }
        }
    }
}

// An IN transfer on the given endpoint is started by writing its transmit length
// and then arming ACK in a modify step.
#[cfg(not(test))]
pub fn start_in(ep: Endpoint, len: u8) {
    let usb = unsafe { peripherals::USB::steal() };
    match ep {
        Endpoint::Ep0 => {
            unsafe { usb.uep0_t_len().write(|w| w.bits(len)); }
            unsafe {
                usb.uep0_ctrl().modify(|r, w| {
                    w.bits(set_tx_response(r.bits(), UEP_T_RES_ACK))
                });
            }
        }
        Endpoint::Ep1 => {
            unsafe { usb.uep1_t_len().write(|w| w.bits(len)); }
            unsafe {
                usb.uep1_ctrl__uh_setup().modify(|r, w| {
                    w.bits(set_tx_response(r.bits(), UEP_T_RES_ACK))
                });
            }
        }
        Endpoint::Ep2 => {
            unsafe { usb.uep2_t_len_r8_uh_ep_pid().write(|w| w.bits(len)); }
            unsafe {
                usb.uep2_ctrl_r8_uh_rx_ctrl().modify(|r, w| {
                    w.bits(set_tx_response(r.bits(), UEP_T_RES_ACK))
                });
            }
        }
        Endpoint::Ep3 => {
            unsafe { usb.uep3_t_len__uh_tx_len().write(|w| w.bits(len)); }
            unsafe {
                usb.uep3_ctrl__uh_tx_ctrl().modify(|r, w| {
                    w.bits(set_tx_response(r.bits(), UEP_T_RES_ACK))
                });
            }
        }
        Endpoint::Ep4 => {
            unsafe { usb.uep4_t_len().write(|w| w.bits(len)); }
            unsafe {
                usb.uep4_ctrl().modify(|r, w| {
                    w.bits(set_tx_response(r.bits(), UEP_T_RES_ACK))
                });
            }
        }
    }
}

// The given endpoint direction is halted by clearing its toggle bit
// and arming the STALL response.
#[cfg(not(test))]
pub fn set_halt(ep: Endpoint, dir: EpDir) {
    let usb = unsafe { peripherals::USB::steal() };
    match (ep, dir) {
        (Endpoint::Ep0, EpDir::In) => {
            unsafe {
                usb.uep0_ctrl().modify(|r, w| {
                    w.bits(clear_tx_tog_and_set(r.bits(), UEP_T_RES_STALL))
                });
            }
        }
        (Endpoint::Ep0, EpDir::Out) => {
            unsafe {
                usb.uep0_ctrl().modify(|r, w| {
                    w.bits(clear_rx_tog_and_set(r.bits(), UEP_R_RES_STALL))
                });
            }
        }
        (Endpoint::Ep1, EpDir::In) => {
            unsafe {
                usb.uep1_ctrl__uh_setup().modify(|r, w| {
                    w.bits(clear_tx_tog_and_set(r.bits(), UEP_T_RES_STALL))
                });
            }
        }
        (Endpoint::Ep1, EpDir::Out) => {
            unsafe {
                usb.uep1_ctrl__uh_setup().modify(|r, w| {
                    w.bits(clear_rx_tog_and_set(r.bits(), UEP_R_RES_STALL))
                });
            }
        }
        (Endpoint::Ep2, EpDir::In) => {
            unsafe {
                usb.uep2_ctrl_r8_uh_rx_ctrl().modify(|r, w| {
                    w.bits(clear_tx_tog_and_set(r.bits(), UEP_T_RES_STALL))
                });
            }
        }
        (Endpoint::Ep2, EpDir::Out) => {
            unsafe {
                usb.uep2_ctrl_r8_uh_rx_ctrl().modify(|r, w| {
                    w.bits(clear_rx_tog_and_set(r.bits(), UEP_R_RES_STALL))
                });
            }
        }
        (Endpoint::Ep3, EpDir::In) => {
            unsafe {
                usb.uep3_ctrl__uh_tx_ctrl().modify(|r, w| {
                    w.bits(clear_tx_tog_and_set(r.bits(), UEP_T_RES_STALL))
                });
            }
        }
        (Endpoint::Ep3, EpDir::Out) => {
            unsafe {
                usb.uep3_ctrl__uh_tx_ctrl().modify(|r, w| {
                    w.bits(clear_rx_tog_and_set(r.bits(), UEP_R_RES_STALL))
                });
            }
        }
        (Endpoint::Ep4, EpDir::In) => {
            unsafe {
                usb.uep4_ctrl().modify(|r, w| {
                    w.bits(clear_tx_tog_and_set(r.bits(), UEP_T_RES_STALL))
                });
            }
        }
        (Endpoint::Ep4, EpDir::Out) => {
            unsafe {
                usb.uep4_ctrl().modify(|r, w| {
                    w.bits(clear_rx_tog_and_set(r.bits(), UEP_R_RES_STALL))
                });
            }
        }
    }
}

// The halt on the given endpoint direction is cleared by clearing its toggle bit,
// arming ACK for OUT directions and NAK for IN directions.
#[cfg(not(test))]
pub fn clear_halt(ep: Endpoint, dir: EpDir) {
    let usb = unsafe { peripherals::USB::steal() };
    match (ep, dir) {
        (Endpoint::Ep0, EpDir::In) => {
            unsafe {
                usb.uep0_ctrl().modify(|r, w| {
                    w.bits(clear_tx_tog_and_set(r.bits(), UEP_T_RES_NAK))
                });
            }
        }
        (Endpoint::Ep0, EpDir::Out) => {
            unsafe {
                usb.uep0_ctrl().modify(|r, w| {
                    w.bits(clear_rx_tog_and_set(r.bits(), UEP_R_RES_ACK))
                });
            }
        }
        (Endpoint::Ep1, EpDir::In) => {
            unsafe {
                usb.uep1_ctrl__uh_setup().modify(|r, w| {
                    w.bits(clear_tx_tog_and_set(r.bits(), UEP_T_RES_NAK))
                });
            }
        }
        (Endpoint::Ep1, EpDir::Out) => {
            unsafe {
                usb.uep1_ctrl__uh_setup().modify(|r, w| {
                    w.bits(clear_rx_tog_and_set(r.bits(), UEP_R_RES_ACK))
                });
            }
        }
        (Endpoint::Ep2, EpDir::In) => {
            unsafe {
                usb.uep2_ctrl_r8_uh_rx_ctrl().modify(|r, w| {
                    w.bits(clear_tx_tog_and_set(r.bits(), UEP_T_RES_NAK))
                });
            }
        }
        (Endpoint::Ep2, EpDir::Out) => {
            unsafe {
                usb.uep2_ctrl_r8_uh_rx_ctrl().modify(|r, w| {
                    w.bits(clear_rx_tog_and_set(r.bits(), UEP_R_RES_ACK))
                });
            }
        }
        (Endpoint::Ep3, EpDir::In) => {
            unsafe {
                usb.uep3_ctrl__uh_tx_ctrl().modify(|r, w| {
                    w.bits(clear_tx_tog_and_set(r.bits(), UEP_T_RES_NAK))
                });
            }
        }
        (Endpoint::Ep3, EpDir::Out) => {
            unsafe {
                usb.uep3_ctrl__uh_tx_ctrl().modify(|r, w| {
                    w.bits(clear_rx_tog_and_set(r.bits(), UEP_R_RES_ACK))
                });
            }
        }
        (Endpoint::Ep4, EpDir::In) => {
            unsafe {
                usb.uep4_ctrl().modify(|r, w| {
                    w.bits(clear_tx_tog_and_set(r.bits(), UEP_T_RES_NAK))
                });
            }
        }
        (Endpoint::Ep4, EpDir::Out) => {
            unsafe {
                usb.uep4_ctrl().modify(|r, w| {
                    w.bits(clear_rx_tog_and_set(r.bits(), UEP_R_RES_ACK))
                });
            }
        }
    }
}

// True is reported when the given endpoint direction is halted,
// as determined by reading its control register and checking the STALL pattern.
#[cfg(not(test))]
pub fn is_halted(ep: Endpoint, dir: EpDir) -> bool {
    let usb = unsafe { peripherals::USB::steal() };
    match (ep, dir) {
        (Endpoint::Ep0, EpDir::In) => {
            let ctrl = usb.uep0_ctrl().read().bits();
            is_tx_halted(ctrl)
        }
        (Endpoint::Ep0, EpDir::Out) => {
            let ctrl = usb.uep0_ctrl().read().bits();
            is_rx_halted(ctrl)
        }
        (Endpoint::Ep1, EpDir::In) => {
            let ctrl = usb.uep1_ctrl__uh_setup().read().bits();
            is_tx_halted(ctrl)
        }
        (Endpoint::Ep1, EpDir::Out) => {
            let ctrl = usb.uep1_ctrl__uh_setup().read().bits();
            is_rx_halted(ctrl)
        }
        (Endpoint::Ep2, EpDir::In) => {
            let ctrl = usb.uep2_ctrl_r8_uh_rx_ctrl().read().bits();
            is_tx_halted(ctrl)
        }
        (Endpoint::Ep2, EpDir::Out) => {
            let ctrl = usb.uep2_ctrl_r8_uh_rx_ctrl().read().bits();
            is_rx_halted(ctrl)
        }
        (Endpoint::Ep3, EpDir::In) => {
            let ctrl = usb.uep3_ctrl__uh_tx_ctrl().read().bits();
            is_tx_halted(ctrl)
        }
        (Endpoint::Ep3, EpDir::Out) => {
            let ctrl = usb.uep3_ctrl__uh_tx_ctrl().read().bits();
            is_rx_halted(ctrl)
        }
        (Endpoint::Ep4, EpDir::In) => {
            let ctrl = usb.uep4_ctrl().read().bits();
            is_tx_halted(ctrl)
        }
        (Endpoint::Ep4, EpDir::Out) => {
            let ctrl = usb.uep4_ctrl().read().bits();
            is_rx_halted(ctrl)
        }
    }
}

// The device address is reset to zero and the endpoint control registers
// are returned to their ACK and NAK defaults.
#[cfg(not(test))]
pub fn reset_device() {
    let usb = unsafe { peripherals::USB::steal() };
    unsafe { usb.dev_ad().write(|w| w.bits(0)); }
    unsafe {
        usb.uep0_ctrl().write_with_zero(|w| {
            w.bits(UEP_R_RES_ACK | UEP_T_RES_NAK)
        });
    }
    unsafe {
        usb.uep1_ctrl__uh_setup().write_with_zero(|w| {
            w.bits(UEP_R_RES_ACK | UEP_T_RES_NAK)
        });
    }
    unsafe {
        usb.uep2_ctrl_r8_uh_rx_ctrl().write_with_zero(|w| {
            w.bits(UEP_R_RES_ACK | UEP_T_RES_NAK)
        });
    }
    unsafe {
        usb.uep3_ctrl__uh_tx_ctrl().write_with_zero(|w| {
            w.bits(UEP_R_RES_ACK | UEP_T_RES_NAK)
        });
    }
}

// Endpoint zero is prepared for a setup packet by setting both toggle bits
// and arming ACK for reception with NAK for transmission.
#[cfg(not(test))]
pub fn ep0_setup_entry() {
    let usb = unsafe { peripherals::USB::steal() };
    unsafe {
        usb.uep0_ctrl().write_with_zero(|w| {
            w.uep_r_tog().set_bit();
            w.uep_t_tog().set_bit();
            w.bits(UEP_R_RES_ACK | UEP_T_RES_NAK)
        });
    }
}

// Endpoint zero is stalled by arming STALL on both directions
// with both toggle bits set.
#[cfg(not(test))]
pub fn ep0_stall() {
    let usb = unsafe { peripherals::USB::steal() };
    unsafe {
        usb.uep0_ctrl().write_with_zero(|w| {
            w.bits(UEP_R_RES_STALL | UEP_T_RES_STALL);
            w.uep_r_tog().set_bit();
            w.uep_t_tog().set_bit()
        });
    }
}

// Endpoint zero is armed with ACK for reception and NAK for transmission
// through a plain register write.
#[cfg(not(test))]
pub fn ep0_set_ack_nak() {
    let usb = unsafe { peripherals::USB::steal() };
    unsafe { usb.uep0_ctrl().write(|w| w.bits(UEP_R_RES_ACK | UEP_T_RES_NAK)); }
}

// Control data of the given length is sent on endpoint zero,
// arming ACK on both directions with both toggle bits set.
#[cfg(not(test))]
pub fn ep0_data_ack(len: u8) {
    let usb = unsafe { peripherals::USB::steal() };
    unsafe { usb.uep0_t_len().write(|w| w.bits(len)); }
    unsafe {
        usb.uep0_ctrl().write_with_zero(|w| {
            w.bits(UEP_R_RES_ACK | UEP_T_RES_ACK);
            w.uep_r_tog().set_bit();
            w.uep_t_tog().set_bit()
        });
    }
}

// The device address is applied while preserving the general-purpose bit.
#[cfg(not(test))]
pub fn set_device_address(addr: u8) {
    let usb = unsafe { peripherals::USB::steal() };
    unsafe {
        usb.dev_ad().modify(|r, w| {
            w.bits(addr);
            w.uda_gp_bit().bit(r.uda_gp_bit().bit() & true)
        });
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn token_decodes_all_pid_codes() {
        // Assemble: Status bytes with token and endpoint bits.
        let out_st = 0x01u8;
        let sof_st = 0x12u8;
        let in_st = 0x23u8;
        let setup_st = 0x34u8;

        // Act: Decodes each token.
        let out = token_from_int_st(out_st);
        let sof = token_from_int_st(sof_st);
        let intok = token_from_int_st(in_st);
        let setup = token_from_int_st(setup_st);

        // Assert: Each status maps to the matching variant.
        assert_eq!(out, Token::Out);
        assert_eq!(sof, Token::Sof);
        assert_eq!(intok, Token::In);
        assert_eq!(setup, Token::Setup);
    }

    #[test]
    fn endpoint_decodes_zero_to_four() {
        // Assemble: Status bytes with endpoint numbers.
        let ep0_st = 0x20u8;
        let ep4_st = 0x24u8;
        let bad_st = 0x27u8;

        // Act: Decodes each endpoint.
        let ep0 = endpoint_from_int_st(ep0_st);
        let ep1 = endpoint_from_int_st(0x21);
        let ep2 = endpoint_from_int_st(0x22);
        let ep3 = endpoint_from_int_st(0x23);
        let ep4 = endpoint_from_int_st(ep4_st);
        let bad = endpoint_from_int_st(bad_st);

        // Assert: Numbers map to variants and high numbers return none.
        assert_eq!(ep0, Some(Endpoint::Ep0));
        assert_eq!(ep1, Some(Endpoint::Ep1));
        assert_eq!(ep2, Some(Endpoint::Ep2));
        assert_eq!(ep3, Some(Endpoint::Ep3));
        assert_eq!(ep4, Some(Endpoint::Ep4));
        assert_eq!(bad, None);
        assert_eq!(endpoint_from_int_st(0x0F), None);
    }

    #[test]
    fn idle_detects_mask_value() {
        // Assemble: Status bytes with and without idle token.
        let idle = 0x30u8;
        let idle_ep = 0x3Fu8;
        let out = 0x00u8;

        // Act: Checks idle status.
        let is_idle = is_idle_token(idle);
        let is_idle_ep = is_idle_token(idle_ep);
        let is_out_idle = is_idle_token(out);

        // Assert: Only mask values report idle.
        assert!(is_idle);
        assert!(is_idle_ep);
        assert!(!is_out_idle);
        assert!(!is_idle_token(0x10));
        assert!(!is_idle_token(0x20));
    }

    #[test]
    fn setup_and_toggle_flags_decode() {
        // Assemble: Status bytes with flag combinations.
        let setup = 0x80u8;
        let tog = 0x40u8;
        let both = 0xC0u8;
        let none = 0x00u8;

        // Act: Checks setup and toggle flags.
        let setup_on = is_setup_active(setup);
        let tog_on = is_toggle_ok(tog);

        // Assert: Flags match the set bits.
        assert!(setup_on);
        assert!(tog_on);
        assert!(is_setup_active(both));
        assert!(is_toggle_ok(both));
        assert!(!is_setup_active(none));
        assert!(!is_toggle_ok(none));
        assert!(!is_setup_active(tog));
        assert!(!is_toggle_ok(setup));
    }

    #[test]
    fn tx_response_preserves_other_bits() {
        // Assemble: Control value with toggles and receive bits.
        let ctrl = 0xCCu8;

        // Act: Sets transmit response values.
        let nak = set_tx_response(ctrl, UEP_T_RES_NAK);
        let ack = set_tx_response(ctrl, UEP_T_RES_ACK);
        let stall = set_tx_response(ctrl, UEP_T_RES_STALL);

        // Assert: Response bits change and other bits stay.
        assert_eq!(nak, (ctrl & !MASK_UEP_T_RES) | UEP_T_RES_NAK);
        assert_eq!(ack, (ctrl & !MASK_UEP_T_RES) | UEP_T_RES_ACK);
        assert_eq!(stall, (ctrl & !MASK_UEP_T_RES) | UEP_T_RES_STALL);
        assert_eq!(nak & !MASK_UEP_T_RES, ctrl & !MASK_UEP_T_RES);
    }

    #[test]
    fn clear_tx_tog_sets_response() {
        // Assemble: Control value with toggle set and old response.
        let ctrl = 0xFFu8;

        // Act: Clears toggle and sets NAK and STALL.
        let nak = clear_tx_tog_and_set(ctrl, UEP_T_RES_NAK);
        let stall = clear_tx_tog_and_set(ctrl, UEP_T_RES_STALL);

        // Assert: Toggle clears and response matches.
        assert_eq!(nak, (ctrl & !(RB_UEP_T_TOG | MASK_UEP_T_RES)) | UEP_T_RES_NAK);
        assert_eq!(stall, (ctrl & !(RB_UEP_T_TOG | MASK_UEP_T_RES)) | UEP_T_RES_STALL);
        assert_eq!(nak & RB_UEP_T_TOG, 0);
        assert_eq!(nak & MASK_UEP_T_RES, UEP_T_RES_NAK);
    }

    #[test]
    fn clear_rx_tog_sets_response() {
        // Assemble: Control value with toggle set and old response.
        let ctrl = 0xFFu8;

        // Act: Clears toggle and sets ACK and STALL.
        let ack = clear_rx_tog_and_set(ctrl, UEP_R_RES_ACK);
        let stall = clear_rx_tog_and_set(ctrl, UEP_R_RES_STALL);

        // Assert: Toggle clears and response matches.
        assert_eq!(ack, (ctrl & !(RB_UEP_R_TOG | MASK_UEP_R_RES)) | UEP_R_RES_ACK);
        assert_eq!(stall, (ctrl & !(RB_UEP_R_TOG | MASK_UEP_R_RES)) | UEP_R_RES_STALL);
        assert_eq!(ack & RB_UEP_R_TOG, 0);
        assert_eq!(ack & MASK_UEP_R_RES, UEP_R_RES_ACK);
    }

    #[test]
    fn tx_halt_matches_stall_pattern() {
        // Assemble: Control values with STALL and toggle combinations.
        let stalled = UEP_T_RES_STALL;
        let stalled_tog = RB_UEP_T_TOG | UEP_T_RES_STALL;
        let nak = UEP_T_RES_NAK;

        // Act: Checks halt status.
        let is_stalled = is_tx_halted(stalled);
        let is_tog_stalled = is_tx_halted(stalled_tog);
        let is_nak_halted = is_tx_halted(nak);

        // Assert: Only toggle-clear STALL reports halted.
        assert!(is_stalled);
        assert!(!is_tog_stalled);
        assert!(!is_nak_halted);
        assert!(!is_tx_halted(UEP_T_RES_ACK));
        assert!(!is_tx_halted(RB_UEP_T_TOG | UEP_T_RES_NAK));
    }

    #[test]
    fn rx_halt_matches_stall_pattern() {
        // Assemble: Control values with STALL and toggle combinations.
        let stalled = UEP_R_RES_STALL;
        let stalled_tog = RB_UEP_R_TOG | UEP_R_RES_STALL;
        let ack = UEP_R_RES_ACK;

        // Act: Checks halt status.
        let is_stalled = is_rx_halted(stalled);
        let is_tog_stalled = is_rx_halted(stalled_tog);
        let is_ack_halted = is_rx_halted(ack);

        // Assert: Only toggle-clear STALL reports halted.
        assert!(is_stalled);
        assert!(!is_tog_stalled);
        assert!(!is_ack_halted);
        assert!(!is_rx_halted(UEP_R_RES_NAK));
        assert!(!is_rx_halted(RB_UEP_R_TOG | UEP_R_RES_NAK));
    }

    #[test]
    fn clear_feature_matches_low_byte() {
        // Assemble: Full and short endpoint addresses.
        let full = 0x0183u16;
        let short = 0x83u16;
        let bad = 0x84u16;

        // Act: Decodes loose endpoint addresses.
        let from_full = decode_clear_feature(full);
        let from_short = decode_clear_feature(short);
        let from_bad = decode_clear_feature(bad);

        // Assert: Low byte matches and bad addresses return none.
        assert_eq!(from_full, Some((Endpoint::Ep3, EpDir::In)));
        assert_eq!(from_short, Some((Endpoint::Ep3, EpDir::In)));
        assert_eq!(from_bad, None);
        assert_eq!(decode_clear_feature(0x03), Some((Endpoint::Ep3, EpDir::Out)));
        assert_eq!(decode_clear_feature(0x82), Some((Endpoint::Ep2, EpDir::In)));
        assert_eq!(decode_clear_feature(0x02), Some((Endpoint::Ep2, EpDir::Out)));
        assert_eq!(decode_clear_feature(0x81), Some((Endpoint::Ep1, EpDir::In)));
        assert_eq!(decode_clear_feature(0x01), Some((Endpoint::Ep1, EpDir::Out)));
        assert_eq!(decode_clear_feature(0x00), None);
    }

    #[test]
    fn strict_decode_requires_full_match() {
        // Assemble: Full and extended endpoint addresses.
        let exact = 0x83u16;
        let extended = 0x0183u16;
        let bad = 0x84u16;

        // Act: Decodes strict endpoint addresses.
        let from_exact = decode_strict_endpoint(exact);
        let from_extended = decode_strict_endpoint(extended);
        let from_bad = decode_strict_endpoint(bad);

        // Assert: Only exact values match.
        assert_eq!(from_exact, Some((Endpoint::Ep3, EpDir::In)));
        assert_eq!(from_extended, None);
        assert_eq!(from_bad, None);
        assert_eq!(decode_strict_endpoint(0x03), Some((Endpoint::Ep3, EpDir::Out)));
        assert_eq!(decode_strict_endpoint(0x82), Some((Endpoint::Ep2, EpDir::In)));
        assert_eq!(decode_strict_endpoint(0x02), Some((Endpoint::Ep2, EpDir::Out)));
        assert_eq!(decode_strict_endpoint(0x81), Some((Endpoint::Ep1, EpDir::In)));
        assert_eq!(decode_strict_endpoint(0x01), Some((Endpoint::Ep1, EpDir::Out)));
        assert_eq!(decode_strict_endpoint(0x0101), None);
    }

    #[test]
    fn halt_roundtrip_through_clear_helpers() {
        // Assemble: Control value with all bits set.
        let ctrl = 0xFFu8;

        // Act: Applies clear helpers and checks halt status.
        let tx_stall = clear_tx_tog_and_set(ctrl, UEP_T_RES_STALL);
        let tx_nak = clear_tx_tog_and_set(ctrl, UEP_T_RES_NAK);
        let rx_stall = clear_rx_tog_and_set(ctrl, UEP_R_RES_STALL);
        let rx_ack = clear_rx_tog_and_set(ctrl, UEP_R_RES_ACK);

        // Assert: STALL values report halted and others report clear.
        assert!(is_tx_halted(tx_stall));
        assert!(!is_tx_halted(tx_nak));
        assert!(is_rx_halted(rx_stall));
        assert!(!is_rx_halted(rx_ack));
    }
}
