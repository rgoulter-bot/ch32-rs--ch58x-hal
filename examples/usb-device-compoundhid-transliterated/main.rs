// Transliteration of the USB Device CompoundDev example.
// Source is the CH583 EVT examples.
// The transliteration stays close to the C code.
// It does not prioritise idiomatic Rust.

#![no_std]
#![no_main]

mod board;
mod hid;
mod isr_cell;
mod usb_proto;

use core::cell::RefCell;
use portable_atomic::{AtomicU8, Ordering};
use critical_section::Mutex;

use ch58x_hal as hal;
use hal::peripherals;
use hal::uart::{Uart, UartTx};
use qingke_rt::highcode;

use crate::board as board_mod;
use crate::hid as hid_mod;
use crate::isr_cell::{DmaBuf, IsrOwned};
use crate::usb_proto as proto;
use crate::usb_proto::SetupPacket;

static G_SERIAL: Mutex<RefCell<Option<UartTx<peripherals::UART1>>>> = Mutex::new(RefCell::new(None));

// Device configuration value.
// Holds the current configuration number.
static DevConfig: AtomicU8 = AtomicU8::new(0);
// Ready flag for HID descriptors.
// Holds one after the mouse report descriptor resolves.
static Ready: AtomicU8 = AtomicU8::new(0);
// Setup request code.
// Holds the bRequest byte.
static SetupReqCode: IsrOwned<u8> = IsrOwned::new(0);
// Setup request length.
// Holds the remaining control transfer length.
static SetupReqLen: IsrOwned<u16> = IsrOwned::new(0);
// Descriptor slice.
// Holds the remaining descriptor bytes.
static pDescr: IsrOwned<&'static [u8]> = IsrOwned::new(&[]);
// Sleep status flags.
// Holds the remote wakeup state.
static USB_SleepStatus: AtomicU8 = AtomicU8::new(0x00);

// HID state for idle and protocol values.
// Index matches the interface number.
static HID_STATE: IsrOwned<proto::HidInterfaceState> = IsrOwned::new(proto::HidInterfaceState::new());

// Mouse report.
// Holds the current input bytes.
static HIDMouse: IsrOwned<hid_mod::MouseReport> = IsrOwned::new(hid_mod::MouseReport::new());
// Keyboard report.
// Holds the current input bytes.
static HIDKey: IsrOwned<hid_mod::KeyboardReport> = IsrOwned::new(hid_mod::KeyboardReport::new());

// Endpoint zero buffers for out, in, and setup.
// Each section holds sixty-four bytes.
static EP0_Databuf: DmaBuf<{ 64 + 64 + 64 }> = DmaBuf::new([0; 64 + 64 + 64]);
// Endpoint one buffers for out and in.
// Each section holds sixty-four bytes.
static EP1_Databuf: DmaBuf<{ 64 + 64 }> = DmaBuf::new([0; 64 + 64]);
// Endpoint two buffers for out and in.
// Each section holds sixty-four bytes.
static EP2_Databuf: DmaBuf<{ 64 + 64 }> = DmaBuf::new([0; 64 + 64]);
// Endpoint three buffers for out and in.
// Each section holds sixty-four bytes.
static EP3_Databuf: DmaBuf<{ 64 + 64 }> = DmaBuf::new([0; 64 + 64]);

// Enables automatic toggle after successful transfer on endpoints one to three.
// Zero selects manual toggle.
// One selects automatic toggle.
const RB_UEP_AUTO_TOG: u8 = 0x10;

// Handshake response for endpoint receiving.
// Zero zero selects ACK.
// Zero one selects no response for isochronous time-out.
// One zero selects NAK.
// One one selects STALL.
const UEP_R_RES_ACK: u8 = 0x00;
const UEP_R_RES_TOUT: u8 = 0x04;
const UEP_R_RES_NAK: u8 = 0x08;
const UEP_R_RES_STALL: u8 = 0x0C;

// Expected data toggle for endpoint receiving.
// Zero selects DATA0.
// One selects DATA1.
const RB_UEP_R_TOG: u8 = 0x80;

// Prepared data toggle for endpoint transmittal.
// Zero selects DATA0.
// One selects DATA1.
const RB_UEP_T_TOG: u8 = 0x40;

// Handshake response bits for endpoint transmittal.
// Mask covers both response bits.
const RB_UEP_T_RES1: u8 = 0x02;
const RB_UEP_T_RES0: u8 = 0x01;
const MASK_UEP_T_RES: u8 = 0x03;

// Mask for handshake response on endpoint receiving.
// Covers both response bits.
const MASK_UEP_R_RES: u8 = 0x0C;

// Handshake response for endpoint transmittal.
// Zero zero selects DATA with ACK.
// Zero one selects DATA with time-out for isochronous transfer.
// One zero selects NAK.
// One one selects STALL.
const UEP_T_RES_ACK: u8 = 0x00;
const UEP_T_RES_TOUT: u8 = 0x01;
const UEP_T_RES_NAK: u8 = 0x02;
const UEP_T_RES_STALL: u8 = 0x03;

// Disables USB pull-down.
// Uses the device control bit.
const RB_UD_PD_DIS: u8 = 0x80;

// Status bits for setup, toggle, and token.
// Masks cover token and endpoint fields.
const RB_UIS_SETUP_ACT: u8 = 0x80;
const RB_UIS_TOG_OK: u8 = 0x40;
const RB_UIS_TOKEN1: u8 = 0x20;
const RB_UIS_TOKEN0: u8 = 0x10;
const MASK_UIS_TOKEN: u8 = 0x30;

// Token PID codes for device mode.
// Zero zero selects OUT.
// Zero one selects SOF.
// One zero selects IN.
// One one selects free.
const UIS_TOKEN_OUT: u8 = 0x00;
const UIS_TOKEN_IN: u8 = 0x20;
const UIS_TOKEN_SETUP: u8 = 0x30;

// Mask for transfer endpoint number.
// Covers the low four bits.
const MASK_UIS_ENDP: u8 = 0x0F;

macro_rules! println {
    ($($arg:tt)*) => {
        critical_section::with(|cs| {
            use core::fmt::Write;
            use core::writeln;

            if let Some(uart) = G_SERIAL.borrow_ref_mut(cs).as_mut() {
                writeln!(uart, $($arg)*).unwrap();
            }
        });
    }
}

macro_rules! print {
    ($($arg:tt)*) => {
        critical_section::with(|cs| {
            use core::fmt::Write;
            use core::write;

            if let Some(uart) = G_SERIAL.borrow_ref_mut(cs).as_mut() {
                write!(uart, $($arg)*).unwrap();
            }
        });
    }
}

// Initializes the USB device.
fn USB_DeviceInit() {
    let usb = unsafe { peripherals::USB::steal() };

    // Sets mode and clears control bits.
    unsafe {
        usb.ctrl().write_with_zero(|w| w.bits(0x00));
    }

    // Enables endpoints four and one.
    unsafe {
        usb.uep4_1_mod().write_with_zero(|w| {
            w.uep4_rx_en().set_bit();
            w.uep4_tx_en().set_bit();
            w.uep1_rx_en().set_bit();
            w.uep1_tx_en().set_bit()
        });
    }
    // Enables endpoints two and three.
    unsafe {
        usb.uep2_3_mod__uh_ep_mod().write_with_zero(|w| {
            w.uep2_rx_en__uh_ep_rx_en().set_bit();
            w.uep2_tx_en().set_bit();
            w.uep3_rx_en().set_bit();
            w.uep3_tx_en__uh_ep_tx_en().set_bit()
        });
    }

    unsafe {
        usb.uep0_dma()
            .write_with_zero(|w| w.uep0_dma().bits(EP0_Databuf.as_ptr() as u32 as u16));
    }
    unsafe {
        usb.uep1_dma()
            .write_with_zero(|w| w.uep1_dma().bits(EP1_Databuf.as_ptr() as u32 as u16));
    }
    unsafe {
        usb.uep2_dma__uh_rx_dma()
            .write_with_zero(|w| w.uep2_dma().bits(EP2_Databuf.as_ptr() as u32 as u16));
    }
    unsafe {
        usb.uep3_dma__uh_tx_dma()
            .write_with_zero(|w| w.uep3_dma().bits(EP3_Databuf.as_ptr() as u32 as u16));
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

    unsafe {
        usb.dev_ad().write_with_zero(|w| w.bits(0x00));
    }

    // Starts the USB device and DMA.
    // Returns NAK until the interrupt flag clears.
    unsafe {
        usb.ctrl().write_with_zero(|w| {
            w.uc_dev_pu_en().set_bit();
            w.uc_int_busy().set_bit();
            w.uc_dma_en().set_bit()
        });
    }

    // Enables USB pin input and pull-up.
    let sys = unsafe { hal::pac::SYS::steal() };
    unsafe {
        sys.pin_analog_ie().modify(|_, w| {
            w.pin_usb_ie().set_bit();
            w.pin_usb_dp_pu().set_bit()
        });
    }

    // Clears interrupt flags.
    unsafe {
        usb.int_fg().write_with_zero(|w| w.bits(0xFF));
    }

    // Notes an SVD mismatch for the pull-down disable bit.
    // Datasheet marks the bit read-write.
    // SVD marks the bit read-only.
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

// Processes USB device transfers.
// Handles setup, in, out, reset, and suspend events.
fn USB_DevTransProcess() {
        let mut len: u8 = 0;
        let mut chtype: u8;
        let mut intflag: u8;
        let mut errflag: u8 = 0;

        let usb = unsafe { peripherals::USB::steal() };

        let int_fg = usb.int_fg().read();
        intflag = int_fg.bits();

        if int_fg.uif_transfer().bit_is_set() {
            let int_st = usb.int_st().read();

            // Handles non-idle tokens.
            if (int_st.bits() & int_st.mask_uis_token().bits()) != MASK_UIS_TOKEN {
                let token = int_st.bits() & MASK_UIS_TOKEN;
                let endp = int_st.bits() & MASK_UIS_ENDP;
                match (token, endp) {
                    (UIS_TOKEN_IN, 0) => {
                        let req_code = unsafe { *SetupReqCode.get() };
                        match req_code as u8 {
                            x if x == proto::USB_GET_DESCRIPTOR => {
                                let req_len = unsafe { *SetupReqLen.get() };
                                len = proto::ep0_chunk_len(req_len, board_mod::EP0_SIZE);
                                let descr = unsafe { *pDescr.get() };
                                let chunk = &descr[..len as usize];
                                unsafe { EP0_Databuf.copy_from_slice(chunk) };
                                unsafe { *SetupReqLen.get_mut() -= len as u16 };
                                let rest = &descr[len as usize..];
                                unsafe { pDescr.set(rest) };
                                unsafe {
                                    usb.uep0_t_len().write(|w| w.bits(len as u8));
                                }
                                unsafe {
                                    usb.uep0_ctrl().modify(|r, w| {
                                        w.uep_t_tog().bit(true ^ r.uep_t_tog().bit())
                                    });
                                }
                            }

                            x if x == proto::USB_SET_ADDRESS => {
                                let req_len = unsafe { *SetupReqLen.get() };
                                unsafe {
                                    usb.dev_ad().modify(|r, w| {
                                        w.bits(req_len as u8);
                                        w.uda_gp_bit().bit(r.uda_gp_bit().bit() & true)
                                    });
                                }
                                unsafe {
                                    usb.uep0_ctrl().write(|w| w.bits(UEP_R_RES_ACK | UEP_T_RES_NAK));
                                }
                            }

                            x if x == proto::USB_SET_FEATURE => {}

                            _ => {
                                // Completes the status stage.
                                // Sends a zero-length packet to end control transfer.
                                unsafe {
                                    usb.uep0_t_len().write(|w| w.bits(0));
                                }
                                unsafe {
                                    usb.uep0_ctrl().write(|w| w.bits(UEP_R_RES_ACK | UEP_T_RES_NAK));
                                }
                            }
                        }
                    }

                    (UIS_TOKEN_OUT, 0) => {
                        len = usb.rx_len().read().bits();
                        let req_code = unsafe { *SetupReqCode.get() };
                        if req_code == 0x09 {
                            let leds = unsafe { EP0_Databuf.as_slice() }[0];
                            println!("[{}] Num Lock\r", if leds & (1 << 0) != 0 { "*" } else { " " });
                            println!("[{}] Caps Lock\r", if leds & (1 << 1) != 0 { "*" } else { " " });
                            println!("[{}] Scroll Lock\r\n", if leds & (1 << 2) != 0 { "*" } else { " " });
                        }
                    }

                    (UIS_TOKEN_OUT, 1) => {
                        if int_st.uis_tog_ok().bit_is_set() {
                            // Discards out-of-sync packets.
                            unsafe {
                                usb.uep1_ctrl__uh_setup().modify(|r, w| {
                                    w.uep_r_tog__uh_pre_pid_en().bit(r.uep_r_tog__uh_pre_pid_en().bit() ^ true)
                                });
                            }
                            len = usb.rx_len().read().bits();
                            DevEP1_OUT_Deal(len);
                        }
                    }

                    (UIS_TOKEN_IN, 1) => {
                        unsafe {
                            usb.uep1_ctrl__uh_setup().modify(|r, w| {
                                w.uep_t_tog__uh_sof_en().bit(r.uep_t_tog__uh_sof_en().bit() ^ true)
                            });
                        }
                        unsafe {
                            usb.uep1_ctrl__uh_setup().modify(|r, w| {
                                w.bits((r.bits() & !MASK_UEP_T_RES) | UEP_T_RES_NAK)
                            });
                        }
                    }

                    (UIS_TOKEN_OUT, 2) => {
                        if int_st.uis_tog_ok().bit_is_set() {
                            // Discards out-of-sync packets.
                            unsafe {
                                usb.uep2_ctrl_r8_uh_rx_ctrl().modify(|r, w| {
                                    w.uep_r_tog__uh_r_tog().bit(r.uep_r_tog__uh_r_tog().bit() ^ true)
                                });
                            }
                            len = usb.rx_len().read().bits();
                            DevEP2_OUT_Deal(len);
                        }
                    }

                    (UIS_TOKEN_IN, 2) => {
                        unsafe {
                            usb.uep2_ctrl_r8_uh_rx_ctrl().modify(|r, w| {
                                w.uep_t_tog().bit(r.uep_t_tog().bit() ^ true)
                            });
                        }
                        unsafe {
                            usb.uep2_ctrl_r8_uh_rx_ctrl().modify(|r, w| {
                                w.bits((r.bits() & !MASK_UEP_T_RES) | UEP_T_RES_NAK)
                            });
                        }
                    }

                    (UIS_TOKEN_OUT, 3) => {
                        if int_st.uis_tog_ok().bit_is_set() {
                            // Discards out-of-sync packets.
                            unsafe {
                                usb.uep3_ctrl__uh_tx_ctrl().modify(|r, w| {
                                    w.uep_r_tog().bit(r.uep_r_tog().bit() ^ true)
                                });
                            }
                            len = usb.rx_len().read().bits();
                            DevEP3_OUT_Deal(len);
                        }
                    }

                    (UIS_TOKEN_IN, 3) => {
                        unsafe {
                            usb.uep3_ctrl__uh_tx_ctrl().modify(|r, w| {
                                w.uep_t_tog_rb_uh_t_tog().bit(r.uep_t_tog_rb_uh_t_tog().bit() ^ true)
                            });
                        }
                        unsafe {
                            usb.uep3_ctrl__uh_tx_ctrl().modify(|r, w| {
                                w.bits((r.bits() & !MASK_UEP_T_RES) | UEP_T_RES_NAK)
                            });
                        }
                    }

                    (UIS_TOKEN_OUT, 4) => {
                        if int_st.uis_tog_ok().bit_is_set() {
                            // Discards out-of-sync packets.
                            unsafe {
                                usb.uep4_ctrl().modify(|r, w| {
                                    w.uep_r_tog().bit(r.uep_r_tog().bit() ^ true)
                                });
                            }
                            len = usb.rx_len().read().bits();
                            DevEP4_OUT_Deal(len);
                        }
                    }

                    (UIS_TOKEN_IN, 4) => {
                        unsafe {
                            usb.uep4_ctrl().modify(|r, w| {
                                w.uep_t_tog().bit(r.uep_t_tog().bit() ^ true)
                            });
                        }
                        unsafe {
                            usb.uep4_ctrl().modify(|r, w| {
                                w.bits((r.bits() & !MASK_UEP_T_RES) | UEP_T_RES_NAK)
                            });
                        }
                    }

                    _ => {}
                }

                unsafe {
                    usb.int_fg().write_with_zero(|w| w.uif_transfer().set_bit());
                }
            }

            // Handles setup packets.
            if int_st.uis_setup_act().bit_is_set() {
                unsafe {
                    usb.uep0_ctrl().write_with_zero(|w| {
                        w.uep_r_tog().set_bit();
                        w.uep_t_tog().set_bit();
                        w.bits(UEP_R_RES_ACK | UEP_T_RES_NAK)
                    });
                }

                // Parses setup packet from endpoint buffer.
                let ep0 = unsafe { EP0_Databuf.as_slice() };
                let setup = SetupPacket::from_bytes(ep0);
                unsafe { SetupReqLen.set(setup.length) };
                unsafe { SetupReqCode.set(setup.request) };
                chtype = setup.request_type;

                len = 0;
                errflag = 0;

                // Handles non-standard requests.
                // Covers class and vendor requests.
                if !setup.is_standard() {
                    if (setup.request_type & proto::USB_REQ_TYP_VENDOR) != 0 {
                        // Handles manufacturer requests.
                    } else if (setup.request_type & proto::USB_REQ_TYP_CLASS) != 0 {
                        let req_code = unsafe { *SetupReqCode.get() };
                        match req_code {
                            x if x == proto::DEF_USB_SET_IDLE => {
                                // Sets idle time for HID input reports.
                                unsafe { HID_STATE.get_mut() }
                                    .set_idle(setup.index as usize, (setup.value >> 8) as u8);
                            }

                            x if x == proto::DEF_USB_SET_REPORT => {
                                // Handles HID report from host.
                            }

                            x if x == proto::DEF_USB_SET_PROTOCOL => {
                                // Sets HID protocol from host.
                                unsafe { HID_STATE.get_mut() }
                                    .set_protocol(setup.index as usize, setup.value as u8);
                            }

                            x if x == proto::DEF_USB_GET_IDLE => {
                                // Returns HID idle value to host.
                                let idle = unsafe { HID_STATE.get() }.get_idle(setup.index as usize);
                                let ep0 = unsafe { EP0_Databuf.as_mut_slice() };
                                ep0[0] = idle;
                                len = 1;
                            }

                            x if x == proto::DEF_USB_GET_PROTOCOL => {
                                // Returns HID protocol value to host.
                                let protocol =
                                    unsafe { HID_STATE.get() }.get_protocol(setup.index as usize);
                                let ep0 = unsafe { EP0_Databuf.as_mut_slice() };
                                ep0[0] = protocol;
                                len = 1;
                            }

                            _ => {
                                errflag = 0xFF;
                            }
                        }
                    }
                } else {
                    let req_code = unsafe { *SetupReqCode.get() };
                    match req_code {
                        x if x == proto::USB_GET_DESCRIPTOR => {
                            match proto::resolve_descriptor(
                                setup.descriptor_type(),
                                setup.descriptor_index(),
                                setup.index,
                            ) {
                                Some(resolved) => {
                                    unsafe { pDescr.set(resolved.data) };
                                    len = resolved.len;
                                    if resolved.marks_ready {
                                        Ready.store(1, Ordering::Relaxed);
                                    }
                                }
                                None => {
                                    // Rejects unsupported descriptors.
                                    errflag = 0xff;
                                }
                            }

                            if errflag != 0xff {
                                let req_len = unsafe { *SetupReqLen.get() };
                                let clamped =
                                    proto::clamp_to_descriptor(req_len, len as u16);
                                unsafe { SetupReqLen.set(clamped) };
                                len = proto::ep0_chunk_len(clamped, board_mod::EP0_SIZE);
                                let descr = unsafe { *pDescr.get() };
                                let chunk = &descr[..len as usize];
                                unsafe { EP0_Databuf.copy_from_slice(chunk) };
                                let rest = &descr[len as usize..];
                                unsafe { pDescr.set(rest) };
                            }
                        }

                        x if x == proto::USB_SET_ADDRESS => {
                            unsafe { SetupReqLen.set(setup.value & 0xff) };
                        }

                        x if x == proto::USB_GET_CONFIGURATION => {
                            let config = DevConfig.load(Ordering::Relaxed);
                            let ep0 = unsafe { EP0_Databuf.as_mut_slice() };
                            ep0[0] = config;
                            let req_len = unsafe { *SetupReqLen.get() };
                            if req_len > 1 {
                                unsafe { SetupReqLen.set(1) };
                            }
                        }

                        x if x == proto::USB_SET_CONFIGURATION => {
                            DevConfig.store(setup.value as u8 & 0xff, Ordering::Relaxed);
                        }

                        x if x == proto::USB_CLEAR_FEATURE => {
                            if (setup.request_type & proto::USB_REQ_RECIP_MASK)
                                == proto::USB_REQ_RECIP_ENDP
                            {
                                // Handles endpoint recipients.
                                match (setup.index) & 0xff {
                                    0x83 => {
                                        unsafe {
                                            usb.uep3_ctrl__uh_tx_ctrl().modify(|r, w| {
                                                w.bits(r.bits() & !(RB_UEP_T_TOG | MASK_UEP_T_RES) | UEP_T_RES_NAK)
                                            });
                                        }
                                    }
                                    0x03 => {
                                        unsafe {
                                            usb.uep3_ctrl__uh_tx_ctrl().modify(|r, w| {
                                                w.bits(r.bits() & !(RB_UEP_R_TOG | MASK_UEP_R_RES) | UEP_R_RES_ACK)
                                            });
                                        }
                                    }
                                    0x82 => {
                                        unsafe {
                                            usb.uep2_ctrl_r8_uh_rx_ctrl().modify(|r, w| {
                                                w.bits(r.bits() & !(RB_UEP_T_TOG | MASK_UEP_T_RES) | UEP_T_RES_NAK)
                                            });
                                        }
                                    }
                                    0x02 => {
                                        unsafe {
                                            usb.uep2_ctrl_r8_uh_rx_ctrl().modify(|r, w| {
                                                w.bits(r.bits() & !(RB_UEP_R_TOG | MASK_UEP_R_RES) | UEP_R_RES_ACK)
                                            });
                                        }
                                    }
                                    0x81 => {
                                        unsafe {
                                            usb.uep1_ctrl__uh_setup().modify(|r, w| {
                                                w.bits(r.bits() & !(RB_UEP_T_TOG | MASK_UEP_T_RES) | UEP_T_RES_NAK)
                                            });
                                        }
                                    }
                                    0x01 => {
                                        unsafe {
                                            usb.uep1_ctrl__uh_setup().modify(|r, w| {
                                                w.bits(r.bits() & !(RB_UEP_R_TOG | MASK_UEP_R_RES) | UEP_R_RES_ACK)
                                            });
                                        }
                                    }
                                    _ => {
                                        // Rejects unsupported endpoints.
                                        errflag = 0xFF;
                                    }
                                }
                            } else if (setup.request_type & proto::USB_REQ_RECIP_MASK)
                                == proto::USB_REQ_RECIP_DEVICE
                            {
                                if setup.value == 1 {
                                    USB_SleepStatus.fetch_and(!0x01, Ordering::Relaxed);
                                }
                            } else {
                                errflag = 0xFF;
                            }
                        }

                        x if x == proto::USB_SET_FEATURE => {
                            if (setup.request_type & proto::USB_REQ_RECIP_MASK)
                                == proto::USB_REQ_RECIP_ENDP
                            {
                                // Handles endpoint recipients.
                                match setup.index {
                                    0x83 => {
                                        unsafe {
                                            usb.uep3_ctrl__uh_tx_ctrl().modify(|r, w| {
                                                w.bits(r.bits() & !(RB_UEP_T_TOG | MASK_UEP_T_RES) | UEP_T_RES_STALL)
                                            });
                                        }
                                    }
                                    0x03 => {
                                        unsafe {
                                            usb.uep3_ctrl__uh_tx_ctrl().modify(|r, w| {
                                                w.bits(r.bits() & !(RB_UEP_R_TOG | MASK_UEP_R_RES) | UEP_R_RES_STALL)
                                            });
                                        }
                                    }
                                    0x82 => {
                                        unsafe {
                                            usb.uep2_ctrl_r8_uh_rx_ctrl().modify(|r, w| {
                                                w.bits(r.bits() & !(RB_UEP_T_TOG | MASK_UEP_T_RES) | UEP_T_RES_STALL)
                                            });
                                        }
                                    }
                                    0x02 => {
                                        unsafe {
                                            usb.uep2_ctrl_r8_uh_rx_ctrl().modify(|r, w| {
                                                w.bits(r.bits() & !(RB_UEP_R_TOG | MASK_UEP_R_RES) | UEP_R_RES_STALL)
                                            });
                                        }
                                    }
                                    0x81 => {
                                        unsafe {
                                            usb.uep1_ctrl__uh_setup().modify(|r, w| {
                                                w.bits(r.bits() & !(RB_UEP_T_TOG | MASK_UEP_T_RES) | UEP_T_RES_STALL)
                                            });
                                        }
                                    }
                                    0x01 => {
                                        unsafe {
                                            usb.uep1_ctrl__uh_setup().modify(|r, w| {
                                                w.bits(r.bits() & !(RB_UEP_R_TOG | MASK_UEP_R_RES) | UEP_R_RES_STALL)
                                            });
                                        }
                                    }
                                    _ => {
                                        // Rejects unsupported endpoints.
                                        errflag = 0xFF;
                                    }
                                }
                            } else if (setup.request_type & proto::USB_REQ_RECIP_MASK)
                                == proto::USB_REQ_RECIP_DEVICE
                            {
                                if setup.value == 1 {
                                    // Sets sleep status.
                                    USB_SleepStatus.fetch_or(0x01, Ordering::Relaxed);
                                }
                            } else {
                                errflag = 0xFF;
                            }
                        }

                        x if x == proto::USB_GET_INTERFACE => {
                            let ep0 = unsafe { EP0_Databuf.as_mut_slice() };
                            ep0[0] = 0x00;
                            let req_len = unsafe { *SetupReqLen.get() };
                            if req_len > 1 {
                                unsafe { SetupReqLen.set(1) };
                            }
                        }

                        x if x == proto::USB_SET_INTERFACE => {}

                        x if x == proto::USB_GET_STATUS => {
                            if (setup.request_type & proto::USB_REQ_RECIP_MASK)
                                == proto::USB_REQ_RECIP_ENDP
                            {
                                // Handles endpoint recipients.
                                let ep0 = unsafe { EP0_Databuf.as_mut_slice() };
                                ep0[0] = 0x00;
                                match setup.index {
                                    0x83 => {
                                        if (usb.uep3_ctrl__uh_tx_ctrl().read().bits() & (RB_UEP_T_TOG | MASK_UEP_T_RES)) == UEP_T_RES_STALL {
                                            ep0[0] = 0x01;
                                        }
                                    }

                                    0x03 => {
                                        if (usb.uep3_ctrl__uh_tx_ctrl().read().bits() & (RB_UEP_R_TOG | MASK_UEP_R_RES)) == UEP_R_RES_STALL {
                                            ep0[0] = 0x01;
                                        }
                                    }

                                    0x82 => {
                                        if (usb.uep2_ctrl_r8_uh_rx_ctrl().read().bits() & (RB_UEP_T_TOG | MASK_UEP_T_RES)) == UEP_T_RES_STALL {
                                            ep0[0] = 0x01;
                                        }
                                    }

                                    0x02 => {
                                        if (usb.uep2_ctrl_r8_uh_rx_ctrl().read().bits() & (RB_UEP_R_TOG | MASK_UEP_R_RES)) == UEP_R_RES_STALL {
                                            ep0[0] = 0x01;
                                        }
                                    }

                                    0x81 => {
                                        if (usb.uep1_ctrl__uh_setup().read().bits() & (RB_UEP_T_TOG | MASK_UEP_T_RES)) == UEP_T_RES_STALL {
                                            ep0[0] = 0x01;
                                        }
                                    }

                                    0x01 => {
                                        if (usb.uep1_ctrl__uh_setup().read().bits() & (RB_UEP_R_TOG | MASK_UEP_R_RES)) == UEP_R_RES_STALL {
                                            ep0[0] = 0x01;
                                        }
                                    }

                                    _ => {}
                                }
                            } else if (setup.request_type & proto::USB_REQ_RECIP_MASK)
                                == proto::USB_REQ_RECIP_DEVICE
                            {
                                let sleep = USB_SleepStatus.load(Ordering::Relaxed);
                                let ep0 = unsafe { EP0_Databuf.as_mut_slice() };
                                ep0[0] = 0x00;
                                if sleep > 0 {
                                    ep0[0] = 0x02;
                                } else {
                                    ep0[0] = 0x00;
                                }
                            }

                            let ep0 = unsafe { EP0_Databuf.as_mut_slice() };
                            ep0[1] = 0;

                            let req_len = unsafe { *SetupReqLen.get() };
                            if req_len >= 2 {
                                unsafe { SetupReqLen.set(2) };
                            }
                        }

                        _ => {
                            errflag = 0xff;
                        }
                    }
                }

                // Handles errors and unsupported requests.
                if errflag == 0xff {
                    // Stalls the endpoint.
                    unsafe {
                        usb.uep0_ctrl().write_with_zero(|w| {
                            w.bits(UEP_R_RES_STALL | UEP_T_RES_STALL);
                            w.uep_r_tog().set_bit();
                            w.uep_t_tog().set_bit()
                        });
                    }
                } else {
                    // Handles upload direction.
                    if (chtype & 0x80) > 0 {
                        let req_len = unsafe { *SetupReqLen.get() };
                        len = proto::ep0_chunk_len(req_len, board_mod::EP0_SIZE);
                        unsafe { *SetupReqLen.get_mut() -= len as u16 };
                    } else {
                        // Handles download direction.
                        len = 0;
                    }
                    unsafe {
                        usb.uep0_t_len().write(|w| w.bits(len));
                    }
                    unsafe {
                        usb.uep0_ctrl().write_with_zero(|w| {
                            w.bits(UEP_R_RES_ACK | UEP_T_RES_ACK);
                            w.uep_r_tog().set_bit();
                            w.uep_t_tog().set_bit()
                        });
                    }
                }

                unsafe {
                    usb.int_fg().write_with_zero(|w| w.uif_transfer().set_bit());
                }
            }
        } else if int_fg.uif_bus_rst__uif_detect().bit_is_set() {
            unsafe {
                usb.dev_ad().write(|w| w.bits(0));
            }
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
            unsafe {
                usb.int_fg().write_with_zero(|w| w.uif_bus_rst__uif_detect().set_bit());
            }
        } else if int_fg.uif_suspend().bit_is_set() {
            if usb.mis_st().read().ums_suspend().bit_is_set() {
                // Handles suspend state.
            } else {
                // Handles wake state.
            }
            unsafe {
                usb.int_fg().write_with_zero(|w| w.uif_suspend().set_bit());
            }
        } else {
            unsafe {
                usb.int_fg().write_with_zero(|w| w.bits(intflag) );
            }
        }
}

// Sends a mouse report.
// Updates button state and triggers endpoint two.
fn DevHIDMouseReport(mouse: u8) {
    unsafe { HIDMouse.get_mut() }.set_buttons(mouse);
    let report = unsafe { *HIDMouse.get() };
    let bytes = report.as_bytes();
    let ep2 = unsafe { EP2_Databuf.as_mut_slice() };
    ep2[64..64 + bytes.len()].copy_from_slice(bytes);
    DevEP2_IN_Deal(bytes.len() as u8);
}

// Sends a keyboard report.
// Updates key code and triggers endpoint one.
fn DevHIDKeyReport(key: u8) {
    unsafe { HIDKey.get_mut() }.set_key(key);
    let report = unsafe { *HIDKey.get() };
    let bytes = report.as_bytes();
    let ep1 = unsafe { EP1_Databuf.as_mut_slice() };
    ep1[64..64 + bytes.len()].copy_from_slice(bytes);
    DevEP1_IN_Deal(bytes.len() as u8);
}

// C: DevWakeup
fn DevWakeup() {
    let sys = unsafe { hal::pac::SYS::steal() };
    let usb = unsafe { peripherals::USB::steal() };
    unsafe {
        sys.pin_analog_ie().modify(|_, w| w.pin_usb_dp_pu().clear_bit());
    }
    unsafe {
        usb.udev_ctrl__uhost_ctrl().modify(|_, w| w.ud_low_speed__uh_low_speed().set_bit());
    }
    hal::delay_ms(2);
    unsafe {
        usb.udev_ctrl__uhost_ctrl().modify(|_, w| w.ud_low_speed__uh_low_speed().clear_bit());
    }
    unsafe {
        sys.pin_analog_ie().modify(|_, w| w.pin_usb_dp_pu().set_bit());
    }
}

// C: DebugInit (GPIO PA8/PA9 + UART1 via the HAL)
fn DebugInit() {
    let uart1 = unsafe { peripherals::UART1::steal() };
    let pa8 = unsafe { peripherals::PA8::steal() };
    let pa9 = unsafe { peripherals::PA9::steal() };
    let uart = Uart::new(uart1, pa9, pa8, Default::default()).unwrap();
    let (tx, _rx) = uart.split();

    critical_section::with(|cs| {
        G_SERIAL.replace(cs, Some(tx));
    });
}

// Sends endpoint one in data.
// Writes length and arms ACK.
fn DevEP1_IN_Deal(l: u8) {
    let usb = unsafe { peripherals::USB::steal() };
    unsafe {
        usb.uep1_t_len().write(|w| w.bits(l));
    }
    unsafe {
        usb.uep1_ctrl__uh_setup().modify(|r, w| {
            w.bits((r.bits() & !MASK_UEP_T_RES) | UEP_T_RES_ACK)
        });
    }
}

// Sends endpoint two in data.
// Writes length and arms ACK.
fn DevEP2_IN_Deal(l: u8) {
    let usb = unsafe { peripherals::USB::steal() };
    unsafe {
        usb.uep2_t_len_r8_uh_ep_pid().write(|w| w.bits(l));
    }
    unsafe {
        usb.uep2_ctrl_r8_uh_rx_ctrl().modify(|r, w| {
            w.bits((r.bits() & !MASK_UEP_T_RES) | UEP_T_RES_ACK)
        });
    }
}

// Sends endpoint three in data.
// Writes length and arms ACK.
fn DevEP3_IN_Deal(l: u8) {
    let usb = unsafe { peripherals::USB::steal() };
    unsafe {
        usb.uep3_t_len__uh_tx_len().write(|w| w.bits(l));
    }
    unsafe {
        usb.uep3_ctrl__uh_tx_ctrl().modify(|r, w| {
            w.bits((r.bits() & !MASK_UEP_T_RES) | UEP_T_RES_ACK)
        });
    }
}

// Sends endpoint four in data.
// Writes length and arms ACK.
fn DevEP4_IN_Deal(l: u8) {
    let usb = unsafe { peripherals::USB::steal() };
    unsafe {
        usb.uep4_t_len().write(|w| w.bits(l));
    }
    unsafe {
        usb.uep4_ctrl().modify(|r, w| {
            w.bits((r.bits() & !MASK_UEP_T_RES) | UEP_T_RES_ACK)
        });
    }
}

// C: DevEP1_OUT_Deal
fn DevEP1_OUT_Deal(l: u8) {
    let len = l as usize;
    let buf = unsafe { EP1_Databuf.as_mut_slice() };
    let (out, rest) = buf.split_at_mut(64);
    hid_mod::invert_echo(&mut rest[..len], &out[..len]);
    DevEP1_IN_Deal(l);
}

// C: DevEP2_OUT_Deal
fn DevEP2_OUT_Deal(l: u8) {
    let len = l as usize;
    let buf = unsafe { EP2_Databuf.as_mut_slice() };
    let (out, rest) = buf.split_at_mut(64);
    hid_mod::invert_echo(&mut rest[..len], &out[..len]);
    DevEP2_IN_Deal(l);
}

// C: DevEP3_OUT_Deal
fn DevEP3_OUT_Deal(l: u8) {
    let len = l as usize;
    let buf = unsafe { EP3_Databuf.as_mut_slice() };
    let (out, rest) = buf.split_at_mut(64);
    hid_mod::invert_echo(&mut rest[..len], &out[..len]);
    DevEP3_IN_Deal(l);
}

// C: DevEP4_OUT_Deal
fn DevEP4_OUT_Deal(l: u8) {
    // C: pEP4_OUT_DataBuf = pEP0_RAM_Addr + 64, pEP4_IN_DataBuf = pEP0_RAM_Addr + 128
    let len = l as usize;
    let buf = unsafe { EP0_Databuf.as_mut_slice() };
    let (head, tail) = buf.split_at_mut(128);
    hid_mod::invert_echo(&mut tail[..len], &head[64..64 + len]);
    DevEP4_IN_Deal(l);
}

#[qingke_rt::entry]
#[highcode]
fn main() -> ! {
    let mut config = hal::Config::default();
    config.clock.use_pll_60mhz();
    let p = hal::init(config);
    let _ = p;
    DebugInit();

    println!("\r\n\r\nUSB HID Composite. Start:\r");

    USB_DeviceInit();

    println!("DeviceInit\r");

    // Enables USB interrupts.
    unsafe { qingke::pfic::enable_interrupt(hal::pac::Interrupt::USB as u8) };

    loop {
        hal::delay_ms(1000);
        // Clicks the left mouse button.
        DevHIDMouseReport(0x01);
        hal::delay_ms(100);
        DevHIDMouseReport(0x00);
        hal::delay_ms(200);

        // Types the keys for wch.
        hal::delay_ms(1000);
        DevHIDKeyReport(0x1A);
        hal::delay_ms(100);
        DevHIDKeyReport(0x00);
        hal::delay_ms(200);
        DevHIDKeyReport(0x06);
        hal::delay_ms(100);
        DevHIDKeyReport(0x00);
        hal::delay_ms(200);
        DevHIDKeyReport(0x0B);
        hal::delay_ms(100);
        DevHIDKeyReport(0x00);
    }
}

#[qingke_rt::interrupt]
#[highcode]
fn USB() {
    USB_DevTransProcess();
}

#[panic_handler]
fn panic(info: &core::panic::PanicInfo) -> ! {
    use core::fmt::Write;

    let pa8 = unsafe { peripherals::PA8::steal() };
    let pa9 = unsafe { peripherals::PA9::steal() };
    let uart1 = unsafe { peripherals::UART1::steal() };
    let mut serial = Uart::new(uart1, pa9, pa8, Default::default()).unwrap();

    let _ = writeln!(&mut serial, "\r\n\r\n\r\n{}", info);

    loop {}
}
