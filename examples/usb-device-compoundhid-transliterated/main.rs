// Transliteration of the USB Device CompoundDev example.
// Source is the CH583 EVT examples.
// The transliteration stays close to the C code.
// It does not prioritise idiomatic Rust.

#![no_std]
#![no_main]

mod board;
mod hid;
mod usb_proto;

use core::cell::RefCell;
use core::ptr::addr_of;
use critical_section::Mutex;

use ch58x_hal as hal;
use hal::peripherals;
use hal::uart::{Uart, UartTx};
use qingke_rt::highcode;

use crate::board as board_mod;
use crate::hid as hid_mod;
use crate::usb_proto as proto;
use crate::usb_proto::SetupPacket;

static G_SERIAL: Mutex<RefCell<Option<UartTx<peripherals::UART1>>>> = Mutex::new(RefCell::new(None));

// Device state for configuration and control transfers.
// Holds address, ready flag, setup code, remaining length, descriptor slice, and sleep status.
static mut DevConfig: u8 = 0;
static mut Ready: u8 = 0;
static mut SetupReqCode: u8 = 0;
static mut SetupReqLen: u16 = 0;
static mut pDescr: &[u8] = &[];
static mut USB_SleepStatus: u8 = 0x00;

// HID state for idle and protocol values.
// Index matches the interface number.
static mut HID_STATE: proto::HidInterfaceState = proto::HidInterfaceState::new();

// Mouse and keyboard reports.
// Hold the current HID input bytes.
static mut HIDMouse: hid_mod::MouseReport = hid_mod::MouseReport::new();
static mut HIDKey: hid_mod::KeyboardReport = hid_mod::KeyboardReport::new();

// Endpoint buffer with four-byte alignment.
// Backs USB DMA transfers.
#[repr(C, align(4))]
struct EPBuffer<const N: usize>([u8; N]);

// Endpoint zero buffers for out, in, and setup.
// Each section holds sixty-four bytes.
static mut EP0_Databuf: EPBuffer<{ 64 + 64 + 64 }> = EPBuffer([0; 64 + 64 + 64]);
// Endpoint one buffers for out and in.
// Each section holds sixty-four bytes.
static mut EP1_Databuf: EPBuffer<{ 64 + 64 }> = EPBuffer([0; 64 + 64]);
// Endpoint two buffers for out and in.
// Each section holds sixty-four bytes.
static mut EP2_Databuf: EPBuffer<{ 64 + 64 }> = EPBuffer([0; 64 + 64]);
// Endpoint three buffers for out and in.
// Each section holds sixty-four bytes.
static mut EP3_Databuf: EPBuffer<{ 64 + 64 }> = EPBuffer([0; 64 + 64]);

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
    unsafe {
        let usb = peripherals::USB::steal();

        // Sets mode and clears control bits.
        usb.ctrl().write_with_zero(|w| w.bits(0x00));

        // Enables endpoints four and one.
        usb.uep4_1_mod().write_with_zero(|w| {
            w.uep4_rx_en().set_bit();
            w.uep4_tx_en().set_bit();
            w.uep1_rx_en().set_bit();
            w.uep1_tx_en().set_bit()
        });
        // Enables endpoints two and three.
        usb.uep2_3_mod__uh_ep_mod().write_with_zero(|w| {
            w.uep2_rx_en__uh_ep_rx_en().set_bit();
            w.uep2_tx_en().set_bit();
            w.uep3_rx_en().set_bit();
            w.uep3_tx_en__uh_ep_tx_en().set_bit()
        });

        usb.uep0_dma().write_with_zero(|w| w.uep0_dma().bits((addr_of!(EP0_Databuf) as *const _ as u32) as u16));
        usb.uep1_dma().write_with_zero(|w| w.uep1_dma().bits((addr_of!(EP1_Databuf) as *const _ as u32) as u16));
        usb.uep2_dma__uh_rx_dma().write_with_zero(|w| w.uep2_dma().bits((addr_of!(EP2_Databuf) as *const _ as u32) as u16));
        usb.uep3_dma__uh_tx_dma().write_with_zero(|w| w.uep3_dma().bits((addr_of!(EP3_Databuf) as *const _ as u32) as u16));

        usb.uep0_ctrl().write_with_zero(|w| {
            w.bits(UEP_R_RES_ACK | UEP_T_RES_NAK)
        });
        usb.uep1_ctrl__uh_setup().write_with_zero(|w| {
            w.bits(UEP_R_RES_ACK | UEP_T_RES_NAK);
            w.uep_auto_tog().set_bit()
        });
        usb.uep2_ctrl_r8_uh_rx_ctrl().write_with_zero(|w| {
            w.bits(UEP_R_RES_ACK | UEP_T_RES_NAK);
            w.uep_auto_tog__uh_r_auto_tog().set_bit()
        });
        usb.uep3_ctrl__uh_tx_ctrl().write_with_zero(|w| {
            w.bits(UEP_R_RES_ACK | UEP_T_RES_NAK);
            w.uep_auto_tog_rb_uh_t_auto_tog().set_bit()
        });
        usb.uep4_ctrl().write_with_zero(|w| {
            w.bits(UEP_R_RES_ACK | UEP_T_RES_NAK)
        });

        usb.dev_ad().write_with_zero(|w| w.bits(0x00));

        // Starts the USB device and DMA.
        // Returns NAK until the interrupt flag clears.
        usb.ctrl().write_with_zero(|w| {
            w.uc_dev_pu_en().set_bit();
            w.uc_int_busy().set_bit();
            w.uc_dma_en().set_bit()
        });

        // Enables USB pin input and pull-up.
        let sys = hal::pac::SYS::steal();
        sys.pin_analog_ie().modify(|_, w| {
            w.pin_usb_ie().set_bit();
            w.pin_usb_dp_pu().set_bit()
        });

        // Clears interrupt flags.
        usb.int_fg().write_with_zero(|w| w.bits(0xFF));

        // Notes an SVD mismatch for the pull-down disable bit.
        // Datasheet marks the bit read-write.
        // SVD marks the bit read-only.
        usb.udev_ctrl__uhost_ctrl().write_with_zero(|w| {
            w.bits(RB_UD_PD_DIS);
            w.ud_port_en__uh_port_en().set_bit()
        });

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
    unsafe {
        let mut len: u8 = 0;
        let mut chtype: u8;
        let mut intflag: u8;
        let mut errflag: u8 = 0;

        let usb = peripherals::USB::steal();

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
                        match SetupReqCode as u8 {
                            x if x == proto::USB_GET_DESCRIPTOR => {
                                len = proto::ep0_chunk_len(SetupReqLen, board_mod::EP0_SIZE);
                                EP0_Databuf.0[..len as usize].copy_from_slice(&pDescr[..len as usize]);
                                SetupReqLen -= len as u16;
                                pDescr = &pDescr[len as usize..];
                                usb.uep0_t_len().write(|w| w.bits(len as u8));
                                usb.uep0_ctrl().modify(|r, w| {
                                    w.uep_t_tog().bit(true ^ r.uep_t_tog().bit())
                                });
                            }

                            x if x == proto::USB_SET_ADDRESS => {
                                usb.dev_ad().modify(|r, w| {
                                    w.bits(SetupReqLen as u8);
                                    w.uda_gp_bit().bit(r.uda_gp_bit().bit() & true)
                                });
                                usb.uep0_ctrl().write(|w| w.bits(UEP_R_RES_ACK | UEP_T_RES_NAK));
                            }

                            x if x == proto::USB_SET_FEATURE => {}

                            _ => {
                                // Completes the status stage.
                                // Sends a zero-length packet to end control transfer.
                                usb.uep0_t_len().write(|w| w.bits(0));
                                usb.uep0_ctrl().write(|w| w.bits(UEP_R_RES_ACK | UEP_T_RES_NAK));
                            }
                        }
                    }

                    (UIS_TOKEN_OUT, 0) => {
                        len = usb.rx_len().read().bits();
                        if SetupReqCode == 0x09 {
                            println!("[{}] Num Lock\r", if EP0_Databuf.0[0] & (1 << 0) != 0 { "*" } else { " " });
                            println!("[{}] Caps Lock\r", if EP0_Databuf.0[0] & (1 << 1) != 0 { "*" } else { " " });
                            println!("[{}] Scroll Lock\r\n", if EP0_Databuf.0[0] & (1 << 2) != 0 { "*" } else { " " });
                        }
                    }

                    (UIS_TOKEN_OUT, 1) => {
                        if int_st.uis_tog_ok().bit_is_set() {
                            // Discards out-of-sync packets.
                            usb.uep1_ctrl__uh_setup().modify(|r, w| {
                                w.uep_r_tog__uh_pre_pid_en().bit(r.uep_r_tog__uh_pre_pid_en().bit() ^ true)
                            });
                            len = usb.rx_len().read().bits();
                            DevEP1_OUT_Deal(len);
                        }
                    }

                    (UIS_TOKEN_IN, 1) => {
                        usb.uep1_ctrl__uh_setup().modify(|r, w| {
                            w.uep_t_tog__uh_sof_en().bit(r.uep_t_tog__uh_sof_en().bit() ^ true)
                        });
                        usb.uep1_ctrl__uh_setup().modify(|r, w| {
                            w.bits((r.bits() & !MASK_UEP_T_RES) | UEP_T_RES_NAK)
                        });
                    }

                    (UIS_TOKEN_OUT, 2) => {
                        if int_st.uis_tog_ok().bit_is_set() {
                            // Discards out-of-sync packets.
                            usb.uep2_ctrl_r8_uh_rx_ctrl().modify(|r, w| {
                                w.uep_r_tog__uh_r_tog().bit(r.uep_r_tog__uh_r_tog().bit() ^ true)
                            });
                            len = usb.rx_len().read().bits();
                            DevEP2_OUT_Deal(len);
                        }
                    }

                    (UIS_TOKEN_IN, 2) => {
                        usb.uep2_ctrl_r8_uh_rx_ctrl().modify(|r, w| {
                            w.uep_t_tog().bit(r.uep_t_tog().bit() ^ true)
                        });
                        usb.uep2_ctrl_r8_uh_rx_ctrl().modify(|r, w| {
                            w.bits((r.bits() & !MASK_UEP_T_RES) | UEP_T_RES_NAK)
                        });
                    }

                    (UIS_TOKEN_OUT, 3) => {
                        if int_st.uis_tog_ok().bit_is_set() {
                            // Discards out-of-sync packets.
                            usb.uep3_ctrl__uh_tx_ctrl().modify(|r, w| {
                                w.uep_r_tog().bit(r.uep_r_tog().bit() ^ true)
                            });
                            len = usb.rx_len().read().bits();
                            DevEP3_OUT_Deal(len);
                        }
                    }

                    (UIS_TOKEN_IN, 3) => {
                        usb.uep3_ctrl__uh_tx_ctrl().modify(|r, w| {
                            w.uep_t_tog_rb_uh_t_tog().bit(r.uep_t_tog_rb_uh_t_tog().bit() ^ true)
                        });
                        usb.uep3_ctrl__uh_tx_ctrl().modify(|r, w| {
                            w.bits((r.bits() & !MASK_UEP_T_RES) | UEP_T_RES_NAK)
                        });
                    }

                    (UIS_TOKEN_OUT, 4) => {
                        if int_st.uis_tog_ok().bit_is_set() {
                            // Discards out-of-sync packets.
                            usb.uep4_ctrl().modify(|r, w| {
                                w.uep_r_tog().bit(r.uep_r_tog().bit() ^ true)
                            });
                            len = usb.rx_len().read().bits();
                            DevEP4_OUT_Deal(len);
                        }
                    }

                    (UIS_TOKEN_IN, 4) => {
                        usb.uep4_ctrl().modify(|r, w| {
                            w.uep_t_tog().bit(r.uep_t_tog().bit() ^ true)
                        });
                        usb.uep4_ctrl().modify(|r, w| {
                            w.bits((r.bits() & !MASK_UEP_T_RES) | UEP_T_RES_NAK)
                        });
                    }

                    _ => {}
                }

                usb.int_fg().write_with_zero(|w| w.uif_transfer().set_bit());
            }

            // Handles setup packets.
            if int_st.uis_setup_act().bit_is_set() {
                usb.uep0_ctrl().write_with_zero(|w| {
                    w.uep_r_tog().set_bit();
                    w.uep_t_tog().set_bit();
                    w.bits(UEP_R_RES_ACK | UEP_T_RES_NAK)
                });

                // Parses setup packet from endpoint buffer.
                let setup = SetupPacket::from_bytes(&EP0_Databuf.0);
                SetupReqLen = setup.length;
                SetupReqCode = setup.request;
                chtype = setup.request_type;

                len = 0;
                errflag = 0;

                // Handles non-standard requests.
                // Covers class and vendor requests.
                if !setup.is_standard() {
                    if (setup.request_type & proto::USB_REQ_TYP_VENDOR) != 0 {
                        // Handles manufacturer requests.
                    } else if (setup.request_type & proto::USB_REQ_TYP_CLASS) != 0 {
                        match SetupReqCode {
                            x if x == proto::DEF_USB_SET_IDLE => {
                                // Sets idle time for HID input reports.
                                HID_STATE.set_idle(setup.index as usize, (setup.value >> 8) as u8);
                            }

                            x if x == proto::DEF_USB_SET_REPORT => {
                                // Handles HID report from host.
                            }

                            x if x == proto::DEF_USB_SET_PROTOCOL => {
                                // Sets HID protocol from host.
                                HID_STATE.set_protocol(setup.index as usize, setup.value as u8);
                            }

                            x if x == proto::DEF_USB_GET_IDLE => {
                                // Returns HID idle value to host.
                                EP0_Databuf.0[0] = HID_STATE.get_idle(setup.index as usize);
                                len = 1;
                            }

                            x if x == proto::DEF_USB_GET_PROTOCOL => {
                                // Returns HID protocol value to host.
                                EP0_Databuf.0[0] = HID_STATE.get_protocol(setup.index as usize);
                                len = 1;
                            }

                            _ => {
                                errflag = 0xFF;
                            }
                        }
                    }
                } else {
                    match SetupReqCode {
                        x if x == proto::USB_GET_DESCRIPTOR => {
                            match proto::resolve_descriptor(
                                setup.descriptor_type(),
                                setup.descriptor_index(),
                                setup.index,
                            ) {
                                Some(resolved) => {
                                    pDescr = resolved.data;
                                    len = resolved.len;
                                    if resolved.marks_ready {
                                        Ready = 1;
                                    }
                                }
                                None => {
                                    // Rejects unsupported descriptors.
                                    errflag = 0xff;
                                }
                            }

                            if errflag != 0xff {
                                SetupReqLen =
                                    proto::clamp_to_descriptor(SetupReqLen, len as u16);
                                len = proto::ep0_chunk_len(SetupReqLen, board_mod::EP0_SIZE);
                                EP0_Databuf.0[..len as usize]
                                    .copy_from_slice(&pDescr[..len as usize]);
                                pDescr = &pDescr[len as usize..];
                            }
                        }

                        x if x == proto::USB_SET_ADDRESS => {
                            SetupReqLen = setup.value & 0xff;
                        }

                        x if x == proto::USB_GET_CONFIGURATION => {
                            EP0_Databuf.0[0] = DevConfig;
                            if SetupReqLen > 1 {
                                SetupReqLen = 1;
                            }
                        }

                        x if x == proto::USB_SET_CONFIGURATION => {
                            DevConfig = setup.value as u8 & 0xff;
                        }

                        x if x == proto::USB_CLEAR_FEATURE => {
                            if (setup.request_type & proto::USB_REQ_RECIP_MASK)
                                == proto::USB_REQ_RECIP_ENDP
                            {
                                // Handles endpoint recipients.
                                match (setup.index) & 0xff {
                                    0x83 => {
                                        usb.uep3_ctrl__uh_tx_ctrl().modify(|r, w| {
                                            w.bits(r.bits() & !(RB_UEP_T_TOG | MASK_UEP_T_RES) | UEP_T_RES_NAK)
                                        });
                                    }
                                    0x03 => {
                                        usb.uep3_ctrl__uh_tx_ctrl().modify(|r, w| {
                                            w.bits(r.bits() & !(RB_UEP_R_TOG | MASK_UEP_R_RES) | UEP_R_RES_ACK)
                                        });
                                    }
                                    0x82 => {
                                        usb.uep2_ctrl_r8_uh_rx_ctrl().modify(|r, w| {
                                            w.bits(r.bits() & !(RB_UEP_T_TOG | MASK_UEP_T_RES) | UEP_T_RES_NAK)
                                        });
                                    }
                                    0x02 => {
                                        usb.uep2_ctrl_r8_uh_rx_ctrl().modify(|r, w| {
                                            w.bits(r.bits() & !(RB_UEP_R_TOG | MASK_UEP_R_RES) | UEP_R_RES_ACK)
                                        });
                                    }
                                    0x81 => {
                                        usb.uep1_ctrl__uh_setup().modify(|r, w| {
                                            w.bits(r.bits() & !(RB_UEP_T_TOG | MASK_UEP_T_RES) | UEP_T_RES_NAK)
                                        });
                                    }
                                    0x01 => {
                                        usb.uep1_ctrl__uh_setup().modify(|r, w| {
                                            w.bits(r.bits() & !(RB_UEP_R_TOG | MASK_UEP_R_RES) | UEP_R_RES_ACK)
                                        });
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
                                    USB_SleepStatus &= !0x01;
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
                                        usb.uep3_ctrl__uh_tx_ctrl().modify(|r, w| {
                                            w.bits(r.bits() & !(RB_UEP_T_TOG | MASK_UEP_T_RES) | UEP_T_RES_STALL)
                                        });
                                    }
                                    0x03 => {
                                        usb.uep3_ctrl__uh_tx_ctrl().modify(|r, w| {
                                            w.bits(r.bits() & !(RB_UEP_R_TOG | MASK_UEP_R_RES) | UEP_R_RES_STALL)
                                        });
                                    }
                                    0x82 => {
                                        usb.uep2_ctrl_r8_uh_rx_ctrl().modify(|r, w| {
                                            w.bits(r.bits() & !(RB_UEP_T_TOG | MASK_UEP_T_RES) | UEP_T_RES_STALL)
                                        });
                                    }
                                    0x02 => {
                                        usb.uep2_ctrl_r8_uh_rx_ctrl().modify(|r, w| {
                                            w.bits(r.bits() & !(RB_UEP_R_TOG | MASK_UEP_R_RES) | UEP_R_RES_STALL)
                                        });
                                    }
                                    0x81 => {
                                        usb.uep1_ctrl__uh_setup().modify(|r, w| {
                                            w.bits(r.bits() & !(RB_UEP_T_TOG | MASK_UEP_T_RES) | UEP_T_RES_STALL)
                                        });
                                    }
                                    0x01 => {
                                        usb.uep1_ctrl__uh_setup().modify(|r, w| {
                                            w.bits(r.bits() & !(RB_UEP_R_TOG | MASK_UEP_R_RES) | UEP_R_RES_STALL)
                                        });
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
                                    USB_SleepStatus |= 0x01;
                                }
                            } else {
                                errflag = 0xFF;
                            }
                        }

                        x if x == proto::USB_GET_INTERFACE => {
                            EP0_Databuf.0[0] = 0x00;
                            if SetupReqLen > 1 {
                                SetupReqLen = 1;
                            }
                        }

                        x if x == proto::USB_SET_INTERFACE => {}

                        x if x == proto::USB_GET_STATUS => {
                            if (setup.request_type & proto::USB_REQ_RECIP_MASK)
                                == proto::USB_REQ_RECIP_ENDP
                            {
                                // Handles endpoint recipients.
                                EP0_Databuf.0[0] = 0x00;
                                match setup.index {
                                    0x83 => {
                                        if (usb.uep3_ctrl__uh_tx_ctrl().read().bits() & (RB_UEP_T_TOG | MASK_UEP_T_RES)) == UEP_T_RES_STALL {
                                            EP0_Databuf.0[0] = 0x01;
                                        }
                                    }

                                    0x03 => {
                                        if (usb.uep3_ctrl__uh_tx_ctrl().read().bits() & (RB_UEP_R_TOG | MASK_UEP_R_RES)) == UEP_R_RES_STALL {
                                            EP0_Databuf.0[0] = 0x01;
                                        }
                                    }

                                    0x82 => {
                                        if (usb.uep2_ctrl_r8_uh_rx_ctrl().read().bits() & (RB_UEP_T_TOG | MASK_UEP_T_RES)) == UEP_T_RES_STALL {
                                            EP0_Databuf.0[0] = 0x01;
                                        }
                                    }

                                    0x02 => {
                                        if (usb.uep2_ctrl_r8_uh_rx_ctrl().read().bits() & (RB_UEP_R_TOG | MASK_UEP_R_RES)) == UEP_R_RES_STALL {
                                            EP0_Databuf.0[0] = 0x01;
                                        }
                                    }

                                    0x81 => {
                                        if (usb.uep1_ctrl__uh_setup().read().bits() & (RB_UEP_T_TOG | MASK_UEP_T_RES)) == UEP_T_RES_STALL {
                                            EP0_Databuf.0[0] = 0x01;
                                        }
                                    }

                                    0x01 => {
                                        if (usb.uep1_ctrl__uh_setup().read().bits() & (RB_UEP_R_TOG | MASK_UEP_R_RES)) == UEP_R_RES_STALL {
                                            EP0_Databuf.0[0] = 0x01;
                                        }
                                    }

                                    _ => {}
                                }
                            } else if (setup.request_type & proto::USB_REQ_RECIP_MASK)
                                == proto::USB_REQ_RECIP_DEVICE
                            {
                                EP0_Databuf.0[0] = 0x00;
                                if USB_SleepStatus > 0 {
                                    EP0_Databuf.0[0] = 0x02;
                                } else {
                                    EP0_Databuf.0[0] = 0x00;
                                }
                            }

                            EP0_Databuf.0[1] = 0;

                            if SetupReqLen >= 2 {
                                SetupReqLen = 2;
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
                    usb.uep0_ctrl().write_with_zero(|w| {
                        w.bits(UEP_R_RES_STALL | UEP_T_RES_STALL);
                        w.uep_r_tog().set_bit();
                        w.uep_t_tog().set_bit()
                    });
                } else {
                    // Handles upload direction.
                    if (chtype & 0x80) > 0 {
                        len = proto::ep0_chunk_len(SetupReqLen, board_mod::EP0_SIZE);
                        SetupReqLen -= len as u16;
                    } else {
                        // Handles download direction.
                        len = 0;
                    }
                    usb.uep0_t_len().write(|w| w.bits(len));
                    usb.uep0_ctrl().write_with_zero(|w| {
                        w.bits(UEP_R_RES_ACK | UEP_T_RES_ACK);
                        w.uep_r_tog().set_bit();
                        w.uep_t_tog().set_bit()
                    });
                }

                usb.int_fg().write_with_zero(|w| w.uif_transfer().set_bit());
            }
        } else if int_fg.uif_bus_rst__uif_detect().bit_is_set() {
            usb.dev_ad().write(|w| w.bits(0));
            usb.uep0_ctrl().write_with_zero(|w| {
               w.bits(UEP_R_RES_ACK | UEP_T_RES_NAK)
            });
            usb.uep1_ctrl__uh_setup().write_with_zero(|w| {
                w.bits(UEP_R_RES_ACK | UEP_T_RES_NAK)
            });
            usb.uep2_ctrl_r8_uh_rx_ctrl().write_with_zero(|w| {
                w.bits(UEP_R_RES_ACK | UEP_T_RES_NAK)
            });
            usb.uep3_ctrl__uh_tx_ctrl().write_with_zero(|w| {
                w.bits(UEP_R_RES_ACK | UEP_T_RES_NAK)
            });
            usb.int_fg().write_with_zero(|w| w.uif_bus_rst__uif_detect().set_bit());
        } else if int_fg.uif_suspend().bit_is_set() {
            if usb.mis_st().read().ums_suspend().bit_is_set() {
                // Handles suspend state.
            } else {
                // Handles wake state.
            }
            usb.int_fg().write_with_zero(|w| w.uif_suspend().set_bit());
        } else {
            usb.int_fg().write_with_zero(|w| w.bits(intflag) );
        }
    }
}

// Sends a mouse report.
// Updates button state and triggers endpoint two.
fn DevHIDMouseReport(mouse: u8) {
    unsafe {
        HIDMouse.set_buttons(mouse);
        let in_databuf = &mut EP2_Databuf.0[64..];
        in_databuf[..HIDMouse.as_bytes().len()].copy_from_slice(HIDMouse.as_bytes());
        DevEP2_IN_Deal(HIDMouse.as_bytes().len() as u8);
    }
}

// Sends a keyboard report.
// Updates key code and triggers endpoint one.
fn DevHIDKeyReport(key: u8) {
    unsafe {
        HIDKey.set_key(key);
        let in_databuf = &mut EP1_Databuf.0[64..];
        in_databuf[..HIDKey.as_bytes().len()].copy_from_slice(HIDKey.as_bytes());
        DevEP1_IN_Deal(HIDKey.as_bytes().len() as u8);
    }
}

// C: DevWakeup
fn DevWakeup() {
    unsafe {
        let sys = hal::pac::SYS::steal();
        let usb = peripherals::USB::steal();
        sys.pin_analog_ie().modify(|_, w| w.pin_usb_dp_pu().clear_bit());
        usb.udev_ctrl__uhost_ctrl().modify(|_, w| w.ud_low_speed__uh_low_speed().set_bit());
        hal::delay_ms(2);
        usb.udev_ctrl__uhost_ctrl().modify(|_, w| w.ud_low_speed__uh_low_speed().clear_bit());
        sys.pin_analog_ie().modify(|_, w| w.pin_usb_dp_pu().set_bit());
    }
}

// C: DebugInit (GPIO PA8/PA9 + UART1 via the HAL)
fn DebugInit() {
    unsafe {
        let uart1 = peripherals::UART1::steal();
        let pa8 = peripherals::PA8::steal();
        let pa9 = peripherals::PA9::steal();
        let uart = Uart::new(uart1, pa9, pa8, Default::default()).unwrap();
        let (tx, _rx) = uart.split();

        critical_section::with(|cs| {
            G_SERIAL.replace(cs, Some(tx));
        });
    }
}

// Sends endpoint one in data.
// Writes length and arms ACK.
fn DevEP1_IN_Deal(l: u8) {
    unsafe {
        let usb = peripherals::USB::steal();
        usb.uep1_t_len().write(|w| w.bits(l));
        usb.uep1_ctrl__uh_setup().modify(|r, w| {
            w.bits((r.bits() & !MASK_UEP_T_RES) | UEP_T_RES_ACK)
        });
    }
}

// Sends endpoint two in data.
// Writes length and arms ACK.
fn DevEP2_IN_Deal(l: u8) {
    unsafe {
        let usb = peripherals::USB::steal();
        usb.uep2_t_len_r8_uh_ep_pid().write(|w| w.bits(l));
        usb.uep2_ctrl_r8_uh_rx_ctrl().modify(|r, w| {
            w.bits((r.bits() & !MASK_UEP_T_RES) | UEP_T_RES_ACK)
        });
    }
}

// Sends endpoint three in data.
// Writes length and arms ACK.
fn DevEP3_IN_Deal(l: u8) {
    unsafe {
        let usb = peripherals::USB::steal();
        usb.uep3_t_len__uh_tx_len().write(|w| w.bits(l));
        usb.uep3_ctrl__uh_tx_ctrl().modify(|r, w| {
            w.bits((r.bits() & !MASK_UEP_T_RES) | UEP_T_RES_ACK)
        });
    }
}

// Sends endpoint four in data.
// Writes length and arms ACK.
fn DevEP4_IN_Deal(l: u8) {
    unsafe {
        let usb = peripherals::USB::steal();
        usb.uep4_t_len().write(|w| w.bits(l));
        usb.uep4_ctrl().modify(|r, w| {
            w.bits((r.bits() & !MASK_UEP_T_RES) | UEP_T_RES_ACK)
        });
    }
}

// C: DevEP1_OUT_Deal
fn DevEP1_OUT_Deal(l: u8) {
    unsafe {
        let len = l as usize;
        let buf = &mut EP1_Databuf.0;
        let (out, rest) = buf.split_at_mut(64);
        hid_mod::invert_echo(&mut rest[..len], &out[..len]);
        DevEP1_IN_Deal(l);
    }
}

// C: DevEP2_OUT_Deal
fn DevEP2_OUT_Deal(l: u8) {
    unsafe {
        let len = l as usize;
        let buf = &mut EP2_Databuf.0;
        let (out, rest) = buf.split_at_mut(64);
        hid_mod::invert_echo(&mut rest[..len], &out[..len]);
        DevEP2_IN_Deal(l);
    }
}

// C: DevEP3_OUT_Deal
fn DevEP3_OUT_Deal(l: u8) {
    unsafe {
        let len = l as usize;
        let buf = &mut EP3_Databuf.0;
        let (out, rest) = buf.split_at_mut(64);
        hid_mod::invert_echo(&mut rest[..len], &out[..len]);
        DevEP3_IN_Deal(l);
    }
}

// C: DevEP4_OUT_Deal
fn DevEP4_OUT_Deal(l: u8) {
    unsafe {
        // C: pEP4_OUT_DataBuf = pEP0_RAM_Addr + 64, pEP4_IN_DataBuf = pEP0_RAM_Addr + 128
        let len = l as usize;
        let buf = &mut EP0_Databuf.0;
        let (head, tail) = buf.split_at_mut(128);
        hid_mod::invert_echo(&mut tail[..len], &head[64..64 + len]);
        DevEP4_IN_Deal(l);
    }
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

    unsafe {
        // Enables USB interrupts.
        qingke::pfic::enable_interrupt(hal::pac::Interrupt::USB as u8);
    }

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
