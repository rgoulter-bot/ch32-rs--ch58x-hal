// USB composite HID device example with a keyboard and a mouse.
// The firmware enumerates as a two-interface HID device and then runs a demo loop
// that clicks the left mouse button and types the letters w, c, and h.
// The USB handling follows the structure of the WCH EVT C example.

#![no_std]
#![no_main]

mod board;
mod hid;
mod isr_cell;
mod usb_hw;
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
use crate::usb_hw as hw;
use crate::usb_proto as proto;
use crate::usb_proto::SetupPacket;

static G_SERIAL: Mutex<RefCell<Option<UartTx<peripherals::UART1>>>> = Mutex::new(RefCell::new(None));

// The active USB configuration number, as set by SET_CONFIGURATION.
// The GET_CONFIGURATION handler reads it back to report the current configuration.
static DEV_CONFIG: AtomicU8 = AtomicU8::new(0);
// A flag set to one once the mouse report descriptor has been served,
// which records that the HID descriptors have resolved.
static READY: AtomicU8 = AtomicU8::new(0);
// The bRequest byte of the setup packet in progress,
// which selects the dispatch path for IN and OUT handling.
static SETUP_REQ_CODE: IsrOwned<u8> = IsrOwned::new(0);
// The remaining byte count for the control transfer in progress,
// which the descriptor handlers decrement as they send each chunk.
static SETUP_REQ_LEN: IsrOwned<u16> = IsrOwned::new(0);
// The remaining descriptor bytes still to send,
// which advance as each control-IN chunk is copied out.
static DESCR_PTR: IsrOwned<&'static [u8]> = IsrOwned::new(&[]);
// Sleep status flags holding the remote-wakeup state,
// where bit zero tracks whether the host enabled wakeup.
static USB_SLEEP_STATUS: AtomicU8 = AtomicU8::new(0x00);

// HID idle and protocol values, with one entry per interface.
// Class requests on an interface read and update the matching entry.
static HID_STATE: IsrOwned<proto::HidInterfaceState> = IsrOwned::new(proto::HidInterfaceState::new());

// The current mouse input report, updated by the demo loop
// and copied into the endpoint-two buffer on send.
static HID_MOUSE: IsrOwned<hid_mod::MouseReport> = IsrOwned::new(hid_mod::MouseReport::new());
// The current keyboard input report, updated by the demo loop
// and copied into the endpoint-one buffer on send.
static HID_KEY: IsrOwned<hid_mod::KeyboardReport> = IsrOwned::new(hid_mod::KeyboardReport::new());

// The endpoint-zero buffer, holding the OUT, IN, and setup sections in order
// with sixty-four bytes reserved for each section.
static EP0_DATABUF: DmaBuf<{ 64 + 64 + 64 }> = DmaBuf::new([0; 64 + 64 + 64]);
// The endpoint-one buffer, holding the OUT and IN sections in order
// with sixty-four bytes reserved for each section.
static EP1_DATABUF: DmaBuf<{ 64 + 64 }> = DmaBuf::new([0; 64 + 64]);
// The endpoint-two buffer, holding the OUT and IN sections in order
// with sixty-four bytes reserved for each section.
static EP2_DATABUF: DmaBuf<{ 64 + 64 }> = DmaBuf::new([0; 64 + 64]);
// The endpoint-three buffer, holding the OUT and IN sections in order
// with sixty-four bytes reserved for each section.
static EP3_DATABUF: DmaBuf<{ 64 + 64 }> = DmaBuf::new([0; 64 + 64]);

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

// The USB device registers are initialised with the endpoint buffer addresses
// through the hardware wrappers.
fn usb_device_init() {
    let ep0_dma = EP0_DATABUF.as_ptr() as u32 as u16;
    let ep1_dma = EP1_DATABUF.as_ptr() as u32 as u16;
    let ep2_dma = EP2_DATABUF.as_ptr() as u32 as u16;
    let ep3_dma = EP3_DATABUF.as_ptr() as u32 as u16;
    hw::device_init(ep0_dma, ep1_dma, ep2_dma, ep3_dma);
}

// A pending transfer event is handled by dispatching tokens and setup packets,
// clearing the transfer flag once each stage completes.
fn handle_transfer_event() {
    let int_st = hw::read_int_status();
    if !hw::is_idle_token(int_st) {
        // Packets carrying a real token are dispatched below,
        // while idle tokens need no further handling.
        handle_token(int_st);
        hw::clear_transfer_flag();
    }
    if hw::is_setup_active(int_st) {
        handle_setup_token();
        hw::clear_transfer_flag();
    }
}

// A token is dispatched by decoding its PID and endpoint number,
// calling the matching IN or OUT handler.
fn handle_token(int_st: u8) {
    let token = hw::token_from_int_st(int_st);
    let endpoint = hw::endpoint_from_int_st(int_st);
    let tog_ok = hw::is_toggle_ok(int_st);
    match token {
        hw::Token::In => handle_in_token(endpoint),
        hw::Token::Out => handle_out_token(endpoint, tog_ok),
        hw::Token::Sof | hw::Token::Setup => {}
    }
}

// An IN token is dispatched by endpoint number, with endpoint zero served directly
// and other endpoints completed through the hardware wrapper.
fn handle_in_token(endpoint: Option<hw::Endpoint>) {
    match endpoint {
        Some(hw::Endpoint::Ep0) => handle_ep0_in(),
        Some(ep) => hw::finish_in(ep),
        None => {}
    }
}

// An OUT token is dispatched by endpoint number, where in-sync packets reach the matching
// endpoint handler while out-of-sync packets are discarded.
fn handle_out_token(endpoint: Option<hw::Endpoint>, tog_ok: bool) {
    match endpoint {
        Some(hw::Endpoint::Ep0) => handle_ep0_out(),
        Some(ep) => {
            if tog_ok {
                // In-sync packets reach the endpoint handler, which echoes the inverted bytes.
                hw::toggle_rx(ep);
                let len = hw::read_rx_len();
                match ep {
                    hw::Endpoint::Ep1 => dev_ep1_out_deal(len),
                    hw::Endpoint::Ep2 => dev_ep2_out_deal(len),
                    hw::Endpoint::Ep3 => dev_ep3_out_deal(len),
                    hw::Endpoint::Ep4 => dev_ep4_out_deal(len),
                    hw::Endpoint::Ep0 => {}
                }
            }
        }
        None => {}
    }
}

// An endpoint-zero IN token is dispatched by the stored setup request code.
fn handle_ep0_in() {
    let req_code = unsafe { *SETUP_REQ_CODE.get() };
    match req_code {
        proto::USB_GET_DESCRIPTOR => handle_ep0_in_descriptor(),
        proto::USB_SET_ADDRESS => handle_ep0_in_address(),
        proto::USB_SET_FEATURE => {}
        _ => handle_ep0_in_status(),
    }
}

// The next chunk of the descriptor data stage is copied out and the transmit toggle flips,
// so the host receives the remaining bytes in endpoint-sized pieces.
fn handle_ep0_in_descriptor() {
    let req_len = unsafe { *SETUP_REQ_LEN.get() };
    let len = proto::ep0_chunk_len(req_len, board_mod::EP0_SIZE);
    let descr = unsafe { *DESCR_PTR.get() };
    let chunk = &descr[..len as usize];
    unsafe { EP0_DATABUF.copy_from_slice(chunk) };
    let remaining = unsafe { SETUP_REQ_LEN.get_mut() };
    *remaining -= len as u16;
    let rest = &descr[len as usize..];
    unsafe { DESCR_PTR.set(rest) };
    hw::set_tx_len(hw::Endpoint::Ep0, len);
    hw::toggle_tx(hw::Endpoint::Ep0);
}

// Address setup completion applies the stored device address
// and arms ACK for reception with NAK for transmission.
fn handle_ep0_in_address() {
    let req_len = unsafe { *SETUP_REQ_LEN.get() };
    hw::set_device_address(req_len as u8);
    hw::ep0_set_ack_nak();
}

// The status stage is completed with a zero-length packet, which ends the control transfer.
fn handle_ep0_in_status() {
    hw::set_tx_len(hw::Endpoint::Ep0, 0);
    hw::ep0_set_ack_nak();
}

// An endpoint-zero OUT token reports the keyboard LED state,
// where the first received byte carries the Num, Caps, and Scroll Lock bits.
fn handle_ep0_out() {
    let _len = hw::read_rx_len();
    let req_code = unsafe { *SETUP_REQ_CODE.get() };
    if req_code == proto::DEF_USB_SET_REPORT {
        let leds = unsafe { EP0_DATABUF.as_slice() }[0];
        println!("[{}] Num Lock\r", if leds & (1 << 0) != 0 { "*" } else { " " });
        println!("[{}] Caps Lock\r", if leds & (1 << 1) != 0 { "*" } else { " " });
        println!("[{}] Scroll Lock\r\n", if leds & (1 << 2) != 0 { "*" } else { " " });
    }
}

// A setup packet is parsed and then dispatched to class or standard handling,
// with the data direction decided from the request-type bit.
fn handle_setup_token() {
    hw::ep0_setup_entry();
    // The setup packet is parsed from the endpoint buffer,
    // which holds the eight raw setup bytes.
    let ep0 = unsafe { EP0_DATABUF.as_slice() };
    let setup = SetupPacket::from_bytes(ep0);
    unsafe { SETUP_REQ_LEN.set(setup.length) };
    unsafe { SETUP_REQ_CODE.set(setup.request) };
    let chtype = setup.request_type;
    let mut errflag: u8 = 0;
    if !setup.is_standard() {
        // Non-standard requests cover class and vendor types,
        // so they take the class and vendor path below.
        handle_nonstandard_setup(&setup, &mut errflag);
    } else {
        handle_standard_setup(&setup, &mut errflag);
    }
    // Unsupported or failed requests stall endpoint zero,
    // while supported requests answer with the pending data length or an empty packet.
    if errflag == 0xFF {
        // The endpoint is stalled to report the failed request.
        hw::ep0_stall();
    } else if (chtype & 0x80) != 0 {
        // Uploads return the next data chunk of the pending length.
        let req_len = unsafe { *SETUP_REQ_LEN.get() };
        let len = proto::ep0_chunk_len(req_len, board_mod::EP0_SIZE);
        let remaining = unsafe { SETUP_REQ_LEN.get_mut() };
        *remaining -= len as u16;
        hw::ep0_data_ack(len);
    } else {
        // Downloads complete with an empty data stage.
        hw::ep0_data_ack(0);
    }
}

// A non-standard setup request is dispatched by type, covering vendor requests
// on one path and HID class requests on the other.
fn handle_nonstandard_setup(setup: &SetupPacket, errflag: &mut u8) {
    // Manufacturer requests need no action in this demo.
    if (setup.request_type & proto::USB_REQ_TYP_VENDOR) == 0 && (setup.request_type & proto::USB_REQ_TYP_CLASS) != 0 {
        handle_hid_class_request(setup, errflag);
    }
}

// A HID class request sets or returns the idle, protocol, or report value,
// stalling when the interface number is out of range.
fn handle_hid_class_request(setup: &SetupPacket, errflag: &mut u8) {
    let req_code = unsafe { *SETUP_REQ_CODE.get() };
    match req_code {
        proto::DEF_USB_SET_IDLE => {
            // The idle duration for HID input reports is stored per interface.
            if setup.index > board_mod::INTERFACE_MAX_INDEX as u16 {
                *errflag = 0xFF;
            } else {
                unsafe { HID_STATE.get_mut() }
                    .set_idle(setup.index as usize, (setup.value >> 8) as u8);
            }
        }
        proto::DEF_USB_SET_REPORT => {
            // Reports from the host need no action in this demo.
        }
        proto::DEF_USB_SET_PROTOCOL => {
            // The HID protocol selected by the host is stored per interface.
            if setup.index > board_mod::INTERFACE_MAX_INDEX as u16 {
                *errflag = 0xFF;
            } else {
                unsafe { HID_STATE.get_mut() }
                    .set_protocol(setup.index as usize, setup.value as u8);
            }
        }
        proto::DEF_USB_GET_IDLE => {
            // The stored idle value for the interface is returned to the host.
            if setup.index > board_mod::INTERFACE_MAX_INDEX as u16 {
                *errflag = 0xFF;
            } else {
                let idle = unsafe { HID_STATE.get() }.get_idle(setup.index as usize);
                let ep0 = unsafe { EP0_DATABUF.as_mut_slice() };
                ep0[0] = idle;
            }
        }
        proto::DEF_USB_GET_PROTOCOL => {
            // The stored protocol value for the interface is returned to the host.
            if setup.index > board_mod::INTERFACE_MAX_INDEX as u16 {
                *errflag = 0xFF;
            } else {
                let protocol = unsafe { HID_STATE.get() }.get_protocol(setup.index as usize);
                let ep0 = unsafe { EP0_DATABUF.as_mut_slice() };
                ep0[0] = protocol;
            }
        }
        _ => {
            *errflag = 0xFF;
        }
    }
}

// A standard setup request is dispatched by its request code
// to the matching control handler.
fn handle_standard_setup(setup: &SetupPacket, errflag: &mut u8) {
    let req_code = unsafe { *SETUP_REQ_CODE.get() };
    match req_code {
        proto::USB_GET_DESCRIPTOR => handle_get_descriptor(setup, errflag),
        proto::USB_SET_ADDRESS => handle_set_address(setup),
        proto::USB_GET_CONFIGURATION => handle_get_configuration(),
        proto::USB_SET_CONFIGURATION => handle_set_configuration(setup),
        proto::USB_CLEAR_FEATURE => handle_clear_feature(setup, errflag),
        proto::USB_SET_FEATURE => handle_set_feature(setup, errflag),
        proto::USB_GET_INTERFACE => handle_get_interface(),
        proto::USB_SET_INTERFACE => handle_set_interface(),
        proto::USB_GET_STATUS => handle_get_status(setup),
        _ => {
            *errflag = 0xFF;
        }
    }
}

// A GET_DESCRIPTOR request resolves the descriptor and streams its first chunk,
// flagging the device ready once the mouse report descriptor is served.
fn handle_get_descriptor(setup: &SetupPacket, errflag: &mut u8) {
    match proto::resolve_descriptor(
        setup.descriptor_type(),
        setup.descriptor_index(),
        setup.index,
    ) {
        Some(resolved) => {
            unsafe { DESCR_PTR.set(resolved.data) };
            if resolved.marks_ready {
                READY.store(1, Ordering::Relaxed);
            }
            let req_len = unsafe { *SETUP_REQ_LEN.get() };
            let clamped = proto::clamp_to_descriptor(req_len, resolved.len as u16);
            unsafe { SETUP_REQ_LEN.set(clamped) };
            let len = proto::ep0_chunk_len(clamped, board_mod::EP0_SIZE);
            let descr = unsafe { *DESCR_PTR.get() };
            let chunk = &descr[..len as usize];
            unsafe { EP0_DATABUF.copy_from_slice(chunk) };
            let rest = &descr[len as usize..];
            unsafe { DESCR_PTR.set(rest) };
        }
        None => {
            // Unsupported descriptor types are rejected with an error flag.
            *errflag = 0xFF;
        }
    }
}

// A SET_ADDRESS request stores the new address for the following IN stage,
// which applies it once the status stage completes.
fn handle_set_address(setup: &SetupPacket) {
    unsafe { SETUP_REQ_LEN.set(setup.value & 0xFF) };
}

// A GET_CONFIGURATION request returns the active configuration value,
// clamping the reply to one byte when the host asked for more.
fn handle_get_configuration() {
    let config = DEV_CONFIG.load(Ordering::Relaxed);
    let ep0 = unsafe { EP0_DATABUF.as_mut_slice() };
    ep0[0] = config;
    let req_len = unsafe { *SETUP_REQ_LEN.get() };
    if req_len > 1 {
        unsafe { SETUP_REQ_LEN.set(1) };
    }
}

// A SET_CONFIGURATION request stores the configuration value selected by the host.
fn handle_set_configuration(setup: &SetupPacket) {
    DEV_CONFIG.store(setup.value as u8, Ordering::Relaxed);
}

// A CLEAR_FEATURE request clears the endpoint halt or the device wakeup state,
// matching endpoint recipients by address and the device recipient by value.
fn handle_clear_feature(setup: &SetupPacket, errflag: &mut u8) {
    let recipient = setup.request_type & proto::USB_REQ_RECIP_MASK;
    if recipient == proto::USB_REQ_RECIP_ENDP {
        // Endpoint recipients clear the halt on the decoded direction,
        // rejecting addresses that match no endpoint.
        match hw::decode_clear_feature(setup.index) {
            Some((ep, dir)) => hw::clear_halt(ep, dir),
            None => {
                // Unsupported endpoint addresses are rejected with an error flag.
                *errflag = 0xFF;
            }
        }
    } else if recipient == proto::USB_REQ_RECIP_DEVICE {
        if setup.value == 1 {
            USB_SLEEP_STATUS.fetch_and(!0x01, Ordering::Relaxed);
        }
    } else {
        *errflag = 0xFF;
    }
}

// A SET_FEATURE request sets the endpoint halt or the device wakeup state,
// matching endpoint recipients by full address and the device recipient by value.
fn handle_set_feature(setup: &SetupPacket, errflag: &mut u8) {
    let recipient = setup.request_type & proto::USB_REQ_RECIP_MASK;
    if recipient == proto::USB_REQ_RECIP_ENDP {
        // Endpoint recipients halt the decoded direction,
        // rejecting addresses that match no endpoint.
        match hw::decode_strict_endpoint(setup.index) {
            Some((ep, dir)) => hw::set_halt(ep, dir),
            None => {
                // Unsupported endpoint addresses are rejected with an error flag.
                *errflag = 0xFF;
            }
        }
    } else if recipient == proto::USB_REQ_RECIP_DEVICE {
        if setup.value == 1 {
            // Device wakeup is recorded in the sleep status flags.
            USB_SLEEP_STATUS.fetch_or(0x01, Ordering::Relaxed);
        }
    } else {
        *errflag = 0xFF;
    }
}

// A GET_INTERFACE request returns the zero interface value,
// clamping the reply to one byte when the host asked for more.
fn handle_get_interface() {
    let ep0 = unsafe { EP0_DATABUF.as_mut_slice() };
    ep0[0] = 0x00;
    let req_len = unsafe { *SETUP_REQ_LEN.get() };
    if req_len > 1 {
        unsafe { SETUP_REQ_LEN.set(1) };
    }
}

// A SET_INTERFACE request accepts any value without action,
// since the interfaces have no alternate settings.
fn handle_set_interface() {}

// A GET_STATUS request reports the endpoint halt or device wakeup state,
// reading the halt from the control register for endpoints and the sleep flags for the device.
fn handle_get_status(setup: &SetupPacket) {
    let recipient = setup.request_type & proto::USB_REQ_RECIP_MASK;
    if recipient == proto::USB_REQ_RECIP_ENDP {
        // Endpoint recipients report one when that direction is halted
        // and zero otherwise.
        let ep0 = unsafe { EP0_DATABUF.as_mut_slice() };
        ep0[0] = 0x00;
        if let Some((ep, dir)) = hw::decode_strict_endpoint(setup.index) {
            if hw::is_halted(ep, dir) {
                ep0[0] = 0x01;
            }
        }
    } else if recipient == proto::USB_REQ_RECIP_DEVICE {
        let sleep = USB_SLEEP_STATUS.load(Ordering::Relaxed);
        let ep0 = unsafe { EP0_DATABUF.as_mut_slice() };
        ep0[0] = 0x00;
        if sleep != 0 {
            ep0[0] = 0x02;
        }
    }
    let ep0 = unsafe { EP0_DATABUF.as_mut_slice() };
    ep0[1] = 0;
    let req_len = unsafe { *SETUP_REQ_LEN.get() };
    unsafe { SETUP_REQ_LEN.set(req_len.min(2)) };
}

// A bus reset returns the device to its addressed-zero state,
// resetting the address and endpoints before clearing the flag.
fn handle_bus_reset() {
    hw::reset_device();
    hw::clear_reset_flag();
}

// A bus suspend or wake event is acknowledged after checking the suspend state,
// then the suspend flag is cleared.
fn handle_bus_suspend() {
    if hw::bus_suspended() {
        // A suspended bus needs no further action in this demo.
    } else {
        // A resumed bus needs no further action in this demo.
    }
    hw::clear_suspend_flag();
}

// Pending USB device transfers are processed by event type,
// dispatching transfer, reset, and suspend events to their handlers.
fn usb_dev_trans_process() {
    match hw::read_int_flags() {
        hw::IntEvent::Transfer => handle_transfer_event(),
        hw::IntEvent::Reset => handle_bus_reset(),
        hw::IntEvent::Suspend => handle_bus_suspend(),
        hw::IntEvent::Other(flags) => hw::clear_other_flags(flags),
    }
}

// A mouse report is sent by storing the button state and arming endpoint two,
// which transmits the report bytes to the host.
fn dev_hid_mouse_report(mouse: u8) {
    unsafe { HID_MOUSE.get_mut() }.set_buttons(mouse);
    let report = unsafe { *HID_MOUSE.get() };
    let bytes = report.as_bytes();
    let ep2 = unsafe { EP2_DATABUF.as_mut_slice() };
    ep2[64..64 + bytes.len()].copy_from_slice(bytes);
    dev_ep2_in_deal(bytes.len() as u8);
}

// A keyboard report is sent by storing the keycode and arming endpoint one,
// which transmits the report bytes to the host.
fn dev_hid_key_report(key: u8) {
    unsafe { HID_KEY.get_mut() }.set_key(key);
    let report = unsafe { *HID_KEY.get() };
    let bytes = report.as_bytes();
    let ep1 = unsafe { EP1_DATABUF.as_mut_slice() };
    ep1[64..64 + bytes.len()].copy_from_slice(bytes);
    dev_ep1_in_deal(bytes.len() as u8);
}

// In the C code, DebugInit set up the debug UART on UART1 with PA8 and PA9.
// Here the same pins are passed through the HAL to create the shared serial handle.
fn debug_init() {
    let uart1 = unsafe { peripherals::UART1::steal() };
    let pa8 = unsafe { peripherals::PA8::steal() };
    let pa9 = unsafe { peripherals::PA9::steal() };
    let uart = Uart::new(uart1, pa9, pa8, Default::default()).unwrap();
    let (tx, _rx) = uart.split();

    critical_section::with(|cs| {
        G_SERIAL.replace(cs, Some(tx));
    });
}

// Endpoint-one IN data of the given length is sent by writing the length
// and arming ACK.
fn dev_ep1_in_deal(l: u8) {
    hw::start_in(hw::Endpoint::Ep1, l);
}

// Endpoint-two IN data of the given length is sent by writing the length
// and arming ACK.
fn dev_ep2_in_deal(l: u8) {
    hw::start_in(hw::Endpoint::Ep2, l);
}

// Endpoint-three IN data of the given length is sent by writing the length
// and arming ACK.
fn dev_ep3_in_deal(l: u8) {
    hw::start_in(hw::Endpoint::Ep3, l);
}

// Endpoint-four IN data of the given length is sent by writing the length
// and arming ACK.
fn dev_ep4_in_deal(l: u8) {
    hw::start_in(hw::Endpoint::Ep4, l);
}

// Endpoint-one OUT data of the given length is echoed back inverted
// and sent with an IN transfer.
fn dev_ep1_out_deal(l: u8) {
    let len = l as usize;
    let buf = unsafe { EP1_DATABUF.as_mut_slice() };
    let (out, rest) = buf.split_at_mut(64);
    hid_mod::invert_echo(&mut rest[..len], &out[..len]);
    dev_ep1_in_deal(l);
}

// Endpoint-two OUT data of the given length is echoed back inverted
// and sent with an IN transfer.
fn dev_ep2_out_deal(l: u8) {
    let len = l as usize;
    let buf = unsafe { EP2_DATABUF.as_mut_slice() };
    let (out, rest) = buf.split_at_mut(64);
    hid_mod::invert_echo(&mut rest[..len], &out[..len]);
    dev_ep2_in_deal(l);
}

// Endpoint-three OUT data of the given length is echoed back inverted
// and sent with an IN transfer.
fn dev_ep3_out_deal(l: u8) {
    let len = l as usize;
    let buf = unsafe { EP3_DATABUF.as_mut_slice() };
    let (out, rest) = buf.split_at_mut(64);
    hid_mod::invert_echo(&mut rest[..len], &out[..len]);
    dev_ep3_in_deal(l);
}

// Endpoint-four OUT data of the given length is echoed back inverted
// and sent with an IN transfer.
fn dev_ep4_out_deal(l: u8) {
    // Endpoint four has no dedicated RAM and instead shares endpoint zero's buffer,
    // with its OUT section at offset 64 and its IN section at offset 128.
    let len = l as usize;
    let buf = unsafe { EP0_DATABUF.as_mut_slice() };
    let (head, tail) = buf.split_at_mut(128);
    hid_mod::invert_echo(&mut tail[..len], &head[64..64 + len]);
    dev_ep4_in_deal(l);
}

#[qingke_rt::entry]
#[highcode]
fn main() -> ! {
    let mut config = hal::Config::default();
    config.clock.use_pll_60mhz();
    let p = hal::init(config);
    let _ = p;
    debug_init();

    println!("\r\n\r\nUSB HID Composite. Start:\r");

    usb_device_init();

    println!("DeviceInit\r");

    // USB interrupts are enabled so the handler processes
    // transfer, reset, and suspend events.
    unsafe { qingke::pfic::enable_interrupt(hal::pac::Interrupt::USB as u8) };

    loop {
        hal::delay_ms(1000);
        // The demo presses the left mouse button and then releases it after a short delay.
        dev_hid_mouse_report(board_mod::DEMO_MOUSE_LEFT_CLICK);
        hal::delay_ms(100);
        dev_hid_mouse_report(0x00);
        hal::delay_ms(200);

        // The demo types the letters w, c, and h in sequence,
        // releasing each key after a short delay.
        hal::delay_ms(1000);
        dev_hid_key_report(board_mod::DEMO_KEYCODES_WCH[0]);
        hal::delay_ms(100);
        dev_hid_key_report(0x00);
        hal::delay_ms(200);
        dev_hid_key_report(board_mod::DEMO_KEYCODES_WCH[1]);
        hal::delay_ms(100);
        dev_hid_key_report(0x00);
        hal::delay_ms(200);
        dev_hid_key_report(board_mod::DEMO_KEYCODES_WCH[2]);
        hal::delay_ms(100);
        dev_hid_key_report(0x00);
    }
}

#[qingke_rt::interrupt]
#[highcode]
fn USB() {
    usb_dev_trans_process();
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

// The ch58x 0.4.0 PAC puts its interrupt table in .rodata.
// Qingke RT 0.5 expects IRQs 16 through 35 immediately after its core vectors,
//  so supply those entries here until the PAC provides the expected layout.
core::arch::global_asm!(
    r#".pushsection .vector_table.external_interrupts, "a", @progbits"#,
    ".balign 4",
    ".word TMR0, GPIOA, GPIOB, SPI0, BLEB, BLEL, USB, USB2",
    ".word TMR1, TMR2, UART0, UART1, RTC, ADC, I2C, PWMX",
    ".word TMR3, UART2, UART3, WDOG_BAT",
    ".popsection",
);
