// Transliteration of the USB Device CompoundDev example.
// Source is the CH583 EVT examples.
// The transliteration stays close to the C code.
// It does not prioritise idiomatic Rust.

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

// Initializes the USB device.
// Programs registers through hardware wrappers.
fn USB_DeviceInit() {
    let ep0_dma = EP0_Databuf.as_ptr() as u32 as u16;
    let ep1_dma = EP1_Databuf.as_ptr() as u32 as u16;
    let ep2_dma = EP2_Databuf.as_ptr() as u32 as u16;
    let ep3_dma = EP3_Databuf.as_ptr() as u32 as u16;
    hw::device_init(ep0_dma, ep1_dma, ep2_dma, ep3_dma);
}

// Handles transfer events.
// Dispatches tokens and setup packets.
// Clears the transfer flag after each stage.
fn handle_transfer_event() {
    let int_st = hw::read_int_status();
    if !hw::is_idle_token(int_st) {
        // Handles non-idle tokens.
        handle_token(int_st);
        hw::clear_transfer_flag();
    }
    if hw::is_setup_active(int_st) {
        handle_setup_token();
        hw::clear_transfer_flag();
    }
}

// Handles token dispatch.
// Decodes token and endpoint.
// Calls IN or OUT handlers.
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

// Handles IN tokens.
// Dispatches by endpoint number.
fn handle_in_token(endpoint: Option<hw::Endpoint>) {
    match endpoint {
        Some(hw::Endpoint::Ep0) => handle_ep0_in(),
        Some(ep) => hw::finish_in(ep),
        None => {}
    }
}

// Handles OUT tokens.
// Dispatches by endpoint number.
// Confirms in-sync packets.
fn handle_out_token(endpoint: Option<hw::Endpoint>, tog_ok: bool) {
    match endpoint {
        Some(hw::Endpoint::Ep0) => handle_ep0_out(),
        Some(ep) => {
            if tog_ok {
                // Discards out-of-sync packets.
                hw::toggle_rx(ep);
                let len = hw::read_rx_len();
                match ep {
                    hw::Endpoint::Ep1 => DevEP1_OUT_Deal(len),
                    hw::Endpoint::Ep2 => DevEP2_OUT_Deal(len),
                    hw::Endpoint::Ep3 => DevEP3_OUT_Deal(len),
                    hw::Endpoint::Ep4 => DevEP4_OUT_Deal(len),
                    hw::Endpoint::Ep0 => {}
                }
            }
        }
        None => {}
    }
}

// Handles endpoint zero IN tokens.
// Dispatches by setup request code.
fn handle_ep0_in() {
    let req_code = unsafe { *SetupReqCode.get() };
    match req_code {
        proto::USB_GET_DESCRIPTOR => handle_ep0_in_descriptor(),
        proto::USB_SET_ADDRESS => handle_ep0_in_address(),
        proto::USB_SET_FEATURE => {}
        _ => handle_ep0_in_status(),
    }
}

// Handles descriptor data stage.
// Copies the next chunk.
// Toggles the transmit bit.
fn handle_ep0_in_descriptor() {
    let req_len = unsafe { *SetupReqLen.get() };
    let len = proto::ep0_chunk_len(req_len, board_mod::EP0_SIZE);
    let descr = unsafe { *pDescr.get() };
    let chunk = &descr[..len as usize];
    unsafe { EP0_Databuf.copy_from_slice(chunk) };
    let remaining = unsafe { SetupReqLen.get_mut() };
    *remaining -= len as u16;
    let rest = &descr[len as usize..];
    unsafe { pDescr.set(rest) };
    hw::set_tx_len(hw::Endpoint::Ep0, len);
    hw::toggle_tx(hw::Endpoint::Ep0);
}

// Handles address setup completion.
// Applies the device address.
// Arms ACK and NAK.
fn handle_ep0_in_address() {
    let req_len = unsafe { *SetupReqLen.get() };
    hw::set_device_address(req_len as u8);
    hw::ep0_set_ack_nak();
}

// Completes the status stage.
// Sends a zero-length packet to end control transfer.
fn handle_ep0_in_status() {
    hw::set_tx_len(hw::Endpoint::Ep0, 0);
    hw::ep0_set_ack_nak();
}

// Handles endpoint zero OUT tokens.
// Reports keyboard LED state.
fn handle_ep0_out() {
    let _len = hw::read_rx_len();
    let req_code = unsafe { *SetupReqCode.get() };
    if req_code == proto::DEF_USB_SET_REPORT {
        let leds = unsafe { EP0_Databuf.as_slice() }[0];
        println!("[{}] Num Lock\r", if leds & (1 << 0) != 0 { "*" } else { " " });
        println!("[{}] Caps Lock\r", if leds & (1 << 1) != 0 { "*" } else { " " });
        println!("[{}] Scroll Lock\r\n", if leds & (1 << 2) != 0 { "*" } else { " " });
    }
}

// Handles setup packets.
// Parses the setup request.
// Dispatches class and standard handling.
fn handle_setup_token() {
    hw::ep0_setup_entry();
    // The setup packet is parsed from the endpoint buffer,
    // which holds the eight raw setup bytes.
    let ep0 = unsafe { EP0_Databuf.as_slice() };
    let setup = SetupPacket::from_bytes(ep0);
    unsafe { SetupReqLen.set(setup.length) };
    unsafe { SetupReqCode.set(setup.request) };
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
        let req_len = unsafe { *SetupReqLen.get() };
        let len = proto::ep0_chunk_len(req_len, board_mod::EP0_SIZE);
        let remaining = unsafe { SetupReqLen.get_mut() };
        *remaining -= len as u16;
        hw::ep0_data_ack(len);
    } else {
        // Downloads complete with an empty data stage.
        hw::ep0_data_ack(0);
    }
}

// Handles non-standard setup requests.
// Covers vendor and class types.
fn handle_nonstandard_setup(setup: &SetupPacket, errflag: &mut u8) {
    // Manufacturer requests need no action in this demo.
    if (setup.request_type & proto::USB_REQ_TYP_VENDOR) == 0 && (setup.request_type & proto::USB_REQ_TYP_CLASS) != 0 {
        handle_hid_class_request(setup, errflag);
    }
}

// Handles HID class requests.
// Sets idle, protocol, and report values.
// Stalls out-of-range interfaces.
fn handle_hid_class_request(setup: &SetupPacket, errflag: &mut u8) {
    let req_code = unsafe { *SetupReqCode.get() };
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
                let ep0 = unsafe { EP0_Databuf.as_mut_slice() };
                ep0[0] = idle;
            }
        }
        proto::DEF_USB_GET_PROTOCOL => {
            // The stored protocol value for the interface is returned to the host.
            if setup.index > board_mod::INTERFACE_MAX_INDEX as u16 {
                *errflag = 0xFF;
            } else {
                let protocol = unsafe { HID_STATE.get() }.get_protocol(setup.index as usize);
                let ep0 = unsafe { EP0_Databuf.as_mut_slice() };
                ep0[0] = protocol;
            }
        }
        _ => {
            *errflag = 0xFF;
        }
    }
}

// Handles standard setup requests.
// Dispatches by request code.
fn handle_standard_setup(setup: &SetupPacket, errflag: &mut u8) {
    let req_code = unsafe { *SetupReqCode.get() };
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

// Handles GET_DESCRIPTOR requests.
// Resolves and streams descriptor bytes.
// Marks ready on mouse report descriptor.
fn handle_get_descriptor(setup: &SetupPacket, errflag: &mut u8) {
    match proto::resolve_descriptor(
        setup.descriptor_type(),
        setup.descriptor_index(),
        setup.index,
    ) {
        Some(resolved) => {
            unsafe { pDescr.set(resolved.data) };
            if resolved.marks_ready {
                Ready.store(1, Ordering::Relaxed);
            }
            let req_len = unsafe { *SetupReqLen.get() };
            let clamped = proto::clamp_to_descriptor(req_len, resolved.len as u16);
            unsafe { SetupReqLen.set(clamped) };
            let len = proto::ep0_chunk_len(clamped, board_mod::EP0_SIZE);
            let descr = unsafe { *pDescr.get() };
            let chunk = &descr[..len as usize];
            unsafe { EP0_Databuf.copy_from_slice(chunk) };
            let rest = &descr[len as usize..];
            unsafe { pDescr.set(rest) };
        }
        None => {
            // Unsupported descriptor types are rejected with an error flag.
            *errflag = 0xFF;
        }
    }
}

// Handles SET_ADDRESS requests.
// Stores the address for the IN stage.
fn handle_set_address(setup: &SetupPacket) {
    unsafe { SetupReqLen.set(setup.value & 0xFF) };
}

// Handles GET_CONFIGURATION requests.
// Returns the current configuration value.
fn handle_get_configuration() {
    let config = DevConfig.load(Ordering::Relaxed);
    let ep0 = unsafe { EP0_Databuf.as_mut_slice() };
    ep0[0] = config;
    let req_len = unsafe { *SetupReqLen.get() };
    if req_len > 1 {
        unsafe { SetupReqLen.set(1) };
    }
}

// Handles SET_CONFIGURATION requests.
// Stores the configuration value.
fn handle_set_configuration(setup: &SetupPacket) {
    DevConfig.store(setup.value as u8, Ordering::Relaxed);
}

// Handles CLEAR_FEATURE requests.
// Clears halt or wakeup state.
// Matches endpoint low byte.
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
            USB_SleepStatus.fetch_and(!0x01, Ordering::Relaxed);
        }
    } else {
        *errflag = 0xFF;
    }
}

// Handles SET_FEATURE requests.
// Sets halt or wakeup state.
// Matches full endpoint address.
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
            USB_SleepStatus.fetch_or(0x01, Ordering::Relaxed);
        }
    } else {
        *errflag = 0xFF;
    }
}

// Handles GET_INTERFACE requests.
// Returns zero interface value.
fn handle_get_interface() {
    let ep0 = unsafe { EP0_Databuf.as_mut_slice() };
    ep0[0] = 0x00;
    let req_len = unsafe { *SetupReqLen.get() };
    if req_len > 1 {
        unsafe { SetupReqLen.set(1) };
    }
}

// Handles SET_INTERFACE requests.
// Accepts all values without action.
fn handle_set_interface() {}

// Handles GET_STATUS requests.
// Reports halt and wakeup state.
// Matches full endpoint address.
fn handle_get_status(setup: &SetupPacket) {
    let recipient = setup.request_type & proto::USB_REQ_RECIP_MASK;
    if recipient == proto::USB_REQ_RECIP_ENDP {
        // Endpoint recipients report one when that direction is halted
        // and zero otherwise.
        let ep0 = unsafe { EP0_Databuf.as_mut_slice() };
        ep0[0] = 0x00;
        if let Some((ep, dir)) = hw::decode_strict_endpoint(setup.index) {
            if hw::is_halted(ep, dir) {
                ep0[0] = 0x01;
            }
        }
    } else if recipient == proto::USB_REQ_RECIP_DEVICE {
        let sleep = USB_SleepStatus.load(Ordering::Relaxed);
        let ep0 = unsafe { EP0_Databuf.as_mut_slice() };
        ep0[0] = 0x00;
        if sleep != 0 {
            ep0[0] = 0x02;
        }
    }
    let ep0 = unsafe { EP0_Databuf.as_mut_slice() };
    ep0[1] = 0;
    let req_len = unsafe { *SetupReqLen.get() };
    unsafe { SetupReqLen.set(req_len.min(2)) };
}

// Handles bus reset events.
// Resets address and endpoints.
// Clears the reset flag.
fn handle_bus_reset() {
    hw::reset_device();
    hw::clear_reset_flag();
}

// Handles bus suspend events.
// Checks suspend state.
// Clears the suspend flag.
fn handle_bus_suspend() {
    if hw::bus_suspended() {
        // Handles suspend state.
    } else {
        // Handles wake state.
    }
    hw::clear_suspend_flag();
}

// Processes USB device transfers.
// Handles setup, in, out, reset, and suspend events.
fn USB_DevTransProcess() {
    match hw::read_int_flags() {
        hw::IntEvent::Transfer => handle_transfer_event(),
        hw::IntEvent::Reset => handle_bus_reset(),
        hw::IntEvent::Suspend => handle_bus_suspend(),
        hw::IntEvent::Other(flags) => hw::clear_other_flags(flags),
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
    hw::start_in(hw::Endpoint::Ep1, l);
}

// Sends endpoint two in data.
// Writes length and arms ACK.
fn DevEP2_IN_Deal(l: u8) {
    hw::start_in(hw::Endpoint::Ep2, l);
}

// Sends endpoint three in data.
// Writes length and arms ACK.
fn DevEP3_IN_Deal(l: u8) {
    hw::start_in(hw::Endpoint::Ep3, l);
}

// Sends endpoint four in data.
// Writes length and arms ACK.
fn DevEP4_IN_Deal(l: u8) {
    hw::start_in(hw::Endpoint::Ep4, l);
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
