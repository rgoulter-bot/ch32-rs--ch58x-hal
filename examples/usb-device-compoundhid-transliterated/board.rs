// USB descriptors and board constants.
// Values match the WCH EVT C source.
// Descriptors use explicit byte layout.

// Control endpoint zero max packet size.
// Matches the bMaxPacketSize0 field.
pub const EP0_SIZE: u8 = 0x40;

// Number of HID interfaces.
// Covers keyboard and mouse.
pub const INTERFACE_COUNT: u8 = 2;

// Highest interface index.
// Equals count minus one.
pub const INTERFACE_MAX_INDEX: u8 = INTERFACE_COUNT - 1;

// Device descriptor.
// Follows the USB device descriptor layout.
#[rustfmt::skip]
pub const DEV_DESCR: [u8; 18] = [
    0x12, 0x01, // bLength, bDescriptorType.
    0x10, 0x01, // bcdUSB.
    0x00, 0x00, 0x00, EP0_SIZE, // Class, subclass, protocol, max packet size.
    0x3d, 0x41, // idVendor.
    0x07, 0x21, // idProduct.
    0x00, 0x00, // bcdDevice.
    0x01, 0x02, 0x00, 0x01, // Manufacturer, product, serial, configurations.
];

// Configuration descriptor.
// Holds configuration, interface, HID, and endpoint descriptors.
#[rustfmt::skip]
pub const CFG_DESCR: [u8; 59] = [
    0x09, 0x02, 0x3b, 0x00, 0x02, 0x01, 0x00, 0xA0, 0x32, // Configuration descriptor.
    0x09, 0x04, 0x00, 0x00, 0x01, 0x03, 0x01, 0x01, 0x00, // Interface descriptor for keyboard.
    0x09, 0x21, 0x11, 0x01, 0x00, 0x01, 0x22, 0x3e, 0x00, // HID class descriptor.
    0x07, 0x05, 0x81, 0x03, 0x08, 0x00, 0x0a, // Endpoint descriptor.
    0x09, 0x04, 0x01, 0x00, 0x01, 0x03, 0x01, 0x02, 0x00, // Interface descriptor for mouse.
    0x09, 0x21, 0x10, 0x01, 0x00, 0x01, 0x22, 0x34, 0x00, // HID class descriptor.
    0x07, 0x05, 0x82, 0x03, 0x04, 0x00, 0x0a, // Endpoint descriptor.
];

// Device qualifier descriptor.
// Follows the USB qualifier layout.
#[rustfmt::skip]
pub const QUAL_DESCR: [u8; 10] = [
    0x0A, 0x06, // bLength, bDescriptorType.
    0x00, 0x02, // bcdUSB.
    0xFF, 0x00, 0xFF, 0x40, // Class, subclass, protocol, max packet size.
    0x01, 0x00, // Configurations, reserved.
];

// Language ID string descriptor.
// Holds one LANGID value.
#[rustfmt::skip]
pub const LANG_DESCR: [u8; 4] = [
    0x04, 0x03, // bLength, bDescriptorType.
    0x09, 0x04, // wLANGID.
];

// Manufacturer string descriptor.
// Holds UTF-16LE characters.
#[rustfmt::skip]
pub const MANUF_DESCR: [u8; 14] = [
    0x0E, 0x03, // bLength, bDescriptorType.
    b'w', 0, b'c', 0, b'h', 0, // UTF-16LE characters.
    b'.', 0, b'c', 0, b'n', 0, // UTF-16LE characters.
];

// Product string descriptor.
// Holds UTF-16LE characters.
#[rustfmt::skip]
pub const PROD_DESCR: [u8; 12] = [
    0x0C, 0x03, // bLength, bDescriptorType.
    b'C', 0, b'H', 0, b'5', 0, // UTF-16LE characters.
    b'8', 0, b'x', 0, // UTF-16LE characters.
];

// The keyboard report descriptor tells the host how to interpret
// the eight-byte keyboard input reports.
#[rustfmt::skip]
pub const KEY_REP_DESC: [u8; 62] = [
    // Keyboard application.
    0x05, 0x01, 0x09, 0x06, 0xA1, 0x01,
    // Modifier bits.
    0x05, 0x07, 0x19, 0xe0, 0x29, 0xe7, 0x15, 0x00, 0x25, 0x01, 0x75, 0x01, 0x95, 0x08, 0x81, 0x02,
    // Reserved byte.
    0x95, 0x01, 0x75, 0x08, 0x81, 0x01,
    // LED outputs.
    0x95, 0x03, 0x75, 0x01, 0x05, 0x08, 0x19, 0x01, 0x29, 0x03, 0x91, 0x02,
    // LED padding.
    0x95, 0x05, 0x75, 0x01, 0x91, 0x01,
    // Six keycodes.
    0x95, 0x06, 0x75, 0x08, 0x26, 0xff, 0x00, 0x05, 0x07, 0x19, 0x00, 0x29, 0x91, 0x81, 0x00,
    // End collection.
    0xC0,
];

// The mouse report descriptor tells the host how to interpret
// the four-byte mouse input reports.
#[rustfmt::skip]
pub const MOUSE_REP_DESC: [u8; 52] = [
    // Mouse application.
    0x05, 0x01, 0x09, 0x02, 0xA1, 0x01,
    // Pointer collection.
    0x09, 0x01, 0xA1, 0x00,
    // Three buttons.
    0x05, 0x09, 0x19, 0x01, 0x29, 0x03, 0x15, 0x00, 0x25, 0x01, 0x75, 0x01, 0x95, 0x03, 0x81, 0x02,
    // Button padding.
    0x75, 0x05, 0x95, 0x01, 0x81, 0x01,
    // Relative X, Y and wheel.
    0x05, 0x01, 0x09, 0x30, 0x09, 0x31, 0x09, 0x38, 0x15, 0x81, 0x25, 0x7f, 0x75, 0x08, 0x95, 0x03, 0x81, 0x06,
    // End both collections.
    0xC0, 0xC0,
];

// Offset 18 marks the start of the keyboard HID class descriptor
// inside the configuration descriptor.
pub const CFG_HID_KEY_OFFSET: usize = 18;

// Offset 43 marks the start of the mouse HID class descriptor
// inside the configuration descriptor.
pub const CFG_HID_MOUSE_OFFSET: usize = 43;

pub const HID_DESC_LEN: usize = 9;

// Only bDescriptorType differs at the other speed.
pub const OTHER_SPEED_CFG_DESCR: [u8; CFG_DESCR.len()] = {
    let mut config = CFG_DESCR;
    config[1] = 0x07;
    config
};

// The bLength byte of each descriptor must equal
// the number of bytes in its array.
const _: () = assert!(DEV_DESCR[0] as usize == DEV_DESCR.len());
const _: () = assert!(QUAL_DESCR[0] as usize == QUAL_DESCR.len());
const _: () = assert!(LANG_DESCR[0] as usize == LANG_DESCR.len());
const _: () = assert!(MANUF_DESCR[0] as usize == MANUF_DESCR.len());
const _: () = assert!(PROD_DESCR[0] as usize == PROD_DESCR.len());

// The device descriptor's bMaxPacketSize0 must equal EP0_SIZE,
// so the host is told the packet size the firmware uses.
const _: () = assert!(DEV_DESCR[7] == EP0_SIZE);

// The configuration descriptor's wTotalLength must equal the whole block's length,
// and its bNumInterfaces must equal INTERFACE_COUNT.
const _: () = assert!(u16::from_le_bytes([CFG_DESCR[2], CFG_DESCR[3]]) as usize == CFG_DESCR.len());
const _: () = assert!(CFG_DESCR[4] == INTERFACE_COUNT);

// EP0 returns descriptor lengths as single bytes.
const _: () = assert!(CFG_DESCR.len() <= u8::MAX as usize);
const _: () = assert!(KEY_REP_DESC.len() <= u8::MAX as usize);
const _: () = assert!(MOUSE_REP_DESC.len() <= u8::MAX as usize);

// Each offset must point to a HID descriptor for the corresponding report.
const fn check_hid(offset: usize, report: &[u8]) {
    assert!(CFG_DESCR[offset] as usize == HID_DESC_LEN);
    assert!(CFG_DESCR[offset + 1] == 0x21);
    assert!(CFG_DESCR[offset + 6] == 0x22);
    let length = u16::from_le_bytes([CFG_DESCR[offset + 7], CFG_DESCR[offset + 8]]);
    assert!(length as usize == report.len());
}

const _: () = check_hid(CFG_HID_KEY_OFFSET, &KEY_REP_DESC);
const _: () = check_hid(CFG_HID_MOUSE_OFFSET, &MOUSE_REP_DESC);
