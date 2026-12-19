// USB setup parsing and descriptor streaming for this example.
// Resolution covers the device, configuration, HID, report, string, qualifier,
// and other-speed descriptors, while the HID state holds the idle and protocol values
// for each interface.

#[cfg(test)]
#[path = "board.rs"]
pub mod board;

#[cfg(not(test))]
use crate::board;

// Standard USB request codes, with the values used by the WCH EVT C source.
pub const USB_GET_STATUS: u8 = 0x00;
pub const USB_CLEAR_FEATURE: u8 = 0x01;
pub const USB_SET_FEATURE: u8 = 0x03;
pub const USB_SET_ADDRESS: u8 = 0x05;
pub const USB_GET_DESCRIPTOR: u8 = 0x06;
pub const USB_GET_CONFIGURATION: u8 = 0x08;
pub const USB_SET_CONFIGURATION: u8 = 0x09;
pub const USB_GET_INTERFACE: u8 = 0x0A;
pub const USB_SET_INTERFACE: u8 = 0x0B;

// USB request-type masks and values, with the values used by the WCH EVT C source.
pub const USB_REQ_TYP_MASK: u8 = 0x60;
pub const USB_REQ_TYP_STANDARD: u8 = 0x00;
pub const USB_REQ_TYP_CLASS: u8 = 0x20;
pub const USB_REQ_TYP_VENDOR: u8 = 0x40;

// USB request-recipient masks and values, with the values used by the WCH EVT C source.
pub const USB_REQ_RECIP_MASK: u8 = 0x1F;
pub const USB_REQ_RECIP_DEVICE: u8 = 0x00;
pub const USB_REQ_RECIP_ENDP: u8 = 0x02;

// USB descriptor types, with the values used by the WCH EVT C source.
pub const USB_DESCR_TYP_DEVICE: u8 = 0x01;
pub const USB_DESCR_TYP_CONFIG: u8 = 0x02;
pub const USB_DESCR_TYP_STRING: u8 = 0x03;
pub const USB_DESCR_TYP_QUALIF: u8 = 0x06;
pub const USB_DESCR_TYP_SPEED: u8 = 0x07;
pub const USB_DESCR_TYP_HID: u8 = 0x21;
pub const USB_DESCR_TYP_REPORT: u8 = 0x22;

// HID class request codes, with the values used by the WCH EVT C source.
pub const DEF_USB_GET_IDLE: u8 = 0x02;
pub const DEF_USB_GET_PROTOCOL: u8 = 0x03;
pub const DEF_USB_SET_REPORT: u8 = 0x09;
pub const DEF_USB_SET_IDLE: u8 = 0x0A;
pub const DEF_USB_SET_PROTOCOL: u8 = 0x0B;

// A parsed setup packet, with multi-byte fields in little-endian order.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct SetupPacket {
    pub request_type: u8,
    pub request: u8,
    pub value: u16,
    pub index: u16,
    pub length: u16,
}

impl SetupPacket {
    // A setup packet is parsed from the first eight bytes of the given buffer.
    pub fn from_bytes(bytes: &[u8]) -> Self {
        Self {
            request_type: bytes[0],
            request: bytes[1],
            value: u16::from_le_bytes([bytes[2], bytes[3]]),
            index: u16::from_le_bytes([bytes[4], bytes[5]]),
            length: u16::from_le_bytes([bytes[6], bytes[7]]),
        }
    }

    // The descriptor type is returned from the high byte of wValue.
    pub fn descriptor_type(&self) -> u8 {
        (self.value >> 8) as u8
    }

    // The descriptor index is returned from the low byte of wValue.
    pub fn descriptor_index(&self) -> u8 {
        (self.value & 0xFF) as u8
    }

    // True is reported when the request-type bits select the standard type,
    // as determined by masking the type bits.
    pub fn is_standard(&self) -> bool {
        (self.request_type & USB_REQ_TYP_MASK) == USB_REQ_TYP_STANDARD
    }
}

// The requested length is clamped to the descriptor length,
// so the smaller of the two values is returned.
pub fn clamp_to_descriptor(requested: u16, descriptor_len: u16) -> u16 {
    requested.min(descriptor_len)
}

// The next control-transfer chunk length is computed as the smaller
// of the remaining byte count and the endpoint-zero packet size.
pub fn ep0_chunk_len(remaining: u16, ep0_size: u8) -> u8 {
    remaining.min(ep0_size as u16) as u8
}

// A resolved descriptor carries its data and length,
// with the flag set when the mouse report descriptor is served.
pub struct ResolvedDescriptor {
    pub data: &'static [u8],
    pub len: u8,
    pub marks_ready: bool,
}

// A descriptor request is resolved to its data and length,
// with none returned for unsupported descriptor types.
pub fn resolve_descriptor(desc_type: u8, desc_index: u8, w_index: u16) -> Option<ResolvedDescriptor> {
    match desc_type {
        USB_DESCR_TYP_DEVICE => Some(ResolvedDescriptor {
            data: &board::DEV_DESCR,
            len: board::DEV_DESCR[0],
            marks_ready: false,
        }),
        USB_DESCR_TYP_CONFIG => Some(ResolvedDescriptor {
            data: &board::CFG_DESCR,
            len: board::CFG_DESCR[2],
            marks_ready: false,
        }),
        USB_DESCR_TYP_HID => match (w_index & 0xFF) as u8 {
            0 => Some(ResolvedDescriptor {
                data: &board::CFG_DESCR
                    [board::CFG_HID_KEY_OFFSET..board::CFG_HID_KEY_OFFSET + board::HID_DESC_LEN],
                len: board::HID_DESC_LEN as u8,
                marks_ready: false,
            }),
            1 => Some(ResolvedDescriptor {
                data: &board::CFG_DESCR
                    [board::CFG_HID_MOUSE_OFFSET..board::CFG_HID_MOUSE_OFFSET + board::HID_DESC_LEN],
                len: board::HID_DESC_LEN as u8,
                marks_ready: false,
            }),
            _ => None,
        },
        USB_DESCR_TYP_REPORT => match (w_index & 0xFF) as u8 {
            0 => Some(ResolvedDescriptor {
                data: &board::KEY_REP_DESC,
                len: board::KEY_REP_DESC.len() as u8,
                marks_ready: false,
            }),
            1 => Some(ResolvedDescriptor {
                data: &board::MOUSE_REP_DESC,
                len: board::MOUSE_REP_DESC.len() as u8,
                marks_ready: true,
            }),
            _ => None,
        },
        USB_DESCR_TYP_STRING => match desc_index {
            0 => Some(ResolvedDescriptor {
                data: &board::LANG_DESCR,
                len: board::LANG_DESCR[0],
                marks_ready: false,
            }),
            1 => Some(ResolvedDescriptor {
                data: &board::MANUF_DESCR,
                len: board::MANUF_DESCR[0],
                marks_ready: false,
            }),
            2 => Some(ResolvedDescriptor {
                data: &board::PROD_DESCR,
                len: board::PROD_DESCR[0],
                marks_ready: false,
            }),
            _ => None,
        },
        USB_DESCR_TYP_QUALIF => Some(ResolvedDescriptor {
            data: &board::QUAL_DESCR,
            len: board::QUAL_DESCR.len() as u8,
            marks_ready: false,
        }),
        USB_DESCR_TYP_SPEED => Some(ResolvedDescriptor {
            data: &board::OTHER_SPEED_CFG_DESCR,
            len: board::OTHER_SPEED_CFG_DESCR.len() as u8,
            marks_ready: false,
        }),
        _ => None,
    }
}

const HID_STATE_INTERFACES: usize = board::INTERFACE_COUNT as usize;

// HID idle and protocol state, with one entry per interface
// selected by the interface number.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct HidInterfaceState {
    idle: [u8; HID_STATE_INTERFACES],
    protocol: [u8; HID_STATE_INTERFACES],
}

impl HidInterfaceState {
    // Zeroed idle and protocol state is created for both interfaces.
    pub const fn new() -> Self {
        Self {
            idle: [0; HID_STATE_INTERFACES],
            protocol: [0; HID_STATE_INTERFACES],
        }
    }

    // The idle value for the given interface is updated.
    pub fn set_idle(&mut self, iface: usize, value: u8) {
        self.idle[iface] = value;
    }

    // The idle value for the given interface is returned.
    pub fn get_idle(&self, iface: usize) -> u8 {
        self.idle[iface]
    }

    // The protocol value for the given interface is updated.
    pub fn set_protocol(&mut self, iface: usize, value: u8) {
        self.protocol[iface] = value;
    }

    // The protocol value for the given interface is returned.
    pub fn get_protocol(&self, iface: usize) -> u8 {
        self.protocol[iface]
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn setup_parses_little_endian_fields() {
        // Assemble: Raw eight-byte setup buffer.
        let raw = [0x80, 0x06, 0x00, 0x01, 0x00, 0x00, 0x12, 0x00];

        // Act: Parses the buffer.
        let setup = SetupPacket::from_bytes(&raw);

        // Assert: Fields match little-endian order.
        assert_eq!(setup.request_type, 0x80);
        assert_eq!(setup.request, 0x06);
        assert_eq!(setup.value, 0x0100);
        assert_eq!(setup.index, 0x0000);
        assert_eq!(setup.length, 0x0012);
        assert_eq!(setup.descriptor_type(), USB_DESCR_TYP_DEVICE);
        assert_eq!(setup.descriptor_index(), 0x00);
        assert!(setup.is_standard());
    }

    #[test]
    fn setup_detects_class_request() {
        // Assemble: HID SET_IDLE setup buffer.
        let raw = [0x21, DEF_USB_SET_IDLE, 0x00, 0x0A, 0x00, 0x00, 0x00, 0x00];

        // Act: Parses the buffer.
        let setup = SetupPacket::from_bytes(&raw);

        // Assert: Request reads as non-standard class type.
        assert_eq!(setup.request, DEF_USB_SET_IDLE);
        assert!(!setup.is_standard());
        assert_eq!(setup.request_type & USB_REQ_TYP_MASK, USB_REQ_TYP_CLASS);
    }

    #[test]
    fn clamp_limits_to_descriptor_length() {
        // Assemble: Request longer than descriptor.
        let requested: u16 = 64;
        let descriptor_len: u16 = 18;

        // Act: Clamps the request.
        let clamped = clamp_to_descriptor(requested, descriptor_len);

        // Assert: Result equals descriptor length.
        assert_eq!(clamped, 18);
    }

    #[test]
    fn chunk_splits_at_endpoint_size() {
        // Assemble: Remaining length above endpoint size.
        let remaining: u16 = 80;

        // Act: Computes chunk lengths for first and second parts.
        let first = ep0_chunk_len(remaining, board::EP0_SIZE);
        let second = ep0_chunk_len(remaining - first as u16, board::EP0_SIZE);

        // Assert: First chunk fills the endpoint and second holds the tail.
        assert_eq!(first, board::EP0_SIZE);
        assert_eq!(second, (remaining - first as u16) as u8);
    }

    #[test]
    fn resolve_returns_device_and_config() {
        // Assemble: Descriptor types for device and configuration.
        let device = USB_DESCR_TYP_DEVICE;
        let config = USB_DESCR_TYP_CONFIG;

        // Act: Resolves both descriptors.
        let dev = resolve_descriptor(device, 0, 0).expect("device descriptor");
        let cfg = resolve_descriptor(config, 0, 0).expect("config descriptor");

        // Assert: Data and lengths match board descriptors.
        assert_eq!(dev.data, &board::DEV_DESCR);
        assert_eq!(dev.len, board::DEV_DESCR[0]);
        assert_eq!(cfg.data, &board::CFG_DESCR);
        assert_eq!(cfg.len, board::CFG_DESCR[2]);
        assert!(!dev.marks_ready);
        assert!(!cfg.marks_ready);
    }

    #[test]
    fn resolve_returns_hid_and_report_slices() {
        // Assemble: HID and report requests for both interfaces.
        let hid = USB_DESCR_TYP_HID;
        let report = USB_DESCR_TYP_REPORT;

        // Act: Resolves HID and report descriptors.
        let hid0 = resolve_descriptor(hid, 0, 0).expect("hid0");
        let hid1 = resolve_descriptor(hid, 0, 1).expect("hid1");
        let rep0 = resolve_descriptor(report, 0, 0).expect("rep0");
        let rep1 = resolve_descriptor(report, 0, 1).expect("rep1");

        // Assert: Slices match board offsets and mouse marks ready.
        assert_eq!(hid0.data, &board::CFG_DESCR[board::CFG_HID_KEY_OFFSET..board::CFG_HID_KEY_OFFSET + board::HID_DESC_LEN]);
        assert_eq!(hid1.data, &board::CFG_DESCR[board::CFG_HID_MOUSE_OFFSET..board::CFG_HID_MOUSE_OFFSET + board::HID_DESC_LEN]);
        assert_eq!(hid0.len, board::HID_DESC_LEN as u8);
        assert_eq!(rep0.data, &board::KEY_REP_DESC);
        assert_eq!(rep1.data, &board::MOUSE_REP_DESC);
        assert!(!rep0.marks_ready);
        assert!(rep1.marks_ready);
    }

    #[test]
    fn resolve_rejects_unknown_hid_interface() {
        // Assemble: Interface numbers start at zero.
        let unknown = u16::from(board::INTERFACE_COUNT);

        // Act: Request both descriptors for the first missing interface.
        let hid = resolve_descriptor(USB_DESCR_TYP_HID, 0, unknown);
        let report = resolve_descriptor(USB_DESCR_TYP_REPORT, 0, unknown);

        // Assert: Neither request selects a descriptor.
        assert!(hid.is_none());
        assert!(report.is_none());
    }

    #[test]
    fn resolve_returns_strings_and_speed_pair() {
        // Assemble: String, qualifier, and other-speed requests.
        let string = USB_DESCR_TYP_STRING;

        // Act: Resolves string and speed descriptors.
        let lang = resolve_descriptor(string, 0, 0).expect("lang");
        let manuf = resolve_descriptor(string, 1, 0).expect("manuf");
        let prod = resolve_descriptor(string, 2, 0).expect("prod");
        let qual = resolve_descriptor(USB_DESCR_TYP_QUALIF, 0, 0).expect("qual");
        let speed = resolve_descriptor(USB_DESCR_TYP_SPEED, 0, 0).expect("speed");
        let invalid = resolve_descriptor(string, 9, 0);

        // Assert: Data matches board and invalid returns none.
        assert_eq!(lang.data, &board::LANG_DESCR);
        assert_eq!(manuf.data, &board::MANUF_DESCR);
        assert_eq!(prod.data, &board::PROD_DESCR);
        assert_eq!(qual.data, &board::QUAL_DESCR);
        assert_eq!(speed.data, &board::OTHER_SPEED_CFG_DESCR);
        assert!(invalid.is_none());
    }

    #[test]
    fn hid_state_tracks_interfaces_separately() {
        // Assemble: Zeroed HID state.
        let mut state = HidInterfaceState::new();

        // Act: Sets idle and protocol on distinct interfaces.
        state.set_idle(0, 0x0A);
        state.set_protocol(0, 0x01);
        state.set_idle(1, 0x05);
        state.set_protocol(1, 0x00);

        // Assert: Each interface keeps its own values.
        assert_eq!(state.get_idle(0), 0x0A);
        assert_eq!(state.get_protocol(0), 0x01);
        assert_eq!(state.get_idle(1), 0x05);
        assert_eq!(state.get_protocol(1), 0x00);
    }
}
