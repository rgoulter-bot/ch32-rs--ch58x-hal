// HID report types and the endpoint echo helper for this example.
// The report layouts follow the WCH EVT C source, and the helper inverts
// received endpoint bytes back into the transmit buffer.

// A keyboard report holds the eight input bytes sent to the host,
// with the third byte carrying the keycode.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct KeyboardReport {
    bytes: [u8; 8],
}

impl KeyboardReport {
    // A zeroed report is created with all bytes cleared.
    pub const fn new() -> Self {
        Self { bytes: [0; 8] }
    }

    // The given keycode is stored in the keycode byte of the report.
    pub fn set_key(&mut self, key: u8) {
        self.bytes[2] = key;
    }

    // The raw report bytes are returned for copying into the endpoint buffer.
    pub fn as_bytes(&self) -> &[u8; 8] {
        &self.bytes
    }
}

// A mouse report holds the four input bytes sent to the host,
// with the first byte carrying the button state.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct MouseReport {
    bytes: [u8; 4],
}

impl MouseReport {
    // A zeroed report is created with all bytes cleared.
    pub const fn new() -> Self {
        Self { bytes: [0; 4] }
    }

    // The given button state is stored in the button byte of the report.
    pub fn set_buttons(&mut self, buttons: u8) {
        self.bytes[0] = buttons;
    }

    // The raw report bytes are returned for copying into the endpoint buffer.
    pub fn as_bytes(&self) -> &[u8; 4] {
        &self.bytes
    }
}

// Each source byte is bitwise-inverted into the destination buffer.
// The caller must guarantee that the destination is at least as long as the source.
pub fn invert_echo(dst: &mut [u8], src: &[u8]) {
    assert!(dst.len() >= src.len());
    for (d, s) in dst.iter_mut().zip(src.iter()) {
        *d = !*s;
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn keyboard_sets_key_byte() {
        // Assemble: Start with a released keyboard.
        let mut report = KeyboardReport::new();

        // Act: Sets the key code.
        report.set_key(0x1A);

        // Assert: Byte two holds the code and others stay zero.
        assert_eq!(report.as_bytes(), &[0, 0, 0x1A, 0, 0, 0, 0, 0]);
    }

    #[test]
    fn keyboard_clears_on_zero_key() {
        // Assemble: Report with a key code set.
        let mut report = KeyboardReport::new();
        report.set_key(0x1A);

        // Act: Sets the key code to zero.
        report.set_key(0x00);

        // Assert: All bytes return to zero.
        assert_eq!(report.as_bytes(), &[0; 8]);
    }

    #[test]
    fn mouse_sets_button_byte() {
        // Assemble: Zeroed mouse report.
        let mut report = MouseReport::new();

        // Act: Sets the button state.
        report.set_buttons(0x01);

        // Assert: Byte zero holds the state and others stay zero.
        assert_eq!(report.as_bytes(), &[0x01, 0, 0, 0]);
    }

    #[test]
    fn invert_echo_inverts_bytes() {
        // Assemble: Source bytes and zeroed destination.
        let src = [0x00, 0xFF, 0x55];
        let mut dst = [0u8; 3];

        // Act: Inverts the source into destination.
        invert_echo(&mut dst, &src);

        // Assert: Destination holds bitwise negation.
        assert_eq!(dst, [0xFF, 0x00, 0xAA]);
    }

    #[test]
    fn invert_echo_double_inversion_restores() {
        // Assemble: Source bytes and two scratch buffers.
        let src = [0x12, 0x34, 0xAB, 0x00, 0xFF];
        let mut once = [0u8; 5];
        let mut twice = [0u8; 5];

        // Act: Inverts twice through scratch buffers.
        invert_echo(&mut once, &src);
        invert_echo(&mut twice, &once);

        // Assert: Second inversion restores the source.
        assert_eq!(twice, src);
    }
}
