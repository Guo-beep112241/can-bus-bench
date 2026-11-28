//! CAN frames with a standard ID, the only kind any bus here carries: `Frame`, a classic frame of
//! up to 8 bytes, and `FdFrame`, a CAN FD frame of up to 64 bytes. `motor` and `link` build and
//! read these, not the HAL's frames, so they build and test on the host; `dm-mc02` converts
//! between the two where it opens a bus. An `FdFrame` is its own type, with no conversion from a
//! `Frame`, so what goes out as FD is always chosen, never converted into.
//!
//! Each device also declares the IDs it puts on a bus as `Use`s, so a board can check each bus
//! when it builds: `check` fails the build when two devices would send or answer on one ID, fill
//! one slot of a shared frame, or when an FD frame would share a bus with a device that cannot
//! tolerate one.

#![no_std]
#![forbid(unsafe_code)]

#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub struct Frame {
    id: u16,
    len: u8,
    data: [u8; 8],
}

impl Frame {
    /// `None` when `id` does not fit 11 bits or `data` is longer than 8 bytes.
    pub fn new(id: u16, data: &[u8]) -> Option<Self> {
        if id > 0x7FF || data.len() > 8 {
            return None;
        }
        let mut bytes = [0; 8];
        bytes[..data.len()].copy_from_slice(data);
        Some(Self {
            id,
            len: data.len() as u8,
            data: bytes,
        })
    }

    /// A full 8-byte frame, which cannot fail on its length.
    ///
    /// # Panics
    ///
    /// When `id` does not fit 11 bits. Device callers pass a fixed ID or one their constructor
    /// checked.
    pub const fn from_array(id: u16, data: [u8; 8]) -> Self {
        assert!(id <= 0x7FF, "CAN ID must fit 11 bits");
        Self { id, len: 8, data }
    }

    pub const fn id(&self) -> u16 {
        self.id
    }

    pub fn data(&self) -> &[u8] {
        &self.data[..usize::from(self.len)]
    }
}

/// A CAN FD frame with a standard ID, sent with bit-rate switching: its data phase runs faster
/// than the bus's arbitration. A device that cannot tolerate FD answers each one with an error
/// frame, destroying it, so only a bus whose every device tolerates FD may carry one: its sender
/// declares it as `Use::FdFrame`, and `check` holds the rest.
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub struct FdFrame {
    id: u16,
    len: u8,
    data: [u8; 64],
}

impl FdFrame {
    /// `None` when `id` does not fit 11 bits or `data` is not a length an FD frame can have: 0 to
    /// 8, 12, 16, 20, 24, 32, 48 or 64 bytes.
    pub fn new(id: u16, data: &[u8]) -> Option<Self> {
        let len = data.len();
        let valid = len <= 8 || matches!(len, 12 | 16 | 20 | 24 | 32 | 48 | 64);
        if id > 0x7FF || !valid {
            return None;
        }
        let mut bytes = [0; 64];
        bytes[..len].copy_from_slice(data);
        Some(Self {
            id,
            len: len as u8,
            data: bytes,
        })
    }

    pub const fn id(&self) -> u16 {
        self.id
    }

    pub fn data(&self) -> &[u8] {
        &self.data[..usize::from(self.len)]
    }
}

/// One ID a device puts on a bus, for `check`.
#[derive(Clone, Copy)]
pub enum Use {
    /// A classic frame with its own ID: no other device may use the ID, whichever way it goes.
    /// `fd_tolerant`: its device keeps working when an FD frame crosses the bus.
    Frame { id: u16, fd_tolerant: bool },
    /// Slot `slot` of an 8-byte classic frame shared by several devices: whatever sends it fills
    /// every device's slot in one frame, since each device keeps the last frame it saw and a frame
    /// with only one slot filled zeroes the others. No other device may use the slot, nor the ID as
    /// a frame of its own. `fd_tolerant` as for `Frame`.
    Slot {
        id: u16,
        slot: u8,
        fd_tolerant: bool,
    },
    /// An `FdFrame` with its own ID, which every other device on the bus must tolerate.
    FdFrame { id: u16 },
}

impl Use {
    const fn id(&self) -> u16 {
        match *self {
            Use::Frame { id, .. } | Use::Slot { id, .. } | Use::FdFrame { id } => id,
        }
    }

    /// Whether this use's device keeps working when an FD frame crosses the bus.
    const fn fd_tolerant(&self) -> bool {
        match *self {
            Use::Frame { fd_tolerant, .. } | Use::Slot { fd_tolerant, .. } => fd_tolerant,
            Use::FdFrame { .. } => true,
        }
    }
}

/// Panics, which in a `const` fails the build, when two of `uses` clash: one ID used as two
/// frames, or as a frame and a shared frame, or one slot used twice. Also when an ID does not fit
/// 11 bits, a slot is past the frame's 8 bytes of four 2-byte slots, or an FD frame shares the bus
/// with a device that cannot tolerate one.
pub const fn check(uses: &[Use]) {
    let mut fd = false;
    let mut intolerant = false;
    let mut i = 0;
    while i < uses.len() {
        let a = uses[i];
        fd |= matches!(a, Use::FdFrame { .. });
        intolerant |= !a.fd_tolerant();
        assert!(a.id() <= 0x7FF, "a CAN ID does not fit 11 bits");
        if let Use::Slot { slot, .. } = a {
            assert!(slot < 4, "a shared frame has four slots, 0 to 3");
        }
        let mut j = i + 1;
        while j < uses.len() {
            let b = uses[j];
            if a.id() == b.id() {
                match (a, b) {
                    (Use::Slot { slot: sa, .. }, Use::Slot { slot: sb, .. }) => {
                        assert!(sa != sb, "two devices on one bus fill the same slot");
                    }
                    _ => panic!("two devices on one bus use the same CAN ID"),
                }
            }
            j += 1;
        }
        i += 1;
    }
    assert!(
        !(fd && intolerant),
        "an FD frame shares a bus with a device that cannot tolerate FD"
    );
}

#[cfg(test)]
mod tests {
    use super::*;

    const fn frame(id: u16) -> Use {
        Use::Frame {
            id,
            fd_tolerant: true,
        }
    }

    const fn slot(id: u16, slot: u8) -> Use {
        Use::Slot {
            id,
            slot,
            fd_tolerant: false,
        }
    }

    const fn fd(id: u16) -> Use {
        Use::FdFrame { id }
    }

    #[test]
    fn distinct_ids_and_slots_pass() {
        check(&[frame(0x201), slot(0x200, 0), slot(0x200, 2), frame(0x203)]);
    }

    #[test]
    #[should_panic(expected = "same CAN ID")]
    fn one_id_as_two_frames_fails() {
        check(&[frame(0x205), frame(0x201), frame(0x205)]);
    }

    #[test]
    #[should_panic(expected = "same CAN ID")]
    fn one_id_as_a_frame_and_a_shared_frame_fails() {
        check(&[slot(0x200, 0), frame(0x200)]);
    }

    #[test]
    #[should_panic(expected = "same slot")]
    fn one_slot_twice_fails() {
        check(&[slot(0x200, 2), slot(0x1FE, 2), slot(0x200, 2)]);
    }

    #[test]
    #[should_panic(expected = "11 bits")]
    fn an_id_past_11_bits_fails() {
        check(&[frame(0x800)]);
    }

    #[test]
    #[should_panic(expected = "four slots")]
    fn a_slot_past_3_fails() {
        check(&[slot(0x200, 4)]);
    }

    #[test]
    fn fd_frames_among_tolerant_devices_pass() {
        check(&[frame(0x01), frame(0x11), fd(0x0A0), fd(0x0A1)]);
    }

    #[test]
    #[should_panic(expected = "cannot tolerate FD")]
    fn an_fd_frame_beside_a_dji_slot_fails() {
        check(&[frame(0x01), slot(0x1FE, 0), fd(0x0A0)]);
    }

    #[test]
    #[should_panic(expected = "cannot tolerate FD")]
    fn an_fd_frame_beside_an_intolerant_frame_fails() {
        let intolerant = Use::Frame {
            id: 0x205,
            fd_tolerant: false,
        };
        check(&[fd(0x0A0), intolerant]);
    }

    #[test]
    #[should_panic(expected = "same CAN ID")]
    fn an_fd_frame_on_a_used_id_fails() {
        check(&[frame(0x0A0), fd(0x0A0)]);
    }

    #[test]
    fn fd_frames_take_only_fd_lengths() {
        for len in [0, 1, 8, 12, 16, 20, 24, 32, 48, 64] {
            let frame = FdFrame::new(0x0A0, &[7; 64][..len]).unwrap();
            assert_eq!(frame.data(), &[7; 64][..len]);
        }
        for len in [9, 10, 11, 13, 47, 63] {
            assert!(FdFrame::new(0x0A0, &[0; 64][..len]).is_none());
        }
        assert!(FdFrame::new(0x800, &[]).is_none());
    }

    #[test]
    fn a_frame_from_an_array_equals_the_checked_frame() {
        let data = [1, 2, 3, 4, 5, 6, 7, 8];
        assert_eq!(
            Frame::from_array(0x7FF, data),
            Frame::new(0x7FF, &data).unwrap()
        );
    }

    #[test]
    #[should_panic(expected = "11 bits")]
    fn a_frame_from_an_array_past_11_bits_fails() {
        Frame::from_array(0x800, [0; 8]);
    }
}
