//! Bus identities and the classic/FD transport boundary.
//!
//! The test loop still works on classic 8-byte `Frame`s. An FD bus carries the same payload in an
//! `FdFrame`, so the firmware converts at the transport edge instead of teaching every protocol
//! about FD. Payloads longer than eight bytes have no protocol here and are rejected.

use can_frame::{FdFrame, Frame};

/// A conservative standard 8-byte classic frame, including stuffing and the inter-frame space.
pub const CLASSIC_FRAME_BITS: u32 = 120;

/// An 8-byte FD frame with bit-rate switching, in nominal-bit equivalents at 1 Mbit/s.
///
/// The arbitration and control fields run at 1 Mbit/s, the data and CRC at 5 Mbit/s; the measured
/// frame is about 52 us, rounded up to 60 us for stuffing and scheduling margin.
pub const FD_8BYTE_FRAME_BITS: u32 = 60;

/// One physical CAN bus on the board.
#[derive(Clone, Copy, PartialEq, Eq, Debug, Default)]
pub enum Bus {
    #[default]
    Can1,
    Can2,
    Can3,
}

impl Bus {
    pub const ALL: [Self; 3] = [Self::Can1, Self::Can2, Self::Can3];

    pub const fn index(self) -> usize {
        match self {
            Self::Can1 => 0,
            Self::Can2 => 1,
            Self::Can3 => 2,
        }
    }

    /// The number the USB protocol and GUI use.
    pub const fn number(self) -> u8 {
        self.index() as u8 + 1
    }

    pub const fn key(self) -> &'static str {
        match self {
            Self::Can1 => "CAN1",
            Self::Can2 => "CAN2",
            Self::Can3 => "CAN3",
        }
    }

    pub const fn kind(self) -> BusKind {
        match self {
            Self::Can1 => BusKind::Classic,
            Self::Can2 | Self::Can3 => BusKind::Fd,
        }
    }

    pub const fn slots(self) -> usize {
        match self {
            Self::Can1 => 64,
            Self::Can2 | Self::Can3 => 32,
        }
    }

    /// Parse `CAN1`/`CAN2`/`CAN3` or `1`/`2`/`3`, ignoring ASCII case.
    pub fn from_token(token: &str) -> Option<Self> {
        if token == "1" || token.eq_ignore_ascii_case("CAN1") {
            Some(Self::Can1)
        } else if token == "2" || token.eq_ignore_ascii_case("CAN2") {
            Some(Self::Can2)
        } else if token == "3" || token.eq_ignore_ascii_case("CAN3") {
            Some(Self::Can3)
        } else {
            None
        }
    }
}

#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub enum BusKind {
    Classic,
    Fd,
}

impl BusKind {
    pub const fn is_fd(self) -> bool {
        matches!(self, Self::Fd)
    }

    /// Frame cost in nominal-bit equivalents at 1 Mbit/s, used for bus-load accounting.
    pub const fn frame_bits(self) -> u32 {
        match self {
            Self::Classic => CLASSIC_FRAME_BITS,
            Self::Fd => FD_8BYTE_FRAME_BITS,
        }
    }

    pub const fn key(self) -> &'static str {
        match self {
            Self::Classic => "CLASSIC",
            Self::Fd => "FD",
        }
    }
}

/// A set of enabled buses, used by the firmware and GUI.
#[derive(Clone, Copy, PartialEq, Eq, Default)]
pub struct BusMask(u8);

impl BusMask {
    pub const NONE: Self = Self(0);
    pub const ALL: Self = Self(0b111);

    pub const fn only(bus: Bus) -> Self {
        Self(1 << bus.index())
    }

    pub const fn contains(self, bus: Bus) -> bool {
        self.0 & (1 << bus.index()) != 0
    }

    pub fn set(&mut self, bus: Bus, enabled: bool) {
        if enabled {
            self.0 |= 1 << bus.index();
        } else {
            self.0 &= !(1 << bus.index());
        }
    }

    pub const fn bits(self) -> u8 {
        self.0
    }

    pub fn iter(self) -> impl Iterator<Item = Bus> {
        Bus::ALL.into_iter().filter(move |bus| self.contains(*bus))
    }
}

/// Wrap an 8-byte classic payload in an FD frame.
pub fn to_fd(frame: &Frame) -> Option<FdFrame> {
    FdFrame::new(frame.id(), frame.data())
}

/// Unwrap an FD frame only when its payload still fits the classic protocol.
pub fn to_classic(frame: &FdFrame) -> Option<Frame> {
    Frame::new(frame.id(), frame.data())
}
