//! Waveshare USB-CAN-A wire format.
//!
//! Reference: Waveshare secondary-development serial-to-CAN protocol
//! definition:
//! - EN: <https://www.waveshare.com/wiki/Secondary_Development_Serial_Conversion_Definition_of_CAN_Protocol>
//! - CN: <https://www.waveshare.net/wiki/二次开发—串行转换CAN协议的定义>

use defmt_or_log::debug;
use defmt_or_log::wrappers::Hex;

use super::Codec;
use crate::error::Error;
use crate::frame::CanFrame;
use embedded_can::Frame;

/// USB-CAN command frame size.
pub const CMD_FRAME_SIZE: usize = 20;
/// USB-CAN data frame header size (0xAA + info + id).
pub const DATA_FRAME_HEADER_SIZE: usize = 4;
/// USB-CAN data frame footer byte.
pub const FRAME_FOOTER: u8 = 0x55;
/// USB-CAN command frame marker.
pub const CMD_FRAME_MARKER: u8 = 0x55;
/// USB-CAN frame start byte.
pub const FRAME_START: u8 = 0xAA;
/// Max wire size of a data frame: header(2) + id(4, extended) + data(8) + footer(1).
pub const DATA_FRAME_MAX_SIZE: usize = 15;
/// Min wire size of a data frame: header(2) + id(2, standard) + footer(1).
pub const DATA_FRAME_MIN_SIZE: usize = DATA_FRAME_HEADER_SIZE + 1;

// ============================================
// Protocol-specific configuration types
// ============================================

/// CAN bus speed options.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[repr(u8)]
pub enum CanSpeed {
    /// 1 Mbps
    Bps1000000 = 0x01,
    /// 800 Kbps
    Bps800000 = 0x02,
    /// 500 Kbps
    Bps500000 = 0x03,
    /// 400 Kbps
    Bps400000 = 0x04,
    /// 250 Kbps
    Bps250000 = 0x05,
    /// 200 Kbps
    Bps200000 = 0x06,
    /// 125 Kbps
    Bps125000 = 0x07,
    /// 100 Kbps
    Bps100000 = 0x08,
    /// 50 Kbps
    Bps50000 = 0x09,
    /// 20 Kbps
    Bps20000 = 0x0a,
    /// 10 Kbps
    Bps10000 = 0x0b,
    /// 5 Kbps
    Bps5000 = 0x0c,
}

/// Error when parsing CAN speed.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct InvalidCanSpeed(pub u32);

impl core::fmt::Display for InvalidCanSpeed {
    fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        write!(f, "Invalid CAN speed: {}", self.0)
    }
}

#[cfg(feature = "std")]
impl std::error::Error for InvalidCanSpeed {}

impl TryFrom<u32> for CanSpeed {
    type Error = InvalidCanSpeed;

    fn try_from(value: u32) -> Result<Self, Self::Error> {
        match value {
            1000000 => Ok(CanSpeed::Bps1000000),
            800000 => Ok(CanSpeed::Bps800000),
            500000 => Ok(CanSpeed::Bps500000),
            400000 => Ok(CanSpeed::Bps400000),
            250000 => Ok(CanSpeed::Bps250000),
            200000 => Ok(CanSpeed::Bps200000),
            125000 => Ok(CanSpeed::Bps125000),
            100000 => Ok(CanSpeed::Bps100000),
            50000 => Ok(CanSpeed::Bps50000),
            20000 => Ok(CanSpeed::Bps20000),
            10000 => Ok(CanSpeed::Bps10000),
            5000 => Ok(CanSpeed::Bps5000),
            _ => Err(InvalidCanSpeed(value)),
        }
    }
}

impl CanSpeed {
    /// Get speed in bits per second.
    pub fn as_bps(&self) -> u32 {
        match self {
            CanSpeed::Bps1000000 => 1000000,
            CanSpeed::Bps800000 => 800000,
            CanSpeed::Bps500000 => 500000,
            CanSpeed::Bps400000 => 400000,
            CanSpeed::Bps250000 => 250000,
            CanSpeed::Bps200000 => 200000,
            CanSpeed::Bps125000 => 125000,
            CanSpeed::Bps100000 => 100000,
            CanSpeed::Bps50000 => 50000,
            CanSpeed::Bps20000 => 20000,
            CanSpeed::Bps10000 => 10000,
            CanSpeed::Bps5000 => 5000,
        }
    }
}

/// CAN bus operation mode.
///
/// These map to the two mode switches of the STM32 bxCAN peripheral
/// (loopback LBM, silent SILM). See the Waveshare USB-CAN-A protocol
/// documentation for the wire values.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[repr(u8)]
pub enum CanMode {
    /// Normal mode: transmit and receive on the bus. Requires at least one
    /// other working CAN node on the bus to ACK transmitted frames.
    Normal = 0x00,
    /// Loopback mode: transmitted frames are fed back internally to the
    /// receiver, but the TX pin still drives the bus and frames still need
    /// a bus partner's ACK. NOT suitable for standalone self-tests without
    /// a CAN bus; use [`CanMode::LoopbackSilent`] for that.
    Loopback = 0x01,
    /// Silent mode: receive-only bus monitoring. Never drives the bus
    /// (not even ACK bits), so it cannot disturb the network being observed.
    Silent = 0x02,
    /// Loopback + silent mode ("hot self-test"): internal self-reception
    /// without touching the bus - no ACK, termination resistor, or bus
    /// partner needed. Use this to verify TX/RX paths on a single adapter.
    LoopbackSilent = 0x03,
}

/// Configuration of the USB-CAN-A adapter.
#[derive(Debug, Clone)]
pub struct Config {
    /// CAN bus speed.
    pub can_speed: CanSpeed,
    /// CAN operation mode.
    pub can_mode: CanMode,
    /// Use extended (29-bit) CAN IDs instead of standard (11-bit) ones.
    pub extended_ids: bool,
    /// Filter ID (default: 0 - no filtering).
    pub filter_id: u32,
    /// Mask ID (default: 0 - no masking).
    pub mask_id: u32,
    /// Enable CAN automatic retransmission (default: true).
    pub auto_retransmit: bool,
}

impl Default for Config {
    fn default() -> Self {
        Self {
            can_speed: CanSpeed::Bps500000,
            can_mode: CanMode::Normal,
            extended_ids: false,
            filter_id: 0,
            mask_id: 0,
            auto_retransmit: true,
        }
    }
}

impl Config {
    /// Build the settings/command frame for USB-CAN adapter configuration.
    ///
    /// Frame format (20 bytes):
    /// - Byte 0: 0xAA (start)
    /// - Byte 1: 0x55 (command marker)
    /// - Byte 2: 0x12 (command type)
    /// - Byte 3: speed
    /// - Byte 4: ID type (0x01 = standard, 0x02 = extended)
    /// - Byte 5-8: filter_id (little endian)
    /// - Byte 9-12: mask_id (little endian)
    /// - Byte 13: mode
    /// - Byte 14: 0x00 = auto-retransmit, 0x01 = disable auto-retransmit
    /// - Byte 15-18: reserved (0)
    /// - Byte 19: checksum
    pub fn settings_frame(&self) -> [u8; CMD_FRAME_SIZE] {
        let mut frame = [0u8; CMD_FRAME_SIZE];

        frame[0] = FRAME_START;
        frame[1] = CMD_FRAME_MARKER;
        frame[2] = 0x12;
        frame[3] = self.can_speed as u8;
        frame[4] = if self.extended_ids { 0x02 } else { 0x01 };

        frame[5..9].copy_from_slice(&self.filter_id.to_le_bytes());
        frame[9..13].copy_from_slice(&self.mask_id.to_le_bytes());

        frame[13] = self.can_mode as u8;
        frame[14] = if self.auto_retransmit { 0x00 } else { 0x01 };

        frame[19] = checksum(&frame[2..19]);
        frame
    }

    /// Encode the settings frame into a caller-provided buffer.
    pub fn encode_into(&self, out: &mut [u8]) -> Result<usize, Error> {
        if out.len() < CMD_FRAME_SIZE {
            return Err(Error::BufferTooSmall);
        }
        out[..CMD_FRAME_SIZE].copy_from_slice(&self.settings_frame());
        Ok(CMD_FRAME_SIZE)
    }
}

/// Wrapping sum of `data`, used as the command-frame checksum.
fn checksum(data: &[u8]) -> u8 {
    data.iter().fold(0u8, |sum, &byte| sum.wrapping_add(byte))
}

// ============================================
// Wire parsing
// ============================================

/// Outcome of parsing one frame from the front of a byte buffer.
#[derive(Debug)]
pub enum ParseOutcome {
    /// A complete frame and the number of wire bytes it occupies.
    Frame(CanFrame, usize),
    /// The buffer starts with a valid header but holds only part of the frame;
    /// more bytes are required.
    Incomplete,
    /// No frame starts at this position; skip one byte and try again.
    Invalid,
}

// ============================================
// Codec
// ============================================

/// USB-CAN-A wire format.
#[derive(Debug, Clone, Copy, Default)]
pub struct WaveshareUsbCanA;

impl WaveshareUsbCanA {
    /// Parse one frame from the front of `buffer`.
    ///
    /// Does not scan for a start byte: `buffer` must begin with `0xAA`.
    /// [`ParseOutcome::Incomplete`] means more bytes are needed, while
    /// [`ParseOutcome::Invalid`] means the caller should skip one byte and
    /// retry.
    pub fn parse(buffer: &[u8]) -> ParseOutcome {
        if buffer.len() < DATA_FRAME_MIN_SIZE {
            return ParseOutcome::Incomplete;
        }
        if buffer[0] != FRAME_START {
            return ParseOutcome::Invalid;
        }

        let info = buffer[1];
        let frame_type_nibble = info >> 4;

        // Only 0xC..=0xF are valid data/remote frame markers
        if !(0xC..=0xF).contains(&frame_type_nibble) {
            return ParseOutcome::Invalid;
        }

        let is_extended = frame_type_nibble >= 0xE;
        let rtr = (frame_type_nibble & 0x1) != 0;
        let dlc = (info & 0x0F) as usize;
        if dlc > 8 {
            return ParseOutcome::Invalid;
        }

        let id_len = if is_extended { 4 } else { 2 };
        let payload_len = if rtr { 0 } else { dlc };
        let frame_len = 2 + id_len + payload_len + 1;

        if buffer.len() < frame_len {
            return ParseOutcome::Incomplete;
        }
        if buffer[frame_len - 1] != FRAME_FOOTER {
            return ParseOutcome::Invalid;
        }

        // Extract ID (little endian)
        let mut id_bytes = [0u8; 4];
        id_bytes[..id_len].copy_from_slice(&buffer[2..2 + id_len]);
        let Some(id) = CanFrame::id_from_wire(is_extended, u32::from_le_bytes(id_bytes)) else {
            return ParseOutcome::Invalid;
        };

        let data_start = 2 + id_len;
        let frame = if rtr {
            CanFrame::new_remote(id, dlc)
        } else {
            CanFrame::new(id, &buffer[data_start..data_start + dlc])
        };
        let Some(frame) = frame else {
            return ParseOutcome::Invalid;
        };

        ParseOutcome::Frame(frame, frame_len)
    }

    fn parse_next_frame(buffer: &[u8]) -> (usize, Option<CanFrame>) {
        let mut offset = 0;

        while buffer.len() - offset >= DATA_FRAME_MIN_SIZE {
            match Self::parse(&buffer[offset..]) {
                ParseOutcome::Frame(frame, len) => {
                    debug!(
                        "Parsed frame: id=0x{:03x}, extended={}, rtr={}, dlc={}, data={}",
                        CanFrame::raw_id(frame.id()),
                        frame.is_extended(),
                        frame.is_remote_frame(),
                        frame.dlc(),
                        Hex(frame.data())
                    );

                    return (offset + len, Some(frame));
                }
                ParseOutcome::Incomplete => break,
                ParseOutcome::Invalid => offset += 1,
            }
        }

        (offset, None)
    }
}

impl Codec for WaveshareUsbCanA {
    type Config = Config;

    /// Encode the adapter configuration into `out`.
    fn encode_config(&self, config: &Config, out: &mut [u8]) -> Result<usize, Error> {
        config.encode_into(out)
    }

    /// Encode any [`embedded_can::Frame`] into `out`.
    ///
    /// Frame format:
    /// - Byte 0: 0xAA (start)
    /// - Byte 1: 0xC0 | (is_extended << 5) | (rtr << 4) | dlc
    /// - Byte 2..: ID (little endian, 2 bytes standard / 4 bytes extended)
    /// - Then: Data (absent for remote frames)
    /// - Last: 0x55 (footer)
    fn encode_frame(&self, frame: &impl Frame, out: &mut [u8]) -> Result<usize, Error> {
        let dlc = frame.dlc();
        if dlc > 8 {
            return Err(Error::InvalidDlc(dlc as u8));
        }

        let is_extended = frame.is_extended();
        let rtr = frame.is_remote_frame();
        let id_len = if is_extended { 4 } else { 2 };
        let payload_len = if rtr { 0 } else { dlc };
        let total = 2 + id_len + payload_len + 1;

        if out.len() < total {
            return Err(Error::BufferTooSmall);
        }
        if !rtr && frame.data().len() < dlc {
            return Err(Error::InvalidDlc(dlc as u8));
        }

        out[0] = FRAME_START;

        // Info byte: 0xC0 | extended | rtr | dlc
        let mut info: u8 = 0xC0;
        if is_extended {
            info |= 0x20;
        }
        if rtr {
            info |= 0x10;
        }
        info |= dlc as u8;
        out[1] = info;

        // ID (little endian): standard frames use 2 bytes, extended use 4
        let raw_id = CanFrame::raw_id(frame.id());
        out[2..2 + id_len].copy_from_slice(&raw_id.to_le_bytes()[..id_len]);

        if !rtr {
            let data_start = 2 + id_len;
            out[data_start..data_start + dlc].copy_from_slice(&frame.data()[..dlc]);
        }

        out[total - 1] = FRAME_FOOTER;

        Ok(total)
    }

    fn decode(&self, buffer: &[u8]) -> (usize, Option<CanFrame>) {
        Self::parse_next_frame(buffer)
    }
}
