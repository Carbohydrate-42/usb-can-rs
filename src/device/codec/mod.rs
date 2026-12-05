//! Wire codecs: encoding CAN frames and configuration into bytes, and decoding
//! received bytes back into frames.
//!
//! Codecs perform no I/O. [`crate::device::transport`] combines a codec with an
//! `embedded-io` stream.

use crate::error::Error;
use crate::frame::CanFrame;
use embedded_can::Frame;

pub mod waveshare_usb_can_a;

/// Firmware-specific wire format.
///
/// Implementations are typically zero-sized types, e.g.
/// [`waveshare_usb_can_a::WaveshareUsbCanA`].
pub trait Codec {
    /// Adapter configuration (bitrate, mode, filters, ...).
    type Config;

    /// Encode the adapter configuration (bitrate, mode, filters, ...).
    ///
    /// Returns the number of bytes written to `out`. Transports pass a
    /// [`MAX_CONFIG_SIZE`](crate::device::transport::MAX_CONFIG_SIZE) scratch
    /// buffer; implementations that need more must return
    /// [`Error::BufferTooSmall`].
    fn encode_config(&self, config: &Self::Config, out: &mut [u8]) -> Result<usize, Error>;

    /// Encode one frame.
    ///
    /// Any [`embedded_can::Frame`] is accepted; its `dlc()` is authoritative,
    /// and remote frames carry no payload. Transports pass a
    /// [`MAX_FRAME_SIZE`](crate::device::transport::MAX_FRAME_SIZE) scratch
    /// buffer; implementations that need more must return
    /// [`Error::BufferTooSmall`].
    fn encode_frame(&self, frame: &impl Frame, out: &mut [u8]) -> Result<usize, Error>;

    /// Scan `buffer` for the next complete frame, skipping junk bytes.
    ///
    /// Returns `(consumed, frame)`: `consumed` is the number of bytes to drop
    /// from the front of the buffer, and `frame` is `Some` when a complete
    /// frame was decoded.
    fn decode(&self, buffer: &[u8]) -> (usize, Option<CanFrame>);
}
