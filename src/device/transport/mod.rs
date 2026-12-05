//! Transports over `embedded-io` byte streams.
//!
//! - [`BlockingDevice`] (blocking)
//! - `AsyncDevice` (feature `async`): async
//! - `AsyncSender` / `AsyncReceiver` (feature `async`): split async halves
//!
//! All transports are generic over [`Codec`], so the byte
//! stream and the wire format are independent choices.

mod blocking;
pub use blocking::BlockingDevice;

#[cfg(feature = "async")]
mod asynchronous;
#[cfg(feature = "async")]
pub use asynchronous::AsyncDevice;

#[cfg(feature = "async")]
mod split;
#[cfg(feature = "async")]
pub use split::{AsyncReceiver, AsyncSender};

use crate::device::codec::Codec;
use crate::frame::CanFrame;

const RX_BUFFER_SIZE: usize = 1024;

/// Scratch buffer size used by transports to encode a configuration frame.
pub const MAX_CONFIG_SIZE: usize = 64;
/// Scratch buffer size used by transports to encode a data frame.
pub const MAX_FRAME_SIZE: usize = 64;

/// Fixed-size receive buffer shared by all devices (allocation-free).
pub(crate) struct RxBuffer {
    buf: [u8; RX_BUFFER_SIZE],
    len: usize,
}

impl RxBuffer {
    pub(crate) const fn new() -> Self {
        Self {
            buf: [0u8; RX_BUFFER_SIZE],
            len: 0,
        }
    }

    pub(crate) fn len(&self) -> usize {
        self.len
    }

    pub(crate) fn as_slice(&self) -> &[u8] {
        &self.buf[..self.len]
    }

    /// Append bytes, discarding the oldest ones if the buffer would overflow.
    pub(crate) fn extend_from_slice(&mut self, data: &[u8]) {
        let data = if data.len() > RX_BUFFER_SIZE {
            &data[data.len() - RX_BUFFER_SIZE..]
        } else {
            data
        };

        if self.len + data.len() > RX_BUFFER_SIZE {
            let overflow = self.len + data.len() - RX_BUFFER_SIZE;
            self.buf.copy_within(overflow..self.len, 0);
            self.len -= overflow;
        }

        let start = self.len;
        self.buf[start..start + data.len()].copy_from_slice(data);
        self.len += data.len();
    }

    pub(crate) fn consume(&mut self, n: usize) {
        let n = n.min(self.len);
        self.buf.copy_within(n..self.len, 0);
        self.len -= n;
    }
}

/// Try to decode one frame with `codec`, consuming any junk before it.
///
/// Returns `None` when more bytes are required.
pub(crate) fn try_parse<C: Codec>(codec: &C, rx: &mut RxBuffer) -> Option<CanFrame> {
    loop {
        let before = rx.len();
        let (consumed, frame) = codec.decode(rx.as_slice());
        if consumed > 0 {
            rx.consume(consumed);
        }
        if frame.is_some() {
            return frame;
        }
        if rx.len() == before {
            return None;
        }
    }
}
