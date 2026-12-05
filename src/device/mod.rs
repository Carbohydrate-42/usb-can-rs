//! Device abstraction, split into **encoding** and **transport**.
//!
//! - [`codec`] — the encoding side: the [`Codec`] trait plus the Waveshare
//!   USB-CAN-A implementation ([`codec::waveshare_usb_can_a`]). Codecs are
//!   pure byte <-> frame transformations and do no I/O.
//! - [`transport`] — the transport side over `embedded-io` byte streams:
//!   - [`transport::BlockingDevice`] (blocking)
//!   - `transport::AsyncDevice` (feature `async`): async
//!   - `transport::AsyncSender` / `transport::AsyncReceiver` (feature `async`):
//!     split async halves for concurrent TX/RX
//!
//! Every transport is generic over any [`Codec`], so the device types are not
//! tied to a specific firmware wire format.

pub mod codec;
pub mod transport;

pub use codec::Codec;
pub use transport::BlockingDevice;

#[cfg(feature = "async")]
pub use transport::{AsyncDevice, AsyncReceiver, AsyncSender};

// Keep the codec implementation reachable under the historical path.
pub use codec::waveshare_usb_can_a;
