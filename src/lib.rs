//! USB-CAN adapter driver.
//!
//! The core is `no_std` compatible and allocation-free. Everything is built
//! around [`embedded_can`] for CAN and [`embedded_io`] for transports.
//!
//! The crate is split into two layers:
//!
//! - [`codec`] — encoding: the [`Codec`] trait (configuration + frame
//!   encoding, frame decoding) and the Waveshare USB-CAN-A implementation
//!   ([`codec::waveshare_usb_can_a`]). Codecs do no I/O.
//! - [`transport`] — blocking, async, and split devices over `embedded-io` /
//!   `embedded-io-async`. Every transport is generic over any [`Codec`].
//!
//! Transport types:
//!
//! - [`BlockingDevice`] takes any blocking [`embedded_io::Read`] +
//!   [`embedded_io::Write`] stream and implements
//!   [`embedded_can::blocking::Can`]
//! - with the `async` feature, `AsyncDevice` (and the
//!   `AsyncSender` / `AsyncReceiver` halves) take any
//!   `embedded_io_async::Read` / `embedded_io_async::Write` stream
//!
//! The two IO crates are re-exported as [`embedded_io`] and
//! `embedded_io_async`, so transport adapters can be written without adding
//! direct dependencies.
//!
//! Logging backend is selectable via `log` or `defmt` features (mutually
//! exclusive; enabling both is a compile error; neither = no logs). The
//! macros come from `defmt-or-log`.

#![cfg_attr(not(feature = "std"), no_std)]

mod error;
mod frame;

pub mod codec;
pub mod transport;

// Re-export the transport crates so adapters don't need a direct dependency.
pub use embedded_io;
#[cfg(feature = "async")]
pub use embedded_io_async;

// Re-export embedded-can CAN types (Frame trait + ID types)
pub use embedded_can::{ExtendedId, Frame, Id, StandardId};

// Re-export our types
pub use codec::Codec;
pub use error::Error;
pub use frame::CanFrame;
pub use transport::BlockingDevice;
#[cfg(feature = "async")]
pub use transport::{AsyncDevice, AsyncReceiver, AsyncSender};
