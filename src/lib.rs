//! USB-CAN adapter driver.
//!
//! The core is `no_std` compatible and allocation-free. Everything is built
//! around [`embedded_can`] for CAN and [`embedded_io`] for transports:
//!
//! - [`device::BlockingDevice`] takes any blocking [`embedded_io::Read`] +
//!   [`embedded_io::Write`] transport and implements
//!   [`embedded_can::blocking::Can`]
//! - with the `async` feature, `AsyncDevice` (and the
//!   `AsyncSender` / `AsyncReceiver` halves) take any
//!   `embedded_io_async::Read` / `embedded_io_async::Write` transport
//!
//! The two crates are re-exported as [`embedded_io`] and `embedded_io_async`,
//! so transport adapters can be written without adding direct dependencies.
//!
//! - [`device::codec`] — encoding: the [`device::Codec`] trait and the
//!   Waveshare USB-CAN-A implementation
//!   ([`device::codec::waveshare_usb_can_a`])
//! - [`device::transport`] — blocking / async / split transports
//! - [`CanFrame`] — the owned frame type returned by devices
//!
//! Logging backend is selectable via `log` or `defmt` features (mutually
//! exclusive; enabling both is a compile error; neither = no logs). The
//! macros come from `defmt-or-log`.

#![cfg_attr(not(feature = "std"), no_std)]

mod error;
mod frame;

pub mod device;

// Re-export the transport crates so adapters don't need a direct dependency.
pub use embedded_io;
#[cfg(feature = "async")]
pub use embedded_io_async;

// Re-export embedded-can CAN types (Frame trait + ID types)
pub use embedded_can::{ExtendedId, Frame, Id, StandardId};

// Re-export our types
#[cfg(feature = "async")]
pub use device::{AsyncDevice, AsyncReceiver, AsyncSender};
pub use device::{BlockingDevice, Codec};
pub use error::Error;
pub use frame::CanFrame;
