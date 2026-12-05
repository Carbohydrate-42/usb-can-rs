//! Error type shared by wire codecs and transports.
//!
//! Implements [`embedded_can::Error`] so devices can be used wherever the
//! `embedded-can` traits require an error kind.

use core::fmt;

/// Errors produced while encoding/decoding frames or driving a transport.
#[derive(Debug)]
#[non_exhaustive]
pub enum Error {
    /// The output buffer is too small for the encoded frame.
    BufferTooSmall,
    /// Frame carries more than 8 data bytes.
    DataTooLong,
    /// DLC out of range (0..=8).
    InvalidDlc(u8),
    /// Raw CAN ID does not fit the standard/extended range.
    InvalidId(u32),
    /// Underlying I/O error.
    #[cfg(feature = "std")]
    Io(std::io::Error),
    /// The transport reported an error that carries no further detail.
    ///
    /// Useful for `no_std` `embedded-io` adapters, where there is no
    /// `std::io::Error` to wrap.
    Transport,
    /// A read timed out.
    Timeout,
    /// Transport closed / end of stream.
    Closed,
    /// A non-blocking operation would block.
    WouldBlock,
}

impl fmt::Display for Error {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Error::BufferTooSmall => f.write_str("output buffer too small"),
            Error::DataTooLong => f.write_str("data too long (max 8 bytes)"),
            Error::InvalidDlc(dlc) => write!(f, "invalid DLC {dlc}"),
            Error::InvalidId(id) => write!(f, "invalid CAN id 0x{id:X}"),
            #[cfg(feature = "std")]
            Error::Io(e) => write!(f, "I/O error: {e}"),
            Error::Transport => f.write_str("transport error"),
            Error::Timeout => f.write_str("read timeout"),
            Error::Closed => f.write_str("transport closed"),
            Error::WouldBlock => f.write_str("operation would block"),
        }
    }
}

impl embedded_can::Error for Error {
    fn kind(&self) -> embedded_can::ErrorKind {
        embedded_can::ErrorKind::Other
    }
}

impl core::error::Error for Error {
    fn source(&self) -> Option<&(dyn core::error::Error + 'static)> {
        #[cfg(feature = "std")]
        if let Error::Io(e) = self {
            return Some(e);
        }
        None
    }
}

impl embedded_io::Error for Error {
    fn kind(&self) -> embedded_io::ErrorKind {
        match self {
            Error::Timeout => embedded_io::ErrorKind::TimedOut,
            Error::Closed => embedded_io::ErrorKind::BrokenPipe,
            Error::WouldBlock | Error::Transport => embedded_io::ErrorKind::Other,
            #[cfg(feature = "std")]
            Error::Io(_) => embedded_io::ErrorKind::Other,
            _ => embedded_io::ErrorKind::InvalidInput,
        }
    }
}

#[cfg(feature = "std")]
impl From<std::io::Error> for Error {
    fn from(e: std::io::Error) -> Self {
        Error::Io(e)
    }
}
