//! Split async transport: write and read halves.

use super::asynchronous::write_frame;
use super::{try_parse, RxBuffer, MAX_CONFIG_SIZE};
use crate::device::codec::Codec;
use crate::error::Error;
use crate::frame::CanFrame;
use defmt_or_log::trace;
use defmt_or_log::wrappers::Hex;
use embedded_can::Frame;

/// Write half of a split async device.
pub struct AsyncSender<C, T> {
    codec: C,
    transport: T,
}

impl<C, T> AsyncSender<C, T>
where
    C: Codec,
    T: embedded_io_async::Write,
    T::Error: Into<Error>,
{
    /// Wrap a write-only transport.
    pub fn new(transport: T, codec: C) -> Self {
        Self { codec, transport }
    }

    /// Send the adapter configuration (settings) frame.
    pub async fn send_config(&mut self, config: &C::Config) -> Result<(), Error> {
        let mut buf = [0u8; MAX_CONFIG_SIZE];
        let len = self.codec.encode_config(config, &mut buf)?;
        self.transport
            .write_all(&buf[..len])
            .await
            .map_err(Into::into)?;
        self.transport.flush().await.map_err(Into::into)?;
        Ok(())
    }

    /// Send any [`embedded_can::Frame`].
    pub async fn send(&mut self, frame: &impl Frame) -> Result<(), Error> {
        write_frame(&self.codec, &mut self.transport, frame).await
    }

    /// Recover the underlying transport and codec.
    pub fn into_inner(self) -> (T, C) {
        (self.transport, self.codec)
    }
}

/// Read half of a split async device.
pub struct AsyncReceiver<C, T> {
    codec: C,
    transport: T,
    rx: RxBuffer,
}

impl<C, T> AsyncReceiver<C, T>
where
    C: Codec,
    T: embedded_io_async::Read,
    T::Error: Into<Error>,
{
    /// Wrap a read-only transport.
    pub fn new(transport: T, codec: C) -> Self {
        Self {
            codec,
            transport,
            rx: RxBuffer::new(),
        }
    }

    /// Return the next buffered frame without waiting, if one is available.
    pub fn try_recv(&mut self) -> Result<Option<CanFrame>, Error> {
        Ok(try_parse(&self.codec, &mut self.rx))
    }

    /// Wait for the next frame.
    pub async fn recv(&mut self) -> Result<CanFrame, Error> {
        loop {
            if let Some(msg) = try_parse(&self.codec, &mut self.rx) {
                return Ok(msg);
            }

            let mut temp = [0u8; 256];
            let n = self.transport.read(&mut temp).await.map_err(Into::into)?;
            if n == 0 {
                return Err(Error::Closed);
            }
            trace!("RX raw: {}", Hex(&temp[..n]));
            self.rx.extend_from_slice(&temp[..n]);
        }
    }

    /// Recover the underlying transport and codec.
    pub fn into_inner(self) -> (T, C) {
        (self.transport, self.codec)
    }
}
