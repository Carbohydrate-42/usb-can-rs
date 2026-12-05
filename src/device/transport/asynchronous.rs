//! Async transport over a single full-duplex `embedded-io-async` stream.

use super::{try_parse, RxBuffer, MAX_CONFIG_SIZE, MAX_FRAME_SIZE};
use crate::device::codec::Codec;
use crate::error::Error;
use crate::frame::CanFrame;
use defmt_or_log::trace;
use defmt_or_log::wrappers::Hex;
use embedded_can::Frame;

pub(super) async fn write_frame<C, T>(
    codec: &C,
    transport: &mut T,
    frame: &impl Frame,
) -> Result<(), Error>
where
    C: Codec,
    T: embedded_io_async::Write,
    T::Error: Into<Error>,
{
    let mut buf = [0u8; MAX_FRAME_SIZE];
    let len = codec.encode_frame(frame, &mut buf)?;
    transport.write_all(&buf[..len]).await.map_err(Into::into)?;
    transport.flush().await.map_err(Into::into)?;
    Ok(())
}

/// Async device over a single full-duplex [`embedded_io_async`] transport.
///
/// For concurrent TX/RX, split the transport in your runtime and use
/// [`AsyncSender`](super::AsyncSender) / [`AsyncReceiver`](super::AsyncReceiver)
/// instead.
pub struct AsyncDevice<C, T> {
    codec: C,
    transport: T,
    rx: RxBuffer,
}

impl<C, T> AsyncDevice<C, T>
where
    C: Codec,
    T: embedded_io_async::Read + embedded_io_async::Write,
    T::Error: Into<Error>,
{
    /// Create a device and send the initial configuration frame.
    ///
    /// Some adapters need a short delay (~100 ms) before the first frame;
    /// insert one in the caller if your device requires it.
    pub async fn open(mut transport: T, codec: C, config: &C::Config) -> Result<Self, Error> {
        let mut buf = [0u8; MAX_CONFIG_SIZE];
        let len = codec.encode_config(config, &mut buf)?;
        transport.write_all(&buf[..len]).await.map_err(Into::into)?;
        transport.flush().await.map_err(Into::into)?;

        Ok(Self {
            codec,
            transport,
            rx: RxBuffer::new(),
        })
    }

    /// Send any [`embedded_can::Frame`].
    pub async fn send(&mut self, frame: &impl Frame) -> Result<(), Error> {
        write_frame(&self.codec, &mut self.transport, frame).await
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
