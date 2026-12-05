//! Blocking transport.

use super::{try_parse, RxBuffer, MAX_CONFIG_SIZE, MAX_FRAME_SIZE};
use crate::device::codec::Codec;
use crate::error::Error;
use crate::frame::CanFrame;
use embedded_can::Frame;

fn write_frame<C, T>(codec: &C, transport: &mut T, frame: &impl Frame) -> Result<(), Error>
where
    C: Codec,
    T: embedded_io::Write,
    T::Error: Into<Error>,
{
    let mut buf = [0u8; MAX_FRAME_SIZE];
    let len = codec.encode_frame(frame, &mut buf)?;
    transport.write_all(&buf[..len]).map_err(Into::into)?;
    transport.flush().map_err(Into::into)?;
    Ok(())
}

/// Synchronous device over an [`embedded_io`] byte transport.
///
/// Implements [`embedded_can::blocking::Can`], so it can be handed to any
/// `embedded-can` based code. `T` is any blocking byte stream, e.g. a UART
/// adapter or a serial port behind an `embedded-io` adapter.
pub struct BlockingDevice<C, T> {
    codec: C,
    transport: T,
    rx: RxBuffer,
}

impl<C, T> BlockingDevice<C, T>
where
    C: Codec,
    T: embedded_io::Read + embedded_io::Write,
    T::Error: Into<Error>,
{
    /// Create a device and send the initial configuration frame.
    pub fn new(mut transport: T, codec: C, config: &C::Config) -> Result<Self, Error> {
        let mut buf = [0u8; MAX_CONFIG_SIZE];
        let len = codec.encode_config(config, &mut buf)?;
        transport.write_all(&buf[..len]).map_err(Into::into)?;
        transport.flush().map_err(Into::into)?;

        Ok(Self {
            codec,
            transport,
            rx: RxBuffer::new(),
        })
    }

    /// Send any [`embedded_can::Frame`].
    pub fn send(&mut self, frame: &impl Frame) -> Result<(), Error> {
        write_frame(&self.codec, &mut self.transport, frame)
    }

    /// Return the next buffered frame without blocking, if one is available.
    pub fn try_recv(&mut self) -> Result<Option<CanFrame>, Error> {
        Ok(try_parse(&self.codec, &mut self.rx))
    }

    /// Block until a frame is received.
    pub fn recv(&mut self) -> Result<CanFrame, Error> {
        loop {
            if let Some(msg) = try_parse(&self.codec, &mut self.rx) {
                return Ok(msg);
            }
            let mut temp = [0u8; 256];
            let n = self.transport.read(&mut temp).map_err(Into::into)?;
            if n == 0 {
                return Err(Error::Closed);
            }
            self.rx.extend_from_slice(&temp[..n]);
        }
    }

    /// Recover the underlying transport and codec.
    pub fn into_inner(self) -> (T, C) {
        (self.transport, self.codec)
    }
}

impl<C, T> embedded_can::blocking::Can for BlockingDevice<C, T>
where
    C: Codec,
    T: embedded_io::Read + embedded_io::Write,
    T::Error: Into<Error>,
{
    type Frame = CanFrame;
    type Error = Error;

    fn transmit(&mut self, frame: &Self::Frame) -> Result<(), Self::Error> {
        self.send(frame)
    }

    fn receive(&mut self) -> Result<Self::Frame, Self::Error> {
        self.recv()
    }
}
