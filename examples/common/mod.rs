//! Shared CLI helpers for the examples.

#![allow(dead_code)]

use tokio_serial::SerialPortBuilderExt;

/// Serial port options shared by every example.
#[derive(Debug, Clone, clap::Args)]
pub struct SerialArgs {
    /// Serial port device (e.g. `COM4`, `/dev/ttyUSB0`)
    #[arg(short, long, default_value = "COM4")]
    pub port: String,

    /// Serial baud rate
    #[arg(short, long, default_value_t = 2_000_000)]
    pub baud: u32,
}

impl SerialArgs {
    /// Open the port with the USB-CAN-A line settings (8N2).
    pub fn open(&self) -> Result<tokio_serial::SerialStream, tokio_serial::Error> {
        tokio_serial::new(&self.port, self.baud)
            .data_bits(tokio_serial::DataBits::Eight)
            .stop_bits(tokio_serial::StopBits::Two)
            .parity(tokio_serial::Parity::None)
            .open_native_async()
    }
}
