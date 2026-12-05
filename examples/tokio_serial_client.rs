use std::time::Duration;
use usb_can::codec::waveshare_usb_can_a::{self, WaveshareUsbCanA};
use usb_can::transport::AsyncDevice;
use usb_can::{CanFrame, Frame, StandardId};

use embedded_io_adapters::tokio_1::FromTokio;

mod common;
use common::SerialArgs;

use clap::Parser as _;

#[derive(clap::Parser)]
#[command(about = "Send one CAN frame and wait for a response")]
struct Args {
    #[command(flatten)]
    serial: SerialArgs,
}

#[tokio::main]
async fn main() -> Result<(), Box<dyn std::error::Error>> {
    env_logger::Builder::from_env(env_logger::Env::default().default_filter_or("debug")).init();

    let args = Args::parse();
    let serial = args.serial.open()?;

    let config = waveshare_usb_can_a::Config {
        can_speed: waveshare_usb_can_a::CanSpeed::Bps1000000,
        // filter_id: 0x100,
        // mask_id: 0x7F0,
        ..Default::default()
    };

    // Async device (also sends the initial configuration frame)
    let mut dev = AsyncDevice::open(FromTokio::new(serial), WaveshareUsbCanA, &config).await?;
    // Give the adapter time to apply the settings before the first frame.
    tokio::time::sleep(Duration::from_millis(100)).await;

    // Request-response pattern
    let req = CanFrame::new(StandardId::new(0x123).unwrap(), &[0x01]).unwrap();
    dev.send(&req).await?;

    // Wait for the response
    let resp = tokio::time::timeout(Duration::from_secs(1), dev.recv()).await??;
    println!("Response: {:?}", resp);

    Ok(())
}
