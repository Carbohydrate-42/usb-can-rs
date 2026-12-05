use std::time::Duration;
use usb_can::codec::waveshare_usb_can_a::{self, WaveshareUsbCanA};
use usb_can::transport::{AsyncReceiver, AsyncSender};
use usb_can::{CanFrame, Frame, StandardId};

use embedded_io_adapters::tokio_1::FromTokio;

mod common;
use common::SerialArgs;

use clap::Parser as _;

#[derive(clap::Parser)]
#[command(about = "Send from a spawned task while receiving frames")]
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

    // Split the transport into independent read/write halves (true full-duplex)
    let (read, write) = tokio::io::split(serial);

    let mut tx = AsyncSender::new(FromTokio::new(write), WaveshareUsbCanA);
    tx.send_config(&config).await?;

    let mut rx = AsyncReceiver::new(FromTokio::new(read), WaveshareUsbCanA);
    // Give the adapter time to apply the settings before the first frame.
    tokio::time::sleep(Duration::from_millis(100)).await;

    // Producer task
    tokio::spawn(async move {
        let frame = CanFrame::new(StandardId::new(0x123).unwrap(), &[0x11]).unwrap();
        tx.send(&frame).await.unwrap();

        let frame = CanFrame::new(StandardId::new(0x456).unwrap(), &[0x22]).unwrap();
        tx.send(&frame).await.unwrap();
    });

    // Consumer
    while let Ok(msg) = rx.recv().await {
        println!("Received: {:?}", msg);
    }

    Ok(())
}
