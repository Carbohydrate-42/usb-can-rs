//! Loopback test: the adapter is put into `CanMode::LoopbackSilent`, so every
//! frame it sends is echoed back internally without driving the CAN bus.
//! This verifies the TX and RX paths on a single adapter, with no bus partner.
//!
//! The vendor's reference Linux tool only ever configures `CanMode::Normal`
//! and never exercises the loopback/silent modes. Some CH340 clones therefore
//! ignore those mode bits; if this times out while the port is free, verify
//! the adapter against a second CAN node in `Normal` mode.
//!
//! Pass the serial port with `--port` (default `COM4`).

use std::time::Duration;
use usb_can::codec::waveshare_usb_can_a::{self, WaveshareUsbCanA};
use usb_can::transport::AsyncDevice;
use usb_can::{CanFrame, Frame, StandardId};

use embedded_io_adapters::tokio_1::FromTokio;

mod common;
use common::SerialArgs;

use clap::Parser as _;

#[derive(clap::Parser)]
#[command(about = "Loopback test (LoopbackSilent mode)")]
struct Args {
    #[command(flatten)]
    serial: SerialArgs,
}

#[tokio::main]
async fn main() -> Result<(), Box<dyn std::error::Error>> {
    env_logger::Builder::from_env(env_logger::Env::default().default_filter_or("debug")).init();

    let args = Args::parse();
    let serial = args.serial.open()?;

    // Loopback+silent mode: the adapter receives its own transmissions
    // without driving the bus (no CAN partner / termination needed)
    let config = waveshare_usb_can_a::Config {
        can_speed: waveshare_usb_can_a::CanSpeed::Bps1000000,
        can_mode: waveshare_usb_can_a::CanMode::LoopbackSilent,
        // Avoid endless retransmission if the firmware still waits for an ACK.
        auto_retransmit: false,
        ..Default::default()
    };

    let mut dev = AsyncDevice::open(FromTokio::new(serial), WaveshareUsbCanA, &config).await?;
    // Give the adapter time to apply the settings before the first frame.
    tokio::time::sleep(Duration::from_millis(100)).await;

    let req = CanFrame::new(StandardId::new(0x123).unwrap(), &[0xDE, 0xAD, 0xBE, 0xEF]).unwrap();
    dev.send(&req).await?;
    println!("Sent:     {:?}", req);

    // The looped-back frame should come right back.
    let resp = tokio::time::timeout(Duration::from_secs(1), dev.recv())
        .await
        .map_err(|_| {
            "no frame received: the adapter did not echo the frame. This \
             firmware/clone likely ignores the loopback/silent mode bits; \
             verify it in Normal mode with a second CAN node"
        })??;
    println!("Loopback: {:?}", resp);

    assert_eq!(resp.id(), req.id());
    assert_eq!(resp.data(), req.data());
    println!("Loopback OK");

    Ok(())
}
