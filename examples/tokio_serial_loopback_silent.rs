//! Loopback test: the adapter is put into `CanMode::LoopbackSilent`, so every
//! frame it sends is received back by itself without touching the CAN bus.
//! TX and RX paths can be verified on a single device, without a CAN bus
//! partner (pure loopback mode still expects a bus partner for ACK).
//!
//! Requires a real adapter on COM4.

use std::time::Duration;
use tokio_serial::SerialPortBuilderExt;
use usb_can::device::codec::waveshare_usb_can_a::{self, WaveshareUsbCanA};
use usb_can::device::AsyncDevice;
use usb_can::{CanFrame, Frame, StandardId};

use embedded_io_adapters::tokio_1::FromTokio;

#[tokio::main]
async fn main() -> Result<(), Box<dyn std::error::Error>> {
    env_logger::Builder::from_env(env_logger::Env::default().default_filter_or("debug")).init();

    // The serial port is opened by the caller
    let serial = tokio_serial::new("COM4", 2_000_000)
        .data_bits(tokio_serial::DataBits::Eight)
        .stop_bits(tokio_serial::StopBits::Two)
        .parity(tokio_serial::Parity::None)
        .open_native_async()?;

    // Loopback+silent mode: the adapter receives its own transmissions
    // without driving the bus (no CAN partner / termination needed)
    let config = waveshare_usb_can_a::Config {
        can_speed: waveshare_usb_can_a::CanSpeed::Bps1000000,
        can_mode: waveshare_usb_can_a::CanMode::LoopbackSilent,
        ..Default::default()
    };

    let mut dev = AsyncDevice::open(FromTokio::new(serial), WaveshareUsbCanA, &config).await?;
    // Give the adapter time to apply the settings before the first frame.
    tokio::time::sleep(Duration::from_millis(100)).await;

    let req = CanFrame::new(StandardId::new(0x123).unwrap(), &[0xDE, 0xAD, 0xBE, 0xEF]).unwrap();
    dev.send(&req).await?;
    println!("Sent:     {:?}", req);

    // The looped-back frame should come right back
    let resp = tokio::time::timeout(Duration::from_secs(1), dev.recv()).await??;
    println!("Loopback: {:?}", resp);

    assert_eq!(resp.id(), req.id());
    assert_eq!(resp.data(), req.data());
    println!("Loopback OK");

    Ok(())
}
