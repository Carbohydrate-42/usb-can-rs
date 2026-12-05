//! zencan CANopen slave node over USB-CAN-A.
//!
//! Runs a minimal CANopen node (node ID 1) with object 0x2000 in its dictionary.
//! Pair with `zencan_master` on another adapter:
//!
//! ```sh
//! cargo run --example zencan_master --features async,log -- --port COM4
//! cargo run --example zencan_slave --features async,log,zencan-example -- --port COM5
//! ```

use std::time::{Duration, Instant};

use embedded_io_adapters::tokio_1::FromTokio;
use zencan_node::common::{CanId as ZenCanId, CanMessage as ZenCanMessage, NodeId};
use zencan_node::{Callbacks, Node};

use usb_can::codec::waveshare_usb_can_a::{self, CanSpeed, WaveshareUsbCanA};
use usb_can::transport::{AsyncReceiver, AsyncSender};
use usb_can::{CanFrame, ExtendedId, Frame, Id, StandardId};

mod common;
use common::SerialArgs;

use clap::Parser as _;

#[derive(clap::Parser)]
#[command(about = "zencan CANopen slave node: serve an object dictionary over USB-CAN-A")]
struct Args {
    #[command(flatten)]
    serial: SerialArgs,

    /// CANopen node ID (1..=127)
    #[arg(short, long, default_value_t = 1)]
    node_id: u8,
}

/// Object dictionary and node statics generated from `examples/zencan_node.toml`.
mod zencan {
    zencan_node::include_modules!(ZENCAN_CONFIG);
}

fn from_zencan(msg: &ZenCanMessage) -> Option<CanFrame> {
    let id = match msg.id {
        ZenCanId::Std(raw) => Id::Standard(StandardId::new(raw)?),
        ZenCanId::Extended(raw) => Id::Extended(ExtendedId::new(raw)?),
    };
    CanFrame::from_parts(id, msg.data(), msg.rtr)
}

fn to_zencan(frame: &CanFrame) -> ZenCanMessage {
    let id = match frame.id() {
        Id::Standard(id) => ZenCanId::Std(id.as_raw()),
        Id::Extended(id) => ZenCanId::Extended(id.as_raw()),
    };
    if frame.is_remote_frame() {
        ZenCanMessage::new_rtr(id)
    } else {
        ZenCanMessage::new(id, frame.data())
    }
}

#[tokio::main]
async fn main() -> Result<(), Box<dyn std::error::Error>> {
    env_logger::Builder::from_env(env_logger::Env::default().default_filter_or("info")).init();

    let args = Args::parse();
    let serial = args.serial.open()?;

    let config = waveshare_usb_can_a::Config {
        can_speed: CanSpeed::Bps1000000,
        ..Default::default()
    };

    let (read, write) = tokio::io::split(serial);
    let mut tx = AsyncSender::new(FromTokio::new(write), WaveshareUsbCanA);
    tx.send_config(&config).await?;
    let mut rx = AsyncReceiver::new(FromTokio::new(read), WaveshareUsbCanA);
    tokio::time::sleep(Duration::from_millis(100)).await;

    let mut node = Node::new(
        NodeId::try_from(args.node_id)?,
        Callbacks::default(),
        &zencan::NODE_MBOX,
        &zencan::NODE_STATE,
        &zencan::OD_TABLE,
    );

    println!(
        "zencan node {} running on {}; Ctrl+C to stop",
        args.node_id, args.serial.port
    );

    let epoch = Instant::now();
    loop {
        while let Some(frame) = rx.try_recv()? {
            // Err means the node stack did not consume the message.
            let _ = zencan::NODE_MBOX.store_message(to_zencan(&frame));
        }

        node.process(epoch.elapsed().as_micros() as u64);

        while let Some(msg) = zencan::NODE_MBOX.next_transmit_message() {
            let frame = from_zencan(&msg).expect("valid zencan frame");
            tx.send(&frame).await?;
        }

        tokio::time::sleep(Duration::from_millis(1)).await;
    }
}
