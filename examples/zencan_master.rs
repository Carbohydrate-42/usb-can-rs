//! zencan CANopen master (bus manager) over USB-CAN-A.
//!
//! Scans the bus, starts the first node found, then reads and updates object
//! 0x2000 via SDO. Pair with `zencan_slave` on another adapter:
//!
//! ```sh
//! cargo run --example zencan_master --features async,log -- --port COM4
//! cargo run --example zencan_slave --features async,log,zencan-example -- --port COM5
//! ```

use std::time::Duration;

use embedded_io_adapters::tokio_1::FromTokio;
use zencan_client::common::traits::{AsyncCanReceiver, AsyncCanSender, CanSendError};
use zencan_client::common::{CanId as ZenCanId, CanMessage as ZenCanMessage};
use zencan_client::BusManager;

use usb_can::codec::waveshare_usb_can_a::{self, CanSpeed, WaveshareUsbCanA};
use usb_can::transport::{AsyncReceiver, AsyncSender};
use usb_can::{CanFrame, ExtendedId, Frame, Id, StandardId};

mod common;
use common::SerialArgs;

use clap::Parser as _;

#[derive(clap::Parser)]
#[command(about = "zencan CANopen master: scan, start and access a node")]
struct Args {
    #[command(flatten)]
    serial: SerialArgs,

    /// Node ID to use (defaults to the first node found)
    #[arg(short, long)]
    node: Option<u8>,
}

type SerialWriter = FromTokio<tokio::io::WriteHalf<tokio_serial::SerialStream>>;
type SerialReader = FromTokio<tokio::io::ReadHalf<tokio_serial::SerialStream>>;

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

/// Adapter from [`AsyncSender`] to zencan's [`AsyncCanSender`].
struct ZenSender {
    inner: AsyncSender<WaveshareUsbCanA, SerialWriter>,
}

#[derive(Debug)]
struct SendError {
    message: String,
    undelivered: ZenCanMessage,
}

impl CanSendError for SendError {
    fn into_can_message(self) -> ZenCanMessage {
        self.undelivered
    }

    fn message(&self) -> String {
        self.message.clone()
    }
}

impl AsyncCanSender for ZenSender {
    type Error = SendError;

    async fn send(&mut self, msg: ZenCanMessage) -> Result<(), Self::Error> {
        let frame = from_zencan(&msg).ok_or_else(|| SendError {
            message: "invalid CAN message".to_string(),
            undelivered: msg,
        })?;

        self.inner.send(&frame).await.map_err(|e| SendError {
            message: e.to_string(),
            undelivered: msg,
        })
    }
}

/// Adapter from [`AsyncReceiver`] to zencan's [`AsyncCanReceiver`].
struct ZenReceiver {
    inner: AsyncReceiver<WaveshareUsbCanA, SerialReader>,
}

#[derive(Debug)]
struct RecvError;

impl AsyncCanReceiver for ZenReceiver {
    type Error = RecvError;

    fn try_recv(&mut self) -> Option<ZenCanMessage> {
        match self.inner.try_recv() {
            Ok(Some(frame)) => Some(to_zencan(&frame)),
            _ => None,
        }
    }

    async fn recv(&mut self) -> Result<ZenCanMessage, Self::Error> {
        self.inner
            .recv()
            .await
            .map(|frame| to_zencan(&frame))
            .map_err(|_| RecvError)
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
    let rx = AsyncReceiver::new(FromTokio::new(read), WaveshareUsbCanA);
    tokio::time::sleep(Duration::from_millis(100)).await;

    let mut bus = BusManager::new(ZenSender { inner: tx }, ZenReceiver { inner: rx });

    let nodes = bus
        .scan_nodes()
        .await
        .map_err(|e| format!("scan failed: {e:?}"))?;

    if nodes.is_empty() {
        println!("No zencan nodes found");
        return Ok(());
    }

    for node in &nodes {
        println!("{node}");
    }

    let node_id = match args.node {
        Some(id) if !nodes.iter().any(|node| node.node_id == id) => {
            return Err(format!("node {id} not found").into());
        }
        Some(id) => id,
        None => nodes[0].node_id,
    };
    bus.nmt_start(node_id).await;
    println!("Node {node_id} started");

    let mut client = bus.sdo_client(node_id);
    let value = client
        .read_u32(0x2000, 0)
        .await
        .map_err(|e| format!("SDO read failed: {e:?}"))?;
    println!("Object 0x2000 = {value}");

    client
        .write_u32(0x2000, 0, value + 1)
        .await
        .map_err(|e| format!("SDO write failed: {e:?}"))?;
    println!("Object 0x2000 <- {}", value + 1);

    Ok(())
}
