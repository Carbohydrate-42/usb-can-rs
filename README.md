# USB-CAN Rust Library

A Rust library for USB-CAN adapter communication, built on
[`embedded-can`](https://docs.rs/embedded-can),
[`embedded-io`](https://docs.rs/embedded-io) and
[`embedded-io-async`](https://docs.rs/embedded-io-async).

The core is `no_std` compatible and allocation-free. The crate is split into
two layers:

- **encoding** — `device::codec`: the `Codec` trait (configuration + frame
  encoding, frame decoding) and the Waveshare USB-CAN-A implementation
  (`WaveshareUsbCanA`, `Config`). Codecs do no I/O.
- **transport** — `device::transport`: blocking, async, and split (separate
  TX/RX halves) devices over `embedded-io` / `embedded-io-async`. Every
  transport is generic over any `Codec`, so devices are not tied to a
  particular firmware format.

At the CAN boundary everything is `embedded_can`: sending accepts any
`embedded_can::Frame`, receiving yields `CanFrame`, and the blocking `BlockingDevice`
implements `embedded_can::blocking::Can`.

# Layout

- `device::codec`
  - `Codec` — wire format trait (encode config/frame, decode frames)
  - `waveshare_usb_can_a` — Waveshare USB-CAN-A format + config
    (`WaveshareUsbCanA`, `Config`, `CanSpeed`, `CanMode`)
- `device::transport`
  - `BlockingDevice` — blocking device (`embedded_io::Read + Write`)
  - `AsyncDevice` (feature `async`) — async device
    (`embedded_io_async::Read + Write`)
  - `AsyncSender` / `AsyncReceiver` (feature `async`) — write and read halves,
    for transports you split yourself
- `CanFrame` — owned frame type returned by devices

`embedded_io` and `embedded_io_async` are re-exported, so transport adapters
need no extra dependencies. Ready-made bridges for tokio, futures and `std`
live in [`embedded-io-adapters`].

# Features

- `std` (default): `std` support; enables `Error::Io` / `std::io::Error`
  conversion. The devices themselves are `no_std` compatible
- `async`: async device types over `embedded-io-async`
- `log` / `defmt`: logging backend — pick at most one (enabling both is a
  compile error); with neither, all log statements compile to no-ops. Macros
  come from `defmt-or-log`.

# how to use

```toml
usb-can-rs = { git = "https://github.com/Carbohydrate-42/usb-can-rs", features = ["async", "log"] }
```

Blocking transport. `serial` is any type implementing
`embedded_io::Read + Write` whose error converts into `usb_can::Error`
(`std::io::Error` does with the default `std` feature):

```rust
use usb_can::device::codec::waveshare_usb_can_a::{Config, WaveshareUsbCanA};
use usb_can::device::transport::BlockingDevice;

let mut dev = BlockingDevice::new(serial, WaveshareUsbCanA, &Config::default())?;
dev.send(&frame)?;
let msg = dev.recv()?;
```

Through the official `embedded-can` trait:

```rust
use embedded_can::blocking::Can;

Can::transmit(&mut dev, &frame)?;
let frame = Can::receive(&mut dev)?;
```

Async transport (feature `async`). [`embedded-io-adapters`] already bridges
tokio (or futures/std) to `embedded-io-async`:

```rust
use embedded_io_adapters::tokio_1::FromTokio;
use usb_can::device::codec::waveshare_usb_can_a::WaveshareUsbCanA;
use usb_can::device::transport::AsyncDevice;

let mut dev = AsyncDevice::open(FromTokio::new(serial), WaveshareUsbCanA, &config).await?;
dev.send(&frame).await?;
let msg = dev.recv().await?;
```

For concurrent TX/RX, split the transport with your runtime
(`tokio::io::split`, ...) and build an `AsyncSender` / `AsyncReceiver`:

```rust
use usb_can::device::codec::waveshare_usb_can_a::WaveshareUsbCanA;
use usb_can::device::transport::{AsyncReceiver, AsyncSender};

let (read, write) = tokio::io::split(serial);
let mut tx = AsyncSender::new(FromTokio::new(write), WaveshareUsbCanA);
tx.send_config(&config).await?;
let mut rx = AsyncReceiver::new(FromTokio::new(read), WaveshareUsbCanA);
```

[`embedded-io-adapters`]: https://docs.rs/embedded-io-adapters

# examples

```sh
# Require a real adapter on COM4
cargo run --example tokio_serial_client --features async,log
cargo run --example tokio_serial_split --features async,log
cargo run --example tokio_serial_loopback_silent --features async,log
cargo run --example tokio_serial_step_motor_ctrl --features async,log
```
