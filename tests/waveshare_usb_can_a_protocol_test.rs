//! Waveshare USB-CAN-A wire format tests.

use usb_can::device::codec::waveshare_usb_can_a::{
    CanMode, CanSpeed, Config, ParseOutcome, WaveshareUsbCanA, DATA_FRAME_MAX_SIZE,
};
use usb_can::device::Codec;
use usb_can::{CanFrame, ExtendedId, Frame, Id, StandardId};

fn build_data_frame(id: Id, data: &[u8], rtr: bool) -> Result<Vec<u8>, usb_can::Error> {
    let frame = CanFrame::from_parts(id, data, rtr).ok_or(usb_can::Error::DataTooLong)?;
    let mut out = [0u8; DATA_FRAME_MAX_SIZE];
    let len = WaveshareUsbCanA.encode_frame(&frame, &mut out)?;
    Ok(out[..len].to_vec())
}

/// Parse all complete frames in `buffer`, returning (consumed, frames).
fn parse_frames(buffer: &[u8]) -> (usize, Vec<CanFrame>) {
    let mut output = Vec::new();
    let mut consumed = 0;

    loop {
        let (used, frame) = WaveshareUsbCanA.decode(&buffer[consumed..]);
        consumed += used;
        match frame {
            Some(frame) => output.push(frame),
            None => break,
        }
    }

    (consumed, output)
}

#[test]
fn test_build_settings_frame() {
    let config = Config {
        can_speed: CanSpeed::Bps1000000,
        can_mode: CanMode::Normal,
        extended_ids: false,
        filter_id: 0x123,
        mask_id: 0x7FF,
        auto_retransmit: true,
    };
    let frame = config.settings_frame();

    assert_eq!(frame[0], 0xAA); // Start
    assert_eq!(frame[1], 0x55); // Command marker
    assert_eq!(frame[2], 0x12); // Command type
    assert_eq!(frame[3], 0x01); // Speed
    assert_eq!(frame[4], 0x01); // Frame type

    // Filter ID (5-8) - little endian: 0x123
    assert_eq!(frame[5], 0x23);
    assert_eq!(frame[6], 0x01);
    assert_eq!(frame[7], 0x00);
    assert_eq!(frame[8], 0x00);

    // Mask ID (9-12) - little endian: 0x7FF
    assert_eq!(frame[9], 0xFF);
    assert_eq!(frame[10], 0x07);
    assert_eq!(frame[11], 0x00);
    assert_eq!(frame[12], 0x00);

    // Byte 14: 0x00 = auto-retransmit enabled
    assert_eq!(frame[14], 0x00);
}

#[test]
fn test_build_data_frame_standard() {
    let data = build_data_frame(
        Id::Standard(StandardId::new(0x123).unwrap()),
        &[0x11, 0x22],
        false,
    )
    .unwrap();

    assert_eq!(data[0], 0xAA); // Start
    assert_eq!(data[1], 0xC2); // 0xC0 | DLC=2
    assert_eq!(data[2], 0x23); // ID LSB
    assert_eq!(data[3], 0x01); // ID MSB
    assert_eq!(data[4], 0x11); // Data
    assert_eq!(data[5], 0x22); // Data
    assert_eq!(data[6], 0x55); // Footer
}

#[test]
fn test_build_data_frame_extended() {
    let data = build_data_frame(
        Id::Extended(ExtendedId::new(0x12345).unwrap()),
        &[0xAA],
        false,
    )
    .unwrap();

    assert_eq!(data.len(), 8); // header(2) + id(4) + data(1) + footer(1)
    assert_eq!(data[0], 0xAA); // Start
    assert_eq!(data[1], 0xE1); // 0xC0 | 0x20 (extended) | DLC=1
                               // ID 0x12345, 4 bytes little endian
    assert_eq!(data[2], 0x45);
    assert_eq!(data[3], 0x23);
    assert_eq!(data[4], 0x01);
    assert_eq!(data[5], 0x00);
    assert_eq!(data[6], 0xAA); // Data
    assert_eq!(data[7], 0x55); // Footer
}

#[test]
fn test_build_remote_frame() {
    let data = build_data_frame(Id::Standard(StandardId::new(0x123).unwrap()), &[], true).unwrap();

    // No data bytes, RTR bit set, DLC=0
    assert_eq!(data, vec![0xAA, 0xD0, 0x23, 0x01, 0x55]);
}

#[test]
fn test_build_data_frame_too_long() {
    let frame = CanFrame::from_parts(
        Id::Standard(StandardId::new(0x123).unwrap()),
        &[0u8; 9],
        false,
    );
    assert!(frame.is_none());
}

#[test]
fn test_parse_single_frame() {
    // Standard frame: ID=0x123, DLC=2, Data=[0x11, 0x22]
    let buffer = [0xAA, 0xC2, 0x23, 0x01, 0x11, 0x22, 0x55];

    let (consumed, output) = parse_frames(&buffer);

    assert_eq!(consumed, 7);
    assert_eq!(output.len(), 1);
    assert_eq!(
        output[0].id(),
        Id::Standard(StandardId::new(0x123).unwrap())
    );
    assert_eq!(output[0].data(), &[0x11, 0x22]);
    assert!(!output[0].is_extended());
    assert!(!output[0].is_remote_frame());
}

#[test]
fn test_parse_multiple_frames() {
    // Two frames back-to-back
    let buffer = [
        0xAA, 0xC2, 0x23, 0x01, 0x11, 0x22, 0x55, // Frame 1: ID=0x123
        0xAA, 0xC1, 0x45, 0x06, 0xFF, 0x55, // Frame 2: ID=0x645
    ];

    let (consumed, output) = parse_frames(&buffer);

    assert_eq!(consumed, 13);
    assert_eq!(output.len(), 2);
    assert_eq!(
        output[0].id(),
        Id::Standard(StandardId::new(0x123).unwrap())
    );
    assert_eq!(
        output[1].id(),
        Id::Standard(StandardId::new(0x645).unwrap())
    );
}

#[test]
fn test_parse_extended_frame() {
    // Extended frame: ID=0x1234567, DLC=2, Data=[0x11, 0x22]
    let buffer = [0xAA, 0xE2, 0x67, 0x45, 0x23, 0x01, 0x11, 0x22, 0x55];

    let (consumed, output) = parse_frames(&buffer);

    assert_eq!(consumed, 9);
    assert_eq!(output.len(), 1);
    assert!(output[0].is_extended());
    assert_eq!(
        output[0].id(),
        Id::Extended(ExtendedId::new(0x1234567).unwrap())
    );
    assert_eq!(output[0].data(), &[0x11, 0x22]);
}

#[test]
fn test_parse_remote_frame() {
    // Standard remote frame: ID=0x123, DLC=0
    let buffer = [0xAA, 0xD0, 0x23, 0x01, 0x55];

    let (consumed, output) = parse_frames(&buffer);

    assert_eq!(consumed, 5);
    assert_eq!(output.len(), 1);
    assert!(output[0].is_remote_frame());
    assert_eq!(output[0].dlc(), 0);
    assert_eq!(
        output[0].id(),
        Id::Standard(StandardId::new(0x123).unwrap())
    );
}

#[test]
fn test_parse_incomplete_frame() {
    // Incomplete frame (missing footer)
    let buffer = [0xAA, 0xC2, 0x23, 0x01, 0x11, 0x22];

    let (consumed, output) = parse_frames(&buffer);

    assert_eq!(consumed, 0); // Nothing consumed yet
    assert!(output.is_empty());
}

#[test]
fn test_parse_with_junk_bytes() {
    // Frame with junk bytes before it
    let buffer = [0x00, 0xFF, 0xAA, 0xC1, 0x23, 0x01, 0xAA, 0x55];

    let (consumed, output) = parse_frames(&buffer);

    assert_eq!(consumed, 8); // All bytes consumed
    assert_eq!(output.len(), 1);
    assert_eq!(
        output[0].id(),
        Id::Standard(StandardId::new(0x123).unwrap())
    );
}

#[test]
fn test_parse_partial_consumption() {
    // One complete frame (DLC=2, 7 bytes), one incomplete
    let buffer = [
        0xAA, 0xC2, 0x23, 0x01, 0xAA, 0xBB, 0x55, // Complete frame: 2 data bytes
        0xAA, 0xC2, 0x45, 0x06, // Incomplete frame
    ];

    let (consumed, output) = parse_frames(&buffer);

    assert_eq!(consumed, 7); // Only first frame consumed (7 bytes)
    assert_eq!(output.len(), 1);
}

#[test]
fn test_wire_roundtrip_extended_remote() {
    let frame = CanFrame::new_remote(Id::Extended(ExtendedId::new(0x1ABCDE).unwrap()), 4).unwrap();

    let mut out = [0u8; DATA_FRAME_MAX_SIZE];
    let len = WaveshareUsbCanA.encode_frame(&frame, &mut out).unwrap();

    let (consumed, decoded) = WaveshareUsbCanA.decode(&out[..len]);
    assert_eq!(consumed, len);

    let decoded = decoded.unwrap();
    assert_eq!(decoded.id(), frame.id());
    assert!(decoded.is_remote_frame());
    assert_eq!(decoded.dlc(), 4);
}

#[test]
fn test_can_frame_parse_roundtrip() {
    let original = CanFrame::new(
        Id::Extended(ExtendedId::new(0x1ABCDE).unwrap()),
        &[0x11, 0x22, 0x33],
    )
    .unwrap();

    let mut wire = [0u8; DATA_FRAME_MAX_SIZE];
    let len = WaveshareUsbCanA.encode_frame(&original, &mut wire).unwrap();

    let ParseOutcome::Frame(frame, used) = WaveshareUsbCanA::parse(&wire[..len]) else {
        panic!("expected a complete frame");
    };

    assert_eq!(used, len);
    assert_eq!(frame, original);
}

#[test]
fn test_can_frame_parse_reports_incomplete_and_invalid() {
    // Valid header, but the payload and footer are missing.
    assert!(matches!(
        WaveshareUsbCanA::parse(&[0xAA, 0xC2, 0x23, 0x01, 0x11]),
        ParseOutcome::Incomplete
    ));
    // Bad start byte and bad footer are both rejected.
    assert!(matches!(
        WaveshareUsbCanA::parse(&[0x00, 0xC0, 0x23, 0x01, 0x55]),
        ParseOutcome::Invalid
    ));
    assert!(matches!(
        WaveshareUsbCanA::parse(&[0xAA, 0xC0, 0x23, 0x01, 0x00]),
        ParseOutcome::Invalid
    ));
}
