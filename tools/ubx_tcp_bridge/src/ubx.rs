//! The only bytes the bridge ever sends to the receiver: read-only UBX polls.

/// CFG-TP-* TIMEPULSE0 items, mirrored in player/ubx_receiver.cpp. ZED-F9K
/// firmware NAKs CFG-TP5, so the player falls back to this RAM-layer readback.
const TP1_CONFIG_KEYS: [u32; 18] = [
    0x3005_0001, 0x4005_0002, 0x4005_0003, 0x4005_0004, 0x4005_0005, 0x4005_0006,
    0x1005_0007, 0x1005_0008, 0x1005_0009, 0x1005_000a, 0x1005_000b, 0x2005_000c,
    0x2005_0023, 0x4005_0024, 0x4005_0025, 0x5005_002a, 0x5005_002b, 0x2005_0030,
];

fn poll(class: u8, id: u8, payload: &[u8]) -> Vec<u8> {
    let length = u16::try_from(payload.len()).expect("poll payload fits u16");
    let mut frame = vec![0xb5, 0x62, class, id];
    frame.extend(length.to_le_bytes());
    frame.extend(payload);
    let (mut a, mut b) = (0u8, 0u8);
    for &byte in &frame[2..] {
        a = a.wrapping_add(byte);
        b = b.wrapping_add(a);
    }
    frame.extend([a, b]);
    frame
}

/// TIM-TP: label and quantization error of the next time pulse.
pub fn pulse_poll() -> Vec<u8> {
    poll(0x0d, 0x01, &[])
}

/// Identity and RF health, plus time-pulse and leap-second readbacks for PPS.
pub fn diagnostic_polls(pps: bool) -> Vec<u8> {
    let mut frames = vec![
        poll(0x0a, 0x04, &[]), // MON-VER
        poll(0x27, 0x03, &[]), // SEC-UNIQID
        poll(0x0a, 0x38, &[]), // MON-RF
        pulse_poll(),
    ];
    if pps {
        // CFG-TP5 precedes CFG-VALGET so a NAK arrives before the fallback.
        frames.push(poll(0x06, 0x31, &[0]));
        let mut valget = vec![0; 4]; // version 0, RAM layer, position 0
        valget.extend(TP1_CONFIG_KEYS.iter().flat_map(|key| key.to_le_bytes()));
        frames.push(poll(0x06, 0x8b, &valget));
        frames.push(poll(0x01, 0x26, &[])); // NAV-TIMELS
    }
    frames.concat()
}
