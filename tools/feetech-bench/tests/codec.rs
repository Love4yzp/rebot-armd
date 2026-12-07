use feetech_bench::codec::*;

#[test]
fn encodes_known_wire_frames() {
    assert_eq!(packet(1, PING, &[]), [255, 255, 1, 2, 1, 251]);
    assert_eq!(packet(6, READ, &[0x28, 1]), [255, 255, 6, 4, 2, 40, 1, 202]);
    assert_eq!(
        torque_off(&[1, 2]),
        [255, 255, 254, 8, 131, 40, 1, 1, 0, 2, 0, 74]
    );
}

#[test]
fn scans_noise_and_distinguishes_corrupt_and_complete_replies() {
    let bytes = [
        12, 255, 255, 1, 3, 0, 0, 0, 255, 255, 2, 3, 0, 1, 249, 255, 255, 3, 3,
    ];
    let frames = statuses(&bytes);
    assert_eq!(
        frames,
        [
            Status {
                id: 1,
                error: 0,
                payload: &[0],
                checksum_ok: false,
                offset: 1,
                byte_count: 7
            },
            Status {
                id: 2,
                error: 0,
                payload: &[1],
                checksum_ok: true,
                offset: 8,
                byte_count: 7
            },
        ]
    );
}

#[test]
fn recovers_from_invalid_length_and_preserves_non_echo() {
    let reply = [255, 255, 1, 2, 0, 252];
    let tx = packet(1, PING, &[]);
    let bytes = [tx.as_slice(), &reply].concat();
    assert_eq!(strip_echo(&bytes, &tx), &reply);
    assert_eq!(strip_echo(&reply, &tx), &reply);
    assert_eq!(
        statuses(&[&[255, 255, 1, 64][..], &reply].concat())[0].offset,
        4
    );
}
