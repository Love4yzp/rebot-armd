//! Feetech temperature plausibility (2026-12-02 S4 soak: one 150 °C byte tripped J3 at 33 °C).

use armd::protocol::feetech::testing_line::{ExchangeKind, RxFrame, TxClass};

use super::*;

const ANCILLARY_PERIOD: Duration = Duration::from_millis(80);
const MAX_TEMPERATURE_C: f32 = 70.0;

fn ancillary(driver: &mut FeetechArmDriver<Bus>, at: Instant, temp: u8) -> f32 {
    let mut f = RxFrame::empty(at + Duration::from_millis(2));
    f.id = ID;
    f.params_len = 8;
    f.request_params_len = 8;
    f.params[..2].copy_from_slice(&2048u16.to_le_bytes());
    f.params[6] = 120;
    f.params[7] = temp;
    f.tx_class = Some(TxClass::AncillaryRead);
    f.exchange_kind = Some(ExchangeKind::AncillaryRead);
    f.request_register = Some(REG_PRESENT_POSITION);
    f.target_index = Some(0);
    f.req_started_at = Some(at);
    f.attributed = true;
    driver.testing_apply_attributed_frame(&f);
    let mut states = Vec::new();
    driver.read_cached_joint_states_into(&mut states).unwrap();
    states[0].temperature
}

#[test]
fn single_checksum_valid_hot_temperature_byte_does_not_trip() {
    let bus = Bus::new(true);
    let mut drv = driver_with_ids(&bus, true, vec![ID]);
    let t0 = bus.clock.now();
    let replies = [33, 33, 34, 0x96, 34, 33, 34, 34];
    for (i, raw) in replies.into_iter().enumerate() {
        let published = ancillary(&mut drv, t0 + ANCILLARY_PERIOD * i as u32, raw);
        assert!(published <= MAX_TEMPERATURE_C, "reply {i} ({raw:#x}) published {published} °C");
    }
    // A plausible but isolated jump (60 °C between 33 °C readings) is not published either.
    let base = t0 + ANCILLARY_PERIOD * replies.len() as u32;
    for (i, raw) in [33, 60, 33, 34].into_iter().enumerate() {
        let published = ancillary(&mut drv, base + ANCILLARY_PERIOD * i as u32, raw);
        assert!(published < 40.0, "isolated {raw} °C published {published}");
    }
}

#[test]
fn three_genuinely_hot_temperature_replies_trip_within_one_second() {
    let bus = Bus::new(true);
    let mut drv = driver_with_ids(&bus, true, vec![ID]);
    let t0 = bus.clock.now();
    // Gradual heating 62..=76 °C, every visit after one omitted ancillary visit (160 ms).
    let mut first_hot = None;
    let mut tripped = None;
    for (i, raw) in (62u8..=76).step_by(2).enumerate() {
        let at = t0 + ANCILLARY_PERIOD * 2 * i as u32;
        if f32::from(raw) > MAX_TEMPERATURE_C {
            first_hot.get_or_insert(at);
        }
        if ancillary(&mut drv, at, raw) > MAX_TEMPERATURE_C {
            tripped.get_or_insert(at);
        }
    }
    let (first_hot, tripped) = (first_hot.unwrap(), tripped.expect("hot replies must trip"));
    assert!(tripped.duration_since(first_hot) <= Duration::from_secs(1));
    // Fresh driver: three hot replies at the nominal cadence publish on the third one.
    let mut fresh = driver_with_ids(&bus, true, vec![ID]);
    assert!(ancillary(&mut fresh, t0, 75) <= MAX_TEMPERATURE_C);
    assert!(ancillary(&mut fresh, t0 + ANCILLARY_PERIOD, 76) <= MAX_TEMPERATURE_C);
    assert!(ancillary(&mut fresh, t0 + ANCILLARY_PERIOD * 2, 76) > MAX_TEMPERATURE_C);
}

#[test]
fn persistent_implausible_temperature_invalidates_feedback() {
    let bus = Bus::new(true);
    let mut drv = driver_with_ids(&bus, true, vec![ID]);
    let t0 = bus.clock.now();
    for i in 0..3 {
        ancillary(&mut drv, t0 + ANCILLARY_PERIOD * i, 33);
    }
    let mut published = 33.0;
    for i in 3..=70 {
        published = ancillary(&mut drv, t0 + ANCILLARY_PERIOD * i, 0xC8);
    }
    assert!(published.is_nan(), "5.4 s of implausible temperature must publish NaN, got {published}");
}
