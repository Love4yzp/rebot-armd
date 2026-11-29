//! `boot_id` on the WebSocket wire: the identity of this armd process run
//! ([`BootId::process`]), so a client can tell an armd restart from a reconnect to the same run.
//!
//! Published as a fixed-width lowercase hex string (16 digits) so JavaScript keeps all 64 bits.
//! Every untyped observation frame carries it, and so do `lease_granted` / `lease_rejected`.
//! Other typed frames are unchanged.

use std::sync::LazyLock;

use serde_json::Value;

use crate::model::ArmObservation;
use crate::rt_core::broker::BootId;

static BOOT_ID_HEX: LazyLock<String> = LazyLock::new(|| format!("{:016x}", BootId::process().0));

/// The wire form of this process run's boot id.
pub(crate) fn boot_id_hex() -> &'static str {
    BOOT_ID_HEX.as_str()
}

/// Adds `boot_id` to an ordinary outbound frame when it is an untyped observation or a lease
/// acquire reply. Returns whether the frame is a typed control message (has a `type` key).
pub(super) fn stamp(val: &mut Value) -> bool {
    let Some(map) = val.as_object_mut() else { return false };
    let typed = map.contains_key("type");
    let stamped = match map.get("type") {
        None => true,
        Some(t) => matches!(t.as_str(), Some("lease_granted" | "lease_rejected")),
    };
    if stamped {
        map.insert("boot_id".to_string(), Value::String(boot_id_hex().to_string()));
    }
    typed
}

/// Serializes a telemetry observation with `boot_id` as its first key into one buffer: the prefix
/// `{"boot_id":"…"` is written first, the observation object is serialized right after it, and its
/// opening `{` is overwritten with `,` (removed for an empty object). No second frame-sized copy.
pub(super) fn observation_text(obs: &ArmObservation) -> Option<String> {
    let id = boot_id_hex();
    let mut buf = Vec::with_capacity(OBS_CAPACITY_HINT);
    buf.extend_from_slice(b"{\"boot_id\":\"");
    buf.extend_from_slice(id.as_bytes());
    buf.push(b'"');
    let at = buf.len();
    serde_json::to_writer(&mut buf, obs).ok()?;
    if buf.get(at) != Some(&b'{') {
        return None;
    }
    if buf.get(at + 1) == Some(&b'}') {
        buf.remove(at);
    } else {
        buf[at] = b',';
    }
    String::from_utf8(buf).ok()
}

/// Initial buffer size for one telemetry frame (about 1.9 KB on the mock B601-DM, more with detections).
const OBS_CAPACITY_HINT: usize = 4096;

#[cfg(test)]
mod tests {
    use super::*;
    use serde_json::json;

    #[test]
    fn boot_id_is_16_lowercase_hex_digits_of_the_process_id() {
        let id = boot_id_hex();
        assert_eq!(id.len(), 16);
        assert!(id.bytes().all(|b| b.is_ascii_digit() || (b'a'..=b'f').contains(&b)));
        assert_eq!(u64::from_str_radix(id, 16).unwrap(), BootId::process().0);
    }

    #[test]
    fn stamp_marks_observations_and_lease_acquire_replies_only() {
        let mut obs = json!({"positions": [0.0]});
        assert!(!stamp(&mut obs));
        assert_eq!(obs["boot_id"], boot_id_hex());
        for ty in ["lease_granted", "lease_rejected"] {
            let mut v = json!({"type": ty});
            assert!(stamp(&mut v));
            assert_eq!(v["boot_id"], boot_id_hex());
        }
        for ty in ["command_ack", "lease_lost", "lease_released", "servo_reject"] {
            let mut v = json!({"type": ty});
            assert!(stamp(&mut v));
            assert!(v.get("boot_id").is_none(), "{ty}");
        }
    }
}
