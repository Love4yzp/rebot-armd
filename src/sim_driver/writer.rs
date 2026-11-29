use std::sync::atomic::{AtomicU8, Ordering};

const RX_IDLE: u8 = 0;
const RX_SENDING: u8 = 1;
const OWNER: u8 = 2;
const OWNER_PENDING: u8 = 3;

#[derive(Default)]
pub(super) struct Writer(AtomicU8);

impl Writer {
    pub fn is_rt(&self) -> bool {
        matches!(self.0.load(Ordering::Acquire), OWNER | OWNER_PENDING)
    }

    pub fn owner_ready(&self) -> bool {
        self.0.load(Ordering::Acquire) == OWNER
    }

    pub fn set_rt(&self, rt: bool) {
        let _ = self.0.fetch_update(Ordering::AcqRel, Ordering::Acquire, |state| {
            match (rt, state) {
                (true, RX_IDLE) => Some(OWNER),
                (true, RX_SENDING) => Some(OWNER_PENDING),
                (false, OWNER) => Some(RX_IDLE),
                (false, OWNER_PENDING) => Some(RX_SENDING),
                _ => None,
            }
        });
    }

    pub fn begin_rx_write(&self) -> bool {
        self.0.compare_exchange(RX_IDLE, RX_SENDING, Ordering::AcqRel, Ordering::Acquire).is_ok()
    }

    pub fn end_rx_write(&self) {
        let _ = self.0.fetch_update(Ordering::AcqRel, Ordering::Acquire, |state| {
            match state {
                RX_SENDING => Some(RX_IDLE),
                OWNER_PENDING => Some(OWNER),
                _ => None,
            }
        });
    }
}
