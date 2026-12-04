use crate::driver::ext::RequestedDisableContext;
use crate::driver::FeetechArmDriver;
use crate::driver::RestPoseEnvelope;

use super::super::codec::calculate_checksum;
use super::super::table::BROADCAST_ID;
use super::*;
pub(in crate::driver::bus_servo::feetech) fn disable_packet(
    ids: &[u8],
    mask: u64,
) -> ([u8; MAX_PACKET], usize) {
    let mut packet = [0; MAX_PACKET];
    let mut end = 7;
    packet[..7].copy_from_slice(&[
        0xff,
        0xff,
        BROADCAST_ID,
        0,
        INST_SYNC_WRITE,
        REG_TORQUE_ENABLE,
        1,
    ]);
    for (axis, &id) in ids.iter().enumerate() {
        if mask & (1 << axis) != 0 {
            packet[end] = id;
            end += 2;
        }
    }
    packet[3] = (end - 3) as u8;
    packet[end] = calculate_checksum(packet[2], packet[3], packet[4], &packet[5..end]);
    (packet, end + 1)
}

pub(in crate::driver::bus_servo::feetech) struct StoppedDisable {
    envelope: RestPoseEnvelope,
    ctx: RequestedDisableContext,
    next: u64,
    phase: u8,
}
impl StoppedDisable {
    pub(in crate::driver::bus_servo::feetech) fn begin<T: Transport>(
        first_index: u64,
        driver: &mut FeetechArmDriver<T>,
        request: TxFence,
        park: Option<(Option<u64>, Option<u64>)>,
    ) -> Option<Self> {
        let staged = driver.rt.disable_authority.take();
        let envelope = driver.scheduled_rest_envelope?;
        let ctx = driver.rt_begin_scheduled_disable(request, park, staged)?;
        driver.reset_rest_evidence();
        Some(Self {
            envelope, ctx,
            next: first_index,
            phase: 0,
        })
    }

    pub(in crate::driver::bus_servo::feetech) fn service<T: Transport>(
        &mut self,
        slot: Slot,
        driver: &mut FeetechArmDriver<T>,
    ) -> Option<WriteResult> {
        let (request, park) = driver.rt_scheduled_disable_request(self.ctx)?;
        let phase = self.phase;
        self.phase = u8::MAX; // Incomplete work retires the attempt until the owner starts a fresh sweep.
        let result = self.service_step(slot, driver, request, park, phase);
        if self.phase == u8::MAX {
            driver.rt_cancel_scheduled_disable(self.ctx);
        }
        result
    }

    fn service_step<T: Transport>(
        &mut self,
        mut slot: Slot,
        driver: &mut FeetechArmDriver<T>,
        request: TxFence,
        park: Option<(Option<u64>, Option<u64>)>,
        phase: u8,
    ) -> Option<WriteResult> {
        if driver.scheduled_rest_envelope != Some(self.envelope) { return None; }
        let count = driver.servo_ids.len();
        let sweeps = crate::driver::EVIDENCE_WINDOW_SAMPLES;
        if slot.lane != Lane::Transition
            || slot.index != self.next
            || phase >= sweeps
            || !(1..=6).contains(&count)
        {
            return None;
        }
        self.next = self.next.saturating_add(1);
        slot.cutoff = request.authority_deadline?.min(slot.cutoff);
        if !driver.rt_scheduled_rest_round(&slot, &request, park, false) {
            return None;
        }
        if phase + 1 < sweeps {
            self.phase = phase + 1;
            return None;
        }
        let (_, _, expiry) = driver.rest_gate_result();
        let expiry = expiry?;
        if self.envelope.arm_joint_indices().iter().any(|&axis| driver.motor_status[axis] != 0) {
            return None;
        }
        let mask = (1 << count) - 1;
        let (packet, len) = disable_packet(&driver.servo_ids, mask);
        let result = driver
            .rt_requested_disable_egress(self.ctx, &request, park, |line, fence, sources| {
                let write = Goal {
                    class: TxClass::TorqueOffRequested,
                    packet: &packet[..len],
                    fence: TxFence {
                        authority_deadline: Some(fence.authority_deadline.map_or(expiry, |at| at.min(expiry))),
                        ..*fence
                    },
                };
                slot.write(line, write, expiry.min(slot.cutoff), sources)
            })
            .ok()??;
        match result.tx.tx {
            Tx::Proven { at } => {
                driver.rt_commit_scheduled_disable(self.ctx, at, true);
                self.phase = phase + 1;
            }
            Tx::Unproven { at } => {
                driver.rt_commit_scheduled_disable(self.ctx, at, false);
                self.phase = phase + 1;
            }
            #[cfg(not(target_arch = "wasm32"))]
            Tx::NotSent(reason) => {
                driver.stage_rt_disable_not_sent(
                    false,
                    mask,
                    !matches!(reason, super::super::line_types::TxRefusal::Fence),
                );
            }
            #[cfg(target_arch = "wasm32")]
            Tx::NotSent(_) => {}
        }
        Some(result)
    }
}
