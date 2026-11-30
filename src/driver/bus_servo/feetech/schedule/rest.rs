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
    ancillary_at: [Option<Instant>; 6],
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
        driver.rest_pose_window.fill(Default::default());
        Some(Self {
            envelope, ctx,
            next: first_index,
            phase: 0,
            ancillary_at: [None; 6],
        })
    }

    pub(in crate::driver::bus_servo::feetech) fn service<T: Transport>(
        &mut self,
        slot: Slot,
        driver: &mut FeetechArmDriver<T>,
    ) -> Option<WriteResult> {
        let (request, park) = driver.rt_scheduled_disable_request(self.ctx)?;
        let phase = self.phase;
        self.phase = 5; // Incomplete work retires the attempt until the owner starts a fresh sweep.
        let result = self.service_step(slot, driver, request, park, phase);
        if self.phase == 5 {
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
        if slot.lane != Lane::Transition
            || slot.index != self.next
            || phase >= 5
            || !(1..=6).contains(&count)
        {
            return None;
        }
        self.next = self.next.saturating_add(1);
        slot.cutoff = request.authority_deadline?.min(slot.cutoff);
        let gate = driver.estop_gate.clone();
        let aborted = driver.abort_flag.clone();
        let estop_state = driver.estop_state.clone();
        let sources = FenceSources {
            estop_gate: gate.as_ref(),
            estop_state: estop_state.as_deref(),
            abort_flag: aborted.as_deref(),
            client_park_gens: park,
            ..FenceSources::default()
        };
        let mut ids = [0; 6];
        ids[..count].copy_from_slice(&driver.servo_ids);
        let (shape, members) = match phase {
            0 => (ANCILLARY, ids.get(..count.min(3))?),
            1 if count <= 3 => (ANCILLARY, ids.get(..count)?),
            1 => (ANCILLARY, ids.get(3..count)?),
            _ => (POSE, ids.get(..count)?),
        };
        if !slot.intake(&mut driver.line, &sources, &request) {
            return None;
        }
        let read = slot.read(
            &mut driver.line,
            shape,
            members,
            slot.cutoff,
            &sources,
            &request,
        )?;
        for frame in read.frames.as_slice() {
            driver.rt_apply_scheduled_frame(
                frame,
                read.complete(),
                &mut self.ancillary_at,
                slot.index,
                &self.envelope,
            );
        }
        if !read.complete() {
            return None;
        }
        self.phase = phase + 1;
        if phase != 4 {
            return None;
        }
        let expiry = driver.feetech_rest_gate_expiry(
            &self.envelope,
            &self.ancillary_at,
            driver.line.clock_now(),
        )?;
        let mask = (1 << count) - 1;
        let (packet, len) = disable_packet(&ids[..count], mask);
        let result = driver
            .rt_requested_disable_egress(self.ctx, &request, park, |line, fence, sources| {
                let write = Goal {
                    class: TxClass::TorqueOffRequested,
                    packet: &packet[..len],
                    fence: *fence,
                };
                slot.write(line, write, expiry.min(slot.cutoff), sources)
            })
            .ok()??;
        if let Tx::Proven { at } | Tx::Unproven { at } = result.tx.tx {
            driver.rt_commit_scheduled_disable(self.ctx, at);
        }
        Some(result)
    }
}
