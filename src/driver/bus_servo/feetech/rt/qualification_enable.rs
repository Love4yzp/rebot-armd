//! Attempt-local Feetech qualification reads, using the owner's release budget.

use super::*;
use crate::model::{
    FeetechLimitJoint, FeetechLimitRefusal, FeetechServoLimits, FeetechSettingMismatch,
};

use super::super::line_shapes::{ClosureOutcome, PumpBudget, TxRequest};
use super::super::line_types::RxFrame;
use super::super::qualification::{
    qualification_mode_mismatch, qualification_range, SETTINGS_LEN, SETTINGS_START,
};

// With vision on, first RX took up to 13.6 ms and the RX tail was about 12 ms.
// Wait past that combined bound from TX end or any more recent RX activity.
const REPLY_QUIET: Duration = Duration::from_millis(26);
// At 50 Hz the quiet interval can span two releases. Six joints need 15 reads
// plus readback verification, subject to the existing request and lease fence.
pub(super) const QUALIFICATION_ENABLE_WINDOW: Duration = Duration::from_millis(750);

const REPLY_WINDOW: Duration = Duration::from_millis(3);
const POSES_PER_EXCHANGE: usize = 2;
const EXCHANGE_BUDGET: Duration = Duration::from_millis(5);

type Preseed = ([(u8, u16); MAX_DOF], Instant);

pub(super) struct EnableSurvey {
    limits: [Option<FeetechServoLimits>; MAX_DOF],
    raw: [i32; MAX_DOF],
    settings_axis: usize,
    range: Option<(u16, u16)>,
    pose_axis: usize,
    oldest_pose_request: Option<Instant>,
}

impl EnableSurvey {
    pub(super) fn new() -> Self {
        Self {
            limits: [None; MAX_DOF],
            raw: [0; MAX_DOF],
            settings_axis: 0,
            range: None,
            pose_axis: 0,
            oldest_pose_request: None,
        }
    }

    fn failed(mask: u8) -> FeetechLimitRefusal {
        FeetechLimitRefusal {
            joints: [None; MAX_DOF],
            unreadable_mask: mask,
            setting_mismatch: None,
        }
    }

    fn mismatch(setting: FeetechSettingMismatch) -> FeetechLimitRefusal {
        FeetechLimitRefusal {
            setting_mismatch: Some(setting),
            ..Self::failed(0)
        }
    }

    fn with_mode_mismatch(&self, mut refusal: FeetechLimitRefusal) -> FeetechLimitRefusal {
        refusal.setting_mismatch = refusal.setting_mismatch.or_else(|| {
            self.limits
                .iter()
                .flatten()
                .find_map(|limits| qualification_mode_mismatch(limits.id, limits.mode))
        });
        refusal
    }

    pub(super) fn expired(&self, mask: u8) -> FeetechLimitRefusal {
        // On expiry even a complete survey is no longer usable for preseed.
        let remaining = mask & !((1u16 << self.pose_axis) - 1) as u8;
        self.with_mode_mismatch(Self::failed(if remaining == 0 { mask } else { remaining }))
    }
}

impl<T: Transport> FeetechArmDriver<T> {
    pub(super) fn qualification_preseed(
        &mut self,
        job: Transition,
    ) -> Result<Option<Preseed>, FeetechLimitRefusal> {
        let mut survey = self
            .rt
            .enable_survey
            .take()
            .expect("qualification Enable survey");
        let result = self
            .qualification_step(job, &mut survey)
            .map_err(|refusal| survey.with_mode_mismatch(refusal));
        if result.as_ref().is_err_and(|refusal| {
            // An incomplete survey has no pose rows. Keep the snapshot for a
            // completed survey whose mode or position disallows preseed.
            refusal.joints.iter().all(Option::is_none)
        }) {
            self.feetech_limits.fill(None);
        }
        self.rt.enable_survey = Some(survey);
        result
    }

    fn qualification_step(
        &mut self,
        job: Transition,
        survey: &mut EnableSurvey,
    ) -> Result<Option<Preseed>, FeetechLimitRefusal> {
        let count = self.servo_ids.len();
        if survey.settings_axis < count {
            self.qualification_settings(job, survey)?;
            return Ok(None);
        }
        if survey.pose_axis < count {
            self.qualification_poses(job, survey)?;
            if survey.pose_axis < count {
                return Ok(None);
            }
        }

        let deadline = survey.oldest_pose_request.expect("survey has pose samples") + TORQUE_FRESH;
        if self.clock_now() >= deadline {
            return Err(survey.expired(job.mask as u8));
        }
        self.feetech_limits = survey.limits;
        let mut refusal = EnableSurvey::failed(0);
        let mut positions = [(0, 0); MAX_DOF];
        for (axis, entry) in survey.limits[..count].iter().enumerate() {
            let limits = entry.expect("survey has settings");
            let present = survey.raw[axis];
            if limits.mode != 0
                || present < i32::from(limits.min)
                || present > i32::from(limits.max)
            {
                refusal.joints[axis] = Some(FeetechLimitJoint {
                    joint: std::num::NonZeroU8::new((axis + 1) as u8).expect("one-based joint"),
                    present: present as i16,
                    min: limits.min,
                    max: limits.max,
                    mode: limits.mode,
                });
            }
            positions[axis] = (limits.id, present as u16);
        }
        if refusal.joints.iter().any(Option::is_some) {
            return Err(refusal);
        }
        Ok(Some((positions, deadline)))
    }

    fn qualification_settings(
        &mut self,
        job: Transition,
        survey: &mut EnableSurvey,
    ) -> Result<(), FeetechLimitRefusal> {
        let axis = survey.settings_axis;
        let id = self.servo_ids[axis];
        let (reg, width) = if survey.range.is_some() {
            (SETTINGS_START, SETTINGS_LEN)
        } else {
            (feetech::REG_MIN_ANGLE_LIMIT_L, 4)
        };
        let packet = feetech::build_read_array(id, reg, width);
        let mask = 1 << axis;
        let Some([Some(frame), _]) =
            self.qualification_exchange(job, TxClass::Read, &packet, &[id], reg, width, mask)?
        else {
            return Ok(());
        };
        if let Some((min, max)) = survey.range.take() {
            let (offset, mode) = self
                .qualification_verified_settings(axis, &frame)
                .map_err(EnableSurvey::mismatch)?;
            survey.limits[axis] = Some(FeetechServoLimits {
                id,
                min,
                max,
                offset,
                mode,
            });
            survey.settings_axis += 1;
        } else {
            survey.range = Some(qualification_range(id, &frame).map_err(EnableSurvey::mismatch)?);
        }
        Ok(())
    }

    fn qualification_poses(
        &mut self,
        job: Transition,
        survey: &mut EnableSurvey,
    ) -> Result<(), FeetechLimitRefusal> {
        let start = survey.pose_axis;
        let end = (start + POSES_PER_EXCHANGE).min(self.servo_ids.len());
        let mut ids = [0; POSES_PER_EXCHANGE];
        let ids = &mut ids[..end - start];
        ids.copy_from_slice(&self.servo_ids[start..end]);
        let mask = (((1u16 << end) - 1) ^ ((1u16 << start) - 1)) as u8;
        let mut packet = [0; 8 + POSES_PER_EXCHANGE];
        let register = feetech::REG_PRESENT_POSITION;
        let used = feetech::write_sync_read_slice(ids, register, 8, &mut packet)
            .map_err(|_| EnableSurvey::failed(mask))?;
        let Some(frames) = self.qualification_exchange(
            job,
            TxClass::AncillaryRead,
            &packet[..used],
            ids,
            register,
            8,
            mask,
        )?
        else {
            return Ok(());
        };
        for (axis, frame) in (start..end).zip(frames.into_iter().flatten()) {
            let params = frame.params[..8].try_into().expect("validated pose width");
            if !self.apply_decoded_position_reply(
                frame.id,
                frame.error,
                &params,
                frame.rx_at,
                frame.req_started_at,
            ) {
                return Err(EnableSurvey::failed(1 << axis));
            }
            survey.raw[axis] =
                feetech::decode_present_position(u16::from_le_bytes([params[0], params[1]]));
            survey.oldest_pose_request = survey.oldest_pose_request.or(frame.req_started_at);
        }
        survey.pose_axis = end;
        Ok(())
    }

    #[allow(clippy::too_many_arguments)]
    fn qualification_exchange(
        &mut self,
        job: Transition,
        class: TxClass,
        packet: &[u8],
        ids: &[u8],
        register: u8,
        width: u8,
        mask: u8,
    ) -> Result<Option<[Option<RxFrame>; POSES_PER_EXCHANGE]>, FeetechLimitRefusal> {
        if !self.line.quiet_for(REPLY_QUIET) {
            return Ok(None);
        }
        let now = self.clock_now();
        let cutoff = self
            .line
            .active_release_cutoff()
            .unwrap_or(now)
            .min(job.expires)
            .min(job.fence.authority_deadline.unwrap_or(job.expires))
            .min(now + EXCHANGE_BUDGET);
        let Some(tx_deadline) = cutoff.checked_sub(REPLY_WINDOW).filter(|&at| at > now) else {
            return Ok(None);
        };
        let sources = FenceSources {
            abort_flag: self.abort_flag.as_deref(),
            estop_state: self.estop_state.as_deref(),
            estop_gate: self.estop_gate.as_ref(),
            current_lease_gen: None,
            ..FenceSources::default()
        };
        let clock = self.line.clock_handle();
        let mut allow = || {
            sources.check(
                class,
                &job.fence,
                clock.as_ref().map_or_else(Instant::now, |c| c.now()),
                false,
            )
        };
        let mut discarded = RxSinkBuf::new(now);
        let drain = self
            .line
            .pump_bounded(
                PumpBudget {
                    max_probes: 8,
                    deadline: tx_deadline,
                    allow_bounded_wait: false,
                },
                &mut discarded,
                &mut allow,
            )
            .map_err(|_| EnableSurvey::failed(mask))?;
        if !drain.saw_empty || drain.fenced || !self.line.quiet_for(REPLY_QUIET) {
            return Ok(None);
        }

        let tx = self.line.tx_exchange(
            TxRequest {
                class,
                expect_reply: true,
                tx_deadline,
                close_deadline: Some(cutoff),
                positive_window: Some(REPLY_WINDOW),
                reply_window: Some(REPLY_WINDOW),
                min_close_reserve: REPLY_WINDOW,
            },
            packet,
            &job.fence,
            &sources,
        );
        match tx.tx {
            Tx::NotSent(
                TxRefusal::Io(_)
                | TxRefusal::InvalidShape(_)
                | TxRefusal::ByteCeilingExceeded { .. },
            )
            | Tx::Unproven { .. } => return Err(EnableSurvey::failed(mask)),
            Tx::NotSent(_) => return Ok(None),
            Tx::Proven { .. } => {}
        }

        let mut frames = RxSinkBuf::new(now);
        let status = self.line.pump_bounded(
            PumpBudget {
                max_probes: 8,
                deadline: cutoff,
                allow_bounded_wait: true,
            },
            &mut frames,
            &mut allow,
        );
        let closure = self.line.close_exchange(Some(cutoff));
        if tx.overran_deadline
            || tx.overran_closure
            || !status.is_ok_and(|status| !status.fenced && !status.saw_surplus)
            || matches!(
                closure.outcome,
                ClosureOutcome::Quarantined(_) | ClosureOutcome::NoActiveExchange
            )
            || closure.started_at != Some(tx.started_at)
        {
            return Err(EnableSurvey::failed(mask));
        }

        // The servo echoes neither register nor request sequence. Line attributes
        // the reply to the sole live exchange after quiet and a proven drain
        // exclude replies within the prior request's measured delay bound.
        let mut matched = [None; POSES_PER_EXCHANGE];
        let mut unreadable = 0;
        let first_axis = mask.trailing_zeros();
        for (i, &id) in ids.iter().enumerate() {
            matched[i] = frames.as_slice().iter().copied().find(|frame| {
                frame.attributed
                    && !frame.late
                    && frame.id == id
                    && frame.req_started_at == Some(tx.started_at)
                    && frame.request_register == Some(register)
                    && frame.params_len == width
                    && frame.error == 0
            });
            if matched[i].is_none() {
                unreadable |= 1 << (first_axis as usize + i);
            }
        }
        if unreadable != 0 {
            return Err(EnableSurvey::failed(unreadable));
        }
        Ok(Some(matched))
    }
}
