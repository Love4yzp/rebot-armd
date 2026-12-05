use super::{Centred, Orchestrator};
use crate::kinematics::{self, Pose, Vec3};
use crate::macro_action::{Stop, fail};
use crate::motion::{self, GoalFrame, GoalSpec, MotionError, RelFrame, Speed};
use crate::rt_core::action_diag::ActionDiagKind;

impl Orchestrator {
    pub(super) async fn report_tool_tilt(&self, tilt_deg: f64) {
        let tool_tilt_deg = tilt_deg as f32;
        self.emit_diag(ActionDiagKind::ToolTilt { tool_tilt_deg });
        self.update_action_if_legacy(|a| a.tool_tilt_deg = Some(tool_tilt_deg))
            .await;
    }

    pub(super) async fn choose_alignment(
        &self,
        c: &Centred,
        plane: f64,
        tilted: bool,
        multiview: Option<&crate::grasp_select::multiview::MultiviewEvidence>,
    ) -> (Option<f64>, String) {
        let (turn, align) = if self.setup.align_j6 {
            self.align_turn(c, plane, tilted, multiview).await
        } else {
            (None, "off".to_string())
        };
        self.emit_diag(crate::rt_core::action_diag::ActionDiagKind::Align {
            align: crate::rt_core::action_diag::ShortLabel::new_truncated(&align),
            turn_rad: turn.map(|t| t as f32),
        });
        self.update_action_if_legacy(|a| {
            a.align = Some(align.clone());
            a.align_turn_rad = turn.map(|t| t as f32);
        })
        .await;

        (turn, align)
    }

    /// Keep the final insertion on the settled tool axis, and use the same contact
    /// for the jaw gate. The contact tolerance includes position and angular IK error.
    pub(super) async fn check_tilted_contact(
        &self,
        target: Option<Vec3>,
    ) -> Result<Option<Vec3>, Stop> {
        let Some(target) = target else {
            return Ok(None);
        };
        let pose = self.tcp_pose().await;
        let tool_axis = kinematics::column(&pose.r, 0);
        let dz = target[2] - pose.p[2];
        if !(dz < 0.0 && tool_axis[2] < -0.5) {
            return Err(fail(
                "CENTRING_FAILED",
                "Tilted insertion must descend to the contact plane",
            ));
        }
        let distance = dz / tool_axis[2];
        let p = kinematics::add(&pose.p, &tool_axis.map(|v| v * distance));
        let tolerance = 2.0 * (kinematics::PAR.tol_pos + distance * kinematics::PAR.tol_rot);
        let miss = kinematics::norm(&kinematics::sub(&p, &target));
        if !miss.is_finite() || miss > tolerance {
            return Err(fail(
                "CENTRING_FAILED",
                "Settled tool axis misses the tilted grasp contact",
            ));
        }
        Ok(Some([p[0], p[1], target[2]]))
    }

    /// A tilted route must not enter the same upright limit on its optional recenter leg.
    pub(super) async fn upright_recentre_hits_limit(&self, p: Vec3) -> Result<bool, Stop> {
        let snap = self.ctx.snapshot(self.deadline).await?;
        let input = snap
            .plan_input_in(GoalFrame::Tcp)
            .map_err(crate::macro_action::arm_fail)?;
        let goal = motion::resolve_goal(&input, &GoalSpec::Absolute { p, r: None });
        let result = motion::plan_cartesian(
            &input,
            goal,
            Speed {
                linear: self.setup.descend_speed_mps,
                angular: motion::DEFAULT_ANGULAR_RPS,
            },
        );
        Ok(
            matches!(result, Err(MotionError::PlanningLimitExceeded { s: Some(sample), .. }) if sample > 0.0),
        )
    }

    /// Keep the existing look-down centring and mid-height correction upright. Once settled,
    /// move up-axis from the same contact and realign the jaws for the tilted tool pose.
    pub(super) async fn transition_look_down_tilt(
        &self,
        centred: &Centred,
        plane: f64,
        close_h: f64,
        tilt_deg: f64,
        multiview: Option<&crate::grasp_select::multiview::MultiviewEvidence>,
    ) -> Result<(Vec3, String), Stop> {
        let vertical = self.tcp_pose().await;
        let contact = [vertical.p[0], vertical.p[1], self.setup.table_z_m + close_h];
        let vertical = Pose::new(crate::grasp::look_down(&vertical.r), vertical.p);
        let pose = crate::grasp::tilted_pregrasp(vertical, contact, tilt_deg);
        self.move_arm_in(
            GoalFrame::Tcp,
            "transition",
            GoalSpec::Absolute {
                p: pose.p,
                r: Some(pose.r),
            },
            self.setup.approach_speed_mps,
        )
        .await?;
        self.report_tool_tilt(tilt_deg).await;
        let (turn, align) = self.choose_alignment(centred, plane, true, multiview).await;
        if let Some(turn) = turn {
            self.move_arm_in(
                GoalFrame::Tcp,
                "align",
                GoalSpec::Relative {
                    frame: RelFrame::Tool,
                    d: [0.0; 3],
                    dyaw: 0.0,
                    dpitch: 0.0,
                    droll: turn,
                    level: false,
                    auto_yaw: None,
                },
                self.setup.approach_speed_mps,
            )
            .await?;
        }
        Ok((contact, align))
    }
}
