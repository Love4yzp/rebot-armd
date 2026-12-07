//! Stateful, filesystem-free JSON facade shared by native tests and the WASM ABI.
use std::cell::RefCell;
use std::collections::VecDeque;

use serde::Deserialize;
use serde_json::{json, Value};

use crate::collision::{CollisionGuard, CollisionPolicy, Sensitivity};
use crate::kinematics::{self as k, Mat3};
use crate::model::{ArmConfig, FollowingErrorPolicy, KeepoutBox};
use crate::motion::{self, GoalFrame, GoalSpec, JointPath, MotionError, PlanInput, Speed};
use crate::torque_guard::TorqueGuard;

const MAX_PATHS: usize = 32;

#[derive(Deserialize)]
#[serde(tag = "op", rename_all = "snake_case")]
enum Request {
    Version,
    InitProfile {
        robot: Option<String>,
        config_json: Option<Value>,
        urdf_xml: Option<String>,
    },
    SetKeepout {
        boxes: Vec<KeepoutBox>,
    },
    SetToolEnvelope {
        #[serde(default)]
        tcp_offset: Option<[f64; 3]>,
        #[serde(default)]
        extra_check_points_end_m: Option<Vec<[f32; 3]>>,
        #[serde(default)]
        permanent_tool_check_points_end_m: Option<Vec<[f32; 3]>>,
        #[serde(default)]
        transient_payload_check_points_end_m: Option<Vec<[f32; 3]>>,
    },
    FkPose {
        q_motor: [f64; 6],
        include_tool_tcp: Option<bool>,
    },
    PlanCartesian {
        q0_motor: [f64; 6],
        j7: f32,
        goal: Goal,
        speed_mps: Option<f64>,
        angular_rps: Option<f64>,
        speed_scale: Option<f64>,
        auto_yaw: Option<bool>,
        include_tool_tcp: Option<bool>,
    },
    SamplePath {
        path_id: u64,
        t_s: f64,
    },
    CheckWorkspace {
        q_motor: [f32; 7],
    },
    ResetGuards,
    StepGuards {
        dt_s: f64,
        torqued: bool,
        q_cmd: Vec<f32>,
        q_meas: Vec<f32>,
        torques_nm: Vec<f32>,
        collision_enabled: bool,
        collision_sensitivity: Option<Sensitivity>,
    },
    ComposeMjcf {
        base_xml: Option<String>,
        scene_world_xml: Option<String>,
        tool_manifest: Option<Box<crate::mjcf_compose::ToolManifest>>,
        tool_xml: Option<String>,
        tool_preset: Option<String>,
    },
    ResolveToolConfig {
        manifest: Box<crate::tool::ToolPackConfig>,
        #[serde(default)]
        robot_id: Option<String>,
    },
}

#[derive(Deserialize)]
struct Goal {
    xyz: [f64; 3],
    rpy: Option<[f64; 3]>,
    mat: Option<Mat3>,
}

impl Goal {
    fn orientation(&self) -> Result<Option<Mat3>, MotionError> {
        finite(&self.xyz, "goal.xyz")?;
        if self.rpy.is_some() && self.mat.is_some() {
            return invalid("goal accepts either rpy or mat, not both");
        }
        if let Some(rpy) = self.rpy {
            finite(&rpy, "goal.rpy")?;
            return Ok(Some(k::rpy_to_r(rpy[0], rpy[1], rpy[2])));
        }
        if let Some(mat) = self.mat {
            for row in &mat {
                finite(row, "goal.mat")?;
            }
            // A finite but non-orthonormal matrix is not a rotation and cannot be
            // passed to the planner's rotation logarithm.
            let gram = k::mul_t(&mat, &mat);
            if (0..3)
                .any(|i| (0..3).any(|j| (gram[i][j] - if i == j { 1.0 } else { 0.0 }).abs() > 1e-6))
                || k::dot(&mat[0], &k::cross(&mat[1], &mat[2])) < 1.0 - 1e-6
            {
                return invalid("goal.mat must be a proper orthonormal rotation matrix");
            }
            return Ok(Some(mat));
        }
        Ok(None)
    }
}

struct StoredPath {
    path: JointPath,
    generation: u64,
    workspace_revision: u64,
}

/// Deterministic aggregate tracking-error timer. Like the native supervisor,
/// any out-of-bound arm joint keeps the timer running; the gripper is excluded.
/// The native supervisor's wall-clock adapter is outside the Stage 1 whitelist.
#[derive(Default)]
pub struct FollowingErrorMonitor {
    elapsed_s: f64,
    fault_joint: Option<usize>,
}

impl FollowingErrorMonitor {
    pub fn step(
        &mut self,
        dt_s: f64,
        torqued: bool,
        q_cmd: &[f32],
        q_meas: &[f32],
        gripper_index: Option<usize>,
        policy: &FollowingErrorPolicy,
    ) -> Option<usize> {
        if self.fault_joint.is_some() {
            return self.fault_joint;
        }
        let outside = q_cmd
            .iter()
            .zip(q_meas)
            .enumerate()
            .find(|(i, (cmd, meas))| {
                Some(*i) != gripper_index
                    && (!meas.is_finite() || (**cmd - **meas).abs() > policy.max_error_rad)
            });
        if let Some((joint, _)) = outside.filter(|_| torqued) {
            self.elapsed_s += dt_s;
            if self.elapsed_s + 1e-12 >= policy.persistence_ms as f64 / 1000.0 {
                self.fault_joint = Some(joint);
            }
        } else {
            self.elapsed_s = 0.0;
        }
        self.fault_joint
    }
}

struct WasmEngine {
    config: ArmConfig,
    profile_keepouts: Vec<KeepoutBox>,
    generation: u64,
    workspace_revision: u64,
    next_path_id: u64,
    paths: VecDeque<(u64, StoredPath)>,
    simulation_s: f64,
    following_error: FollowingErrorMonitor,
    collision: CollisionGuard,
    collision_fault: bool,
    torque_guard: TorqueGuard,
}

impl Default for WasmEngine {
    fn default() -> Self {
        let mut config = ArmConfig::rebot_dm();
        let _ = config.validate();
        Self {
            profile_keepouts: config
                .workspace
                .as_ref()
                .map(|w| w.keepout_boxes.clone())
                .unwrap_or_default(),
            collision: CollisionGuard::from_policy(&config.collision.unwrap_or_default()),
            config,
            generation: 0,
            workspace_revision: 0,
            next_path_id: 1,
            paths: VecDeque::new(),
            simulation_s: 0.0,
            following_error: FollowingErrorMonitor::default(),
            collision_fault: false,
            torque_guard: TorqueGuard::default(),
        }
    }
}

thread_local! { static ENGINE: RefCell<WasmEngine> = RefCell::new(WasmEngine::default()); }

fn invalid<T>(message: impl Into<String>) -> Result<T, MotionError> {
    Err(MotionError::InvalidCommand(message.into()))
}

fn finite(values: &[f64], name: &str) -> Result<(), MotionError> {
    if values.iter().all(|v| v.is_finite()) {
        Ok(())
    } else {
        invalid(format!("{name} must contain finite numbers"))
    }
}

fn finite_f32(values: &[f32], name: &str) -> Result<(), MotionError> {
    if values.iter().all(|v| v.is_finite()) {
        Ok(())
    } else {
        invalid(format!("{name} must contain finite f32 numbers"))
    }
}

fn error_json(code: &str, message: impl std::fmt::Display) -> Value {
    json!({"ok": false, "code": code, "message": message.to_string()})
}

fn motion_error_json(error: &MotionError) -> Value {
    let mut v = error_json(error.code(), error);
    if let MotionError::WorkspaceViolation { detail, .. } = error {
        if let Some(c) = &detail.constraint_id { v["constraint_id"] = json!(c); }
        if let Some(g) = &detail.geometry_id { v["geometry_id"] = json!(g); }
        if let Some(p) = &detail.violation_phase { v["violation_phase"] = json!(p); }
        if let Some(r) = &detail.reason { v["reason"] = json!(r); }
    }
    v
}

/// Dispatch one request using thread-local simulation state. No filesystem or network I/O.
pub fn dispatch_json(req_json: &str) -> String {
    std::panic::catch_unwind(|| {
        let request = match serde_json::from_str::<Request>(req_json) {
            Ok(request) => request,
            Err(error) => return error_json("INVALID_COMMAND", error),
        };
        ENGINE.with(|engine| match engine.borrow_mut().dispatch(request) {
            Ok(value) => value,
            Err(error) => motion_error_json(&error),
        })
    })
    .unwrap_or_else(|_| error_json("INTERNAL", "core request panicked"))
    .to_string()
}

impl WasmEngine {
    fn reset_guards(&mut self) {
        self.simulation_s = 0.0;
        self.following_error = FollowingErrorMonitor::default();
        self.collision = CollisionGuard::from_policy(&self.config.collision.unwrap_or_default());
        self.collision_fault = false;
        self.torque_guard = TorqueGuard::default();
    }

    fn invalidate_paths(&mut self) {
        self.workspace_revision += 1;
        self.paths.clear();
    }

    fn dispatch(&mut self, request: Request) -> Result<Value, MotionError> {
        match request {
            Request::Version => Ok(
                json!({"ok": true, "armd_version": env!("CARGO_PKG_VERSION"), "core_version": 1}),
            ),
            Request::InitProfile {
                robot,
                config_json,
                urdf_xml,
            } => {
                let robot = robot.as_deref().unwrap_or("b601dm");
                if !matches!(robot, "b601dm" | "so-arm101") {
                    return invalid("unknown robot profile");
                }
                let custom_config = config_json.is_some();
                let mut config: ArmConfig = match config_json {
                    Some(value) => serde_json::from_value(value)
                        .map_err(|e| MotionError::InvalidCommand(e.to_string()))?,
                    None if robot == "so-arm101" => {
                        serde_json::from_str(include_str!("../../profiles/so_arm101.json"))
                            .map_err(|e| MotionError::InvalidCommand(e.to_string()))?
                    }
                    None => ArmConfig::rebot_dm(),
                };
                let urdf = urdf_xml.as_deref().or_else(|| {
                    if robot == "so-arm101" && !custom_config {
                        Some(include_str!("../../assets/so101_new_calib.urdf"))
                    } else {
                        None
                    }
                });
                config
                    .init_arm_model_in_memory(urdf)
                    .map_err(MotionError::InvalidCommand)?;
                config.validate().map_err(MotionError::InvalidCommand)?;
                if config.dof > 7 || config.arm_dof() > 6 {
                    return invalid(
                        "JSON core supports at most six arm joints and seven motor joints",
                    );
                }
                self.profile_keepouts = config
                    .workspace
                    .as_ref()
                    .map(|w| w.keepout_boxes.clone())
                    .unwrap_or_default();
                self.config = config;
                self.generation += 1;
                self.invalidate_paths();
                self.reset_guards();
                let c = &self.config;
                let offsets: Vec<f64> = c
                    .arm_model
                    .joint_map()
                    .iter()
                    .map(|j| j.offset_rad)
                    .collect();
                Ok(json!({"ok": true, "profile": {
                    "dof": c.dof, "arm_dof": c.arm_dof(), "model_offsets_rad": offsets,
                    "limits": c.limits, "workspace": c.workspace, "camera_mount": c.camera_mount,
                    "speed_cap": c.speed_cap,
                    "action_speed_max": {"linear_mps": motion::MAX_LINEAR_MPS, "angular_rps": motion::MAX_ANGULAR_RPS},
                    "following_error": c.following_error, "collision": c.collision, "torque_guard": c.torque_guard
                }}))
            }
            Request::SetKeepout { boxes } => {
                if self.config.kinematics.is_none() || self.config.workspace.is_none() {
                    return Err(MotionError::Unsupported(
                        "keep-out boxes need kinematics and a workspace".into(),
                    ));
                }
                KeepoutBox::validate_list(&boxes).map_err(MotionError::InvalidCommand)?;
                let effective: Vec<_> = self
                    .profile_keepouts
                    .iter()
                    .chain(&boxes)
                    .cloned()
                    .collect();
                KeepoutBox::validate_list(&effective).map_err(MotionError::InvalidCommand)?;
                self.config
                    .workspace
                    .as_mut()
                    .expect("workspace checked")
                    .keepout_boxes = effective.clone();
                self.invalidate_paths();
                Ok(
                    json!({"ok": true, "workspace_revision": self.workspace_revision, "effective_boxes": effective}),
                )
            }
            Request::SetToolEnvelope {
                tcp_offset,
                extra_check_points_end_m,
                permanent_tool_check_points_end_m,
                transient_payload_check_points_end_m,
            } => {
                if let Some(off) = &tcp_offset {
                    finite(off, "tcp_offset")?;
                }
                for (name, pts_opt) in [
                    ("extra_check_points_end_m", &extra_check_points_end_m),
                    ("permanent_tool_check_points_end_m", &permanent_tool_check_points_end_m),
                    ("transient_payload_check_points_end_m", &transient_payload_check_points_end_m),
                ] {
                    if let Some(pts) = pts_opt {
                        for p in pts {
                            finite_f32(p, name)?;
                        }
                    }
                }
                if self.config.kinematics.is_none() || self.config.workspace.is_none() {
                    return Err(MotionError::Unsupported(
                        "tool envelope needs kinematics and a workspace".into(),
                    ));
                }
                if self.config.active_tool.is_stock
                    && permanent_tool_check_points_end_m
                        .as_ref()
                        .is_some_and(|p| !p.is_empty())
                    && tcp_offset.is_none()
                {
                    return Err(MotionError::InvalidCommand(
                        "switching from stock to non-stock custom_envelope with permanent_tool_check_points_end_m requires explicit tcp_offset".into(),
                    ));
                }
                let mut candidate = self.config.clone();
                if let Some(off) = tcp_offset {
                    candidate.tcp_offset = off;
                }
                if let Some(perm) = permanent_tool_check_points_end_m {
                    candidate.permanent_tool_check_points_end_m = perm;
                }
                if let Some(payload) = transient_payload_check_points_end_m {
                    candidate.transient_payload_check_points_end_m = payload;
                } else if let Some(extra) = extra_check_points_end_m {
                    candidate.transient_payload_check_points_end_m = extra;
                }
                candidate
                    .rebuild_effective_check_points()
                    .map_err(MotionError::InvalidCommand)?;
                if candidate.tcp_offset != [0.0; 3] || !candidate.permanent_tool_check_points_end_m.is_empty() {
                    let robot_id = candidate
                        .profile_id
                        .as_deref()
                        .and_then(crate::tool::normalize_robot_id)
                        .unwrap_or("unknown");
                    let (max_w, grasp_h) = crate::tool::baseline_grasp_limits(&candidate);
                    let edge_to_low = candidate.calibration_tool.as_ref().and_then(|c| c.edge_to_low_m);
                    candidate.active_tool = crate::tool::ActiveToolInfo {
                        schema_version: 1,
                        id: "custom_envelope".into(),
                        is_stock: false,
                        kind: "gripper".into(),
                        tcp_offset_m: candidate.tcp_offset,
                        config_digest: crate::tool::compute_tool_config_digest(
                            robot_id,
                            "custom_envelope",
                            "gripper",
                            candidate.tcp_offset,
                            &candidate.permanent_tool_check_points_end_m,
                            candidate.physical_contact_end_m,
                            candidate.contact_opening_m,
                            None,
                            candidate.gripper_policy.as_ref(),
                            max_w,
                            grasp_h,
                            edge_to_low,
                        ),
                        pack_digest: None,
                        commissioning_required: false,
                    };
                } else {
                    candidate.active_tool = crate::tool::stock_active_tool_info(&candidate);
                }
                candidate.validate().map_err(MotionError::InvalidCommand)?;
                if self.config.tcp_offset != candidate.tcp_offset
                    || self.config.permanent_tool_check_points_end_m != candidate.permanent_tool_check_points_end_m
                    || self.config.transient_payload_check_points_end_m != candidate.transient_payload_check_points_end_m
                    || self.config.workspace.as_ref().map(|w| &w.check_points_end_m)
                        != candidate.workspace.as_ref().map(|w| &w.check_points_end_m)
                {
                    self.config = candidate;
                    self.invalidate_paths();
                }
                Ok(json!({"ok": true, "workspace_revision": self.workspace_revision}))
            }
            Request::FkPose {
                q_motor,
                include_tool_tcp,
            } => {
                finite(&q_motor, "q_motor")?;
                let end = self.config.arm_model.fk(&q_motor);
                let pose = if include_tool_tcp.unwrap_or(false) {
                    self.config.end_to_tcp(&end)
                } else {
                    end
                };
                Ok(
                    json!({"ok": true, "xyz": pose.p, "rpy": k::r_to_rpy(&pose.r), "rot_mat": pose.r}),
                )
            }
            Request::PlanCartesian {
                q0_motor,
                j7,
                goal,
                speed_mps,
                angular_rps,
                speed_scale,
                auto_yaw,
                include_tool_tcp,
            } => {
                finite(&q0_motor, "q0_motor")?;
                finite_f32(&[j7], "j7")?;
                if self.config.kinematics.is_none() || self.config.dof != self.config.arm_dof() + 1
                {
                    return Err(MotionError::Unsupported(
                        "Cartesian planning needs an arm and a gripper".into(),
                    ));
                }
                let scale = speed_scale.unwrap_or(1.0);
                if !scale.is_finite() || scale <= 0.0 {
                    return invalid("speed_scale must be positive and finite");
                }
                let goal_frame = if include_tool_tcp.unwrap_or(false) {
                    GoalFrame::Tcp
                } else {
                    GoalFrame::EndLink
                };
                let input = PlanInput {
                    q0: q0_motor,
                    j7,
                    limits: self.planning_limits(),
                    speed_cap: self.config.speed_cap,
                    ws: self.config.workspace.clone(),
                    cam: self.config.camera_mount.clone(),
                    arm: self.config.arm_model.clone(),
                    epoch: self.generation,
                    workspace_revision: self.workspace_revision,
                    power: self.config.power_budget.clone(),
                    static_restricted: false,
                    tcp_offset: self.config.tcp_offset,
                    goal_frame,
                };
                let r = goal.orientation()?;
                let spec = match auto_yaw {
                    Some(auto_yaw) => GoalSpec::AbsoluteEx {
                        p: goal.xyz,
                        r,
                        auto_yaw,
                    },
                    None => GoalSpec::Absolute { p: goal.xyz, r },
                };
                let (target, opts) = motion::resolve_goal_opts(&input, &spec);
                let path = motion::plan_cartesian_opts(
                    &input,
                    target,
                    Speed {
                        linear: speed_mps.unwrap_or(motion::DEFAULT_LINEAR_MPS) * scale,
                        angular: angular_rps.unwrap_or(motion::DEFAULT_ANGULAR_RPS),
                    },
                    opts,
                )?;
                let id = self.next_path_id;
                self.next_path_id += 1;
                let response = json!({"ok": true, "path_id": id, "generation": self.generation,
                    "workspace_revision": self.workspace_revision, "duration_s": path.duration,
                    "power_scale": path.power_scale, "samples": path.q.len(), "last_q": path.last()});
                self.paths.push_back((
                    id,
                    StoredPath {
                        path,
                        generation: self.generation,
                        workspace_revision: self.workspace_revision,
                    },
                ));
                if self.paths.len() > MAX_PATHS {
                    self.paths.pop_front();
                }
                Ok(response)
            }
            Request::SamplePath { path_id, t_s } => {
                if !t_s.is_finite() || t_s < 0.0 {
                    return invalid("t_s must be finite and nonnegative");
                }
                let Some((_, stored)) = self.paths.iter().find(|(id, _)| *id == path_id) else {
                    return Ok(error_json("PLAN_STALE", "path was invalidated or evicted"));
                };
                if stored.generation != self.generation
                    || stored.workspace_revision != self.workspace_revision
                {
                    return Ok(error_json("PLAN_STALE", "profile or workspace changed"));
                }
                Ok(
                    json!({"ok": true, "q_motor": stored.path.position_at_time(t_s),
                    "done": t_s >= stored.path.duration, "progress": (t_s / stored.path.duration).clamp(0.0, 1.0)}),
                )
            }
            Request::CheckWorkspace { q_motor } => {
                finite_f32(&q_motor, "q_motor")?;
                let Some(ws) = self
                    .config
                    .workspace
                    .as_ref()
                    .filter(|_| self.config.kinematics.is_some())
                else {
                    return Err(MotionError::Unsupported(
                        "workspace check is disabled".into(),
                    ));
                };
                let violation = self.config.arm_model.workspace_violation_with_tcp(
                    &q_motor,
                    ws,
                    &self.config.camera_mount,
                    self.config.tcp_offset,
                );
                Ok(json!({"ok": true, "violation_total": violation.total,
                    "violated": violation.total > k::WORKSPACE_EPS,
                    "worst": violation.worst.map(|w| json!({"point": w.point, "limit": w.label(ws),
                        "value": w.value, "bound": w.bound, "keepout": w.keepout}))}))
            }
            Request::ResetGuards => {
                self.reset_guards();
                Ok(json!({"ok": true}))
            }
            Request::StepGuards {
                dt_s,
                torqued,
                q_cmd,
                q_meas,
                torques_nm,
                collision_enabled,
                collision_sensitivity,
            } => self.step_guards(
                dt_s,
                torqued,
                &q_cmd,
                &q_meas,
                &torques_nm,
                collision_enabled,
                collision_sensitivity,
            ),
            Request::ComposeMjcf {
                base_xml,
                scene_world_xml,
                tool_manifest,
                tool_xml,
                tool_preset,
            } => {
                let preset = match tool_preset.as_deref() {
                    Some(id) => {
                        Some(crate::mjcf_compose::builtin_tool_preset(id).ok_or_else(|| {
                            MotionError::InvalidCommand(format!("unknown tool preset '{id}'"))
                        })?)
                    }
                    None => None,
                };
                let manifest = tool_manifest
                    .as_deref()
                    .or_else(|| preset.as_ref().map(|p| &p.0));
                let xml = tool_xml.as_deref().or_else(|| preset.as_ref().map(|p| p.1));
                let xml = crate::mjcf_compose::compose_mjcf(
                    base_xml
                        .as_deref()
                        .unwrap_or(crate::mjcf_compose::FALLBACK_BASE_XML),
                    scene_world_xml.as_deref(),
                    manifest,
                    xml,
                )
                .map_err(MotionError::InvalidCommand)?;
                Ok(json!({"ok": true, "xml": xml}))
            }
            Request::ResolveToolConfig { manifest, robot_id } => {
                let summary = crate::tool::resolve_tool_config_summary(
                    &manifest,
                    robot_id.as_deref(),
                )
                .map_err(MotionError::InvalidCommand)?;
                serde_json::to_value(summary)
                    .map_err(|e| MotionError::InvalidCommand(e.to_string()))
            }
        }
    }

    fn step_guards(
        &mut self,
        dt_s: f64,
        torqued: bool,
        q_cmd: &[f32],
        q_meas: &[f32],
        torques: &[f32],
        collision_enabled: bool,
        sensitivity: Option<Sensitivity>,
    ) -> Result<Value, MotionError> {
        if !dt_s.is_finite() || dt_s <= 0.0 || !(self.simulation_s + dt_s).is_finite() {
            return invalid("dt_s must be positive and finite");
        }
        for (name, values) in [
            ("q_cmd", q_cmd),
            ("q_meas", q_meas),
            ("torques_nm", torques),
        ] {
            if values.len() != self.config.dof {
                return invalid(format!("{name} needs {} values", self.config.dof));
            }
            finite_f32(values, name)?;
        }
        let available = self.config.gravity_model.is_some() && self.config.arm_dof() == 6;
        if collision_enabled && !available {
            return Err(MotionError::Unsupported(
                "collision guard needs a six-joint arm with a gravity model".into(),
            ));
        }
        let residual = if collision_enabled {
            let gravity = self
                .config
                .arm_model
                .gravity_torques(q_meas)
                .map_err(|e| MotionError::InvalidCommand(e.to_string()))?;
            Some(std::array::from_fn(|j| torques[j] - gravity[j]))
        } else {
            None
        };
        self.simulation_s += dt_s;
        let following = self.following_error.step(
            dt_s,
            torqued && !self.collision_fault,
            q_cmd,
            q_meas,
            self.config.gripper_index(),
            &self.config.following_error,
        );
        let operational = torqued && following.is_none() && !self.collision_fault;
        let policy = self.config.collision.unwrap_or_default();
        self.collision.enabled = collision_enabled;
        if let Some(sensitivity) = sensitivity {
            self.collision.sensitivity = sensitivity;
        }
        let supported = self.supported_joints(q_meas, &policy);
        let collision = self.collision.step_guard(
            residual.as_ref(),
            dt_s,
            self.simulation_s,
            &policy,
            operational,
            torqued && !self.collision_fault,
            &supported,
        );
        self.collision_fault |= collision.escalated;
        if let Some(policy) = self.config.torque_guard {
            let thresholds = policy.thresholds(&self.config);
            self.torque_guard.step(
                torques,
                &thresholds,
                dt_s,
                self.simulation_s,
                &policy,
                operational && !self.collision_fault,
                operational && !self.collision_fault,
                q_meas,
                q_cmd,
                Some(q_cmd),
            );
            if let Some(hold) = self.torque_guard.hold.as_mut() {
                let limit = &self.config.limits[hold.joint];
                hold.hold_q = hold.hold_q.clamp(limit.min_position, limit.max_position);
            }
        }
        let fault = if following.is_some() {
            Some("FOLLOWING_ERROR")
        } else if self.collision_fault {
            Some("COLLISION")
        } else {
            None
        };
        Ok(json!({"ok": true, "following_error": following.is_some(),
            "following_error_joint": following, "collision": self.collision_fault || self.collision.hold.is_some(),
            "collision_fault": self.collision_fault, "collision_hold": self.collision.hold.is_some(),
            "torque_hold": self.torque_guard.hold.is_some(), "fault": fault,
            "code": fault, "simulation_s": self.simulation_s}))
    }

    // Native plan_input applies these profile caps before entering the shared planner.
    fn planning_limits(&self) -> Vec<crate::model::JointLimit> {
        let mut limits = self.config.limits.clone();
        let scale = self
            .config
            .speed_cap
            .and_then(|cap| cap.joint_velocity_scale)
            .unwrap_or(1.0);
        for (joint, limit) in limits.iter_mut().enumerate() {
            if Some(joint) != self.config.gripper_index() {
                if let Some(cap) = self.config.planned_max_velocity {
                    limit.max_velocity = limit.max_velocity.min(cap);
                }
                limit.max_velocity *= scale;
            }
        }
        limits
    }

    fn supported_joints(&self, q: &[f32], policy: &CollisionPolicy) -> [bool; 6] {
        let mut supported = [false; 6];
        let Some(rest) = self.config.resting_pose.as_ref() else {
            return supported;
        };
        let n = self.config.resting_arm_joints();
        let home = self.config.resting_positions();
        if n > 0
            && (0..n).all(
                |j| match (q.get(j), home.get(j), rest.position_tolerances.get(j)) {
                    (Some(q), Some(home), Some(tolerance)) => (q - home).abs() <= *tolerance,
                    _ => false,
                },
            )
        {
            if let Some(exempt) = policy.rest_exempt_joints {
                supported = exempt;
            } else {
                for &(j, _) in &rest.support_torque_limits {
                    if j < 6 {
                        supported[j] = true;
                    }
                }
            }
        }
        supported
    }
}

/// Allocate an exact byte slice. Ownership passes to the caller until `armd_dealloc`.
#[cfg(target_arch = "wasm32")]
#[no_mangle]
pub extern "C" fn armd_alloc(len: usize) -> *mut u8 {
    Box::into_raw(vec![0u8; len].into_boxed_slice()).cast::<u8>()
}

/// # Safety
/// `ptr` and `len` must identify a live allocation returned by `armd_alloc`,
/// and must be freed exactly once. A null pointer is ignored.
#[cfg(target_arch = "wasm32")]
#[no_mangle]
pub unsafe extern "C" fn armd_dealloc(ptr: *mut u8, len: usize) {
    if !ptr.is_null() {
        drop(unsafe { Box::from_raw(std::ptr::slice_from_raw_parts_mut(ptr, len)) });
    }
}

/// # Safety
/// `ptr` must identify `len` readable bytes in WASM memory for this call.
/// A null pointer is accepted only for an empty request.
#[cfg(target_arch = "wasm32")]
#[no_mangle]
pub unsafe extern "C" fn armd_call_json(ptr: *const u8, len: usize) -> u64 {
    let response = std::panic::catch_unwind(|| {
        if ptr.is_null() && len != 0 {
            return error_json("INVALID_COMMAND", "null request pointer").to_string();
        }
        let bytes = if len == 0 {
            &[]
        } else {
            unsafe { std::slice::from_raw_parts(ptr, len) }
        };
        match std::str::from_utf8(bytes) {
            Ok(request) => dispatch_json(request),
            Err(error) => error_json("INVALID_COMMAND", error).to_string(),
        }
    })
    .unwrap_or_else(|_| error_json("INTERNAL", "core request panicked").to_string());
    let bytes = response.into_bytes().into_boxed_slice();
    let len = bytes.len();
    let ptr = Box::into_raw(bytes).cast::<u8>();
    ((ptr as u32 as u64) << 32) | len as u32 as u64
}

/// # Safety
/// `ptr` and `len` must be the result pair from `armd_call_json`, freed exactly once.
#[cfg(target_arch = "wasm32")]
#[no_mangle]
pub unsafe extern "C" fn armd_free_result(ptr: *mut u8, len: usize) {
    if !ptr.is_null() {
        drop(unsafe { Box::from_raw(std::ptr::slice_from_raw_parts_mut(ptr, len)) });
    }
}

pub mod jog;

#[cfg(test)]
mod tests;
