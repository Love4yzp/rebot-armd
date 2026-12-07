//! Profile `ui` declaration: what the cockpit may construct for this arm.
//!
//! The profile's optional `ui` object is validated against the effective chain, gripper and
//! capabilities, and the supported subset is published in `/api/v1/observation/schema` as `ui`.
//! A missing declaration grants joint-only operation; a malformed optional feature disables
//! only that feature and is listed in `dropped`. Startup never fails on this block.
//! The cockpit derives every control it offers from this subset alone (no profile-id or joint-count
//! guesses): the control family (`cartesian`), calibration operations (`inspect` = the family's built-in
//! Inspect target, `wizard` / `hand_eye` = B601 client-IK calibration), named presets and per-joint
//! jog signs.

use std::collections::BTreeMap;

use serde::{Deserialize, Serialize};
use serde_json::{json, Map, Value};

use super::ArmConfig;

/// Cartesian control families the cockpit implements.
pub const CARTESIAN_MODES: [&str; 3] = ["client_ik_b601", "move_relative", "joint_only"];
/// Calibration operations the cockpit implements.
pub const CALIBRATION_OPS: [&str; 3] = ["inspect", "wizard", "hand_eye"];
const KEYS: [&str; 5] = ["cartesian", "calibration", "presets", "model", "jog_sign"];

/// Published, validated subset of the profile `ui` declaration.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct ArmUi {
    /// The profile has a `ui` object.
    pub declared: bool,
    /// One of [`CARTESIAN_MODES`]; `joint_only` when undeclared or unsupported.
    pub cartesian: String,
    /// Supported calibration operations (subset of [`CALIBRATION_OPS`]).
    #[serde(default)]
    pub calibration: Vec<String>,
    /// Named motor-space presets (rad, one value per joint, inside the joint limits).
    #[serde(default)]
    pub presets: BTreeMap<String, Vec<f64>>,
    /// Jog direction per joint (+1 / -1, one per joint): UI "positive" -> joint rad sign. Empty = +1 for all.
    #[serde(default)]
    pub jog_sign: Vec<i8>,
    /// Visual model binding; None = no model.
    #[serde(default)]
    pub model: Option<ArmUiModel>,
    /// Declared features armd did not publish, each with the reason.
    #[serde(default)]
    pub dropped: Vec<String>,
    /// Cockpit WASM Cartesian jog (`GET /api/v1/kinematics/model`, wasm-jog-spec 3.1), set by
    /// armd when it serves the schema; absent from older armd.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub wasm_jog: Option<crate::jog::WasmJogCapability>,
}

impl Default for ArmUi {
    fn default() -> Self {
        Self { declared: false, cartesian: "joint_only".into(), calibration: Vec::new(), presets: BTreeMap::new(), jog_sign: Vec::new(), model: None, dropped: Vec::new(), wasm_jog: None }
    }
}

/// `ui.model`: package-relative URDF and mesh manifest, ordered URDF joint names for the arm
/// joints (sign and offset come from `model_joint_map`), tip link and optional jaw binding.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct ArmUiModel {
    pub urdf: String,
    pub mesh_manifest: String,
    pub joint_names: Vec<String>,
    pub tip_link: String,
    #[serde(default)]
    pub jaw: Option<ArmUiJaw>,
}

/// URDF joints driven by the gripper joint (`prismatic_pair`: two fingers; `revolute`: one jaw).
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct ArmUiJaw {
    pub kind: String,
    pub joints: Vec<String>,
}

/// The B601-DM declaration (also in `kits/recamera-b601dm/profile/rebot-b601dm.json`).
pub fn b601_dm_decl() -> Value {
    json!({
        "cartesian": "client_ik_b601",
        "calibration": ["inspect", "wizard", "hand_eye"],
        "jog_sign": [-1, 1, -1, -1, 1, 1, 1],
        "model": {
            "urdf": "reBot-DevArm_gripper.urdf", "mesh_manifest": "meshes/manifest.json",
            "joint_names": ["joint1", "joint2", "joint3", "joint4", "joint5", "joint6"], "tip_link": "end_link",
            "jaw": { "kind": "prismatic_pair", "joints": ["left_finger_joint", "right_finger_joint"] }
        }
    })
}

fn rel_path(v: Option<&Value>, ext: &str) -> Result<String, String> {
    let s = v.and_then(Value::as_str).ok_or("missing path")?;
    let ok = !s.is_empty() && s.len() <= 128 && s.ends_with(ext) && !s.starts_with('/') && !s.contains('\\')
        && s.split('/').all(|p| !p.is_empty() && p != "." && p != "..");
    if ok { Ok(s.to_string()) } else { Err(format!("'{s}' is not a package-relative {ext} path")) }
}

fn names(v: Option<&Value>) -> Result<Vec<String>, String> {
    let a = v.and_then(Value::as_array).ok_or("missing name list")?;
    a.iter().map(|n| n.as_str().filter(|s| !s.is_empty() && s.len() <= 64).map(str::to_string).ok_or_else(|| "invalid name".to_string())).collect()
}

fn model(v: &Value, config: &ArmConfig, gripper: bool) -> Result<ArmUiModel, String> {
    let o = v.as_object().ok_or("not an object")?;
    if let Some(k) = o.keys().find(|k| !["urdf", "mesh_manifest", "joint_names", "tip_link", "jaw"].contains(&k.as_str())) {
        return Err(format!("unknown field '{k}'"));
    }
    let joint_names = names(o.get("joint_names"))?;
    let arm = config.arm_joint_indices().len();
    if joint_names.len() != arm {
        return Err(format!("joint_names has {} names, the arm has {arm} joints", joint_names.len()));
    }
    let tip_link = o.get("tip_link").and_then(Value::as_str).filter(|s| !s.is_empty() && s.len() <= 64).ok_or("missing tip_link")?.to_string();
    let jaw = match o.get("jaw") {
        None | Some(Value::Null) => None,
        Some(j) => {
            let jaw: ArmUiJaw = serde_json::from_value(j.clone()).map_err(|e| format!("jaw: {e}"))?;
            let n = match jaw.kind.as_str() { "prismatic_pair" => 2, "revolute" => 1, k => return Err(format!("jaw kind '{k}' unknown")) };
            if !gripper { return Err("jaw declared but the profile has no gripper".into()); }
            if jaw.joints.len() != n || jaw.joints.iter().any(|s| s.is_empty()) { return Err(format!("jaw '{}' needs {n} joint names", jaw.kind)); }
            Some(jaw)
        }
    };
    Ok(ArmUiModel { urdf: rel_path(o.get("urdf"), ".urdf")?, mesh_manifest: rel_path(o.get("mesh_manifest"), ".json")?, joint_names, tip_link, jaw })
}

fn cartesian(v: &Value, config: &ArmConfig) -> Result<String, String> {
    let m = v.as_str().filter(|m| CARTESIAN_MODES.contains(m)).ok_or_else(|| format!("{v} is not one of {CARTESIAN_MODES:?}"))?;
    let kin = config.kinematics.is_some() && config.has_cartesian_with_gripper();
    match m {
        "client_ik_b601" if !(kin && config.six_plus_gripper()) => Err("client_ik_b601 needs the B601 chain (6 arm joints + gripper, kinematics)".into()),
        "move_relative" if !kin => Err("move_relative needs kinematics and an arm with a gripper".into()),
        _ => Ok(m.to_string()),
    }
}

/// The control family a calibration operation runs on: the wizard and hand-eye capture use the B601
/// client IK model. Inspect is built in for client_ik_b601 only; a move_relative arm offers it only
/// with a named `inspect` preset (the cockpit has no other Inspect target for it).
fn calibration_family(op: &str, cartesian: &str, presets: &BTreeMap<String, Vec<f64>>) -> Result<(), String> {
    match (op, cartesian) {
        (_, "joint_only") => Err("needs Cartesian control".into()),
        ("wizard" | "hand_eye", c) if c != "client_ik_b601" => Err("needs cartesian client_ik_b601".into()),
        ("inspect", "move_relative") if !presets.contains_key("inspect") => Err("move_relative needs a preset named 'inspect'".into()),
        _ => Ok(()),
    }
}

impl ArmUi {
    /// Validate `config.ui` and return the supported subset.
    pub fn resolve(config: &ArmConfig) -> Self {
        let mut ui = Self::default();
        let Some(decl) = config.ui.as_ref() else { return ui };
        let Some(o) = decl.as_object() else {
            ui.dropped.push("ui: not an object".into());
            return ui;
        };
        ui.declared = true;
        let drop = |ui: &mut Self, what: &str, why: String| ui.dropped.push(format!("{what}: {why}"));
        for k in o.keys().filter(|k| !KEYS.contains(&k.as_str())) {
            drop(&mut ui, k, "unknown field".into());
        }
        if let Some(v) = o.get("cartesian") {
            match cartesian(v, config) { Ok(m) => ui.cartesian = m, Err(e) => drop(&mut ui, "cartesian", e) }
        }
        let gripper = config.gripper_index().is_some_and(|g| g < config.dof) && config.gripper_policy.is_some();
        // Presets before calibration: move_relative Inspect needs the `inspect` preset.
        match o.get("presets").map(|v| v.as_object()) {
            None => {}
            Some(None) => drop(&mut ui, "presets", "not an object".into()),
            Some(Some(p)) => Self::presets(&mut ui, p, config),
        }
        if let Some(v) = o.get("calibration") {
            match v.as_array() {
                None => drop(&mut ui, "calibration", "not a list".into()),
                Some(ops) => {
                    for op in ops {
                        match op.as_str() {
                            Some(s) if CALIBRATION_OPS.contains(&s) && ui.calibration.iter().any(|c| c == s) => drop(&mut ui, "calibration", format!("{s} repeats")),
                            Some(s) if CALIBRATION_OPS.contains(&s) => match calibration_family(s, &ui.cartesian, &ui.presets) {
                                Ok(()) => ui.calibration.push(s.into()),
                                Err(e) => drop(&mut ui, &format!("calibration.{s}"), e),
                            },
                            _ => drop(&mut ui, "calibration", format!("{op} is not one of {CALIBRATION_OPS:?} or repeats")),
                        }
                    }
                }
            }
        }
        if let Some(v) = o.get("jog_sign") {
            let signs: Option<Vec<i8>> = v.as_array().and_then(|a| a.iter().map(|x| x.as_i64().filter(|x| *x == 1 || *x == -1).map(|x| x as i8)).collect());
            match signs {
                Some(s) if s.len() == config.dof => ui.jog_sign = s,
                _ => drop(&mut ui, "jog_sign", format!("needs {} values, each 1 or -1", config.dof)),
            }
        }
        if let Some(v) = o.get("model") {
            match model(v, config, gripper) { Ok(m) => ui.model = Some(m), Err(e) => drop(&mut ui, "model", e) }
        }
        ui
    }

    fn presets(ui: &mut Self, p: &Map<String, Value>, config: &ArmConfig) {
        for (name, v) in p {
            let named = !name.is_empty() && name.len() <= 32 && name.chars().all(|c| c.is_ascii_alphanumeric() || c == '_' || c == '-');
            let q: Option<Vec<f64>> = v.as_array().and_then(|a| a.iter().map(Value::as_f64).collect());
            let ok = named && q.as_ref().is_some_and(|q| q.len() == config.dof && q.iter().zip(&config.limits).all(|(x, l)| x.is_finite() && *x >= l.min_position as f64 && *x <= l.max_position as f64));
            match q {
                Some(q) if ok => { ui.presets.insert(name.clone(), q); }
                _ => ui.dropped.push(format!("presets.{name}: needs {} finite values inside the joint limits", config.dof)),
            }
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn so() -> ArmConfig { ArmConfig::from_profile_file(concat!(env!("CARGO_MANIFEST_DIR"), "/profiles/so_arm101.json")).unwrap() }

    fn with(mut c: ArmConfig, ui: Value) -> ArmUi { c.ui = Some(ui); ArmUi::resolve(&c) }

    #[test]
    fn absent_declaration_is_joint_only() {
        let ui = ArmUi::resolve(&ArmConfig::default());
        assert_eq!(ui, ArmUi::default());
        assert_eq!(ui.cartesian, "joint_only");
    }

    #[test]
    fn dm_declaration_is_published_whole() {
        let ui = ArmUi::resolve(&ArmConfig::rebot_dm());
        assert!(ui.declared && ui.dropped.is_empty(), "{:?}", ui.dropped);
        assert_eq!(ui.cartesian, "client_ik_b601");
        assert_eq!(ui.calibration, ["inspect", "wizard", "hand_eye"]);
        assert_eq!(ui.jog_sign, [-1, 1, -1, -1, 1, 1, 1]);
        assert_eq!(ui.model.unwrap().jaw.unwrap().joints.len(), 2);
    }

    #[test]
    fn dm_kit_profile_matches_the_factory_declaration() {
        let p = std::fs::read_to_string(concat!(env!("CARGO_MANIFEST_DIR"), "/kits/recamera-b601dm/profile/rebot-b601dm.json")).unwrap();
        let v: Value = serde_json::from_str(&p).unwrap();
        assert_eq!(v["ui"], b601_dm_decl());
    }

    #[test]
    fn so_profile_declares_move_relative_and_revolute_jaw() {
        let ui = ArmUi::resolve(&so());
        assert!(ui.dropped.is_empty(), "{:?}", ui.dropped);
        assert_eq!(ui.cartesian, "move_relative");
        assert!(ui.calibration.is_empty());
        assert_eq!(ui.presets.keys().collect::<Vec<_>>(), ["inspect"]);
        assert_eq!(ui.jog_sign, [-1, 1, -1, -1, 1, 1]);
        let m = ui.model.unwrap();
        assert_eq!((m.joint_names.len(), m.tip_link.as_str(), m.jaw.unwrap().kind.as_str()), (5, "gripper_frame_link", "revolute"));
    }

    #[test]
    fn unsupported_cartesian_falls_back_and_disables_calibration() {
        // B601 client IK on SO (5 arm joints) and move_relative without kinematics.
        let ui = with(so(), json!({ "cartesian": "client_ik_b601", "calibration": ["inspect"] }));
        assert_eq!(ui.cartesian, "joint_only");
        assert!(ui.calibration.is_empty());
        assert_eq!(ui.dropped.len(), 2, "{:?}", ui.dropped);
        let ui = with(ArmConfig::default(), json!({ "cartesian": "move_relative" }));
        assert_eq!(ui.cartesian, "joint_only");
        let ui = with(so(), json!({ "cartesian": "teleport" }));
        assert!(ui.declared && ui.cartesian == "joint_only" && ui.dropped[0].starts_with("cartesian"));
    }

    #[test]
    fn shipped_profiles_declare_what_they_use() {
        let load = |f: &str| ArmUi::resolve(&ArmConfig::from_profile_file(format!("{}/profiles/{f}", env!("CARGO_MANIFEST_DIR"))).unwrap());
        let so100 = load("so_arm100.json");
        assert!(so100.declared && so100.dropped.is_empty(), "{:?}", so100.dropped);
        assert_eq!((so100.cartesian.as_str(), so100.presets.len(), so100.jog_sign.len()), ("move_relative", 1, 6));
        let rs = load("rebot_b601_rs.json");
        assert!(rs.declared && rs.dropped.is_empty(), "{:?}", rs.dropped);
        assert_eq!(rs.cartesian, "joint_only");
        assert!(rs.calibration.is_empty() && rs.presets.is_empty() && rs.jog_sign.is_empty());
    }

    #[test]
    fn wizard_and_hand_eye_need_the_b601_family() {
        let inspect = json!({ "inspect": [0.0, -0.45, 0.45, 0.95, 0.0, 0.0] });
        let ui = with(so(), json!({ "cartesian": "move_relative", "calibration": ["inspect", "wizard", "hand_eye"], "presets": inspect }));
        assert_eq!(ui.calibration, ["inspect"]);
        assert_eq!(ui.dropped.len(), 2, "{:?}", ui.dropped);
    }

    #[test]
    fn move_relative_inspect_needs_a_named_preset() {
        // The cockpit offers Inspect on a move_relative arm only through a preset named `inspect`.
        let ui = with(so(), json!({ "cartesian": "move_relative", "calibration": ["inspect"] }));
        assert!(ui.calibration.is_empty());
        assert_eq!(ui.dropped.len(), 1, "{:?}", ui.dropped);
        assert!(ui.dropped[0].starts_with("calibration.inspect"), "{:?}", ui.dropped);
        let ui = with(so(), json!({ "cartesian": "move_relative", "calibration": ["inspect"], "presets": { "look": [0.0, 0.0, 0.0, 0.0, 0.0, 0.0] } }));
        assert!(ui.calibration.is_empty() && ui.presets.contains_key("look"));
        let ui = with(so(), json!({ "cartesian": "move_relative", "calibration": ["inspect"], "presets": { "inspect": [0.0, 0.0, 0.0, 0.0, 0.0, 0.0] } }));
        assert!(ui.dropped.is_empty() && ui.calibration == ["inspect"], "{:?}", ui.dropped);
        // client_ik_b601 has a built-in Inspect target.
        let ui = ArmUi::resolve(&ArmConfig::rebot_dm());
        assert!(ui.presets.is_empty() && ui.calibration.contains(&"inspect".to_string()));
    }

    #[test]
    fn jog_sign_needs_one_unit_value_per_joint() {
        assert_eq!(with(so(), json!({ "jog_sign": [1, -1, 1, 1, 1, 1] })).jog_sign, [1, -1, 1, 1, 1, 1]);
        for bad in [json!([1, 1]), json!([1, 2, 1, 1, 1, 1]), json!([1.0, 1, 1, 1, 1, 1]), json!("x")] {
            let ui = with(so(), json!({ "jog_sign": bad }));
            assert!(ui.jog_sign.is_empty() && ui.dropped.len() == 1, "{:?}", ui.dropped);
        }
    }

    #[test]
    fn malformed_features_drop_only_themselves() {
        let ui = with(so(), json!({
            "cartesian": "move_relative", "calibration": ["inspect", "inspect", "zap"], "extra": 1,
            "presets": { "inspect": [0.0, 0.0, 0.0, 0.0, 0.0, 0.0], "ok": [0.0, 0.0, 0.0, 0.0, 0.0, 0.0], "short": [0.0], "far": [9.0, 0.0, 0.0, 0.0, 0.0, 0.0], "bad name": [0.0, 0.0, 0.0, 0.0, 0.0, 0.0] },
            "model": { "urdf": "../etc/x.urdf", "mesh_manifest": "m.json", "joint_names": ["a", "b", "c", "d", "e"], "tip_link": "t" }
        }));
        assert_eq!(ui.cartesian, "move_relative");
        assert_eq!(ui.calibration, ["inspect"]);
        assert_eq!(ui.presets.keys().collect::<Vec<_>>(), ["inspect", "ok"]);
        assert!(ui.model.is_none());
        assert_eq!(ui.dropped.len(), 1 + 2 + 3 + 1, "{:?}", ui.dropped);
    }

    #[test]
    fn model_binding_checks_counts_and_gripper() {
        let m = |jn: Value, jaw: Value| json!({ "urdf": "a/b.urdf", "mesh_manifest": "a/manifest.json", "joint_names": jn, "tip_link": "tip", "jaw": jaw });
        let five = json!(["a", "b", "c", "d", "e"]);
        assert!(with(so(), json!({ "model": m(five.clone(), json!({ "kind": "revolute", "joints": ["g"] })) })).model.is_some());
        assert!(with(so(), json!({ "model": m(json!(["a"]), Value::Null) })).model.is_none());
        assert!(with(so(), json!({ "model": m(five.clone(), json!({ "kind": "revolute", "joints": ["g", "h"] })) })).model.is_none());
        // No gripper on the default six-axis profile: a jaw binding is refused, the model without one is kept.
        let six = json!(["a", "b", "c", "d", "e", "f"]);
        assert!(with(ArmConfig::default(), json!({ "model": m(six.clone(), json!({ "kind": "revolute", "joints": ["g"] })) })).model.is_none());
        assert!(with(ArmConfig::default(), json!({ "model": m(six, Value::Null) })).model.is_some());
        assert_eq!(with(ArmConfig::default(), json!([1])), ArmUi { dropped: vec!["ui: not an object".into()], ..ArmUi::default() });
    }
}
