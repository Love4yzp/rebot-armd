use super::{ArmConfig, GravityModel, KinematicsModel, VendorBinding};

impl ArmConfig {
    /// Resolve the hardware vendor binding from the profile when no CLI `--follower` binding
    /// is supplied (e.g. `--follower mock` / `--follower sim` or standalone profile inspection).
    ///
    /// Precedence:
    /// 1. Explicit top-level `vendor` field.
    /// 2. Explicit per-joint `control_mode[*].vendor`.
    /// 3. Vendor-specific profile sections (`feetech`, `damiao_ranges`/`damiao_gripper`,
    ///    `RebotDevArm` kinematics/gravity, `robstride`, `fashionstar`).
    /// 4. Deprecated fallback from `profile_id` text for user profiles without `vendor`
    ///    (logs a deprecation warning).
    pub fn infer_vendor_binding(&self) -> Option<VendorBinding> {
        if let Some(v) = self.vendor {
            return Some(v);
        }
        if let Some(entries) = &self.control_mode {
            if let Some(v) = entries.iter().flatten().find_map(|e| e.vendor) {
                return Some(v);
            }
        }
        if self.has_feetech_config() {
            return Some(VendorBinding::Feetech);
        }
        if self.damiao_ranges.is_some()
            || self.damiao_gripper.is_some()
            || self.kinematics == Some(KinematicsModel::RebotDevArm)
            || self.gravity_model == Some(GravityModel::RebotDevArm)
        {
            return Some(VendorBinding::Damiao);
        }
        if self.has_robstride_config() {
            return Some(VendorBinding::RobStride);
        }
        if self.has_fashionstar_config() {
            return Some(VendorBinding::FashionStar);
        }
        let inferred = match self.profile_id.as_deref() {
            Some(id) if id.starts_with("so_arm") => Some(VendorBinding::Feetech),
            Some("rebot_b601dm") => Some(VendorBinding::Damiao),
            Some("rebot_b601_rs") => Some(VendorBinding::RobStride),
            Some("star_arm102") => Some(VendorBinding::FashionStar),
            _ => None,
        };
        #[cfg(not(target_arch = "wasm32"))]
        if let Some(v) = inferred {
            tracing::warn!(
                profile_id = self.profile_id.as_deref().unwrap_or(""),
                vendor = v.as_str(),
                "inferring vendor from profile_id is deprecated; set explicit \"vendor\": \"{}\" in the profile",
                v.as_str()
            );
        }
        inferred
    }

    pub(super) fn validate_vendor_profile_sections(
        &self,
        vendor: VendorBinding,
    ) -> Result<(), String> {
        if vendor != VendorBinding::Damiao
            && (self.damiao_ranges.is_some() || self.damiao_gripper.is_some())
        {
            return Err(format!(
                "vendor '{vendor}' conflicts with damiao_ranges / damiao_gripper in profile"
            ));
        }
        if vendor != VendorBinding::Feetech && self.has_feetech_config() {
            return Err(format!(
                "vendor '{vendor}' conflicts with feetech section in profile"
            ));
        }
        if vendor != VendorBinding::RobStride && self.has_robstride_config() {
            return Err(format!(
                "vendor '{vendor}' conflicts with robstride section in profile"
            ));
        }
        if vendor != VendorBinding::FashionStar && self.has_fashionstar_config() {
            return Err(format!(
                "vendor '{vendor}' conflicts with fashionstar section in profile"
            ));
        }
        Ok(())
    }

    pub(super) fn validate_explicit_vendor(&self) -> Result<(), String> {
        let Some(vendor) = self.vendor else {
            return Ok(());
        };
        self.validate_vendor_profile_sections(vendor)?;
        if let Some(entries) = &self.control_mode {
            for (i, entry) in entries
                .iter()
                .enumerate()
                .filter_map(|(i, e)| e.as_ref().map(|e| (i, e)))
            {
                if let Some(ev) = entry.vendor {
                    if ev != vendor {
                        return Err(format!(
                            "control_mode[{i}] vendor '{ev}' conflicts with profile vendor '{vendor}'"
                        ));
                    }
                }
            }
        }
        Ok(())
    }
}

#[cfg(all(test, not(target_arch = "wasm32")))]
mod tests {
    use super::*;
    use std::io;
    use std::sync::{Arc, Mutex};

    #[derive(Clone, Default)]
    struct CaptureWriter(Arc<Mutex<Vec<u8>>>);

    impl io::Write for CaptureWriter {
        fn write(&mut self, buf: &[u8]) -> io::Result<usize> {
            self.0.lock().unwrap().extend_from_slice(buf);
            Ok(buf.len())
        }
        fn flush(&mut self) -> io::Result<()> {
            Ok(())
        }
    }

    fn capture_logs<F: FnOnce() -> R, R>(f: F) -> (R, String) {
        let buf = Arc::new(Mutex::new(Vec::<u8>::new()));
        let make = {
            let buf = Arc::clone(&buf);
            move || CaptureWriter(Arc::clone(&buf))
        };
        let sub = tracing_subscriber::fmt()
            .with_ansi(false)
            .with_max_level(tracing::Level::WARN)
            .with_writer(make)
            .finish();
        let res = tracing::subscriber::with_default(sub, f);
        let text = String::from_utf8(buf.lock().unwrap().clone()).unwrap();
        (res, text)
    }

    #[test]
    fn bundled_profiles_declare_explicit_vendor_without_deprecation_warning() {
        let root = std::path::Path::new(env!("CARGO_MANIFEST_DIR"));
        let cases = [
            ("kits/recamera-b601dm/profile/rebot-b601dm.json", VendorBinding::Damiao),
            ("profiles/so_arm101.json", VendorBinding::Feetech),
            ("profiles/so_arm100.json", VendorBinding::Feetech),
            ("profiles/rebot_b601_rs.json", VendorBinding::RobStride),
        ];
        for (rel, expected) in cases {
            let cfg = ArmConfig::from_profile_file(root.join(rel)).unwrap();
            assert_eq!(cfg.vendor, Some(expected), "{rel} missing explicit vendor");
            let (inferred, logs) = capture_logs(|| cfg.infer_vendor_binding());
            assert_eq!(inferred, Some(expected), "{rel}");
            assert!(
                !logs.contains("deprecated"),
                "{rel} should not emit deprecation warning, got: {logs}"
            );
        }
    }

    #[test]
    fn explicit_vendor_overrides_profile_id_and_works_without_profile_id() {
        let mut cfg = ArmConfig::default();
        cfg.profile_id = None;
        cfg.vendor = Some(VendorBinding::RobStride);
        let (inferred, logs) = capture_logs(|| cfg.infer_vendor_binding());
        assert_eq!(inferred, Some(VendorBinding::RobStride));
        assert!(logs.is_empty(), "unexpected warning: {logs}");

        cfg.profile_id = Some("so_arm_renamed".into());
        cfg.vendor = Some(VendorBinding::FashionStar);
        let (inferred, logs) = capture_logs(|| cfg.infer_vendor_binding());
        assert_eq!(inferred, Some(VendorBinding::FashionStar));
        assert!(logs.is_empty(), "unexpected warning: {logs}");
    }

    #[test]
    fn user_profile_without_vendor_falls_back_to_profile_id_with_deprecation_warning() {
        for (id, expected) in [
            ("so_arm_custom", VendorBinding::Feetech),
            ("rebot_b601dm", VendorBinding::Damiao),
            ("rebot_b601_rs", VendorBinding::RobStride),
        ] {
            let mut cfg = ArmConfig::default();
            cfg.vendor = None;
            cfg.profile_id = Some(id.into());
            let (inferred, logs) = capture_logs(|| cfg.infer_vendor_binding());
            assert_eq!(inferred, Some(expected), "profile_id={id}");
            assert!(
                logs.contains("deprecated") && logs.contains(expected.as_str()),
                "expected deprecation warning for profile_id={id}, got: {logs}"
            );
        }
    }

    #[test]
    fn conflicting_explicit_vendor_is_rejected_by_validate() {
        let mut cfg = ArmConfig::rebot_dm();
        cfg.vendor = Some(VendorBinding::Feetech);
        let err = cfg.validate().unwrap_err();
        assert!(err.contains("conflicts with damiao_ranges"), "{err}");
    }
}
