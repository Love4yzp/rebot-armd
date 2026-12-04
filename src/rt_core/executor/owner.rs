//! Startup control-loop owner selection and follower/profile eligibility
//! (frozen move-only leaf for F-feetech).

#[cfg(unix)]
#[path = "startup_device.rs"]
mod startup_device;

#[cfg(unix)]
pub use startup_device::StartupDeviceLock;

/// Effective startup owner selection for `ArmCore` and the actuator bus.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub enum RtOwner {
    /// Legacy supervisor-lock owner.
    #[default]
    Legacy,
    /// Synchronous RT executor OS thread owning `SupervisorInner` and the bus driver.
    Executor,
}

/// Requested startup owner before follower and profile eligibility resolution.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub enum RequestedRtOwner {
    /// Select the executor for admitted followers with eligible profiles.
    #[default]
    Auto,
    /// Explicitly require the synchronous RT executor (refused if follower or profile is ineligible).
    Executor,
}

/// Configuration source that supplied the requested startup owner.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum OwnerSource {
    Cli,
    Env,
    Config,
    Default,
}

impl OwnerSource {
    pub const fn as_str(self) -> &'static str {
        match self {
            Self::Cli => "--owner",
            Self::Env => "ARMD_RT_OWNER",
            Self::Config => "arm.armd_owner",
            Self::Default => "default",
        }
    }

    pub const fn explicit_reason(self) -> crate::model::OwnerReason {
        match self {
            Self::Cli => crate::model::OwnerReason::ExplicitCli,
            Self::Env => crate::model::OwnerReason::ExplicitEnv,
            Self::Config => crate::model::OwnerReason::ExplicitConfig,
            Self::Default => crate::model::OwnerReason::Default,
        }
    }
}

/// Provenance of the startup selection, captured before the control worker starts.
pub struct StartupOwnerSource {
    pub source: OwnerSource,
    pub file: Option<std::path::PathBuf>,
    pub key: Option<&'static str>,
    pub alias_reason: Option<&'static str>,
}

impl StartupOwnerSource {
    pub fn read_environment_config() -> Result<Option<(String, Self)>, String> {
        let path = std::env::var_os("ARMD_APP_CONFIG").unwrap_or_else(|| {
            "/userdata/local/apps/rebot-teleop.config.json".into()
        });
        let display = path.to_string_lossy();
        let trimmed = display.trim();
        if trimmed.is_empty() || trimmed.eq_ignore_ascii_case("off") || trimmed.eq_ignore_ascii_case("none") {
            return Ok(None);
        }
        Self::read_saved(std::path::Path::new(&path), true)
    }

    #[doc(hidden)]
    pub fn read_saved(path: &std::path::Path, tolerate_malformed: bool) -> Result<Option<(String, Self)>, String> {
        let raw = match std::fs::read_to_string(path) {
            Ok(raw) => raw,
            Err(error) if error.kind() == std::io::ErrorKind::NotFound => return Ok(None),
            Err(error) => return Err(format!("Failed to read app config {} for arm.armd_owner: {error}", path.display())),
        };
        let malformed = |detail: &str| {
            let error = format!("Malformed app config {} while checking arm.armd_owner: {detail}", path.display());
            if tolerate_malformed {
                tracing::warn!("{error}; using default owner selection");
                Ok(None)
            } else {
                Err(error)
            }
        };
        let parsed: serde_json::Value = match serde_json::from_str(&raw) {
            Ok(value) => value,
            Err(error) => return malformed(&error.to_string()),
        };
        let Some(root) = parsed.as_object() else {
            return malformed("expected a JSON object");
        };
        let nested = match root.get("arm") {
            None | Some(serde_json::Value::Null) => None,
            Some(arm) => {
                let Some(arm) = arm.as_object() else {
                    return malformed("expected 'arm' to be a JSON object");
                };
                arm.get("armd_owner").filter(|value| !value.is_null())
            }
        };
        let (value, key) = match nested {
            Some(value) => (value, "arm.armd_owner"),
            None => match root.get("armd_owner").filter(|value| !value.is_null()) {
                Some(value) => (value, "armd_owner"),
                None => return Ok(None),
            },
        };
        let Some(owner) = value.as_str() else {
            return Err(format!("{key} in {} must be 'auto', 'legacy', or 'executor' (got non-string JSON value)", path.display()));
        };
        let owner = owner.trim();
        Ok((!owner.is_empty()).then(|| (owner.to_owned(), Self {
            source: OwnerSource::Config,
            file: Some(path.to_owned()),
            key: Some(key),
            alias_reason: None,
        })))
    }
}

/// Resolved startup owner and provenance.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct ResolvedStartupOwner {
    pub requested: RequestedRtOwner,
    pub source: OwnerSource,
    pub effective: RtOwner,
    pub feetech_qualification: bool,
    pub reason: crate::model::OwnerReason,
    pub alias_reason: Option<&'static str>,
}

const LEGACY_OWNER_REFUSAL: &str = "`--owner legacy` is not available: armd 1.6.3 runs every arm on the real-time executor. Remove `--owner legacy` / unset `ARMD_RT_OWNER`. Nothing was opened or sent to the arm.";

impl RequestedRtOwner {
    fn parse_with_label(raw: &str, label: &str) -> Result<Self, String> {
        match raw.trim() {
            "auto" => Ok(Self::Auto),
            "legacy" => Err(LEGACY_OWNER_REFUSAL.into()),
            "executor" => Ok(Self::Executor),
            other => Err(format!(
                "{label} must be 'auto' or 'executor', got {other:?}"
            )),
        }
    }

    /// Resolves the requested startup owner with precedence:
    /// CLI `--owner` > `ARMD_RT_OWNER` > config `arm.armd_owner` > `Auto`.
    pub fn resolve(
        cli_owner: Option<&str>,
        env_owner: Option<&str>,
        config_owner: Option<&str>,
    ) -> Result<(Self, OwnerSource), String> {
        if let Some(raw) = cli_owner {
            return Ok((Self::parse_with_label(raw, "--owner")?, OwnerSource::Cli));
        }
        if let Some(raw) = env_owner.map(str::trim).filter(|s| !s.is_empty()) {
            return Ok((Self::parse_with_label(raw, "ARMD_RT_OWNER")?, OwnerSource::Env));
        }
        if let Some(raw) = config_owner.map(str::trim).filter(|s| !s.is_empty()) {
            if raw == "legacy" {
                return Ok((Self::Executor, OwnerSource::Config));
            }
            return Ok((Self::parse_with_label(raw, "arm.armd_owner")?, OwnerSource::Config));
        }
        Ok((Self::Auto, OwnerSource::Default))
    }

    pub const fn as_str(self) -> &'static str {
        match self {
            Self::Auto => "auto",
            Self::Executor => "executor",
        }
    }
}

impl RtOwner {
    pub fn from_env() -> Result<Self, String> {
        match std::env::var_os("ARMD_RT_OWNER") {
            None => Self::from_var(None),
            Some(os) => match os.to_str() {
                Some(s) => Self::from_var(Some(s)),
                None => Err(
                    "ARMD_RT_OWNER must be valid UTF-8 ('auto' or 'executor')".into(),
                ),
            },
        }
    }

    /// Parses `ARMD_RT_OWNER` into an effective owner for mock/default tests (`auto` resolves to `Executor`).
    pub fn from_var(raw: Option<&str>) -> Result<Self, String> {
        match raw.map(str::trim).filter(|s| !s.is_empty()) {
            None | Some("auto") | Some("executor") => Ok(Self::Executor),
            Some("legacy") => Err(LEGACY_OWNER_REFUSAL.into()),
            Some(other) => Err(format!(
                "ARMD_RT_OWNER must be 'auto' or 'executor', got {other:?}"
            )),
        }
    }

    pub const fn as_str(self) -> &'static str {
        match self {
            Self::Legacy => "legacy",
            Self::Executor => "executor",
        }
    }

    pub const fn to_effective(self) -> crate::model::EffectiveOwner {
        match self {
            Self::Legacy => crate::model::EffectiveOwner::Legacy,
            Self::Executor => crate::model::EffectiveOwner::Executor,
        }
    }
}

/// Whether this build admits the follower to the executor.
pub fn is_executor_qualified_follower(follower: &str) -> bool {
    follower_admission(follower).is_ok()
}

/// Refuses profiles that exceed the executor mailbox capacity.
pub fn check_executor_profile_eligibility(config: &crate::model::ArmConfig) -> Result<(), String> {
    if config.dof > crate::rt_core::mailbox::MAX_DOF {
        return Err(format!(
            "Profile DOF {} exceeds the executor limit of {}. Select a supported profile. Nothing was opened or sent to the arm.",
            config.dof, crate::rt_core::mailbox::MAX_DOF,
        ));
    }
    Ok(())
}

/// Explicit owner admission for in-process fixtures that also exercise the legacy loop.
pub fn validate_startup_owner(owner: RtOwner, follower: &str) -> Result<(), String> {
    match owner {
        RtOwner::Legacy => Ok(()),
        RtOwner::Executor => follower_admission(follower).map_err(FollowerRefusal::into_message),
    }
}

/// Resolves an executor startup or refuses the selected follower or profile.
/// CLI `--owner` > env `ARMD_RT_OWNER` > saved config > `Auto`.
pub fn resolve_startup_owner(
    cli_owner: Option<&str>,
    env_owner: Option<&str>,
    config_owner: Option<&str>,
    follower: &str,
    config: &crate::model::ArmConfig,
) -> Result<ResolvedStartupOwner, String> {
    resolve_startup_owner_with_feetech_qualification(
        cli_owner, env_owner, config_owner, follower, config, false,
    )
}

/// Resolves startup with the optional SO-ARM100 qualification opt-in.
pub fn resolve_startup_owner_with_feetech_qualification(
    cli_owner: Option<&str>,
    env_owner: Option<&str>,
    config_owner: Option<&str>,
    follower: &str,
    config: &crate::model::ArmConfig,
    feetech_qualification: bool,
) -> Result<ResolvedStartupOwner, String> {
    let (requested, source) = RequestedRtOwner::resolve(cli_owner, env_owner, config_owner)?;
    follower_admission_with_feetech_qualification(follower, feetech_qualification)
        .map_err(FollowerRefusal::into_message)?;
    check_executor_profile_eligibility(config)?;
    let feetech_qualification = feetech_checks_active(follower, feetech_qualification);
    if feetech_qualification && config.feetech.is_none() {
        return Err(format!("{follower} requires feetech configuration in profile"));
    }
    config.validate_rsfs_transport_profile(follower)?;
    Ok(ResolvedStartupOwner {
        requested,
        source,
        effective: RtOwner::Executor,
        feetech_qualification,
        reason: match requested {
            RequestedRtOwner::Auto => crate::model::OwnerReason::AutoQualified,
            RequestedRtOwner::Executor => source.explicit_reason(),
        },
        alias_reason: (source == OwnerSource::Config && config_owner.map(str::trim) == Some("legacy"))
            .then_some("saved_legacy"),
    })
}

/// Adapter availability for the cutover preflight.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum AdapterStatus {
    Ready,
    Pending,
}

/// Adapter availability by CLI follower name.
pub const ADAPTER_STATUS: &[(&str, AdapterStatus)] = &[
    ("rebot-dm", AdapterStatus::Ready),
    ("sim", AdapterStatus::Ready),
    ("mock", AdapterStatus::Ready),
    ("so-arm100", AdapterStatus::Pending),
    ("so-arm101", if cfg!(target_os = "linux") { AdapterStatus::Ready } else { AdapterStatus::Pending }),
    ("rebot-rs", AdapterStatus::Ready),
    ("fashionstar", if cfg!(target_os = "linux") { AdapterStatus::Ready } else { AdapterStatus::Pending }),
    ("star-arm102", if cfg!(target_os = "linux") { AdapterStatus::Ready } else { AdapterStatus::Pending }),
];

#[derive(Debug)]
pub enum FollowerRefusal {
    Pending(String),
    Unknown(String),
}

impl FollowerRefusal {
    fn into_message(self) -> String {
        match self {
            Self::Pending(message) | Self::Unknown(message) => message,
        }
    }
}

/// Refuse pending and unknown followers before acquiring any startup transport.
pub fn follower_admission(follower: &str) -> Result<(), FollowerRefusal> {
    follower_admission_with_feetech_qualification(follower, false)
}

fn feetech_checks_active(follower: &str, opt_in: bool) -> bool {
    follower == "so-arm101" || (follower == "so-arm100" && opt_in)
}

/// SO-ARM101 uses Feetech checks by default; SO-ARM100 requires the opt-in.
pub fn follower_admission_with_feetech_qualification(
    follower: &str,
    feetech_qualification: bool,
) -> Result<(), FollowerRefusal> {
    use AdapterStatus::{Pending, Ready};
    match ADAPTER_STATUS.iter().find(|(name, _)| *name == follower) {
        Some((_, Ready)) => Ok(()),
        Some(("so-arm100" | "so-arm101", Pending)) if feetech_checks_active(follower, feetech_qualification) && cfg!(target_os = "linux") => Ok(()),
        Some(("so-arm100" | "so-arm101", Pending)) if feetech_checks_active(follower, feetech_qualification) => Err(FollowerRefusal::Pending(
            format!("Follower `{follower}` requires Linux bounded serial I/O for hardware qualification. Nothing was opened or sent to the arm."),
        )),
        Some(("so-arm100", Pending)) => Err(FollowerRefusal::Pending(
            format!("Follower `{follower}` cannot start: SO-ARM100/101 support is pending hardware qualification. Nothing was opened or sent to the arm. Fix: keep rebot-armd 1.6.2 on this device, or explicitly opt in with --feetech-qualification for a hardware qualification run on Linux."),
        )),
        Some(("fashionstar" | "star-arm102", Pending)) => Err(FollowerRefusal::Pending(format!(
            "Follower `{follower}` requires Linux bounded half-duplex serial I/O. Nothing was opened or sent to the arm."
        ))),
        Some((_, Pending)) => Err(FollowerRefusal::Pending(format!(
            "Follower `{follower}` cannot start: this armd build has no real-time adapter for its driver, and the legacy control loop is not available in 1.6.3. Nothing was opened or sent to the arm. Fix: install an armd build that supports `{follower}`, or keep rebot-armd 1.6.2 on this device."
        ))),
        None => Err(FollowerRefusal::Unknown(format!("Unknown follower model: {follower}"))),
    }
}

/// Reasons a constructed driver cannot be admitted to the executor.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum AdmissionRefusal {
    MissingAdapter,
    Unqualified(&'static str),
    InvalidBounds,
    InsufficientTxGrant { granted: u16, required: u32 },
}

/// Validate the ordinary allowance the adapter will actually receive.
pub fn check_adapter_tx_grant(
    adapter: &dyn crate::driver::rt_contract::RtDriverExt,
    owner_grant: u16,
) -> Result<(), AdmissionRefusal> {
    let granted = owner_grant.min(adapter.rt_io_bounds().max_tx_per_release);
    let required = adapter.min_tx_per_release();
    if u32::from(granted) < required {
        return Err(AdmissionRefusal::InsufficientTxGrant { granted, required });
    }
    Ok(())
}

/// Validate the constructed driver's adapter and transport qualification.
pub fn executor_admission(drv: &dyn crate::driver::ArmDriver) -> Result<(), AdmissionRefusal> {
    let adapter = drv.rt_ext().ok_or(AdmissionRefusal::MissingAdapter)?;
    drv.qualify_rt_executor().map_err(AdmissionRefusal::Unqualified)?;

    let bounds = adapter.rt_io_bounds();
    let memory_fixture = cfg!(any(test, feature = "testing")) && bounds.max_rx_per_release == 0;
    if bounds.worst_unit_time.is_zero()
        || bounds.stall_limit.is_zero()
        || (bounds.max_tx_per_release == 0 && !memory_fixture)
    {
        return Err(AdmissionRefusal::InvalidBounds);
    }
    check_adapter_tx_grant(adapter, bounds.max_tx_per_release)
}
