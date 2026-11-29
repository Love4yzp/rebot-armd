//! Startup control-loop owner selection and follower/profile eligibility
//! (frozen move-only leaf for F-feetech).

#[cfg(target_os = "linux")]
#[path = "startup_device.rs"]
mod startup_device;

#[cfg(target_os = "linux")]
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
    /// Automatic selection: `Executor` for qualified followers (`rebot-dm`, `mock`) and eligible
    /// profiles, `Legacy` (logged with reason) otherwise.
    #[default]
    Auto,
    /// Explicitly force the legacy supervisor-lock control loop.
    Legacy,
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
}

/// Resolved startup owner decision, including effective owner, structured reason, and optional
/// single-line fallback detail when `Auto` resolved to `Legacy`.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct ResolvedStartupOwner {
    pub requested: RequestedRtOwner,
    pub source: OwnerSource,
    pub effective: RtOwner,
    pub reason: crate::model::OwnerReason,
    pub fallback_detail: Option<String>,
}

impl RequestedRtOwner {
    fn parse_with_label(raw: &str, label: &str) -> Result<Self, String> {
        match raw.trim() {
            "auto" => Ok(Self::Auto),
            "legacy" => Ok(Self::Legacy),
            "executor" => Ok(Self::Executor),
            other => Err(format!(
                "{label} must be 'auto', 'legacy', or 'executor', got {other:?}"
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
            return Ok((Self::parse_with_label(raw, "arm.armd_owner")?, OwnerSource::Config));
        }
        Ok((Self::Auto, OwnerSource::Default))
    }

    pub const fn as_str(self) -> &'static str {
        match self {
            Self::Auto => "auto",
            Self::Legacy => "legacy",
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
                    "ARMD_RT_OWNER must be valid UTF-8 ('auto', 'legacy', or 'executor')".into(),
                ),
            },
        }
    }

    /// Parses `ARMD_RT_OWNER` into an effective owner for mock/default tests (`auto` resolves to `Executor`).
    pub fn from_var(raw: Option<&str>) -> Result<Self, String> {
        match raw.map(str::trim).filter(|s| !s.is_empty()) {
            None | Some("auto") | Some("executor") => Ok(Self::Executor),
            Some("legacy") => Ok(Self::Legacy),
            Some(other) => Err(format!(
                "ARMD_RT_OWNER must be 'auto', 'legacy', or 'executor', got {other:?}"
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

/// Whether `follower` is qualified to run under `RtOwner::Executor`.
pub fn is_executor_qualified_follower(follower: &str) -> bool {
    matches!(follower, "mock" | "rebot-dm")
}

/// Checks whether `config` is eligible for `RtOwner::Executor`.
/// Returns `Err((reason, human_detail))` when the profile requires the legacy owner
/// (MIT-configured profiles or DOF exceeding the RT mailbox limit).
pub fn check_executor_profile_eligibility(
    config: &crate::model::ArmConfig,
) -> Result<(), (crate::model::OwnerReason, String)> {
    if crate::mit::mit_joint_mask(config) != 0 {
        return Err((
            crate::model::OwnerReason::AutoFallbackMitProfile,
            "MIT-configured profile (joint_tracking strategy 'mit') is not supported on the RT executor".into(),
        ));
    }
    if config.dof > crate::rt_core::mailbox::MAX_DOF {
        return Err((
            crate::model::OwnerReason::AutoFallbackDofLimit,
            format!(
                "profile DOF {} exceeds RT executor mailbox limit {}",
                config.dof,
                crate::rt_core::mailbox::MAX_DOF
            ),
        ));
    }
    Ok(())
}

/// Startup owner admission gate for explicit `RtOwner::Executor` requests against a follower model:
/// only qualified followers (`"rebot-dm"` and driverless `"mock"`) are permitted.
pub fn validate_startup_owner(owner: RtOwner, follower: &str) -> Result<(), String> {
    match owner {
        RtOwner::Legacy => Ok(()),
        RtOwner::Executor if is_executor_qualified_follower(follower) => Ok(()),
        RtOwner::Executor => Err(format!(
            "RT executor owner (--owner executor / ARMD_RT_OWNER=executor / arm.armd_owner=executor) is only qualified for '--follower rebot-dm' and '--follower mock' (got '--follower {follower}'); use '--owner legacy' or '--owner auto' until '{follower}' is qualified"
        )),
    }
}

/// Resolves the effective startup control-loop owner and reason with full precedence:
/// CLI `--owner` > env `ARMD_RT_OWNER` > config `arm.armd_owner` > `Auto`.
///
/// - `Auto` selects `Executor` for qualified followers (`rebot-dm`, `mock`) with an eligible profile,
///   and falls back to `Legacy` with a descriptive reason for unqualified followers (`so-arm101`,
///   `so-arm100`, `rebot-rs`, `fashionstar`, `star-arm102`, `sim`, etc.), MIT-configured profiles,
///   or profiles exceeding `MAX_DOF`.
/// - An explicit `Executor` request on any ineligible follower or profile is refused with an error.
pub fn resolve_startup_owner(
    cli_owner: Option<&str>,
    env_owner: Option<&str>,
    config_owner: Option<&str>,
    follower: &str,
    config: &crate::model::ArmConfig,
) -> Result<ResolvedStartupOwner, String> {
    let (requested, source) = RequestedRtOwner::resolve(cli_owner, env_owner, config_owner)?;
    match requested {
        RequestedRtOwner::Legacy => Ok(ResolvedStartupOwner {
            requested,
            source,
            effective: RtOwner::Legacy,
            reason: source.explicit_reason(),
            fallback_detail: None,
        }),
        RequestedRtOwner::Executor => {
            validate_startup_owner(RtOwner::Executor, follower)?;
            if let Err((_, detail)) = check_executor_profile_eligibility(config) {
                return Err(format!(
                    "RT executor owner ({}=executor) refused: {detail}; use '--owner legacy' or '--owner auto'",
                    source.as_str()
                ));
            }
            Ok(ResolvedStartupOwner {
                requested,
                source,
                effective: RtOwner::Executor,
                reason: source.explicit_reason(),
                fallback_detail: None,
            })
        }
        RequestedRtOwner::Auto => {
            if !is_executor_qualified_follower(follower) {
                return Ok(ResolvedStartupOwner {
                    requested,
                    source,
                    effective: RtOwner::Legacy,
                    reason: crate::model::OwnerReason::AutoFallbackUnqualifiedFollower,
                    fallback_detail: Some(format!(
                        "follower '{follower}' is not qualified for the RT executor (qualified: rebot-dm, mock)"
                    )),
                });
            }
            if let Err((reason, detail)) = check_executor_profile_eligibility(config) {
                return Ok(ResolvedStartupOwner {
                    requested,
                    source,
                    effective: RtOwner::Legacy,
                    reason,
                    fallback_detail: Some(detail),
                });
            }
            Ok(ResolvedStartupOwner {
                requested,
                source,
                effective: RtOwner::Executor,
                reason: crate::model::OwnerReason::AutoQualified,
                fallback_detail: None,
            })
        }
    }
}
