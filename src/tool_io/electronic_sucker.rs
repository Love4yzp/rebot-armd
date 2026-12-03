//! Electronic-Sucker v3.1.x WebSocket adapter (`ws://<ip>/ws?role=control`).
//!
//! Encapsulates all Electronic-Sucker protocol v1.1 rules:
//! - Exclusive `role=control` handshake (`{"ev":"welcome","role":"control"}` + initial `state`);
//! - Flat integer-only JSON framing (<= 255 bytes, no floats);
//! - Safe handling of firmware responses that omit `"id"` (`invalid_json`, `status`);
//! - Non-preemptive handling of `{"ev":"control_preempted"}` (never ping-pongs `&force=1`);
//! - Controlled single-shot `&force=1` recovery after unintentional network drop while holding;
//! - Watchdog keepalive (`ping` every 2 s ONLY when `Ready`, keepalive enabled, and pump active);
//! - Out-of-band raw `TcpStream` HTTP/1.1 `POST /api/v1/stop` fallback (no `reqwest` dependency);
//! - Explicit error guidance when `.local` mDNS resolution fails on `musl` builds.

use std::collections::VecDeque;
use std::sync::atomic::{AtomicBool, Ordering};
use std::sync::Arc;
use std::time::Duration;

use futures_util::{SinkExt, StreamExt};
use tokio::io::{AsyncReadExt, AsyncWriteExt};
use tokio::net::TcpStream;
use tokio::sync::{mpsc, oneshot, watch};
use tokio_tungstenite::connect_async;
use tokio_tungstenite::tungstenite::Message as TungMessage;
use tracing::{debug, info, warn};

use super::{
    BoxFuture, EndEffectorError, EndEffectorIo, EndEffectorIoState, EndEffectorLinkState,
    EndEffectorZone,
};

/// Maximum single-frame JSON payload length accepted by Electronic-Sucker firmware.
pub const MAX_WIRE_FRAME_BYTES: usize = 255;
/// Default watchdog keepalive interval when holding continuously (`ms: 0`).
pub const DEFAULT_KEEPALIVE_INTERVAL: Duration = Duration::from_secs(2);
/// Default command acknowledgement timeout.
pub const DEFAULT_CMD_TIMEOUT: Duration = Duration::from_secs(3);
/// Default connect / handshake timeout.
pub const DEFAULT_CONNECT_TIMEOUT: Duration = Duration::from_secs(3);
/// Default reconnect backoff bounds.
pub const DEFAULT_RECONNECT_INITIAL: Duration = Duration::from_millis(500);
pub const DEFAULT_RECONNECT_MAX: Duration = Duration::from_secs(5);
/// Default non-intrusive retry interval when connect hits `control_busy` (zombie slot / other client).
pub const DEFAULT_BUSY_RETRY_INTERVAL: Duration = Duration::from_secs(3);
/// Validity window for a single-shot `&force=1` recovery token after an unintentional drop while
/// holding (exceeds firmware's ~14 s TCP keepalive zombie-slot reclamation window).
pub const DEFAULT_RECLAIM_FORCE_TTL: Duration = Duration::from_secs(15);
/// Default out-of-band HTTP `/api/v1/stop` timeout.
pub const DEFAULT_OOB_HTTP_TIMEOUT: Duration = Duration::from_secs(2);
/// Electronic-Sucker hardware zone count.
const MAX_SUCKER_ZONE: u8 = 2;

/// Parsed connection configuration for [`ElectronicSuckerWsAdapter`].
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct ElectronicSuckerConfig {
    pub host: String,
    pub port: u16,
    pub ws_path: String,
    pub default_zone: EndEffectorZone,
    pub default_drop_ms: u32,
    pub keepalive_interval: Duration,
    pub cmd_timeout: Duration,
    pub connect_timeout: Duration,
    pub reconnect_initial: Duration,
    pub reconnect_max: Duration,
    pub busy_retry_interval: Duration,
    pub reclaim_force_ttl: Duration,
    pub oob_http_timeout: Duration,
}

impl ElectronicSuckerConfig {
    /// Parse a user-provided Electronic-Sucker endpoint such as:
    /// - `10.8.0.137`
    /// - `10.8.0.137:80`
    /// - `ws://10.8.0.137/ws`
    /// - `ws://10.8.0.137:80/ws?role=control`
    /// - `ws://127.0.0.1:18080/ws`
    ///
    /// Bare `<host>[:port]` values default to `ws://<host>[:port]/ws`.
    /// Normalizes the path and strips query parameters so the adapter always controls
    /// `?role=control` and `&force=1` explicitly.
    pub fn from_url(raw: &str) -> Result<Self, String> {
        let trimmed = raw.trim();
        if trimmed.is_empty() {
            return Err(format!("invalid Electronic-Sucker URL '{raw}': missing host"));
        }
        let rest = if let Some(idx) = trimmed.find("://") {
            let scheme = &trimmed[..idx];
            if !scheme.eq_ignore_ascii_case("ws") {
                return Err(format!(
                    "invalid Electronic-Sucker URL '{raw}': unsupported scheme '{scheme}://' (expected an IP like 10.8.0.137 or ws://<host>[:port]/ws)"
                ));
            }
            &trimmed[idx + 3..]
        } else {
            trimmed
        };
        if rest.is_empty() {
            return Err(format!("invalid Electronic-Sucker URL '{raw}': missing host"));
        }

        // Split authority from path/query
        let (authority, path_and_query) = match rest.find(['/', '?']) {
            Some(idx) => (&rest[..idx], &rest[idx..]),
            None => (rest, "/ws"),
        };

        let (host, port) = parse_authority(authority, raw)?;

        if path_and_query
            .chars()
            .any(|c| c.is_whitespace() || c.is_control())
        {
            return Err(format!(
                "invalid Electronic-Sucker URL '{raw}': whitespace or control characters are not allowed in path"
            ));
        }

        let path_only = match path_and_query.find('?') {
            Some(idx) => &path_and_query[..idx],
            None => path_and_query,
        };
        let ws_path = if path_only.is_empty() || path_only == "/" {
            "/ws".to_string()
        } else {
            path_only.to_string()
        };

        Ok(Self {
            host,
            port,
            ws_path,
            default_zone: EndEffectorZone::All,
            default_drop_ms: 800,
            keepalive_interval: DEFAULT_KEEPALIVE_INTERVAL,
            cmd_timeout: DEFAULT_CMD_TIMEOUT,
            connect_timeout: DEFAULT_CONNECT_TIMEOUT,
            reconnect_initial: DEFAULT_RECONNECT_INITIAL,
            reconnect_max: DEFAULT_RECONNECT_MAX,
            busy_retry_interval: DEFAULT_BUSY_RETRY_INTERVAL,
            reclaim_force_ttl: DEFAULT_RECLAIM_FORCE_TTL,
            oob_http_timeout: DEFAULT_OOB_HTTP_TIMEOUT,
        })
    }

    /// Build the WebSocket URI with explicit `role=control` and optional `force=1`.
    pub fn control_ws_url(&self, force: bool) -> String {
        let host_fmt = if self.host.contains(':') {
            format!("[{}]", self.host)
        } else {
            self.host.clone()
        };
        let force_q = if force { "&force=1" } else { "" };
        if self.port == 80 {
            format!("ws://{host_fmt}{}?role=control{force_q}", self.ws_path)
        } else {
            format!(
                "ws://{host_fmt}:{}{}?role=control{force_q}",
                self.port, self.ws_path
            )
        }
    }

    /// Host:port address for out-of-band HTTP `POST /api/v1/stop`.
    pub fn http_addr(&self) -> String {
        if self.host.contains(':') {
            format!("[{}]:{}", self.host, self.port)
        } else {
            format!("{}:{}", self.host, self.port)
        }
    }

    /// HTTP `Host` header value.
    pub fn http_host_header(&self) -> String {
        let host_fmt = if self.host.contains(':') {
            format!("[{}]", self.host)
        } else {
            self.host.clone()
        };
        if self.port == 80 {
            host_fmt
        } else {
            format!("{host_fmt}:{}", self.port)
        }
    }

    /// True if the configured host looks like an mDNS `.local` hostname.
    pub fn is_mdns_host(&self) -> bool {
        self.host.to_ascii_lowercase().ends_with(".local")
    }
}

fn parse_authority(authority: &str, raw: &str) -> Result<(String, u16), String> {
    if authority.is_empty() {
        return Err(format!("invalid Electronic-Sucker URL '{raw}': empty host"));
    }
    if authority.chars().any(char::is_whitespace) {
        return Err(format!(
            "invalid Electronic-Sucker URL '{raw}': whitespace is not allowed in host"
        ));
    }
    if authority.chars().any(char::is_control) {
        return Err(format!(
            "invalid Electronic-Sucker URL '{raw}': control characters are not allowed in host"
        ));
    }
    if authority.contains('@') {
        return Err(format!(
            "invalid Electronic-Sucker URL '{raw}': userinfo is not supported"
        ));
    }
    if let Some(after_open) = authority.strip_prefix('[') {
        let close = after_open
            .find(']')
            .ok_or_else(|| format!("invalid Electronic-Sucker URL '{raw}': unclosed IPv6 host"))?;
        let host = after_open[..close].to_string();
        if host.is_empty() {
            return Err(format!("invalid Electronic-Sucker URL '{raw}': empty host"));
        }
        let tail = &after_open[close + 1..];
        let port = if tail.is_empty() {
            80
        } else if let Some(p) = tail.strip_prefix(':') {
            let parsed = p
                .parse::<u16>()
                .map_err(|_| format!("invalid Electronic-Sucker URL '{raw}': bad port '{p}'"))?;
            if parsed == 0 {
                return Err(format!("invalid Electronic-Sucker URL '{raw}': bad port '{p}'"));
            }
            parsed
        } else {
            return Err(format!("invalid Electronic-Sucker URL '{raw}': bad authority"));
        };
        return Ok((host, port));
    }

    if authority.contains('[') || authority.contains(']') {
        return Err(format!("invalid Electronic-Sucker URL '{raw}': malformed brackets in host"));
    }

    match authority.rsplit_once(':') {
        Some((h, p)) if !h.is_empty() => {
            if h.contains(':') {
                return Err(format!(
                    "invalid Electronic-Sucker URL '{raw}': bracket IPv6 hosts as [<addr>] and avoid multiple ':'"
                ));
            }
            let port = p
                .parse::<u16>()
                .map_err(|_| format!("invalid Electronic-Sucker URL '{raw}': bad port '{p}'"))?;
            if port == 0 {
                return Err(format!("invalid Electronic-Sucker URL '{raw}': bad port '{p}'"));
            }
            Ok((h.to_string(), port))
        }
        Some((_, _)) => Err(format!("invalid Electronic-Sucker URL '{raw}': empty host")),
        None => Ok((authority.to_string(), 80)),
    }
}

fn validate_zone(zone: EndEffectorZone) -> Result<(), EndEffectorError> {
    match zone {
        EndEffectorZone::All => Ok(()),
        EndEffectorZone::Zone(z) if (1..=MAX_SUCKER_ZONE).contains(&z) => Ok(()),
        EndEffectorZone::Zone(z) => Err(EndEffectorError::InvalidZone(format!(
            "zone {z} out of range 1..={MAX_SUCKER_ZONE}"
        ))),
    }
}

/// Format a flat integer-only `pick` JSON frame (<= 255 bytes, no floats).
pub fn encode_pick_frame(
    id: u64,
    zone: EndEffectorZone,
    hold_ms: Option<u32>,
) -> Result<String, EndEffectorError> {
    validate_zone(zone)?;
    let ch_part = match zone {
        EndEffectorZone::All => "\"ch\":\"all\"".to_string(),
        EndEffectorZone::Zone(z) => format!("\"ch\":{z}"),
    };
    let frame = match hold_ms {
        Some(ms) => format!("{{\"id\":{id},\"cmd\":\"pick\",{ch_part},\"ms\":{ms}}}"),
        None => format!("{{\"id\":{id},\"cmd\":\"pick\",{ch_part}}}"),
    };
    check_frame_len(&frame)?;
    Ok(frame)
}

/// Format a flat integer-only `drop` JSON frame (<= 255 bytes, no floats).
pub fn encode_drop_frame(
    id: u64,
    zone: EndEffectorZone,
    vent_ms: Option<u32>,
) -> Result<String, EndEffectorError> {
    validate_zone(zone)?;
    let ch_part = match zone {
        EndEffectorZone::All => "\"ch\":\"all\"".to_string(),
        EndEffectorZone::Zone(z) => format!("\"ch\":{z}"),
    };
    let frame = match vent_ms {
        Some(ms) => {
            let clamped = ms.max(1);
            format!("{{\"id\":{id},\"cmd\":\"drop\",{ch_part},\"ms\":{clamped}}}")
        }
        None => format!("{{\"id\":{id},\"cmd\":\"drop\",{ch_part}}}"),
    };
    check_frame_len(&frame)?;
    Ok(frame)
}

/// Format a flat integer-only `stop` JSON frame.
pub fn encode_stop_frame(id: u64) -> Result<String, EndEffectorError> {
    let frame = format!("{{\"id\":{id},\"cmd\":\"stop\"}}");
    check_frame_len(&frame)?;
    Ok(frame)
}

/// Format a flat integer-only `ping` JSON frame.
pub fn encode_ping_frame(id: u64) -> Result<String, EndEffectorError> {
    let frame = format!("{{\"id\":{id},\"cmd\":\"ping\"}}");
    check_frame_len(&frame)?;
    Ok(frame)
}

fn check_frame_len(frame: &str) -> Result<(), EndEffectorError> {
    if frame.len() > MAX_WIRE_FRAME_BYTES {
        return Err(EndEffectorError::Protocol(format!(
            "wire frame length {} exceeds firmware limit {}",
            frame.len(),
            MAX_WIRE_FRAME_BYTES
        )));
    }
    Ok(())
}

/// Send an out-of-band HTTP/1.1 `POST /api/v1/stop` using raw `TcpStream` (no `reqwest` dep).
///
/// Electronic-Sucker v3.1 guarantees `POST /api/v1/stop` is ALWAYS allowed even when another
/// WebSocket `control` client is connected.
pub async fn send_oob_http_stop(cfg: &ElectronicSuckerConfig) -> Result<(), EndEffectorError> {
    let addr = cfg.http_addr();
    let req = format!(
        "POST /api/v1/stop HTTP/1.1\r\nHost: {}\r\nContent-Type: application/json\r\nContent-Length: 2\r\nConnection: close\r\n\r\n{{}}",
        cfg.http_host_header()
    );
    let io_future = async {
        let mut stream = TcpStream::connect(&addr)
            .await
            .map_err(|e| format_connect_error(cfg, &e.to_string()))?;
        stream
            .write_all(req.as_bytes())
            .await
            .map_err(|e| EndEffectorError::Transport(format!("oob http stop write: {e}")))?;
        stream
            .flush()
            .await
            .map_err(|e| EndEffectorError::Transport(format!("oob http stop flush: {e}")))?;

        let mut buf = [0u8; 512];
        let n = stream
            .read(&mut buf)
            .await
            .map_err(|e| EndEffectorError::Transport(format!("oob http stop read: {e}")))?;
        if n == 0 {
            return Err(EndEffectorError::Transport(
                "oob http stop: empty HTTP response".into(),
            ));
        }
        let resp = String::from_utf8_lossy(&buf[..n]);
        let status_line = resp.lines().next().unwrap_or("");
        if status_line.contains(" 200 ") || status_line.ends_with(" 200") {
            Ok(())
        } else {
            Err(EndEffectorError::Protocol(format!(
                "oob http stop unexpected status: {status_line}"
            )))
        }
    };

    tokio::time::timeout(cfg.oob_http_timeout, io_future)
        .await
        .map_err(|_| EndEffectorError::Timeout)?
}

fn format_connect_error(cfg: &ElectronicSuckerConfig, detail: &str) -> EndEffectorError {
    if cfg.is_mdns_host() {
        EndEffectorError::Transport(format!(
            "failed to connect to {} ({detail}); note: musl static builds cannot resolve '.local' mDNS hostnames — use a static IP such as ws://10.8.0.137/ws or configure local DNS",
            cfg.http_addr()
        ))
    } else {
        EndEffectorError::Transport(format!("failed to connect to {}: {detail}", cfg.http_addr()))
    }
}

enum AdapterCmd {
    Engage {
        zone: EndEffectorZone,
        hold_ms: Option<u32>,
        reply: oneshot::Sender<Result<(), EndEffectorError>>,
    },
    Release {
        zone: EndEffectorZone,
        vent_ms: Option<u32>,
        reply: oneshot::Sender<Result<(), EndEffectorError>>,
    },
    EmergencyCut {
        reply: oneshot::Sender<Result<(), EndEffectorError>>,
    },
    Takeover {
        reply: oneshot::Sender<Result<(), EndEffectorError>>,
    },
    Shutdown {
        reply: oneshot::Sender<()>,
    },
}

struct PendingReply {
    id: u64,
    reply: oneshot::Sender<Result<(), EndEffectorError>>,
}

/// Async WebSocket adapter for Electronic-Sucker v3.1.x.
pub struct ElectronicSuckerWsAdapter {
    cfg: ElectronicSuckerConfig,
    cmd_tx: mpsc::Sender<AdapterCmd>,
    state_rx: watch::Receiver<EndEffectorIoState>,
    keepalive_enabled: Arc<AtomicBool>,
}

impl ElectronicSuckerWsAdapter {
    /// Spawn the background Tokio task that manages the `ws://<ip>/ws?role=control` session.
    pub fn spawn(cfg: ElectronicSuckerConfig) -> Self {
        let (cmd_tx, cmd_rx) = mpsc::channel(32);
        let (state_tx, state_rx) = watch::channel(EndEffectorIoState::disconnected("suction"));
        let keepalive_enabled = Arc::new(AtomicBool::new(true));

        let task_cfg = cfg.clone();
        let task_keepalive = keepalive_enabled.clone();
        tokio::spawn(async move {
            run_adapter_loop(task_cfg, cmd_rx, state_tx, task_keepalive).await;
        });

        Self {
            cfg,
            cmd_tx,
            state_rx,
            keepalive_enabled,
        }
    }

    pub fn config(&self) -> &ElectronicSuckerConfig {
        &self.cfg
    }
}

impl EndEffectorIo for ElectronicSuckerWsAdapter {
    fn kind(&self) -> &'static str {
        "suction"
    }

    fn state_watch(&self) -> watch::Receiver<EndEffectorIoState> {
        self.state_rx.clone()
    }

    fn engage(
        &self,
        zone: EndEffectorZone,
        hold_ms: Option<u32>,
    ) -> BoxFuture<'_, Result<(), EndEffectorError>> {
        Box::pin(async move {
            validate_zone(zone)?;
            let (tx, rx) = oneshot::channel();
            self.cmd_tx
                .send(AdapterCmd::Engage {
                    zone,
                    hold_ms,
                    reply: tx,
                })
                .await
                .map_err(|_| EndEffectorError::Closed)?;
            tokio::time::timeout(self.cfg.cmd_timeout, rx)
                .await
                .map_err(|_| EndEffectorError::Timeout)?
                .map_err(|_| EndEffectorError::Closed)?
        })
    }

    fn release(
        &self,
        zone: EndEffectorZone,
        vent_ms: Option<u32>,
    ) -> BoxFuture<'_, Result<(), EndEffectorError>> {
        Box::pin(async move {
            validate_zone(zone)?;
            let (tx, rx) = oneshot::channel();
            self.cmd_tx
                .send(AdapterCmd::Release {
                    zone,
                    vent_ms,
                    reply: tx,
                })
                .await
                .map_err(|_| EndEffectorError::Closed)?;
            tokio::time::timeout(self.cfg.cmd_timeout, rx)
                .await
                .map_err(|_| EndEffectorError::Timeout)?
                .map_err(|_| EndEffectorError::Closed)?
        })
    }

    fn emergency_cut(&self) -> BoxFuture<'_, Result<(), EndEffectorError>> {
        Box::pin(async move {
            let ws_res = async {
                let (tx, rx) = oneshot::channel();
                self.cmd_tx
                    .send(AdapterCmd::EmergencyCut { reply: tx })
                    .await
                    .map_err(|_| EndEffectorError::Closed)?;
                tokio::time::timeout(self.cfg.cmd_timeout, rx)
                    .await
                    .map_err(|_| EndEffectorError::Timeout)?
                    .map_err(|_| EndEffectorError::Closed)?
            }
            .await;

            match ws_res {
                Ok(()) => Ok(()),
                Err(ws_err) => {
                    warn!(
                        "Electronic-Sucker WS emergency_cut failed ({ws_err}); falling back to out-of-band HTTP POST /api/v1/stop"
                    );
                    send_oob_http_stop(&self.cfg).await
                }
            }
        })
    }

    fn takeover(&self) -> BoxFuture<'_, Result<(), EndEffectorError>> {
        Box::pin(async move {
            let (tx, rx) = oneshot::channel();
            self.cmd_tx
                .send(AdapterCmd::Takeover { reply: tx })
                .await
                .map_err(|_| EndEffectorError::Closed)?;
            tokio::time::timeout(self.cfg.connect_timeout + self.cfg.cmd_timeout, rx)
                .await
                .map_err(|_| EndEffectorError::Timeout)?
                .map_err(|_| EndEffectorError::Closed)?
        })
    }

    fn set_keepalive_enabled(&self, enabled: bool) {
        self.keepalive_enabled.store(enabled, Ordering::Release);
    }

    fn shutdown(&self) -> BoxFuture<'_, ()> {
        Box::pin(async move {
            let (tx, rx) = oneshot::channel();
            if self.cmd_tx.send(AdapterCmd::Shutdown { reply: tx }).await.is_ok() {
                let _ = tokio::time::timeout(Duration::from_secs(2), rx).await;
            }
        })
    }
}

enum SessionExit {
    Shutdown(oneshot::Sender<()>),
    Preempted(String),
    Disconnected {
        reason: String,
        was_holding: bool,
    },
}

async fn run_adapter_loop(
    cfg: ElectronicSuckerConfig,
    mut cmd_rx: mpsc::Receiver<AdapterCmd>,
    state_tx: watch::Sender<EndEffectorIoState>,
    keepalive_enabled: Arc<AtomicBool>,
) {
    let mut next_id: u64 = 1;
    let mut backoff = cfg.reconnect_initial;
    // Force-reclaim token with TTL: ONLY consumed after TCP/WS connect succeeds and enters
    // handshake so transient connect timeouts never silently discard the reclaim token.
    let mut reclaim_force_until: Option<tokio::time::Instant> = None;
    let mut explicit_force = false;
    let mut pending_takeover_reply: Option<oneshot::Sender<Result<(), EndEffectorError>>> = None;

    loop {
        let now = tokio::time::Instant::now();
        if reclaim_force_until.is_some_and(|deadline| now >= deadline) {
            reclaim_force_until = None;
        }
        let force_now = explicit_force || reclaim_force_until.is_some();
        update_link_state(&state_tx, EndEffectorLinkState::Connecting, None);

        let url = cfg.control_ws_url(force_now);
        debug!("Connecting to Electronic-Sucker control WS: {url}");

        let connect_res = tokio::time::timeout(cfg.connect_timeout, connect_async(&url)).await;
        let ws_stream = match connect_res {
            Ok(Ok((stream, _))) => stream,
            Ok(Err(e)) => {
                let err = format_connect_error(&cfg, &e.to_string());
                warn!("{err}");
                if let Some(reply) = pending_takeover_reply.take() {
                    explicit_force = false;
                    let _ = reply.send(Err(err.clone()));
                }
                update_link_state(&state_tx, EndEffectorLinkState::Disconnected, Some(err.to_string()));
                if !wait_during_backoff(
                    &mut cmd_rx,
                    &state_tx,
                    backoff,
                    &mut explicit_force,
                    &mut pending_takeover_reply,
                )
                .await
                {
                    return;
                }
                backoff = (backoff * 2).min(cfg.reconnect_max);
                continue;
            }
            Err(_) => {
                let err = format_connect_error(&cfg, "connect timeout");
                warn!("{err}");
                if let Some(reply) = pending_takeover_reply.take() {
                    explicit_force = false;
                    let _ = reply.send(Err(err.clone()));
                }
                update_link_state(&state_tx, EndEffectorLinkState::Disconnected, Some(err.to_string()));
                if !wait_during_backoff(
                    &mut cmd_rx,
                    &state_tx,
                    backoff,
                    &mut explicit_force,
                    &mut pending_takeover_reply,
                )
                .await
                {
                    return;
                }
                backoff = (backoff * 2).min(cfg.reconnect_max);
                continue;
            }
        };

        // TCP + WS upgrade succeeded: consume the single-shot force tokens now.
        explicit_force = false;
        reclaim_force_until = None;

        let (mut ws_tx, mut ws_rx) = ws_stream.split();

        // Handshake: wait for `welcome(role=control)` + initial `state` (or control_busy error).
        match complete_handshake(&cfg, &mut ws_rx, &state_tx).await {
            Ok(()) => {
                info!("Electronic-Sucker control WS ready at {}", cfg.control_ws_url(false));
                backoff = cfg.reconnect_initial;
                if let Some(reply) = pending_takeover_reply.take() {
                    let _ = reply.send(Ok(()));
                }
            }
            Err(EndEffectorError::ControlBusy) => {
                // Control slot busy on connect (either our own 14 s TCP keepalive zombie slot
                // after an idle Wi-Fi blip, or another client): DO NOT permanently park in
                // Preempted, and DO NOT force-steal; retry slowly WITHOUT force=1 so we self-heal
                // once the slot clears, while still honoring explicit takeover().
                let msg = "control slot busy on Electronic-Sucker; retrying without force=1 (call takeover to force reclaim)".to_string();
                warn!("{msg}");
                update_link_state(&state_tx, EndEffectorLinkState::ControlBusy, Some(msg));
                if let Some(reply) = pending_takeover_reply.take() {
                    let _ = reply.send(Err(EndEffectorError::ControlBusy));
                }
                let _ = ws_tx.send(TungMessage::Close(None)).await;
                if !wait_during_backoff(
                    &mut cmd_rx,
                    &state_tx,
                    cfg.busy_retry_interval,
                    &mut explicit_force,
                    &mut pending_takeover_reply,
                )
                .await
                {
                    return;
                }
                continue;
            }
            Err(err) => {
                warn!("Electronic-Sucker handshake failed: {err}");
                update_link_state(&state_tx, EndEffectorLinkState::Disconnected, Some(err.to_string()));
                if let Some(reply) = pending_takeover_reply.take() {
                    let _ = reply.send(Err(err));
                }
                let _ = ws_tx.send(TungMessage::Close(None)).await;
                if !wait_during_backoff(
                    &mut cmd_rx,
                    &state_tx,
                    backoff,
                    &mut explicit_force,
                    &mut pending_takeover_reply,
                )
                .await
                {
                    return;
                }
                backoff = (backoff * 2).min(cfg.reconnect_max);
                continue;
            }
        }

        // Active session loop.
        match run_active_session(
            &cfg,
            &mut ws_tx,
            &mut ws_rx,
            &mut cmd_rx,
            &state_tx,
            &keepalive_enabled,
            &mut next_id,
        )
        .await
        {
            SessionExit::Shutdown(reply) => {
                let _ = ws_tx.send(TungMessage::Close(None)).await;
                update_link_state(&state_tx, EndEffectorLinkState::Disconnected, None);
                let _ = reply.send(());
                return;
            }
            SessionExit::Preempted(msg) => {
                warn!("Electronic-Sucker control preempted: {msg}");
                reclaim_force_until = None;
                update_link_state(&state_tx, EndEffectorLinkState::Preempted, Some(msg));
                let _ = ws_tx.send(TungMessage::Close(None)).await;
                // Strictly DO NOT auto-reconnect with force=1; wait for explicit takeover().
                if !wait_while_preempted(&mut cmd_rx, &mut explicit_force, &mut pending_takeover_reply).await {
                    return;
                }
            }
            SessionExit::Disconnected { reason, was_holding } => {
                warn!("Electronic-Sucker WS disconnected ({reason}); scheduling reconnect");
                update_link_state(&state_tx, EndEffectorLinkState::Disconnected, Some(reason));
                // Controlled single-shot force=1 ONLY when recovering our own dropped holding
                // session so we don't stall behind the 14 s TCP Keepalive zombie slot, with a TTL
                // that survives transient connect_async timeouts.
                reclaim_force_until = was_holding.then(|| tokio::time::Instant::now() + cfg.reclaim_force_ttl);
                if !wait_during_backoff(
                    &mut cmd_rx,
                    &state_tx,
                    backoff,
                    &mut explicit_force,
                    &mut pending_takeover_reply,
                )
                .await
                {
                    return;
                }
                backoff = (backoff * 2).min(cfg.reconnect_max);
            }
        }
    }
}

async fn complete_handshake<S>(
    cfg: &ElectronicSuckerConfig,
    ws_rx: &mut S,
    state_tx: &watch::Sender<EndEffectorIoState>,
) -> Result<(), EndEffectorError>
where
    S: StreamExt<Item = Result<TungMessage, tokio_tungstenite::tungstenite::Error>> + Unpin,
{
    let handshake_future = async {
        let mut got_welcome = false;
        let mut got_state = false;
        while !(got_welcome && got_state) {
            let Some(frame) = ws_rx.next().await else {
                return Err(EndEffectorError::Transport("closed during handshake".into()));
            };
            let msg = frame.map_err(|e| EndEffectorError::Transport(e.to_string()))?;
            let text = match msg {
                TungMessage::Text(t) => t,
                TungMessage::Ping(_) | TungMessage::Pong(_) => continue,
                TungMessage::Close(_) => {
                    return Err(EndEffectorError::Transport("peer closed during handshake".into()));
                }
                _ => continue,
            };
            let val: serde_json::Value = serde_json::from_str(text.as_str())
                .map_err(|e| EndEffectorError::Protocol(format!("invalid JSON in handshake: {e}")))?;

            if let Some(err_code) = val.get("err").and_then(|v| v.as_str()) {
                return Err(map_firmware_error(err_code, val.get("detail").and_then(|v| v.as_str())));
            }

            match val.get("ev").and_then(|v| v.as_str()) {
                Some("welcome") => {
                    let role = val.get("role").and_then(|v| v.as_str()).unwrap_or("");
                    if role != "control" {
                        return Err(EndEffectorError::ReadonlyRole);
                    }
                    got_welcome = true;
                }
                Some("state") => {
                    apply_state_event(state_tx, &val, EndEffectorLinkState::Ready);
                    got_state = true;
                }
                _ => {}
            }
        }
        Ok(())
    };

    tokio::time::timeout(cfg.connect_timeout, handshake_future)
        .await
        .map_err(|_| EndEffectorError::Timeout)?
}

async fn run_active_session<Tx, Rx>(
    cfg: &ElectronicSuckerConfig,
    ws_tx: &mut Tx,
    ws_rx: &mut Rx,
    cmd_rx: &mut mpsc::Receiver<AdapterCmd>,
    state_tx: &watch::Sender<EndEffectorIoState>,
    keepalive_enabled: &Arc<AtomicBool>,
    next_id: &mut u64,
) -> SessionExit
where
    Tx: SinkExt<TungMessage, Error = tokio_tungstenite::tungstenite::Error> + Unpin,
    Rx: StreamExt<Item = Result<TungMessage, tokio_tungstenite::tungstenite::Error>> + Unpin,
{
    let mut pending: VecDeque<PendingReply> = VecDeque::new();
    let mut keepalive_tick = tokio::time::interval(cfg.keepalive_interval);
    keepalive_tick.set_missed_tick_behavior(tokio::time::MissedTickBehavior::Skip);
    // Consume immediate first tick so we don't fire ping at t=0.
    keepalive_tick.tick().await;

    loop {
        tokio::select! {
            _ = keepalive_tick.tick() => {
                let st = state_tx.borrow().clone();
                if st.link == EndEffectorLinkState::Ready
                    && keepalive_enabled.load(Ordering::Acquire)
                    && st.is_holding_output()
                {
                    let id = alloc_id(next_id);
                    if let Ok(frame) = encode_ping_frame(id) {
                        if let Err(e) = ws_tx.send(TungMessage::Text(frame.into())).await {
                            fail_all_pending(&mut pending, EndEffectorError::Transport(e.to_string()));
                            return SessionExit::Disconnected {
                                reason: format!("ping send error: {e}"),
                                was_holding: st.is_holding_output(),
                            };
                        }
                    }
                }
            }
            maybe_cmd = cmd_rx.recv() => {
                let Some(cmd) = maybe_cmd else {
                    fail_all_pending(&mut pending, EndEffectorError::Closed);
                    return SessionExit::Disconnected {
                        reason: "command channel closed".into(),
                        was_holding: false,
                    };
                };
                match cmd {
                    AdapterCmd::Engage { zone, hold_ms, reply } => {
                        let id = alloc_id(next_id);
                        match encode_pick_frame(id, zone, hold_ms) {
                            Ok(frame) => {
                                if let Err(e) = ws_tx.send(TungMessage::Text(frame.into())).await {
                                    let _ = reply.send(Err(EndEffectorError::Transport(e.to_string())));
                                    fail_all_pending(&mut pending, EndEffectorError::Transport(e.to_string()));
                                    return SessionExit::Disconnected {
                                        reason: format!("pick send error: {e}"),
                                        was_holding: state_tx.borrow().is_holding_output(),
                                    };
                                }
                                pending.push_back(PendingReply { id, reply });
                            }
                            Err(e) => {
                                let _ = reply.send(Err(e));
                            }
                        }
                    }
                    AdapterCmd::Release { zone, vent_ms, reply } => {
                        let id = alloc_id(next_id);
                        match encode_drop_frame(id, zone, vent_ms) {
                            Ok(frame) => {
                                if let Err(e) = ws_tx.send(TungMessage::Text(frame.into())).await {
                                    let _ = reply.send(Err(EndEffectorError::Transport(e.to_string())));
                                    fail_all_pending(&mut pending, EndEffectorError::Transport(e.to_string()));
                                    return SessionExit::Disconnected {
                                        reason: format!("drop send error: {e}"),
                                        was_holding: state_tx.borrow().is_holding_output(),
                                    };
                                }
                                pending.push_back(PendingReply { id, reply });
                            }
                            Err(e) => {
                                let _ = reply.send(Err(e));
                            }
                        }
                    }
                    AdapterCmd::EmergencyCut { reply } => {
                        let id = alloc_id(next_id);
                        match encode_stop_frame(id) {
                            Ok(frame) => {
                                if let Err(e) = ws_tx.send(TungMessage::Text(frame.into())).await {
                                    let _ = reply.send(Err(EndEffectorError::Transport(e.to_string())));
                                    fail_all_pending(&mut pending, EndEffectorError::Transport(e.to_string()));
                                    return SessionExit::Disconnected {
                                        reason: format!("stop send error: {e}"),
                                        was_holding: false,
                                    };
                                }
                                pending.push_back(PendingReply { id, reply });
                            }
                            Err(e) => {
                                let _ = reply.send(Err(e));
                            }
                        }
                    }
                    AdapterCmd::Takeover { reply } => {
                        // Already holding control; confirm immediately.
                        let _ = reply.send(Ok(()));
                    }
                    AdapterCmd::Shutdown { reply } => {
                        fail_all_pending(&mut pending, EndEffectorError::Closed);
                        return SessionExit::Shutdown(reply);
                    }
                }
            }
            maybe_msg = ws_rx.next() => {
                let Some(frame) = maybe_msg else {
                    let was_holding = state_tx.borrow().is_holding_output();
                    fail_all_pending(&mut pending, EndEffectorError::Transport("ws closed".into()));
                    return SessionExit::Disconnected {
                        reason: "peer closed stream".into(),
                        was_holding,
                    };
                };
                match frame {
                    Ok(TungMessage::Text(text)) => {
                        let Ok(val) = serde_json::from_str::<serde_json::Value>(text.as_str()) else {
                            warn!("Ignoring malformed JSON from Electronic-Sucker: {}", text.as_str());
                            continue;
                        };
                        if let Some(ev) = val.get("ev").and_then(|v| v.as_str()) {
                            match ev {
                                "state" => {
                                    apply_state_event(state_tx, &val, EndEffectorLinkState::Ready);
                                }
                                "control_preempted" => {
                                    fail_all_pending(&mut pending, EndEffectorError::Preempted);
                                    return SessionExit::Preempted(
                                        "preempted by another ?role=control&force=1 client".into(),
                                    );
                                }
                                "watchdog" => {
                                    warn!("Electronic-Sucker firmware watchdog tripped (outputs cut)");
                                    state_tx.send_modify(|s| {
                                        s.last_error = Some("firmware watchdog tripped".into());
                                    });
                                }
                                "wifi_reset" => {
                                    warn!("Electronic-Sucker reported wifi_reset");
                                    state_tx.send_modify(|s| {
                                        s.last_error = Some("device wifi_reset".into());
                                    });
                                }
                                _ => {}
                            }
                            continue;
                        }

                        // Command reply: `{"id": N, "ok": ...}` or `{"id"?: N, "err": ...}`
                        let resp_id = val.get("id").and_then(|v| v.as_u64());
                        if let Some(err_code) = val.get("err").and_then(|v| v.as_str()) {
                            let err = map_firmware_error(
                                err_code,
                                val.get("detail").and_then(|v| v.as_str()),
                            );
                            resolve_pending(&mut pending, resp_id, Err(err.clone()));
                            state_tx.send_modify(|s| {
                                s.last_error = Some(err.to_string());
                            });
                            if matches!(err, EndEffectorError::ReadonlyRole) {
                                fail_all_pending(&mut pending, EndEffectorError::Preempted);
                                return SessionExit::Preempted("role degraded to readonly".into());
                            }
                            continue;
                        }
                        if val.get("ok").is_some() {
                            resolve_pending(&mut pending, resp_id, Ok(()));
                        }
                    }
                    Ok(TungMessage::Ping(p)) => {
                        let _ = ws_tx.send(TungMessage::Pong(p)).await;
                    }
                    Ok(TungMessage::Pong(_)) => {}
                    Ok(TungMessage::Close(_)) => {
                        let was_holding = state_tx.borrow().is_holding_output();
                        fail_all_pending(&mut pending, EndEffectorError::Transport("ws close frame".into()));
                        return SessionExit::Disconnected {
                            reason: "received close frame".into(),
                            was_holding,
                        };
                    }
                    Ok(_) => {}
                    Err(e) => {
                        let was_holding = state_tx.borrow().is_holding_output();
                        fail_all_pending(&mut pending, EndEffectorError::Transport(e.to_string()));
                        return SessionExit::Disconnected {
                            reason: format!("ws read error: {e}"),
                            was_holding,
                        };
                    }
                }
            }
        }
    }
}

/// Wait during reconnect backoff while still servicing Shutdown / Takeover / immediate rejections.
/// Returns `false` when shutdown was requested.
async fn wait_during_backoff(
    cmd_rx: &mut mpsc::Receiver<AdapterCmd>,
    state_tx: &watch::Sender<EndEffectorIoState>,
    delay: Duration,
    next_force: &mut bool,
    pending_takeover_reply: &mut Option<oneshot::Sender<Result<(), EndEffectorError>>>,
) -> bool {
    let sleep = tokio::time::sleep(delay);
    tokio::pin!(sleep);
    loop {
        tokio::select! {
            _ = &mut sleep => return true,
            maybe_cmd = cmd_rx.recv() => {
                let Some(cmd) = maybe_cmd else { return false; };
                match cmd {
                    AdapterCmd::Engage { reply, .. }
                    | AdapterCmd::Release { reply, .. }
                    | AdapterCmd::EmergencyCut { reply } => {
                        let err = if state_tx.borrow().link == EndEffectorLinkState::ControlBusy {
                            EndEffectorError::ControlBusy
                        } else {
                            EndEffectorError::NotReady
                        };
                        let _ = reply.send(Err(err));
                    }
                    AdapterCmd::Takeover { reply } => {
                        *next_force = true;
                        *pending_takeover_reply = Some(reply);
                        return true;
                    }
                    AdapterCmd::Shutdown { reply } => {
                        update_link_state(state_tx, EndEffectorLinkState::Disconnected, None);
                        let _ = reply.send(());
                        return false;
                    }
                }
            }
        }
    }
}

/// Park the adapter in `Preempted` state without reconnecting until explicit `takeover()` or
/// `shutdown()`. Returns `false` on shutdown.
async fn wait_while_preempted(
    cmd_rx: &mut mpsc::Receiver<AdapterCmd>,
    next_force: &mut bool,
    pending_takeover_reply: &mut Option<oneshot::Sender<Result<(), EndEffectorError>>>,
) -> bool {
    while let Some(cmd) = cmd_rx.recv().await {
        match cmd {
            AdapterCmd::Engage { reply, .. }
            | AdapterCmd::Release { reply, .. }
            | AdapterCmd::EmergencyCut { reply } => {
                let _ = reply.send(Err(EndEffectorError::Preempted));
            }
            AdapterCmd::Takeover { reply } => {
                *next_force = true;
                *pending_takeover_reply = Some(reply);
                return true;
            }
            AdapterCmd::Shutdown { reply } => {
                let _ = reply.send(());
                return false;
            }
        }
    }
    false
}

fn alloc_id(next_id: &mut u64) -> u64 {
    let id = *next_id;
    *next_id = next_id.wrapping_add(1).max(1);
    id
}

fn resolve_pending(
    pending: &mut VecDeque<PendingReply>,
    resp_id: Option<u64>,
    result: Result<(), EndEffectorError>,
) {
    match resp_id {
        Some(id) => {
            if let Some(pos) = pending.iter().position(|p| p.id == id) {
                if let Some(entry) = pending.remove(pos) {
                    let _ = entry.reply.send(result);
                }
            }
        }
        None => {
            // Firmware omits `"id"` on `invalid_json` errors and `status` replies.
            // Fail/resolve the oldest in-flight request instead of hanging until timeout.
            if let Some(entry) = pending.pop_front() {
                let _ = entry.reply.send(result);
            }
        }
    }
}

fn fail_all_pending(pending: &mut VecDeque<PendingReply>, err: EndEffectorError) {
    while let Some(entry) = pending.pop_front() {
        let _ = entry.reply.send(Err(err.clone()));
    }
}

fn update_link_state(
    state_tx: &watch::Sender<EndEffectorIoState>,
    link: EndEffectorLinkState,
    last_error: Option<String>,
) {
    state_tx.send_modify(|s| {
        s.link = link;
        if link != EndEffectorLinkState::Ready {
            s.vacuum = false;
            s.actuating_mask = 0;
            s.venting_mask = 0;
            s.engaged_mask = 0;
            s.vacuum_engaged = None;
        }
        if last_error.is_some() {
            s.last_error = last_error;
        } else if link == EndEffectorLinkState::Ready {
            s.last_error = None;
        }
    });
}

fn apply_state_event(
    state_tx: &watch::Sender<EndEffectorIoState>,
    val: &serde_json::Value,
    link: EndEffectorLinkState,
) {
    let actuating_mask = parse_zone_mask(val.get("pump"));
    let venting_mask = parse_zone_mask(val.get("valve"));
    let sensor = val.get("sensor");
    let sensor_present = sensor
        .and_then(|s| s.get("present"))
        .and_then(|v| v.as_bool())
        .unwrap_or(false);
    let vacuum_engaged = if sensor_present {
        sensor.and_then(|s| s.get("gripped")).and_then(|v| v.as_bool())
    } else {
        None
    };
    let engaged_mask = if vacuum_engaged == Some(true) {
        actuating_mask
    } else {
        0
    };

    state_tx.send_modify(|s| {
        s.link = link;
        s.actuating_mask = actuating_mask;
        s.venting_mask = venting_mask;
        s.vacuum = actuating_mask != 0;
        s.vacuum_engaged = vacuum_engaged;
        s.engaged_mask = engaged_mask;
        s.vendor_diag = val.clone();
    });
}

fn parse_zone_mask(arr: Option<&serde_json::Value>) -> u32 {
    let Some(items) = arr.and_then(|v| v.as_array()) else {
        return 0;
    };
    let mut mask = 0u32;
    for (idx, item) in items.iter().take(32).enumerate() {
        let on = item
            .as_u64()
            .map(|n| n != 0)
            .or_else(|| item.as_bool())
            .unwrap_or(false);
        if on {
            mask |= 1u32 << idx;
        }
    }
    mask
}

fn map_firmware_error(code: &str, detail: Option<&str>) -> EndEffectorError {
    match code {
        "control_busy" => EndEffectorError::ControlBusy,
        "readonly_role" => EndEffectorError::ReadonlyRole,
        "invalid_channel" => {
            EndEffectorError::InvalidZone(detail.unwrap_or("invalid_channel").into())
        }
        "timeout" => EndEffectorError::Timeout,
        other => match detail {
            Some(d) if !d.is_empty() => EndEffectorError::Protocol(format!("{other}: {d}")),
            _ => EndEffectorError::Protocol(other.to_string()),
        },
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::sync::atomic::AtomicUsize;
    use tokio::net::TcpListener;
    use tokio_tungstenite::accept_hdr_async;
    use tokio_tungstenite::tungstenite::handshake::server::{Request, Response};

    fn state_json(pump: [u8; 2], valve: [u8; 2], sensor_present: bool, gripped: Option<bool>) -> String {
        serde_json::json!({
            "ev": "state",
            "device_id": "sucker-test",
            "fw": "sucker-3.1",
            "board": "XIAO-ESP32C3",
            "driver_ready": true,
            "pump": pump,
            "valve": valve,
            "test": "-",
            "sensor": {
                "present": sensor_present,
                "vacuum_kpa": serde_json::Value::Null,
                "gripped": gripped,
            },
            "config": {
                "pick_ms": 0,
                "drop_ms": 800,
                "watchdog_ms": 15000,
                "mode": "servo"
            },
            "net": {
                "mode": "sta",
                "ip": "10.8.0.137",
                "ws_control": true,
                "ws_views": 0,
                "ws_clients": 1
            },
            "up": 1234
        })
        .to_string()
    }

    #[test]
    fn url_parsing_and_mdns_hint() {
        let cfg = ElectronicSuckerConfig::from_url("ws://10.8.0.137/ws").unwrap();
        assert_eq!(cfg.host, "10.8.0.137");
        assert_eq!(cfg.port, 80);
        assert_eq!(cfg.control_ws_url(false), "ws://10.8.0.137/ws?role=control");
        assert_eq!(
            cfg.control_ws_url(true),
            "ws://10.8.0.137/ws?role=control&force=1"
        );
        assert_eq!(cfg.http_addr(), "10.8.0.137:80");
        assert!(!cfg.is_mdns_host());

        let mdns = ElectronicSuckerConfig::from_url("ws://sucker-d6a8.local/ws?role=control&force=1").unwrap();
        assert!(mdns.is_mdns_host());
        assert_eq!(mdns.control_ws_url(false), "ws://sucker-d6a8.local/ws?role=control");
        let err = format_connect_error(&mdns, "dns failed").to_string();
        assert!(err.contains("musl"));
        assert!(err.contains(".local"));

        // Bare IP / host[:port] inputs (from reCamera console IP field or CLI)
        let bare = ElectronicSuckerConfig::from_url("10.8.0.137").unwrap();
        assert_eq!(bare.host, "10.8.0.137");
        assert_eq!(bare.port, 80);
        assert_eq!(bare.ws_path, "/ws");
        assert_eq!(bare.control_ws_url(false), "ws://10.8.0.137/ws?role=control");

        let bare_port = ElectronicSuckerConfig::from_url(" 10.8.0.137:8080 ").unwrap();
        assert_eq!(bare_port.host, "10.8.0.137");
        assert_eq!(bare_port.port, 8080);
        assert_eq!(bare_port.control_ws_url(false), "ws://10.8.0.137:8080/ws?role=control");

        let bare_ipv6 = ElectronicSuckerConfig::from_url("[::1]:8080").unwrap();
        assert_eq!(bare_ipv6.host, "::1");
        assert_eq!(bare_ipv6.port, 8080);
        assert_eq!(bare_ipv6.http_host_header(), "[::1]:8080");

        let bare_ipv6_default = ElectronicSuckerConfig::from_url("[::1]").unwrap();
        assert_eq!(bare_ipv6_default.port, 80);
        assert_eq!(bare_ipv6_default.http_host_header(), "[::1]");

        let bare_mdns = ElectronicSuckerConfig::from_url("sucker-d6a8.local").unwrap();
        assert!(bare_mdns.is_mdns_host());
        assert_eq!(bare_mdns.control_ws_url(false), "ws://sucker-d6a8.local/ws?role=control");

        for bad in [
            "",
            "   ",
            "ws://",
            "http://10.8.0.137",
            "wss://10.8.0.137/ws",
            "10.8.0.137 extra",
            "10.8.0.137/ws extra",
            "10.8.0.137/ws\r\nX-Injected: 1",
            "10.8.0.137:80:80",
            "::1",
            ":80",
            "[]:80",
            "10.8.0.137:0",
            "10.8.0.137:abc",
        ] {
            assert!(
                ElectronicSuckerConfig::from_url(bad).is_err(),
                "expected error for invalid endpoint '{bad}'"
            );
        }
    }

    #[test]
    fn flat_integer_frame_encoding_never_emits_floats() {
        let pick_all = encode_pick_frame(1, EndEffectorZone::All, Some(0)).unwrap();
        assert_eq!(pick_all, r#"{"id":1,"cmd":"pick","ch":"all","ms":0}"#);
        assert!(!pick_all.contains('.'));
        assert!(pick_all.len() <= MAX_WIRE_FRAME_BYTES);

        let pick_z1 = encode_pick_frame(2, EndEffectorZone::Zone(1), None).unwrap();
        assert_eq!(pick_z1, r#"{"id":2,"cmd":"pick","ch":1}"#);

        let drop_z2 = encode_drop_frame(3, EndEffectorZone::Zone(2), Some(0)).unwrap();
        // drop ms clamped >= 1
        assert_eq!(drop_z2, r#"{"id":3,"cmd":"drop","ch":2,"ms":1}"#);

        assert!(matches!(
            encode_pick_frame(4, EndEffectorZone::Zone(3), Some(0)),
            Err(EndEffectorError::InvalidZone(_))
        ));
    }

    #[tokio::test]
    async fn ws_handshake_pick_drop_and_keepalive_only_when_pumping() {
        let listener = TcpListener::bind("127.0.0.1:0").await.unwrap();
        let addr = listener.local_addr().unwrap();
        let ping_count = Arc::new(AtomicUsize::new(0));
        let ping_count_srv = ping_count.clone();

        let server = tokio::spawn(async move {
            let (stream, _) = listener.accept().await.unwrap();
            let mut captured_uri = String::new();
            let mut ws = accept_hdr_async(stream, |req: &Request, resp: Response| {
                captured_uri = req.uri().to_string();
                Ok(resp)
            })
            .await
            .unwrap();
            assert_eq!(captured_uri, "/ws?role=control");

            ws.send(TungMessage::Text(r#"{"ev":"welcome","role":"control"}"#.into()))
                .await
                .unwrap();
            ws.send(TungMessage::Text(state_json([0, 0], [0, 0], false, None).into()))
                .await
                .unwrap();

            while let Some(Ok(TungMessage::Text(txt))) = ws.next().await {
                let v: serde_json::Value = serde_json::from_str(txt.as_str()).unwrap();
                let id = v["id"].as_u64().unwrap();
                match v["cmd"].as_str().unwrap() {
                    "pick" => {
                        assert_eq!(v["ch"], "all");
                        assert_eq!(v["ms"], 0);
                        ws.send(TungMessage::Text(format!(r#"{{"id":{id},"ok":"pick"}}"#).into()))
                            .await
                            .unwrap();
                        ws.send(TungMessage::Text(state_json([1, 1], [0, 0], false, None).into()))
                            .await
                            .unwrap();
                    }
                    "ping" => {
                        ping_count_srv.fetch_add(1, Ordering::SeqCst);
                        ws.send(TungMessage::Text(format!(r#"{{"id":{id},"ok":"ping","up":2000}}"#).into()))
                            .await
                            .unwrap();
                    }
                    "drop" => {
                        assert_eq!(v["ch"], 1);
                        assert_eq!(v["ms"], 800);
                        ws.send(TungMessage::Text(format!(r#"{{"id":{id},"ok":"drop"}}"#).into()))
                            .await
                            .unwrap();
                        ws.send(TungMessage::Text(state_json([0, 0], [1, 0], false, None).into()))
                            .await
                            .unwrap();
                    }
                    _ => {}
                }
            }
        });

        let mut cfg = ElectronicSuckerConfig::from_url(&format!("ws://{addr}/ws")).unwrap();
        cfg.keepalive_interval = Duration::from_millis(60);
        let adapter = ElectronicSuckerWsAdapter::spawn(cfg);
        let mut rx = adapter.state_watch();

        // Wait until Ready
        tokio::time::timeout(Duration::from_secs(2), rx.wait_for(|s| s.link == EndEffectorLinkState::Ready))
            .await
            .unwrap()
            .unwrap();

        // Idle: must NOT feed watchdog
        tokio::time::sleep(Duration::from_millis(160)).await;
        assert_eq!(ping_count.load(Ordering::SeqCst), 0);

        // Engage all zones continuously -> starts feeding watchdog
        adapter.engage(EndEffectorZone::All, Some(0)).await.unwrap();
        tokio::time::timeout(Duration::from_secs(2), rx.wait_for(|s| s.actuating_mask == 0b11))
            .await
            .unwrap()
            .unwrap();
        let st = adapter.state();
        assert!(st.vacuum);
        assert_eq!(st.vacuum_engaged, None); // open-loop, never fabricated!

        tokio::time::sleep(Duration::from_millis(180)).await;
        assert!(ping_count.load(Ordering::SeqCst) >= 1);

        // Release -> stops pumping
        adapter.release(EndEffectorZone::Zone(1), Some(800)).await.unwrap();
        tokio::time::timeout(Duration::from_secs(2), rx.wait_for(|s| s.actuating_mask == 0 && s.venting_mask == 0b01))
            .await
            .unwrap()
            .unwrap();

        adapter.shutdown().await;
        server.abort();
    }

    #[tokio::test]
    async fn preemption_never_auto_steals_until_explicit_takeover() {
        let listener = TcpListener::bind("127.0.0.1:0").await.unwrap();
        let addr = listener.local_addr().unwrap();
        let conn_count = Arc::new(AtomicUsize::new(0));
        let conn_count_srv = conn_count.clone();

        let server = tokio::spawn(async move {
            // Connection 1: normal handshake, then preempted
            let (stream1, _) = listener.accept().await.unwrap();
            conn_count_srv.fetch_add(1, Ordering::SeqCst);
            let mut uri1 = String::new();
            let mut ws1 = accept_hdr_async(stream1, |req: &Request, resp: Response| {
                uri1 = req.uri().to_string();
                Ok(resp)
            })
            .await
            .unwrap();
            assert_eq!(uri1, "/ws?role=control");
            ws1.send(TungMessage::Text(r#"{"ev":"welcome","role":"control"}"#.into())).await.unwrap();
            ws1.send(TungMessage::Text(state_json([0, 0], [0, 0], false, None).into())).await.unwrap();
            tokio::time::sleep(Duration::from_millis(40)).await;
            ws1.send(TungMessage::Text(r#"{"ev":"control_preempted"}"#.into())).await.unwrap();
            let _ = ws1.close(None).await;

            // Connection 2: ONLY happens after explicit takeover() with &force=1
            let (stream2, _) = listener.accept().await.unwrap();
            conn_count_srv.fetch_add(1, Ordering::SeqCst);
            let mut uri2 = String::new();
            let mut ws2 = accept_hdr_async(stream2, |req: &Request, resp: Response| {
                uri2 = req.uri().to_string();
                Ok(resp)
            })
            .await
            .unwrap();
            assert_eq!(uri2, "/ws?role=control&force=1");
            ws2.send(TungMessage::Text(r#"{"ev":"welcome","role":"control"}"#.into())).await.unwrap();
            ws2.send(TungMessage::Text(state_json([0, 0], [0, 0], false, None).into())).await.unwrap();
            let _ = ws2.next().await;
        });

        let mut cfg = ElectronicSuckerConfig::from_url(&format!("ws://{addr}/ws")).unwrap();
        cfg.reconnect_initial = Duration::from_millis(30);
        let adapter = ElectronicSuckerWsAdapter::spawn(cfg);
        let mut rx = adapter.state_watch();

        tokio::time::timeout(Duration::from_secs(2), rx.wait_for(|s| s.link == EndEffectorLinkState::Preempted))
            .await
            .unwrap()
            .unwrap();

        // Must remain at 1 connection — NO automatic reconnect storm!
        tokio::time::sleep(Duration::from_millis(120)).await;
        assert_eq!(conn_count.load(Ordering::SeqCst), 1);
        assert!(matches!(
            adapter.engage(EndEffectorZone::All, Some(0)).await,
            Err(EndEffectorError::Preempted)
        ));

        // Explicit takeover succeeds with &force=1
        adapter.takeover().await.unwrap();
        assert_eq!(conn_count.load(Ordering::SeqCst), 2);
        assert_eq!(adapter.state().link, EndEffectorLinkState::Ready);

        adapter.shutdown().await;
        server.abort();
    }

    #[tokio::test]
    async fn idless_invalid_json_error_fails_pending_immediately_without_hang() {
        let listener = TcpListener::bind("127.0.0.1:0").await.unwrap();
        let addr = listener.local_addr().unwrap();

        let server = tokio::spawn(async move {
            let (stream, _) = listener.accept().await.unwrap();
            let mut ws = tokio_tungstenite::accept_async(stream).await.unwrap();
            ws.send(TungMessage::Text(r#"{"ev":"welcome","role":"control"}"#.into())).await.unwrap();
            ws.send(TungMessage::Text(state_json([0, 0], [0, 0], false, None).into())).await.unwrap();
            if let Some(Ok(TungMessage::Text(_))) = ws.next().await {
                // Firmware omits "id" on invalid_json
                ws.send(TungMessage::Text(r#"{"err":"invalid_json"}"#.into())).await.unwrap();
            }
            let _ = ws.next().await;
        });

        let mut cfg = ElectronicSuckerConfig::from_url(&format!("ws://{addr}/ws")).unwrap();
        cfg.cmd_timeout = Duration::from_secs(5);
        let adapter = ElectronicSuckerWsAdapter::spawn(cfg);
        let mut rx = adapter.state_watch();
        tokio::time::timeout(Duration::from_secs(2), rx.wait_for(|s| s.link == EndEffectorLinkState::Ready))
            .await
            .unwrap()
            .unwrap();

        let start = tokio::time::Instant::now();
        let res = adapter.engage(EndEffectorZone::All, Some(0)).await;
        assert!(matches!(res, Err(EndEffectorError::Protocol(ref m)) if m.contains("invalid_json")));
        assert!(start.elapsed() < Duration::from_secs(1));

        adapter.shutdown().await;
        server.abort();
    }

    #[tokio::test]
    async fn oob_http_stop_fallback_works_when_ws_unavailable() {
        let listener = TcpListener::bind("127.0.0.1:0").await.unwrap();
        let addr = listener.local_addr().unwrap();
        let got_http_stop = Arc::new(AtomicBool::new(false));
        let got_http_stop_srv = got_http_stop.clone();

        let server = tokio::spawn(async move {
            loop {
                let Ok((mut stream, _)) = listener.accept().await else { break; };
                let flag = got_http_stop_srv.clone();
                tokio::spawn(async move {
                    let mut buf = [0u8; 512];
                    let n = stream.read(&mut buf).await.unwrap_or(0);
                    let req = String::from_utf8_lossy(&buf[..n]);
                    if req.starts_with("POST /api/v1/stop HTTP/1.1") {
                        flag.store(true, Ordering::SeqCst);
                        let _ = stream
                            .write_all(b"HTTP/1.1 200 OK\r\nContent-Type: application/json\r\nContent-Length: 13\r\n\r\n{\"ok\":\"stop\"}")
                            .await;
                    } else {
                        // Reject WS upgrade so adapter stays Disconnected
                        let _ = stream.write_all(b"HTTP/1.1 503 Service Unavailable\r\nContent-Length: 0\r\n\r\n").await;
                    }
                });
            }
        });

        let mut cfg = ElectronicSuckerConfig::from_url(&format!("ws://{addr}/ws")).unwrap();
        cfg.reconnect_initial = Duration::from_secs(10);
        let adapter = ElectronicSuckerWsAdapter::spawn(cfg);
        tokio::time::sleep(Duration::from_millis(80)).await;

        adapter.emergency_cut().await.unwrap();
        assert!(got_http_stop.load(Ordering::SeqCst));

        adapter.shutdown().await;
        server.abort();
    }

    #[tokio::test]
    async fn unintentional_drop_while_holding_uses_single_shot_force_reconnect() {
        let listener = TcpListener::bind("127.0.0.1:0").await.unwrap();
        let addr = listener.local_addr().unwrap();

        let server = tokio::spawn(async move {
            // Session 1: establish control, pump turns on, then drop TCP abruptly (no preempt event)
            let (s1, _) = listener.accept().await.unwrap();
            let mut uri1 = String::new();
            let mut ws1 = accept_hdr_async(s1, |req: &Request, resp: Response| {
                uri1 = req.uri().to_string();
                Ok(resp)
            })
            .await
            .unwrap();
            assert_eq!(uri1, "/ws?role=control");
            ws1.send(TungMessage::Text(r#"{"ev":"welcome","role":"control"}"#.into())).await.unwrap();
            ws1.send(TungMessage::Text(state_json([1, 1], [0, 0], false, None).into())).await.unwrap();
            tokio::time::sleep(Duration::from_millis(30)).await;
            drop(ws1);

            // Session 2: reconnect should pass &force=1 to bypass 14 s TCP keepalive zombie slot
            let (s2, _) = listener.accept().await.unwrap();
            let mut uri2 = String::new();
            let mut ws2 = accept_hdr_async(s2, |req: &Request, resp: Response| {
                uri2 = req.uri().to_string();
                Ok(resp)
            })
            .await
            .unwrap();
            assert_eq!(uri2, "/ws?role=control&force=1");
            ws2.send(TungMessage::Text(r#"{"ev":"welcome","role":"control"}"#.into())).await.unwrap();
            ws2.send(TungMessage::Text(state_json([1, 1], [0, 0], false, None).into())).await.unwrap();
            let _ = ws2.next().await;
        });

        let mut cfg = ElectronicSuckerConfig::from_url(&format!("ws://{addr}/ws")).unwrap();
        cfg.reconnect_initial = Duration::from_millis(30);
        let adapter = ElectronicSuckerWsAdapter::spawn(cfg);
        let mut rx = adapter.state_watch();

        // Wait for session 1 Ready -> Disconnected -> session 2 Ready
        tokio::time::timeout(Duration::from_secs(2), rx.wait_for(|s| s.link == EndEffectorLinkState::Ready))
            .await
            .unwrap()
            .unwrap();
        tokio::time::timeout(Duration::from_secs(2), rx.wait_for(|s| s.link == EndEffectorLinkState::Disconnected))
            .await
            .unwrap()
            .unwrap();
        tokio::time::timeout(Duration::from_secs(2), rx.wait_for(|s| s.link == EndEffectorLinkState::Ready))
            .await
            .unwrap()
            .unwrap();

        adapter.shutdown().await;
        server.abort();
    }

    #[tokio::test]
    async fn idle_wifi_drop_hitting_zombie_control_busy_self_heals_without_force() {
        let listener = TcpListener::bind("127.0.0.1:0").await.unwrap();
        let addr = listener.local_addr().unwrap();

        let server = tokio::spawn(async move {
            // Session 1: idle Ready, then drop TCP abruptly (simulates Wi-Fi blip)
            let (s1, _) = listener.accept().await.unwrap();
            let mut ws1 = tokio_tungstenite::accept_async(s1).await.unwrap();
            ws1.send(TungMessage::Text(r#"{"ev":"welcome","role":"control"}"#.into())).await.unwrap();
            ws1.send(TungMessage::Text(state_json([0, 0], [0, 0], false, None).into())).await.unwrap();
            tokio::time::sleep(Duration::from_millis(25)).await;
            drop(ws1);

            // Session 2: zombie TCP slot still held -> returns control_busy; MUST NOT pass force=1
            let (s2, _) = listener.accept().await.unwrap();
            let mut uri2 = String::new();
            let mut ws2 = accept_hdr_async(s2, |req: &Request, resp: Response| {
                uri2 = req.uri().to_string();
                Ok(resp)
            })
            .await
            .unwrap();
            assert_eq!(uri2, "/ws?role=control");
            ws2.send(TungMessage::Text(r#"{"err":"control_busy"}"#.into())).await.unwrap();
            let _ = ws2.close(None).await;

            // Session 3: zombie slot cleared -> automatic non-force retry self-heals to Ready!
            let (s3, _) = listener.accept().await.unwrap();
            let mut uri3 = String::new();
            let mut ws3 = accept_hdr_async(s3, |req: &Request, resp: Response| {
                uri3 = req.uri().to_string();
                Ok(resp)
            })
            .await
            .unwrap();
            assert_eq!(uri3, "/ws?role=control");
            ws3.send(TungMessage::Text(r#"{"ev":"welcome","role":"control"}"#.into())).await.unwrap();
            ws3.send(TungMessage::Text(state_json([0, 0], [0, 0], false, None).into())).await.unwrap();
            let _ = ws3.next().await;
        });

        let mut cfg = ElectronicSuckerConfig::from_url(&format!("ws://{addr}/ws")).unwrap();
        cfg.reconnect_initial = Duration::from_millis(25);
        cfg.busy_retry_interval = Duration::from_millis(40);
        let adapter = ElectronicSuckerWsAdapter::spawn(cfg);
        let mut rx = adapter.state_watch();

        tokio::time::timeout(Duration::from_secs(2), rx.wait_for(|s| s.link == EndEffectorLinkState::Ready))
            .await
            .unwrap()
            .unwrap();
        tokio::time::timeout(Duration::from_secs(2), rx.wait_for(|s| s.link == EndEffectorLinkState::ControlBusy))
            .await
            .unwrap()
            .unwrap();
        // Self-heals automatically without manual takeover()
        tokio::time::timeout(Duration::from_secs(2), rx.wait_for(|s| s.link == EndEffectorLinkState::Ready))
            .await
            .unwrap()
            .unwrap();

        adapter.shutdown().await;
        server.abort();
    }

    #[tokio::test]
    async fn holding_drop_preserves_force_token_across_connect_failure() {
        let listener = TcpListener::bind("127.0.0.1:0").await.unwrap();
        let addr = listener.local_addr().unwrap();

        let server = tokio::spawn(async move {
            // Session 1: holding active, then abrupt drop
            let (s1, _) = listener.accept().await.unwrap();
            let mut ws1 = tokio_tungstenite::accept_async(s1).await.unwrap();
            ws1.send(TungMessage::Text(r#"{"ev":"welcome","role":"control"}"#.into())).await.unwrap();
            ws1.send(TungMessage::Text(state_json([1, 1], [0, 0], false, None).into())).await.unwrap();
            tokio::time::sleep(Duration::from_millis(25)).await;
            drop(ws1);

            // Attempt 2: reject upgrade with HTTP 503 so connect_async fails (token MUST survive!)
            let (mut s2, _) = listener.accept().await.unwrap();
            let mut buf = [0u8; 512];
            let _ = s2.read(&mut buf).await;
            let _ = s2.write_all(b"HTTP/1.1 503 Service Unavailable\r\nContent-Length: 0\r\n\r\n").await;
            drop(s2);

            // Attempt 3: succeeds -> MUST STILL carry &force=1!
            let (s3, _) = listener.accept().await.unwrap();
            let mut uri3 = String::new();
            let mut ws3 = accept_hdr_async(s3, |req: &Request, resp: Response| {
                uri3 = req.uri().to_string();
                Ok(resp)
            })
            .await
            .unwrap();
            assert_eq!(uri3, "/ws?role=control&force=1");
            ws3.send(TungMessage::Text(r#"{"ev":"welcome","role":"control"}"#.into())).await.unwrap();
            ws3.send(TungMessage::Text(state_json([1, 1], [0, 0], false, None).into())).await.unwrap();
            let _ = ws3.next().await;
        });

        let mut cfg = ElectronicSuckerConfig::from_url(&format!("ws://{addr}/ws")).unwrap();
        cfg.reconnect_initial = Duration::from_millis(25);
        cfg.reclaim_force_ttl = Duration::from_secs(15);
        let adapter = ElectronicSuckerWsAdapter::spawn(cfg);
        let mut rx = adapter.state_watch();

        tokio::time::timeout(Duration::from_secs(2), rx.wait_for(|s| s.link == EndEffectorLinkState::Ready))
            .await
            .unwrap()
            .unwrap();
        tokio::time::timeout(Duration::from_secs(2), rx.wait_for(|s| s.link == EndEffectorLinkState::Disconnected))
            .await
            .unwrap()
            .unwrap();
        tokio::time::timeout(Duration::from_secs(2), rx.wait_for(|s| s.link == EndEffectorLinkState::Ready))
            .await
            .unwrap()
            .unwrap();

        adapter.shutdown().await;
        server.abort();
    }
}
