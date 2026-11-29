//! Maneuver — a scripted experiment protocol (flight-test sense): a flat,
//! timed sequence of control commands executed against the device while
//! fast telemetry records into a parquet file.
//!
//! The point is reproducibility and sim/hardware diffing: the same maneuver
//! file runs against `oxifoc-virtual` and against the real board, producing
//! A/B captures of the identical input profile. The parquet metadata embeds
//! the maneuver itself plus an **event log** where every command carries the
//! raw device `seq` of the last sample seen before send and after the ack —
//! analysis cuts epochs by `seq`, not by wall-clock guesswork.
//!
//! Guarantees:
//! - the terminal command (default `stop`) is sent on EVERY exit path of the
//!   timeline, including errors. (A killed process is covered by the device
//!   deadman/failsafe, not by this runner.)
//! - the timeline is validated (monotonic t, finite values) and checked
//!   against the device's stored current limits before anything is sent;
//!   `--force` bypasses the limits check only.
//!
//! File format (JSON):
//! ```json
//! {
//!   "name": "iq-step-2A",
//!   "description": "current-loop step response",
//!   "capture": { "fast_hz": 5000, "tail_s": 1.0 },
//!   "terminal": "stop",
//!   "timeline": [
//!     { "t": 0.5, "cmd": { "start": { "iq": 2.0 } } },
//!     { "t": 2.5, "cmd": { "start": { "iq": 0.0 } } }
//!   ]
//! }
//! ```

use crate::record::RecordSummary;
use std::time::{Duration, Instant};

use anyhow::{Context, Result, bail};
use oxifoc_core::types::diag::{DiagSummary, IsrWindow};
use oxifoc_core::types::{
    ConfigGroupId, ConfigSnapshot, ConfigValue, ControlMode, FastTelemetry, MotorStatus,
};
use oxifoc_host_lib::ops::json_text;
use oxifoc_host_lib::{HostCommand, HostRuntime, MotorResponseReceiver, motor_channel};
use serde::{Deserialize, Serialize};
use serde_json::{Value, json};

use crate::record::Capture;
use oxifoc_core::units::{amps, erad, erad_per_s, ohms, si, volts};

const SCHEDULE_TOLERANCE: Duration = Duration::from_millis(5);
const COMMAND_ACK_TIMEOUT: Duration = Duration::from_millis(200);

/// Keep consuming the bounded telemetry channel while a command is pending.
/// Blocking on the acknowledgement alone discards samples after ~200 ms at
/// 20 kHz. Never retry an excitation and silently stretch its timeline.
fn wait_motor_reply(
    cap: &mut Capture,
    fast_rx: &crossbeam_channel::Receiver<FastTelemetry>,
    reply: &mut MotorResponseReceiver,
    deadline: Instant,
) -> Result<MotorStatus> {
    loop {
        let now = Instant::now();
        if now >= deadline {
            bail!("motor acknowledgement missed the maneuver deadline");
        }
        match reply.try_recv() {
            Ok(status) => {
                // Drain only the samples already queued at acknowledgement,
                // so a continuously producing stream cannot delay Stop.
                for _ in 0..fast_rx.len() {
                    if let Ok(s) = fast_rx.try_recv() {
                        cap.samples.push(s);
                    }
                }
                return status;
            }
            Err(_) if reply.is_terminated() => bail!("backend dropped the motor response"),
            Err(_) => {}
        }
        let timeout = deadline
            .saturating_duration_since(now)
            .min(Duration::from_millis(1));
        match fast_rx.recv_timeout(timeout) {
            Ok(s) => cap.samples.push(s),
            Err(crossbeam_channel::RecvTimeoutError::Timeout) => {}
            Err(crossbeam_channel::RecvTimeoutError::Disconnected) => {
                bail!("telemetry channel disconnected while awaiting motor response");
            }
        }
    }
}

fn send_motor_captured(
    runtime: &HostRuntime,
    cap: &mut Capture,
    mode: ControlMode,
    deadline: Instant,
) -> Result<MotorStatus> {
    let (tx, mut reply) = motor_channel();
    runtime
        .cmd_tx
        .send(HostCommand::MotorAck(mode, tx))
        .context("send motor command")?;
    wait_motor_reply(cap, &runtime.fast_rx, &mut reply, deadline)
}

#[derive(Debug, Clone, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Maneuver {
    pub name: String,
    #[serde(default)]
    pub description: String,
    pub capture: CaptureCfg,
    /// Sent after the timeline + tail on every exit path.
    #[serde(default)]
    pub terminal: Terminal,
    pub timeline: Vec<Step>,
}

#[derive(Debug, Clone, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct CaptureCfg {
    pub fast_hz: u16,
    /// Seconds of capture after the last timeline command.
    #[serde(default)]
    pub tail_s: f64,
}

#[derive(Debug, Clone, Copy, Default, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum Terminal {
    #[default]
    Stop,
    Coast,
    Brake,
}

#[derive(Debug, Clone, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Step {
    /// Seconds from capture start.
    pub t: f64,
    pub cmd: Cmd,
}

/// One timeline command — the motor-facing subset of the CLI surface.
#[derive(Debug, Clone, Serialize, Deserialize)]
#[serde(rename_all = "snake_case", deny_unknown_fields)]
pub enum Cmd {
    Start {
        iq: f32,
        #[serde(default)]
        id: f32,
    },
    Velocity {
        rad_s: f32,
    },
    Throttle {
        fraction: f32,
    },
    Openloop {
        current: f32,
        #[serde(default)]
        velocity: f32,
        #[serde(default)]
        angle: f32,
        /// Runtime PI override recorded with the experiment; no flash write.
        /// None retains the current gains, as on the device control mode.
        #[serde(default)]
        pi_gains: Option<(f32, f32)>,
    },
    Voltage {
        #[serde(default)]
        vd: f32,
        #[serde(default)]
        vq: f32,
        #[serde(default)]
        angle: f32,
    },
    Stop {},
    Coast {},
    Brake {},
}

impl Cmd {
    fn to_mode(&self) -> ControlMode {
        match *self {
            Self::Start { iq, id } => ControlMode::CurrentControl {
                iq_target: amps(iq),
                id_target: amps(id),
            },
            Self::Velocity { rad_s } => ControlMode::VelocityControl {
                target_vel: erad_per_s(rad_s),
            },
            Self::Throttle { fraction } => ControlMode::Throttle { fraction },
            Self::Openloop {
                current,
                velocity,
                angle,
                pi_gains,
            } => ControlMode::OpenLoop {
                angle: erad(angle),
                current: amps(current),
                velocity: erad_per_s(velocity),
                pi_gains: pi_gains.map(|(kp, ki)| (ohms(kp), si(ki))),
            },
            Self::Voltage { vd, vq, angle } => ControlMode::DirectVoltage {
                vd: volts(vd),
                vq: volts(vq),
                angle: erad(angle),
            },
            Self::Stop {} => ControlMode::Stopped,
            Self::Coast {} => ControlMode::Coast,
            Self::Brake {} => ControlMode::Brake,
        }
    }

    /// Peak phase-ish current this command can demand, for the limits check
    /// (None = not expressible in amps, e.g. voltage/duty modes).
    fn current_demand(&self) -> Option<f32> {
        match *self {
            Self::Start { iq, id } => Some((iq * iq + id * id).sqrt()),
            Self::Openloop { current, .. } => Some(current.abs()),
            _ => None,
        }
    }
}

impl Terminal {
    fn to_mode(self) -> ControlMode {
        match self {
            Self::Stop => ControlMode::Stopped,
            Self::Coast => ControlMode::Coast,
            Self::Brake => ControlMode::Brake,
        }
    }
}

pub fn load(path: &str) -> Result<Maneuver> {
    let text = std::fs::read_to_string(path).with_context(|| format!("read {path}"))?;
    let m: Maneuver =
        serde_json::from_str(&text).with_context(|| format!("parse maneuver {path}"))?;
    validate(&m)?;
    Ok(m)
}

/// Offline (schema-level) validation: monotonic timeline, finite values.
pub fn validate(m: &Maneuver) -> Result<()> {
    Schedule::from_maneuver(m).map(|_| ())
}

struct Schedule {
    steps: Vec<Duration>,
    end: Duration,
}

impl Schedule {
    fn from_maneuver(m: &Maneuver) -> Result<Self> {
        if m.timeline.is_empty() {
            bail!("timeline is empty");
        }
        if m.capture.fast_hz == 0 {
            bail!("capture.fast_hz must be nonzero");
        }
        let tail =
            Duration::try_from_secs_f64(m.capture.tail_s).context("invalid capture.tail_s")?;
        let mut steps = Vec::with_capacity(m.timeline.len());
        let mut prev = 0.0f64;
        for (i, step) in m.timeline.iter().enumerate() {
            let offset = Duration::try_from_secs_f64(step.t)
                .with_context(|| format!("step {i}: invalid t"))?;
            if step.t < prev {
                bail!(
                    "step {i}: t={} goes backwards (previous {prev}) — the timeline must be sorted",
                    step.t
                );
            }
            prev = step.t;
            steps.push(offset);
            let mode = step.cmd.to_mode();
            if !mode.is_finite() {
                bail!("step {i}: invalid command payload");
            }
        }
        let last = steps.last().copied().context("timeline is empty")?;
        let end = last
            .checked_add(tail)
            .context("capture duration overflows")?;
        let horizon = end
            .checked_add(COMMAND_ACK_TIMEOUT.max(SCHEDULE_TOLERANCE))
            .context("maneuver deadlines overflow")?;
        Instant::now()
            .checked_add(horizon)
            .context("maneuver deadlines out of range")?;
        Ok(Self { steps, end })
    }
}

/// Online check against the current limit actually applied by the controller.
fn check_limits(runtime: &HostRuntime, m: &Maneuver) -> Result<()> {
    let snapshot =
        oxifoc_host_lib::ops::config::read_group(&runtime.cmd_tx, ConfigGroupId::CurrentLimits)?;
    check_effective_limits(&snapshot, m)
}

fn check_effective_limits(snapshot: &ConfigSnapshot, m: &Maneuver) -> Result<()> {
    let Some(ConfigValue::CurrentLimits(limits)) = &snapshot.effective else {
        bail!("controller did not report effective current limits");
    };
    let max_iq = limits.max_iq.map_or(0.0, |a| a.value);
    if !snapshot.valid || !max_iq.is_finite() || max_iq <= 0.0 {
        bail!("controller reported invalid effective current limits");
    }
    for (i, step) in m.timeline.iter().enumerate() {
        if let Some(demand) = step.cmd.current_demand()
            && demand > max_iq
        {
            bail!(
                "step {i} demands {demand:.1} A > device max_iq {max_iq:.1} A \
                 (config set current-limits, or --force to let the device clamp)"
            );
        }
    }
    Ok(())
}

/// One executed timeline event, embedded into the parquet metadata
/// (`oxifoc.events`) — `seq_before`/`seq_after_ack` are the raw device seq
/// anchors for epoch cutting.
#[derive(Serialize)]
pub struct EventRecord {
    pub i: usize,
    pub cmd: Value,
    pub t_planned: f64,
    /// Host time of send, seconds since capture start.
    pub t_sent: f64,
    /// Host time the device ack arrived.
    pub t_acked: f64,
    /// seq of the last telemetry sample seen before the command was sent.
    pub seq_before: Option<u32>,
    /// seq of the last sample seen right after the ack.
    pub seq_after_ack: Option<u32>,
    pub ok: bool,
    pub response: String,
}

#[derive(Serialize)]
pub struct ManeuverSummary {
    pub maneuver: String,
    pub events: Vec<EventRecord>,
    pub terminal_ok: bool,
    pub record: RecordSummary,
    /// Failed stages (`execution`, `terminal`, `terminal_capture`,
    /// `stream_stop`, `capture`) with their messages; empty on success.
    pub errors: serde_json::Map<String, Value>,
    /// The controller's `req/diag` during the run (empty when the device
    /// does not serve it).
    pub diag: DiagRecord,
}

/// `req/diag` around a maneuver: the totals before and after, and every
/// one-second ISR window completed during it.
#[derive(Debug, Default, Serialize)]
pub struct DiagRecord {
    pub before: Option<DiagSummary>,
    pub after: Option<DiagSummary>,
    pub windows: Vec<IsrWindow>,
}

/// Polls `req/diag` ISR windows in the background (2.5 Hz, each window
/// once) until stopped, over the run's own connection: timing needs no
/// debug probe attached during motion.
struct DiagPoller {
    stop: std::sync::Arc<std::sync::atomic::AtomicBool>,
    thread: std::thread::JoinHandle<Vec<IsrWindow>>,
}

impl DiagPoller {
    fn start(runtime: &HostRuntime) -> Self {
        use std::sync::atomic::{AtomicBool, Ordering};
        let stop = std::sync::Arc::new(AtomicBool::new(false));
        let cmd = runtime.cmd_tx.clone();
        let flag = stop.clone();
        let thread = std::thread::spawn(move || {
            let mut windows: Vec<IsrWindow> = Vec::new();
            while !flag.load(Ordering::Relaxed) {
                if let Ok(Some(window)) = oxifoc_host_lib::ops::diag::isr_window(&cmd)
                    && windows.last().is_none_or(|w| w.window != window.window)
                {
                    windows.push(window);
                }
                std::thread::sleep(Duration::from_millis(400));
            }
            windows
        });
        Self { stop, thread }
    }

    fn finish(self) -> Vec<IsrWindow> {
        self.stop.store(true, std::sync::atomic::Ordering::Relaxed);
        self.thread.join().unwrap_or_default()
    }
}

pub fn run(
    runtime: &HostRuntime,
    m: &Maneuver,
    out_path: &str,
    force: bool,
    config_snapshot: Value,
) -> Result<ManeuverSummary> {
    let schedule = Schedule::from_maneuver(m)?;
    if !force {
        check_limits(runtime, m)?;
    }

    let diag_before = oxifoc_host_lib::ops::diag::summary(&runtime.cmd_tx).ok();
    let poller = DiagPoller::start(runtime);
    let mut cap = Capture::start(runtime, m.capture.fast_hz)?;
    let t0 = cap.started;

    // Execute the timeline; the closure form keeps every error path flowing
    // into the terminal command below.
    let mut events: Vec<EventRecord> = Vec::new();
    let exec: Result<()> = (|| {
        for (i, (step, offset)) in m.timeline.iter().zip(&schedule.steps).enumerate() {
            let event_at = t0
                .checked_add(*offset)
                .context("step deadline out of range")?;
            cap.drain_until(runtime, event_at)?;
            if Instant::now().saturating_duration_since(event_at) > SCHEDULE_TOLERANCE {
                bail!("step {i}: maneuver is behind schedule; refusing a late command");
            }

            let seq_before = cap.last_seq();
            let t_sent = t0.elapsed().as_secs_f64();
            let next_slot = schedule
                .steps
                .get(i + 1)
                .map(|offset| {
                    t0.checked_add(*offset + SCHEDULE_TOLERANCE)
                        .context("next step deadline out of range")
                })
                .transpose()?;
            let ack_deadline = event_at
                .checked_add(COMMAND_ACK_TIMEOUT)
                .context("command ACK deadline out of range")?;
            let deadline = ack_deadline.min(next_slot.unwrap_or(ack_deadline));
            let res = send_motor_captured(runtime, &mut cap, step.cmd.to_mode(), deadline);
            let t_acked = t0.elapsed().as_secs_f64();
            // A couple of frames may have queued during the ack round-trip;
            // pull them in so seq_after_ack is fresh.
            for _ in 0..runtime.fast_rx.len() {
                if let Ok(s) = runtime.fast_rx.try_recv() {
                    cap.samples.push(s);
                }
            }
            let seq_after_ack = cap.last_seq();

            let (ok, response) = match &res {
                Ok(status) => (true, format!("{status:?}")),
                Err(e) => (false, format!("{e:#}")),
            };
            events.push(EventRecord {
                i,
                cmd: serde_json::to_value(&step.cmd)?,
                t_planned: step.t,
                t_sent,
                t_acked,
                seq_before,
                seq_after_ack,
                ok,
                response,
            });
            res.map(|_| ())
                .with_context(|| format!("step {i} ({}) failed", json_text(&step.cmd)))?;
        }
        // Tail capture after the last command.
        let tail_end = t0
            .checked_add(schedule.end)
            .context("capture deadline out of range")?;
        cap.drain_until(runtime, tail_end)?;
        Ok(())
    })();

    // Terminal command on EVERY path; capture a short grace window so the
    // stop itself lands in the file.
    let terminal_res = send_motor_captured(
        runtime,
        &mut cap,
        m.terminal.to_mode(),
        Instant::now() + Duration::from_secs(2),
    );
    let grace = cap.drain_until(runtime, Instant::now() + Duration::from_millis(200));
    let stream_stopped = cap.stop(runtime);
    let diag = DiagRecord {
        before: diag_before,
        windows: poller.finish(),
        after: oxifoc_host_lib::ops::diag::summary(&runtime.cmd_tx).ok(),
    };
    // If the terminal response was lost under stream load, retry a safety
    // stop after quiescing telemetry. Keep the original failure in the file.
    let terminal_res = terminal_res.map_err(|error| {
        let recovery = crate::send_emergency_stop(runtime);
        error.context(format!(
            "terminal failed; emergency stop after stream shutdown: {recovery:?}"
        ))
    });

    finish_run(
        &cap,
        m,
        out_path,
        &config_snapshot,
        events,
        diag,
        [
            ("execution", exec),
            ("terminal", terminal_res.map(|_| ())),
            ("terminal_capture", grace),
            ("stream_stop", stream_stopped),
        ],
    )
}

/// Save evidence before reporting operational failures, including failures
/// after the timeline. A failed terminal command must not discard the capture.
/// Once the file is written the summary is returned with the failed stages in
/// `errors`; the caller reports it and then fails.
fn finish_run(
    cap: &Capture,
    m: &Maneuver,
    out_path: &str,
    config_snapshot: &Value,
    events: Vec<EventRecord>,
    diag: DiagRecord,
    outcomes: [(&str, Result<()>); 4],
) -> Result<ManeuverSummary> {
    let terminal_ok = outcomes[1].1.is_ok();
    let mut errors: serde_json::Map<String, Value> = outcomes
        .into_iter()
        .filter_map(|(stage, result)| {
            result
                .err()
                .map(|e| (stage.to_string(), json!(format!("{e:#}"))))
        })
        .collect();
    let extra_meta = vec![
        (
            "oxifoc.maneuver".to_string(),
            serde_json::to_string(m).unwrap_or_default(),
        ),
        (
            "oxifoc.events".to_string(),
            serde_json::to_string(&events).unwrap_or_default(),
        ),
        (
            "oxifoc.maneuver_errors".to_string(),
            json!(errors).to_string(),
        ),
        (
            "oxifoc.diag".to_string(),
            serde_json::to_string(&diag).unwrap_or_default(),
        ),
    ];
    let (record, stream) = cap
        .finish_checked(out_path, config_snapshot, &extra_meta)
        .with_context(|| {
            format!("save maneuver capture to {out_path}; operational errors: {errors:?}")
        })?;
    if let Err(error) = stream {
        errors.insert("capture".to_string(), json!(format!("{error:#}")));
    }

    Ok(ManeuverSummary {
        maneuver: m.name.clone(),
        events,
        terminal_ok,
        record,
        errors,
        diag,
    })
}

pub fn summary_json(s: &ManeuverSummary) -> Value {
    json!({
        "maneuver": s.maneuver,
        "events": s.events,
        "terminal_ok": s.terminal_ok,
        "record": s.record,
        "errors": s.errors,
        "diag": s.diag,
    })
}

#[cfg(test)]
mod tests {
    use super::*;
    use oxifoc_core::storage::CurrentLimitsConfig;
    use oxifoc_core::units::amps;
    use parquet::file::reader::{FileReader, SerializedFileReader};
    use std::num::NonZeroU32;

    #[test]
    fn schedule_rejects_unrepresentable_time_before_execution() {
        let mut m = serde_json::from_value::<Maneuver>(json!({
            "name": "time", "capture": {"fast_hz": 15000, "tail_s": 1e100},
            "timeline": [{"t": 0.3, "cmd": {"start": {"iq": 1}}}]
        }))
        .unwrap();
        assert!(validate(&m).unwrap_err().to_string().contains("tail_s"));
        m.capture.tail_s = 0.0;
        m.timeline[0].t = 1e100;
        assert!(validate(&m).unwrap_err().to_string().contains("invalid t"));
        m.timeline[0].t = 1e19;
        assert!(validate(&m).is_err());
    }

    #[test]
    fn current_preflight_checks_resolved_auto_limit() {
        let m = serde_json::from_value::<Maneuver>(json!({
            "name": "limit", "capture": {"fast_hz": 15000},
            "timeline": [{"t": 0.3, "cmd": {"start": {"iq": 4}}}]
        }))
        .unwrap();
        let mut snapshot = ConfigSnapshot {
            effective: Some(ConfigValue::CurrentLimits(CurrentLimitsConfig {
                max_iq: Some(amps(3.0)),
                ..CurrentLimitsConfig::AUTO
            })),
            default: None,
            boot_epoch: 0,
            group: ConfigGroupId::CurrentLimits,
            revision: 0,
            persisted: true,
            valid: true,
            value: Some(ConfigValue::CurrentLimits(CurrentLimitsConfig::AUTO)),
        };
        assert!(
            check_effective_limits(&snapshot, &m)
                .unwrap_err()
                .to_string()
                .contains("3.0 A")
        );
        snapshot.effective = None;
        assert!(check_effective_limits(&snapshot, &m).is_err());
    }

    fn test_capture() -> Capture {
        Capture {
            raw_telemetry: None,
            raw_session: None,
            board_calibration: ConfigSnapshot {
                effective: None,
                default: None,
                boot_epoch: 0,
                group: ConfigGroupId::BoardCalibration,
                revision: 0,
                persisted: false,
                valid: false,
                value: None,
            },
            hw: None,
            control_timing: oxifoc_core::types::ControlTiming::from_hz(20_000),
            fast_hz_requested: 20_000,
            fast_hz_actual: 20_000,
            decimation_m: Some(NonZeroU32::MIN),
            samples: Vec::new(),
            started: Instant::now(),
            enrich: None,
        }
    }

    #[test]
    fn pending_command_drains_telemetry_beyond_channel_capacity() {
        let mut cap = test_capture();
        let (fast_tx, fast_rx) = crossbeam_channel::bounded(4);
        let (reply_tx, mut reply_rx) = motor_channel();
        let producer = std::thread::spawn(move || {
            for seq in 0..2000 {
                fast_tx
                    .send(FastTelemetry {
                        seq,
                        ..Default::default()
                    })
                    .unwrap();
            }
            reply_tx.send(Ok(MotorStatus::default())).unwrap();
            fast_tx
        });
        wait_motor_reply(
            &mut cap,
            &fast_rx,
            &mut reply_rx,
            Instant::now() + Duration::from_secs(5),
        )
        .unwrap();
        let _fast_tx = producer.join().unwrap();
        assert_eq!(cap.samples.len(), 2000);
        assert!(
            cap.samples
                .iter()
                .enumerate()
                .all(|(i, s)| usize::from(s.seq) == i)
        );
    }

    #[test]
    fn missing_command_response_exits_at_deadline_and_keeps_samples() {
        let mut cap = test_capture();
        let (fast_tx, fast_rx) = crossbeam_channel::bounded(4);
        fast_tx.send(FastTelemetry::default()).unwrap();
        let (_reply_tx, mut reply_rx) = motor_channel();
        let error = wait_motor_reply(
            &mut cap,
            &fast_rx,
            &mut reply_rx,
            Instant::now() + Duration::from_millis(10),
        )
        .unwrap_err();
        assert!(error.to_string().contains("deadline"));
        assert_eq!(cap.samples.len(), 1);
    }

    #[test]
    fn failed_maneuver_preserves_capture_and_all_failure_stages() {
        let m = Maneuver {
            name: "failed-capture".to_string(),
            description: String::new(),
            capture: CaptureCfg {
                fast_hz: 20_000,
                tail_s: 0.0,
            },
            terminal: Terminal::Stop,
            timeline: vec![Step {
                t: 0.0,
                cmd: Cmd::Stop {},
            }],
        };
        let mut cap = test_capture();
        cap.samples.push(FastTelemetry::default());
        let nonce = std::time::SystemTime::now()
            .duration_since(std::time::UNIX_EPOCH)
            .unwrap()
            .as_nanos();
        let path = std::env::temp_dir().join(format!(
            "failed-maneuver-{}-{nonce}.parquet",
            std::process::id()
        ));
        let summary = finish_run(
            &cap,
            &m,
            path.to_str().unwrap(),
            &json!({}),
            Vec::new(),
            DiagRecord::default(),
            [
                ("execution", Err(anyhow::anyhow!("command rejected"))),
                ("terminal", Err(anyhow::anyhow!("stop timeout"))),
                ("terminal_capture", Ok(())),
                ("stream_stop", Err(anyhow::anyhow!("link disconnected"))),
            ],
        )
        .expect("a written capture returns its summary with the failed stages");
        assert!(!summary.terminal_ok);
        let report = summary_json(&summary);
        assert_eq!(report["errors"]["execution"], "command rejected");
        assert_eq!(report["errors"]["terminal"], "stop timeout");
        assert_eq!(report["errors"]["stream_stop"], "link disconnected");
        assert!(report["errors"].get("terminal_capture").is_none());
        assert_eq!(report["record"]["rows"], 1);
        let reader = SerializedFileReader::new(std::fs::File::open(&path).unwrap()).unwrap();
        assert_eq!(reader.metadata().file_metadata().num_rows(), 1);
        let meta = reader
            .metadata()
            .file_metadata()
            .key_value_metadata()
            .unwrap();
        let errors: Value = serde_json::from_str(
            meta.iter()
                .find(|kv| kv.key == "oxifoc.maneuver_errors")
                .unwrap()
                .value
                .as_deref()
                .unwrap(),
        )
        .unwrap();
        assert_eq!(errors["execution"], "command rejected");
        assert_eq!(errors["terminal"], "stop timeout");
        assert_eq!(errors["stream_stop"], "link disconnected");
        assert!(errors.get("terminal_capture").is_none());
        drop(reader);
        std::fs::remove_file(path).unwrap();
    }

    #[test]
    fn openloop_pi_override_is_optional_and_preserved_in_the_device_command() {
        let old: Cmd = serde_json::from_str(r#"{"openloop":{"current":0.6}}"#).unwrap();
        assert!(matches!(
            old.to_mode(),
            ControlMode::OpenLoop { pi_gains: None, .. }
        ));
        let explicit: Cmd = serde_json::from_str(
            r#"{"openloop":{"current":0.6,"angle":0.0,"pi_gains":[0.01,10.0]}}"#,
        )
        .unwrap();
        let ControlMode::OpenLoop {
            current, pi_gains, ..
        } = explicit.to_mode()
        else {
            panic!("wrong control mode");
        };
        assert_eq!(current.value, 0.6);
        assert_eq!(pi_gains, Some((ohms(0.01), si(10.0))));
        let invalid = Cmd::Openloop {
            current: 0.6,
            velocity: 0.0,
            angle: 0.0,
            pi_gains: Some((f32::NAN, 10.0)),
        };
        assert!(!invalid.to_mode().is_finite());
    }
}
