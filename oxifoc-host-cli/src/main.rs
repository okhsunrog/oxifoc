//! Oxifoc host CLI — scriptable control, diagnostics and telemetry capture.
//!
//! Designed to be equally usable by a human and by an AI agent driving the
//! bench: every command has a `--json` mode with a stable machine-readable
//! envelope (one JSON document on stdout, nonzero exit on failure), config
//! is fully readable/writable field-by-field, and `record` captures fast
//! telemetry into parquet files with full provenance metadata.

mod bridge_ota;
mod detect;
mod diag;
mod maneuver;
mod pairing;
mod recording;
mod swd_flash;
mod swd_probe;
mod watch;

use oxifoc_core::types::MotorStatus;
use oxifoc_host_cli::{config_cli, record};
use oxifoc_host_lib::ops::config::{ImportStep, group_name, plan_import, run_import};
use std::path::PathBuf;
use std::sync::atomic::Ordering;
use std::time::Duration;

use anyhow::{Context, Result, bail};
use clap::{Parser, Subcommand, ValueEnum};
use oxifoc_core::types::{ConfigGroupId, ControlMode, FaultCategory, FaultClearTarget};
use oxifoc_core::units::{self, amps, erad, erad_per_s, volts};
use oxifoc_host_lib::{
    HostCommand, HostConfig, HostRuntime, TransportType, init_tracing, list_probes,
    list_serial_ports, motor_channel, start_host,
};
use serde_json::json;

/// Send a motor command and wait for the device's acknowledgement — the
/// process must exit nonzero when the command never reached the device.
pub(crate) fn send_motor_acked(runtime: &HostRuntime, mode: ControlMode) -> Result<MotorStatus> {
    // A fresh attempt is safe only when the backend proves the frame was not sent.
    let mut last: Option<anyhow::Error> = None;
    for attempt in 1..=3u32 {
        let (tx, rx) = motor_channel();
        runtime
            .cmd_tx
            .send(HostCommand::MotorAck(mode, tx))
            .context("send motor command")?;
        match rx
            .blocking_recv()
            .context("backend dropped the motor command")?
        {
            Ok(status) => return Ok(status),
            Err(e)
                if !matches!(
                    e.downcast_ref::<oxifoc_host_lib::MotorCommandError>(),
                    Some(oxifoc_host_lib::MotorCommandError::NotSent(_))
                ) =>
            {
                return Err(e);
            }
            Err(e) => {
                eprintln!("motor ack attempt {attempt} failed (retrying): {e:?}");
                last = Some(e);
            }
        }
    }
    Err(last.unwrap()).context("motor command not acknowledged by the device (3 attempts)")
}

fn send_emergency_stop(runtime: &HostRuntime) -> Result<MotorStatus> {
    let mut last: Option<anyhow::Error> = None;
    for attempt in 1..=3u32 {
        let (tx, rx) = motor_channel();
        runtime
            .cmd_tx
            .send(HostCommand::EmergencyStop(tx))
            .context("send emergency stop")?;
        match rx
            .blocking_recv()
            .context("backend dropped the emergency stop")?
        {
            Ok(status) => return Ok(status),
            Err(error) => {
                eprintln!("emergency-stop ack attempt {attempt} failed (retrying): {error:?}");
                last = Some(error);
            }
        }
    }
    Err(last.unwrap()).context("emergency stop not acknowledged by the device (3 attempts)")
}

/// Print a command result: one JSON document in `--json` mode, the human
/// line otherwise.
pub(crate) fn emit(json_mode: bool, value: serde_json::Value, human: String) {
    if json_mode {
        println!("{value:#}");
    } else {
        println!("{human}");
    }
}

#[derive(Debug, Clone, Copy, ValueEnum)]
enum Transport {
    Serial,
    /// Espressif USB Serial/JTAG; auto-selects the port when exactly one is present.
    UsbSerialJtag,
    Tcp,
    Udp,
    Usb,
    /// BLE (NUS framing); the device is selected by a pre-connect scan —
    /// narrow it with --ble-name when more than one is in range
    Ble,
}

#[derive(Debug, clap::Subcommand)]
enum MeasurementAction {
    /// Read the current device boot/session identity.
    Inspect,
    /// Read a retained operation outcome without starting a measurement.
    Status {
        boot: u64,
        session: u32,
        sequence: u32,
    },
    /// Request cancellation of this operation only; inspect status until terminal.
    Cancel {
        boot: u64,
        session: u32,
        sequence: u32,
    },
}

#[derive(Debug, Clone, Copy, ValueEnum)]
enum DetectStep {
    /// Run R, L, flux and Hall using a motor-class profile
    All,
    /// Measure phase-to-neutral resistance
    Resistance,
    /// Measure d/q inductance (HFI with pulse fallback; needs R)
    Inductance,
    /// Measure flux linkage (needs R, L, pole pairs)
    Flux,
    /// Calibrate Hall sensors
    Hall,
    /// Measure current-sensor zero offsets
    Offsets,
    /// Compare undriven, per-phase-50 and all-phases-50 measurements
    OffsetsCompare,
}

#[derive(Debug, Clone, Copy, ValueEnum)]
enum OffsetMethodArg {
    Undriven,
    PerPhase,
    AllPhases,
}

impl From<OffsetMethodArg> for oxifoc_core::types::CurrentOffsetMethod {
    fn from(value: OffsetMethodArg) -> Self {
        match value {
            OffsetMethodArg::Undriven => Self::Undriven,
            OffsetMethodArg::PerPhase => Self::PerPhase50,
            OffsetMethodArg::AllPhases => Self::AllPhases50,
        }
    }
}

#[derive(Debug, Clone, Copy, ValueEnum)]
enum FaultCategoryArg {
    OverCurrent,
    OverVoltage,
    UnderVoltage,
    OverTemp,
    DriverFault,
    HallError,
    Stall,
    CalibrationFault,
    CommTimeout,
    Derating,
    ConfigCorrupt,
    ObserverNonFinite,
}

impl From<FaultCategoryArg> for FaultCategory {
    fn from(v: FaultCategoryArg) -> Self {
        match v {
            FaultCategoryArg::OverCurrent => Self::OverCurrent,
            FaultCategoryArg::OverVoltage => Self::OverVoltage,
            FaultCategoryArg::UnderVoltage => Self::UnderVoltage,
            FaultCategoryArg::OverTemp => Self::OverTemp,
            FaultCategoryArg::DriverFault => Self::DriverFault,
            FaultCategoryArg::HallError => Self::HallError,
            FaultCategoryArg::Stall => Self::Stall,
            FaultCategoryArg::CalibrationFault => Self::CalibrationFault,
            FaultCategoryArg::CommTimeout => Self::CommTimeout,
            FaultCategoryArg::Derating => Self::Derating,
            FaultCategoryArg::ConfigCorrupt => Self::ConfigCorrupt,
            FaultCategoryArg::ObserverNonFinite => Self::ObserverNonFinite,
        }
    }
}

#[derive(Parser)]
#[command(
    name = "oxifoc-host-cli",
    about = "CLI over the Oxifoc host backend — control, config, diagnostics, telemetry capture",
    version
)]
struct Cli {
    #[arg(
        long,
        default_value_t = 3,
        value_parser = clap::value_parser!(u64).range(0..=30),
        help = "Seconds to wait for the device handshake before proceeding"
    )]
    wait_secs: u64,

    /// Machine-readable output: one JSON document on stdout per command
    #[arg(long, global = true)]
    json: bool,

    /// Transport type. If not specified, uses config file.
    #[arg(short, long, value_enum)]
    transport: Option<Transport>,
    /// Record native velocity-loop observations alongside Ergot Packed28.
    #[arg(long, global = true)]
    velocity_debug: bool,

    /// Serial port path (e.g., /dev/ttyACM0). Required for serial transport if not in config.
    #[arg(long)]
    serial_path: Option<String>,

    /// The bridge whose services to use, as NET.NODE (e.g. 3.86), when
    /// several are reachable. Default: the bridge this host is linked to.
    #[arg(long, global = true, value_parser = parse_bridge)]
    bridge: Option<(u16, u8)>,

    /// Serial baud rate (overrides config file; default: config value, else 921600)
    #[arg(long)]
    baud: Option<u32>,

    /// BLE device name (substring of the advertised name or device id) used
    /// to pick the peripheral for --transport ble. With no filter, a single
    /// named device in range is accepted; anything ambiguous is refused.
    #[arg(long)]
    ble_name: Option<String>,

    /// Connect to this BLE address directly, without a pre-connect scan.
    #[arg(long, conflicts_with = "ble_name")]
    ble_address: Option<String>,

    /// Path to the running firmware ELF (with `.defmt`), used to decode the
    /// device log frames forwarded over Ergot. No built-in default; may also
    /// come from the `elf` key in oxifoc-host.toml (cwd) — mind which board
    /// that names.
    #[arg(long)]
    elf: Option<String>,

    /// TCP host (for TCP transport, default: 127.0.0.1)
    #[arg(long)]
    tcp_host: Option<String>,

    /// TCP port (for TCP transport, default: 2025)
    #[arg(long)]
    tcp_port: Option<u16>,

    /// UDP host (for UDP transport, default: 127.0.0.1)
    #[arg(long)]
    udp_host: Option<String>,

    /// UDP port (for UDP transport, default: 2025)
    #[arg(long)]
    udp_port: Option<u16>,

    #[command(subcommand)]
    command: Command,
}

#[derive(Subcommand)]
enum Command {
    /// Inspect or cancel a session-scoped measurement (IDs are printed at start).
    Measurement {
        #[command(subcommand)]
        action: MeasurementAction,
    },
    /// List available devices (serial ports and debug probes)
    List,
    /// Show device hardware info from the handshake
    Info,
    /// One system-health snapshot (mode, state, vbus, temps, faults, source)
    Status,
    /// BLE pairing windows and bonds on the bridge
    Pairing {
        #[command(subcommand)]
        action: pairing::PairingAction,
    },
    /// Controller diagnostics: ISR timing, totals since boot, reset cause
    Diag {
        #[command(subcommand)]
        action: diag::DiagAction,
    },
    /// Inspect or update the C5 bridge firmware over Ergot
    Ota {
        #[command(subcommand)]
        action: bridge_ota::OtaCommand,
    },
    /// Program the controller from the bridge over its SWD pins: the image
    /// goes to the bridge, which erases, writes, verifies and resets the
    /// controller itself. Stop the motor first: the controller is reset.
    SwdFlash {
        /// Controller ELF; its loadable flash contents are programmed
        elf: PathBuf,
    },
    /// Switch the bridge's Wi-Fi station on or off (kept across restarts),
    /// or show its state. Off frees the radio for BLE
    BridgeWifi {
        #[arg(value_parser = ["status", "on", "off"])]
        action: String,
    },
    /// Arm or disarm the bridge’s wireless SWD probe over USB
    SwdProbe {
        #[command(subcommand)]
        action: swd_probe::ProbeAction,
    },
    /// Record fast telemetry in the bridge's memory and fetch it later
    Recording {
        #[command(subcommand)]
        action: recording::RecordingAction,
    },
    /// Query active faults; --clear / --clear-category to clear
    Faults {
        #[arg(long, help = "Clear all faults")]
        clear: bool,
        #[arg(long, value_enum, help = "Clear one fault category")]
        clear_category: Option<FaultCategoryArg>,
        #[arg(
            long,
            help = "Watch the fault topic: print a snapshot on every change \
                    (device pushes on raise/refine/clear)"
        )]
        watch: bool,
        #[arg(
            long,
            default_value_t = 0,
            help = "Stop watching after this many seconds (0 = until Ctrl-C)"
        )]
        seconds: u64,
        #[arg(
            long,
            help = "Faults raised since boot: count, first and last episode per category"
        )]
        history: bool,
    },
    /// Start the motor in current (torque) control
    Start {
        #[arg(
            short,
            long,
            default_value_t = 1.0,
            allow_hyphen_values = true,
            help = "Target q-axis current in Amps (sign = direction)"
        )]
        iq: f32,
        #[arg(
            long,
            default_value_t = 0.0,
            allow_hyphen_values = true,
            help = "Target d-axis current in Amps (field weakening)"
        )]
        id: f32,
    },
    /// Request a signed fraction of the available drive or brake current
    Throttle {
        #[arg(allow_hyphen_values = true, help = "Fraction in -1..=1")]
        fraction: f32,
    },
    /// Stop the motor (PWM off)
    Stop,
    /// Coast — all FETs off, motor spins freely
    Coast,
    /// Engage the parking brake (short the windings; near-standstill only)
    Brake,
    /// Immediately float the bridge and latch re-arm until a safe command
    EmergencyStop,
    /// Run velocity control at the given electrical rad/s (sign = direction)
    Velocity {
        #[arg(allow_hyphen_values = true, help = "Target velocity, electrical rad/s")]
        rad_s: f32,
    },
    /// Open-loop drive at a commanded angle/velocity (no sensor feedback)
    Openloop {
        #[arg(long, default_value_t = 1.0, help = "Current magnitude (A)")]
        current: f32,
        #[arg(
            long,
            default_value_t = 0.0,
            allow_hyphen_values = true,
            help = "Electrical velocity (rad/s); 0 = lock rotor at --angle"
        )]
        velocity: f32,
        #[arg(long, default_value_t = 0.0, help = "Initial electrical angle (rad)")]
        angle: f32,
    },
    /// Direct dq voltage, no PI (measurement/bringup; no current regulation!)
    Voltage {
        #[arg(
            long,
            default_value_t = 0.0,
            allow_hyphen_values = true,
            help = "d-axis voltage (V)"
        )]
        vd: f32,
        #[arg(
            long,
            default_value_t = 0.0,
            allow_hyphen_values = true,
            help = "q-axis voltage (V)"
        )]
        vq: f32,
        #[arg(long, default_value_t = 0.0, help = "Electrical angle (rad)")]
        angle: f32,
    },
    /// Select the angle source for commutation
    Source {
        #[arg(value_enum)]
        source: SourceArg,
        #[arg(
            long,
            default_value_t = 150.0,
            help = "Crossover velocity for blended sources (electrical rad/s)"
        )]
        switch_vel: f32,
        #[arg(
            long,
            default_value_t = 2.0,
            help = "Drive-voltage threshold for hfi-observer-volts (V, ≈5% of vbus)"
        )]
        toggle_v: f32,
    },
    /// Monitor telemetry for a duration (JSONL per sample with --json)
    Monitor {
        #[arg(
            short,
            long,
            default_value_t = 10,
            help = "How long to stream telemetry (seconds)"
        )]
        seconds: u64,
        #[arg(
            long,
            default_value_t = 1000,
            help = "Fast telemetry rate in Hz (0 = disabled)"
        )]
        fast_hz: u16,
    },
    /// Record fast telemetry into a parquet file (with provenance metadata)
    Record {
        #[arg(short, long, help = "Output parquet file path")]
        out: String,
        #[arg(
            short,
            long,
            default_value_t = 10.0,
            help = "Capture duration (seconds)"
        )]
        seconds: f64,
        #[arg(long, default_value_t = 5000, help = "Fast telemetry rate (Hz)")]
        fast_hz: u16,
        #[arg(
            long,
            help = "Exit 0 even when frames were dropped (default: gaps fail the capture)"
        )]
        allow_gaps: bool,
    },
    /// Run or validate a scripted experiment (timed commands + capture)
    Maneuver {
        #[command(subcommand)]
        action: ManeuverAction,
    },
    /// Device configuration operations
    Config {
        #[command(subcommand)]
        action: ConfigAction,
    },
    /// Run a motor-detection step (effectively-once: retried under a stable id,
    /// the device dedups so the measurement runs at most once)
    Detect {
        #[arg(value_enum)]
        step: DetectStep,
        #[arg(long, value_parser = clap::builder::PossibleValuesParser::new(oxifoc_host_lib::ops::detect::PRESETS.iter().map(|p| p.id)))]
        motor_class: Option<String>,
        #[arg(
            long,
            help = "Confirmed DC source input current limit (A); required for non-interactive all"
        )]
        input_current_a: Option<f32>,
        #[arg(
            long,
            help = "Confirmed DC source regeneration limit (A); use 0 for no regeneration"
        )]
        regen_current_a: Option<f32>,
        #[arg(long, help = "Enable manual excitation limits")]
        advanced: bool,
        #[arg(
            long,
            requires = "advanced",
            help = "Lower the detection current ceiling (A)"
        )]
        current_limit_a: Option<f32>,
        #[arg(
            long,
            help = "Override the installed drive current (A) for full detection"
        )]
        drive_current_a: Option<f32>,
        #[arg(long, help = "Skip Hall calibration in the full sequence")]
        sensorless: bool,
        #[arg(long, help = "Resistance (Ω); default: stored motor-params")]
        resistance: Option<f32>,
        #[arg(long, help = "Avg inductance (H); default: stored motor-params")]
        inductance: Option<f32>,
        #[arg(long, help = "Override the motor class pole-pair count")]
        pole_pairs: Option<u8>,
        #[arg(long, help = "Override the flux spin target (electrical RPM)")]
        erpm: Option<f32>,
        #[arg(long, value_enum, default_value_t = OffsetMethodArg::PerPhase)]
        offset_method: OffsetMethodArg,
        #[arg(
            long,
            default_value_t = 1000,
            value_parser = clap::value_parser!(u16).range(16..=4096),
            help = "Fresh ADC samples per current channel"
        )]
        samples: u16,
        #[arg(
            long,
            help = "Confirm the rotor is stationary (required for all-phases-50)"
        )]
        stationary: bool,
        #[arg(
            long,
            help = "Record fast telemetry into one parquet file, or a directory for 'all' \
                    (M=1 preserves HFI and pulse edges; decimation can \
                    alias them). Written on failure too. NOTE: \
                    the virtual device runs detection in a private sim that \
                    this capture cannot see; meaningful on hardware."
        )]
        record: Option<String>,
        #[arg(
            long,
            help = "Capture rate for --record (Hz); default: FOC frequency. \
                    On a loaded link a decimated rate (e.g. 10000) records \
                    loss-free where M=1 drops samples — fine for R/flux \
                    steps, but sample dropping aliases the HFI carrier, so keep \
                    M=1 for HFI inductance analysis."
        )]
        record_hz: Option<u16>,
        #[arg(
            long,
            help = "Save the complete setup for all, or persist the individual diagnostic result"
        )]
        apply: bool,
    },
}

#[derive(Subcommand)]
enum ManeuverAction {
    /// Execute a maneuver file against the device, recording to parquet
    Run {
        #[arg(help = "Maneuver JSON file")]
        file: String,
        #[arg(short, long, help = "Output parquet file path")]
        out: String,
        #[arg(long, help = "Skip the device current-limits check")]
        force: bool,
        #[arg(
            long,
            help = "Exit 0 even when frames were dropped (default: gaps fail the capture)"
        )]
        allow_gaps: bool,
    },
    /// Validate a maneuver file offline (no device needed)
    Validate {
        #[arg(help = "Maneuver JSON file")]
        file: String,
    },
}

#[derive(Subcommand)]
enum ConfigAction {
    /// Read every config group and print it.
    /// --rust emits a ready-to-paste `baked_config.rs` body.
    Dump {
        #[arg(long, help = "Emit Rust code for src/baked_config.rs")]
        rust: bool,
    },
    /// Read one config group (prints defaults when nothing is stored)
    Get {
        #[arg(help = "Group name, e.g. motor-params, current-limits, failsafe")]
        group: String,
    },
    /// Set fields of one config group: field=value pairs (read-modify-write)
    Set {
        #[arg(help = "Group name, e.g. current-limits")]
        group: String,
        #[arg(required = true, help = "field=value pairs, e.g. max_iq=5.0")]
        fields: Vec<String>,
        #[arg(
            long,
            help = "Apply in RAM without writing flash; reboot restores persisted values"
        )]
        volatile: bool,
    },
    /// Apply the duty taper preset, retaining direction and speed settings
    DriveProfile {
        #[arg(value_enum)]
        profile: DriveProfile,
        #[arg(long)]
        volatile: bool,
    },
    /// Restore the groups of a `config dump --json` file and persist them.
    /// The whole file is checked against this protocol version first; groups
    /// that are null, missing or measured at boot (dc-offsets) are left alone.
    Import {
        #[arg(help = "Snapshot written by `config dump --json`")]
        file: PathBuf,
    },
    /// Erase ALL stored config groups (factory reset; requires --yes)
    Reset {
        #[arg(long, help = "Confirm the erase")]
        yes: bool,
    },
}

#[derive(Clone, Copy, Debug, ValueEnum)]
enum DriveProfile {
    Generic,
    #[value(name = "e-skate")]
    ESkate,
}

#[derive(Clone, Copy, Debug, ValueEnum)]
enum SourceArg {
    /// Hall at low speed with observer crossover
    #[value(alias = "hall-fallback")]
    Hall,
    /// Hall throughout the speed range, with observer recovery on Hall loss
    HallWithoutCrossover,
    /// Back-EMF observer only (needs spin-up)
    #[value(name = "sensorless", alias = "observer")]
    Observer,
    /// HFI only (zero/low speed, salient motors)
    Hfi,
    /// HFI at standstill, blend to the back-EMF observer at speed
    HfiObserver,
    /// Like hfi-observer, but the crossover criterion is drive voltage
    /// (MESC-style |vq − R·iq| > --toggle-v), self-normalizing per motor
    HfiObserverVolts,
}

impl From<SourceArg> for oxifoc_host_lib::ops::phase::PhaseSourceKind {
    fn from(value: SourceArg) -> Self {
        match value {
            SourceArg::Hall => Self::Hall,
            SourceArg::HallWithoutCrossover => Self::HallWithoutCrossover,
            SourceArg::Observer => Self::Observer,
            SourceArg::Hfi => Self::Hfi,
            SourceArg::HfiObserver => Self::HfiObserver,
            SourceArg::HfiObserverVolts => Self::HfiObserverVolts,
        }
    }
}

fn motor_temperature_text(value: Option<i16>) -> String {
    match value {
        Some(i16::MAX) => "invalid".into(),
        Some(temp) => format!("{:.1}°C", f32::from(temp) / 10.0),
        None => "unavailable".into(),
    }
}

fn main() -> Result<()> {
    init_tracing();

    let cli = Cli::parse();
    let json = cli.json;

    // Handle list command separately (doesn't need connection)
    if matches!(cli.command, Command::List) {
        return list_devices(json);
    }

    // Maneuver validation is offline too.
    if let Command::Maneuver {
        action: ManeuverAction::Validate { ref file },
    } = cli.command
    {
        let m = maneuver::load(file)?;
        emit(
            json,
            json!({"valid": true, "name": m.name, "steps": m.timeline.len()}),
            format!("{file}: ok — '{}', {} step(s)", m.name, m.timeline.len()),
        );
        return Ok(());
    }

    // Build config from CLI args or load from file
    let mut cfg = build_config(&cli)?;
    cfg.bridge_only = matches!(
        cli.command,
        Command::Ota { .. }
            | Command::SwdProbe { .. }
            | Command::SwdFlash { .. }
            | Command::BridgeWifi { .. }
            | Command::Pairing { .. }
    );
    let runtime = start_host(cfg);

    let wait = Duration::from_secs(cli.wait_secs);
    if let Command::Ota { action } = cli.command {
        return bridge_ota::run(&runtime, action, wait, json);
    }
    if let Command::BridgeWifi { action } = &cli.command {
        use oxifoc_core::types::bridge_wifi::{WifiRequest, WifiResponse};
        let request = match action.as_str() {
            "on" => WifiRequest::Set { enabled: true },
            "off" => WifiRequest::Set { enabled: false },
            _ => WifiRequest::Status,
        };
        let deadline = std::time::Instant::now() + wait;
        let response = loop {
            match oxifoc_host_lib::ops::bridge_wifi::request(&runtime.cmd_tx, request) {
                Ok(response) => break response,
                Err(_) if std::time::Instant::now() < deadline => {
                    std::thread::sleep(Duration::from_millis(250));
                }
                Err(error) => return Err(error),
            }
        };
        let (status, saved) = match response {
            WifiResponse::Status(status) => (status, true),
            WifiResponse::NotSaved(status) => (status, false),
        };
        emit(
            json,
            json!({
                "enabled": status.enabled,
                "connected": status.connected,
                "available": status.available,
                "saved": saved,
            }),
            format!(
                "Wi-Fi {}{}{}",
                if status.enabled { "on" } else { "off" },
                if status.connected { ", connected" } else { "" },
                if saved {
                    ""
                } else {
                    " (not saved: applies until restart)"
                },
            ),
        );
        return Ok(());
    }
    if let Command::SwdFlash { elf } = &cli.command {
        return swd_flash::run(&runtime, elf, wait, json);
    }
    if let Command::SwdProbe { action } = cli.command {
        return swd_probe::run(&runtime, action, wait, json);
    }
    // The bridge serves pairing itself: wait for the bridge, not for the
    // motor controller, which may be absent or on another protocol version.
    // The bridge answers these itself; the controller may be absent.
    let pairing = matches!(&cli.command, Command::Pairing { .. });
    // Any bridge answers for its diagnostics; one without a radio has no
    // pairing service to wait for.
    let bridge = match &cli.command {
        Command::Diag {
            action: diag::DiagAction::Bridge { .. },
        } => true,
        Command::Recording { action } => !action.needs_controller(),
        _ => false,
    };
    if pairing && cli.wait_secs > 0 {
        oxifoc_host_lib::ops::pairing::wait_for_bridge(&runtime.cmd_tx, wait)?;
    } else if bridge && cli.wait_secs > 0 {
        oxifoc_host_lib::ops::diag::wait_for_bridge(&runtime.cmd_tx, wait)?;
    } else if cli.wait_secs > 0 && !runtime.wait_for_connection(wait) {
        runtime.raw_telemetry.check()?;
        bail!(
            "device did not complete the protocol/identity handshake within {}s",
            cli.wait_secs,
        );
    }
    if let Command::Monitor { fast_hz, .. } = &cli.command
        && *fast_hz > 0
    {
        oxifoc_host_lib::ops::telemetry::configure(&runtime.cmd_tx, *fast_hz)?;
    }

    match cli.command {
        Command::List
        | Command::SwdProbe { .. }
        | Command::SwdFlash { .. }
        | Command::BridgeWifi { .. }
        | Command::Ota { .. } => {
            unreachable!() // Handled above
        }
        Command::Info => {
            let info = record::latest_hw_info(&runtime)
                .context("no hardware info received — device not connected?")?;
            emit(
                json,
                json!({
                    "connected": runtime.connected.load(Ordering::Relaxed),
                    "protocol_version": info.proto_version,
                    "capabilities": info.capabilities,
                    "current_sense_topology": oxifoc_core::types::CurrentSenseTopology::from_capabilities(info.capabilities),
                    "hw": info.hw.as_str(),
                    "sw": info.sw.as_str(),
                    "mcu": info.mcu.as_str(),
                    "uuid": info.uuid.as_str(),
                    "foc_freq_hz": info.foc_freq_hz,
                    "max_current_a": info.max_current_a.value,
                    "calib": info.calib,
                }),
                format!(
                    "{} ({}) sw={} uuid={} foc={}Hz max_i={}A vref={}mV",
                    info.hw,
                    info.mcu,
                    info.sw,
                    info.uuid,
                    info.foc_freq_hz,
                    info.max_current_a.value,
                    info.calib.adc_vref_mv
                ),
            );
        }
        Command::Status => {
            let slow = runtime
                .slow_rx
                .recv_timeout(Duration::from_secs(3))
                .context("no slow telemetry within 3 s — device not connected?")?;
            emit(
                json,
                serde_json::to_value(slow)?,
                format!(
                    "state={:?} mode={:?} source={:?} vbus={:.2}V fet={:.1}°C motor={} faults={}\n\
                     speed={:.1} erad/s iq={:.2} A failsafe={:?} last_stop={:?} unsolicited_stops={}",
                    slow.motor_state,
                    slow.control_mode,
                    slow.phase_source,
                    slow.vbus_mv as f32 / 1000.0,
                    f32::from(slow.fet_temp_c_x10) / 10.0,
                    motor_temperature_text(slow.motor_temp_c_x10),
                    slow.fault_count,
                    slow.velocity.value,
                    slow.iq.value,
                    slow.failsafe,
                    slow.stop.cause,
                    slow.stop.unsolicited,
                ),
            );
        }
        Command::Pairing { action } => pairing::run(&runtime, action, json)?,
        Command::Diag { action } => diag::run(&runtime, action, json)?,
        Command::Faults {
            clear,
            clear_category,
            watch,
            seconds,
            history,
        } => {
            if history {
                let records = oxifoc_host_lib::ops::fault::history(&runtime.cmd_tx)?;
                let human = if records.is_empty() {
                    "no faults since boot".to_string()
                } else {
                    records
                        .iter()
                        .map(|r| {
                            let text = oxifoc_host_lib::ops::fault::detail_text;
                            format!(
                                "{:?}: {}x, first (gen {}) {}, last (gen {}) {}",
                                r.category,
                                r.count,
                                r.first.generation,
                                text(&r.first.detail),
                                r.last.generation,
                                text(&r.last.detail),
                            )
                        })
                        .collect::<Vec<_>>()
                        .join("\n")
                };
                emit(json, serde_json::to_value(&records)?, human);
                return Ok(());
            }
            if watch {
                watch::watch_faults(&runtime, seconds, json)?;
                return Ok(());
            }
            let resp = if clear {
                oxifoc_host_lib::ops::fault::clear(&runtime.cmd_tx, FaultClearTarget::All)?
            } else if let Some(cat) = clear_category {
                oxifoc_host_lib::ops::fault::clear(
                    &runtime.cmd_tx,
                    FaultClearTarget::Category(cat.into()),
                )?
            } else {
                oxifoc_host_lib::ops::fault::query(&runtime.cmd_tx)?
            };
            let human = if resp.faults.is_empty() {
                format!("no active faults (total={})", resp.total)
            } else {
                let lines: Vec<String> = resp
                    .faults
                    .iter()
                    .map(|f| {
                        format!(
                            "{:?} [{:?}]: {}",
                            f.category,
                            f.severity,
                            oxifoc_host_lib::ops::fault::detail_text(&f.detail)
                        )
                    })
                    .collect();
                format!("{} active fault(s):\n  {}", resp.total, lines.join("\n  "))
            };
            emit(json, serde_json::to_value(&resp)?, human);
        }
        Command::Start { iq, id } => {
            let status = send_motor_acked(
                &runtime,
                ControlMode::CurrentControl {
                    iq_target: amps(iq),
                    id_target: amps(id),
                },
            )?;
            emit(
                json,
                json!({"sent": {"iq": iq, "id": id}, "device": format!("{status:?}")}),
                format!("Motor started at iq={iq:.1} A — device: {status:?}"),
            );
        }
        Command::Throttle { fraction } => {
            anyhow::ensure!(
                (-1.0..=1.0).contains(&fraction),
                "throttle must be in -1..=1"
            );
            let status = send_motor_acked(&runtime, ControlMode::Throttle { fraction })?;
            emit(
                json,
                json!({"sent": {"fraction": fraction}, "device": status}),
                format!(
                    "Throttle set to {fraction:.1}% — device: {status:?}",
                    fraction = fraction * 100.0
                ),
            );
        }
        Command::Stop => {
            let status = send_motor_acked(&runtime, ControlMode::Stopped)?;
            emit(
                json,
                json!({"sent": "stopped", "device": format!("{status:?}")}),
                format!("Motor stopped — device: {status:?}"),
            );
        }
        Command::Coast => {
            let status = send_motor_acked(&runtime, ControlMode::Coast)?;
            emit(
                json,
                json!({"sent": "coast", "device": format!("{status:?}")}),
                format!("Coasting (gates off) — device: {status:?}"),
            );
        }
        Command::Brake => {
            let status = send_motor_acked(&runtime, ControlMode::Brake)?;
            emit(
                json,
                json!({"sent": "brake", "device": format!("{status:?}")}),
                format!("Brake engaged (ramps to standstill first if moving) — device: {status:?}"),
            );
        }
        Command::EmergencyStop => {
            let status = send_emergency_stop(&runtime)?;
            emit(
                json,
                json!({"sent": "emergency_stop", "device": format!("{status:?}")}),
                format!("Emergency stop applied — device: {status:?}"),
            );
        }
        Command::Velocity { rad_s } => {
            let status = send_motor_acked(
                &runtime,
                ControlMode::VelocityControl {
                    target_vel: erad_per_s(rad_s),
                },
            )?;
            emit(
                json,
                json!({"sent": {"velocity_rad_s": rad_s}, "device": format!("{status:?}")}),
                format!("Velocity target {rad_s} erad/s — device: {status:?}"),
            );
        }
        Command::Openloop {
            current,
            velocity,
            angle,
        } => {
            let status = send_motor_acked(
                &runtime,
                ControlMode::OpenLoop {
                    angle: erad(angle),
                    current: amps(current),
                    velocity: erad_per_s(velocity),
                    pi_gains: None,
                },
            )?;
            emit(
                json,
                json!({"sent": {"current": current, "velocity_rad_s": velocity, "angle_rad": angle}, "device": format!("{status:?}")}),
                format!("Open loop: {current} A at {velocity} erad/s — device: {status:?}"),
            );
        }
        Command::Voltage { vd, vq, angle } => {
            let status = send_motor_acked(
                &runtime,
                ControlMode::DirectVoltage {
                    vd: volts(vd),
                    vq: volts(vq),
                    angle: erad(angle),
                },
            )?;
            emit(
                json,
                json!({"sent": {"vd": vd, "vq": vq, "angle_rad": angle}, "device": format!("{status:?}")}),
                format!("Direct voltage vd={vd} vq={vq} V — device: {status:?}"),
            );
        }
        Command::Source {
            source,
            switch_vel,
            toggle_v,
        } => {
            use oxifoc_host_lib::ops::phase;
            let ps = phase::preset(source.into(), switch_vel, toggle_v);
            let (tx, rx) = motor_channel();
            runtime
                .cmd_tx
                .send(HostCommand::SetPhaseSource(ps, Some(tx)))
                .context("send phase source command")?;
            let status = rx
                .blocking_recv()
                .context("backend dropped the phase source response")??;
            emit(
                json,
                json!({"source": ps, "outcome": status.outcome}),
                format!("Phase source: {ps:?} ({:?})", status.outcome),
            );
        }
        Command::Monitor { seconds, .. } => {
            watch::run_monitor(&runtime, Duration::from_secs(seconds), json)?;
        }
        Command::Recording { action } => recording::run(&runtime, action, json)?,
        Command::Record {
            out,
            seconds,
            fast_hz,
            allow_gaps,
        } => {
            let snapshot = config_cli::config_snapshot(&runtime.cmd_tx);
            let summary = record::record(&runtime, &out, seconds, fast_hz, snapshot)?;
            emit(
                json,
                serde_json::to_value(&summary)?,
                format!(
                    "{}: {} rows at {} Hz (M={}), {:.2} s, {} gap(s), {} sample(s) lost",
                    summary.path,
                    summary.rows,
                    summary.fast_hz_actual,
                    summary.decimation_m,
                    summary.duration_s,
                    summary.gaps,
                    summary.samples_lost,
                ),
            );
            if summary.samples_lost > 0 && !allow_gaps {
                bail!(
                    "capture has {} dropped sample(s) across {} gap(s); \
                     rerun at a lower --fast-hz or pass --allow-gaps",
                    summary.samples_lost,
                    summary.gaps
                );
            }
        }
        Command::Maneuver { action } => match action {
            ManeuverAction::Validate { .. } => unreachable!(), // handled above
            ManeuverAction::Run {
                file,
                out,
                force,
                allow_gaps,
            } => {
                let m = maneuver::load(&file)?;
                let snapshot = config_cli::config_snapshot(&runtime.cmd_tx);
                let summary = maneuver::run(&runtime, &m, &out, force, snapshot)?;
                emit(
                    json,
                    maneuver::summary_json(&summary),
                    format!(
                        "{}: '{}' done — {} event(s), {} rows at {} Hz, {} gap(s), {} sample(s) lost",
                        summary.record.path,
                        summary.maneuver,
                        summary.events.len(),
                        summary.record.rows,
                        summary.record.fast_hz_actual,
                        summary.record.gaps,
                        summary.record.samples_lost,
                    ),
                );
                // The report above already carries the failed stages, so a
                // script can tell a host-side capture loss from a missed ACK.
                if !summary.errors.is_empty() {
                    bail!(
                        "maneuver failed: {}; capture saved to {}",
                        serde_json::Value::Object(summary.errors.clone()),
                        summary.record.path
                    );
                }
                if summary.record.samples_lost > 0 && !allow_gaps {
                    bail!(
                        "capture has {} dropped sample(s); rerun at a lower fast_hz or pass --allow-gaps",
                        summary.record.samples_lost
                    );
                }
            }
        },
        Command::Config { action } => match action {
            ConfigAction::Dump { rust } => config_cli::dump_config(&runtime, rust, json)?,
            ConfigAction::Get { group } => {
                let g = config_cli::parse_group(&group)?;
                let (value, state) = config_cli::current_value(&runtime.cmd_tx, g)?;
                let persistence = if !state.valid {
                    "INVALID, motor start blocked"
                } else if !state.present {
                    "defaults, not configured"
                } else if state.persisted {
                    "persisted"
                } else {
                    "volatile, not persisted"
                };
                let mut output = json!({
                    "group": group,
                    "present": state.present,
                    "valid": state.valid,
                    "persisted": state.persisted,
                    "revision": state.revision,
                    "value": value,
                    "effective": state.effective,
                });
                let mut message = format!(
                    "{group} (revision {}, {persistence}): {value:#}",
                    state.revision
                );
                if let Some(effective) = state.effective.as_ref().filter(|v| **v != value) {
                    message.push_str(&format!("\nEffective: {effective:#}"));
                }
                if g == ConfigGroupId::PwmConfig {
                    let active_hz = record::latest_hw_info(&runtime)
                        .context("no hardware info received")?
                        .foc_freq_hz;
                    output["active_freq_hz"] = json!(active_hz);
                    message.push_str(&format!("\nActive PWM: {active_hz} Hz"));
                }
                emit(json, output, message);
            }
            ConfigAction::Set {
                group,
                fields,
                volatile,
            } => {
                let g = config_cli::parse_group(&group)?;
                let active_pwm_hz = if g == ConfigGroupId::PwmConfig {
                    if volatile {
                        bail!("PWM frequency must be persisted to apply after restart");
                    }
                    Some(
                        record::latest_hw_info(&runtime)
                            .context("no hardware info received")?
                            .foc_freq_hz,
                    )
                } else {
                    None
                };
                let (value, commit) = if volatile {
                    let (value, revision) =
                        oxifoc_host_lib::ops::config::apply_fields(&runtime.cmd_tx, g, &fields)?;
                    (
                        value,
                        oxifoc_host_lib::ops::config::ConfigCommit {
                            revision,
                            persisted: false,
                        },
                    )
                } else {
                    config_cli::set_fields(&runtime.cmd_tx, g, &fields)?
                };
                if let Some(active_hz) = active_pwm_hz {
                    anyhow::ensure!(commit.persisted, "device did not persist the PWM config");
                    let restart_required = value["freq_hz"].as_u64() != Some(u64::from(active_hz));
                    let status = if restart_required {
                        "applies after restart"
                    } else {
                        "already active"
                    };
                    emit(
                        json,
                        json!({
                            "group": group,
                            "applied": !restart_required,
                            "persisted": true,
                            "restart_required": restart_required,
                            "revision": commit.revision,
                            "active_freq_hz": active_hz,
                            "value": value,
                        }),
                        format!("{group} saved ({status}, active {active_hz} Hz): {value:#}"),
                    );
                    return Ok(());
                }
                emit(
                    json,
                    json!({
                        "group": group,
                        "applied": true,
                        "persisted": commit.persisted,
                        "revision": commit.revision,
                        "value": value,
                    }),
                    format!(
                        "{group} applied as revision {} ({}): {value:#}",
                        commit.revision,
                        if commit.persisted {
                            "persisted"
                        } else {
                            "volatile"
                        }
                    ),
                );
            }
            ConfigAction::DriveProfile { profile, volatile } => {
                use oxifoc_core::motor::derating::ModulationDerating;
                use oxifoc_host_lib::ops::config;
                let start = match profile {
                    DriveProfile::Generic => ModulationDerating::default().duty_start_frac,
                    DriveProfile::ESkate => ModulationDerating::E_SKATE_DUTY_START,
                };
                let fields = [format!("modulation.duty_start_frac={start}")];
                let (value, revision, persisted) = if volatile {
                    let (value, revision) =
                        config::apply_fields(&runtime.cmd_tx, ConfigGroupId::Derating, &fields)?;
                    (value, revision, false)
                } else {
                    let (value, commit) =
                        config_cli::set_fields(&runtime.cmd_tx, ConfigGroupId::Derating, &fields)?;
                    (value, commit.revision, commit.persisted)
                };
                emit(
                    json,
                    json!({"value": value, "revision": revision, "persisted": persisted}),
                    format!(
                        "Drive profile {profile:?}, duty taper starts at {}% of the limit",
                        start * 100.0
                    ),
                );
            }
            ConfigAction::Import { file } => {
                let text = std::fs::read_to_string(&file)
                    .with_context(|| format!("reading {}", file.display()))?;
                let snapshot: serde_json::Value = serde_json::from_str(&text)
                    .with_context(|| format!("parsing {}", file.display()))?;
                let steps = plan_import(&snapshot)?;
                run_import(&runtime.cmd_tx, &steps)?;
                let outcome = |wanted: fn(&ImportStep) -> bool| -> Vec<&str> {
                    steps
                        .iter()
                        .filter(|(_, step)| wanted(step))
                        .map(|(group, _)| group_name(*group))
                        .collect()
                };
                let written = outcome(|step| matches!(step, ImportStep::Write(_)));
                let not_stored = outcome(|step| matches!(step, ImportStep::NotStored));
                let measured = outcome(|step| matches!(step, ImportStep::Measured));
                emit(
                    json,
                    json!({ "written": written, "not_stored": not_stored, "measured": measured }),
                    format!(
                        "Written and verified: {}\nLeft alone (not stored): {}\nLeft alone (measured at boot): {}",
                        written.join(", "),
                        not_stored.join(", "),
                        measured.join(", ")
                    ),
                );
            }
            ConfigAction::Reset { yes } => {
                if !yes {
                    bail!("config reset erases every stored group; pass --yes to confirm");
                }
                oxifoc_host_lib::ops::config::reset_all(&runtime.cmd_tx)?;
                emit(
                    json,
                    json!({"reset": true}),
                    "all stored config groups erased".to_string(),
                );
            }
        },
        Command::Measurement { action } => {
            use oxifoc_core::types::measurement::{OperationId, Request, SessionId};
            let request = match action {
                MeasurementAction::Inspect => Request::Inspect,
                MeasurementAction::Status {
                    boot,
                    session,
                    sequence,
                } => Request::Status {
                    id: OperationId {
                        session: SessionId {
                            boot,
                            generation: session,
                        },
                        sequence,
                    },
                },
                MeasurementAction::Cancel {
                    boot,
                    session,
                    sequence,
                } => Request::Cancel {
                    id: OperationId {
                        session: SessionId {
                            boot,
                            generation: session,
                        },
                        sequence,
                    },
                },
            };
            let reply = oxifoc_host_lib::measurement_request(&runtime.cmd_tx, request)?;
            emit(json, serde_json::to_value(&reply)?, format!("{reply:?}"));
        }
        Command::Detect {
            step,
            motor_class,
            input_current_a,
            regen_current_a,
            advanced: _,
            current_limit_a,
            drive_current_a,
            sensorless,
            resistance,
            inductance,
            pole_pairs,
            erpm,
            offset_method,
            samples,
            stationary,
            apply,
            record,
            record_hz,
        } => {
            let motor_class = if matches!(step, DetectStep::All) {
                Some(detect::select_motor_class(motor_class)?)
            } else {
                motor_class
            };
            let preset = oxifoc_host_lib::ops::detect::PRESETS
                .iter()
                .find(|p| p.id == motor_class.as_deref().unwrap_or("medium-outrunner"))
                .context("unknown motor class")?;
            let mut plan = oxifoc_host_lib::ops::detect::DetectionPlan::from(preset);
            plan.pole_pairs = pole_pairs.unwrap_or(plan.pole_pairs);
            plan.flux_target_speed = erpm.map_or(plan.flux_target_speed, units::erpm);
            plan.current_limit = current_limit_a.map(amps);
            plan.calibrate_hall = !sensorless;
            if matches!(step, DetectStep::All) {
                plan.source = Some(detect::confirm_source(input_current_a, regen_current_a)?);
            } else {
                anyhow::ensure!(
                    input_current_a.is_none() && regen_current_a.is_none(),
                    "source selection is for detect all; individual diagnostics use configured source limits"
                );
            }
            detect::run_detect(
                &runtime,
                step,
                plan,
                resistance,
                inductance,
                offset_method,
                samples,
                stationary,
                drive_current_a,
                apply,
                record,
                record_hz,
                json,
            )?;
        }
    }

    Ok(())
}

fn build_config(cli: &Cli) -> Result<HostConfig> {
    // Start with defaults from config file
    let mut cfg = HostConfig::load_default()?.unwrap_or_default();

    // Override with CLI arguments
    if let Some(transport) = cli.transport {
        cfg.transport = Some(match transport {
            Transport::Serial => TransportType::Serial,
            Transport::UsbSerialJtag => TransportType::UsbSerialJtag,
            Transport::Tcp => TransportType::Tcp,
            Transport::Udp => TransportType::Udp,
            Transport::Usb => TransportType::Usb,
            Transport::Ble => TransportType::Ble,
        });
    }

    if let Some(address) = &cli.ble_address {
        cfg.ble_address = Some(address.clone());
    }

    // BLE stores an address: scan and pin the peripheral before
    // the backend starts. Ambiguity is refused (mirrors the USB identity
    // pinning) — a motor controller must not be picked by luck.
    if cfg.transport == Some(TransportType::Ble) && cfg.ble_address.is_none() {
        let devices = oxifoc_host_lib::scan_ble_devices_blocking(Duration::from_secs(4));
        let matches: Vec<_> = devices
            .iter()
            .filter(|d| match cli.ble_name.as_deref() {
                Some(pat) => {
                    d.name.as_deref().is_some_and(|n| n.contains(pat)) || d.id.contains(pat)
                }
                None => d.name.is_some(),
            })
            .collect();
        match matches.as_slice() {
            [one] => cfg.ble_address = Some(one.id.clone()),
            [] => bail!(
                "no BLE device matched (scanned {} peripheral(s)); \
                 check the device is advertising or pass --ble-name",
                devices.len()
            ),
            many => bail!(
                "ambiguous BLE selection — {} devices match, pass --ble-name:\n{}",
                many.len(),
                many.iter()
                    .map(|d| format!("  {d}"))
                    .collect::<Vec<_>>()
                    .join("\n")
            ),
        }
    }

    if let Some(ref path) = cli.serial_path {
        cfg.serial_path = Some(path.clone());
    }

    if cli.bridge.is_some() {
        cfg.bridge = cli.bridge;
    }

    // Only an explicitly passed --baud overrides the config file; the
    // host-lib accessor falls back to 921600 when neither is set.
    if let Some(baud) = cli.baud {
        cfg.serial_baud = Some(baud);
    }

    if let Some(ref elf) = cli.elf {
        cfg.elf = Some(elf.clone());
    }

    if let Some(ref host) = cli.tcp_host {
        cfg.tcp_host = Some(host.clone());
    }

    if let Some(port) = cli.tcp_port {
        cfg.tcp_port = Some(port);
    }

    if let Some(ref host) = cli.udp_host {
        cfg.udp_host = Some(host.clone());
    }

    if let Some(port) = cli.udp_port {
        cfg.udp_port = Some(port);
    }

    cfg.velocity_debug |= cli.velocity_debug;
    Ok(cfg)
}

fn list_devices(json: bool) -> Result<()> {
    let ports = list_serial_ports();
    let probes = list_probes();

    if json {
        let ports_json: Vec<_> = ports
            .iter()
            .map(|p| {
                json!({
                    "port": p.to_string(),
                    "vid": p.vid,
                    "pid": p.pid,
                    "serial": p.serial_number,
                    "manufacturer": p.manufacturer,
                })
            })
            .collect();
        let probes_json: Vec<_> = probes
            .iter()
            .map(|p| {
                json!({
                    "probe": p.to_string(),
                    "identifier": p.identifier.to_string(),
                    "serial": p.serial_number,
                })
            })
            .collect();
        println!(
            "{:#}",
            json!({"serial_ports": ports_json, "probes": probes_json})
        );
        return Ok(());
    }

    println!("=== Serial Ports ===");
    if ports.is_empty() {
        println!("  (none found)");
    } else {
        for port in ports {
            println!("  {port}");
            if let (Some(vid), Some(pid)) = (port.vid, port.pid) {
                println!("    VID:PID = {vid:04x}:{pid:04x}");
            }
            if let Some(ref serial) = port.serial_number {
                println!("    Serial: {serial}");
            }
            if let Some(ref mfr) = port.manufacturer {
                println!("    Manufacturer: {mfr}");
            }
        }
    }

    println!();
    println!("=== Debug Probes ===");
    if probes.is_empty() {
        println!("  (none found)");
    } else {
        for probe in probes {
            println!("  {probe}");
            println!("    Identifier: {}", probe.identifier);
            if let Some(ref serial) = probe.serial_number {
                println!("    Serial: {serial}");
            }
        }
    }

    Ok(())
}

/// A bridge's address as `NET.NODE`.
fn parse_bridge(text: &str) -> Result<(u16, u8), String> {
    let (net, node) = text
        .split_once('.')
        .ok_or("expected NET.NODE, such as 3.86")?;
    Ok((
        net.parse().map_err(|_| "the net is a number up to 65535")?,
        node.parse().map_err(|_| "the node is a number up to 255")?,
    ))
}

#[cfg(test)]
mod tests {
    use clap::{Parser, ValueEnum};
    use oxifoc_host_lib::ops::phase::PhaseSourceKind;

    use super::SourceArg;

    #[test]
    fn removed_fast_telemetry_selectors_are_rejected() {
        assert!(super::Cli::try_parse_from(["oxifoc", "status"]).is_ok());
        for removed in [
            ["--fast-source", "ergot"],
            ["--fast-source", "ergot-raw"],
            ["--fast-encoding", "packed28"],
        ] {
            let args = ["oxifoc", removed[0], removed[1], "status"];
            assert!(super::Cli::try_parse_from(args).is_err());
        }
    }

    /// Enforcer: the clap mirror covers every shared phase-source kind in
    /// selector order — a kind added to ops::phase without a CLI arm fails
    /// here instead of being silently unreachable from the CLI.
    #[test]
    fn source_arg_mirrors_phase_source_kinds() {
        let args = SourceArg::value_variants();
        assert_eq!(args.len(), PhaseSourceKind::ALL.len());
        for (arg, kind) in args.iter().zip(PhaseSourceKind::ALL) {
            assert_eq!(PhaseSourceKind::from(*arg), kind);
        }
    }
}
