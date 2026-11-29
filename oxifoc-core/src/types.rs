//! Shared types for motor control ICD (Interface Control Document)
//!
//! This module contains types that are shared between embedded firmware and
//! host applications. All types here are serializable via serde/postcard.
//!
//! # Feature: `types`
//!
//! This module is only available when the `types` feature is enabled.
//! Host applications that only need type definitions can use:
//! ```toml
//! oxifoc-core = { version = "0.1", default-features = false, features = ["types"] }
//! ```

use core::num::NonZeroU32;

use crate::foc::controller::{CurrentKi, CurrentKp};
use crate::foc::phase::PhaseSource;
use crate::units::{
    ElectricCurrent, ElectricPotential, ElectricalAngle, ElectricalAngularVelocity,
    ElectricalResistance, Inductance, MagneticFlux, Power, Time, amps, seconds,
};
use heapless::{String, Vec};
use postcard_schema::Schema;
use serde::{Deserialize, Serialize};

// Re-export Direction from hall_sensor (it has conditional serde derives)
pub use crate::foc::hall_sensor::Direction;

// Re-export fault types for protocol use
pub use crate::foc::current_offset::{CurrentOffsetMethod, CurrentOffsetReport};
pub use crate::foc::fault::{FaultCategory, FaultInfo};

/// Explicit voltage-model terms added to the current PI outputs.
/// Model availability alone never enables feedforward.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, Serialize, Deserialize, Schema)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub enum VoltageFeedforwardMode {
    #[default]
    Disabled,
    CrossCoupling,
    BackEmf,
    Both,
}

// ============================================================================
// Delivery / idempotency-key wire types
// ============================================================================

/// A client-chosen request id, stable across retries of the same logical
/// request. The server deduplicates on it so a non-idempotent action runs at
/// most once. See the `delivery` module for the full ladder.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize, Schema)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub struct ReqId(pub u64);

/// A request payload tagged with a [`ReqId`] — the wire envelope for a
/// deduplicated (effectively-once) endpoint. Mirrors an HTTP idempotency key.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize, Schema)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub struct Keyed<T> {
    /// Stable across retries; the dedup key.
    pub id: ReqId,
    /// The actual request.
    pub inner: T,
}

impl<T> Keyed<T> {
    /// Tag a request with an id.
    pub fn new(id: ReqId, inner: T) -> Self {
        Self { id, inner }
    }
}

// ============================================================================
// Motor State Types
// ============================================================================

/// Motor operational state
#[derive(Clone, Copy, Debug, PartialEq, Eq, Default, Serialize, Deserialize, Schema)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub enum MotorState {
    /// Motor is stopped (PWM disabled or zero duty)
    #[default]
    Stopped,
    /// Motor is running (FOC active)
    Running,
    /// Motor is in error state (fault detected)
    Error,
}

/// Control mode for the motor
///
/// This is the unified control mode used by both the protocol layer and the FOC driver.
/// Send this directly via the command channel to control the motor.
#[derive(Clone, Copy, Debug, PartialEq, Default, Serialize, Deserialize, Schema)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub enum ControlMode {
    /// Motor stopped, PWM disabled
    #[default]
    Stopped,
    /// Current control mode (torque control)
    CurrentControl {
        /// Target q-axis current (torque) in Amps
        iq_target: ElectricCurrent,
        /// Target d-axis current (field weakening) in Amps
        id_target: ElectricCurrent,
    },
    /// Velocity control mode
    VelocityControl {
        /// Target velocity in rad/s
        target_vel: ElectricalAngularVelocity,
    },
    /// Position control mode
    PositionControl {
        /// Target position in radians
        target_pos: ElectricalAngle,
    },
    /// Open-loop mode — drive motor at commanded electrical angle.
    ///
    /// Uses commanded angle instead of sensor feedback. Current control still
    /// runs to regulate the applied current.
    ///
    /// When `velocity_rad_s == 0`: locks rotor at `angle_rad` (calibration use).
    /// When `velocity_rad_s != 0`: firmware advances angle at the given speed
    /// (open-loop spinning without hall sensors).
    OpenLoop {
        /// Initial electrical angle (radians, 0 to 2π)
        angle: ElectricalAngle,
        /// Current magnitude (Amps) - applied as q-current
        current: ElectricCurrent,
        /// Electrical velocity (rad/s) — 0 = lock, nonzero = spin
        velocity: ElectricalAngularVelocity,
        /// Temporary PI gains (kp, ki) for detection. `None` retains the
        /// current bench tuning through OpenLoop/DirectVoltage steps; leaving
        /// that sequence restores the working d/q gains and clears PI state.
        pi_gains: Option<(CurrentKp, CurrentKi)>,
    },
    /// Direct voltage mode — apply dq voltages without PI control.
    ///
    /// Bypasses current regulation entirely. Used for measurement modes
    /// (HFI inductance detection), calibration, and board bringup where
    /// PI interference is undesirable.
    DirectVoltage {
        /// d-axis voltage (V)
        vd: ElectricPotential,
        /// q-axis voltage (V)
        vq: ElectricPotential,
        /// Electrical angle (radians)
        angle: ElectricalAngle,
    },
    /// Coast mode — all FETs off (high-impedance), motor spins freely.
    ///
    /// Used during spin-down flux linkage measurement.  Phase voltages
    /// float so back-EMF can be read directly by ADC.
    Coast,
    /// Brake mode — all low-side FETs on, windings shorted (parking brake).
    ///
    /// Resists motion with speed-proportional torque and dissipates the
    /// energy in the motor (no regen, no bus pumping); draws nothing at
    /// standstill, so it can be held indefinitely. It is a *viscous* brake,
    /// not a position hold — on a slope the board creeps slowly.
    ///
    /// Entry is speed-gated at the command boundary: shorting the windings
    /// at speed dumps an uncontrolled current (~λ/L) through the FETs, so
    /// `process_commands` rejects it above a small velocity threshold.
    Brake,
    /// Signed fraction of the currently available traction or brake current.
    Throttle { fraction: f32 },
}

// ============================================================================
// Status/Telemetry Types
// ============================================================================

/// Motor status response
///
/// Note: Fault information is now platform-specific. Use the platform's
/// fault endpoint to get detailed fault information.
impl ControlMode {
    /// All numeric payloads are finite and normalized throttle is in range.
    ///
    /// Wire input is arbitrary bits: a NaN/inf target doesn't panic (float
    /// math never does), but it propagates through the PI loop into a
    /// garbage SVPWM vector. Commands failing this check must be dropped
    /// at the boundary.
    pub fn is_finite(&self) -> bool {
        match *self {
            Self::Stopped | Self::Coast | Self::Brake => true,
            Self::CurrentControl {
                iq_target,
                id_target,
            } => iq_target.is_finite() && id_target.is_finite(),
            Self::VelocityControl { target_vel } => target_vel.is_finite(),
            Self::Throttle { fraction } => (-1.0..=1.0).contains(&fraction),
            Self::PositionControl { target_pos } => target_pos.is_finite(),
            Self::OpenLoop {
                angle,
                current,
                velocity,
                pi_gains,
            } => {
                angle.is_finite()
                    && current.is_finite()
                    && velocity.is_finite()
                    && pi_gains.is_none_or(|(kp, ki)| kp.is_finite() && ki.is_finite())
            }
            Self::DirectVoltage {
                vd,
                vq,
                angle: angle_rad,
            } => vd.is_finite() && vq.is_finite() && angle_rad.is_finite(),
        }
    }

    /// Whether the bridge is high-impedance (all FETs off, phases floating) in
    /// this mode. In a high-Z state the phase terminals show the motor's
    /// back-EMF, so a board with phase sensing can feed the *measured* terminal
    /// voltage to the observer (coasting-rotation tracking / flying start).
    ///
    /// `Brake` is deliberately excluded: it shorts the low sides (terminals ≈
    /// 0 V, not floating), so it keeps its own `(0 V, measured-i)` observer
    /// feed rather than the measured-BEMF path.
    pub fn is_high_z(&self) -> bool {
        matches!(self, Self::Stopped | Self::Coast)
    }

    pub fn needs_affirmation(self) -> bool {
        !matches!(self, Self::Stopped | Self::Coast | Self::Brake)
    }
}

/// One host/remote process generation. A new process chooses a fresh value;
/// sequence numbers are compared only within that generation.
pub type DriveSessionId = u64;

/// Action carried by the existing motor endpoint.
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize, Schema)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub enum MotorCommand {
    /// Apply an absolute control mode/setpoint.
    SetMode(ControlMode),
    /// Immediately float the bridge and latch re-arm until a subsequent safe
    /// neutral command (Stopped/Coast/Brake).
    EmergencyStop,
    /// Refresh the deadman only while this exact setpoint still owns drive.
    Affirm { setpoint_seq: u32 },
    /// Select a temporary commutation source on a stopped controller.
    SetPhaseSource(PhaseSource),
}

impl MotorCommand {
    pub fn is_finite(self) -> bool {
        match self {
            Self::SetMode(mode) => mode.is_finite(),
            Self::SetPhaseSource(source) => source.is_sane(),
            Self::EmergencyStop | Self::Affirm { .. } => true,
        }
    }
}

/// Sequenced request for the ICD's `MotorEndpoint`.
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize, Schema)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub struct MotorRequest {
    pub source_session: DriveSessionId,
    pub seq: u32,
    pub command: MotorCommand,
}

/// Result produced by the ISR command gate.
#[derive(Clone, Copy, Debug, Default, Eq, PartialEq, Serialize, Deserialize, Schema)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub enum MotorCommandOutcome {
    /// The action was applied by the ISR.
    #[default]
    Applied,
    /// This exact source/sequence had already been applied; it was not applied
    /// again and did not refresh the command deadman.
    AlreadyApplied,
    /// Sequence is older than the last accepted value for this source.
    RejectedStale,
    /// A different source currently owns active drive control.
    RejectedSourceBusy,
    /// A fault, calibration, flash operation, or re-arm latch blocked it.
    RejectedSafety(SafetyReason),
    /// Payload failed validation.
    RejectedInvalid,
    // postcard encodes the variant index — append only.
    /// The ISR did not confirm the command within the ack window (control
    /// loop not running yet, or stalled — e.g. by a flash erase). The
    /// command MAY still be applied once the ISR resumes; retrying with the
    /// same `seq` is safe (a late application answers `AlreadyApplied`).
    TimedOut,
}

/// Why the command gate refused a command for safety.
// postcard encodes the variant index — append only.
#[derive(Clone, Copy, Debug, Eq, PartialEq, Serialize, Deserialize, Schema)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub enum SafetyReason {
    /// The boot current-offset calibration is still running.
    BootCalibration,
    /// A requested current-offset calibration is running; only Stop is accepted.
    OffsetCalibration,
    /// The detection run that issued the command has ended or been replaced.
    DetectionStale,
    /// A detection run was cancelled and has not been cleared yet.
    DetectionCancelled,
    /// The Error latch is set; clear the faults first.
    ErrorLatched,
    /// A stopping-class fault is active.
    StoppingFault,
    /// A flash write or erase is queued or running.
    FlashBusy,
    /// A motor-model change is being applied.
    ModelApplyBusy,
    /// A drive setup save is being recovered.
    DriveSetupRecovery,
    /// The stored board calibration is invalid.
    BoardCalibrationInvalid,
    /// A stored current-limit, voltage-limit or failsafe record is corrupt.
    SafetyConfigInvalid,
    /// There is no valid drive configuration.
    DriveNotConfigured,
    /// There is no valid motor feedback configuration.
    FeedbackNotConfigured,
    /// The phase source needs a Hall calibration that is missing or invalid.
    HallReferenceMissing,
    /// Braking at speed ramps on current, which needs a calibrated sensor.
    BrakeNeedsCalibration,
    /// A failsafe stopped the motor; acknowledge with Stopped, Coast or Brake.
    FailsafeLatched,
    /// No host link is active.
    LinkInactive,
    /// An affirmation arrived while the motor was not running.
    NotRunning,
    /// The drive must be stopped and idle: no calibration, detection or flash
    /// operation in progress.
    NotIdle,
}

impl MotorCommandOutcome {
    pub fn is_success(self) -> bool {
        matches!(self, Self::Applied | Self::AlreadyApplied)
    }
}

/// Device-local ownership/sequence guard for active drive commands. This is
/// deliberately not serialized: both the real ISR and virtual device use the
/// same policy implementation.
#[derive(Clone, Copy, Debug, Default)]
pub struct DriveOwnership {
    owner: Option<DriveOwner>,
}

#[derive(Clone, Copy, Debug)]
struct DriveOwner {
    session: DriveSessionId,
    last_seq: u32,
}

impl DriveOwnership {
    pub const fn new() -> Self {
        Self { owner: None }
    }

    pub fn authorize_affirm(
        self,
        session: DriveSessionId,
        seq: u32,
    ) -> Result<(), MotorCommandOutcome> {
        match self.owner {
            Some(owner) if owner.session != session => Err(MotorCommandOutcome::RejectedSourceBusy),
            Some(owner) if owner.last_seq == seq => Ok(()),
            _ => Err(MotorCommandOutcome::RejectedStale),
        }
    }

    pub fn authorize(self, request: MotorRequest) -> Result<(), MotorCommandOutcome> {
        let MotorCommand::SetMode(mode) = request.command else {
            return Ok(());
        };
        if !mode.needs_affirmation() {
            return Ok(());
        }
        let Some(owner) = self.owner else {
            return Ok(());
        };
        if owner.session != request.source_session {
            return Err(MotorCommandOutcome::RejectedSourceBusy);
        }
        if request.seq == owner.last_seq {
            return Err(MotorCommandOutcome::AlreadyApplied);
        }
        let delta = request.seq.wrapping_sub(owner.last_seq);
        if delta >= (1 << 31) {
            return Err(MotorCommandOutcome::RejectedStale);
        }
        Ok(())
    }

    pub fn record_applied(&mut self, request: MotorRequest) {
        self.owner = match request.command {
            MotorCommand::SetMode(mode) if mode.needs_affirmation() => Some(DriveOwner {
                session: request.source_session,
                last_seq: request.seq,
            }),
            MotorCommand::SetMode(_) | MotorCommand::EmergencyStop => None,
            MotorCommand::Affirm { .. } | MotorCommand::SetPhaseSource(_) => self.owner,
        };
    }

    pub fn release(&mut self) {
        self.owner = None;
    }
}

#[derive(Clone, Copy, Debug, Default, Serialize, Deserialize, Schema)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub struct MotorStatus {
    /// Whether this request was applied (or was an idempotent duplicate).
    pub outcome: MotorCommandOutcome,
    /// Current motor state
    pub state: MotorState,
    /// Current control mode
    pub mode: ControlMode,
    /// Number of active faults
    pub fault_count: u8,
}

// ============================================================================
// Streaming Telemetry Types (push-based via Topics)
// ============================================================================

/// High-frequency motor diagnostic telemetry (streamed at configurable rate).
///
/// **Raw-ADC diagnostic frame.** Carries the three phase-current shunt readings
/// as uncalibrated 12-bit ADC counts — no calibration, sign correction, or
/// anti-alias decimation — straight from the converter. The host applies
/// offset/sign/scale (per `BoardConfig`) and reconstructs iα/iβ/id/iq in
/// post-processing. The third shunt is kept (not reconstructed from
/// `−(ia+ib)`) so a per-phase current-sense fault stays visible in the raw
/// data. Frame/field rationale: docs/notes/rtt-telemetry-throughput.md §6.
///
/// `#[repr(C)]`, 18×u16/i16 = **36 bytes**, align 2, no padding → `Pod` clean.
/// This is the canonical RAM frame of the ISR queue and of the host's
/// decoded samples. Packed28 explicitly packs its fields on the wire and
/// shares seq/stride/ARR within each block. Change this contract together
/// with the host and ICD.
#[repr(C)]
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, Serialize, Deserialize, Schema)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
#[cfg_attr(feature = "runtime", derive(bytemuck::Pod, bytemuck::Zeroable))]
pub struct FastTelemetry {
    /// Phase A current — raw ADC counts (uncalibrated). Host reconstructs amps
    /// via `BoardConfig` (vref/counts/amp_gain/shunt) and the per-phase
    /// zero-current `dc_offsets`; `iα/iβ/id/iq` then follow from Clarke/Park.
    pub ia: u16,
    /// Phase B current — raw ADC counts
    pub ib: u16,
    /// Phase C current — raw ADC counts
    pub ic: u16,
    /// Bus voltage in **2 mV** units (u16 → 0..131 V, covers VESC classes).
    pub vbus: u16,
    /// Electrical angle, full-scale `u16` (0..2π). Needed host-side for Park.
    pub angle: u16,
    /// Independent Hall electrical angle; zero encoding means unavailable.
    #[serde(default)]
    pub hall_angle: HallAngle,
    /// D-axis commanded voltage (PI output, before PWM compensation) in
    /// **2 mV** units (i16 → ±65 V).
    /// Not reconstructable from currents (depends on PI integrator state).
    pub vd: i16,
    /// Q-axis commanded voltage (PI output) in **2 mV** units.
    pub vq: i16,
    /// Mechanical speed in **2 RPM** units (i16 → ±65534 RPM). The ACTIVE
    /// angle source's velocity (hall / observer / HFI / startup ramp — see
    /// `FocOutput::velocity_rad_s`); before 2026-07-06 this read the hall
    /// estimator unconditionally and showed 0 on sensorless boards while
    /// spinning. Still hard-0 whenever `pole_pairs` is unknown (0).
    pub rpm: i16,
    /// Sequence number — `u16` (FOC-cycle counter mod 65536). At 20 kHz wraps
    /// every ~3.3 s; loss detection uses `wrapping_sub` (unambiguous for gaps
    /// < 1.6 s); host accumulates deltas for the time axis on longer captures.
    pub seq: u16,
    /// Phase-terminal ADC counts for this cycle. `[u16::MAX; 3]` means absent.
    /// Scale/timing are declared by [`HardwareInfo::phase_voltage_info`].
    pub vphase_adc: [u16; 3],
    /// Timer compare registers read BEFORE this cycle's controller update.
    /// Includes previously programmed compensation and hardware duty clamping;
    /// these are register values, not measured gate waveforms.
    pub pwm_ccr: [u16; 3],
    /// Timer auto-reload value; zero means no PWM snapshot was supplied.
    pub pwm_arr: u16,
    /// Snapshot output enables: bits 0..2 = high-side A/B/C, 3..5 = low-side
    /// A/B/C, bit 6 = timer main output enable. Not inferred from duty values.
    pub pwm_enables: u16,
}

/// Hall angle with explicit absence in two bytes. Zero is unavailable;
/// 1..=65535 cover one electrical turn, about 0.0055° per step.
#[repr(transparent)]
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, Serialize, Deserialize, Schema)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
#[cfg_attr(feature = "runtime", derive(bytemuck::Pod, bytemuck::Zeroable))]
pub struct HallAngle(u16);

impl HallAngle {
    pub const fn from_encoded(value: u16) -> Self {
        Self(value)
    }

    pub const fn encoded(self) -> u16 {
        self.0
    }
}

/// Low-frequency system telemetry (streamed at configurable rate, default 10Hz)
///
/// Contains slowly-changing system health data. Firmware pushes this
/// at a lower rate since these values don't change rapidly.
#[derive(Clone, Copy, Debug, Default, Serialize, Deserialize, Schema)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub struct SlowTelemetry {
    /// DC bus voltage in millivolts
    pub vbus_mv: u32,
    /// FET temperature in 0.1°C units
    pub fet_temp_c_x10: i16,
    /// Motor temperature in 0.1°C units (0 if not available)
    pub motor_temp_c_x10: Option<i16>,
    /// Board temperature in 0.1°C units (0 if not available)
    pub board_temp_c_x10: i16,
    /// Current motor state
    pub motor_state: MotorState,
    /// Current control mode
    pub control_mode: ControlMode,
    /// Number of active faults
    pub fault_count: u8,
    /// Active phase source (Hall / Observer / HFI / crossovers)
    pub phase_source: PhaseSource,
    /// Monotonic sequence number
    pub seq: u32,
    // postcard struct fields are positional — append only.
    /// Live drive-side derating (percent of the configured limit, 100 =
    /// no derate) — "why does the board feel weak" at a glance
    pub derate_drive_pct: u8,
    /// Live brake-side derating (percent, 100 = no derate)
    pub derate_brake_pct: u8,
    /// Fault-registry generation. Lets consumers detect a lost/refined fault
    /// snapshot even when the number of active faults did not change.
    pub fault_generation: u32,
    /// Share of the brake's regen the supply takes (percent, 100 = all):
    /// below 100 the pack is full — the refused share is burned in the
    /// windings (dissipative braking) or, with that off, cut from the
    /// brake torque
    pub derate_regen_pct: u8,
    /// Speed of the active angle source, electrical (signed).
    pub velocity: ElectricalAngularVelocity,
    /// Measured q-axis current of the last control cycle.
    pub iq: ElectricCurrent,
    /// Why the motor last stopped, and how many stops nobody asked for.
    pub stop: StopInfo,
    pub failsafe: FailsafeState,
}

/// What ended the last run (one cause per run: the first stop after a drive
/// mode was applied).
// postcard encodes the variant index — append only.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, Serialize, Deserialize, Schema)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub enum StopCause {
    /// No run has ended since boot.
    #[default]
    None,
    /// A host or the remote asked for Stopped, Coast or Brake.
    Commanded,
    EmergencyStop,
    /// The command stream went stale while the motor ran.
    Deadman,
    /// The host link dropped while the motor ran.
    LinkLost,
    /// A stopping or Kill fault (the most severe one active).
    Fault(FaultCategory),
    /// The control step failed.
    StepError(StepErrorKind),
}

#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize, Schema)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub enum StepErrorKind {
    NotCalibrated,
    Overcurrent,
    SourceLimit,
}

#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, Serialize, Deserialize, Schema)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub struct StopInfo {
    pub cause: StopCause,
    /// Runs since boot that ended without being asked to (not Commanded or
    /// EmergencyStop).
    pub unsolicited: u16,
}

/// Where the failsafe stands.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, Serialize, Deserialize, Schema)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub enum FailsafeState {
    #[default]
    Idle,
    /// The stop sequence is carrying the motor.
    Stopping,
    /// The failsafe stopped the motor; a safe mode (Stopped, Coast, Brake)
    /// must acknowledge it before a drive mode is accepted.
    Latched,
}

// TODO: EnergyTelemetry — add when energy tracking is implemented
// Will include: amp_hours, amp_hours_charged, watt_hours, watt_hours_charged,
// tachometer (electrical revolutions). Streamed at ~1 Hz.

/// Requested fast telemetry rate, a host command. The host arms a Packed28
/// session at this rate (`RawTelemetryRequest::Arm`) or stops it with 0; the
/// device does not stream until a session is armed. Slow telemetry is
/// poll-based (host controls the rate).
#[derive(Clone, Copy, Debug, Default, Serialize, Deserialize, Schema)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub struct TelemetryConfig {
    /// Desired fast telemetry rate in Hz. 0 = stop streaming.
    /// Device computes the closest achievable rate from FOC frequency.
    pub fast_hz: u16,
}

/// One control/sequence cycle expressed in source-clock ticks.
///
/// Hardware uses its declared HAL timer clock and programmed period (including
/// prescaler), not the requested integer PWM rate. Simulation can use
/// [`Self::from_hz`]. This describes configured timing, not proof that every ADC
/// interrupt was serviced or that the source oscillator is absolutely calibrated.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, Serialize, Deserialize, Schema)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub struct ControlTiming {
    pub clock_hz: u32,
    pub period_ticks: u32,
}

impl ControlTiming {
    pub const fn from_hz(hz: u32) -> Self {
        Self {
            clock_hz: hz,
            period_ticks: 1,
        }
    }

    pub const fn is_valid(self) -> bool {
        self.clock_hz > 0 && self.period_ticks > 0
    }

    /// One control period.
    pub fn dt(self) -> Time {
        seconds(self.period_ticks as f32 / self.clock_hz as f32)
    }

    pub fn frequency_hz(self) -> f32 {
        self.clock_hz as f32 / self.period_ticks as f32
    }

    /// Integer floor for display/pacing; precision consumers use the ratio.
    pub fn stream_hz(self, decimation: u32) -> u16 {
        let divisor = u64::from(self.period_ticks) * u64::from(decimation);
        (u64::from(self.clock_hz).checked_div(divisor).unwrap_or(0)).min(u64::from(u16::MAX)) as u16
    }
}

/// Applied fast telemetry timing, carried by every raw session ACK (ICD v9).
#[derive(Clone, Copy, Debug, Default, Serialize, Deserialize, Schema)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub struct TelemetryConfigAck {
    /// Derived fast rate rounded down to whole Hz. Use the ratio below for time.
    pub actual_fast_hz: u16,
    /// FOC cycles between published samples; `None` = streaming disabled.
    pub decimation_m: Option<NonZeroU32>,
    pub control_timing: ControlTiming,
}

/// Application protocol version. Bump on ANY breaking ICD change — wire *shape*
/// (already enforced fail-closed by ergot's schema-hashed keys) OR *semantics*
/// (units/meaning of a field whose type is unchanged, which the key hash cannot
/// see). The device reports it in [`HardwareInfo::proto_version`]; the host
/// requires an exact match before exposing the connection. The bootstrap
/// response shape itself is frozen so a future semantic version mismatch still
/// reaches this field instead of merely changing the schema-hashed endpoint
/// key. See `docs/notes/protocol-versioning.md`.
///
/// v24: physical fields are typed `uom` quantities in SI base units and lose
/// their unit suffixes (`max_iq_a` -> `max_iq`, `resistance_ohm` ->
/// `resistance`, ...). Wire bytes per value are unchanged, but field renames
/// change schema keys. Speeds formerly in eRPM (`openloop_erpm`,
/// `flux_target_erpm`, `interp_min_erpm`) are now electrical rad/s. The
/// frozen bootstrap (`HardwareInfo`, `BoardCalib`) keeps its field names.
/// Config "unset" values are `Option`s instead of sentinels: current limits
/// (`None` = inherit / unlimited, where `< 0` and `0` used to say so), the
/// motor's manual current ceiling, power-loss class and fundamental
/// inductances, the failsafe brake current, the velocity loop's ramp limit
/// (`None` = no ramp) and the derating speed ceilings and ramps (`None` =
/// off; ramps are `{start, end}` pairs). The telemetry ack's
/// `decimation_m` is `None` when streaming is off (was `0`). PI gains (stored and the detection override in
/// `ControlMode::OpenLoop`) are typed Ω and Ω/s.
/// Raw telemetry sessions carry only Packed28: `RawEncoding` keeps that one
/// variant (postcard index 0, was 3), the in-block tag stays 3, other tags
/// and the full-width fallback flag are rejected.
/// `RawTelemetryRequest::Arm` gains `max_block_bytes`, the largest block the
/// requester's link carries in one frame.
/// Sessions are the only fast telemetry: the `telemetry/fast` broadcast
/// (`FastTelemetryBatch`) and `TelemetryConfigEndpoint` are removed.
/// `FaultCategory` gains `ConfigCorrupt` (index 11, Warning); config
/// snapshots report `valid: false` for any group whose record was unreadable.
/// `FaultCategory` also gains `ObserverNonFinite` (index 12, Warning).
/// New endpoints: `req/diag` (`DiagEndpoint`: ISR windows, totals since boot,
/// reset flags, the crash record) on the controller and `req/bridge_diag`
/// (`BridgeDiagEndpoint`: link counters and the bridge's own crash record)
/// on the bridge.
/// The C5 bridge can serve `cmd/swd_probe` to arm or disarm wireless SWD
/// and `cmd/bridge_ota` for app-slot updates, over any of its links, and
/// publishes bridge logs on Ergot's standard formatted-log topic.
/// The bridge carries Ergot over Wi-Fi as COBS frames on one TCP connection
/// and reports that link and its radio heap in `req/bridge_diag`.
/// `MotorCommandOutcome::RejectedSafety` carries a `SafetyReason` naming the
/// gate that refused the command.
/// `SlowTelemetry` gains `velocity`, `iq`, `stop` (`StopInfo`: the cause of
/// the last run's end and a count of unrequested stops) and `failsafe`.
/// `FaultInfo.details: String<128>` becomes `detail: FaultDetail` (typed
/// values; clients format them), and `FaultRequest::History` pages the
/// per-category history since boot.
/// `DiagRequest::Startup` answers the sensorless start counters and the
/// trace of the last start (`StartupDiag`).
/// The bridge serves `cmd/swd_flash`: it takes a controller image into its
/// PSRAM and programs it over SWD itself.
pub const ICD_PROTO_VERSION: u16 = 24;

/// Current feedback and host enrichment use all three measured shunts.
pub const CAP_THREE_SHUNT_CURRENT: u32 = 1 << 0;

/// Raw phase capture and its descriptor in the bootstrap extension bytes.
pub const CAP_PHASE_VOLTAGE_CAPTURE: u32 = 1 << 1;
/// Captured phase voltages have hardware RC filtering enabled.
pub const CAP_PHASE_VOLTAGE_FILTERED: u32 = 1 << 2;
/// Telemetry carries ARR for an unprescaled center-aligned carrier with
/// one FOC iteration per period of `2 * ARR` timer ticks.
pub const CAP_PWM_TIMING_FROM_ARR: u32 = 1 << 3;

/// Static acquisition metadata. The existing fixed-size bootstrap extension
/// carries divider f32 LE in bytes 0..4 and current-to-voltage sample offset
/// u32 LE in bytes 4..8. It is valid only with CAP_PHASE_VOLTAGE_CAPTURE.
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
pub struct PhaseVoltageInfo {
    pub divider_ratio: f32,
    pub current_to_voltage_ns: u32,
    pub filtered: bool,
}

/// Which phase-current channels are valid inputs to the Clarke transform.
/// This is a hardware property, independent of calibration offsets and gains.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, Serialize, Deserialize, Schema)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub enum CurrentSenseTopology {
    /// A and B measured; C may be unused. Retains the two-input transform.
    #[default]
    TwoShunt,
    /// A, B and C independently measured and valid at the sampling instant.
    ThreeShunt,
}

impl CurrentSenseTopology {
    pub const fn capability_bits(self) -> u32 {
        match self {
            Self::TwoShunt => 0,
            Self::ThreeShunt => CAP_THREE_SHUNT_CURRENT,
        }
    }

    pub const fn from_capabilities(capabilities: u32) -> Self {
        if capabilities & CAP_THREE_SHUNT_CURRENT != 0 {
            Self::ThreeShunt
        } else {
            Self::TwoShunt
        }
    }
}

/// Stable marker at the front of every [`HardwareInfo`] bootstrap response.
pub const ICD_BOOTSTRAP_MAGIC: [u8; 4] = *b"OXIC";

/// Hardware information returned on initial handshake
#[derive(Clone, Debug, Serialize, Deserialize, Schema)]
pub struct HardwareInfo {
    /// Stable bootstrap marker ([`ICD_BOOTSTRAP_MAGIC`]).
    pub bootstrap_magic: [u8; 4],
    /// Application protocol version ([`ICD_PROTO_VERSION`]) — host requires an
    /// exact match.
    pub proto_version: u16,
    /// Feature bits. New optional protocol behavior must consume a bit here,
    /// not change this bootstrap struct's schema.
    pub capabilities: u32,
    /// Reserved bootstrap extension bytes. Keep the array length fixed.
    pub reserved: [u8; 8],
    /// Hardware identifier (e.g., "B-G431B-ESC1")
    pub hw: String<32>,
    /// Software version (e.g., "oxifoc-0.1.0")
    pub sw: String<32>,
    /// MCU chip name (e.g., "STM32G431CB")
    pub mcu: String<32>,
    /// 96-bit unique device ID (STM32 UID, hex-encoded)
    pub uuid: String<32>,
    /// Requested/nominal FOC frequency. The telemetry ACK carries actual timing.
    pub foc_freq_hz: u32,
    /// Hardware peak current limit in Amps
    pub max_current_a: ElectricCurrent,
    /// Static current-sense / vbus constants for host-side telemetry
    /// enrichment (raw frame → engineering units). See [`BoardCalib`].
    pub calib: BoardCalib,
}

impl Default for HardwareInfo {
    fn default() -> Self {
        Self {
            bootstrap_magic: ICD_BOOTSTRAP_MAGIC,
            proto_version: ICD_PROTO_VERSION,
            capabilities: 0,
            reserved: [0; 8],
            hw: String::new(),
            sw: String::new(),
            mcu: String::new(),
            uuid: String::new(),
            foc_freq_hz: 0,
            max_current_a: amps(0.0),
            calib: BoardCalib::default(),
        }
    }
}

impl HardwareInfo {
    /// Describe phase acquisition without changing the frozen bootstrap schema.
    pub fn set_phase_voltage_info(&mut self, info: PhaseVoltageInfo) {
        self.reserved[..4].copy_from_slice(&info.divider_ratio.to_le_bytes());
        self.reserved[4..].copy_from_slice(&info.current_to_voltage_ns.to_le_bytes());
        self.capabilities |= CAP_PHASE_VOLTAGE_CAPTURE;
        self.capabilities &= !CAP_PHASE_VOLTAGE_FILTERED;
        if info.filtered {
            self.capabilities |= CAP_PHASE_VOLTAGE_FILTERED;
        }
    }

    /// Decode only explicitly advertised, physically meaningful phase scaling.
    pub fn phase_voltage_info(&self) -> Option<PhaseVoltageInfo> {
        if self.capabilities & CAP_PHASE_VOLTAGE_CAPTURE == 0 {
            return None;
        }
        let divider_ratio = f32::from_le_bytes([
            self.reserved[0],
            self.reserved[1],
            self.reserved[2],
            self.reserved[3],
        ]);
        if !divider_ratio.is_finite() || divider_ratio <= 0.0 {
            return None;
        }
        Some(PhaseVoltageInfo {
            divider_ratio,
            current_to_voltage_ns: u32::from_le_bytes([
                self.reserved[4],
                self.reserved[5],
                self.reserved[6],
                self.reserved[7],
            ]),
            filtered: self.capabilities & CAP_PHASE_VOLTAGE_FILTERED != 0,
        })
    }
}

/// Static board electrical constants the host needs to reconstruct engineering
/// units from the raw [`FastTelemetry`] frame (ADC counts → amps, raw bus →
/// volts). Compile-time per board; carried once at connect. Combined host-side
/// with the (dynamic) `dc_offsets` calibration and `pole_pairs` to build the
/// enrichment context. See [`crate::foc::telemetry`] and the design note
/// `docs/notes/telemetry-enrichment.md`.
///
/// This is the wire projection of the current-sense/vbus fields of
/// [`crate::foc::config::BoardConfig`] (its literal `calib` sub-struct field —
/// one definition, no bridging copy); it is intentionally NOT the whole
/// `BoardConfig` (fault thresholds, phase-sense, etc. are firmware-internal).
#[derive(Clone, Copy, Debug, Default, PartialEq, Serialize, Deserialize, Schema)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub struct BoardCalib {
    /// Shunt resistance in Ohms.
    pub shunt_ohms: ElectricalResistance,
    /// Current amplifier gain (V/V).
    pub amp_gain: f32,
    /// ADC reference voltage in millivolts.
    pub adc_vref_mv: u32,
    /// Maximum ADC count (e.g. 4095 for 12-bit).
    pub adc_max_counts: u16,
    /// Current-sense sign inversion (low-side shunts, MCSDK convention).
    pub invert_current_sign: bool,
    /// VBUS divider ratio (Vbus = Vsense · ratio). Not needed to decode the
    /// frame's `vbus` (already post-divider mV) — carried for completeness.
    pub vbus_divider_ratio: f32,
}

// ============================================================================
// Fault Protocol Types
// ============================================================================

/// Maximum number of faults that can be returned in a response
pub const MAX_FAULT_RESPONSE: usize = 8;

/// Fault management request.
#[derive(Clone, Debug, Default, PartialEq, Serialize, Deserialize, Schema)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub enum FaultRequest {
    /// Query all active faults
    #[default]
    Query,
    /// Clear against an exact observed registry generation. The request ID
    /// makes a lost-response retry unable to clear a later re-occurrence.
    Clear(Keyed<FaultClear>),
    // postcard encodes the variant index — append only.
    /// Read the history since boot from this category index on.
    History { start: u8 },
}

#[derive(Clone, Copy, Debug, Eq, PartialEq, Serialize, Deserialize, Schema)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub enum FaultClearTarget {
    Category(FaultCategory),
    All,
}

#[derive(Clone, Copy, Debug, Eq, PartialEq, Serialize, Deserialize, Schema)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub struct FaultClear {
    pub expected_generation: u32,
    pub target: FaultClearTarget,
}

/// A complete fault-registry snapshot. Topics carry snapshots rather than
/// deltas, and `generation` lets a consumer prove whether it missed one.
#[derive(Clone, Debug, Default, PartialEq, Serialize, Deserialize, Schema)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub struct FaultSnapshot {
    /// Increments on every actual add, refinement, or clear.
    pub generation: u32,
    /// List of active faults with details (at most `MAX_FAULT_RESPONSE`)
    pub faults: Vec<FaultInfo, MAX_FAULT_RESPONSE>,
    /// Total active faults in the registry; `total > faults.len()` means
    /// the list above is truncated.
    pub total: u8,
}

/// Fault endpoint response. A conflict carries the current snapshot so the
/// host can refresh its UI without a second round trip, but must not report
/// the clear as successful.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize, Schema)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub enum FaultResponse {
    Snapshot(FaultSnapshot),
    Cleared {
        req_id: ReqId,
        snapshot: FaultSnapshot,
    },
    Conflict(FaultSnapshot),
    History(crate::foc::fault::FaultHistory),
}

// ============================================================================
// Motor Detection Protocol Types
// ============================================================================

/// Motor detection request from host.
///
/// Motor detection request — one step per request.
///
/// Each step is independent. GUI provides all required parameters explicitly
/// (e.g., resistance from a previous measurement or from saved config).
/// PI gains are computed on the host side from R and L (like VESC Tool).
// PartialEq: the device-side dedup cache verifies the request payload, not
// just the ReqId — see runtime/detect.rs.
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize, Schema)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub enum DetectRequest {
    /// Measure phase-to-neutral resistance.
    MeasureResistance {
        /// Max power dissipation during test (W). Controls safe test current.
        max_power_loss: Power,
        /// Advanced override, further limiting excitation in amps.
        current_limit: Option<ElectricCurrent>,
    },
    /// Measure d/q-axis inductance via HFI.
    MeasureInductance {
        /// Max power dissipation during test (W).
        max_power_loss: Power,
        /// Advanced override, further limiting peak DC + AC current.
        current_limit: Option<ElectricCurrent>,
        /// Previously measured resistance (Ω). GUI provides this.
        resistance: ElectricalResistance,
    },
    /// Measure flux linkage via open-loop spin.
    MeasureFlux {
        /// Max power dissipation during test (W).
        max_power_loss: Power,
        /// Advanced override, further limiting spin-up current.
        current_limit: Option<ElectricCurrent>,
        /// Previously measured resistance (Ω). GUI provides this.
        resistance: ElectricalResistance,
        /// Previously measured average inductance (H). Trims the ωL·i
        /// reactance term of the back-EMF-vector method.
        inductance: Inductance,
        /// Number of pole pairs.
        pole_pairs: u8,
        /// Open-loop ERPM for spin-up.
        openloop_speed: ElectricalAngularVelocity,
    },
    /// Calibrate Hall sensors by sweeping electrical angle.
    /// Needs a measured resistance so the sweep current can be derived
    /// from the power class like every other step (the old parameterless
    /// variant hardcoded 2 A — too weak to drag a heavy outrunner rotor
    /// through the sweep, found on the Flipsky 5065, 2026-07-08).
    CalibrateHall {
        /// Max power dissipation during the sweep (W).
        max_power_loss: Power,
        /// Advanced override, further limiting the alignment current.
        current_limit: Option<ElectricCurrent>,
        /// Previously measured resistance (Ω). GUI/CLI provides this.
        resistance: ElectricalResistance,
    },
    /// Measure raw current-sensor zero offsets without applying them.
    MeasureCurrentOffsets {
        method: CurrentOffsetMethod,
        /// Fresh ADC samples accumulated per reported phase.
        samples_per_channel: u16,
        /// Required acknowledgement for the all-phases-at-50% topology.
        stationary_confirmed: bool,
    },
}

impl DetectRequest {
    /// Current cap requested for the measurement, in addition to active limits.
    pub fn current_limit(self) -> Option<ElectricCurrent> {
        match self {
            Self::MeasureResistance { current_limit, .. }
            | Self::MeasureInductance { current_limit, .. }
            | Self::MeasureFlux { current_limit, .. }
            | Self::CalibrateHall { current_limit, .. } => current_limit,
            Self::MeasureCurrentOffsets { .. } => None,
        }
    }
}

/// Motor detection response — matches the request step.
#[derive(Clone, Copy, Debug, Serialize, Deserialize, Schema)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub enum DetectResponse {
    /// Resistance measurement result.
    Resistance {
        /// Phase-to-neutral resistance (Ohms)
        resistance: ElectricalResistance,
    },
    /// Inductance measurement result.
    Inductance {
        /// d-axis inductance (Henries)
        inductance_d: Inductance,
        /// q-axis inductance (Henries)
        inductance_q: Inductance,
    },
    /// Flux linkage measurement result.
    FluxLinkage {
        /// Flux linkage (Weber)
        flux_linkage: MagneticFlux,
        /// Motor Kv (RPM/V)
        kv_rpm_per_v: f32,
    },
    /// Candidate only; installation requires an explicit configuration write.
    HallCalibrated(measurement::HallCalibrationConfig),
    /// Raw current-sensor offset measurement.
    CurrentOffsets(CurrentOffsetReport),
    /// Step failed.
    Error(DetectError),
}

/// Wire-friendly detection error.
#[derive(Clone, Copy, Debug, Serialize, Deserialize, Schema)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub enum DetectError {
    /// Motor not responding (open circuit, disconnected)
    MotorNotResponding,
    /// Measured value outside physical range
    OutOfRange,
    /// Detection timed out
    Timeout,
    /// Hardware fault during measurement
    HardwareFault,
    /// Not enough valid samples collected
    InsufficientSamples,
    /// Measurement too noisy
    LowConfidence,
    /// Prerequisite measurement not done (e.g., inductance without resistance)
    MissingPrerequisite,
    /// Another actuator/flash operation owns the device.
    Busy,
    /// The requested topology is unsafe under the observed conditions.
    Unsafe,
    /// Inverter-input current estimate exceeded the commissioning source envelope.
    SourceLimited,
    /// The caller reused an operation key with a different request.
    KeyConflict,
    /// The operation was cancelled and actuator cleanup completed.
    Cancelled,
}

// ============================================================================
// Configuration Protocol Types (require storage feature)
// ============================================================================

#[cfg(feature = "storage")]
pub use config_types::*;

#[cfg(feature = "storage")]
mod config_types {
    use crate::drive_setup::DriveSetup;
    use crate::storage::{
        BoardCalibrationConfig, CurrentLimitsConfig, DcOffsetsConfig, DeratingConfig,
        FailsafeConfigStored, HallCalibrationConfig, HallTuningConfig, MotorFeedbackConfig,
        MotorParamsConfig, MotorTemperatureConfig, PiGainsConfig, PwmConfigStored,
        VelocityLoopConfig, VoltageFeedforwardConfig, VoltageLimitsConfig,
    };

    use super::*;
    use crate::motor::drive::DriveConfig;

    /// Configuration request from host.
    #[derive(Clone, Debug, PartialEq, Serialize, Deserialize, Schema)]
    #[cfg_attr(feature = "defmt", derive(defmt::Format))]
    pub enum ConfigRequest {
        /// Read a live config group with its revision and persistence state.
        Read(ConfigGroupId),
        /// Apply a live setting or stage a boot setting in RAM. No flash access.
        Apply(Keyed<ConfigApply>),
        /// Persist the current live value of one group.
        Persist(Keyed<ConfigPersist>),
        /// Reset all config to defaults (erase flash)
        ResetAll(Keyed<u64>),
        SaveDriveSetup(Keyed<SaveDriveSetup>),
    }

    #[derive(Clone, Debug, PartialEq, Serialize, Deserialize, Schema)]
    #[cfg_attr(feature = "defmt", derive(defmt::Format))]
    pub struct SaveDriveSetup {
        pub session: measurement::SessionId,
        pub setup: DriveSetup,
    }

    /// Config group identifier for read requests
    #[derive(Clone, Copy, Debug, Eq, PartialEq, Serialize, Deserialize, Schema)]
    #[cfg_attr(feature = "defmt", derive(defmt::Format))]
    pub enum ConfigGroupId {
        MotorParams,
        HallCalibration,
        DcOffsets,
        CurrentLimits,
        VoltageLimits,
        PwmConfig,
        PiGains,
        HallTuning,
        Failsafe,
        Velocity,
        // postcard encodes the variant index — append only.
        Derating,
        BoardCalibration,
        VoltageFeedforward,
        MotorTemperature,
        Drive,
        MotorFeedback,
    }

    impl ConfigGroupId {
        pub const COUNT: usize = Self::MotorFeedback as usize + 1;
        pub const ALL: [Self; Self::COUNT] = [
            Self::MotorParams,
            Self::HallCalibration,
            Self::DcOffsets,
            Self::CurrentLimits,
            Self::VoltageLimits,
            Self::PwmConfig,
            Self::PiGains,
            Self::HallTuning,
            Self::Failsafe,
            Self::Velocity,
            Self::Derating,
            Self::BoardCalibration,
            Self::VoltageFeedforward,
            Self::MotorTemperature,
            Self::Drive,
            Self::MotorFeedback,
        ];

        pub const fn index(self) -> usize {
            self as usize
        }

        #[cfg(feature = "runtime")]
        pub(crate) const fn is_setup_component(self) -> bool {
            matches!(
                self,
                Self::MotorParams
                    | Self::HallCalibration
                    | Self::CurrentLimits
                    | Self::MotorFeedback
            )
        }
    }

    impl ConfigValue {
        pub const fn group(&self) -> ConfigGroupId {
            match self {
                Self::MotorParams(_) => ConfigGroupId::MotorParams,
                Self::CurrentLimits(_) => ConfigGroupId::CurrentLimits,
                Self::VoltageLimits(_) => ConfigGroupId::VoltageLimits,
                Self::PwmConfig(_) => ConfigGroupId::PwmConfig,
                Self::PiGains(_) => ConfigGroupId::PiGains,
                Self::HallTuning(_) => ConfigGroupId::HallTuning,
                Self::HallCalibration(_) => ConfigGroupId::HallCalibration,
                Self::DcOffsets(_) => ConfigGroupId::DcOffsets,
                Self::Failsafe(_) => ConfigGroupId::Failsafe,
                Self::Velocity(_) => ConfigGroupId::Velocity,
                Self::Derating(_) => ConfigGroupId::Derating,
                Self::BoardCalibration(_) => ConfigGroupId::BoardCalibration,
                Self::VoltageFeedforward(_) => ConfigGroupId::VoltageFeedforward,
                Self::MotorTemperature(_) => ConfigGroupId::MotorTemperature,
                Self::Drive(_) => ConfigGroupId::Drive,
                Self::MotorFeedback(_) => ConfigGroupId::MotorFeedback,
            }
        }
    }

    #[derive(Clone, Debug, PartialEq, Serialize, Deserialize, Schema)]
    #[cfg_attr(feature = "defmt", derive(defmt::Format))]
    pub struct ConfigApply {
        pub expected_revision: u32,
        pub boot_epoch: u64,
        pub write: ConfigValue,
    }

    #[derive(Clone, Copy, Debug, Eq, PartialEq, Serialize, Deserialize, Schema)]
    #[cfg_attr(feature = "defmt", derive(defmt::Format))]
    pub struct ConfigPersist {
        pub group: ConfigGroupId,
        pub expected_revision: u32,
        pub boot_epoch: u64,
    }

    /// Typed group value used for configuration reads, applies and saves.
    #[derive(Clone, Debug, PartialEq, Serialize, Deserialize, Schema)]
    #[cfg_attr(feature = "defmt", derive(defmt::Format))]
    pub enum ConfigValue {
        MotorParams(MotorParamsConfig),
        CurrentLimits(CurrentLimitsConfig),
        VoltageLimits(VoltageLimitsConfig),
        PwmConfig(PwmConfigStored),
        PiGains(PiGainsConfig),
        HallTuning(HallTuningConfig),
        HallCalibration(HallCalibrationConfig),
        DcOffsets(DcOffsetsConfig),
        Failsafe(FailsafeConfigStored),
        Velocity(VelocityLoopConfig),
        Derating(DeratingConfig),
        BoardCalibration(BoardCalibrationConfig),
        VoltageFeedforward(VoltageFeedforwardConfig),
        MotorTemperature(MotorTemperatureConfig),
        Drive(DriveConfig),
        MotorFeedback(MotorFeedbackConfig),
    }

    #[derive(Clone, Debug, PartialEq, Serialize, Deserialize, Schema)]
    #[cfg_attr(feature = "defmt", derive(defmt::Format))]
    pub struct ConfigSnapshot {
        pub group: ConfigGroupId,
        pub revision: u32,
        pub boot_epoch: u64,
        /// True only when flash contains this exact live revision.
        pub persisted: bool,
        /// False when a stored calibration could not be decoded or validated.
        pub valid: bool,
        pub value: Option<ConfigValue>,
        /// Resolved values for settings whose effective values depend on the board or motor.
        pub effective: Option<ConfigValue>,
        /// Default editable policy, when it differs from the resolved value.
        pub default: Option<ConfigValue>,
    }

    /// Configuration response
    #[derive(Clone, Debug, PartialEq, Serialize, Deserialize, Schema)]
    #[cfg_attr(feature = "defmt", derive(defmt::Format))]
    #[expect(
        clippy::large_enum_variant,
        reason = "configuration snapshots are sent without an embedded allocator"
    )]
    pub enum ConfigResponse {
        Snapshot(ConfigSnapshot),
        Applied {
            req_id: ReqId,
            revision: u32,
        },
        Persisted {
            req_id: ReqId,
            revision: u32,
        },
        Reset,
        /// Flash operation failed
        Error,
        /// Refused: motor is running. Flash writes stall the chip (sector
        /// erase takes up to seconds on F405) and would glitch the FOC loop.
        Busy,
        // postcard encodes the variant index — append new variants below,
        // never reorder the ones above.
        /// Refused: the written value fails boundary validation (e.g. the
        /// current-limits headroom rule, `CurrentLimitsConfig::is_coherent`).
        Invalid,
        /// The expected revision is stale; re-read before retrying.
        Conflict {
            current_revision: u32,
        },
        /// Persistence is unavailable on this baked-config firmware profile.
        Unsupported,
        /// Record is durable, but live installation failed. Drive stays inhibited.
        SetupRequiresRestart {
            req_id: ReqId,
        },
        /// Accepted into RAM as a setting for the next boot.
        Staged {
            req_id: ReqId,
            revision: u32,
        },
        /// Reset could not complete; reload flash before enabling the drive.
        ResetRequiresRestart,
    }
}

// ============================================================================
// Conversion helpers
// ============================================================================

impl MotorState {
    /// Convert from u8 (for atomic storage)
    pub fn from_u8(val: u8) -> Self {
        match val {
            0 => Self::Stopped,
            1 => Self::Running,
            _ => Self::Error,
        }
    }

    /// Convert to u8 (for atomic storage)
    pub fn to_u8(self) -> u8 {
        match self {
            Self::Stopped => 0,
            Self::Running => 1,
            Self::Error => 2,
        }
    }
}

#[cfg(test)]
mod tests {
    use crate::units::amps;
    #[test]
    fn control_timing_keeps_fractional_rate_and_explicit_decimation() {
        let timing = ControlTiming {
            clock_hz: 167_835_842,
            period_ticks: 8_390,
        };
        assert!(timing.is_valid());
        assert_eq!(timing.stream_hz(1), 20_004);
        assert_eq!(timing.stream_hz(4), 5_001);
        assert_eq!(timing.stream_hz(0), 0);
        assert_near!(f64::from(timing.dt().value), 8390.0 / 167_835_842.0, 1e-11);
        assert_near!(timing.frequency_hz() * timing.dt().value, 1.0, 1e-6);
        assert_eq!(ControlTiming::from_hz(20_000).stream_hz(4), 5_000);
        assert!(!ControlTiming::default().is_valid());
        assert_eq!(ControlTiming::default().stream_hz(1), 0);
        assert_eq!(
            ControlTiming {
                clock_hz: u32::MAX,
                period_ticks: u32::MAX
            }
            .stream_hz(u32::MAX),
            0
        );
    }

    use super::*;

    #[test]
    fn test_motor_state_conversion() {
        assert_eq!(MotorState::from_u8(0), MotorState::Stopped);
        assert_eq!(MotorState::from_u8(1), MotorState::Running);
        assert_eq!(MotorState::from_u8(2), MotorState::Error);
        assert_eq!(MotorState::from_u8(255), MotorState::Error);

        assert_eq!(MotorState::Stopped.to_u8(), 0);
        assert_eq!(MotorState::Running.to_u8(), 1);
        assert_eq!(MotorState::Error.to_u8(), 2);
    }

    fn motor_request(session: u64, seq: u32, command: MotorCommand) -> MotorRequest {
        MotorRequest {
            source_session: session,
            seq,
            command,
        }
    }

    #[test]
    fn active_drive_is_source_owned_and_sequence_checked() {
        let active = |session, seq| {
            motor_request(
                session,
                seq,
                MotorCommand::SetMode(ControlMode::CurrentControl {
                    iq_target: amps(1.0),
                    id_target: amps(0.0),
                }),
            )
        };
        let mut ownership = DriveOwnership::new();
        ownership.record_applied(active(7, 10));

        assert_eq!(ownership.authorize(active(7, 11)), Ok(()));
        assert_eq!(
            ownership.authorize(active(7, 10)),
            Err(MotorCommandOutcome::AlreadyApplied)
        );
        assert_eq!(
            ownership.authorize(active(7, 9)),
            Err(MotorCommandOutcome::RejectedStale)
        );
        assert_eq!(
            ownership.authorize(active(8, 1)),
            Err(MotorCommandOutcome::RejectedSourceBusy)
        );
    }

    #[test]
    fn safe_and_emergency_commands_ignore_and_release_drive_owner() {
        let active = motor_request(
            7,
            u32::MAX,
            MotorCommand::SetMode(ControlMode::CurrentControl {
                iq_target: amps(1.0),
                id_target: amps(0.0),
            }),
        );
        let mut ownership = DriveOwnership::new();
        ownership.record_applied(active);

        for command in [
            MotorCommand::SetMode(ControlMode::Stopped),
            MotorCommand::SetMode(ControlMode::Coast),
            MotorCommand::SetMode(ControlMode::Brake),
            MotorCommand::EmergencyStop,
        ] {
            let safe = motor_request(99, 0, command);
            assert_eq!(ownership.authorize(safe), Ok(()));
            let mut released = ownership;
            released.record_applied(safe);
            assert_eq!(
                released.authorize(motor_request(
                    8,
                    0,
                    MotorCommand::SetMode(ControlMode::CurrentControl {
                        iq_target: amps(1.0),
                        id_target: amps(0.0),
                    })
                )),
                Ok(())
            );
        }

        assert_eq!(
            ownership.authorize(motor_request(7, 0, active.command)),
            Ok(())
        );
        assert_eq!(
            ownership.authorize(motor_request(7, u32::MAX - 1, active.command)),
            Err(MotorCommandOutcome::RejectedStale)
        );
        assert_eq!(
            ownership.authorize(motor_request(7, (1 << 31) - 1, active.command)),
            Err(MotorCommandOutcome::RejectedStale)
        );
    }

    #[test]
    fn phase_descriptor_requires_capability_and_valid_scale() {
        let mut hw = HardwareInfo::default();
        assert_eq!(hw.phase_voltage_info(), None);
        let info = PhaseVoltageInfo {
            divider_ratio: 18.727272,
            current_to_voltage_ns: 2571,
            filtered: true,
        };
        hw.set_phase_voltage_info(info);
        assert_eq!(hw.phase_voltage_info(), Some(info));
        hw.set_phase_voltage_info(PhaseVoltageInfo {
            filtered: false,
            ..info
        });
        assert!(!hw.phase_voltage_info().unwrap().filtered);
        for invalid in [f32::NAN, f32::INFINITY, -1.0, 0.0] {
            hw.set_phase_voltage_info(PhaseVoltageInfo {
                divider_ratio: invalid,
                ..info
            });
            assert_eq!(hw.phase_voltage_info(), None);
        }
    }
}

pub mod commissioning;
/// Controller diagnostics: ISR timing windows, totals since boot, reset cause.
pub mod diag;
/// Session-scoped motor measurement commands.
pub mod measurement;

/// BLE pairing management served by the bridge.
pub mod pairing;

/// Arming of the bridge's wireless SWD probe.
pub mod swd_probe;

/// Over-the-air updates of the bridge firmware.
pub mod bridge_ota;

/// Programming the controller's flash from the bridge over SWD.
pub mod swd_flash;

/// CMSIS-DAP packets to the bridge's SWD probe over Ergot.
pub mod swd_dap;
