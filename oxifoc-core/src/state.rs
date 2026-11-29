//! Motor state management
//!
//! This module provides centralized state management for motor control.
//! Platforms instantiate the state with their own fault types.

#[cfg(feature = "storage")]
pub mod model;

use core::cell::RefCell;

use crate::isr_log;
use core::sync::atomic::{AtomicBool, Ordering};

use critical_section::Mutex as CriticalSectionMutex;
use embassy_sync::blocking_mutex::raw::CriticalSectionRawMutex;
use embassy_sync::signal::Signal;
use embassy_sync::waitqueue::AtomicWaker;

use crate::foc::controller::{CurrentKi, CurrentKp, Decoupling, FocOutput};
#[cfg(feature = "offset-diagnostics")]
use crate::foc::current_offset::CurrentOffsetRequest;
use crate::foc::current_offset::{CurrentOffsetError, CurrentOffsetReport};
#[cfg(feature = "detection")]
use crate::foc::detection::excitation::{BurstSample, Excitation};
#[cfg(feature = "detection")]
use crate::foc::detection::{DetectionError, excitation};
use crate::foc::fault::{FaultCategory, FaultRegistry, PlatformFault};
use crate::foc::phase::{PhaseProvider, PhaseSource};
use crate::foc::pwm::PhasePwm;
use crate::foc::sensors::{AdcSnapshot, CurrentSensor, HallSnapshot};
use crate::foc::trig::SinCos;
use crate::foc::velocity::PreparedVelocityConfig;
use crate::isr_prof;
use crate::motor::derating::{DeratingScales, PreparedDerating};
use crate::motor::failsafe::{BRAKE_ENTRY_MAX_SPEED, FailsafeConfig};
use crate::motor::foc_driver::MotorModelError;
#[cfg(any(
    test,
    all(feature = "delivery", feature = "detection", feature = "storage")
))]
use crate::motor::foc_driver::PreparedCommissioning;
use crate::motor::foc_driver::{CurrentLimits, PreparedBoardConfig, StepError};
use crate::motor::{ControlMode, FocDriver};
#[cfg(feature = "storage")]
use crate::runtime::streaming;
use crate::runtime::streaming::cmd_stats;
#[cfg(feature = "storage")]
use crate::storage::{
    BoardCalibrationConfig, MotorTemperatureConfig, MotorTemperatureSensor, RuntimeConfig,
};
#[cfg(all(feature = "delivery", feature = "detection", feature = "storage"))]
use crate::timer::Timer;
use crate::types::{
    DriveOwnership, DriveSessionId, FailsafeState, MotorCommand, MotorCommandOutcome, MotorRequest,
    MotorState, SafetyReason, StepErrorKind, StopCause, StopInfo,
};
#[cfg(feature = "detection")]
use crate::units::{ConstZero, ElectricalAngularVelocity};
use crate::units::{ElectricPotential, Sign};

// ============================================================================
// Global Communication Channels
// ============================================================================

/// Atomic flags shared by the control ISR and the async tasks.
///
/// One static rather than one per flag, so the ISR reaches every flag from a
/// single base address. As separate small statics they were grouped by LLVM's
/// global merging, and that grouping, and with it the ISR's register
/// allocation, changed whenever an unrelated static elsewhere in the image was
/// added or removed.
pub struct IsrFlags {
    #[cfg(feature = "storage")]
    pub(crate) motor_temperature_input_enabled: AtomicBool,
    pub(crate) detection_source_limited: AtomicBool,
    pub(crate) detection_source_constrained: AtomicBool,
    /// True until platform boot calibration completes. F405 starts protocol
    /// servers before FOC initialisation, so runtime offset requests use this to
    /// fail Busy without resetting/consuming the boot completion signal.
    pub boot_current_offset_pending: AtomicBool,
    /// Closes the async-command TOCTOU window before the ISR mirrors a runtime
    /// calibration into [`MotorControlState::driver_operation`].
    #[cfg(feature = "offset-diagnostics")]
    pub current_offset_request_pending: AtomicBool,
    /// True while a flash operation is queued or running. Internal-flash erase
    /// stalls the whole chip (code executes from the same flash), so it must
    /// never overlap an energized motor.
    ///
    /// Closes the TOCTOU gap in the config server's Busy check from both ends:
    /// the server arms this flag *before* re-checking the motor state, and
    /// [`process_commands`] refuses to start the motor while it is set — so
    /// whichever side wins the race, the unsafe overlap is impossible.
    pub flash_op_pending: AtomicBool,
    pub(crate) drive_setup_recovery: AtomicBool,
    /// Set while a device-side detection step is actively driving the motor.
    ///
    /// Detection is host-initiated but device-driven: the host then blocks on the
    /// result and sends no frames, so the ergot interface liveness times out within
    /// `LIVENESS_TIMEOUT_MS` and the **link-loss** failsafe would otherwise cut the
    /// drive mid-measurement (current collapses, the failsafe latches) and fight the
    /// (bounded, current-limited, rotor-locked/slow) detection. The detect server
    /// raises this around each measurement so the link-loss path is suspended.
    ///
    /// The command-staleness deadman still covers detection, but with the LONG
    /// [`crate::motor::foc_driver::BENCH_STALENESS_TIMEOUT_US`] bound that
    /// OpenLoop/DirectVoltage always get (detection dwells up to ~5 s between
    /// device-side `SetMode`s — settle waits, sample windows, the flux-spin
    /// collection). A truly hung measurement (telemetry dead, no commands
    /// flowing) is cut ~10 s in. Historical note: until 2026-07-06 those modes
    /// were exempt from the deadman entirely, so this flag used to disable BOTH
    /// comm failsafes despite this comment claiming otherwise. The instantaneous
    /// over-current check was never gated by it.
    pub detection_active: AtomicBool,
    pub(crate) detection_cancelled: AtomicBool,
    pub(crate) detection_generation: core::sync::atomic::AtomicU32,
}

pub static ISR_FLAGS: IsrFlags = IsrFlags {
    #[cfg(feature = "storage")]
    motor_temperature_input_enabled: AtomicBool::new(true),
    detection_source_limited: AtomicBool::new(false),
    detection_source_constrained: AtomicBool::new(false),
    boot_current_offset_pending: AtomicBool::new(true),
    #[cfg(feature = "offset-diagnostics")]
    current_offset_request_pending: AtomicBool::new(false),
    flash_op_pending: AtomicBool::new(false),
    drive_setup_recovery: AtomicBool::new(false),
    detection_active: AtomicBool::new(false),
    detection_cancelled: AtomicBool::new(false),
    detection_generation: core::sync::atomic::AtomicU32::new(0),
};

/// Board samplers consult this before publishing a motor temperature sample.
#[cfg(feature = "storage")]
pub fn motor_temperature_input_enabled() -> bool {
    ISR_FLAGS
        .motor_temperature_input_enabled
        .load(Ordering::Relaxed)
}

#[cfg(feature = "storage")]
pub fn set_motor_temperature_input(config: MotorTemperatureConfig) {
    ISR_FLAGS.motor_temperature_input_enabled.store(
        config.sensor == MotorTemperatureSensor::BoardDefault,
        Ordering::Relaxed,
    );
}

/// Command for the ISR-owned FocDriver.
///
/// The driver is mutated only inside the FOC ISR; every async-side request
/// to change it goes through [`CMD_CHANNEL`] and is applied in order by
/// [`process_commands`]. One channel (rather than per-purpose signals)
/// keeps the commands sequenced: "set limits, then start" arrives exactly
/// that way.
#[derive(Clone, Copy, Debug)]
pub enum DriverCommand {
    #[cfg(any(
        test,
        all(feature = "detection", feature = "delivery", feature = "storage")
    ))]
    BeginCommissioning {
        token: DetectionCommandToken,
        prepared: PreparedCommissioning,
    },
    #[cfg(any(
        test,
        all(feature = "detection", feature = "delivery", feature = "storage")
    ))]
    EndCommissioning { token: DetectionCommandToken },
    /// Device-side excitation belongs to one detection generation.
    DetectionMode {
        token: DetectionCommandToken,
        mode: ControlMode,
    },
    /// Change control mode (start/stop/targets)
    SetMode(ControlMode),
    /// Source-owned, sequenced protocol command.
    Motor(MotorRequest),
    /// Apply current limits (already clamped to the board ceiling)
    SetCurrentLimits(CurrentLimits),
    /// Apply current-loop PI gains (post-detection tune, config write)
    SetPiGains { kp: CurrentKp, ki: CurrentKi },
    /// Apply dq-decoupling/back-EMF feedforward params (post-detection)
    SetDecoupling(Decoupling),
    /// Small token referencing the single-flight prepared-model mailbox.
    #[cfg(feature = "storage")]
    ApplyMotorModel(u32),
    /// Apply failsafe tuning (deadman timeout + reaction policy + brake params)
    SetFailsafe(FailsafeConfig),
    /// Apply cruise velocity-loop tuning (gains + accel limit)
    SetVelocityConfig(PreparedVelocityConfig),
    /// Apply graduated derating ramps (thermal/voltage/speed)
    SetDerating(PreparedDerating),
    /// Begin a single-flight, ISR-owned current-offset measurement.
    #[cfg(feature = "offset-diagnostics")]
    StartCurrentOffsetCalibration(CurrentOffsetRequest),
    /// Apply persisted/host-supplied offsets to the live current sensor.
    SetCurrentOffsets([f32; 3]),
}

impl DriverCommand {
    /// All numeric payloads are finite (and gains/limits positive where
    /// zero makes no sense). Wire input is arbitrary bits — non-finite
    /// commands are dropped at the boundary instead of feeding NaN into
    /// the control loop.
    pub fn is_sane(&self) -> bool {
        match *self {
            #[cfg(any(
                test,
                all(feature = "detection", feature = "delivery", feature = "storage")
            ))]
            Self::BeginCommissioning { .. } | Self::EndCommissioning { .. } => true,
            Self::DetectionMode { mode, .. } => mode.is_finite(),
            Self::SetMode(mode) => mode.is_finite(),
            Self::Motor(request) => request.command.is_finite(),
            Self::SetCurrentLimits(limits) => limits.is_finite(),
            Self::SetPiGains { kp, ki } => {
                kp.is_finite() && ki.is_finite() && kp.is_positive() && ki.is_non_negative()
            }
            Self::SetDecoupling(d) => d.is_valid(),
            #[cfg(feature = "storage")]
            Self::ApplyMotorModel(_) => true,
            Self::SetFailsafe(cfg) => cfg.is_sane(),
            Self::SetVelocityConfig(cfg) => cfg.is_sane(),
            Self::SetDerating(cfg) => cfg.is_sane(),
            #[cfg(feature = "offset-diagnostics")]
            Self::StartCurrentOffsetCalibration(request) => request.is_valid(),
            Self::SetCurrentOffsets(offsets) => offsets.iter().all(|value| value.is_finite()),
        }
    }
}

/// Command channel - servers send DriverCommands here, ISR receives them
mod command_channel;
pub use command_channel::CommandChannel;
pub static CMD_CHANNEL: CommandChannel<DriverCommand, 8> = CommandChannel::new();

#[cfg(all(feature = "detection", feature = "delivery", feature = "storage"))]
#[derive(Clone, Copy, PartialEq, Eq)]
enum CommissioningTransition {
    Begin,
    End,
}

#[cfg(all(feature = "detection", feature = "delivery", feature = "storage"))]
struct CommissioningAck {
    generation: u32,
    transition: CommissioningTransition,
    accepted: bool,
}

#[cfg(all(feature = "detection", feature = "delivery", feature = "storage"))]
static COMMISSIONING_DONE: Signal<CriticalSectionRawMutex, CommissioningAck> = Signal::new();

pub fn detection_source_constrained() -> bool {
    ISR_FLAGS
        .detection_source_constrained
        .load(Ordering::Acquire)
}

pub fn detection_source_limited() -> bool {
    ISR_FLAGS.detection_source_limited.load(Ordering::Acquire)
}

/// Completion of the single serialized protocol motor request. The motor
/// server resets this before enqueue; `Signal` retains an ISR completion that
/// arrives before the async waiter is polled.
pub static MOTOR_COMMAND_DONE: Signal<
    CriticalSectionRawMutex,
    (DriveSessionId, u32, MotorCommandOutcome),
> = Signal::new();

/// Single-flight completion for current-offset calibration. Boot starts the
/// driver operation directly; runtime diagnostics enqueue the typed command.
pub static CURRENT_OFFSET_DONE: Signal<
    CriticalSectionRawMutex,
    Result<CurrentOffsetReport, CurrentOffsetError>,
> = Signal::new();

pub fn boot_current_offset_pending() -> bool {
    ISR_FLAGS
        .boot_current_offset_pending
        .load(Ordering::Acquire)
}

pub fn current_offset_request_pending() -> bool {
    #[cfg(feature = "offset-diagnostics")]
    {
        ISR_FLAGS
            .current_offset_request_pending
            .load(Ordering::Acquire)
    }
    #[cfg(not(feature = "offset-diagnostics"))]
    {
        false
    }
}

/// A model replacement owns the stopped bridge until its durable commit.
pub fn model_apply_pending() -> bool {
    #[cfg(feature = "storage")]
    {
        model::model_apply_pending()
    }
    #[cfg(not(feature = "storage"))]
    {
        false
    }
}

/// Waker for FOC cycle completion — ISR wakes after `update_telemetry()`.
/// Used by calibration/detection to synchronize with individual FOC cycles.
/// The listener reads `last_foc` from the state mutex after waking.
pub static TELEM_WAKER: CycleNotification = CycleNotification::new();

/// A single-cycle subscription, unlike AtomicWaker's persistent registration.
pub struct CycleNotification {
    waiting: AtomicBool,
    waker: AtomicWaker,
}

impl CycleNotification {
    const fn new() -> Self {
        Self {
            waiting: AtomicBool::new(false),
            waker: AtomicWaker::new(),
        }
    }

    pub fn register(&self, waker: &core::task::Waker) {
        self.waker.register(waker);
        self.waiting.store(true, Ordering::Release);
    }

    pub fn cancel(&self) {
        self.waiting.store(false, Ordering::Release);
    }

    pub fn wake(&self) {
        // Only an idle hint: the subscriber rechecks its sequence after
        // registering. The exchange still owns wake duty on the armed path.
        if self.waiting.load(Ordering::Relaxed) && self.waiting.swap(false, Ordering::AcqRel) {
            self.waker.wake();
        }
    }
}

#[cfg(feature = "storage")]
pub(crate) fn set_drive_setup_recovery(required: bool) {
    ISR_FLAGS
        .drive_setup_recovery
        .store(required, Ordering::Release);
}

#[cfg(feature = "storage")]
pub(crate) fn drive_setup_recovery_required() -> bool {
    ISR_FLAGS.drive_setup_recovery.load(Ordering::Acquire)
}

pub fn detection_cancelled() -> bool {
    ISR_FLAGS.detection_active.load(Ordering::Acquire)
        && ISR_FLAGS.detection_cancelled.load(Ordering::Acquire)
}

fn cancel_detection() {
    critical_section::with(|_| {
        if ISR_FLAGS.detection_active.load(Ordering::Acquire) {
            ISR_FLAGS.detection_cancelled.store(true, Ordering::Release);
        }
    });
}

/// RAII guard for [`IsrFlags::detection_active`]: clears the flag on every exit path.
/// Without it, any future `select`/timeout wrapper around the measurement
/// future would strand the flag on cancellation and leave the link-loss
/// failsafe disabled forever.
pub struct DetectionActiveGuard {
    generation: u32,
}

/// A capability captured when a detection backend is constructed. The field
/// is private: an old backend cannot mint authority for a subsequent run.
#[derive(Clone, Copy, Debug)]
pub struct DetectionCommandToken(u32);

impl DetectionCommandToken {
    #[cfg(any(test, all(feature = "detection", feature = "embassy")))]
    pub(crate) fn capture() -> Option<Self> {
        critical_section::with(|_| {
            (ISR_FLAGS.detection_active.load(Ordering::Acquire)
                && !ISR_FLAGS.detection_cancelled.load(Ordering::Acquire))
            .then(|| Self(ISR_FLAGS.detection_generation.load(Ordering::Acquire)))
        })
    }

    pub(crate) fn is_current(self) -> bool {
        critical_section::with(|_| {
            ISR_FLAGS.detection_active.load(Ordering::Acquire)
                && !ISR_FLAGS.detection_cancelled.load(Ordering::Acquire)
                && ISR_FLAGS.detection_generation.load(Ordering::Acquire) == self.0
        })
    }
}

#[cfg(all(feature = "detection", feature = "delivery", feature = "storage"))]
impl DetectionActiveGuard {
    /// Revoke only this generation; ISR cleanup rejects its queued work.
    pub(crate) fn cancel(&self) {
        critical_section::with(|_| {
            if ISR_FLAGS.detection_generation.load(Ordering::Acquire) == self.generation {
                ISR_FLAGS.detection_cancelled.store(true, Ordering::Release);
            }
        });
    }

    pub(crate) fn command_token(&self) -> DetectionCommandToken {
        DetectionCommandToken(self.generation)
    }

    pub(crate) async fn begin<T: Timer>(&self, prepared: PreparedCommissioning) -> bool {
        self.change_context::<T>(Some(prepared)).await
    }

    pub(crate) async fn end<T: Timer>(&self) -> bool {
        self.change_context::<T>(None).await
    }

    async fn change_context<T: Timer>(&self, prepared: Option<PreparedCommissioning>) -> bool {
        use embassy_futures::select::{Either, select};
        let transition = if prepared.is_some() {
            CommissioningTransition::Begin
        } else {
            CommissioningTransition::End
        };
        let command = match prepared {
            Some(prepared) => DriverCommand::BeginCommissioning {
                token: self.command_token(),
                prepared,
            },
            None => DriverCommand::EndCommissioning {
                token: self.command_token(),
            },
        };
        let operation = async {
            CMD_CHANNEL.send(command).await;
            loop {
                let ack = COMMISSIONING_DONE.wait().await;
                if ack.generation == self.generation && ack.transition == transition {
                    return ack.accepted;
                }
            }
        };
        match select(operation, T::after_millis(500)).await {
            Either::First(accepted) => accepted,
            Either::Second(()) => false,
        }
    }
}

impl DetectionActiveGuard {
    pub fn arm() -> Self {
        Self::try_arm().expect("one detection operation owns the device")
    }

    pub fn try_arm() -> Option<Self> {
        critical_section::with(|_| {
            if ISR_FLAGS.detection_active.load(Ordering::Acquire) {
                return None;
            }
            #[cfg(feature = "storage")]
            if model_apply_pending()
                || ISR_FLAGS.flash_op_pending.load(Ordering::Acquire)
                || ISR_FLAGS.drive_setup_recovery.load(Ordering::Acquire)
            {
                return None;
            }
            let generation = ISR_FLAGS
                .detection_generation
                .load(Ordering::Relaxed)
                .wrapping_add(1);
            ISR_FLAGS
                .detection_generation
                .store(generation, Ordering::Release);
            ISR_FLAGS
                .detection_cancelled
                .store(false, Ordering::Release);
            ISR_FLAGS
                .detection_source_limited
                .store(false, Ordering::Release);
            ISR_FLAGS
                .detection_source_constrained
                .store(false, Ordering::Release);
            ISR_FLAGS.detection_active.store(true, Ordering::Release);
            Some(Self { generation })
        })
    }
}

impl Drop for DetectionActiveGuard {
    fn drop(&mut self) {
        critical_section::with(|_| {
            if ISR_FLAGS.detection_generation.load(Ordering::Acquire) == self.generation {
                ISR_FLAGS.detection_active.store(false, Ordering::Release);
            }
        });
    }
}

/// RAII guard for [`IsrFlags::flash_op_pending`]: clears the flag on every exit
/// path, including the early returns on flash errors.
pub struct FlashPendingGuard(());

impl FlashPendingGuard {
    pub fn arm() -> Self {
        ISR_FLAGS.flash_op_pending.store(true, Ordering::SeqCst);
        Self(())
    }
}

impl Drop for FlashPendingGuard {
    fn drop(&mut self) {
        ISR_FLAGS.flash_op_pending.store(false, Ordering::SeqCst);
    }
}

// ============================================================================
// State Structure
// ============================================================================

/// Apply the active board correction exactly once at the measurement source.
/// Control, protection and all telemetry consume this same voltage afterwards.
#[cfg(feature = "storage")]
pub fn calibrated_vbus_mv(
    state_mutex: &CriticalSectionMutex<RefCell<MotorControlState>>,
    nominal_mv: u32,
) -> u32 {
    critical_section::with(|cs| {
        state_mutex
            .borrow(cs)
            .borrow()
            .board_calibration
            .correct_vbus_mv(nominal_mv)
    })
}

/// Internal actuator ownership outside the public motor control modes.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum DriverOperation {
    Idle,
    CurrentOffsetCalibration,
}

/// Motor control state
///
/// This struct holds all telemetry-related state that servers need to access.
/// It's updated by the platform's ISR and read by the protocol servers.
#[derive(Clone, Debug)]
pub struct MotorControlState {
    #[cfg(feature = "storage")]
    pub board_calibration: BoardCalibrationConfig,
    #[cfg(feature = "storage")]
    pub board_calibration_valid: bool,
    /// Stored Hall reference validity; gates only Hall-dependent actuation.
    #[cfg(feature = "storage")]
    pub hall_calibration_valid: bool,
    #[cfg(feature = "storage")]
    pub motor_feedback_valid: bool,
    /// Mirrors of `RuntimeConfig`'s corrupt-record set, refreshed by
    /// [`Self::load_record_health`]: corrupt limits or failsafe block starts,
    /// any corrupt record raises [`FaultCategory::ConfigCorrupt`].
    #[cfg(feature = "storage")]
    pub safety_records_valid: bool,
    #[cfg(feature = "storage")]
    pub config_records_corrupt: bool,
    /// Current motor state (Stopped/Running/Error)
    pub motor_state: MotorState,
    /// Current control mode
    pub control_mode: ControlMode,
    /// Last Hall sensor snapshot
    pub last_hall: Option<HallSnapshot>,
    /// Last ADC snapshot
    pub last_adc: AdcSnapshot,
    /// Last FOC telemetry
    pub last_foc: FocOutput,
    /// Link active flag (host has connected)
    pub link_active: bool,
    /// Active phase source (mirrors the driver's PhaseManager; updated when
    /// a SetPhaseSource command is applied)
    pub phase_source: PhaseSource,
    /// Pole-pair count from the actually installed model, shared by telemetry.
    pub motor_pole_pairs: u8,
    /// Last successfully applied live model transaction (0 at boot).
    pub motor_model_generation: u32,
    /// Live derating scales (mirrored from the driver each cycle so the
    /// slow-telemetry server can report them without touching the driver)
    pub derating: DeratingScales,
    /// Why the last run ended (see [`StopRecord`]).
    pub stop: StopRecord,
    /// Mirrored from the driver each cycle, beside `derating`.
    pub failsafe: FailsafeState,
    /// ISR-owned maintenance operation. Configuration/flash and motor starts
    /// use this to avoid racing an energised calibration topology.
    pub driver_operation: DriverOperation,
    /// Source currently allowed to send active setpoints. Safe-mode and
    /// emergency commands are never owner-gated.
    drive_ownership: DriveOwnership,
    #[cfg(feature = "detection")]
    pub(crate) excitation: Excitation,
}

impl MotorControlState {
    /// Create new state (const for static initialization)
    pub const fn new() -> Self {
        Self {
            #[cfg(feature = "storage")]
            board_calibration: BoardCalibrationConfig::IDENTITY,
            #[cfg(feature = "storage")]
            board_calibration_valid: true,
            #[cfg(feature = "storage")]
            hall_calibration_valid: true,
            #[cfg(feature = "storage")]
            motor_feedback_valid: true,
            #[cfg(feature = "storage")]
            safety_records_valid: true,
            #[cfg(feature = "storage")]
            config_records_corrupt: false,
            motor_state: MotorState::Stopped,
            control_mode: ControlMode::Stopped,
            last_hall: None,
            last_adc: AdcSnapshot::empty(),
            last_foc: FocOutput::empty(),
            link_active: false,
            phase_source: PhaseSource::Hall,
            motor_pole_pairs: 0,
            motor_model_generation: 0,
            derating: DeratingScales::IDENTITY,
            stop: StopRecord::new(),
            failsafe: FailsafeState::Idle,
            driver_operation: DriverOperation::Idle,
            drive_ownership: DriveOwnership::new(),
            #[cfg(feature = "detection")]
            excitation: Excitation::new(),
        }
    }

    /// Restore calibration before starting the ADC/control loop. Missing is
    /// identity; unreadable/invalid is a persistent start interlock until repaired.
    #[cfg(feature = "storage")]
    pub fn load_board_calibration(&mut self, config: &RuntimeConfig) {
        let value = config.board_calibration.unwrap_or_default();
        self.board_calibration_valid = config.board_calibration_is_valid();
        self.board_calibration = if self.board_calibration_valid {
            value
        } else {
            BoardCalibrationConfig::IDENTITY
        };
    }

    /// Mirror which stored records failed to load (at boot, and after a
    /// config write replaced one).
    #[cfg(feature = "storage")]
    pub fn load_record_health(&mut self, config: &RuntimeConfig) {
        self.safety_records_valid = config.safety_records_valid();
        self.config_records_corrupt = config.has_corrupt_records();
    }

    /// Load the stored Hall-reference interlock before control/command tasks.
    /// Missing legacy configuration permits the nominal reference; corrupt or
    /// invalid stored data requires a successful detection/config repair.
    #[cfg(feature = "storage")]
    pub fn load_hall_calibration(&mut self, config: &RuntimeConfig) {
        self.hall_calibration_valid = config.hall_calibration_is_valid();
    }

    #[cfg(feature = "storage")]
    pub fn load_motor_feedback(&mut self, config: &RuntimeConfig) {
        self.motor_feedback_valid = config.motor_feedback_is_valid();
    }

    /// Called under the same critical section as the live config/revision
    /// update. The ADC ISR sees the complete new value at its next boundary.
    #[cfg(feature = "storage")]
    pub fn can_apply_board_calibration(&self) -> bool {
        self.motor_state == MotorState::Stopped
            && self.control_mode == ControlMode::Stopped
            && self.driver_operation == DriverOperation::Idle
            && !boot_current_offset_pending()
            && !current_offset_request_pending()
            && !model_apply_pending()
            && !ISR_FLAGS.detection_active.load(Ordering::Acquire)
            && streaming::FAST_PRODUCER.period.load(Ordering::Acquire) == 0
    }

    /// Set motor to stopped state.
    ///
    /// Deliberately does NOT exit [`MotorState::Error`]: a Stop command (or
    /// the link-loss failsafe, which routes through here) must not un-latch
    /// faults — only [`clear_error`](Self::clear_error) may, after the host
    /// explicitly cleared the fault registry.
    pub fn set_stopped(&mut self) {
        if self.motor_state != MotorState::Error {
            self.motor_state = MotorState::Stopped;
        }
        self.control_mode = ControlMode::Stopped;
        self.drive_ownership.release();
    }

    /// Set motor to running with given control mode
    pub fn set_running(&mut self, mode: ControlMode) {
        self.motor_state = MotorState::Running;
        self.control_mode = mode;
    }

    /// Set motor to error state
    pub fn set_error(&mut self) {
        self.motor_state = MotorState::Error;
    }

    /// Clear error and return to stopped state
    pub fn clear_error(&mut self) {
        self.motor_state = MotorState::Stopped;
        self.control_mode = ControlMode::Stopped;
        self.drive_ownership.release();
    }

    /// Update Hall snapshot
    pub fn update_hall(&mut self, hall: HallSnapshot) {
        self.last_hall = Some(hall);
    }

    /// Update ADC snapshot
    pub fn update_adc(&mut self, adc: AdcSnapshot) {
        self.last_adc = adc;
    }

    /// Update FOC telemetry
    pub fn update_foc(&mut self, foc: FocOutput) {
        self.last_foc = foc;
    }

    /// Mark link as active (host connected)
    pub fn set_link_active(&mut self) {
        self.link_active = true;
    }

    /// Mark link as inactive (host disconnected / liveness timed out).
    /// [`process_commands`] forces [`ControlMode::Stopped`] while inactive.
    pub fn set_link_inactive(&mut self) {
        self.link_active = false;
        self.drive_ownership.release();
    }

    /// Whether any operation currently owns or energises the bridge.
    pub fn actuator_busy(&self) -> bool {
        self.motor_state == MotorState::Running
            || self.driver_operation != DriverOperation::Idle
            || boot_current_offset_pending()
            || current_offset_request_pending()
            || model_apply_pending()
    }
}

impl Default for MotorControlState {
    fn default() -> Self {
        Self::new()
    }
}

// ============================================================================
// Platform State - Platforms define this
// ============================================================================

/// Platform must define this macro to provide state globals
///
/// Example usage in platform crate:
/// ```ignore
/// use oxifoc_core::define_platform_state;
/// define_platform_state!(MyFault);
/// ```
/// Optional attributes apply only to STATE, for platform-specific memory placement.
#[macro_export]
macro_rules! define_platform_state {
    ($fault_type:ty) => {
        /// Global motor state
        pub static STATE: ::critical_section::Mutex<
            ::core::cell::RefCell<$crate::state::MotorControlState>,
        > = ::critical_section::Mutex::new(::core::cell::RefCell::new(
            $crate::state::MotorControlState::new(),
        ));

        /// Global fault registry
        pub static FAULT_REGISTRY: $crate::foc::fault::FaultRegistry<$fault_type> =
            $crate::foc::fault::FaultRegistry::new();
    };
}

// ============================================================================
// Command Processing
// ============================================================================

/// Process pending commands from the channel
///
/// Call this from the ISR before running FOC. It processes any pending
/// ControlMode commands and applies them to the driver.
///
/// # Arguments
/// * `state_mutex` - Reference to the platform STATE global
/// * `foc` - Mutable reference to the FocDriver
///
/// # Returns
/// The current ControlMode after processing commands
pub fn process_commands<P, C, Ph, S, F>(
    state_mutex: &CriticalSectionMutex<RefCell<MotorControlState>>,
    foc: &mut FocDriver<P, C, Ph, S>,
    fault_registry: &FaultRegistry<F>,
) -> ControlMode
where
    P: PhasePwm,
    C: CurrentSensor,
    Ph: PhaseProvider,
    S: SinCos,
    F: PlatformFault,
{
    let mut saw_set_mode = false;
    let link_active = critical_section::with(|cs| state_mutex.borrow(cs).borrow().link_active);
    process_commands_inner(
        state_mutex,
        foc,
        fault_registry,
        &mut saw_set_mode,
        link_active,
    )
}

fn signal_motor_completion(request: MotorRequest, outcome: MotorCommandOutcome) {
    MOTOR_COMMAND_DONE.signal((request.source_session, request.seq, outcome));
}

/// Apply both commissioned and temporary source selections at the ISR boundary.
fn apply_phase_source<P: PhasePwm, C: CurrentSensor, Ph: PhaseProvider, S: SinCos>(
    foc: &mut FocDriver<P, C, Ph, S>,
    state: &CriticalSectionMutex<RefCell<MotorControlState>>,
    source: PhaseSource,
    allowed: bool,
) -> Result<bool, MotorModelError> {
    use crate::motor::foc_driver::MotorModelError;
    if !source.is_sane() {
        return Err(MotorModelError::Invalid);
    }
    critical_section::with(|cs| {
        let mut state = state.borrow(cs).borrow_mut();
        #[cfg(feature = "storage")]
        if source.requires_hall() && !state.hall_calibration_valid {
            return Err(MotorModelError::Invalid);
        }
        if state.phase_source == source {
            return Ok(false);
        }
        if !allowed
            || state.motor_state != MotorState::Stopped
            || state.control_mode != ControlMode::Stopped
            || foc.mode() != ControlMode::Stopped
            || state.driver_operation != DriverOperation::Idle
            || foc.current_offset_active()
            || foc.failsafe_active()
            || boot_current_offset_pending()
            || current_offset_request_pending()
            || ISR_FLAGS.flash_op_pending.load(Ordering::Acquire)
            || ISR_FLAGS.detection_active.load(Ordering::Acquire)
        {
            return Err(MotorModelError::Busy);
        }
        if !foc.request_phase_source(source) {
            return Err(MotorModelError::Unsupported);
        }
        state.phase_source = source;
        Ok(true)
    })
}

/// Why the last run ended. A drive mode arms it; the first stop after that
/// records its cause and disarms it, so a condition that repeats every
/// cycle (a failing step) counts once.
#[derive(Clone, Copy, Debug)]
pub struct StopRecord {
    info: StopInfo,
    armed: bool,
}

impl StopRecord {
    const fn new() -> Self {
        Self {
            info: StopInfo {
                cause: StopCause::None,
                unsolicited: 0,
            },
            armed: false,
        }
    }

    fn arm(&mut self) {
        self.armed = true;
    }

    fn record(&mut self, cause: StopCause) {
        if !self.armed {
            return;
        }
        self.armed = false;
        self.info.cause = cause;
        if !matches!(cause, StopCause::Commanded | StopCause::EmergencyStop) {
            self.info.unsolicited = self.info.unsolicited.saturating_add(1);
        }
    }

    pub fn info(&self) -> StopInfo {
        self.info
    }
}

/// Record a stop from outside the state lock (fault and link paths of the
/// ISR; out of line, not `#[cold]`, see `isr_log::raise`).
#[inline(never)]
fn record_stop(state: &CriticalSectionMutex<RefCell<MotorControlState>>, cause: StopCause) {
    critical_section::with(|cs| state.borrow(cs).borrow_mut().stop.record(cause));
}

// The reasons for the gates that test several conditions at once, worked
// out only on the rejection path. Out of line so the gates keep their shape
// in the command path, and not `#[cold]` (see `isr_log::raise`).

#[inline(never)]
fn affirm_block_reason(link_active: bool, motor_state: MotorState) -> SafetyReason {
    if !link_active {
        SafetyReason::LinkInactive
    } else if motor_state != MotorState::Running {
        SafetyReason::NotRunning
    } else {
        SafetyReason::StoppingFault
    }
}

#[inline(never)]
fn start_fault_reason(motor_state: MotorState, stopping_fault: bool) -> SafetyReason {
    if motor_state == MotorState::Error {
        SafetyReason::ErrorLatched
    } else if stopping_fault {
        SafetyReason::StoppingFault
    } else {
        SafetyReason::DetectionCancelled
    }
}

#[inline(never)]
fn storage_busy_reason() -> SafetyReason {
    if ISR_FLAGS.flash_op_pending.load(Ordering::SeqCst) {
        SafetyReason::FlashBusy
    } else if model_apply_pending() {
        SafetyReason::ModelApplyBusy
    } else {
        SafetyReason::DriveSetupRecovery
    }
}

/// Like [`process_commands`] but also reports fresh drive activity for the
/// deadman. Protocol requests must apply a setpoint or affirm the current
/// owner. Internal setpoints retain their existing watchdog behavior.
pub fn process_commands_inner<P, C, Ph, S, F>(
    state_mutex: &CriticalSectionMutex<RefCell<MotorControlState>>,
    foc: &mut FocDriver<P, C, Ph, S>,
    fault_registry: &FaultRegistry<F>,
    saw_set_mode: &mut bool,
    link_active: bool,
) -> ControlMode
where
    P: PhasePwm,
    C: CurrentSensor,
    Ph: PhaseProvider,
    S: SinCos,
    F: PlatformFault,
{
    // Process all pending commands
    if let Some(generation) = foc.commissioning_generation()
        && !DetectionCommandToken(generation).is_current()
    {
        foc.end_commissioning();
        critical_section::with(|cs| state_mutex.borrow(cs).borrow_mut().set_stopped());
    }
    while let Ok(cmd) = CMD_CHANNEL.try_receive() {
        foc.drop_velocity_authority();
        let detection_authority = match cmd {
            DriverCommand::DetectionMode { token, .. } => Some(token),
            _ => None,
        };
        let protocol_request = match cmd {
            DriverCommand::Motor(request) => Some(request),
            _ => None,
        };
        // NaN/inf payloads die here, not in the PI loop.
        if !cmd.is_sane() {
            isr_log::raise(isr_log::Event::NonFiniteCommand);
            if let Some(request) = protocol_request {
                signal_motor_completion(request, MotorCommandOutcome::RejectedInvalid);
            }
            continue;
        }
        // A concurrent configuration update ends the temporary operating
        // context before touching its restoration baseline. It cannot silently
        // change the conditions of an in-progress measurement.
        if foc.commissioning_generation().is_some()
            && matches!(
                cmd,
                DriverCommand::SetCurrentLimits(_)
                    | DriverCommand::SetPiGains { .. }
                    | DriverCommand::SetDecoupling(_)
                    | DriverCommand::SetFailsafe(_)
                    | DriverCommand::SetVelocityConfig(_)
                    | DriverCommand::SetDerating(_)
                    | DriverCommand::SetCurrentOffsets(_)
            )
        {
            cancel_detection();
            foc.end_commissioning();
            critical_section::with(|cs| state_mutex.borrow(cs).borrow_mut().set_stopped());
        }
        let mode = match cmd {
            #[cfg(any(
                test,
                all(feature = "detection", feature = "delivery", feature = "storage")
            ))]
            DriverCommand::BeginCommissioning { token, prepared } => {
                let accepted = critical_section::with(|cs| {
                    let state = state_mutex.borrow(cs).borrow();
                    token.is_current()
                        && state.motor_state == MotorState::Stopped
                        && !fault_registry.any_stopping()
                        && !ISR_FLAGS
                            .boot_current_offset_pending
                            .load(Ordering::Acquire)
                        && !current_offset_request_pending()
                        && !ISR_FLAGS.flash_op_pending.load(Ordering::Acquire)
                        && !model_apply_pending()
                        && foc.begin_commissioning(token.0, prepared).is_ok()
                });
                #[cfg(all(feature = "detection", feature = "delivery", feature = "storage"))]
                COMMISSIONING_DONE.signal(CommissioningAck {
                    generation: token.0,
                    transition: CommissioningTransition::Begin,
                    accepted,
                });
                #[cfg(not(all(feature = "detection", feature = "delivery", feature = "storage")))]
                let _ = accepted;
                continue;
            }
            #[cfg(any(
                test,
                all(feature = "detection", feature = "delivery", feature = "storage")
            ))]
            DriverCommand::EndCommissioning { token } => {
                if foc.commissioning_generation() == Some(token.0) {
                    foc.end_commissioning();
                    critical_section::with(|cs| state_mutex.borrow(cs).borrow_mut().set_stopped());
                }
                #[cfg(all(feature = "detection", feature = "delivery", feature = "storage"))]
                COMMISSIONING_DONE.signal(CommissioningAck {
                    generation: token.0,
                    transition: CommissioningTransition::End,
                    accepted: true,
                });
                continue;
            }
            DriverCommand::DetectionMode { token, mode } => {
                if !token.is_current() {
                    continue;
                }
                *saw_set_mode = true;
                cmd_stats::SETMODE_DRAINED.fetch_add(1, Ordering::Relaxed);
                mode
            }
            DriverCommand::SetMode(mode) => {
                // Fresh setpoint from the host — feed the deadman. Set even if
                // the gates below reject the mode: liveness ≠ acceptance.
                *saw_set_mode = true;
                cmd_stats::SETMODE_DRAINED.fetch_add(1, Ordering::Relaxed);
                mode
            }
            DriverCommand::Motor(request) => match request.command {
                MotorCommand::Affirm { setpoint_seq } => {
                    let outcome = critical_section::with(|cs| {
                        let state = state_mutex.borrow(cs).borrow();
                        if !link_active
                            || state.motor_state != MotorState::Running
                            || fault_registry.any_stopping()
                        {
                            return MotorCommandOutcome::RejectedSafety(affirm_block_reason(
                                link_active,
                                state.motor_state,
                            ));
                        }
                        match state
                            .drive_ownership
                            .authorize_affirm(request.source_session, setpoint_seq)
                        {
                            Ok(()) => {
                                *saw_set_mode = true;
                                MotorCommandOutcome::Applied
                            }
                            Err(outcome) => outcome,
                        }
                    });
                    if outcome == MotorCommandOutcome::Applied {
                        cmd_stats::SETMODE_DRAINED.fetch_add(1, Ordering::Relaxed);
                    }
                    signal_motor_completion(request, outcome);
                    continue;
                }
                MotorCommand::SetPhaseSource(source) => {
                    use crate::motor::foc_driver::MotorModelError;
                    let outcome = match apply_phase_source(
                        foc,
                        state_mutex,
                        source,
                        link_active && !model_apply_pending() && !fault_registry.any_stopping(),
                    ) {
                        Ok(true) => MotorCommandOutcome::Applied,
                        Ok(false) => MotorCommandOutcome::AlreadyApplied,
                        Err(MotorModelError::Busy) => {
                            MotorCommandOutcome::RejectedSafety(SafetyReason::NotIdle)
                        }
                        Err(_) => MotorCommandOutcome::RejectedInvalid,
                    };
                    signal_motor_completion(request, outcome);
                    continue;
                }
                MotorCommand::EmergencyStop => {
                    cancel_detection();
                    foc.end_commissioning();
                    foc.emergency_stop();
                    critical_section::with(|cs| {
                        let mut state = state_mutex.borrow(cs).borrow_mut();
                        state.set_stopped();
                        state.stop.record(StopCause::EmergencyStop);
                    });
                    publish_current_offset_outcome(state_mutex, foc);
                    signal_motor_completion(request, MotorCommandOutcome::Applied);
                    continue;
                }
                MotorCommand::SetMode(mode) => {
                    let authorization = critical_section::with(|cs| {
                        let state = state_mutex.borrow(cs).borrow();
                        state.drive_ownership.authorize(request)
                    });
                    if let Err(outcome) = authorization {
                        signal_motor_completion(request, outcome);
                        continue;
                    }
                    // An authorized host override cancels the whole operation,
                    // including PI holds between finite excitation packets.
                    cancel_detection();
                    foc.end_commissioning();
                    cmd_stats::SETMODE_DRAINED.fetch_add(1, Ordering::Relaxed);
                    mode
                }
            },
            #[cfg(feature = "storage")]
            DriverCommand::ApplyMotorModel(generation) => {
                let (allowed, running_allowed) = critical_section::with(|cs| {
                    let state = state_mutex.borrow(cs).borrow();
                    let idle = state.driver_operation == DriverOperation::Idle
                        && !boot_current_offset_pending()
                        && !current_offset_request_pending()
                        && !ISR_FLAGS.flash_op_pending.load(Ordering::Acquire)
                        && !fault_registry.any_stopping();
                    (
                        idle && state.motor_state == MotorState::Stopped
                            && state.control_mode == ControlMode::Stopped,
                        idle && state.motor_state == MotorState::Running,
                    )
                });
                model::apply(generation, foc, state_mutex, allowed, running_allowed);
                continue;
            }
            DriverCommand::SetCurrentLimits(limits) => {
                foc.set_current_limits(limits);
                continue;
            }
            DriverCommand::SetPiGains { kp, ki } => {
                foc.set_current_pi_gains(kp, ki);
                continue;
            }
            DriverCommand::SetDecoupling(d) => {
                foc.set_decoupling(Some(d));
                continue;
            }
            DriverCommand::SetFailsafe(cfg) => {
                // Config, not a setpoint — does NOT affirm the deadman.
                foc.set_failsafe(cfg);
                continue;
            }
            DriverCommand::SetVelocityConfig(cfg) => {
                // Config, not a setpoint — does NOT affirm the deadman.
                foc.set_velocity_prepared(cfg);
                continue;
            }
            DriverCommand::SetDerating(cfg) => {
                // Config, not a setpoint — does NOT affirm the deadman.
                foc.set_derating_prepared(cfg);
                continue;
            }
            #[cfg(feature = "offset-diagnostics")]
            DriverCommand::StartCurrentOffsetCalibration(request) => {
                let allowed = critical_section::with(|cs| {
                    let state = state_mutex.borrow(cs).borrow();
                    state.driver_operation == DriverOperation::Idle
                        && state.motor_state == MotorState::Stopped
                        && !fault_registry.any_stopping()
                        && !ISR_FLAGS.flash_op_pending.load(Ordering::SeqCst)
                        && !model_apply_pending()
                });
                let result = if allowed {
                    foc.start_current_offset_calibration(request)
                } else {
                    Err(CurrentOffsetError::Busy)
                };
                match result {
                    Ok(()) => critical_section::with(|cs| {
                        state_mutex.borrow(cs).borrow_mut().driver_operation =
                            DriverOperation::CurrentOffsetCalibration;
                    }),
                    Err(error) => {
                        ISR_FLAGS
                            .current_offset_request_pending
                            .store(false, Ordering::Release);
                        CURRENT_OFFSET_DONE.signal(Err(error));
                    }
                }
                continue;
            }
            DriverCommand::SetCurrentOffsets(offsets) => {
                foc.set_current_offsets((offsets[0], offsets[1], offsets[2]));
                continue;
            }
        };

        // A mode command cannot take the bridge away from calibration. Stop
        // is the exception: it is the universal cancellation/safe-off verb.
        if foc.current_offset_active() {
            // Boot owns initialisation: even an early Stop from the F405's
            // already-running protocol server must not turn calibration into
            // a partially initialised device.
            if ISR_FLAGS
                .boot_current_offset_pending
                .load(Ordering::Relaxed)
            {
                if let Some(request) = protocol_request {
                    signal_motor_completion(
                        request,
                        MotorCommandOutcome::RejectedSafety(SafetyReason::BootCalibration),
                    );
                }
                continue;
            }
            if mode != ControlMode::Stopped {
                if let Some(request) = protocol_request {
                    signal_motor_completion(
                        request,
                        MotorCommandOutcome::RejectedSafety(SafetyReason::OffsetCalibration),
                    );
                }
                continue;
            }
            foc.cancel_current_offset_calibration();
            publish_current_offset_outcome(state_mutex, foc);
        }
        let outcome = critical_section::with(|cs| {
            let mut state = state_mutex.borrow(cs).borrow_mut();
            // Recheck at the application boundary, serialized with guard
            // cancellation/drop, not merely when dequeuing the command.
            if detection_authority.is_some_and(|token| !token.is_current()) {
                return MotorCommandOutcome::RejectedSafety(SafetyReason::DetectionStale);
            }

            // Exit the Error latch only once the host has explicitly cleared
            // the fault registry (FaultRequest::Clear via fault_server).
            // Critical faults never auto-clear, so the acknowledgement stays
            // mandatory — but after it the next command works without a
            // separate "clear error" verb.
            if state.motor_state == MotorState::Error && !fault_registry.any() {
                state.clear_error();
            }

            // Can't change mode if in error state (must clear faults first),
            // and never start running while any stopping-class fault is
            // active even if the Error latch was missed (belt and braces:
            // the latch is set by platform glue, the registry by the fault
            // checkers). Warnings never block a start — the vehicle rides
            // through them by design.
            if mode != ControlMode::Stopped
                && (state.motor_state == MotorState::Error
                    || fault_registry.any_stopping()
                    || detection_cancelled())
            {
                return MotorCommandOutcome::RejectedSafety(start_fault_reason(
                    state.motor_state,
                    fault_registry.any_stopping(),
                ));
            }

            // A queued flash write/erase would stall the chip mid-spin —
            // refuse to start until it finishes (see ISR_FLAGS.flash_op_pending).
            if mode != ControlMode::Stopped
                && (ISR_FLAGS.flash_op_pending.load(Ordering::SeqCst)
                    || model_apply_pending()
                    || ISR_FLAGS.drive_setup_recovery.load(Ordering::Acquire))
            {
                return MotorCommandOutcome::RejectedSafety(storage_busy_reason());
            }

            #[cfg(feature = "storage")]
            if mode != ControlMode::Stopped
                && !(state.board_calibration_valid && state.safety_records_valid)
            {
                return MotorCommandOutcome::RejectedSafety(if state.board_calibration_valid {
                    SafetyReason::SafetyConfigInvalid
                } else {
                    SafetyReason::BoardCalibrationInvalid
                });
            }

            #[cfg(feature = "storage")]
            if (!foc.drive_config_valid() || !state.motor_feedback_valid)
                && matches!(
                    mode,
                    ControlMode::CurrentControl { .. }
                        | ControlMode::Throttle { .. }
                        | ControlMode::VelocityControl { .. }
                        | ControlMode::PositionControl { .. }
                )
            {
                return MotorCommandOutcome::RejectedSafety(if foc.drive_config_valid() {
                    SafetyReason::FeedbackNotConfigured
                } else {
                    SafetyReason::DriveNotConfigured
                });
            }

            #[cfg(feature = "storage")]
            if !state.hall_calibration_valid
                && foc.phase().requires_hall_reference()
                && (matches!(
                    mode,
                    ControlMode::CurrentControl { .. }
                        | ControlMode::Throttle { .. }
                        | ControlMode::VelocityControl { .. }
                        | ControlMode::PositionControl { .. }
                ) || mode == ControlMode::Brake
                    && foc.torque_speed().abs() > BRAKE_ENTRY_MAX_SPEED)
            {
                return MotorCommandOutcome::RejectedSafety(SafetyReason::HallReferenceMissing);
            }

            // Brake (windings shorted) is only safe to enter near standstill:
            // at speed the short-circuit current is set by back-EMF against
            // the motor impedance (→ λ/L), outside any control loop. Above
            // the gate, substitute the controlled-stop ramp ending in Brake
            // (decel-limited regen to standstill, then the short) — same
            // machinery as the failsafe but user-commanded, so it does not
            // set the re-arm latch. Falls back to rejecting when the current
            // sensor is uncalibrated (can't current-brake).
            if mode == ControlMode::Brake && foc.torque_speed().abs() > BRAKE_ENTRY_MAX_SPEED {
                if foc.enter_brake_ramp() {
                    isr_log::raise(isr_log::Event::BrakeRampAtSpeed);
                    // The stop sequencer drives PWM even when the previous
                    // driver mode was Stopped. Keep flash/config gates busy
                    // for the entire ramp and its parking-brake terminal.
                    state.set_running(ControlMode::Brake);
                    state.stop.record(StopCause::Commanded);
                    state.drive_ownership.release();
                    return MotorCommandOutcome::Applied;
                } else {
                    return MotorCommandOutcome::RejectedSafety(
                        SafetyReason::BrakeNeedsCalibration,
                    );
                }
            }

            // After a failsafe engagement (deadman or link loss) the host
            // must acknowledge with an explicit safe mode before a running
            // mode is accepted again — "throttle back to neutral". Without
            // this, a reconnecting host replaying its last setpoint (or a
            // wedged app that resumes affirming) would relaunch the board
            // right after the failsafe stopped it. The rejected SetMode
            // still stamped the deadman above (liveness ≠ acceptance).
            if foc.failsafe_latched() {
                if !matches!(
                    mode,
                    ControlMode::Stopped | ControlMode::Coast | ControlMode::Brake
                ) {
                    return MotorCommandOutcome::RejectedSafety(SafetyReason::FailsafeLatched);
                }
                // The safe-mode command IS the acknowledgement — released
                // here at the host-command boundary only. Internal stop
                // paths (fault kill, step error) call `set_mode` directly
                // and keep the latch, so a failsafe brake that trips a
                // fault mid-stop still demands this acknowledgement.
                foc.acknowledge_failsafe();
            }

            // Apply the control mode
            match mode {
                ControlMode::Stopped => {
                    state.set_stopped();
                }
                _ => {
                    state.set_running(mode);
                }
            }
            if matches!(
                mode,
                ControlMode::Stopped | ControlMode::Coast | ControlMode::Brake
            ) {
                state.stop.record(StopCause::Commanded);
            } else {
                state.stop.arm();
            }
            if let Some(request) = protocol_request {
                state.drive_ownership.record_applied(request);
            }
            let physical_mode = if protocol_request.is_some() {
                foc.orient_drive_command(mode)
            } else {
                mode
            };
            foc.set_mode(physical_mode);
            MotorCommandOutcome::Applied
        });
        if let Some(request) = protocol_request {
            if outcome == MotorCommandOutcome::Applied {
                *saw_set_mode = true;
            }
            signal_motor_completion(request, outcome);
        }
    }

    // Fail-safe: while the link is inactive (liveness timed out / host gone),
    // bring the motor down via the configured failsafe policy regardless of
    // the last commanded mode (Coast policy reproduces the legacy hard Stop;
    // ControlledStop regen-brakes the board to rest). Runs in the ISR, so it
    // doesn't depend on any async task to react to link loss; the faster
    // command-staleness deadman in `run_foc_cycle` arms the same path. After
    // reconnect the host must acknowledge with Stopped before running again
    // (failsafe latch).
    //
    // The safe standing states are exempt, same as the deadman: a parked
    // board must stay braked through link loss (Brake), and a commanded
    // free-wheel stays a free-wheel (Coast) — "braking" Coast would drive
    // the current loop into floated phases anyway. The shared state is NOT
    // forced to stopped here: the failsafe is still actively driving the
    // motor (until standstill) — it syncs at the failsafe terminal in
    // `run_foc_cycle`, so e.g. the config server's motor-running gate can't
    // admit a flash stall mid-brake.
    if !link_active
        && !ISR_FLAGS.detection_active.load(Ordering::Relaxed)
        && !matches!(
            foc.mode(),
            ControlMode::Stopped | ControlMode::Coast | ControlMode::Brake
        )
    {
        // Edge-detect on the failsafe not yet running: this gate re-fires
        // every cycle while the link stays down.
        if !foc.failsafe_active() {
            isr_log::raise(isr_log::Event::FailsafeLinkLost);
            record_stop(state_mutex, StopCause::LinkLost);
        }
        foc.enter_failsafe();
    }

    foc.mode()
}

/// Re-raise the stored-config warnings each cycle while the condition
/// holds, so a host clear only sticks once the records are repaired.
#[cfg(feature = "storage")]
#[inline(never)]
fn raise_stored_config_faults<F: PlatformFault>(
    state: &MotorControlState,
    fault_registry: &FaultRegistry<F>,
) {
    let categories = [
        (
            !state.board_calibration_valid,
            FaultCategory::CalibrationFault,
        ),
        (state.config_records_corrupt, FaultCategory::ConfigCorrupt),
    ];
    for (active, category) in categories {
        if active && let Some(fault) = F::from_category(category) {
            fault_registry.set(fault);
        }
    }
}

#[inline(never)]
fn report_observer_restart<F: PlatformFault>(fault_registry: &FaultRegistry<F>) {
    if let Some(fault) = F::from_category(FaultCategory::ObserverNonFinite) {
        fault_registry.set(fault);
    }
}

/// One FOC cycle of driver work, shared by every platform ISR.
///
/// Call with exclusive access to the FOC driver after reading the ADC:
/// applies pending [`DriverCommand`]s, gates on faults, runs the FOC step
/// and checks the measured currents. Returns the cycle telemetry, or None
/// when the step was skipped (faulted) or failed.
// Faults are raised via `PlatformFault::from_category` /
// `from_hall_kind` — no per-category value parameters.
#[cfg_attr(feature = "isr-speed", optimize(speed))]
#[cfg_attr(
    all(feature = "compact-foc", target_arch = "arm", target_os = "none"),
    unsafe(link_section = ".text.foc_cycle")
)]
pub fn run_foc_cycle<P, C, Ph, S, F>(
    state_mutex: &CriticalSectionMutex<RefCell<MotorControlState>>,
    fault_registry: &FaultRegistry<F>,
    driver: &mut FocDriver<P, C, Ph, S>,
    vbus: ElectricPotential,
    now_ticks: u64,
    prepared_board: &PreparedBoardConfig,
) -> Option<FocOutput>
where
    P: PhasePwm,
    C: CurrentSensor,
    Ph: PhaseProvider,
    S: SinCos,
    F: PlatformFault,
{
    let board = prepared_board.board();
    driver.set_vbus(vbus);
    let check_deadman = driver.deadman_check_due();
    if check_deadman {
        if driver.phase_mut().service() {
            report_observer_restart(fault_registry);
        }
        driver
            .phase_mut()
            .publish_startup_diag(crate::runtime::diag::set_startup);
    }

    let prof_t0 = isr_prof::now();

    struct CycleInputs {
        link_active: bool,
        fet_t: Option<i16>,
        motor_t: Option<i16>,
        #[cfg(feature = "detection")]
        excitation_present: bool,
    }

    // One consolidated CS for everything this cycle needs from / mirrors
    // into the shared state (link flag, previous-cycle temperatures,
    // derating scales). These used to be four separate CS + RefCell
    // entries per cycle — pure lock overhead in the ISR. The derating
    // mirror carries the previous cycle's value. Derating itself is
    // refreshed at the decimated service cadence.
    let CycleInputs {
        link_active,
        fet_t,
        motor_t,
        #[cfg(feature = "detection")]
        excitation_present,
    } = critical_section::with(|cs| {
        let mut st = state_mutex.borrow(cs).borrow_mut();
        #[cfg(feature = "storage")]
        if !st.board_calibration_valid || st.config_records_corrupt {
            raise_stored_config_faults(&st, fault_registry);
        }
        st.derating = driver.derating();
        st.failsafe = if driver.failsafe_active() {
            FailsafeState::Stopping
        } else if driver.failsafe_latched() {
            FailsafeState::Latched
        } else {
            FailsafeState::Idle
        };
        CycleInputs {
            link_active: st.link_active,
            fet_t: st.last_adc.fet_temp_c_x10(),
            motor_t: st.last_adc.motor_temp_c_x10(),
            // Admit a packet at the cycle boundary, including preparing,
            // completed and cancelled reservations that still need cleanup.
            // A packet installed later must wait for the next full cycle.
            #[cfg(feature = "detection")]
            excitation_present: st.excitation.program.is_some(),
        }
    });

    let prev_mode = driver.mode();
    let mut saw_set_mode = false;
    let mode = process_commands_inner(
        state_mutex,
        driver,
        fault_registry,
        &mut saw_set_mode,
        link_active,
    );
    publish_current_offset_outcome(state_mutex, driver);

    // Commands execute now; only a due outer PI may wait one cycle.
    driver.defer_velocity_for_cycle(saw_set_mode);

    // Command-staleness deadman (ISR-resident — survives an async-executor
    // hang): stamp on a fresh setpoint; a stale link while running raises
    // the CommTimeout fault, whose GracefulStop severity the gate below
    // turns into the configured failsafe. See docs/safety.md (Layer 2) and
    // docs/notes/fault-overhaul.md. The deadman/link gate are DETECTORS;
    // the severity gate is the executor. Fresh drive activity clears the
    // fault. The post-failsafe re-arm latch still requires an explicit
    // safe mode before driving again.
    if saw_set_mode {
        driver.note_command_tick(now_ticks);
        fault_registry.clear(FaultCategory::CommTimeout);
    }
    // Layer-1 mirror: the link gate inside process_commands already armed
    // the failsafe directly (it predates the fault path and stays as belt
    // and braces); raising the fault here makes the event visible to the
    // host/remote instead of silent.
    let link_lost = !link_active;
    let in_safe_mode = matches!(
        mode,
        ControlMode::Stopped | ControlMode::Coast | ControlMode::Brake
    );
    // Link-loss is suspended during a device-side detection (see
    // `ISR_FLAGS.detection_active`); the command-staleness deadman is not, so a hung
    // detection still raises CommTimeout.
    let link_lost_unacked =
        link_lost && !in_safe_mode && !ISR_FLAGS.detection_active.load(Ordering::Relaxed);
    let deadman_expired = check_deadman && {
        let staleness = driver.command_staleness_us(now_ticks);
        driver.deadman_expired_with(staleness, now_ticks)
    };
    if (deadman_expired || link_lost_unacked)
        && let Some(f) = F::from_category(FaultCategory::CommTimeout)
    {
        // Record the stop on the raise edge, naming the detector: the two
        // have different bench remedies (host affirm cadence vs transport
        // drop).
        if !fault_registry.has_category(FaultCategory::CommTimeout) {
            record_stop(
                state_mutex,
                if deadman_expired {
                    StopCause::Deadman
                } else {
                    StopCause::LinkLost
                },
            );
        }
        // No FaultDetail: building one here cost every motion cycle ~40 CPU
        // cycles of codegen in run_foc_cycle on the MK5 bench, in line or
        // out. The status' stop cause names the detector.
        fault_registry.set(f);
    }

    // Shared protection: voltage-excursion integrators, temperature
    // thresholds, graduated derating (one core implementation — the
    // per-platform ISR copies are gone). Temperatures come from the
    // previous cycle's ADC snapshot in the shared state — one cycle of
    // staleness is nothing on a thermal time scale.
    let prof_t1 = isr_prof::now();
    isr_prof::add(&isr_prof::CYCLE_CMD, prof_t0, prof_t1);

    driver.run_protection(fault_registry, prepared_board, vbus, fet_t, motor_t);
    if fault_registry.any_stopping() {
        cancel_detection();
        driver.end_commissioning();
    }

    let prof_t2 = isr_prof::now();
    isr_prof::add(&isr_prof::CYCLE_PROT, prof_t1, prof_t2);

    // Spurious break-input trips during PWM channel enable can latch an
    // OverCurrent fault right at start (seen on G431: COMP→BKIN glitch when
    // MOE re-arms). Scoped to the OverCurrent category: clearing the whole
    // registry here would bypass the host-acknowledged fault latch for
    // unrelated faults. A real latched OverCurrent cannot reach this line —
    // process_commands refuses the Stopped→active transition while any
    // stopping-class fault is registered (`any_stopping`).
    if matches!(prev_mode, ControlMode::Stopped) && mode != ControlMode::Stopped {
        fault_registry.clear(FaultCategory::OverCurrent);
    }

    // Severity gate (docs/notes/fault-overhaul.md): Kill cuts PWM now,
    // GracefulStop routes through the failsafe machinery, warnings are
    // report-only and never touch the motor.
    if fault_registry.any_kill() {
        #[cfg(feature = "detection")]
        let packet_aborted = critical_section::with(|cs| {
            state_mutex
                .borrow(cs)
                .borrow_mut()
                .excitation
                .abort(DetectionError::HardwareFault)
        });
        #[cfg(feature = "detection")]
        if packet_aborted {
            excitation::DONE_WAKER.wake();
        }
        // Edge log: safe_off() latches Stopped, so this fires once per trip.
        if !matches!(driver.mode(), ControlMode::Stopped) {
            isr_log::raise(isr_log::Event::KillCutGate);
        }
        // Cut the gate drive NOW, re-asserted every cycle the Kill stays
        // latched. `set_mode(Stopped)` alone only floats the bridge on the
        // next step() in Stopped mode, which the early return below skips —
        // and a software-only Kill (integrated OverVoltage) has no hardware
        // break to do it for us, so without this the timer holds its last
        // commanded duty and the phases stay energized.
        driver.safe_off();
        // A Kill fault takes over from any in-progress failsafe brake (e.g.
        // the OverVoltage that regen braking can itself raise) — drop to
        // high-Z and don't resume braking into the same fault after it
        // clears.
        driver.failsafe_reset();
        // Mirror into the shared state: without this the host kept seeing
        // Running after a fault stop (and the config server's motor-running
        // gate stayed Busy forever). The Error latch is released by
        // process_commands once the host clears the registry.
        let cause = StopCause::Fault(fault_registry.worst_category());
        critical_section::with(|cs| {
            let mut state = state_mutex.borrow(cs).borrow_mut();
            state.set_error();
            state.stop.record(cause);
        });
        publish_current_offset_outcome(state_mutex, driver);
        return None;
    }
    // GracefulStop-class: the inverter is healthy — bring the vehicle down
    // via the configured failsafe (ramp / controlled stop) instead of
    // dropping torque instantly. Safe standing states are exempt: a parked
    // Brake must persist through a fault, Stopped/Coast have nothing to
    // stop. No Error latch — restart stays blocked by the any_stopping()
    // start gate while the fault is active, plus the failsafe re-arm latch
    // (explicit safe-mode acknowledgement) after it clears.
    if fault_registry.any_stopping()
        && !matches!(
            driver.mode(),
            ControlMode::Stopped | ControlMode::Coast | ControlMode::Brake
        )
    {
        if !driver.failsafe_active() {
            isr_log::raise(isr_log::Event::FailsafeStoppingFault);
            record_stop(
                state_mutex,
                StopCause::Fault(fault_registry.worst_category()),
            );
        }
        driver.enter_failsafe();
    }

    let prof_t3 = isr_prof::now();
    isr_prof::add(&isr_prof::CYCLE_CMD, prof_t2, prof_t3);

    #[cfg(feature = "detection")]
    if excitation_present {
        use crate::foc::detection::DetectionError;
        use crate::foc::detection::excitation::BurstAction;
        let next = critical_section::with(|cs| {
            let mut state = state_mutex.borrow(cs).borrow_mut();
            let cycle = state.last_adc.seq.wrapping_add(1);
            let ex = &mut state.excitation;
            if ex.cancelled && ex.program.is_some() {
                ex.program = None;
                return Some(BurstAction::Stop);
            }
            if !ex.running() {
                return None;
            }
            let program = ex.program?;
            let starting_in_hold = matches!(driver.mode(), ControlMode::OpenLoop {
                velocity, current, angle: angle_rad, ..
            } if velocity == ElectricalAngularVelocity::ZERO
                && current == program.hold_current
                && angle_rad == program.angle);
            if fault_registry.any_stopping()
                || driver.failsafe_active()
                || saw_set_mode
                || !ISR_FLAGS.detection_active.load(Ordering::Relaxed)
                || ex.authority.is_some_and(|token| !token.is_current())
                || detection_cancelled()
                || (ex.index == 0 && !starting_in_hold)
            {
                ex.abort(DetectionError::HardwareFault);
                cancel_detection();
                return Some(BurstAction::Stop);
            }
            if let Err(e) = ex.check_timing(cycle, now_ticks as u32, driver.dt()) {
                ex.abort(e);
                cancel_detection();
                return Some(BurstAction::Stop);
            }
            // Copy only a small program descriptor while IRQs are masked.
            Some(if ex.index < usize::from(program.samples) {
                let (vd, vq) = ex.voltages[ex.index];
                BurstAction::Voltage {
                    vd: program.vd_hold + vd,
                    vq: program.vq_hold + vq,
                    angle: program.angle,
                    compensation_current: ex.compensation_current,
                }
            } else {
                BurstAction::Hold(program)
            })
        });
        if let Some(action) = next {
            if matches!(&action, BurstAction::Stop) {
                excitation::DONE_WAKER.wake();
            }
            let voltage_packet = matches!(&action, BurstAction::Voltage { .. });
            let next = match action {
                BurstAction::Stop => ControlMode::Stopped,
                BurstAction::Voltage {
                    vd,
                    vq,
                    angle,
                    compensation_current,
                } => {
                    driver.set_detection_voltage(vd, vq, angle, compensation_current);
                    driver.mode()
                }
                BurstAction::Hold(program) => program.hold_mode(),
            };
            if !voltage_packet {
                driver.set_mode(next);
            }
            critical_section::with(|cs| {
                let mut state = state_mutex.borrow(cs).borrow_mut();
                if next == ControlMode::Stopped {
                    state.set_stopped();
                } else {
                    state.set_running(next);
                }
            });
        }
    }

    let was_failsafe = driver.failsafe_active();
    let step_result = driver.step(now_ticks);
    if driver.commissioning_source_constrained() {
        ISR_FLAGS
            .detection_source_constrained
            .store(true, Ordering::Release);
    }
    publish_current_offset_outcome(state_mutex, driver);
    let prof_t4 = isr_prof::now();
    isr_prof::add(&isr_prof::CYCLE_STEP, prof_t3, prof_t4);
    let result = match step_result {
        Ok(telem) => {
            // Instantaneous per-phase overcurrent check against the board
            // ABS line (the dq-magnitude trip inside step() is the other
            // Kill detector; both deliberately single-sample — current
            // moves fast, unlike voltage).
            let limit = board.max_phase_current;
            if (telem.ia.abs() > limit || telem.ib.abs() > limit || telem.ic.abs() > limit)
                && !fault_registry.has_category(FaultCategory::OverCurrent)
                && let Some(f) = F::from_category(FaultCategory::OverCurrent)
            {
                // No phase currents in the fault: same codegen cost as
                // CommTimeout's detail above.
                fault_registry.set(f);
            }
            Some(telem)
        }
        Err(_e) => {
            if matches!(_e, StepError::SourceLimit) {
                ISR_FLAGS
                    .detection_source_limited
                    .store(true, Ordering::Release);
                cancel_detection();
                driver.end_commissioning();
            }
            isr_log::raise(isr_log::Event::StepError(_e));
            record_stop(
                state_mutex,
                StopCause::StepError(match _e {
                    StepError::NotCalibrated => StepErrorKind::NotCalibrated,
                    StepError::Overcurrent => StepErrorKind::Overcurrent,
                    StepError::SourceLimit => StepErrorKind::SourceLimit,
                }),
            );
            if matches!(_e, StepError::Overcurrent) {
                // The driver tripped its dq-magnitude protection (and cut
                // PWM itself). Surface it: latch the fault so the host sees
                // the cause and restart stays blocked until an explicit
                // clear — previously this trip was silent (the per-phase
                // registry check below only runs on Ok-telemetry, and its
                // threshold differs from the dq one).
                if let Some(f) = F::from_category(FaultCategory::OverCurrent) {
                    fault_registry.set(f);
                }
                critical_section::with(|cs| state_mutex.borrow(cs).borrow_mut().set_error());
            } else {
                // Couldn't run (sensor not calibrated / unimplemented
                // mode): mirror the stop so the host doesn't see a phantom
                // Running.
                critical_section::with(|cs| state_mutex.borrow(cs).borrow_mut().set_stopped());
            }
            if mode != ControlMode::Stopped {
                driver.set_mode(ControlMode::Stopped);
            }
            driver.failsafe_reset();
            None
        }
    };

    if fault_registry.any_stopping() {
        cancel_detection();
    }
    #[cfg(feature = "detection")]
    let (excitation_done, excitation_failed) = if excitation_present {
        critical_section::with(|cs| {
            let mut state = state_mutex.borrow(cs).borrow_mut();
            let cycle = state.last_adc.seq.wrapping_add(1);
            let ex = &mut state.excitation;
            if !ex.running() {
                return (false, false);
            }
            let Some(telem) = result.filter(|_| !fault_registry.any_stopping()) else {
                ex.abort(DetectionError::HardwareFault);
                cancel_detection();
                return (true, true);
            };
            let Some(program) = ex.program else {
                return (false, false);
            };
            let (alpha, beta) = board
                .current_sense_topology
                .clarke((telem.ia, telem.ib, telem.ic));
            if !program.current_in_budget(alpha, beta) {
                ex.abort(DetectionError::HardwareFault);
                cancel_detection();
                return (true, true);
            }
            if ex.index == usize::from(program.samples) {
                // The retained PI hold was actually stepped before completion.
                ex.outcome = Some(Ok(()));
                return (true, false);
            } else {
                ex.samples[ex.index] = BurstSample {
                    alpha,
                    beta,
                    cycle,
                    tick_us: now_ticks as u32,
                };
                ex.index += 1;
            }
            (false, false)
        })
    } else {
        (false, false)
    };
    #[cfg(feature = "detection")]
    if excitation_done {
        excitation::DONE_WAKER.wake();
    }
    #[cfg(feature = "detection")]
    if excitation_failed {
        driver.safe_off();
        critical_section::with(|cs| state_mutex.borrow(cs).borrow_mut().set_stopped());
    }

    // Hall-degradation bridge — after the step, which is where the phase
    // manager refreshed its health. STICKY by design: set-only, never
    // cleared here. A sensor that lied once mid-ride stays on record until
    // the host clears it (`faults clear`), even though the live fallback
    // behavior recovers the moment the hall does; partial-failure health
    // flapping (Ok↔Invalid every revolution) must not buzz the remote at
    // rev rate. Warning class: the vehicle rides through on the fallback
    // chain (docs/notes/fault-overhaul.md §5).
    if let Some(kind) = driver.phase().hall_fault()
        && let Some(fault) = F::from_hall_kind(kind)
    {
        fault_registry.set(fault);
    }

    // The failsafe terminal transition (brake finished / aborted → Stopped,
    // or clean-stop → parking Brake) happens inside step(); mirror it into
    // the shared state so telemetry and the config server's motor-running
    // gate see the truth. While the brake is still running the state stays
    // Running — a flash stall must not be admitted mid-brake.
    if was_failsafe && !driver.failsafe_active() {
        let terminal_mode = driver.mode();
        critical_section::with(|cs| {
            let mut state = state_mutex.borrow(cs).borrow_mut();
            match terminal_mode {
                ControlMode::Stopped => state.set_stopped(),
                // ParkBrake terminal (mirrors how a direct Brake command is
                // recorded: running with mode = Brake).
                other => state.set_running(other),
            }
        });
    }

    isr_prof::add(&isr_prof::CYCLE_TAIL, prof_t4, isr_prof::now());

    result
}

/// Enqueue a diagnostic current-offset measurement and await its ISR-owned
/// completion. The operation itself continues safely if this future is
/// cancelled; its state machine always floats the bridge before publishing.
#[cfg(feature = "offset-diagnostics")]
pub async fn measure_current_offsets(
    request: CurrentOffsetRequest,
) -> Result<CurrentOffsetReport, CurrentOffsetError> {
    if ISR_FLAGS
        .boot_current_offset_pending
        .load(Ordering::Acquire)
    {
        return Err(CurrentOffsetError::Busy);
    }
    if ISR_FLAGS
        .current_offset_request_pending
        .swap(true, Ordering::AcqRel)
    {
        return Err(CurrentOffsetError::Busy);
    }
    // Release the claim if this waiter is cancelled before the request is queued.
    let enqueue = core::mem::DropGuard::new((), |()| {
        ISR_FLAGS
            .current_offset_request_pending
            .store(false, Ordering::Release);
    });
    CURRENT_OFFSET_DONE.reset();
    CMD_CHANNEL
        .send(DriverCommand::StartCurrentOffsetCalibration(request))
        .await;
    // From here the queued ISR operation owns clearing the pending flag,
    // even if this waiter is cancelled.
    core::mem::DropGuard::dismiss(enqueue);
    CURRENT_OFFSET_DONE.wait().await
}

fn publish_current_offset_outcome<P, C, Ph, S>(
    state_mutex: &CriticalSectionMutex<RefCell<MotorControlState>>,
    driver: &mut FocDriver<P, C, Ph, S>,
) where
    P: PhasePwm,
    C: CurrentSensor,
    Ph: PhaseProvider,
    S: SinCos,
{
    if let Some(outcome) = driver.take_current_offset_outcome() {
        #[cfg(feature = "offset-diagnostics")]
        ISR_FLAGS
            .current_offset_request_pending
            .store(false, Ordering::Release);
        critical_section::with(|cs| {
            let mut state = state_mutex.borrow(cs).borrow_mut();
            state.driver_operation = DriverOperation::Idle;
        });
        CURRENT_OFFSET_DONE.signal(outcome);
    }
}

/// Update state with new telemetry from ISR
///
/// Call this after running FOC step to update the global state
/// with fresh telemetry data.
pub fn update_telemetry(
    state_mutex: &CriticalSectionMutex<RefCell<MotorControlState>>,
    adc: AdcSnapshot,
    hall: Option<HallSnapshot>,
    foc: FocOutput,
) -> u8 {
    // Update state and return the same cycle's applied pole-pair count.
    let pole_pairs = critical_section::with(|cs| {
        let mut state = state_mutex.borrow(cs).borrow_mut();
        state.update_adc(adc);
        // None is a current unavailable/invalid reading, not permission to
        // retain an old valid speed beside a fresh ADC snapshot.
        state.last_hall = hall;
        state.update_foc(foc);
        state.motor_pole_pairs
    });

    // Wake calibration/detection task if waiting for FOC cycle
    TELEM_WAKER.wake();
    pole_pairs
}

#[cfg(test)]
mod tests {
    use super::*;
    #[cfg(feature = "storage")]
    use crate::storage::{BoardCalibrationConfig, RuntimeConfig};
    use std::sync::{Arc, atomic::AtomicUsize};

    struct Counter(AtomicUsize);
    impl std::task::Wake for Counter {
        fn wake(self: Arc<Self>) {
            self.0.fetch_add(1, Ordering::Relaxed);
        }
        fn wake_by_ref(self: &Arc<Self>) {
            self.0.fetch_add(1, Ordering::Relaxed);
        }
    }

    fn publish_cycle(
        notification: &CycleNotification,
        state: &CriticalSectionMutex<RefCell<MotorControlState>>,
        seq: u32,
    ) {
        let mut foc = FocOutput::empty();
        foc.iq.value = seq as f32;
        critical_section::with(|cs| {
            let mut state = state.borrow(cs).borrow_mut();
            state.update_adc(AdcSnapshot::new(0, 0, 0, 24_000, seq));
            state.update_foc(foc);
        });
        notification.wake();
    }

    struct PublishOnWake {
        notification: Arc<CycleNotification>,
        state: Arc<CriticalSectionMutex<RefCell<MotorControlState>>>,
    }

    impl std::task::Wake for PublishOnWake {
        fn wake(self: Arc<Self>) {
            self.wake_by_ref();
        }
        fn wake_by_ref(self: &Arc<Self>) {
            publish_cycle(&self.notification, &self.state, 1);
        }
    }

    #[test]
    fn completed_or_cancelled_cycle_wait_does_not_leave_adc_rate_wakeups() {
        let counter = Arc::new(Counter(AtomicUsize::new(0)));
        let waker = core::task::Waker::from(counter.clone());
        let notification = CycleNotification::new();
        notification.register(&waker);
        for _ in 0..100 {
            notification.wake();
        }
        assert_eq!(counter.0.load(Ordering::Relaxed), 1);
        notification.register(&waker);
        notification.cancel();
        notification.wake();
        assert_eq!(counter.0.load(Ordering::Relaxed), 1);
        notification.register(&waker);
        notification.wake();
        assert_eq!(counter.0.load(Ordering::Relaxed), 2);
    }

    #[test]
    fn publication_at_registration_boundaries_is_observed_without_lingering_wakes() {
        #[derive(Clone, Copy, Debug)]
        enum Publication {
            BeforeRegister,
            DuringRegister,
            AfterRegister,
            AfterPending,
        }
        for point in [
            Publication::BeforeRegister,
            Publication::DuringRegister,
            Publication::AfterRegister,
            Publication::AfterPending,
        ] {
            let notification = Arc::new(CycleNotification::new());
            let state = Arc::new(CriticalSectionMutex::new(RefCell::new(
                MotorControlState::new(),
            )));
            let counter = Arc::new(Counter(AtomicUsize::new(0)));
            let waker = core::task::Waker::from(counter.clone());
            let previous_seq = critical_section::with(|cs| state.borrow(cs).borrow().last_adc.seq);
            match point {
                Publication::BeforeRegister => publish_cycle(&notification, &state, 1),
                Publication::DuringRegister => {
                    // AtomicWaker retains a cancelled registration. Replacing
                    // it invokes this callback INSIDE register(), before the
                    // new CycleNotification subscription has been armed.
                    let publisher = core::task::Waker::from(Arc::new(PublishOnWake {
                        notification: notification.clone(),
                        state: state.clone(),
                    }));
                    notification.register(&publisher);
                    notification.cancel();
                }
                _ => {}
            }
            notification.register(&waker);
            match point {
                Publication::AfterRegister => publish_cycle(&notification, &state, 1),
                Publication::AfterPending => {
                    assert_eq!(
                        critical_section::with(|cs| state.borrow(cs).borrow().last_adc.seq),
                        previous_seq
                    );
                    std::thread::scope(|scope| {
                        scope.spawn(|| publish_cycle(&notification, &state, 1));
                    });
                }
                _ => {}
            }
            // This is the consumer's register-before-sequence-recheck
            // protocol: a missed notification is harmless only if the
            // recheck observes the complete, matching publication.
            critical_section::with(|cs| {
                let state = state.borrow(cs).borrow();
                assert_ne!(state.last_adc.seq, previous_seq, "{point:?}");
                assert_eq!((state.last_adc.seq, state.last_foc.iq.value), (1, 1.0));
            });
            let expected_wakes = usize::from(matches!(
                point,
                Publication::AfterRegister | Publication::AfterPending
            ));
            assert_eq!(
                counter.0.load(Ordering::Relaxed),
                expected_wakes,
                "{point:?}"
            );
            // Completion drops the subscription, including when publication
            // happened during register() and left a newly armed flag behind.
            notification.cancel();
            for seq in 2..=100 {
                publish_cycle(&notification, &state, seq);
            }
            assert_eq!(
                counter.0.load(Ordering::Relaxed),
                expected_wakes,
                "{point:?}"
            );

            notification.register(&waker);
            notification.cancel();
            publish_cycle(&notification, &state, 101);
            assert_eq!(
                counter.0.load(Ordering::Relaxed),
                expected_wakes,
                "cancelled {point:?}"
            );
        }
    }

    #[cfg(feature = "storage")]
    #[test]
    fn board_calibration_boot_validation_and_measurement_scale() {
        let mut state = MotorControlState::new();
        let mut config = RuntimeConfig::default();
        state.load_board_calibration(&config);
        assert!(state.board_calibration_valid);
        config.board_calibration = Some(BoardCalibrationConfig { vbus_gain: 1.01 });
        state.load_board_calibration(&config);
        let mutex = CriticalSectionMutex::new(RefCell::new(state.clone()));
        assert_eq!(calibrated_vbus_mv(&mutex, 24_000), 24_240);
        config.board_calibration_invalid = true;
        state.load_board_calibration(&config);
        assert!(!state.board_calibration_valid);
        assert_eq!(state.board_calibration, BoardCalibrationConfig::IDENTITY);
        config.board_calibration_invalid = false;
        config.board_calibration.as_mut().unwrap().vbus_gain = f32::NAN;
        state.load_board_calibration(&config);
        assert!(!state.board_calibration_valid);
    }

    #[test]
    fn stop_does_not_clear_error_latch() {
        // A Stopped command (or the link-loss failsafe, which uses the same
        // path) must not silently un-latch the Error state: only an explicit
        // fault clear may. Otherwise "stop, then run" bypasses every latched
        // fault.
        let mut st = MotorControlState::new();
        st.set_error();
        st.set_stopped();
        assert_eq!(st.motor_state, MotorState::Error, "Stop cleared the latch");
        assert_eq!(st.control_mode, ControlMode::Stopped);

        st.clear_error();
        assert_eq!(st.motor_state, MotorState::Stopped);
    }
}
