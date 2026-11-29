//! Phase provider trait for FOC control
//!
//! Abstracts electrical phase angle provision, allowing FocDriver to work
//! with any phase source (Hall, Encoder, Observer, or combinations).

use crate::foc::hall_sensor::{HallFaultKind, PreparedHallCalibration};
#[cfg(feature = "storage")]
use crate::storage::HallTuningConfig;
use crate::units::{
    ConstZero, ElectricCurrent, ElectricPotential, ElectricalAngle, ElectricalAngularVelocity, Time,
};

/// Output from phase provider
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct PhaseOutput {
    /// Electrical angle (0 to 2π)
    pub angle: ElectricalAngle,
    /// Commutation-frame electrical velocity, including frame tracking.
    /// Use [`PhaseProvider::rotor_velocity`] for physical motion feedback.
    pub velocity: ElectricalAngularVelocity,
}

/// Estimated physical rotor velocity, distinct from commutation-frame corrections.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct RotorVelocityEstimate(ElectricalAngularVelocity);

/// Generation of the physical-motion reference, independent of ordinary samples.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct MotionReferenceEpoch(u32);

impl MotionReferenceEpoch {
    pub fn advance(&mut self) {
        self.0 = self.0.wrapping_add(1);
    }
}

impl RotorVelocityEstimate {
    /// A finite electrical angular velocity. Zero is a usable estimate.
    pub fn new(velocity: ElectricalAngularVelocity) -> Option<Self> {
        velocity.is_finite().then_some(Self(velocity))
    }

    pub fn velocity(self) -> ElectricalAngularVelocity {
        self.0
    }
}

/// Bridge ownership requested by the sensorless startup sequencer.
/// Read before commutation; a provider update may change it for the next cycle.
/// Angle trust remains independent: a startup frame and a rotor estimate have
/// different validity rules.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub enum StartupStatus {
    /// Normal commutation; startup does not constrain the current request.
    #[default]
    Inactive,
    /// Apply a zero vector and feed measured currents back without running PI.
    ShortProbe,
    /// Startup owns commutation and scales the requested current.
    Driving { current_scale: f32 },
}

impl StartupStatus {
    /// Whether startup owns the bridge, including short-circuit probing.
    pub fn is_active(self) -> bool {
        !matches!(self, Self::Inactive)
    }

    /// Whether the current loop must yield to the short probe.
    pub fn wants_short(self) -> bool {
        matches!(self, Self::ShortProbe)
    }

    /// Current multiplier while startup drives; probes bypass current control.
    pub fn current_scale(self) -> f32 {
        match self {
            Self::Driving { current_scale } => current_scale,
            Self::Inactive | Self::ShortProbe => 1.0,
        }
    }
}

/// Input for phase provider update
#[derive(Clone, Copy, Debug, Default)]
pub struct PhaseInput {
    /// α voltage that acted on the motor over the sampling interval
    /// ending at this cycle's current sample — NOT the command computed
    /// this cycle, which only acts after the actuation delay (see
    /// `FocDriver::set_actuation_delay`).
    pub v_alpha: ElectricPotential,
    /// β counterpart of [`v_alpha`](Self::v_alpha).
    pub v_beta: ElectricPotential,
    /// Measured α current
    pub i_alpha: ElectricCurrent,
    /// Measured β current
    pub i_beta: ElectricCurrent,
    /// Time step
    pub dt: Time,
}

/// Provides electrical phase angle to FOC controller
///
/// This trait abstracts the source of electrical angle, allowing FocDriver
/// to work with:
/// - Hardware sensors (Hall, Encoder)
/// - Software observers (Back-EMF, HFI)
/// - Hybrid modes (sensor + observer blending)
/// - Manual/open-loop control
///
/// ## Control Flow
///
/// ```text
/// ┌──────────────────────────────────────────────────────────┐
/// │                     FOC Control Step                      │
/// │                                                          │
/// │  1. phase.get()           ← Get angle for transforms     │
/// │  2. Read currents         ← ADC sampling                 │
/// │  3. Run FOC math          ← Clarke/Park/PI/SVPWM         │
/// │  4. Apply PWM duties      ← Hardware output              │
/// │  5. phase.update(input)   ← Feed back for next step      │
/// │                                                          │
/// └──────────────────────────────────────────────────────────┘
/// ```
///
/// ## Timing contract
///
/// `update()` at step N sees measurements up to the step-N current sample
/// (time `t_N`), but its output is consumed by `get()` at step N+1, whose
/// Park transform needs the rotor angle at `t_{N+1} = t_N + dt`. So the
/// output of `update()` is the PREDICTED state at the next sampling
/// instant. Every source must honor this: a sensor sample taken at `t_N`
/// is extrapolated by `ω·dt`; a PLL of the form "compare the measurement
/// with the previous output, then advance by `ω·dt`" already predicts one
/// step and must not be advanced again. A one-period violation parks the
/// current vector `ω·dt` off the q axis while the controller's own frame
/// reports id = 0 (see `commutation_frame_tracks_rotor_at_sample_instant`).
pub trait PhaseProvider {
    /// Increment on accepted reference/source/model changes or discontinuous
    /// fallback changes. Ordinary sensor edges and continuous blending retain
    /// their epoch. Immutable simple providers may keep the default generation.
    fn motion_reference_epoch(&self) -> MotionReferenceEpoch {
        MotionReferenceEpoch::default()
    }

    /// Physical velocity from the selected sensor/estimator, before corrections
    /// used only to move the commutation frame. `None` means unavailable, not
    /// zero. Commanded manual/open-loop motion must not claim a measurement.
    /// Simple physical providers must explicitly opt in; the default is unknown.
    fn rotor_velocity(&self) -> Option<RotorVelocityEstimate> {
        None
    }

    /// Whether the selected commutation policy consumes the Hall reference.
    /// Used at command admission; manual/sensorless providers default to false.
    fn requires_hall_reference(&self) -> bool {
        false
    }

    /// Apply a prepared Hall reference; default providers explicitly reject.
    fn apply_hall_calibration(&mut self, _prepared: &PreparedHallCalibration) -> bool {
        false
    }

    #[cfg(feature = "storage")]
    fn apply_hall_tuning(&mut self, _tuning: &HallTuningConfig) -> bool {
        false
    }

    /// Install a prepared motor model. Providers without model support reject
    /// explicitly, so configuration cannot acknowledge a partial application.
    #[cfg(feature = "storage")]
    fn apply_motor_model(
        &mut self,
        _model: &mut super::PreparedPhaseModel,
    ) -> Option<super::PhaseSource> {
        None
    }

    /// Coherent startup request for the current cycle. The default adapts the
    /// legacy accessors so existing providers keep working; providers with a
    /// sequencer should override this from their state in one place.
    fn startup_status(&self) -> StartupStatus {
        if self.wants_short() {
            StartupStatus::ShortProbe
        } else if self.is_starting() {
            StartupStatus::Driving {
                current_scale: self.startup_current_scale(),
            }
        } else {
            StartupStatus::Inactive
        }
    }

    /// Rotor state at THIS step's current-sampling instant, as predicted
    /// by the previous [`update`](Self::update).
    ///
    /// Called at the START of each control step to obtain the electrical
    /// angle for Park/Clarke transforms.
    fn get(&self) -> PhaseOutput;

    /// Update with latest measurements
    ///
    /// Called at the END of each control step with the voltage that acted
    /// over the last sampling interval and this step's measured currents;
    /// leaves [`get`](Self::get) returning the predicted state at the NEXT
    /// sampling instant (see the timing contract above).
    ///
    /// # Arguments
    /// * `input` - Voltages and currents from the current step
    /// * `now_ticks` - Current timestamp in sensor's tick timebase
    fn update(&mut self, input: &PhaseInput, now_ticks: u64);

    /// dq voltage to inject this cycle (HFI carrier), in the rotor frame
    /// at [`get`](Self::get)'s angle.
    ///
    /// The control loop must read this BETWEEN `get()` and `update()` and
    /// add it to the PI outputs (`FocController::step_with_injection`):
    /// the estimator demodulates the currents fed to the next `update()`
    /// against this exact carrier sample, and `update()` then advances the
    /// carrier. Default: no injection (sources without HFI).
    fn injection(&self) -> (ElectricPotential, ElectricPotential) {
        (ElectricPotential::ZERO, ElectricPotential::ZERO)
    }

    /// Request a switch of the angle source (host command).
    ///
    /// Returns whether the request was applied. The default declines:
    /// simple providers have exactly one source. `PhaseManager` overrides
    /// this with its validated [`set_source`](super::PhaseManager::set_source).
    fn request_source(&mut self, _source: super::source::PhaseSource) -> bool {
        false
    }

    /// Whether the angle estimate can be trusted down to (near) standstill.
    ///
    /// Used by the failsafe regen-brake, which must not commutate blind: a
    /// hardware sensor tracks the rotor to a full stop, but a pure back-EMF
    /// observer loses lock below its speed floor, so braking on it near zero
    /// speed would mis-commutate. Default `true` (direct-sensor providers).
    fn angle_trustworthy(&self) -> bool {
        true
    }

    /// Active hall degradation, if any — bridged into the fault registry as
    /// a sticky `HallError` warning by `run_foc_cycle` (set-only: recovery
    /// clears the behavior, not the record). Default: nothing to report.
    fn hall_fault(&self) -> Option<HallFaultKind> {
        None
    }

    /// Feed the measured |iq| to the estimation chain's physics
    /// acceleration prior (see `BackEmfObserver::set_accel_prior`).
    /// Default: no-op.
    fn note_torque_current(&mut self, _iq_abs: ElectricCurrent, _dt: Time) {}

    /// Housekeeping once per service frame (~1 kHz), outside the per-cycle
    /// update: restarts an observer whose state went non-finite and returns
    /// whether it did. Default: no-op.
    fn service(&mut self) -> bool {
        false
    }

    /// Hand the sensorless start counters and last-start trace to
    /// `publish` when they changed since the last call (`req/diag`).
    /// Default: nothing to report.
    fn publish_startup_diag(&mut self, _publish: fn(crate::types::diag::StartupDiag)) {}

    /// Back-EMF observer internals for diagnostics (the F405 Hall-edge
    /// recorder): `(phase_pll, phase_raw, velocity_pll, readiness_phase_err)`.
    /// Default: none (providers without an observer).
    fn debug_observer(
        &self,
    ) -> Option<(
        ElectricalAngle,
        ElectricalAngle,
        ElectricalAngularVelocity,
        ElectricalAngle,
    )> {
        None
    }

    /// Begin a sensorless cold start in `dir` (sign of the commanded
    /// torque/velocity) on the Stopped/Coast → drive transition.
    ///
    /// A pure back-EMF observer cannot commutate from standstill (no
    /// back-EMF), so `PhaseManager` overrides this to run a flying-restart
    /// probe then an open-loop ramp→hold→confirm sequence until the observer
    /// locks. The default is a no-op: sensored providers already have an angle
    /// at zero speed.
    fn begin_cold_start(&mut self, _dir: f32) {}

    /// Whether the driver should hold the bridge at zero voltage this cycle so
    /// the provider can read the back-EMF from the short-circuit current (the
    /// deadshort and confirm probes). Default: never. While true, the driver must NOT
    /// run the current loop — it applies the zero vector and feeds the measured
    /// current back through `update`.
    fn wants_short(&self) -> bool {
        false
    }

    /// Scale factor (0..=1) the driver applies to the commanded torque
    /// current while the provider's startup sequencer runs. Lets the ramp
    /// soft-start the current instead of step-engaging the full setpoint
    /// onto the rotor's undamped magnetic spring (bench 2026-07-06: a bad
    /// initial angle swings the rotor violently enough to spike |i_dq|
    /// past the overcurrent trip on ~1 in 3 cold starts — VESC ramps its
    /// lock current for the same reason). Default: no scaling.
    fn startup_current_scale(&self) -> f32 {
        1.0
    }

    /// Whether a startup sequencer (cold-start ramp / recovery nudge) owns
    /// commutation this cycle. The driver relaxes the command-staleness
    /// deadman to [`crate::motor::foc_driver::STARTUP_STALENESS_TIMEOUT_US`]
    /// while true — the sequence is a bounded device-local automaton whose
    /// ISR cost can starve the command pump (see that constant's doc).
    /// Default: never starting.
    fn is_starting(&self) -> bool {
        false
    }
}
