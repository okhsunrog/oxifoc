//! Ride screen: spring-loaded thumb throttle → `ControlMode::Throttle`.
//!
//! The UI exposes the raw stick position (`ride-input`, -1..1). Everything
//! safety-relevant happens here on the UI thread:
//! - deadband and the drive/brake caps map the stick to a throttle fraction;
//! - commands go out on change, at most every [`MIN_SEND_INTERVAL`], except a
//!   return to 0 which is sent immediately;
//! - commands are queued on the UI thread so they reach the host runtime in
//!   order (only the acknowledgement wait runs on a helper thread);
//! - after STOP, a link drop, or leaving the screen the stick must return to
//!   neutral before it can command torque again;
//! - brake input never becomes a negative `Throttle` near standstill: the
//!   firmware picks the traction limit when `fraction * omega >= 0`, so at
//!   rest a negative fraction drives the board backwards. At or below
//!   [`PARK_BRAKE_BELOW`] (or without fresh speed telemetry) brake input sends
//!   `ControlMode::Brake` (parking brake; above the firmware's entry speed it
//!   substitutes a controlled stop ramp ending in the short).
//!
//! No keep-alive is sent: the host runtime re-affirms the active setpoint.

use super::{App, SharedRuntime};
use oxifoc_core::foc::clamp_f32;
use oxifoc_core::types::{ControlMode, FailsafeState, MotorCommandOutcome, SlowTelemetry};
use oxifoc_host_lib::{HostCommand, motor_channel};
use slint::{ComponentHandle, SharedString};
use std::cell::{Cell, RefCell};
use std::rc::Rc;
use std::sync::Arc;
use std::sync::atomic::{AtomicBool, AtomicU64, Ordering};
use std::thread;
use std::time::{Duration, Instant};

/// `active-tab` index of the Ride screen in `app.slint`.
pub(super) const RIDE_TAB: i32 = 5;
/// ~20 Hz command rate limit.
const MIN_SEND_INTERVAL: Duration = Duration::from_millis(50);
/// Poll period for flushing rate-limited changes and watching the link.
const TICK: Duration = Duration::from_millis(20);
/// Stick deadband around neutral (fraction of full deflection).
const DEADBAND: f32 = 0.05;
/// Command quantum, so sub-pixel jitter is not a "change".
const QUANTUM: f32 = 0.005;
/// Forward electrical speed (rad/s) at or below which brake input engages the
/// parking brake, which holds a standing board. Above it the brake is a
/// negative throttle, proportional to the input; the firmware stops that at
/// zero instead of driving backward.
const PARK_BRAKE_BELOW: f32 = 60.0;
/// Speed telemetry older than this is treated as unknown (→ parking brake).
const VELOCITY_STALE: Duration = Duration::from_millis(500);

/// Latest slow-telemetry speed (electrical rad/s, forward positive) and when
/// it arrived. Written by the telemetry drain, read by the throttle logic;
/// both run on the UI thread.
pub(super) type VelocitySlot = Rc<Cell<Option<(f32, Instant)>>>;

/// What the Ride screen has asked the device for.
#[derive(Clone, Copy, Debug, PartialEq)]
enum RideCommand {
    Throttle(f32),
    /// `ControlMode::Brake` (parking brake).
    Park,
}

impl RideCommand {
    fn mode(self) -> ControlMode {
        match self {
            Self::Throttle(fraction) => ControlMode::Throttle { fraction },
            Self::Park => ControlMode::Brake,
        }
    }
}

/// Choose the command for a throttle fraction. Negative throttle is only
/// allowed while the board is known to move forward faster than
/// [`PARK_BRAKE_BELOW`]; positive throttle is allowed at any speed.
fn select_command(fraction: f32, velocity: Option<f32>) -> RideCommand {
    let moving_forward = velocity.is_some_and(|v| v > PARK_BRAKE_BELOW);
    if fraction < 0.0 && !moving_forward {
        RideCommand::Park
    } else {
        RideCommand::Throttle(fraction)
    }
}

/// Map the raw stick position to a throttle fraction.
fn stick_to_fraction(raw: f32, max_cap: f32, brake_cap: f32) -> f32 {
    if !raw.is_finite() {
        return 0.0;
    }
    let raw = clamp_f32(raw, -1.0, 1.0);
    let mag = raw.abs();
    if mag <= DEADBAND {
        return 0.0;
    }
    let scaled = (mag - DEADBAND) / (1.0 - DEADBAND);
    let cap = if raw > 0.0 { max_cap } else { brake_cap };
    let cap = if cap.is_finite() {
        clamp_f32(cap, 0.0, 1.0)
    } else {
        0.0
    };
    let fraction = clamp_f32(scaled * cap * raw.signum(), -1.0, 1.0);
    let q = (fraction / QUANTUM).round() * QUANTUM;
    if q == 0.0 {
        0.0
    } else {
        clamp_f32(q, -1.0, 1.0)
    }
}

struct RideState {
    /// Last command sent; `None` = no setpoint of ours is active (treated as
    /// throttle 0 for change detection, so entering the screen sends nothing).
    last_sent: Option<RideCommand>,
    last_send_at: Option<Instant>,
    /// Stick must return to neutral before driving (after STOP / link loss).
    needs_neutral: bool,
    /// A Stopped has been sent in this connection since the last refusal or
    /// latch. The controller keeps drive ownership with the session that had
    /// it (a reconnect is a new session) and latches its failsafe until a
    /// safe mode: both answer drive commands with a rejection.
    armed: bool,
}

/// How long a deliberate disconnect waits for the controller to confirm the
/// stop before the link is closed anyway.
const DISCONNECT_STOP_WAIT: Duration = Duration::from_millis(400);

/// Stop the motor before a deliberate disconnect. Closing the link while the
/// controller is in a drive mode (a neutral throttle is one) is a lost link to
/// it: its deadman brakes, latches the failsafe and raises CommTimeout, which
/// the next connection then has to clear.
pub(super) fn stop_before_disconnect(rt: &SharedRuntime) {
    let Some(cmd_tx) = rt.lock().unwrap().as_ref().map(|r| r.cmd_tx.clone()) else {
        return;
    };
    let (tx, mut rx) = motor_channel();
    if cmd_tx
        .send(HostCommand::MotorAck(ControlMode::Stopped, tx))
        .is_err()
    {
        return;
    }
    let deadline = Instant::now() + DISCONNECT_STOP_WAIT;
    while Instant::now() < deadline {
        match rx.try_recv() {
            Ok(reply) => {
                tracing::info!("Stop before disconnect: {reply:?}");
                return;
            }
            Err(_) if rx.is_terminated() => return,
            Err(_) => thread::sleep(Duration::from_millis(10)),
        }
    }
    tracing::warn!("No stop confirmation within {DISCONNECT_STOP_WAIT:?}; disconnecting");
}

/// A whole number without the "-0" a small negative value rounds to.
fn whole(value: f32) -> String {
    format!("{:.0}", value.round() + 0.0)
}

pub(super) fn apply_slow_telemetry(app: &App, velocity: &VelocitySlot, s: &SlowTelemetry) {
    let vel = s.velocity.value;
    velocity.set(vel.is_finite().then(|| (vel, Instant::now())));
    app.set_ride_speed_text(SharedString::from(whole(vel)));
    let pole_pairs = app.get_pole_pairs();
    if pole_pairs > 0 {
        let rpm = vel / pole_pairs as f32 * 60.0 / std::f32::consts::TAU;
        app.set_ride_rpm_text(SharedString::from(whole(rpm)));
    } else {
        app.set_ride_rpm_text(SharedString::from("—"));
    }
    app.set_ride_fault_count(i32::from(s.fault_count));
    app.set_ride_failsafe_text(SharedString::from(match s.failsafe {
        FailsafeState::Idle => "Idle",
        FailsafeState::Stopping => "Stopping",
        FailsafeState::Latched => "Latched",
    }));
}

/// Queue a motor command on the calling (UI) thread, then wait for the
/// acknowledgement on a helper thread and report it to the Ride status line.
fn send(
    rt: &SharedRuntime,
    weak: &slint::Weak<App>,
    generation: &Arc<AtomicU64>,
    rejected: &Arc<AtomicBool>,
    mode: ControlMode,
) -> bool {
    let cmd_tx = rt.lock().unwrap().as_ref().map(|r| r.cmd_tx.clone());
    let Some(cmd_tx) = cmd_tx else {
        if let Some(app) = weak.upgrade() {
            app.set_ride_status(SharedString::from("Not connected"));
        }
        return false;
    };
    let (tx, rx) = motor_channel();
    if cmd_tx.send(HostCommand::MotorAck(mode, tx)).is_err() {
        if let Some(app) = weak.upgrade() {
            app.set_ride_status(SharedString::from("Failed to queue motor command"));
        }
        return false;
    }
    let request = generation.fetch_add(1, Ordering::Relaxed) + 1;
    let weak = weak.clone();
    let generation = generation.clone();
    let rejected = rejected.clone();
    thread::spawn(move || {
        let result = rx.blocking_recv();
        if matches!(&result, Ok(Ok(status)) if !matches!(
            status.outcome,
            MotorCommandOutcome::Applied | MotorCommandOutcome::AlreadyApplied
        )) {
            rejected.store(true, Ordering::Relaxed);
        }
        let _ = weak.upgrade_in_event_loop(move |app| {
            if generation.load(Ordering::Relaxed) != request {
                return;
            }
            let text = match result {
                Ok(Ok(status)) => match status.outcome {
                    MotorCommandOutcome::Applied | MotorCommandOutcome::AlreadyApplied => {
                        String::new()
                    }
                    other => format!("Device: {other:?}"),
                },
                Ok(Err(e)) => format!("Command failed: {e}"),
                Err(_) => "No motor response".to_string(),
            };
            app.set_ride_status(SharedString::from(text));
        });
    });
    true
}

/// Wire the Ride screen. Keep the returned timer alive for the app lifetime.
pub(super) fn bind(
    app: &App,
    runtime: &SharedRuntime,
    connected: &Arc<AtomicBool>,
    velocity: &VelocitySlot,
) -> slint::Timer {
    let state = Rc::new(RefCell::new(RideState {
        last_sent: None,
        last_send_at: None,
        needs_neutral: false,
        armed: false,
    }));
    let generation = Arc::new(AtomicU64::new(0));
    let rejected = Arc::new(AtomicBool::new(false));

    let tick: Rc<dyn Fn()> = {
        let state = state.clone();
        let weak = app.as_weak();
        let rt = runtime.clone();
        let connected = connected.clone();
        let generation = generation.clone();
        let rejected = rejected.clone();
        let velocity = velocity.clone();
        Rc::new(move || {
            let Some(app) = weak.upgrade() else { return };
            let mut st = state.borrow_mut();
            let is_connected = connected.load(Ordering::Relaxed);
            if app.get_is_connected() != is_connected {
                app.set_is_connected(is_connected);
            }
            let on_ride = app.get_page() == "main" && app.get_active_tab() == RIDE_TAB;

            if !is_connected {
                // Link lost: the device failsafe owns the motor now. Reset
                // the throttle and require a release before driving again.
                if app.get_ride_input() != 0.0 {
                    app.set_ride_input(0.0);
                }
                app.set_ride_fraction(0.0);
                app.set_ride_parking(false);
                velocity.set(None);
                st.last_sent = None;
                st.needs_neutral = true;
                st.armed = false;
                app.set_ride_inhibited(false);
                return;
            }
            if rejected.swap(false, Ordering::Relaxed) || app.get_ride_failsafe_text() == "Latched"
            {
                st.armed = false;
            }

            let raw = if on_ride { app.get_ride_input() } else { 0.0 };
            if !on_ride && app.get_ride_input() != 0.0 {
                app.set_ride_input(0.0);
            }
            let mut fraction =
                stick_to_fraction(raw, app.get_ride_max_cap(), app.get_ride_brake_cap());

            if st.needs_neutral {
                if fraction == 0.0 {
                    st.needs_neutral = false;
                } else {
                    fraction = 0.0;
                }
            }
            let speed = velocity
                .get()
                .filter(|(_, at)| at.elapsed() < VELOCITY_STALE)
                .map(|(v, _)| v);
            let command = select_command(fraction, speed);
            app.set_ride_inhibited(st.needs_neutral);
            app.set_ride_fraction(fraction);
            app.set_ride_parking(command == RideCommand::Park);

            if command == st.last_sent.unwrap_or(RideCommand::Throttle(0.0)) {
                return;
            }
            // Neutral and the parking brake are never delayed; other changes
            // are rate limited.
            let due = st
                .last_send_at
                .is_none_or(|t| t.elapsed() >= MIN_SEND_INTERVAL);
            if !due && matches!(command, RideCommand::Throttle(f) if f != 0.0) {
                return;
            }
            // Re-arm before driving: Stopped releases a stale session's
            // ownership and clears a latched failsafe.
            if !st.armed && matches!(command, RideCommand::Throttle(f) if f != 0.0) {
                if !send(&rt, &weak, &generation, &rejected, ControlMode::Stopped) {
                    return;
                }
                st.armed = true;
            }
            if send(&rt, &weak, &generation, &rejected, command.mode()) {
                st.last_sent = Some(command);
                st.last_send_at = Some(Instant::now());
            }
        })
    };

    {
        let tick = tick.clone();
        app.on_ride_input_changed(move || tick());
    }

    {
        let state = state.clone();
        let weak = app.as_weak();
        let rt = runtime.clone();
        let generation = generation.clone();
        let rejected = rejected.clone();
        app.on_ride_stop(move || {
            tracing::info!("Ride STOP");
            {
                let mut st = state.borrow_mut();
                st.last_sent = None;
                st.needs_neutral = true;
                st.last_send_at = Some(Instant::now());
            }
            if let Some(app) = weak.upgrade() {
                app.set_ride_fraction(0.0);
                app.set_ride_parking(false);
                app.set_ride_inhibited(app.get_ride_input() != 0.0);
            }
            if send(&rt, &weak, &generation, &rejected, ControlMode::Stopped) {
                state.borrow_mut().armed = true;
            }
        });
    }

    let timer = slint::Timer::default();
    timer.start(slint::TimerMode::Repeated, TICK, move || tick());
    timer
}

#[cfg(test)]
mod tests {
    use super::{PARK_BRAKE_BELOW, RideCommand, select_command, stick_to_fraction, whole};

    #[test]
    fn a_standing_wheel_reads_zero_not_minus_zero() {
        assert_eq!(whole(-0.0), "0");
        assert_eq!(whole(-0.3), "0");
        assert_eq!(whole(-7.6), "-8");
        assert_eq!(whole(5432.4), "5432");
    }

    #[test]
    fn brake_near_standstill_parks_instead_of_reversing() {
        // Stopped, slow, rolling backwards, or speed unknown: never negative throttle.
        for v in [
            None,
            Some(0.0),
            Some(59.0),
            Some(PARK_BRAKE_BELOW),
            Some(-200.0),
            Some(f32::NAN),
        ] {
            assert_eq!(select_command(-0.2, v), RideCommand::Park, "{v:?}");
        }
        // Moving forward: regenerative brake through negative throttle.
        assert_eq!(
            select_command(-0.2, Some(PARK_BRAKE_BELOW + 1.0)),
            RideCommand::Throttle(-0.2)
        );
        // Drive and neutral are throttle at any speed.
        assert_eq!(select_command(0.2, None), RideCommand::Throttle(0.2));
        assert_eq!(select_command(0.0, Some(0.0)), RideCommand::Throttle(0.0));
    }

    #[test]
    fn neutral_and_deadband_map_to_zero() {
        assert_eq!(stick_to_fraction(0.0, 0.3, 0.5), 0.0);
        assert_eq!(stick_to_fraction(0.04, 0.3, 0.5), 0.0);
        assert_eq!(stick_to_fraction(-0.04, 0.3, 0.5), 0.0);
        assert_eq!(stick_to_fraction(f32::NAN, 0.3, 0.5), 0.0);
    }

    #[test]
    fn caps_scale_each_direction() {
        assert!((stick_to_fraction(1.0, 0.3, 0.5) - 0.3).abs() < 1e-6);
        assert!((stick_to_fraction(-1.0, 0.3, 0.5) + 0.5).abs() < 1e-6);
        assert!((stick_to_fraction(5.0, 1.0, 1.0) - 1.0).abs() < 1e-6);
        assert!(stick_to_fraction(0.5, 0.3, 0.5) > 0.0);
        assert!(stick_to_fraction(0.5, 0.3, 0.5) < 0.3);
    }
}
