//! Closed-loop trace of the firmware control stack against VirtualMotor,
//! written as CSV or Parquet (.parquet) for plotting (`scripts/simplot.py`). The rig (f405 boot
//! configuration, hall edge timing, matched actuation delay) lives in
//! `common/mod.rs`.
//!
//! ```sh
//! cargo run --release -p oxifoc-core --example sim_trace \
//!     --features virtual-motor,std,storage -- \
//!     source=observer mode=rpm set=2000 load=0.3 secs=4 out=trace.csv
//! uv run scripts/simplot.py trace.csv --out trace.png --fft w_true
//! ```
//!
//! Arguments (`key=value`, all optional):
//! - `motor=flipsky|zd2808` — plant + config preset (default flipsky)
//! - `config=` — JSON from `config dump` to replay motor, Hall, current and
//!   velocity settings, `angle=` — initial electrical angle (degrees)
//! - `source=hall|observer|cold` — `observer` spins up on hall and switches
//!   at `switch=` s; `cold` runs the sensorless cold start from rest
//! - `mode=iq|rpm|pos|lock|anchor`, `set=` — torque current (A),
//!   mechanical rpm target, position target (electrical turns from the
//!   start), the current (A) of a magnetic lock at the angle read at the
//!   start (OpenLoop, the stepper-style hold prototype), or the base
//!   current (A) of an anchored park brake (MESC SLAMBRAKE-style
//!   prototype: the windings short within `db=` rad of the start
//!   position, `set + akp·|err|` A pushing back beyond it, minus
//!   `akd·ω̂` A of damping on the driver's velocity estimate)
//! - `pkp=` position-loop gain (1/s); `vkp=`, `vki=`, `ff=` velocity-loop
//!   gains and acceleration feedforward (default: the loop's defaults)
//! - `load=` Coulomb load (N·m, opposes motion), `visc=` extra viscous
//!   load (N·m·s/rad, mechanical), `slope=` constant torque (N·m,
//!   positive pulls toward negative speed), `j=` rotor inertia (kg·m²,
//!   mechanical; a rider on a 5065 board reflects ~0.024)
//! - `coulomb=` dry friction torque (N·m), `cogging=` amplitude (N·m)
//!   of electrical harmonic `cogging_order=` (default 2), `cogging_phase=` angle (degrees)
//!   at which it accelerates the rotor in the positive direction
//! - `delay=` actuation delay in PWM periods (plant and driver, default 0.5)
//! - `substeps=` plant sub-steps per period (default 8)
//! - `tracker=` phase-tracker ωn (rad/s, 0 = off; default 100 like f405)
//! - `accel=` velocity-loop acceleration limit (el rad/s², default: the
//!   loop's default)
//! - `step=T:V[,T:V…]` setpoint changes, `loadstep=T:NM[,…]` load changes,
//!   `slopestep=T:NM[,…]` slope changes, `coast=T[,…]` switch to Coast
//!   (the next `step=` re-engages)
//! - `mass=` kg per motor, `radius=` wheel radius in m, `gear=` motor
//!   turns per wheel turn (default 1), `grade=` uphill percent, `crr=`
//!   rolling coefficient, `cda=` drag area per motor in m². Road loads
//!   add to `j`, `coulomb` and signed `slope` (including `slopestep`).
//! - `scenario=path` — one key=value per line, # comments, explicit CLI
//!   values override the file. Paths are relative to the working directory.
//! - `summary_from=` — report 200-ms travel speed P05/P95 and peak true
//!   |Iq| after this many seconds, independently of CSV decimation.
//! - `secs=` duration, `decim=` write every Nth step, `out=` CSV path

#[allow(dead_code)] // shared across the sim examples; each uses a subset
mod common;
#[path = "common/trace.rs"]
mod trace;
use trace::Trace;
#[path = "common/metrics.rs"]
mod metrics;
use metrics::Metrics;
#[path = "common/road.rs"]
mod road;
use road::Road;

use oxifoc_core::virtual_motor::mechanics::{Cogging, ShaftLoad};
use std::collections::BTreeMap;
use std::env;
use std::error::Error;
use std::f32::consts::{FRAC_PI_2, TAU};
use std::fs::{File, read_to_string};

use oxifoc_core::foc::phase::{PhaseProvider, PhaseSource};
use oxifoc_core::foc::position::PositionLoopConfig;
use oxifoc_core::foc::velocity::VelocityLoopConfig;
use oxifoc_core::foc::{angle_difference, wrap_angle};
use oxifoc_core::motor::ControlMode;
use oxifoc_core::storage::{CurrentLimitsConfig, HallCalibrationConfig, MotorParamsConfig};

use common::{FOC_HZ, Rig, RigConfig};
use oxifoc_core::units::{amps, erad, erad_per_s, erad_per_s2, per_second};

#[derive(Default, serde::Deserialize)]
#[serde(rename_all = "kebab-case")]
struct SimConfig {
    motor_params: Option<MotorParamsConfig>,
    hall_calibration: Option<HallCalibrationConfig>,
    current_limits: Option<CurrentLimitsConfig>,
    velocity: Option<VelocityLoopConfig>,
}

/// Parse before creating the output file. A typo must not turn a disturbance
/// off or silently drop an event from an otherwise plausible trace.
struct Args(BTreeMap<String, String>);

impl Args {
    fn parse(items: impl IntoIterator<Item = String>) -> Result<Self, String> {
        let mut values = BTreeMap::new();
        for item in items {
            let (key, value) = item
                .split_once('=')
                .ok_or_else(|| format!("expected key=value, got {item}"))?;
            if value.is_empty() || values.insert(key.to_owned(), value.to_owned()).is_some() {
                return Err(format!("empty or repeated argument {key}"));
            }
        }
        Ok(Self(values))
    }

    fn take<T: std::str::FromStr>(&mut self, key: &str, default: T) -> Result<T, String> {
        match self.0.remove(key) {
            None => Ok(default),
            Some(v) => v.parse().map_err(|_| format!("invalid {key}={v}")),
        }
    }

    fn number(&mut self, key: &str, default: f32) -> Result<f32, String> {
        let value = self.take(key, default)?;
        if !value.is_finite() {
            return Err(format!("non-finite {key}"));
        }
        Ok(value)
    }

    fn nonnegative(&mut self, key: &str, default: f32) -> Result<f32, String> {
        let value = self.number(key, default)?;
        if value < 0.0 {
            return Err(format!("{key} must be nonnegative"));
        }
        Ok(value)
    }

    fn choice(&mut self, key: &str, choices: &[&str]) -> Result<String, String> {
        let value = self.take(key, choices[0].to_owned())?;
        if !choices.contains(&value.as_str()) {
            return Err(format!("{key}={value}: expected one of {choices:?}"));
        }
        Ok(value)
    }

    fn events(&mut self, key: &str, steps: u64) -> Result<Vec<(u64, f32)>, String> {
        let Some(text) = self.0.remove(key) else {
            return Ok(Vec::new());
        };
        let mut events = Vec::new();
        for item in text.split(',') {
            let invalid = || format!("invalid {key} event {item}");
            let (time, value) = if key == "coast" {
                (item, "0")
            } else {
                item.split_once(':').ok_or_else(invalid)?
            };
            let t = time.parse::<f32>().map_err(|_| invalid())?;
            let v = value.parse::<f32>().map_err(|_| invalid())?;
            let tick = (t * FOC_HZ as f32) as u64;
            if !t.is_finite()
                || !v.is_finite()
                || !(1..=steps).contains(&tick)
                || (key == "loadstep" && v < 0.0)
                || events.iter().any(|&(s, _)| s == tick)
            {
                return Err(invalid());
            }
            events.push((tick, v));
        }
        Ok(events)
    }

    fn finish(self) -> Result<(), String> {
        if let Some(key) = self.0.keys().next() {
            return Err(format!("unknown argument {key}"));
        }
        Ok(())
    }
}

/// `pos0`: the driver's position at the start (the `pos` targets' origin).
fn mode_for(rig: &Rig, mode: &str, set: f32, pos0: f32) -> ControlMode {
    match mode {
        "rpm" => ControlMode::VelocityControl {
            target_vel: erad_per_s(rig.rpm_to_el(set)),
        },
        "pos" => ControlMode::PositionControl {
            target_pos: erad(pos0 + set * TAU),
        },
        // The OpenLoop current rides the q axis of its frame: a frame a
        // quarter turn back puts the vector — and the rotor's rest — on
        // the angle read now.
        "lock" => ControlMode::OpenLoop {
            angle: erad(wrap_angle(
                (rig.driver.phase().get().angle - erad(FRAC_PI_2)).value,
            )),
            current: amps(set),
            velocity: erad_per_s(0.0),
            pi_gains: None,
        },
        "anchor" => ControlMode::Brake,
        _ => ControlMode::CurrentControl {
            iq_target: amps(set),
            id_target: amps(0.0),
        },
    }
}

fn main() -> Result<(), Box<dyn Error>> {
    let mut args = Args::parse(env::args().skip(1))?;
    if let Some(path) = args.0.remove("scenario") {
        let text = read_to_string(path)?;
        let mut file = Args::parse(
            text.lines()
                .map(|line| line.split('#').next().unwrap().trim())
                .filter(|s| !s.is_empty())
                .map(str::to_owned),
        )?;
        file.0.extend(args.0);
        args = file;
    }
    let settings = serde_json::to_string(&args.0)?;
    let source = args.choice("source", &["hall", "observer", "cold"])?;
    let mode = args.choice("mode", &["iq", "rpm", "pos", "lock", "anchor"])?;
    let motor = args.choice("motor", &["flipsky", "zd2808"])?;
    let secs = args.number("secs", 3.0)?;
    let steps = (secs * FOC_HZ as f32) as u64;
    let decim = args.take("decim", 4_u64)?;
    let switch_s = args.number("switch", 1.0)?;
    let delay = args.number("delay", 0.5)?;
    let substeps = args.take("substeps", 8_u32)?;
    if steps == 0
        || steps == u64::MAX
        || decim == 0
        || substeps == 0
        || !(0.0..=3.0).contains(&delay)
        || switch_s <= 0.0
    {
        return Err("require positive duration, switch, decim and substeps, delay in 0..=3".into());
    }
    let set = args.number("set", 5.0)?;
    let out_path = args.take("out", "trace.csv".to_owned())?;
    let config: SimConfig = match args.0.remove("config") {
        Some(path) => serde_json::from_reader(File::open(path)?)?,
        None => SimConfig::default(),
    };
    if config.motor_params.as_ref().is_some_and(|m| !m.is_valid()) {
        return Err("invalid motor configuration".into());
    }
    let road = Road::parse(&mut args)?.unwrap_or_default();
    let mut inertia = args.nonnegative("j", 0.0)?;
    if road.inertia > 0.0 {
        if inertia == 0.0 {
            inertia = common::preset(&motor).0.j;
        }
        inertia += road.inertia;
        if !inertia.is_finite() {
            return Err("inertia overflow".into());
        }
    }
    let load = ShaftLoad {
        quadratic: road.aero,
        drag: args.nonnegative("load", 0.0)?,
        coulomb: args.nonnegative("coulomb", 0.0)? + road.rolling,
        cogging: Some(Cogging {
            amplitude: args.number("cogging", 0.0)?,
            order: args.take("cogging_order", 2)?,
            phase: erad(args.number("cogging_phase", 137.0)?.to_radians()),
        }),
    };
    let mut rig = Rig::new(&RigConfig {
        motor,
        visc: args.nonnegative("visc", 0.0)?,
        substeps,
        delay,
        tracker: args.nonnegative("tracker", 100.0)?,
        j: inertia,
        start_angle: args.number("angle", 0.0_f32)?.to_radians(),
        motor_params: config.motor_params,
        hall_calibration: config.hall_calibration,
        current_limits: config.current_limits,
    });
    rig.motor.set_load(load)?;
    rig.torque_disturbance = road.gravity + args.number("slope", 0.0)?;
    if source == "cold" {
        rig.set_source(PhaseSource::Observer);
    }
    let vel_default = config
        .velocity
        .filter(VelocityLoopConfig::is_sane)
        .unwrap_or_default();
    rig.driver.set_velocity_config(VelocityLoopConfig {
        kp: args.nonnegative("vkp", vel_default.kp)?,
        ki: args.nonnegative("vki", vel_default.ki)?,
        // `--accel 0` turns the reference ramp off.
        accel_limit: Some(args.nonnegative(
            "accel",
            vel_default.accel_limit.map_or(0.0, |limit| limit.value),
        )?)
        .filter(|&accel| accel > 0.0)
        .map(erad_per_s2),
        accel_ff: args.nonnegative("ff", vel_default.accel_ff)?,
    });
    let pos_default = PositionLoopConfig::default();
    rig.driver.set_position_config(PositionLoopConfig {
        kp: per_second(args.nonnegative("pkp", pos_default.kp.value)?),
        ..pos_default
    });
    // One standing step: latches the driver's position frame (and the
    // angle a lock captures), and the rotor's true position in that frame.
    let first = rig.step()?;
    let pos0 = rig.driver.position().as_angle().value;
    let mut pos_true = pos0 + angle_difference(first.sample.angle.value, pos0);
    let mut prev_angle = first.sample.angle.value;
    let initial = mode_for(&rig, &mode, set, pos0);
    rig.driver.set_mode(initial);

    let setpoints = args.events("step", steps)?;
    let loads = args.events("loadstep", steps)?;
    let slopes = args.events("slopestep", steps)?;
    let coasts = args.events("coast", steps)?;
    let switch_step = (switch_s * FOC_HZ as f32) as u64;
    let anchor_db: f32 = args.nonnegative("db", 1.2)?;
    let anchor_kp: f32 = args.nonnegative("akp", 5.0)?;
    let anchor_kd: f32 = args.nonnegative("akd", 0.0)?;

    let mut summary = if args.0.contains_key("summary_from") {
        let start = (args.nonnegative("summary_from", 0.0)? * FOC_HZ as f32) as u64;
        if steps.saturating_sub(start) < u64::from(FOC_HZ) / 5 {
            return Err("summary_from must leave at least 200 ms of samples".into());
        }
        Some((start, Metrics::default()))
    } else {
        None
    };
    args.finish()?;
    let mut w = Trace::create(&out_path, settings)?;
    for step in 1..=steps {
        if source == "observer" && step == switch_step {
            rig.set_source(PhaseSource::Observer);
        }
        if let Some(&(_, v)) = setpoints.iter().find(|(s, _)| *s == step) {
            let m = mode_for(&rig, &mode, v, pos0);
            rig.driver.set_mode(m);
        }
        if let Some(&(_, v)) = loads.iter().find(|(s, _)| *s == step) {
            rig.motor.set_drag(v)?;
        }
        if let Some(&(_, v)) = slopes.iter().find(|(s, _)| *s == step) {
            rig.torque_disturbance = road.gravity + v;
        }
        if coasts.iter().any(|(s, _)| *s == step) {
            rig.driver.set_mode(ControlMode::Coast);
        }
        if mode == "anchor" {
            let err = rig.driver.position().as_angle().value - pos0;
            let want = if err.abs() < anchor_db {
                ControlMode::Brake
            } else {
                ControlMode::CurrentControl {
                    iq_target: amps(
                        -err.signum() * (set + anchor_kp * (err.abs() - anchor_db))
                            - anchor_kd * rig.driver.phase().get().velocity.value,
                    ),
                    id_target: amps(0.0),
                }
            };
            // Re-entering Brake every cycle would restart it as the plain
            // short; a current retarget is side-effect free.
            if !(matches!(want, ControlMode::Brake)
                && matches!(rig.driver.mode(), ControlMode::Brake))
            {
                rig.driver.set_mode(want);
            }
        }
        let rec = rig.step()?;
        let delta = angle_difference(rec.sample.angle.value, prev_angle);
        if let Some((start, metrics)) = &mut summary
            && step > *start
        {
            metrics.push(delta, rec.true_dq().1);
        }
        pos_true += delta;
        prev_angle = rec.sample.angle.value;
        if step % decim == 0 {
            let t = step as f64 / f64::from(FOC_HZ);
            let (id_true, iq_true) = rec.true_dq();
            let obs = rig.driver.phase().observer();
            let obs_raw_err = obs.phase_raw().map_or(f32::NAN, |p| {
                angle_difference(p.value, rec.sample.angle.value)
            });
            let iq_target = match rig.driver.mode() {
                ControlMode::CurrentControl { iq_target, .. } => iq_target.value,
                _ => f32::NAN,
            };
            let pos_target = match rig.driver.mode() {
                ControlMode::PositionControl { target_pos } => target_pos.value,
                ControlMode::OpenLoop {
                    angle: angle_rad, ..
                } => {
                    // The lock's rest angle, unwrapped next to the rotor.
                    let rest = wrap_angle(angle_rad.value + FRAC_PI_2);
                    pos_true + angle_difference(rest, rec.sample.angle.value)
                }
                _ => f32::NAN,
            };
            let pos_est = rig.driver.position().as_angle().value;
            w.push([
                t,
                f64::from(wrap_angle(rec.sample.angle.value)),
                f64::from(rec.frame_err()),
                f64::from(obs_raw_err),
                f64::from(rec.sample.omega_e.value),
                f64::from(rec.telem.velocity.value),
                f64::from(obs.velocity().map_or(f32::NAN, |w| w.value)),
                f64::from(rec.telem.id.value),
                f64::from(rec.telem.iq.value),
                f64::from(id_true),
                f64::from(iq_true),
                f64::from(rec.telem.vd.value),
                f64::from(rec.telem.vq.value),
                f64::from(rec.sample.torque),
                f64::from(u8::from(rig.driver.phase().is_starting())),
                f64::from(u8::from(rig.driver.phase().angle_trustworthy())),
                f64::from(iq_target),
                f64::from(pos_true),
                f64::from(pos_est),
                f64::from(pos_target),
                f64::from(rec.sample.hall_state),
            ])?;
        }
    }
    w.finish()?;
    if let Some((_, metrics)) = summary {
        eprintln!("{}", metrics.summary()?);
    }
    eprintln!("wrote {out_path}");
    Ok(())
}

#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn invalid_input_never_falls_back_to_an_ideal_motor() {
        for value in ["oops", "NaN", "inf"] {
            let mut args = Args::parse([format!("cogging={value}")]).unwrap();
            assert!(args.number("cogging", 0.0).is_err());
        }
        assert!(Args::parse(["coging=1".into()]).unwrap().finish().is_err());
        assert!(Args::parse(["load=1".into(), "load=2".into()]).is_err());
        for value in ["1:2,bad", "0:1", "1:2,1:3", "1:-1", "2:0", "1:NaN"] {
            let mut args = Args::parse([format!("loadstep={value}")]).unwrap();
            assert!(args.events("loadstep", u64::from(FOC_HZ)).is_err());
        }
    }
}
