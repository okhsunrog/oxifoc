//! Shaft torques in N·m, evaluated at each integration substep.

use super::VirtualMotor;
use crate::units::{AngleRepr, ElectricalAngle, Time, erad_per_s};

/// Positive drive peaks at `phase`. Order counts periods per electrical
/// revolution, not per turn of the shaft.
#[derive(Clone, Copy, Debug)]
pub struct Cogging {
    pub amplitude: f32,
    pub order: u16,
    pub phase: ElectricalAngle,
}

/// Extra loads on the shaft. The signed load passed to step() remains
/// independent (e.g. gravity pulling downhill even at rest).
#[derive(Clone, Copy, Debug, Default)]
pub struct ShaftLoad {
    /// Smooth opposing torque reaching its asymptote above a few rad/s.
    pub drag: f32,
    /// Symmetric dry friction, including breakaway at standstill.
    pub coulomb: f32,
    /// Quadratic drag coefficient in N·m/(mechanical rad/s)².
    pub quadratic: f32,
    pub cogging: Option<Cogging>,
}

impl ShaftLoad {
    pub fn validate(&self) -> Result<(), &'static str> {
        if !self.drag.is_finite() || self.drag < 0.0 {
            return Err("load must be finite and nonnegative");
        }
        if !self.coulomb.is_finite() || self.coulomb < 0.0 {
            return Err("coulomb must be finite and nonnegative");
        }
        if !self.quadratic.is_finite() || self.quadratic < 0.0 {
            return Err("quadratic drag must be finite and nonnegative");
        }
        if let Some(c) = self.cogging
            && (!c.amplitude.is_finite() || c.order == 0 || !c.phase.radians().is_finite())
        {
            return Err("cogging requires a positive order and finite amplitude and phase");
        }
        Ok(())
    }
}

impl VirtualMotor {
    /// Update only the smooth load magnitude during a load step.
    pub fn set_drag(&mut self, drag: f32) -> Result<(), &'static str> {
        if !drag.is_finite() || drag < 0.0 {
            return Err("load must be finite and nonnegative");
        }
        self.load.drag = drag;
        Ok(())
    }

    pub fn set_load(&mut self, load: ShaftLoad) -> Result<(), &'static str> {
        load.validate()?;
        self.load = load;
        self.load.cogging = load.cogging.filter(|c| c.amplitude != 0.0);
        Ok(())
    }

    pub(super) fn accelerate(&mut self, torque: f32, external: f32, dt: Time) {
        let p = self.params;
        let pp = f32::from(p.pole_pairs);
        let viscous = (p.friction_b / pp) * self.omega_e.value;
        let mut net = torque - external - viscous;
        if self.load.drag != 0.0 {
            net -= self.load.drag * libm::tanhf(self.omega_e.value / pp / 2.0);
        }
        if self.load.quadratic != 0.0 {
            let speed = self.omega_e.value / pp;
            net -= self.load.quadratic * speed * speed.abs();
        }
        if let Some(c) = self.load.cogging {
            net += c.amplitude * libm::cosf(f32::from(c.order) * (self.phi - c.phase).radians());
        }
        let gain = dt.value * pp / p.j;
        let free = self.omega_e.value + gain * net;
        // A friction impulse cannot reverse the rotor by itself. Project
        // the unconstrained velocity to zero inside the stiction band.
        let loss = gain * self.load.coulomb;
        self.omega_e = erad_per_s(if self.load.coulomb == 0.0 {
            free
        } else if free.abs() <= loss {
            0.0
        } else {
            free - loss.copysign(free)
        });
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::units::{erad, seconds, volts};
    use crate::virtual_motor::MotorParams;
    use core::f32::consts::FRAC_PI_2;

    #[test]
    fn dry_friction_holds_releases_and_stops_in_both_directions() {
        for sign in [-1.0, 1.0] {
            for substeps in [1, 8] {
                let mut m = VirtualMotor::new(MotorParams {
                    friction_b: 0.0,
                    substeps,
                    ..Default::default()
                });
                m.set_load(ShaftLoad {
                    coulomb: 0.01,
                    ..Default::default()
                })
                .unwrap();
                let dt = seconds(0.001);
                assert_eq!(m.step_coast(sign * 0.009, dt).omega_e.value, 0.0);
                let speed = m.step_coast(-sign * 0.015, dt).omega_e.value;
                assert!((speed - sign * 0.35).abs() < 1e-5);
                assert_eq!(m.step_coast(0.0, dt).omega_e.value, 0.0);
            }
        }
    }

    #[test]
    fn cogging_uses_electrical_angle_in_all_bridge_states() {
        for (angle, sign) in [(0.0, 1.0), (FRAC_PI_2, -1.0)] {
            for state in 0..3 {
                let mut m = VirtualMotor::new(MotorParams::default());
                m.set_angle(erad(angle));
                m.set_load(ShaftLoad {
                    cogging: Some(Cogging {
                        amplitude: 0.01,
                        order: 2,
                        phase: erad(0.0),
                    }),
                    ..Default::default()
                })
                .unwrap();
                let dt = seconds(0.00005);
                let out = match state {
                    0 => m.step_coast(0.0, dt),
                    1 => m.step_shorted(0.0, dt),
                    _ => m.step(volts(0.0), volts(0.0), 0.0, dt),
                };
                assert!((out.omega_e.value - sign * 0.035).abs() < 1e-6);
            }
        }
    }
}
