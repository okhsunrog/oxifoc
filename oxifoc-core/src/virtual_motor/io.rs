//! Simulation adapters shared by control examples and the network device.

use super::{VirtualMotor, VirtualMotorOutput};
use crate::foc::pwm::{PhasePwm, PhaseState};
use crate::units::{ElectricPotential, Time};

#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub enum BridgeState {
    #[default]
    Coast,
    Shorted,
    Driven,
}

/// An all-low bridge shorts the windings without switching. A zero
/// voltage command on a switching bridge can still have dead-time error.
#[derive(Default)]
pub struct VirtualPwm {
    pub duties: [u16; 3],
    state: BridgeState,
}

impl VirtualPwm {
    pub fn state(&self) -> BridgeState {
        self.state
    }

    pub fn advance(
        &self,
        motor: &mut VirtualMotor,
        alpha: ElectricPotential,
        beta: ElectricPotential,
        load: f32,
        dt: Time,
    ) -> VirtualMotorOutput {
        match self.state {
            BridgeState::Coast => motor.step_coast(load, dt),
            BridgeState::Shorted => motor.step_shorted(load, dt),
            BridgeState::Driven => motor.step(alpha, beta, load, dt),
        }
    }
}

impl PhasePwm for VirtualPwm {
    fn max_duty(&self) -> u16 {
        1000
    }
    fn set_duties(&mut self, duties: [u16; 3]) {
        self.duties = duties;
        if self.state != BridgeState::Coast {
            self.state = BridgeState::Driven;
        }
    }
    fn disable(&mut self) {
        self.state = BridgeState::Coast;
    }
    fn enable(&mut self) {
        self.state = BridgeState::Driven;
    }
    fn set_phase_states(&mut self, states: [PhaseState; 3]) {
        self.state = match states {
            [PhaseState::Float, PhaseState::Float, PhaseState::Float] => BridgeState::Coast,
            [PhaseState::Low, PhaseState::Low, PhaseState::Low] => BridgeState::Shorted,
            _ => BridgeState::Driven,
        };
        self.duties = states.map(|s| match s {
            PhaseState::Pwm(d) => d,
            PhaseState::Low | PhaseState::Float => 0,
        });
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::units::{erad_per_s, seconds, volts};
    use crate::virtual_motor::MotorParams;

    #[test]
    fn shorted_windings_ignore_switching_and_release_to_pwm_or_coast() {
        let mut pwm = VirtualPwm::default();
        pwm.set_duties([500; 3]);
        assert_eq!(pwm.state(), BridgeState::Coast);
        pwm.enable();
        pwm.set_phase_states([PhaseState::Low; 3]);
        assert_eq!(pwm.state(), BridgeState::Shorted);
        let mut motor = VirtualMotor::new(MotorParams {
            dead_time_voltage: volts(1.0),
            ..Default::default()
        });
        let dt = seconds(0.00005);
        motor.set_velocity(erad_per_s(100.0));
        let short = pwm.advance(&mut motor, volts(2.0), volts(0.0), 0.0, dt);
        assert!(short.torque < 0.0);
        let mut reference = VirtualMotor::new(MotorParams::default());
        reference.set_velocity(erad_per_s(100.0));
        assert_eq!(short.ia, reference.step_shorted(0.0, dt).ia);
        pwm.set_duties([0; 3]);
        assert_eq!(pwm.state(), BridgeState::Driven);
        pwm.set_phase_states([PhaseState::Float; 3]);
        assert_eq!(
            pwm.advance(&mut motor, volts(2.0), volts(0.0), 0.0, dt)
                .torque,
            0.0
        );
    }
}
