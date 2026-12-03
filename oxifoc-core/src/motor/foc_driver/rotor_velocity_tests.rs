use super::*;
use crate::foc::phase::{PhaseInput, PhaseOutput, RotorVelocityEstimate};
use crate::foc::velocity::VelocityLoopConfig;
use crate::motor::derating::{DeratingConfig, ModulationDerating, SpeedDerating};
use crate::motor::drive::DriveConfig;
use crate::types::VoltageFeedforwardMode;
use crate::units::{amps, erad, erad_per_s, henries, ohms, seconds, volts, webers};

struct SplitPhase {
    frame_velocity: f32,
    rotor_velocity: Option<f32>,
}

impl PhaseProvider for SplitPhase {
    fn get(&self) -> PhaseOutput {
        PhaseOutput {
            angle: erad(0.0),
            velocity: erad_per_s(self.frame_velocity),
        }
    }

    fn rotor_velocity(&self) -> Option<RotorVelocityEstimate> {
        self.rotor_velocity
            .map(erad_per_s)
            .and_then(RotorVelocityEstimate::new)
    }

    fn update(&mut self, _: &PhaseInput, _: u64) {}
}

fn split_driver(
    frame_velocity: f32,
    rotor_velocity: Option<f32>,
) -> FocDriver<MockPwm, MockCurrentSensor, SplitPhase> {
    let mut driver = FocDriver::new(
        FocController::<SvpwmModulator, LibmSinCos>::new(volts(24.0)),
        MockPwm { duties: [0; 3] },
        MockCurrentSensor {
            currents: (0.0, 0.0, 0.0),
        },
        SplitPhase {
            frame_velocity,
            rotor_velocity,
        },
        seconds(1.0 / 20_000.0),
    );
    driver.set_current_limits(CurrentLimits::from_max_current(amps(3.0)));
    driver
}

#[test]
fn inverted_directional_limits_follow_rider_and_preserve_braking() {
    let mut driver = split_driver(-90.0, Some(-90.0));
    driver
        .set_drive_config(DriveConfig {
            invert_direction: true,
        })
        .unwrap();
    driver.set_derating(DeratingConfig {
        speed: SpeedDerating {
            max_forward: Some(erad_per_s(100.0)),
            max_reverse: Some(erad_per_s(50.0)),
            ..Default::default()
        },
        ..Default::default()
    });
    assert_eq!(driver.speed_ceiling(erad_per_s(-90.0)), erad_per_s(100.0));
    assert_eq!(driver.speed_ceiling(erad_per_s(90.0)), erad_per_s(50.0));
    assert_eq!(
        driver
            .grant_torque(amps(0.0), amps(-3.0), erad_per_s(-90.0))
            .1,
        amps(-1.5)
    );
    assert_eq!(
        driver
            .grant_torque(amps(0.0), amps(3.0), erad_per_s(90.0))
            .1,
        amps(0.0)
    );
    assert_eq!(
        driver
            .grant_torque(amps(0.0), amps(1.0), erad_per_s(-90.0))
            .1,
        amps(1.0)
    );

    let mode = ControlMode::Throttle { fraction: 0.5 };
    #[cfg(feature = "runtime")]
    let mode = driver.orient_drive_command(mode);
    #[cfg(feature = "runtime")]
    {
        driver.set_mode(mode);
        driver.step(50).unwrap();
        assert_eq!(driver.last_granted_iq, amps(-0.75));
        assert!(driver.set_drive_config(DriveConfig::DEFAULT).is_err());
    }
    #[cfg(not(feature = "runtime"))]
    let _ = mode;
}

#[test]
fn duty_taper_scales_throttle_and_clamps_only_larger_amp_requests() {
    let mut driver = split_driver(100.0, Some(100.0));
    driver.set_derating(DeratingConfig {
        modulation: ModulationDerating {
            duty_start_frac: ModulationDerating::E_SKATE_DUTY_START,
        },
        ..Default::default()
    });
    let voltage_limit = driver.controller.voltage_limit();
    driver.update_duty_utilization(volts(0.0), 0.925 * voltage_limit, seconds(0.002));
    assert_near!(driver.throttle_current(0.5), amps(0.75), amps(1e-5));
    assert!(
        (driver
            .grant_torque(amps(0.0), amps(3.0), erad_per_s(100.0))
            .1
            - amps(1.5))
        .abs()
            < amps(1e-5)
    );
    assert_eq!(
        driver
            .grant_torque(amps(0.0), amps(1.0), erad_per_s(100.0))
            .1,
        amps(1.0)
    );
    assert_eq!(
        driver
            .grant_torque(amps(0.0), amps(-3.0), erad_per_s(100.0))
            .1,
        amps(-3.0)
    );
    driver.set_mode(ControlMode::Stopped);
    assert_eq!(driver.throttle_current(0.5), amps(1.5));
}

#[test]
fn velocity_feedback_ignores_frame_corrections_and_reenters_bumplessly() {
    let mut driver = split_driver(1000.0, Some(20.0));
    driver.set_mode(ControlMode::VelocityControl {
        target_vel: erad_per_s(20.0),
    });
    driver.step(50).unwrap();
    assert_eq!(driver.velocity_loop.last_iq().value, 0.0);
    driver.phase.frame_velocity = -1000.0;
    driver.step(100).unwrap();
    assert_eq!(driver.velocity_loop.last_iq().value, 0.0);

    driver.phase.rotor_velocity = None;
    driver.step(150).unwrap();
    assert_eq!(driver.velocity_loop.last_iq().value, 0.0);
    driver.phase.rotor_velocity = Some(20.0);
    driver.step(200).unwrap();
    assert_eq!(
        driver.velocity_loop.last_iq().value,
        0.0,
        "reentry seeds actual speed, not zero or frame speed"
    );

    // The current-loop frame path and existing telemetry remain unchanged.
    driver.controller.set_decoupling(Some(Decoupling {
        ld: henries(20e-6),
        lq: henries(20e-6),
        resistance: ohms(0.03),
        flux_linkage: webers(0.003),
    }));
    driver
        .controller
        .set_voltage_feedforward_mode(VoltageFeedforwardMode::BackEmf);
    let out = driver.step(250).unwrap();
    assert!(
        (out.vq.value + 3.0).abs() < 1e-6,
        "FF still uses frame omega"
    );
    assert_eq!(out.velocity.value, -1000.0);
}

#[test]
fn velocity_authority_and_final_current_grant_share_physical_speed() {
    let mut driver = split_driver(1000.0, Some(20.0));
    let derating = DeratingConfig {
        speed: SpeedDerating {
            max_forward: Some(erad_per_s(100.0)),
            ..Default::default()
        },
        ..Default::default()
    };
    driver.set_derating(derating);
    driver.set_velocity_config(VelocityLoopConfig {
        kp: 1.0,
        ki: 0.0,
        accel_limit: None,
        accel_ff: 0.0,
    });
    driver.set_mode(ControlMode::VelocityControl {
        target_vel: erad_per_s(40.0),
    });
    let out = driver.step(50).unwrap();
    assert_eq!(driver.velocity_loop.last_iq().value, 3.0);
    assert!(
        out.vq.value > 0.0,
        "final grant must not cut torque using frame speed"
    );

    let mut overspeed = split_driver(0.0, Some(200.0));
    overspeed.set_derating(derating);
    overspeed.set_mode(ControlMode::CurrentControl {
        iq_target: amps(3.0),
        id_target: amps(0.0),
    });
    assert_eq!(
        overspeed.step(50).unwrap().vq.value,
        0.0,
        "physical overspeed still cuts motoring torque"
    );

    driver.phase.rotor_velocity = None;
    assert_eq!(
        driver.torque_speed(),
        erad_per_s(1000.0),
        "unknown motion preserves the explicit legacy/startup grant fallback"
    );
    driver.phase.rotor_velocity = Some(0.0);
    assert_eq!(
        driver.torque_speed(),
        erad_per_s(0.0),
        "credible zero must not select fallback"
    );
}

#[test]
fn throttle_brake_never_drives_backward() {
    // Moving forward, throttle down brakes against the motion.
    let driver = split_driver(100.0, Some(100.0));
    assert!(driver.throttle_current(-0.5).is_negative());
    // At rest or rolling backward it holds no current instead of driving the
    // board backward; throttle up still drives.
    for velocity in [0.0, 10.0, -100.0] {
        let driver = split_driver(velocity, Some(velocity));
        assert_eq!(driver.throttle_current(-0.5), amps(0.0), "{velocity}");
        assert!(driver.throttle_current(0.5).is_positive(), "{velocity}");
    }
    // With the rider's direction inverted, forward is negative rotation.
    let mut driver = split_driver(-100.0, Some(-100.0));
    driver
        .set_drive_config(DriveConfig {
            invert_direction: true,
        })
        .unwrap();
    assert!(
        driver.throttle_current(0.5).is_positive(),
        "brake in motor coordinates"
    );
    let mut driver = split_driver(100.0, Some(100.0));
    driver
        .set_drive_config(DriveConfig {
            invert_direction: true,
        })
        .unwrap();
    assert_eq!(driver.throttle_current(0.5), amps(0.0));
}
