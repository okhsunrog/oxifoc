//! Reflect an ideal rigid drivetrain to the motor shaft. Mass is the
//! supported mass per motor when several identical motors share the load.
use super::Args;

#[derive(Default)]
pub struct Road {
    pub inertia: f32,
    pub gravity: f32,
    pub rolling: f32,
    pub aero: f32,
}

impl Road {
    pub fn parse(args: &mut Args) -> Result<Option<Self>, String> {
        if !args.0.contains_key("mass") {
            return Ok(None);
        }
        let mass = args.number("mass", 0.0)?;
        let radius = args.number("radius", 0.0)?;
        let reduction = args.number("gear", 1.0)?;
        if mass <= 0.0 || radius <= 0.0 || reduction <= 0.0 {
            return Err("road requires positive mass (kg), radius (m) and gear ratio".into());
        }
        let arm = radius / reduction;
        let grade = (args.number("grade", 0.0)? / 100.0).atan();
        let weight = mass * 9.80665 * arm;
        let road = Self {
            inertia: mass * arm * arm,
            gravity: weight * grade.sin(),
            rolling: weight * grade.cos() * args.nonnegative("crr", 0.0)?,
            // v = arm * omega_m; T = arm * rho * CdA * v * |v| / 2.
            aero: 0.5 * 1.225 * args.nonnegative("cda", 0.0)? * arm.powi(3),
        };
        if !road.inertia.is_finite()
            || !road.gravity.is_finite()
            || !road.rolling.is_finite()
            || !road.aero.is_finite()
        {
            return Err("road parameters overflowed".into());
        }
        Ok(Some(road))
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn grade_reverses_gravity_but_not_rolling_resistance() {
        for sign in [-1.0, 1.0] {
            let mut args = Args::parse([
                "mass=80".into(),
                "radius=0.05".into(),
                "gear=2".into(),
                format!("grade={}", sign * 100.0),
                "crr=0.01".into(),
            ])
            .unwrap();
            let road = Road::parse(&mut args).unwrap().unwrap();
            assert!((road.inertia - 0.05).abs() < 1e-6);
            assert!((road.gravity - sign * 13.869).abs() < 0.002);
            assert!((road.rolling - 0.13869).abs() < 0.00002);
        }
    }
}
