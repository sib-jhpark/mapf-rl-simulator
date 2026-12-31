//! Offline acceleration for fixed one-metre, unobstructed cardinal moves.
//! Generate every sample with the operational controller, including braking
//! clearance. A two-cell corridor is the tightest possible valid environment.
//! Only translation and quarter turns of this exact profile are reusable.
use crate::safety::SafetyOutcome;
use crate::simulation::{EngineConfig, ManualMonotonicClock, SimulationEngine};
use crate::types::{Acceleration, RobotId, RobotState, Velocity, WorldPosition};
use crate::world::GridMap;

pub fn warehouse_drive() -> Result<Vec<f64>, Box<dyn std::error::Error>> {
    warehouse_drive_at(10)
}

/// Offline one-metre run with a speed cap in tenths of a metre per second.
pub fn warehouse_drive_at(speed: u8) -> Result<Vec<f64>, Box<dyn std::error::Error>> {
    warehouse_drive_with_limits([u16::from(speed), 20, 30, 300])
}

/// Speed, acceleration, deceleration and jerk in tenths of their SI units.
pub fn warehouse_drive_with_limits(
    limits: [u16; 4],
) -> Result<Vec<f64>, Box<dyn std::error::Error>> {
    let (_, samples) = warehouse_drive_states(limits)?;
    let mut positions: Vec<_> = samples
        .iter()
        .map(|state| state.position().x_meters().clamp(0., 1.))
        .collect();
    *positions.last_mut().unwrap() = 1.;
    Ok(positions)
}

/// Keep velocity and acceleration for an offline robot braking mid-edge.
pub fn warehouse_drive_states(
    [speed, acceleration, deceleration, jerk]: [u16; 4],
) -> Result<(crate::motion::MotionLimits, Vec<RobotState>), Box<dyn std::error::Error>> {
    if ![speed, acceleration, deceleration]
        .iter()
        .all(|n| (1..=30).contains(n))
        || !(1..=300).contains(&jerk)
    {
        return Err("invalid warehouse motion limits".into());
    }
    let mut config = EngineConfig::warehouse()?;
    config.motion_limits = crate::motion::MotionLimits::new(
        f64::from(speed) / 10.0,
        f64::from(acceleration) / 10.0,
        f64::from(deceleration) / 10.0,
        6.0,
        f64::from(jerk) / 10.0,
        60.0,
    )?;
    let start = WorldPosition::new(0.0, 0.0)?;
    let target = WorldPosition::new(1.0, 0.0)?;
    let initial = RobotState::new(start, Velocity::ZERO, Acceleration::ZERO, 0.)?;
    let mut engine = SimulationEngine::new(
        ManualMonotonicClock::default(),
        RobotId::new("profile")?,
        GridMap::new(2, 1, WorldPosition::new(-0.5, -0.5)?, 1., [])?,
        initial,
        config,
        0,
        &[],
    )?;
    let mut samples = vec![initial];
    for _ in 0..300 {
        let step = engine.step_with_target(2, Some(target.into()))?;
        let state = step.state;
        let x = state.position().x_meters();
        if step.safety_outcome != SafetyOutcome::Accept
            || x < samples.last().unwrap().position().x_meters() - 1e-9
            || x > 1.0 + 1e-9
            || state.position().y_meters() != 0.0
        {
            return Err("unsafe warehouse unit profile".into());
        }
        samples.push(state);
        if (x - 1.).abs() < 1e-9
            && state.velocity().magnitude() < 1e-9
            && state.acceleration().magnitude() < 1e-9
        {
            return Ok((engine.motion_limits(), samples));
        }
    }
    Err("warehouse unit motion failed to arrive".into())
}
