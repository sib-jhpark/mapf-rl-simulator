//! Offline acceleration for fixed one-metre, unobstructed cardinal moves.
//! Generate every sample with the operational controller, including braking
//! clearance. A two-cell corridor is the tightest possible valid environment.
//! Only translation and quarter turns of this exact profile are reusable.
use crate::safety::SafetyOutcome;
use crate::simulation::{EngineConfig, ManualMonotonicClock, SimulationEngine};
use crate::types::{Acceleration, RobotId, RobotState, Velocity, WorldPosition};
use crate::world::GridMap;

pub fn warehouse_drive() -> Result<Vec<f64>, Box<dyn std::error::Error>> {
    let start = WorldPosition::new(0.0, 0.0)?;
    let target = WorldPosition::new(1.0, 0.0)?;
    let mut engine = SimulationEngine::new(
        ManualMonotonicClock::default(),
        RobotId::new("profile")?,
        GridMap::new(2, 1, WorldPosition::new(-0.5, -0.5)?, 1., [])?,
        RobotState::new(start, Velocity::ZERO, Acceleration::ZERO, 0.)?,
        EngineConfig::warehouse()?,
        0,
        &[],
    )?;
    let mut samples = vec![0.0];
    for _ in 0..100 {
        let step = engine.step_with_target(2, Some(target.into()))?;
        let state = step.state;
        let x = state.position().x_meters();
        if step.safety_outcome != SafetyOutcome::Accept
            || x < *samples.last().unwrap() - 1e-9
            || x > 1.0 + 1e-9
            || state.position().y_meters() != 0.0
        {
            return Err("unsafe warehouse unit profile".into());
        }
        if (x - 1.).abs() < 1e-9
            && state.velocity().magnitude() < 1e-9
            && state.acceleration().magnitude() < 1e-9
        {
            samples.push(1.);
            return Ok(samples);
        }
        samples.push(x.clamp(0., 1.));
    }
    Err("warehouse unit motion failed to arrive".into())
}
