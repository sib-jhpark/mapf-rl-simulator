//! Fixed physical profiles from Core docs/local-mbrl/v0.0.0.1/protocol.json#motion.
//! Each phase starts and ends at rest. No path is shortened to hit a tick.
use mapf_rl_simulator::contracts::generated::ActionCandidate;
use mapf_rl_simulator::motion::{
    ActuatorEffect, MotionLimits, preview_motion_to_target, preview_stop_trajectory,
};
use mapf_rl_simulator::types::{Acceleration, RobotState, Velocity, WorldPosition};
use ruckig::{InputParameter, Result as Status, Ruckig, Trajectory};
use std::collections::VecDeque;
use std::f64::consts::{FRAC_PI_2, PI};

pub type Cell = [i32; 2];
pub const DIRECTIONS: [Cell; 4] = [[0, 1], [1, 0], [0, -1], [-1, 0]];
const TICK_SECONDS: f64 = 0.1;
const EPS: f64 = 1e-8;

pub struct Profiles {
    // Index zero is the exact start. Angles are unsigned radians.
    turns: [Vec<f64>; 3],
    drive: Vec<f64>,
    warehouse: Option<(MotionLimits, Vec<RobotState>)>,
}

impl Profiles {
    pub fn warehouse() -> Result<Self, Box<dyn std::error::Error>> {
        Self::warehouse_at([10, 20, 30, 300])
    }

    pub fn warehouse_at(limits: [u16; 4]) -> Result<Self, Box<dyn std::error::Error>> {
        let trajectory = mapf_rl_simulator::unit_motion::warehouse_drive_states(limits)?;
        Ok(Self {
            turns: std::array::from_fn(|_| vec![0.0]),
            drive: trajectory
                .1
                .iter()
                .map(|s| s.position().x_meters())
                .collect(),
            warehouse: Some(trajectory),
        })
    }

    pub fn uses_warehouse(&self) -> bool {
        self.turns[1].len() == 1
    }

    pub fn new() -> Result<Self, &'static str> {
        Ok(Self {
            turns: [
                vec![0.0],
                profile(FRAC_PI_2, FRAC_PI_2, PI, 4.0 * PI)?,
                profile(PI, FRAC_PI_2, PI, 4.0 * PI)?,
            ],
            drive: profile(1.0, 1.0, 1.0, 4.0)?,
            warehouse: None,
        })
    }
}

fn profile(goal: f64, speed: f64, accel: f64, jerk: f64) -> Result<Vec<f64>, &'static str> {
    let mut input = InputParameter::new(1);
    input.target_position[0] = goal;
    input.max_velocity[0] = speed;
    input.max_acceleration[0] = accel;
    input.max_jerk[0] = jerk;
    let mut trajectory = Trajectory::new_direct(1);
    let mut engine = Ruckig::new_direct_and_offline(1);
    match engine.calculate(&mut input, &mut trajectory) {
        Status::Working | Status::Finished => {}
        _ => return Err("Ruckig could not plan stop-to-stop motion"),
    }
    let duration = trajectory.get_duration();
    if !duration.is_finite() || duration <= 0.0 || duration > 10.0 {
        return Err("invalid Ruckig duration");
    }
    let ticks = (duration / TICK_SECONDS).ceil() as usize;
    let mut samples = vec![0.0];
    let mut previous_acceleration = 0.0_f64;
    let mut previous_time = 0.0;
    for tick in 1..=ticks {
        let time = (tick as f64 * TICK_SECONDS).min(duration);
        let (x, v, a) = trajectory.at_time(time);
        let ([x], [v], [a]) = (x.as_slice(), v.as_slice(), a.as_slice()) else {
            return Err("invalid Ruckig dimensions");
        };
        if !x.is_finite()
            || !v.is_finite()
            || !a.is_finite()
            || *x < samples[tick - 1] - EPS
            || *x > goal + EPS
            || *v < -EPS
            || *v > speed + EPS
            || a.abs() > accel + EPS
            || (*a - previous_acceleration).abs() > jerk * (time - previous_time) + EPS
        {
            return Err("invalid Ruckig kinematics");
        }
        previous_time = time;
        previous_acceleration = *a;
        if tick == ticks {
            if (*x - goal).abs() > EPS || v.abs() > EPS || a.abs() > EPS {
                return Err("Ruckig profile did not stop at target");
            }
            samples.push(goal);
        } else {
            samples.push((*x).clamp(0.0, goal));
        }
    }
    Ok(samples)
}

#[derive(Clone, Copy, Debug)]
pub struct Pose {
    pub position: [f64; 2],
    pub yaw: f64,
    pub heading: u8,
    pub remaining: usize,
}

/// Positions are in the robot's one-metre edge frame. Both endpoints stay
/// reserved while braking, at rest between cells, and during the restart.
#[derive(Debug)]
struct Interrupted {
    braking: VecDeque<f64>,
    restart: VecDeque<RobotState>,
    state: RobotState,
    holding: bool,
}

impl Interrupted {
    fn new(state: RobotState, limits: MotionLimits) -> Result<Self, Box<dyn std::error::Error>> {
        let braking: VecDeque<_> = preview_stop_trajectory(
            state,
            limits.max_emergency_deceleration_mps2(),
            limits.max_emergency_jerk_mps3(),
            limits,
        )?
        .into_iter()
        .map(|segment| segment.end.x_meters())
        .collect();
        let end = braking
            .back()
            .copied()
            .unwrap_or(state.position().x_meters());
        if end > 1.0 + EPS || end < state.position().x_meters() - EPS {
            return Err("emergency stop outside protected edge".into());
        }
        let target = WorldPosition::new(1., 0.)?;
        let rest = RobotState::new(
            WorldPosition::new(end, 0.)?,
            Velocity::ZERO,
            Acceleration::ZERO,
            0.,
        )?;
        let mut restart = VecDeque::new();
        let mut next = rest;
        while (next.position().x_meters() - 1.).abs() > EPS
            || next.velocity().magnitude() > EPS
            || next.acceleration().magnitude() > EPS
        {
            if restart.len() >= 300 {
                return Err("restart did not converge".into());
            }
            let preview = preview_motion_to_target(
                next,
                ActionCandidate::East,
                target,
                limits,
                ActuatorEffect::nominal(),
            )?;
            let x = preview.next.position().x_meters();
            if x < next.position().x_meters() - EPS || x > 1. + EPS {
                return Err("restart outside protected edge".into());
            }
            next = preview.next;
            restart.push_back(next);
        }
        Ok(Self {
            braking,
            restart,
            state: rest,
            holding: true,
        })
    }
}

#[derive(Debug)]
pub struct Robot {
    pub cell: Cell,
    pub target: Cell,
    pub pose: Pose,
    initial_heading: u8,
    target_heading: u8,
    elapsed: usize,
    interruption: Option<Interrupted>,
}

fn yaw(heading: u8) -> f64 {
    [FRAC_PI_2, 0.0, -FRAC_PI_2, PI][heading as usize]
}

impl Robot {
    pub fn stopped(cell: Cell, heading: u8) -> Self {
        Self {
            cell,
            target: cell,
            pose: Pose {
                position: cell.map(f64::from),
                yaw: yaw(heading),
                heading,
                remaining: 0,
            },
            initial_heading: heading,
            target_heading: heading,
            elapsed: 0,
            interruption: None,
        }
    }

    pub fn begin(&mut self, target: Cell, heading: u8, profiles: &Profiles) {
        self.target = target;
        self.initial_heading = self.pose.heading;
        self.target_heading = heading;
        self.elapsed = 0;
        self.pose.remaining = self.turn(profiles).len() - 1 + profiles.drive.len() - 1;
    }

    fn turn<'a>(&self, profiles: &'a Profiles) -> &'a [f64] {
        let delta = self.target_heading.abs_diff(self.initial_heading);
        &profiles.turns[delta.min(4 - delta) as usize]
    }

    pub fn brake(&mut self, profiles: &Profiles) -> Result<bool, Box<dyn std::error::Error>> {
        let (limits, states) = profiles
            .warehouse
            .as_ref()
            .ok_or("expected warehouse drive")?;
        let state = match &self.interruption {
            Some(run) if run.holding => return Ok(false),
            Some(run) => run.state,
            None => states[self.elapsed],
        };
        self.interruption = Some(Interrupted::new(state, *limits)?);
        Ok(true)
    }

    pub fn advance(&mut self, profiles: &Profiles, stop: bool) {
        if self.pose.remaining == 0 {
            return;
        }
        if let Some(run) = &mut self.interruption {
            let distance = if let Some(x) = run.braking.pop_front() {
                x
            } else if stop {
                run.state.position().x_meters()
            } else if let Some(state) = run.restart.pop_front() {
                run.holding = false;
                run.state = state;
                state.position().x_meters()
            } else {
                1.
            };
            self.pose.remaining = run.braking.len() + run.restart.len();
            if self.pose.remaining == 0 {
                *self = Self::stopped(self.target, self.target_heading);
            } else {
                self.translate(distance);
            }
            return;
        }
        self.elapsed += 1;
        self.pose.remaining -= 1;
        if self.pose.remaining == 0 {
            *self = Self::stopped(self.target, self.target_heading);
            return;
        }
        let turn = self.turn(profiles);
        let rotation_ticks = turn.len() - 1;
        if self.elapsed < rotation_ticks {
            // Increasing discrete heading goes clockwise. Half turns are CCW.
            let clockwise = self.target_heading == (self.initial_heading + 1) % 4;
            let angle = turn[self.elapsed];
            self.pose.yaw = yaw(self.initial_heading) + if clockwise { -angle } else { angle };
        } else {
            self.pose.heading = self.target_heading;
            self.pose.yaw = yaw(self.target_heading);
            self.translate(profiles.drive[self.elapsed - rotation_ticks]);
        }
    }

    fn translate(&mut self, distance: f64) {
        self.pose.position = std::array::from_fn(|axis| {
            f64::from(self.cell[axis]) + distance * f64::from(self.target[axis] - self.cell[axis])
        });
    }
}
