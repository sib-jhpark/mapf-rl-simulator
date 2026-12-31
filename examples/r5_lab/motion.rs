//! Fixed physical profiles from Core docs/local-mbrl/v0.0.0.1/protocol.json#motion.
//! Each phase starts and ends at rest. No path is shortened to hit a tick.
use ruckig::{InputParameter, Result as Status, Ruckig, Trajectory};
use std::f64::consts::{FRAC_PI_2, PI};

pub type Cell = [i32; 2];
pub const DIRECTIONS: [Cell; 4] = [[0, 1], [1, 0], [0, -1], [-1, 0]];
const TICK_SECONDS: f64 = 0.1;
const EPS: f64 = 1e-8;

pub struct Profiles {
    // Index zero is the exact start. Angles are unsigned radians.
    turns: [Vec<f64>; 3],
    drive: Vec<f64>,
}

impl Profiles {
    pub fn warehouse() -> Result<Self, Box<dyn std::error::Error>> {
        Self::warehouse_at([10, 20, 30, 300])
    }

    pub fn warehouse_at(limits: [u16; 4]) -> Result<Self, Box<dyn std::error::Error>> {
        Ok(Self {
            turns: std::array::from_fn(|_| vec![0.0]),
            drive: mapf_rl_simulator::unit_motion::warehouse_drive_with_limits(limits)?,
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

#[derive(Clone, Copy, Debug)]
pub struct Robot {
    pub cell: Cell,
    pub target: Cell,
    pub pose: Pose,
    initial_heading: u8,
    target_heading: u8,
    elapsed: usize,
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

    pub fn advance(&mut self, profiles: &Profiles) {
        if self.pose.remaining == 0 {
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
            let distance = profiles.drive[self.elapsed - rotation_ticks];
            self.pose.position = std::array::from_fn(|axis| {
                f64::from(self.cell[axis])
                    + distance * f64::from(self.target[axis] - self.cell[axis])
            });
        }
    }
}
