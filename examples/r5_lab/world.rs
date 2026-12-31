//! Offline geometry for 1 m cardinal edges and circular turn envelopes only.
use super::motion::{Cell, DIRECTIONS, Profiles, Robot};
use mapf_rl_simulator::traversal::Traversal;
use serde::Serialize;
use std::collections::{HashMap, HashSet};

const TURN_RADIUS_M: f64 = 0.31;
const WALL_CLEARANCE_M: f64 = 0.08;
const BODY_SEPARATION_M: f64 = 0.2;

// A unit cardinal sweep stays at least 0.5 m from a blocked cell. Two such
// sweeps (including point turns) without common vertices are >=1 m apart.
// Keeping both endpoints reserved covers every point of a braking trajectory
// along the edge, regardless of the robots' relative progress in the tick.
const _: () = assert!(TURN_RADIUS_M + WALL_CLEARANCE_M <= 0.5);
const _: () = assert!(2.0 * TURN_RADIUS_M + BODY_SEPARATION_M <= 1.0);

#[derive(Debug, Serialize)]
#[serde(rename_all = "camelCase")]
pub struct Frame {
    pub tick: u64,
    pub cells: Vec<Cell>,
    pub headings: Vec<u8>,
    pub remaining: Vec<usize>,
    pub processing: Vec<&'static str>,
    pub positions: Vec<[f64; 2]>,
    pub yaw_radians: Vec<f64>,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub sensor_control: Option<u8>,
    #[serde(skip_serializing_if = "Vec::is_empty")]
    pub simultaneous: Vec<usize>,
    #[serde(skip_serializing_if = "Vec::is_empty")]
    pub brake_starts: Vec<usize>,
}

#[derive(serde::Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Vehicle {
    bounds: [i32; 4],
    speed: u16,
    dynamics: Option<[u16; 3]>,
}

impl Vehicle {
    fn limits(&self) -> [u16; 4] {
        let [accel, decel, jerk] = self.dynamics.unwrap_or([20, 30, 300]);
        [self.speed, accel, decel, jerk]
    }

    fn permits(&self, [x, y]: Cell) -> bool {
        let [left, bottom, right, top] = self.bounds;
        (left..=right).contains(&x) && (bottom..=top).contains(&y)
    }
}

pub struct World {
    fleet: Vec<Vehicle>,
    drives: HashMap<[u16; 4], Profiles>,
    free: HashSet<Cell>,
    forbidden: Traversal,
    robots: Vec<Robot>,
    held: HashSet<Cell>,
    claims: HashMap<Cell, usize>,
    requested: Vec<(usize, Cell, u8)>,
    sweeps: Vec<([f64; 2], [f64; 2])>,
    tick: u64,
    sensed: bool,
}

impl World {
    pub fn reset(
        free: Vec<Cell>,
        starts: Vec<Cell>,
        headings: Vec<u8>,
    ) -> Result<Self, &'static str> {
        // Leave room to compute the adjacent cell even at the map boundary.
        if free
            .iter()
            .flatten()
            .any(|&x| x == i32::MIN || x == i32::MAX)
        {
            return Err("cell coordinate out of range");
        }
        let count = free.len();
        let free: HashSet<_> = free.into_iter().collect();
        if free.len() != count {
            return Err("duplicate cells in map");
        }
        let mut world = Self {
            fleet: Vec::new(),
            drives: HashMap::new(),
            free,
            forbidden: Traversal::default(),
            robots: Vec::new(),
            held: HashSet::new(),
            claims: HashMap::new(),
            requested: Vec::new(),
            sweeps: Vec::new(),
            tick: 0,
            sensed: false,
        };
        world.restart(starts, headings)?;
        Ok(world)
    }

    pub fn restart(&mut self, starts: Vec<Cell>, headings: Vec<u8>) -> Result<(), &'static str> {
        if starts.is_empty() || starts.len() != headings.len() || headings.iter().any(|h| *h > 3) {
            return Err("need one cardinal heading per robot");
        }
        self.tick = 0;
        self.sensed = false;
        self.fleet.clear();
        self.robots.clear();
        self.robots.extend(
            starts
                .into_iter()
                .zip(headings)
                .map(|(cell, heading)| Robot::stopped(cell, heading)),
        );
        self.check_sweeps()
    }

    pub fn configure(&mut self, fleet: Vec<Vehicle>) -> Result<(), Box<dyn std::error::Error>> {
        if fleet.len() != self.robots.len() || fleet.len() > 100 {
            return Err("expected one vehicle per robot".into());
        }
        for (unit, robot) in fleet.iter().zip(&self.robots) {
            if !unit.permits(robot.cell) {
                return Err("robot outside assigned zone".into());
            }
            if let std::collections::hash_map::Entry::Vacant(entry) =
                self.drives.entry(unit.limits())
            {
                entry.insert(Profiles::warehouse_at(unit.limits())?);
            }
        }
        self.fleet = fleet;
        Ok(())
    }

    // Independent of the proposed actions and their scores. A broken invariant
    // aborts this trial instead of reporting the motion as a normal WAIT.
    fn check_sweeps(&mut self) -> Result<(), &'static str> {
        self.held.clear();
        for robot in &self.robots {
            let from = robot.cell;
            let to = robot.target;
            if !self.free.contains(&from)
                || !self.free.contains(&to)
                || !self.held.insert(from)
                || (from != to && !self.held.insert(to))
            {
                return Err("unsafe or overlapping occupied cells");
            }
            let length = u64::from(from[0].abs_diff(to[0])) + u64::from(from[1].abs_diff(to[1]));
            if length != (robot.pose.remaining != 0) as u64 || !robot.pose.yaw.is_finite() {
                return Err("invalid swept edge");
            }
            for axis in 0..2 {
                let low = f64::from(from[axis].min(to[axis]));
                let high = f64::from(from[axis].max(to[axis]));
                if !(low..=high).contains(&robot.pose.position[axis]) {
                    return Err("trajectory left protected edge");
                }
            }
        }
        Ok(())
    }

    pub fn restrict(&mut self, edges: Vec<[Cell; 2]>) -> Result<(), &'static str> {
        let mut denied = Traversal::default();
        for [a, b] in edges {
            if !self.free.contains(&a) || !self.free.contains(&b) || !denied.deny(a, b) {
                return Err("invalid directed edge");
            }
        }
        self.forbidden = denied;
        Ok(())
    }

    pub fn initial(&self) -> Frame {
        self.frame(vec!["PASS"; self.robots.len()])
    }

    fn frame(&self, processing: Vec<&'static str>) -> Frame {
        Frame {
            tick: self.tick,
            cells: self.robots.iter().map(|r| r.cell).collect(),
            headings: self.robots.iter().map(|r| r.pose.heading).collect(),
            remaining: self.robots.iter().map(|r| r.pose.remaining).collect(),
            processing,
            positions: self.robots.iter().map(|r| r.pose.position).collect(),
            yaw_radians: self.robots.iter().map(|r| r.pose.yaw).collect(),
            sensor_control: None,
            simultaneous: Vec::new(),
            brake_starts: Vec::new(),
        }
    }

    pub fn step(&mut self, actions: &[u8], profiles: &Profiles) -> Result<Frame, &'static str> {
        self.apply(actions, profiles, &[])
    }

    pub fn step_sensed(
        &mut self,
        actions: &[u8],
        profiles: &Profiles,
        stops: &[bool],
    ) -> Result<Frame, &'static str> {
        if !profiles.uses_warehouse() || stops.len() != self.robots.len() {
            return Err("expected one sensor verdict per warehouse robot");
        }
        self.apply(actions, profiles, stops)
    }

    fn apply(
        &mut self,
        actions: &[u8],
        profiles: &Profiles,
        stops: &[bool],
    ) -> Result<Frame, &'static str> {
        if actions.len() != self.robots.len() || actions.iter().any(|&a| a > 4) {
            return Err("need one action in 0..=4 per robot");
        }
        if self.tick > 0 && self.sensed == stops.is_empty() {
            return Err("cannot switch sensor mode during a trial");
        }
        self.sensed = !stops.is_empty();
        let next_tick = self.tick.checked_add(1).ok_or("tick overflow")?;
        self.claims.clear();
        let claims = &mut self.claims;
        let mut processing = vec!["PASS"; actions.len()];
        let mut simultaneous = Vec::new();
        let mut brake_starts = Vec::new();
        self.requested.clear();
        let requested = &mut self.requested;
        for (index, (robot, &action)) in self.robots.iter().zip(actions).enumerate() {
            if robot.pose.remaining > 0 {
                processing[index] = "BUSY";
            } else if action != 0 {
                if stops.get(index) == Some(&true) {
                    processing[index] = "SAFETY";
                    continue;
                }
                let heading = action - 1;
                let [dx, dy] = DIRECTIONS[heading as usize];
                let dest = [robot.cell[0] + dx, robot.cell[1] + dy];
                if !self.free.contains(&dest)
                    || !self.forbidden.permits(robot.cell, dest)
                    || self
                        .fleet
                        .get(index)
                        .is_some_and(|unit| !unit.permits(dest))
                {
                    processing[index] = "BLOCKED";
                } else if self.held.contains(&dest) {
                    processing[index] = "TRAFFIC";
                } else {
                    *claims.entry(dest).or_default() += 1;
                    requested.push((index, dest, heading));
                }
            }
        }
        // Reject every contender for a shared destination. Never break ties
        // with a robot ID. A running move keeps its claim through the last tick.
        let drive = |i: usize| match self.fleet.get(i) {
            Some(unit) => &self.drives[&unit.limits()],
            None => profiles,
        };
        for (index, dest, heading) in requested.drain(..) {
            if claims[&dest] == 1 {
                self.robots[index].begin(dest, heading, drive(index));
            } else {
                processing[index] = "TRAFFIC";
                if !stops.is_empty() {
                    simultaneous.push(index);
                }
            }
        }
        self.sweeps.clear();
        for (index, robot) in self.robots.iter_mut().enumerate() {
            let start = robot.pose.position;
            let stop = stops.get(index) == Some(&true);
            let profile = drive(index);
            if stop
                && processing[index] == "BUSY"
                && robot
                    .brake(profile)
                    .map_err(|_| "unsafe sensor braking trajectory")?
            {
                brake_starts.push(index);
            }
            robot.advance(profile, stop);
            if profiles.uses_warehouse() {
                self.sweeps.push((start, robot.pose.position));
            }
        }
        mapf_rl_simulator::fleet::check_warehouse_sweeps(&mut self.sweeps)?;
        self.check_sweeps()?;
        self.tick = next_tick;
        let mut frame = self.frame(processing);
        frame.simultaneous = simultaneous;
        frame.brake_starts = brake_starts;
        Ok(frame)
    }
}
