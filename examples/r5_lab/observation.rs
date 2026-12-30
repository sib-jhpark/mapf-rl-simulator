//! One robot and one active goal. The host supplies only the four local ray bins.
//! The runtime stores the advisory directions for two cells in each byte.
use super::motion::{Cell, DIRECTIONS};
use serde::Deserialize;
use std::collections::{HashMap, VecDeque};

const MAX_CELLS: usize = 16_777_216;
const RECENT_TICKS: u64 = 600;

#[derive(Clone, Copy, Deserialize)]
#[serde(rename_all = "camelCase", deny_unknown_fields)]
pub struct Observation {
    pub cell: Cell,
    pub heading: u8,
    pub bins: [u8; 4],
    pub elapsed: u64,
    pub private_bit: u8,
    pub completed_action: u8,
    pub wait_ticks: u64,
}

pub struct Actor {
    goal: Cell,
    origin: Cell,
    size: [usize; 2],
    directions: Vec<u8>,
    tick: u64,
    last: u8,
    recent: u8,
    moved_farther_at: Option<u64>,
}

impl Actor {
    pub fn prepare(free: Vec<Cell>, goal: Cell) -> Result<Self, &'static str> {
        // Fill distances once per static goal. Distances and the queue are
        // dropped at return, so decisions perform only constant-time reads.
        let mut distances = HashMap::with_capacity(free.len());
        let mut origin = goal;
        let mut end = goal;
        for cell in free {
            if distances.insert(cell, u32::MAX).is_some() {
                return Err("duplicate free cell");
            }
            for axis in 0..2 {
                if matches!(cell[axis], i32::MIN | i32::MAX) {
                    return Err("cell coordinate out of range");
                }
                origin[axis] = origin[axis].min(cell[axis]);
                end[axis] = end[axis].max(cell[axis]);
            }
        }
        *distances.get_mut(&goal).ok_or("blocked goal")? = 0;
        let size: [usize; 2] = std::array::from_fn(|i| end[i].abs_diff(origin[i]) as usize + 1);
        let cells = size[0].checked_mul(size[1]).ok_or("map size overflow")?;
        if cells > MAX_CELLS {
            return Err("map bounding rectangle exceeds the research cache budget");
        }
        let mut actor = Self {
            goal,
            origin,
            size,
            directions: vec![0; cells.div_ceil(2)],
            tick: 0,
            last: 0,
            recent: 0,
            moved_farther_at: None,
        };
        let mut queue = VecDeque::from([goal]);
        while let Some(cell) = queue.pop_front() {
            let depth = distances[&cell];
            let mut bits = 0_u8;
            for (i, [dx, dy]) in DIRECTIONS.into_iter().enumerate() {
                let other = [cell[0] + dx, cell[1] + dy];
                if let Some(d) = distances.get_mut(&other) {
                    if *d == u32::MAX {
                        *d = depth + 1;
                        queue.push_back(other);
                    }
                    if *d + 1 == depth {
                        bits |= 1 << i;
                    }
                }
            }
            let offset = actor.index(cell)?;
            actor.directions[offset / 2] |= bits << (4 * (offset % 2));
        }
        Ok(actor)
    }

    fn index(&self, cell: Cell) -> Result<usize, &'static str> {
        let x = i64::from(cell[0]) - i64::from(self.origin[0]);
        let y = i64::from(cell[1]) - i64::from(self.origin[1]);
        if x < 0 || y < 0 || x >= self.size[0] as i64 || y >= self.size[1] as i64 {
            return Err("cell outside map");
        }
        Ok(y as usize * self.size[0] + x as usize)
    }

    fn guidance(&self, cell: Cell) -> Result<u8, &'static str> {
        let index = self.index(cell)?;
        let bits = (self.directions[index / 2] >> (4 * (index % 2))) & 15;
        if bits == 0 && cell != self.goal {
            return Err("blocked cell or statically disconnected goal");
        }
        Ok(bits)
    }

    pub fn observe(&mut self, input: Observation) -> Result<[i64; 12], &'static str> {
        let action = input.completed_action;
        if input.elapsed < self.tick
            || input.heading > 3
            || input.private_bit > 1
            || input.bins.iter().any(|b| *b >= 10)
            || action > 4
        {
            return Err("invalid local observation");
        }
        let [x, y] = input.cell;
        let bits = self.guidance(input.cell)?;
        let previous = if action > 0 {
            let [dx, dy] = DIRECTIONS[(action - 1) as usize];
            Some(self.guidance([x - dx, y - dy])?)
        } else {
            None
        };
        self.tick = input.elapsed;
        if self.moved_farther_at.is_some_and(|t| self.tick - t >= RECENT_TICKS) {
            self.recent = 0;
            self.moved_farther_at = None;
        }
        if let Some(prior_bits) = previous {
            if prior_bits & (1 << (action - 1)) == 0 {
                self.recent = 1;
                self.moved_farther_at = Some(self.tick);
            } else if self.recent != 0 {
                self.recent = 2;
            }
            self.last = action;
        }
        let [north, east, south, west] = input.bins;
        let wait = match input.wait_ticks {
            0..=4 => 0,
            5..=49 => 1,
            _ => 2,
        };
        Ok([
            i64::from((self.goal[0] - x).clamp(-4, 4) + 4),
            i64::from((self.goal[1] - y).clamp(-4, 4) + 4),
            input.heading.into(),
            north.into(),
            east.into(),
            south.into(),
            west.into(),
            wait,
            self.last.into(),
            input.private_bit.into(),
            bits.into(),
            self.recent.into(),
        ])
    }
}
