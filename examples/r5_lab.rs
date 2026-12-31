//! Offline JSON-lines bridge for the R5 trainer. Run as a Cargo example.
//! No network, production control loop, or clock-dependent scheduling.
#[path = "r5_lab/motion.rs"]
mod motion;
#[path = "r5_lab/observation.rs"]
mod observation;
#[path = "r5_lab/policy.rs"]
mod policy;
#[path = "r5_lab/world.rs"]
mod world;
#[cfg(test)]
#[path = "r5_lab/tests.rs"]
mod tests;

use motion::{Cell, Profiles};
use observation::{Actor, Observation};
use policy::{Decision, Policy};
use serde::{Deserialize, Serialize};
use std::io::{self, BufRead, Read, Write};
use std::path::PathBuf;
use world::{Frame, World};

const LINE_LIMIT: u64 = 16 * 1024 * 1024;

#[derive(Deserialize)]
#[serde(tag = "op", rename_all = "snake_case", deny_unknown_fields)]
enum Command {
    Reset {
        free: Vec<Cell>,
        #[serde(default)]
        forbidden: Vec<[Cell; 2]>,
        starts: Vec<Cell>,
        headings: Vec<u8>,
    },
    Step {
        actions: Vec<u8>,
    },
    Prepare {
        free: Vec<Cell>,
        goal: Cell,
    },
    Observe(Observation),
    Decide(Observation),
    Load {
        directory: PathBuf,
    },
    Scores {
        state: [i64; 12],
    },
}

#[derive(Serialize)]
#[serde(untagged)]
enum Reply {
    Frame(Frame),
    Prepared { prepared: bool },
    State { state: [i64; 12] },
    Decision(Decision),
    Loaded { loaded: bool },
    Scores { scores: [f32; 5], source: &'static str },
    Error { error: String },
}

struct Lab {
    profiles: Profiles,
    world: Option<World>,
    actor: Option<Actor>,
    policy: Option<Policy>,
}

impl Lab {
    fn handle(&mut self, input: &[u8]) -> Result<Reply, Box<dyn std::error::Error>> {
        match serde_json::from_slice(input)? {
            Command::Reset {
                free,
                starts,
                headings,
                forbidden,
            } => {
                self.world = None;
                self.actor = None;
                let mut world = World::reset(free, starts, headings)?;
                world.restrict(forbidden)?;
                let frame = world.initial();
                self.world = Some(world);
                Ok(Reply::Frame(frame))
            }
            Command::Step { actions } => {
                let world = self.world.as_mut().ok_or("reset required before step")?;
                Ok(Reply::Frame(world.step(&actions, &self.profiles)?))
            }
            Command::Prepare { free, goal } => {
                self.actor = None;
                self.actor = Some(Actor::prepare(free, goal)?);
                Ok(Reply::Prepared { prepared: true })
            }
            Command::Observe(input) => {
                let actor = self.actor.as_mut().ok_or("prepare required before observe")?;
                Ok(Reply::State { state: actor.observe(input)? })
            }
            Command::Decide(input) => {
                let actor = self.actor.as_mut().ok_or("prepare required before decide")?;
                let policy = self.policy.as_ref().ok_or("load required before decide")?;
                Ok(Reply::Decision(policy.decide(actor, input)?))
            }
            Command::Load { directory } => {
                self.policy = None;
                self.policy = Some(Policy::load(&directory)?);
                Ok(Reply::Loaded { loaded: true })
            }
            Command::Scores { state } => {
                let policy = self.policy.as_ref().ok_or("load required before scores")?;
                let (scores, source) = policy.lookup(state)?;
                Ok(Reply::Scores { scores, source })
            }
        }
    }
}

fn main() -> io::Result<()> {
    let mut lab = Lab {
        profiles: Profiles::new().map_err(io::Error::other)?,
        world: None,
        actor: None,
        policy: None,
    };
    let mut input = io::stdin().lock();
    let mut output = io::stdout().lock();
    let mut line = Vec::new();
    loop {
        line.clear();
        let size = input.by_ref().take(LINE_LIMIT + 1).read_until(b'\n', &mut line)?;
        if size == 0 {
            return Ok(());
        }
        let reply = if size as u64 > LINE_LIMIT {
            if !line.ends_with(b"\n") {
                input.skip_until(b'\n')?;
            }
            Reply::Error { error: "request exceeds 16 MiB".into() }
        } else {
            lab.handle(&line).unwrap_or_else(|e| Reply::Error { error: e.to_string() })
        };
        if matches!(reply, Reply::Error { .. }) {
            // A bad reset or failed reload must not leave a stale trial usable.
            lab.world = None;
            lab.actor = None;
            lab.policy = None;
        }
        serde_json::to_writer(&mut output, &reply)?;
        output.write_all(b"\n")?;
        output.flush()?;
    }
}
