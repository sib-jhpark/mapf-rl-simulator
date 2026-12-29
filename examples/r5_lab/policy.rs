//! Onboard R5 research proposals and a table parity probe for Core.
//! No operational package activation and no motion access from this module.
use super::observation::{Actor, Observation};
use serde::{Deserialize, Serialize};
use sha2::{Digest, Sha256};
use std::fs::File;
use std::io::Read;
use std::path::Path;

type Error = Box<dyn std::error::Error>;
const RADICES: [i64; 12] = [9, 9, 4, 10, 10, 10, 10, 3, 5, 2, 16, 3];
const ACTIONS: [&str; 5] = ["WAIT", "NORTH", "EAST", "SOUTH", "WEST"];
const ROW: usize = 28;
const MAX_ROWS: usize = 65_536;

#[derive(Deserialize)]
#[serde(rename_all = "camelCase")]
struct Manifest {
    revision: u8,
    contract: String,
    radices: [i64; 12],
    action_order: [String; 5],
    primary_rows: usize,
    secondary_rows: usize,
    sha256: String,
    metadata: serde_json::Map<String, serde_json::Value>,
}

fn read(path: &Path, limit: usize) -> Result<Vec<u8>, Error> {
    let file = File::open(path)?;
    if !file.metadata()?.is_file() {
        return Err("regular file required".into());
    }
    let mut bytes = Vec::new();
    file.take((limit + 1) as u64).read_to_end(&mut bytes)?;
    if bytes.len() > limit {
        return Err("oversized artifact".into());
    }
    Ok(bytes)
}

fn key(row: &[u8; ROW]) -> i64 {
    i64::from_le_bytes(std::array::from_fn(|i| row[i]))
}

fn scores(row: &[u8; ROW]) -> [f32; 5] {
    std::array::from_fn(|i| f32::from_le_bytes(std::array::from_fn(|j| row[8 + 4 * i + j])))
}

fn validate(rows: &[[u8; ROW]], limit: i64) -> Result<(), Error> {
    let mut previous = -1;
    for row in rows {
        let current = key(row);
        if current <= previous || current >= limit {
            return Err("invalid key range or ordering".into());
        }
        previous = current;
        let ranks = scores(row);
        for rank in ranks {
            if rank != ranks.iter().filter(|&&x| x < rank).count() as f32 {
                return Err("invalid R5 ranks".into());
            }
        }
    }
    Ok(())
}

pub struct Policy {
    data: Vec<u8>,
    split: usize,
    full_r5: bool,
}

#[derive(Serialize)]
pub struct Decision {
    state: [i64; 12],
    scores: [f32; 5],
    source: &'static str,
    action: usize,
}

impl Policy {
    pub fn load(directory: &Path) -> Result<Self, Error> {
        let raw = read(&directory.join("manifest.json"), 4 * 1024 * 1024)?;
        let digest = format!("{:x}\n", Sha256::digest(&raw));
        if read(&directory.join("manifest.sha256"), 65)? != digest.as_bytes() {
            return Err("R5 manifest checksum mismatch".into());
        }
        let manifest: Manifest = serde_json::from_slice(&raw)?;
        if manifest.revision != 5
            || manifest.contract != "5.3.0-draft"
            || manifest.radices != RADICES
            || manifest.action_order != ACTIONS
        {
            return Err("incompatible R5 contract".into());
        }
        let split = manifest.primary_rows;
        if split > MAX_ROWS || manifest.secondary_rows > MAX_ROWS - split {
            return Err("R5 combined row limit exceeded".into());
        }
        let expected = (split + manifest.secondary_rows) * ROW;
        let data = read(&directory.join("policy.bin"), expected)?;
        if data.len() != expected || format!("{:x}", Sha256::digest(&data)) != manifest.sha256 {
            return Err("R5 table size or checksum mismatch".into());
        }
        let (rows, _) = data.as_chunks::<ROW>();
        validate(&rows[..split], RADICES.iter().product())?;
        validate(&rows[split..], RADICES[2..].iter().product())?;
        let full_r5 = manifest.metadata.get("variant").and_then(|v| v.as_str()) == Some("r5");
        Ok(Self { data, split, full_r5 })
    }

    /// Consume one local observation. The caller applies safety independently.
    pub fn decide(&self, actor: &mut Actor, input: Observation) -> Result<Decision, Error> {
        if !self.full_r5 {
            return Err("decide requires the explicit r5 policy variant".into());
        }
        let state = actor.observe(input)?;
        let (scores, source) = self.lookup(state)?;
        // Strictly better ranks win. Equal maxima keep the lowest action index.
        let mut action = 0;
        for i in 1..scores.len() {
            if scores[i] > scores[action] {
                action = i;
            }
        }
        Ok(Decision { state, scores, source, action })
    }

    pub fn lookup(&self, digits: [i64; 12]) -> Result<([f32; 5], &'static str), Error> {
        let mut index = 0;
        for (digit, radix) in digits.into_iter().zip(RADICES) {
            if !(0..radix).contains(&digit) {
                return Err("invalid R5 state digit".into());
            }
            index = index * radix + digit;
        }
        let (rows, _) = self.data.as_chunks::<ROW>();
        let (primary, secondary) = rows.split_at(self.split);
        if let Ok(i) = primary.binary_search_by_key(&index, key) {
            return Ok((scores(&primary[i]), "primary"));
        }
        let projected = index % RADICES[2..].iter().product::<i64>();
        if let Ok(i) = secondary.binary_search_by_key(&projected, key) {
            return Ok((scores(&secondary[i]), "secondary"));
        }
        // Same cold-start ranking as Core. This is still a miss for coverage.
        let preferred: [bool; 4] =
            std::array::from_fn(|i| digits[3 + i] >= 5 && digits[10] & (1 << i) != 0);
        let count = preferred.iter().filter(|&&p| p).count() as f32;
        let mut ranks = [0.; 5];
        ranks[0] = 4. - count;
        for (i, closer) in preferred.into_iter().enumerate() {
            if closer {
                ranks[i + 1] = 5. - count;
            }
        }
        Ok((ranks, "missing"))
    }
}
