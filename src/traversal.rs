//! Shared edge restrictions. Occupancy and swept motion are checked by each world.
use std::collections::HashSet;

#[derive(Clone, Debug, Default, PartialEq)]
pub struct Traversal(HashSet<[[i64; 2]; 2]>);

impl Traversal {
    pub fn deny<T: Into<i64>>(&mut self, from: [T; 2], to: [T; 2]) -> bool {
        let a = from.map(Into::into);
        let b = to.map(Into::into);
        adjacent(a, b) && self.0.insert([a, b])
    }

    pub fn permits<T: Into<i64>>(&self, from: [T; 2], to: [T; 2]) -> bool {
        let a = from.map(Into::into);
        let b = to.map(Into::into);
        a == b || self.0.is_empty() || (adjacent(a, b) && !self.0.contains(&[a, b]))
    }
}

fn adjacent(a: [i64; 2], b: [i64; 2]) -> bool {
    a[0].abs_diff(b[0]).saturating_add(a[1].abs_diff(b[1])) == 1
}
