//! Rectangular material frames only, from the public Nastran CORD2R entry definition.
//! A is the origin, B lies on +Z, and C lies in the XZ half-plane containing +X.
//! GRID and load coordinates deliberately do not use these frames.

use super::{BTreeMap, BTreeSet, Entry, Result, check_work, cross, dot, error, insert_once, sub};

/// Roundoff allowance for cross products of unit vectors, not a length tolerance.
const AXIS_ROUNDOFF: f64 = 64.0 * f64::EPSILON; // unit-factors: dimensionless floating-point roundoff

#[derive(Clone, Copy)]
struct Frame {
    /// Lengths in the deck's consistent units; never mixed with SI grid positions.
    origin: [f64; 3],
    /// Dimensionless orthonormal basis vectors in the basic system.
    axes: [[f64; 3]; 3],
}

impl Frame {
    const BASIC: Self = Self { origin: [0.0; 3], axes: [[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]] };

    fn vector(self, v: [f64; 3]) -> [f64; 3] {
        std::array::from_fn(|i| self.axes[0][i] * v[0] + self.axes[1][i] * v[1] + self.axes[2][i] * v[2])
    }

    fn child(self, points: [[f64; 3]; 3], cid: u32, line: usize) -> Result<Self> {
        let [a, b, c] = points;
        let degenerate = || error(line, format!("CORD2R {cid}: degenerate or non-finite defining points A, B, C"));
        // Form the basis before translating: a large origin must not change a direction.
        // All differences are deck lengths; normalization removes their common unit factor.
        let z = normalized(sub(b, a)).ok_or_else(degenerate)?;
        let ac = normalized(sub(c, a)).ok_or_else(degenerate)?;
        let y = cross(z, ac);
        if dot(y, y).sqrt() <= AXIS_ROUNDOFF {
            return Err(degenerate());
        }
        let y = normalized(y).ok_or_else(degenerate)?;
        let x = cross(y, z);
        let axes = [x, y, z].map(|v| self.vector(v));
        let displacement = self.vector(a);
        let origin = std::array::from_fn(|i| self.origin[i] + displacement[i]);
        if !origin.iter().chain(axes.iter().flatten()).all(|v| v.is_finite()) {
            return Err(degenerate());
        }
        Ok(Self { origin, axes })
    }
}

/// Normalize without squaring a deck length (which could overflow or underflow).
fn normalized(v: [f64; 3]) -> Option<[f64; 3]> {
    let scale = v.iter().map(|c| c.abs()).fold(0.0, f64::max);
    if scale == 0.0 || !v.iter().all(|c| c.is_finite()) {
        return None;
    }
    let scaled = v.map(|c| c / scale);
    let norm = dot(scaled, scaled).sqrt();
    Some(scaled.map(|c| c / norm))
}

enum Definition {
    Rectangular { rid: u32, points: [[f64; 3]; 3], line: usize },
    Unsupported { name: String, line: usize },
}

#[derive(Default)]
pub(super) struct Coordinates {
    definitions: BTreeMap<u32, Definition>,
    frames: BTreeMap<u32, Frame>,
}

impl Coordinates {
    pub(super) fn insert(&mut self, e: &Entry) -> Result<()> {
        let cid = e.id(0, "CID")?;
        let definition = if e.name == "CORD2R" {
            let rid = match e.int(1, "RID")? {
                None | Some(0) => 0,
                Some(v) => u32::try_from(v).ok().filter(|&v| v <= super::MAX_LABEL).ok_or_else(|| e.fail("RID is not a coordinate id"))?,
            };
            let mut points = [[0.0; 3]; 3];
            for (i, point) in points.iter_mut().enumerate() {
                for (j, coordinate) in point.iter_mut().enumerate() {
                    *coordinate = e.real_req(2 + 3 * i + j, "defining point coordinate")?;
                }
            }
            Definition::Rectangular { rid, points, line: e.line }
        } else {
            Definition::Unsupported { name: e.name.clone(), line: e.line }
        };
        insert_once(&mut self.definitions, cid, definition, e, "coordinate system")?;
        // CORD1 entries can define a second frame in the same entry. Neither is supported,
        // but both IDs must remain unavailable to a conflicting CORD2R definition.
        if matches!(e.name.as_str(), "CORD1R" | "CORD1C" | "CORD1S")
            && let Some(cid) = e.opt_id(4, "second CID")?
        {
            let definition = Definition::Unsupported { name: e.name.clone(), line: e.line };
            insert_once(&mut self.definitions, cid, definition, e, "coordinate system")?;
        }
        Ok(())
    }

    /// Resolve each single-parent RID chain iteratively and cache it. Forward references work;
    /// work and storage are bounded by the number of entries, without recursion or stack growth.
    pub(super) fn resolve(&mut self) -> Result<()> {
        self.frames.insert(0, Frame::BASIC);
        for (index, (&start, definition)) in self.definitions.iter().enumerate() {
            check_work(index)?;
            if !matches!(definition, Definition::Rectangular { .. }) || self.frames.contains_key(&start) {
                continue;
            }
            let mut path: Vec<(u32, usize)> = Vec::new();
            let mut active = BTreeSet::new();
            let mut current = start;
            // Each pass caches the whole path, so no resolved chain is traversed twice.
            for depth in 0..=self.definitions.len() {
                check_work(depth)?;
                if self.frames.contains_key(&current) {
                    break;
                }
                let line = match self.definitions.get(&current) {
                    Some(Definition::Rectangular { line, .. }) | Some(Definition::Unsupported { line, .. }) => *line,
                    None => return Err(error(path.last().map_or(1, |&(_, line)| line), format!("CORD2R RID {current} is not defined"))),
                };
                if !active.insert(current) {
                    return Err(error(line, format!("CORD2R {current}: cyclic RID chain")));
                }
                match self.definitions.get(&current) {
                    Some(Definition::Rectangular { rid, .. }) => {
                        path.push((current, line));
                        current = *rid;
                    }
                    Some(Definition::Unsupported { name, .. }) => {
                        return Err(error(
                            line,
                            format!("coordinate system {current}: {name} is not supported as a CORD2R RID (rectangular CORD2R only)"),
                        ));
                    }
                    None => return Err(error(line, format!("CORD2R RID {current} is not defined"))),
                }
            }
            if !self.frames.contains_key(&current) {
                return Err(error(path.last().map_or(1, |&(_, line)| line), "CORD2R: cyclic RID chain"));
            }
            for (index, (cid, line)) in path.into_iter().rev().enumerate() {
                check_work(index)?;
                if let Some(Definition::Rectangular { rid, points, .. }) = self.definitions.get(&cid) {
                    let parent = self.frames.get(rid).ok_or_else(|| error(line, format!("CORD2R RID {rid} is not resolved")))?;
                    let frame = parent.child(*points, cid, line)?;
                    self.frames.insert(cid, frame);
                }
            }
        }
        Ok(())
    }

    pub(super) fn x_axis(&self, cid: u32, line: usize) -> Result<[f64; 3]> {
        if let Some(frame) = self.frames.get(&cid) {
            return Ok(frame.axes[0]);
        }
        match self.definitions.get(&cid) {
            Some(Definition::Unsupported { name, .. }) => {
                Err(error(line, format!("material coordinate system MCID {cid}: {name} is not supported (rectangular CORD2R only)")))
            }
            _ => Err(error(line, format!("material coordinate system MCID {cid} is not defined"))),
        }
    }
}

/// The referenced frame's X axis projected onto this shell. The returned direction is
/// dimensionless and does not carry either the section's common angle or any ply angle.
pub(super) fn projected_axis(b: &super::Bulk, cid: u32, corners: &[[f64; 3]], eid: u32, line: usize) -> Result<([f64; 3], [f64; 3])> {
    let x = b.coordinates.x_axis(cid, line)?;
    let normal = match corners {
        [a, b, c] => cross(sub(*b, *a), sub(*c, *a)),
        [a, b, c, d] => cross(sub(*c, *a), sub(*d, *b)),
        _ => return Err(error(line, format!("element {eid}: degenerate (no shell normal)"))),
    };
    let n = normalized(normal).ok_or_else(|| error(line, format!("element {eid}: degenerate (no shell normal)")))?;
    let projected = sub(x, n.map(|c| c * dot(x, n)));
    if dot(projected, projected).sqrt() <= AXIS_ROUNDOFF {
        return Err(error(line, format!("element {eid}: MCID {cid} X axis is parallel to the shell normal (no material direction)")));
    }
    let direction =
        normalized(projected).ok_or_else(|| error(line, format!("element {eid}: MCID {cid} has no finite projected material direction")))?;
    Ok((direction, n))
}
