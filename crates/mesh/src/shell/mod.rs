//! Shell meshes of planar plates in any orientation: the surface meshes thin-walled structures
//! are analysed on, quadrilaterals (or triangles) whose nodes are shared wherever plates meet.
//!
//! # Objects
//! - [`PlateComplex`]: plates and the curves they share. A [`Plate`] is a planar region in 3D (an
//!   outer loop and holes) on its own plane; its loops are uses of [`ShellCurve`]s, and a curve two
//!   or more plates use (an L or a T joint) is one curve, so its nodes are made once. A complex
//!   comes from 3D outlines ([`PlateComplex::from_outlines`]: their common edges are found by
//!   position, a point of one plate on another's edge splits that edge there) or from the planar
//!   faces of a closed boundary surface ([`PlateComplex::from_surface`]: the B-rep edges).
//! - [`ShellOptions`]: the element kind, the edge seeds and the limits.
//! - [`ShellMesh`]: nodes in 3D, elements, the plate of each element and the curve of each
//!   element edge on one, so loads and supports on plates and edges find their elements.
//!
//! # Method ([`mesh_plates`])
//! 1. **Division counts together.** Every curve gets a goal, its length in units of the size
//!    field (raised to the floor its curvature needs), and an edge seed on it sets or bounds its
//!    count. The counts are chosen together by interval assignment (Tam and Armstrong, IJNME
//!    36(15):2581–2605, 1993; Mitchell, IJCGA 10(4):399–415, 2000, incremental form 2021,
//!    [`crate::hex`]'s solver) with each plate's scheme constraints, so every plate's mesher
//!    can succeed on nodes it shares: opposite sides equal on a four-sided plate, even loops for
//!    the free all-quad mesher, a multiple of four round a disk.
//! 2. **Curves divided once, in 3D**, by the size field (or the seed's spacing), so every plate on
//!    a curve takes the same nodes and the mesh conforms across joints by construction.
//! 3. **Each plate in its own plane.** The plate's frame (`u × v` its normal) turns its boundary
//!    nodes into plane coordinates; the region scheme of the sweepers' cross-sections meshes it
//!    (mapped, triangle primitive, annulus or disk O-grid, else the free all-quad mesher,
//!    [`crate::quad`]), or the constrained Delaunay triangle mesher for triangles, reading the
//!    size field at the 3D point. Interior nodes go back onto the plane.
//!
//! Elements run counterclockwise about their plate's normal. Every element is checked valid in
//! its plane with exact predicates by the planar meshers; a plate that cannot be meshed is an error
//! that names it.
//!
//! A plate another one stands on (a wall on the middle of a floor) is split along the foot's line
//! so the two join like any T joint ([`feet`]); where that cannot be done (the line would cross a
//! hole) the edge is reported unjoined. Curved faces are skipped.

mod decompose;
mod faces;
mod feet;
pub mod grid_split;
mod mesher;
pub mod midsurface;
pub mod optimize;
mod plates;
mod standalone;

#[cfg(test)]
mod tests;

pub use faces::Skipped;
pub use mesher::{Criteria, Improvement, PlateReport, ShellMesh, ShellOptions, mesh_plates};
pub use plates::{Outline, Unjoined};

use crate::hex::layered::Frame;
use crate::vec3::P;

/// The most points all outlines of one complex may have together.
pub const MAX_OUTLINE_POINTS: usize = 200_000;
/// The most plates of one complex.
pub const MAX_PLATES: usize = 100_000;

/// How far apart an edge seed's polyline and a curve of the same edge from a surface tessellated
/// within `chord` may lie (both are tessellations of it), for a part of bounding-box `diagonal`:
/// what the hex meshers allow.
pub fn seed_tolerance(chord: f64, diagonal: f64) -> f64 {
    4.0 * chord.max(0.0) + 16.0 * crate::hex::RELATIVE_TOLERANCE * diagonal
}

/// A planar region of the complex: loops of curve uses on one plane.
#[derive(Debug, Clone)]
pub struct Plate {
    /// The plate's name (an outline's name, a face's name).
    pub name: String,
    /// The B-rep face tag (from a surface) or the outline's index.
    pub tag: u32,
    /// A point of its plane and its unit normal (the elements run counterclockwise about it).
    pub point: [f64; 3],
    pub normal: [f64; 3],
    /// The outer loop, then the holes: `(curve, forward)` uses, the plate on the left of the
    /// outer loop seen from the normal's side.
    pub loops: Vec<Vec<(usize, bool)>>,
    /// Hard points on its plane, each with its index among all the complex's hard points.
    pub points: Vec<([f64; 3], usize)>,
    frame: Frame,
}

/// A curve one or more plates are bounded by.
#[derive(Debug, Clone)]
pub struct ShellCurve {
    /// The polyline from its start to its end (a closed curve ends where it starts).
    pub points: Vec<[f64; 3]>,
    /// The vertices at its start and end ([`PlateComplex::vertices`]).
    pub ends: [u32; 2],
    /// The plates that use it, in increasing order: one on a free edge, two at a joint, more
    /// where several plates meet along one line.
    pub plates: Vec<usize>,
    /// From a surface: the B-rep face tags on its two sides, plates or not (a free edge of the
    /// complex borders a face left out); empty from outlines.
    pub faces: Vec<u32>,
}

/// Plates and the curves they share.
#[derive(Debug, Clone, Default)]
pub struct PlateComplex {
    pub plates: Vec<Plate>,
    pub curves: Vec<ShellCurve>,
    /// The points where curves end.
    pub vertices: Vec<[f64; 3]>,
}

impl Plate {
    fn new(name: String, tag: u32, point: P, normal: P, loops: Vec<Vec<(usize, bool)>>) -> Option<Plate> {
        let frame = Frame::translate(point, normal)?;
        Some(Plate { name, tag, point, normal, loops, points: Vec::new(), frame })
    }

    /// Plane coordinates of a point.
    pub(crate) fn coords(&self, p: P) -> [f64; 2] {
        self.frame.coords(p).0
    }

    /// The point of the plane at plane coordinates `q`.
    pub(crate) fn point_at(&self, q: [f64; 2]) -> P {
        self.frame.point(q, 0.0)
    }
}

impl ShellCurve {
    /// Whether it ends where it starts.
    pub fn closed(&self) -> bool {
        self.ends[0] == self.ends[1]
    }

    /// The polyline traversed forwards or backwards.
    pub(crate) fn oriented(&self, forward: bool) -> Vec<P> {
        let mut p = self.points.clone();
        if !forward {
            p.reverse();
        }
        p
    }
}
