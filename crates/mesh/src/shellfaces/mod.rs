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
use crate::vec3::{P, add, cross, dot, norm, scale, sub};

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

/// A circular cylinder a plate may lie on (a bend's midsurface): a point of its axis, the axis's
/// direction and the radius.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Cylinder {
    pub origin: P,
    pub axis: P,
    pub radius: f64,
}

/// A plate's coordinates: its plane's, or its cylinder's unrolled (the arc length `radius · θ` from
/// `e1` toward `e2`, then the distance along `axis` from `origin`). A cylinder is developable, so
/// the planar meshers mesh it unrolled and the nodes go back onto it exactly.
#[derive(Debug, Clone, Copy)]
enum Chart {
    Plane(Frame),
    Cylinder { origin: P, axis: P, e1: P, e2: P, radius: f64 },
}

/// A region of the complex: loops of curve uses on one plane, or on one cylinder.
#[derive(Debug, Clone)]
pub struct Plate {
    /// The plate's name (an outline's name, a face's name).
    pub name: String,
    /// The B-rep face tag (from a surface) or the outline's index.
    pub tag: u32,
    /// A point of its plane and its unit normal (the elements run counterclockwise about it); on a
    /// cylinder, a point of the plate and the normal there.
    pub point: [f64; 3],
    pub normal: [f64; 3],
    /// The outer loop, then the holes: `(curve, forward)` uses, the plate on the left of the
    /// outer loop seen from the normal's side.
    pub loops: Vec<Vec<(usize, bool)>>,
    /// Hard points on its plane, each with its index among all the complex's hard points.
    pub points: Vec<([f64; 3], usize)>,
    chart: Chart,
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
    /// Splits along another plate's foot not made because a piece would be a sliver.
    pub skipped_feet: Vec<SkippedFoot>,
}

/// A plate not split along another plate's foot: a piece would have been narrower than the least
/// width asked for (its area over half its perimeter), so the two meet unjoined there.
#[derive(Debug, Clone, PartialEq)]
pub struct SkippedFoot {
    /// The plate that would have been split and the plate standing on it.
    pub plate: String,
    pub by: String,
    /// The middle of the foot, and the narrower piece's width.
    pub at: [f64; 3],
    pub width: f64,
}

impl Plate {
    fn new(name: String, tag: u32, point: P, normal: P, loops: Vec<Vec<(usize, bool)>>) -> Option<Plate> {
        let frame = Frame::translate(point, normal)?;
        Some(Plate { name, tag, point, normal, loops, points: Vec::new(), chart: Chart::Plane(frame) })
    }

    /// A plate on a cylinder whose outer loop is `outer` (3D points on it): unrolled from the
    /// middle of the loop's angular span (which must be less than a whole turn), the arc length
    /// running so the loop is counterclockwise; the normal points outward from the axis when the
    /// loop runs counterclockwise about it seen from outside, inward otherwise.
    fn on_cylinder(name: String, tag: u32, c: Cylinder, outer: &[P], loops: Vec<Vec<(usize, bool)>>) -> Option<Plate> {
        let l = norm(c.axis);
        if !(l > 0.0 && c.radius > 0.0 && c.radius.is_finite()) {
            return None;
        }
        let axis = scale(c.axis, 1.0 / l);
        let radial = |p: P| {
            let d = sub(p, c.origin);
            let r = sub(d, scale(axis, dot(d, axis)));
            let n = norm(r);
            (n > 0.0).then(|| scale(r, 1.0 / n))
        };
        let mean = outer.iter().filter_map(|&p| radial(p)).fold([0.0; 3], add);
        let m = norm(mean);
        if !(m > TURN_SPREAD * outer.len() as f64) {
            return None; // the loop wraps (nearly) all round
        }
        let e1 = scale(mean, 1.0 / m);
        let mut chart = Chart::Cylinder { origin: c.origin, axis, e1, e2: cross(axis, e1), radius: c.radius };
        let mut plate = Plate { name, tag, point: c.origin, normal: e1, loops, points: Vec::new(), chart };
        let q: Vec<[f64; 2]> = outer.iter().map(|&p| plate.coords(p)).collect();
        // No point may be more than half a turn from e1 (a span under a whole turn).
        if q.iter().any(|x| x[0].abs() >= (std::f64::consts::PI - TURN_MARGIN) * c.radius) {
            return None;
        }
        let area: f64 = (0..q.len()).map(|i| q[i][0] * q[(i + 1) % q.len()][1] - q[(i + 1) % q.len()][0] * q[i][1]).sum();
        if area < 0.0 {
            chart = Chart::Cylinder { origin: c.origin, axis, e1, e2: scale(cross(axis, e1), -1.0), radius: c.radius };
            plate.chart = chart;
        }
        let n = q.len().max(1) as f64;
        let centre = q.iter().fold([0.0; 2], |s, x| [s[0] + x[0] / n, s[1] + x[1] / n]);
        plate.point = plate.point_at(centre);
        plate.normal = plate.normal_at(centre);
        Some(plate)
    }

    /// Plane (or unrolled cylinder) coordinates of a point.
    pub(crate) fn coords(&self, p: P) -> [f64; 2] {
        match self.chart {
            Chart::Plane(frame) => frame.coords(p).0,
            Chart::Cylinder { origin, axis, e1, e2, radius } => {
                let d = sub(p, origin);
                let a = dot(d, axis);
                [radius * libm::atan2(dot(d, e2), dot(d, e1)), a]
            }
        }
    }

    /// The point of the plane (or cylinder) at coordinates `q`.
    pub(crate) fn point_at(&self, q: [f64; 2]) -> P {
        match self.chart {
            Chart::Plane(frame) => frame.point(q, 0.0),
            Chart::Cylinder { origin, axis, e1, e2, radius } => {
                let t = q[0] / radius;
                add(add(origin, scale(axis, q[1])), scale(add(scale(e1, libm::cos(t)), scale(e2, libm::sin(t))), radius))
            }
        }
    }

    /// The unit normal at coordinates `q` (the elements run counterclockwise about it).
    pub(crate) fn normal_at(&self, q: [f64; 2]) -> P {
        match self.chart {
            Chart::Plane(_) => self.normal,
            Chart::Cylinder { axis, e1, e2, radius, .. } => {
                let t = q[0] / radius;
                // ∂/∂s × ∂/∂a: the tangent turning from e1 toward e2, crossed with the axis.
                cross(add(scale(e1, -libm::sin(t)), scale(e2, libm::cos(t))), axis)
            }
        }
    }

    /// How far a point lies off the plate's plane (or cylinder).
    pub(crate) fn off_surface(&self, p: P) -> f64 {
        match self.chart {
            Chart::Plane(_) => dot(sub(p, self.point), self.normal).abs(),
            Chart::Cylinder { origin, axis, radius, .. } => {
                let d = sub(p, origin);
                (norm(sub(d, scale(axis, dot(d, axis)))) - radius).abs()
            }
        }
    }

    /// The point of the plate's plane (or cylinder) nearest `p` (radially, on a cylinder).
    pub(crate) fn onto(&self, p: P) -> P {
        self.point_at(self.coords(p))
    }

    /// Whether it lies on a cylinder.
    pub fn curved(&self) -> bool {
        matches!(self.chart, Chart::Cylinder { .. })
    }
}

/// The signed area of a loop on a cylinder, unrolled right-handedly about its axis (arc length
/// turning counterclockwise seen along the axis, then the distance along it) from the loop's mean
/// direction: positive when the loop runs counterclockwise seen from outside. Zero for a loop that
/// wraps (nearly) all round.
pub(crate) fn unrolled_area(c: &Cylinder, lp: &[P]) -> f64 {
    let q = unrolled(c, lp);
    if q.is_empty() {
        return 0.0;
    }
    0.5 * (0..q.len()).map(|i| q[i][0] * q[(i + 1) % q.len()][1] - q[(i + 1) % q.len()][0] * q[i][1]).sum::<f64>()
}

/// How far round its cylinder a loop reaches: the spread of its unrolled arc lengths (zero for a
/// loop that wraps all round).
pub(crate) fn unrolled_width(c: &Cylinder, lp: &[P]) -> f64 {
    let q = unrolled(c, lp);
    let (lo, hi) = q.iter().fold((f64::INFINITY, f64::NEG_INFINITY), |(l, h), x| (l.min(x[0]), h.max(x[0])));
    if q.is_empty() { 0.0 } else { hi - lo }
}

/// A loop's points unrolled right-handedly about the cylinder's axis from the loop's mean
/// direction (empty when it wraps nearly all round).
fn unrolled(c: &Cylinder, lp: &[P]) -> Vec<[f64; 2]> {
    let l = norm(c.axis);
    if !(l > 0.0) || lp.len() < 3 {
        return Vec::new();
    }
    let axis = scale(c.axis, 1.0 / l);
    let radial = |p: P| {
        let d = sub(p, c.origin);
        let r = sub(d, scale(axis, dot(d, axis)));
        let n = norm(r);
        (n > 0.0).then(|| scale(r, 1.0 / n))
    };
    let mean = lp.iter().filter_map(|&p| radial(p)).fold([0.0; 3], add);
    let m = norm(mean);
    if !(m > TURN_SPREAD * lp.len() as f64) {
        return Vec::new();
    }
    let e1 = scale(mean, 1.0 / m);
    let e2 = cross(axis, e1);
    lp.iter()
        .map(|&p| {
            let d = sub(p, c.origin);
            [c.radius * libm::atan2(dot(d, e2), dot(d, e1)), dot(d, axis)]
        })
        .collect()
}

/// A size field read on a plate: its plane (or unrolled cylinder) coordinates taken to the 3D point.
pub(crate) struct ChartField<'a> {
    pub field: &'a dyn crate::size::SizeField,
    pub plate: &'a Plate,
}

impl crate::size::SizeField for ChartField<'_> {
    fn size(&self, p: [f64; 3]) -> f64 {
        self.field.size(self.plate.point_at([p[0], p[1]]))
    }
}

/// A loop round a cylinder whose radial directions sum to less than this fraction of its point
/// count wraps (nearly) all round it.
const TURN_SPREAD: f64 = 1e-3; // unit-factors: a fraction
/// How close to half a turn either way from the middle of its span a cylinder plate may reach.
const TURN_MARGIN: f64 = 1e-6; // unit-factors: radians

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
