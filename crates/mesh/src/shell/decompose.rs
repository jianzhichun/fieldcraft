//! Layouts of a plate meshed on its own: its boundary laid out as a planar arrangement with cut
//! lines, so each piece is meshed with a structured scheme where one fits.
//!
//! Three ways of cutting, compared by the mesh they give (see [`super::standalone`]):
//! - **Medial-axis cuts** ([`crate::hex::decompose`]: holes split apart, O-grids round one hole,
//!   cuts from concave corners, quality-scored, kept only when they do no harm; Tam and Armstrong,
//!   Advances in Engineering Software 13(5–6):313–324, 1991).
//! - **Edge extensions**: every straight edge that ends at a corner of a hole, or at a concave
//!   corner of the outline, is extended across the plate until it meets the boundary — the split
//!   lines an analyst draws round a rectangular opening, which leave rectangular pieces to map
//!   (submapping's corner classification, Whiteley, White, Benzley, Blacker, Engineering with
//!   Computers 12:144–154, 1996).
//! - **Rings** round round holes ([`ring_cuts`]): a circle one element out from each, so the hole
//!   is ringed by an O-grid layer of quadrilaterals; the edge extensions then stop at the rings.
//!
//! The cuts exist only inside the mesher. A plate's boundary curves belong to it alone, so a cut
//! may end on one without another plate having to divide it alike.

use crate::Error;
use crate::hex::arrangement::{self, Arrangement};
use crate::hex::decompose;
use crate::quad::QuadOptions;
use crate::size::SizeField;

type Q = [f64; 2];

/// Turns sharper than this (radians) are corners whose edges are extended: the corner angle of
/// the plate complex's curves.
const CORNER: f64 = std::f64::consts::PI / 6.0;
/// Points of a layout this close, relative to the plate's smallest curve (or its extent), are one.
const SNAP: f64 = 1e-9; // unit-factors: relative to the plate's smallest curve
/// Two curves with the same ends this close, relative to the smallest curve, are one.
const COINCIDE: f64 = 1e-7;
/// A cut already made covers a new one whose middle lies this many snaps from it.
const ALONG: f64 = 1e3; // unit-factors: a multiple of the snapping distance
/// A ray and a segment are parallel below this sine; a crossing this close to a segment's end is on it.
const PARALLEL: f64 = 1e-12; // unit-factors: a sine, and a fraction of the segment

/// A plate laid out in pieces.
#[derive(Debug, Clone)]
pub(crate) struct PlateBlocks {
    pub arr: Arrangement,
    /// Per arrangement curve: the plate's boundary polyline it lies on (index into the list the
    /// layout was made from), or [`decompose::CUT`].
    pub origin: Vec<usize>,
    pub used: Vec<bool>,
}

/// Snapping and coincidence of a layout: 1e-9 and 1e-7 of the plate's smallest curve, so a
/// straight boundary's own chain stays one curve and a curved chain still splits at its corners.
fn tolerances(boundary: &[Vec<Q>]) -> (f64, f64) {
    let small = boundary.iter().map(|c| c.windows(2).map(|w| dist(w[0], w[1])).sum::<f64>()).fold(f64::INFINITY, f64::min);
    let scale = if small.is_finite() && small > 0.0 { small } else { 1.0 };
    (SNAP * scale, COINCIDE * scale)
}

fn dist(a: Q, b: Q) -> f64 {
    libm::hypot(b[0] - a[0], b[1] - a[1])
}

/// The plate's loops (outer first, each a list of curve polylines in its plane) laid out with
/// `cuts`; the regions inside the outer loop and outside every hole are the plate's.
pub(crate) fn layout(loops: &[Vec<Vec<Q>>], cuts: Vec<Vec<Q>>) -> Result<PlateBlocks, Error> {
    let boundary: Vec<Vec<Q>> = loops.iter().flatten().cloned().collect();
    let boundary = boundary.as_slice();
    let polygons: Vec<Vec<Q>> = loops.iter().map(|lp| lp.iter().flat_map(|c| c.iter().take(c.len().saturating_sub(1)).copied()).collect()).collect();
    let mut polylines: Vec<(Vec<Q>, usize)> = boundary.iter().enumerate().map(|(c, p)| (p.clone(), c)).collect();
    let mut ends: Vec<Q> = Vec::new();
    for pts in boundary {
        for p in [pts.first(), pts.last()].into_iter().flatten() {
            if !ends.contains(p) {
                ends.push(*p);
            }
        }
    }
    polylines.extend(cuts.into_iter().map(|c| (c, decompose::CUT)));
    let (snap, coincide) = tolerances(boundary);
    let arr = arrangement::build(&ends, &polylines, snap, coincide)?;
    let origin = arr.curves.iter().map(|c| c.tags.iter().copied().find(|&t| t != decompose::CUT).unwrap_or(decompose::CUT)).collect();
    let mut used = Vec::with_capacity(arr.regions.len());
    for region in &arr.regions {
        let q = crate::hex::layered::interior_point(&arr, region)?;
        let mut it = polygons.iter();
        used.push(it.next().is_some_and(|outer| crossing(outer, q)) && !it.any(|h| crossing(h, q)));
    }
    Ok(PlateBlocks { arr, origin, used })
}

/// The medial-axis cuts of a plate (none when no cut helps); `locked[i]`: no cut ends inside
/// boundary polyline `i` of the loops in order (a seeded one).
pub(crate) fn medial_cuts(loops: &[Vec<Vec<Q>>], locked: &[bool], field: &dyn SizeField, quad: &QuadOptions) -> Result<Vec<Vec<Q>>, Error> {
    let whole = layout(loops, Vec::new())?;
    let locked: Vec<bool> = whole.origin.iter().map(|&o| locked.get(o).copied().unwrap_or(false)).collect();
    let boundary: Vec<Vec<Q>> = loops.iter().flatten().cloned().collect();
    let (snap, _) = tolerances(&boundary);
    decompose::cuts(&whole.arr, &whole.used, &locked, &decompose::Settings { field, tol: snap, chord: 0.0, opts: quad })
}

/// The edge-extension cuts of a plate whose loops (outer first) are given as polylines of curves.
/// The rays also stop at `obstacles` (other cuts, such as rings round holes).
pub(crate) fn extension_cuts(loops: &[Vec<Vec<Q>>], obstacles: &[Vec<Q>]) -> Vec<Vec<Q>> {
    // Every boundary segment, for the rays to stop at.
    let segments: Vec<(Q, Q)> =
        loops.iter().flatten().chain(obstacles).flat_map(|c| c.windows(2).map(|w| (w[0], w[1])).collect::<Vec<_>>()).collect();
    let polygons: Vec<Vec<Q>> = loops.iter().map(|lp| lp.iter().flat_map(|c| c.iter().take(c.len().saturating_sub(1)).copied()).collect()).collect();
    let size = polygons.iter().flatten().fold(0.0f64, |m, p| m.max(p[0].abs()).max(p[1].abs())).max(1.0);
    let eps = SNAP * size;
    let inside = |q: Q| -> bool {
        let mut it = polygons.iter();
        it.next().is_some_and(|outer| crossing(outer, q)) && !it.any(|h| crossing(h, q))
    };
    let mut out: Vec<Vec<Q>> = Vec::new();
    for (l, lp) in loops.iter().enumerate() {
        let ccw = signed_area(polygons.get(l).map(Vec::as_slice).unwrap_or(&[])) > 0.0;
        let n = lp.len();
        for k in 0..n {
            let (Some(cur), Some(next)) = (lp.get(k), lp.get((k + 1) % n)) else { continue };
            // The corner where curve k ends and curve k + 1 starts.
            let (Some(&a), Some(&corner), Some(&b)) = (cur.get(cur.len().saturating_sub(2)), cur.last(), next.get(1)) else { continue };
            let (d_in, d_out) = ([corner[0] - a[0], corner[1] - a[1]], [b[0] - corner[0], b[1] - corner[1]]);
            let turn = crate::vec3::atan2(d_in[0] * d_out[1] - d_in[1] * d_out[0], d_in[0] * d_out[0] + d_in[1] * d_out[1]);
            if turn.abs() <= CORNER {
                continue;
            }
            // The outline: concave corners only (a turn against its orientation); holes: every
            // corner.
            if l == 0 && ((turn > 0.0) == ccw) {
                continue;
            }
            // The straight edges at the corner, extended beyond it.
            for (dir, straight) in [(d_in, straight_end(cur, false)), ([-d_out[0], -d_out[1]], straight_end(next, true))] {
                if !straight {
                    continue;
                }
                let Some(hit) = ray(corner, dir, &segments, eps) else { continue };
                let mid = [0.5 * (corner[0] + hit[0]), 0.5 * (corner[1] + hit[1])];
                if dist(corner, hit) <= eps || !inside(mid) {
                    continue;
                }
                // Not along a cut already made.
                if out.iter().any(|c| matches!(c.as_slice(), [p, q] if on_segment(mid, *p, *q, ALONG * eps))) {
                    continue;
                }
                out.push(vec![corner, hit]);
            }
        }
    }
    out
}

/// Whether the last (`at_start` false) or first segment of a curve is part of a straight run: the
/// curve is one segment, or its end segment is collinear with its neighbour.
fn straight_end(curve: &[Q], at_start: bool) -> bool {
    if curve.len() == 2 {
        return true;
    }
    let pts: Vec<Q> = if at_start { curve.iter().take(3).copied().collect() } else { curve.iter().rev().take(3).copied().collect() };
    let [a, b, c] = match pts.as_slice() {
        [a, b, c] => [*a, *b, *c],
        _ => return false,
    };
    let cr = (b[0] - a[0]) * (c[1] - b[1]) - (b[1] - a[1]) * (c[0] - b[0]);
    cr.abs() <= SNAP * dist(a, b) * dist(b, c)
}

/// The nearest point where the ray from `p` along `d` meets a segment (beyond `eps`).
fn ray(p: Q, d: Q, segments: &[(Q, Q)], eps: f64) -> Option<Q> {
    let len = libm::hypot(d[0], d[1]);
    if !(len > 0.0) {
        return None;
    }
    let d = [d[0] / len, d[1] / len];
    let mut best: Option<f64> = None;
    for &(a, b) in segments {
        let e = [b[0] - a[0], b[1] - a[1]];
        let den = d[0] * e[1] - d[1] * e[0];
        if den.abs() <= PARALLEL * libm::hypot(e[0], e[1]) {
            continue;
        }
        let w = [a[0] - p[0], a[1] - p[1]];
        let t = (w[0] * e[1] - w[1] * e[0]) / den;
        let s = (w[0] * d[1] - w[1] * d[0]) / den;
        if t > eps && (-PARALLEL..=1.0 + PARALLEL).contains(&s) && best.is_none_or(|b| t < b) {
            best = Some(t);
        }
    }
    best.map(|t| [p[0] + t * d[0], p[1] + t * d[1]])
}

fn on_segment(q: Q, a: Q, b: Q, tol: f64) -> bool {
    let (dx, dy) = (b[0] - a[0], b[1] - a[1]);
    let l2 = dx * dx + dy * dy;
    let t = if l2 > 0.0 { (((q[0] - a[0]) * dx + (q[1] - a[1]) * dy) / l2).clamp(0.0, 1.0) } else { 0.0 };
    libm::hypot(q[0] - a[0] - t * dx, q[1] - a[1] - t * dy) <= tol
}

fn signed_area(p: &[Q]) -> f64 {
    let n = p.len();
    0.5 * (0..n).map(|k| p[k][0] * p[(k + 1) % n][1] - p[(k + 1) % n][0] * p[k][1]).sum::<f64>()
}

/// Whether `q` is inside the polygon (crossing number; a layout choice, never a validity decision).
fn crossing(poly: &[Q], q: Q) -> bool {
    let mut inside = false;
    let n = poly.len();
    for i in 0..n {
        let (a, b) = (poly[i], poly[(i + 1) % n]);
        if (a[1] > q[1]) != (b[1] > q[1]) {
            let x = a[0] + (q[1] - a[1]) / (b[1] - a[1]) * (b[0] - a[0]);
            if q[0] < x {
                inside = !inside;
            }
        }
    }
    inside
}

/// Whether arrangement curve `c` is a cut.
pub(crate) fn is_cut(blocks: &PlateBlocks, c: usize) -> bool {
    blocks.origin.get(c).copied() == Some(decompose::CUT)
}

/// The polyline of arrangement curve `c` in the plate's plane.
pub(crate) fn curve_polyline(blocks: &PlateBlocks, c: usize) -> Vec<Q> {
    blocks.arr.curves.get(c).map(|cv| cv.points.iter().map(|&p| blocks.arr.points.get(p).copied().unwrap_or_default()).collect()).unwrap_or_default()
}

/// Rings round the plate's round holes: for each hole that is one smooth closed curve, a circle
/// about its centre one element (the size at its rim) wider, when it clears the rest of the
/// boundary by half an element. The ring between them is an annulus (an O-grid of quadrilaterals
/// whose radial lines join the hole's nodes to the circle's), the drawing of washer layers round
/// fastener holes. Returns the circles (closed polylines) and, per loop, whether it got one.
pub(crate) fn ring_cuts(loops: &[Vec<Vec<Q>>], field: &dyn SizeField) -> (Vec<Vec<Q>>, Vec<bool>) {
    let segments: Vec<(Q, Q)> = loops.iter().flatten().flat_map(|c| c.windows(2).map(|w| (w[0], w[1])).collect::<Vec<_>>()).collect();
    let mut out = Vec::new();
    let mut ringed = vec![false; loops.len()];
    for (l, lp) in loops.iter().enumerate().skip(1) {
        let [curve] = lp.as_slice() else { continue };
        if curve.len() < 4 || curve.first() != curve.last() {
            continue;
        }
        let pts = &curve[..curve.len() - 1];
        let n = pts.len() as f64;
        let c = [pts.iter().map(|p| p[0]).sum::<f64>() / n, pts.iter().map(|p| p[1]).sum::<f64>() / n];
        let radii: Vec<f64> = pts.iter().map(|&p| dist(c, p)).collect();
        let r = radii.iter().sum::<f64>() / n;
        // Round: every point within 2% of the mean radius.
        if !(r > 0.0) || radii.iter().any(|&x| (x - r).abs() > 0.02 * r) {
            continue;
        }
        let h = field.size([pts[0][0], pts[0][1], 0.0]);
        if !(h > 0.0 && h.is_finite()) {
            continue;
        }
        let big = r + h;
        // Clear of every other boundary segment by half an element.
        let clear = segments.iter().filter(|(a, b)| !pts.contains(a) || !pts.contains(b)).all(|&(a, b)| segment_distance(c, a, b) > big + 0.5 * h);
        if !clear {
            continue;
        }
        let k = pts.len().max(32);
        let mut circle: Vec<Q> = (0..k)
            .map(|i| {
                let t = 2.0 * std::f64::consts::PI * i as f64 / k as f64;
                [c[0] + big * libm::cos(t), c[1] + big * libm::sin(t)]
            })
            .collect();
        if let Some(&f) = circle.first() {
            circle.push(f);
        }
        out.push(circle);
        if let Some(slot) = ringed.get_mut(l) {
            *slot = true;
        }
    }
    (out, ringed)
}

/// The distance from `p` to segment `ab`.
fn segment_distance(p: Q, a: Q, b: Q) -> f64 {
    let (dx, dy) = (b[0] - a[0], b[1] - a[1]);
    let l2 = dx * dx + dy * dy;
    let t = if l2 > 0.0 { (((p[0] - a[0]) * dx + (p[1] - a[1]) * dy) / l2).clamp(0.0, 1.0) } else { 0.0 };
    libm::hypot(p[0] - a[0] - t * dx, p[1] - a[1] - t * dy)
}
