//! Plates cut along the extensions of their openings' edges before they are joined: the split
//! lines an analyst draws round a door or a window so the panel meshes in rectangular blocks
//! ([`super::decompose::extension_cuts`]). Each piece is an outline of its own (named `name#k`), so
//! the pieces share the cut lines as curves, and where a cut ends on an edge another plate shares
//! the end point splits that edge for both (the complex imprints every vertex on the edges it lies
//! on). A cut layout that would leave a piece smaller than half an element square, or a cut
//! shorter than half an element, is not used.

use super::decompose::{extension_cuts, layout};
use super::plates::Outline;
use crate::hex::layered::Frame;
use crate::vec3::{P, add, cross, dot, norm, scale, sub};

type Q = [f64; 2];

/// The tolerance a piece is checked with, relative to its plate's extent.
const PIECE_TOLERANCE: f64 = 1e-6; // unit-factors: relative to the plate's extent
/// A turn smaller than this sine is straight on.
const STRAIGHT: f64 = 1e-9; // unit-factors: a sine

/// `outlines` with each plate cut along its openings' edge extensions, at element size `h`.
pub fn split_on_extensions(outlines: &[Outline], h: f64) -> Vec<Outline> {
    let mut out = Vec::with_capacity(outlines.len());
    for o in outlines {
        match split_one(o, h) {
            Some(pieces) => out.extend(pieces),
            None => out.push(o.clone()),
        }
    }
    out
}

fn split_one(o: &Outline, h: f64) -> Option<Vec<Outline>> {
    if o.cylinder.is_some() || (o.loops.len() < 2 && !has_concave_corner(o)) {
        return None;
    }
    let (c, n) = plane(o)?;
    let frame = Frame::translate(c, n)?;
    let to2 = |p: P| frame.coords(p).0;
    let to3 = |q: Q| frame.point(q, 0.0);
    // Each loop as one closed polyline of straight segments (one curve per segment, so every
    // vertex is a corner the extensions may start from).
    let loops2: Vec<Vec<Vec<Q>>> = o.loops.iter().map(|lp| (0..lp.len()).map(|k| vec![to2(lp[k]), to2(lp[(k + 1) % lp.len()])]).collect()).collect();
    let cuts: Vec<Vec<Q>> = extension_cuts(&loops2, &[]).into_iter().filter(|c| polyline_length(c) >= 0.5 * h).collect();
    if cuts.is_empty() {
        return None;
    }
    let blocks = layout(&loops2, cuts).ok()?;
    let mut pieces = Vec::new();
    for (r, region) in blocks.arr.regions.iter().enumerate() {
        if !blocks.used.get(r).copied().unwrap_or(false) {
            continue;
        }
        let mut loops3: Vec<Vec<P>> = Vec::with_capacity(region.loops.len());
        for lp in &region.loops {
            let mut pts: Vec<Q> = Vec::new();
            for &(cv, fwd) in lp {
                let mut seg = super::decompose::curve_polyline(&blocks, cv);
                if !fwd {
                    seg.reverse();
                }
                seg.pop();
                pts.extend(seg);
            }
            loops3.push(pts.into_iter().map(to3).collect());
        }
        // The outer loop of each piece runs counterclockwise about the plate's normal.
        if let Some(outer) = loops3.first_mut()
            && signed_area(outer, n) < 0.0
        {
            outer.reverse();
        }
        let a = loops3.first().map_or(0.0, |l| signed_area(l, n).abs()) - loops3.iter().skip(1).map(|l| signed_area(l, n).abs()).sum::<f64>();
        if a < 0.5 * h * h {
            return None;
        }
        pieces.push(loops3);
    }
    if pieces.len() < 2 {
        return None;
    }
    // Every piece must make a plate on its own (no slit, no sliver); else the plate stays whole.
    let extent = o.loops.iter().flatten().fold(0.0f64, |m, p| m.max(norm(sub(*p, c))));
    let tol = PIECE_TOLERANCE * extent.max(1.0);
    if pieces.iter().any(|loops| {
        super::PlateComplex::from_outlines(&[Outline { name: o.name.clone(), loops: loops.clone(), points: Vec::new(), cylinder: None }], tol)
            .is_err()
    }) {
        return None;
    }
    let points = &o.points;
    Some(
        pieces
            .into_iter()
            .enumerate()
            .map(|(k, loops)| {
                let mine: Vec<P> = points.iter().copied().filter(|&p| inside(&loops[0], p, n)).collect();
                Outline { name: format!("{}#{k}", o.name), loops, points: mine, cylinder: None }
            })
            .collect(),
    )
}

fn has_concave_corner(o: &Outline) -> bool {
    let Some((_, n)) = plane(o) else { return false };
    let Some(outer) = o.loops.first() else { return false };
    let m = outer.len();
    (0..m).any(|k| {
        let (a, b, c) = (outer[(k + m - 1) % m], outer[k], outer[(k + 1) % m]);
        dot(cross(sub(b, a), sub(c, b)), n) < -STRAIGHT * norm(sub(b, a)) * norm(sub(c, b))
    })
}

fn polyline_length(c: &[Q]) -> f64 {
    c.windows(2).map(|w| libm::hypot(w[1][0] - w[0][0], w[1][1] - w[0][1])).sum()
}

/// Twice the signed area of a loop about `n` over two.
fn signed_area(lp: &[P], n: P) -> f64 {
    let c = lp.first().copied().unwrap_or_default();
    let mut s = [0.0; 3];
    for k in 0..lp.len() {
        s = add(s, cross(sub(lp[k], c), sub(lp[(k + 1) % lp.len()], c)));
    }
    0.5 * dot(s, n)
}

fn plane(o: &Outline) -> Option<(P, P)> {
    let outer = o.loops.first()?;
    let c = scale(outer.iter().fold([0.0; 3], |s, &p| add(s, p)), 1.0 / outer.len() as f64);
    let mut n = [0.0; 3];
    for k in 0..outer.len() {
        n = add(n, cross(sub(outer[k], c), sub(outer[(k + 1) % outer.len()], c)));
    }
    let l = norm(n);
    (l > 0.0).then(|| (c, scale(n, 1.0 / l)))
}

/// Whether `q` lies inside the loop, seen along `n` (a choice of piece, never a validity decision).
fn inside(lp: &[P], q: P, n: P) -> bool {
    let k = if n[0].abs() < 0.9 { [1.0, 0.0, 0.0] } else { [0.0, 1.0, 0.0] };
    let e1 = {
        let v = cross(n, k);
        scale(v, 1.0 / norm(v))
    };
    let e2 = cross(n, e1);
    let pts: Vec<Q> = lp.iter().map(|&p| [dot(sub(p, q), e1), dot(sub(p, q), e2)]).collect();
    let mut wind = false;
    for i in 0..pts.len() {
        let (a, b) = (pts[i], pts[(i + 1) % pts.len()]);
        if (a[1] > 0.0) != (b[1] > 0.0) && a[0] - a[1] * (b[0] - a[0]) / (b[1] - a[1]) > 0.0 {
            wind = !wind;
        }
    }
    wind
}
