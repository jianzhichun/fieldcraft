//! Midsurfaces of thin flat parts: each closed part that is a plate of constant thickness (its two
//! largest planar faces parallel, facing apart, close together for their size) becomes a plate on
//! the plane halfway between them, with that thickness. Its outline is the part's section by that
//! plane, so holes, notches and chamfered edges come out as they are cut.
//!
//! Joined parts are joined at their midsurfaces: a midplate's outline point lying within its
//! neighbour's thickness of a neighbouring midplate's plane is moved along its own plane onto that
//! plane (a wall standing on a floor reaches down to the floor's middle; two walls meeting at a
//! corner reach each other's middle), so the plates meet as the plate complex joins them
//! ([`super::PlateComplex::from_outlines`], with a floor split under a wall by [`super::feet`]).
//!
//! The pair of faces is the one with the largest smaller area among planar faces whose outward
//! normals are opposite within a degree and whose separation is at most a quarter of the square root
//! of that area (thin). A part without such a pair is not a plate and is listed, not meshed.

use std::collections::BTreeMap;

use super::plates::Outline;
use crate::hex::Surface;
use crate::hex::brep::Brep;
use crate::surface::BoundarySurface;
use crate::vec3::{P, add, cross, dot, norm, scale, sub};
use crate::{Error, Result};

/// Normals this close (cosine) are opposite: 1°.
const OPPOSITE: f64 = -0.999_847_695_156_391_2;
/// A part is thin when its pair is at most this far apart relative to the square root of the
/// smaller face's area.
const THIN: f64 = 0.25;
/// Outline points this close, relative to the outline's extent, are one after joining.
const SAME_POINT: f64 = 1e-12; // unit-factors: relative to the outline's extent

/// A midsurface plate: its outline, the part's thickness there, and the part's two faces.
#[derive(Debug, Clone, PartialEq)]
pub struct MidPlate {
    pub outline: Outline,
    pub thickness: f64,
    pub faces: [u32; 2],
}

/// Why a part has no midplate.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum NotAPlate {
    /// No two planar faces face apart, parallel and close.
    NoPair,
    /// The section by the midplane has no closed loop.
    NoSection,
}

/// The midplate of one closed part named `name` (`surfaces[tag]`: the analytic surface of face
/// `tag`, if any).
pub fn midplate(surface: &BoundarySurface, surfaces: &[Option<Surface>], name: &str) -> Result<std::result::Result<MidPlate, NotAPlate>> {
    let brep = Brep::new(surface, surfaces)?;
    let planar: Vec<(usize, P, P, f64)> =
        brep.faces.iter().enumerate().filter_map(|(i, f)| f.plane.map(|(p, n)| (i, p, n, f.area))).filter(|x| x.3 > 0.0).collect();
    let mut best: Option<(f64, usize, usize, f64)> = None;
    for (a, &(i, pi, ni, ai)) in planar.iter().enumerate() {
        for &(j, pj, nj, aj) in planar.iter().skip(a + 1) {
            if dot(ni, nj) > OPPOSITE {
                continue;
            }
            let d = dot(sub(pi, pj), ni).abs();
            let area = ai.min(aj);
            if !(d > 0.0) || d > THIN * area.sqrt() {
                continue;
            }
            if best.is_none_or(|b| area > b.0) {
                best = Some((area, i, j, d));
            }
        }
    }
    let Some((_, i, j, d)) = best else { return Ok(Err(NotAPlate::NoPair)) };
    let (Some(fi), Some(fj)) = (brep.faces.get(i), brep.faces.get(j)) else { return Ok(Err(NotAPlate::NoPair)) };
    let (Some((pi, ni)), Some((pj, _))) = (fi.plane, fj.plane) else { return Ok(Err(NotAPlate::NoPair)) };
    // The plane halfway: from face i's plane, inwards (against its outward normal) by half the gap.
    let side = dot(sub(pj, pi), ni);
    let mid = add(pi, scale(ni, 0.5 * side));
    let loops = section(surface.points(), surface.triangles(), mid, ni)?;
    if loops.is_empty() {
        return Ok(Err(NotAPlate::NoSection));
    }
    // The outer loop: the largest; the rest are holes. The outline runs counterclockwise about face
    // i's outward normal, so the plate's normal is that face's.
    let mut loops = loops;
    loops.sort_by(|a, b| area_about(b, ni).abs().total_cmp(&area_about(a, ni).abs()));
    for (k, lp) in loops.iter_mut().enumerate() {
        let a = area_about(lp, ni);
        if (k == 0) != (a > 0.0) {
            lp.reverse();
        }
    }
    let tag = |f: &crate::hex::brep::Face| f.id;
    Ok(Ok(MidPlate {
        outline: Outline { name: name.to_string(), loops, points: Vec::new(), cylinder: None },
        thickness: d,
        faces: [tag(fi), tag(fj)],
    }))
}

/// Twice the signed area of a loop about `n` (positive counterclockwise seen from `n`'s side).
fn area_about(lp: &[P], n: P) -> f64 {
    let c = lp.first().copied().unwrap_or_default();
    let mut s = [0.0; 3];
    for k in 0..lp.len() {
        let (a, b) = (lp[k], lp[(k + 1) % lp.len()]);
        s = add(s, cross(sub(a, c), sub(b, c)));
    }
    dot(s, n)
}

/// The closed loops where the plane through `p` with normal `n` cuts the triangle surface: each
/// triangle with corners on both sides gives a segment between the points where its two crossing
/// edges cross, and segments join where they share an edge. A corner exactly on the plane counts as
/// above it (a symbolic perturbation), so every crossing is on an edge's interior.
pub(crate) fn section(points: &[P], triangles: &[[u32; 3]], p: P, n: P) -> Result<Vec<Vec<P>>> {
    let above = |v: u32| points.get(v as usize).is_some_and(|q| dot(sub(*q, p), n) >= 0.0);
    let at = |a: u32, b: u32| -> P {
        let (qa, qb) = (points.get(a as usize).copied().unwrap_or_default(), points.get(b as usize).copied().unwrap_or_default());
        let (da, db) = (dot(sub(qa, p), n), dot(sub(qb, p), n));
        let t = if da != db { da / (da - db) } else { 0.5 };
        add(qa, scale(sub(qb, qa), t))
    };
    // Each crossing edge (low, high) and the next crossing edge round the loop.
    let mut next: BTreeMap<(u32, u32), (u32, u32)> = BTreeMap::new();
    for t in triangles {
        let crossing: Vec<(u32, u32)> = (0..3).map(|k| (t[k], t[(k + 1) % 3])).filter(|&(a, b)| above(a) != above(b)).collect();
        let [e1, e2] = crossing.as_slice() else { continue };
        // Oriented so the loop runs one way round: from the edge leaving the upper side.
        let (from, to) = if above(e1.0) { (*e2, *e1) } else { (*e1, *e2) };
        let key = |e: (u32, u32)| (e.0.min(e.1), e.0.max(e.1));
        next.insert(key(from), key(to));
    }
    let mut loops = Vec::new();
    let mut seen: BTreeMap<(u32, u32), ()> = BTreeMap::new();
    let limit = next.len() + 1;
    for &start in next.keys() {
        if seen.contains_key(&start) {
            continue;
        }
        let mut lp = Vec::new();
        let mut e = start;
        let mut closed = false;
        for _ in 0..limit {
            seen.insert(e, ());
            lp.push(at(e.0, e.1));
            let Some(&f) = next.get(&e) else { break };
            if f == start {
                closed = true;
                break;
            }
            e = f;
        }
        if closed && lp.len() >= 3 {
            loops.push(lp);
        } else if !closed {
            return Err(Error::Failed("the part's section is not closed (the surface has an opening)".into()));
        }
    }
    Ok(loops)
}

/// Extend midplates to meet, in passes until nothing moves: every outline point of a plate within
/// `reach` times its neighbour's thickness of a neighbour's plane, and near the neighbour's outline,
/// moves along its own plane onto the nearest such plane. A point already on another plate's plane
/// moves only along that plane's line with its own, so a bend's corner reaching a third plate stays
/// on the bend (and a point is never pulled off one plane onto another, pass after pass); a point on
/// two planes stays. Plates parallel to each other do not reach.
pub fn join_midplates(plates: &mut [MidPlate], reach: f64) {
    // A corner point may have to reach two planes (a floor's and a back wall's): a pass each.
    for _ in 0..JOIN_PASSES {
        let before: Vec<MidPlate> = plates.to_vec();
        join_pass(plates, reach);
        if plates.iter().zip(&before).all(|(a, b)| a == b) {
            break;
        }
    }
}

/// The most joining passes: a point meets at most three planes at a corner.
const JOIN_PASSES: usize = 3;

fn join_pass(plates: &mut [MidPlate], reach: f64) {
    let planes: Vec<Option<(P, P)>> = plates.iter().map(|m| plane(&m.outline)).collect();
    let originals: Vec<MidPlate> = plates.to_vec();
    // Whether plate `a` lies on one side of plate `b`'s plane (beyond the reach on neither side
    // but one): a plate that runs through another's plane (a floor under a wall) does not reach it.
    let one_side = |a: usize, b: usize| -> bool {
        let (Some(pa), Some(Some((pb, nb))), Some(tb)) = (originals.get(a), planes.get(b).copied(), originals.get(b).map(|m| m.thickness)) else {
            return false;
        };
        let (mut lo, mut hi) = (f64::INFINITY, f64::NEG_INFINITY);
        for p in pa.outline.loops.iter().flatten() {
            let s = dot(sub(*p, pb), nb);
            lo = lo.min(s);
            hi = hi.max(s);
        }
        let r = if base(&pa.outline.name) == base(&originals.get(b).map(|m| m.outline.name.clone()).unwrap_or_default()) {
            BEND_REACH.max(reach)
        } else {
            reach
        };
        lo > -r * tb || hi < r * tb
    };
    for (a, plate) in plates.iter_mut().enumerate() {
        let Some(Some((_, na))) = planes.get(a).copied() else { continue };
        let own = base(&originals[a].outline.name).to_string();
        for lp in plate.outline.loops.iter_mut() {
            // Each point's move: the plane it reaches and where it lands.
            let mut moves: Vec<Option<(usize, P)>> = Vec::with_capacity(lp.len());
            for v in lp.iter() {
                // The planes the point already lies on (it keeps to them), and the candidates.
                let mut held: Vec<P> = Vec::new();
                let mut candidates: Vec<(f64, usize)> = Vec::new();
                for (b, other) in originals.iter().enumerate() {
                    if b == a || !one_side(a, b) {
                        continue;
                    }
                    let Some(Some((pb, nb))) = planes.get(b).copied() else { continue };
                    if norm(sub(nb, scale(na, dot(nb, na)))) < 0.1 {
                        continue; // nearly parallel
                    }
                    let s = dot(sub(*v, pb), nb);
                    let pad = other.thickness + plate_thickness_of(&originals, a);
                    if s.abs() <= ON_PLANE * other.thickness {
                        // On the plane of a plate it meets (near its outline), not of one far off.
                        if !near_outline(&other.outline, *v, pad) {
                            continue;
                        }
                        if held.iter().all(|h| norm(cross(*h, nb)) > 0.1) {
                            held.push(nb);
                        }
                        continue;
                    }
                    let r = if base(&other.outline.name) == own { BEND_REACH.max(reach) } else { reach };
                    if s.abs() <= r * other.thickness {
                        candidates.push((s.abs(), b));
                    }
                }
                // Along the plate's own plane, or along its line with the one plane it already
                // lies on; on two, the point stays.
                let along = |nb: P| -> Option<P> {
                    match held.as_slice() {
                        [] => {
                            let w = sub(nb, scale(na, dot(nb, na)));
                            Some(scale(w, 1.0 / norm(w)))
                        }
                        [h] => {
                            let d = cross(na, *h);
                            let l = norm(d);
                            (l > 0.1 && (dot(nb, d) / l).abs() > 0.1).then(|| scale(d, 1.0 / l))
                        }
                        _ => None,
                    }
                };
                // The nearest plane first.
                candidates.sort_by(|x, y| x.0.total_cmp(&y.0).then(x.1.cmp(&y.1)));
                let mut chosen = None;
                for &(_, b) in &candidates {
                    let (Some(Some((pb, nb))), Some(other)) = (planes.get(b).copied(), originals.get(b)) else { continue };
                    let Some(w) = along(nb) else { continue };
                    let s = dot(sub(*v, pb), nb);
                    let moved = sub(*v, scale(w, s / dot(nb, w)));
                    // Near the neighbour: within the two thicknesses of its outline's bounding box.
                    if near_outline(&other.outline, moved, other.thickness + plate_thickness_of(&originals, a)) {
                        chosen = Some((b, moved));
                        break;
                    }
                }
                moves.push(chosen);
            }
            // An edge parallel to the plane one of its ends reaches moves whole or not at all: a
            // side panel's back edge, only one end of which is near the back panel, would otherwise
            // slant across the panel (and the back panel's foot would cut a needle off it).
            let n = lp.len();
            loop {
                let mut changed = false;
                for i in 0..n {
                    let Some((b, _)) = moves.get(i).copied().flatten() else { continue };
                    let (Some(Some((pb, nb))), Some(other)) = (planes.get(b).copied(), originals.get(b)) else { continue };
                    let si = dot(sub(lp[i], pb), nb);
                    let stays = [(i + n - 1) % n, (i + 1) % n].into_iter().any(|j| {
                        let sj = dot(sub(lp[j], pb), nb);
                        (si - sj).abs() <= SAME_OFFSET * other.thickness && moves.get(j).copied().flatten().map(|m| m.0) != Some(b)
                    });
                    if stays && let Some(m) = moves.get_mut(i) {
                        *m = None;
                        changed = true;
                    }
                }
                if !changed {
                    break;
                }
            }
            for (v, m) in lp.iter_mut().zip(&moves) {
                if let Some((_, q)) = m {
                    *v = *q;
                }
            }
            // Points moved onto one another are one.
            let size = lp.iter().fold(0.0f64, |m, p| m.max(norm(*p)));
            lp.dedup_by(|p, q| crate::vec3::dist(*p, *q) <= SAME_POINT * size.max(1.0));
            while lp.len() > 1 && lp.first().zip(lp.last()).is_some_and(|(f, l)| crate::vec3::dist(*f, *l) <= SAME_POINT * size.max(1.0)) {
                lp.pop();
            }
            remove_spikes(lp, SAME_POINT * size.max(1.0));
        }
    }
}

/// Drop the tips of zero-width spikes from a closed loop: a point where the loop turns straight back
/// along itself (points moved onto one line fold an edge over), and then any point left on top of
/// its neighbour. `tol` is the distance under which points are one.
pub(crate) fn remove_spikes(lp: &mut Vec<P>, tol: f64) {
    // Each step either moves on or removes a point and steps back once: at most three per point.
    let mut k = 0;
    let mut steps = 3 * lp.len() + 3;
    while lp.len() >= 3 && k < lp.len() && steps > 0 {
        steps -= 1;
        let n = lp.len();
        let (a, b, c) = (lp[(k + n - 1) % n], lp[k], lp[(k + 1) % n]);
        let (u, v) = (sub(b, a), sub(c, b));
        let (lu, lv) = (norm(u), norm(v));
        let folded = lu <= tol || lv <= tol || (dot(u, v) < 0.0 && norm(cross(u, v)) <= SPIKE_SINE * lu * lv);
        if folded {
            lp.remove(k);
            k = k.saturating_sub(1);
        } else {
            k += 1;
        }
    }
}

/// A turn back whose sine is below this is a fold (a spike of no width).
const SPIKE_SINE: f64 = 1e-6; // unit-factors: a sine

/// Two points whose distances from a plane differ by less than this fraction of its plate's
/// thickness are as far from it (the edge between them runs parallel to it).
const SAME_OFFSET: f64 = 0.01;

/// A point within this fraction of a plate's thickness of its plane lies on it.
const ON_PLANE: f64 = 1e-6; // unit-factors: relative to the thickness

/// A flange's part name (before its `#k`).
fn base(name: &str) -> &str {
    name.split('#').next().unwrap_or(name)
}

fn plate_thickness_of(plates: &[MidPlate], a: usize) -> f64 {
    plates.get(a).map_or(0.0, |m| m.thickness)
}

/// Whether `q` is within `pad` of the box round an outline.
fn near_outline(o: &Outline, q: P, pad: f64) -> bool {
    let mut lo = [f64::INFINITY; 3];
    let mut hi = [f64::NEG_INFINITY; 3];
    for p in o.loops.iter().flatten() {
        for i in 0..3 {
            lo[i] = lo[i].min(p[i]);
            hi[i] = hi[i].max(p[i]);
        }
    }
    (0..3).all(|i| q[i] >= lo[i] - pad && q[i] <= hi[i] + pad)
}

/// A point of an outline's plane and its unit normal (Newell's method on the outer loop).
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

/// Clean a midplate's outline for meshing at element size `h`: each loop simplified within
/// `SIMPLIFY · h` (Douglas and Peucker, *Algorithms for the reduction of the number of points required
/// to represent a digitized line or its caricature*, Cartographica 10(2):112–122, 1973), which drops
/// the tessellation's points on straight runs and chamfers far smaller than an element; and holes
/// whose equivalent diameter (of a circle of their area) is below `fill` removed (0 keeps them all).
pub fn clean_midplate(m: &mut MidPlate, h: f64, fill: f64) {
    let tol = SIMPLIFY * h;
    for lp in m.outline.loops.iter_mut() {
        if lp.len() > 3 {
            let simplified = simplify_closed(lp, tol);
            if simplified.len() >= 3 {
                *lp = simplified;
            }
        }
    }
    if fill > 0.0
        && let Some((_, n)) = plane(&m.outline)
    {
        let outer = m.outline.loops.first().cloned();
        let holes: Vec<Vec<P>> =
            m.outline.loops.iter().skip(1).filter(|h| 2.0 * (0.5 * area_about(h, n).abs() / std::f64::consts::PI).sqrt() >= fill).cloned().collect();
        if let Some(outer) = outer {
            m.outline.loops = std::iter::once(outer).chain(holes).collect();
        }
    }
}

/// Simplification tolerance as a fraction of the element size.
const SIMPLIFY: f64 = 0.03;

/// Douglas–Peucker on a closed loop, split at its two points farthest apart (both kept).
fn simplify_closed(lp: &[P], tol: f64) -> Vec<P> {
    let n = lp.len();
    let (mut a, mut b, mut far) = (0usize, 0usize, -1.0);
    let Some(&p0) = lp.first() else { return lp.to_vec() };
    for (k, &p) in lp.iter().enumerate() {
        let d = crate::vec3::dist(p, p0);
        if d > far {
            far = d;
            b = k;
        }
    }
    let pb = lp.get(b).copied().unwrap_or(p0);
    far = -1.0;
    for (k, &p) in lp.iter().enumerate() {
        let d = crate::vec3::dist(p, pb);
        if d > far {
            far = d;
            a = k;
        }
    }
    let (a, b) = (a.min(b), a.max(b));
    if a == b {
        return lp.to_vec();
    }
    let first: Vec<P> = lp.get(a..=b).map(<[P]>::to_vec).unwrap_or_default();
    let mut second: Vec<P> = lp.get(b..).map(<[P]>::to_vec).unwrap_or_default();
    second.extend(lp.get(..=a).unwrap_or(&[]));
    let mut out = douglas_peucker(&first, tol);
    out.pop();
    let mut rest = douglas_peucker(&second, tol);
    rest.pop();
    out.extend(rest);
    if out.len() >= 3 && out.len() <= n { out } else { lp.to_vec() }
}

/// Douglas–Peucker on an open polyline (its ends kept), iterative.
fn douglas_peucker(pts: &[P], tol: f64) -> Vec<P> {
    let n = pts.len();
    if n < 3 {
        return pts.to_vec();
    }
    let mut keep = vec![false; n];
    keep[0] = true;
    keep[n - 1] = true;
    let mut stack = vec![(0usize, n - 1)];
    while let Some((i, j)) = stack.pop() {
        if j <= i + 1 {
            continue;
        }
        let (a, b) = (pts[i], pts[j]);
        let ab = sub(b, a);
        let l2 = dot(ab, ab);
        let mut worst = (0.0, i);
        for (k, &p) in pts.iter().enumerate().take(j).skip(i + 1) {
            let ap = sub(p, a);
            let t = if l2 > 0.0 { (dot(ap, ab) / l2).clamp(0.0, 1.0) } else { 0.0 };
            let d = norm(sub(ap, scale(ab, t)));
            if d > worst.0 {
                worst = (d, k);
            }
        }
        if worst.0 > tol {
            keep[worst.1] = true;
            stack.push((i, worst.1));
            stack.push((worst.1, j));
        }
    }
    pts.iter().zip(&keep).filter(|(_, k)| **k).map(|(p, _)| *p).collect()
}

/// The midplate of a part from its raw face-tagged triangles, without the closed-solid checks of
/// [`crate::surface::BoundarySurface`]: for tessellations that touch or cross themselves somewhere
/// (a fillet's triangles through a neighbour's), which a midsurface does not depend on. Vertices are
/// welded within `weld` (absolute); faces are planar when their vertices lie within `flat` of the
/// plane through their area-weighted normal.
pub fn midplate_lenient(
    positions: &[P],
    triangles: &[[u32; 3]],
    tri_face: &[u32],
    weld: f64,
    flat: f64,
    name: &str,
) -> Result<std::result::Result<MidPlate, NotAPlate>> {
    if tri_face.len() != triangles.len() || triangles.iter().flatten().any(|&v| v as usize >= positions.len()) {
        return Err(Error::Invalid("a face tag per triangle and vertices in range are needed".into()));
    }
    let w = crate::surface::weld::weld(positions, triangles, 0.0, weld)?;
    // Faces: area-weighted normal, a point, the area, and whether flat.
    let mut faces: BTreeMap<u32, (P, P, f64, Vec<u32>)> = BTreeMap::new();
    for (t, tri) in w.triangles.iter().enumerate() {
        let src = w.source_triangle.get(t).copied().unwrap_or(0) as usize;
        let tag = tri_face.get(src).copied().unwrap_or(0);
        let [a, b, c] = tri.map(|v| w.points.get(v as usize).copied().unwrap_or_default());
        let n = cross(sub(b, a), sub(c, a));
        let e = faces.entry(tag).or_insert(([0.0; 3], a, 0.0, Vec::new()));
        e.0 = add(e.0, n);
        e.2 += 0.5 * norm(n);
        e.3.extend(tri);
    }
    let mut planar: Vec<(u32, P, P, f64)> = Vec::new();
    for (&tag, (nsum, p, area, verts)) in &faces {
        let l = norm(*nsum);
        if !(l > 0.0) {
            continue;
        }
        let n = scale(*nsum, 1.0 / l);
        if verts.iter().all(|&v| w.points.get(v as usize).is_some_and(|q| dot(sub(*q, *p), n).abs() <= flat)) {
            planar.push((tag, *p, n, *area));
        }
    }
    let mut best: Option<(f64, usize, usize, f64)> = None;
    for (a, &(_, pi, ni, ai)) in planar.iter().enumerate() {
        for (b, &(_, pj, nj, aj)) in planar.iter().enumerate().skip(a + 1) {
            if dot(ni, nj) > OPPOSITE {
                continue;
            }
            let d = dot(sub(pi, pj), ni).abs();
            let area = ai.min(aj);
            if !(d > 0.0) || d > THIN * area.sqrt() {
                continue;
            }
            if best.is_none_or(|x| area > x.0) {
                best = Some((area, a, b, d));
            }
        }
    }
    let Some((_, i, j, d)) = best else { return Ok(Err(NotAPlate::NoPair)) };
    let (Some(&(ti, pi, ni, _)), Some(&(tj, pj, _, _))) = (planar.get(i), planar.get(j)) else { return Ok(Err(NotAPlate::NoPair)) };
    let mid = add(pi, scale(ni, 0.5 * dot(sub(pj, pi), ni)));
    let Ok(loops) = section(&w.points, &w.triangles, mid, ni) else { return Ok(Err(NotAPlate::NoSection)) };
    if loops.is_empty() {
        return Ok(Err(NotAPlate::NoSection));
    }
    let mut loops = loops;
    loops.sort_by(|a, b| area_about(b, ni).abs().total_cmp(&area_about(a, ni).abs()));
    for (k, lp) in loops.iter_mut().enumerate() {
        let a = area_about(lp, ni);
        if (k == 0) != (a > 0.0) {
            lp.reverse();
        }
    }
    Ok(Ok(MidPlate { outline: Outline { name: name.to_string(), loops, points: Vec::new(), cylinder: None }, thickness: d, faces: [ti, tj] }))
}

/// The midplates of a folded sheet (a channel, an angle, a box of bent flanges): its sheet
/// thickness is the area-weighted commonest gap among planar faces that face apart, parallel and
/// overlapping; every such pair of faces about that far apart (within a fifth) gives a flange's
/// midplate, its outline the larger face's boundary projected onto the plane halfway. Flanges are
/// named `name#0`, `name#1`, … and joined across their bends by [`join_midplates`] with a reach of
/// [`BEND_REACH`] sheet thicknesses. A part with one pair is a flat plate, as [`midplate`] gives it.
pub fn sheet_midplates(surface: &BoundarySurface, surfaces: &[Option<Surface>], name: &str) -> Result<Vec<MidPlate>> {
    let brep = Brep::new(surface, surfaces)?;
    let planar: Vec<(usize, P, P, f64)> =
        brep.faces.iter().enumerate().filter_map(|(i, f)| f.plane.map(|(p, n)| (i, p, n, f.area))).filter(|x| x.3 > 0.0).collect();
    // Candidate pairs: opposite, close for their size, each face's centroid over the other.
    let centroid = |f: usize| -> P {
        let Some(face) = brep.faces.get(f) else { return [0.0; 3] };
        let pts: Vec<P> = face.vertices.iter().map(|&v| brep.point(v)).collect();
        scale(pts.iter().fold([0.0; 3], |s, &p| add(s, p)), 1.0 / pts.len().max(1) as f64)
    };
    let mut pairs: Vec<(usize, usize, f64, f64)> = Vec::new();
    for (a, &(i, pi, ni, ai)) in planar.iter().enumerate() {
        for &(j, pj, nj, aj) in planar.iter().skip(a + 1) {
            if dot(ni, nj) > OPPOSITE {
                continue;
            }
            let d = dot(sub(pi, pj), ni).abs();
            let area = ai.min(aj);
            if !(d > 0.0) || d > THIN * area.sqrt() {
                continue;
            }
            // Overlapping: the smaller face's centroid, moved onto the larger's plane, lies within
            // the larger face's box.
            let (big, small) = if ai >= aj { (i, j) } else { (j, i) };
            if !over_face(&brep, big, centroid(small)) {
                continue;
            }
            pairs.push((big, small, d, area));
        }
    }
    if pairs.is_empty() {
        return Ok(Vec::new());
    }
    // The sheet thickness: the gap with the most pair area within a fifth of it.
    let t = pairs
        .iter()
        .map(|&(_, _, d, _)| (d, pairs.iter().filter(|p| (p.2 - d).abs() <= SAME_GAP * d).map(|p| p.3).sum::<f64>()))
        .max_by(|a, b| a.1.total_cmp(&b.1))
        .map_or(0.0, |x| x.0);
    let mut used = vec![false; brep.faces.len()];
    let mut out = Vec::new();
    let mut chosen: Vec<&(usize, usize, f64, f64)> = pairs.iter().filter(|p| (p.2 - t).abs() <= SAME_GAP * t).collect();
    chosen.sort_by(|a, b| b.3.total_cmp(&a.3));
    for &&(big, small, d, _) in &chosen {
        if used.get(big).copied().unwrap_or(true) || used.get(small).copied().unwrap_or(true) {
            continue;
        }
        let (Some(fb), Some(fs)) = (brep.faces.get(big), brep.faces.get(small)) else { continue };
        let (Some((pb, nb)), Some((ps, _))) = (fb.plane, fs.plane) else { continue };
        let mid = add(pb, scale(nb, 0.5 * dot(sub(ps, pb), nb)));
        // The larger face's loops, projected onto the plane halfway.
        let mut loops: Vec<Vec<P>> = Vec::with_capacity(fb.loops.len());
        for lp in &fb.loops {
            let mut pts: Vec<P> = Vec::new();
            for &(e, fwd) in lp {
                let mut chain = brep.edge_points(e, fwd);
                chain.pop();
                pts.extend(chain.into_iter().map(|p| sub(p, scale(nb, dot(sub(p, mid), nb)))));
            }
            if pts.len() >= 3 {
                loops.push(pts);
            }
        }
        if loops.is_empty() {
            continue;
        }
        loops.sort_by(|a, b| area_about(b, nb).abs().total_cmp(&area_about(a, nb).abs()));
        for (k, lp) in loops.iter_mut().enumerate() {
            if (k == 0) != (area_about(lp, nb) > 0.0) {
                lp.reverse();
            }
        }
        if let Some(u) = used.get_mut(big) {
            *u = true;
        }
        if let Some(u) = used.get_mut(small) {
            *u = true;
        }
        out.push(MidPlate {
            outline: Outline { name: String::new(), loops, points: Vec::new(), cylinder: None },
            thickness: d,
            faces: [fb.id, fs.id],
        });
    }
    let many = out.len() > 1;
    for (k, m) in out.iter_mut().enumerate() {
        m.outline.name = if many { format!("{name}#{k}") } else { name.to_string() };
    }
    Ok(out)
}

/// A point within this fraction of a face's box diagonal of the box is over the face.
const BOX_PAD: f64 = 1e-6; // unit-factors: relative to the face's box
/// Pairs whose gaps differ by less than this fraction are one sheet thickness.
const SAME_GAP: f64 = 0.2;
/// Flanges of one sheet reach each other's midplanes across bends up to this many thicknesses.
pub const BEND_REACH: f64 = 3.0;

/// Whether `q`, moved onto face `f`'s plane, lies within the box of the face's vertices there.
fn over_face(brep: &Brep, f: usize, q: P) -> bool {
    let Some(face) = brep.faces.get(f) else { return false };
    let Some((p, n)) = face.plane else { return false };
    let q = sub(q, scale(n, dot(sub(q, p), n)));
    let mut lo = [f64::INFINITY; 3];
    let mut hi = [f64::NEG_INFINITY; 3];
    for &v in &face.vertices {
        let x = brep.point(v);
        for i in 0..3 {
            lo[i] = lo[i].min(x[i]);
            hi[i] = hi[i].max(x[i]);
        }
    }
    let pad = BOX_PAD * crate::vec3::dist(lo, hi);
    (0..3).all(|i| q[i] >= lo[i] - pad && q[i] <= hi[i] + pad)
}

/// A midplate whose section has several separate regions (two tabs of one part, a frame cut in two)
/// as one plate per region: a loop inside an even number of others is a region's outline, one
/// inside an odd number a hole of the smallest outline round it. Regions are named `name#0`, … when
/// there are several.
pub fn split_islands(m: MidPlate) -> Vec<MidPlate> {
    let Some((_, n)) = plane(&m.outline) else { return vec![m] };
    let loops = m.outline.loops.clone();
    if loops.len() < 2 {
        return vec![m];
    }
    let k = if n[0].abs() < 0.9 { [1.0, 0.0, 0.0] } else { [0.0, 1.0, 0.0] };
    let e1 = {
        let v = cross(n, k);
        scale(v, 1.0 / norm(v))
    };
    let e2 = cross(n, e1);
    let flat = |lp: &[P]| -> Vec<[f64; 2]> { lp.iter().map(|&p| [dot(p, e1), dot(p, e2)]).collect() };
    let polys: Vec<Vec<[f64; 2]>> = loops.iter().map(|l| flat(l)).collect();
    let inside = |poly: &[[f64; 2]], q: [f64; 2]| -> bool {
        let mut w = false;
        for i in 0..poly.len() {
            let (a, b) = (poly[i], poly[(i + 1) % poly.len()]);
            if (a[1] > q[1]) != (b[1] > q[1]) && q[0] < a[0] + (q[1] - a[1]) / (b[1] - a[1]) * (b[0] - a[0]) {
                w = !w;
            }
        }
        w
    };
    let area = |l: &[P]| area_about(l, n).abs();
    // Containers of each loop (by a point of it), and the depth.
    let containers: Vec<Vec<usize>> = (0..loops.len())
        .map(|i| {
            let q = polys.get(i).and_then(|p| p.first()).copied().unwrap_or_default();
            (0..loops.len()).filter(|&j| j != i && area(&loops[j]) > area(&loops[i]) && inside(&polys[j], q)).collect()
        })
        .collect();
    let mut islands: Vec<(usize, Vec<usize>)> = Vec::new();
    for (i, c) in containers.iter().enumerate() {
        if c.len() % 2 == 0 {
            islands.push((i, Vec::new()));
        }
    }
    for (i, c) in containers.iter().enumerate() {
        if c.len() % 2 == 1 {
            // The smallest container is the island it is a hole of.
            if let Some(&parent) = c.iter().min_by(|&&a, &&b| area(&loops[a]).total_cmp(&area(&loops[b])))
                && let Some(isl) = islands.iter_mut().find(|(o, _)| *o == parent)
            {
                isl.1.push(i);
            }
        }
    }
    if islands.len() < 2 {
        return vec![m];
    }
    islands.sort_by(|a, b| area(&loops[b.0]).total_cmp(&area(&loops[a.0])));
    islands
        .into_iter()
        .enumerate()
        .map(|(k, (outer, holes))| {
            let mut ls = vec![loops[outer].clone()];
            ls.extend(holes.into_iter().map(|h| loops[h].clone()));
            for (j, lp) in ls.iter_mut().enumerate() {
                if (j == 0) != (area_about(lp, n) > 0.0) {
                    lp.reverse();
                }
            }
            MidPlate {
                outline: Outline { name: format!("{}#{k}", m.outline.name), loops: ls, points: Vec::new(), cylinder: m.outline.cylinder },
                thickness: m.thickness,
                faces: m.faces,
            }
        })
        .collect()
}
