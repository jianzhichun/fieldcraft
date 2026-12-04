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

use super::Cylinder;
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
    if plates.iter().any(|m| m.outline.cylinder.is_some()) {
        snap_onto_bend_ends(plates);
    }
}

/// Moves that would slant an edge are not made: a point moving onto a plane whose neighbour, as far
/// from that plane, does not land on it stays (until nothing changes).
fn cancel_slants(lp: &[P], moves: &mut [Option<(usize, P)>], planes: &[Option<(P, P)>], originals: &[MidPlate]) {
    let n = lp.len();
    for _ in 0..=n {
        let mut changed = false;
        for i in 0..n {
            let Some((b, q)) = moves.get(i).copied().flatten() else { continue };
            let Some(other) = originals.get(b) else { continue };
            // The plane it lands on: the plate's, or a bend's tangent plane where it lands on it.
            let Some((pb, nb)) = planes.get(b).copied().flatten().or_else(|| {
                let c = other.outline.cylinder?;
                let ax = scale(c.axis, 1.0 / norm(c.axis).max(f64::MIN_POSITIVE));
                let d = sub(q, c.origin);
                let r = sub(d, scale(ax, dot(d, ax)));
                let l = norm(r);
                (l > 0.0).then(|| (q, scale(r, 1.0 / l)))
            }) else {
                continue;
            };
            let si = dot(sub(lp[i], pb), nb);
            let stays = [(i + n - 1) % n, (i + 1) % n].into_iter().any(|j| {
                let sj = dot(sub(lp[j], pb), nb);
                let lands = moves.get(j).copied().flatten().is_some_and(|m| dot(sub(m.1, pb), nb).abs() <= SAME_OFFSET * other.thickness);
                (si - sj).abs() <= SAME_OFFSET * other.thickness && !lands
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
}

/// A bend's frame round its axis: the axis's point and direction, the radius, the directions of
/// angle 0 and a quarter turn, the angles its outline spans and the axial span.
struct BendSpan {
    origin: P,
    axis: P,
    radius: f64,
    e1: P,
    e2: P,
    turn: (f64, f64),
    along: (f64, f64),
}

fn bend_span(c: Cylinder, o: &Outline) -> Option<BendSpan> {
    let l = norm(c.axis);
    let outer = o.loops.first()?;
    if !(l > 0.0) || outer.len() < 3 {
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
    if !(m > 0.0) {
        return None;
    }
    let e1 = scale(mean, 1.0 / m);
    let e2 = cross(axis, e1);
    let (mut t0, mut t1, mut a0, mut a1) = (f64::INFINITY, f64::NEG_INFINITY, f64::INFINITY, f64::NEG_INFINITY);
    for &p in outer {
        let d = sub(p, c.origin);
        let t = libm::atan2(dot(d, e2), dot(d, e1));
        let a = dot(d, axis);
        t0 = t0.min(t);
        t1 = t1.max(t);
        a0 = a0.min(a);
        a1 = a1.max(a);
    }
    Some(BendSpan { origin: c.origin, axis, radius: c.radius, e1, e2, turn: (t0, t1), along: (a0, a1) })
}

/// Angles this close to a bend's turn count as within it (its tangent lines).
const TURN_SLACK: f64 = 1e-6; // unit-factors: radians

/// A panel's points gone round onto a bend's end (an arc of the panel's outline on the bend's
/// cylinder, in the plane of one of its ends) are replaced by the bend's own points there, so the
/// two share the arc's vertices and join.
fn snap_onto_bend_ends(plates: &mut [MidPlate]) {
    let bends: Vec<(usize, BendSpan, f64)> =
        plates.iter().enumerate().filter_map(|(i, m)| Some((i, bend_span(m.outline.cylinder?, &m.outline)?, m.thickness))).collect();
    for (b, sp, t) in &bends {
        let tol = SNAP_TOLERANCE * t;
        let Some(bend) = plates.get(*b).map(|m| m.outline.loops.first().cloned().unwrap_or_default()) else { continue };
        let angle = |p: P| {
            let d = sub(p, sp.origin);
            libm::atan2(dot(d, sp.e2), dot(d, sp.e1))
        };
        let on_cyl = |p: P| {
            let d = sub(p, sp.origin);
            (norm(sub(d, scale(sp.axis, dot(d, sp.axis)))) - sp.radius).abs() <= tol
        };
        for (a, plate) in plates.iter_mut().enumerate() {
            if a == *b || plate.outline.cylinder.is_some() {
                continue;
            }
            let Some((pa, na)) = plane(&plate.outline) else { continue };
            if dot(na, sp.axis).abs() < ACROSS_AXIS {
                continue;
            }
            // The bend's points in this plate's plane: one of its ends.
            let end: Vec<P> = bend.iter().copied().filter(|&p| dot(sub(p, pa), na).abs() <= tol).collect();
            if end.len() < 2 {
                continue;
            }
            for lp in plate.outline.loops.iter_mut() {
                let n = lp.len();
                let on: Vec<bool> = lp.iter().map(|&p| on_cyl(p) && dot(sub(p, pa), na).abs() <= tol).collect();
                if on.iter().all(|&x| x) || !on.iter().any(|&x| x) {
                    continue;
                }
                // Each run of points on the cylinder (cyclically), from a point off it.
                let Some(start) = (0..n).find(|&i| !on[i]) else { continue };
                let mut out: Vec<P> = Vec::with_capacity(n);
                let mut k = 0;
                while k < n {
                    let i = (start + k) % n;
                    if !on[i] {
                        out.push(lp[i]);
                        k += 1;
                        continue;
                    }
                    let mut run = Vec::new();
                    while k < n && on[(start + k) % n] {
                        run.push(lp[(start + k) % n]);
                        k += 1;
                    }
                    let (Some(&first), Some(&last)) = (run.first(), run.last()) else { continue };
                    let (ta, tb) = (angle(first), angle(last));
                    let (lo, hi) = (ta.min(tb), ta.max(tb));
                    let mut mine: Vec<P> = end
                        .iter()
                        .copied()
                        .filter(|&p| {
                            let t = angle(p);
                            t >= lo - TURN_SLACK && t <= hi + TURN_SLACK
                        })
                        .collect();
                    mine.sort_by(|x, y| angle(*x).total_cmp(&angle(*y)));
                    if ta > tb {
                        mine.reverse();
                    }
                    if run.len() >= 2 && mine.len() >= 2 {
                        // The run's own ends stay (they are the panel's corners), the bend's points
                        // between them replace the rest.
                        out.push(first);
                        out.extend(mine.into_iter().filter(|&p| crate::vec3::dist(p, first) > tol && crate::vec3::dist(p, last) > tol));
                        out.push(last);
                    } else {
                        out.extend(run);
                    }
                }
                *lp = out;
            }
        }
    }
}

/// Points within this fraction of a bend's thickness of its cylinder (and of the plane of one of its
/// ends) count as gone round onto it there.
const SNAP_TOLERANCE: f64 = 1e-3; // unit-factors: relative to the thickness

/// The most joining passes: a point meets at most three planes at a corner.
const JOIN_PASSES: usize = 3;

fn join_pass(plates: &mut [MidPlate], reach: f64) {
    // A cylinder plate (a bend) is no plane to reach, and its parts' other pieces meet it, not
    // each other.
    let planes: Vec<Option<(P, P)>> = plates.iter().map(|m| if m.outline.cylinder.is_some() { None } else { plane(&m.outline) }).collect();
    let originals: Vec<MidPlate> = plates.to_vec();
    let bent: std::collections::BTreeSet<String> =
        originals.iter().filter(|m| m.outline.cylinder.is_some()).map(|m| base(&m.outline.name).to_string()).collect();
    // Each bend's frame round its axis and its reach: the angles and the axial span of its outline.
    let spans: Vec<Option<BendSpan>> = originals.iter().map(|m| m.outline.cylinder.and_then(|c| bend_span(c, &m.outline))).collect();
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
        // A plate moves its points along its own plane; a cylinder plate along its axis only, onto
        // planes across it (the side panels its ends reach).
        let axial = plate.outline.cylinder.map(|c| scale(c.axis, 1.0 / norm(c.axis).max(f64::MIN_POSITIVE)));
        let na = match (axial, planes.get(a).copied().flatten()) {
            (Some(_), _) => [0.0; 3],
            (None, Some((_, n))) => n,
            (None, None) => continue,
        };
        let own = base(&originals[a].outline.name).to_string();
        for (loop_index, lp) in plate.outline.loops.iter_mut().enumerate() {
            let outer_loop = loop_index == 0;
            // Each point's move (the plane it reaches and where it lands), and every move it has.
            let mut moves: Vec<Option<(usize, P)>> = Vec::with_capacity(lp.len());
            let mut options: Vec<Vec<(usize, P)>> = Vec::with_capacity(lp.len());
            // Whether it is a bend's point (on a cylinder plate, or on a bend's tangent line).
            let mut bound: Vec<bool> = Vec::with_capacity(lp.len());
            for v in lp.iter() {
                // The planes the point already lies on (it keeps to them), and the candidates.
                let mut held: Vec<P> = Vec::new();
                let mut candidates: Vec<(f64, usize)> = Vec::new();
                // A point on a bend's cylinder (a flat's edge along its tangent line) keeps to it:
                // it moves along the bend's axis only.
                let on_bend: Option<P> = originals.iter().enumerate().find_map(|(b, other)| {
                    let c = other.outline.cylinder?;
                    if b == a {
                        return None;
                    }
                    let ax = scale(c.axis, 1.0 / norm(c.axis).max(f64::MIN_POSITIVE));
                    let d = sub(*v, c.origin);
                    let off = (norm(sub(d, scale(ax, dot(d, ax)))) - c.radius).abs();
                    (off <= ON_PLANE * other.thickness && near_outline(&other.outline, *v, other.thickness)).then_some(ax)
                });
                // A point of a panel across a bend's axis, within the bend's turn (between its tangent
                // lines) and its reach: it goes round onto the bend (radially, in its own plane), not
                // onto the bend's flats beyond their tangent lines.
                let round: Option<(usize, f64, P)> = if axial.is_some() {
                    None
                } else {
                    spans.iter().enumerate().find_map(|(b, sp)| {
                        let sp = sp.as_ref()?;
                        let other = originals.get(b)?;
                        if b == a || dot(na, sp.axis).abs() < ACROSS_AXIS {
                            return None;
                        }
                        let d = sub(*v, sp.origin);
                        let along_axis = dot(d, sp.axis);
                        let radial = sub(d, scale(sp.axis, along_axis));
                        let rn = norm(radial);
                        let pad = other.thickness + plate_thickness_of(&originals, a);
                        let t = libm::atan2(dot(radial, sp.e2), dot(radial, sp.e1));
                        let s = rn - sp.radius;
                        let r = if base(&other.outline.name) == own { BEND_REACH.max(reach) } else { reach };
                        (rn > 0.0
                            && t >= sp.turn.0 - TURN_SLACK
                            && t <= sp.turn.1 + TURN_SLACK
                            && along_axis >= sp.along.0 - pad
                            && along_axis <= sp.along.1 + pad
                            && s.abs() <= r * other.thickness)
                            .then(|| (b, s.abs(), add(add(sp.origin, scale(sp.axis, along_axis)), scale(radial, sp.radius / rn))))
                    })
                };
                let shadowed = round.and_then(|(b, _, _)| originals.get(b)).map(|m| base(&m.outline.name).to_string());
                for (b, other) in originals.iter().enumerate() {
                    if b == a || !one_side(a, b) {
                        continue;
                    }
                    if shadowed.as_deref().is_some_and(|x| base(&other.outline.name) == x) {
                        continue;
                    }
                    let Some(Some((pb, nb))) = planes.get(b).copied() else { continue };
                    match axial {
                        Some(ax) if dot(nb, ax).abs() < ACROSS_AXIS => continue,
                        None if norm(sub(nb, scale(na, dot(nb, na)))) < 0.1 => continue, // nearly parallel
                        _ => {}
                    }
                    if base(&other.outline.name) == own && bent.contains(&own) {
                        continue;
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
                    if let Some(ax) = axial.or(on_bend) {
                        return (held.iter().all(|h| dot(*h, ax).abs() < 0.1) && dot(nb, ax).abs() > 0.1).then_some(ax);
                    }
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
                // Every plane it can reach (near the neighbour: within the two thicknesses of its
                // outline's bounding box), nearest first.
                let mut reach: Vec<(usize, P)> = Vec::new();
                for &(_, b) in &candidates {
                    let (Some(Some((pb, nb))), Some(other)) = (planes.get(b).copied(), originals.get(b)) else { continue };
                    let Some(w) = along(nb) else { continue };
                    let s = dot(sub(*v, pb), nb);
                    let moved = sub(*v, scale(w, s / dot(nb, w)));
                    if near_outline(&other.outline, moved, other.thickness + plate_thickness_of(&originals, a)) {
                        reach.push((b, moved));
                    }
                }
                if let Some((b, dist_b, q)) = round {
                    // Into the reach list by distance (the planes' distances in candidate order).
                    let at = candidates.iter().filter(|c| reach.iter().any(|x| x.0 == c.1)).take_while(|c| c.0 <= dist_b).count();
                    reach.insert(at.min(reach.len()), (b, q));
                }
                moves.push(reach.first().copied());
                options.push(reach);
                bound.push(axial.is_some() || on_bend.is_some());
            }
            // An edge parallel to the plane one of its ends reaches moves whole or not at all: a
            // side panel's back edge, only one end of which is near the back panel, would otherwise
            // slant across the panel (and the back panel's foot would cut a needle off it).
            // A bend's point whose nearest plane the rest of its run cannot reach (the points either
            // side as far from that plane: an edge, or an arc of edges, parallel to it) takes instead
            // the plane the rest of its run all chose: a bend's corner a hair from a small plate only
            // it is near goes with the bend's end to the panel. Other points are left as they were.
            let n = lp.len();
            let first: Vec<Option<usize>> = options.iter().map(|o| o.first().map(|x| x.0)).collect();
            let run = |i: usize, b: usize| -> Vec<usize> {
                let (Some(Some((pb, nb))), Some(other)) = (planes.get(b).copied(), originals.get(b)) else { return Vec::new() };
                let si = dot(sub(lp[i], pb), nb);
                let level = |j: usize| (dot(sub(lp[j], pb), nb) - si).abs() <= SAME_OFFSET * other.thickness;
                let mut out = Vec::new();
                for step in [n - 1, 1] {
                    let mut j = (i + step) % n;
                    while j != i && out.len() < n && level(j) {
                        out.push(j);
                        j = (j + step) % n;
                    }
                }
                out
            };
            let mut switched: Vec<(usize, (usize, P))> = Vec::new();
            for i in 0..n {
                if !bound.get(i).copied().unwrap_or(false) {
                    continue;
                }
                let (Some(Some(b0)), Some(opts)) = (first.get(i).copied(), options.get(i)) else { continue };
                let r0 = run(i, b0);
                if r0.is_empty() || r0.iter().all(|&j| options.get(j).is_some_and(|o| o.iter().any(|x| x.0 == b0))) {
                    continue;
                }
                let alt = opts.iter().skip(1).find(|&&(b, _)| {
                    let r = run(i, b);
                    !r.is_empty() && r.iter().all(|&j| first.get(j).copied().flatten() == Some(b))
                });
                if let Some(&m) = alt {
                    switched.push((i, m));
                }
            }
            for (i, m) in switched {
                if let Some(slot) = moves.get_mut(i) {
                    *slot = Some(m);
                }
            }
            cancel_slants(lp, &mut moves, &planes, &originals);
            // An outline left wholly in place by the above (every point's nearest plane disagreeing
            // with its neighbours', as a shelf in a frame whose corners are as near the side panels
            // as the front): its edges parallel to a plane both their ends can reach move onto it,
            // a corner between two such edges to where their planes meet within its own plane.
            // Holes stay as they are.
            if outer_loop && moves.iter().all(Option::is_none) && options.iter().any(|o| !o.is_empty()) {
                let parallel_to = |i: usize, j: usize, b: usize| -> bool {
                    let (Some(Some((pb, nb))), Some(other)) = (planes.get(b).copied(), originals.get(b)) else { return false };
                    (dot(sub(lp[i], pb), nb) - dot(sub(lp[j], pb), nb)).abs() <= SAME_OFFSET * other.thickness
                };
                let edge_plane: Vec<Option<usize>> = (0..n)
                    .map(|i| {
                        let j = (i + 1) % n;
                        let (oi, oj) = (options.get(i)?, options.get(j)?);
                        oi.iter().map(|x| x.0).find(|&b| oj.iter().any(|y| y.0 == b) && parallel_to(i, j, b))
                    })
                    .collect();
                for (i, slot) in moves.iter_mut().enumerate() {
                    let (Some(&e_in), Some(&e_out)) = (edge_plane.get((i + n - 1) % n), edge_plane.get(i)) else { continue };
                    *slot = match (e_in, e_out) {
                        (Some(b1), Some(b2)) if b1 != b2 => {
                            let (Some(Some((p1, n1))), Some(Some((p2, n2)))) = (planes.get(b1).copied(), planes.get(b2).copied()) else { continue };
                            solve3([na, n1, n2], [dot(na, lp[i]), dot(n1, p1), dot(n2, p2)]).map(|x| (b1, x)).filter(|&(_, x)| {
                                let near = |b: usize| {
                                    originals.get(b).is_some_and(|o| near_outline(&o.outline, x, o.thickness + plate_thickness_of(&originals, a)))
                                };
                                near(b1) && near(b2)
                            })
                        }
                        (Some(b), _) | (None, Some(b)) => options.get(i).and_then(|o| o.iter().find(|x| x.0 == b).copied()),
                        (None, None) => None,
                    };
                }
                cancel_slants(lp, &mut moves, &planes, &originals);
            }
            // Every join path must preserve the plate, not only the edge fallback: the ordinary
            // nearest-plane choices can move both long edges of a narrow strip onto one plane too.
            // A cylinder's area is measured in its unrolled chart, not against a planar normal.
            if outer_loop && moves.iter().any(Option::is_some) {
                let moved: Vec<P> = lp.iter().zip(&moves).map(|(v, m)| m.map_or(*v, |x| x.1)).collect();
                let (before, after) = match originals[a].outline.cylinder {
                    Some(c) => (super::unrolled_area(&c, lp), super::unrolled_area(&c, &moved)),
                    None => (area_about(lp, na), area_about(&moved, na)),
                };
                if !(after * before > 0.0 && after.abs() >= SQUEEZE * before.abs()) {
                    for m in moves.iter_mut() {
                        *m = None;
                    }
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

/// A cylinder plate's ends reach only planes whose normal is within this cosine of its axis.
const ACROSS_AXIS: f64 = 0.9;

/// A plate's edges moved together onto the planes they reach keep at least this fraction of its area.
const SQUEEZE: f64 = 0.5;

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
        && m.outline.cylinder.is_none()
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
///
/// A bend rolled round a radius (two coaxial cylinder faces a sheet thickness apart, the outer
/// facing away from the axis and the inner toward it) and reaching at least `min_bend` round gives
/// a cylinder midplate halfway between them, its outline the larger face's boundary moved round
/// onto that radius; its flanges then meet it at its tangent lines, not each other. Pieces face one
/// side of the sheet throughout.
pub fn sheet_midplates(surface: &BoundarySurface, surfaces: &[Option<Surface>], name: &str, min_bend: f64) -> Result<Vec<MidPlate>> {
    let brep = Brep::new(surface, surfaces)?;
    let planar: Vec<(usize, P, P, f64)> =
        brep.faces.iter().enumerate().filter_map(|(i, f)| f.plane.map(|(p, n)| (i, p, n, f.area))).filter(|x| x.3 > 0.0).collect();
    let centroid = |f: usize| -> P {
        let Some(face) = brep.faces.get(f) else { return [0.0; 3] };
        let pts: Vec<P> = face.vertices.iter().map(|&v| brep.point(v)).collect();
        scale(pts.iter().fold([0.0; 3], |s, &p| add(s, p)), 1.0 / pts.len().max(1) as f64)
    };
    // Bends: coaxial cylinder faces a wall apart (a thick plate rolled round an edge), each face's
    // centroid, moved round onto the other's radius, over the other face.
    let tol = FIT_TOLERANCE * brep.diagonal;
    let round: Vec<(usize, Cylinder, f64)> = brep
        .faces
        .iter()
        .enumerate()
        .filter(|(_, f)| f.plane.is_none() && f.area > 0.0)
        .filter_map(|(i, f)| Some((i, face_cylinder(&brep, i, tol)?, f.area)))
        .collect();
    let mut bends: Vec<(usize, usize, f64, f64, Cylinder)> = Vec::new();
    for (a, &(i, ci, ai)) in round.iter().enumerate() {
        for &(j, cj, aj) in round.iter().skip(a + 1) {
            if dot(ci.axis, cj.axis).abs() < PARALLEL_AXES || norm(cross(sub(cj.origin, ci.origin), ci.axis)) > tol {
                continue;
            }
            let d = (ci.radius - cj.radius).abs();
            if !(d > tol) || d >= ci.radius.max(cj.radius) {
                continue;
            }
            // A wall: the outer skin faces away from the axis, the inner one toward it (not a
            // counterbore's or a boss's two steps).
            let (outer, inner) = if ci.radius > cj.radius { (i, j) } else { (j, i) };
            if !(facing(&brep, outer, ci) > 0.0 && facing(&brep, inner, ci) < 0.0) {
                continue;
            }
            let (big, small, cb) = if ai >= aj { (i, j, ci) } else { (j, i, cj) };
            let rs = if big == i { cj.radius } else { ci.radius };
            if !over_cylinder_face(&brep, big, round_onto(cb, centroid(small), cb.radius)) {
                continue;
            }
            let mid = Cylinder { origin: ci.origin, axis: ci.axis, radius: 0.5 * (cb.radius + rs) };
            // A bend shorter round than `min_bend` stays a sharp one: its flanges meet each other.
            let reach = face_outline(&brep, big).first().map_or(0.0, |lp| {
                let pts: Vec<P> = lp.iter().map(|&p| round_onto(mid, p, mid.radius)).collect();
                super::unrolled_width(&mid, &pts)
            });
            if reach < min_bend {
                continue;
            }
            bends.push((big, small, d, ai.min(aj), mid));
        }
    }
    // Candidate flat pairs: opposite, close for their size (or a bend's wall apart), each face's
    // centroid over the other.
    let mut pairs: Vec<(usize, usize, f64, f64)> = Vec::new();
    for (a, &(i, pi, ni, ai)) in planar.iter().enumerate() {
        for &(j, pj, nj, aj) in planar.iter().skip(a + 1) {
            if dot(ni, nj) > OPPOSITE {
                continue;
            }
            let d = dot(sub(pi, pj), ni).abs();
            let area = ai.min(aj);
            // Thick for its size, a pair is still a plate's when it runs on from a bend of its gap
            // (its skins share edges with the bend's).
            let bent =
                bends.iter().any(|b| (b.2 - d).abs() <= SAME_GAP * b.2 && [i, j].iter().any(|&f| touches(&brep, f, b.0) || touches(&brep, f, b.1)));
            if !(d > 0.0) || (d > THIN * area.sqrt() && !bent) {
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
    // A bend is a rolled plate's only where flat skins of its gap run on from it.
    bends.retain(|b| {
        pairs.iter().any(|p| (p.2 - b.2).abs() <= SAME_GAP * b.2 && [p.0, p.1].iter().any(|&f| touches(&brep, f, b.0) || touches(&brep, f, b.1)))
    });
    if pairs.is_empty() && bends.is_empty() {
        return Ok(Vec::new());
    }
    // The sheet thickness: the gap with the most pair area within a fifth of it.
    let votes: Vec<(f64, f64)> = pairs.iter().map(|p| (p.2, p.3)).chain(bends.iter().map(|b| (b.2, b.3))).collect();
    let t = votes
        .iter()
        .map(|&(d, _)| (d, votes.iter().filter(|v| (v.0 - d).abs() <= SAME_GAP * d).map(|v| v.1).sum::<f64>()))
        .max_by(|a, b| a.1.total_cmp(&b.1))
        .map_or(0.0, |x| x.0);
    let mut used = vec![false; brep.faces.len()];
    // Each piece: its midplate and its two faces, the one its outline came from first.
    let mut out: Vec<(MidPlate, usize, usize)> = Vec::new();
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
        for f in [big, small] {
            if let Some(u) = used.get_mut(f) {
                *u = true;
            }
        }
        out.push((
            MidPlate { outline: Outline { name: String::new(), loops, points: Vec::new(), cylinder: None }, thickness: d, faces: [fb.id, fs.id] },
            big,
            small,
        ));
    }
    // Each bend a wall thick: the larger face's boundary moved round onto the radius halfway.
    let mut chosen_bends: Vec<&(usize, usize, f64, f64, Cylinder)> = bends.iter().filter(|b| (b.2 - t).abs() <= SAME_GAP * t).collect();
    chosen_bends.sort_by(|a, b| b.3.total_cmp(&a.3));
    for &&(big, small, d, _, mid) in &chosen_bends {
        if used.get(big).copied().unwrap_or(true) || used.get(small).copied().unwrap_or(true) {
            continue;
        }
        let (Some(fb), Some(fs)) = (brep.faces.get(big), brep.faces.get(small)) else { continue };
        let mut loops: Vec<Vec<P>> = Vec::with_capacity(fb.loops.len());
        for lp in &fb.loops {
            let mut pts: Vec<P> = Vec::new();
            for &(e, fwd) in lp {
                let mut chain = brep.edge_points(e, fwd);
                chain.pop();
                pts.extend(chain.into_iter().map(|p| round_onto(mid, p, mid.radius)));
            }
            if pts.len() >= 3 {
                loops.push(pts);
            }
        }
        if loops.is_empty() {
            continue;
        }
        for f in [big, small] {
            if let Some(u) = used.get_mut(f) {
                *u = true;
            }
        }
        out.push((
            MidPlate {
                outline: Outline { name: String::new(), loops, points: Vec::new(), cylinder: Some(mid) },
                thickness: d,
                faces: [fb.id, fs.id],
            },
            big,
            small,
        ));
    }
    // One side of the sheet throughout: a piece's normal is the outward normal of its face on the
    // side of the first piece's outline face, found across the faces' shared edges, so normals run
    // on round the bends (else a flange would face against its bend).
    let side = sheet_sides(&brep, &out);
    let many = out.len() > 1;
    let mut plates = Vec::with_capacity(out.len());
    for (k, ((mut m, big, _), front)) in out.into_iter().zip(side).enumerate() {
        m.outline.name = if many { format!("{name}#{k}") } else { name.to_string() };
        match m.outline.cylinder {
            None => {
                if front != big {
                    for lp in m.outline.loops.iter_mut() {
                        lp.reverse();
                    }
                }
            }
            Some(c) => {
                // Outward from the axis when the front face is the outer one.
                let outer = brep.faces.get(front).and_then(|_| face_cylinder(&brep, front, tol)).is_some_and(|f| f.radius > c.radius);
                let ccw = m.outline.loops.first().is_some_and(|lp| super::unrolled_area(&c, lp) > 0.0);
                if ccw != outer {
                    for lp in m.outline.loops.iter_mut() {
                        lp.reverse();
                    }
                }
            }
        }
        plates.push(m);
    }
    Ok(plates)
}

/// A face's boundary loops as points.
fn face_outline(brep: &Brep, f: usize) -> Vec<Vec<P>> {
    let Some(face) = brep.faces.get(f) else { return Vec::new() };
    face.loops
        .iter()
        .map(|lp| {
            let mut pts = Vec::new();
            for &(e, fwd) in lp {
                let mut chain = brep.edge_points(e, fwd);
                chain.pop();
                pts.extend(chain);
            }
            pts
        })
        .collect()
}

/// Whether faces `a` and `b` share an edge.
fn touches(brep: &Brep, a: usize, b: usize) -> bool {
    brep.edges.iter().any(|e| (e.faces[0] == a && e.faces[1] == b) || (e.faces[0] == b && e.faces[1] == a))
}

/// For each piece (`(midplate, outline face, other face)`), the face on the sheet's front side:
/// the first piece's outline face, then across shared edges the face next to a front face (or the
/// other one next to a back face); a piece reached by neither keeps its outline face.
fn sheet_sides(brep: &Brep, pieces: &[(MidPlate, usize, usize)]) -> Vec<usize> {
    let faces: Vec<(usize, usize)> = pieces.iter().map(|p| (p.1, p.2)).collect();
    let touches = |a: usize, b: usize| touches(brep, a, b);
    let mut front: Vec<Option<usize>> = vec![None; faces.len()];
    if let (Some(f), Some(&(a, _))) = (front.first_mut(), faces.first()) {
        *f = Some(a);
    }
    for _ in 0..faces.len() {
        let mut changed = false;
        for q in 0..faces.len() {
            if front.get(q).copied().flatten().is_some() {
                continue;
            }
            let Some(&(qa, qb)) = faces.get(q) else { continue };
            let found = faces.iter().zip(&front).find_map(|(&(pa, pb), f)| {
                let f = (*f)?;
                let back = if pa == f { pb } else { pa };
                if touches(qa, f) || touches(qb, back) {
                    Some(qa)
                } else if touches(qb, f) || touches(qa, back) {
                    Some(qb)
                } else {
                    None
                }
            });
            if let Some(x) = found
                && let Some(slot) = front.get_mut(q)
            {
                *slot = Some(x);
                changed = true;
            }
        }
        if !changed {
            break;
        }
    }
    front.iter().zip(&faces).map(|(f, p)| f.unwrap_or(p.0)).collect()
}

/// A face's cylinder: its own analytic surface when the geometry gave one, else fitted to its
/// triangles: the axis across the normals of two of them, every normal square to it, and the
/// circle through its vertices seen along the axis (an algebraic least-squares circle: Kåsa, *A
/// circle fitting procedure and its error analysis*, IEEE Trans. Instrum. Meas. IM-25(1):8–14,
/// 1976), every vertex within `tol` of it.
fn face_cylinder(brep: &Brep, f: usize, tol: f64) -> Option<Cylinder> {
    let face = brep.faces.get(f)?;
    if let Some(Surface::Cylinder { origin, axis, radius }) = face.surface {
        return Some(Cylinder { origin, axis, radius });
    }
    let tris = brep.surface.triangles();
    let normals: Vec<(P, f64)> = face
        .triangles
        .iter()
        .filter_map(|&t| {
            let [a, b, c] = *tris.get(t as usize)?;
            let (pa, pb, pc) = (brep.point(a), brep.point(b), brep.point(c));
            let n = cross(sub(pb, pa), sub(pc, pa));
            let l = norm(n);
            (l > 0.0).then(|| (scale(n, 1.0 / l), l))
        })
        .collect();
    let &(n0, _) = normals.iter().max_by(|a, b| a.1.total_cmp(&b.1))?;
    let (nk, sine) = normals.iter().map(|&(n, _)| (n, norm(cross(n0, n)))).max_by(|a, b| a.1.total_cmp(&b.1))?;
    if sine < MIN_TURN {
        return None;
    }
    let axis = scale(cross(n0, nk), 1.0 / sine);
    if normals.iter().any(|(n, _)| dot(*n, axis).abs() > SQUARE) {
        return None;
    }
    let k = if axis[0].abs() < 0.9 { [1.0, 0.0, 0.0] } else { [0.0, 1.0, 0.0] };
    let e1 = {
        let v = cross(axis, k);
        scale(v, 1.0 / norm(v))
    };
    let e2 = cross(axis, e1);
    let pts: Vec<[f64; 2]> = face.vertices.iter().map(|&v| brep.point(v)).map(|p| [dot(p, e1), dot(p, e2)]).collect();
    if pts.len() < 3 {
        return None;
    }
    // Shifted to the points' mean for conditioning, then x² + y² = 2a x + 2b y + c.
    let n = pts.len() as f64;
    let m = pts.iter().fold([0.0; 2], |s, q| [s[0] + q[0] / n, s[1] + q[1] / n]);
    let (mut sxx, mut sxy, mut syy, mut sx, mut sy, mut sxz, mut syz, mut sz) = (0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0);
    for q in &pts {
        let (x, y) = (q[0] - m[0], q[1] - m[1]);
        let z = x * x + y * y;
        sxx += x * x;
        sxy += x * y;
        syy += y * y;
        sx += x;
        sy += y;
        sxz += x * z;
        syz += y * z;
        sz += z;
    }
    let mat = [[2.0 * sxx, 2.0 * sxy, sx], [2.0 * sxy, 2.0 * syy, sy], [2.0 * sx, 2.0 * sy, n]];
    let [ca, cb, cc] = solve3(mat, [sxz, syz, sz])?;
    let r2 = cc + ca * ca + cb * cb;
    if !(r2 > 0.0) {
        return None;
    }
    let radius = r2.sqrt();
    let centre = [ca + m[0], cb + m[1]];
    if pts.iter().any(|q| (libm::hypot(q[0] - centre[0], q[1] - centre[1]) - radius).abs() > tol) {
        return None;
    }
    Some(Cylinder { origin: add(scale(e1, centre[0]), scale(e2, centre[1])), axis, radius })
}

/// Which way face `f` faces about cylinder `c`'s axis: its triangles' normals dotted with the
/// direction away from the axis, area-weighted (positive: away from it, a convex skin).
fn facing(brep: &Brep, f: usize, c: Cylinder) -> f64 {
    let Some(face) = brep.faces.get(f) else { return 0.0 };
    let tris = brep.surface.triangles();
    face.triangles
        .iter()
        .filter_map(|&t| {
            let [a, b, k] = *tris.get(t as usize)?;
            let (pa, pb, pk) = (brep.point(a), brep.point(b), brep.point(k));
            let n = cross(sub(pb, pa), sub(pk, pa));
            let mid = scale(add(add(pa, pb), pk), 1.0 / 3.0);
            let d = sub(mid, c.origin);
            Some(dot(n, sub(d, scale(c.axis, dot(d, c.axis)))))
        })
        .sum()
}

/// The solution of a 3 × 3 linear system by Cramer's rule, if it has one.
fn solve3(a: [[f64; 3]; 3], b: [f64; 3]) -> Option<[f64; 3]> {
    let det = |m: [[f64; 3]; 3]| {
        m[0][0] * (m[1][1] * m[2][2] - m[1][2] * m[2][1]) - m[0][1] * (m[1][0] * m[2][2] - m[1][2] * m[2][0])
            + m[0][2] * (m[1][0] * m[2][1] - m[1][1] * m[2][0])
    };
    let d = det(a);
    let scale_ = a.iter().flatten().fold(0.0f64, |s, x| s.max(x.abs()));
    if !(d.abs() > SINGULAR * scale_.powi(3)) {
        return None;
    }
    let mut x = [0.0; 3];
    for (i, xi) in x.iter_mut().enumerate() {
        let mut m = a;
        for (r, row) in m.iter_mut().enumerate() {
            row[i] = b[r];
        }
        *xi = det(m) / d;
    }
    Some(x)
}

/// `p` moved radially onto the cylinder about `c`'s axis of radius `r`.
fn round_onto(c: Cylinder, p: P, r: f64) -> P {
    let d = sub(p, c.origin);
    let a = scale(c.axis, dot(d, c.axis));
    let radial = sub(d, a);
    let l = norm(radial);
    if !(l > 0.0) {
        return p;
    }
    add(add(c.origin, a), scale(radial, r / l))
}

/// Whether `q` lies within the box of face `f`'s vertices (padded).
fn over_cylinder_face(brep: &Brep, f: usize, q: P) -> bool {
    let Some(face) = brep.faces.get(f) else { return false };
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

/// Vertices within this fraction of the part's diagonal of a fitted cylinder lie on it.
const FIT_TOLERANCE: f64 = 1e-6; // unit-factors: relative to the diagonal
/// Two cylinders' axes this close to parallel (cosine) can be coaxial.
const PARALLEL_AXES: f64 = 0.999_999;
/// A face whose triangles' normals turn less than this sine is no cylinder (too flat to tell).
const MIN_TURN: f64 = 0.05;
/// A cylinder's triangles' normals are square to its axis within this cosine.
const SQUARE: f64 = 1e-3; // unit-factors: a cosine
/// A 3 × 3 system whose determinant is below this fraction of its largest entry cubed is singular.
const SINGULAR: f64 = 1e-14;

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
