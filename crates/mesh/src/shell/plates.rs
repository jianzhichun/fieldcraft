//! A plate complex from 3D outlines: planes, shared points, edges split where another plate's
//! point lies on them, and curves that run between corners and joints.

use std::collections::BTreeMap;

use fieldcraft_model::MAX_COORD;

use super::{MAX_OUTLINE_POINTS, MAX_PLATES, Plate, PlateComplex, ShellCurve};
use crate::vec3::{P, add, cross, dist, dot, norm, scale, sub};
use crate::{Error, Result, message};

/// One plate as an outline: its name and its loops of 3D points (the outer loop first, then the
/// holes), each loop listed once, not closed. The outer loop's order gives the plate's normal
/// (counterclockwise about it).
#[derive(Debug, Clone, PartialEq)]
pub struct Outline {
    pub name: String,
    pub loops: Vec<Vec<[f64; 3]>>,
    /// Hard points on the plate (fasteners, couplings): each gets a node of its own, at the centre
    /// of a 2 × 2 patch of quadrilaterals (a 3 × 3 lattice of nodes round it).
    pub points: Vec<[f64; 3]>,
    /// The cylinder the plate lies on (a bend's midsurface), or none: on its plane.
    pub cylinder: Option<super::Cylinder>,
}

/// A free edge of one plate that lies on another plate, away from that plate's boundary: the two
/// meet there but share no nodes (the other plate would have to be split along it).
#[derive(Debug, Clone, PartialEq)]
pub struct Unjoined {
    /// The curve and the plate it lies on.
    pub curve: usize,
    pub plate: usize,
}

/// Turns sharper than this (radians) end a curve, so corners stay nodes: the planar mesher's
/// corner angle ([`crate::planar`]).
const CORNER_ANGLE: f64 = std::f64::consts::PI / 6.0;

/// The most point–segment comparisons finding where points split edges.
const MAX_IMPRINT_WORK: usize = 200_000_000;

impl PlateComplex {
    /// The complex of `outlines`: points closer than `tolerance` are one, a point within
    /// `tolerance` of another plate's edge splits it, and every point of an outline must lie within
    /// `tolerance` of its plane. Also returns the free edges that lie on another plate away from its
    /// boundary ([`Unjoined`]).
    pub fn from_outlines(outlines: &[Outline], tolerance: f64) -> Result<(PlateComplex, Vec<Unjoined>)> {
        PlateComplex::from_outlines_with(outlines, tolerance, 0.0)
    }

    /// [`PlateComplex::from_outlines`], a plate not split along another's foot where a piece would
    /// be narrower than `min_width` (listed in [`PlateComplex::skipped_feet`]).
    pub fn from_outlines_with(outlines: &[Outline], tolerance: f64, min_width: f64) -> Result<(PlateComplex, Vec<Unjoined>)> {
        if !(tolerance > 0.0 && tolerance.is_finite()) {
            return Err(Error::invalid(message!["the tolerance must be a positive length, got ", message::length(tolerance)]));
        }
        if outlines.is_empty() {
            return Err(Error::Invalid("give at least one plate".into()));
        }
        if outlines.len() > MAX_PLATES {
            return Err(Error::Limit(format!("{} plates; the limit is {MAX_PLATES}", outlines.len())));
        }
        let total: usize = outlines.iter().flat_map(|o| o.loops.iter()).map(Vec::len).sum();
        if total > MAX_OUTLINE_POINTS {
            return Err(Error::Limit(format!("{total} outline points; the limit is {MAX_OUTLINE_POINTS}")));
        }
        if let Some(o) =
            outlines.iter().find(|o| o.loops.iter().flatten().chain(&o.points).any(|p| p.iter().any(|x| !x.is_finite() || x.abs() > MAX_COORD)))
        {
            return Err(Error::Invalid(format!("plate `{}` has a point that is not finite or beyond the model limit", o.name)));
        }
        // Plates another plate stands on are split along its foot ([`super::feet`]).
        let (split, skipped_feet) = super::feet::split_on_feet(outlines, tolerance, min_width);
        let outlines = split.as_slice();
        // Planes (a cylinder plate's points checked on its cylinder instead).
        let mut planes = Vec::with_capacity(outlines.len());
        for o in outlines {
            planes.push(match o.cylinder {
                None => plane(o, tolerance)?,
                Some(c) => on_cylinder(o, c, tolerance)?,
            });
        }
        // Shared points: each loop as a cycle of vertices.
        let mut weld = Weld::new(tolerance);
        let mut cycles: Vec<Vec<Vec<u32>>> = Vec::with_capacity(outlines.len());
        for o in outlines {
            let mut loops = Vec::with_capacity(o.loops.len());
            for (l, lp) in o.loops.iter().enumerate() {
                let mut c: Vec<u32> = Vec::with_capacity(lp.len());
                for &p in lp {
                    let v = weld.vertex(p)?;
                    if c.last() != Some(&v) {
                        c.push(v);
                    }
                }
                while c.len() > 1 && c.first() == c.last() {
                    c.pop();
                }
                if c.len() < 3 {
                    return Err(Error::Invalid(format!("loop {l} of plate `{}` has fewer than 3 distinct points", o.name)));
                }
                loops.push(c);
            }
            cycles.push(loops);
        }
        let vertices = weld.points;
        let cycles = imprint(&vertices, cycles, tolerance)?;
        // The uses of every elementary segment (low vertex, high vertex).
        let mut uses: BTreeMap<(u32, u32), Vec<usize>> = BTreeMap::new();
        for (p, loops) in cycles.iter().enumerate() {
            for lp in loops {
                for k in 0..lp.len() {
                    let (a, b) = (at(lp, k)?, at(lp, k + 1)?);
                    let users = uses.entry((a.min(b), a.max(b))).or_default();
                    if users.contains(&p) {
                        return Err(Error::Invalid(format!("plate `{}` runs along one of its edges twice", name(outlines, p))));
                    }
                    users.push(p);
                }
            }
        }
        for users in uses.values_mut() {
            users.sort_unstable();
        }
        let curves = trace(&vertices, &uses)?;
        // Each loop as curve uses.
        let mut by_segment: BTreeMap<(u32, u32), (usize, usize)> = BTreeMap::new();
        for (c, curve) in curves.iter().enumerate() {
            for (k, w) in curve.vertices.windows(2).enumerate() {
                by_segment.insert((w[0].min(w[1]), w[0].max(w[1])), (c, k));
            }
        }
        let mut plates = Vec::with_capacity(outlines.len());
        let mut next_point = 0usize;
        for (p, (loops, (point, normal))) in cycles.iter().zip(&planes).enumerate() {
            let mut out = Vec::with_capacity(loops.len());
            for lp in loops {
                out.push(loop_uses(lp, &curves, &by_segment).map_err(|e| context(outlines, p, e))?);
            }
            let o = outlines.get(p).ok_or_else(|| Error::Failed("an outline index".into()))?;
            let mut plate = match o.cylinder {
                None => Plate::new(name(outlines, p), p as u32, *point, *normal, out)
                    .ok_or_else(|| Error::Invalid(format!("plate `{}` has no normal", name(outlines, p))))?,
                Some(c) => Plate::on_cylinder(name(outlines, p), p as u32, c, o.loops.first().map(Vec::as_slice).unwrap_or(&[]), out)
                    .ok_or_else(|| Error::Invalid(format!("plate `{}` wraps half a turn or more round its cylinder", name(outlines, p))))?,
            };
            for &q in o.points.iter() {
                if plate.off_surface(q) > tolerance {
                    return Err(Error::invalid(message![
                        format!("a hard point of plate `{}` is off its plane: ", name(outlines, p)),
                        message::point(q)
                    ]));
                }
                plate.points.push((q, next_point));
                next_point += 1;
            }
            plates.push(plate);
        }
        let curves: Vec<ShellCurve> = curves
            .into_iter()
            .map(|c| {
                let points = c.vertices.iter().filter_map(|&v| vertices.get(v as usize).copied()).collect();
                let ends = [c.vertices.first().copied().unwrap_or(0), c.vertices.last().copied().unwrap_or(0)];
                ShellCurve { points, ends, plates: c.plates, faces: Vec::new() }
            })
            .collect();
        let complex = PlateComplex { plates, curves, vertices, skipped_feet };
        let unjoined = unjoined(&complex, outlines, tolerance);
        Ok((complex, unjoined))
    }
}

fn name(outlines: &[Outline], p: usize) -> String {
    outlines.get(p).map(|o| o.name.clone()).unwrap_or_default()
}

fn context(outlines: &[Outline], p: usize, e: Error) -> Error {
    Error::Invalid(format!("plate `{}`: {}", name(outlines, p), e.detail()))
}

fn at(lp: &[u32], k: usize) -> Result<u32> {
    lp.get(k % lp.len().max(1)).copied().ok_or_else(|| Error::Failed("loop index".into()))
}

/// The plane of an outline: a point (the centroid of its outer loop) and the unit normal of its
/// outer loop (Newell's method), every point within `tolerance` of it.
fn plane(o: &Outline, tolerance: f64) -> Result<(P, P)> {
    let Some(outer) = o.loops.first() else {
        return Err(Error::Invalid(format!("plate `{}` has no outline", o.name)));
    };
    for lp in &o.loops {
        if lp.len() < 3 {
            return Err(Error::Invalid(format!("a loop of plate `{}` has fewer than 3 points", o.name)));
        }
        if let Some(p) = lp.iter().find(|p| p.iter().any(|x| !x.is_finite() || x.abs() > MAX_COORD)) {
            return Err(Error::Invalid(format!("plate `{}` has a point that is not finite or beyond the model limit: {p:?}", o.name)));
        }
    }
    let n = outer.len() as f64;
    let c = scale(outer.iter().fold([0.0; 3], |s, &p| add(s, p)), 1.0 / n);
    let mut normal = [0.0; 3];
    for (k, &a) in outer.iter().enumerate() {
        let b = outer.get((k + 1) % outer.len()).copied().unwrap_or(a);
        normal = add(normal, cross(sub(a, c), sub(b, c)));
    }
    let area = 0.5 * norm(normal);
    let extent = outer.iter().map(|&p| dist(p, c)).fold(0.0, f64::max);
    if !(area > tolerance * extent) {
        return Err(Error::Invalid(format!("plate `{}` encloses no area", o.name)));
    }
    let normal = scale(normal, 1.0 / norm(normal));
    for p in o.loops.iter().flatten() {
        let off = dot(sub(*p, c), normal).abs();
        if off > tolerance {
            return Err(Error::invalid(message![
                format!("plate `{}` is not planar: ", o.name),
                message::point(*p),
                " lies ",
                message::length(off),
                " from its plane (tolerance ",
                message::length(tolerance),
                ")"
            ]));
        }
    }
    Ok((c, normal))
}

/// A cylinder plate's points must lie within `tolerance` of its cylinder; its "plane" is the
/// axis's point and direction (the plate's own point and normal are set from its chart).
fn on_cylinder(o: &Outline, c: super::Cylinder, tolerance: f64) -> Result<(P, P)> {
    let l = norm(c.axis);
    if !(l > 0.0 && l.is_finite() && c.radius > tolerance && c.radius.is_finite()) {
        return Err(Error::Invalid(format!("plate `{}` has no proper cylinder (an axis and a radius above the tolerance)", o.name)));
    }
    let axis = scale(c.axis, 1.0 / l);
    for lp in &o.loops {
        if lp.len() < 3 {
            return Err(Error::Invalid(format!("a loop of plate `{}` has fewer than 3 points", o.name)));
        }
    }
    for p in o.loops.iter().flatten() {
        let d = sub(*p, c.origin);
        let off = (norm(sub(d, scale(axis, dot(d, axis)))) - c.radius).abs();
        if off > tolerance {
            return Err(Error::invalid(message![
                format!("plate `{}` is off its cylinder: ", o.name),
                message::point(*p),
                " lies ",
                message::length(off),
                " from it (tolerance ",
                message::length(tolerance),
                ")"
            ]));
        }
    }
    Ok((c.origin, axis))
}

/// Points within a tolerance are one: a grid of cells the tolerance wide, each point joining the
/// earliest vertex within the tolerance in its cell or a neighbouring one (input order decides,
/// never hashing).
struct Weld {
    tolerance: f64,
    points: Vec<P>,
    cells: BTreeMap<[i64; 3], Vec<u32>>,
}

impl Weld {
    fn new(tolerance: f64) -> Weld {
        Weld { tolerance, points: Vec::new(), cells: BTreeMap::new() }
    }

    fn cell(&self, p: P) -> [i64; 3] {
        p.map(|x| (x / self.tolerance).floor() as i64)
    }

    fn vertex(&mut self, p: P) -> Result<u32> {
        let c = self.cell(p);
        let mut best: Option<u32> = None;
        for dx in -1..=1 {
            for dy in -1..=1 {
                for dz in -1..=1 {
                    let Some(list) = self.cells.get(&[c[0] + dx, c[1] + dy, c[2] + dz]) else { continue };
                    for &v in list {
                        if self.points.get(v as usize).is_some_and(|&q| dist(p, q) <= self.tolerance) && best.is_none_or(|b| v < b) {
                            best = Some(v);
                        }
                    }
                }
            }
        }
        if let Some(v) = best {
            return Ok(v);
        }
        let v = u32::try_from(self.points.len()).map_err(|_| Error::Limit("too many points".into()))?;
        self.points.push(p);
        self.cells.entry(c).or_default().push(v);
        Ok(v)
    }
}

/// Split boundary segments at foreign vertices within `tolerance`, strictly between their ends,
/// choosing only the uniquely nearest segment of each plate so an acute corner cannot fold back.
fn imprint(vertices: &[P], cycles: Vec<Vec<Vec<u32>>>, tolerance: f64) -> Result<Vec<Vec<Vec<u32>>>> {
    // Vertices sorted by x, for the range of each segment.
    let mut by_x: Vec<u32> = (0..vertices.len() as u32).collect();
    let x = |v: u32| vertices.get(v as usize).map_or(0.0, |p| p[0]);
    by_x.sort_by(|&a, &b| x(a).total_cmp(&x(b)).then(a.cmp(&b)));
    let xs: Vec<f64> = by_x.iter().map(|&v| x(v)).collect();
    let mut work = 0usize;
    let mut out = Vec::with_capacity(cycles.len());
    for loops in cycles {
        // A foreign point near an acute corner can reach both incident edges. Inserting it in
        // both would fold the loop back along an edge; only its uniquely nearest edge receives it.
        // A vertex already on this plate keeps its existing place in the boundary.
        let own: std::collections::HashSet<u32> = loops.iter().flatten().copied().collect();
        struct Projection {
            edge: (usize, usize),
            along: f64,
            distance: f64,
            unique: bool,
        }
        let mut nearest: BTreeMap<u32, Projection> = BTreeMap::new();
        for (l, lp) in loops.iter().enumerate() {
            for k in 0..lp.len() {
                let (a, b) = (at(lp, k)?, at(lp, k + 1)?);
                let (Some(&pa), Some(&pb)) = (vertices.get(a as usize), vertices.get(b as usize)) else {
                    return Err(Error::Failed("vertex index".into()));
                };
                let ab = sub(pb, pa);
                let l2 = dot(ab, ab);
                if !(l2 > 0.0) {
                    continue;
                }
                let (lo, hi) = (pa[0].min(pb[0]) - tolerance, pa[0].max(pb[0]) + tolerance);
                let start = xs.partition_point(|&v| v < lo);
                for (&v, &vx) in by_x.iter().zip(&xs).skip(start) {
                    if vx > hi {
                        break;
                    }
                    work += 1;
                    if work > MAX_IMPRINT_WORK {
                        return Err(Error::Limit("finding the plates' common edges takes too long; give fewer points".into()));
                    }
                    if own.contains(&v) {
                        continue;
                    }
                    let Some(&p) = vertices.get(v as usize) else { continue };
                    let t = dot(sub(p, pa), ab) / l2;
                    if t <= 0.0 || t >= 1.0 {
                        continue;
                    }
                    let distance = dist(p, add(pa, scale(ab, t)));
                    if distance > tolerance {
                        continue;
                    }
                    match nearest.get_mut(&v) {
                        Some(old) if distance < old.distance => *old = Projection { edge: (l, k), along: t, distance, unique: true },
                        Some(old) if distance == old.distance => old.unique = false,
                        Some(_) => {}
                        None => {
                            nearest.insert(v, Projection { edge: (l, k), along: t, distance, unique: true });
                        }
                    }
                }
            }
        }
        let mut on: BTreeMap<(usize, usize), Vec<(f64, u32)>> = BTreeMap::new();
        for (v, p) in nearest {
            if p.unique {
                on.entry(p.edge).or_default().push((p.along, v));
            }
        }
        let mut new_loops = Vec::with_capacity(loops.len());
        for (l, lp) in loops.into_iter().enumerate() {
            let mut split = Vec::with_capacity(lp.len());
            for (k, &a) in lp.iter().enumerate() {
                split.push(a);
                if let Some(mut points) = on.remove(&(l, k)) {
                    points.sort_by(|p, q| p.0.total_cmp(&q.0).then(p.1.cmp(&q.1)));
                    split.extend(points.into_iter().map(|(_, v)| v));
                }
            }
            split.dedup();
            while split.len() > 1 && split.first() == split.last() {
                split.pop();
            }
            new_loops.push(split);
        }
        out.push(new_loops);
    }
    Ok(out)
}

/// A curve while tracing: its vertices in order and its plates.
struct Traced {
    vertices: Vec<u32>,
    plates: Vec<usize>,
}

/// Chain the elementary segments into curves: a curve continues through a vertex with exactly two
/// segments, both used by the same plates, turning by at most [`CORNER_ANGLE`]; it ends anywhere
/// else. A closed chain without such an end starts at its lowest vertex. Open curves start at
/// their lower end vertex; curves come in the order of the first segment (by its vertices) of each.
fn trace(vertices: &[P], uses: &BTreeMap<(u32, u32), Vec<usize>>) -> Result<Vec<Traced>> {
    let mut around: BTreeMap<u32, Vec<(u32, u32)>> = BTreeMap::new();
    for &(a, b) in uses.keys() {
        around.entry(a).or_default().push((a, b));
        around.entry(b).or_default().push((a, b));
    }
    let pos = |v: u32| vertices.get(v as usize).copied().unwrap_or_default();
    let through = |v: u32| -> Option<[(u32, u32); 2]> {
        let segs = around.get(&v)?;
        let [s, t] = segs.as_slice() else { return None };
        if uses.get(s) != uses.get(t) {
            return None;
        }
        let other = |e: &(u32, u32)| if e.0 == v { e.1 } else { e.0 };
        let (d1, d2) = (sub(pos(v), pos(other(s))), sub(pos(other(t)), pos(v)));
        let (n1, n2) = (norm(d1), norm(d2));
        if !(n1 > 0.0 && n2 > 0.0) {
            return None;
        }
        let turn = crate::vec3::atan2(norm(cross(d1, d2)), dot(d1, d2));
        (turn <= CORNER_ANGLE).then_some([*s, *t])
    };
    let mut done: BTreeMap<(u32, u32), ()> = BTreeMap::new();
    let mut curves = Vec::new();
    for (&seg, users) in uses {
        if done.contains_key(&seg) {
            continue;
        }
        // Walk from this segment both ways to the ends.
        let walk = |from: u32, first: (u32, u32)| -> Vec<u32> {
            let mut chain = vec![from];
            let (mut v, mut e) = (from, first);
            let limit = uses.len() + 1;
            for _ in 0..limit {
                let next = if e.0 == v { e.1 } else { e.0 };
                chain.push(next);
                if next == from {
                    break;
                }
                let Some([s, t]) = through(next) else { break };
                e = if s == e { t } else { s };
                v = next;
            }
            chain
        };
        let fwd = walk(seg.0, seg);
        let ring = fwd.len() > 2 && fwd.first() == fwd.last();
        let chain = if ring {
            // A loop of smooth segments: start at its lowest vertex, towards its lower neighbour.
            let ring: Vec<u32> = fwd.iter().take(fwd.len() - 1).copied().collect();
            let n = ring.len();
            let k = (0..n).min_by_key(|&i| ring.get(i).copied().unwrap_or(u32::MAX)).unwrap_or(0);
            let (prev, next) = (ring.get((k + n - 1) % n).copied().unwrap_or(0), ring.get((k + 1) % n).copied().unwrap_or(0));
            let step = |i: usize| if next <= prev { (k + i) % n } else { (k + n - i % n) % n };
            (0..=n).filter_map(|i| ring.get(step(i)).copied()).collect()
        } else {
            // `back` runs seg.1, seg.0, … to the other end: reversed, less seg.0 and seg.1, then
            // `fwd` from seg.0.
            let mut c: Vec<u32> = walk(seg.1, seg).into_iter().rev().collect();
            c.truncate(c.len().saturating_sub(2));
            c.extend(fwd);
            // An open curve starts at its lower end; one closed at a single corner keeps its walk.
            if c.first() > c.last() {
                c.reverse();
            }
            c
        };
        for w in chain.windows(2) {
            done.insert((w[0].min(w[1]), w[0].max(w[1])), ());
        }
        curves.push(Traced { vertices: chain, plates: users.clone() });
    }
    Ok(curves)
}

/// A loop of vertices as uses of curves: rotated to start where a curve starts, then curve by
/// curve.
fn loop_uses(lp: &[u32], curves: &[Traced], by_segment: &BTreeMap<(u32, u32), (usize, usize)>) -> Result<Vec<(usize, bool)>> {
    let n = lp.len();
    let seg = |k: usize| -> Result<(usize, usize)> {
        let (a, b) = (at(lp, k)?, at(lp, k + 1)?);
        by_segment.get(&(a.min(b), a.max(b))).copied().ok_or_else(|| Error::Failed("a loop segment is on no curve".into()))
    };
    // A start: a position whose segment is the first or last of its curve, entered at the curve's
    // end (or a closed curve covering the whole loop).
    let mut start = None;
    for k in 0..n {
        let (c, i) = seg(k)?;
        let Some(curve) = curves.get(c) else { continue };
        let v = at(lp, k)?;
        let len = curve.vertices.len().saturating_sub(1);
        if (i == 0 && curve.vertices.first() == Some(&v)) || (i + 1 == len && curve.vertices.last() == Some(&v)) {
            start = Some(k);
            break;
        }
    }
    let Some(start) = start else {
        return Err(Error::Failed("a loop has no curve end".into()));
    };
    let mut out = Vec::new();
    let mut k = 0;
    while k < n {
        let (c, _) = seg(start + k)?;
        let curve = curves.get(c).ok_or_else(|| Error::Failed("curve index".into()))?;
        let v = at(lp, start + k)?;
        let len = curve.vertices.len().saturating_sub(1);
        let forward = curve.vertices.first() == Some(&v) && curve.vertices.get(1).copied() == Some(at(lp, start + k + 1)?);
        // Check the loop runs along the whole curve.
        for i in 0..len {
            let expect = if forward { curve.vertices.get(i) } else { curve.vertices.get(len - i) };
            if expect.copied() != Some(at(lp, start + k + i)?) {
                return Err(Error::Failed("a loop leaves a curve in its middle".into()));
            }
        }
        out.push((c, forward));
        k += len.max(1);
    }
    if k != n {
        return Err(Error::Failed("a loop's curves do not close it".into()));
    }
    Ok(out)
}

/// The free curves that lie on another plate away from its boundary: the middle of the curve's
/// middle segment within `tolerance` of that plate's plane and inside its outline (not in a hole).
fn unjoined(complex: &PlateComplex, outlines: &[Outline], tolerance: f64) -> Vec<Unjoined> {
    let mut out = Vec::new();
    for (c, curve) in complex.curves.iter().enumerate() {
        let [own] = curve.plates.as_slice() else { continue };
        let k = curve.points.len() / 2;
        let (Some(&a), Some(&b)) = (curve.points.get(k.saturating_sub(1)), curve.points.get(k.max(1))) else { continue };
        let m = scale(add(a, b), 0.5);
        for (p, plate) in complex.plates.iter().enumerate() {
            if p == *own || plate.off_surface(m) > tolerance {
                continue;
            }
            let Some(o) = outlines.get(p) else { continue };
            let q = plate.coords(m);
            let inside = |lp: &Vec<P>| winding(&lp.iter().map(|&x| plate.coords(x)).collect::<Vec<_>>(), q);
            let mut loops = o.loops.iter();
            if loops.next().is_some_and(inside) && !loops.any(inside) {
                out.push(Unjoined { curve: c, plate: p });
            }
        }
    }
    out
}

/// Whether `q` is inside the polygon (crossing number; a warning's test, not a meshing decision).
fn winding(poly: &[[f64; 2]], q: [f64; 2]) -> bool {
    let mut inside = false;
    let n = poly.len();
    for i in 0..n {
        let (Some(a), Some(b)) = (poly.get(i), poly.get((i + 1) % n)) else { continue };
        if (a[1] > q[1]) != (b[1] > q[1]) {
            let x = a[0] + (q[1] - a[1]) / (b[1] - a[1]) * (b[0] - a[0]);
            if q[0] < x {
                inside = !inside;
            }
        }
    }
    inside
}

#[cfg(test)]
mod imprint_tests {
    use super::*;

    #[test]
    fn an_equidistant_foreign_point_is_not_assigned_to_either_boundary() {
        let vertices = [[0.0, 0.0, 0.0], [10.0, 0.0, 0.0], [10.0, 0.15, 0.0], [0.0, 0.15, 0.0], [5.0, 0.075, 0.0]];
        let cycles = vec![vec![vec![0, 1, 2, 3]]];
        assert_eq!(imprint(&vertices, cycles.clone(), 0.1).unwrap(), cycles);
    }
}
