//! Plates split where another plate stands on them: a wall standing on the middle of a floor has
//! its foot on the floor's plane, inside the floor. The floor is split along the line of the foot,
//! extended to the floor's outline both ways (the split line an analyst draws), so the wall and the
//! two halves of the floor share the foot's curve, as at any T joint.
//!
//! Only straight feet are followed, and only a plate the extended line crosses from outline to
//! outline without meeting a hole is split; anything else is left to the unjoined report.

use super::plates::Outline;
use crate::vec3::{P, add, cross, dist, dot, norm, scale, sub};

/// The most splits of one complex.
const MAX_SPLITS: usize = 10_000;

/// `outlines` with every plate split along the straight edges of other plates that lie on it;
/// each piece keeps its plate's name.
pub(crate) fn split_on_feet(outlines: &[Outline], tolerance: f64, min_width: f64) -> (Vec<Outline>, Vec<super::SkippedFoot>) {
    let mut plates: Vec<Outline> = outlines.to_vec();
    let mut skipped: Vec<super::SkippedFoot> = Vec::new();
    // A bend's seam first: a panel a rolled plate's end lies on is split along the whole seam.
    if outlines.iter().any(|o| o.cylinder.is_some()) {
        split_on_seams(&mut plates, outlines, tolerance, min_width);
    }
    // The straight edges of every plate, as candidate feet.
    let feet: Vec<(usize, P, P)> = outlines
        .iter()
        .enumerate()
        .filter(|(_, o)| o.cylinder.is_none())
        .flat_map(|(i, o)| o.loops.iter().flat_map(move |lp| (0..lp.len()).filter_map(move |k| Some((i, *lp.get(k)?, *lp.get((k + 1) % lp.len())?)))))
        .filter(|(_, a, b)| dist(*a, *b) > tolerance)
        .collect();
    let mut splits = 0usize;
    let mut changed = true;
    while changed && splits < MAX_SPLITS {
        changed = false;
        'plates: for p in 0..plates.len() {
            let Some(plate) = plates.get(p) else { continue };
            if plate.cylinder.is_some() {
                continue;
            }
            let Some((c, n)) = plane(plate) else { continue };
            for &(owner, a, b) in &feet {
                if plate_owner(outlines, &plates, p) == Some(owner) {
                    continue;
                }
                if dot(sub(a, c), n).abs() > tolerance || dot(sub(b, c), n).abs() > tolerance {
                    continue;
                }
                let Some(mut candidates) = split_candidates(plate, a, b, n, tolerance) else { continue };
                let cut = candidates.find(|(first, second)| {
                    // A sliver is not cut, but another material interval of the same foot may fit.
                    let width = piece_width(first, n).min(piece_width(second, n));
                    if width >= min_width {
                        return true;
                    }
                    let at = scale(add(a, b), 0.5);
                    let by = outlines.get(owner).map(|o| o.name.clone()).unwrap_or_default();
                    if !skipped.iter().any(|x| x.plate == plate.name && x.by == by && dist(x.at, at) <= tolerance) {
                        skipped.push(super::SkippedFoot { plate: plate.name.clone(), by, at, width });
                    }
                    false
                });
                drop(candidates);
                let Some((first, second)) = cut else { continue };
                plates.splice(p..=p, [first, second]);
                splits += 1;
                changed = true;
                break 'plates;
            }
        }
    }
    // Pieces of one part are named as a split face's pieces are, `name#0`, `name#1`, … by the part's
    // name before any `#` (pieces of pieces too), so the part's name selects them all.
    let base = |n: &str| n.split('#').next().unwrap_or(n).to_string();
    let mut counts: std::collections::BTreeMap<String, usize> = std::collections::BTreeMap::new();
    for x in &plates {
        *counts.entry(base(&x.name)).or_default() += 1;
    }
    let mut next: std::collections::BTreeMap<String, usize> = std::collections::BTreeMap::new();
    for x in plates.iter_mut() {
        let b = base(&x.name);
        if counts.get(&b).copied().unwrap_or(0) > 1 {
            let k = next.entry(b.clone()).or_default();
            x.name = format!("{b}#{k}");
            *k += 1;
        } else {
            x.name = b;
        }
    }
    (plates, skipped)
}

/// The average width of a piece: twice its area over its perimeter (a strip's width, half a
/// needle's base).
fn piece_width(o: &Outline, n: P) -> f64 {
    let Some(outer) = o.loops.first() else { return 0.0 };
    let m = outer.len();
    if m < 3 {
        return 0.0;
    }
    let c = outer[0];
    let mut sum = [0.0; 3];
    let mut perimeter = 0.0;
    for k in 0..m {
        let (p, q) = (outer[k], outer[(k + 1) % m]);
        sum = add(sum, cross(sub(p, c), sub(q, c)));
        perimeter += dist(p, q);
    }
    let holes: f64 = o.loops.iter().skip(1).map(|h| h.windows(2).map(|w| dist(w[0], w[1])).sum::<f64>()).sum();
    let area = 0.5 * dot(sum, n).abs();
    if perimeter + holes > 0.0 { 2.0 * area / (perimeter + holes) } else { 0.0 }
}

/// The most seam splits of one complex.
const MAX_SEAMS: usize = 1000;

/// Panels split along bends' seams: on a planar plate, the edges of other plates that lie on it
/// (inside it) make a graph; from each edge of a bend (a cylinder plate) the seam runs on both ways
/// through it, the straightest way at a junction (else the way whose end is nearer the outline),
/// to the plate's outline, or from a loose end straight on to it; the plate is split along it.
fn split_on_seams(plates: &mut Vec<Outline>, outlines: &[Outline], tolerance: f64, min_width: f64) {
    let mut splits = 0usize;
    let mut changed = true;
    while changed && splits < MAX_SEAMS {
        changed = false;
        for p in 0..plates.len() {
            let Some(plate) = plates.get(p) else { continue };
            if plate.cylinder.is_some() {
                continue;
            }
            let Some((c, n)) = plane(plate) else { continue };
            let Some(owner) = plate_owner(outlines, plates, p) else { continue };
            let Some(path) = seam(plate, c, n, outlines, owner, tolerance) else { continue };
            let Some((first, second)) = split_along(plate, &path, n, tolerance) else { continue };
            if piece_width(&first, n).min(piece_width(&second, n)) < min_width {
                continue;
            }
            plates.splice(p..=p, [first, second]);
            splits += 1;
            changed = true;
            break;
        }
    }
}

/// A plate's plane coordinates about `c` with normal `n`.
fn frame(n: P) -> (P, P) {
    let k = if n[0].abs() < 0.9 { [1.0, 0.0, 0.0] } else { [0.0, 1.0, 0.0] };
    let e1 = {
        let v = cross(n, k);
        scale(v, 1.0 / norm(v))
    };
    (e1, cross(n, e1))
}

/// The seam through a bend's edge on `plate`, as a polyline from the outline to the outline, or
/// none.
fn seam(plate: &Outline, c: P, n: P, outlines: &[Outline], owner: usize, tolerance: f64) -> Option<Vec<P>> {
    let outer = plate.loops.first()?;
    // The other plates' edges on the plate (both ends on its plane, the middle inside it).
    let mut segs: Vec<(P, P, bool)> = Vec::new();
    for (i, o) in outlines.iter().enumerate() {
        if i == owner {
            continue;
        }
        for lp in &o.loops {
            for k in 0..lp.len() {
                let (a, b) = (*lp.get(k)?, *lp.get((k + 1) % lp.len())?);
                if dist(a, b) <= tolerance || dot(sub(a, c), n).abs() > tolerance || dot(sub(b, c), n).abs() > tolerance {
                    continue;
                }
                let mid = scale(add(a, b), 0.5);
                if !inside(outer, mid, n) || plate.loops.iter().skip(1).any(|h| inside(h, mid, n)) || on_outline(outer, mid, tolerance) {
                    continue;
                }
                segs.push((a, b, o.cylinder.is_some()));
            }
        }
    }
    let seed = segs.iter().position(|s| s.2)?;
    // Nodes: the ends, welded.
    let mut nodes: Vec<P> = Vec::new();
    let mut node = |q: P| -> usize {
        if let Some(i) = nodes.iter().position(|&x| dist(x, q) <= tolerance) {
            i
        } else {
            nodes.push(q);
            nodes.len() - 1
        }
    };
    let edges: Vec<(usize, usize)> = segs.iter().map(|&(a, b, _)| (node(a), node(b))).collect();
    let (sa, sb) = *edges.get(seed)?;
    let on_edge = |q: P| on_outline(outer, q, tolerance) || plate.loops.iter().skip(1).any(|h| on_outline(h, q, tolerance));
    // Walk on from `at`, having come along edge `from`, to the outline: the nodes passed, and the
    // point on the outline it ends at.
    let walk = |start: usize, from: usize| -> Option<(Vec<usize>, Option<P>)> {
        let mut at = start;
        let mut came = from;
        let mut used = vec![false; edges.len()];
        if let Some(u) = used.get_mut(from) {
            *u = true;
        }
        let mut passed = vec![start];
        for _ in 0..edges.len() + 1 {
            let here = *nodes.get(at)?;
            if on_edge(here) {
                return Some((passed, None));
            }
            let (ca, cb) = *edges.get(came)?;
            let prev = *nodes.get(if ca == at { cb } else { ca })?;
            let d = sub(here, prev);
            let dn = norm(d);
            let next: Vec<(usize, usize, f64)> = edges
                .iter()
                .enumerate()
                .filter(|&(e, &(x, y))| !used.get(e).copied().unwrap_or(true) && (x == at || y == at))
                .filter_map(|(e, &(x, y))| {
                    let other = if x == at { y } else { x };
                    let v = sub(*nodes.get(other)?, here);
                    let vn = norm(v);
                    (dn > 0.0 && vn > 0.0).then(|| (e, other, dot(d, v) / (dn * vn)))
                })
                .collect();
            if next.is_empty() {
                // A loose end: straight on to the outline.
                let hit = ray_to_outline(outer, here, scale(d, 1.0 / dn), n)?;
                return Some((passed, Some(hit)));
            }
            let best = next.iter().map(|x| x.2).fold(f64::NEG_INFINITY, f64::max);
            let pick = next.iter().filter(|x| x.2 >= best - STRAIGHT_TIE).min_by(|a, b| {
                let da = nodes.get(a.1).map_or(f64::INFINITY, |&q| distance_to_outline(outer, q));
                let db = nodes.get(b.1).map_or(f64::INFINITY, |&q| distance_to_outline(outer, q));
                da.total_cmp(&db)
            })?;
            if let Some(u) = used.get_mut(pick.0) {
                *u = true;
            }
            came = pick.0;
            at = pick.1;
            passed.push(at);
        }
        None
    };
    let (back, back_end) = walk(sa, seed)?;
    let (fore, fore_end) = walk(sb, seed)?;
    // The seam: from one end through the seed edge to the other.
    let mut path: Vec<P> = Vec::new();
    if let Some(q) = back_end {
        path.push(q);
    }
    for &i in back.iter().rev() {
        path.push(*nodes.get(i)?);
    }
    for &i in &fore {
        path.push(*nodes.get(i)?);
    }
    if let Some(q) = fore_end {
        path.push(q);
    }
    path.dedup_by(|x, y| dist(*x, *y) <= tolerance);
    (path.len() >= 2).then_some(path)
}

/// Turns within this cosine of the straightest are as straight.
const STRAIGHT_TIE: f64 = 1e-6; // unit-factors: a cosine

/// The first point of the outline the ray from `q` along `d` (in the plane) meets.
fn ray_to_outline(outer: &[P], q: P, d: P, n: P) -> Option<P> {
    let (e1, e2) = frame(n);
    let to2 = |p: P| [dot(sub(p, q), e1), dot(sub(p, q), e2)];
    let dir = [dot(d, e1), dot(d, e2)];
    let m = outer.len();
    let mut best: Option<f64> = None;
    for k in 0..m {
        let (a, b) = (to2(*outer.get(k)?), to2(*outer.get((k + 1) % m)?));
        let e = [b[0] - a[0], b[1] - a[1]];
        let den = dir[0] * e[1] - dir[1] * e[0];
        if den.abs() <= f64::EPSILON * (norm([e[0], e[1], 0.0]) + 1.0) {
            continue;
        }
        let t = (a[0] * e[1] - a[1] * e[0]) / den;
        let u = (a[0] * dir[1] - a[1] * dir[0]) / den;
        if t > 0.0 && (0.0..=1.0).contains(&u) && best.is_none_or(|x| t < x) {
            best = Some(t);
        }
    }
    best.map(|t| add(q, scale(d, t)))
}

/// How far `q` is from the polygon's outline.
fn distance_to_outline(poly: &[P], q: P) -> f64 {
    let m = poly.len();
    (0..m)
        .map(|k| {
            let (a, b) = (poly[k], poly[(k + 1) % m]);
            let ab = sub(b, a);
            let l2 = dot(ab, ab);
            let t = if l2 > 0.0 { (dot(sub(q, a), ab) / l2).clamp(0.0, 1.0) } else { 0.0 };
            dist(q, add(a, scale(ab, t)))
        })
        .fold(f64::INFINITY, f64::min)
}

/// The plate split along `path` (a polyline from its outer loop to its outer loop, inside it): two
/// outlines, each the outer loop's part from one end of the path to the other and the path back;
/// holes and hard points go with the piece they are inside.
fn split_along(plate: &Outline, path: &[P], n: P, tolerance: f64) -> Option<(Outline, Outline)> {
    let outer = plate.loops.first()?;
    let m = outer.len();
    let (&start, &end) = (path.first()?, path.last()?);
    // Where each end lies on the outer loop: the edge, and whether it is that edge's first point.
    let place = |q: P| -> Option<usize> {
        (0..m).find(|&k| {
            let (a, b) = (outer[k], outer[(k + 1) % m]);
            let ab = sub(b, a);
            let l2 = dot(ab, ab);
            let t = if l2 > 0.0 { (dot(sub(q, a), ab) / l2).clamp(0.0, 1.0) } else { 0.0 };
            dist(q, add(a, scale(ab, t))) <= tolerance
        })
    };
    let (i, j) = (place(start)?, place(end)?);
    if i == j || dist(start, end) <= tolerance {
        return None;
    }
    // Outer loop from after `from`'s edge start up to `to`'s edge start.
    let walk = |from: usize, to: usize| -> Vec<P> {
        let mut v = Vec::new();
        let mut k = (from + 1) % m;
        for _ in 0..m {
            v.push(outer[k]);
            if k == to {
                break;
            }
            k = (k + 1) % m;
        }
        v
    };
    let inner: Vec<P> = path.iter().skip(1).take(path.len().saturating_sub(2)).copied().collect();
    // Piece one: start → outer (i+1 ..= j) → end → path back to start.
    let mut first = vec![start];
    first.extend(walk(i, j));
    first.push(end);
    first.extend(inner.iter().rev().copied());
    // Piece two: end → outer (j+1 ..= i) → start → path on to end.
    let mut second = vec![end];
    second.extend(walk(j, i));
    second.push(start);
    second.extend(inner.iter().copied());
    for lp in [&mut first, &mut second] {
        lp.dedup_by(|p, q| dist(*p, *q) <= tolerance);
        while lp.len() > 1 && lp.first().zip(lp.last()).is_some_and(|(f, l)| dist(*f, *l) <= tolerance) {
            lp.pop();
        }
        if lp.len() < 3 {
            return None;
        }
    }
    // Both pieces run as the plate did (counterclockwise about its normal) and cover it.
    let area = |lp: &[P]| -> f64 {
        let k = lp.len();
        let o = lp.first().copied().unwrap_or_default();
        let mut sum = [0.0; 3];
        for q in 0..k {
            sum = add(sum, cross(sub(lp[q], o), sub(lp[(q + 1) % k], o)));
        }
        0.5 * dot(sum, n)
    };
    let (a1, a2, a0) = (area(&first), area(&second), area(outer));
    if !(a1 > 0.0 && a2 > 0.0) || (a1 + a2 - a0).abs() > SPLIT_AREA * a0.abs() {
        return None;
    }
    let mut a_loops = vec![first.clone()];
    let mut b_loops = vec![second.clone()];
    for h in plate.loops.iter().skip(1) {
        let q = h.first().copied().unwrap_or_default();
        if inside(&first, q, n) {
            a_loops.push(h.clone());
        } else {
            b_loops.push(h.clone());
        }
    }
    let (pa, pb): (Vec<P>, Vec<P>) = plate.points.iter().partition(|&&q| inside(&first, q, n));
    Some((
        Outline { name: plate.name.clone(), loops: a_loops, points: pa, cylinder: None },
        Outline { name: plate.name.clone(), loops: b_loops, points: pb, cylinder: None },
    ))
}

/// The two pieces of a seam split cover the plate within this fraction of its area.
const SPLIT_AREA: f64 = 1e-6; // unit-factors: relative to the plate's area

/// Which input outline a piece came from (by name and plane: pieces keep their plate's name).
fn plate_owner(outlines: &[Outline], plates: &[Outline], p: usize) -> Option<usize> {
    let piece = plates.get(p)?;
    outlines.iter().position(|o| o.name == piece.name)
}

/// A point of a plate's plane and its unit normal (Newell's method on the outer loop).
fn plane(o: &Outline) -> Option<(P, P)> {
    let outer = o.loops.first()?;
    let n = outer.len() as f64;
    let c = scale(outer.iter().fold([0.0; 3], |s, &p| add(s, p)), 1.0 / n);
    let mut normal = [0.0; 3];
    for (k, &a) in outer.iter().enumerate() {
        let b = *outer.get((k + 1) % outer.len())?;
        normal = add(normal, cross(sub(a, c), sub(b, c)));
    }
    let l = norm(normal);
    (l > 0.0).then(|| (c, scale(normal, 1.0 / l)))
}

/// Interior chords touched by the finite foot, in order along it, without crossing a hole.
/// Each chord cuts two pieces; the caller repeats on the remaining pieces, so notches need no
/// separate polygon-cutting mechanism.
fn split_candidates(plate: &Outline, a: P, b: P, n: P, tolerance: f64) -> Option<impl Iterator<Item = (Outline, Outline)> + '_> {
    let outer = plate.loops.first()?;
    let d = sub(b, a);
    let len = norm(d);
    if !(len > tolerance) {
        return None;
    }
    let u = scale(d, 1.0 / len);
    // The side of a point: its signed distance from the line in the plane.
    let w = cross(n, u);
    let side = |p: P| dot(sub(p, a), w);
    // Holes must lie wholly on one side.
    for h in plate.loops.iter().skip(1) {
        let (lo, hi) = h.iter().map(|&p| side(p)).fold((f64::INFINITY, f64::NEG_INFINITY), |(l, h), s| (l.min(s), h.max(s)));
        if lo < tolerance && hi > -tolerance {
            return None;
        }
    }
    // The crossings of the outer loop: edges whose ends are on opposite sides (vertices on the line
    // count as crossings at themselves).
    let m = outer.len();
    let mut cuts: Vec<(usize, P)> = Vec::new();
    for k in 0..m {
        let (p, q) = (*outer.get(k)?, *outer.get((k + 1) % m)?);
        let (sp, sq) = (side(p), side(q));
        if sp.abs() <= tolerance {
            cuts.push((k, p));
        } else if (sp > tolerance && sq < -tolerance) || (sp < -tolerance && sq > tolerance) {
            let t = sp / (sp - sq);
            cuts.push((k, add(p, scale(sub(q, p), t))));
        }
    }
    let along = |p: P| dot(sub(p, a), u);
    cuts.sort_by(|x, y| along(x.1).total_cmp(&along(y.1)));
    cuts.dedup_by(|x, y| dist(x.1, y.1) <= tolerance);
    let chords: Vec<_> = cuts
        .windows(2)
        .filter_map(|pair| {
            let (x, y) = (pair[0].1, pair[1].1);
            // Only the material intervals actually touched by the foot are cut, never a notch gap
            // or a remote lobe reached by the infinite extension of an unrelated foot.
            let overlap = along(y).min(len) - along(x).max(0.0);
            let mid = scale(add(x, y), 0.5);
            (overlap > tolerance && inside(outer, mid, n) && !on_outline(outer, mid, tolerance)).then_some((pair[0], pair[1]))
        })
        .collect();
    Some(chords.into_iter().filter_map(move |((i, x), (j, y))| {
        // Two loops: x → outer[i+1..=j] → y, and y → outer[j+1..=i] → x (indices modulo m).
        let walk = |from: usize, to: usize| -> Vec<P> {
            let mut v = Vec::new();
            let mut k = (from + 1) % m;
            for _ in 0..m {
                if let Some(&p) = outer.get(k) {
                    v.push(p);
                }
                if k == to {
                    break;
                }
                k = (k + 1) % m;
            }
            v
        };
        let mut first = vec![x];
        first.extend(walk(i, j));
        first.push(y);
        let mut second = vec![y];
        second.extend(walk(j, i));
        second.push(x);
        for lp in [&mut first, &mut second] {
            lp.dedup_by(|p, q| dist(*p, *q) <= tolerance);
            while lp.len() > 1 && lp.first().zip(lp.last()).is_some_and(|(f, l)| dist(*f, *l) <= tolerance) {
                lp.pop();
            }
        }
        if first.len() < 3 || second.len() < 3 {
            return None;
        }
        // With several line crossings, the other piece can occupy both half-planes. Assign holes
        // and hard points by the actual polygon, not by their side of the infinite cutting line.
        let first_has = |p: P| inside(&first, p, n);
        let mut a_loops = vec![first.clone()];
        let mut b_loops = vec![second];
        for h in plate.loops.iter().skip(1) {
            if h.first().is_some_and(|&p| first_has(p)) {
                a_loops.push(h.clone());
            } else {
                b_loops.push(h.clone());
            }
        }
        let (pa, pb): (Vec<P>, Vec<P>) = plate.points.iter().partition(|&&p| first_has(p));
        Some((
            Outline { name: plate.name.clone(), loops: a_loops, points: pa, cylinder: None },
            Outline { name: plate.name.clone(), loops: b_loops, points: pb, cylinder: None },
        ))
    }))
}

/// Whether `q` (on the polygon's plane, normal `n`) is inside it: the winding of the polygon round
/// it, in the plane's own coordinates (a layout choice, never a validity decision).
fn inside(poly: &[P], q: P, n: P) -> bool {
    let e1 = {
        let k = if n[0].abs() < 0.9 { [1.0, 0.0, 0.0] } else { [0.0, 1.0, 0.0] };
        let v = cross(n, k);
        scale(v, 1.0 / norm(v))
    };
    let e2 = cross(n, e1);
    let to2 = |p: P| [dot(sub(p, q), e1), dot(sub(p, q), e2)];
    let pts: Vec<[f64; 2]> = poly.iter().map(|&p| to2(p)).collect();
    let mut wind = false;
    let m = pts.len();
    for k in 0..m {
        let (a, b) = (pts[k], pts[(k + 1) % m]);
        if (a[1] > 0.0) != (b[1] > 0.0) {
            let x = a[0] - a[1] * (b[0] - a[0]) / (b[1] - a[1]);
            if x > 0.0 {
                wind = !wind;
            }
        }
    }
    wind
}

/// Whether `q` lies within `tolerance` of the polygon's outline.
fn on_outline(poly: &[P], q: P, tolerance: f64) -> bool {
    let m = poly.len();
    (0..m).any(|k| {
        let (a, b) = (poly[k], poly[(k + 1) % m]);
        let ab = sub(b, a);
        let l2 = dot(ab, ab);
        let t = if l2 > 0.0 { (dot(sub(q, a), ab) / l2).clamp(0.0, 1.0) } else { 0.0 };
        dist(q, add(a, scale(ab, t))) <= tolerance
    })
}
