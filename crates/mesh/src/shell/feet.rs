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
pub(crate) fn split_on_feet(outlines: &[Outline], tolerance: f64) -> Vec<Outline> {
    let mut plates: Vec<Outline> = outlines.to_vec();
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
                let Some((first, second)) = split(plate, a, b, n, tolerance) else { continue };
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
    plates
}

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

/// The plate split along the line through `a` and `b` (on its plane), when the foot `ab` lies
/// inside it, away from its outline, and the line crosses the outer loop exactly twice and no hole.
fn split(plate: &Outline, a: P, b: P, n: P, tolerance: f64) -> Option<(Outline, Outline)> {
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
    // The foot's middle must lie inside the plate (not on its outline).
    let mid = scale(add(a, b), 0.5);
    if !inside(outer, mid, n) || plate.loops.iter().skip(1).any(|h| inside(h, mid, n)) {
        return None;
    }
    if on_outline(outer, mid, tolerance) {
        return None;
    }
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
    let [(i, x), (j, y)] = cuts.as_slice() else { return None };
    let (i, j, x, y) = (*i, *j, *x, *y);
    if dist(x, y) <= tolerance {
        return None;
    }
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
    // Holes go with the piece on their side.
    let mut a_loops = vec![first.clone()];
    let mut b_loops = vec![second.clone()];
    let side_first = first.iter().map(|&p| side(p)).find(|s| s.abs() > tolerance).unwrap_or(0.0);
    for h in plate.loops.iter().skip(1) {
        let s = h.first().map_or(0.0, |&p| side(p));
        if (s > 0.0) == (side_first > 0.0) {
            a_loops.push(h.clone());
        } else {
            b_loops.push(h.clone());
        }
    }
    let (pa, pb): (Vec<P>, Vec<P>) = plate.points.iter().partition(|&&p| (side(p) > 0.0) == (side_first > 0.0));
    Some((
        Outline { name: plate.name.clone(), loops: a_loops, points: pa, cylinder: None },
        Outline { name: plate.name.clone(), loops: b_loops, points: pb, cylinder: None },
    ))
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
