//! Points along a named edge at fractions of its length, on the B-rep's own curves
//! (`geometry.edge.sample`): where a pre-processor samples a line to place connections and hinge
//! axes, which a tolerance of a micrometre must find on the edge.
//!
//! A named edge ([`Edge`], from the tessellation) is matched to the record's edges it runs
//! along: one or a chain of them whose ends and midpoints lie on its polyline, in order, end to
//! end, from its start to its end. On those curves the arc length is measured by adaptive chords
//! (a chord kept once its two halves add up to it within [`ARC_TOLERANCE`]), each fraction's
//! point found by its arc length and evaluated on the curve, with the curve's unit tangent there.
//! An edge no record curve runs along -- a cut of a face split or a partition, a mesh body's
//! edge -- is sampled on its polyline from a tessellation at [`FINE_CHORD`] instead, and said not
//! to be exact.

use solidcraft_kernel_api::eval::CurveEval;

use crate::{Edge, Result, Shape};

/// The arc-length agreement of a chord and its halves, mm.
pub const ARC_TOLERANCE: f64 = 1e-9;
/// The chord of the fine tessellation an edge without a record curve is sampled on, mm.
pub const FINE_CHORD: f64 = 1e-4;
/// Deepest bisection of one curve piece.
const MAX_DEPTH: u32 = 40;

/// One edge's samples, in the geometry's millimetres.
#[derive(Debug, Clone, PartialEq)]
pub struct EdgeSamples {
    pub length: f64,
    pub points: Vec<[f64; 3]>,
    /// The unit tangent at each point, along the edge from its start.
    pub tangents: Vec<[f64; 3]>,
    /// On the record's curves; false on a fine polyline.
    pub exact: bool,
}

/// A piece of a record curve along the edge: its parameter at the edge's start side and end side
/// and its arc-length table (parameter, length from the piece's start side).
struct Piece {
    eval: Box<dyn CurveEval>,
    table: Vec<(f64, f64)>,
    reversed: bool,
}

impl Piece {
    fn length(&self) -> f64 {
        self.table.last().map_or(0.0, |t| t.1)
    }

    /// The parameter `s` along it from its start side, between the table's nodes linearly.
    fn at(&self, s: f64) -> f64 {
        let k = self.table.partition_point(|n| n.1 < s).clamp(1, self.table.len() - 1);
        let (a, b) = (self.table[k - 1], self.table[k]);
        if b.1 > a.1 { a.0 + (b.0 - a.0) * (s - a.1) / (b.1 - a.1) } else { a.0 }
    }
}

/// A curve's point at `t` as an array.
fn at(eval: &dyn CurveEval, t: f64) -> Option<[f64; 3]> {
    eval.point(t).map(|p| [p.x, p.y, p.z])
}
fn dist(p: [f64; 3], q: [f64; 3]) -> f64 {
    ((p[0] - q[0]).powi(2) + (p[1] - q[1]).powi(2) + (p[2] - q[2]).powi(2)).sqrt()
}

/// The arc-length table of `eval` from `t0` to `t1` (either order), by adaptive chords.
fn arc_table(eval: &dyn CurveEval, t0: f64, t1: f64) -> Option<Vec<(f64, f64)>> {
    fn split(eval: &dyn CurveEval, a: f64, b: f64, pa: [f64; 3], pb: [f64; 3], depth: u32, out: &mut Vec<(f64, f64)>) -> Option<()> {
        let m = 0.5 * (a + b);
        let pm = at(eval, m)?;
        let (whole, halves) = (dist(pa, pb), dist(pa, pm) + dist(pm, pb));
        if depth >= MAX_DEPTH || (halves - whole).abs() <= ARC_TOLERANCE {
            let s = out.last().map_or(0.0, |n| n.1);
            out.push((m, s + dist(pa, pm)));
            out.push((b, s + halves));
            return Some(());
        }
        split(eval, a, m, pa, pm, depth + 1, out)?;
        split(eval, m, b, pm, pb, depth + 1, out)
    }
    let mut out = vec![(t0, 0.0)];
    // at least eight pieces, so a closed curve is not one chord of length zero
    let n = 8;
    for i in 0..n {
        let (x, y) = (t0 + (t1 - t0) * i as f64 / n as f64, t0 + (t1 - t0) * (i + 1) as f64 / n as f64);
        split(eval, x, y, at(eval, x)?, at(eval, y)?, 0, &mut out)?;
    }
    Some(out)
}

/// The distance from `p` to the polyline, and how far along it the nearest point is.
fn on_polyline(points: &[[f64; 3]], p: [f64; 3]) -> (f64, f64) {
    let (mut best, mut at, mut run) = (f64::INFINITY, 0.0, 0.0);
    for w in points.windows(2) {
        let (q0, q1) = (w[0], w[1]);
        let d = [q1[0] - q0[0], q1[1] - q0[1], q1[2] - q0[2]];
        let l2 = d[0] * d[0] + d[1] * d[1] + d[2] * d[2];
        let t = if l2 > 0.0 { (((p[0] - q0[0]) * d[0] + (p[1] - q0[1]) * d[1] + (p[2] - q0[2]) * d[2]) / l2).clamp(0.0, 1.0) } else { 0.0 };
        let q = [q0[0] + t * d[0], q0[1] + t * d[1], q0[2] + t * d[2]];
        let e = dist(p, q);
        if e < best {
            best = e;
            at = run + t * l2.sqrt();
        }
        run += l2.sqrt();
    }
    (best, at)
}

impl Shape {
    /// The points at `fractions` (0..=1) of `edge`'s length from its start, with the unit tangents
    /// there ([`EdgeSamples`]); see the module docs.
    pub fn sample_edge(&self, edge: &Edge, fractions: &[f64]) -> Result<EdgeSamples> {
        if let Some(pieces) = self.record_pieces(edge) {
            return Ok(sample_pieces(&pieces, fractions));
        }
        // No record curve along it: a fine tessellation's polyline of the same name.
        let fine = self.tessellate(FINE_CHORD).ok().and_then(|m| self.edges_of(&m).into_iter().find(|e| e.name == edge.name));
        let points = fine.map_or_else(|| edge.points.clone(), |e| e.points);
        Ok(sample_polyline(&points, fractions))
    }

    /// The record's curve pieces `edge` runs along, start to end; `None` when they do not cover it.
    fn record_pieces(&self, edge: &Edge) -> Option<Vec<Piece>> {
        if self.body.is_mesh() || edge.points.len() < 2 {
            return None;
        }
        let record = self.body.record();
        let size = self.body.size();
        let tol = (size * crate::edges::EDGE_TOLERANCE).max(1e-6) * 2.0 + record.tolerance;
        let p = &edge.points;
        let total: f64 = p.windows(2).map(|w| dist(w[0], w[1])).sum();
        let closed = dist(p[0], p[p.len() - 1]) <= tol;
        let (mut lo, mut hi) = ([f64::INFINITY; 3], [f64::NEG_INFINITY; 3]);
        for q in p {
            for k in 0..3 {
                lo[k] = lo[k].min(q[k] - tol);
                hi[k] = hi[k].max(q[k] + tol);
            }
        }
        let inside = |q: [f64; 3]| (0..3).all(|k| q[k] >= lo[k] && q[k] <= hi[k]);
        // (start position along the polyline, end position, piece)
        let mut found: Vec<(f64, f64, Piece)> = Vec::new();
        for e in &record.edges {
            let curve = e.nurbs.as_ref().unwrap_or(&e.curve);
            let Ok(eval) = solidcraft_kernel::record_eval::record_curve(curve) else { continue };
            let eval: Box<dyn CurveEval> = Box::new(eval);
            let [t0, t1] = e.interval;
            let (Some(pa), Some(pb), Some(pm)) = (at(&*eval, t0), at(&*eval, t1), at(&*eval, 0.5 * (t0 + t1))) else { continue };
            if !(inside(pa) && inside(pb) && inside(pm)) {
                continue;
            }
            let ((da, sa), (db, sb), (dm, _)) = (on_polyline(p, pa), on_polyline(p, pb), on_polyline(p, pm));
            if da > tol || db > tol || dm > tol {
                continue;
            }
            let ring = dist(pa, pb) <= tol;
            if ring && !closed {
                continue;
            }
            // which way the piece runs along the edge: by a first small step from its start (on a
            // closed edge a step across the start wraps round)
            let Some(q) = at(&*eval, t0 + 1e-3 * (t1 - t0)) else { continue };
            let sq = on_polyline(p, q).1;
            let mut forward = sq > sa;
            if closed && (sq - sa).abs() > 0.5 * total {
                forward = !forward;
            }
            let reversed = !forward;
            let (mut s0, mut s1) = if ring { (0.0, total) } else if reversed { (sb, sa) } else { (sa, sb) };
            // a closed edge's start and end are one point: a piece ending there ends at the end
            if closed && !ring {
                if s1 <= s0 && s1 <= tol {
                    s1 = total;
                }
                if s0 >= total - tol && s1 < s0 {
                    s0 = 0.0;
                }
            }
            let table = if reversed { arc_table(&*eval, t1, t0)? } else { arc_table(&*eval, t0, t1)? };
            // the same curve twice (a seam's two uses are one edge; coincident edges of a weld) once
            if found.iter().any(|f| (f.0 - s0).abs() <= tol && (f.1 - s1).abs() <= tol) {
                continue;
            }
            found.push((s0, s1, Piece { eval, table, reversed }));
        }
        found.sort_by(|x, y| x.0.total_cmp(&y.0));
        // end to end from the start to the end, within the polyline's own chord error
        let slack = tol + 0.01 * total;
        let mut at = 0.0;
        for f in &found {
            if (f.0 - at).abs() > slack {
                return None;
            }
            at = f.1;
        }
        if found.is_empty() || (at - total).abs() > slack {
            return None;
        }
        Some(found.into_iter().map(|f| f.2).collect())
    }
}

fn sample_pieces(pieces: &[Piece], fractions: &[f64]) -> EdgeSamples {
    let length: f64 = pieces.iter().map(Piece::length).sum();
    let (mut points, mut tangents) = (Vec::with_capacity(fractions.len()), Vec::with_capacity(fractions.len()));
    for &f in fractions {
        let mut s = f.clamp(0.0, 1.0) * length;
        let mut k = 0;
        while k + 1 < pieces.len() && s > pieces[k].length() {
            s -= pieces[k].length();
            k += 1;
        }
        let piece = &pieces[k];
        let t = piece.at(s.min(piece.length()));
        let point = at(&*piece.eval, t).unwrap_or([f64::NAN; 3]);
        let tangent = piece
            .eval
            .derivs(t)
            .map(|(_, d)| [d.x, d.y, d.z])
            .map(|d| {
                let n = (d[0] * d[0] + d[1] * d[1] + d[2] * d[2]).sqrt();
                let sign = if piece.reversed { -1.0 } else { 1.0 };
                if n > 0.0 { [sign * d[0] / n, sign * d[1] / n, sign * d[2] / n] } else { [f64::NAN; 3] }
            })
            .unwrap_or([f64::NAN; 3]);
        points.push(point);
        tangents.push(tangent);
    }
    EdgeSamples { length, points, tangents, exact: true }
}

fn sample_polyline(points: &[[f64; 3]], fractions: &[f64]) -> EdgeSamples {
    let lengths: Vec<f64> = points.windows(2).map(|w| dist(w[0], w[1])).collect();
    let length: f64 = lengths.iter().sum();
    let (mut out, mut tangents) = (Vec::with_capacity(fractions.len()), Vec::with_capacity(fractions.len()));
    for &f in fractions {
        let mut left = f.clamp(0.0, 1.0) * length;
        let mut k = 0;
        while k + 1 < lengths.len() && left > lengths[k] {
            left -= lengths[k];
            k += 1;
        }
        let (q0, q1, l) = (points[k], points[k + 1], lengths[k].max(f64::MIN_POSITIVE));
        let t = (left / l).clamp(0.0, 1.0);
        out.push([0, 1, 2].map(|c| q0[c] + t * (q1[c] - q0[c])));
        tangents.push([0, 1, 2].map(|c| (q1[c] - q0[c]) / l));
    }
    EdgeSamples { length, points: out, tangents, exact: false }
}

#[cfg(test)]
mod tests {
    use crate::sample::{self, Plate};
    use crate::open_design;

    /// The sample plate's hole rim is a circle: points on it exactly, tangents across the radius;
    /// a straight edge's ends are its vertices.
    #[test]
    fn a_circle_is_sampled_on_the_circle_and_a_line_on_the_line() {
        let d = open_design(&sample::plate_design(&Plate::default()).unwrap()).unwrap();
        let body = &d.bodies[0];
        let edges = body.edges().unwrap();
        let fractions: Vec<f64> = (0..=16).map(|i| i as f64 / 16.0).collect();
        // a rim: a closed edge whose polyline is a ring
        let rim = edges.iter().find(|e| e.points.len() > 8 && super::dist(e.points[0], e.points[e.points.len() - 1]) < 1e-6).expect("a hole rim");
        let s = body.sample_edge(rim, &fractions).unwrap();
        assert!(s.exact, "{}", rim.name);
        let n = s.points.len() as f64;
        let c = [0, 1, 2].map(|k| s.points[..16].iter().map(|p| p[k]).sum::<f64>() / (n - 1.0));
        let r: Vec<f64> = s.points.iter().map(|p| super::dist(*p, c)).collect();
        let r0 = r[0];
        assert!(r.iter().all(|x| (x - r0).abs() <= 1e-6), "{r:?}");
        // the length is the circumference
        assert!((s.length - std::f64::consts::TAU * r0).abs() <= 1e-6 * s.length, "{} {}", s.length, r0);
        for (p, t) in s.points.iter().zip(&s.tangents) {
            let radial = [p[0] - c[0], p[1] - c[1], p[2] - c[2]];
            let dot = (radial[0] * t[0] + radial[1] * t[1] + radial[2] * t[2]) / r0;
            assert!(dot.abs() <= 1e-6, "{dot}");
        }
        // a straight edge: its ends exactly the polyline's ends
        let line = edges.iter().find(|e| e.points.len() == 2).expect("a straight edge");
        let s = body.sample_edge(line, &[0.0, 0.5, 1.0]).unwrap();
        assert!(s.exact);
        assert!(super::dist(s.points[0], line.points[0]) <= 1e-9 && super::dist(s.points[2], line.points[1]) <= 1e-9, "{s:?}");
        assert!((s.length - line.length()).abs() <= 1e-9);
        let mid = [0, 1, 2].map(|k| 0.5 * (line.points[0][k] + line.points[1][k]));
        assert!(super::dist(s.points[1], mid) <= 1e-9);
        let _ = Plate::default();
    }
}
