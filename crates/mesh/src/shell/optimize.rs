//! Quality-gate driven improvement of a plate's mesh in its plane: what an analyst does by hand
//! with a quality index (move nodes until no element fails the acceptance criteria), done by
//! bounded local searches that never make the mesh worse under the gate.
//!
//! The gate ([`Gate`]) says, for one element, how far it is from passing the acceptance criteria
//! (its violation, 0 when it passes) and how comfortably a passing element passes (its margin).
//! Boundary nodes (on the plate's curves, shared with other plates) never move, so the mesh stays
//! conforming. Four steps, each bounded. Smoothing reduces the summed violation; pattern search
//! first reduces the number of failing elements, then their summed violation and worst margin:
//!
//! 1. **Gate-driven smoothing.** Interior nodes, coloured so that nodes of one colour share no
//!    element, move towards the centroid of their neighbours (Laplacian smoothing, damped), a
//!    colour at a time; a node keeps its move only when the summed violation of its elements falls,
//!    or stays and its worst margin does not fall, trying half and a quarter of the step before
//!    giving up (the "smart" Laplacian of Canann, Tristano, Staten, *An approach to combined
//!    Laplacian and optimization-based smoothing for triangular, quadrilateral, and quad-dominant
//!    meshes*, Proc. 7th International Meshing Roundtable, 1998, with the gate as its quality).
//! 2. **Pattern search** (Hooke and Jeeves, *"Direct search" solution of numerical and statistical
//!    problems*, J. ACM 8(2):212–229, 1961) on the nodes of failing elements and their neighbours:
//!    eight directions at shrinking steps scaled by the local edge length, the best move kept.
//! 3. **Hexagon re-split** (a local reconnection, Canann, Muthukrishnan, Phillips, *Topological
//!    improvement procedures for quadrilateral finite element meshes*, Engineering with Computers
//!    14:168–177, 1998): a failing quadrilateral and a neighbour across an interior edge form a
//!    hexagon, which is split along each of its three diagonals into two quadrilaterals; the split
//!    whose two quadrilaterals both pass with the largest margin replaces the pair. No node is
//!    added or removed.
//! 4. **Split to triangles**, when a triangle budget allows: a quadrilateral that still fails becomes
//!    the two triangles of its better diagonal, when both pass.
//!
//! Every move and reconnection keeps every element strictly convex (quadrilaterals) or
//! counterclockwise (triangles) under the exact predicates.

use std::collections::BTreeMap;

use crate::predicates::{Point2, Sign, orient2d};
use crate::{Error, Result};

mod joint;
mod length;
pub use length::{LengthReport, optimize_lengths};

type Q = [f64; 2];
type P = [f64; 3];

/// The edge-ratio term of a violation is capped here (a degenerate edge would make it infinite).
const MAX_RATIO_TERM: f64 = 1e6; // unit-factors: a cap on a dimensionless term

/// How an element stands against the acceptance criteria.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Verdict {
    /// 0 when it passes; otherwise the criteria's shortfalls, each normalised, summed.
    pub violation: f64,
    /// How comfortably it passes (larger is better); compared only among elements of one gate.
    pub margin: f64,
}

/// The acceptance criteria of one element, measured on its 3D corners in order round it.
pub trait Gate {
    fn quad(&self, p: &[P; 4]) -> Verdict;
    fn tri(&self, p: &[P; 3]) -> Verdict;
    /// Optional signed, dimensionless constraints for joint repair. The length/order must
    /// remain constant as corners move; nonnegative values must imply the gate passes.
    /// Gates without this representation retain their existing single-node search.
    fn quad_constraints(&self, _p: &[P; 4]) -> Option<Vec<f64>> {
        None
    }
    fn tri_constraints(&self, _p: &[P; 3]) -> Option<Vec<f64>> {
        None
    }
    /// Search-only constraints for a joint patch. `active` identifies corners the
    /// patch can move. A gate may omit immutable violation terms here, but the
    /// original verdict still decides acceptance and counts EVERY violation.
    fn quad_active_constraints(&self, p: &[P; 4], _active: &[bool; 4]) -> Option<Vec<f64>> {
        self.quad_constraints(p)
    }
    fn tri_active_constraints(&self, p: &[P; 3], _active: &[bool; 3]) -> Option<Vec<f64>> {
        self.tri_constraints(p)
    }
    /// Optional edge-length bounds: a gate on dimensions asks for the harmonic interior
    /// relayout and the bounded joint length relaxation; a pure shape gate asks for neither.
    fn edge_bounds(&self) -> Option<(f64, f64)> {
        None
    }
}

impl Gate for crate::quality::QualityProfile {
    fn quad(&self, p: &[P; 4]) -> Verdict {
        let v = self.violation_quad(&crate::quality::hm_quad(p));
        Verdict { violation: v, margin: -v }
    }
    fn tri(&self, p: &[P; 3]) -> Verdict {
        let v = self.violation_tri(&crate::quality::hm_tri(p));
        Verdict { violation: v, margin: -v }
    }
    fn quad_constraints(&self, p: &[P; 4]) -> Option<Vec<f64>> {
        crate::quality::QualityProfile::quad_constraints(self, p)
    }
    fn tri_constraints(&self, p: &[P; 3]) -> Option<Vec<f64>> {
        let t = crate::quality::hm_tri(p);
        Some(vec![(t.min_angle - self.tri_angle_min) / self.tri_angle_min, (self.tri_angle_max - t.max_angle) / self.tri_angle_max])
    }
}

/// A gate on corner angles and the ratio of the longest to the shortest edge: the shape limits
/// most acceptance criteria for shells share.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct ShapeGate {
    /// Quadrilateral corner angles (degrees) and the largest edge ratio.
    pub quad_min_angle: f64,
    pub quad_max_angle: f64,
    pub quad_max_edge_ratio: f64,
    /// Triangle corner angles (degrees).
    pub tri_min_angle: f64,
    pub tri_max_angle: f64,
}

impl Default for ShapeGate {
    /// Quadrilateral corners within 45°–135° of the right angle's ideal, edges within 5 : 1;
    /// triangle corners within 20°–120°.
    fn default() -> Self {
        ShapeGate { quad_min_angle: 45.0, quad_max_angle: 135.0, quad_max_edge_ratio: 5.0, tri_min_angle: 20.0, tri_max_angle: 120.0 }
    }
}

/// The corner angles (degrees) of a polygon and its edge lengths.
fn corners<const N: usize>(p: &[P; N]) -> ([f64; N], [f64; N]) {
    let mut angles = [0.0; N];
    let mut edges = [0.0; N];
    for i in 0..N {
        let (a, b, c) = (p[(i + N - 1) % N], p[i], p[(i + 1) % N]);
        let (u, v) = (crate::vec3::sub(a, b), crate::vec3::sub(c, b));
        angles[i] = crate::vec3::atan2(crate::vec3::norm(crate::vec3::cross(u, v)), crate::vec3::dot(u, v)).to_degrees();
        edges[i] = crate::vec3::dist(b, c);
    }
    (angles, edges)
}

impl Gate for ShapeGate {
    fn quad(&self, p: &[P; 4]) -> Verdict {
        let (a, e) = corners(p);
        let (lo, hi) = (a.iter().copied().fold(f64::INFINITY, f64::min), a.iter().copied().fold(0.0, f64::max));
        let (emin, emax) = (e.iter().copied().fold(f64::INFINITY, f64::min), e.iter().copied().fold(0.0, f64::max));
        let ratio = if emin > 0.0 { emax / emin } else { f64::INFINITY };
        let violation = (self.quad_min_angle - lo).max(0.0) / 30.0
            + (hi - self.quad_max_angle).max(0.0) / 30.0
            + ((ratio - self.quad_max_edge_ratio).max(0.0) / self.quad_max_edge_ratio).min(MAX_RATIO_TERM);
        let margin =
            ((lo - self.quad_min_angle).min(self.quad_max_angle - hi) / 45.0).min((self.quad_max_edge_ratio - ratio) / self.quad_max_edge_ratio);
        Verdict { violation, margin }
    }

    fn tri(&self, p: &[P; 3]) -> Verdict {
        let (a, _) = corners(p);
        let (lo, hi) = (a.iter().copied().fold(f64::INFINITY, f64::min), a.iter().copied().fold(0.0, f64::max));
        let violation = (self.tri_min_angle - lo).max(0.0) / 20.0 + (hi - self.tri_max_angle).max(0.0) / 30.0;
        Verdict { violation, margin: (lo - self.tri_min_angle).min(self.tri_max_angle - hi) / 40.0 }
    }
}

/// Bounds of the improvement.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct OptimizeOptions {
    /// Smoothing sweeps (each moves every colour once).
    pub smoothing_sweeps: usize,
    /// Pattern-search passes over the failing elements.
    pub search_passes: usize,
    /// Rounds of hexagon re-splits.
    pub resplit_rounds: usize,
    /// The most triangles the plate may end with (0: all quadrilaterals).
    pub max_triangles: usize,
}

impl Default for OptimizeOptions {
    fn default() -> Self {
        OptimizeOptions { smoothing_sweeps: 60, search_passes: 40, resplit_rounds: 6, max_triangles: 0 }
    }
}

/// What the improvement did.
#[derive(Debug, Clone, Copy, PartialEq, Default)]
pub struct OptimizeReport {
    /// Elements failing the gate before and after.
    pub failing_before: usize,
    pub failing_after: usize,
    pub resplits: usize,
    pub triangles: usize,
    /// Whether a step stopped at its bound with moves still being found.
    pub stopped_early: bool,
}

/// A plate's mesh in its plane: nodes, then quadrilaterals and triangles counterclockwise; the
/// first `fixed` nodes do not move.
#[derive(Debug, Clone, PartialEq)]
pub struct PlaneMesh {
    pub nodes: Vec<Q>,
    pub quads: Vec<[u32; 4]>,
    pub tris: Vec<[u32; 3]>,
    pub fixed: usize,
}

/// An element of the working mesh.
#[derive(Debug, Clone, Copy, PartialEq)]
enum Element {
    Quad([u32; 4]),
    Tri([u32; 3]),
}

impl Element {
    fn nodes(&self) -> &[u32] {
        match self {
            Element::Quad(q) => q,
            Element::Tri(t) => t,
        }
    }
}

struct Work<'a> {
    nodes: Vec<Q>,
    elements: Vec<Element>,
    fixed: usize,
    lift: &'a dyn Fn(Q) -> P,
    gate: &'a dyn Gate,
    /// Elements round each node.
    around: Vec<Vec<usize>>,
    /// Neighbouring nodes of each node.
    neighbours: Vec<Vec<u32>>,
}

fn point(q: Q) -> Option<Point2> {
    Point2::new(q[0], q[1]).ok()
}

impl Work<'_> {
    fn position(&self, n: u32) -> Q {
        self.nodes.get(n as usize).copied().unwrap_or_default()
    }

    /// Whether an element is strictly convex (counterclockwise) under the exact predicates.
    fn valid(&self, e: &Element) -> bool {
        let pts: Option<Vec<Point2>> = e.nodes().iter().map(|&n| point(self.position(n))).collect();
        let Some(pts) = pts else { return false };
        let k = pts.len();
        (0..k).all(|i| orient2d(&pts[(i + k - 1) % k], &pts[i], &pts[(i + 1) % k]) == Sign::Positive)
    }

    fn verdict(&self, e: &Element) -> Verdict {
        if !self.valid(e) {
            return Verdict { violation: f64::INFINITY, margin: f64::NEG_INFINITY };
        }
        match *e {
            Element::Quad(q) => self.gate.quad(&q.map(|n| (self.lift)(self.position(n)))),
            Element::Tri(t) => self.gate.tri(&t.map(|n| (self.lift)(self.position(n)))),
        }
    }

    fn rebuild(&mut self) {
        let n = self.nodes.len();
        let mut around = vec![Vec::new(); n];
        let mut neighbours: Vec<Vec<u32>> = vec![Vec::new(); n];
        for (i, e) in self.elements.iter().enumerate() {
            let ns = e.nodes();
            for (k, &a) in ns.iter().enumerate() {
                if let Some(l) = around.get_mut(a as usize) {
                    l.push(i);
                }
                let b = ns[(k + 1) % ns.len()];
                for (x, y) in [(a, b), (b, a)] {
                    if let Some(l) = neighbours.get_mut(x as usize)
                        && !l.contains(&y)
                    {
                        l.push(y);
                    }
                }
            }
        }
        for l in &mut neighbours {
            l.sort_unstable();
        }
        self.around = around;
        self.neighbours = neighbours;
    }

    /// (summed violation, worst margin) of the elements round node `n`.
    fn cost(&self, n: u32) -> (f64, f64) {
        self.cost_and_failing(n).0
    }

    fn cost_and_failing(&self, n: u32) -> ((f64, f64), usize) {
        let mut v = 0.0;
        let mut m = f64::INFINITY;
        let mut failing = 0;
        for &e in self.around.get(n as usize).map(Vec::as_slice).unwrap_or(&[]) {
            if let Some(el) = self.elements.get(e) {
                let d = self.verdict(el);
                v += d.violation;
                m = m.min(d.margin);
                failing += usize::from(d.violation > 0.0);
            }
        }
        ((v, m), failing)
    }

    fn failing(&self) -> usize {
        self.elements.iter().filter(|e| self.verdict(e).violation > 0.0).count()
    }

    fn movable(&self, n: u32) -> bool {
        (n as usize) >= self.fixed && self.around.get(n as usize).is_some_and(|a| !a.is_empty())
    }

    /// Whether `after` is no worse than `before`: less violation, or as little and no smaller margin.
    fn better(after: (f64, f64), before: (f64, f64)) -> bool {
        after.0 < before.0 || (after.0 == before.0 && after.1 >= before.1)
    }

    fn colours(&self) -> Vec<Vec<u32>> {
        let n = self.nodes.len();
        let mut colour: Vec<Option<usize>> = vec![None; n];
        let mut classes: Vec<Vec<u32>> = Vec::new();
        for k in 0..n as u32 {
            if !self.movable(k) {
                continue;
            }
            let mut used: Vec<usize> = Vec::new();
            for &e in self.around.get(k as usize).map(Vec::as_slice).unwrap_or(&[]) {
                for &m in self.elements.get(e).map(Element::nodes).unwrap_or(&[]) {
                    if let Some(c) = colour.get(m as usize).copied().flatten() {
                        used.push(c);
                    }
                }
            }
            let c = (0..).find(|c| !used.contains(c)).unwrap_or(0);
            if let Some(slot) = colour.get_mut(k as usize) {
                *slot = Some(c);
            }
            if classes.len() <= c {
                classes.resize(c + 1, Vec::new());
            }
            if let Some(cl) = classes.get_mut(c) {
                cl.push(k);
            }
        }
        classes
    }

    /// Step 1. Returns whether it stopped at its sweep bound with nodes still moving.
    fn smooth(&mut self, sweeps: usize) -> bool {
        let classes = self.colours();
        for _ in 0..sweeps {
            let mut moved = 0usize;
            for class in &classes {
                for &n in class {
                    let nb = self.neighbours.get(n as usize).cloned().unwrap_or_default();
                    if nb.is_empty() {
                        continue;
                    }
                    let old = self.position(n);
                    let c = nb.iter().fold([0.0; 2], |s, &m| {
                        let p = self.position(m);
                        [s[0] + p[0], s[1] + p[1]]
                    });
                    let target = [c[0] / nb.len() as f64, c[1] / nb.len() as f64];
                    let before = self.cost(n);
                    for omega in [0.6, 0.3, 0.15] {
                        let p = [old[0] + omega * (target[0] - old[0]), old[1] + omega * (target[1] - old[1])];
                        if p == old {
                            break;
                        }
                        if let Some(slot) = self.nodes.get_mut(n as usize) {
                            *slot = p;
                        }
                        let after = self.cost(n);
                        if Self::better(after, before) && after != before {
                            moved += 1;
                            break;
                        }
                        if let Some(slot) = self.nodes.get_mut(n as usize) {
                            *slot = old;
                        }
                    }
                }
            }
            if moved == 0 {
                return false;
            }
        }
        true
    }

    /// The mean length of the edges at node `n`.
    fn local_length(&self, n: u32) -> f64 {
        let p = self.position(n);
        let nb = self.neighbours.get(n as usize).map(Vec::as_slice).unwrap_or(&[]);
        if nb.is_empty() {
            return 0.0;
        }
        nb.iter().map(|&m| libm::hypot(self.position(m)[0] - p[0], self.position(m)[1] - p[1])).sum::<f64>() / nb.len() as f64
    }

    /// Harmonic interior relayout: movable nodes take the mean of their graph neighbours
    /// (Gauss-Seidel, damped), redistributing spacing without consulting the gate. The
    /// caller's acceptance still decides whether the plate keeps the result.
    fn relax_harmonic(&mut self, sweeps: usize) -> bool {
        let movable: Vec<u32> = (0..self.nodes.len() as u32).filter(|&n| self.movable(n)).collect();
        if movable.is_empty() {
            return false;
        }
        let mut moved_any = false;
        for _ in 0..sweeps {
            let mut moved = 0usize;
            let mut shift = 0.0;
            for &n in &movable {
                let nb = self.neighbours.get(n as usize).cloned().unwrap_or_default();
                if nb.is_empty() {
                    continue;
                }
                let c = nb.iter().fold([0.0; 2], |s, &m| {
                    let p = self.position(m);
                    [s[0] + p[0], s[1] + p[1]]
                });
                let target = [c[0] / nb.len() as f64, c[1] / nb.len() as f64];
                let old = self.position(n);
                let p = [old[0] + 0.5 * (target[0] - old[0]), old[1] + 0.5 * (target[1] - old[1])];
                if p != old {
                    if let Some(slot) = self.nodes.get_mut(n as usize) {
                        *slot = p;
                    }
                    moved += 1;
                    shift += (p[0] - old[0]).abs() + (p[1] - old[1]).abs();
                }
            }
            if moved == 0 || shift < 1e-9 * moved as f64 {
                return moved_any;
            }
            moved_any = true;
        }
        moved_any
    }

    /// Step 2. Returns whether it stopped at its pass bound still improving.
    fn search(&mut self, passes: usize) -> bool {
        const DIRS: [Q; 8] = [
            [1.0, 0.0],
            [-1.0, 0.0],
            [0.0, 1.0],
            [0.0, -1.0],
            [std::f64::consts::FRAC_1_SQRT_2, std::f64::consts::FRAC_1_SQRT_2],
            [-std::f64::consts::FRAC_1_SQRT_2, std::f64::consts::FRAC_1_SQRT_2],
            [std::f64::consts::FRAC_1_SQRT_2, -std::f64::consts::FRAC_1_SQRT_2],
            [-std::f64::consts::FRAC_1_SQRT_2, -std::f64::consts::FRAC_1_SQRT_2],
        ];
        /// Steps as fractions of the local edge length.
        const STEPS: [f64; 5] = [0.3, 0.15, 0.075, 0.035, 0.015];
        // A near-threshold feasible basin can be narrower than the coarse stencil.
        // Refine only a stalled, failing star, without adding failures to that star.
        const FINE_STEPS: [f64; 4] = [0.0075, 0.0035, 0.0015, 0.00075];
        for _ in 0..passes {
            let mut nodes: Vec<u32> = Vec::new();
            for e in self.elements.iter().filter(|e| self.verdict(e).violation > 0.0) {
                for &n in e.nodes() {
                    nodes.push(n);
                    nodes.extend(self.neighbours.get(n as usize).map(Vec::as_slice).unwrap_or(&[]));
                }
            }
            nodes.sort_unstable();
            nodes.dedup();
            nodes.retain(|&n| self.movable(n));
            if nodes.is_empty() {
                return false;
            }
            let mut improved = 0usize;
            for n in nodes {
                let (start, failing) = self.cost_and_failing(n);
                let mut best = (start, self.position(n));
                let mut best_failing = failing;
                let h = self.local_length(n);
                for (fine, steps) in [(false, STEPS.as_slice()), (true, FINE_STEPS.as_slice())] {
                    if fine && (best.0 != start || best_failing != failing || failing == 0) {
                        break;
                    }
                    for &s in steps {
                        let base = best.1;
                        for d in DIRS {
                            let p = [base[0] + s * h * d[0], base[1] + s * h * d[1]];
                            if let Some(slot) = self.nodes.get_mut(n as usize) {
                                *slot = p;
                            }
                            let (c, candidate_failing) = self.cost_and_failing(n);
                            // Passing another element takes priority over reducing the summed
                            // shortfall of elements that still fail. Invalid trials remain forbidden.
                            if c.0.is_finite()
                                && (candidate_failing < best_failing
                                    || (candidate_failing == best_failing && (c.0 < best.0.0 || (c.0 == best.0.0 && c.1 > best.0.1))))
                            {
                                best = (c, p);
                                best_failing = candidate_failing;
                            }
                        }
                        if let Some(slot) = self.nodes.get_mut(n as usize) {
                            *slot = best.1;
                        }
                    }
                }
                if best.0 != start || best_failing != failing {
                    improved += 1;
                }
            }
            if improved == 0 {
                return false;
            }
        }
        true
    }

    /// Step 3. Returns the number of re-splits, and whether it stopped at its round bound.
    fn resplit(&mut self, rounds: usize) -> (usize, bool) {
        let mut done = 0;
        for _ in 0..rounds {
            // Interior edges: (low, high) → the quads on them.
            let mut by_edge: BTreeMap<(u32, u32), Vec<usize>> = BTreeMap::new();
            for (i, e) in self.elements.iter().enumerate() {
                if let Element::Quad(q) = e {
                    for k in 0..4 {
                        let (a, b) = (q[k], q[(k + 1) % 4]);
                        by_edge.entry((a.min(b), a.max(b))).or_default().push(i);
                    }
                }
            }
            let mut dead = vec![false; self.elements.len()];
            let mut added: Vec<Element> = Vec::new();
            for b in 0..self.elements.len() {
                let Some(&Element::Quad(q)) = self.elements.get(b) else { continue };
                if dead.get(b).copied().unwrap_or(true) || self.verdict(&Element::Quad(q)).violation == 0.0 {
                    continue;
                }
                let mut best: Option<(f64, usize, [u32; 4], [u32; 4])> = None;
                for k in 0..4 {
                    let (a, c) = (q[k], q[(k + 1) % 4]);
                    let Some(pair) = by_edge.get(&(a.min(c), a.max(c))) else { continue };
                    let Some(&o) = pair.iter().find(|&&o| o != b) else { continue };
                    if dead.get(o).copied().unwrap_or(true) {
                        continue;
                    }
                    let Some(&Element::Quad(n)) = self.elements.get(o) else { continue };
                    // The hexagon: q from c round to a, then n past a round to c.
                    let iq = (k + 1) % 4;
                    let qq: [u32; 4] = std::array::from_fn(|j| q[(iq + j) % 4]);
                    let Some(inn) = n.iter().position(|&x| x == a) else { continue };
                    let nn: [u32; 4] = std::array::from_fn(|j| n[(inn + j) % 4]);
                    if nn[3] != c {
                        continue;
                    }
                    let hex = [qq[0], qq[1], qq[2], qq[3], nn[1], nn[2]];
                    for s in 0..3 {
                        let x: [u32; 4] = std::array::from_fn(|j| hex[(s + j) % 6]);
                        let y: [u32; 4] = std::array::from_fn(|j| hex[(s + 3 + j) % 6]);
                        let (vx, vy) = (self.verdict(&Element::Quad(x)), self.verdict(&Element::Quad(y)));
                        if vx.violation > 0.0 || vy.violation > 0.0 {
                            continue;
                        }
                        let m = vx.margin.min(vy.margin);
                        if best.is_none_or(|bst| m > bst.0) {
                            best = Some((m, o, x, y));
                        }
                    }
                }
                if let Some((_, o, x, y)) = best {
                    for i in [b, o] {
                        if let Some(d) = dead.get_mut(i) {
                            *d = true;
                        }
                    }
                    added.push(Element::Quad(x));
                    added.push(Element::Quad(y));
                    done += 1;
                }
            }
            if added.is_empty() {
                return (done, false);
            }
            let mut kept: Vec<Element> = self.elements.iter().zip(&dead).filter(|(_, d)| !**d).map(|(e, _)| *e).collect();
            kept.extend(added);
            self.elements = kept;
            self.rebuild();
        }
        (done, true)
    }

    /// Step 4: failing quadrilaterals to two passing triangles, within `budget` triangles in all.
    fn split(&mut self, budget: usize) -> usize {
        let mut tris = self.elements.iter().filter(|e| matches!(e, Element::Tri(_))).count();
        let mut out = Vec::with_capacity(self.elements.len());
        let mut done = 0;
        for e in self.elements.clone() {
            let Element::Quad(q) = e else {
                out.push(e);
                continue;
            };
            if tris + 2 > budget || self.verdict(&e).violation == 0.0 {
                out.push(e);
                continue;
            }
            let mut best: Option<(f64, [u32; 3], [u32; 3])> = None;
            for k in 0..2 {
                let t1 = [q[k], q[k + 1], q[(k + 2) % 4]];
                let t2 = [q[k], q[(k + 2) % 4], q[(k + 3) % 4]];
                let (v1, v2) = (self.verdict(&Element::Tri(t1)), self.verdict(&Element::Tri(t2)));
                if v1.violation == 0.0 && v2.violation == 0.0 && best.is_none_or(|b| v1.margin.min(v2.margin) > b.0) {
                    best = Some((v1.margin.min(v2.margin), t1, t2));
                }
            }
            match best {
                Some((_, t1, t2)) => {
                    out.push(Element::Tri(t1));
                    out.push(Element::Tri(t2));
                    tris += 2;
                    done += 1;
                }
                None => out.push(e),
            }
        }
        self.elements = out;
        self.rebuild();
        done
    }
}

/// Improve `mesh` under `gate`, its corners lifted to 3D by `lift`.
pub fn optimize(mesh: &mut PlaneMesh, gate: &dyn Gate, lift: &dyn Fn(Q) -> P, opts: &OptimizeOptions) -> Result<OptimizeReport> {
    let n = mesh.nodes.len();
    if mesh.quads.iter().flatten().chain(mesh.tris.iter().flatten()).any(|&v| v as usize >= n) {
        return Err(Error::Failed("an element names a node the plate mesh lacks".into()));
    }
    let mut elements: Vec<Element> = mesh.quads.iter().map(|q| Element::Quad(*q)).collect();
    elements.extend(mesh.tris.iter().map(|t| Element::Tri(*t)));
    let mut w = Work { nodes: mesh.nodes.clone(), elements, fixed: mesh.fixed, lift, gate, around: Vec::new(), neighbours: Vec::new() };
    w.rebuild();
    if w.elements.iter().any(|e| !w.valid(e)) {
        return Err(Error::Failed("the plate mesh has an invalid element before improvement".into()));
    }
    let mut report = OptimizeReport { failing_before: w.failing(), ..OptimizeReport::default() };

    if report.failing_before > 0 {
        let mut early = opts.smoothing_sweeps > 0 && w.smooth(opts.smoothing_sweeps);
        let mut stalled = !w.search(opts.search_passes);
        early |= !stalled;
        let (resplits, more) = if opts.resplit_rounds > 0 { w.resplit(opts.resplit_rounds) } else { (0, false) };
        report.resplits = resplits;
        early |= more;
        if resplits > 0 {
            early |= opts.smoothing_sweeps > 0 && w.smooth(opts.smoothing_sweeps);
            stalled = !w.search(opts.search_passes);
            early |= !stalled;
        }
        if stalled && w.failing() > 0 {
            early |= w.joint_repair(opts.search_passes);
        }
        if opts.max_triangles > 0 {
            report.triangles = 2 * w.split(opts.max_triangles);
        }
        // The harmonic relayout runs last: it redistributes interior spacing without
        // consulting the gate. On an unstructured graph it can fold elements or lose
        // failures, so the whole plate is restored unless every element stays valid and
        // the failing count strictly drops.
        if gate.edge_bounds().is_some() && w.failing() > 0 {
            let save = w.nodes.clone();
            let before = w.failing();
            w.relax_harmonic(40);
            if w.elements.iter().any(|e| !w.valid(e)) || w.failing() >= before {
                w.nodes = save;
            }
            if std::env::var_os("FIELDZ_HARMONIC_DEBUG").is_some() {
                eprintln!("HARM before={before} after={}", w.failing());
            }
        }
        report.stopped_early = early;
    }
    if w.elements.iter().any(|e| !w.valid(e)) {
        return Err(Error::Failed("improvement left an invalid element".into()));
    }
    report.failing_after = w.failing();
    mesh.nodes = w.nodes;
    mesh.quads = w.elements.iter().filter_map(|e| if let Element::Quad(q) = e { Some(*q) } else { None }).collect();
    mesh.tris = w.elements.iter().filter_map(|e| if let Element::Tri(t) = e { Some(*t) } else { None }).collect();
    Ok(report)
}
