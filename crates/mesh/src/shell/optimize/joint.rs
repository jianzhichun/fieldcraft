//! Transactional, bounded joint movement after single-node searches stall.
//! Linearize signed constraints, then use Hildreth's dual half-space projection
//! (a soft epigraph keeps the linear subproblem feasible). Only the original gate
//! can accept the final mesh; intermediate reductions of shortfall are not repairs.

use super::{Element, Q, Work};

const MAX_NODES: usize = 32;
const MAX_ELEMENTS: usize = 128;
const BOUND: f64 = 0.3; // Fractions of the initial mean incident edge length.
const DIFFERENCE: f64 = 1e-6;

fn dot(a: &[f64], b: &[f64]) -> f64 {
    a.iter().zip(b).map(|(x, y)| x * y).sum()
}

fn signed(w: &Work<'_>, elements: &[usize], active: &[u32]) -> Option<Vec<f64>> {
    let mut out = Vec::new();
    for &i in elements {
        let e = w.elements.get(i)?;
        let values = match e {
            Element::Quad(q) => w.gate.quad_active_constraints(&q.map(|n| (w.lift)(w.position(n))), &q.map(|n| active.contains(&n)))?,
            Element::Tri(t) => w.gate.tri_active_constraints(&t.map(|n| (w.lift)(w.position(n))), &t.map(|n| active.contains(&n)))?,
        };
        if values.is_empty() {
            return None;
        }
        out.extend(values);
    }
    // Dimensionless convexity constraints, independent of the model's length units.
    for &i in elements {
        let nodes = w.elements.get(i)?.nodes();
        for k in 0..nodes.len() {
            let a = w.position(nodes[k]);
            let b = w.position(nodes[(k + 1) % nodes.len()]);
            let c = w.position(nodes[(k + 2) % nodes.len()]);
            let (u, v) = ([b[0] - a[0], b[1] - a[1]], [c[0] - b[0], c[1] - b[1]]);
            let scale = (libm::hypot(u[0], u[1]) * libm::hypot(v[0], v[1])).max(f64::MIN_POSITIVE);
            out.push((u[0] * v[1] - u[1] * v[0]) / scale - 1e-8);
        }
    }
    (out.len() <= 4096 && out.iter().all(|v| v.is_finite())).then_some(out)
}

fn failures(w: &Work<'_>, elements: &[usize]) -> Option<usize> {
    let mut count = 0;
    for &i in elements {
        let e = w.elements.get(i)?;
        let verdict = w.verdict(e);
        if !w.valid(e) || !verdict.violation.is_finite() || verdict.violation < 0.0 {
            return None;
        }
        count += usize::from(verdict.violation > 0.0);
    }
    Some(count)
}

struct Patch {
    nodes: Vec<u32>,
    elements: Vec<usize>,
    origin: Vec<Q>,
    lengths: Vec<f64>,
}

impl Patch {
    fn new(w: &Work<'_>, nodes: Vec<u32>) -> Option<Self> {
        if nodes.is_empty() || nodes.len() > MAX_NODES || nodes.iter().any(|&n| !w.movable(n)) {
            return None;
        }
        // Include EVERY element incident to ANY moved node, not just failing elements.
        let mut elements: Vec<usize> = nodes.iter().flat_map(|&n| w.around.get(n as usize).into_iter().flatten().copied()).collect();
        elements.sort_unstable();
        elements.dedup();
        if elements.len() > MAX_ELEMENTS {
            return None;
        }
        let origin = nodes.iter().map(|&n| w.position(n)).collect();
        let lengths: Vec<f64> = nodes.iter().map(|&n| w.local_length(n)).collect();
        lengths.iter().all(|h| h.is_finite() && *h > 0.0).then_some(Self { nodes, elements, origin, lengths })
    }

    fn place(&self, w: &mut Work<'_>, x: &[f64]) {
        for (i, &n) in self.nodes.iter().enumerate() {
            w.nodes[n as usize] = [self.origin[i][0] + self.lengths[i] * x[2 * i], self.origin[i][1] + self.lengths[i] * x[2 * i + 1]];
        }
    }

    fn repair(&self, w: &mut Work<'_>, iterations: usize) -> (bool, bool) {
        let before = failures(w, &self.elements);
        let outcome = before.filter(|&count| count > 0).and_then(|_| self.iterate(w, iterations));
        let improved = outcome.is_some() && failures(w, &self.elements).zip(before).is_some_and(|(after, before)| after < before);
        if !improved {
            for (&n, &p) in self.nodes.iter().zip(&self.origin) {
                w.nodes[n as usize] = p;
            }
        }
        (improved, outcome.unwrap_or(false))
    }

    fn iterate(&self, w: &mut Work<'_>, iterations: usize) -> Option<bool> {
        let dims = self.nodes.len() * 2;
        let mut x = vec![0.0; dims];
        let mut moving = false;
        for _ in 0..iterations.min(32) {
            moving = false;
            if failures(w, &self.elements)? == 0 {
                break;
            }
            let values = signed(w, &self.elements, &self.nodes)?;
            let worst = values.iter().copied().fold(f64::INFINITY, f64::min);
            let mut jacobian = vec![vec![0.0; dims]; values.len()];
            for j in 0..dims {
                let mut sample = x.clone();
                sample[j] += DIFFERENCE;
                self.place(w, &sample);
                let plus = signed(w, &self.elements, &self.nodes)?;
                sample[j] -= 2.0 * DIFFERENCE;
                self.place(w, &sample);
                let minus = signed(w, &self.elements, &self.nodes)?;
                if plus.len() != values.len() || minus.len() != values.len() {
                    return None;
                }
                for i in 0..values.len() {
                    jacobian[i][j] = (plus[i] - minus[i]) / (2.0 * DIFFERENCE);
                }
            }
            self.place(w, &x);
            let step = project(&jacobian, &values, &x)?;
            let mut accepted = false;
            for k in 0..20 {
                let alpha = 2f64.powi(-k);
                let trial: Vec<f64> = x.iter().zip(&step).map(|(x, d)| (x + alpha * d).clamp(-BOUND, BOUND)).collect();
                self.place(w, &trial);
                if let Some(next) = signed(w, &self.elements, &self.nodes)
                    && next.len() == values.len()
                    && next.iter().copied().fold(f64::INFINITY, f64::min) > worst + 1e-9
                    && failures(w, &self.elements).is_some()
                {
                    x = trial;
                    accepted = true;
                    break;
                }
            }
            if !accepted {
                self.place(w, &x);
                break;
            }
            moving = true;
        }
        Some(moving && failures(w, &self.elements)? > 0)
    }
}

/// Minimum-norm projection onto linearized inequalities with a soft slack coordinate.
/// Hildreth coordinate ascent is bounded even for inconsistent/ill-conditioned gradients;
/// neither its convergence nor its slack value is used to accept a mesh.
fn project(jacobian: &[Vec<f64>], values: &[f64], x: &[f64]) -> Option<Vec<f64>> {
    let dims = x.len();
    let mut rows = jacobian.to_vec();
    let mut rhs: Vec<f64> = values.iter().map(|v| 1e-4 - v).collect();
    for row in &mut rows {
        row.push(0.1);
    }
    for (j, &value) in x.iter().enumerate() {
        for sign in [1.0, -1.0] {
            let mut row = vec![0.0; dims + 1];
            row[j] = sign;
            rows.push(row);
            rhs.push((-0.15f64).max(-BOUND - sign * value));
        }
    }
    let lengths: Vec<f64> = rows.iter().map(|row| dot(row, row)).collect();
    if lengths.iter().any(|v| !v.is_finite() || *v <= 0.0) || rhs.iter().any(|v| !v.is_finite()) {
        return None;
    }
    let mut step = vec![0.0; dims + 1];
    let mut dual = vec![0.0; rows.len()];
    for _ in 0..1024 {
        let mut largest = 0.0f64;
        for i in 0..rows.len() {
            let change = (dual[i] + (rhs[i] - dot(&rows[i], &step)) / lengths[i]).max(0.0) - dual[i];
            dual[i] += change;
            for (d, a) in step.iter_mut().zip(&rows[i]) {
                *d += change * a;
            }
            largest = largest.max(change.abs());
        }
        if largest < 1e-10 {
            break;
        }
    }
    step.pop();
    step.iter().all(|v| v.is_finite()).then_some(step)
}

impl Work<'_> {
    pub(super) fn joint_repair(&mut self, iterations: usize) -> bool {
        if iterations == 0 {
            return false;
        }
        let free: Vec<u32> = (self.fixed..self.nodes.len()).map(|n| n as u32).filter(|&n| self.movable(n)).collect();
        let groups = if free.len() <= MAX_NODES {
            vec![free]
        } else {
            self.elements
                .iter()
                .filter(|e| self.verdict(e).violation > 0.0)
                .take(4)
                .map(|e| {
                    let mut nodes: Vec<u32> = e
                        .nodes()
                        .iter()
                        .copied()
                        .flat_map(|n| std::iter::once(n).chain(self.neighbours.get(n as usize).into_iter().flatten().copied()))
                        .filter(|&n| self.movable(n))
                        .collect();
                    nodes.sort_unstable();
                    nodes.dedup();
                    nodes
                })
                .collect()
        };
        let mut tried = Vec::new();
        let mut limited = false;
        for nodes in groups {
            if tried.contains(&nodes) {
                continue;
            }
            tried.push(nodes.clone());
            if let Some(patch) = Patch::new(self, nodes) {
                limited |= patch.repair(self, iterations).1;
            }
        }
        limited
    }
}

#[cfg(test)]
mod tests {
    use super::super::{Gate, OptimizeOptions, P, PlaneMesh, Verdict, optimize};
    use super::*;

    struct Coupled {
        target: f64,
        finite: bool,
    }
    impl Gate for Coupled {
        fn quad_constraints(&self, p: &[P; 4]) -> Option<Vec<f64>> {
            let mut inner: Vec<f64> = p.iter().filter(|p| (p[1] - 1.0).abs() < 0.4 && p[0] > 0.5 && p[0] < 2.5).map(|p| p[0]).collect();
            inner.sort_by(f64::total_cmp);
            if inner.len() != 2 {
                return Some(vec![1.0; 3]);
            }
            let difference = inner[1] - inner[0] - 1.0;
            Some(vec![inner[0] - self.target, 1.0 + difference / 1e-5, if self.finite { 1.0 - difference / 1e-5 } else { f64::NAN }])
        }
        fn quad(&self, p: &[P; 4]) -> Verdict {
            let c = self.quad_constraints(p).unwrap();
            Verdict { violation: c.iter().map(|v| (-v).max(0.0)).sum(), margin: c.iter().copied().fold(f64::INFINITY, f64::min) }
        }
        fn tri(&self, _p: &[P; 3]) -> Verdict {
            Verdict { violation: f64::INFINITY, margin: f64::NEG_INFINITY }
        }
    }
    fn mesh() -> PlaneMesh {
        PlaneMesh {
            nodes: vec![[0., 0.], [1., 0.], [2., 0.], [3., 0.], [3., 1.], [3., 2.], [2., 2.], [1., 2.], [0., 2.], [0., 1.], [1., 1.], [2., 1.]],
            quads: vec![[0, 1, 10, 9], [1, 2, 11, 10], [2, 3, 4, 11], [9, 10, 7, 8], [10, 11, 6, 7], [11, 4, 5, 6]],
            tris: vec![],
            fixed: 10,
        }
    }
    #[test]
    fn a_joint_move_escapes_a_single_node_constraint_trap() {
        let mut m = mesh();
        let old = m.clone();
        let gate = Coupled { target: 1.1, finite: true };
        struct SingleOnly<'a>(&'a Coupled);
        impl Gate for SingleOnly<'_> {
            fn quad(&self, p: &[P; 4]) -> Verdict {
                self.0.quad(p)
            }
            fn tri(&self, p: &[P; 3]) -> Verdict {
                self.0.tri(p)
            }
        }
        let options = OptimizeOptions { smoothing_sweeps: 0, search_passes: 40, resplit_rounds: 0, max_triangles: 0 };
        let mut stalled = old.clone();
        let before = optimize(&mut stalled, &SingleOnly(&gate), &|p| [p[0], p[1], 0.0], &options).unwrap();
        assert_eq!((before.failing_before, before.failing_after), (2, 2));
        let r = optimize(&mut m, &gate, &|p| [p[0], p[1], 0.0], &options).unwrap();
        assert_eq!((r.failing_before, r.failing_after), (2, 0));
        assert_eq!(m.nodes[..m.fixed], old.nodes[..old.fixed]);
        assert_eq!(m.quads, old.quads);
        assert!(m.tris.is_empty());
    }
    #[test]
    fn infeasible_or_nonfinite_joint_trials_restore_every_node() {
        for gate in [Coupled { target: 1.9, finite: true }, Coupled { target: 1.1, finite: false }] {
            let m = mesh();
            let lift = |p: Q| [p[0], p[1], 0.0];
            let mut w = Work {
                nodes: m.nodes.clone(),
                elements: m.quads.iter().map(|q| Element::Quad(*q)).collect(),
                fixed: m.fixed,
                lift: &lift,
                gate: &gate,
                around: vec![],
                neighbours: vec![],
            };
            w.rebuild();
            let patch = Patch::new(&w, vec![10, 11]).unwrap();
            assert_eq!(patch.elements.len(), 6, "all incident neighbours participate");
            if gate.finite {
                assert_eq!(patch.repair(&mut w, 1), (false, true), "unfinished progress is reported even when the candidate is rolled back");
                assert_eq!(w.nodes, m.nodes);
            }
            assert!(!patch.repair(&mut w, 32).0);
            assert_eq!(w.nodes, m.nodes);
        }
    }
}
