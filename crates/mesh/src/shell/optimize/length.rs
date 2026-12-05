//! Optional dimension repair, after shape repair, using the same bounded searches.
//! Immutable edge violations are constants, not search objectives. They remain in
//! the reported actual length counts. A candidate is transactional: fewer actual
//! length failures, and no previously passing shape may start failing.
use super::{Gate, OptimizeOptions, P, PlaneMesh, Verdict, optimize};
use crate::{Error, Result};

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct LengthReport {
    pub failing_before: usize,
    pub failing_after: usize,
    pub shape_failing_after: usize,
    pub accepted: bool,
    pub stopped_early: bool,
}

fn distance(a: P, b: P) -> f64 {
    a.iter().zip(b).fold(0., |d, (a, b)| libm::hypot(d, a - b))
}

fn finite_polygon<const N: usize>(p: &[P; N]) -> bool {
    p.iter().flatten().all(|v| v.is_finite()) && (0..N).all(|i| distance(p[i], p[(i + 1) % N]).is_finite())
}

fn finite_mesh(mesh: &PlaneMesh, lift: &dyn Fn([f64; 2]) -> P) -> bool {
    mesh.nodes.iter().all(|p| p.iter().all(|v| v.is_finite()) && lift(*p).iter().all(|v| v.is_finite()))
        && mesh.quads.iter().all(|q| finite_polygon(&q.map(|n| lift(mesh.nodes[n as usize]))))
        && mesh.tris.iter().all(|q| finite_polygon(&q.map(|n| lift(mesh.nodes[n as usize]))))
}

struct Objective<'a> {
    shape: &'a dyn Gate,
    bounds: [f64; 2],
}
impl Objective<'_> {
    fn edge(&self, a: P, b: P) -> [f64; 2] {
        let length = distance(a, b);
        [length / self.bounds[0] - 1., 1. - length / self.bounds[1]]
    }
    fn verdict<const N: usize>(&self, mut shape: Verdict, p: &[P; N]) -> Verdict {
        if !finite_polygon(p) {
            return Verdict { violation: f64::INFINITY, margin: f64::NEG_INFINITY };
        }
        let edges = (0..N).map(|i| distance(p[i], p[(i + 1) % N]));
        let low = edges.clone().fold(f64::INFINITY, f64::min);
        let high = edges.fold(0.0, f64::max);
        for margin in [low / self.bounds[0] - 1., 1. - high / self.bounds[1]] {
            shape.violation += (-margin).max(0.);
            shape.margin = shape.margin.min(margin);
        }
        shape
    }
    fn constraints<const N: usize>(&self, mut values: Vec<f64>, p: &[P; N], active: &[bool; N]) -> Vec<f64> {
        // Only the PATCH's actual movable corners decide activity, never a
        // coordinate match or the plate-wide free set. Immutable violations stay
        // in the full verdict and actual counts, not the linear search objective.
        let finite = finite_polygon(p);
        for i in 0..N {
            values.extend(if !finite {
                [f64::NEG_INFINITY; 2]
            } else if active[i] || active[(i + 1) % N] {
                self.edge(p[i], p[(i + 1) % N])
            } else {
                [1.0; 2]
            });
        }
        values
    }
}
impl Gate for Objective<'_> {
    fn quad(&self, p: &[P; 4]) -> Verdict {
        self.verdict(self.shape.quad(p), p)
    }
    fn tri(&self, p: &[P; 3]) -> Verdict {
        self.verdict(self.shape.tri(p), p)
    }
    fn quad_constraints(&self, p: &[P; 4]) -> Option<Vec<f64>> {
        Some(self.constraints(self.shape.quad_constraints(p)?, p, &[true; 4]))
    }
    fn tri_constraints(&self, p: &[P; 3]) -> Option<Vec<f64>> {
        Some(self.constraints(self.shape.tri_constraints(p)?, p, &[true; 3]))
    }
    fn quad_active_constraints(&self, p: &[P; 4], active: &[bool; 4]) -> Option<Vec<f64>> {
        Some(self.constraints(self.shape.quad_active_constraints(p, active)?, p, active))
    }
    fn tri_active_constraints(&self, p: &[P; 3], active: &[bool; 3]) -> Option<Vec<f64>> {
        Some(self.constraints(self.shape.tri_active_constraints(p, active)?, p, active))
    }
    fn edge_bounds(&self) -> Option<(f64, f64)> {
        Some((self.bounds[0], self.bounds[1]))
    }
}
fn verdicts(mesh: &PlaneMesh, shape: &dyn Gate, lift: &dyn Fn([f64; 2]) -> P) -> Vec<Verdict> {
    mesh.quads
        .iter()
        .map(|q| shape.quad(&q.map(|n| lift(mesh.nodes[n as usize]))))
        .chain(mesh.tris.iter().map(|q| shape.tri(&q.map(|n| lift(mesh.nodes[n as usize])))))
        .collect()
}
fn length_failures(mesh: &PlaneMesh, lift: &dyn Fn([f64; 2]) -> P, bounds: [f64; 2]) -> usize {
    mesh.quads
        .iter()
        .map(|q| q.as_slice())
        .chain(mesh.tris.iter().map(|t| t.as_slice()))
        .filter(|q| {
            (0..q.len()).any(|i| {
                let length = distance(lift(mesh.nodes[q[i] as usize]), lift(mesh.nodes[q[(i + 1) % q.len()] as usize]));
                !length.is_finite() || length < bounds[0] || length > bounds[1]
            })
        })
        .count()
}

/// Repair edge lengths in the mesh's own coordinate units. Shape statistics keep
/// their original meaning: lengths are reported separately, never added to them.
/// No boundary moves, connectivity changes, node insertion or triangles are allowed.
/// The search may leave failures, including immutable edges. Success is not implied
/// by a lower objective; actual lengths and every initially passing shape are checked.
pub fn optimize_lengths(
    mesh: &mut PlaneMesh,
    shape: &dyn Gate,
    lift: &dyn Fn([f64; 2]) -> P,
    bounds: [f64; 2],
    passes: usize,
) -> Result<LengthReport> {
    if !(bounds[0].is_finite() && bounds[0] > 0. && bounds[1].is_finite() && bounds[1] >= bounds[0]) {
        return Err(Error::Invalid("edge length bounds must be finite, positive and ordered".into()));
    }
    if mesh.fixed > mesh.nodes.len() || mesh.nodes.iter().any(|p| p.iter().any(|v| !v.is_finite()) || lift(*p).iter().any(|v| !v.is_finite())) {
        return Err(Error::Invalid("invalid fixed-node count or nonfinite plate coordinates".into()));
    }
    // Use optimize's input validation before indexing caller-provided connectivity.
    let none = OptimizeOptions { smoothing_sweeps: 0, search_passes: 0, resplit_rounds: 0, max_triangles: 0 };
    optimize(mesh, shape, lift, &none)?;
    if !finite_mesh(mesh, lift) {
        return Err(Error::Invalid("nonfinite lifted plate geometry or edge length".into()));
    }
    let before = length_failures(mesh, lift, bounds);
    let original = mesh.clone();
    let protected = verdicts(mesh, shape, lift);
    let shape_count = |v: &[Verdict]| v.iter().filter(|v| !v.violation.is_finite() || v.violation > 0.).count();
    if before == 0 || passes == 0 {
        return Ok(LengthReport {
            failing_before: before,
            failing_after: before,
            shape_failing_after: shape_count(&protected),
            accepted: false,
            stopped_early: false,
        });
    }
    let objective = Objective { shape, bounds };
    let limit = passes.min(OptimizeOptions::default().search_passes);
    let options = OptimizeOptions { smoothing_sweeps: 0, search_passes: limit, resplit_rounds: 0, max_triangles: 0 };
    let result = match optimize(mesh, &objective, lift, &options) {
        Ok(r) => r,
        Err(e) => {
            *mesh = original;
            return Err(e);
        }
    };
    let after = length_failures(mesh, lift, bounds);
    let shapes = verdicts(mesh, shape, lift);
    let accepted = finite_mesh(mesh, lift)
        && after < before
        && original.quads == mesh.quads
        && original.tris == mesh.tris
        && original.nodes[..original.fixed] == mesh.nodes[..mesh.fixed]
        && protected.iter().zip(&shapes).all(|(a, b)| b.violation.is_finite() && b.violation >= 0. && (a.violation != 0. || b.violation == 0.));
    if !accepted {
        *mesh = original;
    }
    Ok(LengthReport {
        failing_before: before,
        failing_after: if accepted { after } else { before },
        shape_failing_after: if accepted { shape_count(&shapes) } else { shape_count(&protected) },
        accepted,
        stopped_early: result.stopped_early,
    })
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::quality::QualityProfile;
    fn star() -> PlaneMesh {
        PlaneMesh {
            nodes: vec![[0., 0.], [10., 0.], [20., 0.], [20., 10.], [20., 20.], [10., 20.], [0., 20.], [0., 10.], [7., 10.]],
            quads: vec![[0, 1, 8, 7], [1, 2, 3, 8], [8, 3, 4, 5], [7, 8, 5, 6]],
            tris: vec![],
            fixed: 8,
        }
    }
    #[test]
    fn lengths_improve_without_losing_any_passing_shape() {
        let mut m = star();
        let old = m.clone();
        let gate = QualityProfile::hm_4_9();
        let lift = |p: [f64; 2]| [p[0], p[1], 0.];
        let r = optimize_lengths(&mut m, &gate, &lift, [7.5, 20.], 40).unwrap();
        assert_eq!((r.failing_before, r.failing_after), (2, 0));
        assert!(r.accepted);
        assert_eq!(r.shape_failing_after, 0);
        assert_eq!(m.nodes[..8], old.nodes[..8]);
        assert_eq!(m.quads, old.quads);
        assert!(m.tris.is_empty());
    }
    #[test]
    fn a_length_gain_cannot_spend_a_previously_passing_shape() {
        struct Protect(QualityProfile);
        impl Gate for Protect {
            fn quad(&self, p: &[P; 4]) -> Verdict {
                let mut v = self.0.quad(p);
                if p.contains(&[0., 0., 0.]) {
                    for a in p {
                        if a[0] > 0. && a[0] < 20. && a[1] > 0. && a[1] < 20. {
                            v.violation += (a[0] - 7.).max(0.);
                        }
                    }
                }
                v
            }
            fn tri(&self, p: &[P; 3]) -> Verdict {
                self.0.tri(p)
            }
        }
        let mut m = star();
        let old = m.clone();
        let lift = |p: [f64; 2]| [p[0], p[1], 0.];
        let r = optimize_lengths(&mut m, &Protect(QualityProfile::hm_4_9()), &lift, [7.5, 20.], 40).unwrap();
        assert!(!r.accepted);
        assert_eq!(r.failing_after, 2);
        assert_eq!(m.nodes, old.nodes);
    }
    #[test]
    fn inactive_edges_leave_full_verdict_and_constraints_unchanged() {
        let gate = QualityProfile::hm_4_9();
        let objective = Objective { shape: &gate, bounds: [7.5, 20.] };
        let m = star();
        let p = m.quads[0].map(|n| [m.nodes[n as usize][0], m.nodes[n as usize][1], 0.]);
        assert!(objective.quad(&p).violation > 0.);
        assert!(objective.quad_constraints(&p).unwrap().iter().any(|&v| v < 0.));
        let active = objective.quad_active_constraints(&p, &[false; 4]).unwrap();
        assert_eq!(&active[active.len() - 8..], &[1.; 8]);
        assert!(objective.quad(&p).violation > 0., "search masking cannot exempt actual length failures");
    }
    #[test]
    fn nonfinite_lift_cannot_hide_behind_a_passing_shape_gate() {
        struct Pass;
        impl Gate for Pass {
            fn quad(&self, _: &[P; 4]) -> Verdict {
                Verdict { violation: 0., margin: 1. }
            }
            fn tri(&self, _: &[P; 3]) -> Verdict {
                Verdict { violation: 0., margin: 1. }
            }
            fn quad_constraints(&self, _: &[P; 4]) -> Option<Vec<f64>> {
                Some(vec![1.])
            }
        }
        let objective = Objective { shape: &Pass, bounds: [7.5, 20.] };
        for invalid in [f64::NAN, f64::INFINITY] {
            let mut p = [[0., 0., 0.], [10., 0., 0.], [10., 10., 0.], [0., 10., 0.]];
            p[2][2] = invalid;
            assert_eq!(objective.quad(&p).violation, f64::INFINITY);
            assert!(objective.quad_active_constraints(&p, &[false; 4]).unwrap().iter().any(|v| !v.is_finite()));
            let mut m = star();
            let old = m.clone();
            // Every trial displacement of the interior node leaves the finite
            // lift domain. The supplied shape gate deliberately ignores this.
            let lift = |p: [f64; 2]| [p[0], p[1], if p[0] > 0. && p[0] < 20. && p[1] > 0. && p[1] < 20. && p != [7., 10.] { invalid } else { 0. }];
            let r = optimize_lengths(&mut m, &Pass, &lift, [7.5, 20.], 40).unwrap();
            assert!(!r.accepted);
            assert_eq!(m, old);
            let mut bad = old;
            bad.nodes[8] = [8., 10.];
            assert!(!finite_mesh(&bad, &lift), "final candidate check must reject nonfinite lifted coordinates");
        }
        assert!(distance([0.; 3], [1e200, 0., 0.]).is_finite());
        assert!(!finite_polygon(&[[f64::MAX, 0., 0.], [-f64::MAX, 0., 0.], [0., 1., 0.]]));
    }

    #[test]
    fn immutable_short_edges_are_reported_not_exempted() {
        let mut m = star();
        m.fixed = m.nodes.len();
        let old = m.clone();
        let lift = |p: [f64; 2]| [p[0], p[1], 0.];
        let r = optimize_lengths(&mut m, &QualityProfile::hm_4_9(), &lift, [7.5, 20.], 40).unwrap();
        assert_eq!((r.failing_before, r.failing_after), (2, 2));
        assert!(!r.accepted);
        assert!(!r.stopped_early, "disabled stages and an immovable mesh do not exhaust a search budget");
        assert_eq!(m.nodes, old.nodes);
        for b in [[0., 20.], [f64::NAN, 20.], [8., 7.]] {
            assert!(optimize_lengths(&mut m, &QualityProfile::hm_4_9(), &lift, b, 40).is_err());
            assert_eq!(m.nodes, old.nodes);
        }
    }
}
