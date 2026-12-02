//! Linear constraints solved end to end through the commands: equations (also with rotation
//! terms, a rigid arm), couplings to a node of the model, and reaction sums that include
//! reference points and the reaction moments of shell and beam nodes.

use crate::Session;
use serde_json::json;

/// Two equal cantilevers (beam2, along X, 100 apart in Y) clamped at x = 0; returns the session.
fn twin_cantilevers(equation: bool, load: f64) -> Session {
    let mut s = Session::default();
    for (b, y) in [(0u32, 0.0), (1, 100.0)] {
        for i in 0..=10u32 {
            s.execute("mesh.node.add", &json!({"label": 1 + b * 100 + i, "xyz": [100.0 * f64::from(i), y, 0.0]})).unwrap();
        }
        for i in 0..10u32 {
            s.execute("mesh.element.add", &json!({"label": 1 + b * 100 + i, "kind": "beam2", "nodes": [1 + b * 100 + i, 2 + b * 100 + i]})).unwrap();
        }
    }
    let elements: Vec<u32> = (1..=10).chain(101..=110).collect();
    s.execute("model.set.create", &json!({"name": "beams", "elements": elements})).unwrap();
    s.execute("model.set.create", &json!({"name": "roots", "nodes": [1, 101]})).unwrap();
    s.execute("model.set.create", &json!({"name": "tip", "nodes": [11]})).unwrap();
    s.execute("model.material.create", &json!({"name": "Steel", "elastic": {"type": "isotropic", "young": 210000.0, "poisson": 0.3}})).unwrap();
    s.execute("model.section.create", &json!({"name": "beams", "set": "beams", "material": "Steel", "kind": {"type": "beam", "profile": {"type": "rectangle", "width": 20.0, "height": 40.0}, "orientation": [0, 1, 0]}})).unwrap();
    s.execute("model.boundary_condition.create", &json!({"name": "clamp", "type": "fixed", "target": {"set": "roots"}})).unwrap();
    s.execute("model.load.create", &json!({"name": "push", "type": "force", "target": {"set": "tip"}, "vector": [0, 0, -load]})).unwrap();
    if equation {
        // The tips move together vertically: u_z(11) − u_z(111) = 0.
        let terms = json!([{"node": 11, "dof": 3, "coefficient": 1.0}, {"node": 111, "dof": 3, "coefficient": -1.0}]);
        s.execute("model.equation.create", &json!({"name": "tips", "terms": terms})).unwrap();
    }
    s.execute("model.step.create", &json!({"name": "Load", "procedure": {"type": "static"}, "boundary_conditions": ["clamp"], "loads": ["push"]}))
        .unwrap();
    s
}

fn tip_uz(s: &mut Session, node: u32) -> f64 {
    let p = s.execute("solve.probe", &json!({"step": "Load", "nodes": [node]})).unwrap();
    p["nodes"][0]["displacement"][2].as_f64().unwrap()
}

/// An equation switched off in one step: there the tips part, in the other they move together.
#[test]
fn an_equation_holds_only_in_the_steps_it_is_in_force_in() {
    let mut s = twin_cantilevers(true, 100.0);
    s.execute("model.step.create", &json!({"name": "Free", "procedure": {"type": "static"}, "boundary_conditions": ["clamp"], "loads": ["push"]}))
        .unwrap();
    let table = s.execute("model.step.activate", &json!({"step": "Free", "equations": ["tips"], "active": false})).unwrap();
    assert_eq!(table["equations"]["tips"], json!(["Load"]), "{table}");
    for step in ["Load", "Free"] {
        s.execute("solve.static", &json!({"step": step})).unwrap();
    }
    let uz = |s: &mut Session, step: &str, node: u32| {
        let p = s.execute("solve.probe", &json!({"step": step, "nodes": [node]})).unwrap();
        p["nodes"][0]["displacement"][2].as_f64().unwrap()
    };
    let (tied, free, other) = (uz(&mut s, "Load", 11), uz(&mut s, "Free", 11), uz(&mut s, "Free", 111));
    assert!((uz(&mut s, "Load", 111) - tied).abs() <= 1e-12 * tied.abs());
    // alone the loaded tip carries all of it, twice the shared deflection; the other stays put
    assert!((free - 2.0 * tied).abs() <= 1e-9 * free.abs(), "{free} against {tied}");
    assert!(other.abs() <= 1e-12 * free.abs(), "{other}");
    // removing the equation clears it from the steps
    s.execute("model.equation.delete", &json!({"name": "tips"})).unwrap();
    assert!(s.model.steps().iter().all(|st| st.equations_off.is_empty()));
}

#[test]
fn an_equation_shares_a_load_between_two_cantilevers() {
    let mut tied = twin_cantilevers(true, 100.0);
    let r = tied.execute("solve.static", &json!({})).unwrap();
    assert!(r["energy"]["residual"].as_f64().unwrap() < 1e-9, "{r}");
    let (a, b) = (tip_uz(&mut tied, 11), tip_uz(&mut tied, 111));
    // Each carries half: the same tip as one cantilever under 50.
    let mut half = twin_cantilevers(false, 50.0);
    half.execute("solve.static", &json!({})).unwrap();
    let alone = tip_uz(&mut half, 11);
    assert!((a - b).abs() <= 1e-12 * alone.abs(), "{a} {b}");
    assert!((a - alone).abs() <= 1e-9 * alone.abs(), "{a} against {alone}");
    // Equilibrium includes the second root: total reaction 100.
    assert!((r["reaction_total"][2].as_f64().unwrap() - 100.0).abs() < 1e-9, "{r}");
    // An equation whose first term is held cannot eliminate it.
    let mut held = twin_cantilevers(false, 100.0);
    let terms = json!([{"node": 1, "dof": 3, "coefficient": 1.0}, {"node": 111, "dof": 3, "coefficient": -1.0}]);
    held.execute("model.equation.create", &json!({"name": "rooted", "terms": terms})).unwrap();
    let e = held.execute("solve.static", &json!({})).unwrap_err().to_string();
    assert!(e.contains("equation `rooted`") && e.contains("boundary condition holds it"), "{e}");
}

/// How the arm's load reaches the cantilever's tip.
#[derive(Clone, Copy, PartialEq, Debug)]
enum Arm {
    /// Three equations with rotation terms: u_F = u_T + θ_T × r.
    Equations,
    /// A kinematic coupling of the arm's end to the tip node as its reference node.
    NodeCoupling,
    /// The resultant force and moment applied at the tip.
    Direct,
    /// As `Equations`, the root held through a reference point coupled to it.
    HeldByPoint,
}

/// The arm's end F (a node of no element), r = (200, 50, 0) from the tip, and its load.
const R: [f64; 3] = [200.0, 50.0, 0.0];
const F: [f64; 3] = [0.0, 0.0, -100.0];

/// A cantilever of ten beam2 along X (root at the origin, tip node 11 at x = 1000) loaded
/// through a rigid arm to node 500.
fn arm(how: Arm) -> Session {
    let mut s = Session::default();
    for i in 0..=10u32 {
        s.execute("mesh.node.add", &json!({"label": 1 + i, "xyz": [100.0 * f64::from(i), 0.0, 0.0]})).unwrap();
    }
    for i in 0..10u32 {
        s.execute("mesh.element.add", &json!({"label": 1 + i, "kind": "beam2", "nodes": [1 + i, 2 + i]})).unwrap();
    }
    s.execute("mesh.node.add", &json!({"label": 500, "xyz": [1000.0 + R[0], R[1], R[2]]})).unwrap();
    s.execute("model.set.create", &json!({"name": "beam", "elements": (1..=10).collect::<Vec<u32>>()})).unwrap();
    s.execute("model.set.create", &json!({"name": "root", "nodes": [1]})).unwrap();
    s.execute("model.set.create", &json!({"name": "tip", "nodes": [11]})).unwrap();
    s.execute("model.set.create", &json!({"name": "end", "nodes": [500]})).unwrap();
    s.execute("model.material.create", &json!({"name": "Steel", "elastic": {"type": "isotropic", "young": 210000.0, "poisson": 0.3}})).unwrap();
    let section = json!({"name": "beam", "set": "beam", "material": "Steel", "kind": {"type": "beam", "profile": {"type": "rectangle", "width": 20.0, "height": 40.0}, "orientation": [0, 1, 0]}});
    s.execute("model.section.create", &section).unwrap();
    let mut loads = vec!["push"];
    let mut held = "clamp";
    match how {
        Arm::Direct => {
            s.execute("model.load.create", &json!({"name": "push", "type": "force", "target": {"set": "tip"}, "vector": F})).unwrap();
            let m = [R[1] * F[2] - R[2] * F[1], R[2] * F[0] - R[0] * F[2], R[0] * F[1] - R[1] * F[0]];
            s.execute("model.load.create", &json!({"name": "twist", "type": "moment", "target": {"set": "tip"}, "vector": m})).unwrap();
            loads.push("twist");
        }
        Arm::NodeCoupling => {
            s.execute("model.coupling.create", &json!({"name": "arm", "reference_node": 11, "set": "end", "kind": "kinematic"})).unwrap();
            s.execute("model.load.create", &json!({"name": "push", "type": "force", "target": {"set": "end"}, "vector": F})).unwrap();
        }
        Arm::Equations | Arm::HeldByPoint => {
            // u_F,k − u_T,k − (θ_T × r)_k = 0, (θ × r)_k = θ_a r_b − θ_b r_a.
            for k in 0..3usize {
                let (a, b) = ((k + 1) % 3, (k + 2) % 3);
                let dof = |d: usize| u8::try_from(d + 1).unwrap();
                let terms = json!([
                    {"node": 500, "dof": dof(k), "coefficient": 1.0},
                    {"node": 11, "dof": dof(k), "coefficient": -1.0},
                    {"node": 11, "dof": dof(3 + a), "coefficient": -R[b]},
                    {"node": 11, "dof": dof(3 + b), "coefficient": R[a]},
                ]);
                s.execute("model.equation.create", &json!({"name": format!("arm-{k}"), "terms": terms})).unwrap();
            }
            s.execute("model.load.create", &json!({"name": "push", "type": "force", "target": {"set": "end"}, "vector": F})).unwrap();
        }
    }
    if how == Arm::HeldByPoint {
        s.execute("model.reference_point.create", &json!({"name": "Base", "xyz": [-100.0, 0.0, 0.0]})).unwrap();
        s.execute("model.coupling.create", &json!({"name": "base", "reference_point": "Base", "set": "root", "kind": "kinematic"})).unwrap();
        s.execute("model.boundary_condition.create", &json!({"name": "ground", "type": "fixed", "target": {"reference_point": "Base"}})).unwrap();
        held = "ground";
    } else {
        s.execute("model.boundary_condition.create", &json!({"name": "clamp", "type": "fixed", "target": {"set": "root"}})).unwrap();
    }
    s.execute("model.step.create", &json!({"name": "Load", "procedure": {"type": "static"}, "boundary_conditions": [held], "loads": loads})).unwrap();
    s
}

fn motion(s: &mut Session, node: u32) -> [f64; 6] {
    let p = s.execute("solve.probe", &json!({"step": "Load", "nodes": [node]})).unwrap();
    let n = &p["nodes"][0];
    std::array::from_fn(|k| {
        let (key, i) = if k < 3 { ("displacement", k) } else { ("rotation", k - 3) };
        n[key][i].as_f64().unwrap_or_else(|| panic!("{key} in {p}"))
    })
}

#[test]
fn a_rigid_arm_by_equations_by_a_node_coupling_and_by_its_resultant_agree() {
    let mut direct = arm(Arm::Direct);
    // Before solving, the step's loads: F at the tip and its moment.
    let pre = direct.execute("model.step.resultant", &json!({"step": "Load"})).unwrap();
    assert!((pre["force"][2].as_f64().unwrap() - F[2]).abs() < 1e-12, "{pre}");
    let mut through_arm = arm(Arm::Equations);
    let arm_pre = through_arm.execute("model.step.resultant", &json!({"step": "Load", "about": [1000.0, 0.0, 0.0]})).unwrap();
    // The load at the arm's end about the tip: r × F.
    let m = [R[1] * F[2] - R[2] * F[1], R[2] * F[0] - R[0] * F[2], R[0] * F[1] - R[1] * F[0]];
    for k in 0..3 {
        assert!((arm_pre["moment"][k].as_f64().unwrap() - m[k]).abs() < 1e-9, "{arm_pre}");
    }
    direct.execute("solve.static", &json!({})).unwrap();
    let want = motion(&mut direct, 11);
    let scale = want.iter().take(3).fold(0.0f64, |m, x| m.max(x.abs()));
    assert!(scale > 1.0, "the tip should move visibly: {want:?}");
    let rot_scale = want.iter().skip(3).fold(0.0f64, |m, x| m.max(x.abs()));
    for how in [Arm::Equations, Arm::NodeCoupling, Arm::HeldByPoint] {
        let mut s = arm(how);
        let r = s.execute("solve.static", &json!({})).unwrap();
        assert!(r["energy"]["residual"].as_f64().unwrap() < 1e-9, "{how:?}: {r}");
        let tip = motion(&mut s, 11);
        for k in 0..6 {
            let tol = 1e-9 * if k < 3 { scale } else { rot_scale };
            assert!((tip[k] - want[k]).abs() <= tol, "{how:?} tip {k}: {} against {}", tip[k], want[k]);
        }
        // The arm's end follows the tip rigidly.
        let end = motion(&mut s, 500);
        let theta = [tip[3], tip[4], tip[5]];
        let follow = [theta[1] * R[2] - theta[2] * R[1], theta[2] * R[0] - theta[0] * R[2], theta[0] * R[1] - theta[1] * R[0]];
        for k in 0..3 {
            assert!((end[k] - tip[k] - follow[k]).abs() <= 1e-9 * scale, "{how:?} end {k}: {end:?} {tip:?}");
        }
        // The reactions balance the load about the origin, the root's reaction moment (and the
        // reference point holding it) included.
        let x = [1000.0 + R[0], R[1], R[2]];
        let applied = [x[1] * F[2] - x[2] * F[1], x[2] * F[0] - x[0] * F[2], x[0] * F[1] - x[1] * F[0]];
        let sums = s.execute("results.reactions", &json!({"step": "Load"})).unwrap();
        for k in 0..3 {
            let (force, moment) = (sums["total"]["force"][k].as_f64().unwrap(), sums["total"]["moment"][k].as_f64().unwrap());
            assert!((force + F[k]).abs() <= 1e-9 * 100.0, "{how:?} force {k}: {sums}");
            assert!((moment + applied[k]).abs() <= 1e-9 * 120_000.0, "{how:?} moment {k}: {sums}");
        }
        assert_eq!(sums["reference_points"].as_array().map(Vec::len), (how == Arm::HeldByPoint).then_some(1), "{sums}");
    }
}

#[test]
fn a_coupling_needs_a_reference_node_with_rotations() {
    let mut s = Session::default();
    for (l, x) in [(1u32, 0.0), (2, 1.0), (3, 0.0), (4, 0.0), (5, 0.0)] {
        let y = if l == 3 { 1.0 } else { 0.0 };
        let z = if l == 4 {
            1.0
        } else if l == 5 {
            2.0
        } else {
            0.0
        };
        s.execute("mesh.node.add", &json!({"label": l, "xyz": [x, y, z]})).unwrap();
    }
    s.execute("mesh.element.add", &json!({"label": 1, "kind": "tet4", "nodes": [1, 2, 3, 4]})).unwrap();
    s.execute("model.set.create", &json!({"name": "solid", "elements": [1]})).unwrap();
    s.execute("model.set.create", &json!({"name": "far", "nodes": [5]})).unwrap();
    s.execute("model.material.create", &json!({"name": "Steel", "elastic": {"type": "isotropic", "young": 210000.0, "poisson": 0.3}})).unwrap();
    s.execute("model.section.create", &json!({"name": "solid", "set": "solid", "material": "Steel", "kind": {"type": "solid"}})).unwrap();
    s.execute("model.coupling.create", &json!({"name": "c", "reference_node": 4, "set": "far", "kind": "kinematic"})).unwrap();
    s.execute("model.set.create", &json!({"name": "base", "nodes": [1, 2, 3]})).unwrap();
    s.execute("model.boundary_condition.create", &json!({"name": "fix", "type": "fixed", "target": {"set": "base"}})).unwrap();
    s.execute("model.step.create", &json!({"name": "Load", "procedure": {"type": "static"}, "boundary_conditions": ["fix"]})).unwrap();
    let e = s.execute("solve.static", &json!({})).unwrap_err().to_string();
    assert!(e.contains("reference node 4 has no rotations"), "{e}");
    // Both a reference point and a reference node, or neither, is refused at once.
    s.execute("model.reference_point.create", &json!({"name": "RP", "xyz": [0, 0, 3]})).unwrap();
    let both =
        s.execute("model.coupling.create", &json!({"name": "d", "reference_point": "RP", "reference_node": 4, "set": "far", "kind": "kinematic"}));
    assert!(both.unwrap_err().to_string().contains("not both"));
    let neither = s.execute("model.coupling.create", &json!({"name": "d", "set": "far", "kind": "kinematic"}));
    assert!(neither.unwrap_err().to_string().contains("not both"));
}
