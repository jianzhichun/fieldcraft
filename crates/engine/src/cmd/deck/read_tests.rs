use super::*;
use std::path::PathBuf;
use std::sync::atomic::{AtomicU64, Ordering};

static NEXT: AtomicU64 = AtomicU64::new(0);
fn folder() -> PathBuf {
    let path = std::env::temp_dir().join(format!("fieldcraft-deck-read-{}-{}", std::process::id(), NEXT.fetch_add(1, Ordering::Relaxed)));
    std::fs::create_dir_all(&path).unwrap();
    path
}

fn bar() -> Session {
    let mut s = Session::default();
    super::super::define::tests::tagged_bar(&mut s);
    s.run_script(&json!([
        {"command":"model.units","params":{"system":"mm-t-s-N-MPa"}},
        {"command":"model.set.create","params":{"name":"all","geometry":[{"body":"Bar"}]}},
        {"command":"model.set.create","params":{"name":"root","geometry":[{"body":"Bar","face":"left"}]}},
        {"command":"model.set.create","params":{"name":"end","geometry":[{"body":"Bar","face":"right"}]}},
        {"command":"model.material.create","params":{"name":"Steel","elastic":{"type":"isotropic","young":"210 GPa","poisson":0.3},"density":"7850 kg/m^3"}},
        {"command":"model.section.create","params":{"name":"BarSection","set":"all","material":"Steel","kind":{"type":"solid"},"formulation":{"incompatible_modes":true}}}
    ])).unwrap();
    constrain(&mut s);
    s
}

fn constrain(s: &mut Session) {
    s.run_script(&json!([
        {"command":"model.boundary_condition.create","params":{"name":"clamp","type":"fixed","target":{"set":"root"}}},
        {"command":"model.load.create","params":{"name":"push","type":"force","target":{"set":"end"},"vector":["0 N","0 N","-100 N"]}},
        {"command":"model.step.create","params":{"name":"Bend","procedure":{"type":"static"},"boundary_conditions":["clamp"],"loads":["push"]}}
    ]))
    .unwrap();
}

fn assert_unchanged(s: &Session, before: &Session) {
    assert_eq!(s.model, before.model);
    assert_eq!(s.document(), before.document());
    assert_eq!(s.journal, before.journal);
    assert_eq!(s.results_report(), before.results_report());
    assert_eq!(s.results.len(), before.results.len());
    for (name, (revision, result)) in &before.results {
        let (kept_revision, kept) = s.results.get(name).unwrap();
        assert_eq!(revision, kept_revision);
        assert!(std::sync::Arc::ptr_eq(result, kept));
    }
    assert_eq!(s.undo_depth(), before.undo_depth());
    assert_eq!(s.revision(), before.revision());
    assert_eq!(s.opened(), before.opened());
    assert_eq!(s.is_dirty(), before.is_dirty());
    assert_eq!(s.file_access, before.file_access);
    assert_eq!(s.view, before.view);
    assert_eq!(s.design.is_some(), before.design.is_some());
    if let (Some(kept), Some(original)) = (&s.design, &before.design) {
        assert!(std::sync::Arc::ptr_eq(kept, original));
    }
}

#[test]
fn read_replaces_only_after_success_and_writer_history_solves_the_same() {
    let dir = folder();
    let path = dir.join("original.inp");
    let mut s = bar();
    let original = s.execute("solve.static", &json!({"step":"Bend"})).unwrap();
    s.execute("deck.write", &json!({"format":"abaqus","path":path})).unwrap();
    s.path = Some(dir.join("previous.fieldcraft").to_string_lossy().into_owned());
    let result = s.execute("deck.read", &json!({"format":"abaqus","path":path,"units":"mm-t-s-N-MPa"})).unwrap();
    assert_eq!(result["nodes"], 12);
    assert_eq!(result["elements"]["hex8"], 2);
    assert_eq!(result["steps"], 1);
    assert_eq!(result["boundary_conditions"], 1);
    assert_eq!(result["loads"], 1);
    assert_eq!(result["units"], "mm-t-s-N-MPa");
    assert_eq!(result["history_imported"], true);
    assert!(!s.model.steps().is_empty() && !s.model.loads().is_empty() && !s.model.boundary_conditions().is_empty());
    assert_eq!(s.undo_depth(), (0, 0));
    assert!(s.journal.is_empty() && s.path.is_none() && s.result("Bend").is_none() && s.is_dirty());
    assert!(s.design.is_none() && s.surfaces.is_empty());
    let resumed = s.execute("solve.static", &json!({"step":"Bend"})).unwrap();
    let before = original["max_displacement"]["value"].as_f64().unwrap();
    let after = resumed["max_displacement"]["value"].as_f64().unwrap();
    assert!((before - after).abs() <= before.abs() * 1e-12, "{before} vs {after}");
    assert_eq!(original["max_displacement"]["node"], resumed["max_displacement"]["node"]);
}

#[test]
fn writer_roundtrips_fixed_and_symmetry_conditions_with_shared_nodes() {
    let dir = folder();
    let path = dir.join("shared-boundary.inp");
    let mut s = bar();
    s.execute("model.boundary_condition.create", &json!({"name":"sym","type":"symmetry","target":{"set":"all"},"plane":"x"})).unwrap();
    s.execute("model.step.activate", &json!({"step":"Bend","boundary_conditions":["sym"]})).unwrap();
    let original = s.execute("solve.static", &json!({"step":"Bend"})).unwrap();
    s.execute("deck.write", &json!({"format":"abaqus","path":path,"units":"mm-t-s-N-MPa"})).unwrap();
    s.execute("deck.read", &json!({"format":"abaqus","path":path,"units":"mm-t-s-N-MPa"})).unwrap();
    assert_eq!(s.model.steps().len(), 1);
    assert_eq!(s.model.steps()[0].boundary_conditions.len(), 2);
    assert!(
        s.model
            .boundary_conditions()
            .values()
            .any(|bc| matches!(bc, fieldcraft_model::BoundaryCondition::Fixed { target: fieldcraft_model::Target::Set(set) } if set == "root"))
    );
    assert!(s.model.boundary_conditions().values().any(|bc| matches!(bc, fieldcraft_model::BoundaryCondition::Symmetry { target: fieldcraft_model::Target::Set(set), plane: fieldcraft_model::Symmetry::X } if set == "all")));
    let resumed = s.execute("solve.static", &json!({"step":"Bend"})).unwrap();
    let before = original["max_displacement"]["value"].as_f64().unwrap();
    let after = resumed["max_displacement"]["value"].as_f64().unwrap();
    assert!((before - after).abs() <= before.abs() * 1e-12, "{before} vs {after}");
    assert_eq!(original["max_displacement"]["node"], resumed["max_displacement"]["node"]);
}

#[test]
fn command_built_four_node_total_force_roundtrips_through_multiple_steps() {
    let dir = folder();
    let path = dir.join("multi-step.inp");
    let mut s = bar();
    s.execute("model.step.create", &json!({"name":"Hold","procedure":{"type":"static"},"boundary_conditions":["clamp"],"loads":["push"]})).unwrap();
    s.execute("model.step.create", &json!({"name":"Modes","procedure":{"type":"frequency","modes":2},"boundary_conditions":["clamp"]})).unwrap();
    s.execute("deck.write", &json!({"format":"abaqus","path":path,"units":"mm-t-s-N-MPa"})).unwrap();
    s.execute("deck.read", &json!({"format":"abaqus","path":path,"units":"mm-t-s-N-MPa"})).unwrap();
    assert_eq!(s.model.steps().iter().map(|step| step.name.as_str()).collect::<Vec<_>>(), ["Bend", "Hold", "Modes"]);
    assert_eq!(s.model.boundary_conditions().len(), 1);
    assert_eq!(s.model.loads().len(), 1);
    let Some(fieldcraft_model::Load::Force {
        target: fieldcraft_model::Target::Set(set),
        vector,
        distribution: fieldcraft_model::Distribution::PerNode,
    }) = s.model.loads().values().next()
    else {
        panic!("{:?}", s.model.loads());
    };
    assert_eq!(set, "end");
    assert_eq!(*vector, [0.0, 0.0, -25.0]);
    assert_eq!(s.model.set(set).map(|set| set.nodes.len()), Some(4));
    assert_eq!(s.model.steps()[0].loads, s.model.steps()[1].loads);
    assert!(s.execute("solve.static", &json!({"step":"Hold"})).is_ok());
}

#[test]
fn every_read_error_keeps_model_results_path_undo_and_unsaved_work() {
    let dir = folder();
    let path = dir.join("bad.inp");
    let mut s = bar();
    s.execute("solve.static", &json!({"step":"Bend"})).unwrap();
    s.execute("file.save_as", &json!({"path":dir.join("saved.fieldcraft"),"results":true})).unwrap();
    s.execute("mesh.node.add", &json!({"label":99,"xyz":["5 mm","0 mm","0 mm"]})).unwrap();
    assert!(s.is_dirty());
    let before = s.clone();
    for text in [
        "",
        "*HEADING\nTitle\n",
        "*UNKNOWN\ndata\n",
        "*NSET,NSET=Empty\n",
        "*NODE\n0,0,0,0",
        "*NODE\n1,0,0,0\n*ELEMENT,TYPE=C3D4\n1,1,2,3,4",
        "*INCLUDE,INPUT=secret.inp",
        "*STEP\n*NODE\n9,1,2,3",
    ] {
        std::fs::write(&path, text).unwrap();
        assert!(s.execute("deck.read", &json!({"format":"abaqus","path":path})).is_err(), "{text}");
        assert_unchanged(&s, &before);
    }
    std::fs::write(&path, [0xff, 0xfe]).unwrap();
    for params in [
        json!({"format":"abaqus","path":path}),
        json!({"format":"nastran","path":path}),
        json!({"format":"abaqus"}),
        json!({"format":"abaqus","path":dir}),
        json!({"format":"abaqus","path":"/dev/zero"}),
        json!({"format":"abaqus","path":"x".repeat(100_000)}),
        json!({"format":"abaqus","path":path,"units":"guess"}),
    ] {
        assert!(s.execute("deck.read", &params).is_err());
        assert_unchanged(&s, &before);
    }
    // The existing undo stack is still usable, not merely the same depth.
    s.execute("edit.undo", &json!({})).unwrap();
    assert!(s.model.node(99).is_none());
}

#[test]
fn cooperative_read_cancellation_preserves_the_whole_previous_session() {
    let dir = folder();
    let path = dir.join("original.inp");
    let mut s = bar();
    s.execute("solve.static", &json!({"step":"Bend"})).unwrap();
    s.execute("deck.write", &json!({"format":"abaqus","path":path})).unwrap();
    s.path = Some(dir.join("prior.fieldcraft").to_string_lossy().into_owned());
    let before = s.clone();
    let progress = fieldcraft_model::progress::Progress::new();
    progress.cancel();
    let error =
        fieldcraft_model::progress::scoped(Some(progress), || s.execute("deck.read", &json!({"format":"abaqus","path":path,"units":"mm-t-s-N-MPa"})))
            .unwrap_err();
    assert!(error.is_cancelled(), "{error}");
    assert_unchanged(&s, &before);
    // Neither cancellation nor its reporter poisons the next ordinary import.
    assert!(s.execute("deck.read", &json!({"format":"abaqus","path":path})).is_ok());
}

#[test]
fn read_roots_default_units_and_unknown_output_are_explicit() {
    let dir = folder();
    let allowed = dir.join("allowed");
    std::fs::create_dir(&allowed).unwrap();
    let path = allowed.join("mesh.inp");
    let outside = dir.join("outside.inp");
    let text = format!("*NODE\n1,1,0,0\n{}", "*IGNORED\n".repeat(120));
    std::fs::write(&path, &text).unwrap();
    std::fs::write(&outside, &text).unwrap();
    let mut s = bar();
    s.execute("model.units", &json!({"system":"in-lbf-s-psi","overrides":{"length":"mm"}})).unwrap();
    s.file_access = fieldcraft_io::roots::Roots::new(Some(&allowed), None).unwrap();
    let before = s.clone();
    assert!(s.execute("deck.read", &json!({"format":"abaqus","path":outside})).is_err());
    assert_unchanged(&s, &before);
    let reply = s.execute("deck.read", &json!({"format":"abaqus","path":path})).unwrap();
    assert_eq!(reply["units"], "in-lbf-s-psi");
    assert_eq!(reply["unknown_count"], 120);
    assert_eq!(reply["unknown"].as_array().unwrap().len(), 100);
    let inch = fieldcraft_model::units::Quantity::Length.parse("1 in", crate::units::si()).unwrap();
    assert_eq!(s.model.node(1).unwrap().xyz, [inch, 0., 0.]);
    assert_eq!(s.file_access, before.file_access);
}

#[test]
fn the_session_import_caps_bound_the_read() {
    let dir = folder();
    let path = dir.join("original.inp");
    let mut s = bar();
    s.execute("deck.write", &json!({"format":"abaqus","path":path})).unwrap();
    for limits in [
        crate::Limits { max_import_nodes: 11, ..crate::Limits::default() },
        crate::Limits { max_import_elements: 1, ..crate::Limits::default() },
        crate::Limits { max_import_members: 4, ..crate::Limits::default() },
    ] {
        s.limits = limits;
        let before = s.clone();
        let error = s.execute("deck.read", &json!({"format":"abaqus","path":path,"units":"mm-t-s-N-MPa"})).unwrap_err().to_string();
        assert!(error.contains("limit"), "{error}");
        assert_unchanged(&s, &before);
    }
    s.limits = crate::Limits { max_import_nodes: 12, max_import_elements: 2, ..crate::Limits::default() };
    assert!(s.execute("deck.read", &json!({"format":"abaqus","path":path,"units":"mm-t-s-N-MPa"})).is_ok());
    assert_eq!(s.limits.max_import_nodes, 12, "the new document keeps the session's caps");
}

/// A cantilever of B31 beams given in a turned and shifted `*SYSTEM` (local x along global Y),
/// root held by a model-level `*BOUNDARY`, loaded at the end of a rigid arm (node 500, of no
/// element) through `constraints`, or by the arm's resultant at the tip when it is empty.
fn arm_deck(constraints: &str, loads: &str) -> String {
    let mut d = String::from("*HEADING\nrigid arm\n*SYSTEM\n10., 20., 30., 10., 21., 30.\n9., 20., 30.\n*NODE\n");
    for i in 0..=10 {
        d.push_str(&format!("{}, {}., 0., 0.\n", i + 1, 100 * i));
    }
    d.push_str("500, 1200., 50., 0.\n*SYSTEM\n*ELEMENT, TYPE=B31, ELSET=BEAM\n");
    for i in 1..=10 {
        d.push_str(&format!("{i}, {i}, {}\n", i + 1));
    }
    d.push_str("*MATERIAL, NAME=STEEL\n*ELASTIC\n210000., 0.3\n*BEAM SECTION, ELSET=BEAM, MATERIAL=STEEL, SECTION=RECT\n20., 40.\n0., 0., 1.\n");
    d.push_str("*NSET, NSET=ROOT\n1\n*BOUNDARY\nROOT, ENCASTRE\n");
    d.push_str(constraints);
    d.push_str("*STEP, NAME=LOAD\n*STATIC\n*CLOAD\n");
    d.push_str(loads);
    d.push_str("*END STEP\n");
    d
}

#[test]
fn kinematic_couplings_and_equations_carry_an_arm_like_its_resultant() {
    // r = (−50, 200, 0) mm from the tip in global axes, F = (0, 0, −100) N at the arm's end, so
    // the resultant at the tip is F and M = r × F = (−20000, −5000, 0) N·mm.
    let coupling = "*KINEMATIC COUPLING, REF NODE=11\n500, 1, 6\n";
    // u_F = u_T + θ_T × r, one equation per direction, zero coefficients as inputs write them.
    let equations = "*EQUATION\n4\n500, 1, 1., 11, 1, -1., 11, 6, 200., 11, 5, -0.\n3\n500, 2, 1., 11, 2, -1., 11, 6, 50.\n4\n500, 3, 1., 11, 3, -1., 11, 4, -200., 11, 5, -50.\n";
    let at_end = "500, 3, -100.\n";
    let resultant = "11, 3, -100.\n11, 4, -20000.\n11, 5, -5000.\n";
    let dir = folder();
    let mut tips = Vec::new();
    for (name, constraints, loads) in [("direct", "", resultant), ("coupling", coupling, at_end), ("equations", equations, at_end)] {
        let path = dir.join(format!("{name}.inp"));
        std::fs::write(&path, arm_deck(constraints, loads)).unwrap();
        let mut s = Session::default();
        let read = s.execute("deck.read", &json!({"format": "abaqus", "path": path, "units": "mm-t-s-N-MPa"})).unwrap();
        assert_eq!(read["couplings"], usize::from(name == "coupling"), "{read}");
        assert_eq!(read["equations"], if name == "equations" { 3 } else { 0 }, "{read}");
        assert_eq!(read["history_imported"], true, "{read}");
        // The system moved and turned the nodes: local (1000, 0, 0) is global (10, 1020, 30) mm.
        let tip = s.model.node(11).unwrap().xyz;
        for (got, want) in tip.iter().zip([0.010, 1.020, 0.030]) {
            assert!((got - want).abs() < 1e-12, "{tip:?}");
        }
        let r = s.execute("solve.static", &json!({"step": "LOAD"})).unwrap();
        assert!(r["energy"]["residual"].as_f64().unwrap() < 1e-9, "{name}: {r}");
        let p = s.execute("solve.probe", &json!({"step": "LOAD", "nodes": [11]})).unwrap();
        let n = &p["nodes"][0];
        let motion: Vec<f64> = (0..6).map(|k| n[if k < 3 { "displacement" } else { "rotation" }][k % 3].as_f64().unwrap()).collect();
        tips.push((name, motion));
    }
    let (_, want) = &tips[0];
    let scale = want.iter().take(3).fold(0.0f64, |m, x| m.max(x.abs()));
    let rot = want.iter().skip(3).fold(0.0f64, |m, x| m.max(x.abs()));
    assert!(scale > 0.1, "{want:?}");
    for (name, got) in &tips[1..] {
        for k in 0..6 {
            let tol = 1e-9 * if k < 3 { scale } else { rot };
            assert!((got[k] - want[k]).abs() <= tol, "{name} {k}: {got:?} against {want:?}");
        }
    }
}

#[test]
fn constraint_and_system_records_that_are_not_read_are_refused_with_their_line() {
    let dir = folder();
    for (constraints, why) in [
        ("*KINEMATIC COUPLING, REF NODE=11, ORIENTATION=LOCAL\n500, 1, 6\n", "ORIENTATION"),
        ("*KINEMATIC COUPLING, REF NODE=11\n500, 4, 2\n", "before the first"),
        ("*KINEMATIC COUPLING, REF NODE=11\n11, 1, 6\n", "reference node"),
        ("*EQUATION\n2\n500, 1, 1.\n", "fewer"),
        ("*EQUATION\n2\n500, 1, 1., 11, 1, -1., 11, 2, 1.\n", "more terms"),
        ("*EQUATION\n2\nROOTS, 1, 1., 11, 1, -1.\n*NSET, NSET=ROOTS\n1, 2\n", "has 2 nodes"),
        ("*EQUATION\n2\n500, 7, 1., 11, 1, -1.\n", "not 1 to 6"),
    ] {
        let path = dir.join("bad.inp");
        std::fs::write(&path, arm_deck(constraints, "500, 3, -100.\n")).unwrap();
        let e = Session::default().execute("deck.read", &json!({"format": "abaqus", "path": path, "units": "mm-t-s-N-MPa"})).unwrap_err().to_string();
        assert!(e.contains(why) && e.contains("line"), "{constraints}: {e}");
    }
    let path = dir.join("system.inp");
    std::fs::write(&path, arm_deck("", "11, 3, -100.\n").replace("10., 21., 30.\n9., 20., 30.\n", "10., 21., 30.\n")).unwrap();
    let e = Session::default().execute("deck.read", &json!({"format": "abaqus", "path": path, "units": "mm-t-s-N-MPa"})).unwrap_err().to_string();
    assert!(e.contains("*SYSTEM"), "{e}");
}

/// A 20 × 10 mm steel plate of two S4R (t = 2) in z = 0, with a massless B31 link given by
/// *BEAM GENERAL SECTION from its corner; two perturbation steps: element pressures, then gravity.
const PERTURBED: &str = "*NODE
1, 0., 0., 0.
2, 10., 0., 0.
3, 20., 0., 0.
4, 0., 10., 0.
5, 10., 10., 0.
6, 20., 10., 0.
7, 20., 0., -15.
*ELEMENT, TYPE=S4R, ELSET=PLATE
1, 1, 2, 5, 4
2, 2, 3, 6, 5
*ELEMENT, TYPE=B31, ELSET=LINK
3, 3, 7
*MATERIAL, NAME=STEEL
*ELASTIC
210000., 0.3
*DENSITY
7.85e-09
*MATERIAL, NAME=MASSLESS
*ELASTIC
210000., 0.3
*DENSITY
0.0
*SHELL SECTION, ELSET=PLATE, MATERIAL=STEEL
2., 5
*SECTION CONTROLS, NAME=SC, HOURGLASS=ENHANCED
*BEAM GENERAL SECTION, ELSET=LINK, MATERIAL=MASSLESS
13.63, 14.79, 0., 14.79, 29.57
1., 0., 0.
*NSET, NSET=BASE
1, 4, 7
*BOUNDARY
BASE, 1, 6
*STEP, NAME=PRESS.1, PERTURBATION
*STATIC
*DLOAD
1, P, 0.5
2, P, 0.25
*NODE OUTPUT
U
*END STEP
*STEP, NAME=WEIGHT, PERTURBATION
*STATIC
*DLOAD
PLATE, GRAV, 9810., 0., 0., -1.
*END STEP
";

#[test]
fn perturbation_steps_read_element_pressures_gravity_and_general_beam_sections() {
    let dir = folder();
    let path = dir.join("perturbed.inp");
    std::fs::write(&path, PERTURBED).unwrap();
    let mut s = Session::default();
    let read = s.execute("deck.read", &json!({"format": "abaqus", "path": path, "units": "mm-t-s-N-MPa"})).unwrap();
    assert_eq!(read["steps"], 2, "{read}");
    assert!(read["warnings"].to_string().contains("SECTION CONTROLS"), "{read}");
    // Each perturbation step has its own loads only; both keep the model-level boundary.
    let step = |n: &str| s.model.step(n).unwrap().clone();
    // The step's `.` is not a FieldCraft name character.
    assert!(read["warnings"].to_string().contains("`PRESS.1` is read as `PRESS_1`"), "{read}");
    let (press, weight) = (step("PRESS_1"), step("WEIGHT"));
    assert_eq!((press.loads.len(), weight.loads.len()), (1, 1));
    assert!(press.loads.is_disjoint(&weight.loads));
    assert_eq!(press.boundary_conditions, weight.boundary_conditions);
    let field = s.model.load(press.loads.iter().next().unwrap()).unwrap().clone();
    let fieldcraft_model::Load::PressureField { faces } = &field else { panic!("{field:?}") };
    assert_eq!(faces.len(), 2);
    // 0.5 MPa on 100 mm² and 0.25 on 100 mm², an element *DLOAD P acting along the shell normal
    // (+z): +75 N.
    let r = s.execute("model.step.resultant", &json!({"step": "PRESS_1"})).unwrap();
    assert!((r["force"][2].as_f64().unwrap() - 75.0).abs() < 1e-9, "{r}");
    // Gravity 9810 mm/s² down on the plate's 7.85e-9 × 2 × 200 t: m g, the massless link nothing.
    let m = 7.85e-9 * 2.0 * 200.0;
    let r = s.execute("model.step.resultant", &json!({"step": "WEIGHT"})).unwrap();
    assert!((r["force"][2].as_f64().unwrap() + m * 9810.0).abs() < 1e-9 * m * 9810.0, "{r}");
    let mass = s.execute("model.mass_properties", &json!({})).unwrap();
    assert!((mass["mass"][0].as_f64().unwrap() - m).abs() < 1e-12 * m, "{mass}");
    // The general section is read as given.
    let link = s.model.sections().values().find(|sec| matches!(sec.kind, fieldcraft_model::SectionKind::Beam { .. })).unwrap();
    let fieldcraft_model::SectionKind::Beam { profile: fieldcraft_model::BeamProfile::General { area, iy, iz, torsion, .. }, .. } = link.kind else {
        panic!()
    };
    for (got, want) in [(area, 13.63e-6), (iy, 14.79e-12), (iz, 14.79e-12), (torsion, 29.57e-12)] {
        assert!((got - want).abs() < 1e-9 * want, "{got} {want}");
    }
    // Both steps solve.
    for n in ["PRESS_1", "WEIGHT"] {
        let r = s.execute("solve.static", &json!({"step": n})).unwrap();
        assert!(r["energy"]["residual"].as_f64().unwrap() < 1e-9, "{n}: {r}");
    }
}

/// A layered plate (plies of their own angles, an element distribution of material axes turned
/// about the normal, an offset), a rigid arm by equations to a node of no element, pressures per
/// element and a force: the Abaqus deck written from it reads back to the same answers.
#[test]
fn a_written_deck_with_layers_equations_and_pressure_fields_solves_the_same() {
    let mut d = String::from("*NODE\n");
    for j in 0..3 {
        for i in 0..5 {
            d.push_str(&format!("{}, {}., {}., 0.\n", 1 + i + 5 * j, 100 * i, 50 * j));
        }
    }
    d.push_str("100, 450., 50., 0.\n101, 350., 50., 10.\n*ELEMENT, TYPE=S4R, ELSET=PLATE\n");
    for j in 0..2 {
        for i in 0..4 {
            let n = 1 + i + 5 * j;
            d.push_str(&format!("{}, {n}, {}, {}, {}\n", 1 + i + 4 * j, n + 1, n + 6, n + 5));
        }
    }
    d.push_str(concat!(
        "*MATERIAL, NAME=CFRP\n*ELASTIC, TYPE=LAMINA\n140000., 10000., 0.3, 5000., 5000., 3500.\n*DENSITY\n1.6e-9\n",
        "*MATERIAL, NAME=CORE\n*ELASTIC, TYPE=LAMINA\n100., 100., 0.3, 40., 40., 40.\n*DENSITY\n1e-10\n",
        "*DISTRIBUTION TABLE, NAME=AXES\nCOORD3D, COORD3D\n",
        "*DISTRIBUTION, LOCATION=ELEMENT, NAME=DIST, TABLE=AXES\n, 1., 0., 0., 0., 1., 0.\n3, 0.8, 0.6, 0., 0., 0., 1.\n6, 0., 1., 0., 1., 0., 0.\n",
        "*ORIENTATION, NAME=OR\nDIST\n3, 15.\n",
        "*SHELL SECTION, COMPOSITE, ELSET=PLATE, OFFSET=-0.25, ORIENTATION=OR\n1., 3, CFRP, 0.\n4., 3, CORE, 45.\n1., 3, CFRP, 90.\n",
        "*NSET, NSET=ROOT\n1, 6, 11\n*BOUNDARY\nROOT, ENCASTRE\n",
        // Node 100 rides on node 10 at r = (50, 0, 0): u = u₁₀ + θ₁₀ × r.
        "*EQUATION\n2\n100, 1, 1., 10, 1, -1.\n3\n100, 2, 1., 10, 2, -1., 10, 6, -50.\n3\n100, 3, 1., 10, 3, -1., 10, 5, 50.\n",
        // A coupling in the form Abaqus/CAE writes: a node surface, *COUPLING, *DISTRIBUTING.
        "*SURFACE, TYPE=NODE, NAME=TIPS\n4, 1.\n5, 1.\n14\n15, 1.\n*COUPLING, CONSTRAINT NAME=Tip-1, REF NODE=101, SURFACE=TIPS\n*DISTRIBUTING, WEIGHTING METHOD=UNIFORM\n1, 3\n4, 6\n",
        "*STEP, NAME=LOAD\n*STATIC\n*CLOAD\n100, 3, -10.\n101, 2, 5.\n*DLOAD\n2, P, 0.002\n7, P, -0.001\n8, P, 0.003\n*END STEP\n",
    ));
    let dir = folder();
    let first = dir.join("layers.inp");
    std::fs::write(&first, d).unwrap();
    let solve = |path: &PathBuf| -> (Session, Vec<f64>) {
        let mut s = Session::default();
        let read = s.execute("deck.read", &json!({"format": "abaqus", "path": path, "units": "mm-t-s-N-MPa"})).unwrap();
        assert_eq!((read["couplings"].as_u64(), read["equations"].as_u64()), (Some(1), Some(3)), "{read}");
        let tip = s.model.couplings().values().next().unwrap();
        assert_eq!((tip.kind, tip.reference_node, tip.dofs.list().len()), (fieldcraft_model::CouplingKind::Distributing, Some(101), 6));
        let r = s.execute("solve.static", &json!({"step": "LOAD"})).unwrap();
        assert!(r["energy"]["residual"].as_f64().unwrap() < 1e-9, "{r}");
        let p = s.execute("solve.probe", &json!({"step": "LOAD", "nodes": (1..=15).chain([100, 101]).collect::<Vec<u32>>()})).unwrap();
        let mut u = Vec::new();
        for n in p["nodes"].as_array().unwrap() {
            for key in ["displacement", "rotation"] {
                u.extend(n[key].as_array().into_iter().flatten().map(|x| x.as_f64().unwrap()));
            }
        }
        (s, u)
    };
    let (mut s, want) = solve(&first);
    let second = dir.join("written.inp");
    s.execute("deck.write", &json!({"format": "abaqus", "path": second, "units": "mm-t-s-N-MPa"})).unwrap();
    let text = std::fs::read_to_string(&second).unwrap();
    for needle in [
        "*SHELL SECTION, ELSET=PLATE, COMPOSITE, OFFSET=-0.25, ORIENTATION=ORI-",
        "CONTROLS=HOURGLASS-ENHANCED",
        "*SECTION CONTROLS, NAME=HOURGLASS-ENHANCED, HOURGLASS=ENHANCED",
        "*DISTRIBUTION, LOCATION=ELEMENT",
        "*EQUATION",
        ", P, ",
        "ALLSE, ALLWK",
    ] {
        assert!(text.contains(needle), "{needle} missing:\n{text}");
    }
    let same = |got: &[f64], want: &[f64]| {
        assert_eq!(got.len(), want.len());
        let scale = want.iter().fold(0.0f64, |m, x| m.max(x.abs()));
        assert!(scale > 1e-3, "{want:?}");
        for (k, (g, w)) in got.iter().zip(want).enumerate() {
            assert!((g - w).abs() <= 1e-9 * scale, "{k}: {g} against {w}");
        }
    };
    let (_, got) = solve(&second);
    same(&got, &want);
    // Material axes along each element's first edge are written out per element.
    let section = s.model.sections().keys().next().unwrap().clone();
    s.execute("model.section.orientation", &json!({"name": section, "rule": "first_edge", "clear": true})).unwrap();
    let edges = dir.join("edges.inp");
    s.execute("deck.write", &json!({"format": "abaqus", "path": edges, "units": "mm-t-s-N-MPa"})).unwrap();
    s.execute("solve.static", &json!({"step": "LOAD"})).unwrap();
    let p = s.execute("solve.probe", &json!({"step": "LOAD", "nodes": (1..=15).chain([100, 101]).collect::<Vec<u32>>()})).unwrap();
    let mut want = Vec::new();
    for n in p["nodes"].as_array().unwrap() {
        for key in ["displacement", "rotation"] {
            want.extend(n[key].as_array().into_iter().flatten().map(|x| x.as_f64().unwrap()));
        }
    }
    let (_, got) = solve(&edges);
    same(&got, &want);
}

/// Element output asks section forces of general beam sections, which have no section points
/// (Abaqus warns per element when stress is asked of them).
#[test]
fn element_output_asks_section_forces_of_general_beam_sections() {
    let deck = concat!(
        "*NODE\n1, 0., 0., 0.\n2, 100., 0., 0.\n3, 200., 0., 0.\n",
        "*ELEMENT, TYPE=B31, ELSET=BAR\n1, 1, 2\n*ELEMENT, TYPE=B31, ELSET=ROD\n2, 2, 3\n",
        "*MATERIAL, NAME=STEEL\n*ELASTIC\n210000., 0.3\n",
        "*BEAM GENERAL SECTION, ELSET=BAR, MATERIAL=STEEL\n100., 833., 0., 833., 1400.\n0., 0., 1.\n",
        "*BEAM SECTION, ELSET=ROD, MATERIAL=STEEL, SECTION=CIRC\n5.\n0., 0., 1.\n",
        "*NSET, NSET=ROOT\n1\n*BOUNDARY\nROOT, ENCASTRE\n*STEP, NAME=LOAD\n*STATIC\n*CLOAD\n3, 2, -10.\n*END STEP\n",
    );
    let dir = folder();
    let first = dir.join("beams.inp");
    std::fs::write(&first, deck).unwrap();
    let mut s = Session::default();
    s.execute("deck.read", &json!({"format": "abaqus", "path": first, "units": "mm-t-s-N-MPa"})).unwrap();
    let written = dir.join("beams-written.inp");
    s.execute("deck.write", &json!({"format": "abaqus", "path": written, "units": "mm-t-s-N-MPa"})).unwrap();
    let text = std::fs::read_to_string(&written).unwrap();
    let rod = s
        .model
        .sections()
        .values()
        .find(|x| matches!(x.kind, fieldcraft_model::SectionKind::Beam { profile: fieldcraft_model::BeamProfile::Circle { .. }, .. }))
        .unwrap()
        .set
        .clone();
    let bar = s
        .model
        .sections()
        .values()
        .find(|x| matches!(x.kind, fieldcraft_model::SectionKind::Beam { profile: fieldcraft_model::BeamProfile::General { .. }, .. }))
        .unwrap()
        .set
        .clone();
    // Stress and strain where there are section points; section forces and strains on the
    // general section, which has none.
    assert!(text.contains(&format!("*ELEMENT OUTPUT, ELSET={rod}\nS, E\n")), "{text}");
    assert!(text.contains(&format!("*ELEMENT OUTPUT, ELSET={bar}\nSF, SE\n")) && !text.contains("*ELEMENT OUTPUT\n"), "{text}");
}

/// Regressions of 12-07 (Nastran customer decks): an RBE3 whose reference grid is on no element
/// takes a moment (it has six degrees of freedom; the model check counts it as rotational), and a
/// CONM2 on that grid under gravity solves (its translations needed by the mass do not take the
/// rotations away).
#[test]
fn an_rbe3_reference_off_the_mesh_takes_a_moment_and_a_point_mass() {
    let mut d = String::from("SOL 101\nCEND\nSUBCASE 1\n  LABEL = MX\n  SPC = 1\n  LOAD = 42\nSUBCASE 2\n  LABEL = GZ\n  SPC = 1\n  LOAD = 40\nBEGIN BULK\n");
    for j in 0..3 {
        for i in 0..3 {
            d.push_str(&format!("GRID,{},,{}.,{}.,0.\n", 3 * j + i + 1, 10 * i, 10 * j));
        }
    }
    for (e, (a, b, c, q)) in [(1, 2, 5, 4), (2, 3, 6, 5), (4, 5, 8, 7), (5, 6, 9, 8)].into_iter().enumerate() {
        d.push_str(&format!("CQUAD4,{},1,{a},{b},{c},{q}\n", e + 1));
    }
    d.push_str("PSHELL,1,1,2.,1,,1\nMAT1,1,210000.,,.3,7.85-9\nSPC1,1,123456,1,4,7\n");
    d.push_str("GRID,800,,25.,10.,15.\nRBE3,801,,800,123456,1.0,123,2,3,5\n,6,8,9\nCONM2,802,800,0,.002,0.,0.,0.\n");
    d.push_str("MOMENT,42,800,,500.,1.,0.,0.\nGRAV,40,,9810.,0.,0.,-1.\nENDDATA\n");
    let dir = folder();
    let path = dir.join("rbe3.bdf");
    std::fs::write(&path, d).unwrap();
    let mut s = Session::default();
    let read = s.execute("deck.read", &json!({"format": "nastran", "path": path, "units": "mm-t-s-N-MPa"})).unwrap();
    assert_eq!(read["unknown_count"], 0, "{read}");
    for (step, k) in [("MX", 3usize), ("GZ", 2)] {
        let r = s.execute("solve.static", &json!({"step": step})).unwrap();
        assert!(r["energy"]["residual"].as_f64().unwrap() < 1e-9, "{step}: {r}");
        let p = s.execute("solve.probe", &json!({"step": step, "nodes": [800]})).unwrap();
        let n = &p["nodes"][0];
        let v = if k < 3 { n["displacement"][k].as_f64().unwrap() } else { n["rotation"][k - 3].as_f64().unwrap() };
        assert!(v.abs() > 0.0 && v.is_finite(), "{step}: {p}");
    }
}

/// Several static steps solved as one series (solve.static `steps`, and solve.run for
/// consecutive static steps) give each step the result it has alone: three load cases on one
/// support share a factorization, a fourth on another support factors its own.
#[test]
fn a_series_of_static_steps_solves_each_as_alone() {
    let mut d = String::from("SOL 101\nCEND\n");
    for (sid, load, spc) in [(1, 41, 1), (2, 42, 1), (3, 43, 1), (4, 41, 2)] {
        d.push_str(&format!("SUBCASE {sid}\n  LABEL = C{sid}\n  SPC = {spc}\n  LOAD = {load}\n"));
    }
    d.push_str("BEGIN BULK\n");
    for j in 0..3 {
        for i in 0..5 {
            d.push_str(&format!("GRID,{},,{}.,{}.,0.\n", 5 * j + i + 1, 10 * i, 10 * j));
        }
    }
    let mut e = 1;
    for j in 0..2 {
        for i in 0..4 {
            let a = 5 * j + i + 1;
            d.push_str(&format!("CQUAD4,{e},1,{a},{},{},{}\n", a + 1, a + 6, a + 5));
            e += 1;
        }
    }
    d.push_str("PSHELL,1,1,2.,1,,1\nMAT1,1,210000.,,.3,7.85-9\nSPC1,1,123456,1,6,11\nSPC1,2,123456,1,6,11,2,7,12\n");
    d.push_str("FORCE,41,15,,10.,0.,0.,1.\nFORCE,42,5,,10.,0.,1.,0.\nMOMENT,43,10,,100.,1.,0.,0.\nENDDATA\n");
    let dir = folder();
    let path = dir.join("series.bdf");
    std::fs::write(&path, d).unwrap();
    let read = |s: &mut Session| {
        s.execute("deck.read", &json!({"format": "nastran", "path": path, "units": "mm-t-s-N-MPa"})).unwrap();
    };
    let probe = |s: &mut Session, step: &str| -> Vec<f64> {
        let p = s.execute("solve.probe", &json!({"step": step, "nodes": [5, 10, 15]})).unwrap();
        p["nodes"].as_array().unwrap().iter().flat_map(|n| (0..3).map(move |k| n["displacement"][k].as_f64().unwrap())).collect()
    };
    let steps = ["C1", "C2", "C3", "C4"];
    let mut alone = Session::default();
    read(&mut alone);
    let mut want = Vec::new();
    for st in steps {
        alone.execute("solve.static", &json!({"step": st})).unwrap();
        want.push(probe(&mut alone, st));
    }
    let mut series = Session::default();
    read(&mut series);
    let r = series.execute("solve.static", &json!({"steps": steps})).unwrap();
    assert_eq!(r["steps"].as_array().unwrap().len(), 4, "{r}");
    // each step's summary in the display units, as the step's own reply gives it
    let one = alone.execute("solve.static", &json!({"step": "C1"})).unwrap();
    for key in ["max_displacement", "max_von_mises"] {
        assert_eq!(r["steps"][0][key]["value"], one[key]["value"], "{key}: {r} against {one}");
    }
    assert_eq!(r["steps"][0]["reaction_total"], one["reaction_total"], "{r} against {one}");
    let mut all = Session::default();
    read(&mut all);
    all.execute("solve.run", &json!({})).unwrap();
    for (k, st) in steps.iter().enumerate() {
        for s in [&mut series, &mut all] {
            let got = probe(s, st);
            let scale = want[k].iter().fold(0.0f64, |m, x| m.max(x.abs()));
            assert!(scale > 0.0);
            for (g, w) in got.iter().zip(&want[k]) {
                assert!((g - w).abs() <= 1e-9 * scale, "{st}: {got:?} against {:?}", want[k]);
            }
        }
    }
    assert!(series.execute("solve.static", &json!({"steps": steps, "step": "C1"})).is_err());
    let _ = std::fs::remove_dir_all(&dir);
}

/// Relative agreement of a solve before and after a write → read round trip: the deck carries
/// every number exactly (`numbers_read_back_exactly` in the decks tests), so the two solves differ
/// only by round-off; the bar the other round-trip tests here use.
const ROUND_TRIP: f64 = 1e-12;

/// Equal within [`ROUND_TRIP`] relative to `scale`, the magnitude the values are measured against.
fn close(a: f64, b: f64, scale: f64) -> bool {
    (a - b).abs() <= scale * ROUND_TRIP
}

/// The oracle's recipe with `solve.static` and (optionally) the commands it names dropped, plus `model.units`
/// first so its millimetre and MPa numbers mean what they say.
fn recipe_commands(recipe: &str, dropped: impl Fn(&Value) -> bool) -> Value {
    let commands: Vec<Value> = serde_json::from_str::<Vec<Value>>(recipe).unwrap().into_iter().filter(|command| !dropped(command)).collect();
    let mut script = vec![json!({"command":"model.units","params":{"system":"mm-t-s-N-MPa"}})];
    script.extend(commands);
    Value::Array(script)
}

fn is_command(command: &Value, id: &str) -> bool {
    command["command"].as_str() == Some(id)
}

/// Two oracle recipes in generalized plane strain: the model's section, reference point and reference-point
/// loads survive deck.write and deck.read, and the static solve gives the same displacements.
#[test]
fn generalized_plane_strain_oracle_models_read_back_and_solve_the_same() {
    let cases = [
        ("tension", include_str!("../../../../../tests/oracle/generalized-plane-strain-tension/recipe.json")),
        ("bending", include_str!("../../../../../tests/oracle/generalized-plane-strain-bending/recipe.json")),
    ];
    for (case, recipe) in cases {
        let dir = folder();
        let path = dir.join(format!("{case}.inp"));
        let mut s = Session::default();
        s.run_script(&recipe_commands(recipe, |command| is_command(command, "solve.static"))).unwrap();
        let before_point = s.model.reference_points().values().next().cloned().unwrap();
        let original = s.execute("solve.static", &json!({})).unwrap();
        s.execute("deck.write", &json!({"format":"abaqus","path":path})).unwrap();
        s.execute("deck.read", &json!({"format":"abaqus","path":path,"units":"mm-t-s-N-MPa"})).unwrap();

        let points: Vec<_> = s.model.reference_points().values().collect();
        assert_eq!(points.len(), 1, "{case}: one reference point");
        assert_eq!(points[0].label, before_point.label, "{case}: label");
        assert!(points[0].xyz.iter().zip(before_point.xyz).all(|(a, b)| close(*a, b, 1.0)), "{case}: xyz {:?}", points[0].xyz);
        let sections: Vec<_> = s.model.sections().values().collect();
        assert_eq!(sections.len(), 1, "{case}: one section");
        assert!(matches!(sections[0].kind, fieldcraft_model::SectionKind::GeneralizedPlaneStrain { .. }), "{case}");
        assert!(sections[0].reference_point.is_some(), "{case}: the section names its reference point");
        let loads_on_point = s.model.steps()[0]
            .loads
            .iter()
            .filter(|name| {
                use fieldcraft_model::{Load, Target};
                matches!(
                    s.model.load(name),
                    Some(Load::Force { target: Target::ReferencePoint(_), .. } | Load::Moment { target: Target::ReferencePoint(_), .. })
                )
            })
            .count();
        assert!(loads_on_point >= 1, "{case}: a load on the reference point");

        let resumed = s.execute("solve.static", &json!({})).unwrap();
        let scale = original["max_displacement"]["value"].as_f64().unwrap();
        assert_eq!(original["max_displacement"]["node"], resumed["max_displacement"]["node"], "{case}");
        assert!(close(scale, resumed["max_displacement"]["value"].as_f64().unwrap(), scale), "{case}: max displacement");
        let (before, after) = (&original["reference_points"][0]["displacement"], &resumed["reference_points"][0]["displacement"]);
        for (a, b) in before.as_array().unwrap().iter().zip(after.as_array().unwrap()) {
            assert!(close(a.as_f64().unwrap(), b.as_f64().unwrap(), scale), "{case}: reference point {before} vs {after}");
        }
    }
}

/// The NAFEMS LE7 axisymmetric shell (its pressure swapped for a ring force) keeps its shell section and its
/// beam2 meridian through deck.write and deck.read, and solves the same.
#[test]
fn axisymmetric_shell_model_reads_back_and_solves_the_same() {
    let dir = folder();
    let path = dir.join("shell.inp");
    let recipe = include_str!("../../../../../tests/oracle/nafems-le7-axisymmetric-shell/recipe.json");
    let dropped = |command: &Value| {
        is_command(command, "solve.static") || is_command(command, "model.step.create") || command["params"]["name"].as_str() == Some("pressure")
    };
    let mut script = recipe_commands(recipe, dropped);
    let ring = json!([
        {"command":"model.load.create","params":{"name":"ring","type":"force","target":{"set":"F"},"vector":[1.0,0,0]}},
        {"command":"model.step.create","params":{"name":"Ring","procedure":{"type":"static"},"boundary_conditions":["F","A"],"loads":["ring"]}}
    ]);
    script.as_array_mut().unwrap().extend(ring.as_array().unwrap().iter().cloned());
    let mut s = Session::default();
    s.run_script(&script).unwrap();
    let section = s.model.sections().values().next().unwrap().clone();
    let original = s.execute("solve.static", &json!({"step":"Ring"})).unwrap();
    s.execute("deck.write", &json!({"format":"abaqus","path":path})).unwrap();
    s.execute("deck.read", &json!({"format":"abaqus","path":path,"units":"mm-t-s-N-MPa"})).unwrap();

    let read = s.model.sections().values().next().unwrap();
    match (&read.kind, &section.kind) {
        (
            fieldcraft_model::SectionKind::AxisymmetricShell { thickness: got },
            fieldcraft_model::SectionKind::AxisymmetricShell { thickness: want },
        ) => {
            assert!(close(*got, *want, *want), "thickness {got} vs {want}");
        }
        other => panic!("section kind: {other:?}"),
    }
    assert!(s.model.elements().values().all(|element| element.kind == fieldcraft_model::ElementKind::Beam2), "every element is beam2");
    let resumed = s.execute("solve.static", &json!({"step":"Ring"})).unwrap();
    let scale = original["max_displacement"]["value"].as_f64().unwrap();
    assert_eq!(original["max_displacement"]["node"], resumed["max_displacement"]["node"]);
    assert!(close(scale, resumed["max_displacement"]["value"].as_f64().unwrap(), scale), "max displacement");
}

/// The solved displacement of every node of `step`, in node order.
fn displacement_field(s: &Session, step: &str) -> Vec<(u32, [f64; 3])> {
    match s.result(step).map(|r| r.as_ref()) {
        Some(crate::StepResult::Implicit(fieldcraft_solver::StepResult::Static(r))) => {
            r.nodes.iter().copied().zip(r.displacement.iter().copied()).collect()
        }
        other => panic!("no static result for {step}: {}", other.is_some()),
    }
}

/// NAFEMS LE7 with axisymmetric shells under its internal pressure (element `*DLOAD` P) solves to the same displacement field, node by node and sign by sign, after a round trip: a pressure read with the wrong sign or on the wrong edges would move it.
#[test]
fn pressurised_axisymmetric_shell_model_solves_the_same_field() {
    let dir = folder();
    let path = dir.join("le7-shell.inp");
    let recipe = include_str!("../../../../../tests/oracle/nafems-le7-axisymmetric-shell/recipe.json");
    let mut s = Session::default();
    s.run_script(&recipe_commands(recipe, |command| is_command(command, "solve.static"))).unwrap();
    let step = s.model.steps()[0].name.clone();
    s.execute("solve.static", &json!({ "step": step })).unwrap();
    let before = displacement_field(&s, &step);
    s.execute("deck.write", &json!({"format":"abaqus","path":path,"units":"mm-t-s-N-MPa"})).unwrap();
    let read = s.execute("deck.read", &json!({"format":"abaqus","path":path,"units":"mm-t-s-N-MPa"})).unwrap();
    assert_eq!(read["history_imported"], true, "{read}");
    s.execute("solve.static", &json!({ "step": step })).unwrap();
    let after = displacement_field(&s, &step);
    let scale = before.iter().flat_map(|(_, u)| u.iter().map(|v| v.abs())).fold(0.0, f64::max);
    assert!(scale > 0.0);
    assert_eq!(before.len(), after.len());
    for ((n, u), (m, v)) in before.iter().zip(&after) {
        assert_eq!(n, m);
        for k in 0..3 {
            assert!(close(u[k], v[k], scale), "node {n} component {k}: {} vs {}", u[k], v[k]);
        }
    }
}

/// A row on the set of every node, reference node included, splits by direction: 1-2 reach the mesh and 3-5 the reference point. With the plate held in plane, the thickness force stretches it by F·L/(D·A), D the constrained modulus.
#[test]
fn generalized_plane_strain_rows_on_a_set_with_the_reference_node_solve_to_theory() {
    let deck = "*NODE\n1,0.,0.,0.\n2,2.,0.,0.\n3,2.,1.,0.\n4,0.,1.,0.\n900,1.,0.5,0.\n*NSET,NSET=NALL\n1,2,3,4,900\n*ELEMENT,TYPE=CPEG4,ELSET=all\n1,1,2,3,4\n*MATERIAL,NAME=Steel\n*ELASTIC\n210000.,0.3\n*DENSITY\n7.85e-9\n*SOLID SECTION,ELSET=all,MATERIAL=Steel,REF NODE=900\n2.\n*STEP,NAME=Load\n*STATIC\n*BOUNDARY\nNALL,1,2,0.\n*CLOAD\nNALL,3,5.\n*END STEP\n";
    let path = folder().join("wider-set.inp");
    std::fs::write(&path, deck).unwrap();
    let mut s = Session::default();
    s.execute("deck.read", &json!({"format":"abaqus","path":path,"units":"mm-t-s-N-MPa"})).unwrap();
    let reply = s.execute("solve.static", &json!({"step":"Load"})).unwrap();
    let (young, nu, thickness, area, force) = (210_000.0_f64, 0.3_f64, 2.0, 2.0, 5.0);
    let constrained = young * (1.0 - nu) / ((1.0 + nu) * (1.0 - 2.0 * nu));
    let expected = force * thickness / (constrained * area);
    let uz = reply["reference_points"][0]["displacement"][2].as_f64().unwrap();
    assert!(close(uz, expected, expected), "Uz {uz} vs {expected}");
}

#[test]
fn component_sets_write_as_hypermesh_components_and_read_back() {
    let dir = folder();
    let path = dir.join("components.bdf");
    let mut s = Session::default();
    s.execute("model.units", &json!({"system":"mm-t-s-N-MPa"})).unwrap();
    let m = s
        .execute("mesh.shell.faces", &json!({"plates":[{"name":"Floor","outline":[[0,0,0],[100,0,0],[100,60,0],[0,60,0]]}],"size":10,"name":"Shell"}))
        .unwrap();
    let n = m["elements"].as_u64().unwrap() as u32;
    s.run_script(&json!([
        {"command":"model.material.create","params":{"name":"Steel","elastic":{"type":"isotropic","young":"210 GPa","poisson":0.3}}},
        {"command":"model.set.create","params":{"name":"FLOOR_PART","elements":(1..=n).collect::<Vec<u32>>(),"component":true}},
        {"command":"model.section.create","params":{"name":"FloorSection","set":"FLOOR_PART","material":"Steel","kind":{"type":"shell","thickness":"2 mm"}}},
        {"command":"model.step.create","params":{"name":"Load","procedure":{"type":"static"}}}
    ]))
    .unwrap();
    // A component groups elements: a set of nodes alone is refused.
    let e = s.execute("model.set.create", &json!({"name":"tips","nodes":[1],"component":true})).unwrap_err().to_string();
    assert!(e.starts_with("invalid input: "), "{e}");
    let r = s.execute("deck.write", &json!({"format":"nastran","path":path})).unwrap();
    assert!(!r["warnings"].to_string().contains("also in component"), "{r}");
    let text = std::fs::read_to_string(&path).unwrap();
    assert!(text.lines().any(|l| l.starts_with("$HMNAME COMP") && l.contains("\"FLOOR_PART\"")), "{text}");
    s.execute("deck.read", &json!({"format":"nastran","path":path,"units":"mm-t-s-N-MPa"})).unwrap();
    assert!(s.model.sets().get("FLOOR_PART").is_some_and(|x| x.component), "{:?}", s.model.sets().keys().collect::<Vec<_>>());
}

#[test]
fn overlapping_components_warn_when_written() {
    let dir = folder();
    let path = dir.join("overlap.bdf");
    let mut s = bar();
    s.execute("model.set.create", &json!({"name":"A","elements":[1, 2],"component":true})).unwrap();
    s.execute("model.set.create", &json!({"name":"B","elements":[2],"component":true})).unwrap();
    let r = s.execute("deck.write", &json!({"format":"nastran","path":path})).unwrap();
    let w = r["warnings"].to_string();
    assert!(w.contains("set `B`") && w.contains("1 of its elements are also in component `A`"), "{w}");
}
