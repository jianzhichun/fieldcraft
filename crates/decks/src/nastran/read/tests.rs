//! Handwritten decks only.

use super::*;

fn read(text: &str) -> Read {
    read_limited(text, Preset::MmTonneS, Limits::default()).unwrap()
}

fn fails(text: &str) -> String {
    read_limited(text, Preset::MmTonneS, Limits::default()).unwrap_err().to_string()
}

#[test]
fn nastran_reals() {
    for (s, v) in [
        ("1.", 1.0),
        (".5", 0.5),
        ("-2.5E+3", -2500.0),
        ("2.5D3", 2500.0),
        ("1.5-3", 1.5e-3),
        ("-2.08118650479-5", -2.08118650479e-5),
        ("7", 7.0),
        ("3.+2", 300.0),
    ] {
        assert_eq!(parse_real(s), Some(v), "{s}");
    }
    for s in ["", "abc", "1..2", "inf", "NaN", "1-2-3"] {
        assert_eq!(parse_real(s), None, "{s}");
    }
}

#[test]
fn a_pbeam_rounded_at_the_disc_bound_keeps_its_numbers() {
    let input =
        "GRID,1,,0.,0.,0.\nGRID,2,,10.,0.,0.\nCBEAM,1,2,1,2,0.,1.,0.\nPBEAM,2,1,3.141593,.7853982,.7853982,0.,1.5707964\nMAT1,1,100000.,,.3\n";
    let r = read(input);
    let section = r.model.sections().values().next().unwrap();
    let SectionKind::Beam { profile: BeamProfile::General { area, iy, iz, torsion, .. }, .. } = section.kind else { panic!("{section:?}") };
    assert!((area - 3.141593e-6).abs() < 1e-20);
    assert!((iy - 0.7853982e-12).abs() < 1e-26 && iy == iz);
    assert!((torsion - 1.5707964e-12).abs() < 1e-26);
    assert!(fails(&input.replace(".7853982", ".784").replace("1.5707964", "1.5")).contains("below A²/2π"));
}

/// Areas and inertias printed to seven digits can put I1 + I2 a fraction of a ppm under A²/2π:
/// read as given, with a warning; a shortfall of a tenth of a percent is still a units mistake.
#[test]
fn a_pbeam_a_fraction_of_a_ppm_under_the_disc_bound_reads_with_a_warning() {
    // A² / 2π = 1.000000552 · (I1 + I2)
    let a = (2.0 * std::f64::consts::PI * 2.0 * 1.000000552f64).sqrt();
    let input = format!("GRID,1,,0.,0.,0.\nGRID,2,,10.,0.,0.\nCBEAM,1,2,1,2,0.,1.,0.\nPBEAM,2,1,{a:.9},1.,1.,0.,1.\nMAT1,1,100000.,,.3\n");
    let r = read(&input);
    assert!(r.warnings.iter().any(|w| w.contains("ppm below A²/2π")), "{:?}", r.warnings);
}

/// A shell's reference plane may lie outside its section (ZOFFS beyond half the thickness), as
/// Nastran allows: the offset is kept as given, in thicknesses.
#[test]
fn zoffs_beyond_half_the_thickness_reads_as_given() {
    let input = "GRID,1,,0.,0.,0.\nGRID,2,,10.,0.,0.\nGRID,3,,10.,10.,0.\nGRID,4,,0.,10.,0.\nCQUAD4,1,1,1,2,3,4,,1.5\nPSHELL,1,1,2.,1,,1\nMAT1,1,210000.,,.3\n";
    let r = read(input);
    let section = r.model.sections().values().next().unwrap();
    let SectionKind::Shell { offset, .. } = section.kind else { panic!("{section:?}") };
    assert!((offset + 0.75).abs() < 1e-12, "{offset}");
}

/// The same two grids and a shell in small, large and free fields.
#[test]
fn small_large_and_free_fields_read_alike() {
    let small = "\
GRID           1             0.0     0.0     0.0
GRID           2             10.     0.0     0.0
GRID           3             10.     10.     0.0
GRID           4             0.0     10.     0.0
CQUAD4        11       5       1       2       3       4
PSHELL         5       7      2.       7               7
MAT1           7  70000.             .3  2.7-9
";
    let large = "\
GRID*                  1                             0.0             0.0
*                    0.0
GRID*                  2                             10.             0.0
*                    0.0
GRID*                  3                             10.             10.
*                    0.0
GRID*                  4                             0.0             10.
*                    0.0
CQUAD4*               11               5               1               2
*                      3               4
PSHELL*                5               7              2.               7
*                                      7
MAT1*                  7          70000.                              .3
*                  2.7-9
";
    let free = "\
GRID,1,,0.,0.,0.
GRID,2,,10.,0.,0.
GRID,3,,10.,10.,0.
GRID,4,,0.,10.,0.
CQUAD4,11,5,1,2,3,4
PSHELL,5,7,2.,7,,7
MAT1,7,70000.,,.3,2.7-9
";
    let models: Vec<Model> = [small, large, free].iter().map(|t| read(t).model).collect();
    assert_eq!(models[0].nodes().len(), 4);
    assert_eq!(models[0].node(3).unwrap().xyz, [0.01, 0.01, 0.0]);
    let section = models[0].sections().values().next().unwrap().clone();
    assert!(
        matches!(section.kind, SectionKind::Shell { thickness, offset, .. } if (thickness - 0.002).abs() < 1e-15 && offset == 0.0),
        "{section:?}"
    );
    let material = models[0].materials().values().next().unwrap().clone();
    assert_eq!(material.elastic, Some(Elastic::Isotropic { young: 70e9, poisson: 0.3 }));
    assert!((material.density.unwrap() - 2700.0).abs() < 1e-9);
    assert_eq!(models[0], models[1], "large fields");
    assert_eq!(models[0], models[2], "free fields");
}

/// A small laminated door on a beam, tied by a rigid element and an equation, in two subcases.
const RUN: &str = r#"$ handwritten test run
SOL 101
CEND
TITLE = test run
ECHO = NONE
DISPLACEMENT = ALL
$HMSET        9        1 "Corners" 18
SET 9 = 1, 2,
    3, 4
SUBCASE 1
  LABEL = FWD
  SPC = 1
  MPC = 4
  LOAD = 10
SUBCASE 7
  LABEL = UP 3.7g
  SPC = 1
  MPC = 4
  LOAD = 20
BEGIN BULK
PARAM,POST,-1
PARAM,WTMASS,2.
GRID,1,,0.,0.,0.
GRID,2,,100.,0.,0.
GRID,3,,100.,100.,0.
GRID,4,,0.,100.,0.
GRID,5,,0.,200.,0.
GRID,6,,200.,0.,0.
GRID,7,,0.,0.,-50.
$ the door: a sandwich of two skins on a core, symmetric
$HMNAME COMP                   7"DOOR_PANEL"
$HMCOMP ID                     7       5       4
CQUAD4,1,5,1,2,3,4,0.
CTRIA3,2,5,2,6,3,30.
$HMNAME PROP                   5"Laminate_5" 4
PCOMP*                 5           -5.25
*
*                      8              .5              0.             YES
*                      9             10.              0.             YES
PCOMP,15,,,,,,,SYM
,8,.5,45.,,9,5.
$HMNAME MAT                    8"Skin" "MAT8"
MAT8*                  8          18000.          18000.            .088
*                  3380.           1650.           1650.           3.2-9
MAT8,9,.2,.2,.5,.1,30.,20.,5.-11
$ two beams: a bar and a general section
$HMNAME COMP                   8"LINKS"
CBEAM,101,201,4,5,1.,0.,0.
CBEAM,102,202,1,7,0.,1.,0.
PBEAML,201,7,,BAR,,,,,
,10.,5.,0.
PBEAM,202,7,13.6,14.8,14.8,0.,29.6001,0.
MAT1,7,200000.,,.3,7.85-9
$HMNAME COMP                   9"HINGE_RIGID"
RBE2,301,7,123456,1,2
MPC*                   2               4               3              1.
*                      5               3             -1.
*                                      5               4           -2.75
MPCADD,4,2
SPC1,1,123,6,THRU,7
SPC,1,6,456,0.
$HMNAME LOADCOL              30"GRAV_X"
GRAV,30,,9800.,0.,0.,-1.
$HMNAME LOADCOL              31"LC1_FWD_9g_FRONT"
PLOAD4,31,1,.01,,,,THRU,2
LOAD,10,1.,1.,30,2.,31
LOAD,20,1.,3.,30
FORCE,40,3,,1.,0.,0.,5.
CONM2,500,3,,1.
ENDDATA
"#;

#[test]
fn a_run_reads_with_its_subcases() {
    let r = read(RUN);
    let m = &r.model;
    assert_eq!(m.nodes().len(), 7);
    assert_eq!(m.elements().len(), 4);
    // every entry read
    assert_eq!(r.unknown_count, 0, "{:?}", r.unknown_all);
    // the CONM2: 1 t at grid 3, doubled by WTMASS as densities are
    assert_eq!(m.masses().len(), 1);
    let (_, mass) = m.masses().iter().next().unwrap();
    assert_eq!(mass.mass, Some(fieldcraft_model::Mass::Isotropic(2000.0)), "{mass:?}");
    assert_eq!(mass.inertia, None);

    // The laminate: Z0 = -T/2, so on the mid-surface; plies bottom to top; the triangle's own angle.
    let pcomp = &m.sections()["Laminate_5"];
    let SectionKind::Composite { plies, offset, orientation } = &pcomp.kind else { panic!("{pcomp:?}") };
    assert_eq!(plies.len(), 2);
    assert!((plies[1].thickness - 0.010).abs() < 1e-15 && plies[1].material == "MAT8_9");
    assert!(offset.abs() < 1e-12, "{offset}");
    assert_eq!(orientation.rule, OrientationRule::FirstEdge);
    assert_eq!(orientation.rotation, 0.0);
    let turned = orientation.elements[&2];
    // element 2's first edge is +X; turned 30° about +Z
    assert!((turned[0] - 30f64.to_radians().cos()).abs() < 1e-12 && (turned[1] - 30f64.to_radians().sin()).abs() < 1e-12, "{turned:?}");
    // the section keeps the property's name and shares the component of the same elements
    assert_eq!(m.sections()["Laminate_5"].set, "DOOR_PANEL");
    // HyperMesh's names: components, the property's and material's, the case control's set of grids
    assert!(m.sets()["DOOR_PANEL"].component && m.sets()["DOOR_PANEL"].elements == vec![1, 2]);
    assert!(m.sets()["LINKS"].component && m.sets()["LINKS"].elements == vec![101, 102]);
    assert_eq!(m.sets()["Corners"].nodes, vec![1, 2, 3, 4]);
    let lamina = &m.materials()["Skin"];
    assert_eq!(
        lamina.elastic,
        Some(Elastic::EngineeringConstants { young: [18e9, 18e9, 18e9], poisson: [0.088, 0.0, 0.0], shear: [3.38e9, 1.65e9, 1.65e9] })
    );
    // WTMASS 2 doubles the density: 3.2e-9 t/mm³ = 3200 kg/m³
    assert!((lamina.density.unwrap() - 6400.0).abs() < 1e-6);

    // The bar's local 1 direction is the element z axis (beam along +Y, v = +X: z = Y × X = -Z).
    let bar = &m.sections()["PBEAM_201"];
    assert!(
        matches!(&bar.kind, SectionKind::Beam { profile: BeamProfile::Rectangle { width, height }, orientation }
        if (width - 0.010).abs() < 1e-15 && (height - 0.005).abs() < 1e-15 && *orientation == [0.0, 0.0, -1.0]),
        "{bar:?}"
    );
    let general = &m.sections()["PBEAM_202"];
    let SectionKind::Beam { profile: BeamProfile::General { area, iy, iz, torsion, shear_y, shear_z }, orientation } = general.kind else { panic!() };
    assert!((area - 13.6e-6).abs() < 1e-18 && (iy - 14.8e-12).abs() < 1e-24 && (iz - 14.8e-12).abs() < 1e-24 && torsion == iy + iz, "{torsion}");
    assert!(r.warnings.iter().any(|w| w.contains("PBEAM 202") && w.contains("rounding")), "{:?}", r.warnings);
    assert_eq!((shear_y, shear_z), (area, area));
    // beam along -Z, v = +Y: z = -Z × Y = +X
    assert_eq!(orientation, [1.0, 0.0, 0.0]);

    // The rigid element and the equation (a rotation's coefficient is a length: mm to m).
    let rbe2 = &m.couplings()["RBE2_301"];
    assert_eq!(rbe2.component.as_deref(), Some("HINGE_RIGID"));
    assert_eq!((rbe2.reference_node, rbe2.kind, &m.sets()[&rbe2.set].nodes), (Some(7), CouplingKind::Kinematic, &vec![1, 2]));
    let eq = m.equations().values().next().unwrap();
    assert_eq!(eq.terms.iter().map(|t| (t.node.unwrap(), t.dof)).collect::<Vec<_>>(), vec![(4, 3), (5, 3), (5, 4)]);
    assert!((eq.terms[2].coefficient + 2.75e-3).abs() < 1e-15);

    // Two steps, each with the SPC set's two conditions and its own loads.
    let steps = m.steps();
    assert_eq!(steps.iter().map(|s| s.name.as_str()).collect::<Vec<_>>(), vec!["FWD", "UP_3_7g"]);
    assert_eq!((steps[0].label.as_deref(), steps[1].label.as_deref()), (None, Some("UP 3.7g")));
    assert_eq!(steps[0].boundary_conditions, steps[1].boundary_conditions);
    assert_eq!(m.sets()["SPC_1_123"].nodes, vec![6, 7]);
    assert!(matches!(
        m.boundary_conditions()["SPC_1_grid_6_456"],
        BoundaryCondition::Displacement { values: [None, None, None, Some(_), Some(_), Some(_)], .. }
    ));
    assert_eq!(steps[0].loads.iter().cloned().collect::<Vec<_>>(), vec!["GRAV_X".to_string(), "LC1_FWD_9g_FRONT".to_string()]);
    assert_eq!(steps[1].loads.iter().cloned().collect::<Vec<_>>(), vec!["GRAV_X_2".to_string()]);
    let Load::Gravity { acceleration, set: None } = m.loads()["GRAV_X_2"] else { panic!() };
    assert!((acceleration[2] + 3.0 * 9.8).abs() < 1e-12, "{acceleration:?}");
    let Load::PressureField { faces } = &m.loads()["LC1_FWD_9g_FRONT"] else { panic!() };
    // both shells (THRU), on the negative side pushing in: along the normal, 0.02 MPa
    assert_eq!(faces.iter().map(|f| (f.face.element, f.face.face)).collect::<Vec<_>>(), vec![(1, 2), (2, 2)]);
    assert!(faces.iter().all(|f| (f.magnitude - 2e4).abs() < 1e-9));
    // FORCE 40 is selected by no subcase: not in the model
    assert!(!m.loads().contains_key("FORCE_40"));
}

#[test]
fn bulk_data_alone_has_no_steps() {
    let bulk = RUN.split("BEGIN BULK\n").nth(1).unwrap();
    let r = read(bulk);
    assert!(r.model.steps().is_empty());
    assert!(r.model.equations().is_empty() && r.model.loads().is_empty());
    assert_eq!(r.model.elements().len(), 4);
}

#[test]
fn what_would_change_the_answer_is_refused_with_its_line() {
    let grid = "GRID,1,,0.,0.,0.\nGRID,2,3,1.,0.,0.\n";
    assert!(fails(grid).contains("line 2") && fails(grid).contains("coordinate system CP 3"), "{}", fails(grid));
    let tapered = "PBEAM,1,7,1.,1.,1.,0.,1.\n,,,,,,,,\n,YESA,1.,2.,1.,1.,0.,1.\n";
    assert!(fails(tapered).contains("tapered"), "{}", fails(tapered));
    let modes = RUN.replace("SOL 101", "SOL 103");
    assert!(fails(&modes).contains("SOL 103"), "{}", fails(&modes));
    let include = "INCLUDE 'mesh.bdf'\n";
    assert!(fails(include).contains("INCLUDE"), "{}", fails(include));
    let corners = "PLOAD4,1,1,.1,.2\n";
    assert!(fails(corners).contains("corner pressures differ"), "{}", fails(corners));
    let no_shear = "MAT8,9,.2,.2,.5,.1\n";
    assert!(fails(no_shear).contains("G1Z and G2Z"), "{}", fails(no_shear));
}

/// Subcases selecting different MPC sets: each set read once, a step holding the equations of
/// the set its subcase selects (through MPCADD) and no others, and written and read back alike.
#[test]
fn subcases_select_their_own_equations() {
    let run = RUN.replace("MPCADD,4,2\n", "MPCADD,4,2,3\nMPC,3,3,3,1.,5,3,-1.\n").replacen("  MPC = 4\n  LOAD = 20", "  MPC = 2\n  LOAD = 20", 1);
    let off = |m: &Model| m.steps().iter().map(|s| s.equations_off.iter().cloned().collect::<Vec<_>>()).collect::<Vec<_>>();
    let first = read(&run).model;
    assert_eq!(first.equations().len(), 2);
    let set3: Vec<String> = first.equations().iter().filter(|(_, e)| e.terms[0].node == Some(3)).map(|(n, _)| n.clone()).collect();
    assert_eq!(off(&first), vec![vec![], set3.clone()]);
    let deck = crate::nastran::write(&first, Preset::MmTonneS).unwrap();
    assert!(deck.contains("not in force in"), "{deck}");
    let second = read(&deck).model;
    let names = |m: &Model, i: usize| m.steps()[i].equations_off.iter().map(|n| m.equations()[n].terms[0].node).collect::<Vec<_>>();
    assert_eq!((names(&first, 0), names(&first, 1)), (names(&second, 0), names(&second, 1)));
    // a run of the second case alone: only the equations in force in it
    let alone = crate::nastran::write(&crate::with_steps(&first, &[first.steps()[1].name.clone()]).unwrap(), Preset::MmTonneS).unwrap();
    let alone_model = read(&alone).model;
    assert_eq!(alone_model.equations().len(), 1);
    assert!(alone_model.equations().values().all(|e| e.terms[0].node != Some(3)) && !alone.contains("not in force"), "{alone}");
    // a subcase selecting no MPC set holds none
    let none = run.replacen("  MPC = 2\n  LOAD = 20", "  LOAD = 20", 1);
    let m = read(&none).model;
    assert_eq!(m.steps()[1].equations_off.len(), 2);
}

/// What the reader takes, the writer writes and the reader takes again: the same shells, plies,
/// material directions, equations, pressures, gravity and steps.
#[test]
fn written_and_read_back_alike() {
    let first = read(RUN).model;
    let deck = crate::nastran::write(&first, Preset::MmTonneS).unwrap();
    assert!(deck.starts_with("$ Nastran bulk data\n") && !deck.contains("FieldCraft"), "{}", &deck[..200]);
    assert!(deck.contains("PCOMP") && deck.contains("MAT8") && deck.contains("MPC") && deck.contains("PLOAD4"), "{deck}");
    // HyperMesh's own form: a component with its property's id, name and type, the type (4 a
    // shell's, 3 a beam's) also closing its $HMCOMP ID (another number there and HyperMesh 2026
    // does not finish reading)
    for l in deck.lines().filter(|l| l.starts_with("$HMCOMP ID")) {
        let f: Vec<&str> = l.split_whitespace().collect();
        assert!(f.len() == 3 || (f.len() == 5 && matches!(f[4], "3" | "4")), "{l}");
    }
    assert!(deck.lines().any(|l| l.starts_with("$HMNAME COMP") && l.ends_with("\"Laminate_5\" 4")), "{deck}");
    assert!(deck.lines().any(|l| l.starts_with("$HMNAME PROP") && l.ends_with("\"Laminate_5\" 4")), "{deck}");
    // a PARAM is one line: HyperMesh 2026 hangs on a PARAM* followed by a lone *
    let lines: Vec<&str> = deck.lines().collect();
    for (i, l) in lines.iter().enumerate().filter(|(_, l)| l.starts_with("PARAM")) {
        assert!(!lines.get(i + 1).is_some_and(|n| n.starts_with('*')), "{l}");
    }
    let again = read(&deck);
    let second = &again.model;
    assert_eq!(again.unknown_count, 0, "{:?}", again.unknown_all);
    assert_eq!(first.nodes(), second.nodes());
    assert_eq!(first.elements(), second.elements());

    // the laminate: plies, offset and each element's material 1 direction
    let layered = |m: &Model| {
        m.sections().values().find_map(|s| match &s.kind {
            SectionKind::Composite { plies, offset, orientation } => {
                Some((plies.iter().map(|p| (p.thickness, p.angle)).collect::<Vec<_>>(), *offset, orientation.clone()))
            }
            _ => None,
        })
    };
    let ((plies_a, offset_a, axis_a), (plies_b, offset_b, axis_b)) = (layered(&first).unwrap(), layered(second).unwrap());
    assert_eq!(plies_a, plies_b);
    assert!((offset_a - offset_b).abs() < 1e-12);
    for label in [1, 2] {
        let el = first.element(label).unwrap();
        let (p, q) = (first.node(el.nodes[0]).unwrap().xyz, first.node(el.nodes[1]).unwrap().xyz);
        let turn = |a: &MaterialAxis| {
            let d = a.direction(label, p, q);
            let (s, c) = a.rotation.to_radians().sin_cos();
            let n = [0.0, 0.0, 1.0];
            let nd = cross(n, d);
            unit([d[0] * c + nd[0] * s, d[1] * c + nd[1] * s, d[2] * c + nd[2] * s]).unwrap()
        };
        let (da, db) = (turn(&axis_a), turn(&axis_b));
        assert!(da.iter().zip(db).all(|(x, y)| (x - y).abs() < 1e-9), "element {label}: {da:?} {db:?}");
    }

    // equations, pressures, gravity per step
    let terms = |m: &Model| m.equations().values().flat_map(|e| e.terms.iter().map(|t| (t.node, t.dof, t.coefficient))).collect::<Vec<_>>();
    assert_eq!(terms(&first), terms(second));
    let step_loads = |m: &Model, step: &str| {
        let s = m.steps().iter().find(|s| s.name == step).unwrap();
        let mut g = [0.0; 3];
        let mut p = BTreeMap::new();
        for name in &s.loads {
            match &m.loads()[name] {
                Load::Gravity { acceleration, .. } => (0..3).for_each(|i| g[i] += acceleration[i]),
                Load::PressureField { faces } => faces.iter().for_each(|f| *p.entry((f.face.element, f.face.face)).or_insert(0.0) += f.magnitude),
                other => panic!("{other:?}"),
            }
        }
        (g, p)
    };
    for step in ["FWD", "UP_3_7g"] {
        let ((ga, pa), (gb, pb)) = (step_loads(&first, step), step_loads(second, step));
        assert!(ga.iter().zip(gb).all(|(x, y)| (x - y).abs() < 1e-9), "{step}: {ga:?} {gb:?}");
        assert_eq!(pa.keys().collect::<Vec<_>>(), pb.keys().collect::<Vec<_>>());
        assert!(pa.values().zip(pb.values()).all(|(x, y)| (x - y).abs() < 1e-6), "{step}");
    }
    assert_eq!(second.couplings().len(), 1);
    // the subcase's own title, written as its LABEL and HyperMesh load step, comes back
    assert!(
        deck.contains("$HMNAME LOADSTEP               7\"UP 3.7g\"") && deck.contains("SUBCASE 7\n") && deck.contains("  LABEL = UP 3.7g"),
        "{deck}"
    );
    // load collectors and the boundary-condition collector keep their HyperMesh names
    for name in ["GRAV_X", "LC1_FWD_9g_FRONT"] {
        assert!(deck.lines().any(|l| l.starts_with("$HMNAME LOADCOL") && l.contains(&format!("\"{name}\""))), "{name}: {deck}");
    }
    assert!(deck.lines().any(|l| l.starts_with("$HMNAME SPC") && l.contains("\"SPC_ALL\"")), "{deck}");
    // the subcases keep their numbers
    assert_eq!(second.steps().iter().map(|s| s.number).collect::<Vec<_>>(), vec![Some(1), Some(7)]);
    assert_eq!(second.steps()[1].label.as_deref(), Some("UP 3.7g"));
    assert_eq!(second.couplings().values().next().unwrap().component.as_deref(), Some("HINGE_RIGID"));
    // the names HyperMesh shows come back
    for name in ["DOOR_PANEL", "LINKS"] {
        assert_eq!(first.sets()[name], second.sets()[name], "{name}");
    }
    assert_eq!(second.sets()["Corners"].nodes, vec![1, 2, 3, 4]);
    assert!(
        second.sections().contains_key("Laminate_5") && second.materials().contains_key("Skin"),
        "{:?}",
        second.sections().keys().collect::<Vec<_>>()
    );
}


/// CBAR with PBAR (no shear factors: no transverse shear flexibility), RBE3 as a distributing
/// coupling, an RBE3 sharing an RBE2's id, and a subcase whose LOAD combines a set no card defines.
#[test]
fn bars_rbe3_and_an_undefined_load_set_read() {
    let input = "\
SOL 101
CEND
SUBCASE 1
  LABEL = fwd_9g
  SPC = 1
  LOAD = 35
BEGIN BULK
GRID,1,,0.,0.,0.
GRID,2,,10.,0.,0.
GRID,3,,10.,10.,0.
GRID,4,,0.,10.,0.
GRID,5,,5.,5.,20.
GRID,6,,5.,5.,30.
GRID,7,,20.,20.,0.
CQUAD4,1,1,1,2,3,4
PSHELL,1,1,2.,1,,1
CBAR,7,2,5,6,1.,0.,0.,BGG
PBAR,2,1,18.29214,26.62681,26.62681,53.25362,0.
MAT1,1,210000.,,.3,7.85-9
RBE3,8,,5,123456,1.0,123,1,2
,3,4
RBE2,8,6,123456,7
CONM2,9,5,0,.0005,0.,0.,0.
SPC1,1,123456,1,2
FORCE,5,3,,1.,0.,0.,1.
LOAD,35,1.,-9.,2,9.,5
ENDDATA
";
    let r = read(input);
    let m = &r.model;
    assert_eq!(r.unknown_count, 0, "{:?}", r.unknown_all);
    // the bar: an Euler-Bernoulli general section, its section named after the PBAR
    let bar = m.sections().iter().find(|(n, _)| n.starts_with("PBAR")).map(|(_, s)| s).expect("a PBAR section");
    assert!(matches!(bar.kind, SectionKind::Beam { profile: BeamProfile::General { .. }, .. }), "{bar:?}");
    assert_eq!(bar.formulation.beam_theory, fieldcraft_model::BeamTheory::EulerBernoulli);
    // A²/2π a fraction of a ppm over I1 + I2: read, said
    assert!(r.warnings.iter().any(|w| w.contains("PBAR 2") && w.contains("ppm below")), "{:?}", r.warnings);
    // the RBE3: distributing, from grid 5, all six of its components, over the four corners
    let rbe3 = m.couplings().iter().find(|(n, _)| n.starts_with("RBE3")).map(|(_, c)| c).expect("an RBE3 coupling");
    assert_eq!(rbe3.kind, CouplingKind::Distributing);
    assert_eq!(rbe3.reference_node, Some(5));
    assert_eq!(m.sets()[&rbe3.set].nodes, vec![1, 2, 3, 4]);
    // the RBE2 of the same id is read too, and said
    assert!(m.couplings().values().any(|c| c.kind == CouplingKind::Kinematic && c.reference_node == Some(6)));
    assert!(r.warnings.iter().any(|w| w.contains("RBE3 8") && w.contains("RBE2 8")), "{:?}", r.warnings);
    // the CONM2
    assert_eq!(m.masses().len(), 1);
    // LOAD 35 combines set 2, which nothing defines: the step is read with set 5 only, and said
    assert!(r.warnings.iter().any(|w| w.contains("load set 2") && w.contains("incomplete")), "{:?}", r.warnings);
    let step = m.steps().iter().next().unwrap();
    assert_eq!(step.loads.len(), 1, "{:?}", step.loads);
}

/// RBE3 forms FieldZ's distributing coupling cannot carry are refused by line.
#[test]
fn rbe3_with_unequal_weights_or_um_is_refused() {
    let base = "GRID,1,,0.,0.,0.\nGRID,2,,10.,0.,0.\nGRID,3,,10.,10.,0.\nGRID,5,,5.,5.,20.\n";
    assert!(fails(&format!("{base}RBE3,8,,5,123456,1.0,123,1,2\n,2.0,123,3\nENDDATA\n")).contains("unequal weights"));
    assert!(fails(&format!("{base}RBE3,8,,5,123456,1.0,123456,1,2,3\nENDDATA\n")).contains("components other than 123"));
    assert!(fails(&format!("{base}RBE3,8,,5,123456,1.0,123,1,2\n,3,UM,1,123\nENDDATA\n")).contains("UM"));
}


/// CONM1 as the writer writes a point mass (masses per direction, the inertia tensor on the
/// rotations): read back the same; coupled terms are refused by line.
#[test]
fn conm1_reads_back_as_written() {
    let base = "GRID,1,,0.,0.,0.\n";
    let r = read(&format!("{base}CONM1,5,1,,2.,0.,2.,0.,0.\n,3.,0.,0.,0.,4.,0.,0.,0.\n,-.5,6.,0.,0.,0.,.1,.2,7.\nENDDATA\n"));
    let (_, pm) = r.model.masses().iter().next().unwrap();
    // 2, 2, 3 t; the inertia tensor in t·mm²: [I11, I22, I33, I12, I13, I23] = [4, 6, 7, −0.5, 0.1, 0.2]
    assert_eq!(pm.mass, Some(fieldcraft_model::Mass::Directional([2000.0, 2000.0, 3000.0])), "{pm:?}");
    let i = pm.inertia.unwrap();
    let want = [4.0, 6.0, 7.0, -0.5, 0.1, 0.2].map(|v| v * 1e-3);
    assert!(i.iter().zip(want).all(|(a, b)| (a - b).abs() < 1e-12), "{i:?}");
    assert!(fails(&format!("{base}CONM1,5,1,,2.,0.,2.,0.,0.\n,2.,1.,0.,0.\nENDDATA\n")).contains("translations coupled to rotations"));
}


/// A MAT1 whose G is not E/2(1+ν), as Nastran uses it: shells isotropic in their plane with G in
/// transverse shear (a one-ply lamina), beams with E in bending and G in torsion.
#[test]
fn mat1_with_its_own_g_is_read_as_nastran_uses_it() {
    let input = "GRID,1,,0.,0.,0.\nGRID,2,,10.,0.,0.\nGRID,3,,10.,10.,0.\nGRID,4,,0.,10.,0.\nGRID,5,,0.,0.,10.\n\
CQUAD4,1,1,1,2,3,4\nPSHELL,1,5,2.,5,,5\nCBAR,2,2,1,5,1.,0.,0.\nPBAR,2,5,10.,8.,8.,16.\nMAT1,5,71000.,27579.,.33\nENDDATA\n";
    let r = read(input);
    let m = &r.model;
    assert!(r.warnings.iter().any(|w| w.contains("MAT1 5") && w.contains("Nastran uses the three")), "{:?}", r.warnings);
    // the shell: a one-ply lamina, G12 = E/2(1+ν), G13 = G23 = the card's G
    let shell = m.sections().values().find(|s| matches!(s.kind, SectionKind::Composite { .. })).expect("the shell as a lamina");
    let SectionKind::Composite { plies, .. } = &shell.kind else { unreachable!() };
    let Some(Elastic::EngineeringConstants { young, poisson, shear }) = &m.materials()[&plies[0].material].elastic else { panic!() };
    assert_eq!(*young, [71e9; 3]);
    assert_eq!(*poisson, [0.33; 3]);
    assert!((shear[0] - 71e9 / 2.66).abs() < 1.0 && (shear[1] - 27.579e9).abs() < 1.0 && shear[1] == shear[2], "{shear:?}");
    // the bar: E, and the ν that gives the card's G
    let bar = m.sections().values().find(|s| matches!(s.kind, SectionKind::Beam { .. })).unwrap();
    let Some(Elastic::Isotropic { young, poisson }) = m.materials()[&bar.material].elastic else { panic!() };
    assert_eq!(young, 71e9);
    assert!((young / (2.0 * (1.0 + poisson)) - 27.579e9).abs() < 1.0, "{poisson}");
}


/// Regression of 12-07: a MAT1 whose E and G give no beam Poisson's ratio (G 25 % low) reads when
/// only shells use it, and is refused by its property's line when a beam does.
#[test]
fn a_mat1_g_no_beam_can_carry_reads_for_shells_and_refuses_the_beam() {
    let shells = "GRID,1,,0.,0.,0.\nGRID,2,,10.,0.,0.\nGRID,3,,10.,10.,0.\nGRID,4,,0.,10.,0.\nCQUAD4,1,1,1,2,3,4\nPSHELL,1,5,2.,5,,5\nMAT1,5,71000.,20000.,.33\n";
    let r = read(&format!("{shells}ENDDATA\n"));
    assert!(r.model.sections().values().any(|s| matches!(s.kind, SectionKind::Composite { .. })));
    let err = fails(&format!("{shells}GRID,5,,0.,0.,10.\nCBAR,2,2,1,5,1.,0.,0.\nPBAR,2,5,10.,8.,8.,16.\nENDDATA\n"));
    assert!(err.contains("property 2") && err.contains("beam Poisson"), "{err}");
}
