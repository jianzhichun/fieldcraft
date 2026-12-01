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
const RUN: &str = "\
$ handwritten test run
SOL 101
CEND
TITLE = test run
ECHO = NONE
DISPLACEMENT = ALL
SET 9 = 1, 2,
    3, 4
SUBCASE 1
  LABEL = FWD
  SPC = 1
  MPC = 4
  LOAD = 10
SUBCASE 2
  LABEL = UP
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
CQUAD4,1,5,1,2,3,4,0.
CTRIA3,2,5,2,6,3,30.
PCOMP*                 5           -5.25
*
*                      8              .5              0.             YES
*                      9             10.              0.             YES
PCOMP,15,,,,,,,SYM
,8,.5,45.,,9,5.
MAT8*                  8          18000.          18000.            .088
*                  3380.           1650.           1650.           3.2-9
MAT8,9,.2,.2,.5,.1,30.,20.,5.-11
$ two beams: a bar and a general section
CBEAM,101,201,4,5,1.,0.,0.
CBEAM,102,202,1,7,0.,1.,0.
PBEAML,201,7,,BAR,,,,,
,10.,5.,0.
PBEAM,202,7,13.6,14.8,14.8,0.,29.6001,0.
MAT1,7,200000.,,.3,7.85-9
RBE2,301,7,123456,1,2
MPC*                   2               4               3              1.
*                      5               3             -1.
*                                      5               4           -2.75
MPCADD,4,2
SPC1,1,123,6,THRU,7
SPC,1,1,456,0.
GRAV,30,,9800.,0.,0.,-1.
PLOAD4,31,1,.01,,,,THRU,2
LOAD,10,1.,1.,30,2.,31
LOAD,20,1.,3.,30
FORCE,40,3,,1.,0.,0.,5.
CONM2,500,3,,1.
ENDDATA
";

#[test]
fn a_run_reads_with_its_subcases() {
    let r = read(RUN);
    let m = &r.model;
    assert_eq!(m.nodes().len(), 7);
    assert_eq!(m.elements().len(), 4);
    // the unread entry and nothing else
    assert_eq!(r.unknown_count, 1, "{:?}", r.unknown_all);
    assert_eq!(r.unknown[0].keyword, "CONM2");

    // The laminate: Z0 = -T/2, so on the mid-surface; plies bottom to top; the triangle's own angle.
    let pcomp = &m.sections()["PCOMP_5"];
    let SectionKind::Composite { plies, offset, orientation } = &pcomp.kind else { panic!("{pcomp:?}") };
    assert_eq!(plies.len(), 2);
    assert!((plies[1].thickness - 0.010).abs() < 1e-15 && plies[1].material == "MAT8_9");
    assert!(offset.abs() < 1e-12, "{offset}");
    assert_eq!(orientation.rule, OrientationRule::FirstEdge);
    assert_eq!(orientation.rotation, 0.0);
    let turned = orientation.elements[&2];
    // element 2's first edge is +X; turned 30° about +Z
    assert!((turned[0] - 30f64.to_radians().cos()).abs() < 1e-12 && (turned[1] - 30f64.to_radians().sin()).abs() < 1e-12, "{turned:?}");
    assert_eq!(m.sets()["PCOMP_5"].elements, vec![1, 2]);
    let lamina = &m.materials()["MAT8_8"];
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
    assert_eq!((rbe2.reference_node, rbe2.kind, &m.sets()[&rbe2.set].nodes), (Some(7), CouplingKind::Kinematic, &vec![1, 2]));
    let eq = m.equations().values().next().unwrap();
    assert_eq!(eq.terms.iter().map(|t| (t.node.unwrap(), t.dof)).collect::<Vec<_>>(), vec![(4, 3), (5, 3), (5, 4)]);
    assert!((eq.terms[2].coefficient + 2.75e-3).abs() < 1e-15);

    // Two steps, each with the SPC set's two conditions and its own loads.
    let steps = m.steps();
    assert_eq!(steps.iter().map(|s| s.name.as_str()).collect::<Vec<_>>(), vec!["FWD", "UP"]);
    assert_eq!(steps[0].boundary_conditions, steps[1].boundary_conditions);
    assert_eq!(m.sets()["SPC_1_123"].nodes, vec![6, 7]);
    assert!(matches!(
        m.boundary_conditions()["SPC_1_grid_1_456"],
        BoundaryCondition::Displacement { values: [None, None, None, Some(_), Some(_), Some(_)], .. }
    ));
    assert_eq!(steps[0].loads.iter().cloned().collect::<Vec<_>>(), vec!["GRAV_30".to_string(), "PLOAD4_31_x2".to_string()]);
    assert_eq!(steps[1].loads.iter().cloned().collect::<Vec<_>>(), vec!["GRAV_30_x3".to_string()]);
    let Load::Gravity { acceleration, set: None } = m.loads()["GRAV_30_x3"] else { panic!() };
    assert!((acceleration[2] + 3.0 * 9.8).abs() < 1e-12, "{acceleration:?}");
    let Load::PressureField { faces } = &m.loads()["PLOAD4_31_x2"] else { panic!() };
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
    let two_mpcs = RUN.replacen("MPC = 4", "MPC = 2", 1);
    assert!(fails(&two_mpcs).contains("different MPC sets"), "{}", fails(&two_mpcs));
    let include = "INCLUDE 'mesh.bdf'\n";
    assert!(fails(include).contains("INCLUDE"), "{}", fails(include));
    let corners = "PLOAD4,1,1,.1,.2\n";
    assert!(fails(corners).contains("corner pressures differ"), "{}", fails(corners));
    let no_shear = "MAT8,9,.2,.2,.5,.1\n";
    assert!(fails(no_shear).contains("G1Z and G2Z"), "{}", fails(no_shear));
}
