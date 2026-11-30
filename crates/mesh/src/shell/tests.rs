use std::collections::BTreeMap;

use fieldcraft_model::{Bias, BiasToward, ElementKind, SeedConstraint};

use super::*;
use crate::seeds::EdgeSeed;
use crate::size::UniformSize;
use crate::vec3::{add, cross, dot, norm, scale, sub};

fn outline(name: &str, loops: Vec<Vec<[f64; 3]>>) -> Outline {
    Outline { name: name.into(), loops }
}

/// An open-top box `[0, a] × [0, b] × [0, c]`: the floor and four walls, normals outwards.
fn open_box(a: f64, b: f64, c: f64) -> Vec<Outline> {
    vec![
        outline("Floor", vec![vec![[0.0, 0.0, 0.0], [0.0, b, 0.0], [a, b, 0.0], [a, 0.0, 0.0]]]),
        outline("Front", vec![vec![[0.0, 0.0, 0.0], [a, 0.0, 0.0], [a, 0.0, c], [0.0, 0.0, c]]]),
        outline("Right", vec![vec![[a, 0.0, 0.0], [a, b, 0.0], [a, b, c], [a, 0.0, c]]]),
        outline("Back", vec![vec![[a, b, 0.0], [0.0, b, 0.0], [0.0, b, c], [a, b, c]]]),
        outline("Left", vec![vec![[0.0, b, 0.0], [0.0, 0.0, 0.0], [0.0, 0.0, c], [0.0, b, c]]]),
    ]
}

fn complex(outlines: &[Outline]) -> PlateComplex {
    let (c, unjoined) = PlateComplex::from_outlines(outlines, 1e-6).unwrap();
    assert!(unjoined.is_empty(), "{unjoined:?}");
    c
}

/// How many elements use each element edge.
fn edge_uses(m: &ShellMesh) -> BTreeMap<(u32, u32), usize> {
    let mut uses = BTreeMap::new();
    for e in &m.elements {
        for k in 0..e.len() {
            let (a, b) = (e[k], e[(k + 1) % e.len()]);
            *uses.entry((a.min(b), a.max(b))).or_insert(0) += 1;
        }
    }
    uses
}

fn node(m: &ShellMesh, n: u32) -> [f64; 3] {
    m.nodes[n as usize]
}

/// Every element is valid, on its plate's plane and counterclockwise about its normal; every node
/// is used.
fn check_planes(c: &PlateComplex, m: &ShellMesh) {
    assert_eq!(m.elements.len(), m.plate_of.len());
    let mut used = vec![false; m.nodes.len()];
    for (e, &p) in m.elements.iter().zip(&m.plate_of) {
        let plate = &c.plates[p];
        let pts: Vec<[f64; 3]> = e.iter().map(|&n| node(m, n)).collect();
        for (&n, q) in e.iter().zip(&pts) {
            used[n as usize] = true;
            assert!(dot(sub(*q, plate.point), plate.normal).abs() < 1e-9, "node {n} off plate {}", plate.name);
        }
        let mut area = [0.0; 3];
        for k in 0..pts.len() {
            area = add(area, cross(pts[k], pts[(k + 1) % pts.len()]));
        }
        assert!(dot(area, plate.normal) > 0.0, "element on {} runs clockwise", plate.name);
        // Every corner turns left about the normal (convex, valid).
        for k in 0..pts.len() {
            let (a, b, d) = (pts[k], pts[(k + 1) % pts.len()], pts[(k + 2) % pts.len()]);
            assert!(dot(cross(sub(b, a), sub(d, b)), plate.normal) > 0.0, "a corner on {} folds", plate.name);
        }
    }
    assert!(used.iter().all(|u| *u), "an unused node");
}

#[test]
fn open_box_of_plates_conforms_at_its_joints() {
    let c = complex(&open_box(100.0, 60.0, 40.0));
    assert_eq!(c.plates.len(), 5);
    // 4 floor edges, 4 vertical corners, 4 rim edges.
    assert_eq!(c.curves.len(), 12);
    let m = mesh_plates(&c, &UniformSize(10.0), &ShellOptions::default()).unwrap();
    check_planes(&c, &m);
    assert!(m.elements.iter().all(|e| e.len() == 4));
    assert!(m.plates.iter().all(|p| p.scheme == "mapped"), "{:?}", m.plates);
    // 10 × 6 floor, 10 × 4 and 6 × 4 walls.
    assert_eq!(m.elements.len(), 60 + 2 * 40 + 2 * 24);
    let uses = edge_uses(&m);
    assert!(uses.values().all(|&u| u <= 2));
    // The free edges are the rim, at the top.
    let free: Vec<_> = uses.iter().filter(|(_, u)| **u == 1).map(|(k, _)| *k).collect();
    assert_eq!(free.len(), 2 * (10 + 6));
    assert!(free.iter().all(|&(a, b)| node(&m, a)[2] == 40.0 && node(&m, b)[2] == 40.0));
    // No two nodes at one position: the walls took the floor's nodes.
    let mut keys: Vec<[u64; 3]> = m.nodes.iter().map(|p| p.map(|x| (x + 0.0).to_bits())).collect();
    keys.sort_unstable();
    assert!(keys.windows(2).all(|w| w[0] != w[1]));
    // Element edges on curves are reported with their curve.
    let on_rim = m.edges.iter().filter(|(_, _, k)| c.curves[*k].plates.len() == 1).count();
    assert_eq!(on_rim, free.len());
}

#[test]
fn three_plates_share_one_curve_at_a_t_joint() {
    // A floor in two halves and a wall standing on the line between them.
    let outlines = vec![
        outline("A", vec![vec![[0.0, 0.0, 0.0], [50.0, 0.0, 0.0], [50.0, 40.0, 0.0], [0.0, 40.0, 0.0]]]),
        outline("B", vec![vec![[50.0, 0.0, 0.0], [100.0, 0.0, 0.0], [100.0, 40.0, 0.0], [50.0, 40.0, 0.0]]]),
        outline("Wall", vec![vec![[50.0, 0.0, 0.0], [50.0, 40.0, 0.0], [50.0, 40.0, 30.0], [50.0, 0.0, 30.0]]]),
    ];
    let c = complex(&outlines);
    let joint = c.curves.iter().position(|k| k.plates == vec![0, 1, 2]).expect("the joint is one curve of all three plates");
    let m = mesh_plates(&c, &UniformSize(5.0), &ShellOptions::default()).unwrap();
    check_planes(&c, &m);
    let uses = edge_uses(&m);
    let along: Vec<_> = uses
        .iter()
        .filter(|((a, b), _)| node(&m, *a)[0] == 50.0 && node(&m, *b)[0] == 50.0 && node(&m, *a)[2] == 0.0 && node(&m, *b)[2] == 0.0)
        .collect();
    assert_eq!(along.len(), m.divisions[joint]);
    assert!(along.iter().all(|(_, u)| **u == 3));
}

#[test]
fn a_wall_on_the_middle_of_a_floor_is_reported_unjoined() {
    let outlines = vec![
        outline("Floor", vec![vec![[0.0, 0.0, 0.0], [100.0, 0.0, 0.0], [100.0, 40.0, 0.0], [0.0, 40.0, 0.0]]]),
        outline("Wall", vec![vec![[50.0, 0.0, 0.0], [50.0, 40.0, 0.0], [50.0, 40.0, 30.0], [50.0, 0.0, 30.0]]]),
    ];
    let (c, unjoined) = PlateComplex::from_outlines(&outlines, 1e-6).unwrap();
    assert_eq!(unjoined.len(), 1);
    assert_eq!(unjoined[0].plate, 0);
    assert_eq!(c.curves[unjoined[0].curve].plates, vec![1]);
}

/// A plate with an off-centre round hole, in the XY plane.
fn holed_plate() -> Vec<Vec<[f64; 3]>> {
    let outer = vec![[0.0, 0.0, 0.0], [120.0, 0.0, 0.0], [120.0, 70.0, 0.0], [0.0, 70.0, 0.0]];
    let hole: Vec<[f64; 3]> = (0..48)
        .map(|k| 2.0 * std::f64::consts::PI * k as f64 / 48.0)
        .map(|t| [40.0 + 12.0 * libm::cos(t), 30.0 + 12.0 * libm::sin(t), 0.0])
        .collect();
    vec![outer, hole]
}

fn rotate(p: [f64; 3], axis: [f64; 3], angle: f64, shift: [f64; 3]) -> [f64; 3] {
    // Rodrigues' rotation formula.
    let k = scale(axis, 1.0 / norm(axis));
    let (c, s) = (libm::cos(angle), libm::sin(angle));
    let v = add(add(scale(p, c), scale(cross(k, p), s)), scale(k, dot(k, p) * (1.0 - c)));
    add(v, shift)
}

#[test]
fn a_tilted_plate_meshes_as_it_does_flat() {
    let flat = complex(&[outline("P", holed_plate())]);
    let tilted_loops: Vec<Vec<[f64; 3]>> =
        holed_plate().iter().map(|l| l.iter().map(|&p| rotate(p, [1.0, 2.0, 3.0], 0.7, [5.0, -3.0, 11.0])).collect()).collect();
    let tilted = complex(&[outline("P", tilted_loops)]);
    let a = mesh_plates(&flat, &UniformSize(6.0), &ShellOptions::default()).unwrap();
    let b = mesh_plates(&tilted, &UniformSize(6.0), &ShellOptions::default()).unwrap();
    check_planes(&flat, &a);
    check_planes(&tilted, &b);
    assert_eq!(a.divisions, b.divisions);
    assert_eq!(a.plates[0].scheme, b.plates[0].scheme);
    let (na, nb) = (a.elements.len() as f64, b.elements.len() as f64);
    assert!((na - nb).abs() <= 0.02 * na, "{na} flat, {nb} tilted");
    assert!((a.plates[0].min_scaled_jacobian - b.plates[0].min_scaled_jacobian).abs() < 0.1);
    // The hole keeps its nodes on the circle.
    let hole = flat.curves.iter().position(|k| k.closed()).unwrap();
    assert!(b.divisions[hole] >= 12);
}

#[test]
fn an_exact_seed_sets_its_edge_and_the_opposite_side() {
    let outlines = vec![outline("P", vec![vec![[0.0, 0.0, 0.0], [100.0, 0.0, 0.0], [100.0, 0.0, 50.0], [0.0, 0.0, 50.0]]])];
    let c = complex(&outlines);
    let seed = EdgeSeed {
        name: "bottom".into(),
        points: vec![[0.0, 0.0, 0.0], [100.0, 0.0, 0.0]],
        tolerance: 1e-6,
        count: 7,
        bias: Some(Bias { ratio: 3.0, toward: BiasToward::Start }),
        constraint: SeedConstraint::Exact,
    };
    let opts = ShellOptions { seeds: vec![seed], seed_tolerance: 1e-6, ..ShellOptions::default() };
    let m = mesh_plates(&c, &UniformSize(10.0), &opts).unwrap();
    check_planes(&c, &m);
    let bottom = c.curves.iter().position(|k| k.points.iter().all(|p| p[2] == 0.0)).unwrap();
    let top = c.curves.iter().position(|k| k.points.iter().all(|p| p[2] == 50.0)).unwrap();
    assert_eq!(m.divisions[bottom], 7);
    assert_eq!(m.divisions[top], 7);
    assert_eq!(m.elements.len(), 7 * 5);
    // Biased: the bottom's segments grow along it.
    let mut xs: Vec<f64> = m.nodes.iter().filter(|p| p[2] == 0.0).map(|p| p[0]).collect();
    xs.sort_by(f64::total_cmp);
    let steps: Vec<f64> = xs.windows(2).map(|w| w[1] - w[0]).collect();
    assert!((steps[0] - steps[6]).abs() > 1.0, "{steps:?}");
}

#[test]
fn a_local_size_refines_where_it_holds() {
    let c = complex(&open_box(100.0, 60.0, 40.0));
    let coarse = mesh_plates(&c, &UniformSize(10.0), &ShellOptions::default()).unwrap();
    let field = |p: [f64; 3]| if p[0] < 30.0 { 2.5 } else { 10.0 };
    let fine = mesh_plates(&c, &field, &ShellOptions::default()).unwrap();
    check_planes(&c, &fine);
    assert!(fine.elements.len() > coarse.elements.len());
    // The left wall (x = 0) is in the fine zone: 60 / 2.5 by 40 / 2.5.
    let left = c.plates.iter().position(|p| p.name == "Left").unwrap();
    assert_eq!(fine.plates[left].elements, 24 * 16);
}

#[test]
fn triangles_conform_too() {
    let c = complex(&open_box(100.0, 60.0, 40.0));
    let m = mesh_plates(&c, &UniformSize(10.0), &ShellOptions { kind: ElementKind::Tri3, ..ShellOptions::default() }).unwrap();
    check_planes(&c, &m);
    assert!(m.elements.iter().all(|e| e.len() == 3));
    assert!(edge_uses(&m).values().all(|&u| u <= 2));
    assert!(m.plates.iter().all(|p| p.scheme == "delaunay"));
}

#[test]
fn faces_of_a_closed_body_mesh_into_a_closed_shell() {
    let surface = crate::hex::tests::prism(&[[0.0, 0.0], [80.0, 0.0], [80.0, 50.0], [30.0, 50.0], [0.0, 30.0]], 0.0, 20.0);
    let names: Vec<String> = (0..7).map(|k| format!("F{k}")).collect();
    let (c, skipped) = PlateComplex::from_surface(&surface, &[], None, &names).unwrap();
    assert!(skipped.is_empty());
    assert_eq!(c.plates.len(), 7);
    let m = mesh_plates(&c, &UniformSize(6.0), &ShellOptions::default()).unwrap();
    check_planes(&c, &m);
    // Closed: every element edge is used twice.
    assert!(edge_uses(&m).values().all(|&u| u == 2));
    // Two faces only.
    let (c2, _) = PlateComplex::from_surface(&surface, &[], Some(&[0, 2]), &names).unwrap();
    assert_eq!(c2.plates.iter().map(|p| p.name.as_str()).collect::<Vec<_>>(), ["F0", "F2"]);
    assert!(PlateComplex::from_surface(&surface, &[], Some(&[9]), &names).is_err());
}

#[test]
fn hostile_outlines_are_refused() {
    let square = vec![[0.0, 0.0, 0.0], [1.0, 0.0, 0.0], [1.0, 1.0, 0.0], [0.0, 1.0, 0.0]];
    let bad = [
        vec![],
        vec![outline("Short", vec![vec![[0.0, 0.0, 0.0], [1.0, 0.0, 0.0]]])],
        vec![outline("Bent", vec![vec![[0.0, 0.0, 0.0], [1.0, 0.0, 0.0], [1.0, 1.0, 0.5], [0.0, 1.0, 0.0]]])],
        vec![outline("NaN", vec![vec![[0.0, 0.0, 0.0], [f64::NAN, 0.0, 0.0], [1.0, 1.0, 0.0]]])],
        vec![outline("Flat", vec![vec![[0.0, 0.0, 0.0], [1.0, 0.0, 0.0], [2.0, 0.0, 0.0]]])],
        vec![outline("Far", vec![vec![[0.0, 0.0, 0.0], [1e300, 0.0, 0.0], [0.0, 1.0, 0.0]]])],
        vec![outline("None", vec![])],
    ];
    for o in &bad {
        assert!(PlateComplex::from_outlines(o, 1e-6).is_err(), "{o:?}");
    }
    let ok = vec![outline("Sq", vec![square])];
    assert!(PlateComplex::from_outlines(&ok, 0.0).is_err());
    assert!(PlateComplex::from_outlines(&ok, f64::NAN).is_err());
    let c = complex(&ok);
    for kind in [ElementKind::Quad8, ElementKind::Hex8] {
        assert!(mesh_plates(&c, &UniformSize(0.1), &ShellOptions { kind, ..ShellOptions::default() }).is_err());
    }
    let capped = ShellOptions { max_elements: 10, ..ShellOptions::default() };
    assert!(mesh_plates(&c, &UniformSize(0.1), &capped).unwrap_err().is_limit());
}

#[test]
fn shell_meshes_are_deterministic() {
    let mut outlines = open_box(100.0, 60.0, 40.0);
    outlines[0].loops.push(holed_plate()[1].iter().map(|p| [p[0] + 10.0, p[1], 0.0]).collect());
    let c = complex(&outlines);
    let a = mesh_plates(&c, &UniformSize(7.0), &ShellOptions::default()).unwrap();
    let b = mesh_plates(&complex(&outlines), &UniformSize(7.0), &ShellOptions::default()).unwrap();
    assert_eq!(a, b);
    check_planes(&c, &a);
}
