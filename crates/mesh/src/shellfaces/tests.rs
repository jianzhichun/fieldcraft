use crate::shellfaces::optimize::{OptimizeOptions, ShapeGate};
use std::collections::BTreeMap;

use fieldcraft_model::{Bias, BiasToward, ElementKind, SeedConstraint};

use super::*;
use crate::seeds::EdgeSeed;
use crate::size::UniformSize;
use crate::vec3::{add, cross, dot, norm, scale, sub};

fn outline(name: &str, loops: Vec<Vec<[f64; 3]>>) -> Outline {
    Outline { name: name.into(), loops, points: Vec::new(), cylinder: None }
}

#[test]
fn a_restored_plate_prefers_free_only_on_a_strict_length_gain() {
    let data = |shape: usize, length: usize, elements: usize| super::mesher::PlateData {
        nodes: vec![],
        owner: vec![],
        fixed: 0,
        elements: vec![vec![]; elements],
        schemes: vec![],
        min_scaled_jacobian: 1.,
        curve_edges: vec![],
        divisions: vec![],
        layout: "whole",
        failing_before: shape,
        failing_after: shape,
        length_failing: length,
        triangles: 0,
        point_nodes: vec![],
    };
    // Shape ties: strictly fewer length failures wins, even with more elements.
    assert!(super::mesher::prefer_free(&data(0, 2, 108), &data(0, 1, 108)));
    assert!(super::mesher::prefer_free(&data(0, 2, 100), &data(0, 1, 160)));
    // Neither shape nor length differs: the pre-existing element-count tie-break decides.
    assert!(!super::mesher::prefer_free(&data(0, 1, 108), &data(0, 1, 108)));
    assert!(super::mesher::prefer_free(&data(0, 1, 120), &data(0, 1, 108)));
    // Lengths never spend a shape failure, and never outweigh one.
    assert!(!super::mesher::prefer_free(&data(0, 0, 100), &data(1, 0, 100)));
    assert!(!super::mesher::prefer_free(&data(0, 5, 100), &data(1, 0, 100)));
    assert!(super::mesher::prefer_free(&data(1, 5, 100), &data(0, 500, 100)));
}

#[test]
fn dimension_repair_uses_geometry_lengths_without_changing_shape_counts() {
    let c = complex(&[outline("Panel", vec![vec![[0., 0., 0.], [20., 0., 0.], [20., 20., 0.], [0., 20., 0.]]])]);
    let mut data = super::mesher::PlateData {
        nodes: vec![[0., 0.], [10., 0.], [20., 0.], [20., 10.], [20., 20.], [10., 20.], [0., 20.], [0., 10.], [7., 10.]],
        owner: vec![u32::MAX; 9],
        fixed: 8,
        elements: vec![vec![0, 1, 8, 7], vec![1, 2, 3, 8], vec![8, 3, 4, 5], vec![7, 8, 5, 6]],
        schemes: vec![],
        min_scaled_jacobian: 0.,
        curve_edges: vec![],
        divisions: vec![],
        layout: "whole",
        failing_before: 0,
        failing_after: 0,
        length_failing: 0,
        triangles: 0,
        point_nodes: vec![],
    };
    let old = data.nodes.clone();
    let profile = crate::quality::QualityProfile::hm_4_9();
    let gate = super::mesher::PlateGate::Hm(profile);
    let opts = ShellOptions { improve: Some(Improvement { criteria: Criteria::Hm49, options: OptimizeOptions::default() }), ..Default::default() };
    super::mesher::improve(&mut data, &c.plates[0], &gate, &opts).unwrap();
    assert_eq!((data.failing_before, data.failing_after), (0, 0));
    assert_eq!(data.nodes[..8], old[..8]);
    assert_ne!(data.nodes[8], old[8]);
    for e in &data.elements {
        let q = std::array::from_fn(|i| c.plates[0].point_at(data.nodes[e[i] as usize]));
        let m = crate::quality::hm_quad(&q);
        assert!(m.edge_min >= 7.5 && m.edge_max <= 20., "{m:?}");
    }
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

/// The total area of the mesh's elements.
fn area(m: &ShellMesh) -> f64 {
    m.elements
        .iter()
        .map(|e| {
            let p: Vec<[f64; 3]> = e.iter().map(|&n| node(m, n)).collect();
            let mut a = [0.0; 3];
            for k in 0..p.len() {
                a = add(a, cross(p[k], p[(k + 1) % p.len()]));
            }
            0.5 * norm(a)
        })
        .sum()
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
            assert!(plate.off_surface(*q) < 1e-9, "node {n} off plate {}", plate.name);
        }
        let mut area = [0.0; 3];
        for k in 0..pts.len() {
            area = add(area, cross(pts[k], pts[(k + 1) % pts.len()]));
        }
        let centre = pts.iter().fold([0.0; 3], |s, &x| add(s, x));
        let normal = plate.normal_at(plate.coords(centre));
        assert!(dot(area, normal) > 0.0, "element on {} runs clockwise", plate.name);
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
    assert!(m.plates.iter().all(|p| p.schemes == ["mapped"]), "{:?}", m.plates);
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
fn a_floor_is_split_under_a_wall_standing_on_it() {
    // A wall on the middle of a floor, its foot shorter than the floor is deep.
    let outlines = vec![
        outline("Floor", vec![vec![[0.0, 0.0, 0.0], [100.0, 0.0, 0.0], [100.0, 40.0, 0.0], [0.0, 40.0, 0.0]]]),
        outline("Wall", vec![vec![[50.0, 10.0, 0.0], [50.0, 30.0, 0.0], [50.0, 30.0, 30.0], [50.0, 10.0, 30.0]]]),
    ];
    let c = complex(&outlines);
    let names: Vec<&str> = c.plates.iter().map(|p| p.name.as_str()).collect();
    assert_eq!(names, ["Floor#0", "Floor#1", "Wall"]);
    let foot = c.curves.iter().find(|k| k.plates.len() == 3).expect("the foot is shared by the wall and both halves");
    assert!(foot.points.iter().all(|p| p[0] == 50.0 && p[2] == 0.0 && (10.0..=30.0).contains(&p[1])));
    let m = mesh_plates(&c, &UniformSize(5.0), &ShellOptions::default()).unwrap();
    check_planes(&c, &m);
    assert!(edge_uses(&m).values().all(|&u| u <= 3));
    assert!((area(&m) - (100.0 * 40.0 + 20.0 * 30.0)).abs() < 1e-9);
}

#[test]
fn a_foreign_vertex_near_an_acute_tip_imprints_only_its_nearest_edge() {
    let triangle = outline("Triangle", vec![vec![[0.0, 0.0, 0.0], [100.0, 0.0, 0.0], [100.0, 10.0, 0.0]]]);
    let wall = outline("Wall", vec![vec![[0.6, 0.0, 0.0], [100.0, 0.0, 0.0], [100.0, 0.0, -20.0], [0.6, 0.0, -20.0]]]);
    // The wall's first corner is within tolerance of both triangle edges, but is on only one.
    let (c, unjoined) = PlateComplex::from_outlines(&[triangle, wall], 0.1).unwrap();
    assert_eq!(c.plates.len(), 2);
    assert!(unjoined.is_empty(), "{unjoined:?}");
    let shared: Vec<_> = c.curves.iter().filter(|curve| curve.plates.len() == 2).collect();
    assert_eq!(shared.len(), 1);
    let length: f64 = shared[0].points.windows(2).map(|p| norm(sub(p[1], p[0]))).sum();
    assert!((length - 99.4).abs() < 1e-9);
}

fn notched_floor(first_strip_width: f64) -> Outline {
    outline(
        "Floor",
        vec![vec![
            [0.0, 0.0, 0.0],
            [100.0, 0.0, 0.0],
            [100.0, 100.0, 0.0],
            [70.0, 100.0, 0.0],
            [70.0, 80.0, 0.0],
            [60.0, 80.0, 0.0],
            [60.0, 100.0, 0.0],
            [30.0, 100.0, 0.0],
            [30.0, 80.0, 0.0],
            [first_strip_width, 80.0, 0.0],
            [first_strip_width, 100.0, 0.0],
            [0.0, 100.0, 0.0],
        ]],
    )
}

#[test]
fn a_foot_joins_each_material_interval_of_a_notched_floor() {
    // The same foot crosses three material intervals, separated by two open notches.
    let floor = notched_floor(20.0);
    let wall = outline("Wall", vec![vec![[0.0, 90.0, 0.0], [100.0, 90.0, 0.0], [100.0, 90.0, 30.0], [0.0, 90.0, 30.0]]]);
    let (c, unjoined) = PlateComplex::from_outlines(&[floor, wall], 1e-6).unwrap();
    assert!(unjoined.is_empty(), "all three material intervals must share the foot: {unjoined:?}");
    assert_eq!(c.plates.len(), 5, "the floor becomes its lower region and three upper strips");
    let shared: Vec<_> = c.curves.iter().filter(|curve| curve.plates.len() == 3).collect();
    assert_eq!(shared.len(), 3);
    let length: f64 = shared.iter().flat_map(|curve| curve.points.windows(2)).map(|p| norm(sub(p[1], p[0]))).sum();
    assert!((length - 80.0).abs() < 1e-9, "no shared edge may bridge either notch");
    let m = mesh_plates(&c, &UniformSize(10.0), &ShellOptions::default()).unwrap();
    assert!((area(&m) - 12_600.0).abs() < 1e-8, "cutting must preserve the floor and wall area");
}

#[test]
fn a_short_foot_leaves_remote_notched_floor_strips_uncut() {
    let wall = outline("Wall", vec![vec![[35.0, 90.0, 0.0], [55.0, 90.0, 0.0], [55.0, 90.0, 30.0], [35.0, 90.0, 30.0]]]);
    let (c, unjoined) = PlateComplex::from_outlines(&[notched_floor(20.0), wall], 1e-6).unwrap();
    assert!(unjoined.is_empty(), "{unjoined:?}");
    assert_eq!(c.plates.len(), 3, "only the contacted middle strip is split from the floor");
    let shared: Vec<_> = c.curves.iter().filter(|curve| curve.plates.len() == 3).collect();
    assert_eq!(shared.len(), 1);
    assert!(shared[0].points.iter().all(|p| (35.0..=55.0).contains(&p[0])));
}

#[test]
fn a_narrow_foot_interval_does_not_block_other_material_intervals() {
    let wall = outline("Wall", vec![vec![[0.0, 90.0, 0.0], [100.0, 90.0, 0.0], [100.0, 90.0, 30.0], [0.0, 90.0, 30.0]]]);
    // 2A/P is 1.67 for the first strip, and 7.5 for each wider strip.
    let (c, _) = PlateComplex::from_outlines_with(&[notched_floor(2.0), wall], 1e-6, 5.0).unwrap();
    assert_eq!(c.plates.len(), 4, "the narrow first strip stays attached; the other two still join");
    assert!(!c.skipped_feet.is_empty());
    let shared: Vec<_> = c.curves.iter().filter(|curve| curve.plates.len() == 3).collect();
    assert_eq!(shared.len(), 2);
    let length: f64 = shared.iter().flat_map(|curve| curve.points.windows(2)).map(|p| norm(sub(p[1], p[0]))).sum();
    assert!((length - 60.0).abs() < 1e-9);
}

#[test]
fn a_notched_foot_keeps_holes_and_hard_points_with_their_actual_piece() {
    let mut floor = notched_floor(20.0);
    floor.loops.extend([
        vec![[8.0, 93.0, 0.0], [12.0, 93.0, 0.0], [12.0, 97.0, 0.0], [8.0, 97.0, 0.0]],
        vec![[80.0, 93.0, 0.0], [84.0, 93.0, 0.0], [84.0, 97.0, 0.0], [80.0, 97.0, 0.0]],
        vec![[42.0, 92.0, 0.0], [44.0, 92.0, 0.0], [44.0, 94.0, 0.0], [42.0, 94.0, 0.0]],
    ]);
    floor.points = vec![[5.0, 95.0, 0.0], [90.0, 95.0, 0.0], [45.0, 95.0, 0.0], [45.0, 50.0, 0.0]];
    let wall = outline("Wall", vec![vec![[35.0, 90.0, 0.0], [55.0, 90.0, 0.0], [55.0, 90.0, 30.0], [35.0, 90.0, 30.0]]]);
    let (pieces, skipped) = super::feet::split_on_feet(&[floor, wall], 1e-6, 0.0);
    assert!(skipped.is_empty());
    let floor: Vec<_> = pieces.iter().filter(|p| p.name.starts_with("Floor#")).collect();
    assert_eq!(floor.len(), 2);
    let middle = floor.iter().find(|p| p.points.contains(&[45.0, 95.0, 0.0])).unwrap();
    assert_eq!(middle.loops.len(), 2, "only the middle hole belongs in the cut strip");
    assert_eq!(middle.points, [[45.0, 95.0, 0.0]]);
    let rest = floor.iter().find(|p| p.points.contains(&[45.0, 50.0, 0.0])).unwrap();
    assert_eq!(rest.loops.len(), 3);
    assert_eq!(rest.points.len(), 3);
    let net_area = |o: &Outline| {
        o.loops
            .iter()
            .enumerate()
            .map(|(k, lp)| {
                let twice: f64 = lp.iter().zip(lp.iter().cycle().skip(1)).take(lp.len()).map(|(p, q)| p[0] * q[1] - p[1] * q[0]).sum();
                (if k == 0 { 1.0 } else { -1.0 }) * 0.5 * twice.abs()
            })
            .sum::<f64>()
    };
    assert!((net_area(middle) - 296.0).abs() < 1e-9);
    assert!((net_area(rest) - 9268.0).abs() < 1e-9);
    assert!(PlateComplex::from_outlines(&pieces, 1e-6).is_ok());
}

#[test]
fn a_foot_whose_line_would_cross_a_hole_is_reported_unjoined() {
    let outlines = vec![
        outline(
            "Floor",
            vec![
                vec![[0.0, 0.0, 0.0], [100.0, 0.0, 0.0], [100.0, 40.0, 0.0], [0.0, 40.0, 0.0]],
                vec![[45.0, 32.0, 0.0], [55.0, 32.0, 0.0], [55.0, 36.0, 0.0], [45.0, 36.0, 0.0]],
            ],
        ),
        outline("Wall", vec![vec![[50.0, 5.0, 0.0], [50.0, 25.0, 0.0], [50.0, 25.0, 30.0], [50.0, 5.0, 30.0]]]),
    ];
    let (c, unjoined) = PlateComplex::from_outlines(&outlines, 1e-6).unwrap();
    assert_eq!(c.plates.len(), 2);
    assert_eq!(unjoined.len(), 1);
    assert_eq!(unjoined[0].plate, 0);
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
    // Without decomposition: the same divisions and scheme; the free mesher breaks Delaunay ties
    // by the rotated coordinates, so the counts agree within a few percent.
    let opts = ShellOptions { decompose: false, ..ShellOptions::default() };
    let a = mesh_plates(&flat, &UniformSize(6.0), &opts).unwrap();
    let b = mesh_plates(&tilted, &UniformSize(6.0), &opts).unwrap();
    check_planes(&flat, &a);
    check_planes(&tilted, &b);
    assert_eq!(a.divisions, b.divisions);
    assert_eq!(a.plates[0].schemes, b.plates[0].schemes);
    let (na, nb) = (a.elements.len() as f64, b.elements.len() as f64);
    assert!((na - nb).abs() <= 0.05 * na, "{na} flat, {nb} tilted");
    assert!((a.plates[0].min_scaled_jacobian - b.plates[0].min_scaled_jacobian).abs() < 0.1);
    // With decomposition the cuts follow the geometry, so the layouts differ; both are valid,
    // cover the same area and pass the shape criteria after improvement.
    let gate = ShapeGate::default();
    let opts = ShellOptions {
        improve: Some(crate::shellfaces::Improvement { criteria: crate::shellfaces::Criteria::Shape(gate), options: OptimizeOptions::default() }),
        ..ShellOptions::default()
    };
    for (c, m) in [(&flat, mesh_plates(&flat, &UniformSize(6.0), &opts).unwrap()), (&tilted, mesh_plates(&tilted, &UniformSize(6.0), &opts).unwrap())]
    {
        check_planes(c, &m);
        assert!(m.plates[0].failing_after < m.plates[0].failing_before, "{:?}", m.plates);
        assert_eq!(m.plates[0].triangles, 0);
        eprintln!("round hole: {:?}", m.plates[0]);
    }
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
    assert!(m.plates.iter().all(|p| p.schemes == ["delaunay"]));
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
fn a_round_hole_in_a_joined_plate_is_ringed() {
    let mut outlines = open_box(100.0, 60.0, 40.0);
    outlines[0].loops.push(holed_plate()[1].iter().map(|p| [p[0] + 10.0, p[1], 0.0]).collect());
    let c = complex(&outlines);
    let opts = ShellOptions {
        improve: Some(crate::shellfaces::Improvement { criteria: crate::shellfaces::Criteria::Hm49, options: OptimizeOptions::default() }),
        ..ShellOptions::default()
    };
    let m = mesh_plates(&c, &UniformSize(6.0), &opts).unwrap();
    check_planes(&c, &m);
    let floor = &m.plates[0];
    assert_eq!(floor.layout, "rings", "{floor:?}");
    let hole = c.curves.iter().position(|k| k.closed()).unwrap();
    assert_eq!(m.divisions[hole] % 4, 0, "a ringed hole has 4k nodes: {}", m.divisions[hole]);
    // Still conforming: the walls take the floor's nodes; the free edges are the rim and the hole.
    let uses = edge_uses(&m);
    assert!(uses.values().all(|&u| u <= 2));
    let free = uses.values().filter(|&&u| u == 1).count();
    let rim: usize = c.curves.iter().enumerate().filter(|(_, k)| k.plates.len() == 1 && !k.closed()).map(|(i, _)| m.divisions[i]).sum();
    assert_eq!(free, rim + m.divisions[hole]);
    // The hole stays open: its n nodes split the 48-gon evenly, so the mesh's hole is the regular
    // n-gon inscribed in it.
    let n = m.divisions[hole];
    assert_eq!(48 % n, 0, "{n}");
    let ngon = 0.5 * n as f64 * 12.0 * 12.0 * libm::sin(2.0 * std::f64::consts::PI / n as f64);
    let exact = 100.0 * 60.0 + 2.0 * 100.0 * 40.0 + 2.0 * 60.0 * 40.0 - ngon;
    assert!((area(&m) - exact).abs() < 1e-9 * exact, "{} vs {exact}", area(&m));
}

#[test]
fn hard_points_get_their_own_node_at_the_middle_of_a_lattice() {
    let mut outlines = open_box(100.0, 60.0, 40.0);
    outlines[1].points = vec![[30.0, 0.0, 20.0], [70.0, 0.0, 22.5]];
    let c = complex(&outlines);
    let opts = ShellOptions {
        improve: Some(crate::shellfaces::Improvement { criteria: crate::shellfaces::Criteria::Hm49, options: OptimizeOptions::default() }),
        ..ShellOptions::default()
    };
    let m = mesh_plates(&c, &UniformSize(5.0), &opts).unwrap();
    check_planes(&c, &m);
    assert_eq!(m.plates[1].layout, "points");
    assert_eq!(m.point_nodes.len(), 2);
    for (k, &(n, index)) in m.point_nodes.iter().enumerate() {
        assert_eq!(index, k);
        let p = node(&m, n);
        let want = outlines[1].points[k];
        assert!((0..3).all(|i| (p[i] - want[i]).abs() < 1e-9), "{p:?} vs {want:?}");
        // Four quadrilaterals round it, and its eight neighbours on a square two elements wide.
        let round: Vec<&Vec<u32>> = m.elements.iter().filter(|e| e.contains(&n)).collect();
        assert_eq!(round.len(), 4);
        let mut lattice: Vec<u32> = round.iter().flat_map(|e| e.iter().copied()).filter(|&x| x != n).collect();
        lattice.sort_unstable();
        lattice.dedup();
        assert_eq!(lattice.len(), 8);
        assert!(lattice.iter().all(|&x| {
            let q = node(&m, x);
            (q[0] - p[0]).abs().max((q[2] - p[2]).abs()) <= 5.0 + 1e-9
        }));
    }
    assert!(edge_uses(&m).values().all(|&u| u <= 2));
    assert!((area(&m) - (100.0 * 60.0 + 2.0 * 100.0 * 40.0 + 2.0 * 60.0 * 40.0)).abs() < 1e-6);
    // Too near an edge for its patch.
    let mut near = open_box(100.0, 60.0, 40.0);
    near[1].points = vec![[30.0, 0.0, 2.0]];
    assert!(mesh_plates(&complex(&near), &UniformSize(5.0), &ShellOptions::default()).is_err());
    // Off the plate's plane.
    let mut off = open_box(100.0, 60.0, 40.0);
    off[1].points = vec![[30.0, 3.0, 20.0]];
    assert!(PlateComplex::from_outlines(&off, 1e-6).is_err());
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

mod improvement {
    use super::*;
    use crate::shellfaces::optimize::{Gate, OptimizeOptions, PlaneMesh, ShapeGate, optimize};

    fn lift(q: [f64; 2]) -> [f64; 3] {
        [q[0], q[1], 0.0]
    }

    fn failing(m: &PlaneMesh, gate: &ShapeGate) -> usize {
        let q = m.quads.iter().filter(|q| gate.quad(&q.map(|n| lift(m.nodes[n as usize]))).violation > 0.0).count();
        let t = m.tris.iter().filter(|t| gate.tri(&t.map(|n| lift(m.nodes[n as usize]))).violation > 0.0).count();
        q + t
    }

    /// A 3 × 3 grid of unit squares, boundary nodes first; `shift` moves interior node `k`.
    fn grid(shift: [f64; 2]) -> PlaneMesh {
        let mut boundary = Vec::new();
        for i in 0..3 {
            boundary.push([i as f64, 0.0]);
        }
        for j in 0..3 {
            boundary.push([3.0, j as f64]);
        }
        for i in (1..=3).rev() {
            boundary.push([i as f64, 3.0]);
        }
        for j in (1..=3).rev() {
            boundary.push([0.0, j as f64]);
        }
        let mut nodes = boundary.clone();
        let interior = [[1.0, 1.0], [2.0, 1.0], [2.0, 2.0], [1.0, 2.0]];
        nodes.extend(interior);
        nodes[12] = [1.0 + shift[0], 1.0 + shift[1]];
        let id = |p: [f64; 2]| {
            let k = if p == [1.0, 1.0] { 12 } else { nodes.iter().position(|q| *q == p).unwrap() };
            k as u32
        };
        let mut quads = Vec::new();
        for j in 0..3 {
            for i in 0..3 {
                let c = |a: usize, b: usize| id([a as f64, b as f64]);
                quads.push([c(i, j), c(i + 1, j), c(i + 1, j + 1), c(i, j + 1)]);
            }
        }
        PlaneMesh { nodes, quads, tris: Vec::new(), fixed: 12 }
    }

    #[test]
    fn smoothing_recentres_a_displaced_node() {
        let gate = ShapeGate::default();
        let mut m = grid([0.45, 0.4]);
        assert!(failing(&m, &gate) > 0);
        let fixed: Vec<_> = m.nodes[..12].to_vec();
        let r = optimize(&mut m, &gate, &lift, &OptimizeOptions::default()).unwrap();
        assert!(r.failing_before > 0 && r.failing_after == 0, "{r:?}");
        assert_eq!(failing(&m, &gate), 0);
        assert_eq!(&m.nodes[..12], fixed.as_slice(), "boundary nodes never move");
        assert_eq!(m.quads.len(), 9);
    }

    #[test]
    fn a_bad_pair_is_resplit_through_its_hexagon() {
        // A convex hexagon 0..5 cut along 2–5: both quads have a 38° corner; the cut 1–4 gives
        // two near-rectangles. Every node is fixed, so only reconnection helps.
        let nodes = vec![[0.0, 0.0], [1.5, -0.3], [3.0, 0.0], [3.0, 1.5], [1.5, 1.8], [0.0, 1.5]];
        let mut m = PlaneMesh { nodes, quads: vec![[2, 3, 4, 5], [5, 0, 1, 2]], tris: Vec::new(), fixed: 6 };
        let gate = ShapeGate::default();
        assert_eq!(failing(&m, &gate), 2);
        let r = optimize(&mut m, &gate, &lift, &OptimizeOptions::default()).unwrap();
        assert_eq!(r.resplits, 1, "{r:?}");
        assert_eq!(r.failing_after, 0);
        assert_eq!(m.quads.len(), 2);
    }

    #[test]
    fn a_hopeless_quad_becomes_two_triangles_within_the_budget() {
        // A rhombus of 40° and 140° corners, its nodes fixed: only its short diagonal makes two
        // passing triangles (40°, 70°, 70°).
        let t = 40f64.to_radians();
        let nodes = vec![[0.0, 0.0], [1.0, 0.0], [1.0 + libm::cos(t), libm::sin(t)], [libm::cos(t), libm::sin(t)]];
        let base = PlaneMesh { nodes, quads: vec![[0, 1, 2, 3]], tris: Vec::new(), fixed: 4 };
        let gate = ShapeGate::default();
        let mut none = base.clone();
        let r = optimize(&mut none, &gate, &lift, &OptimizeOptions::default()).unwrap();
        assert_eq!((r.failing_after, r.triangles), (1, 0));
        let mut some = base.clone();
        let r = optimize(&mut some, &gate, &lift, &OptimizeOptions { max_triangles: 2, ..OptimizeOptions::default() }).unwrap();
        assert_eq!(r.triangles, 2, "{r:?}");
        assert!(some.quads.is_empty() && some.tris.len() == 2);
        assert!(some.tris.iter().all(|t| t.contains(&1) && t.contains(&3)), "the short diagonal: {:?}", some.tris);
        assert_eq!(failing(&some, &gate), 0);
    }

    #[test]
    fn improvement_lowers_the_failures_of_a_holed_wall_and_keeps_it_conforming() {
        // A wall 60 × 40 with a 20 × 10 window, size 10: the free mesh round the window fails.
        let outlines = vec![outline(
            "Wall",
            vec![
                vec![[0.0, 0.0, 0.0], [60.0, 0.0, 0.0], [60.0, 0.0, 40.0], [0.0, 0.0, 40.0]],
                vec![[20.0, 0.0, 15.0], [40.0, 0.0, 15.0], [40.0, 0.0, 25.0], [20.0, 0.0, 25.0]],
            ],
        )];
        let c = complex(&outlines);
        let plain = mesh_plates(&c, &UniformSize(10.0), &ShellOptions { decompose: false, ..ShellOptions::default() }).unwrap();
        let gate = ShapeGate::default();
        let opts = ShellOptions {
            improve: Some(crate::shellfaces::Improvement { criteria: crate::shellfaces::Criteria::Shape(gate), options: OptimizeOptions::default() }),
            ..ShellOptions::default()
        };
        let better = mesh_plates(&c, &UniformSize(10.0), &opts).unwrap();
        check_planes(&c, &better);
        assert!((area(&better) - (60.0 * 40.0 - 20.0 * 10.0)).abs() < 1e-9, "the window stays open: {}", area(&better));
        let r = &better.plates[0];
        // The decomposition cuts the wall into mapped blocks round the window: no failing element
        // at all.
        assert!(r.schemes.iter().all(|s| *s == "mapped"), "{r:?}");
        assert_eq!(r.failing_after, 0, "{r:?}");
        assert_eq!(r.triangles, 0);
        // The free mesh of the whole wall fails round the window, before and after improvement.
        let free = mesh_plates(&c, &UniformSize(10.0), &ShellOptions { decompose: false, ..opts.clone() }).unwrap();
        assert!(free.plates[0].failing_before > 0 && r.failing_before == 0, "{:?} vs {r:?}", free.plates[0]);
        assert!(free.plates[0].failing_after < free.plates[0].failing_before);
        // A plate meshed on its own may divide its boundary finer for its blocks, never coarser.
        assert!(better.divisions.iter().zip(&plain.divisions).all(|(b, p)| b >= p), "{:?} vs {:?}", better.divisions, plain.divisions);
        assert!(edge_uses(&better).values().all(|&u| u <= 2));
    }
}

mod hm49 {
    use super::*;
    use crate::shellfaces::{Criteria, Improvement};

    fn circle(c: [f64; 2], r: f64, n: usize) -> Vec<[f64; 3]> {
        (0..n).map(|k| 2.0 * std::f64::consts::PI * k as f64 / n as f64).map(|t| [c[0] + r * libm::cos(t), c[1] + r * libm::sin(t), 0.0]).collect()
    }

    /// Plates meshed on their own under the hm-4.9 criteria: none gets worse, every element stays
    /// valid; the counts are printed for the record.
    #[test]
    fn standalone_plates_improve_under_hm49() {
        let rect = |x0: f64, y0: f64, x1: f64, y1: f64| vec![[x0, y0, 0.0], [x1, y0, 0.0], [x1, y1, 0.0], [x0, y1, 0.0]];
        let cases: Vec<(&str, Vec<Vec<[f64; 3]>>)> = vec![
            ("window", vec![rect(0.0, 0.0, 60.0, 40.0), rect(20.0, 15.0, 40.0, 25.0)]),
            ("round hole", vec![rect(0.0, 0.0, 120.0, 70.0), circle([40.0, 30.0], 12.5, 64)]),
        ];
        let opts =
            ShellOptions { improve: Some(Improvement { criteria: Criteria::Hm49, options: OptimizeOptions::default() }), ..ShellOptions::default() };
        for (name, loops) in cases {
            let c = complex(&[outline(name, loops)]);
            let m = mesh_plates(&c, &UniformSize(10.0), &opts).unwrap();
            check_planes(&c, &m);
            let r = &m.plates[0];
            eprintln!("hm-4.9 {name}: {} elements, {} {:?}, failing {} -> {}", r.elements, r.layout, r.schemes, r.failing_before, r.failing_after);
            let profile = crate::quality::QualityProfile::hm_4_9();
            let mut why: BTreeMap<&str, usize> = BTreeMap::new();
            for e in m.elements.iter().filter(|e| e.len() == 4) {
                let p: [[f64; 3]; 4] = std::array::from_fn(|k| m.nodes[e[k] as usize]);
                let q = crate::quality::hm_quad(&p);
                for f in profile.failures_quad(&q) {
                    *why.entry(f).or_default() += 1;
                }
            }
            eprintln!("  failures by criterion: {why:?}");
            assert!(r.failing_after <= r.failing_before, "{name}: {r:?}");
            assert_eq!(r.triangles, 0);
            if name == "window" {
                assert_eq!((r.layout, r.failing_after), ("grid", 0), "the window's edges extended leave rectangles: {r:?}");
                assert!((area(&m) - (60.0 * 40.0 - 20.0 * 10.0)).abs() < 1e-9, "the window stays open: {}", area(&m));
            } else {
                // The hole's 64-gon less the chords its nodes cut off it: within 1%.
                let exact = 120.0 * 70.0 - std::f64::consts::PI * 12.5 * 12.5;
                assert!((area(&m) - exact).abs() < 0.01 * exact, "the hole stays open: {} vs {exact}", area(&m));
            }
        }
    }

    /// A larger plate with two round holes and a window (slow: every layout is meshed and improved).
    #[test]
    #[ignore = "heavy: cargo xtask test --heavy (CI heavy job)"]
    fn a_plate_with_holes_and_a_window_improves_under_hm49() {
        let rect = |x0: f64, y0: f64, x1: f64, y1: f64| vec![[x0, y0, 0.0], [x1, y0, 0.0], [x1, y1, 0.0], [x0, y1, 0.0]];
        let loops =
            vec![rect(0.0, 0.0, 300.0, 200.0), circle([60.0, 60.0], 13.0, 64), circle([220.0, 140.0], 24.5, 96), rect(120.0, 40.0, 180.0, 70.0)];
        let c = complex(&[outline("Panel", loops)]);
        let opts =
            ShellOptions { improve: Some(Improvement { criteria: Criteria::Hm49, options: OptimizeOptions::default() }), ..ShellOptions::default() };
        let m = mesh_plates(&c, &UniformSize(10.0), &opts).unwrap();
        check_planes(&c, &m);
        let r = &m.plates[0];
        eprintln!("hm-4.9 panel: {} elements, {} {:?}, failing {} -> {}", r.elements, r.layout, r.schemes, r.failing_before, r.failing_after);
        assert!(r.failing_after < r.failing_before, "{r:?}");
        let exact = 300.0 * 200.0 - std::f64::consts::PI * (13.0 * 13.0 + 24.5 * 24.5) - 60.0 * 30.0;
        assert!((area(&m) - exact).abs() < 0.01 * exact, "the holes stay open: {} vs {exact}", area(&m));
    }
}

mod midsurfaces {
    use super::*;
    use crate::shellfaces::midsurface::{NotAPlate, join_midplates, midplate};

    fn rect(x0: f64, y0: f64, x1: f64, y1: f64) -> Vec<[f64; 2]> {
        vec![[x0, y0], [x1, y0], [x1, y1], [x0, y1]]
    }

    #[test]
    fn a_thick_plate_has_its_midplane_and_thickness() {
        let s = crate::hex::tests::prism(&rect(0.0, 0.0, 100.0, 60.0), 0.0, 5.0);
        let m = midplate(&s, &[], "Floor").unwrap().unwrap();
        assert!((m.thickness - 5.0).abs() < 1e-9);
        assert_eq!(m.outline.loops.len(), 1);
        assert!(m.outline.loops[0].iter().all(|p| (p[2] - 2.5).abs() < 1e-9));
        let c = complex(std::slice::from_ref(&m.outline));
        let mesh = mesh_plates(&c, &UniformSize(10.0), &ShellOptions::default()).unwrap();
        assert!((area(&mesh) - 6000.0).abs() < 1e-6);
        // A cube is not a plate.
        let cube = crate::hex::tests::prism(&rect(0.0, 0.0, 10.0, 10.0), 0.0, 10.0);
        assert_eq!(midplate(&cube, &[], "Cube").unwrap(), Err(NotAPlate::NoPair));
    }

    #[test]
    fn cleaning_drops_tiny_chamfers_and_small_holes() {
        use crate::shellfaces::midsurface::{MidPlate, clean_midplate};
        // A 100 × 60 outline with a 0.2 chamfer at one corner and points along its edges, a Ø6
        // hole and a Ø30 hole.
        let mut outer: Vec<[f64; 3]> = (0..=10).map(|k| [10.0 * k as f64, 0.0, 0.0]).collect();
        outer.extend([[100.0, 59.8, 0.0], [99.8, 60.0, 0.0], [0.0, 60.0, 0.0]]);
        let ring = |c: [f64; 2], r: f64| -> Vec<[f64; 3]> {
            (0..32).map(|k| 2.0 * std::f64::consts::PI * k as f64 / 32.0).map(|t| [c[0] + r * libm::cos(t), c[1] + r * libm::sin(t), 0.0]).collect()
        };
        let mut m = MidPlate { outline: outline("P", vec![outer, ring([20.0, 30.0], 3.0), ring([60.0, 30.0], 15.0)]), thickness: 2.0, faces: [0, 1] };
        clean_midplate(&mut m, 10.0, 20.0);
        assert_eq!(m.outline.loops.len(), 2, "the Ø6 hole is filled, the Ø30 one kept");
        assert_eq!(m.outline.loops[0].len(), 4, "{:?}", m.outline.loops[0]);
        assert!(complex(&[m.outline.clone()]).plates.len() == 1);
    }

    #[test]
    fn a_corner_of_three_plates_meets_at_their_midplanes() {
        // A floor 100 × 60 × 5, a left wall on it and a back wall on it against the left wall.
        let floor = crate::hex::tests::prism(&rect(0.0, 0.0, 100.0, 60.0), 0.0, 5.0);
        let left = crate::hex::tests::prism(&rect(0.0, 0.0, 5.0, 60.0), 5.0, 45.0);
        let back = crate::hex::tests::prism(&rect(5.0, 55.0, 100.0, 60.0), 5.0, 45.0);
        let mut plates: Vec<_> =
            [(&floor, "Floor"), (&left, "Left"), (&back, "Back")].iter().map(|(s, n)| midplate(s, &[], n).unwrap().unwrap()).collect();
        join_midplates(&mut plates, 0.75);
        let corner = [2.5, 57.5, 2.5];
        for m in &plates {
            assert!(
                m.outline.loops[0].iter().any(|p| (0..3).all(|i| (p[i] - corner[i]).abs() < 1e-9)),
                "{} reaches the corner: {:?}",
                m.outline.name,
                m.outline.loops[0]
            );
        }
        let outlines: Vec<Outline> = plates.iter().map(|m| m.outline.clone()).collect();
        let c = complex(&outlines);
        let m = mesh_plates(&c, &UniformSize(5.0), &ShellOptions::default()).unwrap();
        check_planes(&c, &m);
        // The three midplates: the floor 97.5 × 57.5, the walls 42.5 high, 57.5 and 97.5 long.
        let want = 97.5 * 57.5 + 42.5 * 57.5 + 42.5 * 97.5;
        assert!((area(&m) - want).abs() < 1e-6, "{} vs {want}", area(&m));
        // Joined: the three edges along the corners are each shared by two plates.
        assert_eq!(c.curves.iter().filter(|k| k.plates.len() == 2).count(), 3, "{:?}", c.curves.iter().map(|k| k.plates.clone()).collect::<Vec<_>>());
        let d = edge_uses(&m);
        assert!(d.values().all(|&u| u <= 2));
    }

    #[test]
    fn a_wall_on_a_floor_reaches_its_middle_and_joins_it() {
        // A floor 100 × 60 × 5 and a wall 5 thick standing on its top across it.
        let floor = crate::hex::tests::prism(&rect(0.0, 0.0, 100.0, 60.0), 0.0, 5.0);
        let wall = crate::hex::tests::prism(&rect(47.5, 0.0, 52.5, 60.0), 5.0, 45.0);
        let mut plates = vec![midplate(&floor, &[], "Floor").unwrap().unwrap(), midplate(&wall, &[], "Wall").unwrap().unwrap()];
        assert!((plates[1].thickness - 5.0).abs() < 1e-9);
        join_midplates(&mut plates, 0.75);
        // The wall's foot came down to the floor's middle.
        let low = plates[1].outline.loops[0].iter().map(|p| p[2]).fold(f64::INFINITY, f64::min);
        assert!((low - 2.5).abs() < 1e-9, "{low}");
        let outlines: Vec<Outline> = plates.iter().map(|m| m.outline.clone()).collect();
        let c = complex(&outlines);
        assert!(c.curves.iter().any(|k| k.plates.len() == 3), "the floor's halves and the wall share the foot");
        let mesh = mesh_plates(&c, &UniformSize(5.0), &ShellOptions::default()).unwrap();
        check_planes(&c, &mesh);
        assert!((area(&mesh) - (100.0 * 60.0 + 60.0 * 42.5)).abs() < 1e-6, "{}", area(&mesh));
    }
}

#[test]
fn a_joined_wall_with_a_door_is_cut_into_blocks_and_stays_joined() {
    // The open box with a door in the front wall, cut along the door's edges.
    let mut outlines = open_box(100.0, 60.0, 40.0);
    outlines[1].loops.push(vec![[30.0, 0.0, 10.0], [70.0, 0.0, 10.0], [70.0, 0.0, 30.0], [30.0, 0.0, 30.0]]);
    let split = crate::shellfaces::grid_split::split_on_extensions(&outlines, 5.0);
    let front: Vec<&Outline> = split.iter().filter(|o| o.name.starts_with("Front")).collect();
    assert_eq!(front.len(), 8, "{:?}", front.iter().map(|o| &o.name).collect::<Vec<_>>());
    let c = complex(&split);
    let opts = ShellOptions {
        improve: Some(crate::shellfaces::Improvement { criteria: crate::shellfaces::Criteria::Hm49, options: OptimizeOptions::default() }),
        ..ShellOptions::default()
    };
    let m = mesh_plates(&c, &UniformSize(5.0), &opts).unwrap();
    check_planes(&c, &m);
    assert!(edge_uses(&m).values().all(|&u| u <= 2));
    let want = 100.0 * 60.0 + 2.0 * 100.0 * 40.0 + 2.0 * 60.0 * 40.0 - 40.0 * 20.0;
    assert!((area(&m) - want).abs() < 1e-6, "{} vs {want}", area(&m));
    let failing: usize = m.plates.iter().map(|p| p.failing_after).sum();
    assert_eq!(failing, 0, "{:?}", m.plates);
}

#[test]
fn a_folded_channel_has_a_midplate_per_flange_joined_across_its_bends() {
    use crate::shellfaces::midsurface::{join_midplates, sheet_midplates};
    // A U-channel of 2 mm sheet: a web 100 × 60 on z ∈ [0, 2] and two flanges 30 high, as one
    // closed polyhedron (sharp bends).
    let s = crate::hex::tests::prism(
        &[[0.0, 0.0], [60.0, 0.0], [60.0, 32.0], [58.0, 32.0], [58.0, 2.0], [2.0, 2.0], [2.0, 32.0], [0.0, 32.0]],
        0.0,
        100.0,
    );
    let mut flanges = sheet_midplates(&s, &[], "Channel", 5.0).unwrap();
    assert_eq!(flanges.len(), 3, "{:?}", flanges.iter().map(|m| (&m.outline.name, m.thickness)).collect::<Vec<_>>());
    assert!(flanges.iter().all(|m| (m.thickness - 2.0).abs() < 1e-9));
    join_midplates(&mut flanges, 0.75);
    let outlines: Vec<Outline> = flanges.iter().map(|m| m.outline.clone()).collect();
    let c = complex(&outlines);
    let m = mesh_plates(&c, &UniformSize(5.0), &ShellOptions::default()).unwrap();
    check_planes(&c, &m);
    // The web 58 wide between the flanges' midplanes, the flanges 31 high above the web's: × 100.
    let want = (58.0 + 2.0 * 31.0) * 100.0;
    assert!((area(&m) - want).abs() < 1e-6, "{} vs {want}", area(&m));
    assert_eq!(c.curves.iter().filter(|k| k.plates.len() == 2).count(), 2, "joined at both bends");
}

#[test]
fn a_channel_reaching_a_tilted_end_plate_keeps_its_bends() {
    use crate::shellfaces::midsurface::{MidPlate, join_midplates, sheet_midplates};
    // The U-channel of 2 mm sheet, z ∈ [0, 100], and a 20 mm end plate past it whose midplane is
    // tilted (normal (0.1, 0.1, 1)): the channel's ends reach it, and each bend's corner must reach
    // it along the bend (on both flanges' planes), not along one flange's plane alone.
    let s = crate::hex::tests::prism(
        &[[0.0, 0.0], [60.0, 0.0], [60.0, 32.0], [58.0, 32.0], [58.0, 2.0], [2.0, 2.0], [2.0, 32.0], [0.0, 32.0]],
        0.0,
        100.0,
    );
    let mut plates = sheet_midplates(&s, &[], "Channel", 5.0).unwrap();
    let z = |x: f64, y: f64| 110.0 - 0.1 * (x - 30.0) - 0.1 * (y - 16.0);
    let end = [[-10.0, -10.0], [70.0, -10.0], [70.0, 42.0], [-10.0, 42.0]].map(|[x, y]| [x, y, z(x, y)]);
    plates.push(MidPlate { outline: outline("End", vec![end.to_vec()]), thickness: 20.0, faces: [0, 0] });
    join_midplates(&mut plates, 0.75);
    // Every channel corner past z = 100 lies on the end plate's midplane.
    for m in plates.iter().filter(|m| m.outline.name.starts_with("Channel")) {
        for p in m.outline.loops[0].iter().filter(|p| p[2] > 50.0) {
            assert!((p[2] - z(p[0], p[1])).abs() < 1e-9, "{}: {p:?}", m.outline.name);
        }
    }
    let outlines: Vec<Outline> = plates.iter().filter(|m| m.outline.name.starts_with("Channel")).map(|m| m.outline.clone()).collect();
    let c = complex(&outlines);
    assert_eq!(c.curves.iter().filter(|k| k.plates.len() == 2).count(), 2, "joined at both bends: {:?}", outlines);
    let m = mesh_plates(&c, &UniformSize(5.0), &ShellOptions::default()).unwrap();
    check_planes(&c, &m);
    assert!(edge_uses(&m).values().all(|&u| u <= 2));
}

#[test]
fn a_side_panel_overhanging_a_back_panel_keeps_its_back_edge_straight() {
    use crate::shellfaces::midsurface::{MidPlate, join_midplates};
    // A side panel (x = 0 midplane, 20 thick) whose back edge runs from z = -100 to 1920 at y = 812,
    // and a back panel (y = 800 midplane, 24 thick) from z = 100 to 1900 only: the back edge's top
    // end is near the back panel, its bottom end is not. The edge must not slant: it stays whole.
    let side = vec![[0.0, 0.0, -100.0], [0.0, 812.0, -100.0], [0.0, 812.0, 1920.0], [0.0, 0.0, 1920.0]];
    let back = vec![[10.0, 800.0, 100.0], [10.0, 800.0, 1900.0], [500.0, 800.0, 1900.0], [500.0, 800.0, 100.0]];
    let mut plates = vec![
        MidPlate { outline: outline("Side", vec![side]), thickness: 20.0, faces: [0, 0] },
        MidPlate { outline: outline("Back", vec![back]), thickness: 24.0, faces: [0, 0] },
    ];
    join_midplates(&mut plates, 0.75);
    let ys: Vec<f64> = plates[0].outline.loops[0].iter().filter(|p| p[1] > 700.0).map(|p| p[1]).collect();
    assert!(ys.iter().all(|&y| (y - ys[0]).abs() < 1e-9), "the back edge slants: {:?}", plates[0].outline.loops[0]);
    // The back panel still reaches the side panel's midplane.
    assert!(plates[1].outline.loops[0].iter().any(|p| p[0].abs() < 1e-9), "{:?}", plates[1].outline.loops[0]);
}

#[test]
fn a_loop_folded_back_along_itself_loses_its_spike() {
    // A 10 × 5 rectangle whose top edge runs out to x = 14 and back to x = 10 (a fold of no width).
    let mut lp = vec![[0.0, 0.0, 0.0], [10.0, 0.0, 0.0], [10.0, 5.0, 0.0], [14.0, 5.0, 0.0], [10.0, 5.0, 0.0], [0.0, 5.0, 0.0]];
    crate::shellfaces::midsurface::remove_spikes(&mut lp, 1e-9);
    assert_eq!(lp, vec![[0.0, 0.0, 0.0], [10.0, 0.0, 0.0], [10.0, 5.0, 0.0], [0.0, 5.0, 0.0]]);
    // A plain rectangle keeps its corners.
    let mut r = vec![[0.0, 0.0, 0.0], [10.0, 0.0, 0.0], [10.0, 5.0, 0.0], [0.0, 5.0, 0.0]];
    crate::shellfaces::midsurface::remove_spikes(&mut r, 1e-9);
    assert_eq!(r.len(), 4);
}

/// The bend of the cylinder test: an arc at `x` from angle `a0` to `a1` (degrees) on the radius-`r`
/// cylinder about the x axis, `n` + 1 points.
fn arc(x: f64, r: f64, a0: f64, a1: f64, n: usize) -> Vec<[f64; 3]> {
    (0..=n)
        .map(|i| {
            let t = (a0 + (a1 - a0) * i as f64 / n as f64).to_radians();
            [x, r * t.cos(), r * t.sin()]
        })
        .collect()
}

#[test]
fn a_quarter_cylinder_plate_meshes_on_its_cylinder() {
    let r = 62.3;
    let cyl = crate::shellfaces::Cylinder { origin: [0.0; 3], axis: [1.0, 0.0, 0.0], radius: r };
    // Arc at x = 0 from 0° to 90°, along to x = 200, back along the arc, home.
    let mut lp = arc(0.0, r, 0.0, 90.0, 24);
    lp.extend(arc(200.0, r, 90.0, 0.0, 24));
    let o = Outline { cylinder: Some(cyl), ..outline("Bend", vec![lp]) };
    let c = complex(&[o]);
    assert!(c.plates[0].curved());
    let m = mesh_plates(&c, &UniformSize(10.0), &ShellOptions::default()).unwrap();
    check_planes(&c, &m);
    assert_eq!(m.plates[0].schemes, vec!["mapped"], "{:?}", m.plates[0]);
    // Every node on the cylinder; the chords' area a little under the arc's.
    let want = r * std::f64::consts::FRAC_PI_2 * 200.0;
    assert!(area(&m) < want && area(&m) > 0.995 * want, "{} vs {want}", area(&m));
    // Mapped along the axis and round: every quadrilateral is planar (two generators).
    for e in &m.elements {
        let p: Vec<[f64; 3]> = e.iter().map(|&n| node(&m, n)).collect();
        let n = cross(sub(p[2], p[0]), sub(p[3], p[1]));
        assert!(dot(sub(p[1], p[0]), n).abs() < 1e-6 * norm(n), "warped: {p:?}");
    }
    // Outward normals: the loop runs counterclockwise seen from outside.
    let e = &m.elements[0];
    let p: Vec<[f64; 3]> = e.iter().map(|&n| node(&m, n)).collect();
    let mid = p.iter().fold([0.0; 3], |s, &x| add(s, x));
    let mut a = [0.0; 3];
    for k in 0..p.len() {
        a = add(a, cross(p[k], p[(k + 1) % p.len()]));
    }
    assert!(dot(a, [0.0, mid[1], mid[2]]) > 0.0);
}

#[test]
fn a_panel_bent_round_a_cylinder_into_a_flange_conforms() {
    // A top at z = r (y from 0 to 100), bent round the x axis through a quarter turn (90° to 180°)
    // into a flange at y = −r going 20 down: the joints are the two tangent lines.
    let r = 62.3;
    let cyl = crate::shellfaces::Cylinder { origin: [0.0; 3], axis: [1.0, 0.0, 0.0], radius: r };
    let top = outline("Top", vec![vec![[0.0, 0.0, r], [200.0, 0.0, r], [200.0, 100.0, r], [0.0, 100.0, r]]]);
    // Counterclockwise seen from outside (its edge on the top run back along −x, as a neighbour's).
    let mut lp = arc(0.0, r, 90.0, 180.0, 24);
    lp.extend(arc(200.0, r, 180.0, 90.0, 24));
    let bend = Outline { cylinder: Some(cyl), ..outline("Bend", vec![lp]) };
    let flange = outline("Flange", vec![vec![[0.0, -r, 0.0], [0.0, -r, -20.0], [200.0, -r, -20.0], [200.0, -r, 0.0]]]);
    let c = complex(&[top, bend, flange]);
    assert_eq!(c.curves.iter().filter(|k| k.plates.len() == 2).count(), 2, "both tangent lines shared");
    let m = mesh_plates(&c, &UniformSize(10.0), &ShellOptions::default()).unwrap();
    check_planes(&c, &m);
    assert!(edge_uses(&m).values().all(|&u| u <= 2));
    assert!(m.plates.iter().all(|p| p.schemes == vec!["mapped"]), "{:?}", m.plates);
    let want = 200.0 * (100.0 + r * std::f64::consts::FRAC_PI_2 + 20.0);
    assert!((area(&m) - want).abs() < 0.002 * want, "{} vs {want}", area(&m));
    // Normals continue across the bend: the top's +z, the flange's −y, radial between.
    let normal_of = |p: usize| {
        let e = m.elements.iter().zip(&m.plate_of).find(|(_, q)| **q == p).map(|(e, _)| e.clone()).unwrap();
        let pts: Vec<[f64; 3]> = e.iter().map(|&n| node(&m, n)).collect();
        let mut a = [0.0; 3];
        for k in 0..pts.len() {
            a = add(a, cross(pts[k], pts[(k + 1) % pts.len()]));
        }
        (a, pts.iter().fold([0.0; 3], |s, &x| add(s, x)))
    };
    assert!(normal_of(0).0[2] > 0.0);
    assert!(normal_of(2).0[1] < 0.0);
    let (a, mid) = normal_of(1);
    assert!(dot(a, [0.0, mid[1], mid[2]]) > 0.0, "the bend faces outward like the top and the flange");
    // Every node of the bend on the cylinder (the joints' nodes too).
    let bend_nodes: std::collections::BTreeSet<u32> =
        m.elements.iter().zip(&m.plate_of).filter(|(_, p)| **p == 1).flat_map(|(e, _)| e.clone()).collect();
    for n in bend_nodes {
        let q = node(&m, n);
        assert!((libm::hypot(q[1], q[2]) - r).abs() < 1e-9, "{q:?}");
    }
}

/// A thick plate rolled round the x axis: a top (z from `ri` to `ro`, y from 0 to `l`), a quarter
/// bend (radii `ri`, `ro` about the x axis, from 90° to 180°) and a flange (y from −`ro` to −`ri`,
/// z from −`f` to 0), `w` long along x; each bend skin one tagged face of `segs` facets.
fn rolled_plate(l: f64, f: f64, w: f64, ri: f64, ro: f64, segs: usize) -> crate::surface::BoundarySurface {
    let arc2 = |r: f64| (0..=segs).map(move |i| (180.0 - 90.0 * i as f64 / segs as f64).to_radians()).map(move |t| [r * t.cos(), r * t.sin()]);
    let mut outer: Vec<[f64; 2]> = vec![[-ro, -f]];
    outer.extend(arc2(ro));
    outer.push([l, ro]);
    let mut inner: Vec<[f64; 2]> = vec![[-ri, -f]];
    inner.extend(arc2(ri));
    inner.push([l, ri]);
    // The section: the inner path, then the outer one back (counterclockwise in (y, z)); edge
    // tags: the bend skins one each.
    let m = outer.len();
    let mut poly: Vec<[f64; 2]> = inner.clone();
    poly.extend(outer.iter().rev().copied());
    let n = poly.len();
    let tag_of = |k: usize| -> u32 {
        if (1..=segs).contains(&k) {
            101 // the inner bend skin
        } else if (m + 1..m + 1 + segs).contains(&k) {
            100 // the outer bend skin
        } else {
            k as u32
        }
    };
    let area: f64 = (0..n).map(|i| poly[i][0] * poly[(i + 1) % n][1] - poly[(i + 1) % n][0] * poly[i][1]).sum();
    assert!(area > 0.0, "the section runs counterclockwise in (y, z)");
    let mut pts: Vec<[f64; 3]> = poly.iter().map(|q| [0.0, q[0], q[1]]).collect();
    pts.extend(poly.iter().map(|q| [w, q[0], q[1]]));
    let (nn, mut tris, mut tags) = (n as u32, Vec::new(), Vec::new());
    for k in 0..n {
        let j = (k + 1) % n;
        let (k3, j3) = (k as u32, j as u32);
        tris.push([k3, j3, nn + j3]);
        tris.push([k3, nn + j3, nn + k3]);
        tags.extend([tag_of(k), tag_of(k)]);
    }
    // The ends: the strip between the inner and outer paths, counterclockwise in (y, z): facing +x
    // at x = w, reversed at x = 0.
    for i in 0..m - 1 {
        let (i0, i1) = (i as u32, i as u32 + 1);
        let (o0, o1) = ((n - 1 - i) as u32, (n - 2 - i) as u32);
        for [a, b, c] in [[i0, i1, o1], [i0, o1, o0]] {
            tris.push([nn + a, nn + b, nn + c]);
            tags.push(201);
            tris.push([a, c, b]);
            tags.push(200);
        }
    }
    crate::surface::BoundarySurface::new(&pts, &tris, &tags, &crate::surface::SurfaceOptions::default()).unwrap()
}

#[test]
fn a_rolled_thick_plate_has_a_cylinder_midsurface_between_its_flats() {
    use crate::shellfaces::midsurface::{join_midplates, sheet_midplates};
    let (ri, ro) = (49.6, 75.0);
    let s = rolled_plate(300.0, 20.0, 200.0, ri, ro, 18);
    let plates = sheet_midplates(&s, &[], "Top", 10.0).unwrap();
    assert_eq!(plates.len(), 3, "{:?}", plates.iter().map(|m| (&m.outline.name, m.thickness, m.outline.cylinder)).collect::<Vec<_>>());
    assert!(plates.iter().all(|m| (m.thickness - 25.4).abs() < 1e-6));
    let bends: Vec<_> = plates.iter().filter_map(|m| m.outline.cylinder).collect();
    assert_eq!(bends.len(), 1);
    assert!((bends[0].radius - 62.3).abs() < 1e-6 && bends[0].axis[0].abs() > 0.999_999, "{:?}", bends[0]);
    let mut plates = plates;
    // A front structure: a 10 thick plate whose midplane (z = −7.3) crosses the flange just under
    // the bend, its edge at the flange's outer skin: the flange's top (within the plate's reach) must
    // stay on the bend's tangent line, not come down onto the plate's midplane.
    let front = crate::shellfaces::midsurface::MidPlate {
        outline: outline("Front", vec![vec![[0.0, -150.0, -7.3], [200.0, -150.0, -7.3], [200.0, -ro, -7.3], [0.0, -ro, -7.3]]]),
        thickness: 10.0,
        faces: [0, 0],
    };
    plates.push(front);
    join_midplates(&mut plates, 0.75);
    plates.pop();
    let outlines: Vec<Outline> = plates.iter().map(|m| m.outline.clone()).collect();
    let c = complex(&outlines);
    assert_eq!(c.curves.iter().filter(|k| k.plates.len() == 2).count(), 2, "the bend shares both tangent lines: {outlines:?}");
    let m = mesh_plates(&c, &UniformSize(10.0), &ShellOptions::default()).unwrap();
    check_planes(&c, &m);
    assert!(edge_uses(&m).values().all(|&u| u <= 2));
    let want = 200.0 * (300.0 + 62.3 * std::f64::consts::FRAC_PI_2 + 20.0);
    assert!((area(&m) - want).abs() < 0.003 * want, "{} vs {want}", area(&m));
    // One side of the sheet throughout: across each shared line the two elements' normals agree.
    let mut by_edge: BTreeMap<(u32, u32), Vec<[f64; 3]>> = BTreeMap::new();
    for e in &m.elements {
        let pts: Vec<[f64; 3]> = e.iter().map(|&n| node(&m, n)).collect();
        let mut a = [0.0; 3];
        for k in 0..pts.len() {
            a = add(a, cross(pts[k], pts[(k + 1) % pts.len()]));
        }
        let a = [a[0] / norm(a), a[1] / norm(a), a[2] / norm(a)];
        for k in 0..e.len() {
            let (x, y) = (e[k], e[(k + 1) % e.len()]);
            by_edge.entry((x.min(y), x.max(y))).or_default().push(a);
        }
    }
    for (edge, ns) in &by_edge {
        if let [a, b] = ns.as_slice() {
            assert!(dot(*a, *b) > 0.9, "normals flip across {edge:?}: {a:?} {b:?}");
        }
    }
}

#[test]
fn a_rolled_plate_reaches_its_side_panels_flats_and_bend_alike() {
    use crate::shellfaces::midsurface::{MidPlate, join_midplates, sheet_midplates};
    let (ri, ro) = (49.6, 75.0);
    let s = rolled_plate(300.0, 20.0, 200.0, ri, ro, 18);
    let mut plates = sheet_midplates(&s, &[], "Top", 10.0).unwrap();
    // Side panels 25.4 thick against both ends (midplanes x = −12.7 and 212.7).
    let side = |x: f64, name: &str| MidPlate {
        outline: outline(name, vec![vec![[x, -150.0, -300.0], [x, 400.0, -300.0], [x, 400.0, 100.0], [x, -150.0, 100.0]]]),
        thickness: 25.4,
        faces: [0, 0],
    };
    plates.push(side(-12.7, "Left"));
    plates.push(side(212.7, "Right"));
    // A small plate square to the axis just inside the left end (a bracket 0.95 in, below the
    // flange), within reach of the flange's end edge and of the bend's corner only: the corner must
    // still go with the rest of the bend's end to the panel.
    plates.push(MidPlate {
        outline: outline("Bracket", vec![vec![[0.95, -66.0, -40.0], [0.95, -58.0, -40.0], [0.95, -58.0, -24.0], [0.95, -66.0, -24.0]]]),
        thickness: 2.0,
        faces: [0, 0],
    });
    join_midplates(&mut plates, 0.75);
    // The top and the bend reach both panels (the flange, whose whole end edge the bracket reaches,
    // may stop at it).
    for m in plates.iter().filter(|m| m.outline.name.starts_with("Top")) {
        let (lo, hi) = m.outline.loops[0].iter().fold((f64::INFINITY, f64::NEG_INFINITY), |(l, h), p| (l.min(p[0]), h.max(p[0])));
        let flange = m.outline.cylinder.is_none() && m.outline.loops[0].iter().all(|p| p[2] < 1.0);
        let ok = (lo + 12.7).abs() < 1e-9 || (flange && (lo - 0.95).abs() < 1e-9);
        assert!(ok && (hi - 212.7).abs() < 1e-9, "{} spans x {lo}..{hi}", m.outline.name);
    }
}

#[test]
fn side_panels_are_split_along_a_rolled_plates_seam_and_join_the_bend() {
    use crate::shellfaces::midsurface::{MidPlate, join_midplates, sheet_midplates};
    let (ri, ro) = (49.6, 75.0);
    let s = rolled_plate(300.0, 20.0, 200.0, ri, ro, 18);
    let mut plates = sheet_midplates(&s, &[], "Top", 10.0).unwrap();
    let side = |x: f64, name: &str| MidPlate {
        outline: outline(name, vec![vec![[x, -150.0, -300.0], [x, 400.0, -300.0], [x, 400.0, 100.0], [x, -150.0, 100.0]]]),
        thickness: 25.4,
        faces: [0, 0],
    };
    plates.push(side(-12.7, "Left"));
    plates.push(side(212.7, "Right"));
    join_midplates(&mut plates, 0.75);
    let outlines: Vec<Outline> = plates.iter().map(|m| m.outline.clone()).collect();
    let c = complex(&outlines);
    // Every curve of the bend is shared: the two tangent lines with the top and the flange, the two
    // end arcs with the side panels' pieces.
    let bend = c.plates.iter().position(|p| p.curved()).unwrap();
    for k in c.curves.iter().filter(|k| k.plates.contains(&bend)) {
        assert!(k.plates.len() >= 2, "a curve of the bend is free: {:?}", k.points.first());
    }
    let m = mesh_plates(&c, &UniformSize(10.0), &ShellOptions::default()).unwrap();
    check_planes(&c, &m);
    // T joints along the seam: the panel's two pieces and the bend (or a flat).
    assert!(edge_uses(&m).values().all(|&u| u <= 3));
    assert!(edge_uses(&m).values().any(|&u| u == 3));
}

#[test]
fn a_side_panel_following_a_rolled_plates_profile_joins_it_round_the_bend() {
    use crate::shellfaces::midsurface::{MidPlate, join_midplates, sheet_midplates};
    let (ri, ro) = (49.6, 75.0);
    let s = rolled_plate(300.0, 20.0, 200.0, ri, ro, 18);
    let mut plates = sheet_midplates(&s, &[], "Top", 10.0).unwrap();
    // A side panel on each end whose outline is the plate's outer profile: its top edge on the
    // top's outer skin, its corner round the outer radius, its front edge on the flange's outer skin.
    let side = |x: f64, name: &str| {
        let mut lp = vec![[x, 300.0, -20.0], [x, 300.0, ro]];
        lp.extend((0..=24).map(|i| (90.0 + 90.0 * i as f64 / 24.0).to_radians()).map(|t| [x, ro * t.cos(), ro * t.sin()]));
        lp.push([x, -ro, -20.0]);
        MidPlate { outline: outline(name, vec![lp]), thickness: 25.4, faces: [0, 0] }
    };
    plates.push(side(-12.7, "Left"));
    plates.push(side(212.7, "Right"));
    join_midplates(&mut plates, 0.75);
    let outlines: Vec<Outline> = plates.iter().map(|m| m.outline.clone()).collect();
    let c = complex(&outlines);
    let bend = c.plates.iter().position(|p| p.curved()).unwrap();
    let left = c.plates.iter().position(|p| p.name.starts_with("Left")).unwrap();
    for k in c.curves.iter().filter(|k| k.plates.contains(&bend)) {
        assert!(k.plates.len() >= 2, "a curve of the bend is free: {:?}", k.points.first());
    }
    assert!(c.curves.iter().any(|k| k.plates.contains(&bend) && k.plates.contains(&left)), "the bend's end joins the panel");
    let m = mesh_plates(&c, &UniformSize(10.0), &ShellOptions::default()).unwrap();
    check_planes(&c, &m);
    // L joints all round: no edge has more than two elements.
    assert!(edge_uses(&m).values().all(|&u| u <= 2));
}

#[test]
fn a_foot_that_would_cut_a_sliver_is_skipped_and_reported() {
    // A floor 300 × 200 with two walls standing on it 3 apart (x = 100 and 103): the second split
    // would leave a 3 wide strip, under the 5 asked for, so it is not made and is listed.
    let floor = outline("Floor", vec![vec![[0.0, 0.0, 0.0], [300.0, 0.0, 0.0], [300.0, 200.0, 0.0], [0.0, 200.0, 0.0]]]);
    let wall = |x: f64, name: &str| outline(name, vec![vec![[x, 0.0, 0.0], [x, 200.0, 0.0], [x, 200.0, 50.0], [x, 0.0, 50.0]]]);
    let (c, unjoined) = PlateComplex::from_outlines_with(&[floor, wall(100.0, "A"), wall(103.0, "B")], 1e-6, 5.0).unwrap();
    assert_eq!(c.skipped_feet.len(), 1, "{:?}", c.skipped_feet);
    assert!((c.skipped_feet[0].width - 3.0).abs() < 0.5, "{:?}", c.skipped_feet);
    assert_eq!(c.plates.iter().filter(|p| p.name.starts_with("Floor")).count(), 2);
    assert_eq!(unjoined.len(), 1, "the skipped foot is reported unjoined: {unjoined:?}");
    // Without the guard both splits are made.
    let (c, _) = PlateComplex::from_outlines(
        &[
            outline("Floor", vec![vec![[0.0, 0.0, 0.0], [300.0, 0.0, 0.0], [300.0, 200.0, 0.0], [0.0, 200.0, 0.0]]]),
            wall(100.0, "A"),
            wall(103.0, "B"),
        ],
        1e-6,
    )
    .unwrap();
    assert_eq!(c.plates.iter().filter(|p| p.name.starts_with("Floor")).count(), 3);
}

#[test]
fn a_plate_in_a_frame_reaches_both_side_panels_and_the_front() {
    use crate::shellfaces::midsurface::{MidPlate, join_midplates};
    // A shelf 25.4 thick (midplane z = 0) between two side panels and against a front panel, each
    // a half thickness away (12.7): its edges reach all three, its front corners where two meet.
    let mp = |name: &str, lp: Vec<[f64; 3]>| MidPlate { outline: outline(name, vec![lp]), thickness: 25.4, faces: [0, 0] };
    let mut plates = vec![
        mp("Shelf", vec![[0.0, 0.0, 0.0], [500.0, 0.0, 0.0], [500.0, 100.0, 0.0], [0.0, 100.0, 0.0]]),
        mp("Left", vec![[-12.7, -50.0, -200.0], [-12.7, 300.0, -200.0], [-12.7, 300.0, 200.0], [-12.7, -50.0, 200.0]]),
        mp("Right", vec![[512.7, -50.0, -200.0], [512.7, 300.0, -200.0], [512.7, 300.0, 200.0], [512.7, -50.0, 200.0]]),
        mp("Front", vec![[-50.0, -12.7, -200.0], [550.0, -12.7, -200.0], [550.0, -12.7, 200.0], [-50.0, -12.7, 200.0]]),
    ];
    join_midplates(&mut plates, 0.75);
    let lp = &plates[0].outline.loops[0];
    let (x0, x1) = lp.iter().fold((f64::INFINITY, f64::NEG_INFINITY), |(l, h), p| (l.min(p[0]), h.max(p[0])));
    let y0 = lp.iter().map(|p| p[1]).fold(f64::INFINITY, f64::min);
    assert!((x0 + 12.7).abs() < 1e-9 && (x1 - 512.7).abs() < 1e-9 && (y0 + 12.7).abs() < 1e-9, "{lp:?}");
}

#[test]
fn a_nearest_plane_join_does_not_collapse_a_narrow_strip() {
    use crate::shellfaces::midsurface::{MidPlate, join_midplates};
    let strip = outline("Strip", vec![vec![[0.0, 0.0, 0.0], [100.0, 0.0, 0.0], [100.0, 4.0, 0.0], [0.0, 4.0, 0.0]]]);
    let original = strip.loops.clone();
    let wall = outline("Wall", vec![vec![[-10.0, 2.0, -10.0], [110.0, 2.0, -10.0], [110.0, 2.0, 10.0], [-10.0, 2.0, 10.0]]]);
    let mut plates = vec![MidPlate { outline: strip, thickness: 1.0, faces: [0, 1] }, MidPlate { outline: wall, thickness: 8.0, faces: [0, 1] }];
    // Both long edges reach the same nearby plane, through the ordinary nearest-plane path,
    // not through the fallback for an outline whose original choices were all cancelled.
    join_midplates(&mut plates, 0.75);
    assert_eq!(plates[0].outline.loops, original, "a join must not erase the strip");
    assert!(PlateComplex::from_outlines(std::slice::from_ref(&plates[0].outline), 1e-6).is_ok());
}

#[test]
fn a_nearest_plane_join_does_not_collapse_a_cylindrical_strip() {
    use crate::shellfaces::midsurface::{MidPlate, join_midplates};
    let arc = |t: f64, z| [10.0 * t.cos(), 10.0 * t.sin(), z];
    let mut strip = outline("Bend", vec![vec![arc(0.0, 0.0), arc(0.8, 0.0), arc(0.8, 4.0), arc(0.0, 4.0)]]);
    strip.cylinder = Some(Cylinder { origin: [0.0; 3], axis: [0.0, 0.0, 1.0], radius: 10.0 });
    let original = strip.loops.clone();
    let wall = outline("Wall", vec![vec![[-20.0, -20.0, 2.0], [20.0, -20.0, 2.0], [20.0, 20.0, 2.0], [-20.0, 20.0, 2.0]]]);
    let mut plates = vec![MidPlate { outline: strip, thickness: 1.0, faces: [0, 1] }, MidPlate { outline: wall, thickness: 8.0, faces: [0, 1] }];
    join_midplates(&mut plates, 0.75);
    assert_eq!(plates[0].outline.loops, original, "a join must preserve the bend's unrolled area");
    assert!(PlateComplex::from_outlines(std::slice::from_ref(&plates[0].outline), 1e-6).is_ok());
}

#[test]
fn a_section_of_two_regions_makes_two_plates() {
    use crate::shellfaces::midsurface::{MidPlate, split_islands};
    let sq = |x0: f64, s: f64| vec![[x0, 0.0, 0.0], [x0 + s, 0.0, 0.0], [x0 + s, s, 0.0], [x0, s, 0.0]];
    let hole = vec![[3.0, 3.0, 0.0], [3.0, 5.0, 0.0], [5.0, 5.0, 0.0], [5.0, 3.0, 0.0]];
    let m = MidPlate { outline: outline("Tab", vec![sq(0.0, 10.0), sq(20.0, 6.0), hole]), thickness: 1.0, faces: [0, 1] };
    let parts = split_islands(m);
    assert_eq!(parts.len(), 2);
    assert_eq!((parts[0].outline.loops.len(), parts[1].outline.loops.len()), (2, 1), "the hole stays with the larger tab");
    assert_eq!(parts[0].outline.name, "Tab#0");
    let c = complex(&parts.iter().map(|p| p.outline.clone()).collect::<Vec<_>>());
    let mesh = mesh_plates(&c, &UniformSize(1.0), &ShellOptions::default()).unwrap();
    assert!((area(&mesh) - (100.0 + 36.0 - 4.0)).abs() < 1e-9);
}

#[test]
fn a_narrow_plate_gets_at_least_two_elements_across() {
    let strip = vec![outline("Strip", vec![vec![[0.0, 0.0, 0.0], [120.0, 0.0, 0.0], [120.0, 6.0, 0.0], [0.0, 6.0, 0.0]]])];
    let c = complex(&strip);
    let plain = mesh_plates(&c, &UniformSize(10.0), &ShellOptions::default()).unwrap();
    let capped = mesh_plates(&c, &UniformSize(10.0), &ShellOptions { min_across: 3, ..ShellOptions::default() }).unwrap();
    // Across the 6 mm: what the size gives unless asked; asked, at least three rows, while the long
    // sides keep the size's spacing.
    let rows = |m: &ShellMesh| m.nodes.iter().filter(|p| p[0] == 0.0).count() - 1;
    let along = |m: &ShellMesh| m.nodes.iter().filter(|p| p[1] == 0.0).count() - 1;
    assert!(rows(&capped) >= 3 && rows(&capped) > rows(&plain), "{} vs {}", rows(&capped), rows(&plain));
    assert_eq!(along(&capped), along(&plain));
    check_planes(&c, &capped);
}

#[test]
fn nearby_nodes_of_different_plates_are_merged_only_when_asked() {
    // Two coplanar squares side by side with a 0.05 gap: unjoined, so their facing edges have nodes
    // of their own; an equivalence of 0.1 merges each facing pair, and nothing within a square.
    let sq = |x0: f64| outline(&format!("S{x0}"), vec![vec![[x0, 0.0, 0.0], [x0 + 10.0, 0.0, 0.0], [x0 + 10.0, 10.0, 0.0], [x0, 10.0, 0.0]]]);
    let (c, _) = PlateComplex::from_outlines(&[sq(0.0), sq(10.05)], 1e-6).unwrap();
    let apart = mesh_plates(&c, &UniformSize(2.5), &ShellOptions::default()).unwrap();
    let merged = mesh_plates(&c, &UniformSize(2.5), &ShellOptions { equivalence: 0.1, ..ShellOptions::default() }).unwrap();
    assert_eq!(apart.merged, 0);
    assert_eq!(merged.merged, 5);
    assert_eq!(merged.nodes.len() + 5, apart.nodes.len());
    assert_eq!(merged.elements.len(), apart.elements.len());
    for e in &merged.elements {
        let mut u = e.clone();
        u.sort_unstable();
        u.dedup();
        assert_eq!(u.len(), e.len(), "an element lost a node: {e:?}");
    }
}

#[test]
fn a_slit_narrower_than_the_equivalence_is_closed() {
    // A 20 × 10 plate with a 0.05 wide slit from its top edge halfway down: the slit's two sides
    // have nodes of their own (one plate, no element across); merged, they are one seam.
    let lp = vec![
        [0.0, 0.0, 0.0],
        [20.0, 0.0, 0.0],
        [20.0, 10.0, 0.0],
        [10.025, 10.0, 0.0],
        [10.025, 5.0, 0.0],
        [9.975, 5.0, 0.0],
        [9.975, 10.0, 0.0],
        [0.0, 10.0, 0.0],
    ];
    let (c, _) = PlateComplex::from_outlines(&[outline("Slit", vec![lp])], 1e-6).unwrap();
    let open = mesh_plates(&c, &UniformSize(1.25), &ShellOptions::default()).unwrap();
    let closed = mesh_plates(&c, &UniformSize(1.25), &ShellOptions { equivalence: 0.1, ..ShellOptions::default() }).unwrap();
    assert!(closed.merged >= 4, "{}", closed.merged);
    assert_eq!(closed.nodes.len() + closed.merged, open.nodes.len());
}

mod pattern_search_precision {
    use crate::quality::QualityProfile;
    use crate::shellfaces::mesher::PlateGate;
    use crate::shellfaces::optimize::{Gate, OptimizeOptions, PlaneMesh, Verdict, optimize};

    fn star(offset: f64) -> PlaneMesh {
        // Independently constructed symmetric four-quad star. At its centre all four
        // Jacobians are just over 0.7; its acceptable basin is narrower than 0.015 h.
        let a = 0.766;
        PlaneMesh {
            nodes: vec![[1.0, 0.0], [a, a], [0.0, 1.0], [-a, a], [-1.0, 0.0], [-a, -a], [0.0, -1.0], [a, -a], [offset, 0.0]],
            quads: vec![[8, 0, 1, 2], [8, 2, 3, 4], [8, 4, 5, 6], [8, 6, 7, 0]],
            tris: Vec::new(),
            fixed: 8,
        }
    }

    fn options() -> OptimizeOptions {
        OptimizeOptions { smoothing_sweeps: 0, search_passes: 40, resplit_rounds: 0, max_triangles: 0 }
    }

    #[test]
    fn a_fine_search_resolves_a_narrow_hm_gate_basin() {
        let mut mesh = star(0.0015);
        let boundary = mesh.nodes[..mesh.fixed].to_vec();
        let r = optimize(&mut mesh, &PlateGate::Hm(QualityProfile::hm_4_9()), &|p| [p[0], p[1], 0.0], &options()).unwrap();
        assert_eq!(r.failing_before, 2);
        assert_eq!(r.failing_after, 0, "{r:?}");
        assert_eq!(&mesh.nodes[..mesh.fixed], boundary.as_slice());
        assert_eq!(mesh.quads.len(), 4);
        assert!(mesh.tris.is_empty());
    }

    struct SumTradeoff;
    impl Gate for SumTradeoff {
        fn quad(&self, p: &[[f64; 3]; 4]) -> Verdict {
            // The coarse stencil misses this small, continuous depression in summed
            // violation. Entering it would reduce that sum but turn one failure into two.
            let bump = (1.0 - ((p[0][0] - 0.005) / 0.005).abs()).max(0.0) * (1.0 - p[0][1].abs() / 0.005).max(0.0);
            let v = if p[1][0] > 0.5 {
                0.01 - 0.006 * bump
            } else if p[1][1] > 0.5 {
                0.001 * bump
            } else {
                0.0
            };
            Verdict { violation: v, margin: -v }
        }
        fn tri(&self, _: &[[f64; 3]; 3]) -> Verdict {
            Verdict { violation: f64::INFINITY, margin: f64::NEG_INFINITY }
        }
    }

    #[test]
    fn a_fine_search_does_not_trade_one_failure_for_two() {
        let mut mesh = star(0.0);
        let before = mesh.clone();
        let r = optimize(&mut mesh, &SumTradeoff, &|p| [p[0], p[1], 0.0], &options()).unwrap();
        assert_eq!((r.failing_before, r.failing_after), (1, 1));
        assert_eq!(mesh, before);
    }

    struct CountTradeoff;
    impl Gate for CountTradeoff {
        fn quad(&self, p: &[[f64; 3]; 4]) -> Verdict {
            let x = p[0][0];
            let v = if p[1][0] > 0.5 {
                0.001 + 0.1 * x.max(0.0)
            } else if p[1][1] > 0.5 {
                (0.001 - 0.04 * x).max(0.0)
            } else {
                0.0
            };
            Verdict { violation: v, margin: -v }
        }
        fn tri(&self, _: &[[f64; 3]; 3]) -> Verdict {
            Verdict { violation: f64::INFINITY, margin: f64::NEG_INFINITY }
        }
    }

    #[test]
    fn passing_an_element_takes_priority_over_summed_shortfall() {
        let mut mesh = star(0.0);
        let boundary = mesh.nodes[..mesh.fixed].to_vec();
        let r = optimize(&mut mesh, &CountTradeoff, &|p| [p[0], p[1], 0.0], &options()).unwrap();
        assert_eq!((r.failing_before, r.failing_after), (2, 1));
        let sum: f64 =
            mesh.quads.iter().map(|q| CountTradeoff.quad(&q.map(|n| [mesh.nodes[n as usize][0], mesh.nodes[n as usize][1], 0.0])).violation).sum();
        assert!(sum > 0.002, "the passing candidate deliberately has a larger sum");
        assert_eq!(&mesh.nodes[..mesh.fixed], boundary.as_slice());
    }

    struct InvalidShortcut;
    impl Gate for InvalidShortcut {
        fn quad(&self, p: &[[f64; 3]; 4]) -> Verdict {
            let v = if p[0][1] > 0.025 { 0.0 } else { 1.0 };
            Verdict { violation: v, margin: -v }
        }
        fn tri(&self, _: &[[f64; 3]; 3]) -> Verdict {
            Verdict { violation: f64::INFINITY, margin: f64::NEG_INFINITY }
        }
    }

    #[test]
    fn an_invalid_star_cannot_win_by_having_fewer_failures() {
        let mut mesh = star(0.0);
        mesh.nodes[2][1] = 0.02;
        mesh.nodes[6][1] = -0.02;
        // Convexity confines the centre to |x| + 50 |y| < 1. Every trial
        // the artificial gate would pass necessarily folds at least one cell.
        let before = mesh.clone();
        let r = optimize(&mut mesh, &InvalidShortcut, &|p| [p[0], p[1], 0.0], &options()).unwrap();
        assert_eq!((r.failing_before, r.failing_after), (4, 4));
        assert_eq!(mesh, before);
    }
}
