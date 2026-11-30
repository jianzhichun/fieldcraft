//! A plate meshed on its own (none of its curves shared with another plate): several layouts are
//! meshed and improved, and the one with the fewest elements failing the criteria is kept — the
//! whole plate with its region scheme, the plate cut along the extensions of its holes' edges,
//! ringed round its round holes (alone or with the extensions), cut along its medial axis
//! ([`super::decompose`]). Each layout's curves get their division
//! counts on their own (the plate's boundary belongs to it alone); an edge seed on a boundary curve
//! holds on every layout that keeps the curve whole.

use std::collections::BTreeMap;

use super::PlateComplex;
use super::decompose::{PlateBlocks, curve_polyline, extension_cuts, is_cut, layout, medial_cuts, ring_cuts};
use super::mesher::{PlateData, PlateGate, ShellOptions, count_failing, improve, plane_loops, scheme_name};
use super::optimize::ShapeGate;
use crate::hex::interval::Intervals;
use crate::hex::layered::PlaneField;
use crate::hex::region::{self, Scheme};
use crate::size::{SizeField, divide_polyline};
use crate::vec3::P;
use crate::{Error, Result};

type Q = [f64; 2];

/// A layout curve starts where its boundary curve does within this, relative to the coordinates.
const SAME_START: f64 = 1e-6; // unit-factors: relative to the coordinates
/// A layout point is a complex vertex within this, relative to the plate's extent.
const SAME_VERTEX: f64 = 1e-9; // unit-factors: relative to the plate's extent

/// The best layout's mesh of plate `p` of `complex`: `own[c]` is the seed on complex curve `c`,
/// `vertices` the complex's vertex nodes on the plate (plane point, node).
pub(super) fn mesh_standalone(
    complex: &PlateComplex,
    p: usize,
    field: &dyn SizeField,
    opts: &ShellOptions,
    own: &[Option<(usize, bool)>],
    vertices: &[(Q, u32)],
    gate: Option<&PlateGate>,
) -> Result<PlateData> {
    let plate = complex.plates.get(p).ok_or_else(|| Error::Failed("plate index".into()))?;
    let plane = PlaneField { field, frame: plate.frame, h: 0.0 };
    let loops = plane_loops(complex, plate);
    let uses: Vec<usize> = plate.loops.iter().flatten().map(|u| u.0).collect();
    let locked: Vec<bool> = uses.iter().map(|&c| own.get(c).copied().flatten().is_some()).collect();
    let mut candidates: Vec<(&'static str, Vec<Vec<Q>>)> = vec![("whole", Vec::new())];
    if opts.decompose {
        let grid = extension_cuts(&loops, &[]);
        if !grid.is_empty() {
            candidates.push(("grid", grid.clone()));
        }
        let (rings, _) = ring_cuts(&loops, &plane);
        if !rings.is_empty() {
            candidates.push(("rings", rings.clone()));
            let around = extension_cuts(&loops, &rings);
            if !around.is_empty() {
                candidates.push(("rings+grid", rings.into_iter().chain(around).collect()));
            }
        }
        match medial_cuts(&loops, &locked, &plane, &opts.quad) {
            Ok(m) if !m.is_empty() => candidates.push(("blocks", m)),
            Err(e) if e.is_limit() => return Err(e),
            _ => {}
        }
    }
    let mut best: Option<((usize, usize, usize), PlateData)> = None;
    let mut first_error = None;
    for (name, cuts) in candidates {
        let attempt = (|| -> Result<PlateData> {
            let b = layout(&loops, cuts)?;
            let (counts, seeds) = solve(&b, complex, plate, &uses, own, opts, field)?;
            let mut data = mesh_blocks(&b, &counts, &seeds, plate, &uses, opts, vertices, field)?;
            data.layout = name;
            match gate {
                Some(g) => improve(&mut data, plate, g, opts)?,
                None => count_failing(&mut data, plate, &PlateGate::Shape(ShapeGate::default())),
            }
            Ok(data)
        })();
        match attempt {
            Ok(data) => {
                let score = (data.failing_after, data.triangles, data.elements.len());
                if best.as_ref().is_none_or(|(s, _)| score < *s) {
                    best = Some((score, data));
                }
            }
            Err(e) if e.is_limit() => return Err(e),
            Err(e) => {
                first_error.get_or_insert(e);
            }
        }
    }
    match best {
        Some((_, data)) => Ok(data),
        None => Err(first_error.unwrap_or_else(|| Error::Failed("no layout of the plate meshed".into()))),
    }
}

/// The seed on arrangement curve `c` when it is a whole boundary curve with one: (seed, reversed
/// against the curve's direction in the arrangement).
fn seed_of(
    b: &PlateBlocks,
    c: usize,
    complex: &PlateComplex,
    plate: &super::Plate,
    uses: &[usize],
    own: &[Option<(usize, bool)>],
) -> Option<(usize, bool)> {
    let o = *b.origin.get(c)?;
    if is_cut(b, c) || b.origin.iter().filter(|&&x| x == o).count() != 1 {
        return None;
    }
    let k = *uses.get(o)?;
    let (s, rev) = own.get(k).copied().flatten()?;
    // The arrangement's curve runs as the complex curve does when it starts at its start.
    let start = complex.curves.get(k)?.points.first().map(|&p| plate.coords(p))?;
    let first = curve_polyline(b, c).first().copied()?;
    let same = libm::hypot(start[0] - first[0], start[1] - first[1]) <= SAME_START * libm::hypot(start[0], start[1]).max(1.0);
    Some((s, if same { rev } else { !rev }))
}

/// The division counts of a layout's curves: their goals, the seeds on whole boundary curves, the
/// region schemes' constraints; with the seeds conflicting, every region free.
fn solve(
    b: &PlateBlocks,
    complex: &PlateComplex,
    plate: &super::Plate,
    uses: &[usize],
    own: &[Option<(usize, bool)>],
    opts: &ShellOptions,
    field: &dyn SizeField,
) -> Result<(Vec<usize>, Vec<Option<(usize, bool)>>)> {
    // Short sides (no longer than one and a half plate widths) get at least `min_across`.
    let width = if opts.min_across > 0 { super::mesher::outer_width(complex, plate) } else { 0.0 };
    let mut goals = Vec::with_capacity(b.arr.curves.len());
    for c in 0..b.arr.curves.len() {
        let pts: Vec<P> = curve_polyline(b, c).iter().map(|&q| plate.point_at(q)).collect();
        let (goal, min) = crate::hex::curve_goal(field, &pts, opts.chordal_tolerance)?;
        let len: f64 = pts.windows(2).map(|w| crate::vec3::dist(w[0], w[1])).sum();
        let m = if opts.min_across > 0 && len <= super::mesher::SHORT_SIDE * width { opts.min_across } else { 0 };
        goals.push((goal.max(m as f64), min.max(m)));
    }
    let mine: Vec<Option<(usize, bool)>> = (0..b.arr.curves.len()).map(|c| seed_of(b, c, complex, plate, uses, own)).collect();
    let mut first_error = None;
    for structured in [true, false] {
        let schemes: Vec<Scheme> = (0..b.arr.regions.len())
            .map(|r| if structured && b.used.get(r).copied().unwrap_or(false) { region::classify(&region_polylines(b, r)) } else { Scheme::Free })
            .collect();
        // Seeds carry across the opposite sides of mapped pieces, as in the joined plates.
        let ties: Vec<[crate::seeds::Use; 2]> = b
            .arr
            .regions
            .iter()
            .zip(&schemes)
            .flat_map(|(reg, &scheme)| reg.loops.first().map(|lp| region::opposite_ties(lp, scheme)).unwrap_or_default())
            .collect();
        let carried = crate::seeds::carry(&mine, |_| true, &ties);
        let seeds: Vec<Option<(usize, bool)>> = mine.iter().zip(&carried).map(|(a, b)| a.or(*b)).collect();
        let mut ia = Intervals::default();
        for (c, &(goal, min)) in goals.iter().enumerate() {
            let v = ia.var(goal, min);
            if let Some(seed) = seeds.get(c).copied().flatten().and_then(|(s, _)| opts.seeds.get(s)) {
                ia.seed(v, seed);
            }
        }
        for (r, reg) in b.arr.regions.iter().enumerate() {
            if !b.used.get(r).copied().unwrap_or(false) {
                continue;
            }
            let vars: Vec<Vec<usize>> = reg.loops.iter().map(|lp| lp.iter().map(|u| u.0).collect()).collect();
            region::constrain(&mut ia, &vars, schemes.get(r).copied().unwrap_or(Scheme::Free));
        }
        match ia.solve() {
            Ok(counts) => return Ok((counts, seeds)),
            Err(e) => {
                first_error.get_or_insert(e);
            }
        }
    }
    Err(first_error.unwrap_or_else(|| Error::Failed("no division counts".into())))
}

/// A region's loops as oriented polylines of its curve uses.
fn region_polylines(b: &PlateBlocks, r: usize) -> Vec<Vec<Vec<Q>>> {
    b.arr
        .regions
        .get(r)
        .map(|reg| {
            reg.loops
                .iter()
                .map(|lp| {
                    lp.iter()
                        .map(|&(c, fwd)| {
                            let mut pts = curve_polyline(b, c);
                            if !fwd {
                                pts.reverse();
                            }
                            pts
                        })
                        .collect()
                })
                .collect()
        })
        .unwrap_or_default()
}

/// A layout meshed on its counts: every curve divided (seeded ones at their seed's spacing), each
/// region with its scheme. Nodes on the plate's boundary are fixed; points at the complex's vertices
/// take the vertices' nodes.
#[allow(clippy::too_many_arguments)]
fn mesh_blocks(
    b: &PlateBlocks,
    counts: &[usize],
    seeds: &[Option<(usize, bool)>],
    plate: &super::Plate,
    uses: &[usize],
    opts: &ShellOptions,
    vertices: &[(Q, u32)],
    field: &dyn SizeField,
) -> Result<PlateData> {
    let arr = &b.arr;
    let plane = PlaneField { field, frame: plate.frame, h: 0.0 };
    // Scratch nodes: (plane point, fixed, the complex node it is).
    let mut scratch: Vec<(Q, bool, u32)> = Vec::new();
    let make = |scratch: &mut Vec<(Q, bool, u32)>, q: Q, fixed: bool, owner: u32| -> u32 {
        scratch.push((q, fixed, owner));
        scratch.len() as u32 - 1
    };
    let scale = vertices.iter().fold(0.0f64, |m, (q, _)| m.max(q[0].abs()).max(q[1].abs())).max(1.0);
    let owner_at = |q: Q| vertices.iter().find(|(v, _)| libm::hypot(v[0] - q[0], v[1] - q[1]) <= SAME_VERTEX * scale).map_or(u32::MAX, |(_, n)| *n);
    let mut point_node: BTreeMap<usize, u32> = BTreeMap::new();
    let mut curve_nodes: Vec<Vec<u32>> = Vec::with_capacity(arr.curves.len());
    let mut curve_edges: Vec<(u32, u32, usize)> = Vec::new();
    let mut divisions: BTreeMap<usize, usize> = BTreeMap::new();
    for (c, cv) in arr.curves.iter().enumerate() {
        let n = counts.get(c).copied().ok_or_else(|| Error::Failed("a layout curve has no count".into()))?;
        let poly = curve_polyline(b, c);
        let p3: Vec<P> = poly.iter().map(|&q| plate.point_at(q)).collect();
        let divided = match seeds.get(c).copied().flatten().and_then(|(s, rev)| Some((opts.seeds.get(s)?, rev))) {
            Some((seed, rev)) => crate::seeds::place(&p3, &seed.fractions(n, rev))?,
            None => divide_polyline(field, &p3, n)?,
        };
        let pts: Vec<Q> = divided.into_iter().map(|p| plate.coords(p)).collect();
        let cut = is_cut(b, c);
        let last = pts.len().saturating_sub(1);
        let mut ids = Vec::with_capacity(pts.len());
        for (j, &q) in pts.iter().enumerate() {
            let end = if j == 0 {
                cv.points.first()
            } else if j == last {
                cv.points.last()
            } else {
                None
            };
            let id = match end {
                Some(&pid) => match point_node.get(&pid) {
                    Some(&id) => id,
                    None => {
                        let id = make(&mut scratch, q, true, owner_at(q));
                        point_node.insert(pid, id);
                        id
                    }
                },
                None => make(&mut scratch, q, !cut, u32::MAX),
            };
            ids.push(id);
        }
        if let Some(&curve) = b.origin.get(c).and_then(|&o| uses.get(o)) {
            for w in ids.windows(2) {
                curve_edges.push((w[0], w[1], curve));
            }
            *divisions.entry(curve).or_default() += n;
        }
        curve_nodes.push(ids);
    }
    let mut elements: Vec<Vec<u32>> = Vec::new();
    let mut names: Vec<&'static str> = Vec::new();
    let mut min_sj = f64::INFINITY;
    for (r, reg) in arr.regions.iter().enumerate() {
        if !b.used.get(r).copied().unwrap_or(false) {
            continue;
        }
        let mut loops_ids: Vec<Vec<u32>> = Vec::with_capacity(reg.loops.len());
        let mut starts: Vec<Vec<usize>> = Vec::with_capacity(reg.loops.len());
        for lp in &reg.loops {
            let mut ids: Vec<u32> = Vec::new();
            let mut st = Vec::with_capacity(lp.len());
            for &(c, fwd) in lp {
                st.push(ids.len());
                let mut seq = curve_nodes.get(c).cloned().unwrap_or_default();
                if !fwd {
                    seq.reverse();
                }
                seq.pop();
                ids.extend(seq);
            }
            loops_ids.push(ids);
            starts.push(st);
        }
        let at = |i: u32| scratch.get(i as usize).map(|s| s.0).unwrap_or_default();
        let loops: Vec<Vec<Q>> = loops_ids.iter().map(|l| l.iter().map(|&i| at(i)).collect()).collect();
        let scheme = region::classify(&region_polylines(b, r));
        let (m, used) = region::mesh(&loops, &starts, scheme, &plane, &opts.quad)?;
        let mut local: Vec<u32> = loops_ids.concat();
        if m.boundary_nodes != local.len() {
            return Err(Error::Failed("a piece's boundary changed".into()));
        }
        for q in m.nodes.iter().skip(m.boundary_nodes) {
            local.push(make(&mut scratch, *q, false, u32::MAX));
        }
        for q in &m.quads {
            elements.push(q.iter().map(|&i| local.get(i as usize).copied().unwrap_or(u32::MAX)).collect());
        }
        names.push(scheme_name(used));
        min_sj = min_sj.min(m.stats.min_scaled_jacobian);
    }
    // Fixed nodes first.
    let n = scratch.len();
    let mut order: Vec<usize> = (0..n).filter(|&i| scratch.get(i).is_some_and(|s| s.1)).collect();
    let fixed = order.len();
    order.extend((0..n).filter(|&i| scratch.get(i).is_some_and(|s| !s.1)));
    let mut remap = vec![u32::MAX; n];
    for (new, &old) in order.iter().enumerate() {
        if let Some(r) = remap.get_mut(old) {
            *r = new as u32;
        }
    }
    let re = |i: u32| remap.get(i as usize).copied().unwrap_or(u32::MAX);
    Ok(PlateData {
        nodes: order.iter().filter_map(|&i| scratch.get(i).map(|s| s.0)).collect(),
        owner: order.iter().filter_map(|&i| scratch.get(i).map(|s| s.2)).collect(),
        fixed,
        elements: elements.into_iter().map(|e| e.into_iter().map(re).collect()).collect(),
        schemes: names,
        min_scaled_jacobian: if min_sj.is_finite() { min_sj } else { 1.0 },
        curve_edges: curve_edges.into_iter().map(|(a, b, c)| (re(a), re(b), c)).collect(),
        divisions: divisions.into_iter().collect(),
        layout: "whole",
        failing_before: 0,
        failing_after: 0,
        triangles: 0,
        point_nodes: Vec::new(),
    })
}
