//! The shell mesher: division counts for every curve together, each curve divided once in 3D,
//! each plate meshed in its plane on those nodes (see the module docs of [`super`]).

use std::collections::BTreeMap;

use fieldcraft_model::ElementKind;

use super::PlateComplex;
use super::optimize::{Gate, OptimizeOptions, PlaneMesh, ShapeGate, optimize};
use crate::hex::interval::Intervals;
use crate::hex::region::{self, Scheme};
use crate::quad::{QuadOptions, free_tri_mesh};
use crate::seeds::EdgeSeed;
use crate::size::{SizeField, divide_polyline};
use crate::vec3::P;
use crate::{Error, Result};

type Q = [f64; 2];

/// The acceptance criteria a plate's mesh is improved against.
#[derive(Debug, Clone, Copy, PartialEq)]
pub enum Criteria {
    /// Corner angles and edge ratios ([`ShapeGate`]).
    Shape(ShapeGate),
    /// The hm-4.9 profile of the quality module ([`crate::quality::QualityProfile::hm_4_9`]).
    Hm49,
}

/// Improvement of a plate's mesh: the criteria and the bounds.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Improvement {
    pub criteria: Criteria,
    pub options: OptimizeOptions,
}

/// A gate on a plate's own criteria.
pub(super) enum PlateGate {
    Shape(ShapeGate),
    Hm(crate::quality::QualityProfile),
}

impl PlateGate {
    fn of(criteria: Criteria) -> PlateGate {
        match criteria {
            Criteria::Shape(g) => PlateGate::Shape(g),
            Criteria::Hm49 => PlateGate::Hm(crate::quality::QualityProfile::hm_4_9()),
        }
    }
}

impl Gate for PlateGate {
    fn quad(&self, p: &[P; 4]) -> super::optimize::Verdict {
        match self {
            PlateGate::Shape(g) => g.quad(p),
            PlateGate::Hm(profile) => profile.quad(p),
        }
    }

    fn tri(&self, p: &[P; 3]) -> super::optimize::Verdict {
        match self {
            PlateGate::Shape(g) => g.tri(p),
            PlateGate::Hm(profile) => profile.tri(p),
        }
    }
    fn quad_constraints(&self, p: &[P; 4]) -> Option<Vec<f64>> {
        match self {
            PlateGate::Shape(_) => None,
            PlateGate::Hm(profile) => Gate::quad_constraints(profile, p),
        }
    }
    fn tri_constraints(&self, p: &[P; 3]) -> Option<Vec<f64>> {
        match self {
            PlateGate::Shape(_) => None,
            PlateGate::Hm(profile) => profile.tri_constraints(p),
        }
    }
}

/// What the shell mesher takes besides the plates and the size field.
#[derive(Debug, Clone, PartialEq)]
pub struct ShellOptions {
    /// `Quad4` (all quadrilaterals) or `Tri3`.
    pub kind: ElementKind,
    /// Limits and smoothing of the planar meshers.
    pub quad: QuadOptions,
    /// Edge seeds, matched to the curves by position within `seed_tolerance`.
    pub seeds: Vec<EdgeSeed>,
    pub seed_tolerance: f64,
    /// How far a curve's polyline may lie from the exact curve: it sets the fewest divisions a
    /// curved curve gets (0: an exact polyline, 22.5° per element at most).
    pub chordal_tolerance: f64,
    /// The most elements of the whole mesh.
    pub max_elements: usize,
    /// Cut each plate into pieces a structured scheme fits ([`super::decompose`]); default true for
    /// quadrilaterals.
    pub decompose: bool,
    /// Improve each plate under these acceptance criteria ([`super::optimize`]); `None` leaves the
    /// planar meshers' result.
    pub improve: Option<Improvement>,
    /// A plate that cannot be meshed is left out and listed ([`ShellMesh::failed`]) instead of
    /// failing the whole mesh; its neighbours keep the nodes of the curves they share with it.
    pub skip_failed: bool,
    /// At least this many divisions on each plate's short sides (no longer than one and a half times
    /// its width), so a narrow plate has that many elements across; 0 asks nothing.
    pub min_across: usize,
    /// Nodes closer than this that no element shares are merged after meshing (the equivalence an
    /// analyst runs on joined parts): across plates, and across a plate's own slits; 0 merges none.
    pub equivalence: f64,
}

impl Default for ShellOptions {
    fn default() -> Self {
        ShellOptions {
            kind: ElementKind::Quad4,
            quad: QuadOptions::default(),
            seeds: Vec::new(),
            seed_tolerance: 0.0,
            chordal_tolerance: 0.0,
            max_elements: fieldcraft_model::MAX_ELEMENTS,
            decompose: true,
            improve: None,
            skip_failed: false,
            min_across: 0,
            equivalence: 0.0,
        }
    }
}

/// How one plate was meshed.
#[derive(Debug, Clone, PartialEq)]
pub struct PlateReport {
    /// How it was laid out: `whole`, `grid` (cut along its holes' edges) or `blocks` (medial-axis
    /// cuts); only a plate meshed on its own is cut.
    pub layout: &'static str,
    /// The schemes of its pieces (`mapped`, `triangle`, `annulus`, `disk`, `free` for
    /// quadrilaterals; `delaunay` for triangles), the commonest first.
    pub schemes: Vec<&'static str>,
    pub elements: usize,
    /// The smallest corner scaled Jacobian of its quadrilaterals in its plane (1 for triangles),
    /// as the planar meshers made them.
    pub min_scaled_jacobian: f64,
    /// With improvement: the elements failing the criteria before and after, and the triangles it
    /// made.
    pub failing_before: usize,
    pub failing_after: usize,
    pub triangles: usize,
}

/// A shell mesh of a plate complex.
#[derive(Debug, Clone, PartialEq)]
pub struct ShellMesh {
    pub kind: ElementKind,
    pub nodes: Vec<[f64; 3]>,
    /// Counterclockwise about their plate's normal, in the model's node order: of `kind`, or
    /// three-node triangles improvement made in a quadrilateral mesh.
    pub elements: Vec<Vec<u32>>,
    /// The plate of each element.
    pub plate_of: Vec<usize>,
    /// Element edges on a curve: (element, edge number from 1 in the kind's edge order, curve).
    pub edges: Vec<(usize, u8, usize)>,
    /// The node at each vertex of the complex: (node, vertex).
    pub vertex_nodes: Vec<(u32, u32)>,
    /// The node at each hard point: (node, point index in the complex's order).
    pub point_nodes: Vec<(u32, usize)>,
    /// The division count of each curve.
    pub divisions: Vec<usize>,
    pub plates: Vec<PlateReport>,
    /// With `skip_failed`: the plates left out, and why.
    pub failed: Vec<(usize, Error)>,
    /// Nodes merged by the equivalence.
    pub merged: usize,
}

pub(super) fn scheme_name(s: Scheme) -> &'static str {
    match s {
        Scheme::Mapped(_) => "mapped",
        Scheme::Triangle(_) => "triangle",
        Scheme::Annulus => "annulus",
        Scheme::Disk => "disk",
        Scheme::Free => "free",
    }
}

/// A plate's loops as oriented polylines of curve uses in its plane coordinates.
pub(super) fn plane_loops(complex: &PlateComplex, plate: &super::Plate) -> Vec<Vec<Vec<Q>>> {
    plate
        .loops
        .iter()
        .map(|l| {
            l.iter()
                .map(|&(c, fwd)| complex.curves.get(c).map(|x| x.oriented(fwd)).unwrap_or_default().into_iter().map(|p| plate.coords(p)).collect())
                .collect()
        })
        .collect()
}

/// One plate's mesh in its plane: the nodes that may not move come first; each node either is a
/// node of the complex already made (`owner`) or is made here.
pub(super) struct PlateData {
    pub nodes: Vec<Q>,
    pub owner: Vec<u32>,
    pub fixed: usize,
    pub elements: Vec<Vec<u32>>,
    pub schemes: Vec<&'static str>,
    pub min_scaled_jacobian: f64,
    /// Element edges on the complex's curves (local node pairs, curve) the global chains do not
    /// give: a plate meshed on its own divides its boundary itself.
    pub curve_edges: Vec<(u32, u32, usize)>,
    /// Its own division of complex curves (curve, count), for the report.
    pub divisions: Vec<(usize, usize)>,
    pub layout: &'static str,
    pub failing_before: usize,
    pub failing_after: usize,
    /// Elements with an out-of-range edge after the Hm length repair; kept apart from shape.
    pub length_failing: usize,
    pub triangles: usize,
    /// The local node at each hard point: (node, point index).
    pub point_nodes: Vec<(u32, usize)>,
}

/// Improve a plate's mesh in place under `gate` ([`super::optimize`]).
pub(super) fn improve(data: &mut PlateData, plate: &super::Plate, gate: &PlateGate, opts: &ShellOptions) -> Result<()> {
    let Some(improvement) = &opts.improve else { return Ok(()) };
    let mut pm = PlaneMesh {
        nodes: data.nodes.clone(),
        quads: data.elements.iter().filter_map(|e| <[u32; 4]>::try_from(e.as_slice()).ok()).collect(),
        tris: data.elements.iter().filter_map(|e| <[u32; 3]>::try_from(e.as_slice()).ok()).collect(),
        fixed: data.fixed,
    };
    let lift = |q: Q| plate.point_at(q);
    let r = optimize(&mut pm, gate as &dyn Gate, &lift, &improvement.options)?;
    data.failing_before = r.failing_before;
    data.failing_after = r.failing_after;
    if let PlateGate::Hm(profile) = gate {
        use fieldcraft_model::units::{Quantity, Typed, geometry_amount};
        // Profiles store metres; plate coordinates use the documented geometry frame.
        let bounds = [profile.length_min, profile.length_max].map(|v| geometry_amount(Quantity::Length, Typed::new(v, "m")));
        let lengths = super::optimize::optimize_lengths(&mut pm, gate, &lift, bounds, improvement.options.search_passes)?;
        // Length counts remain separate: never add them to the existing shape report.
        data.failing_after = lengths.shape_failing_after;
        data.length_failing = lengths.failing_after;
    }
    data.triangles = r.triangles;
    data.nodes = pm.nodes;
    data.elements = pm.quads.iter().map(|q| q.to_vec()).chain(pm.tris.iter().map(|t| t.to_vec())).collect();
    Ok(())
}

/// A side of a plate no longer than this many plate widths is a short side.
pub(super) const SHORT_SIDE: f64 = 1.5;

/// The width of a plate's outline: twice its outer loop's area over its outer perimeter (a strip's
/// width; half a square's side).
pub(super) fn outer_width(complex: &PlateComplex, plate: &super::Plate) -> f64 {
    let loops = plane_loops(complex, plate);
    let Some(outer) = loops.first() else { return 0.0 };
    let pts: Vec<Q> = outer.iter().flat_map(|c| c.iter().take(c.len().saturating_sub(1)).copied()).collect();
    let n = pts.len();
    if n < 3 {
        return 0.0;
    }
    let area = 0.5 * (0..n).map(|i| pts[i][0] * pts[(i + 1) % n][1] - pts[(i + 1) % n][0] * pts[i][1]).sum::<f64>().abs();
    let perimeter: f64 = outer.iter().flat_map(|c| c.windows(2)).map(|w| libm::hypot(w[1][0] - w[0][0], w[1][1] - w[0][1])).sum();
    if perimeter > 0.0 { 2.0 * area / perimeter } else { 0.0 }
}

/// A curve of a cylinder plate is a polyline of chords; its division's inner nodes go onto the
/// cylinder (radially), unless that would take one off another plate of the curve (a plane cutting
/// the cylinder obliquely), so the arc's nodes lie on it exactly.
fn snap_onto_cylinders(complex: &PlateComplex, curve: &super::ShellCurve, pts: &mut [P]) {
    let plates: Vec<&super::Plate> = curve.plates.iter().filter_map(|&p| complex.plates.get(p)).collect();
    let Some(cyl) = plates.iter().find(|p| p.curved()) else { return };
    let length: f64 = curve.points.windows(2).map(|w| crate::vec3::dist(w[0], w[1])).sum();
    let tol = SNAP_SLACK * length;
    let n = pts.len();
    for p in pts.iter_mut().take(n.saturating_sub(1)).skip(1) {
        let q = cyl.onto(*p);
        if plates.iter().all(|other| other.off_surface(q) <= other.off_surface(*p) + tol) {
            *p = q;
        }
    }
}

/// A curve given more than this many times its goal divisions by the joint count solve (and at
/// least [`BLOWUP_MIN`]) means its structured plates' sides contradict each other.
const BLOWUP: f64 = 4.0;
const BLOWUP_MIN: usize = 20;
/// The most rounds of meshing such plates free and solving again.
const MAX_BLOWUP_ROUNDS: usize = 4;

/// How much farther off another plate a node may go when it is put on a cylinder, relative to the
/// curve's length (rounding only).
const SNAP_SLACK: f64 = 1e-9; // unit-factors: relative to the curve's length

/// Count the elements failing `gate` (the plate is left as it is).
pub(super) fn count_failing(data: &mut PlateData, plate: &super::Plate, gate: &PlateGate) {
    let at = |k: u32| plate.point_at(data.nodes.get(k as usize).copied().unwrap_or_default());
    let failing = data
        .elements
        .iter()
        .filter(|e| match e.as_slice() {
            [a, b, c, d] => gate.quad(&[at(*a), at(*b), at(*c), at(*d)]).violation > 0.0,
            [a, b, c] => gate.tri(&[at(*a), at(*b), at(*c)]).violation > 0.0,
            _ => false,
        })
        .count();
    data.failing_before = failing;
    data.failing_after = failing;
}

/// Whether a free remesh is strictly better than the structured mesh: shape failures first
/// (never spent for lengths), then length failures, then element count. Used only where a
/// restored plate's layout is compared, but the ordering itself is general and pinned by test.
pub(super) fn prefer_free(structured: &PlateData, free: &PlateData) -> bool {
    (free.failing_after, free.length_failing, free.elements.len()) < (structured.failing_after, structured.length_failing, structured.elements.len())
}

/// Mesh every plate of `complex` with elements of `opts.kind` sized by `field`, conforming on the
/// curves the plates share.
pub fn mesh_plates(complex: &PlateComplex, field: &dyn SizeField, opts: &ShellOptions) -> Result<ShellMesh> {
    let quads = match opts.kind {
        ElementKind::Quad4 => true,
        ElementKind::Tri3 => false,
        k => return Err(Error::Unsupported(format!("shell meshes of {} elements (quad4 and tri3 are)", k.name()))),
    };
    let polylines: Vec<Vec<P>> = complex.curves.iter().map(|c| c.points.clone()).collect();
    let own = crate::seeds::match_curves(&opts.seeds, &polylines, opts.seed_tolerance)?;
    // A plate meshed on its own (no curve shared) chooses its layout and counts by itself
    // ([`super::standalone`]); the joined plates' counts are chosen together.
    let standalone: Vec<bool> = complex
        .plates
        .iter()
        .enumerate()
        .map(|(p, plate)| {
            quads && plate.points.is_empty() && plate.loops.iter().flatten().all(|&(c, _)| complex.curves.get(c).is_some_and(|x| x.plates == [p]))
        })
        .collect();
    // At least `min_across` divisions on a plate's short sides: outer-loop curves no longer than one
    // and a half times the plate's width (twice its outer area over its outer perimeter). Only those
    // curves: a narrow plate's long sides, shared with a panel, keep the panel's spacing.
    let mut short_min = vec![0usize; polylines.len()];
    if opts.min_across > 0 {
        for plate in &complex.plates {
            let w = outer_width(complex, plate);
            for &(c, _) in plate.loops.first().map(Vec::as_slice).unwrap_or(&[]) {
                let len: f64 = polylines.get(c).map(|p| p.windows(2).map(|w| crate::vec3::dist(w[0], w[1])).sum()).unwrap_or(0.0);
                if len <= SHORT_SIDE * w
                    && let Some(m) = short_min.get_mut(c)
                {
                    *m = (*m).max(opts.min_across);
                }
            }
        }
    }
    // Minimum edge length of the acceptance criteria, in the geometry frame; a curve's
    // divisions are capped so its spacing cannot fall below it (unless a mapped/tied
    // constraint needs more, in which case the cap is released per curve by the solver).
    let min_edge = opts.improve.map(|i| i.criteria).and_then(|criteria| match criteria {
        Criteria::Hm49 => {
            use fieldcraft_model::units::{Quantity, Typed, geometry_amount};
            Some(geometry_amount(Quantity::Length, Typed::new(crate::quality::QualityProfile::hm_4_9().length_min, "m")))
        }
        Criteria::Shape(_) => None,
    });
    let mut goals = Vec::with_capacity(polylines.len());
    for (c, poly) in polylines.iter().enumerate() {
        let (goal, min) = crate::hex::curve_goal(field, poly, opts.chordal_tolerance)?;
        let m = short_min.get(c).copied().unwrap_or(0);
        goals.push((goal.max(m as f64), min.max(m)));
    }

    // 1. Division counts of the joined plates' curves. A seed's count (and spacing) carries across
    // the opposite sides of mapped plates to unseeded curves ([`crate::seeds::carry`]); when the
    // seeds still conflict with a plate's structured scheme, the plates on seeded curves are meshed
    // free instead, once.
    let schemes: Vec<Scheme> = complex
        .plates
        .iter()
        .zip(&standalone)
        .map(|(plate, &alone)| if quads && !alone { region::classify(&plane_loops(complex, plate)) } else { Scheme::Free })
        .collect();
    let classified = schemes.clone();
    let base = solve_counts(complex, opts, &goals, &classified, &standalone, &own, quads, &[])?;
    let mut counts = base.counts;
    let mut carried = base.carried;
    let mut schemes = base.schemes;
    let mut restored = base.restored;
    let mut gate_outcome = if phase2_enabled()
        && let Some(ia) = &base.ia
    {
        phase2_gate(
            complex,
            field,
            opts,
            &goals,
            min_edge,
            &polylines,
            &classified,
            &standalone,
            &own,
            quads,
            ia,
            &mut counts,
            &mut carried,
            &mut schemes,
            &mut restored,
        )
    } else {
        None
    };
    // 2. Curves divided once (see [`build_chains`]); the phase-2 gate may replace the counts
    // with a candidate that is better under the set-total standard before this build.
    loop {
        let built = build_chains(complex, field, opts, &counts, &own, &carried)?;
        let mut nodes: Vec<P> = built.nodes;
        let chains: Vec<Vec<u32>> = built.chains;
        let chain_points: Vec<Vec<P>> = built.points;
        let vertex_node = built.vertices;
        let mut on_curve: BTreeMap<(u32, u32), usize> = BTreeMap::new();
        for (c, chain) in chains.iter().enumerate() {
            if complex.curves.get(c).is_some_and(|x| x.plates.iter().any(|&p| standalone.get(p).copied().unwrap_or(false))) {
                continue;
            }
            for w in chain.windows(2) {
                on_curve.insert((w[0].min(w[1]), w[0].max(w[1])), c);
            }
        }
        let mut divisions: Vec<usize> = counts.iter().take(complex.curves.len()).copied().collect();

        // 3. Each plate in its plane.
        let gate = opts.improve.map(|i| PlateGate::of(i.criteria));
        let mut elements: Vec<Vec<u32>> = Vec::new();
        let mut plate_of = Vec::new();
        let mut reports = Vec::with_capacity(complex.plates.len());
        let mut point_nodes: Vec<(u32, usize)> = Vec::new();
        let mut failed: Vec<(usize, Error)> = Vec::new();
        for (p, plate) in complex.plates.iter().enumerate() {
            let fail = |e: Error| if e.is_limit() { e } else { Error::failed(crate::message![format!("plate `{}`: ", plate.name)].then(e.detail())) };
            let made: Result<PlateData> = (|| -> Result<PlateData> {
                Ok(if standalone.get(p).copied().unwrap_or(false) {
                    let mut vertices: Vec<(Q, u32)> = Vec::new();
                    for &(c, _) in plate.loops.iter().flatten() {
                        let (Some(chain), Some(pts)) = (chains.get(c), chain_points.get(c)) else { continue };
                        for (node, pt) in [(chain.first(), pts.first()), (chain.last(), pts.last())] {
                            if let (Some(&n), Some(&p3)) = (node, pt) {
                                vertices.push((plate.coords(p3), n));
                            }
                        }
                    }
                    let d = super::standalone::mesh_standalone(complex, p, field, opts, &own, &vertices, gate.as_ref()).map_err(fail)?;
                    for &(c, n) in &d.divisions {
                        if let Some(slot) = divisions.get_mut(c) {
                            *slot = n;
                        }
                    }
                    d
                } else {
                    mesh_plate(
                        plate,
                        schemes[p],
                        &chains,
                        &chain_points,
                        field,
                        &opts.quad,
                        quads,
                        opts.decompose,
                        gate.as_ref(),
                        opts,
                        restored.get(p).copied().unwrap_or(false),
                    )
                    .map_err(fail)?
                })
            })();
            let data = match made {
                Ok(d) => d,
                Err(e) if opts.skip_failed && !e.is_limit() => {
                    failed.push((p, e));
                    reports.push(PlateReport {
                        layout: "failed",
                        schemes: Vec::new(),
                        elements: 0,
                        min_scaled_jacobian: 0.0,
                        failing_before: 0,
                        failing_after: 0,
                        triangles: 0,
                    });
                    continue;
                }
                Err(e) => return Err(e),
            };
            // Nodes: the complex's ones it took, then the new ones on the plane.
            let mut referenced = vec![false; data.nodes.len()];
            for &k in data.elements.iter().flatten() {
                if let Some(u) = referenced.get_mut(k as usize) {
                    *u = true;
                }
            }
            let mut global: Vec<u32> = Vec::with_capacity(data.nodes.len());
            for (k, (&q, &owner)) in data.nodes.iter().zip(&data.owner).enumerate() {
                if owner != u32::MAX {
                    global.push(owner);
                } else if referenced.get(k).copied().unwrap_or(false) {
                    global.push(u32::try_from(nodes.len()).map_err(|_| Error::Limit("too many nodes".into()))?);
                    nodes.push(plate.point_at(q));
                } else {
                    global.push(u32::MAX);
                }
            }
            if elements.len() + data.elements.len() > opts.max_elements {
                return Err(Error::Limit(format!("the shell mesh would have more than {} elements", opts.max_elements)));
            }
            for &(k, index) in &data.point_nodes {
                if let Some(&g) = global.get(k as usize)
                    && g != u32::MAX
                {
                    point_nodes.push((g, index));
                }
            }
            for &(a, b, c) in &data.curve_edges {
                if let (Some(&ga), Some(&gb)) = (global.get(a as usize), global.get(b as usize))
                    && ga != u32::MAX
                    && gb != u32::MAX
                {
                    on_curve.insert((ga.min(gb), ga.max(gb)), c);
                }
            }
            for e in &data.elements {
                let list: Vec<u32> =
                    e.iter().map(|&k| global.get(k as usize).copied().ok_or_else(|| Error::Failed("node index".into()))).collect::<Result<_>>()?;
                if list.contains(&u32::MAX) {
                    return Err(fail(Error::Failed("an element refers to a node that was not made".into())));
                }
                elements.push(list);
                plate_of.push(p);
            }
            reports.push(PlateReport {
                layout: data.layout,
                schemes: data.schemes,
                elements: data.elements.len(),
                min_scaled_jacobian: data.min_scaled_jacobian,
                failing_before: data.failing_before,
                failing_after: data.failing_after,
                triangles: data.triangles,
            });
        }

        // Element edges on curves.
        let mut edges = Vec::new();
        for (e, list) in elements.iter().enumerate() {
            let kind = if list.len() == 3 { ElementKind::Tri3 } else { opts.kind };
            for (i, local) in kind.edges().iter().enumerate() {
                let (Some(&a), Some(&b)) = (local.first().and_then(|&x| list.get(x)), local.get(1).and_then(|&x| list.get(x))) else { continue };
                if let Some(&c) = on_curve.get(&(a.min(b), a.max(b))) {
                    edges.push((e, i as u8 + 1, c));
                }
            }
        }
        let vertex_nodes = vertex_node.iter().map(|(&v, &n)| (n, v)).collect();
        let mut mesh =
            ShellMesh { kind: opts.kind, nodes, elements, plate_of, edges, vertex_nodes, point_nodes, divisions, plates: reports, failed, merged: 0 };
        if opts.equivalence > 0.0 {
            mesh.merged = equivalence(&mut mesh, opts.equivalence, gate.as_ref());
        }
        compact(&mut mesh);
        if mesh.elements.iter().flatten().any(|&n| n as usize >= mesh.nodes.len()) {
            return Err(Error::Failed("a node index is out of range after compaction".into()));
        }
    // Delivery gate: the accepted counts must still meet the set-total standard on the
    // exported mesh (after node merging and renumbering), counted the way the deck is. When
    // they do not, deliver the ungated baseline mesh instead of refusing to deliver.
    let rejected = match &gate_outcome {
        Some(outcome) => !post_delivery_guard(&mesh, outcome, gate.as_ref())?,
        None => false,
    };
    if rejected {
        eprintln!("PHASE2 delivery guard REVERT: the gated mesh fails the set-total standard after node merging; rebuilding from the ungated baseline counts");
        let again = solve_counts(complex, opts, &goals, &classified, &standalone, &own, quads, &[])?;
        counts = again.counts;
        carried = again.carried;
        schemes = again.schemes;
        restored = again.restored;
        gate_outcome = None;
        continue;
    }
    return Ok(mesh);
    }
}

/// A whole plate meshed with its scheme (quadrilaterals) or Delaunay triangles on the complex's
/// divided curves; with `rings`, its round free holes ringed first ([`ringed_plate`]).
#[allow(clippy::too_many_arguments)]
struct Chains {
    nodes: Vec<P>,
    chains: Vec<Vec<u32>>,
    points: Vec<Vec<P>>,
    vertices: BTreeMap<u32, u32>,
}

struct Counts {
    counts: Vec<usize>,
    carried: Vec<Option<(usize, bool)>>,
    schemes: Vec<Scheme>,
    restored: Vec<bool>,
    ia: Option<Intervals>,
}

/// Choose the division counts of the joined plates' curves (see the comments inside); `caps`
/// holds (curve, maximum) pairs an experimental phase-2 candidate asks for.
#[allow(clippy::too_many_arguments)]
fn solve_counts(
    complex: &PlateComplex,
    opts: &ShellOptions,
    goals: &[(f64, usize)],
    initial_schemes: &[Scheme],
    standalone: &[bool],
    own: &[Option<(usize, bool)>],
    quads: bool,
    caps: &[(usize, usize)],
) -> Result<Counts> {
    let mut schemes = initial_schemes.to_vec();
    let mut retried = false;
    let mut blowups = 0usize;
    let (counts, carried, ia) = loop {
        let ties: Vec<[crate::seeds::Use; 2]> = complex
            .plates
            .iter()
            .zip(&schemes)
            .zip(standalone)
            .filter(|(_, alone)| !**alone)
            .flat_map(|((plate, &scheme), _)| plate.loops.first().map(|lp| region::opposite_ties(lp, scheme)).unwrap_or_default())
            .collect();
        let carried = crate::seeds::carry(own, |_| true, &ties);
        let seed_of = |c: usize| own.get(c).copied().flatten().or(carried.get(c).copied().flatten());
        let mut ia = Intervals::default();
        for (c, &(goal, min)) in goals.iter().enumerate() {
            let v = ia.var(goal, min);
            if let Some(seed) = seed_of(c).and_then(|(s, _)| opts.seeds.get(s)) {
                ia.seed(v, seed);
            }
            if let Some(&(_, max)) = caps.iter().find(|&&(k, _)| k == c) {
                ia.cap(v, max);
            }
        }
        for (p, ((plate, &scheme), &alone)) in complex.plates.iter().zip(&schemes).zip(standalone).enumerate() {
            if alone {
                continue;
            }
            let vars: Vec<Vec<usize>> = plate.loops.iter().map(|l| l.iter().map(|u| u.0).collect()).collect();
            if quads {
                region::constrain(&mut ia, &vars, scheme);
                // A free round hole of its own gets a multiple of four nodes (its ring's O-grid).
                if opts.decompose && matches!(scheme, Scheme::Free | Scheme::Annulus) {
                    for lp in plate.loops.iter().skip(1) {
                        if let [(c, _)] = lp.as_slice()
                            && complex.curves.get(*c).is_some_and(|x| x.closed() && x.plates == [p])
                        {
                            ia.multiple.push((vec![*c], 4));
                        }
                    }
                }
            } else {
                for l in vars {
                    ia.at_least.push((l, 3));
                }
            }
        }
        match ia.solve() {
            Ok(counts) => {
                // Structured plates whose sides are tied in a loop of near-contradictory equalities
                // (strips whose opposite sides are split at different points) can only be met with
                // counts far above their goals: those plates are meshed free instead, and the counts
                // are chosen again.
                let blown: Vec<usize> = (0..complex.curves.len())
                    .filter(|&c| {
                        let (Some(&n), Some(&(goal, _))) = (counts.get(c), goals.get(c)) else { return false };
                        seed_of(c).is_none() && n >= BLOWUP_MIN && n as f64 > BLOWUP * goal.max(1.0)
                    })
                    .collect();
                let mut demoted = false;
                if !blown.is_empty() && blowups < MAX_BLOWUP_ROUNDS {
                    for ((plate, scheme), &alone) in complex.plates.iter().zip(schemes.iter_mut()).zip(standalone) {
                        if !alone && *scheme != Scheme::Free && plate.loops.iter().flatten().any(|&(c, _)| blown.contains(&c)) {
                            *scheme = Scheme::Free;
                            demoted = true;
                        }
                    }
                }
                if !demoted {
                    break (counts, carried, ia);
                }
                blowups += 1;
            }
            Err(e) => {
                let mut demoted = false;
                for ((plate, scheme), &alone) in complex.plates.iter().zip(schemes.iter_mut()).zip(standalone) {
                    if !alone && *scheme != Scheme::Free && plate.loops.iter().flatten().any(|&(c, _)| seed_of(c).is_some()) {
                        *scheme = Scheme::Free;
                        demoted = true;
                    }
                }
                if retried || !demoted {
                    return Err(Error::Invalid(format!("the plates' edge divisions: {}", e.detail())));
                }
                retried = true;
            }
        }
    };

    // Releasing a structured plate to free escapes count contradictions; it does not ban the
    // scheme. When the final counts satisfy the initial_schemes scheme after all, restore it: the
    // release did nothing the counts still need, and leaving it free would silently replace a
    // strip's mapped layout with the free mesher's (worse on straight narrow strips).
    let mut restored = vec![false; complex.plates.len()];
    for (p, ((plate, scheme), &original)) in complex.plates.iter().zip(schemes.iter_mut()).zip(initial_schemes).enumerate() {
        if *scheme == Scheme::Free && original != Scheme::Free {
            let vars: Vec<Vec<usize>> = plate.loops.iter().map(|l| l.iter().map(|u| u.0).collect()).collect();
            if region::holds(original, &vars, &counts) {
                *scheme = original;
                if let Some(slot) = restored.get_mut(p) {
                    *slot = true;
                }
            }
        }
    }

    Ok(Counts { counts, carried, schemes, restored, ia: Some(ia) })
}

/// One non-standalone plate: its structured mesh, the Hm improvement, and the free retry on
/// the same boundary nodes. Shared by the main plate loop and the phase-2 dry-run so both
/// compare exactly the final plate path.
#[allow(clippy::too_many_arguments)]
fn mesh_plate(
    plate: &super::Plate,
    scheme: Scheme,
    chains: &[Vec<u32>],
    chain_points: &[Vec<P>],
    field: &dyn SizeField,
    quad: &QuadOptions,
    quads: bool,
    decompose: bool,
    gate: Option<&PlateGate>,
    opts: &ShellOptions,
    restored: bool,
) -> Result<PlateData> {
    let mut d = whole_plate(plate, &scheme, chains, chain_points, field, quad, quads, decompose)?;
    if let Some(g) = gate {
        improve(&mut d, plate, g, opts)?;
        // A structured plate is also meshed free on the same boundary nodes (its constraints
        // keep every loop even), improved, and kept when it fails less.
        if quads
            && (d.failing_after > 0 || (restored && d.length_failing > 0))
            && !matches!(scheme, Scheme::Free)
            && let Ok(mut free) = whole_plate(plate, &Scheme::Free, chains, chain_points, field, quad, quads, decompose)
            && improve(&mut free, plate, g, opts).is_ok()
            && prefer_free(&d, &free)
        {
            d = free;
        }
    }
    Ok(d)
}

/// What the phase-2 gate decided, for the post-assembly delivery check.
struct GateOutcome {
    union: Vec<usize>,
    before: (usize, usize),
    after: (usize, usize),
}

/// Phase-2 gating is on by default; `FIELDZ_PHASE2=0` (or `off`/`false`/`no`) disables it.
fn phase2_enabled() -> bool {
    match std::env::var("FIELDZ_PHASE2") {
        Ok(v) => !matches!(v.trim().to_ascii_lowercase().as_str(), "0" | "off" | "false" | "no"),
        Err(_) => true,
    }
}

/// Phase-2 candidate gate (on by default, `FIELDZ_PHASE2=0` disables): for every equality component that
/// holds an over-divided curve, choose the counts again with the whole component capped at
/// floor(length/min edge), dry-run mesh every plate sharing any changed curve with the current
/// and the candidate counts, and keep the candidate only when the set-total standard holds:
/// shape failures not up, length failures strictly down. One line per component goes to stderr.
#[allow(clippy::too_many_arguments)]
fn phase2_gate(
    complex: &PlateComplex,
    field: &dyn SizeField,
    opts: &ShellOptions,
    goals: &[(f64, usize)],
    min_edge: Option<f64>,
    polylines: &[Vec<P>],
    classified: &[Scheme],
    standalone: &[bool],
    own: &[Option<(usize, bool)>],
    quads: bool,
    ia: &Intervals,
    counts: &mut Vec<usize>,
    carried: &mut Vec<Option<(usize, bool)>>,
    schemes: &mut Vec<Scheme>,
    restored: &mut Vec<bool>,
) -> Option<GateOutcome> {
    use std::time::Instant;
    let min_edge = min_edge?;
    if !(min_edge > 0.0) {
        return None;
    }
    let n = complex.curves.len();
    let cap_of = |c: usize| -> usize {
        let len: f64 = polylines.get(c).map(|p| p.windows(2).map(|w| crate::vec3::dist(w[0], w[1])).sum()).unwrap_or(0.0);
        ((len / min_edge).floor() as usize).max(1)
    };
    let over: Vec<bool> = (0..n).map(|c| counts.get(c).copied().unwrap_or(0) > cap_of(c)).collect();
    if !over.iter().any(|&o| o) {
        eprintln!("PHASE2 no over-divided curves");
        return None;
    }
    // Components of the equality graph. A cap that breaks a parity loop's parity is released
    // by the solver; the component then settles at the current counts and shows no bind.
    let mut parent: Vec<usize> = (0..n).collect();
    fn find(p: &mut [usize], x: usize) -> usize {
        let mut r = x;
        while p[r] != r {
            r = p[r];
        }
        let mut c = x;
        while p[c] != c {
            let next = p[c];
            p[c] = r;
            c = next;
        }
        r
    }
    for (a, b) in &ia.equal {
        let all: Vec<usize> = a.iter().chain(b).copied().filter(|&x| x < n).collect();
        for &x in &all {
            for &y in &all {
                let (ra, rb) = (find(&mut parent, x), find(&mut parent, y));
                if ra != rb {
                    parent[ra] = rb;
                }
            }
        }
    }
    let mut groups: BTreeMap<usize, Vec<usize>> = BTreeMap::new();
    for (c, &o) in over.iter().enumerate() {
        if o {
            let r = find(&mut parent, c);
            groups.entry(r).or_default().push(c);
        }
    }
    // Try the components with the largest excess over their caps first: the likely wins come
    // early, and accepted components then block their own inverse variants below.
    let mut groups: Vec<(usize, Vec<usize>)> = groups.into_iter().collect();
    groups.sort_by_key(|(_, members)| std::cmp::Reverse(members.iter().map(|&c| counts[c].saturating_sub(cap_of(c))).sum::<usize>()));

    let gate = opts.improve.map(|i| PlateGate::of(i.criteria));
    let mut adopted: Vec<(usize, usize)> = Vec::new();
    let mut accepted_changed: Vec<usize> = Vec::new();
    let mut accepted_records: Vec<(usize, (usize, usize), (usize, usize), Vec<usize>)> = Vec::new();
    let mut accepted_plates: Vec<(usize, ((usize, usize), (usize, usize)))> = Vec::new();
    let mut accepted = 0usize;
    let mut examined = 0usize;
    let mut skipped = 0usize;
    let started = Instant::now();
    for (root, members) in groups {
        if examined >= 64 {
            skipped += 1;
            continue;
        }
        examined += 1;
        let at = Instant::now();
        let mut trial_caps = adopted.clone();
        for &c in &members {
            trial_caps.push((c, cap_of(c)));
        }
        let cand = match solve_counts(complex, opts, goals, classified, standalone, own, quads, &trial_caps) {
            Ok(c) => c,
            Err(_) => {
                eprintln!("PHASE2 group {root} members {} rejected: solve failed ({} ms)", members.len(), at.elapsed().as_millis());
                continue;
            }
        };
        let changed: Vec<usize> = (0..n).filter(|&c| cand.counts.get(c) != counts.get(c)).collect();
        if changed.is_empty() {
            eprintln!("PHASE2 group {root} members {} over {} rejected: no bind ({} ms)", members.len(), members.len(), at.elapsed().as_millis());
            continue;
        }
        // A candidate that moves a curve an accepted component settled would undo that
        // component (the solver has no reason to revisit it); skip it as already decided.
        if changed.iter().any(|c| accepted_changed.contains(c)) {
            skipped += 1;
            eprintln!(
                "PHASE2 group {root} members {} changed {} affected_skipped skipped: component accepted ({} ms)",
                members.len(),
                changed.len(),
                at.elapsed().as_millis()
            );
            continue;
        }
        let mut affected: Vec<usize> =
            changed.iter().flat_map(|&c| complex.curves.get(c).into_iter().flat_map(|x| x.plates.iter().copied())).collect();
        affected.sort_unstable();
        affected.dedup();
        if affected.iter().any(|&p| standalone.get(p).copied().unwrap_or(false)) {
            eprintln!("PHASE2 group {root} rejected: standalone plate in the affected set ({} ms)", at.elapsed().as_millis());
            continue;
        }
        let Ok(base_chains) = build_chains(complex, field, opts, counts, own, carried) else { continue };
        let Ok(cand_chains) = build_chains(complex, field, opts, &cand.counts, own, &cand.carried) else { continue };
        let mut sums = [(0usize, 0usize); 2];
        let mut plate_sums: BTreeMap<usize, ((usize, usize), (usize, usize))> = BTreeMap::new();
        let mut ok = true;
        for &p in &affected {
            let Some(plate) = complex.plates.get(p) else {
                ok = false;
                break;
            };
            let measure = |chains: &Chains, scheme: Scheme, restored_here: bool| -> Option<(usize, usize)> {
                let d = mesh_plate(
                    plate,
                    scheme,
                    &chains.chains,
                    &chains.points,
                    field,
                    &opts.quad,
                    quads,
                    opts.decompose,
                    gate.as_ref(),
                    opts,
                    restored_here,
                )
                .ok()?;
                Some((d.failing_after, d.length_failing))
            };
            let (Some(&bs), Some(&cs)) = (schemes.get(p), cand.schemes.get(p)) else {
                ok = false;
                break;
            };
            let Some(b) = measure(&base_chains, bs, restored.get(p).copied().unwrap_or(false)) else {
                ok = false;
                break;
            };
            let Some(c) = measure(&cand_chains, cs, cand.restored.get(p).copied().unwrap_or(false)) else {
                ok = false;
                break;
            };
            plate_sums.insert(p, (b, c));
            sums[0].0 += b.0;
            sums[0].1 += b.1;
            sums[1].0 += c.0;
            sums[1].1 += c.1;
        }
        if !ok {
            eprintln!("PHASE2 group {root} rejected: dry-run failed ({} ms)", at.elapsed().as_millis());
            continue;
        }
        let names: Vec<&str> = affected.iter().filter_map(|&p| complex.plates.get(p)).map(|p| p.name.as_str()).collect();
        if sums[1].0 <= sums[0].0 && sums[1].1 < sums[0].1 {
            for &c in &members {
                adopted.push((c, cap_of(c)));
            }
            *counts = cand.counts;
            *schemes = cand.schemes;
            *carried = cand.carried;
            *restored = cand.restored;
            accepted_changed.extend(changed.iter().copied());
            accepted_records.push((root, sums[0], sums[1], affected.clone()));
            for &p in &affected {
                if let Some(&bc) = plate_sums.get(&p) {
                    accepted_plates.push((p, bc));
                }
            }
            accepted += 1;
            eprintln!(
                "PHASE2 group {root} members {} changed {} affected {:?} shape {}->{} length {}->{} accept ({} ms)",
                members.len(),
                changed.len(),
                names,
                sums[0].0,
                sums[1].0,
                sums[0].1,
                sums[1].1,
                at.elapsed().as_millis()
            );
        } else {
            eprintln!(
                "PHASE2 group {root} members {} changed {} affected {:?} shape {}->{} length {}->{} reject: set-total ({} ms)",
                members.len(),
                changed.len(),
                names,
                sums[0].0,
                sums[1].0,
                sums[0].1,
                sums[1].1,
                at.elapsed().as_millis()
            );
        }
    }
    // Transactional decision guard on the pre-merge dry-run values recorded at acceptance
    // (nothing is meshed twice). The delivery-caliber check runs after assembly on the
    // exported elements and refuses the mesh there; see post_delivery_guard.
    if accepted > 0 {
        let mut per_plate: BTreeMap<usize, ((usize, usize), (usize, usize))> = BTreeMap::new();
        for &(p, bc) in &accepted_plates {
            per_plate.insert(p, bc);
        }
        let mut before = (0usize, 0usize);
        let mut after = (0usize, 0usize);
        for (b, c) in per_plate.values() {
            before.0 += b.0;
            before.1 += b.1;
            after.0 += c.0;
            after.1 += c.1;
        }
        for (root, b, c, _) in &accepted_records {
            eprintln!("PHASE2 final group {root} dry-run {b:?}->{c:?} (pre-merge)");
        }
        if after.0 <= before.0 && after.1 < before.1 {
            eprintln!("PHASE2 final guard pass (pre-merge): union {:?}->{:?}", before, after);
            eprintln!("PHASE2 done: examined {examined}, accepted {accepted}, skipped {skipped}, total {} ms", started.elapsed().as_millis());
            let mut union: Vec<usize> = per_plate.keys().copied().collect();
            union.sort_unstable();
            return Some(GateOutcome { union, before, after });
        }
        if let Ok(base) = solve_counts(complex, opts, goals, classified, standalone, own, quads, &[]) {
            *counts = base.counts;
            *schemes = base.schemes;
            *carried = base.carried;
            *restored = base.restored;
        }
        eprintln!("PHASE2 final guard REVERT (pre-merge): union {:?}->{:?} fails the standard", before, after);
    }
    eprintln!("PHASE2 done: examined {examined}, accepted {accepted}, skipped {skipped}, total {} ms", started.elapsed().as_millis());
    None
}

/// Divide every curve once at the assigned counts: a node per vertex, then each curve's
/// interior nodes. Shared by the main meshing pass and the phase-2 dry-run comparison.
fn build_chains(
    complex: &PlateComplex,
    field: &dyn SizeField,
    opts: &ShellOptions,
    counts: &[usize],
    own: &[Option<(usize, bool)>],
    carried: &[Option<(usize, bool)>],
) -> Result<Chains> {
    let mut nodes: Vec<P> = Vec::new();
    let mut vertex_node: BTreeMap<u32, u32> = BTreeMap::new();
    let mut node_of = |nodes: &mut Vec<P>, v: u32, p: P| -> Result<u32> {
        if let Some(&n) = vertex_node.get(&v) {
            return Ok(n);
        }
        let n = u32::try_from(nodes.len()).map_err(|_| Error::Limit("too many nodes".into()))?;
        nodes.push(p);
        vertex_node.insert(v, n);
        Ok(n)
    };
    let mut chains: Vec<Vec<u32>> = Vec::with_capacity(complex.curves.len());
    let mut chain_points: Vec<Vec<P>> = Vec::with_capacity(complex.curves.len());
    for (c, curve) in complex.curves.iter().enumerate() {
        let n = counts.get(c).copied().ok_or_else(|| Error::Failed("a curve has no division count".into()))?;
        let seed = own.get(c).copied().flatten().or(carried.get(c).copied().flatten()).and_then(|(s, rev)| Some((opts.seeds.get(s)?, rev)));
        let mut pts = match seed {
            Some((s, rev)) => crate::seeds::place(&curve.points, &s.fractions(n, rev))?,
            None => divide_polyline(field, &curve.points, n)?,
        };
        snap_onto_cylinders(complex, curve, &mut pts);
        let (Some(&first), Some(&last)) = (pts.first(), pts.last()) else {
            return Err(Error::Failed("an empty curve division".into()));
        };
        let mut chain = Vec::with_capacity(n + 1);
        chain.push(node_of(&mut nodes, curve.ends[0], first)?);
        for &p in pts.iter().take(n).skip(1) {
            chain.push(u32::try_from(nodes.len()).map_err(|_| Error::Limit("too many nodes".into()))?);
            nodes.push(p);
        }
        chain.push(node_of(&mut nodes, curve.ends[1], last)?);
        chains.push(chain);
        chain_points.push(pts);
    }
    Ok(Chains { nodes, chains, points: chain_points, vertices: vertex_node })
}

fn whole_plate(
    plate: &super::Plate,
    scheme: &Scheme,
    chains: &[Vec<u32>],
    chain_points: &[Vec<P>],
    field: &dyn SizeField,
    quad: &QuadOptions,
    quads: bool,
    rings: bool,
) -> Result<PlateData> {
    let mut owner: Vec<u32> = Vec::new();
    let mut loops2: Vec<Vec<Q>> = Vec::with_capacity(plate.loops.len());
    let mut starts: Vec<Vec<usize>> = Vec::with_capacity(plate.loops.len());
    for lp in &plate.loops {
        let mut ring2: Vec<Q> = Vec::new();
        let mut st = Vec::with_capacity(lp.len());
        for &(c, fwd) in lp {
            let (Some(chain), Some(pts)) = (chains.get(c), chain_points.get(c)) else {
                return Err(Error::Failed("curve index".into()));
            };
            st.push(ring2.len());
            let take = chain.len().saturating_sub(1);
            for j in 0..take {
                let idx = if fwd { j } else { take - j };
                owner.push(chain.get(idx).copied().unwrap_or(u32::MAX));
                ring2.push(plate.coords(pts.get(idx).copied().unwrap_or_default()));
            }
        }
        loops2.push(ring2);
        starts.push(st);
    }
    let plane = super::ChartField { field, plate };
    if quads && !plate.points.is_empty() {
        return patched_plate(plate, &loops2, &starts, &owner, &plane, quad);
    }
    if quads
        && rings
        && let Some(d) = ringed_plate(scheme, &loops2, &starts, &owner, &plane, quad)?
    {
        return Ok(d);
    }
    let (local, corners, used, sj): (Vec<Q>, Vec<Vec<u32>>, Vec<&'static str>, f64) = if quads {
        let (m, used) = region::mesh(&loops2, &starts, *scheme, &plane, quad)?;
        if m.boundary_nodes != owner.len() {
            return Err(Error::Failed("the mesher changed the plate's boundary".into()));
        }
        let sj = m.stats.min_scaled_jacobian;
        (m.nodes, m.quads.iter().map(|q| q.to_vec()).collect(), vec![scheme_name(used)], sj)
    } else {
        let m = free_tri_mesh(&loops2, &plane, quad)?;
        if m.boundary_nodes != owner.len() {
            return Err(Error::Failed("the mesher changed the plate's boundary".into()));
        }
        (m.nodes, m.triangles.iter().map(|t| t.to_vec()).collect(), vec!["delaunay"], 1.0)
    };
    let fixed = owner.len();
    owner.resize(local.len(), u32::MAX);
    Ok(PlateData {
        nodes: local,
        owner,
        fixed,
        elements: corners,
        schemes: used,
        min_scaled_jacobian: sj,
        curve_edges: Vec::new(),
        divisions: Vec::new(),
        layout: "whole",
        failing_before: 0,
        failing_after: 0,
        length_failing: 0,
        triangles: 0,
        point_nodes: Vec::new(),
    })
}

/// A plate whose round holes are ringed ([`super::decompose::ring_cuts`]): each ringed hole gets a
/// circle about it, one element out, with as many nodes as the hole, each on the radial line through
/// its hole node, and the ring between is one layer of quadrilaterals; the rest of the plate is
/// meshed on the circles as its holes. `None` when no hole is ringed or the rest does not mesh.
fn ringed_plate(
    scheme: &Scheme,
    loops2: &[Vec<Q>],
    starts: &[Vec<usize>],
    owner: &[u32],
    plane: &super::ChartField,
    quad: &QuadOptions,
) -> Result<Option<PlateData>> {
    // Rings only round a hole that is a single closed curve.
    let polylines: Vec<Vec<Vec<Q>>> = loops2.iter().map(|l| vec![l.iter().copied().chain(l.first().copied()).collect()]).collect();
    let (_, ringed) = super::decompose::ring_cuts(&polylines, plane);
    if !ringed.iter().any(|&r| r) {
        return Ok(None);
    }
    let mut mesh_loops: Vec<Vec<Q>> = Vec::with_capacity(loops2.len());
    let mut mesh_owner: Vec<u32> = Vec::with_capacity(owner.len());
    let mut hole_nodes: Vec<(Q, u32)> = Vec::new();
    // Annulus quads as (ring position in the mesh boundary, hole position in `hole_nodes`).
    let mut ring_quads: Vec<[(bool, usize); 4]> = Vec::new();
    let mut offset = 0usize;
    let mut boundary_len = 0usize;
    for (l, lp) in loops2.iter().enumerate() {
        let own = owner.get(offset..offset + lp.len()).ok_or_else(|| Error::Failed("loop owners".into()))?;
        offset += lp.len();
        let one_curve = starts.get(l).is_some_and(|st| st.len() == 1);
        if !one_curve || !ringed.get(l).copied().unwrap_or(false) || lp.len() < 4 {
            mesh_loops.push(lp.clone());
            mesh_owner.extend(own);
            boundary_len += lp.len();
            continue;
        }
        let n = lp.len() as f64;
        let c = [lp.iter().map(|p| p[0]).sum::<f64>() / n, lp.iter().map(|p| p[1]).sum::<f64>() / n];
        let r = lp.iter().map(|&p| libm::hypot(p[0] - c[0], p[1] - c[1])).sum::<f64>() / n;
        let h = plane.size([lp[0][0], lp[0][1], 0.0]);
        if !(h > 0.0 && r > 0.0) {
            return Ok(None);
        }
        let k = (r + h) / r;
        let ring: Vec<Q> = lp.iter().map(|&p| [c[0] + k * (p[0] - c[0]), c[1] + k * (p[1] - c[1])]).collect();
        let first_hole = hole_nodes.len();
        for (&p, &o) in lp.iter().zip(own) {
            hole_nodes.push((p, o));
        }
        let m = lp.len();
        for i in 0..m {
            let j = (i + 1) % m;
            ring_quads.push([(false, first_hole + i), (false, first_hole + j), (true, boundary_len + j), (true, boundary_len + i)]);
        }
        mesh_loops.push(ring);
        mesh_owner.extend(std::iter::repeat_n(u32::MAX, lp.len()));
        boundary_len += lp.len();
    }
    // The rest, its scheme from its own loops (straight-line polylines are enough to classify).
    let rest_polylines: Vec<Vec<Vec<Q>>> = mesh_loops.iter().map(|l| vec![l.iter().copied().chain(l.first().copied()).collect()]).collect();
    let rest_scheme = match scheme {
        Scheme::Free | Scheme::Annulus => region::classify(&rest_polylines),
        _ => return Ok(None),
    };
    let rest_scheme = if matches!(rest_scheme, Scheme::Annulus) && mesh_loops.len() == 2 { rest_scheme } else { Scheme::Free };
    let rest_starts: Vec<Vec<usize>> = mesh_loops.iter().zip(starts).map(|(_, st)| st.clone()).collect();
    let Ok((m, used)) = region::mesh(&mesh_loops, &rest_starts, rest_scheme, plane, quad) else { return Ok(None) };
    if m.boundary_nodes != boundary_len {
        return Ok(None);
    }
    // Nodes: the rest's boundary, the ringed holes' nodes, then the rest's interior.
    let nb = m.boundary_nodes;
    let nh = hole_nodes.len();
    let mut nodes: Vec<Q> = m.nodes.iter().take(nb).copied().collect();
    nodes.extend(hole_nodes.iter().map(|h| h.0));
    nodes.extend(m.nodes.iter().skip(nb).copied());
    let mut own: Vec<u32> = mesh_owner;
    own.extend(hole_nodes.iter().map(|h| h.1));
    own.resize(nodes.len(), u32::MAX);
    let shift = |i: u32| if (i as usize) < nb { i } else { i + nh as u32 };
    let mut elements: Vec<Vec<u32>> = m.quads.iter().map(|q| q.iter().map(|&i| shift(i)).collect()).collect();
    let pos = |(ring, i): (bool, usize)| if ring { i as u32 } else { (nb + i) as u32 };
    for q in &ring_quads {
        let mut e: Vec<u32> = q.iter().map(|&x| pos(x)).collect();
        // Counterclockwise in the plane.
        let pts: Vec<Q> = e.iter().map(|&i| nodes.get(i as usize).copied().unwrap_or_default()).collect();
        let area: f64 = (0..4).map(|a| pts[a][0] * pts[(a + 1) % 4][1] - pts[(a + 1) % 4][0] * pts[a][1]).sum();
        if area < 0.0 {
            e.reverse();
        }
        elements.push(e);
    }
    Ok(Some(PlateData {
        nodes,
        owner: own,
        // The rest's boundary (with the circles) and the holes stay put.
        fixed: nb + nh,
        elements,
        schemes: vec![scheme_name(used), "annulus"],
        min_scaled_jacobian: m.stats.min_scaled_jacobian,
        curve_edges: Vec::new(),
        divisions: Vec::new(),
        layout: "rings",
        failing_before: 0,
        failing_after: 0,
        length_failing: 0,
        triangles: 0,
        point_nodes: Vec::new(),
    }))
}

/// A plate with hard points: round each, a square two elements wide (the size at the point) with
/// the point at its centre, meshed as a 2 × 2 mapped patch whose middle node is the point (the
/// point and its eight neighbours: a 3 × 3 lattice); the rest of the plate is meshed on the squares
/// as holes. A point closer to the boundary or to another point than the square needs is an error.
fn patched_plate(
    plate: &super::Plate,
    loops2: &[Vec<Q>],
    starts: &[Vec<usize>],
    owner: &[u32],
    plane: &super::ChartField,
    quad: &QuadOptions,
) -> Result<PlateData> {
    let segments: Vec<(Q, Q)> =
        loops2.iter().flat_map(|l| (0..l.len()).filter_map(move |k| Some((*l.get(k)?, *l.get((k + 1) % l.len())?)))).collect();
    let mut mesh_loops: Vec<Vec<Q>> = loops2.to_vec();
    let mut mesh_starts: Vec<Vec<usize>> = starts.to_vec();
    let mut mesh_owner: Vec<u32> = owner.to_vec();
    let mut centres: Vec<(Q, usize)> = Vec::new();
    let mut squares: Vec<usize> = Vec::new(); // offset of each square's 8 nodes in the boundary
    for &(p3, index) in &plate.points {
        let q = plate.coords(p3);
        let a = plane.size([q[0], q[1], 0.0]);
        if !(a > 0.0 && a.is_finite()) {
            return Err(Error::Failed("no element size at a hard point".into()));
        }
        // Clear of the boundary and of the other squares by half an element beyond the square.
        let reach = a * std::f64::consts::SQRT_2 + 0.5 * a;
        let clear = segments.iter().all(|&(s, t)| segment_distance(q, s, t) > reach)
            && centres.iter().all(|(c, _)| (c[0] - q[0]).abs().max((c[1] - q[1]).abs()) > 2.0 * a + 0.5 * a);
        if !clear {
            return Err(Error::invalid(crate::message![
                format!("hard point {} of plate `{}` at ", index + 1, plate.name),
                crate::message::point(p3),
                " is too close to the plate's edge or to another point for its patch; use a smaller size there"
            ]));
        }
        squares.push(mesh_owner.len());
        let ring: Vec<Q> = [[-1.0, -1.0], [0.0, -1.0], [1.0, -1.0], [1.0, 0.0], [1.0, 1.0], [0.0, 1.0], [-1.0, 1.0], [-1.0, 0.0]]
            .iter()
            .map(|d: &[f64; 2]| [q[0] + a * d[0], q[1] + a * d[1]])
            .collect();
        mesh_loops.push(ring);
        mesh_starts.push(vec![0, 2, 4, 6]);
        mesh_owner.extend(std::iter::repeat_n(u32::MAX, 8));
        centres.push((q, index));
    }
    let (m, used) = region::mesh(&mesh_loops, &mesh_starts, Scheme::Free, plane, quad)?;
    let nb = m.boundary_nodes;
    if nb != mesh_owner.len() {
        return Err(Error::Failed("the mesher changed the plate's boundary".into()));
    }
    let nc = centres.len();
    let mut nodes: Vec<Q> = m.nodes.iter().take(nb).copied().collect();
    nodes.extend(centres.iter().map(|c| c.0));
    nodes.extend(m.nodes.iter().skip(nb).copied());
    let mut own = mesh_owner;
    own.resize(nodes.len(), u32::MAX);
    let shift = |i: u32| if (i as usize) < nb { i } else { i + nc as u32 };
    let mut elements: Vec<Vec<u32>> = m.quads.iter().map(|q| q.iter().map(|&i| shift(i)).collect()).collect();
    let mut point_nodes = Vec::with_capacity(nc);
    for (s, (&off, &(_, index))) in squares.iter().zip(&centres).enumerate() {
        let r = |k: usize| (off + k % 8) as u32;
        let centre = (nb + s) as u32;
        for k in [0usize, 2, 4, 6] {
            let mut e = vec![r(k), r(k + 1), centre, r(k + 7)];
            let pts: Vec<Q> = e.iter().map(|&i| nodes.get(i as usize).copied().unwrap_or_default()).collect();
            let area: f64 = (0..4).map(|a| pts[a][0] * pts[(a + 1) % 4][1] - pts[(a + 1) % 4][0] * pts[a][1]).sum();
            if area < 0.0 {
                e.reverse();
            }
            elements.push(e);
        }
        point_nodes.push((centre, index));
    }
    Ok(PlateData {
        nodes,
        owner: own,
        // The boundary, the squares and the points stay put.
        fixed: nb + nc,
        elements,
        schemes: vec![scheme_name(used), "mapped"],
        min_scaled_jacobian: m.stats.min_scaled_jacobian,
        curve_edges: Vec::new(),
        divisions: Vec::new(),
        layout: "points",
        failing_before: 0,
        failing_after: 0,
        length_failing: 0,
        triangles: 0,
        point_nodes,
    })
}

/// The distance from `p` to segment `ab`.
fn segment_distance(p: Q, a: Q, b: Q) -> f64 {
    let (dx, dy) = (b[0] - a[0], b[1] - a[1]);
    let l2 = dx * dx + dy * dy;
    let t = if l2 > 0.0 { (((p[0] - a[0]) * dx + (p[1] - a[1]) * dy) / l2).clamp(0.0, 1.0) } else { 0.0 };
    libm::hypot(p[0] - a[0] - t * dx, p[1] - a[1] - t * dy)
}

/// Merge nodes closer than `tol` that no element shares (pairs taken closest first; a grid of cells
/// `tol` wide): the later node takes the earlier one's place in every element. A pair merges when
/// its nodes have no plate in common (a seam between plates), or when both lie on the mesh's
/// boundary (a slit of one plate narrower than `tol`); never when the move is more than a quarter
/// of the shortest element edge at either node. With a `gate`, each plate's `failing_after` is
/// counted again over the elements that moved. Returns the merges made.
/// Delivery-caliber check for the phase-2 gate: count the accepted union on the exported
/// mesh (after merging and renumbering) with the same gate the deck is read back with, and
/// report whether the set-total standard still holds against the pre-merge baseline recorded
/// at acceptance; the caller falls back to the ungated baseline mesh when it does not.
/// `FIELDZ_GATE_FORCE_REJECT` rejects unconditionally (failure-path test hook).
fn post_delivery_guard(mesh: &ShellMesh, outcome: &GateOutcome, gate: Option<&PlateGate>) -> Result<bool> {
    if std::env::var_os("FIELDZ_GATE_FORCE_REJECT").is_some() {
        eprintln!("PHASE2 delivery guard FORCED REJECT (FIELDZ_GATE_FORCE_REJECT test hook)");
        return Ok(false);
    }
    let Some(PlateGate::Hm(profile)) = gate else { return Ok(true) };
    use fieldcraft_model::units::{Quantity, Typed, geometry_amount};
    let lo = geometry_amount(Quantity::Length, Typed::new(profile.length_min, "m"));
    let hi = geometry_amount(Quantity::Length, Typed::new(profile.length_max, "m"));
    let profile_gate = PlateGate::Hm(*profile);
    let in_union: std::collections::BTreeSet<usize> = outcome.union.iter().copied().collect();
    let (mut shape, mut length) = (0usize, 0usize);
    for (list, &p) in mesh.elements.iter().zip(&mesh.plate_of) {
        if !in_union.contains(&p) {
            continue;
        }
        let pts: Vec<P> = list.iter().map(|&n| mesh.nodes.get(n as usize).copied().unwrap_or_default()).collect();
        let fails = match pts.as_slice() {
            [a, b, c, d] => profile_gate.quad(&[*a, *b, *c, *d]).violation > 0.,
            [a, b, c] => profile_gate.tri(&[*a, *b, *c]).violation > 0.,
            _ => false,
        };
        shape += usize::from(fails);
        length += usize::from((0..pts.len()).any(|k| {
            let d = crate::vec3::dist(pts[k], pts[(k + 1) % pts.len()]);
            !(d >= lo && d <= hi)
        }));
    }
    eprintln!(
        "PHASE2 delivery guard (post-merge, exported caliber): union {:?} pre-merge-after {:?} post-merge shape {shape} length {length}",
        outcome.before, outcome.after
    );
    if shape > outcome.before.0 || length >= outcome.before.1 {
        eprintln!(
            "PHASE2 delivery guard FAIL: post-merge shape {shape} (baseline {}) length {length} (baseline {})",
            outcome.before.0, outcome.before.1
        );
        return Ok(false);
    }
    Ok(true)
}

fn equivalence(m: &mut ShellMesh, tol: f64, gate: Option<&PlateGate>) -> usize {
    let n = m.nodes.len();
    let at = |nodes: &[P], k: u32| nodes.get(k as usize).copied().unwrap_or_default();
    let mut plates_of: Vec<Vec<usize>> = vec![Vec::new(); n];
    let mut elems_of: Vec<Vec<usize>> = vec![Vec::new(); n];
    let mut shortest = vec![f64::INFINITY; n];
    let mut sides: BTreeMap<(u32, u32), usize> = BTreeMap::new();
    for (e, (list, &p)) in m.elements.iter().zip(&m.plate_of).enumerate() {
        for (i, &v) in list.iter().enumerate() {
            if let Some(ps) = plates_of.get_mut(v as usize)
                && !ps.contains(&p)
            {
                ps.push(p);
            }
            if let Some(es) = elems_of.get_mut(v as usize) {
                es.push(e);
            }
            let w = list.get((i + 1) % list.len()).copied().unwrap_or(v);
            let l = crate::vec3::dist(at(&m.nodes, v), at(&m.nodes, w));
            for k in [v, w] {
                if let Some(s) = shortest.get_mut(k as usize) {
                    *s = s.min(l);
                }
            }
            *sides.entry((v.min(w), v.max(w))).or_default() += 1;
        }
    }
    let mut boundary = vec![false; n];
    for (&(a, b), &k) in &sides {
        if k == 1 {
            for v in [a, b] {
                if let Some(x) = boundary.get_mut(v as usize) {
                    *x = true;
                }
            }
        }
    }
    let used = |i: usize| elems_of.get(i).is_some_and(|e| !e.is_empty());
    let cell = |p: P| p.map(|x| (x / tol).floor() as i64);
    let mut grid: BTreeMap<[i64; 3], Vec<u32>> = BTreeMap::new();
    for (i, &p) in m.nodes.iter().enumerate() {
        if used(i) {
            grid.entry(cell(p)).or_default().push(i as u32);
        }
    }
    let mut pairs: Vec<(f64, u32, u32)> = Vec::new();
    for (i, &p) in m.nodes.iter().enumerate() {
        if !used(i) {
            continue;
        }
        let c = cell(p);
        for dx in -1..=1 {
            for dy in -1..=1 {
                for dz in -1..=1 {
                    for &j in grid.get(&[c[0] + dx, c[1] + dy, c[2] + dz]).map(Vec::as_slice).unwrap_or(&[]) {
                        if j as usize <= i {
                            continue;
                        }
                        let d = crate::vec3::dist(p, at(&m.nodes, j));
                        let local = shortest.get(i).copied().unwrap_or(0.0).min(shortest.get(j as usize).copied().unwrap_or(0.0));
                        if d <= tol && d <= MERGE_MOVE * local {
                            pairs.push((d, i as u32, j));
                        }
                    }
                }
            }
        }
    }
    pairs.sort_by(|a, b| a.0.total_cmp(&b.0).then(a.1.cmp(&b.1)).then(a.2.cmp(&b.2)));
    // `to[v]`: the node v went to (a chain ending at a node that stayed).
    let mut to: Vec<u32> = (0..n as u32).collect();
    let find = |to: &Vec<u32>, mut v: u32| {
        while let Some(&w) = to.get(v as usize) {
            if w == v {
                break;
            }
            v = w;
        }
        v
    };
    let mut merged = 0;
    let mut moved: Vec<usize> = Vec::new();
    for (_, a, b) in pairs {
        let (ra, rb) = (find(&to, a), find(&to, b));
        if ra == rb {
            continue;
        }
        let pa = plates_of.get(ra as usize).cloned().unwrap_or_default();
        let pb = plates_of.get(rb as usize).cloned().unwrap_or_default();
        let on_boundary = boundary.get(ra as usize).copied().unwrap_or(false) && boundary.get(rb as usize).copied().unwrap_or(false);
        if pa.iter().any(|p| pb.contains(p)) && !on_boundary {
            continue;
        }
        let ea = elems_of.get(ra as usize).cloned().unwrap_or_default();
        let eb = elems_of.get(rb as usize).cloned().unwrap_or_default();
        if ea.iter().any(|e| eb.contains(e)) {
            continue;
        }
        let (keep, gone) = (ra.min(rb), ra.max(rb));
        if let Some(slot) = to.get_mut(gone as usize) {
            *slot = keep;
        }
        let gone_e = elems_of.get(gone as usize).cloned().unwrap_or_default();
        moved.extend(gone_e.iter().copied());
        if let Some(es) = elems_of.get_mut(keep as usize) {
            es.extend(gone_e);
        }
        for p in pb.iter().chain(&pa) {
            if let Some(ps) = plates_of.get_mut(keep as usize)
                && !ps.contains(p)
            {
                ps.push(*p);
            }
        }
        merged += 1;
    }
    if merged == 0 {
        return 0;
    }
    moved.sort_unstable();
    moved.dedup();
    let fails = |nodes: &[P], list: &[u32]| -> bool {
        let Some(g) = gate else { return false };
        match list {
            [a, b, c, d] => g.quad(&[at(nodes, *a), at(nodes, *b), at(nodes, *c), at(nodes, *d)]).violation > 0.0,
            [a, b, c] => g.tri(&[at(nodes, *a), at(nodes, *b), at(nodes, *c)]).violation > 0.0,
            _ => false,
        }
    };
    let before: Vec<bool> = moved.iter().map(|&e| m.elements.get(e).is_some_and(|l| fails(&m.nodes, l))).collect();
    for list in m.elements.iter_mut() {
        for v in list.iter_mut() {
            *v = find(&to, *v);
        }
    }
    for (v, _) in m.vertex_nodes.iter_mut() {
        *v = find(&to, *v);
    }
    for (v, _) in m.point_nodes.iter_mut() {
        *v = find(&to, *v);
    }
    for (&e, was) in moved.iter().zip(before) {
        let now = m.elements.get(e).is_some_and(|l| fails(&m.nodes, l));
        let Some(r) = m.plate_of.get(e).and_then(|&p| m.plates.get_mut(p)) else { continue };
        match (was, now) {
            (false, true) => r.failing_after += 1,
            (true, false) => r.failing_after = r.failing_after.saturating_sub(1),
            _ => {}
        }
    }
    merged
}

/// A merge moves a node at most this fraction of the shortest element edge at either node.
const MERGE_MOVE: f64 = 0.25;

/// Drop the nodes no element uses (a standalone plate's curves are divided in its own layout, so
/// the complex's division of them leaves nodes nothing uses).
fn compact(m: &mut ShellMesh) {
    let mut used = vec![false; m.nodes.len()];
    for &n in m.elements.iter().flatten() {
        if let Some(u) = used.get_mut(n as usize) {
            *u = true;
        }
    }
    let mut remap = vec![u32::MAX; m.nodes.len()];
    let mut nodes = Vec::new();
    for (old, (&u, &p)) in used.iter().zip(&m.nodes).enumerate() {
        if u {
            if let Some(r) = remap.get_mut(old) {
                *r = nodes.len() as u32;
            }
            nodes.push(p);
        }
    }
    m.nodes = nodes;
    for e in &mut m.elements {
        for n in e {
            *n = remap.get(*n as usize).copied().unwrap_or(u32::MAX);
        }
    }
    m.vertex_nodes.retain_mut(|(n, _)| {
        *n = remap.get(*n as usize).copied().unwrap_or(u32::MAX);
        *n != u32::MAX
    });
    m.point_nodes.retain_mut(|(n, _)| {
        *n = remap.get(*n as usize).copied().unwrap_or(u32::MAX);
        *n != u32::MAX
    });
}
