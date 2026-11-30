//! The shell mesher: division counts for every curve together, each curve divided once in 3D,
//! each plate meshed in its plane on those nodes (see the module docs of [`super`]).

use std::collections::BTreeMap;

use fieldcraft_model::ElementKind;

use super::PlateComplex;
use crate::hex::interval::Intervals;
use crate::hex::layered::PlaneField;
use crate::hex::region::{self, Scheme};
use crate::quad::{QuadOptions, free_tri_mesh};
use crate::seeds::EdgeSeed;
use crate::size::{SizeField, divide_polyline};
use crate::vec3::P;
use crate::{Error, Result};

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
        }
    }
}

/// How one plate was meshed.
#[derive(Debug, Clone, PartialEq)]
pub struct PlateReport {
    /// `mapped`, `triangle`, `annulus`, `disk` or `free` (quadrilaterals), `delaunay` (triangles).
    pub scheme: &'static str,
    pub elements: usize,
    /// The smallest corner scaled Jacobian of its quadrilaterals in its plane (1 for triangles).
    pub min_scaled_jacobian: f64,
}

/// A shell mesh of a plate complex.
#[derive(Debug, Clone, PartialEq)]
pub struct ShellMesh {
    pub kind: ElementKind,
    pub nodes: Vec<[f64; 3]>,
    /// Counterclockwise about their plate's normal, in the model's node order.
    pub elements: Vec<Vec<u32>>,
    /// The plate of each element.
    pub plate_of: Vec<usize>,
    /// Element edges on a curve: (element, edge number from 1 in the kind's edge order, curve).
    pub edges: Vec<(usize, u8, usize)>,
    /// The node at each vertex of the complex: (node, vertex).
    pub vertex_nodes: Vec<(u32, u32)>,
    /// The division count of each curve.
    pub divisions: Vec<usize>,
    pub plates: Vec<PlateReport>,
}

fn scheme_name(s: Scheme) -> &'static str {
    match s {
        Scheme::Mapped(_) => "mapped",
        Scheme::Triangle(_) => "triangle",
        Scheme::Annulus => "annulus",
        Scheme::Disk => "disk",
        Scheme::Free => "free",
    }
}

/// A plate's loops as oriented polylines of curve uses in its plane coordinates.
fn plane_loops(complex: &PlateComplex, plate: &super::Plate) -> Vec<Vec<Vec<[f64; 2]>>> {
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

/// Mesh every plate of `complex` with elements of `opts.kind` sized by `field`, conforming on the
/// curves the plates share.
pub fn mesh_plates(complex: &PlateComplex, field: &dyn SizeField, opts: &ShellOptions) -> Result<ShellMesh> {
    let quads = match opts.kind {
        ElementKind::Quad4 => true,
        ElementKind::Tri3 => false,
        k => return Err(Error::Unsupported(format!("shell meshes of {} elements (quad4 and tri3 are)", k.name()))),
    };
    // 1. Division counts. A seed's count (and spacing) carries across the opposite sides of
    // mapped plates to unseeded curves ([`crate::seeds::carry`]), as an edge density does in a
    // mapped face; when the seeds still conflict with a plate's structured scheme, the plates on
    // seeded curves are meshed free instead, once.
    let polylines: Vec<Vec<P>> = complex.curves.iter().map(|c| c.points.clone()).collect();
    let own = crate::seeds::match_curves(&opts.seeds, &polylines, opts.seed_tolerance)?;
    let mut goals = Vec::with_capacity(polylines.len());
    for poly in &polylines {
        goals.push(crate::hex::curve_goal(field, poly, opts.chordal_tolerance)?);
    }
    let mut schemes: Vec<Scheme> = Vec::with_capacity(complex.plates.len());
    for plate in &complex.plates {
        schemes.push(if quads { region::classify(&plane_loops(complex, plate)) } else { Scheme::Free });
    }
    let mut retried = false;
    let (counts, carried) = loop {
        let ties: Vec<[crate::seeds::Use; 2]> = complex
            .plates
            .iter()
            .zip(&schemes)
            .flat_map(|(plate, &scheme)| plate.loops.first().map(|lp| region::opposite_ties(lp, scheme)).unwrap_or_default())
            .collect();
        let carried = crate::seeds::carry(&own, |_| true, &ties);
        let seed_of = |c: usize| own.get(c).copied().flatten().or(carried.get(c).copied().flatten());
        let mut ia = Intervals::default();
        for (c, &(goal, min)) in goals.iter().enumerate() {
            let v = ia.var(goal, min);
            if let Some(seed) = seed_of(c).and_then(|(s, _)| opts.seeds.get(s)) {
                ia.seed(v, seed);
            }
        }
        for (plate, &scheme) in complex.plates.iter().zip(&schemes) {
            let vars: Vec<Vec<usize>> = plate.loops.iter().map(|l| l.iter().map(|u| u.0).collect()).collect();
            if quads {
                region::constrain(&mut ia, &vars, scheme);
            } else {
                for l in vars {
                    ia.at_least.push((l, 3));
                }
            }
        }
        match ia.solve() {
            Ok(counts) => break (counts, carried),
            Err(e) => {
                let mut demoted = false;
                for (plate, scheme) in complex.plates.iter().zip(schemes.iter_mut()) {
                    if *scheme != Scheme::Free && plate.loops.iter().flatten().any(|&(c, _)| seed_of(c).is_some()) {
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

    // 2. Curves divided once: a node per vertex, then each curve's interior nodes.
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
    for (c, curve) in complex.curves.iter().enumerate() {
        let n = counts.get(c).copied().ok_or_else(|| Error::Failed("a curve has no division count".into()))?;
        let seed = own.get(c).copied().flatten().or(carried.get(c).copied().flatten()).and_then(|(s, rev)| Some((opts.seeds.get(s)?, rev)));
        let pts = match seed {
            Some((s, rev)) => crate::seeds::place(&curve.points, &s.fractions(n, rev))?,
            None => divide_polyline(field, &curve.points, n)?,
        };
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
    }
    let mut on_curve: BTreeMap<(u32, u32), usize> = BTreeMap::new();
    for (c, chain) in chains.iter().enumerate() {
        for w in chain.windows(2) {
            on_curve.insert((w[0].min(w[1]), w[0].max(w[1])), c);
        }
    }

    // 3. Each plate in its plane.
    let mut elements: Vec<Vec<u32>> = Vec::new();
    let mut plate_of = Vec::new();
    let mut reports = Vec::with_capacity(complex.plates.len());
    for (p, (plate, &scheme)) in complex.plates.iter().zip(&schemes).enumerate() {
        let mut ids: Vec<u32> = Vec::new();
        let mut loops2: Vec<Vec<[f64; 2]>> = Vec::with_capacity(plate.loops.len());
        let mut starts: Vec<Vec<usize>> = Vec::with_capacity(plate.loops.len());
        for lp in &plate.loops {
            let mut ring: Vec<u32> = Vec::new();
            let mut st = Vec::with_capacity(lp.len());
            for &(c, fwd) in lp {
                let chain = chains.get(c).ok_or_else(|| Error::Failed("curve index".into()))?;
                st.push(ring.len());
                let take = chain.len().saturating_sub(1);
                if fwd {
                    ring.extend(chain.iter().take(take));
                } else {
                    ring.extend(chain.iter().rev().take(take));
                }
            }
            loops2.push(ring.iter().map(|&n| plate.coords(nodes.get(n as usize).copied().unwrap_or_default())).collect());
            ids.extend(&ring);
            starts.push(st);
        }
        let plane = PlaneField { field, frame: plate.frame, h: 0.0 };
        let fail = |e: Error| if e.is_limit() { e } else { Error::failed(crate::message![format!("plate `{}`: ", plate.name)].then(e.detail())) };
        let (local, corners, used, sj): (Vec<[f64; 2]>, Vec<Vec<u32>>, &'static str, f64) = if quads {
            let (m, used) = region::mesh(&loops2, &starts, scheme, &plane, &opts.quad).map_err(fail)?;
            if m.boundary_nodes != ids.len() {
                return Err(fail(Error::Failed("the mesher changed the plate's boundary".into())));
            }
            let sj = m.stats.min_scaled_jacobian;
            (m.nodes, m.quads.iter().map(|q| q.to_vec()).collect(), scheme_name(used), sj)
        } else {
            let m = free_tri_mesh(&loops2, &plane, &opts.quad).map_err(fail)?;
            if m.boundary_nodes != ids.len() {
                return Err(fail(Error::Failed("the mesher changed the plate's boundary".into())));
            }
            (m.nodes, m.triangles.iter().map(|t| t.to_vec()).collect(), "delaunay", 1.0)
        };
        // Interior nodes the elements use go back onto the plane.
        let mut referenced = vec![false; local.len()];
        for &k in corners.iter().flatten() {
            if let Some(u) = referenced.get_mut(k as usize) {
                *u = true;
            }
        }
        let mut global = ids.clone();
        for (&q, &u) in local.iter().zip(&referenced).skip(ids.len()) {
            if u {
                global.push(u32::try_from(nodes.len()).map_err(|_| Error::Limit("too many nodes".into()))?);
                nodes.push(plate.point_at(q));
            } else {
                global.push(u32::MAX);
            }
        }
        if elements.len() + corners.len() > opts.max_elements {
            return Err(Error::Limit(format!("the shell mesh would have more than {} elements", opts.max_elements)));
        }
        for e in &corners {
            let list: Vec<u32> =
                e.iter().map(|&k| global.get(k as usize).copied().ok_or_else(|| Error::Failed("node index".into()))).collect::<Result<_>>()?;
            elements.push(list);
            plate_of.push(p);
        }
        reports.push(PlateReport { scheme: used, elements: corners.len(), min_scaled_jacobian: sj });
    }

    // Element edges on curves.
    let mut edges = Vec::new();
    for (e, list) in elements.iter().enumerate() {
        for (i, local) in opts.kind.edges().iter().enumerate() {
            let (Some(&a), Some(&b)) = (local.first().and_then(|&x| list.get(x)), local.get(1).and_then(|&x| list.get(x))) else { continue };
            if let Some(&c) = on_curve.get(&(a.min(b), a.max(b))) {
                edges.push((e, i as u8 + 1, c));
            }
        }
    }
    let vertex_nodes = vertex_node.iter().map(|(&v, &n)| (n, v)).collect();
    Ok(ShellMesh { kind: opts.kind, nodes, elements, plate_of, edges, vertex_nodes, divisions: counts, plates: reports })
}
