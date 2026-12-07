//! The structured-shell quality profile of a shell-meshing practice manual's §6.8, as acceptance
//! checks count it (ported from two reference scripts, whose counts it reproduces):
//!
//! - **Parts and units.** A part is a connected region of same-PID shell elements (an edge with
//!   several elements joins the ones of equal PID, a T-joint included); the engine passes each
//!   section's element set as one PID. A unit is one such region.
//! - **Interior nodes.** A node on an edge that is free (one element), non-manifold (three or
//!   more) or a part boundary (two elements of different PIDs) is excluded from the ratio; every
//!   other node is interior.
//! - **Irregular.** An interior node with valence (incident element count) other than 4, where it
//!   is neither on a hole ring nor in a transition zone. A unit with fewer than 100 such nodes is
//!   judged by count (at most 2 irregular), not ratio (at most 2 %).
//! - **Holes.** Closed loops of free edges inside one unit whose signed area against the loop's
//!   element normals is negative (the mesh lies outside); equivalent diameter d = perimeter/π.
//!   Rings excluded from the ratio: d < 30 mm three rings out from the rim; 30 ≤ d ≤ 150 mm out to
//!   the washer edge plus one ring, at least three, the washer edge being the last ring whose
//!   nodes all lie within d of the hole's centre (the outer diameter 2 d, the upper end of
//!   1.5–2 d); d > 150 mm none (an opening is a plate boundary). The one ring beyond the rings
//!   (for an opening, the first) is the transition zone.
//! - **Back-to-back triangles.** An edge shared by exactly two elements, both triangles: the two
//!   triangles lie in one plane and act as one coarse shell, which the checks refuse.
//! - **Triangles on a plate edge.** A triangle with a node on a free, non-manifold or part-boundary
//!   edge.
//! - **Curved transition.** A smoothly curved region — incident element normals 3° to 35° apart,
//!   a fillet or an arc, not a sharp fold — must be meshed regularly: an irregular node on one is
//!   counted (`curved_irregular`).
//! - **Hole rims.** The rim's node count is even (and, stricter, a multiple of four), and its
//!   segment lengths vary by at most 1.2; a hole of 30 ≤ d ≤ 150 mm carries a washer: at least two
//!   rings out to an outer diameter of 1.5–2 d.

use std::collections::{BTreeMap, BTreeSet, HashMap};

type P = [f64; 3];

/// A shell element of the mesh with its part: the label, the part's identity (a section's set),
/// the corner node labels and their positions, in any length unit (`metre` of
/// [`structured_report`] says which).
#[derive(Debug, Clone, PartialEq)]
pub struct PartElement {
    pub label: u32,
    pub pid: u32,
    pub nodes: Vec<u32>,
    pub xyz: Vec<P>,
}

/// A hole and what the checks say about it.
#[derive(Debug, Clone, PartialEq)]
pub struct Hole {
    pub pid: u32,
    /// Equivalent diameter, perimeter / π, in the elements' unit.
    pub diameter: f64,
    pub perimeter: f64,
    pub nodes: usize,
    pub rings: usize,
    /// `small` (d < 30 mm), `washer` (30–150 mm) or `opening` (> 150 mm).
    pub tier: &'static str,
    /// The rim has an even number of nodes.
    pub even: bool,
    /// The rim's node count is a multiple of four.
    pub mult4: bool,
    /// Longest rim segment over shortest.
    pub segment_ratio: f64,
    /// A triangle uses a rim node.
    pub tria_on_rim: usize,
    /// The washer of a 30–150 mm hole: rings out to its edge and their outer diameter.
    pub washer: Option<Washer>,
}

/// The washer ring of a 30–150 mm hole.
#[derive(Debug, Clone, PartialEq)]
pub struct Washer {
    /// Rings outside the rim up to the washer edge (nodes all within d of the centre).
    pub rings: usize,
    /// The outermost such ring's diameter (twice the largest distance from the centre).
    pub outer_diameter: f64,
}

impl Washer {
    /// At least two rings out to an outer diameter of 1.5 to 2 diameters.
    pub fn passes(&self, diameter: f64) -> bool {
        self.rings >= 2 && self.outer_diameter >= 1.5 * diameter && self.outer_diameter <= 2.0 * diameter
    }
}

/// One part region's counts.
#[derive(Debug, Clone, PartialEq)]
pub struct Unit {
    pub pid: u32,
    /// The region's first element (its lowest label), to tell regions of one part apart.
    pub first: u32,
    pub elements: usize,
    pub holes: usize,
    pub interior: usize,
    pub irregular: usize,
    pub ring_interior: usize,
    pub ring_irregular: usize,
    pub transition_interior: usize,
    pub transition_irregular: usize,
}

impl Unit {
    /// The interior nodes neither on a hole ring nor in a transition zone.
    pub fn gated_interior(&self) -> usize {
        self.interior - self.ring_interior - self.transition_interior
    }

    pub fn gated_irregular(&self) -> usize {
        self.irregular - self.ring_irregular - self.transition_irregular
    }

    pub fn ratio(&self) -> Option<f64> {
        let n = self.gated_interior();
        (n > 0).then(|| self.gated_irregular() as f64 / n as f64)
    }

    /// Judged by ratio at 100 or more counted nodes, else by count; passes at 2 % or 2 nodes.
    pub fn passes(&self) -> bool {
        match self.ratio() {
            Some(r) if self.gated_interior() >= 100 => r <= 0.02,
            _ => self.gated_irregular() <= 2,
        }
    }
}

#[derive(Debug, Clone, PartialEq, Default)]
pub struct Totals {
    pub elements: usize,
    pub interior: usize,
    pub irregular: usize,
    pub ring_interior: usize,
    pub ring_irregular: usize,
    pub transition_interior: usize,
    pub transition_irregular: usize,
}

impl Totals {
    pub fn gated_interior(&self) -> usize {
        self.interior - self.ring_interior - self.transition_interior
    }

    pub fn gated_irregular(&self) -> usize {
        self.irregular - self.ring_irregular - self.transition_irregular
    }

    pub fn ratio(&self) -> Option<f64> {
        let n = self.gated_interior();
        (n > 0).then(|| self.gated_irregular() as f64 / n as f64)
    }
}

#[derive(Debug, Clone, PartialEq)]
pub struct StructuredReport {
    pub quads: usize,
    pub trias: usize,
    /// Per part region, worst irregular count first.
    pub units: Vec<Unit>,
    pub totals: Totals,
    /// Edges of two triangles, by element labels.
    pub tria_pairs: Vec<(u32, u32)>,
    /// Triangles with a node on a plate edge.
    pub trias_on_edge: Vec<u32>,
    /// Irregular interior nodes on a smoothly curved region (3° to 35°).
    pub curved_irregular: Vec<u32>,
    pub holes: Vec<Hole>,
    /// Of the holes, how many fail each rim check (perimeter ≤ 250 mm).
    pub holes_odd: usize,
    pub holes_not_mult4: usize,
    pub holes_segment_ratio: usize,
    pub holes_with_tria: usize,
    /// 30–150 mm holes: how many were checked for a washer, and how many pass.
    pub washers_checked: usize,
    pub washers_ok: usize,
    /// The elements' length unit per metre.
    pub metre: f64,
}

impl StructuredReport {
    /// All gates: no back-to-back triangles, no triangle on a plate edge, no irregular node on a
    /// curved transition, every unit's gated ratio within its limit, every hole rim even with
    /// segments within 1.2, every washer in place.
    pub fn passes(&self) -> bool {
        self.tria_pairs.is_empty()
            && self.trias_on_edge.is_empty()
            && self.curved_irregular.is_empty()
            && self.units.iter().all(Unit::passes)
            && self.holes_odd == 0
            && self.holes_segment_ratio == 0
            && self.washers_ok == self.washers_checked
    }
}

/// Holes smaller than this (in the elements' unit per metre: 30 mm) take three rings.
const SMALL_HOLE: f64 = 0.030; // unit-factors: 30 mm in metres
/// The largest hole (150 mm) that still excludes rings.
const LARGE_HOLE: f64 = 0.150; // unit-factors: 150 mm in metres
/// Rim checks apply to holes up to this perimeter (250 mm).
const HOLE_PERIMETER: f64 = 0.250; // unit-factors: 250 mm in metres
/// Longest over shortest rim segment a hole may have.
pub const SEGMENT_RATIO_LIMIT: f64 = 1.2;
/// A smoothly curved region: incident normals this far apart at least, and less than the second.
const CURVED_MIN: f64 = 3.0;
const CURVED_MAX: f64 = 35.0;
/// The most BFS rings out from a hole that are followed.
const MAX_RINGS: usize = 60;

fn sub(a: P, b: P) -> P {
    [a[0] - b[0], a[1] - b[1], a[2] - b[2]]
}
fn dot(a: P, b: P) -> f64 {
    a[0] * b[0] + a[1] * b[1] + a[2] * b[2]
}
fn cross(a: P, b: P) -> P {
    [a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0]]
}
fn norm(a: P) -> f64 {
    dot(a, a).sqrt()
}

/// The element's normal as the reference computes it: the triangle's, or a quadrilateral's
/// P0–P2 and P1–P3 halves.
fn normal(xyz: &[P]) -> P {
    let v = if xyz.len() == 4 { cross(sub(xyz[2], xyz[0]), sub(xyz[3], xyz[1])) } else { cross(sub(xyz[2], xyz[0]), sub(xyz[1], xyz[0])) };
    let n = norm(v);
    if n > 0.0 { [v[0] / n, v[1] / n, v[2] / n] } else { [0.0; 3] }
}

struct UnionFind {
    parent: Vec<usize>,
}

impl UnionFind {
    fn new(n: usize) -> Self {
        Self { parent: (0..n).collect() }
    }
    fn find(&mut self, x: usize) -> usize {
        let mut x = x;
        while self.parent[x] != x {
            self.parent[x] = self.parent[self.parent[x]];
            x = self.parent[x];
        }
        x
    }
    fn union(&mut self, a: usize, b: usize) {
        let (a, b) = (self.find(a), self.find(b));
        if a != b {
            self.parent[a.max(b)] = a.min(b);
        }
    }
}

/// The profile name `mesh.quality` takes for this report.
pub const PROFILE: &str = "mesh-6.8";

/// The §6.8 report of a shell mesh: `metre` is the elements' length unit per metre.
pub fn structured_report(elements: &[PartElement], metre: f64) -> StructuredReport {
    let n = elements.len();
    // edges and node incidence, by node label
    let mut edges: HashMap<(u32, u32), Vec<usize>> = HashMap::new();
    let mut incident: HashMap<u32, Vec<usize>> = HashMap::new();
    let mut xyz: HashMap<u32, P> = HashMap::new();
    let mut neighbours: HashMap<u32, BTreeSet<u32>> = HashMap::new();
    for (i, e) in elements.iter().enumerate() {
        for (k, &n) in e.nodes.iter().enumerate() {
            incident.entry(n).or_default().push(i);
            xyz.entry(n).or_insert(e.xyz[k]);
            let m = e.nodes[(k + 1) % e.nodes.len()];
            edges.entry((n.min(m), n.max(m))).or_default().push(i);
            neighbours.entry(n).or_default().insert(m);
            neighbours.entry(m).or_default().insert(n);
        }
    }
    let is_tria = |i: usize| elements[i].nodes.len() == 3;
    let pid = |i: usize| elements[i].pid;
    // plate edges: free, non-manifold or between parts; their nodes are not interior
    let plate = |es: &Vec<usize>| es.len() != 2 || pid(es[0]) != pid(es[1]);
    let boundary: BTreeSet<u32> = edges.iter().filter(|(_, es)| plate(es)).flat_map(|(k, _)| [k.0, k.1]).collect();
    // connected same-PID regions
    let mut uf = UnionFind::new(n);
    for es in edges.values() {
        for (j, &a) in es.iter().enumerate() {
            for &b in &es[j + 1..] {
                if pid(a) == pid(b) {
                    uf.union(a, b);
                }
            }
        }
    }
    let comp: Vec<usize> = (0..n).map(|i| uf.find(i)).collect();
    // hole loops: free edges run as their element runs them (the mesh on their left); a loop whose
    // signed area against its elements' normals is negative has the mesh outside
    let mut successor: HashMap<u32, Vec<u32>> = HashMap::new();
    for ((a, b), es) in &edges {
        if es.len() != 1 {
            continue;
        }
        let ns = &elements[es[0]].nodes;
        for k in 0..ns.len() {
            let (x, y) = (ns[k], ns[(k + 1) % ns.len()]);
            if (x == *a && y == *b) || (x == *b && y == *a) {
                successor.entry(x).or_default().push(y);
            }
        }
    }
    let mut used: BTreeSet<u32> = BTreeSet::new();
    let mut holes: Vec<Hole> = Vec::new();
    let mut holes_of: HashMap<usize, usize> = HashMap::new();
    let mut ring_of: HashMap<usize, BTreeSet<u32>> = HashMap::new(); // element index → ring nodes
    let mut transition_of: HashMap<usize, BTreeSet<u32>> = HashMap::new();
    let mut starts: Vec<u32> = successor.iter().filter(|(_, s)| s.len() == 1).map(|(n, _)| *n).collect();
    starts.sort_unstable();
    for s in starts {
        if used.contains(&s) {
            continue;
        }
        let mut ring = vec![s];
        let (mut cur, mut ok) = (s, true);
        loop {
            let Some(next) = successor.get(&cur) else { ok = false; break };
            if next.len() != 1 {
                ok = false;
                break;
            }
            cur = next[0];
            if cur == s {
                break;
            }
            if used.contains(&cur) || ring.contains(&cur) {
                ok = false;
                break;
            }
            ring.push(cur);
        }
        used.extend(ring.iter().copied());
        if !ok || ring.len() < 3 {
            continue;
        }
        // one unit only
        let comps: BTreeSet<usize> = ring.iter().flat_map(|n| incident[n].iter().map(|&e| comp[e])).collect();
        if comps.len() != 1 {
            continue;
        }
        let c = *comps.first().unwrap();
        // the loop's normal, the mean over the elements at each of its nodes (an element at two
        // nodes counts twice, as the reference sums), and its signed area
        let mut mean = [0.0; 3];
        for &n in &ring {
            for &e in &incident[&n] {
                let ne = normal(&elements[e].xyz);
                mean = [mean[0] + ne[0], mean[1] + ne[1], mean[2] + ne[2]];
            }
        }
        let mut area = 0.0;
        for k in 0..ring.len() {
            let (a, b) = (xyz[&ring[k]], xyz[&ring[(k + 1) % ring.len()]]);
            area += 0.5 * dot(cross(a, b), mean);
        }
        if area >= 0.0 {
            continue; // the outer boundary
        }
        let perimeter: f64 = (0..ring.len())
            .map(|k| norm(sub(xyz[&ring[(k + 1) % ring.len()]], xyz[&ring[k]])))
            .sum();
        let d = perimeter / std::f64::consts::PI;
        // rings out from the rim along edges, through nodes all of whose elements are in the unit
        let mut seen: BTreeSet<u32> = ring.iter().copied().collect();
        let mut front: BTreeSet<u32> = seen.clone();
        let mut layers: Vec<BTreeSet<u32>> = Vec::new();
        for _ in 0..MAX_RINGS {
            let mut next = BTreeSet::new();
            for &n in &front {
                for &m in &neighbours[&n] {
                    if !seen.contains(&m) && incident[&m].iter().all(|&e| comp[e] == c) {
                        next.insert(m);
                    }
                }
            }
            if next.is_empty() {
                break;
            }
            seen.extend(next.iter().copied());
            layers.push(next.clone());
            front = next;
        }
        let (tier, k) = if d < SMALL_HOLE * metre {
            ("small", 3)
        } else if d <= LARGE_HOLE * metre {
            let centre = ring.iter().fold([0.0; 3], |acc, n| {
                let p = xyz[n];
                [acc[0] + p[0], acc[1] + p[1], acc[2] + p[2]]
            });
            let centre = [centre[0] / ring.len() as f64, centre[1] / ring.len() as f64, centre[2] / ring.len() as f64];
            let mut w = 0;
            for (i, layer) in layers.iter().enumerate() {
                if layer.iter().all(|n| norm(sub(xyz[n], centre)) <= d) {
                    w = i + 1;
                } else {
                    break;
                }
            }
            ("washer", 3.max(w + 1))
        } else {
            ("opening", 0)
        };
        for layer in layers.iter().take(k) {
            ring_of.entry(c).or_default().extend(layer.iter().copied());
        }
        if let Some(layer) = layers.get(k) {
            let r = ring_of.entry(c).or_default().clone();
            transition_of.entry(c).or_default().extend(layer.iter().filter(|n| !r.contains(n)).copied());
        }
        // washer rings: out to the last ring within d of the centre (at least the rim)
        let washer = if tier == "washer" {
            let centre = ring.iter().fold([0.0; 3], |acc, n| {
                let p = xyz[n];
                [acc[0] + p[0], acc[1] + p[1], acc[2] + p[2]]
            });
            let centre = [centre[0] / ring.len() as f64, centre[1] / ring.len() as f64, centre[2] / ring.len() as f64];
            let mut rings = 0;
            let mut outer: f64 = ring.iter().map(|n| norm(sub(xyz[n], centre))).fold(0.0, f64::max);
            for layer in &layers {
                let far = layer.iter().map(|n| norm(sub(xyz[n], centre))).fold(0.0, f64::max);
                if far <= d {
                    rings += 1;
                    outer = far;
                } else {
                    break;
                }
            }
            Some(Washer { rings, outer_diameter: 2.0 * outer })
        } else {
            None
        };
        let mut seg_min = f64::INFINITY;
        let mut seg_max: f64 = 0.0;
        for k2 in 0..ring.len() {
            let s = norm(sub(xyz[&ring[(k2 + 1) % ring.len()]], xyz[&ring[k2]]));
            seg_min = seg_min.min(s);
            seg_max = seg_max.max(s);
        }
        *holes_of.entry(c).or_default() += 1;
        let tria_on_rim = ring.iter().map(|n| incident[n].iter().filter(|&&e| is_tria(e)).count()).sum();
        holes.push(Hole {
            pid: elements[c].pid,
            diameter: d,
            perimeter,
            nodes: ring.len(),
            rings: k,
            tier,
            even: ring.len() % 2 == 0,
            mult4: ring.len() % 4 == 0,
            segment_ratio: if seg_min > 0.0 { seg_max / seg_min } else { f64::INFINITY },
            tria_on_rim,
            washer,
        });
    }
    // per unit counters, by node
    let mut units: BTreeMap<usize, Unit> = BTreeMap::new();
    for i in 0..n {
        let u = units.entry(comp[i]).or_insert_with(|| Unit {
            pid: pid(i),
            first: elements[i].label,
            elements: 0,
            holes: 0,
            interior: 0,
            irregular: 0,
            ring_interior: 0,
            ring_irregular: 0,
            transition_interior: 0,
            transition_irregular: 0,
        });
        u.elements += 1;
        u.first = u.first.min(elements[i].label);
    }
    for (c, k) in &holes_of {
        if let Some(u) = units.get_mut(c) {
            u.holes = *k;
        }
    }
    let mut curved_irregular: Vec<u32> = Vec::new();
    let mut node_labels: Vec<u32> = incident.keys().copied().collect();
    node_labels.sort_unstable();
    for node in node_labels {
        if boundary.contains(&node) {
            continue;
        }
        let es = &incident[&node];
        let c = comp[es[0]];
        let Some(u) = units.get_mut(&c) else { continue };
        let irregular = es.len() != 4;
        u.interior += 1;
        u.irregular += usize::from(irregular);
        if ring_of.get(&c).is_some_and(|r| r.contains(&node)) {
            u.ring_interior += 1;
            u.ring_irregular += usize::from(irregular);
        } else if transition_of.get(&c).is_some_and(|t| t.contains(&node)) {
            u.transition_interior += 1;
            u.transition_irregular += usize::from(irregular);
        }
        if irregular {
            let normals: Vec<P> = es.iter().map(|&e| normal(&elements[e].xyz)).collect();
            let mut angle: f64 = 0.0;
            for (a, x) in normals.iter().enumerate() {
                for y in &normals[a + 1..] {
                    let c = dot(*x, *y).clamp(-1.0, 1.0).abs().acos().to_degrees();
                    angle = angle.max(c);
                }
            }
            if angle > CURVED_MIN && angle < CURVED_MAX {
                curved_irregular.push(node);
            }
        }
    }
    // triangles back to back and on a plate edge
    let mut tria_pairs: Vec<(u32, u32)> = edges
        .values()
        .filter(|es| es.len() == 2 && is_tria(es[0]) && is_tria(es[1]))
        .map(|es| {
            let (a, b) = (elements[es[0]].label, elements[es[1]].label);
            (a.min(b), a.max(b))
        })
        .collect();
    tria_pairs.sort_unstable();
    tria_pairs.dedup();
    let mut trias_on_edge: Vec<u32> = (0..n)
        .filter(|&i| is_tria(i) && elements[i].nodes.iter().any(|n| boundary.contains(n)))
        .map(|i| elements[i].label)
        .collect();
    trias_on_edge.sort_unstable();
    // totals and the rim checks (perimeter up to 250 mm)
    let mut totals = Totals::default();
    for u in units.values() {
        totals.elements += u.elements;
        totals.interior += u.interior;
        totals.irregular += u.irregular;
        totals.ring_interior += u.ring_interior;
        totals.ring_irregular += u.ring_irregular;
        totals.transition_interior += u.transition_interior;
        totals.transition_irregular += u.transition_irregular;
    }
    let small_holes: Vec<&Hole> = holes.iter().filter(|h| h.perimeter <= HOLE_PERIMETER * metre).collect();
    let mut report = StructuredReport {
        quads: elements.iter().filter(|e| e.nodes.len() == 4).count(),
        trias: elements.iter().filter(|e| e.nodes.len() == 3).count(),
        units: Vec::new(),
        totals,
        tria_pairs,
        trias_on_edge,
        curved_irregular,
        holes: Vec::new(),
        holes_odd: small_holes.iter().filter(|h| !h.even).count(),
        holes_not_mult4: small_holes.iter().filter(|h| !h.mult4).count(),
        holes_segment_ratio: small_holes.iter().filter(|h| !(h.segment_ratio <= SEGMENT_RATIO_LIMIT)).count(),
        holes_with_tria: small_holes.iter().filter(|h| h.tria_on_rim > 0).count(),
        washers_checked: 0,
        washers_ok: 0,
        metre,
    };
    for h in &holes {
        if let Some(w) = &h.washer {
            report.washers_checked += 1;
            report.washers_ok += usize::from(w.passes(h.diameter));
        }
    }
    report.holes = holes;
    report.units = units.into_values().collect();
    report.units.sort_by_key(|u| (std::cmp::Reverse(u.gated_irregular()), u.pid, u.first));
    report
}

#[cfg(test)]
mod tests {
    use super::*;

    /// An n × n grid of unit quads (millimetres, `metre` 1000) in part 1, without the cells listed
    /// in `holes` (row-major cell index), node labels row-major from 1.
    fn grid(n: usize, size: f64, holes: &[usize]) -> Vec<PartElement> {
        let node = |i: usize, j: usize| (j * (n + 1) + i + 1) as u32;
        let xyz = |i: usize, j: usize| [i as f64 * size, j as f64 * size, 0.0];
        let mut out = Vec::new();
        for j in 0..n {
            for i in 0..n {
                if holes.contains(&(j * n + i)) {
                    continue;
                }
                let c = [(i, j), (i + 1, j), (i + 1, j + 1), (i, j + 1)];
                out.push(PartElement {
                    label: (j * n + i + 1) as u32,
                    pid: 1,
                    nodes: c.iter().map(|&(a, b)| node(a, b)).collect(),
                    xyz: c.iter().map(|&(a, b)| xyz(a, b)).collect(),
                });
            }
        }
        out
    }

    #[test]
    fn a_structured_grid_has_no_irregular_node() {
        let r = structured_report(&grid(12, 10.0, &[]), 1000.0);
        assert_eq!(r.units.len(), 1);
        // 11 × 11 interior nodes, all of valence 4
        assert_eq!((r.totals.interior, r.totals.irregular), (121, 0));
        assert!(r.holes.is_empty() && r.passes(), "{r:?}");
    }

    #[test]
    fn a_hole_is_found_with_its_rings_and_its_rim_checked() {
        // a 2 × 2 cell hole in the middle of a 12 × 12 grid of 5 mm cells: rim 8 nodes, perimeter 40 mm
        let n = 12;
        let hole = [5 * n + 5, 5 * n + 6, 6 * n + 5, 6 * n + 6];
        let r = structured_report(&grid(n, 5.0, &hole), 1000.0);
        assert_eq!(r.holes.len(), 1, "{r:?}");
        let h = &r.holes[0];
        assert_eq!((h.nodes, h.even, h.mult4), (8, true, true));
        assert!((h.diameter - 40.0 / std::f64::consts::PI).abs() < 1e-9);
        assert_eq!((h.tier, h.rings), ("small", 3));
        // rings follow edges: the k-th holds the nodes k edges from the rim, 12 + 4 (k − 1) around a
        // 2 × 2 cell square (as the reference's edge-neighbour rings); three rings, then the
        // transition ring, are not counted. The rim (free edges) and the missing centre node are
        // not interior.
        let u = &r.units[0];
        assert_eq!(u.ring_interior, 12 + 16 + 20);
        assert_eq!(u.transition_interior, 24);
        assert_eq!(u.interior, 11 * 11 - 9);
        assert_eq!(u.irregular, 0);
        // a square rim: the segments are equal
        assert!((h.segment_ratio - 1.0).abs() < 1e-12);
        assert_eq!((r.holes_odd, r.holes_segment_ratio), (0, 0));
    }

    #[test]
    fn the_outer_boundary_is_not_a_hole() {
        let r = structured_report(&grid(3, 10.0, &[]), 1000.0);
        assert!(r.holes.is_empty());
    }

    #[test]
    fn triangles_back_to_back_and_on_the_plate_edge_are_counted() {
        // a 4 × 4 grid with the cell at (1, 1) split into two triangles, and the corner cell (0, 0)
        // split too: one back-to-back pair each; the corner pair touches the plate edge
        let mut els = grid(4, 10.0, &[]);
        let split = |els: &mut Vec<PartElement>, cell: usize, next: u32| {
            let k = els.iter().position(|e| e.label == cell as u32 + 1).unwrap();
            let q = els.remove(k);
            let (n, x) = (&q.nodes, &q.xyz);
            els.push(PartElement { label: next, pid: 1, nodes: vec![n[0], n[1], n[2]], xyz: vec![x[0], x[1], x[2]] });
            els.push(PartElement { label: next + 1, pid: 1, nodes: vec![n[0], n[2], n[3]], xyz: vec![x[0], x[2], x[3]] });
        };
        split(&mut els, 4 + 1, 100);
        split(&mut els, 0, 200);
        let r = structured_report(&els, 1000.0);
        assert_eq!(r.tria_pairs, vec![(100, 101), (200, 201)]);
        assert_eq!(r.trias_on_edge, vec![200, 201]);
        // the diagonal's ends become irregular (valence 5 at two interior nodes of the inner split)
        assert!(r.totals.irregular >= 1);
        assert!(!r.passes());
    }

    #[test]
    fn a_part_boundary_excludes_its_nodes_and_splits_the_units() {
        let mut els = grid(6, 10.0, &[]);
        for e in &mut els {
            if e.xyz.iter().all(|p| p[0] >= 30.0) {
                e.pid = 2;
            }
        }
        let r = structured_report(&els, 1000.0);
        assert_eq!(r.units.len(), 2);
        // interior nodes: x = 10, 20 and 40, 50 (x = 30 is the part boundary), y = 10 … 50
        assert_eq!(r.totals.interior, 4 * 5);
    }

    #[test]
    fn an_irregular_node_on_a_curved_region_is_reported() {
        // a fan of five quads around one node, folded 10° along a line through it
        let c = [0.0, 0.0, 0.0];
        let mut pts = Vec::new();
        for k in 0..10 {
            let a = k as f64 * std::f64::consts::TAU / 10.0;
            let r = if k % 2 == 0 { 10.0 } else { 14.0 };
            let (x, y) = (r * a.cos(), r * a.sin());
            pts.push([x, y, if y > 0.0 { y * 10f64.to_radians().tan() } else { 0.0 }]);
        }
        let mut els = Vec::new();
        for q in 0..5 {
            let ids = [1u32, 2 + 2 * q as u32, 3 + 2 * q as u32, 2 + ((2 * q + 2) % 10) as u32];
            let xyz = vec![c, pts[2 * q], pts[2 * q + 1], pts[(2 * q + 2) % 10]];
            els.push(PartElement { label: q as u32 + 1, pid: 1, nodes: ids.to_vec(), xyz });
        }
        let r = structured_report(&els, 1000.0);
        assert_eq!(r.curved_irregular, vec![1], "{r:?}");
    }
}
