//! The acceptance report of a shell mesh as HyperMesh-aligned quality checks count it: the eleven
//! thresholds of a [`QualityProfile`] and two connectivity gates. The counts reproduce such a
//! reference implementation's exactly on production meshes of 8 000 to 119 000 shells (dual
//! runs: every threshold, first-time pass, flips, tiers and false connections equal).
//!
//! - Thresholds, each counted over its own elements, strictly beyond its limit: Jacobian, aspect,
//!   skew, warp, minimum and maximum angle and taper over quadrilaterals; minimum and maximum
//!   angle over triangles; minimum and maximum edge length over both. An element passes first
//!   time when no shape threshold fails it (edge lengths are counted, not charged). An undefined
//!   quadrilateral skew (a bowtie) counts as 0°, as the reference computes it.
//! - Normal consistency: two elements sharing an edge whose normals are within 10° of parallel
//!   belong to one planar cluster; there, normals 170° or more apart are a flipped element. An
//!   element's normal is its triangle's, or the mean of a quadrilateral's two P0–P2 halves when
//!   they agree within 5° (a warped quadrilateral has none and is not judged).
//! - Coincident nodes: distinct nodes of the shells (unmerged) within 2 mm, in tiers of 0.1,
//!   0.5, 1 and 2 mm. In the 1 mm band a pair whose nodes share an element is a sliver (only a
//!   remesh fixes it); the others are false connections. The gates pass with no flip, no pair
//!   within 0.1 mm and no false connection.

use std::collections::{BTreeMap, BTreeSet, HashMap};

use super::hm::{QualityProfile, hm_quad, hm_tri};

type P = [f64; 3];

/// A shell element: its label, corner node labels and their positions (three or four), in any
/// length unit (`metre` of [`hm_report`] says which).
#[derive(Debug, Clone, PartialEq)]
pub struct ShellElement {
    pub label: u32,
    pub nodes: Vec<u32>,
    pub xyz: Vec<P>,
}

/// One threshold's count.
#[derive(Debug, Clone, PartialEq)]
pub struct Threshold {
    pub key: &'static str,
    /// What it checks, with its limit, in words (lengths in mm).
    pub label: String,
    /// The limit (degrees for angles; lengths in the elements' unit).
    pub limit: f64,
    /// True for a lower bound.
    pub minimum: bool,
    pub failing: usize,
    pub total: usize,
}

/// A pair of distinct nodes closer than the widest tier.
#[derive(Debug, Clone, PartialEq)]
pub struct NodePair {
    pub nodes: (u32, u32),
    /// In the elements' unit.
    pub distance: f64,
    /// Both nodes belong to one element.
    pub same_element: bool,
    /// The elements using either node.
    pub elements: Vec<u32>,
}

/// Two elements whose normals are flipped against each other across a shared edge.
#[derive(Debug, Clone, PartialEq)]
pub struct Flip {
    pub elements: (u32, u32),
    /// Degrees.
    pub angle: f64,
}

#[derive(Debug, Clone, PartialEq)]
pub struct HmReport {
    pub quads: usize,
    pub trias: usize,
    /// The eleven thresholds, in the reference's order.
    pub thresholds: Vec<Threshold>,
    /// Elements failing a shape threshold, by label, with the thresholds they fail.
    pub failing: BTreeMap<u32, Vec<&'static str>>,
    pub flips: Vec<Flip>,
    /// Pairs within [`TIERS`]' widest tier, closest first.
    pub pairs: Vec<NodePair>,
    /// The elements' length unit per metre.
    pub metre: f64,
}

/// The coincident-node tiers, in metres, and their names.
pub const TIERS: [(f64, &str); 4] = [
    (1e-4, "le_0.1mm"), // unit-factors: the caliber's 0.1 mm, in metres
    (5e-4, "le_0.5mm"), // unit-factors: 0.5 mm
    (1e-3, "le_1.0mm"), // unit-factors: 1 mm
    (2e-3, "le_2.0mm"), // unit-factors: 2 mm
];
/// The band whose pairs are false connections unless they are slivers (the 1 mm tier).
const BAND: usize = 2;
/// Millimetres per metre, for the labels.
const MM: f64 = 1e3; // unit-factors: a label's millimetres
/// Two normals within this of parallel (degrees) are one planar cluster.
const CLUSTER: f64 = 10.0;
/// Normals at least this far apart in one cluster are flipped (degrees).
const FLIP: f64 = 170.0;
/// A quadrilateral whose halves' normals differ by more than this (degrees) has no normal.
const PLANAR: f64 = 5.0;
/// Below this a normal has no direction (the reference's guard).
const TINY: f64 = 1e-12; // unit-factors: a division guard

impl HmReport {
    /// The pairs counted in each tier.
    pub fn tiers(&self) -> [(&'static str, usize); 4] {
        TIERS.map(|(d, name)| (name, self.pairs.iter().filter(|p| p.distance <= d * self.metre).count()))
    }

    /// In the 1 mm band: (slivers, false connections).
    pub fn band(&self) -> (usize, usize) {
        let band: Vec<&NodePair> = self.pairs.iter().filter(|p| p.distance <= TIERS[BAND].0 * self.metre).collect();
        let slivers = band.iter().filter(|p| p.same_element).count();
        (slivers, band.len() - slivers)
    }

    pub fn gates_pass(&self) -> bool {
        self.flips.is_empty() && self.tiers()[0].1 == 0 && self.band().1 == 0
    }
}

fn sub(a: P, b: P) -> P {
    [a[0] - b[0], a[1] - b[1], a[2] - b[2]]
}
fn cross(a: P, b: P) -> P {
    [a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0]]
}
fn dot(a: P, b: P) -> f64 {
    a[0] * b[0] + a[1] * b[1] + a[2] * b[2]
}
fn norm(a: P) -> f64 {
    dot(a, a).sqrt()
}
fn unit_or_raw(a: P) -> P {
    let n = norm(a);
    if n > TINY { a.map(|x| x / n) } else { a }
}
fn angle(u: P, v: P) -> f64 {
    dot(u, v).clamp(-1.0, 1.0).acos().to_degrees()
}

/// The reference's element normal (see the module docs).
fn normal(e: &ShellElement) -> Option<P> {
    let p = &e.xyz;
    match p.len() {
        3 => Some(unit_or_raw(cross(sub(p[1], p[0]), sub(p[2], p[0])))),
        4 => {
            let n1 = unit_or_raw(cross(sub(p[1], p[0]), sub(p[2], p[0])));
            let n2 = unit_or_raw(cross(sub(p[2], p[0]), sub(p[3], p[0])));
            if angle(n1, n2) > PLANAR {
                return None;
            }
            let mean = [n1[0] + n2[0], n1[1] + n2[1], n1[2] + n2[2]];
            (norm(mean) > TINY).then(|| mean.map(|x| x / norm(mean)))
        }
        _ => None,
    }
}

fn flips(elements: &[ShellElement]) -> Vec<Flip> {
    let normals: Vec<Option<P>> = elements.iter().map(normal).collect();
    let mut by_edge: BTreeMap<(u32, u32), Vec<usize>> = BTreeMap::new();
    for (i, e) in elements.iter().enumerate() {
        if normals[i].is_none() {
            continue;
        }
        let k = e.nodes.len();
        for j in 0..k {
            let (a, b) = (e.nodes[j], e.nodes[(j + 1) % k]);
            by_edge.entry((a.min(b), a.max(b))).or_default().push(i);
        }
    }
    let mut out = Vec::new();
    for owners in by_edge.values().filter(|o| o.len() > 1) {
        for (x, &a) in owners.iter().enumerate() {
            for &b in &owners[x + 1..] {
                let (Some(na), Some(nb)) = (normals[a], normals[b]) else { continue };
                let t = angle(na, nb);
                if t.min(180.0 - t) <= CLUSTER && t >= FLIP {
                    out.push(Flip { elements: (elements[a].label, elements[b].label), angle: t });
                }
            }
        }
    }
    out
}

/// Distinct shell nodes within `within` (the elements' unit) of each other, on a uniform grid.
fn pairs(elements: &[ShellElement], within: f64) -> Vec<NodePair> {
    let mut at: BTreeMap<u32, P> = BTreeMap::new();
    let mut owners: BTreeMap<u32, BTreeSet<u32>> = BTreeMap::new();
    for e in elements {
        for (n, x) in e.nodes.iter().zip(&e.xyz) {
            at.insert(*n, *x);
            owners.entry(*n).or_default().insert(e.label);
        }
    }
    let cell = within.max(f64::MIN_POSITIVE);
    let key = |x: P| x.map(|v| (v / cell).floor() as i64);
    let mut grid: HashMap<[i64; 3], Vec<(u32, P)>> = HashMap::new();
    for (n, x) in &at {
        grid.entry(key(*x)).or_default().push((*n, *x));
    }
    let mut out = Vec::new();
    for (n, x) in &at {
        let k = key(*x);
        for dx in -1..=1 {
            for dy in -1..=1 {
                for dz in -1..=1 {
                    for (m, y) in grid.get(&[k[0] + dx, k[1] + dy, k[2] + dz]).into_iter().flatten() {
                        if m <= n {
                            continue;
                        }
                        let d = norm(sub(*y, *x));
                        if d <= within {
                            let (a, b) = (owners.get(n).cloned().unwrap_or_default(), owners.get(m).cloned().unwrap_or_default());
                            let same_element = a.intersection(&b).next().is_some();
                            out.push(NodePair { nodes: (*n, *m), distance: d, same_element, elements: a.union(&b).copied().collect() });
                        }
                    }
                }
            }
        }
    }
    out.sort_by(|p, q| p.distance.total_cmp(&q.distance).then(p.nodes.cmp(&q.nodes)));
    out
}

/// The report of `elements` (three- and four-node shells; others are left out by the caller),
/// whose coordinates are in a unit of which a metre is `metre` (1 for SI, 1000 for millimetres).
pub fn hm_report(profile: &QualityProfile, elements: &[ShellElement], metre: f64) -> HmReport {
    let quads: Vec<(u32, super::hm::HmQuad)> =
        elements.iter().filter_map(|e| <[P; 4]>::try_from(e.xyz.as_slice()).ok().map(|p| (e.label, hm_quad(&p)))).collect();
    let trias: Vec<(u32, super::hm::HmTri)> =
        elements.iter().filter_map(|e| <[P; 3]>::try_from(e.xyz.as_slice()).ok().map(|p| (e.label, hm_tri(&p)))).collect();
    let pr = profile;
    let deg = |v: f64| format!("{v}°");
    let mm = |v: f64| format!("{} millimetres", v * MM);
    let (length_min, length_max) = (pr.length_min * metre, pr.length_max * metre);
    // (key, label, limit, minimum, values per element)
    let q = |f: fn(&super::hm::HmQuad) -> f64| quads.iter().map(|(l, m)| (*l, f(m))).collect::<Vec<_>>();
    let t = |f: fn(&super::hm::HmTri) -> f64| trias.iter().map(|(l, m)| (*l, f(m))).collect::<Vec<_>>();
    let lengths = |min: bool| -> Vec<(u32, f64)> {
        let mut v: Vec<(u32, f64)> = quads.iter().map(|(l, m)| (*l, if min { m.edge_min } else { m.edge_max })).collect();
        v.extend(trias.iter().map(|(l, m)| (*l, if min { m.edge_min } else { m.edge_max })));
        v
    };
    let rows: Vec<(&'static str, String, f64, bool, Vec<(u32, f64)>, bool)> = vec![
        ("jac", format!("jacobian ≥ {}", pr.jacobian_min), pr.jacobian_min, true, q(|m| m.jacobian), true),
        ("aspect", format!("aspect ≤ {}", pr.aspect_max), pr.aspect_max, false, q(|m| m.aspect), true),
        ("skew", format!("skew ≤ {}", deg(pr.skew_max)), pr.skew_max, false, q(|m| if m.skew_defined { m.skew } else { 0.0 }), true),
        ("warp", format!("warpage ≤ {}", deg(pr.warp_max)), pr.warp_max, false, q(|m| m.warp), true),
        ("minangle", format!("quad min angle ≥ {}", deg(pr.quad_angle_min)), pr.quad_angle_min, true, q(|m| m.min_angle), true),
        ("maxangle", format!("quad max angle ≤ {}", deg(pr.quad_angle_max)), pr.quad_angle_max, false, q(|m| m.max_angle), true),
        ("taper", format!("taper ≤ {}", pr.taper_max), pr.taper_max, false, q(|m| m.taper), true),
        ("tminangle", format!("tria min angle ≥ {}", deg(pr.tri_angle_min)), pr.tri_angle_min, true, t(|m| m.min_angle), true),
        ("tmaxangle", format!("tria max angle ≤ {}", deg(pr.tri_angle_max)), pr.tri_angle_max, false, t(|m| m.max_angle), true),
        ("minlength", format!("min length ≥ {}", mm(pr.length_min)), length_min, true, lengths(true), false),
        ("maxlength", format!("max length ≤ {}", mm(pr.length_max)), length_max, false, lengths(false), false),
    ];
    let mut failing: BTreeMap<u32, Vec<&'static str>> = BTreeMap::new();
    let thresholds = rows
        .into_iter()
        .map(|(key, label, limit, minimum, values, shape)| {
            let fails: Vec<u32> = values.iter().filter(|(_, v)| if minimum { *v < limit } else { *v > limit }).map(|(l, _)| *l).collect();
            if shape {
                for l in &fails {
                    failing.entry(*l).or_default().push(key);
                }
            }
            Threshold { key, label, limit, minimum, failing: fails.len(), total: values.len() }
        })
        .collect();
    HmReport {
        quads: quads.len(),
        trias: trias.len(),
        thresholds,
        failing,
        flips: flips(elements),
        pairs: pairs(elements, TIERS[3].0 * metre),
        metre,
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn quad(label: u32, nodes: [u32; 4], xyz: [P; 4]) -> ShellElement {
        ShellElement { label, nodes: nodes.to_vec(), xyz: xyz.to_vec() }
    }

    const MM1: f64 = 1e-3; // unit-factors: a millimetre, in metres

    #[test]
    fn the_report_counts_thresholds_and_gates_as_the_reference_does() {
        let s = 10.0 * MM1;
        let at = |x: f64, y: f64| [x * s, y * s, 0.0];
        let mut e = vec![
            // A good square, and its neighbour flipped (nodes in the opposite order).
            quad(1, [1, 2, 3, 4], [at(0.0, 0.0), at(1.0, 0.0), at(1.0, 1.0), at(0.0, 1.0)]),
            quad(2, [2, 3, 6, 5], [at(1.0, 0.0), at(1.0, 1.0), at(2.0, 1.0), at(2.0, 0.0)]),
            // A long thin quad: aspect 6, and its long edges 60 mm (too long).
            quad(3, [7, 8, 9, 10], [at(5.0, 0.0), at(11.0, 0.0), at(11.0, 1.0), at(5.0, 1.0)]),
        ];
        // A triangle with a 10° corner: tria min angle fails.
        let tip = [20.0 * s, 0.0, 0.0];
        let a = 10f64.to_radians();
        e.push(ShellElement { label: 4, nodes: vec![11, 12, 13], xyz: vec![tip, [tip[0] + s, 0.0, 0.0], [tip[0] + s * a.cos(), s * a.sin(), 0.0]] });
        // Unmerged neighbours: node 21 0.05 mm from node 6 (a duplicate), node 22 0.4 mm from
        // node 9 (a false connection).
        e.push(quad(5, [21, 23, 24, 25], [[2.0 * s + 0.05 * MM1, s, 0.0], at(3.0, 1.0), at(3.0, 2.0), at(2.0, 2.0)]));
        e.push(quad(6, [22, 26, 27, 28], [[11.0 * s + 0.4 * MM1, s, 0.0], at(12.0, 1.0), at(12.0, 2.0), at(11.0, 2.0)]));
        let r = hm_report(&QualityProfile::hm_4_9(), &e, 1.0);
        assert_eq!((r.quads, r.trias), (5, 1));
        let count = |k: &str| r.thresholds.iter().find(|t| t.key == k).map(|t| (t.failing, t.total)).unwrap();
        assert_eq!(r.thresholds.len(), 11);
        assert_eq!(count("aspect"), (1, 5));
        assert_eq!(count("tminangle"), (1, 1));
        assert_eq!(count("maxlength"), (1, 6));
        // The triangle's short edge, 2 s sin 5° = 1.7 mm (counted, not charged).
        assert_eq!(count("minlength"), (1, 6));
        assert_eq!(r.failing.iter().map(|(l, k)| (*l, k.clone())).collect::<Vec<_>>(), vec![(3, vec!["aspect"]), (4, vec!["tminangle"])]);
        assert_eq!(r.flips.len(), 1, "{:?}", r.flips);
        assert_eq!(r.flips[0].elements, (1, 2));
        // The triangle's 1.7 mm edge is a pair of the 2 mm tier too (one element: not charged).
        assert_eq!(r.tiers().map(|t| t.1), [1, 2, 2, 3]);
        assert_eq!(r.band(), (0, 2));
        assert!(!r.gates_pass());
        // A short edge within one element is a sliver, not a false connection.
        let sliver = vec![quad(1, [1, 2, 3, 4], [at(0.0, 0.0), [0.8 * MM1, 0.0, 0.0], at(1.0, 1.0), at(0.0, 1.0)])];
        let r = hm_report(&QualityProfile::hm_4_9(), &sliver, 1.0);
        assert_eq!(r.band(), (1, 0));
        assert!(r.flips.is_empty() && r.gates_pass());
    }
}
