//! Shell element quality as HyperMesh's element checks report it, for meshes that must pass the
//! same gates (`QualityProfile::hm_4_9`, the defaults of its quality criteria 4.9).
//!
//! The definitions were measured on HyperMesh 2026 with synthetic quadrilaterals and triangles
//! (planar, warped, concave, folded, degenerate) and reproduce its values to round-off, except the
//! Jacobian of a warped quadrilateral, which HyperMesh lowers in a way not yet reproduced: here it
//! is the planar value of the element projected onto its mean plane, flagged by
//! `jacobian_aligned: false`.
//!
//! - aspect: longest over shortest edge.
//! - angles: 3D corner angles; a quadrilateral corner that turns against the element normal
//!   (P2 − P0) × (P3 − P1) is reflex and reported as 360° − angle.
//! - skew: quadrilateral, 90° less the angle between the two lines joining opposite edge
//!   midpoints (90° when one has no length, as for a bowtie); triangle, the largest over the
//!   corners of 90° less the angle between the median and the opposite edge.
//! - warp: the larger dihedral angle of the two diagonal splits, P0–P2 and P1–P3 (180° for a
//!   concave quadrilateral).
//! - taper: max |Aᵢ / mean(A) − 1| over the four corner triangles Aᵢ = ½ |(Pᵢ₊₁ − Pᵢ) × (Pᵢ₋₁ − Pᵢ)|.
//! - Jacobian: min / max of the determinant at the 2 × 2 Gauss points of the element projected
//!   onto its mean plane; −1 when no determinant is positive.

type P = [f64; 3];

/// Added to a product of lengths before dividing by it, so a zero-length vector gives a finite angle.
const GUARD: f64 = 1e-12; // unit-factors: a division guard, far below any element's size
/// A line counts as having no length below this fraction of the element's size.
const NO_LENGTH: f64 = 1e-12; // unit-factors: relative to the element's size
/// The shortest edge an aspect ratio divides by.
const EDGE_FLOOR: f64 = 1e-9; // unit-factors: a division floor for the shortest edge

fn sub(a: P, b: P) -> P {
    [a[0] - b[0], a[1] - b[1], a[2] - b[2]]
}
fn add(a: P, b: P) -> P {
    [a[0] + b[0], a[1] + b[1], a[2] + b[2]]
}
fn scale(a: P, s: f64) -> P {
    [a[0] * s, a[1] * s, a[2] * s]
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
/// The angle between two vectors in degrees (0 when one has no length).
fn angle(a: P, b: P) -> f64 {
    (dot(a, b) / (norm(a) * norm(b) + GUARD)).clamp(-1.0, 1.0).acos().to_degrees()
}
/// The angle between two plane normals in degrees, by atan2 (no round-off near 0).
fn dihedral(a: P, b: P) -> f64 {
    norm(cross(a, b)).atan2(dot(a, b)).to_degrees()
}
/// 90° less the angle between two lines (unsigned), 90° when either has no length.
fn skew_of(a: P, b: P, size: f64) -> f64 {
    if norm(a) <= NO_LENGTH * size || norm(b) <= NO_LENGTH * size {
        return 90.0;
    }
    90.0 - (dot(a, b).abs() / (norm(a) * norm(b))).clamp(0.0, 1.0).acos().to_degrees()
}

/// The quality of a four-node shell element, corners in order.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct HmQuad {
    pub jacobian: f64,
    pub aspect: f64,
    /// Degrees.
    pub skew: f64,
    /// Degrees.
    pub warp: f64,
    pub taper: f64,
    /// Degrees.
    pub min_angle: f64,
    /// Degrees (above 180 at a reflex corner).
    pub max_angle: f64,
    /// The shortest and longest edges (HyperMesh's "min length" differs from `edge_min` on skewed
    /// elements).
    pub edge_min: f64,
    pub edge_max: f64,
    /// False when the element is warped: its Jacobian is then the planar value of its projection,
    /// which HyperMesh does not report.
    pub jacobian_aligned: bool,
    /// False when a line joining opposite edge midpoints has no length (a bowtie): HyperMesh
    /// reports the skew as 90°, the acceptance count ([`super::hm_report`]) as 0°.
    pub skew_defined: bool,
}

/// The quality of a three-node shell element.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct HmTri {
    pub aspect: f64,
    /// Degrees.
    pub skew: f64,
    /// Degrees.
    pub min_angle: f64,
    /// Degrees.
    pub max_angle: f64,
    pub edge_min: f64,
    pub edge_max: f64,
}

/// Warp below which a quadrilateral counts as planar for the Jacobian (degrees).
const PLANAR_WARP: f64 = 1e-5;

pub fn hm_quad(p: &[P; 4]) -> HmQuad {
    let at = |i: usize| p[i % 4];
    let edges: Vec<f64> = (0..4).map(|i| norm(sub(at(i + 1), at(i)))).collect();
    let (edge_min, edge_max) = (edges.iter().copied().fold(f64::INFINITY, f64::min), edges.iter().copied().fold(0.0, f64::max));
    let size = edge_max.max(f64::MIN_POSITIVE);
    let normal = cross(sub(at(2), at(0)), sub(at(3), at(1)));
    let corner = |i: usize| {
        let (next, prev) = (sub(at(i + 1), at(i)), sub(at(i + 3), at(i)));
        let a = angle(prev, next);
        if dot(cross(next, prev), normal) < 0.0 { 360.0 - a } else { a }
    };
    let angles: Vec<f64> = (0..4).map(corner).collect();
    let warp = dihedral(cross(sub(at(1), at(0)), sub(at(2), at(0))), cross(sub(at(2), at(0)), sub(at(3), at(0))))
        .max(dihedral(cross(sub(at(2), at(1)), sub(at(3), at(1))), cross(sub(at(3), at(1)), sub(at(0), at(1)))));
    let areas: Vec<f64> = (0..4).map(|i| 0.5 * norm(cross(sub(at(i + 1), at(i)), sub(at(i + 3), at(i))))).collect();
    let mean = areas.iter().sum::<f64>() / 4.0;
    let taper = if mean > 1e-300 { areas.iter().map(|a| (a / mean - 1.0).abs()).fold(0.0, f64::max) } else { 1.0 };
    let m1 = sub(scale(add(at(1), at(2)), 0.5), scale(add(at(0), at(3)), 0.5));
    let m2 = sub(scale(add(at(2), at(3)), 0.5), scale(add(at(0), at(1)), 0.5));
    let skew = skew_of(m1, m2, size);
    let skew_defined = norm(m1) > NO_LENGTH * size && norm(m2) > NO_LENGTH * size;
    HmQuad {
        jacobian: planar_jacobian(p),
        aspect: edge_max / edge_min.max(EDGE_FLOOR),
        skew,
        warp,
        taper,
        min_angle: angles.iter().copied().fold(f64::INFINITY, f64::min),
        max_angle: angles.iter().copied().fold(0.0, f64::max),
        edge_min,
        edge_max,
        jacobian_aligned: warp < PLANAR_WARP,
        skew_defined,
    }
}

/// min / max of det J at the 2 × 2 Gauss points of the element projected onto its mean plane
/// (the sum of the two triangle normals of the P0–P2 split); −1 when none is positive.
fn planar_jacobian(p: &[P; 4]) -> f64 {
    let dets = planar_determinants(p);
    let max = dets.iter().copied().fold(f64::NEG_INFINITY, f64::max);
    if max > 0.0 { dets.iter().copied().fold(f64::INFINITY, f64::min) / max } else { -1.0 }
}

fn planar_determinants(p: &[P; 4]) -> Vec<f64> {
    let n1 = cross(sub(p[1], p[0]), sub(p[2], p[0]));
    let n2 = cross(sub(p[2], p[0]), sub(p[3], p[0]));
    let n = add(n1, n2);
    let n = scale(n, 1.0 / (norm(n) + GUARD));
    let u0 = sub(p[1], p[0]);
    let u = sub(u0, scale(n, dot(u0, n)));
    let u = scale(u, 1.0 / (norm(u) + GUARD));
    let v = cross(n, u);
    let x: Vec<[f64; 2]> = p.iter().map(|q| [dot(sub(*q, p[0]), u), dot(sub(*q, p[0]), v)]).collect();
    let g = 1.0 / 3f64.sqrt();
    let dets: Vec<f64> = [(-g, -g), (g, -g), (g, g), (-g, g)]
        .iter()
        .map(|&(s, t)| {
            let dn = [[-(1.0 - t), -(1.0 - s)], [1.0 - t, -(1.0 + s)], [1.0 + t, 1.0 + s], [-(1.0 + t), 1.0 - s]];
            let mut j = [[0.0; 2]; 2];
            for (d, xi) in dn.iter().zip(&x) {
                for a in 0..2 {
                    for b in 0..2 {
                        j[a][b] += d[a] / 4.0 * xi[b];
                    }
                }
            }
            j[0][0] * j[1][1] - j[0][1] * j[1][0]
        })
        .collect();
    dets
}

pub fn hm_tri(p: &[P; 3]) -> HmTri {
    let at = |i: usize| p[i % 3];
    let edges: Vec<f64> = (0..3).map(|i| norm(sub(at(i + 1), at(i)))).collect();
    let (edge_min, edge_max) = (edges.iter().copied().fold(f64::INFINITY, f64::min), edges.iter().copied().fold(0.0, f64::max));
    let size = edge_max.max(f64::MIN_POSITIVE);
    let angles: Vec<f64> = (0..3).map(|i| angle(sub(at(i + 2), at(i)), sub(at(i + 1), at(i)))).collect();
    let skew = (0..3).map(|i| skew_of(sub(scale(add(at(i + 1), at(i + 2)), 0.5), at(i)), sub(at(i + 2), at(i + 1)), size)).fold(0.0, f64::max);
    HmTri {
        aspect: edge_max / edge_min.max(EDGE_FLOOR),
        skew,
        min_angle: angles.iter().copied().fold(f64::INFINITY, f64::min),
        max_angle: angles.iter().copied().fold(0.0, f64::max),
        edge_min,
        edge_max,
    }
}

/// Element quality gates. A quadrilateral is judged on Jacobian, aspect, skew, warp, angles and
/// taper; a triangle on its angles. Edge lengths are counted against their bounds in the report
/// but do not fail an element (a mesh is not repaired for them).
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct QualityProfile {
    pub name: &'static str,
    pub jacobian_min: f64,
    pub aspect_max: f64,
    pub skew_max: f64,
    pub warp_max: f64,
    pub quad_angle_min: f64,
    pub quad_angle_max: f64,
    pub taper_max: f64,
    pub tri_angle_min: f64,
    pub tri_angle_max: f64,
    /// Edge length bounds, in metres (quadrilaterals and triangles alike).
    pub length_min: f64,
    pub length_max: f64,
}

impl QualityProfile {
    /// HyperMesh's quality criteria 4.9 defaults: Jacobian ≥ 0.7, aspect ≤ 5, skew ≤ 60°, warp ≤
    /// 15°, quadrilateral angles 45°–135°, taper ≤ 0.5, triangle angles 20°–120°, edges 7.5 to
    /// 20 mm.
    pub fn hm_4_9() -> QualityProfile {
        QualityProfile {
            name: "hm-4.9",
            jacobian_min: 0.7,
            aspect_max: 5.0,
            skew_max: 60.0,
            warp_max: 15.0,
            quad_angle_min: 45.0,
            quad_angle_max: 135.0,
            taper_max: 0.5,
            tri_angle_min: 20.0,
            tri_angle_max: 120.0,
            length_min: 0.0075,
            length_max: 0.020,
        }
    }

    /// Signed constraints for a joint move; nonnegative means passing. Expanding the
    /// Jacobian into all Gauss-point pairs avoids differentiating a switching min/max.
    /// These inequalities are equivalent to the existing shape gates, not new limits.
    pub(crate) fn quad_constraints(&self, p: &[P; 4]) -> Option<Vec<f64>> {
        let q = hm_quad(p);
        let dets = planar_determinants(p);
        let mean = dets.iter().sum::<f64>() / 4.0;
        if !mean.is_finite() || mean <= 0.0 || self.jacobian_min <= 0.0 {
            return None;
        }
        let mut constraints: Vec<f64> =
            dets.iter().flat_map(|a| dets.iter().map(move |b| (a - self.jacobian_min * b) / (self.jacobian_min * mean))).collect();
        constraints.extend([
            (self.aspect_max - q.aspect) / self.aspect_max,
            (self.skew_max - q.skew) / self.skew_max,
            (self.warp_max - q.warp) / self.warp_max,
            (q.min_angle - self.quad_angle_min) / self.quad_angle_min,
            (self.quad_angle_max - q.max_angle) / self.quad_angle_max,
            (self.taper_max - q.taper) / self.taper_max,
        ]);
        Some(constraints)
    }

    fn quad_terms(&self, q: &HmQuad) -> [(&'static str, f64); 7] {
        let below = |v: f64, limit: f64| ((limit - v) / limit).max(0.0);
        let above = |v: f64, limit: f64| ((v - limit) / limit).max(0.0);
        [
            ("jacobian", below(q.jacobian, self.jacobian_min)),
            ("aspect", above(q.aspect, self.aspect_max)),
            ("skew", above(q.skew, self.skew_max)),
            ("warp", above(q.warp, self.warp_max)),
            ("min_angle", below(q.min_angle, self.quad_angle_min)),
            ("max_angle", above(q.max_angle, self.quad_angle_max)),
            ("taper", above(q.taper, self.taper_max)),
        ]
    }

    fn tri_terms(&self, t: &HmTri) -> [(&'static str, f64); 2] {
        [
            ("min_angle", ((self.tri_angle_min - t.min_angle) / self.tri_angle_min).max(0.0)),
            ("max_angle", ((t.max_angle - self.tri_angle_max) / self.tri_angle_max).max(0.0)),
        ]
    }

    /// How far a quadrilateral is outside the gates: each criterion's excess over its limit,
    /// relative to the limit, summed; 0 when it passes.
    pub fn violation_quad(&self, q: &HmQuad) -> f64 {
        self.quad_terms(q).iter().map(|(_, v)| v).sum()
    }

    pub fn violation_tri(&self, t: &HmTri) -> f64 {
        self.tri_terms(t).iter().map(|(_, v)| v).sum()
    }

    /// The criteria a quadrilateral fails.
    pub fn failures_quad(&self, q: &HmQuad) -> Vec<&'static str> {
        self.quad_terms(q).iter().filter(|(_, v)| *v > 0.0).map(|(k, _)| *k).collect()
    }

    pub fn failures_tri(&self, t: &HmTri) -> Vec<&'static str> {
        self.tri_terms(t).iter().filter(|(_, v)| *v > 0.0).map(|(k, _)| *k).collect()
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// HyperMesh 2026 element checks of synthetic elements: corners, then jacobian, aspect, skew,
    /// warpage, taper, min angle, max angle, min length, max length. Its "min length" is not the
    /// shortest edge (it is smaller on skewed elements), so only the longest edge is compared.
    // The reference values and coordinates are HyperMesh's own printouts, kept digit for digit.
    #[allow(clippy::approx_constant)]
    const QUADS: &[([P; 4], [f64; 9])] = &[
        (
            [[0.0, 0.0, 0.0], [10.0, 0.0, 0.0], [10.0, 10.0, 3.0], [0.0, 10.0, 0.0]],
            [
                0.9749097021190881,
                1.044030650891055,
                1.2608890951533311,
                23.44661725504677,
                0.04176453715111932,
                85.26376375432814,
                90.0,
                10.0,
                10.44030650891055,
            ],
        ),
        (
            [[0.0, 0.0, 0.0], [10.0, 0.0, 0.0], [10.0, 10.0, 0.0], [0.0, 10.0, 4.0]],
            [
                0.9565532106593087,
                1.0770329614269007,
                2.204227503972035,
                30.450314021355645,
                0.07041133380745138,
                82.07185823379778,
                90.0,
                10.0,
                10.770329614269007,
            ],
        ),
        (
            [[0.0, 0.0, 0.0], [10.0, 0.0, 2.0], [10.0, 10.0, 0.0], [0.0, 10.0, 0.0]],
            [
                0.9667177964265733,
                1.0198039027185568,
                0.5672942145361475,
                15.942368605628635,
                0.019328613780091063,
                87.79577249602796,
                90.0,
                10.0,
                10.198039027185569,
            ],
        ),
        (
            [[0.0, 0.0, 0.0], [12.0, 0.0, 1.0], [9.0, 8.0, -1.5], [-1.0, 10.0, 2.5]],
            [
                0.7487042737175611,
                1.352646663709864,
                17.556762259331023,
                49.20389020164281,
                0.18089816427235006,
                68.95193415695508,
                111.66369612962973,
                8.308284191510095,
                12.041594578792296,
            ],
        ),
        (
            [[0.0, 0.0, 0.0], [10.0, 0.0, 0.0], [10.0, 10.0, 0.0], [9.0, 1.0, -1.0]],
            [
                -0.6032888846529503,
                1.0976425998969035,
                76.03500542416268,
                169.9750121379243,
                0.9090832028291385,
                8.930141835901527,
                258.18108009014503,
                1.4142135623730951,
                10.0,
            ],
        ),
        (
            [[0.0, 0.0, 0.0], [10.0, 0.0, 0.0], [8.0, 8.0, 0.0], [2.0, 8.0, 0.0]],
            [0.7477360327542336, 1.6666666666666667, 0.0, 0.0, 0.25, 75.96375653207352, 104.0362434679265, 6.0, 10.0],
        ),
        (
            [[0.0, 0.0, 0.0], [10.0, 0.0, 0.0], [10.0, 4.0, 0.0], [0.0, 10.0, 0.0]],
            [
                0.6032888846529505,
                2.9154759474226504,
                16.699244233993625,
                0.0,
                0.42857142857142855,
                59.036243467926454,
                120.96375653207352,
                4.0,
                11.661903789690601,
            ],
        ),
        ([[0.0, 0.0, 0.0], [20.0, 0.0, 0.0], [20.0, 10.0, 0.0], [0.0, 10.0, 0.0]], [1.0, 2.0, 0.0, 0.0, 0.0, 90.0, 90.0, 10.0, 20.0]),
        ([[0.0, 0.0, 0.0], [0.0, 10.0, 0.0], [10.0, 10.0, 0.0], [10.0, 0.0, 0.0]], [1.0, 1.0, 0.0, 0.0, 0.0, 90.0, 90.0, 10.0, 10.0]),
        (
            [[0.0, 0.0, 0.0], [10.0, 10.0, 0.0], [10.0, 0.0, 0.0], [0.0, 10.0, 0.0]],
            [-1.0, 1.4142135623730951, 90.0, 180.0, 0.0, 45.0, 45.0, 7.0710678118654755, 14.142135623730951],
        ),
        (
            [[0.0, 0.0, 0.0], [10.0, 0.0, 1.0], [11.0, 9.0, 0.0], [1.0, 10.0, -1.0]],
            [
                0.9370224748827258,
                1.1085646858215366,
                2.5204084858265503,
                0.9639196313987519,
                0.05634130380098679,
                84.91284316047387,
                95.6411453329525,
                9.1104335791443,
                10.099504938362077,
            ],
        ),
        (
            [[0.0, 0.0, 0.0], [10.0, 0.0, 0.0], [4.0, 4.0, 0.0], [0.0, 10.0, 0.0]],
            [0.07179676972449088, 1.386750490563073, 46.39718102729638, 180.0, 1.0, 33.69006752597978, 202.6198649480404, 4.0, 10.0],
        ),
        (
            [
                [0.2546189443230027, 1.3827469005510853, 0.0],
                [9.873472703947854, -1.1420327694379513, 0.0],
                [12.060842369468178, 9.145008594497021, 0.0],
                [-1.0832724412759585, 11.606790113096709, 0.0],
            ],
            [
                0.7988145570834161,
                1.3447038764008281,
                9.98470756259617,
                0.0,
                0.19371836163021008,
                71.93666933692988,
                112.16257365842615,
                9.803013735454677,
                13.372663249545742,
            ],
        ),
        (
            [
                [1.6897152447266919, 2.827576349248603, 0.0],
                [12.909023090664672, -2.0309238799882037, 0.0],
                [8.125894728979718, 10.904367112049357, 0.0],
                [0.34921986408087413, 8.195904427631369, 0.0],
            ],
            [
                0.5821743205500646,
                2.492481844902241,
                24.955554476355687,
                8.537736462515939e-07,
                0.4574055438231817,
                46.29200627325592,
                127.43523796833318,
                5.533161323354142,
                13.791304143375458,
            ],
        ),
        (
            [
                [-0.4760673282068355, -2.6082063229629773, 0.0],
                [12.296275073079704, 2.0880802802711322, 0.0],
                [11.356958545891912, 7.139230157571394, 0.0],
                [-2.045970144223511, 12.618494601345976, 0.0],
            ],
            [
                0.5335413861133572,
                2.979403417011917,
                8.767400402564746,
                0.0,
                0.5268393968339228,
                61.878208499405304,
                122.76972724263277,
                5.137745675674767,
                15.3074170218436,
            ],
        ),
        (
            [
                [-0.43060384872939217, -1.663688233740398, 0.0],
                [10.113427541881927, 0.1529894065313928, 0.0],
                [12.052411884929956, 7.512242817968083, 0.0],
                [-1.714819996843267, 10.246583006975428, 0.0],
            ],
            [
                0.6492714314966899,
                1.8443356763128453,
                0.21555154115347364,
                8.537736462515939e-07,
                0.36833215486086196,
                72.61244577137401,
                114.5363544114954,
                7.595989618387686,
                14.036142274925037,
            ],
        ),
        (
            [
                [-2.817077712790854, 0.5963663498362903, 0.0],
                [7.470043388477121, 2.104657974243148, 0.0],
                [8.031960003098252, 10.06732227697558, 0.0],
                [-0.8404007322385505, 11.627947199660692, 0.0],
            ],
            [
                0.7799488841179277,
                1.4039865402090708,
                7.456006538421747,
                0.0,
                0.21412958336657736,
                71.50010703419753,
                102.37785034686942,
                7.982466604031836,
                11.207275669729107,
            ],
        ),
        (
            [
                [-2.7231670307047353, 1.7938997947782962, 0.0],
                [12.835211635165088, 0.3505269902974324, 0.0],
                [12.840382419285362, 8.309481696806845, 0.0],
                [-2.4022341164313885, 11.290583720801584, 0.0],
            ],
            [
                0.8910976190650848,
                1.9632205953072086,
                7.104188688603145,
                0.0,
                0.09974337387074965,
                80.86948629097867,
                101.02881862871214,
                7.925402347460657,
                15.62518709548329,
            ],
        ),
        (
            [
                [1.9870200438559777, -1.3182129582056745, 0.0],
                [10.627690399730826, 0.21896874925466836, 0.0],
                [11.065666625323434, 8.214657621656006, 0.0],
                [-1.8042198154053604, 12.27654575386803, 0.0],
            ],
            [
                0.6249173774703416,
                1.7624969006945956,
                15.52242110168875,
                8.537736462515939e-07,
                0.39981242632098385,
                56.9012251823221,
                104.38097987627752,
                8.007675301077166,
                14.113502899917167,
            ],
        ),
        (
            [
                [-0.6672748062704157, -0.5588819086689432, 0.0],
                [10.884693569050844, 0.4040769066140175, 0.0],
                [7.220934502739611, 8.916513827362472, 0.0],
                [0.7149783769528297, 9.205684252563753, 0.0],
            ],
            [
                0.668045626114549,
                1.7799998835457822,
                4.9785233268653855,
                0.0,
                0.34469191511481617,
                71.47801440660608,
                115.83203149887662,
                6.512379338514452,
                11.592034464161683,
            ],
        ),
        (
            [
                [0.9463858075494151, -0.8072309745477138, 0.16842873274931858],
                [12.85507281114781, -2.384152933961209, -0.5402120214778813],
                [8.098145678574298, 8.562426981919405, 1.44480855936758],
                [-1.0087853791846204, 8.210842259787656, 0.5810008041000017],
            ],
            [
                0.7897057131868177,
                1.3216837071085437,
                21.719607761861084,
                13.104094987726974,
                0.1997784761249585,
                58.84911639373144,
                109.93055986149528,
                9.02310100367335,
                12.099432809002074,
            ],
        ),
        (
            [
                [-1.305609404673897, -2.0471026360804676, 0.10630756586083923],
                [8.075439559003062, 1.8882379483585456, 0.8691857321906626],
                [7.887849078696915, 8.31473661044675, -0.9857369673039044],
                [0.9393525143664867, 9.923640996476895, 0.039250404216662815],
            ],
            [
                0.6196840608147767,
                1.8201696362622346,
                14.505225669627151,
                25.445356912384298,
                0.3774480190875539,
                56.754691635919954,
                108.90331692062206,
                6.691473190571705,
                12.179616323341396,
            ],
        ),
        (
            [
                [-1.7995806296006285, -1.9951661637581597, 1.146639025500495],
                [10.028424408199799, 0.1533669376289284, -0.015464133896381904],
                [12.56545546816435, 9.325020278662336, 0.06032763676377195],
                [-2.866009216430511, 12.561206844020344, -0.29069407722963225],
            ],
            [
                0.6524737090484538,
                1.657253682063703,
                1.3563785095867047,
                9.871649336513988,
                0.3641965267957197,
                73.91911134280446,
                115.57996647357106,
                9.497314817510034,
                15.771056464952663,
            ],
        ),
        (
            [
                [2.5161847786665996, -2.6308101803468205, 0.6833772002994434],
                [12.722576516463372, 2.014050151681717, -1.266049692225261],
                [11.693576385783617, 7.045695192573833, -0.402114558904479],
                [-0.952814988129739, 8.42646963849038, 1.0327901045196826],
            ],
            [
                0.6235686444785999,
                2.4582091690876733,
                7.999092090941417,
                11.018725201773716,
                0.4005298756803765,
                66.30887198317679,
                108.54046462755635,
                5.207943644106726,
                12.802214818035026,
            ],
        ),
        (
            [
                [-1.3169938807164503, 2.1604697941587183, 0.38286537753747885],
                [11.677378978311271, -1.6540146769068895, 1.1387435548022262],
                [11.524879515379887, 12.129321886613507, -0.20522955260848752],
                [-0.15094611870530983, 7.550166710188411, -1.1226092033298842],
            ],
            [
                0.5520502602026506,
                2.422858227234825,
                4.167706501022494,
                15.465737808575975,
                0.4896465508114458,
                69.81218667537793,
                120.89928763739006,
                5.71620100623152,
                13.849544636476022,
            ],
        ),
        (
            [
                [1.9016656716782903, -2.0208006208174054, 1.260552587801525],
                [9.382540941411945, -1.4371330659576296, -1.3606984476069437],
                [11.838348466241039, 11.502203695838778, -0.37307320211663786],
                [1.0567466208403227, 9.50488825180183, 1.44428951618624],
            ],
            [
                0.7978833893786298,
                1.6616558356725606,
                10.813693314215598,
                12.73730612114474,
                0.20078412704222412,
                69.86702748446596,
                102.84361973563755,
                7.948277775645902,
                13.207302149448532,
            ],
        ),
        (
            [
                [0.12275084839165773, -1.380133294228209, -0.0958499761293341],
                [10.519962205007653, -0.5591026466409978, -0.9389919307165434],
                [11.251807088795406, 8.6541118821769, 1.4612052183445234],
                [-0.7851308049973849, 10.766068181110912, -0.9192322321284876],
            ],
            [
                0.8085960424952506,
                1.3038781003989453,
                3.45806519504238,
                24.8076045599777,
                0.19571341784160695,
                75.31143718692557,
                97.56261284788512,
                9.54881486079196,
                12.45049058175064,
            ],
        ),
        (
            [
                [-2.3734117118273526, 0.726085749690776, 1.0409268365565678],
                [8.728631262637544, -2.882279624017291, 0.004080701911459039],
                [11.210099315479091, 10.901257108919301, 1.0461535986624426],
                [-0.029321330362091835, 9.393503696595943, 0.7677969524754715],
            ],
            [
                0.7279266124114223,
                1.5633875917498385,
                6.6862405906941405,
                9.061758480528624,
                0.268750544274817,
                72.1005361100936,
                112.70935316873215,
                8.982955722981313,
                14.043841514547184,
            ],
        ),
        (
            [[0.0, 0.0, 0.0], [10.0, 0.0, 0.0], [10.0, 10.0, 0.5], [0.0, 10.0, 0.0]],
            [
                0.9992790229343683,
                1.0012492197250393,
                0.035787497338304775,
                4.047209982619625,
                0.0012472729270150925,
                89.85711760873053,
                90.0,
                10.0,
                10.012492197250394,
            ],
        ),
        (
            [[0.0, 0.0, 0.0], [10.0, 0.0, 0.5], [10.0, 10.0, 0.0], [0.0, 10.0, 0.5]],
            [0.9971174093153213, 1.0, 0.0, 8.089382470772563, 0.0, 89.85711760873053, 89.85711760873053, 10.012461064024343, 10.012492197250394],
        ),
        (
            [[0.0, 0.0, 0.0], [10.0, 0.0, 0.0], [8.0, 8.0, 0.5], [2.0, 8.0, 0.0]],
            [
                0.7466613505061519,
                1.6609095970747993,
                0.05589833034365199,
                6.736560967517415,
                0.24919385780101644,
                75.96375653207352,
                103.98677043307572,
                6.020797289396148,
                10.0,
            ],
        ),
        (
            [[0.0, 0.0, 0.0], [10.0, 0.0, 0.0], [10.0, 10.0, 1.0], [0.0, 10.0, 0.0]],
            [
                0.9971245874858102,
                1.004987562112089,
                0.14288239126946678,
                8.069301159393786,
                0.004956713121970593,
                89.43270578546384,
                90.0,
                10.0,
                10.04987562112089,
            ],
        ),
        (
            [[0.0, 0.0, 0.0], [10.0, 0.0, 1.0], [10.0, 10.0, 0.0], [0.0, 10.0, 1.0]],
            [0.9885192785921606, 1.0, 0.0, 16.09893395105679, 0.0, 89.43270578546384, 89.43270578546384, 10.04938301637971, 10.04987562112089],
        ),
        (
            [[0.0, 0.0, 0.0], [10.0, 0.0, 0.0], [8.0, 8.0, 1.0], [2.0, 8.0, 0.0]],
            [
                0.7434577101987866,
                1.643989873053573,
                0.22294133888343026,
                13.379743925614664,
                0.24686426345918677,
                75.96375653207352,
                103.84143320377996,
                6.082762530298219,
                10.0,
            ],
        ),
        (
            [[0.0, 0.0, 0.0], [10.0, 0.0, 0.0], [10.0, 10.0, 2.0], [0.0, 10.0, 0.0]],
            [
                0.988632303015198,
                1.0198039027185568,
                0.5672942145361475,
                15.942368605628635,
                0.019328613780091063,
                87.79577249602796,
                90.0,
                10.0,
                10.198039027185569,
            ],
        ),
        (
            [[0.0, 0.0, 0.0], [10.0, 0.0, 2.0], [10.0, 10.0, 0.0], [0.0, 10.0, 2.0]],
            [0.9548545675675327, 1.0, 0.0, 31.58633809652793, 0.0, 87.79577249602796, 87.79577249602796, 10.190493307301361, 10.198039027185569],
        ),
        (
            [[0.0, 0.0, 0.0], [10.0, 0.0, 0.0], [8.0, 8.0, 2.0], [2.0, 8.0, 0.0]],
            [
                0.7309416402450373,
                1.5811388300841895,
                0.8815083068059408,
                26.05396050285458,
                0.2387165885451289,
                75.96375653207352,
                103.30234084469824,
                6.324555320336759,
                10.0,
            ],
        ),
        (
            [[0.0, 0.0, 0.0], [10.0, 0.0, 0.0], [10.0, 10.0, 3.0], [0.0, 10.0, 0.0]],
            [
                0.9749097021190881,
                1.044030650891055,
                1.2608890951533311,
                23.44661725504677,
                0.04176453715111932,
                85.26376375432814,
                90.0,
                10.0,
                10.44030650891055,
            ],
        ),
        (
            [[0.0, 0.0, 0.0], [10.0, 0.0, 3.0], [10.0, 10.0, 0.0], [0.0, 10.0, 3.0]],
            [0.9012102191375385, 1.0, 0.0, 45.979535547217715, 0.0, 85.26376375432814, 85.26376375432814, 10.404656685059097, 10.44030650891055],
        ),
        (
            [[0.0, 0.0, 0.0], [10.0, 0.0, 0.0], [8.0, 8.0, 3.0], [2.0, 8.0, 0.0]],
            [
                0.7110868810168057,
                1.4907119849998598,
                1.946268670097055,
                37.50700692413539,
                0.22834655819410607,
                75.96375653207352,
                102.52880770915151,
                6.708203932499369,
                10.0,
            ],
        ),
        (
            [[0.0, 0.0, 0.0], [10.0, 0.0, 0.0], [10.0, 10.0, 4.0], [0.0, 10.0, 0.0]],
            [
                0.9565532106593087,
                1.0770329614269007,
                2.204227503972035,
                30.450314021355645,
                0.07041133380745138,
                82.07185823379778,
                90.0,
                10.0,
                10.770329614269007,
            ],
        ),
        (
            [[0.0, 0.0, 0.0], [10.0, 0.0, 4.0], [10.0, 10.0, 0.0], [0.0, 10.0, 4.0]],
            [0.8308713493739778, 1.0, 0.0, 58.99241699313286, 0.0, 82.07185823379778, 82.07185823379778, 10.667385033281393, 10.770329614269007],
        ),
        (
            [[0.0, 0.0, 0.0], [10.0, 0.0, 0.0], [8.0, 8.0, 4.0], [2.0, 8.0, 0.0]],
            [
                0.6852184033278995,
                1.386750490563073,
                3.372286683433913,
                47.48955292199916,
                0.21834452651152703,
                75.96375653207352,
                101.64234543708983,
                7.197883286739499,
                10.0,
            ],
        ),
        (
            [[0.0, 0.0, 0.0], [10.0, 0.0, 0.0], [10.0, 10.0, 6.0], [0.0, 10.0, 0.0]],
            [
                0.9089960158469675,
                1.1661903789690602,
                4.736236245671861,
                42.667925494108374,
                0.13864916027585064,
                74.65052298299187,
                90.0,
                10.0,
                11.661903789690601,
            ],
        ),
        (
            [[0.0, 0.0, 0.0], [10.0, 0.0, 6.0], [10.0, 10.0, 0.0], [0.0, 10.0, 6.0]],
            [0.6558400984359003, 1.0, 0.0, 80.63108442154517, 0.0, 74.65052298299187, 74.65052298299187, 11.245914290767741, 11.661903789690601],
        ),
        (
            [[0.0, 0.0, 0.0], [10.0, 0.0, 0.0], [8.0, 8.0, 6.0], [2.0, 8.0, 0.0]],
            [
                0.6216486461574641,
                1.2366938848016844,
                7.081881690285769,
                63.089257549576985,
                0.2045537291688892,
                73.89788624801398,
                99.87496139782128,
                8.0,
                10.198039027185569,
            ],
        ),
        (
            [[0.0, 0.0, 0.0], [10.0, 0.0, 0.0], [10.0, 10.0, 8.0], [0.0, 10.0, 0.0]],
            [
                0.8524787445728044,
                1.2806248474865698,
                7.928141766202202,
                52.428130680302345,
                0.21123463466808892,
                67.0303234276559,
                90.0,
                10.0,
                12.806248474865697,
            ],
        ),
        (
            [[0.0, 0.0, 0.0], [10.0, 0.0, 8.0], [10.0, 10.0, 0.0], [0.0, 10.0, 8.0]],
            [0.4603825533940075, 1.0, 0.0, 97.05413138211901, 0.0, 67.0303234276559, 67.0303234276559, 11.790860453923727, 12.806248474865697],
        ),
        (
            [[0.0, 0.0, 0.0], [10.0, 0.0, 0.0], [8.0, 8.0, 8.0], [2.0, 8.0, 0.0]],
            [
                0.5519815245204084,
                1.3932610920384718,
                11.536959032815474,
                73.89788624801399,
                0.19984802121688544,
                63.089257549576985,
                98.36747202035343,
                8.0,
                11.489125293076057,
            ],
        ),
    ];
    #[allow(clippy::approx_constant)]
    const TRIS: &[([P; 3], [f64; 9])] = &[
        (
            [[0.0, 0.0, 0.0], [10.0, 0.0, 0.0], [5.0, 8.660254037844386, 0.0]],
            [1.0, 1.0000000000134766, 8.916032356864889e-10, 0.0, 0.0, 59.99999999910841, 60.000000000445795, 10.0, 10.000000000134765],
        ),
        (
            [[0.0, 0.0, 0.0], [10.0, 0.0, 0.0], [3.0, 2.0, 0.0]],
            [1.0, 2.773500981126146, 65.30844183652194, 0.0, 0.0, 15.94539590092286, 130.36453657309735, 2.309401076758503, 10.0],
        ),
        (
            [[0.0, 0.0, 0.0], [10.0, 0.0, 0.0], [9.0, 1.0, 0.0]],
            [1.0, 7.071067811865475, 78.46537934635529, 0.0, 0.0, 6.340191745909949, 128.65980825409005, 1.1547005383792515, 10.0],
        ),
        (
            [[0.0, 0.0, 0.0], [10.0, 0.0, 2.0], [4.0, 7.0, -1.0]],
            [1.0, 1.2552918289216954, 14.471113339055705, 0.0, 0.0, 48.12416700272441, 69.17678518005354, 8.12403840463596, 10.198039027185569],
        ),
    ];

    fn near(ours: f64, theirs: f64, what: &str, i: usize) {
        assert!((ours - theirs).abs() <= 1e-6 * theirs.abs().max(1.0), "element {i} {what}: ours {ours}, reference {theirs}");
    }

    #[test]
    fn quadrilaterals_match_the_reference_checks() {
        let mut warped = 0;
        for (i, (p, r)) in QUADS.iter().enumerate() {
            let q = hm_quad(p);
            for (what, ours, theirs) in [
                ("aspect", q.aspect, r[1]),
                ("skew", q.skew, r[2]),
                ("warp", q.warp, r[3]),
                ("taper", q.taper, r[4]),
                ("min angle", q.min_angle, r[5]),
                ("max angle", q.max_angle, r[6]),
                ("max length", q.edge_max, r[8]),
            ] {
                near(ours, theirs, what, i);
            }
            if q.jacobian_aligned {
                near(q.jacobian, r[0], "jacobian", i);
            } else {
                warped += 1;
            }
        }
        assert!(warped >= 13, "the warped quadrilaterals are flagged: {warped}");
    }

    #[test]
    fn triangles_match_the_reference_checks() {
        for (i, (p, r)) in TRIS.iter().enumerate() {
            let t = hm_tri(p);
            for (what, ours, theirs) in [
                ("aspect", t.aspect, r[1]),
                ("skew", t.skew, r[2]),
                ("min angle", t.min_angle, r[5]),
                ("max angle", t.max_angle, r[6]),
                ("max length", t.edge_max, r[8]),
            ] {
                near(ours, theirs, what, i);
            }
        }
    }

    #[test]
    fn joint_constraints_preserve_the_original_shape_gates_and_units() {
        let profile = QualityProfile::hm_4_9();
        for scale in [1e-3, 1.0, 1e3] {
            for i in 1..8 {
                for j in 1..8 {
                    for z in [0.0, 0.17] {
                        let p = [[0.0, 0.0, 0.0], [1.0, 0.0, 0.0], [0.4 + 0.173 * i as f64, 0.5 + 0.191 * j as f64, z], [0.0, 1.0, 0.0]]
                            .map(|p| p.map(|v| v * scale));
                        let constraints = profile.quad_constraints(&p).unwrap();
                        assert_eq!(constraints.len(), 22);
                        assert_eq!(constraints.iter().all(|v| *v >= 0.0), profile.violation_quad(&hm_quad(&p)) == 0.0, "{p:?}");
                    }
                }
            }
        }
    }

    #[test]
    fn the_profile_measures_how_far_an_element_fails() {
        let gates = QualityProfile::hm_4_9();
        let square = hm_quad(&[[0.0, 0.0, 0.0], [10.0, 0.0, 0.0], [10.0, 10.0, 0.0], [0.0, 10.0, 0.0]]);
        assert_eq!(gates.violation_quad(&square), 0.0);
        assert!(gates.failures_quad(&square).is_empty());
        let trapezoid = hm_quad(&[[0.0, 0.0, 0.0], [30.0, 0.0, 0.0], [16.0, 2.0, 0.0], [14.0, 2.0, 0.0]]);
        let failed = gates.failures_quad(&trapezoid);
        assert!(failed.contains(&"aspect") && failed.contains(&"taper"), "{failed:?} {trapezoid:?}");
        assert!(gates.violation_quad(&trapezoid) > 0.0);
        let sliver = hm_tri(&[[0.0, 0.0, 0.0], [10.0, 0.0, 0.0], [5.0, 0.5, 0.0]]);
        assert_eq!(gates.failures_tri(&sliver), ["min_angle", "max_angle"]);
    }
}
