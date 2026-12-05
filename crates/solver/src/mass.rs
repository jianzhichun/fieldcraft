//! The mass, centre of mass and inertia of the analysed model, from its consistent mass matrix:
//! the rigid-body mass matrix Rᵀ M R, R the six rigid motions about the origin (the grid point
//! weight generator of Nastran's GPWG, MSC Nastran Reference Manual §9.6). Shells and beams add
//! their rotary inertia through their rotations; point masses and inertias are included; nodes
//! of no element and reference points carry no mass of their own.

use fieldcraft_model::Model;

use crate::analysis::{Assembled, MassKind, assemble, pattern};
use crate::system::Mesh;
use crate::{Error, Limits, Result};

/// What [`mass_properties`] finds, in the model's units (SI).
#[derive(Debug, Clone, Copy, PartialEq, serde::Serialize)]
pub struct MassProperties {
    /// The mass that moves with a rigid translation along X, Y and Z (equal unless point masses
    /// differ by direction).
    pub mass: [f64; 3],
    /// The centre of mass.
    pub centre: [f64; 3],
    /// The inertia tensor about the origin, and about the centre of mass (I = ∫ ρ (|r|² 1 − r rᵀ)).
    pub inertia_origin: [[f64; 3]; 3],
    pub inertia_centre: [[f64; 3]; 3],
}

/// The rigid-body mass matrix Rᵀ M R (translations X, Y, Z, then rotations about the origin's
/// axes) of a mass matrix on the mesh's degrees of freedom.
fn rigid_mass(mesh: &Mesh, m: &crate::sparse::Csr) -> [[f64; 6]; 6] {
    let n = m.n;
    let position = |slot: usize| match mesh.xyz.get(slot) {
        Some(x) => *x,
        None => mesh.points.get(slot - mesh.labels.len()).map(|p| p.xyz).unwrap_or_default(),
    };
    // R: column j at each degree of freedom.
    let mut r = vec![[0.0f64; 6]; n];
    for (d, row) in r.iter_mut().enumerate() {
        let Some((slot, kind)) = mesh.layout.locate(d) else { continue };
        let Some(c) = kind.direction() else { continue };
        if c < 3 {
            let x = position(slot);
            row[c] = 1.0;
            // Rotation about axis a: u = e_a × x.
            for a in 0..3 {
                let e = std::array::from_fn::<f64, 3, _>(|i| if i == a { 1.0 } else { 0.0 });
                let u = [e[1] * x[2] - e[2] * x[1], e[2] * x[0] - e[0] * x[2], e[0] * x[1] - e[1] * x[0]];
                row[3 + a] = u[c];
            }
        } else if let Some(x) = row.get_mut(c) {
            *x = 1.0;
        }
    }
    let mut out = [[0.0; 6]; 6];
    let mut column = vec![0.0; n];
    let mut product = vec![0.0; n];
    for j in 0..6 {
        column.iter_mut().zip(&r).for_each(|(c, row)| *c = row[j]);
        m.mul(&column, &mut product);
        for (i, line) in out.iter_mut().enumerate() {
            line[j] = r.iter().zip(&product).map(|(row, p)| row[i] * p).sum();
        }
    }
    out
}

/// The model's mass properties (3D models; every element needs a density).
pub fn mass_properties(model: &Model, limits: &Limits) -> Result<MassProperties> {
    let resolved = model.resolve_without_steps()?;
    let mesh = Mesh::new(model, &resolved, limits.max_dofs)?;
    if mesh.theory.is_some() {
        return Err(Error::NotSupported("mass properties of 2D models".into()));
    }
    let (graph, _) = pattern(&mesh);
    let Assembled { m, .. } = assemble(&mesh, &graph, Some(MassKind::Consistent))?;
    let m = m.ok_or_else(|| Error::Internal("mass matrix".into()))?;
    let g = rigid_mass(&mesh, &m);
    let mass = [g[0][0], g[1][1], g[2][2]];
    let total = (mass[0] + mass[1] + mass[2]) / 3.0;
    if !(total > 0.0 && total.is_finite()) {
        return Err(Error::Invalid(format!("the model's mass is {total}: give its materials densities")));
    }
    // The translation–rotation block is −m [c]×: each coordinate appears twice, averaged.
    let centre = [(g[1][5] - g[2][4]) / (2.0 * total), (g[2][3] - g[0][5]) / (2.0 * total), (g[0][4] - g[1][3]) / (2.0 * total)];
    let inertia_origin: [[f64; 3]; 3] = std::array::from_fn(|i| std::array::from_fn(|j| g[3 + i][3 + j]));
    let c2: f64 = centre.iter().map(|c| c * c).sum();
    let inertia_centre =
        std::array::from_fn(|i| std::array::from_fn(|j| inertia_origin[i][j] - total * (if i == j { c2 } else { 0.0 } - centre[i] * centre[j])));
    Ok(MassProperties { mass, centre, inertia_origin, inertia_centre })
}

/// The resultant of a static step's loads as the solver applies them (consistent nodal loads,
/// gravity on every element's mass): the force and its moment about `about`, in total and per
/// load, before anything is solved.
#[derive(Debug, Clone, PartialEq, serde::Serialize)]
pub struct Resultant {
    pub force: [f64; 3],
    pub moment: [f64; 3],
    /// (load, force, moment) for each load of the step.
    pub loads: Vec<(String, [f64; 3], [f64; 3])>,
    /// Per load, its audit: the area and centre it acts on, its pressure range, and the bands and
    /// near-feet split when [`Audit`] asks for them.
    pub details: Vec<LoadDetail>,
}

/// How a load audit splits a step: bands along one coordinate and a near-feet plane.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Audit {
    /// (axis 0..2, origin, band size) along that coordinate.
    pub split: Option<(usize, f64, f64)>,
    /// Below this Z plane (the model's units) a load counts as near the feet.
    pub near_feet: Option<f64>,
}

impl Audit {
    pub const NONE: Audit = Audit { split: None, near_feet: None };
}

/// One band of a coordinate split: the force and moment of the load's nodes in `[below, above)`.
#[derive(Debug, Clone, PartialEq, serde::Serialize)]
pub struct Band {
    pub below: f64,
    pub above: f64,
    pub force: [f64; 3],
    pub moment: [f64; 3],
}

/// The part of a load below the audit's near-feet plane.
#[derive(Debug, Clone, PartialEq, serde::Serialize)]
pub struct NearFeet {
    pub z: f64,
    pub force: [f64; 3],
    pub moment: [f64; 3],
    /// The area pressed below the plane, when the load acts on faces.
    pub area: Option<f64>,
}

/// One load's audit (see [`Audit`]): what area it acts on and where, its pressure range, and its
/// bands and near-feet part when asked for.
#[derive(Debug, Clone, PartialEq, serde::Serialize)]
pub struct LoadDetail {
    pub name: String,
    /// Total area the load acts on (pressure and traction loads on faces); absent for a load
    /// that acts at nodes or on mass.
    pub area: Option<f64>,
    /// The area-weighted (and, for a pressure field, magnitude-weighted) centre of that area.
    pub centre: Option<[f64; 3]>,
    /// The lowest and highest pressure of a pressure load.
    pub pressure: Option<[f64; 2]>,
    pub bands: Vec<Band>,
    pub near_feet: Option<NearFeet>,
}

/// The force and moment about `about` of load vector `f` on the mesh's degrees of freedom.
fn resultant_of(mesh: &Mesh, f: &[f64], about: [f64; 3]) -> ([f64; 3], [f64; 3]) {
    let (mut force, mut moment) = ([0.0; 3], [0.0; 3]);
    for (d, v) in f.iter().enumerate().filter(|(_, v)| **v != 0.0) {
        let Some((slot, kind)) = mesh.layout.locate(d) else { continue };
        let Some(c) = kind.direction() else { continue };
        if c >= 3 {
            moment[c - 3] += v;
            continue;
        }
        force[c] += v;
        let x = match mesh.xyz.get(slot) {
            Some(x) => *x,
            None => mesh.points.get(slot - mesh.labels.len()).map(|p| p.xyz).unwrap_or_default(),
        };
        let r = [x[0] - about[0], x[1] - about[1], x[2] - about[2]];
        let mut e = [0.0; 3];
        e[c] = *v;
        moment[0] += r[1] * e[2] - r[2] * e[1];
        moment[1] += r[2] * e[0] - r[0] * e[2];
        moment[2] += r[0] * e[1] - r[1] * e[0];
    }
    (force, moment)
}

/// `f` split into bands of `size` along `axis` from `origin`: each node's translational force and
/// its moment about `about` in the band its coordinate falls in, ascending (rotations carry no
/// coordinate and stay out; a band that is only rotations has no force to place).
fn load_bands(mesh: &Mesh, f: &[f64], about: [f64; 3], (axis, origin, size): (usize, f64, f64)) -> Vec<Band> {
    if !(size > 0.0) || axis > 2 {
        return Vec::new();
    }
    let mut bands: std::collections::BTreeMap<i64, Band> = std::collections::BTreeMap::new();
    for (d, v) in f.iter().enumerate().filter(|(_, v)| **v != 0.0) {
        let Some((slot, kind)) = mesh.layout.locate(d) else { continue };
        let Some(c) = kind.direction() else { continue };
        if c >= 3 {
            continue;
        }
        let x = match mesh.xyz.get(slot) {
            Some(x) => *x,
            None => mesh.points.get(slot - mesh.labels.len()).map(|p| p.xyz).unwrap_or_default(),
        };
        let k = ((x[axis] - origin) / size).floor();
        if !k.is_finite() {
            continue;
        }
        let k = k as i64;
        let below = origin + k as f64 * size;
        let band = bands.entry(k).or_insert(Band { below, above: below + size, force: [0.0; 3], moment: [0.0; 3] });
        let r = [x[0] - about[0], x[1] - about[1], x[2] - about[2]];
        let mut e = [0.0; 3];
        e[c] = *v;
        band.force[c] += v;
        band.moment[0] += r[1] * e[2] - r[2] * e[1];
        band.moment[1] += r[2] * e[0] - r[0] * e[2];
        band.moment[2] += r[0] * e[1] - r[1] * e[0];
    }
    bands.into_values().collect()
}

/// The part of load vector `f` at nodes below the Z plane `z`, with the force, the moment about
/// `about` and (for a face load) the pressed area below the plane.
fn load_near_feet(mesh: &Mesh, f: &[f64], about: [f64; 3], z: f64, area: Option<f64>) -> NearFeet {
    let (mut force, mut moment) = ([0.0; 3], [0.0; 3]);
    for (d, v) in f.iter().enumerate().filter(|(_, v)| **v != 0.0) {
        let Some((slot, kind)) = mesh.layout.locate(d) else { continue };
        let Some(c) = kind.direction() else { continue };
        let x = match mesh.xyz.get(slot) {
            Some(x) => *x,
            None => mesh.points.get(slot - mesh.labels.len()).map(|p| p.xyz).unwrap_or_default(),
        };
        if !(x[2] < z) {
            continue;
        }
        if c >= 3 {
            moment[c - 3] += v;
            continue;
        }
        force[c] += v;
        let r = [x[0] - about[0], x[1] - about[1], x[2] - about[2]];
        let mut e = [0.0; 3];
        e[c] = *v;
        moment[0] += r[1] * e[2] - r[2] * e[1];
        moment[1] += r[2] * e[0] - r[0] * e[2];
        moment[2] += r[0] * e[1] - r[1] * e[0];
    }
    NearFeet { z, force, moment, area }
}

/// The area, area-weighted centre and pressed area below `plane` of a load's faces, with the
/// magnitude of each face (a traction has none) weighting the centre as the pressure does.
fn face_stats(
    model: &Model,
    mesh: &Mesh,
    faces: &[fieldcraft_model::ElementFace],
    magnitudes: Option<&[f64]>,
    plane: Option<f64>,
    name: &str,
) -> Result<(f64, [f64; 3], Option<[f64; 2]>, f64)> {
    let (mut area, mut wsum, mut cw) = (0.0, 0.0, [0.0; 3]);
    let (mut below, mut lo, mut hi) = (0.0, f64::INFINITY, f64::NEG_INFINITY);
    for (i, fc) in faces.iter().enumerate() {
        let labels = model.face_nodes(*fc).ok_or_else(|| Error::Invalid(format!("load `{name}`: element {} face {} is missing", fc.element, fc.face)))?;
        let mut xyz = Vec::with_capacity(labels.len());
        for l in &labels {
            let slot = mesh.node(*l).ok_or_else(|| Error::Invalid(format!("load `{name}`: node {l} belongs to no element")))?;
            xyz.push(mesh.xyz.get(slot).copied().unwrap_or_default());
        }
        if xyz.len() < 3 {
            continue;
        }
        let w = fieldcraft_fem::face::normal_weights(&xyz).map_err(|e| Error::element(fc.element, e))?;
        let a: f64 = w.iter().map(|v| (v[0] * v[0] + v[1] * v[1] + v[2] * v[2]).sqrt()).sum();
        if !(a > 0.0) {
            continue;
        }
        let mut c = [0.0; 3];
        for (x, wi) in xyz.iter().zip(&w) {
            let m = (wi[0] * wi[0] + wi[1] * wi[1] + wi[2] * wi[2]).sqrt();
            for k in 0..3 {
                c[k] += m * x[k];
            }
        }
        for k in 0..3 {
            c[k] /= a;
        }
        let p = magnitudes.map(|m| m[i]);
        let wgt = p.map(|p| p.abs()).unwrap_or(1.0) * a;
        area += a;
        wsum += wgt;
        for k in 0..3 {
            cw[k] += wgt * c[k];
        }
        if let Some(p) = p {
            lo = lo.min(p);
            hi = hi.max(p);
        }
        if plane.is_some_and(|z| c[2] < z) {
            below += a;
        }
    }
    if area > 0.0 {
        Ok((area, [cw[0] / wsum, cw[1] / wsum, cw[2] / wsum], (area > 0.0).then_some([lo, hi]).filter(|_| magnitudes.is_some()), below))
    } else {
        Ok((0.0, [0.0; 3], None, 0.0))
    }
}

/// One load's audit (see [`LoadDetail`]).
fn load_detail(model: &Model, resolved: &fieldcraft_model::Resolved, mesh: &Mesh, name: &str, audit: Audit, f: &[f64], about: [f64; 3]) -> Result<LoadDetail> {
    use fieldcraft_model::Load;
    let load = model.load(name).ok_or_else(|| Error::Invalid(format!("load `{name}` is missing")))?;
    let (faces, magnitudes) = match load {
        Load::Pressure { set, magnitude } if mesh.theory.is_none() => {
            let faces = resolved.sets.get(set).map(|s| s.faces.clone()).unwrap_or_default();
            let m = vec![*magnitude; faces.len()];
            (faces, Some(m))
        }
        Load::PressureField { faces } => {
            let fs: Vec<_> = faces.iter().map(|p| p.face).collect();
            let ms: Vec<f64> = faces.iter().map(|p| p.magnitude).collect();
            (fs, Some(ms))
        }
        Load::Traction { set, .. } if mesh.theory.is_none() => (resolved.sets.get(set).map(|s| s.faces.clone()).unwrap_or_default(), None),
        _ => (Vec::new(), None),
    };
    let (area, centre, pressure, below_area) = face_stats(model, mesh, &faces, magnitudes.as_deref(), audit.near_feet, name)?;
    let have_faces = !faces.is_empty() && area > 0.0;
    Ok(LoadDetail {
        name: name.to_string(),
        area: have_faces.then_some(area),
        centre: have_faces.then_some(centre),
        pressure,
        bands: audit.split.map(|s| load_bands(mesh, f, about, s)).unwrap_or_default(),
        near_feet: audit.near_feet.map(|z| load_near_feet(mesh, f, about, z, have_faces.then_some(below_area))),
    })
}

/// The resultant of static step `step`'s loads (see [`Resultant`]), with the audit [`Audit`] asks for.
pub fn resultant_audited(model: &Model, step: Option<&str>, about: [f64; 3], limits: &Limits, audit: Audit) -> Result<Resultant> {
    use fieldcraft_model::Procedure;
    let resolved = model.resolve()?;
    let step = model.select_step(step, |p| matches!(p, Procedure::Static {}), "static")?;
    let mesh = Mesh::new(model, &resolved, limits.max_dofs)?;
    let active = vec![true; mesh.dofs()];
    let mut total = Resultant { force: [0.0; 3], moment: [0.0; 3], loads: Vec::new(), details: Vec::new() };
    for name in &step.loads {
        let mut alone = step.clone();
        alone.loads = std::iter::once(name.clone()).collect();
        let f = crate::system::loads(model, &resolved, &mesh, &alone, &active)?;
        let (force, moment) = resultant_of(&mesh, &f, about);
        for c in 0..3 {
            total.force[c] += force[c];
            total.moment[c] += moment[c];
        }
        total.details.push(load_detail(model, &resolved, &mesh, name, audit, &f, about)?);
        total.loads.push((name.clone(), force, moment));
    }
    Ok(total)
}

/// The resultant of static step `step`'s loads (see [`Resultant`]).
pub fn resultant(model: &Model, step: Option<&str>, about: [f64; 3], limits: &Limits) -> Result<Resultant> {
    resultant_audited(model, step, about, limits, Audit::NONE)
}
