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

/// The resultant of static step `step`'s loads (see [`Resultant`]).
pub fn resultant(model: &Model, step: Option<&str>, about: [f64; 3], limits: &Limits) -> Result<Resultant> {
    use fieldcraft_model::Procedure;
    let resolved = model.resolve()?;
    let step = model.select_step(step, |p| matches!(p, Procedure::Static {}), "static")?;
    let mesh = Mesh::new(model, &resolved, limits.max_dofs)?;
    let active = vec![true; mesh.dofs()];
    let mut total = Resultant { force: [0.0; 3], moment: [0.0; 3], loads: Vec::new() };
    for name in &step.loads {
        let mut alone = step.clone();
        alone.loads = std::iter::once(name.clone()).collect();
        let f = crate::system::loads(model, &resolved, &mesh, &alone, &active)?;
        let (force, moment) = resultant_of(&mesh, &f, about);
        for c in 0..3 {
            total.force[c] += force[c];
            total.moment[c] += moment[c];
        }
        total.loads.push((name.clone(), force, moment));
    }
    Ok(total)
}
