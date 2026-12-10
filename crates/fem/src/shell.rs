//! Flat shell elements: the four-node MITC4 quadrilateral and the three-node MITC3 triangle,
//! with six degrees of freedom per node (three translations, three rotations).
//!
//! Each element is built on its mean plane, where the membrane, the Reissner–Mindlin plate and a
//! drilling stiffness are superposed in local axes and the result rotated to the global ones (the
//! facet approach; Zienkiewicz, Taylor & Fox 2014,
//! *The Finite Element Method for Solid and Structural Mechanics*, 7th ed., ch. 9–10). Curved
//! shells are approximated by facets; quadrilaterals on a cylinder whose edges follow the
//! generators and the circumference are exactly flat.
//!
//! - **Kinematics.** With the reference surface at the nodes and z along the element normal,
//!   u = u₀ + z θ_y, v = v₀ − z θ_x, w = w₀: membrane strains ε = (u₀,x, v₀,y, u₀,y + v₀,x),
//!   curvatures κ = (θ_y,x, −θ_x,y, θ_y,y − θ_x,x) and transverse shear strains
//!   γ = (w,x + θ_y, w,y − θ_x).
//! - **Warped quadrilaterals.** The four nodes lie h, −h, h, −h off the mean plane. Each corner of
//!   the flat element is rigidly attached to its node, u_p = u − h θ_y, v_p = v + h θ_x, so the
//!   strain operator is B W and rigid motions of the nodes strain nothing (R. H. MacNeal, *A simple
//!   quadrilateral shell element*, Computers & Structures 8:175–183, 1978; R. L. Taylor, *Finite
//!   element analysis of linear shell problems*, in The Mathematics of Finite Elements and
//!   Applications VI, Academic Press, 1988; the same coupling of the membrane to the rotations
//!   through the warp offset as T. Belytschko, B. L. Wong, H.-Y. Chiang, CMAME 96(1):93–107, 1992).
//!   Elements warped by more than a tenth of their size are refused. Mass and body force
//!   are built from the nodal translations and are not linked (the link changes the stiffness
//!   and stresses only).
//! - **Section.** Linear elastic, integrated through the thickness exactly in closed form (any
//!   number of section points gives the same stiffness): with the mid-surface at z = e from the
//!   reference surface (e = −offset · t), N = A ε + B κ, M = B ε + D κ. One material:
//!   A = Q t, B = Q t e, D = Q (t³/12 + t e²) for the plane stress matrix Q, and Q_s = k G t γ with
//!   the shear correction k = 5/6. Layered sections (plies bottom to top, each orthotropic in its
//!   own axes, turned to the element's): classical lamination theory, A, B, D = Σ Q̄ₖ ∫ (1, z, z²)
//!   over each ply, and a transverse shear stiffness per element axis from the shear stress
//!   distribution of cylindrical bending, H = (∫ τ²/G dz)⁻¹ for a unit shear force (J. M. Whitney,
//!   *Shear correction factors for orthotropic laminates under static load*, J. Applied Mechanics
//!   40(1):302–304, 1973), which gives k = 5/6 for one material and the sandwich value G_c d²/c
//!   for stiff faces over a soft core.
//! - **Transverse shear, quadrilateral (MITC4).** The covariant transverse shear strains are
//!   sampled at the mid-sides and interpolated linearly across the element: ẽ_rt from the points
//!   (0, ±1), ẽ_st from (±1, 0), then turned into Cartesian strains with the Jacobian
//!   (E. N. Dvorkin, K.-J. Bathe, *A continuum mechanics based four-node shell element for
//!   general nonlinear analysis*, Engineering Computations 1(1):77–88, 1984; in the flat-plate
//!   form of K.-J. Bathe, E. N. Dvorkin, *A four-node plate bending element based on
//!   Mindlin/Reissner plate theory and a mixed interpolation*, IJNME 21(2):367–383, 1985). This
//!   removes shear locking while passing the patch tests; bending uses the bilinear fields, all
//!   integrated with 2 × 2 Gauss points.
//! - **Membrane, quadrilateral.** The bilinear displacements and four incompatible modes,
//!   (1 − r²) and (1 − s²) for each of u and v, condensed out element by element (Wilson et al.
//!   1973; with Taylor, Beresford and Wilson's centre Jacobian, 1976, so that the patch test
//!   passes): without them the bilinear membrane bends in its plane only through parasitic shear
//!   and is several times too stiff on coarse meshes; with them a rectangle bends in its plane
//!   exactly, as Abaqus's S4 and S4R do.
//! - **Transverse shear, triangle (MITC3).** The covariant shear strains are tied at the three
//!   mid-sides: ẽ_rt = e_rt⁽¹⁾ + c s, ẽ_st = e_st⁽²⁾ − c r with c = e_rt⁽³⁾ − e_rt⁽¹⁾ − e_st⁽³⁾ +
//!   e_st⁽²⁾, tying points (½, 0), (0, ½) and (½, ½), which keeps the tangential shear strain of
//!   each edge constant along it (P.-S. Lee, K.-J. Bathe, *Development of MITC isotropic
//!   triangular shell finite elements*, Computers & Structures 82(11–13):945–962, 2004). The
//!   membrane is the constant-strain triangle.
//! - **Drilling rotation.** The rotation about the normal has no stiffness in shell theory; it
//!   is tied to the membrane's in-plane rotation ω = ½ (v,x − u,y) by the penalty
//!   ∫ γ t (θ_z − ω)² dA of the variational formulation of T. J. R. Hughes, F. Brezzi, *On drilling
//!   degrees of freedom*, CMAME 72(1):105–121, 1989, with γ = G/100. Hughes and Brezzi take
//!   γ = G with a drilling-enhanced (Allman-type) membrane; on the plain bilinear membrane the
//!   in-plane rotation of a parallelogram is linear, which θ_z interpolates exactly, so the penalty
//!   does not lock, and the smaller γ keeps distorted elements free of it too. Being a function of
//!   θ_z − ω it leaves rigid motions free. Scaled with G t like the membrane (not with the bending
//!   rigidity), it ties each node's rotation about the surface normal to the membrane as the mesh
//!   is refined, so curved shells modelled with facets converge steadily: the Scordelis–Lo and
//!   pinched-cylinder benchmarks change by less than 0.5 % for γ from G/1000 to G, whereas a
//!   penalty that is a fixed fraction of the bending stiffness lets that rotation go soft on fine
//!   meshes. The penalty has a limit on twisted surfaces: with twist rate τ it adds (t τ)² /
//!   (6 (1 − ν) γ/G) to the plate-bending compliance at any mesh (3.75 % on the MacNeal–Harder
//!   twisted beam, t τ = 0.042), and a larger γ locks coarse doubly curved meshes (issue #1077).
//! - **Mass.** Consistent: ρ t on the translations, ρ (t³/12 + t e²) on the rotations and
//!   ρ t e coupling translations and bending rotations when the reference surface is offset. The
//!   drilling rotation gets the same rotary inertia as the bending ones (shell theory gives it
//!   none; it is tiny next to the in-plane inertia of the translations and keeps the mass matrix
//!   positive definite, as the frequency solver's Lanczos iteration needs). Lumped: the diagonal
//!   scaled to the element's mass (Hinton, Rock & Zienkiewicz 1976), the rotary inertia
//!   isotropic about the node so the lumped matrix stays diagonal in global axes.
//! - **Stresses.** Section forces and the stresses at the bottom, middle and top of the section
//!   at the integration points, extrapolated bilinearly to the nodes (quadrilateral) or taken at
//!   the nodes (triangle, constant membrane and bending fields). Transverse shear stresses are
//!   reported at the mid-surface as the peak of the parabolic distribution, 3/2 Q/t.

use fieldcraft_model::{Elastic, ElementKind};

use crate::dense::Matrix;
use crate::dof::{DofSet, ElementDofs};
use crate::frame::{Axes, cross, dot, norm, rotate_matrix, rotate_to_global, rotate_to_local, sub, tensor_to_global, to_local, translation, unit};
use crate::quadrature::Rule;
use crate::{Error, Result};

/// Transverse shear correction factor of a homogeneous section.
pub const SHEAR_CORRECTION: f64 = 5.0 / 6.0;

/// The drilling penalty γ as a fraction of the shear modulus.
pub const DRILLING: f64 = 1e-2;

/// Diagnostics for comparisons with other solvers only (not a model setting, read once per
/// process): `FIELDCRAFT_SHELL_DRILLING` replaces [`DRILLING`], and `FIELDCRAFT_SHELL_WARP_LINK=0`
/// drops the rigid links of a warped quadrilateral's corners to its mean plane (the projected
/// flat element alone).
struct Diagnostics {
    drilling: f64,
    warp_link: bool,
}

fn diagnostics() -> &'static Diagnostics {
    static D: std::sync::OnceLock<Diagnostics> = std::sync::OnceLock::new();
    D.get_or_init(|| Diagnostics {
        drilling: std::env::var("FIELDCRAFT_SHELL_DRILLING").ok().and_then(|v| v.parse::<f64>().ok()).filter(|v| *v > 0.0 && v.is_finite()).unwrap_or(DRILLING),
        warp_link: std::env::var("FIELDCRAFT_SHELL_WARP_LINK").map_or(true, |v| v != "0"),
    })
}

/// Degrees of freedom per shell node: translations along local (or global) x, y, z, then
/// rotations about them.
pub const NODE_DOFS: usize = 6;

/// One ply of a layered shell section in its material axes. Plies are listed from the bottom
/// (the side opposite the element normal) to the top.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Lamina {
    pub thickness: f64,
    /// The ply's 1-axis about the normal, from the section's material 1-axis, in radians.
    pub angle: f64,
    pub e1: f64,
    pub e2: f64,
    pub nu12: f64,
    pub g12: f64,
    pub g13: f64,
    pub g23: f64,
    /// Mass per volume; 0 for a massless ply.
    pub density: f64,
}

impl Lamina {
    /// A ply of `thickness` at `angle_degrees` of an isotropic material or of an orthotropic one
    /// in its material axes (E1, E2, ν12, G12 in the ply's plane, G13 and G23 across it).
    pub fn new(thickness: f64, angle_degrees: f64, elastic: &Elastic, density: f64) -> Result<Lamina> {
        if !(thickness > 0.0 && thickness.is_finite() && angle_degrees.is_finite() && density >= 0.0 && density.is_finite()) {
            return Err(Error::Invalid(format!(
                "a ply needs a positive thickness, a finite angle and a density of 0 or more, got {thickness}, {angle_degrees} and {density}"
            )));
        }
        let (e1, e2, nu12, g12, g13, g23) = match *elastic {
            Elastic::Isotropic { .. } => {
                let (young, poisson) = crate::material::isotropic_constants(elastic, "shell")?;
                let g = young / (2.0 * (1.0 + poisson));
                (young, young, poisson, g, g, g)
            }
            Elastic::EngineeringConstants { young, poisson, shear } => (young[0], young[1], poisson[0], shear[0], shear[1], shear[2]),
        };
        let moduli = [e1, e2, g12, g13, g23];
        if !(moduli.iter().all(|m| *m > 0.0 && m.is_finite()) && nu12.is_finite() && 1.0 - nu12 * nu12 * e2 / e1 > 0.0) {
            return Err(Error::Invalid(format!(
                "a ply needs positive moduli and ν12² < E1/E2 for a stable plane stress stiffness, got E1 {e1}, E2 {e2}, ν12 {nu12}, G12 {g12}, G13 {g13}, G23 {g23}"
            )));
        }
        Ok(Lamina { thickness, angle: angle_degrees.to_radians(), e1, e2, nu12, g12, g13, g23, density })
    }

    /// The plane stress matrix Q̄ (engineering shear strain) and the transverse shear moduli
    /// (G_xz, G_yz) in axes x, y whose x makes the angle `theta` (radians, about the normal) with
    /// the ply's 1-axis measured from x to the 1-axis.
    fn turned(&self, theta: f64) -> ([[f64; 3]; 3], [f64; 2]) {
        let d = 1.0 - self.nu12 * self.nu12 * self.e2 / self.e1;
        let (q11, q22, q12, q66) = (self.e1 / d, self.e2 / d, self.nu12 * self.e2 / d, self.g12);
        let (m, n) = (theta.cos(), theta.sin());
        let (m2, n2) = (m * m, n * n);
        let b11 = q11 * m2 * m2 + 2.0 * (q12 + 2.0 * q66) * m2 * n2 + q22 * n2 * n2;
        let b22 = q11 * n2 * n2 + 2.0 * (q12 + 2.0 * q66) * m2 * n2 + q22 * m2 * m2;
        let b12 = (q11 + q22 - 4.0 * q66) * m2 * n2 + q12 * (m2 * m2 + n2 * n2);
        let b16 = (q11 - q12 - 2.0 * q66) * m2 * m * n + (q12 - q22 + 2.0 * q66) * m * n2 * n;
        let b26 = (q11 - q12 - 2.0 * q66) * m * n2 * n + (q12 - q22 + 2.0 * q66) * m2 * m * n;
        let b66 = (q11 + q22 - 2.0 * q12 - 2.0 * q66) * m2 * n2 + q66 * (m2 * m2 + n2 * n2);
        ([[b11, b12, b16], [b12, b22, b26], [b16, b26, b66]], [self.g13 * m2 + self.g23 * n2, self.g13 * n2 + self.g23 * m2])
    }
}

/// A ply as one element sees it: its z range from the reference surface, its plane stress
/// matrix in the element axes and the angle (radians, about the normal) from the element's x axis
/// to its 1-axis.
#[derive(Debug, Clone, Copy, PartialEq)]
struct Ply {
    z: [f64; 2],
    q: [[f64; 3]; 3],
    angle: f64,
}

/// A shell section as one element sees it, in the element axes: membrane–bending stiffness about
/// the reference surface, transverse shear stiffness, drilling modulus, mass moments and the plies
/// for stresses.
#[derive(Debug, Clone, PartialEq)]
pub struct ShellSection {
    pub thickness: f64,
    /// The mid-surface's position along the element normal from the nodes (the reference
    /// surface): −offset · thickness.
    pub eccentricity: f64,
    /// [[A, B], [B, D]].
    abd: [[f64; 6]; 6],
    /// H_xx and H_yy: the transverse shear forces per unit shear strain.
    shear: [f64; 2],
    /// The transverse shear stress at the mid-surface per unit shear force, along x and y.
    shear_stress: [f64; 2],
    /// The drilling penalty per unit area, γ t.
    drilling: f64,
    /// ∫ρ, ∫ρ z, ∫ρ z² through the thickness, per unit of the density the mass routines take
    /// (homogeneous sections: ρ = 1 here; layered: the plies' densities, taken with density 1).
    inertia: [f64; 3],
    plies: Vec<Ply>,
}

impl ShellSection {
    /// A homogeneous isotropic section of the model's thickness and offset (a fraction of the
    /// thickness, 0.5 puts the nodes on the side the normal points to).
    pub fn new(thickness: f64, offset: f64, elastic: &Elastic) -> Result<ShellSection> {
        crate::material::isotropic_constants(elastic, "shell")?;
        if !(thickness > 0.0 && thickness.is_finite() && offset.is_finite()) {
            return Err(Error::Invalid(format!("a shell section needs a positive thickness and a finite offset, got {thickness} and {offset}")));
        }
        ShellSection::layered(&[Lamina::new(thickness, 0.0, elastic, 1.0)?], offset, 0.0)
    }

    /// A layered section of `plies` (bottom to top) whose material 1-axis lies at `theta`
    /// (radians, about the normal) from the element's x axis. One ply gives the closed forms of
    /// a homogeneous section; several, classical lamination theory with the transverse shear
    /// stiffness of the equilibrium shear stress distribution in cylindrical bending (Whitney
    /// 1973), which is k = 5/6 for one material and G_c d²/c for a sandwich with a soft core.
    pub fn layered(plies: &[Lamina], offset: f64, theta: f64) -> Result<ShellSection> {
        if plies.is_empty() || !offset.is_finite() || !theta.is_finite() {
            return Err(Error::Invalid(format!("a layered shell section needs plies and a finite offset, got {} and {offset}", plies.len())));
        }
        let t: f64 = plies.iter().map(|p| p.thickness).sum();
        let e = -offset * t;
        let turned: Vec<([[f64; 3]; 3], [f64; 2])> = plies.iter().map(|p| p.turned(theta + p.angle)).collect();
        let mut abd = [[0.0; 6]; 6];
        let mut out_plies = Vec::with_capacity(plies.len());
        let (shear, shear_stress, inertia) = if let [only] = plies {
            // The closed forms of one material, as homogeneous sections always had them.
            let (q, g) = turned[0];
            let (a, b, d) = (t, t * e, t * t * t / 12.0 + t * e * e);
            put(&mut abd, &q, [a, b, d]);
            out_plies.push(Ply { z: [e - t / 2.0, e + t / 2.0], q, angle: theta + only.angle });
            let rho = only.density;
            (g.map(|g| SHEAR_CORRECTION * g * t), [1.5 / t; 2], [rho * t, rho * t * e, rho * (t * t * t / 12.0 + t * e * e)])
        } else {
            let mut z = Vec::with_capacity(plies.len() + 1);
            z.push(e - t / 2.0);
            for p in plies {
                let last = z[z.len() - 1];
                z.push(last + p.thickness);
            }
            let mut inertia = [0.0; 3];
            for (k, (p, (q, _))) in plies.iter().zip(&turned).enumerate() {
                let (z1, z2) = (z[k], z[k + 1]);
                put(&mut abd, q, [z2 - z1, (z2 * z2 - z1 * z1) / 2.0, (z2 * z2 * z2 - z1 * z1 * z1) / 3.0]);
                out_plies.push(Ply { z: [z1, z2], q: *q, angle: theta + p.angle });
                inertia[0] += p.density * (z2 - z1);
                inertia[1] += p.density * (z2 * z2 - z1 * z1) / 2.0;
                inertia[2] += p.density * (z2 * z2 * z2 - z1 * z1 * z1) / 3.0;
            }
            let mut shear = [0.0; 2];
            let mut stress = [0.0; 2];
            for axis in 0..2 {
                let modulus: Vec<f64> = turned.iter().map(|(q, _)| q[axis][axis]).collect();
                let transverse: Vec<f64> = turned.iter().map(|(_, g)| g[axis]).collect();
                let (h, tau) = equilibrium_shear(&z, &modulus, &transverse, e);
                shear[axis] = h;
                stress[axis] = tau;
            }
            (shear, stress, inertia)
        };
        let section =
            ShellSection { thickness: t, eccentricity: e, abd, shear, shear_stress, drilling: diagnostics().drilling * abd[2][2], inertia, plies: out_plies };
        if !(section.shear.iter().all(|h| *h > 0.0 && h.is_finite()) && section.drilling > 0.0) {
            return Err(Error::Invalid("the layered shell section has no transverse shear or in-plane shear stiffness".into()));
        }
        Ok(section)
    }

    /// [[A, B], [B, D]] about the reference surface, in the axes the section was built in.
    pub fn abd(&self) -> [[f64; 6]; 6] {
        self.abd
    }

    /// The transverse shear stiffness H_xx, H_yy (force per unit width per unit shear strain).
    pub fn transverse_shear(&self) -> [f64; 2] {
        self.shear
    }

    /// The thickness-averaged plane stress matrix A / t: a homogeneous section's Q (what the
    /// axisymmetric shell, [`crate::axishell::AxiShell`], takes its moduli from).
    pub(crate) fn plane_stress(&self) -> [[f64; 3]; 3] {
        let t = self.thickness;
        std::array::from_fn(|i| std::array::from_fn(|j| self.abd[i][j] / t))
    }

    /// The in-plane Poisson's ratio A₁₂ / A₁₁: a homogeneous isotropic section's ν.
    pub(crate) fn poisson(&self) -> f64 {
        self.abd[0][1] / self.abd[0][0]
    }

    /// The transverse shear stiffness k G t of an isotropic section (the mean of H_xx and H_yy,
    /// which are equal for one).
    pub(crate) fn shear(&self) -> f64 {
        (self.shear[0] + self.shear[1]) / 2.0
    }

    /// The plane stress at height `z` above the reference surface for membrane strains `e` and
    /// curvatures `k`, from the ply there (the outermost ply outside the section).
    fn stress_at(&self, z: f64, e: [f64; 3], k: [f64; 3]) -> [f64; 3] {
        let ply = self.plies.iter().find(|p| z <= p.z[1]).or(self.plies.last());
        let strain = [e[0] + z * k[0], e[1] + z * k[1], e[2] + z * k[2]];
        ply.map_or([0.0; 3], |p| std::array::from_fn(|a| (0..3).map(|b| p.q[a][b] * strain[b]).sum()))
    }

    /// Each ply's stress at its middle, in its own material axes: σ₁, σ₂, τ₁₂ (bottom ply first),
    /// for membrane strains `e` and curvatures `k` -- what a Nastran composite stress table reports
    /// per ply.
    fn ply_stresses(&self, e: [f64; 3], k: [f64; 3]) -> Vec<[f64; 3]> {
        self.plies
            .iter()
            .map(|p| {
                let z = 0.5 * (p.z[0] + p.z[1]);
                let strain = [e[0] + z * k[0], e[1] + z * k[1], e[2] + z * k[2]];
                let s: [f64; 3] = std::array::from_fn(|a| (0..3).map(|b| p.q[a][b] * strain[b]).sum());
                let (m, n) = (p.angle.cos(), p.angle.sin());
                [
                    m * m * s[0] + n * n * s[1] + 2.0 * m * n * s[2],
                    n * n * s[0] + m * m * s[1] - 2.0 * m * n * s[2],
                    -m * n * s[0] + m * n * s[1] + (m * m - n * n) * s[2],
                ]
            })
            .collect()
    }
}

/// Add Q times the through-thickness integrals [∫1, ∫z, ∫z²] to [[A, B], [B, D]].
fn put(abd: &mut [[f64; 6]; 6], q: &[[f64; 3]; 3], [a, b, d]: [f64; 3]) {
    for i in 0..3 {
        for j in 0..3 {
            abd[i][j] += a * q[i][j];
            abd[i][j + 3] += b * q[i][j];
            abd[i + 3][j] += b * q[i][j];
            abd[i + 3][j + 3] += d * q[i][j];
        }
    }
}

/// The transverse shear stiffness along one axis of a stack with ply interfaces `z` (bottom to
/// top), bending moduli `modulus` and transverse shear moduli `transverse`, and the shear stress
/// per unit shear force at height `at`. In cylindrical bending the shear stress of a unit shear
/// force is τ(z) = −(1/D̃) ∫ Q (ζ − z_n) dζ from the bottom, with z_n the bending neutral axis and
/// D̃ = ∫ Q (z − z_n)²; the stiffness is the inverse of the complementary energy ∫ τ²/G.
fn equilibrium_shear(z: &[f64], modulus: &[f64], transverse: &[f64], at: f64) -> (f64, f64) {
    let plies = modulus.len();
    let first: f64 = (0..plies).map(|k| modulus[k] * (z[k + 1] - z[k])).sum();
    let second: f64 = (0..plies).map(|k| modulus[k] * (z[k + 1] * z[k + 1] - z[k] * z[k]) / 2.0).sum();
    let zn = second / first;
    let cube = |v: f64| v * v * v;
    let bending: f64 = (0..plies).map(|k| modulus[k] * (cube(z[k + 1] - zn) - cube(z[k] - zn)) / 3.0).sum();
    // τ inside ply k: τ_k(ζ) = start_k − Q_k ((ζ − z_n)² − (z_k − z_n)²) / (2 D̃), quadratic in ζ, so
    // τ² is integrated exactly by three Gauss points.
    let gauss = [(-(0.6f64).sqrt(), 5.0 / 9.0), (0.0, 8.0 / 9.0), ((0.6f64).sqrt(), 5.0 / 9.0)];
    let mut start = 0.0;
    let mut compliance = 0.0;
    let mut tau_at = 0.0;
    for k in 0..plies {
        let (z1, z2) = (z[k], z[k + 1]);
        let tau = |zeta: f64| start - modulus[k] * ((zeta - zn) * (zeta - zn) - (z1 - zn) * (z1 - zn)) / (2.0 * bending);
        let (mid, half) = ((z1 + z2) / 2.0, (z2 - z1) / 2.0);
        compliance += gauss.iter().map(|(x, w)| w * half * tau(mid + x * half).powi(2) / transverse[k]).sum::<f64>();
        if at >= z1 && at <= z2 {
            tau_at = tau(at);
        }
        let next = tau(z2);
        start = next;
    }
    (1.0 / compliance, tau_at.abs())
}

/// Section forces and stresses of a shell element, per node in the element's node order.
#[derive(Debug, Clone, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct ShellStress {
    /// The element's local axes: e₁, e₂ in its plane, e₃ its normal (the right-hand normal of
    /// the node order).
    pub axes: Axes,
    /// N_x, N_y, N_xy, M_x, M_y, M_xy, Q_x, Q_y in the local axes, per unit length, about the
    /// reference surface.
    pub forces: Vec<[f64; 8]>,
    /// Stress (global xx, yy, zz, xy, xz, yz) at the bottom (−e₃ side), the middle and the top
    /// (+e₃ side) of the section.
    pub bottom: Vec<[f64; 6]>,
    pub middle: Vec<[f64; 6]>,
    pub top: Vec<[f64; 6]>,
    /// Per node, each ply's stress at its middle in its material axes (σ₁, σ₂, τ₁₂), bottom ply
    /// first; one ply for a homogeneous section.
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub plies: Vec<Vec<[f64; 3]>>,
}

/// The angle about e₃ from e₁ to the projection of `axis` onto the element plane; when `axis` is
/// within 0.1° of the normal, global Z and then global X are projected instead.
pub fn material_angle(axes: &Axes, axis: [f64; 3]) -> Option<f64> {
    let limit = 0.1f64.to_radians().sin();
    for r in [axis, [0.0, 0.0, 1.0], [1.0, 0.0, 0.0]] {
        let len = norm(r);
        if !(len > 0.0 && len.is_finite()) {
            continue;
        }
        let along = dot(r, axes[2]);
        let p = sub(r, axes[2].map(|c| c * along));
        if norm(p) > limit * len {
            return Some(dot(p, axes[1]).atan2(dot(p, axes[0])));
        }
    }
    None
}

/// The shape functions of the element's corners at (r, s) and their derivatives along r and s.
fn shape(kind: ElementKind, r: f64, s: f64) -> ([f64; 4], [[f64; 2]; 4]) {
    if kind == ElementKind::Tri3 {
        ([1.0 - r - s, r, s, 0.0], [[-1.0, -1.0], [1.0, 0.0], [0.0, 1.0], [0.0, 0.0]])
    } else {
        let c = [[-1.0, -1.0], [1.0, -1.0], [1.0, 1.0], [-1.0, 1.0]];
        let mut n = [0.0; 4];
        let mut d = [[0.0; 2]; 4];
        for (i, ci) in c.iter().enumerate() {
            n[i] = 0.25 * (1.0 + ci[0] * r) * (1.0 + ci[1] * s);
            d[i] = [0.25 * ci[0] * (1.0 + ci[1] * s), 0.25 * ci[1] * (1.0 + ci[0] * r)];
        }
        (n, d)
    }
}

/// The map's Jacobian at a point: J = [[x,r, y,r], [x,s, y,s]], its inverse and determinant.
struct Map {
    n: [f64; 4],
    /// ∂Nᵢ/∂r, ∂Nᵢ/∂s.
    dn: [[f64; 2]; 4],
    /// ∂Nᵢ/∂x, ∂Nᵢ/∂y.
    dx: [[f64; 2]; 4],
    j: [[f64; 2]; 2],
    inv: [[f64; 2]; 2],
    det: f64,
}

/// Most degrees of freedom of a shell element (quad4).
const MAX_DOFS: usize = 4 * NODE_DOFS;

/// The quadrilateral's incompatible membrane modes.
const MODES: usize = 4;

/// The inverse of a symmetric positive definite 4 × 4 matrix (Gauss–Jordan with partial pivots).
fn invert4(a: [[f64; MODES]; MODES]) -> Result<[[f64; MODES]; MODES]> {
    let mut m = a;
    let mut inv: [[f64; MODES]; MODES] = std::array::from_fn(|i| std::array::from_fn(|j| if i == j { 1.0 } else { 0.0 }));
    let scale = (0..MODES).map(|i| m[i][i].abs()).fold(0.0, f64::max);
    for c in 0..MODES {
        let p = (c..MODES).max_by(|x, y| m[*x][c].abs().total_cmp(&m[*y][c].abs())).unwrap_or(c);
        if !(m[p][c].abs() > 1e-14 * scale) {
            return Err(Error::Degenerate("a shell element's incompatible modes are singular".into()));
        }
        m.swap(c, p);
        inv.swap(c, p);
        let d = m[c][c];
        for j in 0..MODES {
            m[c][j] /= d;
            inv[c][j] /= d;
        }
        for r in 0..MODES {
            if r != c {
                let f = m[r][c];
                for j in 0..MODES {
                    m[r][j] -= f * m[c][j];
                    inv[r][j] -= f * inv[c][j];
                }
            }
        }
    }
    Ok(inv)
}

/// A row of a strain operator over the element's local degrees of freedom (zero past them).
type Row = [f64; MAX_DOFS];

/// The covariant shear rows at the element's tying points, which depend on its geometry only:
/// quad4 e_rt at (0, 1), (0, −1) and e_st at (1, 0), (−1, 0); tri3 e_rt⁽¹⁾, e_st⁽²⁾ and the
/// combination c.
struct Tying([Row; 4]);

/// A flat shell element.
#[derive(Debug, Clone)]
pub struct Shell {
    kind: ElementKind,
    nodes: usize,
    axes: Axes,
    /// The nodes in the element plane (local x, y).
    local: [[f64; 2]; 4],
    section: ShellSection,
    area: f64,
    /// The nodes' offsets from the mean plane along e₃ (a quadrilateral's are h, −h, h, −h; a triangle's are zero).
    offsets: [f64; 4],
}

impl Shell {
    pub fn new(kind: ElementKind, xyz: &[[f64; 3]], section: ShellSection) -> Result<Shell> {
        let nodes = match kind {
            ElementKind::Tri3 => 3,
            ElementKind::Quad4 => 4,
            ElementKind::Tri6 | ElementKind::Quad8 => {
                return Err(Error::NotSupported(format!("{} shells (the solver has quad4 and tri3 shells so far)", kind.name())));
            }
            _ => return Err(Error::Invalid(format!("{} is not a shell element", kind.name()))),
        };
        if xyz.len() != nodes {
            return Err(Error::Invalid(format!("a {} element has {nodes} nodes, got {}", kind.name(), xyz.len())));
        }
        fieldcraft_model::check_coordinates(xyz.as_flattened()).map_err(|e| Error::Invalid(e.to_string()))?;
        let degenerate = || Error::Degenerate(format!("a {} shell element is degenerate (zero area, inverted or not convex)", kind.name()));
        let p = |i: usize| xyz.get(i).copied().unwrap_or_default();
        let (normal, along) = if nodes == 3 {
            (cross(sub(p(1), p(0)), sub(p(2), p(0))), sub(p(1), p(0)))
        } else {
            let along = sub([0, 1, 2].map(|k| p(1)[k] + p(2)[k]), [0, 1, 2].map(|k| p(0)[k] + p(3)[k]));
            (cross(sub(p(2), p(0)), sub(p(3), p(1))), along)
        };
        let e3 = unit(normal).ok_or_else(degenerate)?;
        let e1 = unit(sub(along, e3.map(|c| c * dot(along, e3)))).ok_or_else(degenerate)?;
        let e2 = cross(e3, e1);
        let axes = [e1, e2, e3];
        let mut centre = [0.0; 3];
        for x in xyz {
            for k in 0..3 {
                centre[k] += x[k] / nodes as f64;
            }
        }
        let mut local = [[0.0; 2]; 4];
        let mut size = 0.0f64;
        for (l, x) in local.iter_mut().zip(xyz) {
            let d = sub(*x, centre);
            *l = [dot(d, e1), dot(d, e2)];
            size = size.max(norm(d));
        }
        // Corners turn left (counter-clockwise about e₃) by a margin: positive area, convex.
        for i in 0..nodes {
            let (a, b, c) = (local[(i + nodes - 1) % nodes], local[i], local[(i + 1) % nodes]);
            let turn = (b[0] - a[0]) * (c[1] - b[1]) - (b[1] - a[1]) * (c[0] - b[0]);
            if !(turn > 1e-10 * size * size) {
                return Err(degenerate());
            }
        }
        // A quadrilateral's nodes lie h, −h, h, −h off its mean plane (e₃ is normal to both diagonals); a triangle is flat.
        let h = if nodes == 4 { 0.25 * dot(sub([0, 1, 2].map(|k| p(0)[k] + p(2)[k]), [0, 1, 2].map(|k| p(1)[k] + p(3)[k])), e3) } else { 0.0 };
        let warp = h.abs();
        // A strongly warped quadrilateral is not a facet.
        if warp > 0.1 * size {
            return Err(Error::Degenerate(format!(
                "a quad4 shell element is warped by {warp:.3e} out of its plane (more than a tenth of its size); split it into triangles"
            )));
        }
        let link = if diagnostics().warp_link { h } else { 0.0 };
        let mut shell = Shell { kind, nodes, axes, local, section, area: 0.0, offsets: [link, -link, link, -link] };
        shell.area = shell.rule().points().iter().map(|q| shell.map(q.xi[0], q.xi[1]).map_or(0.0, |m| m.det * q.weight)).sum();
        if !(shell.area > 0.0) {
            return Err(degenerate());
        }
        Ok(shell)
    }

    /// A shell of a layered section. The section's material 1-axis is `axis` projected onto the
    /// element plane (global Z, then global X, when `axis` is within 0.1° of the normal, as
    /// Abaqus does for shells), turned by `rotation` radians about the normal; each ply's angle
    /// counts from it.
    pub fn layered(kind: ElementKind, xyz: &[[f64; 3]], plies: &[Lamina], offset: f64, axis: [f64; 3], rotation: f64) -> Result<Shell> {
        // The element's axes depend on its nodes only.
        let shell = Shell::new(kind, xyz, ShellSection::layered(plies, offset, 0.0)?)?;
        let theta = material_angle(&shell.axes, axis)
            .ok_or_else(|| Error::Invalid(format!("the material orientation {axis:?} is not a direction")))?
            + rotation;
        Ok(Shell { section: ShellSection::layered(plies, offset, theta)?, ..shell })
    }

    pub fn axes(&self) -> Axes {
        self.axes
    }

    pub fn area(&self) -> f64 {
        self.area
    }

    /// The element's unknowns: three translations and three rotations per node.
    pub fn dofs(&self) -> ElementDofs {
        ElementDofs::new(DofSet::STRUCTURAL)
    }

    /// The size of the element's matrices.
    fn size(&self) -> usize {
        NODE_DOFS * self.nodes
    }

    fn rule(&self) -> Rule {
        if self.kind == ElementKind::Tri3 { Rule::TriConical(2) } else { Rule::Quad(2) }
    }

    fn map(&self, r: f64, s: f64) -> Result<Map> {
        let (n, d) = shape(self.kind, r, s);
        let mut j = [[0.0; 2]; 2];
        for (di, x) in d.iter().zip(&self.local).take(self.nodes) {
            for a in 0..2 {
                for b in 0..2 {
                    j[a][b] += di[a] * x[b];
                }
            }
        }
        let det = j[0][0] * j[1][1] - j[0][1] * j[1][0];
        if !(det > 0.0 && det.is_finite()) {
            return Err(Error::Degenerate(format!("a {} shell element is inverted or degenerate", self.kind.name())));
        }
        let inv = [[j[1][1] / det, -j[0][1] / det], [-j[1][0] / det, j[0][0] / det]];
        let mut dx = [[0.0; 2]; 4];
        for (g, di) in dx.iter_mut().zip(&d) {
            g[0] = inv[0][0] * di[0] + inv[0][1] * di[1];
            g[1] = inv[1][0] * di[0] + inv[1][1] * di[1];
        }
        Ok(Map { n, dn: d, dx, j, inv, det })
    }

    /// The covariant transverse shear strain e_rt (`along` 0) or e_st (`along` 1) of the
    /// displacement interpolation at (r, s): w,r + θ_y x,r − θ_x y,r (and with s).
    fn covariant(&self, r: f64, s: f64, along: usize) -> Result<Row> {
        let m = self.map(r, s)?;
        let (xr, yr) = (m.j[along][0], m.j[along][1]);
        let mut row = [0.0; MAX_DOFS];
        for i in 0..self.nodes {
            row[6 * i + 2] = m.dn[i][along];
            row[6 * i + 4] = m.n[i] * xr;
            row[6 * i + 3] = -m.n[i] * yr;
        }
        Ok(row)
    }

    fn tying(&self) -> Result<Tying> {
        if self.kind == ElementKind::Tri3 {
            let e1 = self.covariant(0.5, 0.0, 0)?;
            let e2 = self.covariant(0.0, 0.5, 1)?;
            let e3r = self.covariant(0.5, 0.5, 0)?;
            let e3s = self.covariant(0.5, 0.5, 1)?;
            let c: Row = std::array::from_fn(|k| e3r[k] - e1[k] - e3s[k] + e2[k]);
            Ok(Tying([e1, e2, c, [0.0; MAX_DOFS]]))
        } else {
            Ok(Tying([self.covariant(0.0, 1.0, 0)?, self.covariant(0.0, -1.0, 0)?, self.covariant(1.0, 0.0, 1)?, self.covariant(-1.0, 0.0, 1)?]))
        }
    }

    /// The assumed covariant shear strains (ẽ_rt, ẽ_st) at (r, s).
    fn assumed_shear(&self, tying: &Tying, r: f64, s: f64) -> [Row; 2] {
        let lerp = |a: &Row, wa: f64, b: &Row, wb: f64| -> Row { std::array::from_fn(|k| wa * a[k] + wb * b[k]) };
        let [t0, t1, t2, t3] = &tying.0;
        if self.kind == ElementKind::Tri3 {
            [lerp(t0, 1.0, t2, s), lerp(t1, 1.0, t2, -r)]
        } else {
            [lerp(t0, 0.5 * (1.0 + s), t1, 0.5 * (1.0 - s)), lerp(t2, 0.5 * (1.0 + r), t3, 0.5 * (1.0 - r))]
        }
    }

    /// The generalized strain operator at (r, s): membrane strains, curvatures, transverse shear
    /// strains (8 rows) and the drilling row θ_z − ω, with the map. The rows act on the nodes' degrees of freedom
    /// through the rigid links from the nodes to the mean plane.
    fn operator(&self, tying: &Tying, r: f64, s: f64) -> Result<([Row; 9], Map)> {
        let m = self.map(r, s)?;
        let mut b = [[0.0; MAX_DOFS]; 9];
        for i in 0..self.nodes {
            let [gx, gy] = m.dx[i];
            let (u, v, tx, ty, tz) = (6 * i, 6 * i + 1, 6 * i + 3, 6 * i + 4, 6 * i + 5);
            b[0][u] = gx;
            b[1][v] = gy;
            b[2][u] = gy;
            b[2][v] = gx;
            b[3][ty] = gx;
            b[4][tx] = -gy;
            b[5][ty] = gy;
            b[5][tx] = -gx;
            b[8][tz] = m.n[i];
            b[8][u] = 0.5 * gy;
            b[8][v] = -0.5 * gx;
        }
        let [ert, est] = self.assumed_shear(tying, r, s);
        for k in 0..MAX_DOFS {
            b[6][k] = m.inv[0][0] * ert[k] + m.inv[0][1] * est[k];
            b[7][k] = m.inv[1][0] * ert[k] + m.inv[1][1] * est[k];
        }
        // Rigid links from the nodes to the mean plane: the corner under node i moves by u − hᵢ θ_y, v + hᵢ θ_x.
        for row in &mut b {
            for (i, h) in self.offsets.iter().enumerate().take(self.nodes) {
                row[6 * i + 4] -= h * row[6 * i];
                row[6 * i + 3] += h * row[6 * i + 1];
            }
        }
        Ok((b, m))
    }

    /// The membrane strain rows (ε_x, ε_y, γ_xy) at (r, s) of the quadrilateral's incompatible
    /// modes u = a₁ (1 − r²) + a₂ (1 − s²), v = a₃ (1 − r²) + a₄ (1 − s²) (E. L. Wilson et al.,
    /// *Incompatible displacement models*, 1973), with their derivatives taken through the
    /// Jacobian at the centre and scaled by det J₀ / det J, so that a constant strain state leaves
    /// them idle and the patch test passes (R. L. Taylor, P. J. Beresford, E. L. Wilson, *A
    /// non-conforming element for stress analysis*, IJNME 10(6):1211–1219, 1976).
    /// The fourth row is their part of the drilling row θ_z − ω, −ω = −½ (v,x − u,y): with it a
    /// node's drilling rotation can follow the membrane's true rotation in in-plane bending, so a
    /// coupling holding θ_z does not stiffen the element.
    fn incompatible(centre: &Map, m: &Map, r: f64, s: f64) -> [[f64; MODES]; 4] {
        let scale = centre.det / m.det;
        let cart =
            |d: [f64; 2]| [(centre.inv[0][0] * d[0] + centre.inv[0][1] * d[1]) * scale, (centre.inv[1][0] * d[0] + centre.inv[1][1] * d[1]) * scale];
        let (g5, g6) = (cart([-2.0 * r, 0.0]), cart([0.0, -2.0 * s]));
        [[g5[0], g6[0], 0.0, 0.0], [0.0, 0.0, g5[1], g6[1]], [g5[1], g6[1], g5[0], g6[0]], [0.5 * g5[1], 0.5 * g6[1], -0.5 * g5[0], -0.5 * g6[0]]]
    }

    /// For a quadrilateral, the coupling of the element's unknowns to its incompatible membrane
    /// modes, K_ci (n × 4), and K_ii⁻¹ (4 × 4), both in the element's axes: the modes are
    /// condensed out element by element.
    fn condensation(&self, tying: &Tying) -> Result<Option<(Vec<[f64; MODES]>, [[f64; MODES]; MODES])>> {
        if self.kind != ElementKind::Quad4 {
            return Ok(None);
        }
        let abd = self.section.abd;
        let drill = self.section.drilling;
        let centre = self.map(0.0, 0.0)?;
        let n = self.size();
        let mut kci = vec![[0.0; MODES]; n];
        let mut kii = [[0.0; MODES]; MODES];
        for p in self.rule().points() {
            let (b, m) = self.operator(tying, p.xi[0], p.xi[1])?;
            let w = m.det * p.weight;
            let bi = Self::incompatible(&centre, &m, p.xi[0], p.xi[1]);
            for q in 0..MODES {
                // ABD times the mode's generalized strain (membrane rows only).
                let c: [f64; 6] = std::array::from_fn(|a| (0..3).map(|d| abd[a][d] * bi[d][q]).sum());
                for (i, row) in kci.iter_mut().enumerate() {
                    row[q] += w * ((0..6).map(|a| b[a][i] * c[a]).sum::<f64>() + drill * b[8][i] * bi[3][q]);
                }
                for (q2, line) in kii.iter_mut().enumerate() {
                    line[q] += w * ((0..3).map(|a| bi[a][q2] * c[a]).sum::<f64>() + drill * bi[3][q2] * bi[3][q]);
                }
            }
        }
        Ok(Some((kci, invert4(kii)?)))
    }

    /// The stiffness matrix in global axes, 6n × 6n, degrees of freedom node by node.
    pub fn stiffness(&self) -> Result<Matrix> {
        let n = self.size();
        let abd = self.section.abd;
        let [hx, hy] = self.section.shear;
        let drill = self.section.drilling;
        let tying = self.tying()?;
        let mut k = Matrix::zeros(n);
        for p in self.rule().points() {
            let (b, m) = self.operator(&tying, p.xi[0], p.xi[1])?;
            let w = m.det * p.weight;
            // C B for the membrane–bending rows.
            let cb: [Row; 6] = std::array::from_fn(|a| std::array::from_fn(|c| (0..6).map(|d| abd[a][d] * b[d][c]).sum()));
            for i in 0..n {
                for j in i..n {
                    let mut v: f64 = (0..6).map(|a| b[a][i] * cb[a][j]).sum();
                    v += hx * b[6][i] * b[6][j] + hy * b[7][i] * b[7][j];
                    v += drill * b[8][i] * b[8][j];
                    if v != 0.0 {
                        k.add(i, j, w * v);
                        if i != j {
                            k.add(j, i, w * v);
                        }
                    }
                }
            }
        }
        // K_cc − K_ci K_ii⁻¹ K_ic: the membrane free of the bilinear field's parasitic shear in
        // in-plane bending.
        if let Some((kci, inv)) = self.condensation(&tying)? {
            for i in 0..n {
                let t: [f64; MODES] = std::array::from_fn(|q| (0..MODES).map(|r| kci[i][r] * inv[r][q]).sum());
                for j in 0..n {
                    let v: f64 = (0..MODES).map(|q| t[q] * kci[j][q]).sum();
                    if v != 0.0 {
                        k.add(i, j, -v);
                    }
                }
            }
        }
        Ok(rotate_matrix(&k, &self.axes))
    }

    /// The consistent mass matrix in global axes, 6n × 6n.
    pub fn mass(&self, density: f64) -> Result<Matrix> {
        Ok(rotate_matrix(&self.local_mass(density)?, &self.axes))
    }

    /// The consistent mass matrix in the element's axes.
    fn local_mass(&self, density: f64) -> Result<Matrix> {
        let [m0, m1, m2] = self.section.inertia.map(|m| density * m);
        let mut mm = Matrix::zeros(self.size());
        for p in self.rule().points() {
            let m = self.map(p.xi[0], p.xi[1])?;
            let w = m.det * p.weight;
            for i in 0..self.nodes {
                for j in 0..self.nodes {
                    let nn = w * m.n[i] * m.n[j];
                    for c in 0..3 {
                        mm.add(6 * i + c, 6 * j + c, m0 * nn);
                    }
                    for c in 3..6 {
                        mm.add(6 * i + c, 6 * j + c, m2 * nn);
                    }
                    if m1 != 0.0 {
                        // u θ_y and −v θ_x, both ways.
                        mm.add(6 * i, 6 * j + 4, m1 * nn);
                        mm.add(6 * i + 4, 6 * j, m1 * nn);
                        mm.add(6 * i + 1, 6 * j + 3, -m1 * nn);
                        mm.add(6 * i + 3, 6 * j + 1, -m1 * nn);
                    }
                }
            }
        }
        Ok(mm)
    }

    /// The lumped mass per degree of freedom (the same in local and global axes).
    pub fn lumped_mass(&self, density: f64) -> Result<Vec<f64>> {
        let mut diag = vec![0.0; self.size()];
        let mut sum = 0.0;
        for p in self.rule().points() {
            let m = self.map(p.xi[0], p.xi[1])?;
            for i in 0..self.nodes {
                let v = m.det * p.weight * m.n[i] * m.n[i];
                diag[6 * i] += v;
                sum += v;
            }
        }
        if !(sum > 0.0) {
            return Err(Error::Degenerate("a shell element has no area".into()));
        }
        let scale = self.area / sum;
        let (m0, m2) = (density * self.section.inertia[0], density * self.section.inertia[2]);
        for i in 0..self.nodes {
            let a = diag[6 * i] * scale;
            for c in 0..3 {
                diag[6 * i + c] = m0 * a;
                diag[6 * i + 3 + c] = m2 * a;
            }
        }
        Ok(diag)
    }

    /// Consistent nodal forces and moments (global) of a uniform force per volume b: the
    /// consistent mass of unit density times the uniform nodal translation b.
    pub fn body_force(&self, b: [f64; 3]) -> Result<Vec<f64>> {
        let r = translation(to_local(&self.axes, b), self.nodes);
        Ok(rotate_to_global(&self.local_mass(1.0)?.mul_vec(&r), &self.axes))
    }

    /// Section forces and surface stresses for the element's nodal displacements and rotations
    /// (global, 6 per node).
    pub fn stresses(&self, u: &[f64]) -> Result<ShellStress> {
        if u.len() != self.size() {
            return Err(Error::Invalid(format!("{} values for a shell element with {} degrees of freedom", u.len(), self.size())));
        }
        let ul = rotate_to_local(u, &self.axes);
        let tying = self.tying()?;
        // The incompatible modes' amplitudes, α = −K_ii⁻¹ K_ic u.
        let modes = self.condensation(&tying)?.map(|(kci, inv)| {
            let f: [f64; MODES] = std::array::from_fn(|q| kci.iter().zip(&ul).map(|(row, x)| row[q] * x).sum());
            let alpha: [f64; MODES] = std::array::from_fn(|q| -(0..MODES).map(|r| inv[q][r] * f[r]).sum::<f64>());
            alpha
        });
        let centre = if modes.is_some() { Some(self.map(0.0, 0.0)?) } else { None };
        let strains = |r: f64, s: f64| -> Result<[f64; 8]> {
            let (b, m) = self.operator(&tying, r, s)?;
            let mut e: [f64; 8] = std::array::from_fn(|a| b[a].iter().zip(&ul).map(|(x, y)| x * y).sum());
            if let (Some(alpha), Some(c0)) = (&modes, &centre) {
                let bi = Self::incompatible(c0, &m, r, s);
                for (a, row) in bi.iter().take(3).enumerate() {
                    e[a] += row.iter().zip(alpha).map(|(x, y)| x * y).sum::<f64>();
                }
            }
            Ok(e)
        };
        let nodal: Vec<[f64; 8]> = if self.kind == ElementKind::Tri3 {
            [[0.0, 0.0], [1.0, 0.0], [0.0, 1.0]].iter().map(|c| strains(c[0], c[1])).collect::<Result<_>>()?
        } else {
            // 2 × 2 Gauss values, extrapolated with the bilinear functions of the points.
            let g = 1.0 / 3f64.sqrt();
            let corners = [[-1.0, -1.0], [1.0, -1.0], [1.0, 1.0], [-1.0, 1.0]];
            let at: Vec<[f64; 8]> = corners.iter().map(|c| strains(c[0] * g, c[1] * g)).collect::<Result<_>>()?;
            corners
                .iter()
                .map(|c| {
                    let (n, _) = shape(ElementKind::Quad4, c[0] / g, c[1] / g);
                    std::array::from_fn(|k| n.iter().zip(&at).map(|(w, v)| w * v[k]).sum())
                })
                .collect()
        };
        let section = &self.section;
        let abd = section.abd;
        let (t, e) = (section.thickness, section.eccentricity);
        let mut out = ShellStress { axes: self.axes, forces: Vec::new(), bottom: Vec::new(), middle: Vec::new(), top: Vec::new(), plies: Vec::new() };
        for g in &nodal {
            let mut f = [0.0; 8];
            for a in 0..6 {
                f[a] = (0..6).map(|b| abd[a][b] * g[b]).sum();
            }
            f[6] = section.shear[0] * g[6];
            f[7] = section.shear[1] * g[7];
            out.forces.push(f);
            let at = |z: f64, middle: bool| {
                let s = section.stress_at(z, [g[0], g[1], g[2]], [g[3], g[4], g[5]]);
                let (txz, tyz) = if middle { (section.shear_stress[0] * f[6], section.shear_stress[1] * f[7]) } else { (0.0, 0.0) };
                tensor_to_global(&self.axes, [[s[0], s[2], txz], [s[2], s[1], tyz], [txz, tyz, 0.0]])
            };
            out.bottom.push(at(e - t / 2.0, false));
            out.middle.push(at(e, true));
            out.top.push(at(e + t / 2.0, false));
            out.plies.push(section.ply_stresses([g[0], g[1], g[2]], [g[3], g[4], g[5]]));
        }
        Ok(out)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// A ply's stress is the section's plane stress at its middle turned into its material axes:
    /// one isotropic ply at 30° under a membrane strain, and two plies whose middles see the
    /// curvature with opposite signs.
    #[test]
    fn ply_stresses_are_in_the_material_axes_at_each_ply_middle() {
        let (e, nu) = (210e3, 0.3);
        let iso = Elastic::Isotropic { young: e, poisson: nu };
        let one = ShellSection::layered(&[Lamina::new(2.0, 30.0, &iso, 1.0).unwrap()], 0.0, 0.0).unwrap();
        let ex = 1e-3;
        let (sx, sy) = (e / (1.0 - nu * nu) * ex, nu * e / (1.0 - nu * nu) * ex);
        let (m, n) = (30f64.to_radians().cos(), 30f64.to_radians().sin());
        let got = one.ply_stresses([ex, 0.0, 0.0], [0.0; 3]);
        let want = [m * m * sx + n * n * sy, n * n * sx + m * m * sy, -m * n * sx + m * n * sy];
        assert_eq!(got.len(), 1);
        for c in 0..3 {
            assert!((got[0][c] - want[c]).abs() < 1e-9 * sx, "{got:?} {want:?}");
        }
        let two = ShellSection::layered(&[Lamina::new(1.0, 0.0, &iso, 1.0).unwrap(), Lamina::new(1.0, 0.0, &iso, 1.0).unwrap()], 0.0, 0.0).unwrap();
        let k = 1e-3;
        let p = two.ply_stresses([0.0; 3], [k, 0.0, 0.0]);
        // ply middles at z = −0.5 and +0.5
        assert!((p[0][0] + 0.5 * k * e / (1.0 - nu * nu)).abs() < 1e-9 && (p[1][0] - 0.5 * k * e / (1.0 - nu * nu)).abs() < 1e-9, "{p:?}");
    }

    const STEEL: Elastic = Elastic::Isotropic { young: 210e3, poisson: 0.3 };

    fn rigid(xyz: &[[f64; 3]], m: usize) -> Vec<f64> {
        xyz.iter()
            .flat_map(|x| {
                let mut d = [0.0; 6];
                if m < 3 {
                    d[m] = 1.0;
                } else {
                    let mut w = [0.0; 3];
                    w[m - 3] = 1.0;
                    d[..3].copy_from_slice(&cross(w, *x));
                    d[3..].copy_from_slice(&w);
                }
                d
            })
            .collect()
    }

    /// A rectangle bent in its plane (u = κ x y, v = −κ x²/2, ν = 0: ε_x = κ y, no shear) stores
    /// exactly the beam's energy ½ E t κ² ∫ y² dA with the incompatible modes, where the bilinear
    /// membrane alone adds parasitic shear; a constant strain state is untouched (patch test).
    #[test]
    fn the_membrane_bends_in_its_plane_exactly_and_passes_the_patch_test() {
        let elastic = Elastic::Isotropic { young: 1000.0, poisson: 0.0 };
        let section = ShellSection::new(0.1, 0.0, &elastic).unwrap();
        let (a, b) = (4.0, 1.0);
        let xyz = [[-a / 2.0, -b / 2.0, 0.0], [a / 2.0, -b / 2.0, 0.0], [a / 2.0, b / 2.0, 0.0], [-a / 2.0, b / 2.0, 0.0]];
        let shell = Shell::new(ElementKind::Quad4, &xyz, section.clone()).unwrap();
        let k = shell.stiffness().unwrap();
        let kappa = 0.01;
        // Drilling rotations at the true rotation ω = ½ (v,x − u,y) = −κ x.
        let u: Vec<f64> = xyz.iter().flat_map(|p| [kappa * p[0] * p[1], -kappa * p[0] * p[0] / 2.0, 0.0, 0.0, 0.0, -kappa * p[0]]).collect();
        let energy = 0.5 * u.iter().zip(k.mul_vec(&u)).map(|(x, y)| x * y).sum::<f64>();
        let exact = 0.5 * 1000.0 * 0.1 * kappa * kappa * a * b.powi(3) / 12.0;
        assert!((energy - exact).abs() <= 1e-9 * exact, "{energy} against {exact}");
        // A distorted element under a constant membrane strain (no rotation): its forces, in the
        // element's axes, are the strain's turned into them.
        let skew = [[0.0, 0.0, 0.0], [2.0, 0.3, 0.0], [2.4, 1.9, 0.0], [-0.3, 1.2, 0.0]];
        let shell = Shell::new(ElementKind::Quad4, &skew, section).unwrap();
        let (ex, ey, gxy) = (1e-3, -4e-4, 6e-4);
        let u: Vec<f64> = skew.iter().flat_map(|p| [ex * p[0] + 0.5 * gxy * p[1], 0.5 * gxy * p[0] + ey * p[1], 0.0, 0.0, 0.0, 0.0]).collect();
        let s = shell.stresses(&u).unwrap();
        let ax = shell.axes();
        let strain = [[ex, 0.5 * gxy, 0.0], [0.5 * gxy, ey, 0.0], [0.0, 0.0, 0.0]];
        let local = |i: usize, j: usize| -> f64 { (0..3).map(|a| (0..3).map(|b| ax[i][a] * strain[a][b] * ax[j][b]).sum::<f64>()).sum() };
        let want = [1000.0 * 0.1 * local(0, 0), 1000.0 * 0.1 * local(1, 1), 500.0 * 0.1 * 2.0 * local(0, 1)];
        for f in &s.forces {
            for c in 0..3 {
                assert!((f[c] - want[c]).abs() <= 1e-9 * 0.1, "{f:?} against {want:?}");
            }
        }
    }

    #[test]
    fn shells_are_free_of_rigid_motion_and_symmetric() {
        let section = ShellSection::new(0.5, 0.25, &STEEL).unwrap();
        // A skew quadrilateral and a triangle in a tilted plane.
        let tilt = |x: f64, y: f64| [x, 0.6 * y, 0.8 * y + 1.0];
        let quad = [tilt(0.0, 0.0), tilt(2.0, 0.2), tilt(2.3, 1.7), tilt(-0.2, 1.4)];
        let tri = [tilt(0.0, 0.0), tilt(2.0, 0.2), tilt(0.4, 1.5)];
        for (kind, xyz) in [(ElementKind::Quad4, &quad[..]), (ElementKind::Tri3, &tri[..])] {
            let shell = Shell::new(kind, xyz, section.clone()).unwrap();
            let k = shell.stiffness().unwrap();
            let scale = (0..k.n).map(|i| k.get(i, i)).fold(0.0, f64::max);
            for i in 0..k.n {
                for j in 0..k.n {
                    assert_eq!(k.get(i, j), k.get(j, i));
                }
            }
            for m in 0..6 {
                let f = k.mul_vec(&rigid(xyz, m));
                assert!(f.iter().all(|v| v.abs() < 1e-10 * scale), "{kind:?} rigid {m}: {f:?}");
            }
            // Mass: translations sum to ρ t A per direction (the offset couples rotations only).
            let m = shell.mass(2.0).unwrap();
            let total = 2.0 * 0.5 * shell.area();
            let s: f64 =
                (0..k.n).filter(|i| i % 6 == 0).flat_map(|i| (0..k.n).filter(|j| j % 6 == 0).map(move |j| (i, j))).map(|(i, j)| m.get(i, j)).sum();
            assert!((s - total).abs() < 1e-12 * total, "{s} {total}");
            let lumped = shell.lumped_mass(2.0).unwrap();
            let s: f64 = lumped.iter().step_by(6).sum();
            assert!((s - total).abs() < 1e-12 * total);
            let body = shell.body_force([0.0, 0.0, -1.0]).unwrap();
            let fz: f64 = body.iter().skip(2).step_by(6).sum();
            assert!((fz + 0.5 * shell.area()).abs() < 1e-12, "{fz}");
        }
        let flat = [[0.0, 0.0, 0.0], [1.0, 0.0, 0.0], [1.0, 1.0, 0.0], [0.5, 0.2, 0.0]];
        assert!(Shell::new(ElementKind::Quad4, &flat, section.clone()).is_err(), "not convex");
        let line = [[0.0, 0.0, 0.0], [1.0, 0.0, 0.0], [2.0, 0.0, 0.0]];
        assert!(Shell::new(ElementKind::Tri3, &line, section.clone()).is_err());
        assert!(Shell::new(ElementKind::Quad8, &flat, section).is_err());
        assert!(ShellSection::new(1.0, 0.0, &Elastic::EngineeringConstants { young: [1.0; 3], poisson: [0.0; 3], shear: [1.0; 3] }).is_err());
    }

    fn close(a: f64, b: f64, rel: f64) -> bool {
        (a - b).abs() <= rel * a.abs().max(b.abs()).max(f64::MIN_POSITIVE)
    }

    #[test]
    fn a_stack_of_one_material_is_the_homogeneous_section() {
        let one = ShellSection::new(2.0, 0.2, &STEEL).unwrap();
        let plies: Vec<Lamina> = [0.5, 1.0, 0.5].iter().map(|t| Lamina::new(*t, 0.0, &STEEL, 1.0).unwrap()).collect();
        let stack = ShellSection::layered(&plies, 0.2, 0.7).unwrap();
        let scale = one.abd.iter().flatten().fold(0.0f64, |m, v| m.max(v.abs()));
        for (a, b) in one.abd.iter().flatten().zip(stack.abd.iter().flatten()) {
            assert!((a - b).abs() <= 1e-12 * scale, "{a} {b}");
        }
        let g = 210e3 / 2.6;
        for axis in 0..2 {
            // Whitney's stiffness of one material is exactly k = 5/6.
            assert!(close(stack.shear[axis], 5.0 / 6.0 * g * 2.0, 1e-12), "{:?}", stack.shear);
            assert!(close(one.shear[axis], stack.shear[axis], 1e-12));
            assert!(close(stack.shear_stress[axis], 1.5 / 2.0, 1e-12), "{:?}", stack.shear_stress);
        }
        for (a, b) in one.inertia.iter().zip(&stack.inertia) {
            assert!(close(*a, *b, 1e-12), "{:?} {:?}", one.inertia, stack.inertia);
        }
        assert!(close(one.drilling, stack.drilling, 1e-12));
    }

    #[test]
    fn a_sandwich_shears_through_its_core() {
        let face = Lamina::new(0.5, 0.0, &Elastic::Isotropic { young: 70e3, poisson: 0.3 }, 2.7e-9).unwrap();
        let soft = Elastic::EngineeringConstants { young: [1.0; 3], poisson: [0.0; 3], shear: [0.4, 30.0, 30.0] };
        let core = Lamina::new(20.0, 0.0, &soft, 5e-11).unwrap();
        let s = ShellSection::layered(&[face, core, face], 0.0, 0.0).unwrap();
        // Sandwich theory: S = G_c d² / c with d the distance between the faces' centroids.
        let (d, c) = (20.5f64, 20.0);
        for axis in 0..2 {
            assert!(close(s.shear[axis], 30.0 * d * d / c, 1e-2), "{:?} against {}", s.shear, 30.0 * d * d / c);
            // The core carries the shear force almost uniformly: τ ≈ 1/d.
            assert!(close(s.shear_stress[axis], 1.0 / d, 1e-2), "{:?}", s.shear_stress);
        }
        // Thin faces: D ≈ E_f/(1−ν²) t_f d² / 2; symmetric, so no membrane–bending coupling.
        let d_faces = 70e3 / (1.0 - 0.09) * 0.5 * d * d / 2.0;
        assert!(close(s.abd[3][3], d_faces, 1e-2), "{} {d_faces}", s.abd[3][3]);
        assert!(s.abd[0][3].abs() < 1e-9 * s.abd[0][0]);
        assert!(close(s.inertia[0], 2.0 * 0.5 * 2.7e-9 + 20.0 * 5e-11, 1e-12));
    }

    #[test]
    fn the_orientation_turns_the_material() {
        let ortho = Elastic::EngineeringConstants { young: [140e3, 10e3, 10e3], poisson: [0.3, 0.3, 0.4], shear: [5e3, 5e3, 3.6e3] };
        let at = |angle: f64| Lamina::new(0.25, angle, &ortho, 1.6e-9).unwrap();
        let ninety = std::f64::consts::FRAC_PI_2;
        let a = ShellSection::layered(&[at(0.0), at(90.0)], 0.1, ninety).unwrap();
        let b = ShellSection::layered(&[at(90.0), at(180.0)], 0.1, 0.0).unwrap();
        for (x, y) in a.abd.iter().flatten().zip(b.abd.iter().flatten()) {
            assert!((x - y).abs() <= 1e-9 * a.abd[0][0], "{x} {y}");
        }
        // Unsymmetric: membrane and bending couple.
        assert!(a.abd[0][3].abs() > 1e-3 * a.abd[0][0] * 0.25);
        let axes = [[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]];
        assert!(close(material_angle(&axes, [0.0, 2.0, 0.0]).unwrap(), ninety, 1e-15));
        assert!(close(material_angle(&axes, [1.0, 1.0, 5.0]).unwrap(), ninety / 2.0, 1e-15));
        // Along the normal: global Z is the normal here too, so global X is taken.
        assert_eq!(material_angle(&axes, [0.0, 0.0, 1.0]), Some(0.0));
        assert_eq!(material_angle(&axes, [0.0, 0.0, 0.0]), Some(0.0));
        // A layered element is free of rigid motion and symmetric.
        let tilt = |x: f64, y: f64| [x, 0.6 * y, 0.8 * y + 1.0];
        let quad = [tilt(0.0, 0.0), tilt(2.0, 0.2), tilt(2.3, 1.7), tilt(-0.2, 1.4)];
        let shell = Shell::layered(ElementKind::Quad4, &quad, &[at(0.0), at(45.0), at(90.0)], 0.3, [1.0, 1.0, 0.0], 0.2).unwrap();
        let k = shell.stiffness().unwrap();
        let scale = (0..k.n).map(|i| k.get(i, i)).fold(0.0, f64::max);
        for i in 0..k.n {
            for j in 0..k.n {
                assert!((k.get(i, j) - k.get(j, i)).abs() <= 1e-12 * scale);
            }
        }
        for m in 0..6 {
            let f = k.mul_vec(&rigid(&quad, m));
            assert!(f.iter().all(|v| v.abs() < 1e-9 * scale), "rigid {m}: {f:?}");
        }
        let stress = shell.stresses(&rigid(&quad, 4)).unwrap();
        assert!(stress.top.iter().flatten().all(|v| v.abs() < 1e-6 * scale));
    }

    /// One element of the MacNeal–Harder twisted beam at 12 × 2: its nodes are 3.1 % of its size off the mean plane.
    #[test]
    fn warped_quadrilaterals_are_free_of_rigid_motion() {
        let (young, thickness) = (29.0e6, 0.32);
        let elastic = Elastic::Isotropic { young, poisson: 0.22 };
        let node = |x: f64, s: f64| {
            let twist = std::f64::consts::FRAC_PI_2 * x / 12.0;
            [x, s * twist.cos(), s * twist.sin()]
        };
        let xyz = [node(0.0, -0.55), node(1.0, -0.55), node(1.0, 0.0), node(0.0, 0.0)];
        for offset in [0.0, 0.25] {
            let shell = Shell::new(ElementKind::Quad4, &xyz, ShellSection::new(thickness, offset, &elastic).unwrap()).unwrap();
            let k = shell.stiffness().unwrap();
            let scale = (0..k.n).map(|i| k.get(i, i)).fold(0.0, f64::max);
            for i in 0..k.n {
                for j in 0..k.n {
                    assert_eq!(k.get(i, j), k.get(j, i));
                }
            }
            for m in 0..6 {
                let motion = rigid(&xyz, m);
                let f = k.mul_vec(&motion);
                assert!(f.iter().all(|v| v.abs() < 1e-10 * scale), "rigid {m}: {f:?}");
                let stress = shell.stresses(&motion).unwrap();
                assert!(stress.forces.iter().flatten().all(|v| v.abs() < 1e-9 * young * thickness), "rigid {m}: {:?}", stress.forces);
            }
        }
    }
}
