//! Sections: what the elements of a set are made of, how thick they are, and how they are
//! integrated.
//!
//! A section is assigned to one set and carries the element formulation for its elements, so one
//! region has one formulation and every solver can express it: the writers map the element kind
//! plus the [`Formulation`] to each format's element names, property cards or formulation
//! numbers.

use std::collections::BTreeMap;

use serde::{Deserialize, Serialize};

use crate::{Error, Model, Result, context, finite, insert_new, positive, remove_existing, replace_existing, require};

/// Most integration points through a shell's thickness.
pub const MAX_SHELL_POINTS: u32 = 15;

/// Most plies in a layered shell section.
pub const MAX_PLIES: usize = 500;

/// One ply of a layered shell section.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Ply {
    pub material: String,
    pub thickness: f64,
    /// The ply's 1-axis about the element normal from the section's material 1-axis, in degrees.
    #[serde(default)]
    pub angle: f64,
    /// Integration points through the ply.
    #[serde(default = "default_ply_points")]
    pub points: u32,
}

fn default_ply_points() -> u32 {
    3
}

/// How a layered section's material 1-axis is found on an element without its own direction.
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum OrientationRule {
    /// `axis` projected onto the element's plane.
    #[default]
    Vector,
    /// Along the element's first edge, from its first node to its second (Nastran's default
    /// material axis for shells).
    FirstEdge,
}

impl OrientationRule {
    fn is_vector(&self) -> bool {
        *self == OrientationRule::Vector
    }
}

/// Where a layered section's material 1-axis lies on each element: a direction projected onto
/// the element's plane (global Z, then global X, when it is within 0.1° of the normal) — the
/// element's own entry in `elements`, else the rule's (`axis`, or the element's first edge) —
/// then turned by `rotation` degrees about the normal.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct MaterialAxis {
    #[serde(default, skip_serializing_if = "OrientationRule::is_vector")]
    pub rule: OrientationRule,
    #[serde(default = "global_x")]
    pub axis: [f64; 3],
    #[serde(default, skip_serializing_if = "is_zero")]
    pub rotation: f64,
    /// Per element label, a direction that replaces `axis` (an element distribution). Written
    /// as `[[label, [x, y, z]], …]`: JSON objects only have string keys, which a model file read
    /// through a JSON value would not turn back into labels.
    #[serde(default, skip_serializing_if = "BTreeMap::is_empty", with = "element_directions")]
    pub elements: BTreeMap<u32, [f64; 3]>,
}

mod element_directions {
    use std::collections::BTreeMap;

    use serde::{Deserialize, Deserializer, Serializer};

    pub fn serialize<S: Serializer>(map: &BTreeMap<u32, [f64; 3]>, s: S) -> Result<S::Ok, S::Error> {
        s.collect_seq(map.iter())
    }

    pub fn deserialize<'de, D: Deserializer<'de>>(d: D) -> Result<BTreeMap<u32, [f64; 3]>, D::Error> {
        let pairs = Vec::<(u32, [f64; 3])>::deserialize(d)?;
        let count = pairs.len();
        let map: BTreeMap<u32, [f64; 3]> = pairs.into_iter().collect();
        if map.len() != count {
            return Err(serde::de::Error::custom("an element appears twice in a material orientation"));
        }
        Ok(map)
    }
}

fn global_x() -> [f64; 3] {
    [1.0, 0.0, 0.0]
}

fn is_zero(v: &f64) -> bool {
    *v == 0.0
}

impl Default for MaterialAxis {
    fn default() -> MaterialAxis {
        MaterialAxis { rule: OrientationRule::Vector, axis: global_x(), rotation: 0.0, elements: BTreeMap::new() }
    }
}

impl MaterialAxis {
    /// The direction projected onto element `label` whose first two nodes are at `first` and
    /// `second`.
    pub fn direction(&self, label: u32, first: [f64; 3], second: [f64; 3]) -> [f64; 3] {
        if let Some(own) = self.elements.get(&label) {
            return *own;
        }
        match self.rule {
            OrientationRule::Vector => self.axis,
            OrientationRule::FirstEdge => [second[0] - first[0], second[1] - first[1], second[2] - first[2]],
        }
    }

    fn validate(&self) -> Result<()> {
        let direction = |v: &[f64; 3]| -> Result<()> {
            for c in v {
                finite("orientation", *c)?;
            }
            if v.iter().all(|c| *c == 0.0) {
                return Err(Error::Invalid("a material orientation direction must not be zero".into()));
            }
            Ok(())
        };
        direction(&self.axis)?;
        finite("orientation rotation", self.rotation)?;
        self.elements.values().try_for_each(direction)
    }
}

/// A beam's cross-section shape. Dimensions are in the section's local axes: `width` along the
/// beam's orientation vector (local 1), `height` across it (local 2).
#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
#[serde(tag = "type", rename_all = "snake_case", deny_unknown_fields)]
pub enum BeamProfile {
    Rectangle {
        width: f64,
        height: f64,
    },
    Circle {
        radius: f64,
    },
    /// A tube: outer radius and wall thickness.
    Pipe {
        radius: f64,
        thickness: f64,
    },
    /// A doubly symmetric I: overall height, flange width, web and flange thicknesses.
    I {
        height: f64,
        width: f64,
        web: f64,
        flange: f64,
    },
    /// A rectangular tube with one wall thickness.
    Box {
        width: f64,
        height: f64,
        thickness: f64,
    },
    /// Given properties instead of a shape (an Abaqus `*BEAM GENERAL SECTION`, a Nastran PBAR):
    /// area, I_y = ∫ z² dA, I_z = ∫ y² dA (no product of inertia) and the torsion constant. The
    /// shear areas are the area (shear factor 1, Abaqus's default for a general section without
    /// transverse shear stiffness).
    General {
        area: f64,
        iy: f64,
        iz: f64,
        torsion: f64,
    },
}

impl BeamProfile {
    /// `rectangle`, `circle`, `pipe`, `i` or `box` (the `type` it is written with).
    pub fn name(&self) -> &'static str {
        match self {
            BeamProfile::Rectangle { .. } => "rectangle",
            BeamProfile::Circle { .. } => "circle",
            BeamProfile::Pipe { .. } => "pipe",
            BeamProfile::I { .. } => "i",
            BeamProfile::Box { .. } => "box",
            BeamProfile::General { .. } => "general",
        }
    }

    pub fn validate(&self) -> Result<()> {
        match *self {
            BeamProfile::Rectangle { width, height } => {
                positive("width", width)?;
                positive("height", height)?;
            }
            BeamProfile::Circle { radius } => {
                positive("radius", radius)?;
            }
            BeamProfile::Pipe { radius, thickness } => {
                positive("radius", radius)?;
                positive("thickness", thickness)?;
                if thickness > radius {
                    return Err(Error::Invalid(format!("a pipe's wall ({thickness}) cannot be thicker than its radius ({radius})")));
                }
            }
            BeamProfile::I { height, width, web, flange } => {
                for (what, v) in [("height", height), ("width", width), ("web", web), ("flange", flange)] {
                    positive(what, v)?;
                }
                if web >= width || 2.0 * flange >= height {
                    return Err(Error::Invalid(
                        "an I profile's web must be narrower than its flanges, and its flanges thinner than half its height".into(),
                    ));
                }
            }
            BeamProfile::Box { width, height, thickness } => {
                for (what, v) in [("width", width), ("height", height), ("thickness", thickness)] {
                    positive(what, v)?;
                }
                if 2.0 * thickness >= width.min(height) {
                    return Err(Error::Invalid("a box's walls must be thinner than half its width and height".into()));
                }
            }
            BeamProfile::General { area, iy, iz, torsion } => {
                for (what, v) in [("area", area), ("iy", iy), ("iz", iz), ("torsion", torsion)] {
                    positive(what, v)?;
                }
            }
        }
        Ok(())
    }

    /// Cross-sectional area.
    pub fn area(&self) -> f64 {
        match *self {
            BeamProfile::Rectangle { width, height } => width * height,
            BeamProfile::Circle { radius } => std::f64::consts::PI * radius * radius,
            BeamProfile::Pipe { radius, thickness } => std::f64::consts::PI * (radius * radius - (radius - thickness).powi(2)),
            BeamProfile::I { height, width, web, flange } => 2.0 * width * flange + (height - 2.0 * flange) * web,
            BeamProfile::Box { width, height, thickness } => width * height - (width - 2.0 * thickness) * (height - 2.0 * thickness),
            BeamProfile::General { area, .. } => area,
        }
    }

    /// The section properties ([`BeamProperties`]); `poisson` enters the shear coefficients.
    pub fn properties(&self, poisson: f64) -> BeamProperties {
        let pi = std::f64::consts::PI;
        let area = self.area();
        match *self {
            BeamProfile::Rectangle { width, height } => {
                let k = 10.0 * (1.0 + poisson) / (12.0 + 11.0 * poisson);
                BeamProperties {
                    area,
                    iy: width * height.powi(3) / 12.0,
                    iz: height * width.powi(3) / 12.0,
                    torsion: rectangle_torsion(width, height),
                    shear_y: k * area,
                    shear_z: k * area,
                }
            }
            BeamProfile::Circle { radius } => {
                let i = pi * radius.powi(4) / 4.0;
                let k = 6.0 * (1.0 + poisson) / (7.0 + 6.0 * poisson);
                BeamProperties { area, iy: i, iz: i, torsion: 2.0 * i, shear_y: k * area, shear_z: k * area }
            }
            BeamProfile::Pipe { radius, thickness } => {
                let inner = radius - thickness;
                let i = pi * (radius.powi(4) - inner.powi(4)) / 4.0;
                let m2 = (inner / radius).powi(2);
                let k = 6.0 * (1.0 + poisson) * (1.0 + m2).powi(2) / ((7.0 + 6.0 * poisson) * (1.0 + m2).powi(2) + (20.0 + 12.0 * poisson) * m2);
                BeamProperties { area, iy: i, iz: i, torsion: 2.0 * i, shear_y: k * area, shear_z: k * area }
            }
            BeamProfile::I { height, width, web, flange } => {
                let inside = height - 2.0 * flange;
                BeamProperties {
                    area,
                    iy: (width * height.powi(3) - (width - web) * inside.powi(3)) / 12.0,
                    iz: (2.0 * flange * width.powi(3) + inside * web.powi(3)) / 12.0,
                    torsion: (2.0 * width * flange.powi(3) + (height - flange) * web.powi(3)) / 3.0,
                    shear_y: 5.0 / 6.0 * 2.0 * width * flange,
                    shear_z: (height - flange) * web,
                }
            }
            BeamProfile::Box { width, height, thickness: t } => {
                let (wi, hi) = (width - 2.0 * t, height - 2.0 * t);
                let (wm, hm) = (width - t, height - t);
                BeamProperties {
                    area,
                    iy: (width * height.powi(3) - wi * hi.powi(3)) / 12.0,
                    iz: (height * width.powi(3) - hi * wi.powi(3)) / 12.0,
                    torsion: 4.0 * (wm * hm).powi(2) * t / (2.0 * (wm + hm)),
                    shear_y: 2.0 * wm * t,
                    shear_z: 2.0 * hm * t,
                }
            }
            BeamProfile::General { area, iy, iz, torsion } => BeamProperties { area, iy, iz, torsion, shear_y: area, shear_z: area },
        }
    }
}

/// A profile's cross-section properties in the beam's local axes: y along the profile's width
/// (local 1, the section's orientation vector made normal to the axis), z along its height
/// (local 2).
///
/// Area, second moments I_y = ∫ z² dA and I_z = ∫ y² dA, the Saint-Venant torsion constant J
/// and the shear areas:
/// - rectangle: J from Saint-Venant's series, J = a b³/3 (1 − 192 b/(π⁵ a) Σ_{n odd}
///   tanh(nπa/2b)/n⁵) for sides a ≥ b (S. P. Timoshenko, J. N. Goodier, *Theory of Elasticity*,
///   3rd ed., McGraw-Hill 1970, §109); shear coefficient 10(1 + ν)/(12 + 11ν);
/// - circle and pipe: J = I_y + I_z; shear coefficients 6(1 + ν)/(7 + 6ν) and, for a tube of
///   radius ratio m, 6(1 + ν)(1 + m²)² / ((7 + 6ν)(1 + m²)² + (20 + 12ν) m²) (G. R. Cowper,
///   *The shear coefficient in Timoshenko's beam theory*, J. Appl. Mech. 33(2):335–340, 1966);
/// - I and box (thin-walled): J = Σ b t³/3 over the midline walls (open I) and Bredt's
///   4 A_m² t / p (closed box); shear areas the walls parallel to the shear, between the midlines
///   of the walls across it (the web for shear along z, 5/6 of the flanges along y; the two
///   webs or the two flanges of a box) (W. D. Pilkey, *Analysis and Design of Elastic Beams*,
///   Wiley 2002, ch. 6).
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct BeamProperties {
    pub area: f64,
    /// ∫ z² dA: bending with deflection along z.
    pub iy: f64,
    /// ∫ y² dA: bending with deflection along y.
    pub iz: f64,
    /// Saint-Venant torsion constant.
    pub torsion: f64,
    /// Shear areas for shear along y and along z.
    pub shear_y: f64,
    pub shear_z: f64,
}

/// Saint-Venant's torsion constant of a solid rectangle.
fn rectangle_torsion(width: f64, height: f64) -> f64 {
    let (a, b) = (width.max(height), width.min(height));
    let pi = std::f64::consts::PI;
    let series: f64 = (0..50).map(|k| f64::from(2 * k + 1)).map(|n| (n * pi * a / (2.0 * b)).tanh() / n.powi(5)).sum();
    a * b * b * b / 3.0 * (1.0 - 192.0 * b / (pi.powi(5) * a) * series)
}

/// What a section describes.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
#[serde(tag = "type", rename_all = "snake_case", deny_unknown_fields)]
pub enum SectionKind {
    /// Continuum solid elements.
    Solid {},
    /// Shell elements: thickness, the reference surface's offset from the mid-surface as a
    /// fraction of the thickness (0 mid-surface, 0.5 on the side the normal points to, -0.5 on
    /// the other), and integration points through the thickness.
    Shell {
        thickness: f64,
        #[serde(default)]
        offset: f64,
        #[serde(default = "default_shell_points")]
        points: u32,
    },
    /// Layered shell elements: plies from the bottom (the side opposite the element normal) to
    /// the top, each with its own material, thickness and angle; `offset` as for shells, a
    /// fraction of the total thickness; `orientation` places the material 1-axis on each element.
    /// The section's own material is empty: the plies name theirs.
    Composite {
        plies: Vec<Ply>,
        #[serde(default)]
        offset: f64,
        #[serde(default)]
        orientation: MaterialAxis,
    },
    /// Beam elements with a library profile. `orientation` is a vector giving the profile's
    /// local 1 direction (projected normal to each beam's axis); it must not be parallel to a
    /// beam.
    Beam { profile: BeamProfile, orientation: [f64; 3] },
    /// Axial members (rods, trusses) with a cross-sectional area.
    Rod { area: f64 },
    /// 2D continuum in plane stress (σzz = 0: thin plates loaded in their plane), of the given
    /// thickness. The elements lie in the XY plane.
    PlaneStress { thickness: f64 },
    /// 2D continuum in plane strain (εzz = 0: a slice of a long body), of the given thickness
    /// (1 mm by default, so results are per millimetre). The elements lie in the XY plane.
    PlaneStrain {
        #[serde(default = "unit_thickness")]
        thickness: f64,
    },
    /// Axisymmetric continuum: the elements lie in the XY half plane x ≥ 0, which is the r–z
    /// plane of a body of revolution about the Y axis (x = radius, y = axial position; the hoop
    /// direction is the third). Forces, reactions and masses are totals over the full
    /// circumference (2π radians).
    Axisymmetric {},
}

fn default_shell_points() -> u32 {
    5
}

/// A plane-strain section's thickness when none is given: 1 mm, the default display system's
/// unit of length.
const UNIT_THICKNESS: crate::units::Typed = crate::units::Typed::new(1.0, "mm");

fn unit_thickness() -> f64 {
    // `1 mm` always converts; a NaN would be refused as a thickness.
    UNIT_THICKNESS.si(crate::units::Quantity::Length).unwrap_or(f64::NAN)
}

/// How a 2D continuum section extends out of its plane: what turns a length along an element
/// edge into an area, and an element's area into a volume.
#[derive(Debug, Clone, Copy, PartialEq)]
pub enum Extent {
    /// Plane stress and plane strain: a uniform thickness.
    Thickness(f64),
    /// Axisymmetric: the full circumference 2πr at radius r = x.
    Revolved,
}

impl Extent {
    /// The out-of-plane measure at a point: the thickness, or 2π x.
    pub fn at(&self, xyz: [f64; 3]) -> f64 {
        match *self {
            Extent::Thickness(t) => t,
            Extent::Revolved => 2.0 * std::f64::consts::PI * xyz[0],
        }
    }
}

impl SectionKind {
    /// The element dimension this section applies to.
    pub fn dimension(&self) -> u8 {
        match self {
            SectionKind::Solid {} => 3,
            SectionKind::Shell { .. }
            | SectionKind::Composite { .. }
            | SectionKind::PlaneStress { .. }
            | SectionKind::PlaneStrain { .. }
            | SectionKind::Axisymmetric {} => 2,
            SectionKind::Beam { .. } | SectionKind::Rod { .. } => 1,
        }
    }

    /// Whether this is a shell section, homogeneous or layered.
    pub fn is_shell(&self) -> bool {
        matches!(self, SectionKind::Shell { .. } | SectionKind::Composite { .. })
    }

    /// A shell section's total thickness.
    pub fn shell_thickness(&self) -> Option<f64> {
        match self {
            SectionKind::Shell { thickness, .. } => Some(*thickness),
            SectionKind::Composite { plies, .. } => Some(plies.iter().map(|p| p.thickness).sum()),
            _ => None,
        }
    }

    /// Whether this is a continuum section (solid or 2D), the kinds with incompatible-mode
    /// formulations.
    pub fn is_continuum(&self) -> bool {
        self.dimension() == 3 || self.is_planar()
    }

    /// Whether this is a 2D continuum section (plane stress, plane strain or axisymmetric).
    pub fn is_planar(&self) -> bool {
        self.extent().is_some()
    }

    /// How a 2D continuum section extends out of its plane (`None` for other kinds).
    pub fn extent(&self) -> Option<Extent> {
        match *self {
            SectionKind::PlaneStress { thickness } | SectionKind::PlaneStrain { thickness } => Some(Extent::Thickness(thickness)),
            SectionKind::Axisymmetric {} => Some(Extent::Revolved),
            _ => None,
        }
    }

    /// `solid`, `shell`, `beam`, `rod`, `plane_stress`, `plane_strain` or `axisymmetric`.
    pub fn name(&self) -> &'static str {
        match self {
            SectionKind::Solid {} => "solid",
            SectionKind::Shell { .. } => "shell",
            SectionKind::Composite { .. } => "composite",
            SectionKind::Beam { .. } => "beam",
            SectionKind::Rod { .. } => "rod",
            SectionKind::PlaneStress { .. } => "plane_stress",
            SectionKind::PlaneStrain { .. } => "plane_strain",
            SectionKind::Axisymmetric {} => "axisymmetric",
        }
    }

    pub fn validate(&self) -> Result<()> {
        match self {
            SectionKind::Solid {} => {}
            SectionKind::Shell { thickness, offset, points } => {
                positive("thickness", *thickness)?;
                if !(finite("offset", *offset)?.abs() <= 0.5) {
                    return Err(Error::Invalid(format!("a shell offset is a fraction of the thickness in -0.5..=0.5, got {offset}")));
                }
                if !(1..=MAX_SHELL_POINTS).contains(points) {
                    return Err(Error::Invalid(format!(
                        "a shell has 1 to {MAX_SHELL_POINTS} integration points through its thickness, got {points}"
                    )));
                }
            }
            SectionKind::Composite { plies, offset, orientation } => {
                if plies.is_empty() || plies.len() > MAX_PLIES {
                    return Err(Error::Invalid(format!("a composite section has 1 to {MAX_PLIES} plies, got {}", plies.len())));
                }
                for (i, ply) in plies.iter().enumerate() {
                    let at = |e: Error| Error::Invalid(format!("ply {}: {e}", i + 1));
                    positive("thickness", ply.thickness).map_err(at)?;
                    finite("angle", ply.angle).map_err(at)?;
                    if ply.material.is_empty() {
                        return Err(at(Error::Invalid("it names no material".into())));
                    }
                    if !(1..=MAX_SHELL_POINTS).contains(&ply.points) {
                        return Err(at(Error::Invalid(format!("a ply has 1 to {MAX_SHELL_POINTS} integration points, got {}", ply.points))));
                    }
                }
                if !(finite("offset", *offset)?.abs() <= 0.5) {
                    return Err(Error::Invalid(format!("a shell offset is a fraction of the thickness in -0.5..=0.5, got {offset}")));
                }
                orientation.validate()?;
            }
            SectionKind::Beam { profile, orientation } => {
                profile.validate()?;
                for c in orientation {
                    finite("orientation", *c)?;
                }
                if orientation.iter().all(|c| *c == 0.0) {
                    return Err(Error::Invalid("a beam's orientation vector must not be zero".into()));
                }
            }
            SectionKind::Rod { area } => {
                positive("area", *area)?;
            }
            SectionKind::PlaneStress { thickness } | SectionKind::PlaneStrain { thickness } => {
                positive("thickness", *thickness)?;
            }
            SectionKind::Axisymmetric {} => {}
        }
        Ok(())
    }
}

/// Number of integration points per element direction.
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq, PartialOrd, Ord, Hash, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum Integration {
    /// The full rule for the element's order.
    #[default]
    Full,
    /// One order lower (cheaper, no shear locking, needs hourglass control).
    Reduced,
}

/// How the section's elements are formulated, independent of any solver's element names.
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq, PartialOrd, Ord, Hash, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Formulation {
    #[serde(default)]
    pub integration: Integration,
    /// Enhanced (incompatible) bending modes: linear hexahedra (solid sections) and linear
    /// quadrilaterals (2D sections) only.
    #[serde(default)]
    pub incompatible_modes: bool,
    /// Mixed displacement–pressure formulation for nearly incompressible materials: solids only.
    #[serde(default)]
    pub hybrid: bool,
}

impl Formulation {
    /// Check the options against each other and against the section kind (the element kinds are
    /// checked when the model is resolved).
    pub fn validate_for(&self, kind: &SectionKind) -> Result<()> {
        if self.incompatible_modes && self.integration == Integration::Reduced {
            return Err(Error::Invalid("incompatible modes use full integration".into()));
        }
        if !kind.is_continuum() && self.incompatible_modes {
            return Err(Error::Invalid(format!("incompatible modes are for solid and 2D sections, not {}", kind.name())));
        }
        let volume_constrained = kind.dimension() == 3 || matches!(kind, SectionKind::PlaneStrain { .. } | SectionKind::Axisymmetric {});
        if self.hybrid && !volume_constrained {
            return Err(Error::Invalid(format!("hybrid formulations are for solid, plane strain and axisymmetric sections, not {}", kind.name())));
        }
        Ok(())
    }
}

/// A section: a material and a kind, assigned to the elements of a set.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Section {
    pub set: String,
    /// The section's material; empty for a composite, whose plies name theirs.
    #[serde(default, skip_serializing_if = "String::is_empty")]
    pub material: String,
    pub kind: SectionKind,
    #[serde(default)]
    pub formulation: Formulation,
}

impl Section {
    pub fn validate(&self) -> Result<()> {
        self.kind.validate()?;
        match (&self.kind, self.material.is_empty()) {
            (SectionKind::Composite { .. }, false) => {
                return Err(Error::Invalid("a composite section names its materials per ply, not as the section's material".into()));
            }
            (SectionKind::Composite { .. }, true) => {}
            (_, true) => return Err(Error::Invalid(format!("a {} section needs a material", self.kind.name()))),
            (_, false) => {}
        }
        self.formulation.validate_for(&self.kind)
    }

    /// The materials the section uses: its own, or each ply's in order (repeats included).
    pub fn materials(&self) -> Vec<&str> {
        match &self.kind {
            SectionKind::Composite { plies, .. } => plies.iter().map(|p| p.material.as_str()).collect(),
            _ => vec![self.material.as_str()],
        }
    }
}

impl Model {
    pub fn sections(&self) -> &BTreeMap<String, Section> {
        &self.sections
    }

    pub fn section(&self, name: &str) -> Option<&Section> {
        self.sections.get(name)
    }

    fn check_section(&self, name: &str, section: &Section) -> Result<()> {
        section.validate().map_err(|e| context("section", name, e))?;
        require(&self.sets, "set", &section.set).map_err(|e| context("section", name, e))?;
        for material in section.materials() {
            require(&self.materials, "material", material).map_err(|e| context("section", name, e))?;
        }
        Ok(())
    }

    pub fn add_section(&mut self, name: &str, section: Section) -> Result<()> {
        self.check_section(name, &section)?;
        insert_new(&mut self.sections, "section", name, section)
    }

    pub fn replace_section(&mut self, name: &str, section: Section) -> Result<()> {
        self.check_section(name, &section)?;
        replace_existing(&mut self.sections, "section", name, section)
    }

    pub fn remove_section(&mut self, name: &str) -> Result<()> {
        remove_existing(&mut self.sections, "section", name).map(|_| ())
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn profiles_and_formulations_validate() {
        assert!(BeamProfile::Pipe { radius: 1.0, thickness: 1.5 }.validate().is_err());
        assert!(BeamProfile::I { height: 10.0, width: 5.0, web: 6.0, flange: 1.0 }.validate().is_err());
        assert!(BeamProfile::Box { width: 10.0, height: 4.0, thickness: 2.0 }.validate().is_err());
        assert!(BeamProfile::Rectangle { width: 1.0, height: f64::NAN }.validate().is_err());
        let i = BeamProfile::I { height: 10.0, width: 5.0, web: 1.0, flange: 1.0 };
        i.validate().unwrap();
        assert_eq!(i.area(), 2.0 * 5.0 + 8.0);
        assert!((BeamProfile::Pipe { radius: 2.0, thickness: 2.0 }.area() - BeamProfile::Circle { radius: 2.0 }.area()).abs() < 1e-12);

        let shell = SectionKind::Shell { thickness: 2.0, offset: 0.0, points: 5 };
        assert!(Formulation { hybrid: true, ..Formulation::default() }.validate_for(&shell).is_err());
        assert!(
            Formulation { incompatible_modes: true, integration: Integration::Reduced, hybrid: false }.validate_for(&SectionKind::Solid {}).is_err()
        );
        Formulation { incompatible_modes: true, hybrid: true, ..Formulation::default() }.validate_for(&SectionKind::Solid {}).unwrap();
        for bad in [
            SectionKind::Shell { thickness: 2.0, offset: 0.6, points: 5 },
            SectionKind::Shell { thickness: 2.0, offset: 0.0, points: 0 },
            SectionKind::Shell { thickness: 0.0, offset: 0.0, points: 5 },
            SectionKind::Beam { profile: BeamProfile::Circle { radius: 1.0 }, orientation: [0.0; 3] },
            SectionKind::Rod { area: -1.0 },
        ] {
            assert!(bad.validate().is_err(), "{bad:?}");
        }
        let mut field = MaterialAxis { rotation: 15.0, ..MaterialAxis::default() };
        field.elements.insert(100_000, [0.0, 1.0, 0.0]);
        let layered = SectionKind::Composite {
            plies: vec![Ply { material: "Face".into(), thickness: 0.5, angle: 45.0, points: 3 }],
            offset: 0.1,
            orientation: field,
        };
        // Through a JSON value, as model files are read: element labels survive.
        let value = serde_json::to_value(&layered).unwrap();
        assert_eq!(value["orientation"]["elements"], serde_json::json!([[100_000, [0.0, 1.0, 0.0]]]));
        assert_eq!(serde_json::from_value::<SectionKind>(value).unwrap(), layered);
        assert!(serde_json::from_value::<SectionKind>(serde_json::json!({"type": "composite", "plies": [{"material": "F", "thickness": 1}], "orientation": {"elements": [[1, [1, 0, 0]], [1, [0, 1, 0]]]}})).is_err());
        // The first-edge rule follows each element's first two nodes; an element's own entry wins.
        let edge: MaterialAxis = serde_json::from_value(serde_json::json!({"rule": "first_edge", "elements": [[7, [0, 0, 1]]]})).unwrap();
        assert_eq!(edge.direction(3, [1.0, 1.0, 0.0], [1.0, 3.0, 0.0]), [0.0, 2.0, 0.0]);
        assert_eq!(edge.direction(7, [1.0, 1.0, 0.0], [1.0, 3.0, 0.0]), [0.0, 0.0, 1.0]);
        assert_eq!(MaterialAxis::default().direction(3, [0.0; 3], [0.0, 1.0, 0.0]), [1.0, 0.0, 0.0]);
        assert!(!serde_json::to_string(&MaterialAxis::default()).unwrap().contains("rule"));
        let parsed: SectionKind = serde_json::from_value(serde_json::json!({"type": "shell", "thickness": 1.5})).unwrap();
        assert_eq!(parsed, SectionKind::Shell { thickness: 1.5, offset: 0.0, points: 5 });
        assert!(
            serde_json::from_value::<SectionKind>(serde_json::json!({"type": "shell", "thickness": 1.5, "thicknes": 2})).is_err(),
            "typos are errors"
        );
        assert!(serde_json::from_value::<SectionKind>(serde_json::json!({"type": "solid", "x": 1})).is_err());
        assert!(serde_json::from_value::<SectionKind>(serde_json::json!({"type": "membrane"})).is_err());
    }

    #[test]
    fn profile_properties() {
        // A square: J = 0.1406 a⁴ (Timoshenko & Goodier's table, 0.1406); thin strip J → b t³/3.
        let sq = BeamProfile::Rectangle { width: 2.0, height: 2.0 }.properties(0.3);
        assert!((sq.torsion / 16.0 - 0.1406).abs() < 1e-4, "{}", sq.torsion / 16.0);
        let strip = BeamProfile::Rectangle { width: 1000.0, height: 1.0 }.properties(0.3);
        assert!((strip.torsion / (1000.0 / 3.0) - 1.0).abs() < 1e-3, "{}", strip.torsion);
        // A thin pipe: the shear coefficient tends to 2(1 + ν)/(4 + 3ν), J = 2 π r³ t.
        let (r, t) = (100.0, 0.01);
        let pipe = BeamProfile::Pipe { radius: r, thickness: t }.properties(0.3);
        let k = pipe.shear_y / pipe.area;
        assert!((k - 2.6 / 4.9).abs() < 1e-3, "{k}");
        assert!((pipe.torsion / (2.0 * std::f64::consts::PI * r.powi(3) * t) - 1.0).abs() < 1e-3);
        // A box is a pair of I sections in bending: the same I_y with webs of twice the thickness.
        let b = BeamProfile::Box { width: 10.0, height: 20.0, thickness: 1.0 }.properties(0.3);
        let i = BeamProfile::I { height: 20.0, width: 10.0, web: 2.0, flange: 1.0 }.properties(0.3);
        assert!((b.iy - i.iy).abs() < 1e-9 && (b.area - i.area).abs() < 1e-12);
        let circle = BeamProfile::Circle { radius: 2.0 }.properties(0.3);
        assert!((circle.torsion - std::f64::consts::PI * 8.0).abs() < 1e-12);
    }

    #[test]
    fn planar_sections() {
        let strain: SectionKind = serde_json::from_value(serde_json::json!({"type": "plane_strain"})).unwrap();
        // 1 mm by default (results per millimetre, as before SI storage).
        assert_eq!(strain, SectionKind::PlaneStrain { thickness: 1e-3 });
        let stress: SectionKind = serde_json::from_value(serde_json::json!({"type": "plane_stress", "thickness": 2.5})).unwrap();
        assert_eq!(stress.extent(), Some(Extent::Thickness(2.5)));
        assert!(serde_json::from_value::<SectionKind>(serde_json::json!({"type": "plane_stress"})).is_err(), "plane stress needs a thickness");
        let axi: SectionKind = serde_json::from_value(serde_json::json!({"type": "axisymmetric"})).unwrap();
        assert_eq!(axi.extent(), Some(Extent::Revolved));
        assert!((Extent::Revolved.at([2.0, 7.0, 0.0]) - 4.0 * std::f64::consts::PI).abs() < 1e-15);
        assert!(axi.is_planar() && stress.is_planar() && !SectionKind::Solid {}.is_planar());
        assert!(!SectionKind::Shell { thickness: 1.0, offset: 0.0, points: 5 }.is_planar());
        for bad in [SectionKind::PlaneStress { thickness: 0.0 }, SectionKind::PlaneStrain { thickness: f64::NAN }] {
            assert!(bad.validate().is_err(), "{bad:?}");
        }
        let im = Formulation { incompatible_modes: true, ..Formulation::default() };
        im.validate_for(&stress).unwrap();
        im.validate_for(&axi).unwrap();
        let hybrid = Formulation { hybrid: true, ..Formulation::default() };
        hybrid.validate_for(&strain).unwrap();
        hybrid.validate_for(&axi).unwrap();
        assert!(hybrid.validate_for(&stress).is_err());
        assert!(im.validate_for(&SectionKind::Shell { thickness: 1.0, offset: 0.0, points: 5 }).is_err());
    }
}
