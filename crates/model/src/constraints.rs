//! Reference points and couplings.
//!
//! A reference point is a single node off the mesh with three translations and three rotations.
//! A coupling ties it to a set's nodes, so a force, moment or boundary condition on the point acts
//! on a whole face (a bolt hole, a mounting pad) without hand-picked nodes.
//!
//! Each reference point keeps the node label it is written under in every deck. Unless one is
//! given, it gets the highest free label at the top of the label range when it is created, far
//! above the labels meshers use (they count up from 1), so remeshing, adding nodes and adding or
//! removing other reference points never renumber it. A mesh node on the same label is an error
//! of the check.

use std::collections::BTreeMap;

use serde::{Deserialize, Serialize};

use crate::bcs::Dofs;
use crate::{Error, MAX_LABEL, Model, Result, check_coordinates, context, insert_new, not_in_use, remove_existing, replace_existing, require};

/// A reference point.
#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct ReferencePoint {
    pub xyz: [f64; 3],
    /// Its node label in decks; 0 when creating means "choose one" (see the module docs).
    #[serde(default)]
    pub label: u32,
}

/// How a coupling ties the reference point to the set's nodes.
#[derive(Debug, Clone, Copy, PartialEq, Eq, PartialOrd, Ord, Hash, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum CouplingKind {
    /// The nodes follow the reference point rigidly in the coupled degrees of freedom.
    Kinematic,
    /// The reference point's load is spread over the set's element faces as the consistent nodal
    /// loads of a uniform plus linear traction (over a set of nodes only: equally), and its motion
    /// is the best rigid fit of theirs; the region stays free to deform.
    Distributing,
}

/// A coupling between a reference point, or a node of the model, and a set's nodes.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Coupling {
    /// The reference point; empty when `reference_node` is the reference.
    #[serde(default, skip_serializing_if = "String::is_empty")]
    pub reference_point: String,
    /// A node of the model as the reference instead (an Abaqus `REF NODE`, a Nastran RBE2's
    /// independent node): a node of shells or beams, or a node of no element, which then has the
    /// degrees of freedom the constraints give it. It needs rotations, so not a node of solids
    /// only.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub reference_node: Option<u32>,
    pub set: String,
    pub kind: CouplingKind,
    /// The coupled degrees of freedom (all six by default).
    #[serde(default = "Dofs::all")]
    pub dofs: Dofs,
    /// The pre-processor component the rigid element belongs to (a HyperMesh component), which a
    /// writer that has components writes it under; a label only.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub component: Option<String>,
}

impl Coupling {
    /// Its reference's node label in decks: the reference node, or the reference point's label in
    /// `points` (name to label).
    pub fn reference_label(&self, points: &BTreeMap<String, u32>) -> Option<u32> {
        self.reference_node.or_else(|| points.get(&self.reference_point).copied())
    }
}

impl Model {
    pub fn reference_points(&self) -> &BTreeMap<String, ReferencePoint> {
        &self.reference_points
    }

    pub fn reference_point(&self, name: &str) -> Option<&ReferencePoint> {
        self.reference_points.get(name)
    }

    /// Check a reference point's coordinates and label, choosing a label when it has none.
    fn place_reference_point(&self, name: &str, mut point: ReferencePoint, current: Option<u32>) -> Result<ReferencePoint> {
        check_coordinates(&point.xyz).map_err(|e| context("reference point", name, e))?;
        let taken = |l: u32| self.reference_points.iter().any(|(n, p)| n != name && p.label == l);
        if point.label == 0 {
            point.label = match current {
                Some(l) => l,
                None => (1..=MAX_LABEL)
                    .rev()
                    .take(crate::MAX_DEFINITIONS + 1)
                    .find(|l| !taken(*l))
                    .ok_or_else(|| Error::Limit(format!("no node label left for reference point `{name}`")))?,
            };
        }
        if point.label > MAX_LABEL {
            return Err(context("reference point", name, Error::Invalid(format!("label {} is outside 1..={MAX_LABEL}", point.label))));
        }
        if let Some((other, _)) = self.reference_points.iter().find(|(n, p)| *n != name && p.label == point.label) {
            return Err(context("reference point", name, Error::Invalid(format!("label {} is taken by reference point `{other}`", point.label))));
        }
        Ok(point)
    }

    pub fn add_reference_point(&mut self, name: &str, point: ReferencePoint) -> Result<()> {
        let point = self.place_reference_point(name, point, None)?;
        insert_new(&mut self.reference_points, "reference point", name, point)
    }

    /// Replace a reference point; a label of 0 keeps its current one.
    pub fn replace_reference_point(&mut self, name: &str, point: ReferencePoint) -> Result<()> {
        let current = self.reference_points.get(name).map(|p| p.label).ok_or_else(|| Error::NotFound(format!("reference point `{name}`")))?;
        let point = self.place_reference_point(name, point, Some(current))?;
        replace_existing(&mut self.reference_points, "reference point", name, point)
    }

    pub fn remove_reference_point(&mut self, name: &str) -> Result<()> {
        not_in_use("reference point", name, self.reference_point_users(name))?;
        remove_existing(&mut self.reference_points, "reference point", name).map(|_| ())
    }

    /// The definitions that refer to a reference point, as `kind \`name\`` strings.
    pub fn reference_point_users(&self, name: &str) -> Vec<String> {
        let mut users: Vec<String> =
            self.couplings.iter().filter(|(_, c)| c.reference_point == name).map(|(n, _)| format!("coupling `{n}`")).collect();
        users.extend(
            self.boundary_conditions
                .iter()
                .filter(|(_, b)| b.target().reference_point() == Some(name))
                .map(|(n, _)| format!("boundary condition `{n}`")),
        );
        users.extend(self.loads.iter().filter(|(_, l)| l.reference_point() == Some(name)).map(|(n, _)| format!("load `{n}`")));
        users.extend(self.discrete_users(|t| t.reference_point() == Some(name)));
        users.extend(self.equations.iter().filter(|(_, e)| e.reference_points().any(|p| p == name)).map(|(n, _)| format!("equation `{n}`")));
        users.extend(self.sections.iter().filter(|(_, s)| s.reference_point.as_deref() == Some(name)).map(|(n, _)| format!("section `{n}`")));
        users
    }

    /// The node label of each reference point in decks.
    pub fn reference_point_nodes(&self) -> BTreeMap<String, u32> {
        self.reference_points.iter().map(|(n, p)| (n.clone(), p.label)).collect()
    }

    pub fn couplings(&self) -> &BTreeMap<String, Coupling> {
        &self.couplings
    }

    pub fn coupling(&self, name: &str) -> Option<&Coupling> {
        self.couplings.get(name)
    }

    fn check_coupling(&self, name: &str, c: &Coupling) -> Result<()> {
        if c.dofs.is_empty() {
            return Err(context("coupling", name, Error::Invalid("couples no degree of freedom".into())));
        }
        match (c.reference_point.is_empty(), c.reference_node) {
            (false, None) => require(&self.reference_points, "reference point", &c.reference_point).map_err(|e| context("coupling", name, e))?,
            (true, Some(_)) => {}
            _ => return Err(context("coupling", name, Error::Invalid("give a reference point or a reference node, not both".into()))),
        }
        require(&self.sets, "set", &c.set).map_err(|e| context("coupling", name, e))
    }

    pub fn add_coupling(&mut self, name: &str, coupling: Coupling) -> Result<()> {
        self.check_coupling(name, &coupling)?;
        insert_new(&mut self.couplings, "coupling", name, coupling)
    }

    pub fn replace_coupling(&mut self, name: &str, coupling: Coupling) -> Result<()> {
        self.check_coupling(name, &coupling)?;
        replace_existing(&mut self.couplings, "coupling", name, coupling)
    }

    pub fn remove_coupling(&mut self, name: &str) -> Result<()> {
        remove_existing(&mut self.couplings, "coupling", name).map(|_| ())
    }
}

/// One term of a linear equation: a coefficient on one degree of freedom of a mesh node or of a
/// reference point (exactly one of the two).
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct EquationTerm {
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub node: Option<u32>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub reference_point: Option<String>,
    /// 1–3 the translations along X, Y, Z; 4–6 the rotations about them.
    pub dof: u8,
    pub coefficient: f64,
}

/// A linear multi-point constraint Σ cᵢ uᵢ = 0 among degrees of freedom of nodes and reference
/// points, in the global axes. Each term cᵢ uᵢ is a length: a translation's coefficient is
/// dimensionless and a rotation's is a length (the arm of a rigid link, u₁ = u₂ + r θ₂ written
/// u₁ − u₂ − r θ₂ = 0). An equation among rotations only is unchanged by the common scale of its
/// coefficients, so this convention costs it nothing. The first term's degree of freedom is the one the constraint
/// eliminates (as in an Abaqus `*EQUATION`), so it must be free: held by no boundary condition
/// and eliminated by no other constraint.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Equation {
    pub terms: Vec<EquationTerm>,
}

/// Most terms in one equation.
pub const MAX_EQUATION_TERMS: usize = 10_000;

impl Equation {
    pub fn validate(&self) -> Result<()> {
        if self.terms.len() < 2 || self.terms.len() > MAX_EQUATION_TERMS {
            return Err(Error::Invalid(format!("an equation has 2 to {MAX_EQUATION_TERMS} terms, got {}", self.terms.len())));
        }
        let mut seen = std::collections::BTreeSet::new();
        for (i, t) in self.terms.iter().enumerate() {
            let at = |why: String| Error::Invalid(format!("term {}: {why}", i + 1));
            let target = match (&t.node, &t.reference_point) {
                (Some(n), None) => format!("node {n}"),
                (None, Some(p)) if !p.is_empty() => format!("reference point `{p}`"),
                _ => return Err(at("give a node or a reference point".into())),
            };
            if !(1..=6).contains(&t.dof) {
                return Err(at(format!("degree of freedom {} is not 1 to 6", t.dof)));
            }
            if !t.coefficient.is_finite() {
                return Err(at(format!("the coefficient {} is not a finite number", t.coefficient)));
            }
            if !seen.insert((target.clone(), t.dof)) {
                return Err(at(format!("{target} degree of freedom {} appears twice", t.dof)));
            }
        }
        if self.terms.first().is_some_and(|t| t.coefficient == 0.0) {
            return Err(Error::Invalid("the first term is the degree of freedom the equation eliminates: its coefficient must not be zero".into()));
        }
        Ok(())
    }

    /// The reference points its terms name.
    pub fn reference_points(&self) -> impl Iterator<Item = &str> {
        self.terms.iter().filter_map(|t| t.reference_point.as_deref())
    }
}

impl Model {
    pub fn equations(&self) -> &BTreeMap<String, Equation> {
        &self.equations
    }

    pub fn equation(&self, name: &str) -> Option<&Equation> {
        self.equations.get(name)
    }

    fn check_equation(&self, name: &str, e: &Equation) -> Result<()> {
        e.validate().map_err(|err| context("equation", name, err))?;
        for p in e.reference_points() {
            require(&self.reference_points, "reference point", p).map_err(|err| context("equation", name, err))?;
        }
        Ok(())
    }

    pub fn add_equation(&mut self, name: &str, equation: Equation) -> Result<()> {
        self.check_equation(name, &equation)?;
        insert_new(&mut self.equations, "equation", name, equation)
    }

    pub fn replace_equation(&mut self, name: &str, equation: Equation) -> Result<()> {
        self.check_equation(name, &equation)?;
        replace_existing(&mut self.equations, "equation", name, equation)
    }

    pub fn remove_equation(&mut self, name: &str) -> Result<()> {
        remove_existing(&mut self.equations, "equation", name)?;
        for s in &mut self.steps {
            s.equations_off.remove(name);
        }
        Ok(())
    }
}

#[cfg(test)]
mod equation_tests {
    use super::*;

    fn term(node: u32, dof: u8, coefficient: f64) -> EquationTerm {
        EquationTerm { node: Some(node), reference_point: None, dof, coefficient }
    }

    #[test]
    fn equations_are_checked_and_follow_their_reference_points() {
        let mut m = Model::default();
        m.add_reference_point("RP", ReferencePoint { xyz: [0.0; 3], label: 0 }).unwrap();
        let tied =
            Equation { terms: vec![term(1, 3, 1.0), EquationTerm { node: None, reference_point: Some("RP".into()), dof: 3, coefficient: -1.0 }] };
        m.add_equation("hinge", tied.clone()).unwrap();
        assert!(m.remove_reference_point("RP").unwrap_err().to_string().contains("equation `hinge`"));
        for (bad, why) in [
            (Equation { terms: vec![term(1, 3, 1.0)] }, "2 to"),
            (Equation { terms: vec![term(1, 7, 1.0), term(2, 3, 1.0)] }, "not 1 to 6"),
            (Equation { terms: vec![term(1, 3, 0.0), term(2, 3, 1.0)] }, "must not be zero"),
            (Equation { terms: vec![term(1, 3, 1.0), term(1, 3, -1.0)] }, "appears twice"),
            (Equation { terms: vec![term(1, 3, f64::NAN), term(2, 3, 1.0)] }, "finite"),
            (
                Equation {
                    terms: vec![term(1, 3, 1.0), EquationTerm { node: None, reference_point: Some("Nope".into()), dof: 1, coefficient: 1.0 }],
                },
                "Nope",
            ),
        ] {
            let e = m.add_equation("x", bad).unwrap_err().to_string();
            assert!(e.contains(why), "{e}");
        }
        // Renaming the reference point follows into the equation; the file round trip keeps it.
        m.rename(crate::rename::Kind::ReferencePoint, "RP", "Hub").unwrap();
        assert_eq!(m.equation("hinge").unwrap().terms[1].reference_point.as_deref(), Some("Hub"));
        let back: Model = serde_json::from_value(serde_json::to_value(&m).unwrap()).unwrap();
        assert_eq!(back.equation("hinge"), m.equation("hinge"));
    }
}
