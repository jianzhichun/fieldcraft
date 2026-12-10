//! Linear constraints and the node coordinate system of model data: `*KINEMATIC COUPLING`,
//! `*COUPLING` with `*KINEMATIC` or `*DISTRIBUTING`, `*EQUATION` and `*SYSTEM` (Abaqus Keywords Reference Guide entries of those names; Analysis
//! User's Guide §35.2.3 "Kinematic coupling constraints", §35.2.1 "Linear constraint equations",
//! §2.1.1 "Node definition" for `*SYSTEM`).
//!
//! - A kinematic coupling ties each node of its data lines to the reference node rigidly in the
//!   listed degrees of freedom (first to last; the first alone when the last is blank; all six
//!   when both are blank). Its nodes are grouped by their degrees of freedom: one FieldCraft
//!   coupling and one node set, both named `KINEMATIC-<reference node>` (a suffix when taken),
//!   per group. `ORIENTATION` (local directions) is not read.
//! - `*COUPLING, CONSTRAINT NAME, REF NODE, SURFACE` names a node surface (`*SURFACE, TYPE=NODE`)
//!   and is followed by `*KINEMATIC` or `*DISTRIBUTING` (uniform weighting only) with its degrees
//!   of freedom (first and last per line; all six with no line): one coupling of that name, on
//!   the surface's node set when it is one set, else on a set named after the coupling.
//!   `ORIENTATION`, `INFLUENCE RADIUS` and unequal distributing weights are not read.
//! - An equation's first line is its number of terms N, then N (node or one-node set, degree of
//!   freedom, coefficient) triples, four to a line; the first term is the one eliminated. Each
//!   equation is named `EQUATION-<k>`, k counting from 1 in input order. A node set of several
//!   nodes (one equation per node) is not read.
//! - `*SYSTEM` gives the nodes defined after it in a local rectangular system: point a (the
//!   origin), b (on the local x axis) and c (in the local x–y plane); a alone translates; no data
//!   line returns to the global system. A and b without c are refused rather than guessed.

use super::{Block, Result, canonical, check_work, error, key, label, number, quantity, row_fields};
use fieldcraft_model::units::Quantity;
use fieldcraft_model::{Coupling, CouplingKind, DisplaySystem, Dofs, Equation, EquationTerm, MAX_EQUATION_TERMS, Model, Set};
use std::collections::{BTreeMap, BTreeSet};

/// A local rectangular system: global = origin + Σ local_i axes[i].
#[derive(Debug, Clone, Copy, PartialEq)]
pub(super) struct Frame {
    origin: [f64; 3],
    axes: [[f64; 3]; 3],
}

impl Frame {
    pub(super) fn global(&self, local: [f64; 3]) -> [f64; 3] {
        std::array::from_fn(|k| self.origin[k] + (0..3).map(|i| local[i] * self.axes[i][k]).sum::<f64>())
    }
}

fn sub(a: [f64; 3], b: [f64; 3]) -> [f64; 3] {
    [a[0] - b[0], a[1] - b[1], a[2] - b[2]]
}

fn unit(v: [f64; 3]) -> Option<[f64; 3]> {
    let n = v.iter().map(|x| x * x).sum::<f64>().sqrt();
    (n > 0.0 && n.is_finite()).then(|| v.map(|x| x / n))
}

/// The system a `*SYSTEM` block sets (`None`: the global one), in input units.
pub(super) fn system(block: &Block<'_>) -> Result<Option<Frame>> {
    block.only(&[])?;
    let mut values = Vec::new();
    for row in &block.rows {
        for token in row_fields(row.text, row.line)? {
            values.push(if token.is_empty() { 0.0 } else { number(&token, row.line)? });
        }
    }
    let p = |i: usize| -> [f64; 3] { std::array::from_fn(|k| values.get(3 * i + k).copied().unwrap_or(0.0)) };
    match values.len() {
        0 => Ok(None),
        1..=3 => Ok(Some(Frame { origin: p(0), axes: [[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]] })),
        7..=9 => {
            let (a, b, c) = (p(0), p(1), p(2));
            let bad = || error(block.line, "*SYSTEM points a, b and c must not be collinear");
            let x = unit(sub(b, a)).ok_or_else(bad)?;
            let ac = sub(c, a);
            let along = ac.iter().zip(&x).map(|(u, v)| u * v).sum::<f64>();
            let y = unit([ac[0] - along * x[0], ac[1] - along * x[1], ac[2] - along * x[2]]).ok_or_else(bad)?;
            let z = [x[1] * y[2] - x[2] * y[1], x[2] * y[0] - x[0] * y[2], x[0] * y[1] - x[1] * y[0]];
            Ok(Some(Frame { origin: a, axes: [x, y, z] }))
        }
        _ => Err(error(block.line, "*SYSTEM needs point a, or points a, b and c (the second data line); a and b alone are not read")),
    }
}

/// A node label, or the one node of a node set.
#[derive(Debug, Clone)]
pub(super) enum Target {
    Node(u32),
    Set(String),
}

fn target(token: &str, line: usize, renames: &super::Renames) -> Result<Target> {
    if token.bytes().next().is_some_and(|c| c.is_ascii_digit()) { Ok(Target::Node(label(token, line)?)) } else { Ok(Target::Set(key(token, line, renames)?)) }
}

fn dof(token: &str, line: usize) -> Result<u8> {
    let d = label(token, line)?;
    u8::try_from(d).ok().filter(|d| (1..=6).contains(d)).ok_or_else(|| error(line, format!("degree of freedom {d} is not 1 to 6")))
}

/// One `*KINEMATIC COUPLING` block.
#[derive(Debug, Clone)]
pub(super) struct KinematicRecord {
    reference: Target,
    /// (node or set, degrees of freedom, line).
    rows: Vec<(Target, Vec<u8>, usize)>,
    line: usize,
}

pub(super) fn kinematic(block: &Block<'_>, renames: &super::Renames) -> Result<KinematicRecord> {
    block.only(&["REFNODE"])?;
    let line = block.line;
    let reference = target(block.required("REFNODE")?, line, renames)?;
    let mut rows = Vec::with_capacity(block.rows.len());
    for (index, row) in block.rows.iter().enumerate() {
        check_work(index)?;
        let f = row_fields(row.text, row.line)?;
        let (first, last) = (f.get(1).filter(|s| !s.is_empty()), f.get(2).filter(|s| !s.is_empty()));
        let dofs: Vec<u8> = match (first, last) {
            (None, None) => (1..=6).collect(),
            (Some(a), None) => vec![dof(a, row.line)?],
            (Some(a), Some(b)) => {
                let (a, b) = (dof(a, row.line)?, dof(b, row.line)?);
                if b < a {
                    return Err(error(row.line, format!("the last degree of freedom {b} is before the first {a}")));
                }
                (a..=b).collect()
            }
            (None, Some(_)) => return Err(error(row.line, "a last degree of freedom without a first")),
        };
        if f.len() > 3 {
            return Err(error(row.line, "*KINEMATIC COUPLING data lines are: node or node set, first and last degree of freedom"));
        }
        let node = f.first().filter(|s| !s.is_empty()).ok_or_else(|| error(row.line, "a coupling line needs a node or node set"))?;
        rows.push((target(node, row.line, renames)?, dofs, row.line));
    }
    if rows.is_empty() {
        return Err(error(line, "*KINEMATIC COUPLING has no data lines"));
    }
    Ok(KinematicRecord { reference, rows, line })
}

/// One `*COUPLING` block and the `*KINEMATIC` or `*DISTRIBUTING` block after it.
#[derive(Debug, Clone)]
pub(super) struct CouplingRecord {
    name: String,
    reference: Target,
    surface: String,
    kind: Option<CouplingKind>,
    dofs: BTreeSet<u8>,
    line: usize,
}

/// A node surface (`*SURFACE, TYPE=NODE`): (node or node set, weight, line) rows.
pub(super) type NodeSurface = Vec<(String, Option<f64>, usize)>;

pub(super) fn coupling(block: &Block<'_>, renames: &super::Renames) -> Result<CouplingRecord> {
    block.only(&["CONSTRAINTNAME", "REFNODE", "SURFACE"])?;
    let line = block.line;
    if !block.rows.is_empty() {
        return Err(error(line, "*COUPLING has no data lines; its *KINEMATIC or *DISTRIBUTING block follows it"));
    }
    Ok(CouplingRecord {
        name: super::named(block.required("CONSTRAINTNAME")?, line, renames)?,
        reference: target(block.required("REFNODE")?, line, renames)?,
        surface: key(block.required("SURFACE")?, line, renames)?,
        kind: None,
        dofs: BTreeSet::new(),
        line,
    })
}

/// The `*KINEMATIC` or `*DISTRIBUTING` block of the `*COUPLING` read just before it.
pub(super) fn coupling_kind(record: Option<&mut CouplingRecord>, block: &Block<'_>) -> Result<()> {
    let line = block.line;
    let record = record.filter(|r| r.kind.is_none()).ok_or_else(|| error(line, format!("*{} must follow its *COUPLING", block.keyword)))?;
    let kind = if block.keyword == "KINEMATIC" {
        block.only(&[])?;
        CouplingKind::Kinematic
    } else {
        block.only(&["WEIGHTINGMETHOD"])?;
        if block.value("WEIGHTINGMETHOD").is_some_and(|w| canonical(w) != "UNIFORM") {
            return Err(error(line, "*DISTRIBUTING: only WEIGHTING METHOD=UNIFORM is read"));
        }
        CouplingKind::Distributing
    };
    for (index, row) in block.rows.iter().enumerate() {
        check_work(index)?;
        let f = row_fields(row.text, row.line)?;
        if f.len() > 2 {
            return Err(error(row.line, format!("*{} data lines are: first and last degree of freedom", block.keyword)));
        }
        let first = f.first().filter(|s| !s.is_empty()).ok_or_else(|| error(row.line, "a degree of freedom line needs its first"))?;
        let a = dof(first, row.line)?;
        let b = match f.get(1).filter(|s| !s.is_empty()) {
            Some(b) => dof(b, row.line)?,
            None => a,
        };
        if b < a {
            return Err(error(row.line, format!("the last degree of freedom {b} is before the first {a}")));
        }
        record.dofs.extend(a..=b);
    }
    if block.rows.is_empty() {
        record.dofs.extend(1..=6);
    }
    record.kind = Some(kind);
    Ok(())
}

/// The equations of one `*EQUATION` block: (target, degree of freedom, coefficient, line) terms.
pub(super) fn equations(block: &Block<'_>, renames: &super::Renames) -> Result<Vec<Vec<(Target, u8, f64, usize)>>> {
    block.only(&[])?;
    let mut out: Vec<Vec<(Target, u8, f64, usize)>> = Vec::new();
    let mut wanted = 0usize;
    for (index, row) in block.rows.iter().enumerate() {
        check_work(index)?;
        let f = row_fields(row.text, row.line)?;
        if wanted == 0 {
            let n = f.first().map(|s| label(s, row.line)).transpose()?.unwrap_or(0) as usize;
            if f.len() != 1 || !(2..=MAX_EQUATION_TERMS).contains(&n) {
                return Err(error(row.line, format!("an equation starts with its number of terms, 2 to {MAX_EQUATION_TERMS}")));
            }
            wanted = n;
            out.push(Vec::with_capacity(n));
            continue;
        }
        if f.len() % 3 != 0 || f.len() > 12 {
            return Err(error(row.line, "equation terms are node or node set, degree of freedom, coefficient; up to four to a line"));
        }
        let terms = out.last_mut().ok_or_else(|| error(row.line, "equation terms before their number"))?;
        for t in f.chunks(3) {
            let [node, d, c] = t else { continue };
            if terms.len() == wanted {
                return Err(error(row.line, format!("more terms than the {wanted} the equation announced")));
            }
            terms.push((target(node, row.line, renames)?, dof(d, row.line)?, number(c, row.line)?, row.line));
        }
        if terms.len() == wanted {
            wanted = 0;
        }
    }
    if wanted != 0 {
        return Err(error(block.line, format!("an equation announced {wanted} terms and has fewer")));
    }
    Ok(out)
}

/// The node a target names: a node of the model, or the one node of a set.
fn node_of(target: &Target, sets: &BTreeMap<String, Vec<u32>>, model: &Model, line: usize) -> Result<u32> {
    let n = match target {
        Target::Node(n) => *n,
        Target::Set(s) => match sets.get(s).map(Vec::as_slice) {
            Some([n]) => *n,
            Some(nodes) => {
                return Err(error(
                    line,
                    format!("node set `{s}` has {} nodes; one equation or reference per node set of one node is read", nodes.len()),
                ));
            }
            None => return Err(error(line, format!("missing node set `{s}`"))),
        },
    };
    model.node(n).map(|_| n).ok_or_else(|| error(line, format!("missing node {n}")))
}

/// What the constraints add, for the read receipt.
#[derive(Debug, Default, Clone, Copy, PartialEq, Eq)]
pub(super) struct Added {
    pub kinematic: usize,
    pub couplings: usize,
    pub equations: usize,
}

/// Add the couplings and equations read to the model, after its sets; `names` holds every set
/// name taken (canonical upper case).
#[allow(clippy::too_many_arguments)]
pub(super) fn apply(
    model: &mut Model,
    kinematic: Vec<KinematicRecord>,
    couplings: Vec<CouplingRecord>,
    node_surfaces: &BTreeMap<String, NodeSurface>,
    equations: Vec<(Vec<(Target, u8, f64, usize)>, usize)>,
    sets: &BTreeMap<String, Vec<u32>>,
    names: &BTreeMap<String, String>,
    units: &DisplaySystem,
    renames: &super::Renames,
) -> Result<Added> {
    let mut added = Added::default();
    let mut taken: BTreeSet<String> = names.keys().cloned().collect();
    for record in &couplings {
        let line = record.line;
        let kind = record.kind.ok_or_else(|| error(line, "*COUPLING needs a *KINEMATIC or *DISTRIBUTING block after it"))?;
        let reference = node_of(&record.reference, sets, model, line)?;
        let rows = node_surfaces.get(&record.surface).ok_or_else(|| error(line, format!("missing node surface `{}`", record.surface)))?;
        let weights: BTreeSet<u64> = rows.iter().map(|(_, w, _)| w.unwrap_or(1.0).to_bits()).collect();
        if kind == CouplingKind::Distributing && weights.len() > 1 {
            return Err(error(line, format!("node surface `{}`: unequal distributing weights are not read", record.surface)));
        }
        let at = |e: fieldcraft_model::Error| error(line, e.to_string());
        let one_set = match rows.as_slice() {
            [(t, _, _)] if !t.bytes().next().is_some_and(|c| c.is_ascii_digit()) => names.get(&t.to_ascii_uppercase()).cloned(),
            _ => None,
        };
        let mut nodes = Vec::new();
        for (t, _, row) in rows {
            match target(t, *row, renames)? {
                Target::Node(n) => nodes.push(node_of(&Target::Node(n), sets, model, *row)?),
                Target::Set(s) => nodes.extend(sets.get(&s).ok_or_else(|| error(*row, format!("missing node set `{s}`")))?),
            }
        }
        if nodes.contains(&reference) {
            return Err(error(line, format!("node {reference} is the coupling's reference node")));
        }
        let set = match one_set {
            Some(s) => s,
            None => {
                let name = (1..)
                    .map(|k| if k == 1 { record.name.clone() } else { format!("{}-{k}", record.name) })
                    .find(|n| !taken.contains(&n.to_ascii_uppercase()))
                    .unwrap_or_else(|| record.name.clone());
                taken.insert(name.to_ascii_uppercase());
                nodes.sort_unstable();
                nodes.dedup();
                model.add_set(&name, Set { nodes, ..Set::default() }).map_err(at)?;
                name
            }
        };
        let dofs = Dofs::try_from(record.dofs.iter().copied().collect::<Vec<u8>>()).map_err(at)?;
        let coupling = Coupling { reference_point: String::new(), reference_node: Some(reference), set, kind, dofs, component: None };
        model.add_coupling(&record.name, coupling).map_err(at)?;
        added.couplings += 1;
    }
    for record in &kinematic {
        let reference = node_of(&record.reference, sets, model, record.line)?;
        // Each node's degrees of freedom (lines may add to a node), then the nodes by them.
        let mut per_node: BTreeMap<u32, BTreeSet<u8>> = BTreeMap::new();
        for (t, dofs, line) in &record.rows {
            let nodes: Vec<u32> = match t {
                Target::Node(n) => vec![node_of(&Target::Node(*n), sets, model, *line)?],
                Target::Set(s) => sets.get(s).cloned().ok_or_else(|| error(*line, format!("missing node set `{s}`")))?,
            };
            for n in nodes {
                if n == reference {
                    return Err(error(*line, format!("node {n} is the coupling's reference node")));
                }
                per_node.entry(n).or_default().extend(dofs.iter().copied());
            }
        }
        let mut groups: BTreeMap<Vec<u8>, Vec<u32>> = BTreeMap::new();
        for (n, dofs) in per_node {
            groups.entry(dofs.into_iter().collect()).or_default().push(n);
        }
        for (dofs, nodes) in groups {
            let base = format!("KINEMATIC-{reference}");
            let name = (1..).map(|k| if k == 1 { base.clone() } else { format!("{base}-{k}") }).find(|n| !taken.contains(n)).unwrap_or(base);
            taken.insert(name.clone());
            let at = |e: fieldcraft_model::Error| error(record.line, e.to_string());
            model.add_set(&name, Set { nodes, ..Set::default() }).map_err(at)?;
            let dofs = Dofs::try_from(dofs).map_err(at)?;
            let coupling = Coupling {
                reference_point: String::new(),
                reference_node: Some(reference),
                set: name.clone(),
                kind: CouplingKind::Kinematic,
                dofs,
                component: None,
            };
            model.add_coupling(&name, coupling).map_err(at)?;
        }
        added.kinematic += 1;
    }
    for (k, (terms, line)) in equations.into_iter().enumerate() {
        let mut out = Vec::with_capacity(terms.len());
        for (t, d, c, at) in terms {
            // Each term is a length: a rotation's coefficient is one, in input units.
            let coefficient = if d > 3 { quantity(units, Quantity::Length, c, at)? } else { c };
            out.push(EquationTerm { node: Some(node_of(&t, sets, model, at)?), reference_point: None, dof: d, coefficient });
        }
        model.add_equation(&format!("EQUATION-{}", k + 1), Equation { terms: out }).map_err(|e| error(line, e.to_string()))?;
        added.equations += 1;
    }
    Ok(added)
}
