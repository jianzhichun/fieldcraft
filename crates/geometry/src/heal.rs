//! Body healing: sew a body's own gaps, collapse tolerance-scale defects and merge faces on one
//! surface, as a model-level recipe (`geometry.heal`) replayed whenever the design is rebuilt.
//!
//! The steps run in a fixed order: sew, then tolerance defects, then face merge. A step that
//! fails leaves the body at the previous step's result; the report says why. Face names are
//! carried through the kernel's own history where it reports one, and otherwise worked out from
//! the geometry (same surface, not smaller); when neither can place a face the step refuses
//! rather than guess a name.

use std::collections::BTreeMap;

use solidcraft_kernel::KernelError;
use solidcore_record::brep::Loop;

use std::sync::Arc;

use crate::{Design, Error, Face, FeatureError, Result, Shape};

/// The widest gap a heal sews, mm (the kernel's own repair cap).
pub const MAX_SEW: f64 = 1.0;
/// Most keep edges one heal takes.
pub const MAX_KEEP: usize = 4096;

/// A body healing recipe (`geometry.heal`), in millimetres.
#[derive(Debug, Clone, PartialEq)]
pub struct Heal {
    pub name: String,
    /// The bodies to clean; empty: every body of the design.
    pub bodies: Vec<String>,
    /// The widest gap sewn; `None`: no sewing.
    pub sew: Option<f64>,
    /// Collapse edges shorter than their own tolerance and remove sliver faces between
    /// coincident edges (no tolerance grows).
    pub tolerance_defects: bool,
    /// Merge faces on one surface across the edges between them.
    pub merge: bool,
    /// Edges not merged across, picked by a point near each.
    pub keep: Vec<KeepEdge>,
}

/// An edge a heal must not merge across: the edge nearest `at` on `body`.
#[derive(Debug, Clone, PartialEq)]
pub struct KeepEdge {
    pub body: String,
    pub at: [f64; 3],
    /// How far the point may be from its edge; `None`: a thousandth of the body's diagonal.
    pub tolerance: Option<f64>,
}

/// One step's outcome on one body.
#[derive(Debug, Clone, Default, PartialEq)]
pub struct StepReport {
    /// `sew`, `tolerance_defects` or `merge`.
    pub step: &'static str,
    pub changed: bool,
    /// Why the step could not run; the body keeps the previous step's result.
    pub error: Option<String>,
    /// Why the step found nothing to do.
    pub why_not: Option<String>,
    pub faces_before: usize,
    pub faces_after: usize,
    pub edges_before: usize,
    pub edges_after: usize,
    pub vertices_before: usize,
    pub vertices_after: usize,
    pub open_edges_before: Option<usize>,
    pub open_edges_after: Option<usize>,
    // tolerance_defects' counts.
    pub squeezed_edges: usize,
    pub re_ended_edges: usize,
    pub collapsed_faces: usize,
    pub cut_pieces: usize,
    pub largest_bound: f64,
    pub refused: Vec<String>,
    /// Old face name → the name of the face it became, for merged faces.
    pub absorbed: Vec<(String, String)>,
    /// Faces the step made without an old name to carry.
    pub generated: Vec<String>,
}

/// A body's healing outcome.
#[derive(Debug, Clone, Default, PartialEq)]
pub struct HealReport {
    /// The heal that ran.
    pub heal: String,
    pub body: String,
    pub steps: Vec<StepReport>,
    /// At least one step changed the body.
    pub changed: bool,
    /// A step failed; the body is at the last step that succeeded.
    pub error: Option<String>,
}

impl Shape {
    /// The kernel's counts of the body's faces, edges and vertices.
    pub fn topology(&self) -> Result<solidcraft_kernel::TopoCounts> {
        Ok(solidcraft_kernel::guard("topology", || solidcraft_kernel::merged_topology(&self.body))?)
    }

    /// Edges used by one face: the body's open boundary (0 for a closed solid), counted from the
    /// record's edge uses.
    pub fn open_edges(&self) -> Result<usize> {
        let record = solidcraft_kernel::brep_record(&self.body)?;
        let mut uses = vec![0u32; record.edges.len()];
        for face in &record.faces {
            for l in &face.loops {
                if let Loop::Edges { edges } = l {
                    for e in edges {
                        if let Some(u) = uses.get_mut(e.edge as usize) {
                            *u += 1;
                        }
                    }
                }
            }
        }
        Ok(uses.iter().filter(|&&u| u == 1).count())
    }

    /// `self` healed by `heal`, and what each step did. A step that fails leaves the body at the
    /// previous step's result; the recipe's other steps still run.
    pub fn healed(&self, heal: &Heal) -> Result<(Shape, HealReport)> {
        if let Some(sew) = heal.sew
            && !(sew.is_finite() && sew > 0.0 && sew <= MAX_SEW)
        {
            return Err(Error::Invalid(format!("sew must be above 0 and at most {MAX_SEW}")));
        }
        if heal.keep.len() > MAX_KEEP {
            return Err(Error::Invalid(format!("a heal takes at most {MAX_KEEP} keep edges")));
        }
        if heal.sew.is_none() && !heal.tolerance_defects && !heal.merge {
            return Err(Error::Invalid("choose sew, tolerance_defects or merge".into()));
        }
        let before_record = solidcraft_kernel::brep_record(&self.body)?;
        let mut shape = self.clone();
        let mut steps = Vec::new();
        let mut error: Option<String> = None;
        if let Some(sew) = heal.sew {
            let (next, step) = shape.sew_step(&heal.name, sew);
            error = error.or_else(|| step.error.clone());
            if let Some(next) = next {
                shape = next;
            }
            steps.push(step);
        }
        if heal.tolerance_defects {
            let (next, step) = shape.tolerance_step(&heal.name)?;
            error = error.or_else(|| step.error.clone());
            if let Some(next) = next {
                shape = next;
            }
            steps.push(step);
        }
        if heal.merge {
            let (next, step) = shape.merge_step(heal);
            error = error.or_else(|| step.error.clone());
            if let Some(next) = next {
                shape = next;
            }
            steps.push(step);
        }
        let changed = solidcraft_kernel::brep_record(&shape.body)? != before_record;
        let report = HealReport { heal: heal.name.clone(), body: self.name.clone(), steps, changed, error };
        Ok((shape, report))
    }

    /// Sew the body's own gaps under `tol`; `None` (and a step error) when it fails.
    fn sew_step(&self, name: &str, tol: f64) -> (Option<Shape>, StepReport) {
        let mut step = StepReport { step: "sew", open_edges_before: self.open_edges().ok(), ..StepReport::default() };
        if let Some(c) = self.topology().ok() {
            step.faces_before = c.faces;
            step.edges_before = c.edges;
            step.vertices_before = c.vertices;
        }
        // The kernel's repair sews free edges that pair up within `gap`; patching and tolerance
        // collapse are off (they are other steps), so nothing else moves.
        let options = solidcraft_kernel::RepairOptions { gap: tol, patch_holes: false, heal_first: false };
        let (sewed, repair) = match solidcraft_kernel::repair(&self.body, &options) {
            Ok(v) => v,
            Err(solidcraft_kernel::KernelError::Repair(r)) => {
                step.why_not = Some(format!("{r}"));
                step.faces_after = step.faces_before;
                step.edges_after = step.edges_before;
                step.vertices_after = step.vertices_before;
                return (None, step);
            }
            Err(e) => {
                step.error = Some(format!("sew: {e}"));
                return (None, step);
            }
        };
        let faces = if sewed.face_count() == self.faces.len() {
            self.faces.clone()
        } else {
            match names_by_geometry(self, &sewed, name, "sew") {
                Ok(f) => f,
                Err(e) => {
                    step.error = Some(format!("sew: {e}"));
                    return (None, step);
                }
            }
        };
        if let Some(c) = count_of(&sewed) {
            step.faces_after = c.faces;
            step.edges_after = c.edges;
            step.vertices_after = c.vertices;
        }
        let mut healer = Shape { name: self.name.clone(), body: sewed, faces, face_map: Vec::new(), cuts: Vec::new(), color: self.color };
        step.open_edges_after = healer.open_edges().ok();
        step.changed = !same_record(&self.body, &healer.body) && repair.changed();
        step.absorbed = absorbed(&self.faces, &healer.faces);
        if !step.changed {
            step.why_not = Some("no pair of free edges lies within the tolerance".into());
            healer = self.clone();
        }
        (step.changed.then_some(healer), step)
    }

    /// Merge faces on one surface across the edges between them, keeping the edges named by
    /// points on this body. The kernel's merge needs a proved, outward solid; a body that fails
    /// that test keeps its faces and reports why.
    fn merge_step(&self, heal: &Heal) -> (Option<Shape>, StepReport) {
        let mut step = StepReport { step: "merge", open_edges_before: self.open_edges().ok(), ..StepReport::default() };
        if let Some(c) = self.topology().ok() {
            step.faces_before = c.faces;
            step.edges_before = c.edges;
            step.vertices_before = c.vertices;
        }
        let points: Vec<[f64; 3]> = heal.keep.iter().filter(|k| k.body == self.name).map(|k| k.at).collect();
        let record = match solidcraft_kernel::brep_record(&self.body) {
            Ok(r) => r,
            Err(e) => {
                step.error = Some(format!("merge faces: {e}"));
                return (None, step);
            }
        };
        let (ops, _order) = match solidcore_ops::Body::from_record(&record, true) {
            Ok(v) => v,
            Err(e) => {
                step.error = Some(format!("merge faces: {e}"));
                return (None, step);
            }
        };
        // The merge takes one pick tolerance; the widest given on one body is used (a point that
        // then picks two edges comes back as an ambiguity, reported, not merged).
        let given = heal.keep.iter().filter(|k| k.body == self.name).filter_map(|k| k.tolerance).fold(0.0, f64::max);
        let tolerance = if given > 0.0 {
            given
        } else {
            match self.size() {
                Ok(d) => d * 1e-3,
                Err(e) => {
                    step.error = Some(format!("merge faces: {e}"));
                    return (None, step);
                }
            }
        };
        let keep = if points.is_empty() { solidcore_ops::stitch::KeptEdges::Native(&[]) } else { solidcore_ops::stitch::KeptEdges::Nearest { points: &points, tolerance } };
        let options = solidcore_ops::stitch::MergeOptions { contract: solidcore_ops::Contract::Proved, grow_tolerances: false };
        let merged = match solidcore_ops::stitch::merge_faces_with(ops, keep, options) {
            Ok(Ok(b)) => b,
            Ok(Err(miss)) => {
                step.error = Some(match miss {
                    solidcore_ops::pick::Miss::None(i) => format!("keep point {} is not near any edge", i + 1),
                    solidcore_ops::pick::Miss::Ambiguous(i) => format!("keep point {} is near two edges", i + 1),
                });
                return (None, step);
            }
            Err(e) => {
                step.error = Some(format!("merge faces: {e}"));
                return (None, step);
            }
        };
        let (record, _) = match merged.to_record() {
            Ok(v) => v,
            Err(e) => {
                step.error = Some(format!("merge faces: {e}"));
                return (None, step);
            }
        };
        let body = match solidcraft_kernel::Body::from_record(record) {
            Ok(b) => b,
            Err(e) => {
                step.error = Some(format!("merge faces: {e}"));
                return (None, step);
            }
        };
        let faces = match names_by_geometry(self, &body, &heal.name, "merge") {
            Ok(f) => f,
            Err(e) => {
                step.error = Some(format!("merge faces: {e}"));
                return (None, step);
            }
        };
        let shape = Shape { name: self.name.clone(), body, faces, face_map: Vec::new(), cuts: Vec::new(), color: self.color };
        if let Some(c) = shape.topology().ok() {
            step.faces_after = c.faces;
            step.edges_after = c.edges;
            step.vertices_after = c.vertices;
        }
        step.open_edges_after = shape.open_edges().ok();
        step.changed = !same_record(&self.body, &shape.body);
        step.absorbed = absorbed(&self.faces, &shape.faces);
        if step.changed {
            (Some(shape), step)
        } else {
            step.why_not = Some("no two faces on one surface share an edge to merge".into());
            (None, step)
        }
    }

    /// Collapse tolerance-scale defects; a cancelled heal is an error of the whole command.
    fn tolerance_step(&self, name: &str) -> Result<(Option<Shape>, StepReport)> {
        let mut step = StepReport { step: "tolerance_defects", open_edges_before: self.open_edges().ok(), ..StepReport::default() };
        if let Some(c) = self.topology().ok() {
            step.faces_before = c.faces;
            step.edges_before = c.edges;
            step.vertices_before = c.vertices;
        }
        let healed = match solidcraft_kernel::heal_tolerance_defects(&self.body) {
            Ok(Some((body, h))) => (body, h),
            Ok(None) => {
                step.why_not = Some("no tolerance-scale defect could be proved".into());
                step.faces_after = step.faces_before;
                step.edges_after = step.edges_before;
                step.vertices_after = step.vertices_before;
                return Ok((None, step));
            }
            Err(KernelError::Heal(solidcraft_kernel::HealFailure::Stopped)) => {
                return Err(Error::Model(fieldcraft_model::Error::Cancelled));
            }
            Err(e) => {
                step.error = Some(format!("tolerance defects: {e}"));
                return Ok((None, step));
            }
        };
        let (body, h) = healed;
        step.squeezed_edges = h.squeezed_edges;
        step.re_ended_edges = h.re_ended_edges;
        step.collapsed_faces = h.collapsed_faces;
        step.cut_pieces = h.cut_pieces;
        step.largest_bound = h.largest_bound;
        step.refused = h.check.as_ref().map(|c| c.tests.iter().map(|t| t.name.clone()).collect()).unwrap_or_default();
        let faces = match tolerance_face_names(self, &body, &h.face_source, name) {
            Ok(f) => f,
            Err(e) => {
                step.error = Some(format!("tolerance defects: {e}"));
                return Ok((None, step));
            }
        };
        let mut shape = Shape { name: self.name.clone(), body, faces, face_map: Vec::new(), cuts: Vec::new(), color: self.color };
        if let Some(c) = count_of(&shape.body) {
            step.faces_after = c.faces;
            step.edges_after = c.edges;
            step.vertices_after = c.vertices;
        }
        step.open_edges_after = shape.open_edges().ok();
        step.changed = !same_record(&self.body, &shape.body);
        step.absorbed = absorbed(&self.faces, &shape.faces);
        if !step.changed {
            shape = self.clone();
        }
        Ok((step.changed.then_some(shape), step))
    }
}

fn count_of(body: &solidcraft_kernel::Body) -> Option<solidcraft_kernel::TopoCounts> {
    solidcraft_kernel::guard("topology", || solidcraft_kernel::merged_topology(body)).ok()
}

fn same_record(a: &solidcraft_kernel::Body, b: &solidcraft_kernel::Body) -> bool {
    match (solidcraft_kernel::brep_record(a), solidcraft_kernel::brep_record(b)) {
        (Ok(a), Ok(b)) => a == b,
        _ => false,
    }
}

/// Old face name → the name of the face it became (for names that disappeared).
fn absorbed(before: &[Face], after: &[Face]) -> Vec<(String, String)> {
    let now: std::collections::BTreeSet<&str> = after.iter().flat_map(|f| std::iter::once(f.name.as_str()).chain(f.members.iter().map(String::as_str))).collect();
    let mut out = Vec::new();
    for f in before {
        let names = if f.members.is_empty() { vec![f.name.clone()] } else { f.members.clone() };
        for n in names {
            if !now.contains(n.as_str()) {
                if let Some(into) = after.iter().find(|a| a.members.contains(&n) || a.name == n) {
                    out.push((n, into.name.clone()));
                }
            }
        }
    }
    out
}

/// The faces of `after`, named from the tolerance heal's face sources over `before`'s faces.
fn tolerance_face_names(before: &Shape, after: &solidcraft_kernel::Body, source: &[usize], heal: &str) -> Result<Vec<Face>> {
    if source.len() != after.face_count() {
        return Err(Error::Failed("tolerance defects: the kernel's face map is incomplete".into()));
    }
    if before.faces.is_empty() {
        return Ok((0..after.face_count()).map(|i| generated_face(heal, "tolerance_defects", i)).collect());
    }
    let mut faces = Vec::with_capacity(source.len());
    for (i, &f) in source.iter().enumerate() {
        if f >= before.faces.len() {
            return Err(Error::Failed(format!("tolerance defects: face {i} maps from face {f}, beyond the body's {} faces", before.faces.len())));
        }
        let old = &before.faces[f];
        faces.push(Face { name: old.name.clone(), exact: old.exact, members: old.members.clone(), kept_surface: None });
    }
    Ok(faces)
}

fn named_face(before: &Shape, origins: &[usize], heal: &str, step: &str, i: usize) -> Result<Face> {
    if before.faces.is_empty() {
        return Ok(generated_face(heal, step, i));
    }
    match origins {
        [] => Ok(generated_face(heal, step, i)),
        [f] => {
            let face = before.faces.get(*f).ok_or_else(|| Error::Failed(format!("{step}: face {f} is not one of the body's faces")))?;
            Ok(Face { name: face.name.clone(), exact: face.exact, members: face.members.clone(), kept_surface: None })
        }
        many => {
            let mut names = Vec::new();
            let mut best: Option<(f64, &Face)> = None;
            for &f in many {
                let face = before.faces.get(f).ok_or_else(|| Error::Failed(format!("{step}: face {f} is not one of the body's faces")))?;
                let area = before.body.face_area(f).ok().flatten().unwrap_or(0.0);
                if best.is_none_or(|(a, _)| area > a) {
                    best = Some((area, face));
                }
                if face.members.is_empty() {
                    names.push(face.name.clone());
                } else {
                    names.extend(face.members.iter().cloned());
                }
            }
            names.sort();
            names.dedup();
            let kept = best.map(|(_, f)| f).ok_or_else(|| Error::Failed(format!("{step}: a merged face has no members")))?;
            Ok(Face { name: kept.name.clone(), exact: false, members: names, kept_surface: None })
        }
    }
}

fn generated_face(heal: &str, step: &str, i: usize) -> Face {
    Face { name: format!("heal:{heal}:{step}:f{i}"), exact: false, members: Vec::new(), kept_surface: None }
}

/// Names for `after` worked out from the geometry when the kernel reports no history: each old
/// face's boundary point must land on a face of the same surface that is no smaller.
fn names_by_geometry(before: &Shape, after: &solidcraft_kernel::Body, heal: &str, step: &str) -> Result<Vec<Face>> {
    let record = solidcraft_kernel::brep_record(&before.body)?;
    let tol = (before.size()? * 1e-6).max(1e-6);
    let mut groups: BTreeMap<usize, Vec<usize>> = BTreeMap::new();
    let mut mapped = 0usize;
    for f in 0..record.faces.len() {
        let Some(p) = face_probe(&record, f) else { continue };
        let Some((d, g)) = after.face_and_dist_at(solidcore_record::Vec3 { x: p[0], y: p[1], z: p[2] }, tol) else { continue };
        if d > tol || g >= after.face_count() {
            continue;
        }
        let same_surface = solidcraft_kernel::face_surface(&before.body, f) == solidcraft_kernel::face_surface(after, g);
        if !same_surface {
            continue;
        }
        let old_area = before.body.face_area(f).ok().flatten().unwrap_or(0.0);
        let new_area = after.face_area(g).ok().flatten().unwrap_or(0.0);
        if old_area > new_area + tol * tol {
            continue;
        }
        groups.entry(g).or_default().push(f);
        mapped += 1;
    }
    if mapped == 0 && !record.faces.is_empty() {
        return Err(Error::Failed(format!("{step}: the kernel did not report how the faces map")));
    }
    let mut faces = Vec::with_capacity(after.face_count());
    for i in 0..after.face_count() {
        match groups.get(&i) {
            Some(members) => faces.push(named_face(before, members, heal, step, i)?),
            None => faces.push(generated_face(heal, step, i)),
        }
    }
    Ok(faces)
}

fn face_probe(record: &solidcore_record::brep::Brep, f: usize) -> Option<[f64; 3]> {
    let face = record.faces.get(f)?;
    let vertex = match face.loops.first()? {
        Loop::Edges { edges } => record.edges.get(edges.first()?.edge as usize)?.vertices[0],
        Loop::Vertex { vertex } => *vertex,
    };
    let v = record.vertices.get(vertex as usize)?;
    Some(v.point)
}
/// The heals applied to a design, and the design as it came into them.
#[derive(Debug)]
pub(crate) struct Applied {
    pub(crate) original: Design,
    pub(crate) heals: Vec<Heal>,
    pub(crate) reports: Vec<HealReport>,
}

impl Design {
    /// The design with `heals` applied, from the design as opened (before earlier heals), and
    /// each body's report. A heal naming a body the design lacks, or failing on one, is listed
    /// in [`Design::errors`] (`heal <name>`) and the rest still apply.
    pub fn healed(&self, heals: &[Heal]) -> Result<(Design, Vec<HealReport>)> {
        let base = self.heal.as_deref().map_or(self, |a| &a.original);
        if heals.is_empty() {
            return Ok(match self.heal.as_deref() {
                Some(a) => (a.original.clone(), Vec::new()),
                None => (self.clone(), Vec::new()),
            });
        }
        if let Some(a) = self.heal.as_deref().filter(|a| a.heals == heals) {
            return Ok((self.clone(), a.reports.clone()));
        }
        let mut bodies = base.bodies.clone();
        let mut reports = Vec::new();
        let mut errors: Vec<FeatureError> = base.errors.iter().filter(|e| !e.feature.starts_with("heal ")).cloned().collect();
        let existing: Vec<String> = base.bodies.iter().map(|b| b.name.clone()).collect();
        for heal in heals {
            for name in &heal.bodies {
                if !existing.contains(name) {
                    errors.push(FeatureError {
                        feature: format!("heal {}", heal.name),
                        message: format!("the design has no body `{name}`"),
                        bodies: vec![name.clone()],
                    });
                }
            }
            let targets: Vec<usize> = bodies
                .iter()
                .enumerate()
                .filter(|(_, b)| heal.bodies.is_empty() || heal.bodies.contains(&b.name))
                .map(|(i, _)| i)
                .collect();
            for i in targets {
                let shape = bodies[i].clone();
                let (next, report) = match shape.healed(heal) {
                    Ok((next, report)) => (next, report),
                    // A cancelled job stops the whole command; it is not a per-body failure.
                    Err(e) if matches!(&e, Error::Model(fieldcraft_model::Error::Cancelled)) => return Err(e),
                    Err(e) => (
                        shape.clone(),
                        HealReport { heal: heal.name.clone(), body: shape.name.clone(), steps: Vec::new(), changed: false, error: Some(e.to_string()) },
                    ),
                };
                if let Some(why) = &report.error {
                    errors.push(FeatureError {
                        feature: format!("heal {}", heal.name),
                        message: format!("`{}`: {why}", report.body),
                        bodies: vec![report.body.clone()],
                    });
                }
                if report.changed {
                    bodies[i] = next;
                }
                reports.push(report);
            }
        }
        let source = Arc::new(bodies.clone());
        let healed = Design {
            name: base.name.clone(),
            bodies,
            errors,
            cuts: Vec::new(),
            source: source.clone(),
            opened: source,
            history: base.history.clone(),
            defeat: base.defeat.clone(),
            heal: Some(Arc::new(Applied { original: base.clone(), heals: heals.to_vec(), reports: reports.clone() })),
            // healing redraws faces, not the assembly: the instances stay as opened
            instances: base.instances.clone(),
            instance_warnings: base.instance_warnings.clone(),
            source_instances: base.source_instances.clone(),
        };
        Ok((healed, reports))
    }

    /// The heal reports of `name` (every heal when `None`): what each body's steps did.
    pub fn heal_reports(&self, name: Option<&str>) -> &[HealReport] {
        let Some(a) = self.heal.as_deref() else { return &[] };
        let Some(name) = name else { return &a.reports };
        // Each heal's reports are contiguous (one heal applied after another).
        let start = a.reports.iter().position(|r| r.heal == name);
        let end = start.map(|s| s + a.reports[s..].iter().take_while(|r| r.heal == name).count());
        match (start, end) {
            (Some(s), Some(e)) => &a.reports[s..e],
            _ => &[],
        }
    }
}

#[cfg(test)]
mod tests {
    use solidcore_record::Vec3;
    use solidcraft_kernel::{box_solid, copy_faces, stitch, transform};

    use super::*;

    fn named(body: solidcraft_kernel::Body, name: &str) -> Shape {
        let count = body.face_count();
        Shape {
            name: name.into(),
            body,
            faces: (0..count).map(|i| Face { name: format!("f{i}"), exact: true, members: Vec::new(), kept_surface: None }).collect(),
            face_map: Vec::new(),
            cuts: Vec::new(),
            color: None,
        }
    }

    /// A box with its lid raised `gap`: five faces stitched, then the lid.
    fn gapped_box(gap: f64) -> solidcraft_kernel::Body {
        let b = box_solid(Vec3::ZERO, Vec3::new(10.0, 10.0, 10.0)).unwrap();
        let faces = [[5.0, 5.0, 0.0], [5.0, 5.0, 10.0], [0.0, 5.0, 5.0], [10.0, 5.0, 5.0], [5.0, 0.0, 5.0], [5.0, 10.0, 5.0]]
            .map(|p| copy_faces(&b, &[Vec3::new(p[0], p[1], p[2])]).unwrap());
        let open = stitch(&[&faces[0], &faces[2], &faces[3], &faces[4], &faces[5]], 0.0).unwrap();
        let lid = transform(&faces[1], Vec3::new(0.0, 0.0, gap), Vec3::ZERO, Vec3::Z, 0.0).unwrap();
        stitch(&[&open, &lid], 1e-6).unwrap()
    }

    fn heal(sew: Option<f64>, tolerance_defects: bool, merge: bool) -> Heal {
        Heal { name: "Clean".into(), bodies: Vec::new(), sew, tolerance_defects, merge, keep: Vec::new() }
    }

    #[test]
    fn sew_closes_a_gapped_box_and_carries_face_names() {
        let shape = named(gapped_box(0.04), "Box");
        assert!(shape.open_edges().unwrap() > 0, "the lid starts open");
        let (healed, report) = shape.healed(&heal(Some(0.05), false, false)).unwrap();
        assert!(report.changed, "{report:?}");
        let sew = &report.steps[0];
        assert_eq!(sew.step, "sew");
        assert_eq!(sew.open_edges_after, Some(0), "{sew:?}");
        assert!(sew.faces_after >= 6, "{sew:?}");
        // The glue keeps one edge of each pair, so the sewn box is the wall's box or the lid's
        // (10.04 high): either is closed and right.
        let volume = healed.measure().unwrap().volume;
        assert!((999.99..=1004.2).contains(&volume), "sewn box volume {volume}");
        assert_eq!(healed.faces().len(), healed.topology().unwrap().faces, "every face has a name");
    }

    #[test]
    fn sew_refuses_a_tolerance_above_one_millimetre() {
        let shape = named(gapped_box(0.04), "Box");
        assert!(shape.healed(&heal(Some(1.1), false, false)).is_err());
        assert!(shape.healed(&heal(Some(0.0), false, false)).is_err());
        assert!(shape.healed(&heal(None, false, false)).is_err(), "something must be asked for");
    }

    #[test]
    fn a_clean_body_reports_no_change_and_a_second_heal_changes_nothing() {
        let block = named(box_solid(Vec3::ZERO, Vec3::new(10.0, 20.0, 30.0)).unwrap(), "Block");
        let (_, report) = block.healed(&heal(None, true, false)).unwrap();
        assert!(!report.changed, "{report:?}");
        assert!(report.steps[0].why_not.is_some(), "{report:?}");

        let (once, first) = named(gapped_box(0.04), "Box").healed(&heal(Some(0.05), false, false)).unwrap();
        assert!(first.changed);
        let (_, again) = once.healed(&heal(Some(0.05), false, false)).unwrap();
        assert!(!again.changed, "sewing a closed body again changes nothing: {again:?}");
    }

    #[test]
    fn merge_on_a_plain_box_reports_nothing_to_merge() {
        let block = named(box_solid(Vec3::ZERO, Vec3::new(10.0, 10.0, 10.0)).unwrap(), "Block");
        let (_, report) = block.healed(&heal(None, false, true)).unwrap();
        let merge = report.steps.iter().find(|s| s.step == "merge").expect("the merge step is reported");
        assert!(!merge.changed && merge.error.is_none(), "{merge:?}");
        assert!(merge.why_not.is_some(), "{merge:?}");
    }
}
