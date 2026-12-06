//! `geometry.heal`: clean a design body's B-rep (sew gaps, collapse tolerance-scale defects,
//! merge faces) as a recipe the model keeps and replays on every rebuild.

use serde::Deserialize;
use serde_json::{Value, json};

use fieldcraft_geometry::check::{self, CheckOptions, Kind};
use fieldcraft_geometry::Shape;

use crate::requirement::Requirement;
use crate::{CommandKind, CommandSpec, EngineError, Result, Session};

use super::opt;

pub const HEAL: CommandSpec = CommandSpec {
    id: "geometry.heal",
    label: "Heal Geometry",
    params: r#"{"name": "Clean", "bodies"?: ["Base"], "sew"?: 0.05, "tolerance_defects"?: true, "merge"?: true, "keep"?: [{"body": "Base", "at": [20, 0, 5], "tolerance"?: 0.1}], "size"?: 5} — cleans the named bodies of the open design (every body when empty) in three steps, in order: `sew` closes gaps between the body's own faces narrower than the tolerance (a length, at most 1 mm); `tolerance_defects` squeezes edges shorter than their own tolerance into a vertex and removes the sliver faces between coincident edges (no tolerance grows); `merge` merges faces on one surface across the edges between them, keeping the edges `keep` names by a point near each (the pick tolerance defaults to a thousandth of the body's diagonal); the pinned modelling kernel build reports no face-merge entry point yet, so this step reports `why_not` and changes nothing. The B-rep itself changes: the bodies lose their meshes (`replaced`), sets on faces that are gone are `stale_sets`, and faces merged into another are listed in `absorbed`. Replies per body the before and after face/edge/vertex counts, open edges and the defect counts of `geometry.check` against `size`, and each step's outcome; a step that fails on a body leaves that body at the previous step's result and is listed in `failed`. The heal is kept in the model by name and applied again whenever the design is opened or its partitions change; the same name again replaces it (nothing changed: the heal is not kept). One undo step; geometry.heal.delete removes it"#,
    form: Some(super::forms::HEAL),
    kind: CommandKind::Model,
    requires: &[Requirement::Design],
    run: heal,
};

pub const HEAL_DELETE: CommandSpec = CommandSpec {
    id: "geometry.heal.delete",
    label: "Delete Heal",
    params: r#"{"name": "Clean"} — removes a heal: the design is rebuilt from its original bodies (the heal's recipe is dropped), the bodies it cleaned lose their meshes (`replaced`)"#,
    form: Some(super::forms::HEAL_DELETE),
    kind: CommandKind::Model,
    requires: &[Requirement::Heal],
    run: delete,
};

/// One keep edge as the command takes it (mm).
#[derive(Debug, Deserialize)]
#[serde(deny_unknown_fields)]
struct KeepParam {
    body: String,
    at: [f64; 3],
    #[serde(default)]
    tolerance: Option<f64>,
}

fn heal(s: &mut Session, p: &Value) -> Result<Value> {
    let name = super::name(p)?.to_string();
    let bodies: Vec<String> = opt(p, "bodies")?.unwrap_or_default();
    if bodies.len() > fieldcraft_model::virtual_faces::MAX_HEAL_BODIES {
        return Err(EngineError::invalid("bodies", format!("at most {} bodies", fieldcraft_model::virtual_faces::MAX_HEAL_BODIES)));
    }
    let sew = match p.get("sew") {
        None | Some(Value::Null) => None,
        Some(v) => Some(v.as_f64().ok_or_else(|| EngineError::invalid("sew", "must be a length"))?),
    };
    if let Some(sew) = sew
        && !(sew.is_finite() && sew > 0.0 && sew <= fieldcraft_geometry::heal::MAX_SEW)
    {
        return Err(EngineError::invalid("sew", format!("must be above 0 and at most {} mm", fieldcraft_geometry::heal::MAX_SEW)));
    }
    let tolerance_defects = flag(p, "tolerance_defects", true)?;
    let merge = flag(p, "merge", true)?;
    if sew.is_none() && !tolerance_defects && !merge {
        return Err(EngineError::invalid("sew", "choose sew, tolerance_defects or merge"));
    }
    let keep: Vec<KeepParam> = match p.get("keep") {
        None | Some(Value::Null) => Vec::new(),
        Some(v) => serde_json::from_value(v.clone()).map_err(|e| EngineError::invalid("keep", format!("is not valid: {e}")))?,
    };
    if keep.len() > fieldcraft_geometry::heal::MAX_KEEP {
        return Err(EngineError::invalid("keep", format!("at most {} keep edges", fieldcraft_geometry::heal::MAX_KEEP)));
    }
    let size = match p.get("size") {
        None | Some(Value::Null) => None,
        Some(v) => Some(v.as_f64().filter(|x| x.is_finite() && *x > 0.0).ok_or_else(|| EngineError::invalid("size", "must be a positive length"))?),
    };
    let design = s.design.as_deref().ok_or_else(|| EngineError::Params("open a design first".into()))?;
    for b in &bodies {
        if !design.bodies.iter().any(|x| &x.name == b) {
            return Err(EngineError::Params(format!("no body `{b}` in the open design")));
        }
    }
    let cleaned: Vec<String> = if bodies.is_empty() { design.bodies.iter().map(|b| b.name.clone()).collect() } else { bodies.clone() };
    if cleaned.is_empty() {
        return Err(EngineError::Params("the design has no bodies to heal".into()));
    }
    for k in &keep {
        if !cleaned.contains(&k.body) {
            return Err(EngineError::invalid("keep", format!("`{}` is not a body this heal cleans", k.body)));
        }
    }
    let size = match size {
        Some(size) => size,
        None => {
            let mut smallest = f64::INFINITY;
            for b in design.bodies.iter().filter(|b| cleaned.contains(&b.name)) {
                smallest = smallest.min(b.size()?);
            }
            smallest / 20.0
        }
    };
    let before: Vec<Shape> = design.bodies.iter().filter(|b| cleaned.contains(&b.name)).cloned().collect();
    let prior = s.model.heal(&name).cloned();
    s.model.set_heal(fieldcraft_model::Heal {
        name: name.clone(),
        bodies: bodies.clone(),
        sew,
        tolerance_defects,
        merge,
        keep: keep
            .iter()
            .map(|k| fieldcraft_model::HealKeep { body: k.body.clone(), at: k.at, tolerance: k.tolerance })
            .collect(),
    })?;
    fieldcraft_model::progress::stage("Healing geometry", Some(cleaned.len() as f64), "bodies");
    fieldcraft_model::progress::check()?;
    let mut cleared = super::datum::recut(s)?;
    let design = s.design.as_deref().ok_or_else(|| EngineError::Params("open a design first".into()))?;
    let reports: Vec<fieldcraft_geometry::HealReport> = design.heal_reports(Some(&name)).to_vec();
    let changed: Vec<String> = reports.iter().filter(|r| r.changed).map(|r| r.body.clone()).collect();
    let heal_error = design.errors.iter().find(|e| e.feature == format!("heal {name}")).map(|e| e.message.clone());
    let failed: Vec<Value> = reports
        .iter()
        .filter_map(|r| r.error.as_ref().map(|why| json!({"body": r.body, "why": why})))
        .collect();
    if changed.is_empty() {
        // Nothing to heal: the recipe is not kept (an earlier one of this name comes back).
        match prior {
            Some(h) => s.model.set_heal(h)?,
            None => {
                s.model.remove_heal(&name)?;
            }
        }
        super::datum::recut(s)?;
        if let Some(message) = heal_error {
            return Err(EngineError::Params(format!("heal `{name}`: {message}")));
        }
        let unchanged: Vec<String> = reports.iter().map(|r| r.body.clone()).collect();
        let steps: Vec<Value> = reports.iter().flat_map(|r| step_json(r)).collect();
        return Ok(json!({"name": name, "changed": [], "unchanged": unchanged, "steps": steps, "summary": "nothing to heal"}));
    }
    cleared.extend(super::replace::clear(&mut s.model, changed.iter().map(String::as_str)));
    let design = s.design.as_deref().ok_or_else(|| EngineError::Params("open a design first".into()))?;
    let stale = super::names::stale_uses(&s.model, design);
    let stale_sets: Vec<Value> = stale.iter().filter(|u| u.owner.starts_with("set ")).map(|u| u.json()).collect();
    let stale_other: Vec<Value> = stale.iter().filter(|u| !u.owner.starts_with("set ")).map(|u| u.json()).collect();
    let after: Vec<Shape> = design.bodies.iter().filter(|b| cleaned.contains(&b.name)).cloned().collect();
    let per_body: Vec<Value> = cleaned
        .iter()
        .map(|b| {
            let old = before.iter().find(|x| &x.name == b).map(|x| counts(x, size));
            let new = after.iter().find(|x| &x.name == b).map(|x| counts(x, size));
            json!({"body": b, "before": old, "after": new})
        })
        .collect();
    let absorbed: Vec<Value> = reports
        .iter()
        .flat_map(|r| {
            r.steps.iter().flat_map(move |st| {
                st.absorbed.iter().map(move |(old, into)| json!({"body": r.body, "face": old, "into": into}))
            })
        })
        .take(1000)
        .collect();
    let totals = |shapes: &[Shape]| {
        let mut t = json!({"faces": 0, "edges": 0, "vertices": 0, "open_edges": 0, "short_edge": 0, "small_face": 0, "sliver_face": 0, "near_faces": 0});
        for shape in shapes {
            let c = counts(shape, size);
            for k in ["faces", "edges", "vertices", "open_edges", "short_edge", "small_face", "sliver_face", "near_faces"] {
                if let (Some(a), Some(b)) = (t.get_mut(k).and_then(|v| v.as_u64()), c.get(k).and_then(|v| v.as_u64())) {
                    t[k] = json!(a + b);
                }
            }
        }
        t
    };
    let reply = json!({
        "name": name,
        "bodies": cleaned,
        "changed": changed,
        "unchanged": reports.iter().filter(|r| !r.changed).map(|r| r.body.clone()).collect::<Vec<_>>(),
        "failed": failed,
        "steps": reports.iter().flat_map(|r| step_json(r)).collect::<Vec<_>>(),
        "before": totals(&before),
        "after": totals(&after),
        "per_body": per_body,
        "absorbed": absorbed,
        "stale_sets": stale_sets,
        "stale": stale_other,
        "size": size,
    });
    Ok(cleared.report_if_any(s, reply))
}

/// A body's counts for the before/after report: topology, open edges and the four defect kinds.
fn counts(shape: &Shape, size: f64) -> Value {
    let mut out = json!({"body": shape.name});
    match shape.topology() {
        Ok(t) => {
            out["faces"] = json!(t.faces);
            out["edges"] = json!(t.edges);
            out["vertices"] = json!(t.vertices);
        }
        Err(e) => out["topology_error"] = json!(e.to_string()),
    }
    match shape.open_edges() {
        Ok(n) => out["open_edges"] = json!(n),
        Err(e) => out["open_edges_error"] = json!(e.to_string()),
    }
    match check::check(&[shape], &CheckOptions::new(size)) {
        Ok(findings) => {
            for kind in Kind::ALL {
                let n = findings.iter().filter(|f| f.kind == kind).count();
                out[kind.name()] = json!(n);
            }
        }
        Err(e) => out["check_error"] = json!(e.to_string()),
    }
    out
}

fn flag(p: &Value, key: &str, default: bool) -> Result<bool> {
    match p.get(key) {
        None | Some(Value::Null) => Ok(default),
        Some(v) => v.as_bool().ok_or_else(|| EngineError::invalid(key, "must be true or false")),
    }
}

fn step_json(r: &fieldcraft_geometry::HealReport) -> Vec<Value> {
    r.steps
        .iter()
        .map(|s| {
            let mut v = json!({
                "body": r.body,
                "step": s.step,
                "changed": s.changed,
                "faces_before": s.faces_before,
                "faces_after": s.faces_after,
                "edges_before": s.edges_before,
                "edges_after": s.edges_after,
                "vertices_before": s.vertices_before,
                "vertices_after": s.vertices_after,
                "open_edges_before": s.open_edges_before,
                "open_edges_after": s.open_edges_after,
            });
            for (k, n) in [("squeezed_edges", s.squeezed_edges), ("re_ended_edges", s.re_ended_edges), ("collapsed_faces", s.collapsed_faces), ("cut_pieces", s.cut_pieces)] {
                if n > 0 {
                    v[k] = json!(n);
                }
            }
            if s.largest_bound > 0.0 {
                v["largest_bound"] = json!(s.largest_bound);
            }
            if !s.refused.is_empty() {
                v["refused"] = json!(s.refused);
            }
            if let Some(why) = &s.error {
                v["error"] = json!(why);
            }
            if let Some(why) = &s.why_not {
                v["why_not"] = json!(why);
            }
            if !s.absorbed.is_empty() {
                v["absorbed"] = json!(s.absorbed);
            }
            if !s.generated.is_empty() {
                v["generated"] = json!(s.generated);
            }
            v
        })
        .collect()
}

fn delete(s: &mut Session, p: &Value) -> Result<Value> {
    let name = super::name(p)?.to_string();
    let removed = s.model.remove_heal(&name)?;
    let bodies: Vec<String> = if removed.bodies.is_empty() {
        s.design.as_deref().map(|d| d.bodies.iter().map(|b| b.name.clone()).collect()).unwrap_or_default()
    } else {
        removed.bodies.clone()
    };
    let mut cleared = super::datum::recut(s)?;
    cleared.extend(super::replace::clear(&mut s.model, bodies.iter().map(String::as_str)));
    Ok(cleared.report_if_any(s, json!({"name": name, "deleted": true, "restored": s.design.as_deref().map_or(0, |d| d.bodies.len())})))
}

#[cfg(test)]
mod tests {
    use std::sync::Arc;

    use fieldcraft_geometry::open_design;
    use fieldcraft_geometry::sample::{Plate, plate_design};
    use serde_json::json;

    use crate::Session;

    fn plate_session() -> Session {
        let design = open_design(&plate_design(&Plate::default()).unwrap()).unwrap();
        Session { design: Some(Arc::new(design)), ..Session::default() }
    }

    #[test]
    fn heal_needs_an_open_design_and_rejects_bad_parameters() {
        let mut s = Session::default();
        let journal = s.journal.len();
        assert!(s.execute("geometry.heal", &json!({"name": "Clean", "sew": 0.05})).is_err(), "no design");
        assert_eq!(s.journal.len(), journal);

        let mut s = plate_session();
        let journal = s.journal.len();
        for p in [
            json!({"name": "Clean", "sew": 0.0}),
            json!({"name": "Clean", "sew": -1.0}),
            json!({"name": "Clean", "sew": 1.1}),
            json!({"name": "Clean", "sew": "x"}),
            json!({"name": "Clean", "bodies": ["Nope"], "sew": 0.05}),
            json!({"name": "Clean", "sew": null, "tolerance_defects": false, "merge": false}),
            json!({"name": "Clean", "tolerance_defects": "yes"}),
            json!({"name": "Clean", "tolerance_defects": true, "size": 0.0}),
            json!({"name": "Clean", "tolerance_defects": true, "keep": [{"body": "Nope", "at": [0, 0, 0]}]}),
            json!({"name": "Clean", "tolerance_defects": true, "keep": [{"body": "Body1", "at": [0, 0]}]}),
        ] {
            assert!(s.execute("geometry.heal", &p).is_err(), "{p}");
        }
        assert_eq!(s.journal.len(), journal, "refusals change nothing");
        assert!(s.model.heals().is_empty());
    }

    #[test]
    fn a_clean_design_reports_nothing_to_heal_and_stores_no_heal() {
        let mut s = plate_session();
        let r = s.execute("geometry.heal", &json!({"name": "Clean", "tolerance_defects": true, "merge": false})).unwrap();
        assert_eq!(r["changed"], json!([]), "{r}");
        assert!(s.model.heals().is_empty(), "a no-op heal is not kept");
    }

    #[test]
    fn heal_delete_needs_a_heal() {
        let mut s = plate_session();
        assert!(s.execute("geometry.heal.delete", &json!({"name": "Clean"})).is_err());
        assert!(s.model.heals().is_empty());
    }
}