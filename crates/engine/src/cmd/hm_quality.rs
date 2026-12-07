//! `mesh.quality` and `mesh.quality.mark` with `"profile": "hm-4.9"`: the shell mesh counted as
//! acceptance checks count it (fieldcraft_mesh::quality::hm_report): the eleven thresholds,
//! first-time pass, and the normal-consistency and coincident-node gates. Like every mesher
//! command these run in the geometry's millimetres (crate::units::frame), so the profile's
//! lengths are put in them.

use std::collections::BTreeMap;

use fieldcraft_mesh::quality::{PartElement, QualityProfile, ShellElement, hm_report, structured, structured_report};
use fieldcraft_model::{ElementKind, SectionKind};
use serde_json::{Value, json};

use crate::{EngineError, Result, Session};

/// Most flips and node pairs a reply lists.
const SAMPLE: usize = 20;

/// The profile a `profile` parameter names.
pub(super) fn profile(name: &str) -> Result<QualityProfile> {
    match name {
        "hm-4.9" => Ok(QualityProfile::hm_4_9()),
        other => Err(EngineError::invalid(
            "profile",
            format!("`{}` is not a quality profile; known: hm-4.9, mesh-6.8 (mesh.quality only)", other.chars().take(32).collect::<String>()),
        )),
    }
}

/// The tri3 and quad4 elements of the selection (all when none), and how many others it holds.
fn shells(s: &Session, selection: Option<&[u32]>) -> Result<(Vec<ShellElement>, usize)> {
    let m = &s.model;
    let labels: Vec<u32> = match selection {
        Some(l) => l.to_vec(),
        None => m.elements().keys().copied().collect(),
    };
    let (mut out, mut skipped) = (Vec::with_capacity(labels.len()), 0usize);
    for l in labels {
        let e = m.element(l).ok_or_else(|| EngineError::invalid("elements", format!("element {l} is not in the mesh")))?;
        if !matches!(e.kind, ElementKind::Tri3 | ElementKind::Quad4) {
            skipped += 1;
            continue;
        }
        let xyz = e
            .nodes
            .iter()
            .map(|n| m.node(*n).map(|n| n.xyz))
            .collect::<Option<Vec<_>>>()
            .ok_or_else(|| EngineError::Params(format!("element {l} names a missing node")))?;
        out.push(ShellElement { label: l, nodes: e.nodes.clone(), xyz });
    }
    Ok((out, skipped))
}

/// The tri3 and quad4 elements of the selection with their part, and the part names (0: in no
/// shell section). A part is a shell section; sections that differ only in their offset are one
/// part (a Nastran property whose elements carry several ZOFFS is read as one section per offset),
/// named after the first.
fn parts(s: &Session, selection: Option<&[u32]>) -> Result<(Vec<PartElement>, Vec<String>, usize)> {
    let m = &s.model;
    let mut part: BTreeMap<u32, u32> = BTreeMap::new();
    let mut names = vec![String::new()];
    let mut by_key: BTreeMap<String, u32> = BTreeMap::new();
    for (name, section) in m.sections() {
        let mut kind = section.kind.clone();
        match &mut kind {
            SectionKind::Shell { offset, .. } | SectionKind::Composite { offset, .. } => *offset = 0.0,
            _ => continue,
        }
        let Some(set) = m.set(&section.set) else { continue };
        let key = serde_json::to_string(&(&section.material, &kind, &section.formulation)).unwrap_or_else(|_| name.clone());
        let id = *by_key.entry(key).or_insert_with(|| {
            names.push(name.clone());
            (names.len() - 1) as u32
        });
        for e in &set.elements {
            part.entry(*e).or_insert(id);
        }
    }
    let (shells, skipped) = shells(s, selection)?;
    let elements = shells
        .into_iter()
        .map(|e| PartElement { label: e.label, pid: part.get(&e.label).copied().unwrap_or(0), nodes: e.nodes, xyz: e.xyz })
        .collect();
    Ok((elements, names, skipped))
}

/// `mesh.quality` with `"profile": "mesh-6.8"`: the structured-shell checks of the training
/// manual's §6.8 (fieldcraft_mesh::quality::structured).
fn structured(s: &Session, selection: Option<&[u32]>) -> Result<Value> {
    let (elements, names, skipped) = parts(s, selection)?;
    let metre = crate::units::to_geometry_length(1.0);
    let r = structured_report(&elements, metre);
    let mm = metre * 1e-3; // unit-factors: a millimetre in the geometry's length
    let t = &r.totals;
    let ratio = |x: Option<f64>| x.map_or(Value::Null, |v| json!(v));
    let failing: Vec<&structured::Unit> = r.units.iter().filter(|u| !u.passes()).collect();
    let unit_json = |u: &structured::Unit| {
        json!({
            "part": names.get(u.pid as usize).cloned().unwrap_or_default(),
            "first_element": u.first,
            "elements": u.elements,
            "holes": u.holes,
            "interior": u.interior,
            "irregular": u.irregular,
            "ring": [u.ring_irregular, u.ring_interior],
            "transition": [u.transition_irregular, u.transition_interior],
            "counted": [u.gated_irregular(), u.gated_interior()],
            "ratio": ratio(u.ratio()),
            "judged": if u.gated_interior() >= 100 { "ratio" } else { "count" },
            "pass": u.passes(),
        })
    };
    let hole_json = |h: &structured::Hole| {
        json!({
            "part": names.get(h.pid as usize).cloned().unwrap_or_default(),
            "diameter": h.diameter / mm,
            "nodes": h.nodes,
            "tier": h.tier,
            "rings": h.rings,
            "even": h.even,
            "segment_ratio": if h.segment_ratio.is_finite() { json!(h.segment_ratio) } else { Value::Null },
            "washer": h.washer.as_ref().map(|w| json!({"rings": w.rings, "outer_diameter": w.outer_diameter / mm, "pass": w.passes(h.diameter)})),
        })
    };
    let bad_holes: Vec<&structured::Hole> = r
        .holes
        .iter()
        .filter(|h| !h.even || !(h.segment_ratio <= structured::SEGMENT_RATIO_LIMIT) || h.washer.as_ref().is_some_and(|w| !w.passes(h.diameter)))
        .collect();
    Ok(json!({
        "profile": structured::PROFILE,
        "summary": format!(
            "{} quads, {} trias in {} part regions ({} fail): irregular interior nodes {}/{} counted ({}), {} on hole rings, {} in transitions; {} back-to-back tria pairs, {} trias on a plate edge, {} irregular nodes on curved transitions; {} holes ({} odd rims, {} rims with segments beyond {}, {}/{} washers in place): {}",
            r.quads, r.trias, r.units.len(), failing.len(),
            t.gated_irregular(), t.gated_interior(),
            t.ratio().map_or("n/a".to_string(), |v| format!("{:.2} %", 100.0 * v)),
            t.ring_irregular, t.transition_irregular,
            r.tria_pairs.len(), r.trias_on_edge.len(), r.curved_irregular.len(),
            r.holes.len(), r.holes_odd, r.holes_segment_ratio, structured::SEGMENT_RATIO_LIMIT, r.washers_ok, r.washers_checked,
            if r.passes() { "pass" } else { "fail" }
        ),
        "quads": r.quads,
        "trias": r.trias,
        "skipped": skipped,
        "tria_adjacent_pairs": {"count": r.tria_pairs.len(), "sample": r.tria_pairs.iter().take(SAMPLE).map(|p| [p.0, p.1]).collect::<Vec<_>>()},
        "tria_on_plate_edge": {"count": r.trias_on_edge.len(), "sample": r.trias_on_edge.iter().take(SAMPLE).collect::<Vec<_>>()},
        "curved_transition_nodes": {"count": r.curved_irregular.len(), "sample": r.curved_irregular.iter().take(SAMPLE).collect::<Vec<_>>()},
        "irregular_interior_node_ratio": {
            "all": [t.irregular, t.interior],
            "ring": [t.ring_irregular, t.ring_interior],
            "transition": [t.transition_irregular, t.transition_interior],
            "counted": [t.gated_irregular(), t.gated_interior()],
            "ratio": ratio(t.ratio()),
            "ratio_all": ratio((t.interior > 0).then(|| t.irregular as f64 / t.interior as f64)),
            "limit": 0.02,
            "units": r.units.len(),
            "units_failing": failing.len(),
            "worst": r.units.iter().take(SAMPLE).map(unit_json).collect::<Vec<_>>(),
        },
        "holes": {
            "count": r.holes.len(),
            "small": r.holes.iter().filter(|h| h.tier == "small").count(),
            "washer": r.holes.iter().filter(|h| h.tier == "washer").count(),
            "opening": r.holes.iter().filter(|h| h.tier == "opening").count(),
            "odd": r.holes_odd,
            "not_multiple_of_4": r.holes_not_mult4,
            "segment_ratio_over": r.holes_segment_ratio,
            "segment_ratio_limit": structured::SEGMENT_RATIO_LIMIT,
            "with_tria_on_rim": r.holes_with_tria,
            "washers": {"checked": r.washers_checked, "pass": r.washers_ok},
            "failing": bad_holes.iter().take(SAMPLE).map(|h| hole_json(h)).collect::<Vec<_>>(),
        },
        "pass": r.passes(),
    }))
}

pub(super) fn report(s: &Session, name: &str, selection: Option<&[u32]>) -> Result<Value> {
    if name == structured::PROFILE {
        return structured(s, selection);
    }
    let profile = profile(name)?;
    let (elements, skipped) = shells(s, selection)?;
    let r = hm_report(&profile, &elements, crate::units::to_geometry_length(1.0));
    let total = r.quads + r.trias;
    let failing = r.failing.len();
    let rate = if total > 0 { (total - failing) as f64 / total as f64 } else { 1.0 };
    let tiers: serde_json::Map<String, Value> = r.tiers().into_iter().map(|(k, n)| (k.to_string(), json!(n))).collect();
    let (slivers, false_connections) = r.band();
    let pass = r.gates_pass();
    Ok(json!({
        "profile": profile.name,
        "summary": format!(
            "{} quads, {} trias: {failing} fail first time ({:.2} % pass); {} flipped normals, {} node pairs within 0.1 millimetre, {false_connections} false connections: gates {}",
            r.quads, r.trias, 100.0 * rate, r.flips.len(), r.tiers()[0].1, if pass { "pass" } else { "fail" }
        ),
        "quads": r.quads,
        "trias": r.trias,
        "skipped": skipped,
        "thresholds": r.thresholds.iter().map(|t| json!({"key": t.key, "label": t.label, "limit": t.limit, "minimum": t.minimum, "failing": t.failing, "total": t.total})).collect::<Vec<_>>(),
        "first_pass": {"failing": failing, "total": total, "rate": rate},
        "gates": {
            "normal_consistency": {
                "violations": r.flips.len(),
                "sample": r.flips.iter().take(SAMPLE).map(|f| json!({"elements": [f.elements.0, f.elements.1], "angle": f.angle})).collect::<Vec<_>>(),
            },
            "shared_nodes": {
                "tiers": tiers,
                "band_1mm": {"same_element_sliver": slivers, "false_connection": false_connections},
                "pairs": r.pairs.len(),
                "sample": r.pairs.iter().take(SAMPLE).map(|p| json!({"nodes": [p.nodes.0, p.nodes.1], "distance": p.distance, "same_element": p.same_element, "elements": p.elements.iter().take(8).collect::<Vec<_>>()})).collect::<Vec<_>>(),
            },
            "pass": pass,
        },
    }))
}

/// The elements failing the profile first time, with the thresholds each fails (label order).
pub(super) fn failing(s: &Session, name: &str, selection: Option<&[u32]>) -> Result<(usize, Vec<(u32, Vec<&'static str>)>)> {
    let profile = profile(name)?;
    let (elements, _) = shells(s, selection)?;
    let r = hm_report(&profile, &elements, crate::units::to_geometry_length(1.0));
    Ok((elements.len(), r.failing.into_iter().collect()))
}

#[cfg(test)]
mod tests {
    use crate::Session;
    use serde_json::json;

    /// Two quad4 squares of 10 mm in a row, the second flipped, and a third square whose
    /// corner sits 0.05 mm from the second's (unmerged); one tri3 with a 10° corner.
    fn mesh(s: &mut Session) {
        s.execute("model.units", &json!({"system": "mm-t-s-N-MPa"})).unwrap();
        let nodes = [
            (1, [0.0, 0.0]),
            (2, [10.0, 0.0]),
            (3, [10.0, 10.0]),
            (4, [0.0, 10.0]),
            (5, [20.0, 0.0]),
            (6, [20.0, 10.0]),
            (7, [20.05, 10.0]),
            (8, [30.0, 10.0]),
            (9, [30.0, 20.0]),
            (10, [20.0, 20.0]),
        ];
        let a = 10f64.to_radians();
        let tri = [(11, [50.0, 0.0]), (12, [60.0, 0.0]), (13, [50.0 + 10.0 * a.cos(), 10.0 * a.sin()])];
        for (l, [x, y]) in nodes.into_iter().chain(tri) {
            s.execute("mesh.node.add", &json!({"label": l, "xyz": [x, y, 0.0]})).unwrap();
        }
        for (l, kind, n) in
            [(1, "quad4", vec![1, 2, 3, 4]), (2, "quad4", vec![2, 3, 6, 5]), (3, "quad4", vec![7, 8, 9, 10]), (4, "tri3", vec![11, 12, 13])]
        {
            s.execute("mesh.element.add", &json!({"label": l, "kind": kind, "nodes": n})).unwrap();
        }
    }

    #[test]
    fn the_hm_profile_counts_thresholds_and_gates_and_marks_the_failures() {
        let mut s = Session::default();
        mesh(&mut s);
        let r = s.execute("mesh.quality", &json!({"profile": "hm-4.9"})).unwrap();
        assert_eq!((r["quads"].as_u64(), r["trias"].as_u64()), (Some(3), Some(1)), "{r}");
        let rows = r["thresholds"].as_array().unwrap();
        assert_eq!(rows.len(), 11);
        let row = |k: &str| rows.iter().find(|t| t["key"] == k).unwrap().clone();
        assert_eq!((row("tminangle")["failing"].as_u64(), row("tminangle")["total"].as_u64()), (Some(1), Some(1)));
        // Lengths in the display units (millimetres here), whatever the frame.
        assert!((row("minlength")["limit"].as_f64().unwrap() - 7.5).abs() < 1e-9, "{r}");
        assert_eq!(r["first_pass"]["failing"], 1);
        assert_eq!(r["gates"]["normal_consistency"]["violations"], 1);
        assert_eq!(r["gates"]["shared_nodes"]["tiers"]["le_0.1mm"], 1);
        assert_eq!(r["gates"]["shared_nodes"]["band_1mm"]["false_connection"], 1);
        assert!((r["gates"]["shared_nodes"]["sample"][0]["distance"].as_f64().unwrap() - 0.05).abs() < 1e-9, "{r}");
        // In metres the same mesh counts the same and reports metres.
        s.execute("model.units", &json!({"system": "m-kg-s-N-Pa"})).unwrap();
        let si = s.execute("mesh.quality", &json!({"profile": "hm-4.9"})).unwrap();
        assert_eq!(si["gates"]["shared_nodes"]["tiers"], r["gates"]["shared_nodes"]["tiers"]);
        assert!((si["thresholds"][9]["limit"].as_f64().unwrap() - 0.0075).abs() < 1e-12, "{si}");
        assert_eq!(r["gates"]["pass"], false);
        let mark = s.execute("mesh.quality.mark", &json!({"profile": "hm-4.9"})).unwrap();
        assert_eq!(mark["marked"], 1, "{mark}");
        assert_eq!(mark["elements"][0]["label"], 4);
        assert_eq!(mark["elements"][0]["failed"], json!(["tminangle"]));
        assert_eq!(s.model.set("quality_marked").map(|set| set.elements.clone()), Some(vec![4]));
        assert!(s.execute("mesh.quality", &json!({"profile": "nope"})).unwrap_err().to_string().contains("hm-4.9"));
        assert!(s.execute("mesh.quality.mark", &json!({"profile": "hm-4.9", "limits": {"aspect_ratio": 3}})).is_err());
    }
}
