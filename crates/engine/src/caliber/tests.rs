//! A made-up caliber (no customer's): every kind once, then what is refused.

use super::*;
use serde_json::json;

fn prov() -> Value {
    json!([{"source": "DOC-1", "date": "2026-11-20", "ref": "table 2, row 4"}])
}

fn rule(id: &str, extra: Value) -> Value {
    let mut r = json!({"id": id, "status": "approved", "authority": "customer", "since": "2026-11-20", "text": "规则全文", "provenance": prov()});
    r.as_object_mut().unwrap().extend(extra.as_object().unwrap().clone());
    r
}

pub(crate) fn sample() -> Value {
    json!({
        "schema": "fieldz.caliber/0.2",
        "meta": {
            "id": "example-v2", "version": "2026-12-01.1", "status": "approved", "customer": "Example Co", "scope": "boxes",
            "units": {"length": "mm", "force": "N", "stress": "MPa", "mass": "t", "time": "s"},
            "sources": {"DOC-1": {"kind": "customer_doc", "title": "modelling guide"}, "MSG-1": {"kind": "customer_msg", "title": "chat"}}
        },
        "params": {"gap_factor": rule("params.gap_factor", json!({"kind": "param", "value": 1.5}))},
        "geometry": {"midsurface": rule("geometry.midsurface", json!({"value": {"by_role": "midsurface"}}))},
        "roles": {
            "panel": rule("roles.panel", json!({"kind": "role", "value": {"role": "面板", "method": "composite", "match": {"contains": ["板"], "unless": ["螺钉"]}}})),
            "assembly": rule("roles.assembly", json!({"value": {"role": "装配节点", "method": "不建模", "match": {"suffix": ["组件"]}}}))
        },
        "materials": {
            "skin": rule("materials.skin", json!({"kind": "material.card", "value": {"E1": 18000.0, "E2": 18000.0, "nu12": 0.1, "G12": 3000.0, "G1Z": 1500.0, "G2Z": 1500.0, "rho": 2e-9}})),
            "steel": rule("materials.steel", json!({"kind": "material.card", "value": {"E": 200000.0, "nu": 0.3, "rho": 7.85e-9}})),
            "approved": rule("materials.approved", json!({"kind": "material.approved", "value": {"GFRP": {"cards": ["materials.skin"]}, "钢": {"cards": ["materials.steel"]}}}))
        },
        "sections": {
            "sandwich": rule("sections.sandwich", json!({"kind": "section.layup", "value": {
                "plies": [{"t_mm": 0.5, "card": "materials.skin"}, {"t_mm": 0.5, "card": "materials.skin", "theta_deg": 90}],
                "reference": "midplane", "orientation": "first_edge"
            }})),
            "rod": rule("sections.rod", json!({"kind": "section.beam", "value": {"shape": "ROD", "dims_mm": {"DIM1": 3.0}, "card": "materials.steel", "orientation": {"vector": [0, 0, 1]}}}))
        },
        "connections": {
            "lock_z": rule("connections.lock_z", json!({"kind": "connection.recipe", "value": {"per_case": true,
                "recipe": [{"element": "MPC", "from": {"project": "projects.BOX1.lock_ends.slot_ref"}, "to": {"project": "projects.BOX1.lock_ends.tongue"}, "dof": "3", "terms": {"form": "rigid_arm"}}]
            }})),
            "hinge": rule("connections.hinge", json!({"kind": "connection.recipe", "value": {"recipe": [{"element": "RBE2", "from": {"set": "hinge pins"}, "dof": "123456"}]}})),
            "hinge_release": rule("connections.hinge_release", json!({"kind": "connection.recipe", "status": "open", "question": "铰链梁端要不要释放转动？",
                "open_with": "customer", "while_open": "skip",
                "value": {"recipe": [{"element": "CBEAM", "from": {"project": "projects.BOX1.lock_ends.slot_ref"}, "to": {"project": "projects.BOX1.lock_ends.tongue"},
                    "section": "sections.rod", "material": "materials.steel", "release": {"pa": "6"}}]}}))
        },
        "loads": {
            "gravity": rule("loads.gravity", json!({"kind": "load.inertia", "value": {"accel_mm_s2": 9800.0, "direction": {"project": "projects.BOX1.cases.direction"},
                "factor": {"project": "projects.BOX1.cases.g"}, "case": {"project": "projects.BOX1.cases.case"}, "factor_in": "LOAD"}}))
        },
        "supports": {"feet": rule("supports.feet", json!({"kind": "support.spc", "value": {"dof": "123", "at": {"set": "feet"}}}))},
        "quality_gates": {
            "shape": rule("quality_gates.shape", json!({"kind": "gate.metric", "value": {"metrics": [{"metric": "jac", "op": ">=", "value": 0.6, "applies": "all"}]}})),
            "trias": rule("quality_gates.trias", json!({"kind": "gate.metric", "value": {"check": {"metric": "tria_count_per_plate", "op": "<=", "value": 6}}}))
        },
        "stop_and_ask": {
            "gap": rule("stop_and_ask.gap", json!({"kind": "ask", "value": {"blocking": true,
                "trigger": {"for": {"end": "projects.BOX1.lock_ends", "case": "steps"},
                    "measures": {
                        "delta": {"metric": "relative_displacement", "a": {"project": "projects.BOX1.lock_ends.tongue"}, "b": {"project": "projects.BOX1.lock_ends.slot_ref"}, "dof": 3},
                        "g": {"project": "projects.BOX1.lock_ends.gap_mm"},
                        "closing": {"expr": "(end.side == 'upper' and delta > 0) or (end.side == 'lower' and delta < 0)"}
                    },
                    "expr": "closing and abs(delta) >= params.gap_factor * g"},
                "question": "{工况} 中 {端} 滑移 {Δ} mm，超过间隙 {g} mm 的 {系数} 倍，是否加 Z 约束？",
                "answers": [{"value": "add_z", "label": "加 Z", "action": "apply_per_case:connections.lock_z"}, {"value": "keep", "label": "不加", "action": "skip"}]}}))
        },
        "deliverables": {
            "nastran": rule("deliverables.nastran", json!({"kind": "deliverable.nastran", "value": {"solver": "Nastran", "sol": 101, "hm_names": true}})),
            "hole_policy": rule("deliverables.hole_policy", json!({"status": "open", "question": "孔要不要保留？", "open_with": "customer",
                "while_open": "apply_default_and_disclose", "default": "fill below 6 mm"})),
            "old_units": rule("deliverables.old_units", json!({"status": "superseded", "superseded_by": "deliverables.nastran"}))
        },
        "projects": {"BOX1": {
            "lock_ends": rule("projects.BOX1.lock_ends", json!({"columns": ["end", "side", "tongue", "slot_ref", "gap_mm"], "rows": [["U1", "upper", 101, 201, 3.0], ["L1", "lower", 102, 202, 3.4]]})),
            "cases": {"columns": ["case", "direction", "g"], "rows": [["FWD", [1, 0, 0], 9.0]]}
        }},
        "history": [{"date": "2026-11-20", "source": "MSG-1", "ref": "msg 12", "keys": ["sections.sandwich", "stop_and_ask.gap"]}]
    })
}

#[test]
fn a_caliber_of_every_kind_loads() {
    let checked = validate(&sample()).unwrap_or_else(|p| panic!("{p:#?}"));
    let rules = &checked.rules;
    assert_eq!(rules.len(), 20);
    assert_eq!(rules["stop_and_ask.gap"], ("stop_and_ask".to_string(), "approved".to_string(), Some("ask".to_string())));
    assert_eq!(rules["roles.assembly"].2, None, "a text rule");
    assert_eq!(rules["deliverables.hole_policy"].1, "open");
    // the open rule's beam end release is noted, not refused: the rule is not applied while open
    assert_eq!(checked.warnings.len(), 1, "{:?}", checked.warnings);
    assert!(checked.warnings[0].starts_with("connections.hinge_release.value.recipe[0].release"), "{:?}", checked.warnings);
}

fn refused(edit: impl Fn(&mut Value)) -> Vec<String> {
    let mut doc = sample();
    edit(&mut doc);
    validate(&doc).expect_err("refused")
}

fn has(problems: &[String], path: &str, words: &str) {
    assert!(problems.iter().any(|p| p.starts_with(path) && p.contains(words)), "{path} / {words}: {problems:#?}");
}

#[test]
fn what_a_caliber_must_not_be_is_refused_with_its_path() {
    let p = refused(|d| d["schema"] = json!("fieldz.caliber/0.1"));
    has(&p, "schema", "fieldz.caliber/0.2");
    let p = refused(|d| d["extras"] = json!({}));
    has(&p, "extras", "unknown keys are refused");
    let p = refused(|d| d["sections"]["rod"]["value"]["colour"] = json!("red"));
    has(&p, "sections.rod.value.colour", "unknown fields are refused");
    let p = refused(|d| d["sections"]["rod"]["value"]["dims_mm"] = json!({"r": 3.0}));
    has(&p, "sections.rod.value.dims_mm.r", "unknown fields are refused");
    let p = refused(|d| d["params"]["gap_factor"]["provenance"][0]["source"] = json!("DOC-9"));
    has(&p, "params.gap_factor.provenance[0].source", "not in meta.sources");
    let p = refused(|d| d["params"]["gap_factor"]["id"] = json!("params.other"));
    has(&p, "params.gap_factor.id", "is not its path");
    let p = refused(|d| d["quality_gates"]["trias"]["value"]["check"]["metric"] = json!("tria_ratio"));
    has(&p, "quality_gates.trias.value.check.metric", "not a registered measure");
    let p = refused(|d| d["stop_and_ask"]["gap"]["value"]["trigger"]["expr"] = json!("closing and delta >= params.nope * g"));
    has(&p, "stop_and_ask.gap.value.trigger.expr", "params.nope");
    let p = refused(|d| d["stop_and_ask"]["gap"]["value"]["trigger"]["expr"] = json!("system('rm')"));
    has(&p, "stop_and_ask.gap.value.trigger.expr", "system");
    let p = refused(|d| d["stop_and_ask"]["gap"]["value"]["answers"][0]["action"] = json!("apply:connections.none"));
    has(&p, "stop_and_ask.gap.value.answers[0].action", "apply:connections.none");
    let p = refused(|d| d["connections"]["lock_z"]["value"]["recipe"][0]["to"] = json!({"project": "projects.BOX1.lock_ends.tongue_node"}));
    has(&p, "connections.lock_z.value.recipe[0].to.project", "names nothing");
    let p = refused(|d| d["connections"]["hinge"]["value"]["recipe"][0]["from"] = json!("hinge pins"));
    has(&p, "connections.hinge.value.recipe[0].from", "not an object");
    let p = refused(|d| d["connections"]["lock_z"]["value"]["recipe"][0]["terms"] = json!({"form": "spring"}));
    has(&p, "connections.lock_z.value.recipe[0].terms", "rigid_arm");
    // an approved rule with what the engine does not do yet is refused
    let p = refused(|d| d["connections"]["hinge_release"]["status"] = json!("approved"));
    has(&p, "connections.hinge_release.value.recipe[0].release", "not implemented");
    let p = refused(|d| d["sections"]["sandwich"]["value"]["plies"][0]["card"] = json!("materials.glass"));
    has(&p, "sections.sandwich.value.plies[0].card", "not a material.card rule");
    let p = refused(|d| {
        d["materials"]["skin"]["value"].as_object_mut().unwrap().remove("G1Z");
    });
    has(&p, "materials.skin.value.G1Z", "missing");
    let p = refused(|d| {
        d["deliverables"]["hole_policy"].as_object_mut().unwrap().remove("default");
    });
    has(&p, "deliverables.hole_policy.default", "missing");
    let p = refused(|d| d["loads"]["gravity"]["value"]["colour"] = json!("red"));
    has(&p, "loads.gravity.value.colour", "unknown fields are refused");
    let p = refused(|d| d["projects"]["BOX1"]["cases"]["rows"][0] = json!(["FWD", [1, 0, 0]]));
    has(&p, "projects.BOX1.cases.rows[0]", "row of 3 values");
    let p = refused(|d| d["deliverables"]["old_units"]["superseded_by"] = json!("deliverables.gone"));
    has(&p, "deliverables.old_units.superseded_by", "is not a rule");
    // every problem at once
    let p = refused(|d| {
        d["extras"] = json!(1);
        d["sections"]["rod"]["value"]["colour"] = json!("red");
    });
    assert_eq!(p.len(), 2, "{p:#?}");
}

#[test]
fn a_zip_and_a_plain_file_read_alike() {
    let json = serde_json::to_vec(&sample()).unwrap();
    let mut out = zip::ZipWriter::new(std::io::Cursor::new(Vec::new()));
    let options = zip::write::SimpleFileOptions::default();
    out.start_file("caliber.json", options).unwrap();
    std::io::Write::write_all(&mut out, &json).unwrap();
    out.start_file("SKILL.md", options).unwrap();
    std::io::Write::write_all(&mut out, "# 套用说明".as_bytes()).unwrap();
    let zipped = out.finish().unwrap().into_inner();
    let (a, sha_a, skill) = read(&zipped).unwrap();
    let (b, sha_b, none) = read(&json).unwrap();
    assert_eq!((a, sha_a, skill.as_deref()), (b, sha_b, Some("# 套用说明")));
    assert!(none.is_none());
}
