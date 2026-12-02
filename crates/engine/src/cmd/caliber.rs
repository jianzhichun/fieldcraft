//! A customer's modelling caliber: load the approved version the host handed over, checked
//! against its schema ([`crate::caliber`]), and list the measures a caliber may name.

use std::sync::Arc;

use fieldcraft_io::roots::Access;
use serde_json::{Value, json};

use crate::caliber;
use crate::{CommandKind, CommandSpec, EngineError, Result, Session};

/// Largest caliber file read.
const MAX_BYTES: u64 = 16 * 1024 * 1024;
/// Problems shown in a refusal; the count says how many there were.
const SHOWN: usize = 60;

pub const LOAD: CommandSpec = CommandSpec {
    id: "caliber.load",
    label: "Load Caliber",
    params: r#"{"path": "caliber.zip|caliber.json"} — reads a customer's modelling caliber (fieldz.caliber/0.2: a zip of caliber.json and SKILL.md, or caliber.json alone) and checks it against its schema: unknown sections and fields, every rule's status, authority, date and sources, open rules' questions, each machine rule's data by its kind, selectors (set, project, role), registered measures (caliber.metrics) and the stop-and-ask triggers' expressions; any problem refuses the whole caliber, every problem listed with its JSON path. Loaded, the session works by it; the reply gives its identity, sha256, the count of rules by status and kind, the open rules with their questions, the stop-and-ask rules and warnings (what an open rule uses that the engine does not implement yet). The model is not changed."#,
    form: Some(super::forms::CALIBER_LOAD),
    kind: CommandKind::Session,
    requires: &[],
    run: load,
};

pub const METRICS: CommandSpec = CommandSpec {
    id: "caliber.metrics",
    label: "Caliber Measures",
    params: r#"{} — the measures a caliber's checks and triggers may name, each with what it is; a caliber naming any other is refused"#,
    form: Some(super::forms::CALIBER_METRICS),
    kind: CommandKind::Session,
    requires: &[],
    run: metrics,
};

fn load(s: &mut Session, p: &Value) -> Result<Value> {
    let path = super::file_param(s, p, "path", Access::Read)?;
    let bytes = super::file::read_file(&path, MAX_BYTES)?;
    let (doc, sha256, skill) = caliber::read(&bytes).map_err(|e| EngineError::invalid("path", e))?;
    let checked = caliber::validate(&doc).map_err(|problems| {
        let shown: Vec<&String> = problems.iter().take(SHOWN).collect();
        let more = problems.len().saturating_sub(SHOWN);
        let tail = if more > 0 { format!("; and {more} more") } else { String::new() };
        EngineError::invalid(
            "path",
            format!(
                "the caliber is refused ({} problems): {}{tail}",
                problems.len(),
                shown.iter().map(|s| s.as_str()).collect::<Vec<_>>().join("; ")
            ),
        )
    })?;
    let (rules, warnings) = (checked.rules, checked.warnings);
    let meta = &doc["meta"];
    let text = |k: &str| meta.get(k).and_then(Value::as_str).unwrap_or_default().to_string();
    let mut by_status = std::collections::BTreeMap::<&str, usize>::new();
    let mut by_kind = std::collections::BTreeMap::<String, usize>::new();
    let (mut machine, mut text_rules) = (0usize, 0usize);
    for (_, status, kind) in rules.values() {
        *by_status.entry(status.as_str()).or_default() += 1;
        match kind {
            Some(k) => {
                machine += 1;
                *by_kind.entry(k.clone()).or_default() += 1;
            }
            None => text_rules += 1,
        }
    }
    let rule = |id: &str| {
        let (section, key) = id.split_once('.').unwrap_or((id, ""));
        doc.get(section).and_then(|s| s.get(key)).cloned().unwrap_or(Value::Null)
    };
    let open: Vec<Value> = rules
        .iter()
        .filter(|(_, (_, status, _))| status == "open")
        .map(|(id, _)| {
            let r = rule(id);
            json!({"id": id, "question": r["question"], "open_with": r["open_with"], "while_open": r["while_open"]})
        })
        .collect();
    let asks: Vec<Value> = rules
        .iter()
        .filter(|(_, (_, status, kind))| kind.as_deref() == Some("ask") && status == "approved")
        .map(|(id, _)| json!({"id": id, "blocking": rule(id)["value"]["blocking"]}))
        .collect();
    let reply = json!({
        "schema": caliber::SCHEMA, "id": text("id"), "version": text("version"), "status": text("status"), "customer": text("customer"),
        "path": path, "sha256": sha256, "skill": skill.is_some(),
        "rules": rules.len(), "by_status": by_status, "machine_rules": machine, "text_rules": text_rules, "by_kind": by_kind,
        "open": open, "stop_and_ask": asks, "warnings": warnings,
    });
    s.caliber = Some(Arc::new(caliber::Caliber {
        id: text("id"),
        version: text("version"),
        status: text("status"),
        customer: text("customer"),
        sha256,
        json: doc,
        rules,
        skill,
    }));
    Ok(reply)
}

fn metrics(_: &mut Session, _: &Value) -> Result<Value> {
    Ok(json!({"schema": caliber::SCHEMA, "metrics": caliber::METRICS.iter().map(|(n, what)| json!({"name": n, "what": what})).collect::<Vec<_>>()}))
}
