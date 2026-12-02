//! A customer's modelling caliber: load the approved version the host handed over, checked
//! against its schema ([`crate::caliber`]), and list the measures a caliber may name.

use std::collections::BTreeMap;
use std::sync::Arc;

use fieldcraft_io::roots::Access;
use fieldcraft_solver::{Location, StepResult as ImplicitResult};
use serde_json::{Map, Value, json};

use crate::caliber::{self, expr};
use crate::{CommandKind, CommandSpec, EngineError, Result, Session, StepResult};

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

pub const ASK: CommandSpec = CommandSpec {
    id: "caliber.ask",
    label: "Caliber Questions",
    params: r#"{"rule": "stop_and_ask.<key>" (default: every approved stop-and-ask rule with a machine trigger)} — evaluates the loaded caliber's stop-and-ask triggers on the model's stored results: each `for` domain (`steps`: the steps with a current static result, in model order; a projects table: its rows), each measure (`relative_displacement`: node a's displacement component `dof` less node b's in the bound step, translations in the caliber's length unit and rotations in radians, the nodes by `{"project": …}` (the bound row's column) or `{"set": …}` (a one-node set); `{"project": …}`: the bound row's value; `{"expr": …}`: an expression of the others) and the trigger expression. Per rule the reply gives every evaluation (the bound step, the row's first column, the measures, `triggered`) and the questions to put to the person: the rule's question and answers with the step (name, label, number), the full row and the values that raised it, and the params the trigger uses. A blocking question stops the work it concerns until the person answers: ask it, do not answer it. A rule this cannot evaluate is listed with why. The model is not changed."#,
    form: Some(super::forms::CALIBER_ASK),
    kind: CommandKind::Session,
    requires: &[],
    run: ask,
};

/// Evaluations shown per rule; the count says how many there were.
const SHOWN_EVALUATIONS: usize = 200;
/// Most combinations of `for` values one trigger is evaluated for.
const MAX_COMBINATIONS: usize = 100_000;

fn ask(s: &mut Session, p: &Value) -> Result<Value> {
    let cal = s.caliber.clone().ok_or_else(|| EngineError::Params("no caliber is loaded: caliber.load it first".into()))?;
    let only: Option<String> = super::opt(p, "rule")?;
    let doc = &cal.json;
    let (mut rules, mut questions, mut blocking) = (Vec::new(), 0usize, false);
    for (id, (_, status, kind)) in &cal.rules {
        if kind.as_deref() != Some("ask") || status != "approved" || only.as_ref().is_some_and(|o| o != id) {
            continue;
        }
        let (section, key) = id.split_once('.').unwrap_or((id.as_str(), ""));
        let v = &doc[section][key]["value"];
        let block = v["blocking"].as_bool().unwrap_or(false);
        match evaluate(s, doc, v) {
            Ok((count, evaluations, raised)) => {
                questions += raised.len();
                blocking |= block && !raised.is_empty();
                let mut r = json!({"id": id, "blocking": block, "evaluated": count, "evaluations": evaluations, "questions": raised});
                if count > SHOWN_EVALUATIONS {
                    r["shown"] = SHOWN_EVALUATIONS.into();
                }
                rules.push(r);
            }
            Err(why) => rules.push(json!({"id": id, "blocking": block, "evaluated": false, "why": why})),
        }
    }
    if let Some(o) = only
        && rules.is_empty()
    {
        return Err(EngineError::invalid("rule", format!("`{o}` is not an approved stop-and-ask rule with a machine trigger in the loaded caliber")));
    }
    Ok(json!({
        "caliber": {"id": cal.id, "version": cal.version, "sha256": cal.sha256},
        "questions": questions, "blocking": blocking, "rules": rules,
    }))
}

/// A value a trigger's `for` variable takes: a step, or a row of a projects table (its columns
/// by name, and the first column's value as its key).
enum Bound<'a> {
    Step(&'a fieldcraft_model::Step),
    Row { table: &'a str, key: Value, row: Map<String, Value> },
}

/// A projects table at `path` (`projects.<…>.<table>`): its columns and rows.
fn table<'d>(doc: &'d Value, path: &str) -> Option<(&'d [Value], &'d [Value])> {
    let mut at = doc;
    for part in path.split('.') {
        at = at.get(part)?;
    }
    Some((at.get("columns")?.as_array()?, at.get("rows")?.as_array()?))
}

fn row_of(columns: &[Value], row: &Value) -> Map<String, Value> {
    columns.iter().filter_map(Value::as_str).zip(row.as_array().into_iter().flatten()).map(|(c, v)| (c.to_string(), v.clone())).collect()
}

/// Metres in a unit of length a caliber may state.
fn metres_per(unit: &str) -> Option<f64> {
    Some(match unit {
        "m" => 1.0,
        "mm" => 1e-3,
        "cm" => 1e-2,
        "in" => 0.0254,
        "ft" => 0.3048,
        _ => return None,
    })
}

/// A node's six displacements (translations, then rotations) in a step's stored static result.
fn displacement(s: &Session, step: &str, label: u32) -> std::result::Result<[f64; 6], String> {
    let r = s.result(step).ok_or_else(|| format!("step `{step}` has no current result"))?;
    let StepResult::Implicit(ir) = r.as_ref() else { return Err(format!("step `{step}` is not a static step")) };
    let ImplicitResult::Static(sr) = ir else { return Err(format!("step `{step}` is not a static step")) };
    match ir.locate(label) {
        Some(Location::Node(i)) => {
            let (u, r) = (sr.displacement.get(i).copied().unwrap_or_default(), sr.rotation.get(i).copied().unwrap_or_default());
            Ok([u[0], u[1], u[2], r[0], r[1], r[2]])
        }
        Some(Location::Point(k)) => sr.reference_points.get(k).map(|p| p.displacement).ok_or_else(|| format!("node {label} has no result")),
        None => Err(format!("node {label} has no result in step `{step}` (it belongs to no solved element or coupled reference point)")),
    }
}

type Evaluated = (usize, Vec<Value>, Vec<Value>);

/// Every combination of a trigger's `for` values: the measures, the trigger, and the questions it
/// raises.
fn evaluate(s: &Session, doc: &Value, v: &Value) -> std::result::Result<Evaluated, String> {
    let trigger = &v["trigger"];
    let unit = doc["meta"]["units"]["length"].as_str().unwrap_or("mm");
    let per = metres_per(unit).ok_or_else(|| format!("the caliber's length unit `{unit}` is not m, mm, cm, in or ft"))?;
    let measures = trigger["measures"].as_object().cloned().unwrap_or_default();
    for (n, m) in &measures {
        match (m.get("metric").and_then(Value::as_str), m.get("project"), m.get("expr")) {
            (Some("relative_displacement"), ..) | (None, Some(_), _) | (None, None, Some(_)) => {}
            (Some(metric), ..) => return Err(format!("measure `{n}`: `{metric}` is not computed here yet")),
            _ => return Err(format!("measure `{n}` is not {{metric}}, {{project}} or {{expr}}")),
        }
    }
    let condition = expr::parse(trigger["expr"].as_str().unwrap_or_default())?;
    let derived: Vec<(&String, expr::Expr)> = measures
        .iter()
        .filter_map(|(n, m)| m.get("expr").and_then(Value::as_str).map(|e| (n, e)))
        .map(|(n, e)| expr::parse(e).map(|x| (n, x)).map_err(|why| format!("measure `{n}`: {why}")))
        .collect::<std::result::Result<_, _>>()?;
    // the domains, in the order given
    let mut domains: Vec<(&str, Vec<Bound>)> = Vec::new();
    for (var, domain) in trigger["for"].as_object().into_iter().flatten() {
        let d = domain.as_str().unwrap_or_default();
        let bound: Vec<Bound> = if d == "steps" {
            s.model
                .steps()
                .iter()
                .filter(|st| matches!(s.result(&st.name).map(|r| r.as_ref()), Some(StepResult::Implicit(ImplicitResult::Static(_)))))
                .map(Bound::Step)
                .collect()
        } else {
            let (columns, rows) = table(doc, d).ok_or_else(|| format!("`for` {var}: `{d}` is not a projects table"))?;
            rows.iter().map(|r| Bound::Row { table: d, key: r.get(0).cloned().unwrap_or(Value::Null), row: row_of(columns, r) }).collect()
        };
        if bound.is_empty() {
            return Err(if d == "steps" {
                "no step has a current static result: solve the steps first".into()
            } else {
                format!("`{d}` has no rows")
            });
        }
        domains.push((var.as_str(), bound));
    }
    let count = domains.iter().try_fold(1usize, |n, (_, b)| n.checked_mul(b.len())).filter(|n| *n <= MAX_COMBINATIONS);
    let count = count.ok_or_else(|| format!("more than {MAX_COMBINATIONS} combinations of the `for` values"))?;
    // the params the trigger and its measures use
    let mut used = Vec::new();
    expr::names(&condition, &mut used);
    for (_, e) in &derived {
        expr::names(e, &mut used);
    }
    let params: Map<String, Value> = used
        .iter()
        .filter(|(n, called)| !called && n.len() == 2 && n[0] == "params")
        .filter_map(|(n, _)| Some((n[1].clone(), doc["params"].get(&n[1])?.get("value")?.clone())))
        .collect();

    let (mut evaluations, mut raised) = (Vec::new(), Vec::new());
    for i in 0..count {
        // the i-th combination, the last domain varying fastest
        let mut combo: Vec<(&str, &Bound)> = Vec::with_capacity(domains.len());
        let mut rest = i;
        for (var, bound) in domains.iter().rev() {
            combo.push((var, &bound[rest % bound.len()]));
            rest /= bound.len();
        }
        combo.reverse();
        let step = combo.iter().find_map(|(_, b)| if let Bound::Step(st) = b { Some(*st) } else { None });
        let project = |path: &str| -> Option<Value> {
            let (table_path, column) = path.rsplit_once('.')?;
            for (_, b) in &combo {
                if let Bound::Row { table, row, .. } = b
                    && *table == table_path
                {
                    return row.get(column).cloned();
                }
            }
            match table(doc, table_path) {
                Some((columns, [only])) => row_of(columns, only).get(column).cloned(),
                Some(_) => None,
                None => path.split('.').try_fold(doc, |at, part| at.get(part)).cloned(),
            }
        };
        let node = |sel: &Value, at: &str| -> std::result::Result<u32, String> {
            if let Some(p) = sel.get("project").and_then(Value::as_str) {
                project(p)
                    .and_then(|v| v.as_u64())
                    .and_then(|v| u32::try_from(v).ok())
                    .ok_or_else(|| format!("measure `{at}`: `{p}` is not one node label here"))
            } else if let Some(set) = sel.get("set").and_then(Value::as_str) {
                let r = s.model.resolve_set(set).map_err(|e| e.to_string())?;
                match r.nodes.as_slice() {
                    [n] => Ok(*n),
                    _ => Err(format!("measure `{at}`: set `{set}` is not one node")),
                }
            } else {
                Err(format!("measure `{at}`: a node is {{\"project\": …}} or {{\"set\": …}}"))
            }
        };
        let number = |x: f64| serde_json::Number::from_f64(x).map_or(Value::Null, Value::Number);
        let mut values: BTreeMap<String, Value> = BTreeMap::new();
        for (n, m) in &measures {
            if m.get("metric").is_some() {
                let st = step.ok_or_else(|| format!("measure `{n}` needs a step: bind one in `for` (\"case\": \"steps\")"))?;
                let dof = m
                    .get("dof")
                    .and_then(Value::as_u64)
                    .filter(|d| (1..=6).contains(d))
                    .ok_or_else(|| format!("measure `{n}`: `dof` is not 1 to 6"))?;
                let k = usize::try_from(dof - 1).unwrap_or_default();
                let (a, b) = (displacement(s, &st.name, node(&m["a"], n)?)?, displacement(s, &st.name, node(&m["b"], n)?)?);
                let d = a[k] - b[k];
                values.insert(n.clone(), number(if k < 3 { d / per } else { d }));
            } else if let Some(p) = m.get("project").and_then(Value::as_str) {
                values.insert(n.clone(), project(p).ok_or_else(|| format!("measure `{n}`: `{p}` has no value here"))?);
            }
        }
        let lookup = |name: &[String], values: &BTreeMap<String, Value>| -> Option<Value> {
            let first = name.first()?;
            if let Some(v) = values.get(first) {
                return (name.len() == 1).then(|| v.clone());
            }
            if first == "params" && name.len() == 2 {
                return params.get(&name[1]).cloned();
            }
            if first == "projects" {
                return project(&name.join("."));
            }
            let (_, b) = combo.iter().find(|(var, _)| *var == first)?;
            match (b, name.get(1).map(String::as_str)) {
                (Bound::Step(st), None | Some("name")) => Some(json!(st.name)),
                (Bound::Step(st), Some("label")) => Some(json!(st.label.clone().unwrap_or_else(|| st.name.clone()))),
                (Bound::Step(st), Some("number")) => st.number.map(|n| json!(n)),
                (Bound::Row { row, .. }, None) => Some(Value::Object(row.clone())),
                (Bound::Row { row, .. }, Some(c)) if name.len() == 2 => row.get(c).cloned(),
                _ => None,
            }
        };
        // measures of measures: as many passes as there are, each taking those whose names have values
        let mut pending: Vec<&(&String, expr::Expr)> = derived.iter().collect();
        while !pending.is_empty() {
            let before = pending.len();
            let mut last = String::new();
            pending.retain(|(n, e)| match expr::eval(e, &|name| lookup(name, &values)) {
                Ok(v) => {
                    values.insert((*n).clone(), v);
                    false
                }
                Err(why) => {
                    last = format!("measure `{n}`: {why}");
                    true
                }
            });
            if pending.len() == before {
                return Err(last);
            }
        }
        let triggered = expr::eval(&condition, &|name| lookup(name, &values))?.as_bool().ok_or("the trigger is not true or false")?;
        let mut e = Map::new();
        for (var, b) in &combo {
            e.insert(
                (*var).to_string(),
                match b {
                    Bound::Step(st) => json!(st.name),
                    Bound::Row { key, .. } => key.clone(),
                },
            );
        }
        e.extend(values.iter().map(|(k, v)| (k.clone(), v.clone())));
        e.insert("triggered".into(), triggered.into());
        if evaluations.len() < SHOWN_EVALUATIONS {
            evaluations.push(Value::Object(e));
        }
        if triggered {
            let mut q = json!({"question": v["question"], "answers": v["answers"], "values": values, "params": params});
            for (var, b) in &combo {
                q[*var] = match b {
                    Bound::Step(st) => json!({"name": st.name, "label": st.label, "number": st.number}),
                    Bound::Row { row, .. } => Value::Object(row.clone()),
                };
            }
            raised.push(q);
        }
    }
    Ok((count, evaluations, raised))
}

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

#[cfg(test)]
mod tests {
    use super::*;

    /// Two cantilevers along X, roots 201 and 202 clamped, tips 101 and 102; step Up pushes both
    /// tips up, Down both down. The sample caliber's lock ends: U1 (upper, 101 against 201) and
    /// L1 (lower, 102 against 202), gaps 3.0 and 3.4 mm, factor 1.5.
    fn session() -> Session {
        let mut s = Session::default();
        for (tip, root, y) in [(101u32, 201u32, 0.0), (102, 202, 100.0)] {
            s.execute("mesh.node.add", &json!({"label": root, "xyz": [0.0, y, 0.0]})).unwrap();
            s.execute("mesh.node.add", &json!({"label": tip + 1000, "xyz": [500.0, y, 0.0]})).unwrap();
            s.execute("mesh.node.add", &json!({"label": tip, "xyz": [1000.0, y, 0.0]})).unwrap();
            s.execute("mesh.element.add", &json!({"label": tip, "kind": "beam2", "nodes": [root, tip + 1000]})).unwrap();
            s.execute("mesh.element.add", &json!({"label": tip + 1000, "kind": "beam2", "nodes": [tip + 1000, tip]})).unwrap();
        }
        s.execute("model.set.create", &json!({"name": "beams", "elements": [101, 1101, 102, 1102]})).unwrap();
        s.execute("model.set.create", &json!({"name": "roots", "nodes": [201, 202]})).unwrap();
        s.execute("model.set.create", &json!({"name": "tips", "nodes": [101, 102]})).unwrap();
        s.execute("model.material.create", &json!({"name": "Steel", "elastic": {"type": "isotropic", "young": 210000.0, "poisson": 0.3}})).unwrap();
        let kind = json!({"type": "beam", "profile": {"type": "rectangle", "width": 20.0, "height": 40.0}, "orientation": [0, 1, 0]});
        s.execute("model.section.create", &json!({"name": "beams", "set": "beams", "material": "Steel", "kind": kind})).unwrap();
        s.execute("model.boundary_condition.create", &json!({"name": "clamp", "type": "fixed", "target": {"set": "roots"}})).unwrap();
        for (name, z) in [("up", 1000.0), ("down", -1000.0)] {
            s.execute("model.load.create", &json!({"name": name, "type": "force", "target": {"set": "tips"}, "vector": [0, 0, z]})).unwrap();
        }
        for (step, load) in [("Up", "up"), ("Down", "down")] {
            let st = json!({"name": step, "procedure": {"type": "static"}, "boundary_conditions": ["clamp"], "loads": [load]});
            s.execute("model.step.create", &st).unwrap();
        }
        let doc = caliber::tests::sample();
        let checked = caliber::validate(&doc).unwrap();
        s.caliber = Some(Arc::new(caliber::Caliber {
            id: "example-v2".into(),
            version: "1".into(),
            status: "approved".into(),
            customer: "Example Co".into(),
            sha256: "0".repeat(64),
            json: doc,
            rules: checked.rules,
            skill: None,
        }));
        s
    }

    #[test]
    fn a_trigger_is_evaluated_for_every_end_and_step_and_asks_where_a_gap_closes() {
        let mut s = session();
        let unsolved = s.execute("caliber.ask", &json!({})).unwrap();
        assert!(unsolved["rules"][0]["why"].as_str().unwrap().contains("solve"), "{unsolved}");
        for step in ["Up", "Down"] {
            s.execute("solve.static", &json!({"step": step})).unwrap();
        }
        let r = s.execute("caliber.ask", &json!({"rule": "stop_and_ask.gap"})).unwrap();
        let rule = &r["rules"][0];
        assert_eq!(rule["evaluated"], 4, "{r}");
        // the slip is the tip's rise in mm (the roots are held): an upper end closes going up, a lower one going down
        let tip = s.execute("solve.probe", &json!({"step": "Up", "nodes": [101]})).unwrap()["nodes"][0]["displacement"][2].as_f64().unwrap();
        assert!(tip > 5.1, "{tip}");
        let ev =
            |end: &str, case: &str| rule["evaluations"].as_array().unwrap().iter().find(|e| e["end"] == end && e["case"] == case).cloned().unwrap();
        assert!((ev("U1", "Up")["delta"].as_f64().unwrap() - tip).abs() < 1e-9 * tip, "{r}");
        assert_eq!(ev("U1", "Up")["g"], 3.0);
        let fired: Vec<(bool, bool)> = [("U1", "Up"), ("L1", "Up"), ("U1", "Down"), ("L1", "Down")]
            .iter()
            .map(|(e, c)| (ev(e, c)["closing"].as_bool().unwrap(), ev(e, c)["triggered"].as_bool().unwrap()))
            .collect();
        assert_eq!(fired, [(true, true), (false, false), (false, false), (true, true)]);
        assert_eq!((r["questions"].as_u64(), r["blocking"].as_bool()), (Some(2), Some(true)), "{r}");
        let q = &rule["questions"][0];
        assert_eq!(q["end"]["side"], "upper");
        assert_eq!(q["case"]["name"], "Up");
        assert_eq!(q["params"]["gap_factor"], 1.5);
        assert_eq!(q["answers"][0]["action"], "apply_per_case:connections.lock_z");
        // not asked about anything else
        assert!(s.execute("caliber.ask", &json!({"rule": "stop_and_ask.none"})).is_err());
    }
}
