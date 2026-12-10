//! A customer's modelling caliber (`fieldz.caliber/0.2`): the rules a customer's models are built
//! by — materials, layups, connections, loads, supports, quality gates and the questions to stop
//! and ask — each with its status, authority, date and sources. It arrives as a platform asset
//! (a zip of `caliber.json` and its `SKILL.md`, the approved version only); [`validate`] checks
//! it before anything uses it, reporting every problem at once with its JSON path.
//!
//! Two kinds of rule: a machine rule names its `kind`, and its `value` has the kind's fixed
//! shape, so the engine can apply and check it; a text rule has only its `text` (and a `value` for
//! the reader), which the model follows and records. Selectors name a model set, a project table
//! column or a role; a project table is `{columns, rows}`, and two columns of one table used as a
//! recipe's `from` and `to` pair row by row. A material card's form follows from its fields
//! (`E, nu, rho` isotropic; `E1, E2, nu12, G12, G1Z, G2Z, rho` a lamina), a beam's dimensions are
//! `PBEAML`'s `DIM1…`. A trigger's expression may use only registered measures ([`METRICS`]), its
//! `for` variables, `params` and `projects`. What the engine does not implement yet refuses an
//! approved rule; in an open rule (not applied) it is a warning.

pub mod expr;

use std::collections::{BTreeMap, BTreeSet};

use serde_json::{Map, Value};

/// Largest part (caliber.json, SKILL.md) read out of a caliber zip.
const MAX_PART: u64 = 16 * 1024 * 1024;

/// The schema version this engine reads.
pub const SCHEMA: &str = "fieldz.caliber/0.2";

/// The measures a check or a trigger may name: the engine's quantities, each with what it is.
pub const METRICS: &[(&str, &str)] = &[
    ("jac", "element Jacobian ratio (HyperMesh quality definition)"),
    ("warp", "quadrilateral warpage, degrees"),
    ("aspect", "aspect ratio"),
    ("skew", "skew angle, degrees"),
    ("taper", "quadrilateral taper"),
    ("minangle", "smallest quadrilateral angle, degrees"),
    ("maxangle", "largest quadrilateral angle, degrees"),
    ("tminangle", "smallest triangle angle, degrees"),
    ("tmaxangle", "largest triangle angle, degrees"),
    ("shape_failures", "elements failing any shape threshold"),
    ("tria_count_per_plate", "triangles on one plate"),
    ("tria_within_hole_rings", "triangles inside a hole's element rings"),
    ("hole_ring_nodes", "nodes on a hole's edge"),
    ("tria_adjacent_pairs", "edges shared by two triangles (mesh.quality profile mesh-6.8)"),
    ("tria_on_plate_edge", "triangles with a node on a free, T-joint or part-boundary edge"),
    ("curved_transition_nodes", "irregular interior nodes on a smoothly curved region (normals 3°–35° apart)"),
    ("irregular_interior_node_ratio", "per part region, irregular (valence ≠ 4) interior nodes over interior nodes, hole rings and transitions excluded"),
    ("hole_rim_odd", "holes whose rim has an odd number of nodes"),
    ("hole_segment_ratio", "a hole rim's longest segment over its shortest"),
    ("washer_failures", "30–150 mm holes without at least two rings out to 1.5–2 diameters"),
    ("feature_ring_failures", "failing elements within the rings around a feature"),
    ("seam_unpaired_nodes", "nodes of a shared seam without their partner"),
    ("normal_flips", "neighbouring shells whose normals oppose"),
    ("duplicates_and_false_connections", "coincident nodes left apart and nodes joined across a gap"),
    ("load_set_resultant_rel_err", "a load set's resultant against its template, relative"),
    ("relative_displacement", "one node's displacement component less another's, per step"),
];

const TOP: [&str; 17] = [
    "schema",
    "meta",
    "params",
    "geometry",
    "meshing",
    "holes",
    "roles",
    "materials",
    "sections",
    "connections",
    "loads",
    "supports",
    "quality_gates",
    "stop_and_ask",
    "deliverables",
    "projects",
    "history",
];
const SECTIONS: [&str; 13] = [
    "params",
    "geometry",
    "meshing",
    "holes",
    "roles",
    "materials",
    "sections",
    "connections",
    "loads",
    "supports",
    "quality_gates",
    "stop_and_ask",
    "deliverables",
];
/// Every rule's fields.
const GENERAL: [&str; 19] = [
    "id",
    "status",
    "authority",
    "since",
    "rule_ids",
    "text",
    "kind",
    "value",
    "check",
    "provenance",
    "supersedes",
    "superseded_by",
    "history",
    "question",
    "open_with",
    "while_open",
    "default",
    "applies_to",
    "notes",
];
const KINDS: [&str; 16] = [
    "param",
    "role",
    "material.card",
    "material.approved",
    "section.layup",
    "section.shell",
    "section.beam",
    "connection.recipe",
    "load.inertia",
    "load.pressure",
    "load.patch",
    "load.mass",
    "support.spc",
    "gate.metric",
    "ask",
    "deliverable.nastran",
];

/// The data fields of the kinds whose values are a flat record (each a number, a list, a text or
/// a selector).
fn record_fields(kind: &str) -> Option<&'static [&'static str]> {
    Some(match kind {
        "load.inertia" => &["accel_mm_s2", "direction", "factor", "factor_in", "case"],
        "load.pressure" => {
            &["region", "rule", "mass_kg", "factor", "box_min_mm", "box_max_mm", "unit_pressure_times_load_factor", "pressure_mpa", "case"]
        }
        "load.patch" => &["at", "region", "direction", "force_N", "size_mm", "case"],
        "load.mass" => &["at", "mass_kg"],
        "deliverable.nastran" => &["solver", "sol", "units", "cards", "case_control", "grid", "hm_names", "ids", "per_case_files"],
        _ => return None,
    })
}

/// `PBEAML` dimension names a beam shape takes (the Nastran convention).
fn beam_dims(shape: &str) -> Option<&'static [&'static str]> {
    Some(match shape {
        "ROD" => &["DIM1"],
        "BAR" | "TUBE" => &["DIM1", "DIM2"],
        "BOX" => &["DIM1", "DIM2", "DIM3", "DIM4"],
        "I" => &["DIM1", "DIM2", "DIM3", "DIM4", "DIM5", "DIM6"],
        _ => return None,
    })
}

/// Rule id → (section, status, kind).
pub type Index = BTreeMap<String, (String, String, Option<String>)>;

/// A loaded caliber: its identity and the index of its rules.
#[derive(Debug, Clone)]
pub struct Caliber {
    pub id: String,
    pub version: String,
    pub status: String,
    pub customer: String,
    pub sha256: String,
    pub json: Value,
    pub rules: Index,
    pub skill: Option<String>,
}

/// A checked caliber's index and what it uses that is allowed but noted.
#[derive(Debug, Clone)]
pub struct Checked {
    pub rules: Index,
    pub warnings: Vec<String>,
}

struct Check<'a> {
    doc: &'a Value,
    problems: Vec<String>,
    warnings: Vec<String>,
    sources: BTreeSet<String>,
    rules: Index,
    roles: BTreeSet<String>,
    /// Whether the rule being checked is applied (approved); an open or superseded one is not.
    applied: bool,
}

fn kind_of(v: &Value) -> &'static str {
    match v {
        Value::Null => "null",
        Value::Bool(_) => "a boolean",
        Value::Number(_) => "a number",
        Value::String(_) => "a string",
        Value::Array(_) => "a list",
        Value::Object(_) => "an object",
    }
}

fn iso_date(s: &str) -> bool {
    let b = s.as_bytes();
    b.len() == 10
        && b[4] == b'-'
        && b[7] == b'-'
        && b.iter().enumerate().all(|(i, c)| i == 4 || i == 7 || c.is_ascii_digit())
        && (1..=12).contains(&s[5..7].parse::<u32>().unwrap_or(0))
        && (1..=31).contains(&s[8..10].parse::<u32>().unwrap_or(0))
}

fn digits(s: &str) -> bool {
    !s.is_empty() && s.chars().all(|c| ('1'..='6').contains(&c)) && s.chars().collect::<BTreeSet<_>>().len() == s.len()
}

fn is_selector(v: &Value) -> bool {
    v.as_object().is_some_and(|o| o.len() == 1 && o.keys().all(|k| matches!(k.as_str(), "set" | "project" | "role")))
}

impl Check<'_> {
    fn bad(&mut self, at: &str, why: impl std::fmt::Display) {
        self.problems.push(format!("{at}: {why}"));
    }

    /// What the engine does not do yet: refuses an applied rule, notes an unapplied one.
    fn unimplemented(&mut self, at: &str, what: &str) {
        if self.applied {
            self.bad(at, format!("{what} is not implemented yet"));
        } else {
            self.warnings.push(format!("{at}: {what} is not implemented yet (the rule is not applied while it is not approved)"));
        }
    }

    fn object<'v>(&mut self, at: &str, v: &'v Value) -> Option<&'v Map<String, Value>> {
        match v.as_object() {
            Some(o) => Some(o),
            None => {
                self.bad(at, format!("is {}, not an object", kind_of(v)));
                None
            }
        }
    }

    fn text(&mut self, at: &str, v: Option<&Value>) -> Option<String> {
        match v {
            Some(Value::String(s)) if !s.trim().is_empty() => Some(s.clone()),
            Some(other) => {
                self.bad(at, format!("is {}, not a text", kind_of(other)));
                None
            }
            None => {
                self.bad(at, "is missing");
                None
            }
        }
    }

    fn number(&mut self, at: &str, v: Option<&Value>, positive: bool) -> Option<f64> {
        match v.and_then(Value::as_f64) {
            Some(x) if x.is_finite() && (!positive || x > 0.0) => Some(x),
            Some(x) => {
                self.bad(at, format!("{x} is not {}", if positive { "a positive number" } else { "a finite number" }));
                None
            }
            None => {
                self.bad(at, if v.is_none() { "is missing".to_string() } else { "is not a number".to_string() });
                None
            }
        }
    }

    fn only(&mut self, at: &str, o: &Map<String, Value>, allowed: &[&str]) {
        for k in o.keys() {
            if !allowed.contains(&k.as_str()) {
                self.bad(&format!("{at}.{k}"), "is not a field here (unknown fields are refused)");
            }
        }
    }

    fn meta(&mut self, v: &Value) {
        let Some(o) = self.object("meta", v) else { return };
        self.only(
            "meta",
            o,
            &[
                "id",
                "version",
                "status",
                "customer",
                "scope",
                "units",
                "previous",
                "path_prefixes",
                "sources",
                "conventions",
                "converted_from",
                "counts",
                "decisions_file",
                "drafted",
                "drafted_by",
            ],
        );
        for k in ["id", "version", "customer"] {
            self.text(&format!("meta.{k}"), o.get(k));
        }
        match o.get("status").and_then(Value::as_str) {
            Some("draft" | "approved") => {}
            _ => self.bad("meta.status", "is not draft or approved"),
        }
        match o.get("units") {
            Some(u) => {
                if let Some(u) = self.object("meta.units", u) {
                    for (k, unit) in [("length", "mm"), ("force", "N"), ("stress", "MPa"), ("mass", "t"), ("time", "s")] {
                        if u.get(k).and_then(Value::as_str) != Some(unit) {
                            self.bad(&format!("meta.units.{k}"), format!("is not `{unit}` (a caliber is in mm-t-s-N-MPa)"));
                        }
                    }
                }
            }
            None => self.bad("meta.units", "is missing"),
        }
        match o.get("sources").and_then(Value::as_object) {
            Some(s) if !s.is_empty() => {
                for (id, src) in s {
                    let at = format!("meta.sources.{id}");
                    let Some(so) = self.object(&at, src) else { continue };
                    match so.get("kind").and_then(Value::as_str) {
                        Some("customer_doc" | "customer_msg" | "engineer_deck" | "deliverable" | "internal_record" | "internal_default") => {}
                        _ => self.bad(
                            &format!("{at}.kind"),
                            "is not customer_doc, customer_msg, engineer_deck, deliverable, internal_record or internal_default",
                        ),
                    }
                    self.text(&format!("{at}.title"), so.get("title"));
                    self.sources.insert(id.clone());
                }
            }
            _ => self.bad("meta.sources", "is missing or empty: every rule names its sources there"),
        }
    }

    fn provenance(&mut self, at: &str, v: Option<&Value>) {
        let Some(list) = v.and_then(Value::as_array).filter(|l| !l.is_empty()) else {
            self.bad(&format!("{at}.provenance"), "is missing or empty: every rule names at least one source");
            return;
        };
        for (i, p) in list.iter().enumerate() {
            let pa = format!("{at}.provenance[{i}]");
            let Some(po) = self.object(&pa, p) else { continue };
            self.only(&pa, po, &["source", "date", "ref", "quote"]);
            match po.get("source").and_then(Value::as_str) {
                Some(s) if self.sources.contains(s) => {}
                Some(s) => self.bad(&format!("{pa}.source"), format!("`{s}` is not in meta.sources")),
                None => self.bad(&format!("{pa}.source"), "is missing"),
            }
            if !po.get("date").and_then(Value::as_str).is_some_and(iso_date) {
                self.bad(&format!("{pa}.date"), "is not an ISO date (YYYY-MM-DD)");
            }
            self.text(&format!("{pa}.ref"), po.get("ref"));
        }
    }

    fn selector(&mut self, at: &str, v: &Value) {
        let Some(o) = self.object(at, v) else { return };
        if o.len() != 1 {
            self.bad(at, "a selector has exactly one of `set`, `project`, `role`");
            return;
        }
        let Some((k, target)) = o.iter().next() else { return };
        let Some(t) = target.as_str() else {
            self.bad(&format!("{at}.{k}"), "is not a text");
            return;
        };
        match k.as_str() {
            "set" => {}
            "role" if self.roles.contains(t) => {}
            "role" => self.bad(&format!("{at}.role"), format!("`{t}` is not a key of roles")),
            "project" => {
                if !self.resolves(t) {
                    self.bad(&format!("{at}.project"), format!("`{t}` names nothing in projects"));
                }
            }
            other => self.bad(at, format!("`{other}` is not a selector (set, project, role)")),
        }
    }

    /// Whether a `projects.<model>.<table>[.<column>]` path names data: a column of a
    /// `{columns, rows}` table, a key of an object, or a key of a list's rows.
    fn resolves(&self, path: &str) -> bool {
        let mut parts = path.split('.');
        if parts.next() != Some("projects") {
            return false;
        }
        let mut at = self.doc.get("projects");
        for part in parts {
            at = match at {
                Some(Value::Object(o)) if o.contains_key("columns") && o.contains_key("rows") => {
                    if o.get("columns").and_then(Value::as_array).is_some_and(|c| c.iter().any(|c| c.as_str() == Some(part))) {
                        // a column: nothing further below it
                        Some(&Value::Null)
                    } else {
                        o.get(part)
                    }
                }
                Some(Value::Object(o)) => o.get(part),
                Some(Value::Array(rows)) => rows.iter().find_map(|r| r.get(part)),
                _ => None,
            };
        }
        at.is_some()
    }

    fn rule_of_kind(&self, id: &str, kinds: &[&str]) -> bool {
        id.split_once('.').and_then(|(s, k)| self.doc.get(s)?.get(k)?.get("kind")?.as_str()).is_some_and(|k| kinds.iter().any(|w| k.starts_with(w)))
    }

    fn card(&mut self, at: &str, v: Option<&Value>) {
        match v.and_then(Value::as_str) {
            Some(c) if self.rule_of_kind(c, &["material.card"]) => {}
            Some(c) => self.bad(at, format!("`{c}` is not a material.card rule")),
            None => self.bad(at, "is missing"),
        }
    }

    fn reference(&mut self, at: &str, v: Option<&Value>) {
        if !matches!(v.and_then(Value::as_str), Some("midplane" | "bottom" | "top")) {
            self.bad(at, "is not midplane, bottom or top");
        }
    }

    fn orientation(&mut self, at: &str, v: Option<&Value>) {
        match v {
            Some(Value::String(s)) if s == "first_edge" => {}
            Some(Value::Object(o)) => {
                self.only(at, o, &["vector", "rotation_deg", "from"]);
                if let Some(vec) = o.get("vector") {
                    let ok = vec.as_array().is_some_and(|a| a.len() == 3 && a.iter().all(|x| x.as_f64().is_some_and(f64::is_finite)));
                    if !ok {
                        self.bad(&format!("{at}.vector"), "is not three numbers");
                    }
                }
                if o.contains_key("rotation_deg") {
                    self.number(&format!("{at}.rotation_deg"), o.get("rotation_deg"), false);
                }
                if let Some(f) = o.get("from")
                    && !matches!(f.as_str(), Some("first_edge" | "vector"))
                {
                    self.bad(&format!("{at}.from"), "is not first_edge or vector");
                }
                if !o.contains_key("vector") && o.get("from").and_then(Value::as_str) != Some("first_edge") {
                    self.bad(at, "gives neither a vector nor `from: first_edge`");
                }
            }
            _ => self.bad(at, "is not `first_edge` or {vector, rotation_deg?, from?}"),
        }
    }

    fn measure(&mut self, at: &str, v: &Value) {
        let Some(o) = self.object(at, v) else { return };
        if let Some(m) = o.get("metric") {
            match m.as_str() {
                Some(name) if METRICS.iter().any(|(n, _)| *n == name) => {}
                Some(name) => self.bad(&format!("{at}.metric"), format!("`{name}` is not a registered measure (caliber.metrics lists them)")),
                None => self.bad(&format!("{at}.metric"), "is not a text"),
            }
            for (k, p) in o.iter().filter(|(k, _)| matches!(k.as_str(), "a" | "b" | "at" | "on")) {
                self.selector(&format!("{at}.{k}"), p);
            }
        } else if let Some(p) = o.get("project") {
            match p.as_str() {
                Some(path) if self.resolves(path) => {}
                _ => self.bad(&format!("{at}.project"), "names nothing in projects"),
            }
        } else if let Some(e) = o.get("expr") {
            match e.as_str().map(expr::parse) {
                Some(Ok(_)) => {}
                Some(Err(why)) => self.bad(&format!("{at}.expr"), why),
                None => self.bad(&format!("{at}.expr"), "is not a text"),
            }
        } else {
            self.bad(at, "a measure is {metric, …}, {project} or {expr}");
        }
    }

    fn check_entry(&mut self, at: &str, c: &Value) {
        let Some(o) = self.object(at, c).cloned() else { return };
        // `rings`: how many element rings around a feature or a hole the measure counts
        self.only(at, &o, &["metric", "op", "value", "scope", "applies", "rings"]);
        match o.get("metric").and_then(Value::as_str) {
            Some(m) if METRICS.iter().any(|(n, _)| *n == m) => {}
            Some(m) => self.bad(&format!("{at}.metric"), format!("`{m}` is not a registered measure (caliber.metrics lists them)")),
            None => self.bad(&format!("{at}.metric"), "is missing"),
        }
        if !matches!(o.get("op").and_then(Value::as_str), Some("<=" | "<" | ">=" | ">" | "==" | "in")) {
            self.bad(&format!("{at}.op"), "is not <=, <, >=, >, == or in");
        }
        if o.get("value").is_none() {
            self.bad(&format!("{at}.value"), "is missing");
        }
    }

    fn doc_has_rule(&self, id: &str) -> bool {
        let Some((section, key)) = id.split_once('.') else { return false };
        (SECTIONS.contains(&section) && self.doc.get(section).and_then(|s| s.get(key)).is_some()) || (section == "projects" && self.resolves(id))
    }

    fn plies(&mut self, at: &str, plies: Option<&Value>) {
        match plies.and_then(Value::as_array) {
            Some(p) if !p.is_empty() => {
                for (i, ply) in p.iter().enumerate() {
                    let pa = format!("{at}.plies[{i}]");
                    let Some(o) = self.object(&pa, ply).cloned() else { continue };
                    self.only(&pa, &o, &["t_mm", "card", "theta_deg"]);
                    self.number(&format!("{pa}.t_mm"), o.get("t_mm"), true);
                    self.card(&format!("{pa}.card"), o.get("card"));
                    if o.contains_key("theta_deg") {
                        self.number(&format!("{pa}.theta_deg"), o.get("theta_deg"), false);
                    }
                }
            }
            _ => self.bad(&format!("{at}.plies"), "is missing or empty"),
        }
    }

    fn value(&mut self, at: &str, kind: &str, value: Option<&Value>) {
        let va = format!("{at}.value");
        if kind == "param" {
            if value.is_none() {
                self.bad(&va, "is missing");
            }
            return;
        }
        let o = match value {
            Some(Value::Object(o)) => o.clone(),
            Some(other) => {
                self.bad(&va, format!("is {}, not an object", kind_of(other)));
                return;
            }
            None => {
                self.bad(&va, format!("is missing (a {kind} rule's data)"));
                return;
            }
        };
        if let Some(fields) = record_fields(kind) {
            self.only(&va, &o, fields);
            for (k, v) in &o {
                if is_selector(v) {
                    self.selector(&format!("{va}.{k}"), v);
                }
            }
            return;
        }
        match kind {
            "role" => {
                self.only(&va, &o, &["role", "method", "match", "confirm"]);
                self.text(&format!("{va}.role"), o.get("role"));
                if !matches!(
                    o.get("method").and_then(Value::as_str),
                    Some("shell" | "beam" | "connection_only" | "mass_point" | "not_modelled" | "composite")
                ) {
                    self.bad(&format!("{va}.method"), "is not shell, beam, connection_only, mass_point, not_modelled or composite");
                }
                match o.get("match").and_then(Value::as_object).cloned() {
                    Some(m) => {
                        self.only(&format!("{va}.match"), &m, &["exact", "contains", "suffix", "unless"]);
                        for (k, l) in &m {
                            if !l.as_array().is_some_and(|a| a.iter().all(Value::is_string)) {
                                self.bad(&format!("{va}.match.{k}"), "is not a list of texts");
                            }
                        }
                    }
                    None => self.bad(&format!("{va}.match"), "is missing"),
                }
            }
            "material.card" => {
                let lamina = ["E1", "E2", "nu12", "G12", "G1Z", "G2Z"].iter().any(|k| o.contains_key(*k));
                if lamina {
                    self.only(&va, &o, &["E1", "E2", "nu12", "G12", "G1Z", "G2Z", "rho", "note"]);
                    for k in ["E1", "E2", "G12", "G1Z", "G2Z"] {
                        self.number(&format!("{va}.{k}"), o.get(k), true);
                    }
                    self.number(&format!("{va}.nu12"), o.get("nu12"), false);
                } else {
                    self.only(&va, &o, &["E", "G", "nu", "rho", "note"]);
                    self.number(&format!("{va}.E"), o.get("E"), true);
                    self.number(&format!("{va}.nu"), o.get("nu"), false);
                }
                self.number(&format!("{va}.rho"), o.get("rho"), false);
            }
            "material.approved" => {
                for (label, entry) in &o {
                    let ea = format!("{va}.{label}");
                    let Some(eo) = self.object(&ea, entry).cloned() else { continue };
                    self.only(&ea, &eo, &["cards", "note"]);
                    match eo.get("cards").and_then(Value::as_array) {
                        Some(cards) if !cards.is_empty() => {
                            cards.iter().enumerate().for_each(|(i, c)| self.card(&format!("{ea}.cards[{i}]"), Some(c)))
                        }
                        _ => self.bad(&format!("{ea}.cards"), "is missing or empty"),
                    }
                }
            }
            "section.layup" => {
                self.only(&va, &o, &["plies", "zones", "reference", "offset_mm", "orientation", "total_mm"]);
                match o.get("zones") {
                    Some(Value::Array(zones)) => {
                        for (i, z) in zones.iter().enumerate() {
                            let za = format!("{va}.zones[{i}]");
                            let Some(zo) = self.object(&za, z).cloned() else { continue };
                            self.only(&za, &zo, &["name", "region", "plies"]);
                            self.text(&format!("{za}.name"), zo.get("name"));
                            match zo.get("region") {
                                Some(r) => self.selector(&format!("{za}.region"), r),
                                None => self.bad(&format!("{za}.region"), "is missing"),
                            }
                            self.plies(&za, zo.get("plies"));
                        }
                    }
                    Some(_) => self.bad(&format!("{va}.zones"), "is not a list"),
                    None => self.plies(&va, o.get("plies")),
                }
                self.reference(&format!("{va}.reference"), o.get("reference"));
                if o.contains_key("offset_mm") {
                    self.number(&format!("{va}.offset_mm"), o.get("offset_mm"), false);
                }
                self.orientation(&format!("{va}.orientation"), o.get("orientation"));
            }
            "section.shell" => {
                self.only(&va, &o, &["t_mm", "card", "reference", "offset_mm"]);
                self.number(&format!("{va}.t_mm"), o.get("t_mm"), true);
                self.card(&format!("{va}.card"), o.get("card"));
                self.reference(&format!("{va}.reference"), o.get("reference"));
            }
            "section.beam" => {
                self.only(&va, &o, &["shape", "dims_mm", "props", "card", "orientation", "derive"]);
                let shape = o.get("shape").and_then(Value::as_str).unwrap_or_default().to_string();
                if shape == "GENERAL" {
                    match o.get("props").and_then(Value::as_object).cloned() {
                        Some(p) => {
                            self.only(&format!("{va}.props"), &p, &["A", "I1", "I2", "J", "K1", "K2"]);
                            for k in ["A", "I1", "I2", "J"] {
                                self.number(&format!("{va}.props.{k}"), p.get(k), true);
                            }
                        }
                        None => self.bad(&format!("{va}.props"), "is missing (a GENERAL section's A, I1, I2, J)"),
                    }
                } else if let Some(dims) = beam_dims(&shape) {
                    match o.get("dims_mm").and_then(Value::as_object).cloned() {
                        Some(d) => {
                            self.only(&format!("{va}.dims_mm"), &d, dims);
                            for k in dims {
                                self.number(&format!("{va}.dims_mm.{k}"), d.get(*k), true);
                            }
                        }
                        // a section derived from geometry or a part's specification has no fixed dimensions
                        None if o.contains_key("derive") => {}
                        None => self.bad(&format!("{va}.dims_mm"), format!("is missing ({})", dims.join(", "))),
                    }
                } else {
                    self.bad(&format!("{va}.shape"), "is not ROD, BAR, TUBE, I, BOX or GENERAL");
                }
                if let Some(c) = o.get("card") {
                    self.card(&format!("{va}.card"), Some(c));
                }
                if o.contains_key("orientation") {
                    self.orientation(&format!("{va}.orientation"), o.get("orientation"));
                }
            }
            "connection.recipe" => {
                self.only(&va, &o, &["recipe", "per_case", "placement", "measures"]);
                match o.get("recipe").and_then(Value::as_array) {
                    Some(steps) if !steps.is_empty() => {
                        for (i, s) in steps.iter().enumerate() {
                            self.recipe_step(&format!("{va}.recipe[{i}]"), s);
                        }
                    }
                    _ => self.bad(&format!("{va}.recipe"), "is missing or empty"),
                }
                if let Some(ms) = o.get("measures").and_then(Value::as_object).cloned() {
                    for (n, m) in &ms {
                        self.measure(&format!("{va}.measures.{n}"), m);
                    }
                }
            }
            "support.spc" => {
                self.only(&va, &o, &["dof", "at", "per_case", "count_rule"]);
                if !o.get("dof").and_then(Value::as_str).is_some_and(digits) {
                    self.bad(&format!("{va}.dof"), "is not degrees of freedom 1 to 6");
                }
                match o.get("at") {
                    Some(s) => self.selector(&format!("{va}.at"), s),
                    None => self.bad(&format!("{va}.at"), "is missing"),
                }
            }
            "gate.metric" => {
                self.only(&va, &o, &["check", "metrics", "definition", "pass"]);
                let mut list: Vec<(String, Value)> = Vec::new();
                if let Some(c) = o.get("check") {
                    list.push((format!("{va}.check"), c.clone()));
                }
                if let Some(ms) = o.get("metrics").and_then(Value::as_array) {
                    list.extend(ms.iter().enumerate().map(|(i, m)| (format!("{va}.metrics[{i}]"), m.clone())));
                }
                if list.is_empty() {
                    self.bad(&va, "a gate.metric rule has a `check` or `metrics`");
                }
                for (ca, c) in list {
                    self.check_entry(&ca, &c);
                }
            }
            "ask" => self.ask(&va, &o),
            _ => {}
        }
    }

    fn recipe_step(&mut self, sa: &str, s: &Value) {
        let Some(so) = self.object(sa, s).cloned() else { return };
        self.only(sa, &so, &["step", "element", "from", "to", "dof", "release", "section", "material", "terms", "only_cases", "how"]);
        if !matches!(so.get("element").and_then(Value::as_str), Some("RBE2" | "RBE3" | "CBEAM" | "MPC" | "SPC1" | "CONM2" | "shared_nodes")) {
            self.bad(&format!("{sa}.element"), "is not RBE2, RBE3, CBEAM, MPC, SPC1, CONM2 or shared_nodes");
        }
        for k in ["from", "to"] {
            if let Some(sel) = so.get(k) {
                self.selector(&format!("{sa}.{k}"), sel);
            }
        }
        if let Some(d) = so.get("dof")
            && !d.as_str().is_some_and(digits)
        {
            self.bad(&format!("{sa}.dof"), "is not degrees of freedom 1 to 6 (\"123456\")");
        }
        if let Some(r) = so.get("release") {
            match r.as_object() {
                Some(ro) => {
                    let ro = ro.clone();
                    self.only(&format!("{sa}.release"), &ro, &["pa", "pb"]);
                    for (k, d) in &ro {
                        if !d.as_str().is_some_and(digits) {
                            self.bad(&format!("{sa}.release.{k}"), "is not degrees of freedom 1 to 6");
                        }
                    }
                    if !ro.is_empty() {
                        self.unimplemented(&format!("{sa}.release"), "a beam end release");
                    }
                }
                None => self.bad(&format!("{sa}.release"), "is not {pa?, pb?} (the released degrees of freedom at each end)"),
            }
        }
        if let Some(t) = so.get("terms")
            && t.get("form").and_then(Value::as_str) != Some("rigid_arm")
        {
            self.bad(&format!("{sa}.terms"), "is not {form: rigid_arm} (the lever arms from the two points)");
        }
        if let Some(r) = so.get("section").and_then(Value::as_str)
            && !self.rule_of_kind(r, &["section."])
        {
            self.bad(&format!("{sa}.section"), format!("`{r}` is not a section rule"));
        }
        if let Some(r) = so.get("material") {
            self.card(&format!("{sa}.material"), Some(r));
        }
    }

    fn ask(&mut self, va: &str, o: &Map<String, Value>) {
        self.only(va, o, &["blocking", "trigger", "question", "answers", "record"]);
        if !o.get("blocking").is_some_and(Value::is_boolean) {
            self.bad(&format!("{va}.blocking"), "is not true or false");
        }
        let Some(trigger) = o.get("trigger").and_then(Value::as_object).cloned() else {
            self.bad(&format!("{va}.trigger"), "is missing");
            return;
        };
        let ta = format!("{va}.trigger");
        self.only(&ta, &trigger, &["for", "expr", "measures"]);
        let mut vars: BTreeSet<String> = BTreeSet::new();
        if let Some(f) = trigger.get("for") {
            match f.as_object() {
                Some(fo) => {
                    for (var, domain) in fo {
                        vars.insert(var.clone());
                        match domain.as_str() {
                            Some("steps") => {}
                            Some(p) if self.resolves(p) => {}
                            _ => self.bad(&format!("{ta}.for.{var}"), "is not `steps` or a projects path that names data"),
                        }
                    }
                }
                None => self.bad(&format!("{ta}.for"), "is not an object of variable → domain"),
            }
        }
        let mut measures: BTreeSet<String> = BTreeSet::new();
        if let Some(ms) = trigger.get("measures").and_then(Value::as_object) {
            for (n, m) in ms {
                measures.insert(n.clone());
                self.measure(&format!("{ta}.measures.{n}"), m);
            }
        }
        match trigger.get("expr").and_then(Value::as_str).map(expr::parse) {
            Some(Ok(e)) => {
                let mut used = Vec::new();
                expr::names(&e, &mut used);
                for (name, called) in used {
                    let root = name[0].as_str();
                    let ok = if called {
                        matches!(root, "abs" | "min" | "max") || measures.contains(root)
                    } else {
                        vars.contains(root)
                            || measures.contains(root)
                            || (root == "params" && name.len() == 2 && self.doc.get("params").and_then(|p| p.get(&name[1])).is_some())
                            || (root == "projects" && self.resolves(&name.join(".")))
                    };
                    if !ok {
                        self.bad(
                            &format!("{ta}.expr"),
                            format!("`{}` is not a `for` variable, a measure, a params key or projects data", name.join(".")),
                        );
                    }
                }
            }
            Some(Err(why)) => self.bad(&format!("{ta}.expr"), why),
            None => self.bad(&format!("{ta}.expr"), "is missing"),
        }
        match o.get("answers").and_then(Value::as_array) {
            Some(answers) if !answers.is_empty() => {
                for (i, a) in answers.iter().enumerate() {
                    let aa = format!("{va}.answers[{i}]");
                    let Some(ao) = self.object(&aa, a).cloned() else { continue };
                    self.only(&aa, &ao, &["value", "label", "action"]);
                    self.text(&format!("{aa}.value"), ao.get("value"));
                    self.text(&format!("{aa}.label"), ao.get("label"));
                    let action = ao.get("action").and_then(Value::as_str).unwrap_or_default().to_string();
                    let ok = match action.split_once(':') {
                        Some(("apply" | "apply_per_case", id)) => self.doc_has_rule(id),
                        Some(("update_table", key)) => !key.is_empty(),
                        None => matches!(action.as_str(), "skip" | "hold"),
                        _ => false,
                    };
                    if !ok {
                        self.bad(
                            &format!("{aa}.action"),
                            format!(
                                "`{action}` is not apply:<rule>, apply_per_case:<rule>, skip, update_table:<key> or hold (with an existing rule)"
                            ),
                        );
                    }
                }
            }
            _ => self.bad(&format!("{va}.answers"), "is missing or empty"),
        }
        self.text(&format!("{va}.question"), o.get("question"));
    }

    /// The fields every rule has; `historic` for a former version kept in a rule's `history`.
    fn general(&mut self, at: &str, o: &Map<String, Value>, historic: bool) -> String {
        let id = o.get("id").and_then(Value::as_str).unwrap_or_default();
        if !historic && id != at {
            self.bad(&format!("{at}.id"), format!("`{id}` is not its path `{at}`"));
        } else if historic && !id.contains('~') {
            self.bad(&format!("{at}.id"), "a former version's id is `<id>~<YYYY-MM-DD>`");
        }
        let status = o.get("status").and_then(Value::as_str).unwrap_or_default().to_string();
        if !matches!(status.as_str(), "approved" | "open" | "superseded") {
            self.bad(&format!("{at}.status"), "is not approved, open or superseded");
        }
        if historic && status != "superseded" {
            self.bad(&format!("{at}.status"), "a former version is superseded");
        }
        if !matches!(o.get("authority").and_then(Value::as_str), Some("customer" | "engineer_deck" | "internal")) {
            self.bad(&format!("{at}.authority"), "is not customer, engineer_deck or internal");
        }
        if !o.get("since").and_then(Value::as_str).is_some_and(iso_date) {
            self.bad(&format!("{at}.since"), "is not an ISO date (YYYY-MM-DD)");
        }
        self.text(&format!("{at}.text"), o.get("text"));
        self.provenance(at, o.get("provenance"));
        if status == "open" {
            self.text(&format!("{at}.question"), o.get("question"));
            if !matches!(o.get("open_with").and_then(Value::as_str), Some("customer" | "internal")) {
                self.bad(&format!("{at}.open_with"), "is not customer or internal");
            }
            match o.get("while_open").and_then(Value::as_str) {
                Some("apply_default_and_disclose") => {
                    if o.get("default").is_none() {
                        self.bad(&format!("{at}.default"), "is missing (apply_default_and_disclose applies it)");
                    }
                }
                Some("stop_and_ask" | "skip") => {}
                _ => self.bad(&format!("{at}.while_open"), "is not apply_default_and_disclose, stop_and_ask or skip"),
            }
        }
        if status == "superseded" && !historic {
            match o.get("superseded_by").and_then(Value::as_str) {
                Some(by) if self.doc_has_rule(by) => {}
                Some(by) => self.bad(&format!("{at}.superseded_by"), format!("`{by}` is not a rule")),
                None => self.bad(&format!("{at}.superseded_by"), "is missing"),
            }
        }
        status
    }

    fn rule(&mut self, section: &str, key: &str, v: &Value, historic: bool) {
        let at = format!("{section}.{key}");
        let Some(o) = self.object(&at, v).cloned() else { return };
        self.only(&at, &o, &GENERAL);
        let status = self.general(&at, &o, historic);
        let kind = o.get("kind").and_then(Value::as_str).map(str::to_string);
        if let Some(a) = o.get("applies_to") {
            match a.as_object() {
                Some(ao) => {
                    let ao = ao.clone();
                    self.only(&format!("{at}.applies_to"), &ao, &["roles", "parts", "projects"]);
                    for r in ao.get("roles").and_then(Value::as_array).into_iter().flatten() {
                        if !r.as_str().is_some_and(|r| self.roles.contains(r)) {
                            self.bad(&format!("{at}.applies_to.roles"), format!("{r} is not a key of roles"));
                        }
                    }
                }
                None => self.bad(&format!("{at}.applies_to"), "is not an object"),
            }
        }
        if let Some(c) = o.get("check") {
            self.check_entry(&format!("{at}.check"), c);
        }
        if let Some(k) = &kind {
            if !KINDS.contains(&k.as_str()) {
                self.bad(&format!("{at}.kind"), format!("`{k}` is not a kind ({})", KINDS.join(", ")));
            } else if status != "superseded" {
                self.applied = status == "approved";
                self.value(&at, k, o.get("value"));
                self.applied = true;
            }
        }
        if let Some(h) = o.get("history") {
            match h.as_array() {
                Some(list) => list.iter().enumerate().for_each(|(i, old)| self.rule(section, &format!("{key}.history[{i}]"), old, true)),
                None => self.bad(&format!("{at}.history"), "is not a list"),
            }
        }
        if !historic {
            self.rules.insert(at, (section.to_string(), status, kind));
        }
    }

    /// A model's project data: tables `{columns, rows}` (rules, with the general fields) or other
    /// data.
    fn projects(&mut self, v: &Value) {
        let Some(models) = self.object("projects", v).cloned() else { return };
        for (model, data) in &models {
            let ma = format!("projects.{model}");
            let Some(tables) = self.object(&ma, data).cloned() else { continue };
            for (name, t) in &tables {
                let ta = format!("{ma}.{name}");
                let Some(to) = t.as_object() else { continue };
                if !(to.contains_key("columns") || to.contains_key("rows")) {
                    continue;
                }
                let mut allowed: Vec<&str> = GENERAL.to_vec();
                allowed.extend(["columns", "rows"]);
                self.only(&ta, to, &allowed);
                if to.contains_key("status") {
                    self.general(&ta, to, false);
                }
                let columns = to.get("columns").and_then(Value::as_array).map(Vec::len);
                match (columns, to.get("rows").and_then(Value::as_array)) {
                    (Some(n), Some(rows)) if n > 0 => {
                        for (i, row) in rows.iter().enumerate() {
                            if row.as_array().map(Vec::len) != Some(n) {
                                self.bad(&format!("{ta}.rows[{i}]"), format!("is not a row of {n} values"));
                            }
                        }
                    }
                    _ => self.bad(&ta, "a table has `columns` (names) and `rows` (lists of as many values)"),
                }
            }
        }
    }
}

/// Check a caliber document: every problem at once (each with its JSON path), or its index and
/// warnings.
pub fn validate(doc: &Value) -> Result<Checked, Vec<String>> {
    let mut c = Check {
        doc,
        problems: Vec::new(),
        warnings: Vec::new(),
        sources: BTreeSet::new(),
        rules: BTreeMap::new(),
        roles: BTreeSet::new(),
        applied: true,
    };
    let Some(top) = doc.as_object() else {
        return Err(vec!["the document is not a JSON object".into()]);
    };
    match top.get("schema").and_then(Value::as_str) {
        Some(SCHEMA) => {}
        Some(other) => return Err(vec![format!("schema: `{other}` is not {SCHEMA}, the version this engine reads")]),
        None => return Err(vec![format!("schema: missing (this engine reads {SCHEMA})")]),
    }
    for k in top.keys() {
        if !TOP.contains(&k.as_str()) {
            c.bad(k, "is not a section of a caliber (unknown keys are refused)");
        }
    }
    match top.get("meta") {
        Some(m) => c.meta(m),
        None => c.bad("meta", "is missing"),
    }
    if let Some(r) = top.get("roles").and_then(Value::as_object) {
        c.roles = r.keys().cloned().collect();
    }
    if let Some(p) = top.get("projects") {
        c.projects(p);
    }
    for section in SECTIONS {
        let Some(s) = top.get(section) else { continue };
        let Some(o) = c.object(section, s).cloned() else { continue };
        for (key, rule) in &o {
            c.rule(section, key, rule, false);
        }
    }
    match top.get("history") {
        Some(Value::Array(list)) => {
            for (i, h) in list.iter().enumerate() {
                let at = format!("history[{i}]");
                let Some(ho) = c.object(&at, h).cloned() else { continue };
                c.only(&at, &ho, &["date", "source", "ref", "keys", "note"]);
                if !ho.get("date").and_then(Value::as_str).is_some_and(iso_date) {
                    c.bad(&format!("{at}.date"), "is not an ISO date");
                }
                match ho.get("source").and_then(Value::as_str) {
                    Some(s) if c.sources.contains(s) => {}
                    _ => c.bad(&format!("{at}.source"), "is not in meta.sources"),
                }
                for k in ho.get("keys").and_then(Value::as_array).into_iter().flatten() {
                    if !k.as_str().is_some_and(|k| c.doc_has_rule(k.split('~').next().unwrap_or(k))) {
                        c.bad(&format!("{at}.keys"), format!("{k} is not a rule"));
                    }
                }
            }
        }
        Some(_) => c.bad("history", "is not a list"),
        None => {}
    }
    if c.problems.is_empty() { Ok(Checked { rules: c.rules, warnings: c.warnings }) } else { Err(c.problems) }
}

/// Read a caliber from `caliber.json` bytes or a zip holding `caliber.json` (and `SKILL.md`):
/// the document, the sha256 of its `caliber.json` and the skill text.
pub fn read(bytes: &[u8]) -> Result<(Value, String, Option<String>), String> {
    if bytes.starts_with(b"PK") {
        let mut zip = zip::ZipArchive::new(std::io::Cursor::new(bytes)).map_err(|e| format!("not a readable zip: {e}"))?;
        // each part read up to the file cap, so a small zip cannot inflate without bound
        let mut take = |name: &str| -> Option<Vec<u8>> {
            let f = zip.by_name(name).ok()?;
            let mut out = Vec::new();
            std::io::Read::read_to_end(&mut std::io::Read::take(f, MAX_PART + 1), &mut out).ok()?;
            (out.len() as u64 <= MAX_PART).then_some(out)
        };
        let json = take("caliber.json").ok_or("the zip has no caliber.json")?;
        let skill = take("SKILL.md").map(|b| String::from_utf8_lossy(&b).into_owned());
        let doc = serde_json::from_slice(&json).map_err(|e| format!("caliber.json: {e}"))?;
        return Ok((doc, fieldcraft_io::sha256_hex(&json), skill));
    }
    let doc = serde_json::from_slice(bytes).map_err(|e| format!("caliber.json: {e}"))?;
    Ok((doc, fieldcraft_io::sha256_hex(bytes), None))
}

#[cfg(test)]
pub(crate) mod tests;
