//! Flat model-data import, designed from the public Abaqus keyword reference.
//!
//! Syntax: Dassault Systemes, *Abaqus 2017 Analysis User's Guide*, "Input syntax rules", and the
//! *NODE, *ELEMENT, *NSET, *ELSET, *SURFACE, *MATERIAL, *ELASTIC, *DENSITY, section,
//! *ORIENTATION, *DISTRIBUTION and *DISTRIBUTION TABLE entries of the *Abaqus 2017 Keywords
//! Reference Guide* (layered shells: "Using a shell section integrated during the analysis to
//! define the section behavior", *Abaqus Analysis User's Guide* §29.6.5). Material scope: *Abaqus 2025 Materials Guide*,
//! "Material data definition".
//! Only original handwritten or FieldCraft-writer-generated decks are used in tests.
//! The model-data reader does not import assembly, includes, raw-keyword passthrough, or history;
//! [`read_analysis_limited`] adds the writer's supported linear history. Numbers in a deck have no
//! intrinsic units: callers choose a consistent preset; the model stores SI.
//! Recognized material behaviors keep the active material even when their data are reported
//! unread. Other model options and unrecognized keywords end that context.
//! CPEG sections name their reference node (`REF NODE=`), which becomes a reference point; SAX
//! sections take an odd Simpson point count of at least three, which a closed-form section equals
//! (*SOLID SECTION, *SHELL SECTION; Analysis User's Guide 2016 §28.1.3, §29.6.9).

mod constraints;
mod history;
mod lex;
mod types;

use crate::Result;
use fieldcraft_model::progress;
use fieldcraft_model::units::{Preset, Quantity};
use fieldcraft_model::{
    BeamProfile, DisplaySystem, Elastic, ElementEdge, ElementFace, Material, MaterialAxis, Model, Ply, ReferencePoint, Section, SectionKind, Set,
};
use lex::{Block, canonical, error, fields, unquote};
use std::collections::{BTreeMap, BTreeSet};
use types::{Family, Type};

/// Maximum accepted deck size (512 MiB, the hard cap for hostile input): a finite-element model
/// of a few million elements is a deck of this order. The text is read once and the lexer
/// borrows its lines, so the peak is roughly two to three times this before the model is built.
/// Only decks use it: other readers keep their own caps.
pub const MAX_INPUT_BYTES: usize = 512 * 1024 * 1024;
/// Maximum number of keyword and data records, bounding the lexer before any model data is
/// built. A mesh line is about 40 bytes, so a deck at [`MAX_INPUT_BYTES`] holds about 13 million
/// records; each costs 24 bytes of borrowed row.
pub const MAX_RECORDS: usize = 16_000_000;
pub const MAX_UNKNOWN_SHOWN: usize = 100;
const MAX_SET_DEPTH: usize = 128;
/// Constant properties/sections need at most ten entries today; bound before collecting data.
const MAX_PROPERTY_VALUES: usize = 32;
/// Integration points of a shell section when the data omit them (Abaqus Keywords Reference,
/// `*SHELL SECTION`: the default is five, with Simpson's rule).
const DEFAULT_SHELL_POINTS: f64 = 5.0;
/// Initial length between the bounding planes of a generalized plane strain section when the
/// data omit it: one unit (Abaqus Analysis User's Guide, §28.1.3), in the deck's own units.
const DEFAULT_GPS_LENGTH: f64 = 1.0;

/// An unread option; line is its original one-based physical keyword line.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct Unknown {
    pub keyword: String,
    pub line: usize,
}

/// A model-level coordinate transform stays out of the model, but history import must know
/// which node labels it covers before it maps local concentrated loads or boundary data.
#[derive(Debug, Clone, PartialEq, Eq)]
pub(crate) struct TransformRecord {
    pub line: usize,
    pub target: Option<String>,
}

/// A new model. The result of [`read_limited`] has no history; the analysis variant adds the
/// supported linear steps. Unknown output is bounded; `unknown_count` counts all options.
#[derive(Debug, Clone)]
pub struct Read {
    pub model: Model,
    pub unknown: Vec<Unknown>,
    pub(crate) unknown_all: Vec<Unknown>,
    pub unknown_count: usize,
    pub warnings: Vec<String>,
    /// Deck names that had to change to be legal model names: (as written, as imported).
    pub renamed: Vec<(String, String)>,
    pub(crate) transforms: Vec<TransformRecord>,
    /// Node-set names (upper case) that hold generalized plane strain reference nodes, mapped to
    /// those reference nodes' labels (sorted).
    pub(crate) reference_sets: BTreeMap<String, Vec<u32>>,
}

/// Storage and work bounds, checked before each node, element or set member is stored. A host
/// with a smaller budget passes its own, so a small file cannot request an enormous model or
/// set expansion.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Limits {
    pub nodes: usize,
    pub elements: usize,
    /// Global cap on set and surface memberships and on set expansion work, not per set.
    pub members: usize,
}

impl Default for Limits {
    fn default() -> Self {
        Self { nodes: fieldcraft_model::MAX_NODES, elements: fieldcraft_model::MAX_ELEMENTS, members: fieldcraft_model::MAX_ELEMENTS }
    }
}

/// Read a deck whose numbers are explicitly interpreted in SI.
pub fn read(text: &str) -> Result<Read> {
    read_in(text, Preset::MKgS)
}

/// Read a deck in the caller's chosen consistent units, converting each quantity at insertion.
pub fn read_in(text: &str, preset: Preset) -> Result<Read> {
    read_limited(text, preset, Limits::default())
}

/// [`read_in`] within the caller's storage and work bounds.
pub fn read_limited(text: &str, preset: Preset, limits: Limits) -> Result<Read> {
    parse(text, preset, limits)
}

/// Read model data and the linear history written by the Abaqus writer: static, frequency and
/// buckling steps, their boundary conditions and concentrated loads. A history mapping problem
/// leaves that step and subsequent steps in the unread-keyword report with a warning; it does not
/// turn an otherwise readable model into an error or partially mutate it.
pub fn read_analysis_limited(text: &str, preset: Preset, limits: Limits) -> Result<Read> {
    let mut read = parse(text, preset, limits)?;
    history::import(text, &mut read, preset, limits)?;
    Ok(read)
}

/// Cooperate with the host without a thread-local lookup for every small token.
fn check_work(index: usize) -> Result<()> {
    if index.is_multiple_of(256) {
        progress::check()?;
    }
    Ok(())
}

fn number(s: &str, line: usize) -> Result<f64> {
    let value = s.replace(['d', 'D'], "E").parse::<f64>().map_err(|_| error(line, format!("invalid number `{s}`")))?;
    if !value.is_finite() {
        return Err(error(line, format!("non-finite number `{s}`")));
    }
    Ok(value)
}
fn label(s: &str, line: usize) -> Result<u32> {
    let n = s.parse::<u32>().map_err(|_| error(line, format!("invalid label `{s}`")))?;
    if n == 0 || n > fieldcraft_model::MAX_LABEL {
        return Err(error(line, format!("label {n} is outside 1..={}", fieldcraft_model::MAX_LABEL)));
    }
    Ok(n)
}
/// A name as Abaqus wrote it, made legal for the model: a letter, then letters, digits, `_` or
/// `-`, at most 64 characters. Anything else (Abaqus allows spaces, `;`, `/`, …) becomes `_`, a
/// name that does not start with a letter gets an `N` in front, an over-long one is cut. The
/// original is kept in [`Renames`] so the reply can say which model name each deck name became.
fn legal_name(name: &str) -> String {
    if fieldcraft_model::check_name("imported", name).is_ok() {
        return name.to_string();
    }
    let mut out = String::new();
    for c in name.trim().chars() {
        out.push(if c.is_ascii_alphanumeric() || c == '_' || c == '-' { c } else { '_' });
    }
    while out.contains("__") {
        out = out.replace("__", "_");
    }
    let out = out.trim_matches(['_', '-']).to_string();
    let mut out = if out.chars().next().is_some_and(|c| c.is_ascii_alphabetic()) { out } else { format!("N{out}") };
    out.truncate(fieldcraft_model::MAX_NAME_LEN);
    if out.is_empty() { out = "N".to_string(); }
    out
}

/// The deck's names that had to change, and which legal name each one holds, so two different
/// deck names cannot silently become one model name.
#[derive(Debug, Default)]
pub(crate) struct Renames {
    /// legal name → the deck name it came from.
    origin: std::cell::RefCell<BTreeMap<String, String>>,
    /// (deck name, legal name) in first-seen order.
    pub changed: std::cell::RefCell<Vec<(String, String)>>,
}

impl Renames {
    fn legal(&self, raw: &str, line: usize) -> Result<String> {
        let name = legal_name(raw);
        let mut origin = self.origin.borrow_mut();
        if let Some(old) = origin.get(&name) {
            if old != raw {
                return Err(error(line, format!("deck names `{old}` and `{raw}` both become `{name}`; rename one of them in the deck")));
            }
        } else {
            if name != raw {
                self.changed.borrow_mut().push((raw.to_string(), name.clone()));
            }
            origin.insert(name.clone(), raw.to_string());
        }
        Ok(name)
    }
}

fn named(value: &str, line: usize, renames: &Renames) -> Result<String> {
    let name = unquote(value, line)?;
    renames.legal(&name, line)
}
fn key(value: &str, line: usize, renames: &Renames) -> Result<String> {
    Ok(named(value, line, renames)?.to_ascii_uppercase())
}
fn row_fields(text: &str, line: usize) -> Result<Vec<String>> {
    let mut values = fields(text, line)?;
    while values.last().is_some_and(|s| s.is_empty()) {
        values.pop();
    }
    Ok(values)
}
fn values(block: &Block<'_>) -> Result<Vec<f64>> {
    let mut out = Vec::new();
    for (index, row) in block.rows.iter().enumerate() {
        check_work(index)?;
        for token in row_fields(row.text, row.line)? {
            if out.len() >= MAX_PROPERTY_VALUES {
                return Err(error(row.line, "constant property/section exceeds 32 numeric entries"));
            }
            out.push(number(&token, row.line)?);
        }
    }
    Ok(out)
}
fn quantity(units: &DisplaySystem, q: Quantity, value: f64, line: usize) -> Result<f64> {
    units.to_si(q, value).map_err(|e| error(line, e.to_string()))
}
fn name_entry(names: &mut BTreeMap<String, String>, name: &str, line: usize) -> Result<String> {
    let canonical = name.to_ascii_uppercase();
    if let Some(old) = names.get(&canonical) {
        if old != name {
            return Err(error(line, format!("names `{old}` and `{name}` differ only in case")));
        }
    } else {
        if names.len() >= fieldcraft_model::MAX_DEFINITIONS {
            return Err(error(line, "definition limit reached"));
        }
        names.insert(canonical.clone(), name.to_string());
    }
    Ok(canonical)
}

#[derive(Debug, Clone)]
enum Member {
    Label(u32, usize),
    Ref(String, usize),
}
#[derive(Default)]
struct RawSet {
    members: Vec<Member>,
    line: usize,
}
struct ElementRecord {
    label: u32,
    typ: Type,
    nodes: Vec<u32>,
    line: usize,
}
struct Surface {
    name: String,
    line: usize,
    rows: Vec<(String, String, usize)>,
}
/// One ply of `*SHELL SECTION, COMPOSITE`, in the deck's numbers.
struct PlyRecord {
    thickness: f64,
    points: u32,
    material: String,
    angle: f64,
    line: usize,
}
struct CompositeRecord {
    set: String,
    plies: Vec<PlyRecord>,
    offset: f64,
    orientation: Option<String>,
    line: usize,
}
/// Where an `*ORIENTATION` takes its local 1-direction from.
enum OrientationSource {
    Axis([f64; 3]),
    Distribution(String),
}
struct OrientationRecord {
    source: OrientationSource,
    /// The additional rotation about the shell normal, in degrees.
    rotation: f64,
    line: usize,
}
/// An element distribution of directions: its table, the default line and one direction per element.
#[derive(Default)]
struct DistributionRecord {
    table: String,
    default: Option<[f64; 3]>,
    elements: BTreeMap<u32, [f64; 3]>,
    line: usize,
}

/// A shell OFFSET: a fraction of the thickness, or SPOS / SNEG (the positive / negative surface).
fn shell_offset(raw: Option<&str>, line: usize) -> Result<f64> {
    match raw.map(canonical).as_deref() {
        None => Ok(0.0),
        Some("SPOS") => Ok(0.5),
        Some("SNEG") => Ok(-0.5),
        Some(v) => number(v, line),
    }
}

struct SectionRecord {
    set: String,
    material: String,
    keyword: String,
    params: BTreeMap<String, Option<String>>,
    values: Vec<f64>,
    line: usize,
}

fn append_member(set: &mut RawSet, member: Member, budget: &mut usize, limit: usize, line: usize) -> Result<()> {
    *budget = budget.saturating_add(1);
    check_work(*budget)?;
    if *budget > limit {
        return Err(error(line, "expanded set member limit reached"));
    }
    set.members.push(member);
    Ok(())
}

fn expand(
    name: &str,
    raw: &BTreeMap<String, RawSet>,
    cache: &mut BTreeMap<String, Vec<u32>>,
    active: &mut BTreeSet<String>,
    depth: usize,
    work: &mut usize,
    limit: usize,
    line: usize,
) -> Result<Vec<u32>> {
    progress::check()?;
    if depth > MAX_SET_DEPTH {
        return Err(error(line, "set nesting limit reached"));
    }
    if let Some(found) = cache.get(name) {
        *work = work.saturating_add(found.len());
        if *work > limit {
            return Err(error(line, "set expansion work limit reached"));
        }
        return Ok(found.clone());
    }
    let definition = raw.get(name).ok_or_else(|| error(line, format!("missing set `{name}`")))?;
    if !active.insert(name.to_string()) {
        return Err(error(line, format!("set `{name}` contains a reference cycle")));
    }
    let mut out = BTreeSet::new();
    for (index, member) in definition.members.iter().enumerate() {
        check_work(index)?;
        match member {
            Member::Label(value, at) => {
                *work = work.saturating_add(1);
                if *work > limit {
                    return Err(error(*at, "set expansion work limit reached"));
                }
                out.insert(*value);
            }
            Member::Ref(other, at) => {
                for (index, label) in expand(other, raw, cache, active, depth + 1, work, limit, *at)?.into_iter().enumerate() {
                    check_work(index)?;
                    out.insert(label);
                }
            }
        }
        if out.len() > limit {
            return Err(error(definition.line, "expanded set member limit reached"));
        }
    }
    active.remove(name);
    let mut labels = Vec::with_capacity(out.len());
    for (index, label) in out.into_iter().enumerate() {
        check_work(index)?;
        labels.push(label);
    }
    let out = labels;
    *work = work.saturating_add(out.len());
    if *work > limit {
        return Err(error(line, "set expansion work limit reached"));
    }
    cache.insert(name.to_string(), out.clone());
    Ok(out)
}

/// Classification only: these options remain unread unless handled in `parse`. Keeping their
/// context does not import their physics. Unknown keywords still close the context, since an
/// extension could introduce a different scope. The list includes every material behavior our
/// writer emits, plus common mechanical and thermal behaviors from the public keyword reference.
fn material_behavior(keyword: &str) -> bool {
    matches!(
        keyword,
        "ELASTIC"
            | "DENSITY"
            | "HYPERELASTIC"
            | "PLASTIC"
            | "RATEDEPENDENT"
            | "SPECIFICHEAT"
            | "INELASTICHEATFRACTION"
            | "CONDUCTIVITY"
            | "EXPANSION"
            | "CREEP"
            | "VISCOELASTIC"
            | "DAMPING"
            | "DAMAGEINITIATION"
            | "DAMAGEEVOLUTION"
            | "DEPVAR"
            | "USERMATERIAL"
    )
}

/// Refuse a deck of `len` bytes when it is larger than `max` (a parameter, so tests need no
/// huge text).
fn check_input_size(len: usize, max: usize) -> Result<()> {
    if len > max {
        return Err(error(1, format!("input exceeds {} MiB", max >> 20)));
    }
    Ok(())
}

fn parse(text: &str, preset: Preset, limits: Limits) -> Result<Read> {
    let member_limit = limits.members;
    check_input_size(text.len(), MAX_INPUT_BYTES)?;
    let blocks = lex::blocks(text, MAX_RECORDS)?;
    let units = DisplaySystem::new(preset);
    let mut model = Model::default();
    model.set_display_units(Some(units.clone()));
    let renames = &Renames::default();
    let mut names = BTreeMap::new();
    let mut mat_names = BTreeMap::new();
    let mut materials: BTreeMap<String, (Material, usize)> = BTreeMap::new();
    let (mut nsets, mut elsets): (BTreeMap<String, RawSet>, BTreeMap<String, RawSet>) = (BTreeMap::new(), BTreeMap::new());
    let mut node_from_element_sets = Vec::new();
    let mut elements = Vec::new();
    let mut element_labels = BTreeSet::new();
    let mut surfaces = Vec::new();
    let mut sections = Vec::new();
    let mut composites = Vec::new();
    let mut laminae = BTreeSet::new();
    let mut orientations: BTreeMap<String, OrientationRecord> = BTreeMap::new();
    let mut tables: BTreeMap<String, (Vec<String>, usize)> = BTreeMap::new();
    let mut distributions: BTreeMap<String, DistributionRecord> = BTreeMap::new();
    let (mut unknown, mut unknown_all, mut unknown_count) = (Vec::new(), Vec::new(), 0usize);
    let mut transform_targets = Vec::new();
    // *INITIAL CONDITIONS, TYPE=TEMPERATURE rows: (node or set as written, value, line).
    let mut initial_temperatures: Vec<(String, f64, usize)> = Vec::new();
    // *SURFACE INTERACTION: name → (its friction, its line); the open one, and the pairs that use them.
    let mut interactions: BTreeMap<String, (fieldcraft_model::Friction, usize)> = BTreeMap::new();
    let mut interaction: Option<String> = None;
    let mut contact_pairs: Vec<(String, String, fieldcraft_model::Friction, usize)> = Vec::new();
    // The node coordinate system (`*SYSTEM`), couplings and equations, applied after the sets.
    let mut system: Option<constraints::Frame> = None;
    let (mut kinematic, mut equation_list) = (Vec::new(), Vec::new());
    let mut couplings: Vec<constraints::CouplingRecord> = Vec::new();
    let mut node_surfaces: BTreeMap<String, constraints::NodeSurface> = BTreeMap::new();
    // Whether the last block was a *COUPLING still waiting for its *KINEMATIC or *DISTRIBUTING.
    let mut open_coupling = false;
    let mut warnings = Vec::new();
    let (mut material, mut history) = (None, None);
    let mut budget = 0usize;
    for block in &blocks {
        progress::check()?;
        let k = block.keyword.as_str();
        let line = block.line;
        if ["INCLUDE", "PART", "ASSEMBLY", "INSTANCE", "ENDPART", "ENDASSEMBLY", "ENDINSTANCE"].contains(&k) {
            return Err(error(line, format!("*{k} is not supported by the flat model-data reader")));
        }
        if k == "STEP" {
            if history.is_some() {
                return Err(error(line, "nested *STEP is not valid; history is not imported"));
            }
            history = Some(line);
            material = None;
        }
        if k == "ENDSTEP" && history.is_none() {
            return Err(error(line, "*END STEP without an open *STEP"));
        }
        let ignored = history.is_some() || k == "ENDSTEP";
        if ignored {
            unknown_count += 1;
            let record = Unknown { keyword: k.to_string(), line };
            unknown_all.push(record.clone());
            if unknown.len() < MAX_UNKNOWN_SHOWN {
                unknown.push(record);
            }
            if k == "ENDSTEP" {
                history = None;
            }
            continue;
        }
        if k == "TRANSFORM" {
            let target = block.value("NSET").and_then(|value| unquote(value, line).ok()).map(|name| name.to_ascii_uppercase());
            transform_targets.push((line, target));
        }
        if k != "MATERIAL" && !material_behavior(k) {
            material = None;
        }
        if !matches!(k, "KINEMATIC" | "DISTRIBUTING") {
            open_coupling = false;
        }
        match k {
            "HEADING" => {
                block.only(&[])?;
            }
            "NODE" => {
                block.only(&["NSET", "SYSTEM"])?;
                if block.value("SYSTEM").is_some_and(|s| canonical(s) != "R") {
                    return Err(error(line, "*NODE coordinate-system transforms are unsupported; Cartesian SYSTEM=R only"));
                }
                let set = block.value("NSET").map(|s| named(s, line, renames)).transpose()?.map(|name| name_entry(&mut names, &name, line)).transpose()?;
                for (index, row) in block.rows.iter().enumerate() {
                    check_work(index)?;
                    let f = row_fields(row.text, row.line)?;
                    if f.is_empty() || f.len() > 4 {
                        return Err(error(row.line, "*NODE needs a label and up to three coordinates; omitted coordinates are zero"));
                    }
                    let l = label(f.first().map(String::as_str).unwrap_or_default(), row.line)?;
                    if model.node(l).is_some() {
                        return Err(error(row.line, format!("duplicate node {l}")));
                    }
                    if model.nodes().len() >= limits.nodes {
                        return Err(error(row.line, format!("node limit of {} reached", limits.nodes)));
                    }
                    let mut local = [0.; 3];
                    for (i, value) in f.iter().skip(1).enumerate() {
                        if let Some(x) = local.get_mut(i) {
                            *x = if value.is_empty() { 0. } else { number(value, row.line)? };
                        }
                    }
                    let given = system.map_or(local, |s| s.global(local));
                    let mut xyz = [0.; 3];
                    for (x, v) in xyz.iter_mut().zip(given) {
                        *x = quantity(&units, Quantity::Length, v, row.line)?;
                    }
                    model.set_node(l, xyz).map_err(|e| error(row.line, e.to_string()))?;
                    if let Some(name) = &set {
                        let raw = nsets.entry(name.clone()).or_default();
                        raw.line = line;
                        append_member(raw, Member::Label(l, row.line), &mut budget, member_limit, row.line)?;
                    }
                }
            }
            "ELEMENT" => {
                block.only(&["TYPE", "ELSET"])?;
                let typ = Type::parse(block.required("TYPE")?, line)?;
                let set = block.value("ELSET").map(|s| named(s, line, renames)).transpose()?.map(|name| name_entry(&mut names, &name, line)).transpose()?;
                let mut pending: Option<ElementRecord> = None;
                for (index, row) in block.rows.iter().enumerate() {
                    check_work(index)?;
                    let mut f = row_fields(row.text, row.line)?.into_iter();
                    if pending.is_none() {
                        let l = label(&f.next().unwrap_or_default(), row.line)?;
                        if !element_labels.insert(l) {
                            return Err(error(row.line, format!("duplicate element {l}")));
                        }
                        if element_labels.len() > limits.elements {
                            return Err(error(row.line, format!("element limit of {} reached", limits.elements)));
                        }
                        pending = Some(ElementRecord { label: l, typ, nodes: Vec::new(), line: row.line });
                    }
                    if let Some(e) = pending.as_mut() {
                        for n in f {
                            e.nodes.push(label(&n, row.line)?);
                            if e.nodes.len() > typ.kind.node_count() {
                                return Err(error(row.line, format!("element {} has too many nodes", e.label)));
                            }
                        }
                    }
                    if pending.as_ref().is_some_and(|e| e.nodes.len() == typ.kind.node_count()) {
                        if let Some(e) = pending.take() {
                            if let Some(name) = &set {
                                let raw = elsets.entry(name.clone()).or_default();
                                raw.line = line;
                                append_member(raw, Member::Label(e.label, e.line), &mut budget, member_limit, e.line)?;
                            }
                            elements.push(e);
                        }
                    } else if !row.text.ends_with(',') {
                        return Err(error(row.line, "unfinished element connectivity needs a trailing-comma continuation"));
                    }
                }
                if let Some(e) = pending {
                    return Err(error(e.line, format!("element {} has incomplete connectivity", e.label)));
                }
                if block.rows.is_empty() {
                    return Err(error(line, "*ELEMENT has no data"));
                }
            }
            "NSET" | "ELSET" => {
                block.only(if k == "NSET" { &["NSET", "GENERATE", "ELSET"] } else { &["ELSET", "GENERATE"] })?;
                let name = named(block.required(k)?, line, renames)?;
                let name = name_entry(&mut names, &name, line)?;
                if k == "NSET" && block.value("ELSET").is_some() {
                    if block.params.contains_key("GENERATE") || !block.rows.is_empty() {
                        return Err(error(line, "NSET from ELSET has no data or GENERATE"));
                    }
                    node_from_element_sets.push((name, key(block.required("ELSET")?, line, renames)?, line));
                    continue;
                }
                let raw = if k == "NSET" { nsets.entry(name).or_default() } else { elsets.entry(name).or_default() };
                raw.line = line;
                for (index, row) in block.rows.iter().enumerate() {
                    check_work(index)?;
                    let f = row_fields(row.text, row.line)?;
                    if block.params.contains_key("GENERATE") {
                        if f.len() < 2 || f.len() > 3 {
                            return Err(error(row.line, "GENERATE needs first,last,optional increment"));
                        }
                        let start = label(f.first().map(String::as_str).unwrap_or_default(), row.line)?;
                        let end = label(f.get(1).map(String::as_str).unwrap_or_default(), row.line)?;
                        let increment = f
                            .get(2)
                            .map(|s| {
                                let increment = s.parse::<u32>().map_err(|_| error(row.line, format!("invalid GENERATE increment `{s}`")))?;
                                if increment == 0 {
                                    return Err(error(row.line, "GENERATE increment must not be zero"));
                                }
                                if increment > fieldcraft_model::MAX_LABEL {
                                    return Err(error(row.line, format!("GENERATE increment exceeds {}", fieldcraft_model::MAX_LABEL)));
                                }
                                Ok(increment)
                            })
                            .transpose()?
                            .unwrap_or(1);
                        if end < start || (end - start) % increment != 0 {
                            return Err(error(row.line, "GENERATE needs an ascending exactly divisible range"));
                        }
                        let count = u64::from((end - start) / increment) + 1;
                        if count > member_limit.saturating_sub(budget) as u64 {
                            return Err(error(row.line, "GENERATE exceeds set member limit"));
                        }
                        for i in 0..count {
                            append_member(
                                raw,
                                Member::Label((u64::from(start) + i * u64::from(increment)) as u32, row.line),
                                &mut budget,
                                member_limit,
                                row.line,
                            )?;
                        }
                    } else {
                        for value in f {
                            let member = if value.bytes().next().is_some_and(|c| c.is_ascii_digit() || c == b'-' || c == b'+') {
                                Member::Label(label(&value, row.line)?, row.line)
                            } else {
                                Member::Ref(key(&value, row.line, renames)?, row.line)
                            };
                            append_member(raw, member, &mut budget, member_limit, row.line)?;
                        }
                    }
                }
            }
            "SURFACE" if block.value("TYPE").is_some_and(|t| canonical(t) == "NODE") => {
                block.only(&["TYPE", "NAME"])?;
                let name = key(block.required("NAME")?, line, renames)?;
                let mut rows = Vec::new();
                for (index, row) in block.rows.iter().enumerate() {
                    check_work(index)?;
                    let f = row_fields(row.text, row.line)?;
                    let weight = match f.get(1).map(String::as_str) {
                        None | Some("") => None,
                        Some(w) => Some(number(w, row.line)?),
                    };
                    match f.first().filter(|t| !t.is_empty()) {
                        Some(t) if f.len() <= 2 => rows.push((t.clone(), weight, row.line)),
                        _ => return Err(error(row.line, "a node surface line is a node or node set and an optional weight")),
                    }
                }
                if node_surfaces.insert(name, rows).is_some() {
                    return Err(error(line, "duplicate node surface"));
                }
            }
            "SURFACE" => {
                block.only(&["TYPE", "NAME"])?;
                if block.value("TYPE").is_some_and(|t| canonical(t) != "ELEMENT") {
                    unknown_count += 1;
                    let record = Unknown { keyword: k.to_string(), line };
                    unknown_all.push(record.clone());
                    if unknown.len() < MAX_UNKNOWN_SHOWN {
                        unknown.push(record);
                    }
                    if warnings.len() < MAX_UNKNOWN_SHOWN {
                        warnings.push(format!(
                            "line {line}: *SURFACE TYPE={} is unread; only element-based surfaces are imported",
                            block.value("TYPE").unwrap_or_default()
                        ));
                    }
                    continue;
                }
                let name = named(block.required("NAME")?, line, renames)?;
                name_entry(&mut names, &name, line)?;
                let mut rows = Vec::new();
                for (index, row) in block.rows.iter().enumerate() {
                    check_work(index)?;
                    let f = row_fields(row.text, row.line)?;
                    if f.len() != 2 {
                        return Err(error(row.line, "an element surface needs an element/set and face identifier"));
                    }
                    rows.push((f.first().cloned().unwrap_or_default(), canonical(f.get(1).map(String::as_str).unwrap_or_default()), row.line));
                }
                surfaces.push(Surface { name, line, rows });
            }
            "MATERIAL" => {
                block.only(&["NAME"])?;
                if !block.rows.is_empty() {
                    return Err(error(line, "*MATERIAL has no data lines"));
                }
                let name = named(block.required("NAME")?, line, renames)?;
                let name = name_entry(&mut mat_names, &name, line)?;
                if materials.insert(name.clone(), (Material::default(), line)).is_some() {
                    return Err(error(line, "duplicate material"));
                }
                material = Some(name);
            }
            "ELASTIC" | "DENSITY" => {
                let name = material.as_ref().ok_or_else(|| error(line, format!("*{k} outside a supported *MATERIAL block")))?;
                block.only(if k == "ELASTIC" { &["TYPE"] } else { &[] })?;
                let v = values(block)?;
                let m = materials.get_mut(name).ok_or_else(|| error(line, "missing active material"))?;
                if k == "DENSITY" {
                    if v.len() != 1 || m.0.density.is_some() {
                        return Err(error(line, "constant *DENSITY needs exactly one value and one definition"));
                    }
                    m.0.density = Some(quantity(&units, Quantity::Density, v.first().copied().unwrap_or_default(), line)?);
                } else {
                    if m.0.elastic.is_some() {
                        return Err(error(line, "duplicate *ELASTIC"));
                    }
                    let typ = canonical(block.value("TYPE").unwrap_or("ISOTROPIC"));
                    m.0.elastic = Some(match typ.as_str() {
                        "ISOTROPIC" if v.len() == 2 => Elastic::Isotropic {
                            young: quantity(&units, Quantity::Pressure, v.first().copied().unwrap_or_default(), line)?,
                            poisson: v.get(1).copied().unwrap_or_default(),
                        },
                        "ENGINEERINGCONSTANTS" if v.len() == 9 => {
                            let mut young = [0.; 3];
                            let mut poisson = [0.; 3];
                            let mut shear = [0.; 3];
                            for i in 0..3 {
                                if let Some(x) = young.get_mut(i) {
                                    *x = quantity(&units, Quantity::Pressure, v.get(i).copied().unwrap_or_default(), line)?;
                                }
                                if let Some(x) = poisson.get_mut(i) {
                                    *x = v.get(i + 3).copied().unwrap_or_default();
                                }
                                if let Some(x) = shear.get_mut(i) {
                                    *x = quantity(&units, Quantity::Pressure, v.get(i + 6).copied().unwrap_or_default(), line)?;
                                }
                            }
                            Elastic::EngineeringConstants { young, poisson, shear }
                        }
                        // E1, E2, ν12, G12, G13, G23 of a ply in plane stress. E3 = E2 and ν13 = ν23 = 0
                        // are placeholders a shell never uses (stable whenever the plane stress is).
                        "LAMINA" if v.len() == 6 => {
                            laminae.insert(name.clone());
                            let p = |i: usize| quantity(&units, Quantity::Pressure, v.get(i).copied().unwrap_or_default(), line);
                            Elastic::EngineeringConstants {
                                young: [p(0)?, p(1)?, p(1)?],
                                poisson: [v.get(2).copied().unwrap_or_default(), 0.0, 0.0],
                                shear: [p(3)?, p(4)?, p(5)?],
                            }
                        }
                        _ => return Err(error(line, format!("unsupported or incomplete constant *ELASTIC TYPE={typ}"))),
                    });
                }
            }
            "SURFACEINTERACTION" => {
                block.only(&["NAME"])?;
                let name = named(block.required("NAME")?, line, renames)?.to_ascii_uppercase();
                interaction = Some(name.clone());
                interactions.entry(name).or_insert((fieldcraft_model::Friction::default(), line));
            }
            "FRICTION" => {
                let name = interaction.clone().ok_or_else(|| error(line, "*FRICTION outside a *SURFACE INTERACTION"))?;
                block.only(&[])?;
                let v = values(block)?;
                if v.len() != 1 {
                    return Err(error(line, "*FRICTION: only the isotropic coefficient is read (one value per row)"));
                }
                if let Some(row) = interactions.get_mut(&name) {
                    row.0 = fieldcraft_model::Friction { static_coefficient: v[0], kinetic: None, decay: 0.0 };
                }
            }
            "SURFACEBEHAVIOR" => {
                let name = interaction.clone().ok_or_else(|| error(line, "*SURFACE BEHAVIOR outside a *SURFACE INTERACTION"))?;
                block.only(&["PRESSURE-OVERCLOSURE"])?;
                let law = canonical(block.value("PRESSURE-OVERCLOSURE").unwrap_or("HARD"));
                // The model's contact is an augmented-Lagrangian penalty: Abaqus's exponential,
                // linear or tabular pressure-overclosure is a different law, so it is refused
                // rather than silently swapped for a penalty.
                if law != "HARD" {
                    return Err(error(line, format!("*SURFACE BEHAVIOR PRESSURE-OVERCLOSURE={law} of interaction `{name}` is not read: the contact here is a penalty contact; use the default hard contact or remove the block")));
                }
            }
            "CONTACTPAIR" => {
                block.only(&["INTERACTION", "TYPE"])?;
                let typ = canonical(block.value("TYPE").unwrap_or("SURFACETOSURFACE"));
                if typ != "SURFACETOSURFACE" {
                    return Err(error(line, format!("*CONTACT PAIR TYPE={typ} is not read: surface-to-surface only")));
                }
                let interaction_name = named(block.required("INTERACTION")?, line, renames)?.to_ascii_uppercase();
                let (friction, at) = interactions.get(&interaction_name).cloned().ok_or_else(|| error(line, format!("*CONTACT PAIR names interaction `{interaction_name}`, which is not defined")))?;
                for row in &block.rows {
                    let f = row_fields(row.text, row.line)?;
                    if f.len() != 2 || f.iter().any(|v| v.is_empty()) {
                        return Err(error(row.line, "*CONTACT PAIR expects two element surfaces (secondary, main)"));
                    }
                    // Abaqus lists the slave surface first: it is the model's secondary.
                    let secondary = key(&f[0], row.line, renames)?;
                    let main = key(&f[1], row.line, renames)?;
                    contact_pairs.push((main, secondary, friction, at));
                }
            }
            "EXPANSION" => {
                let name = material.as_ref().ok_or_else(|| error(line, "*EXPANSION outside a supported *MATERIAL block"))?;
                block.only(&["TYPE", "ZERO"])?;
                let v = values(block)?;
                let m = materials.get_mut(name).ok_or_else(|| error(line, "missing active material"))?;
                let typ = canonical(block.value("TYPE").unwrap_or("ISO"));
                let thermal = m.0.thermal.get_or_insert_with(fieldcraft_model::Thermal::default);
                if thermal.expansion.is_some() {
                    return Err(error(line, "duplicate *EXPANSION"));
                }
                // ISO: one coefficient; ORTHO: three; a zero-reference temperature is in the deck's
                // units, the material's reference_temperature in kelvin.
                thermal.expansion = Some(match typ.as_str() {
                    "ISO" | "ISOTROPIC" if v.len() == 1 => fieldcraft_model::Directional::Isotropic(quantity(&units, Quantity::ThermalExpansion, v[0], line)?),
                    "ORTHO" | "ORTHOTROPIC" if v.len() == 3 => fieldcraft_model::Directional::Orthotropic([
                        quantity(&units, Quantity::ThermalExpansion, v[0], line)?,
                        quantity(&units, Quantity::ThermalExpansion, v[1], line)?,
                        quantity(&units, Quantity::ThermalExpansion, v[2], line)?,
                    ]),
                    _ => return Err(error(line, format!("*EXPANSION TYPE={typ} with {} values", v.len()))),
                });
                if let Some(zero) = block.value("ZERO").filter(|z| !z.is_empty()) {
                    thermal.reference_temperature = quantity(&units, Quantity::Temperature, number(zero, line)?, line)?;
                }
            }
            "INITIALCONDITIONS" => {
                block.only(&["TYPE", "SET", "FILE", "INPUT"])?;
                if block.params.contains_key("FILE") || block.params.contains_key("INPUT") {
                    return Err(error(line, "*INITIAL CONDITIONS from a file"));
                }
                if canonical(block.value("TYPE").unwrap_or_default()) != "TEMPERATURE" {
                    return Err(error(line, format!("*INITIAL CONDITIONS TYPE={}", block.value("TYPE").unwrap_or_default())));
                }
                let only = block.value("SET").filter(|s| !s.is_empty());
                for row in &block.rows {
                    let f = row_fields(row.text, row.line)?;
                    if f.len() != 2 {
                        return Err(error(row.line, "INITIAL CONDITIONS TEMPERATURE expects a node or node set and its temperature"));
                    }
                    let target = only.map(str::to_string).unwrap_or_else(|| f[0].clone());
                    let value = number(&f[1], row.line)?;
                    initial_temperatures.push((target, value, row.line));
                }
            }
            "SHELLSECTION" if block.params.contains_key("COMPOSITE") => {
                for (param, value) in &block.params {
                    let given = value.as_ref().is_some_and(|v| !v.is_empty());
                    match param.as_str() {
                        "COMPOSITE" if value.is_none() => {}
                        "ELSET" | "OFFSET" | "ORIENTATION" if given => {}
                        "CONTROLS" if given => warnings.push(format!(
                            "line {line}: *SHELL SECTION CONTROLS is not used: FieldCraft's shells are fully integrated MITC elements"
                        )),
                        _ => {
                            return Err(error(
                                line,
                                format!("*SHELL SECTION, COMPOSITE parameter {param} is not supported; no data imported from this block"),
                            ));
                        }
                    }
                }
                let set = key(block.required("ELSET")?, line, renames)?;
                let offset = shell_offset(block.value("OFFSET"), line)?;
                let orientation = block.value("ORIENTATION").map(|o| key(o, line, renames)).transpose()?;
                let mut plies = Vec::new();
                for (index, row) in block.rows.iter().enumerate() {
                    check_work(index)?;
                    let f = row_fields(row.text, row.line)?;
                    if f.len() < 3 || f.len() > 5 {
                        return Err(error(row.line, "a ply needs thickness, integration points and material, then an optional angle and name"));
                    }
                    let points = match f.get(1).map(String::as_str) {
                        None | Some("") => 3.0,
                        Some(p) => number(p, row.line)?,
                    };
                    if points.fract() != 0.0 || points < 1.0 || points > f64::from(fieldcraft_model::sections::MAX_SHELL_POINTS) {
                        return Err(error(row.line, "invalid ply integration point count"));
                    }
                    let angle = match f.get(3).map(String::as_str) {
                        None | Some("") => 0.0,
                        Some(a) => number(a, row.line)
                            .map_err(|_| error(row.line, format!("ply orientation `{a}` by name is not supported; give its angle in degrees")))?,
                    };
                    plies.push(PlyRecord {
                        thickness: number(f.first().map(String::as_str).unwrap_or_default(), row.line)?,
                        points: points as u32,
                        material: key(f.get(2).map(String::as_str).unwrap_or_default(), row.line, renames)?,
                        angle,
                        line: row.line,
                    });
                }
                if plies.is_empty() {
                    return Err(error(line, "*SHELL SECTION, COMPOSITE needs one data line per ply"));
                }
                composites.push(CompositeRecord { set, plies, offset, orientation, line });
            }
            "ORIENTATION" => {
                block.only(&["NAME", "SYSTEM", "DEFINITION"])?;
                if block.value("SYSTEM").is_some_and(|s| !matches!(canonical(s).as_str(), "R" | "RECTANGULAR")) {
                    return Err(error(line, "only rectangular *ORIENTATION systems are supported"));
                }
                if block.value("DEFINITION").is_some_and(|s| canonical(s) != "COORDINATES") {
                    return Err(error(line, "only *ORIENTATION DEFINITION=COORDINATES is supported"));
                }
                let name = key(block.required("NAME")?, line, renames)?;
                let first = block.rows.first().ok_or_else(|| error(line, "*ORIENTATION needs a data line"))?;
                let f = row_fields(first.text, first.line)?;
                let source = match f.as_slice() {
                    [only] if only.parse::<f64>().is_err() => OrientationSource::Distribution(key(only, first.line, renames)?),
                    _ => {
                        if f.len() != 6 && f.len() != 9 {
                            return Err(error(first.line, "a rectangular *ORIENTATION needs points a and b and an optional origin c"));
                        }
                        let v: Vec<f64> = f.iter().map(|x| number(x, first.line)).collect::<Result<_>>()?;
                        let at = |i: usize| v.get(i).copied().unwrap_or_default();
                        let c = if v.len() == 9 { [at(6), at(7), at(8)] } else { [0.0; 3] };
                        OrientationSource::Axis([at(0) - c[0], at(1) - c[1], at(2) - c[2]])
                    }
                };
                let mut rotation = 0.0;
                if let Some(second) = block.rows.get(1) {
                    let g = row_fields(second.text, second.line)?;
                    let axis = g.first().map(|a| a.trim()).unwrap_or("3");
                    rotation = match g.get(1).map(String::as_str) {
                        None | Some("") => 0.0,
                        Some(a) => number(a, second.line)?,
                    };
                    if rotation != 0.0 && axis != "3" {
                        return Err(error(second.line, "only an additional rotation about the shell normal (local axis 3) is supported"));
                    }
                }
                if block.rows.len() > 2 {
                    return Err(error(line, "*ORIENTATION has at most two data lines"));
                }
                if orientations.insert(name, OrientationRecord { source, rotation, line }).is_some() {
                    return Err(error(line, "duplicate orientation"));
                }
            }
            "DISTRIBUTIONTABLE" => {
                block.only(&["NAME"])?;
                let name = key(block.required("NAME")?, line, renames)?;
                let mut columns = Vec::new();
                for row in &block.rows {
                    columns.extend(row_fields(row.text, row.line)?.iter().map(|c| canonical(c)));
                }
                if tables.insert(name, (columns, line)).is_some() {
                    return Err(error(line, "duplicate distribution table"));
                }
            }
            "DISTRIBUTION" => {
                block.only(&["NAME", "LOCATION", "TABLE"])?;
                if block.value("LOCATION").map(canonical).as_deref() != Some("ELEMENT") {
                    return Err(error(line, "only *DISTRIBUTION LOCATION=ELEMENT is supported"));
                }
                let name = key(block.required("NAME")?, line, renames)?;
                let mut d = DistributionRecord { table: key(block.required("TABLE")?, line, renames)?, line, ..DistributionRecord::default() };
                for (index, row) in block.rows.iter().enumerate() {
                    check_work(index)?;
                    let f = row_fields(row.text, row.line)?;
                    if f.len() < 4 {
                        return Err(error(row.line, "a distribution line needs an element label (empty for the default) and a direction"));
                    }
                    let n = |i: usize| number(f.get(i).map(String::as_str).unwrap_or_default(), row.line);
                    let a = [n(1)?, n(2)?, n(3)?];
                    match f.first().map(String::as_str) {
                        Some("") | None => {
                            if d.default.replace(a).is_some() {
                                return Err(error(row.line, "a distribution has one default line"));
                            }
                        }
                        Some(l) => {
                            if d.elements.insert(label(l, row.line)?, a).is_some() {
                                return Err(error(row.line, format!("element {l} appears twice in the distribution")));
                            }
                        }
                    }
                }
                if distributions.insert(name, d).is_some() {
                    return Err(error(line, "duplicate distribution"));
                }
            }
            "SYSTEM" => system = constraints::system(block)?,
            "KINEMATICCOUPLING" => kinematic.push(constraints::kinematic(block, renames)?),
            "COUPLING" => {
                couplings.push(constraints::coupling(block, renames)?);
                open_coupling = true;
            }
            "KINEMATIC" | "DISTRIBUTING" => {
                constraints::coupling_kind(couplings.last_mut().filter(|_| open_coupling), block)?;
                open_coupling = false;
            }
            "EQUATION" => equation_list.extend(constraints::equations(block, renames)?.into_iter().map(|e| (e, line))),
            "BEAMGENERALSECTION" => {
                block.only(&["ELSET", "MATERIAL", "SECTION"])?;
                if block.value("SECTION").is_some_and(|s| canonical(s) != "GENERAL") {
                    return Err(error(line, "*BEAM GENERAL SECTION: only SECTION=GENERAL (given properties) is read"));
                }
                let set = key(block.required("ELSET")?, line, renames)?;
                let material = key(block.required("MATERIAL")?, line, renames)?;
                sections.push(SectionRecord { set, material, keyword: k.to_string(), params: block.params.clone(), values: values(block)?, line });
            }
            // FieldCraft's shells are fully integrated MITC elements: hourglass controls of
            // reduced-integration shells have nothing to act on.
            "SECTIONCONTROLS" => {
                if warnings.len() < MAX_UNKNOWN_SHOWN {
                    warnings.push(format!("line {line}: *SECTION CONTROLS is not used: FieldCraft's shells are fully integrated MITC elements"));
                }
            }
            "SOLIDSECTION" | "SHELLSECTION" | "BEAMSECTION" => {
                if k == "SHELLSECTION" && block.value("CONTROLS").is_some() && warnings.len() < MAX_UNKNOWN_SHOWN {
                    warnings
                        .push(format!("line {line}: *SHELL SECTION CONTROLS is not used: FieldCraft's shells are fully integrated MITC elements"));
                }
                block.only(match k {
                    "SHELLSECTION" => &["ELSET", "MATERIAL", "OFFSET", "CONTROLS"],
                    "BEAMSECTION" => &["ELSET", "MATERIAL", "SECTION"],
                    _ => &["ELSET", "MATERIAL", "REFNODE"],
                })?;
                let set = key(block.required("ELSET")?, line, renames)?;
                let material = key(block.required("MATERIAL")?, line, renames)?;
                sections.push(SectionRecord { set, material, keyword: k.to_string(), params: block.params.clone(), values: values(block)?, line });
            }
            _ => {
                unknown_count += 1;
                let record = Unknown { keyword: k.to_string(), line };
                unknown_all.push(record.clone());
                if unknown.len() < MAX_UNKNOWN_SHOWN {
                    unknown.push(record);
                }
            }
        }
    }
    if let Some(line) = history {
        return Err(error(line, "*STEP has no matching *END STEP; history is not imported"));
    }
    let mut types = BTreeMap::new();
    for (index, e) in elements.into_iter().enumerate() {
        check_work(index)?;
        let nodes: Vec<u32> = super::node_order(e.typ.kind).iter().filter_map(|&i| e.nodes.get(i).copied()).collect();
        model.set_element(e.label, e.typ.kind, nodes).map_err(|err| error(e.line, err.to_string()))?;
        types.insert(e.label, (e.typ, e.line));
    }
    for (name, (m, line)) in materials {
        progress::check()?;
        let spelling = mat_names.get(&name).ok_or_else(|| error(line, "missing material spelling"))?;
        model.add_material(spelling, m).map_err(|e| error(line, e.to_string()))?;
    }
    let mut work = 0usize;
    let mut expanded_elements = BTreeMap::new();
    let mut active = BTreeSet::new();
    for (name, raw) in &elsets {
        let labels = expand(name, &elsets, &mut expanded_elements, &mut active, 0, &mut work, member_limit, raw.line)?;
        for (index, l) in labels.iter().enumerate() {
            check_work(index)?;
            if model.element(*l).is_none() {
                return Err(error(raw.line, format!("element set `{name}` names missing element {l}")));
            }
        }
    }
    for (name, elset, line) in node_from_element_sets {
        progress::check()?;
        let elements = expanded_elements.get(&elset).ok_or_else(|| error(line, format!("missing element set `{elset}`")))?;
        let raw = nsets.entry(name).or_default();
        raw.line = line;
        for l in elements {
            if let Some(e) = model.element(*l) {
                for n in &e.nodes {
                    append_member(raw, Member::Label(*n, line), &mut budget, member_limit, line)?;
                }
            }
        }
    }
    let mut expanded_nodes = BTreeMap::new();
    for (name, raw) in &nsets {
        let labels = expand(name, &nsets, &mut expanded_nodes, &mut active, 0, &mut work, member_limit, raw.line)?;
        for (index, l) in labels.iter().enumerate() {
            check_work(index)?;
            if model.node(*l).is_none() {
                return Err(error(raw.line, format!("node set `{name}` names missing node {l}")));
            }
        }
    }
    let mut reference_sets = BTreeMap::new();
    let reference_by_line = reference_nodes(&mut model, &sections, &types, &expanded_elements, &mut expanded_nodes, &mut reference_sets, &surfaces, renames)?;
    if !initial_temperatures.is_empty() {
        let mut values: BTreeMap<u32, f64> = BTreeMap::new();
        for (target, value, line) in initial_temperatures {
            let nodes = match target.parse::<u32>() {
                Ok(n) => vec![n],
                Err(_) => expanded_nodes.get(&target.to_ascii_uppercase()).cloned().ok_or_else(|| error(line, format!("*INITIAL CONDITIONS: node set `{target}` is not defined")))?,
            };
            for n in nodes {
                if model.node(n).is_none() {
                    return Err(error(line, format!("*INITIAL CONDITIONS names missing node {n}")));
                }
                values.insert(n, quantity(&units, Quantity::Temperature, value, line)?);
            }
        }
        model.set_initial_field("InitialTemperature", fieldcraft_model::InitialField::Temperature { values, source: "*INITIAL CONDITIONS, TYPE=TEMPERATURE".to_string() })
            .map_err(|e| error(1, e.to_string()))?;
    }
    let mut sets: BTreeMap<String, Set> = BTreeMap::new();
    for (name, labels) in &expanded_nodes {
        progress::check()?;
        sets.entry(name.clone()).or_default().nodes = labels.clone();
    }
    for (name, labels) in &expanded_elements {
        progress::check()?;
        sets.entry(name.clone()).or_default().elements = labels.clone();
    }
    for surface in surfaces {
        progress::check()?;
        let name = surface.name.to_ascii_uppercase();
        let set = sets.entry(name).or_default();
        for (target, face, line) in surface.rows {
            progress::check()?;
            let labels = if target.bytes().next().is_some_and(|c| c.is_ascii_digit()) {
                vec![label(&target, line)?]
            } else {
                expanded_elements
                    .get(&key(&target, line, renames)?)
                    .cloned()
                    .ok_or_else(|| error(line, format!("surface `{}` names missing element set `{target}`", surface.name)))?
            };
            budget = budget.saturating_add(labels.len());
            if budget > member_limit {
                return Err(error(line, "surface expansion limit reached"));
            }
            for (index, l) in labels.into_iter().enumerate() {
                check_work(index)?;
                let (typ, _) = types.get(&l).ok_or_else(|| error(line, format!("surface `{}` names missing element {l}", surface.name)))?;
                let shell = typ.family == Family::Shell;
                let id = if shell {
                    match face.as_str() {
                        "SPOS" => 1,
                        "SNEG" => 2,
                        _ => return Err(error(line, "shell surfaces need SPOS or SNEG")),
                    }
                } else {
                    face.strip_prefix('S')
                        .and_then(|v| v.parse::<u8>().ok())
                        .filter(|v| *v > 0)
                        .ok_or_else(|| error(line, format!("invalid surface face `{face}`")))?
                };
                let valid = if matches!(typ.family, Family::Stress | Family::Strain | Family::GeneralizedStrain | Family::Axis) {
                    if super::edge_id(typ.kind, id).is_some() {
                        set.edges.push(ElementEdge { element: l, edge: id });
                        true
                    } else {
                        false
                    }
                } else if super::face_id(typ.kind, id).is_some() {
                    set.faces.push(ElementFace { element: l, face: id });
                    true
                } else {
                    false
                };
                if !valid {
                    return Err(error(line, format!("element {l} has no face/edge `{face}`")));
                }
            }
        }
        if set.is_empty() {
            return Err(error(surface.line, format!("empty surface `{}`", surface.name)));
        }
    }
    let transforms = transform_targets.into_iter().map(|(line, target)| TransformRecord { line, target }).collect();
    for (name, set) in sets {
        progress::check()?;
        let spelling = names.get(&name).ok_or_else(|| error(1, "missing set spelling"))?;
        model.add_set(spelling, set).map_err(|e| error(1, e.to_string()))?;
    }
    // *CONTACT PAIR: each row becomes a pair contact on the two element surfaces, with the
    // interaction's friction. The surfaces must exist and carry element faces.
    for (k, (main, secondary, friction, at)) in contact_pairs.into_iter().enumerate() {
        let spelling = |key: String| names.get(&key).cloned().unwrap_or(key);
        let (main, secondary) = (spelling(main), spelling(secondary));
        for name in [&main, &secondary] {
            let set = model.set(name).ok_or_else(|| error(at, format!("*CONTACT PAIR names surface `{name}`, which is not defined")))?;
            if set.faces.is_empty() && set.edges.is_empty() {
                return Err(error(at, format!("*CONTACT PAIR surface `{name}` has no element faces (an element-based *SURFACE is needed)")));
            }
        }
        let mut contact = fieldcraft_model::Contact::new(fieldcraft_model::ContactSurfaces::Pair { main, secondary });
        contact.friction = friction;
        model.add_contact(&format!("ContactPair{}", k + 1), contact).map_err(|e| error(at, e.to_string()))?;
    }

    let added = constraints::apply(&mut model, kinematic, couplings, &node_surfaces, equation_list, &expanded_nodes, &names, &units, renames)?;
    if model.couplings().len() - added.couplings > added.kinematic {
        warnings.push(format!(
            "{} *KINEMATIC COUPLING blocks became {} couplings: one per set of degrees of freedom their nodes are tied in",
            added.kinematic,
            model.couplings().len() - added.couplings
        ));
    }
    let mut has_planar = false;
    let mut assigned = BTreeMap::new();
    for section in sections {
        progress::check()?;
        let line = section.line;
        let labels = expanded_elements
            .get(&section.set)
            .filter(|l| !l.is_empty())
            .ok_or_else(|| error(line, format!("section names missing/empty element set `{}`", section.set)))?;
        let mut typ = None;
        for (index, label) in labels.iter().enumerate() {
            check_work(index)?;
            if let Some(previous) = assigned.insert(*label, line) {
                return Err(error(line, format!("element {label} has overlapping section assignments (previous line {previous})")));
            }
            let (current, _) = types.get(label).ok_or_else(|| error(line, format!("section names missing element {label}")))?;
            if typ.is_some_and(|old: Type| old.family != current.family || old.formulation != current.formulation) {
                return Err(error(line, format!("section on `{}` mixes element types/formulations", section.set)));
            }
            typ = Some(*current);
        }
        let typ = typ.ok_or_else(|| error(line, "section has no elements"))?;
        if matches!(typ.family, Family::Stress | Family::Strain | Family::GeneralizedStrain | Family::Axis | Family::AxisymmetricShell) {
            has_planar = true;
        }
        let mut kind = section_kind(&section, typ, &units)?;
        let reference_point = reference_by_line.get(&line).cloned();
        let mut material = mat_names
            .get(&section.material)
            .filter(|name| model.material(name).is_some())
            .ok_or_else(|| error(line, format!("section names missing material `{}`", section.material)))?
            .clone();
        let orthotropic = model.material(&material).is_some_and(|m| matches!(m.elastic, Some(Elastic::EngineeringConstants { .. })));
        if laminae.contains(&section.material) && section.keyword != "SHELLSECTION" {
            return Err(error(line, format!("material `{material}` is a lamina (*ELASTIC, TYPE=LAMINA): it is for shell sections")));
        }
        // An orthotropic homogeneous shell is one ply in Abaqus's default material axes.
        if let (SectionKind::Shell { thickness, offset, points }, true) = (&kind, orthotropic) {
            let ply = Ply { material: std::mem::take(&mut material), thickness: *thickness, angle: 0.0, points: *points };
            kind = SectionKind::Composite { plies: vec![ply], offset: *offset, orientation: MaterialAxis::default() };
        }
        let set = names.get(&section.set).ok_or_else(|| error(line, "missing section set spelling"))?;
        let name = format!("Section{}", model.sections().len() + 1);
        model
            .add_section(&name, Section { set: set.clone(), material, kind, formulation: typ.formulation, reference_point })
            .map_err(|e| error(line, e.to_string()))?;
    }
    for c in composites {
        progress::check()?;
        let line = c.line;
        let labels = expanded_elements
            .get(&c.set)
            .filter(|l| !l.is_empty())
            .ok_or_else(|| error(line, format!("section names missing/empty element set `{}`", c.set)))?;
        let mut formulation = None;
        for (index, label) in labels.iter().enumerate() {
            check_work(index)?;
            if let Some(previous) = assigned.insert(*label, line) {
                return Err(error(line, format!("element {label} has overlapping section assignments (previous line {previous})")));
            }
            let (typ, _) = types.get(label).ok_or_else(|| error(line, format!("section names missing element {label}")))?;
            if typ.family != Family::Shell {
                return Err(error(line, format!("*SHELL SECTION, COMPOSITE on `{}` names element {label}, which is not a shell", c.set)));
            }
            if formulation.is_some_and(|f| f != typ.formulation) {
                return Err(error(line, format!("section on `{}` mixes element types/formulations", c.set)));
            }
            formulation = Some(typ.formulation);
        }
        let mut plies = Vec::with_capacity(c.plies.len());
        for p in &c.plies {
            let material = mat_names
                .get(&p.material)
                .filter(|name| model.material(name).is_some())
                .ok_or_else(|| error(p.line, format!("ply names missing material `{}`", p.material)))?;
            plies.push(Ply {
                material: material.clone(),
                thickness: quantity(&units, Quantity::Length, p.thickness, p.line)?,
                angle: p.angle,
                points: p.points,
            });
        }
        let mut axis = MaterialAxis::default();
        if let Some(name) = &c.orientation {
            let o = orientations.get(name).ok_or_else(|| error(line, format!("section names missing orientation `{name}`")))?;
            axis.rotation = o.rotation;
            match &o.source {
                OrientationSource::Axis(a) => axis.axis = *a,
                OrientationSource::Distribution(d) => {
                    let dist = distributions.get(d).ok_or_else(|| error(o.line, format!("orientation `{name}` names missing distribution `{d}`")))?;
                    let (columns, table_line) = tables
                        .get(&dist.table)
                        .ok_or_else(|| error(dist.line, format!("distribution `{d}` names missing table `{}`", dist.table)))?;
                    if columns.first().map(String::as_str) != Some("COORD3D") {
                        return Err(error(*table_line, "an orientation distribution's table starts with COORD3D (point a of each element)"));
                    }
                    if let Some(default) = dist.default {
                        axis.axis = default;
                    }
                    for l in labels {
                        if let Some(v) = dist.elements.get(l) {
                            axis.elements.insert(*l, *v);
                        }
                    }
                }
            }
        }
        let set = names.get(&c.set).ok_or_else(|| error(line, "missing section set spelling"))?;
        let name = format!("Section{}", model.sections().len() + 1);
        let kind = SectionKind::Composite { plies, offset: c.offset, orientation: axis };
        let formulation = formulation.unwrap_or_default();
        let section = Section { set: set.clone(), material: String::new(), kind, formulation, reference_point: None };
        model.add_section(&name, section).map_err(|e| error(line, e.to_string()))?;
    }
    let mut unassigned = 0usize;
    for (index, (label, (typ, line))) in types.iter().enumerate() {
        check_work(index)?;
        if !has_planar && typ.family == Family::PlanarRod {
            return Err(error(
                *line,
                "T2D trusses without a planar continuum section cannot retain their 2D constraint in this model; import refused",
            ));
        }
        if has_planar && typ.family == Family::Rod {
            return Err(error(*line, "T3D trusses with a planar continuum would gain a different global constraint; import refused"));
        }
        if !has_planar && typ.family == Family::PlanarBeam {
            return Err(error(*line, "B21 beams without a planar continuum section cannot retain their 2D constraint in this model; import refused"));
        }
        if has_planar && typ.family == Family::Beam {
            return Err(error(*line, "B31 and B33 beams with a planar continuum would gain a different global constraint; import refused"));
        }
        unassigned += usize::from(!assigned.contains_key(label));
    }
    progress::check()?;
    if unassigned != 0 {
        warnings.push(format!(
            "{unassigned} mesh elements have no section: their input family/formulation is not stored on the mesh element. Assign compatible sections before analysis; reduced/hybrid/shell/plane context is not retained without them."
        ));
    }
    Ok(Read { model, unknown, unknown_all, unknown_count, warnings, transforms, reference_sets, renamed: std::mem::take(&mut renames.changed.borrow_mut()) })
}

/// Generalized plane strain reference nodes. Each `*SOLID SECTION` of such elements names its
/// reference node by label or by a one-node set. The node leaves the mesh and becomes the
/// reference point `RP<label>` at its coordinates. Any node set holding reference nodes keeps only
/// its mesh nodes (or is removed from `expanded_nodes` when empty of mesh nodes), while
/// `reference_sets` records the reference nodes each set held so history rows on that set reach
/// those reference points as well. Returns each such section's point name by its line.
fn reference_nodes(
    model: &mut Model,
    sections: &[SectionRecord],
    types: &BTreeMap<u32, (Type, usize)>,
    expanded_elements: &BTreeMap<String, Vec<u32>>,
    expanded_nodes: &mut BTreeMap<String, Vec<u32>>,
    reference_sets: &mut BTreeMap<String, Vec<u32>>,
    surfaces: &[Surface],
    renames: &Renames,
) -> Result<BTreeMap<usize, String>> {
    let mut points: BTreeMap<u32, (String, [f64; 3], usize)> = BTreeMap::new();
    let mut by_line = BTreeMap::new();
    for section in sections.iter().filter(|s| s.keyword == "SOLIDSECTION") {
        progress::check()?;
        let line = section.line;
        let first = expanded_elements.get(&section.set).and_then(|labels| labels.first());
        let Some(typ) = first.and_then(|l| types.get(l)).map(|(t, _)| *t) else { continue };
        if typ.family != Family::GeneralizedStrain {
            continue;
        }
        let value = section
            .params
            .get("REFNODE")
            .and_then(|v| v.as_deref())
            .ok_or_else(|| error(line, "*SOLID SECTION of generalized plane strain elements needs REF NODE="))?;
        let node = if value.bytes().next().is_some_and(|c| c.is_ascii_digit()) {
            label(value, line)?
        } else {
            match expanded_nodes.get(&key(value, line, renames)?).map(Vec::as_slice) {
                Some([only]) => *only,
                Some(_) => return Err(error(line, format!("REF NODE node set `{value}` must hold exactly one node"))),
                None => return Err(error(line, format!("REF NODE names missing node set `{value}`"))),
            }
        };
        let xyz = model.node(node).ok_or_else(|| error(line, format!("reference node {node} is not a node of the model")))?.xyz;
        let name = format!("RP{node}");
        by_line.insert(line, name.clone());
        points.entry(node).or_insert((name, xyz, line));
    }
    let mut empty = Vec::new();
    for (name, nodes) in expanded_nodes.iter_mut() {
        let refs: Vec<u32> = nodes.iter().copied().filter(|n| points.contains_key(n)).collect();
        let Some(line) = refs.first().and_then(|n| points.get(n)).map(|(_, _, line)| *line) else { continue };
        if expanded_elements.contains_key(name) || surfaces.iter().any(|s| s.name.eq_ignore_ascii_case(name)) {
            return Err(error(line, format!("reference node set `{name}` also names elements or a surface")));
        }
        nodes.retain(|n| !points.contains_key(n));
        reference_sets.insert(name.clone(), refs);
        if nodes.is_empty() {
            empty.push(name.clone());
        }
    }
    for name in &empty {
        expanded_nodes.remove(name);
    }
    for (node, (_, _, line)) in &points {
        model.remove_node(*node).map_err(|e| error(*line, format!("generalized plane strain reference node {node} cannot leave the mesh: {e}")))?;
    }
    for (node, (name, xyz, line)) in points {
        model.add_reference_point(&name, ReferencePoint { xyz, label: node }).map_err(|e| error(line, e.to_string()))?;
    }
    Ok(by_line)
}

/// The point count of a shell's `*SHELL SECTION` data: an integer in 1..=MAX_SHELL_POINTS, five
/// when absent (the Abaqus default).
fn shell_points(values: &[f64], line: usize) -> Result<u32> {
    let points = values.get(1).copied().unwrap_or(DEFAULT_SHELL_POINTS);
    if points.fract() != 0.0 || points < 1.0 || points > f64::from(fieldcraft_model::sections::MAX_SHELL_POINTS) {
        return Err(error(line, "invalid shell integration point count"));
    }
    Ok(points as u32)
}

fn section_kind(raw: &SectionRecord, typ: Type, units: &DisplaySystem) -> Result<SectionKind> {
    let v = &raw.values;
    let line = raw.line;
    let len = |value: f64| quantity(units, Quantity::Length, value, line);
    if raw.keyword == "SHELLSECTION" && typ.family == Family::AxisymmetricShell {
        if v.is_empty() || v.len() > 2 {
            return Err(error(line, "*SHELL SECTION of axisymmetric shells needs the thickness and optional point count"));
        }
        // Simpson's rule (the default and the only rule read) needs an odd count of at least three
        // (`*SHELL SECTION` data line); only then does it give the closed-form section's resultants.
        let points = shell_points(v, line)?;
        if points < 3 || points.is_multiple_of(2) {
            return Err(error(line, "an axisymmetric shell's Simpson point count must be odd and at least 3"));
        }
        if raw.params.get("OFFSET").and_then(|x| x.as_deref()).map(|x| number(x, line)).transpose()?.unwrap_or_default() != 0.0 {
            return Err(error(line, "an axisymmetric shell's nodes are its mid-surface; OFFSET is not read"));
        }
        return Ok(SectionKind::AxisymmetricShell { thickness: len(v.first().copied().unwrap_or_default())? });
    }
    if raw.keyword == "SOLIDSECTION" && typ.family == Family::GeneralizedStrain {
        if v.len() > 3 {
            return Err(error(line, "generalized plane strain *SOLID SECTION takes at most three values: length, initial angles"));
        }
        if v.iter().skip(1).any(|angle| *angle != 0.0) {
            return Err(error(line, "initial rotations of the bounding planes (REF NODE data) are not supported: the model starts them parallel"));
        }
        let thickness = len(v.first().copied().unwrap_or(DEFAULT_GPS_LENGTH))?;
        return Ok(SectionKind::GeneralizedPlaneStrain { thickness });
    }
    if raw.keyword == "BEAMSECTION" {
        if !matches!(typ.family, Family::Beam | Family::PlanarBeam) {
            return Err(error(line, "*BEAM SECTION needs B31, B33 or B21 elements"));
        }
        let shape = canonical(raw.params.get("SECTION").and_then(|v| v.as_deref()).ok_or_else(|| error(line, "*BEAM SECTION needs SECTION="))?);
        let count = match shape.as_str() {
            "RECT" | "PIPE" => 2,
            "CIRC" => 1,
            "I" => 7,
            "BOX" => 6,
            _ => return Err(error(line, format!("unsupported beam section {shape}"))),
        };
        if v.len() != count && v.len() != count + 3 {
            return Err(error(line, "beam section needs geometric data and an optional three-component orientation"));
        }
        let mut dims = Vec::new();
        for x in v.iter().take(count) {
            dims.push(len(*x)?);
        }
        let at = |i| dims.get(i).copied().unwrap_or_default();
        let profile = match shape.as_str() {
            "RECT" => BeamProfile::Rectangle { width: at(0), height: at(1) },
            "PIPE" => BeamProfile::Pipe { radius: at(0), thickness: at(1) },
            "CIRC" => BeamProfile::Circle { radius: at(0) },
            "I" => {
                if v.first().copied().unwrap_or_default() != v.get(1).copied().unwrap_or_default() / 2.0 || at(2) != at(3) || at(4) != at(5) {
                    return Err(error(line, "only centred doubly symmetric I profiles are supported"));
                }
                BeamProfile::I { height: at(1), width: at(2), flange: at(4), web: at(6) }
            }
            _ => {
                if dims.iter().skip(3).any(|x| *x != at(2)) {
                    return Err(error(line, "only equal-thickness BOX profiles are supported"));
                }
                BeamProfile::Box { width: at(0), height: at(1), thickness: at(2) }
            }
        };
        let orientation = if v.len() == count {
            [0., 0., -1.]
        } else {
            [v.get(count).copied().unwrap_or_default(), v.get(count + 1).copied().unwrap_or_default(), v.get(count + 2).copied().unwrap_or_default()]
        };
        return Ok(SectionKind::Beam { profile, orientation });
    }
    if raw.keyword == "BEAMGENERALSECTION" {
        // SECTION=GENERAL (the default): A, I11, I12, I22, J, then n1. Local 1 is the profile's
        // width (y), so I11 = ∫ x₂² dA is I_y and I22 is I_z.
        if typ.family != Family::Beam {
            return Err(error(line, "*BEAM GENERAL SECTION needs B31 elements"));
        }
        if v.len() != 5 && v.len() != 8 {
            return Err(error(
                line,
                "*BEAM GENERAL SECTION data are A, I11, I12, I22, J and an optional n1 direction (warping constants are not read)",
            ));
        }
        let at = |i: usize| v.get(i).copied().unwrap_or_default();
        if at(2) != 0.0 {
            return Err(error(line, "a general beam section with a product of inertia I12 is not read"));
        }
        let (area, iy, iz, torsion) = (
            quantity(units, Quantity::Area, at(0), line)?,
            quantity(units, Quantity::SecondMomentOfArea, at(1), line)?,
            quantity(units, Quantity::SecondMomentOfArea, at(3), line)?,
            quantity(units, Quantity::SecondMomentOfArea, at(4), line)?,
        );
        let orientation = if v.len() == 5 { [0., 0., -1.] } else { [at(5), at(6), at(7)] };
        // No transverse shear stiffness given: Abaqus takes G A for both shear areas.
        return Ok(SectionKind::Beam { profile: BeamProfile::General { area, iy, iz, torsion, shear_y: area, shear_z: area }, orientation });
    }
    if raw.keyword == "SHELLSECTION" {
        if typ.family != Family::Shell || v.is_empty() || v.len() > 2 {
            return Err(error(line, "*SHELL SECTION needs shell elements, thickness and optional point count"));
        }
        let points = shell_points(v, line)?;
        let offset = shell_offset(raw.params.get("OFFSET").and_then(|x| x.as_deref()), line)?;
        return Ok(SectionKind::Shell { thickness: len(v.first().copied().unwrap_or_default())?, offset, points });
    }
    if matches!(typ.family, Family::Beam | Family::PlanarBeam | Family::Shell | Family::AxisymmetricShell) {
        return Err(error(line, "*SOLID SECTION does not match these elements"));
    }
    if v.len() > 1 {
        return Err(error(line, "constant *SOLID SECTION accepts at most one attribute"));
    }
    let attribute = v.first().copied().unwrap_or(1.0);
    let amount = match typ.family {
        Family::Stress | Family::Strain => len(attribute)?,
        Family::Rod | Family::PlanarRod => quantity(units, Quantity::Area, attribute, line)?,
        _ => attribute,
    };
    Ok(typ.section(amount))
}

#[cfg(test)]
mod tests;
