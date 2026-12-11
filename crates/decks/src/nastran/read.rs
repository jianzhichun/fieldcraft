//! Nastran input files for linear statics, read from the public MSC Nastran Quick Reference Guide
//! (bulk data entry formats, case control and executive control) in our own words.
//!
//! Format: entries in small (8-character), large (16-character, a `*` after the name and at the
//! start of each continuation) or free (comma-separated) fields, mixed line by line; a line that
//! does not start with a letter continues the entry before it; `$` starts a comment. Real numbers
//! take Nastran's forms (`1.`, `.5`, `1.5-3`, `1.5D+3`). A file with `BEGIN BULK` has executive
//! control (`SOL 101` or `SESTATIC`), case control (subcases selecting `SPC`, `MPC` and `LOAD`,
//! named by `LABEL`) and bulk data; a file without it is bulk data alone and has no steps.
//!
//! What becomes the model (the inverse of [`super`]'s writing where both have an entry):
//!
//! - `GRID` (basic coordinates, `CP` and `CD` 0 or blank): nodes; `PS` a constraint in every step;
//! - `CQUAD4`, `CTRIA3`: shells, `THETA` the material angle from the G1–G2 edge (`MCID`: the
//!   referenced rectangular frame's X axis projected onto each shell; 0 is the basic frame),
//!   `ZOFFS` the reference plane's offset; `CBEAM` (orientation vector
//!   or `G0`, no offsets, pin flags or warping): beams;
//! - `CORD2R`: rectangular material frames, including forward-referenced rectangular `RID`
//!   chains. Other coordinate types and non-basic GRID/load coordinates remain unsupported;
//! - `PSHELL` (one material for membrane, bending and transverse shear, 12I/T³ 1, TS/T 5/6): a
//!   shell section, a lamina (`MAT8`) as one ply; `PCOMP` (`Z0`, plies `MID T THETA`, `LAM`
//!   blank or `SYM`): a layered section; `PBEAML` (`BAR`, `ROD`, `TUBE`, `I`, `BOX`, uniform) and
//!   `PBEAM` (uniform, no product of inertia, K1/K2 the shear factors): beam sections whose local
//!   1 direction is the element z axis;
//! - `MAT1` (E with ν or G, ρ): isotropic; `MAT8` (E1, E2, ν12, G12, G1Z, G2Z, ρ): a lamina
//!   (E3 = E2 and ν13 = ν23 = 0, which a shell never uses);
//! - `RBE2`: kinematic coupling, its independent grid the reference node; `MPC` and `MPCADD`:
//!   linear equations, each in force in the steps whose subcase selects its set (MPCADD expanded);
//! - `SPC1`, `SPC`, `SPCADD`: boundary conditions per subcase;
//! - `GRAV`, `FORCE`, `MOMENT` (basic system), `PLOAD4` (uniform on a shell, along its normal)
//!   and `PLOAD2`, combined by `LOAD` with its scale factors: the subcase's loads;
//! - `PARAM, WTMASS` scales the densities.
//!
//! Every other entry is reported unread with its line. Content of a read entry that would change
//! the answer without a counterpart here (non-rectangular coordinate references, tapered sections, offsets of beams,
//! non-uniform or skew pressure) is refused with its line. Numbers have no units: the caller
//! names the consistent preset they are in; the model stores SI.

use std::collections::{BTreeMap, BTreeSet};

use fieldcraft_model::units::{DisplaySystem, Preset, Quantity};
use fieldcraft_model::{
    BeamProfile, BeamTheory, BoundaryCondition, Coupling, CouplingKind, Distribution, Dofs, Elastic, ElementFace, ElementKind, Equation,
    EquationTerm, FacePressure, Formulation, Load, MAX_LABEL, Mass, Material, MaterialAxis, Model, OrientationRule, Ply, PointMass, Procedure, Section,
    SectionKind, Set, Step, Target, progress,
};

use crate::abaqus::{Limits, Read, Unknown};
use crate::{Error, Result};

mod coordinates;

/// Largest file read, as for Abaqus input.
pub const MAX_INPUT_BYTES: usize = crate::abaqus::read::MAX_INPUT_BYTES;
/// Most fields one entry may have (bounds a runaway continuation).
const MAX_FIELDS: usize = 200_000;
const MAX_UNKNOWN_SHOWN: usize = crate::abaqus::read::MAX_UNKNOWN_SHOWN;
/// Through-thickness points of a homogeneous shell and of a ply (the model's defaults).
const SHELL_POINTS: u32 = 5;
const PLY_POINTS: u32 = 3;
/// Relative difference within which two section values are the same (a uniform beam's ends).
const SAME: f64 = 1e-9; // unit-factors: relative, dimensionless
/// How far a shell's bending ratio 12I/T³ may be from 1 and still be the plain plate's.
const PLAIN_BENDING: f64 = 1e-6; // unit-factors: dimensionless ratio tolerance
/// The grid a beam's z direction is rounded to, so last-bit noise does not split one section.
const AXIS_GRID: f64 = 1e12; // unit-factors: components of a unit vector, dimensionless
/// Relative rounding of a number printed to the seven or so digits a field holds.
const PRINTED: f64 = 1e-5;

fn error(line: usize, message: impl Into<String>) -> Error {
    Error::Nastran { line, message: message.into() }
}

fn check_work(index: usize) -> Result<()> {
    if index.is_multiple_of(4096) {
        progress::check()?;
    }
    Ok(())
}

// ---------------------------------------------------------------------------------------------
// Lexing

/// One bulk data entry: its name and its fields in small-field order — the first line's fields 2
/// to 9 are 0 to 7, each further small-field line (or pair of large-field lines) the next eight.
#[derive(Debug, Clone)]
struct Entry {
    name: String,
    fields: Vec<String>,
    line: usize,
    /// The HyperMesh component the entry follows (`$HMNAME COMP` / `$HMCOMP ID`), for elements.
    component: Option<u32>,
}

/// Names a HyperMesh export gives in its comments: components, properties, materials and the
/// case control's sets (`$HMSET`, with the entity type: 18 for grids).
#[derive(Debug, Default)]
struct HyperMesh {
    components: BTreeMap<u32, String>,
    properties: BTreeMap<u32, String>,
    materials: BTreeMap<u32, String>,
    sets: BTreeMap<u32, (String, Option<u32>)>,
    /// Subcase titles (`$HMNAME LOADSTEP`), by subcase id.
    loadsteps: BTreeMap<u32, String>,
    /// Load collector names (`$HMNAME LOADCOL`), by load set id.
    loadcols: BTreeMap<u32, String>,
}

/// A load collector's name from the deck (`$HMNAME LOADCOL`), as a model name (ASCII, unique by
/// the caller's `name`), else `fallback`.
fn collector_name(loadcols: &BTreeMap<u32, String>, sid: u32, fallback: &str) -> String {
    loadcols.get(&sid).and_then(|n| fieldcraft_model::suggest_name(n)).unwrap_or_else(|| fallback.to_string())
}

/// A HyperMesh name comment's id and quoted name (`      12"name" …`, after its keyword), and
/// the last number on the line.
fn hm_named(rest: &str) -> Option<(u32, String, Option<u32>)> {
    let rest = rest.trim_start();
    let digits: String = rest.chars().take_while(char::is_ascii_digit).collect();
    let id = digits.parse().ok()?;
    let after = &rest[digits.len()..];
    let open = after.find('"')?;
    let close = after[open + 1..].find('"')? + open + 1;
    let last = after[close + 1..].split_whitespace().last().and_then(|w| w.parse().ok());
    Some((id, after[open + 1..close].to_string(), last))
}

struct Lexed {
    /// Executive and case control statements (comment-free, continuations joined) with their lines.
    executive: Vec<(usize, String)>,
    case: Vec<(usize, String)>,
    bulk: Vec<Entry>,
    /// Whether the file had `BEGIN BULK` (a run with case control) or was bulk data alone.
    run: bool,
    hypermesh: HyperMesh,
}

fn uncommented(s: &str) -> &str {
    s.split('$').next().unwrap_or("")
}

fn begin_bulk(line: &str) -> bool {
    let t = uncommented(line).trim().to_ascii_uppercase();
    t.starts_with("BEGIN") && t.contains("BULK")
}

fn cend(line: &str) -> bool {
    uncommented(line).trim().eq_ignore_ascii_case("CEND")
}

fn expand_tabs(s: &str) -> std::borrow::Cow<'_, str> {
    if !s.contains('\t') {
        return s.into();
    }
    let mut out = String::with_capacity(s.len() + 16);
    let mut col = 0usize;
    for c in s.chars() {
        if c == '\t' {
            let n = 8 - col % 8;
            out.extend(std::iter::repeat_n(' ', n));
            col += n;
        } else {
            out.push(c);
            col += 1;
        }
    }
    out.into()
}

/// The text in character columns `from..to` (0-based), trimmed.
fn column(line: &str, from: usize, to: usize) -> String {
    if line.is_ascii() {
        line.get(from.min(line.len())..to.min(line.len())).unwrap_or("").trim().to_string()
    } else {
        line.chars().skip(from).take(to - from).collect::<String>().trim().to_string()
    }
}

/// A line's first field (the entry name or continuation mark) and its data fields: eight small
/// fields, or four large ones when the first field starts or ends with `*`.
fn split_line(line: &str) -> (String, Vec<String>) {
    if line.contains(',') {
        let mut tokens = line.split(',').map(|t| t.trim().to_string());
        let head = tokens.next().unwrap_or_default();
        let width = if head.starts_with('*') || head.ends_with('*') { 4 } else { 8 };
        let mut fields: Vec<String> = tokens.take(width).collect();
        fields.resize(width, String::new());
        return (head, fields);
    }
    let head = column(line, 0, 8);
    let fields = if head.starts_with('*') || head.ends_with('*') {
        (0..4).map(|i| column(line, 8 + 16 * i, 24 + 16 * i)).collect()
    } else {
        (0..8).map(|i| column(line, 8 + 8 * i, 16 + 8 * i)).collect()
    };
    (head, fields)
}

fn lex(text: &str) -> Result<Lexed> {
    let run = text.lines().any(begin_bulk);
    let has_cend = run && text.lines().any(cend);
    #[derive(PartialEq)]
    enum Part {
        Executive,
        Case,
        Bulk,
    }
    let mut part = match (run, has_cend) {
        (false, _) => Part::Bulk,
        (true, true) => Part::Executive,
        (true, false) => Part::Case,
    };
    let (mut executive, mut case, mut bulk): (Vec<(usize, String)>, Vec<(usize, String)>, Vec<Entry>) = (Vec::new(), Vec::new(), Vec::new());
    // A control statement ending in a comma continues on the next line.
    let mut pending: Option<(usize, String)> = None;
    let mut hm = HyperMesh::default();
    let mut component: Option<u32> = None;
    for (i, raw) in text.lines().enumerate() {
        check_work(i)?;
        let n = i + 1;
        let raw = raw.strip_suffix('\r').unwrap_or(raw);
        if uncommented(raw).trim_start().to_ascii_uppercase().starts_with("INCLUDE") {
            return Err(error(n, "INCLUDE is not read: put the included file's entries in this file"));
        }
        match part {
            Part::Executive | Part::Case => {
                if let Some(rest) = raw.strip_prefix("$HMSET ")
                    && let Some((id, name, kind)) = hm_named(rest)
                {
                    hm.sets.insert(id, (name, kind));
                }
                if let Some(rest) = raw.strip_prefix("$HMNAME LOADSTEP")
                    && let Some((id, name, _)) = hm_named(rest)
                {
                    hm.loadsteps.insert(id, name);
                }
                if part == Part::Executive && cend(raw) {
                    part = Part::Case;
                    continue;
                }
                if begin_bulk(raw) {
                    if let Some(p) = pending.take() {
                        case.push(p);
                    }
                    part = Part::Bulk;
                    continue;
                }
                let text = uncommented(raw).trim();
                if text.is_empty() {
                    continue;
                }
                let joined = match pending.take() {
                    Some((at, mut s)) => {
                        s.push(' ');
                        s.push_str(text);
                        (at, s)
                    }
                    None => (n, text.to_string()),
                };
                if joined.1.ends_with(',') {
                    pending = Some(joined);
                } else if part == Part::Executive {
                    executive.push(joined);
                } else {
                    case.push(joined);
                }
            }
            Part::Bulk => {
                if let Some(rest) = raw.strip_prefix("$HMNAME ") {
                    let (kind, rest) = rest.split_at(rest.find(' ').unwrap_or(rest.len()));
                    if let Some((id, name, _)) = hm_named(rest) {
                        match kind {
                            "COMP" => {
                                hm.components.insert(id, name);
                                component = Some(id);
                            }
                            "PROP" => {
                                hm.properties.insert(id, name);
                            }
                            "MAT" => {
                                hm.materials.insert(id, name);
                            }
                            "LOADCOL" => {
                                hm.loadcols.insert(id, name);
                            }
                            _ => {}
                        }
                    }
                } else if let Some(rest) = raw.strip_prefix("$HMCOMP ID") {
                    component = rest.split_whitespace().next().and_then(|w| w.parse().ok()).or(component);
                }
                let stripped = uncommented(raw);
                if stripped.trim().is_empty() {
                    continue;
                }
                let line = expand_tabs(stripped);
                let starts_entry = line.chars().next().is_some_and(|c| c.is_ascii_alphabetic());
                let (head, fields) = split_line(&line);
                if starts_entry {
                    let name = head.trim_end_matches('*').trim().to_ascii_uppercase();
                    if name == "ENDDATA" {
                        break;
                    }
                    if name == "BEGIN" {
                        return Err(error(n, "a second BEGIN (superelement or auxiliary model bulk data) is not read"));
                    }
                    bulk.push(Entry { name, fields, line: n, component });
                } else {
                    let entry = bulk.last_mut().ok_or_else(|| error(n, "a continuation line with no entry before it"))?;
                    if entry.fields.len() + fields.len() > MAX_FIELDS {
                        return Err(error(entry.line, format!("{} has more than {MAX_FIELDS} fields", entry.name)));
                    }
                    entry.fields.extend(fields);
                }
            }
        }
    }
    if let Some(p) = pending {
        case.push(p);
    }
    Ok(Lexed { executive, case, bulk, run, hypermesh: hm })
}

// ---------------------------------------------------------------------------------------------
// Fields

/// A Nastran real: `1.`, `.5`, `-2.5E+3`, `2.5D3`, or with the exponent's sign alone (`1.5-3`).
fn parse_real(s: &str) -> Option<f64> {
    let t = s.trim();
    if t.is_empty() {
        return None;
    }
    let u = t.to_ascii_uppercase().replace('D', "E");
    let valid = |v: f64| v.is_finite().then_some(v);
    if u.bytes().all(|b| b.is_ascii_digit() || matches!(b, b'+' | b'-' | b'.' | b'E')) {
        if let Ok(v) = u.parse::<f64>() {
            return valid(v);
        }
        let b = u.as_bytes();
        for i in (1..b.len()).rev() {
            if matches!(b[i], b'+' | b'-') && b[i - 1] != b'E' {
                return format!("{}E{}", &u[..i], &u[i..]).parse::<f64>().ok().and_then(valid);
            }
        }
    }
    None
}

impl Entry {
    fn raw(&self, i: usize) -> &str {
        self.fields.get(i).map(String::as_str).unwrap_or("")
    }

    fn blank(&self, i: usize) -> bool {
        self.raw(i).is_empty()
    }

    fn text(&self, i: usize) -> String {
        self.raw(i).to_ascii_uppercase()
    }

    fn fail(&self, message: impl std::fmt::Display) -> Error {
        error(self.line, format!("{}: {message}", self.name))
    }

    fn int(&self, i: usize, what: &str) -> Result<Option<i64>> {
        let s = self.raw(i);
        if s.is_empty() {
            return Ok(None);
        }
        s.parse::<i64>().map(Some).map_err(|_| self.fail(format!("{what} `{s}` is not an integer")))
    }

    fn id(&self, i: usize, what: &str) -> Result<u32> {
        self.opt_id(i, what)?.ok_or_else(|| self.fail(format!("{what} is missing")))
    }

    fn opt_id(&self, i: usize, what: &str) -> Result<Option<u32>> {
        match self.int(i, what)? {
            None => Ok(None),
            Some(v) if v > 0 && v <= i64::from(MAX_LABEL) => Ok(Some(v as u32)),
            Some(v) => Err(self.fail(format!("{what} {v} is not 1 to {MAX_LABEL}"))),
        }
    }

    fn real(&self, i: usize, what: &str) -> Result<Option<f64>> {
        let s = self.raw(i);
        if s.is_empty() {
            return Ok(None);
        }
        parse_real(s).map(Some).ok_or_else(|| self.fail(format!("{what} `{s}` is not a number")))
    }

    fn real_or(&self, i: usize, what: &str, default: f64) -> Result<f64> {
        Ok(self.real(i, what)?.unwrap_or(default))
    }

    fn real_req(&self, i: usize, what: &str) -> Result<f64> {
        self.real(i, what)?.ok_or_else(|| self.fail(format!("{what} is missing")))
    }

    /// A component list (`123456` style): digits 1 to 6, each once.
    fn components(&self, i: usize, what: &str) -> Result<Vec<u8>> {
        let s = self.raw(i);
        let mut out = BTreeSet::new();
        for c in s.chars() {
            match c.to_digit(10) {
                Some(d @ 1..=6) => {
                    out.insert(d as u8);
                }
                _ => return Err(self.fail(format!("{what} `{s}` is not components 1 to 6"))),
            }
        }
        if out.is_empty() {
            return Err(self.fail(format!("{what} is missing")));
        }
        Ok(out.into_iter().collect())
    }

    /// Ids from field `from` on, with `A THRU B` ranges expanded and blanks skipped.
    fn ids_from(&self, from: usize, what: &str, budget: &mut usize) -> Result<Vec<u32>> {
        let mut out = Vec::new();
        let mut i = from;
        while i < self.fields.len() {
            if self.blank(i) {
                i += 1;
                continue;
            }
            if self.text(i) == "THRU" {
                let (Some(&a), Some(b)) = (out.last(), self.opt_id(i + 1, what)?) else {
                    return Err(self.fail(format!("THRU without both ends in {what}")));
                };
                if b < a {
                    return Err(self.fail(format!("{what} {a} THRU {b} runs backwards")));
                }
                let n = (b - a) as usize;
                *budget = budget.checked_sub(n).ok_or_else(|| self.fail(format!("{what} {a} THRU {b} is too long")))?;
                out.extend(a + 1..=b);
                i += 2;
                continue;
            }
            out.push(self.id(i, what)?);
            i += 1;
        }
        Ok(out)
    }

    fn ensure_blank(&self, from: usize, to: usize, what: &str) -> Result<()> {
        for i in from..to.min(self.fields.len()) {
            if !self.blank(i) && parse_real(self.raw(i)).is_none_or(|v| v != 0.0) {
                return Err(self.fail(format!("{what} (`{}`) is not read", self.raw(i))));
            }
        }
        Ok(())
    }
}

// ---------------------------------------------------------------------------------------------
// Case control

#[derive(Debug, Clone, Default)]
struct Subcase {
    id: u32,
    label: Option<String>,
    spc: Option<u32>,
    mpc: Option<u32>,
    load: Option<u32>,
    line: usize,
}

struct Control {
    subcases: Vec<Subcase>,
    /// The case control's `SET`s of ids (by id: the ids and the statement's line).
    sets: BTreeMap<u32, (Vec<u32>, usize)>,
    unknown: Vec<Unknown>,
    warnings: Vec<String>,
}

/// A case control `SET n = …` of ids and `a THRU b` ranges; `None` for other sets (ALL, reals).
fn case_set(statement: &str, budget: &mut usize) -> Option<(u32, Vec<u32>)> {
    let (head, list) = statement.split_once('=')?;
    let id = head.trim()[3..].trim().parse().ok()?;
    let mut out: Vec<u32> = Vec::new();
    let words: Vec<String> = list.split(|c: char| c == ',' || c.is_whitespace()).filter(|w| !w.is_empty()).map(str::to_ascii_uppercase).collect();
    let mut i = 0;
    while i < words.len() {
        if words[i] == "THRU" {
            let (a, b): (u32, u32) = (*out.last()?, words.get(i + 1)?.parse().ok()?);
            *budget = budget.checked_sub(b.checked_sub(a)? as usize)?;
            out.extend(a + 1..=b);
            i += 2;
            continue;
        }
        out.push(words[i].parse().ok()?);
        i += 1;
    }
    Some((id, out))
}

fn case_error(line: usize, message: impl Into<String>) -> Error {
    error(line, message)
}

/// Case control requests that only ask for output (or echo) and are read as the step's default output.
const OUTPUT: [&str; 21] = [
    "DISP", "SPCF", "STRE", "STRA", "FORC", "OLOA", "GPFO", "ESE", "ELST", "MPCF", "ECHO", "SET", "MAXL", "LINE", "SUBT", "TITL", "ELFO", "GPST",
    "VECT", "PRES", "OUTP",
];

fn control(lexed: &Lexed) -> Result<Control> {
    let mut unknown = Vec::new();
    let mut warnings = Vec::new();
    let mut solution: Option<(usize, String)> = None;
    for (line, s) in lexed.executive.iter().chain(lexed.case.iter()) {
        let upper = s.to_ascii_uppercase();
        let mut words = upper.split_whitespace();
        if words.next() == Some("SOL") {
            solution = Some((*line, words.collect::<Vec<_>>().join(" ")));
        }
    }
    match &solution {
        Some((_, sol)) if sol == "101" || sol == "SESTATIC" => {}
        Some((line, sol)) => return Err(error(*line, format!("SOL {sol} is not read: this reader takes linear statics (SOL 101)"))),
        None if lexed.run => warnings.push("no SOL statement: read as linear statics (SOL 101)".into()),
        None => {}
    }
    let mut global = Subcase::default();
    let mut subcases: Vec<Subcase> = Vec::new();
    let mut sets = BTreeMap::new();
    let mut budget = MAX_FIELDS * 8;
    let int_value = |line: usize, key: &str, value: &str| -> Result<u32> {
        value.trim().parse::<u32>().map_err(|_| case_error(line, format!("{key} = {value}: give a set id")))
    };
    for (line, s) in &lexed.case {
        let line = *line;
        let upper = s.to_ascii_uppercase();
        let first = upper.split(|c: char| c.is_whitespace() || c == '=' || c == '(').next().unwrap_or("");
        if first == "SOL" || first == "TIME" || first == "DIAG" || first == "ID" {
            continue;
        }
        if first == "SUBCASE" {
            let id = upper["SUBCASE".len()..].trim().parse::<u32>().map_err(|_| case_error(line, "SUBCASE needs its number"))?;
            if subcases.iter().any(|c| c.id == id) {
                return Err(case_error(line, format!("SUBCASE {id} appears twice")));
            }
            subcases.push(Subcase { id, line, label: None, ..global.clone() });
            continue;
        }
        if matches!(first, "SUBCOM" | "SYMCOM" | "SYM" | "REPCASE") {
            return Err(case_error(line, format!("{first} (combined or symmetry subcases) is not read")));
        }
        let Some((key, value)) = s.split_once('=') else {
            unknown.push(Unknown { keyword: first.to_string(), line });
            continue;
        };
        let key = key.split('(').next().unwrap_or("").trim().to_ascii_uppercase();
        let value = value.trim();
        let target = subcases.last_mut().unwrap_or(&mut global);
        // the same selection given twice in one subcase: the last, as Nastran takes it (UWM 602), and said
        let mut again = |slot: &mut Option<u32>, what: &str, value: u32| {
            if slot.is_some_and(|old| old != value) {
                warnings.push(format!("{what} given twice (line {line}): {what} = {value} is read, the last, as Nastran does"));
            }
            *slot = Some(value);
        };
        match key.as_str() {
            "SPC" => again(&mut target.spc, "SPC", int_value(line, "SPC", value)?),
            "MPC" => again(&mut target.mpc, "MPC", int_value(line, "MPC", value)?),
            "LOAD" => again(&mut target.load, "LOAD", int_value(line, "LOAD", value)?),
            "LABEL" => target.label = Some(value.to_string()),
            "ANALYSIS" if value.eq_ignore_ascii_case("STATICS") => {}
            "ANALYSIS" => return Err(case_error(line, format!("ANALYSIS = {value} is not read: this reader takes statics"))),
            k if k.starts_with("SET ") => {
                if let Some((id, ids)) = case_set(s, &mut budget) {
                    sets.insert(id, (ids, line));
                }
            }
            k if OUTPUT.iter().any(|o| k.starts_with(o)) => {}
            k if k.starts_with("PARAM") => {}
            _ => unknown.push(Unknown { keyword: key.clone(), line }),
        }
    }
    if subcases.is_empty() && lexed.run {
        subcases.push(Subcase { id: 1, line: 1, ..global });
    }
    Ok(Control { subcases, sets, unknown, warnings })
}

// ---------------------------------------------------------------------------------------------
// Bulk data records

#[derive(Debug, Clone, Copy)]
enum Theta {
    Angle(f64),
    Mcid(u32),
}

#[derive(Debug, Clone)]
struct ShellElement {
    pid: u32,
    theta: Theta,
    zoffs: f64,
}

#[derive(Debug, Clone)]
struct BeamElement {
    pid: u32,
    /// The orientation vector, in the basic system.
    v: [f64; 3],
}

#[derive(Debug, Clone)]
enum ElementData {
    Shell(ShellElement),
    Beam(BeamElement),
}

#[derive(Debug, Clone)]
struct ElementRecord {
    kind: ElementKind,
    nodes: Vec<u32>,
    data: ElementData,
    line: usize,
    component: Option<u32>,
}

#[derive(Debug, Clone)]
enum Property {
    Shell { mid: u32, thickness: f64, line: usize },
    Composite { z0: Option<f64>, plies: Vec<(u32, f64, f64)>, line: usize },
    Beam { mid: u32, profile: BeamProfile, theory: BeamTheory, line: usize, card: &'static str },
}

impl Property {
    fn line(&self) -> usize {
        match self {
            Property::Shell { line, .. } | Property::Composite { line, .. } | Property::Beam { line, .. } => *line,
        }
    }
}

#[derive(Debug, Clone)]
struct MaterialRecord {
    material: Material,
    lamina: bool,
    line: usize,
    /// A MAT1's G when E, G and ν are all given and G is not E/2(1+ν): Nastran uses all three --
    /// E and ν in the plane of a shell, G in its transverse shear; E in a beam's extension and
    /// bending, G in its torsion and transverse shear (Quick Reference Guide, MAT1).
    shear: Option<f64>,
}

#[derive(Debug, Clone, Default)]
struct LoadSet {
    gravity: Vec<[f64; 3]>,
    /// Shell pressures (along the element normal) by element.
    pressure: BTreeMap<u32, f64>,
    force: BTreeMap<u32, [f64; 3]>,
    moment: BTreeMap<u32, [f64; 3]>,
}

#[derive(Default)]
struct Bulk {
    coordinates: coordinates::Coordinates,
    grids: BTreeMap<u32, ([f64; 3], usize)>,
    permanent: BTreeMap<Vec<u8>, Vec<u32>>,
    elements: BTreeMap<u32, ElementRecord>,
    properties: BTreeMap<u32, Property>,
    materials: BTreeMap<u32, MaterialRecord>,
    rbe2: Vec<(u32, u32, Vec<u8>, Vec<u32>, usize, Option<u32>)>,
    /// RBE3s as read: eid, reference grid, its components, the weighted grids, line, component.
    rbe3: Vec<(u32, u32, Vec<u8>, Vec<u32>, usize, Option<u32>)>,
    /// CONM1s and CONM2s: eid, grid, card, mass per direction, inertia (the model's [I11, I22, I33,
    /// I12, I13, I23]), line, component.
    masses: Vec<(u32, u32, &'static str, [f64; 3], Option<[f64; 6]>, usize, Option<u32>)>,
    mpc: BTreeMap<u32, Vec<(Vec<(u32, u8, f64)>, usize)>>,
    mpcadd: BTreeMap<u32, (Vec<u32>, usize)>,
    spc1: BTreeMap<u32, BTreeMap<Vec<u8>, BTreeSet<u32>>>,
    spc: BTreeMap<u32, Vec<(u32, Vec<u8>, f64, usize)>>,
    spcadd: BTreeMap<u32, (Vec<u32>, usize)>,
    loads: BTreeMap<u32, LoadSet>,
    /// Pressures by element range still to check against the elements (`PLOAD4 … THRU`).
    load_lines: BTreeMap<u32, usize>,
    combinations: BTreeMap<u32, (f64, Vec<(f64, u32)>, usize)>,
    wtmass: f64,
    unknown: Vec<Unknown>,
    warnings: Vec<String>,
}

/// A general beam section's printed numbers: a J above I1 + I2 by the print's rounding is read as
/// the sum (the model refuses a J above the polar moment), and I1 + I2 under A²/2π, a disc's (the
/// least any section has), by a print's rounding is read as given; each said once.
fn printed_section(warnings: &mut Vec<String>, card: &str, pid: u32, line: usize, a: f64, i1: f64, i2: f64, j: f64) -> f64 {
    let polar = i1 + i2;
    let j = if j > polar && j <= polar * (1.0 + PRINTED) {
        warnings.push(format!("{card} {pid} (line {line}): J {j} exceeds I1 + I2 = {polar} by the print's rounding; read as {polar}"));
        polar
    } else {
        j
    };
    let disc = a * a / (2.0 * std::f64::consts::PI);
    if polar < disc * (1.0 - 1e-12) {
        warnings.push(format!(
            "{card} {pid} (line {line}): I1 + I2 = {polar} is {:.2} ppm below A²/2π = {disc}, a disc's (the print's rounding); read as given",
            (disc - polar) / disc * 1e6
        ));
    }
    j
}

fn insert_once<T>(map: &mut BTreeMap<u32, T>, id: u32, value: T, e: &Entry, what: &str) -> Result<()> {
    if map.insert(id, value).is_some() {
        return Err(e.fail(format!("{what} {id} is defined twice")));
    }
    Ok(())
}

fn bulk(entries: &[Entry], limits: Limits) -> Result<Bulk> {
    let mut b = Bulk { wtmass: 1.0, ..Bulk::default() };
    let mut budget = limits.members;
    for (k, e) in entries.iter().enumerate() {
        check_work(k)?;
        match e.name.as_str() {
            "CORD2R" => b.coordinates.insert(e)?,
            "CORD2C" | "CORD2S" | "CORD1R" | "CORD1C" | "CORD1S" => {
                b.coordinates.insert(e)?;
                b.unknown.push(Unknown { keyword: e.name.clone(), line: e.line });
            }
            "GRID" => {
                let id = e.id(0, "grid id")?;
                if e.int(1, "CP")?.is_some_and(|c| c != 0) {
                    return Err(e.fail(format!("grid {id}: coordinate system CP {} is not read; give basic coordinates", e.raw(1))));
                }
                if e.int(5, "CD")?.is_some_and(|c| c != 0) {
                    return Err(e.fail(format!("grid {id}: displacement coordinate system CD {} is not read", e.raw(5))));
                }
                if e.int(7, "SEID")?.is_some_and(|c| c != 0) {
                    return Err(e.fail(format!("grid {id}: superelement {} is not read", e.raw(7))));
                }
                let xyz = [e.real_or(2, "X1", 0.0)?, e.real_or(3, "X2", 0.0)?, e.real_or(4, "X3", 0.0)?];
                if b.grids.len() >= limits.nodes {
                    return Err(Error::Limit(format!("more than {} grids", limits.nodes)));
                }
                insert_once(&mut b.grids, id, (xyz, e.line), e, "grid")?;
                if !e.blank(6) {
                    b.permanent.entry(e.components(6, "PS")?).or_default().push(id);
                }
            }
            "CQUAD4" | "CTRIA3" => {
                let (kind, n) = if e.name == "CQUAD4" { (ElementKind::Quad4, 4) } else { (ElementKind::Tri3, 3) };
                let eid = e.id(0, "element id")?;
                let pid = e.opt_id(1, "PID")?.unwrap_or(eid);
                let nodes = (0..n).map(|i| e.id(2 + i, "grid")).collect::<Result<Vec<_>>>()?;
                let t = 2 + n;
                let theta = match e.raw(t) {
                    "" => Theta::Angle(0.0),
                    s if s.contains('.') || s.to_ascii_uppercase().contains('E') => Theta::Angle(e.real_req(t, "THETA")?),
                    _ => Theta::Mcid(u32::try_from(e.int(t, "MCID")?.unwrap_or(0)).map_err(|_| e.fail("MCID is negative"))?),
                };
                let zoffs = e.real_or(t + 1, "ZOFFS", 0.0)?;
                e.ensure_blank(if n == 4 { 10 } else { 11 }, 16, "a corner thickness (T1…)")?;
                if b.elements.len() >= limits.elements {
                    return Err(Error::Limit(format!("more than {} elements", limits.elements)));
                }
                let data = ElementData::Shell(ShellElement { pid, theta, zoffs });
                insert_once(&mut b.elements, eid, ElementRecord { kind, nodes, data, line: e.line, component: e.component }, e, "element")?;
            }
            "CBEAM" | "CBAR" => {
                let eid = e.id(0, "element id")?;
                let pid = e.opt_id(1, "PID")?.unwrap_or(eid);
                let nodes = vec![e.id(2, "GA")?, e.id(3, "GB")?];
                let g0 = !e.raw(4).is_empty() && !e.raw(4).contains('.') && e.blank(5) && e.blank(6);
                let v = if g0 {
                    // resolved against the grids once all are read
                    [f64::NAN, e.id(4, "G0")? as f64, 0.0]
                } else if e.blank(4) && e.blank(5) && e.blank(6) {
                    return Err(e.fail(format!("beam {eid}: give its orientation vector or G0 (BEAMOR and BAROR defaults are not read)")));
                } else {
                    [e.real_or(4, "X1", 0.0)?, e.real_or(5, "X2", 0.0)?, e.real_or(6, "X3", 0.0)?]
                };
                let offt = e.text(7);
                if !offt.is_empty() && !offt.starts_with('G') && !offt.starts_with('B') {
                    return Err(e.fail(format!("beam {eid}: OFFT {offt} is not read")));
                }
                if [8, 9].iter().any(|&i| e.int(i, "pin flag").is_ok_and(|p| p.is_some_and(|p| p != 0))) {
                    return Err(e.fail(format!("beam {eid}: pin flags PA/PB are not read")));
                }
                e.ensure_blank(10, 16, "a beam offset (W1A…W3B)")?;
                e.ensure_blank(16, 18, "a warping grid (SA, SB)")?;
                if b.elements.len() >= limits.elements {
                    return Err(Error::Limit(format!("more than {} elements", limits.elements)));
                }
                let data = ElementData::Beam(BeamElement { pid, v });
                insert_once(
                    &mut b.elements,
                    eid,
                    ElementRecord { kind: ElementKind::Beam2, nodes, data, line: e.line, component: e.component },
                    e,
                    "element",
                )?;
            }
            "PSHELL" => {
                let pid = e.id(0, "PID")?;
                let mid = e.id(1, "MID1")?;
                let thickness = e.real_req(2, "T")?;
                if thickness <= 0.0 {
                    return Err(e.fail(format!("PSHELL {pid}: thickness {thickness} is not positive")));
                }
                match e.int(3, "MID2")? {
                    Some(m) if m == i64::from(mid) => {}
                    None => return Err(e.fail(format!("PSHELL {pid}: no MID2 (a membrane without bending) is not read"))),
                    Some(m) => return Err(e.fail(format!("PSHELL {pid}: MID2 {m} differs from MID1 {mid} (not read)"))),
                }
                if e.real(4, "12I/T**3")?.is_some_and(|r| (r - 1.0).abs() > PLAIN_BENDING) {
                    return Err(e.fail(format!("PSHELL {pid}: 12I/T³ {} is not read (1 only)", e.raw(4))));
                }
                match e.int(5, "MID3")? {
                    Some(m) if m == i64::from(mid) => {}
                    None => b.warnings.push(format!(
                        "PSHELL {pid} (line {}): no MID3, which Nastran reads as rigid in transverse shear; the shell here keeps its transverse shear flexibility",
                        e.line
                    )),
                    Some(m) => return Err(e.fail(format!("PSHELL {pid}: MID3 {m} differs from MID1 {mid} (not read)"))),
                }
                if e.real(6, "TS/T")?.is_some_and(|r| (r - 5.0 / 6.0).abs() > 1e-4) {
                    return Err(e.fail(format!("PSHELL {pid}: TS/T {} is not read (5/6 only)", e.raw(6))));
                }
                e.ensure_blank(7, 8, "non-structural mass NSM")?;
                e.ensure_blank(10, 11, "MID4 (membrane–bending coupling)")?;
                insert_once(&mut b.properties, pid, Property::Shell { mid, thickness, line: e.line }, e, "property")?;
            }
            "PCOMP" => {
                let pid = e.id(0, "PID")?;
                let z0 = e.real(1, "Z0")?;
                e.ensure_blank(2, 3, "non-structural mass NSM")?;
                let lam = e.text(7);
                if !lam.is_empty() && lam != "SYM" {
                    return Err(e.fail(format!("PCOMP {pid}: LAM {lam} is not read (blank or SYM)")));
                }
                let mut plies: Vec<(u32, f64, f64)> = Vec::new();
                let mut i = 8;
                while i < e.fields.len() {
                    if (i..i + 4).all(|j| e.blank(j)) {
                        i += 4;
                        continue;
                    }
                    let mid = match e.opt_id(i, "MID")? {
                        Some(m) => m,
                        None => plies.last().map(|p| p.0).ok_or_else(|| e.fail(format!("PCOMP {pid}: the first ply has no MID")))?,
                    };
                    let t = match e.real(i + 1, "T")? {
                        Some(t) => t,
                        None => plies.last().map(|p| p.1).ok_or_else(|| e.fail(format!("PCOMP {pid}: the first ply has no T")))?,
                    };
                    if t <= 0.0 {
                        return Err(e.fail(format!("PCOMP {pid}: ply thickness {t} is not positive")));
                    }
                    plies.push((mid, t, e.real_or(i + 2, "THETA", 0.0)?));
                    i += 4;
                }
                if plies.is_empty() {
                    return Err(e.fail(format!("PCOMP {pid} has no plies")));
                }
                if lam == "SYM" {
                    let mirror: Vec<_> = plies.iter().rev().copied().collect();
                    plies.extend(mirror);
                }
                insert_once(&mut b.properties, pid, Property::Composite { z0, plies, line: e.line }, e, "property")?;
            }
            "PBEAML" => {
                let pid = e.id(0, "PID")?;
                let mid = e.id(1, "MID")?;
                let group = e.text(2);
                if !group.is_empty() && group != "MSCBML0" {
                    return Err(e.fail(format!("PBEAML {pid}: group {group} is not read")));
                }
                let shape = e.text(3);
                let n = match shape.as_str() {
                    "BAR" | "TUBE" => 2,
                    "ROD" => 1,
                    "I" => 6,
                    "BOX" => 4,
                    _ => return Err(e.fail(format!("PBEAML {pid}: section type {shape} is not read (BAR, ROD, TUBE, I, BOX)"))),
                };
                let dims = (0..n).map(|k| e.real_req(8 + k, "DIM")).collect::<Result<Vec<f64>>>()?;
                e.ensure_blank(8 + n, 9 + n, "non-structural mass NSM")?;
                // Further stations (SO, X/XB, DIMs, NSM) must repeat end A's dimensions.
                let mut i = 9 + n;
                while i < e.fields.len() {
                    if e.blank(i) && e.blank(i + 1) {
                        i += 2 + n + 1;
                        continue;
                    }
                    for (k, &want) in dims.iter().enumerate() {
                        let d = e.real(i + 2 + k, "DIM")?.unwrap_or(want);
                        if (d - want).abs() > SAME * want.abs().max(1.0) {
                            return Err(
                                e.fail(format!("PBEAML {pid}: a tapered beam (DIM{} {d} at a later station, {want} at end A) is not read", k + 1))
                            );
                        }
                    }
                    i += 2 + n + 1;
                }
                let (w, h) = (dims[0], dims.get(1).copied().unwrap_or(0.0));
                let profile = match shape.as_str() {
                    "BAR" => BeamProfile::Rectangle { width: w, height: h },
                    "ROD" => BeamProfile::Circle { radius: w },
                    "TUBE" if h > 0.0 => BeamProfile::Pipe { radius: w, thickness: w - h },
                    "TUBE" => BeamProfile::Circle { radius: w },
                    "I" if dims[1] == dims[2] && dims[4] == dims[5] => {
                        BeamProfile::I { height: dims[0], width: dims[1], web: dims[3], flange: dims[4] }
                    }
                    "BOX" if dims[2] == dims[3] => BeamProfile::Box { width: dims[0], height: dims[1], thickness: dims[2] },
                    _ => return Err(e.fail(format!("PBEAML {pid}: an unsymmetric {shape} (unequal flanges or walls) is not read"))),
                };
                insert_once(&mut b.properties, pid, Property::Beam { mid, profile, theory: BeamTheory::Timoshenko, line: e.line, card: "PBEAM" }, e, "property")?;
            }
            "PBEAM" => {
                let pid = e.id(0, "PID")?;
                let mid = e.id(1, "MID")?;
                let a = e.real_req(2, "A")?;
                let i1 = e.real_or(3, "I1", 0.0)?;
                let i2 = e.real_or(4, "I2", 0.0)?;
                let j = e.real_or(6, "J", 0.0)?;
                if e.real_or(5, "I12", 0.0)? != 0.0 {
                    return Err(e.fail(format!("PBEAM {pid}: a product of inertia I12 is not read (principal axes only)")));
                }
                e.ensure_blank(7, 8, "non-structural mass NSM")?;
                let end_a = [a, i1, i2, 0.0, j];
                let mut i = 8;
                let mut station = false;
                let mut k = (1.0, 1.0);
                while i < e.fields.len() {
                    let so = e.text(i);
                    if matches!(so.as_str(), "YES" | "YESA" | "NO") {
                        for (q, &want) in end_a.iter().enumerate() {
                            let got = e.real(i + 2 + q, "station property")?.unwrap_or(want);
                            if (got - want).abs() > SAME * want.abs().max(1e-30) {
                                return Err(
                                    e.fail(format!("PBEAM {pid}: a tapered beam (a later station's property {got}, {want} at end A) is not read"))
                                );
                            }
                        }
                        e.ensure_blank(i + 7, i + 8, "non-structural mass NSM")?;
                        station = true;
                        i += if so == "YES" { 16 } else { 8 };
                    } else if i == 8 && !station {
                        // end A's stress recovery points
                        i += 8;
                    } else {
                        k = (e.real_or(i, "K1", 1.0)?, e.real_or(i + 1, "K2", 1.0)?);
                        e.ensure_blank(i + 2, i + 8, "shear relief, warping or non-structural inertia (S1…CW)")?;
                        e.ensure_blank(i + 8, i + 16, "an offset of the centre of mass or of the neutral axis (M1A…N2B)")?;
                        break;
                    }
                }
                let theory = match k {
                    (k1, k2) if k1 == 0.0 && k2 == 0.0 => BeamTheory::EulerBernoulli,
                    (k1, k2) if k1 > 0.0 && k2 > 0.0 => BeamTheory::Timoshenko,
                    _ => return Err(e.fail(format!("PBEAM {pid}: shear factors K1 {} and K2 {} (one zero, or negative) are not read", k.0, k.1))),
                };
                let j = printed_section(&mut b.warnings, "PBEAM", pid, e.line, a, i1, i2, j);
                let profile = BeamProfile::General { area: a, iy: i1, iz: i2, torsion: j, shear_y: k.1 * a, shear_z: k.0 * a };
                insert_once(&mut b.properties, pid, Property::Beam { mid, profile, theory, line: e.line, card: "PBEAM" }, e, "property")?;
            }
            "MAT1" => {
                let mid = e.id(0, "MID")?;
                let (young, g_given, nu) = (e.real(1, "E")?, e.real(2, "G")?, e.real(3, "NU")?);
                let mut shear = None;
                let (young, poisson) = match (young, g_given, nu) {
                    (Some(y), g, Some(n)) => {
                        if let Some(g) = g
                            && ((y / (2.0 * (1.0 + n)) - g) / g).abs() > 0.01
                        {
                            b.warnings.push(format!(
                                "MAT1 {mid} (line {}): G {g} differs from E/2(1+ν) = {:.6}; read as Nastran uses the three: E and ν in a shell's plane and a beam's bending, G in transverse shear and torsion",
                                e.line,
                                y / (2.0 * (1.0 + n))
                            ));
                            shear = Some(g);
                        }
                        (y, n)
                    }
                    (Some(y), Some(g), None) => (y, y / (2.0 * g) - 1.0),
                    (None, Some(g), Some(n)) => (2.0 * g * (1.0 + n), n),
                    _ => return Err(e.fail(format!("MAT1 {mid}: give two of E, G and ν"))),
                };
                // a blank density is Nastran's 0: massless, not unknown
                let density = Some(e.real_or(4, "RHO", 0.0)?);
                let material = Material { elastic: Some(Elastic::Isotropic { young, poisson }), density, ..Material::default() };
                insert_once(&mut b.materials, mid, MaterialRecord { material, lamina: false, line: e.line, shear }, e, "material")?;
            }
            "MAT8" => {
                let mid = e.id(0, "MID")?;
                let e1 = e.real_req(1, "E1")?;
                let e2 = e.real_req(2, "E2")?;
                let nu12 = e.real_req(3, "NU12")?;
                let g12 = e.real_req(4, "G12")?;
                let (g1z, g2z) = match (e.real(5, "G1Z")?, e.real(6, "G2Z")?) {
                    (Some(a), Some(b)) => (a, b),
                    _ => {
                        return Err(e.fail(format!(
                            "MAT8 {mid}: G1Z and G2Z blank (Nastran then drops the transverse shear flexibility); give the transverse shear moduli"
                        )));
                    }
                };
                let density = Some(e.real_or(7, "RHO", 0.0)?);
                let elastic = Elastic::EngineeringConstants { young: [e1, e2, e2], poisson: [nu12, 0.0, 0.0], shear: [g12, g1z, g2z] };
                let material = Material { elastic: Some(elastic), density, ..Material::default() };
                insert_once(&mut b.materials, mid, MaterialRecord { material, lamina: true, line: e.line, shear: None }, e, "material")?;
            }
            "PBAR" => {
                // PID MID A I1 I2 J NSM; C1…F2 (stress points); K1 K2 I12
                let pid = e.id(0, "PID")?;
                let mid = e.id(1, "MID")?;
                let a = e.real_req(2, "A")?;
                let (i1, i2, j) = (e.real_or(3, "I1", 0.0)?, e.real_or(4, "I2", 0.0)?, e.real_or(5, "J", 0.0)?);
                if e.real_or(6, "NSM", 0.0)? != 0.0 {
                    return Err(e.fail(format!("PBAR {pid}: non-structural mass NSM {} is not read", e.raw(6))));
                }
                if e.real_or(18, "I12", 0.0)? != 0.0 {
                    return Err(e.fail(format!("PBAR {pid}: a product of inertia I12 is not read (principal axes only)")));
                }
                // blank shear factors: no transverse shear flexibility (Quick Reference Guide, PBAR)
                let theory = match (e.real(16, "K1")?, e.real(17, "K2")?) {
                    (None, None) => BeamTheory::EulerBernoulli,
                    (Some(k1), Some(k2)) if k1 > 0.0 && k2 > 0.0 => BeamTheory::Timoshenko,
                    _ => return Err(e.fail(format!("PBAR {pid}: shear factors K1 {} and K2 {} (one blank, zero or negative) are not read", e.raw(16), e.raw(17)))),
                };
                let (k1, k2) = (e.real_or(16, "K1", 1.0)?, e.real_or(17, "K2", 1.0)?);
                let j = printed_section(&mut b.warnings, "PBAR", pid, e.line, a, i1, i2, j);
                let profile = BeamProfile::General { area: a, iy: i1, iz: i2, torsion: j, shear_y: k2 * a, shear_z: k1 * a };
                insert_once(&mut b.properties, pid, Property::Beam { mid, profile, theory, line: e.line, card: "PBAR" }, e, "property")?;
            }
            "CONM2" => {
                // EID G CID M X1 X2 X3; I11 I21 I22 I31 I32 I33
                let eid = e.id(0, "EID")?;
                let g = e.id(1, "G")?;
                if e.int(2, "CID")?.is_some_and(|c| c != 0) {
                    return Err(e.fail(format!("CONM2 {eid}: coordinate system CID {} is not read (basic only)", e.raw(2))));
                }
                let m = e.real_or(3, "M", 0.0)?;
                if [4, 5, 6].iter().any(|&i| e.real_or(i, "X", 0.0).is_ok_and(|x| x != 0.0)) {
                    return Err(e.fail(format!("CONM2 {eid}: a mass offset from its grid (X1…X3) is not read")));
                }
                let c = (8..14).map(|i| e.real_or(i, "inertia", 0.0)).collect::<Result<Vec<f64>>>()?;
                // Nastran's [I11 −I21 −I31; −I21 I22 −I32; −I31 −I32 I33]: the tensor's products are −I21, −I31, −I32
                let inertia = c.iter().any(|v| *v != 0.0).then(|| [c[0], c[2], c[5], -c[1], -c[3], -c[4]]);
                b.masses.push((eid, g, "CONM2", [m; 3], inertia, e.line, e.component));
            }
            "CONM1" => {
                // EID G CID M11 M21 M22 M31 M32; M33 M41 … M53; M54 … M66: the grid's 6 × 6 mass matrix
                let eid = e.id(0, "EID")?;
                let g = e.id(1, "G")?;
                if e.int(2, "CID")?.is_some_and(|c| c != 0) {
                    return Err(e.fail(format!("CONM1 {eid}: coordinate system CID {} is not read (basic only)", e.raw(2))));
                }
                let m = (3..24).map(|i| e.real_or(i, "Mij", 0.0)).collect::<Result<Vec<f64>>>()?;
                // lower triangle by rows from M11: index of Mij (i ≥ j, 1-based) in m
                let at = |i: usize, j: usize| i * (i - 1) / 2 + j - 1;
                if [(2, 1), (3, 1), (3, 2)].iter().any(|&(i, j)| m[at(i, j)] != 0.0) {
                    return Err(e.fail(format!("CONM1 {eid}: translational masses coupled between directions are not read")));
                }
                if (4..=6).any(|i| (1..=3).any(|j| m[at(i, j)] != 0.0)) {
                    return Err(e.fail(format!("CONM1 {eid}: translations coupled to rotations (a mass offset from its grid) are not read")));
                }
                let mass = [m[at(1, 1)], m[at(2, 2)], m[at(3, 3)]];
                // the rotations' block is the inertia tensor itself (no product-of-inertia sign convention)
                let t = [m[at(4, 4)], m[at(5, 5)], m[at(6, 6)], m[at(5, 4)], m[at(6, 4)], m[at(6, 5)]];
                let inertia = t.iter().any(|v| *v != 0.0).then_some(t);
                b.masses.push((eid, g, "CONM1", mass, inertia, e.line, e.component));
            }
            "RBE3" => {
                // EID (blank) REFGRID REFC; groups WTi Ci Gi,1 …; UM … not read
                let eid = e.id(0, "EID")?;
                let refgrid = e.id(2, "REFGRID")?;
                let refc = e.components(3, "REFC")?;
                let end = (4..e.fields.len()).find(|&i| e.text(i).starts_with("UM") || e.text(i).starts_with("ALPHA")).unwrap_or(e.fields.len());
                if end < e.fields.len() {
                    return Err(e.fail(format!("RBE3 {eid}: {} (dependent degrees of freedom of the reference or thermal expansion) is not read", e.text(end))));
                }
                let mut groups: Vec<(f64, Vec<u8>, Vec<u32>)> = Vec::new();
                let mut i = 4;
                while i < end {
                    if e.blank(i) {
                        i += 1;
                        continue;
                    }
                    let wt = e.real_req(i, "WT")?;
                    let c = e.components(i + 1, "C")?;
                    let mut k = i + 2;
                    let mut grids = Vec::new();
                    while k < end && !e.raw(k).contains('.') {
                        if !e.blank(k) {
                            grids.push(e.id(k, "G")?);
                        }
                        k += 1;
                    }
                    groups.push((wt, c, grids));
                    i = k;
                }
                // one weight and C 123 over every grid (as the customer decks write it): FieldZ's
                // distributing coupling, equal weights on the nodes' translations
                let (wt, c) = match groups.first() {
                    Some((w, c, _)) => (*w, c.clone()),
                    None => return Err(e.fail(format!("RBE3 {eid} has no weighted grids"))),
                };
                if groups.iter().any(|(w, cc, _)| *w != wt || *cc != c) || !(wt > 0.0) || c != [1, 2, 3] {
                    return Err(e.fail(format!("RBE3 {eid}: unequal weights or components other than 123 on the grids are not read (one weight, C 123)")));
                }
                let gms: Vec<u32> = groups.into_iter().flat_map(|(_, _, g)| g).collect();
                if gms.is_empty() {
                    return Err(e.fail(format!("RBE3 {eid} has no weighted grids")));
                }
                b.rbe3.push((eid, refgrid, refc, gms, e.line, e.component));
            }
            "RBE2" => {
                let eid = e.id(0, "EID")?;
                let gn = e.id(1, "GN")?;
                let cm = e.components(2, "CM")?;
                // dependent grids, then an optional thermal expansion coefficient (a real)
                let end = (3..e.fields.len()).find(|&i| e.raw(i).contains('.')).unwrap_or(e.fields.len());
                let mut probe = e.clone();
                probe.fields.truncate(end);
                let gms = probe.ids_from(3, "GM", &mut budget)?;
                if gms.is_empty() {
                    return Err(e.fail(format!("RBE2 {eid} has no dependent grids")));
                }
                b.rbe2.push((eid, gn, cm, gms, e.line, e.component));
            }
            "MPC" => {
                let sid = e.id(0, "SID")?;
                let mut terms = Vec::new();
                for row in 0..e.fields.len().div_ceil(8) {
                    for at in [8 * row + 1, 8 * row + 4] {
                        if e.blank(at) {
                            if !e.blank(at + 1) || !e.blank(at + 2) {
                                return Err(e.fail(format!("MPC {sid}: a term without its grid")));
                            }
                            continue;
                        }
                        let g = e.id(at, "grid")?;
                        let c = match e.int(at + 1, "component")? {
                            Some(c @ 1..=6) => c as u8,
                            other => return Err(e.fail(format!("MPC {sid}: grid {g} component {other:?} is not 1 to 6"))),
                        };
                        terms.push((g, c, e.real_req(at + 2, "coefficient")?));
                    }
                }
                b.mpc.entry(sid).or_default().push((terms, e.line));
            }
            "MPCADD" | "SPCADD" => {
                let sid = e.id(0, "SID")?;
                let ids = e.ids_from(1, "set", &mut budget)?;
                let map = if e.name == "MPCADD" { &mut b.mpcadd } else { &mut b.spcadd };
                insert_once(map, sid, (ids, e.line), e, &e.name)?;
            }
            "SPC1" => {
                let sid = e.id(0, "SID")?;
                let c = e.components(1, "C")?;
                let grids = e.ids_from(2, "grid", &mut budget)?;
                b.spc1.entry(sid).or_default().entry(c).or_default().extend(grids);
            }
            "SPC" => {
                let sid = e.id(0, "SID")?;
                for at in [1, 4] {
                    if e.blank(at) {
                        continue;
                    }
                    let g = e.id(at, "grid")?;
                    let c = e.components(at + 1, "C")?;
                    b.spc.entry(sid).or_default().push((g, c, e.real_or(at + 2, "D", 0.0)?, e.line));
                }
            }
            "GRAV" => {
                let sid = e.id(0, "SID")?;
                if e.int(1, "CID")?.is_some_and(|c| c != 0) {
                    return Err(e.fail(format!("GRAV {sid}: coordinate system CID {} is not read", e.raw(1))));
                }
                if e.int(6, "MB")?.is_some_and(|m| m != 0) {
                    return Err(e.fail(format!("GRAV {sid}: MB {} is not read", e.raw(6))));
                }
                let a = e.real_req(2, "A")?;
                let n = [e.real_or(3, "N1", 0.0)?, e.real_or(4, "N2", 0.0)?, e.real_or(5, "N3", 0.0)?];
                b.loads.entry(sid).or_default().gravity.push(n.map(|c| a * c));
                b.load_lines.entry(sid).or_insert(e.line);
            }
            "PLOAD4" => {
                let sid = e.id(0, "SID")?;
                let eid = e.id(1, "EID")?;
                let p = e.real_req(2, "P1")?;
                for i in 3..6 {
                    if e.real(i, "P")?.is_some_and(|q| q != p) {
                        return Err(e.fail(format!("PLOAD4 {sid}: element {eid}: corner pressures differ (not read)")));
                    }
                }
                let last = if e.text(6) == "THRU" {
                    e.id(7, "EID2")?
                } else {
                    if !e.blank(6) || !e.blank(7) {
                        return Err(e.fail(format!("PLOAD4 {sid}: element {eid}: a solid's face (G1, G3/G4) is not read")));
                    }
                    eid
                };
                if e.int(8, "CID")?.is_some_and(|c| c != 0) || (9..12).any(|i| e.real(i, "N").is_ok_and(|n| n.is_some_and(|n| n != 0.0))) {
                    return Err(e.fail(format!("PLOAD4 {sid}: element {eid}: a pressure along a given direction (CID, N) is not read")));
                }
                let (sorl, ldir) = (e.text(12), e.text(13));
                if !(sorl.is_empty() || sorl == "SURF") || !(ldir.is_empty() || ldir == "NORM") {
                    return Err(e.fail(format!("PLOAD4 {sid}: SORL {sorl} / LDIR {ldir} are not read")));
                }
                if last < eid || (last - eid) as usize > budget {
                    return Err(e.fail(format!("PLOAD4 {sid}: {eid} THRU {last} is not a range read")));
                }
                budget -= (last - eid) as usize;
                let set = b.loads.entry(sid).or_default();
                for id in eid..=last {
                    *set.pressure.entry(id).or_default() += p;
                }
                b.load_lines.entry(sid).or_insert(e.line);
            }
            "PLOAD2" => {
                let sid = e.id(0, "SID")?;
                let p = e.real_req(1, "P")?;
                let ids = e.ids_from(2, "element", &mut budget)?;
                let set = b.loads.entry(sid).or_default();
                for id in ids {
                    *set.pressure.entry(id).or_default() += p;
                }
                b.load_lines.entry(sid).or_insert(e.line);
            }
            "FORCE" | "MOMENT" => {
                let sid = e.id(0, "SID")?;
                let g = e.id(1, "grid")?;
                if e.int(2, "CID")?.is_some_and(|c| c != 0) {
                    return Err(e.fail(format!("{} {sid}: coordinate system CID {} is not read", e.name, e.raw(2))));
                }
                let f = e.real_req(3, "scale")?;
                let v = [e.real_or(4, "N1", 0.0)?, e.real_or(5, "N2", 0.0)?, e.real_or(6, "N3", 0.0)?].map(|c| f * c);
                let set = b.loads.entry(sid).or_default();
                let at = if e.name == "FORCE" { set.force.entry(g).or_default() } else { set.moment.entry(g).or_default() };
                for (s, c) in at.iter_mut().zip(v) {
                    *s += c;
                }
                b.load_lines.entry(sid).or_insert(e.line);
            }
            "LOAD" => {
                let sid = e.id(0, "SID")?;
                let s = e.real_req(1, "S")?;
                let mut parts = Vec::new();
                let mut i = 2;
                while i < e.fields.len() {
                    if e.blank(i) && e.blank(i + 1) {
                        i += 2;
                        continue;
                    }
                    parts.push((e.real_req(i, "Si")?, e.id(i + 1, "Li")?));
                    i += 2;
                }
                insert_once(&mut b.combinations, sid, (s, parts, e.line), e, "LOAD")?;
            }
            "PARAM" => match e.text(0).as_str() {
                "WTMASS" => b.wtmass = e.real_req(1, "WTMASS")?,
                // output, printing and solver choices that do not change a linear static answer
                "POST" | "OGEOM" | "PRTMAXIM" | "GRDPNT" | "MAXRATIO" | "BAILOUT" | "AUTOSPC" | "K6ROT" | "COUPMASS" | "PRGPST" | "NOCOMPS"
                | "SRCOMPS" | "OUGCORD" | "POSTEXT" => {}
                other => b.unknown.push(Unknown { keyword: format!("PARAM,{other}"), line: e.line }),
            },
            _ => b.unknown.push(Unknown { keyword: e.name.clone(), line: e.line }),
        }
    }
    b.coordinates.resolve()?;
    Ok(b)
}

// ---------------------------------------------------------------------------------------------
// The model

fn sub(a: [f64; 3], b: [f64; 3]) -> [f64; 3] {
    [a[0] - b[0], a[1] - b[1], a[2] - b[2]]
}
fn cross(a: [f64; 3], b: [f64; 3]) -> [f64; 3] {
    [a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0]]
}
fn dot(a: [f64; 3], b: [f64; 3]) -> f64 {
    a[0] * b[0] + a[1] * b[1] + a[2] * b[2]
}
fn unit(a: [f64; 3]) -> Option<[f64; 3]> {
    let n = dot(a, a).sqrt();
    (n > 0.0 && n.is_finite()).then(|| a.map(|c| c / n))
}

/// A shell element's material 1 direction: its G1–G2 edge turned by `degrees` about its normal.
fn turned_edge(p: &[[f64; 3]], degrees: f64) -> Option<[f64; 3]> {
    let normal = match p {
        [a, b, c] => cross(sub(*b, *a), sub(*c, *a)),
        [a, b, c, d] => cross(sub(*c, *a), sub(*d, *b)),
        _ => return None,
    };
    let n = unit(normal)?;
    let edge = sub(p[1], p[0]);
    let e = unit(sub(edge, n.map(|c| c * dot(edge, n))))?;
    let (s, c) = degrees.to_radians().sin_cos();
    let ne = cross(n, e);
    Some([e[0] * c + ne[0] * s, e[1] * c + ne[1] * s, e[2] * c + ne[2] * s])
}

struct Builder<'a> {
    units: &'a DisplaySystem,
    model: Model,
    taken: BTreeSet<String>,
    warnings: Vec<String>,
}

impl Builder<'_> {
    fn si(&self, q: Quantity, value: f64, line: usize) -> Result<f64> {
        self.units.to_si(q, value).map_err(|e| error(line, e.to_string()))
    }

    /// A valid model name from `base` (spaces and other characters `_`), unique among the read's.
    fn name(&mut self, base: String) -> String {
        let base = fieldcraft_model::suggest_name(&base).unwrap_or_else(|| "N".into());
        let name = (1..).map(|k| if k == 1 { base.clone() } else { format!("{base}_{k}") }).find(|n| !self.taken.contains(n)).unwrap_or(base);
        self.taken.insert(name.clone());
        name
    }

    fn add_set(&mut self, base: String, set: Set, line: usize) -> Result<String> {
        let name = self.name(base);
        self.model.add_set(&name, set).map_err(|e| error(line, e.to_string()))?;
        Ok(name)
    }
}

fn material_name(mid: u32, m: &MaterialRecord) -> String {
    format!("{} {mid}", if m.lamina { "MAT8" } else { "MAT1" })
}

/// A concave CQUAD4 (one interior angle above 180°) has an isoparametric Jacobian that changes
/// sign inside the element: integrating it as one quad is not meaningful. Split it along the
/// diagonal through the reflex corner into two CTRIA3, keeping the property, the component and the
/// node labels, and say so. Convex quads, including clockwise ones, are left alone.
fn split_concave_quads(b: &mut Bulk) {
    let mut next = b.elements.keys().max().copied().unwrap_or(0).saturating_add(1);
    let mut splits = Vec::new();
    for (&eid, rec) in b.elements.iter() {
        if rec.kind != ElementKind::Quad4 {
            continue;
        }
        let Some(p) = rec.nodes.iter().map(|n| b.grids.get(n).map(|g| g.0)).collect::<Option<Vec<_>>>() else { continue };
        if p.len() != 4 {
            continue;
        }
        let along = [p[1][0] + p[2][0] - p[0][0] - p[3][0], p[1][1] + p[2][1] - p[0][1] - p[3][1], p[1][2] + p[2][2] - p[0][2] - p[3][2]];
        let d1 = [p[2][0] - p[0][0], p[2][1] - p[0][1], p[2][2] - p[0][2]];
        let d2 = [p[3][0] - p[1][0], p[3][1] - p[1][1], p[3][2] - p[1][2]];
        let n = [d1[1] * d2[2] - d1[2] * d2[1], d1[2] * d2[0] - d1[0] * d2[2], d1[0] * d2[1] - d1[1] * d2[0]];
        let nn = (n[0] * n[0] + n[1] * n[1] + n[2] * n[2]).sqrt();
        if nn <= 0.0 {
            continue;
        }
        let e3 = [n[0] / nn, n[1] / nn, n[2] / nn];
        let dot = along[0] * e3[0] + along[1] * e3[1] + along[2] * e3[2];
        let a1 = [along[0] - dot * e3[0], along[1] - dot * e3[1], along[2] - dot * e3[2]];
        let l1 = (a1[0] * a1[0] + a1[1] * a1[1] + a1[2] * a1[2]).sqrt();
        if l1 <= 0.0 {
            continue;
        }
        let e1 = [a1[0] / l1, a1[1] / l1, a1[2] / l1];
        let e2 = [e3[1] * e1[2] - e3[2] * e1[1], e3[2] * e1[0] - e3[0] * e1[2], e3[0] * e1[1] - e3[1] * e1[0]];
        let centre = [(p[0][0] + p[1][0] + p[2][0] + p[3][0]) / 4.0, (p[0][1] + p[1][1] + p[2][1] + p[3][1]) / 4.0, (p[0][2] + p[1][2] + p[2][2] + p[3][2]) / 4.0];
        let local: Vec<[f64; 2]> = p.iter().map(|x| {
            let d = [x[0] - centre[0], x[1] - centre[1], x[2] - centre[2]];
            [d[0] * e1[0] + d[1] * e1[1] + d[2] * e1[2], d[0] * e2[0] + d[1] * e2[1] + d[2] * e2[2]]
        }).collect();
        let size = local.iter().map(|l| (l[0] * l[0] + l[1] * l[1]).sqrt()).fold(0.0f64, f64::max);
        let turn = |i: usize| {
            let (a, b, c) = (local[(i + 3) % 4], local[i], local[(i + 1) % 4]);
            (b[0] - a[0]) * (c[1] - b[1]) - (b[1] - a[1]) * (c[0] - b[0])
        };
        let turns = [turn(0), turn(1), turn(2), turn(3)];
        let positive: Vec<usize> = (0..4).filter(|&i| turns[i] > 1e-10 * size * size).collect();
        let negative: Vec<usize> = (0..4).filter(|&i| turns[i] < -1e-10 * size * size).collect();
        // exactly one reflex corner: split through it. Anything more twisted stays for the solver's
        // own diagnostic.
        if negative.len() == 1 && positive.len() == 3 {
            splits.push((eid, negative[0]));
        } else if positive.len() == 1 && negative.len() == 3 {
            splits.push((eid, positive[0]));
        }
    }
    for (eid, i) in splits {
        let Some(rec) = b.elements.remove(&eid) else { continue };
        let ns = &rec.nodes;
        let (a, b1, c, d) = (ns[i], ns[(i + 1) % 4], ns[(i + 2) % 4], ns[(i + 3) % 4]);
        let second = next;
        next += 1;
        let first_rec = ElementRecord { kind: ElementKind::Tri3, nodes: vec![a, b1, c], data: rec.data.clone(), line: rec.line, component: rec.component };
        let second_rec = ElementRecord { kind: ElementKind::Tri3, nodes: vec![a, c, d], data: rec.data, line: rec.line, component: rec.component };
        b.elements.insert(eid, first_rec);
        b.elements.insert(second, second_rec);
        b.warnings.push(format!("CQUAD4 {eid} (line {}): the quad is concave, so it is read as two triangles {eid} and {second} through its reflex corner (same property, same nodes)", rec.line));
    }
}

pub fn read_limited(text: &str, preset: Preset, limits: Limits) -> Result<Read> {
    if text.len() > MAX_INPUT_BYTES {
        return Err(error(1, "input exceeds 64 MiB"));
    }
    let lexed = lex(text)?;
    let control = control(&lexed)?;
    let mut b = bulk(&lexed.bulk, limits)?;
    split_concave_quads(&mut b);
    let units = DisplaySystem::new(preset);
    let mut model = Model::default();
    model.set_display_units(Some(units.clone()));
    let mut out = Builder { units: &units, model, taken: BTreeSet::new(), warnings: control.warnings };
    out.warnings.append(&mut b.warnings);

    // Nodes.
    for (k, (&id, &(xyz, line))) in b.grids.iter().enumerate() {
        check_work(k)?;
        let xyz = [out.si(Quantity::Length, xyz[0], line)?, out.si(Quantity::Length, xyz[1], line)?, out.si(Quantity::Length, xyz[2], line)?];
        out.model.set_node(id, xyz).map_err(|e| error(line, e.to_string()))?;
    }

    // Materials (densities scaled by WTMASS).
    let mut materials: BTreeMap<u32, (String, bool)> = BTreeMap::new();
    // a MAT1 whose G is its own: the beams' material (E, and the ν giving that G), made on first use
    let mut beam_specs: BTreeMap<u32, (Material, String)> = BTreeMap::new();
    let mut beam_materials: BTreeMap<u32, String> = BTreeMap::new();
    for (&mid, m) in &b.materials {
        let mut material = m.material.clone();
        material.elastic = match material.elastic {
            Some(Elastic::Isotropic { young, poisson }) => Some(Elastic::Isotropic { young: out.si(Quantity::Pressure, young, m.line)?, poisson }),
            Some(Elastic::EngineeringConstants { young, poisson, shear }) => Some(Elastic::EngineeringConstants {
                young: [
                    out.si(Quantity::Pressure, young[0], m.line)?,
                    out.si(Quantity::Pressure, young[1], m.line)?,
                    out.si(Quantity::Pressure, young[2], m.line)?,
                ],
                poisson,
                shear: [
                    out.si(Quantity::Pressure, shear[0], m.line)?,
                    out.si(Quantity::Pressure, shear[1], m.line)?,
                    out.si(Quantity::Pressure, shear[2], m.line)?,
                ],
            }),
            other => other,
        };
        material.density = match material.density {
            Some(r) => Some(out.si(Quantity::Density, r * b.wtmass, m.line)?),
            None => None,
        };
        let name = out.name(lexed.hypermesh.materials.get(&mid).cloned().unwrap_or_else(|| material_name(mid, m)));
        if let (Some(g), Some(Elastic::Isotropic { young, poisson })) = (m.shear, material.elastic.clone()) {
            let g = out.si(Quantity::Pressure, g, m.line)?;
            // shells: isotropic in the plane (G12 = E/2(1+ν)), G in transverse shear, as a one-ply lamina
            let in_plane = young / (2.0 * (1.0 + poisson));
            let lamina =
                Material { elastic: Some(Elastic::EngineeringConstants { young: [young; 3], poisson: [poisson; 3], shear: [in_plane, g, g] }), ..material.clone() };
            out.model.add_material(&name, lamina).map_err(|e| error(m.line, e.to_string()))?;
            materials.insert(mid, (name.clone(), true));
            // beams: E in extension and bending, G = E/2(1+ν′) in torsion and shear; made when a
            // beam uses it
            beam_specs.insert(mid, (Material { elastic: Some(Elastic::Isotropic { young, poisson: young / (2.0 * g) - 1.0 }), ..material }, name));
            continue;
        }
        out.model.add_material(&name, material).map_err(|e| error(m.line, e.to_string()))?;
        materials.insert(mid, (name, m.lamina));
    }
    let material_of = |mid: u32, line: usize, what: &str| -> Result<(String, bool)> {
        materials.get(&mid).cloned().ok_or_else(|| error(line, format!("{what}: material {mid} is not defined")))
    };

    // Elements, and their grouping into sections: shells by property, offset and material angle
    // rule; beams by property and local 1 direction.
    let point =
        |g: u32, line: usize| -> Result<[f64; 3]> { b.grids.get(&g).map(|p| p.0).ok_or_else(|| error(line, format!("grid {g} is not defined"))) };
    #[derive(PartialEq, Eq, PartialOrd, Ord)]
    enum Group {
        Shell { pid: u32, zoffs: u64 },
        Beam { pid: u32, axis: [u64; 3] },
    }
    let mut groups: BTreeMap<Group, Vec<u32>> = BTreeMap::new();
    let mut beam_axis: BTreeMap<u32, [f64; 3]> = BTreeMap::new();
    for (k, (&eid, rec)) in b.elements.iter().enumerate() {
        check_work(k)?;
        let corners = rec.nodes.iter().map(|&g| point(g, rec.line)).collect::<Result<Vec<_>>>()?;
        match &rec.data {
            ElementData::Shell(s) => {
                // Even an isotropic PSHELL must not hide a bad non-basic material frame.
                if let Theta::Mcid(cid) = s.theta
                    && cid != 0
                {
                    coordinates::projected_axis(&b, cid, &corners, eid, rec.line)?;
                }
                groups.entry(Group::Shell { pid: s.pid, zoffs: s.zoffs.to_bits() }).or_default().push(eid);
            }
            ElementData::Beam(beam) => {
                let v = if beam.v[0].is_nan() { sub(point(beam.v[1] as u32, rec.line)?, corners[0]) } else { beam.v };
                let x = unit(sub(corners[1], corners[0])).ok_or_else(|| error(rec.line, format!("CBEAM {eid}: its two grids coincide")))?;
                let z = unit(cross(x, v)).ok_or_else(|| error(rec.line, format!("CBEAM {eid}: the orientation vector lies along the beam")))?;
                // the same direction for every element of a section: rounded so last-bit noise does not split one
                let z = z.map(|c| (c * AXIS_GRID).round() / AXIS_GRID + 0.0);
                beam_axis.insert(eid, z);
                groups.entry(Group::Beam { pid: beam.pid, axis: z.map(f64::to_bits) }).or_default().push(eid);
            }
        }
        out.model.set_element(eid, rec.kind, rec.nodes.clone()).map_err(|e| error(rec.line, e.to_string()))?;
    }

    // HyperMesh components: the elements each comment heads, as component sets.
    let mut components: BTreeMap<u32, Vec<u32>> = BTreeMap::new();
    for (&eid, rec) in &b.elements {
        if let Some(c) = rec.component {
            components.entry(c).or_default().push(eid);
        }
    }
    // component set name by its elements, so a section of the same elements shares it
    let mut component_sets: BTreeMap<Vec<u32>, String> = BTreeMap::new();
    for (id, elements) in components {
        let name = lexed.hypermesh.components.get(&id).cloned().unwrap_or_else(|| format!("component {id}"));
        let line = b.elements[&elements[0]].line;
        let set = out.add_set(name, Set { elements: elements.clone(), component: true, ..Set::default() }, line)?;
        component_sets.insert(elements, set);
    }

    let mut section_names: BTreeSet<String> = BTreeSet::new();
    for (group, labels) in groups {
        let first = labels[0];
        let line = b.elements[&first].line;
        let (pid, base) = match &group {
            Group::Shell { pid, .. } | Group::Beam { pid, .. } => (*pid, *pid),
        };
        let property = b.properties.get(&pid).ok_or_else(|| error(line, format!("element {first}: property {pid} is not defined")))?.clone();
        let card = match (&property, &group) {
            (Property::Shell { .. }, Group::Shell { .. }) => "PSHELL",
            (Property::Composite { .. }, Group::Shell { .. }) => "PCOMP",
            (Property::Beam { card, .. }, Group::Beam { .. }) => card,
            _ => return Err(error(line, format!("element {first}: property {pid} (line {}) is not for this kind of element", property.line()))),
        };
        // a HyperMesh export's property name, else the card and its id
        let named = lexed.hypermesh.properties.get(&pid).cloned().unwrap_or_else(|| format!("{card} {base}"));
        // the section: the property's name (unique among sections); its set: a component of the
        // same elements, else one of its own
        let base = fieldcraft_model::suggest_name(&named).unwrap_or_else(|| "N".into());
        let section = (1..).map(|k| if k == 1 { base.clone() } else { format!("{base}_{k}") }).find(|n| !section_names.contains(n)).unwrap_or(base);
        section_names.insert(section.clone());
        let set = match component_sets.get(&labels) {
            Some(set) => set.clone(),
            None => out.add_set(section.clone(), Set { elements: labels.clone(), ..Set::default() }, line)?,
        };
        let formulation = Formulation::default();
        let (material, kind, formulation) = match property {
            Property::Beam { mid, profile, theory, line, .. } => {
                if let Some((beam, name)) = beam_specs.get(&mid)
                    && !beam_materials.contains_key(&mid)
                {
                    let Some(Elastic::Isotropic { poisson, .. }) = beam.elastic else { unreachable!() };
                    if !(poisson > -1.0 && poisson < 0.5) {
                        return Err(error(line, format!(
                            "property {pid}: MAT1 {mid}'s E and G give a beam Poisson's ratio E/2G − 1 = {poisson:.4}, outside −1…0.5; a beam of it is not read"
                        )));
                    }
                    let beam_name = out.name(format!("{name}_beam"));
                    out.model.add_material(&beam_name, beam.clone()).map_err(|e| error(line, e.to_string()))?;
                    beam_materials.insert(mid, beam_name);
                }
                let (material, lamina) = match beam_materials.get(&mid) {
                    Some(name) => (name.clone(), false),
                    None => material_of(mid, line, &format!("property {pid}"))?,
                };
                if lamina {
                    return Err(error(line, format!("property {pid}: a beam of a lamina (MAT8) is not read")));
                }
                let len = |v: f64| out.si(Quantity::Length, v, line);
                let area = |v: f64| out.si(Quantity::Area, v, line);
                let second = |v: f64| out.si(Quantity::SecondMomentOfArea, v, line);
                let profile = match profile {
                    BeamProfile::Rectangle { width, height } => BeamProfile::Rectangle { width: len(width)?, height: len(height)? },
                    BeamProfile::Circle { radius } => BeamProfile::Circle { radius: len(radius)? },
                    BeamProfile::Pipe { radius, thickness } => BeamProfile::Pipe { radius: len(radius)?, thickness: len(thickness)? },
                    BeamProfile::I { height, width, web, flange } => {
                        BeamProfile::I { height: len(height)?, width: len(width)?, web: len(web)?, flange: len(flange)? }
                    }
                    BeamProfile::Box { width, height, thickness } => {
                        BeamProfile::Box { width: len(width)?, height: len(height)?, thickness: len(thickness)? }
                    }
                    BeamProfile::General { area: a, iy, iz, torsion, shear_y, shear_z } => BeamProfile::General {
                        area: area(a)?,
                        iy: second(iy)?,
                        iz: second(iz)?,
                        torsion: second(torsion)?,
                        shear_y: area(shear_y)?,
                        shear_z: area(shear_z)?,
                    },
                };
                let orientation = beam_axis[&first];
                (material, SectionKind::Beam { profile, orientation }, Formulation { beam_theory: theory, ..formulation })
            }
            Property::Shell { mid, thickness, line } => {
                let (material, lamina) = material_of(mid, line, &format!("PSHELL {pid}"))?;
                let zoffs = b.elements[&first].data.zoffs();
                let offset = -zoffs / thickness;
                let t = out.si(Quantity::Length, thickness, line)?;
                if lamina {
                    let ply = Ply { material, thickness: t, angle: 0.0, points: PLY_POINTS };
                    let orientation = orientation(&b, &labels)?;
                    (String::new(), SectionKind::Composite { plies: vec![ply], offset, orientation }, formulation)
                } else {
                    (material, SectionKind::Shell { thickness: t, offset, points: SHELL_POINTS }, formulation)
                }
            }
            Property::Composite { z0, plies, line } => {
                let total: f64 = plies.iter().map(|p| p.1).sum();
                let zoffs = b.elements[&first].data.zoffs();
                let z0 = z0.unwrap_or(-total / 2.0);
                let offset = -(zoffs + z0 + total / 2.0) / total;
                let mut out_plies = Vec::with_capacity(plies.len());
                for (mid, t, angle) in plies {
                    let (material, _) = material_of(mid, line, &format!("PCOMP {pid}"))?;
                    out_plies.push(Ply { material, thickness: out.si(Quantity::Length, t, line)?, angle, points: PLY_POINTS });
                }
                let orientation = orientation(&b, &labels)?;
                (String::new(), SectionKind::Composite { plies: out_plies, offset, orientation }, formulation)
            }
        };
        // sections, couplings and boundary conditions are named as their sets (each kind its own namespace)
        out.model.add_section(&section, Section { set, material, kind, formulation, reference_point: None }).map_err(|e| error(line, e.to_string()))?;
    }

    // The case control's named sets of grids (`$HMSET` type 18).
    for (id, (name, kind)) in &lexed.hypermesh.sets {
        let Some((ids, line)) = control.sets.get(id) else { continue };
        if *kind != Some(18) {
            out.warnings.push(format!("SET {id} (`{name}`, line {line}) is not a set of grids: not read"));
            continue;
        }
        let nodes: Vec<u32> = ids.iter().copied().filter(|g| b.grids.contains_key(g)).collect();
        if nodes.len() != ids.len() {
            out.warnings.push(format!("SET {id} (`{name}`, line {line}): {} of its grids are not defined", ids.len() - nodes.len()));
        }
        if !nodes.is_empty() {
            out.add_set(name.clone(), Set { nodes, ..Set::default() }, *line)?;
        }
    }

    // Rigid elements.
    for (eid, gn, cm, gms, line, component) in &b.rbe2 {
        let mut nodes = gms.clone();
        nodes.sort_unstable();
        nodes.dedup();
        if nodes.contains(gn) {
            return Err(error(*line, format!("RBE2 {eid}: grid {gn} is both independent and dependent")));
        }
        for g in nodes.iter().chain([gn]) {
            point(*g, *line)?;
        }
        let set = out.add_set(format!("RBE2 {eid}"), Set { nodes, ..Set::default() }, *line)?;
        let dofs = Dofs::try_from(cm.clone()).map_err(|e| error(*line, e.to_string()))?;
        let component = component.and_then(|c| lexed.hypermesh.components.get(&c)).and_then(|n| fieldcraft_model::suggest_name(n));
        let coupling =
            Coupling { reference_point: String::new(), reference_node: Some(*gn), set: set.clone(), kind: CouplingKind::Kinematic, dofs, component };
        out.model.add_coupling(&set, coupling).map_err(|e| error(*line, e.to_string()))?;
    }
    let rbe2_lines: BTreeMap<u32, usize> = b.rbe2.iter().map(|r| (r.0, r.4)).collect();
    for (eid, refgrid, refc, gms, line, component) in &b.rbe3 {
        if let Some(other) = rbe2_lines.get(eid) {
            out.warnings.push(format!("RBE3 {eid} (line {line}) has the element id of RBE2 {eid} (line {other}); both are read, as couplings `RBE2 {eid}` and `RBE3 {eid}`"));
        }
        let mut nodes = gms.clone();
        nodes.sort_unstable();
        nodes.dedup();
        if nodes.contains(refgrid) {
            return Err(error(*line, format!("RBE3 {eid}: grid {refgrid} is both the reference and a weighted grid")));
        }
        for g in nodes.iter().chain([refgrid]) {
            point(*g, *line)?;
        }
        let set = out.add_set(format!("RBE3 {eid}"), Set { nodes, ..Set::default() }, *line)?;
        let dofs = Dofs::try_from(refc.clone()).map_err(|e| error(*line, e.to_string()))?;
        let component = component.and_then(|c| lexed.hypermesh.components.get(&c)).and_then(|n| fieldcraft_model::suggest_name(n));
        let coupling = Coupling {
            reference_point: String::new(),
            reference_node: Some(*refgrid),
            set: set.clone(),
            kind: CouplingKind::Distributing,
            dofs,
            component,
        };
        out.model.add_coupling(&set, coupling).map_err(|e| error(*line, e.to_string()))?;
    }

    // Point masses (CONM1, CONM2), with WTMASS as on densities.
    for (eid, g, card, m, inertia, line, _component) in &b.masses {
        point(*g, *line)?;
        if m.iter().all(|v| *v == 0.0) && inertia.is_none() {
            out.warnings.push(format!("{card} {eid} (line {line}): no mass and no inertia; left out"));
            continue;
        }
        let m = [out.si(Quantity::Mass, m[0] * b.wtmass, *line)?, out.si(Quantity::Mass, m[1] * b.wtmass, *line)?, out.si(Quantity::Mass, m[2] * b.wtmass, *line)?];
        let inertia = match inertia {
            Some(i) => Some(
                i.iter().map(|v| out.si(Quantity::RotaryInertia, v * b.wtmass, *line)).collect::<Result<Vec<f64>>>()?.try_into().unwrap_or([0.0; 6]),
            ),
            None => None,
        };
        let set = out.add_set(format!("{card} {eid}"), Set { nodes: vec![*g], ..Set::default() }, *line)?;
        let mass = if m.iter().all(|v| *v == 0.0) {
            None
        } else if m[0] == m[1] && m[1] == m[2] {
            Some(Mass::Isotropic(m[0]))
        } else {
            Some(Mass::Directional(m))
        };
        let pm = PointMass { target: Target::Set(set.clone()), mass, inertia };
        out.model.add_mass(&set, pm).map_err(|e| error(*line, e.to_string()))?;
    }

    // Equations, by MPC set (expanded through MPCADD): each set's entries read once, in the order
    // the subcases first select them; a step has in force the equations of the set its subcase
    // selects, and no others.
    let expand = |sid: u32| -> Vec<u32> {
        match b.mpcadd.get(&sid) {
            Some((ids, _)) => ids.clone(),
            None => vec![sid],
        }
    };
    let mut mpc_names: BTreeMap<u32, Vec<String>> = BTreeMap::new();
    let mut count = 0;
    for case in &control.subcases {
        let Some(sid) = case.mpc else { continue };
        for id in expand(sid) {
            if mpc_names.contains_key(&id) {
                continue;
            }
            let rows = b.mpc.get(&id).ok_or_else(|| error(case.line, format!("MPC {id} is not defined")))?;
            let mut names = Vec::with_capacity(rows.len());
            for (terms, line) in rows {
                let mut out_terms = Vec::with_capacity(terms.len());
                for &(g, c, a) in terms {
                    point(g, *line)?;
                    // a rotation's coefficient is a length (the equation is in lengths)
                    let coefficient = if c > 3 { out.si(Quantity::Length, a, *line)? } else { a };
                    out_terms.push(EquationTerm { node: Some(g), reference_point: None, dof: c, coefficient });
                }
                count += 1;
                let name = out.name(format!("MPC {id}-{count}"));
                out.model.add_equation(&name, Equation { terms: out_terms }).map_err(|e| error(*line, e.to_string()))?;
                names.push(name);
            }
            mpc_names.insert(id, names);
        }
    }
    let in_force = |mpc: Option<u32>| -> BTreeSet<&String> {
        mpc.map(|sid| expand(sid).iter().filter_map(|id| mpc_names.get(id)).flatten().collect()).unwrap_or_default()
    };
    let mut equations_off: Vec<(String, Vec<String>)> = Vec::new();

    // Boundary conditions, by SPC set (expanded through SPCADD) and the grids' permanent ones.
    let mut permanent = Vec::new();
    for (comps, nodes) in std::mem::take(&mut b.permanent) {
        let digits: String = comps.iter().map(|c| char::from(b'0' + c)).collect();
        let set = out.add_set(format!("GRID PS {digits}"), Set { nodes, ..Set::default() }, 1)?;
        permanent.push(add_bc(&mut out, &set, &comps, &[0.0; 6], 1)?);
    }
    let mut spc_names: BTreeMap<u32, Vec<String>> = BTreeMap::new();
    let mut spc_bcs = |out: &mut Builder<'_>, sid: u32, line: usize| -> Result<Vec<String>> {
        if let Some(names) = spc_names.get(&sid) {
            return Ok(names.clone());
        }
        let ids = match b.spcadd.get(&sid) {
            Some((ids, _)) => ids.clone(),
            None => vec![sid],
        };
        let mut names = Vec::new();
        for id in ids {
            let (one, many) = (b.spc.get(&id), b.spc1.get(&id));
            if one.is_none() && many.is_none() {
                return Err(error(line, format!("SPC {id} is not defined")));
            }
            for (comps, nodes) in many.into_iter().flatten() {
                for g in nodes {
                    point(*g, line)?;
                }
                let digits: String = comps.iter().map(|c| char::from(b'0' + c)).collect();
                let set = out.add_set(format!("SPC {id} {digits}"), Set { nodes: nodes.iter().copied().collect(), ..Set::default() }, line)?;
                names.push(add_bc(out, &set, comps, &[0.0; 6], line)?);
            }
            for (g, comps, d, at) in one.into_iter().flatten() {
                point(*g, *at)?;
                let digits: String = comps.iter().map(|c| char::from(b'0' + c)).collect();
                let set = out.add_set(format!("SPC {id} grid {g} {digits}"), Set { nodes: vec![*g], ..Set::default() }, *at)?;
                let mut values = [0.0; 6];
                for &c in comps {
                    values[usize::from(c) - 1] = if c <= 3 { out.si(Quantity::Length, *d, *at)? } else { *d };
                }
                names.push(add_bc(out, &set, comps, &values, *at)?);
            }
        }
        spc_names.insert(sid, names.clone());
        Ok(names)
    };

    // Loads: by set and scale, shared by the subcases that select the same.
    let mut load_names: BTreeMap<(u32, u64), Vec<String>> = BTreeMap::new();
    let mut load_of = |out: &mut Builder<'_>, sid: u32, scale: f64, line: usize| -> Result<Vec<String>> {
        if let Some(names) = load_names.get(&(sid, scale.to_bits())) {
            return Ok(names.clone());
        }
        let set = b.loads.get(&sid).ok_or_else(|| error(line, format!("load set {sid} has no GRAV, PLOAD4, PLOAD2, FORCE or MOMENT")))?;
        let at = b.load_lines.get(&sid).copied().unwrap_or(line);
        let suffix = if scale == 1.0 { String::new() } else { format!(" x{scale}") };
        let mut names = Vec::new();
        if !set.gravity.is_empty() {
            let mut g = [0.0; 3];
            for a in &set.gravity {
                for (s, c) in g.iter_mut().zip(a) {
                    *s += c * scale;
                }
            }
            let acceleration =
                [out.si(Quantity::Acceleration, g[0], at)?, out.si(Quantity::Acceleration, g[1], at)?, out.si(Quantity::Acceleration, g[2], at)?];
            let name = out.name(collector_name(&lexed.hypermesh.loadcols, sid, &format!("GRAV {sid}{suffix}")));
            out.model.add_load(&name, Load::Gravity { acceleration, set: None }).map_err(|e| error(at, e.to_string()))?;
            names.push(name);
        }
        if !set.pressure.is_empty() {
            let mut faces = Vec::with_capacity(set.pressure.len());
            for (&eid, &p) in &set.pressure {
                let Some(rec) = b.elements.get(&eid) else {
                    // a THRU range may name elements that do not exist
                    continue;
                };
                if !matches!(rec.kind, ElementKind::Quad4 | ElementKind::Tri3) {
                    return Err(error(at, format!("load set {sid}: element {eid} is not a shell (a pressure on a beam is not read)")));
                }
                // Nastran's shell pressure acts along the element normal: the model's face 2 (the
                // negative side) pushing in.
                faces.push(FacePressure { face: ElementFace { element: eid, face: 2 }, magnitude: out.si(Quantity::Pressure, p * scale, at)? });
            }
            if faces.is_empty() {
                return Err(error(at, format!("load set {sid}: its pressures name no element of the model")));
            }
            let name = out.name(collector_name(&lexed.hypermesh.loadcols, sid, &format!("PLOAD4 {sid}{suffix}")));
            out.model.add_load(&name, Load::PressureField { faces }).map_err(|e| error(at, e.to_string()))?;
            names.push(name);
        }
        for (kind, map) in [("FORCE", &set.force), ("MOMENT", &set.moment)] {
            // grids with the same vector share one load
            let mut by_vector: BTreeMap<[u64; 3], Vec<u32>> = BTreeMap::new();
            for (&g, v) in map {
                point(g, at)?;
                by_vector.entry(v.map(|c| (c * scale).to_bits())).or_default().push(g);
            }
            for (bits, nodes) in by_vector {
                let v = bits.map(f64::from_bits);
                let q = if kind == "FORCE" { Quantity::Force } else { Quantity::Moment };
                let vector = [out.si(q, v[0], at)?, out.si(q, v[1], at)?, out.si(q, v[2], at)?];
                let set = out.add_set(collector_name(&lexed.hypermesh.loadcols, sid, &format!("{kind} {sid}{suffix}")), Set { nodes, ..Set::default() }, at)?;
                let target = Target::Set(set.clone());
                let load = if kind == "FORCE" {
                    Load::Force { target, vector, distribution: Distribution::PerNode }
                } else {
                    Load::Moment { target, vector, distribution: Distribution::PerNode }
                };
                out.model.add_load(&set, load).map_err(|e| error(at, e.to_string()))?;
                names.push(set);
            }
        }
        load_names.insert((sid, scale.to_bits()), names.clone());
        Ok(names)
    };

    // Steps, one per subcase.
    let mut step_names = BTreeSet::new();
    for case in &control.subcases {
        // the subcase's LABEL, else its HyperMesh load step's name: the step's label, and its name
        // as near as a name may be
        let label = case.label.clone().filter(|l| !l.is_empty()).or_else(|| lexed.hypermesh.loadsteps.get(&case.id).cloned());
        let base = label.as_deref().and_then(fieldcraft_model::suggest_name).unwrap_or_else(|| format!("SUBCASE_{}", case.id));
        let name = if step_names.contains(&base) { format!("{base}_SUBCASE_{}", case.id) } else { base };
        step_names.insert(name.clone());
        let mut step = Step::new(name.clone(), Procedure::Static {});
        step.number = Some(case.id);
        step.label = label.filter(|l| *l != name).map(|l| l.chars().filter(|c| !c.is_control()).take(fieldcraft_model::MAX_STEP_LABEL).collect());
        step.boundary_conditions.extend(permanent.iter().cloned());
        if let Some(sid) = case.spc {
            step.boundary_conditions.extend(spc_bcs(&mut out, sid, case.line)?);
        }
        if let Some(sid) = case.load {
            let parts = match b.combinations.get(&sid) {
                Some((s, parts, _)) => parts.iter().map(|(si, li)| (s * si, *li)).collect(),
                None => vec![(1.0, sid)],
            };
            for (scale, li) in parts {
                // a load set no card defines (an export that left its cards out): the step is read
                // without it and said to be incomplete, the rest of the deck as given
                if !b.loads.contains_key(&li) {
                    out.warnings.push(format!(
                        "SUBCASE {} (line {}): LOAD {sid} {} load set {li}, which no GRAV, PLOAD4, PLOAD2, FORCE or MOMENT defines; step `{}` is read without it, so its loads are incomplete: add them before solving it",
                        case.id,
                        case.line,
                        if li == sid { "is" } else { "combines" },
                        step.name
                    ));
                    continue;
                }
                step.loads.extend(load_of(&mut out, li, scale, case.line)?);
            }
        }
        let held = in_force(case.mpc);
        let off: Vec<String> = mpc_names.values().flatten().filter(|n| !held.contains(n)).cloned().collect();
        if !off.is_empty() {
            equations_off.push((step.name.clone(), off));
        }
        out.model.add_step(step, None).map_err(|e| error(case.line, e.to_string()))?;
    }
    for (step, off) in equations_off {
        for e in off {
            out.model.set_equation_active(&step, &e, false).map_err(|e| error(1, e.to_string()))?;
        }
    }

    let mut unknown_all = control.unknown;
    unknown_all.extend(b.unknown);
    unknown_all.sort_by_key(|u| u.line);
    let unknown_count = unknown_all.len();
    let unknown = unknown_all.iter().take(MAX_UNKNOWN_SHOWN).cloned().collect();
    Ok(Read { model: out.model, unknown, unknown_all, unknown_count, warnings: out.warnings, transforms: Vec::new(), reference_sets: Default::default(), renamed: Vec::new() })
}

impl ElementData {
    fn zoffs(&self) -> f64 {
        match self {
            ElementData::Shell(s) => s.zoffs,
            ElementData::Beam(_) => 0.0,
        }
    }
}

fn add_bc(out: &mut Builder<'_>, set: &str, comps: &[u8], values: &[f64; 6], line: usize) -> Result<String> {
    let bc = if comps.len() == 6 && values.iter().all(|v| *v == 0.0) {
        BoundaryCondition::Fixed { target: Target::Set(set.to_string()) }
    } else {
        let mut v = [None; 6];
        for &c in comps {
            v[usize::from(c) - 1] = Some(values[usize::from(c) - 1]);
        }
        BoundaryCondition::Displacement { target: Target::Set(set.to_string()), values: v }
    };
    out.model.add_boundary_condition(set, bc).map_err(|e| error(line, e.to_string()))?;
    Ok(set.to_string())
}

/// A layered section's material axes over its elements: the G1–G2 edge turned by the commonest
/// THETA, the elements with another THETA (or an MCID) by their own direction.
fn orientation(b: &Bulk, labels: &[u32]) -> Result<MaterialAxis> {
    let mut count: BTreeMap<u64, usize> = BTreeMap::new();
    for l in labels {
        if let ElementData::Shell(ShellElement { theta: Theta::Angle(t), .. }) = b.elements[l].data {
            *count.entry(t.to_bits()).or_default() += 1;
        }
    }
    // the commonest angle; a tie goes to the first (smallest bit pattern: 0 before any other)
    let common = count.iter().max_by(|a, b| a.1.cmp(b.1).then(b.0.cmp(a.0))).map_or(0.0, |(t, _)| f64::from_bits(*t));
    let mut elements = BTreeMap::new();
    for &l in labels {
        let rec = &b.elements[&l];
        let ElementData::Shell(s) = &rec.data else { continue };
        let corners: Vec<[f64; 3]> = rec.nodes.iter().map(|g| b.grids[g].0).collect();
        let direction = match s.theta {
            Theta::Angle(t) if t.to_bits() == common.to_bits() => continue,
            Theta::Angle(t) => turned_edge(&corners, t - common),
            Theta::Mcid(cid) => {
                let (e, n) = coordinates::projected_axis(b, cid, &corners, l, rec.line)?;
                // MaterialAxis rotates every element vector by `common` later; undo it here
                // so mixed THETA entries do not rotate an MCID's actual projected direction.
                let (sn, cs) = (-common).to_radians().sin_cos();
                let ne = cross(n, e);
                Some([e[0] * cs + ne[0] * sn, e[1] * cs + ne[1] * sn, e[2] * cs + ne[2] * sn])
            }
        };
        let direction = direction.ok_or_else(|| error(rec.line, format!("element {l}: degenerate (no normal or first edge)")))?;
        elements.insert(l, direction);
    }
    Ok(MaterialAxis { rule: OrientationRule::FirstEdge, axis: [1.0, 0.0, 0.0], rotation: common, elements })
}

#[cfg(test)]
mod material_coordinates_tests;
#[cfg(test)]
mod tests;
