//! `mesh.shell.faces`: shell meshes of planar plates in any orientation, conforming where plates
//! meet ([`fieldcraft_mesh::shellfaces`]).

use std::collections::BTreeMap;

use fieldcraft_mesh::shellfaces::{Outline, PlateComplex, ShellMesh, ShellOptions, mesh_plates};
use fieldcraft_model::{ElementKind, Entity, GeometryRef};
use serde_json::{Value, json};

use crate::schema::ProblemKind;
use crate::{CommandKind, CommandSpec, EngineError, Result, Session};

pub const SHELL_FACES: CommandSpec = CommandSpec {
    id: "mesh.shell.faces",
    label: "Shell Faces",
    params: r#"{"size": 10, "kind": "quad4|tri3" (default quad4), and one of "midsurface": {"bodies": ["Floor", …] (default every body of the design) or "surfaces": "all" | [0, 1, …] (imported surfaces), "fill_holes": 0 (holes of a smaller diameter are filled), "grid": false (true: panels cut along their openings' edge extensions into blocks), "min_across": 0 (at least that many divisions on each plate's short sides, so a narrow plate has that many elements across), "equivalence": a tenth of the size (nodes of different plates closer than this are merged; 0 none), "bends": false (true: a thick plate rolled round a radius, at least an element round, gets a cylinder midsurface between its flats)} with optional "name": "Midsurface", "body": "Body1" with optional "faces": ["F2", …] (persistent face names; default every planar face) and "tolerance" (chordal, default 1e-3 of the diagonal), or "plates": [{"name": "Floor", "outline": [[x, y, z], …], "holes": [[[x, y, z], …], …], "points": [[x, y, z], …]}, …] with optional "name": "Shell" (the body name the plates' tags use) and "tolerance" (points closer than this are one, and an outline's points must lie within it of its plane; default 1e-6 of the diagonal); optional "improve": "hm-4.9" (default) | "shape" | "none", "max_triangles": 0 (per plate, 0..=1000), "decompose": true, "max_elements": 1000000 (1..=4000000)} — a shell mesh (quad4 or tri3) of planar plates in any orientation: every curve the plates share is divided once in 3D, so the mesh conforms at L and T joints; the counts of all curves are chosen together so each plate meshes (mapped on four-sided plates, O-grids on rings and disks, free all-quad elsewhere); edge seeds (mesh.seed.edge) and local sizes (mesh.size.set) hold. A plate meshed on its own (no edge shared) is cut into mapped and O-grid blocks round its holes and notches when that is better than a free mesh (`decompose`). Each plate is then improved against acceptance criteria (`improve`: the hm-4.9 profile — Jacobian ≥ 0.7, aspect ≤ 5, skew ≤ 60°, warp ≤ 15°, taper ≤ 0.5, quad angles 45°–135°, triangle angles 20°–120° — or corner angles and edge ratio alone): interior smoothing reduces summed violation; single-node searches prioritize fewer failing elements, then summed violation and margin. After those searches stall, bounded joint moves are accepted only when the original gate's failing count over every incident element strictly decreases; otherwise their coordinates are restored. Failing pairs are reconnected, and up to `max_triangles` triangles replace quadrilaterals no move fixes; boundary nodes never move. A body's planar faces keep their outward normals; a plate's normal follows its outline's order (counterclockwise about it). With `midsurface`, every thin flat part (its two largest planar faces parallel, facing apart, close for their size) becomes a plate halfway between them, its outline the part's section there; plates reach each other's midplanes where their parts meet (a wall on a floor, two walls at a corner), so they join; the reply gives each part's `thickness` and the `not_plates`. A plate's hard `points` (fasteners, coupling points) each get a node of their own, tagged as vertex `p1`, `p2`, … in order, at the middle of a 2 × 2 patch of quadrilaterals (the point and its eight neighbours). Elements are tagged with their face (a plate: face `name` of the body), element edges on curves with their edge (a body's B-rep edge name; plates: `e1`, `e2`, … in curve order, with corner nodes `v1`, …), so sets on them carry loads and supports. Replaces the body's mesh. Replies per plate its layout (`whole`; `grid`: cut along its holes' edges; `blocks`: medial-axis cuts), the schemes of its pieces, its element count and the elements failing the criteria before and after improvement, per edge its plates and divisions, the faces skipped (not planar) and the plate edges that lie on another plate without sharing its nodes (`unjoined`, with a point of each); with `midsurface`, a plate is not split along another's foot where a piece would be narrower than half the size (`skipped_feet`: the plate, the plate on it, where, how narrow). A plate another stands on (a wall on the middle of a floor) is split along the foot's line, extended to its outline, into pieces named `Floor#0`, `Floor#1` (a set on `Floor` takes them all); it is reported unjoined only where that line would cross a hole"#,
    form: Some(super::forms::SHELL_FACES),
    kind: CommandKind::Model,
    requires: &[],
    run: shell_faces,
};

/// Most plates, points per outline, and holes per plate.
const MAX_PLATES: usize = fieldcraft_mesh::shellfaces::MAX_PLATES;
const MAX_POINTS: usize = 100_000;
const MAX_HOLES: usize = 10_000;
const MAX_ELEMENTS: u64 = 4_000_000;
/// Most triangles improvement may make in one plate.
const MAX_TRIANGLES: u64 = 1000;
/// Default plate tolerance, relative to the diagonal of the outlines' points.
const RELATIVE_PLATE_TOLERANCE: f64 = 1e-6; // unit-factors: relative to the bounding-box diagonal
/// Midsurface curves follow curved part edges within this fraction of the element size (a Ø25 hole
/// at size 10 gets 8 nodes).
const MIDSURFACE_CHORD: f64 = 0.1;
/// A face of a part that is not a clean solid is flat when its vertices lie within this fraction of
/// the part's diagonal of its plane.
const LENIENT_FLAT: f64 = 1e-5;
/// A midplate is not split along another's foot where a piece would be narrower than this fraction
/// of the element size (a sliver); the two are listed unjoined there instead.
const MIDSURFACE_MIN_PIECE: f64 = 0.5;
/// Nodes of different midplates closer than this fraction of the element size are merged.
const MIDSURFACE_EQUIVALENCE: f64 = 0.1;
/// The most plates the joined complex may refuse before the command gives up.
const MAX_REFUSED: usize = 1000;
/// Midplate points closer than this fraction of the element size are one.
const MIDSURFACE_WELD: f64 = 0.01;
/// Default midsurface tolerance, relative to the thinnest part.
const THICKNESS_TOLERANCE: f64 = 1e-3; // unit-factors: a fraction of the thinnest part's thickness

/// The body `mesh.shell.faces` fills: `body`, or the plates' `name` (default `Shell`).
pub(super) fn shell_body(_: &Session, p: &Value) -> Result<Vec<String>> {
    if p.get("midsurface").is_some() {
        return Ok(vec![p.get("name").and_then(Value::as_str).unwrap_or("Midsurface").to_string()]);
    }
    let name = match (p.get("plates"), p.get("body")) {
        (Some(_), None) => p.get("name").map_or(Some("Shell"), Value::as_str),
        (None, Some(b)) => b.as_str(),
        _ => None,
    };
    Ok(vec![name.ok_or_else(|| EngineError::Params("give either `plates` or `body`".into()))?.to_string()])
}

/// A loop of `[x, y, z]` points.
fn points3(v: &Value, what: &str) -> Result<Vec<[f64; 3]>> {
    let bad = || EngineError::Params(format!("`{what}` must be a list of 3 to {MAX_POINTS} [x, y, z] points"));
    let raw = v.as_array().filter(|a| (3..=MAX_POINTS).contains(&a.len())).ok_or_else(bad)?;
    raw.iter()
        .map(|p| match p.as_array().map(Vec::as_slice) {
            Some([x, y, z]) => match (x.as_f64(), y.as_f64(), z.as_f64()) {
                (Some(x), Some(y), Some(z)) if x.is_finite() && y.is_finite() && z.is_finite() => Some([x, y, z]),
                _ => None,
            },
            _ => None,
        })
        .collect::<Option<Vec<_>>>()
        .ok_or_else(bad)
}

/// A list of `[x, y, z]` points (any number up to the limit).
fn points3_any(v: &Value, what: &str) -> Result<Vec<[f64; 3]>> {
    let bad = || EngineError::Params(format!("`{what}` must be a list of at most {MAX_POINTS} [x, y, z] points"));
    let raw = v.as_array().filter(|a| a.len() <= MAX_POINTS).ok_or_else(bad)?;
    raw.iter()
        .map(|p| match p.as_array().map(Vec::as_slice) {
            Some([x, y, z]) => match (x.as_f64(), y.as_f64(), z.as_f64()) {
                (Some(x), Some(y), Some(z)) if x.is_finite() && y.is_finite() && z.is_finite() => Some([x, y, z]),
                _ => None,
            },
            _ => None,
        })
        .collect::<Option<Vec<_>>>()
        .ok_or_else(bad)
}

fn outlines(v: &Value) -> Result<Vec<Outline>> {
    let list = v
        .as_array()
        .filter(|a| (1..=MAX_PLATES).contains(&a.len()))
        .ok_or_else(|| EngineError::Params(format!("`plates` must be a list of 1 to {MAX_PLATES} plates")))?;
    let mut out = Vec::with_capacity(list.len());
    for (k, plate) in list.iter().enumerate() {
        let name = match plate.get("name") {
            None => format!("Plate{}", k + 1),
            Some(n) => n.as_str().map(str::to_string).ok_or_else(|| EngineError::Params(format!("plate {} has a `name` that is not text", k + 1)))?,
        };
        let outline = plate.get("outline").ok_or_else(|| EngineError::Params(format!("plate `{name}` has no `outline`")))?;
        let mut loops = vec![points3(outline, "outline")?];
        if let Some(h) = plate.get("holes") {
            let holes = h
                .as_array()
                .filter(|a| a.len() <= MAX_HOLES)
                .ok_or_else(|| EngineError::Params(format!("`holes` must be a list of at most {MAX_HOLES} outlines")))?;
            for hole in holes {
                loops.push(points3(hole, "holes")?);
            }
        }
        let points = match plate.get("points") {
            None => Vec::new(),
            Some(v) if v.as_array().is_some_and(Vec::is_empty) => Vec::new(),
            Some(v) => points3_any(v, "points")?,
        };
        out.push(Outline { name, loops, points, cylinder: None });
    }
    Ok(out)
}

fn diagonal(points: impl Iterator<Item = [f64; 3]>) -> f64 {
    let (mut lo, mut hi) = ([f64::INFINITY; 3], [f64::NEG_INFINITY; 3]);
    for p in points {
        for i in 0..3 {
            lo[i] = lo[i].min(p[i]);
            hi[i] = hi[i].max(p[i]);
        }
    }
    (0..3).map(|i| (hi[i] - lo[i]).powi(2)).sum::<f64>().sqrt()
}

/// What the complex came from: the body's tessellation and names, or the plates.
enum Source {
    Body {
        face_names: Vec<String>,
        edges: Vec<fieldcraft_geometry::Edge>,
        skipped: Vec<fieldcraft_mesh::shellfaces::Skipped>,
    },
    Plates {
        unjoined: Vec<fieldcraft_mesh::shellfaces::Unjoined>,
    },
    /// Midsurfaces of thin parts: each part's thickness, and the parts that are not plates.
    Mid {
        unjoined: Vec<fieldcraft_mesh::shellfaces::Unjoined>,
        thickness: BTreeMap<String, f64>,
        not_plates: Vec<(String, String)>,
    },
}

fn shell_faces(s: &mut Session, p: &Value) -> Result<Value> {
    let size = p
        .get("size")
        .and_then(Value::as_f64)
        .filter(|v| *v > 0.0 && v.is_finite())
        .ok_or_else(|| super::wrong(p, "size", ProblemKind::NotPositive))?;
    let kind = match p.get("kind").map(|k| k.as_str()) {
        None => ElementKind::Quad4,
        Some(Some("quad4")) => ElementKind::Quad4,
        Some(Some("tri3")) => ElementKind::Tri3,
        Some(_) => return Err(EngineError::param("kind", ProblemKind::NotAChoice)),
    };
    let max_elements = super::mesh::optional_count(p, "max_elements", 1_000_000, 1..=MAX_ELEMENTS)?;
    let tolerance = super::hex::number(p, "tolerance")?;
    let improve = match p.get("improve").map(Value::as_str) {
        None | Some(Some("hm-4.9")) => Some(fieldcraft_mesh::shellfaces::Criteria::Hm49),
        Some(Some("shape")) => Some(fieldcraft_mesh::shellfaces::Criteria::Shape(fieldcraft_mesh::shellfaces::optimize::ShapeGate::default())),
        Some(Some("none")) => None,
        Some(_) => return Err(EngineError::param("improve", ProblemKind::NotAChoice)),
    };
    let max_triangles = super::mesh::optional_count(p, "max_triangles", 0, 0..=MAX_TRIANGLES)?;
    let decompose = match p.get("decompose") {
        None => true,
        Some(v) => v.as_bool().ok_or_else(|| EngineError::Params("`decompose` must be true or false".into()))?,
    };
    let sizing = super::sizes::sizing(s)?;
    let mut opts = ShellOptions {
        kind,
        max_elements,
        quad: fieldcraft_mesh::quad::QuadOptions { max_elements, ..Default::default() },
        decompose,
        improve: improve.map(|criteria| fieldcraft_mesh::shellfaces::Improvement {
            criteria,
            options: fieldcraft_mesh::shellfaces::optimize::OptimizeOptions { max_triangles, ..Default::default() },
        }),
        ..ShellOptions::default()
    };
    if let Some(mid) = p.get("midsurface") {
        if p.get("plates").is_some() || p.get("body").is_some() {
            return Err(EngineError::Params("give `midsurface`, `plates` or `body`, one of them".into()));
        }
        let name = match p.get("name") {
            None => "Midsurface".to_string(),
            Some(n) => n.as_str().map(str::to_string).ok_or_else(|| EngineError::param("name", ProblemKind::NotAName))?,
        };
        GeometryRef::body(name.clone())?;
        let fill = match mid.get("fill_holes") {
            None => 0.0,
            Some(v) => v.as_f64().filter(|x| *x >= 0.0 && x.is_finite()).ok_or_else(|| EngineError::param("fill_holes", ProblemKind::NotPositive))?,
        };
        // Bends rolled round a radius (at least an element round) get a cylinder midsurface of their
        // own when `bends` is true; else they are sharp (their flanges meet).
        let bends = match mid.get("bends") {
            None => false,
            Some(v) => v.as_bool().ok_or_else(|| EngineError::param("bends", ProblemKind::NotAChoice))?,
        };
        let min_bend = if bends { size } else { f64::INFINITY };
        let (outlines, thickness, not_plates, diag) = midsurfaces(s, mid, tolerance, size, fill, min_bend)?;
        // Panels cut along their openings' edge extensions when `grid` is true.
        let outlines = if mid.get("grid").and_then(Value::as_bool).unwrap_or(false) {
            fieldcraft_mesh::shellfaces::grid_split::split_on_extensions(&outlines, size)
        } else {
            outlines
        };
        // Curves follow the parts' curved edges within a tenth of the element size.
        opts.chordal_tolerance = MIDSURFACE_CHORD * size;
        // Midplates of joined parts meet within the tessellation's accuracy, not to round-off: points
        // a hundredth of an element apart are one.
        let min_t = thickness.values().copied().fold(f64::INFINITY, f64::min);
        let tol = tolerance.unwrap_or((MIDSURFACE_WELD * size).max(THICKNESS_TOLERANCE * min_t).max(RELATIVE_PLATE_TOLERANCE * diag));
        for o in &outlines {
            GeometryRef::face(name.clone(), o.name.clone())?;
        }
        // A plate the whole complex refuses (its outline collapses against its neighbours) is left
        // out and listed, and the complex made again without it.
        let mut outlines = outlines;
        let mut not_plates = not_plates;
        let mut tries = 0usize;
        let (complex, unjoined) = loop {
            match PlateComplex::from_outlines_with(&outlines, tol, MIDSURFACE_MIN_PIECE * size) {
                Ok(c) => break c,
                Err(e) => {
                    let text = e.detail().to_string();
                    let culprit = text.split('`').nth(1).map(str::to_string);
                    let before = outlines.len();
                    // The complex may have split the plate it names (`Floor#1` of `Floor`): drop the
                    // outline it came from, trying the name less its last `#k` until one matches.
                    if let Some(c) = &culprit {
                        let mut name = c.as_str();
                        loop {
                            if outlines.iter().any(|o| o.name == name) {
                                outlines.retain(|o| o.name != name);
                                break;
                            }
                            match name.rfind('#') {
                                Some(k) => name = &name[..k],
                                None => break,
                            }
                        }
                        // Pieces renumbered across the part: the whole part goes.
                        if outlines.len() == before {
                            let base = c.split('#').next().unwrap_or(c);
                            outlines.retain(|o| o.name.split('#').next().unwrap_or(&o.name) != base);
                        }
                    }
                    tries += 1;
                    if outlines.len() == before || outlines.is_empty() || tries > MAX_REFUSED {
                        return Err(EngineError::of_body(&name, e));
                    }
                    not_plates.push((culprit.unwrap_or_default(), format!("refused by the joined plates: {text}")));
                }
            }
        };
        let field = sizing.field(&name, size)?;
        let min_across = super::mesh::optional_count(mid, "min_across", 0, 0..=100)?;
        let equivalence = match mid.get("equivalence") {
            None => MIDSURFACE_EQUIVALENCE * size,
            Some(v) => {
                v.as_f64().filter(|x| *x >= 0.0 && x.is_finite()).ok_or_else(|| EngineError::param("equivalence", ProblemKind::NotPositive))?
            }
        };
        let opts = ShellOptions { skip_failed: true, min_across, equivalence, ..opts };
        let m = mesh_plates(&complex, &field, &opts).map_err(|e| EngineError::of_body(&name, e))?;
        return write(s, &name, &complex, &m, &Source::Mid { unjoined, thickness, not_plates });
    }
    let (body, complex, source, diag) = match (p.get("plates"), p.get("body")) {
        (Some(v), None) => {
            let name = match p.get("name") {
                None => "Shell".to_string(),
                Some(n) => n.as_str().map(str::to_string).ok_or_else(|| EngineError::param("name", ProblemKind::NotAName))?,
            };
            GeometryRef::body(name.clone())?;
            let outlines = outlines(v)?;
            for o in &outlines {
                GeometryRef::face(name.clone(), o.name.clone())?;
            }
            let diag = diagonal(outlines.iter().flat_map(|o| o.loops.iter().flatten().copied()));
            let tol = tolerance.unwrap_or((RELATIVE_PLATE_TOLERANCE * diag).max(f64::MIN_POSITIVE));
            let (complex, unjoined) = PlateComplex::from_outlines(&outlines, tol).map_err(|e| EngineError::of_body(&name, e))?;
            (name, complex, Source::Plates { unjoined }, diag)
        }
        (None, Some(_)) => {
            let shape = super::geometry::body(s, p)?;
            let input = super::hex::shape_input(shape, tolerance)?;
            let surface_options = super::mesh::surface_options(p, &input.mesh)?;
            let surface = super::hex::hex_surface(&surface_options, &input).map_err(|e| EngineError::of_body(&input.name, e))?;
            let faces: Option<Vec<u32>> = match p.get("faces") {
                None => None,
                Some(v) => {
                    let names = v.as_array().ok_or_else(|| EngineError::Params("`faces` must be a list of persistent face names".into()))?;
                    let mut tags = Vec::with_capacity(names.len());
                    for n in names {
                        let n = n.as_str().ok_or_else(|| EngineError::Params("`faces` must be a list of persistent face names".into()))?;
                        tags.push(shape.face_index(n).ok_or_else(|| EngineError::Params(format!("body `{}` has no face `{n}`", shape.name)))?);
                    }
                    Some(tags)
                }
            };
            let (complex, skipped) = PlateComplex::from_surface(&surface, &input.surfaces, faces.as_deref(), &input.face_names)
                .map_err(|e| EngineError::of_body(&input.name, e))?;
            opts.seeds = super::seeds::edge_seeds(s)?;
            opts.chordal_tolerance = tolerance.unwrap_or(fieldcraft_mesh::DEFAULT_RELATIVE_TOLERANCE * input.diagonal);
            opts.seed_tolerance = fieldcraft_mesh::shellfaces::seed_tolerance(opts.chordal_tolerance, input.diagonal);
            let edges = shape.edges()?;
            (shape.name.clone(), complex, Source::Body { face_names: input.face_names.clone(), edges, skipped }, input.diagonal)
        }
        _ => return Err(EngineError::Params("give either `plates` or `body` (with `faces`)".into())),
    };
    if !(diag > 0.0 && diag.is_finite()) {
        return Err(EngineError::Params(format!("body `{body}` has no extent")));
    }
    let field = sizing.field(&body, size)?;
    let m = mesh_plates(&complex, &field, &opts).map_err(|e| EngineError::of_body(&body, e))?;
    write(s, &body, &complex, &m, &source)
}

/// The midplates of the parts `mid` names (`{"bodies": [...]}` of the open design, every body when
/// empty; or `{"surfaces": "all" | [index, …]}` of the imported surfaces), joined; each part's
/// thickness; the parts that are not plates; the diagonal of their points.
#[allow(clippy::type_complexity)]
fn midsurfaces(
    s: &Session,
    mid: &Value,
    tolerance: Option<f64>,
    size: f64,
    fill: f64,
    min_bend: f64,
) -> Result<(Vec<Outline>, BTreeMap<String, f64>, Vec<(String, String)>, f64)> {
    use fieldcraft_mesh::shellfaces::midsurface::{NotAPlate, clean_midplate, join_midplates, midplate};
    let mut inputs: Vec<super::hex::Input> = Vec::new();
    match (mid.get("bodies"), mid.get("surfaces")) {
        (b, None) => {
            let design = s.design.as_deref().ok_or_else(|| EngineError::Params("open a design first, or give `surfaces`".into()))?;
            let names: Vec<String> = match b.and_then(Value::as_array) {
                Some(list) if !list.is_empty() => list
                    .iter()
                    .map(|v| v.as_str().map(str::to_string))
                    .collect::<Option<_>>()
                    .ok_or_else(|| EngineError::param("bodies", ProblemKind::NotAName))?,
                _ => design.bodies.iter().map(|b| b.name.clone()).collect(),
            };
            for n in names {
                let shape = design.body(&n).ok_or_else(|| EngineError::Params(format!("no body `{n}`")))?;
                inputs.push(super::hex::shape_input(shape, tolerance)?);
            }
        }
        (None, Some(v)) => {
            let all = v.as_str() == Some("all");
            let indices: Vec<usize> = if all {
                (0..s.surfaces.len()).collect()
            } else {
                v.as_array()
                    .and_then(|a| a.iter().map(|x| x.as_u64().and_then(|i| usize::try_from(i).ok())).collect::<Option<Vec<_>>>())
                    .ok_or_else(|| EngineError::Params("`surfaces` must be \"all\" or a list of imported surface indices".into()))?
            };
            for i in indices {
                inputs.push(imported_surface(s, i)?);
            }
        }
        _ => return Err(EngineError::Params("`midsurface` takes `bodies` or `surfaces`, not both".into())),
    }
    if inputs.is_empty() {
        return Err(EngineError::Params("no parts to take midsurfaces of".into()));
    }
    let mut plates = Vec::new();
    let mut not_plates = Vec::new();
    let (mut lo, mut hi) = ([f64::INFINITY; 3], [f64::NEG_INFINITY; 3]);
    for input in &inputs {
        let options = super::mesh::surface_options(&json!({}), &input.mesh)?;
        // A part whose surface does not bound a solid cleanly (open, self-intersecting) is no
        // plate this can take a midsurface of; it is listed, the rest go on.
        let Ok(surface) = super::hex::hex_surface(&options, input) else {
            // Not a clean solid: the lenient path, which needs only planar faces and a section.
            let weld = options.weld_distance.max(RELATIVE_PLATE_TOLERANCE * input.diagonal);
            let flat = LENIENT_FLAT * input.diagonal;
            match fieldcraft_mesh::shellfaces::midsurface::midplate_lenient(
                &input.mesh.positions,
                &input.mesh.triangles,
                &input.mesh.tri_face,
                weld,
                flat,
                &input.name,
            ) {
                Ok(Ok(m)) => plates.extend(fieldcraft_mesh::shellfaces::midsurface::split_islands(m)),
                _ => not_plates.push((input.name.clone(), "its surface does not bound a solid (open or self-intersecting)".to_string())),
            }
            continue;
        };
        for q in surface.points() {
            for k in 0..3 {
                lo[k] = lo[k].min(q[k]);
                hi[k] = hi[k].max(q[k]);
            }
        }
        // A folded sheet: a midplate per flange.
        if let Ok(flanges) = fieldcraft_mesh::shellfaces::midsurface::sheet_midplates(&surface, &input.surfaces, &input.name, min_bend)
            && flanges.len() > 1
        {
            plates.extend(flanges);
            continue;
        }
        let Ok(found) = midplate(&surface, &input.surfaces, &input.name) else {
            not_plates.push((input.name.clone(), "its faces could not be recovered".to_string()));
            continue;
        };
        match found {
            Ok(m) => plates.extend(fieldcraft_mesh::shellfaces::midsurface::split_islands(m)),
            Err(NotAPlate::NoPair) => not_plates.push((input.name.clone(), "no two parallel planar faces close together".to_string())),
            Err(NotAPlate::NoSection) => not_plates.push((input.name.clone(), "its midplane cuts no closed section".to_string())),
        }
    }
    if plates.is_empty() {
        return Err(EngineError::Params("none of the parts is a flat plate".into()));
    }
    for m in plates.iter_mut() {
        clean_midplate(m, size, fill);
    }
    join_midplates(&mut plates, 0.75);
    // A midplate whose outline is degenerate (no area, too few points, bent) is listed, not meshed.
    let tol = tolerance.unwrap_or_else(|| {
        (MIDSURFACE_WELD * size).max(THICKNESS_TOLERANCE * plates.iter().map(|m| m.thickness).fold(f64::INFINITY, f64::min)).max(f64::MIN_POSITIVE)
    });
    plates.retain(|m| match PlateComplex::from_outlines(std::slice::from_ref(&m.outline), tol) {
        Ok(_) => true,
        Err(e) => {
            not_plates.push((m.outline.name.clone(), format!("its midsurface outline is degenerate: {}", e.detail())));
            false
        }
    });
    if plates.is_empty() {
        return Err(EngineError::Params("none of the parts has a usable midsurface".into()));
    }
    // Each part's thickness (its flanges share it).
    let thickness = plates.iter().map(|m| (m.outline.name.split('#').next().unwrap_or(&m.outline.name).to_string(), m.thickness)).collect();
    let diag = (0..3).map(|k| (hi[k] - lo[k]).powi(2)).sum::<f64>().sqrt();
    Ok((plates.into_iter().map(|m| m.outline).collect(), thickness, not_plates, diag))
}

/// The name of each curve's edge: a body's B-rep edge (the one between the same faces nearest the
/// curve's middle), or `e1`, `e2`, … for plates.
fn edge_names(complex: &PlateComplex, source: &Source) -> Vec<String> {
    complex
        .curves
        .iter()
        .enumerate()
        .map(|(k, c)| match source {
            Source::Plates { .. } | Source::Mid { .. } => format!("e{}", k + 1),
            Source::Body { face_names, edges, .. } => {
                let mid = c.points.get(c.points.len() / 2).copied().unwrap_or_default();
                let near = |e: &fieldcraft_geometry::Edge| {
                    e.points.iter().map(|q| (0..3).map(|i| (q[i] - mid[i]).powi(2)).sum::<f64>()).fold(f64::INFINITY, f64::min)
                };
                let mut faces: Vec<u32> = c.faces.clone();
                faces.sort_unstable();
                edges
                    .iter()
                    .filter(|e| {
                        let mut f = e.faces.clone();
                        f.sort_unstable();
                        f.dedup();
                        f == faces
                    })
                    .min_by(|a, b| near(a).total_cmp(&near(b)))
                    .map(|e| e.name.clone())
                    .unwrap_or_else(|| faces.iter().filter_map(|&f| face_names.get(f as usize).cloned()).collect::<Vec<_>>().join("|"))
            }
        })
        .collect()
}

fn write(s: &mut Session, body: &str, complex: &PlateComplex, m: &ShellMesh, source: &Source) -> Result<Value> {
    let names = edge_names(complex, source);
    let cleared = super::replace::clear(&mut s.model, [body]);
    let (first_node, first_element) = super::fresh_labels(&s.model, m.nodes.len(), m.elements.len())?;
    for (i, xyz) in m.nodes.iter().enumerate() {
        s.model.set_node(first_node + i as u32, *xyz)?;
    }
    let mut face_tags: BTreeMap<usize, u32> = BTreeMap::new();
    for (i, (nodes, &plate)) in m.elements.iter().zip(&m.plate_of).enumerate() {
        let label = first_element + i as u32;
        let kind = if nodes.len() == 3 { ElementKind::Tri3 } else { m.kind };
        s.model.set_element(label, kind, nodes.iter().map(|v| first_node + v).collect())?;
        let tag = match face_tags.get(&plate) {
            Some(t) => *t,
            None => {
                let name = complex.plates.get(plate).map(|x| x.name.clone()).unwrap_or_default();
                let t = s.model.geometry_tag(&GeometryRef::face(body, name)?)?;
                face_tags.insert(plate, t);
                t
            }
        };
        s.model.tag_element(label, tag)?;
    }
    let mut edge_tags: BTreeMap<usize, u32> = BTreeMap::new();
    for &(e, edge, c) in &m.edges {
        let Some(name) = names.get(c) else { continue };
        let tag = match edge_tags.get(&c) {
            Some(t) => *t,
            None => {
                let t = s.model.geometry_tag(&GeometryRef::new(body, Entity::Edge(name.clone()))?)?;
                edge_tags.insert(c, t);
                t
            }
        };
        s.model.tag_element_edge(first_element + e as u32, edge, tag)?;
    }
    if matches!(source, Source::Plates { .. } | Source::Mid { .. }) {
        for &(node, v) in &m.vertex_nodes {
            let t = s.model.geometry_tag(&GeometryRef::new(body, Entity::Vertex(format!("v{}", v + 1)))?)?;
            s.model.tag_node(first_node + node, t)?;
        }
    }
    for &(node, k) in &m.point_nodes {
        let t = s.model.geometry_tag(&GeometryRef::new(body, Entity::Vertex(format!("p{}", k + 1)))?)?;
        s.model.tag_node(first_node + node, t)?;
    }
    let plate_name = |k: usize| complex.plates.get(k).map(|x| x.name.clone()).unwrap_or_default();
    let plates: Vec<Value> = m
        .plates
        .iter()
        .enumerate()
        .map(|(k, r)| {
            json!({
                "name": plate_name(k),
                "layout": r.layout,
                "schemes": r.schemes,
                "elements": r.elements,
                "failing_before": r.failing_before,
                "failing_after": r.failing_after,
                "triangles": r.triangles,
            })
        })
        .collect();
    let edges: Vec<Value> = complex
        .curves
        .iter()
        .zip(&names)
        .zip(&m.divisions)
        .map(|((c, name), n)| json!({"name": name, "plates": c.plates.iter().map(|&k| plate_name(k)).collect::<Vec<_>>(), "divisions": n}))
        .collect();
    let mut reply = json!({
        "body": body,
        "kind": m.kind.name(),
        "nodes": m.nodes.len(),
        "elements": m.elements.len(),
        "first_node": first_node,
        "first_element": first_element,
        "plates": plates,
        "edges": edges,
        "points": m.point_nodes.len(),
        "merged": m.merged,
        "failed": m.failed.iter().map(|(k, e)| json!({"plate": plate_name(*k), "error": crate::units::mesh_error_text(e, s.units())})).collect::<Vec<_>>(),
    });
    match source {
        Source::Body { face_names, skipped, .. } => {
            reply["skipped"] = skipped
                .iter()
                .map(|k| json!({"face": face_names.get(k.tag as usize).cloned().unwrap_or_default(), "reason": k.reason}))
                .collect::<Vec<_>>()
                .into();
        }
        Source::Mid { unjoined, thickness, not_plates } => {
            let at = |c: usize| complex.curves.get(c).and_then(|k| k.points.get(k.points.len() / 2).copied()).unwrap_or_default();
            reply["unjoined"] = unjoined
                .iter()
                .map(|u| json!({"edge": names.get(u.curve).cloned().unwrap_or_default(), "plate": plate_name(u.plate), "at": at(u.curve)}))
                .collect::<Vec<_>>()
                .into();
            reply["skipped_feet"] = complex
                .skipped_feet
                .iter()
                .map(|f| json!({"plate": f.plate, "by": f.by, "at": f.at, "width": f.width, "reason": "a piece would be a sliver"}))
                .collect::<Vec<_>>()
                .into();
            reply["thickness"] = thickness.iter().map(|(k, t)| (k.clone(), json!(t))).collect::<serde_json::Map<String, Value>>().into();
            reply["not_plates"] = not_plates.iter().map(|(n, why)| json!({"part": n, "reason": why})).collect::<Vec<_>>().into();
        }
        Source::Plates { unjoined } => {
            reply["unjoined"] = unjoined
                .iter()
                .map(|u| json!({"edge": names.get(u.curve).cloned().unwrap_or_default(), "plate": plate_name(u.plate)}))
                .collect::<Vec<_>>()
                .into();
        }
    }
    Ok(cleared.report(s, reply))
}

/// Imported surface `index` as a midsurface input: its triangles and name (`Surface<index>` when
/// it has none), faces named by index. A midsurface needs only the mesh, not a B-rep, so this
/// takes the surfaces the volume meshers refuse.
fn imported_surface(s: &Session, index: usize) -> Result<super::hex::Input> {
    let n = s.surfaces.len();
    let t = s
        .surfaces
        .get(index)
        .ok_or_else(|| EngineError::Params(format!("`surfaces` must be \"all\" or a list of imported surface indices (there are {n})")))?;
    let name = if t.name.trim().is_empty() { format!("Surface{index}") } else { t.name.clone() };
    let (mut lo, mut hi) = ([f64::INFINITY; 3], [f64::NEG_INFINITY; 3]);
    for q in &t.mesh.positions {
        for k in 0..3 {
            lo[k] = lo[k].min(q[k]);
            hi[k] = hi[k].max(q[k]);
        }
    }
    let diagonal = if lo[0].is_finite() { ((0..3).map(|k| (hi[k] - lo[k]).powi(2)).sum::<f64>()).sqrt() } else { 0.0 };
    Ok(super::hex::Input {
        name,
        mesh: t.mesh.clone(),
        surfaces: Vec::new(),
        face_names: (0..t.faces).map(|f| f.to_string()).collect(),
        diagonal,
        seeds: Vec::new(),
        pieces: Vec::new(),
        // a triangle mesh carries no B-rep edges: not a sheet by its edges
        sheet: 0,
    })
}

#[cfg(test)]
mod tests {
    use std::collections::BTreeMap;

    use serde_json::json;

    use crate::Session;

    /// An open-top box of plates, `[0, 100] × [0, 60] × [0, 40]`.
    fn open_box() -> serde_json::Value {
        json!([
            {"name": "Floor", "outline": [[0, 0, 0], [0, 60, 0], [100, 60, 0], [100, 0, 0]]},
            {"name": "Front", "outline": [[0, 0, 0], [100, 0, 0], [100, 0, 40], [0, 0, 40]]},
            {"name": "Right", "outline": [[100, 0, 0], [100, 60, 0], [100, 60, 40], [100, 0, 40]]},
            {"name": "Back", "outline": [[100, 60, 0], [0, 60, 0], [0, 60, 40], [100, 60, 40]]},
            {"name": "Left", "outline": [[0, 60, 0], [0, 0, 0], [0, 0, 40], [0, 60, 40]], "holes": [[[0, 20, 15], [0, 40, 15], [0, 40, 25], [0, 20, 25]]]}
        ])
    }

    #[test]
    fn plates_mesh_into_a_tagged_conforming_shell() {
        let mut s = Session::default();
        let r = s.execute("mesh.shell.faces", &json!({"plates": open_box(), "size": 10, "name": "Housing"})).unwrap();
        assert_eq!(r["body"], "Housing");
        assert_eq!(r["kind"], "quad4");
        assert_eq!(r["unjoined"].as_array().unwrap().len(), 0);
        let elements = r["elements"].as_u64().unwrap() as usize;
        assert_eq!(s.model.elements().len(), elements);
        assert!(s.model.elements().values().all(|e| e.kind == fieldcraft_model::ElementKind::Quad4));
        // 12 box edges and the hole's 4.
        assert_eq!(r["edges"].as_array().unwrap().len(), 16);
        let floor_front = r["edges"].as_array().unwrap().iter().find(|e| e["plates"] == json!(["Floor", "Front"])).unwrap();
        assert_eq!(floor_front["divisions"], 10);
        // Quality report over the new shells.
        let q = s.execute("mesh.quality", &json!({})).unwrap();
        assert_eq!(q["measured"].as_u64(), Some(elements as u64));
        assert_eq!(q["invalid"]["count"], 0);
        // Mapped walls and floor: right angles there; the wall with the hole is free.
        assert!(q["metrics"]["scaled_jacobian"]["min"].as_f64().unwrap() > 0.3, "{q}");
        // The same box as triangles replaces the mesh.
        let t = s.execute("mesh.shell.faces", &json!({"plates": open_box(), "size": 10, "name": "Housing", "kind": "tri3"})).unwrap();
        assert_eq!(s.model.elements().len(), t["elements"].as_u64().unwrap() as usize);
    }

    /// A design with one box, 30 × 20 × 10.
    fn design_box() -> (crate::tests::TempDir, Session) {
        let commands = json!({"commands": [{"command": "solid.box", "params": {"length": 30, "width": 20, "height": 10, "body_name": "Body1"}}]});
        let bytes = fieldcraft_geometry::script_design(&commands.to_string()).unwrap();
        let (dir, path) = crate::tests::design_file(&bytes);
        let mut s = Session::default();
        s.execute("geometry.open", &json!({"path": path})).unwrap();
        (dir, s)
    }

    #[test]
    fn a_bodys_faces_mesh_into_a_closed_shell_with_its_edge_names_and_seeds() {
        let (_dir, mut s) = design_box();
        let bodies = s.execute("geometry.bodies", &json!({})).unwrap();
        let long = bodies[0]["edges"].as_array().unwrap().iter().find(|e| (e["length"].as_f64().unwrap() - 30.0).abs() < 1e-6).unwrap();
        let edge = long["name"].clone();
        s.execute("mesh.seed.edge", &json!({"edges": [{"body": "Body1", "edge": edge}], "count": 7})).unwrap();
        let r = s.execute("mesh.shell.faces", &json!({"body": "Body1", "size": 5})).unwrap();
        let plates = r["plates"].as_array().unwrap();
        assert_eq!(plates.len(), 6);
        assert!(plates.iter().all(|p| p["schemes"] == json!(["mapped"])), "{r}");
        assert_eq!(r["skipped"].as_array().unwrap().len(), 0);
        let edges = r["edges"].as_array().unwrap();
        assert_eq!(edges.len(), 12);
        assert!(edges.iter().all(|e| e["name"].as_str().unwrap().contains('|')), "{r}");
        // The seed holds and carries across the mapped faces to the parallel edges.
        let seeded = edges.iter().find(|e| e["name"] == edge).unwrap();
        assert_eq!(seeded["divisions"], 7);
        assert_eq!(edges.iter().filter(|e| e["divisions"] == 7).count(), 4);
        // Closed: every element edge belongs to two elements.
        let mut uses: BTreeMap<(u32, u32), usize> = BTreeMap::new();
        for e in s.model.elements().values() {
            for k in 0..4 {
                let (a, b) = (e.nodes[k], e.nodes[(k + 1) % 4]);
                *uses.entry((a.min(b), a.max(b))).or_default() += 1;
            }
        }
        assert!(uses.values().all(|&u| u == 2));
        // One face alone.
        let face = plates[0]["name"].clone();
        let one = s.execute("mesh.shell.faces", &json!({"body": "Body1", "size": 5, "faces": [face]})).unwrap();
        assert_eq!(one["plates"].as_array().unwrap().len(), 1);
        assert!(s.execute("mesh.shell.faces", &json!({"body": "Body1", "size": 5, "faces": ["Nope"]})).is_err());
    }

    #[test]
    fn a_floor_under_a_wall_is_split_and_joined() {
        let mut s = Session::default();
        let plates = json!([
            {"name": "Floor", "outline": [[0, 0, 0], [100, 0, 0], [100, 40, 0], [0, 40, 0]]},
            {"name": "Wall", "outline": [[50, 0, 0], [50, 40, 0], [50, 40, 30], [50, 0, 30]]}
        ]);
        let r = s.execute("mesh.shell.faces", &json!({"plates": plates, "size": 10})).unwrap();
        assert_eq!(r["unjoined"].as_array().unwrap().len(), 0, "{r}");
        let names: Vec<&str> = r["plates"].as_array().unwrap().iter().map(|p| p["name"].as_str().unwrap()).collect();
        assert_eq!(names, ["Floor#0", "Floor#1", "Wall"]);
        // A set on the floor takes both halves.
        s.execute("model.set.create", &json!({"name": "floor", "geometry": [{"body": "Shell", "face": "Floor"}]})).unwrap();
        let set = s.execute("model.set.resolve", &json!({"name": "floor"})).unwrap();
        let floor: u64 = r["plates"]
            .as_array()
            .unwrap()
            .iter()
            .filter(|p| p["name"].as_str().unwrap().starts_with("Floor"))
            .map(|p| p["elements"].as_u64().unwrap())
            .sum();
        assert_eq!(set["elements"]["count"].as_u64(), Some(floor), "{set}");
    }

    #[test]
    fn midsurfaces_of_a_floor_and_a_wall_join() {
        let commands = json!({"commands": [
            {"command": "solid.box", "params": {"corner": [0, 0, 0], "length": 100, "width": 60, "height": 5, "body_name": "Floor"}},
            {"command": "solid.box", "params": {"corner": [47.5, 0, 5], "length": 5, "width": 60, "height": 40, "body_name": "Wall", "operation": "new"}},
            {"command": "solid.hole", "params": {"position": [20, 30, 5], "diameter": 12, "depth": 5}},
        ]});
        let bytes = fieldcraft_geometry::script_design(&commands.to_string()).unwrap();
        let (_dir, path) = crate::tests::design_file(&bytes);
        let mut s = Session::default();
        s.execute("geometry.open", &json!({"path": path})).unwrap();
        let r = s.execute("mesh.shell.faces", &json!({"midsurface": {}, "size": 5})).unwrap();
        assert_eq!(r["body"], "Midsurface");
        assert_eq!(r["not_plates"].as_array().unwrap().len(), 0, "{r}");
        assert_eq!(r["unjoined"].as_array().unwrap().len(), 0, "{r}");
        assert!((r["thickness"]["Floor"].as_f64().unwrap() - 5.0).abs() < 1e-6, "{r}");
        assert!((r["thickness"]["Wall"].as_f64().unwrap() - 5.0).abs() < 1e-6, "{r}");
        let names: Vec<&str> = r["plates"].as_array().unwrap().iter().map(|p| p["name"].as_str().unwrap()).collect();
        assert_eq!(names, ["Floor#0", "Floor#1", "Wall"], "{r}");
        let q = s.execute("mesh.quality", &json!({})).unwrap();
        assert_eq!(q["invalid"]["count"], 0);
        // The floor less the hole, and the wall from the floor's middle up.
        let area = q["area"].as_f64().unwrap();
        let exact = 100.0 * 60.0 - std::f64::consts::PI * 36.0 + 60.0 * 42.5;
        assert!((area - exact).abs() < 0.005 * exact, "{area} vs {exact}");
        let d = s.execute("mesh.check.duplicates", &json!({})).unwrap();
        assert_eq!(d["counts"]["coincident"], 0, "{d}");
    }

    #[test]
    fn hard_points_are_tagged_nodes() {
        let mut s = Session::default();
        let mut plates = open_box();
        plates[1]["points"] = json!([[30, 0, 20], [70, 0, 20]]);
        let r = s.execute("mesh.shell.faces", &json!({"plates": plates, "size": 5, "name": "Housing"})).unwrap();
        assert_eq!(r["points"], 2, "{r}");
        s.execute("model.set.create", &json!({"name": "pin", "geometry": [{"body": "Housing", "vertex": "p2"}]})).unwrap();
        let set = s.execute("model.set.resolve", &json!({"name": "pin"})).unwrap();
        assert_eq!(set["nodes"]["count"], 1, "{set}");
    }

    #[test]
    fn hostile_shell_params_are_refused() {
        let mut s = Session::default();
        let square = json!([[0, 0, 0], [1, 0, 0], [1, 1, 0], [0, 1, 0]]);
        for bad in [
            json!({"size": 1}),
            json!({"plates": [{"outline": square}]}),
            json!({"plates": [{"outline": square}], "size": -1}),
            json!({"plates": [{"outline": square}], "size": 1, "kind": "hex8"}),
            json!({"plates": [], "size": 1}),
            json!({"plates": [{"outline": [[0, 0], [1, 0], [1, 1]]}], "size": 1}),
            json!({"plates": [{"outline": [[0, 0, 0], [1, 0, 0], [1, 1, 1], [0, 1, 0]]}], "size": 1}),
            json!({"plates": [{"outline": square, "name": 3}], "size": 1}),
            json!({"plates": [{"outline": square}], "size": 1, "body": "Body1"}),
            json!({"plates": [{"outline": square}], "size": 1e-9, "max_elements": 10}),
            json!({"body": "Nope", "size": 1}),
        ] {
            assert!(s.execute("mesh.shell.faces", &bad).is_err(), "{bad}");
        }
        assert!(s.model.elements().is_empty());
    }
}
