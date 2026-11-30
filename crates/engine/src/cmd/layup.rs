//! Layered shell sections as objects an agent works with: say where each element's material
//! 1-axis lies (a rule, or one direction per element read from a CSV file) and read a section
//! back as the solver sees it — plies, stiffness, orientation — whole or element by element.

use std::collections::BTreeMap;

use fieldcraft_fem::shell::{Lamina, Shell, ShellSection, material_angle};
use fieldcraft_io::roots::Access;
use fieldcraft_model::{MaterialAxis, Model, OrientationRule, Ply, SectionKind};
use serde_json::{Value, json};

use super::{opt, req};
use crate::requirement::Requirement;
use crate::{CommandKind, CommandSpec, EngineError, Result, Session};

/// The largest direction file read (about 2.5 million lines of `label, x, y, z`).
const MAX_DIRECTIONS_BYTES: u64 = 128 * 1024 * 1024;

pub const ORIENTATION: CommandSpec = CommandSpec {
    id: "model.section.orientation",
    label: "Material Orientation",
    params: r#"{"name": "Panel", "rule"?: "vector" | "first_edge", "axis"?: [1, 0, 0], "rotation"?: 0 (degrees about the normal), "path"?: "directions.csv" (one `label, x, y, z` line per element: replaces the per-element directions), "clear"?: false (drops every per-element direction)} — where a composite section's material 1-axis lies on each element: the element's own direction, else the rule's (`axis` projected onto the element, global Z then X when it is along the normal; or the element's first edge, node 1 to node 2, Nastran's default), then turned by `rotation`; ply angles count from it. Keys left out keep their values. Replies with the orientation's summary"#,
    form: Some(super::forms::SECTION_ORIENTATION),
    kind: CommandKind::Model,
    requires: &[Requirement::Section],
    run: orientation,
};

pub const INSPECT: CommandSpec = CommandSpec {
    id: "model.section.inspect",
    label: "Inspect Section",
    params: r#"{"name": "Panel", "elements"?: [1, 2]} — a section as the solver sees it: kind, set and material; a shell's thickness and offset; a composite's plies, total thickness, offset, orientation (rule, axis, rotation, how many elements carry their own direction) and its membrane–bending stiffness [[A, B], [B, D]] and transverse shear stiffness in its material axes; for each listed element, its normal, the angle of the material 1-axis from the element's x axis (first-edge based) and each ply's angle in the element (degrees)"#,
    form: Some(super::forms::SECTION_INSPECT),
    kind: CommandKind::Session,
    requires: &[Requirement::Section],
    run: inspect,
};

fn no_section(name: &str) -> EngineError {
    EngineError::invalid("name", format!("there is no section `{name}`"))
}

fn summary(o: &MaterialAxis) -> Value {
    json!({"rule": o.rule, "axis": o.axis, "rotation": o.rotation, "element_directions": o.elements.len()})
}

/// `label, x, y, z` per line (commas or spaces; `#` comments, blank lines and a header line
/// skipped).
fn directions(text: &str, model: &Model) -> Result<BTreeMap<u32, [f64; 3]>> {
    let mut out = BTreeMap::new();
    for (index, line) in text.lines().enumerate() {
        let line = line.trim();
        if line.is_empty() || line.starts_with('#') {
            continue;
        }
        let f: Vec<&str> = line.split(|c: char| c == ',' || c.is_whitespace()).filter(|s| !s.is_empty()).collect();
        let at = |what: &str| EngineError::Params(format!("directions line {}: {what}", index + 1));
        let Some(Ok(label)) = f.first().map(|l| l.parse::<u32>()) else {
            if out.is_empty() && index == 0 {
                continue; // a header
            }
            return Err(at("it starts with no element label"));
        };
        if f.len() != 4 {
            return Err(at("it needs an element label and three components"));
        }
        let mut v = [0.0; 3];
        for (slot, text) in v.iter_mut().zip(&f[1..]) {
            *slot = text.parse::<f64>().map_err(|_| at(&format!("`{text}` is not a number")))?;
        }
        if model.element(label).is_none() {
            return Err(at(&format!("there is no element {label}")));
        }
        if out.insert(label, v).is_some() {
            return Err(at(&format!("element {label} appears twice")));
        }
    }
    Ok(out)
}

fn orientation(s: &mut Session, p: &Value) -> Result<Value> {
    let name: String = req(p, "name")?;
    let mut section = s.model.section(&name).cloned().ok_or_else(|| no_section(&name))?;
    let kind = section.kind.name();
    let SectionKind::Composite { orientation, .. } = &mut section.kind else {
        return Err(EngineError::Params(format!("section `{name}` is a {kind} section; material orientations belong to composite sections")));
    };
    if let Some(rule) = opt::<OrientationRule>(p, "rule")? {
        orientation.rule = rule;
    }
    if let Some(axis) = opt::<[f64; 3]>(p, "axis")? {
        orientation.axis = axis;
    }
    if let Some(rotation) = opt::<f64>(p, "rotation")? {
        orientation.rotation = rotation;
    }
    if opt::<bool>(p, "clear")?.unwrap_or(false) {
        orientation.elements.clear();
    }
    if p.get("path").is_some_and(|v| !v.is_null()) {
        let path = super::file_param(s, p, "path", Access::Read)?;
        let bytes = super::file::read_file(&path, MAX_DIRECTIONS_BYTES)?;
        let text = String::from_utf8(bytes).map_err(|_| EngineError::Params(format!("{path} is not UTF-8 text")))?;
        orientation.elements = directions(&text, &s.model)?;
    }
    let reply = json!({"name": name, "orientation": summary(orientation)});
    s.model.replace_section(&name, section)?;
    Ok(reply)
}

/// The plies as the element kernels take them.
fn laminae(model: &Model, plies: &[Ply]) -> Result<Vec<Lamina>> {
    plies
        .iter()
        .enumerate()
        .map(|(i, ply)| {
            let material =
                model.material(&ply.material).ok_or_else(|| EngineError::Params(format!("ply {}: no material `{}`", i + 1, ply.material)))?;
            let elastic =
                material.elastic.as_ref().ok_or_else(|| EngineError::Params(format!("material `{}` has no elastic constants", ply.material)))?;
            Lamina::new(ply.thickness, ply.angle, elastic, material.density.unwrap_or(0.0))
                .map_err(|e| EngineError::Params(format!("ply {} (material `{}`): {e}", i + 1, ply.material)))
        })
        .collect()
}

fn inspect(s: &mut Session, p: &Value) -> Result<Value> {
    let name: String = req(p, "name")?;
    let model = &s.model;
    let section = model.section(&name).ok_or_else(|| no_section(&name))?;
    let elements = model.set(&section.set).map(|set| set.elements.len());
    let mut out = json!({"name": name, "kind": section.kind.name(), "set": section.set, "set_elements": elements});
    if !section.material.is_empty() {
        out["material"] = json!(section.material);
    }
    match &section.kind {
        SectionKind::Composite { plies, offset, orientation } => {
            let laminae = laminae(model, plies)?;
            let stack = ShellSection::layered(&laminae, *offset, 0.0).map_err(|e| EngineError::Params(format!("section `{name}`: {e}")))?;
            let abd = stack.abd();
            let block = |r: usize, c: usize| -> Vec<[f64; 3]> { (0..3).map(|i| [abd[r + i][c], abd[r + i][c + 1], abd[r + i][c + 2]]).collect() };
            out["plies"] = json!(plies);
            out["thickness"] = json!(stack.thickness);
            out["offset"] = json!(offset);
            out["orientation"] = summary(orientation);
            out["stiffness"] = json!({"A": block(0, 0), "B": block(0, 3), "D": block(3, 3), "shear": stack.transverse_shear()});
            if let Some(labels) = opt::<Vec<u32>>(p, "elements")? {
                let mut rows = Vec::with_capacity(labels.len());
                for label in labels {
                    let el = model.element(label).ok_or_else(|| EngineError::invalid("elements", format!("there is no element {label}")))?;
                    let xyz: Vec<[f64; 3]> = el.nodes.iter().map(|n| model.node(*n).map_or([0.0; 3], |n| n.xyz)).collect();
                    let shell = Shell::new(el.kind, &xyz, stack.clone()).map_err(|e| EngineError::Params(format!("element {label}: {e}")))?;
                    let axes = shell.axes();
                    let at = |i: usize| xyz.get(i).copied().unwrap_or_default();
                    let direction = orientation.direction(label, at(0), at(1));
                    let theta = material_angle(&axes, direction).unwrap_or(0.0).to_degrees() + orientation.rotation;
                    rows.push(json!({
                        "label": label,
                        "own_direction": orientation.elements.contains_key(&label),
                        "normal": axes[2],
                        "material_angle": theta,
                        "ply_angles": plies.iter().map(|ply| theta + ply.angle).collect::<Vec<_>>(),
                    }));
                }
                out["elements"] = json!(rows);
            }
        }
        SectionKind::Shell { thickness, offset, points } => {
            out["thickness"] = json!(thickness);
            out["offset"] = json!(offset);
            out["points"] = json!(points);
        }
        other => out["definition"] = serde_json::to_value(other).unwrap_or(Value::Null),
    }
    Ok(out)
}

#[cfg(test)]
mod tests {
    use serde_json::json;

    use crate::Session;

    /// Two square quad4 shells side by side in the XY plane, the second one's first edge along Y,
    /// with a sandwich section on both, built only by commands.
    fn panel(s: &mut Session) {
        for (label, xyz) in
            [(1, [0.0, 0.0, 0.0]), (2, [1.0, 0.0, 0.0]), (3, [1.0, 1.0, 0.0]), (4, [0.0, 1.0, 0.0]), (5, [2.0, 0.0, 0.0]), (6, [2.0, 1.0, 0.0])]
        {
            s.execute("mesh.node.add", &json!({"label": label, "xyz": xyz})).unwrap();
        }
        s.execute("mesh.element.add", &json!({"label": 1, "kind": "quad4", "nodes": [1, 2, 3, 4]})).unwrap();
        s.execute("mesh.element.add", &json!({"label": 2, "kind": "quad4", "nodes": [2, 5, 6, 3]})).unwrap();
        s.execute("model.set.create", &json!({"name": "panel", "elements": [1, 2]})).unwrap();
        s.execute("model.material.create", &json!({"name": "Face", "elastic": {"type": "engineering_constants", "young": [140e3, 10e3, 10e3], "poisson": [0.3, 0.0, 0.0], "shear": [5e3, 5e3, 3.6e3]}, "density": 1.6e-9})).unwrap();
        s.execute("model.material.create", &json!({"name": "Core", "elastic": {"type": "engineering_constants", "young": [1.0, 1.0, 1.0], "poisson": [0.0, 0.0, 0.0], "shear": [0.4, 30.0, 30.0]}, "density": 5e-11})).unwrap();
        let plies = json!([{"material": "Face", "thickness": 0.5}, {"material": "Core", "thickness": 20.0}, {"material": "Face", "thickness": 0.5, "angle": 90}]);
        s.execute("model.section.create", &json!({"name": "Panel", "set": "panel", "kind": {"type": "composite", "plies": plies}})).unwrap();
    }

    #[test]
    fn an_agent_places_the_material_axes_and_reads_the_section_back() {
        let mut s = Session::default();
        panel(&mut s);
        let whole = s.execute("model.section.inspect", &json!({"name": "Panel", "elements": [1, 2]})).unwrap();
        assert_eq!(whole["kind"], "composite");
        assert!((whole["thickness"].as_f64().unwrap() - 21.0).abs() < 1e-9, "shown in mm: {whole}");
        // Unsymmetric faces (0 below, 90 above): membrane and bending couple.
        assert!(whole["stiffness"]["B"][0][0].as_f64().unwrap().abs() > 0.0, "{whole}");
        assert!(whole["stiffness"]["shear"][0].as_f64().unwrap() > 0.0);
        assert_eq!(whole["elements"][1]["material_angle"], 0.0, "global X on both: {whole}");
        // The first-edge rule: element 2's first edge (node 2 to 5) is along X too; turn the axes by 30°.
        let r = s.execute("model.section.orientation", &json!({"name": "Panel", "rule": "first_edge", "rotation": 30})).unwrap();
        assert_eq!(r["orientation"]["rule"], "first_edge");
        let turned = s.execute("model.section.inspect", &json!({"name": "Panel", "elements": [2]})).unwrap();
        assert!((turned["elements"][0]["material_angle"].as_f64().unwrap() - 30.0).abs() < 1e-12, "{turned}");
        assert!((turned["elements"][0]["ply_angles"][2].as_f64().unwrap() - 120.0).abs() < 1e-12);
        // Per-element directions from a file: element 1 along Y.
        let dir = std::env::temp_dir().join(format!("fieldcraft-layup-{}", std::process::id()));
        std::fs::create_dir_all(&dir).unwrap();
        let file = dir.join("directions.csv");
        std::fs::write(&file, "label,x,y,z\n1, 0, 1, 0\n").unwrap();
        let r = s.execute("model.section.orientation", &json!({"name": "Panel", "path": file.to_str().unwrap(), "rotation": 0})).unwrap();
        assert_eq!(r["orientation"]["element_directions"], 1);
        let read = s.execute("model.section.inspect", &json!({"name": "Panel", "elements": [1, 2]})).unwrap();
        assert!((read["elements"][0]["material_angle"].as_f64().unwrap() - 90.0).abs() < 1e-12, "{read}");
        assert_eq!(read["elements"][0]["own_direction"], true);
        assert_eq!(read["elements"][1]["material_angle"], 0.0);
        // A bad file changes nothing.
        std::fs::write(&file, "1, 0, 1, 0\n9, 1, 0, 0\n").unwrap();
        assert!(
            s.execute("model.section.orientation", &json!({"name": "Panel", "path": file.to_str().unwrap()}))
                .unwrap_err()
                .to_string()
                .contains("no element 9")
        );
        let r = s.execute("model.section.orientation", &json!({"name": "Panel", "clear": true})).unwrap();
        assert_eq!(r["orientation"]["element_directions"], 0);
        std::fs::remove_dir_all(&dir).ok();
    }

    #[test]
    fn a_static_solve_reports_its_energy_and_residual() {
        let mut s = Session::default();
        crate::cmd::solve::tests::cantilever(&mut s);
        let r = s.execute("solve.static", &json!({})).unwrap();
        let e = &r["energy"];
        let (strain, work) = (e["strain_energy"].as_f64().unwrap(), e["external_work"].as_f64().unwrap());
        assert!(strain > 0.0 && (strain - work).abs() <= 1e-9 * strain, "nothing prescribed to move: Clapeyron, {r}");
        assert!(e["residual"].as_f64().unwrap() < 1e-9, "{r}");
        assert!(
            r["units"]["energy"]["strain_energy"].is_string() || r["units"].to_string().contains("mJ") || r["units"].to_string().contains("J"),
            "{r}"
        );
    }
}
