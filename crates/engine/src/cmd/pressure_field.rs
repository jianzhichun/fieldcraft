//! Pressure fields as objects an agent works with: a pressure of its own on each element face,
//! read from a CSV file of `element, face, pressure` lines (as an input deck lists them element
//! by element), and the resultant of a step's loads before it is solved.

use std::collections::BTreeMap;

use fieldcraft_io::roots::Access;
use fieldcraft_model::units::Quantity;
use fieldcraft_model::{ElementFace, FacePressure, Load, MAX_FIELD_FACES};
use serde_json::{Value, json};

use super::{opt, req};
use crate::requirement::Requirement;
use crate::{CommandKind, CommandSpec, EngineError, Result, Session};

/// The largest pressure file read (about 4 million lines).
const MAX_FIELD_BYTES: u64 = 128 * 1024 * 1024;

pub const PRESSURE_FIELD: CommandSpec = CommandSpec {
    id: "model.load.pressure_field",
    label: "Pressure Field",
    params: r#"{"name": "Wind", "path": "pressures.csv" (one `element, face, pressure` line per face: face 1–6 of a solid, or 1 / SPOS and 2 / SNEG for a shell's positive and negative side; pressures in the display unit, positive pushing into the element), "scale"?: 1} — creates or replaces the pressure-field load `name` (a face listed twice takes the sum); the journal keeps the path. Activate it in steps with model.step.activate. Replies the faces read and their total force (Σ p A n, over the faces' current geometry)"#,
    form: Some(super::forms::PRESSURE_FIELD),
    kind: CommandKind::Model,
    requires: &[Requirement::Mesh],
    run: create,
};

/// The faces of `text`, pressures converted by `to_si`.
fn faces(text: &str, to_si: &dyn Fn(f64) -> Result<f64>, scale: f64) -> Result<Vec<FacePressure>> {
    let mut out = Vec::new();
    for (n, line) in text.lines().enumerate() {
        let line = line.split('#').next().unwrap_or_default().trim();
        if line.is_empty() {
            continue;
        }
        let at = |why: &str| EngineError::Params(format!("line {}: {why}", n + 1));
        let f: Vec<&str> = line.split(|c: char| c == ',' || c.is_whitespace()).filter(|s| !s.is_empty()).collect();
        let [element, face, value] = f.as_slice() else { return Err(at("expected element, face, pressure")) };
        let element: u32 = element.parse().map_err(|_| at("the element is not a label"))?;
        let face = match face.to_ascii_uppercase().as_str() {
            "SPOS" => 1,
            "SNEG" => 2,
            other => other.parse::<u8>().map_err(|_| at("the face is not 1–6, SPOS or SNEG"))?,
        };
        let value: f64 = value.parse().map_err(|_| at("the pressure is not a number"))?;
        out.push(FacePressure { face: ElementFace { element, face }, magnitude: to_si(value * scale)? });
        if out.len() > MAX_FIELD_FACES {
            return Err(at("too many faces"));
        }
    }
    if out.is_empty() {
        return Err(EngineError::Params("the file lists no faces".into()));
    }
    Ok(out)
}

fn create(s: &mut Session, p: &Value) -> Result<Value> {
    let name: String = req(p, "name")?;
    let scale: f64 = opt(p, "scale")?.unwrap_or(1.0);
    if !scale.is_finite() {
        return Err(EngineError::invalid("scale", "must be a finite number"));
    }
    let path = super::file_param(s, p, "path", Access::Read)?;
    let bytes = super::file::read_file(&path, MAX_FIELD_BYTES)?;
    let text = String::from_utf8(bytes).map_err(|_| EngineError::Params(format!("{path} is not UTF-8 text")))?;
    let input = s.input_units().clone();
    let to_si = |v: f64| input.to_si(Quantity::Pressure, v).map_err(|e| EngineError::Params(e.to_string()));
    let faces = faces(&text, &to_si, scale)?;
    let total = force(&s.model, &faces)?;
    let count = faces.len();
    let load = Load::PressureField { faces };
    if s.model.load(&name).is_some() {
        s.model.replace_load(&name, load)?;
    } else {
        s.model.add_load(&name, load)?;
    }
    Ok(json!({"name": name, "faces": count, "force": total}))
}

/// Σ p A n over the faces (−p along the outward normal, as the pressure pushes in), from the
/// faces' corner geometry: the area vector of a polygon face, ½ Σ xᵢ × xᵢ₊₁.
fn force(model: &fieldcraft_model::Model, faces: &[FacePressure]) -> Result<[f64; 3]> {
    let mut total = [0.0; 3];
    let mut corners: BTreeMap<(u32, u8), Vec<[f64; 3]>> = BTreeMap::new();
    for p in faces {
        let key = (p.face.element, p.face.face);
        let x = match corners.entry(key) {
            std::collections::btree_map::Entry::Occupied(e) => e.into_mut(),
            std::collections::btree_map::Entry::Vacant(e) => {
                let nodes = model
                    .face_nodes(p.face)
                    .ok_or_else(|| EngineError::Params(format!("element {} has no face {} (or is not in the mesh)", p.face.element, p.face.face)))?;
                e.insert(nodes.iter().filter_map(|n| model.node(*n).map(|n| n.xyz)).collect())
            }
        };
        let x = x.as_slice();
        // Corner nodes only: a quadratic face's mid-side nodes follow its corners.
        let k = match x.len() {
            6 => 3,
            8 => 4,
            n => n,
        };
        let mut area = [0.0; 3];
        for i in 0..k {
            let (a, b) = (x[i], x[(i + 1) % k]);
            area[0] += 0.5 * (a[1] * b[2] - a[2] * b[1]);
            area[1] += 0.5 * (a[2] * b[0] - a[0] * b[2]);
            area[2] += 0.5 * (a[0] * b[1] - a[1] * b[0]);
        }
        for c in 0..3 {
            total[c] -= p.magnitude * area[c];
        }
    }
    Ok(total)
}

#[cfg(test)]
mod tests {
    use crate::Session;
    use serde_json::json;

    #[test]
    fn a_pressure_field_reads_its_faces_and_pushes_like_the_uniform_pressure() {
        let dir = std::env::temp_dir().join(format!("fieldz-pressure-field-{}", std::process::id()));
        std::fs::create_dir_all(&dir).unwrap();
        let mut s = Session::default();
        s.execute("model.units", &json!({"system": "mm-t-s-N-MPa"})).unwrap();
        // A 2 × 1 plate of quad4 in z = 0, normal +z.
        for (l, x, y) in [(1, 0.0, 0.0), (2, 10.0, 0.0), (3, 20.0, 0.0), (4, 0.0, 10.0), (5, 10.0, 10.0), (6, 20.0, 10.0)] {
            s.execute("mesh.node.add", &json!({"label": l, "xyz": [x, y, 0.0]})).unwrap();
        }
        s.execute("mesh.element.add", &json!({"label": 1, "kind": "quad4", "nodes": [1, 2, 5, 4]})).unwrap();
        s.execute("mesh.element.add", &json!({"label": 2, "kind": "quad4", "nodes": [2, 3, 6, 5]})).unwrap();
        let path = dir.join("p.csv");
        std::fs::write(&path, "# element, face, pressure\n1, SPOS, 0.5\n2, 1, 0.25\n2 1 0.25\n").unwrap();
        let r = s.execute("model.load.pressure_field", &json!({"name": "wind", "path": path})).unwrap();
        assert_eq!(r["faces"], 3);
        // 0.5 on 100 mm² and 0.25 + 0.25 on 100 mm², pushing against +z: −100 N.
        assert!((r["force"][2].as_f64().unwrap() + 100.0).abs() < 1e-9, "{r}");
        let bad = dir.join("bad.csv");
        std::fs::write(&bad, "1, 9, 0.5\n").unwrap();
        let e = s.execute("model.load.pressure_field", &json!({"name": "x", "path": bad})).unwrap_err().to_string();
        assert!(e.contains("no face 9"), "{e}");
        std::fs::write(&bad, "1, SPOS\n").unwrap();
        assert!(s.execute("model.load.pressure_field", &json!({"name": "x", "path": bad})).unwrap_err().to_string().contains("line 1"));
    }
}
