//! The model's mass, centre of mass and inertia, from the mass matrix the solver assembles: what
//! an agent checks a model's weight and balance by before solving.

use fieldcraft_solver::Limits;
use fieldcraft_solver::mass::{Audit, mass_properties, resultant_audited};
use serde_json::{Value, json};

use crate::requirement::Requirement;
use crate::{CommandKind, CommandSpec, EngineError, Result, Session};

pub const MASS_PROPERTIES: CommandSpec = CommandSpec {
    id: "model.mass_properties",
    label: "Mass Properties",
    params: r#"{} — the model's mass, centre of mass and inertia tensor (about the origin and about the centre of mass) from its consistent mass matrix, as the solver assembles it: every element's density, shells' and beams' rotary inertia, point masses and inertias; reference points and nodes of no element carry none. `mass` is the mass moving with a rigid translation along X, Y and Z (the three differ only when point masses do). Every element needs a density"#,
    form: Some(super::forms::MASS_PROPERTIES),
    kind: CommandKind::Session,
    requires: &[Requirement::Mesh],
    run,
};

pub const RESULTANT: CommandSpec = CommandSpec {
    id: "model.step.resultant",
    label: "Load Resultant",
    params: r#"{"step": "Load" (a static step; optional when there is one), "about"?: [0, 0, 0], "split"?: {"axis": "x|y|z", "origin": 0, "size": 100}, "below"?: 150} — the force and its moment about the point of the step's loads as the solver applies them (consistent nodal loads of forces, pressures and pressure fields; gravity on every element's mass), in total and per load, without solving: what the reactions must balance. With `split`, each load is also divided into bands of `size` along `axis` from `origin` (its nodes' forces, moments about `about`); with `below` (a Z plane, the model's units), each load's part below the plane is reported as `near_feet`. Per load the audit also gives the area it presses and that area's centre (pressure and traction loads on faces), and a pressure load's lowest and highest pressure"#,
    form: Some(super::forms::RESULTANT),
    kind: CommandKind::Session,
    requires: &[Requirement::Step],
    run: run_resultant,
};

fn run_resultant(s: &mut Session, p: &Value) -> Result<Value> {
    let step: Option<String> = super::opt(p, "step")?;
    let about = if p.get("about").is_some_and(|v| !v.is_null()) { super::xyz(p, "about")? } else { [0.0; 3] };
    let near_feet: Option<f64> = super::opt(p, "below")?;
    let split = super::opt::<Value>(p, "split")?
        .map(|v| {
            let axis = match v.get("axis").and_then(Value::as_str) {
                Some("x") => Ok(0),
                Some("y") => Ok(1),
                Some("z") => Ok(2),
                _ => Err(EngineError::Params("split.axis must be \"x\", \"y\" or \"z\"".into())),
            }?;
            let origin = v.get("origin").and_then(Value::as_f64).unwrap_or(0.0);
            let size = v.get("size").and_then(Value::as_f64).ok_or_else(|| EngineError::Params("split.size is required".into()))?;
            if !(size.is_finite() && size > 0.0) {
                return Err(EngineError::Params("split.size must be positive".into()));
            }
            Ok((axis, origin, size))
        })
        .transpose()?;
    let audit = Audit { split, near_feet };
    let r = resultant_audited(&s.model, step.as_deref(), about, &Limits::default(), audit)?;
    Ok(json!({
        "about": about,
        "force": r.force,
        "moment": r.moment,
        "loads": r.loads.iter().zip(&r.details).map(|((n, f, m), d)| {
            let mut o = json!({"name": n, "force": f, "moment": m});
            if let Some(area) = d.area { o["area"] = json!(area); }
            if let Some(centre) = d.centre { o["centre"] = json!(centre); }
            if let Some(pressure) = d.pressure { o["pressure"] = json!({"min": pressure[0], "max": pressure[1]}); }
            if !d.bands.is_empty() {
                o["bands"] = json!(d.bands.iter().map(|b| json!({"below": b.below, "above": b.above, "force": b.force, "moment": b.moment})).collect::<Vec<_>>());
            }
            if let Some(nf) = &d.near_feet {
                let mut nfo = json!({"z": nf.z, "force": nf.force, "moment": nf.moment});
                if let Some(area) = nf.area { nfo["area"] = json!(area); }
                o["near_feet"] = nfo;
            }
            o
        }).collect::<Vec<_>>(),
    }))
}

fn run(s: &mut Session, _: &Value) -> Result<Value> {
    let p = mass_properties(&s.model, &Limits::default())?;
    Ok(json!({
        "mass": p.mass,
        "centre": p.centre,
        "inertia": {"about_origin": p.inertia_origin, "about_centre": p.inertia_centre},
    }))
}

#[cfg(test)]
mod tests {
    use crate::Session;
    use serde_json::{Value, json};

    /// A 200 × 100 plate, 2 thick, at z = 10 (x 100–300, y 0–100), four by two quad4.
    fn plate(s: &mut Session) {
        let (nx, ny) = (4u32, 2u32);
        for j in 0..=ny {
            for i in 0..=nx {
                let xyz = [100.0 + 50.0 * f64::from(i), 50.0 * f64::from(j), 10.0];
                s.execute("mesh.node.add", &json!({"label": 1 + j * (nx + 1) + i, "xyz": xyz})).unwrap();
            }
        }
        for j in 0..ny {
            for i in 0..nx {
                let a = 1 + j * (nx + 1) + i;
                s.execute("mesh.element.add", &json!({"label": 1 + j * nx + i, "kind": "quad4", "nodes": [a, a + 1, a + nx + 2, a + nx + 1]}))
                    .unwrap();
            }
        }
        let all: Vec<u32> = (1..=nx * ny).collect();
        s.execute("model.set.create", &json!({"name": "plate", "elements": all})).unwrap();
        let steel = json!({"name": "Steel", "elastic": {"type": "isotropic", "young": 210000.0, "poisson": 0.3}, "density": 7.85e-9});
        s.execute("model.material.create", &steel).unwrap();
        s.execute("model.section.create", &json!({"name": "skin", "set": "plate", "material": "Steel", "kind": {"type": "shell", "thickness": 2.0}}))
            .unwrap();
    }

    fn num(v: &Value, ptr: &str) -> f64 {
        v.pointer(ptr).and_then(Value::as_f64).unwrap_or_else(|| panic!("{ptr} in {v}"))
    }

    #[test]
    fn a_plate_and_a_point_mass_weigh_and_balance_as_by_hand() {
        let mut s = Session::default();
        plate(&mut s);
        let r = s.execute("model.mass_properties", &json!({})).unwrap();
        // m = ρ t a b; centre at the plate's middle; about the centre the membrane part is
        // m b²/12, m a²/12, m (a² + b²)/12, and the rotary inertia of the thickness m t²/12 about
        // the in-plane axes.
        let (rho, t, a, b) = (7.85e-9, 2.0, 200.0, 100.0);
        let m = rho * t * a * b;
        let close = |x: f64, want: f64, what: &str| assert!((x - want).abs() <= 1e-9 * want.abs().max(m * 1e-6), "{what}: {x} against {want} in {r}");
        for k in 0..3 {
            close(num(&r, &format!("/mass/{k}")), m, "mass");
        }
        for (k, want) in [200.0, 50.0, 10.0].into_iter().enumerate() {
            close(num(&r, &format!("/centre/{k}")), want, "centre");
        }
        close(num(&r, "/inertia/about_centre/0/0"), m * (b * b + t * t) / 12.0, "Ixx");
        close(num(&r, "/inertia/about_centre/1/1"), m * (a * a + t * t) / 12.0, "Iyy");
        close(num(&r, "/inertia/about_centre/0/1"), 0.0, "Ixy");
        // About the origin: the parallel axis theorem.
        close(num(&r, "/inertia/about_origin/0/0"), m * (b * b + t * t) / 12.0 + m * (50.0f64.powi(2) + 10.0f64.powi(2)), "Ixx about O");
        close(num(&r, "/inertia/about_origin/0/2"), -m * 200.0 * 10.0, "Ixz about O");
        // A point mass at the corner node (100, 0, 10) moves the centre by its moment.
        let mp = m;
        s.execute("model.set.create", &json!({"name": "corner", "nodes": [1]})).unwrap();
        s.execute("model.mass.create", &json!({"name": "lump", "target": {"set": "corner"}, "mass": mp})).unwrap();
        let r = s.execute("model.mass_properties", &json!({})).unwrap();
        close(num(&r, "/mass/0"), m + mp, "mass with the lump");
        close(num(&r, "/centre/0"), (200.0 * m + 100.0 * mp) / (m + mp), "centre x with the lump");
        close(num(&r, "/centre/1"), (50.0 * m) / (m + mp), "centre y with the lump");
        // Without a density there is nothing to weigh.
        let mut bare = Session::default();
        plate(&mut bare);
        bare.execute("model.material.edit", &json!({"name": "Steel", "elastic": {"type": "isotropic", "young": 210000.0, "poisson": 0.3}})).unwrap();
        let e = bare.execute("model.mass_properties", &json!({})).unwrap_err().to_string();
        assert!(e.contains("density"), "{e}");
    }

    #[test]
    fn a_pressure_load_reports_its_area_centre_bands_and_near_feet_part() {
        let mut s = Session::default();
        plate(&mut s);
        // Element 1's first face is the 50 × 50 square (100, 0) (150, 0) (150, 50) (100, 50) at z = 10,
        // its normal +Z, so a pressure of 2 pushes it along −Z.
        s.execute("model.set.create", &json!({"name": "lid", "faces": [{"element": 1, "face": 1}]})).unwrap();
        s.execute("model.set.create", &json!({"name": "held", "nodes": [1]})).unwrap();
        s.execute("model.boundary_condition.create", &json!({"name": "fix", "type": "fixed", "target": {"set": "held"}})).unwrap();
        s.execute("model.load.create", &json!({"name": "press", "type": "pressure", "set": "lid", "magnitude": 2.0})).unwrap();
        s.execute("model.step.create", &json!({"name": "Load", "procedure": {"type": "static"}, "boundary_conditions": ["fix"], "loads": ["press"]})).unwrap();
        let r = s.execute("model.step.resultant", &json!({"split": {"axis": "z", "origin": 0.0, "size": 100.0}, "below": 150.0})).unwrap();
        let close = |x: f64, want: f64, what: &str| assert!((x - want).abs() <= 1e-9 * want.abs().max(1.0), "{what}: {x} against {want} in {r}");
        close(num(&r, "/loads/0/area"), 2500.0, "area");
        for (k, want) in [125.0, 25.0, 10.0].into_iter().enumerate() {
            close(num(&r, &format!("/loads/0/centre/{k}")), want, "centre");
        }
        close(num(&r, "/loads/0/pressure/min"), 2.0, "pressure min");
        close(num(&r, "/loads/0/pressure/max"), 2.0, "pressure max");
        // One band 0..100 holds the whole face; the moment about the origin is r × F.
        assert_eq!(r.pointer("/loads/0/bands/0/below").and_then(Value::as_f64), Some(0.0));
        close(num(&r, "/loads/0/bands/0/force/2"), -5000.0, "band force z");
        close(num(&r, "/loads/0/bands/0/moment/0"), -125000.0, "band moment x");
        close(num(&r, "/loads/0/bands/0/moment/1"), 625000.0, "band moment y");
        close(num(&r, "/loads/0/near_feet/force/2"), -5000.0, "near-feet force z");
        close(num(&r, "/loads/0/near_feet/area"), 2500.0, "near-feet area");
        // A plane below the face leaves nothing below it.
        let r = s.execute("model.step.resultant", &json!({"below": 5.0})).unwrap();
        close(num(&r, "/loads/0/near_feet/force/2"), 0.0, "near-feet force below");
        close(num(&r, "/loads/0/near_feet/area"), 0.0, "near-feet area below");
        // Without split or below, only the plain resultant fields are reported.
        let r = s.execute("model.step.resultant", &json!({})).unwrap();
        assert!(r.pointer("/loads/0/bands").is_none());
        assert!(r.pointer("/loads/0/near_feet").is_none());
        assert!(r.pointer("/loads/0/area").is_some());
        // A bad split is refused, not silently ignored.
        assert!(s.execute("model.step.resultant", &json!({"split": {"axis": "w", "size": 10}})).is_err());
        assert!(s.execute("model.step.resultant", &json!({"split": {"axis": "z", "size": 0}})).is_err());
    }
}
