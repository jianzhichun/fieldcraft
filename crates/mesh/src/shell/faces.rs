//! A plate complex from the planar faces of a closed boundary surface: the B-rep topology the hex
//! meshers recover ([`crate::hex::brep`]), each chosen planar face a plate on its plane with the
//! outward normal, each of their B-rep edges a curve.

use std::collections::BTreeMap;

use super::{Plate, PlateComplex, ShellCurve};
use crate::hex::Surface;
use crate::hex::brep::Brep;
use crate::surface::BoundarySurface;
use crate::{Error, Result};

/// A face left out of the complex, and why.
#[derive(Debug, Clone, PartialEq)]
pub struct Skipped {
    /// The B-rep face tag.
    pub tag: u32,
    pub reason: &'static str,
}

impl PlateComplex {
    /// The complex of the planar faces of `surface` (`surfaces[tag]`: the analytic surface of face
    /// `tag`, if any) whose tags `faces` lists, or of every planar face when `faces` is `None`;
    /// `names[tag]` names the plates. A face that is not planar is skipped and listed; a tag
    /// `faces` names that the surface lacks is an error. Each curve is one B-rep edge.
    pub fn from_surface(
        surface: &BoundarySurface,
        surfaces: &[Option<Surface>],
        faces: Option<&[u32]>,
        names: &[String],
    ) -> Result<(PlateComplex, Vec<Skipped>)> {
        let brep = Brep::new(surface, surfaces)?;
        let chosen: Vec<usize> = match faces {
            None => (0..brep.faces.len()).collect(),
            Some(tags) => {
                let mut out = Vec::with_capacity(tags.len());
                for &t in tags {
                    let f = brep.faces.binary_search_by_key(&t, |f| f.id).map_err(|_| Error::Invalid(format!("the surface has no face {t}")))?;
                    if !out.contains(&f) {
                        out.push(f);
                    }
                }
                out.sort_unstable();
                out
            }
        };
        let mut skipped = Vec::new();
        let mut curve_of: BTreeMap<usize, usize> = BTreeMap::new();
        let mut vertex_of: BTreeMap<u32, u32> = BTreeMap::new();
        let mut complex = PlateComplex::default();
        for f in chosen {
            let Some(face) = brep.faces.get(f) else { continue };
            let Some((point, normal)) = face.plane else {
                skipped.push(Skipped { tag: face.id, reason: "not planar" });
                continue;
            };
            let p = complex.plates.len();
            let mut loops = Vec::with_capacity(face.loops.len());
            for lp in &face.loops {
                let mut uses = Vec::with_capacity(lp.len());
                for &(e, forward) in lp {
                    let c = match curve_of.get(&e) {
                        Some(&c) => c,
                        None => {
                            let verts = brep.edge_vertices(e, true);
                            let mut ends = [0u32; 2];
                            for (slot, v) in ends.iter_mut().zip([verts.first(), verts.last()]) {
                                let v = *v.ok_or_else(|| Error::Failed("an edge without points".into()))?;
                                let next = complex.vertices.len() as u32;
                                *slot = *vertex_of.entry(v).or_insert(next);
                                if *slot == next {
                                    complex.vertices.push(brep.point(v));
                                }
                            }
                            let mut faces: Vec<u32> = brep.edges.get(e).map(|x| x.faces.map(|f| brep.face_tag(f)).to_vec()).unwrap_or_default();
                            faces.sort_unstable();
                            faces.dedup();
                            complex.curves.push(ShellCurve { points: brep.edge_points(e, true), ends, plates: Vec::new(), faces });
                            curve_of.insert(e, complex.curves.len() - 1);
                            complex.curves.len() - 1
                        }
                    };
                    if let Some(curve) = complex.curves.get_mut(c)
                        && !curve.plates.contains(&p)
                    {
                        curve.plates.push(p);
                    }
                    uses.push((c, forward));
                }
                loops.push(uses);
            }
            let name = names.get(face.id as usize).cloned().unwrap_or_else(|| format!("face {}", face.id));
            let plate = Plate::new(name, face.id, point, normal, loops).ok_or_else(|| Error::Failed(format!("face {} has no normal", face.id)))?;
            complex.plates.push(plate);
        }
        if complex.plates.is_empty() {
            return Err(Error::Invalid("none of the faces is planar".into()));
        }
        Ok((complex, skipped))
    }
}
