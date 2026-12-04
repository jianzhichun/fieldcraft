//! Original analytic fixtures: a rectangular frame with X along (1,1,1), and unit shells.

use super::*;

fn read(text: &str) -> Read {
    read_limited(text, Preset::MmTonneS, Limits::default()).unwrap()
}

fn fails(text: &str) -> String {
    read_limited(text, Preset::MmTonneS, Limits::default()).unwrap_err().to_string()
}

const GRIDS: &str = "GRID,1,,0.,0.,0.\nGRID,2,,1.,0.,0.\nGRID,3,,1.,1.,0.\nGRID,4,,0.,1.,0.\nGRID,5,,1.,0.,1.\nGRID,6,,0.,0.,1.\n";
const FRAME: &str = "CORD2R,7,,10.,20.,30.,9.,20.,31.\n+,11.,21.,31.\n";
const LAMINATE: &str = "PCOMP,9,,,,,,,\n+,1,.1,10.,,1,.2,-25.\nMAT8,1,200000.,100000.,.2,50000.,40000.,30000.\n";
const ISOTROPIC: &str = "PSHELL,9,1,.3,1,,1\nMAT1,1,100000.,,.25\n";
const SHELLS: &str = "CQUAD4,1,9,1,2,3,4,7\nCTRIA3,2,9,1,4,2,7\nCQUAD4,3,9,1,2,5,6,7\nCTRIA3,4,9,1,4,6,7\nCQUAD4,5,9,1,2,3,4,30.\nCQUAD4,6,9,1,2,3,4,30.\nCTRIA3,7,9,1,2,4,60.\n";

fn deck(frame: &str, shells: &str, property: &str) -> String {
    format!("{GRIDS}{shells}{property}{frame}")
}

fn axis(m: &Model, eid: u32) -> (&MaterialAxis, &[Ply]) {
    let section = m.sections().values().find(|s| m.sets()[&s.set].elements.contains(&eid)).unwrap();
    let SectionKind::Composite { orientation, plies, .. } = &section.kind else { panic!("{section:?}") };
    (orientation, plies)
}

fn rotate(v: [f64; 3], n: [f64; 3], degrees: f64) -> [f64; 3] {
    let (s, c) = degrees.to_radians().sin_cos();
    let nv = cross(n, v);
    unit(std::array::from_fn(|i| v[i] * c + nv[i] * s)).unwrap()
}

/// Reconstruct the model's actual material axis, including the section rotation and ply angle.
fn actual(m: &Model, eid: u32, ply: Option<usize>) -> [f64; 3] {
    let e = m.element(eid).unwrap();
    let p: Vec<_> = e.nodes.iter().map(|&g| m.node(g).unwrap().xyz).collect();
    let n = unit(match p.as_slice() {
        [a, b, c] => cross(sub(*b, *a), sub(*c, *a)),
        [a, b, c, d] => cross(sub(*c, *a), sub(*d, *b)),
        _ => panic!(),
    })
    .unwrap();
    let (a, plies) = axis(m, eid);
    let d = a.direction(eid, p[0], p[1]);
    let d = unit(sub(d, n.map(|c| c * dot(d, n)))).unwrap();
    rotate(d, n, a.rotation + ply.map_or(0.0, |i| plies[i].angle))
}

fn close(got: [f64; 3], want: [f64; 3]) {
    let want = unit(want).unwrap();
    assert!(got.iter().zip(want).all(|(a, b)| (a - b).abs() < 1e-10), "{got:?} != {want:?}");
}

#[test]
fn cord2r_projects_per_quad_and_triangle_and_preserves_mixed_theta_and_plies() {
    let r = read(&deck(FRAME, SHELLS, LAMINATE));
    assert_eq!(r.unknown_count, 0);
    let m = &r.model;
    let (a, plies) = axis(m, 1);
    assert_eq!(a.rotation, 30.0);
    assert_eq!(plies.iter().map(|p| p.angle).collect::<Vec<_>>(), [10.0, -25.0]);
    for (eid, want) in [(1, [1.0, 1.0, 0.0]), (2, [1.0, 1.0, 0.0]), (3, [1.0, 0.0, 1.0]), (4, [0.0, 1.0, 1.0])] {
        close(actual(m, eid, None), want);
    }
    for eid in [5, 6, 7] {
        let angle = if eid == 7 { 60f64 } else { 30f64 };
        close(actual(m, eid, None), [angle.to_radians().cos(), angle.to_radians().sin(), 0.0]);
    }
    let root = unit([1.0, 1.0, 0.0]).unwrap();
    close(actual(m, 1, Some(0)), rotate(root, [0.0, 0.0, 1.0], 10.0));
    close(actual(m, 1, Some(1)), rotate(root, [0.0, 0.0, 1.0], -25.0));
    // Reversed triangle normal reverses the sign of the physical ply rotation, not the MCID.
    close(actual(m, 2, Some(0)), rotate(root, [0.0, 0.0, -1.0], 10.0));
    // MCID 0 still projects basic X, despite the same nonzero section rotation.
    let basic = read(&deck(FRAME, &SHELLS.replacen("3,4,7", "3,4,0", 1), LAMINATE));
    close(actual(&basic.model, 1, None), [1.0, 0.0, 0.0]);
}

#[test]
fn cord2r_mat8_pshell_uses_the_same_material_direction() {
    let property = "PSHELL,9,1,.3,1,,1\nMAT8,1,200000.,100000.,.2,50000.,40000.,30000.\n";
    let m = read(&deck(FRAME, SHELLS, property)).model;
    close(actual(&m, 1, Some(0)), [1.0, 1.0, 0.0]);
    assert_eq!(axis(&m, 1).1[0].angle, 0.0);
}

#[test]
fn cord2r_rid_chain_is_forward_referenced_rotated_and_translation_independent() {
    // Parent X=+Y, Y=-X, Z=+Z. Child X=(1,1,0) in that parent -> (-1,1,0).
    let child = "CORD2R,7,8,2.,3.,4.,2.,3.,5.\n+,3.,4.,4.\n";
    let parent = "CORD2R,8,9,10.,20.,30.,10.,20.,31.\n+,10.,21.,30.\n";
    let root = "CORD2R,9,,100.,200.,300.,100.,200.,301.\n+,101.,200.,300.\n";
    let translated_root = "CORD2R,9,,1000.,2000.,3000.,1000.,2000.,3001.\n+,1001.,2000.,3000.\n";
    let shells = "CQUAD4,1,9,1,2,3,4,7\n";
    for frames in [format!("{child}{parent}{root}"), format!("{child}{parent}{translated_root}"), format!("{root}{parent}{child}")] {
        for preset in [Preset::MmTonneS, Preset::MKgS] {
            let m = read_limited(&deck(&frames, shells, LAMINATE), preset, Limits::default()).unwrap().model;
            close(actual(&m, 1, None), [-1.0, 1.0, 0.0]);
        }
    }
}

/// Build original fixed-field entries, without depending on the Nastran writer's choices.
fn fixed_frame(large: bool) -> String {
    let fields = ["7", "0", "10.", "20.", "30.", "9.", "20.", "31.", "11.", "21.", "31."];
    let (width, count) = if large { (16, 4) } else { (8, 8) };
    let mut out = String::new();
    for (i, chunk) in fields.chunks(count).enumerate() {
        let head = if i == 0 {
            if large { "CORD2R*" } else { "CORD2R" }
        } else if large {
            "*"
        } else {
            "+"
        };
        out.push_str(&format!("{head:<8}"));
        for field in chunk {
            out.push_str(&format!("{field:>width$}"));
        }
        out.push('\n');
    }
    out
}

#[test]
fn cord2r_free_small_and_large_continuations_read_alike() {
    let expected = read(&deck(FRAME, SHELLS, LAMINATE)).model;
    for frame in [fixed_frame(false), fixed_frame(true), FRAME.replace("+,", ",")] {
        let r = read(&deck(&frame, SHELLS, LAMINATE));
        assert_eq!(r.unknown_count, 0);
        assert_eq!(r.model, expected, "{frame}");
    }
}

#[test]
fn cord2r_length_scale_does_not_scale_material_axes() {
    for length in ["1.E-200", "1.", "1.E200"] {
        let frame = format!("CORD2R,7,,0.,0.,0.,-{length},0.,{length}\n+,{length},{length},{length}\n");
        let m = read(&deck(&frame, SHELLS, LAMINATE)).model;
        close(actual(&m, 1, None), [1.0, 1.0, 0.0]);
    }
}

#[test]
fn cord2r_invalid_references_and_geometry_are_not_hidden_by_isotropy() {
    let shells = "CQUAD4,1,9,1,2,3,4,7\n";
    let cases = [
        (String::new(), "MCID 7 is not defined"),
        ("CORD2R,7,8,0.,0.,0.,0.,0.,1.\n+,1.,0.,0.\n".into(), "RID 8 is not defined"),
        (FRAME.replace("CORD2R,7,,", "CORD2R,7,7,"), "cyclic RID chain"),
        (format!("{}{}", FRAME.replace("CORD2R,7,,", "CORD2R,7,8,"), FRAME.replace("CORD2R,7,,", "CORD2R,8,7,")), "cyclic RID chain"),
        ("CORD2R,7,,0.,0.,0.,0.,0.,0.\n+,1.,0.,0.\n".into(), "degenerate"),
        ("CORD2R,7,,0.,0.,0.,0.,0.,1.\n+,0.,0.,2.\n".into(), "degenerate"),
        ("CORD2R,7,,0.,0.,0.,0.,0.,1.\n+,0.,0.,0.\n".into(), "degenerate"),
        (format!("{FRAME}{FRAME}"), "coordinate system 7 is defined twice"),
        // X=+Z, so its projection on the XY shell is zero.
        ("CORD2R,7,,0.,0.,0.,1.,0.,0.\n+,0.,0.,1.\n".into(), "parallel to the shell normal"),
    ];
    let r = read(&deck(FRAME, shells, ISOTROPIC));
    assert!(r.model.sections().values().all(|s| matches!(s.kind, SectionKind::Shell { .. })));
    for property in [ISOTROPIC, LAMINATE] {
        for (frame, expected) in &cases {
            let message = fails(&deck(frame, shells, property));
            assert!(message.contains(*expected) && message.contains("line"), "{message}: wanted {expected}");
        }
        // A collapsed shell must not supply an arbitrary material plane.
        let message = fails(&deck(FRAME, "CTRIA3,1,9,1,2,1,7\n", property));
        assert!(message.contains("degenerate"), "{message}");
    }
}

#[test]
fn unsupported_coordinate_cards_remain_unknown_but_are_refused_when_referenced() {
    for card in ["CORD2C", "CORD2S", "CORD1R", "CORD1C", "CORD1S"] {
        let unsupported = format!("{card},7,1,2,3\n");
        let r = read(&unsupported);
        assert_eq!(r.unknown_count, 1);
        assert_eq!(r.unknown[0].keyword, card);
        let message = fails(&deck(&unsupported, "CQUAD4,1,9,1,2,3,4,7\n", ISOTROPIC));
        assert!(message.contains(card) && message.contains("not supported"), "{message}");
        let frames = format!("{}{}", FRAME.replace("CORD2R,7,,", "CORD2R,8,7,"), unsupported);
        let message = fails(&frames);
        assert!(message.contains(card) && message.contains("CORD2R RID"), "{message}");
        let message = fails(&format!("{FRAME}{unsupported}"));
        assert!(message.contains("defined twice"), "{message}");
    }
    // The optional second definition in a CORD1 entry is also unsupported, not missing/basic.
    let unsupported = "CORD1R,8,1,2,3,7,1,2,3\n";
    let message = fails(&deck(unsupported, "CQUAD4,1,9,1,2,3,4,7\n", ISOTROPIC));
    assert!(message.contains("CORD1R") && message.contains("not supported"), "{message}");
    assert!(fails(&format!("{unsupported}{FRAME}")).contains("defined twice"));
}

#[test]
fn rectangular_material_frames_do_not_enable_grid_or_load_coordinate_transforms() {
    for (entry, expected) in [
        ("GRID,1,7,0.,0.,0.\n", "coordinate system CP 7"),
        ("GRID,1,,0.,0.,0.,7\n", "coordinate system CD 7"),
        ("FORCE,1,1,7,1.,1.,0.,0.\n", "coordinate system"),
        ("MOMENT,1,1,7,1.,1.,0.,0.\n", "coordinate system"),
        ("GRAV,1,7,1.,0.,0.,-1.\n", "coordinate system"),
    ] {
        let message = fails(&format!("{FRAME}{entry}"));
        assert!(message.contains(expected), "{message}");
    }
    assert_eq!(read(&format!("{FRAME}GRID,1,0,0.,0.,0.,0\n")).model.nodes().len(), 1);
}

#[test]
fn cord2r_long_forward_chain_is_iterative() {
    let mut frames = String::new();
    for cid in 1..=4096 {
        let rid = if cid == 4096 { 0 } else { cid + 1 };
        frames.push_str(&format!("CORD2R,{cid},{rid},0.,0.,0.,0.,0.,1.\n+,1.,0.,0.\n"));
    }
    let m = read(&deck(&frames, "CQUAD4,1,9,1,2,3,4,1\n", LAMINATE)).model;
    close(actual(&m, 1, None), [1.0, 0.0, 0.0]);
}

#[test]
fn written_cord2r_axes_read_back_with_each_actual_ply_direction() {
    let input = format!("SOL 101\nCEND\nSUBCASE 1\nSPC=1\nBEGIN BULK\n{}SPC1,1,123456,1,THRU,6\nENDDATA\n", deck(FRAME, SHELLS, LAMINATE));
    let first = read(&input).model;
    let written = crate::nastran::write(&first, Preset::MmTonneS).unwrap();
    let second = read(&written);
    assert_eq!(second.unknown_count, 0, "{:?}", second.unknown_all);
    for eid in 1..=7 {
        for ply in [None, Some(0), Some(1)] {
            close(actual(&second.model, eid, ply), actual(&first, eid, ply));
        }
    }
}
