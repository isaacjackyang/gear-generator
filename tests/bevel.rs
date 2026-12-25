//! Bevel gear sets: the solids are closed and have the right size, their axes meet where the pitch
//! cones have their apex, and all limits are explained. The shape of the teeth and their contact are
//! tested in the library.

use gear_gen::bevel::Bevel;
use gear_gen::calc::plan;
use gear_gen::geom::*;
use gear_gen::model::{build_model, Format, Model};
use gear_gen::params::*;
use gear_gen::profile::tooth_line;
use std::f64::consts::PI;

/// Example of a bevel set with changes.
fn bevel_set(f: impl Fn(&mut GearSpec)) -> GearSpec {
    let mut s = example(AssemblyKind::Bevel);
    f(&mut s);
    s
}

/// Numbers of teeth, shaft angle and face width. No hubs, shafts and bores.
fn plain(teeth: [u32; 2], angle: f64, width: f64) -> GearSpec {
    bevel_set(|s| {
        s.common.face_width = width;
        let [pinion, gear] = teeth.map(|teeth| BevelPart { teeth, ..Default::default() });
        s.assembly = Assembly::Bevel { shaft_angle: angle, profile_shift: 0.0, pinion, gear };
    })
}

fn common(mut s: GearSpec, f: impl Fn(&mut Common)) -> GearSpec {
    f(&mut s.common);
    s
}

fn parts(mut s: GearSpec, f: impl Fn(&mut BevelPart, &mut BevelPart)) -> GearSpec {
    let Assembly::Bevel { pinion, gear, .. } = &mut s.assembly else { unreachable!() };
    f(pinion, gear);
    s
}

fn shifted(mut s: GearSpec, x: f64) -> GearSpec {
    let Assembly::Bevel { profile_shift, .. } = &mut s.assembly else { unreachable!() };
    *profile_shift = x;
    s
}

fn check(spec: &GearSpec, label: &str) -> Model {
    let m = build_model(spec, None).unwrap_or_else(|e| panic!("{label}: {e}"));
    for p in &m.parts {
        assert_eq!(p.mesh.open_edges(), 0, "{label} {}: open mesh", p.plan.name);
        let q = p.mesh.volume() / volume(&m, p.plan.name.as_str());
        assert!((q - 1.0).abs() < 0.015, "{label} {}: {q} times the expected volume", p.plan.name);
    }
    m
}

fn bevel<'a>(m: &'a Model, name: &str) -> &'a Bevel {
    m.plan.parts.iter().find(|p| p.name == name).unwrap().gear.bevel().unwrap()
}

/// Volume of a gear from the outline of its teeth. Between the heel and the toe it is the difference
/// of two similar cones, which the flat faces close.
fn volume(m: &Model, name: &str) -> f64 {
    let part = m.plan.parts.iter().find(|p| p.name == name).unwrap();
    let (g, b) = (&part.gear, bevel(m, name));
    let line = tooth_line(g, 1e-4 * g.mn).unwrap();
    let area = g.z as f64 * line.windows(2).map(|w| 0.5 * w[0].cross(w[1]).z).sum::<f64>();
    let cone = b.distance * area * (1.0 - b.toe.powi(3)) / (3.0 * b.pitch.cos());
    let teeth = cone - PI * b.pitch.tan() / 3.0 * (b.flat[0].powi(3) - b.flat[1].powi(3));
    let gear_gen::calc::Features::External { bore, hubs, shafts, set_screw, .. } = &part.features else { unreachable!() };
    let disk = |d: f64| PI / 4.0 * d * d;
    let (mut added, mut length) = (0.0, b.length);
    for (hub, shaft) in hubs.iter().zip(shafts) {
        let hub = Some((hub.diameter, hub.length)).filter(|_| hub.enabled);
        for (d, l) in hub.into_iter().chain(shaft.iter().map(|s| (s.diameter, s.length))) {
            (added, length) = (added + disk(d) * l, length + l);
        }
    }
    if bore.enabled {
        let area = match bore.shape {
            BoreShape::Round => disk(bore.size),
            BoreShape::Square => bore.size * bore.size,
            BoreShape::Hex => 3f64.sqrt() / 2.0 * bore.size * bore.size,
        };
        added -= area * if bore.depth > 0.0 { bore.depth } else { length };
        if set_screw.enabled {
            added -= set_screw.count as f64 * disk(set_screw.diameter) * (hubs[0].diameter - bore.size) / 2.0;
        }
    }
    teeth + added
}

fn near(a: f64, b: f64) {
    assert!((a - b).abs() < 1e-9 * b.abs().max(1.0), "{a} instead of {b}");
}

#[test]
fn dimensions_follow_the_usual_formulas() {
    // m = 2, 20 and 40 teeth, 90 degrees
    let m = check(&example(AssemblyKind::Bevel), "example");
    let (g1, g2) = (&m.plan.parts[0].gear, &m.plan.parts[1].gear);
    let (b1, b2) = (bevel(&m, "pinion"), bevel(&m, "gear"));
    let (sin, cos) = 0.5f64.atan().sin_cos();
    near(b1.pitch.tan(), 0.5);
    near(b2.pitch.tan(), 2.0);
    near(b1.distance, 1f64.hypot(2.0) * 20.0);
    near(b2.distance, b1.distance);
    near(m.plan.ratio.as_ref().unwrap().1, 2.0);
    for (g, d, sin, cos) in [(g1, 40.0, sin, cos), (g2, 80.0, cos, sin)] {
        near(2.0 * g.r, d);
        near(2.0 * g.ra, d + 4.0 * cos);
        near(2.0 * g.rf, d - 5.0 * cos);
        let b = g.bevel().unwrap();
        near((b.tip_angle() - b.pitch).tan(), 2.0 / b.distance);
        near((b.root_angle() - b.pitch).tan(), -2.5 / b.distance);
        near(b.toe, 1.0 - 12.0 / b.distance);
        // the pitch circle lies below the apex, the roots above the back face
        near(b.at(0.0, 1.0).1, b.apex - b.distance * cos);
        near(b.at(b.root, 1.0).1, b.back);
        near(b.pitch.sin(), sin);
        // the solid
        let p = m.parts.iter().find(|p| p.plan.gear.z == g.z).unwrap();
        let (lo, hi) = p.mesh.bbox();
        let hub = if g.z == 20 { 8.0 } else { 10.0 };
        near(lo.z, -hub);
        near(hi.z, b.at(b.tip, b.toe).1);
        near(p.mesh.triangles().flatten().map(|v| v.xy_norm()).fold(0.0, f64::max), g.ra);
        // a tooth points to +X
        assert!((hi.x - g.ra).abs() < 0.03, "{} instead of {}", hi.x, g.ra);
        assert!(p.mesh.triangles().flatten().filter(|v| v.z == b.length).all(|v| v.xy_norm() < b.flat[1] + 1e-9));
    }
    // the report
    let r = serde_json::to_value(m.report()).unwrap();
    let part = &r["parts"][0];
    assert_eq!((part["kind"].as_str(), part["teeth"].as_u64()), (Some("bevel"), Some(20)));
    for (key, value) in [
        ("pitch_diameter", 40.0),
        ("tip_diameter", 2.0 * g1.ra),
        ("root_diameter", 2.0 * g1.rf),
        ("pitch_angle_deg", 0.5f64.atan().to_degrees()),
        ("tip_angle_deg", b1.tip_angle().to_degrees()),
        ("root_angle_deg", b1.root_angle().to_degrees()),
        ("cone_distance", b1.distance),
        ("small_end_module", 2.0 * b1.toe),
        ("mounting_distance", b1.apex),
        ("back_thickness", b1.back),
        ("body_length", b1.length),
    ] {
        near(part[key].as_f64().unwrap_or_else(|| panic!("{key}")), value);
    }
    let mesh = &r["meshes"][0];
    assert_eq!(mesh["shaft_angle_deg"].as_f64(), Some(90.0));
    assert!(mesh.get("center_distance").is_none() && mesh.get("interference").is_none());
    // sets with parallel axes have no shaft angle
    let r = serde_json::to_value(check_parallel().report()).unwrap();
    assert!(r["meshes"][0].get("shaft_angle_deg").is_none());
}

fn check_parallel() -> Model {
    build_model(&example(AssemblyKind::Pair), None).unwrap()
}

#[test]
fn axes_meet_in_the_apex_of_both_cones() {
    for angle in [10.0, 37.5, 60.0, 90.0, 100.0, 120.0] {
        for teeth in [[20, 20], [20, 25], [31, 20]] {
            let m = check(&plain(teeth, angle, 5.0), &format!("{angle} {teeth:?}"));
            let [p1, p2] = [&m.plan.parts[0], &m.plan.parts[1]];
            let [b1, b2] = [p1, p2].map(|p| p.gear.bevel().unwrap());
            near(b1.pitch + b2.pitch, f64::to_radians(angle));
            near(b1.pitch.sin() / b2.pitch.sin(), teeth[0] as f64 / teeth[1] as f64);
            let apex = p2.place.apply(V3::Z * b2.apex);
            assert!(p1.place.apply(V3::Z * b1.apex).dist(apex) < 1e-9, "{angle} {teeth:?}");
            near(p1.place.apply_dir(V3::Z).dot(p2.place.apply_dir(V3::Z)), f64::to_radians(angle).cos());
            // the pitch cones touch below the gear
            let element = |m: &Placement, b: &Bevel, turn: f64| {
                let (r, z) = b.at(0.0, 1.0);
                Placement { rot: 0.0, ..*m }.apply(v3(r * f64::cos(turn), r * f64::sin(turn), z))
            };
            let (e1, e2) = (element(&p1.place, b1, 0.0), element(&p2.place, b2, PI));
            assert!(e1.dist(e2) < 1e-9, "{angle} {teeth:?}: {e1:?} {e2:?}");
            assert!(e2.x < 0.0 && (e2.dist(apex) - b1.distance).abs() < 1e-9);
        }
    }
}

fn steps<const N: usize>(s: [(f64, f64); N]) -> Vec<ShaftStep> {
    s.map(|(diameter, length)| ShaftStep { diameter, length }).to_vec()
}

#[test]
fn all_kinds_of_teeth_and_bodies() {
    let hub = |diameter, length| Hub { enabled: true, diameter, length };
    let bodies = [
        plain([18, 30], 90.0, 10.0),
        parts(plain([18, 30], 90.0, 10.0), |pinion, gear| {
            pinion.bore = Bore { enabled: true, shape: BoreShape::Hex, size: 6.0, ..Default::default() };
            (pinion.hub_left, pinion.hub_right) = (hub(20.0, 7.0), hub(14.0, 2.0));
            gear.bore = Bore { enabled: true, shape: BoreShape::Square, size: 11.0, ..Default::default() };
            gear.hub_left = hub(28.0, 12.0);
            gear.set_screw = SetScrew { enabled: true, diameter: 4.0, count: 2, ..Default::default() };
        }),
        parts(plain([18, 30], 90.0, 10.0), |pinion, gear| {
            pinion.shaft_left = steps([(16.0, 5.0), (12.0, 20.0), (9.0, 8.0)]);
            pinion.shaft_right = steps([(12.0, 4.0)]);
            pinion.bore = Bore { enabled: true, size: 5.0, depth: 12.0, ..Default::default() };
            gear.shaft_left = steps([(20.0, 3.0), (30.0, 6.0)]);
            (gear.back_thickness, pinion.back_thickness) = (9.0, 0.8);
        }),
    ];
    for (i, set) in bodies.iter().enumerate() {
        for angle in [0.0, 12.0, 35.0, 60.0] {
            for hand in [Hand::Right, Hand::Left] {
                let set = common(set.clone(), |c| (c.helix_angle, c.helix_hand) = (angle, hand));
                let m = check(&set, &format!("body {i}, {angle} {hand:?}"));
                let hands = [0, 1].map(|p| m.plan.parts[p].gear.hand);
                assert_eq!(hands, if angle == 0.0 { [0.0; 2] } else { [hand.sign(), -hand.sign()] });
            }
        }
    }
    // other teeth
    for (label, set) in [
        ("undercut", plain([6, 14], 90.0, 4.0)),
        ("many teeth", plain([15, 160], 90.0, 40.0)),
        ("flat", plain([20, 60], 100.0, 12.0)),
        ("nearly parallel", plain([20, 60], 12.0, 80.0)),
        ("shift", shifted(plain([10, 30], 90.0, 9.0), 0.45)),
        ("no fillet", common(plain([15, 30], 90.0, 9.0), |c| c.root_fillet_coef = 0.0)),
        ("other proportions", common(plain([15, 30], 90.0, 9.0), |c| (c.pressure_angle, c.addendum_coef, c.dedendum_coef) = (30.0, 0.8, 1.0))),
        ("tiny", common(plain([20, 20], 90.0, 0.5), |c| c.module = 0.1)),
        ("huge", common(plain([20, 20], 90.0, 5000.0), |c| c.module = 1000.0)),
    ] {
        check(&set, label);
    }
}

#[test]
fn spiral_teeth_wind_around_long_cones() {
    // more than one turn, in several pieces
    let set = common(plain([12, 12], 14.0, 85.0), |c| c.helix_angle = 60.0);
    let m = check(&set, "winding");
    let b = bevel(&m, "pinion");
    assert!(b.twist().abs() > 2.0 * PI, "{}", b.twist());
    let twist = 60f64.to_radians().tan() / b.pitch.sin() * -b.toe.ln();
    assert!((b.twist().abs() - twist).abs() < 1e-9);
    // teeth of the usual spiral angle turn as far as the overlap ratio tells
    let set = common(plain([20, 40], 90.0, 14.0), |c| c.helix_angle = 35.0);
    let m = check(&set, "spiral");
    for name in ["pinion", "gear"] {
        let b = bevel(&m, name);
        let teeth = m.plan.parts.iter().find(|p| p.name == name).unwrap().gear.z as f64;
        near(b.twist().abs() / (2.0 * PI) * teeth, m.plan.meshes[0].overlap_ratio);
    }
}

#[test]
fn hands_are_mirror_images() {
    for angle in [90.0, 65.0] {
        let [right, left] = [Hand::Right, Hand::Left].map(|hand| {
            check(&common(plain([16, 30], angle, 9.0), |c| (c.helix_angle, c.helix_hand) = (30.0, hand)), "hand")
        });
        for (a, b) in right.parts.iter().zip(&left.parts) {
            assert_eq!(a.plan.gear.hand, -b.plan.gear.hand);
            assert!((a.mesh.volume() / b.mesh.volume() - 1.0).abs() < 1e-4, "{}", a.plan.name);
        }
    }
    // the angle of a herringbone gear is used, but not its shape
    let [plain, herringbone] = [false, true].map(|on| {
        check(&common(plain([16, 30], 90.0, 9.0), |c| (c.helix_angle, c.herringbone) = (25.0, on)), "herringbone")
    });
    assert_eq!(plain.parts[0].mesh.volume(), herringbone.parts[0].mesh.volume());
}

/// The numbers of a range like "name must be 1.5 to 7" or "name must be at least 1.5".
fn limits_of(e: &str, name: &str) -> Vec<f64> {
    let range = e.split(&format!("{name} must be ")).nth(1).unwrap_or_else(|| panic!("{e}"));
    let range = range.split([')', ';']).next().unwrap();
    range.trim_start_matches("at least ").split(" to ").map(|n| n.parse().unwrap()).collect()
}

#[test]
fn limits_are_explained() {
    let error = |s: &GearSpec| build_model(s, None).err();
    let base = || plain([20, 40], 90.0, 12.0);

    assert!(error(&plain([4, 40], 90.0, 5.0)).unwrap().contains("teeth must be at least 5"));
    for bad in [5.0, 175.0, -90.0, f64::NAN] {
        assert_eq!(limits_of(&error(&plain([20, 40], bad, 5.0)).unwrap(), "shaft_angle"), [10.0, 170.0]);
    }
    for bad in [-2.1, 2.1, f64::NAN] {
        assert_eq!(limits_of(&error(&shifted(base(), bad)).unwrap(), "profile_shift"), [-2.0, 2.0]);
    }

    // a wide shaft angle is only possible for similar numbers of teeth
    for (teeth, angle) in [([20, 40], 150.0), ([20, 40], 120.0), ([10, 60], 100.0), ([40, 20], 125.0)] {
        let e = error(&plain(teeth, angle, 5.0)).unwrap();
        let name = if teeth[0] > teeth[1] { "the pinion would be" } else { "the gear would be" };
        assert!(e.contains("shaft_angle too large") && e.contains(name), "{e}");
    }
    check(&plain([20, 20], 150.0, 3.0), "150 degrees");
    check(&plain([20, 24], 130.0, 5.0), "130 degrees");

    // the widest teeth end shortly before the apex
    for (teeth, angle) in [([20, 40], 90.0), ([20, 20], 90.0), ([12, 35], 60.0), ([20, 30], 110.0)] {
        let e = error(&plain(teeth, angle, 1000.0)).unwrap();
        let max: f64 = e.split("face_width at most ").nth(1).unwrap_or_else(|| panic!("{e}")).split(',').next().unwrap().parse().unwrap();
        let m = check(&plain(teeth, angle, max), &format!("widest {teeth:?} {angle}"));
        let b = bevel(&m, "pinion");
        assert!(max < b.distance && max > 0.9 * b.distance, "{max}, cone distance {}", b.distance);
        assert!(m.msg.warnings.iter().any(|w| w.contains("a third of the cone distance")), "{:?}", m.msg.warnings);
        assert!(error(&plain(teeth, angle, max + 0.002)).is_some());
    }
    // up to a third there is no warning
    assert!(check(&plain([20, 40], 90.0, 14.9), "a third").msg.warnings.is_empty());
    assert_eq!(check(&plain([20, 40], 90.0, 15.0), "a bit more").msg.warnings.len(), 1);

    // thickness behind the teeth
    for pinion in [true, false] {
        let with = |t: f64| parts(base(), |a, b| if pinion { a.back_thickness = t } else { b.back_thickness = t });
        let name = if pinion { "pinion.back_thickness" } else { "gear.back_thickness" };
        for bad in [1000.0, 0.01, -1.0, f64::NAN] {
            let range = limits_of(&error(&with(bad)).unwrap(), name);
            assert!(range.len() == 2 && range[0] < 0.2 && range[1] > if pinion { 8.0 } else { 70.0 }, "{range:?}");
            for t in &range {
                let m = check(&with(*t), &format!("{name} = {t}"));
                near(bevel(&m, if pinion { "pinion" } else { "gear" }).back, *t);
            }
            assert!(error(&with(range[0] - 0.002)).is_some() && error(&with(range[1] + 0.002)).is_some());
        }
    }

    // hubs and shafts stand on the flat faces, which are smaller than the root circles
    for (right, face) in [(false, "flat back face"), (true, "flat front face")] {
        let with = |d: f64| {
            parts(base(), |pinion, _| {
                let hub = Hub { enabled: true, diameter: d, length: 1.0 };
                *(if right { &mut pinion.hub_right } else { &mut pinion.hub_left }) = hub;
            })
        };
        let e = error(&with(60.0)).unwrap();
        assert!(e.contains(face), "{e}");
        let max: f64 = e.split("diameter at most ").nth(1).unwrap_or_else(|| panic!("{e}")).split(',').next().unwrap().parse().unwrap();
        let flat = 2.0 * bevel(&check(&base(), "base"), "pinion").flat[right as usize];
        assert!((max - (flat - 0.4)).abs() < 0.0011, "{max} for a face of {flat}");
        check(&with(max), "largest hub");
        assert!(error(&with(max + 0.002)).is_some());
    }
    let e = error(&parts(base(), |pinion, _| pinion.bore = Bore { enabled: true, size: 26.0, ..Default::default() })).unwrap();
    assert!(e.contains("at the flat front face"), "{e}");

    // teeth that cannot be cut
    assert!(error(&common(base(), |c| (c.addendum_coef, c.dedendum_coef) = (2.0, 2.5))).is_some());
    let m = check(&shifted(plain([8, 40], 90.0, 9.0), 0.9), "pointed");
    assert!(m.msg.notes.iter().any(|n| n.contains("pointed tip truncated")), "{:?}", m.msg.notes);
    let m = check(&common(base(), |c| (c.pressure_angle, c.dedendum_coef, c.root_fillet_coef) = (25.0, 1.5, 0.5)), "large fillet");
    assert!(m.msg.notes.iter().any(|n| n.contains("root fillet reduced")), "{:?}", m.msg.notes);
    let m = check(&plain([8, 40], 90.0, 9.0), "undercut");
    assert!(m.msg.warnings.iter().any(|w| w.contains("increase profile_shift")), "{:?}", m.msg.warnings);
    assert!(check(&shifted(plain([8, 40], 90.0, 9.0), 0.55), "no undercut").msg.warnings.is_empty());
}

/// The fillets of both sides of a tooth must not meet, or the teeth would come off.
#[test]
fn teeth_that_come_off_are_explained() {
    let of = |teeth, m: f64, ha: f64, hf: f64, x: f64| {
        let s = common(plain(teeth, 90.0, 3.0 * m), |c| (c.module, c.addendum_coef, c.dedendum_coef) = (m, ha, hf));
        plan(&shifted(s, x)).err().unwrap_or_default()
    };
    let e = of([90, 6], 40.0, 2.0, 2.05, 0.586);
    assert!(e.starts_with("大齒輪") && e.contains("undercut cuts through"), "{e}");
    let e = of([8, 40], 1.0, 2.0, 2.05, -0.4);
    assert!(e.starts_with("小齒輪") && e.contains("undercut cuts through"), "{e}");
    assert_eq!(of([90, 6], 40.0, 1.0, 1.25, 0.0), "");
    // sharp tools are as good as slightly rounded ones
    let sharp = |rho: f64| volume(&check(&common(plain([20, 40], 90.0, 10.0), |c| c.root_fillet_coef = rho), "sharp"), "gear");
    assert_eq!(sharp(0.0), sharp(0.02));
}

#[test]
fn hubs_and_shafts_in_the_way_are_reported() {
    let warnings = |angle: f64, f: &dyn Fn(&mut BevelPart, &mut BevelPart)| {
        check(&parts(plain([20, 40], angle, 12.0), f), "shafts").msg.warnings
    };
    for angle in [90.0, 70.0, 100.0] {
        assert!(warnings(angle, &|_, _| {}).is_empty());
        // both shafts go through the apex
        let w = warnings(angle, &|pinion, gear| {
            pinion.shaft_right = steps([(10.0, 40.0)]);
            gear.shaft_right = steps([(12.0, 40.0)]);
        });
        assert!(w.len() == 1 && w[0].contains("runs into"), "{angle}: {w:?}");
        // one of them alone has enough room, unless it reaches the body of the other gear
        assert!(warnings(angle, &|_, gear| gear.shaft_right = steps([(12.0, 40.0)])).is_empty(), "{angle}");
        assert!(warnings(angle, &|pinion, _| pinion.shaft_right = steps([(10.0, 20.0)])).is_empty(), "{angle}");
        // shafts at the back never touch
        let back = |pinion: &mut BevelPart, gear: &mut BevelPart| {
            pinion.shaft_left = steps([(20.0, 50.0), (30.0, 10.0)]);
            gear.shaft_left = steps([(30.0, 50.0)]);
        };
        assert!(warnings(angle, &back).is_empty(), "{angle}");
    }
    // a thick shaft in front of the gear runs into the teeth of the pinion
    let w = warnings(90.0, &|_, gear| gear.shaft_right = steps([(40.0, 8.0), (60.0, 30.0)]));
    assert!(w.len() == 1 && w[0].contains("大齒輪") && w[0].contains("runs into pinion teeth"), "{w:?}");
    // behind nearly parallel gears thick shafts meet
    let behind = |d: f64| warnings(20.0, &|pinion, gear| {
        pinion.shaft_left = steps([(20.0, 3.0), (d, 30.0)]);
        gear.shaft_left = steps([(30.0, 50.0)]);
    });
    let w = behind(110.0);
    assert!(w.len() == 1 && w[0].contains("pinion shaft_left[1] runs into gear shaft_left[0]"), "{w:?}");
    assert!(behind(70.0).is_empty());
}

#[test]
fn files_show_both_gears_in_mesh() {
    let dir = std::env::temp_dir().join("gear_gen_test_bevel");
    let _ = std::fs::remove_dir_all(&dir);
    let set = common(example(AssemblyKind::Bevel), |c| c.helix_angle = 20.0);
    let m = check(&set, "example");
    let f = m.export(&dir.join("set.step"), Format::Step, false).unwrap();
    let text = std::fs::read_to_string(&f[0]).unwrap();
    assert_eq!(text.matches("MANIFOLD_SOLID_BREP").count(), 2);
    assert_eq!(text.matches("NEXT_ASSEMBLY_USAGE_OCCURRENCE").count(), 2);
    assert_eq!(text.matches("CONICAL_SURFACE").count(), 8);
    let f = m.export(&dir.join("part.stl"), Format::Stl, true).unwrap();
    let names: Vec<String> = f.iter().map(|f| f.file_name().unwrap().to_string_lossy().into_owned()).collect();
    assert_eq!(names, ["part_pinion.stl", "part_gear.stl"]);
    let _ = std::fs::remove_dir_all(&dir);
}

#[test]
fn face_widths_do_not_change_the_heel() {
    // the large end follows from the module and the teeth alone
    let tip = |width: f64| {
        let p = plan(&plain([20, 40], 90.0, width)).unwrap();
        p.parts.iter().map(|p| (p.gear.r, p.gear.ra, p.gear.rf)).collect::<Vec<_>>()
    };
    assert_eq!(tip(3.0), tip(30.0));
    // equal gears have the same solid
    let m = check(&plain([25, 25], 90.0, 9.0), "miter");
    assert_eq!(m.parts[0].mesh.volume(), m.parts[1].mesh.volume());
}
