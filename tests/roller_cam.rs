//! Roller cams: the rollers touch both sides of the groove at every moment while the cam turns the
//! disc, parts in the way are reported, and all limits are explained. The shape of the groove is tested
//! in the library.

use gear_gen::calc::plan;
use gear_gen::geom::*;
use gear_gen::model::{build_model, Format, Model};
use gear_gen::params::*;
use std::f64::consts::PI;

/// The example with changes.
fn set(f: impl Fn(&mut GearSpec)) -> GearSpec {
    let mut s = example(AssemblyKind::RollerCam);
    f(&mut s);
    s
}

fn parts(s: &mut GearSpec) -> (&mut CamPart, &mut DiscPart, &mut Rollers) {
    let Assembly::RollerCam { cam, disc, rollers, .. } = &mut s.assembly else { unreachable!() };
    (cam, disc, rollers)
}

fn steps<const N: usize>(s: [(f64, f64); N]) -> Vec<ShaftStep> {
    s.map(|(diameter, length)| ShaftStep { diameter, length }).to_vec()
}

/// Rollers alone on a plain disc below a cam without shafts.
fn plain(count: u32, circle: f64, diameter: f64, width: f64) -> GearSpec {
    set(|s| {
        let (cam, disc, rollers) = parts(s);
        (*cam, *disc) = Default::default();
        *rollers = Rollers { count, circle_diameter: circle, diameter, width, ..Default::default() };
    })
}

/// Distances between the sides of the rollers and the cam after the disc has turned by `turn`: the
/// smallest one of all rollers, and those on both sides of each roller that is completely in the groove.
fn gaps(m: &Model, turn: f64) -> (f64, Vec<[f64; 2]>) {
    let (cam, place) = (m.parts[0].plan.gear.cam().unwrap(), &m.parts[0].plan.place);
    let set = &m.rollers.as_ref().unwrap().plan;
    let heights = set.heights();
    let (sin, cos) = (-cam.turns * turn).sin_cos();
    let points: Vec<V3> = m.parts[0].mesh.faces.iter().flat_map(|f| &f.pts).map(|p| place.apply(v3(p.x * cos - p.y * sin, p.x * sin + p.y * cos, p.z))).collect();
    let points: Vec<V3> = points.into_iter().filter(|p| p.z > heights[0] && p.z < heights[1]).collect();
    let (mut smallest, mut inside) = (f64::MAX, Vec::new());
    for k in 0..set.studs.count {
        let (sin, cos) = (set.studs.angle(k) + turn).sin_cos();
        let axis = v2(set.studs.circle * cos, set.studs.circle * sin);
        let mut sides = [f64::MAX; 2];
        for p in &points {
            let side = &mut sides[(p.y > axis.y) as usize];
            *side = side.min((p.x - axis.x).hypot(p.y - axis.y) - set.radius);
        }
        smallest = smallest.min(sides[0]).min(sides[1]);
        if axis.x < 0.0 && axis.y.abs() + set.radius < 0.5 * cam.length {
            inside.push(sides);
        }
    }
    (smallest, inside)
}

#[test]
fn rollers_touch_both_sides_of_the_groove_all_the_time() {
    let mut specs = vec![
        set(|_| ()),
        set(|s| s.common.helix_hand = Hand::Left),
        set(|s| (parts(s).0.starts, s.common.backlash) = (2, 0.2)),
        plain(8, 80.0, 16.0, 11.0),
        plain(60, 260.0, 10.0, 7.0),
    ];
    // the axis of the cam away from its best place
    let mut aside = set(|_| ());
    if let Assembly::RollerCam { center_distance, .. } = &mut aside.assembly {
        *center_distance = 64.0;
    }
    specs.push(aside);
    for spec in specs {
        let m = build_model(&spec, Some(0.002)).unwrap();
        let step = 2.0 * PI / m.rollers.as_ref().unwrap().plan.studs.count as f64;
        let play = 0.5 * spec.common.backlash;
        let mut seen = 0;
        for i in 0..5 {
            let (smallest, inside) = gaps(&m, step * (0.23 * i as f64 - 0.4));
            assert!(smallest > play - 0.003, "{spec:?}: {smallest}");
            seen += inside.len();
            for gap in inside.into_iter().flatten() {
                assert!((gap - play).abs() < 0.006, "{spec:?}: {gap}");
            }
        }
        assert!(seen >= 3, "{spec:?}: {seen}");
    }
}

#[test]
fn the_ratio_follows_from_rollers_and_starts() {
    let s = set(|s| {
        parts(s).0.starts = 2;
        parts(s).2.count = 30;
        parts(s).2.circle_diameter = 170.0;
    });
    let p = plan(&s).unwrap();
    assert_eq!(p.ratio, Some(("cam/disc".to_string(), 15.0)));
    // a common module, face width or helix angle means nothing here
    let mut other = s.clone();
    other.common = Common { module: 7.0, face_width: 0.0, helix_angle: 80.0, herringbone: true, pressure_angle: 99.0, ..other.common };
    let (a, b) = (build_model(&s, None).unwrap(), build_model(&other, None).unwrap());
    for (a, b) in a.parts.iter().zip(&b.parts) {
        assert_eq!(a.mesh.volume(), b.mesh.volume());
    }
    let (a, b) = (a.report().notes, b.report().notes);
    assert!(a.is_empty(), "{a:?}");
    assert!(b.len() == 1 && b[0].contains("only helix_hand and backlash"), "{b:?}");
}

#[test]
fn files_have_every_roller_in_its_place() {
    let dir = std::env::temp_dir().join(format!("gear-gen-roller-cam-{}", std::process::id()));
    let export = |spec: &GearSpec, name: &str, separate: bool| {
        let files = build_model(spec, None).unwrap().export(&dir.join(name), Format::Step, separate).unwrap();
        let names: Vec<String> = files.iter().map(|f| f.file_name().unwrap().to_str().unwrap().to_string()).collect();
        let text = std::fs::read_to_string(&files[0]).unwrap();
        (names, text.matches("MANIFOLD_SOLID_BREP").count(), text.matches("NEXT_ASSEMBLY_USAGE_OCCURRENCE").count())
    };
    let s = set(|_| ());
    // one roller, used 24 times
    assert_eq!(export(&s, "all.step", false), (vec!["all.step".to_string()], 3, 26));
    assert_eq!(export(&s, "one.step", true), (["cam", "disc", "roller"].map(|n| format!("one_{n}.step")).to_vec(), 1, 0));
    let bought = set(|s| parts(s).2.enabled = false);
    assert_eq!(export(&bought, "bought.step", false), (vec!["bought.step".to_string()], 2, 2));
    assert_eq!(export(&bought, "two.step", true).0, ["cam", "disc"].map(|n| format!("two_{n}.step")));
    std::fs::remove_dir_all(&dir).unwrap();
}

#[test]
fn parts_in_the_way_are_reported() {
    let warnings = |f: &dyn Fn(&mut CamPart, &mut DiscPart, &mut Rollers)| {
        let s = set(|s| {
            let (cam, disc, rollers) = parts(s);
            f(cam, disc, rollers);
        });
        plan(&s).unwrap().msg.warnings
    };
    let contains = |w: Vec<String>, text: &str| assert!(w.len() == 1 && w[0].contains(text), "{w:?} instead of {text}");
    assert_eq!(warnings(&|_, _, _| ()), [""; 0]);
    // the axis of the cam is 27.6 mm above the disc and 18.6 mm above the rollers
    let shaft = |d: f64| move |c: &mut CamPart, _: &mut DiscPart, _: &mut Rollers| c.shaft_left = steps([(30.0, 1.0), (d, 12.0)]);
    assert_eq!(warnings(&shaft(37.0)), [""; 0]);
    contains(warnings(&shaft(40.0)), "螺旋槽凸輪的左軸第 2 段會碰到軸承盤的滾子");
    // also if the rollers are bought
    contains(warnings(&|c, d, r| (shaft(40.0)(c, d, r), r.enabled = false).1), "cam shaft_left[1] runs into disc rollers");
    let w = warnings(&shaft(56.0));
    assert!(w.len() == 2 && w[0].contains("會碰到軸承盤的盤體"), "{w:?}");
    // beyond the disc there is room for a large one
    assert_eq!(warnings(&|c, _, _| c.shaft_left = steps([(20.0, 60.0), (150.0, 5.0)])), [""; 0]);
    // something on the disc between the rollers: the cam begins 65.3 - 25 mm from its axis
    let post = |d: f64, length: f64| {
        move |_: &mut CamPart, disc: &mut DiscPart, _: &mut Rollers| {
            disc.bolts.enabled = false;
            disc.shaft_right = steps([(30.0, 1.0), (d, length)]);
        }
    };
    assert_eq!(warnings(&post(80.0, 60.0)), [""; 0]);
    contains(warnings(&post(81.0, 60.0)), "軸承盤的右軸第 2 段會碰到螺旋槽凸輪的肋");
    // low enough to stay below the cam, which is 7.83 mm above the disc there
    assert_eq!(warnings(&post(100.0, 6.8)), [""; 0]);
    contains(warnings(&post(100.0, 6.9)), "disc shaft_right[1] runs into cam ribs");
    let w = warnings(&post(130.0, 1.5));
    assert!(w.iter().any(|w| w.contains("disc shaft_right[1] runs into disc rollers")), "{w:?}");
}

#[test]
fn weak_drives_are_reported() {
    let warnings = |f: &dyn Fn(&mut CamPart)| plan(&set(|s| f(parts(s).0))).unwrap().msg.warnings;
    // 18.3 mm from roller to roller
    let w = warnings(&|c| c.length = 17.0);
    assert!(w.len() == 1 && w[0].contains("cam.length of at least 18.274"), "{w:?}");
    assert_eq!(warnings(&|c| c.length = 18.274), [""; 0]);
    let w = warnings(&|c| (c.length, c.outer_diameter) = (90.0, 58.0));
    assert!(w.len() == 1 && w[0].contains("large pressure angle"), "{w:?}");
}

/// The limit in a message really is the limit.
fn limit(spec: &GearSpec, field: &str, bad: f64, expected: f64) {
    let at = |v: f64| {
        let mut json = serde_json::to_value(spec).unwrap();
        let place = json.pointer_mut(&format!("/{}", field.replace('.', "/"))).unwrap_or_else(|| panic!("{field}?"));
        *place = if place.is_u64() { serde_json::json!(v as u64) } else { serde_json::json!(v) };
        plan(&serde_json::from_value(json).unwrap())
    };
    let e = at(bad).err().unwrap_or_else(|| panic!("{field} = {bad} is accepted"));
    let english = &e[e.rfind('(').map_or(0, |i| if e[..i].contains("must be") { e.find("must be").unwrap() } else { i })..];
    let numbers: Vec<f64> = english.split(|c: char| !(c.is_ascii_digit() || c == '.')).filter_map(|t| t.trim_end_matches('.').parse().ok()).collect();
    assert!(numbers.iter().any(|v| (v - expected).abs() < 1e-9), "{field} = {bad}: {e}");
    assert!(at(expected).is_ok(), "{field} = {expected}: {:?}", at(expected).err());
    let step = if spec_is_integer(spec, field) { 1.0 } else { 0.002 };
    let beyond = if expected > bad { expected - step } else { expected + step };
    assert!(at(beyond).is_err(), "{field} = {beyond} is accepted");
}

fn spec_is_integer(spec: &GearSpec, field: &str) -> bool {
    serde_json::to_value(spec).unwrap().pointer(&format!("/{}", field.replace('.', "/"))).unwrap().is_u64()
}

#[test]
fn limits_are_explained() {
    let s = set(|s| {
        let (cam, disc, _) = parts(s);
        (cam.shaft_left, cam.shaft_right) = (vec![], vec![]);
        (cam.outer_diameter, cam.length) = (50.0, 70.0);
        disc.bore.enabled = false;
    });
    let wide = plain(4, 300.0, 12.0, 8.0);
    for (spec, field, bad, expected) in [
        (&wide, "assembly.rollers.count", 3.0, 4.0),
        (&s, "assembly.rollers.diameter", 0.1, 0.3),
        (&s, "assembly.rollers.width", 0.05, 0.1),
        (&s, "assembly.rollers.chamfer", 4.0, 3.2),
        (&s, "assembly.rollers.stud_diameter", 11.5, 11.0),
        (&s, "assembly.cam.engagement", 9.0, 8.0),
        (&s, "assembly.cam.length", 130.0, 121.0),
        (&s, "assembly.disc.outer_diameter", 140.0, 144.4),
        (&s, "assembly.disc.thickness", 0.0, 0.1),
        (&s, "assembly.disc.bolts.count", 0.0, 1.0),
        (&s, "common.backlash", 3.0, 2.0),
    ] {
        // small rollers need other dimensions, too
        let spec = &if ["assembly.rollers.diameter", "assembly.rollers.width", "assembly.cam.length"].contains(&field) {
            let mut s = spec.clone();
            (parts(&mut s).0.outer_diameter, parts(&mut s).0.length, parts(&mut s).2.chamfer) = (0.0, 0.0, 0.0);
            if field == "assembly.cam.length" {
                (parts(&mut s).0.outer_diameter, parts(&mut s).2.count) = (110.0, 12);
            }
            s
        } else {
            spec.clone()
        };
        limit(spec, field, bad, expected);
    }
}

/// Limits that depend on several dimensions: the value in the message works, a bit less or more does not.
#[test]
fn stated_limits_can_be_used() {
    let bare = set(|s| {
        let (cam, disc, _) = parts(s);
        (cam.shaft_left, cam.shaft_right) = (vec![], vec![]);
        disc.bore.enabled = false;
        disc.bolts.enabled = false;
    });
    let with_bolts = set(|s| parts(s).0.shaft_left = vec![]);
    type Change = fn(&mut GearSpec, f64);
    let cases: [(&GearSpec, Change, f64, &str); 14] = [
        (&bare, |s, v| parts(s).0.outer_diameter = v, 20.0, "cam.outer_diameter must be at least "),
        (&bare, |s, v| parts(s).0.outer_diameter = v, 3000.0, "cam.outer_diameter at most "),
        (&bare, |s, v| parts(s).2.circle_diameter = v, 60.0, "rollers.circle_diameter must be at least "),
        (&bare, |s, v| parts(s).1.outer_diameter = v, 100.0, "disc.outer_diameter must be at least "),
        (&bare, |s, v| (parts(s).0.outer_diameter, parts(s).0.hub_left) = (50.0, Hub { enabled: true, diameter: v, length: 5.0 }), 49.0, "at most "),
        (&bare, |s, v| (parts(s).0.outer_diameter, parts(s).0.shaft_right) = (50.0, steps([(v, 5.0)])), 49.0, "at most "),
        (&bare, |s, v| parts(s).1.hub_left = Hub { enabled: true, diameter: v, length: 5.0 }, 149.0, "at most "),
        (&bare, |s, v| parts(s).1.hub_right = Hub { enabled: true, diameter: v, length: 1.0 }, 149.0, "at most "),
        (&with_bolts, |s, v| parts(s).1.shaft_left = steps([(v, 5.0)]), 130.0, "at most "),
        (&with_bolts, |s, v| parts(s).1.hub_right = Hub { enabled: true, diameter: v, length: 1.0 }, 130.0, "at most "),
        (&with_bolts, |s, v| parts(s).1.bore.size = v, 130.0, "at most "),
        (&bare, |s, v| parts(s).1.bore = Bore { enabled: true, size: v, ..Default::default() }, 138.0, "bore.size at most "),
        (&with_bolts, |s, v| parts(s).1.bolts.circle_diameter = v, 135.0, " to "),
        (&with_bolts, |s, v| parts(s).1.bolts.circle_diameter = v, 5.0, "disc.bolts.circle_diameter must be "),
    ];
    for (i, (base, change, bad, before)) in cases.into_iter().enumerate() {
        // hubs and shafts are checked when the solids are built
        let at = |v: f64| {
            let mut s = base.clone();
            change(&mut s, v);
            build_model(&s, None)
        };
        let e = at(bad).err().unwrap_or_else(|| panic!("{i}: {bad} is accepted"));
        let rest = &e[e.rfind(before).unwrap_or_else(|| panic!("{i}: {e}")) + before.len()..];
        let end = rest.find(|c: char| !(c.is_ascii_digit() || c == '.')).unwrap_or(rest.len());
        let stated: f64 = rest[..end].trim_end_matches('.').parse().unwrap_or_else(|_| panic!("{i}: {e}"));
        assert!(at(stated).is_ok(), "{i}: {e}\n{stated}: {:?}", at(stated).err());
        let beyond = if stated > bad { stated - 0.02 } else { stated + 0.02 };
        assert!(at(beyond).is_err(), "{i}: {e}\n{beyond} is accepted");
    }
}

#[test]
fn impossible_sets_are_explained() {
    let error = |f: &dyn Fn(&mut CamPart, &mut DiscPart, &mut Rollers)| {
        let s = set(|s| {
            let (cam, disc, rollers) = parts(s);
            f(cam, disc, rollers);
        });
        build_model(&s, None).err()
    };
    for (e, text) in [
        (error(&|c, _, _| c.starts = 0), "cam.starts"),
        (error(&|c, _, _| c.starts = 100), "fewer starts"),
        (error(&|c, _, r| (c.length, r.circle_diameter) = (60.0, 104.0)), "ribs of the cam"),
        (error(&|c, _, _| (c.outer_diameter, c.shaft_left) = (50.0, steps([(36.0, 5.0)]))), "shaft_left[0].diameter at most 35.8"),
        (error(&|_, d, _| (d.bolts.count, d.bolts.diameter) = (24, 20.0)), "no room for the bolt holes"),
        (error(&|_, d, _| d.bore.size = 130.0), "no room for the bolt holes"),
        (error(&|_, d, _| (d.bolts.enabled, d.bore.size) = (false, 137.0)), "軸承盤: 心軸孔"),
        (error(&|c, _, _| c.outer_diameter = f64::NAN), "cam.outer_diameter"),
        (error(&|_, _, r| r.gap = -1.0), "rollers.gap"),
        (error(&|_, _, r| r.circle_diameter = f64::INFINITY), "rollers.circle_diameter"),
    ] {
        assert!(e.as_ref().is_some_and(|e| e.contains(text)), "{e:?} instead of {text}");
    }
    // the stated number of bolts fits, one more does not
    let bolts = |count: u32| error(&|_, d, _| (d.bolts.count, d.bolts.diameter) = (count, 20.0));
    let e = bolts(24).unwrap();
    let most: u32 = e.split("bolts.count at most ").nth(1).unwrap_or_else(|| panic!("{e}")).split(' ').next().unwrap().parse().unwrap();
    assert!(bolts(most).is_none() && bolts(most + 1).is_some(), "{e}: {:?}", bolts(most));
}
