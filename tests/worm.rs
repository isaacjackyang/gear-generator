//! Worm gear sets: the solids are closed, the teeth of the wheel touch the worm without cutting into
//! it while both turn, and all limits are explained.

use gear_gen::calc::{plan, GearGeom, PartPlan};
use gear_gen::geom::*;
use gear_gen::model::{build_model, Format, Model};
use gear_gen::params::*;
use gear_gen::profile::tooth_line;
use std::f64::consts::PI;

/// Example of a worm set with changes.
fn worm_set(f: impl Fn(&mut Common, &mut WormPart, &mut WheelPart)) -> GearSpec {
    let mut s = example(AssemblyKind::Worm);
    let Assembly::Worm { worm, wheel, .. } = &mut s.assembly else { unreachable!() };
    f(&mut s.common, worm, wheel);
    s
}

/// Starts, teeth, pitch diameter of the worm and width of the wheel. No hubs, shafts and bores.
fn plain(z1: u32, z2: u32, d1: f64, width: f64) -> GearSpec {
    worm_set(|c, worm, wheel| {
        c.face_width = width;
        *worm = WormPart { starts: z1, pitch_diameter: d1, ..Default::default() };
        *wheel = WheelPart { teeth: z2, ..Default::default() };
    })
}

fn with(mut s: GearSpec, f: impl Fn(&mut Common, &mut WormPart, &mut WheelPart)) -> GearSpec {
    let Assembly::Worm { worm, wheel, .. } = &mut s.assembly else { unreachable!() };
    f(&mut s.common, worm, wheel);
    s
}

fn cylindrical(s: GearSpec) -> GearSpec {
    with(s, |_, _, wheel| wheel.form = WheelForm::Cylindrical)
}

fn check(spec: &GearSpec, label: &str) -> Model {
    let m = build_model(spec, None).unwrap_or_else(|e| panic!("{label}: {e}"));
    for p in &m.parts {
        assert_eq!(p.mesh.open_edges(), 0, "{label} {}: open mesh", p.plan.name);
        assert!(p.mesh.volume() > 0.0, "{label} {}", p.plan.name);
    }
    m
}

/// A gear whose teeth are a profile that is swept along the axis: a worm or a cylindrical wheel.
struct Swept {
    gear: GearGeom,
    /// Outline of two teeth, coarse and exact.
    outlines: [Vec<V3>; 2],
}

/// Distance of a point from a line, positive on its left side, and the nearest point on the line.
fn distance(line: &[V3], q: V3) -> (f64, V3) {
    let foot = |s: &[V3]| {
        let along = s[1] - s[0];
        s[0].lerp(s[1], ((q - s[0]).dot(along) / along.dot(along)).clamp(0.0, 1.0))
    };
    let distances = (0..line.len() - 1).map(|i| (i, q.dist(foot(&line[i..]))));
    let (i, _) = distances.min_by(|a, b| a.1.total_cmp(&b.1)).unwrap();
    let p = foot(&line[i..]);
    // at a corner both lines count
    let direction = |i: usize| (line[i + 1] - line[i]).normalized();
    let mut along = direction(i);
    if p == line[i] && i > 0 {
        along += direction(i - 1);
    } else if p == line[i + 1] && i + 2 < line.len() {
        along += direction(i + 1);
    }
    (q.dist(p) * along.cross(q - p).z.signum(), p)
}

impl Swept {
    fn new(p: &PartPlan) -> Swept {
        let g = &p.gear;
        let outline = |tol: f64| {
            let tooth = tooth_line(g, tol * g.mn).unwrap();
            let before = tooth.iter().map(|p| p.rot_z(-2.0 * PI / g.z as f64));
            before.chain(tooth[1..].iter().copied()).collect()
        };
        Swept { gear: g.clone(), outlines: [outline(5e-3), outline(1e-5)] }
    }

    /// How deep a point lies in the gear, along the normal of its teeth. Negative outside.
    fn depth(&self, p: V3) -> f64 {
        let g = &self.gear;
        let beyond = p.xy_norm() - g.ra;
        if p.z < 0.0 || p.z > g.face_width || beyond > 0.5 * g.mn {
            return f64::MIN;
        }
        let q = p.with_z(0.0).rot_z(-g.turn(p.z));
        let pitch = 2.0 * PI / g.z as f64;
        let q = q.rot_z(-(q.angle() / pitch).round() * pitch);
        let (mut depth, mut foot) = distance(&self.outlines[0], q);
        if depth.abs() < 0.5 * g.mn {
            (depth, foot) = distance(&self.outlines[1], q);
        }
        // the profile moves sideways along the axis, so the normal is inclined
        let sideways = (q - foot).normalized().dot(v2(-foot.y, foot.x));
        depth / 1f64.hypot(sideways * g.turn(1.0))
    }
}

/// Points of the mesh of a part, each once.
fn points(m: &Model, part: usize) -> Vec<V3> {
    let mut points: Vec<V3> = m.parts[part].mesh.triangles().flatten().collect();
    points.sort_by(|a, b| (a.x, a.y, a.z).partial_cmp(&(b.x, b.y, b.z)).unwrap());
    points.dedup();
    points
}

/// Moves a point out of the assembly into the coordinates of a part.
fn into_part(to: &Placement, p: V3) -> V3 {
    let d = p - v3(to.x, to.y, to.z);
    let [x, y, z] = [V3::X, V3::Y, V3::Z].map(|axis| d.dot(to.apply_dir(axis)));
    v3(x, y, z)
}

/// Placements of worm and wheel after the worm has turned by `angle`.
fn turned(m: &Model, angle: f64) -> [Placement; 2] {
    let [mut worm, mut wheel] = [m.plan.parts[0].place, m.plan.parts[1].place];
    let (g1, g2) = (&m.plan.parts[0].gear, &m.plan.parts[1].gear);
    worm.rot += angle;
    wheel.rot += g1.hand * angle * g1.z as f64 / g2.z as f64;
    [worm, wheel]
}

/// Depth of the point of one part that lies deepest in the other one, and the heights above the left
/// face of the wheel of all points that nearly touch.
fn deepest(points: &[V3], [from, to]: [&Placement; 2], body: &Swept, near: f64) -> (f64, Vec<f64>) {
    let (mut deepest, mut touching) = (f64::MIN, Vec::new());
    for p in points {
        let place = from.apply(*p);
        let depth = body.depth(into_part(to, place));
        deepest = deepest.max(depth);
        if depth > -near {
            touching.push(place.z);
        }
    }
    (deepest, touching)
}

/// Sets of all kinds: name, spec.
fn sets() -> Vec<(&'static str, GearSpec)> {
    vec![
        ("one start", plain(1, 30, 20.0, 18.0)),
        ("two starts", plain(2, 31, 22.4, 16.0)),
        ("four starts", plain(4, 40, 0.0, 16.0)),
        ("lead angle of 34 degrees", plain(8, 40, 24.0, 14.0)),
        ("lead angle of 2 degrees", plain(1, 45, 56.0, 24.0)),
        ("undercut", plain(1, 9, 20.0, 14.0)),
        ("positive shift", with(plain(2, 25, 24.0, 14.0), |_, _, w| w.profile_shift = 0.7)),
        ("negative shift", with(plain(1, 40, 24.0, 16.0), |_, _, w| w.profile_shift = -0.45)),
        ("large outer diameter", with(plain(1, 30, 20.0, 14.0), |_, _, w| w.outer_diameter = 70.0)),
        ("other teeth", with(plain(3, 35, 30.0, 20.0), |c, _, _| (c.pressure_angle, c.dedendum_coef, c.root_fillet_coef) = (25.0, 1.4, 0.2))),
    ]
}

/// Turns a set through one pitch and looks for points that lie inside the other part.
fn runs_without_overlap(set: &GearSpec, label: &str) {
    let m = check(set, label);
    let Assembly::Worm { wheel: WheelPart { form, .. }, .. } = &set.assembly else { unreachable!() };
    let (throated, module) = (*form == WheelForm::Throated, set.common.module);
    let [worm_points, wheel_points] = [0, 1].map(|part| points(&m, part));
    let worm = Swept::new(&m.plan.parts[0]);
    let wheel = (!throated).then(|| Swept::new(&m.plan.parts[1]));
    let mut heights = Vec::new();
    for i in 0..10 {
        let [at1, at2] = turned(&m, 2.0 * PI / worm.gear.z as f64 * i as f64 / 10.0);
        let (depth, touching) = deepest(&wheel_points, [&at2, &at1], &worm, 1e-3 * module);
        assert!(depth < 2e-4 * module, "{label}, position {i}: the wheel reaches {depth} mm into the worm");
        // the lines of contact always pass near some points of the mesh
        assert!(!throated || depth > -1e-3 * module, "{label}, position {i}: the nearest points are {} mm apart", -depth);
        heights.extend(touching);
        if let Some(wheel) = &wheel {
            let (depth, _) = deepest(&worm_points, [&at1, &at2], wheel, 0.0);
            assert!(depth < 2e-4 * module, "{label}, position {i}: the worm reaches {depth} mm into the wheel");
        }
    }
    if throated {
        let (lo, hi) = heights.iter().fold((f64::MAX, f64::MIN), |(lo, hi), z| (lo.min(*z), hi.max(*z)));
        assert!(hi - lo > 0.6 * set.common.face_width, "{label}: contact only from {lo} to {hi}");
    }
}

#[test]
fn teeth_touch_without_overlap_while_turning() {
    std::thread::scope(|scope| {
        for (name, set) in sets() {
            for hand in [Hand::Right, Hand::Left] {
                for form in [WheelForm::Throated, WheelForm::Cylindrical] {
                    let set = with(set.clone(), |c, _, w| (c.helix_hand, w.form) = (hand, form));
                    scope.spawn(move || runs_without_overlap(&set, &format!("{name} {hand:?} {form:?}")));
                }
            }
        }
    });
}

#[test]
fn backlash_leaves_a_gap_on_both_sides() {
    for form in [WheelForm::Throated, WheelForm::Cylindrical] {
        for backlash in [0.05, 0.2] {
            let set = with(plain(2, 30, 20.0, 14.0), |c, _, w| (c.backlash, w.form) = (backlash, form));
            let m = check(&set, "backlash");
            let lead = (4.0f64 / 20.0).atan();
            let gap = 0.5 * backlash * 20f64.to_radians().cos() * lead.cos();
            let (points, body) = (points(&m, 1), Swept::new(&m.plan.parts[0]));
            for i in 0..5 {
                let [at1, at2] = turned(&m, PI * i as f64 / 5.0);
                // the middle position, and the wheel turned until it touches on one side
                for side in [0.0, -1.0, 1.0] {
                    let at2 = Placement { rot: at2.rot + side * 0.5 * backlash / m.plan.parts[1].gear.r, ..at2 };
                    let (depth, _) = deepest(&points, [&at2, &at1], &body, 0.0);
                    let (lo, hi) = if side == 0.0 { (0.7 * gap, 1.03 * gap + 3e-3) } else { (-4e-4, 8e-3) };
                    assert!(-depth > lo && -depth < hi, "{form:?} {backlash} {i} {side}: gap {} instead of {lo} to {hi}", -depth);
                }
            }
        }
    }
}

#[test]
fn dimensions_follow_the_usual_formulas() {
    // m = 2, one start, 30 teeth, d1 = 20
    let m = check(&example(AssemblyKind::Worm), "example");
    let near = |a: f64, b: f64| assert!((a - b).abs() < 1e-9, "{a} instead of {b}");
    let (worm, wheel) = (&m.plan.parts[0], &m.plan.parts[1]);
    near(m.plan.meshes[0].center_distance, 40.0);
    near(m.plan.ratio.as_ref().unwrap().1, 30.0);
    near(worm.gear.r, 10.0);
    near(worm.gear.ra, 12.0);
    near(worm.gear.rf, 7.5);
    near(90.0 - worm.gear.beta.to_degrees(), 0.1f64.atan().to_degrees());
    // one turn over the lead of one module x pi
    near(worm.gear.turn(2.0 * PI), 2.0 * PI);
    near(wheel.gear.r, 30.0);
    near(wheel.gear.ra, 32.0);
    near(wheel.gear.rf, 27.5);
    near(wheel.gear.outer(), 33.0);
    // solids: the wheel at the origin, the worm below it with its middle in the middle of the wheel
    let (lo, hi) = m.parts[1].mesh.bbox();
    near(lo.z, -8.0);
    near(hi.z, 16.0);
    let (lo, hi) = m.parts[0].mesh.bbox();
    near(hi.z - lo.z, worm.gear.face_width + 2.0 * 19.0);
    let [a, b] = [0.0, worm.gear.face_width].map(|z| worm.place.apply(v3(0.0, 0.0, z)));
    near(a.x, -40.0);
    near(b.x, -40.0);
    near(a.y, -b.y);
    near(a.z, 8.0);
    near(b.z, 8.0);
    assert!(b.y > 0.0);
    // the report
    let r = serde_json::to_value(m.report()).unwrap();
    let part = &r["parts"][0];
    assert_eq!((part["kind"].as_str(), part["teeth"].as_u64()), (Some("worm"), Some(1)));
    let lead = 0.1f64.atan().to_degrees();
    for (key, value) in [("pitch_diameter", 20.0), ("tip_diameter", 24.0), ("root_diameter", 15.0), ("lead", 2.0 * PI), ("lead_angle_deg", lead)] {
        near(part[key].as_f64().unwrap(), value);
    }
    let part = &r["parts"][1];
    assert_eq!(part["kind"].as_str(), Some("worm_wheel"));
    for (key, value) in [("pitch_diameter", 60.0), ("tip_diameter", 64.0), ("root_diameter", 55.0), ("outer_diameter", 66.0)] {
        near(part[key].as_f64().unwrap(), value);
    }
    assert!(r["meshes"][0].get("interference").is_none());
}

#[test]
fn hands_are_mirror_images() {
    for (name, set) in sets() {
        for form in [WheelForm::Throated, WheelForm::Cylindrical] {
            let [right, left] = [Hand::Right, Hand::Left].map(|hand| {
                check(&with(set.clone(), |c, _, w| (c.helix_hand, w.form) = (hand, form)), name)
            });
            for (a, b) in right.parts.iter().zip(&left.parts) {
                assert_eq!(a.plan.gear.hand, -b.plan.gear.hand);
                let q = a.mesh.volume() / b.mesh.volume();
                assert!((q - 1.0).abs() < 1e-4, "{name} {form:?} {}: {q}", a.plan.name);
            }
        }
    }
}

fn steps<const N: usize>(s: [(f64, f64); N]) -> Vec<ShaftStep> {
    s.map(|(diameter, length)| ShaftStep { diameter, length }).to_vec()
}

#[test]
fn worms_and_wheels_have_hubs_bores_shafts_and_chamfers() {
    let volume = |s: &GearSpec| check(s, "features").parts.iter().map(|p| p.mesh.volume()).collect::<Vec<f64>>();
    for form in [WheelForm::Throated, WheelForm::Cylindrical] {
        let bare = with(plain(2, 30, 24.0, 16.0), |_, _, w| w.form = form);
        let before = volume(&bare);
        let rich = with(bare.clone(), |_, worm, wheel| {
            worm.bore = Bore { enabled: true, shape: BoreShape::Hex, size: 5.0, ..Default::default() };
            worm.shaft_left = steps([(14.0, 6.0), (10.0, 12.0)]);
            worm.shaft_right = steps([(12.0, 20.0)]);
            wheel.bore = Bore { enabled: true, size: 12.0, ..Default::default() };
            wheel.hub_left = Hub { enabled: true, diameter: 30.0, length: 10.0 };
            wheel.hub_right = Hub { enabled: true, diameter: 26.0, length: 4.0 };
            wheel.set_screw = SetScrew { enabled: true, diameter: 4.0, ..Default::default() };
        });
        let after = volume(&rich);
        let disk = |d: f64| PI / 4.0 * d * d;
        let length = plan(&bare).unwrap().parts[0].gear.face_width;
        let hex = 3f64.sqrt() / 2.0 * 25.0 * (length + 38.0);
        let worm = disk(14.0) * 6.0 + disk(10.0) * 12.0 + disk(12.0) * 20.0 - hex;
        let wheel = disk(30.0) * 10.0 + disk(26.0) * 4.0 - disk(12.0) * 30.0 - disk(4.0) * 9.0;
        for ((a, b), added) in after.iter().zip(&before).zip([worm, wheel]) {
            assert!((a - b - added).abs() < 0.01 * added.abs(), "{form:?}: {} instead of {added}", a - b);
        }
    }
}

#[test]
fn chamfers_cut_the_tips_at_the_chosen_ends() {
    let size = 0.7;
    for form in [WheelForm::Throated, WheelForm::Cylindrical] {
        let bare = check(&with(plain(2, 30, 24.0, 16.0), |_, _, w| w.form = form), "bare");
        for sides in 1..4 {
            for edges in [ChamferEdges::Tip, ChamferEdges::Profile] {
                if edges == ChamferEdges::Profile && form == WheelForm::Throated {
                    continue;
                }
                let on = [sides & 1 > 0, sides & 2 > 0];
                let chamfer = |edges| Chamfer { left: on[0], right: on[1], size, edges };
                let set = with(plain(2, 30, 24.0, 16.0), |_, worm, wheel| {
                    worm.chamfer = chamfer(ChamferEdges::Tip);
                    wheel.form = form;
                    wheel.chamfer = chamfer(edges);
                });
                let m = check(&set, "chamfer");
                for (p, b) in m.parts.iter().zip(&bare.parts) {
                    let g = &p.plan.gear;
                    let label = format!("{form:?} sides={sides} {edges:?} {}", p.plan.name);
                    for (side, z) in [0.0, g.face_width].into_iter().enumerate() {
                        let radii = p.mesh.triangles().flatten().filter(|v| v.z == z).map(|v| v.xy_norm());
                        let (found, cut) = (radii.fold(0.0, f64::max), if on[side] { size } else { 0.0 });
                        assert!((found - g.outer() + cut).abs() < 1e-3, "{label}: {found}, outer radius {}", g.outer());
                    }
                    assert!(p.mesh.volume() < b.mesh.volume(), "{label}");
                }
            }
        }
    }
}

/// The number at the given place of a range like "name must be 1.5 to 7".
fn limit(e: &str, name: &str, last: bool) -> f64 {
    let range = e.split(&format!("{name} must be ")).nth(1).unwrap_or_else(|| panic!("{e}"));
    let range = range.split([')', ';']).next().unwrap();
    range.trim_start_matches("at least ").split(" to ").nth(last as usize).unwrap().parse().unwrap()
}

#[test]
fn limits_are_explained() {
    let error = |s: &GearSpec| build_model(s, None).err();
    let base = || plain(2, 30, 20.0, 14.0);

    // starts and teeth
    assert!(error(&plain(0, 30, 20.0, 14.0)).unwrap().contains("worm.starts must be at least 1"));
    assert!(error(&plain(1, 4, 20.0, 14.0)).unwrap().contains("teeth must be at least 5"));

    // the smallest worm is possible, a bit less is not
    for (starts, least) in [(1, [6.0, 6.0]), (3, [8.0, 6.0]), (8, [18.0, 11.0]), (20, [38.0, 29.0])] {
        for (form, least) in [WheelForm::Throated, WheelForm::Cylindrical].into_iter().zip(least) {
            let s = |d1: f64| with(plain(starts, 40, d1, 5.0), |_, _, w| w.form = form);
            let min = limit(&error(&s(1.0)).unwrap(), "worm.pitch_diameter", false);
            assert!(min >= least && min < 1.1 * least, "{starts} starts {form:?}: {min}");
            check(&s(min), &format!("{starts} starts, d1 = {min} {form:?}"));
            assert!(error(&s(min - 0.002)).is_some());
            // the automatic one is larger
            assert!(2.0 * check(&s(0.0), "automatic").plan.parts[0].gear.r > min);
        }
    }
    let e = error(&plain(3, 40, 7.0, 5.0)).unwrap();
    assert!(e.contains("cylindrical allows smaller worms"), "{e}");

    // the wheel cannot wrap around more than the worm
    let e = error(&plain(1, 30, 20.0, 40.0)).unwrap();
    let max: f64 = e.split("face_width at most ").nth(1).unwrap_or_else(|| panic!("{e}")).split(' ').next().unwrap().parse().unwrap();
    assert!(max > 20.0 && max < 22.0, "{max}");
    check(&plain(1, 30, 20.0, max), "widest wheel");
    assert!(error(&plain(1, 30, 20.0, max + 0.002)).is_some());
    check(&cylindrical(plain(1, 30, 20.0, 40.0)), "wide cylindrical wheel");

    // outer diameter
    let outer = |d: f64| with(base(), |_, _, w| w.outer_diameter = d);
    let e = error(&outer(500.0)).unwrap();
    let (min, max) = (limit(&e, "wheel.outer_diameter", false), limit(&e, "wheel.outer_diameter", true));
    assert_eq!((min, max), (64.0, 79.0), "{e}");
    for d in [min, max] {
        check(&outer(d), &format!("outer diameter {d}"));
    }
    assert!(error(&outer(min - 0.002)).is_some() && error(&outer(max + 0.002)).is_some());

    // only tips can have chamfers
    let profile = Chamfer { left: true, edges: ChamferEdges::Profile, ..Default::default() };
    assert!(error(&with(base(), |_, worm, _| worm.chamfer = profile.clone())).unwrap().contains("only chamfer.edges tip"));
    assert!(error(&with(base(), |_, _, wheel| wheel.chamfer = profile.clone())).unwrap().contains("only chamfer.edges tip"));
    check(&cylindrical(with(base(), |_, _, wheel| wheel.chamfer = profile.clone())), "chamfered cylindrical wheel");
    for worm in [true, false] {
        for form in [WheelForm::Throated, WheelForm::Cylindrical] {
            let s = |size: f64| {
                with(base(), |_, a, b| {
                    b.form = form;
                    *(if worm { &mut a.chamfer } else { &mut b.chamfer }) = Chamfer { left: true, right: true, size, ..Default::default() };
                })
            };
            let max = limit(&error(&s(50.0)).unwrap(), "chamfer.size", true);
            assert!(max > 1.0 && max < 10.0, "worm {worm} {form:?}: {max}");
            check(&s(max), &format!("chamfer of {max}, worm {worm} {form:?}"));
            assert!(error(&s(max + 0.002)).is_some());
        }
    }

    // a short worm is possible, but reported
    let m = check(&with(base(), |_, worm, _| worm.length = 8.0), "short worm");
    assert!(m.msg.warnings.iter().any(|w| w.contains("worm.length is shorter")), "{:?}", m.msg.warnings);
    assert!(check(&base(), "usual worm").msg.warnings.is_empty());
    assert!(error(&with(base(), |_, worm, _| worm.length = 0.01)).unwrap().contains("worm.length must be at least 0.1"));
    for bad in [f64::NAN, -3.0] {
        assert!(error(&with(base(), |_, worm, _| worm.length = bad)).is_some());
        assert!(error(&with(base(), |_, worm, _| worm.pitch_diameter = bad)).is_some());
        assert!(error(&with(base(), |_, _, wheel| wheel.outer_diameter = bad)).is_some());
    }
}

/// Sharp tips of the hob would leave fillets without a height where they cross the pitch circle.
#[test]
fn hobs_have_a_least_rounding() {
    let of = |rho: f64| with(plain(1, 30, 20.0, 18.0), |c, _, _| c.root_fillet_coef = rho);
    let note = |s: &GearSpec| plan(s).unwrap().msg.notes.into_iter().find(|n| n.contains("root_fillet_coef"));
    let wheel = |rho: f64| check(&of(rho), &format!("fillet {rho}")).parts[1].mesh.volume();
    assert!(note(&of(0.0)).is_some_and(|n| n.contains("root_fillet_coef 0.02 is used")));
    assert_eq!(note(&of(0.02)), None);
    assert_eq!(wheel(0.0), wheel(0.02));
    assert!(wheel(0.02) < wheel(0.38));
    // the roots of cylindrical wheels can be sharp
    assert_eq!(note(&cylindrical(of(0.0))), None);
    check(&cylindrical(of(0.0)), "cylindrical");
    // without clearance there is no room for a larger fillet, and small teeth are as good as large ones
    let volumes = [0.05, 1.0, 40.0].map(|m| {
        let s = with(plain(1, 17, 15.0 * m, 8.0 * m), |c, _, wheel| {
            (c.module, c.pressure_angle, c.dedendum_coef, c.backlash) = (m, 18.0, 1.0, 0.05 * m);
            wheel.profile_shift = 1.0;
        });
        assert!(note(&s).is_some_and(|n| n.contains("limited to 0.020")));
        check(&s, &format!("module {m}")).parts[1].mesh.volume() / m.powi(3)
    });
    assert!(volumes.iter().all(|v| (v / volumes[1] - 1.0).abs() < 1e-3), "{volumes:?}");
}

#[test]
fn a_helix_angle_changes_nothing() {
    let set = plain(1, 30, 20.0, 16.0);
    let other = with(set.clone(), |c, _, _| (c.helix_angle, c.herringbone) = (20.0, true));
    let [a, b] = [set, other].map(|s| check(&s, "helix"));
    for (a, b) in a.parts.iter().zip(&b.parts) {
        assert_eq!(a.mesh.volume(), b.mesh.volume());
    }
}

#[test]
fn center_distances_are_met() {
    let fitted = |a: f64, ratio: f64, f: &dyn Fn(&mut Common, &mut WormPart, &mut WheelPart, &mut Sizing)| {
        let mut s = example(AssemblyKind::Worm);
        let Assembly::Worm { sizing, worm, wheel } = &mut s.assembly else { unreachable!() };
        *sizing = Sizing { mode: SizingMode::CenterDistance, center_distance: a, ratio, keep_teeth: false };
        (worm.shaft_left, worm.shaft_right, wheel.hub_left.enabled, wheel.bore.enabled) = (vec![], vec![], false, false);
        s.common.face_width = 10.0;
        f(&mut s.common, worm, wheel, sizing);
        s
    };
    for (a, ratio, starts) in [(40.0, 30.0, 1), (50.0, 40.0, 1), (50.0, 20.0, 2), (63.0, 25.0, 2), (43.21, 30.0, 1), (100.0, 80.0, 1), (45.0, 7.5, 4)] {
        for form in [WheelForm::Throated, WheelForm::Cylindrical] {
            let label = format!("a={a} i={ratio} {starts} starts {form:?}");
            let m = check(&fitted(a, ratio, &|_, worm, wheel, _| (worm.starts, wheel.form) = (starts, form)), &label);
            assert!((m.plan.meshes[0].center_distance - a).abs() < 1e-9, "{label}: {}", m.plan.meshes[0].center_distance);
            assert_eq!(m.plan.ratio.as_ref().unwrap().1, ratio, "{label}");
            assert_eq!(m.plan.parts[1].gear.z as f64, ratio * starts as f64);
            assert!(m.msg.notes[0].contains("中心距模式"), "{:?}", m.msg.notes);
        }
    }
    // the diameter of the worm is given: the profile shift does the rest, and the ratio may differ a bit
    let m = check(&fitted(41.0, 30.0, &|_, worm, _, _| worm.pitch_diameter = 20.0), "given worm");
    assert_eq!(m.plan.parts[0].gear.r, 10.0);
    assert!((m.plan.meshes[0].center_distance - 41.0).abs() < 1e-9);
    // the report tells what to enter for the same set in the other mode
    let m = check(&fitted(38.8, 14.5, &|_, worm, _, _| (worm.starts, worm.pitch_diameter) = (2, 20.0)), "fitted");
    let report = m.report();
    let shift = report.parts[1].gear.as_ref().unwrap().profile_shift;
    assert!((shift + 0.1).abs() < 1e-9, "{shift}");
    let again = with(plain(2, 29, 20.0, 10.0), |_, _, wheel| wheel.profile_shift = shift);
    assert!((check(&again, "entered").plan.meshes[0].center_distance - 38.8).abs() < 1e-9);
    // own teeth: all announced distances are possible
    let own = |a: f64| fitted(a, 0.0, &|_, _, wheel, sizing| (wheel.teeth, sizing.keep_teeth) = (36, true));
    let (lo, hi) = gear_gen::sizing::reachable(&own(10.0)).unwrap();
    assert!(lo < 43.0 && hi > 60.0, "{lo} to {hi}");
    for a in [lo, 0.5 * (lo + hi), hi] {
        let m = check(&own(a), &format!("36 teeth at {a}"));
        assert!((m.plan.meshes[0].center_distance - a).abs() < 1e-9);
        assert_eq!(m.plan.parts[1].gear.z, 36);
    }
    let error = |s: &GearSpec| build_model(s, None).err().unwrap();
    let e = error(&own(2.0 * hi));
    assert!(e.contains(&format!("{lo:.2} ~ {hi:.2} mm")) && e.contains("set module to"), "{e}");
    // the suggested module works
    for (a, ratio, d1) in [(20.0, 60.0, 0.0), (500.0, 12.0, 0.0), (33.0, 50.0, 20.0)] {
        let s = fitted(a, ratio, &|_, worm, _, _| worm.pitch_diameter = d1);
        let e = error(&s);
        let module: f64 = e.split("set module to ").nth(1).unwrap_or_else(|| panic!("{e}")).trim_end_matches(')').parse().unwrap();
        let s = with(s, |c, worm, _| {
            c.module = module;
            c.face_width = 4.0 * module;
            if d1 > 0.0 {
                worm.pitch_diameter = d1;
            }
        });
        let p = plan(&s).unwrap_or_else(|e| panic!("a={a} i={ratio} m={module}: {e}"));
        assert!((p.meshes[0].center_distance - a).abs() < 1e-9);
    }
    assert!(error(&fitted(0.1, 30.0, &|_, _, _, _| {})).contains("center_distance must be at least 0.5"));
    assert!(error(&fitted(40.0, 0.5, &|_, _, _, _| {})).contains("ratio must be at least 1"));
    assert!(error(&fitted(40.0, 2.0, &|_, _, _, _| {})).contains("at least 5"));
}

#[test]
fn shafts_in_the_way_are_reported() {
    let warnings = |f: &dyn Fn(&mut WormPart, &mut WheelPart)| {
        check(&with(plain(1, 30, 20.0, 16.0), |_, a, b| f(a, b)), "shafts").msg.warnings
    };
    assert!(warnings(&|_, _| {}).is_empty());
    // a thick shaft beside a short thread runs into the wheel, further away it does not
    let thick = steps([(14.0, 2.0), (30.0, 30.0)]);
    let w = warnings(&|worm, _| worm.shaft_right = thick.clone());
    assert!(w.len() == 1 && w[0].contains("蝸桿") && w[0].contains("runs into wheel teeth"), "{w:?}");
    let far = steps([(14.0, 20.0), (30.0, 30.0)]);
    assert!(warnings(&|worm, _| worm.shaft_right = far.clone()).is_empty());
    // the same for a shaft of the wheel
    let w = warnings(&|_, wheel| wheel.shaft_left = steps([(30.0, 3.0), (75.0, 5.0)]));
    assert!(w.len() == 1 && w[0].contains("蝸輪") && w[0].contains("runs into worm teeth"), "{w:?}");
    assert!(warnings(&|_, wheel| wheel.shaft_left = steps([(30.0, 6.0), (75.0, 5.0)])).is_empty());
    // shafts of both
    let w = warnings(&|worm, wheel| {
        worm.length = 20.0;
        worm.shaft_left = steps([(12.0, 40.0)]);
        wheel.shaft_right = steps([(20.0, 10.0), (90.0, 3.0)]);
    });
    assert!(w.is_empty(), "{w:?}");
}

/// Corners of the box around all triangles of a binary STL file.
fn stl_box(file: &std::path::Path) -> (V3, V3) {
    let data = std::fs::read(file).unwrap();
    let number = |at: usize| f32::from_le_bytes(data[at..at + 4].try_into().unwrap()) as f64;
    let count = u32::from_le_bytes(data[80..84].try_into().unwrap()) as usize;
    assert_eq!(data.len(), 84 + 50 * count);
    let (mut lo, mut hi) = (v3(f64::MAX, f64::MAX, f64::MAX), v3(f64::MIN, f64::MIN, f64::MIN));
    for t in 0..count {
        for k in 1..4 {
            let at = 84 + 50 * t + 12 * k;
            let p = v3(number(at), number(at + 4), number(at + 8));
            lo = v3(lo.x.min(p.x), lo.y.min(p.y), lo.z.min(p.z));
            hi = v3(hi.x.max(p.x), hi.y.max(p.y), hi.z.max(p.z));
        }
    }
    (lo, hi)
}

#[test]
fn files_show_the_worm_beside_its_wheel() {
    let dir = std::env::temp_dir().join("gear_gen_test_worm");
    let _ = std::fs::remove_dir_all(&dir);
    let m = check(&example(AssemblyKind::Worm), "example");
    let near = |a: f64, b: f64| assert!((a - b).abs() < 2e-3, "{a} instead of {b}");
    let f = m.export(&dir.join("set.stl"), Format::Stl, false).unwrap();
    let (lo, hi) = stl_box(&f[0]);
    // the worm lies along Y below the wheel at X = -40, both are centered at Z = 8
    let half = 0.5 * m.plan.parts[0].gear.face_width + 19.0;
    near(lo.x, -40.0 - 12.0);
    assert!(hi.x > 32.9 && hi.x < 33.0 + 1e-6, "{}", hi.x);
    near(lo.y, -half);
    near(hi.y, half);
    near(lo.z, -8.0);
    near(hi.z, 8.0 + 12.0);
    let f = m.export(&dir.join("set.step"), Format::Step, false).unwrap();
    let text = std::fs::read_to_string(&f[0]).unwrap();
    assert_eq!(text.matches("MANIFOLD_SOLID_BREP").count(), 2);
    assert_eq!(text.matches("NEXT_ASSEMBLY_USAGE_OCCURRENCE").count(), 2);
    let f = m.export(&dir.join("part.stl"), Format::Stl, true).unwrap();
    let names: Vec<String> = f.iter().map(|f| f.file_name().unwrap().to_string_lossy().into_owned()).collect();
    assert_eq!(names, ["part_worm.stl", "part_wheel.stl"]);
    let _ = std::fs::remove_dir_all(&dir);
}
