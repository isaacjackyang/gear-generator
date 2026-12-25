//! Spokes of external gears: closed solids of the right size, limits that hold what they say, and what they are used for.

use gear_gen::calc::PartPlan;
use gear_gen::model::{build_model, Model};
use gear_gen::params::*;
use gear_gen::spokes::SpokePlan;
use std::f64::consts::PI;

const TOL: f64 = 0.002;

fn single(gear: GearPart) -> GearSpec {
    GearSpec { assembly: Assembly::Single { gear }, ..GearSpec::default() }
}

/// A gear with a bore and spokes.
fn gear(teeth: u32, bore: f64, spokes: Spokes) -> GearPart {
    GearPart {
        teeth,
        bore: Bore { enabled: true, size: bore, ..Default::default() },
        spokes: Spokes { enabled: true, ..spokes },
        ..Default::default()
    }
}

/// The same without spokes.
fn full(mut spec: GearSpec) -> GearSpec {
    for g in gears(&mut spec.assembly) {
        g.spokes.enabled = false;
    }
    spec
}

fn gears(a: &mut Assembly) -> Vec<&mut GearPart> {
    match a {
        Assembly::Single { gear } => vec![gear],
        Assembly::Pair { pinion, gear, .. } => vec![pinion, gear],
        Assembly::Internal { pinion, .. } | Assembly::RackPinion { pinion, .. } => vec![pinion],
        Assembly::Planetary { sun, planet, .. } => vec![sun, planet],
        _ => vec![],
    }
}

fn build(spec: &GearSpec) -> Result<Model, String> {
    build_model(spec, Some(TOL))
}

fn plan(p: &PartPlan) -> SpokePlan {
    SpokePlan::of(p).unwrap().expect("this gear has spokes")
}

/// What spokes leave out of a full disc, summed up over rings around the axis.
fn removed(s: &SpokePlan, face_width: f64) -> f64 {
    let (n, half, f) = (s.count as f64, 0.5 * s.width, s.fillet);
    // angle between the middle of a spoke and its side at a distance from the axis
    let side = |r: f64| {
        let straight = (half / r).min(1.0).asin();
        let fillet = |middle: f64, inside: bool| {
            // where the circle of a fillet has its center, and where it becomes the straight side
            let (y, x) = (half + f, (middle * middle - (half + f).powi(2)).sqrt());
            let end = x.hypot(half);
            let there = if inside { r < end } else { r > end };
            let to = (r * r + middle * middle - f * f) / (2.0 * r * middle);
            there.then(|| y.atan2(x) - to.clamp(-1.0, 1.0).acos())
        };
        fillet(s.inner + f, true).or(fillet(s.outer - f, false)).unwrap_or(straight)
    };
    let rings = 20_000;
    let step = (s.outer - s.inner) / rings as f64;
    let open: f64 = (0..rings).map(|i| s.inner + (i as f64 + 0.5) * step).map(|r| 2.0 * n * r * (PI / n - side(r)) * step).sum();
    let ring = PI * (s.outer * s.outer - s.inner * s.inner);
    open * s.thickness() + ring * (face_width - s.thickness())
}

/// Builds the gear with and without its spokes and compares what they save with the calculation.
fn check(spec: &GearSpec, label: &str) -> Model {
    let m = build(spec).unwrap_or_else(|e| panic!("{label}: {e}"));
    let solid = build(&full(spec.clone())).unwrap();
    for (p, q) in m.parts.iter().zip(&solid.parts) {
        assert_eq!(p.mesh.open_edges(), 0, "{label}/{}: open mesh", p.plan.name);
        let Some(s) = SpokePlan::of(&p.plan).unwrap() else { continue };
        let (saved, e) = (q.mesh.volume() - p.mesh.volume(), removed(&s, p.plan.gear.face_width));
        assert!((saved / e - 1.0).abs() < 4e-3, "{label}/{}: {saved} mm³ less instead of {e}", p.plan.name);
    }
    m
}

#[test]
fn spokes_save_what_they_should() {
    let with = |spokes: Spokes| single(gear(48, 12.0, spokes));
    check(&with(Spokes::default()), "automatic");
    for count in [2, 3, 4, 6, 9, 20] {
        for thickness in [0.0, 4.0] {
            check(&with(Spokes { count, thickness, ..Default::default() }), &format!("{count} spokes, {thickness} mm thick"));
        }
    }
    let own = Spokes { count: 6, width: 7.0, thickness: 3.0, hub_diameter: 28.0, rim_thickness: 5.0, fillet: 2.5, ..Default::default() };
    let m = check(&with(own.clone()), "all dimensions");
    let s = plan(&m.parts[0].plan);
    let rf = m.parts[0].plan.gear.rf;
    for (v, e) in [(s.width, 7.0), (s.thickness(), 3.0), (2.0 * s.inner, 28.0), (rf - s.outer, 5.0), (s.fillet, 2.5)] {
        assert!((v - e).abs() < 1e-9, "{v} instead of {e}");
    }
    // the faces of the spokes lie equally deep on both sides
    assert_eq!(s.z, [3.5, 6.5]);
    check(&with(Spokes { thickness: 0.0, ..own }), "all dimensions, as thick as the gear");
}

#[test]
fn spokes_work_with_every_other_option() {
    let hub = |diameter: f64| Hub { enabled: true, diameter, length: 8.0 };
    for thickness in [0.0, 4.0] {
        for shape in [BoreShape::Round, BoreShape::Square, BoreShape::Hex] {
            let mut g = gear(50, 12.0, Spokes { thickness, ..Default::default() });
            g.bore.shape = shape;
            (g.hub_left, g.hub_right) = (hub(28.0), hub(24.0));
            g.set_screw = SetScrew { enabled: true, diameter: 3.0, side: HubSide::Both, count: 2, spacing: 90.0 };
            g.chamfer = Chamfer { left: true, right: true, size: 0.5, edges: ChamferEdges::Profile };
            let mut spec = single(g);
            check(&spec, &format!("{shape:?}, {thickness}"));
            spec.common.helix_angle = 20.0;
            check(&spec, &format!("{shape:?}, {thickness}, helical"));
            spec.common.herringbone = true;
            check(&spec, &format!("{shape:?}, {thickness}, herringbone"));
        }
        // shafts, a blind bore, and no bore at all
        let mut g = gear(50, 6.0, Spokes { thickness, ..Default::default() });
        g.shaft_left = vec![ShaftStep { diameter: 20.0, length: 5.0 }, ShaftStep { diameter: 12.0, length: 10.0 }];
        g.shaft_right = vec![ShaftStep { diameter: 16.0, length: 6.0 }];
        g.bore.depth = 9.0;
        check(&single(g.clone()), &format!("shafts and a blind bore, {thickness}"));
        g.bore.enabled = false;
        (g.shaft_left, g.shaft_right) = (Vec::new(), Vec::new());
        check(&single(g), &format!("no bore, {thickness}"));
    }
}

/// Between the rim and the fillets the faces of thin spokes run out to nothing.
#[test]
fn small_fillets_and_coarse_meshes_do_not_overlap() {
    for tol in [0.0005, 0.01, 0.1, 1.0] {
        for fillet in [0.01, 0.1, 0.4, 2.0, 8.0] {
            for (count, width) in [(2, 10.0), (3, 4.0), (6, 1.0)] {
                let spokes = Spokes { count, width, fillet, thickness: 4.0, ..Default::default() };
                let label = format!("{count} spokes, fillet {fillet}, tolerance {tol}");
                let m = build_model(&single(gear(48, 12.0, spokes)), Some(tol)).unwrap_or_else(|e| panic!("{label}: {e}"));
                assert_eq!(m.parts[0].mesh.open_edges(), 0, "{label}");
            }
        }
    }
}

/// The triangles beside the spokes have to stay close to the walls of the rim and the middle, however long these are.
#[test]
fn thin_spokes_can_lie_anywhere_in_the_width() {
    let hub = |diameter: f64| Hub { enabled: true, diameter, length: 6.0 };
    let place = |position, offset| Spokes { thickness: 4.0, position, offset, ..Default::default() };
    for (spokes, z) in [
        (place(SpokePosition::Left, 0.0), [0.0, 4.0]),
        (place(SpokePosition::Center, 0.0), [3.0, 7.0]),
        (place(SpokePosition::Right, 0.0), [6.0, 10.0]),
        (place(SpokePosition::Offset, 0.0), [3.0, 7.0]),
        (place(SpokePosition::Offset, 1.5), [4.5, 8.5]),
        (place(SpokePosition::Offset, -2.25), [0.75, 4.75]),
        // as far as possible, and so close to a face that the step could not be made
        (place(SpokePosition::Offset, 3.0), [6.0, 10.0]),
        (place(SpokePosition::Offset, -2.995), [0.0, 4.0]),
    ] {
        for count in [2, 5, 9] {
            for full in [false, true] {
                let label = format!("{:?} {} with {count} spokes, {full}", spokes.position, spokes.offset);
                let mut g = gear(48, 12.0, Spokes { count, ..spokes.clone() });
                if full {
                    (g.hub_left, g.hub_right) = (hub(26.0), hub(22.0));
                    g.chamfer = Chamfer { left: true, right: true, size: 0.4, edges: ChamferEdges::Profile };
                }
                let m = check(&single(g), &label);
                let s = plan(&m.parts[0].plan);
                assert!((s.z[0] - z[0]).abs() + (s.z[1] - z[1]).abs() < 1e-9, "{label}: {:?} instead of {z:?}", s.z);
                assert_eq!(s.recessed, [z[0] > 0.0, z[1] < 10.0], "{label}");
                // the heights at which the solid is as wide as only the spokes make it
                let (middle, mesh) = (0.5 * (s.inner + s.outer), &m.parts[0].mesh);
                let on_spokes = |v: &gear_gen::geom::V3| (v.xy_norm() - middle).abs() < 0.5 * (s.outer - s.inner) - 0.01;
                let (lo, hi) = mesh.triangles().flatten().filter(on_spokes).fold((f64::MAX, f64::MIN), |(lo, hi), v| (lo.min(v.z), hi.max(v.z)));
                assert!((lo - z[0]).abs() < 1e-6 && (hi - z[1]).abs() < 1e-6, "{label}: spokes from {lo} to {hi}");
            }
        }
    }
    // farther than to the face; the largest distance is in the message
    let far = |offset| build(&single(gear(48, 12.0, place(SpokePosition::Offset, offset)))).err();
    for offset in [3.002, -3.002, 50.0] {
        let e = far(offset).unwrap();
        assert!(e.contains("spokes.offset") && e.contains("-3") && e.contains(" 3"), "{e}");
    }
    // without a thickness of their own there is nothing to move
    for position in [SpokePosition::Left, SpokePosition::Right, SpokePosition::Offset] {
        let m = check(&single(gear(48, 12.0, Spokes { position, offset: 7.0, ..Default::default() })), "as thick as the gear");
        assert_eq!(plan(&m.parts[0].plan).z, [0.0, 10.0]);
    }
}

#[test]
fn long_gears_can_have_spokes() {
    for (face_width, thickness) in [(300.0, 0.0), (300.0, 0.05), (300.0, 150.0), (3000.0, 2900.0), (0.1, 0.05)] {
        let mut spec = single(gear(48, 12.0, Spokes { thickness, ..Default::default() }));
        spec.common.face_width = face_width;
        check(&spec, &format!("{thickness} of {face_width} mm"));
    }
}

#[test]
fn every_external_gear_of_a_set_can_have_spokes() {
    for k in [AssemblyKind::Single, AssemblyKind::Pair, AssemblyKind::Internal, AssemblyKind::Planetary, AssemblyKind::RackPinion] {
        for thickness in [0.0, 3.0] {
            let mut spec = example(k);
            let with = gears(&mut spec.assembly).into_iter().map(|g| {
                (g.teeth, g.hub_left.enabled, g.hub_right.enabled) = (g.teeth + 40, false, false);
                g.set_screw.enabled = false;
                g.spokes = Spokes { enabled: true, thickness, ..Default::default() };
            });
            let n = with.count();
            if let Assembly::Internal { ring, .. } = &mut spec.assembly {
                ring.teeth += 60;
            }
            let m = check(&spec, k.key());
            let found = m.parts.iter().filter(|p| SpokePlan::of(&p.plan).unwrap().is_some()).count();
            assert!(found >= n, "{k:?}: spokes in {found} parts");
        }
    }
}

/// Numbers in the message about a range: the smallest and the largest value.
fn limits_in(e: &str) -> [f64; 2] {
    let tail = e.split(" must be ").nth(1).unwrap_or_else(|| panic!("no range in {e}"));
    let numbers: Vec<f64> = tail.split(|c: char| !c.is_ascii_digit() && c != '.').filter_map(|s| s.parse().ok()).collect();
    [numbers[0], numbers[1]]
}

#[test]
fn the_limits_in_the_messages_are_right() {
    type Set = fn(&mut Spokes, f64);
    let fields: [(&str, Set); 5] = [
        ("width", |s, v| s.width = v),
        ("thickness", |s, v| s.thickness = v),
        ("hub_diameter", |s, v| s.hub_diameter = v),
        ("rim_thickness", |s, v| s.rim_thickness = v),
        ("fillet", |s, v| s.fillet = v),
    ];
    let bases = [
        (1.0, gear(30, 5.0, Spokes { count: 3, ..Default::default() })),
        (2.0, gear(48, 12.0, Spokes::default())),
        (2.0, gear(48, 12.0, Spokes { count: 8, width: 3.0, thickness: 4.0, ..Default::default() })),
        (3.0, GearPart { hub_left: Hub { enabled: true, diameter: 40.0, length: 5.0 }, ..gear(60, 20.0, Spokes { count: 4, hub_diameter: 60.0, ..Default::default() }) }),
        (2.0, GearPart { chamfer: Chamfer { left: true, right: false, size: 0.6, edges: ChamferEdges::Profile }, ..gear(48, 12.0, Spokes::default()) }),
    ];
    for (module, base) in bases {
        for (name, set) in fields {
            let try_it = |v: f64| {
                let mut g = base.clone();
                set(&mut g.spokes, v);
                let mut spec = single(g);
                spec.common.module = module;
                build(&spec)
            };
            let too_much = try_it(5000.0).err().unwrap_or_else(|| panic!("{name}: 5000 mm accepted"));
            assert!(too_much.contains(&format!("spokes.{name}")), "{name}: {too_much}");
            let [lo, hi] = limits_in(&too_much);
            for v in [lo, hi] {
                let m = try_it(v).unwrap_or_else(|e| panic!("{name} = {v} should be possible: {e}"));
                assert_eq!(m.parts[0].mesh.open_edges(), 0, "{name} = {v}");
            }
            let mut beyond = vec![hi + 0.002];
            beyond.extend((lo > 0.01).then_some(lo - 0.002));
            for v in beyond {
                assert!(try_it(v).is_err(), "{name} = {v} should be refused, the limits are {lo} and {hi}");
            }
        }
    }
}

#[test]
fn impossible_spokes_are_explained() {
    let e = build(&single(gear(48, 12.0, Spokes { count: 1, ..Default::default() }))).err().unwrap();
    assert!(e.contains("spokes.count"), "{e}");
    let e = build(&single(gear(12, 18.0, Spokes::default()))).err().unwrap();
    assert!(e.contains("no room for spokes"), "{e}");
    let e = build(&single(gear(48, 12.0, Spokes { width: -1.0, ..Default::default() }))).err().unwrap();
    assert!(e.contains("spokes.width"), "{e}");
    // a thin rim is possible, but there is a note about it
    let m = build(&single(gear(48, 12.0, Spokes { rim_thickness: 1.0, ..Default::default() }))).unwrap();
    assert!(m.msg.notes.iter().any(|n| n.contains("rim")), "{:?}", m.msg.notes);
}

#[test]
fn automatic_dimensions_fit_gears_of_all_sizes() {
    let mut built = 0;
    for module in [0.3, 1.0, 2.5, 8.0] {
        for teeth in [18, 25, 40, 90, 200] {
            for count in [2, 3, 5, 8, 24, 100] {
                let rf = module * (0.5 * teeth as f64 - 1.25);
                let mut spec = single(gear(teeth, 0.4 * rf, Spokes { count, ..Default::default() }));
                spec.common.module = module;
                spec.common.face_width = 4.0 * module;
                match gear_gen::calc::plan(&spec).and_then(|p| SpokePlan::of(&p.parts[0])) {
                    Ok(s) => {
                        let s = s.unwrap();
                        built += 1;
                        assert!(s.width > 0.0 && s.fillet > 0.0 && s.inner < s.outer, "{s:?}");
                        // the outlines of the spaces cover an area
                        assert!(s.spaces(0.01).iter().all(|l| l.windows(2).map(|w| w[0].cross(w[1]).z).sum::<f64>().abs() > 0.0));
                    }
                    Err(e) => assert!(e.contains("too many spokes") || e.contains("no room"), "{module} {teeth} {count}: {e}"),
                }
            }
        }
    }
    assert!(built >= 95, "only {built} gears got spokes");
}

#[test]
fn the_report_and_the_parameters_contain_the_spokes() {
    let m = build(&single(gear(48, 12.0, Spokes::default()))).unwrap();
    let json = serde_json::to_value(m.report()).unwrap().to_string();
    assert!(json.contains("\"spokes\"") && json.contains("rim_thickness"), "{json}");
    // files from before still work, and a misspelled field is found
    let old: GearPart = serde_json::from_str(r#"{ "teeth": 30 }"#).unwrap();
    assert_eq!(old.spokes, Spokes::default());
    assert!(serde_json::from_str::<GearPart>(r#"{ "spokes": { "number": 3 } }"#).is_err());
}
