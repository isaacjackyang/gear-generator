//! Very large gears. There is no limit for the number of teeth or the size: the dimensions are
//! always calculated, and a solid is only refused if it does not fit into the memory of the computer.

use gear_gen::agent::{calculate, generate, picture};
use gear_gen::calc::plan;
use gear_gen::model::{build_model, Draft, Format};
use gear_gen::params::*;
use gear_gen::render::View;
use std::f64::consts::PI;
use std::time::{Duration, Instant};

/// Sets with a gear of `z` teeth.
fn sets(z: u32) -> Vec<GearSpec> {
    let gear = |teeth: u32| GearPart { teeth, ..Default::default() };
    let sizing = Sizing::default;
    let ring = || RingPart { teeth: z, ..Default::default() };
    let flexspline = || Flexspline { teeth: z, ..Default::default() };
    // sun + 2 planet = ring
    let (sun, planet) = (z - 2 * (z / 3), z / 3);
    let carrier = Carrier { enabled: true, seat: Seat::Hole, seat_diameter: 5.0, ..Default::default() };
    [
        Assembly::Single { gear: gear(z) },
        Assembly::Pair { sizing: sizing(), pinion: gear(20), gear: gear(z) },
        Assembly::Internal { sizing: sizing(), pinion: gear(20), ring: ring() },
        Assembly::Planetary { sizing: sizing(), sun: gear(sun), planet: gear(planet), planet_count: 3, ring: ring(), carrier },
        Assembly::RackPinion { sizing: sizing(), pinion: gear(z), rack: RackPart { teeth: z, ..Default::default() } },
        Assembly::Worm {
            sizing: sizing(),
            worm: WormPart { pitch_diameter: 20.0, ..Default::default() },
            wheel: WheelPart { teeth: z, ..Default::default() },
        },
        Assembly::Bevel {
            shaft_angle: 90.0,
            profile_shift: 0.0,
            pinion: BevelPart { teeth: 20, ..Default::default() },
            gear: BevelPart { teeth: z, ..Default::default() },
        },
        Assembly::StrainWave {
            profile: Default::default(),
            flexspline: flexspline(),
            circular_spline: Default::default(),
            generator: Default::default(),
            bearing: Default::default(),
        },
        Assembly::StrainWaveLite {
            profile: Default::default(),
            flexspline: flexspline(),
            circular_spline: Default::default(),
            arm: Default::default(),
            bearings: Default::default(),
        },
    ]
    .into_iter()
    .map(|assembly| GearSpec { common: Common { module: 0.5, ..Default::default() }, assembly })
    .collect()
}

/// Spur, helical and herringbone gears. The teeth of strain wave gears are always straight.
fn helices(s: &GearSpec) -> Vec<GearSpec> {
    let wave = matches!(s.assembly.kind(), AssemblyKind::StrainWave | AssemblyKind::StrainWaveLite);
    let all = [(0.0, false), (20.0, false), (30.0, true)].into_iter().take(if wave { 1 } else { 3 });
    all.map(|(helix_angle, herringbone)| {
        let mut s = s.clone();
        (s.common.helix_angle, s.common.herringbone) = (helix_angle, herringbone);
        s
    })
    .collect()
}

#[test]
fn a_hundred_million_teeth_can_be_calculated() {
    for set in sets(99_999_999) {
        for spec in helices(&set) {
            let label = format!("{} {}", spec.assembly.kind().key(), spec.common.helix_angle);
            let start = Instant::now();
            let draft = Draft::new(&spec, None).unwrap_or_else(|e| panic!("{label}: {e}"));
            // about a second, or some more while other tests keep the computer busy
            assert!(start.elapsed() < Duration::from_secs(20), "{label}: {:?}", start.elapsed());
            let p = draft.plan.parts.iter().find(|p| p.gear.z == 99_999_999).unwrap();
            // worm sets and strain wave gears do not use the helix angle
            let kind = spec.assembly.kind();
            let wave = matches!(kind, AssemblyKind::StrainWave | AssemblyKind::StrainWaveLite);
            let inclined = kind != AssemblyKind::Worm && !wave;
            let d = 99_999_999.0 * 0.5 / if inclined { spec.common.helix_angle.to_radians().cos() } else { 1.0 };
            if !p.gear.is_rack() {
                assert!((2.0 * p.gear.r - d).abs() < 1e-7, "{label}: {}", 2.0 * p.gear.r);
                // teeth of the usual height; those of a ring are a bit shorter
                let height = p.gear.bevel().map_or((p.gear.ra - p.gear.rf).abs(), |b| b.tip - b.root);
                let usual = if wave { 0.8 } else { 1.125 };
                assert!((height - usual).abs() < if p.gear.internal { 0.05 } else { 1e-6 }, "{label}: {height}");
            }
            // every tooth has at least six faces of some hundred bytes
            assert!(draft.cost.faces > 5.9e8 && draft.cost.memory > 1e12 && draft.cost.step > 1e11, "{label}: {:?}", draft.cost);
            assert!(draft.cost.is_large() && !draft.cost.can_be_shown());
            let e = draft.build().err().unwrap();
            assert!(e.contains("這台電腦無法產生實體") && e.contains("TB of memory"), "{label}: {e}");
        }
    }
}

#[test]
fn agents_get_the_dimensions_of_gears_that_cannot_be_built() {
    let spec = &sets(99_999_999)[0];
    let r = calculate(spec, None).unwrap();
    let part = &r["report"]["parts"][0];
    assert_eq!((part["teeth"].as_u64(), part["pitch_diameter"].as_f64()), (Some(99_999_999), Some(49_999_999.5)));
    assert_eq!(part["tip_diameter"].as_f64(), Some(50_000_000.5));
    // nothing was built
    assert!(part.get("volume_mm3").is_none() && part.get("faces").is_none());
    assert!(r["report"]["notes"].to_string().contains("程式本身不限制齒數與大小"), "{r}");
    let file = std::env::temp_dir().join("gear-gen-too-large.step");
    let e = generate(spec, &file, None, false, false, None).unwrap_err();
    assert!(e.contains("尺寸已算好"), "{e}");
    assert!(!file.exists());
    let e = picture(spec, View::Iso, (64, 48), None).unwrap_err();
    assert!(e.contains("too large for a picture"), "{e}");
}

#[test]
fn gears_approach_a_rack_the_more_teeth_they_have() {
    let contact = |s: &GearSpec| plan(s).unwrap().meshes[0].transverse_contact_ratio;
    let pair = |teeth: u32| {
        let mut s = sets(teeth).swap_remove(1);
        s.common.module = 2.0;
        s
    };
    let mut rack = sets(100).swap_remove(4);
    rack.common.module = 2.0;
    let Assembly::RackPinion { pinion, .. } = &mut rack.assembly else { unreachable!() };
    pinion.teeth = 20;
    let limit = contact(&rack);
    let mut last = f64::MAX;
    for exponent in 2..=9 {
        let z = 10u32.pow(exponent);
        let difference = (contact(&pair(z)) - limit).abs();
        // the error shrinks with the number of teeth, down to the accuracy of the numbers
        assert!(difference < (0.2 * last).max(1e-6), "z = {z}: {difference} after {last}");
        last = difference;
        for spec in sets(z).iter().flat_map(helices) {
            Draft::new(&spec, None).unwrap_or_else(|e| panic!("z = {z}, {}: {e}", spec.assembly.kind().key()));
        }
    }
}

#[test]
fn center_distances_of_kilometers() {
    for (a, module) in [(1e6, 0.5), (1e7, 0.5), (1e8, 3.0), (1.5e8, 0.5)] {
        for kind in AssemblyKind::ALL.into_iter().filter(|kind| example(*kind).assembly.sizing().is_some()) {
            let mut spec = example(kind);
            spec.common.module = module;
            let sizing = spec.assembly.sizing_mut().unwrap();
            // a worm stays small, whatever the size of its wheel
            let ratio = if kind == AssemblyKind::Worm { (2.0 * a / module).round() - 12.0 } else { 4.0 };
            (sizing.mode, sizing.center_distance, sizing.ratio) = (SizingMode::CenterDistance, a + 0.123, ratio);
            if kind == AssemblyKind::Worm {
                spec.common.face_width = 5.0 * module;
            }
            for spec in helices(&spec) {
                let p = plan(&spec).unwrap_or_else(|e| panic!("{kind:?} {a} {module}: {e}"));
                let found = p.meshes[0].center_distance;
                assert!((found - a - 0.123).abs() < 1e-6, "{kind:?} {a} {module}: {found}");
            }
        }
    }
}

/// Gears of all kinds with everything that has an influence on their size.
fn varied() -> Vec<(String, GearSpec)> {
    let chamfers = [None, Some(ChamferEdges::Tip), Some(ChamferEdges::Profile)];
    let mut out = Vec::new();
    for (k, kind) in AssemblyKind::ALL.into_iter().enumerate() {
        for (i, chamfer) in chamfers.into_iter().enumerate() {
            for (j, mut s) in helices(&example(kind)).into_iter().enumerate() {
                let chamfer = Chamfer { left: chamfer.is_some(), right: j == 1, size: 0.3, edges: chamfer.unwrap_or_default() };
                s.common.face_width = [6.0, 14.0, 20.0][(i + j + k) % 3];
                match &mut s.assembly {
                    Assembly::Single { gear } => {
                        gear.chamfer = chamfer;
                        gear.teeth = 131;
                        gear.shaft_right = vec![ShaftStep { diameter: 30.0, length: 4.0 }, ShaftStep::default()];
                        gear.bore.size = 5.0;
                        let position = [SpokePosition::Center, SpokePosition::Left, SpokePosition::Offset][j];
                        gear.spokes = Spokes { enabled: i > 0, count: 3 + j as u32, thickness: [0.0, 0.0, 3.0][i], position, offset: 1.0, ..Default::default() };
                    }
                    Assembly::Pair { pinion, gear, .. } => (pinion.chamfer, gear.teeth) = (chamfer, 97),
                    Assembly::Internal { ring, .. } => (ring.chamfer, ring.teeth) = (chamfer, 90),
                    Assembly::Planetary { sun, planet, carrier, .. } => {
                        (sun.teeth, planet.teeth, planet.chamfer) = (45, 60, chamfer);
                        carrier.enabled = i > 0;
                        carrier.seat = if j == 0 { Seat::Hole } else { Seat::Pin };
                    }
                    Assembly::RackPinion { rack, .. } => {
                        (rack.chamfer, rack.teeth) = (chamfer, 150);
                        rack.left = RackSide { shape: SideShape::Shoulder, ..Default::default() };
                    }
                    Assembly::Worm { worm, wheel, .. } => {
                        if chamfer.edges == ChamferEdges::Profile {
                            wheel.form = WheelForm::Cylindrical;
                        } else {
                            worm.chamfer = chamfer.clone();
                        }
                        (wheel.chamfer, wheel.teeth) = (chamfer, 40);
                        (worm.starts, worm.length) = ([1, 2, 4][j], [0.0, 150.0, 20.0][i]);
                        // a wider wheel has hardly any teeth at its ends
                        s.common.face_width = s.common.face_width.min(16.0);
                        worm.bore = Bore { enabled: true, size: 5.0, depth: f64::min([0.0, 30.0, 180.0][j], 0.9 * worm.length), ..Default::default() };
                    }
                    Assembly::Bevel { shaft_angle, pinion, gear, .. } => {
                        (*shaft_angle, gear.teeth) = ([90.0, 60.0, 100.0][i], 71);
                        pinion.shaft_left = vec![ShaftStep { diameter: 15.0, length: 4.0 }, ShaftStep::default()];
                        pinion.bore.size = 5.0;
                    }
                    Assembly::RollerCam { cam, disc, rollers, .. } => {
                        (cam.starts, rollers.count) = ([1, 2, 1][j], [24, 48, 26][i]);
                        (rollers.circle_diameter, disc.bolts.enabled) = ([140.0, 260.0, 150.0][i], i > 0);
                    }
                    Assembly::StrainWave { flexspline, .. } | Assembly::StrainWaveLite { flexspline, .. } => {
                        flexspline.teeth = [80, 101, 240][j];
                        flexspline.bottom = [FlexBottom::Cup, FlexBottom::Hat, FlexBottom::None][i];
                    }
                }
                out.push((format!("{} {i} {j}", kind.key()), s));
            }
        }
    }
    // a long gear whose teeth wind around it several times
    let mut long = example(AssemblyKind::Single);
    (long.common.face_width, long.common.helix_angle) = (400.0, 45.0);
    out.push(("long".into(), long.clone()));
    let Assembly::Single { gear } = &mut long.assembly else { unreachable!() };
    (gear.teeth, gear.spokes) = (40, Spokes { enabled: true, thickness: 0.02, ..Default::default() });
    out.push(("long with thin spokes".into(), long));
    // racks that are so wide that most of their oblique teeth end at the ends of the bar
    for (i, (teeth, width, herringbone, edges)) in
        [(16, 1500.0, false, ChamferEdges::Profile), (60, 1100.0, true, ChamferEdges::Tip), (3, 900.0, false, ChamferEdges::Tip)].into_iter().enumerate()
    {
        let mut wide = example(AssemblyKind::RackPinion);
        (wide.common.helix_angle, wide.common.herringbone) = (20.0, herringbone);
        let Assembly::RackPinion { rack, .. } = &mut wide.assembly else { unreachable!() };
        (rack.teeth, rack.face_width) = (teeth, width);
        rack.chamfer = Chamfer { left: true, right: i > 0, size: 0.3, edges };
        rack.left = RackSide { shape: SideShape::Recess, height: 3.0, depth: 2.0 };
        out.push((format!("wide rack {i}"), wide));
    }
    out
}

#[test]
fn the_estimated_size_is_right() {
    let dir = std::env::temp_dir().join("gear-gen-cost-test");
    for (label, spec) in varied() {
        let draft = Draft::new(&spec, None).unwrap();
        let cost = draft.cost;
        let m = draft.build().unwrap_or_else(|e| panic!("{label}: {e}"));
        // identical planets have one solid
        let mut solids: Vec<_> = Vec::new();
        for p in m.pieces() {
            if !solids.iter().any(|s| std::sync::Arc::ptr_eq(s, p.solid)) {
                solids.push(p.solid.clone());
            }
        }
        let faces: usize = solids.iter().map(|s| s.faces.len()).sum();
        let triangles: usize = m.pieces().iter().map(|p| p.mesh.triangle_count()).sum();
        let size = |format: Format| {
            let file = m.export(&dir.join(format!("part.{}", format.ext())), format, false).unwrap().remove(0);
            std::fs::metadata(file).unwrap().len() as f64
        };
        let near = |what: &str, estimate: f64, real: f64, less: f64, more: f64| {
            let q = estimate / real;
            assert!(q > 1.0 - less && q < 1.0 + more, "{label}: {what} {estimate} instead of {real}");
        };
        near("faces", cost.faces, faces as f64, 0.02, 0.02);
        near("triangles", cost.triangles, triangles as f64, 0.05, 0.15);
        near("STEP", cost.step, size(Format::Step), 0.1, 0.1);
        near("STL", cost.stl(), size(Format::Stl), 0.05, 0.15);
    }
    let _ = std::fs::remove_dir_all(&dir);
}

#[test]
fn gears_with_thousands_of_teeth_are_closed() {
    for (i, set) in sets(1500).iter().enumerate() {
        let all = helices(set);
        let spec = &all[i % all.len()];
        let m = build_model(spec, None).unwrap_or_else(|e| panic!("{i}: {e}"));
        for p in &m.parts {
            let (g, open) = (&p.plan.gear, p.mesh.open_edges());
            assert_eq!(open, 0, "{i} {}", p.plan.name);
            // the area of a gear with many teeth is that of its pitch circle, except for a bit at the roots
            if g.z > 400 && !g.internal && !g.is_rack() && g.throat().is_none() && g.bevel().is_none() && g.flex().is_none() {
                let v = p.mesh.volume() / (PI * g.r * g.r * g.face_width);
                assert!((v - 1.0).abs() < 1.5 / g.z as f64, "{i} {}: {v}", p.plan.name);
            }
        }
        if let Some(c) = &m.carrier {
            assert_eq!(c.mesh.open_edges(), 0);
        }
    }
}

/// Small holes far away from the axis are still holes.
#[test]
fn small_holes_in_gigantic_bodies() {
    for exponent in 8..=12 {
        for module in [0.5, 1.7] {
            let mut spec = example(AssemblyKind::StrainWave);
            spec.common.module = module;
            let Assembly::StrainWave { circular_spline, bearing, .. } = &mut spec.assembly else { unreachable!() };
            (circular_spline.outer_diameter, bearing.mode) = (10f64.powi(exponent), FlexBearingMode::None);
            let m = build_model(&spec, None).unwrap_or_else(|e| panic!("{module} 1e{exponent}: {e}"));
            assert!(m.parts.iter().all(|p| p.mesh.open_edges() == 0), "{module} 1e{exponent}");
        }
    }
}

/// The estimate must not build all the teeth that cross the ends of a wide rack.
#[test]
fn a_rack_of_any_width_can_be_calculated() {
    for (helix, herringbone) in [(20.0, false), (59.0, true), (0.001, false)] {
        let mut last = 0.0;
        for width in [1e3, 1e5, 1e7, 1e9, 1e12] {
            let mut spec = example(AssemblyKind::RackPinion);
            (spec.common.helix_angle, spec.common.herringbone) = (helix, herringbone);
            let Assembly::RackPinion { rack, .. } = &mut spec.assembly else { unreachable!() };
            rack.face_width = width;
            let start = std::time::Instant::now();
            let cost = Draft::new(&spec, None).unwrap().cost;
            assert!(start.elapsed().as_secs_f64() < 10.0, "{helix} {width}: {:?}", start.elapsed());
            assert!(cost.faces >= last, "{helix} {width}: {} after {last} faces", cost.faces);
            last = cost.faces;
        }
        // every axial pitch adds a tooth with six faces, also in each half of double helical teeth
        let teeth = 1e12 * f64::to_radians(helix).sin() / (2.0 * std::f64::consts::PI);
        assert!((last / (6.0 * teeth) - 1.0).abs() < 0.01, "{helix}: {last} faces, {teeth} teeth");
    }
}
