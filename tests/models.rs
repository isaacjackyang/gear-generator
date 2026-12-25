//! Builds many gear configurations and checks that every solid is closed,
//! outward oriented and watertight, and that STEP/STL export works.

use gear_gen::calc::{Features, GearGeom, Kind};
use gear_gen::carrier::CarrierPlan;
use gear_gen::clash::mesh_overlap;
use gear_gen::geom::V3;
use gear_gen::model::{build_model, Format, Part};
use gear_gen::oval::{Corner, Way};
use gear_gen::params::*;
use gear_gen::profile::{chamfer_outline, profile, tooth_line, Profile};
use gear_gen::rack::Bar;
use gear_gen::roller_cam::Cam;
use gear_gen::spokes::SpokePlan;
use gear_gen::strain_wave::{unbent, Arm, BearingPart, Cup};
use std::f64::consts::PI;

fn check(spec: &GearSpec, label: &str) -> gear_gen::model::Model {
    let m = build_model(spec, None).unwrap_or_else(|e| panic!("{label}: {e}"));
    for p in &m.parts {
        let open = p.mesh.open_edges();
        let vol = p.mesh.volume();
        assert_eq!(open, 0, "{label}/{}: {open} open mesh edges", p.plan.name);
        assert!(vol > 0.0, "{label}/{}: volume {vol}", p.plan.name);
        // volume sanity against an annulus estimate
        let (g, b) = (&p.plan.gear, p.plan.gear.face_width);
        let approx = match &p.plan.features {
            Features::External { .. } if g.bevel().is_some() => bevel_volume(g),
            Features::Ring { outer_radius, .. } => PI * (outer_radius * outer_radius - g.r * g.r) * b,
            Features::Cup(_) => expected_volume(p),
            Features::External { .. } => PI * g.r * g.r * b,
            Features::Rack(bar) => (steps_area(bar) - bar.back * b) * bar.length,
        };
        assert!(vol > 0.5 * approx && vol < 2.0 * approx, "{label}/{}: volume {vol} vs ~{approx}", p.plan.name);
    }
    m
}

/// A bevel gear without bores and hubs. Between the large and the small end of its teeth it is the
/// difference of two similar cones, which flat faces close.
fn bevel_volume(g: &GearGeom) -> f64 {
    let b = g.bevel().unwrap();
    let line = tooth_line(g, 1e-4 * g.mn).unwrap();
    let area = g.z as f64 * line.windows(2).map(|w| 0.5 * w[0].cross(w[1]).z).sum::<f64>();
    let cone = b.distance * area * (1.0 - b.toe.powi(3)) / (3.0 * b.pitch.cos());
    cone - PI * b.pitch.tan() / 3.0 * (b.flat[0].powi(3) - b.flat[1].powi(3))
}

/// What shoulders add to the cross-section of a rack and recesses take away.
fn steps_area(bar: &Bar) -> f64 {
    bar.sides.iter().flatten().map(|s| s.height * s.out).sum()
}

/// Everything but worm and bevel sets, which have tests of their own.
const PARALLEL: [AssemblyKind; 5] =
    [AssemblyKind::Single, AssemblyKind::Pair, AssemblyKind::Internal, AssemblyKind::Planetary, AssemblyKind::RackPinion];

fn with_common(mut s: GearSpec, f: impl Fn(&mut Common)) -> GearSpec {
    f(&mut s.common);
    s
}

#[test]
fn examples_build() {
    for k in AssemblyKind::ALL {
        let s = example(k);
        check(&s, k.key());
        check(&with_common(s.clone(), |c| c.helix_angle = 20.0), &format!("{}-helical", k.key()));
        check(
            &with_common(s.clone(), |c| {
                c.helix_angle = 25.0;
                c.herringbone = true;
                c.helix_hand = Hand::Left;
            }),
            &format!("{}-herringbone", k.key()),
        );
    }
}

#[test]
fn bores_hubs_screws() {
    for shape in [BoreShape::Round, BoreShape::Square, BoreShape::Hex] {
        for side in [HubSide::Left, HubSide::Right, HubSide::Both] {
            for count in [1, 2] {
                for helix in [0.0, 15.0] {
                    let gear = GearPart {
                        teeth: 30,
                        profile_shift: 0.0,
                        face_width: 0.0,
                        bore: Bore { enabled: true, shape, size: 10.0, ..Default::default() },
                        hub_left: Hub { enabled: true, diameter: 30.0, length: 10.0 },
                        hub_right: Hub { enabled: true, diameter: 26.0, length: 8.0 },
                        set_screw: SetScrew { enabled: true, diameter: 3.0, side, count, spacing: 90.0 },
                        chamfer: chamfer(count as usize, 0.5, ChamferEdges::Profile),
                        ..Default::default()
                    };
                    let mut s = GearSpec::default();
                    s.common.helix_angle = helix;
                    s.assembly = Assembly::Single { gear };
                    check(&s, &format!("{shape:?}-{side:?}-{count}-{helix}"));
                }
            }
        }
    }
}

fn gear_parts(a: &mut Assembly) -> Vec<&mut GearPart> {
    match a {
        Assembly::Single { gear } => vec![gear],
        Assembly::Pair { pinion, gear, .. } => vec![pinion, gear],
        Assembly::Internal { pinion, .. } | Assembly::RackPinion { pinion, .. } => vec![pinion],
        Assembly::Planetary { sun, planet, .. } => vec![sun, planet],
        Assembly::Worm { .. } | Assembly::Bevel { .. } | Assembly::RollerCam { .. } => vec![],
        Assembly::StrainWave { .. } | Assembly::StrainWaveLite { .. } => vec![],
    }
}

/// Distance from the axis, for a rack the height above its pitch line.
fn radius(g: &GearGeom, v: V3) -> f64 {
    if g.is_rack() { v.y } else { v.xy_norm() }
}

/// The same chamfer for all gears of a set.
fn with_chamfer(mut s: GearSpec, chamfer: Chamfer) -> GearSpec {
    if let Assembly::Internal { ring, .. } | Assembly::Planetary { ring, .. } = &mut s.assembly {
        ring.chamfer = chamfer.clone();
    }
    if let Assembly::RackPinion { rack, .. } = &mut s.assembly {
        rack.chamfer = chamfer.clone();
    }
    for g in gear_parts(&mut s.assembly) {
        g.chamfer = chamfer.clone();
    }
    s
}

/// The four ways to cut the end faces: none, left, right, both.
fn chamfer(sides: usize, size: f64, edges: ChamferEdges) -> Chamfer {
    Chamfer { left: sides & 1 > 0, right: sides & 2 > 0, size, edges }
}

#[test]
fn chamfers_cut_the_chosen_end_faces() {
    let size = 0.6;
    for k in PARALLEL {
        for (beta, herringbone) in [(0.0, false), (20.0, false), (30.0, true)] {
            for edges in [ChamferEdges::Tip, ChamferEdges::Profile] {
                for sides in 0..4 {
                    let s = with_common(example(k), |c| (c.helix_angle, c.herringbone) = (beta, herringbone));
                    let label = format!("{} beta={beta} {edges:?} sides={sides}", k.key());
                    let m = check(&with_chamfer(s, chamfer(sides, size, edges)), &label);
                    for p in &m.parts {
                        let g = &p.plan.gear;
                        for (side, z) in [0.0, g.face_width].into_iter().enumerate() {
                            // the tips on the end face
                            let radii = p.mesh.triangles().flatten().filter(|v| v.z == z).map(|v| radius(g, v));
                            let c = if sides & (1 << side) > 0 { size } else { 0.0 };
                            let (found, expected) = if g.internal {
                                (radii.fold(f64::MAX, f64::min), g.ra + c)
                            } else {
                                (radii.fold(f64::MIN, f64::max), g.ra - c)
                            };
                            assert!((found - expected).abs() < 1e-3, "{label} {} side {side}: {found} instead of {expected}", p.plan.name);
                        }
                        // the teeth keep their size between the chamfers
                        let radii = p.mesh.triangles().flatten().map(|v| radius(g, v));
                        let tip = if g.internal { radii.fold(f64::MAX, f64::min) } else { radii.fold(f64::MIN, f64::max) };
                        assert!((tip - g.ra).abs() < 1e-3, "{label}");
                    }
                }
            }
        }
    }
}

#[test]
fn chamfers_remove_the_right_volume() {
    for k in [AssemblyKind::Single, AssemblyKind::Internal, AssemblyKind::RackPinion] {
        for (beta, herringbone) in [(0.0, false), (25.0, false), (30.0, true)] {
            for edges in [ChamferEdges::Tip, ChamferEdges::Profile] {
                let volumes = |c: Chamfer| -> Vec<(f64, f64)> {
                    // thin gears, whose volume does not hide the chamfers
                    let s = with_common(example(k), |c| (c.helix_angle, c.herringbone, c.face_width) = (beta, herringbone, 4.0));
                    let m = build_model(&with_chamfer(s, c), Some(0.0005)).unwrap();
                    m.parts.iter().map(|p| (p.mesh.volume(), chamfer_volume(p))).collect()
                };
                let plain = volumes(Chamfer::default());
                for sides in 1..4 {
                    for (a, b) in plain.iter().zip(volumes(chamfer(sides, 0.5, edges))) {
                        let removed = a.0 - b.0;
                        assert!((removed / b.1 - 1.0).abs() < 0.02, "{} beta={beta} {edges:?} sides={sides}: {removed} instead of {}", k.key(), b.1);
                    }
                }
            }
        }
    }
}

/// Example of a rack and pinion with changes.
fn rack_pinion(f: impl Fn(&mut Common, &mut GearPart, &mut RackPart)) -> GearSpec {
    let mut s = example(AssemblyKind::RackPinion);
    let Assembly::RackPinion { pinion, rack, .. } = &mut s.assembly else { unreachable!() };
    f(&mut s.common, pinion, rack);
    s
}

#[test]
fn racks_have_the_right_shape() {
    let step = |shape, height, depth| RackSide { shape, height, depth };
    let sides = [
        (step(SideShape::None, 0.0, 0.0), step(SideShape::None, -1.0, f64::NAN), [0.0, 0.0]),
        (step(SideShape::Shoulder, 4.0, 5.0), step(SideShape::None, 0.0, 0.0), [5.0, 0.0]),
        (step(SideShape::None, 0.0, 0.0), step(SideShape::Recess, 2.5, 3.0), [0.0, -3.0]),
        (step(SideShape::Recess, 6.0, 2.0), step(SideShape::Shoulder, 3.0, 7.5), [-2.0, 7.5]),
        (step(SideShape::Shoulder, 1.0, 1.0), step(SideShape::Shoulder, 8.0, 20.0), [1.0, 20.0]),
        (step(SideShape::Recess, 1.0, 4.0), step(SideShape::Recess, 8.0, 4.5), [-4.0, -4.5]),
    ];
    for (beta, herringbone) in [(0.0, false), (17.0, false), (35.0, true)] {
        for (i, (left, right, out)) in sides.iter().enumerate() {
            for (teeth, length) in [(9, 0.0), (1, 0.0), (0, 61.8)] {
                let s = rack_pinion(|c, _, r| {
                    (c.helix_angle, c.herringbone) = (beta, herringbone);
                    (r.teeth, r.length, r.height) = (teeth, length, 15.0);
                    (r.left, r.right) = (left.clone(), right.clone());
                    r.chamfer = chamfer(i % 4, 0.4, if i % 2 == 0 { ChamferEdges::Tip } else { ChamferEdges::Profile });
                });
                let label = format!("beta={beta} sides {i} teeth={teeth} length={length}");
                let m = check(&s, &label);
                let p = &m.parts[1];
                let pitch = PI * p.plan.gear.mt;
                let (lo, hi) = p.mesh.bbox();
                let length = if length > 0.0 { length } else { teeth as f64 * pitch };
                let near = |a: f64, b: f64| assert!((a - b).abs() < 1e-9, "{label}: {a} instead of {b}");
                near(hi.x - lo.x, length);
                near(hi.x, -lo.x);
                assert!(p.plan.gear.offset.abs() < 0.6, "{label}: {}", p.plan.gear.offset);
                // the tips of the teeth, the back
                near(hi.y, 2.0);
                near(lo.y, 2.0 - 15.0);
                near(lo.z, -f64::max(out[0], 0.0));
                near(hi.z, 10.0 + f64::max(out[1], 0.0));
                // width of the back
                let back = || p.mesh.triangles().flatten().filter(|v| v.y == lo.y).map(|v| v.z);
                near(back().fold(f64::MAX, f64::min), -out[0]);
                near(back().fold(f64::MIN, f64::max), 10.0 + out[1]);
                // the upper part always has the full thickness
                let above = |z: f64| p.mesh.triangles().flatten().filter(|v| v.z == z).map(|v| v.y).fold(f64::MAX, f64::min);
                near(above(0.0), lo.y + if out[0] == 0.0 { 0.0 } else { left.height });
                near(above(10.0), lo.y + if out[1] == 0.0 { 0.0 } else { right.height });
                let (v, e) = (p.mesh.volume(), expected_volume(p));
                assert!((v / e - 1.0).abs() < 2e-3, "{label}: volume {v} instead of {e}");
            }
        }
    }
}

#[test]
fn racks_run_with_their_pinion() {
    for (beta, herringbone) in [(0.0, false), (12.0, false), (30.0, true)] {
        for hand in [Hand::Right, Hand::Left] {
            for (z, x, teeth, widths) in [(20, 0.0, 16, [0.0, 0.0]), (17, 0.3, 11, [14.0, 0.0]), (31, -0.25, 24, [0.0, 23.0]), (12, 0.45, 1, [8.0, 5.0])] {
                for backlash in [0.0, 0.1] {
                    let s = rack_pinion(|c, p, r| {
                        (c.helix_angle, c.herringbone, c.helix_hand, c.backlash) = (beta, herringbone, hand, backlash);
                        (p.teeth, p.profile_shift, p.face_width, p.hub_left.enabled) = (z, x, widths[0], false);
                        (r.teeth, r.face_width) = (teeth, widths[1]);
                    });
                    let label = format!("beta={beta} {hand:?} z={z} x={x} rack {teeth}");
                    let m = check(&s, &label);
                    assert!(m.msg.warnings.is_empty(), "{label}: {:?}", m.msg.warnings);
                    let mesh = &m.plan.meshes[0];
                    let (g, mt) = (&m.plan.parts[0].gear, 2.0 / beta.to_radians().cos());
                    assert!((mesh.center_distance - (mt * z as f64 / 2.0 + 2.0 * x)).abs() < 1e-9, "{label}");
                    assert!((m.plan.ratio.as_ref().unwrap().1 - PI * mt * z as f64).abs() < 1e-9, "{label}");
                    assert!(mesh.interference.unwrap() < 1e-3, "{label}: {mesh:?}");
                    // the rack lies below the pinion, its teeth reach as far as expected
                    let rack = &m.plan.parts[1];
                    assert!((rack.place.x + mesh.center_distance).abs() < 1e-9 && rack.place.y.abs() <= 0.5 * PI * mt + 1e-9, "{label}");
                    // half a pitch further the teeth meet teeth
                    let mut moved = rack.clone();
                    moved.place.y += 0.5 * PI * mt;
                    let overlap = mesh_overlap(&m.plan.parts[0], &moved).unwrap();
                    assert!(overlap > 0.8 && overlap < g.ra - g.rf, "{label}: {overlap}");
                }
            }
        }
    }
}

#[test]
fn rack_limits_are_explained() {
    let error = |f: &dyn Fn(&mut RackPart)| build_model(&rack_pinion(|_, _, r| f(r)), None).err();
    let limit = |e: String, name: &str, last: bool| -> f64 {
        let range = e.split(&format!("{name} must be ")).nth(1).unwrap_or_else(|| panic!("{e}")).trim_end_matches(')');
        range.trim_start_matches("at least ").split(" to ").nth(last as usize).unwrap().parse().unwrap()
    };
    // the announced limits are possible, a bit more is not
    let min = limit(error(&|r| r.height = 3.0).unwrap(), "rack.height", false);
    assert!(min > 4.5 && min < 6.0);
    assert_eq!(error(&|r| r.height = min), None);
    assert!(error(&|r| r.height = min - 0.002).is_some());
    for shape in [SideShape::Shoulder, SideShape::Recess] {
        for left in [true, false] {
            let with = |height: f64, depth: f64| {
                move |r: &mut RackPart| {
                    r.height = 14.5;
                    *(if left { &mut r.left } else { &mut r.right }) = RackSide { shape, height, depth };
                }
            };
            let name = if left { "rack.left" } else { "rack.right" };
            let max = limit(error(&with(12.0, 2.0)).unwrap(), &format!("{name}.height"), true);
            assert!(max > 9.0 && max < 10.0, "{max}");
            assert_eq!(error(&with(max, 2.0)), None);
            assert!(error(&with(max + 0.002, 2.0)).is_some());
            for bad in [0.0, -1.0, f64::NAN] {
                assert!(error(&with(bad, 2.0)).unwrap().contains(&format!("{name}.height must be")));
                assert!(error(&with(2.0, bad)).unwrap().contains(&format!("{name}.depth must be")));
            }
            if shape == SideShape::Recess {
                assert!(error(&with(2.0, 9.9)).unwrap().contains("at most 9.8 mm together"));
                assert_eq!(error(&with(2.0, 9.8)), None);
            } else {
                assert_eq!(error(&with(2.0, 50.0)), None);
            }
            // no room at all
            let low = |r: &mut RackPart| {
                with(1.0, 1.0)(r);
                r.height = min;
                r.chamfer = chamfer(3, 1.0, ChamferEdges::Profile);
            };
            assert!(error(&low).unwrap().contains("rack.height"));
        }
    }
    // a thin rack without recesses is possible
    assert_eq!(build_model(&rack_pinion(|c, p, _| (c.face_width, p.hub_left.enabled) = (0.15, false)), None).err(), None);
    assert!(error(&|r| r.teeth = 0).unwrap().contains("rack.teeth must be at least 1"));
    assert!(error(&|r| r.length = 5.0).unwrap().contains("rack.length must be at least 6.284"));
    assert!(error(&|r| r.length = f64::NAN).unwrap().contains("rack.length"));
    assert!(error(&|r| r.face_width = -2.0).unwrap().contains("face_width must be"));
    // the number of teeth is not used together with a length: complete teeth are counted
    for (length, teeth) in [(6.284, 1), (40.0, 6), (62.0, 9), (62.9, 10), (120.0, 19)] {
        let m = check(&rack_pinion(|_, _, r| (r.teeth, r.length) = (0, length)), "length");
        assert_eq!(m.parts[1].plan.gear.z, teeth, "{length}");
    }
    // chamfers
    for edges in [ChamferEdges::Tip, ChamferEdges::Profile] {
        let max = limit(error(&|r| r.chamfer = chamfer(3, 9.0, edges)).unwrap(), "chamfer.size", true);
        assert!(max > 0.8 && max < 4.0, "{edges:?} {max}");
        assert_eq!(error(&|r| r.chamfer = chamfer(3, max, edges)), None);
        assert!(error(&|r| r.chamfer = chamfer(3, max + 0.002, edges)).is_some());
    }
    // teeth that would be pointed get a lower tip
    let pointed = rack_pinion(|c, _, _| (c.pressure_angle, c.backlash) = (30.0, 1.6));
    let m = check(&pointed, "pointed");
    assert!(m.msg.notes.iter().any(|n| n.starts_with("齒條") && n.contains("pointed tip truncated")), "{:?}", m.msg.notes);
}

#[test]
fn center_distance_mode_shifts_the_pinion_of_a_rack() {
    let k = AssemblyKind::RackPinion;
    for beta in [0.0, 22.0] {
        let helical = |s: GearSpec| with_common(s, |c| c.helix_angle = beta);
        let given = |a: f64| helical(by_distance_with_teeth(k, a, (20, 0)));
        let (lo, hi) = gear_gen::sizing::reachable(&given(0.0)).unwrap();
        assert!(hi - lo > 1.5, "{lo} to {hi}");
        for a in [lo, 0.5 * (lo + hi), hi] {
            let m = check(&given(a), "rack");
            let g = &m.plan.parts[0].gear;
            assert!((m.plan.meshes[0].center_distance - a).abs() < 1e-9 && (g.r + g.x * g.mn - a).abs() < 1e-9 && g.z == 20);
            assert!(m.msg.warnings.is_empty(), "a={a}: {:?}", m.msg.warnings);
            assert!(m.plan.meshes[0].interference.unwrap() < 1e-3);
        }
        let e = build_model(&given(2.0 * hi), None).err().unwrap();
        assert!(e.contains(&format!("{lo:.2} to {hi:.2} mm")) && e.contains("齒數 20 做不到"), "{e}");
    }
    // free number of teeth: small profile shifts for every distance
    for i in 0..60 {
        let a = 13.0 + 0.731 * i as f64;
        let plan = gear_gen::calc::plan(&by_distance(k, a, 0.0)).unwrap_or_else(|e| panic!("a={a}: {e}"));
        let g = &plan.parts[0].gear;
        assert!((plan.meshes[0].center_distance - a).abs() < 1e-9 && g.x.abs() < 0.51, "a={a}: z={} x={}", g.z, g.x);
        assert!(plan.msg.warnings.is_empty(), "a={a} {:?}", plan.msg.warnings);
    }
}

#[test]
fn chamfers_that_do_not_fit_are_explained() {
    let error = |change: &dyn Fn(&mut GearSpec), c: Chamfer| {
        let mut s = example(AssemblyKind::Single);
        change(&mut s);
        build_model(&with_chamfer(s, c), None).err()
    };
    let with_teeth = |teeth: u32, x: f64| {
        move |s: &mut GearSpec| {
            for g in gear_parts(&mut s.assembly) {
                (g.teeth, g.profile_shift, g.hub_left.enabled, g.set_screw.enabled, g.bore.enabled) = (teeth, x, false, false, false);
            }
        }
    };
    for edges in [ChamferEdges::Tip, ChamferEdges::Profile] {
        for size in [0.0, -1.0, f64::NAN, 5.0] {
            let e = error(&|_| {}, chamfer(1, size, edges)).unwrap();
            // the announced limit is possible, a bit more is not
            let max: f64 = e.split("chamfer.size must be 0.01 to ").nth(1).unwrap_or_else(|| panic!("{e}")).trim_end_matches(')').parse().unwrap();
            assert!(max > 0.5 && max < 4.0, "{e}");
            assert_eq!(error(&with_teeth(24, 0.0), chamfer(3, max, edges)), None);
            assert!(error(&with_teeth(24, 0.0), chamfer(3, max + 0.002, edges)).is_some());
        }
        // sizes of chamfers that are switched off do not matter
        assert_eq!(error(&|_| {}, chamfer(0, -1.0, edges)), None);
        // the chamfers of both sides must not meet
        let thin = |s: &mut GearSpec| s.common.face_width = 1.0;
        assert!(error(&thin, chamfer(3, 0.5, edges)).unwrap().contains("chamfer.size must be 0.01 to 0.4)"));
        assert_eq!(error(&thin, chamfer(1, 0.5, edges)), None);
    }
    // pointed teeth have no room for a chamfer around the tips, but the tips can be turned
    let pointed = with_teeth(8, 0.9);
    assert!(error(&pointed, chamfer(3, 0.3, ChamferEdges::Profile)).unwrap().contains("use tip"));
    assert_eq!(error(&pointed, chamfer(3, 0.3, ChamferEdges::Tip)), None);
    // a chamfer around the teeth leaves less room for a hub on its side
    let hub = |s: &mut GearSpec| gear_parts(&mut s.assembly)[0].hub_left.diameter = 42.5;
    assert_eq!(error(&hub, chamfer(2, 0.5, ChamferEdges::Profile)), None);
    assert_eq!(error(&hub, chamfer(3, 0.5, ChamferEdges::Tip)), None);
    assert!(error(&hub, chamfer(1, 0.5, ChamferEdges::Profile)).unwrap().contains("hub_left.diameter at most "));
}

#[test]
fn small_and_shifted_gears() {
    for (z, x) in [(6, 0.0), (8, 0.0), (10, 0.5), (12, -0.2), (17, 0.0), (60, 0.3), (150, 0.0)] {
        let mut s = GearSpec::default();
        s.common.module = 1.0;
        s.assembly = Assembly::Single { gear: GearPart { teeth: z, profile_shift: x, ..Default::default() } };
        check(&s, &format!("z{z}x{x}"));
    }
    // shifted pair, helical
    let mut s = example(AssemblyKind::Pair);
    s.common.helix_angle = 12.0;
    if let Assembly::Pair { pinion, gear, .. } = &mut s.assembly {
        pinion.teeth = 11;
        pinion.profile_shift = 0.45;
        gear.profile_shift = 0.2;
    }
    check(&s, "shifted pair");
    // planetary with 4 planets and backlash
    let mut s = example(AssemblyKind::Planetary);
    s.common.backlash = 0.1;
    if let Assembly::Planetary { sun, planet, planet_count, .. } = &mut s.assembly {
        sun.teeth = 18;
        planet.teeth = 15;
        *planet_count = 4;
    }
    check(&s, "planetary-4");
}

#[test]
fn ring_gears_with_sharp_roots() {
    for k in [AssemblyKind::Internal, AssemblyKind::Planetary] {
        for (beta, herringbone, coef) in
            [(0.0, false, 0.0), (0.0, false, 1e-7), (20.0, false, 0.0), (25.0, true, 0.0), (0.0, false, 0.002)]
        {
            let s = with_common(example(k), |c| {
                (c.helix_angle, c.herringbone, c.root_fillet_coef) = (beta, herringbone, coef);
            });
            let label = format!("{}-{beta}-{coef}", k.key());
            check(&s, &label);
            check(&with_chamfer(s, chamfer(2, 0.3, ChamferEdges::Profile)), &format!("{label}-chamfer"));
        }
    }
}

/// The tips of the pinion need some clearance in the roots of the ring gear.
#[test]
fn ring_gears_need_clearance() {
    for k in [AssemblyKind::Internal, AssemblyKind::Planetary] {
        let of = |hf: f64| gear_gen::calc::plan(&with_common(example(k), |c| c.dedendum_coef = hf));
        let e = of(1.0).err().unwrap();
        assert!(e.contains("clearance of only 0.000 modules") && e.contains("increase dedendum_coef"), "{e}");
        let p = of(1.1).unwrap();
        assert!(p.msg.notes.iter().any(|n| n.contains("root_fillet_coef limited to 0.152")), "{:?}", p.msg.notes);
    }
}

/// Sections of a shaft: diameters and lengths.
fn steps<const N: usize>(s: [(f64, f64); N]) -> Vec<ShaftStep> {
    s.map(|(diameter, length)| ShaftStep { diameter, length }).into()
}

/// Lowest and highest point of a part along its axis.
fn ends(mesh: &gear_gen::mesh::SolidMesh) -> [f64; 2] {
    let (lo, hi) = mesh.bbox();
    [lo.z, hi.z]
}

fn single(f: impl Fn(&mut Common, &mut GearPart)) -> GearSpec {
    let mut s = example(AssemblyKind::Single);
    let Assembly::Single { gear } = &mut s.assembly else { unreachable!() };
    // m = 2, z = 24: the root diameter is 43
    (gear.hub_left.enabled, gear.set_screw.enabled, gear.bore.enabled) = (false, false, false);
    f(&mut s.common, gear);
    s
}

#[test]
fn stepped_shafts_and_bores_have_the_right_shape() {
    let hub = |diameter: f64, length: f64| Hub { enabled: true, diameter, length };
    let none = Hub::default();
    // hubs, shafts on both sides, number of cylinders and rings outside
    let shapes = [
        ([none.clone(), none.clone()], [vec![], vec![]], 0),
        ([none.clone(), none.clone()], [steps([(20.0, 6.0)]), vec![]], 1),
        // thinner, thicker (even than the gear) and thinner again
        ([none.clone(), none.clone()], [vec![], steps([(20.0, 6.0), (16.0, 3.5), (60.0, 2.0), (14.0, 11.0)])], 4),
        ([hub(30.0, 8.0), none.clone()], [steps([(18.0, 5.0), (15.0, 9.0)]), steps([(25.0, 1.0), (13.0, 30.0)])], 5),
        // sections of the same diameter are one cylinder
        ([hub(24.0, 8.0), hub(24.0, 8.0)], [steps([(24.0, 5.0), (24.0, 2.0)]), steps([(13.0, 4.0), (13.0, 4.0), (17.0, 1.0)])], 4),
    ];
    for (i, (hubs, shafts, cylinders)) in shapes.into_iter().enumerate() {
        for shape in [None, Some(BoreShape::Round), Some(BoreShape::Square), Some(BoreShape::Hex)] {
            for (depth, side) in [(0.0, Side::Left), (4.0, Side::Left), (9.0, Side::Right)] {
                if shape.is_none() && depth > 0.0 {
                    continue;
                }
                let spec = single(|c, g| {
                    (g.hub_left, g.hub_right) = (hubs[0].clone(), hubs[1].clone());
                    (g.shaft_left, g.shaft_right) = (shafts[0].clone(), shafts[1].clone());
                    g.bore = Bore { enabled: shape.is_some(), shape: shape.unwrap_or_default(), size: 8.0, depth, side };
                    c.helix_angle = 5.0 * i as f64;
                });
                let label = format!("shape {i} {shape:?} depth={depth} {side:?}");
                let m = build_model(&spec, Some(0.001)).unwrap_or_else(|e| panic!("{label}: {e}"));
                let p = &m.parts[0];
                assert_eq!(p.mesh.open_edges(), 0, "{label}");
                let (v, e) = (p.mesh.volume(), expected_volume(p));
                assert!((v / e - 1.0).abs() < 2e-4, "{label}: volume {v} instead of {e}");
                let length = |i: usize| hubs[i].length * hubs[i].enabled as u8 as f64 + shafts[i].iter().map(|s| s.length).sum::<f64>();
                let found = ends(&p.mesh);
                assert!((found[0] + length(0)).abs() < 1e-9 && (found[1] - 10.0 - length(1)).abs() < 1e-9, "{label}: {found:?}");
                // two halves of every cylinder, a plane at the end of every one; the bore
                let bore = match shape {
                    None => 0,
                    Some(s) => s.flats().max(2) as usize + (depth > 0.0) as usize,
                };
                assert_eq!(p.solid.faces.len(), 6 * 24 + 2 + 3 * cylinders + bore, "{label}");
            }
        }
    }
}

#[test]
fn set_screws_go_into_hubs_with_shafts_behind_them() {
    for (depth, side, last) in [(0.0, Side::Left, 14.0), (24.0, Side::Left, 14.0), (40.0, Side::Right, 5.0)] {
        for shape in [BoreShape::Round, BoreShape::Hex] {
            let spec = single(|_, g| {
                g.hub_left = Hub { enabled: true, diameter: 30.0, length: 8.0 };
                g.hub_right = Hub { enabled: true, diameter: 26.0, length: 10.0 };
                // the left shaft continues the hub
                g.shaft_left = steps([(30.0, 4.0), (last, 10.0)]);
                g.shaft_right = steps([(16.0, 12.0)]);
                g.bore = Bore { enabled: true, shape, size: 8.0, depth, side };
                g.set_screw = SetScrew { enabled: true, side: if depth == 24.0 { HubSide::Left } else { HubSide::Both }, count: 2, ..Default::default() };
            });
            let label = format!("depth={depth} {side:?} {shape:?}");
            let m = check(&spec, &label);
            let p = &m.parts[0];
            assert!((p.mesh.volume() / expected_volume(p) - 1.0).abs() < 2e-3, "{label}");
        }
    }
    // a bore that ends before the hub
    let spec = single(|_, g| {
        g.hub_left = Hub { enabled: true, diameter: 30.0, length: 8.0 };
        g.bore = Bore { enabled: true, size: 8.0, depth: 12.0, side: Side::Right, ..Default::default() };
        g.set_screw.enabled = true;
    });
    assert!(build_model(&spec, None).err().unwrap().contains("does not reach the set screw in hub_left"));
}

#[test]
fn shaft_limits_are_explained() {
    let error = |f: &dyn Fn(&mut GearPart)| build_model(&single(|_, g| f(g)), None).err();
    let bore = |size: f64, depth: f64, side: Side| Bore { enabled: true, size, depth, side, ..Default::default() };
    for bad in [0.0, -1.0, f64::NAN] {
        let e = error(&|g| g.shaft_right = steps([(12.0, 5.0), (bad, 5.0)])).unwrap();
        assert!(e.contains("右軸第 2 段直徑") && e.contains("shaft_right[1].diameter must be"), "{e}");
        let e = error(&|g| g.shaft_left = steps([(12.0, bad)])).unwrap();
        assert!(e.contains("左軸第 1 段長度") && e.contains("shaft_left[0].length must be"), "{e}");
    }
    // next to the teeth the shaft has to be thinner than the root circle, further out it can be thicker
    let e = error(&|g| g.shaft_right = steps([(42.7, 5.0)])).unwrap();
    assert!(e.contains("右軸第 1 段直徑 42.7 mm 太大，要在齒根圓以內，最多 42.6 mm (shaft_right[0].diameter at most 42.6"), "{e}");
    assert_eq!(error(&|g| g.shaft_right = steps([(42.6, 5.0), (80.0, 5.0)])), None);
    // the thinnest section limits the bore, unless a blind hole ends before it
    let stepped = |bore: Bore| {
        move |g: &mut GearPart| {
            (g.shaft_left, g.shaft_right) = (steps([(20.0, 6.0)]), steps([(12.0, 5.0), (6.0, 7.0)]));
            g.bore = bore.clone();
        }
    };
    let e = error(&stepped(bore(8.0, 0.0, Side::Left))).unwrap();
    assert!(e.contains("右軸第 2 段處最多 5.6 mm") && e.contains("bore.size at most 5.6 at the shaft_right[1]"), "{e}");
    assert_eq!(error(&stepped(bore(5.6, 0.0, Side::Left))), None);
    // the wall behind the end counts as well: the thin section begins 21 mm from the left end
    assert_eq!(error(&stepped(bore(8.0, 20.8, Side::Left))), None);
    assert!(error(&stepped(bore(8.0, 20.9, Side::Left))).is_some());
    assert!(error(&stepped(bore(8.0, 1.0, Side::Right))).is_some());
    // 28 mm long
    let e = error(&stepped(bore(3.0, 28.0, Side::Right))).unwrap();
    assert!(e.contains("bore.depth must be 0.01 to 27.8") && e.contains("0 = through"), "{e}");
    assert_eq!(error(&stepped(bore(3.0, 27.8, Side::Right))), None);
    for bad in [-1.0, f64::NAN] {
        assert!(error(&stepped(bore(3.0, bad, Side::Right))).unwrap().contains("bore.depth must be"));
    }
}

/// Example of a planetary set with a carrier and changes.
fn with_carrier(f: impl Fn(&mut GearSpec, &mut Carrier)) -> GearSpec {
    let mut s = example(AssemblyKind::Planetary);
    let Assembly::Planetary { carrier, .. } = &s.assembly else { unreachable!() };
    let mut changed = Carrier { enabled: true, ..carrier.clone() };
    f(&mut s, &mut changed);
    let Assembly::Planetary { carrier, .. } = &mut s.assembly else { unreachable!() };
    *carrier = changed;
    s
}

/// The gears of a planetary set.
fn sun_planet_ring(s: &mut GearSpec) -> (&mut GearPart, &mut GearPart, &mut RingPart) {
    let Assembly::Planetary { sun, planet, ring, .. } = &mut s.assembly else { unreachable!() };
    (sun, planet, ring)
}

#[test]
fn carriers_have_the_right_shape() {
    let bore = |size: f64, depth: f64, side: Side, shape: BoreShape| Bore { enabled: true, size, depth, side, shape };
    let bores = [
        Bore::default(),
        bore(7.0, 0.0, Side::Left, BoreShape::Round),
        bore(6.0, 0.0, Side::Left, BoreShape::Hex),
        bore(5.0, 3.0, Side::Left, BoreShape::Square),
        bore(6.0, 12.5, Side::Right, BoreShape::Round),
    ];
    for (planets, helix) in [(1, 0.0), (2, 15.0), (3, 0.0), (4, 0.0), (5, 25.0)] {
        for side in Side::BOTH {
            for seat in [Seat::Pin, Seat::Hole] {
                for (i, bore) in bores.iter().enumerate() {
                    let shaft = [steps([(16.0, 6.0), (10.0, 14.0)]), vec![], steps([(12.0, 3.0), (30.0, 2.0), (9.0, 20.0)])][i % 3].clone();
                    let spec = with_carrier(|s, c| {
                        s.common.helix_angle = helix;
                        if let Assembly::Planetary { planet_count, .. } = &mut s.assembly {
                            *planet_count = planets;
                        }
                        (c.side, c.seat, c.shaft) = (side, seat, shaft.clone());
                        c.thickness = 4.0;
                        c.bore = bore.clone();
                    });
                    let label = format!("{planets} planets {side:?} {seat:?} bore {i}");
                    if shaft.is_empty() && bore.depth > 3.8 {
                        assert!(build_model(&spec, None).err().unwrap().contains("carrier.bore.depth must be 0.01 to 3.8"), "{label}");
                        continue;
                    }
                    let m = check(&spec, &label);
                    assert!(m.msg.warnings.iter().all(|w| w.contains("not equally spaced")), "{label}: {:?}", m.msg.warnings);
                    let c = m.carrier.as_ref().unwrap();
                    assert_eq!(c.mesh.open_edges(), 0, "{label}");
                    let length = 4.0 + shaft.iter().map(|s| s.length).sum::<f64>();
                    // planets: bore 5, 10 wide, 30 mm from the axis; the plate is 0.5 mm away
                    assert_eq!((c.plan.seat_radius * 1e6).round(), if seat == Seat::Pin { 2.4e6 } else { 2.5e6 });
                    assert_eq!((c.plan.pin_length * 1e6).round(), if seat == Seat::Pin { 10.5e6 } else { 0.0 });
                    let (v, volume) = (c.mesh.volume(), carrier_volume(&c.plan));
                    assert!((v / volume - 1.0).abs() < 4e-3, "{label}: volume {v} instead of {volume}");
                    // from the ends of the pins to the end of the shaft
                    let z = ends(&c.mesh).map(|z| z + c.plan.place.z);
                    let (near, far) = if seat == Seat::Pin { (0.0, 10.5 + length) } else { (10.5, 10.5 + length) };
                    let expected = if side == Side::Right { [near, far] } else { [10.0 - far, 10.0 - near] };
                    assert!((z[0] - expected[0]).abs() < 1e-9 && (z[1] - expected[1]).abs() < 1e-9, "{label}: {z:?} instead of {expected:?}");
                    // the seats lie on the axes of the planets
                    for (seat, planet) in c.plan.seats.iter().zip(&m.plan.parts[1..]) {
                        assert!((seat.x - planet.place.x).abs() < 1e-12 && (seat.y - planet.place.y).abs() < 1e-12, "{label}");
                    }
                    assert_eq!(c.plan.seats.len(), planets as usize);
                }
            }
        }
    }
}

#[test]
fn carriers_follow_the_planets() {
    let carrier = |f: &dyn Fn(&mut GearPart, &mut Carrier)| {
        let m = check(&with_carrier(|s, c| f(sun_planet_ring(s).1, c)), "carrier");
        assert!(m.msg.warnings.is_empty(), "{:?}", m.msg.warnings);
        m.carrier.unwrap().plan
    };
    let near = |a: f64, b: f64| assert!((a - b).abs() < 1e-9, "{a} instead of {b}");
    // everything automatic: play on the pins, some material around them
    let c = carrier(&|_, _| {});
    near(c.seat_radius, 2.4);
    near(c.radius, 30.0 + 2.4 + 3.0);
    near(c.pin_length, 10.5);
    near(c.place.z, 10.5);
    // hubs and shafts of the planets keep the plate away
    let c = carrier(&|p, _| {
        p.hub_right = Hub { enabled: true, diameter: 12.0, length: 3.0 };
        p.shaft_right = steps([(9.0, 2.0)]);
        p.shaft_left = steps([(9.0, 4.0)]);
    });
    near(c.place.z, 15.5);
    near(c.pin_length, 15.5 + 4.0);
    // but a shaft that fits into a hole goes in
    let c = carrier(&|p, c| {
        (p.bore.enabled, c.seat) = (false, Seat::Hole);
        p.hub_right = Hub { enabled: true, diameter: 12.0, length: 3.0 };
        p.shaft_right = steps([(6.0, 5.0), (4.0, 2.0)]);
    });
    near(c.place.z, 13.5);
    near(c.seat_radius, 3.1);
    // pins end before the bottom of a blind bore
    let c = carrier(&|p, c| {
        (p.bore.depth, p.bore.side, c.gap) = (6.0, Side::Right, 1.0);
    });
    near(c.pin_length, 1.0 + 6.0 - 0.5);
    // own dimensions
    let c = carrier(&|_, c| (c.diameter, c.seat_diameter, c.pin_length, c.gap, c.side) = (71.5, 4.5, 8.0, 0.2, Side::Left));
    near(c.radius, 35.75);
    near(c.seat_radius, 2.25);
    near(c.place.z, -0.2);
    assert_eq!(c.pins(), [0.0, 8.0]);
}

#[test]
fn carrier_limits_are_explained() {
    let error = |f: &dyn Fn(&mut GearSpec, &mut Carrier)| build_model(&with_carrier(|s, c| f(s, c)), None).err();
    for bad in [-1.0, f64::NAN] {
        let fields: [(&str, fn(&mut Carrier) -> &mut f64); 5] = [
            ("diameter", |c| &mut c.diameter),
            ("thickness", |c| &mut c.thickness),
            ("gap", |c| &mut c.gap),
            ("seat_diameter", |c| &mut c.seat_diameter),
            ("pin_length", |c| &mut c.pin_length),
        ];
        for (name, field) in fields {
            let e = error(&|_, c| *field(c) = bad).unwrap();
            assert!(e.starts_with("行星架") && e.contains(&format!("carrier.{name} must be")), "{e}");
        }
    }
    assert!(error(&|_, c| c.thickness = 0.0).unwrap().contains("carrier.thickness must be at least 0.01"));
    // the plate has to contain the pins, the pins have to stay apart from each other
    let e = error(&|_, c| c.diameter = 60.0).unwrap();
    assert!(e.contains("carrier.diameter must be at least 65.2"), "{e}");
    assert_eq!(error(&|_, c| c.diameter = 65.2), None);
    let e = error(&|_, c| c.seat_diameter = 55.0).unwrap();
    assert!(e.contains("carrier.seat_diameter at most 51.761"), "{e}");
    // shaft and bore between the pins
    let e = error(&|_, c| (c.seat, c.shaft) = (Seat::Hole, steps([(60.0, 5.0)]))).unwrap();
    assert!(e.contains("carrier.shaft[0].diameter covers the holes for the planets, at most 54.6)"), "{e}");
    assert_eq!(error(&|_, c| (c.seat, c.shaft) = (Seat::Hole, steps([(54.6, 5.0), (90.0, 5.0)]))), None);
    assert_eq!(error(&|_, c| c.shaft = steps([(90.0, 5.0)])), None);
    let big = |size: f64| move |_: &mut GearSpec, c: &mut Carrier| (c.bore, c.shaft) = (Bore { enabled: true, size, ..Default::default() }, vec![]);
    assert!(error(&big(55.0)).unwrap().contains("行星輪軸銷處最多 54.8 mm"));
    assert_eq!(error(&big(54.8)), None);
    let e = error(&|_, c| c.bore = Bore { enabled: true, size: 9.8, ..Default::default() }).unwrap();
    assert!(e.contains("軸第 2 段處最多 9.6 mm"), "{e}");
    assert!(error(&|_, c| c.shaft = steps([(9.0, 0.0)])).unwrap().contains("carrier.shaft[0].length must be at least 0.01"));
    // without a bore in the planets
    let solid = |s: &mut GearSpec| sun_planet_ring(s).1.bore.enabled = false;
    assert!(error(&|s, _| solid(s)).unwrap().contains("enable planet.bore"));
    assert!(error(&|s, c| (solid(s), c.seat = Seat::Hole).0).unwrap().contains("set carrier.seat_diameter"));
    assert_eq!(error(&|s, c| (solid(s), c.seat = Seat::Hole, c.seat_diameter = 3.0).0), None);
    // mistakes of the planets are not blamed on the carrier
    let e = error(&|s, _| sun_planet_ring(s).1.shaft_left = steps([(0.0, 5.0)])).unwrap();
    assert!(e.starts_with("行星輪 1: 左軸第 1 段直徑"), "{e}");
    // it does not matter while it is switched off
    assert_eq!(error(&|_, c| (c.enabled, c.thickness) = (false, -5.0)), None);
}

#[test]
fn parts_in_the_way_are_reported() {
    let warnings = |s: &GearSpec| gear_gen::calc::plan(s).unwrap().msg.warnings;
    let contains = |s: &GearSpec, text: &str| {
        let w = warnings(s);
        assert!(w.len() == 1 && w[0].contains(text), "{w:?} instead of {text}");
    };
    // the shaft of the sun has to go through the carrier or to end before it
    let sun = |length: f64, bore: f64| {
        with_carrier(|s, c| {
            sun_planet_ring(s).0.shaft_right = steps([(9.0, length)]);
            c.bore = Bore { enabled: bore > 0.0, size: bore, ..Default::default() };
            c.shaft = steps([(20.0, 6.0)]);
        })
    };
    contains(&sun(30.0, 0.0), "太陽輪的右軸第 1 段會碰到行星架的盤");
    contains(&sun(30.0, 8.9), "sun shaft_right[0] runs into carrier plate");
    assert_eq!(warnings(&sun(30.0, 9.0)), [""; 0]);
    assert_eq!(warnings(&sun(0.5, 0.0)), [""; 0]);
    // plate and ring
    let ring = |width: f64, diameter: f64| {
        with_carrier(|s, c| {
            sun_planet_ring(s).2.face_width = width;
            c.diameter = diameter;
        })
    };
    assert_eq!(warnings(&ring(11.0, 90.0)), [""; 0]);
    contains(&ring(12.0, 90.0), "carrier plate runs into ring teeth");
    assert_eq!(warnings(&ring(12.0, 86.0)), [""; 0]);
    // pins that do not fit
    contains(&with_carrier(|_, c| c.seat_diameter = 5.1), "carrier pin runs into planet");
    assert_eq!(warnings(&with_carrier(|_, c| c.seat_diameter = 5.0)), [""; 0]);
    let blind = |side: Side| with_carrier(|s, c| (sun_planet_ring(s).1.bore.depth, sun_planet_ring(s).1.bore.side, c.pin_length) = (5.0, side, 5.0));
    contains(&blind(Side::Left), "行星架的軸銷會碰到行星輪的齒");
    assert_eq!(warnings(&blind(Side::Right)), [""; 0]);

    // a collar beside a mating gear with a larger face width
    let pair = |diameter: f64, width: f64| {
        let mut s = example(AssemblyKind::Pair);
        let Assembly::Pair { pinion, gear, .. } = &mut s.assembly else { unreachable!() };
        (pinion.hub_left.enabled, gear.face_width) = (false, width);
        pinion.shaft_right = steps([(20.0, 1.0), (diameter, 5.0)]);
        s
    };
    // center distance 45, tip radius of the gear 32
    assert_eq!(warnings(&pair(40.0, 12.0)), [""; 0]);
    contains(&pair(40.0, 12.5), "小齒輪的右軸第 2 段會碰到大齒輪的齒");
    assert_eq!(warnings(&pair(26.0, 12.5)), [""; 0]);
    // planets among each other: 52 mm apart
    let planets = |diameter: f64| {
        let mut s = example(AssemblyKind::Planetary);
        sun_planet_ring(&mut s).1.shaft_left = steps([(20.0, 1.0), (diameter, 5.0)]);
        s
    };
    contains(&planets(52.5), "行星輪的左軸第 2 段會碰到行星輪的左軸第 2 段");
    assert_eq!(warnings(&planets(51.9)), [""; 0]);
    // pinion and rack or ring that are wider than it
    let internal = |length: f64| {
        let mut s = example(AssemblyKind::Internal);
        let Assembly::Internal { pinion, ring, .. } = &mut s.assembly else { unreachable!() };
        (pinion.face_width, ring.face_width) = (8.0, 20.0);
        pinion.shaft_left = steps([(10.0, length), (32.0, 3.0)]);
        s
    };
    contains(&internal(2.0), "小齒輪的左軸第 2 段會碰到內齒輪的齒");
    assert_eq!(warnings(&internal(6.0)), [""; 0]);
    let rack = |diameter: f64, shoulder: bool| {
        rack_pinion(|_, p, r| {
            p.shaft_left = steps([(diameter, 5.0)]);
            r.height = 15.0;
            r.left = RackSide { shape: if shoulder { SideShape::Shoulder } else { SideShape::None }, height: 9.0, depth: 20.0 };
        })
    };
    // 18 mm from the axis to the tips of the rack, 24 mm to its shoulder: behind the hub nothing is wide enough
    assert_eq!(warnings(&rack(34.0, true)), [""; 0]);
    contains(&rack(49.0, true), "小齒輪的左軸第 1 段會碰到齒條的本體");
    assert_eq!(warnings(&rack(49.0, false)), [""; 0]);
}

#[test]
fn interference_is_reported() {
    let set = |z1, z2, x1, x2| {
        let mut s = example(AssemblyKind::Internal);
        if let Assembly::Internal { pinion, ring, .. } = &mut s.assembly {
            (pinion.teeth, pinion.profile_shift, ring.teeth, ring.profile_shift) = (z1, x1, z2, x2);
        }
        check(&s, &format!("internal {z1}/{z2}"))
    };
    // tips collide when the tooth numbers are close, more shift on the ring cures it
    assert!(set(32, 37, 0.0, 0.0).msg.warnings.iter().any(|w| w.contains("interfere")));
    assert!(set(32, 37, 0.0, 0.8).msg.warnings.iter().all(|w| !w.contains("interfere")));
    // a long pinion tip must not hit the root fillets of the ring
    assert!(set(16, 60, 0.5, 0.0).msg.warnings.is_empty());
    // turned by half a tooth the gears of a pair overlap almost by a whole tooth height
    let m = build_model(&example(AssemblyKind::Pair), None).unwrap();
    let (a, mut b) = (&m.plan.parts[0], m.plan.parts[1].clone());
    b.place.rot += PI / b.gear.z as f64;
    assert!(mesh_overlap(a, &b).unwrap() > 1.0);
}

#[test]
fn unsolvable_shifts_are_errors() {
    let mut s = example(AssemblyKind::Pair);
    if let Assembly::Pair { pinion, gear, .. } = &mut s.assembly {
        (pinion.profile_shift, gear.profile_shift) = (-0.9, -0.9);
    }
    assert!(build_model(&s, None).err().unwrap().contains("too negative"));
    let mut s = example(AssemblyKind::Internal);
    if let Assembly::Internal { pinion, .. } = &mut s.assembly {
        pinion.profile_shift = 1.2;
    }
    assert!(build_model(&s, None).err().unwrap().contains("ring profile_shift"));
}

#[test]
fn errors_are_reported() {
    let mut s = example(AssemblyKind::Single);
    if let Assembly::Single { gear } = &mut s.assembly {
        gear.hub_left.diameter = 200.0;
    }
    assert!(build_model(&s, None).is_err());
    let mut s = example(AssemblyKind::Single);
    if let Assembly::Single { gear } = &mut s.assembly {
        gear.bore.size = 100.0;
    }
    assert!(build_model(&s, None).is_err());
}

#[test]
fn values_out_of_range_are_errors() {
    let error = |change: &dyn Fn(&mut Common)| {
        let mut s = example(AssemblyKind::Pair);
        change(&mut s.common);
        build_model(&s, None).err().expect("accepted a value out of range")
    };
    assert!(error(&|c| c.module = 0.0).contains("module must be at least 0.05"));
    assert!(error(&|c| c.module = f64::NAN).contains("module"));
    assert!(error(&|c| c.pressure_angle = 80.0).contains("pressure_angle"));
    assert!(error(&|c| c.face_width = -1.0).contains("face_width"));
    assert!(error(&|c| c.helix_angle = 75.0).contains("helix_angle"));
    assert!(error(&|c| c.backlash = 3.0).contains("backlash must be 0 to 2"));
    let mut s = example(AssemblyKind::Internal);
    if let Assembly::Internal { ring, .. } = &mut s.assembly {
        ring.teeth = 4;
    }
    assert!(build_model(&s, None).err().unwrap().contains("teeth must be at least 5"));
    for tolerance in [0.0, -1.0, f64::NAN] {
        assert!(build_model(&example(AssemblyKind::Single), Some(tolerance)).is_err());
    }
}

/// Example of a gear set in center distance mode.
fn by_distance(k: AssemblyKind, center_distance: f64, ratio: f64) -> GearSpec {
    let mut s = example(k);
    *s.assembly.sizing_mut().unwrap() =
        Sizing { mode: SizingMode::CenterDistance, center_distance, ratio, keep_teeth: false };
    s
}

/// The same with own numbers of teeth.
fn by_distance_with_teeth(k: AssemblyKind, center_distance: f64, teeth: (u32, u32)) -> GearSpec {
    let mut s = by_distance(k, center_distance, 0.0);
    s.assembly.sizing_mut().unwrap().keep_teeth = true;
    for ((z, _), teeth) in s.assembly.main_gears_mut().into_iter().zip([teeth.0, teeth.1]) {
        *z = teeth;
    }
    s
}

fn teeth(m: &gear_gen::model::Model, name: &str) -> u32 {
    m.plan.parts.iter().find(|p| p.name == name).unwrap().gear.z
}

#[test]
fn center_distance_mode_meets_the_distance_exactly() {
    let sets = [
        (AssemblyKind::Pair, 50.0, 2.5),
        (AssemblyKind::Pair, 63.7, 1.0),
        (AssemblyKind::Internal, 30.0, 2.8),
        (AssemblyKind::Planetary, 36.5, 4.2),
        (AssemblyKind::RackPinion, 33.3, 0.0),
    ];
    for (k, a, i) in sets {
        for (beta, herringbone) in [(0.0, false), (18.0, false), (30.0, true)] {
            let s = with_common(by_distance(k, a, i), |c| (c.helix_angle, c.herringbone) = (beta, herringbone));
            let label = format!("{} a={a} i={i} beta={beta}", k.key());
            let m = check(&s, &label);
            for mesh in &m.plan.meshes {
                assert!((mesh.center_distance - a).abs() < 1e-9, "{label}: {}", mesh.center_distance);
                assert!(mesh.interference.unwrap() < 0.002, "{label}: {mesh:?}");
            }
            let (_, ratio) = m.plan.ratio.clone().unwrap();
            if k == AssemblyKind::RackPinion {
                // the pinion rolls on its pitch circle
                assert!((ratio - PI * m.plan.parts[0].gear.mt * teeth(&m, "pinion") as f64).abs() < 1e-9, "{label}: travel {ratio}");
            } else {
                assert!((ratio / i - 1.0).abs() < 0.06, "{label}: ratio {ratio}");
            }
        }
    }
}

#[test]
fn center_distance_mode_prefers_the_usual_gears() {
    let teeth_of = |s: &GearSpec, names: [&str; 2]| {
        let m = check(s, "usual gears");
        assert!(m.msg.warnings.is_empty(), "{:?}", m.msg.warnings);
        names.map(|n| teeth(&m, n))
    };
    // no profile shift needed
    assert_eq!(teeth_of(&by_distance(AssemblyKind::Pair, 45.0, 2.0), ["pinion", "gear"]), [15, 30]);
    assert_eq!(teeth_of(&by_distance(AssemblyKind::Internal, 24.0, 2.5), ["pinion", "ring"]), [16, 40]);
    assert_eq!(teeth_of(&by_distance(AssemblyKind::Planetary, 30.0, 4.0), ["sun", "ring"]), [15, 45]);
    assert_eq!(teeth_of(&by_distance(AssemblyKind::RackPinion, 30.0, 0.0), ["pinion", "rack"]), [30, 16]);
    // 50 teeth cannot be divided 1 : 2.5, one tooth less with a positive shift can
    assert_eq!(teeth_of(&by_distance(AssemblyKind::Pair, 50.0, 2.5), ["pinion", "gear"]), [14, 35]);
}

#[test]
fn center_distance_mode_accepts_own_teeth() {
    for (k, z) in [(AssemblyKind::Pair, (15, 30)), (AssemblyKind::Internal, (16, 40)), (AssemblyKind::Planetary, (15, 15))] {
        let (lo, hi) = gear_gen::sizing::reachable(&by_distance_with_teeth(k, 0.0, z)).unwrap();
        assert!(hi - lo > 1.5, "{k:?}: {lo} to {hi}");
        // the announced distances are possible
        for a in [lo, 0.5 * (lo + hi), hi] {
            let m = check(&by_distance_with_teeth(k, a, z), k.key());
            assert!((m.plan.meshes[0].center_distance - a).abs() < 1e-9);
            assert!(m.msg.warnings.is_empty(), "{k:?} a={a}: {:?}", m.msg.warnings);
            let names = if k == AssemblyKind::Internal { ["pinion", "ring"] } else { [&*m.plan.parts[0].name, &*m.plan.parts[1].name] };
            assert_eq!((teeth(&m, names[0]), teeth(&m, names[1])), z);
        }
        let e = build_model(&by_distance_with_teeth(k, 2.0 * hi, z), None).err().unwrap();
        assert!(e.contains(&format!("{lo:.2} to {hi:.2} mm")) && e.contains("set module to"), "{e}");
    }
}

#[test]
fn impossible_center_distances_are_explained() {
    let error = |s: &GearSpec| build_model(s, None).err().unwrap();
    assert!(error(&by_distance(AssemblyKind::Pair, 0.0, 2.0)).contains("center_distance must be at least 0.5"));
    assert!(error(&by_distance(AssemblyKind::Pair, f64::NAN, 2.0)).contains("center_distance"));
    assert!(error(&by_distance(AssemblyKind::Pair, 45.0, 0.0)).contains("ratio must be at least 0.001"));
    assert!(error(&by_distance(AssemblyKind::Internal, 45.0, 1.0)).contains("ratio must be at least 1.05"));
    assert!(error(&by_distance(AssemblyKind::Planetary, 45.0, 2.0)).contains("ratio must be at least 2.1"));
    assert!(error(&by_distance_with_teeth(AssemblyKind::Internal, 24.0, (16, 17))).contains("ring teeth must exceed"));
    // other mistakes are not mistaken for a lack of suitable teeth
    let mut s = by_distance(AssemblyKind::Planetary, 30.0, 4.0);
    if let Assembly::Planetary { planet_count, .. } = &mut s.assembly {
        *planet_count = 0;
    }
    assert!(error(&s).contains("planet_count must be 1 to 1000"));
    let mut s = by_distance(AssemblyKind::Internal, 24.0, 2.5);
    if let Assembly::Internal { ring, .. } = &mut s.assembly {
        ring.face_width = 0.01;
    }
    assert!(error(&s).contains("face_width must be"));
    // the module does not fit: the suggested ones do
    for (k, a, i) in [
        (AssemblyKind::Pair, 8.0, 3.0),
        (AssemblyKind::Pair, 9e9, 3.0),
        (AssemblyKind::Internal, 5.0, 4.0),
        (AssemblyKind::Internal, 7e9, 4.0),
        (AssemblyKind::Planetary, 10.0, 5.0),
        (AssemblyKind::Planetary, 9e9, 5.0),
        (AssemblyKind::RackPinion, 3.0, 0.0),
        (AssemblyKind::RackPinion, 7e9, 0.0),
    ] {
        let mut s = by_distance(k, a, i);
        s.common.module = 2.0;
        let e = error(&s);
        let range = e.split("use a module of ").nth(1).unwrap_or_else(|| panic!("{e}")).trim_end_matches(')');
        for module in range.split(" to ").map(|v| v.parse::<f64>().unwrap()) {
            s.common.module = module;
            let plan = gear_gen::calc::plan(&s).unwrap_or_else(|e| panic!("{k:?} a={a} i={i} m={module}: {e}"));
            let found = plan.meshes[0].center_distance;
            assert!((found - a).abs() < 1e-8 * module + 1e-15 * a, "{k:?} a={a} m={module}: {found}");
        }
    }
}

#[test]
fn gears_can_have_their_own_face_width() {
    for k in PARALLEL {
        for (beta, herringbone) in [(0.0, false), (20.0, false), (28.0, true)] {
            let mut s = with_common(example(k), |c| (c.helix_angle, c.herringbone, c.face_width) = (beta, herringbone, 12.0));
            let widths = match &mut s.assembly {
                Assembly::Single { gear } => {
                    gear.face_width = 7.0;
                    vec![("gear", 7.0)]
                }
                Assembly::Pair { pinion, .. } => {
                    pinion.face_width = 16.0;
                    vec![("pinion", 16.0), ("gear", 12.0)]
                }
                Assembly::Internal { ring, .. } => {
                    ring.face_width = 9.0;
                    vec![("pinion", 12.0), ("ring", 9.0)]
                }
                Assembly::Planetary { sun, planet, .. } => {
                    (sun.face_width, planet.face_width) = (15.0, 10.0);
                    vec![("sun", 15.0), ("planet_2", 10.0), ("ring", 12.0)]
                }
                Assembly::RackPinion { pinion, rack, .. } => {
                    (pinion.face_width, rack.face_width) = (10.0, 17.0);
                    vec![("pinion", 10.0), ("rack", 17.0)]
                }
                _ => unreachable!("not in the list"),
            };
            let label = format!("{} beta={beta}", k.key());
            let m = check(&s, &label);
            for (name, b) in widths {
                let p = m.parts.iter().find(|p| p.plan.name == name).unwrap();
                assert_eq!(p.plan.gear.face_width, b, "{label} {name}");
                assert!((p.mesh.volume() / expected_volume(p) - 1.0).abs() < 0.01, "{label} {name}");
                // centered on the common width of 12 mm
                let center = if k == AssemblyKind::Single { b / 2.0 } else { 6.0 };
                assert!((p.plan.place.z + b / 2.0 - center).abs() < 1e-9, "{label} {name}");
            }
            for mesh in &m.plan.meshes {
                assert!(mesh.interference.unwrap() < 0.002, "{label}: {mesh:?}");
            }
        }
    }
    let mut s = example(AssemblyKind::Internal);
    if let Assembly::Internal { ring, .. } = &mut s.assembly {
        ring.face_width = -3.0;
    }
    assert!(build_model(&s, None).err().unwrap().contains("face_width must be at least 0.1"));
}

#[test]
fn export_files() {
    let dir = std::env::temp_dir().join("gear_gen_test_export");
    let _ = std::fs::remove_dir_all(&dir);
    let m = check(&example(AssemblyKind::Planetary), "planetary");
    let f = m.export(&dir.join("plan.step"), Format::Step, false).unwrap();
    assert_eq!(f.len(), 1);
    let text = std::fs::read_to_string(&f[0]).unwrap();
    assert!(text.starts_with("ISO-10303-21;"));
    // three different parts (sun, planet, ring) used five times
    assert_eq!(text.matches("MANIFOLD_SOLID_BREP").count(), 3);
    assert_eq!(text.matches("NEXT_ASSEMBLY_USAGE_OCCURRENCE").count(), 5);
    let f = m.export(&dir.join("plan.stl"), Format::Stl, true).unwrap();
    assert_eq!(f.len(), 3); // sun, planet, ring
}

/// Small deterministic random generator (xorshift).
struct Rng(u64);

impl Rng {
    fn unit(&mut self) -> f64 {
        self.0 ^= self.0 << 13;
        self.0 ^= self.0 >> 7;
        self.0 ^= self.0 << 17;
        (self.0 >> 11) as f64 / (1u64 << 53) as f64
    }
    fn range(&mut self, a: f64, b: f64) -> f64 {
        a + (b - a) * self.unit()
    }
    fn int(&mut self, a: u32, b: u32) -> u32 {
        self.range(a as f64, b as f64 + 1.0) as u32
    }
    fn chance(&mut self, p: f64) -> bool {
        self.unit() < p
    }
    fn pick<T: Copy>(&mut self, v: &[T]) -> T {
        v[self.int(0, v.len() as u32 - 1) as usize]
    }

    fn gear(&mut self, m: f64, z_max: u32) -> GearPart {
        let teeth = if self.chance(0.4) { self.int(5, 20) } else { self.int(12, z_max) };
        // nominal root radius of a spur gear; helical gears are larger
        let rf = m * (teeth as f64 / 2.0 - 1.25);
        let profile_shift = if self.chance(0.5) { 0.0 } else { self.range(-0.5, 0.8) };
        let face_width = self.width(m);
        GearPart { teeth, profile_shift, face_width, spokes: self.spokes(m, rf), ..self.body(m, rf) }
    }

    /// Most of the dimensions are automatic, because others often do not fit together.
    fn spokes(&mut self, m: f64, rf: f64) -> Spokes {
        let auto = |r: &mut Self, v: f64| if r.chance(0.85) { 0.0 } else { v };
        let (width, thickness, hub) = (self.range(0.05, 0.4) * rf, self.range(0.5, 6.0) * m, self.range(0.5, 1.5) * rf);
        let (rim, fillet) = (self.range(0.3, 4.0) * m, self.range(0.1, 2.0) * m);
        Spokes {
            enabled: self.chance(0.25),
            count: self.int(2, 9),
            width: auto(self, width),
            thickness: if self.chance(0.3) { 0.0 } else { thickness },
            position: self.pick(&[SpokePosition::Left, SpokePosition::Center, SpokePosition::Right, SpokePosition::Offset]),
            offset: self.range(-1.0, 1.0) * m,
            hub_diameter: auto(self, hub),
            rim_thickness: auto(self, rim),
            fillet: auto(self, fillet),
        }
    }

    /// Everything but the teeth; `rf`: root radius.
    fn body(&mut self, m: f64, rf: f64) -> GearPart {
        let bore = self.range(0.2, 0.9) * rf;
        let hub = |r: &mut Self| Hub { enabled: r.chance(0.5), diameter: r.range(1.2, 1.9) * rf, length: r.range(2.0, 8.0) * m };
        let (hub_left, hub_right) = (hub(self), hub(self));
        let side = match (hub_left.enabled, hub_right.enabled) {
            (true, true) => self.pick(&[HubSide::Left, HubSide::Right, HubSide::Both]),
            (false, true) => HubSide::Right,
            _ => HubSide::Left,
        };
        let bored = self.chance(0.8);
        GearPart {
            bore: Bore { enabled: bored, size: bore, ..self.bore(rf, 10.0 * m) },
            set_screw: SetScrew {
                enabled: bored && (hub_left.enabled || hub_right.enabled) && self.chance(0.6),
                diameter: self.range(0.2, 0.6) * bore,
                side,
                count: self.int(1, 2),
                spacing: self.pick(&[60.0, 90.0, 120.0, 180.0]),
            },
            hub_left,
            hub_right,
            shaft_left: self.shaft(m, 0.35, rf),
            shaft_right: self.shaft(m, 0.35, rf),
            chamfer: self.chamfer(m),
            ..Default::default()
        }
    }

    /// Worm and wheel. Only some of the wheels have a chamfer along the whole outline, which most of
    /// them cannot have.
    fn worm_set(&mut self, common: &Common) -> Assembly {
        let m = common.module;
        let auto = |r: &mut Self, v: f64| if r.chance(0.5) { 0.0 } else { v };
        let (q, length, teeth) = (self.range(7.0, 20.0), self.range(4.0, 30.0) * m, self.int(7, 60));
        let mut worm = WormPart { starts: self.pick(&[1, 1, 2, 3, 4, 6]), pitch_diameter: auto(self, q * m), length: auto(self, length), ..Default::default() };
        let size = if worm.pitch_diameter > 0.0 { q } else { 10.0 };
        worm.take_body(self.body(m, (0.5 * size - 1.25) * m));
        worm.chamfer.edges = ChamferEdges::Tip;
        let outer = (teeth as f64 + self.range(2.0, 7.0)) * m;
        let mut wheel = WheelPart {
            teeth,
            profile_shift: if self.chance(0.5) { 0.0 } else { self.range(-0.5, 0.8) },
            form: self.pick(&[WheelForm::Throated, WheelForm::Throated, WheelForm::Cylindrical]),
            outer_diameter: auto(self, outer),
            ..Default::default()
        };
        wheel.take_body(self.body(m, (0.5 * teeth as f64 - 1.25) * m));
        if self.chance(0.8) {
            wheel.chamfer.edges = ChamferEdges::Tip;
        }
        let mut sizing = self.sizing(common, teeth + size as u32, teeth as f64 / worm.starts as f64);
        sizing.ratio = sizing.ratio.max(1.0);
        Assembly::Worm { sizing, worm, wheel }
    }

    fn bevel_set(&mut self, common: &mut Common) -> Assembly {
        let m = common.module;
        let teeth = [self.int(6, 40), self.int(6, 90)];
        let shaft_angle = if self.chance(0.6) { 90.0 } else { self.range(12.0, 150.0) };
        let (sin, cos) = shaft_angle.to_radians().sin_cos();
        let pitch = sin.atan2(teeth[1] as f64 / teeth[0] as f64 + cos);
        let distance = 0.5 * m * teeth[0] as f64 / pitch.sin();
        common.face_width = self.range(0.05, 0.45) * distance;
        let [pinion, gear] = [0, 1].map(|i| {
            let teeth = teeth[i];
            let root = (0.5 * teeth as f64 - 1.25) * m;
            let highest = root * [pitch, shaft_angle.to_radians() - pitch][i].tan();
            let back = if self.chance(0.6) { 0.0 } else { self.range(0.05, 1.0) * highest };
            let mut part = BevelPart { teeth, back_thickness: back, ..Default::default() };
            part.take_body(self.body(m, 0.5 * root));
            part
        });
        Assembly::Bevel { shaft_angle, profile_shift: if self.chance(0.5) { 0.0 } else { self.range(-0.4, 0.6) }, pinion, gear }
    }

    fn roller_cam(&mut self, common: &mut Common) -> Assembly {
        let auto = |r: &mut Self, v: f64| if r.chance(0.6) { 0.0 } else { v };
        let (d, count) = (self.pick(&[3.0, 5.0, 8.0, 12.0, 16.0, 30.0]), self.int(6, 60));
        let circle = self.range(1.2, 2.2) * d / (PI / count as f64).sin();
        common.backlash = if self.chance(0.5) { 0.0 } else { self.range(0.0, 0.1) * d / 6.0 };
        let width = self.range(0.4, 1.2) * d;
        let starts = self.pick(&[1, 1, 1, 2, 3]);
        let (outer, length) = (self.range(0.3, 0.6) * circle, self.range(0.2, 0.7) * circle);
        let (engagement, clearance) = (self.range(0.3, 1.0) * width, self.range(0.01, 0.2) * d);
        let mut cam = CamPart {
            starts,
            outer_diameter: auto(self, outer),
            length: auto(self, length),
            engagement: auto(self, engagement),
            clearance: auto(self, clearance),
            ..Default::default()
        };
        cam.take_body(self.body(d / 6.0, 0.12 * circle));
        let (radius, gap, stud) = (circle + self.range(1.0, 4.0) * d, self.range(0.02, 0.3) * d, self.range(0.1, 0.8) * d);
        let mut disc = DiscPart {
            outer_diameter: auto(self, radius),
            thickness: self.range(0.2, 3.0) * d,
            bolts: BoltCircle { enabled: self.chance(0.5), count: self.int(1, 16), diameter: self.range(0.02, 0.08) * circle, circle_diameter: 0.0 },
            ..Default::default()
        };
        disc.take_body(self.body(d / 3.0, 0.15 * circle));
        let rollers = Rollers {
            enabled: self.chance(0.8),
            count,
            circle_diameter: circle,
            diameter: d,
            width,
            gap: auto(self, gap),
            stud_diameter: auto(self, stud),
            chamfer: if self.chance(0.3) { 0.0 } else { self.range(0.01, 0.1) * d },
        };
        Assembly::RollerCam { center_distance: 0.0, cam, disc, rollers }
    }

    /// Of the usual or of the simple kind.
    fn strain_wave(&mut self, common: &mut Common, simple: bool) -> Assembly {
        let auto = |r: &mut Self, v: f64| if r.chance(0.6) { 0.0 } else { v };
        let m = common.module;
        let teeth = if self.chance(0.3) { self.int(10, 40) } else { self.int(30, 200) };
        let d = m * teeth as f64;
        common.face_width = self.range(0.05, 0.4) * d;
        common.pressure_angle = self.pick(&[20.0, 20.0, 25.0, 30.0, 15.0]);
        let usual = self.chance(0.5);
        let profile = WaveProfile {
            form: self.pick(&[WaveForm::S, WaveForm::S, WaveForm::Involute]),
            addendum: if usual { 0.7 } else { self.range(0.3, 0.95) },
            clearance: if usual { 0.2 } else { self.range(0.05, 0.4) },
            deflection: if self.chance(0.6) { 1.0 } else { self.range(0.75, 1.25) },
            root_fillet: if usual { 0.3 } else { self.range(0.0, 0.6) },
        };
        let mut bolts = |circle: f64| BoltCircle { enabled: self.chance(0.5), count: self.int(1, 16), diameter: self.range(0.02, 0.09) * d, circle_diameter: circle };
        let (inside, outside) = (bolts(0.0), bolts(0.0));
        let root = d - 2.0 * (profile.addendum + profile.clearance + profile.deflection - 1.0) * m;
        let inner = root * self.range(0.9, 0.985);
        let inner = auto(self, inner);
        let rim = 0.5 * (root - if inner > 0.0 { inner } else { root - (d / 40.0).max(0.2) });
        let mut size = |a: f64, b: f64, unit: f64| {
            let v = self.range(a, b) * unit;
            auto(self, v)
        };
        let bottom_thickness = size(0.3, 2.5, rim);
        let mut shoulder = Shoulder { diameter: size(0.1, 0.8, d), length: size(0.02, 0.4, d), ..Default::default() };
        shoulder.spacer.height = size(0.002, 0.04, d);
        shoulder.spacer.diameter = size(1.01, 1.5, shoulder.diameter);
        // now and then as thick as the flexspline is long
        let thick = size(1.0, 6.0, bottom_thickness.max(rim)).max(size(-1.5, 1.0, d));
        let mut flexspline = Flexspline {
            teeth,
            inner_diameter: inner,
            wall_thickness: size(0.3, 0.95, rim),
            length: size(0.6, 1.8, d),
            bottom_thickness,
            fillet: size(0.003, 0.08, d),
            flange_diameter: size(0.3, 0.85, d),
            flange_thickness: thick,
            flange_width: size(0.03, 0.3, d),
            bolts: inside,
            shoulder,
            ..Default::default()
        };
        let circular_spline = CircularSpline { width: size(0.05, 0.4, d), outer_diameter: size(1.2, 1.9, d), bolts: outside };
        flexspline.bottom = self.pick(&[FlexBottom::Cup, FlexBottom::Cup, FlexBottom::Cup, FlexBottom::Hat, FlexBottom::None]);
        if flexspline.bottom == FlexBottom::Hat {
            for v in [&mut flexspline.flange_diameter, &mut flexspline.shoulder.diameter, &mut flexspline.shoulder.spacer.diameter] {
                *v += if *v > 0.0 { d } else { 0.0 };
            }
        }
        (flexspline.shoulder.enabled, flexspline.shoulder.spacer.enabled) = (self.chance(0.5), self.chance(0.7));
        flexspline.bore = Bore { enabled: self.chance(0.6), ..self.bore(0.15 * d, 0.05 * d) };
        flexspline.shaft = self.shaft(0.05 * d, 0.3, 0.15 * d);
        if simple {
            return self.simple_drive(d, profile, flexspline, circular_spline);
        }
        let width = self.range(0.05, 0.4) * d;
        let mut generator = WaveGenerator { width: auto(self, width), ..Default::default() };
        generator.take_body(self.body(0.04 * d, 0.2 * d));
        let made = [(0.65, 0.8), (0.02, 0.07)].map(|(a, b)| self.range(a, b) * d);
        let bearing = FlexBearing {
            mode: self.pick(&[FlexBearingMode::Make, FlexBearingMode::Make, FlexBearingMode::Reserve, FlexBearingMode::None]),
            inner_diameter: auto(self, made[0]),
            ball_diameter: auto(self, made[1]),
            width: auto(self, 2.5 * made[1]),
            ball_count: if self.chance(0.7) { 0 } else { self.int(3, 20) },
        };
        Assembly::StrainWave { profile, flexspline, circular_spline, generator, bearing }
    }

    /// The arm and its bearings for a flexspline with the pitch diameter `d`.
    fn simple_drive(&mut self, d: f64, profile: WaveProfile, flexspline: Flexspline, circular_spline: CircularSpline) -> Assembly {
        let mut size = |a: f64, b: f64| {
            let v = self.range(a, b) * d;
            if self.chance(0.6) { 0.0 } else { v }
        };
        let mut arm = WaveArm {
            length: size(0.6, 0.95),
            width: size(0.1, 0.5),
            thickness: size(0.01, 0.2),
            seat_diameter: size(0.03, 0.2),
            pin_length: size(0.03, 0.3),
            ..Default::default()
        };
        arm.spacer.height = size(0.002, 0.05);
        let mut bearings = ArmBearings { inner_diameter: size(0.03, 0.2), outer_diameter: size(0.2, 0.5), width: size(0.04, 0.3), enabled: true };
        (arm.shape, arm.seat) = (self.pick(&[ArmShape::Bar, ArmShape::Disc]), self.pick(&[Seat::Pin, Seat::Hole]));
        (arm.spacer.enabled, bearings.enabled) = (self.chance(0.8), self.chance(0.7));
        arm.take_body(self.body(0.04 * d, 0.1 * d));
        Assembly::StrainWaveLite { profile, flexspline, circular_spline, arm, bearings }
    }

    /// With the probability `p` some sections; `r`: radius of what they stand on.
    fn shaft(&mut self, m: f64, p: f64, r: f64) -> Vec<ShaftStep> {
        let n = if self.chance(p) { self.int(1, 4) } else { 0 };
        (0..n).map(|i| ShaftStep { diameter: self.range(0.5, if i == 0 { 1.95 } else { 2.5 }) * r, length: self.range(0.2, 8.0) * m }).collect()
    }

    /// Some bores are blind; `r`: radius of what they go into, `length`: of the part without shafts.
    fn bore(&mut self, r: f64, length: f64) -> Bore {
        Bore {
            enabled: true,
            shape: self.pick(&[BoreShape::Round, BoreShape::Square, BoreShape::Hex]),
            size: self.range(0.2, 0.9) * r,
            depth: if self.chance(0.7) { 0.0 } else { self.range(0.1, 1.5) * length },
            side: self.pick(&Side::BOTH),
        }
    }

    fn carrier(&mut self, m: f64) -> Carrier {
        let auto = |r: &mut Self, v: f64| if r.chance(0.6) { 0.0 } else { v };
        let (diameter, seat, pin) = (self.range(20.0, 60.0) * m, self.range(1.0, 8.0) * m, self.range(1.0, 20.0) * m);
        let bored = self.chance(0.5);
        Carrier {
            enabled: self.chance(0.7),
            side: self.pick(&Side::BOTH),
            diameter: auto(self, diameter),
            thickness: self.range(0.3, 8.0) * m,
            gap: self.pick(&[0.0, 0.1, 0.5, 2.0]),
            seat: self.pick(&[Seat::Pin, Seat::Hole]),
            seat_diameter: auto(self, seat),
            pin_length: auto(self, pin),
            bore: Bore { enabled: bored, ..self.bore(6.0 * m, 8.0 * m) },
            shaft: self.shaft(m, 0.7, 6.0 * m),
        }
    }

    fn rack(&mut self, m: f64) -> RackPart {
        let mut side = |height: f64| RackSide {
            shape: self.pick(&[SideShape::None, SideShape::Shoulder, SideShape::Recess]),
            height: self.range(0.1, 1.1) * height,
            depth: self.range(0.1, 1.5) * m,
        };
        let below_root = side(1.0).height * 5.0 * m;
        let (left, right) = (side(below_root), side(below_root));
        RackPart {
            teeth: self.int(1, 60),
            length: if self.chance(0.5) { 0.0 } else { self.range(4.5, 100.0) * m },
            height: 2.25 * m + below_root,
            face_width: self.width(m),
            chamfer: self.chamfer(m),
            left,
            right,
        }
    }

    fn chamfer(&mut self, m: f64) -> Chamfer {
        let edges = self.pick(&[ChamferEdges::Tip, ChamferEdges::Profile]);
        chamfer(self.int(0, 3) as usize, self.range(0.03, 0.35) * m, edges)
    }

    /// Some gears have their own face width.
    fn width(&mut self, m: f64) -> f64 {
        if self.chance(0.75) { 0.0 } else { self.range(3.0, 20.0) * m }
    }

    /// Every second set is found from a center distance near the one of these gears.
    fn sizing(&mut self, common: &Common, total: u32, ratio: f64) -> Sizing {
        if self.chance(0.5) {
            return Sizing::default();
        }
        let a = common.module * total as f64 / 2.0 / common.helix_angle.to_radians().cos();
        Sizing {
            mode: SizingMode::CenterDistance,
            center_distance: a * self.range(0.98, 1.05),
            ratio: ratio * self.range(0.9, 1.1),
            keep_teeth: self.chance(0.4),
        }
    }

    fn spec(&mut self) -> GearSpec {
        let m = self.pick(&[0.5, 1.0, 1.5, 2.0, 3.0, 5.0]);
        let (helix_angle, herringbone) = match self.int(0, 2) {
            0 => (0.0, false),
            1 => (self.range(3.0, 40.0), false),
            _ => (self.range(10.0, 45.0), true),
        };
        let mut common = Common {
            module: m,
            pressure_angle: self.pick(&[20.0, 20.0, 20.0, 14.5, 25.0]),
            face_width: self.range(3.0, 20.0) * m,
            helix_angle,
            helix_hand: self.pick(&[Hand::Right, Hand::Left]),
            herringbone,
            backlash: if self.chance(0.5) { 0.0 } else { self.range(0.0, 0.1) * m },
            ..Default::default()
        };
        let assembly = match self.int(0, 9) {
            0 => Assembly::Single { gear: self.gear(m, 80) },
            1 => {
                let (pinion, gear) = (self.gear(m, 40), self.gear(m, 80));
                let sizing = self.sizing(&common, pinion.teeth + gear.teeth, gear.teeth as f64 / pinion.teeth as f64);
                Assembly::Pair { sizing, pinion, gear }
            }
            2 => {
                let pinion = self.gear(m, 40);
                let more = self.int(3, 50);
                let ring = RingPart {
                    teeth: pinion.teeth + more,
                    face_width: self.width(m),
                    chamfer: self.chamfer(m),
                    ..Default::default()
                };
                let sizing = self.sizing(&common, more, ring.teeth as f64 / pinion.teeth as f64);
                Assembly::Internal { sizing, pinion, ring }
            }
            3 => {
                let pinion = self.gear(m, 60);
                let sizing = self.sizing(&common, pinion.teeth, 1.0);
                Assembly::RackPinion { sizing, pinion, rack: self.rack(m) }
            }
            4 => {
                common.face_width = self.range(2.0, 10.0) * m;
                self.worm_set(&common)
            }
            5 => self.bevel_set(&mut common),
            6 => self.roller_cam(&mut common),
            kind @ (7 | 8) => self.strain_wave(&mut common, kind == 8),
            _ => {
                let (sun, planet) = (self.gear(m, 40), self.gear(m, 30));
                let total = sun.teeth + planet.teeth;
                let sizing = self.sizing(&common, total, 2.0 * total as f64 / sun.teeth as f64);
                let ring = RingPart { face_width: self.width(m), chamfer: self.chamfer(m), ..Default::default() };
                Assembly::Planetary { sizing, sun, planet, planet_count: self.int(2, 5), ring, carrier: self.carrier(m) }
            }
        };
        GearSpec { common, assembly }
    }
}

/// Area inside a profile, negative for the opening of a ring.
fn area(p: &Profile) -> f64 {
    area_of(&p.polyline(1e-4))
}

fn area_of(pts: &[V3]) -> f64 {
    (0..pts.len()).map(|i| 0.5 * pts[i].cross(pts[(i + 1) % pts.len()]).z).sum()
}

/// Height of a rack at the distance `u` from the middle of a tooth space in the normal section.
fn basic_rack(g: &GearGeom, u: f64) -> f64 {
    let (sin, cos) = g.alpha_n.sin_cos();
    let half = PI * g.mn / 4.0 + 0.5 * g.thinning * g.beta.cos();
    let (root, tip, rho) = (-g.hf_coef * g.mn, g.ra, g.rho_coef * g.mn);
    // the fillet touches the root line and the flank
    let y = root + rho;
    let x = half + y * sin / cos - rho / cos;
    if u <= x {
        root
    } else if u < x + rho * cos {
        y - (rho * rho - (u - x) * (u - x)).sqrt()
    } else {
        ((u - half) * cos / sin).min(tip)
    }
}

/// Volume of the teeth of a rack above its pitch line (negative if there is more space than
/// teeth), added up from many slices.
fn rack_teeth_volume(g: &GearGeom, ends: [f64; 2], chamfer: bool) -> f64 {
    let pitch = PI * g.mt;
    let height = |x: f64| {
        let x = (x + 0.5 * pitch).rem_euclid(pitch) - 0.5 * pitch;
        basic_rack(g, x.abs() * g.beta.cos())
    };
    let c = if chamfer { g.chamfer.size } else { 0.0 };
    let cuts = [g.chamfer.left, g.chamfer.right].map(|on| if on { c } else { 0.0 });
    let slice = |z: f64| {
        // distance to the inner end of the chamfer
        let depth = (cuts[0] - z).max(cuts[1] - (g.face_width - z)).max(0.0);
        let top = |x: f64| match g.chamfer.edges {
            ChamferEdges::Tip => height(x).min(g.ra - depth),
            // everything whose distance from the outline is larger than the depth
            ChamferEdges::Profile => {
                let n = if depth > 0.0 { 40 } else { 0 };
                let s = |i: i32| depth * (PI * i as f64 / 80.0).sin();
                (-n..=n).map(|i| height(x + s(i)) - (depth * depth - s(i) * s(i)).max(0.0).sqrt()).fold(f64::MAX, f64::min)
            }
        };
        let middle = gear_gen::rack::space_middle(g, z);
        let n = 40 * ((ends[1] - ends[0]) / pitch).ceil() as i32;
        let step = (ends[1] - ends[0]) / n as f64;
        (0..n).map(|i| top(ends[0] + (i as f64 + 0.5) * step - middle)).sum::<f64>() * step
    };
    let parts = [0.0, cuts[0], g.face_width - cuts[1], g.face_width];
    let volume = |w: &[f64]| {
        let n = 24;
        let step = (w[1] - w[0]) / n as f64;
        if step == 0.0 { 0.0 } else { (0..n).map(|i| slice(w[0] + (i as f64 + 0.5) * step)).sum::<f64>() * step }
    };
    parts.windows(2).map(volume).sum()
}

/// What the chamfers cut away.
fn chamfer_volume(p: &Part) -> f64 {
    let g = &p.plan.gear;
    if let Features::Rack(bar) = &p.plan.features {
        return rack_teeth_volume(g, bar.ends(), false) - rack_teeth_volume(g, bar.ends(), true);
    }
    let (c, sides) = (g.chamfer.size, [g.chamfer.left, g.chamfer.right].into_iter().filter(|on| *on).count() as f64);
    if sides == 0.0 {
        return 0.0;
    }
    if g.chamfer.edges == ChamferEdges::Profile {
        let [half, end] = [0.5 * c, c].map(|c| area(&chamfer_outline(g, c, g.z).unwrap()));
        let full = area(&profile(g, g.z).unwrap());
        return sides * c * (full - (full + 4.0 * half + end) / 6.0);
    }
    // depth of the cut times the width of the teeth, from the end face to the tip
    let n = 1000;
    let ring_tooth = |r: f64| PI / g.z as f64 - g.half_angle(r);
    let slices = (0..n).map(|i| {
        let depth = c * (i as f64 + 0.5) / n as f64;
        let (r, half) = if g.internal { (g.ra + c - depth, ring_tooth(g.ra + c - depth)) } else { (g.ra - c + depth, g.half_angle(g.ra - c + depth)) };
        depth * 2.0 * r * half
    });
    sides * g.z as f64 * slices.sum::<f64>() * c / n as f64
}

/// Volume of a bore through a part of the given length.
fn bore_volume(bore: &Bore, length: f64) -> f64 {
    let s2 = bore.size * bore.size;
    let area = match bore.shape {
        BoreShape::Round => PI / 4.0 * s2,
        BoreShape::Square => s2,
        BoreShape::Hex => 3f64.sqrt() / 2.0 * s2,
    };
    if bore.enabled { area * if bore.depth > 0.0 { bore.depth } else { length } } else { 0.0 }
}

fn carrier_volume(c: &CarrierPlan) -> f64 {
    let disk = |r: f64| PI * r * r;
    let shaft: f64 = c.shaft.iter().map(|s| disk(0.5 * s.diameter) * s.length).sum();
    let length = c.thickness + c.shaft.iter().map(|s| s.length).sum::<f64>();
    let seat = disk(c.seat_radius) * if c.seat == Seat::Pin { c.pin_length } else { -c.thickness };
    disk(c.radius) * c.thickness + shaft - bore_volume(&c.bore, length) + c.seats.len() as f64 * seat
}

/// Volume of what is turned around the axis, given its closed outline.
fn turned_volume(outline: &[Corner]) -> f64 {
    let n = outline.len();
    let cone = |a: (f64, f64), b: (f64, f64)| PI / 3.0 * (a.0 * a.0 + a.0 * b.0 + b.0 * b.0) * (b.1 - a.1);
    let part = |i: usize| {
        let ((r0, z0, way), (r1, z1, _)) = (outline[i], outline[(i + 1) % n]);
        let Way::Arc([r, z]) = way else { return cone((r0, z0), (r1, z1)) };
        let (from, to) = ((z0 - z).atan2(r0 - r), (z1 - z).atan2(r1 - r));
        let sweep = (to - from + PI).rem_euclid(2.0 * PI) - PI;
        let at = |i: usize| {
            let (sin, cos) = (from + sweep * i as f64 / 200.0).sin_cos();
            ((r0 - r).hypot(z0 - z) * cos + r, (r0 - r).hypot(z0 - z) * sin + z)
        };
        (0..200).map(|i| cone(at(i), at(i + 1))).sum()
    };
    (0..n).map(part).sum()
}

/// Volume of a flexspline. When it is bent it does not change, because the middle of its wall keeps its length.
fn cup_volume(p: &Part, cup: &Cup) -> f64 {
    let round = unbent(&p.plan).unwrap().gear;
    let mut outline = cup.outline();
    outline.extend([(cup.root, 0.0, Way::Line), (cup.root, cup.teeth, Way::Line)]);
    let teeth = area(&profile(&round, round.z).unwrap()) - PI * cup.root * cup.root;
    // what stands on a cup; the shoulder of a hat is part of its outline
    let on_it = if cup.bottom == FlexBottom::Cup { &cup.output.sections[..] } else { &[] };
    let output: f64 = on_it.iter().map(|s| PI * s.r * s.r * (s.z[1] - s.z[0])).sum();
    let bore = cup.hole.map_or(0.0, |_| bore_volume(&cup.bore, cup.output.end - cup.faces()[0]));
    let [from, to] = cup.bolt_ends();
    let bolts = cup.bolts.map_or(0.0, |b| b.count as f64 * PI * b.hole * b.hole * (to - from));
    turned_volume(&outline) + teeth * cup.teeth + output - bore - bolts
}

/// Volume of the plate of an arm with its pins or holes and the raised rings around them.
fn arm_volume(a: &Arm) -> f64 {
    let disk = |r: f64| PI * r * r;
    let plate = disk(a.half[1]) + 4.0 * a.center() * a.half[1];
    let raised = a.spacer.map_or(0.0, |[r, height]| disk(r) * height);
    let seat = disk(a.seats.hole) * if a.seat == Seat::Pin { a.pin_length } else { -a.top() };
    plate * a.thickness + 2.0 * (raised + seat)
}

/// Volume of the grooved part of a cam: the space that the rollers sweep is missing.
fn cam_volume(c: &Cam) -> f64 {
    let (layers, rings) = (60, 6);
    let mut ribs = 0.0;
    for i in 0..layers {
        let z = c.length * ((i as f64 + 0.5) / layers as f64 - 0.5);
        for k in 0..rings {
            let r = c.core + (c.outer - c.core) * (k as f64 + 0.5) / rings as f64;
            // angles at which points of the side of a roller pass this height and radius
            let angles = (0..400).map(|i| {
                let (sin, cos) = (2.0 * PI * i as f64 / 400.0).sin_cos();
                let at = ((z - c.tool * sin) / c.circle).asin();
                c.turns * at - ((c.circle * (1.0 - at.cos()) - c.bulge + c.tool * cos) / r).acos()
            });
            let (lo, hi) = angles.fold((f64::MAX, f64::MIN), |(lo, hi), v| (lo.min(v), hi.max(v)));
            ribs += r * (2.0 * PI - c.starts as f64 * (hi - lo));
        }
    }
    PI * c.core * c.core * c.length + ribs * (c.outer - c.core) / rings as f64 * c.length / layers as f64
}

/// Volume from the tooth profile and the features; screw holes are approximated.
fn expected_volume(p: &Part) -> f64 {
    let g = &p.plan.gear;
    let area = || area(&profile(g, g.z).unwrap()).abs();
    let b = g.length();
    let body = match &p.plan.features {
        Features::Rack(bar) => {
            return (steps_area(bar) - bar.back * b) * bar.length + rack_teeth_volume(g, bar.ends(), true);
        }
        Features::Cup(cup) => return cup_volume(p, cup),
        Features::Ring { outer_radius, bolts } => {
            let holes = bolts.map_or(0.0, |b| b.count as f64 * PI * b.hole * b.hole);
            (PI * outer_radius * outer_radius - area() - holes) * b
        }
        Features::External { bore, hubs, shafts, set_screw, .. } => {
            let mut v = match (g.cam(), g.disc()) {
                _ if g.bevel().is_some() => bevel_volume(g),
                _ if matches!(g.kind, Kind::Oval(_)) => PI * g.ra * g.rf * b,
                _ if g.arm().is_some() => arm_volume(g.arm().unwrap()),
                (Some(cam), _) => cam_volume(cam),
                (_, Some(disc)) => {
                    let holes = disc.bolts.iter().chain([&disc.studs]).map(|c| c.count as f64 * c.hole * c.hole);
                    PI * (disc.radius * disc.radius - holes.sum::<f64>()) * b
                }
                _ => area() * b,
            };
            let mut ends = [0.0, b];
            for (i, sign) in [-1.0, 1.0].into_iter().enumerate() {
                let hub = Some((hubs[i].diameter, hubs[i].length)).filter(|_| hubs[i].enabled);
                for (d, length) in hub.into_iter().chain(shafts[i].iter().map(|s| (s.diameter, s.length))) {
                    v += PI / 4.0 * d * d * length;
                    ends[i] += sign * length;
                }
            }
            v -= bore_volume(bore, ends[1] - ends[0]);
            if let Some(s) = SpokePlan::of(&p.plan).unwrap() {
                let spaces: f64 = s.spaces(1e-3 * g.mn).iter().map(|l| area_of(l).abs()).sum();
                v -= spaces * s.thickness() + PI * (s.outer * s.outer - s.inner * s.inner) * (b - s.thickness());
            }
            if set_screw.enabled {
                for (h, on) in hubs.iter().zip([set_screw.side != HubSide::Right, set_screw.side != HubSide::Left]) {
                    if on {
                        v -= set_screw.count as f64 * PI / 4.0 * set_screw.diameter.powi(2) * (h.diameter - bore.size) / 2.0;
                    }
                }
            }
            v
        }
    };
    body - chamfer_volume(p)
}

/// Random parameters must give either a closed solid of the right size or an explanation.
/// `GEAR_CASES=5000 cargo test --release random` runs more of them, `GEAR_KIND=bevel` only those with
/// this kind of assembly, `GEAR_SEED=1` others.
#[test]
fn random_specs() {
    let cases = std::env::var("GEAR_CASES").ok().and_then(|s| s.parse().ok()).unwrap_or(150);
    let verbose = std::env::var("GEAR_VERBOSE").is_ok();
    let seed: u64 = std::env::var("GEAR_SEED").ok().and_then(|s| s.parse().ok()).unwrap_or(0);
    let mut rng = Rng(0x9E3779B97F4A7C15 ^ seed.wrapping_mul(0xD1B54A32D192ED03));
    let (mut built, mut fitted, mut carriers, mut worms, mut bevels, mut cams, mut waves, mut defects) = (0, 0, 0, 0, 0, 0, 0, 0);
    let only = std::env::var("GEAR_KIND").ok();
    let mut specs = std::iter::repeat_with(|| rng.spec()).filter(|s| only.as_ref().is_none_or(|k| k == s.assembly.kind().key()));
    for i in 0..cases {
        let spec = specs.next().unwrap();
        let json = || serde_json::to_string(&spec).unwrap();
        let r = std::panic::catch_unwind(|| build_model(&spec, None)).unwrap_or_else(|_| panic!("case {i} panicked: {}", json()));
        let m = match r {
            Ok(m) => m,
            Err(e) => {
                if verbose {
                    println!("ERR {e}");
                }
                // these are defects of the generator, not of the parameters
                if e.contains("failed") || e.contains("internal error") || e.contains("topology") {
                    defects += 1;
                    println!("case {i}: {e}\n{}", json());
                }
                continue;
            }
        };
        built += 1;
        worms += matches!(spec.assembly, Assembly::Worm { .. }) as u32;
        bevels += matches!(spec.assembly, Assembly::Bevel { .. }) as u32;
        cams += matches!(spec.assembly, Assembly::RollerCam { .. }) as u32;
        waves += matches!(spec.assembly, Assembly::StrainWave { .. } | Assembly::StrainWaveLite { .. }) as u32;
        if let Some(sizing) = spec.assembly.sizing().filter(|s| s.mode == SizingMode::CenterDistance) {
            fitted += 1;
            for mesh in &m.plan.meshes {
                assert!((mesh.center_distance - sizing.center_distance).abs() < 1e-7, "case {i}: {}\n{}", mesh.center_distance, json());
            }
        }
        if let Some(c) = &m.carrier {
            carriers += 1;
            assert_eq!(c.mesh.open_edges(), 0, "case {i}: open mesh of the carrier\n{}", json());
            let (v, e) = (c.mesh.volume(), carrier_volume(&c.plan));
            assert!((v / e - 1.0).abs() < 0.03, "case {i}: volume of the carrier {v} instead of {e}\n{}", json());
        }
        if let Some(r) = &m.rollers {
            assert_eq!(r.mesh.open_edges(), 0, "case {i}: open mesh of the rollers\n{}", json());
            let (s, c) = (&r.plan, r.plan.chamfer);
            // a chamfer takes a ring with a triangular section away
            let ring = PI * (2.0 * s.radius - 2.0 * c / 3.0) * c * c / 2.0;
            let e = PI * (s.radius * s.radius * s.width + s.studs.hole * s.studs.hole * (s.seat + s.gap)) - 2.0 * ring;
            let v = r.mesh.volume();
            assert!((v / e - 1.0).abs() < 0.03, "case {i}: volume of a roller {v} instead of {e}\n{}", json());
        }
        for p in &m.bearing {
            let (set, name) = (m.plan.bearing.as_ref().unwrap(), p.plan.name());
            assert_eq!(p.mesh.open_edges(), 0, "case {i} {name}: open mesh\n{}", json());
            let e = if p.plan == BearingPart::Ball { 4.0 / 3.0 * PI * set.ball.powi(3) } else { turned_volume(&set.outline(p.plan)) };
            let v = p.mesh.volume();
            assert!((v / e - 1.0).abs() < 0.03, "case {i} {name}: volume {v} instead of {e}\n{}", json());
        }
        for p in &m.parts {
            assert_eq!(p.mesh.open_edges(), 0, "case {i} {}: open mesh\n{}", p.plan.name, json());
            if p.plan.gear.throat().is_some() {
                continue; // its volume does not follow from a profile
            }
            let (v, e) = (p.mesh.volume(), expected_volume(p));
            assert!((v / e - 1.0).abs() < 0.03, "case {i} {}: volume {v} instead of {e}\n{}", p.plan.name, json());
        }
        for mesh in m.plan.meshes.iter().filter(|mesh| mesh.interference.is_some()) {
            let d = mesh.interference.unwrap() / spec.common.module;
            if verbose && d > 5e-4 {
                println!("CLASH {d:.5} {} {:?}\n   {}", mesh.between, m.msg.warnings, json());
            }
        }
    }
    println!("{built} of {cases} built, {fitted} of them for a given center distance, {carriers} with a carrier, {worms} worm sets, {bevels} bevel sets, {cams} roller cams, {waves} strain wave gears");
    assert_eq!(defects, 0);
    assert!(built > 2 * cases / 5, "only {built} of {cases} random specs could be built");
}
