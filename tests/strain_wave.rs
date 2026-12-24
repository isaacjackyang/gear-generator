//! Strain wave gears: the teeth of the bent flexspline never reach into those of the circular spline, but many of
//! them touch these, all bodies are complete, parts in the way are reported, and all limits are explained.

use gear_gen::brep::{Curve, Edge, Solid, Surface};
use gear_gen::bspline::BSplineSurface;
use gear_gen::calc::{plan, Features, GearGeom, Plan};
use gear_gen::geom::*;
use gear_gen::model::{build_model, Format, Model};
use gear_gen::oval::Oval;
use gear_gen::params::*;
use gear_gen::profile::profile;
use gear_gen::strain_wave::{unbent, BearingPart, Cup};
use std::f64::consts::PI;

/// The settings of a set. Both kinds differ only in what bends the flexspline.
struct Parts<'a> {
    common: &'a mut Common,
    profile: &'a mut WaveProfile,
    flexspline: &'a mut Flexspline,
    ring: &'a mut CircularSpline,
    drive: Drive<'a>,
}

enum Drive<'a> {
    Cam(&'a mut WaveGenerator, &'a mut FlexBearing),
    Arm(&'a mut WaveArm, &'a mut ArmBearings),
}

impl Parts<'_> {
    /// The wave generator and its bearing, only of the usual kind.
    fn cam(&mut self) -> (&mut WaveGenerator, &mut FlexBearing) {
        let Drive::Cam(generator, bearing) = &mut self.drive else { unreachable!() };
        (generator, bearing)
    }

    /// The arm and its bearings, only of the simple kind.
    fn arm(&mut self) -> (&mut WaveArm, &mut ArmBearings) {
        let Drive::Arm(arm, bearings) = &mut self.drive else { unreachable!() };
        (arm, bearings)
    }
}

const KINDS: [AssemblyKind; 2] = [AssemblyKind::StrainWave, AssemblyKind::StrainWaveLite];

/// The example of a kind with changes.
fn set(kind: AssemblyKind, f: impl Fn(&mut Parts)) -> GearSpec {
    let mut s = example(kind);
    let common = &mut s.common;
    let mut parts = match &mut s.assembly {
        Assembly::StrainWave { profile, flexspline, circular_spline: ring, generator, bearing } => {
            Parts { common, profile, flexspline, ring, drive: Drive::Cam(generator, bearing) }
        }
        Assembly::StrainWaveLite { profile, flexspline, circular_spline: ring, arm, bearings } => {
            Parts { common, profile, flexspline, ring, drive: Drive::Arm(arm, bearings) }
        }
        _ => unreachable!(),
    };
    f(&mut parts);
    s
}

/// The same without holes and hubs, and without the flexible bearing.
fn plain(kind: AssemblyKind, f: impl Fn(&mut Parts)) -> GearSpec {
    set(kind, |p| {
        (p.flexspline.bolts.enabled, p.flexspline.bore.enabled, p.ring.bolts.enabled) = (false, false, false);
        p.flexspline.shoulder.enabled = false;
        match &mut p.drive {
            Drive::Cam(generator, bearing) => {
                (generator.bore.enabled, generator.hub_left.enabled, generator.set_screw.enabled) = (false, false, false);
                bearing.mode = FlexBearingMode::None;
            }
            Drive::Arm(arm, _) => {
                (arm.bore.enabled, arm.hub_left.enabled, arm.set_screw.enabled) = (false, false, false);
            }
        }
        f(p);
        p.common.face_width = 0.2 * p.common.module * p.flexspline.teeth as f64;
    })
}

fn oval(p: &Plan) -> &Oval {
    p.parts[0].gear.flex().unwrap().oval.as_ref().unwrap()
}

fn cup(p: &Plan) -> &Cup {
    let Features::Cup(cup) = &p.parts[0].features else { unreachable!() };
    cup
}

/// Outline of one tooth of the round flexspline or of one space of the circular spline.
fn tooth(g: &GearGeom, tol: f64) -> Vec<V3> {
    let p = profile(g, 1).unwrap();
    let mut out = Vec::new();
    for (i, s) in p.segs.iter().enumerate() {
        let end = p.verts.get(i + 1).copied().unwrap_or_else(|| s.at(1.0));
        out.extend(s.sample(p.verts[i], end, tol));
    }
    out
}

/// How the teeth of a plan work together while the wave generator makes half a turn.
struct Run {
    /// Deepest overlap [modules].
    overlap: f64,
    /// Share of the phases at which the flanks that carry the load are closer than 0.002 modules.
    touching: f64,
    /// Smallest distances [modules] between the tips of one gear and the roots of the other.
    clearance: [f64; 2],
    /// Smallest distance [modules] between the teeth at the phase 0.
    gap: f64,
}

fn run(p: &Plan) -> Run {
    let (ring, m) = (&p.parts[1].gear, p.parts[0].gear.mn);
    let flex = unbent(&p.parts[0]).unwrap().gear;
    let teeth = tooth(&flex, 2e-5 * m);
    // the half angle of the space at a radius
    let mut space: Vec<(f64, f64)> = tooth(ring, 2e-6 * m).into_iter().filter(|p| p.y > 0.0).map(|p| (p.xy_norm(), p.angle())).collect();
    space.sort_by(|a, b| a.0.total_cmp(&b.0).then(b.1.total_cmp(&a.1)));
    let half = |r: f64| {
        let i = space.partition_point(|p| p.0 < r).clamp(1, space.len() - 1);
        let (a, b) = (space[i - 1], space[i]);
        if b.0 - a.0 < 1e-12 * r { a.1.max(b.1) } else { a.1 + (b.1 - a.1) * (r - a.0) / (b.0 - a.0) }
    };
    let (z, oval) = (flex.z as f64, oval(p));
    let phases = 720;
    let mut out = Run { overlap: f64::MIN, touching: 0.0, clearance: [f64::MAX; 2], gap: f64::MAX };
    let root_gap = 0.5 * (oval.at(flex.rf, 0.0).xy_norm() + oval.at(flex.rf, PI / z).xy_norm());
    out.clearance[1] = (ring.ra - root_gap) / m;
    for i in 0..=phases {
        let phase = PI * (i as f64 / phases as f64 - 0.5);
        let mut nearest = f64::MAX;
        for q in &teeth {
            let q = oval.bend(q.rot_z(phase)).rot_z(-phase * z / (z + 2.0));
            let r = q.xy_norm();
            out.clearance[0] = out.clearance[0].min((ring.rf - r) / m);
            // the arcs of the roots belong to the neighbors as well
            if r <= ring.ra || q.angle().abs() > PI / (z + 2.0) {
                continue;
            }
            let gap = |side: f64| (half(r.min(ring.rf)) - side * q.angle()) * r / m;
            out.overlap = out.overlap.max(-gap(1.0)).max(-gap(-1.0));
            nearest = nearest.min(gap(1.0));
            if i == phases / 2 {
                out.gap = out.gap.min(gap(1.0)).min(gap(-1.0));
            }
        }
        if i < phases && nearest < 0.002 {
            out.touching += 1.0 / phases as f64;
        }
    }
    out
}

/// All at the same time, in the order of the specs.
fn run_all<'a>(specs: &'a [(String, GearSpec)]) -> Vec<Result<(Run, Plan), String>> {
    std::thread::scope(|s| {
        let check = |(what, spec): &'a (String, GearSpec)| {
            let p = plan(spec).map_err(|e| format!("{what}: {e}"))?;
            Ok((run(&p), p))
        };
        let threads: Vec<_> = specs.iter().map(|spec| s.spawn(move || check(spec))).collect();
        threads.into_iter().map(|t| t.join().unwrap()).collect()
    })
}

/// The teeth must not overlap, leave the space that was asked for, and touch about as often as stated.
fn check_teeth(what: &str, spec: &GearSpec, run: &Run, p: &Plan) {
    let profile = match &spec.assembly {
        Assembly::StrainWave { profile, .. } | Assembly::StrainWaveLite { profile, .. } => profile,
        _ => unreachable!(),
    };
    let (g, backlash) = (&p.parts[0].gear, spec.common.backlash / spec.common.module);
    let stated = 0.01 * p.meshes[0].wave.as_ref().unwrap().teeth_in_contact_percent;
    let Run { overlap, touching, clearance: [root, tip], gap } = *run;
    let json = || serde_json::to_string(spec).unwrap();
    let text = format!(
        "{what:40} z {:4} height {:.2} overlap {overlap:9.6} touching {touching:.3} (stated {stated:.3}) clearance {root:.4} {tip:.4} gap {gap:.4}",
        g.z,
        (g.ra - g.r) / g.mn
    );
    if std::env::var("GEAR_VERBOSE").is_ok() {
        println!("{text} backlash {backlash}");
    }
    // the flanks are exact to 1e-5 modules, but not to less than 1e-6 mm
    assert!(overlap < 2.0 * f64::max(1e-5, 1e-6 / g.mn) + 1e-5, "{text}\n{}", json());
    assert!(root > profile.clearance - 1e-6 && tip > profile.clearance - 1e-6, "{text}\n{}", json());
    // the space between the flanks on the long axis is the backlash, whose half lies on each side
    assert!(gap > 0.45 * backlash * g.alpha_t.cos() - 2e-5 && gap < 0.5 * backlash + 0.3, "{text} backlash {backlash}\n{}", json());
    if backlash == 0.0 {
        assert!((touching - stated).abs() < 0.04 && stated > 0.02, "{text}\n{}", json());
    }
}

#[test]
fn teeth_touch_but_never_overlap() {
    let mut specs = Vec::new();
    for kind in KINDS {
        let mut add = |what: String, spec: GearSpec| specs.push((format!("{} {what}", kind.key()), spec));
        add("example".into(), set(kind, |_| ()));
        for z in [10, 11, 14, 20, 33, 60, 101, 200, 321, 1000] {
            add("teeth".into(), plain(kind, |p| p.flexspline.teeth = z));
        }
        for (addendum, deflection) in [(0.3, 1.0), (0.5, 0.7), (0.7, 0.7), (0.8, 1.2), (0.9, 1.0), (0.95, 1.3), (0.7, 1.3), (0.4, 1.3)] {
            add("height".into(), set(kind, |p| (p.profile.addendum, p.profile.deflection) = (addendum, deflection)));
        }
        for angle in [15.0, 20.0, 25.0, 30.0] {
            for z in [24, 100] {
                let change = |p: &mut Parts| (p.profile.form, p.common.pressure_angle, p.flexspline.teeth) = (WaveForm::Involute, angle, z);
                add(format!("involute {angle}"), plain(kind, change));
            }
        }
        for backlash in [0.02, 0.1] {
            add("backlash".into(), set(kind, |p| p.common.backlash = backlash));
        }
    }
    for ((what, spec), result) in specs.iter().zip(run_all(&specs)) {
        let (run, p) = result.unwrap();
        check_teeth(what, spec, &run, &p);
    }
}

/// Small deterministic random generator (xorshift).
struct Rng(u64);

impl Rng {
    fn range(&mut self, a: f64, b: f64) -> f64 {
        self.0 ^= self.0 << 13;
        self.0 ^= self.0 >> 7;
        self.0 ^= self.0 << 17;
        a + (b - a) * (self.0 >> 11) as f64 / (1u64 << 53) as f64
    }
    fn pick<T: Copy>(&mut self, v: &[T]) -> T {
        v[self.range(0.0, v.len() as f64) as usize]
    }
}

/// `GEAR_CASES=2000 cargo test --release random_teeth` tries more of them, `GEAR_SEED=1` others.
#[test]
fn random_teeth_fit_together_or_are_refused_with_a_reason() {
    let number = |name: &str, usual: u64| std::env::var(name).ok().and_then(|s| s.parse().ok()).unwrap_or(usual);
    let mut rng = Rng(0x2545F4914F6CDD1D ^ number("GEAR_SEED", 0).wrapping_mul(0x9E3779B97F4A7C15));
    let specs: Vec<(String, GearSpec)> = (0..number("GEAR_CASES", 160))
        .map(|i| {
            let teeth = rng.pick(&[rng.0 as u32 % 30 + 10, rng.0 as u32 % 300 + 20]);
            let (form, module) = (rng.pick(&[WaveForm::S, WaveForm::S, WaveForm::Involute]), rng.pick(&[0.05, 0.3, 1.0, 8.0]));
            let [addendum, clearance, deflection, fillet, angle] =
                [(0.3, 0.95), (0.05, 0.5), (0.7, 1.3), (0.0, 0.6), (10.0, 35.0)].map(|(a, b)| rng.range(a, b));
            let backlash = rng.pick(&[0.0, 0.0, 0.03]) * module;
            // how thick the flexspline is has an influence as well, because its middle keeps its length
            let inner = module * teeth as f64 * rng.pick(&[0.0, 0.0, 0.9, 0.8]);
            let spec = plain(KINDS[i as usize % 2], |p| {
                *p.profile = WaveProfile { form, addendum, clearance, deflection, root_fillet: fillet };
                (p.common.module, p.common.backlash, p.common.pressure_angle) = (module, backlash, angle);
                (p.flexspline.teeth, p.flexspline.inner_diameter) = (teeth, inner);
            });
            (format!("{} {i} {form:?}", spec.assembly.kind().key()), spec)
        })
        .collect();
    let mut built = 0;
    for ((what, spec), result) in specs.iter().zip(run_all(&specs)) {
        match result {
            Ok((run, p)) => {
                built += 1;
                check_teeth(what, spec, &run, &p);
            }
            Err(e) => {
                let reasons = ["profile.", "flexspline.", "more teeth", "arm.", "bearing"];
                assert!(reasons.iter().any(|r| e.contains(r)) && !e.contains("internal"), "{e}\n{}", serde_json::to_string(spec).unwrap());
                if std::env::var("GEAR_VERBOSE").is_ok() {
                    println!("{e}");
                }
            }
        }
    }
    println!("{built} of {} built", specs.len());
    assert!(3 * built > specs.len(), "only {built} of {}", specs.len());
}

/// Without any given dimension every size gives a set in which nothing is in the way. Only for tiny ones there may be no room.
#[test]
fn automatic_dimensions_always_fit() {
    let mut specs = Vec::new();
    for kind in KINDS {
        for bottom in [FlexBottom::Cup, FlexBottom::Hat, FlexBottom::None] {
            for teeth in [10, 12, 16, 24, 40, 64, 100, 160, 320, 1000] {
                for module in [0.1, 0.5, 1.0, 2.5, 20.0] {
                    for (shoulder, width) in [(false, 0.2), (true, 0.2), (true, 0.05), (false, 0.4)] {
                        let mut spec = plain(kind, |p| {
                            (p.common.module, p.flexspline.teeth, p.flexspline.bottom) = (module, teeth, bottom);
                            p.flexspline.shoulder.enabled = shoulder && bottom != FlexBottom::None;
                            if let Drive::Cam(_, bearing) = &mut p.drive {
                                // the flexible bearing of very small sets has no room
                                bearing.mode = if teeth < 20 { FlexBearingMode::None } else { FlexBearingMode::Make };
                            }
                        });
                        spec.common.face_width = (width * module * teeth as f64).max(0.1);
                        specs.push((format!("{} {bottom:?} z {teeth} m {module} shoulder {shoulder} width {width}", kind.key()), spec));
                    }
                }
            }
        }
    }
    let threads = std::thread::available_parallelism().map_or(4, |n| n.get());
    std::thread::scope(|s| {
        for part in specs.chunks(specs.len().div_ceil(threads)) {
            s.spawn(move || {
                for (what, spec) in part {
                    let (Assembly::StrainWave { flexspline, .. } | Assembly::StrainWaveLite { flexspline, .. }) = &spec.assembly else {
                        unreachable!()
                    };
                    let tiny = spec.common.module * (flexspline.teeth as f64) < 10.0;
                    let p = match plan(spec) {
                        Err(_) if tiny => continue,
                        p => p.unwrap_or_else(|e| panic!("{what}: {e}")),
                    };
                    // small numbers of teeth are bent more than steel likes
                    let other: Vec<&String> = p.msg.warnings.iter().filter(|w| !w.contains("is strained by")).collect();
                    assert!(tiny || other.is_empty(), "{what}: {other:?}");
                    assert_eq!(p.ratio.as_ref().unwrap().1, 0.5 * p.parts[0].gear.z as f64);
                    assert!(p.parts[0].gear.z < 100 || p.msg.warnings.is_empty(), "{what}: {:?}", p.msg.warnings);
                }
            });
        }
    });
}

/// Only the thin wall is bent. A bottom that is so thick that it reaches down to where the wall is oval stays round, with all
/// its holes.
#[test]
fn a_thick_bottom_stays_round() {
    std::thread::scope(|s| {
        for kind in KINDS {
            for bottom in [FlexBottom::Cup, FlexBottom::Hat] {
                for (thickness, length) in [(16.0, 0.0), (22.0, 40.0), (30.0, 40.0), (1e6, 0.0)] {
                    s.spawn(move || {
                        for shoulder in [false, true] {
                            thick_bottom(kind, bottom, thickness, length, shoulder);
                        }
                    });
                }
            }
        }
    });
}

fn thick_bottom(kind: AssemblyKind, bottom: FlexBottom, thickness: f64, length: f64, shoulder: bool) {
    let what = format!("{} {bottom:?} {thickness} of {length}, shoulder {shoulder}", kind.key());
    let spec = set(kind, |p| {
        (p.flexspline.bottom, p.flexspline.shoulder.enabled) = (bottom, shoulder);
        (p.flexspline.flange_thickness, p.flexspline.length) = (thickness, length);
    });
    let m = build_model(&spec, None).unwrap_or_else(|e| panic!("{what}: {e}"));
    let part = &m.parts[0];
    assert_eq!(part.mesh.open_edges(), 0, "{what}");
    let c = cup(&m.plan);
    let (flange, low, bolts) = (c.flange.unwrap(), c.faces()[0], c.bolts.unwrap());
    // the lower face of the thick part, its edge that faces the wall, and the bolt holes in it
    let edge = if bottom == FlexBottom::Hat { flange.r[0] } else { flange.r[1] };
    let at_hole = |p: &V3| (0..bolts.count).any(|k| (*p - bolts.center(k)).xy_norm() < bolts.hole + 1e-6);
    let (around, on_it): (Vec<V3>, Vec<V3>) = points_between(part, [low, low]).into_iter().partition(at_hole);
    assert!(around.len() > 20 * bolts.count as usize, "{what}: {} points around the bolt holes", around.len());
    let near = on_it.iter().filter(|p| (p.xy_norm() - edge).abs() < 0.3).count();
    let round = on_it.iter().filter(|p| (p.xy_norm() - edge).abs() < 1e-9 * edge).count();
    assert!(near == round && round > 100, "{what}: {round} of {near} points at {edge}");
    // the exact edges are circles as well
    let circle = |e: &&Edge| matches!(&e.curve, Curve::Circle { center, radius, .. } if center.z == low && (radius - edge).abs() < 1e-12 * edge);
    assert_eq!(part.solid.edges.iter().filter(circle).count(), 4, "{what}");
}

/// How far a curve is away from the nearest border of a surface with the same parameter.
fn off_the_border(surface: &BSplineSurface, [from, to]: [f64; 2], curve: impl Fn(f64) -> V3) -> f64 {
    let [u, v] = [&surface.ku, &surface.kv].map(|k| [k[0], k[k.len() - 1]]);
    let borders: [(_, &dyn Fn(f64) -> V3); 4] = [
        (u, &|t| surface.eval(t, v[0])),
        (u, &|t| surface.eval(t, v[1])),
        (v, &|t| surface.eval(u[0], t)),
        (v, &|t| surface.eval(u[1], t)),
    ];
    let same = borders.iter().filter(|(range, _)| (range[0] - from).abs().max((range[1] - to).abs()) < 1e-12);
    let far = |at: &dyn Fn(f64) -> V3| (0..=100).map(|i| from + (to - from) * i as f64 / 100.0).map(|t| curve(t).dist(at(t))).fold(0.0, f64::max);
    same.map(|(_, at)| far(*at)).fold(f64::MAX, f64::min)
}

/// CAD programs allow 1e-7 mm between an edge and the faces that meet there, however large the gear is, and they look for
/// the edge at the place with the same parameter. So all edges of bent faces are borders of their surfaces, whose parameter
/// is the angle, as that of a circle.
#[test]
fn edges_of_bent_faces_are_the_borders_of_their_surfaces() {
    let check = |what: &str, solid: &Solid| {
        let (mut circles, mut splines) = (0, 0);
        for f in &solid.faces {
            let Surface::BSpline(surface) = &f.surface else { continue };
            for (e, _) in f.loops.iter().flatten() {
                let edge = &solid.edges[*e];
                let (off, allowed) = match &edge.curve {
                    Curve::Line => continue,
                    Curve::Circle { center, axis, xdir, radius } => {
                        circles += 1;
                        let side = axis.cross(*xdir);
                        let angle = |v: usize| (solid.vertices[v] - *center).dot(side).atan2((solid.vertices[v] - *center).dot(*xdir));
                        let from = angle(edge.v0).rem_euclid(2.0 * PI) % (2.0 * PI - 1e-9);
                        let to = from + (angle(edge.v1) - from).rem_euclid(2.0 * PI);
                        (off_the_border(surface, [from, to], |t| *center + (*xdir * t.cos() + side * t.sin()) * *radius), 2e-8)
                    }
                    Curve::BSpline(c) => {
                        splines += 1;
                        (off_the_border(surface, c.domain().into(), |t| c.eval(t)), 1e-10)
                    }
                };
                assert!(off < allowed, "{what}: an edge is {off:e} mm beside its surface, {:?}", edge.curve);
            }
        }
        [circles, splines]
    };
    std::thread::scope(|s| {
        for kind in KINDS {
            for (bottom, shoulder) in [(FlexBottom::Cup, false), (FlexBottom::Cup, true), (FlexBottom::Hat, true), (FlexBottom::None, false)] {
                s.spawn(move || {
                    // a diameter of one meter
                    let spec = set(kind, |p| {
                        (p.common.module, p.common.face_width) = (10.0, 100.0);
                        (p.flexspline.teeth, p.flexspline.bottom, p.flexspline.shoulder.enabled) = (100, bottom, shoulder);
                    });
                    let m = build_model(&spec, Some(0.5)).unwrap();
                    let what = format!("{} {bottom:?}, shoulder {shoulder}", kind.key());
                    let [circles, splines] = check(&format!("{what}, flexspline"), &m.parts[0].solid);
                    // the wall becomes round where the bottom begins
                    assert!(circles == if bottom == FlexBottom::None { 0 } else { 8 } && splines > 100, "{what}: {circles} and {splines}");
                    if kind == AssemblyKind::StrainWave {
                        assert!(check(&format!("{what}, wave generator"), &m.parts[2].solid)[1] >= 8);
                        for race in m.bearing.iter().filter(|p| p.plan != BearingPart::Ball) {
                            assert!(check(&format!("{what}, {:?} race", race.plan), &race.solid)[1] >= 8);
                        }
                    }
                });
            }
        }
    });
}

/// Points of a mesh between two heights in the assembly.
fn points_between(part: &gear_gen::model::Part, z: [f64; 2]) -> Vec<V3> {
    let all = part.mesh.faces.iter().flat_map(|f| &f.pts).map(|p| part.plan.place.apply(*p));
    all.filter(|p| p.z > z[0] - 1e-9 && p.z < z[1] + 1e-9).collect()
}

/// The edge of the hole at the open end of the bent flexspline.
fn edge_of_the_hole(m: &Model) -> Vec<V3> {
    let far = cup(&m.plan).inner + oval(&m.plan).lift() + 1e-6;
    let mut points = points_between(&m.parts[0], [0.0; 2]);
    points.retain(|p| p.xy_norm() < far);
    points
}

/// Radius of a line around the axis at the direction of a point.
fn radius_at(line: &[(f64, f64)], p: V3) -> f64 {
    let angle = p.angle();
    let i = line.partition_point(|q| q.0 < angle);
    let (a, b) = (line[(i + line.len() - 1) % line.len()], line[i % line.len()]);
    let step = (b.0 - a.0).rem_euclid(2.0 * PI);
    a.1 + (b.1 - a.1) * (angle - a.0).rem_euclid(2.0 * PI) / step.max(1e-12)
}

#[test]
fn the_flexspline_lies_on_what_bends_it() {
    // ---- on the whole flexible bearing, or on the whole wave generator
    for mode in [FlexBearingMode::Make, FlexBearingMode::None] {
        let m = build_model(&set(AssemblyKind::StrainWave, |p| p.cam().1.mode = mode), Some(0.001)).unwrap();
        let (z, outside) = match m.bearing.iter().find(|p| p.plan == BearingPart::Outer) {
            Some(race) => {
                let b = m.plan.bearing.as_ref().unwrap();
                ([b.z, b.z + b.width], race.mesh.faces.iter().flat_map(|f| &f.pts).copied().collect::<Vec<V3>>())
            }
            None => {
                let part = &m.parts[2];
                let z = [part.plan.place.z, part.plan.place.z + part.plan.gear.face_width];
                (z, points_between(part, z))
            }
        };
        let mut hole: Vec<(f64, f64)> = edge_of_the_hole(&m).iter().map(|p| (p.angle(), p.xy_norm())).collect();
        hole.sort_by(|a, b| a.0.total_cmp(&b.0));
        assert!(z[0] >= 0.0 && z[1] <= 8.0 + 1e-9 && hole.len() > 100, "{mode:?} {z:?}");
        let gaps: Vec<f64> = outside.iter().map(|p| radius_at(&hole, *p) - p.xy_norm()).collect();
        let smallest = gaps.iter().copied().fold(f64::MAX, f64::min);
        assert!(smallest > -0.002, "{mode:?}: {smallest}");
        // all around it, on the long axis as well as on the short one
        for side in 0..8 {
            let near = |p: &V3| (p.angle() - PI * (0.25 * side as f64 - 1.0)).abs() < 0.2;
            let gap = outside.iter().zip(&gaps).filter(|(p, _)| near(p)).map(|(_, g)| g.abs()).fold(f64::MAX, f64::min);
            assert!(gap < 0.002, "{mode:?} side {side}: {gap}");
        }
    }

    // ---- on two ordinary bearings, which it touches only at the ends of the long axis
    for (z, bottom, size) in [(60, FlexBottom::Cup, [0.0; 3]), (100, FlexBottom::Hat, [0.0, 38.0, 0.0]), (31, FlexBottom::None, [0.0; 3])] {
        let spec = plain(AssemblyKind::StrainWaveLite, |p| {
            (p.flexspline.teeth, p.flexspline.bottom) = (z, bottom);
            let b = p.arm().1;
            [b.inner_diameter, b.outer_diameter, b.width] = size;
        });
        let m = build_model(&spec, Some(0.001)).unwrap();
        let b = m.plan.bearing.as_ref().unwrap();
        assert!(m.bearing.len() == 3 && b.units() == 2);
        let hole = edge_of_the_hole(&m);
        for unit in 0..2 {
            let axis = b.axis(unit);
            let nearest = hole.iter().map(|p| ((p.with_z(0.0) - axis).xy_norm(), *p)).min_by(|a, b| a.0.total_cmp(&b.0)).unwrap();
            assert!(nearest.0 > b.outer - 1e-6 && nearest.0 < b.outer + 0.001 && nearest.1.y.abs() < 0.02 * b.outer, "z {z}: {nearest:?} from {axis:?}, {}", b.outer);
            // beside the long axis there is a gap
            let beside = hole.iter().filter(|p| (**p - axis).y.abs() > 0.3 * b.outer).map(|p| (p.with_z(0.0) - axis).xy_norm() - b.outer);
            assert!(beside.fold(f64::MAX, f64::min) > 1e-3 * b.outer, "z {z}");
        }
        // the bearings do not touch each other, and the arm touches neither the flexspline nor the outer races
        let mesh = m.plan.meshes[0].wave.as_ref().unwrap();
        assert!(mesh.bearing_gap.unwrap() >= 0.1 && (mesh.bearing_distance.unwrap() - 2.0 * b.apart).abs() < 1e-12);
        let arm = &m.parts[2];
        for p in arm.mesh.faces.iter().flat_map(|f| &f.pts).map(|p| arm.plan.place.apply(*p)) {
            let axis = if p.x > 0.0 { b.axis(0) } else { b.axis(1) };
            let r = (p.with_z(0.0) - axis).xy_norm();
            assert!(p.z < b.z - 1e-3 || r < b.shoulders()[1], "z {z}: {p:?} touches an outer race");
        }
    }
}

#[test]
fn files_have_every_part_in_its_place() {
    let dir = std::env::temp_dir().join(format!("gear-gen-strain-wave-{}", std::process::id()));
    for (kind, driven) in KINDS.into_iter().zip(["wave_generator", "arm"]) {
        let m: Model = build_model(&set(kind, |_| ()), None).unwrap();
        let export = |name: &str, format: Format, separate: bool| m.export(&dir.join(name), format, separate).unwrap();
        let b = m.plan.bearing.as_ref().unwrap();
        // one solid of each part, used as often as necessary
        let text = std::fs::read_to_string(&export("all.step", Format::Step, false)[0]).unwrap();
        let uses = 3 + b.units() as usize * (2 + b.count as usize);
        assert_eq!((text.matches("MANIFOLD_SOLID_BREP").count(), text.matches("NEXT_ASSEMBLY_USAGE_OCCURRENCE").count()), (6, uses));
        let files = export("one.step", Format::Step, true);
        let names: Vec<String> = files.iter().map(|f| f.file_name().unwrap().to_str().unwrap().to_string()).collect();
        assert_eq!(names, ["flexspline", "circular_spline", driven, "bearing_inner", "bearing_outer", "ball"].map(|n| format!("one_{n}.step")));

        // the flexspline is bent in the assembly, but it is made round
        let size = |file: &std::path::Path| {
            let bytes = std::fs::read(file).unwrap();
            let number = |i: usize| f32::from_le_bytes(bytes[i..i + 4].try_into().unwrap()) as f64;
            let corners = (0..(bytes.len() - 84) / 50).flat_map(|t| (0..3).map(move |c| 84 + 50 * t + 12 + 12 * c));
            let points: Vec<[f64; 2]> = corners.map(|i| [number(i), number(i + 4)]).collect();
            [0, 1].map(|k| points.iter().map(|p| p[k]).fold(f64::MIN, f64::max))
        };
        let g = &m.plan.parts[0].gear;
        let round = size(&export("one.stl", Format::Stl, true)[0]);
        assert!(round.iter().all(|r| (r - g.ra).abs() < 0.02), "{round:?} instead of {}", g.ra);
        let (lo, hi) = m.parts[0].mesh.bbox();
        let far = oval(&m.plan).at(g.ra, 0.0).x;
        assert!((hi.x - far).abs() < 0.005 && lo.x < -far + 0.01 && hi.y < g.ra - 0.3 * g.mn, "{lo:?} {hi:?} {far}");
        // the round one can also be had alone, the very same as among the separate files
        for format in [Format::Step, Format::Stl] {
            let name = format!("one_flexspline.{}", format.ext());
            let among = std::fs::read(&export(&format!("one.{}", format.ext()), format, true)[0]).unwrap();
            std::fs::remove_dir_all(&dir).unwrap();
            let alone = m.export_round_flexspline(&dir.join(&name), format).unwrap();
            assert_eq!(alone, [dir.join(&name)]);
            assert_eq!(std::fs::read_dir(&dir).unwrap().count(), 1);
            let alone = std::fs::read(&alone[0]).unwrap();
            // the header of a STEP file may contain the time
            let data = |b: &[u8]| match format {
                Format::Step => String::from_utf8_lossy(b).split_once("DATA;").unwrap().1.as_bytes().to_vec(),
                Format::Stl => b.to_vec(),
            };
            assert!(data(&alone) == data(&among), "{kind:?} {format:?}");
        }
        // which does not change its volume
        let made = m.as_made("flexspline").unwrap().unwrap();
        let q = made.1.volume() / m.parts[0].mesh.volume();
        assert!((q - 1.0).abs() < 1e-3, "{q}");
    }
    std::fs::remove_dir_all(&dir).unwrap();
}

#[test]
fn only_strain_wave_gears_have_a_flexspline_to_export() {
    let file = std::env::temp_dir().join(format!("gear-gen-no-flexspline-{}.step", std::process::id()));
    let e = build_model(&example(AssemblyKind::Pair), None).unwrap().export_round_flexspline(&file, Format::Step).unwrap_err();
    assert!(e.contains("have a flexspline") && !file.exists(), "{e}");
}

#[test]
fn the_ratio_follows_from_the_teeth() {
    for kind in KINDS {
        let s = plain(kind, |p| p.flexspline.teeth = 120);
        let p = plan(&s).unwrap();
        assert_eq!((p.parts[0].gear.z, p.parts[1].gear.z, p.ratio.as_ref().unwrap().1), (120, 122, 60.0));
        assert_eq!(p.meshes[0].wave.as_ref().unwrap().ratio_with_fixed_flexspline, 61.0);
        // helix angle, chamfers and the tooth heights of usual gears mean nothing here
        let mut other = s.clone();
        let c = Common { helix_angle: 80.0, herringbone: true, addendum_coef: 9.0, dedendum_coef: 9.0, root_fillet_coef: 9.0, ..other.common };
        other.common = c;
        let (a, b) = (build_model(&s, None).unwrap(), build_model(&other, None).unwrap());
        for (a, b) in a.parts.iter().zip(&b.parts) {
            assert_eq!(a.mesh.volume(), b.mesh.volume());
        }
        let ignored = |m: &Model| m.report().notes.iter().filter(|n| n.contains("only use module, face_width and backlash")).count();
        assert_eq!((ignored(&a), ignored(&b)), (0, 1), "{:?}", b.report().notes);
    }
}

/// The spec with another number at a place, and whether that is a whole one.
fn with_number(spec: &GearSpec, field: &str, v: f64) -> (GearSpec, bool) {
    let mut json = serde_json::to_value(spec).unwrap();
    let place = json.pointer_mut(&format!("/{}", field.replace('.', "/"))).unwrap_or_else(|| panic!("{field}?"));
    let whole = place.is_u64();
    *place = if whole { serde_json::json!(v as u64) } else { serde_json::json!(v) };
    (serde_json::from_value(json).unwrap(), whole)
}

/// Whenever a value is refused, the message states one that can be used, and one that is a bit beyond it is refused as well.
fn check_limit(spec: &GearSpec, field: &str, bad: f64) -> Result<f64, String> {
    let try_with = |v: f64| {
        let (spec, whole) = with_number(spec, field, v);
        // hubs, shafts and screws are checked when the solids are built
        (build_model(&spec, None).map(|_| ()), whole)
    };
    let (Err(e), whole) = try_with(bad) else { return Err(format!("{field} = {bad} is accepted")) };
    let numbers = e.split(|c: char| !(c.is_ascii_digit() || c == '.')).filter_map(|t| t.trim_end_matches('.').parse::<f64>().ok());
    let step = |v: f64| if whole { 1.0 } else { (bad - v).abs().min(0.02) };
    let mut tried = String::new();
    for v in numbers.filter(|v| *v != 0.0 && *v != bad) {
        match (try_with(v).0, try_with(v + (bad - v).signum() * step(v)).0) {
            (Ok(()), Err(_)) => return Ok(v),
            (Ok(()), Ok(())) => tried += &format!("\n    {v} is not the limit"),
            (Err(e), _) => tried += &format!("\n    {v}: {e}"),
        }
    }
    Err(format!("{field} = {bad}: no usable limit in: {e}{tried}"))
}

#[test]
fn stated_limits_can_be_used() {
    use AssemblyKind::{StrainWave, StrainWaveLite};
    let mut cases: Vec<(GearSpec, &str, f64, Option<f64>)> = Vec::new();
    let shaft = |d: f64| vec![ShaftStep { diameter: d, length: 5.0 }];
    for kind in KINDS {
        let whole = set(kind, |_| ());
        let bare = plain(kind, |_| ());
        let hat = set(kind, |p| p.flexspline.bottom = FlexBottom::Hat);
        let bare_hat = plain(kind, |p| p.flexspline.bottom = FlexBottom::Hat);
        let involute = plain(kind, |p| p.profile.form = WaveForm::Involute);
        let high = plain(kind, |p| p.profile.deflection = 1.3);
        for (field, bad, expected) in [
            ("common.module", 0.01, 0.05),
            ("common.face_width", 0.05, 0.1),
            ("common.backlash", 5.0, bare.common.module),
            ("assembly.flexspline.teeth", 5.0, 10.0),
            ("assembly.profile.addendum", 0.1, 0.3),
            ("assembly.profile.clearance", 0.01, 0.05),
            ("assembly.profile.clearance", 0.9, 0.5),
            ("assembly.profile.deflection", 0.5, 0.7),
            ("assembly.profile.deflection", 2.0, 1.3),
            ("assembly.profile.root_fillet", 0.9, 0.6),
            ("assembly.circular_spline.width", 0.01, 0.1),
        ] {
            // which fits for thin gears only without everything else
            cases.push((bare.clone(), field, bad, Some(expected)));
        }
        cases.push((involute, "common.pressure_angle", 2.0, Some(5.0)));
        cases.push((high, "assembly.profile.addendum", 2.0, Some(0.95)));
        // larger ones could not be as thick as that, because their teeth would be moved sideways too much
        let small = plain(kind, |p| (p.flexspline.teeth, p.profile.addendum, p.profile.deflection) = (12, 0.3, 0.8));
        cases.push((small, "assembly.flexspline.inner_diameter", if kind == StrainWave { 0.5 } else { 3.0 }, None));
        cases.push((plain(kind, |p| p.profile.deflection = 0.8), "assembly.profile.addendum", 0.95, None));
        for (field, bad) in [
            ("flexspline.inner_diameter", 500.0),
            ("flexspline.wall_thickness", 0.01),
            ("flexspline.wall_thickness", 20.0),
            ("flexspline.length", 5.0),
            ("flexspline.bottom_thickness", 0.01),
            ("flexspline.bottom_thickness", 50.0),
            ("flexspline.fillet", 0.001),
            ("flexspline.fillet", 50.0),
            ("flexspline.flange_diameter", 200.0),
            ("flexspline.flange_thickness", 0.1),
            ("circular_spline.outer_diameter", 40.0),
            ("circular_spline.bolts.circle_diameter", 40.0),
            ("circular_spline.bolts.circle_diameter", 200.0),
        ] {
            let field: &'static str = Box::leak(format!("assembly.{field}").into_boxed_str());
            cases.push((bare.clone(), field, bad, None));
            if field.contains("circular_spline.bolts") {
                cases.last_mut().unwrap().0 = whole.clone();
            }
        }
        // ---- the shoulder, with and without holes in it
        for spec in [&whole, &hat] {
            for (field, bad) in [
                ("flexspline.shoulder.length", 0.001),
                ("flexspline.shoulder.spacer.diameter", 1.0),
                ("flexspline.shoulder.spacer.height", 0.001),
                ("flexspline.bolts.circle_diameter", 2.0),
                ("flexspline.bolts.circle_diameter", 500.0),
                ("flexspline.bolts.count", 0.0),
            ] {
                let field: &'static str = Box::leak(format!("assembly.{field}").into_boxed_str());
                cases.push((spec.clone(), field, bad, None));
            }
        }
        let with = |f: &dyn Fn(&mut Flexspline)| {
            set(kind, |p| {
                p.flexspline.bolts.enabled = false;
                f(p.flexspline);
            })
        };
        cases.push((with(&|_| ()), "assembly.flexspline.shoulder.diameter", 500.0, None));
        cases.push((with(&|f| f.bore.enabled = false), "assembly.flexspline.flange_diameter", 0.1, None));
        cases.push((with(&|f| f.flange_diameter = 28.0), "assembly.flexspline.shoulder.diameter", 500.0, None));
        cases.push((with(&|f| f.flange_diameter = 28.0), "assembly.flexspline.shoulder.spacer.diameter", 500.0, None));
        cases.push((with(&|_| ()), "assembly.flexspline.bore.size", 500.0, None));
        // a thick bottom close to a wall that is still oval beside it
        for (bottom, field, size) in [(FlexBottom::Cup, "flange_diameter", 1000.0), (FlexBottom::Hat, "flange_width", 1000.0)] {
            for length in [0.0, 20.0] {
                let wide = plain(kind, |p| {
                    (p.common.module, p.common.face_width) = (1.0, 3.0);
                    (p.flexspline.teeth, p.flexspline.bottom, p.flexspline.fillet, p.flexspline.length) = (20, bottom, 0.02, length);
                    p.flexspline.flange_diameter = if bottom == FlexBottom::Hat { 40.0 } else { 0.0 };
                });
                // as close to the wall as possible
                let path = format!("assembly.flexspline.{field}");
                let narrow = with_number(&wide, &path, check_limit(&wide, &path, size).unwrap()).0;
                cases.push((narrow, "assembly.flexspline.flange_thickness", 500.0, None));
            }
        }
        cases.push((bare_hat.clone(), "assembly.flexspline.flange_width", 0.001, None));
        cases.push((bare_hat.clone(), "assembly.flexspline.flange_diameter", 5.0, None));
        let solid = |f: &mut Flexspline| f.bore.enabled = false;
        cases.push((with(&solid), "assembly.flexspline.shoulder.diameter", 0.001, Some(0.01)));
        cases.push((with(&|f| f.bottom = FlexBottom::Hat), "assembly.flexspline.shoulder.diameter", 0.001, None));
        cases.push((with(&|f| f.bottom = FlexBottom::Hat), "assembly.flexspline.flange_width", 0.5, None));
        cases.push((set(kind, |p| (p.flexspline.bottom, p.flexspline.flange_diameter) = (FlexBottom::Hat, 110.0)), "assembly.flexspline.flange_width", 500.0, None));
        cases.push((hat.clone(), "assembly.flexspline.flange_diameter", 5.0, None));
        // ---- the shaft on a bottom without a shoulder and the bore through it
        let turned = plain(kind, |p| p.flexspline.shaft = shaft(6.0));
        cases.push((turned.clone(), "assembly.flexspline.shaft.0.diameter", 500.0, None));
        let drilled = plain(kind, |p| (p.flexspline.shaft, p.flexspline.bore.enabled, p.flexspline.bore.size) = (shaft(12.0), true, 2.0));
        cases.push((drilled, "assembly.flexspline.bore.size", 11.9, None));
    }
    let cam = set(StrainWave, |p| p.cam().0.hub_left.length = 30.0);
    for (field, bad) in [
        ("generator.width", 0.01),
        ("bearing.inner_diameter", 300.0),
        ("bearing.width", 0.5),
        ("bearing.ball_diameter", 0.001),
        ("bearing.ball_diameter", 50.0),
        ("bearing.ball_count", 2.0),
        ("bearing.ball_count", 500.0),
        ("generator.bore.size", 60.0),
        ("generator.set_screw.diameter", 60.0),
    ] {
        cases.push((cam.clone(), Box::leak(format!("assembly.{field}").into_boxed_str()), bad, None));
    }
    let thin = plain(StrainWave, |p| p.cam().1.mode = FlexBearingMode::Make);
    cases.push((thin, "assembly.bearing.inner_diameter", 2.0, None));
    let arm = plain(StrainWaveLite, |_| ());
    for (field, bad) in [
        ("arm.length", 5.0),
        ("arm.width", 0.5),
        ("arm.thickness", 0.001),
        ("arm.seat_diameter", 0.001),
        ("arm.seat_diameter", 90.0),
        ("arm.pin_length", 0.001),
        ("arm.spacer.diameter", 1.0),
        ("arm.spacer.diameter", 90.0),
        ("arm.spacer.height", 0.001),
        ("bearings.inner_diameter", 0.001),
        ("bearings.inner_diameter", 90.0),
        ("bearings.outer_diameter", 0.1),
        ("bearings.outer_diameter", 90.0),
        ("bearings.width", 0.01),
    ] {
        cases.push((arm.clone(), Box::leak(format!("assembly.{field}").into_boxed_str()), bad, None));
    }
    cases.push((set(StrainWaveLite, |_| ()), "assembly.arm.bore.size", 90.0, None));
    let holes = plain(StrainWaveLite, |p| (p.arm().0.shape, p.arm().0.seat) = (ArmShape::Disc, Seat::Hole));
    cases.push((holes.clone(), "assembly.arm.seat_diameter", 90.0, None));
    cases.push((holes, "assembly.arm.length", 5.0, None));

    let threads = std::thread::available_parallelism().map_or(4, |n| n.get());
    let wrong: Vec<String> = std::thread::scope(|s| {
        let check = |part: &[(GearSpec, &str, f64, Option<f64>)]| {
            let mut wrong = Vec::new();
            for (spec, field, bad, expected) in part {
                match check_limit(spec, field, *bad) {
                    Ok(v) if expected.is_none_or(|e| (v - e).abs() < 1e-9) => {
                        if std::env::var("GEAR_VERBOSE").is_ok() {
                            println!("{} {field} = {bad}: {v}", spec.assembly.kind().key());
                        }
                    }
                    other => wrong.push(format!("{}: {other:?} instead of {expected:?}", spec.assembly.kind().key())),
                }
            }
            wrong
        };
        let jobs: Vec<_> = cases.chunks(cases.len().div_ceil(2 * threads)).map(|part| s.spawn(move || check(part))).collect();
        jobs.into_iter().flat_map(|j| j.join().unwrap()).collect()
    });
    assert!(wrong.is_empty(), "{} of {}:\n{}", wrong.len(), cases.len(), wrong.join("\n"));
}

/// The shoulder of a plan with its warnings.
fn shoulder(spec: &GearSpec) -> (gear_gen::strain_wave::ShoulderPlan, Vec<String>) {
    let p = plan(spec).unwrap();
    (cup(&p).shoulder.unwrap(), p.msg.warnings.iter().filter(|w| !w.contains("is strained by")).cloned().collect())
}

#[test]
fn the_shoulder_fits_a_bearing() {
    let near = |a: f64, b: f64| (a - b).abs() < 1e-9;
    for (kind, bottom, bearing, ring, flange, holes) in [
        (AssemblyKind::StrainWave, FlexBottom::Cup, [25.0, 37.0, 7.0], [28.0, 0.7], 30.0, 18.5),
        (AssemblyKind::StrainWaveLite, FlexBottom::Cup, [30.0, 42.0, 7.0], [33.0, 0.7], 36.0, 21.0),
        (AssemblyKind::StrainWave, FlexBottom::Hat, [80.0, 100.0, 10.0], [85.0, 1.0], 85.0, 76.2),
        (AssemblyKind::StrainWaveLite, FlexBottom::Hat, [95.0, 120.0, 13.0], [101.3, 1.3], 101.3, 90.9),
    ] {
        let what = format!("{} {bottom:?}", kind.key());
        let spec = set(kind, |p| p.flexspline.bottom = bottom);
        let m = build_model(&spec, None).unwrap();
        let c = cup(&m.plan);
        let s = c.shoulder.unwrap();
        assert_eq!(s.bearing, Some(bearing), "{what}");
        assert!(near(2.0 * s.r, bearing[0]) && near(s.length, bearing[2]), "{what}: {s:?}");
        let [r, height] = s.spacer.unwrap();
        assert!(near(2.0 * r, ring[0]) && near(height, ring[1]), "{what}: {s:?}");
        // the raised ring touches the inner race, but not the outer one, and stands on the thick part
        assert!(2.0 * r > bearing[0] && 2.0 * r < 0.5 * (bearing[0] + bearing[1]) && r <= c.flange.unwrap().r[1]);
        assert!(near(2.0 * c.flange.unwrap().r[1], flange), "{what}: {:?}", c.flange);
        // the bolts go through all of it
        let bolts = c.bolts.unwrap();
        assert!(near(2.0 * bolts.circle, holes) && bolts.circle + bolts.hole < s.r, "{what}: {bolts:?}");
        let (lo, hi) = m.parts[0].mesh.bbox();
        assert!(near(hi.z - lo.z, c.length + height + bearing[2]) && near(c.bolt_ends()[1], hi.z), "{what}: {hi:?}");

        // ---- it is on the outer side, and all that is added are the ring and the shoulder
        let without = build_model(&set(kind, |p| {
            (p.flexspline.bottom, p.flexspline.shoulder.enabled) = (bottom, false);
            p.flexspline.flange_diameter = flange;
            if bottom == FlexBottom::Hat {
                p.flexspline.flange_width = 0.5 * flange - c.flange.unwrap().r[0];
            }
            p.flexspline.bolts.circle_diameter = holes;
            p.flexspline.length = c.length;
        }), None)
        .unwrap();
        let area = |r: f64| PI * r * r;
        let inner = if bottom == FlexBottom::Hat { area(c.flange.unwrap().r[0]) } else { area(6.0) };
        let plus = (area(r) - inner) * height + (area(s.r) - inner) * s.length - 6.0 * area(bolts.hole) * (height + s.length);
        let found = m.parts[0].mesh.volume() - without.parts[0].mesh.volume();
        assert!((found / plus - 1.0).abs() < 0.002, "{what}: {found} instead of {plus}");

        // ---- the report names the bearing
        let report = m.report();
        let json = serde_json::to_value(&report.parts[0]).unwrap();
        assert_eq!(json["shoulder_bearing"].as_str(), gear_gen::strain_wave::standard_name(bearing), "{what}");
        assert_eq!([&json["shoulder_diameter"], &json["spacer_diameter"]].map(|v| v.as_f64().unwrap()), [bearing[0], ring[0]]);
        assert!(report.warnings.iter().all(|w| w.contains("is strained by")), "{what}: {:?}", report.warnings);
    }
}

#[test]
fn tiny_balls_are_pointed_out() {
    let warnings = |inner: f64, mode: FlexBearingMode| {
        let spec = set(AssemblyKind::StrainWave, |p| {
            let (_, bearing) = p.cam();
            (bearing.inner_diameter, bearing.mode) = (inner, mode);
        });
        let report = build_model(&spec, None).unwrap().report();
        report.warnings.iter().filter(|w| w.contains("hard to get")).count()
    };
    assert_eq!(warnings(0.0, FlexBearingMode::Make), 0);
    assert_eq!(warnings(47.3, FlexBearingMode::Make), 1);
    // only of the bearings that are made
    assert_eq!(warnings(47.3, FlexBearingMode::Reserve), 0);
}

#[test]
fn shoulders_of_other_sizes() {
    for kind in KINDS {
        let with = |f: &dyn Fn(&mut Flexspline)| set(kind, |p| f(p.flexspline));
        // ---- a given hole of a bearing gives its width; with another width it is another bearing or none
        for (diameter, length, expected) in [
            (20.0, 0.0, Some([20.0, 32.0, 7.0])),
            (20.0, 12.0, Some([20.0, 42.0, 12.0])),
            (20.0, 30.0, None),
            (20.0, 2.0, None),
            (21.0, 0.0, None),
        ] {
            let (s, warnings) = shoulder(&with(&|f| (f.shoulder.diameter, f.shoulder.length) = (diameter, length)));
            if expected.is_some() {
                assert_eq!(s.bearing, expected, "{diameter} x {length}");
            } else {
                assert!(s.bearing.is_none_or(|b| b[0] == diameter && b[2] <= length), "{diameter} x {length}: {:?}", s.bearing);
            }
            assert_eq!((2.0 * s.r, if length > 0.0 { s.length } else { 0.0 }), (diameter, length));
            assert!(warnings.is_empty(), "{diameter} x {length}: {warnings:?}");
        }

        // ---- there is no room for holes in a small one: the bearing covers them, but the message helps
        let (s, warnings) = shoulder(&with(&|f| f.shoulder.diameter = 15.0));
        assert!(warnings.len() == 1 && warnings[0].contains("the bearing covers them"), "{warnings:?}");
        let least: f64 = warnings[0].rsplit("at least ").next().unwrap().trim_end_matches(')').parse().unwrap();
        assert!(least > 2.0 * s.r);
        for (diameter, through) in [(least, true), (least - 0.05, false)] {
            let p = plan(&with(&|f| f.shoulder.diameter = diameter)).unwrap();
            assert_eq!(cup(&p).bolts.unwrap().circle < 0.5 * diameter, through, "{least}");
        }

        // ---- without a ring it stands on the bottom itself, which the bearing would touch
        let spec = with(&|f| f.shoulder.spacer.enabled = false);
        let p = plan(&spec).unwrap();
        assert!(cup(&p).shoulder.unwrap().spacer.is_none() && p.msg.notes.iter().any(|n| n.contains("no raised ring")), "{:?}", p.msg.notes);
        // ---- a ring that is too large rubs against the outer race
        let (_, warnings) = shoulder(&with(&|f| (f.shoulder.diameter, f.shoulder.spacer.diameter) = (20.0, 27.0)));
        assert!(warnings.len() == 1 && warnings[0].contains("at most 26)"), "{warnings:?}");
        let (_, warnings) = shoulder(&with(&|f| (f.shoulder.diameter, f.shoulder.spacer.diameter) = (20.0, 26.0)));
        assert!(warnings.is_empty(), "{warnings:?}");

        // ---- the output shaft goes on behind it; a thicker one keeps the bearing away
        for (d, wrong) in [(18.0, false), (22.0, true)] {
            let spec = set(kind, |p| {
                (p.flexspline.shoulder.diameter, p.flexspline.bolts.enabled) = (20.0, false);
                p.flexspline.shaft = vec![ShaftStep { diameter: d, length: 9.0 }];
            });
            let (s, warnings) = shoulder(&spec);
            assert_eq!(warnings.iter().any(|w| w.contains("no bearing gets onto it: use diameters of at most 20)")), wrong, "{warnings:?}");
            let m = build_model(&spec, None).unwrap();
            let c = cup(&m.plan);
            let end = m.parts[0].mesh.bbox().1.z;
            assert!((end - (c.length + s.spacer.unwrap()[1] + s.length + 9.0)).abs() < 1e-9, "{end}");
        }

        // ---- a tube has no bottom for it
        let p = plan(&with(&|f| f.bottom = FlexBottom::None)).unwrap();
        assert!(cup(&p).shoulder.is_none() && p.msg.notes.iter().any(|n| n.contains("without a bottom has no shoulder")));
    }
}

/// Whatever is in the way of something else is reported, and following the advice helps.
#[test]
fn parts_in_the_way_are_reported() {
    use AssemblyKind::{StrainWave, StrainWaveLite};
    let clashes = |spec: &GearSpec| -> Vec<String> {
        let m = build_model(spec, None).unwrap();
        m.report().warnings.iter().filter(|w| !["is strained by", "hard to get"].iter().any(|s| w.contains(s))).cloned().collect()
    };
    let shaft = |d: f64, l: f64| vec![ShaftStep { diameter: d, length: l }];
    let cases: Vec<(&str, GearSpec, &str, GearSpec)> = vec![
        (
            "a long shaft in a closed cup",
            set(StrainWave, |p| (p.cam().0.shaft_right, p.flexspline.length, p.flexspline.bore.enabled) = (shaft(10.0, 60.0), 30.0, false)),
            "wave_generator shaft_right[0] runs into the bottom of the flexspline; make it shorter or flexspline.length larger",
            set(StrainWave, |p| (p.cam().0.shaft_right, p.flexspline.bore.enabled) = (shaft(10.0, 60.0), false)),
        ),
        (
            "a shaft that is thicker than the hole in the bottom",
            set(StrainWave, |p| (p.cam().0.shaft_right, p.flexspline.length) = (shaft(13.0, 60.0), 40.0)),
            "wave_generator shaft_right[0] runs into the bottom of the flexspline",
            set(StrainWave, |p| (p.cam().0.shaft_right, p.flexspline.length) = (shaft(11.0, 60.0), 40.0)),
        ),
        (
            "a wave generator that is wider than its thin bearing",
            set(StrainWave, |p| (p.cam().0.width, p.cam().1.inner_diameter, p.flexspline.length) = (24.0, 47.5, 25.0)),
            "touches the wall of the flexspline at its long axis",
            set(StrainWave, |p| (p.cam().1.inner_diameter, p.flexspline.length) = (47.5, 25.0)),
        ),
        (
            "a wide circular spline against the brim",
            set(StrainWave, |p| (p.flexspline.bottom, p.flexspline.length, p.ring.width) = (FlexBottom::Hat, 20.0, 34.0)),
            "the circular spline runs into the brim of the flexspline",
            set(StrainWave, |p| (p.flexspline.bottom, p.flexspline.length) = (FlexBottom::Hat, 20.0)),
        ),
        (
            "long pins",
            set(StrainWaveLite, |p| (p.arm().0.pin_length, p.flexspline.length) = (30.0, 25.0)),
            "the pins run into the bottom of the flexspline",
            set(StrainWaveLite, |p| p.arm().0.pin_length = 30.0),
        ),
        (
            "a long bar",
            set(StrainWaveLite, |p| p.arm().0.length = 70.0),
            "the arm runs into the",
            set(StrainWaveLite, |p| p.arm().0.length = 51.0),
        ),
        (
            "no raised rings",
            set(StrainWaveLite, |p| p.arm().0.spacer.enabled = false),
            "without raised rings the arm rubs against the outer races",
            set(StrainWaveLite, |_| ()),
        ),
        (
            "bearings that reach the bottom",
            set(StrainWaveLite, |p| (p.flexspline.length, p.flexspline.flange_thickness) = (16.0, 8.0)),
            "runs into the thick part of the bottom",
            set(StrainWaveLite, |p| p.flexspline.length = 16.0),
        ),
    ];
    for (what, wrong, expected, right) in cases {
        let found = clashes(&wrong);
        assert!(found.iter().any(|w| w.contains(expected)), "{what}: {found:?}");
        let found = clashes(&right);
        assert!(found.is_empty(), "{what}, corrected: {found:?}");
    }
}
