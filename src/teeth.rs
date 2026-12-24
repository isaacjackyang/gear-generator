//! The toothed side of a gear between its end faces, including the chamfers.
//!
//! The profile is swept along the axis; helical gears turn it on the way. A chamfer at the tooth
//! tips is a cone, as turned on a lathe. It shortens the tips and cuts the flanks along slanted
//! curves. A chamfer along the whole outline is made of ruled surfaces between the profile and a
//! parallel outline on the end face.

use crate::brep::*;
use crate::bspline::*;
use crate::calc::{in_range, GearGeom, Kind};
use crate::geom::*;
use crate::params::{limits, ChamferEdges};
use crate::profile::*;
use crate::rack;
use std::f64::consts::{FRAC_PI_4, PI};

/// Accuracy of curves that approximate an intersection. CAD systems look closer than 1e-7.
const FIT: f64 = 2e-8;

/// Largest chamfer [mm] that the teeth and the face width of a gear allow.
pub fn chamfer_limit(g: &GearGeom) -> f64 {
    let both = g.chamfer.left && g.chamfer.right;
    let width = if both || g.herringbone { 0.4 } else { 0.8 } * g.face_width;
    let teeth = if g.is_rack() { rack::max_chamfer } else { max_chamfer };
    // rounded down, because people will enter this number
    (teeth(g, g.chamfer.edges).min(width) * 1000.0).floor() / 1000.0
}

pub fn check_chamfer(g: &GearGeom) -> Result<(), String> {
    if !(g.chamfer.left || g.chamfer.right) {
        return Ok(());
    }
    if g.tips_only() && g.chamfer.edges == ChamferEdges::Profile {
        return Err("這種齒形只能在齒頂導角 (only chamfer.edges tip is possible for worms and throated wheels)".into());
    }
    let max = chamfer_limit(g);
    if max < limits::MIN_CHAMFER {
        return Err("齒頂太窄，無法在整圈齒形導角，請改成只在齒頂導角 (tooth tips too narrow for chamfer.edges profile; use tip)".into());
    }
    in_range("導角大小", "chamfer.size", g.chamfer.size, limits::MIN_CHAMFER..=max)
}

/// Accuracy of the helical surfaces, relative to the radius `r`.
pub fn twist_tolerance(r: f64) -> f64 {
    (1e-5 / r.max(1.0)).max(1e-11)
}

/// Heights at which the sweep of the profile begins, changes its direction and ends. Chamfers along
/// the whole outline lie outside of them.
fn stretches(g: &GearGeom) -> Vec<f64> {
    let [mut left, mut right] = [0.0, g.face_width];
    if g.chamfer.edges == ChamferEdges::Profile {
        let sizes = g.chamfer.sizes();
        (left, right) = (left + sizes[0], right - sizes[1]);
    }
    let middle = g.herringbone.then_some(0.5 * g.face_width);
    [left].into_iter().chain(middle).chain([right]).collect()
}

/// Number of pieces in which teeth of the radius `r` are swept that turn by an angle. Teeth that wind
/// around the gear again and again are divided, because one surface could not follow them exactly.
pub fn pieces_for(turn: f64, r: f64) -> f64 {
    // a cubic curve through points at this distance on a unit circle is off by its fourth power / 384
    let step = (384.0 * twist_tolerance(r)).powf(0.25);
    (turn.abs() / (80.0 * step)).ceil().max(1.0)
}

fn pieces_of(g: &GearGeom, length: f64) -> f64 {
    pieces_for(g.turn(length), g.ra.max(g.rf))
}

/// Number of pieces in which the teeth are swept from one end to the other. Bevel gears have few enough
/// to count them.
pub fn pieces(g: &GearGeom) -> f64 {
    match &g.kind {
        Kind::Bevel(_) | Kind::Disc(_) | Kind::Oval(_) | Kind::Arm(_) => 1.0,
        Kind::Cam(c) => c.layers(),
        _ => stretches(g).windows(2).map(|s| pieces_of(g, s[1] - s[0])).sum(),
    }
}

/// Largest turn of the profile between two points of the mesh.
fn max_step(g: &GearGeom) -> f64 {
    // worms need so many points that the chord tolerance has to be enough
    if let Kind::Worm = g.kind { 6f64 } else { 3.0 }.to_radians()
}

/// Chord tolerance for the mesh of teeth. The threads of a worm go around it as wide arcs.
fn tolerance(g: &GearGeom, tol: f64) -> f64 {
    if let Kind::Worm = g.kind { tolerance_at(g.ra, tol) } else { tol }
}

/// Cells that the mesh has on the swept faces of teeth with the profile `prof`, whose mesh gets the chord
/// tolerance `tol`.
pub fn cells(g: &GearGeom, prof: &Profile, tol: f64) -> f64 {
    let tol = tolerance(g, tol);
    let turns: Vec<f64> = heights(g).windows(2).map(|z| g.rotation(z[1]) - g.rotation(z[0])).collect();
    let strips = strips(prof, None, turns[0] != 0.0, tol);
    let across: usize = strips.iter().map(|s| s.points.len() - 1).sum();
    let r = largest_radius(&strips);
    let along: usize = turns.iter().map(|turn| arc_segments(r, *turn, tol, max_step(g))).sum();
    across as f64 * along as f64
}

/// Heights between which the profile is swept in one piece.
fn heights(g: &GearGeom) -> Vec<f64> {
    let stretches = stretches(g);
    let mut out = vec![stretches[0]];
    for s in stretches.windows(2) {
        let n = pieces_of(g, s[1] - s[0]) as usize;
        out.extend((1..n).map(|i| s[0] + (s[1] - s[0]) * i as f64 / n as f64));
        out.push(s[1]);
    }
    out
}

/// Stretch of the teeth in which the profile turns evenly.
struct Sweep {
    /// Height and rotation of the profile at both ends.
    ends: [(f64, f64); 2],
    spline: TwistSpline,
    /// The X axis swept along: its points are (cos, sin, z).
    axis: BSpline,
    /// Largest turn between two points of the mesh.
    max_step: f64,
}

impl Sweep {
    /// The helical surfaces are exact at the heights `at`, where chamfers end.
    fn new(g: &GearGeom, z0: f64, z1: f64, at: &[f64]) -> Self {
        let (t0, t1) = (g.rotation(z0), g.rotation(z1));
        let at: Vec<f64> = at.iter().map(|z| (z - z0) / (z1 - z0)).filter(|v| *v > 0.0 && *v < 1.0).collect();
        let spline = TwistSpline::new(t0, t1, z0, z1, &at, twist_tolerance(g.ra.max(g.rf)));
        Sweep { ends: [(z0, t0), (z1, t1)], axis: spline.sweep_point(V3::X), spline, max_step: max_step(g) }
    }

    fn twist(&self) -> f64 {
        self.ends[1].1 - self.ends[0].1
    }

    fn twisted(&self) -> bool {
        self.twist().abs() > 1e-15
    }

    fn param(&self, z: f64) -> f64 {
        let [(z0, _), (z1, _)] = self.ends;
        (z - z0) / (z1 - z0)
    }

    /// Point of the swept surfaces above `q` at the height `z`.
    fn at(&self, q: V3, z: f64) -> V3 {
        let turn = self.axis.eval(self.param(z));
        q.rot_cs(turn.x, turn.y).with_z(z)
    }

    /// The same without the approximation of the spline, for the mesh.
    fn exact(&self, q: V3, z: f64) -> V3 {
        q.rot_z(self.ends[0].1 + self.twist() * self.param(z)).with_z(z)
    }

    /// Curve above `q` between two heights.
    fn edge(&self, q: V3, z0: f64, z1: f64) -> Curve {
        if !self.twisted() {
            return Curve::Line;
        }
        let whole = self.spline.sweep_point(q);
        let (a, b) = (self.param(z0), self.param(z1));
        Curve::BSpline(if (a, b) == (0.0, 1.0) { whole } else { whole.part(a, b) })
    }

    /// A segment of the profile at the height `z`.
    fn section(&self, seg: &Seg2, z: f64) -> Curve {
        match seg {
            Seg2::Arc { r, a0, a1 } => circle(z, *r, a1 > a0),
            Seg2::Curve(c) => Curve::BSpline(c.map(|p| self.at(p, z))),
        }
    }
}

fn circle(z: f64, radius: f64, ccw: bool) -> Curve {
    Curve::Circle { center: v3(0.0, 0.0, z), axis: if ccw { V3::Z } else { -V3::Z }, xdir: V3::X, radius }
}

/// B-spline from the vertex `v0` to the vertex `v1`.
fn fitted(s: &Solid, v0: usize, v1: usize, f: impl Fn(f64) -> V3) -> BSpline {
    let mut c = BSpline::fit_fn(f, FIT);
    c.ctrl[0] = s.vertices[v0];
    *c.ctrl.last_mut().unwrap() = s.vertices[v1];
    c
}

/// Where a segment of the profile lies on its tooth, in the direction of the profile.
#[derive(Clone, Copy, PartialEq)]
enum Part {
    /// flank that leads to a tip
    Rise,
    Tip,
    /// flank behind a tip
    Fall,
    Other,
}

/// Segment of the profile that is swept along the axis.
struct Strip {
    part: Part,
    /// In a twisted gear also the arcs are B-splines, so that the helical edges lie exactly on
    /// every adjacent surface.
    seg: Seg2,
    /// Samples for the mesh.
    params: Vec<f64>,
    points: Vec<V3>,
}

/// Chamfer at the tooth tips.
struct TipCut {
    size: f64,
    tip_radius: f64,
    /// Radius of the cone on the end face.
    radius: f64,
    /// Samples of a flank that leads to a tip. At the index `split` it meets the end face, behind
    /// it the depth of the chamfer increases in equal steps.
    rise: Vec<f64>,
    split: usize,
    /// Number of mesh segments along the arc of a tip.
    arcs: usize,
}

impl TipCut {
    fn new(prof: &Profile, g: &GearGeom, tol: f64) -> TipCut {
        let (size, ra) = (g.chamfer.size, prof.tip_radius);
        let n = prof.segs.len();
        let tip = (0..n).find(|k| prof.is_tip(*k)).expect("a profile has tips");
        let flank = match &prof.segs[(tip + n - 1) % n] {
            Seg2::Curve(c) => c,
            Seg2::Arc { .. } => unreachable!("the tips lie between two flanks"),
        };
        // parameter at which the flank is `h` away from the tip circle
        let below_tip = |h: f64| {
            let (mut lo, mut hi) = (0.0, 1.0);
            while h > 0.0 && hi - lo > 1e-15 {
                let mid = 0.5 * (lo + hi);
                if (ra - flank.eval(mid).xy_norm()).abs() > h { lo = mid } else { hi = mid }
            }
            hi
        };
        // more steps until the chords follow the flank and the slanted curves, which lean to
        // different sides in a helical gear
        let mut n = 1;
        let slanted: Vec<f64> = loop {
            let step = size / (2 * n) as f64;
            let us: Vec<f64> = (0..=2 * n).map(|i| below_tip(size - step * i as f64)).collect();
            let follows = [-1.0, 0.0, 1.0].into_iter().all(|side| {
                let p: Vec<V3> = us
                    .iter()
                    .enumerate()
                    .map(|(i, &u)| flank.eval(u).rot_z(side * g.turn(step * i as f64)).with_z(step * i as f64))
                    .collect();
                p.windows(3).step_by(2).all(|p| dist_point_segment(p[1], p[0], p[2]) <= tol)
            });
            if follows || n >= 64 {
                break us.into_iter().step_by(2).collect();
            }
            n *= 2;
        };
        let mut rise = flank.part(0.0, slanted[0]).sample_params(tol, 6);
        let split = rise.len() - 1;
        rise.truncate(split);
        rise.extend(slanted);

        // the tooth is wider on the end face than at the tip
        let radius = flank.eval(rise[split]).xy_norm();
        let sweep = match &prof.segs[tip] {
            Seg2::Arc { a0, a1, .. } => (a1 - a0).abs(),
            Seg2::Curve(_) => unreachable!("tips are arcs"),
        };
        let wider = 2.0 * turn_between(flank.eval(rise[split]), flank.end()).abs();
        let max_step = 6f64.to_radians();
        let arcs = arc_segments(ra, sweep, tol, max_step).max(arc_segments(radius, sweep + wider, tol, max_step));
        TipCut { size, tip_radius: ra, radius, rise, split, arcs }
    }

    fn params(&self, part: Part) -> Option<Vec<f64>> {
        match part {
            Part::Rise => Some(self.rise.clone()),
            Part::Fall => Some(self.rise.iter().rev().map(|u| 1.0 - u).collect()),
            Part::Tip => Some(steps(self.arcs)),
            Part::Other => None,
        }
    }

    /// Depth below the end face at the sample `i` of a segment.
    fn depth(&self, part: Part, i: usize) -> f64 {
        let last = self.rise.len() - 1;
        let i = match part {
            Part::Rise => i,
            Part::Tip => last,
            Part::Fall => last - i,
            Part::Other => 0,
        };
        self.size * i.saturating_sub(self.split) as f64 / (last - self.split) as f64
    }
}

/// Angle from `a` to `b` around the axis, between -pi and pi.
fn turn_between(a: V3, b: V3) -> f64 {
    (b.angle() - a.angle() + PI).rem_euclid(2.0 * PI) - PI
}

/// Edges around the gear at one end of a sweep.
struct Rim {
    /// Start of every segment.
    verts: Vec<usize>,
    /// Edges of every segment in the direction of the profile. Flanks that are cut by a chamfer
    /// have one in the end face and a slanted one.
    edges: Vec<Vec<usize>>,
}

/// The two end faces. `inwards` is the direction along Z into the gear.
#[derive(Clone, Copy)]
struct EndFace {
    z: f64,
    inwards: f64,
}

impl Rim {
    fn new(s: &mut Solid, strips: &[Strip], sweep: &Sweep, z: f64, cut: Option<(&TipCut, EndFace)>) -> Rim {
        let n = strips.len();
        let height = |k: usize, i: usize| z + cut.map_or(0.0, |(c, end)| end.inwards * c.depth(strips[k].part, i));
        let verts: Vec<usize> = (0..n).map(|k| s.vertex(sweep.at(strips[k].points[0], height(k, 0)))).collect();
        let edges = (0..n)
            .map(|k| {
                let Strip { part, seg, params, points } = &strips[k];
                let (v0, v1) = (verts[k], verts[(k + 1) % n]);
                let last = points.len() - 1;
                let poly = |a: usize, b: usize| (a..=b).map(|i| sweep.exact(points[i], height(k, i))).collect();
                match (cut, part, seg) {
                    (Some((cut, end)), Part::Rise | Part::Fall, Seg2::Curve(c)) => {
                        let rise = *part == Part::Rise;
                        let split = if rise { cut.split } else { last - cut.split };
                        let v = s.vertex(sweep.at(points[split], z));
                        let u = params[split];
                        let flat = |s: &mut Solid| {
                            let (a, b, v0, v1) = if rise { (0, split, v0, v) } else { (split, last, v, v1) };
                            let c = c.part(params[a], params[b]);
                            s.edge(sweep.section(&Seg2::Curve(c), z), v0, v1, poly(a, b))
                        };
                        let slanted = |s: &mut Solid| {
                            let (a, b, v0, v1) = if rise { (split, last, v, v1) } else { (0, split, v0, v) };
                            let (u0, u1) = if rise { (u, 1.0) } else { (0.0, u) };
                            let curve = fitted(s, v0, v1, |t| {
                                // the point above `q` that lies on the swept surface and on the cone
                                let q = c.eval(u0 + (u1 - u0) * t);
                                (0..3).fold(sweep.at(q, z), |p, _| {
                                    let depth = cut.size - (cut.tip_radius - p.xy_norm()).abs();
                                    sweep.at(q, z + end.inwards * depth)
                                })
                            });
                            s.edge(Curve::BSpline(curve), v0, v1, poly(a, b))
                        };
                        if rise { vec![flat(s), slanted(s)] } else { vec![slanted(s), flat(s)] }
                    }
                    _ => vec![s.edge(sweep.section(seg, height(k, 0)), v0, v1, poly(0, last))],
                }
            })
            .collect();
        Rim { verts, edges }
    }

    /// Points of a segment, one for each of its samples.
    fn poly(&self, s: &Solid, k: usize) -> Vec<V3> {
        let mut out: Vec<V3> = Vec::new();
        for &e in &self.edges[k] {
            out.pop();
            out.extend_from_slice(&s.edges[e].poly);
        }
        out
    }
}

/// Adds the faces of the teeth of a profile and returns the outlines of the left and the right end
/// face.
pub fn build_teeth(s: &mut Solid, g: &GearGeom, prof: &Profile, tol: f64) -> Result<[Vec<OEdge>; 2], String> {
    let tol = tolerance(g, tol);
    let sizes = g.chamfer.sizes();
    let whole_outline = g.chamfer.edges == ChamferEdges::Profile;
    let ends = [EndFace { z: 0.0, inwards: 1.0 }, EndFace { z: g.face_width, inwards: -1.0 }];

    let heights = heights(g);
    let cut = (!whole_outline && sizes != [0.0; 2]).then(|| TipCut::new(prof, g, tol));
    let tips = [sizes[0], g.face_width - sizes[1]];
    let sweeps: Vec<Sweep> = heights.windows(2).map(|z| Sweep::new(g, z[0], z[1], &tips)).collect();
    let strips = strips(prof, cut.as_ref(), sweeps[0].twisted(), tol);

    let rims: Vec<Rim> = (0..heights.len())
        .map(|l| {
            let side = if l == 0 { Some(0) } else { (l == sweeps.len()).then_some(1) };
            let cut = side.filter(|i| sizes[*i] > 0.0).and_then(|i| Some((cut.as_ref()?, ends[i])));
            Rim::new(s, &strips, &sweeps[l.saturating_sub(1)], heights[l], cut)
        })
        .collect();
    for (sweep, rims) in sweeps.iter().zip(rims.windows(2)) {
        sweep_faces(s, &strips, sweep, &rims[0], &rims[1], tol);
    }

    let mut outlines = [Vec::new(), Vec::new()];
    for (i, outline) in outlines.iter_mut().enumerate() {
        let (rim, sweep) = if i == 0 { (&rims[0], &sweeps[0]) } else { (&rims[rims.len() - 1], &sweeps[sweeps.len() - 1]) };
        *outline = match &cut {
            _ if sizes[i] == 0.0 => rim.edges.iter().map(|e| (e[0], true)).collect(),
            Some(cut) => cones(s, &strips, cut, rim, ends[i]),
            None => {
                let parallel = chamfer_outline(g, sizes[i], prof.teeth).ok_or("無法產生導角 (chamfer failed)")?;
                let rotation = g.rotation(ends[i].z);
                bands(s, &strips, sweep, rim, &parallel, rotation, ends[i])
            }
        };
    }
    Ok(outlines)
}

fn strips(prof: &Profile, cut: Option<&TipCut>, twisted: bool, tol: f64) -> Vec<Strip> {
    let n = prof.segs.len();
    (0..n)
        .map(|k| {
            let part = if prof.is_tip(k) {
                Part::Tip
            } else if prof.is_tip((k + 1) % n) {
                Part::Rise
            } else if prof.is_tip((k + n - 1) % n) {
                Part::Fall
            } else {
                Part::Other
            };
            let (start, end) = (prof.verts[k], prof.verts[(k + 1) % n]);
            let seg = if twisted { Seg2::Curve(prof.segs[k].curve(start, end)) } else { prof.segs[k].clone() };
            // an arc keeps its parameters, but needs fewer points than its B-spline has knots
            let params = cut.and_then(|c| c.params(part)).unwrap_or_else(|| prof.segs[k].params(tol));
            let mut points: Vec<V3> = params.iter().map(|&t| seg.at(t)).collect();
            points[0] = start;
            *points.last_mut().unwrap() = end;
            Strip { part, seg, params, points }
        })
        .collect()
}

fn largest_radius(strips: &[Strip]) -> f64 {
    strips.iter().map(|s| s.points[0].xy_norm()).fold(0.0, f64::max)
}

/// The faces between two rims.
fn sweep_faces(s: &mut Solid, strips: &[Strip], sweep: &Sweep, bottom: &Rim, top: &Rim, tol: f64) {
    let n = strips.len();
    let nv = if sweep.twisted() { arc_segments(largest_radius(strips), sweep.twist(), tol, sweep.max_step) } else { 1 };
    let column = |q: V3, z0: f64, z1: f64| -> Vec<V3> {
        steps(nv).into_iter().map(|v| sweep.exact(q, z0 + (z1 - z0) * v)).collect()
    };
    let upright: Vec<usize> = (0..n)
        .map(|k| {
            let (v0, v1) = (bottom.verts[k], top.verts[k]);
            let (z0, z1) = (s.vertices[v0].z, s.vertices[v1].z);
            let q = strips[k].points[0];
            s.edge(sweep.edge(q, z0, z1), v0, v1, column(q, z0, z1))
        })
        .collect();
    for k in 0..n {
        let kn = (k + 1) % n;
        let (surface, same_sense) = match &strips[k].seg {
            Seg2::Arc { r, a0, a1 } => (Surface::Cylinder { origin: V3::ZERO, axis: V3::Z, xdir: V3::X, radius: *r }, a1 > a0),
            Seg2::Curve(c) => (Surface::BSpline(sweep.spline.sweep_curve(c)), true),
        };
        // the faces share the points of their edges
        let (below, above) = (bottom.poly(s, k), top.poly(s, k));
        let mut grid: Vec<Vec<V3>> =
            strips[k].points.iter().enumerate().map(|(i, &q)| column(q, below[i].z, above[i].z)).collect();
        grid[0] = s.edges[upright[k]].poly.clone();
        *grid.last_mut().unwrap() = s.edges[upright[kn]].poly.clone();
        for (i, row) in grid.iter_mut().enumerate() {
            (row[0], row[nv]) = (below[i], above[i]);
        }
        let mut outline: Vec<OEdge> = bottom.edges[k].iter().map(|&e| (e, true)).collect();
        outline.push((upright[kn], true));
        outline.extend(top.edges[k].iter().rev().map(|&e| (e, false)));
        outline.push((upright[k], false));
        s.face(surface, same_sense, vec![outline], FaceMesh::Grid { g: grid, flip: false });
    }
}

/// Chamfer at the tooth tips: a conical face on every tooth. Returns the outline of the end face.
fn cones(s: &mut Solid, strips: &[Strip], cut: &TipCut, rim: &Rim, end: EndFace) -> Vec<OEdge> {
    let n = strips.len();
    let left = end.inwards > 0.0;
    // the material of an external gear lies inside the cone, that of a ring outside
    let external = cut.radius < cut.tip_radius;
    let surface = Surface::Cone {
        origin: V3::Z * if external { end.z } else { end.z + end.inwards * cut.size },
        axis: V3::Z * if external { end.inwards } else { -end.inwards },
        xdir: V3::X,
        radius: if external { cut.radius } else { cut.tip_radius },
        half_angle: FRAC_PI_4,
    };
    (0..n)
        .map(|k| {
            match strips[k].part {
                Part::Rise | Part::Other => return (rim.edges[k][0], true),
                Part::Fall => return (rim.edges[k][1], true),
                Part::Tip => {}
            }
            let (rise, tip, fall) = (rim.edges[(k + n - 1) % n][1], rim.edges[k][0], rim.edges[(k + 1) % n][0]);
            // from one flank to the other, each row from the end face to the tip; threads of a worm
            // can cover more than half of the circumference
            let over = |a: V3, b: V3| {
                let turn = (b.angle() - a.angle()).rem_euclid(2.0 * PI);
                if external { turn } else { turn - 2.0 * PI }
            };
            let from = s.edges[rise].poly.clone();
            let to: Vec<V3> = s.edges[fall].poly.iter().rev().copied().collect();
            let mut grid: Vec<Vec<V3>> = steps(cut.arcs)
                .into_iter()
                .map(|t| from.iter().zip(&to).map(|(a, b)| a.rot_z(over(*a, *b) * t)).collect())
                .collect();
            for (row, p) in grid.iter_mut().zip(&s.edges[tip].poly) {
                *row.last_mut().unwrap() = *p;
            }
            *grid.last_mut().unwrap() = to;
            let arc = grid.iter().map(|row| row[0]).collect();
            let edge = s.edge(circle(end.z, cut.radius, external), s.edges[rise].v0, s.edges[fall].v1, arc);
            let (below, above) = if left { (edge, tip) } else { (tip, edge) };
            if !left {
                grid.iter_mut().for_each(|row| row.reverse());
            }
            let outline = vec![(below, true), (fall, !left), (above, false), (rise, !left)];
            s.face(surface.clone(), external, vec![outline], FaceMesh::Grid { g: grid, flip: false });
            (edge, true)
        })
        .collect()
}

/// Chamfer along the whole tooth outline: ruled faces between the profile and the `parallel`
/// outline on the end face, which is returned.
fn bands(
    s: &mut Solid,
    strips: &[Strip],
    sweep: &Sweep,
    rim: &Rim,
    parallel: &Profile,
    rotation: f64,
    end: EndFace,
) -> Vec<OEdge> {
    let n = strips.len();
    let left = end.inwards > 0.0;
    let (sin, cos) = rotation.sin_cos();
    let place = |q: V3| q.rot_cs(cos, sin).with_z(end.z);
    let verts: Vec<usize> = parallel.verts.iter().map(|&q| s.vertex(place(q))).collect();
    let corners: Vec<usize> =
        (0..n).map(|k| if left { s.line(verts[k], rim.verts[k]) } else { s.line(rim.verts[k], verts[k]) }).collect();
    let z_rim = s.vertices[rim.verts[0]].z;
    (0..n)
        .map(|k| {
            let kn = (k + 1) % n;
            let (strip, seg) = (&strips[k], &parallel.segs[k]);
            // both curves with the same knots
            let profile = strip.seg.curve(strip.points[0], strip.points[strip.points.len() - 1]);
            let mut offset = match seg {
                Seg2::Curve(c) => c.map(place),
                Seg2::Arc { .. } => profile.like(|t| seg.at(t)).map(place),
            };
            offset.ctrl[0] = s.vertices[verts[k]];
            *offset.ctrl.last_mut().unwrap() = s.vertices[verts[kn]];
            let profile = profile.map(|p| sweep.at(p, z_rim));

            let poly: Vec<V3> = strip.params.iter().map(|&t| place(seg.at(t))).collect();
            let curve = match seg {
                Seg2::Arc { r, a0, a1 } => circle(end.z, *r, a1 > a0),
                Seg2::Curve(_) => Curve::BSpline(offset.clone()),
            };
            let edge = s.edge(curve, verts[k], verts[kn], poly);
            let up = |a: &[V3], b: &[V3]| -> Vec<Vec<V3>> {
                a.iter().zip(b).map(|(&a, &b)| if left { vec![a, b] } else { vec![b, a] }).collect()
            };
            let surface = BSplineSurface {
                du: profile.degree,
                dv: 1,
                ku: profile.knots.clone(),
                kv: vec![0.0, 0.0, 1.0, 1.0],
                ctrl: up(&offset.ctrl, &profile.ctrl),
            };
            let grid = up(&s.edges[edge].poly, &rim.poly(s, k));
            let (below, above) = if left { (edge, rim.edges[k][0]) } else { (rim.edges[k][0], edge) };
            let outline = vec![(below, true), (corners[kn], true), (above, false), (corners[k], false)];
            s.face(Surface::BSpline(surface), true, vec![outline], FaceMesh::Grid { g: grid, flip: false });
            (edge, true)
        })
        .collect()
}
