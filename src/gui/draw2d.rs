//! 2D drawings: assembly type illustrations (real tooth profiles), icons and the views of the
//! dimension legend along the axis. The sections are in `section`.

use crate::bevel::{heel_line, tip_edges, Bevel};
use crate::calc::{self, Features, GearGeom, Kind, PartPlan, Plan};
use crate::geom::{v2, v3, Placement, V3};
use crate::params::*;
use crate::profile::{chamfer_line, tooth_line};
use crate::rack::{space_middle, Bar, RackOutline};
use crate::render::part_color;
use crate::oval::Oval;
use crate::roller_cam::Cam;
use crate::spokes::SpokePlan;
use crate::strain_wave::{Bearing, BearingPart};
use crate::turned::{stacks, Section};
use crate::worm::{between, thread_line, visible_edges};
use eframe::egui::{self, pos2, vec2, Align2, Color32, FontId, Painter, Pos2, Rect, Shape, Stroke, Vec2};
use std::f32::consts::PI;
use std::f64::consts::TAU;

/// One gear outline in the plane z = 0 of the assembly [mm]. A roller cam is seen from above: X, and what
/// lies in front of the viewer to the right (-Y).
#[derive(Clone, Default)]
pub struct Outline {
    pub name: String,
    pub pts: Vec<[f32; 2]>,
    /// Rotation of the teeth in `pts`.
    phase: f32,
    /// Its axis, for a bevel gear the apex.
    pub center: [f32; 2],
    /// Ring gear: outer rim radius.
    pub ring_outer: Option<f32>,
    /// Rack: what lies below its teeth in `pts`.
    back: Option<Back>,
    /// Worm, cam or bevel gear: how it lies beside the other part; `pts` is its outline across its own axis.
    side: Option<SideView>,
    pub bore: Option<Bore>,
    /// Hubs and the left shaft in the end view: radius and whether it is visible from the left.
    circles: Vec<(f32, bool)>,
    /// Radius of the largest hub.
    hub: f32,
    /// Set-screw directions in the gear's own frame.
    pub screws: Vec<f32>,
    /// Rollers and holes on a disc.
    spots: Vec<Spot>,
    /// Large opening in the middle, and whether one can look through it.
    hole: Option<(Vec<[f32; 2]>, bool)>,
    /// Spokes, and the spaces between them in the gear's own frame.
    spokes: Option<(SpokePlan, Vec<Vec<[f32; 2]>>)>,
    /// Whether it is a cam.
    cam: bool,
    /// The left side is seen, not the right one.
    from_left: bool,
    /// Inner edges of the chamfer on the left face.
    pub bevels: Vec<Vec<[f32; 2]>>,
    /// Rotation of the gear and its bore.
    pub rot: f32,
    pub color: [f32; 3],
}

/// Something round on a disc, whose middle is that of the picture.
#[derive(Clone)]
struct Spot {
    center: [f32; 2],
    /// Radius of a hole, or of something round on the other side.
    hole: f32,
    /// Radius of the roller on the right side, whose stud fills the hole.
    roller: Option<f32>,
    /// It lies behind the part and is only marked.
    hidden: bool,
}

impl Spot {
    fn hole(at: V3, r: f64) -> Spot {
        Spot { center: [at.x as f32, at.y as f32], hole: r as f32, roller: None, hidden: false }
    }
}

/// A bar is drawn from its teeth to its back.
#[derive(Clone)]
struct Back {
    /// Corners below the first and the last point of the teeth.
    corners: [[f32; 2]; 2],
    /// The bar goes on beyond these ends.
    more: [bool; 2],
}

/// A worm, a cam or a bevel gear seen from the side.
#[derive(Clone)]
struct SideView {
    /// Both ends of what is shown on its axis.
    axis: [[f32; 2]; 2],
    /// Borders on both sides of the axis, from its first to its last end.
    borders: [Vec<[f32; 2]>; 2],
    /// Edges of its teeth, and the least distance between two teeth.
    edges: Vec<Vec<[f32; 2]>>,
    pitch: f32,
    /// It goes on beyond these ends.
    more: [bool; 2],
}

impl Outline {
    /// Turned so that its X axis points up.
    pub(super) fn upright(mut self) -> Outline {
        let turn = |p: &mut [f32; 2]| *p = [-p[1], p[0]];
        self.pts.iter_mut().chain(self.hole.iter_mut().flat_map(|h| h.0.iter_mut())).for_each(turn);
        self.spots.iter_mut().for_each(|s| turn(&mut s.center));
        turn(&mut self.center);
        self.rot += 0.5 * PI;
        self
    }

    /// The left face of the gear alone in its own frame (centered, unrotated).
    pub fn local(&self) -> Outline {
        let (sn, cs) = (-self.phase).sin_cos();
        let mut o = self.clone();
        for p in o.pts.iter_mut().chain(o.bevels.iter_mut().flatten()) {
            let (x, y) = (p[0] - self.center[0], p[1] - self.center[1]);
            *p = [x * cs - y * sn, x * sn + y * cs];
        }
        o.center = [0.0, 0.0];
        (o.phase, o.rot) = (0.0, 0.0);
        o.from_left = true;
        o
    }
}

/// Gears and racks with more teeth in view are drawn without them: they would be smaller than a pixel.
const MAX_DRAWN_TEETH: f64 = 400.0;

/// Chord tolerance of a drawing: large parts are shown so small that finer lines could not be seen.
pub(super) fn coarse(g: &GearGeom, tol: f64) -> f64 {
    tol.max(1e-5 * g.ra)
}

/// All teeth of a gear, given the outline of one of them.
fn all_teeth(g: &GearGeom, tooth: &[V3]) -> Vec<V3> {
    let step = TAU / g.z as f64;
    (0..g.z).flat_map(|k| tooth[..tooth.len() - 1].iter().map(move |p| p.rot_z(k as f64 * step))).collect()
}

/// A line around an oval cam, which is above the circle with the radius `r` of the round ring.
pub(super) fn around(oval: &Oval, r: f64) -> Vec<V3> {
    (0..240).map(|i| oval.at(r, (1.5 * i as f64).to_radians())).collect()
}

fn flat(pts: Vec<V3>) -> Vec<[f32; 2]> {
    pts.into_iter().map(|p| [p.x as f32, p.y as f32]).collect()
}

/// The wall of a bent flexspline and what lies behind it, as background of the parts inside.
pub(super) fn wall_outline(oval: &Oval, [inner, outer]: [f64; 2]) -> Outline {
    Outline {
        name: "wall".into(),
        pts: flat(around(oval, outer)),
        hole: Some((flat(around(oval, inner)), false)),
        color: part_color("flexspline", 6),
        ..Default::default()
    }
}

/// A pin of an arm, seen from its end.
pub(super) fn pin_outline(at: V3, r: f64) -> Outline {
    Outline {
        name: "arm".into(),
        pts: flat(circle(r).into_iter().map(|p| p + at).collect()),
        center: [at.x as f32, at.y as f32],
        color: part_color("arm", 6),
        ..Default::default()
    }
}

/// The races and balls of the flexible bearing or of both ordinary ones.
fn bearing_outlines(b: &Bearing) -> Vec<Outline> {
    let [inner, outer] = b.shoulders();
    let race = |unit: u32, part: BearingPart, [hole, out]: [f64; 2]| {
        let axis = b.axis(unit);
        let line = |r: f64| flat(b.oval.as_ref().map_or_else(|| circle(r).into_iter().map(|p| p + axis).collect(), |o| around(o, r)));
        Outline {
            name: part.name().into(),
            pts: line(out),
            hole: Some((line(hole), true)),
            center: [axis.x as f32, axis.y as f32],
            color: part_color(part.name(), 6),
            ..Default::default()
        }
    };
    let ball = |k: u32| {
        let place = b.place(BearingPart::Ball, k);
        let at = v2(place.x, place.y);
        let round = (0..24).map(|i| at + v2(b.ball, 0.0).rot_z((15.0 * i as f64).to_radians())).collect();
        Outline {
            name: BearingPart::Ball.name().into(),
            pts: flat(round),
            center: [at.x as f32, at.y as f32],
            color: part_color(BearingPart::Ball.name(), 6),
            ..Default::default()
        }
    };
    let races = (0..b.units()).flat_map(|i| [race(i, BearingPart::Outer, [outer, b.outer]), race(i, BearingPart::Inner, [b.inner, inner])]);
    // more of them would be smaller than a pixel
    let balls = (0..b.count_of(BearingPart::Ball)).take_while(|_| b.count <= 400).map(ball);
    races.chain(balls).collect()
}

/// Outlines of every part (tooth profiles only, no 3D build).
pub fn gear_outlines(plan: &Plan, tol: f64) -> Result<Vec<Outline>, String> {
    let n = plan.parts.len();
    let mut out = Vec::new();
    // these sets are shown from their left side
    let from_left = plan.parts.iter().any(|p| p.gear.is_rack() || matches!(p.gear.kind, Kind::Worm | Kind::Bevel(_) | Kind::Flex(_)));
    for pp in &plan.parts {
        if let Features::Rack(bar) = &pp.features {
            out.push(rack_outline(pp, bar, plan.parts[0].gear.ra, tol, part_color(&pp.name, n))?);
            continue;
        }
        let g = &pp.gear;
        let tol = coarse(g, tol);
        let teeth_visible = g.z as f64 <= MAX_DRAWN_TEETH;
        let pts = match &g.kind {
            Kind::Cam(c) if teeth_visible => all_teeth(g, &c.outline(0.0, tol)),
            Kind::Disc(_) | Kind::Cam(_) => circle(g.ra),
            Kind::Oval(o) => around(o, g.r),
            Kind::Arm(a) => a.outline(),
            Kind::Flex(f) if teeth_visible => f.teeth.line(f.oval.as_ref(), 0, g.z, tol),
            Kind::Flex(f) if f.oval.is_some() => around(f.oval.as_ref().unwrap(), g.ra),
            _ if teeth_visible => all_teeth(g, &tooth_line(g, tol)?),
            _ => circle(g.ra),
        };
        // these have another axis than the picture
        let side = match &g.kind {
            Kind::Worm => Some(worm_view(pp, plan.parts[1].gear.outer(), tol)?),
            Kind::Bevel(b) => Some(bevel_view(pp, b, tol)?),
            Kind::Cam(c) => Some(cam_view(pp, c, plan.parts[1].gear.ra)?),
            _ => None,
        };
        let phase = if side.is_some() { 0.0 } else { pp.phase() };
        let center = match &g.kind {
            Kind::Worm | Kind::Cam(_) => [pp.place.x, 0.0],
            Kind::Bevel(b) => {
                let apex = pp.place.apply(v3(0.0, 0.0, b.apex));
                [apex.x, apex.z]
            }
            _ => [pp.place.x, pp.place.y],
        };
        let teeth = Placement::upright(center[0], center[1], 0.0, phase);
        let placed = |pts: Vec<V3>| -> Vec<[f32; 2]> {
            let at = |p| {
                let q = teeth.apply(p);
                [q.x as f32, q.y as f32]
            };
            pts.into_iter().map(at).collect()
        };
        let tilted = side.is_some();
        let mut o = Outline {
            name: pp.name.clone(),
            pts: placed(pts),
            phase: phase as f32,
            center: [teeth.x as f32, teeth.y as f32],
            side,
            bevels: if teeth_visible { bevels(g, tol).into_iter().map(placed).collect() } else { Vec::new() },
            rot: if tilted { 0.0 } else { pp.place.rot as f32 },
            color: part_color(&pp.name, n),
            cam: g.cam().is_some(),
            from_left,
            ..Default::default()
        };
        if let Some(a) = g.arm() {
            let seat = |k| Spot { hidden: a.seat == Seat::Pin, ..Spot::hole(a.seats.center(k), a.seats.hole) };
            o.spots.extend((0..a.seats.count).map(seat));
        }
        if let Some(d) = g.disc() {
            let made = plan.rollers().is_some();
            for (circle, roller) in d.bolts.iter().map(|b| (b, None)).chain([(&d.studs, made.then_some(d.roller as f32))]) {
                // more of them would be smaller than a pixel
                o.spots.extend((0..circle.count).take_while(|_| circle.count <= 1000).map(|k| {
                    let at = circle.center(k);
                    Spot { center: [at.x as f32, -at.y as f32], hole: circle.hole as f32, roller, hidden: false }
                }));
            }
        }
        match &pp.features {
            Features::Rack(_) => {}
            Features::Ring { outer_radius, bolts } => {
                o.ring_outer = Some(*outer_radius as f32);
                let holes = bolts.iter().flat_map(|b| (0..b.count).take_while(|_| b.count <= 1000).map(|k| (b.center(k), b.hole)));
                o.spots.extend(holes.map(|(at, hole)| Spot::hole(at, hole)));
            }
            Features::Cup(cup) => {
                let hole = cup.bend.as_ref().map_or_else(|| circle(cup.inner), |b| around(&b.oval, cup.inner));
                o.hole = Some((flat(hole), cup.bottom != FlexBottom::Cup));
            }
            Features::External { bore, hubs, shafts, set_screw, .. } => {
                o.bore = bore.enabled.then(|| bore.clone());
                o.spokes = SpokePlan::of(pp).ok().flatten().map(|s| (s, s.spaces(tol).into_iter().map(flat).collect()));
                let [left, right] = [0, 1].map(|i| hubs[i].enabled.then_some(0.5 * hubs[i].diameter as f32));
                o.hub = left.unwrap_or(0.0).max(right.unwrap_or(0.0));
                // from the outer end inwards: what is thinner than something before it is hidden
                let mut covered = 0.0;
                let back = g.bevel().map(|b| b.flat[0] as f32);
                for r in shafts[0].iter().rev().map(|s| 0.5 * s.diameter as f32).chain(left).chain(back) {
                    o.circles.push((r, r > covered));
                    covered = r.max(covered);
                }
                o.circles.extend(right.filter(|_| right != left).map(|r| (r, false)));
                o.circles.extend(g.throat().map(|t| (t.outer() as f32, true)));
                if set_screw.enabled && bore.enabled {
                    o.screws.push(0.0);
                    if set_screw.count >= 2 {
                        o.screws.push(set_screw.angle(bore.shape).to_radians() as f32);
                    }
                }
            }
        }
        out.push(o);
    }
    if let Some(b) = &plan.bearing {
        // between the flexspline and the wave generator
        let last = out.pop();
        out.extend(bearing_outlines(b));
        out.extend(last);
    }
    if plan.rollers.is_some() {
        // the cam lies over the disc
        out.reverse();
    }
    Ok(out)
}

fn circle(r: f64) -> Vec<V3> {
    (0..360).map(|i| v2(r, 0.0).rot_z((i as f64).to_radians())).collect()
}

/// The part of a rack around a pinion with this tip radius at the origin.
fn rack_outline(pp: &PartPlan, bar: &Bar, pinion: f64, tol: f64, color: [f32; 3]) -> Result<Outline, String> {
    let (sn, cs) = pp.place.rot.sin_cos();
    let near = -(pp.place.x * cs + pp.place.y * sn);
    let [start, end] = bar.ends();
    let [x0, x1] = [start.max(near - 2.0 * pinion), end.min(near + 2.0 * pinion)];
    let middle = space_middle(&pp.gear, -pp.place.z);
    let placed = |p: V3| {
        let q = pp.place.apply(p);
        [q.x as f32, q.y as f32]
    };
    let outline = RackOutline::new(&pp.gear, 0.0)?;
    let teeth = if (x1 - x0) / outline.pitch <= MAX_DRAWN_TEETH {
        outline.line(x0 - middle, x1 - middle, tol)
    } else {
        [x0, x1].map(|x| v2(x - middle, pp.gear.ra)).into()
    };
    Ok(Outline {
        name: pp.name.clone(),
        pts: teeth.into_iter().map(|p| placed(p + v2(middle, 0.0))).collect(),
        center: [pp.place.x as f32, pp.place.y as f32],
        back: Some(Back { corners: [x0, x1].map(|x| placed(v2(x, bar.back))), more: [x0 > start, x1 < end] }),
        rot: pp.place.rot as f32,
        color,
        ..Default::default()
    })
}

/// Whether the threads of a worm are not too many to be drawn.
pub(super) fn threads_visible(g: &GearGeom) -> bool {
    g.z as f64 * g.turn(g.face_width).abs() / TAU <= MAX_DRAWN_TEETH
}

/// A bevel gear as it is seen square to both axes.
fn bevel_view(pp: &PartPlan, b: &Bevel, tol: f64) -> Result<SideView, String> {
    let g = &pp.gear;
    let Features::External { hubs, shafts, .. } = &pp.features else { return Err(String::new()) };
    let [left, right] = stacks(hubs, shafts, b.length)?;
    let [heel, toe] = [1.0, b.toe].map(|size| b.at(b.tip, size)).map(|(r, z)| (z, r));
    // the front face lies behind the toes of the teeth
    let line = |s: &Section| s.z.map(|z| (z, s.r));
    let mut border: Vec<(f64, f64)> = left.sections.iter().rev().flat_map(line).collect();
    border.extend([(0.0, b.flat[0]), heel, toe]);
    border.extend(right.sections.iter().filter(|s| s.z[1] > toe.0).flat_map(line).map(|(z, r)| (z.max(toe.0), r)));
    let whole = [border[0].0, border[border.len() - 1].0];
    // long shafts would make the picture too small
    let border = between(&border, -0.8 * b.distance, b.apex.max(toe.0) + 0.5 * b.distance);
    let (from, to) = (border[0].0, border[border.len() - 1].0);

    let mover = pp.place.mover();
    let seen = |p: V3| [p.x as f32, p.z as f32];
    let up = pp.place.axis.cross(V3::Y);
    let at = |(z, r): (f64, f64)| seen(mover(v3(0.0, 0.0, z)) + up * r);
    let mut edges = Vec::new();
    if !left.sections.is_empty() {
        edges.push([1.0, -1.0].map(|side| at((0.0, side * b.flat[0]))).to_vec());
    }
    if g.z as f64 <= MAX_DRAWN_TEETH {
        let [one, other] = tip_edges(b);
        let lines = [heel_line(b, tol), one, other];
        for turn in (0..g.z).map(|k| TAU * k as f64 / g.z as f64) {
            for line in &lines {
                // the half of the gear on this side of both axes
                let points: Vec<V3> = line.iter().map(|p| mover(p.rot_z(turn))).collect();
                edges.extend(points.split(|p| p.y < 0.0).filter(|run| run.len() > 1).map(|run| run.iter().map(|p| seen(*p)).collect()));
            }
        }
    }
    Ok(SideView {
        axis: [at((from, 0.0)), at((to, 0.0))],
        borders: [1.0, -1.0].map(|side| border.iter().map(|&(z, r)| at((z, side * r))).collect()),
        edges,
        pitch: (TAU * toe.1 / g.z as f64) as f32,
        more: [from > whole[0], to < whole[1]],
    })
}

/// A worm as it is seen from the left side of its wheel, which has the tip radius `wheel`.
fn worm_view(pp: &PartPlan, wheel: f64, tol: f64) -> Result<SideView, String> {
    let g = &pp.gear;
    let Features::External { hubs, shafts, .. } = &pp.features else { return Err(String::new()) };
    let stacks = stacks(hubs, shafts, g.face_width)?;
    let [left, right] = &stacks;
    // the sections of both sides go outwards
    let line = |s: &Section| s.z.map(|z| (z, s.r));
    let before: Vec<(f64, f64)> = left.sections.iter().rev().flat_map(line).collect();
    let after: Vec<(f64, f64)> = right.sections.iter().flat_map(line).collect();
    // long shafts would make the picture too small
    let reach = (1.3 * wheel).max(0.6 * g.face_width);
    let middle = -pp.place.y;
    let (from, to) = (left.end.max(middle - reach), right.end.min(middle + reach));
    let placed = |(z, r): (f64, f64), up: f64| [(pp.place.x + up * r) as f32, (pp.place.y + z) as f32];

    // the direction of the wheel in the worm, which looks towards it from below
    let up = -pp.place.rot;
    let drawn = threads_visible(g);
    let border = |at: f64, sign: f64| -> Result<Vec<[f32; 2]>, String> {
        let threads = if drawn { thread_line(g, at, tol)? } else { vec![(0.0, g.ra), (g.face_width, g.ra)] };
        let line: Vec<(f64, f64)> = before.iter().copied().chain(threads).chain(after.iter().copied()).collect();
        Ok(between(&line, from, to).into_iter().map(|p| placed(p, sign)).collect())
    };
    // half of the threads can be seen from one side, however short they are
    let edges = if drawn && g.z as f64 <= 2.0 * MAX_DRAWN_TEETH { visible_edges(g, up) } else { Vec::new() };
    Ok(SideView {
        axis: [from, to].map(|z| placed((z, 0.0), 1.0)),
        borders: [border(up, 1.0)?, border(up + std::f64::consts::PI, -1.0)?],
        edges: edges.into_iter().map(|e| e.into_iter().map(|p| placed(p, 1.0)).collect()).collect(),
        pitch: (TAU * g.r / g.beta.tan() / g.z as f64) as f32,
        more: [from > left.end, to < right.end],
    })
}

/// A cam as it is seen from above. `disc`: radius of its disc.
fn cam_view(pp: &PartPlan, c: &Cam, disc: f64) -> Result<SideView, String> {
    let Features::External { hubs, shafts, .. } = &pp.features else { return Err(String::new()) };
    let [left, right] = stacks(hubs, shafts, c.length)?;
    let line = |s: &Section| s.z.map(|z| (z, s.r));
    // long shafts would make the picture too small
    let middle = 0.5 * c.length;
    let reach = (1.1 * disc).max(0.6 * c.length);
    let (from, to) = (left.end.max(middle - reach), right.end.min(middle + reach));
    let placed = |(z, up): (f64, f64)| [(pp.place.x + up) as f32, (z - middle) as f32];
    let drawn = c.twist().abs() / TAU * c.starts as f64 <= MAX_DRAWN_TEETH;
    let border = |side: f64| -> Vec<[f32; 2]> {
        // the own X axis points up
        let ribs = if drawn { c.contour(if side > 0.0 { 0.0 } else { TAU / 2.0 }) } else { vec![(0.0, c.outer), (c.length, c.outer)] };
        let line: Vec<(f64, f64)> =
            left.sections.iter().rev().flat_map(line).chain(ribs).chain(right.sections.iter().flat_map(line)).collect();
        between(&line, from, to).into_iter().map(|(z, r)| placed((z, side * r))).collect()
    };
    let edges = if drawn { c.visible_edges(0.0) } else { Vec::new() };
    Ok(SideView {
        axis: [from, to].map(|z| placed((z, 0.0))),
        borders: [border(1.0), border(-1.0)],
        edges: edges.into_iter().map(|e| e.into_iter().map(placed).collect()).collect(),
        pitch: (TAU * c.circle / (c.turns.abs() * c.starts as f64)) as f32,
        more: [from > left.end, to < right.end],
    })
}

/// What a chamfer leaves of the left face: arcs across the teeth or a parallel outline.
fn bevels(g: &GearGeom, tol: f64) -> Vec<Vec<V3>> {
    let c = g.chamfer.sizes()[0];
    if c <= 0.0 {
        return Vec::new();
    }
    if g.chamfer.edges == ChamferEdges::Profile {
        let closed = |mut line: Vec<V3>| {
            line.push(line[0]);
            line
        };
        return chamfer_line(g, c, tol).map(|tooth| closed(all_teeth(g, &tooth))).into_iter().collect();
    }
    // the teeth of a ring lie between its tooth spaces
    let r = if g.internal { g.ra + c } else { g.ra - c };
    let step = TAU / g.z as f64;
    let (start, half) = if g.internal { (0.5 * step, 0.5 * step - g.half_angle(r)) } else { (0.0, g.half_angle(r)) };
    (0..g.z)
        .map(|k| (0..=4).map(|i| v2(r, 0.0).rot_z(start + step * k as f64 + half * (0.5 * i as f64 - 1.0))).collect())
        .collect()
}

pub fn rgb(c: [f32; 3]) -> Color32 {
    Color32::from_rgb((c[0] * 255.0) as u8, (c[1] * 255.0) as u8, (c[2] * 255.0) as u8)
}

pub(super) fn mix(c: [f32; 3], t: [f32; 3], k: f32) -> Color32 {
    rgb([c[0] + (t[0] - c[0]) * k, c[1] + (t[1] - c[1]) * k, c[2] + (t[2] - c[2]) * k])
}

/// Fills an outline around `center`. The ribs of a cam may lean over, so that not all of it can be seen from
/// there.
pub(super) fn fill_outline(painter: &Painter, center: Pos2, pts: &[Pos2], fill: Color32) {
    // it would take too long for large ones, whose ribs are small
    if pts.len() <= 800 { fill_polygon(painter, pts, fill) } else { fan(painter, center, pts, fill) }
}

pub(super) fn fan(painter: &Painter, center: Pos2, pts: &[Pos2], fill: Color32) {
    let mut mesh = egui::Mesh::default();
    mesh.colored_vertex(center, fill);
    for p in pts {
        mesh.colored_vertex(*p, fill);
    }
    let n = pts.len() as u32;
    for i in 0..n {
        mesh.add_triangle(0, 1 + i, 1 + (i + 1) % n);
    }
    painter.add(Shape::mesh(mesh));
}

/// Fills the area between two lines with the same number of points.
pub(super) fn paint_strip(painter: &Painter, lines: impl Iterator<Item = [Pos2; 2]>, fill: Color32) {
    let mut mesh = egui::Mesh::default();
    for (i, pair) in lines.enumerate() {
        let i = 2 * i as u32;
        for p in pair {
            mesh.colored_vertex(p, fill);
        }
        if i > 0 {
            mesh.add_triangle(i - 2, i - 1, i);
            mesh.add_triangle(i - 1, i, i + 1);
        }
    }
    painter.add(Shape::mesh(mesh));
}

/// Fills the area between a line and its projection on the straight line `base`.
fn fill_down(painter: &Painter, line: &[Pos2], base: [Pos2; 2], fill: Color32) {
    let along = base[1] - base[0];
    let foot = |p: Pos2| base[0] + along * ((p - base[0]).dot(along) / along.length_sq());
    paint_strip(painter, line.iter().map(|p| [*p, foot(*p)]), fill);
}

/// Outline of a bar between two lines from its left to its right end, with a break line where it
/// goes on.
fn paint_outline(painter: &Painter, lines: [&[Pos2]; 2], more: [bool; 2], stroke: Stroke) {
    let ends = lines.map(|l| [l[0], l[l.len() - 1]]);
    let along = (ends[1][1] - ends[1][0]).normalized();
    let end = |from: Pos2, to: Pos2, more: bool| {
        let zigzag: &[(f32, f32)] = if more { &[(0.42, 0.0), (0.47, 4.0), (0.53, -4.0), (0.58, 0.0)] } else { &[] };
        zigzag.iter().map(move |&(t, side)| from + (to - from) * t + along * side)
    };
    let mut outline = lines[0].to_vec();
    outline.extend(end(ends[0][1], ends[1][1], more[1]));
    outline.extend(lines[1].iter().rev());
    outline.extend(end(ends[1][0], ends[0][0], more[0]));
    painter.add(Shape::closed_line(outline, stroke));
}

/// A piece of a rack between its teeth and the corners of its back.
pub(super) fn paint_bar(painter: &Painter, teeth: &[Pos2], back: [Pos2; 2], more: [bool; 2], fill: Color32, stroke: Stroke) {
    fill_down(painter, teeth, back, fill);
    paint_outline(painter, [teeth, &back], more, stroke);
}

fn circle_pts(c: Pos2, r: f32, n: usize) -> Vec<Pos2> {
    (0..n).map(|i| c + Vec2::angled(2.0 * PI * i as f32 / n as f32) * r).collect()
}

/// Bore cross-section polygon in local (unrotated) coordinates, y up.
pub(super) fn bore_pts(shape: BoreShape, size: f32) -> Vec<[f32; 2]> {
    match shape {
        BoreShape::Round => (0..72).map(|i| {
            let a = 2.0 * PI * i as f32 / 72.0;
            [size / 2.0 * a.cos(), size / 2.0 * a.sin()]
        })
        .collect(),
        BoreShape::Square | BoreShape::Hex => {
            let n = if shape == BoreShape::Square { 4 } else { 6 };
            let rc = size / 2.0 / (PI / n as f32).cos();
            (0..n)
                .map(|k| {
                    let a = 2.0 * PI * k as f32 / n as f32 - PI / n as f32;
                    [rc * a.cos(), rc * a.sin()]
                })
                .collect()
        }
    }
}

/// A tooth with the edges that get a chamfer drawn bold.
pub fn paint_chamfer_icon(painter: &Painter, c: Pos2, edges: ChamferEdges, ink: Color32) {
    let pts: Vec<Pos2> = [(-13.0, 7.0), (-7.0, 7.0), (-4.0, -7.0), (4.0, -7.0), (7.0, 7.0), (13.0, 7.0)].map(|(x, y)| c + vec2(x, y)).into();
    let bold = if edges == ChamferEdges::Tip { pts[2..4].to_vec() } else { pts.clone() };
    painter.add(Shape::line(pts, Stroke::new(1.0, ink)));
    painter.add(Shape::line(bold, Stroke::new(3.0, ink)));
}

/// A worm wheel with its rim drawn bold, as seen in a section.
pub fn paint_form_icon(painter: &Painter, c: Pos2, form: WheelForm, ink: Color32) {
    let deep = if form == WheelForm::Throated { 5.0 } else { 0.0 };
    let rim: Vec<Pos2> = (-6..=6).map(|i| i as f32 / 6.0).map(|t| c + vec2(9.0 * t, deep * (1.0 - t * t).sqrt() - 6.0)).collect();
    let mut all = rim.clone();
    all.extend([c + vec2(9.0, 7.0), c + vec2(-9.0, 7.0)]);
    painter.add(Shape::closed_line(all, Stroke::new(1.0, ink)));
    painter.add(Shape::line(rim, Stroke::new(2.6, ink)));
}

/// Small bore cross-section symbol, `r` = half the width across flats.
pub fn paint_bore_icon(painter: &Painter, c: Pos2, r: f32, shape: BoreShape, stroke: Stroke) {
    let pts = bore_pts(shape, 2.0 * r).into_iter().map(|q| c + vec2(q[0], -q[1])).collect();
    painter.add(Shape::closed_line(pts, stroke));
}

/// Paints gear outlines (viewed along the axis, X to the right) fitted into `rect` and returns
/// the scale and the transformation used. With a rack, a worm, a cam or a bevel pinion X points up, so that
/// they lie below their gears.
pub fn paint_outlines(painter: &Painter, rect: Rect, outlines: &[Outline], bg: Color32, ink: Color32) -> (f32, impl Fn([f32; 2]) -> Pos2) {
    let mut lo = [f32::MAX; 2];
    let mut hi = [f32::MIN; 2];
    let up = outlines.iter().any(|o| o.back.is_some() || o.side.is_some());
    let turned = move |p: [f32; 2]| if up { [p[1], p[0]] } else { p };
    for o in outlines {
        let r = o.ring_outer.unwrap_or(0.0);
        let more = o.back.as_ref().map_or([[o.center[0] - r, o.center[1] - r], [o.center[0] + r, o.center[1] + r]], |b| b.corners);
        let lines: Vec<&[[f32; 2]]> = o.side.as_ref().map_or(vec![&o.pts], |s| s.borders.iter().map(|b| &b[..]).collect());
        for p in lines.into_iter().flatten().copied().chain(more).map(turned) {
            for k in 0..2 {
                lo[k] = lo[k].min(p[k]);
                hi[k] = hi[k].max(p[k]);
            }
        }
    }
    let s = (rect.width() / (hi[0] - lo[0])).min(rect.height() / (hi[1] - lo[1]));
    let mid = [(lo[0] + hi[0]) / 2.0, (lo[1] + hi[1]) / 2.0];
    let c = rect.center();
    let tp = move |p: [f32; 2]| {
        let p = turned(p);
        pos2(c.x + (p[0] - mid[0]) * s, c.y - (p[1] - mid[1]) * s)
    };
    // rings first: the pinions are drawn inside them
    for o in outlines.iter().filter(|o| o.ring_outer.is_some()) {
        paint_gear(painter, o, &tp, s, bg, ink);
    }
    for o in outlines.iter().filter(|o| o.ring_outer.is_none()) {
        if let Some(side) = &o.side {
            paint_side(painter, o, side, &tp, s, ink);
        } else {
            paint_gear(painter, o, &tp, s, bg, ink);
        }
    }
    (s, tp)
}

/// A worm, a cam or a bevel gear from the side.
fn paint_side(painter: &Painter, o: &Outline, side: &SideView, tp: &dyn Fn([f32; 2]) -> Pos2, s: f32, ink: Color32) {
    let [above, below] = side.borders.each_ref().map(|b| b.iter().map(|p| tp(*p)).collect::<Vec<Pos2>>());
    let fill = mix(o.color, WHITE, 0.35);
    let axis = side.axis.map(tp);
    fill_down(painter, &above, axis, fill);
    fill_down(painter, &below, axis, fill);
    // very fine teeth would only make it black
    let line = Stroke::new(if side.pitch * s < 6.0 { 0.35 } else { 0.7 }, ink);
    for e in side.edges.iter().filter(|_| side.pitch * s > 2.5) {
        painter.add(Shape::line(e.iter().map(|p| tp(*p)).collect(), line));
    }
    paint_outline(painter, [&above, &below], side.more, Stroke::new(1.0, ink));
}

fn paint_gear(painter: &Painter, o: &Outline, tp: &dyn Fn([f32; 2]) -> Pos2, s: f32, bg: Color32, ink: Color32) {
    let stroke = Stroke::new(1.0, ink);
    let from = if o.from_left { Side::Left } else { Side::Right };
    let fill = mix(o.color, WHITE, 0.35);
    let cc = tp(o.center);
    let pts: Vec<Pos2> = o.pts.iter().map(|p| tp(*p)).collect();
    if let Some(back) = &o.back {
        paint_bar(painter, &pts, back.corners.map(tp), back.more, fill, stroke);
        return;
    }
    if let Some(ro) = o.ring_outer {
        painter.circle(cc, ro * s, fill, stroke);
        fan(painter, cc, &pts, bg);
    } else if o.cam {
        fill_outline(painter, cc, &pts, fill);
    } else {
        fan(painter, cc, &pts, fill);
    }
    painter.add(Shape::closed_line(pts, stroke));
    if let Some((hole, open)) = &o.hole {
        let pts: Vec<Pos2> = hole.iter().map(|p| tp(*p)).collect();
        fan(painter, cc, &pts, if *open { bg } else { mix(o.color, WHITE, 0.7) });
        painter.add(Shape::closed_line(pts, stroke));
    }
    for spot in &o.spots {
        let orange = part_color("roller", 3);
        let round = |r: f32, fill: Color32| {
            // small ones would only be black
            painter.circle(tp(spot.center), r * s, fill, Stroke::new((0.3 * r * s).min(1.0), ink));
        };
        match spot.roller {
            Some(r) if from == Side::Right => {
                round(r, mix(orange, WHITE, 0.25));
                round(spot.hole, mix(orange, WHITE, 0.6));
            }
            Some(_) => round(spot.hole, mix(orange, WHITE, 0.4)),
            None if spot.hidden => {
                let mut line = circle_pts(tp(spot.center), spot.hole * s, 48);
                line.push(line[0]);
                painter.extend(Shape::dashed_line(&line, Stroke::new(0.8, ink), 4.0, 3.0));
            }
            None => round(spot.hole, bg),
        }
    }
    let (sn, cs) = o.rot.sin_cos();
    let own = |q: [f32; 2]| tp([o.center[0] + q[0] * cs - q[1] * sn, o.center[1] + q[0] * sn + q[1] * cs]);
    if let Some((spokes, spaces)) = &o.spokes {
        if spokes.recessed[!o.from_left as usize] {
            // what lies deeper on this side is a little lighter
            painter.circle(cc, spokes.outer as f32 * s, mix(o.color, WHITE, 0.5), stroke);
            painter.circle(cc, spokes.inner as f32 * s, fill, stroke);
        }
        for space in spaces {
            let pts: Vec<Pos2> = space.iter().map(|q| own(*q)).collect();
            fill_polygon(painter, &pts, bg);
            painter.add(Shape::closed_line(pts, stroke));
        }
    }
    if let Some(bore) = &o.bore {
        let mut bp: Vec<Pos2> = bore_pts(bore.shape, bore.size as f32).into_iter().map(own).collect();
        if bore.depth > 0.0 && bore.side != from {
            bp.push(bp[0]);
            painter.extend(Shape::dashed_line(&bp, stroke, 4.0, 3.0));
            return;
        }
        fan(painter, cc, &bp, if bore.depth > 0.0 { mix(o.color, WHITE, 0.7) } else { bg });
        painter.add(Shape::closed_line(bp, stroke));
    }
}

/// The gear set with its center distance and numbers of teeth. `gears` are the names of the two
/// gears that belong to z1 and z2, `more` further symbols with their texts.
pub fn paint_set(pen: &Pen, rect: Rect, outlines: &[Outline], gears: [(&str, u32); 2], distance: f64, more: &[(&'static str, String)]) {
    let find = |name: &str| outlines.iter().find(|o| o.name == name);
    let (Some(o1), Some(o2)) = (find(gears[0].0), find(gears[1].0)) else { return };
    let art = Rect::from_min_max(rect.min + vec2(64.0, 4.0), rect.max - vec2(64.0, 34.0));
    let (s, tp) = paint_outlines(pen.p, art, outlines, pen.bg, pen.ink);
    let (c1, c2) = (tp(o1.center), tp(o2.center));

    // center distance below the gears
    let yd = art.bottom() + 9.0;
    for c in [c1, c2] {
        pen.p.line_segment([c - vec2(4.0, 0.0), c + vec2(4.0, 0.0)], Stroke::new(0.8, pen.ink));
        pen.axis(c - vec2(0.0, 5.0), pos2(c.x, yd + 4.0));
    }
    pen.dim("a", pos2(c1.x, yd), pos2(c2.x, yd));
    pen.sym_as(pos2((c1.x + c2.x) / 2.0, yd + 5.0), Align2::CENTER_TOP, "a", &format!("a = {distance:.3} mm"));

    // numbers of teeth beside the gears, each on the side where its gear is
    for (sym, o, (_, z), left) in [("z1", o1, gears[0], c1.x <= c2.x), ("z2", o2, gears[1], c1.x > c2.x)] {
        let side = if left { -1.0 } else { 1.0 };
        let r = match o.ring_outer {
            Some(ro) => 0.5 * (ro + o.pts.iter().map(|p| p[0].hypot(p[1])).fold(0.0, f32::max)),
            None => 0.72 * o.pts.iter().map(|p| (p[0] - o.center[0]).hypot(p[1] - o.center[1])).fold(0.0, f32::max),
        };
        let spot = tp(o.center) + vec2(side * 0.94, -0.34) * r * s;
        let x = if left { rect.left() + 58.0 } else { rect.right() - 58.0 };
        let at = pos2(x, spot.y);
        pen.p.line_segment([spot, at], Stroke::new(0.7, pen.ink));
        pen.p.circle_filled(spot, 2.0, pen.ink);
        let align = if left { Align2::RIGHT_CENTER } else { Align2::LEFT_CENTER };
        let sym_used = if pen.lit("z") { "z" } else { sym };
        pen.sym_as(at + vec2(side * 3.0, 0.0), align, sym_used, &format!("{sym} = {z}"));
    }
    for (k, (sym, text)) in more.iter().enumerate() {
        pen.sym_as(pos2(rect.left() + 4.0, rect.bottom() - 9.0 - 17.0 * k as f32), Align2::LEFT_CENTER, sym, text);
    }
}

/// A gear with a rack or a worm below it, and the distance from its axis to the pitch line of the
/// rack or to the axis of the worm.
pub(super) fn paint_stacked(pen: &Pen, art: Rect, outlines: &[Outline], gear: &Outline, distance: f64) -> (f32, impl Fn([f32; 2]) -> Pos2) {
    let (s, tp) = paint_outlines(pen.p, art, outlines, pen.bg, pen.ink);
    let (axis, line) = (tp(gear.center), tp([gear.center[0] - distance as f32, gear.center[1]]));
    let x = art.right() + 10.0;
    pen.p.line_segment([axis - vec2(0.0, 5.0), axis + vec2(0.0, 5.0)], Stroke::new(0.8, pen.ink));
    pen.axis(axis - vec2(5.0, 0.0), pos2(x + 4.0, axis.y));
    pen.axis(pos2(art.left(), line.y), pos2(x + 4.0, line.y));
    pen.dim("a", pos2(x, axis.y), pos2(x, line.y));
    pen.sym_as(pos2(x + 6.0, 0.5 * (axis.y + line.y)), Align2::LEFT_CENTER, "a", &format!("a = {distance:.3} mm"));
    (s, tp)
}

/// Text at the left border with a line to a spot in the drawing.
pub(super) fn leader(pen: &Pen, left: f32, spot: Pos2, sym: &str, text: &str) {
    let at = pos2(left + 52.0, spot.y);
    pen.p.line_segment([spot, at], Stroke::new(0.7, pen.ink));
    pen.p.circle_filled(spot, 2.0, pen.ink);
    pen.sym_as(at - vec2(3.0, 0.0), Align2::RIGHT_CENTER, sym, text);
}

/// Radius of what `pts` shows.
pub(super) fn radius(o: &Outline) -> f32 {
    o.pts.iter().map(|p| (p[0] - o.center[0]).hypot(p[1] - o.center[1])).fold(0.0, f32::max)
}

/// A rack below its pinion.
pub fn paint_rack_set(pen: &Pen, rect: Rect, outlines: &[Outline], teeth: u32, distance: f64, travel: f64) {
    let [pinion, _] = outlines else { return };
    let art = Rect::from_min_max(rect.min + vec2(6.0, 4.0), rect.max - vec2(136.0, 6.0));
    let (s, tp) = paint_stacked(pen, art, outlines, pinion, distance);
    leader(pen, rect.left(), tp(pinion.center) + vec2(-0.68, -0.25) * radius(pinion) * s, "z", &format!("z1 = {teeth}"));
    let lines = [("每轉移動", 0.0), (&*format!("{travel:.3} mm"), 16.0)];
    for (text, y) in lines {
        pen.text(rect.right_top() + vec2(-4.0, 10.0 + y), Align2::RIGHT_CENTER, text, pen.ink);
    }
}

/// A worm below its wheel. `teeth`: starts of the worm and teeth of the wheel.
pub fn paint_worm_set(pen: &Pen, rect: Rect, outlines: &[Outline], teeth: [u32; 2], distance: f64, ratio: &str) {
    let [worm, wheel] = outlines else { return };
    let art = Rect::from_min_max(rect.min + vec2(66.0, 4.0), rect.max - vec2(126.0, 6.0));
    let (s, tp) = paint_stacked(pen, art, outlines, wheel, distance);
    leader(pen, rect.left(), tp(wheel.center) + vec2(-0.68, -0.25) * radius(wheel) * s, "z", &format!("z2 = {}", teeth[1]));
    // below the shaft on the left side
    let half = worm.side.as_ref().map_or(0.0, |s| s.edges.iter().flatten().map(|p| p[1].abs()).fold(0.0, f32::max));
    let spot = tp([worm.center[0] - 0.8 * radius(worm), -0.86 * half]);
    leader(pen, rect.left(), spot, "z", &format!("z1 = {}", teeth[0]));
    pen.sym_as(rect.right_top() + vec2(-4.0, 10.0), Align2::RIGHT_CENTER, "i", ratio);
}

/// Two bevel gears with their axes, which meet in the apex of all their cones. `angle`: between the
/// axes [deg].
pub fn paint_bevel_set(pen: &Pen, rect: Rect, outlines: &[Outline], parts: &[PartPlan], angle: f64, ratio: &str) {
    let ([pinion, gear], [p1, p2]) = (outlines, parts) else { return };
    let (Some(b1), Some(b2), Some(side1), Some(side2)) = (p1.gear.bevel(), p2.gear.bevel(), &pinion.side, &gear.side) else { return };
    let art = Rect::from_min_max(rect.min + vec2(72.0, 34.0), rect.max - vec2(104.0, 24.0));
    let (s, tp) = paint_outlines(pen.p, art, outlines, pen.bg, pen.ink);
    let apex = tp(gear.center);
    let backs = [p1, p2].map(|p| tp([p.place.x as f32, p.place.z as f32]));
    // away from the apex along each axis
    let away = backs.map(|b| (b - apex).normalized());

    // axes with the numbers of teeth at their ends
    for (i, (sym, side)) in [("z1", side1), ("z2", side2)].into_iter().enumerate() {
        let end = tp(side.axis[0]) + away[i] * 9.0;
        pen.axis(end, apex - away[i] * 22.0);
        let align = if away[i].x < -0.7 { Align2::RIGHT_CENTER } else { Align2::CENTER_TOP };
        pen.sym_as(end + away[i] * 3.0, align, "z", &format!("{sym} = {}", parts[i].gear.z));
    }
    // where the pitch cones touch
    let (r, z) = b2.at(0.0, 1.0);
    pen.axis(apex, tp([-r as f32, z as f32]));
    pen.p.circle_filled(apex, 2.5, pen.ink);

    // angle between the axes, in front of the teeth
    let free = (b2.distance * b2.toe) as f32 * s;
    let start = away[1].angle();
    pen.angle("Σ", apex, (0.6 * free).clamp(12.0, 34.0), [start, start - (angle as f32).to_radians()]);
    // beside the apex, if neither gear nor axis is there
    let corner = rect.right_top() + vec2(-4.0, 10.0);
    let (at, align) = if (75.0..=100.0).contains(&angle) { (apex + vec2(12.0, -11.0), Align2::LEFT_CENTER) } else { (corner + vec2(0.0, 17.0), Align2::RIGHT_CENTER) };
    pen.sym_as(at, align, "Σ", &format!("Σ = {}°", (angle * 1e4).round() / 1e4));

    // from the apex to the back faces: above the gear, and beside the pinion away from the gear
    let text = |i: usize, a: f64| format!("A{} = {a:.3}", i + 1);
    let level = art.top() - 9.0;
    let top = backs[1] - vec2(0.0, b2.flat[0] as f32 * s);
    pen.thin(top - vec2(0.0, 2.0), pos2(top.x, level - 3.0));
    pen.thin(apex - vec2(0.0, 4.0), pos2(apex.x, level - 3.0));
    pen.dim("A", pos2(top.x, level), pos2(apex.x, level));
    pen.sym_as(pos2(0.5 * (top.x + apex.x), level - 3.0), Align2::CENTER_BOTTOM, "A", &text(1, b2.apex));
    let out = vec2(away[0].y, -away[0].x);
    let off = p1.gear.ra as f32 * s + 11.0;
    for (from, start) in [(apex, 4.0), (backs[0], b1.flat[0] as f32 * s + 2.0)] {
        pen.thin(from + out * start, from + out * (off + 4.0));
    }
    pen.dim("A", apex + out * off, backs[0] + out * off);
    pen.sym_as(apex.lerp(backs[0], 0.6) + out * (off + 5.0), Align2::LEFT_CENTER, "A", &text(0, b1.apex));
    pen.sym_as(corner, Align2::RIGHT_CENTER, "i", ratio);
}

/// Teeth of a bevel gear on its pitch cone, unrolled into a plane. The apex lies below. `toe`: size of
/// the small end compared to the large one, `step`: angle between two teeth there [rad], `angle`: of
/// the spiral [deg].
pub fn paint_spiral(pen: &Pen, rect: Rect, toe: f64, step: f64, angle: f64, hand: Hand, fill: Color32) {
    let area = Rect::from_min_max(rect.min + vec2(10.0, 8.0), rect.max - vec2(10.0, 20.0));
    let h = area.height();
    // large enough to see the teeth, but with some of the way to the apex
    let r = (0.62 * h / (1.0 - toe as f32)).clamp(h, 4.0 * h);
    let step = (step as f32).max(9.0 / r);
    let half = (0.34 * area.width() / r).min(1.0).asin().min(1.25);
    let apex = pos2(area.center().x, area.top() + r);
    let slope = (angle as f32).clamp(0.0, 60.0).to_radians().tan() * hand.sign() as f32;
    // `size`: 1 at the large end; `turn`: to the right in the middle of the face
    let halfway = 0.5 * (toe as f32).ln();
    let at = |turn: f32, size: f32| apex + Vec2::angled(turn + slope * (size.ln() - halfway) - 0.5 * PI) * r * size;
    let size = |i: usize| 1.0 + (toe as f32 - 1.0) * i as f32 / 16.0;
    let along = |turn: f32| -> Vec<Pos2> { (0..=16).map(|i| at(turn, size(i))).collect() };
    let painter = pen.p.with_clip_rect(rect.intersect(pen.p.clip_rect()));
    let line = Stroke::new(1.1, pen.ink);
    let n = (half / step - 0.5).max(1.0) as i32;
    let between = |ends: [f32; 2], fill: Color32| {
        let sides = ends.map(along);
        paint_strip(&painter, sides[0].iter().zip(&sides[1]).map(|(a, b)| [*a, *b]), fill);
        for side in sides {
            painter.add(Shape::line(side, line));
        }
    };
    for turn in (-n..=n).map(|k| k as f32 * step) {
        between([turn - 0.25 * step, turn + 0.25 * step], fill);
    }
    let end = (n as f32 + 0.5) * step;
    for turn in [-end, end] {
        painter.add(Shape::line(along(turn), line));
    }
    for size in [1.0, toe as f32] {
        painter.add(Shape::line((0..=48).map(|i| at(end * (i as f32 / 24.0 - 1.0), size)).collect(), line));
    }
    // the way to the apex, and the angle to it in the middle of the face
    let middle = 0.5 * (1.0 + toe as f32);
    let start = -slope * (middle.ln() - halfway);
    let c = at(start, middle);
    painter.extend(Shape::dashed_line(&[pos2(c.x, area.top() - 4.0), pos2(c.x, rect.bottom() - 17.0)], Stroke::new(0.8, pen.ink), 10.0, 3.0));
    let names = if hand == Hand::Right { "右旋" } else { "左旋" };
    let mut text = String::from("直齒，齒線指向錐頂");
    if slope != 0.0 {
        let col = if pen.lit("β") { HILITE_INK } else { pen.accent };
        painter.add(Shape::line((0..=16).map(|i| at(start, size(i))).collect(), Stroke::new(2.2, col)));
        let end = (at(start, 1.0) - c).angle();
        pen.angle("β", c, 0.92 * r * (1.0 - middle), [-0.5 * PI, end]);
        pen.sym(at(start, 1.0) + vec2(9.0 * hand.sign() as f32, 9.0), Align2::CENTER_CENTER, "β");
        text = format!("螺旋齒 β = {}° {names}", (angle * 1000.0).round() / 1000.0);
    }
    pen.text(pos2(rect.center().x, rect.bottom() - 9.0), Align2::CENTER_CENTER, &text, pen.ink);
}

/// End view of one gear seen from the left (-Z), local +X up like in the section drawing: left hub
/// and shaft solid, right hub hidden (dashed), set-screw directions as arrows.
pub fn paint_end_view(pen: &Pen, rect: Rect, o: &Outline) {
    let r_max = o.circles.iter().map(|c| c.0).fold(o.ring_outer.unwrap_or_else(|| radius(o)), f32::max).max(1e-3);
    let s = rect.width().min(rect.height()) / 2.0 / r_max;
    let c = rect.center();
    let tp = |p: [f32; 2]| pos2(c.x + p[1] * s, c.y - p[0] * s);
    let p = pen.p;
    paint_gear(p, o, &tp, s, pen.bg, pen.ink);
    let line = Stroke::new(1.0, pen.ink);
    let bevel = if pen.lit("C") { Stroke::new(2.0, HILITE_INK) } else { Stroke::new(0.7, pen.ink) };
    for b in &o.bevels {
        p.add(Shape::line(b.iter().map(|q| tp(*q)).collect(), bevel));
    }
    for &(r, visible) in &o.circles {
        if visible {
            p.circle_stroke(c, r * s, line);
        } else {
            let mut circle = circle_pts(c, r * s, 96);
            circle.push(circle[0]);
            p.extend(Shape::dashed_line(&circle, line, 5.0, 3.0));
        }
    }
    if let Some((spokes, _)) = &o.spokes {
        // across the second one, because a set screw lies above the first one
        let turn = TAU / spokes.count as f64;
        let at = |x: f64, y: f64| {
            let q = v2(x, y).rot_z(turn);
            tp([q.x as f32, q.y as f32])
        };
        let (middle, half) = (0.5 * (spokes.inner + spokes.outer), 0.5 * spokes.width);
        let ends = [at(middle, -half), at(middle, half)];
        pen.dim("Wa", ends[0], ends[1]);
        let out = (ends[1] - ends[0]).normalized();
        pen.sym(ends[1] + out * 11.0, Align2::CENTER_CENTER, "Wa");
        let corner = at(spokes.outer, 0.0) + (at(spokes.outer, 1.0) - at(spokes.outer, 0.0)).normalized() * -((half + spokes.fillet) as f32 * s);
        let inwards = (c - corner).normalized();
        pen.sym(corner + inwards * (spokes.fillet as f32 * s + 6.0) - out * 4.0, Align2::CENTER_CENTER, "R");
        pen.sym_as(rect.left_top() + vec2(2.0, 8.0), Align2::LEFT_CENTER, "Na", &format!("Na = {}", spokes.count));
    }
    let hub = o.hub * s;
    let r_in = o.bore.as_ref().map_or(0.0, |b| 0.5 * b.size as f32) * s;
    for a in &o.screws {
        let dir = vec2(a.sin(), -a.cos());
        let tail = c + dir * (hub + 16.0);
        let tip = c + dir * r_in;
        let col = if pen.lit("s") { HILITE_INK } else { RED };
        p.line_segment([tail, tip], Stroke::new(2.0, col));
        arrow_head(p, tip, tip - tail, col);
        pen.sym(tail + vec2(5.0, 0.0), Align2::LEFT_CENTER, "s");
    }
    p.line_segment([c - vec2(5.0, 0.0), c + vec2(5.0, 0.0)], Stroke::new(0.6, pen.ink));
    p.line_segment([c - vec2(0.0, 5.0), c + vec2(0.0, 5.0)], Stroke::new(0.6, pen.ink));
}

/// Small preset outlines for the assembly type cards.
pub fn type_illustrations() -> Vec<Vec<Outline>> {
    AssemblyKind::ALL
        .iter()
        .map(|&k| {
            let mut spec = example(k);
            spec.common.module = 1.0;
            match &mut spec.assembly {
                Assembly::Single { gear } => {
                    gear.teeth = 14;
                    gear.bore.size = 4.0;
                    gear.hub_left.enabled = false;
                }
                Assembly::Pair { pinion, gear, .. } => {
                    pinion.teeth = 11;
                    pinion.bore.size = 3.0;
                    pinion.hub_left.enabled = false;
                    gear.teeth = 19;
                    gear.bore.size = 4.0;
                }
                Assembly::Internal { pinion, ring, .. } => {
                    pinion.teeth = 12;
                    pinion.bore.size = 3.0;
                    ring.teeth = 30;
                }
                Assembly::Planetary { sun, planet, planet_count, .. } => {
                    sun.teeth = 12;
                    sun.bore.size = 3.0;
                    planet.teeth = 9;
                    planet.bore.size = 2.0;
                    *planet_count = 3;
                }
                Assembly::RackPinion { pinion, rack, .. } => {
                    pinion.teeth = 13;
                    pinion.bore.size = 4.0;
                    pinion.hub_left.enabled = false;
                    rack.teeth = 9;
                }
                Assembly::Worm { worm, wheel, .. } => {
                    spec.common.face_width = 6.0;
                    worm.pitch_diameter = 8.0;
                    let shaft = vec![ShaftStep { diameter: 4.0, length: 5.0 }];
                    (worm.shaft_left, worm.shaft_right) = (shaft.clone(), shaft);
                    wheel.teeth = 18;
                    wheel.bore.size = 4.0;
                    wheel.hub_left.enabled = false;
                }
                Assembly::Bevel { pinion, gear, .. } => {
                    spec.common.face_width = 5.0;
                    (pinion.teeth, gear.teeth) = (11, 17);
                    (pinion.hub_left.diameter, pinion.hub_left.length) = (5.0, 2.0);
                    (gear.hub_left.diameter, gear.hub_left.length) = (7.0, 2.0);
                }
                Assembly::RollerCam { cam, disc, rollers, .. } => {
                    (rollers.count, rollers.diameter, rollers.circle_diameter) = (14, 13.0, 104.0);
                    let shaft = vec![ShaftStep { diameter: 16.0, length: 14.0 }];
                    (cam.shaft_left, cam.shaft_right) = (shaft.clone(), shaft);
                    disc.bore.size = 18.0;
                    disc.bolts.enabled = false;
                }
                Assembly::StrainWave { flexspline, circular_spline, generator, .. } => {
                    *flexspline = Flexspline { teeth: 24, ..Default::default() };
                    circular_spline.bolts.enabled = false;
                    generator.bore.size = 5.0;
                }
                Assembly::StrainWaveLite { flexspline, circular_spline, arm, .. } => {
                    *flexspline = Flexspline { teeth: 24, ..Default::default() };
                    circular_spline.bolts.enabled = false;
                    (arm.hub_left.enabled, arm.set_screw.enabled) = (false, false);
                    arm.bore.size = 2.5;
                }
            }
            calc::plan(&spec).and_then(|p| gear_outlines(&p, 0.01)).unwrap_or_default()
        })
        .collect()
}

#[cfg(test)]
#[test]
fn every_type_card_has_a_picture() {
    for (kind, outlines) in AssemblyKind::ALL.iter().zip(type_illustrations()) {
        assert!(!outlines.is_empty(), "{kind:?}");
    }
}

// ---------------------------------------------------------------------------
// dimension legend

pub(super) const WHITE: [f32; 3] = [1.0, 1.0, 1.0];
const RED: Color32 = Color32::from_rgb(200, 40, 40);
pub(super) const HILITE: Color32 = Color32::from_rgb(255, 214, 64);
pub(super) const HILITE_INK: Color32 = Color32::from_rgb(150, 60, 0);

/// Drawing style of the legend. `hl` is the symbol of the input under the pointer.
pub struct Pen<'a> {
    pub p: &'a Painter,
    pub ink: Color32,
    pub bg: Color32,
    pub accent: Color32,
    pub hl: Option<&'a str>,
}

impl Pen<'_> {
    pub(super) fn lit(&self, sym: &str) -> bool {
        self.hl == Some(sym)
    }

    /// Text that stays inside the drawing: long numbers are moved away from its border.
    fn text_in(&self, size: f32, pos: Pos2, align: Align2, text: &str, color: Color32, marked: bool) {
        let galley = self.p.layout_no_wrap(text.into(), FontId::proportional(size), color);
        let (r, clip) = (align.anchor_size(pos, galley.size()), self.p.clip_rect());
        let shift = (clip.right() - 2.0 - r.right()).min(0.0) + (clip.left() + 2.0 - r.left()).max(0.0);
        let r = r.translate(vec2(shift, 0.0));
        if marked {
            let back = r.expand2(vec2(4.0, 1.0));
            self.p.rect(back, 3.0, HILITE, Stroke::new(1.0, HILITE_INK), egui::StrokeKind::Outside);
        }
        self.p.galley(r.min, galley, color);
    }

    fn text(&self, pos: Pos2, align: Align2, text: &str, color: Color32) {
        self.text_in(12.0, pos, align, text, color, false);
    }

    /// Dimension symbol, marked when its input is active.
    pub(super) fn sym(&self, pos: Pos2, align: Align2, sym: &str) {
        self.sym_as(pos, align, sym, sym)
    }

    pub(super) fn sym_as(&self, pos: Pos2, align: Align2, sym: &str, text: &str) {
        if self.lit(sym) {
            self.text_in(15.0, pos, align, text, HILITE_INK, true);
        } else {
            self.text(pos, align, text, self.accent);
        }
    }

    /// Dimension line with arrow heads at both ends.
    pub(super) fn dim(&self, sym: &str, a: Pos2, b: Pos2) {
        let (w, col) = if self.lit(sym) { (2.0, HILITE_INK) } else { (0.8, self.ink) };
        self.p.line_segment([a, b], Stroke::new(w, col));
        arrow_head(self.p, a, a - b, col);
        arrow_head(self.p, b, b - a, col);
    }

    /// Dimension of something too small for the arrows: they point at it from outside. `x`: its edges.
    pub(super) fn dim_outside(&self, sym: &str, x: [f32; 2], y: f32) {
        let (w, col) = if self.lit(sym) { (2.0, HILITE_INK) } else { (0.8, self.ink) };
        for (tip, dir) in [(x[0], 1.0), (x[1], -1.0)] {
            self.p.line_segment([pos2(tip - 14.0 * dir, y), pos2(tip, y)], Stroke::new(w, col));
            arrow_head(self.p, pos2(tip, y), vec2(dir, 0.0), col);
        }
    }

    /// Dimension line of an angle between two directions.
    pub(super) fn angle(&self, sym: &str, center: Pos2, r: f32, ends: [f32; 2]) {
        let (w, col) = if self.lit(sym) { (2.0, HILITE_INK) } else { (0.8, self.ink) };
        let sweep = ends[1] - ends[0];
        let at = |t: f32| center + Vec2::angled(ends[0] + sweep * t) * r;
        self.p.add(Shape::line((0..=24).map(|i| at(i as f32 / 24.0)).collect(), Stroke::new(w, col)));
        if r * sweep.abs() > 18.0 {
            for (t, near) in [(0.0, 5.0), (1.0, -5.0)] {
                arrow_head(self.p, at(t), at(t) - at(t + near / (r * sweep.abs())), col);
            }
        }
    }

    /// Center line.
    pub(super) fn axis(&self, a: Pos2, b: Pos2) {
        self.p.extend(Shape::dashed_line(&[a, b], Stroke::new(0.8, self.ink), 10.0, 3.0));
    }

    pub(super) fn thin(&self, a: Pos2, b: Pos2) {
        self.p.line_segment([a, b], Stroke::new(0.5, self.ink));
    }
}

pub(super) fn arrow_head(painter: &Painter, tip: Pos2, dir: Vec2, ink: Color32) {
    let d = dir.normalized();
    let n = vec2(-d.y, d.x);
    painter.add(Shape::convex_polygon(vec![tip, tip - d * 6.5 + n * 2.6, tip - d * 6.5 - n * 2.6], ink, Stroke::NONE));
}

/// Fills a polygon with few corners, which may have notches.
pub(super) fn fill_polygon(painter: &Painter, pts: &[Pos2], fill: Color32) {
    let mut mesh = egui::Mesh::default();
    for p in pts {
        mesh.colored_vertex(*p, fill);
    }
    let turn = |[a, b, c]: [Pos2; 3]| (b - a).x * (c - a).y - (b - a).y * (c - a).x;
    let around: f32 = (0..pts.len()).map(|i| turn([Pos2::ZERO, pts[i], pts[(i + 1) % pts.len()]])).sum();
    let mut left: Vec<usize> = (0..pts.len()).collect();
    while left.len() > 2 {
        let n = left.len();
        let corner = |i: usize| [left[(i + n - 1) % n], left[i], left[(i + 1) % n]];
        // a corner can be cut off if it points outwards and no other one lies in it
        let free = |i: &usize| {
            let [a, b, c] = corner(*i).map(|k| pts[k]);
            let inside = |p: Pos2| [[a, b, p], [b, c, p], [c, a, p]].iter().all(|t| turn(*t) * around > 0.0);
            turn([a, b, c]) * around >= 0.0 && !left.iter().any(|k| inside(pts[*k]))
        };
        let ear = (0..n).find(free).unwrap_or(0);
        let [a, b, c] = corner(ear).map(|k| k as u32);
        mesh.add_triangle(a, b, c);
        left.remove(ear);
    }
    painter.add(Shape::mesh(mesh));
}

/// Hatches a polygon.
pub(super) fn hatch_polygon(painter: &Painter, pts: &[Pos2], ink: Color32) {
    let stroke = Stroke::new(0.7, ink.gamma_multiply(0.6));
    let across = |p: Pos2| p.x + p.y;
    let ends = pts.iter().map(|p| across(*p)).fold([f32::MAX, f32::MIN], |e, v| [e[0].min(v), e[1].max(v)]);
    for k in (0..((ends[1] - ends[0]) / 6.0) as usize + 1).map(|i| ends[0] + 3.0 + 6.0 * i as f32) {
        let cut = |i: usize| {
            let (p, q) = (pts[i], pts[(i + 1) % pts.len()]);
            let (a, b) = (across(p) - k, across(q) - k);
            ((a < 0.0) != (b < 0.0)).then(|| p + (q - p) * (a / (a - b)))
        };
        let mut cuts: Vec<Pos2> = (0..pts.len()).filter_map(cut).collect();
        cuts.sort_by(|a, b| a.x.total_cmp(&b.x));
        for c in cuts.chunks_exact(2) {
            painter.line_segment([c[0], c[1]], stroke);
        }
    }
}

pub(super) fn hatch(painter: &Painter, r: Rect, ink: Color32) {
    let stroke = Stroke::new(0.7, ink.gamma_multiply(0.6));
    let clip = painter.with_clip_rect(r.intersect(painter.clip_rect()));
    let mut x = r.left() - r.height();
    while x < r.right() {
        clip.line_segment([pos2(x, r.bottom()), pos2(x + r.height(), r.top())], stroke);
        x += 6.0;
    }
}

/// Icons of the two ways to give the size of a gear set: a gear with z teeth, and two pitch
/// circles with the distance of their centers.
pub fn paint_mode_icon(painter: &Painter, rect: Rect, mode: SizingMode, ink: Color32) {
    let line = Stroke::new(1.3, ink);
    match mode {
        SizingMode::Teeth => {
            const Z: usize = 9;
            let c = rect.center();
            let r = rect.height() / 2.0;
            let half = PI / Z as f32;
            let tooth = [(-0.64, 0.74), (-0.36, 1.0), (0.36, 1.0), (0.64, 0.74)];
            let pts = (0..4 * Z).map(|i| {
                let (turn, k) = tooth[i % 4];
                c + Vec2::angled((2 * (i / 4)) as f32 * half - PI / 2.0 + turn * half) * r * k
            });
            painter.add(Shape::closed_line(pts.collect(), line));
            painter.text(c - vec2(0.0, 1.0), Align2::CENTER_CENTER, "z", FontId::proportional(15.0), ink);
        }
        SizingMode::CenterDistance => {
            let r1 = 0.19 * rect.width();
            let r2 = rect.width() / 2.0 - r1;
            let y = rect.top() + r2;
            let (c1, c2) = (pos2(rect.left() + r1, y), pos2(rect.right() - r2, y));
            painter.circle_stroke(c1, r1, line);
            painter.circle_stroke(c2, r2, line);
            let yd = rect.bottom() - 3.0;
            for c in [c1, c2] {
                painter.line_segment([c, pos2(c.x, yd + 3.0)], Stroke::new(0.8, ink));
            }
            painter.line_segment([pos2(c1.x, yd), pos2(c2.x, yd)], line);
            arrow_head(painter, pos2(c1.x, yd), vec2(-1.0, 0.0), ink);
            arrow_head(painter, pos2(c2.x, yd), vec2(1.0, 0.0), ink);
            painter.text(pos2(c2.x + 5.0, yd), Align2::LEFT_CENTER, "a", FontId::proportional(13.0), ink);
        }
    }
}

/// Basic rack tooth (ISO 53) with pitch, pressure angle, addendum and dedendum.
pub fn paint_rack(pen: &Pen, rect: Rect, common: &Common, fill: Color32) {
    let alpha = (common.pressure_angle as f32).to_radians();
    let ha = common.addendum_coef as f32;
    let hf = common.dedendum_coef as f32;
    let t = alpha.tan();
    // rack in module units: pitch = pi, tooth thickness on the reference line = pi/2
    let p = PI;
    let w_units = 3.0 * p;
    let base = -hf - 0.5;
    let s = ((rect.width() - 12.0) / w_units).min((rect.height() - 24.0) / (ha - base));
    let x0 = rect.center().x - w_units * s / 2.0;
    let yref = rect.top() + 23.0 + ha * s;
    let x = |u: f32| x0 + u * s;
    let y = |v: f32| yref - v * s;
    let c = [p / 2.0, 1.5 * p, 2.5 * p];
    let mut pts = vec![pos2(x(0.0), y(-hf))];
    for c in c {
        let tip = (p / 4.0 - ha * t).max(0.02);
        let root = (p / 4.0 + hf * t).min(p / 2.0);
        for (u, v) in [(c - root, -hf), (c - tip, ha), (c + tip, ha), (c + root, -hf)] {
            pts.push(pos2(x(u), y(v)));
        }
    }
    pts.push(pos2(x(w_units), y(-hf)));
    // fill with vertical strips down to the base (the outline is x-monotone)
    let mut mesh = egui::Mesh::default();
    for wp in pts.windows(2) {
        let (a, b) = (wp[0], wp[1]);
        if b.x - a.x < 1e-3 {
            continue;
        }
        let i = mesh.vertices.len() as u32;
        for q in [a, b, pos2(b.x, y(base)), pos2(a.x, y(base))] {
            mesh.colored_vertex(q, fill);
        }
        mesh.add_triangle(i, i + 1, i + 2);
        mesh.add_triangle(i, i + 2, i + 3);
    }
    pen.p.add(Shape::mesh(mesh));
    pen.p.add(Shape::line(pts, Stroke::new(1.2, pen.ink)));
    pen.axis(pos2(x(0.0), y(0.0)), pos2(x(w_units), y(0.0)));

    // pitch between the first two teeth
    let (pa, pb) = (x(c[0] - p / 4.0), x(c[1] - p / 4.0));
    let yp = y(ha) - 9.0;
    pen.thin(pos2(pa, y(0.0)), pos2(pa, yp - 3.0));
    pen.thin(pos2(pb, y(0.0)), pos2(pb, yp - 3.0));
    pen.dim("m", pos2(pa, yp), pos2(pb, yp));
    pen.sym_as(pos2((pa + pb) / 2.0, yp - 1.0), Align2::CENTER_BOTTOM, "m", "p = π × m");
    // addendum on the last tooth, dedendum in the gap before it
    let xh = x(c[2]);
    pen.dim("ha", pos2(xh, y(0.0)), pos2(xh, y(ha)));
    pen.sym(pos2(xh + 4.0, y(ha / 2.0)), Align2::LEFT_CENTER, "ha");
    let xf = x(c[2] - p / 2.0);
    pen.dim("hf", pos2(xf, y(0.0)), pos2(xf, y(-hf)));
    pen.sym(pos2(xf + 4.0, y(-hf / 2.0)), Align2::LEFT_CENTER, "hf");
    // pressure angle at the right flank of the middle tooth
    let f = pos2(x(c[1] + p / 4.0), y(0.0));
    let len = s * ha;
    let col = if pen.lit("α") { HILITE_INK } else { pen.accent };
    pen.p.line_segment([f, f - vec2(0.0, len * 1.25)], Stroke::new(0.8, pen.ink));
    pen.p.line_segment([f, f + vec2(-alpha.sin(), -alpha.cos()) * len * 1.25], Stroke::new(0.8, pen.ink));
    let arc = (0..=12).map(|i| f + Vec2::angled(-PI / 2.0 - alpha * i as f32 / 12.0) * len * 1.12).collect();
    pen.p.add(Shape::line(arc, Stroke::new(1.4, col)));
    pen.sym(f + vec2(3.0, -len * 1.1), Align2::LEFT_CENTER, "α");
}

/// Tooth traces on the outside of a gear, axis horizontal: straight, helical or herringbone.
/// A right-hand trace falls from left to right (like a right-hand screw lying on its side).
pub fn paint_teeth(painter: &Painter, r: Rect, beta: f32, herringbone: bool, hand: Hand, ink: Color32) {
    painter.rect_stroke(r, 0.0, Stroke::new(1.0, ink), egui::StrokeKind::Middle);
    let clip = painter.with_clip_rect(r.shrink(0.5).intersect(painter.clip_rect()));
    let c = r.center();
    let rise = r.width() / 2.0 * beta.tan() * hand.sign() as f32;
    let gap = (r.height() / 7.0).clamp(6.0, 13.0);
    let n = ((r.height() / 2.0 + rise.abs()) / gap) as i32 + 1;
    for i in -n..=n {
        let y = c.y + i as f32 * gap;
        let right = if herringbone { y - rise } else { y + rise };
        let pts = vec![pos2(r.left(), y - rise), pos2(c.x, y), pos2(r.right(), right)];
        clip.add(Shape::line(pts, Stroke::new(1.3, ink)));
    }
}

/// Tooth traces of a bevel gear on its unrolled pitch cone, whose apex lies below.
pub fn paint_bevel_teeth(painter: &Painter, r: Rect, beta: f32, hand: Hand, ink: Color32) {
    let apex = pos2(r.center().x, r.top() + 2.1 * r.height());
    let slope = beta.tan() * hand.sign() as f32;
    let radius = apex.y - r.top();
    // `turn` where the trace leaves the large end; at the small one the distance is half as large
    let at = |turn: f32, size: f32| apex + Vec2::angled(turn + slope * size.ln() - 0.5 * PI) * radius * size;
    let half = (0.5 * r.width() / radius).min(0.9).asin();
    let line = |f: &dyn Fn(f32) -> Pos2, width: f32| {
        painter.add(Shape::line((0..=16).map(|i| f(i as f32 / 16.0)).collect(), Stroke::new(width, ink)));
    };
    let toe = 0.56f32;
    for size in [1.0, toe] {
        line(&|t| at(half * (2.0 * t - 1.0) - slope * size.ln(), size), 1.0);
    }
    for side in [-half, half] {
        line(&|t| at(side - slope * (1.0 + (toe - 1.0) * t).ln(), 1.0 + (toe - 1.0) * t), 1.0);
    }
    let clip = |turn: f32| {
        // inside of the sector
        let mut run = Vec::new();
        for size in (0..=16).map(|i| 1.0 + (toe - 1.0) * i as f32 / 16.0) {
            if (turn + slope * size.ln()).abs() < half {
                run.push(at(turn, size));
            }
        }
        run
    };
    let step = 0.21;
    for k in -8..=8 {
        let run = clip(k as f32 * step - 0.5 * slope * toe.ln());
        if run.len() > 1 {
            painter.add(Shape::line(run, Stroke::new(1.3, ink)));
        }
    }
}

/// One turn of a thread, unrolled: around the worm it rises by its lead. `r`: pitch radius, `beta`:
/// helix angle [deg].
pub fn paint_lead(pen: &Pen, rect: Rect, r: f64, beta: f64, hand: Hand, fill: Color32) {
    let (gamma, around) = ((90.0 - beta).to_radians(), 2.0 * std::f64::consts::PI * r);
    let lead = around * gamma.tan();
    let area = Rect::from_min_max(rect.min + vec2(66.0, 8.0), rect.max - vec2(96.0, 38.0));
    // small angles are drawn larger to be visible
    let shown = gamma.tan().clamp(0.16, 1.6) as f32;
    let w = area.width().min(area.height() / shown);
    let (left, bottom) = (area.center().x - 0.5 * w, area.bottom());
    let corner = pos2(left, bottom);
    let (right, top) = (pos2(left + w, bottom), pos2(left + w, bottom - shown * w));
    // a left-handed thread rises to the other side
    let flip = |p: Pos2| if hand == Hand::Left { pos2(2.0 * left + w - p.x, p.y) } else { p };
    let line = Stroke::new(1.0, pen.ink);
    pen.p.add(Shape::convex_polygon(vec![flip(corner), flip(right), flip(top)], fill, line));
    let (width, col) = if pen.lit("γ") { (2.6, HILITE_INK) } else { (1.8, pen.accent) };
    pen.p.line_segment([flip(corner), flip(top)], Stroke::new(width, col));
    let angle = shown.atan();
    let arc = (0..=12).map(|i| flip(corner + Vec2::angled(-angle * i as f32 / 12.0) * 0.34 * w)).collect();
    pen.p.add(Shape::line(arc, Stroke::new(1.4, col)));
    let out = if hand == Hand::Left { -1.0 } else { 1.0 };
    let beside = |right: bool| if right == (out > 0.0) { Align2::LEFT_CENTER } else { Align2::RIGHT_CENTER };
    let text = format!("γ = {:.3}°", gamma.to_degrees());
    pen.sym_as(flip(corner) - vec2(8.0 * out, 6.0), beside(false), "γ", &text);
    let x = flip(right).x + 10.0 * out;
    pen.dim("lead", pos2(x, bottom), pos2(x, top.y));
    pen.text(pos2(x + 6.0 * out, 0.5 * (bottom + top.y)), beside(true), &format!("導程 {lead:.3}"), pen.ink);
    pen.dim("d", pos2(left, bottom + 9.0), pos2(left + w, bottom + 9.0));
    let hand = if hand == Hand::Right { "右旋" } else { "左旋" };
    pen.sym_as(pos2(left + 0.5 * w, bottom + 12.0), Align2::CENTER_TOP, "d", &format!("π × d = {around:.3}"));
    pen.text(rect.right_top() + vec2(-4.0, 10.0), Align2::RIGHT_CENTER, hand, pen.ink);
}

/// Helix angle legend, axis horizontal as in the section. `angle` in degrees.
/// `body` is the last character of what has the teeth: a wheel or a bar.
pub fn paint_helix(pen: &Pen, rect: Rect, angle: f64, herringbone: bool, hand: Hand, body: char, fill: Color32) {
    let beta = (angle as f32).clamp(0.0, 60.0).to_radians();
    let herring = herringbone && beta > 0.0;
    let r = Rect::from_center_size(rect.center() - vec2(0.0, 9.0), vec2(rect.width() * 0.46, rect.height() - 26.0));
    pen.p.rect_filled(r, 0.0, fill);
    paint_teeth(pen.p, r, beta, herring, hand, pen.ink);
    let hand = hand.sign() as f32;
    let c = r.center();
    pen.axis(pos2(r.left() - 16.0, c.y), pos2(r.right() + 16.0, c.y));
    if beta > 0.0 {
        // angle between the axis and the trace, in the left half
        let clip = pen.p.with_clip_rect(r.shrink(0.5).intersect(pen.p.clip_rect()));
        let a1 = PI + beta * hand;
        let len = r.width() * 0.36;
        let col = if pen.lit("β") { HILITE_INK } else { pen.accent };
        let arc = (0..=12).map(|i| c + Vec2::angled(PI + (a1 - PI) * i as f32 / 12.0) * len).collect();
        clip.line_segment([c, c + Vec2::angled(a1) * r.width()], Stroke::new(2.2, col));
        clip.add(Shape::line(arc, Stroke::new(1.8, col)));
        pen.sym(pos2(r.left() - 20.0, c.y - hand * 12.0), Align2::RIGHT_CENTER, "β");
    }
    let hand = if hand > 0.0 { "右旋" } else { "左旋" };
    let angle = (angle * 1000.0).round() / 1000.0;
    let txt = if beta <= 0.0 {
        format!("正齒{body} (β = 0°)")
    } else if herring {
        format!("人字齒{body} β = {angle}° (左半部{hand})")
    } else {
        format!("斜齒{body} β = {angle}° {hand}")
    };
    pen.text(pos2(c.x, r.bottom() + 5.0), Align2::CENTER_TOP, &txt, pen.ink);
}
