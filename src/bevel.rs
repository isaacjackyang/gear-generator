//! Bevel gears. Their axes meet in a point, the common apex of all their cones.
//!
//! The section of a bevel gear with a sphere around the apex always looks the same: towards the apex
//! it only gets smaller, and spiral teeth also turn. So a tooth is calculated once, at its large end
//! (the heel), and moved from there to the small end (the toe).
//!
//! On the sphere a crown gear takes the place of the rack. Its pitch cone is a plane and its flanks
//! are planes through the apex. The same crown gear cuts both gears of a pair, one on each of its
//! sides, so they run together as cylindrical gears do that are cut by the same rack. The rounded
//! tips of its teeth leave the fillets, and they undercut gears with few teeth.
//!
//! Both ends of the teeth are cones square to the pitch cone. Flat faces close the body behind the
//! heel and in front of the toe.

use crate::brep::*;
use crate::bspline::*;
use crate::calc::*;
use crate::geom::*;
use crate::mesh::FaceTris;
use crate::params::*;
use crate::profile::{cut_through, steps, too_deep};
use crate::teeth::{pieces_for, twist_tolerance};
use crate::turned::{down, up, wall};
use crate::worm::zero;
use std::f64::consts::{FRAC_PI_2, PI};
use std::ops::Range;

/// Accuracy [mm] of the curves on the conical ends. CAD systems look closer than 1e-7.
const FIT: f64 = 2e-8;

/// Least thickness of a tooth at its tip, in modules.
const LAND: f64 = 0.05;

// ---------------------------------------------------------------------------
// shape of a tooth

/// Upper flank of the tooth centered on the X axis. Its points are given by their height [mm] above
/// the pitch cone, measured at the heel square to the cone, and by their angle around the axis.
#[derive(Clone, Debug)]
struct Flank {
    /// Sine and cosine of the angle of the pitch cone and of the pressure angle.
    pitch: (f64, f64),
    pressure: (f64, f64),
    /// Distance [mm] of the pitch circle from the apex.
    distance: f64,
    /// Half of the angle that a tooth takes up on the crown gear.
    half: f64,
    /// Rounding at the tips of the crown gear, as angles seen from the apex: the radius, the depth of
    /// its center below the pitch plane and the distance of the center from the flank in that plane.
    rho: f64,
    depth: f64,
    offset: f64,
    /// Direction of the normal at the end of the fillet: the area hyperbolic sine of its tangent.
    normal: f64,
    /// Positions of the crown gear in which it touches the beginning and the end of the flank.
    ends: [f64; 2],
    /// The fillet cuts into the flank.
    undercut: bool,
    /// The requested rounding was too large.
    reduced: bool,
}

impl Flank {
    /// `x`: profile shift. Also returns the height of the tips, which is less than the given `tip` if
    /// the tooth would become pointed.
    fn new(s: &Sys, delta: f64, distance: f64, x: f64, tip: f64) -> Result<(Flank, f64), String> {
        // lengths at the heel as angles seen from the apex
        let m = s.mn / distance;
        let (sin, cos) = s.at.sin_cos();
        let half = (0.5 * PI * s.mt + 2.0 * x * s.mn * s.at.tan() - 0.5 * s.backlash) / (2.0 * distance);
        let root = (m * (s.hf - x)).atan();
        let offset = |rho: f64| {
            let depth = root - rho;
            ((rho.sin() + sin * depth.sin()) / (cos * depth.cos())).asin()
        };
        // half of what remains flat between the roundings at the tip of the crown gear
        let room = 0.5 * PI * s.mt / distance - half;
        let flat = |rho: f64| room - offset(rho);
        if !(flat(0.0) > 0.0) {
            return Err(too_deep(x + room.sin() * cos / (sin * m)));
        }
        let mut rho = s.rho * m;
        let reduced = !(flat(rho) >= 0.02 * m);
        if reduced {
            rho = zero(|rho| 0.02 * m - flat(rho), 0.0, rho, m);
        }
        let (depth, offset) = (root - rho, offset(rho));
        // the rounding begins where the line from the pitch element through its center is square to
        // the flank
        let end = -(cos * depth.sin() + sin * depth.cos() * offset.sin()).atan2(sin * depth.cos() * offset.cos());
        let mut f = Flank {
            pitch: delta.sin_cos(),
            pressure: (sin, cos),
            distance,
            half,
            rho,
            depth,
            offset,
            normal: (-end.cos() * cos / sin).asinh(),
            ends: [end, end],
            undercut: false,
            reduced,
        };

        // The flanks of small gears end in a cusp, as an involute does at its base circle. If the
        // crown gear reaches further, its rounding cuts into the flank.
        let need = s.at.tan() * delta.tan();
        let rise = |y: f64| y * (1.0 - (cos * y).powi(2)) - need;
        let top = (1.0 / (3f64.sqrt() * cos)).min(1.0);
        let cusp = (rise(top) > 0.0).then(|| -zero(rise, 0.0, top, need).asin());
        if let Some(cusp) = cusp.filter(|c| end < *c) {
            let lowest = f.flank(cusp).0;
            let from = zero(|t| f.fillet(t).0 - lowest, 0.0, 1.0, s.mn);
            // how far the fillet lies outside of the flank at the same height
            let beyond = |t: f64| {
                let (height, turn) = f.fillet(t);
                turn - f.flank(f.position(height, cusp)).1
            };
            let mut deepest = 0.0f64;
            let (mut last, mut cross) = (from, from);
            for t in steps(100).into_iter().map(|t| from + (1.0 - from) * t) {
                let gap = beyond(t);
                if gap >= 0.0 {
                    cross = if t == from { from } else { zero(beyond, last, t, f.half) };
                    break;
                }
                deepest = deepest.max(-gap);
                (last, cross) = (t, t);
            }
            let height = f.fillet(cross).0;
            f.ends[0] = f.position(height, cusp);
            f.normal *= cross;
            // the same limit as for cylindrical gears
            f.undercut = deepest * distance * f.pitch.0 > 3e-4 * s.mn;
        }

        // pointed teeth keep a small land
        let bottom = f.flank(f.ends[0]).0;
        let land = |height: f64| {
            let r = distance * f.pitch.0 + height * f.pitch.1;
            2.0 * r * s.beta.cos() * f.flank(f.position(height, f.ends[0])).1 / s.mn
        };
        let mut tip = tip;
        if land(tip) < LAND * (1.0 - 1e-6) {
            if !(land(bottom) > LAND) {
                return Err("齒形無效，齒頂過尖，請減小轉位 (tooth is pointed; reduce profile shift)".into());
            }
            tip = zero(|h| LAND - land(h), bottom, tip, 1.0);
        }
        f.ends[1] = f.position(tip, f.ends[0]);
        let gap = f.fillet(1.0).1 - f.flank(f.ends[0]).1;
        if !(tip - bottom > 1e-5 * s.mn && (f.flank(f.ends[1]).0 - tip).abs() < 1e-6 * s.mn && gap.abs() * distance < 1e-4 * s.mn) {
            return Err("齒頂低於齒面起點，請檢查齒數與轉位 (tip below the start of the flank)".into());
        }
        let width = |(height, turn): (f64, f64)| (distance * f.pitch.0 + height * f.pitch.1) * turn * s.beta.cos();
        if steps(60).into_iter().any(|t| width(f.fillet(t)) < 0.01 * s.mn) {
            return Err(cut_through());
        }
        Ok((f, tip))
    }

    /// Height and angle of a direction that is given by its parts along the pitch element, sideways
    /// and square to the pitch cone.
    fn seen(&self, along: f64, sideways: f64, square: f64) -> (f64, f64) {
        let (sin, cos) = self.pitch;
        let (out, up) = (along * sin + square * cos, along * cos - square * sin);
        let r = out.hypot(sideways);
        // without the difference of almost equal numbers
        let height = (square + cos * sideways * sideways / (r + out)) / (up * cos + r * sin);
        (self.distance * height, sideways.atan2(out))
    }

    /// Where the flank of the crown gear touches the tooth when it cuts the pitch plane at the angle
    /// `position`: on the great circle from the pitch element square to the flank.
    fn flank(&self, position: f64) -> (f64, f64) {
        let (sin, cos) = position.sin_cos();
        let near = sin * self.pressure.1;
        let (height, turn) = self.seen(1.0 - near * near, near * cos * self.pressure.1, near * self.pressure.0);
        (height, turn + (self.half - position) / self.pitch.0)
    }

    /// Point of the fillet, from the root (t = 0) to the flank (t = 1): where the rounding of the crown
    /// gear touches the tooth, on a great circle through the pitch element and its center.
    fn fillet(&self, t: f64) -> (f64, f64) {
        // The way along the rounding follows the angle, the movement of the crown gear its tangent.
        // With this parameter both are smooth, so that few points describe the curve.
        let normal = t * self.normal;
        let (sin, cos) = (normal.tanh(), 1.0 / normal.cosh());
        let center = (self.depth.sin() / cos).asin();
        let (far, near) = (center + self.rho).sin_cos();
        let (height, turn) = self.seen(near, far * sin, -far * cos);
        let position = (center.tan() * sin).atan() - self.offset;
        (height, turn + (self.half - position) / self.pitch.0)
    }

    /// Position of the crown gear in which it touches the flank at a height. `from`: position at the
    /// lower end of the flank.
    fn position(&self, height: f64, from: f64) -> f64 {
        zero(|s| self.flank(s).0 - height, from, FRAC_PI_2, height.abs().max(self.distance * self.half))
    }
}

/// What a bevel gear has beside a cylindrical one. Its back face lies at z = 0, the apex above it.
#[derive(Clone, Debug)]
pub struct Bevel {
    /// Angle between the axis and the pitch cone.
    pub pitch: f64,
    /// Cone distance [mm]: from the apex to the pitch circle at the heel.
    pub distance: f64,
    /// Heights [mm] of the tips and the roots above the pitch cone at the heel, square to the cone.
    pub tip: f64,
    pub root: f64,
    /// Size of the toe, the small end of the teeth, compared to the heel.
    pub toe: f64,
    /// Radii of the flat back and front face.
    pub flat: [f64; 2],
    /// Distance between them.
    pub length: f64,
    /// Height of the roots at the heel above the back face.
    pub back: f64,
    /// Height of the apex above the back face.
    pub apex: f64,
    flank: Flank,
    /// Angle between two teeth.
    step: f64,
    /// Turn of the teeth while ln(distance from the apex) grows by one.
    spiral: f64,
}

/// Segments of the outline of a tooth, counter-clockwise: fillet, flank, tip, flank, fillet and the
/// root up to the next tooth.
const SEGMENTS: usize = 6;
const TIP: usize = 2;
const ROOT: usize = 5;

impl Bevel {
    /// Angles between the axis and the cones of the tips and the roots.
    pub fn tip_angle(&self) -> f64 {
        self.pitch + (self.tip / self.distance).atan()
    }
    pub fn root_angle(&self) -> f64 {
        self.pitch + (self.root / self.distance).atan()
    }

    /// Turn of the teeth from the heel to the toe.
    pub fn twist(&self) -> f64 {
        self.spiral * self.toe.ln()
    }

    /// Whether the root fillet had to be made smaller, and its radius [mm] at the heel.
    pub fn reduced_fillet(&self) -> Option<f64> {
        self.flank.reduced.then_some(self.flank.rho * self.distance)
    }

    /// Distance from the axis and height above the back face of a point at a height above the pitch
    /// cone. `size`: 1 at the heel, `toe` at the toe.
    pub fn at(&self, height: f64, size: f64) -> (f64, f64) {
        let (sin, cos) = self.pitch.sin_cos();
        let (r, below) = (self.distance * sin + height * cos, self.distance * cos - height * sin);
        (size * r, self.apex - size * below)
    }

    /// Point of the heel at a height and an angle. The heel is a cone, whose points are a bit further
    /// away from the apex than the pitch circle; spiral teeth turn on the way.
    fn heel(&self, (height, turn): (f64, f64)) -> V3 {
        let (r, z) = self.at(height, 1.0);
        let further = 0.5 * (height / self.distance).powi(2).ln_1p();
        let (sin, cos) = (turn + self.spiral * further).sin_cos();
        v3(r * cos, r * sin, z)
    }

    /// Height and half of the width, as an angle, on the way up a tooth: the fillet (0) and the flank (1).
    fn side(&self, segment: usize, u: f64) -> (f64, f64) {
        let f = &self.flank;
        if segment == 0 { f.fillet(u) } else { f.flank(f.ends[0] + (f.ends[1] - f.ends[0]) * u) }
    }

    /// Point of the outline of the first tooth at the heel, `u` from 0 to 1 along a segment.
    fn outline(&self, segment: usize, u: f64) -> V3 {
        match segment {
            0 | 1 => {
                let (height, turn) = self.side(segment, u);
                self.heel((height, -turn))
            }
            TIP => {
                let (height, turn) = self.side(1, 1.0);
                self.heel((height, turn * (2.0 * u - 1.0)))
            }
            3 | 4 => self.heel(self.side(4 - segment, 1.0 - u)),
            _ => {
                let (height, turn) = self.side(0, 0.0);
                self.heel((height, turn + (self.step - 2.0 * turn) * u))
            }
        }
    }

    /// Parameters at which the chords of a segment stay within `tol`. The numbers are the same on both
    /// sides of a tooth.
    fn params(&self, segment: usize, tol: f64) -> Vec<f64> {
        match segment {
            0 | 1 => chord_params(|u| vec![self.outline(segment, u), self.outline(4 - segment, 1.0 - u)], tol),
            3 | 4 => self.params(4 - segment, tol).into_iter().rev().map(|u| 1.0 - u).collect(),
            TIP => {
                // The rows of points on the conical ends have as many as the tip; wider ones lie below it.
                let sides = [0, 1].map(|i| self.params(i, tol).into_iter().map(move |u| self.side(i, u)));
                steps(sides.into_iter().flatten().map(|(height, turn)| self.arc(height, 2.0 * turn, tol)).max().unwrap())
            }
            _ => {
                let (height, turn) = self.side(0, 0.0);
                steps(self.arc(height, self.step - 2.0 * turn, tol))
            }
        }
    }

    /// Number of chords for an arc at a height above the pitch cone.
    fn arc(&self, height: f64, sweep: f64, tol: f64) -> usize {
        arc_segments(self.at(height, 1.0).0, sweep, tol, 6f64.to_radians())
    }
}

/// Outline of one tooth at the heel.
pub fn heel_line(b: &Bevel, tol: f64) -> Vec<V3> {
    let mut line = vec![b.outline(0, 0.0)];
    for i in 0..SEGMENTS {
        line.extend(b.params(i, tol)[1..].iter().map(|&u| b.outline(i, u)));
    }
    line
}

/// The same seen along the axis.
pub fn tooth_line(b: &Bevel, tol: f64) -> Vec<V3> {
    heel_line(b, tol).into_iter().map(|p| p.with_z(0.0)).collect()
}

/// Edges of the tip of this tooth, from the heel to the toe.
pub fn tip_edges(b: &Bevel) -> [Vec<V3>; 2] {
    let (height, turn) = b.side(1, 1.0);
    let n = if b.spiral == 0.0 { 1 } else { 16 };
    let size = |i: usize| 1.0 + (b.toe - 1.0) * i as f64 / n as f64;
    [-turn, turn].map(|turn| (0..=n).map(|i| moved(b.apex, b.heel((height, turn)), motion(b.spiral, size(i)))).collect())
}

// ---------------------------------------------------------------------------
// solid

/// Size of a section and its turn compared to the heel, as a vector (size cos, size sin, size).
/// Points move linearly with it, so a B-spline of motions and one of points make a surface.
fn motion(spiral: f64, size: f64) -> V3 {
    let (sin, cos) = (spiral * size.ln()).sin_cos();
    v3(size * cos, size * sin, size)
}

/// Where a motion takes a point of the heel. `apex`: height of the apex.
fn moved(apex: f64, q: V3, m: V3) -> V3 {
    q.rot_cs(m.x, m.y).with_z(apex - (apex - q.z) * m.z)
}

/// Stretch of the teeth between two sections.
struct Sweep {
    spiral: f64,
    apex: f64,
    sizes: [f64; 2],
    motions: BSpline,
}

impl Sweep {
    fn new(b: &Bevel, sizes: [f64; 2], tol: f64) -> Sweep {
        let mut sweep = Sweep { spiral: b.spiral, apex: b.apex, sizes, motions: BSpline { degree: 1, knots: vec![], ctrl: vec![] } };
        sweep.motions = if b.spiral == 0.0 {
            BSpline { degree: 1, knots: vec![0.0, 0.0, 1.0, 1.0], ctrl: vec![sweep.motion(0.0), sweep.motion(1.0)] }
        } else {
            BSpline::fit_fn(|v| sweep.motion(v), tol)
        };
        sweep
    }

    fn motion(&self, v: f64) -> V3 {
        let [from, to] = self.sizes;
        motion(self.spiral, if v == 1.0 { to } else { from + (to - from) * v })
    }

    fn moved(&self, q: V3, m: V3) -> V3 {
        moved(self.apex, q, m)
    }

    /// The way of a point of the heel.
    fn path(&self, q: V3) -> BSpline {
        self.motions.map(|m| self.moved(q, m))
    }

    /// Surface that a curve of the heel sweeps.
    fn surface(&self, c: &BSpline) -> BSplineSurface {
        BSplineSurface {
            du: c.degree,
            dv: self.motions.degree,
            ku: c.knots.clone(),
            kv: self.motions.knots.clone(),
            ctrl: c.ctrl.iter().map(|&q| self.path(q).ctrl).collect(),
        }
    }
}

/// Segment of the outline of the first tooth at the heel.
struct Strip {
    /// Missing for the arcs of straight teeth, which are circles.
    curve: Option<BSpline>,
    /// Samples for the mesh.
    points: Vec<V3>,
}

/// Edges around the gear at one section, with the start of every segment.
struct Rim {
    verts: Vec<usize>,
    edges: Vec<usize>,
}

impl Bevel {
    fn sweeps(&self) -> Vec<Sweep> {
        let r = self.at(self.tip, 1.0).0;
        let n = pieces_for(self.twist(), r) as usize;
        let size = |i: usize| if i == n { self.toe } else { self.toe.powf(i as f64 / n as f64) };
        (0..n).map(|i| Sweep::new(self, [size(i), size(i + 1)], twist_tolerance(r))).collect()
    }

    fn strips(&self, tol: f64) -> Vec<Strip> {
        let start = |i: usize| self.outline(i, 0.0);
        let fit = FIT.max(1e-15 * self.distance);
        (0..SEGMENTS)
            .map(|i| {
                let end = if i + 1 < SEGMENTS { start(i + 1) } else { start(0).rot_z(self.step) };
                let curve = (self.spiral != 0.0 || !matches!(i, TIP | ROOT)).then(|| {
                    let mut c = BSpline::fit_smooth(|u| self.outline(i, u), fit);
                    c.ctrl[0] = start(i);
                    *c.ctrl.last_mut().unwrap() = end;
                    c
                });
                let points = self.params(i, tol).into_iter().map(|u| self.outline(i, u)).collect();
                Strip { curve, points }
            })
            .collect()
    }

    /// Adds the faces of the teeth with their conical ends and returns the outlines of the flat back
    /// and front face. With fewer than all `teeth` they are not closed, but show what a whole gear
    /// consists of; two are the least.
    pub fn build_teeth(&self, s: &mut Solid, teeth: u32, tol: f64) -> [Vec<OEdge>; 2] {
        let (strips, sweeps) = (self.strips(tol), self.sweeps());
        let n = SEGMENTS * teeth as usize;
        let turns: Vec<(f64, f64)> = (0..teeth).map(|t| (t as f64 * self.step).sin_cos()).collect();
        let turned = |q: V3, k: usize| {
            let (sin, cos) = turns[k / SEGMENTS];
            q.rot_cs(cos, sin)
        };

        let rims: Vec<Rim> = (0..=sweeps.len())
            .map(|l| {
                let (sweep, v) = if l == 0 { (&sweeps[0], 0.0) } else { (&sweeps[l - 1], 1.0) };
                let m = sweep.motion(v);
                let place = |q: V3, k: usize| sweep.moved(turned(q, k), m);
                let verts: Vec<usize> = (0..n).map(|k| s.vertex(place(strips[k % SEGMENTS].points[0], k))).collect();
                let edges = (0..n)
                    .map(|k| {
                        let strip = &strips[k % SEGMENTS];
                        let poly: Vec<V3> = strip.points.iter().map(|&q| place(q, k)).collect();
                        let curve = match &strip.curve {
                            Some(c) => Curve::BSpline(c.map(|q| place(q, k))),
                            None => {
                                let center = V3::Z * poly[0].z;
                                Curve::Circle { center, axis: V3::Z, xdir: V3::X, radius: poly[0].xy_norm() }
                            }
                        };
                        s.edge(curve, verts[k], verts[(k + 1) % n], poly)
                    })
                    .collect();
                Rim { verts, edges }
            })
            .collect();

        for (sweep, rims) in sweeps.iter().zip(rims.windows(2)) {
            let turn = self.spiral * (sweep.sizes[1] / sweep.sizes[0]).ln();
            let columns = if turn == 0.0 { 1 } else { arc_segments(self.at(self.tip, 1.0).0, turn, tol, 3f64.to_radians()) };
            let motions: Vec<V3> = steps(columns).into_iter().map(|v| sweep.motion(v)).collect();
            let way = |q: V3| motions.iter().map(|&m| sweep.moved(q, m)).collect::<Vec<_>>();
            let along: Vec<usize> = (0..n)
                .map(|k| {
                    let q = turned(strips[k % SEGMENTS].points[0], k);
                    let curve = if self.spiral == 0.0 { Curve::Line } else { Curve::BSpline(sweep.path(q)) };
                    s.edge(curve, rims[0].verts[k], rims[1].verts[k], way(q))
                })
                .collect();
            for k in 0..n {
                let (i, next) = (k % SEGMENTS, (k + 1) % n);
                let strip = &strips[i];
                let surface = match &strip.curve {
                    Some(c) => Surface::BSpline(sweep.surface(&c.map(|q| turned(q, k)))),
                    None => {
                        let toe = s.vertices[rims[1].verts[k]];
                        let half_angle = if i == TIP { self.tip_angle() } else { self.root_angle() };
                        Surface::Cone { origin: V3::Z * toe.z, axis: -V3::Z, xdir: V3::X, radius: toe.xy_norm(), half_angle }
                    }
                };
                // the faces share the points of their edges
                let mut grid: Vec<Vec<V3>> = strip.points.iter().map(|&q| way(turned(q, k))).collect();
                for (row, (a, b)) in grid.iter_mut().zip(s.edges[rims[0].edges[k]].poly.iter().zip(&s.edges[rims[1].edges[k]].poly)) {
                    (row[0], row[columns]) = (*a, *b);
                }
                grid[0].copy_from_slice(&s.edges[along[k]].poly);
                grid.last_mut().unwrap().copy_from_slice(&s.edges[along[next]].poly);
                let outline = vec![(rims[0].edges[k], true), (along[next], true), (rims[1].edges[k], false), (along[k], false)];
                s.face(surface, true, vec![outline], FaceMesh::Grid { g: grid, flip: false });
            }
        }
        [self.end(s, &rims[0], teeth as usize, 0, tol), self.end(s, &rims[rims.len() - 1], teeth as usize, 1, tol)]
    }

    /// Conical end of the teeth at the heel (0) or the toe (1) down to the flat face, whose outline is
    /// returned. Two seams divide it.
    fn end(&self, s: &mut Solid, rim: &Rim, teeth: usize, end: usize, tol: f64) -> Vec<OEdge> {
        let (r, z) = (self.flat[end], [0.0, self.length][end]);
        let half = teeth / 2;
        let corners = [0, half].map(|t| rim.verts[SEGMENTS * t]);
        let from = s.vertices[corners[0]].angle();
        let to = from + (s.vertices[corners[1]].angle() - from).rem_euclid(2.0 * PI);
        let point = |a: f64| v3(r * a.cos(), r * a.sin(), z);
        let inner = [from, to].map(|a| s.vertex(point(a)));
        let arcs = [[from, to], [to, from + 2.0 * PI]].map(|[a, b]| {
            let poly = steps(arc_segments(r, b - a, tol, 6f64.to_radians())).into_iter().map(|t| point(a + (b - a) * t)).collect();
            let curve = Curve::Circle { center: V3::Z * z, axis: V3::Z, xdir: V3::X, radius: r };
            let (v0, v1) = if a == from { (inner[0], inner[1]) } else { (inner[1], inner[0]) };
            s.edge(curve, v0, v1, poly)
        });
        let seams = [0, 1].map(|i| s.line(inner[i], corners[i]));
        for (i, range) in [0..half, half..teeth].into_iter().enumerate() {
            // towards the apex, counter-clockwise
            let outline = range.clone().flat_map(|t| (0..SEGMENTS).map(move |j| (rim.edges[SEGMENTS * t + j], true)));
            let mut outline: Vec<OEdge> = outline.chain([(seams[1 - i], false), (arcs[i], false), (seams[i], true)]).collect();
            let mut mesh = end_mesh(s, rim, range, arcs[i]);
            if end == 0 {
                outline = outline.into_iter().rev().map(|(e, forward)| (e, !forward)).collect();
                mesh.tris.iter_mut().for_each(|t| t.swap(1, 2));
            }
            let surface = Surface::Cone {
                origin: V3::Z * z,
                axis: V3::Z,
                xdir: s.vertices[corners[i]].with_z(0.0).normalized(),
                radius: r,
                half_angle: FRAC_PI_2 - self.pitch,
            };
            s.face(surface, end == 0, vec![outline], FaceMesh::Done(mesh));
        }
        vec![(arcs[0], true), (arcs[1], true)]
    }
}

/// Triangles of a conical end between some teeth and the inner circle `arc`; they face the apex. The
/// rows of points run around the axis, so they follow the cone.
fn end_mesh(s: &Solid, rim: &Rim, teeth: Range<usize>, arc: usize) -> FaceTris {
    let poly = |k: usize| &s.edges[rim.edges[k]].poly;
    let mut out = FaceTris::default();
    // turns and numbers of the points on the root circle, also below the teeth
    let mut root: Vec<(f64, u32)> = Vec::new();
    let mut turn = 0.0;
    for t in teeth.clone() {
        let k = SEGMENTS * t;
        let rise: Vec<V3> = poly(k).iter().chain(&poly(k + 1)[1..]).copied().collect();
        let fall: Vec<V3> = poly(k + 3).iter().chain(&poly(k + 4)[1..]).rev().copied().collect();
        let (tip, gap) = (poly(k + TIP), poly(k + ROOT));
        let (rows, columns) = (rise.len(), tip.len() - 1);
        let first = out.pts.len() as u32;
        let id = |row: usize, column: usize| first + (row * (columns + 1) + column) as u32;
        for (row, (a, b)) in rise.iter().zip(&fall).enumerate() {
            let sweep = (b.angle() - a.angle()).rem_euclid(2.0 * PI);
            out.pts.extend((0..=columns).map(|c| match c {
                0 => *a,
                _ if c == columns => *b,
                _ if row + 1 == rows => tip[c],
                _ => a.rot_z(sweep * c as f64 / columns as f64),
            }));
            if row > 0 {
                let below = (0..columns).map(|c| [id(row - 1, c), id(row, c), id(row, c + 1), id(row - 1, c + 1)]);
                out.tris.extend(below.flat_map(|[a, b, c, d]| [[a, b, c], [a, c, d]]));
            } else {
                root.extend((0..=columns).map(|c| (turn + sweep * c as f64 / columns as f64, id(0, c))));
                turn += sweep;
            }
        }
        // the root up to the next tooth, whose first point follows with it
        let sweep = (gap[gap.len() - 1].angle() - gap[0].angle()).rem_euclid(2.0 * PI);
        let last = gap.len() - if t + 1 == teeth.end { 0 } else { 1 };
        for (i, p) in gap[..last].iter().enumerate().skip(1) {
            root.push((turn + sweep * i as f64 / (gap.len() - 1) as f64, out.pts.len() as u32));
            out.pts.push(*p);
        }
        turn += sweep;
    }
    // triangles between the root circle and the inner circle
    let circle = &s.edges[arc].poly;
    let first = out.pts.len() as u32;
    out.pts.extend_from_slice(circle);
    let inner: Vec<(f64, u32)> = (0..circle.len()).map(|i| (turn * i as f64 / (circle.len() - 1) as f64, first + i as u32)).collect();
    let (mut i, mut j) = (0, 0);
    while i + 1 < root.len() || j + 1 < inner.len() {
        let next = |points: &[(f64, u32)], i: usize| points.get(i + 1).map_or(f64::MAX, |p| p.0);
        if next(&root, i) <= next(&inner, j) {
            out.tris.push([inner[j].1, root[i].1, root[i + 1].1]);
            i += 1;
        } else {
            out.tris.push([inner[j].1, root[i].1, inner[j + 1].1]);
            j += 1;
        }
    }
    out
}

// ---------------------------------------------------------------------------
// pair

/// Pinion and gear, and their mesh.
pub(crate) struct Set {
    pub parts: Vec<PartPlan>,
    pub mesh: MeshInfo,
}

/// Names of the two gears.
const NAMES: [(&str, &str); 2] = [("小齒輪", "pinion"), ("大齒輪", "gear")];

/// Two bevel gears. `hand`: +1 for a right-handed pinion, 0 for straight teeth; `angle`: between the
/// axes [deg]; `shift`: profile shift of the pinion.
pub(crate) fn plan(
    s: &Sys,
    hand: f64,
    angle: f64,
    shift: f64,
    parts: [&BevelPart; 2],
    msg: &mut Messages,
) -> Result<Set, String> {
    in_range("軸角", "shaft_angle", angle, limits::SHAFT_ANGLE)?;
    in_range("轉位係數", "profile_shift", shift, limits::BEVEL_SHIFT)?;
    for (part, (zh, _)) in parts.iter().zip(NAMES) {
        check_teeth(zh, part.teeth, 0.0)?;
    }
    let (sin, cos) = if angle == 90.0 { (1.0, 0.0) } else { angle.to_radians().sin_cos() };
    let s = &s.rounded();
    let teeth = parts.map(|p| p.teeth as f64);
    let deltas = [teeth[1] / teeth[0], teeth[0] / teeth[1]].map(|q| sin.atan2(q + cos));
    let distance = 0.5 * s.mt * teeth[0] / deltas[0].sin();
    let shifts = [shift, -shift];

    let wall = wall(s.mn);
    let mut max = f64::MAX;
    for i in 0..2 {
        let ((zh, en), (sin, cos)) = (NAMES[i], deltas[i].sin_cos());
        if distance * cos - (s.ha + shifts[i]) * s.mn * sin < 0.1 * s.mn {
            return Err(format!(
                "軸角 {angle}° 太大，{zh}會變成平面齒輪或內錐齒輪，請減小軸角或讓兩個齒數接近一些 \
                 (shaft_angle too large for these numbers of teeth: the {en} would be a crown gear or an internal bevel gear)"
            ));
        }
        let root = distance * sin - (s.hf - shifts[i]) * s.mn * cos;
        if root < 2.0 * wall {
            return Err(format!("{zh}: 齒根圓太小，請增加齒數或調整轉位 (root circle too small; use more teeth or another profile_shift)"));
        }
        // some material around the axis at the toe
        max = max.min(down(distance * (1.0 - wall * (1.0 + cos) / root)));
    }
    if s.face > max {
        return Err(format!(
            "齒寬 {} mm 太長：外錐距只有 {distance:.3} mm，齒寬最多 {max} mm，通常不超過外錐距的 1/3 \
             (face_width at most {max}, usually up to a third of the cone distance {distance:.3})",
            s.face
        ));
    }
    if s.face > distance / 3.0 * (1.0 + 1e-9) {
        msg.warnings.push(format!(
            "齒寬超過外錐距 {distance:.2} mm 的 1/3，小端的齒會很小，建議齒寬最多 {:.1} mm (face_width is more than a third of the cone distance)",
            (distance / 3.0 * 10.0).floor() / 10.0
        ));
    }

    let gear = |i: usize, msg: &mut Messages| one(s, [1.0, -1.0][i] * hand, deltas[i], distance, shifts[i], parts[i], i, msg);
    let (g1, g2) = (gear(0, msg)?, gear(1, msg)?);
    let [b1, b2] = [&g1, &g2].map(|g| g.bevel().expect("both are bevel gears"));
    // the flanks touch in the same position of the crown gear, which lies above the pitch cone of one
    // gear and below that of the other
    let [e1, e2] = [b1, b2].map(|b| b.flank.ends);
    let pitch = PI * s.mt / distance;
    let contact = (e1[1].min(-e2[0]) - e1[0].max(-e2[1])).max(0.0) / pitch;
    let mesh = MeshInfo {
        between: "pinion-gear".into(),
        parts: [0, 1],
        internal: false,
        center_distance: 0.0,
        shaft_angle_deg: Some(angle),
        working_pressure_angle_deg: s.at.to_degrees(),
        transverse_contact_ratio: contact,
        overlap_ratio: -s.beta.tan() * b1.toe.ln() / pitch,
        interference: None,
        cam: None,
        wave: None,
    };
    // a tooth of the pinion points to a tooth space of the gear, where the pitch cones touch
    let place1 = Placement { x: -b1.apex * sin, y: 0.0, z: b2.apex - b1.apex * cos, rot: 0.0, axis: v3(sin, 0.0, cos) };
    let place2 = Placement::upright(0.0, 0.0, 0.0, PI + PI / teeth[1]);
    let parts = [(g1, place1), (g2, place2)].into_iter().zip(parts).zip(NAMES).map(|(((gear, place), part), (zh, en))| PartPlan {
        name: en.into(),
        role: zh.into(),
        gear,
        features: ext_features(&part.as_gear()),
        place,
    });
    Ok(Set { parts: parts.collect(), mesh })
}

/// One of the two gears.
fn one(s: &Sys, hand: f64, delta: f64, distance: f64, x: f64, part: &BevelPart, i: usize, msg: &mut Messages) -> Result<GearGeom, String> {
    let (zh, en) = NAMES[i];
    let (sin, cos) = delta.sin_cos();
    let wall = wall(s.mn);
    let wanted = (s.ha + x) * s.mn;
    let (flank, tip) = Flank::new(s, delta, distance, x, wanted).map_err(|e| format!("{zh}: {e}"))?;
    let r = distance * sin;
    if tip < wanted {
        msg.notes.push(format!(
            "{zh}: 齒頂變尖，大端齒頂圓直徑由 {:.3} 縮小為 {:.3} mm (pointed tip truncated)",
            2.0 * (r + wanted * cos),
            2.0 * (r + tip * cos)
        ));
    }
    if flank.undercut {
        let fix = [("加大", "increase"), ("減小", "reduce")][i];
        msg.warnings.push(format!("{zh}: 齒數少，產生根切，可{}轉位係數改善 (undercut; {} profile_shift)", fix.0, fix.1));
    }

    // ---- the body
    let root = (x - s.hf) * s.mn;
    let rf = r + root * cos;
    let least = wall * sin;
    let back = if part.back_thickness == 0.0 {
        (2.0 * s.mn).min(0.15 * rf * delta.tan()).max(least)
    } else {
        let range = up(least)..=down((rf - wall) * delta.tan());
        in_range("背面厚度", &format!("{en}.back_thickness"), part.back_thickness, range)
            .map_err(|e| format!("{zh}: {e}；0 = 自動 (0 = automatic)"))?;
        part.back_thickness
    };
    let toe = 1.0 - s.face / distance;
    // the roots at the heel are so far below the apex
    let below = distance * cos - root * sin;
    let bevel = Bevel {
        pitch: delta,
        distance,
        tip,
        root,
        toe,
        flat: [rf - back / delta.tan(), toe * rf - wall * cos],
        length: back + (1.0 - toe) * below - wall * sin,
        back,
        apex: back + below,
        step: 2.0 * PI / part.teeth as f64,
        spiral: -hand * s.beta.tan() / sin,
        flank,
    };
    Ok(GearGeom {
        z: part.teeth,
        internal: false,
        mn: s.mn,
        mt: s.mt,
        alpha_n: s.an,
        alpha_t: s.at,
        beta: s.beta,
        x,
        r,
        rb: r * s.at.cos(),
        ra: r + tip * cos,
        rf,
        thinning: 0.5 * s.backlash,
        hf_coef: s.hf,
        rho_coef: s.rho,
        hand,
        herringbone: false,
        face_width: s.face,
        form: r + bevel.flank.flank(bevel.flank.ends[0]).0 * cos,
        undercut: bevel.flank.undercut,
        tip_path: None,
        offset: 0.0,
        chamfer: Chamfer::default(),
        kind: Kind::Bevel(Box::new(bevel)),
    })
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::build::build_part;
    use crate::mesh::mesh_solid;

    /// Teeth, shaft angle, face width and profile shift. No hubs, shafts and bores.
    fn set(teeth: [u32; 2], angle: f64, width: f64, shift: f64, edit: impl Fn(&mut Common)) -> Set {
        let mut c = Common { face_width: width, ..Default::default() };
        edit(&mut c);
        let hand = if c.helix_angle == 0.0 { 0.0 } else { c.helix_hand.sign() };
        let [pinion, gear] = teeth.map(|teeth| BevelPart { teeth, ..Default::default() });
        plan(&sys_of(&c).unwrap(), hand, angle, shift, [&pinion, &gear], &mut Messages::default()).unwrap()
    }

    fn sets() -> Vec<Set> {
        let plain = |_: &mut Common| {};
        vec![
            set([20, 40], 90.0, 12.0, 0.0, plain),
            set([20, 40], 90.0, 12.0, 0.0, |c| (c.helix_angle, c.backlash) = (35.0, 0.1)),
            set([17, 23], 60.0, 10.0, 0.2, |c| (c.helix_angle, c.helix_hand) = (20.0, Hand::Left)),
            set([24, 32], 120.0, 11.0, -0.1, |c| (c.pressure_angle, c.root_fillet_coef) = (25.0, 0.2)),
            // equal gears, nearly parallel axes, a crown gear nearly
            set([30, 30], 90.0, 12.0, 0.0, plain),
            set([25, 50], 10.0, 60.0, 0.1, plain),
            set([12, 60], 98.0, 15.0, 0.3, |c| c.root_fillet_coef = 0.0),
            // with undercut
            set([6, 12], 90.0, 4.0, 0.0, plain),
            set([8, 30], 90.0, 9.0, 0.0, |c| (c.helix_angle, c.pressure_angle) = (15.0, 14.5)),
            set([10, 25], 75.0, 8.0, -0.3, plain),
        ]
    }

    fn bevels(set: &Set) -> [&Bevel; 2] {
        [0, 1].map(|i| set.parts[i].gear.bevel().unwrap())
    }

    /// How deep a direction lies in the tooth of the crown gear behind the first tooth, as an angle.
    /// The crown gear is in the position in which its flank cuts the pitch plane at the angle `p`.
    fn depth(f: &Flank, q: V3, p: f64) -> f64 {
        let (sin, cos) = f.pitch;
        let q = q.rot_z((p - f.half) / sin);
        // along the pitch element, sideways, square to the pitch plane
        let q = v3(q.x * sin - q.z * cos, q.y, q.x * cos + q.z * sin);
        let normal = v3(-p.sin() * f.pressure.1, p.cos() * f.pressure.1, f.pressure.0);
        let center = v3(f.depth.cos() * (p + f.offset).cos(), f.depth.cos() * (p + f.offset).sin(), -f.depth.sin());
        let in_corner = normal.cross(center).dot(q) > 0.0 && q.angle() < center.angle();
        if in_corner {
            f.rho - q.cross(center).norm().asin()
        } else {
            normal.dot(q).asin().min(f.rho + f.depth + q.z.asin())
        }
    }

    /// Greatest depth of a direction in the crown gear while both turn, the gear up to 1.5 rad.
    fn deepest(f: &Flank, q: V3) -> f64 {
        let (n, reach) = (4000, 1.5 * f.pitch.0);
        let positions = (0..=n).map(|i| reach * (2.0 * i as f64 / n as f64 - 1.0));
        let best = positions.max_by(|a, b| depth(f, q, *a).total_cmp(&depth(f, q, *b))).unwrap();
        // closer
        let (mut lo, mut hi) = (best - 2.0 * reach / n as f64, best + 2.0 * reach / n as f64);
        for _ in 0..60 {
            let (a, b) = (hi - 0.618 * (hi - lo), lo + 0.618 * (hi - lo));
            if depth(f, q, a) > depth(f, q, b) { hi = b } else { lo = a }
        }
        depth(f, q, 0.5 * (lo + hi))
    }

    #[test]
    fn crown_gear_leaves_the_calculated_teeth() {
        let mut undercut = 0;
        for (i, set) in sets().iter().enumerate() {
            for b in bevels(set) {
                undercut += b.flank.undercut as u32;
                // segments of the tooth from its tip to the next tooth
                for segment in [3, 4, ROOT] {
                    for j in 0..=20 {
                        let u = j as f64 / 20.0 * if segment == ROOT { 0.5 } else { 1.0 };
                        let p = b.outline(segment, u);
                        // without the turn of spiral teeth
                        let further = (p.with_z(p.z - b.apex).norm() / b.distance).ln();
                        let q = p.with_z(p.z - b.apex).rot_z(-b.spiral * further).normalized();
                        let error = b.distance * deepest(&b.flank, q);
                        assert!(error.abs() < 1e-6, "set {i}, pitch angle {:.1}, segment {segment} at {u}: {error:.2e}", b.pitch.to_degrees());
                    }
                }
            }
        }
        assert!(undercut >= 4, "{undercut}");
    }

    /// Distance [mm] of a point from the tooth next to it, sideways; the sign of the first number tells
    /// on which side. Nothing above the tips.
    fn gap(b: &Bevel, p: V3) -> Option<(f64, f64)> {
        let (sin, cos) = b.pitch.sin_cos();
        let (r, below) = (p.xy_norm(), b.apex - p.z);
        let size = (r * sin + below * cos) / b.distance;
        let height = (r * cos - below * sin) / size;
        assert!(height > b.root - 1e-9, "{height} below the roots at {}", b.root);
        if height >= b.tip {
            return None;
        }
        let turn = p.angle() - b.spiral * (size.ln() + 0.5 * (height / b.distance).powi(2).ln_1p());
        let turn = turn - (turn / b.step).round() * b.step;
        let f = &b.flank;
        let half = if height > f.flank(f.ends[0]).0 {
            f.flank(f.position(height, f.ends[0])).1
        } else {
            f.fillet(zero(|t| f.fillet(t).0 - height, 0.0, 1.0, 1.0)).1
        };
        Some((turn, (turn.abs() - half) * r))
    }

    #[test]
    fn teeth_touch_and_never_cut_into_each_other() {
        for (i, set) in sets().iter().enumerate() {
            let [b1, b2] = bevels(set);
            let [p1, p2] = [&set.parts[0], &set.parts[1]];
            // on each side of a tooth
            let play = p1.gear.thinning;
            // undercut gears lose contact for a moment
            let expected = set.mesh.transverse_contact_ratio;
            let most = 1.1 * play + if expected < 1.0 { 0.03 } else { 1.5e-3 };
            let (z1, z2) = (p1.gear.z as f64, p2.gear.z as f64);
            let n = 120;
            let outline: Vec<V3> = (0..ROOT).flat_map(|s| (0..=n).map(move |j| (s, j as f64 / n as f64))).map(|(s, u)| b1.outline(s, u)).collect();
            for size in [1.0, 0.5 * (1.0 + b1.toe), b1.toe] {
                let sweep = Sweep { spiral: b1.spiral, apex: b1.apex, sizes: [size, size], motions: BSpline { degree: 1, knots: vec![], ctrl: vec![] } };
                let section: Vec<V3> = outline.iter().map(|&q| sweep.moved(q, motion(b1.spiral, size))).collect();
                let (positions, mut pairs) = (24, 0);
                for k in 0..positions {
                    let turn = b1.step * k as f64 / positions as f64;
                    let (mut from, mut to) = (p1.place, p2.place);
                    from.rot += turn;
                    to.rot -= turn * z1 / z2;
                    // the nearest points on both sides of the teeth
                    let mut nearest = [f64::MAX; 2];
                    for tooth in 0..p1.gear.z {
                        let mut touches = false;
                        for q in &section {
                            let p = from.apply(q.rot_z(b1.step * tooth as f64));
                            // only where the pitch cones touch
                            let direction = (p - V3::Z * b2.apex).normalized();
                            if direction.dist(v3(-b2.pitch.sin(), 0.0, -b2.pitch.cos())) * b2.distance > 6.0 * p1.gear.mt {
                                continue;
                            }
                            let d = p - v3(to.x, to.y, to.z);
                            let p = v3(d.dot(to.apply_dir(V3::X)), d.dot(to.apply_dir(V3::Y)), d.z);
                            if let Some((side, gap)) = gap(b2, p) {
                                let nearest = &mut nearest[(side > 0.0) as usize];
                                *nearest = nearest.min(gap);
                                touches |= side > 0.0 && gap < 4e-4;
                            }
                        }
                        pairs += touches as u32;
                    }
                    for gap in nearest {
                        assert!(gap > 0.95 * play * size - 1e-6 && gap < most, "set {i}, size {size}, position {k}: {gap}");
                    }
                }
                let ratio = pairs as f64 / positions as f64;
                let near = ratio > expected - 0.12 && ratio < expected + 0.25;
                assert!(near || play > 0.0, "set {i}, size {size}: {ratio} pairs of teeth touch, not {expected}");
            }
        }
    }

    #[test]
    fn solids_have_the_right_volume() {
        for (i, set) in sets().iter().enumerate() {
            for (part, b) in set.parts.iter().zip(bevels(set)) {
                // area of the heel as seen along the axis; the pitch cone and the heel are square to each other
                let line = tooth_line(b, 1e-6);
                let area = part.gear.z as f64 * line.windows(2).map(|w| 0.5 * w[0].cross(w[1]).z).sum::<f64>();
                let (cos, tan) = (b.pitch.cos(), b.pitch.tan());
                let cone = b.distance * area * (1.0 - b.toe.powi(3)) / (3.0 * cos);
                let flat = PI * tan / 3.0 * (b.flat[0].powi(3) - b.flat[1].powi(3));
                let mut solid = build_part(part, 2e-4).unwrap();
                let found = mesh_solid(&mut solid).unwrap().volume();
                let error = found / (cone - flat) - 1.0;
                assert!(error.abs() < 2e-4, "set {i} {}: {found} instead of {}", part.name, cone - flat);
            }
        }
    }

    #[test]
    fn contact_ratio_agrees_with_equivalent_spur_gears() {
        // spur gears with the radii of the cones at the heel, seen along the pitch element
        for (teeth, angle) in [([20, 40], 90.0), ([30, 30], 90.0), ([40, 60], 60.0), ([35, 45], 110.0), ([25, 50], 20.0)] {
            let set = set(teeth, angle, 5.0, 0.0, |_| {});
            let (sin, cos) = 20f64.to_radians().sin_cos();
            let path: f64 = bevels(&set).map(|b| b.distance * b.pitch.tan()).map(|r| ((r + 2.0).powi(2) - (r * cos).powi(2)).sqrt() - r * sin).iter().sum();
            let expected = path / (2.0 * PI * cos);
            let found = set.mesh.transverse_contact_ratio;
            assert!((found / expected - 1.0).abs() < 0.01, "{teeth:?} {angle}: {found} instead of {expected}");
        }
    }
}
