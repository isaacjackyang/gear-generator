//! Roller cams: a disc on which rollers stand in a circle, and a cylinder cam with a spiral groove
//! that turns it at a constant ratio.
//!
//! The axes of the rollers are parallel to that of the disc. The axis of the cam crosses it at a right
//! angle, so a roller passes the cam on an arc while the cam turns below it. The sides of the groove
//! are what the rollers leave of the cam on this way: they touch every roller on both sides, along
//! its whole depth, which is why there is no backlash.

use crate::brep::*;
use crate::bspline::*;
use crate::build::finished;
use crate::calc::*;
use crate::geom::*;
use crate::params::*;
use crate::turned::*;
use std::f64::consts::{FRAC_PI_2, PI};

/// Accuracy of the flanks from the ribs to the bottom of the groove, as a share of [`GearSpec::scale`].
const FIT: f64 = 1e-5;

/// Accuracy of the edges on the cylinders [mm]. CAD programs allow 1e-7 mm.
const EDGE_FIT: f64 = 3e-8;

/// Degree of the flanks and their edges along the groove.
const ALONG: usize = 5;

/// Largest turn of the cam [rad] between the two ends of a face.
const LAYER: f64 = 1.2;

/// Share of the core within which the sides of the rollers have to stay.
const CORE: f64 = 0.95;

/// Longest arc [rad] in a face around the axis. A face would otherwise meet itself behind the cam.
const ARC: f64 = 2.2;

/// Largest angle between the push of the cam and the way of a roller that makes sense.
const MAX_PRESSURE_ANGLE: f64 = 75.0;
/// Above this one the cam turns hard and wears.
const GOOD_PRESSURE_ANGLE: f64 = 45.0;

// ---------------------------------------------------------------------------
// cam

/// Cylinder cam with a spiral groove. Own frame: the axis is Z and the grooved part lies between z = 0
/// and its length. The disc is on the side of -Y and its axis on that of +X.
#[derive(Clone, Debug)]
pub struct Cam {
    /// Radius of the circle on which the rollers stand.
    pub circle: f64,
    /// Radius of the rollers with half of their play: what cuts the groove.
    pub tool: f64,
    /// Turns of the cam for one turn of the disc, negative with a left-handed groove.
    pub turns: f64,
    /// How far the circle of the rollers reaches beyond the axis of the cam.
    pub bulge: f64,
    /// Grooves side by side.
    pub starts: u32,
    /// Radius of the ribs beside the groove.
    pub outer: f64,
    /// Radius of the bottom of the groove.
    pub core: f64,
    /// Distance of the ends of the rollers from the axis.
    pub top: f64,
    pub length: f64,
}

/// Push of a cam on a roller at the depth `q` below its axis: angle between it and the way of the
/// roller, which the disc has turned by an angle with the sine `sin` from the middle of the cam. Of both
/// directions the one with the larger angle.
fn pressure_angle(circle: f64, turns: f64, sin: f64, q: f64) -> f64 {
    let (speed, sin) = (turns.abs() * q, sin.abs());
    let cos = (1.0 - sin * sin).max(0.0).sqrt();
    (speed * cos / (circle * circle + 2.0 * circle * speed * sin + speed * speed).sqrt()).min(1.0).acos()
}

/// Usual numbers for the size of a mesh: columns of both flanks together, and rows in relation to those that
/// the largest arc needs.
const FLANKS: f64 = 32.0;
const ROWS: f64 = 1.4;

impl Cam {
    /// Angle by which the disc turns while a roller goes from the middle to an end of the cam.
    pub fn reach(&self) -> f64 {
        (0.5 * self.length / self.circle).min(1.0).asin()
    }

    /// Angle by which the cam turns while a roller goes through the whole groove.
    pub fn twist(&self) -> f64 {
        2.0 * self.reach() * self.turns
    }

    /// Number of layers in which the grooved part is divided along the axis.
    pub fn layers(&self) -> f64 {
        (self.twist().abs() / LAYER).ceil().max(1.0)
    }

    /// Largest angle between the push of the cam and the way of a roller at the ends of the cam, and the
    /// angle in the middle.
    pub fn pressure_angles(&self) -> [f64; 2] {
        let middle = 0.5 * (self.top + self.outer);
        [pressure_angle(self.circle, self.turns, 0.5 * self.length / self.circle, self.top), pressure_angle(self.circle, self.turns, 0.0, middle)]
    }

    /// Thickness of the ribs at their thinnest place, which is at the bottom of the groove and usually at an
    /// end of the cam. Not positive if they are cut through.
    pub fn thinnest_rib(&self) -> f64 {
        [0.0, 0.25, 0.5, 0.75, 1.0].map(|t| self.rib(t * self.length, self.core)).into_iter().fold(f64::MAX, f64::min)
    }

    /// Thickness of a rib at the height `z` and the distance `r` from the axis: the way from there to the
    /// nearest point of its other flank within the cam.
    fn rib(&self, z: f64, r: f64) -> f64 {
        let turn = 2.0 * PI / self.starts as f64;
        // the rib lies between the end of a groove and the begin of the next one
        let sides = [1.0, -1.0].map(|side| self.border(z, r, side) + if side > 0.0 { turn } else { 0.0 });
        // height of a rib and a groove
        let pitch = turn / self.turns.abs() * self.circle;
        let nearest = |from: f64, side: f64| {
            let way = |h: f64| {
                let angle = self.border(h, r, side) + if side > 0.0 { turn } else { 0.0 } - from;
                (2.0 * r * (0.5 * angle).sin()).hypot(h - z)
            };
            let (mut lo, mut hi) = ((z - pitch).max(0.0), (z + pitch).min(self.length));
            for _ in 0..30 {
                let [a, b] = [0.45, 0.55].map(|t| mix([lo, hi], t));
                if way(a) < way(b) { hi = b } else { lo = a }
            }
            way(0.5 * (lo + hi))
        };
        let thickness = nearest(sides[0], -1.0).min(nearest(sides[1], 1.0));
        if sides[0] > sides[1] { thickness } else { -thickness }
    }

    /// Polar angle at which the groove begins (`side` = 1) or ends (-1) at the height `z`, at the
    /// distance `r` from the axis.
    fn border(&self, z: f64, r: f64, side: f64) -> f64 {
        let z = z - 0.5 * self.length;
        // direction from the axis of the roller to the point of the flank, measured from -X to Z: square
        // to the way of the roller past the surface of the cam at this depth
        let mut normal = FRAC_PI_2 * self.turns.signum();
        let (mut angle, mut best) = (0.0, f64::MAX);
        for _ in 0..100 {
            let (sin, cos) = normal.sin_cos();
            // angle by which the disc has turned when the roller touches the point
            let at = ((z - side * self.tool * sin) / self.circle).clamp(-1.0, 1.0).asin();
            let x = 2.0 * self.circle * (0.5 * at).sin().powi(2) - self.bulge - side * self.tool * cos;
            let q = (r * r - x * x).max(0.0).sqrt();
            angle = self.turns * at - q.atan2(x);
            let next = (self.circle * at.sin() + self.turns * q).atan2(self.circle * at.cos());
            let change = (next - normal).abs();
            // until rounding decides
            if change == 0.0 || (change < 1e-13 && change >= best) {
                break;
            }
            (normal, best) = (next, change);
        }
        angle
    }

    /// Heights between which the layers lie. The cam turns by the same angle in each of them.
    fn heights(&self) -> Vec<f64> {
        let n = self.layers() as usize;
        let mut out: Vec<f64> = (0..=n)
            .map(|i| 0.5 * self.length + self.circle * (self.reach() * (2.0 * i as f64 / n as f64 - 1.0)).sin())
            .collect();
        (out[0], out[n]) = (0.0, self.length);
        out
    }

    fn section(&self, z: f64) -> Section<'_> {
        let borders = |r: f64| [1.0, -1.0].map(|side| self.border(z, r, side));
        let [begin, end] = borders(self.outer);
        Section { cam: self, z, rib: [end, begin + 2.0 * PI / self.starts as f64], bottom: borders(self.core) }
    }

    /// About how many cells the mesh of a groove and the rib behind it has.
    pub fn cells(&self, tol: f64) -> f64 {
        let arc = |r: f64, sweep: f64| arc_segments(r, sweep, tol, 6f64.to_radians()) as f64;
        let across = |z: f64| {
            let s = self.section(z);
            arc(self.core, s.bottom[1] - s.bottom[0]) + arc(self.outer, s.rib[1] - s.rib[0])
        };
        let widest = [0.0, 0.5, 1.0].map(|t| across(t * self.length)).into_iter().fold(0.0, f64::max);
        let layers = self.layers();
        // both flanks need some, and the rows along the axis are divided again and again
        (widest + FLANKS) * layers * ROWS * arc(self.outer, self.twist() / layers)
    }

    /// Faces of a groove and the rib behind it, counter-clockwise.
    fn strips(&self) -> Vec<Strip> {
        // the arcs are longest at the ends or in the middle
        let sections = [0.0, 0.25, 0.5, 0.75, 1.0].map(|t| self.section(t * self.length));
        let parts = |arc: fn(&Section) -> [f64; 2]| {
            let longest = sections.iter().map(arc).map(|[a, b]| b - a).fold(0.0, f64::max);
            let n = (longest / ARC).ceil().max(1.0) as usize;
            (0..n).map(move |i| [i, i + 1].map(|i| i as f64 / n as f64))
        };
        let bottom = parts(|s| s.bottom).map(Strip::Bottom);
        let rib = parts(|s| s.rib).map(Strip::Rib);
        [Strip::Begin].into_iter().chain(bottom).chain([Strip::End]).chain(rib).collect()
    }

    /// Radii along the half plane that starts at the axis in the direction `at`: heights and radii.
    pub fn contour(&self, at: f64) -> Vec<(f64, f64)> {
        let mut line = Vec::new();
        let mut end = 0.0;
        for [a, b] in self.cuts(at) {
            if a > end {
                line.extend([(end, self.outer), (a, self.outer)]);
            }
            line.extend([(a, self.core), (b, self.core)]);
            end = b;
        }
        if end < self.length {
            line.extend([(end, self.outer), (self.length, self.outer)]);
        }
        line
    }

    /// Outline of the first groove and the rib behind it at the height `z`, counter-clockwise.
    pub fn outline(&self, z: f64, tol: f64) -> Vec<V3> {
        let section = self.section(z);
        let mut line = vec![section.point(Strip::Begin, 0.0)];
        for strip in self.strips() {
            line.extend(chord_params(|u| vec![section.point(strip, u)], tol).into_iter().skip(1).map(|u| section.point(strip, u)));
        }
        line
    }

    /// Edges of the ribs on the visible side of a cam that lies on its side. `up`: direction in the cam
    /// that points up. Each edge: heights, and how far above the axis it is seen.
    pub fn visible_edges(&self, up: f64) -> Vec<Vec<(f64, f64)>> {
        // close enough for smooth lines
        let steps = (self.twist().abs() / 0.2).ceil().clamp(8.0, 2000.0) as usize;
        let mut out = Vec::new();
        for side in [1.0, -1.0] {
            let edge: Vec<(f64, f64)> = (0..=steps)
                .map(|i| self.length * i as f64 / steps as f64)
                .map(|z| (z, self.border(z, self.outer, side) - up))
                .collect();
            for start in 0..self.starts.min(500) {
                let more = 2.0 * PI * start as f64 / self.starts as f64;
                let mut line: Vec<(f64, f64)> = Vec::new();
                for w in edge.windows(2) {
                    // half turns at both ends; the visible ones are even
                    let turns = [w[0], w[1]].map(|p| (p.1 + more) / PI);
                    let point = |t: f64| (mix([w[0].0, w[1].0], t), self.outer * (PI * mix(turns, t)).cos());
                    let visible = turns.map(|t| t.rem_euclid(2.0) < 1.0);
                    let change = turns[0].max(turns[1]).floor();
                    let at = ((change - turns[0]) / (turns[1] - turns[0])).clamp(0.0, 1.0);
                    if visible[0] {
                        if line.is_empty() {
                            line.push(point(0.0));
                        }
                        line.push(point(if visible[1] { 1.0 } else { at }));
                    } else if visible[1] {
                        line.extend([point(at), point(1.0)]);
                    }
                    if !visible[1] && !line.is_empty() {
                        out.push(std::mem::take(&mut line));
                    }
                }
                out.extend((!line.is_empty()).then_some(line));
            }
        }
        out
    }

    /// Where the half plane that starts at the axis in the direction `at` cuts the grooves: heights of
    /// both ends of each cut at half of the depth. The flanks are almost square to the axis there.
    pub fn cuts(&self, at: f64) -> Vec<[f64; 2]> {
        let turn = 2.0 * PI / self.starts as f64;
        let middle = 0.5 * (self.outer + self.core);
        // number of grooves that have begun or ended at a height
        let sides = if self.turns > 0.0 { [-1.0, 1.0] } else { [1.0, -1.0] };
        let passed = |z: f64, side: f64| self.turns.signum() * (self.border(z, middle, side) - at) / turn;
        let height = |k: f64, side: f64| {
            if passed(0.0, side) >= k {
                return 0.0;
            } else if passed(self.length, side) <= k {
                return self.length;
            }
            let (mut lo, mut hi) = (0.0, self.length);
            for _ in 0..40 {
                let middle = 0.5 * (lo + hi);
                if passed(middle, side) < k { lo = middle } else { hi = middle }
            }
            0.5 * (lo + hi)
        };
        // more of them would not be visible in a picture
        let first = passed(0.0, sides[1]).ceil();
        let last = passed(self.length, sides[0]).floor().min(first + 500.0);
        (0..=(last - first).max(-1.0) as i64)
            .map(|i| first + i as f64)
            .map(|k| [height(k, sides[0]), height(k, sides[1])])
            .filter(|c| c[1] > c[0])
            .collect()
    }

    /// Adds the faces of the first `grooves` grooves with the ribs behind them, and returns the outlines
    /// of the left and the right end face.
    pub fn build(&self, s: &mut Solid, grooves: u32, tol: f64) -> [Vec<OEdge>; 2] {
        let tol = tolerance_at(self.outer, tol);
        let strips = self.strips();
        let patches = Patches::new(self, &strips, tol);
        let (m, n) = (strips.len(), strips.len() * grooves as usize);
        // every groove is a copy
        let turns: Vec<(f64, f64)> = (0..grooves).map(|k| (2.0 * PI * k as f64 / self.starts as f64).sin_cos()).collect();
        let turned = |i: usize| {
            let (sin, cos) = turns[i / m];
            move |p: V3| p.rot_cs(cos, sin)
        };

        // vertices and edges in the planes between the layers
        let rings: Vec<(Vec<usize>, Vec<usize>)> = (patches.rings.iter())
            .map(|ring| {
                let verts: Vec<usize> = (0..n).map(|i| s.vertex(turned(i)(ring[i % m].1[0]))).collect();
                let edges = (0..n)
                    .map(|i| {
                        let ((curve, line), place) = (&ring[i % m], turned(i));
                        let curve = match curve {
                            Curve::BSpline(c) => Curve::BSpline(c.map(place)),
                            circle => circle.clone(),
                        };
                        s.edge(curve, verts[i], verts[(i + 1) % n], line.iter().map(|&p| place(p)).collect())
                    })
                    .collect();
                (verts, edges)
            })
            .collect();

        for (layer, ends) in patches.layers.iter().zip(rings.windows(2)) {
            let [(low, below), (high, above)] = ends else { unreachable!("a layer has two ends") };
            let upright: Vec<usize> = (0..n)
                .map(|i| {
                    let (patch, place) = (&layer[i % m], turned(i));
                    let line = patch.grid[0].iter().map(|&p| place(p)).collect();
                    s.edge(Curve::BSpline(patch.border.map(place)), low[i], high[i], line)
                })
                .collect();
            for i in 0..n {
                let (patch, place, next) = (&layer[i % m], turned(i), (i + 1) % n);
                let mut grid: Vec<Vec<V3>> = patch.grid.iter().map(|row| row.iter().map(|&p| place(p)).collect()).collect();
                // the faces share the points of their edges
                grid[0] = s.edges[upright[i]].poly.clone();
                *grid.last_mut().unwrap() = s.edges[upright[next]].poly.clone();
                for (j, row) in grid.iter_mut().enumerate() {
                    row[0] = s.edges[below[i]].poly[j];
                    *row.last_mut().unwrap() = s.edges[above[i]].poly[j];
                }
                // the triangles are flatter if their long sides run against the turn of the groove
                let flip = self.turns > 0.0;
                if flip {
                    grid.reverse();
                }
                let surface = match &patch.surface {
                    Surface::BSpline(b) => Surface::BSpline(b.map(place)),
                    cylinder => cylinder.clone(),
                };
                let outline = vec![(below[i], true), (upright[next], true), (above[i], false), (upright[i], false)];
                s.face(surface, true, vec![outline], FaceMesh::Grid { g: grid, flip });
            }
        }
        [&rings[0].1, &rings[rings.len() - 1].1].map(|edges| edges.iter().map(|&e| (e, true)).collect())
    }
}

/// Faces of a groove and the rib behind it.
#[derive(Clone, Copy, Debug)]
enum Strip {
    /// flank at which the groove begins, from the rib to the bottom
    Begin,
    /// part of the bottom, as shares of its arc
    Bottom([f64; 2]),
    /// flank at which the groove ends, from the bottom to the rib
    End,
    /// part of the outside of the rib
    Rib([f64; 2]),
}

/// Exactly `a` and `b` at the ends.
fn mix([a, b]: [f64; 2], t: f64) -> f64 {
    a * (1.0 - t) + b * t
}

/// The first groove and the rib behind it, square to the axis.
struct Section<'a> {
    cam: &'a Cam,
    z: f64,
    /// Polar angles where the arcs begin and end.
    bottom: [f64; 2],
    rib: [f64; 2],
}

impl Section<'_> {
    fn at(&self, r: f64, angle: f64) -> V3 {
        v3(r * angle.cos(), r * angle.sin(), self.z)
    }

    fn point(&self, strip: Strip, u: f64) -> V3 {
        let c = self.cam;
        // the corners are known
        let flank = |radii: [f64; 2], angles: [f64; 2], side: f64| {
            let r = mix(radii, u);
            self.at(r, if u == 0.0 { angles[0] } else if u == 1.0 { angles[1] } else { c.border(self.z, r, side) })
        };
        match strip {
            Strip::Begin => flank([c.outer, c.core], [self.rib[1] - 2.0 * PI / c.starts as f64, self.bottom[0]], 1.0),
            Strip::End => flank([c.core, c.outer], [self.bottom[1], self.rib[0]], -1.0),
            Strip::Bottom(part) => self.at(c.core, mix(self.bottom, mix(part, u))),
            Strip::Rib(part) => self.at(c.outer, mix(self.rib, mix(part, u))),
        }
    }
}

/// A strip within a layer.
struct Patch {
    surface: Surface,
    /// Edge along the axis where the strip begins.
    border: BSpline,
    /// Points for the mesh, first around and then along the axis.
    grid: Vec<Vec<V3>>,
}

/// All faces of the first groove and the rib behind it.
struct Patches {
    layers: Vec<Vec<Patch>>,
    /// Edges of the strips and their points at the ends of the layers.
    rings: Vec<Vec<(Curve, Vec<V3>)>>,
}

impl Patches {
    /// `tol`: chord tolerance of the mesh.
    fn new(cam: &Cam, strips: &[Strip], tol: f64) -> Patches {
        let fit = FIT * cam.tool / 3.0;
        // rounding limits it in huge cams
        let edge_fit = EDGE_FIT.max(1e-13 * cam.circle * (1.0 + cam.turns.abs()));
        let m = strips.len();
        let layers: Vec<(Vec<f64>, Vec<Section>)> = (cam.heights().windows(2))
            .map(|h| {
                let at = |v: f64| cam.section(mix([h[0], h[1]], v));
                let probe = |v: f64| {
                    let section = at(v);
                    strips.iter().map(|k| section.point(*k, 0.0)).collect()
                };
                let vs = BSpline::fit_degree(probe, &[], edge_fit, ALONG).0;
                let sections = vs.iter().map(|&v| at(v)).collect();
                (vs, sections)
            })
            .collect();
        // across the strips all layers use the same parameters, found where the flanks differ most
        let some: Vec<Section> = (0..=8).map(|i| cam.section(cam.length * i as f64 / 8.0)).collect();
        let us: Vec<Vec<f64>> = (strips.iter())
            .map(|k| match k {
                Strip::Begin | Strip::End => {
                    BSpline::fit_family(|u| some.iter().map(|s| s.point(*k, u)).collect(), &[], fit).0
                }
                _ => Vec::new(),
            })
            .collect();
        // what follows a strip begins where the strip ends
        let end = |s: &Section, k: usize| if k + 1 < m { s.point(strips[k + 1], 0.0) } else { s.point(strips[k], 1.0) };
        let across = |s: &Section, k: usize| -> Vec<V3> {
            us[k].iter().map(|&u| if u == 1.0 { end(s, k) } else { s.point(strips[k], u) }).collect()
        };
        let flanks: Vec<Vec<Option<BSplineSurface>>> = (layers.iter())
            .map(|(vs, sections)| {
                (0..m)
                    .map(|k| {
                        let rows: Vec<Vec<V3>> = sections.iter().map(|s| across(s, k)).collect();
                        let pts: Vec<Vec<V3>> = (0..us[k].len()).map(|i| rows.iter().map(|row| row[i]).collect()).collect();
                        (!pts.is_empty()).then(|| BSplineSurface::interpolate(&pts, &us[k], vs, [3, ALONG]))
                    })
                    .collect()
            })
            .collect();
        let borders: Vec<Vec<BSpline>> = (layers.iter())
            .map(|(vs, sections)| {
                let border = |k: &Strip| BSpline::interpolate(&sections.iter().map(|s| s.point(*k, 0.0)).collect::<Vec<_>>(), vs, ALONG);
                strips.iter().map(border).collect()
            })
            .collect();

        // ---- parameters of the mesh; neighboring faces need the same points on their common edges
        let along: Vec<Vec<f64>> =
            borders.iter().map(|b| chord_params(|v| b.iter().map(|c| c.eval(v)).collect(), tol)).collect();
        let few: Vec<usize> = [0, layers.len() / 2, layers.len() - 1].into();
        let grids: Vec<Vec<f64>> = (0..m)
            .map(|k| {
                let longest = |arc: fn(&Section) -> [f64; 2], part: [f64; 2]| {
                    let all = layers.iter().flat_map(|l| [&l.1[0], &l.1[l.1.len() - 1]]).chain(&some);
                    all.map(arc).map(|[a, b]| b - a).fold(0.0, f64::max) * (part[1] - part[0])
                };
                let arc = |r: f64, sweep: f64| {
                    let n = arc_segments(r, sweep, tol, 6f64.to_radians());
                    (0..=n).map(|i| i as f64 / n as f64).collect()
                };
                match strips[k] {
                    Strip::Bottom(part) => arc(cam.core, longest(|s| s.bottom, part)),
                    Strip::Rib(part) => arc(cam.outer, longest(|s| s.rib, part)),
                    Strip::Begin | Strip::End => {
                        let surfaces: Vec<_> = few.iter().map(|&l| (flanks[l][k].as_ref().unwrap(), &along[l])).collect();
                        flank_params(&surfaces, cam.turns > 0.0, tol)
                    }
                }
            })
            .collect();

        let cylinder = |radius: f64| Surface::Cylinder { origin: V3::ZERO, axis: V3::Z, xdir: V3::X, radius };
        let radius = |k: usize| match strips[k] {
            Strip::Bottom(_) => cam.core,
            _ => cam.outer,
        };
        // points of an arc between two others at the same height
        let arc = |a: V3, b: V3, r: f64, us: &[f64]| -> Vec<V3> {
            let (from, turn) = (a.angle(), (b.angle() - a.angle()).rem_euclid(2.0 * PI));
            us.iter().map(|&u| v3(r * (from + turn * u).cos(), r * (from + turn * u).sin(), a.z)).collect()
        };
        let rings = (0..=layers.len())
            .map(|l| {
                let sections = &layers[l.min(layers.len() - 1)].1;
                let section = &sections[if l == layers.len() { sections.len() - 1 } else { 0 }];
                (0..m)
                    .map(|k| {
                        if us[k].is_empty() {
                            let curve = Curve::Circle { center: V3::Z * section.z, axis: V3::Z, xdir: V3::X, radius: radius(k) };
                            return (curve, arc(section.point(strips[k], 0.0), end(section, k), radius(k), &grids[k]));
                        }
                        let curve = BSpline::interpolate(&across(section, k), &us[k], 3);
                        let line = grids[k].iter().map(|&u| curve.eval(u)).collect();
                        (Curve::BSpline(curve), line)
                    })
                    .collect()
            })
            .collect();
        let turn = 2.0 * PI / cam.starts as f64;
        let layers = (borders.into_iter().zip(flanks).zip(&along))
            .map(|((borders, flanks), vs)| {
                let lines: Vec<Vec<V3>> = borders.iter().map(|b| vs.iter().map(|&v| b.eval(v)).collect()).collect();
                let patch = |(k, (border, flank)): (usize, (BSpline, Option<BSplineSurface>))| {
                    let grid = match &flank {
                        Some(f) => grids[k].iter().map(|&u| vs.iter().map(|&v| f.eval(u, v)).collect()).collect(),
                        None => {
                            let next = |j: usize| if k + 1 < m { lines[k + 1][j] } else { lines[0][j].rot_z(turn) };
                            let columns: Vec<Vec<V3>> =
                                (0..vs.len()).map(|j| arc(lines[k][j], next(j), radius(k), &grids[k])).collect();
                            (0..grids[k].len()).map(|i| columns.iter().map(|c| c[i]).collect()).collect()
                        }
                    };
                    Patch { surface: flank.map_or_else(|| cylinder(radius(k)), Surface::BSpline), border, grid }
                };
                borders.into_iter().zip(flanks).enumerate().map(patch).collect()
            })
            .collect();
        Patches { layers, rings }
    }
}

/// Parameters across flanks at which triangles follow them within `tol`. `surfaces`: some flanks with
/// their parameters along the axis; `against`: the long sides of the triangles run from the end of a
/// row to the beginning of the next one.
fn flank_params(surfaces: &[(&BSplineSurface, &Vec<f64>)], against: bool, tol: f64) -> Vec<f64> {
    let mut us = chord_params(|u| surfaces.iter().flat_map(|(s, _)| [0.0, 0.5, 1.0].map(|v| s.eval(u, v))).collect(), tol);
    let off = |us: &[f64]| {
        surfaces.iter().any(|(s, vs)| {
            us.windows(2).any(|u| {
                vs.windows(2).any(|v| {
                    let (a, b) = if against { (s.eval(u[1], v[0]), s.eval(u[0], v[1])) } else { (s.eval(u[0], v[0]), s.eval(u[1], v[1])) };
                    dist_point_segment(s.eval(0.5 * (u[0] + u[1]), 0.5 * (v[0] + v[1])), a, b) > tol
                })
            })
        })
    };
    while us.len() < 64 && off(&us) {
        us = us.windows(2).flat_map(|w| [w[0], 0.5 * (w[0] + w[1])]).chain([1.0]).collect();
    }
    us
}

// ---------------------------------------------------------------------------
// disc and rollers

/// Disc of a roller cam. Own frame: the axis is Z, the rollers stand on the face at z = `thickness`.
#[derive(Clone, Debug)]
pub struct Disc {
    pub radius: f64,
    pub thickness: f64,
    /// Holes for the studs of the rollers.
    pub studs: HoleCircle,
    pub bolts: Option<HoleCircle>,
    /// Radius of the rollers.
    pub roller: f64,
}

impl Disc {
    /// What rollers and holes leave for hubs and shafts on the left and the right face.
    pub fn free(&self) -> [Free; 2] {
        let bolts = self.bolts.map(|b| Free { r: b.circle - b.hole, zh: "螺栓孔內側", en: "inner edge of the bolt holes" });
        let studs = Free { r: self.studs.circle - self.studs.hole, zh: "滾子孔內側", en: "inner edge of the holes for the rollers" };
        let rollers = Free { r: self.studs.circle - self.roller, zh: "滾子內側", en: "inner edge of the rollers" };
        [studs, rollers].map(|f| bolts.filter(|b| b.r < f.r).unwrap_or(f))
    }

    /// Adds the rim, the walls of the bolt holes and of the first `rollers` holes for rollers. Returns
    /// the outlines of the left and the right face.
    pub fn build(&self, s: &mut Solid, rollers: u32, tol: f64) -> [Vec<Vec<OEdge>>; 2] {
        let rims = [0.0, self.thickness].map(|z| circle_ring(s, V3::Z * z, self.radius, 0.0, tol));
        Cylinder { axis: V3::ZERO, r: self.radius, alpha: 0.0, outward: true }.between(s, &rims[0], &rims[1], Holes::default(), tol);
        let heights = [0.0, self.thickness];
        let mut openings = self.studs.walls(s, rollers, heights, tol);
        openings.extend(self.bolts.iter().flat_map(|b| b.walls(s, b.count, heights, tol)));
        let [mut left, mut right] = rims.map(|r| vec![r.edges()]);
        left.extend(openings_at(&openings, heights[0]));
        right.extend(openings_at(&openings, heights[1]));
        [left, right]
    }
}

/// The rollers on their studs, all alike. Own frame of a roller: the axis is Z, the disc ends at z = 0.
#[derive(Clone, Debug)]
pub struct RollerSet {
    /// Whether they are made or only shown.
    pub enabled: bool,
    pub studs: HoleCircle,
    pub radius: f64,
    pub width: f64,
    /// Distance from the disc.
    pub gap: f64,
    /// Thickness of the disc, through which the studs go.
    pub seat: f64,
    pub chamfer: f64,
}

impl RollerSet {
    pub fn place(&self, k: u32) -> Placement {
        let at = self.studs.center(k);
        Placement::upright(at.x, at.y, self.seat, 0.0)
    }

    /// Heights of the ends of the rollers in the assembly.
    pub fn heights(&self) -> [f64; 2] {
        [self.gap, self.gap + self.width].map(|z| self.seat + z)
    }

    /// Outside of a roller and its stud: radii and heights, from the lower to the upper end.
    pub fn profile(&self) -> Vec<(f64, f64)> {
        let (stud, r, c) = (self.studs.hole, self.radius, self.chamfer);
        let (low, high) = (self.gap, self.gap + self.width);
        let mut out = vec![(stud, -self.seat), (stud, low), (r - c, low)];
        out.extend((c > 0.0).then_some([(r, low + c), (r, high - c)]).into_iter().flatten());
        out.push((r - c, high));
        out.dedup();
        out
    }

    pub fn build(&self, tol: f64) -> Result<Solid, String> {
        finished(self.faces(tol)).map_err(|e| format!("滾子: {e}"))
    }

    pub(crate) fn faces(&self, tol: f64) -> Solid {
        let mut solid = Solid::default();
        revolve(&mut solid, &self.profile(), tol);
        solid
    }
}

// ---------------------------------------------------------------------------
// dimensions of a set

/// What only the contact of a roller cam has.
#[derive(Clone, Debug, serde::Serialize)]
pub struct CamMesh {
    /// Distance [mm] of the axis of the cam from the face of the disc on which the rollers stand.
    pub cam_axis_height: f64,
    /// How deep the rollers reach into the groove [mm].
    pub engagement: f64,
    /// At the ends of the cam; `working_pressure_angle_deg` is the angle in its middle.
    pub max_pressure_angle_deg: f64,
    /// Thinnest place of a rib between two rollers [mm].
    pub min_rib_thickness: f64,
}

/// Largest value up to `max` at which `fits` still holds, or `min`.
fn largest(min: f64, max: f64, fits: impl Fn(f64) -> bool) -> f64 {
    if fits(max) {
        return max;
    }
    let (mut lo, mut hi) = (min, max);
    for _ in 0..30 {
        let middle = 0.5 * (lo + hi);
        if fits(middle) { lo = middle } else { hi = middle }
    }
    lo
}

pub(crate) fn plan(spec: &GearSpec) -> Result<Plan, String> {
    dimensions(spec, true)
}

/// Greatest length [mm] of the cam, below `from`, that works with everything else as it is.
fn longest_cam(spec: &GearSpec, from: f64) -> Option<f64> {
    let works = |length: f64| {
        let mut s = spec.clone();
        if let Assembly::RollerCam { cam, .. } = &mut s.assembly {
            cam.length = length;
        }
        dimensions(&s, false).is_ok()
    };
    let i = (1..12).find(|i| works(from * 0.9f64.powi(*i)))?;
    let [lo, hi] = [i, i - 1].map(|i| from * 0.9f64.powi(i));
    // automatic dimensions are rounded, so that a bit less may not work again
    let found = down(largest(lo, hi, works));
    (0..12).map(|i| found - if i > 0 { 0.001 * 2f64.powi(i) } else { 0.0 }).find(|v| works(*v)).map(down)
}

/// Smallest diameter [mm] of the circle of the rollers, above `from`, that works with everything else as it is.
fn smallest_circle(spec: &GearSpec, from: f64) -> Option<f64> {
    let works = |diameter: f64| {
        let mut s = spec.clone();
        if let Assembly::RollerCam { rollers, .. } = &mut s.assembly {
            rollers.circle_diameter = diameter;
        }
        dimensions(&s, false).is_ok()
    };
    let factors = [1.0, 1.02, 1.05, 1.1, 1.2, 1.35, 1.6, 2.0, 3.0, 5.0, 10.0];
    let i = factors.into_iter().position(|f| works(from * f))?;
    let (mut lo, mut hi) = (from * factors[i.max(1) - 1], from * factors[i]);
    for _ in 0..30 {
        let middle = 0.5 * (lo + hi);
        if works(middle) { hi = middle } else { lo = middle }
    }
    // automatic dimensions are rounded, so that a bit more may not work again
    let hi = up(hi);
    (0..12).map(|i| hi + if i > 0 { 0.001 * 2f64.powi(i) } else { 0.0 }).find(|v| works(*v)).map(up)
}

/// `explain`: look for a circle of the rollers that works if the given one is too small.
fn dimensions(spec: &GearSpec, explain: bool) -> Result<Plan, String> {
    let Assembly::RollerCam { center_distance, cam, disc, rollers } = &spec.assembly else {
        unreachable!("only for roller cams")
    };
    let all = limits::MIN_STEP..=limits::MAX_LENGTH;

    // ---- rollers
    in_range("滾子數量", "rollers.count", rollers.count, limits::ROLLERS)?;
    in_range("滾子直徑", "rollers.diameter", rollers.diameter, limits::ROLLER_DIAMETER)?;
    in_range("滾子寬度", "rollers.width", rollers.width, limits::FACE_WIDTH)?;
    let (scale, count) = (spec.scale(), rollers.count as f64);
    let wall = wall(scale);
    let (d, width) = (rollers.diameter, rollers.width);
    let play = spec.common.backlash;
    in_range("背隙", "backlash", play, 0.0..=down(scale))?;
    let tool = 0.5 * (d + play);
    let circle = 0.5 * rollers.circle_diameter;
    let least = up((2.0 * tool + wall) / (PI / count).sin());
    if rollers.circle_diameter < least {
        let least = if explain { smallest_circle(spec, least).unwrap_or(least) } else { least };
        return Err(format!(
            "滾子節圓直徑 {} 太小，{} 個直徑 {d} mm 的滾子之間要留下肋的位置，至少需 {least} mm \
             (rollers.circle_diameter must be at least {least} for {} rollers)",
            rollers.circle_diameter, rollers.count, rollers.count
        ));
    }
    in_range("滾子節圓直徑", "rollers.circle_diameter", rollers.circle_diameter, least..=limits::MAX_LENGTH)?;
    // automatic dimensions are multiples of this, 1 mm for usual rollers
    let unit = 10f64.powf(scale.log10().floor());
    let fine = 0.1 * unit;
    let nice = |v: f64| rounded(v, fine, f64::round).max(fine);
    if rollers.chamfer != 0.0 {
        let max = down(0.4 * width.min(d));
        in_range("滾子導角", "rollers.chamfer", rollers.chamfer, limits::MIN_CHAMFER..=max)?;
    }
    let gap = given("滾子與圓盤的間隙", "rollers.gap", rollers.gap, nice(d / 12.0), all.clone())?;
    let most = down(d - 2.0 * rollers.chamfer);
    let stud = given("滾子軸直徑", "rollers.stud_diameter", rollers.stud_diameter, nice(d / 3.0).min(most), limits::MIN_STEP..=most)?;

    // ---- cam
    in_range("凸輪頭數", "cam.starts", cam.starts, limits::STARTS)?;
    let turns = spec.common.helix_hand.sign() * count / cam.starts as f64;
    let engagement = given("嵌入深度", "cam.engagement", cam.engagement, nice(0.8 * width).min(width), limits::MIN_STEP..=width)?;
    let clearance = given("槽底間隙", "cam.clearance", cam.clearance, nice(d / 24.0), all.clone())?;
    let depth = engagement + clearance;
    let spacing = 2.0 * circle * (PI / count).sin();
    // the rollers have to turn a bit beyond the ends of the cam
    let longest = 2.0 * (0.95 * circle - tool);
    // angle by which the disc turns from the middle to an end: more than one roller, usually four
    let angle_of = |length: f64| (0.5 * length / circle).min(1.0).asin();
    let one = PI / count;
    let least = (1.1 * one).min(angle_of(longest));
    let wanted = if cam.length > 0.0 {
        angle_of(cam.length.min(longest))
    } else {
        (4.0 * one).min(30f64.to_radians()).clamp(least, angle_of(longest))
    };
    // where the axis of a roller is when its side leaves a cam that reaches this far: how much farther the
    // axis of the disc lies from the cam than from the roller
    let leaving = |reach: f64| {
        let beyond = ((circle * reach.sin() + tool) / circle).min(1.0).asin();
        2.0 * circle * (0.5 * beyond).sin().powi(2)
    };
    // the axis of the cam lies in the middle between the axes of the rollers there and at the ends
    let bulge_for = |reach: f64| circle * (0.5 * reach).sin().powi(2);
    let outer = {
        let enough = (leaving(wanted) - bulge_for(wanted) + tool) / CORE + depth;
        // the wider the rollers stand, the larger the cam has to be to push them forwards
        let good = (1.2 * spacing * cam.starts as f64 + 0.5 * engagement).min(0.5 * circle);
        // bore, hubs and shafts have to fit into the core
        let body = middle_of(&cam.as_gear());
        let carrying = if body > 0.0 { body + wall + depth } else { 0.0 };
        let automatic = rounded(2.0 * enough.max(carrying), unit, |v| (v - 1e-6).ceil()).max(rounded(2.0 * good, unit, f64::round));
        0.5 * given("凸輪外徑", "cam.outer_diameter", cam.outer_diameter, automatic, 0.0..=limits::MAX_LENGTH)?
    };
    let (top, core) = (outer - engagement, outer - depth);
    // about how thick the ribs are at the bottom of the groove
    let rib = |angle: f64| spacing * pressure_angle(circle, turns, angle.sin(), core).cos() - 2.0 * tool;
    // the sides of the rollers have to stay within the core, or they would cut off more of the ribs than
    // the groove; at best they are equally far away from the axis in the middle and where they leave
    let need = |reach: f64| (0.5 * leaving(reach) + tool) / CORE;
    let shape_for = |length: f64, a: f64| Cam { circle, tool, turns, bulge: circle - a, starts: cam.starts, outer, core, top, length };
    let length = {
        let fits = |angle: f64| {
            core >= need(angle)
                && rib(angle) >= 0.2 * d
                && pressure_angle(circle, turns, angle.sin(), top) <= GOOD_PRESSURE_ANGLE.to_radians()
        };
        let mut reach = largest(least, wanted, |angle| core > 0.0 && fits(angle));
        let thick = |angle: f64| {
            let a = if *center_distance > 0.0 { *center_distance } else { circle - bulge_for(angle) };
            shape_for(2.0 * circle * angle.sin(), a).thinnest_rib() >= (0.1 * d).max(1.5 * wall)
        };
        if cam.length == 0.0 && core > 0.0 && !thick(reach) {
            reach = largest(least, reach, thick);
        }
        let exact = 2.0 * circle * reach.sin();
        let round = rounded(exact, unit, |v| (v + 1e-6).floor());
        let automatic = if round < 2.0 * circle * least.sin() { exact } else { round };
        given("凸輪長度", "cam.length", cam.length, automatic, *limits::FACE_WIDTH.start()..=down(longest))?
    };
    let reach = angle_of(length);
    if core < need(reach) {
        let min = up(2.0 * (need(reach) + depth));
        return Err(format!(
            "凸輪外徑 {} 太小，滾子會超出凸輪芯部的側面，至少需 {min} mm；也可以縮短凸輪或減小滾子 \
             (cam.outer_diameter must be at least {min} here; a shorter cam or thinner rollers also help)",
            2.0 * outer
        ));
    }
    let sideways = CORE * core - tool;
    let [near, far] = [up(circle - sideways), down(circle - leaving(reach) + sideways)];
    let a = {
        let automatic = rounded(circle - bulge_for(reach), fine, f64::round).min(far).max(near);
        given("中心距", "center_distance", *center_distance, automatic, near..=far)?
    };
    let shape = shape_for(length, a);
    let [steepest, pressure] = shape.pressure_angles();
    if steepest > MAX_PRESSURE_ANGLE.to_radians() {
        return Err(format!(
            "壓力角達 {:.0}°，凸輪推不動滾子（最多 {MAX_PRESSURE_ANGLE}°）：請縮短凸輪、加大凸輪外徑或減少頭數 \
             (pressure angle of {:.0} degrees: use a shorter or thicker cam or fewer starts)",
            steepest.to_degrees(),
            steepest.to_degrees()
        ));
    }
    let thinnest = shape.thinnest_rib();
    if thinnest < wall {
        let circle = if explain { smallest_circle(spec, rollers.circle_diameter) } else { None };
        let shorter = if explain { longest_cam(spec, length) } else { None };
        let text = |v: Option<f64>, zh: &str, en: &str| {
            [v.map(|v| format!(" ({zh} {v} mm)")), v.map(|v| format!(" ({en} {v})"))].map(Option::unwrap_or_default)
        };
        let ([zh, en], [zh2, en2]) = (text(circle, "至少", "at least"), text(shorter, "最多", "at most"));
        return Err(format!(
            "凸輪的肋最薄處只剩 {:.2} mm，至少需 {wall:.2} mm：請縮短凸輪{zh2}、加大滾子節圓直徑{zh}、減小滾子直徑或加大凸輪外徑 \
             (the ribs of the cam are only {:.2} mm thick at their thinnest place: use a shorter cam.length{en2}, a larger \
             rollers.circle_diameter{en}, thinner rollers or a thicker cam)",
            thinnest.max(0.0),
            thinnest.max(0.0)
        ));
    }
    // half of the width of the cam at the ends of the rollers must not reach those on the far side
    let half = (engagement * (2.0 * outer - engagement)).sqrt();
    let space = a + circle - leaving(reach) - 0.5 * d;
    if half > space {
        let max = down((space * space / engagement + engagement).min(limits::MAX_LENGTH));
        return Err(format!(
            "凸輪外徑 {} 太大，會碰到圓盤另一側的滾子，最多 {max} mm (cam.outer_diameter at most {max}: the cam reaches the \
             rollers on the far side)",
            2.0 * outer
        ));
    }

    // ---- disc
    in_range("圓盤厚度", "disc.thickness", disc.thickness, limits::FACE_WIDTH)?;
    let studs = HoleCircle { count: rollers.count, hole: 0.5 * stud, circle, first: PI };
    let min = up(2.0 * (circle + 0.5 * stud + wall));
    let automatic = rounded(2.0 * circle + 1.5 * d, unit, f64::ceil).max(min);
    let radius = 0.5 * given("圓盤直徑", "disc.outer_diameter", disc.outer_diameter, automatic, min..=limits::MAX_LENGTH)?;
    let body = disc.as_gear();
    let mut plate = Disc { radius, thickness: disc.thickness, studs, bolts: None, roller: 0.5 * d };
    if disc.bolts.enabled {
        let outer = plate.studs.circle - plate.studs.hole;
        let space = BoltSpace {
            en: "disc.bolts",
            inner: middle_of(&body),
            outer,
            between: ["中心與滾子孔之間", "between the middle of the disc and the holes for the rollers"],
            wall,
            unit,
        };
        let advice = |width: f64| {
            let most = down(2.0 * (outer - width));
            (most >= limits::MIN_STEP).then(|| {
                [format!("中心的肩部、軸與孔最多 {most} mm"), format!("hubs, shafts and the bore of the disc at most {most} mm")]
            })
        };
        plate.bolts = Some(bolt_circle(&disc.bolts, &space, advice)?);
    }

    let set = RollerSet {
        enabled: rollers.enabled,
        studs,
        radius: 0.5 * d,
        width,
        gap,
        seat: disc.thickness,
        chamfer: rollers.chamfer,
    };
    let height = gap + width + top;

    // ---- what the other parts of the program want to know of a gear
    let middle = 0.5 * (top + outer);
    let geom = |z: u32, r: f64, radii: [f64; 2], face_width: f64, kind: Kind| GearGeom {
        alpha_n: pressure,
        alpha_t: pressure,
        thinning: 0.5 * play,
        hand: turns.signum(),
        ..GearGeom::special(scale, z, r, radii, face_width, kind)
    };
    let contact_ratio = shape.reach() * count / PI;
    let mut msg = Messages::default();
    if contact_ratio < 1.0 {
        msg.warnings.push(format!(
            "凸輪太短，槽中平均只有 {contact_ratio:.2} 個滾子，轉動時會有沒有滾子可推的時候，長度至少需 {} mm \
             (the cam is too short to keep a roller in the groove; use cam.length of at least {})",
            up(2.0 * circle * one.sin()),
            up(2.0 * circle * one.sin())
        ));
    }
    if steepest > GOOD_PRESSURE_ANGLE.to_radians() {
        msg.warnings.push(format!(
            "凸輪兩端的壓力角達 {:.1}°，建議 {GOOD_PRESSURE_ANGLE}° 以下：縮短凸輪、加大凸輪外徑或減少頭數 (large pressure angle at \
             the ends of the cam: use a shorter or thicker cam or fewer starts)",
            steepest.to_degrees()
        ));
    }
    let mesh = MeshInfo {
        between: "cam-rollers".into(),
        parts: [0, 1],
        internal: false,
        center_distance: a,
        shaft_angle_deg: Some(90.0),
        working_pressure_angle_deg: pressure.to_degrees(),
        transverse_contact_ratio: contact_ratio,
        overlap_ratio: 0.0,
        interference: None,
        cam: Some(CamMesh {
            cam_axis_height: height,
            engagement,
            max_pressure_angle_deg: steepest.to_degrees(),
            min_rib_thickness: thinnest,
        }),
        wave: None,
    };
    let free = plate.free();
    let mut wheel = geom(rollers.count, circle, [radius, free[0].r.min(free[1].r)], disc.thickness, Kind::Disc(Box::new(plate)));
    wheel.hand = 0.0;
    let mut spiral = geom(cam.starts, middle, [outer, core], length, Kind::Cam(Box::new(shape)));
    // the lead angle in the middle is the pressure angle there
    spiral.beta = FRAC_PI_2 - pressure;
    let parts = vec![
        PartPlan {
            name: "cam".into(),
            role: "螺旋槽凸輪".into(),
            gear: spiral,
            features: ext_features(&cam.as_gear()),
            place: Placement { x: -a, y: 0.5 * length, z: disc.thickness + height, rot: 0.0, axis: v3(0.0, -1.0, 0.0) },
        },
        PartPlan { name: "disc".into(), role: "軸承盤".into(), gear: wheel, features: ext_features(&body), place: Placement::default() },
    ];
    Ok(Plan {
        parts,
        carrier: None,
        rollers: Some(set),
        bearing: None,
        meshes: vec![mesh],
        ratio: Some(("cam/disc".into(), count / cam.starts as f64)),
        msg,
    })
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::mesh::mesh_solid;

    /// The example with other parameters.
    fn set(edit: impl Fn(&mut Common, &mut CamPart, &mut Rollers, &mut f64)) -> Plan {
        let mut spec = example(AssemblyKind::RollerCam);
        let GearSpec { common, assembly: Assembly::RollerCam { center_distance, cam, rollers, .. } } = &mut spec else {
            unreachable!()
        };
        edit(common, cam, rollers, center_distance);
        plan(&spec).unwrap()
    }

    fn cam(plan: &Plan) -> &Cam {
        plan.parts[0].gear.cam().unwrap()
    }

    fn sets() -> Vec<Plan> {
        vec![
            set(|_, _, _, _| ()),
            set(|c, _, _, _| c.helix_hand = Hand::Left),
            set(|c, cam, _, _| (c.backlash, cam.starts) = (0.2, 2)),
            set(|c, cam, r, _| (c.helix_hand, cam.starts, r.diameter) = (Hand::Left, 3, 8.0)),
            set(|_, cam, r, a| (cam.length, r.count, r.diameter, r.width, r.circle_diameter, *a) = (40.0, 8, 16.0, 11.0, 80.0, 36.0)),
            set(|_, cam, r, _| (cam.engagement, r.count, r.diameter, r.circle_diameter) = (8.0, 60, 10.0, 240.0)),
        ]
    }

    #[test]
    fn rollers_leave_the_calculated_flanks() {
        for plan in sets() {
            let c = cam(&plan);
            // all points of the side of the roller, on its whole way
            for z in [0.0, 0.3 * c.length, 0.5 * c.length, c.length] {
                for r in [c.core, 0.5 * (c.core + c.outer), c.outer] {
                    let mut swept = (f64::MAX, f64::MIN);
                    for i in 0..20000 {
                        let (sin, cos) = (2.0 * PI * i as f64 / 20000.0).sin_cos();
                        let at = ((z - 0.5 * c.length - c.tool * sin) / c.circle).asin();
                        let x = c.circle * (1.0 - at.cos()) - c.bulge + c.tool * cos;
                        assert!(x.abs() < r);
                        let angle = c.turns * at - (x / r).acos();
                        swept = (swept.0.min(angle), swept.1.max(angle));
                    }
                    let (begin, end) = (c.border(z, r, 1.0), c.border(z, r, -1.0));
                    assert!((begin - swept.0).abs() * r < 1e-5 && (end - swept.1).abs() * r < 1e-5, "{c:?} {z} {r}: {begin} {end} {swept:?}");
                }
            }
        }
    }

    #[test]
    fn ribs_are_as_thick_as_calculated() {
        for plan in sets() {
            let c = cam(&plan);
            let turn = 2.0 * PI / c.starts as f64;
            let mut thinnest = f64::MAX;
            for r in [c.core, 0.5 * (c.core + c.outer), c.outer] {
                // the end of a groove and the begin of the next one
                let flank = |side: f64, more: f64| -> Vec<V3> {
                    let heights = (0..=1500).map(|i| c.length * i as f64 / 1500.0);
                    heights.map(|z| v2(r, 0.0).rot_z(c.border(z, r, side) + more).with_z(z)).collect()
                };
                let (end, begin) = (flank(-1.0, 0.0), flank(1.0, turn));
                thinnest = end.iter().flat_map(|p| begin.iter().map(move |q| (*p - *q).norm())).fold(thinnest, f64::min);
            }
            let found = c.thinnest_rib();
            assert!((0.98..1.05).contains(&(found / thinnest)), "{found} {thinnest}");
        }
    }

    #[test]
    fn thin_ribs_are_refused_before_they_are_cut_through() {
        let mut spec = example(AssemblyKind::RollerCam);
        let Assembly::RollerCam { cam, .. } = &mut spec.assembly else { unreachable!() };
        (cam.shaft_left, cam.shaft_right) = (Vec::new(), Vec::new());
        cam.length = 121.0;
        let error = plan(&spec).unwrap_err();
        let longest: f64 = error.split("cam.length (at most ").nth(1).unwrap().split(')').next().unwrap().parse().unwrap();
        let with_length = |length: f64| {
            let mut s = spec.clone();
            let Assembly::RollerCam { cam, .. } = &mut s.assembly else { unreachable!() };
            cam.length = length;
            s
        };
        assert!(plan(&with_length(longest + 0.2)).is_err());
        // the longest one can really be made
        crate::model::build_model(&with_length(longest), None).unwrap();
    }

    #[test]
    fn solids_have_the_calculated_volume() {
        for plan in sets() {
            let c = cam(&plan);
            let tol = 0.004;
            let mut solid = Solid::default();
            let outlines = c.build(&mut solid, c.starts, tol);
            for (outline, (z, up)) in outlines.into_iter().zip([(0.0, false), (c.length, true)]) {
                flat(&mut solid, z, up, vec![outline]);
            }
            let mut solid = finished(solid).unwrap();
            let volume = mesh_solid(&mut solid).unwrap().volume();
            // the ribs around the core
            let steps = 400;
            let mut ribs = 0.0;
            for i in 0..steps {
                let z = c.length * (i as f64 + 0.5) / steps as f64;
                for k in 0..20 {
                    let r = c.core + (c.outer - c.core) * (k as f64 + 0.5) / 20.0;
                    ribs += r * (2.0 * PI - c.starts as f64 * (c.border(z, r, -1.0) - c.border(z, r, 1.0)));
                }
            }
            let exact = PI * c.core * c.core * c.length + ribs * (c.outer - c.core) / 20.0 * c.length / steps as f64;
            assert!((volume / exact - 1.0).abs() < 1e-3, "{volume} {exact}");
        }
    }

    #[test]
    fn automatic_dimensions_are_round() {
        let plan = set(|_, _, _, _| ());
        let c = cam(&plan);
        let disc = plan.parts[1].gear.disc().unwrap();
        let found = [2.0 * c.outer, c.length, c.circle - c.bulge, c.outer - c.top, c.top - c.core, 2.0 * disc.radius, 2.0 * disc.studs.hole];
        for (v, expected) in found.into_iter().zip([50.0, 70.0, 65.3, 6.4, 0.5, 158.0, 4.0]) {
            assert!((v - expected).abs() < 1e-12, "{found:?}");
        }
    }

    #[test]
    fn pictures_show_the_groove() {
        for plan in sets() {
            let c = cam(&plan);
            let turn = 2.0 * PI / c.starts as f64;
            for at in [0.3, FRAC_PI_2, 4.0] {
                // the half plane is in a groove exactly between the heights of a cut
                let cuts = c.cuts(at);
                assert!(!cuts.is_empty() && cuts.windows(2).all(|w| w[0][1] < w[1][0]), "{cuts:?}");
                for i in 0..500 {
                    let z = c.length * (i as f64 + 0.5) / 500.0;
                    let [begin, end] = [1.0, -1.0].map(|side| c.border(z, 0.5 * (c.outer + c.core), side));
                    let inside = (at - begin).rem_euclid(turn) < end - begin;
                    assert_eq!(inside, cuts.iter().any(|w| w[0] < z && z < w[1]), "{at} {z} {cuts:?}");
                }
                // the edges on the visible side go from the upper to the lower outline or end at a face
                for edge in c.visible_edges(at) {
                    let ends = [edge[0], edge[edge.len() - 1]];
                    for (z, h) in ends {
                        let face = z == 0.0 || (z - c.length).abs() < 1e-9;
                        assert!(face || (h.abs() / c.outer - 1.0).abs() < 1e-9, "{z} {h}");
                    }
                    assert!(edge.windows(2).all(|w| (w[0].1 - w[1].1).abs() < 0.3 * c.outer));
                }
            }
        }
    }
}
