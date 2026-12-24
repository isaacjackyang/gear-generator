//! Thin rings and shells that are bent into an oval, as in a strain wave gear (harmonic drive).
//!
//! A ring that lies around an elliptical cam keeps its thickness, and the line in its middle keeps its
//! length. So the ellipse has the same circumference as the round hole of the ring, every point of the
//! ring stays above the same point of its middle line, and its distance from the cam does not change.
//!
//! Two rollers that only push it outwards at two opposite points bend it into another oval, that of an
//! elastic ring. Again the line in its middle keeps its length and the ring its thickness.

use crate::brep::*;
use crate::bspline::*;
use crate::geom::*;
use crate::turned::flat;
use std::cell::RefCell;
use std::collections::HashMap;
use std::f64::consts::{FRAC_PI_2, FRAC_PI_4, PI};
use std::rc::Rc;
use std::sync::LazyLock;

/// An oval and the rings around it.
#[derive(Clone, Debug)]
pub struct Oval {
    /// Radius of its round shape.
    pub round: f64,
    /// Half of its length and of its width. The long axis points along X.
    pub long: f64,
    pub short: f64,
    /// Radius of its curvature at the ends of the long axis, where it is bent most.
    pub sharpest: f64,
    shape: Shape,
}

#[derive(Clone, Debug)]
enum Shape {
    /// An angle of the round ring and the parameter of the ellipse to which it goes differ by the sum
    /// of these sines of the double, fourfold, sixfold ... angle.
    Ellipse(Vec<f64>),
    Pulled(Pulled),
}

/// Sum of a[k] sin(2 (k + 1) x), after Clenshaw.
fn sines(a: &[f64], x: f64) -> f64 {
    let (sin, cos) = (2.0 * x).sin_cos();
    let (mut b1, mut b2) = (0.0, 0.0);
    for a in a.iter().rev() {
        (b1, b2) = (a + 2.0 * cos * b1 - b2, b1);
    }
    b1 * sin
}

/// Samples over half a turn from which the series of an oval are calculated. The terms shrink with about the
/// powers of its flatness.
fn samples(flatness: f64) -> usize {
    let terms = 38.0 / (1.0 / (1.6 * flatness)).ln().max(0.2);
    4 * (terms.ceil() as usize).clamp(8, 100)
}

// ---------------------------------------------------------------------------
// elastic ring

/// Points on the way of a function over a range at which its series of Chebyshev polynomials is calculated: `n` numbers
/// from -1 to 1.
fn nodes(n: usize) -> impl Iterator<Item = f64> {
    (0..n).map(move |i| (PI * (i as f64 + 0.5) / n as f64).cos())
}

/// Series of Chebyshev polynomials of a function with these values at the [`nodes`]. Terms that are too small to matter
/// are left out.
fn chebyshev(values: &[f64]) -> Vec<f64> {
    let n = values.len();
    let table: Vec<f64> = (0..4 * n).map(|i| (FRAC_PI_2 * i as f64 / n as f64).cos()).collect();
    let term = |k: usize| values.iter().enumerate().map(|(i, v)| v * table[k * (2 * i + 1) % (4 * n)]).sum::<f64>() / n as f64;
    let mut out: Vec<f64> = (0..n).map(|k| if k == 0 { term(0) } else { 2.0 * term(k) }).collect();
    while out.len() > 1 && out.last().is_some_and(|c| c.abs() < 1e-17) {
        out.pop();
    }
    out
}

/// Value of such a series at `x`, after Clenshaw.
fn value(series: &[f64], x: f64) -> f64 {
    let (mut b1, mut b2) = (0.0, 0.0);
    for a in series[1..].iter().rev() {
        (b1, b2) = (a + 2.0 * x * b1 - b2, b1);
    }
    series[0] + x * b1 - b2
}

/// Series of the integral of such a series from -1 on.
fn integral(series: &[f64]) -> Vec<f64> {
    let a = |k: usize| series.get(k).copied().unwrap_or(0.0);
    let mut out: Vec<f64> = (0..=series.len())
        .map(|k| match k {
            0 => 0.0,
            1 => a(0) - 0.5 * a(2),
            _ => (a(k - 1) - a(k + 1)) / (2 * k) as f64,
        })
        .collect();
    out[0] = -value(&out, -1.0);
    out
}

/// Sines and weights with which functions of the sine are integrated from 0 to 90 degrees.
static QUARTER: LazyLock<Vec<(f64, f64)>> = LazyLock::new(|| {
    let n = 128;
    let weight = |i: usize| {
        let angle = 2.0 * PI * (i as f64 + 0.5) / n as f64;
        let waves = (1..=n / 2).map(|k| (k as f64 * angle).cos() / (4 * k * k - 1) as f64).sum::<f64>();
        2.0 / n as f64 * (1.0 - 2.0 * waves)
    };
    nodes(n).enumerate().map(|(i, x)| ((FRAC_PI_4 * (1.0 + x)).sin(), FRAC_PI_4 * weight(i))).collect()
});

/// Elastic ring of constant length that is pushed outwards at two opposite points. In between only the force along it bends
/// it, so its curvature depends on the direction `n` out of it, counted from the long axis: it is
/// `bend` sqrt(1 - `force` sin n) / `neutral`.
#[derive(Clone, Debug)]
struct Pulled {
    /// Radius of its middle line in the round shape.
    neutral: f64,
    force: f64,
    bend: f64,
    /// Series over a quarter of the ring: by how much the direction out of it is ahead of the angle in the round shape, and
    /// the distance from the short axis in relation to `neutral`.
    ahead: Vec<f64>,
    along: Vec<f64>,
}

impl Pulled {
    /// `far`: how far it stands out in relation to its radius.
    fn new(neutral: f64, far: f64) -> Pulled {
        // the integrals of 1 / sqrt(1 - p sin n) and of sin n / sqrt(1 - p sin n) over a quarter, and their slopes
        let integrals = |p: f64| {
            QUARTER.iter().fold([0.0; 4], |[f, g, df, dg], (sin, weight)| {
                let inverse = 1.0 / (1.0 - p * sin);
                let one = weight * inverse.sqrt();
                let slope = 0.5 * one * inverse * sin;
                [f + one, g + one * sin, df + slope, dg + slope * sin]
            })
        };
        let (mut lo, mut hi) = (0.0, 1.0);
        let mut force = (13.4 * far).min(0.9);
        for _ in 0..80 {
            let [f, g, df, dg] = integrals(force);
            let miss = FRAC_PI_2 * g / f - 1.0 - far;
            if miss > 0.0 { hi = force } else { lo = force }
            let next = force - miss / (FRAC_PI_2 * (dg * f - g * df) / (f * f));
            let next = if next >= lo && next <= hi { next } else { 0.5 * (lo + hi) };
            let step = (next - force).abs();
            force = next;
            if step < 1e-15 {
                break;
            }
        }
        let bend = integrals(force)[0] / FRAC_PI_2;

        // ---- both integrals up to a direction
        // the nearest singularity lies beside the end of the quarter
        let beside = (1.0 / force.max(1e-3)).acosh() / FRAC_PI_4;
        let terms = (38.0 / (1.0 + beside.sqrt() + 0.5 * beside).ln()).ceil().clamp(16.0, 128.0) as usize;
        let sines: Vec<f64> = nodes(terms).map(|x| (FRAC_PI_4 * (1.0 + x)).sin()).collect();
        let sum = |f: &dyn Fn(f64) -> f64| {
            let mut out = integral(&chebyshev(&sines.iter().map(|&sin| f(sin) / (1.0 - force * sin).sqrt()).collect::<Vec<_>>()));
            out.iter_mut().for_each(|c| *c *= FRAC_PI_4);
            out
        };
        let (way, across) = (sum(&|_| 1.0), sum(&|sin| sin));
        let at = |series: &[f64], n: f64| value(series, n / FRAC_PI_4 - 1.0);

        // ---- the direction and the place at an angle of the round ring
        const N: usize = 44;
        let (ahead, along): (Vec<f64>, Vec<f64>) = nodes(N)
            .map(|x| {
                let angle = FRAC_PI_4 * (1.0 + x);
                let mut n = angle;
                for _ in 0..50 {
                    let step = (at(&way, n) - bend * angle) * (1.0 - force * n.sin()).sqrt();
                    n = (n - step).clamp(0.0, FRAC_PI_2);
                    if step.abs() < 1e-15 {
                        break;
                    }
                }
                (n - angle, 1.0 + far - at(&across, n) / bend)
            })
            .unzip();
        Pulled { neutral, force, bend, ahead: chebyshev(&ahead), along: chebyshev(&along) }
    }

    /// Half of the width of the middle line.
    fn short(&self) -> f64 {
        2.0 * self.neutral / (self.bend * (1.0 + (1.0 - self.force).sqrt()))
    }

    /// Point of the middle line and direction out of it.
    fn frame(&self, theta: f64) -> (V3, V3) {
        // all quarters are alike
        let turns = (theta / PI).round();
        let angle = theta - turns * PI;
        let flip = if turns.rem_euclid(2.0) == 1.0 { -1.0 } else { 1.0 };
        let side = if angle < 0.0 { -flip } else { flip };
        let x = angle.abs() / FRAC_PI_4 - 1.0;
        let (sin, cos) = (angle.abs() + value(&self.ahead, x)).sin_cos();
        let y = 2.0 * sin / (self.bend * (1.0 + (1.0 - self.force * sin).sqrt()));
        (v2(flip * value(&self.along, x), side * y) * self.neutral, v2(flip * cos, side * sin))
    }
}

// ---------------------------------------------------------------------------
// ovals

impl Oval {
    /// Ellipse with the circumference of a circle of the radius `round`, which stands out by `lift` on its
    /// long axis. `neutral`: radius of the line in the round ring that keeps its length.
    pub fn new(round: f64, lift: f64, neutral: f64) -> Oval {
        let long = round + lift;
        let samples = samples(lift / round);
        let n = samples as f64;
        let waves: Vec<(f64, f64)> = (0..samples).map(|i| (PI * i as f64 / n).sin_cos()).collect();
        let mut short = round - lift;
        for _ in 0..30 {
            // the mean speed along the ellipse is its circumference / 2 pi
            let speeds = waves.iter().map(|(s, c)| ((long * s).hypot(short * c), short * c * c));
            let (mean, slope) = speeds.fold((0.0, 0.0), |(m, d), (v, w)| (m + v / n, d + w / v / n));
            let change = (mean - round) / slope;
            short = (short - change).max(1e-3 * round);
            if change.abs() <= 1e-16 * round {
                break;
            }
        }
        // cos(2 pi k i / n) and sin(2 pi k i / n) from a table
        let table: Vec<(f64, f64)> = (0..samples).map(|i| (2.0 * PI * i as f64 / n).sin_cos()).collect();
        let speed: Vec<f64> = waves.iter().map(|(s, c)| (long * s).hypot(short * c)).collect();
        let arc: Vec<f64> = (1..samples / 2)
            .map(|k| speed.iter().enumerate().map(|(i, v)| v * table[k * i % samples].1).sum::<f64>() / (n * k as f64))
            .collect();
        let out = neutral - round;
        let turns: Vec<f64> = (0..samples)
            .map(|i| {
                let theta = PI * i as f64 / n;
                let mut phi = theta;
                for _ in 0..50 {
                    let (s, c) = phi.sin_cos();
                    let v = (long * s).hypot(short * c);
                    // the direction out of the ellipse is ahead of the parameter by this angle
                    let ahead = ((long - short) * s * c).atan2(short * c * c + long * s * s);
                    let missing = neutral * (phi - theta) + sines(&arc, phi) + out * ahead;
                    let step = missing / (v + out * long * short / (v * v));
                    phi -= step;
                    if step.abs() < 1e-15 {
                        break;
                    }
                }
                phi - theta
            })
            .collect();
        let mut series: Vec<f64> = (1..samples / 2)
            .map(|k| 2.0 / n * turns.iter().enumerate().map(|(i, d)| d * table[k * i % samples].0).sum::<f64>())
            .collect();
        while series.last().is_some_and(|c| c.abs() < 1e-16) {
            series.pop();
        }
        Oval { round, long, short, sharpest: short * short / long, shape: Shape::Ellipse(series) }
    }

    /// Ring that is pushed outwards by `lift` at two opposite points. `round`: radius in its round shape, `neutral`: radius
    /// of the line that keeps its length.
    pub fn pulled(round: f64, lift: f64, neutral: f64) -> Oval {
        let ring = Pulled::new(neutral, lift / neutral);
        let inside = neutral - round;
        Oval { round, long: round + lift, short: ring.short() - inside, sharpest: neutral / ring.bend - inside, shape: Shape::Pulled(ring) }
    }

    /// An oval of the same kind that stands out by `lift`.
    pub fn with_lift(&self, lift: f64, neutral: f64) -> Oval {
        match self.shape {
            Shape::Ellipse(_) => Oval::new(self.round, lift, neutral),
            Shape::Pulled(_) => Oval::pulled(self.round, lift, neutral),
        }
    }

    /// How far it stands out on its long axis.
    pub fn lift(&self) -> f64 {
        self.long - self.round
    }

    /// Point of the oval below the angle `theta` of the round ring, and the direction out of the oval.
    pub fn frame(&self, theta: f64) -> (V3, V3) {
        match &self.shape {
            Shape::Ellipse(series) => {
                let (s, c) = (theta + sines(series, theta)).sin_cos();
                (v2(self.long * c, self.short * s), v2(self.short * c, self.long * s).normalized())
            }
            Shape::Pulled(ring) => {
                let (on, out) = ring.frame(theta);
                (on - out * (ring.neutral - self.round), out)
            }
        }
    }

    /// Where the point at the radius `r` and the angle `theta` of the round ring goes.
    pub fn at(&self, r: f64, theta: f64) -> V3 {
        let (on, out) = self.frame(theta);
        on + out * (r - self.round)
    }

    /// The same for a point of the round ring; its height stays.
    pub fn bend(&self, p: V3) -> V3 {
        self.at(p.xy_norm(), p.angle()).with_z(p.z)
    }
}

// ---------------------------------------------------------------------------
// shells

/// Accuracy of edges [mm]. CAD programs allow 1e-7 mm.
const EDGE_FIT: f64 = 1e-8;

/// Degree of curves and surfaces around the axis.
const AROUND: usize = 5;

/// Way between two rims of a shell, in the half plane beside its axis.
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum Way {
    Line,
    /// Less than half of a circle with this center (radius and height).
    Arc([f64; 2]),
}

/// Outline of a shell in the half plane beside its axis: radii and heights of the corners, and how it goes on from there.
/// With the radius to the right and the height upwards, the material lies on the left.
pub type Corner = (f64, f64, Way);

/// Circle or oval around the axis at which two faces meet.
#[derive(Clone, Debug)]
pub struct Rim {
    /// Radius in the round shape.
    pub r: f64,
    pub z: f64,
    /// Never bent.
    stiff: bool,
    verts: Vec<usize>,
    edges: Vec<usize>,
}

impl Rim {
    pub fn outline(&self) -> Vec<OEdge> {
        self.edges.iter().map(|&e| (e, true)).collect()
    }
}

/// The oval at a height, nothing where a body is round.
pub type OvalAt<'a> = Box<dyn Fn(f64) -> Option<Oval> + 'a>;

/// Builds bodies that are turned around Z, and then possibly bent.
pub struct Shell<'a> {
    oval: OvalAt<'a>,
    /// The ovals that were already needed, by the bits of the height.
    known: RefCell<HashMap<u64, Option<Rc<Oval>>>>,
    /// Number of faces around the axis.
    sectors: usize,
    /// Shares of a sector at which curves and surfaces are exact.
    fits: Vec<f64>,
    /// The same for the points of the mesh.
    points: Vec<f64>,
    /// Accuracy of the surfaces along the axis, and chord tolerance of the mesh.
    fit: f64,
    tol: f64,
}

impl<'a> Shell<'a> {
    /// Without bending.
    pub fn round(largest: f64, tol: f64) -> Shell<'a> {
        Shell::new(Box::new(|_| None), &[], largest, 0.0, tol)
    }

    /// `widest`: the oval that is bent most; `largest`: largest radius in the round shape; `fit`: accuracy of surfaces
    /// along the axis; `tol`: chord tolerance of the mesh.
    pub fn bent(oval: OvalAt<'a>, widest: &Oval, largest: f64, fit: f64, tol: f64) -> Shell<'a> {
        Shell::new(oval, &[widest], largest, fit, tol)
    }

    fn new(oval: OvalAt<'a>, ovals: &[&Oval], largest: f64, fit: f64, tol: f64) -> Shell<'a> {
        let sectors = if ovals.is_empty() { 2 } else { 4 };
        let turn = 2.0 * PI / sectors as f64;
        // everything between the oval and the largest radius, and a circle
        let family = |u: f64| -> Vec<V3> {
            let round = std::iter::once(v2((turn * u).cos(), (turn * u).sin()) * largest);
            ovals.iter().flat_map(|o| [o.round, largest].map(|r| o.at(r, turn * u))).chain(round).collect()
        };
        let edge_fit = EDGE_FIT.max(1e-13 * largest);
        let fits = if ovals.is_empty() { Vec::new() } else { BSpline::fit_degree(family, &[], edge_fit, AROUND).0 };
        let tol = tolerance_at(largest, tol);
        let mut n = arc_segments(largest, turn, tol, 6f64.to_radians());
        if !ovals.is_empty() {
            // an oval is bent more at the ends of its long axis
            n = n.max(chord_params(family, tol).len() - 1);
        }
        let points = (0..=n).map(|i| i as f64 / n as f64).collect();
        Shell { oval, known: RefCell::default(), sectors, fits, points, fit, tol }
    }

    fn oval(&self, z: f64) -> Option<Rc<Oval>> {
        self.known.borrow_mut().entry(z.to_bits()).or_insert_with(|| (self.oval)(z).map(Rc::new)).clone()
    }

    /// Angle at a share of a sector.
    fn angle(&self, sector: usize, share: f64) -> f64 {
        2.0 * PI * (sector as f64 + share) / self.sectors as f64
    }

    /// The angles at which curves and surfaces of a sector are exact. They are their parameters: those of a circle are
    /// angles, too, so that CAD programs find it on a bent surface without having to approximate its way there.
    fn fit_angles(&self, sector: usize) -> Vec<f64> {
        self.fits.iter().map(|&share| self.angle(sector, share)).collect()
    }

    pub fn rim(&self, s: &mut Solid, r: f64, z: f64) -> Rim {
        self.rim_of(s, r, z, false)
    }

    fn rim_of(&self, s: &mut Solid, r: f64, z: f64, stiff: bool) -> Rim {
        // on the axis there is nothing to go around
        let n = if r > 0.0 { self.sectors } else { 0 };
        let oval = if stiff { None } else { self.oval(z) };
        let at = |angle: f64| point(oval.as_deref(), r, angle, z);
        let verts: Vec<usize> = (0..n).map(|k| s.vertex(at(self.angle(k, 0.0)))).collect();
        let edges = (0..n)
            .map(|k| {
                let line = |shares: &[f64]| shares.iter().map(|&u| at(self.angle(k, u))).collect::<Vec<_>>();
                let (v0, v1) = (verts[k], verts[(k + 1) % n]);
                let curve = if oval.is_some() {
                    let mut c = BSpline::interpolate(&line(&self.fits), &self.fit_angles(k), AROUND);
                    (c.ctrl[0], *c.ctrl.last_mut().unwrap()) = (s.vertices[v0], s.vertices[v1]);
                    Curve::BSpline(c)
                } else {
                    Curve::Circle { center: V3::Z * z, axis: V3::Z, xdir: V3::X, radius: r }
                };
                s.edge(curve, v0, v1, line(&self.points))
            })
            .collect();
        Rim { r, z, stiff, verts, edges }
    }

    /// Adds the faces between two rims. Seen with the radius to the right and the axis upwards, the material
    /// is on the left of the way from `a` to `b`.
    pub fn between(&self, s: &mut Solid, a: &Rim, b: &Rim, way: Way) {
        let path = |v: f64| -> (f64, f64) {
            match way {
                _ if v == 0.0 => (a.r, a.z),
                _ if v == 1.0 => (b.r, b.z),
                Way::Line => (a.r + (b.r - a.r) * v, a.z + (b.z - a.z) * v),
                Way::Arc([r, z]) => {
                    let (from, sweep, radius) = arc_of(a, b, [r, z]);
                    let (sin, cos) = (from + sweep * v).sin_cos();
                    (r + radius * cos, z + radius * sin)
                }
            }
        };
        let n = self.sectors;
        let oval = |z: f64| if a.stiff && b.stiff { None } else { self.oval(z) };
        let at = |angle: f64, v: f64| {
            let (r, z) = path(v);
            point(oval(z).as_deref(), r, angle, z)
        };
        let bent = [0.0, 0.5, 1.0].iter().any(|v| oval(path(*v).1).is_some());
        let few: Vec<f64> = (0..=4).map(|i| self.angle(0, 0.25 * i as f64)).collect();
        let family = |v: f64| -> Vec<V3> {
            let (r, z) = path(v);
            let oval = oval(z);
            few.iter().map(|&angle| point(oval.as_deref(), r, angle, z)).collect()
        };
        let straight = {
            let (from, to) = (family(0.0), family(1.0));
            [0.25, 0.5, 0.75].iter().all(|&v| family(v).iter().zip(from.iter().zip(&to)).all(|(p, (a, b))| p.dist(a.lerp(*b, v)) < 1e-9 * a.dist(*b)))
        };
        let steps = match way {
            _ if straight => vec![0.0, 1.0],
            Way::Arc(center) if !bent => {
                let (_, sweep, radius) = arc_of(a, b, center);
                let n = arc_segments(radius, sweep, self.tol, 15f64.to_radians());
                (0..=n).map(|i| i as f64 / n as f64).collect()
            }
            _ => chord_params(family, self.tol),
        };
        let fits = if !bent {
            Vec::new()
        } else if straight {
            vec![0.0, 1.0]
        } else {
            BSpline::fit_degree(family, &[], self.fit, 3).0
        };
        // rows of points for the surfaces and the mesh share the ovals of all sectors
        let rows = |heights: &[f64], shares: &[f64]| -> Vec<Vec<Vec<V3>>> {
            let ends: Vec<((f64, f64), Option<Rc<Oval>>)> = heights.iter().map(|&v| (path(v), oval(path(v).1))).collect();
            let column = |k: usize, u: f64| ends.iter().map(|((r, z), oval)| point(oval.as_deref(), *r, self.angle(k, u), *z)).collect();
            (0..n).map(|k| shares.iter().map(|&u| column(k, u)).collect()).collect()
        };
        let across: Vec<usize> = (0..n)
            .map(|k| {
                let angle = self.angle(k, 0.0);
                let line: Vec<V3> = steps.iter().map(|&v| at(angle, v)).collect();
                let curve = match way {
                    _ if straight => Curve::Line,
                    Way::Arc(center) if !bent => {
                        let (_, sweep, radius) = arc_of(a, b, center);
                        let (sin, cos) = angle.sin_cos();
                        Curve::Circle {
                            center: v3(center[0] * cos, center[0] * sin, center[1]),
                            // from the radius to the axis is a turn against the direction around the axis
                            axis: v2(sin, -cos) * sweep.signum(),
                            xdir: v2(cos, sin),
                            radius,
                        }
                    }
                    _ => {
                        let mut c = BSpline::interpolate(&fits.iter().map(|&v| at(angle, v)).collect::<Vec<_>>(), &fits, 3);
                        (c.ctrl[0], *c.ctrl.last_mut().unwrap()) = (s.vertices[a.verts[k]], s.vertices[b.verts[k]]);
                        Curve::BSpline(c)
                    }
                };
                s.edge(curve, a.verts[k], b.verts[k], line)
            })
            .collect();
        let (surfaces, grids) = (rows(&fits, &self.fits), rows(&steps, &self.points));
        for (k, mut grid) in grids.into_iter().enumerate() {
            let next = (k + 1) % n;
            grid[0] = s.edges[across[k]].poly.clone();
            *grid.last_mut().unwrap() = s.edges[across[next]].poly.clone();
            for (i, row) in grid.iter_mut().enumerate() {
                row[0] = s.edges[a.edges[k]].poly[i];
                *row.last_mut().unwrap() = s.edges[b.edges[k]].poly[i];
            }
            let up = b.z > a.z;
            let (surface, same_sense) = match way {
                _ if bent => (Surface::BSpline(BSplineSurface::interpolate(&surfaces[k], &self.fit_angles(k), &fits, [AROUND, 3])), true),
                Way::Arc(center) => {
                    let (_, sweep, minor) = arc_of(a, b, center);
                    (Surface::Torus { origin: V3::Z * center[1], axis: V3::Z, xdir: V3::X, major: center[0], minor }, sweep > 0.0)
                }
                Way::Line if a.r == b.r => (Surface::Cylinder { origin: V3::ZERO, axis: V3::Z, xdir: V3::X, radius: a.r }, up),
                Way::Line => {
                    let (small, large) = if a.r < b.r { (a, b) } else { (b, a) };
                    let half_angle = ((large.r - small.r) / (large.z - small.z).abs()).atan();
                    let axis = V3::Z * (large.z - small.z).signum();
                    (Surface::Cone { origin: V3::Z * small.z, axis, xdir: V3::X, radius: small.r, half_angle }, up)
                }
            };
            let outline = vec![(a.edges[k], true), (across[next], true), (b.edges[k], false), (across[k], false)];
            s.face(surface, same_sense, vec![outline], FaceMesh::Grid { g: grid, flip: false });
        }
    }

    /// Adds the walls and the plane faces along an outline, which can touch the axis. `stiff`: from the first to the last
    /// corner at or above this height nothing is bent. `openings`: outlines of holes in the plane face at a height and
    /// between two radii. Returns the first and the last rim.
    pub fn along(
        &self,
        s: &mut Solid,
        corners: &[Corner],
        stiff: f64,
        openings: impl Fn(f64, [f64; 2]) -> Vec<Vec<OEdge>>,
    ) -> [Rim; 2] {
        let high = |c: &Corner| c.1 >= stiff;
        let stiff = corners.iter().position(high).zip(corners.iter().rposition(high));
        let is_stiff = |i: usize| stiff.is_some_and(|(first, last)| (first..=last).contains(&i));
        let rims: Vec<Rim> = corners.iter().enumerate().map(|(i, &(r, z, _))| self.rim_of(s, r, z, is_stiff(i))).collect();
        for (w, corner) in rims.windows(2).zip(corners) {
            self.wall(s, [&w[0], &w[1]], corner.2, &openings);
        }
        [rims[0].clone(), rims[rims.len() - 1].clone()]
    }

    /// Adds all faces of a closed outline.
    pub fn closed(&self, s: &mut Solid, corners: &[Corner]) {
        let rims: Vec<Rim> = corners.iter().map(|&(r, z, _)| self.rim(s, r, z)).collect();
        for (i, corner) in corners.iter().enumerate() {
            self.wall(s, [&rims[i], &rims[(i + 1) % rims.len()]], corner.2, |_, _| Vec::new());
        }
    }

    /// Faces between two rims, also at the same height.
    fn wall(&self, s: &mut Solid, [a, b]: [&Rim; 2], way: Way, openings: impl Fn(f64, [f64; 2]) -> Vec<Vec<OEdge>>) {
        if a.z != b.z {
            return if a.r > 0.0 { self.between(s, a, b, way) };
        }
        let up = b.r < a.r;
        let (outer, inner) = if up { (a, b) } else { (b, a) };
        let mut loops = vec![outer.outline()];
        loops.extend((inner.r > 0.0).then(|| inner.outline()));
        loops.extend(openings(a.z, [inner.r, outer.r]));
        flat(s, a.z, up, loops);
    }
}

fn point(oval: Option<&Oval>, r: f64, angle: f64, z: f64) -> V3 {
    match oval {
        Some(o) => o.at(r, angle).with_z(z),
        None => v3(r * angle.cos(), r * angle.sin(), z),
    }
}

/// Direction from the center of an arc to its begin, turn to its end and radius.
fn arc_of(a: &Rim, b: &Rim, [r, z]: [f64; 2]) -> (f64, f64, f64) {
    let (from, to) = (v2(a.r - r, a.z - z), v2(b.r - r, b.z - z));
    let sweep = (to.angle() - from.angle() + PI).rem_euclid(2.0 * PI) - PI;
    (from.angle(), sweep, from.xy_norm())
}

#[cfg(test)]
mod tests {
    use super::*;

    /// Length of a line at the radius `r` from the angle 0 to `to`.
    fn length(o: &Oval, r: f64, to: f64) -> f64 {
        let n = 20000;
        let at = |i: usize| o.at(r, to * i as f64 / n as f64);
        let chords: f64 = (0..n).map(|i| at(i).dist(at(i + 1))).sum();
        let half: f64 = (0..n / 2).map(|i| at(2 * i).dist(at(2 * i + 2))).sum();
        chords + (chords - half) / 3.0
    }

    fn all() -> Vec<(Oval, f64)> {
        let mut out = Vec::new();
        for lift in [1e-9, 1e-3, 0.02, 0.1, 0.25, 0.3] {
            for (round, neutral) in [(1.0, 1.0), (1.0, 1.02), (30.0, 30.4), (1e6, 1.01e6)] {
                out.push((Oval::pulled(round, lift * neutral, neutral), neutral));
                out.push((Oval::new(round, lift * neutral, neutral), neutral));
            }
        }
        out
    }

    #[test]
    fn a_ring_keeps_its_length_and_its_thickness() {
        for (o, neutral) in all() {
            for to in [0.1, 0.5 * PI, 2.0, PI, 2.0 * PI] {
                let error = length(&o, neutral, to) / (neutral * to) - 1.0;
                assert!(error.abs() < 3e-9, "{error:e} at {to} of {o:?}");
            }
            for theta in [-7.0, -1.0, 0.0, 0.3, 1.5, FRAC_PI_2, 2.0, 3.0, PI, 4.0, 5.0, 100.0] {
                let [(a, out), (b, _)] = [o.frame(theta), o.frame(theta + 1e-6)];
                // the direction out of the ring is perpendicular to it
                assert!((b - a).normalized().dot(out).abs() < 2e-6, "{theta} of {o:?}");
                assert!((o.at(o.round + 0.5, theta) - a - out * 0.5).xy_norm() < 1e-9 * o.round);
                // all quarters are alike
                for (other, place) in [(-theta, v2(a.x, -a.y)), (PI - theta, v2(-a.x, a.y)), (theta + PI, a * -1.0)] {
                    assert!(o.frame(other).0.dist(place) < 1e-13 * o.round * (1.0 + theta.abs()), "{theta} {other} of {o:?}");
                }
            }
            assert!((o.at(o.round, 0.0).x - o.long).abs() < 1e-14 * o.round && (o.lift() - (o.long - o.round)).abs() < 1e-15);
            assert!((o.at(o.round, FRAC_PI_2).y - o.short).abs() < 1e-14 * o.round);
        }
    }

    #[test]
    fn a_ring_between_two_rollers_is_an_elastic_line() {
        // force and bending from an independent calculation
        for (far, force, bend, short) in [(0.02, 0.2348, 1.0872, 0.98126), (0.25, 0.9778, 2.498, 0.6968), (0.3, 0.9932, 3.019, f64::NAN)] {
            let o = Oval::pulled(1.0, far, 1.0);
            let Shape::Pulled(ring) = &o.shape else { unreachable!() };
            assert!((ring.force - force).abs() < 6e-5 && (ring.bend - bend).abs() < 6e-4, "{ring:?}");
            assert!(short.is_nan() || (o.short - short).abs() < 6e-5, "{o:?}");
        }
        // a small push: the linear theory of a thin ring
        let (far, c) = (1e-5, FRAC_PI_2 - 4.0 / PI);
        let o = Oval::pulled(1.0, far, 1.0);
        for i in 0..=20 {
            let t = FRAC_PI_2 * i as f64 / 20.0;
            let linear = ((FRAC_PI_2 - t) * t.cos() + t.sin() - 4.0 / PI) / c;
            let out = (o.at(1.0, t).dot(v2(t.cos(), t.sin())) - 1.0) / far;
            assert!((out - linear).abs() < 2e-4, "{t}: {out} {linear}");
        }
        // the bending moment, and with it the curvature, changes evenly with the distance from the line of the force
        let o = Oval::pulled(20.0, 4.0, 20.0);
        let curvature = |t: f64| {
            let h = 1e-4;
            let [a, b, c] = [t - h, t, t + h].map(|t| o.at(20.0, t));
            let (v, w) = ((c - a) * 0.5, a + c - b * 2.0);
            v.cross(w).z / v.xy_norm().powi(3)
        };
        let ends = [0.01, 1.5].map(|t| (o.at(20.0, t).y, curvature(t)));
        for t in [0.2, 0.5, 0.9, 1.3] {
            let share = (o.at(20.0, t).y - ends[0].0) / (ends[1].0 - ends[0].0);
            let expected = ends[0].1 + (ends[1].1 - ends[0].1) * share;
            assert!((curvature(t) / expected - 1.0).abs() < 1e-5, "{t}: {} {expected}", curvature(t));
        }
        assert!((o.sharpest * curvature(1e-3) - 1.0).abs() < 1e-3);
    }
}
