//! Worm gear sets: a worm, which is a helical gear with very few teeth that wind around it, and its
//! wheel. Their axes cross at 90 degrees.
//!
//! Both are cut by the same rack, so a plain helical gear can be the wheel. It touches the worm only
//! at points. The teeth of a throated wheel wrap around the worm and touch it along lines: they are
//! what a hob of the shape of the worm leaves of the wheel while both turn.
//!
//! These teeth are calculated in planes across the axis of the wheel. In such a plane the section of
//! the turning hob moves like a rack, so the law of gearing holds: a point of the hob touches the
//! finished wheel when the normal there, seen in the plane, passes through the pitch point. This
//! leads from every point of the thread of the hob directly to a point of the wheel.

use crate::brep::*;
use crate::bspline::*;
use crate::calc::*;
use crate::geom::*;
use crate::params::*;
use crate::profile::{steps, too_deep};
use crate::turned::{down, up, ROUNDING};
use std::f64::consts::{FRAC_PI_2, PI};
use std::sync::OnceLock;

/// Accuracy of the flanks of a throated wheel, in modules.
const FIT: f64 = 5e-5;

/// Least thickness of a tooth at its tip, in modules.
const LAND: f64 = 0.05;

/// Least height of the teeth of a throated wheel at its end faces, in modules.
const END_HEIGHT: f64 = 0.25;

/// Where the rounding of the hob reaches higher than this share of the tooth height, the faces of
/// the fillet and the flank no longer meet at its end.
const SHARE: f64 = 0.8;

/// Share of the tooth height that the rounding of the hob may cut in the middle of the teeth.
const MAX_SHARE: f64 = 0.98;

// ---------------------------------------------------------------------------
// hob

/// Thread of the hob: the flanks of the worm, but higher because of the clearance, and rounded at
/// the tip.
#[derive(Clone, Debug)]
struct Hob {
    hand: f64,
    /// Advance along the axis per radian.
    p: f64,
    /// Base radius of the flanks, and half of the angle between them there.
    rb: f64,
    psi: f64,
    tip: f64,
    /// Radius of the rounding in the axial section, and its center: the radius and the distance from
    /// the middle of the thread.
    rho: f64,
    center: (f64, f64),
    /// Radius where the rounding ends and the flank begins, and the direction of the normal there.
    end: f64,
    phi: f64,
    /// The requested rounding was too large.
    reduced: bool,
}

impl Hob {
    /// `depth`: how far the hob reaches beyond the pitch circle of the worm. `wider`: how much its
    /// thread is thicker than one without backlash.
    fn new(worm: &GearGeom, m: f64, depth: f64, rho: f64, wider: f64) -> Result<Hob, String> {
        let p = worm.r / worm.beta.tan();
        let mut hob = Hob {
            hand: worm.hand,
            p,
            rb: worm.rb,
            psi: PI * worm.mt / (4.0 * worm.r) + inv(worm.alpha_t) + 0.5 * wider / p,
            tip: worm.r + depth,
            rho,
            center: (0.0, 0.0),
            end: 0.0,
            phi: 0.0,
            reduced: false,
        };
        while !hob.round_tip(worm.rf, m) {
            hob.reduced = true;
            if hob.rho <= MIN_RHO * m {
                return Err("齒根係數過大或導程角過大，滾刀齒頂寬度不足，請加大蝸桿節圓直徑 (dedendum or lead angle too large; increase worm.pitch_diameter)".into());
            }
            hob.rho = (0.9 * hob.rho).max(MIN_RHO * m);
        }
        Ok(hob)
    }

    /// Half of the thickness of the thread along the axis at the radius `r`, between the flanks.
    fn half_width(&self, r: f64) -> f64 {
        let t = ((r / self.rb).powi(2) - 1.0).max(0.0).sqrt();
        self.p * (self.psi - (t - t.atan()))
    }

    /// Its derivative.
    fn slope(&self, r: f64) -> f64 {
        -self.p * ((r / self.rb).powi(2) - 1.0).max(0.0).sqrt() / r
    }

    /// Puts the rounding between the flank and the tip. False if there is no room for it.
    fn round_tip(&mut self, root: f64, m: f64) -> bool {
        // the center of the rounding is as far below the tip as from the flank
        let excess = |r: f64| {
            let s = self.slope(r);
            r + self.rho * s / 1f64.hypot(s) - (self.tip - self.rho)
        };
        self.end = zero(excess, root.max(self.rb), self.tip, self.tip);
        let s = self.slope(self.end);
        self.phi = s.abs().atan();
        self.center = (self.tip - self.rho, self.half_width(self.end) - self.rho * self.phi.cos());
        self.center.1 >= 0.01 * m
    }
}

/// Zero of a function between `a`, where it is negative, and `b`, where it is positive and may be
/// infinite. `scale`: size of the numbers that it compares.
pub(crate) fn zero(f: impl Fn(f64) -> f64, mut a: f64, mut b: f64, scale: f64) -> f64 {
    let (mut fa, mut fb) = (f(a), f(b));
    if fa >= 0.0 {
        return a;
    }
    if fb <= 0.0 {
        return b;
    }
    // regula falsi that halves the value at an end which stays (Illinois)
    let mut last = 0;
    for _ in 0..200 {
        let middle = 0.5 * (a + b);
        let c = if fa.is_finite() && fb.is_finite() { (a * fb - b * fa) / (fb - fa) } else { middle };
        let c = if c > a.min(b) && c < a.max(b) { c } else { middle };
        let fc = f(c);
        if fc.abs() <= 1e-14 * scale || c == a || c == b {
            return c;
        }
        if fc < 0.0 {
            (a, fa) = (c, fc);
            if last == -1 {
                fb *= 0.5;
            }
            last = -1;
        } else {
            (b, fb) = (c, fc);
            if last == 1 {
                fa *= 0.5;
            }
            last = 1;
        }
    }
    0.5 * (a + b)
}

// ---------------------------------------------------------------------------
// teeth of a throated wheel

/// Teeth of a throated wheel. Its middle plane contains the axis of the worm, heights are measured
/// from there.
#[derive(Clone, Debug)]
pub struct Throat {
    hob: Hob,
    /// Distance between the axes.
    a: f64,
    /// Pitch radius.
    r: f64,
    /// Angle between two teeth.
    step: f64,
    /// Module.
    m: f64,
    /// Half of the face width.
    half: f64,
    /// The tips of the teeth leave this radius around the axis of the worm free ...
    throat: f64,
    /// ... and stay within this one around the axis of the wheel.
    outer: f64,
    /// The faces of a tooth, and the sizes of the chamfers and the tolerance for which they were made. They take the
    /// longest, and are needed for the estimate of the size as well as for the solid.
    made: OnceLock<([f64; 2], f64, Vec<Vec<Patch>>)>,
}

/// Point of the wheel that the hob touches, in polar coordinates seen from a tooth space whose
/// middle lies on +X in the middle plane.
struct Touch {
    r: f64,
    angle: f64,
    /// The normal of the hob points away from the wheel, because its thread leans over in the plane.
    leaning: bool,
}

impl Touch {
    /// The radius, which goes to infinity before the thread leans over.
    fn radius(&self) -> f64 {
        if self.leaning { f64::INFINITY } else { self.r }
    }
}

impl Throat {
    /// Radius of the root in the plane at the height `h`.
    fn root(&self, h: f64) -> f64 {
        self.a - (self.hob.tip.powi(2) - h * h).max(0.0).sqrt()
    }

    /// Radius of the tips, without chamfers.
    fn tip(&self, h: f64) -> f64 {
        if h.abs() < self.throat { self.outer.min(self.a - (self.throat.powi(2) - h * h).sqrt()) } else { self.outer }
    }

    /// Distance from the middle plane at which the tips leave the throat.
    fn edge(&self) -> f64 {
        (self.throat.powi(2) - (self.a - self.outer).powi(2)).max(0.0).sqrt()
    }

    /// Smallest root radius on the end faces.
    pub fn end_root(&self) -> f64 {
        self.root(self.half)
    }

    /// Largest radius of the wheel.
    pub fn outer(&self) -> f64 {
        self.tip(self.half)
    }

    /// Slices of the teeth: their lower and upper end above the left end face, and their radius.
    pub fn slices(&self) -> impl Iterator<Item = ([f64; 2], f64)> + '_ {
        let n = 16;
        let z = move |i: f64| 2.0 * self.half * i / n as f64;
        (0..n).map(move |i| ([z(i as f64), z(i as f64 + 1.0)], self.tip(z(i as f64 + 0.5) - self.half)))
    }

    /// Where the point of the hob at the radius `r` and the distance `w` from the middle of the
    /// thread, with the normal `n` (radial, axial), touches the wheel in the plane at the height `h`.
    fn touch(&self, h: f64, (r, w): (f64, f64), n: (f64, f64)) -> Touch {
        let (p, pitch) = (self.hob.hand * self.hob.p, self.a - self.r);
        // distance from the axis of the hob in the plane, and how far the thread has advanced there
        let x = (r * r - h * h).max(0.0).sqrt();
        let middle = p * h.atan2(x);
        // component of the normal towards the wheel
        let nx = n.0 * x / r + p * h / (r * r) * n.1;
        let y = (x - pitch) * n.1 / nx;
        let angle = y.atan2(self.a - x) - (y - middle - w) / self.r;
        Touch { r: (self.a - x).hypot(y), angle, leaning: nx <= 0.0 }
    }

    /// The same for a point on the flank of the hob.
    fn flank(&self, h: f64, r: f64) -> Touch {
        let s = self.hob.slope(r);
        let n = 1f64.hypot(s);
        self.touch(h, (r, self.hob.half_width(r)), (-s / n, 1.0 / n))
    }

    /// The same for the rounding, where its normal has the angle `q` to the radial direction.
    fn rounding(&self, h: f64, q: f64) -> Touch {
        let (Hob { rho, center, .. }, (sin, cos)) = (&self.hob, q.sin_cos());
        self.touch(h, (center.0 + rho * cos, center.1 + rho * sin), (cos, sin))
    }

    /// Largest radius of the tips in the planes at the heights `h` and `-h`: the worm must have its
    /// complete flank (from the radius `form` on) where the tip touches it, and the teeth must not
    /// become pointed.
    fn highest_tip(&self, h: f64, form: f64) -> f64 {
        let borders = [Border::new(self, h), Border::new(self, -h)];
        let mut tip = self.tip(h);
        if form > h.abs() {
            tip = borders.iter().map(|b| self.flank(b.h, form).radius()).fold(tip, f64::min);
        }
        let land = |r: f64| r * (self.step - borders[0].angle(r) - borders[1].angle(r));
        let min = LAND * self.m;
        if land(tip) >= min * (1.0 - 1e-6) {
            return tip;
        }
        let mut low = borders.iter().map(|b| b.join).fold(self.root(h), f64::max).min(tip);
        if land(low) <= min {
            // even the fillets meet
            low = self.root(h);
        }
        if land(low) <= min { low } else { zero(|r| min - land(r), low, tip, self.m) }
    }

    /// Lowers the tips where they would not fit. False if no useful teeth are left.
    fn fit_tips(&mut self, form: f64) -> bool {
        // tips a bit lower or higher make no difference
        let same = 2e-3 * self.m;
        let mut fits = false;
        for _ in 0..12 {
            fits = true;
            for i in 0..=40 {
                let h = self.half * i as f64 / 40.0;
                let max = self.highest_tip(h, form);
                if max - self.root(h) < 0.1 * self.m {
                    return false;
                }
                if max < self.tip(h) - same {
                    fits = false;
                    // a bit more, because the planes between are not looked at
                    let max = max - 1e-3 * self.m;
                    if self.tip(h) < self.outer {
                        self.throat = h.hypot(self.a - max);
                    } else {
                        self.outer = max;
                    }
                }
            }
            // the teeth are thinnest where their tips leave the throat, and that place moves with the tips
            for _ in 0..50 {
                let edge = self.edge();
                if edge == 0.0 || edge >= self.half {
                    break;
                }
                let max = self.highest_tip(edge, form);
                if max >= self.outer - same {
                    break;
                }
                fits = false;
                self.outer = max - 1e-3 * self.m;
            }
            if fits {
                break;
            }
        }
        let share = Border::new(self, 0.0).share(self.tip(0.0));
        fits && share < 0.97
            && self.tip(0.0) - self.root(0.0) > self.m
            && self.neck() > 0.02 * self.m
            && !(-20..=20).any(|i| self.cuts_again(self.half * i as f64 / 20.0))
    }

    /// Whether the hob cuts into the finished teeth again in the plane at the height `h`. Far from the middle plane of
    /// thin worms with a small pressure angle or a large lead another part of its thread can reach them.
    fn cuts_again(&self, h: f64) -> bool {
        let border = Border::new(self, h);
        // the contact along the thread, with more points where it moves fast; a bit beyond the tips, because what lies
        // between two points is not seen
        let step = 0.05 * self.m;
        let (root, top, low) = (self.root(h), self.tip(h) + step, self.lowest(h));
        let path = |n: usize, at: &dyn Fn(f64) -> Touch| {
            let mut points: Vec<(f64, Touch)> = steps(n).into_iter().map(|u| (u, at(u))).collect();
            let mut i = 1;
            while i < points.len() {
                let ((u, p), (v, q)) = (&points[i - 1], &points[i]);
                if (p.r.min(top) - q.r.min(top)).abs() > step && v - u > 1e-5 {
                    let middle = 0.5 * (u + v);
                    points.insert(i, (middle, at(middle)));
                } else {
                    i += 1;
                }
            }
            points.into_iter().map(|p| p.1)
        };
        let flank: Vec<Touch> = path(80, &|u| self.flank(h, border.start + (low - border.start) * u)).collect();
        // the contact has to move steadily from the fillet to the tip
        let mut highest = 0.0f64;
        let back = flank.iter().map(|p| p.radius().min(top)).any(|r| {
            highest = highest.max(r);
            r < highest - 1e-4 * self.m
        });
        let mut leaning = path(20, &|u| self.rounding(h, (FRAC_PI_2 - self.hob.phi) * u)).chain(flank).filter(|p| p.leaning);
        back || leaning.any(|p| p.r > root && p.r < top && p.r * (p.angle - border.angle(p.r)) > 1e-5 * self.m)
    }

    /// Smallest radius of the hob in the plane at the height `h` that belongs to its flank.
    fn lowest(&self, h: f64) -> f64 {
        self.hob.rb.max(h.abs()) * (1.0 + 1e-12)
    }

    /// Least thickness of the teeth between the fillets of both sides, which deep undercut can cut through.
    fn neck(&self) -> f64 {
        let at = |h: f64| {
            let borders = [Border::new(self, -h), Border::new(self, h)];
            let (root, top) = (self.root(h), borders[0].join.max(borders[1].join).min(self.tip(h)));
            let width = |r: f64| r * (self.step - borders[0].angle(r) - borders[1].angle(r));
            steps(12).into_iter().map(|u| width(root + (top - root) * u)).fold(f64::MAX, f64::min)
        };
        steps(20).into_iter().map(|u| at(self.half * (2.0 * u - 1.0))).fold(f64::MAX, f64::min)
    }

    /// Largest face width at which the teeth still have some height at the end faces.
    fn max_width(&self) -> f64 {
        let across = self.a - self.outer + END_HEIGHT * self.m;
        let half = (self.hob.tip.powi(2) - across * across).max(0.0).sqrt();
        2.0 * half.min(self.hob.end - 0.05 * self.m)
    }

    /// Largest chamfer at the outer edges.
    pub fn max_chamfer(&self) -> f64 {
        (self.outer() - self.end_root() - 0.2 * self.m).max(0.0)
    }

    /// The teeth in a section through the axis: heights above the left end face, and the radii of
    /// the tips and of the roots there.
    pub fn section(&self, chamfer: [f64; 2]) -> Vec<(f64, f64, f64)> {
        let layers = Layers::new(self, chamfer);
        let mut heights: Vec<f64> = (0..=40).map(|i| self.half * (i as f64 / 20.0 - 1.0)).collect();
        heights.extend(&layers.breaks);
        heights.sort_by(f64::total_cmp);
        heights.into_iter().map(|h| (h + self.half, layers.tip(h), self.root(h))).collect()
    }
}

/// Upper border (counter-clockwise from the middle) of a tooth space in the plane at the height `h`.
/// The lower border is its mirror image at the height `-h`.
struct Border<'a> {
    t: &'a Throat,
    h: f64,
    /// Radius of the wheel up to which the rounding of the hob has cut it.
    join: f64,
    /// Radius of the hob at which its flank starts to touch the wheel.
    start: f64,
    /// Height of the flank that the rounding of the hob has cut away.
    undercut: f64,
}

impl<'a> Border<'a> {
    fn new(t: &'a Throat, h: f64) -> Self {
        let end = t.hob.end;
        let at = |r: f64| t.flank(h, r).radius();
        let mut b = Border { t, h, join: at(end), start: end, undercut: 0.0 };
        if at(end - 1e-6 * t.hob.tip) >= b.join {
            return b;
        }
        // undercut: the flank of the hob touches the wheel first below the end of the rounding
        let (mut lo, mut hi) = (t.lowest(h), end);
        for _ in 0..90 {
            let (p, q) = (hi - 0.618 * (hi - lo), lo + 0.618 * (hi - lo));
            if at(p) < at(q) { hi = q } else { lo = p }
        }
        b.start = 0.5 * (lo + hi);
        let whole = b.join;
        b.join = zero(|r| b.on_flank(r) - b.on_rounding(r), at(b.start), whole, 1.0);
        b.undercut = whole - b.join;
        b
    }

    fn on_rounding(&self, r: f64) -> f64 {
        let at = |q: f64| self.t.rounding(self.h, q);
        at(zero(|q| at(q).radius() - r, 0.0, FRAC_PI_2 - self.t.hob.phi, r)).angle
    }

    fn on_flank(&self, r: f64) -> f64 {
        let at = |d: f64| self.t.flank(self.h, self.start - d);
        at(zero(|d| at(d).radius() - r, 0.0, self.start - self.t.lowest(self.h), r)).angle
    }

    /// Angle of the border at the radius `r` of the wheel.
    fn angle(&self, r: f64) -> f64 {
        if r <= self.join { self.on_rounding(r) } else { self.on_flank(r) }
    }

    /// Share of the tooth height up to the radius `tip` that the rounding of the hob has cut.
    fn share(&self, tip: f64) -> f64 {
        let root = self.t.root(self.h);
        (self.join - root) / (tip - root)
    }
}

/// Parts of the outline of one tooth space and the tooth behind it, counter-clockwise: flank and
/// fillet of the tooth before, root, fillet, flank, tip.
const STRIPS: usize = 6;

/// The outline in a plane, seen from a tooth space whose middle lies on +X in the middle plane.
struct Section<'a> {
    /// Height above the left end face.
    z: f64,
    root: f64,
    tip: f64,
    /// Lower and upper border of the space.
    borders: [Border<'a>; 2],
    /// Radii at which the fillets end.
    split: [f64; 2],
    /// Angles of the borders at the root and at the tip.
    at_root: [f64; 2],
    at_tip: [f64; 2],
    step: f64,
}

impl Section<'_> {
    fn point(&self, strip: usize, u: f64) -> V3 {
        let polar = |r: f64, angle: f64| v3(r * angle.cos(), r * angle.sin(), self.z);
        let lower = |r: f64| polar(r, -self.borders[0].angle(r));
        let upper = |r: f64| polar(r, self.borders[1].angle(r));
        let ([below, above], root, tip) = (self.split, self.root, self.tip);
        match strip {
            0 => lower(tip + (below - tip) * u),
            1 => lower(root + (below - root) * (1.0 - u).powi(2)),
            2 => polar(root, -self.at_root[0] * (1.0 - u) + self.at_root[1] * u),
            3 => upper(root + (above - root) * u * u),
            4 => upper(above + (tip - above) * u),
            _ => polar(tip, self.at_tip[0].mul_add(-u, self.step * u + self.at_tip[1] * (1.0 - u))),
        }
    }
}

/// How the teeth are divided into faces along the axis.
struct Layers<'a> {
    t: &'a Throat,
    /// Sizes of the chamfers at the outer edges on the left and the right side.
    chamfer: [f64; 2],
    /// Heights where faces end.
    breaks: Vec<f64>,
    /// Towards the left and the right end: distance from the middle plane beyond which the fillets
    /// end at fixed shares of the tooth height, because the rounding of the hob reaches too high.
    fixed: [Option<(f64, [f64; 2])>; 2],
}

/// Faces of one tooth space and the tooth behind it in one layer.
#[derive(Clone, Debug)]
struct Patch {
    surface: BSplineSurface,
    /// Points for the mesh.
    grid: Vec<Vec<V3>>,
}

impl<'a> Layers<'a> {
    fn new(t: &'a Throat, chamfer: [f64; 2]) -> Self {
        let mut l = Layers { t, chamfer, breaks: vec![-t.half, t.half], fixed: [None, None] };
        for (end, sign) in [-1.0, 1.0].into_iter().enumerate() {
            let mut own = Vec::new();
            let mut last = t.half;
            if chamfer[end] > 0.0 {
                last = zero(|x| t.tip(x) - l.cone(end, x), 0.0, t.half, t.m);
                own.push(last);
            }
            let edge = t.edge();
            if edge > 0.0 && edge < last - 1e-4 * t.m {
                own.push(edge);
            }
            let share = |x: f64| l.shares(sign * x).into_iter().fold(0.0, f64::max);
            let steps = 48;
            let x = |i: usize| t.half * i as f64 / steps as f64;
            let shares: Vec<f64> = (0..=steps).map(|i| share(x(i))).collect();
            let high = |i: &usize| shares[*i] >= SHARE;
            // Deep undercut reaches highest in the middle. If it leaves some of the flank there, only what is high up to
            // the end face matters.
            let last_run = (0..=steps).rev().take_while(high).last();
            let flank_remains = shares[..last_run.unwrap_or(steps + 1)].iter().all(|s| *s < MAX_SHARE);
            if let Some(i) = if flank_remains { last_run } else { (0..=steps).find(high) } {
                let mut from = if i == 0 { 0.0 } else { zero(|x| share(x) - SHARE, x(i - 1), x(i), 1.0) };
                // better together with another division than right beside it
                if let Some(near) = own.iter().find(|b| (*b - from).abs() < 0.3 * t.m && share(**b) < 0.95) {
                    from = *near;
                } else if i > 0 && t.half - from < 0.3 * t.m && share(t.half) < 0.97 {
                    from = t.half;
                } else {
                    own.push(from);
                }
                if from < t.half {
                    l.fixed[end] = Some((from, l.shares(sign * from)));
                }
            }
            l.breaks.extend(own.into_iter().map(|x| sign * x));
        }
        l.breaks.sort_by(f64::total_cmp);
        l.breaks.dedup_by(|a, b| (*a - *b).abs() < 1e-9 * t.m);
        l
    }

    /// Radius of the chamfer at the left or the right end, at the distance `x` from the middle plane.
    fn cone(&self, end: usize, x: f64) -> f64 {
        self.t.outer() - self.chamfer[end] + self.t.half - x
    }

    fn tip(&self, h: f64) -> f64 {
        let end = (h > 0.0) as usize;
        let tip = self.t.tip(h);
        if self.chamfer[end] > 0.0 { tip.min(self.cone(end, h.abs())) } else { tip }
    }

    /// How much of the tooth height the rounding of the hob has cut at the lower and the upper border.
    fn shares(&self, h: f64) -> [f64; 2] {
        [-h, h].map(|h| Border::new(self.t, h).share(self.tip(h.abs() * h.signum())))
    }

    fn section(&self, h: f64) -> Section<'a> {
        let t = self.t;
        let borders = [Border::new(t, -h), Border::new(t, h)];
        let (root, tip) = (t.root(h), self.tip(h));
        let split = match self.fixed[(h > 0.0) as usize] {
            Some((from, shares)) if h.abs() >= from => shares.map(|s| root + s * (tip - root)),
            _ => [borders[0].join, borders[1].join],
        };
        let (at_root, at_tip) = ([0, 1].map(|i| borders[i].angle(root)), [0, 1].map(|i| borders[i].angle(tip)));
        Section { z: h + t.half, root, tip, borders, split, at_root, at_tip, step: t.step }
    }

    /// The faces of one tooth for every layer. `tol`: chord tolerance of the mesh.
    fn patches(&self, tol: f64) -> Vec<Vec<Patch>> {
        let fit = FIT * self.t.m;
        let layers: Vec<(Vec<f64>, Vec<Section>)> = self
            .breaks
            .windows(2)
            .map(|b| {
                let at = |v: f64| self.section(if v == 1.0 { b[1] } else { b[0] + (b[1] - b[0]) * v });
                let probe = |v: f64| {
                    let section = at(v);
                    (0..STRIPS).flat_map(|k| [0.0, 0.35, 0.7].map(|u| section.point(k, u))).collect()
                };
                let vs = BSpline::fit_family(probe, &[], fit).0;
                let sections = vs.iter().map(|&v| at(v)).collect();
                (vs, sections)
            })
            .collect();
        let us: Vec<Vec<f64>> = (0..STRIPS)
            .map(|k| {
                let probe = |u: f64| layers.iter().flat_map(|l| l.1.iter().map(move |s| s.point(k, u))).collect();
                BSpline::fit_family(probe, &[], fit).0
            })
            .collect();
        let surfaces: Vec<Vec<BSplineSurface>> = layers
            .iter()
            .map(|(vs, sections)| {
                (0..STRIPS)
                    .map(|k| {
                        let column = |u: f64| -> Vec<V3> {
                            let point = |s: &Section| match (u == 1.0, k + 1) {
                                (false, _) => s.point(k, u),
                                // the point where the next face begins
                                (true, STRIPS) => s.point(0, 0.0).rot_z(self.t.step),
                                (true, next) => s.point(next, 0.0),
                            };
                            sections.iter().map(point).collect()
                        };
                        let pts: Vec<Vec<V3>> = us[k].iter().map(|&u| column(u)).collect();
                        BSplineSurface::interpolate(&pts, &us[k], vs, [3, 3])
                    })
                    .collect()
            })
            .collect();
        // neighboring faces need the same points on their common edges
        let along: Vec<Vec<f64>> = (surfaces.iter())
            .map(|layer| chord_params(|v| layer.iter().flat_map(|s| [0.0, 0.5].map(|u| s.eval(u, v))).collect(), tol))
            .collect();
        let across: Vec<Vec<f64>> = (0..STRIPS)
            .map(|k| chord_params(|u| surfaces.iter().flat_map(|l| [0.0, 0.5, 1.0].map(|v| l[k].eval(u, v))).collect(), tol))
            .collect();
        surfaces
            .into_iter()
            .zip(&along)
            .map(|(layer, vs)| {
                let patch = |(k, surface): (usize, BSplineSurface)| {
                    let grid = across[k].iter().map(|&u| vs.iter().map(|&v| surface.eval(u, v)).collect()).collect();
                    Patch { surface, grid }
                };
                layer.into_iter().enumerate().map(patch).collect()
            })
            .collect()
    }
}

/// Adds the faces of the first `teeth` teeth of a throated wheel and returns the outlines of the left
/// and the right end face.
pub fn build_teeth(s: &mut Solid, g: &GearGeom, t: &Throat, teeth: u32, tol: f64) -> [Vec<OEdge>; 2] {
    let chamfer = g.chamfer.sizes().map(|c| c.min(t.max_chamfer()));
    let make = || Layers::new(t, chamfer).patches(tol);
    let made = t.made.get_or_init(|| (chamfer, tol, make()));
    let other;
    let patches = if (made.0, made.1) == (chamfer, tol) {
        &made.2
    } else {
        other = make();
        &other
    };
    let n = STRIPS * teeth as usize;
    // every tooth is a copy
    let turns: Vec<(f64, f64)> =
        (0..teeth).map(|k| (g.turn(t.half) + (k as f64 + 0.5) * t.step).sin_cos()).map(|(s, c)| (c, s)).collect();
    let turned = |i: usize| {
        let (c, s) = turns[i / STRIPS];
        move |p: V3| p.rot_cs(c, s)
    };

    // vertices and edges in the planes between the layers
    let rings: Vec<(Vec<usize>, Vec<usize>)> = (0..=patches.len())
        .map(|l| {
            let end = l == patches.len();
            let layer = &patches[l.min(patches.len() - 1)];
            let borders: Vec<BSpline> = layer.iter().map(|p| p.surface.border_u(end)).collect();
            let column = |p: &Patch| -> Vec<V3> { p.grid.iter().map(|row| row[if end { row.len() - 1 } else { 0 }]).collect() };
            let lines: Vec<Vec<V3>> = layer.iter().map(column).collect();
            let verts: Vec<usize> = (0..n).map(|i| s.vertex(turned(i)(borders[i % STRIPS].start()))).collect();
            let edges = (0..n)
                .map(|i| {
                    let (k, place) = (i % STRIPS, turned(i));
                    let line = lines[k].iter().map(|&p| place(p)).collect();
                    s.edge(Curve::BSpline(borders[k].map(place)), verts[i], verts[(i + 1) % n], line)
                })
                .collect();
            (verts, edges)
        })
        .collect();

    for (layer, ends) in patches.iter().zip(rings.windows(2)) {
        let [(low, below), (high, above)] = ends else { unreachable!("a layer has two ends") };
        let upright: Vec<usize> = (0..n)
            .map(|i| {
                let (patch, place) = (&layer[i % STRIPS], turned(i));
                let line = patch.grid[0].iter().map(|&p| place(p)).collect();
                s.edge(Curve::BSpline(patch.surface.border_v().map(place)), low[i], high[i], line)
            })
            .collect();
        for i in 0..n {
            let (patch, place, next) = (&layer[i % STRIPS], turned(i), (i + 1) % n);
            let mut grid: Vec<Vec<V3>> = patch.grid.iter().map(|row| row.iter().map(|&p| place(p)).collect()).collect();
            // the faces share the points of their edges
            grid[0] = s.edges[upright[i]].poly.clone();
            *grid.last_mut().unwrap() = s.edges[upright[next]].poly.clone();
            for (j, row) in grid.iter_mut().enumerate() {
                row[0] = s.edges[below[i]].poly[j];
                *row.last_mut().unwrap() = s.edges[above[i]].poly[j];
            }
            let outline = vec![(below[i], true), (upright[next], true), (above[i], false), (upright[i], false)];
            s.face(Surface::BSpline(patch.surface.map(place)), true, vec![outline], FaceMesh::Grid { g: grid, flip: false });
        }
    }
    [&rings[0].1, &rings[rings.len() - 1].1].map(|edges| edges.iter().map(|&e| (e, true)).collect())
}

/// Outline of one tooth in the middle plane, centered on +X, counter-clockwise over one pitch.
pub fn tooth_line(t: &Throat, tol: f64) -> Vec<V3> {
    let section = Layers::new(t, [0.0; 2]).section(0.0);
    let mut line = vec![section.point(3, 0.0)];
    for k in [3, 4, 5, 0, 1, 2] {
        // the tooth lies half a pitch behind this space and before the next one
        let turn = if k < 3 { 0.5 } else { -0.5 } * t.step;
        let at = |u: f64| section.point(k, u).with_z(0.0).rot_z(turn);
        if line.len() == 1 {
            line[0] = at(0.0);
        }
        line.extend(chord_params(|u| vec![at(u)], tol).into_iter().skip(1).map(at));
    }
    line
}

// ---------------------------------------------------------------------------
// pictures of worms

/// The part of a line between two positions. `line`: positions in ascending order, and values.
pub fn between(line: &[(f64, f64)], from: f64, to: f64) -> Vec<(f64, f64)> {
    let mut out = Vec::new();
    for w in line.windows(2) {
        let (a, b) = (w[0], w[1]);
        if b.0 < from || a.0 > to {
            continue;
        }
        let at = |x: f64| if x <= a.0 { a } else if x >= b.0 { b } else { (x, a.1 + (b.1 - a.1) * (x - a.0) / (b.0 - a.0)) };
        for p in [at(from), at(to)] {
            if out.last() != Some(&p) {
                out.push(p);
            }
        }
    }
    out
}

/// Height of a thread of the worm per radian, and the distance between two threads.
fn advance(g: &GearGeom) -> (f64, f64) {
    let p = g.hand * g.r / g.beta.tan();
    (p, 2.0 * PI * p.abs() / g.z as f64)
}

/// Threads of a worm in the half plane that starts at its axis in the direction `at`: heights above
/// the left end face, and radii.
pub fn thread_line(g: &GearGeom, at: f64, tol: f64) -> Result<Vec<(f64, f64)>, String> {
    let (length, (p, pitch)) = (g.face_width, advance(g));
    // a tooth passes the plane while the worm goes on
    let half = PI / g.z as f64;
    let mut angle = -half;
    let mut thread: Vec<(f64, f64)> = Vec::new();
    for q in crate::profile::tooth_line(g, tol)? {
        angle += (q.y.atan2(q.x) - angle + PI).rem_euclid(2.0 * PI) - PI;
        thread.push((-p * angle, q.x.hypot(q.y)));
    }
    if p > 0.0 {
        thread.reverse();
    }
    let first = (p * at).rem_euclid(pitch) - pitch;
    let n = (length / pitch) as usize + 3;
    let line: Vec<(f64, f64)> = (0..n)
        .flat_map(|k| thread[1..].iter().map(move |(z, r)| (z + first + k as f64 * pitch, *r)))
        .collect();
    // chamfers at the ends
    let [left, right] = g.chamfer.sizes();
    let marks = [0.0, left, length - right, length];
    let parts = marks.windows(2).flat_map(|m| between(&line, m[0], m[1]));
    let limit = |z: f64| (g.ra - left + z).min(g.ra - right + length - z).min(g.ra);
    Ok(parts.map(|(z, r)| (z, r.min(limit(z)))).collect())
}

/// Edges of the tips of the threads on the visible side of a worm that lies on its side. `up`:
/// direction in the worm that points up. Each edge runs from the top to the bottom: heights above the
/// left end face, and how far above the axis it is seen.
pub fn visible_edges(g: &GearGeom, up: f64) -> Vec<Vec<(f64, f64)>> {
    let (p, pitch) = advance(g);
    let [left, right] = g.chamfer.sizes();
    let (from, to) = (left, g.face_width - right);
    let half = g.half_angle(g.ra);
    let mut out = Vec::new();
    for edge in [-half, half] {
        // height at the top; the bottom is half a turn further
        let top = (p * (up - edge)).rem_euclid(pitch);
        let (lo, hi) = ((PI * p).min(0.0), (PI * p).max(0.0));
        let first = ((from - hi - top) / pitch).ceil() as i64;
        let last = ((to - lo - top) / pitch).floor() as i64;
        for k in first..=last {
            let start = top + k as f64 * pitch;
            let ends = [(from - start) / p, (to - start) / p];
            let (a, b) = (ends[0].min(ends[1]).max(0.0), ends[0].max(ends[1]).min(PI));
            let point = |i: usize| {
                let turn = a + (b - a) * i as f64 / 16.0;
                (start + p * turn, g.ra * turn.cos())
            };
            if a < b {
                out.push((0..=16).map(point).collect());
            }
        }
    }
    out
}

// ---------------------------------------------------------------------------
// dimensions of a set

/// Dedendum in modules at which nothing is left of the width at the tips of the rack, however small the
/// lead angle is.
fn deepest(s: &Sys) -> f64 {
    (0.25 * PI - 0.025) / s.an.tan()
}

/// The teeth must not be so deep that no diameter of the worm is large enough for them.
pub(crate) fn check_depth(s: &Sys) -> Result<(), String> {
    // worms grow beyond all limits next to the deepest teeth
    let max = 0.95 * deepest(s);
    if s.hf > max + ROUNDING { Err(too_deep(max)) } else { Ok(()) }
}

/// Largest lead angle at which the rack still has some width at its tips.
fn max_lead_angle(s: &Sys) -> f64 {
    (s.hf / deepest(s)).min(1.0).acos().min(60f64.to_radians())
}

/// Smallest pitch diameter of a worm. A throated wheel needs a larger one, because the threads of its
/// hob are higher and must not become pointed.
pub(crate) fn min_diameter(s: &Sys, starts: u32, form: WheelForm) -> f64 {
    let (m, z1) = (s.mn, starts as f64);
    let least = (2.0 * (s.hf + 0.25)).max(z1 / max_lead_angle(s).tan()) * m;
    // half of the width at the tips of the hob, as in [`Hob`]
    let width = |d1: f64| {
        let (p, r) = (0.5 * z1 * m, 0.5 * d1);
        let angle = (s.an.tan() / (z1 * m / d1).atan().sin()).atan();
        let t = (((r + s.hf * m) / (r * angle.cos())).powi(2) - 1.0).sqrt();
        p * (0.5 * PI / z1 + inv(angle) - (t - t.atan())) + 0.25 * s.backlash - (0.01 + MIN_RHO) * m
    };
    let many = 1000.0 * least;
    let min = if form == WheelForm::Throated && width(many) > 0.0 { zero(width, least, many, m) } else { least };
    up(min)
}

/// Pitch diameter that a worm gets if none is given.
fn usual_diameter(s: &Sys, starts: u32) -> f64 {
    let least = 1.1 * min_diameter(s, starts, WheelForm::Throated) / s.mn;
    10f64.max((starts as f64 / 35f64.to_radians().tan()).max(least).ceil()) * s.mn
}

/// Height above the pitch line at which the rack that has cut a gear touches it at the radius `at`.
/// `r`: pitch radius, `angle`: transverse pressure angle.
fn rack_height(r: f64, at: f64, angle: f64) -> f64 {
    let sin2 = angle.sin().powi(2);
    // the difference of the squares without cancellation
    let d = (at - r) * (at + r);
    d / (r + (r * r + d / sin2).max(0.0).sqrt())
}

/// How many teeth touch each other on average.
fn contact_ratio(worm: &GearGeom, wheel: &GearGeom, shift: f64) -> f64 {
    // heights along the rack, from the pitch line of the wheel towards the worm
    let wheel_at = |at: f64| rack_height(wheel.r, at, wheel.alpha_t);
    let worm_at = |at: f64| shift - rack_height(worm.r, at, worm.alpha_t);
    let top = wheel_at(wheel.ra).min(worm_at(worm.form));
    let bottom = wheel_at(wheel.form).max(worm_at(worm.ra));
    (top - bottom).max(0.0) / (wheel.alpha_n.sin() * wheel.alpha_n.cos() * PI * wheel.mn)
}

/// Worm and wheel, and their mesh.
pub(crate) struct Set {
    pub parts: Vec<PartPlan>,
    pub mesh: MeshInfo,
}

/// The tooth system as the worm or the wheel sees it: `beta` is its helix angle, `mt` its transverse
/// module.
fn inclined(s: &Sys, lead: f64, beta: f64, mt: f64, backlash: f64, face: f64) -> Sys {
    let cos = lead.cos();
    Sys {
        mn: s.mn * cos,
        an: s.an,
        beta,
        mt,
        at: (s.an.tan() / beta.cos()).atan(),
        ha: s.ha / cos,
        hf: s.hf / cos,
        rho: s.rho / cos,
        backlash,
        face,
        herringbone: false,
    }
}

/// Worm and wheel with the given teeth. `hand`: +1 for right-handed ones.
pub(crate) fn plan(s: &Sys, hand: f64, worm: &WormPart, wheel: &WheelPart, msg: &mut Messages) -> Result<Set, String> {
    in_range("蝸桿頭數", "worm.starts", worm.starts, limits::STARTS)?;
    check_teeth("蝸輪", wheel.teeth, wheel.profile_shift)?;
    check_depth(s)?;
    let (m, z1) = (s.mn, worm.starts as f64);
    let d1 = if worm.pitch_diameter == 0.0 { usual_diameter(s, worm.starts) } else { worm.pitch_diameter };
    in_range("蝸桿節圓直徑", "worm.pitch_diameter", d1, min_diameter(s, worm.starts, wheel.form)..=limits::MAX_LENGTH).map_err(|e| {
        if d1 >= min_diameter(s, worm.starts, WheelForm::Cylindrical) {
            format!("{e}；圓柱形蝸輪可用較小的蝸桿 (wheel.form cylindrical allows smaller worms)")
        } else {
            e
        }
    })?;
    let lead = (z1 * m / d1).atan();
    let shift = wheel.profile_shift * m;

    // ---- the wheel as a helical gear, which is also the basis of a throated one
    let sys2 = inclined(s, lead, lead, m, s.backlash, s.face);
    let mut part2 = wheel.as_gear();
    part2.profile_shift /= lead.cos();
    let mut own = Messages::default();
    let mut g2 = ext_gear(&sys2, "蝸輪", &part2, 0.0, hand, &mut own)?;
    g2.kind = Kind::Wheel(None);
    let a = 0.5 * d1 + g2.r + shift;

    // ---- worm
    let length = if worm.length == 0.0 {
        // from where the tip circle of the wheel enters the thread to where it leaves it
        let (tip, across) = (g2.r + shift + s.ha * m, g2.r + shift - s.ha * m);
        ((2.0 * ((tip - across) * (tip + across)).sqrt() / m).ceil() * m).max(*limits::FACE_WIDTH.start())
    } else {
        in_range("蝸桿齒長", "worm.length", worm.length, limits::FACE_WIDTH)?;
        worm.length
    };
    let sys1 = inclined(s, lead, FRAC_PI_2 - lead, d1 / z1, s.backlash / lead.tan(), length);
    let part1 = GearPart { face_width: 0.0, ..worm.as_gear() };
    let mut about = Messages::default();
    let mut g1 = ext_gear(&sys1, "蝸桿", &part1, 0.0, hand, &mut about)?;
    g1.kind = Kind::Worm;
    msg.notes.append(&mut about.notes);
    if g1.undercut {
        msg.warnings.push("蝸桿: 導程角大，齒根有根切，可加大蝸桿節圓直徑改善 (undercut; increase worm.pitch_diameter)".into());
    }

    match wheel.form {
        WheelForm::Cylindrical => {
            msg.notes.append(&mut own.notes);
            msg.warnings.append(&mut own.warnings);
        }
        WheelForm::Throated => {
            let t = throat(s, &g1, &g2, a, wheel.outer_diameter, msg).map_err(|e| format!("蝸輪: {e}"))?;
            let border = Border::new(&t, 0.0);
            (g2.ra, g2.rf, g2.form) = (t.tip(0.0), t.root(0.0), border.join);
            g2.undercut = border.undercut > 0.02 * m;
            if g2.undercut {
                msg.warnings.push("蝸輪: 齒數少，產生根切，可用正轉位改善 (undercut; increase wheel.profile_shift)".into());
            }
            g2.kind = Kind::Wheel(Some(Box::new(t)));
        }
    }

    let contact = contact_ratio(&g1, &g2, shift);
    // the thread is displaced along the axis at the end faces of the wheel
    let reach = {
        let height = rack_height(g2.r, g2.ra, g2.alpha_t).max(rack_height(g1.r, g1.ra, g1.alpha_t) - shift);
        let turn = (0.5 * s.face).atan2(g1.r);
        2.0 * (height / sys2.at.tan() + g1.r / g1.beta.tan() * turn)
    };
    if length < reach {
        msg.warnings.push(format!(
            "蝸桿齒長 {length:.2} mm 太短，嚙合範圍需要約 {reach:.1} mm (worm.length is shorter than the contact zone)"
        ));
    }
    let mesh = MeshInfo {
        between: "worm-wheel".into(),
        parts: [0, 1],
        internal: false,
        center_distance: a,
        shaft_angle_deg: Some(90.0),
        working_pressure_angle_deg: sys2.at.to_degrees(),
        transverse_contact_ratio: contact,
        overlap_ratio: 0.0,
        interference: None,
        cam: None,
        wave: None,
    };
    // a thread of the worm points to a tooth space of the wheel in the middle of both
    let half = 0.5 * s.face;
    let place1 = Placement { x: -a, y: -0.5 * length, z: half, rot: -g1.turn(0.5 * length), axis: V3::Y };
    let place2 = Placement::upright(0.0, 0.0, 0.0, PI + PI / wheel.teeth as f64 - g2.turn(half));
    let parts = vec![
        PartPlan { name: "worm".into(), role: "蝸桿".into(), gear: g1, features: ext_features(&part1), place: place1 },
        PartPlan { name: "wheel".into(), role: "蝸輪".into(), gear: g2, features: ext_features(&part2), place: place2 },
    ];
    Ok(Set { parts, mesh })
}

/// Teeth of a throated wheel for a worm. `wheel`: the same wheel as a helical gear, `outer`: its
/// largest diameter (0 = the usual one).
fn throat(s: &Sys, worm: &GearGeom, wheel: &GearGeom, a: f64, outer: f64, msg: &mut Messages) -> Result<Throat, String> {
    let (m, s) = (s.mn, s.rounded());
    let hob = Hob::new(worm, m, s.hf * m, s.rho * m, wheel.thinning)?;
    if hob.reduced {
        msg.notes.push(format!("蝸輪: 齒根圓角係數過大，已縮小為 {:.3} (root fillet reduced)", hob.rho / m));
    }
    let free = worm.r - s.ha * m;
    let throat = a - free;
    if outer != 0.0 {
        in_range("外徑", "wheel.outer_diameter", outer, up(2.0 * throat)..=down(2.0 * a - 0.5 * m))
            .map_err(|e| format!("{e}；0 = 自動 (0 = automatic)"))?;
    }
    // the wheel before its tips are lowered
    let whole = |width: f64| {
        let half = 0.5 * width;
        let step = 2.0 * PI / wheel.z as f64;
        let highest = a - 0.25 * m;
        let outside = highest.min(throat + 0.5 * m);
        let mut t =
            Throat { hob: hob.clone(), a, r: wheel.r, step, m, half, throat: free, outer: outside, made: OnceLock::new() };
        if outer != 0.0 {
            t.outer = 0.5 * outer;
        } else if t.max_width() < width {
            // wide wheels need more
            let need = a - (t.hob.tip.powi(2) - half * half).max(0.0).sqrt() + 1.001 * END_HEIGHT * m;
            t.outer = need.min(t.outer + 0.5 * m).min(highest);
        }
        t
    };
    let finished = |width: f64| Some(whole(width)).filter(|t| t.max_width() >= width).and_then(|mut t| t.fit_tips(worm.form).then_some(t));
    let Some(t) = finished(wheel.face_width) else {
        // narrower teeth may fit
        let (mut max, mut over) = (*limits::FACE_WIDTH.start(), wheel.face_width);
        if finished(max).is_none() {
            return Err("齒形無效，請調整轉位、齒數或蝸桿節圓直徑 (no valid teeth; change profile_shift, teeth or worm.pitch_diameter)".into());
        }
        while over - max > 2e-4 {
            let width = 0.5 * (max + over);
            *(if finished(width).is_some() { &mut max } else { &mut over }) = width;
        }
        let max = down(max);
        return Err(format!(
            "厚度 {} mm 超過這支蝸桿能包覆的寬度，最多 {max} mm。也可以加大蝸桿節圓直徑或蝸輪外徑，或改用圓柱形蝸輪 \
             (face_width at most {max} for this worm; or increase worm.pitch_diameter or wheel.outer_diameter, or use wheel.form cylindrical)",
            wheel.face_width
        ));
    };
    let before = whole(wheel.face_width);
    let before = (before.tip(0.0), before.outer());
    for (name, en, old, new) in [("喉圓直徑", "throat", before.0, t.tip(0.0)), ("外徑", "outer diameter", before.1, t.outer())] {
        if new < old - 1e-6 * m {
            msg.notes.push(format!(
                "蝸輪: 為避免干涉或齒頂變尖，{name}由 {:.3} 縮小為 {:.3} mm ({en} reduced to avoid interference or pointed tips)",
                2.0 * old,
                2.0 * new
            ));
        }
    }
    Ok(t)
}

#[cfg(test)]
mod tests {
    use super::*;

    fn set(z1: u32, z2: u32, d1: f64, width: f64, edit: impl Fn(&mut Common, &mut WheelPart)) -> Set {
        let mut c = Common { face_width: width, ..Default::default() };
        let mut wheel = WheelPart { teeth: z2, ..Default::default() };
        edit(&mut c, &mut wheel);
        let worm = WormPart { starts: z1, pitch_diameter: d1, ..Default::default() };
        plan(&sys_of(&c).unwrap(), c.helix_hand.sign(), &worm, &wheel, &mut Messages::default()).unwrap()
    }

    fn throat_of(set: &Set) -> &Throat {
        set.parts[1].gear.throat().unwrap()
    }

    /// Border of a tooth space in a plane by brute force: the furthest position that the thread of the
    /// hob reaches at the radius `r` of the wheel at any moment.
    fn brute_force(t: &Throat, h: f64, r: f64) -> f64 {
        let hob = &t.hob;
        let thread = |x: f64| {
            let rr = x.hypot(h);
            let (rc, w) = hob.center;
            let w = if rr <= hob.end { hob.half_width(rr) } else { w + (hob.rho.powi(2) - (rr - rc).powi(2)).max(0.0).sqrt() };
            hob.hand * hob.p * h.atan2(x) + w
        };
        let nearest = t.a - (hob.tip.powi(2) - h * h).sqrt();
        let reach = (r * r - nearest * nearest).max(0.0).sqrt();
        let angle = |y: f64| {
            let x = (r * r - y * y).sqrt();
            y.atan2(x) - (y - thread(t.a - x)) / t.r
        };
        let n = 4000;
        let ys = (0..=n).map(|i| reach * (2.0 * i as f64 / n as f64 - 1.0));
        let best = ys.max_by(|a, b| angle(*a).total_cmp(&angle(*b))).unwrap();
        // closer
        let (mut lo, mut hi) = ((best - 2.0 * reach / n as f64).max(-reach), (best + 2.0 * reach / n as f64).min(reach));
        for _ in 0..60 {
            let (p, q) = (hi - 0.618 * (hi - lo), lo + 0.618 * (hi - lo));
            if angle(p) > angle(q) { hi = q } else { lo = p }
        }
        angle(0.5 * (lo + hi))
    }

    #[test]
    fn hob_leaves_the_calculated_borders() {
        let plain = |_: &mut Common, _: &mut WheelPart| {};
        let sets = [
            set(1, 30, 20.0, 18.0, plain),
            set(1, 30, 20.0, 16.0, |c, _| c.helix_hand = Hand::Left),
            set(4, 40, 20.0, 16.0, |c, _| c.backlash = 0.1),
            // with undercut
            set(1, 8, 20.0, 14.0, plain),
            set(2, 12, 20.0, 14.0, |_, w| w.profile_shift = -0.5),
            // large lead angles, where the tips have to be lowered
            set(8, 40, 24.0, 14.0, plain),
            set(6, 30, 20.0, 14.0, |c, _| c.root_fillet_coef = 0.0),
            set(3, 25, 40.0, 20.0, |c, w| (c.pressure_angle, w.profile_shift) = (25.0, 0.6)),
        ];
        for (i, set) in sets.iter().enumerate() {
            let t = throat_of(set);
            for k in -6..=6 {
                let h = t.half * k as f64 / 6.0;
                let (border, root, tip) = (Border::new(t, h), t.root(h), t.tip(h));
                for j in 0..=8 {
                    let r = root + 1e-4 + (tip - root - 1e-4) * j as f64 / 8.0;
                    let error = r * (border.angle(r) - brute_force(t, h, r));
                    assert!(error.abs() < 1e-6 * t.m, "set {i}, h {h:.3}, r {r:.3}: {error:.2e}");
                }
            }
        }
    }

    #[test]
    fn random_wheels_agree_with_brute_force() {
        let mut seed = 2024u64;
        let mut next = || {
            seed ^= seed << 13;
            seed ^= seed >> 7;
            seed ^= seed << 17;
            (seed >> 11) as f64 / (1u64 << 53) as f64
        };
        let mut wheels = 0;
        for _ in 0..90 {
            let mut c = Common { face_width: 3.0 + 6.0 * next(), module: 1.0, ..Default::default() };
            c.pressure_angle = if next() < 0.5 { 20.0 } else { 5.0 + 30.0 * next() };
            c.addendum_coef = if next() < 0.5 { 1.0 } else { 0.5 + 1.5 * next() };
            c.dedendum_coef = (c.addendum_coef + 0.4 * next()).max(0.6);
            c.root_fillet_coef = 0.6 * next();
            let teeth = 5 + (95.0 * next().powi(2)) as u32;
            let wheel = WheelPart { teeth, profile_shift: (2.0 * next() - 1.0).max(-0.5), ..Default::default() };
            let (s, starts) = (sys_of(&c).unwrap(), 1 + (6.0 * next().powi(2)) as u32);
            let pitch_diameter = min_diameter(&s, starts, WheelForm::Throated) * (1.0 + 2.0 * next());
            let worm = WormPart { starts, pitch_diameter, ..Default::default() };
            let Ok(set) = plan(&s, 1.0, &worm, &wheel, &mut Messages::default()) else { continue };
            wheels += 1;
            let t = throat_of(&set);
            for k in -3..=3 {
                let h = t.half * k as f64 / 3.0;
                let (border, root, tip) = (Border::new(t, h), t.root(h), t.tip(h));
                for j in 1..=8 {
                    let r = root + (tip - root) * j as f64 / 8.0;
                    let error = r * (border.angle(r) - brute_force(t, h, r));
                    assert!(error.abs() < 2e-5, "h {h:.3}, r {r:.3}: {error:.2e}, {starts} starts, {wheel:?}, {c:?}");
                }
            }
        }
        assert!(wheels > 40, "only {wheels} wheels");
    }

    #[test]
    fn hobs_that_would_cut_the_teeth_twice_get_narrower_wheels() {
        // (starts, teeth, shift, pitch diameter, width, pressure angle, addendum, dedendum)
        for (z1, z2, x, d1, width, angle, ha, hf) in [
            // the flank cuts into itself
            (3, 90, 0.0, 10.0, 8.0, 5.46, 1.696, 1.746),
            (2, 25, -0.45, 4.7, 4.9, 20.0, 1.0, 1.23),
            // the thread leans over
            (5, 18, -0.19, 5.5, 7.4, 11.6, 1.0, 1.14),
            (4, 91, -0.38, 4.9, 4.0, 14.5, 1.0, 1.06),
            (4, 15, 0.0, 4.2, 5.6, 5.2, 1.0, 1.28),
        ] {
            let of = |width: f64| {
                let mut c = Common { face_width: width, module: 1.0, root_fillet_coef: 0.1, ..Default::default() };
                (c.pressure_angle, c.addendum_coef, c.dedendum_coef) = (angle, ha, hf);
                let wheel = WheelPart { teeth: z2, profile_shift: x, ..Default::default() };
                let worm = WormPart { starts: z1, pitch_diameter: d1, ..Default::default() };
                plan(&sys_of(&c).unwrap(), 1.0, &worm, &wheel, &mut Messages::default())
            };
            let Err(e) = of(width) else { panic!("{z1}/{z2} is not refused") };
            let max: f64 = e.split("最多 ").nth(1).and_then(|e| e.split(' ').next()).unwrap_or_else(|| panic!("{e}")).parse().unwrap();
            assert!(max < width, "{e}");
            let set = of(max).unwrap();
            let t = throat_of(&set);
            for (k, j) in (0..=10).flat_map(|k| (1..=10).map(move |j| (k, j))) {
                let h = t.half * (0.2 * k as f64 - 1.0);
                let r = t.root(h) + (t.tip(h) - t.root(h)) * 0.1 * j as f64;
                let error = r * (Border::new(t, h).angle(r) - brute_force(t, h, r));
                assert!(error.abs() < 2e-5, "{z1}/{z2}, h {h:.3}, r {r:.3}: {error:.2e}");
            }
        }
    }

    /// Volume between the borders of the tooth spaces, added up from thin slices.
    fn volume(t: &Throat, teeth: u32, chamfer: [f64; 2]) -> f64 {
        let layers = Layers::new(t, chamfer);
        // many small steps near the root, where the borders are steep
        let share = |i: usize, n: usize| (i as f64 + 0.5) / n as f64;
        let area = |h: f64| {
            let Section { borders, root, tip, .. } = layers.section(h);
            let n = 60;
            let ring = |u: f64| {
                let r = root + (tip - root) * u * u;
                r * (t.step - borders[0].angle(r) - borders[1].angle(r)) * 2.0 * u * (tip - root)
            };
            0.5 * t.step * root * root + (0..n).map(|i| ring(share(i, n))).sum::<f64>() / n as f64
        };
        let slices = layers.breaks.windows(2).map(|b| {
            let n = 40;
            (0..n).map(|i| area(b[0] + (b[1] - b[0]) * share(i, n))).sum::<f64>() * (b[1] - b[0]) / n as f64
        });
        teeth as f64 * slices.sum::<f64>()
    }

    #[test]
    fn solids_fill_the_space_between_the_borders() {
        let chamfer = |left, right, size| Chamfer { left, right, size, ..Default::default() };
        let ends = [(10.0, chamfer(false, false, 1.0)), (15.0, chamfer(true, false, 0.6)), (17.0, chamfer(true, true, 1.1))];
        for (z1, hand) in [(1, Hand::Right), (2, Hand::Left), (4, Hand::Right)] {
            for (z2, shift) in [(9, 0.0), (17, 0.5), (30, 0.0), (61, -0.3)] {
                for (width, chamfer) in &ends {
                    let set = set(z1, z2, 22.0, *width, |c, w| {
                        c.helix_hand = hand;
                        (w.profile_shift, w.chamfer) = (shift, chamfer.clone());
                    });
                    let expected = volume(throat_of(&set), z2, chamfer.sizes());
                    let mut solid = crate::build::build_part(&set.parts[1], 0.002).unwrap();
                    let found = crate::mesh::mesh_solid(&mut solid).unwrap().volume();
                    let q = found / expected;
                    assert!((q - 1.0).abs() < 5e-4, "z1 {z1} z2 {z2} width {width}: {found} instead of {expected}");
                }
            }
        }
    }

    #[test]
    fn faces_follow_the_fillets_of_deeply_undercut_teeth() {
        // the fillets reach highest in the middle and leave little of the flanks there
        for (z1, z2) in [(4, 17), (1, 5)] {
            let set = set(z1, z2, 20.0, 12.0, |c, _| (c.pressure_angle, c.dedendum_coef) = (5.0, 1.2));
            let t = throat_of(&set);
            let layers = Layers::new(t, [0.0; 2]);
            let share = |h: f64| layers.shares(h).into_iter().fold(0.0, f64::max);
            assert!(share(0.0) > SHARE && share(t.half) < 0.5 && share(-t.half) < 0.5, "{z1}/{z2}: {}", share(0.0));
            assert!(layers.fixed.iter().all(Option::is_none), "{z1}/{z2}");
            // borders that run across the faces would need as many points as the fit allows
            for patch in layers.patches(0.01).iter().flatten() {
                let [u, v] = [patch.surface.ctrl.len(), patch.surface.ctrl[0].len()];
                assert!(u < 60 && v < 90, "{z1}/{z2}: {u} x {v} points");
            }
            let expected = volume(t, z2, [0.0; 2]);
            let mut solid = crate::build::build_part(&set.parts[1], 0.002).unwrap();
            let q = crate::mesh::mesh_solid(&mut solid).unwrap().volume() / expected;
            assert!((q - 1.0).abs() < 1e-3, "{z1}/{z2}: {q}");
        }
        // high up to the end faces: there the division stays at a share of the height
        let wide = set(1, 30, 20.0, 21.0, |_, _| {});
        let layers = Layers::new(throat_of(&wide), [0.0; 2]);
        assert!(layers.fixed.iter().all(Option::is_some), "{:?}", layers.fixed);
    }

    #[test]
    fn contact_ratio_agrees_with_a_rack_for_many_teeth() {
        // a wheel with very many teeth and a worm of a large diameter are both like racks: the
        // straight flanks touch along the whole common tooth height
        let set = set(1, 1_000_000, 2.0e5, 16.0, |_, w| w.form = WheelForm::Cylindrical);
        let expected = 2.0 / (20f64.to_radians().sin() * 20f64.to_radians().cos() * PI);
        assert!((set.mesh.transverse_contact_ratio - expected).abs() < 1e-3, "{}", set.mesh.transverse_contact_ratio);
    }

    #[test]
    fn faces_are_made_for_each_tolerance() {
        let new = || set(1, 30, 20.0, 14.0, |_, _| {});
        let points = |set: &Set, tol: f64| -> Vec<V3> {
            crate::build::build_part(&set.parts[1], tol).unwrap().edges.into_iter().flat_map(|e| e.poly).collect()
        };
        // the faces of the first tolerance are kept
        let kept = new();
        for tol in [0.05, 0.002, 0.05] {
            let (a, b) = (points(&kept, tol), points(&new(), tol));
            assert!(a.len() == b.len() && a.iter().zip(&b).all(|(p, q)| p.dist(*q) == 0.0), "{tol}");
        }
        assert!(points(&kept, 0.002).len() > 2 * points(&kept, 0.05).len());
    }

    #[test]
    fn tips_are_never_pointed() {
        // few teeth on a wide wheel are thinnest at the edge of the throat
        for (z1, z2, d1, width, x) in [(6, 5, 0.0, 19.5, -0.09), (1, 5, 0.0, 19.2, 0.0), (1, 8, 28.7, 25.6, 0.0), (3, 8, 0.0, 20.1, 0.0), (1, 40, 20.0, 21.0, 0.0)] {
            let set = set(z1, z2, d1, width, |_, wheel| wheel.profile_shift = x);
            let t = throat_of(&set);
            let edge = t.edge();
            assert!(edge > 0.3 * t.half && edge < t.half, "{z2} teeth: edge at {edge}");
            for h in (0..=400).map(|i| t.half * i as f64 / 400.0).chain([edge]) {
                let r = t.tip(h);
                let land = r * (t.step - Border::new(t, -h).angle(r) - Border::new(t, h).angle(r));
                assert!(land > 0.04 * t.m, "{z2} teeth: {land} at {h}");
            }
        }
    }

    #[test]
    fn zeros() {
        assert!((zero(|x| x * x - 2.0, 0.0, 5.0, 1.0) - 2f64.sqrt()).abs() < 1e-12);
        // from the other side, with a pole at the end
        assert!((zero(|x| if x <= 0.5 { f64::INFINITY } else { 1.0 / (x - 0.5) - 4.0 }, 3.0, 0.5, 1.0) - 0.75).abs() < 1e-12);
        assert_eq!(zero(|x| x, 0.0, 1.0, 1.0), 0.0);
    }
}
