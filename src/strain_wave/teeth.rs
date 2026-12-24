//! The teeth of a strain wave gear. Those of the flexspline are given. Those of the circular spline are
//! what the bent flexspline leaves of it: a tooth of the flexspline goes in and out of its space while
//! the wave generator turns by half a turn, and the space is the envelope of all its positions.

use crate::bspline::BSpline;
use crate::calc::GearGeom;
use crate::geom::*;
use crate::oval::Oval;
use crate::params::WaveForm;
use crate::profile::{ExternalFlank, Profile, Seg2};
use std::cell::RefCell;
use std::collections::HashMap;
use std::f64::consts::{FRAC_PI_2, PI};

/// Accuracy of the flanks in modules.
const FIT: f64 = 1e-5;

/// Smallest width of tips and of roots in modules.
const LAND: f64 = 0.05;

/// Fillets below this radius [modules] are left out.
const NO_FILLET: f64 = 0.02;

/// Flanks that are closer than this [modules] touch each other.
const TOUCHING: f64 = 0.002;

/// Accuracy [mm] of curves at the radius `r`. Those of kilometers have fewer digits left.
fn fit_tol(module: f64, r: f64) -> f64 {
    (FIT * module).max(1e-6).max(1e-12 * r)
}

// ---------------------------------------------------------------------------
// flexspline

/// Teeth of a flexspline in its round shape.
#[derive(Clone, Debug)]
pub struct FlexTeeth {
    pub z: u32,
    pub module: f64,
    /// Radii of the roots, of the pitch circle and of the tips.
    pub root: f64,
    pub pitch: f64,
    pub tip: f64,
    /// Radius of the root fillets, 0 if there are none.
    pub fillet: f64,
    /// By how much each flank is set back for the backlash [mm].
    pub play: f64,
    shape: Shape,
    /// Upper flank of the tooth on the X axis, from the root to the tip.
    pub flank: Vec<BSpline>,
}

#[derive(Clone, Debug)]
enum Shape {
    S(Wave),
    /// The involute flank, the half angles of a tooth at some radii of its fillet, and the pressure angle.
    Involute(Box<ExternalFlank>, Vec<(f64, f64)>, f64),
}

/// What bends a flexspline.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Wave {
    /// An elliptical cam, around which it lies.
    Cam,
    /// Two rollers, which push it outwards only at the ends of the long axis.
    Rollers,
}

/// Half of the way that a tooth makes in its space, at half the size and in modules. If both gears were flat, flexsplines
/// with teeth of this shape would touch the other gear all the way. `turn` is twice the angle from the long axis to the
/// tooth; it runs from 0 at the pitch circle to pi where the tooth would be pointed.
impl Wave {
    /// For two rollers: how far the ring stands out at an angle from the long axis, 1 at its end, and the integral of that.
    fn stands_out(angle: f64) -> (f64, f64) {
        let left = FRAC_PI_2 - angle;
        let (sin, cos) = angle.sin_cos();
        ((left * cos + sin - 4.0 / PI) / BENDING, (left * sin + 2.0 * (1.0 - cos) - 4.0 / PI * angle) / BENDING)
    }

    /// Greatest height above the pitch circle that a tooth can have.
    fn highest(self) -> f64 {
        match self {
            Wave::Cam => 1.0,
            Wave::Rollers => 0.5 * (1.0 - Wave::stands_out(FRAC_PI_2).0),
        }
    }

    /// Where a tooth has the height `h` above the pitch circle.
    fn turn(self, h: f64) -> f64 {
        let share = (h / self.highest()).clamp(0.0, 1.0);
        let turn = (1.0 - 2.0 * share).acos();
        if self == Wave::Cam || share == 0.0 || share == 1.0 {
            return turn;
        }
        let mut angle = 0.5 * turn;
        for _ in 0..12 {
            let step = (Wave::stands_out(angle).0 - 1.0 + 2.0 * h) * BENDING / ((FRAC_PI_2 - angle) * angle.sin());
            // both ends are flat, so a step from there could lead far away
            angle = (angle + step.clamp(-0.5 * angle, 0.5 * (FRAC_PI_2 - angle))).clamp(1e-12, FRAC_PI_2);
            if step.abs() < 1e-15 {
                break;
            }
        }
        2.0 * angle
    }

    /// Half of the thickness of the tooth there.
    fn half(self, turn: f64) -> f64 {
        match self {
            Wave::Cam => 0.25 * (PI - turn + turn.sin()),
            Wave::Rollers => 0.5 * (FRAC_PI_2 - 0.5 * turn + Wave::stands_out(0.5 * turn).1),
        }
    }

    /// Angle between the flank and the height there.
    fn slope(self, turn: f64) -> f64 {
        match self {
            Wave::Cam => (0.5 * (0.5 * turn).tan()).atan(),
            Wave::Rollers => {
                let angle = 0.5 * turn;
                ((1.0 - Wave::stands_out(angle).0) * BENDING).atan2((FRAC_PI_2 - angle) * angle.sin())
            }
        }
    }
}

/// By how much two forces push a ring outwards where they act, in a unit that suits the formulas above.
const BENDING: f64 = FRAC_PI_2 - 4.0 / PI;

impl FlexTeeth {
    /// `wave`: what will bend it; `g`: the flexspline as a gear.
    pub fn new(form: WaveForm, wave: Wave, g: &GearGeom) -> Result<FlexTeeth, String> {
        let m = g.mn;
        let mut teeth = FlexTeeth {
            z: g.z,
            module: m,
            root: g.rf,
            pitch: g.r,
            tip: g.ra,
            fillet: g.rho_coef * m,
            play: 0.5 * g.thinning,
            shape: Shape::S(wave),
            flank: Vec::new(),
        };
        if form == WaveForm::Involute {
            let flank = ExternalFlank::new(g)?;
            let n = 100;
            let fillet = (0..=n).map(|i| flank.fillet(i as f64 / n as f64)).map(|p| (p.xy_norm(), p.angle())).collect();
            teeth.tip = flank.tip;
            teeth.fillet = flank.rounding();
            teeth.flank = flank.fitted(fit_tol(m, g.r));
            teeth.shape = Shape::Involute(Box::new(flank), fillet, g.alpha_t);
            return Ok(teeth);
        }

        // ---- the fillet has to fit between two teeth and below the pitch circle
        let wanted = std::mem::take(&mut teeth.fillet);
        let base = teeth.angle(g.r);
        let free = (PI / g.z as f64 - base - 0.5 * LAND * m / g.rf).sin();
        let room = (g.rf * free / (1.0 - free)).min(0.45 * (g.r * g.r - g.rf * g.rf) / g.rf);
        teeth.fillet = wanted.min(room);
        if teeth.fillet < NO_FILLET * m {
            teeth.fillet = 0.0;
        }
        let tol = fit_tol(m, g.r);
        let at = |r: f64, angle: f64| v2(r * angle.cos(), r * angle.sin());
        let start = teeth.straight();
        if teeth.fillet > 0.0 {
            let (rho, center) = (teeth.fillet, teeth.center());
            let c = at(center, base + (rho / center).asin());
            // from the root circle to the straight part, which is as far away from the center
            let (from, to) = (c.angle() + PI, base + 1.5 * PI);
            teeth.flank.push(BSpline::fit_fn(|t| c + v2(rho, 0.0).rot_z(from + (to - from) * t), tol));
        }
        teeth.flank.push(BSpline::fit_fn(|t| at(start + (g.r - start) * t, base), tol));
        teeth.flank.push(BSpline::fit_fn(|t| at(g.r + (g.ra - g.r) * t, teeth.angle(g.r + (g.ra - g.r) * t)), tol));
        for i in 1..teeth.flank.len() {
            teeth.flank[i].ctrl[0] = teeth.flank[i - 1].end();
        }
        if teeth.angle(g.ra) * g.ra < 0.5 * LAND * m {
            return Err("齒頂變尖了，請減小齒冠係數或背隙 (the teeth are pointed; reduce profile.addendum or the backlash)".into());
        }
        Ok(teeth)
    }

    /// Radius at which the centers of the root fillets lie.
    fn center(&self) -> f64 {
        self.root + self.fillet
    }

    /// Radius at which the straight part of an S-shaped flank begins.
    fn straight(&self) -> f64 {
        (self.root * (self.root + 2.0 * self.fillet)).sqrt()
    }

    /// Half of the angle that a tooth takes up at the radius `r`. Beyond the tips it goes on as if the
    /// teeth were higher.
    pub fn angle(&self, r: f64) -> f64 {
        let m = self.module;
        match &self.shape {
            Shape::S(wave) => {
                let angle = (m * wave.half(wave.turn((r - self.pitch) / m)) - self.play) / self.pitch;
                if r >= self.straight() {
                    return angle;
                }
                let (rho, center) = (self.fillet, self.center());
                // half of the angle between the directions to the center and to the point of the fillet
                let half = ((rho * rho - (center - r) * (center - r)).max(0.0) / (4.0 * r * center)).sqrt().asin();
                angle + (rho / center).asin() - 2.0 * half
            }
            Shape::Involute(flank, ..) if r >= flank.form => flank.half_angle(r),
            Shape::Involute(_, fillet, _) => {
                let i = fillet.partition_point(|p| p.0 < r).clamp(1, fillet.len() - 1);
                let ((r0, a0), (r1, a1)) = (fillet[i - 1], fillet[i]);
                a0 + (a1 - a0) * ((r - r0) / (r1 - r0)).clamp(0.0, 1.0)
            }
        }
    }

    /// How far beyond the tips [mm] [`FlexTeeth::angle`] still makes sense.
    fn beyond(&self) -> f64 {
        match self.shape {
            Shape::S(wave) => (0.1 * self.module).min(0.5 * (self.pitch + wave.highest() * self.module - self.tip)),
            Shape::Involute(..) => 0.1 * self.module,
        }
    }

    /// Angle between the flank and the radius at the pitch circle, for an S-shaped flank at half of the height above it.
    pub fn pressure_angle(&self) -> f64 {
        match &self.shape {
            Shape::S(wave) => wave.slope(wave.turn(0.5 * (self.tip - self.pitch) / self.module)),
            Shape::Involute(_, _, angle) => *angle,
        }
    }

    /// Outline of `count` teeth of the bent flexspline from the number `first` on, counter-clockwise. The tooth 0 lies on
    /// the long axis.
    pub fn bent(&self, oval: &Oval, first: i64, count: u32) -> Profile {
        let pitch = 2.0 * PI / self.z as f64;
        let tol = fit_tol(self.module, self.pitch);
        let ([near, far], pieces) = ([self.flank[0].start(), self.flank[self.flank.len() - 1].end()].map(V3::angle), self.flank.len());
        let per_tooth = 2 * pieces + 2;
        let mut segs: Vec<BSpline> = Vec::with_capacity(per_tooth * count as usize);
        for k in 0..count as i64 {
            let at = (first + k) as f64 * pitch;
            let arc = |r: f64, a: f64, b: f64| BSpline::fit_fn(|t| oval.at(r, at + a + (b - a) * t), tol);
            segs.extend(self.flank.iter().map(|c| BSpline::fit_fn(|t| oval.bend(c.eval(t).mirror_y().rot_z(at)), tol)));
            segs.push(arc(self.tip, -far, far));
            segs.extend(self.flank.iter().rev().map(|c| BSpline::fit_fn(|t| oval.bend(c.eval(1.0 - t).rot_z(at)), tol)));
            segs.push(arc(self.root, near, pitch - near));
        }
        let n = segs.len();
        for i in 0..n {
            // each one starts exactly where the one before ends; also the first one if the outline is closed
            if i > 0 || count == self.z {
                segs[i].ctrl[0] = segs[(i + n - 1) % n].end();
            }
        }
        Profile {
            verts: segs.iter().map(BSpline::start).collect(),
            segs: segs.into_iter().map(Seg2::Curve).collect(),
            tip_radius: self.tip,
            teeth: count,
        }
    }
}

impl FlexTeeth {
    /// Points along the outline of `count` teeth from the number `first` on, counter-clockwise, for drawings. The tooth 0
    /// lies on the X axis. `tol`: chord tolerance.
    pub fn line(&self, oval: Option<&Oval>, first: i64, count: u32, tol: f64) -> Vec<V3> {
        let mut flank = vec![self.flank[0].start()];
        for c in &self.flank {
            flank.extend(c.sample_params(tol, 2)[1..].iter().map(|t| c.eval(*t)));
        }
        let mut tooth: Vec<V3> = flank.iter().map(|p| p.mirror_y()).collect();
        tooth.push(v2(self.tip, 0.0));
        tooth.extend(flank.iter().rev());
        let pitch = 2.0 * PI / self.z as f64;
        let place = |p: V3| oval.map_or(p, |o| o.bend(p));
        (0..count as i64).flat_map(|k| tooth.iter().map(move |p| place(p.rot_z((first + k) as f64 * pitch)))).collect()
    }
}

// ---------------------------------------------------------------------------
// motion

/// Way of a tooth of the bent flexspline through its space in the circular spline, seen from there. The space lies on the X
/// axis. The phase is the angle in the round flexspline from the long axis to the tooth.
pub struct Motion<'a> {
    teeth: &'a FlexTeeth,
    oval: &'a Oval,
    /// Angle of a tooth at its tip.
    tip_angle: f64,
    /// So far from the long axis [rad] higher teeth would only touch the bottom of the space.
    deep: f64,
}

/// Where a tooth is widest at a radius of the circular spline.
#[derive(Clone, Copy, Debug)]
struct Touch {
    angle: f64,
    phase: f64,
    /// The teeth would have to be higher to touch there.
    cut: bool,
}

impl<'a> Motion<'a> {
    pub fn new(teeth: &'a FlexTeeth, oval: &'a Oval) -> Motion<'a> {
        let mut motion = Motion { teeth, oval, tip_angle: teeth.angle(teeth.tip), deep: 0.0 };
        motion.deep = motion.reach(oval.at(teeth.tip, 0.0).xy_norm() - teeth.beyond());
        motion
    }

    /// Point of the upper flank with the radius `r` in the round shape.
    pub fn at(&self, r: f64, phase: f64) -> V3 {
        let z = self.teeth.z as f64;
        self.oval.at(r, phase + self.teeth.angle(r)).rot_z(-phase * z / (z + 2.0))
    }

    /// Corner between the upper flank and the tip, when it is at the angle `angle` of the round shape.
    fn corner(&self, angle: f64) -> V3 {
        self.at(self.teeth.tip, angle - self.tip_angle)
    }

    /// Polar angle at which the upper flank crosses the circle with the radius `to`.
    fn crossing(&self, to: f64, phase: f64) -> f64 {
        let (pitch, close) = (self.teeth.pitch, 1e-14 * to);
        // the points of a tooth move almost radially
        let mut r = to - (self.oval.at(pitch, phase).xy_norm() - pitch);
        let mut last: Option<(f64, f64)> = None;
        for _ in 0..20 {
            let p = self.at(r, phase);
            let miss = p.xy_norm() - to;
            let slope = last.map_or(1.0, |(r0, miss0)| if r == r0 { 1.0 } else { (miss - miss0) / (r - r0) });
            if miss.abs() <= close || !(slope.abs() > 1e-3) {
                return p.angle();
            }
            last = Some((r, miss));
            r -= miss / slope;
        }
        self.at(r, phase).angle()
    }

    /// Largest angle from the long axis at which the corner of a tooth still reaches the radius `to`.
    fn reach(&self, to: f64) -> f64 {
        let (mut lo, mut hi) = (0.0, FRAC_PI_2);
        for _ in 0..44 {
            let middle = 0.5 * (lo + hi);
            if self.oval.at(self.teeth.tip, middle).xy_norm() >= to { lo = middle } else { hi = middle }
        }
        lo
    }

    /// Largest polar angle at which the upper flank ever crosses the circle with the radius `to`.
    fn touch(&self, to: f64) -> Touch {
        let reach = self.reach(to);
        // at the ends of this range either the corner of the tooth touches or that of a higher tooth
        let limit = reach.max(self.deep);
        let f = |angle: f64| self.crossing(to, angle - self.tip_angle);
        const N: usize = 40;
        let at = |i: usize| limit * (2.0 * i as f64 / N as f64 - 1.0);
        let values: Vec<f64> = (0..=N).map(|i| f(at(i))).collect();
        let best = values.iter().copied().fold(f64::MIN, f64::max);
        let mut touch = Touch { angle: f64::MIN, phase: 0.0, cut: false };
        for i in 0..=N {
            let v = values[i];
            let lower = |j: Option<&f64>| j.is_none_or(|w| *w <= v);
            if v < best - 0.02 * self.teeth.module / to || !lower(i.checked_sub(1).map(|j| &values[j])) || !lower(values.get(i + 1)) {
                continue;
            }
            if i == 0 || i == N {
                let inside = f(at(i) * (1.0 - 1e-4));
                if inside <= v {
                    if v > touch.angle {
                        touch = Touch { angle: v, phase: at(i) - self.tip_angle, cut: reach < self.deep };
                    }
                    continue;
                }
            }
            let (value, angle) = highest(&f, at(i.saturating_sub(1)), at((i + 1).min(N)));
            if value > touch.angle {
                touch = Touch { angle: value, phase: angle - self.tip_angle, cut: false };
            }
        }
        touch
    }
}

/// Highest value of `f` between `a` and `b`, and where it is.
fn highest(f: &impl Fn(f64) -> f64, a: f64, b: f64) -> (f64, f64) {
    // golden section, until a parabola fits
    const G: f64 = 0.618_033_988_749_895;
    let (mut a, mut b) = (a, b);
    let [mut x0, mut x1] = [b - G * (b - a), a + G * (b - a)];
    let [mut f0, mut f1] = [f(x0), f(x1)];
    for _ in 0..12 {
        if f0 > f1 {
            (b, x1, f1) = (x1, x0, f0);
            x0 = b - G * (b - a);
            f0 = f(x0);
        } else {
            (a, x0, f0) = (x0, x1, f1);
            x1 = a + G * (b - a);
            f1 = f(x1);
        }
    }
    let (x, h) = (0.5 * (a + b), 0.5 * (b - a));
    let [l, m, r] = [f(a), f(x), f(b)];
    let bend = l - 2.0 * m + r;
    let best = if bend < 0.0 { x + (0.5 * h * (l - r) / bend).clamp(-h, h) } else { x };
    [best, x, a, b, x0, x1].map(|x| (f(x), x)).into_iter().fold((f64::MIN, 0.0), |p, q| if q.0 > p.0 { q } else { p })
}

// ---------------------------------------------------------------------------
// circular spline

/// Teeth of a circular spline.
#[derive(Clone, Debug)]
pub struct CircularTeeth {
    /// Upper flank of the tooth space on the X axis, from the tips to the roots.
    pub flank: Vec<BSpline>,
    /// Radii of the tips and of the roots.
    pub tip: f64,
    pub root: f64,
    /// Radius of the root fillets, 0 if there are none.
    pub fillet: f64,
    /// Share of all teeth that touch at the same time with the flanks that carry the load.
    pub contact: f64,
}

impl CircularTeeth {
    /// `tip`: radius of the tips; `clearance`: space between the tips of the flexspline and the roots.
    pub fn new(teeth: &FlexTeeth, oval: &Oval, tip: f64, clearance: f64) -> Result<CircularTeeth, String> {
        let m = teeth.module;
        let motion = Motion::new(teeth, oval);
        // the farthest point of the tips
        let far = oval.at(teeth.tip, 0.0).xy_norm();
        let root = far + clearance;
        let known: RefCell<HashMap<u64, Touch>> = RefCell::default();
        let touch = |to: f64| {
            if let Some(t) = known.borrow().get(&to.to_bits()) {
                return *t;
            }
            let t = motion.touch(to);
            known.borrow_mut().insert(to.to_bits(), t);
            t
        };
        const N: usize = 64;
        let radii: Vec<f64> = (0..=N).map(|i| if i == N { far } else { tip + (far - tip) * i as f64 / N as f64 }).collect();
        let touches: Vec<Touch> = radii.iter().map(|r| touch(*r)).collect();

        // ---- the flank ends where only higher teeth would touch it
        let mut last = N;
        while last > 1 && touches[last].cut {
            last -= 1;
        }
        let mut end = radii[last];
        if last < N {
            let mut beyond = radii[last + 1];
            for _ in 0..20 {
                let middle = 0.5 * (end + beyond);
                if touch(middle).cut { beyond = middle } else { end = middle }
            }
        }

        // ---- where the phase jumps, two parts of the way meet at a corner
        let close = (1e-9 * m).max(1e-15 * far);
        let mut breaks = vec![tip];
        for i in 0..last {
            let (mut lo, mut hi) = ((radii[i], touches[i].phase), (radii[i + 1].min(end), touches[i + 1].phase));
            while (hi.1 - lo.1).abs() > 0.05 && hi.0 - lo.0 > close {
                let middle = 0.5 * (lo.0 + hi.0);
                let phase = touch(middle).phase;
                if (phase - lo.1).abs() > (hi.1 - phase).abs() { hi = (middle, phase) } else { lo = (middle, phase) }
            }
            if (hi.1 - lo.1).abs() > 0.05 && hi.0 - tip > 0.01 * m && end - hi.0 > 0.01 * m {
                breaks.push(0.5 * (lo.0 + hi.0));
            }
        }
        breaks.push(end);

        let tol = fit_tol(m, far);
        let mut flank: Vec<BSpline> = (breaks.windows(2))
            .map(|w| {
                BSpline::fit_fn(
                    |t| {
                        let r = w[0] + (w[1] - w[0]) * t;
                        v2(r, 0.0).rot_z(touch(r).angle)
                    },
                    tol,
                )
            })
            .collect();
        for i in 1..flank.len() {
            flank[i].ctrl[0] = flank[i - 1].end();
        }

        // ---- root
        let steps = 60;
        let limit = motion.reach(end);
        let corners: Vec<V3> = if end < far {
            (0..=steps).map(|i| motion.corner(limit * (2.0 * i as f64 / steps as f64 - 1.0))).collect()
        } else {
            Vec::new()
        };
        let (line, rounding) = root_of(&flank[flank.len() - 1], root, &corners, m);
        flank.extend(line);
        let fillet = rounding.as_ref().map_or(0.0, |r| r.rho);
        flank.extend(rounding.map(|r| r.curve(tol)));

        // ---- share of the teeth that touch
        let line: Vec<(f64, f64)> =
            flank.iter().flat_map(|c| (0..=N).map(|i| c.eval(i as f64 / N as f64))).map(|p| (p.xy_norm(), p.angle())).collect();
        let gap = |p: V3| {
            let r = p.xy_norm();
            let i = line.partition_point(|q| q.0 < r);
            (i > 0 && i < line.len()).then(|| {
                let [a, b] = [line[i - 1], line[i]];
                (a.1 + (b.1 - a.1) * (r - a.0) / (b.0 - a.0) - p.angle()) * r
            })
        };
        const PHASES: usize = 180;
        // the part of a tooth that gets into its space
        let low = (tip - oval.lift()).max(teeth.root);
        let heights: Vec<f64> = (0..=48).map(|i| low + (teeth.tip - low) * i as f64 / 48.0).collect();
        let touching = |i: &usize| {
            let phase = PI * ((*i as f64 + 0.5) / PHASES as f64 - 0.5);
            heights.iter().filter_map(|r| gap(motion.at(*r, phase))).any(|g| g < TOUCHING * m)
        };
        let contact = (0..PHASES).filter(touching).count() as f64 / PHASES as f64;

        // ---- backlash: the flexspline has the other half of it
        let turn = 2.0 * teeth.play / (teeth.pitch + m);
        let flank: Vec<BSpline> = flank.into_iter().map(|c| c.map(|p| p.rot_z(turn))).collect();
        let land = (PI / (teeth.z + 2) as f64 - flank[0].start().angle()) * tip;
        if land < 0.5 * LAND * m {
            return Err(
                "剛輪的齒頂變尖了，請加大變形係數，或減小齒冠係數、背隙 (the teeth of the circular spline are pointed; use a \
                 larger profile.deflection, a smaller profile.addendum or less backlash)"
                    .into(),
            );
        }
        Ok(CircularTeeth { flank, tip, root, fillet, contact })
    }
}

/// Rounding between a flank and the root circle.
struct Rounding {
    rho: f64,
    center: V3,
    /// Point of the flank, and point of the root circle.
    ends: [V3; 2],
}

impl Rounding {
    fn curve(&self, tol: f64) -> BSpline {
        let [a, b] = self.ends.map(|p| p - self.center);
        let sweep = (b.angle() - a.angle() + PI).rem_euclid(2.0 * PI) - PI;
        let mut c = BSpline::fit_fn(|t| self.center + a.rot_z(sweep * t), tol);
        (c.ctrl[0], *c.ctrl.last_mut().unwrap()) = (self.ends[0], self.ends[1]);
        c
    }
}

/// What leads from the end of a flank to the root circle with the radius `root`: a straight piece, if necessary, and a
/// rounding. `corners`: points on the way of the teeth beyond the end of the flank.
fn root_of(flank: &BSpline, root: f64, corners: &[V3], m: f64) -> (Option<BSpline>, Option<Rounding>) {
    let from = flank.end();
    let mut along = (from - flank.ctrl[flank.ctrl.len() - 2]).normalized();
    for p in corners {
        let way = *p - from;
        if way.xy_norm() > 1e-6 * m && way.dot(from) > 0.0 && along.cross(way).z > 0.0 {
            along = way.normalized();
        }
    }
    let on_root = |angle: f64| v2(root, 0.0).rot_z(angle);
    // where the straight piece would meet the root circle
    let length = |along: V3| {
        let b = from.dot(along);
        -b + (b * b + root * root - from.dot(from)).sqrt()
    };
    // half of the width that has to be left at the bottom
    let least = 0.5 * LAND * m / root;
    if (from + along * length(along)).angle() < least {
        along = (on_root((0.4 * from.angle()).max(least)) - from).normalized();
    }
    let longest = length(along);
    let into = v2(along.y, -along.x);
    let rounding = |t: f64| {
        let start = from + along * t;
        let rho = (root * root - start.dot(start)) / (2.0 * (start.dot(into) + root));
        let center = start + into * rho;
        let free = corners.iter().all(|p| {
            (*p - start).dot(along) <= 0.0 || p.angle() <= center.angle() || p.dist(center) <= rho + 1e-5 * m
        });
        (free && center.angle() >= least).then(|| Rounding { rho, center, ends: [start, center * (root / center.xy_norm())] })
    };
    let straight = |t: f64| (t > 1e-3 * m).then(|| BSpline::interpolate(&[from, from + along * t], &[0.0, 1.0], 1));
    if let Some(r) = rounding(0.0) {
        return (None, Some(r));
    }
    let (mut lo, mut hi) = (0.0, longest);
    for _ in 0..40 {
        let middle = 0.5 * (lo + hi);
        if rounding(middle).is_some() { hi = middle } else { lo = middle }
    }
    match rounding(hi).filter(|r| r.rho >= NO_FILLET * m) {
        Some(mut r) => {
            let line = straight(hi);
            if line.is_none() {
                r.ends[0] = from;
            }
            (line, Some(r))
        }
        None => (straight(longest), None),
    }
}
