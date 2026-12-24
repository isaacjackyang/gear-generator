//! 2D transverse tooth profiles.
//!
//! External gears are generated exactly as a rack cutter would cut them
//! (envelope of the basic rack incl. its tip radius), so the root fillet is the
//! true trochoid and undercut of small pinions is reproduced.  The working
//! flanks are exact involutes.  Internal gears use involute flanks with a
//! circular root fillet.

use crate::bevel;
use crate::bspline::BSpline;
use crate::calc::{GearGeom, Messages};
use crate::geom::*;
use crate::params::{limits, ChamferEdges};
use crate::turned::down;
use crate::worm;
use std::f64::consts::PI;

#[derive(Clone, Debug)]
pub enum Seg2 {
    /// Arc centered on the origin from angle a0 to a1 (a1 > a0: counter-clockwise).
    Arc { r: f64, a0: f64, a1: f64 },
    Curve(BSpline),
}

impl Seg2 {
    pub fn reversed(&self) -> Seg2 {
        match self {
            Seg2::Arc { r, a0, a1 } => Seg2::Arc { r: *r, a0: *a1, a1: *a0 },
            Seg2::Curve(c) => Seg2::Curve(c.reversed()),
        }
    }

    /// The segment turned about the axis.
    fn turned(&self, angle: f64) -> Seg2 {
        match self {
            Seg2::Arc { r, a0, a1 } => Seg2::Arc { r: *r, a0: a0 + angle, a1: a1 + angle },
            Seg2::Curve(c) => Seg2::Curve(c.map(|p| p.rot_z(angle))),
        }
    }

    /// Point at the parameter `t` from 0 to 1.
    pub fn at(&self, t: f64) -> V3 {
        match self {
            Seg2::Arc { r, a0, a1 } => {
                let a = a0 + (a1 - a0) * t;
                v2(r * a.cos(), r * a.sin())
            }
            Seg2::Curve(c) => c.eval(t),
        }
    }

    /// Parameters at which chords stay within `tol` of the curve.
    pub fn params(&self, tol: f64) -> Vec<f64> {
        match self {
            Seg2::Arc { r, a0, a1 } => steps(arc_segments(*r, a1 - a0, tol, 6f64.to_radians())),
            Seg2::Curve(c) => c.sample_params(tol, 6),
        }
    }

    /// The segment as a B-spline over 0 to 1 with exact ends.
    pub fn curve(&self, start: V3, end: V3) -> BSpline {
        let mut c = match self {
            Seg2::Arc { .. } => BSpline::fit_fn(|t| self.at(t), 2e-8),
            Seg2::Curve(c) => return c.clone(),
        };
        c.ctrl[0] = start;
        *c.ctrl.last_mut().unwrap() = end;
        c
    }

    /// Sample points from `start` to `end` (both exact) within chord tolerance `tol`.
    pub fn sample(&self, start: V3, end: V3, tol: f64) -> Vec<V3> {
        let mut pts: Vec<V3> = self.params(tol).into_iter().map(|t| self.at(t)).collect();
        let n = pts.len() - 1;
        pts[0] = start;
        pts[n] = end;
        pts
    }
}

/// 0 to 1 in `n` equal steps.
pub fn steps(n: usize) -> Vec<f64> {
    (0..=n).map(|i| i as f64 / n as f64).collect()
}

/// Closed profile; segment i runs from verts[i] to verts[(i+1) % n].
/// "Material left": walking along the profile, material is on the left
/// (counter-clockwise for an external gear, clockwise for the bore of a ring gear).
#[derive(Clone, Debug)]
pub struct Profile {
    pub segs: Vec<Seg2>,
    pub verts: Vec<V3>,
    pub tip_radius: f64,
    /// Number of teeth, see [`profile`].
    pub teeth: u32,
}

impl Profile {
    /// True if segment `k` is the arc on the tip of a tooth.
    pub fn is_tip(&self, k: usize) -> bool {
        matches!(self.segs[k], Seg2::Arc { r, .. } if r == self.tip_radius)
    }

    pub fn reversed(&self) -> Profile {
        let n = self.segs.len();
        Profile {
            segs: self.segs.iter().rev().map(|s| s.reversed()).collect(),
            verts: (0..n).map(|i| self.verts[(n - i) % n]).collect(),
            tip_radius: self.tip_radius,
            teeth: self.teeth,
        }
    }

    /// Closed polyline (first point not repeated).
    pub fn polyline(&self, tol: f64) -> Vec<V3> {
        let n = self.segs.len();
        let mut out = Vec::new();
        for i in 0..n {
            let s = self.segs[i].sample(self.verts[i], self.verts[(i + 1) % n], tol);
            out.extend_from_slice(&s[..s.len() - 1]);
        }
        out
    }
}

fn fit_tol(g: &GearGeom) -> f64 {
    (g.mn * 1e-5).max(1e-6)
}

/// Roll angle of the involute of the base circle `rb` at radius `r`.
fn roll_angle(r: f64, rb: f64) -> f64 {
    ((r / rb).powi(2) - 1.0).max(0.0).sqrt()
}

/// Involute point at the roll angle `e`. `start` is the direction of the involute's origin.
fn involute(rb: f64, start: f64, e: f64) -> V3 {
    v2(rb * (e.cos() + e * e.sin()), -rb * (e.sin() - e * e.cos())).rot_z(start)
}

/// Tooth of the rack cutter in the normal section. Its counterpart, the tooth space of a rack,
/// has the same shape.
#[derive(Clone, Debug)]
pub struct CutterTooth {
    /// Half width on the pitch line.
    pub half: f64,
    /// Radius of the rounding at the tip.
    pub rho: f64,
    /// Center of the rounding: distances from the pitch line and from the middle of the tooth.
    pub depth: f64,
    pub offset: f64,
    /// The requested radius was too large.
    pub reduced: bool,
}

/// Why teeth are impossible whose tool would have no width at its tips. `max`: dedendum in modules at which
/// that happens.
pub(crate) fn too_deep(max: f64) -> String {
    let max = down(max - 1e-6);
    if max < *limits::DEDENDUM.start() {
        return "這個壓力角與轉位下，刀具齒頂沒有寬度 (no width left at the tips of the tool; use another profile_shift or pressure_angle)".into();
    }
    format!(
        "齒根係數過大，刀具齒頂寬度不足，這個壓力角下最多 {max} \
         (dedendum too large: dedendum_coef at most {max} at this pressure angle)"
    )
}

/// Why teeth are impossible whose fillets meet.
pub(crate) fn cut_through() -> String {
    "根切太深，齒會從根部斷開：請增加齒數、調整轉位，或減小齒根係數 (the undercut cuts through the teeth: use more teeth, another \
     profile_shift or a smaller dedendum_coef)"
        .into()
}

impl CutterTooth {
    pub fn new(g: &GearGeom) -> Result<Self, String> {
        let (mn, an) = (g.mn, g.alpha_n);
        let hf = g.hf_coef * mn;
        let half = PI * mn / 4.0 + g.thinning * g.beta.cos() / 2.0;
        let mut rho = g.rho_coef * mn;
        let k = 1.0 / an.cos() - an.tan();
        // what remains flat at the tip
        let room = half - hf * an.tan() - 0.02 * mn;
        let reduced = rho * k > room;
        if reduced {
            rho = (room / k).max(0.0);
        }
        let depth = hf - rho;
        let offset = half - depth * an.tan() - rho / an.cos();
        if offset <= 0.0 {
            return Err(too_deep(half / (mn * an.tan())));
        }
        Ok(CutterTooth { half, rho, depth, offset, reduced })
    }

    /// Tells the user if the root fillet had to be reduced.
    fn note(&self, name: &str, mn: f64, msg: &mut Messages) {
        if self.reduced {
            msg.notes.push(format!("{name}: 齒根圓角係數過大，已縮小為 {:.3} (root fillet reduced)", self.rho / mn));
        }
    }
}

/// One flank of an external tooth (upper flank of the tooth centered on +X): the fillet cut
/// by the rounded rack tip (trochoid), then the involute up to the tip.
#[derive(Clone, Debug)]
pub struct ExternalFlank {
    /// Radius where the involute starts.
    pub form: f64,
    /// Tip radius, smaller than requested if the tooth would become pointed.
    pub tip: f64,
    /// The fillet cuts into the involute.
    pub undercut: bool,
    cutter: CutterTooth,
    r: f64,
    rb: f64,
    xm: f64,
    cos_beta: f64,
    rot: f64,
    /// Half tooth angle at the base circle.
    psi_b: f64,
    /// Trochoid parameter (normal direction of the rounding) where the involute takes over.
    gam_end: f64,
    /// Radius of the root circle if the involute itself leads there: tips of the cutter that have no rounding and only
    /// reach the pitch line leave no fillet.
    corner: Option<f64>,
}

impl ExternalFlank {
    pub fn new(g: &GearGeom) -> Result<Self, String> {
        let (r, rb, mn) = (g.r, g.rb, g.mn);
        let mut f = ExternalFlank {
            form: 0.0,
            tip: g.ra,
            undercut: false,
            cutter: CutterTooth::new(g)?,
            r,
            rb,
            xm: g.x * mn,
            cos_beta: g.beta.cos(),
            rot: -PI / 2.0 + PI / g.z as f64,
            psi_b: g.base_half_angle(),
            gam_end: PI / 2.0 - g.alpha_n,
            corner: None,
        };

        // Undercut: the trochoid crosses into the involute. The samples crowd towards the end,
        // where the crossing of slightly undercut teeth lies.
        let deviation = |gam: f64| -> Option<f64> {
            let p = f.trochoid(gam);
            let rr = p.xy_norm();
            (rr > rb * (1.0 + 1e-12)).then(|| p.angle() - f.half_angle(rr))
        };
        let n = 800;
        let mut prev: Option<(f64, f64)> = None;
        let mut below = 0.0;
        let mut depth = 0.0f64;
        let mut crossing = None;
        for i in 0..n {
            let t = 1.0 - i as f64 / n as f64;
            let gam = f.gam_end * (1.0 - t * t);
            let dev = deviation(gam);
            if dev.is_none() {
                below = gam;
            } else if prev.is_none() && i > 0 {
                // slight undercut is deepest at the base circle, which lies between two samples
                let mut hi = gam;
                for _ in 0..50 {
                    let mid = 0.5 * (below + hi);
                    if deviation(mid).is_some() { hi = mid } else { below = mid }
                }
                depth = depth.max(-deviation(hi).unwrap_or(0.0) * r);
            }
            if let (Some(v), Some((pg, pv))) = (dev, prev) {
                if pv < -1e-10 && v >= 0.0 {
                    let (mut lo, mut hi) = (pg, gam);
                    for _ in 0..80 {
                        let mid = 0.5 * (lo + hi);
                        if deviation(mid).is_some_and(|v| v >= 0.0) { hi = mid } else { lo = mid }
                    }
                    crossing = Some(hi);
                    break;
                }
            }
            depth = depth.max(-dev.unwrap_or(0.0) * r);
            prev = dev.map(|v| (gam, v));
        }
        if let Some(gam) = crossing {
            f.gam_end = gam;
            // standard gears with 15 or 16 teeth lose about 1e-4 modules, which does not matter
            f.undercut = depth > 3e-4 * mn;
        }
        f.form = f.trochoid(f.gam_end).xy_norm().max(rb);
        let root = f.trochoid(0.0);
        f.corner = Some(root.xy_norm()).filter(|r| *r >= rb && root.dist(f.trochoid(f.gam_end)) < 1e-3 * mn);

        // pointed teeth: keep a small tip land, also across the threads of a worm
        let land = |rr: f64| 2.0 * rr * f.half_angle(rr);
        let min_land = 0.05 * mn * (0.5 / f.cos_beta).max(1.0);
        if land(g.ra) < min_land * (1.0 - 1e-6) {
            if land(f.form) <= min_land {
                return Err("齒形無效，齒頂過尖，請減小轉位 (tooth is pointed; reduce profile shift)".into());
            }
            let (mut lo, mut hi) = (f.form, g.ra);
            for _ in 0..80 {
                let mid = 0.5 * (lo + hi);
                if land(mid) >= min_land { lo = mid } else { hi = mid }
            }
            f.tip = lo;
        }
        if f.tip - f.form < 1e-5 * mn {
            return Err("齒頂圓低於漸開線起點，請檢查齒數與轉位 (tip below involute start)".into());
        }
        // across the teeth, because the threads of a worm are long in the transverse plane
        if f.neck() * f.cos_beta < 0.01 * mn || f.gap() * f.cos_beta > 1e-3 * mn {
            return Err(cut_through());
        }
        Ok(f)
    }

    /// Half the width of the tooth along the circle where the fillets leave least of it: below the tip if the undercut
    /// is deep.
    fn neck(&self) -> f64 {
        steps(60).into_iter().map(|t| self.fillet(t)).map(|p| p.xy_norm() * p.angle()).fold(f64::MAX, f64::min)
    }

    /// Distance between the end of the fillet and the begin of the involute.
    fn gap(&self) -> f64 {
        self.trochoid(self.gam_end).dist(involute(self.rb, self.psi_b, roll_angle(self.form, self.rb)))
    }

    /// Fillet point cut by the rack tip rounding where its normal has the direction `gam`.
    fn trochoid(&self, gam: f64) -> V3 {
        let (sg, cg) = gam.sin_cos();
        // rack point (transverse offset u, depth d) with transverse normal (sg, cg / cos beta)
        let u = (self.cutter.offset + self.cutter.rho * sg) / self.cos_beta;
        let d = self.cutter.depth + self.cutter.rho * cg;
        let s = (d - self.xm) * sg * self.cos_beta / cg - u;
        v2(u + s, self.r + self.xm - d).rot_z(s / self.r + self.rot)
    }

    /// Fillet from the root circle (t = 0) to the involute (t = 1).
    pub fn fillet(&self, t: f64) -> V3 {
        // parametrized by tan(gamma): the rack displacement is linear in it, which keeps
        // the curve speed nearly uniform (gamma itself crowds the points near the flank)
        self.trochoid((t * self.gam_end.tan()).atan())
    }

    /// Half tooth angle of the involute at radius `rr`.
    pub fn half_angle(&self, rr: f64) -> f64 {
        self.psi_b - inv((self.rb / rr).min(1.0).acos())
    }

    /// Radius of the rounding of the hob that cuts the fillet.
    pub fn rounding(&self) -> f64 {
        self.cutter.rho
    }

    /// Curves that follow the flank, from the root to the tip.
    pub fn fitted(&self, tol: f64) -> Vec<BSpline> {
        self.curves(tol)
    }

    /// The flank of the parallel outline at the distance `c` inside the material. The parallel
    /// curves of an involute are involutes, those of the fillet belong to a larger rack rounding
    /// with the same center (up to 1.3 % off at 45 degrees helix angle).
    fn inside(&self, g: &GearGeom, c: f64) -> Option<ExternalFlank> {
        let (sin, k) = (g.alpha_n.sin(), g.beta.cos() * g.alpha_n.cos() / g.alpha_t.cos());
        let mut g = g.clone();
        g.ra = self.tip - c;
        g.rf -= c;
        g.hf_coef += c / g.mn;
        g.rho_coef = (self.cutter.rho + c * (k - sin) / (1.0 - sin)) / g.mn;
        g.thinning += 2.0 * c / g.alpha_t.cos();
        let mut f = ExternalFlank::new(&g).ok()?;
        if self.corner.is_some() {
            // a sharp corner at the root stays sharp
            f.corner = Some(g.rf).filter(|r| *r >= f.rb);
            return (f.tip == g.ra && f.corner.is_some()).then_some(f);
        }
        // both parts must meet, and the tooth must keep some width at the tip and at the neck
        (f.corner.is_none() && f.tip == g.ra && f.gap() < 1e-4 * g.mn && f.neck() > 0.025 * g.mn).then_some(f)
    }
}

impl Flank for ExternalFlank {
    fn pieces(&self) -> Vec<Piece<'_>> {
        let [e0, e1] = [self.corner.unwrap_or(self.form), self.tip].map(|r| roll_angle(r, self.rb));
        let flank: Piece = Box::new(move |t| involute(self.rb, self.psi_b, e0 + (e1 - e0) * t));
        if self.corner.is_some() { vec![flank] } else { vec![Box::new(|t| self.fillet(t)), flank] }
    }
}

type Piece<'a> = Box<dyn Fn(f64) -> V3 + 'a>;

/// A tooth flank made of several smooth pieces (a single curve with a kink upsets
/// OpenCascade's integrators and booleans).
trait Flank {
    /// The pieces in order, each as a function of a parameter from 0 to 1.
    fn pieces(&self) -> Vec<Piece<'_>>;

    fn curves(&self, tol: f64) -> Vec<BSpline> {
        joined(self.pieces().iter().map(|f| BSpline::fit_fn(f, tol)).collect())
    }

    /// The same with the knots of another flank, so that ruled surfaces can connect both.
    fn curves_like(&self, other: &[BSpline]) -> Vec<BSpline> {
        joined(self.pieces().iter().zip(other).map(|(f, c)| c.like(f)).collect())
    }
}

/// Lets every piece start exactly where the one before ends.
fn joined(mut pieces: Vec<BSpline>) -> Vec<BSpline> {
    for i in 1..pieces.len() {
        pieces[i].ctrl[0] = pieces[i - 1].end();
    }
    pieces
}

fn mirrored(f: &[BSpline]) -> Vec<BSpline> {
    f.iter().map(|c| c.map(|p| p.mirror_y())).collect()
}

fn reversed(f: &[BSpline]) -> Vec<BSpline> {
    f.iter().rev().map(|c| c.reversed()).collect()
}

/// One tooth with the given upper flank, which leads from the radius `near` to the radius `far`: the
/// lower flank, the arc at its end, the upper flank and the arc to the next one of the `z` teeth.
fn one_tooth(up: &[BSpline], near: f64, far: f64, z: u32) -> Vec<Seg2> {
    let step = 2.0 * PI / z as f64;
    let (psi_near, psi_far) = (up[0].start().angle(), up[up.len() - 1].end().angle());
    let mut segs: Vec<Seg2> = mirrored(up).into_iter().map(Seg2::Curve).collect();
    segs.push(Seg2::Arc { r: far, a0: -psi_far, a1: psi_far });
    segs.extend(reversed(up).into_iter().map(Seg2::Curve));
    segs.push(Seg2::Arc { r: near, a0: psi_near, a1: step - psi_near });
    segs
}

/// Start of a segment of a tooth. An arc begins exactly where the curve before it ends.
fn start(tooth: &[Seg2], i: usize) -> V3 {
    match (&tooth[i], i.checked_sub(1).map(|k| &tooth[k])) {
        (Seg2::Curve(c), _) => c.start(),
        (_, Some(Seg2::Curve(c))) => c.end(),
        _ => tooth[i].at(0.0),
    }
}

/// Tooth spaces of a ring lie between its teeth, which are centered on multiples of the pitch. Those of a
/// circular spline lie there themselves, because one of them belongs on the long axis of the wave generator.
fn first_turn(g: &GearGeom) -> f64 {
    if g.internal && g.circular().is_none() { 0.5 } else { 0.0 }
}

/// Segments of one tooth of an external gear (centered on the X axis) or of one tooth space of a
/// ring (half a pitch further), counter-clockwise.
pub fn tooth_segments(g: &GearGeom) -> Result<Vec<Seg2>, String> {
    if let Some(f) = g.flex() {
        Ok(one_tooth(&f.teeth.flank, g.rf, g.ra, g.z))
    } else if let Some(c) = g.circular() {
        Ok(one_tooth(&c.flank, g.ra, g.rf, g.z))
    } else if g.internal {
        Ok(one_tooth(&InternalFlank::new(g)?.curves(fit_tol(g)), g.ra, g.rf, g.z))
    } else {
        let flank = ExternalFlank::new(g)?;
        Ok(one_tooth(&flank.curves(fit_tol(g)), g.rf, flank.tip, g.z))
    }
}

/// The same for the outline that a chamfer of the size `c` along the whole tooth outline leaves of
/// an end face.
fn chamfered_segments(g: &GearGeom, c: f64) -> Option<Vec<Seg2>> {
    let tol = fit_tol(g);
    if g.internal {
        let flank = InternalFlank::new(g).ok()?;
        let cut = flank.inside(g, c)?;
        Some(one_tooth(&cut.curves_like(&flank.curves(tol)), g.ra + c, g.rf + c, g.z))
    } else {
        let flank = ExternalFlank::new(g).ok()?;
        let cut = flank.inside(g, c)?;
        Some(one_tooth(&cut.curves_like(&flank.curves(tol)), g.rf - c, cut.tip, g.z))
    }
}

/// Points along one tooth within the chord tolerance `tol`, counter-clockwise over one pitch. All
/// other teeth are copies, turned by multiples of the pitch.
fn sampled(g: &GearGeom, tooth: &[Seg2], tol: f64) -> Vec<V3> {
    let pitch = 2.0 * PI / g.z as f64;
    let mut line = vec![start(tooth, 0)];
    for (i, seg) in tooth.iter().enumerate() {
        let end = if i + 1 < tooth.len() { start(tooth, i + 1) } else { line[0].rot_z(pitch) };
        line.extend_from_slice(&seg.sample(start(tooth, i), end, tol)[1..]);
    }
    line.into_iter().map(|p| p.rot_z(first_turn(g) * pitch)).collect()
}

/// Outline of one tooth, for a throated worm wheel in its middle plane, for a bevel gear at the large
/// end of its teeth as seen along the axis.
pub fn tooth_line(g: &GearGeom, tol: f64) -> Result<Vec<V3>, String> {
    if let Some(b) = g.bevel() {
        return Ok(bevel::tooth_line(b, tol));
    }
    if let Some(t) = g.throat() {
        return Ok(worm::tooth_line(t, tol));
    }
    Ok(sampled(g, &tooth_segments(g)?, tol))
}

/// Outline of one tooth on an end face with a chamfer of the size `c` along the whole outline.
pub fn chamfer_line(g: &GearGeom, c: f64, tol: f64) -> Option<Vec<V3>> {
    Some(sampled(g, &chamfered_segments(g, c)?, tol))
}

/// Outline of a gear, material-left: counter-clockwise for an external gear, clockwise for the bore
/// of a ring. With fewer than all `teeth` it is not closed, but shows what a whole one consists of.
pub fn profile(g: &GearGeom, teeth: u32) -> Result<Profile, String> {
    if let Some((f, oval)) = g.flex().and_then(|f| Some((f, f.oval.as_ref()?))) {
        return Ok(f.teeth.bent(oval, 0, teeth));
    }
    Ok(repeated(g, &tooth_segments(g)?, teeth, g.ra))
}

fn repeated(g: &GearGeom, tooth: &[Seg2], teeth: u32, tip_radius: f64) -> Profile {
    let n = tooth.len() * teeth as usize;
    let (mut segs, mut verts) = (Vec::with_capacity(n), Vec::with_capacity(n));
    for k in 0..teeth {
        let angle = 2.0 * PI / g.z as f64 * (k as f64 + first_turn(g));
        for (i, seg) in tooth.iter().enumerate() {
            verts.push(start(tooth, i).rot_z(angle));
            segs.push(seg.turned(angle));
        }
    }
    let outline = Profile { segs, verts, tip_radius, teeth };
    if g.internal { outline.reversed() } else { outline }
}

/// Root fillet of a ring gear: circle tangent to the involute and to the root circle.
struct RingFillet {
    rho: f64,
    center: V3,
    /// Roll angle of the involute where the fillet starts.
    roll: f64,
    start: V3,
    /// Point on the root circle.
    end: V3,
}

/// Upper flank of the tooth space centered on +X, from the (inner) tip circle to the root:
/// involute and fillet.
struct InternalFlank {
    rb: f64,
    /// Half space angle at the base circle.
    eta_b: f64,
    /// Roll angles of the involute at the tip and at its other end.
    roll: [f64; 2],
    fillet: Option<RingFillet>,
    /// Fillet radius that fits, if the requested one is too large.
    reduced_rho: Option<f64>,
}

impl InternalFlank {
    fn new(g: &GearGeom) -> Result<Self, String> {
        let (rb, rf, mn) = (g.rb, g.rf, g.mn);
        let eta_b = g.base_half_angle();
        let involute = |e: f64| involute(rb, eta_b, e);
        // normal pointing into the tooth space
        let normal = |e: f64| v2((eta_b - e).sin(), -(eta_b - e).cos());
        // calc::fix_internal keeps the tip circle outside the base circle
        let (e_tip, e_root) = (roll_angle(g.ra, rb), roll_angle(rf, rb));

        let fillet = |rho: f64| -> Option<RingFillet> {
            let excess = |e: f64| (involute(e) + normal(e) * rho).xy_norm() - (rf - rho);
            if excess(e_tip) >= 0.0 {
                return None;
            }
            let (mut lo, mut hi) = (e_tip, e_root);
            for _ in 0..100 {
                let mid = 0.5 * (lo + hi);
                if excess(mid) < 0.0 { lo = mid } else { hi = mid }
            }
            let roll = 0.5 * (lo + hi);
            let start = involute(roll);
            let center = start + normal(roll) * rho;
            // the pinion needs the involute up to `form`; the fillets of both flanks must not meet
            if start.xy_norm() < g.form || center.angle() <= 0.02 * mn / rf {
                return None;
            }
            // the pinion's tip corner must pass by
            let c = center.xy_norm();
            let hit = g.tip_path.iter().flat_map(|t| t.points()).any(|p| {
                let r = p.xy_norm();
                let cos = (r * r + c * c - rho * rho) / (2.0 * r * c);
                r > start.xy_norm() && cos < 1.0 && p.angle() + 0.01 * mn / r > center.angle() + cos.acos()
            });
            (!hit).then(|| RingFillet { rho, center, roll, start, end: center * (rf / c) })
        };
        let rho_max = g.rho_coef * mn;
        let mut reduced_rho = None;
        // a corner without a radius stays sharp: an arc without a length cannot be a part of the outline
        let wanted = (rho_max >= 1e-3 * mn).then_some(rho_max);
        let best = wanted.and_then(|rho| fillet(rho)).or_else(|| {
            wanted?;
            // largest radius that fits
            let (mut lo, mut hi) = (0.0, rho_max);
            let mut found = None;
            for _ in 0..20 {
                let mid = 0.5 * (lo + hi);
                match fillet(mid) {
                    Some(f) => {
                        lo = mid;
                        found = Some(f);
                    }
                    None => hi = mid,
                }
            }
            reduced_rho = Some(if lo < 0.01 * mn { 0.0 } else { lo });
            found.filter(|f| f.rho >= 0.01 * mn)
        });

        let e_end = best.as_ref().map_or(e_root, |f| f.roll);
        if e_end <= e_tip + 1e-9 {
            return Err("內齒輪齒高不足 (internal tooth too short)".into());
        }
        let tip_half = PI / g.z as f64 - involute(e_tip).angle();
        if 2.0 * tip_half * g.ra < 0.05 * mn {
            return Err("內齒輪齒頂過尖，請調整轉位 (internal tooth pointed)".into());
        }
        let root_half = best.as_ref().map_or_else(|| involute(e_end), |f| f.end).angle();
        if root_half * rf < 0.01 * mn {
            return Err("內齒輪的齒槽在齒根處變尖，請減小轉位或齒根係數 (the tooth spaces of the ring gear become pointed at the root: use a \
                        smaller profile_shift or dedendum_coef)"
                .into());
        }
        Ok(InternalFlank { rb, eta_b, roll: [e_tip, e_end], fillet: best, reduced_rho })
    }

    /// The flank of the parallel outline at the distance `c` inside the material: the involute
    /// turns, the fillet keeps its center. A sharp corner at the root stays sharp.
    fn inside(&self, g: &GearGeom, c: f64) -> Option<InternalFlank> {
        let mut g = g.clone();
        g.ra += c;
        g.rf += c;
        g.rho_coef = self.fillet.as_ref().map_or(0.0, |f| (f.rho + c) / g.mn);
        g.thinning += 2.0 * c / g.alpha_t.cos();
        // the pinion does not reach the chamfer
        g.form = 0.0;
        g.tip_path = None;
        InternalFlank::new(&g).ok().filter(|f| f.fillet.is_some() == self.fillet.is_some())
    }
}

impl Flank for InternalFlank {
    fn pieces(&self) -> Vec<Piece<'_>> {
        let [e0, e1] = self.roll;
        let mut pieces: Vec<Piece> = vec![Box::new(move |t| involute(self.rb, self.eta_b, e0 + (e1 - e0) * t))];
        if let Some(f) = &self.fillet {
            let a0 = (f.start - f.center).angle();
            let sweep = ((f.end - f.center).angle() - a0 + PI).rem_euclid(2.0 * PI) - PI;
            pieces.push(Box::new(move |t| {
                let (s, c) = (a0 + sweep * t).sin_cos();
                f.center + v2(c, s) * f.rho
            }));
        }
        pieces
    }
}

/// Outline at the distance `c` inside the material, which is what a chamfer along the whole tooth
/// outline leaves of an end face. It has the same segments and knots as the profile itself.
/// None if the chamfer is too large for the teeth.
pub fn chamfer_outline(g: &GearGeom, c: f64, teeth: u32) -> Option<Profile> {
    let tip_radius = if g.internal { g.ra + c } else { g.ra - c };
    Some(repeated(g, &chamfered_segments(g, c)?, teeth, tip_radius))
}

/// Notes about the root fillets of a gear, which can be smaller than requested.
pub fn note_fillets(g: &GearGeom, name: &str, msg: &mut Messages) -> Result<(), String> {
    if g.internal {
        if let Some(rho) = InternalFlank::new(g)?.reduced_rho {
            msg.notes.push(format!("{name}: 齒根圓角縮小為 {rho:.3} mm 以避免干涉 (root fillet reduced)"));
        }
    } else if let Some(b) = g.bevel() {
        if let Some(rho) = b.reduced_fillet() {
            msg.notes.push(format!("{name}: 齒根圓角係數過大，已縮小為 {:.3} (root fillet reduced)", rho / g.mn));
        }
    } else if g.throat().is_none() {
        CutterTooth::new(g)?.note(name, g.mn, msg);
    }
    Ok(())
}

/// Largest chamfer that the teeth allow, 0 if there is none.
pub fn max_chamfer(g: &GearGeom, edges: ChamferEdges) -> f64 {
    if let Some(t) = g.throat() {
        return t.max_chamfer();
    }
    if edges == ChamferEdges::Tip {
        // the cone ends on the involute
        return ((g.ra - g.form).abs() - 0.05 * g.mn).max(0.0);
    }
    let fits: Box<dyn Fn(f64) -> bool> = if g.internal {
        let Ok(flank) = InternalFlank::new(g) else { return 0.0 };
        Box::new(move |c| flank.inside(g, c).is_some())
    } else {
        let Ok(flank) = ExternalFlank::new(g) else { return 0.0 };
        Box::new(move |c| flank.inside(g, c).is_some())
    };
    let (mut lo, mut hi) = (0.0, (g.ra - g.rf).abs());
    for _ in 0..20 {
        let mid = 0.5 * (lo + hi);
        if fits(mid) { lo = mid } else { hi = mid }
    }
    lo
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::bspline::dist_point_segment;
    use crate::calc;
    use crate::params::*;

    fn single(z: u32, x: f64, beta: f64) -> GearGeom {
        let mut spec = GearSpec::default();
        spec.common.helix_angle = beta;
        spec.assembly = Assembly::Single { gear: GearPart { teeth: z, profile_shift: x, ..Default::default() } };
        calc::plan(&spec).unwrap().parts[0].gear.clone()
    }

    #[test]
    fn involute_flank_matches_theory() {
        for (z, x, beta) in [(20, 0.0, 0.0), (9, 0.0, 0.0), (12, 0.4, 15.0), (40, -0.3, 30.0)] {
            let g = single(z, x, beta);
            let f = ExternalFlank::new(&g).unwrap();
            let (up, ra) = (f.curves(fit_tol(&g)), f.tip);
            let st = PI * g.mt / 2.0 + 2.0 * x * g.mn * g.alpha_t.tan();
            let psi_b = st / (2.0 * g.r) + inv(g.alpha_t);
            // tip point and the pitch-circle crossing must sit on the theoretical involute
            let tip = up.last().unwrap().end();
            assert!((tip.xy_norm() - ra).abs() < 1e-9);
            let th = psi_b - inv((g.rb / ra).acos());
            assert!((tip.angle() - th).abs() < 1e-9, "z={z}");
            // root point on the root circle
            assert!((up[0].start().xy_norm() - g.rf).abs() < 1e-9, "z={z}");
        }
    }

    #[test]
    fn rack_generated_flank_is_involute() {
        // The envelope of the straight rack flank must coincide with the analytic involute.
        let g = single(18, 0.2, 20.0);
        let (r, rb) = (g.r, g.rb);
        let xm = g.x * g.mn;
        let wt = PI * g.mt / 4.0;
        let at = g.alpha_t;
        let rot_tc = -PI / 2.0 + PI / g.z as f64;
        let st = PI * g.mt / 2.0 + 2.0 * xm * at.tan();
        let psi_b = st / (2.0 * r) + inv(at);
        for d in [-0.5, 0.0, 0.3, 0.6] {
            let d = d * g.mn + xm;
            let u = wt - d * at.tan();
            let (nu, nd) = (at.cos(), at.sin());
            let s = (d - xm) * nu / nd - u;
            let p = v2(u + s, r + xm - d).rot_z(s / r + rot_tc);
            let rr = p.xy_norm();
            if rr <= rb {
                continue;
            }
            let th = psi_b - inv((rb / rr).acos());
            assert!((p.angle() - th).abs() < 1e-9, "d={d} {} {}", p.angle(), th);
        }
    }

    /// Ring of an internal set.
    fn ring(z1: u32, z2: u32, x: f64, beta: f64) -> GearGeom {
        let mut spec = example(AssemblyKind::Internal);
        spec.common.helix_angle = beta;
        if let Assembly::Internal { pinion, ring, .. } = &mut spec.assembly {
            (pinion.teeth, ring.teeth, ring.profile_shift) = (z1, z2, x);
        }
        calc::plan(&spec).unwrap().parts[0].gear.clone()
    }

    #[test]
    fn chamfer_outline_is_a_parallel_curve() {
        let external = [(6, 0.0), (8, 0.0), (12, 0.4), (15, 0.0), (20, 0.0), (45, -0.3), (150, 0.2)];
        let internal = [(16, 40, 0.0), (32, 37, 0.8), (18, 70, 0.3)];
        for beta in [0.0, 15.0, 30.0, 45.0] {
            let gears = external.map(|(z, x)| single(z, x, beta)).into_iter().chain(internal.map(|(a, b, x)| ring(a, b, x, beta)));
            for g in gears {
                let label = format!("z={} x={} beta={beta} internal={}", g.z, g.x, g.internal);
                let real = profile(&g, g.z).unwrap();
                let max = max_chamfer(&g, ChamferEdges::Profile);
                // a tooth and its neighbors
                let tooth = tooth_line(&g, 2e-5).unwrap();
                let turned = |k: f64| tooth.iter().map(move |p| p.rot_z(k * 2.0 * PI / g.z as f64)).collect::<Vec<_>>();
                let line = [turned(-1.0), turned(0.0), turned(1.0)];
                assert!(max > 0.1 * g.mn && max < 2.0 * g.mn, "{label}: {max}");
                assert!(chamfer_line(&g, 1.02 * max, 0.01).is_none(), "{label}");
                for c in [0.02 * g.mn, 0.5 * max, max] {
                    let cut = chamfer_outline(&g, c, g.z).unwrap();
                    assert_eq!(cut.segs.len(), real.segs.len());
                    for p in chamfer_line(&g, c, 0.01).unwrap() {
                        let d = line
                            .iter()
                            .flat_map(|t| t.windows(2))
                            .map(|w| dist_point_segment(p, w[0], w[1]))
                            .fold(f64::MAX, f64::min);
                        // the root rounding of helical gears is only nearly parallel
                        let tol = if beta == 0.0 || g.internal { 1e-3 } else { 0.03 };
                        assert!((d / c - 1.0).abs() < tol, "{label} c={c}: distance {d}");
                    }
                    for (a, b) in real.segs.iter().zip(&cut.segs) {
                        match (a, b) {
                            (Seg2::Curve(a), Seg2::Curve(b)) => assert_eq!(a.knots, b.knots),
                            (Seg2::Arc { r, .. }, Seg2::Arc { r: s, .. }) => assert!(((r - s).abs() - c).abs() < 1e-9),
                            _ => panic!("{label}: other segments"),
                        }
                    }
                }
            }
        }
    }

    /// Every piece of a tooth has a length, and they meet.
    fn check_pieces(g: &GearGeom, label: &str) -> usize {
        let tooth = tooth_segments(g).unwrap();
        for (i, seg) in tooth.iter().enumerate() {
            assert!(seg.at(0.0).dist(seg.at(1.0)) > 5e-4 * g.mn, "{label}: piece {i} has no length");
            let next = if i + 1 < tooth.len() { tooth[i + 1].at(0.0) } else { tooth[0].at(0.0).rot_z(2.0 * PI / g.z as f64) };
            assert!(seg.at(1.0).dist(next) < 1e-4 * g.mn, "{label}: gap behind piece {i}");
        }
        tooth.len()
    }

    #[test]
    fn roots_of_ring_gears_can_be_sharp() {
        for beta in [0.0, 25.0] {
            for (z1, z2, x) in [(20, 50, 0.0), (32, 37, 0.8), (18, 70, 0.3)] {
                let mut areas = Vec::new();
                for coef in [0.0, 1e-9, 1e-6, 9e-4, 1.1e-3, 0.01, 0.1, 0.38] {
                    let label = format!("{z1}/{z2} beta={beta} coef={coef}");
                    let mut g = ring(z1, z2, x, beta);
                    g.rho_coef = coef;
                    // two flanks and two arcs; fillets are pieces of their own
                    let sharp = coef < 1e-3;
                    assert_eq!(check_pieces(&g, &label), if sharp { 4 } else { 6 }, "{label}");
                    // the chamfer keeps the pieces
                    let c = 0.5 * max_chamfer(&g, ChamferEdges::Profile);
                    assert!(c > 0.05 * g.mn, "{label}: {c}");
                    assert_eq!(chamfered_segments(&g, c).unwrap().len(), if sharp { 4 } else { 6 }, "{label}");
                    let line = tooth_line(&g, 1e-5).unwrap();
                    areas.push(line.windows(2).map(|w| 0.5 * w[0].cross(w[1]).z).sum::<f64>() / g.mn.powi(2));
                }
                // the larger the fillets, the smaller the tooth spaces, without a jump at the border to sharp corners
                assert!(areas.windows(2).all(|a| a[1] < a[0] + 1e-6), "{areas:?}");
                assert!(areas[0] - areas[4] < 1e-5 && areas[0] - areas[7] > 1e-3, "{areas:?}");
            }
        }
    }

    #[test]
    fn pinions_without_fillets_have_no_empty_pieces() {
        // the tips of the cutter only reach the pitch line, and the involute itself leads to the root circle
        for (x, fillet) in [(1.25, false), (1.2499, false), (1.2501, false), (1.0, true), (1.5, true), (0.0, true)] {
            let mut spec = GearSpec::default();
            spec.common.root_fillet_coef = 0.0;
            spec.assembly = Assembly::Single { gear: GearPart { teeth: 40, profile_shift: x, ..Default::default() } };
            let g = calc::plan(&spec).unwrap().parts[0].gear.clone();
            assert_eq!(check_pieces(&g, &format!("x={x}")), if fillet { 6 } else { 4 }, "x={x}");
            let flank = ExternalFlank::new(&g).unwrap();
            assert!((flank.curves(1e-6)[0].start().xy_norm() - g.rf).abs() < 1e-3 * g.mn, "x={x}");
            let c = max_chamfer(&g, ChamferEdges::Profile);
            assert!(c > 0.05 * g.mn && chamfer_outline(&g, c, 40).is_some(), "x={x}: {c}");
        }
    }

    #[test]
    fn teeth_that_come_off_are_explained() {
        let error = |f: &dyn Fn(&mut Common), z, x| {
            let mut spec = GearSpec::default();
            f(&mut spec.common);
            spec.assembly = Assembly::Single { gear: GearPart { teeth: z, profile_shift: x, ..Default::default() } };
            calc::plan(&spec).err()
        };
        let slim = |c: &mut Common| (c.pressure_angle, c.dedendum_coef, c.root_fillet_coef) = (5.0, 2.5, 0.0);
        assert!(error(&slim, 17, 0.0).unwrap().contains("undercut cuts through"));
        // more teeth or a larger shift help, as the text says
        assert!(error(&slim, 40, 0.0).is_none() && error(&slim, 17, 0.6).is_none());
    }

    #[test]
    fn small_pinion_undercuts() {
        for (z, undercut) in [(8, true), (14, true), (15, false), (17, false), (18, false), (30, false)] {
            assert_eq!(ExternalFlank::new(&single(z, 0.0, 0.0)).unwrap().undercut, undercut, "z={z}");
        }
        assert!(!ExternalFlank::new(&single(10, 0.5, 0.0)).unwrap().undercut);
    }

    #[test]
    fn fillet_and_involute_meet() {
        for z in 5..60 {
            let f = ExternalFlank::new(&single(z, 0.0, 0.0)).unwrap();
            let gap = involute(f.rb, f.psi_b, roll_angle(f.form, f.rb)).dist(f.trochoid(f.gam_end));
            assert!(gap < 1e-6, "z={z} gap={gap}");
        }
    }
}
