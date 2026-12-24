//! Interference check: moves two meshing transverse profiles on by one tooth pitch and measures
//! how deep one reaches into the other. Helical gears need no separate check, a section further
//! along the axis is the same mesh at a later phase.
//!
//! Only teeth where the tip circles of both parts overlap can touch, so the check takes about the
//! same time for gears of any size.

use crate::calc::{MeshInfo, PartPlan, Plan};
use crate::collision;
use crate::geom::*;
use crate::profile::tooth_line;
use crate::rack::{space_middle, RackOutline};
use std::f64::consts::PI;

const PHASES: usize = 36;

/// Overlap that counts as interference, in modules. Contact without backlash gives values below
/// about 3e-4.
pub const LIMIT: f64 = 1e-3;

/// Accuracy of the outlines, in modules.
const TOLERANCE: f64 = 2e-4;

/// Teeth on each side of the line through both centers that are all looked at. The contact covers
/// only a few of them.
const NEAR: i64 = 20;

/// Teeth beyond them, on each side. If there are more, some are left out: far from the contact
/// neighboring teeth meet the other part in almost the same way.
const FAR: i64 = 40;

/// Teeth in the plane z = 0 of the assembly. They move on by one tooth while the phase `t` grows
/// by one.
enum Body {
    Gear(Gear),
    Rack(Rack),
}

struct Gear {
    internal: bool,
    z: u32,
    /// Angle between two teeth.
    step: f64,
    center: V3,
    rot: f64,
    /// Direction in which the gear turns (+1 = ccw).
    sense: f64,
    tip: f64,
    /// Outline of one tooth in the gear's own frame, counter-clockwise from the angle `start`.
    tooth: Vec<V3>,
    start: f64,
    /// The teeth can only touch the other part between these angles.
    contact: [f64; 2],
}

/// The rack moves along its own X axis, as a pinion that turns counter-clockwise drives it.
struct Rack {
    center: V3,
    rot: f64,
    pitch: f64,
    tip: f64,
    /// Outline from the middle of the tooth space at `start` to the next one.
    tooth: Vec<V3>,
    start: f64,
    /// The teeth can only touch the pinion between these positions along the rack.
    contact: [f64; 2],
}

/// Position of the center of `b` in the own frame of `a`.
fn seen_from(a: &PartPlan, b: &PartPlan) -> V3 {
    v2(b.place.x - a.place.x, b.place.y - a.place.y).rot_z(-a.place.rot)
}

/// Half of the angle at the center of a gear in which its tip circle overlaps that of the other
/// part. The formulas avoid differences of large numbers.
fn contact_angle(gear: &PartPlan, other: &PartPlan) -> f64 {
    let (tip, other_tip) = (gear.gear.ra, other.gear.ra);
    let at = seen_from(other, gear);
    let sin2 = if other.gear.is_rack() {
        (tip - at.y + other_tip) / (2.0 * tip)
    } else {
        let a = at.xy_norm();
        let d = if other.gear.internal { a + tip - other_tip } else { other_tip - a + tip };
        let e = if other.gear.internal { a + tip + other_tip } else { other_tip + a - tip };
        d * e / (4.0 * a * tip)
    };
    2.0 * sin2.clamp(0.0, 1.0).sqrt().asin()
}

/// Numbers from `first` to `last`; if there are very many, only some of those far from the middle.
fn selection(first: i64, last: i64) -> impl Iterator<Item = i64> {
    let middle = first + (last - first) / 2;
    let stride = (((last - first) / 2 - NEAR) / FAR).max(1);
    let near = move |k: &i64| (k - middle).abs() <= NEAR;
    let far = (0..=(last - first) / stride).map(move |i| first + i * stride).filter(move |k| !near(k));
    far.chain((middle - NEAR).max(first)..=(middle + NEAR).min(last))
}

impl Gear {
    fn new(plan: &PartPlan, other: &PartPlan, sense: f64) -> Option<Self> {
        let g = &plan.gear;
        let tooth = tooth_line(g, TOLERANCE * g.mn).ok()?;
        let middle = if other.gear.is_rack() {
            // straight to the bar, whose own Y axis points to the gear
            other.place.rot - 0.5 * PI
        } else {
            // a pinion touches its ring on the side turned away from the center of the ring
            v2(other.place.x - plan.place.x, other.place.y - plan.place.y).angle() + if other.gear.internal { PI } else { 0.0 }
        };
        let half = contact_angle(plan, other);
        Some(Gear {
            internal: g.internal,
            z: g.z,
            step: 2.0 * PI / g.z as f64,
            center: v2(plan.place.x, plan.place.y),
            rot: plan.phase(),
            sense,
            tip: g.ra,
            start: tooth[0].angle(),
            tooth,
            contact: [middle - half, middle + half],
        })
    }

    fn rotation(&self, t: f64) -> f64 {
        self.rot + self.sense * t * self.step
    }

    /// True if material of this gear can be at distance `r` from its center.
    fn reaches(&self, r: f64) -> bool {
        if self.internal { r > self.tip } else { r < self.tip }
    }

    fn depth(&self, p: V3, t: f64) -> f64 {
        let q = p - self.center;
        if !self.reaches(q.xy_norm()) {
            return 0.0;
        }
        // move the point next to the stored tooth
        let q = q.rot_z(-self.rotation(t));
        let k = (q.angle() - self.start).rem_euclid(2.0 * PI).div_euclid(self.step);
        let q = q.rot_z(-k * self.step);
        // even-odd test in the wedge between the center and the tooth outline
        let mut inside = false;
        let mut prev = V3::ZERO;
        for &c in self.tooth.iter().chain([&V3::ZERO]) {
            if (c.y > q.y) != (prev.y > q.y) && q.x < (prev.x - c.x) * (q.y - c.y) / (prev.y - c.y) + c.x {
                inside = !inside;
            }
            prev = c;
        }
        if inside == self.internal {
            return 0.0;
        }
        [-1.0, 0.0, 1.0].into_iter().map(|n| distance(q.rot_z(n * self.step), &self.tooth)).fold(f64::MAX, f64::min)
    }

    /// Visits the teeth that can touch the other part.
    fn outline(&self, t: f64, visit: &mut dyn FnMut(V3)) {
        let rotation = self.rotation(t);
        let [first, last] = self.contact.map(|angle| ((angle - rotation - self.start) / self.step).floor() as i64);
        // one more on both sides: gears with very few teeth reach the other part a bit further
        let (first, last) = (first - 1, (last + 1).min(first + self.z as i64 - 2));
        for k in selection(first, last) {
            let (s, c) = (rotation + k as f64 * self.step).sin_cos();
            self.tooth.iter().for_each(|p| visit(p.rot_cs(c, s) + self.center));
        }
    }
}

impl Rack {
    fn new(plan: &PartPlan, pinion: &PartPlan) -> Option<Self> {
        let g = &plan.gear;
        let outline = RackOutline::new(g, 0.0).ok()?;
        let middle = seen_from(plan, pinion).x;
        let half = pinion.gear.ra * contact_angle(pinion, plan).sin();
        Some(Rack {
            center: v2(plan.place.x, plan.place.y),
            rot: plan.place.rot,
            pitch: outline.pitch,
            tip: g.ra,
            tooth: outline.line(0.0, outline.pitch, TOLERANCE * g.mn),
            start: space_middle(g, -plan.place.z),
            contact: [middle - half, middle + half],
        })
    }

    fn depth(&self, p: V3, t: f64) -> f64 {
        let q = (p - self.center).rot_z(-self.rot);
        if q.y >= self.tip {
            return 0.0;
        }
        let x = (q.x - self.start - t * self.pitch).rem_euclid(self.pitch);
        let i = self.tooth.partition_point(|p| p.x <= x).clamp(1, self.tooth.len() - 1);
        let (a, b) = (self.tooth[i - 1], self.tooth[i]);
        if q.y >= a.y + (b.y - a.y) * (x - a.x) / (b.x - a.x) {
            return 0.0;
        }
        [-1.0, 0.0, 1.0].into_iter().map(|n| distance(v2(x + n * self.pitch, q.y), &self.tooth)).fold(f64::MAX, f64::min)
    }

    /// Visits the teeth that can touch the pinion.
    fn outline(&self, t: f64, visit: &mut dyn FnMut(V3)) {
        let start = self.start + t * self.pitch;
        let [first, last] = self.contact.map(|x| ((x - start) / self.pitch).floor() as i64);
        for k in selection(first - 1, last + 1) {
            let shift = v2(start + k as f64 * self.pitch, 0.0);
            self.tooth.iter().for_each(|p| visit((*p + shift).rot_z(self.rot) + self.center));
        }
    }
}

impl Body {
    fn new(plan: &PartPlan, other: &PartPlan, sense: f64) -> Option<Self> {
        if plan.gear.is_rack() {
            Rack::new(plan, other).map(Body::Rack)
        } else {
            Gear::new(plan, other, sense).map(Body::Gear)
        }
    }

    /// Distance from `p` (inside the material) to the outline, 0 outside.
    fn depth(&self, p: V3, t: f64) -> f64 {
        match self {
            Body::Gear(g) => g.depth(p, t),
            Body::Rack(r) => r.depth(p, t),
        }
    }

    /// Deepest point of this part's outline inside `other`.
    fn overlap(&self, other: &Body, t: f64) -> f64 {
        let mut worst = 0.0f64;
        let mut visit = |p: V3| worst = worst.max(other.depth(p, t));
        match self {
            Body::Gear(g) => g.outline(t, &mut visit),
            Body::Rack(r) => r.outline(t, &mut visit),
        }
        worst
    }
}

/// Distance from `p` to a polyline.
fn distance(p: V3, line: &[V3]) -> f64 {
    let to_segment = |a: V3, b: V3| {
        let (d, q) = (b - a, p - a);
        let t = (q.dot(d) / d.dot(d).max(1e-300)).clamp(0.0, 1.0);
        (q - d * t).norm()
    };
    line.windows(2).map(|w| to_segment(w[0], w[1])).fold(f64::MAX, f64::min)
}

/// Deepest overlap [mm] of two meshing parts while they move on by one tooth pitch; nothing if one
/// of them has no valid teeth.
pub fn mesh_overlap(a: &PartPlan, b: &PartPlan) -> Option<f64> {
    // gears turn in opposite directions, a ring and its pinion in the same one
    let sense = if a.gear.internal || b.gear.internal { 1.0 } else { -1.0 };
    let (a, b) = (Body::new(a, b, 1.0)?, Body::new(b, a, sense)?);
    let phases = (0..PHASES).map(|i| i as f64 / PHASES as f64);
    Some(phases.map(|t| a.overlap(&b, t).max(b.overlap(&a, t))).fold(0.0, f64::max))
}

/// The parts of a mesh, if their profiles can be compared. Worm and wheel, whose axes cross, are cut
/// by the same rack or by a hob of the shape of the worm, and the teeth of a circular spline follow from
/// the way of those of the flexspline, so they cannot overlap.
fn comparable<'a>(plan: &'a Plan, m: &MeshInfo) -> Option<[&'a PartPlan; 2]> {
    let [a, b] = m.parts.map(|i| &plan.parts[i]);
    (a.place.axis == b.place.axis && m.wave.is_none()).then_some([a, b])
}

/// True if the gears of a plan do not reach into each other while they turn.
pub(crate) fn runs_freely(plan: &Plan) -> bool {
    plan.meshes.iter().filter_map(|m| comparable(plan, m)).all(|[a, b]| {
        mesh_overlap(a, b).is_some_and(|depth| depth <= LIMIT * a.gear.mn)
    })
}

/// Measures the interference in every mesh of a plan and warns about it, and about hubs, shafts and
/// carriers that are in the way.
pub(crate) fn check(plan: &mut Plan) {
    let overlaps: Vec<Option<f64>> =
        plan.meshes.iter().map(|m| comparable(plan, m).and_then(|[a, b]| mesh_overlap(a, b))).collect();
    for (m, overlap) in plan.meshes.iter_mut().zip(overlaps) {
        m.interference = overlap;
        let Some(depth) = overlap.filter(|depth| *depth > LIMIT * plan.parts[m.parts[0]].gear.mn) else { continue };
        let (fix, fix_en) = if m.internal {
            ("請增加齒數差、加大內齒輪轉位或減小齒冠係數", "increase the tooth difference or ring profile_shift, or reduce addendum_coef")
        } else {
            ("請增加齒數或加大轉位係數", "use more teeth or a larger profile_shift")
        };
        plan.msg.warnings.push(format!(
            "{}轉動時會互相干涉，最深 {depth:.3} mm，{fix} ({}: teeth interfere while turning; {fix_en})",
            m.label_zh(),
            m.between
        ));
    }
    let collisions = collision::warnings(plan);
    plan.msg.warnings.extend(collisions);
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn few_teeth_are_all_checked_and_many_are_thinned_out() {
        let sorted = |first, last| {
            let mut v: Vec<i64> = selection(first, last).collect();
            v.sort();
            v
        };
        for (first, last) in [(0, 0), (-3, 4), (5, 100), (-60, 60)] {
            assert_eq!(sorted(first, last), (first..=last).collect::<Vec<_>>());
        }
        let many = sorted(-1_000_000, 2_000_000);
        assert!(many.len() < 200 && many.windows(2).all(|w| w[0] < w[1]), "{}", many.len());
        assert!((500_000 - NEAR..=500_000 + NEAR).all(|k| many.contains(&k)));
        assert!(many[0] == -1_000_000 && *many.last().unwrap() > 1_900_000);
    }
}
