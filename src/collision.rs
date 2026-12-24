//! Hubs, shafts, plates and pins that would run into other parts of the assembly. The teeth
//! themselves are compared in [`crate::clash`].
//!
//! Most parts consist of cylinders. If their axes are parallel or pass each other at a right angle,
//! this only takes a few comparisons. The axes of bevel gears meet at any angle: there the parts are
//! cut into slices along the plane of both axes.

use crate::bevel::Bevel;
use crate::calc::{Features, GearGeom, Kind, PartPlan, Plan};
use crate::carrier::CarrierPlan;
use crate::geom::*;
use crate::params::*;
use crate::rack::Bar;
use crate::roller_cam::RollerSet;
use crate::strain_wave;
use crate::turned::*;

/// Lengths [mm] below this are only touching.
const TOUCH: f64 = 1e-6;

/// Cylinders around one axis. The heights of their ends are measured along it from the origin of the
/// assembly.
struct Round {
    zh: String,
    en: String,
    /// The point of the axis at the height 0, and the direction of the axis.
    axis: V3,
    along: V3,
    sections: Vec<Section>,
    /// Radius of what fits into the bore, and its heights.
    hole: Option<(f64, [f64; 2])>,
    /// Half of the axial section of the body and the teeth of a bevel gear: areas with straight sides,
    /// whose corners are given by their distances from the axis and their heights.
    cones: Vec<[(f64, f64); 4]>,
}

/// Body and teeth of a bevel gear in half of its axial section.
fn cones(b: &Bevel) -> [[(f64, f64); 4]; 2] {
    let [back, front] = [(b.flat[0], 0.0), (b.flat[1], b.length)];
    [[(0.0, 0.0), back, front, (0.0, b.length)], [back, b.at(b.tip, 1.0), b.at(b.tip, b.toe), front]]
}

/// Slices in which bevel gears are compared, from the plane of the axes to the side.
const SLICES: usize = 8;

/// Whether one of the sides of the convex area `a` separates it from the area `b`. Both lie in planes
/// with this normal.
fn apart(a: &[V3], b: &[V3], normal: V3) -> bool {
    (0..a.len()).any(|i| {
        let along = a[(i + 1) % a.len()] - a[i];
        if along.norm() < TOUCH {
            return false;
        }
        let out = along.cross(normal).normalized();
        let ends = |area: &[V3]| area.iter().map(|p| p.dot(out)).fold((f64::MAX, f64::MIN), |(lo, hi), v| (lo.min(v), hi.max(v)));
        let (a, b) = (ends(a), ends(b));
        a.1 <= b.0 + TOUCH || b.1 <= a.0 + TOUCH
    })
}

/// Names of the sections that mesh with each other: the teeth, and what a roller cam has instead.
const TEETH: (&str, &str) = ("齒", "teeth");
const RIBS: (&str, &str) = ("肋", "ribs");
// not "plate": that is what a planet carrier has
const PLATE: (&str, &str) = ("盤體", "body");

fn is_teeth(s: &Section) -> bool {
    [TEETH, RIBS, PLATE].iter().any(|(_, en)| s.en == *en)
}

fn overlap(a: [f64; 2], b: [f64; 2]) -> bool {
    a[0].max(b[0]) + TOUCH < a[1].min(b[1])
}

impl Round {
    fn new(zh: &str, en: &str, at: V3, along: V3, sections: Vec<Section>, hole: Option<Hole>) -> Round {
        let z = at.dot(along);
        let up = |s: Section| Section { z: s.z.map(|h| h + z), ..s };
        Round {
            zh: zh.into(),
            en: en.into(),
            axis: at - along * z,
            along,
            sections: sections.into_iter().map(up).collect(),
            hole: hole.map(|h| (h.free_radius(), h.z.map(|h| h + z))),
            cones: Vec::new(),
        }
    }

    /// Nothing for rings and racks, and for shafts that are impossible anyway.
    fn gear(pp: &PartPlan) -> Option<Round> {
        let Features::External { bore, hubs, shafts, .. } = &pp.features else { return None };
        let g = &pp.gear;
        let [left, right] = stacks(hubs, shafts, g.length()).ok()?;
        let hole = Hole::new(bore, [left.end, right.end]);
        let teeth = match g.throat() {
            Some(t) => t.slices().collect(),
            None => vec![([0.0, g.length()], g.ra)],
        };
        let (zh, en) = match g.kind {
            Kind::Cam(_) => RIBS,
            Kind::Disc(_) => PLATE,
            _ => TEETH,
        };
        let teeth = teeth.into_iter().map(|(z, r)| Section { zh: zh.into(), en: en.into(), r, z });
        let sections = teeth.chain(left.sections).chain(right.sections).collect();
        // planets have a number behind their names
        let zh = pp.role.split(' ').next().unwrap();
        let en = pp.name.split('_').next().unwrap();
        let mut round = Round::new(zh, en, pp.place.apply(V3::ZERO), pp.place.axis, sections, hole);
        if let Some(b) = g.bevel() {
            let up = pp.place.apply(V3::ZERO).dot(pp.place.axis);
            round.cones = cones(b).map(|c| c.map(|(r, z)| (r, z + up))).to_vec();
        }
        Some(round)
    }

    /// What a slice at a distance from the axis shows of a section: areas with straight sides.
    /// `aside`: direction in the slice square to the axis.
    fn slice(&self, s: &Section, distance: f64, aside: V3) -> Vec<Vec<V3>> {
        let half = |r: f64| (r * r - distance * distance).max(0.0).sqrt();
        let place = |(r, z): (f64, f64)| self.axis + self.along * z + aside * r;
        if is_teeth(s) && !self.cones.is_empty() {
            let sides = self.cones.iter().flat_map(|c| [1.0, -1.0].map(|side| (c, side)));
            let cut = sides.filter(|(c, _)| c.iter().any(|p| p.0 > distance));
            return cut.map(|(c, side)| c.iter().map(|&(r, z)| place((side * half(r), z))).collect()).collect();
        }
        if s.r <= distance {
            return Vec::new();
        }
        let r = half(s.r);
        vec![[(-r, s.z[0]), (r, s.z[0]), (r, s.z[1]), (-r, s.z[1])].map(place).to_vec()]
    }

    /// Whether two sections run into each other if the axes meet.
    fn meets(&self, a: &Section, other: &Round, b: &Section) -> bool {
        let normal = self.along.cross(other.along).normalized();
        let r = a.r.min(b.r);
        (0..SLICES).map(|i| r * i as f64 / SLICES as f64).any(|distance| {
            let [a, b] = [(self, a), (other, b)].map(|(p, s)| p.slice(s, distance, normal.cross(p.along)));
            a.iter().any(|a| b.iter().any(|b| !apart(a, b, normal) && !apart(b, a, normal)))
        })
    }

    /// Everything but the teeth.
    fn turned(&self) -> impl Iterator<Item = &Section> {
        self.sections.iter().filter(|s| !is_teeth(s))
    }

    /// Whether a cylinder around the same axis fits into the bore.
    fn takes(&self, s: &Section, z: [f64; 2]) -> bool {
        self.hole.is_some_and(|(r, h)| s.r <= r + TOUCH && z[0] >= h[0] - TOUCH && z[1] <= h[1] + TOUCH)
    }

    /// Sections of both that run into each other.
    fn hits<'a>(&'a self, other: &'a Round) -> Option<(&'a Section, &'a Section)> {
        let distance = self.axis.dist(other.axis);
        let hit = |a: &Section, b: &Section| {
            if !self.cones.is_empty() {
                return self.meets(a, other, b);
            } else if self.along != other.along {
                return self.crosses(a, other, b);
            }
            let z = [a.z[0].max(b.z[0]), a.z[1].min(b.z[1])];
            let free = if distance > TOUCH { a.r + b.r <= distance + TOUCH } else { self.takes(b, z) || other.takes(a, z) };
            overlap(a.z, b.z) && !free
        };
        let pairs = self.sections.iter().flat_map(|a| other.sections.iter().map(move |b| (a, b)));
        pairs.filter(|(a, b)| !(is_teeth(a) && is_teeth(b))).find(|(a, b)| hit(a, b))
    }

    /// Whether the section `a` runs into the section `b` of another part whose axis passes this one at
    /// a right angle.
    fn crosses(&self, a: &Section, other: &Round, b: &Section) -> bool {
        let distance = (other.axis - self.axis).dot(self.along.cross(other.along)).abs();
        // how far a section ends before the axis of the other one
        let before = |s: &Section, along: V3, axis: V3| {
            let at = axis.dot(along);
            (s.z[0] - at).max(at - s.z[1]).max(0.0)
        };
        // half of the width of a cylinder there; not a number if it does not reach that far
        let half = |r: f64, before: f64| (r * r - before * before).sqrt();
        half(a.r, before(b, other.along, self.axis)) + half(b.r, before(a, self.along, other.axis)) > distance + TOUCH
    }

    /// The first section that runs into the teeth of a ring at the height `z`.
    fn hits_ring(&self, ring: &GearGeom, z: f64) -> Option<&Section> {
        let distance = self.axis.xy_norm();
        self.turned().find(|s| overlap(s.z, [z, z + ring.face_width]) && distance + s.r > ring.ra + TOUCH)
    }

    /// The first section that runs into a rack whose pitch line is `a` away. `z`: height of its left face.
    fn hits_rack(&self, rack: &GearGeom, bar: &Bar, a: f64, z: f64) -> Option<&Section> {
        // height of the upper side below the axis at the left shoulder, the teeth and the right shoulder
        let step = |i: usize| bar.sides[i].filter(|s| s.out > 0.0).map(|s| (s.out, bar.back + s.height));
        let mut boxes = vec![([z, z + rack.face_width], rack.ra)];
        boxes.extend(step(0).map(|(out, y)| ([z - out, z], y)));
        boxes.extend(step(1).map(|(out, y)| ([z + rack.face_width, z + rack.face_width + out], y)));
        self.turned().find(|s| boxes.iter().any(|(range, y)| overlap(s.z, *range) && s.r > a - y + TOUCH))
    }
}

/// Nearest and farthest distance of a stretch from zero.
fn distances([a, b]: [f64; 2]) -> [f64; 2] {
    [if a <= 0.0 && b >= 0.0 { 0.0 } else { a.abs().min(b.abs()) }, a.abs().max(b.abs())]
}

impl Round {
    /// The first section of a cam or its disc that is in the way of the rollers around the disc.
    fn hits_rollers(&self, rollers: &RollerSet) -> Option<&Section> {
        let heights = rollers.heights();
        let circle = rollers.studs.circle;
        let (inner, outer) = (circle - rollers.radius, circle + rollers.radius);
        // distance of the axis of the cam from the ends of the rollers
        let above = self.axis.z - heights[1];
        self.turned().find(|s| {
            if self.along == V3::Z {
                return overlap(s.z, heights) && s.r > inner + TOUCH;
            } else if s.r < above + TOUCH {
                return false;
            }
            // what the ends of the rollers would cut off lies between these distances from the axis of the disc
            let half = (s.r * s.r - above * above).sqrt();
            let [x, y] = [distances([self.axis.x - half, self.axis.x + half]), distances(s.z)];
            x[0].hypot(y[0]) < outer - TOUCH && x[1].hypot(y[1]) > inner + TOUCH
        })
    }
}

/// Plate and shaft of a carrier, and one of its pins.
fn of_carrier(c: &CarrierPlan, planet: &PartPlan) -> (Round, Option<Round>) {
    let at = V3::Z * c.place.z;
    let body = Round::new("行星架", "carrier", at, V3::Z, c.stack.sections.clone(), c.hole);
    let pin = Section { zh: "軸銷".into(), en: "pin".into(), r: c.seat_radius, z: c.pins() };
    let axis = v2(planet.place.x, planet.place.y);
    (body, (c.seat == Seat::Pin).then(|| Round::new("行星架", "carrier", axis + at, V3::Z, vec![pin], None)))
}

/// Warnings about parts that run into each other.
pub fn warnings(plan: &Plan) -> Vec<String> {
    if plan.meshes.iter().any(|m| m.wave.is_some()) {
        return strain_wave::clashes(plan);
    }
    let mut out = Vec::new();
    let mut warn = |a: (&Round, &Section), b: (&str, &str), at: (&str, &str), fix: (&str, &str)| {
        let (a, s) = a;
        out.push(format!(
            "{}的{}會碰到{}的{}，{} ({} {} runs into {} {}; {})",
            a.zh, s.zh, b.0, at.0, fix.0, a.en, s.en, b.1, at.1, fix.1
        ));
    };
    let smaller = ("請縮小直徑或縮短長度", "make it thinner or shorter");

    // the planets are alike: the two that are closest to each other stand for all of them
    let (mut planets, others): (Vec<&PartPlan>, Vec<&PartPlan>) = plan.parts.iter().partition(|p| p.name.starts_with("planet"));
    if planets.len() > 1 {
        let distance = |i: usize| {
            let (a, b) = (&planets[i].place, &planets[(i + 1) % planets.len()].place);
            (a.x - b.x).hypot(a.y - b.y)
        };
        let i = (0..planets.len()).min_by(|i, j| distance(*i).total_cmp(&distance(*j))).unwrap();
        planets = vec![planets[i], planets[(i + 1) % planets.len()]];
    }
    let gears: Vec<Round> = others.into_iter().chain(planets.iter().copied()).filter_map(Round::gear).collect();

    for (i, a) in gears.iter().enumerate() {
        for b in &gears[i + 1..] {
            if let Some((s, t)) = a.hits(b) {
                // begin with the hub or shaft
                let ((a, s), (b, t)) = if is_teeth(s) { ((b, t), (a, s)) } else { ((a, s), (b, t)) };
                warn((a, s), (&b.zh, &b.en), (&t.zh, &t.en), smaller);
            }
        }
        for p in &plan.parts {
            match &p.features {
                Features::Ring { .. } => {
                    // neighboring planets are alike
                    if let Some(s) = a.hits_ring(&p.gear, p.place.z).filter(|_| i == 0 || a.zh != gears[i - 1].zh) {
                        warn((a, s), ("內齒輪", "ring"), TEETH, smaller);
                    }
                }
                Features::Rack(bar) => {
                    if let Some(s) = a.hits_rack(&p.gear, bar, a.axis.x - p.place.x, p.place.z) {
                        warn((a, s), ("齒條", "rack"), ("本體", "body"), smaller);
                    }
                }
                Features::External { .. } | Features::Cup(_) => {}
            }
        }
    }

    if let Some(rollers) = &plan.rollers {
        for g in &gears {
            if let Some(s) = g.hits_rollers(rollers) {
                warn((g, s), ("軸承盤", "disc"), ("滾子", "rollers"), smaller);
            }
        }
    }

    let (Some(carrier), Some(planet)) = (plan.carrier(), planets.first()) else { return out };
    let (body, pin) = of_carrier(carrier, planet);
    let farther = ("請加大行星架的軸向間隙或中心孔", "increase carrier.gap or carrier.bore");
    for g in &gears {
        if g.en == "sun"
            && let Some((s, t)) = g.hits(&body)
        {
            warn((g, s), (&body.zh, &body.en), (&t.zh, &t.en), farther);
        }
        if let Some(pin) = &pin
            && (g.en == "sun" || g.axis == pin.axis)
            && let Some((s, t)) = pin.hits(g)
        {
            let fix = if g.en == "sun" {
                smaller
            } else {
                ("請縮小軸銷，或讓行星輪的孔朝行星架貫穿", "make the pins thinner, or let the bore of the planets run through")
            };
            warn((pin, s), (&g.zh, &g.en), (&t.zh, &t.en), fix);
        }
    }
    for p in plan.parts.iter().filter(|p| p.gear.internal) {
        if let Some(s) = body.hits_ring(&p.gear, p.place.z) {
            warn((&body, s), ("內齒輪", "ring"), TEETH, ("請縮小盤徑或加大軸向間隙", "reduce carrier.diameter or increase carrier.gap"));
        }
    }
    out
}
