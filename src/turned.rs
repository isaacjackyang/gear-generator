//! What is turned around an axis: hubs and stepped shafts with their bore, on a gear or on a planet
//! carrier. All of them consist of cylinders one after the other, called sections.

use crate::brep::*;
use crate::calc::in_range;
use crate::geom::*;
use crate::params::*;
use std::f64::consts::PI;

const MAX_ARC_STEP_DEG: f64 = 6.0;

/// Neighboring sections whose radii differ by less [mm] are one cylinder.
pub const SAME_RADIUS: f64 = 1e-3;

/// Material that has to be left around a hole or beside the teeth.
pub fn wall(module: f64) -> f64 {
    (0.1 * module).max(0.2)
}

// ---------------------------------------------------------------------------
// sections

/// Cylinder around the axis, with its names for messages.
#[derive(Clone, Debug)]
pub struct Section {
    pub zh: String,
    pub en: String,
    pub r: f64,
    /// Lower and upper end.
    pub z: [f64; 2],
}

/// Sections one after the other, from a face outwards.
#[derive(Clone, Debug)]
pub struct Stack {
    pub side: Side,
    /// Height of the outer end.
    pub end: f64,
    pub sections: Vec<Section>,
}

impl Stack {
    /// Nothing on the face at the height `z`.
    pub fn new(side: Side, z: f64) -> Stack {
        Stack { side, end: z, sections: Vec::new() }
    }

    pub fn push(&mut self, zh: impl Into<String>, en: impl Into<String>, r: f64, length: f64) {
        let start = self.end;
        self.end += self.side.sign() * length;
        let z = [start.min(self.end), start.max(self.end)];
        self.sections.push(Section { zh: zh.into(), en: en.into(), r, z });
    }

    /// Adds the sections of a shaft. `zh` and `en`: what the shaft is called.
    pub fn push_shaft(&mut self, zh: &str, en: &str, steps: &[ShaftStep]) -> Result<(), String> {
        for (i, step) in steps.iter().enumerate() {
            let (zh, en) = (format!("{zh}第 {} 段", i + 1), format!("{en}[{i}]"));
            let range = limits::MIN_STEP..=limits::MAX_LENGTH;
            in_range(&format!("{zh}直徑"), &format!("{en}.diameter"), step.diameter, range.clone())?;
            in_range(&format!("{zh}長度"), &format!("{en}.length"), step.length, range)?;
            self.push(zh, en, 0.5 * step.diameter, step.length);
        }
        Ok(())
    }

    /// Index of the outer end of a section in its `z`.
    fn far(&self) -> usize {
        (self.side == Side::Right) as usize
    }

    /// Neighbors of the same radius joined.
    pub fn joined(&self) -> Vec<Section> {
        let mut out: Vec<Section> = Vec::new();
        for s in &self.sections {
            match out.last_mut() {
                Some(last) if (last.r - s.r).abs() < SAME_RADIUS => last.z[self.far()] = s.z[self.far()],
                _ => out.push(s.clone()),
            }
        }
        out
    }
}

/// Hubs and shafts on the left and the right side of the teeth of a gear.
pub fn stacks(hubs: &[Hub; 2], shafts: &[Vec<ShaftStep>; 2], face_width: f64) -> Result<[Stack; 2], String> {
    let mut out = [Stack::new(Side::Left, 0.0), Stack::new(Side::Right, face_width)];
    for (i, stack) in out.iter_mut().enumerate() {
        let (zh, en) = [("左", "left"), ("右", "right")][i];
        let hub = &hubs[i];
        if hub.enabled {
            let (zh, en) = (format!("{zh}肩部"), format!("hub_{en}"));
            let range = limits::MIN_STEP..=limits::MAX_LENGTH;
            in_range(&format!("{zh}直徑"), &format!("{en}.diameter"), hub.diameter, range.clone())?;
            in_range(&format!("{zh}厚度"), &format!("{en}.length"), hub.length, range)?;
            stack.push(zh, en, 0.5 * hub.diameter, hub.length);
        }
        stack.push_shaft(&format!("{zh}軸"), &format!("shaft_{en}"), &shafts[i])?;
    }
    Ok(out)
}

// ---------------------------------------------------------------------------
// bores

/// Cross-section of a bore.
#[derive(Clone, Copy, Debug)]
pub enum BoreGeo {
    Round { r: f64 },
    Poly { n: usize, apothem: f64 },
}

impl BoreGeo {
    pub fn new(bore: &Bore) -> BoreGeo {
        let half = 0.5 * bore.size;
        match bore.shape.flats() as usize {
            0 => BoreGeo::Round { r: half },
            n => BoreGeo::Poly { n, apothem: half },
        }
    }

    /// Radius of the circle around it.
    pub fn circumradius(&self) -> f64 {
        match *self {
            BoreGeo::Round { r } => r,
            BoreGeo::Poly { n, apothem } => apothem / (PI / n as f64).cos(),
        }
    }
}

/// Bore of a part.
#[derive(Clone, Copy, Debug)]
pub struct Hole {
    pub geo: BoreGeo,
    /// Lower and upper end.
    pub z: [f64; 2],
    /// Whether it comes out there. A blind hole does so only at one end.
    pub open: [bool; 2],
}

impl Hole {
    /// `ends`: heights of both ends of the part.
    pub fn new(bore: &Bore, ends: [f64; 2]) -> Option<Hole> {
        if !bore.enabled {
            return None;
        }
        let [lo, hi] = ends;
        let (z, open) = match bore.side {
            _ if bore.depth == 0.0 => (ends, [true, true]),
            Side::Left => ([lo, lo + bore.depth], [true, false]),
            Side::Right => ([hi - bore.depth, hi], [false, true]),
        };
        Some(Hole { geo: BoreGeo::new(bore), z, open })
    }

    /// Radius of a shaft that fits in.
    pub fn free_radius(&self) -> f64 {
        match self.geo {
            BoreGeo::Round { r } => r,
            BoreGeo::Poly { apothem, .. } => apothem,
        }
    }

    /// Checked bore of a part. `sections`: the whole part from its left to its right end; the radius
    /// is where the material ends. `en`: name of the bore in the parameters.
    pub fn checked(bore: &Bore, en: &str, sections: &[&Section], wall: f64) -> Result<Option<Hole>, String> {
        let ends = [sections[0].z[0], sections[sections.len() - 1].z[1]];
        let Some(hole) = Hole::new(bore, ends) else { return Ok(None) };
        in_range("心軸孔尺寸", &format!("{en}.size"), bore.size, limits::MIN_STEP..=limits::MAX_LENGTH)?;
        if bore.depth != 0.0 {
            let max = down(ends[1] - ends[0] - wall);
            in_range("盲孔深度", &format!("{en}.depth"), bore.depth, limits::MIN_STEP..=max)
                .map_err(|e| format!("{e}；0 = 貫穿 (0 = through)"))?;
        }
        // the end of a blind hole needs a wall as well
        let reach = |i: usize| if hole.open[i] { 0.0 } else { wall };
        let (lo, hi) = (hole.z[0] - reach(0), hole.z[1] + reach(1));
        let passed = sections.iter().filter(|s| s.z[0] < hi && s.z[1] > lo);
        let Some(narrow) = passed.min_by(|a, b| a.r.total_cmp(&b.r)) else { return Ok(None) };
        let rc = hole.geo.circumradius();
        if rc > narrow.r - wall + ROUNDING {
            let (zh, name, max) = (&narrow.zh, &narrow.en, down(bore.size * (narrow.r - wall) / rc));
            return Err(if max < limits::MIN_STEP {
                format!("{zh}處太細，無法做心軸孔；也可以改用較淺的盲孔 (no room for {en} at the {name}; a blind hole could end before it)")
            } else {
                format!(
                    "心軸孔尺寸 {} mm 太大，{zh}處最多 {max} mm；也可以改用較淺的盲孔 \
                     ({en}.size at most {max} at the {name}; a blind hole could end before it)",
                    bore.size
                )
            });
        }
        Ok(Some(hole))
    }
}

/// Rounded down to a number that people can enter.
pub fn down(v: f64) -> f64 {
    (v * 1000.0 + 1e-6).floor() / 1000.0
}

/// Rounded up to a number that people can enter.
pub fn up(v: f64) -> f64 {
    (v * 1000.0 - 1e-6).ceil() / 1000.0
}

/// Differences below this [mm] come from rounded limits.
pub const ROUNDING: f64 = 1e-6;

/// Rounded to a multiple of `step`, a power of ten.
pub fn rounded(v: f64, step: f64, round: fn(f64) -> f64) -> f64 {
    // fractions of a power of ten are no exact numbers, and 0.1 x 7 is a little more than 0.7
    let whole = |v: f64| if (v - v.round()).abs() < 1e-9 * v.abs().max(1.0) { v.round() } else { round(v) };
    if step < 1.0 { whole(v * (1.0 / step).round()) / (1.0 / step).round() } else { whole(v / step) * step }
}

/// Radius around the axis that the bore, the hubs and the shafts of a part need on its faces.
pub fn middle_of(part: &GearPart) -> f64 {
    let side = |hub: &Hub, shaft: &[ShaftStep]| {
        let diameter = if hub.enabled { hub.diameter } else { shaft.first().map_or(0.0, |s| s.diameter) };
        if diameter > 0.0 { 0.5 * diameter } else { 0.0 }
    };
    let bore = if part.bore.enabled && part.bore.size > 0.0 { BoreGeo::new(&part.bore).circumradius() } else { 0.0 };
    side(&part.hub_left, &part.shaft_left).max(side(&part.hub_right, &part.shaft_right)).max(bore)
}

/// Radius that is free around the axis on a face, and what limits it.
#[derive(Clone, Copy, Debug)]
pub struct Free {
    pub r: f64,
    pub zh: &'static str,
    pub en: &'static str,
}

// ---------------------------------------------------------------------------
// holes on a circle

/// Holes on a circle in a disc.
#[derive(Clone, Copy, Debug)]
pub struct HoleCircle {
    pub count: u32,
    /// Radius of the holes.
    pub hole: f64,
    /// Radius of the circle.
    pub circle: f64,
    /// Direction of the first hole.
    pub first: f64,
}

impl HoleCircle {
    /// Direction from the axis of the disc to a hole.
    pub fn angle(&self, k: u32) -> f64 {
        self.first + 2.0 * PI * k as f64 / self.count as f64
    }

    pub fn center(&self, k: u32) -> V3 {
        let (sin, cos) = self.angle(k).sin_cos();
        v2(self.circle * cos, self.circle * sin)
    }

    /// Adds the walls of the first `count` holes between two heights. Returns their outlines there.
    pub fn walls(&self, s: &mut Solid, count: u32, z: [f64; 2], tol: f64) -> Vec<Opening> {
        let mut out = Vec::new();
        for axis in (0..count).map(|k| self.center(k)) {
            let rings = z.map(|z| circle_ring(s, axis.with_z(z), self.hole, 0.0, tol));
            Cylinder { axis, r: self.hole, alpha: 0.0, outward: false }.between(s, &rings[0], &rings[1], Holes::default(), tol);
            out.extend(z.iter().zip(&rings).map(|(z, ring)| (*z, ring.edges())));
        }
        out
    }
}

/// Ring in the face of a part in which bolt holes can lie.
pub struct BoltSpace<'a> {
    /// Name of the holes in the parameters.
    pub en: &'a str,
    /// Radii of what lies inside and outside of them; 0 if there is nothing in the middle.
    pub inner: f64,
    pub outer: f64,
    /// Where that is.
    pub between: [&'a str; 2],
    /// Material that has to be left around a hole.
    pub wall: f64,
    /// Automatic diameters are multiples of this.
    pub unit: f64,
}

/// Radii of the circle of bolt holes: the smallest one beside what is inside of them, the smallest one on which they do not run
/// into each other, and the largest one.
fn bolt_radii(b: &BoltCircle, at: &BoltSpace) -> [f64; 3] {
    let hole = 0.5 * b.diameter;
    let beside = if at.inner > 0.0 { at.inner + at.wall + hole } else { hole };
    let apart = if b.count > 1 { (hole + 0.5 * at.wall) / (PI / b.count as f64).sin() } else { 0.0 };
    [beside, apart, at.outer - at.wall - hole]
}

/// Smallest and largest diameter of the circle of bolt holes, or nothing if there is no room for them.
pub fn bolt_range(b: &BoltCircle, at: &BoltSpace) -> Option<[f64; 2]> {
    let [beside, apart, largest] = bolt_radii(b, at);
    let range = [beside.max(apart), largest].map(|r| 2.0 * r);
    (range[0] <= range[1] + ROUNDING).then_some(range)
}

/// Checked bolt holes. `advice`: how to get a ring of this width between the inside and the outside.
pub fn bolt_circle(b: &BoltCircle, at: &BoltSpace, advice: impl Fn(f64) -> Option<[String; 2]>) -> Result<HoleCircle, String> {
    let BoltSpace { en, between, wall, unit, .. } = *at;
    in_range("螺栓孔數量", &format!("{en}.count"), b.count, limits::BOLTS)?;
    in_range("螺栓孔直徑", &format!("{en}.diameter"), b.diameter, limits::MIN_STEP..=limits::MAX_LENGTH)?;
    let [beside, _, largest] = bolt_radii(b, at);
    let Some([min, max]) = bolt_range(b, at) else {
        // what fits together with the other dimensions
        let count = (PI / (0.5 * (b.diameter + wall) / largest.max(0.0)).min(1.0).asin() + 1e-9).floor();
        let help = if beside > largest {
            advice(b.diameter + 2.0 * wall)
        } else {
            (count >= 1.0).then(|| [format!("這個直徑最多 {count} 個"), format!("{en}.count at most {count} of this diameter")])
        };
        let [zh, more] = help.unwrap_or_else(|| ["請減小螺栓孔直徑".into(), "use smaller ones".into()]);
        return Err(format!(
            "螺栓孔放不下，{}的位置不夠：{zh} (no room for the bolt holes {}: {more})",
            between[0], between[1]
        ));
    };
    let min = min.min(max);
    let circle = if b.circle_diameter == 0.0 {
        rounded(0.5 * (min + max), unit, f64::round).clamp(min, max)
    } else {
        in_range("螺栓孔節圓直徑", &format!("{en}.circle_diameter"), b.circle_diameter, up(min)..=down(max))
            .map_err(|e| format!("{e}；0 = 自動 (0 = automatic)"))?;
        b.circle_diameter
    };
    Ok(HoleCircle { count: b.count, hole: 0.5 * b.diameter, circle: 0.5 * circle, first: 0.0 })
}

// ---------------------------------------------------------------------------
// circles, polygons, cylinders

pub struct Ring {
    va: usize,
    vb: usize,
    ea: usize,
    eb: usize,
}

impl Ring {
    pub fn edges(&self) -> Vec<OEdge> {
        vec![(self.ea, true), (self.eb, true)]
    }
}

/// Circle around `c`, divided at the angle `alpha`.
pub fn circle_ring(s: &mut Solid, c: V3, r: f64, alpha: f64, tol: f64) -> Ring {
    ring_of(s, c, r, alpha, half_circle(r, tol))
}

/// Number of chords along half of a circle.
pub fn half_circle(r: f64, tol: f64) -> usize {
    arc_segments(r, PI, tol, MAX_ARC_STEP_DEG.to_radians()).max(6)
}

/// The same circle with `n` chords along each half.
fn ring_of(s: &mut Solid, c: V3, r: f64, alpha: f64, n: usize) -> Ring {
    let pt = |a: f64| c + v2(r * a.cos(), r * a.sin());
    let va = s.vertex(pt(alpha));
    let vb = s.vertex(pt(alpha + PI));
    let arc = |a0: f64| -> Vec<V3> { (0..=n).map(|i| pt(a0 + PI * i as f64 / n as f64)).collect() };
    let curve = Curve::Circle { center: c, axis: V3::Z, xdir: V3::X, radius: r };
    let ea = s.edge(curve.clone(), va, vb, arc(alpha));
    let eb = s.edge(curve, vb, va, arc(alpha + PI));
    Ring { va, vb, ea, eb }
}

/// Holes in the two halves of a cylinder.
pub type Holes = [Vec<Vec<OEdge>>; 2];

/// Which half of a cylinder divided at `alpha` a hole in the direction `phi` lies in.
pub fn half_of(phi: f64, alpha: f64) -> usize {
    ((phi - alpha).rem_euclid(2.0 * PI) >= PI) as usize
}

/// Cylinder divided at the angle `alpha`.
#[derive(Clone, Copy)]
pub struct Cylinder {
    /// Position of the axis.
    pub axis: V3,
    pub r: f64,
    pub alpha: f64,
    /// False for the wall of a hole.
    pub outward: bool,
}

impl Cylinder {
    /// Two half-cylinder faces between two rings.
    pub fn between(&self, s: &mut Solid, bot: &Ring, top: &Ring, holes: Holes, tol: f64) {
        let Cylinder { axis, r, alpha, outward } = *self;
        let surface = Surface::Cylinder { origin: axis.with_z(0.0), axis: V3::Z, xdir: V3::X, radius: r };
        let la = s.line(bot.va, top.va);
        let lb = s.line(bot.vb, top.vb);
        let outlines = [
            vec![(bot.ea, true), (lb, true), (top.ea, false), (la, false)],
            vec![(bot.eb, true), (la, true), (top.eb, false), (lb, false)],
        ];
        for (i, (mut outline, holes)) in outlines.into_iter().zip(holes).enumerate() {
            let [below, above] = [outline[0].0, outline[2].0].map(|e| &s.edges[e].poly);
            if holes.is_empty() && below.len() == above.len() {
                let g = below.iter().zip(above).map(|(&p, &q)| vec![p, q]).collect();
                if !outward {
                    outline.reverse();
                    outline.iter_mut().for_each(|e| e.1 = !e.1);
                }
                s.face(surface.clone(), outward, vec![outline], FaceMesh::Grid { g, flip: !outward });
                continue;
            }
            // further points only where holes leave large triangles
            let steiner = if holes.is_empty() { 0.0 } else { 2.0 * r * (1.0 - (tol / r).min(1.0)).acos().max(0.02) };
            let mut loops = vec![outline];
            loops.extend(holes);
            s.face(surface.clone(), outward, loops, FaceMesh::Cyl { theta0: alpha + i as f64 * PI, steiner });
        }
    }
}

/// Adds all faces of a solid of revolution around Z. `profile`: radii and heights of its edges, from the
/// lower to the upper end face.
pub fn revolve(s: &mut Solid, profile: &[(f64, f64)], tol: f64) {
    // the points at both ends of a cone belong together
    let n = half_circle(profile.iter().map(|p| p.0).fold(0.0, f64::max), tol);
    let rings: Vec<Ring> = profile.iter().map(|&(r, z)| ring_of(s, V3::Z * z, r, 0.0, n)).collect();
    let (first, last) = (0, profile.len() - 1);
    flat(s, profile[first].1, false, vec![rings[first].edges()]);
    for (points, rings) in profile.windows(2).zip(rings.windows(2)) {
        let ((r0, z0), (r1, z1)) = (points[0], points[1]);
        if z0 == z1 {
            // what grows wider shows its lower side
            let wider = r1 > r0;
            let outlines = [&rings[wider as usize], &rings[!wider as usize]].map(Ring::edges);
            flat(s, z0, !wider, outlines.to_vec());
        } else if r0 == r1 {
            Cylinder { axis: V3::ZERO, r: r0, alpha: 0.0, outward: true }.between(s, &rings[0], &rings[1], Holes::default(), tol);
        } else {
            let half_angle = ((r1 - r0).abs() / (z1 - z0)).atan();
            let (z, axis, radius) = if r1 > r0 { (z0, V3::Z, r0) } else { (z1, -V3::Z, r1) };
            let surface = Surface::Cone { origin: V3::Z * z, axis, xdir: V3::X, radius, half_angle };
            let (a, b) = (&rings[0], &rings[1]);
            let (la, lb) = (s.line(a.va, b.va), s.line(a.vb, b.vb));
            for (below, above, begin, end) in [(a.ea, b.ea, la, lb), (a.eb, b.eb, lb, la)] {
                let g = s.edges[below].poly.iter().zip(&s.edges[above].poly).map(|(&p, &q)| vec![p, q]).collect();
                let outline = vec![(below, true), (end, true), (above, false), (begin, false)];
                s.face(surface.clone(), true, vec![outline], FaceMesh::Grid { g, flip: false });
            }
        }
    }
    flat(s, profile[last].1, true, vec![rings[last].edges()]);
}

struct PolyRing {
    /// corner vertices; flat k runs from corner k to corner k+1
    v: Vec<usize>,
    /// edge k: corner k -> corner k+1
    e: Vec<usize>,
}

fn polygon_ring(s: &mut Solid, z: f64, nsides: usize, apothem: f64) -> PolyRing {
    let rc = apothem / (PI / nsides as f64).cos();
    let v: Vec<usize> = (0..nsides)
        .map(|k| {
            let a = 2.0 * PI * k as f64 / nsides as f64 - PI / nsides as f64;
            s.vertex(v3(rc * a.cos(), rc * a.sin(), z))
        })
        .collect();
    let e = (0..nsides).map(|k| s.line(v[k], v[(k + 1) % nsides])).collect();
    PolyRing { v, e }
}

/// Plane at the height `z` whose outer side is above or below it.
pub fn plane(z: f64, up: bool) -> Surface {
    Surface::Plane { origin: v3(0.0, 0.0, z), normal: if up { V3::Z } else { -V3::Z }, xdir: V3::X }
}

/// Plane face at the height `z`.
pub fn flat(s: &mut Solid, z: f64, up: bool, loops: Vec<Vec<OEdge>>) {
    s.face(plane(z, up), true, loops, FaceMesh::Planar);
}

// ---------------------------------------------------------------------------
// faces of the sections and the bore

/// Hole in a plane face: the height of the face and the outline.
pub type Opening = (f64, Vec<OEdge>);

/// Outlines of the openings in the plane at the height `z`.
pub fn openings_at(openings: &[Opening], z: f64) -> impl Iterator<Item = Vec<OEdge>> + '_ {
    openings.iter().filter(move |o| o.0 == z).map(|o| o.1.clone())
}

impl Stack {
    /// Adds the outside of all sections with the faces between them and at the outer end. What is
    /// left is the face at the height `z` on which they stand: this returns the outline of the
    /// first section on it. `holes`: radial holes in the section with this index.
    pub fn build(
        &self,
        s: &mut Solid,
        z: f64,
        openings: &[Opening],
        mut holes: impl FnMut(&Section) -> Holes,
        alpha: f64,
        tol: f64,
    ) -> Option<Vec<OEdge>> {
        let sections = self.joined();
        let far = self.far();
        let outwards = self.side == Side::Right;
        // from the first section to the outer end
        let mut start = circle_ring(s, V3::Z * z, sections.first()?.r, alpha, tol);
        let outline = start.edges();
        for (i, section) in sections.iter().enumerate() {
            let z = section.z[far];
            let end = circle_ring(s, V3::Z * z, section.r, alpha, tol);
            let (bot, top) = if outwards { (&start, &end) } else { (&end, &start) };
            let cylinder = Cylinder { axis: V3::ZERO, r: section.r, alpha, outward: true };
            cylinder.between(s, bot, top, holes(section), tol);
            let mut loops = vec![end.edges()];
            let mut faces_outwards = true;
            if let Some(next) = sections.get(i + 1) {
                start = circle_ring(s, V3::Z * z, next.r, alpha, tol);
                loops.push(start.edges());
                if next.r > section.r {
                    loops.swap(0, 1);
                    faces_outwards = false;
                }
            }
            loops.extend(openings_at(openings, z));
            flat(s, z, outwards == faces_outwards, loops);
        }
        Some(outline)
    }
}

/// Outlines of a bore at its lower and upper end.
enum Rims {
    Round([Ring; 2]),
    Poly([PolyRing; 2]),
}

/// Edges of a bore, before its faces are added.
pub struct BoreFaces {
    hole: Hole,
    rims: Rims,
}

impl BoreFaces {
    pub fn new(s: &mut Solid, hole: Hole, alpha: f64, tol: f64) -> BoreFaces {
        let rims = match hole.geo {
            BoreGeo::Round { r } => Rims::Round(hole.z.map(|z| circle_ring(s, V3::Z * z, r, alpha, tol))),
            BoreGeo::Poly { n, apothem } => Rims::Poly(hole.z.map(|z| polygon_ring(s, z, n, apothem))),
        };
        BoreFaces { hole, rims }
    }

    fn rim(&self, i: usize) -> Vec<OEdge> {
        match &self.rims {
            Rims::Round(r) => r[i].edges(),
            Rims::Poly(p) => p[i].e.iter().map(|&e| (e, true)).collect(),
        }
    }

    /// Where the bore comes out.
    pub fn openings(&self) -> Vec<Opening> {
        (0..2).filter(|i| self.hole.open[*i]).map(|i| (self.hole.z[i], self.rim(i))).collect()
    }

    /// Adds the wall of the bore and the end of a blind one. `holes`: radial holes with their
    /// direction and the flat of a polygon in which they lie.
    pub fn build(self, s: &mut Solid, holes: Vec<(f64, usize, Vec<OEdge>)>, alpha: f64, tol: f64) {
        for i in 0..2 {
            if !self.hole.open[i] {
                flat(s, self.hole.z[i], i == 0, vec![self.rim(i)]);
            }
        }
        match (self.rims, self.hole.geo) {
            (Rims::Round([bot, top]), BoreGeo::Round { r }) => {
                let mut halves = Holes::default();
                for (phi, _, outline) in holes {
                    halves[half_of(phi, alpha)].push(outline);
                }
                Cylinder { axis: V3::ZERO, r, alpha, outward: false }.between(s, &bot, &top, halves, tol);
            }
            (Rims::Poly([bot, top]), BoreGeo::Poly { n, .. }) => {
                let lines: Vec<usize> = (0..n).map(|k| s.line(bot.v[k], top.v[k])).collect();
                for k in 0..n {
                    let kn = (k + 1) % n;
                    let mut loops = vec![vec![(bot.e[k], true), (lines[kn], true), (top.e[k], false), (lines[k], false)]];
                    loops.extend(holes.iter().filter(|h| h.1 == k).map(|h| h.2.clone()));
                    let (sin, cos) = (2.0 * PI * k as f64 / n as f64).sin_cos();
                    let origin = s.vertices[bot.v[k]];
                    let xdir = (s.vertices[bot.v[kn]] - origin).normalized();
                    s.face(Surface::Plane { origin, normal: v3(-cos, -sin, 0.0), xdir }, true, loops, FaceMesh::Planar);
                }
            }
            _ => unreachable!("the rims have the shape of the bore"),
        }
    }
}
