//! Racks: a bar with straight teeth, the counterpart of a gear with an infinite radius.
//!
//! Own frame of a rack: X along the bar with 0 in its middle, Y from the back to the tooth tips
//! with 0 on the pitch line, Z from the left to the right face.
//!
//! The toothed side is divided into cells, one for every surface. Seen along Y their borders are
//! straight or run along the levels, so the cells of helical teeth can simply be cut off where
//! they reach beyond the ends of the bar. The rest of the bar is made of planes.

use crate::brep::*;
use crate::bspline::*;
use crate::calc::{in_range, GearGeom};
use crate::geom::*;
use crate::params::*;
use crate::profile::{steps, CutterTooth};
use crate::turned::{down, up};
use std::collections::HashMap;
use std::f64::consts::PI;

/// Accuracy of curves that approximate an intersection or a parallel curve.
const FIT: f64 = 2e-8;

/// The bar below the teeth.
#[derive(Clone, Debug)]
pub struct Bar {
    pub length: f64,
    /// Y of the back.
    pub back: f64,
    /// Lower part of the left and the right side, where it differs from the face of the teeth.
    pub sides: [Option<Step>; 2],
}

/// Shoulder or recess along the lower part of a side.
#[derive(Clone, Copy, Debug)]
pub struct Step {
    /// Height above the back.
    pub height: f64,
    /// How far it stands out; negative for a recess.
    pub out: f64,
}

impl Step {
    /// The step of a side, if it has one.
    pub fn new(side: &RackSide) -> Option<Step> {
        let out = match side.shape {
            SideShape::None => return None,
            SideShape::Shoulder => side.depth,
            SideShape::Recess => -side.depth,
        };
        Some(Step { height: side.height, out })
    }
}

/// What the lower part of a rack allows.
pub struct BarLimits {
    /// Smallest height from the back to the tips.
    pub height: f64,
    /// Largest height of a shoulder or a recess on the left and the right side.
    pub step: [f64; 2],
    /// Largest depth of all recesses together.
    pub recess: f64,
}

impl Bar {
    /// X of both ends.
    pub fn ends(&self) -> [f64; 2] {
        [-0.5 * self.length, 0.5 * self.length]
    }

    /// Y of the back.
    fn back(g: &GearGeom, rack: &RackPart) -> f64 {
        if rack.height > 0.0 { g.ra - rack.height } else { g.rf - 3.0 * g.mn }
    }

    pub fn limits(g: &GearGeom, rack: &RackPart) -> BarLimits {
        // rounded to the safe side, because people will enter these numbers
        // material that has to be left, as for the hubs of a gear
        let margin = (0.1 * g.mn).max(0.2);
        let roots = g.end_root();
        BarLimits {
            height: up(g.ra - roots[0].min(roots[1]) + 0.5 * g.mn),
            step: roots.map(|root| down(root - margin - Bar::back(g, rack))),
            recess: down(g.face_width - margin),
        }
    }

    pub fn new(g: &GearGeom, rack: &RackPart, length: f64) -> Result<Bar, String> {
        let max = Bar::limits(g, rack);
        if rack.height != 0.0 {
            in_range("齒條總高", "rack.height", rack.height, max.height..=limits::MAX_LENGTH)?;
        }
        for (i, (side, zh, en)) in [(&rack.left, "左側", "rack.left"), (&rack.right, "右側", "rack.right")].into_iter().enumerate() {
            let what = match side.shape {
                SideShape::None => continue,
                SideShape::Shoulder => "肩部",
                SideShape::Recess => "凹入",
            };
            if max.step[i] < limits::MIN_STEP {
                return Err(format!("齒條在齒根以下太薄，放不下{zh}{what}，請加大齒條總高 (rack too low for {en}; increase rack.height)"));
            }
            in_range(&format!("{zh}{what}高度"), &format!("{en}.height"), side.height, limits::MIN_STEP..=max.step[i])?;
            in_range(&format!("{zh}{what}深度"), &format!("{en}.depth"), side.depth, limits::MIN_STEP..=limits::MAX_LENGTH)?;
        }
        let sides = [&rack.left, &rack.right].map(Step::new);
        let recessed: f64 = sides.iter().flatten().map(|s| (-s.out).max(0.0)).sum();
        let recessed = (recessed * 1e6).round() / 1e6;
        if recessed > max.recess.max(0.0) {
            return Err(format!(
                "齒條下半部凹入太深，左右合計 {recessed} mm，最多 {} mm (recesses of the rack too deep, at most {} mm together)",
                max.recess.max(0.0),
                max.recess.max(0.0)
            ));
        }
        Ok(Bar { length, back: Bar::back(g, rack), sides })
    }

    /// Corners (z, y) of the cross-section below the teeth, from the left face around the back to
    /// the right face.
    pub fn section(&self, face_width: f64) -> Vec<(f64, f64)> {
        let side = |i: usize| {
            let (face, outwards) = if i == 0 { (0.0, -1.0) } else { (face_width, 1.0) };
            match self.sides[i] {
                Some(step) => {
                    let (z, y) = (face + outwards * step.out, self.back + step.height);
                    vec![(face, y), (z, y), (z, self.back)]
                }
                None => vec![(face, self.back)],
            }
        };
        let mut corners = side(0);
        corners.extend(side(1).into_iter().rev());
        corners
    }
}

/// X of the middle of a tooth space at the height `z`. The others follow at multiples of the pitch.
pub fn space_middle(g: &GearGeom, z: f64) -> f64 {
    // the bar ends in tooth spaces, so there is a tooth in the middle if their number is odd
    let middle = if g.z % 2 == 0 { 0.0 } else { 0.5 * PI * g.mt };
    let z = if g.herringbone { z.min(g.face_width - z) } else { z };
    // a right hand tooth leans to the right for someone who looks at the teeth, that is to -X
    g.offset + middle - g.hand * g.beta.tan() * (z - 0.5 * g.face_width)
}

// ---------------------------------------------------------------------------
// transverse section

/// Fillet on the right side of a tooth space.
#[derive(Clone, Debug)]
struct Fillet {
    center: V3,
    /// Radius in the normal section. In the transverse section it is an ellipse, longer by
    /// `stretch` along X.
    rho: f64,
    stretch: f64,
    /// Angle from the bottom to the flank.
    end: f64,
    /// Distance of the parallel curve inside the material.
    inside: f64,
}

impl Fillet {
    fn at(&self, angle: f64) -> V3 {
        let (s, c) = angle.sin_cos();
        let normal = v2(s, -c * self.stretch).normalized();
        self.center + v2(self.rho * self.stretch * s, -self.rho * c) + normal * self.inside
    }
}

/// Outline of the teeth in a transverse section, or a parallel curve inside the material.
/// X = 0 is the middle of a tooth space.
#[derive(Clone, Debug)]
pub struct RackOutline {
    pub pitch: f64,
    /// Right side of a tooth space: end of the root line, start of the flank, tip.
    /// Without a fillet the first two are the same.
    corners: [V3; 3],
    fillet: Option<Fillet>,
}

#[derive(Clone, Copy, Debug, PartialEq)]
enum Part {
    Root,
    Fillet,
    Flank,
    Tip,
}

impl RackOutline {
    /// Outline at the distance `inside` from the surface of the teeth.
    pub fn new(g: &GearGeom, inside: f64) -> Result<Self, String> {
        let space = CutterTooth::new(g)?;
        let stretch = 1.0 / g.beta.cos();
        let flank = |y: f64| v2(space.half * stretch + y * g.alpha_t.tan() + inside / g.alpha_t.cos(), y);
        let fillet = (space.rho > 1e-3 * g.mn).then(|| Fillet {
            center: v2(space.offset * stretch, -space.depth),
            rho: space.rho,
            stretch,
            end: PI / 2.0 - g.alpha_n,
            inside,
        });
        let (tip, root) = (flank(g.ra - inside), flank(g.rf - inside));
        let corners = fillet.as_ref().map_or([root, root, tip], |f| [f.at(0.0), f.at(f.end), tip]);
        Ok(RackOutline { pitch: PI * g.mt, corners, fillet })
    }

    /// Y where the straight flanks begin.
    pub fn form(&self) -> f64 {
        self.corners[1].y
    }

    /// Width of the flat root of a tooth space.
    pub fn root_width(&self) -> f64 {
        2.0 * self.corners[0].x
    }

    /// Half width of a tooth at the height `y` of its flanks.
    pub fn half_tooth(&self, y: f64) -> f64 {
        let (a, b) = (self.corners[1], self.corners[2]);
        0.5 * self.pitch - (a.x + (b.x - a.x) * (y - a.y) / (b.y - a.y))
    }

    /// Half width of the tips.
    pub fn half_tip(&self) -> f64 {
        0.5 * self.pitch - self.corners[2].x
    }

    /// Segments per tooth.
    fn count(&self) -> i64 {
        if self.fillet.is_some() { 6 } else { 4 }
    }

    /// Number of the tooth that a segment belongs to. Its segments begin with the root line in the
    /// tooth space on its left side.
    fn tooth(&self, segment: i64) -> i64 {
        segment.div_euclid(self.count())
    }

    /// What a segment is, and whether it lies on the left side of its tooth.
    fn part(&self, segment: i64) -> (Part, bool) {
        let k = segment.rem_euclid(self.count());
        let parts: &[Part] = match self.fillet {
            Some(_) => &[Part::Root, Part::Fillet, Part::Flank, Part::Tip, Part::Flank, Part::Fillet],
            None => &[Part::Root, Part::Flank, Part::Tip, Part::Flank],
        };
        (parts[k as usize], k < self.count() / 2)
    }

    /// Start of a segment, which is the end of the one before.
    fn corner(&self, segment: i64) -> V3 {
        let k = segment.rem_euclid(self.count()) as usize;
        let at = self.tooth(segment) as f64 * self.pitch;
        let right = if self.fillet.is_some() { &self.corners[..] } else { &self.corners[1..] };
        let n = right.len();
        match k {
            // left end of the root line, right side of the tooth space, left side of the next one
            0 => v2(at - right[0].x, right[0].y),
            k if k <= n => v2(at + right[k - 1].x, right[k - 1].y),
            k => v2(at + self.pitch - right[2 * n - k].x, right[2 * n - k].y),
        }
    }

    /// Point of a segment, from its left (0) to its right end (1).
    fn at(&self, segment: i64, t: f64) -> V3 {
        let at = self.tooth(segment) as f64 * self.pitch;
        match (&self.fillet, self.part(segment)) {
            (Some(f), (Part::Fillet, true)) => v2(at, 0.0) + f.at(t * f.end),
            (Some(f), (Part::Fillet, false)) => {
                let p = f.at((1.0 - t) * f.end);
                v2(at + self.pitch - p.x, p.y)
            }
            _ => self.corner(segment).lerp(self.corner(segment + 1), t),
        }
    }

    /// Center of a fillet.
    fn center(&self, segment: i64) -> V3 {
        let c = self.fillet.as_ref().map_or(V3::ZERO, |f| f.center);
        let at = self.tooth(segment) as f64 * self.pitch;
        v2(if self.part(segment).1 { at + c.x } else { at + self.pitch - c.x }, c.y)
    }

    /// Mesh segments along a fillet.
    fn arcs(&self, tol: f64) -> usize {
        self.fillet.as_ref().map_or(1, |f| arc_segments((f.rho + f.inside) * f.stretch, f.end, tol, 6f64.to_radians()))
    }

    /// Points from `x0` to `x1`.
    pub fn line(&self, x0: f64, x1: f64, tol: f64) -> Vec<V3> {
        let tooth = |x: f64| (x / self.pitch).floor() as i64;
        let arcs = self.arcs(tol);
        let mut points = Vec::new();
        for segment in (tooth(x0) - 1) * self.count()..(tooth(x1) + 2) * self.count() {
            let n = if self.part(segment).0 == Part::Fillet { arcs } else { 1 };
            points.extend(steps(n).into_iter().take(n).map(|t| self.at(segment, t)));
        }
        let end = |x: f64| {
            let i = points.partition_point(|p| p.x <= x);
            let (a, b) = (points[i - 1], points[i]);
            v2(x, a.lerp(b, (x - a.x) / (b.x - a.x)).y)
        };
        let mut out = vec![end(x0)];
        out.extend(points.iter().filter(|p| p.x > x0 && p.x < x1));
        out.push(end(x1));
        out
    }
}

/// Largest chamfer that the teeth of a rack allow, 0 if there is none.
pub fn max_chamfer(g: &GearGeom, edges: ChamferEdges) -> f64 {
    let Ok(outline) = RackOutline::new(g, 0.0) else { return 0.0 };
    let flank = g.ra - outline.form() - 0.05 * g.mn;
    let max = match edges {
        // the bevel ends on the flanks
        ChamferEdges::Tip => flank,
        ChamferEdges::Profile => {
            let (sin, cos) = g.alpha_t.sin_cos();
            ((outline.half_tip() - 0.025 * g.mn) * cos).min(flank) / (1.0 - sin)
        }
    };
    max.max(0.0)
}

// ---------------------------------------------------------------------------
// division of the toothed side into cells

/// Transverse section at which the surfaces change.
struct Level {
    z: f64,
    /// X of the middle of a tooth space.
    x: f64,
    /// End face with a chamfer along the whole outline, which leaves the parallel curve.
    parallel: bool,
    /// End face with a chamfer at the tips: direction along Z into the rack, otherwise 0.
    tip_cut: f64,
}

/// Points of the division that belong to a corner of the outline.
#[derive(Clone, Copy, PartialEq, Eq, Hash)]
enum Spot {
    Corner,
    /// Tip where the bevel begins.
    Tip,
    /// Flank below it, on the end face.
    Flank,
}

/// Side of a cell.
#[derive(Clone, Copy, PartialEq)]
enum Border {
    Straight,
    /// Along a fillet in the section of this level.
    Fillet(usize),
    /// At an end of the bar.
    End,
}

/// Corner of a cell with the border to the next one.
#[derive(Clone, Copy)]
struct Corner {
    point: usize,
    /// Position on the fillet from left to right, only for the cells of fillets.
    t: f64,
    border: Border,
}

struct Cell {
    segment: i64,
    /// Lower level. The upper one follows.
    level: usize,
    /// Outward normal of a plane; nothing for fillets.
    normal: Option<V3>,
    /// Seen with X to the right and Z upwards the corners run counter-clockwise.
    corners: Vec<Corner>,
}

struct Division<'a> {
    g: &'a GearGeom,
    real: RackOutline,
    parallel: RackOutline,
    levels: Vec<Level>,
    points: Vec<V3>,
    known: HashMap<(usize, i64, Spot), usize>,
    /// Points at the ends of the bar, on the way from one point to another.
    crossings: HashMap<(usize, usize, usize), (usize, f64)>,
    /// Positions on the fillets where something meets an end of the bar.
    cuts: HashMap<i64, Vec<f64>>,
}

impl<'a> Division<'a> {
    fn new(g: &'a GearGeom) -> Result<Self, String> {
        let sizes = g.chamfer.sizes();
        let whole = g.chamfer.edges == ChamferEdges::Profile;
        let level = |z: f64, end: Option<usize>| {
            let cut = end.is_some_and(|i| sizes[i] > 0.0);
            let inwards = if end == Some(0) { 1.0 } else { -1.0 };
            Level { z, x: space_middle(g, z), parallel: cut && whole, tip_cut: if cut && !whole { inwards } else { 0.0 } }
        };
        let mut levels = vec![level(0.0, Some(0))];
        if whole && sizes[0] > 0.0 {
            levels.push(level(sizes[0], None));
        }
        if g.herringbone {
            levels.push(level(0.5 * g.face_width, None));
        }
        if whole && sizes[1] > 0.0 {
            levels.push(level(g.face_width - sizes[1], None));
        }
        levels.push(level(g.face_width, Some(1)));
        let inside = if levels.iter().any(|l| l.parallel) { g.chamfer.size } else { 0.0 };
        Ok(Division {
            g,
            real: RackOutline::new(g, 0.0)?,
            parallel: RackOutline::new(g, inside)?,
            levels,
            points: Vec::new(),
            known: HashMap::new(),
            crossings: HashMap::new(),
            cuts: HashMap::new(),
        })
    }

    fn outline(&self, level: usize) -> &RackOutline {
        if self.levels[level].parallel { &self.parallel } else { &self.real }
    }

    fn point(&mut self, p: V3) -> usize {
        self.points.push(p);
        self.points.len() - 1
    }

    fn spot(&mut self, level: usize, corner: i64, spot: Spot) -> usize {
        if let Some(p) = self.known.get(&(level, corner, spot)) {
            return *p;
        }
        let (l, size) = (&self.levels[level], self.g.chamfer.size);
        let at = self.outline(level).corner(corner);
        let p = match spot {
            Spot::Corner => v3(at.x + l.x, at.y, l.z),
            Spot::Tip => {
                let z = l.z + l.tip_cut * size;
                v3(at.x + space_middle(self.g, z), at.y, z)
            }
            Spot::Flank => {
                // the flank in front of a tip leads up to it from the left
                let side = if self.real.part(corner).0 == Part::Tip { -1.0 } else { 1.0 };
                v3(at.x + side * size * self.g.alpha_t.tan() + l.x, at.y - size, l.z)
            }
        };
        let i = self.point(p);
        self.known.insert((level, corner, spot), i);
        i
    }

    /// The cells of one segment of the outline.
    fn cells(&mut self, segment: i64) -> Vec<Cell> {
        let (part, up) = self.real.part(segment);
        let (left, right) = (segment, segment + 1);
        let last = self.levels.len() - 1;
        let mut out = Vec::new();
        for level in 0..last {
            // points of the cell in both sections, from left to right
            let [below, above] = [level, level + 1].map(|level| {
                let cut = self.levels[level].tip_cut != 0.0;
                let spots: &[(i64, Spot)] = match part {
                    Part::Tip if cut => &[(left, Spot::Tip), (right, Spot::Tip)],
                    Part::Flank if cut && up => &[(left, Spot::Corner), (right, Spot::Flank), (right, Spot::Tip)],
                    Part::Flank if cut => &[(left, Spot::Tip), (left, Spot::Flank), (right, Spot::Corner)],
                    _ => &[(left, Spot::Corner), (right, Spot::Corner)],
                };
                spots.iter().map(|&(corner, spot)| self.spot(level, corner, spot)).collect::<Vec<_>>()
            });
            let border = |level| if part == Part::Fillet { Border::Fillet(level) } else { Border::Straight };
            let mut corners = Vec::new();
            for (line, level, back) in [(below, level, false), (above, level + 1, true)] {
                let n = line.len();
                for i in 0..n {
                    let k = if back { n - 1 - i } else { i };
                    let border = if i + 1 < n { border(level) } else { Border::Straight };
                    corners.push(Corner { point: line[k], t: k as f64 / (n - 1) as f64, border });
                }
            }
            out.push(self.cell(segment, level, part == Part::Fillet, corners));
        }
        // bevels at the tips
        if part == Part::Tip {
            for (level, [below, above]) in [(0, [Spot::Flank, Spot::Tip]), (last, [Spot::Tip, Spot::Flank])] {
                if self.levels[level].tip_cut != 0.0 {
                    let corners = [(left, below), (right, below), (right, above), (left, above)].map(|(corner, spot)| Corner {
                        point: self.spot(level, corner, spot),
                        t: 0.0,
                        border: Border::Straight,
                    });
                    out.push(self.cell(segment, level.min(last - 1), false, corners.into()));
                }
            }
        }
        out
    }

    fn cell(&self, segment: i64, level: usize, curved: bool, corners: Vec<Corner>) -> Cell {
        let p = |i: usize| self.points[corners[i].point];
        let downwards = (1..corners.len() - 1).fold(V3::ZERO, |sum, i| sum + (p(i) - p(0)).cross(p(i + 1) - p(0)));
        Cell { segment, level, normal: (!curved).then(|| -downwards.normalized()), corners }
    }

    /// Point in the section of a level.
    fn on_level(&self, level: usize, segment: i64, t: f64) -> V3 {
        let l = &self.levels[level];
        self.outline(level).at(segment, t) + v3(l.x, 0.0, l.z)
    }

    /// Point above the position `t` of a fillet where the surface between two levels reaches `x`.
    fn on_end(&self, level: usize, segment: i64, t: f64, x: f64) -> V3 {
        let (a, b) = (self.on_level(level, segment, t), self.on_level(level + 1, segment, t));
        let p = a.lerp(b, (x - a.x) / (b.x - a.x));
        v3(x, p.y, p.z)
    }

    /// Where the border between two corners reaches an end of the bar, and its position on a fillet.
    fn crossing(&mut self, segment: i64, a: Corner, b: Corner, end: usize, x: f64) -> (usize, f64) {
        let key = (a.point.min(b.point), a.point.max(b.point), end);
        if let Some(&(point, t)) = self.crossings.get(&key) {
            // the neighbor of a fillet stores no useful position for the line between them
            return (point, if a.t == b.t { a.t } else { t });
        }
        let (t, p) = match a.border {
            Border::Fillet(level) => {
                let (mut lo, mut hi) = (a.t.min(b.t), a.t.max(b.t));
                for _ in 0..60 {
                    let mid = 0.5 * (lo + hi);
                    if self.on_level(level, segment, mid).x < x { lo = mid } else { hi = mid }
                }
                let t = 0.5 * (lo + hi);
                let p = self.on_level(level, segment, t);
                // cuts at different levels can meet the same position
                let cuts = self.cuts.entry(segment).or_default();
                let t = cuts.iter().copied().find(|c| (c - t).abs() < 1e-5).unwrap_or(t);
                if !cuts.contains(&t) {
                    cuts.push(t);
                }
                (t, p)
            }
            _ => {
                let (p, q) = (self.points[key.0], self.points[key.1]);
                (a.t, p.lerp(q, (x - p.x) / (q.x - p.x)))
            }
        };
        let point = self.point(v3(x, p.y, p.z));
        self.crossings.insert(key, (point, t));
        (point, t)
    }

    /// Cuts off what lies beyond an end of the bar.
    fn cut(&mut self, cell: &mut Cell, end: usize, x: f64) {
        let n = cell.corners.len();
        let mut out = Vec::with_capacity(n + 2);
        for i in 0..n {
            let (a, b) = (cell.corners[i], cell.corners[(i + 1) % n]);
            let [from, to] = [a, b].map(|c| if end == 0 { self.points[c.point].x > x } else { self.points[c.point].x < x });
            if from {
                out.push(a);
            }
            if from != to {
                let (point, t) = self.crossing(cell.segment, a, b, end, x);
                out.push(Corner { point, t, border: if from { Border::End } else { a.border } });
            }
        }
        cell.corners = out;
    }
}

/// `GearGeom::offset` for a bar of the given length, so that no corner of a cell lies close to an
/// end.
pub fn tooth_offset(g: &GearGeom, length: f64) -> Result<f64, String> {
    let mut d = Division::new(g)?;
    for segment in 0..d.real.count() {
        d.cells(segment);
    }
    let pitch = d.real.pitch;
    // oblique borders would leave tiny pieces beside a corner
    let enough = if g.beta > 0.0 { 0.04 } else { 0.005 } * g.mn;
    let clearance = |offset: f64| {
        let distances = d.points.iter().flat_map(|p| [-0.5, 0.5].map(|end| (p.x + offset - end * length).rem_euclid(pitch)));
        distances.map(|d| d.min(pitch - d)).fold(f64::MAX, f64::min)
    };
    let mut best = (0.0, 0.0);
    for i in 0..=60 {
        // further and further to both sides
        let offset = 0.01 * g.mn * ((i + 1) / 2) as f64 * if i % 2 == 0 { 1.0 } else { -1.0 };
        let c = clearance(offset);
        if c > best.0 {
            best = (c, offset);
        }
        if c > enough {
            break;
        }
    }
    Ok(best.1)
}

// ---------------------------------------------------------------------------
// solid

struct Builder<'a> {
    d: Division<'a>,
    s: &'a mut Solid,
    /// Vertices of the points that are left.
    vertices: HashMap<usize, usize>,
    /// Edges between two vertices.
    edges: HashMap<(usize, usize), usize>,
    /// How often each edge is used.
    uses: HashMap<usize, u32>,
    /// Positions of the mesh points along every fillet.
    samples: HashMap<i64, Vec<f64>>,
    /// Fillets of one tooth in a transverse section, on an end face with a chamfer along the
    /// outline and everywhere else. Both curves have the same knots.
    fillets: HashMap<i64, [BSpline; 2]>,
}

impl Builder<'_> {
    fn vertex(&mut self, point: usize) -> usize {
        let p = self.d.points[point];
        *self.vertices.entry(point).or_insert_with(|| self.s.vertex(p))
    }

    /// Mesh points from `a` to `b` along a fillet.
    fn poly(&self, segment: i64, a: f64, b: f64, at: impl Fn(f64) -> V3) -> Vec<V3> {
        let range = a.min(b)..=a.max(b);
        let mut out: Vec<V3> = self.samples[&segment].iter().filter(|t| range.contains(t)).map(|t| at(*t)).collect();
        if a > b {
            out.reverse();
        }
        out
    }

    /// The edge from corner `k` of a cell to the next one.
    fn edge(&mut self, cell: &Cell, k: usize) -> OEdge {
        let (a, b) = (cell.corners[k], cell.corners[(k + 1) % cell.corners.len()]);
        let (va, vb) = (self.vertex(a.point), self.vertex(b.point));
        let key = (va.min(vb), va.max(vb));
        if let Some(&e) = self.edges.get(&key) {
            *self.uses.entry(e).or_default() += 1;
            return (e, self.s.edges[e].v0 == va);
        }
        let segment = cell.segment;
        let e = match a.border {
            Border::Fillet(level) => {
                // from left to right
                let ((a, va), (b, vb)) = if a.t < b.t { ((a.t, va), (b.t, vb)) } else { ((b.t, vb), (a.t, va)) };
                let poly = self.poly(segment, a, b, |t| self.d.on_level(level, segment, t));
                let curve = self.section(level, segment, [a, b], [va, vb]);
                self.s.edge(curve, va, vb, poly)
            }
            Border::End if cell.normal.is_none() && a.t != b.t => {
                let x = self.d.points[a.point].x;
                let poly = self.poly(segment, a.t, b.t, |t| self.d.on_end(cell.level, segment, t, x));
                let curve = self.end_section(cell, [a.t, b.t], [va, vb]);
                self.s.edge(curve, va, vb, poly)
            }
            _ => self.s.line(va, vb),
        };
        self.edges.insert(key, e);
        self.uses.insert(e, 1);
        (e, self.s.edges[e].v0 == va)
    }

    /// Lets a curve begin and end exactly at its vertices.
    fn between(&self, mut c: BSpline, [v0, v1]: [usize; 2]) -> Curve {
        c.ctrl[0] = self.s.vertices[v0];
        *c.ctrl.last_mut().unwrap() = self.s.vertices[v1];
        Curve::BSpline(c)
    }

    /// Fillet in the section of a level, from left to right.
    fn section(&self, level: usize, segment: i64, [a, b]: [f64; 2], ends: [usize; 2]) -> Curve {
        let outline = self.d.outline(level);
        if let Some(f) = outline.fillet.as_ref().filter(|f| f.stretch == 1.0) {
            let l = &self.d.levels[level];
            let center = outline.center(segment) + v3(l.x, 0.0, l.z);
            return Curve::Circle { center, axis: V3::Z, xdir: V3::X, radius: f.rho + f.inside };
        }
        self.between(self.fillet(level, segment).part(a, b), ends)
    }

    /// Whole fillet in the section of a level.
    fn fillet(&self, level: usize, segment: i64) -> BSpline {
        let [parallel, real] = &self.fillets[&segment.rem_euclid(self.d.real.count())];
        let l = &self.d.levels[level];
        let x = self.d.real.tooth(segment) as f64 * self.d.real.pitch + l.x;
        (if l.parallel { parallel } else { real }).map(|p| p + v3(x, 0.0, l.z))
    }

    /// Fillet surface at an end of the bar, between two positions.
    fn end_section(&self, cell: &Cell, [a, b]: [f64; 2], ends: [usize; 2]) -> Curve {
        let x = self.s.vertices[ends[0]].x;
        let c = BSpline::fit_fn(|t| self.d.on_end(cell.level, cell.segment, a + (b - a) * t, x), FIT);
        self.between(c, ends)
    }

    fn fillet_surface(&self, cell: &Cell) -> Surface {
        let (level, segment) = (cell.level, cell.segment);
        let (lo, hi) = (&self.d.levels[level], &self.d.levels[level + 1]);
        if lo.parallel || hi.parallel {
            let (below, above) = (self.fillet(level, segment), self.fillet(level + 1, segment));
            return Surface::BSpline(BSplineSurface {
                du: below.degree,
                dv: 1,
                ku: below.knots.clone(),
                kv: vec![0.0, 0.0, 1.0, 1.0],
                ctrl: below.ctrl.iter().zip(&above.ctrl).map(|(p, q)| vec![*p, *q]).collect(),
            });
        }
        Surface::Cylinder {
            origin: self.d.real.center(segment) + v3(lo.x, 0.0, lo.z),
            axis: v3(hi.x - lo.x, 0.0, hi.z - lo.z).normalized(),
            xdir: V3::Y,
            radius: self.d.real.fillet.as_ref().map_or(0.0, |f| f.rho),
        }
    }

    /// Mesh of a fillet: straight lines between the sides that run along it.
    fn fillet_mesh(&self, cell: &Cell, sides: &[OEdge]) -> FaceMesh {
        let n = cell.corners.len();
        // the lower sides lead from left to right, the upper ones back
        let rise = |k: usize| cell.corners[(k + 1) % n].t - cell.corners[k % n].t;
        let first = (0..n).find(|k| rise(*k) > 0.0 && rise(k + n - 1) <= 0.0).unwrap_or(0);
        let (mut below, mut above): (Vec<V3>, Vec<V3>) = (Vec::new(), Vec::new());
        for k in (first..first + n).map(|k| k % n) {
            let line = match rise(k) {
                d if d > 0.0 => &mut below,
                d if d < 0.0 => &mut above,
                _ => continue,
            };
            let (e, forward) = sides[k];
            let poly = &self.s.edges[e].poly;
            line.pop();
            if forward { line.extend(poly) } else { line.extend(poly.iter().rev()) }
        }
        above.reverse();
        FaceMesh::Grid { g: below.into_iter().zip(above).map(|(p, q)| vec![p, q]).collect(), flip: true }
    }

    fn face(&mut self, cell: &Cell) {
        let n = cell.corners.len();
        let sides: Vec<OEdge> = (0..n).map(|k| self.edge(cell, k)).collect();
        // from outside the corners run clockwise
        let outline = sides.iter().rev().map(|&(e, forward)| (e, !forward)).collect();
        match cell.normal {
            Some(normal) => {
                let p = |k: usize| self.d.points[cell.corners[k % n].point];
                // the longest side gives the most accurate direction
                let side = (0..n).map(|k| p(k + 1) - p(k)).max_by(|a, b| a.norm().total_cmp(&b.norm())).unwrap();
                let xdir = (side - normal * side.dot(normal)).normalized();
                self.s.face(Surface::Plane { origin: p(0), normal, xdir }, true, vec![outline], FaceMesh::Planar);
            }
            None => {
                let mesh = self.fillet_mesh(cell, &sides);
                let surface = self.fillet_surface(cell);
                self.s.face(surface, false, vec![outline], mesh);
            }
        }
    }

    /// The edges that only one cell uses and whose ends both fulfill `on`, in the direction in
    /// which `coordinate` grows.
    fn free_edges(&self, on: impl Fn(V3) -> bool, coordinate: impl Fn(V3) -> f64) -> Vec<OEdge> {
        let mut found: Vec<(f64, OEdge)> = self
            .uses
            .iter()
            .filter(|(_, n)| **n == 1)
            .filter_map(|(&e, _)| {
                let (p, q) = (self.s.vertices[self.s.edges[e].v0], self.s.vertices[self.s.edges[e].v1]);
                let (a, b) = (coordinate(p), coordinate(q));
                (on(p) && on(q)).then(|| (a.min(b), (e, a < b)))
            })
            .collect();
        found.sort_by(|a, b| a.0.total_cmp(&b.0));
        found.into_iter().map(|f| f.1).collect()
    }

    /// First and last vertex of connected edges.
    fn tips(&self, line: &[OEdge]) -> Option<[usize; 2]> {
        let (&(a, fa), &(b, fb)) = (line.first()?, line.last()?);
        let (a, b) = (&self.s.edges[a], &self.s.edges[b]);
        Some([if fa { a.v0 } else { a.v1 }, if fb { b.v1 } else { b.v0 }])
    }
}

/// Adds the faces of a rack.
pub fn build_rack(s: &mut Solid, g: &GearGeom, bar: &Bar, tol: f64) -> Result<(), String> {
    let mut d = Division::new(g)?;
    let (count, pitch) = (d.real.count(), d.real.pitch);
    // every tooth that reaches the bar at some height
    let bar_ends = bar.ends();
    let tooth = |end: usize, l: &Level| ((bar_ends[end] - l.x) / pitch).floor() as i64;
    let first = d.levels.iter().map(|l| tooth(0, l)).min().unwrap_or(0) - 1;
    let last = d.levels.iter().map(|l| tooth(1, l)).max().unwrap_or(0) + 1;
    let mut cells = Vec::new();
    for segment in first * count..(last + 1) * count {
        for mut cell in d.cells(segment) {
            for (end, x) in bar_ends.into_iter().enumerate() {
                d.cut(&mut cell, end, x);
            }
            if !cell.corners.is_empty() {
                cells.push(cell);
            }
        }
    }

    let arcs = d.real.arcs(tol).max(d.parallel.arcs(tol));
    let mut samples = HashMap::new();
    for cell in cells.iter().filter(|c| c.normal.is_none()) {
        samples.entry(cell.segment).or_insert_with(|| {
            // the points at the ends of the bar replace those next to them
            let cuts: &[f64] = d.cuts.get(&cell.segment).map_or(&[], |c| c);
            let near = |t: f64| cuts.iter().any(|c| (c - t).abs() < 0.2 / arcs as f64);
            let mut all: Vec<f64> = steps(arcs).into_iter().filter(|t| *t == 0.0 || *t == 1.0 || !near(*t)).collect();
            all.extend(cuts);
            all.sort_by(f64::total_cmp);
            all
        });
    }
    let fillets = (0..count).filter(|k| d.real.part(*k).0 == Part::Fillet).map(|segment| {
        let parallel = BSpline::fit_fn(|t| d.parallel.at(segment, t), FIT);
        let real = parallel.like(|t| d.real.at(segment, t));
        (segment, [parallel, real])
    });
    let fillets = fillets.collect();
    let mut b = Builder { d, s: &mut *s, vertices: HashMap::new(), edges: HashMap::new(), uses: HashMap::new(), samples, fillets };
    for cell in &cells {
        b.face(cell);
    }

    // the outlines that the teeth leave on both faces and at both ends
    let faces = [0.0, g.face_width].map(|z| b.free_edges(|p| p.z == z, |p| p.x));
    let ends = bar_ends.map(|x| b.free_edges(|p| p.x == x, |p| p.z));
    let mut top = [[0; 2]; 2];
    for (tips, line) in top.iter_mut().zip(&ends) {
        *tips = b.tips(line).ok_or("齒條的齒形無法封閉 (rack outline not closed)")?;
    }

    // the planes below, along the cross-section
    let section = bar.section(g.face_width);
    let last = section.len() - 1;
    let corners = bar_ends.map(|x| section.iter().map(|&(z, y)| s.vertex(v3(x, y, z))).collect::<Vec<_>>());
    let along: Vec<usize> = (0..=last).map(|k| s.line(corners[0][k], corners[1][k])).collect();
    let across = [0, 1].map(|e| (0..last).map(|k| s.line(corners[e][k], corners[e][k + 1])).collect::<Vec<_>>());
    for k in 0..last {
        let outline = vec![(along[k], true), (across[1][k], true), (along[k + 1], false), (across[0][k], false)];
        let ((z0, y0), (z1, y1)) = (section[k], section[k + 1]);
        let (origin, normal) = (s.vertices[corners[0][k]], v3(0.0, z0 - z1, y1 - y0).normalized());
        s.face(Surface::Plane { origin, normal, xdir: V3::X }, true, vec![outline], FaceMesh::Planar);
    }
    // from the teeth down to them, on the left and the right face
    let down = [0, 1].map(|e| [s.line(top[e][0], corners[e][0]), s.line(top[e][1], corners[e][last])]);
    for (i, mut outline) in faces.into_iter().enumerate() {
        outline.extend([(down[1][i], true), (along[i * last], false), (down[0][i], false)]);
        let (origin, normal) = if i == 0 { (V3::ZERO, -V3::Z) } else { (V3::Z * g.face_width, V3::Z) };
        s.face(Surface::Plane { origin, normal, xdir: V3::X }, true, vec![outline], FaceMesh::Planar);
    }
    for (e, mut outline) in ends.into_iter().enumerate() {
        outline.push((down[e][1], true));
        outline.extend(across[e].iter().rev().map(|&k| (k, false)));
        outline.push((down[e][0], false));
        let normal = if e == 0 { -V3::X } else { V3::X };
        s.face(Surface::Plane { origin: V3::X * bar_ends[e], normal, xdir: V3::Z }, true, vec![outline], FaceMesh::Planar);
    }
    Ok(())
}
