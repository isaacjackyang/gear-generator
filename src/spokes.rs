//! Spokes of an external gear: arms that join its middle to the rim with the teeth, instead of a full disc. All of them are
//! equally wide and end in fillets. They can be thinner than the gear, in its middle, flush with one of its faces or anywhere
//! between them.

use crate::brep::*;
use crate::calc::*;
use crate::geom::*;
use crate::params::*;
use crate::turned::*;
use std::f64::consts::{FRAC_PI_2, PI};

/// Height of the teeth times this is a rim that hardly makes them weaker.
const STRONG_RIM: f64 = 1.2;

const MAX_ARC_STEP: f64 = 6.0 * PI / 180.0;

/// Settled dimensions of the spokes.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct SpokePlan {
    pub count: u32,
    pub width: f64,
    /// Radii of the middle and of the inside of the rim, between which the spokes lie.
    pub inner: f64,
    pub outer: f64,
    pub fillet: f64,
    /// Heights of the faces of the spokes.
    pub z: [f64; 2],
    /// Between the tooth roots and the spaces.
    pub rim: f64,
    /// Whether they lie deeper than the left and the right face of the gear.
    pub recessed: [bool; 2],
}

/// Where the fillets at both ends of a spoke that points along X have their centers, on the side with y > 0.
fn centers(inner: f64, outer: f64, half: f64, f: f64) -> [V3; 2] {
    let y = half + f;
    [inner + f, outer - f].map(|d| v2(((d - y) * (d + y)).max(0.0).sqrt(), y))
}

/// Whether spokes leave spaces between them with something of all their four sides.
fn possible(count: u32, inner: f64, outer: f64, half: f64, f: f64) -> bool {
    let least = limits::MIN_STEP;
    if half + f >= (inner + f).min(outer - f) {
        return false;
    }
    let [a, b] = centers(inner, outer, half, f);
    let open = |c: V3, r: f64| r * (PI / count as f64 - c.y.atan2(c.x)) >= 0.5 * least;
    b.x - a.x >= least && open(a, inner) && open(b, outer)
}

/// The largest number up to `most` that is `good`, if all smaller ones are as well.
fn largest(most: f64, good: impl Fn(f64) -> bool) -> f64 {
    let (mut lo, mut hi) = (0.0, most);
    for _ in 0..60 {
        let mid = 0.5 * (lo + hi);
        if good(mid) { lo = mid } else { hi = mid }
    }
    lo
}

impl SpokePlan {
    /// Checked spokes of a part, or nothing if it has none.
    pub fn of(pp: &PartPlan) -> Result<Option<SpokePlan>, String> {
        let Features::External { bore, hubs, shafts, spokes, .. } = &pp.features else { return Ok(None) };
        if !spokes.enabled {
            return Ok(None);
        }
        let g = &pp.gear;
        let (b, wall, least) = (g.face_width, wall(g.mn), limits::MIN_STEP);
        in_range("輪輻數量", "spokes.count", spokes.count, limits::SPOKES)?;
        let automatic = |e: String| format!("{e}；0 = 自動 (0 = automatic)");
        // checks a number, unless it is chosen automatically
        let given = |zh: &str, en: &str, v: f64, lo: f64, hi: f64| match v {
            0.0 => Ok(None),
            _ => in_range(zh, &format!("spokes.{en}"), v, lo..=hi).map(|_| Some(v)).map_err(automatic),
        };
        let thickness = given("輪輻厚度", "thickness", spokes.thickness, least, b)?.unwrap_or(b);
        // what is left of the width besides them, and how much of it lies on their left side
        let rest = b - thickness;
        let deep = match spokes.position {
            _ if rest < least => 0.0,
            SpokePosition::Left => 0.0,
            SpokePosition::Center => 0.5 * rest,
            SpokePosition::Right => rest,
            SpokePosition::Offset => {
                let most = down(0.5 * rest);
                in_range("輪輻偏移距離", "spokes.offset", spokes.offset, -most..=most)?;
                0.5 * rest + spokes.offset
            }
        };
        // no steps that are too small to be made
        let z = match deep {
            _ if rest < least => [0.0, b],
            _ if deep < least => [0.0, thickness],
            _ if rest - deep < least => [rest, b],
            _ => [deep, deep + thickness],
        };
        let recessed = [z[0] > 0.0, z[1] < b];

        // ---- the ring in which they lie
        let stood = stacks(hubs, shafts, g.length())?.iter().filter_map(|s| s.sections.first()).map(|s| s.r).fold(0.0, f64::max);
        let bored = if bore.enabled { BoreGeo::new(bore).circumradius() } else { 0.0 };
        let middle = stood.max(bored);
        let need = if middle > 0.0 { middle + wall } else { least };
        let thinnest = g.rf - g.end_root().into_iter().fold(g.rf, f64::min) + wall;
        let room = g.rf - thinnest - need;
        if room < wall {
            return Err(format!(
                "放不下輪輻：齒根圓與心軸孔、肩部或軸之間的位置不夠，請縮小它們或增加齒數 \
                 (no room for spokes between the tooth roots and the bore, hub or shaft: at least {} mm more needed)",
                up(wall - room)
            ));
        }
        let unit = if g.mn < 1.0 { 0.01 } else { 0.1 };
        let hub = given("輪轂直徑", "hub_diameter", spokes.hub_diameter, up(2.0 * need), down(2.0 * (g.rf - thinnest - wall)))?;
        let inside = hub.map_or(need, |d| 0.5 * d);
        let widest = g.rf - inside - wall;
        let rim = given("輪緣厚度", "rim_thickness", spokes.rim_thickness, up(thinnest), down(widest).max(up(thinnest)))?;
        let rim = rim.unwrap_or_else(|| rounded((3.0 * g.mn).min(0.35 * room), unit, f64::round).clamp(thinnest, widest.max(thinnest)));
        let outer = g.rf - rim;
        let inner = hub.map_or_else(
            || {
                let usual = (1.6 * bored).max(if stood > 0.0 { stood + wall.max(0.5 * g.mn) } else { 0.0 }).max(0.25 * outer);
                let most = need + 0.35 * (outer - need);
                (0.5 * rounded(2.0 * usual.min(most), unit, f64::round)).clamp(need, (outer - wall).max(need))
            },
            |d| 0.5 * d,
        );

        // ---- the spokes themselves
        let n = spokes.count;
        let widest = |f: f64| 2.0 * largest(outer, |half| possible(n, inner, outer, half, f));
        let most = down(widest(least));
        if most < least {
            return Err("輪輻太多，彼此之間沒有空間，請減少數量或加大輪轂直徑 (too many spokes for this hub_diameter)".into());
        }
        let own = given("輪輻寬度", "width", spokes.width, least, most)?;
        // what is left for the fillets beside spokes as wide as they are, or as narrow as possible
        let roundest = |width: f64| largest(outer, |f| possible(n, inner, outer, 0.5 * width, f));
        let fillet = given("輪輻圓角", "fillet", spokes.fillet, least, down(roundest(own.unwrap_or(least))).max(least))?;
        let width = own.unwrap_or_else(|| {
            let most = widest(fillet.unwrap_or(least));
            let nice = rounded(0.45 * most, unit, f64::round);
            if nice > 0.0 && nice < 0.9 * most { nice } else { 0.45 * most }
        });
        let fillet = fillet.unwrap_or_else(|| {
            let most = roundest(width);
            let usual = (0.5 * most).min(g.mn.max(0.1 * (outer - inner)));
            let nice = rounded(usual, unit, f64::round);
            if nice > 0.0 && nice < 0.9 * most { nice } else { usual }
        });
        Ok(Some(SpokePlan { count: n, width, inner, outer, fillet, z, rim, recessed }))
    }

    pub fn thickness(&self) -> f64 {
        self.z[1] - self.z[0]
    }

    /// How far they lie to the right of the middle of the gear.
    pub fn offset(&self, face_width: f64) -> f64 {
        0.5 * (self.z[0] + self.z[1] - face_width)
    }

    /// Notes about what is possible but not advisable.
    pub fn note(&self, g: &GearGeom, role: &str, msg: &mut Messages) {
        let least = STRONG_RIM * (g.ra - g.rf);
        if self.rim < least - ROUNDING {
            msg.notes.push(format!(
                "{role}: 輪緣厚度 {} mm 小於齒高的 {STRONG_RIM} 倍 ({} mm)，齒根的強度會降低 \
                 (a rim thinner than {STRONG_RIM} tooth heights makes the teeth weaker)",
                fixed(self.rim, 2),
                fixed(least, 2)
            ));
        }
    }

    /// Direction of a spoke. The first one points along X, like the first set screw.
    fn angle(&self, k: u32) -> f64 {
        2.0 * PI * k as f64 / self.count as f64
    }

    /// Angles between the middle of a spoke and the ends of its fillets on the middle and on the rim.
    fn ends(&self) -> [f64; 2] {
        centers(self.inner, self.outer, 0.5 * self.width, self.fillet).map(|c| c.y.atan2(c.x))
    }

    /// Outlines of the spaces between the spokes.
    pub fn spaces(&self, tol: f64) -> Vec<Vec<V3>> {
        let f = self.fillet;
        let [a, b] = centers(self.inner, self.outer, 0.5 * self.width, f);
        let [low, high] = self.ends();
        let half = PI / self.count as f64;
        let arc = |c: V3, r: f64, from: f64, to: f64| {
            let n = arc_segments(r, to - from, tol, MAX_ARC_STEP);
            (0..=n).map(move |i| c + v2(r, 0.0).rot_z(from + (to - from) * i as f64 / n as f64)).collect::<Vec<V3>>()
        };
        // the half beside a spoke, from the middle of the hub to the middle of the rim
        let mut side = arc(V3::ZERO, self.inner, half, low);
        side.extend(arc(a, f, low - PI, -FRAC_PI_2));
        side.extend(arc(b, f, -FRAC_PI_2, high));
        side.extend(arc(V3::ZERO, self.outer, high, half));
        // the other half is its mirror image
        let other: Vec<V3> = side.iter().rev().map(|p| v2(p.x, -p.y).rot_z(2.0 * half)).collect();
        side.extend(other);
        (0..self.count).map(|k| side.iter().map(|p| p.rot_z(self.angle(k))).collect()).collect()
    }

    /// Adds everything between the middle and the rim. `loops`: what the teeth, a hub and a bore leave of the left and the
    /// right face at the heights `faces`, first the outermost line. Returns the outlines of the face or the two faces on each
    /// side.
    pub fn build(&self, s: &mut Solid, faces: [f64; 2], loops: [Vec<Vec<OEdge>>; 2], tol: f64) -> [Vec<Vec<Vec<OEdge>>>; 2] {
        let arms: Vec<Arm> = (0..self.count).map(|k| self.arm(s, self.angle(k), tol)).collect();
        if self.recessed.contains(&true) { self.recesses(s, &arms, faces, loops, tol) } else { self.windows(s, &arms, loops, tol) }
    }

    /// The sides of a spoke with their fillets.
    fn arm(&self, s: &mut Solid, turn: f64, tol: f64) -> Arm {
        let (f, half) = (self.fillet, 0.5 * self.width);
        let mids = centers(self.inner, self.outer, half, f);
        let [low, high] = self.ends();
        let sides = [-1.0, 1.0].map(|sign| {
            let place = |x: f64, y: f64| v2(x, sign * y).rot_z(turn);
            let round = |r: f64, a: f64| place(r * a.cos(), r * a.sin());
            let points = [round(self.inner, low), place(mids[0].x, half), place(mids[1].x, half), round(self.outer, high)];
            let mids = mids.map(|c| place(c.x, c.y));
            // directions from the centers of the fillets to their ends, counter-clockwise on the side with y > 0
            let sweeps = [[low - PI, -FRAC_PI_2], [-FRAC_PI_2, high]];
            let levels = self.z.map(|z| {
                let v = points.map(|p| s.vertex(p.with_z(z)));
                let mut fillet = |i: usize, [a, b]: [usize; 2]| {
                    let [from, to] = sweeps[i];
                    if sign > 0.0 {
                        (arc(s, mids[i].with_z(z), f, [a, b], [from + turn, to + turn], tol, MAX_ARC_STEP), true)
                    } else {
                        (arc(s, mids[i].with_z(z), f, [b, a], [turn - to, turn - from], tol, MAX_ARC_STEP), false)
                    }
                };
                let (first, last) = (fillet(0, [v[0], v[1]]), fillet(1, [v[2], v[3]]));
                Level { v, edges: [first, (s.line(v[1], v[2]), true), last] }
            });
            let up: [usize; 4] = std::array::from_fn(|i| s.line(levels[0].v[i], levels[1].v[i]));
            for i in 0..3 {
                let outline = wall_outline(levels[0].edges[i], up[i + 1], levels[1].edges[i], up[i]);
                if i == 1 {
                    let (origin, xdir) = (s.vertices[levels[0].v[1]], v2(1.0, 0.0).rot_z(turn));
                    let surface = Surface::Plane { origin, normal: place(0.0, 1.0), xdir };
                    s.face(surface, true, vec![outline], FaceMesh::Planar);
                } else {
                    let [from, to] = sweeps[i / 2];
                    let theta0 = if sign > 0.0 { turn + from } else { turn - to };
                    let surface = Surface::Cylinder { origin: mids[i / 2], axis: V3::Z, xdir: V3::X, radius: f };
                    s.face(surface, false, vec![outline], FaceMesh::Cyl { theta0, steiner: 0.0 });
                }
            }
            Flank { levels, up }
        });
        Arm { turn, sides }
    }

    /// Spokes as thick as the gear: holes through both faces.
    fn windows(&self, s: &mut Solid, arms: &[Arm], mut loops: [Vec<Vec<OEdge>>; 2], tol: f64) -> [Vec<Vec<Vec<OEdge>>>; 2] {
        let step = 2.0 * PI / self.count as f64;
        for (k, arm) in arms.iter().enumerate() {
            let next = &arms[(k + 1) % arms.len()];
            let (one, other) = (&arm.sides[1], &next.sides[0]);
            // at the middle and at the rim
            let round = [(0, self.inner), (3, self.outer)].map(|(i, r)| {
                let at = self.ends()[i / 3];
                let sweep = [arm.turn + at, arm.turn + step - at];
                let edges = [0, 1].map(|l| arc(s, V3::Z * self.z[l], r, [one.levels[l].v[i], other.levels[l].v[i]], sweep, tol, MAX_ARC_STEP));
                let outline = wall_outline((edges[0], true), other.up[i], (edges[1], true), one.up[i]);
                let surface = Surface::Cylinder { origin: V3::ZERO, axis: V3::Z, xdir: V3::X, radius: r };
                s.face(surface, i == 0, vec![outline], FaceMesh::Cyl { theta0: sweep[0], steiner: 0.0 });
                edges
            });
            for (l, loops) in loops.iter_mut().enumerate() {
                let mut outline = vec![(round[0][l], true)];
                outline.extend(other.levels[l].edges);
                outline.push((round[1][l], false));
                outline.extend(reversed(&one.levels[l].edges));
                loops.push(outline);
            }
        }
        loops.map(|l| vec![l])
    }

    /// Spokes thinner than the gear, between the walls of the middle and of the rim. On one side they can be flush with the
    /// gear; its face there goes on across them.
    fn recesses(&self, s: &mut Solid, arms: &[Arm], faces: [f64; 2], loops: [Vec<Vec<OEdge>>; 2], tol: f64) -> [Vec<Vec<Vec<OEdge>>>; 2] {
        let half = PI / self.count as f64;
        // The faces of a spoke run out between the rim and the fillets that touch it from inside. The straight pieces of the
        // rim only stay outside of those of a fillet if they turn by smaller angles.
        let sweep = self.ends()[1] + FRAC_PI_2;
        let finer = sweep / arc_segments(self.fillet, sweep, tol, MAX_ARC_STEP) as f64 / 3.0;
        // where a spoke ends in the walls, on its lower and its upper face, but not where it is flush
        let roots: Vec<[[Option<usize>; 2]; 2]> = arms
            .iter()
            .map(|arm| {
                [(0, self.inner, MAX_ARC_STEP), (3, self.outer, finer)].map(|(i, r, step)| {
                    let at = self.ends()[i / 3];
                    let [one, other] = &arm.sides;
                    let sweep = [arm.turn - at, arm.turn + at];
                    [0, 1].map(|l| {
                        let ends = [one.levels[l].v[i], other.levels[l].v[i]];
                        self.recessed[l].then(|| arc(s, V3::Z * self.z[l], r, ends, sweep, tol, step))
                    })
                })
            })
            .collect();
        for (arm, root) in arms.iter().zip(&roots) {
            for l in 0..2 {
                let (Some(low), Some(high)) = (root[0][l], root[1][l]) else { continue };
                let mut outline = vec![(low, true)];
                outline.extend(arm.sides[1].levels[l].edges);
                outline.push((high, false));
                outline.extend(reversed(&arm.sides[0].levels[l].edges));
                flat(s, self.z[l], l == 1, vec![outline]);
            }
        }
        // The walls are divided in the middle of the spaces, so that every piece has the end of one spoke in it. Their edges
        // on both faces of the gear, for every piece: a circle, or what a flush spoke leaves of it on its two sides.
        let rings = [(0, self.inner), (3, self.outer)].map(|(i, r)| {
            let starts: Vec<f64> = arms.iter().map(|a| a.turn - half).collect();
            let v = faces.map(|z| starts.iter().map(|a| s.vertex(v2(r, 0.0).rot_z(*a).with_z(z))).collect::<Vec<usize>>());
            let up: Vec<usize> = (0..arms.len()).map(|k| s.line(v[0][k], v[1][k])).collect();
            let mut rings = [Vec::new(), Vec::new()];
            for (k, (arm, root)) in arms.iter().zip(&roots).enumerate() {
                let next = (k + 1) % arms.len();
                let (at, end) = (self.ends()[i / 3], starts[k] + 2.0 * half);
                let edges = [0, 1].map(|l| {
                    let mut part = |v: [usize; 2], sweep: [f64; 2]| (arc(s, V3::Z * faces[l], r, v, sweep, tol, MAX_ARC_STEP), true);
                    if self.recessed[l] {
                        return vec![part([v[l][k], v[l][next]], [starts[k], end])];
                    }
                    let [one, other] = arm.sides.each_ref().map(|side| side.levels[l].v[i]);
                    vec![part([v[l][k], one], [starts[k], arm.turn - at]), part([other, v[l][next]], [arm.turn + at, end])]
                });
                let root = root[i / 3];
                // up or down along the two edges of the spoke in this wall
                let [one, other] = arm.sides.each_ref().map(|side| side.up[i]);
                let outlines = match root {
                    [Some(low), Some(high)] => vec![wall_outline(edges[0][0], up[next], edges[1][0], up[k]), wall_outline((low, true), other, (high, true), one)],
                    [None, Some(high)] => vec![vec![
                        edges[0][0],
                        (one, true),
                        (high, true),
                        (other, false),
                        edges[0][1],
                        (up[next], true),
                        (edges[1][0].0, false),
                        (up[k], false),
                    ]],
                    [Some(low), None] => vec![vec![
                        edges[0][0],
                        (up[next], true),
                        (edges[1][1].0, false),
                        (other, false),
                        (low, false),
                        (one, true),
                        (edges[1][0].0, false),
                        (up[k], false),
                    ]],
                    [None, None] => unreachable!("such spokes are as thick as the gear"),
                };
                let surface = Surface::Cylinder { origin: V3::ZERO, axis: V3::Z, xdir: V3::X, radius: r };
                // further points keep the triangles beside the spokes close to the wall
                let steiner = 2.0 * r * (1.0 - (tol / r).min(1.0)).acos().max(0.02);
                s.face(surface, i == 0, outlines, FaceMesh::Cyl { theta0: starts[k], steiner });
                for (ring, edges) in rings.iter_mut().zip(edges) {
                    ring.push(edges);
                }
            }
            rings
        });
        let [inner, outer] = rings;
        let mut out = [Vec::new(), Vec::new()];
        for (l, (mut loops, (inner, outer))) in loops.into_iter().zip(inner.into_iter().zip(outer)).enumerate() {
            if self.recessed[l] {
                let teeth = loops.remove(0);
                loops.insert(0, inner.concat());
                out[l] = vec![vec![teeth, outer.concat()], loops];
                continue;
            }
            for (k, arm) in arms.iter().enumerate() {
                let next = (k + 1) % arms.len();
                let mut outline = vec![inner[k][1], inner[next][0]];
                outline.extend(arms[next].sides[0].levels[l].edges);
                outline.extend(reversed(&[outer[k][1], outer[next][0]]));
                outline.extend(reversed(&arm.sides[1].levels[l].edges));
                loops.push(outline);
            }
            out[l] = vec![loops];
        }
        out
    }
}

/// One side of a spoke at one height: its points from the middle to the rim and what lies between them.
struct Level {
    v: [usize; 4],
    edges: [OEdge; 3],
}

/// One side of a spoke at both heights, and the lines between its points there.
struct Flank {
    levels: [Level; 2],
    up: [usize; 4],
}

struct Arm {
    turn: f64,
    sides: [Flank; 2],
}

/// Around a wall: along its lower edge, up, back along the upper edge and down.
fn wall_outline(low: OEdge, up: usize, high: OEdge, down: usize) -> Vec<OEdge> {
    vec![low, (up, true), (high.0, !high.1), (down, false)]
}

fn reversed(edges: &[OEdge]) -> impl Iterator<Item = OEdge> + '_ {
    edges.iter().rev().map(|&(e, forward)| (e, !forward))
}

/// Counter-clockwise arc between two vertices, from one direction to a larger one. `step`: largest angle between two of its
/// points.
fn arc(s: &mut Solid, center: V3, r: f64, v: [usize; 2], [from, to]: [f64; 2], tol: f64, step: f64) -> usize {
    let n = arc_segments(r, to - from, tol, step);
    let poly = (0..=n).map(|i| center + v2(r, 0.0).rot_z(from + (to - from) * i as f64 / n as f64)).collect();
    s.edge(Curve::Circle { center, axis: V3::Z, xdir: V3::X, radius: r }, v[0], v[1], poly)
}
