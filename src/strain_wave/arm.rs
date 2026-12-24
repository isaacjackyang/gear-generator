//! Arm of a simple strain wave gear: a plate on the input shaft with a pin or a hole near both ends, on which two ordinary
//! ball bearings sit.
//!
//! Own frame: the axis is Z, the plate lies between z = 0 and its thickness, and the bearings follow above it on the X axis.

use crate::brep::*;
use crate::geom::*;
use crate::params::*;
use crate::turned::*;
use std::f64::consts::PI;

/// Dimensions of an arm with all automatic ones settled.
#[derive(Clone, Debug)]
pub struct Arm {
    pub shape: ArmShape,
    /// Half of the length and of the width of the plate. For a disc both are its radius.
    pub half: [f64; 2],
    pub thickness: f64,
    pub seat: Seat,
    /// The pins or holes; the radius of the circle is the distance of the bearings from the axis.
    pub seats: HoleCircle,
    /// Length of the pins above what the bearings sit on, 0 if there are holes.
    pub pin_length: f64,
    /// Radius and height of the raised rings around the pins or holes.
    pub spacer: Option<[f64; 2]>,
}

/// Outline of a bar with round ends at a height: the end at +X, the side at +Y, the end at -X, the side at -Y.
struct BarRing {
    v: [usize; 4],
    e: [usize; 4],
}

impl BarRing {
    fn outline(&self) -> Vec<OEdge> {
        self.e.iter().map(|&e| (e, true)).collect()
    }
}

impl Arm {
    /// Height on which the bearings sit.
    pub fn top(&self) -> f64 {
        self.thickness + self.spacer.map_or(0.0, |s| s[1])
    }

    /// Height of the ends of the pins, or of the holes.
    pub fn end(&self) -> f64 {
        self.top() + self.pin_length
    }

    /// Distance of the centers of the round ends of a bar from the axis; 0 for a disc.
    pub fn center(&self) -> f64 {
        self.half[0] - self.half[1]
    }

    /// Distance of a point of the plane from the edge of the plate, negative inside.
    pub fn outside(&self, p: V3) -> f64 {
        (p.x.abs() - self.center()).max(0.0).hypot(p.y) - self.half[1]
    }

    /// Points around the plate, seen along the axis.
    pub fn outline(&self) -> Vec<V3> {
        let end = |side: f64| {
            let around = move |i: i32| v2(side * self.half[1], 0.0).rot_z((3.0 * i as f64).to_radians());
            (-30..=30).map(move |i| V3::X * (side * self.center()) + around(i))
        };
        end(1.0).chain(end(-1.0)).collect()
    }

    /// What the pins or holes leave for hubs and shafts on the left and the right face.
    pub fn free(&self) -> [Free; 2] {
        let edge = match self.shape {
            ArmShape::Bar => Free { r: self.half[1], zh: "長條的寬度", en: "width of the bar" },
            ArmShape::Disc => Free { r: self.half[1], zh: "圓盤", en: "disc" },
        };
        let inside = |r: f64, zh: &'static str, en: &'static str| {
            let r = self.seats.circle - r;
            if r < edge.r { Free { r, zh, en } } else { edge }
        };
        let hole = match self.seat {
            Seat::Pin => ("兩支軸銷之間", "space between the pins"),
            Seat::Hole => ("兩個孔之間", "space between the holes for the bearings"),
        };
        let left = if self.seat == Seat::Hole { inside(self.seats.hole, hole.0, hole.1) } else { edge };
        let right = match self.spacer {
            Some([r, _]) => inside(r, "兩個墊高圈之間", "space between the raised rings"),
            None => inside(self.seats.hole, hole.0, hole.1),
        };
        [left, right]
    }

    /// Adds the edge of the plate and everything on which the bearings sit. Returns the outlines of the left and the right face
    /// of the plate.
    pub fn build(&self, s: &mut Solid, tol: f64) -> [Vec<Vec<OEdge>>; 2] {
        let heights = [0.0, self.thickness];
        let [mut left, mut right] = self.plate(s, heights, tol).map(|outline| vec![outline]);
        let top = self.top();
        for axis in (0..self.seats.count).map(|k| self.seats.center(k)) {
            // the wall of a cylinder between two heights, and its outlines there
            let wall = |s: &mut Solid, r: f64, z: [f64; 2], outward: bool| {
                let rings = z.map(|z| circle_ring(s, axis.with_z(z), r, 0.0, tol));
                Cylinder { axis, r, alpha: 0.0, outward }.between(s, &rings[0], &rings[1], Holes::default(), tol);
                rings.map(|r| r.edges())
            };
            let raised = self.spacer.map(|[r, _]| {
                let [below, above] = wall(s, r, [self.thickness, top], true);
                right.push(below);
                above
            });
            // where it goes through what the bearing sits on
            let opening = match self.seat {
                Seat::Pin => {
                    let [below, end] = wall(s, self.seats.hole, [top, self.end()], true);
                    flat(s, self.end(), true, vec![end]);
                    below
                }
                Seat::Hole => {
                    let [below, above] = wall(s, self.seats.hole, [0.0, top], false);
                    left.push(below);
                    above
                }
            };
            match raised {
                Some(outline) => flat(s, top, true, vec![outline, opening]),
                None => right.push(opening),
            }
        }
        [left, right]
    }

    /// Edge of the plate between two heights. Returns its outlines there.
    fn plate(&self, s: &mut Solid, z: [f64; 2], tol: f64) -> [Vec<OEdge>; 2] {
        let ([_, r], center) = (self.half, self.center());
        if center <= 0.0 {
            let rims = z.map(|z| circle_ring(s, V3::Z * z, r, 0.0, tol));
            Cylinder { axis: V3::ZERO, r, alpha: 0.0, outward: true }.between(s, &rims[0], &rims[1], Holes::default(), tol);
            return rims.map(|r| r.edges());
        }
        let n = half_circle(r, tol);
        let ends = [V3::X * center, V3::X * -center];
        let rings = z.map(|z| {
            let corner = [(0, -1.0), (0, 1.0), (1, 1.0), (1, -1.0)].map(|(end, side)| (ends[end] + V3::Y * (r * side)).with_z(z));
            let v = corner.map(|p| s.vertex(p));
            let mut arc = |end: usize, from: f64, [a, b]: [usize; 2]| {
                let center = ends[end].with_z(z);
                let line = (0..=n).map(|i| center + v2(r, 0.0).rot_z(from + PI * i as f64 / n as f64)).collect();
                s.edge(Curve::Circle { center, axis: V3::Z, xdir: V3::X, radius: r }, a, b, line)
            };
            let [right, left] = [arc(0, -0.5 * PI, [v[0], v[1]]), arc(1, 0.5 * PI, [v[2], v[3]])];
            BarRing { v, e: [right, s.line(v[1], v[2]), left, s.line(v[3], v[0])] }
        });
        let [bot, top] = &rings;
        let upright = [0, 1, 2, 3].map(|k| s.line(bot.v[k], top.v[k]));
        for k in 0..4 {
            let g = s.edges[bot.e[k]].poly.iter().zip(&s.edges[top.e[k]].poly).map(|(&p, &q)| vec![p, q]).collect();
            let surface = if k % 2 == 0 {
                Surface::Cylinder { origin: ends[k / 2], axis: V3::Z, xdir: V3::X, radius: r }
            } else {
                let out = if k == 1 { V3::Y } else { -V3::Y };
                Surface::Plane { origin: out * r, normal: out, xdir: V3::X }
            };
            let outline = vec![(bot.e[k], true), (upright[(k + 1) % 4], true), (top.e[k], false), (upright[k], false)];
            s.face(surface, true, vec![outline], FaceMesh::Grid { g, flip: false });
        }
        [bot.outline(), top.outline()]
    }
}
