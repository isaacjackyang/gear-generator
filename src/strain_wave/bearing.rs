//! Ball bearings of strain wave gears: a flexible one between the wave generator and the flexspline, which the wave generator
//! bends into an oval, or two ordinary ones. Both kinds consist of two races with a groove and balls between them.

use crate::brep::*;
use crate::build::finished;
use crate::geom::*;
use crate::oval::*;
use std::f64::consts::{FRAC_PI_2, PI};

/// Radius of the grooves in relation to that of the balls. Those of usual bearings are 2 to 4 % wider than the balls.
const GROOVE: f64 = 1.04;

/// Height of the shoulders beside the grooves in relation to the diameter of the balls.
const SHOULDER: f64 = 0.2;

/// Ordinary deep groove ball bearings (ISO 15): name, diameters of the hole and of the outside, and width [mm]. The thin ones
/// are at the end.
pub const STANDARD: [(&str, [f64; 3]); 79] = [
    ("623", [3.0, 10.0, 4.0]),
    ("624", [4.0, 13.0, 5.0]),
    ("625", [5.0, 16.0, 5.0]),
    ("626", [6.0, 19.0, 6.0]),
    ("608", [8.0, 22.0, 7.0]),
    ("6000", [10.0, 26.0, 8.0]),
    ("6001", [12.0, 28.0, 8.0]),
    ("6002", [15.0, 32.0, 9.0]),
    ("6003", [17.0, 35.0, 10.0]),
    ("6004", [20.0, 42.0, 12.0]),
    ("6005", [25.0, 47.0, 12.0]),
    ("6006", [30.0, 55.0, 13.0]),
    ("6007", [35.0, 62.0, 14.0]),
    ("6008", [40.0, 68.0, 15.0]),
    ("6009", [45.0, 75.0, 16.0]),
    ("6010", [50.0, 80.0, 16.0]),
    ("6011", [55.0, 90.0, 18.0]),
    ("6012", [60.0, 95.0, 18.0]),
    ("6013", [65.0, 100.0, 18.0]),
    ("6014", [70.0, 110.0, 20.0]),
    ("6015", [75.0, 115.0, 20.0]),
    ("6016", [80.0, 125.0, 22.0]),
    ("6017", [85.0, 130.0, 22.0]),
    ("6018", [90.0, 140.0, 24.0]),
    ("6019", [95.0, 145.0, 24.0]),
    ("6020", [100.0, 150.0, 24.0]),
    ("6200", [10.0, 30.0, 9.0]),
    ("6201", [12.0, 32.0, 10.0]),
    ("6202", [15.0, 35.0, 11.0]),
    ("6203", [17.0, 40.0, 12.0]),
    ("6204", [20.0, 47.0, 14.0]),
    ("6205", [25.0, 52.0, 15.0]),
    ("6206", [30.0, 62.0, 16.0]),
    ("6207", [35.0, 72.0, 17.0]),
    ("6208", [40.0, 80.0, 18.0]),
    ("6209", [45.0, 85.0, 19.0]),
    ("6210", [50.0, 90.0, 20.0]),
    ("6800", [10.0, 19.0, 5.0]),
    ("6801", [12.0, 21.0, 5.0]),
    ("6802", [15.0, 24.0, 5.0]),
    ("6803", [17.0, 26.0, 5.0]),
    ("6804", [20.0, 32.0, 7.0]),
    ("6805", [25.0, 37.0, 7.0]),
    ("6806", [30.0, 42.0, 7.0]),
    ("6807", [35.0, 47.0, 7.0]),
    ("6808", [40.0, 52.0, 7.0]),
    ("6809", [45.0, 58.0, 7.0]),
    ("6810", [50.0, 65.0, 7.0]),
    ("6811", [55.0, 72.0, 9.0]),
    ("6812", [60.0, 78.0, 10.0]),
    ("6813", [65.0, 85.0, 10.0]),
    ("6814", [70.0, 90.0, 10.0]),
    ("6815", [75.0, 95.0, 10.0]),
    ("6816", [80.0, 100.0, 10.0]),
    ("6817", [85.0, 110.0, 13.0]),
    ("6818", [90.0, 115.0, 13.0]),
    ("6819", [95.0, 120.0, 13.0]),
    ("6820", [100.0, 125.0, 13.0]),
    ("6900", [10.0, 22.0, 6.0]),
    ("6901", [12.0, 24.0, 6.0]),
    ("6902", [15.0, 28.0, 7.0]),
    ("6903", [17.0, 30.0, 7.0]),
    ("6904", [20.0, 37.0, 9.0]),
    ("6905", [25.0, 42.0, 9.0]),
    ("6906", [30.0, 47.0, 9.0]),
    ("6907", [35.0, 55.0, 10.0]),
    ("6908", [40.0, 62.0, 12.0]),
    ("6909", [45.0, 68.0, 12.0]),
    ("6910", [50.0, 72.0, 12.0]),
    ("6911", [55.0, 80.0, 13.0]),
    ("6912", [60.0, 85.0, 13.0]),
    ("6913", [65.0, 90.0, 13.0]),
    ("6914", [70.0, 100.0, 16.0]),
    ("6915", [75.0, 105.0, 16.0]),
    ("6916", [80.0, 110.0, 16.0]),
    ("6917", [85.0, 120.0, 18.0]),
    ("6918", [90.0, 125.0, 18.0]),
    ("6919", [95.0, 130.0, 18.0]),
    ("6920", [100.0, 140.0, 20.0]),
];

/// Number of the usual bearings in [`STANDARD`], before the thin ones.
const USUAL: usize = 37;

/// How much [mm] a shoulder can differ from the hole of a bearing, for a looser or a tighter fit.
const FIT: f64 = 0.3;

/// Name of the standard bearing with these dimensions.
pub fn standard_name(size: [f64; 3]) -> Option<&'static str> {
    STANDARD.iter().find(|(_, own)| own.iter().zip(size).all(|(a, b)| (a - b).abs() < 1e-6)).map(|s| s.0)
}

/// The largest standard bearing with the dimensions in `given` that are not 0 and with an outer diameter in the range. A thin
/// one only if no usual one fits.
pub fn standard_for(given: [f64; 3], outer: std::ops::RangeInclusive<f64>) -> Option<[f64; 3]> {
    let fits = |size: &[f64; 3]| outer.contains(&size[1]) && size.iter().zip(given).all(|(own, given)| given == 0.0 || (own - given).abs() < 1e-6);
    let (usual, thin) = STANDARD.split_at(USUAL);
    [usual, thin].into_iter().find_map(|list| {
        list.iter().map(|s| s.1).filter(fits).max_by(|a, b| a[1].total_cmp(&b[1]).then(a[2].total_cmp(&b[2])))
    })
}

/// The standard bearing that fits on a shoulder with this diameter and length: the widest one that is not wider than the
/// shoulder is long, otherwise the thinnest one if the shoulder carries enough of it. `length`: 0 if it is still open.
pub fn standard_on(diameter: f64, length: f64) -> Option<[f64; 3]> {
    let all = || STANDARD.iter().map(|s| s.1).filter(|s| (s[0] - diameter).abs() <= FIT);
    let wide = all().filter(|s| s[2] <= length + FIT).max_by(|a, b| a[2].total_cmp(&b[2]));
    let held = |s: &[f64; 3]| length == 0.0 || length >= 0.4 * s[2];
    wide.or_else(|| all().filter(held).min_by(|a, b| a[1].total_cmp(&b[1])))
}

/// Dimensions of a ball bearing, or of two equal ones. All radii are those of its round shape.
#[derive(Clone, Debug)]
pub struct Bearing {
    /// Whether it is made or only shown.
    pub made: bool,
    /// Radii of its hole and of its outside.
    pub inner: f64,
    pub outer: f64,
    pub width: f64,
    /// Radius of the balls.
    pub ball: f64,
    pub count: u32,
    /// Height of its lower end in the assembly.
    pub z: f64,
    /// How the wave generator bends it. Ordinary bearings stay round.
    pub oval: Option<Oval>,
    /// Distance of the axis of the bearing from that of the gear. If it is not 0, there are two, at +X and at -X.
    pub apart: f64,
}

/// Parts of a bearing.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum BearingPart {
    Inner,
    Outer,
    Ball,
}

impl BearingPart {
    pub const ALL: [BearingPart; 3] = [BearingPart::Inner, BearingPart::Outer, BearingPart::Ball];

    pub fn name(self) -> &'static str {
        match self {
            BearingPart::Inner => "bearing_inner",
            BearingPart::Outer => "bearing_outer",
            BearingPart::Ball => "ball",
        }
    }

    pub fn role(self) -> &'static str {
        match self {
            BearingPart::Inner => "軸承內圈",
            BearingPart::Outer => "軸承外圈",
            BearingPart::Ball => "鋼珠",
        }
    }
}

impl Bearing {
    /// Two ordinary bearings with the hole, the outside and the width `size` [mm] on an arm. Their balls are about as large
    /// and as many as usual. `z`: height of their lower ends.
    pub fn pair(made: bool, size: [f64; 3], apart: f64, z: f64) -> Bearing {
        let [inner, outer, width] = size;
        let ball = (0.15 * (outer - inner)).min(width / 2.12);
        // the balls have to get in while the inner race lies beside the middle, which leaves a part of the circle empty
        let step = 2.0 * (2.0 * ball / (0.5 * (inner + outer))).min(1.0).asin();
        let count = 1 + (195f64.to_radians() / step) as u32;
        let mut out = Bearing { made, inner: 0.5 * inner, outer: 0.5 * outer, width, ball, count, z, oval: None, apart };
        out.count = count.min(out.most()).max(*crate::params::limits::BALLS.start());
        out
    }

    /// Number of bearings.
    pub fn units(&self) -> u32 {
        if self.apart > 0.0 { 2 } else { 1 }
    }

    /// Radius of the circle on which the balls lie.
    pub fn circle(&self) -> f64 {
        0.5 * (self.inner + self.outer)
    }

    /// Thickness of a race at the bottom of its groove.
    pub fn race(&self) -> f64 {
        0.5 * (self.outer - self.inner) - self.ball
    }

    /// Radius of the grooves.
    pub fn groove(&self) -> f64 {
        GROOVE * self.ball
    }

    /// Radii of the shoulders beside the grooves, those of the inner and of the outer race.
    pub fn shoulders(&self) -> [f64; 2] {
        let out = (1.0 - 2.0 * SHOULDER) * self.ball;
        [self.circle() - out, self.circle() + out]
    }

    /// Outline of a race; its lower end lies at z = 0.
    pub fn outline(&self, part: BearingPart) -> Vec<Corner> {
        use Way::*;
        let (w, middle) = (self.width, 0.5 * self.width);
        let groove = self.groove();
        // the centers of the grooves lie beyond those of the balls
        let shift = groove - self.ball;
        let half = (groove * groove - (groove - 2.0 * SHOULDER * self.ball).powi(2)).sqrt();
        let circle = self.circle();
        let shoulders = self.shoulders();
        if part == BearingPart::Inner {
            let shoulder = shoulders[0];
            let center = [circle + shift, middle];
            vec![
                (self.inner, 0.0, Line),
                (shoulder, 0.0, Line),
                (shoulder, middle - half, Arc(center)),
                (shoulder, middle + half, Line),
                (shoulder, w, Line),
                (self.inner, w, Line),
            ]
        } else {
            let shoulder = shoulders[1];
            let center = [circle - shift, middle];
            vec![
                (shoulder, 0.0, Line),
                (self.outer, 0.0, Line),
                (self.outer, w, Line),
                (shoulder, w, Line),
                (shoulder, middle + half, Arc(center)),
                (shoulder, middle - half, Line),
            ]
        }
    }

    /// Smallest width in which balls of this radius have room.
    pub fn least_width(ball: f64) -> f64 {
        2.1 * ball
    }

    /// Largest number of balls that do not touch each other.
    pub fn most(&self) -> u32 {
        // neighbors are closest where the oval is bent most, at the ends of its long axis
        let fits = |n: u32| {
            let [a, b] = [1.0, -1.0].map(|side| self.on_circle(side * PI / n as f64));
            a.dist(b) >= 2.02 * self.ball
        };
        let (mut lo, mut hi) = (1, (PI * self.circle() / self.ball).min(1e9) as u32 + 1);
        while hi - lo > 1 {
            let middle = lo + (hi - lo) / 2;
            if fits(middle) { lo = middle } else { hi = middle }
        }
        lo
    }

    /// How many of a part there are in all bearings.
    pub fn count_of(&self, part: BearingPart) -> u32 {
        self.units() * if part == BearingPart::Ball { self.count } else { 1 }
    }

    /// Axis of the bearing with this number.
    pub fn axis(&self, unit: u32) -> V3 {
        V3::X * if unit == 0 { self.apart } else { -self.apart }
    }

    /// Position of a part. The balls are spread evenly over the way around the bearing.
    pub fn place(&self, part: BearingPart, k: u32) -> Placement {
        let ball = part == BearingPart::Ball;
        let (unit, k) = if ball { (k / self.count, k % self.count) } else { (k, 0) };
        let p = self.axis(unit) + if ball { self.ball_at(k as f64) } else { V3::ZERO };
        Placement::upright(p.x, p.y, self.z + if ball { 0.5 * self.width } else { 0.0 }, 0.0)
    }

    /// Point of the line on which the balls lie, seen from the axis of the bearing.
    fn on_circle(&self, angle: f64) -> V3 {
        self.oval.as_ref().map_or_else(|| v2(self.circle(), 0.0).rot_z(angle), |o| o.at(self.circle(), angle))
    }

    /// Center of the ball with this number, seen from the axis of its bearing.
    pub fn ball_at(&self, k: f64) -> V3 {
        self.on_circle(2.0 * PI * k / self.count as f64)
    }

    /// Solid of a part, with a race either bent or `round`. `fit`: accuracy of bent surfaces; `tol`: chord tolerance of the
    /// mesh.
    pub fn build(&self, part: BearingPart, round: bool, fit: f64, tol: f64) -> Result<Solid, String> {
        finished(self.faces(part, round, fit, tol)).map_err(|e| format!("{}: {e}", part.role()))
    }

    pub(crate) fn faces(&self, part: BearingPart, round: bool, fit: f64, tol: f64) -> Solid {
        let mut solid = Solid::default();
        if part == BearingPart::Ball {
            sphere(&mut solid, self.ball, tol);
            return solid;
        }
        let shell = match self.oval.as_ref().filter(|_| !round) {
            None => Shell::round(self.outer, tol),
            Some(oval) => Shell::bent(Box::new(move |_| Some(oval.clone())), oval, self.outer, fit, tol),
        };
        shell.closed(&mut solid, &self.outline(part));
        solid
    }
}

/// Adds the faces of a sphere around the origin: quarters between meridians, which meet at the poles. So all edges are straight
/// lines in the angles that describe the surface.
fn sphere(s: &mut Solid, r: f64, tol: f64) {
    const SECTORS: usize = 4;
    let n = arc_segments(r, FRAC_PI_2, tolerance_at(r, tol), 12f64.to_radians()).max(4);
    let step = FRAC_PI_2 / n as f64;
    let out = |i: usize| v2(1.0, 0.0).rot_z(step * i as f64);
    // the pole at -Z comes first
    let line = |i: usize| -> Vec<V3> {
        (0..=2 * n).map(|j| (step * j as f64 - FRAC_PI_2).sin_cos()).map(|(sin, cos)| (out(i) * cos + V3::Z * sin) * r).collect()
    };
    let poles = [-V3::Z, V3::Z].map(|p| s.vertex(p * r));
    let edges: Vec<usize> = (0..SECTORS)
        .map(|k| {
            let curve = Curve::Circle { center: V3::ZERO, axis: out(k * n).cross(V3::Z), xdir: -V3::Z, radius: r };
            s.edge(curve, poles[0], poles[1], line(k * n))
        })
        .collect();
    for k in 0..SECTORS {
        let next = edges[(k + 1) % SECTORS];
        let mut g: Vec<Vec<V3>> = (0..=n).map(|i| line(k * n + i)).collect();
        for row in &mut g {
            (row[0], row[2 * n]) = (s.vertices[poles[0]], s.vertices[poles[1]]);
        }
        (g[0], g[n]) = (s.edges[edges[k]].poly.clone(), s.edges[next].poly.clone());
        let surface = Surface::Sphere { center: V3::ZERO, axis: V3::Z, xdir: V3::X, radius: r };
        s.face(surface, true, vec![vec![(next, true), (edges[k], false)]], FaceMesh::Grid { g, flip: false });
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn standard_bearings_are_chosen_by_what_is_given() {
        assert_eq!(standard_name([8.0, 22.0, 7.0]), Some("608"));
        assert_eq!(standard_name([8.0, 22.0, 6.0]), None);
        assert_eq!(standard_for([0.0; 3], 11.0..=23.0), Some([8.0, 22.0, 7.0]));
        // of two with the same outer diameter the wider one
        assert_eq!(standard_for([0.0; 3], 11.0..=32.0), Some([12.0, 32.0, 10.0]));
        assert_eq!(standard_for([15.0, 0.0, 0.0], 0.0..=30.0), Some([15.0, 28.0, 7.0]));
        assert_eq!(standard_for([10.0, 0.0, 0.0], 0.0..=20.0), Some([10.0, 19.0, 5.0]));
        assert_eq!(standard_for([0.0, 22.0, 0.0], 0.0..=30.0), Some([8.0, 22.0, 7.0]));
        assert_eq!(standard_for([11.0, 0.0, 0.0], 0.0..=100.0), None);
        for (i, (name, [d, outer, width])) in STANDARD.iter().enumerate() {
            assert!(*d < *outer && *width < 0.5 * (outer - d) + 7.0, "{name}");
            assert_eq!(i >= USUAL, name.starts_with("68") || name.starts_with("69"), "{name}");
        }
    }

    #[test]
    fn balls_are_closed_spheres() {
        for (r, tol) in [(0.05, 0.02), (2.0, 0.02), (2.0, 0.001), (400.0, 0.02)] {
            let mut s = Solid::default();
            sphere(&mut s, r, tol);
            let mut solid = finished(s).unwrap();
            assert_eq!((solid.faces.len(), solid.edges.len(), solid.vertices.len()), (4, 4, 2));
            let mesh = crate::mesh::mesh_solid(&mut solid).unwrap();
            let exact = 4.0 / 3.0 * PI * r.powi(3);
            assert!((mesh.volume() / exact - 1.0).abs() < 0.03 && mesh.volume() < exact, "{r}: {} {exact}", mesh.volume());
        }
    }
}
