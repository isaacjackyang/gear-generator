//! The flexspline behind and below its teeth: a thin cup, a silk hat or a tube, which the wave generator bends into an
//! oval at its open end. The bottom stays round.

use crate::brep::*;
use crate::oval::*;
use crate::params::*;
use crate::turned::*;
use super::ShoulderPlan;
use std::f64::consts::FRAC_PI_2;

/// Steps in the outline below this [mm] are left out.
const NO_STEP: f64 = 0.005;

/// How a flexspline is bent.
#[derive(Clone, Debug)]
pub struct Bend {
    /// At the teeth.
    pub oval: Oval,
    /// Radius in the round shape of what keeps its length.
    pub neutral: f64,
    /// Up to the first height the wall is as oval as at the teeth, from the second one on it is round.
    pub z: [f64; 2],
}

impl Bend {
    /// The oval at a height, nothing where the wall is round.
    pub fn at(&self, z: f64) -> Option<Oval> {
        let [from, to] = self.z;
        if z <= from {
            return Some(self.oval.clone());
        } else if z >= to {
            return None;
        }
        let t = (z - from) / (to - from);
        let lift = self.oval.lift() * (1.0 - t * t * (3.0 - 2.0 * t));
        Some(self.oval.with_lift(lift, self.neutral))
    }
}

/// Thick part of the bottom.
#[derive(Clone, Copy, Debug)]
pub struct Flange {
    /// Inner and outer radius; the middle of a cup begins at the axis.
    pub r: [f64; 2],
    pub thickness: f64,
    /// Radius of the fillet between it and the thin part.
    pub fillet: f64,
}

/// Everything of a flexspline but its teeth, whose end faces lie at z = 0 and z = `teeth`. All radii are those of the round
/// shape.
#[derive(Clone, Debug)]
pub struct Cup {
    pub bottom: FlexBottom,
    /// Length of the teeth.
    pub teeth: f64,
    /// Radius of the tooth roots.
    pub root: f64,
    /// Radii of the hole and of the outside of the wall.
    pub inner: f64,
    pub outer: f64,
    /// Radius of the fillet between the teeth and the wall.
    pub step: f64,
    /// Height of the outer face of the bottom.
    pub length: f64,
    /// Thickness of the thin part of the bottom.
    pub thickness: f64,
    /// Radius of the fillet between wall and bottom on its hollow side.
    pub fillet: f64,
    /// Missing for a tube.
    pub flange: Option<Flange>,
    pub bolts: Option<HoleCircle>,
    pub bore: Bore,
    /// The checked bore.
    pub hole: Option<Hole>,
    /// For a bearing, on the outer face of the bottom.
    pub shoulder: Option<ShoulderPlan>,
    /// Everything on the outer face of the bottom: shoulder and output shaft. Those of a hat are rings around the hole in its
    /// brim.
    pub output: Stack,
    /// Missing in the round shape. The thick part of the bottom always stays round.
    pub bend: Option<Bend>,
}

impl Cup {
    /// Height at which the fillets between wall and bottom begin.
    pub fn round_from(&self) -> f64 {
        self.length - self.thickness - self.fillet
    }

    /// Whether a part of the bottom is thicker.
    fn stepped(&self) -> Option<Flange> {
        self.flange.filter(|f| f.thickness > self.thickness + NO_STEP)
    }

    /// Heights of both faces of the thick part, or of the whole bottom if it is flat.
    pub fn faces(&self) -> [f64; 2] {
        [self.length - self.stepped().map_or(self.thickness, |f| f.thickness), self.length]
    }

    /// Space between the thick part of the bottom, which stays round, and the wall where that is bent most towards it.
    /// `tip`: radius of the tips of the teeth.
    pub fn beside_wall(&self, tip: f64) -> f64 {
        let low = self.faces()[0];
        let (Some(f), Some(oval)) = (self.stepped(), self.bend.as_ref().and_then(|b| b.at(low))) else { return f64::MAX };
        if self.bottom == FlexBottom::Hat {
            let widest = if low < self.teeth + self.step { tip } else { self.outer };
            f.r[0] - oval.at(widest, 0.0).x
        } else {
            oval.at(self.inner, FRAC_PI_2).y - f.r[1]
        }
    }

    /// Largest radius of everything but the teeth.
    pub fn largest(&self) -> f64 {
        self.outline().iter().map(|c| c.0).fold(self.root, f64::max)
    }

    /// A tube as long as the teeth.
    pub(crate) fn bare(&self) -> Cup {
        let output = Stack::new(Side::Right, self.teeth);
        Cup { bottom: FlexBottom::None, length: self.teeth, flange: None, bolts: None, hole: None, shoulder: None, output, ..self.clone() }
    }

    /// Heights of both ends of the bolt holes, which go through everything that is wider than their circle.
    pub fn bolt_ends(&self) -> [f64; 2] {
        let circle = self.bolts.map_or(0.0, |b| b.circle);
        let passed = self.output.sections.iter().take_while(|s| s.r > circle).last();
        [self.faces()[0], passed.map_or(self.length, |s| s.z[1])]
    }

    /// Outline from the end face of the teeth around the bottom to the open end. That of a cup has nothing of what stands on
    /// the bottom.
    pub fn outline(&self) -> Vec<Corner> {
        use Way::*;
        let (inner, outer, length) = (self.inner, self.outer, self.length);
        let mut out = Vec::new();
        let tube = self.bottom == FlexBottom::None;
        if length > self.teeth {
            let begin = self.teeth + self.step;
            out.push((outer + self.step, self.teeth, Arc([outer + self.step, begin])));
            out.push((outer, begin, Line));
        }
        let until = self.bend.as_ref().map(|b| b.z[0]).filter(|z| !tube && *z > self.teeth + self.step + NO_STEP);
        out.extend(until.map(|z| (outer, z, Line)));
        if tube {
            if length > self.teeth {
                out.push((outer, length, Line));
            }
            out.extend([(inner, length, Line), (inner, 0.0, Line)]);
            return out;
        }

        let (t, rho) = (self.thickness, self.fillet);
        // both fillets begin at the same height, so that the wall does not become thinner in between
        let (begin, wide) = (self.round_from(), rho + t);
        let [low, _] = self.faces();
        let flange = self.stepped();
        if self.bottom == FlexBottom::Cup {
            out.push((outer, begin, Arc([outer - wide, begin])));
            out.extend([(outer - wide, length, Line), (0.0, length, Line), (0.0, low, Line)]);
            if let Some(f) = flange {
                let corner = length - t - f.fillet;
                out.extend([(f.r[1], low, Line), (f.r[1], corner, Arc([f.r[1] + f.fillet, corner])), (f.r[1] + f.fillet, length - t, Line)]);
            }
            out.extend([(inner - rho, length - t, Arc([inner - rho, begin])), (inner, begin, Line)]);
        } else {
            out.push((outer, begin, Arc([outer + rho, begin])));
            out.push((outer + rho, length - t, Line));
            let edge = self.flange.map_or(outer, |f| f.r[1]);
            if let Some(f) = flange {
                let corner = length - t - f.fillet;
                out.extend([(f.r[0] - f.fillet, length - t, Arc([f.r[0] - f.fillet, corner])), (f.r[0], corner, Line), (f.r[0], low, Line)]);
            }
            out.push((edge, low, Line));
            let mut r = edge;
            let on_it = self.output.joined();
            for s in &on_it {
                // a ring as wide as the brim goes on from it
                if (r - s.r).abs() >= SAME_RADIUS {
                    out.extend([(r, s.z[0], Line), (s.r, s.z[0], Line)]);
                    r = s.r;
                }
            }
            out.push((r, self.output.end, Line));
            if let (Some(f), false) = (self.flange, on_it.is_empty()) {
                out.extend([(f.r[0], self.output.end, Line), (f.r[0], length, Line)]);
            }
            out.extend([(inner + wide, length, Arc([inner + wide, begin])), (inner, begin, Line)]);
        }
        out.extend(self.bend.as_ref().map(|b| (inner, b.z[0], Line)));
        out.push((inner, 0.0, Line));
        out
    }

    /// Adds everything to the teeth, whose end faces have these outlines. `fit`: accuracy of bent surfaces; `tol`: chord
    /// tolerance of the mesh.
    pub fn build(&self, s: &mut Solid, teeth: [Vec<OEdge>; 2], fit: f64, tol: f64) {
        let (corners, largest) = (self.outline(), self.largest());
        let shell = match &self.bend {
            Some(b) => Shell::bent(Box::new(|z| b.at(z)), &b.oval, largest, fit, tol),
            None => Shell::round(largest, tol),
        };
        let bore = self.hole.map(|hole| BoreFaces::new(s, hole, 0.0, tol));
        let mut openings = bore.as_ref().map_or(Vec::new(), |b| b.openings());
        if let Some(bolts) = &self.bolts {
            openings.extend(bolts.walls(s, bolts.count, self.bolt_ends(), tol));
        }
        let hat = self.bottom == FlexBottom::Hat;
        if !hat && let Some(first) = self.output.build(s, self.length, &openings, |_| Holes::default(), 0.0, tol) {
            // the bore and the holes in the shoulder go on in what stands on the bottom
            openings.push((self.length, first));
        }
        // a hat has several faces at the same height, but only bolt holes
        let circle = self.bolts.map_or(0.0, |b| b.circle);
        let bottom = if self.bottom == FlexBottom::None { f64::MAX } else { self.length - self.thickness };
        let [behind, end] = shell.along(s, &corners, bottom, |z, [from, to]| {
            if hat && !(from..to).contains(&circle) { Vec::new() } else { openings_at(&openings, z).collect() }
        });
        let [open, back] = teeth;
        flat(s, 0.0, false, vec![open, end.outline()]);
        flat(s, self.teeth, true, vec![back, behind.outline()]);
        if let Some(bore) = bore {
            bore.build(s, Vec::new(), 0.0, tol);
        }
    }
}
