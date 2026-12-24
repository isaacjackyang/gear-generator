//! Planet carrier: a round plate beside the planets with a pin or a hole for each of them, and a
//! stepped shaft on its outer side.
//!
//! Own frame: the axis is Z, the side of the plate that faces the planets lies at z = 0.

use crate::brep::*;
use crate::build::finished;
use crate::calc::{in_range, Features, PartPlan};
use crate::geom::*;
use crate::params::*;
use crate::turned::*;

/// Dimensions of a carrier with all automatic ones settled.
#[derive(Clone, Debug)]
pub struct CarrierPlan {
    pub side: Side,
    /// Radius of the plate.
    pub radius: f64,
    pub thickness: f64,
    pub seat: Seat,
    /// Radius of the pins or holes.
    pub seat_radius: f64,
    /// Length of the pins above the plate, 0 if there are holes.
    pub pin_length: f64,
    /// Axes of the planets.
    pub seats: Vec<V3>,
    /// Distance of the planets from the axis.
    pub distance: f64,
    pub shaft: Vec<ShaftStep>,
    pub bore: Bore,
    /// The checked bore.
    pub hole: Option<Hole>,
    /// The plate and the sections of the shaft.
    pub stack: Stack,
    pub place: Placement,
}

/// Play of the planets on their pins, or of their shafts in the holes: the difference of the
/// diameters for a hole or a shaft of the diameter `d` [mm].
fn play(d: f64) -> f64 {
    (0.1 * d).min(0.2)
}

impl CarrierPlan {
    /// `planets`: all planets of the set.
    pub fn new(c: &Carrier, planets: &[PartPlan]) -> Result<CarrierPlan, String> {
        let Features::External { bore, hubs, shafts, .. } = &planets[0].features else {
            unreachable!("planets are external gears")
        };
        let own = stacks(hubs, shafts, planets[0].gear.face_width).map_err(|e| format!("{}: {e}", planets[0].role))?;
        CarrierPlan::checked(c, planets, bore, own).map_err(|e| format!("行星架: {e}"))
    }

    /// `bore`, `own`: the bore and the hubs and shafts of the planets.
    fn checked(c: &Carrier, planets: &[PartPlan], bore: &Bore, own: [Stack; 2]) -> Result<CarrierPlan, String> {
        let PartPlan { gear, place, .. } = &planets[0];
        let some = limits::MIN_STEP..=limits::MAX_LENGTH;
        in_range("盤厚", "carrier.thickness", c.thickness, some.clone())?;
        in_range("軸向間隙", "carrier.gap", c.gap, 0.0..=limits::MAX_LENGTH)?;
        for (zh, en, v) in [("軸銷或孔的直徑", "seat_diameter", c.seat_diameter), ("軸銷長度", "pin_length", c.pin_length)] {
            if v != 0.0 {
                in_range(zh, &format!("carrier.{en}"), v, some.clone()).map_err(|e| format!("{e}；0 = 自動 (0 = automatic)"))?;
            }
        }
        let wall = wall(gear.mn);
        // index of the side of the carrier and of the far one
        let (near, far) = (c.side as usize, 1 - c.side as usize);
        let bore = Hole::new(bore, [own[0].end, own[1].end]);

        // ---- pins or holes
        let toward = &own[near].sections;
        let shaft = toward.iter().filter(|s| !s.en.starts_with("hub")).map(|s| 2.0 * s.r).fold(0.0, f64::max);
        let seat_diameter = match (c.seat, bore.map(|b| 2.0 * b.free_radius())) {
            _ if c.seat_diameter > 0.0 => c.seat_diameter,
            (Seat::Pin, Some(d)) => d - play(d),
            (Seat::Hole, _) if shaft > 0.0 => shaft + play(shaft),
            (Seat::Hole, Some(d)) => d,
            (Seat::Pin, None) => {
                return Err("軸銷需要行星輪有心軸孔 (pins need a bore in the planets: enable planet.bore)".into());
            }
            (Seat::Hole, None) => {
                return Err("行星輪沒有心軸孔，請設定行星架的孔徑 (the planets have no bore; set carrier.seat_diameter)".into());
            }
        };
        let seat_radius = 0.5 * seat_diameter;
        // the plate lies beside everything of the planets that does not fit into its holes
        let beside = toward.iter().rfind(|s| c.seat == Seat::Pin || s.r > seat_radius).map(|s| s.z[near]);
        let z = place.z + beside.unwrap_or([0.0, gear.face_width][near]) + c.side.sign() * c.gap;
        let pin_length = match (c.seat, bore) {
            (Seat::Hole, _) => 0.0,
            _ if c.pin_length > 0.0 => c.pin_length,
            // to the far end of the bore, but not to the bottom of a blind one
            (Seat::Pin, Some(b)) => {
                let left = if b.open[far] { 0.0 } else { (0.1 * (b.z[1] - b.z[0])).min(0.5) };
                (z - place.z - b.z[far]).abs() - left
            }
            (Seat::Pin, None) => (z - place.z - own[far].end).abs(),
        };
        let seats: Vec<V3> = planets.iter().map(|p| v2(p.place.x, p.place.y)).collect();
        let distance = seats[0].xy_norm();
        let n = seats.len();
        // the closest two must not touch, a single one must not cover the axis
        let between = (0..n).map(|i| seats[i].dist(seats[(i + 1) % n]));
        let nearest = if n > 1 { between.fold(f64::MAX, f64::min) } else { 2.0 * distance };
        let max = down(nearest - wall);
        if max < limits::MIN_STEP {
            return Err("行星輪太多或太靠近，之間放不下軸銷或孔 (no room for pins or holes between so many planets)".into());
        }
        if seat_diameter > max + ROUNDING {
            return Err(format!(
                "軸銷或孔的直徑 {seat_diameter:.3} mm 太大，最多 {max} mm (carrier.seat_diameter at most {max})"
            ));
        }

        // ---- plate
        let min = 2.0 * (distance + seat_radius + wall);
        if c.diameter != 0.0 && !(c.diameter >= min - 1e-9 && c.diameter <= limits::MAX_LENGTH) {
            let min = up(min);
            return Err(format!(
                "盤徑 {} 太小，要包住行星輪的軸銷或孔至少需 {min} mm (carrier.diameter must be at least {min}; 0 = automatic)",
                c.diameter
            ));
        }
        let radius = if c.diameter > 0.0 {
            0.5 * c.diameter
        } else {
            distance + seat_radius + (0.8 * seat_radius).max(1.5 * gear.mn).max(wall)
        };

        // ---- shaft and bore
        let mut stack = Stack::new(c.side, 0.0);
        stack.push("盤", "plate", radius, c.thickness);
        stack.push_shaft("軸", "carrier.shaft", &c.shaft)?;
        let inner = distance - seat_radius;
        if let Some(first) = stack.sections.get(1).filter(|s| c.seat == Seat::Hole && s.r > inner - wall + ROUNDING) {
            let max = down(2.0 * (inner - wall));
            return Err(if max < limits::MIN_STEP {
                format!("行星輪的孔之間放不下{} (no room for {} between the holes for the planets)", first.zh, first.en)
            } else {
                format!(
                    "{}直徑 {} mm 會蓋住行星輪的孔，最多 {max} mm ({}.diameter covers the holes for the planets, at most {max})",
                    first.zh,
                    2.0 * first.r,
                    first.en
                )
            });
        }
        // the bore must not run into the pins or holes
        let mut plate = stack.sections[0].clone();
        plate.zh = if c.seat == Seat::Pin { "行星輪軸銷" } else { "行星輪孔" }.into();
        (plate.en, plate.r) = ("seats of the planets".into(), inner);
        let mut sections: Vec<&Section> = [&plate].into_iter().chain(&stack.sections[1..]).collect();
        if c.side == Side::Left {
            sections.reverse();
        }
        let hole = Hole::checked(&c.bore, "carrier.bore", &sections, wall)?;
        Ok(CarrierPlan {
            side: c.side,
            radius,
            thickness: c.thickness,
            seat: c.seat,
            seat_radius,
            pin_length,
            seats,
            distance,
            shaft: c.shaft.clone(),
            bore: c.bore.clone(),
            hole,
            stack,
            place: Placement::upright(0.0, 0.0, z, 0.0),
        })
    }

    /// Heights of the pins in the frame of the carrier.
    pub fn pins(&self) -> [f64; 2] {
        let end = -self.side.sign() * self.pin_length;
        [end.min(0.0), end.max(0.0)]
    }

    pub fn build(&self, tol: f64) -> Result<Solid, String> {
        finished(self.faces(tol)).map_err(|e| format!("行星架: {e}"))
    }

    pub(crate) fn faces(&self, tol: f64) -> Solid {
        let mut solid = Solid::default();
        let s = &mut solid;
        let up = self.side == Side::Right;
        let bore = self.hole.map(|hole| BoreFaces::new(s, hole, 0.0, tol));
        let mut openings = bore.as_ref().map_or(Vec::new(), |b| b.openings());
        let outer = self.stack.sections[0].z[self.side as usize];
        for &axis in &self.seats {
            let ring = |s: &mut Solid, z: f64| circle_ring(s, axis.with_z(z), self.seat_radius, 0.0, tol);
            let base = ring(s, 0.0);
            openings.push((0.0, base.edges()));
            let end = ring(s, if self.seat == Seat::Pin { -self.side.sign() * self.pin_length } else { outer });
            let wall = Cylinder { axis, r: self.seat_radius, alpha: 0.0, outward: self.seat == Seat::Pin };
            // the pins stand on the inner side, the holes go to the outer one
            let (bot, top) = if up == (self.seat == Seat::Hole) { (&base, &end) } else { (&end, &base) };
            wall.between(s, bot, top, Holes::default(), tol);
            if self.seat == Seat::Pin {
                flat(s, -self.side.sign() * self.pin_length, !up, vec![end.edges()]);
            } else {
                openings.push((outer, end.edges()));
            }
        }
        let outline = self.stack.build(s, 0.0, &openings, |_| Holes::default(), 0.0, tol).expect("a carrier has a plate");
        flat(s, 0.0, !up, [outline].into_iter().chain(openings_at(&openings, 0.0)).collect());
        if let Some(bore) = bore {
            bore.build(s, Vec::new(), 0.0, tol);
        }
        solid
    }
}
