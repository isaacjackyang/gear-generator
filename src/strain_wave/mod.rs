//! Strain wave gear (harmonic drive): an elliptical wave generator bends a thin toothed cup, the flexspline, so that its
//! teeth reach into those of the rigid circular spline at both ends of the long axis. The circular spline has two teeth
//! more, so with every turn of the wave generator the flexspline falls back by two teeth.
//!
//! In the simple kind an arm with two ordinary ball bearings takes the place of the ellipse with its flexible bearing.
//!
//! In the assembly the axis is Z and the long axis points along X. The teeth of the flexspline begin at z = 0, its open
//! end; its bottom lies at the other end.

mod arm;
mod bearing;
mod bottom;
mod cup;
mod teeth;

pub use arm::Arm;
pub use bearing::{standard_name, Bearing, BearingPart, STANDARD};
pub use bottom::ShoulderPlan;
pub use cup::{Bend, Cup, Flange};
pub use teeth::{CircularTeeth, FlexTeeth, Motion, Wave};

use crate::brep::*;
use crate::calc::*;
use crate::geom::*;
use crate::oval::*;
use crate::params::*;
use crate::turned::*;
use bearing::standard_for;
use std::f64::consts::{FRAC_PI_2, PI};

/// Thickness of the rim below the teeth in relation to the pitch diameter.
const RIM: f64 = 1.0 / 80.0;

/// Thickness of a flexible bearing, from its hole to its outside, in relation to the pitch diameter.
const BEARING: f64 = 0.135;

/// How far the ellipse may stand out in relation to the radius of its circle.
const FLATTEST: f64 = 0.35;

/// The same for a flexspline between two rollers, in relation to the radius of the middle of its rim. They bend it more.
const PULLED_MOST: f64 = 0.3;

/// Outer diameter of ordinary bearings in relation to the inner diameter of the flexspline.
const ROLLER: f64 = 0.4;

/// Smallest distance [modules] at which the teeth pass each other at the short axis.
const PASSING: f64 = 0.1;

/// Strain of the rim [%] that steel withstands all the time.
const GOOD_STRAIN: f64 = 0.25;

/// Balls below this diameter [mm] are hard to get.
const SMALL_BALL: f64 = 0.5;

/// Smallest difference of the thicknesses of rim and wall [mm].
const STEP: f64 = 0.01;

/// The flexspline: its teeth, and how the wave generator bends them.
#[derive(Clone, Debug)]
pub struct Flex {
    pub teeth: FlexTeeth,
    /// Missing in the round shape.
    pub oval: Option<Oval>,
}

/// What only the contact of a strain wave gear has.
#[derive(Clone, Debug, serde::Serialize)]
pub struct WaveMesh {
    /// How far the wave generator pushes the flexspline outwards at its long axis [mm].
    pub deflection: f64,
    /// Long and short diameter of the wave generator [mm]. That of two bearings has no short one.
    pub generator_long_diameter: f64,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub generator_short_diameter: Option<f64>,
    /// Between the axes of two ordinary bearings [mm].
    #[serde(skip_serializing_if = "Option::is_none")]
    pub bearing_distance: Option<f64>,
    /// Free space between them [mm].
    #[serde(skip_serializing_if = "Option::is_none")]
    pub bearing_gap: Option<f64>,
    /// Share of all teeth that carry the load at the same time.
    pub teeth_in_contact_percent: f64,
    /// Distance between the tips of both gears at the short axis, where they pass each other [mm].
    pub tip_clearance: f64,
    /// Strain below the teeth of the flexspline, where it is bent most.
    pub rim_strain_percent: f64,
    /// Turns of the wave generator for one turn of the circular spline if the flexspline stands still.
    pub ratio_with_fixed_flexspline: f64,
}

/// Solid of the elliptical part of the wave generator. Returns the outlines of its left and its right face.
pub(crate) fn build_generator(s: &mut Solid, oval: &Oval, width: f64, fit: f64, tol: f64) -> [Vec<OEdge>; 2] {
    let shell = Shell::bent(Box::new(|_| Some(oval.clone())), oval, oval.round, fit, tol);
    let rims = [0.0, width].map(|z| shell.rim(s, oval.round, z));
    shell.between(s, &rims[0], &rims[1], Way::Line);
    rims.map(|r| r.outline())
}

/// The round shape of a flexspline, as it is made; nothing for other parts, which keep their shape.
pub fn unbent(pp: &PartPlan) -> Option<PartPlan> {
    let mut round = pp.clone();
    let (Kind::Flex(flex), Features::Cup(cup)) = (&mut round.gear.kind, &mut round.features) else { return None };
    flex.oval = None;
    cup.bend = None;
    Some(round)
}

/// What bends the flexspline.
#[derive(Clone, Copy)]
enum Drive<'a> {
    Cam(&'a WaveGenerator, &'a FlexBearing),
    Arm(&'a WaveArm, &'a ArmBearings),
}

/// What is settled before the parts in the flexspline are chosen.
struct Frame<'a> {
    flexspline: &'a Flexspline,
    /// Module, pitch diameter and width of the teeth.
    m: f64,
    d: f64,
    face: f64,
    /// Radii of the roots and of the tips of the teeth, and how far the flexspline is pushed outwards.
    root: f64,
    tip: f64,
    lift: f64,
    /// Automatic dimensions are multiples of these.
    unit: f64,
    fine: f64,
}

/// The parts in the flexspline, and how they bend it.
struct Inside {
    /// Radius of the hole of the flexspline in its round shape.
    inner: f64,
    oval: Oval,
    bearing: Option<Bearing>,
    /// The part that is driven.
    part: PartPlan,
    /// Up to this height the flexspline has to be as oval as at its teeth.
    supported: f64,
    /// Upper end of all this, first without and then with hubs and shafts.
    end: f64,
    reach: f64,
}

impl Frame<'_> {
    fn middle(&self) -> f64 {
        0.5 * self.face
    }

    /// Radius of the hole of the flexspline, at least `least`. `help`: how else there would be room.
    fn hole(&self, least: f64, help: [&str; 2]) -> Result<f64, String> {
        let max = down(2.0 * (self.root - limits::FLEX_WALL - STEP));
        if least > max {
            return Err(format!(
                "柔輪太小，彎曲後放不下波產生器，請增加齒數或加大模數{} (the flexspline is too small for a wave generator: use more \
                 teeth or a larger module{})",
                help[0], help[1]
            ));
        }
        let automatic = rounded(2.0 * (self.root - (RIM * self.d).max(0.1)), self.fine, f64::floor).max(least).min(max);
        Ok(0.5 * given("柔輪內徑", "flexspline.inner_diameter", self.flexspline.inner_diameter, automatic, least..=max)?)
    }

    /// An elliptical wave generator, usually with a flexible bearing around it.
    fn cam(&self, generator: &WaveGenerator, bearing: &FlexBearing, msg: &mut Messages) -> Result<Inside, String> {
        let Frame { m, d, face, root, lift, fine, .. } = *self;
        let least_cam = up(2.0 * lift / FLATTEST);
        let races = if bearing.mode == FlexBearingMode::None { 0.0 } else { 2.0 * (2.0 * limits::FLEX_WALL + limits::MIN_STEP) };
        let help = if races > 0.0 { ["，或不用柔性軸承", ", or bearing.mode none"] } else { ["", ""] };
        let inner = self.hole(up(least_cam + races), help)?;
        let middle = self.middle();
        let mut cam = inner;
        let mut set = None;
        if bearing.mode != FlexBearingMode::None {
            let most = down(2.0 * inner - races).max(least_cam);
            // the bearings of small gears have to be thinner so that their hole is large enough for the ellipse
            let automatic = rounded(2.0 * (inner - BEARING * d), fine, f64::round).max(up(1.15 * least_cam)).min(most);
            cam = 0.5 * given("軸承內徑", "bearing.inner_diameter", bearing.inner_diameter, automatic, least_cam..=most)?;
            let space = inner - cam;
            let largest = down(space - 2.0 * limits::FLEX_WALL).max(limits::MIN_STEP);
            let automatic = rounded(space / 1.5, fine, f64::round).max(limits::MIN_STEP).min(largest);
            let ball = 0.5 * given("鋼珠直徑", "bearing.ball_diameter", bearing.ball_diameter, automatic, limits::MIN_STEP..=largest)?;
            if bearing.mode == FlexBearingMode::Make && 2.0 * ball < SMALL_BALL {
                msg.warnings.push(format!(
                    "鋼珠直徑只有 {:.3} mm，很難買到也很難組裝：請減小軸承內徑，或加大柔輪 (the balls have a diameter of only {:.3} mm and \
                     are hard to get and to assemble: use a smaller bearing.inner_diameter or a larger flexspline)",
                    2.0 * ball,
                    2.0 * ball
                ));
            }
            let least = up(Bearing::least_width(ball));
            let automatic = rounded(3.2 * ball, fine, f64::round).max(least);
            let width = given("軸承寬度", "bearing.width", bearing.width, automatic, least..=limits::MAX_LENGTH)?;
            let circle = 0.5 * (inner + cam);
            let mut balls = Bearing {
                made: bearing.mode == FlexBearingMode::Make,
                inner: cam,
                outer: inner,
                width,
                ball,
                count: 0,
                z: middle - 0.5 * width,
                oval: Some(Oval::new(cam, lift, circle)),
                apart: 0.0,
            };
            let most = balls.most();
            balls.count = if bearing.ball_count == 0 {
                ((0.75 * PI * circle / ball) as u32).clamp(*limits::BALLS.start(), most.max(*limits::BALLS.start()))
            } else {
                in_range("鋼珠數量", "bearing.ball_count", bearing.ball_count, *limits::BALLS.start()..=most.max(*limits::BALLS.start()))
                    .map_err(|e| format!("{e}；0 = 自動 (0 = automatic)"))?;
                bearing.ball_count
            };
            if balls.count > most {
                return Err(format!(
                    "鋼珠直徑 {} mm 太大，連 {} 顆都排不下 (the balls are too large, there is no room for {})",
                    2.0 * ball,
                    balls.count,
                    balls.count
                ));
            }
            set = Some(balls);
        }
        let automatic = set.as_ref().map_or(face, |b| b.width);
        let width = given("波產生器厚度", "generator.width", generator.width, automatic, limits::FACE_WIDTH)?;
        let oval = Oval::new(cam, lift, 0.5 * (inner + root));
        let gear = GearGeom::special(m, 1, cam, [oval.long, oval.short], width, Kind::Oval(Box::new(oval.clone())));
        let end = middle + 0.5 * width;
        Ok(Inside {
            inner,
            oval,
            supported: middle + 0.5 * set.as_ref().map_or(width, |b| b.width),
            bearing: set,
            part: part("wave_generator", "波產生器", gear, ext_features(&generator.as_gear()), middle - 0.5 * width),
            end,
            reach: end + beside(&generator.hub_right, &generator.shaft_right),
        })
    }

    /// An arm with two ordinary bearings.
    fn arm(&self, arm: &WaveArm, bearings: &ArmBearings, msg: &mut Messages) -> Result<Inside, String> {
        let Frame { m, root, lift, unit, fine, .. } = *self;
        let all = limits::MIN_STEP..=limits::MAX_LENGTH;
        let (middle, gap) = (self.middle(), wall(m));
        // the middle of the rim lies between the hole and the roots
        let inner = self.hole(up(2.0 * lift / PULLED_MOST * 2.0 - 2.0 * root).max(limits::MIN_STEP), ["，或減小變形係數", ", or a smaller profile.deflection"])?;
        let oval = Oval::pulled(inner, lift, 0.5 * (inner + root));

        // ---- bearings: they must not touch each other, and only the flexspline where it is bent most
        let races = 2.0 * (2.0 * limits::FLEX_WALL + limits::MIN_STEP);
        let least = up(races + limits::MIN_STEP);
        let [beside_each_other, bent] = largest_bearings(&oval, m);
        let most = beside_each_other.min(bent);
        if most < least {
            // a larger hole may be enough
            let fits = |r: f64| largest_bearings(&Oval::pulled(r, lift, 0.5 * (r + root)), m).iter().all(|most| *most >= least);
            let [mut small, mut large] = [inner, 0.5 * down(2.0 * (root - limits::FLEX_WALL - STEP))];
            return Err(if fits(large) {
                for _ in 0..60 {
                    let r = 0.5 * (small + large);
                    *if fits(r) { &mut large } else { &mut small } = r;
                }
                let least = up(2.0 * large);
                format!(
                    "柔輪內徑太小，放不下兩個軸承，至少需 {least} mm (no room for two bearings: flexspline.inner_diameter must be at least \
                     {least})"
                )
            } else {
                "柔輪太小，放不下兩個軸承，請增加齒數或加大模數 (the flexspline is too small for two bearings: use more teeth or a larger \
                 module)"
                    .into()
            });
        }
        let asked = [bearings.inner_diameter, bearings.outer_diameter, bearings.width];
        let usual = 2.0 * ROLLER * inner;
        // with a given hole the outside has to be larger than that, and between two standard sizes there is room
        let range = if asked[1] != 0.0 {
            asked[1]..=asked[1]
        } else if asked[0] != 0.0 {
            0.0..=usual.max(3.0 * asked[0]).min(most)
        } else {
            0.5 * usual..=usual.min(most)
        };
        let standard = standard_for(asked, range);
        let automatic = standard.map_or(rounded(usual.max(asked[0] / 0.6), fine, f64::floor), |s| s[1]).max(least).min(most);
        let outer = given("軸承外徑", "bearings.outer_diameter", asked[1], automatic, least..=most).map_err(|e| {
            let (zh, en) = if beside_each_other <= bent {
                ("再大兩個軸承會互相碰到", "larger ones would touch each other")
            } else {
                ("再大就不只在長軸兩端碰到柔輪", "larger ones would not only touch the flexspline at the long axis")
            };
            format!("{e}；{zh} ({en})")
        })?;
        let widest = down(outer - races);
        let automatic = standard.map_or(rounded(0.36 * outer, fine, f64::round), |s| s[0]).max(limits::MIN_STEP).min(widest);
        let hole = given("軸承內徑", "bearings.inner_diameter", asked[0], automatic, limits::MIN_STEP..=widest)?;
        let automatic = standard.map_or(rounded(0.32 * outer, fine, f64::round), |s| s[2]).max(*limits::FACE_WIDTH.start());
        let width = given("軸承寬度", "bearings.width", asked[2], automatic, limits::FACE_WIDTH)?;
        let size = [hole, outer, width];
        let apart = inner + lift - 0.5 * outer;
        let set = Bearing::pair(bearings.enabled, size, apart, middle - 0.5 * width);
        let name = standard_name(size);
        msg.notes.push(format!(
            "兩個軸承的尺寸為 {hole} × {outer} × {width} mm{}，中心距 {:.3} mm (both bearings are {hole} x {outer} x {width} mm{}, their \
             axes {:.3} mm apart)",
            name.map_or(String::new(), |n| format!("（標準深溝滾珠軸承 {n}）")),
            2.0 * apart,
            name.map_or(String::new(), |n| format!(", standard deep groove ball bearings {n}")),
            2.0 * apart
        ));

        // ---- pins or holes, and the raised rings around them
        let pins = arm.seat == Seat::Pin;
        let middle_of_race = down(0.5 * (hole + outer));
        let seat = if pins {
            given("軸銷直徑", "arm.seat_diameter", arm.seat_diameter, hole, limits::MIN_STEP..=hole)?
        } else {
            given("軸承孔徑", "arm.seat_diameter", arm.seat_diameter, hole, limits::MIN_STEP..=down(2.0 * (apart - gap)).max(limits::MIN_STEP))?
        };
        let pin_length = if pins { given("軸銷長度", "arm.pin_length", arm.pin_length, width, all.clone())? } else { 0.0 };
        let spacer = if arm.spacer.enabled {
            let least = up(seat.max(hole) + 2.0 * limits::MIN_STEP);
            let most = middle_of_race.max(least);
            let automatic = rounded(hole + 0.25 * (outer - hole), fine, f64::round).max(least).min(most);
            let diameter = given("墊高圈直徑", "arm.spacer.diameter", arm.spacer.diameter, automatic, least..=most)?;
            let automatic = rounded(0.1 * width, fine, f64::ceil);
            let height = given("墊高圈高度", "arm.spacer.height", arm.spacer.height, automatic, all.clone())?;
            Some([0.5 * diameter, height])
        } else {
            msg.warnings.push(
                "沒有墊高圈，轉臂會磨到軸承外圈；請啟用墊高圈，或自行加墊片 (without raised rings the arm rubs against the outer races of \
                 the bearings: enable arm.spacer or add washers)"
                    .into(),
            );
            None
        };

        // ---- plate
        let thickness = {
            let automatic = rounded(0.6 * width, unit, f64::round).max(unit).max(limits::MIN_STEP);
            given("轉臂厚度", "arm.thickness", arm.thickness, automatic, all.clone())?
        };
        let raised = spacer.map_or(0.5 * seat, |s| s[0]);
        let around = up(2.0 * (raised + gap));
        let body = arm.as_gear();
        let half = if arm.shape == ArmShape::Bar {
            // the hub should stand on the bar, and its ends should not reach the flexspline
            let hub = 2.0 * (middle_of(&body) + gap);
            let most = down(outer - 2.0 * gap).max(around);
            let automatic = rounded((0.7 * outer).max(hub), unit, f64::round).max(up(hub)).max(around).min(most);
            let across = given("長條寬度", "arm.width", arm.width, automatic, around..=limits::MAX_LENGTH)?;
            let least = up(across.max(2.0 * (apart + raised + gap)));
            let automatic = (2.0 * apart + across).max(least);
            let length = given("長條全長", "arm.length", arm.length, automatic, least..=limits::MAX_LENGTH)?;
            [0.5 * length, 0.5 * across]
        } else {
            let least = up(2.0 * (apart + raised + gap));
            let automatic = rounded(2.0 * (oval.short - gap), fine, f64::floor).max(least);
            let r = 0.5 * given("圓盤直徑", "arm.length", arm.length, automatic, least..=limits::MAX_LENGTH)?;
            [r, r]
        };
        let plan = Arm {
            shape: arm.shape,
            half,
            thickness,
            seat: arm.seat,
            seats: HoleCircle { count: 2, hole: 0.5 * seat, circle: apart, first: 0.0 },
            pin_length,
            spacer,
        };
        let z = middle - 0.5 * width - plan.top();
        let end = (middle + 0.5 * width).max(z + plan.end());
        let gear = GearGeom::special(m, 1, apart, half, thickness, Kind::Arm(Box::new(plan)));
        Ok(Inside {
            inner,
            oval,
            supported: middle + 0.5 * width,
            bearing: Some(set),
            part: part("arm", "轉臂", gear, ext_features(&body), z),
            end,
            reach: z + thickness + beside(&arm.hub_right, &arm.shaft_right),
        })
    }
}

/// Largest outer diameters of two ordinary bearings in a flexspline whose hole has this shape: that at which they would touch
/// each other, and that at which they would touch the flexspline not only at the ends of the long axis.
pub fn largest_bearings(oval: &Oval, module: f64) -> [f64; 2] {
    [down(oval.long - 0.5 * wall(module)), down(2.0 * oval.sharpest)]
}

/// Length of a hub and the shaft on it.
fn beside(hub: &Hub, shaft: &[ShaftStep]) -> f64 {
    let hub = hub.enabled.then_some(hub.length).into_iter();
    hub.chain(shaft.iter().map(|s| s.length)).map(|l| l.max(0.0)).sum()
}

fn part(name: &str, role: &str, gear: GearGeom, features: Features, z: f64) -> PartPlan {
    PartPlan { name: name.into(), role: role.into(), gear, features, place: Placement::upright(0.0, 0.0, z, 0.0) }
}

pub(crate) fn plan(spec: &GearSpec) -> Result<Plan, String> {
    let (profile, flexspline, circular_spline, drive) = match &spec.assembly {
        Assembly::StrainWave { profile, flexspline, circular_spline, generator, bearing } => {
            (profile, flexspline, circular_spline, Drive::Cam(generator, bearing))
        }
        Assembly::StrainWaveLite { profile, flexspline, circular_spline, arm, bearings } => {
            (profile, flexspline, circular_spline, Drive::Arm(arm, bearings))
        }
        _ => unreachable!("only for strain wave gears"),
    };
    let common = &spec.common;
    let (m, face) = (common.module, common.face_width);
    let mut msg = Messages::default();
    in_range("模數", "module", m, limits::MODULE)?;
    in_range("厚度 (齒寬)", "face_width", face, limits::FACE_WIDTH)?;
    in_range("背隙", "backlash", common.backlash, 0.0..=m)?;
    in_range("柔輪齒數", "flexspline.teeth", flexspline.teeth, limits::FLEX_TEETH)?;
    in_range("齒冠係數", "profile.addendum", profile.addendum, limits::WAVE_ADDENDUM)?;
    in_range("頂隙係數", "profile.clearance", profile.clearance, limits::WAVE_CLEARANCE)?;
    in_range("變形係數", "profile.deflection", profile.deflection, limits::DEFLECTION)?;
    in_range("齒根圓角係數", "profile.root_fillet", profile.root_fillet, limits::ROOT_FILLET)?;
    let involute = profile.form == WaveForm::Involute;
    if involute {
        in_range("壓力角", "pressure_angle", common.pressure_angle, limits::PRESSURE_ANGLE)?;
    }

    // ---- teeth of the flexspline
    let z = flexspline.teeth;
    let pitch = 0.5 * m * z as f64;
    let d = 2.0 * pitch;
    let (addendum, clearance) = (profile.addendum * m, profile.clearance * m);
    let lift = profile.deflection * m;
    let dedendum = profile.addendum + profile.clearance + profile.deflection - 1.0;
    let root = pitch - dedendum * m;
    let alpha = if involute { common.pressure_angle.to_radians() } else { 0.0 };
    // the straight flank of a hob has to reach as deep as the tips of the other teeth
    let hob = if involute { profile.clearance / (1.0 - alpha.sin()) } else { f64::MAX };
    let mut flex = GearGeom {
        alpha_n: alpha,
        alpha_t: alpha,
        rb: pitch * alpha.cos(),
        thinning: 0.5 * common.backlash,
        hf_coef: dedendum,
        rho_coef: profile.root_fillet.min(hob),
        ..GearGeom::special(m, z, pitch, [pitch + addendum, root], face, Kind::Plain)
    };
    let wave = if let Drive::Cam(..) = drive { Wave::Cam } else { Wave::Rollers };
    let teeth = FlexTeeth::new(profile.form, wave, &flex).map_err(|e| match involute {
        // the messages about usual gears name parameters that do not exist here
        true => format!(
            "柔輪: 這個壓力角的漸開線齒做不出這樣的齒高，請減小齒冠係數、頂隙係數、變形係數或壓力角 (the involute teeth cannot be that high: \
             use a smaller profile.addendum, profile.clearance, profile.deflection or pressure_angle)"
        ),
        false => format!("柔輪: {e}"),
    })?;
    if teeth.tip < flex.ra {
        msg.notes.push(format!(
            "柔輪: 齒頂變尖，齒頂圓直徑由 {:.3} 縮小為 {:.3} mm (pointed tip truncated)",
            2.0 * flex.ra,
            2.0 * teeth.tip
        ));
    }
    if teeth.fillet < profile.root_fillet * m - 1e-6 {
        msg.notes.push(format!("柔輪: 齒根圓角半徑縮小為 {:.3} mm (root fillet radius reduced)", teeth.fillet));
    }
    let working = teeth.pressure_angle();
    (flex.ra, flex.form, flex.alpha_n, flex.alpha_t) = (teeth.tip, root, working, working);

    // ---- what lies in the flexspline
    // automatic dimensions are multiples of these, for a pitch diameter of 50 mm of 1, 0.1 and 0.01 mm
    let unit = 10f64.powf((d / 20.0).log10().floor());
    let fine = 0.1 * unit;
    let frame = Frame { flexspline, m, d, face, root, tip: teeth.tip, lift, unit, fine };
    let inside = match drive {
        Drive::Cam(generator, bearing) => frame.cam(generator, bearing, &mut msg)?,
        Drive::Arm(arm, bearings) => frame.arm(arm, bearings, &mut msg)?,
    };
    let (inner, oval) = (inside.inner, &inside.oval);

    // ---- how they bend the flexspline
    let neutral = 0.5 * (inner + root);
    let tip = pitch + m - addendum;
    let passing = tip - oval.at(teeth.tip, FRAC_PI_2).xy_norm();
    if passing < (PASSING - 1e-9) * m {
        let most = down(profile.addendum - 0.5 * (PASSING - passing / m));
        let zh = if most >= *limits::WAVE_ADDENDUM.start() { format!("最多 {most}，或加大變形係數") } else { "請加大變形係數".into() };
        let en = if most >= *limits::WAVE_ADDENDUM.start() {
            format!("profile.addendum at most {most} here, or a larger profile.deflection")
        } else {
            "use a larger profile.deflection".into()
        };
        return Err(format!(
            "齒冠係數 {} 太大，兩齒輪的齒頂在短軸處無法互相通過，{zh} (the teeth cannot pass each other at the short axis: {en})",
            profile.addendum
        ));
    }
    let circular = CircularTeeth::new(&teeth, oval, tip, clearance).map_err(|e| {
        // the teeth of a thick flexspline are moved sideways much more
        let thick = root - inner > 2.0 * RIM * d;
        format!("剛輪: {e}{}", if thick { "；或加大柔輪內徑 (or a larger flexspline.inner_diameter)" } else { "" })
    })?;
    // the outside of the rim is bent most at the ends of the long axis
    let sharpest = oval.sharpest + neutral - oval.round;
    let strain = 100.0 * (root - neutral) * (1.0 / sharpest - 1.0 / neutral);
    if strain > GOOD_STRAIN {
        msg.warnings.push(format!(
            "柔輪齒根下方的彎曲應變達 {strain:.2}%，鋼製柔輪建議 {GOOD_STRAIN}% 以下：請增加齒數、減小變形係數或減薄柔輪；塑膠可以承受較大的應變 \
             (the flexspline is strained by {strain:.2} %, steel withstands about {GOOD_STRAIN} %: use more teeth, less deflection or \
             a thinner flexspline; plastics withstand more)"
        ));
    }

    // ---- circular spline
    let gap = wall(m);
    let bolts = &circular_spline.bolts;
    let ring_width = given("剛輪寬度", "circular_spline.width", circular_spline.width, face, limits::FACE_WIDTH)?;
    let least = up(2.0 * circular.root + 0.5 * m);
    let for_bolts = if bolts.enabled { 2.0 * (circular.root + bolts.diameter.max(0.0) + 4.0 * gap) } else { 0.0 };
    let automatic = rounded(1.4 * d, unit, f64::round).max(rounded(for_bolts.max(least), fine, f64::ceil)).min(limits::MAX_LENGTH);
    let diameter =
        given("剛輪外徑", "circular_spline.outer_diameter", circular_spline.outer_diameter, automatic, least..=limits::MAX_LENGTH)?;
    let bolts = if bolts.enabled {
        let space = BoltSpace {
            en: "circular_spline.bolts",
            inner: circular.root,
            outer: 0.5 * diameter,
            between: ["剛輪的齒根與外緣之間", "between the tooth roots and the edge of the circular spline"],
            wall: gap,
            unit: fine,
        };
        let advice = |width: f64| {
            let least = up(2.0 * (circular.root + width));
            Some([format!("剛輪外徑至少需 {least} mm"), format!("circular_spline.outer_diameter at least {least}")])
        };
        Some(bolt_circle(bolts, &space, advice)?)
    } else {
        None
    };
    let ring = GearGeom {
        internal: true,
        alpha_n: working,
        alpha_t: working,
        thinning: 0.5 * common.backlash,
        ..GearGeom::special(m, z + 2, pitch + m, [tip, circular.root], ring_width, Kind::Circular(Box::new(circular.clone())))
    };
    let ring_z = frame.middle() - 0.5 * ring_width;
    let cup = frame.cup(&inside, ring_z + ring_width, &mut msg)?;

    // ---- parts
    let Inside { oval, bearing: set, part: driven, .. } = inside;
    let pair = set.as_ref().filter(|b| b.apart > 0.0);
    let from = if pair.is_some() { "arm" } else { "wave generator" };
    let mesh = MeshInfo {
        between: "flexspline-circular_spline".into(),
        parts: [0, 1],
        internal: true,
        center_distance: 0.0,
        shaft_angle_deg: None,
        working_pressure_angle_deg: working.to_degrees(),
        transverse_contact_ratio: circular.contact * z as f64,
        overlap_ratio: 0.0,
        interference: None,
        cam: None,
        wave: Some(WaveMesh {
            deflection: lift,
            generator_long_diameter: 2.0 * oval.long,
            generator_short_diameter: driven.gear.oval().map(|o| 2.0 * o.short),
            bearing_distance: pair.map(|b| 2.0 * b.apart),
            bearing_gap: pair.map(|b| 2.0 * (b.apart - b.outer)),
            teeth_in_contact_percent: 100.0 * circular.contact,
            tip_clearance: passing,
            rim_strain_percent: strain,
            ratio_with_fixed_flexspline: 0.5 * (z + 2) as f64,
        }),
    };
    flex.kind = Kind::Flex(Box::new(Flex { teeth, oval: Some(oval) }));
    let parts = vec![
        part("flexspline", "柔輪", flex, Features::Cup(Box::new(cup)), 0.0),
        part("circular_spline", "剛輪", ring, Features::Ring { outer_radius: 0.5 * diameter, bolts }, ring_z),
        driven,
    ];
    Ok(Plan {
        parts,
        carrier: None,
        rollers: None,
        bearing: set,
        meshes: vec![mesh],
        ratio: Some((format!("{from}→flexspline (circular spline fixed, opposite direction)"), 0.5 * z as f64)),
        msg,
    })
}

/// Warnings about hubs, shafts and flanges that run into other parts.
pub(crate) fn clashes(plan: &Plan) -> Vec<String> {
    let [flexspline, ring, driven] = &plan.parts[..] else { return Vec::new() };
    let (Features::Cup(cup), Features::Ring { outer_radius, .. }) = (&flexspline.features, &ring.features) else { return Vec::new() };
    let (Features::External { hubs, shafts, .. }, Some(bend)) = (&driven.features, &cup.bend) else { return Vec::new() };
    let Ok(stacks) = stacks(hubs, shafts, driven.gear.length()) else { return Vec::new() };
    let arm = driven.gear.arm();
    let touch = 1e-6;
    let mut out = Vec::new();

    // ---- what the parts leave free around the axis: heights and radius
    struct Obstacle {
        zh: &'static str,
        en: &'static str,
        z: [f64; 2],
        free: f64,
    }
    let place = |z: f64| z + ring.place.z;
    let mut obstacles = vec![Obstacle { zh: "剛輪", en: "circular_spline", z: [place(0.0), place(ring.gear.length())], free: ring.gear.ra }];
    if let Some(b) = &plan.bearing {
        let z = [b.z, b.z + b.width];
        obstacles.push(if arm.is_some() {
            Obstacle { zh: "兩個軸承", en: "bearings", z, free: b.apart - b.outer }
        } else {
            Obstacle { zh: "柔性軸承", en: "bearing", z, free: bend.oval.short }
        });
    }
    let bottom = cup.faces();
    if cup.bottom == FlexBottom::Hat && cup.output.end > cup.length {
        // the shoulder is a ring that goes on from the brim
        let z = [cup.length, cup.output.end];
        obstacles.push(Obstacle { zh: "柔輪的肩部", en: "shoulder of the flexspline", z, free: cup.flange.map_or(0.0, |f| f.r[0]) });
    }
    if cup.bottom == FlexBottom::Cup {
        let end = cup.output.end;
        match &cup.hole {
            Some(h) if h.open[0] => {
                obstacles.push(Obstacle { zh: "柔輪的底部", en: "bottom of the flexspline", z: [bottom[0], h.z[1]], free: h.free_radius() });
                obstacles.push(Obstacle { zh: "柔輪的底部", en: "bottom of the flexspline", z: [h.z[1], end], free: 0.0 });
            }
            _ => obstacles.push(Obstacle { zh: "柔輪的底部", en: "bottom of the flexspline", z: [bottom[0], end], free: 0.0 }),
        }
    }
    // the hole of the flexspline at a height and an angle from the long axis
    let wall = |z: f64, angle: f64| bend.at(z).map_or_else(|| v2(cup.inner, 0.0).rot_z(angle), |o| o.at(cup.inner, angle));
    // the elliptical part itself fits into everything but the bottom
    let body = driven.gear.oval().map(|o| Section {
        zh: "橢圓凸輪".into(),
        en: "elliptical part".into(),
        r: o.short - 2.0 * touch,
        z: [0.0, driven.gear.length()],
    });
    for s in stacks.iter().flat_map(|s| &s.sections).chain(&body) {
        let z = s.z.map(|z| z + driven.place.z);
        let hits = |at: [f64; 2], free: f64| z[0].max(at[0]) + touch < z[1].min(at[1]) && s.r > free - touch;
        // the bottom and the wall together are the flexspline
        let found = obstacles.iter().find(|o| hits(o.z, o.free)).map(|o| (o.zh, o.en));
        let found =
            found.or_else(|| hits([0.0, cup.length], wall(z[0].max(0.0), FRAC_PI_2).xy_norm()).then_some(("柔輪", "flexspline")));
        if let Some((zh, en)) = found {
            let longer = cup.bottom == FlexBottom::Cup && en.ends_with("flexspline") && z[1] > bottom[0];
            let (fix, fix_en) = if longer {
                ("請縮短，或加長柔輪", "make it shorter or flexspline.length larger")
            } else {
                ("請縮小直徑或縮短長度", "make it thinner or shorter")
            };
            out.push(format!("{}的{}會碰到{zh}，{fix} ({} {} runs into the {en}; {fix_en})", driven.role, s.zh, driven.name, s.en));
        }
    }

    let z = [0.0, driven.gear.length()].map(|z| z + driven.place.z);
    if let Some(oval) = driven.gear.oval()
        // behind the bearing the wall becomes round again
        && z[1] > bend.z[0] + touch
        && z[1] < cup.round_from()
        && oval.long > wall(z[1], 0.0).xy_norm() - touch
    {
        out.push(
            "波產生器比軸承寬，會在長軸兩端碰到柔輪的筒壁，請減小波產生器厚度或加長柔輪 (the wave generator is wider than the bearing and \
             touches the wall of the flexspline at its long axis: use a smaller generator.width or a larger flexspline.length)"
                .into(),
        );
    }
    if let Some(arm) = arm {
        // ---- the plate against the flexspline and the circular spline around it
        let far = z[1].min(cup.length);
        let near = (0..=90).map(|i| wall(far.max(0.0), FRAC_PI_2 * i as f64 / 90.0)).map(|p| arm.outside(p)).fold(f64::MAX, f64::min);
        let ring_z = [0.0, ring.gear.length()].map(place);
        let found = if far > touch && near < touch {
            Some(("柔輪", "flexspline"))
        } else {
            (z[0].max(ring_z[0]) + touch < z[1].min(ring_z[1]) && arm.half[0] > ring.gear.ra - touch).then_some(("剛輪", "circular_spline"))
        };
        if let Some((zh, en)) = found {
            let (fix, fix_en) = match arm.shape {
                ArmShape::Bar => ("請減小長條的全長或寬度，或加高墊高圈", "a smaller arm.length or arm.width, or a larger arm.spacer.height"),
                ArmShape::Disc => ("請改用長條、較大的軸承或加高墊高圈", "arm.shape bar, larger bearings or a larger arm.spacer.height"),
            };
            out.push(format!("轉臂會碰到{zh}，{fix} (the arm runs into the {en}: use {fix_en})"));
        }

        // ---- pins against the bottom
        let (end, flange) = (driven.place.z + arm.end(), cup.flange.map_or(0.0, |f| f.r[1]));
        let (e, r) = (arm.seats.circle, arm.seats.hole);
        let least = if flange > e - r { bottom[0] } else { cup.length - cup.thickness };
        if cup.bottom == FlexBottom::Cup && arm.pin_length > 0.0 && end > least + touch {
            out.push(
                "軸銷會碰到柔輪的底部，請縮短軸銷或加長柔輪 (the pins run into the bottom of the flexspline: use a smaller arm.pin_length or a \
                 larger flexspline.length)"
                    .into(),
            );
        }
    }

    // ---- the bearing against the thick bottom, the brim of a hat against the circular spline
    if let (FlexBottom::Cup, Some(b), Some(f)) = (cup.bottom, &plan.bearing, &cup.flange)
        && b.z + b.width > bottom[0] + touch
        && f.r[1] > if arm.is_some() { b.apart - b.outer } else { bend.oval.short }
    {
        out.push(
            "軸承會碰到柔輪底部的凸台，請加長柔輪或減小凸台厚度 (the bearing runs into the thick part of the bottom; use a larger \
             flexspline.length or a smaller flexspline.flange_thickness)"
                .into(),
        );
    }
    if cup.bottom == FlexBottom::Hat {
        let end = place(ring.gear.length());
        // the fillet at the end of the wall reaches the inner edge of the ring here
        let center = cup.outer + cup.fillet;
        let begin = cup.round_from();
        let fillet = begin + (cup.fillet.powi(2) - (center - ring.gear.ra).powi(2)).max(0.0).sqrt();
        let brim = cup.flange.filter(|f| f.r[0] < *outer_radius).map_or(f64::MAX, |_| bottom[0]);
        let free = brim.min(if center > ring.gear.ra { fillet } else { cup.length - cup.thickness });
        if end > free + touch {
            out.push(format!(
                "剛輪會碰到柔輪的帽緣，請加長柔輪（至少 {:.2} mm）或減小剛輪寬度 (the circular spline runs into the brim of the flexspline; \
                 use flexspline.length of at least {:.2} or a narrower circular spline)",
                cup.length + end - free,
                cup.length + end - free
            ));
        }
    }
    out
}

/// Accuracy [mm] of bent surfaces.
pub(crate) fn fit_of(g: &GearGeom) -> f64 {
    (1e-5 * g.mn).max(1e-6)
}
