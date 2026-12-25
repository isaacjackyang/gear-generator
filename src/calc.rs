//! Gear geometry calculations: derived dimensions, center distances,
//! profile-shift bookkeeping, meshing phases and placement of every part.

use crate::bevel::{self, Bevel};
use crate::carrier::CarrierPlan;
use crate::clash;
use crate::geom::*;
use crate::oval::Oval;
use crate::params::*;
use crate::profile::ExternalFlank;
use crate::rack::{space_middle, tooth_offset, Bar, RackOutline};
use crate::roller_cam::{self, Cam, CamMesh, Disc, RollerSet};
use crate::sizing::fit;
use crate::strain_wave::{self, Arm, Bearing, CircularTeeth, Cup, Flex, WaveMesh};
use crate::turned::HoleCircle;
use crate::worm::{self, Throat};
use serde::Serialize;
use std::f64::consts::PI;
use std::fmt::{Debug, Display};
use std::ops::RangeInclusive;

/// Derived tooth geometry of one gear (all lengths mm, angles rad). A rack is a gear with an
/// infinite pitch radius; instead of its other radii it has heights above the pitch line.
#[derive(Clone, Debug)]
pub struct GearGeom {
    pub z: u32,
    pub internal: bool,
    pub mn: f64,
    pub mt: f64,
    pub alpha_n: f64,
    pub alpha_t: f64,
    pub beta: f64,
    pub x: f64,
    /// pitch radius
    pub r: f64,
    /// base radius
    pub rb: f64,
    /// tip radius (internal gear: the small inner radius)
    pub ra: f64,
    /// root radius (internal gear: the large outer radius)
    pub rf: f64,
    /// external: tooth thinning, internal: space widening, transverse at pitch circle [mm]
    pub thinning: f64,
    pub hf_coef: f64,
    pub rho_coef: f64,
    /// +1 right hand, -1 left hand
    pub hand: f64,
    pub herringbone: bool,
    pub face_width: f64,
    /// Radius where the involute meets the root fillet. For internal gears only a lower limit:
    /// the mating pinion's tip needs the involute up to here.
    pub form: f64,
    /// The root fillet cuts into the involute.
    pub undercut: bool,
    /// Ring gears: path of the pinion's tip corners, which the root fillet must clear.
    pub tip_path: Option<TipPath>,
    /// Racks: small shift of the teeth along the bar, whose ends would otherwise run into the
    /// edges of teeth.
    pub offset: f64,
    pub chamfer: Chamfer,
    pub kind: Kind,
}

/// Gears that are special in some way.
#[derive(Clone, Debug, Default)]
pub enum Kind {
    /// The teeth are a profile that is swept along the axis.
    #[default]
    Plain,
    /// The same, but the teeth wind around the gear like a screw.
    Worm,
    /// Wheel of a worm. The teeth of a throated one wrap around the worm: `ra` is the radius at the
    /// throat and `rf` the root radius there, both in the middle plane.
    Wheel(Option<Box<Throat>>),
    /// The teeth lie on a cone. All radii are those at its large end, the face width is measured along
    /// the cone.
    Bevel(Box<Bevel>),
    /// Cylinder cam: `ra` is the radius of the ribs, `rf` that of the bottom of the groove between them,
    /// and the face width the length of both.
    Cam(Box<Cam>),
    /// Disc with a hole for every roller: `r` is the radius of their circle, `ra` that of the disc, `rf`
    /// what is free in the middle, and the face width the thickness.
    Disc(Box<Disc>),
    /// Flexspline of a strain wave gear: the radii are those of its round shape.
    Flex(Box<Flex>),
    /// Circular spline of a strain wave gear.
    Circular(Box<CircularTeeth>),
    /// Elliptical wave generator: `r` is the radius of the circle with the same circumference, `ra` and `rf` are the
    /// long and the short semi-axis, and the face width is the thickness.
    Oval(Box<Oval>),
    /// Arm with two ordinary bearings, which takes its place: `r` is the distance of the bearings from the axis, `ra` and `rf`
    /// are half of the length and of the width of the plate, and the face width is its thickness.
    Arm(Box<Arm>),
}

/// Path of a pinion's tip corner relative to a tooth space of the ring centered on +X.
#[derive(Clone, Debug)]
pub struct TipPath {
    a: f64,
    tip: f64,
    half_angle: f64,
    /// ring teeth / pinion teeth
    ratio: f64,
    /// Largest angle between the line through both centers and the corner at which the corner
    /// lies between the teeth of the ring.
    reach: f64,
}

impl TipPath {
    fn new(pinion: &GearGeom, ring: &GearGeom, a: f64) -> Self {
        let tip = pinion.ra;
        let sin2 = (a + tip - ring.ra) * (a + tip + ring.ra) / (4.0 * a * tip);
        TipPath {
            a,
            tip,
            half_angle: pinion.half_angle(tip),
            ratio: ring.z as f64 / pinion.z as f64,
            reach: 2.0 * sin2.clamp(0.0, 1.0).sqrt().asin(),
        }
    }

    pub fn points(&self) -> impl Iterator<Item = V3> + '_ {
        (-150..=150).map(|i| {
            // while the pinion turns on, its center moves back
            let turn = (self.reach * i as f64 / 150.0 - self.half_angle) * (1.0 - 1.0 / self.ratio);
            let phi = turn / (1.0 - self.ratio);
            let (s, c) = (self.half_angle + turn).sin_cos();
            v2(self.a * phi.cos() + self.tip * c, self.a * phi.sin() + self.tip * s)
        })
    }
}

impl GearGeom {
    /// A part whose shape its `kind` describes. `r`: radius of the pitch circle, `ra` and `rf`: radii of tips and roots.
    pub(crate) fn special(mn: f64, z: u32, r: f64, [ra, rf]: [f64; 2], face_width: f64, kind: Kind) -> GearGeom {
        GearGeom {
            z,
            internal: false,
            mn,
            mt: mn,
            alpha_n: 0.0,
            alpha_t: 0.0,
            beta: 0.0,
            x: 0.0,
            r,
            rb: 0.0,
            ra,
            rf,
            thinning: 0.0,
            hf_coef: 0.0,
            rho_coef: 0.0,
            hand: 0.0,
            herringbone: false,
            face_width,
            form: rf,
            undercut: false,
            tip_path: None,
            offset: 0.0,
            chamfer: Chamfer::default(),
            kind,
        }
    }
    pub fn is_rack(&self) -> bool {
        self.r == f64::INFINITY
    }
    /// The teeth of a throated worm wheel.
    pub fn throat(&self) -> Option<&Throat> {
        if let Kind::Wheel(t) = &self.kind { t.as_deref() } else { None }
    }
    pub fn bevel(&self) -> Option<&Bevel> {
        if let Kind::Bevel(b) = &self.kind { Some(b) } else { None }
    }
    pub fn cam(&self) -> Option<&Cam> {
        if let Kind::Cam(c) = &self.kind { Some(c) } else { None }
    }
    pub fn disc(&self) -> Option<&Disc> {
        if let Kind::Disc(d) = &self.kind { Some(d) } else { None }
    }
    /// The flexspline of a strain wave gear.
    pub fn flex(&self) -> Option<&Flex> {
        if let Kind::Flex(f) = &self.kind { Some(f) } else { None }
    }
    /// The teeth of a circular spline.
    pub fn circular(&self) -> Option<&CircularTeeth> {
        if let Kind::Circular(c) = &self.kind { Some(c) } else { None }
    }
    /// The outline of a wave generator.
    pub fn oval(&self) -> Option<&Oval> {
        if let Kind::Oval(o) = &self.kind { Some(o) } else { None }
    }
    /// The arm of a simple strain wave gear.
    pub fn arm(&self) -> Option<&Arm> {
        if let Kind::Arm(a) = &self.kind { Some(a) } else { None }
    }
    /// Parts of a roller cam and of a strain wave gear have no teeth with helix angle, profile shift and chamfers.
    pub fn has_teeth(&self) -> bool {
        matches!(self.kind, Kind::Plain | Kind::Worm | Kind::Wheel(_) | Kind::Bevel(_))
    }
    /// Distance [mm] between the left and the right face, on which hubs and shafts stand.
    pub fn length(&self) -> f64 {
        self.bevel().map_or(self.face_width, |b| b.length)
    }
    /// Largest radius of an external gear.
    pub fn outer(&self) -> f64 {
        self.throat().map_or(self.ra, |t| t.outer())
    }
    /// Whether chamfers are only possible at the tips of the teeth.
    pub fn tips_only(&self) -> bool {
        matches!(self.kind, Kind::Worm | Kind::Wheel(Some(_)))
    }
    /// Profile shift coefficient as in the parameters, which for a worm wheel refers to the axial
    /// module of the worm.
    pub fn shift(&self) -> f64 {
        if let Kind::Wheel(_) = self.kind { self.x * self.mn / self.mt } else { self.x }
    }
    /// Half angle of a tooth (internal gear: of a tooth space) at the base circle.
    pub fn base_half_angle(&self) -> f64 {
        let thinning = if self.internal { self.thinning } else { -self.thinning };
        let s = PI * self.mt / 2.0 + 2.0 * self.x * self.mn * self.alpha_t.tan() + thinning;
        s / (2.0 * self.r) + inv(self.alpha_t)
    }
    /// The same at radius `rr`, between the involutes.
    pub fn half_angle(&self, rr: f64) -> f64 {
        self.base_half_angle() - inv((self.rb / rr).min(1.0).acos())
    }
    /// Rotation of the transverse profile over the axial distance `z` (herringbone: in the left half).
    pub fn turn(&self, z: f64) -> f64 {
        self.hand * z * self.beta.tan() / self.r
    }
    /// Total rotation of the transverse profile over the face width (or over
    /// half the face width for herringbone gears).
    pub fn twist(&self) -> f64 {
        if let Some(b) = self.bevel() {
            return b.twist();
        }
        if let Some(c) = self.cam() {
            return c.twist();
        }
        self.turn(if self.herringbone { self.face_width * 0.5 } else { self.face_width })
    }
    /// Rotation of the transverse profile at the height `z` above the left end face.
    pub fn rotation(&self, z: f64) -> f64 {
        self.turn(if self.herringbone { z.min(self.face_width - z) } else { z })
    }
    /// Root radii on the left and the right end face, where a chamfer along the whole tooth
    /// outline leaves less material. For bevel gears the radii of the flat faces.
    pub fn end_root(&self) -> [f64; 2] {
        if let Some(b) = self.bevel() {
            return b.flat;
        }
        if let Some(d) = self.disc() {
            return d.free().map(|f| f.r);
        }
        if let Some(a) = self.arm() {
            return a.free().map(|f| f.r);
        }
        if let Some(t) = self.throat() {
            return [t.end_root(); 2];
        }
        self.chamfer.sizes().map(|c| match self.chamfer.edges {
            ChamferEdges::Tip => self.rf,
            ChamferEdges::Profile if self.internal => self.rf + c,
            ChamferEdges::Profile => self.rf - c,
        })
    }
}

/// Messages for the user.
#[derive(Clone, Debug, Default)]
pub struct Messages {
    /// Automatic adjustments that keep the design valid.
    pub notes: Vec<String>,
    /// Problems the user should look at.
    pub warnings: Vec<String>,
}

#[derive(Clone, Debug)]
pub enum Features {
    /// Hubs and shafts on the left and the right side.
    External { bore: Bore, hubs: [Hub; 2], shafts: [Vec<ShaftStep>; 2], set_screw: SetScrew, spokes: Spokes },
    Ring { outer_radius: f64, bolts: Option<HoleCircle> },
    Rack(Bar),
    /// Everything of a flexspline but its teeth.
    Cup(Box<Cup>),
}

#[derive(Clone, Debug)]
pub struct PartPlan {
    pub name: String,
    pub role: String,
    pub gear: GearGeom,
    pub features: Features,
    pub place: Placement,
}

impl PartPlan {
    /// True if both parts have the same shape, as the planets of a set.
    pub fn is_like(&self, other: &PartPlan) -> bool {
        let shape = |p: &PartPlan| format!("{:?}{:?}", p.gear, p.features);
        let (g, o) = (&self.gear, &other.gear);
        (g.z, g.internal, g.face_width) == (o.z, o.internal, o.face_width) && shape(self) == shape(other)
    }

    /// Rotation of the transverse profile in the plane z = 0 of the assembly, where gears of
    /// different face widths can be compared.
    pub fn phase(&self) -> f64 {
        self.place.rot - self.gear.turn(self.place.z)
    }
}

#[derive(Clone, Debug, Serialize)]
pub struct MeshInfo {
    pub between: String,
    /// Indices of the two gears in `Plan::parts`.
    #[serde(skip)]
    pub parts: [usize; 2],
    pub internal: bool,
    /// Between the axes; for a rack from the axis of the pinion to the pitch line. 0 if both parts turn around
    /// the same axis or, as those of bevel gears, around axes that meet.
    #[serde(skip_serializing_if = "is_zero")]
    pub center_distance: f64,
    /// Angle between axes that are not parallel.
    #[serde(skip_serializing_if = "Option::is_none")]
    pub shaft_angle_deg: Option<f64>,
    pub working_pressure_angle_deg: f64,
    pub transverse_contact_ratio: f64,
    pub overlap_ratio: f64,
    /// Deepest overlap of the two tooth profiles while turning [mm].
    #[serde(skip_serializing_if = "Option::is_none")]
    pub interference: Option<f64>,
    /// Only for a cam and its rollers.
    #[serde(flatten, skip_serializing_if = "Option::is_none")]
    pub cam: Option<CamMesh>,
    /// Only for a strain wave gear.
    #[serde(flatten, skip_serializing_if = "Option::is_none")]
    pub wave: Option<WaveMesh>,
}

fn is_zero(v: &f64) -> bool {
    *v == 0.0
}

impl MeshInfo {
    pub fn label_zh(&self) -> &'static str {
        match self.between.as_str() {
            "pinion-gear" => "小齒輪－大齒輪",
            "pinion-ring" => "小齒輪－內齒輪",
            "sun-planet" => "太陽輪－行星輪",
            "pinion-rack" => "小齒輪－齒條",
            "worm-wheel" => "蝸桿－蝸輪",
            "cam-rollers" => "凸輪－滾子",
            "flexspline-circular_spline" => "柔輪－剛輪",
            _ => "行星輪－內齒輪",
        }
    }
}

#[derive(Clone, Debug)]
pub struct Plan {
    /// All gears and racks.
    pub parts: Vec<PartPlan>,
    /// Planet carrier, or why it is impossible.
    pub carrier: Option<Result<CarrierPlan, String>>,
    /// On the disc of a roller cam.
    pub rollers: Option<RollerSet>,
    /// The bearing or both bearings between the wave generator and the flexspline of a strain wave gear.
    pub bearing: Option<Bearing>,
    pub meshes: Vec<MeshInfo>,
    /// Transmission ratio, for a rack its travel [mm] per turn of the pinion.
    pub ratio: Option<(String, f64)>,
    pub msg: Messages,
}

impl Plan {
    /// The rollers of a roller cam, if they are to be made.
    pub fn rollers(&self) -> Option<&RollerSet> {
        self.rollers.as_ref().filter(|r| r.enabled)
    }

    /// The bearing of a strain wave gear, if it is to be made.
    pub fn bearing(&self) -> Option<&Bearing> {
        self.bearing.as_ref().filter(|b| b.made)
    }

    /// The carrier, if there is one and it is possible.
    pub fn carrier(&self) -> Option<&CarrierPlan> {
        self.carrier.as_ref()?.as_ref().ok()
    }

    /// Largest distance [mm] of the gears from the origin, across or along the axis.
    pub fn extent(&self) -> f64 {
        let extent = |p: &PartPlan| {
            let own = match &p.features {
                Features::Rack(bar) => (0.5 * bar.length).hypot(bar.back),
                Features::Ring { outer_radius, .. } => *outer_radius,
                Features::External { .. } => p.gear.outer(),
                Features::Cup(cup) => cup.flange.map_or(0.0, |f| f.r[1]).max(p.gear.ra),
            };
            let ends = [0.0, p.gear.length()].map(|z| p.place.apply(V3::Z * z));
            let far = |p: V3| if p.x.hypot(p.y) + own > p.z.abs() { p.x.hypot(p.y) + own } else { p.z.abs() };
            far(ends[0]).max(far(ends[1]))
        };
        self.parts.iter().map(extent).fold(0.0, f64::max)
    }
}

/// Least rounding at the tips of the tools that cut worm wheels and bevel gears, in modules. Where a sharp edge crosses
/// the pitch line it leaves a fillet without a height.
pub(crate) const MIN_RHO: f64 = 0.02;

/// Checked tooth system parameters: n = normal, t = transverse section.
pub(crate) struct Sys {
    pub mn: f64,
    pub an: f64,
    pub beta: f64,
    pub mt: f64,
    pub at: f64,
    pub ha: f64,
    pub hf: f64,
    pub rho: f64,
    pub backlash: f64,
    pub face: f64,
    pub herringbone: bool,
}

pub(crate) fn in_range<T>(zh: &str, en: &str, v: T, range: RangeInclusive<T>) -> Result<(), String>
where
    T: PartialOrd + Display + Debug + Copy + Into<f64>,
{
    if range.contains(&v) {
        return Ok(());
    }
    let (min, max) = range.into_inner();
    // the largest numbers that the program can work with are no limits worth mentioning
    if v < min && max.into() >= limits::MAX_TEETH as f64 {
        return Err(format!("{zh} {v:?} 太小，至少需 {min} ({en} must be at least {min})"));
    }
    Err(format!("{zh} {v:?} 超出範圍，需為 {min} ~ {max} ({en} must be {min} to {max})"))
}

/// A dimension, or `automatic` if it is 0.
pub(crate) fn given(zh: &str, en: &str, v: f64, automatic: f64, range: RangeInclusive<f64>) -> Result<f64, String> {
    if v == 0.0 {
        return Ok(automatic);
    }
    in_range(zh, en, v, range).map_err(|e| format!("{e}；0 = 自動 (0 = automatic)"))?;
    Ok(v)
}

pub(crate) fn sys_of(c: &Common) -> Result<Sys, String> {
    in_range("模數", "module", c.module, limits::MODULE)?;
    in_range("壓力角", "pressure_angle", c.pressure_angle, limits::PRESSURE_ANGLE)?;
    in_range("螺旋角", "helix_angle", c.helix_angle, limits::HELIX_ANGLE)?;
    in_range("背隙", "backlash", c.backlash, 0.0..=c.module)?;
    in_range("齒冠係數", "addendum_coef", c.addendum_coef, limits::ADDENDUM)?;
    in_range("齒根係數", "dedendum_coef", c.dedendum_coef, limits::DEDENDUM)?;
    in_range("齒根圓角係數", "root_fillet_coef", c.root_fillet_coef, limits::ROOT_FILLET)?;
    if c.herringbone && c.helix_angle == 0.0 {
        return Err("人字齒輪需要設定螺旋角，例如 30° (herringbone needs helix_angle > 0, e.g. 30)".into());
    }
    if c.dedendum_coef < c.addendum_coef {
        return Err("齒根係數不可小於齒冠係數，否則齒頂會碰到對方齒根 (dedendum_coef must be >= addendum_coef)".into());
    }
    let an = c.pressure_angle.to_radians();
    let beta = c.helix_angle.to_radians();
    let mt = c.module / beta.cos();
    let at = (an.tan() / beta.cos()).atan();
    let s = Sys {
        mn: c.module,
        an,
        beta,
        mt,
        at,
        ha: c.addendum_coef,
        hf: c.dedendum_coef,
        // the straight rack flank must reach as deep as the mating tips
        rho: c.root_fillet_coef.min((c.dedendum_coef - c.addendum_coef) / (1.0 - an.sin())),
        backlash: c.backlash,
        face: c.face_width,
        herringbone: c.herringbone,
    };
    s.check_width(s.face)?;
    Ok(s)
}

/// The checked tooth system of a set. The helix angles of a worm set follow from its worm.
pub(crate) fn system(spec: &GearSpec) -> Result<Sys, String> {
    match spec.assembly {
        Assembly::Worm { .. } => sys_of(&Common { helix_angle: 0.0, herringbone: false, ..spec.common.clone() }),
        Assembly::Bevel { .. } => sys_of(&Common { herringbone: false, ..spec.common.clone() }),
        _ => sys_of(&spec.common),
    }
}

impl Sys {
    /// The same for tools whose tips cannot be sharp. They reach deep enough to leave the whole flanks.
    pub fn rounded(&self) -> Sys {
        let deep = self.ha + MIN_RHO * (1.0 - self.an.sin());
        Sys { rho: self.rho.max(MIN_RHO), hf: self.hf.max(deep), ..*self }
    }

    fn check_width(&self, b: f64) -> Result<(), String> {
        in_range("厚度 (齒寬)", "face_width", b, limits::FACE_WIDTH)
    }

    /// Face width of a gear that may have its own (0 = the common one).
    fn width(&self, own: f64) -> Result<f64, String> {
        if own == 0.0 {
            return Ok(self.face);
        }
        self.check_width(own)?;
        Ok(own)
    }

    /// Placement of a gear so that its center plane is the common one. `rot` applies to a gear of
    /// the common face width.
    fn place(&self, g: &GearGeom, x: f64, y: f64, rot: f64) -> Placement {
        let z = 0.5 * (self.face - g.face_width);
        Placement::upright(x, y, z, rot + g.turn(z))
    }
}

pub(crate) fn ext_gear(s: &Sys, name: &str, part: &GearPart, tip_reduction: f64, hand: f64, msg: &mut Messages) -> Result<GearGeom, String> {
    let (z, x) = (part.teeth, part.profile_shift);
    let r = s.mt * z as f64 / 2.0;
    let mut g = GearGeom {
        z,
        internal: false,
        mn: s.mn,
        mt: s.mt,
        alpha_n: s.an,
        alpha_t: s.at,
        beta: s.beta,
        x,
        r,
        rb: r * s.at.cos(),
        ra: r + s.mn * (s.ha + x - tip_reduction),
        rf: r - s.mn * (s.hf - x),
        thinning: s.backlash * 0.5,
        hf_coef: s.hf,
        rho_coef: s.rho,
        hand,
        herringbone: s.herringbone,
        face_width: s.width(part.face_width)?,
        form: 0.0,
        undercut: false,
        tip_path: None,
        offset: 0.0,
        chamfer: part.chamfer.clone(),
        kind: Kind::Plain,
    };
    let flank = ExternalFlank::new(&g).map_err(|e| format!("{name}: {e}"))?;
    if flank.tip < g.ra {
        msg.notes.push(format!(
            "{name}: 齒頂變尖，齒頂圓直徑由 {:.3} 縮小為 {:.3} mm (pointed tip truncated)",
            2.0 * g.ra,
            2.0 * flank.tip
        ));
        g.ra = flank.tip;
    }
    if flank.undercut {
        msg.warnings.push(format!("{name}: 齒數少，產生根切，可用正轉位改善 (undercut; increase profile_shift)"));
    }
    g.undercut = flank.undercut;
    g.form = flank.form;
    Ok(g)
}

/// `z` and `x` instead of those of the ring, which planetary sets do not use.
fn int_gear(s: &Sys, z: u32, x: f64, ring: &RingPart, hand: f64) -> Result<GearGeom, String> {
    let r = s.mt * z as f64 / 2.0;
    Ok(GearGeom {
        z,
        internal: true,
        mn: s.mn,
        mt: s.mt,
        alpha_n: s.an,
        alpha_t: s.at,
        beta: s.beta,
        x,
        r,
        rb: r * s.at.cos(),
        ra: r - s.mn * (s.ha - x),
        rf: r + s.mn * (s.hf + x),
        thinning: s.backlash * 0.5,
        hf_coef: s.hf,
        rho_coef: s.rho.min(0.25),
        hand,
        herringbone: s.herringbone,
        face_width: s.width(ring.face_width)?,
        form: 0.0,
        undercut: false,
        tip_path: None,
        offset: 0.0,
        chamfer: ring.chamfer.clone(),
        kind: Kind::Plain,
    })
}

/// A rack and the bar below its teeth.
fn rack_gear(s: &Sys, rack: &RackPart, hand: f64, msg: &mut Messages) -> Result<(GearGeom, Bar), String> {
    let mut g = GearGeom {
        z: rack.teeth,
        internal: false,
        mn: s.mn,
        mt: s.mt,
        alpha_n: s.an,
        alpha_t: s.at,
        beta: s.beta,
        x: 0.0,
        r: f64::INFINITY,
        rb: f64::INFINITY,
        ra: s.mn * s.ha,
        rf: -s.mn * s.hf,
        thinning: s.backlash * 0.5,
        hf_coef: s.hf,
        rho_coef: s.rho,
        hand,
        herringbone: s.herringbone,
        face_width: s.width(rack.face_width)?,
        form: 0.0,
        undercut: false,
        tip_path: None,
        offset: 0.0,
        chamfer: rack.chamfer.clone(),
        kind: Kind::Plain,
    };
    let outline = RackOutline::new(&g, 0.0).map_err(|e| format!("齒條: {e}"))?;
    g.form = outline.form();
    let missing = 0.025 * s.mn - outline.half_tip();
    if missing > 0.0 {
        let tip = g.ra - missing / s.at.tan();
        if tip < g.form + 0.1 * s.mn {
            return Err("齒條: 齒形無效，齒頂過尖，請減小壓力角 (rack teeth are pointed; reduce pressure_angle)".into());
        }
        msg.notes.push(format!("齒條: 齒頂變尖，齒冠高由 {:.3} 縮小為 {tip:.3} mm (pointed tip truncated)", g.ra));
        g.ra = tip;
    }

    let pitch = outline.pitch;
    let mut length = rack.teeth as f64 * pitch;
    if rack.length == 0.0 {
        in_range("齒條齒數", "rack.teeth", rack.teeth, limits::RACK_TEETH)?;
    } else {
        length = rack.length;
        let [min, max] = [limits::RACK_TEETH.start(), limits::RACK_TEETH.end()].map(|z| *z as f64 * pitch * 1000.0);
        in_range("齒條長度", "rack.length", length, min.ceil() / 1000.0..=max.floor() / 1000.0)?;
        // complete teeth; the bar may end right behind the root of the last one
        g.z = ((length + outline.root_width()) / pitch) as u32;
    }
    g.offset = tooth_offset(&g, length)?;
    let bar = Bar::new(&g, rack, length)?;
    Ok((g, bar))
}

/// Roll length on the line of action from the base circle to radius `r`.
fn roll(g: &GearGeom, r: f64) -> f64 {
    (r * r - g.rb * g.rb).max(0.0).sqrt()
}

/// Fits a ring to its pinion. The ring tip must contact the pinion on its involute (above the
/// form circle) and the pinion tip must contact the ring on its involute (below the root fillet).
fn fix_internal(pin: &GearGeom, ring: &mut GearGeom, a: f64, aw: f64, msg: &mut Messages) -> Result<(), String> {
    let mn = ring.mn;
    let lw = a * aw.sin();
    let ra_min = ring.rb.hypot(lw + roll(pin, pin.form)) + 0.02 * mn;
    if ring.ra < ra_min {
        msg.notes.push(format!(
            "為避免漸開線干涉，內齒輪齒頂圓直徑由 {:.3} 加大為 {:.3} mm (ring tip enlarged to avoid involute interference)",
            2.0 * ring.ra,
            2.0 * ra_min
        ));
        ring.ra = ra_min;
    }
    // with a large profile shift the tooth spaces become pointed before they reach the root circle
    let width = |r: f64| 2.0 * r * ring.half_angle(r);
    let min_width = 0.2 * mn;
    let pointed = width(ring.rf) < min_width && width(ring.ra) > min_width;
    if pointed {
        let (mut lo, mut hi) = (ring.ra, ring.rf);
        for _ in 0..80 {
            let mid = 0.5 * (lo + hi);
            if width(mid) >= min_width { lo = mid } else { hi = mid }
        }
        msg.notes.push(format!(
            "內齒輪齒槽變尖，齒根圓直徑由 {:.3} 縮小為 {:.3} mm (pointed tooth space, ring root diameter reduced)",
            2.0 * ring.rf,
            2.0 * lo
        ));
        ring.rf = lo;
    }
    ring.form = ring.rb.hypot(roll(pin, pin.ra) + lw) + 0.01 * mn;
    let clearance = ring.rf - a - pin.ra;
    if clearance < 0.1 * mn && !pointed && ring.ra <= ring.rf - 0.6 * mn {
        let clearance = clearance / mn;
        return Err(format!(
            "內齒輪齒根與小齒輪齒頂之間的頂隙只有 {clearance:.3} 倍模數，至少要 0.1 倍，請加大齒根係數或減小齒冠係數 \
             (clearance of only {clearance:.3} modules at the roots of the ring gear, at least 0.1 is needed: increase dedendum_coef or \
             reduce addendum_coef)"
        ));
    }
    if ring.ra > ring.rf - 0.6 * mn || ring.form > ring.rf - 0.05 * mn || clearance < 0.1 * mn {
        return Err("內齒輪與小齒輪干涉無法避免，請增加內齒輪齒數或調整轉位 (unavoidable interference in the internal mesh)".into());
    }
    ring.tip_path = Some(TipPath::new(pin, ring, a));
    Ok(())
}

pub(crate) fn check_teeth(what: &str, teeth: u32, shift: f64) -> Result<(), String> {
    in_range(&format!("{what}齒數"), "teeth", teeth, limits::TEETH)?;
    in_range(&format!("{what}轉位係數"), "profile_shift", shift, limits::PROFILE_SHIFT)
}

/// Center distance and working transverse pressure angle. `teeth` and `shift` are the sums of both
/// gears, for an internal mesh the differences ring - pinion.
pub(crate) fn working_mesh(s: &Sys, teeth: f64, shift: f64) -> Option<(f64, f64)> {
    let inv_w = 2.0 * s.an.tan() * shift / teeth + inv(s.at);
    // below 5 degrees the flanks hardly push any more
    if inv_w < inv(5f64.to_radians()) {
        return None;
    }
    let aw = inv_inverse(inv_w);
    Some((teeth * s.mt / 2.0 * s.at.cos() / aw.cos(), aw))
}

/// External mesh: (center distance, working transverse pressure angle, tip reduction coefficient).
fn external_mesh(s: &Sys, z1: u32, x1: f64, z2: u32, x2: f64) -> Result<(f64, f64, f64), String> {
    let teeth = (z1 + z2) as f64;
    let (a, aw) = working_mesh(s, teeth, x1 + x2)
        .ok_or("兩個齒輪的負轉位太大，無法嚙合，請加大轉位係數 (sum of the profile shifts is too negative)")?;
    let y = (a - teeth * s.mt / 2.0) / s.mn;
    Ok((a, aw, (x1 + x2 - y).max(0.0)))
}

/// Transverse contact ratio from the usable part of both involutes. Positions on the line of
/// action are measured from the pinion's base circle.
fn contact_ratio(g1: &GearGeom, g2: &GearGeom, a: f64, aw: f64) -> f64 {
    let ends = |g: &GearGeom| (roll(g, g.form), roll(g, g.ra));
    let (lo, hi) = if g2.is_rack() {
        // where the straight flank of the rack touches the pinion at the height `y`
        let at = |y: f64| g1.r * aw.sin() + (a - y - g1.r) / aw.sin();
        (at(g2.ra), at(g2.form))
    } else {
        let lw = a * aw.sin();
        let (form2, tip2) = ends(g2);
        if g2.internal { (tip2 - lw, form2 - lw) } else { (lw - tip2, lw - form2) }
    };
    let (form1, tip1) = ends(g1);
    let length = hi.min(tip1) - lo.max(form1);
    length.max(0.0) / (PI * g1.mt * g1.alpha_t.cos())
}

/// Axial overlap ratio of the length where the flanks of both gears are complete.
fn overlap(g1: &GearGeom, g2: &GearGeom) -> f64 {
    // the gears are centered on each other
    let half = |g: &GearGeom, side: usize| match g.chamfer.edges {
        ChamferEdges::Tip => 0.5 * g.face_width,
        ChamferEdges::Profile => (0.5 * g.face_width - g.chamfer.sizes()[side]).max(0.0),
    };
    let b: f64 = [0, 1].into_iter().map(|side| half(g1, side).min(half(g2, side))).sum();
    let b = if g1.herringbone { b * 0.5 } else { b };
    b * g1.beta.sin() / (PI * g1.mn)
}

pub(crate) fn ext_features(p: &GearPart) -> Features {
    Features::External {
        bore: p.bore.clone(),
        hubs: [p.hub_left.clone(), p.hub_right.clone()],
        shafts: [p.shaft_left.clone(), p.shaft_right.clone()],
        set_screw: p.set_screw.clone(),
        spokes: p.spokes.clone(),
    }
}

fn ring_outer(r: &RingPart, g: &GearGeom) -> f64 {
    if r.outer_diameter > 0.0 { r.outer_diameter * 0.5 } else { g.rf + 3.0 * g.mn }
}

pub fn plan(spec: &GearSpec) -> Result<Plan, String> {
    let mut plan = match spec.assembly.kind() {
        AssemblyKind::RollerCam => roller_cam::plan(spec)?,
        AssemblyKind::StrainWave | AssemblyKind::StrainWaveLite => strain_wave::plan(spec)?,
        _ => plan_gears(spec)?,
    };
    clash::check(&mut plan);
    let extent = plan.extent();
    if extent > 500e3 {
        plan.msg.notes.push(format!(
            "模型距離原點達 {:.4} km。以 Parasolid 為核心的 CAD (SolidWorks、NX、Solid Edge 等) 只能處理 ±500 m 以內的模型 \
             (CAD programs based on Parasolid only handle models within 500 m of the origin)",
            extent * 1e-6
        ));
    }
    Ok(plan)
}

fn plan_gears(spec: &GearSpec) -> Result<Plan, String> {
    // first what does not depend on the numbers of teeth, so that a search for them cannot hide it
    let s = system(spec)?;
    let widths = match &spec.assembly {
        Assembly::Single { gear } => vec![gear.face_width],
        Assembly::Pair { pinion, gear, .. } => vec![pinion.face_width, gear.face_width],
        Assembly::Internal { pinion, ring, .. } => vec![pinion.face_width, ring.face_width],
        Assembly::Planetary { sun, planet, ring, planet_count, .. } => {
            in_range("行星輪數量", "planet_count", *planet_count, limits::PLANETS)?;
            vec![sun.face_width, planet.face_width, ring.face_width]
        }
        Assembly::RackPinion { pinion, rack, .. } => vec![pinion.face_width, rack.face_width],
        _ => vec![],
    };
    for b in widths {
        s.width(b)?;
    }
    let mut plan = match spec.assembly.sizing() {
        Some(sizing) if sizing.mode == SizingMode::CenterDistance => fit(spec, sizing)?,
        _ => plan_teeth(spec)?,
    };
    let wanted = spec.common.root_fillet_coef;
    let least = match &spec.assembly {
        Assembly::Bevel { .. } => MIN_RHO,
        Assembly::Worm { wheel, .. } if wheel.form == WheelForm::Throated => MIN_RHO,
        _ => 0.0,
    };
    if s.rho < wanted - 5e-3 {
        let rho = s.rho.max(least);
        plan.msg.notes.push(format!(
            "齒根圓角係數 {wanted} 超過頂隙容許的大小，使用 {rho:.3}；要更大的圓角請加大齒根係數 \
             (root_fillet_coef limited to {rho:.3} by the clearance; increase dedendum_coef for larger fillets)"
        ));
    } else if wanted < least - 5e-3 {
        plan.msg.notes.push(format!(
            "齒根圓角係數 {wanted} 太小，使用 {least}，因為刀具的齒頂不能是尖角 \
             (root_fillet_coef {least} is used, because the tips of the tools are not sharp)"
        ));
    }
    if let Assembly::Planetary { carrier, planet_count, .. } = &spec.assembly
        && carrier.enabled
    {
        plan.carrier = Some(CarrierPlan::new(carrier, &plan.parts[1..=*planet_count as usize]));
    }
    Ok(plan)
}

/// Plan with the numbers of teeth and profile shifts as given in the spec, without the
/// interference check.
pub(crate) fn plan_teeth(spec: &GearSpec) -> Result<Plan, String> {
    let s = system(spec)?;
    let hand = spec.common.helix_hand.sign();
    let mut msg = Messages::default();
    let mut parts = Vec::new();
    let mut meshes = Vec::new();
    let mut ratio = None;
    let helical = s.beta > 0.0;
    let h = if helical { hand } else { 0.0 };

    match &spec.assembly {
        Assembly::Single { gear } => {
            check_teeth("齒輪", gear.teeth, gear.profile_shift)?;
            let g = ext_gear(&s, "外齒輪", gear, 0.0, h, &mut msg)?;
            parts.push(PartPlan {
                name: "gear".into(),
                role: "外齒輪".into(),
                gear: g,
                features: ext_features(gear),
                place: Placement::default(),
            });
        }
        Assembly::Pair { pinion, gear, .. } => {
            check_teeth("小齒輪", pinion.teeth, pinion.profile_shift)?;
            check_teeth("大齒輪", gear.teeth, gear.profile_shift)?;
            let (a, aw, k) = external_mesh(&s, pinion.teeth, pinion.profile_shift, gear.teeth, gear.profile_shift)?;
            let g1 = ext_gear(&s, "小齒輪", pinion, k, h, &mut msg)?;
            let g2 = ext_gear(&s, "大齒輪", gear, k, -h, &mut msg)?;
            if k > 1e-6 {
                msg.notes.push(format!("轉位後齒頂已縮短 {k:.3} 模數以維持頂隙 (tip shortened by {k:.3} modules)"));
            }
            meshes.push(MeshInfo {
                between: "pinion-gear".into(),
                parts: [0, 1],
                internal: false,
                center_distance: a,
                shaft_angle_deg: None,
                working_pressure_angle_deg: aw.to_degrees(),
                transverse_contact_ratio: contact_ratio(&g1, &g2, a, aw),
                overlap_ratio: overlap(&g1, &g2),
                interference: None,
                cam: None,
                wave: None,
            });
            ratio = Some(("gear/pinion".into(), gear.teeth as f64 / pinion.teeth as f64));
            let z2 = gear.teeth as f64;
            parts.push(PartPlan {
                name: "pinion".into(),
                role: "小齒輪".into(),
                place: s.place(&g1, 0.0, 0.0, 0.0),
                gear: g1,
                features: ext_features(pinion),
            });
            parts.push(PartPlan {
                name: "gear".into(),
                role: "大齒輪".into(),
                place: s.place(&g2, a, 0.0, PI + PI / z2),
                gear: g2,
                features: ext_features(gear),
            });
        }
        Assembly::Internal { pinion, ring, .. } => {
            check_teeth("小齒輪", pinion.teeth, pinion.profile_shift)?;
            check_teeth("內齒輪", ring.teeth, ring.profile_shift)?;
            if ring.teeth <= pinion.teeth + 2 {
                return Err("內齒輪齒數需比小齒輪多至少 3 齒 (ring teeth must exceed pinion teeth)".into());
            }
            let (a, aw) = working_mesh(&s, (ring.teeth - pinion.teeth) as f64, ring.profile_shift - pinion.profile_shift)
                .ok_or("內齒輪的轉位係數比小齒輪小太多，無法嚙合，請加大內齒輪轉位或減小小齒輪轉位 (ring profile_shift too small for this pinion)")?;
            let g1 = ext_gear(&s, "小齒輪", pinion, 0.0, h, &mut msg)?;
            let mut g2 = int_gear(&s, ring.teeth, ring.profile_shift, ring, h)?;
            fix_internal(&g1, &mut g2, a, aw, &mut msg)?;
            meshes.push(MeshInfo {
                between: "pinion-ring".into(),
                parts: [1, 0],
                internal: true,
                center_distance: a,
                shaft_angle_deg: None,
                working_pressure_angle_deg: aw.to_degrees(),
                transverse_contact_ratio: contact_ratio(&g1, &g2, a, aw),
                overlap_ratio: overlap(&g1, &g2),
                interference: None,
                cam: None,
                wave: None,
            });
            ratio = Some(("ring/pinion".into(), ring.teeth as f64 / pinion.teeth as f64));
            let ro = ring_outer(ring, &g2);
            parts.push(PartPlan {
                name: "ring".into(),
                role: "內齒輪".into(),
                features: Features::Ring { outer_radius: ro, bolts: None },
                place: s.place(&g2, 0.0, 0.0, PI / ring.teeth as f64),
                gear: g2,
            });
            parts.push(PartPlan {
                name: "pinion".into(),
                role: "小齒輪".into(),
                place: s.place(&g1, a, 0.0, 0.0),
                gear: g1,
                features: ext_features(pinion),
            });
        }
        Assembly::Planetary { sun, planet, planet_count, ring, .. } => {
            check_teeth("太陽輪", sun.teeth, sun.profile_shift)?;
            check_teeth("行星輪", planet.teeth, planet.profile_shift)?;
            let n = *planet_count;
            let zs = sun.teeth;
            let zp = planet.teeth;
            let zr = zs + 2 * zp;
            let (a, aw, k) = external_mesh(&s, zs, sun.profile_shift, zp, planet.profile_shift)?;
            // same center distance and tooth difference zr - zp = zs + zp in both meshes, so they
            // also share the working pressure angle
            let xr = sun.profile_shift + 2.0 * planet.profile_shift;
            let gs = ext_gear(&s, "太陽輪", sun, k, h, &mut msg)?;
            let gp = ext_gear(&s, "行星輪", planet, k, -h, &mut msg)?;
            let mut gr = int_gear(&s, zr, xr, ring, -h)?;
            fix_internal(&gp, &mut gr, a, aw, &mut msg)?;
            if k > 1e-6 {
                msg.notes.push(format!("轉位後齒頂已縮短 {k:.3} 模數以維持頂隙 (tip shortened by {k:.3} modules)"));
            }
            meshes.push(MeshInfo {
                between: "sun-planet".into(),
                parts: [0, 1],
                internal: false,
                center_distance: a,
                shaft_angle_deg: None,
                working_pressure_angle_deg: aw.to_degrees(),
                transverse_contact_ratio: contact_ratio(&gs, &gp, a, aw),
                overlap_ratio: overlap(&gs, &gp),
                interference: None,
                cam: None,
                wave: None,
            });
            meshes.push(MeshInfo {
                between: "planet-ring".into(),
                parts: [1, n as usize + 1],
                internal: true,
                center_distance: a,
                shaft_angle_deg: None,
                working_pressure_angle_deg: aw.to_degrees(),
                transverse_contact_ratio: contact_ratio(&gp, &gr, a, aw),
                overlap_ratio: overlap(&gp, &gr),
                interference: None,
                cam: None,
                wave: None,
            });
            if (zs + zr) % n != 0 {
                msg.warnings.push(format!(
                    "(太陽輪齒數 + 內齒輪齒數) / 行星數 = {}/{} 不是整數：行星輪無法等分，已放在最接近的可嚙合位置 (planets not equally spaced)",
                    zs + zr,
                    n
                ));
            }
            // adjacency
            if n >= 2 {
                let gap = 2.0 * a * (PI / n as f64).sin() - 2.0 * gp.ra;
                if gap < 0.5 * s.mn {
                    msg.warnings.push(format!(
                        "行星輪之間間隙不足 ({:.2} mm)，會互相干涉 (planets collide)",
                        gap
                    ));
                }
            }
            ratio = Some(("sun→carrier (ring fixed)".into(), 1.0 + zr as f64 / zs as f64));
            let ro = ring_outer(ring, &gr);
            let ring_rot = if zp % 2 == 1 { PI / zr as f64 } else { 0.0 };
            parts.push(PartPlan {
                name: "sun".into(),
                role: "太陽輪".into(),
                place: s.place(&gs, 0.0, 0.0, 0.0),
                gear: gs,
                features: ext_features(sun),
            });
            let unit = 2.0 * PI / (zs + zr) as f64;
            for i in 0..n {
                let steps = ((i as f64) * (zs + zr) as f64 / n as f64).round();
                let psi = steps * unit;
                let rot = PI + PI / zp as f64 + psi * (1.0 + zs as f64 / zp as f64);
                parts.push(PartPlan {
                    name: format!("planet_{}", i + 1),
                    role: format!("行星輪 {}", i + 1),
                    place: s.place(&gp, a * psi.cos(), a * psi.sin(), rot),
                    gear: gp.clone(),
                    features: ext_features(planet),
                });
            }
            parts.push(PartPlan {
                name: "ring".into(),
                role: "內齒輪".into(),
                features: Features::Ring { outer_radius: ro, bolts: None },
                place: s.place(&gr, 0.0, 0.0, ring_rot),
                gear: gr,
            });
        }
        Assembly::RackPinion { pinion, rack, .. } => {
            check_teeth("小齒輪", pinion.teeth, pinion.profile_shift)?;
            let g1 = ext_gear(&s, "小齒輪", pinion, 0.0, h, &mut msg)?;
            let (g2, bar) = rack_gear(&s, rack, -h, &mut msg)?;
            // the pitch circle always rolls, a profile shift moves the rack away
            let a = g1.r + g1.x * s.mn;
            meshes.push(MeshInfo {
                between: "pinion-rack".into(),
                parts: [0, 1],
                internal: false,
                center_distance: a,
                shaft_angle_deg: None,
                working_pressure_angle_deg: s.at.to_degrees(),
                transverse_contact_ratio: contact_ratio(&g1, &g2, a, s.at),
                overlap_ratio: overlap(&g1, &g2),
                interference: None,
                cam: None,
                wave: None,
            });
            ratio = Some(("rack travel per pinion turn [mm]".into(), 2.0 * PI * g1.r));
            // the rack lies at -X with its own X axis along -Y; halfway between the faces a tooth
            // of the pinion has to point to a tooth space of the rack
            let pitch = PI * s.mt;
            let tooth = 0.5 * pinion.teeth as f64 * pitch - g1.r * g1.turn(0.5 * s.face);
            let y = tooth + space_middle(&g2, 0.5 * g2.face_width);
            let y = y - (y / pitch).round() * pitch;
            parts.push(PartPlan {
                name: "pinion".into(),
                role: "小齒輪".into(),
                place: s.place(&g1, 0.0, 0.0, 0.0),
                gear: g1,
                features: ext_features(pinion),
            });
            parts.push(PartPlan {
                name: "rack".into(),
                role: "齒條".into(),
                place: s.place(&g2, -a, y, -0.5 * PI),
                gear: g2,
                features: Features::Rack(bar),
            });
        }
        Assembly::Worm { worm, wheel, .. } => {
            let set = worm::plan(&s, hand, worm, wheel, &mut msg)?;
            parts = set.parts;
            meshes.push(set.mesh);
            ratio = Some(("wheel/worm".into(), wheel.teeth as f64 / worm.starts as f64));
        }
        Assembly::Bevel { shaft_angle, profile_shift, pinion, gear } => {
            let set = bevel::plan(&s, h, *shaft_angle, *profile_shift, [pinion, gear], &mut msg)?;
            parts = set.parts;
            meshes.push(set.mesh);
            ratio = Some(("gear/pinion".into(), gear.teeth as f64 / pinion.teeth as f64));
        }
        Assembly::RollerCam { .. } | Assembly::StrainWave { .. } | Assembly::StrainWaveLite { .. } => {
            unreachable!("they have a plan of their own")
        }
    }

    for m in &meshes {
        // the overlap of helical teeth helps, but cannot replace the contact in the transverse section
        if m.transverse_contact_ratio < 1.0 || m.transverse_contact_ratio + m.overlap_ratio < 1.1 {
            msg.warnings.push(format!(
                "{}的端面接觸比只有 {:.2}，建議 1.2 以上 ({}: low contact ratio)",
                m.label_zh(),
                m.transverse_contact_ratio,
                m.between
            ));
        }
    }
    Ok(Plan { parts, carrier: None, rollers: None, bearing: None, meshes, ratio, msg })
}
