//! User-facing parameters (also the JSON spec format used by the CLI and MCP server).

use schemars::JsonSchema;
use serde::{Deserialize, Serialize};

/// Allowed values, shared by the calculation, the GUI and the JSON schema. Sizes have no upper
/// limit of their own: the largest values only keep the numbers within double precision. Whether
/// a computer can hold the solid is checked before it is built, see [`crate::cost`].
pub mod limits {
    use std::ops::RangeInclusive;

    /// Largest length [mm], a million kilometers.
    pub const MAX_LENGTH: f64 = 1e12;
    /// Most teeth of a gear or a rack. The sum of four such numbers still fits into 32 bits, and
    /// the coordinates of a tooth are exact to about 1e-7 modules.
    pub const MAX_TEETH: u32 = 1_000_000_000;

    pub const MODULE: RangeInclusive<f64> = 0.05..=MAX_LENGTH;
    pub const PRESSURE_ANGLE: RangeInclusive<f64> = 5.0..=45.0;
    pub const FACE_WIDTH: RangeInclusive<f64> = 0.1..=MAX_LENGTH;
    pub const HELIX_ANGLE: RangeInclusive<f64> = 0.0..=60.0;
    pub const ADDENDUM: RangeInclusive<f64> = 0.5..=2.0;
    pub const DEDENDUM: RangeInclusive<f64> = 0.6..=2.5;
    pub const ROOT_FILLET: RangeInclusive<f64> = 0.0..=0.6;
    pub const TEETH: RangeInclusive<u32> = 5..=MAX_TEETH;
    pub const RACK_TEETH: RangeInclusive<u32> = 1..=MAX_TEETH;
    /// Threads of a worm.
    pub const STARTS: RangeInclusive<u32> = 1..=MAX_TEETH;
    pub const PROFILE_SHIFT: RangeInclusive<f64> = -2.0..=3.0;
    /// Smallest chamfer [mm]; the largest one depends on the gear.
    pub const MIN_CHAMFER: f64 = 0.01;
    /// Smallest length of a shaft section, and height and depth of a shoulder or a recess of a rack [mm].
    pub const MIN_STEP: f64 = 0.01;
    pub const PLANETS: RangeInclusive<u32> = 1..=1000;
    pub const CENTER_DISTANCE: RangeInclusive<f64> = 0.5..=MAX_LENGTH;
    /// Angle between the axes of bevel gears [deg]. The numbers of teeth may allow less.
    pub const SHAFT_ANGLE: RangeInclusive<f64> = 10.0..=170.0;
    /// Profile shift of a bevel pinion; the gear gets the opposite one.
    pub const BEVEL_SHIFT: RangeInclusive<f64> = -2.0..=2.0;
    /// Rollers on the disc of a roller cam.
    pub const ROLLERS: RangeInclusive<u32> = 4..=MAX_TEETH;
    /// Diameter of the rollers of a roller cam [mm].
    pub const ROLLER_DIAMETER: RangeInclusive<f64> = 0.3..=MAX_LENGTH;
    pub const BOLTS: RangeInclusive<u32> = 1..=1000;
    pub const SPOKES: RangeInclusive<u32> = 2..=100;
    /// Teeth of a flexspline.
    pub const FLEX_TEETH: RangeInclusive<u32> = 10..=MAX_TEETH;
    /// Height of the teeth of a strain wave gear above their pitch circles, in modules.
    pub const WAVE_ADDENDUM: RangeInclusive<f64> = 0.3..=0.95;
    /// Space between tips and roots of a strain wave gear, in modules.
    pub const WAVE_CLEARANCE: RangeInclusive<f64> = 0.05..=0.5;
    /// How far a wave generator pushes the flexspline outwards, in modules.
    pub const DEFLECTION: RangeInclusive<f64> = 0.7..=1.3;
    /// Thinnest wall of a flexspline [mm].
    pub const FLEX_WALL: f64 = 0.05;
    /// Balls of a flexible bearing.
    pub const BALLS: RangeInclusive<u32> = 3..=MAX_TEETH;
    /// Chord tolerance of the mesh [mm].
    pub const TOLERANCE: RangeInclusive<f64> = 0.0005..=1.0;
}

/// Complete description of what to generate.
#[derive(Clone, Debug, Serialize, Deserialize, JsonSchema, PartialEq)]
#[serde(default, deny_unknown_fields)]
pub struct GearSpec {
    /// Tooth system parameters shared by every gear in the set.
    pub common: Common,
    /// Which gear / gear set to build, with per-gear options.
    pub assembly: Assembly,
}

impl Default for GearSpec {
    fn default() -> Self {
        GearSpec { common: Common::default(), assembly: Assembly::Single { gear: GearPart::default() } }
    }
}

impl GearSpec {
    /// Size [mm] by which accuracies, walls and pictures are chosen: the module. A roller cam has none; there a roller
    /// counts as much as the three teeth of a gear between which it would lie.
    pub fn scale(&self) -> f64 {
        match &self.assembly {
            Assembly::RollerCam { rollers, .. } => rollers.diameter / 6.0,
            _ => self.common.module,
        }
    }
}

/// Helix hand.
#[derive(Clone, Copy, Debug, Serialize, Deserialize, JsonSchema, PartialEq, Eq, Default)]
#[serde(rename_all = "snake_case")]
pub enum Hand {
    #[default]
    Right,
    Left,
}

impl Hand {
    pub fn sign(self) -> f64 {
        match self {
            Hand::Right => 1.0,
            Hand::Left => -1.0,
        }
    }
}

/// Tooth system parameters (ISO 53 style basic rack, involute profile). Roller cams only use helix_hand and backlash,
/// strain wave gears only module, face_width, backlash and, for involute teeth, pressure_angle.
#[derive(Clone, Debug, Serialize, Deserialize, JsonSchema, PartialEq)]
#[serde(default, deny_unknown_fields)]
pub struct Common {
    /// Normal module m_n [mm]. For helical gears the transverse module is m_n / cos(beta).
    /// Worm sets: axial module of the worm, which is the transverse module of the wheel. Bevel gears: at the large end.
    #[schemars(range(min = *limits::MODULE.start()))]
    pub module: f64,
    /// Normal pressure angle [deg]. Default 20.
    #[schemars(range(min = *limits::PRESSURE_ANGLE.start(), max = *limits::PRESSURE_ANGLE.end()))]
    pub pressure_angle: f64,
    /// Face width = gear thickness (tooth length along the axis) [mm]. Single gears of a set can have their own.
    /// Worm sets: thickness of the wheel; the length of the worm is given there. Bevel gears: length of the teeth along
    /// the pitch cone, at most about a third of the cone distance is usual.
    #[schemars(range(min = *limits::FACE_WIDTH.start()))]
    pub face_width: f64,
    /// Helix angle at the pitch circle [deg]. 0 = spur gear, usually 8-20 for helical and 25-40 for herringbone gears.
    /// Bevel gears: spiral angle of the teeth, the same from the large to the small end; 35 is usual for spiral bevel gears.
    /// Not used for worm sets, whose lead angle follows from the pitch diameter of the worm.
    #[schemars(range(min = *limits::HELIX_ANGLE.start(), max = *limits::HELIX_ANGLE.end()))]
    pub helix_angle: f64,
    /// Helix hand of the first gear (single gear / pinion / sun / worm / roller cam). Mating gears get the correct hand
    /// automatically.
    pub helix_hand: Hand,
    /// Herringbone (double helical): two opposite helices meeting at mid face width. Needs helix_angle > 0.
    /// Not used for worm sets and bevel gears.
    /// helix_hand is then the hand of the left (z < face_width / 2) half.
    pub herringbone: bool,
    /// Backlash per mesh, measured along the pitch circle [mm], at most one module.
    /// Each gear's teeth are thinned by backlash/2. Roller cams: how much wider than a roller the groove is, 0 = no
    /// backlash.
    #[schemars(range(min = 0))]
    pub backlash: f64,
    /// Addendum coefficient (tooth height above pitch circle, in modules). Default 1.0.
    #[schemars(range(min = *limits::ADDENDUM.start(), max = *limits::ADDENDUM.end()))]
    pub addendum_coef: f64,
    /// Dedendum coefficient (depth below pitch circle, in modules), not less than addendum_coef. Ring gears need a
    /// clearance of about 0.1 at least. Default 1.25.
    #[schemars(range(min = *limits::DEDENDUM.start(), max = *limits::DEDENDUM.end()))]
    pub dedendum_coef: f64,
    /// Tool tip radius coefficient = root fillet size (in modules). 0 = sharp, but bevel gears and throated worm wheels
    /// get at least 0.02. Fillets too large for the clearance (dedendum_coef - addendum_coef) are reduced. Default 0.38.
    #[schemars(range(min = *limits::ROOT_FILLET.start(), max = *limits::ROOT_FILLET.end()))]
    pub root_fillet_coef: f64,
}

impl Default for Common {
    fn default() -> Self {
        Common {
            module: 2.0,
            pressure_angle: 20.0,
            face_width: 10.0,
            helix_angle: 0.0,
            helix_hand: Hand::Right,
            herringbone: false,
            backlash: 0.0,
            addendum_coef: 1.0,
            dedendum_coef: 1.25,
            root_fillet_coef: 0.38,
        }
    }
}

/// How the numbers of teeth and the profile shifts of a gear set are chosen.
#[derive(Clone, Copy, Debug, Serialize, Deserialize, JsonSchema, PartialEq, Eq, Default)]
#[serde(rename_all = "snake_case")]
pub enum SizingMode {
    /// The given teeth and profile_shift are used; the center distance follows from them.
    #[default]
    Teeth,
    /// The center distance is given; teeth and profile shifts are chosen so that it is met exactly.
    CenterDistance,
}

/// Size of a gear set: by numbers of teeth or by center distance.
#[derive(Clone, Debug, Default, Serialize, Deserialize, JsonSchema, PartialEq)]
#[serde(default, deny_unknown_fields)]
pub struct Sizing {
    pub mode: SizingMode,
    /// Only for mode center_distance: distance between the axes of the two gears, planetary: sun to planet,
    /// rack_pinion: from the axis of the pinion to the pitch line of the rack, worm: between the crossing axes [mm].
    pub center_distance: f64,
    /// Only for mode center_distance: wanted ratio, from which the numbers of teeth are chosen. Pair and internal:
    /// teeth of the gear or ring / teeth of the pinion. Planetary: sun to carrier with fixed ring = 1 + ring / sun teeth.
    /// Worm: teeth of the wheel / starts of the worm. Not used for rack_pinion.
    pub ratio: f64,
    /// Only for mode center_distance: ignore `ratio`, use the teeth given for the gears and adapt only the profile shifts.
    pub keep_teeth: bool,
}

/// Which gear set to build.
#[derive(Clone, Debug, Serialize, Deserialize, JsonSchema, PartialEq)]
#[serde(tag = "type", rename_all = "snake_case", deny_unknown_fields)]
pub enum Assembly {
    /// A single external gear.
    Single {
        #[serde(default)]
        gear: GearPart,
    },
    /// Two meshing external gears. The pinion sits at the origin, the gear at +X.
    Pair {
        #[serde(default)]
        sizing: Sizing,
        #[serde(default)]
        pinion: GearPart,
        #[serde(default)]
        gear: GearPart,
    },
    /// Internal (ring) gear at the origin with an external pinion meshing inside it.
    Internal {
        #[serde(default)]
        sizing: Sizing,
        #[serde(default)]
        pinion: GearPart,
        #[serde(default)]
        ring: RingPart,
    },
    /// Planetary set: sun at the origin, planets around it, ring gear outside.
    /// Ring teeth = sun teeth + 2 x planet teeth; the ring profile shift is computed automatically.
    Planetary {
        #[serde(default)]
        sizing: Sizing,
        #[serde(default)]
        sun: GearPart,
        #[serde(default)]
        planet: GearPart,
        /// Number of planet gears.
        #[serde(default = "default_planets")]
        #[schemars(range(min = *limits::PLANETS.start(), max = *limits::PLANETS.end()))]
        planet_count: u32,
        #[serde(default)]
        ring: RingPart,
        #[serde(default)]
        carrier: Carrier,
    },
    /// Rack and pinion. The pinion sits at the origin, the rack beside it at -X (below it in pictures)
    /// with its length along Y.
    RackPinion {
        #[serde(default)]
        sizing: Sizing,
        #[serde(default)]
        pinion: GearPart,
        #[serde(default)]
        rack: RackPart,
    },
    /// Worm and worm wheel, whose axes cross at 90 degrees. The wheel sits at the origin with its axis along Z, the
    /// worm beside it at -X (below it in pictures) with its axis along Y.
    Worm {
        #[serde(default)]
        sizing: Sizing,
        #[serde(default)]
        worm: WormPart,
        #[serde(default)]
        wheel: WheelPart,
    },
    /// Two bevel gears, whose axes meet at an angle. The gear sits at the origin with its axis along Z, the pinion beside
    /// it at -X (below it in pictures); at a shaft angle of 90 degrees its axis is X. The center distance mode does not
    /// exist here, because the axes meet.
    Bevel {
        /// Angle between the axes [deg], usually 90.
        #[serde(default = "right_angle")]
        #[schemars(range(min = *limits::SHAFT_ANGLE.start(), max = *limits::SHAFT_ANGLE.end()))]
        shaft_angle: f64,
        /// Profile shift coefficient of the pinion (in modules), usually 0 to 0.5. The gear gets the opposite one, so the
        /// pitch cones stay the same.
        #[serde(default)]
        #[schemars(range(min = *limits::BEVEL_SHIFT.start(), max = *limits::BEVEL_SHIFT.end()))]
        profile_shift: f64,
        #[serde(default)]
        pinion: BevelPart,
        #[serde(default)]
        gear: BevelPart,
    },
    /// Roller cam: a disc on which rollers (cam followers, roller bearings) stand in a circle, and a cylinder cam with a
    /// spiral groove around it that turns the disc at a constant ratio, without backlash. The disc sits at the origin with
    /// its axis along Z. The rollers stand on its right face (+Z) with their axes parallel to its own. The cam lies across
    /// them at -X, its axis along Y. Of `common` only helix_hand and backlash are used.
    RollerCam {
        /// Distance between the axes of the disc and of the cam, seen from above [mm]. 0 = automatic: the rollers then pass
        /// the axis of the cam as closely as possible.
        #[serde(default)]
        #[schemars(range(min = 0))]
        center_distance: f64,
        #[serde(default)]
        cam: CamPart,
        #[serde(default)]
        disc: DiscPart,
        #[serde(default)]
        rollers: Rollers,
    },
    /// Strain wave gear (harmonic drive): an elliptical wave generator bends a thin cup with outer teeth, the flexspline, so
    /// that they mesh at two places with the inner teeth of a rigid ring, the circular spline. The ring has 2 teeth more, so a
    /// turn of the generator moves both gears by only 2 teeth against each other: ratio = flexspline.teeth / 2 with the
    /// circular spline fixed. All parts lie around the origin with their axis along Z; the long axis of the generator points
    /// along X and the flexspline opens to the left (-Z). The teeth of the circular spline are exactly what the bent
    /// flexspline leaves free on its way. The assembly shows the bent flexspline and bearing; separate files contain them
    /// round, as they are made. Of `common` only module, face_width (length of the flexspline teeth), backlash and, for
    /// involute teeth, pressure_angle are used.
    StrainWave {
        #[serde(default)]
        profile: WaveProfile,
        #[serde(default)]
        flexspline: Flexspline,
        #[serde(default)]
        circular_spline: CircularSpline,
        #[serde(default)]
        generator: WaveGenerator,
        #[serde(default)]
        bearing: FlexBearing,
    },
    /// Simple strain wave gear with two ordinary ball bearings ("lite"): instead of an ellipse with a flexible bearing, an arm
    /// on the input shaft carries a round deep groove bearing at both ends. They push the flexspline outwards at two opposite
    /// places, so it takes the shape of an elastic ring between two rollers, for which the teeth of both gears are made.
    /// Cheap and easy to build. But the flexspline is only supported at two places, and is bent more there: it carries less
    /// torque and yields more than with an elliptical wave generator. Ratio, position of the parts and the used fields of
    /// `common` are those of strain_wave.
    StrainWaveLite {
        #[serde(default)]
        profile: WaveProfile,
        #[serde(default)]
        flexspline: Flexspline,
        #[serde(default)]
        circular_spline: CircularSpline,
        #[serde(default)]
        arm: WaveArm,
        #[serde(default)]
        bearings: ArmBearings,
    },
}

fn default_planets() -> u32 {
    3
}

fn right_angle() -> f64 {
    90.0
}

impl Assembly {
    pub fn kind(&self) -> AssemblyKind {
        match self {
            Assembly::Single { .. } => AssemblyKind::Single,
            Assembly::Pair { .. } => AssemblyKind::Pair,
            Assembly::Internal { .. } => AssemblyKind::Internal,
            Assembly::Planetary { .. } => AssemblyKind::Planetary,
            Assembly::RackPinion { .. } => AssemblyKind::RackPinion,
            Assembly::Worm { .. } => AssemblyKind::Worm,
            Assembly::Bevel { .. } => AssemblyKind::Bevel,
            Assembly::RollerCam { .. } => AssemblyKind::RollerCam,
            Assembly::StrainWave { .. } => AssemblyKind::StrainWave,
            Assembly::StrainWaveLite { .. } => AssemblyKind::StrainWaveLite,
        }
    }

    /// Missing for a single gear, for bevel gears and strain wave gears, which have no center distance, and for roller
    /// cams, which have no teeth to choose.
    pub fn sizing(&self) -> Option<&Sizing> {
        match self {
            Assembly::Single { .. }
            | Assembly::Bevel { .. }
            | Assembly::RollerCam { .. }
            | Assembly::StrainWave { .. }
            | Assembly::StrainWaveLite { .. } => None,
            Assembly::Pair { sizing, .. }
            | Assembly::Internal { sizing, .. }
            | Assembly::Planetary { sizing, .. }
            | Assembly::RackPinion { sizing, .. }
            | Assembly::Worm { sizing, .. } => Some(sizing),
        }
    }

    pub fn sizing_mut(&mut self) -> Option<&mut Sizing> {
        match self {
            Assembly::Single { .. }
            | Assembly::Bevel { .. }
            | Assembly::RollerCam { .. }
            | Assembly::StrainWave { .. }
            | Assembly::StrainWaveLite { .. } => None,
            Assembly::Pair { sizing, .. }
            | Assembly::Internal { sizing, .. }
            | Assembly::Planetary { sizing, .. }
            | Assembly::RackPinion { sizing, .. }
            | Assembly::Worm { sizing, .. } => Some(sizing),
        }
    }

    /// Numbers of teeth and profile shifts of the gears whose center distance `sizing` describes:
    /// pinion and gear, pinion and ring, sun and planet, only the pinion of a rack or only the wheel of a worm.
    pub fn main_gears_mut(&mut self) -> Vec<(&mut u32, &mut f64)> {
        match self {
            Assembly::Single { .. }
            | Assembly::Bevel { .. }
            | Assembly::RollerCam { .. }
            | Assembly::StrainWave { .. }
            | Assembly::StrainWaveLite { .. } => Vec::new(),
            Assembly::Internal { pinion, ring, .. } => {
                vec![(&mut pinion.teeth, &mut pinion.profile_shift), (&mut ring.teeth, &mut ring.profile_shift)]
            }
            Assembly::Pair { pinion: a, gear: b, .. } | Assembly::Planetary { sun: a, planet: b, .. } => {
                vec![(&mut a.teeth, &mut a.profile_shift), (&mut b.teeth, &mut b.profile_shift)]
            }
            Assembly::RackPinion { pinion, .. } => vec![(&mut pinion.teeth, &mut pinion.profile_shift)],
            Assembly::Worm { wheel, .. } => vec![(&mut wheel.teeth, &mut wheel.profile_shift)],
        }
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize, JsonSchema)]
#[serde(rename_all = "snake_case")]
pub enum AssemblyKind {
    Single,
    Pair,
    Internal,
    Planetary,
    RackPinion,
    Worm,
    Bevel,
    RollerCam,
    StrainWave,
    StrainWaveLite,
}

impl AssemblyKind {
    pub const ALL: [AssemblyKind; 10] = [
        AssemblyKind::Single,
        AssemblyKind::Pair,
        AssemblyKind::Internal,
        AssemblyKind::Planetary,
        AssemblyKind::RackPinion,
        AssemblyKind::Worm,
        AssemblyKind::Bevel,
        AssemblyKind::RollerCam,
        AssemblyKind::StrainWave,
        AssemblyKind::StrainWaveLite,
    ];

    pub fn label_zh(self) -> &'static str {
        match self {
            AssemblyKind::Single => "外齒輪",
            AssemblyKind::Pair => "外齒輪組件",
            AssemblyKind::Internal => "內外齒輪組件",
            AssemblyKind::Planetary => "行星齒輪組件",
            AssemblyKind::RackPinion => "齒輪齒條組件",
            AssemblyKind::Worm => "蝸桿蝸輪組件",
            AssemblyKind::Bevel => "傘齒輪組件",
            AssemblyKind::RollerCam => "滾子凸輪組件",
            AssemblyKind::StrainWave => "諧波減速組件",
            AssemblyKind::StrainWaveLite => "諧波減速 Lite 組件",
        }
    }
    /// Is it a strain wave gear, one of whose parts gets bent?
    pub fn has_flexspline(self) -> bool {
        matches!(self, AssemblyKind::StrainWave | AssemblyKind::StrainWaveLite)
    }
    /// Name for a narrow place.
    pub fn short_zh(self) -> &'static str {
        match self {
            AssemblyKind::Pair => "外齒輪組",
            AssemblyKind::StrainWaveLite => "諧波 Lite",
            _ => self.label_zh().trim_end_matches("組件"),
        }
    }
    pub fn key(self) -> &'static str {
        match self {
            AssemblyKind::Single => "single",
            AssemblyKind::Pair => "pair",
            AssemblyKind::Internal => "internal",
            AssemblyKind::Planetary => "planetary",
            AssemblyKind::RackPinion => "rack_pinion",
            AssemblyKind::Worm => "worm",
            AssemblyKind::Bevel => "bevel",
            AssemblyKind::RollerCam => "roller_cam",
            AssemblyKind::StrainWave => "strain_wave",
            AssemblyKind::StrainWaveLite => "strain_wave_lite",
        }
    }
    pub fn from_key(s: &str) -> Option<AssemblyKind> {
        AssemblyKind::ALL.into_iter().find(|k| k.key() == s)
    }
}

/// Bore (shaft hole) cross-section.
#[derive(Clone, Copy, Debug, Serialize, Deserialize, JsonSchema, PartialEq, Eq, Default)]
#[serde(rename_all = "snake_case")]
pub enum BoreShape {
    #[default]
    Round,
    Square,
    Hex,
}

impl BoreShape {
    /// Number of flats, 0 for a round bore.
    pub fn flats(self) -> u32 {
        match self {
            BoreShape::Round => 0,
            BoreShape::Square => 4,
            BoreShape::Hex => 6,
        }
    }
}

/// One side of a gear: left (towards -Z) or right (towards +Z).
#[derive(Clone, Copy, Debug, Serialize, Deserialize, JsonSchema, PartialEq, Eq, Default)]
#[serde(rename_all = "snake_case")]
pub enum Side {
    #[default]
    Left,
    Right,
}

impl Side {
    pub const BOTH: [Side; 2] = [Side::Left, Side::Right];

    /// Direction along Z out of the gear.
    pub fn sign(self) -> f64 {
        match self {
            Side::Left => -1.0,
            Side::Right => 1.0,
        }
    }
}

/// Hole along the axis, through the gear with its hubs and shafts or from one end to a depth.
#[derive(Clone, Debug, Serialize, Deserialize, JsonSchema, PartialEq)]
#[serde(default, deny_unknown_fields)]
pub struct Bore {
    pub enabled: bool,
    /// round, square or hex.
    pub shape: BoreShape,
    /// Diameter for a round bore; width across flats for square / hex [mm].
    pub size: f64,
    /// Depth of a blind hole from the end of the part [mm]. 0 = through the whole part.
    #[schemars(range(min = 0))]
    pub depth: f64,
    /// End from which a blind hole goes in. Not used if depth is 0.
    pub side: Side,
}

impl Default for Bore {
    fn default() -> Self {
        Bore { enabled: false, shape: BoreShape::Round, size: 5.0, depth: 0.0, side: Side::Left }
    }
}

/// One section of a stepped shaft.
#[derive(Clone, Debug, Serialize, Deserialize, JsonSchema, PartialEq)]
#[serde(default, deny_unknown_fields)]
pub struct ShaftStep {
    /// Diameter [mm].
    pub diameter: f64,
    /// Length along the axis [mm].
    pub length: f64,
}

impl Default for ShaftStep {
    fn default() -> Self {
        ShaftStep { diameter: 8.0, length: 10.0 }
    }
}

/// Cylindrical hub ("shoulder") on one side of the gear.
#[derive(Clone, Debug, Serialize, Deserialize, JsonSchema, PartialEq)]
#[serde(default, deny_unknown_fields)]
pub struct Hub {
    pub enabled: bool,
    /// Hub outer diameter [mm]. Must be smaller than the root diameter.
    pub diameter: f64,
    /// Hub length along the axis [mm].
    pub length: f64,
}

impl Default for Hub {
    fn default() -> Self {
        Hub { enabled: false, diameter: 16.0, length: 6.0 }
    }
}

/// Which hub carries the radial set-screw holes.
#[derive(Clone, Copy, Debug, Serialize, Deserialize, JsonSchema, PartialEq, Eq, Default)]
#[serde(rename_all = "snake_case")]
pub enum HubSide {
    #[default]
    Left,
    Right,
    Both,
}

/// Radial set-screw hole(s) through a hub into the bore. Requires a bore and a hub on that side.
#[derive(Clone, Debug, Serialize, Deserialize, JsonSchema, PartialEq)]
#[serde(default, deny_unknown_fields)]
pub struct SetScrew {
    pub enabled: bool,
    /// Hole diameter [mm] (e.g. 2.5 for an M3 tap drill, or 3.0 for clearance).
    pub diameter: f64,
    /// Which hub: left (z < 0), right (z > face width) or both.
    pub side: HubSide,
    /// Holes per hub: 1 or 2.
    #[schemars(range(min = 1, max = 2))]
    pub count: u32,
    /// Angle between the two holes when count = 2 [deg]. Snapped to the flats of a square / hex bore.
    pub spacing: f64,
}

impl Default for SetScrew {
    fn default() -> Self {
        SetScrew { enabled: false, diameter: 3.0, side: HubSide::Left, count: 1, spacing: 90.0 }
    }
}

impl SetScrew {
    /// Angle [deg] between the two holes. The screws press on the flats of a square or hex bore.
    pub fn angle(&self, shape: BoreShape) -> f64 {
        let n = shape.flats() as f64;
        if n == 0.0 {
            return self.spacing;
        }
        (self.spacing * n / 360.0).round().rem_euclid(n).max(1.0) * 360.0 / n
    }
}

/// Which edges of the teeth a chamfer breaks.
#[derive(Clone, Copy, Debug, Serialize, Deserialize, JsonSchema, PartialEq, Eq, Default)]
#[serde(rename_all = "snake_case")]
pub enum ChamferEdges {
    /// Only the tooth tips, as turned on a lathe.
    #[default]
    Tip,
    /// The whole tooth outline: tips, flanks and roots.
    Profile,
}

/// 45 degree chamfer between the teeth and the end faces. Each end face can have it or not.
#[derive(Clone, Debug, Serialize, Deserialize, JsonSchema, PartialEq)]
#[serde(default, deny_unknown_fields)]
pub struct Chamfer {
    /// Chamfer the left end face of the teeth (z = 0).
    pub left: bool,
    /// Chamfer the right end face of the teeth (z = face width).
    pub right: bool,
    /// Size C [mm], the same along the axis and into the tooth. Usually 0.1 to 0.3 modules.
    pub size: f64,
    /// tip: only the tooth tips, as turned on a lathe. profile: the whole tooth outline.
    pub edges: ChamferEdges,
}

impl Default for Chamfer {
    fn default() -> Self {
        Chamfer { left: false, right: false, size: 0.5, edges: ChamferEdges::Tip }
    }
}

impl Chamfer {
    /// Size at the left and the right end face, 0 where there is none.
    pub fn sizes(&self) -> [f64; 2] {
        [self.left, self.right].map(|on| if on { self.size } else { 0.0 })
    }
}

/// Where spokes that are thinner than the gear lie along its axis.
#[derive(Clone, Copy, Debug, Serialize, Deserialize, JsonSchema, PartialEq, Eq, Default)]
#[serde(rename_all = "snake_case")]
pub enum SpokePosition {
    /// Flush with the left face of the gear (z = 0, below if the gear lies flat).
    Left,
    /// Equally deep on both sides.
    #[default]
    Center,
    /// Flush with the right face of the gear (z = face_width, above if the gear lies flat).
    Right,
    /// At the distance `offset` from the middle.
    Offset,
}

/// Spokes between the middle of an external gear and the rim with its teeth, instead of a full disc. All dimensions that
/// are 0 are chosen automatically.
#[derive(Clone, Debug, Serialize, Deserialize, JsonSchema, PartialEq)]
#[serde(default, deny_unknown_fields)]
pub struct Spokes {
    pub enabled: bool,
    /// Number of spokes.
    #[schemars(range(min = *limits::SPOKES.start(), max = *limits::SPOKES.end()))]
    pub count: u32,
    /// Width of a spoke, across it and square to the axis [mm]. 0 = automatic.
    #[schemars(range(min = 0))]
    pub width: f64,
    /// Thickness of the spokes along the axis [mm]. 0 = as thick as the gear.
    #[schemars(range(min = 0))]
    pub thickness: f64,
    /// Where spokes that are thinner than the gear lie along its axis.
    pub position: SpokePosition,
    /// Distance from the middle of the face width to the middle of the spokes [mm], positive towards the right face (+Z).
    /// Only used if position is `offset`, at most (face width - thickness) / 2.
    pub offset: f64,
    /// Diameter of the solid middle, from which the spokes start [mm]. It has to be larger than the hubs, the shafts and
    /// the bore. 0 = automatic.
    #[schemars(range(min = 0))]
    pub hub_diameter: f64,
    /// Thickness of the rim from the root circle of the teeth inwards [mm]. 0 = automatic (3 modules if there is room).
    #[schemars(range(min = 0))]
    pub rim_thickness: f64,
    /// Radius of the fillets at both ends of the spokes [mm]. 0 = automatic.
    #[schemars(range(min = 0))]
    pub fillet: f64,
}

impl Default for Spokes {
    fn default() -> Self {
        Spokes {
            enabled: false,
            count: 5,
            width: 0.0,
            thickness: 0.0,
            position: SpokePosition::default(),
            offset: 0.0,
            hub_diameter: 0.0,
            rim_thickness: 0.0,
            fillet: 0.0,
        }
    }
}

/// Options of one external gear.
#[derive(Clone, Debug, Serialize, Deserialize, JsonSchema, PartialEq)]
#[serde(default, deny_unknown_fields)]
pub struct GearPart {
    /// Number of teeth, without an upper limit. The solid grows with it: about 20 to 70 KB of STEP file per tooth.
    /// Not used in sizing mode center_distance unless keep_teeth is set.
    #[schemars(range(min = *limits::TEETH.start()))]
    pub teeth: u32,
    /// Profile shift coefficient x (addendum modification, in modules), usually -0.5 to 1.
    /// Not used in sizing mode center_distance.
    #[schemars(range(min = *limits::PROFILE_SHIFT.start(), max = *limits::PROFILE_SHIFT.end()))]
    pub profile_shift: f64,
    /// Own face width of this gear [mm], centered on the common one. 0 = same as common.face_width.
    #[schemars(range(min = 0))]
    pub face_width: f64,
    pub chamfer: Chamfer,
    pub bore: Bore,
    /// Hub on the left side (extends towards -Z).
    pub hub_left: Hub,
    /// Hub on the right side (extends beyond the face width, +Z).
    pub hub_right: Hub,
    /// Shaft in one piece with the gear on its left side: any number of sections with their own diameter and length,
    /// from the gear (or its left hub) outwards. Empty = no shaft.
    pub shaft_left: Vec<ShaftStep>,
    /// The same on the right side.
    pub shaft_right: Vec<ShaftStep>,
    pub set_screw: SetScrew,
    /// Spokes instead of a full disc between the middle and the teeth.
    pub spokes: Spokes,
}

impl Default for GearPart {
    fn default() -> Self {
        GearPart {
            teeth: 20,
            profile_shift: 0.0,
            face_width: 0.0,
            chamfer: Chamfer::default(),
            bore: Bore::default(),
            hub_left: Hub::default(),
            hub_right: Hub::default(),
            shaft_left: Vec::new(),
            shaft_right: Vec::new(),
            set_screw: SetScrew::default(),
            spokes: Spokes::default(),
        }
    }
}

/// Options of the internal (ring) gear.
#[derive(Clone, Debug, Serialize, Deserialize, JsonSchema, PartialEq)]
#[serde(default, deny_unknown_fields)]
pub struct RingPart {
    /// Number of teeth. Ignored for planetary sets (computed as sun + 2 x planet).
    /// Not used in sizing mode center_distance unless keep_teeth is set.
    #[schemars(range(min = *limits::TEETH.start()))]
    pub teeth: u32,
    /// Profile shift coefficient. Ignored for planetary sets (computed from the center distance).
    /// Not used in sizing mode center_distance.
    #[schemars(range(min = *limits::PROFILE_SHIFT.start(), max = *limits::PROFILE_SHIFT.end()))]
    pub profile_shift: f64,
    /// Own face width of the ring [mm], centered on the common one. 0 = same as common.face_width.
    #[schemars(range(min = 0))]
    pub face_width: f64,
    /// Outer rim diameter [mm]. 0 = automatic (root diameter + 6 modules).
    pub outer_diameter: f64,
    pub chamfer: Chamfer,
}

impl Default for RingPart {
    fn default() -> Self {
        RingPart { teeth: 60, profile_shift: 0.0, face_width: 0.0, outer_diameter: 0.0, chamfer: Chamfer::default() }
    }
}

/// How a carrier holds the planets.
#[derive(Clone, Copy, Debug, Serialize, Deserialize, JsonSchema, PartialEq, Eq, Default)]
#[serde(rename_all = "snake_case")]
pub enum Seat {
    /// A pin in one piece with the carrier for every planet.
    #[default]
    Pin,
    /// A through hole for every planet, for separate pins, screws or shafts of the planets.
    Hole,
}

/// Planet carrier: a round plate beside the planets with a pin or a hole for each of them, and a stepped shaft on
/// the outer side.
#[derive(Clone, Debug, Serialize, Deserialize, JsonSchema, PartialEq)]
#[serde(default, deny_unknown_fields)]
pub struct Carrier {
    /// Also make the carrier. Without it the set consists only of gears.
    pub enabled: bool,
    /// Side of the planets on which the plate lies. Its shaft points away from them.
    pub side: Side,
    /// Diameter of the plate [mm]. 0 = automatic (some material around the pins or holes).
    #[schemars(range(min = 0))]
    pub diameter: f64,
    /// Thickness of the plate [mm].
    #[schemars(range(min = limits::MIN_STEP))]
    pub thickness: f64,
    /// Axial distance between the planets (with their hubs) and the plate [mm].
    #[schemars(range(min = 0))]
    pub gap: f64,
    /// pin: pins in one piece with the plate. hole: through holes for separate pins, screws or shafts of the planets.
    pub seat: Seat,
    /// Diameter of the pins or holes [mm]. 0 = automatic: pins 0.2 mm thinner than the bore of the planets, holes as
    /// wide as that bore (or 0.2 mm wider than the shaft of the planets on this side).
    #[schemars(range(min = 0))]
    pub seat_diameter: f64,
    /// Length of the pins above the plate [mm]. 0 = automatic: to the far end of the planets.
    #[schemars(range(min = 0))]
    pub pin_length: f64,
    /// Hole along the axis through the plate and its shaft, or blind from one side.
    pub bore: Bore,
    /// Shaft on the outer side of the plate: any number of sections with their own diameter and length, from the plate
    /// outwards. Empty = no shaft.
    pub shaft: Vec<ShaftStep>,
}

impl Default for Carrier {
    fn default() -> Self {
        Carrier {
            enabled: false,
            side: Side::Right,
            diameter: 0.0,
            thickness: 5.0,
            gap: 0.5,
            seat: Seat::Pin,
            seat_diameter: 0.0,
            pin_length: 0.0,
            bore: Bore::default(),
            shaft: Vec::new(),
        }
    }
}

/// What the lower part of a rack, between its back and the teeth, looks like on one side.
#[derive(Clone, Copy, Debug, Serialize, Deserialize, JsonSchema, PartialEq, Eq, Default)]
#[serde(rename_all = "snake_case")]
pub enum SideShape {
    /// Straight down from the teeth.
    #[default]
    None,
    /// The lower part stands out.
    Shoulder,
    /// The lower part is set back.
    Recess,
}

/// Lower part of a rack on one side: straight, with a shoulder or set back.
#[derive(Clone, Debug, Serialize, Deserialize, JsonSchema, PartialEq)]
#[serde(default, deny_unknown_fields)]
pub struct RackSide {
    /// none, shoulder (the lower part is wider than the teeth) or recess (it is narrower).
    pub shape: SideShape,
    /// Height of the shoulder or the recess, measured from the back of the rack [mm]. It must stay below the tooth roots.
    pub height: f64,
    /// How far the shoulder stands out or the recess goes in, in the direction of the face width [mm].
    pub depth: f64,
}

impl Default for RackSide {
    fn default() -> Self {
        RackSide { shape: SideShape::None, height: 3.0, depth: 3.0 }
    }
}

/// Options of a rack.
#[derive(Clone, Debug, Serialize, Deserialize, JsonSchema, PartialEq)]
#[serde(default, deny_unknown_fields)]
pub struct RackPart {
    /// Number of teeth. The length follows from it: teeth x pi x module / cos(helix_angle).
    /// Not used if `length` is given.
    #[schemars(range(min = *limits::RACK_TEETH.start()))]
    pub teeth: u32,
    /// Length of the bar [mm]. 0 = from the number of teeth. Otherwise as many teeth as fit are placed in the middle.
    #[schemars(range(min = 0))]
    pub length: f64,
    /// Height from the back to the tooth tips [mm]. 0 = automatic (3 modules of material below the tooth roots).
    #[schemars(range(min = 0))]
    pub height: f64,
    /// Own face width of the rack [mm], centered on the common one. 0 = same as common.face_width.
    #[schemars(range(min = 0))]
    pub face_width: f64,
    pub chamfer: Chamfer,
    /// Lower part on the left side (z = 0).
    pub left: RackSide,
    /// Lower part on the right side (z = face width).
    pub right: RackSide,
}

impl Default for RackPart {
    fn default() -> Self {
        RackPart {
            teeth: 20,
            length: 0.0,
            height: 0.0,
            face_width: 0.0,
            chamfer: Chamfer::default(),
            left: RackSide::default(),
            right: RackSide::default(),
        }
    }
}

/// Options of a worm.
#[derive(Clone, Debug, Serialize, Deserialize, JsonSchema, PartialEq)]
#[serde(default, deny_unknown_fields)]
pub struct WormPart {
    /// Number of starts z1: threads side by side, usually 1 to 6. One turn of the worm moves the wheel by so many teeth.
    #[schemars(range(min = *limits::STARTS.start()))]
    pub starts: u32,
    /// Pitch diameter d1 [mm]. It determines the lead angle: tan(gamma) = starts x module / d1.
    /// 0 = automatic: 10 modules, in sizing mode center_distance what the distance leaves beside the wheel.
    #[schemars(range(min = 0))]
    pub pitch_diameter: f64,
    /// Length of the thread along the axis [mm]. 0 = automatic (as long as the wheel can reach).
    #[schemars(range(min = 0))]
    pub length: f64,
    /// At the ends of the thread.
    pub chamfer: Chamfer,
    pub bore: Bore,
    /// Hub at the left end of the thread (extends towards -Y in the assembly).
    pub hub_left: Hub,
    /// Hub at the right end of the thread (+Y).
    pub hub_right: Hub,
    /// Shaft in one piece with the worm on its left side: any number of sections with their own diameter and length,
    /// from the thread (or its left hub) outwards. Empty = no shaft.
    pub shaft_left: Vec<ShaftStep>,
    /// The same on the right side.
    pub shaft_right: Vec<ShaftStep>,
    pub set_screw: SetScrew,
}

impl Default for WormPart {
    fn default() -> Self {
        WormPart {
            starts: 1,
            pitch_diameter: 0.0,
            length: 0.0,
            chamfer: Chamfer::default(),
            bore: Bore::default(),
            hub_left: Hub::default(),
            hub_right: Hub::default(),
            shaft_left: Vec::new(),
            shaft_right: Vec::new(),
            set_screw: SetScrew::default(),
        }
    }
}

impl WormPart {
    /// The same part as a gear: a worm is a gear with very few teeth, which wind around it.
    pub fn as_gear(&self) -> GearPart {
        GearPart {
            teeth: self.starts,
            profile_shift: 0.0,
            face_width: self.length,
            chamfer: self.chamfer.clone(),
            bore: self.bore.clone(),
            hub_left: self.hub_left.clone(),
            hub_right: self.hub_right.clone(),
            shaft_left: self.shaft_left.clone(),
            shaft_right: self.shaft_right.clone(),
            set_screw: self.set_screw.clone(),
            spokes: Spokes::default(),
        }
    }

    /// Takes over chamfers, bore, hubs, shafts and set screws of a gear.
    pub fn take_body(&mut self, g: GearPart) {
        self.chamfer = g.chamfer;
        self.bore = g.bore;
        (self.hub_left, self.hub_right) = (g.hub_left, g.hub_right);
        (self.shaft_left, self.shaft_right) = (g.shaft_left, g.shaft_right);
        self.set_screw = g.set_screw;
    }
}

/// Teeth of a worm wheel.
#[derive(Clone, Copy, Debug, Serialize, Deserialize, JsonSchema, PartialEq, Eq, Default)]
#[serde(rename_all = "snake_case")]
pub enum WheelForm {
    /// The teeth wrap around the worm and touch it along lines, as cut by a hob of the shape of the worm.
    #[default]
    Throated,
    /// A helical gear, which touches the worm only at points: for small loads, easy to make.
    Cylindrical,
}

/// Options of a worm wheel.
#[derive(Clone, Debug, Serialize, Deserialize, JsonSchema, PartialEq)]
#[serde(default, deny_unknown_fields)]
pub struct WheelPart {
    /// Number of teeth z2, without an upper limit. Not used in sizing mode center_distance unless keep_teeth is set.
    #[schemars(range(min = *limits::TEETH.start()))]
    pub teeth: u32,
    /// Profile shift coefficient x2 (in modules), usually -0.5 to 1. It moves the worm away from the wheel.
    /// Not used in sizing mode center_distance.
    #[schemars(range(min = *limits::PROFILE_SHIFT.start(), max = *limits::PROFILE_SHIFT.end()))]
    pub profile_shift: f64,
    /// throated: the teeth wrap around the worm (line contact). cylindrical: a helical gear (point contact).
    pub form: WheelForm,
    /// Only for form throated: largest diameter of the wheel, at the outer edges of the teeth [mm].
    /// 0 = automatic (throat diameter + 1 module).
    #[schemars(range(min = 0))]
    pub outer_diameter: f64,
    /// For form throated only with edges tip: at the outer edges of the teeth.
    pub chamfer: Chamfer,
    pub bore: Bore,
    /// Hub on the left side (extends towards -Z).
    pub hub_left: Hub,
    /// Hub on the right side (extends beyond the face width, +Z).
    pub hub_right: Hub,
    /// Shaft in one piece with the wheel on its left side, from the wheel (or its left hub) outwards. Empty = no shaft.
    pub shaft_left: Vec<ShaftStep>,
    /// The same on the right side.
    pub shaft_right: Vec<ShaftStep>,
    pub set_screw: SetScrew,
}

impl Default for WheelPart {
    fn default() -> Self {
        WheelPart {
            teeth: 30,
            profile_shift: 0.0,
            form: WheelForm::Throated,
            outer_diameter: 0.0,
            chamfer: Chamfer::default(),
            bore: Bore::default(),
            hub_left: Hub::default(),
            hub_right: Hub::default(),
            shaft_left: Vec::new(),
            shaft_right: Vec::new(),
            set_screw: SetScrew::default(),
        }
    }
}

impl WheelPart {
    /// The same part as a gear.
    pub fn as_gear(&self) -> GearPart {
        GearPart {
            teeth: self.teeth,
            profile_shift: self.profile_shift,
            face_width: 0.0,
            chamfer: self.chamfer.clone(),
            bore: self.bore.clone(),
            hub_left: self.hub_left.clone(),
            hub_right: self.hub_right.clone(),
            shaft_left: self.shaft_left.clone(),
            shaft_right: self.shaft_right.clone(),
            set_screw: self.set_screw.clone(),
            spokes: Spokes::default(),
        }
    }

    /// Takes over chamfers, bore, hubs, shafts and set screws of a gear.
    pub fn take_body(&mut self, g: GearPart) {
        self.chamfer = g.chamfer;
        self.bore = g.bore;
        (self.hub_left, self.hub_right) = (g.hub_left, g.hub_right);
        (self.shaft_left, self.shaft_right) = (g.shaft_left, g.shaft_right);
        self.set_screw = g.set_screw;
    }
}

/// Options of a bevel gear.
#[derive(Clone, Debug, Serialize, Deserialize, JsonSchema, PartialEq)]
#[serde(default, deny_unknown_fields)]
pub struct BevelPart {
    /// Number of teeth, without an upper limit.
    #[schemars(range(min = *limits::TEETH.start()))]
    pub teeth: u32,
    /// Material behind the teeth: height of the tooth roots at the large end above the flat back face, along the axis [mm].
    /// 0 = automatic (2 modules, less for slender pinions).
    #[schemars(range(min = 0))]
    pub back_thickness: f64,
    pub bore: Bore,
    /// Hub on the flat back face, behind the large end of the teeth (extends towards -Z in the coordinates of the part).
    pub hub_left: Hub,
    /// Hub on the flat front face, at the small end of the teeth (+Z).
    pub hub_right: Hub,
    /// Shaft in one piece with the gear on its back: any number of sections with their own diameter and length, from the
    /// back face (or its hub) outwards. Empty = no shaft.
    pub shaft_left: Vec<ShaftStep>,
    /// The same on the front.
    pub shaft_right: Vec<ShaftStep>,
    pub set_screw: SetScrew,
}

impl Default for BevelPart {
    fn default() -> Self {
        BevelPart {
            teeth: 20,
            back_thickness: 0.0,
            bore: Bore::default(),
            hub_left: Hub::default(),
            hub_right: Hub::default(),
            shaft_left: Vec::new(),
            shaft_right: Vec::new(),
            set_screw: SetScrew::default(),
        }
    }
}

impl BevelPart {
    /// The same part as a cylindrical gear.
    pub fn as_gear(&self) -> GearPart {
        GearPart {
            teeth: self.teeth,
            profile_shift: 0.0,
            face_width: 0.0,
            chamfer: Chamfer::default(),
            bore: self.bore.clone(),
            hub_left: self.hub_left.clone(),
            hub_right: self.hub_right.clone(),
            shaft_left: self.shaft_left.clone(),
            shaft_right: self.shaft_right.clone(),
            set_screw: self.set_screw.clone(),
            spokes: Spokes::default(),
        }
    }

    /// Takes over bore, hubs, shafts and set screws of a gear.
    pub fn take_body(&mut self, g: GearPart) {
        self.bore = g.bore;
        (self.hub_left, self.hub_right) = (g.hub_left, g.hub_right);
        (self.shaft_left, self.shaft_right) = (g.shaft_left, g.shaft_right);
        self.set_screw = g.set_screw;
    }
}

/// Options of a cylinder cam with a spiral groove.
#[derive(Clone, Debug, Serialize, Deserialize, JsonSchema, PartialEq)]
#[serde(default, deny_unknown_fields)]
pub struct CamPart {
    /// Number of starts: grooves side by side, usually 1. One turn of the cam moves the disc on by so many rollers, so the
    /// ratio is rollers.count / starts.
    #[schemars(range(min = *limits::STARTS.start()))]
    pub starts: u32,
    /// Outer diameter of the ribs beside the groove [mm]. 0 = automatic: the wider the rollers stand, the larger it is, so
    /// that the cam turns easily; also large enough for the bore, the hubs and the shafts of the cam.
    #[schemars(range(min = 0))]
    pub outer_diameter: f64,
    /// Length of the grooved part along the axis [mm]. 0 = automatic: about 4 rollers are in the groove, unless the disc
    /// turns by more than 60 degrees meanwhile. The rollers leave the axis of the cam towards its ends, where the ribs
    /// become thinner and the pressure angle larger.
    #[schemars(range(min = 0))]
    pub length: f64,
    /// How deep the rollers reach into the groove [mm], at most their width. 0 = automatic (0.8 x their width).
    /// The height of the cam above the disc follows from it.
    #[schemars(range(min = 0))]
    pub engagement: f64,
    /// Free space between the ends of the rollers and the bottom of the groove [mm]. 0 = automatic (1/24 of the roller
    /// diameter).
    #[schemars(range(min = 0))]
    pub clearance: f64,
    pub bore: Bore,
    /// Hub at the left end of the grooved part (extends towards +Y in the assembly).
    pub hub_left: Hub,
    /// Hub at the right end of the grooved part (-Y).
    pub hub_right: Hub,
    /// Shaft in one piece with the cam on its left side: any number of sections with their own diameter and length, from
    /// the grooved part (or its left hub) outwards. Empty = no shaft.
    pub shaft_left: Vec<ShaftStep>,
    /// The same on the right side.
    pub shaft_right: Vec<ShaftStep>,
    pub set_screw: SetScrew,
}

impl Default for CamPart {
    fn default() -> Self {
        CamPart {
            starts: 1,
            outer_diameter: 0.0,
            length: 0.0,
            engagement: 0.0,
            clearance: 0.0,
            bore: Bore::default(),
            hub_left: Hub::default(),
            hub_right: Hub::default(),
            shaft_left: Vec::new(),
            shaft_right: Vec::new(),
            set_screw: SetScrew::default(),
        }
    }
}

impl CamPart {
    /// The same part as a gear, whose teeth are the ribs.
    pub fn as_gear(&self) -> GearPart {
        GearPart {
            teeth: self.starts,
            profile_shift: 0.0,
            face_width: self.length,
            chamfer: Chamfer::default(),
            bore: self.bore.clone(),
            hub_left: self.hub_left.clone(),
            hub_right: self.hub_right.clone(),
            shaft_left: self.shaft_left.clone(),
            shaft_right: self.shaft_right.clone(),
            set_screw: self.set_screw.clone(),
            spokes: Spokes::default(),
        }
    }

    /// Takes over bore, hubs, shafts and set screws of a gear.
    pub fn take_body(&mut self, g: GearPart) {
        self.bore = g.bore;
        (self.hub_left, self.hub_right) = (g.hub_left, g.hub_right);
        (self.shaft_left, self.shaft_right) = (g.shaft_left, g.shaft_right);
        self.set_screw = g.set_screw;
    }
}

/// Through holes on a circle, to screw a part to another one.
#[derive(Clone, Debug, Serialize, Deserialize, JsonSchema, PartialEq)]
#[serde(default, deny_unknown_fields)]
pub struct BoltCircle {
    pub enabled: bool,
    /// Number of holes.
    #[schemars(range(min = *limits::BOLTS.start(), max = *limits::BOLTS.end()))]
    pub count: u32,
    /// Diameter of the holes [mm] (e.g. 6.6 for M6 screws).
    pub diameter: f64,
    /// Diameter of the circle through the centers of the holes [mm]. 0 = automatic (in the middle of the free space, for a
    /// disc halfway between what is in its middle and the holes for the rollers).
    #[schemars(range(min = 0))]
    pub circle_diameter: f64,
}

impl Default for BoltCircle {
    fn default() -> Self {
        BoltCircle { enabled: false, count: 6, diameter: 6.6, circle_diameter: 0.0 }
    }
}

/// Options of the disc that carries the rollers of a roller cam.
#[derive(Clone, Debug, Serialize, Deserialize, JsonSchema, PartialEq)]
#[serde(default, deny_unknown_fields)]
pub struct DiscPart {
    /// Diameter [mm]. 0 = automatic (a quarter of the roller diameter beyond the rollers).
    #[schemars(range(min = 0))]
    pub outer_diameter: f64,
    /// Thickness [mm].
    #[schemars(range(min = *limits::FACE_WIDTH.start()))]
    pub thickness: f64,
    /// Holes between the middle of the disc and the rollers.
    pub bolts: BoltCircle,
    pub bore: Bore,
    /// Hub on the left side, away from the rollers (extends towards -Z).
    pub hub_left: Hub,
    /// Hub on the right side, between the rollers (+Z).
    pub hub_right: Hub,
    /// Shaft in one piece with the disc on its left side: any number of sections with their own diameter and length, from
    /// the disc (or its left hub) outwards. Empty = no shaft.
    pub shaft_left: Vec<ShaftStep>,
    /// The same on the right side.
    pub shaft_right: Vec<ShaftStep>,
    pub set_screw: SetScrew,
}

impl Default for DiscPart {
    fn default() -> Self {
        DiscPart {
            outer_diameter: 0.0,
            thickness: 12.0,
            bolts: BoltCircle::default(),
            bore: Bore::default(),
            hub_left: Hub::default(),
            hub_right: Hub::default(),
            shaft_left: Vec::new(),
            shaft_right: Vec::new(),
            set_screw: SetScrew::default(),
        }
    }
}

impl DiscPart {
    /// The body of the disc as that of a gear.
    pub fn as_gear(&self) -> GearPart {
        GearPart {
            face_width: self.thickness,
            bore: self.bore.clone(),
            hub_left: self.hub_left.clone(),
            hub_right: self.hub_right.clone(),
            shaft_left: self.shaft_left.clone(),
            shaft_right: self.shaft_right.clone(),
            set_screw: self.set_screw.clone(),
            ..Default::default()
        }
    }

    /// Takes over bore, hubs, shafts and set screws of a gear.
    pub fn take_body(&mut self, g: GearPart) {
        self.bore = g.bore;
        (self.hub_left, self.hub_right) = (g.hub_left, g.hub_right);
        (self.shaft_left, self.shaft_right) = (g.shaft_left, g.shaft_right);
        self.set_screw = g.set_screw;
    }
}

/// The rollers of a roller cam: roller bearings or cam followers, each on a stud through the disc.
#[derive(Clone, Debug, Serialize, Deserialize, JsonSchema, PartialEq)]
#[serde(default, deny_unknown_fields)]
pub struct Rollers {
    /// Also make the rollers (one solid each, with its stud). Without them the disc only gets the holes for the studs,
    /// for example because cam followers are bought.
    pub enabled: bool,
    /// Number of rollers on the disc, without an upper limit.
    #[schemars(range(min = *limits::ROLLERS.start()))]
    pub count: u32,
    /// Diameter of the circle through the axes of the rollers [mm].
    pub circle_diameter: f64,
    /// Outer diameter of a roller [mm].
    #[schemars(range(min = *limits::ROLLER_DIAMETER.start()))]
    pub diameter: f64,
    /// Width of a roller, along its axis [mm].
    pub width: f64,
    /// Distance between the disc and the rollers [mm]. 0 = automatic (1/12 of the roller diameter).
    #[schemars(range(min = 0))]
    pub gap: f64,
    /// Diameter of the studs and of their holes through the disc [mm]. 0 = automatic (a third of the roller diameter).
    #[schemars(range(min = 0))]
    pub stud_diameter: f64,
    /// Size of the 45 degree chamfers at both edges of a roller [mm]. 0 = none.
    #[schemars(range(min = 0))]
    pub chamfer: f64,
}

impl Default for Rollers {
    fn default() -> Self {
        Rollers {
            enabled: true,
            count: 24,
            circle_diameter: 140.0,
            diameter: 12.0,
            width: 8.0,
            gap: 0.0,
            stud_diameter: 0.0,
            chamfer: 0.5,
        }
    }
}

/// Shape of the teeth of a strain wave gear.
#[derive(Clone, Copy, Debug, Serialize, Deserialize, JsonSchema, PartialEq, Eq, Default)]
#[serde(rename_all = "snake_case")]
pub enum WaveForm {
    /// S-shaped flanks: half of the way of a tooth, at half its size (Ishikawa). They stay in contact from the deepest
    /// position until a tooth leaves its space, so about 30 % of all teeth carry the load at the same time.
    #[default]
    S,
    /// The flexspline has involute teeth, which can be cut with usual hobs. Fewer teeth touch at the same time.
    Involute,
}

/// Teeth of a strain wave gear. Lengths are in modules.
#[derive(Clone, Debug, Serialize, Deserialize, JsonSchema, PartialEq)]
#[serde(default, deny_unknown_fields)]
pub struct WaveProfile {
    pub form: WaveForm,
    /// Height of the teeth above the pitch circle, the same for both gears. Default 0.7. The higher they are, the more of
    /// them touch, but at the short axis the tips have to pass each other: 2 x addendum has to stay below 1 + deflection.
    #[schemars(range(min = *limits::WAVE_ADDENDUM.start(), max = *limits::WAVE_ADDENDUM.end()))]
    pub addendum: f64,
    /// Space between the tips of the teeth and the roots of the other gear. Default 0.2.
    #[schemars(range(min = *limits::WAVE_CLEARANCE.start(), max = *limits::WAVE_CLEARANCE.end()))]
    pub clearance: f64,
    /// How far the wave generator pushes the flexspline outwards at its long axis. 1 (default) = as much as the pitch
    /// circles differ, which suits the teeth best.
    #[schemars(range(min = *limits::DEFLECTION.start(), max = *limits::DEFLECTION.end()))]
    pub deflection: f64,
    /// Radius of the root fillets of the flexspline. Default 0.3.
    #[schemars(range(min = *limits::ROOT_FILLET.start(), max = *limits::ROOT_FILLET.end()))]
    pub root_fillet: f64,
}

impl Default for WaveProfile {
    fn default() -> Self {
        WaveProfile { form: WaveForm::S, addendum: 0.7, clearance: 0.2, deflection: 1.0, root_fillet: 0.3 }
    }
}

/// Bottom of a flexspline, through which its motion goes out.
#[derive(Clone, Copy, Debug, Serialize, Deserialize, JsonSchema, PartialEq, Eq, Default)]
#[serde(rename_all = "snake_case")]
pub enum FlexBottom {
    /// A cup, the usual form: a thin bottom that is thicker in the middle, where the output is screwed on.
    #[default]
    Cup,
    /// A silk hat: the wall turns outwards into a thin collar with a thick rim. The middle stays free for a hollow shaft.
    Hat,
    /// A tube that is open at both ends.
    None,
}

/// Options of the flexspline of a strain wave gear: a thin cup with outer teeth at its open end. All diameters are those
/// of its round shape, as long as no wave generator is in it.
#[derive(Clone, Debug, Serialize, Deserialize, JsonSchema, PartialEq)]
#[serde(default, deny_unknown_fields)]
pub struct Flexspline {
    /// Number of teeth, also an odd one. The circular spline has 2 more. Ratio with a fixed circular spline = teeth / 2.
    #[schemars(range(min = *limits::FLEX_TEETH.start(), max = *limits::FLEX_TEETH.end()))]
    pub teeth: u32,
    /// Diameter of the hole [mm], in which the flexible bearing or the two ordinary ones lie. 0 = automatic (leaves a rim of
    /// 1/80 of the pitch diameter below the teeth).
    #[schemars(range(min = 0))]
    pub inner_diameter: f64,
    /// Thickness of the wall behind the teeth [mm], less than that of the rim below the teeth. 0 = automatic (65 % of the
    /// rim).
    #[schemars(range(min = 0))]
    pub wall_thickness: f64,
    /// Length from the open end to the outer face of the bottom [mm]. 0 = automatic (0.8 x the pitch diameter, or more if the
    /// parts inside need it). The shorter it is, the more the wall is strained.
    #[schemars(range(min = 0))]
    pub length: f64,
    pub bottom: FlexBottom,
    /// Thickness of the thin part of the bottom [mm]. 0 = automatic (that of the rim below the teeth).
    #[schemars(range(min = 0))]
    pub bottom_thickness: f64,
    /// Radius of the fillet between the wall and the bottom, on its hollow side [mm]. 0 = automatic (3 % of the pitch
    /// diameter).
    #[schemars(range(min = 0))]
    pub fillet: f64,
    /// Outer diameter of the thick part of the bottom [mm]: of the middle of a cup or of the rim of a hat. 0 = automatic.
    #[schemars(range(min = 0))]
    pub flange_diameter: f64,
    /// Thickness of the thick part of the bottom [mm]. 0 = automatic. The same as bottom_thickness = a flat bottom.
    #[schemars(range(min = 0))]
    pub flange_thickness: f64,
    /// Only for a hat: width of the thick rim, from its inner to its outer edge [mm]. 0 = automatic.
    #[schemars(range(min = 0))]
    pub flange_width: f64,
    /// Holes through the thick part of the bottom. With a shoulder they go through it if there is room for them, otherwise
    /// they lie around it.
    pub bolts: BoltCircle,
    /// Not for a tube: shoulder for a ball bearing on the outer face of the bottom.
    pub shoulder: Shoulder,
    /// Only for a cup: hole through the middle of the bottom, the shoulder and the shaft.
    pub bore: Bore,
    /// Only for a cup: output shaft in one piece with the bottom, on its outer side (+Z), beyond the shoulder if there is
    /// one. Any number of sections with their own diameter and length, from the bottom outwards. Empty = no shaft.
    pub shaft: Vec<ShaftStep>,
}

impl Default for Flexspline {
    fn default() -> Self {
        Flexspline {
            teeth: 100,
            inner_diameter: 0.0,
            wall_thickness: 0.0,
            length: 0.0,
            bottom: FlexBottom::Cup,
            bottom_thickness: 0.0,
            fillet: 0.0,
            flange_diameter: 0.0,
            flange_thickness: 0.0,
            flange_width: 0.0,
            bolts: BoltCircle::default(),
            shoulder: Shoulder::default(),
            bore: Bore::default(),
            shaft: Vec::new(),
        }
    }
}

/// Shoulder ("hub") on the outer face of the bottom of a flexspline, its output side (+Z), on which the inner race of a ball
/// bearing sits. On a cup it is a cylinder in the middle, on a hat a ring on the brim.
#[derive(Clone, Debug, Default, Serialize, Deserialize, JsonSchema, PartialEq)]
#[serde(default, deny_unknown_fields)]
pub struct Shoulder {
    pub enabled: bool,
    /// Outer diameter [mm] = hole of the bearing. 0 = automatic (the largest standard bearing that suits the thick part of
    /// the bottom).
    #[schemars(range(min = 0))]
    pub diameter: f64,
    /// Length without the raised ring [mm]. 0 = automatic (width of the standard bearing with this hole).
    #[schemars(range(min = 0))]
    pub length: f64,
    /// Raised ring between the bottom and the shoulder.
    pub spacer: Spacer,
}

/// Options of the circular spline of a strain wave gear, the rigid ring with inner teeth.
#[derive(Clone, Debug, Default, Serialize, Deserialize, JsonSchema, PartialEq)]
#[serde(default, deny_unknown_fields)]
pub struct CircularSpline {
    /// Width along the axis [mm]. 0 = automatic (face_width of the flexspline teeth).
    #[schemars(range(min = 0))]
    pub width: f64,
    /// Outer diameter [mm]. 0 = automatic (1.4 x the pitch diameter of the flexspline, or more if the bolt holes need it).
    #[schemars(range(min = 0))]
    pub outer_diameter: f64,
    /// Holes between the teeth and the outer edge.
    pub bolts: BoltCircle,
}

/// Options of the wave generator of a strain wave gear, an elliptical cam on the input shaft.
#[derive(Clone, Debug, Default, Serialize, Deserialize, JsonSchema, PartialEq)]
#[serde(default, deny_unknown_fields)]
pub struct WaveGenerator {
    /// Thickness of the elliptical part [mm]. 0 = automatic (the width of the bearing, without one the face_width).
    #[schemars(range(min = 0))]
    pub width: f64,
    pub bore: Bore,
    /// Hub on the left side, that of the open end of the flexspline (extends towards -Z).
    pub hub_left: Hub,
    /// Hub on the right side, inside the flexspline (+Z).
    pub hub_right: Hub,
    /// Shaft in one piece with the generator on its left side: any number of sections with their own diameter and length,
    /// from the elliptical part (or its left hub) outwards. Empty = no shaft.
    pub shaft_left: Vec<ShaftStep>,
    /// The same on the right side.
    pub shaft_right: Vec<ShaftStep>,
    pub set_screw: SetScrew,
}

impl WaveGenerator {
    /// The body of the generator as that of a gear.
    pub fn as_gear(&self) -> GearPart {
        GearPart {
            face_width: self.width,
            bore: self.bore.clone(),
            hub_left: self.hub_left.clone(),
            hub_right: self.hub_right.clone(),
            shaft_left: self.shaft_left.clone(),
            shaft_right: self.shaft_right.clone(),
            set_screw: self.set_screw.clone(),
            ..Default::default()
        }
    }

    /// Takes over bore, hubs, shafts and set screws of a gear.
    pub fn take_body(&mut self, g: GearPart) {
        self.bore = g.bore;
        (self.hub_left, self.hub_right) = (g.hub_left, g.hub_right);
        (self.shaft_left, self.shaft_right) = (g.shaft_left, g.shaft_right);
        self.set_screw = g.set_screw;
    }
}

/// What lies between the wave generator and the flexspline.
#[derive(Clone, Copy, Debug, Serialize, Deserialize, JsonSchema, PartialEq, Eq, Default)]
#[serde(rename_all = "snake_case")]
pub enum FlexBearingMode {
    /// A flexible ball bearing, whose races and balls are made as well (without a cage).
    #[default]
    Make,
    /// Only the space for a bearing that is bought.
    Reserve,
    /// Nothing: the wave generator slides in the flexspline.
    None,
}

/// Options of the flexible ball bearing of a strain wave gear: thin races that the wave generator bends.
#[derive(Clone, Debug, Default, Serialize, Deserialize, JsonSchema, PartialEq)]
#[serde(default, deny_unknown_fields)]
pub struct FlexBearing {
    pub mode: FlexBearingMode,
    /// Diameter of its hole in the round shape [mm]; the wave generator has the same circumference. 0 = automatic. The outer
    /// diameter is flexspline.inner_diameter.
    #[schemars(range(min = 0))]
    pub inner_diameter: f64,
    /// Width [mm]. 0 = automatic (1.6 x the diameter of the balls).
    #[schemars(range(min = 0))]
    pub width: f64,
    /// Diameter of the balls [mm]. 0 = automatic (2/3 of the space between the holes of the bearing and of the flexspline).
    #[schemars(range(min = 0))]
    pub ball_diameter: f64,
    /// Number of balls. 0 = automatic (they fill three quarters of the circle).
    pub ball_count: u32,
}

/// Outline of the arm of a simple strain wave gear.
#[derive(Clone, Copy, Debug, Serialize, Deserialize, JsonSchema, PartialEq, Eq, Default)]
#[serde(rename_all = "snake_case")]
pub enum ArmShape {
    /// A straight bar with round ends.
    #[default]
    Bar,
    /// A round disc.
    Disc,
}

/// Raised ring next to a ball bearing, so that only its inner race touches the part it sits on: on the arm around both pins
/// or holes, on a flexspline around its shoulder.
#[derive(Clone, Debug, Serialize, Deserialize, JsonSchema, PartialEq)]
#[serde(default, deny_unknown_fields)]
pub struct Spacer {
    pub enabled: bool,
    /// Outer diameter [mm], between the hole and the middle of the bearing. 0 = automatic (a quarter of the way from the hole
    /// of the bearing to its outside).
    #[schemars(range(min = 0))]
    pub diameter: f64,
    /// Height [mm]. 0 = automatic (a tenth of the width of the bearing).
    #[schemars(range(min = 0))]
    pub height: f64,
}

impl Default for Spacer {
    fn default() -> Self {
        Spacer { enabled: true, diameter: 0.0, height: 0.0 }
    }
}

/// Arm on the input shaft of a simple strain wave gear: a plate across the open end of the flexspline, on whose right side
/// (+Z) the two bearings sit. It turns as the wave generator does.
#[derive(Clone, Debug, Default, Serialize, Deserialize, JsonSchema, PartialEq)]
#[serde(default, deny_unknown_fields)]
pub struct WaveArm {
    pub shape: ArmShape,
    /// Length of the bar from end to end, or the diameter of the disc [mm]. 0 = automatic: the round ends of the bar lie around
    /// the bearings' axes, the disc just fits into the flexspline.
    #[schemars(range(min = 0))]
    pub length: f64,
    /// Only for a bar: its width [mm]. 0 = automatic (0.7 x the outer diameter of the bearings).
    #[schemars(range(min = 0))]
    pub width: f64,
    /// Thickness of the plate [mm]. 0 = automatic (0.6 x the width of the bearings).
    #[schemars(range(min = 0))]
    pub thickness: f64,
    /// pin: pins in one piece with the plate, on which the bearings sit. hole: through holes for separate screws or pins.
    pub seat: Seat,
    /// Diameter of the pins or holes [mm]. 0 = automatic (that of the holes of the bearings).
    #[schemars(range(min = 0))]
    pub seat_diameter: f64,
    /// Length of the pins from the side on which the bearings lie [mm]. 0 = automatic (the width of the bearings).
    #[schemars(range(min = 0))]
    pub pin_length: f64,
    pub spacer: Spacer,
    pub bore: Bore,
    /// Hub on the left side, outside the flexspline (extends towards -Z).
    pub hub_left: Hub,
    /// Hub on the right side, between the bearings (+Z).
    pub hub_right: Hub,
    /// Shaft in one piece with the arm on its left side: any number of sections with their own diameter and length, from the
    /// plate (or its left hub) outwards. Empty = no shaft.
    pub shaft_left: Vec<ShaftStep>,
    /// The same on the right side.
    pub shaft_right: Vec<ShaftStep>,
    pub set_screw: SetScrew,
}

impl WaveArm {
    /// The body of the arm as that of a gear.
    pub fn as_gear(&self) -> GearPart {
        GearPart {
            face_width: self.thickness,
            bore: self.bore.clone(),
            hub_left: self.hub_left.clone(),
            hub_right: self.hub_right.clone(),
            shaft_left: self.shaft_left.clone(),
            shaft_right: self.shaft_right.clone(),
            set_screw: self.set_screw.clone(),
            ..Default::default()
        }
    }

    /// Takes over bore, hubs, shafts and set screws of a gear.
    pub fn take_body(&mut self, g: GearPart) {
        self.bore = g.bore;
        (self.hub_left, self.hub_right) = (g.hub_left, g.hub_right);
        (self.shaft_left, self.shaft_right) = (g.shaft_left, g.shaft_right);
        self.set_screw = g.set_screw;
    }
}

/// The two ordinary ball bearings of a simple strain wave gear, both of the same size. Of the dimensions that are 0, those of
/// a standard bearing are chosen that fits (608, 6000 ...), or usual proportions if there is none.
#[derive(Clone, Debug, Serialize, Deserialize, JsonSchema, PartialEq)]
#[serde(default, deny_unknown_fields)]
pub struct ArmBearings {
    /// Also make the bearings, simplified and without a cage. false = only the space for them. They are bought anyway.
    pub enabled: bool,
    /// Diameter of the hole d [mm]. 0 = automatic.
    #[schemars(range(min = 0))]
    pub inner_diameter: f64,
    /// Outer diameter D [mm]. 0 = automatic (at most 0.4 x the inner diameter of the flexspline).
    #[schemars(range(min = 0))]
    pub outer_diameter: f64,
    /// Width B [mm]. 0 = automatic.
    #[schemars(range(min = 0))]
    pub width: f64,
}

impl Default for ArmBearings {
    fn default() -> Self {
        ArmBearings { enabled: true, inner_diameter: 0.0, outer_diameter: 0.0, width: 0.0 }
    }
}

/// Ready-made example specs (also used as GUI presets).
pub fn example(kind: AssemblyKind) -> GearSpec {
    let mut common = Common::default();
    match kind {
        AssemblyKind::Worm => common.face_width = 16.0,
        AssemblyKind::Bevel => common.face_width = 12.0,
        AssemblyKind::StrainWave => (common.module, common.face_width) = (0.5, 8.0),
        AssemblyKind::StrainWaveLite => common.module = 1.0,
        _ => {}
    }
    let bore = |d: f64| Bore { enabled: true, size: d, ..Default::default() };
    let shoulder = || Shoulder { enabled: true, ..Default::default() };
    // the numbers of the center distance mode describe the same gears as the teeth
    let sizing = |center_distance: f64, ratio: f64| Sizing { center_distance, ratio, ..Default::default() };
    let assembly = match kind {
        AssemblyKind::Single => Assembly::Single {
            gear: GearPart {
                teeth: 24,
                bore: bore(8.0),
                hub_left: Hub { enabled: true, diameter: 22.0, length: 8.0 },
                set_screw: SetScrew { enabled: true, diameter: 3.0, ..Default::default() },
                ..Default::default()
            },
        },
        AssemblyKind::Pair => Assembly::Pair {
            sizing: sizing(45.0, 2.0),
            pinion: GearPart {
                teeth: 15,
                bore: bore(6.0),
                hub_left: Hub { enabled: true, diameter: 16.0, length: 6.0 },
                ..Default::default()
            },
            gear: GearPart { teeth: 30, bore: bore(8.0), ..Default::default() },
        },
        AssemblyKind::Internal => Assembly::Internal {
            sizing: sizing(24.0, 2.5),
            pinion: GearPart { teeth: 16, bore: bore(6.0), ..Default::default() },
            ring: RingPart { teeth: 40, ..Default::default() },
        },
        AssemblyKind::Planetary => Assembly::Planetary {
            sizing: sizing(30.0, 4.0),
            sun: GearPart { teeth: 15, bore: bore(6.0), ..Default::default() },
            planet: GearPart { teeth: 15, bore: bore(5.0), ..Default::default() },
            planet_count: 3,
            ring: RingPart { teeth: 45, ..Default::default() },
            // ready to be switched on
            carrier: Carrier {
                shaft: vec![ShaftStep { diameter: 16.0, length: 6.0 }, ShaftStep { diameter: 10.0, length: 14.0 }],
                ..Default::default()
            },
        },
        AssemblyKind::RackPinion => Assembly::RackPinion {
            sizing: sizing(20.0, 0.0),
            pinion: GearPart {
                teeth: 20,
                bore: bore(8.0),
                hub_left: Hub { enabled: true, diameter: 22.0, length: 8.0 },
                ..Default::default()
            },
            rack: RackPart { teeth: 16, ..Default::default() },
        },
        AssemblyKind::Worm => {
            let shaft = vec![ShaftStep { diameter: 12.0, length: 5.0 }, ShaftStep { diameter: 8.0, length: 14.0 }];
            Assembly::Worm {
                sizing: sizing(40.0, 30.0),
                worm: WormPart { shaft_left: shaft.clone(), shaft_right: shaft, ..Default::default() },
                wheel: WheelPart {
                    bore: bore(10.0),
                    hub_left: Hub { enabled: true, diameter: 24.0, length: 8.0 },
                    ..Default::default()
                },
            }
        }
        AssemblyKind::Bevel => {
            let hub = |diameter: f64, length: f64| Hub { enabled: true, diameter, length };
            Assembly::Bevel {
                shaft_angle: 90.0,
                profile_shift: 0.0,
                pinion: BevelPart { bore: bore(8.0), hub_left: hub(22.0, 8.0), ..Default::default() },
                gear: BevelPart { teeth: 40, bore: bore(12.0), hub_left: hub(30.0, 10.0), ..Default::default() },
            }
        }
        AssemblyKind::RollerCam => {
            let shaft = vec![ShaftStep { diameter: 30.0, length: 6.0 }, ShaftStep { diameter: 20.0, length: 24.0 }];
            Assembly::RollerCam {
                center_distance: 0.0,
                cam: CamPart { shaft_left: shaft.clone(), shaft_right: shaft, ..Default::default() },
                disc: DiscPart {
                    bolts: BoltCircle { enabled: true, count: 12, ..Default::default() },
                    bore: bore(20.0),
                    ..Default::default()
                },
                rollers: Rollers::default(),
            }
        }
        AssemblyKind::StrainWave => {
            let bolts = |count: u32| BoltCircle { enabled: true, count, diameter: 3.4, ..Default::default() };
            Assembly::StrainWave {
                profile: WaveProfile::default(),
                flexspline: Flexspline { bolts: bolts(6), shoulder: shoulder(), bore: bore(12.0), ..Default::default() },
                circular_spline: CircularSpline { bolts: bolts(8), ..Default::default() },
                generator: WaveGenerator {
                    bore: bore(8.0),
                    hub_left: Hub { enabled: true, diameter: 18.0, length: 7.0 },
                    set_screw: SetScrew { enabled: true, diameter: 3.0, ..Default::default() },
                    ..Default::default()
                },
                bearing: FlexBearing::default(),
            }
        }
        AssemblyKind::StrainWaveLite => {
            let bolts = |count: u32| BoltCircle { enabled: true, count, diameter: 3.4, ..Default::default() };
            Assembly::StrainWaveLite {
                profile: WaveProfile::default(),
                flexspline: Flexspline { teeth: 60, bolts: bolts(6), shoulder: shoulder(), bore: bore(12.0), ..Default::default() },
                circular_spline: CircularSpline { bolts: bolts(8), ..Default::default() },
                arm: WaveArm {
                    bore: bore(5.0),
                    hub_left: Hub { enabled: true, diameter: 14.0, length: 8.0 },
                    set_screw: SetScrew { enabled: true, diameter: 3.0, ..Default::default() },
                    ..Default::default()
                },
                bearings: ArmBearings::default(),
            }
        }
    };
    GearSpec { common, assembly }
}
