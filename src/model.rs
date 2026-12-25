//! Whole-model building (all parts of an assembly), export and JSON report.

use crate::brep::Solid;
use crate::build::{self, build_part};
use crate::calc::{self, Features, GearGeom, Kind, MeshInfo, Messages, PartPlan, Plan};
use crate::carrier::CarrierPlan;
use crate::cost::Cost;
use crate::geom::Placement;
use crate::oval::Oval;
use crate::mesh::{mesh_solid, write_stl, SolidMesh};
use crate::params::*;
use crate::turned::HoleCircle;
use crate::roller_cam::{Cam, Disc, RollerSet};
use crate::spokes::SpokePlan;
use crate::step::{write_assembly, write_part, Component};
use crate::strain_wave::{fit_of, standard_name, unbent, Arm, Bearing, BearingPart, CircularTeeth, Cup, FlexTeeth};
use serde::Serialize;
use std::borrow::Cow;
use std::f64::consts::PI;
use std::fs::File;
use std::io::{self, BufWriter, Write};
use std::path::{Path, PathBuf};
use std::sync::Arc;

/// A checked design, whose solids are not built yet.
#[derive(Clone)]
pub struct Draft {
    pub spec: GearSpec,
    pub plan: Plan,
    pub msg: Messages,
    /// Chord tolerance of the mesh [mm].
    pub tolerance: f64,
    pub cost: Cost,
}

/// Something with its solid in local coordinates (axis = Z, centered at the origin). `Plan` is a
/// [`PartPlan`], a [`CarrierPlan`], a [`RollerSet`] or a [`BearingPart`].
pub struct Part<Plan = PartPlan> {
    pub plan: Plan,
    pub solid: Arc<Solid>,
    pub mesh: Arc<SolidMesh>,
}

pub struct Model {
    pub spec: GearSpec,
    pub plan: Plan,
    /// All gears and racks. Identical planets share their solid and their mesh.
    pub parts: Vec<Part>,
    pub carrier: Option<Part<CarrierPlan>>,
    /// All rollers of a roller cam share this one.
    pub rollers: Option<Part<RollerSet>>,
    /// Both races of the bearing of a strain wave gear and one of its balls, or nothing.
    pub bearing: Vec<Part<BearingPart>>,
    pub msg: Messages,
    pub tolerance: f64,
}

/// A gear, a rack, the carrier, a roller or a part of a bearing, for files and pictures.
pub struct Piece<'a> {
    pub name: Cow<'a, str>,
    pub place: Placement,
    pub solid: &'a Arc<Solid>,
    pub mesh: &'a Arc<SolidMesh>,
}

/// Name of a part without the number that equal ones have.
fn without_number(name: &str) -> &str {
    match name.rsplit_once('_') {
        Some((name, number)) if number.bytes().all(|b| b.is_ascii_digit()) => name,
        _ => name,
    }
}

fn meshed(mut solid: Solid, name: &str) -> Result<(Arc<Solid>, Arc<SolidMesh>), String> {
    let mesh = mesh_solid(&mut solid).map_err(|e| format!("{name}: 網格化失敗 (meshing failed): {e}"))?;
    Ok((Arc::new(solid), Arc::new(mesh)))
}

/// Chord tolerance of the mesh [mm]: the given one within sensible limits, or one that fits the module.
pub fn mesh_tolerance(spec: &GearSpec, given: Option<f64>) -> Result<f64, String> {
    let module = spec.scale();
    let tol = given.unwrap_or_else(|| (0.01 * module).clamp(0.0005, 0.05f64.max(0.001 * module)));
    if !(tol > 0.0) {
        return Err("網格精度必須大於 0 (tolerance must be > 0)".into());
    }
    Ok(tol.clamp(*limits::TOLERANCE.start(), limits::TOLERANCE.end().max(0.01 * module)))
}

impl Draft {
    pub fn new(spec: &GearSpec, tolerance: Option<f64>) -> Result<Draft, String> {
        Draft::of(spec, calc::plan(spec)?, tolerance)
    }

    /// `plan`: the plan of this spec.
    pub fn of(spec: &GearSpec, plan: Plan, tolerance: Option<f64>) -> Result<Draft, String> {
        let tolerance = mesh_tolerance(spec, tolerance)?;
        let mut msg = plan.msg.clone();
        build::check(&plan, &mut msg)?;
        let cost = Cost::of(&plan, tolerance)?;
        Ok(Draft { spec: spec.clone(), plan, msg, tolerance, cost })
    }

    pub fn build(self) -> Result<Model, String> {
        self.cost.check()?;
        let Draft { spec, plan, msg, tolerance, .. } = self;
        let mut parts: Vec<Part> = Vec::new();
        for pp in &plan.parts {
            let (solid, mesh) = match parts.iter().find(|p| p.plan.is_like(pp)) {
                Some(p) => (p.solid.clone(), p.mesh.clone()),
                None => meshed(build_part(pp, tolerance)?, &pp.role)?,
            };
            parts.push(Part { plan: pp.clone(), solid, mesh });
        }
        let carrier = match plan.carrier() {
            Some(c) => {
                let (solid, mesh) = meshed(c.build(tolerance)?, "行星架")?;
                Some(Part { plan: c.clone(), solid, mesh })
            }
            None => None,
        };
        let rollers = match plan.rollers() {
            Some(r) => {
                let (solid, mesh) = meshed(r.build(tolerance)?, "滾子")?;
                Some(Part { plan: r.clone(), solid, mesh })
            }
            None => None,
        };
        let mut bearing = Vec::new();
        if let Some(b) = plan.bearing() {
            let fit = fit_of(&plan.parts[0].gear);
            for part in BearingPart::ALL {
                let (solid, mesh) = meshed(b.build(part, false, fit, tolerance)?, part.role())?;
                bearing.push(Part { plan: part, solid, mesh });
            }
        }
        Ok(Model { spec, plan, parts, carrier, rollers, bearing, msg, tolerance })
    }

    /// Report without what only the solids would show.
    pub fn report(&self) -> Report {
        let mut report = Report::new(&self.spec, &self.plan, None, &self.msg, self.tolerance);
        report.notes.push(self.cost.check().err().unwrap_or_else(|| self.cost.describe()));
        report
    }
}

pub fn build_model(spec: &GearSpec, tolerance: Option<f64>) -> Result<Model, String> {
    Draft::new(spec, tolerance)?.build()
}

#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, serde::Deserialize, schemars::JsonSchema, clap::ValueEnum)]
#[serde(rename_all = "snake_case")]
pub enum Format {
    Step,
    Stl,
}

impl Format {
    pub fn ext(self) -> &'static str {
        match self {
            Format::Step => "step",
            Format::Stl => "stl",
        }
    }
    pub fn from_path(p: &Path) -> Option<Format> {
        match p.extension()?.to_str()?.to_ascii_lowercase().as_str() {
            "step" | "stp" => Some(Format::Step),
            "stl" => Some(Format::Stl),
            _ => None,
        }
    }
}

/// Writes a file and creates its folder if it is missing.
pub fn write_file(path: &Path, bytes: &[u8]) -> Result<(), String> {
    write_file_with(path, |out| out.write_all(bytes))
}

/// The same for contents that `write` produces piece by piece. A file that could not be finished,
/// for example because the disk is full, is removed.
fn write_file_with(path: &Path, write: impl FnOnce(&mut dyn Write) -> io::Result<()>) -> Result<(), String> {
    let error = |p: &Path, e: io::Error| format!("{}: {e}", p.display());
    if let Some(dir) = path.parent().filter(|d| !d.as_os_str().is_empty()) {
        std::fs::create_dir_all(dir).map_err(|e| error(dir, e))?;
    }
    let mut out = BufWriter::with_capacity(1 << 20, File::create(path).map_err(|e| error(path, e))?);
    let written = write(&mut out).and_then(|_| out.flush());
    // close the file before it is removed; what is left in the buffer after a failure is lost anyway
    drop(out.into_parts());
    written.map_err(|e| {
        let _ = std::fs::remove_file(path);
        error(path, e)
    })
}

/// Writes a file with a single part at the origin.
fn write_one(path: &Path, format: Format, solid: &Solid, mesh: &SolidMesh, name: &str) -> Result<(), String> {
    write_file_with(path, |out| match format {
        Format::Step => write_part(out, solid, name),
        Format::Stl => write_stl(out, &[(mesh, Placement::default())], name),
    })
}

impl Model {
    pub fn pieces(&self) -> Vec<Piece<'_>> {
        fn piece<'a, P>(p: &'a Part<P>, name: impl Into<Cow<'a, str>>, place: Placement) -> Piece<'a> {
            Piece { name: name.into(), place, solid: &p.solid, mesh: &p.mesh }
        }
        let gears = self.parts.iter().map(|p| piece(p, &p.plan.name, p.plan.place));
        let carrier = self.carrier.iter().map(|p| piece(p, "carrier", p.plan.place));
        let rollers = self.rollers.iter().flat_map(|p| {
            (0..p.plan.studs.count).map(move |k| piece(p, format!("roller_{}", k + 1), p.plan.place(k)))
        });
        let bearing = self.plan.bearing().into_iter().flat_map(|b| self.bearing.iter().map(move |p| (b, p))).flat_map(|(b, p)| {
            let (part, n) = (p.plan, b.count_of(p.plan));
            let name = move |k: u32| if n > 1 { format!("{}_{}", part.name(), k + 1) } else { part.name().into() };
            (0..n).map(move |k| piece(p, name(k), b.place(part, k)))
        });
        gears.chain(carrier).chain(rollers).chain(bearing).collect()
    }

    /// Solid and mesh of a part as it is made. Those of a strain wave gear are round before the wave
    /// generator bends them.
    pub fn as_made(&self, name: &str) -> Result<Option<(Arc<Solid>, Arc<SolidMesh>)>, String> {
        if let Some((part, round)) = self.parts.iter().find(|p| p.plan.name == name).and_then(|p| Some((p, unbent(&p.plan)?))) {
            return meshed(build_part(&round, self.tolerance)?, &part.plan.role).map(Some);
        }
        let race = self.bearing.iter().find(|p| p.plan != BearingPart::Ball && p.plan.name() == name);
        let flexible = self.plan.bearing().filter(|b| b.oval.is_some());
        let (Some(b), Some(race)) = (flexible, race) else { return Ok(None) };
        let fit = fit_of(&self.plan.parts[0].gear);
        meshed(b.build(race.plan, true, fit, self.tolerance)?, race.plan.role()).map(Some)
    }

    /// Export. Combined: one file with all parts in their assembly positions (STEP: an assembly).
    /// Separate: one file per distinct part (at the origin, and in the shape in which it is made), named
    /// `<stem>_<part>.<ext>`.
    pub fn export(&self, path: &Path, format: Format, separate: bool) -> Result<Vec<PathBuf>, String> {
        let stem = path.file_stem().and_then(|s| s.to_str()).unwrap_or("gear");
        let dir = path.parent().unwrap_or(Path::new(""));
        let pieces = self.pieces();
        // distinct parts with their occurrences; planets, rollers and balls are identical and count as one part
        let mut distinct: Vec<(&str, Vec<&Piece>)> = Vec::new();
        for p in &pieces {
            let name = without_number(&p.name);
            match distinct.iter_mut().find(|d| d.0 == name) {
                Some(d) => d.1.push(p),
                None => distinct.push((name, vec![p])),
            }
        }
        let mut files = Vec::new();
        if pieces.len() == 1 || separate {
            for (name, uses) in distinct {
                let made = self.as_made(name)?;
                let (solid, mesh) = made.as_ref().map_or((uses[0].solid, uses[0].mesh), |(s, m)| (s, m));
                let (path, name) = if pieces.len() == 1 {
                    (path.to_path_buf(), stem.to_string())
                } else {
                    let name = format!("{stem}_{name}");
                    (dir.join(format!("{name}.{}", format.ext())), name)
                };
                write_one(&path, format, solid, mesh, &name)?;
                files.push(path);
            }
        } else {
            write_file_with(path, |out| match format {
                Format::Step => {
                    let components: Vec<Component> = distinct
                        .iter()
                        .map(|(name, uses)| {
                            let places = uses.iter().map(|p| (&*p.name, p.place)).collect();
                            Component { name, solid: uses[0].solid, places }
                        })
                        .collect();
                    write_assembly(out, &components, stem)
                }
                Format::Stl => {
                    let meshes: Vec<_> = pieces.iter().map(|p| (&**p.mesh, p.place)).collect();
                    write_stl(out, &meshes, stem)
                }
            })?;
            files.push(path.to_path_buf());
        }
        Ok(files)
    }

    /// Export of nothing but the flexspline of a strain wave gear, at the origin and round, as it is made.
    pub fn export_round_flexspline(&self, path: &Path, format: Format) -> Result<Vec<PathBuf>, String> {
        if !self.spec.assembly.kind().has_flexspline() {
            return Err("只有諧波減速組件有柔輪可以單獨輸出 (only strain_wave and strain_wave_lite have a flexspline)".into());
        }
        let (solid, mesh) = self.as_made("flexspline")?.ok_or("找不到柔輪 (there is no flexspline)")?;
        let stem = path.file_stem().and_then(|s| s.to_str()).unwrap_or("flexspline");
        write_one(path, format, &solid, &mesh, stem)?;
        Ok(vec![path.to_path_buf()])
    }

    pub fn report(&self) -> Report {
        Report::new(&self.spec, &self.plan, Some(&self.pieces()), &self.msg, self.tolerance)
    }
}

/// What to know about a file in this format. STL stores positions with about seven digits, which
/// is too coarse for the teeth of a very large gear.
pub fn format_note(plan: &Plan, format: Format) -> Option<String> {
    let step = plan.extent() * f32::EPSILON as f64;
    (format == Format::Stl && step > 0.004 * plan.parts[0].gear.mn).then(|| {
        format!("STL 格式的座標只有單精度，在這個大小只能精確到約 {step:.1e} mm，齒形會變粗糙，請改用 STEP (STL is too coarse for a gear of this size, use STEP)")
    })
}

impl Report {
    /// `pieces`: the solids, if they were built. Without them nothing is known about volumes and faces.
    fn new(spec: &GearSpec, plan: &Plan, pieces: Option<&[Piece]>, msg: &Messages, mesh_tolerance: f64) -> Report {
        let mut notes = msg.notes.clone();
        // easily forgotten when a spec is written by hand
        if let (Some(sizing), Some(mesh)) = (spec.assembly.sizing(), plan.meshes.first()) {
            let a = sizing.center_distance;
            if sizing.mode == SizingMode::Teeth && a > 0.0 && (a - mesh.center_distance).abs() > 1e-3 {
                notes.push(format!(
                    "齒數模式沒有使用 sizing.center_distance = {a}，要使用請把 sizing.mode 設為 center_distance \
                     (sizing.center_distance is unused in mode teeth; set sizing.mode to center_distance to apply it)"
                ));
            }
        }
        let c = &spec.common;
        match spec.assembly.kind() {
            AssemblyKind::Worm if c.helix_angle != 0.0 || c.herringbone => notes.push(
                "蝸桿蝸輪組件不使用 helix_angle 與 herringbone，導程角由蝸桿的頭數與節圓直徑決定 (helix_angle and \
                 herringbone are unused for worm sets; the lead angle follows from worm.starts and worm.pitch_diameter)"
                    .into(),
            ),
            AssemblyKind::Bevel if c.herringbone => {
                notes.push("傘齒輪沒有人字齒，herringbone 沒有作用 (herringbone is unused for bevel gears)".into())
            }
            AssemblyKind::RollerCam if *c != (Common { helix_hand: c.helix_hand, backlash: c.backlash, ..Common::default() }) => notes.push(
                "滾子凸輪組件沒有齒，common 之中只有 helix_hand 與 backlash 有作用 (a roller cam has no teeth: only helix_hand and \
                 backlash of common are used)"
                    .into(),
            ),
            kind @ (AssemblyKind::StrainWave | AssemblyKind::StrainWaveLite) => {
                let used = Common {
                    module: c.module,
                    face_width: c.face_width,
                    backlash: c.backlash,
                    // the S-shaped flanks have none
                    pressure_angle: c.pressure_angle,
                    ..Common::default()
                };
                if *c != used {
                    notes.push(
                        "諧波減速組件只使用 common 之中的 module、face_width 與 backlash（漸開線齒形還有 pressure_angle）；齒高在 profile 設定 \
                         (strain wave gears only use module, face_width and backlash of common, and pressure_angle for involute teeth; \
                         their tooth heights are in profile)"
                            .into(),
                    );
                }
                let bent = if kind == AssemblyKind::StrainWave {
                    "組合檔中的柔輪與軸承環是裝上波產生器後的橢圓形狀；分開輸出時是加工用的圓形 (an assembly shows the flexspline and the races \
                     of the bearing bent by the wave generator, separate files contain their round shapes)"
                } else {
                    "組合檔中的柔輪是被兩個軸承撐開的形狀；分開輸出時是加工用的圓形 (an assembly shows the flexspline bent by the two bearings, \
                     separate files contain its round shape)"
                };
                notes.push(bent.into());
            }
            _ => {}
        }
        let gears = plan.parts.iter().map(|p| {
            let (kind, size) = Size::of(p);
            PartReport::new(&p.name, &p.role, kind, p.gear.has_teeth().then(|| ToothReport::new(&p.gear)), size, &p.place)
        });
        let carrier = plan.carrier().map(|c| PartReport::new("carrier", "行星架", "carrier", None, Size::of_carrier(c), &c.place));
        // the first one stands for all of them
        let rollers = plan.rollers().map(|r| PartReport::new("roller", "滾子", "roller", None, Size::of_rollers(r), &r.place(0)));
        let bearing = plan.bearing().into_iter().flat_map(|b| {
            BearingPart::ALL.map(|part| PartReport::new(part.name(), part.role(), part.name(), None, Size::of_bearing(b, part), &b.place(part, 0)))
        });
        let mut parts: Vec<PartReport> = gears.chain(carrier).chain(rollers).chain(bearing).collect();
        // of identical pieces with a number only the first one is reported, but every planet
        let mut pieces = pieces.unwrap_or_default().iter();
        for report in &mut parts {
            let Some(piece) = pieces.find(|p| p.name == report.name || without_number(&p.name) == report.name) else { break };
            let (lo, hi) = piece.mesh.bbox();
            report.solid = Some(SolidReport {
                volume_mm3: piece.mesh.volume(),
                bbox_min: [lo.x, lo.y, lo.z],
                bbox_max: [hi.x, hi.y, hi.z],
                faces: piece.solid.faces.len(),
                triangles: piece.mesh.triangle_count(),
            });
        }
        Report {
            assembly: spec.assembly.kind().key().to_string(),
            parts,
            meshes: plan.meshes.clone(),
            ratio: plan.ratio.as_ref().map(|(k, v)| RatioReport { definition: k.clone(), value: *v }),
            notes,
            warnings: msg.warnings.clone(),
            mesh_tolerance,
        }
    }
}

/// Dimensions of a part.
#[derive(Clone, Debug, Serialize)]
#[serde(untagged)]
pub enum Size {
    /// In the transverse section, throated worm wheels in their middle plane.
    Gear {
        pitch_diameter: f64,
        base_diameter: f64,
        tip_diameter: f64,
        root_diameter: f64,
        /// of rings and of throated worm wheels
        #[serde(skip_serializing_if = "Option::is_none")]
        outer_diameter: Option<f64>,
        #[serde(skip_serializing_if = "Option::is_none")]
        spokes: Option<SpokeReport>,
    },
    Worm {
        pitch_diameter: f64,
        tip_diameter: f64,
        root_diameter: f64,
        lead_angle_deg: f64,
        /// advance of a thread per turn
        lead: f64,
        /// distance between neighboring threads
        axial_pitch: f64,
    },
    /// Diameters at the large end of the teeth.
    Bevel {
        pitch_diameter: f64,
        tip_diameter: f64,
        root_diameter: f64,
        /// angles between the axis and the cones of the pitch, the tips and the roots
        pitch_angle_deg: f64,
        tip_angle_deg: f64,
        root_angle_deg: f64,
        /// from the apex to the pitch circle at the large end
        cone_distance: f64,
        /// module at the small end of the teeth
        small_end_module: f64,
        /// from the flat back face to the apex, where the axes meet
        mounting_distance: f64,
        /// from the back face to the tooth roots at the large end
        back_thickness: f64,
        /// from the back face to the flat front face
        body_length: f64,
        back_face_diameter: f64,
        front_face_diameter: f64,
    },
    Rack {
        pitch: f64,
        length: f64,
        /// from the back to the tips
        height: f64,
        /// from the back to the pitch line
        pitch_line_height: f64,
        tooth_height: f64,
    },
    Carrier {
        plate_diameter: f64,
        plate_thickness: f64,
        /// pin or hole
        seat: Seat,
        seat_count: usize,
        seat_diameter: f64,
        /// of the circle on which the pins or holes lie
        seat_circle_diameter: f64,
        #[serde(skip_serializing_if = "Option::is_none")]
        pin_length: Option<f64>,
    },
    Cam {
        outer_diameter: f64,
        /// at the bottom of the groove
        core_diameter: f64,
        length: f64,
        starts: u32,
        /// hand of the spiral groove
        hand: &'static str,
        groove_width: f64,
        groove_depth: f64,
        /// advance of a groove per turn in the middle of the cam
        lead: f64,
        /// distance between neighboring grooves there
        axial_pitch: f64,
    },
    Disc {
        outer_diameter: f64,
        thickness: f64,
        roller_count: u32,
        /// of the circle on which the rollers stand
        roller_circle_diameter: f64,
        stud_hole_diameter: f64,
        #[serde(flatten)]
        bolts: BoltReport,
    },
    /// In its round shape.
    Flexspline {
        teeth: u32,
        module: f64,
        pitch_diameter: f64,
        tip_diameter: f64,
        root_diameter: f64,
        root_fillet_radius: f64,
        face_width: f64,
        /// where the bearing or the wave generator lies
        inner_diameter: f64,
        /// below the teeth
        rim_thickness: f64,
        wall_thickness: f64,
        length: f64,
        /// cup, hat or none
        bottom: FlexBottom,
        #[serde(skip_serializing_if = "Option::is_none")]
        bottom_thickness: Option<f64>,
        /// thick part of the bottom
        #[serde(skip_serializing_if = "Option::is_none")]
        flange_diameter: Option<f64>,
        #[serde(skip_serializing_if = "Option::is_none")]
        flange_thickness: Option<f64>,
        /// on the output side, for a bearing
        #[serde(skip_serializing_if = "Option::is_none")]
        shoulder_diameter: Option<f64>,
        #[serde(skip_serializing_if = "Option::is_none")]
        shoulder_length: Option<f64>,
        /// raised ring between the bottom and the shoulder
        #[serde(skip_serializing_if = "Option::is_none")]
        spacer_diameter: Option<f64>,
        #[serde(skip_serializing_if = "Option::is_none")]
        spacer_height: Option<f64>,
        /// the standard bearing that fits on the shoulder
        #[serde(skip_serializing_if = "Option::is_none")]
        shoulder_bearing: Option<&'static str>,
        #[serde(flatten)]
        bolts: BoltReport,
    },
    CircularSpline {
        teeth: u32,
        module: f64,
        pitch_diameter: f64,
        /// inner diameter
        tip_diameter: f64,
        root_diameter: f64,
        root_fillet_radius: f64,
        outer_diameter: f64,
        width: f64,
        #[serde(flatten)]
        bolts: BoltReport,
    },
    WaveGenerator {
        long_diameter: f64,
        short_diameter: f64,
        /// of the circle with the same circumference
        round_diameter: f64,
        width: f64,
    },
    /// Arm with two ordinary bearings.
    Arm {
        shape: ArmShape,
        /// of a bar from end to end, or the diameter of a disc
        length: f64,
        /// of a bar
        #[serde(skip_serializing_if = "Option::is_none")]
        width: Option<f64>,
        thickness: f64,
        /// between the axes of the bearings
        bearing_distance: f64,
        /// pin or hole
        seat: Seat,
        seat_diameter: f64,
        #[serde(skip_serializing_if = "Option::is_none")]
        pin_length: Option<f64>,
        /// raised rings on which the inner races lie
        #[serde(skip_serializing_if = "Option::is_none")]
        spacer_diameter: Option<f64>,
        #[serde(skip_serializing_if = "Option::is_none")]
        spacer_height: Option<f64>,
    },
    /// Race of a bearing in its round shape.
    Race {
        count: u32,
        inner_diameter: f64,
        outer_diameter: f64,
        width: f64,
        /// at the bottom of the groove
        thinnest: f64,
        groove_radius: f64,
    },
    Ball {
        count: u32,
        diameter: f64,
        /// of the circle on which the balls lie in the round shape
        circle_diameter: f64,
    },
    /// One of the rollers on the disc.
    Roller {
        count: u32,
        diameter: f64,
        width: f64,
        stud_diameter: f64,
        /// distance from the disc
        gap: f64,
        chamfer: f64,
    },
}

/// Holes on a circle, if there are any.
#[derive(Clone, Debug, Default, Serialize)]
pub struct BoltReport {
    #[serde(skip_serializing_if = "Option::is_none")]
    bolt_count: Option<u32>,
    #[serde(skip_serializing_if = "Option::is_none")]
    bolt_hole_diameter: Option<f64>,
    #[serde(skip_serializing_if = "Option::is_none")]
    bolt_circle_diameter: Option<f64>,
}

impl BoltReport {
    fn new(bolts: &Option<HoleCircle>) -> BoltReport {
        BoltReport {
            bolt_count: bolts.map(|b| b.count),
            bolt_hole_diameter: bolts.map(|b| 2.0 * b.hole),
            bolt_circle_diameter: bolts.map(|b| 2.0 * b.circle),
        }
    }
}

/// The spokes of a gear, with the dimensions that were chosen automatically.
#[derive(Clone, Debug, Serialize)]
pub struct SpokeReport {
    pub count: u32,
    pub width: f64,
    pub thickness: f64,
    /// from the middle of the face width to that of the spokes, positive towards the right face
    pub offset: f64,
    pub hub_diameter: f64,
    pub rim_thickness: f64,
    pub fillet: f64,
}

impl SpokeReport {
    fn new(s: &SpokePlan, face_width: f64) -> SpokeReport {
        SpokeReport {
            count: s.count,
            width: s.width,
            thickness: s.thickness(),
            offset: s.offset(face_width),
            hub_diameter: 2.0 * s.inner,
            rim_thickness: s.rim,
            fillet: s.fillet,
        }
    }
}

impl Size {
    fn of(p: &PartPlan) -> (&'static str, Size) {
        let g = &p.gear;
        let outer_diameter = match &p.features {
            Features::Cup(cup) => {
                let teeth = &g.flex().expect("a cup has the teeth of a flexspline").teeth;
                return ("flexspline", Size::of_flexspline(cup, teeth));
            }
            Features::Rack(bar) => {
                let size = Size::Rack {
                    pitch: PI * g.mt,
                    length: bar.length,
                    height: g.ra - bar.back,
                    pitch_line_height: -bar.back,
                    tooth_height: g.ra - g.rf,
                };
                return ("rack", size);
            }
            Features::Ring { outer_radius, bolts } => {
                if let Some(c) = g.circular() {
                    return ("circular_spline", Size::of_circular(g, c, *outer_radius, bolts));
                }
                Some(2.0 * outer_radius)
            }
            Features::External { .. } => g.throat().map(|t| 2.0 * t.outer()),
        };
        if let Some(o) = g.oval() {
            return ("wave_generator", Size::of_generator(o, g.face_width));
        }
        if let Some(a) = g.arm() {
            return ("arm", Size::of_arm(a));
        }
        if let Kind::Worm = g.kind {
            let lead = 2.0 * PI * g.r / g.beta.tan();
            let size = Size::Worm {
                pitch_diameter: 2.0 * g.r,
                tip_diameter: 2.0 * g.ra,
                root_diameter: 2.0 * g.rf,
                lead_angle_deg: 90.0 - g.beta.to_degrees(),
                lead,
                axial_pitch: lead / g.z as f64,
            };
            return ("worm", size);
        }
        if let Some(c) = g.cam() {
            return ("cam", Size::of_cam(c));
        }
        if let Some(d) = g.disc() {
            return ("disc", Size::of_disc(d));
        }
        if let Some(b) = g.bevel() {
            let size = Size::Bevel {
                pitch_diameter: 2.0 * g.r,
                tip_diameter: 2.0 * g.ra,
                root_diameter: 2.0 * g.rf,
                pitch_angle_deg: b.pitch.to_degrees(),
                tip_angle_deg: b.tip_angle().to_degrees(),
                root_angle_deg: b.root_angle().to_degrees(),
                cone_distance: b.distance,
                small_end_module: b.toe * g.mn,
                mounting_distance: b.apex,
                back_thickness: b.back,
                body_length: b.length,
                back_face_diameter: 2.0 * b.flat[0],
                front_face_diameter: 2.0 * b.flat[1],
            };
            return ("bevel", size);
        }
        let size = Size::Gear {
            pitch_diameter: 2.0 * g.r,
            base_diameter: 2.0 * g.rb,
            tip_diameter: 2.0 * g.ra,
            root_diameter: 2.0 * g.rf,
            outer_diameter,
            spokes: SpokePlan::of(p).ok().flatten().map(|s| SpokeReport::new(&s, g.face_width)),
        };
        let kind = match g.kind {
            Kind::Wheel(_) => "worm_wheel",
            _ if g.internal => "internal",
            _ => "external",
        };
        (kind, size)
    }

    fn of_cam(c: &Cam) -> Size {
        let lead = 2.0 * PI * c.circle / c.turns.abs();
        Size::Cam {
            outer_diameter: 2.0 * c.outer,
            core_diameter: 2.0 * c.core,
            length: c.length,
            starts: c.starts,
            hand: if c.turns > 0.0 { "right" } else { "left" },
            groove_width: 2.0 * c.tool,
            groove_depth: c.outer - c.core,
            lead,
            axial_pitch: lead / c.starts as f64,
        }
    }

    fn of_disc(d: &Disc) -> Size {
        Size::Disc {
            outer_diameter: 2.0 * d.radius,
            thickness: d.thickness,
            roller_count: d.studs.count,
            roller_circle_diameter: 2.0 * d.studs.circle,
            stud_hole_diameter: 2.0 * d.studs.hole,
            bolts: BoltReport::new(&d.bolts),
        }
    }

    fn of_flexspline(c: &Cup, t: &FlexTeeth) -> Size {
        let bottom = c.bottom != FlexBottom::None;
        Size::Flexspline {
            teeth: t.z,
            module: t.module,
            pitch_diameter: 2.0 * t.pitch,
            tip_diameter: 2.0 * t.tip,
            root_diameter: 2.0 * t.root,
            root_fillet_radius: t.fillet,
            face_width: c.teeth,
            inner_diameter: 2.0 * c.inner,
            rim_thickness: t.root - c.inner,
            wall_thickness: c.outer - c.inner,
            length: c.length,
            bottom: c.bottom,
            bottom_thickness: bottom.then_some(c.thickness),
            flange_diameter: c.flange.map(|f| 2.0 * f.r[1]),
            flange_thickness: c.flange.map(|f| f.thickness),
            shoulder_diameter: c.shoulder.map(|s| 2.0 * s.r),
            shoulder_length: c.shoulder.map(|s| s.length),
            spacer_diameter: c.shoulder.and_then(|s| s.spacer).map(|s| 2.0 * s[0]),
            spacer_height: c.shoulder.and_then(|s| s.spacer).map(|s| s[1]),
            shoulder_bearing: c.shoulder.and_then(|s| s.bearing).and_then(standard_name),
            bolts: BoltReport::new(&c.bolts),
        }
    }

    fn of_circular(g: &GearGeom, c: &CircularTeeth, outer: f64, bolts: &Option<HoleCircle>) -> Size {
        Size::CircularSpline {
            teeth: g.z,
            module: g.mn,
            pitch_diameter: 2.0 * g.r,
            tip_diameter: 2.0 * c.tip,
            root_diameter: 2.0 * c.root,
            root_fillet_radius: c.fillet,
            outer_diameter: 2.0 * outer,
            width: g.face_width,
            bolts: BoltReport::new(bolts),
        }
    }

    fn of_generator(o: &Oval, width: f64) -> Size {
        Size::WaveGenerator { long_diameter: 2.0 * o.long, short_diameter: 2.0 * o.short, round_diameter: 2.0 * o.round, width }
    }

    fn of_arm(a: &Arm) -> Size {
        Size::Arm {
            shape: a.shape,
            length: 2.0 * a.half[0],
            width: (a.shape == ArmShape::Bar).then_some(2.0 * a.half[1]),
            thickness: a.thickness,
            bearing_distance: 2.0 * a.seats.circle,
            seat: a.seat,
            seat_diameter: 2.0 * a.seats.hole,
            pin_length: (a.seat == Seat::Pin).then_some(a.pin_length),
            spacer_diameter: a.spacer.map(|s| 2.0 * s[0]),
            spacer_height: a.spacer.map(|s| s[1]),
        }
    }

    fn of_bearing(b: &Bearing, part: BearingPart) -> Size {
        let half = 0.5 * (b.outer - b.inner) - b.ball;
        let race = |[inner, outer]: [f64; 2]| Size::Race {
            count: b.units(),
            inner_diameter: 2.0 * inner,
            outer_diameter: 2.0 * outer,
            width: b.width,
            thinnest: half,
            groove_radius: b.groove(),
        };
        match part {
            BearingPart::Inner => race([b.inner, b.shoulders()[0]]),
            BearingPart::Outer => race([b.shoulders()[1], b.outer]),
            BearingPart::Ball => Size::Ball { count: b.count_of(part), diameter: 2.0 * b.ball, circle_diameter: 2.0 * b.circle() },
        }
    }

    fn of_rollers(r: &RollerSet) -> Size {
        Size::Roller {
            count: r.studs.count,
            diameter: 2.0 * r.radius,
            width: r.width,
            stud_diameter: 2.0 * r.studs.hole,
            gap: r.gap,
            chamfer: r.chamfer,
        }
    }

    fn of_carrier(c: &CarrierPlan) -> Size {
        Size::Carrier {
            plate_diameter: 2.0 * c.radius,
            plate_thickness: c.thickness,
            seat: c.seat,
            seat_count: c.seats.len(),
            seat_diameter: 2.0 * c.seat_radius,
            seat_circle_diameter: 2.0 * c.distance,
            pin_length: (c.seat == Seat::Pin).then_some(c.pin_length),
        }
    }
}

/// The teeth of a gear or a rack.
#[derive(Clone, Debug, Serialize)]
pub struct ToothReport {
    pub teeth: u32,
    pub normal_module: f64,
    pub transverse_module: f64,
    pub normal_pressure_angle_deg: f64,
    pub helix_angle_deg: f64,
    pub helix_hand: &'static str,
    pub herringbone: bool,
    pub profile_shift: f64,
    pub face_width: f64,
    pub twist_deg: f64,
    pub undercut: bool,
}

impl ToothReport {
    fn new(g: &GearGeom) -> ToothReport {
        ToothReport {
            teeth: g.z,
            normal_module: g.mn,
            transverse_module: g.mt,
            normal_pressure_angle_deg: g.alpha_n.to_degrees(),
            helix_angle_deg: g.beta.to_degrees(),
            helix_hand: if g.beta == 0.0 { "none" } else if g.hand > 0.0 { "right" } else { "left" },
            herringbone: g.herringbone,
            profile_shift: g.shift(),
            face_width: g.face_width,
            twist_deg: g.twist().to_degrees(),
            undercut: g.undercut,
        }
    }
}

/// What the finished solid of a part shows.
#[derive(Clone, Debug, Serialize)]
pub struct SolidReport {
    pub volume_mm3: f64,
    pub bbox_min: [f64; 3],
    pub bbox_max: [f64; 3],
    pub faces: usize,
    pub triangles: usize,
}

#[derive(Clone, Debug, Serialize)]
pub struct PartReport {
    pub name: String,
    pub role: String,
    /// external, internal, rack, carrier, worm, worm_wheel, bevel, cam, disc, roller, flexspline, circular_spline,
    /// wave_generator, bearing_inner, bearing_outer or ball
    pub kind: &'static str,
    /// Only for parts with teeth.
    #[serde(flatten)]
    pub gear: Option<ToothReport>,
    #[serde(flatten)]
    pub size: Size,
    /// Where the center of the left end face lies in the assembly.
    pub position: [f64; 3],
    /// Turn about the own axis.
    pub rotation_deg: f64,
    /// Direction of the own axis if it is not Z. After the turn the part is tilted there the shortest way.
    #[serde(skip_serializing_if = "Option::is_none")]
    pub axis: Option<[f64; 3]>,
    /// Missing for models that are too large to be built only for a report.
    #[serde(flatten)]
    pub solid: Option<SolidReport>,
}

impl PartReport {
    fn new(name: &str, role: &str, kind: &'static str, gear: Option<ToothReport>, size: Size, place: &Placement) -> PartReport {
        PartReport {
            name: name.into(),
            role: role.into(),
            kind,
            gear,
            size,
            position: [place.x, place.y, place.z],
            rotation_deg: place.rot.to_degrees(),
            axis: (!place.is_upright()).then_some([place.axis.x, place.axis.y, place.axis.z]),
            solid: None,
        }
    }
}

#[derive(Clone, Debug, Serialize)]
pub struct RatioReport {
    pub definition: String,
    pub value: f64,
}

#[derive(Clone, Debug, Serialize)]
pub struct Report {
    pub assembly: String,
    pub parts: Vec<PartReport>,
    pub meshes: Vec<MeshInfo>,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub ratio: Option<RatioReport>,
    /// Automatic adjustments.
    pub notes: Vec<String>,
    /// Problems to look at.
    pub warnings: Vec<String>,
    pub mesh_tolerance: f64,
}
