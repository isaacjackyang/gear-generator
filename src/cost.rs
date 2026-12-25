//! What the solids of a plan cost. The dimensions of a gear can be calculated for any number of
//! teeth, but its solid grows with every tooth. So the size is estimated before anything is built:
//! what the computer cannot hold is refused with an explanation instead of running out of memory.
//!
//! The estimate counts the faces of a part with a single tooth and those of one more tooth.

use crate::brep::*;
use crate::build::{faces, mesh_cells};
use crate::calc::{Features, Kind, PartPlan, Plan};
use crate::geom::tolerance_at;
use crate::mesh::count_between;
use crate::params::{limits, Side, SpokePosition};
use crate::rack::Bar;
use crate::step;
use crate::strain_wave::{fit_of, BearingPart};
use crate::teeth::pieces;
use std::f64::consts::PI;
use std::ops::{Add, Mul};

/// Models above this size [bytes of memory] take seconds, so they are only built on request.
const LARGE: f64 = 0.4e9;

/// Pictures with more triangles than this would take too long to turn the model with the mouse.
const MOST_SHOWN: f64 = 6e6;

/// Size [bytes] of a further position of a solid in a STEP file.
const OCCURRENCE: f64 = 700.0;

/// Larger meshes [cells] are not made for the estimate.
const MOST_COUNTED: f64 = 1e6;

/// Finest chord tolerance in relation to the radius of a body with which its mesh is made for the estimate.
const FINEST: f64 = 3e-6;

/// Memory [bytes] for each triangle of a picture while it is prepared.
const SHOWN_TRIANGLE: f64 = 220.0;

/// Estimated size of all solids of a plan.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Cost {
    /// Faces of the distinct solids; planets are built and stored in a STEP file once.
    pub faces: f64,
    /// Triangles of all parts.
    pub triangles: f64,
    /// Memory [bytes] to build the solids and to write files.
    pub memory: f64,
    /// Size of the STEP file [bytes].
    pub step: f64,
}

impl Add for Cost {
    type Output = Cost;
    fn add(self, o: Cost) -> Cost {
        Cost {
            faces: self.faces + o.faces,
            triangles: self.triangles + o.triangles,
            memory: self.memory + o.memory,
            step: self.step + o.step,
        }
    }
}

impl Mul<f64> for Cost {
    type Output = Cost;
    fn mul(self, n: f64) -> Cost {
        Cost { faces: n * self.faces, triangles: n * self.triangles, memory: n * self.memory, step: n * self.step }
    }
}

/// The same gear with other teeth, `width` long. A blind bore still ends in the same section.
fn shortened(pp: &PartPlan, width: f64) -> PartPlan {
    let mut short = pp.clone();
    short.gear.face_width = width;
    if let Kind::Cam(c) = &mut short.gear.kind {
        c.length = width;
    }
    if let Features::External { spokes, .. } = &mut short.features {
        // their faces only depend on the sides on which they lie deeper than the gear, unless they are impossible
        let least = limits::MIN_STEP;
        let rest = pp.gear.face_width - spokes.thickness;
        if spokes.thickness >= least && rest >= 2.0 * least && 2.0 * spokes.offset.abs() <= rest {
            spokes.thickness = 0.5 * width;
            if spokes.position == SpokePosition::Offset {
                spokes.position = match 0.5 * rest - spokes.offset.abs() {
                    side if side >= least => SpokePosition::Center,
                    _ if spokes.offset < 0.0 => SpokePosition::Left,
                    _ => SpokePosition::Right,
                };
            }
        }
    }
    if let Features::External { bore, hubs, shafts, .. } = &mut short.features
        && bore.depth > 0.0
    {
        let i = (bore.side == Side::Right) as usize;
        let hub = if hubs[i].enabled { hubs[i].length } else { 0.0 };
        let before = hub + shafts[i].iter().map(|s| s.length).sum::<f64>();
        if bore.depth - before >= pp.gear.face_width {
            bore.depth += width - pp.gear.face_width;
        } else if bore.depth > before {
            bore.depth = before + 0.5 * width;
        }
    }
    short
}

impl Cost {
    /// `tol`: chord tolerance of the mesh.
    pub fn of(plan: &Plan, tol: f64) -> Result<Cost, String> {
        let mut total = Cost::default();
        for (i, pp) in plan.parts.iter().enumerate() {
            let same = |p: &&PartPlan| p.is_like(pp);
            if !plan.parts[..i].iter().any(|p| same(&p)) {
                let part = Cost::of_part(pp, tol)?;
                let uses = plan.parts.iter().filter(same).count() as f64;
                total = total + Cost { triangles: uses * part.triangles, ..part };
            }
        }
        if let Some(carrier) = plan.carrier() {
            total = total + Cost::of_solid(&carrier.faces(tol), 0);
        }
        if let Some(b) = plan.bearing() {
            let fit = fit_of(&plan.parts[0].gear);
            for part in BearingPart::ALL {
                let r = if part == BearingPart::Ball { b.ball } else { b.outer };
                let one = Cost::of_body(r, tol, 0, |tol| Ok(b.faces(part, false, fit, tol)))?;
                let n = b.count_of(part) as f64;
                total = total + one + Cost { faces: 0.0, triangles: (n - 1.0) * one.triangles, memory: 150.0 * n, step: OCCURRENCE * n };
            }
        }
        if let Some(rollers) = plan.rollers() {
            let (one, n) = (Cost::of_solid(&rollers.faces(tol), 0), rollers.studs.count as f64);
            // every further one is only a position
            total = total + one + Cost { faces: 0.0, triangles: (n - 1.0) * one.triangles, memory: 150.0 * n, step: OCCURRENCE * n };
        }
        Ok(total)
    }

    fn of_part(pp: &PartPlan, tol: f64) -> Result<Cost, String> {
        // numbers of the entities in the STEP file, which have more digits in a larger one
        let first = 100 * pp.gear.z as usize;
        let count = |pp: &PartPlan, teeth: u32| -> Result<Cost, String> {
            let all = mesh_cells(pp, teeth, tol)?;
            if all <= MOST_COUNTED {
                return Ok(Cost::of_solid(&faces(pp, teeth, tol)?, first));
            }
            // the mesh of a huge worm or cam is only calculated: already a piece of it would take gigabytes
            let coarser = tolerance_at(pp.gear.ra, tol) * all / MOST_COUNTED;
            let missing = all - mesh_cells(pp, teeth, coarser)?;
            let counted = Cost::of_solid(&faces(pp, teeth, coarser)?, first);
            Ok(counted + Cost { triangles: 2.0 * missing, memory: 48.0 * missing, ..Default::default() })
        };
        let mut small = pp.clone();
        if let Features::Cup(cup) = &pp.features {
            // the teeth alone are small, however large the flexspline is
            small.features = Features::Cup(Box::new(cup.bare()));
            let tooth = count(&small, 2)? + count(&small, 1)? * -1.0;
            let body = Cost::of_body(cup.largest(), tol, first, |tol| faces(pp, 1, tol))?;
            return Ok(body + tooth * (pp.gear.z as f64 - 1.0));
        }
        if let Features::Rack(bar) = &pp.features {
            // small bars that end at the same places of their teeth. Oblique teeth also cross the ends of a wide bar, one
            // more with each axial pitch
            let pitch = PI * pp.gear.mt;
            let axial = if pp.gear.beta > 0.0 { pitch / pp.gear.beta.tan() } else { f64::INFINITY };
            let pairs = |size: f64, pitch: f64| Some((0.5 * size / pitch).floor() - 1.0).filter(|n| *n >= 2.0).unwrap_or(0.0);
            let [along, across] = [pairs(bar.length, pitch), pairs(pp.gear.face_width, axial)];
            let without = |along: f64, across: f64| {
                let mut small = pp.clone();
                small.features = Features::Rack(Bar { length: bar.length - 2.0 * along * pitch, ..bar.clone() });
                if across > 0.0 {
                    small.gear.face_width -= 2.0 * across * axial;
                }
                count(&small, 0)
            };
            let mut total = without(along, across)?;
            let smallest = total;
            for (more, times) in [([1.0, 0.0], along), ([0.0, 1.0], across)] {
                if times > 0.0 {
                    let larger = without(along - more[0], across - more[1])?;
                    total = total + (larger + smallest * -1.0) * times;
                }
            }
            return Ok(total);
        }
        let (teeth, pieces) = (pp.gear.z as f64, pieces(&pp.gear));
        // the layers of a cam differ from each other, so that only a very long one is not counted as it is
        if pieces > if pp.gear.cam().is_some() { 60.0 } else { 2.0 } {
            // teeth that wind around the gear many times consist of many equal pieces
            let [short, long] = [2.0, 4.0].map(|n| shortened(pp, pp.gear.face_width * n / pieces));
            // at the same time, because large pieces take a while
            let (one, long, two) = std::thread::scope(|s| {
                let [long, two] = [(&long, 1), (&short, 2)].map(|(pp, teeth)| s.spawn(move || count(pp, teeth)));
                (count(&short, 1), long.join().expect("no panic"), two.join().expect("no panic"))
            });
            let one = one?;
            let piece = (long? + one * -1.0) * 0.5;
            let tooth = two? + (one + piece * 2.0) * -1.0;
            let body = one + (tooth + piece * 2.0) * -1.0;
            return Ok(body + tooth * teeth + piece * (teeth * pieces));
        }
        // the conical ends of a bevel gear are divided between two teeth
        let few = if pp.gear.bevel().is_some() { 2 } else { 1 };
        let some = count(pp, few)?;
        if teeth == few as f64 {
            return Ok(some);
        }
        Ok(some + (count(pp, few + 1)? + some * -1.0) * (teeth - few as f64))
    }

    /// Counts a body whose mesh becomes large with its radius `r`, because it is curved in both directions. `make`: its solid
    /// for a chord tolerance.
    fn of_body(r: f64, tol: f64, first: usize, make: impl Fn(f64) -> Result<Solid, String>) -> Result<Cost, String> {
        let (real, coarse) = (tolerance_at(r, tol), FINEST * r);
        let at = |tol: f64| -> Result<Cost, String> { Ok(Cost::of_solid(&make(tol)?, first)) };
        if real >= coarse {
            return at(tol);
        }
        // the number of points on a curve grows with the root of the accuracy, that on a surface is a parabola of it
        let x = (coarse / real).sqrt();
        let [a, b, c] = [1.0, 4.0, 16.0].map(|n| at(n * coarse));
        let (a, b, c) = (a? * ((x - 0.5) * (x - 0.25) * 8.0 / 3.0), b? * ((x - 1.0) * (x - 0.25) * -8.0), c? * ((x - 1.0) * (x - 0.5) * 16.0 / 3.0));
        Ok(a + b + c)
    }

    /// Counts what a solid consists of. The numbers of its STEP entities start with `first`.
    fn of_solid(s: &Solid, first: usize) -> Cost {
        // a list also needs memory for itself
        let list = |bytes: usize| (bytes + 40) as f64;
        let points = |n: usize| list(24 * n);
        let curve = |c: &Curve| if let Curve::BSpline(b) = c { points(b.ctrl.len()) + list(8 * b.knots.len()) } else { 0.0 };
        let edges: f64 = s.edges.iter().map(|e| size_of::<Edge>() as f64 + curve(&e.curve) + points(e.poly.len())).sum();
        let mut cost = Cost { faces: s.faces.len() as f64, memory: 24.0 * s.vertices.len() as f64 + edges, ..Default::default() };
        for f in &s.faces {
            let border: usize = f.loops.iter().flatten().map(|(e, _)| s.edges[*e].poly.len() - 1).sum();
            let (triangles, mesh) = match &f.mesh {
                FaceMesh::Grid { g, .. } => {
                    let (rows, columns) = (g.len(), g[0].len());
                    (2 * (rows - 1) * (columns - 1), rows as f64 * points(columns))
                }
                FaceMesh::Done(t) => (t.tris.len(), points(t.pts.len())),
                // the triangulation needs more memory than its result
                FaceMesh::Planar | FaceMesh::Cyl { .. } => {
                    let more = count_between(s, f);
                    (border + 2 * more, 400.0 * (border + more) as f64)
                }
            };
            let surface = match &f.surface {
                Surface::BSpline(b) => {
                    b.ctrl.iter().map(|row| points(row.len())).sum::<f64>() + list(8 * b.ku.len()) + list(8 * b.kv.len())
                }
                _ => 0.0,
            };
            let loops: f64 = f.loops.iter().map(|l| list(size_of::<OEdge>() * l.len())).sum();
            cost.triangles += triangles as f64;
            cost.memory += size_of::<Face>() as f64 + surface + loops + mesh + 12.0 * triangles as f64;
        }
        cost.step = step::size(s, first) as f64;
        cost
    }

    /// Size of the STL file [bytes].
    pub fn stl(&self) -> f64 {
        50.0 * self.triangles
    }

    /// Memory [bytes] to build the model and to show it.
    pub fn needed(&self) -> f64 {
        self.memory + if self.can_be_shown() { SHOWN_TRIANGLE * self.triangles } else { 0.0 }
    }

    /// True for models that should only be built when somebody asks for them.
    pub fn is_large(&self) -> bool {
        self.needed() > LARGE
    }

    /// True if the model can also be shown.
    pub fn can_be_shown(&self) -> bool {
        self.triangles <= MOST_SHOWN
    }

    /// How large the model would be.
    pub fn describe(&self) -> String {
        let (faces, [need, step, stl]) = (grouped(self.faces), [self.needed(), self.step, self.stl()].map(bytes));
        format!(
            "模型很大，約 {faces} 個面：產生實體約需 {need} 記憶體，STEP 檔約 {step}，STL 檔約 {stl} \
             (large model: about {faces} faces, {need} of memory, STEP {step}, STL {stl})"
        )
    }

    /// Explains why this computer cannot build the model, if it cannot.
    pub fn check(&self) -> Result<(), String> {
        let free = free_memory().unwrap_or(8e9);
        if self.needed() <= free {
            return Ok(());
        }
        let faces = grouped(self.faces);
        let [need, free, step, stl] = [self.needed(), free, self.step, self.stl()].map(bytes);
        Err(format!(
            "尺寸已算好，但這台電腦無法產生實體：約 {faces} 個面，需要約 {need} 記憶體，目前可用 {free} \
             (檔案也會很大：STEP 約 {step}，STL 約 {stl})。程式本身不限制齒數與大小 \
             (the dimensions are calculated, but the solid needs about {need} of memory and {free} are free)"
        ))
    }
}

/// Memory [bytes] that is still free on this computer; nothing if it is unknown.
#[cfg(windows)]
fn free_memory() -> Option<f64> {
    /// MEMORYSTATUSEX
    #[repr(C)]
    #[derive(Default)]
    struct Status {
        length: u32,
        load: u32,
        /// total and available memory, page file, address space; one more value is reserved
        sizes: [u64; 7],
    }
    #[link(name = "kernel32")]
    unsafe extern "system" {
        fn GlobalMemoryStatusEx(status: *mut Status) -> i32;
    }
    let mut status = Status { length: size_of::<Status>() as u32, ..Default::default() };
    // SAFETY: `status` has the layout of MEMORYSTATUSEX and its length is set, as Windows requires
    let ok = unsafe { GlobalMemoryStatusEx(&mut status) } != 0;
    ok.then_some(status.sizes[1] as f64)
}

#[cfg(not(windows))]
fn free_memory() -> Option<f64> {
    let text = std::fs::read_to_string("/proc/meminfo").ok()?;
    let line = text.lines().find(|l| l.starts_with("MemAvailable:"))?;
    line.split_whitespace().nth(1)?.parse().ok().map(|kb: f64| 1024.0 * kb)
}

/// Whole number with two or three significant digits and separators: 599,999,994 is 600,000,000.
pub fn grouped(v: f64) -> String {
    let unit = 10f64.powf((v.max(1.0).log10().floor() - 2.0).max(0.0)).round();
    let digits = format!("{:.0}", (v / unit).round() * unit);
    let mut out = String::new();
    for (i, d) in digits.chars().enumerate() {
        if i > 0 && (digits.len() - i) % 3 == 0 {
            out.push(',');
        }
        out.push(d);
    }
    out
}

/// Amount of data: "420 MB", "3.5 TB".
pub fn bytes(v: f64) -> String {
    let (mut v, mut unit) = (v / 1e3, "KB");
    for next in ["MB", "GB", "TB", "PB"] {
        if v < 999.5 {
            break;
        }
        (v, unit) = (v / 1e3, next);
    }
    if v < 9.95 { format!("{v:.1} {unit}") } else { format!("{v:.0} {unit}") }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn sizes_are_readable() {
        assert_eq!([12e3, 999.6e3, 3.54e9, 1e12, 4.2e14].map(bytes), ["12 KB", "1.0 MB", "3.5 GB", "1.0 TB", "420 TB"]);
        assert_eq!([7.0, 144.0, 2404.0, 599_999_994.0].map(grouped), ["7", "144", "2,400", "600,000,000"]);
    }

    #[test]
    fn this_computer_has_memory() {
        assert!(free_memory().is_some_and(|m| m > 1e8 && m < 1e14));
    }
}
