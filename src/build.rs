//! Construction of gear solids (B-rep) from a part plan.

use crate::brep::*;
use crate::bspline::*;
use crate::calc::*;
use crate::geom::*;
use crate::params::*;
use crate::profile::*;
use crate::rack::build_rack;
use crate::spokes::SpokePlan;
use crate::strain_wave::{build_generator, fit_of};
use crate::teeth::{build_teeth, cells, check_chamfer};
use crate::turned::*;
use crate::worm;
use std::f64::consts::PI;

/// Checks everything that the solids of a plan depend on and adds notes about adjustments, but
/// builds nothing.
pub fn check(plan: &Plan, msg: &mut Messages) -> Result<(), String> {
    for (i, pp) in plan.parts.iter().enumerate() {
        // identical planets need only one look
        if !plan.parts[..i].iter().any(|p| p.is_like(pp)) {
            check_part(pp, msg)?;
        }
    }
    if let Some(Err(e)) = &plan.carrier {
        return Err(e.clone());
    }
    Ok(())
}

/// Checked hubs, shafts, bore and set screws of an external gear.
struct Layout {
    stacks: [Stack; 2],
    hole: Option<Hole>,
    screws: Vec<ScrewRow>,
    spokes: Option<SpokePlan>,
    /// Directions of the set screws.
    phis: Vec<f64>,
    /// Where all round rings are divided, away from the holes.
    alpha: f64,
}

/// The set screws of a hub.
struct ScrewRow {
    /// Height of their axes.
    z: f64,
    /// Radius of the hub.
    hub: f64,
}

/// Nothing for parts other than external gears.
fn check_part(pp: &PartPlan, msg: &mut Messages) -> Result<Option<Layout>, String> {
    let g = &pp.gear;
    let explain = |e: String| format!("{}: {e}", pp.role);
    if g.has_teeth() {
        check_chamfer(g).map_err(explain)?;
        note_fillets(g, &pp.role, msg).map_err(explain)?;
    }
    match &pp.features {
        Features::Ring { outer_radius, .. } => {
            let [left, right] = g.end_root();
            let min = up(2.0 * left.max(right) + 0.5 * g.mn);
            in_range("外徑", "ring.outer_diameter", 2.0 * outer_radius, min - ROUNDING..=f64::INFINITY)
                .map_err(|_| explain(format!("外徑 {} mm 太小，至少需 {min} mm (ring.outer_diameter must be at least {min})", 2.0 * outer_radius)))?;
            Ok(None)
        }
        Features::External { bore, hubs, shafts, set_screw, .. } => {
            check_external(pp, bore, hubs, shafts, set_screw, msg).map(Some).map_err(explain)
        }
        Features::Rack(_) | Features::Cup(_) => Ok(None),
    }
}

/// Builds the solid of a checked part in its own coordinates.
pub fn build_part(pp: &PartPlan, tol: f64) -> Result<Solid, String> {
    finished(faces(pp, pp.gear.z, tol)?).map_err(|e| format!("{}: {e}", pp.role))
}

/// A solid all of whose faces are complete.
pub fn finished(mut solid: Solid) -> Result<Solid, String> {
    orient_loops(&mut solid);
    solid.check().map_err(|e| format!("內部拓樸錯誤 (internal topology error): {e}"))?;
    Ok(solid)
}

/// The faces of a part. With fewer than all `teeth` they are no closed solid, but show what a
/// whole one consists of. (The bar of a rack has as many teeth as fit.)
pub fn faces(pp: &PartPlan, teeth: u32, tol: f64) -> Result<Solid, String> {
    let g = &pp.gear;
    let explain = |e: String| format!("{}: {e}", pp.role);
    let layout = check_part(pp, &mut Messages::default())?;
    let mut solid = Solid::default();
    match (&pp.features, layout) {
        (Features::Ring { outer_radius, bolts }, _) => {
            build_ring(&mut solid, g, &profile(g, teeth).map_err(explain)?, *outer_radius, bolts.as_ref(), tol)?;
        }
        (Features::Cup(cup), _) => {
            let ends = build_teeth(&mut solid, g, &profile(g, teeth).map_err(explain)?, tol)?;
            cup.build(&mut solid, ends, fit_of(g), tol);
        }
        (Features::Rack(bar), _) => build_rack(&mut solid, g, bar, tol)?,
        (Features::External { set_screw, .. }, Some(layout)) => {
            let one = |outlines: [Vec<OEdge>; 2]| outlines.map(|o| vec![o]);
            let outlines = match &g.kind {
                Kind::Wheel(Some(t)) => one(worm::build_teeth(&mut solid, g, t, teeth, tol)),
                Kind::Bevel(b) => one(b.build_teeth(&mut solid, teeth, tol)),
                Kind::Cam(c) => one(c.build(&mut solid, teeth, tol)),
                Kind::Disc(d) => d.build(&mut solid, teeth, tol),
                Kind::Oval(o) => one(build_generator(&mut solid, o, g.face_width, fit_of(g), tol)),
                Kind::Arm(a) => a.build(&mut solid, tol),
                _ => one(build_teeth(&mut solid, g, &profile(g, teeth).map_err(explain)?, tol)?),
            };
            build_external(&mut solid, g.length(), outlines, &layout, 0.5 * set_screw.diameter, tol);
        }
        (Features::External { .. }, None) => unreachable!("external gears have a layout"),
    }
    Ok(solid)
}

/// About how many cells the mesh on the teeth of a part has, or 0 for teeth that are too small to matter.
pub fn mesh_cells(pp: &PartPlan, teeth: u32, tol: f64) -> Result<f64, String> {
    let g = &pp.gear;
    match &g.kind {
        Kind::Plain | Kind::Worm | Kind::Wheel(None) | Kind::Flex(_) | Kind::Circular(_) if !g.is_rack() => {
            let prof = profile(g, teeth).map_err(|e| format!("{}: {e}", pp.role))?;
            Ok(cells(g, &prof, tol))
        }
        Kind::Cam(c) => Ok(teeth as f64 * c.cells(tol)),
        _ => Ok(0.0),
    }
}

// ---------------------------------------------------------------------------
// set screws

struct ScrewHole {
    phi: f64,
    /// height of its axis
    z: f64,
    /// hole loop to put on the hub cylinder
    hub_loop: Vec<OEdge>,
    /// hole loop to put on the bore face
    bore_loop: Vec<OEdge>,
    /// flat index for polygon bores
    flat: usize,
}

fn screw_hole(
    s: &mut Solid,
    phi: f64,
    zc: f64,
    rs: f64,
    r_hub: f64,
    bore: BoreGeo,
    flat: usize,
    tol: f64,
) -> ScrewHole {
    let a = v3(phi.cos(), phi.sin(), 0.0);
    let e1 = v3(-phi.sin(), phi.cos(), 0.0);
    let outer = move |t: f64| -> V3 {
        let (st, ct) = t.sin_cos();
        a * (r_hub * r_hub - rs * rs * ct * ct).sqrt() + e1 * (rs * ct) + V3::Z * (zc + rs * st)
    };
    let inner = move |t: f64| -> V3 {
        let (st, ct) = t.sin_cos();
        let w = match bore {
            BoreGeo::Round { r } => (r * r - rs * rs * ct * ct).sqrt(),
            BoreGeo::Poly { apothem, .. } => apothem,
        };
        a * w + e1 * (rs * ct) + V3::Z * (zc + rs * st)
    };
    let nt = arc_segments(rs, PI, tol, 10f64.to_radians()).max(8);
    let o0 = s.vertex(outer(0.0));
    let o1 = s.vertex(outer(PI));
    let i0 = s.vertex(inner(0.0));
    let i1 = s.vertex(inner(PI));
    let ftol = 1e-8;
    let half = |s: &mut Solid, f: &dyn Fn(f64) -> V3, t0: f64, va: usize, vb: usize, is_inner: bool| -> usize {
        let poly: Vec<V3> = (0..=nt).map(|i| f(t0 + PI * i as f64 / nt as f64)).collect();
        let curve = match (is_inner, bore) {
            (true, BoreGeo::Poly { apothem, .. }) => Curve::Circle {
                center: a * apothem + V3::Z * zc,
                axis: a,
                xdir: e1,
                radius: rs,
            },
            _ => {
                let mut c = BSpline::fit_fn(|u| f(t0 + PI * u), ftol);
                c.ctrl[0] = s.vertices[va];
                let last = c.ctrl.len() - 1;
                c.ctrl[last] = s.vertices[vb];
                Curve::BSpline(c)
            }
        };
        s.edge(curve, va, vb, poly)
    };
    let eo1 = half(s, &outer, 0.0, o0, o1, false);
    let eo2 = half(s, &outer, PI, o1, o0, false);
    let ei1 = half(s, &inner, 0.0, i0, i1, true);
    let ei2 = half(s, &inner, PI, i1, i0, true);
    let l0 = s.line(i0, o0);
    let l1 = s.line(i1, o1);
    let surf = Surface::Cylinder { origin: V3::Z * zc, axis: a, xdir: e1, radius: rs };
    let grid = |s: &Solid, inner_e: usize, outer_e: usize| -> Vec<Vec<V3>> {
        let pi = &s.edges[inner_e].poly;
        let po = &s.edges[outer_e].poly;
        pi.iter().zip(po).map(|(&p, &q)| vec![p, q]).collect()
    };
    let g1 = grid(s, ei1, eo1);
    s.face(
        surf.clone(),
        false,
        vec![vec![(l0, true), (eo1, true), (l1, false), (ei1, false)]],
        FaceMesh::Grid { g: g1, flip: true },
    );
    let g2 = grid(s, ei2, eo2);
    s.face(
        surf,
        false,
        vec![vec![(l1, true), (eo2, true), (l0, false), (ei2, false)]],
        FaceMesh::Grid { g: g2, flip: true },
    );
    ScrewHole {
        phi,
        z: zc,
        hub_loop: vec![(eo2, false), (eo1, false)],
        bore_loop: vec![(ei1, true), (ei2, true)],
        flat,
    }
}

fn ang_dist(a: f64, b: f64) -> f64 {
    let d = (a - b).rem_euclid(2.0 * PI);
    d.min(2.0 * PI - d)
}

// ---------------------------------------------------------------------------
// external gear

fn check_external(
    pp: &PartPlan,
    bore: &Bore,
    hubs: &[Hub; 2],
    shafts: &[Vec<ShaftStep>; 2],
    set_screw: &SetScrew,
    msg: &mut Messages,
) -> Result<Layout, String> {
    let g = &pp.gear;
    let wall = wall(g.mn);
    let stacks = stacks(hubs, shafts, g.length())?;
    // what the teeth leave on the end faces
    let root = g.end_root();
    let names = match &g.kind {
        Kind::Bevel(_) => [("背面平面", "flat back face"), ("正面平面", "flat front face")],
        Kind::Cam(_) => [("槽底", "bottom of the groove"); 2],
        Kind::Disc(d) => d.free().map(|f| (f.zh, f.en)),
        Kind::Oval(_) => [("橢圓凸輪的短軸", "short axis of the elliptical part"); 2],
        Kind::Arm(a) => a.free().map(|f| (f.zh, f.en)),
        _ => [("齒根圓", "root diameter"); 2],
    };
    for ((stack, root), (zh, en)) in stacks.iter().zip(root).zip(names) {
        let Some(first) = stack.sections.first() else { continue };
        let max = down(2.0 * (root - wall));
        if max < limits::MIN_STEP {
            return Err(format!("{zh}太小，放不下{} (the {en} is too small for {})", first.zh, first.en));
        }
        if first.r > root - wall + ROUNDING {
            return Err(format!(
                "{}直徑 {} mm 太大，要在{zh}以內，最多 {max} mm ({}.diameter at most {max}, inside the {en})",
                first.zh,
                2.0 * first.r,
                first.en
            ));
        }
    }
    // the root of a throated wheel is lowest in the middle, a bevel gear is narrowest at one of its faces
    let r = root[0].min(root[1]).min(g.rf);
    let (zh, en) = names[(root[1] < root[0]) as usize];
    let teeth = Section { zh: zh.into(), en: en.into(), r, z: [0.0, g.length()] };
    let sections: Vec<&Section> = stacks[0].sections.iter().rev().chain([&teeth]).chain(&stacks[1].sections).collect();
    let hole = Hole::checked(bore, "bore", &sections, wall)?;
    let spokes = SpokePlan::of(pp)?;
    if let Some(spokes) = &spokes {
        spokes.note(g, &pp.role, msg);
    }

    // ---- set screws
    let rs = 0.5 * set_screw.diameter;
    let mut screws: Vec<ScrewRow> = Vec::new();
    let mut phis = vec![0.0f64];
    let mut alpha = 0.0;
    if set_screw.enabled {
        let Some(hole) = &hole else {
            return Err("止付螺絲孔需要心軸孔 (set screw needs a bore)".into());
        };
        if !(1..=2).contains(&set_screw.count) {
            return Err("止付螺絲孔每側只能 1 或 2 個 (set_screw.count must be 1 or 2)".into());
        }
        let max = down(match hole.geo {
            BoreGeo::Round { r } => 1.8 * r,
            BoreGeo::Poly { n, apothem } => 1.8 * apothem * (PI / n as f64).tan(),
        });
        if max < limits::MIN_STEP {
            return Err("心軸孔太小，無法加止付螺絲孔 (the bore is too small for a set screw)".into());
        }
        in_range("止付螺絲孔直徑", "set_screw.diameter", set_screw.diameter, limits::MIN_STEP..=max)
            .map_err(|e| format!("{e}；上限由心軸孔決定 (the bore limits it)"))?;
        for (i, other) in [HubSide::Right, HubSide::Left].into_iter().enumerate() {
            if set_screw.side == other {
                continue;
            }
            // the hub is the first section on its side
            let Some(hub) = stacks[i].sections.first().filter(|_| hubs[i].enabled) else {
                return Err("止付螺絲孔所在側需要啟用肩部 (set screw needs a hub on that side)".into());
            };
            let min = up(set_screw.diameter + 0.3);
            if hubs[i].length < min - ROUNDING {
                return Err(format!(
                    "{}厚度 {} mm 放不下止付螺絲孔，至少需 {min} mm ({}.length must be at least {min} for the set screw)",
                    hub.zh, hubs[i].length, hub.en
                ));
            }
            let z = 0.5 * (hub.z[0] + hub.z[1]);
            if hole.z[0] > z - rs - 0.1 || hole.z[1] < z + rs + 0.1 {
                return Err(format!(
                    "盲孔沒有通過{}的止付螺絲孔，請加深或改由另一側鑽孔 (the blind bore does not reach the set screw in {})",
                    hub.zh, hub.en
                ));
            }
            screws.push(ScrewRow { z, hub: hub.r });
        }
        if set_screw.count >= 2 {
            let angle = set_screw.angle(bore.shape);
            if (angle - set_screw.spacing).abs() > 1e-4 {
                msg.notes.push(format!("{}: 止付螺絲夾角已對齊心軸孔平面，改為 {angle:.0}° (snapped to bore flats)", pp.role));
            }
            let sp = angle.to_radians();
            // both holes must fit side by side in a round bore (they sit on different flats otherwise)
            let min = match hole.geo {
                BoreGeo::Round { r } => 2.0 * (rs / r).asin() + 0.1 / r,
                BoreGeo::Poly { .. } => 1e-6,
            };
            if ang_dist(sp, 0.0) < min {
                return Err(format!(
                    "兩個止付螺絲孔在心軸孔處重疊，夾角需大於 {:.0}° 或縮小孔徑 (set screw holes overlap; increase spacing)",
                    min.to_degrees().ceil()
                ));
            }
            phis.push(sp);
        }

        // keep the seams of all round rings away from the holes
        let mut worst_half = screws.iter().map(|row| (rs / row.hub).asin()).fold(0.0, f64::max);
        if let BoreGeo::Round { r } = hole.geo {
            worst_half = worst_half.max((rs / r).asin());
        }
        let mut best = (f64::MIN, 0.0);
        for i in 0..720 {
            let a = i as f64 * PI / 360.0;
            let score = phis.iter().map(|&p| ang_dist(a, p).min(ang_dist(a + PI, p))).fold(f64::MAX, f64::min);
            if score > best.0 {
                best = (score, a);
            }
        }
        if best.0 - worst_half < 1f64.to_radians() {
            return Err("止付螺絲孔太大，兩孔互相重疊 (set screw holes overlap)".into());
        }
        alpha = best.1;
    }
    Ok(Layout { stacks, hole, screws, spokes, phis, alpha })
}

/// Everything but the teeth. `outlines`: what they leave of the end faces, first the outer edge and
/// then the holes; `rs`: radius of the set screws.
fn build_external(s: &mut Solid, face_width: f64, outlines: [Vec<Vec<OEdge>>; 2], layout: &Layout, rs: f64, tol: f64) {
    let alpha = layout.alpha;
    let bore = layout.hole.map(|hole| BoreFaces::new(s, hole, alpha, tol));
    let openings = bore.as_ref().map_or(Vec::new(), |b| b.openings());

    let mut screws: Vec<ScrewHole> = Vec::new();
    for row in &layout.screws {
        for &phi in &layout.phis {
            let geo = layout.hole.expect("set screws need a bore").geo;
            let flat = match geo {
                BoreGeo::Poly { n, .. } => ((phi / (2.0 * PI / n as f64)).round() as usize) % n,
                BoreGeo::Round { .. } => 0,
            };
            screws.push(screw_hole(s, phi, row.z, rs, row.hub, geo, flat, tol));
        }
    }

    // the end faces with hubs and shafts
    let mut faces = [Vec::new(), Vec::new()];
    for (((stack, mut loops), z), face) in layout.stacks.iter().zip(outlines).zip([0.0, face_width]).zip(&mut faces) {
        let drilled = |section: &Section| {
            let mut holes = Holes::default();
            for h in screws.iter().filter(|h| h.z > section.z[0] && h.z < section.z[1]) {
                holes[half_of(h.phi, alpha)].push(h.hub_loop.clone());
            }
            holes
        };
        match stack.build(s, z, &openings, drilled, alpha, tol) {
            Some(first) => loops.push(first),
            None => loops.extend(openings_at(&openings, z)),
        }
        *face = loops;
    }
    let faces = match &layout.spokes {
        Some(spokes) => spokes.build(s, [0.0, face_width], faces, tol),
        None => faces.map(|loops| vec![loops]),
    };
    for ((faces, z), up) in faces.into_iter().zip([0.0, face_width]).zip([false, true]) {
        for loops in faces {
            flat(s, z, up, loops);
        }
    }
    if let Some(bore) = bore {
        bore.build(s, screws.into_iter().map(|h| (h.phi, h.flat, h.bore_loop)).collect(), alpha, tol);
    }
}

// ---------------------------------------------------------------------------
// ring gear

fn build_ring(s: &mut Solid, g: &GearGeom, prof: &Profile, ro: f64, bolts: Option<&HoleCircle>, tol: f64) -> Result<(), String> {
    let teeth = build_teeth(s, g, prof, tol)?;
    let rims = [0.0, g.face_width].map(|z| circle_ring(s, V3::Z * z, ro, 0.0, tol));
    let rim = Cylinder { axis: V3::ZERO, r: ro, alpha: 0.0, outward: true };
    rim.between(s, &rims[0], &rims[1], Holes::default(), tol);
    let heights = [0.0, g.face_width];
    let holes = bolts.map_or(Vec::new(), |b| b.walls(s, b.count, heights, tol));
    for (i, outline) in teeth.into_iter().enumerate() {
        let mut loops = vec![rims[i].edges(), outline];
        loops.extend(openings_at(&holes, heights[i]));
        flat(s, heights[i], i == 1, loops);
    }
    Ok(())
}

// ---------------------------------------------------------------------------
// loop orientation for planar / cylindrical faces

fn signed_area(pts: &[(f64, f64)]) -> f64 {
    let Some(&(x, y)) = pts.first() else { return 0.0 };
    // seen from one of its points, so that a small hole far away from the axis keeps its area
    let near = |p: &(f64, f64)| (p.0 - x, p.1 - y);
    let double = |w: &[(f64, f64)]| {
        let ((x0, y0), (x1, y1)) = (near(&w[0]), near(&w[1]));
        x0 * y1 - x1 * y0
    };
    0.5 * pts.windows(2).map(double).sum::<f64>()
}

/// 2D coordinates of a loop in the face's parameter frame, oriented so that
/// counter-clockwise means "outer bound" for the face's outward normal.
pub fn face_frame_2d(face: &Face, pts: &[V3]) -> Vec<(f64, f64)> {
    match (&face.surface, &face.mesh) {
        (Surface::Plane { origin, normal, xdir }, _) => {
            let n = if face.same_sense { *normal } else { -*normal };
            let y = n.cross(*xdir);
            pts.iter().map(|&p| ((p - *origin).dot(*xdir), (p - *origin).dot(y))).collect()
        }
        (Surface::Cylinder { origin, axis, xdir, radius }, FaceMesh::Cyl { theta0, .. }) => {
            let ydir = axis.cross(*xdir);
            let sign = if face.same_sense { 1.0 } else { -1.0 };
            pts.iter()
                .map(|&p| {
                    let d = p - *origin;
                    let th = d.dot(ydir).atan2(d.dot(*xdir));
                    let mut u = (th - theta0).rem_euclid(2.0 * PI);
                    if u > 1.5 * PI {
                        u -= 2.0 * PI;
                    }
                    (sign * radius * u, d.dot(*axis))
                })
                .collect()
        }
        _ => pts.iter().map(|p| (p.x, p.y)).collect(),
    }
}

fn orient_loops(s: &mut Solid) {
    for fi in 0..s.faces.len() {
        if matches!(s.faces[fi].mesh, FaceMesh::Grid { .. } | FaceMesh::Done(_)) {
            continue;
        }
        for li in 0..s.faces[fi].loops.len() {
            let poly = s.loop_poly(&s.faces[fi].loops[li]);
            let pts = face_frame_2d(&s.faces[fi], &poly);
            let a = signed_area(&pts);
            let want_ccw = li == 0;
            if (a > 0.0) != want_ccw {
                let lp = &mut s.faces[fi].loops[li];
                lp.reverse();
                for e in lp.iter_mut() {
                    e.1 = !e.1;
                }
            }
        }
    }
}
