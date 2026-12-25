//! Right panel: dimension legend of the selected gear. Bottom panel: calculated results.

use super::draw2d::{paint_bevel_set, paint_end_view, paint_helix, paint_lead, paint_rack, paint_rack_set, paint_set, paint_spiral};
use super::draw2d::{coarse, paint_worm_set, threads_visible, Pen};
use super::section::{circled, paint_carrier_end, paint_carrier_section, paint_rack_section, paint_rack_side, paint_section};
use super::section::{step_key, CarrierDims, RackDims, SectionDims, Teeth};
use super::{cam, tabs, wave, App, ACCENT, ERR, WARN};
use crate::calc::{Features, GearGeom, Kind, PartPlan, Plan};
use crate::carrier::CarrierPlan;
use crate::geom::fixed;
use crate::params::*;
use crate::rack::{Bar, Step};
use crate::render::part_color;
use crate::spokes::SpokePlan;
use crate::turned::stacks;
use crate::worm::thread_line;
use eframe::egui::{self, vec2, Color32, Painter, Rect, RichText, Sense, Ui};
use std::borrow::Cow;
use std::f64::consts::{PI, TAU};

const TOOTH_FILL: Color32 = Color32::from_rgb(214, 226, 240);

/// The settings of one part of the assembly.
enum Part<'a> {
    Gear(&'a GearPart),
    Worm(&'a WormPart),
    Wheel(&'a WheelPart),
    Bevel(&'a BevelPart),
    Ring { ring: &'a RingPart, teeth: u32 },
    Rack(&'a RackPart),
    Carrier(&'a Carrier),
}

fn part<'a>(a: &'a Assembly, name: &str) -> Part<'a> {
    let gear = |g: &'a GearPart| Part::Gear(g);
    match a {
        Assembly::Single { gear: g } => gear(g),
        Assembly::Pair { pinion, gear: g, .. } => gear(if name == "pinion" { pinion } else { g }),
        Assembly::Internal { pinion, ring, .. } => {
            if name == "pinion" { gear(pinion) } else { Part::Ring { ring, teeth: ring.teeth } }
        }
        Assembly::Planetary { sun, planet, ring, carrier, .. } => match name {
            "sun" => gear(sun),
            "ring" => Part::Ring { ring, teeth: sun.teeth + 2 * planet.teeth },
            "carrier" => Part::Carrier(carrier),
            _ => gear(planet),
        },
        Assembly::RackPinion { pinion, rack, .. } => if name == "pinion" { gear(pinion) } else { Part::Rack(rack) },
        Assembly::Worm { worm, wheel, .. } => if name == "worm" { Part::Worm(worm) } else { Part::Wheel(wheel) },
        Assembly::Bevel { pinion, gear, .. } => Part::Bevel(if name == "pinion" { pinion } else { gear }),
        Assembly::RollerCam { .. } | Assembly::StrainWave { .. } | Assembly::StrainWaveLite { .. } => {
            unreachable!("they have their own legends")
        }
    }
}

impl Part<'_> {
    /// Hubs, shafts, bore and chamfers of an external gear.
    fn body(&self) -> Option<Cow<'_, GearPart>> {
        match self {
            Part::Gear(g) => Some(Cow::Borrowed(g)),
            Part::Worm(w) => Some(Cow::Owned(w.as_gear())),
            Part::Wheel(w) => Some(Cow::Owned(w.as_gear())),
            Part::Bevel(b) => Some(Cow::Owned(b.as_gear())),
            _ => None,
        }
    }
}

/// A length that can be drawn, even if the parameters are invalid.
fn size(v: f64) -> f64 {
    if v > 0.0 && v.is_finite() { v } else { 0.0 }
}

/// Diameters and lengths of a shaft.
pub(super) fn steps(shaft: &[ShaftStep]) -> Vec<(f64, f64)> {
    shaft.iter().map(|s| (size(s.diameter), size(s.length))).collect()
}

pub(super) fn bore(b: &Bore) -> Option<Bore> {
    b.enabled.then(|| Bore { size: size(b.size), depth: size(b.depth), ..b.clone() })
}

/// What the section of a part shows of its hubs, shafts, bore and set screws. `r`: its largest radius, `b`: its
/// width.
pub(super) fn body_dims(g: &GearPart, r: f64, b: f64) -> SectionDims {
    SectionDims {
        ring: false,
        teeth: Teeth::Straight,
        ra: size(r),
        rf: size(r),
        r: size(r),
        b: size(b),
        ring_outer: 0.0,
        hubs: [&g.hub_left, &g.hub_right].map(|h| h.enabled.then_some((size(h.diameter), size(h.length)))),
        shafts: [steps(&g.shaft_left), steps(&g.shaft_right)],
        bore: bore(&g.bore),
        screw: (g.set_screw.enabled && g.bore.enabled).then_some((size(g.set_screw.diameter), g.set_screw.side)),
        chamfer: g.chamfer.clone(),
        spokes: None,
    }
}

/// Sizes for the section drawing. `calc` is missing while the parameters are invalid;
/// the drawing then uses the nominal tooth height.
fn section_dims(c: &Common, part: &Part, calc: Option<&PartPlan>) -> SectionDims {
    let m = c.module;
    let spokes = calc.and_then(|p| SpokePlan::of(p).ok().flatten());
    let calc = calc.map(|p| (&p.gear, p.place.rot));
    let side = if let Part::Ring { .. } = part { -1.0 } else { 1.0 };
    // about what it would look like, if something is wrong
    let (r, own_width) = match part {
        Part::Worm(w) => (if w.pitch_diameter > 0.0 { 0.5 * w.pitch_diameter } else { 5.0 * m }, if w.length > 0.0 { w.length } else { 16.0 * m }),
        Part::Wheel(w) => (0.5 * m * w.teeth as f64, 0.0),
        Part::Bevel(b) => (0.5 * m * b.teeth as f64, 0.0),
        Part::Ring { ring, teeth } => (0.5 * m * *teeth as f64 / c.helix_angle.to_radians().cos(), ring.face_width),
        Part::Gear(g) => (0.5 * m * g.teeth as f64 / c.helix_angle.to_radians().cos(), g.face_width),
        Part::Rack(_) | Part::Carrier(_) => unreachable!("only for gears"),
    };
    let width = if own_width > 0.0 { own_width } else { c.face_width };
    let (r, ra, rf, b) = calc.map_or((r, r + side * m, r - side * 1.25 * m, width), |(g, _)| (g.r, g.ra, g.rf, g.face_width));
    let plain = GearPart { hub_left: Hub { enabled: false, ..Hub::default() }, hub_right: Hub { enabled: false, ..Hub::default() }, ..GearPart::default() };
    let mut d = body_dims(part.body().as_deref().unwrap_or(&plain), r, b);
    (d.ra, d.rf, d.spokes) = (size(ra), size(rf), spokes);
    if let Part::Ring { ring, .. } = part {
        d.ring = true;
        d.ring_outer = if ring.outer_diameter > 0.0 { ring.outer_diameter / 2.0 } else { rf + 3.0 * m };
        d.chamfer = ring.chamfer.clone();
    }
    match calc {
        Some((g, turn)) if matches!(g.kind, Kind::Worm) && threads_visible(g) => {
            // as it lies below the wheel
            let tol = coarse(g, 0.01 * m);
            let line = |at: f64| thread_line(g, at, tol).unwrap_or_default().into_iter().map(|(z, r)| (z, r, g.rf)).collect();
            d.teeth = Teeth::Threads([line(-turn), line(PI - turn)]);
        }
        Some((g, _)) => {
            if let Some(t) = g.throat() {
                d.teeth = Teeth::Throated(t.section(g.chamfer.sizes()));
            } else if let Some(b) = g.bevel() {
                d.teeth = Teeth::Conical(Box::new(b.clone()));
            }
        }
        None => {}
    }
    d
}

/// The same for a rack.
fn rack_dims(c: &Common, rack: &RackPart, calc: Option<&PartPlan>) -> RackDims {
    let m = c.module;
    let b = size(if rack.face_width > 0.0 { rack.face_width } else { c.face_width });
    if let Some(PartPlan { gear: g, features: Features::Rack(bar), .. }) = calc {
        return RackDims { ra: g.ra, rf: g.rf, b, bar: bar.clone(), chamfer: rack.chamfer.clone() };
    }
    let (ra, rf) = (c.addendum_coef * m, -c.dedendum_coef * m);
    let length = if rack.length > 0.0 { rack.length } else { rack.teeth as f64 * PI * m / c.helix_angle.to_radians().cos() };
    let bar = Bar {
        length,
        back: if rack.height > 0.0 { ra - rack.height } else { rf - 3.0 * m },
        sides: [&rack.left, &rack.right].map(Step::new),
    };
    RackDims { ra, rf, b, bar, chamfer: rack.chamfer.clone() }
}

/// The same for a planet carrier.
fn carrier_dims(spec: &GearSpec, c: &Carrier, plan: Option<&Plan>) -> CarrierDims {
    let planets: Vec<&PartPlan> = plan.map_or(Vec::new(), |p| p.parts.iter().filter(|p| p.name.starts_with("planet_")).collect());
    let mut d = CarrierDims {
        side: c.side,
        radius: size(0.5 * c.diameter),
        thickness: size(c.thickness),
        gap: size(c.gap),
        seat: c.seat,
        seat_radius: size(0.5 * c.seat_diameter),
        pin_length: size(c.pin_length),
        distance: 0.0,
        angles: Vec::new(),
        shaft: steps(&c.shaft),
        bore: bore(&c.bore),
        planet: Vec::new(),
    };
    if let (Some(CarrierPlan { place, radius, seat_radius, pin_length, distance, .. }), Some(first)) = (plan.and_then(Plan::carrier), planets.first()) {
        (d.radius, d.seat_radius, d.pin_length, d.distance) = (*radius, *seat_radius, *pin_length, *distance);
        d.angles = planets.iter().map(|p| p.place.y.atan2(p.place.x)).collect();
        if let Features::External { hubs, shafts, .. } = &first.features {
            let (g, up) = (&first.gear, first.place.z - place.z);
            let sections = stacks(hubs, shafts, g.face_width).into_iter().flatten().flat_map(|s| s.sections).map(|s| (s.r, s.z));
            d.planet = [(g.ra, [0.0, g.face_width])].into_iter().chain(sections).map(|(r, z)| (r, z.map(|z| z + up))).collect();
        }
        return d;
    }
    // something is wrong: about what it would look like
    let Assembly::Planetary { sun, planet, planet_count, .. } = &spec.assembly else { return d };
    let (m, width) = (spec.common.module, size(spec.common.face_width));
    d.distance = 0.5 * m * (sun.teeth + planet.teeth) as f64 / spec.common.helix_angle.to_radians().cos();
    if d.seat_radius == 0.0 {
        d.seat_radius = if planet.bore.enabled { 0.5 * size(planet.bore.size) } else { 1.25 * m };
    }
    if d.radius == 0.0 {
        d.radius = d.distance + d.seat_radius + 2.0 * m;
    }
    if d.pin_length == 0.0 {
        d.pin_length = d.gap + width;
    }
    d.angles = (0..(*planet_count).min(1000)).map(|i| TAU * i as f64 / *planet_count as f64).collect();
    let ends = [-c.side.sign() * d.gap, -c.side.sign() * (d.gap + width)];
    d.planet = vec![(0.5 * m * (planet.teeth + 2) as f64, [ends[0].min(ends[1]), ends[0].max(ends[1])])];
    d
}

impl App {
    pub(super) fn legend_panel(&mut self, ui: &mut Ui) {
        let tabs = tabs(self.kind());
        let (label, name) = tabs[self.sel.min(tabs.len() - 1)];
        let plan = self.plan.as_ref().ok().or(self.sketch.as_ref());
        let sketch = self.plan.is_err();
        let planned = plan.and_then(|p| p.parts.iter().find(|pp| pp.name == name));
        let calc = planned.map(|p| &p.gear);
        let c = &self.spec.common;
        let hl = self.hl.as_deref();
        let (ink, bg) = (ui.visuals().text_color(), ui.visuals().panel_fill);
        // `syms` are the symbols in the drawing: it is scrolled into view when one gets marked
        let draw = |ui: &mut Ui, h: f32, syms: &[&str], f: &dyn Fn(&Pen, Rect)| {
            let (resp, p) = ui.allocate_painter(vec2(ui.available_width(), h), Sense::hover());
            f(&pen(&p, ink, bg, hl), resp.rect);
            // the sections of a shaft belong to the drawing with the bore
            if hl.is_some_and(|s| syms.contains(&s) || s.starts_with('軸') && syms.contains(&"B")) {
                resp.scroll_to_me(None);
            }
        };

        ui.add_space(6.0);
        ui.horizontal(|ui| {
            ui.label(RichText::new("圖例").size(16.0).strong());
            ui.weak("游標移到左側欄位會標示對應尺寸");
        });
        ui.separator();

        if self.kind() == AssemblyKind::RollerCam {
            cam::legend(ui, &draw, &self.spec, plan, sketch, &self.outlines, [label, name], hl);
            return;
        }
        if matches!(self.kind(), AssemblyKind::StrainWave | AssemblyKind::StrainWaveLite) {
            wave::legend(ui, &draw, &self.spec, plan, sketch, &self.outlines, [label, name], hl);
            return;
        }
        let part = part(&self.spec.assembly, name);
        // right after a change of the type the plan is still that of the former one
        let set = plan.and_then(|p| Some((p, p.meshes.first()?)));
        if let Some((plan, mesh)) = set.filter(|s| s.1.between == "pinion-rack") {
            heading(ui, "小齒輪與齒條", "");
            let travel = plan.ratio.as_ref().map_or(0.0, |r| r.1);
            draw(ui, 172.0, &["a", "z"], &|pen, r| paint_rack_set(pen, r, &self.outlines, plan.parts[0].gear.z, mesh.center_distance, travel));
        } else if let Some((plan, mesh)) = set.filter(|s| s.1.between == "worm-wheel") {
            heading(ui, "蝸桿與蝸輪", "");
            let teeth = [0, 1].map(|i| plan.parts[i].gear.z);
            let ratio = format!("i = {}", trim(plan.ratio.as_ref().map_or(0.0, |r| r.1), 4));
            draw(ui, 190.0, &["a", "z", "i"], &|pen, r| paint_worm_set(pen, r, &self.outlines, teeth, mesh.center_distance, &ratio));
        } else if let Some((plan, mesh)) = set.filter(|s| s.0.parts[0].gear.bevel().is_some()) {
            heading(ui, "整組傘齒輪", if sketch { "(示意，參數有誤)" } else { "" });
            let ratio = format!("i = {}", trim(plan.ratio.as_ref().map_or(0.0, |r| r.1), 4));
            let angle = mesh.shaft_angle_deg.unwrap_or(90.0);
            draw(ui, 226.0, &["Σ", "z", "i"], &|pen, r| paint_bevel_set(pen, r, &self.outlines, &plan.parts, angle, &ratio));
        } else if let Some((plan, mesh)) = set {
            heading(ui, "整組齒輪", "");
            let gears = match self.kind() {
                AssemblyKind::Internal => ["pinion", "ring"],
                AssemblyKind::Planetary => ["sun", "planet_1"],
                _ => ["pinion", "gear"],
            };
            let gears = gears.map(|n| (n, plan.parts.iter().find(|p| p.name == n).map_or(0, |p| p.gear.z)));
            let mut more = Vec::new();
            if let Some((_, i)) = plan.ratio {
                more.push(("i", format!("i = {}", trim(i, 4))));
            }
            if let Assembly::Planetary { planet_count, .. } = &self.spec.assembly {
                more.push(("N", format!("N = {planet_count}")));
            }
            draw(ui, 172.0, &["a", "z", "i", "N"], &|pen, r| paint_set(pen, r, &self.outlines, gears, mesh.center_distance, &more));
        }

        let color = part_color(name, if tabs.len() == 1 { 1 } else { 2 });
        if let Part::Carrier(carrier) = part {
            if !carrier.enabled {
                heading(ui, "剖面圖", label);
                ui.weak("在左側勾選「產生行星架」後，這裡會顯示各尺寸的位置。");
                return;
            }
            let d = carrier_dims(&self.spec, carrier, plan);
            heading(ui, "剖面圖", label);
            let height = drawing_height(&d.bore, 222.0);
            draw(ui, height, &["Dc", "t", "g", "dp", "Lp", "B", "Bh"], &|pen, r| paint_carrier_section(pen, r, &d, color));
            symbol_table(ui, carrier_rows(&d), hl);
            heading(ui, "端面圖 (由左側看)", label);
            draw(ui, 176.0, &[], &|pen, r| paint_carrier_end(pen, r.shrink2(vec2(8.0, 6.0)), &d, color));
            ui.add_space(8.0);
            return;
        }
        heading(ui, "剖面圖", label);
        if let Part::Rack(rack) = part {
            let d = rack_dims(c, rack, planned);
            draw(ui, 208.0, &["b", "H", "H0", "H1", "W1", "H2", "W2", "C"], &|pen, r| paint_rack_section(pen, r, &d, color));
            if let Some(PartPlan { gear: g, features: Features::Rack(bar), .. }) = planned {
                heading(ui, "側面圖 (由左側看)", label);
                draw(ui, 100.0, &["L", "p"], &|pen, r| paint_rack_side(pen, r, g, bar, color));
            }
            symbol_table(ui, rack_rows(&d, calc), hl);
        } else {
            let d = section_dims(c, &part, planned);
            let height = drawing_height(&d.bore, if let Teeth::Conical(_) = d.teeth { 252.0 } else { 208.0 });
            let syms = ["b", "L", "d", "L1", "D1", "L2", "D2", "Do", "De", "da", "T", "B", "Bh", "s", "C", "Dn", "E", "Ta", "Oa"];
            draw(ui, height, &syms, &|pen, r| paint_section(pen, r, &d, color));
            // numbers of teeth that are still to be found are unknown while there is an error
            let automatic = self.spec.assembly.sizing().is_some_and(|s| s.mode == SizingMode::CenterDistance && !s.keep_teeth);
            let teeth = calc.map(|g| g.z).or((!automatic || matches!(part, Part::Worm(_))).then(|| teeth_of(&part)));
            if sketch && matches!(part, Part::Bevel(_)) {
                ui.weak("修正參數後，這裡會列出各尺寸。");
            } else {
                symbol_table(ui, gear_rows(&d, &part, calc, teeth), hl);
            }
        }

        // the hand of this part; the setting is that of the first one
        let hand = match calc {
            Some(g) if g.hand != 0.0 => if g.hand > 0.0 { Hand::Right } else { Hand::Left },
            _ => c.helix_hand,
        };
        match (&part, calc) {
            (Part::Worm(_), Some(g)) => {
                heading(ui, "導程角 (展開一圈螺紋)", label);
                draw(ui, 104.0, &["γ"], &|pen, r| paint_lead(pen, r, g.r, g.beta.to_degrees(), hand, TOOTH_FILL));
            }
            (Part::Worm(_), None) => {}
            (Part::Bevel(_), calc) => {
                if let Some((g, b)) = calc.and_then(|g| Some((g, g.bevel()?))) {
                    heading(ui, "齒向 (展開的節圓錐)", label);
                    let step = TAU / g.z as f64 * b.pitch.sin();
                    draw(ui, 112.0, &["β"], &|pen, r| paint_spiral(pen, r, b.toe, step, g.beta.to_degrees(), hand, TOOTH_FILL));
                }
            }
            _ => {
                let (angle, herringbone) = match (&part, calc) {
                    (Part::Wheel(_), calc) => (calc.map_or(0.0, |g| g.beta.to_degrees()), false),
                    _ => (c.helix_angle, c.herringbone),
                };
                heading(ui, if angle > 0.0 { "齒向 (外側看齒面)" } else { "齒向" }, label);
                let body = if matches!(part, Part::Rack(_)) { '條' } else { '輪' };
                draw(ui, 96.0, &["β", "γ"], &|pen, r| paint_helix(pen, r, angle, herringbone, hand, body, TOOTH_FILL));
            }
        }

        if let Some(o) = self.outlines.iter().find(|o| o.name == name && calc.is_some_and(|g| !g.is_rack())) {
            heading(ui, "端面圖 (由左側看)", label);
            let screw = !o.screws.is_empty();
            // leave room for the arrow when the set-screw leader reaches beyond the teeth
            draw(ui, 168.0, &["Na", "Wa", "R"], &|pen, r| paint_end_view(pen, r.shrink2(vec2(8.0, if screw { 14.0 } else { 6.0 })), &o.local()));
        }

        let bevel = matches!(part, Part::Bevel(_));
        heading(ui, if bevel { "基本齒條 (大端的齒形)" } else { "基本齒條 (漸開線齒形)" }, "");
        draw(ui, 112.0, &["m", "α", "ha", "hf"], &|pen, r| paint_rack(pen, r, c, TOOTH_FILL));
        ui.weak(format!(
            "m = {} mm · α = {}° · ha = {} m · hf = {} m",
            c.module, c.pressure_angle, c.addendum_coef, c.dedendum_coef
        ));
        ui.add_space(8.0);
    }

    pub(super) fn results_panel(&mut self, ui: &mut Ui) {
        ui.add_space(4.0);
        let draft = match (&self.draft, self.error()) {
            (Ok(draft), None) => draft,
            (_, e) => {
                ui.label(RichText::new("計算結果").size(15.0).strong());
                ui.colored_label(ERR, format!("✖ {}", e.unwrap_or_default()));
                return;
            }
        };
        let plan = &draft.plan;
        ui.horizontal(|ui| {
            ui.label(RichText::new("計算結果").size(15.0).strong());
            if let Some((what, v)) = &plan.ratio {
                ui.separator();
                let unit = if self.kind() == AssemblyKind::RackPinion { " mm" } else { "" };
                ui.label(RichText::new(format!("{} = {v:.4}{unit}", ratio_label(what))).strong());
            }
            ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| ui.weak("單位 mm"));
        });
        egui::ScrollArea::both().auto_shrink([false, false]).show(ui, |ui| {
            for w in &draft.msg.warnings {
                ui.colored_label(WARN, format!("⚠ {w}"));
            }
            if !cam::results(ui, plan) && !wave::results(ui, plan) {
                part_table(ui, plan);
                mesh_lines(ui, plan);
            }
            for n in &draft.msg.notes {
                ui.weak(format!("ⓘ {n}"));
            }
        });
    }
}

fn pen<'a>(p: &'a Painter, ink: Color32, bg: Color32, hl: Option<&'a str>) -> Pen<'a> {
    Pen { p, ink, bg, accent: ACCENT, hl }
}

/// The depth of a blind bore is given below the section.
pub(super) fn drawing_height(bore: &Option<Bore>, height: f32) -> f32 {
    if bore.as_ref().is_some_and(|b| b.depth > 0.0) { height + 28.0 } else { height }
}

/// Title of a drawing with the name of the gear it shows.
pub(super) fn heading(ui: &mut Ui, text: &str, gear: &str) {
    ui.add_space(5.0);
    ui.horizontal(|ui| {
        ui.label(RichText::new(text).strong());
        ui.label(RichText::new(gear).strong().color(ACCENT));
    });
}

fn teeth_of(p: &Part) -> u32 {
    match p {
        Part::Gear(g) => g.teeth,
        Part::Worm(w) => w.starts,
        Part::Wheel(w) => w.teeth,
        Part::Bevel(b) => b.teeth,
        Part::Ring { teeth, .. } => *teeth,
        Part::Rack(rack) => rack.teeth,
        Part::Carrier(_) => 0,
    }
}

/// A dimension in the table below a drawing.
pub(super) struct Row {
    /// Symbol of its input, by which it gets marked.
    key: String,
    sym: String,
    what: String,
    value: String,
}

pub(super) fn row(sym: &str, what: impl Into<String>, value: impl Into<String>) -> Row {
    Row { key: sym.into(), sym: sym.into(), what: what.into(), value: value.into() }
}

fn mm(v: f64) -> String {
    format!("{} mm", trim(v, 3))
}

/// Meaning and current value of every symbol in the section drawing.
fn gear_rows(d: &SectionDims, part: &Part, calc: Option<&GearGeom>, teeth: Option<u32>) -> Vec<Row> {
    let worm = matches!(part, Part::Worm(_));
    let bevel = matches!(part, Part::Bevel(_));
    let tips = match d.teeth {
        _ if d.ring => "齒頂圓直徑 (內孔)",
        Teeth::Throated(_) => "喉圓直徑 (中央的齒頂)",
        _ if bevel => "大端齒頂圓直徑 (外徑)",
        _ => "齒頂圓直徑 (外徑)",
    };
    let mut rows = vec![
        row("z", if worm { "頭數" } else { "齒數" }, teeth.map_or("—".into(), |z| z.to_string())),
        match part {
            Part::Worm(_) => row("L", "齒長", mm(d.b)),
            Part::Bevel(_) => row("b", "齒寬 (沿節圓錐)", mm(d.b)),
            _ => row("b", "厚度 (齒寬)", mm(d.b)),
        },
        row("d", if bevel { "大端節圓直徑" } else { "節圓直徑" }, mm(2.0 * d.r)),
        row("da", tips, mm(2.0 * d.ra)),
    ];
    if let Teeth::Conical(b) = &d.teeth {
        rows.push(row("δ", "節圓錐角 (與軸的夾角)", format!("{}°", trim(b.pitch.to_degrees(), 3))));
        rows.push(row("Re", "外錐距 (錐頂到大端)", mm(b.distance)));
        rows.push(row("T", "背面厚度 (齒根到背面)", mm(b.back)));
        rows.push(row("A", "安裝距離 (錐頂到背面)", mm(b.apex)));
    }
    if d.ring {
        rows.push(row("Do", "外徑", mm(2.0 * d.ring_outer)));
    }
    if let Some(t) = calc.and_then(GearGeom::throat) {
        rows.push(row("De", "外徑", mm(2.0 * t.outer())));
    }
    if let Some(g) = calc.filter(|_| worm) {
        rows.push(row("γ", "導程角", format!("{}°", trim(90.0 - g.beta.to_degrees(), 3))));
    }
    for (i, side) in ["左", "右"].into_iter().enumerate() {
        if let Some((dia, length)) = d.hubs[i] {
            rows.push(row(["D1", "D2"][i], format!("{side}肩部直徑"), mm(dia)));
            rows.push(row(["L1", "L2"][i], format!("{side}肩部厚度"), mm(length)));
        }
        rows.extend(shaft_rows(side, &format!("{side}軸"), &d.shafts[i]));
    }
    rows.extend(bore_rows(&d.bore, "心軸孔"));
    if let Some((s, _)) = d.screw {
        rows.push(row("s", "徑向止付螺絲孔徑", mm(s)));
    }
    if let Some(s) = &d.spokes {
        rows.push(row("Na", "輪輻數量", s.count.to_string()));
        rows.push(row("Wa", "輪輻寬度", mm(s.width)));
        rows.push(row("Ta", "輪輻厚度", mm(s.thickness())));
        let offset = s.offset(d.b);
        match s.recessed {
            [false, false] => {}
            [true, false] => rows.push(row("Oa", "輪輻位置", format!("貼上面 (右)，偏移 {}", mm(offset)))),
            [false, true] => rows.push(row("Oa", "輪輻位置", format!("貼下面 (左)，偏移 {}", mm(offset)))),
            _ if offset.abs() < 1e-6 => rows.push(row("Oa", "輪輻位置", "置中")),
            _ => rows.push(row("Oa", "輪輻位置", format!("偏移 {}", mm(offset)))),
        }
        rows.push(row("Dn", "輪轂直徑", mm(2.0 * s.inner)));
        rows.push(row("E", "輪緣厚度 (齒根到輪輻)", mm(s.rim)));
        rows.push(row("R", "輪輻圓角", mm(s.fillet)));
    }
    rows.extend(chamfer_row(&d.chamfer));
    rows
}

/// `shaft`: name for the keys, `zh`: for people.
pub(super) fn shaft_rows(shaft: &str, zh: &str, steps: &[(f64, f64)]) -> Vec<Row> {
    let row = |(i, (dia, length)): (usize, &(f64, f64))| Row {
        key: step_key(shaft, i),
        sym: circled(i),
        what: format!("{zh}第 {} 段", i + 1),
        value: format!("Ø{} × {} mm", trim(*dia, 3), trim(*length, 3)),
    };
    steps.iter().enumerate().map(row).collect()
}

pub(super) fn bore_rows(bore: &Option<Bore>, zh: &str) -> Vec<Row> {
    let Some(b) = bore else { return Vec::new() };
    let what = match b.shape {
        BoreShape::Round => "圓形，直徑",
        BoreShape::Square => "方形，對邊寬",
        BoreShape::Hex => "六角形，對邊寬",
    };
    let mut rows = vec![row("B", format!("{zh} ({what})"), mm(b.size))];
    if b.depth > 0.0 {
        let end = if b.side == Side::Left { "左" } else { "右" };
        rows.push(row("Bh", format!("盲孔深度 (由{end}端)"), mm(b.depth)));
    }
    rows
}

fn chamfer_row(c: &Chamfer) -> Option<Row> {
    let what = match (c.edges, c.left, c.right) {
        (_, false, false) => return None,
        (ChamferEdges::Tip, true, true) => "齒頂導角 (左右兩面)",
        (ChamferEdges::Tip, true, _) => "齒頂導角 (左面)",
        (ChamferEdges::Tip, ..) => "齒頂導角 (右面)",
        (ChamferEdges::Profile, true, true) => "整圈齒形導角 (左右兩面)",
        (ChamferEdges::Profile, true, _) => "整圈齒形導角 (左面)",
        (ChamferEdges::Profile, ..) => "整圈齒形導角 (右面)",
    };
    Some(row("C", what, format!("{} mm × 45°", trim(c.size, 3))))
}

fn carrier_rows(d: &CarrierDims) -> Vec<Row> {
    let mut rows = vec![
        row("N", "行星輪數量", d.angles.len().to_string()),
        row("Dc", "盤徑", mm(2.0 * d.radius)),
        row("t", "盤厚", mm(d.thickness)),
        row("g", "行星輪到盤的間隙", mm(d.gap)),
        row("a", "行星輪軸到中心 (中心距)", mm(d.distance)),
    ];
    if d.seat == Seat::Pin {
        rows.push(row("dp", "軸銷直徑", mm(2.0 * d.seat_radius)));
        rows.push(row("Lp", "軸銷長度", mm(d.pin_length)));
    } else {
        rows.push(row("dp", "行星輪軸孔直徑", mm(2.0 * d.seat_radius)));
    }
    rows.extend(shaft_rows("架", "軸", &d.shaft));
    rows.extend(bore_rows(&d.bore, "中心孔"));
    rows
}

fn rack_rows(d: &RackDims, calc: Option<&GearGeom>) -> Vec<Row> {
    let mut rows = Vec::new();
    if let Some(g) = calc {
        rows.push(row("z", "完整齒數", g.z.to_string()));
        rows.push(row("p", "齒距", format!("{} mm", trim(PI * g.mt, 4))));
    }
    rows.push(row("L", "長度", mm(d.bar.length)));
    rows.push(row("b", "厚度 (齒寬)", mm(d.b)));
    rows.push(row("H", "總高 (底面到齒頂)", mm(d.height())));
    rows.push(row("H0", "節線高 (底面到節線)", mm(-d.bar.back)));
    for (i, side) in ["左側", "右側"].into_iter().enumerate() {
        if let Some(step) = d.bar.sides[i] {
            let names = if step.out > 0.0 { ["肩部高度", "肩部凸出"] } else { ["凹入高度", "凹入深度"] };
            rows.push(row(["H1", "H2"][i], format!("{side}{}", names[0]), mm(step.height)));
            rows.push(row(["W1", "W2"][i], format!("{side}{}", names[1]), mm(step.out.abs())));
        }
    }
    rows.extend(chamfer_row(&d.chamfer));
    rows
}

pub(super) fn symbol_table(ui: &mut Ui, rows: Vec<Row>, hl: Option<&str>) {
    egui::Grid::new("symbols").num_columns(3).striped(true).min_row_height(15.0).spacing([12.0, 1.0]).show(ui, |ui| {
        for row in rows {
            let lit = hl == Some(&row.key);
            let style = |t: RichText| if lit { t.strong().background_color(Color32::from_rgb(255, 232, 150)) } else { t };
            ui.label(style(RichText::new(row.sym).color(ACCENT)));
            ui.label(style(RichText::new(row.what)));
            ui.label(style(RichText::new(row.value)));
            ui.end_row();
        }
    });
}

/// Number with at most `digits` decimals and no trailing zeros.
pub(super) fn trim(v: f64, digits: usize) -> String {
    let text = fixed(v, digits);
    // the zeros at the end of a whole number belong to it
    if text.contains('.') { text.trim_end_matches('0').trim_end_matches('.').to_string() } else { text }
}

#[cfg(test)]
#[test]
fn only_decimals_lose_their_zeros() {
    let text = [(10.0, 0), (30.0, 1), (100.0, 3), (2.5, 3), (0.0, 0), (0.0, 2), (-0.001, 2), (1e6, 0), (9.96, 1)].map(|(v, digits)| trim(v, digits));
    assert_eq!(text, ["10", "30", "100", "2.5", "0", "0", "0", "1000000", "10"]);
}

/// Sizes of bevel gears. All diameters are those of the large end.
fn bevel_table(ui: &mut Ui, plan: &Plan) {
    egui::Grid::new("parts").striped(true).min_row_height(15.0).spacing([16.0, 2.0]).show(ui, |ui| {
        let head = ["零件", "齒數 z", "轉位 x", "節圓 d", "齒頂圓 da", "齒根圓 df", "節錐角 δ", "頂錐角 δa", "根錐角 δf", "安裝距離 A"];
        let spiral = plan.parts.iter().any(|p| p.gear.beta > 0.0);
        for h in head.into_iter().chain(spiral.then_some("旋向")) {
            ui.label(RichText::new(h).strong());
        }
        ui.end_row();
        for p in &plan.parts {
            let g = &p.gear;
            let Some(b) = g.bevel() else { continue };
            ui.label(&p.role);
            ui.label(g.z.to_string());
            ui.label(trim(g.shift(), 4));
            for r in [g.r, g.ra, g.rf] {
                ui.label(format!("{:.3}", 2.0 * r));
            }
            for angle in [b.pitch, b.tip_angle(), b.root_angle()] {
                ui.label(format!("{:.3}°", angle.to_degrees()));
            }
            ui.label(format!("{:.3}", b.apex));
            if spiral {
                ui.label(if g.hand > 0.0 { "右旋" } else { "左旋" });
            }
            ui.end_row();
        }
    });
}

fn part_table(ui: &mut Ui, plan: &Plan) {
    if plan.parts[0].gear.bevel().is_some() {
        bevel_table(ui, plan);
        return;
    }
    let helical = plan.parts.iter().any(|p| p.gear.beta > 0.0);
    egui::Grid::new("parts").striped(true).min_row_height(15.0).spacing([16.0, 2.0]).show(ui, |ui| {
        let head = ["零件", "齒數 z", "轉位 x", "厚度 b", "節圓 d", "齒頂圓 da", "齒根圓 df", "基圓 db"];
        for h in head.into_iter().chain(helical.then_some("旋向")) {
            ui.label(RichText::new(h).strong());
        }
        ui.end_row();
        let planets = plan.parts.iter().filter(|p| p.name.starts_with("planet_")).count();
        for p in &plan.parts {
            let role = match p.name.strip_prefix("planet_") {
                Some("1") => format!("行星輪 × {planets}"),
                Some(_) => continue,
                None => p.role.clone(),
            };
            let g = &p.gear;
            ui.label(role);
            ui.label(g.z.to_string());
            ui.label(if g.is_rack() || matches!(g.kind, Kind::Worm) { "—".into() } else { trim(g.shift(), 4) });
            ui.label(trim(g.face_width, 3));
            for r in [g.r, g.ra, g.rf, g.rb] {
                ui.label(if g.is_rack() { "—".into() } else { format!("{:.3}", 2.0 * r) });
            }
            if helical {
                let (a, b) = if g.hand > 0.0 { ("右旋", "左旋") } else { ("左旋", "右旋") };
                ui.label(if g.herringbone { format!("左半{a}／右半{b}") } else { a.into() });
            }
            ui.end_row();
        }
    });
}

fn mesh_lines(ui: &mut Ui, plan: &Plan) {
    ui.add_space(3.0);
    if let [_, PartPlan { gear: g, features: Features::Rack(bar), .. }] = &plan.parts[..] {
        let distance = plan.meshes[0].center_distance;
        ui.label(format!(
            "齒條：長度 L = {} · 齒距 p = {} · 總高 H = {} · 齒高 {} · 節線高 H0 = {} · 小齒輪軸心到底面 {}",
            trim(bar.length, 3),
            trim(PI * g.mt, 4),
            trim(g.ra - bar.back, 3),
            trim(g.ra - g.rf, 3),
            trim(-bar.back, 3),
            trim(distance - bar.back, 4)
        ));
    }
    if let [PartPlan { gear: worm, .. }, PartPlan { gear: wheel, .. }] = &plan.parts[..]
        && let Kind::Worm = worm.kind
    {
        let pitch = PI * wheel.mt;
        ui.label(format!(
            "蝸桿：導程角 γ = {:.3}° · 軸向齒距 {} · 導程 {} · 齒長 L = {}",
            90.0 - worm.beta.to_degrees(),
            trim(pitch, 4),
            trim(worm.z as f64 * pitch, 4),
            trim(worm.face_width, 3)
        ));
        if let Some(t) = wheel.throat() {
            ui.label(format!("蝸輪：喉形 · 喉圓 Ø{} · 外徑 Ø{}", trim(2.0 * wheel.ra, 3), trim(2.0 * t.outer(), 3)));
        }
    }
    for m in &plan.meshes {
        if let (Some(b), Some(angle)) = (plan.parts[0].gear.bevel(), m.shaft_angle_deg) {
            let lengthwise = if m.overlap_ratio > 0.0 { format!(" · 縱向重疊比 εβ = {:.2}", m.overlap_ratio) } else { String::new() };
            ui.label(format!(
                "{}：軸角 Σ = {}° · 接觸比 ε = {:.2}{lengthwise}",
                m.label_zh(),
                trim(angle, 4),
                m.transverse_contact_ratio
            ));
            ui.label(format!(
                "外錐距 Re = {:.3} · 齒寬 b = {} (Re 的 {:.0}%) · 小端模數 {}",
                b.distance,
                trim(plan.parts[0].gear.face_width, 3),
                100.0 * (1.0 - b.toe),
                trim(b.toe * plan.parts[0].gear.mn, 4)
            ));
            let bodies = plan.parts.iter().filter_map(|p| {
                let b = p.gear.bevel()?;
                Some(format!("{}背面厚度 {}、全長 {}", p.role, trim(b.back, 3), trim(b.length, 3)))
            });
            ui.label(format!("{} (不含肩部)", bodies.collect::<Vec<_>>().join(" · ")));
            continue;
        }
        let axial = if m.overlap_ratio > 0.0 { format!(" · 軸向重疊比 εβ = {:.2}", m.overlap_ratio) } else { String::new() };
        let turns = if m.interference.is_some_and(|d| d <= 1e-3 * plan.parts[0].gear.mn) { " · ✔ 轉動無干涉" } else { "" };
        let [angle, contact] = if m.between == "worm-wheel" { ["軸向壓力角", "接觸比 ε"] } else { ["嚙合壓力角", "端面接觸比 εα"] };
        ui.label(format!(
            "{}：中心距 a = {:.4} · {angle} {:.2}° · {contact} = {:.2}{axial}{turns}",
            m.label_zh(),
            m.center_distance,
            m.working_pressure_angle_deg,
            m.transverse_contact_ratio
        ));
    }
    if let Some(c) = plan.carrier() {
        let shaft: f64 = c.shaft.iter().map(|s| s.length).sum();
        let seats = if c.seat == Seat::Pin {
            format!("軸銷 {} × Ø{}，長 {}", c.seats.len(), trim(2.0 * c.seat_radius, 3), trim(c.pin_length, 3))
        } else {
            format!("孔 {} × Ø{}", c.seats.len(), trim(2.0 * c.seat_radius, 3))
        };
        ui.label(format!(
            "行星架：盤 Ø{} × {} · {seats} · 位置圓 Ø{} · 軸長 {} · 全長 {}",
            trim(2.0 * c.radius, 3),
            trim(c.thickness, 3),
            trim(2.0 * c.distance, 4),
            trim(shaft, 3),
            trim(c.pin_length + c.thickness + shaft, 3)
        ));
    }
    let angles: Vec<String> = plan
        .parts
        .iter()
        .filter(|p| p.name.starts_with("planet_"))
        .map(|p| format!("{}°", trim(p.place.y.atan2(p.place.x).to_degrees().rem_euclid(360.0), 3)))
        .collect();
    if !angles.is_empty() {
        ui.label(format!("行星輪位置角：{}", angles.join("、")));
    }
    if let Some(g) = plan.parts.first().map(|p| &p.gear).filter(|g| g.beta > 0.0 && !matches!(g.kind, Kind::Worm)) {
        ui.label(format!("端面模數 mt = {:.4} · 端面壓力角 αt = {:.3}°", g.mt, g.alpha_t.to_degrees()));
    }
}

fn ratio_label(what: &str) -> &str {
    match what {
        "gear/pinion" => "傳動比 (大齒輪 / 小齒輪)",
        "ring/pinion" => "傳動比 (內齒輪 / 小齒輪)",
        "rack travel per pinion turn [mm]" => "小齒輪每轉一圈的齒條行程",
        "wheel/worm" => "減速比 (蝸輪齒數 / 蝸桿頭數)",
        "cam/disc" => "減速比 (滾子數 / 凸輪頭數)",
        _ if what.starts_with("wave generator") => "減速比 (波產生器輸入、柔輪輸出、剛輪固定，轉向相反)",
        _ if what.starts_with("arm") => "減速比 (轉臂輸入、柔輪輸出、剛輪固定，轉向相反)",
        _ => "減速比 (太陽輪輸入、行星架輸出、內齒輪固定)",
    }
}
