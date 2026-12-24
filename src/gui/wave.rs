//! The page of strain wave gears: inputs, drawings with their dimensions and results.

use super::cam::{body_rows, hub_dimensions, span, Draw};
use super::draw2d::{arrow_head, around, bore_pts, fan, fill_polygon, hatch_polygon, leader, mix, paint_end_view, paint_outlines, paint_strip, radius, Outline, Pen, HILITE, WHITE};
use super::editor::{auto_field, body_editor, bolt_fields, bore_reach, bore_rows, field, fit_bolts, fit_bore, mark, mm, module_field, named, picture_button, round_to, shaft_rows, Context, Hl};
use super::legend::{body_dims, bore, drawing_height, heading, row, steps, symbol_table, trim, Row};
use super::section::{hubs_and_shafts, is_blind, shaft_blocks, step_key, Block, Ruler, SectionDims, Turned, EDGE, LABELLED};
use super::{arm, App, ACCENT};
use crate::calc::{Features, GearGeom, Plan};
use crate::geom::*;
use crate::oval::{Corner, Oval, Way};
use crate::params::*;
use crate::profile::tooth_line;
use crate::render::part_color;
use crate::strain_wave::{standard_name, Bearing, BearingPart, CircularTeeth, Cup, FlexTeeth, ShoulderPlan, WaveMesh};
use crate::turned::{middle_of, wall, HoleCircle};
use eframe::egui::{self, pos2, vec2, Align2, Color32, DragValue, Painter, Pos2, Rect, RichText, Shape, Stroke, Ui, Vec2};
use std::f64::consts::{FRAC_PI_2, PI, TAU};

/// All parts of a strain wave gear.
#[derive(Clone, Copy)]
pub(super) struct Set<'a> {
    pub flex: &'a GearGeom,
    teeth: &'a FlexTeeth,
    pub cup: &'a Cup,
    ring: &'a GearGeom,
    circular: &'a CircularTeeth,
    /// Outer radius of the circular spline and its holes.
    outer: f64,
    bolts: Option<HoleCircle>,
    /// What bends the flexspline: the elliptical wave generator or the arm with two bearings.
    pub driven: &'a GearGeom,
    /// Its height in the assembly.
    pub from: f64,
    /// Shape of the bent flexspline.
    pub oval: &'a Oval,
    pub bearing: Option<&'a Bearing>,
    mesh: &'a WaveMesh,
}

impl Set<'_> {
    pub fn of(plan: &Plan) -> Option<Set<'_>> {
        let [flex, ring, driven] = &plan.parts[..] else { return None };
        let (Features::Cup(cup), Features::Ring { outer_radius, bolts }) = (&flex.features, &ring.features) else { return None };
        Some(Set {
            flex: &flex.gear,
            teeth: &flex.gear.flex()?.teeth,
            cup,
            ring: &ring.gear,
            circular: ring.gear.circular()?,
            outer: *outer_radius,
            bolts: *bolts,
            driven: &driven.gear,
            from: driven.place.z,
            oval: flex.gear.flex()?.oval.as_ref()?,
            bearing: plan.bearing.as_ref(),
            mesh: plan.meshes.first()?.wave.as_ref()?,
        })
    }

    fn ratio(&self) -> f64 {
        0.5 * self.flex.z as f64
    }

    /// Thickness of the flexspline below its teeth.
    fn rim(&self) -> f64 {
        self.cup.root - self.cup.inner
    }

    /// Whether two ordinary bearings bend the flexspline.
    fn simple(&self) -> bool {
        self.driven.arm().is_some()
    }
}

// ---------------------------------------------------------------------------
// inputs

/// Section of a cup, a hat or a tube, whose open end is on the left.
fn paint_bottom_icon(p: &Painter, c: Pos2, bottom: FlexBottom, ink: Color32) {
    let line = |points: &[(f32, f32)], width: f32| {
        for side in [1.0, -1.0] {
            p.add(Shape::line(points.iter().map(|(x, y)| c + vec2(*x, side * y)).collect(), Stroke::new(width, ink)));
        }
    };
    line(&[(-10.0, 7.5), (-5.0, 7.5)], 3.0);
    match bottom {
        FlexBottom::Cup => {
            line(&[(-10.0, 7.0), (6.0, 7.0), (8.0, 5.0), (8.0, 0.0)], 1.4);
            line(&[(8.0, 4.0), (8.0, 0.0)], 3.4);
        }
        FlexBottom::Hat => {
            line(&[(-10.0, 5.5), (5.0, 5.5), (7.0, 7.0), (7.0, 11.0)], 1.4);
            line(&[(7.0, 8.5), (7.0, 11.5)], 3.4);
        }
        FlexBottom::None => line(&[(-10.0, 7.0), (10.0, 7.0)], 1.4),
    }
}

/// One tooth.
fn paint_form_icon(p: &Painter, c: Pos2, form: WaveForm, ink: Color32) {
    let half = |t: f32| match form {
        // from the root (0) to the tip (1)
        WaveForm::S => 3.4 + 5.6 * (0.5 + 0.5 * (std::f32::consts::PI * t).cos()) - 1.2 * t,
        WaveForm::Involute => 8.0 - 3.6 * t - 1.4 * t * t,
    };
    let side = |sign: f32| (0..=10).map(move |i| i as f32 / 10.0).map(move |t| c + vec2(sign * half(t), 7.0 - 14.0 * t));
    let mut points = vec![c + vec2(-12.0, 7.0)];
    points.extend(side(-1.0));
    points.extend(side(1.0).collect::<Vec<_>>().into_iter().rev());
    points.push(c + vec2(12.0, 7.0));
    p.add(Shape::line(points, Stroke::new(1.6, ink)));
}

impl App {
    /// Numbers of teeth, their size and their shape.
    pub(super) fn wave_ui(&mut self, ui: &mut Ui) {
        let set = self.plan.as_ref().ok().and_then(Set::of);
        let hl = &mut self.hl;
        let (Assembly::StrainWave { profile, flexspline, .. } | Assembly::StrainWaveLite { profile, flexspline, .. }) = &mut self.spec.assembly
        else {
            return;
        };
        let c = &mut self.spec.common;
        ui.horizontal(|ui| {
            ui.label("齒形");
            for (form, label, hint) in [
                (WaveForm::S, "S 形", "依波產生器的運動推算的齒形，同時嚙合的齒最多"),
                (WaveForm::Involute, "漸開線", "柔輪用一般的漸開線滾刀就能加工，同時嚙合的齒較少"),
            ] {
                let draw = |p: &Painter, at, ink| paint_form_icon(p, at, form, ink);
                let r = picture_button(ui, label, label, 104.0, 20.0, profile.form == form, &draw).on_hover_text(hint);
                mark(hl, "ha", &r);
                if r.clicked() {
                    profile.form = form;
                }
            }
        });
        ui.add_space(2.0);
        egui::Grid::new("wave").num_columns(4).spacing([8.0, 5.0]).show(ui, |ui| {
            field(ui, hl, "z1", "柔輪齒數 z1", DragValue::new(&mut flexspline.teeth).range(limits::FLEX_TEETH).speed(0.2))
                .on_hover_text("減速比 = z1 / 2。奇數也可以。剛輪固定多 2 齒");
            field(ui, hl, "b", "齒寬 b", mm(&mut c.face_width, limits::FACE_WIDTH, 0.1)).on_hover_text("柔輪齒的長度，通常是節圓直徑的 0.1 ~ 0.25 倍");
            ui.end_row();
            module_field(ui, hl, &mut c.module, "柔輪節圓直徑 d = z1 × m");
            field(ui, hl, "j", "背隙 j", mm(&mut c.backlash, 0.0..=c.module, 0.001)).on_hover_text("節圓上的背隙，柔輪與剛輪各減薄一半。0 = 齒面剛好互相接觸");
            ui.end_row();
            if profile.form == WaveForm::Involute {
                field(ui, hl, "α", "壓力角 α", DragValue::new(&mut c.pressure_angle).range(limits::PRESSURE_ANGLE).speed(0.1).suffix(" °"))
                    .on_hover_text("較小的壓力角 (15° ~ 20°) 有較多齒同時嚙合");
                ui.end_row();
            }
        });
        egui::CollapsingHeader::new("進階：齒高、變形量與圓角係數").default_open(false).show(ui, |ui| {
            egui::Grid::new("teeth").num_columns(2).spacing([14.0, 6.0]).show(ui, |ui| {
                field(ui, hl, "ha", "齒冠係數 ha*", DragValue::new(&mut profile.addendum).range(limits::WAVE_ADDENDUM).speed(0.005))
                    .on_hover_text("節圓以上的齒高 / 模數，兩個齒輪相同。越高同時嚙合的齒越多，但在短軸處兩邊的齒頂必須能互相通過");
                ui.end_row();
                field(ui, hl, "c", "頂隙係數 c*", DragValue::new(&mut profile.clearance).range(limits::WAVE_CLEARANCE).speed(0.005))
                    .on_hover_text("齒頂到另一個齒輪齒根的距離 / 模數");
                ui.end_row();
                field(ui, hl, "w", "變形係數 w*", DragValue::new(&mut profile.deflection).range(limits::DEFLECTION).speed(0.005))
                    .on_hover_text("在長軸處把柔輪往外推的距離 / 模數。1 = 剛好等於兩節圓半徑的差");
                ui.end_row();
                field(ui, hl, "rho", "齒根圓角係數 ρ*", DragValue::new(&mut profile.root_fillet).range(limits::ROOT_FILLET).speed(0.005))
                    .on_hover_text("柔輪齒根圓角半徑 / 模數。剛輪的齒根圓角自動決定");
                ui.end_row();
            });
            if ui.small_button("恢復預設值 (0.7 / 0.2 / 1.0 / 0.3)").clicked() {
                *profile = WaveProfile { form: profile.form, ..Default::default() };
            }
        });
        if let Some(s) = set {
            let text = format!(
                "→ 減速比 {} · 剛輪 {} 齒 · 柔輪節圓直徑 {} mm\n→ {}每轉一圈，柔輪反方向轉 {}°",
                trim(s.ratio(), 4),
                s.ring.z,
                trim(2.0 * s.flex.r, 3),
                if s.simple() { "轉臂" } else { "波產生器" },
                trim(360.0 / s.ratio(), 4)
            );
            ui.label(RichText::new(text).color(ACCENT));
            if s.simple() {
                ui.weak("柔輪只被兩個軸承撐在兩處：便宜、容易製作，但能承受的扭矩和剛性比橢圓波產生器小");
            }
        }
    }
}

pub(super) fn flex_editor(ui: &mut Ui, hl: &mut Hl, f: &mut Flexspline, plan: Option<&Plan>, cx: &Context) {
    let set = plan.and_then(Set::of);
    let cup = set.map(|s| s.cup);
    let flange = cup.and_then(|c| c.flange);
    ui.horizontal(|ui| {
        ui.label("形狀");
        for (bottom, label, hint) in [
            (FlexBottom::Cup, "杯形", "最常用：薄底的中間較厚，輸出端鎖在上面或直接做成軸"),
            (FlexBottom::Hat, "禮帽形", "底部向外翻成帽緣，中間全空，可以穿過空心軸或線路"),
            (FlexBottom::None, "筒形", "兩端都是開口，沒有底"),
        ] {
            let draw = |p: &Painter, at, ink| paint_bottom_icon(p, at, bottom, ink);
            let r = picture_button(ui, label, label, 92.0, 20.0, f.bottom == bottom, &draw).on_hover_text(hint);
            mark(hl, "L", &r);
            if r.clicked() && f.bottom != bottom {
                f.bottom = bottom;
                // the same number would mean something else
                (f.flange_diameter, f.flange_thickness, f.bolts.circle_diameter) = (0.0, 0.0, 0.0);
                let Shoulder { enabled, spacer: Spacer { enabled: raised, .. }, .. } = f.shoulder;
                f.shoulder = Shoulder { enabled, spacer: Spacer { enabled: raised, ..Default::default() }, ..Default::default() };
            }
        }
    });
    let mut line = |ui: &mut Ui, sym: &str, label: &str, v: &mut f64, present: Option<f64>, hint: &str| {
        ui.horizontal(|ui| auto_field(ui, hl, sym, &format!("{label} {sym}"), v, present, hint));
    };
    line(ui, "Di", "內徑", &mut f.inner_diameter, cup.map(|c| 2.0 * c.inner), "裝軸承的孔，變形前的圓形尺寸。自動：齒根下面留節圓直徑的 1/80");
    line(ui, "t", "筒壁厚度", &mut f.wall_thickness, cup.map(|c| c.outer - c.inner), "齒後面的薄壁，要比齒根下面薄。自動：齒根下面厚度的 65%");
    line(ui, "L", "長度", &mut f.length, cup.map(|c| c.length), "開口端到底面。自動：節圓直徑的 0.8 倍，裡面的零件需要時更長。越短，筒壁的應力越大");
    if f.bottom == FlexBottom::None {
        return;
    }
    let hat = f.bottom == FlexBottom::Hat;
    line(ui, "tb", "底厚", &mut f.bottom_thickness, cup.map(|c| c.thickness), "底部薄的部分。自動：和齒根下面一樣厚");
    line(ui, "R", "底部圓角", &mut f.fillet, cup.map(|c| c.fillet), "筒壁與底部之間的內側圓角。自動：節圓直徑的 3%");
    let [diameter, thickness] = if hat { ["帽緣外徑", "帽緣厚度"] } else { ["凸台直徑", "凸台厚度"] };
    line(ui, "Df", diameter, &mut f.flange_diameter, flange.map(|f| 2.0 * f.r[1]), "底部較厚的部分的直徑");
    line(ui, "Tf", thickness, &mut f.flange_thickness, flange.map(|f| f.thickness), "底部較厚的部分。和底厚相同 = 平的底");
    if hat {
        line(ui, "Wf", "帽緣寬度", &mut f.flange_width, flange.map(|f| f.r[1] - f.r[0]), "較厚的外環，由內緣到外緣");
    }

    let gap = wall(cx.pp.map_or(1.0, |p| p.gear.mn));
    let body = GearPart { bore: f.bore.clone(), shaft_right: f.shaft.clone(), ..Default::default() };
    ui.horizontal(|ui| {
        let hint = if hat { "帽緣外側凸出的圓環，外圓用來裝軸承" } else { "底部外側 (輸出端) 凸出的圓柱，外圓用來裝軸承" };
        let r = ui.checkbox(&mut f.shoulder.enabled, RichText::new("肩部").strong()).on_hover_text(hint);
        mark(hl, "D2", &r);
        let r = ui.checkbox(&mut f.bolts.enabled, RichText::new("螺栓孔").strong()).on_hover_text("底部較厚的部分的一圈貫穿孔，用來鎖輸出端。有肩部時，放得下就穿過肩部");
        mark(hl, "dh", &r);
        if let (true, Some(c)) = (r.changed(), cup) {
            let free = if hat { 0.12 * 2.0 * c.root } else { c.inner - c.fillet - middle_of(&body) };
            fit_bolts(&mut f.bolts, free - 4.0 * gap);
        }
        if hat {
            return;
        }
        // what stands on the bottom or goes through it
        let radius = flange.map_or(10.0, |f| f.r[1]);
        let r = ui.checkbox(&mut f.bore.enabled, RichText::new("心軸孔").strong()).on_hover_text("底部中間的孔，有輸出軸時也穿過軸");
        mark(hl, "B", &r);
        if r.changed() && f.bore.enabled {
            fit_bore(&mut f.bore, f.shaft.iter().map(|s| 0.5 * s.diameter).fold(0.8 * radius, f64::min), 0.1);
        }
        let mut on = !f.shaft.is_empty();
        let r = ui.checkbox(&mut on, RichText::new("輸出軸").strong()).on_hover_text("底部外側和柔輪一體的軸，可以有任意多段，每一段都有自己的直徑與長度");
        mark(hl, &step_key("柔", 0), &r);
        if r.changed() {
            f.shaft.clear();
            if on {
                let step = if radius < 8.0 { 0.1 } else { 0.5 };
                f.shaft.push(ShaftStep { diameter: round_to(bore_reach(&f.bore) + 0.8 * radius, step).max(step), length: round_to(radius, step).max(step) });
            }
        }
    });
    if f.shoulder.enabled {
        shoulder_fields(ui, hl, &mut f.shoulder, cup.and_then(|c| c.shoulder));
    }
    if f.bolts.enabled {
        let present = cup.and_then(|c| c.bolts).map(|b| 2.0 * b.circle);
        bolt_fields(ui, hl, &mut f.bolts, present, if hat { "自動：帽緣寬度的正中間" } else { "自動：心軸孔或輸出軸與肩部 (或凸台) 外緣的正中間" });
    }
    if hat {
        return;
    }
    egui::Grid::new("features").num_columns(2).spacing([10.0, 5.0]).show(ui, |ui| {
        if f.bore.enabled {
            let shoulder = cup.and_then(|c| c.shoulder).map_or(0.0, |s| s.length + s.spacer.map_or(0.0, |s| s[1]));
            let length = flange.map_or(3.0, |f| f.thickness) + shoulder + f.shaft.iter().map(|s| s.length).sum::<f64>();
            bore_rows(ui, hl, "心軸孔", &mut f.bore, length, Side::Right);
        }
        let inside = if f.bore.enabled { bore_reach(&f.bore) + gap } else { 0.0 };
        shaft_rows(ui, hl, "柔", "輸出軸", &mut f.shaft, inside);
    });
}

/// Dimensions of the shoulder on the output side, which follow from the bearing on it.
fn shoulder_fields(ui: &mut Ui, hl: &mut Hl, s: &mut Shoulder, present: Option<ShoulderPlan>) {
    let auto = s.diameter == 0.0 && s.length == 0.0;
    // a longer or a shorter shoulder is no longer that of the bearing
    let bearing = present.filter(|p| p.bearing.is_some_and(|b| (b[0] - 2.0 * p.r).abs() < 1e-6 && (b[2] - p.length).abs() < 1e-6)).and_then(|p| p.bearing);
    let fits = |b: &[f64; 3]| present.is_none_or(|p| (p.range[0]..=p.range[1]).contains(&b[0]));
    if let Some([hole, _, width]) = arm::standard_choice(ui, "裝軸承", auto, bearing, fits) {
        (s.diameter, s.length) = (hole, width);
        (s.spacer.diameter, s.spacer.height) = (0.0, 0.0);
    }
    let mut line = |ui: &mut Ui, sym: &str, label: &str, v: &mut f64, present: Option<f64>, hint: &str| {
        ui.horizontal(|ui| auto_field(ui, hl, sym, &format!("{label} {sym}"), v, present, hint));
    };
    let ring = present.and_then(|p| p.spacer);
    line(ui, "D2", "肩部直徑", &mut s.diameter, present.map(|p| 2.0 * p.r), "等於軸承的內徑，配合的鬆緊請自行加減。自動：放得下的最大標準軸承");
    line(ui, "L2", "肩部長度", &mut s.length, present.map(|p| p.length), "不含墊高圈。自動：和軸承一樣寬");
    let r = ui.checkbox(&mut s.spacer.enabled, RichText::new("墊高圈").strong());
    let r = r.on_hover_text("肩部根部凸起的一圈，只頂住軸承內圈，外圈不會磨到柔輪的底面");
    if s.spacer.enabled {
        line(ui, "Dr", "墊高圈直徑", &mut s.spacer.diameter, ring.map(|s| 2.0 * s[0]), "只能頂到內圈。自動：軸承內徑往外徑的 1/4 處");
        line(ui, "hr", "墊高圈高度", &mut s.spacer.height, ring.map(|s| s[1]), "自動：軸承寬度的 1/10");
    }
    mark(hl, "Dr", &r);
}

pub(super) fn spline_editor(ui: &mut Ui, hl: &mut Hl, r: &mut CircularSpline, plan: Option<&Plan>) {
    let set = plan.and_then(Set::of);
    ui.horizontal(|ui| {
        ui.label(format!("齒數 z2 = {}", set.map_or("—".into(), |s| s.ring.z.to_string())));
        ui.weak("(固定比柔輪多 2 齒，齒形自動配合)");
    });
    ui.horizontal(|ui| auto_field(ui, hl, "b2", "寬度 b2", &mut r.width, set.map(|s| s.ring.face_width), "自動：和柔輪的齒寬相同，以中央對齊"));
    ui.horizontal(|ui| auto_field(ui, hl, "Do", "外徑 Do", &mut r.outer_diameter, set.map(|s| 2.0 * s.outer), "自動：柔輪節圓直徑的 1.4 倍，螺栓孔需要時更大"));
    let b = ui.checkbox(&mut r.bolts.enabled, RichText::new("螺栓孔").strong()).on_hover_text("齒根與外緣之間的一圈貫穿孔，用來固定剛輪");
    mark(hl, "dh", &b);
    if let (true, Some(s)) = (b.changed(), set) {
        // it can become larger
        let outer = if r.outer_diameter > 0.0 { 0.5 * r.outer_diameter } else { 1.2 * s.outer };
        fit_bolts(&mut r.bolts, outer - s.circular.root - 2.0 * wall(s.ring.mn));
    }
    if r.bolts.enabled {
        let present = set.and_then(|s| s.bolts).map(|b| 2.0 * b.circle);
        bolt_fields(ui, hl, &mut r.bolts, present, "自動：齒根與外緣的正中間");
    }
}

pub(super) fn generator_editor(ui: &mut Ui, hl: &mut Hl, g: &mut WaveGenerator, plan: Option<&Plan>, cx: &Context) {
    let set = plan.and_then(Set::of);
    ui.horizontal(|ui| {
        auto_field(ui, hl, "w1", "厚度 w1", &mut g.width, set.map(|s| s.driven.face_width), "橢圓部分的厚度。自動：和柔性軸承一樣寬");
    });
    if let Some(s) = set {
        ui.weak(format!("橢圓長徑 {} · 短徑 {} mm (自動，周長與軸承內孔相同)", trim(2.0 * s.oval.long, 3), trim(2.0 * s.oval.short, 3)));
    }
    ui.weak("左 = 柔輪的開口端，右 = 柔輪裡面");
    let mut part = g.as_gear();
    body_editor(ui, hl, &mut part, &Context { face_width: set.map_or(cx.face_width, |s| s.driven.face_width), chamfers: &[], ..*cx });
    g.take_body(part);
}

pub(super) fn bearing_editor(ui: &mut Ui, hl: &mut Hl, b: &mut FlexBearing, plan: Option<&Plan>) {
    let present = plan.and_then(|p| p.bearing.as_ref());
    ui.horizontal(|ui| {
        for (mode, label, hint) in [
            (FlexBearingMode::Make, "產生軸承", "內圈、外圈與鋼珠也一起產生 (不含保持架)"),
            (FlexBearingMode::Reserve, "只留空間", "留出軸承的空間，例如要買現成的柔性軸承"),
            (FlexBearingMode::None, "不用軸承", "波產生器直接在柔輪裡滑動，例如塑膠的小模型"),
        ] {
            let r = ui.radio_value(&mut b.mode, mode, label).on_hover_text(hint);
            mark(hl, "di", &r);
        }
    });
    if b.mode == FlexBearingMode::None {
        ui.weak("橢圓凸輪直接貼著柔輪的內孔。");
        return;
    }
    if let Some(b) = present {
        ui.weak(format!("外徑 {} mm = 柔輪的內徑 Di，在「柔輪」頁設定", trim(2.0 * b.outer, 3)));
    }
    let mut line = |ui: &mut Ui, sym: &str, label: &str, v: &mut f64, present: Option<f64>, hint: &str| {
        ui.horizontal(|ui| auto_field(ui, hl, sym, &format!("{label} {sym}"), v, present, hint));
    };
    line(ui, "di", "內徑", &mut b.inner_diameter, present.map(|b| 2.0 * b.inner), "變形前的圓形尺寸，波產生器的周長跟著它。自動：柔輪內徑減節圓直徑的 0.27 倍");
    line(ui, "Bw", "寬度", &mut b.width, present.map(|b| b.width), "自動：鋼珠直徑的 1.6 倍");
    line(ui, "Dw", "鋼珠直徑", &mut b.ball_diameter, present.map(|b| 2.0 * b.ball), "自動：內外徑之間空間的 2/3");
    ui.horizontal(|ui| {
        let l = ui.label("鋼珠數量 N");
        let mut auto = b.ball_count == 0;
        let r = named(ui.checkbox(&mut auto, "自動").on_hover_text("排滿圓周的四分之三"), "鋼珠數量 N 自動".into());
        for r in [&l, &r] {
            mark(hl, "N", r);
        }
        let count = present.map_or(20, |b| b.count);
        if r.changed() {
            b.ball_count = if auto { 0 } else { count };
        }
        if auto {
            ui.weak(count.to_string());
        } else {
            let most = present.map_or(*limits::BALLS.end(), |b| b.most());
            let r = ui.add(DragValue::new(&mut b.ball_count).range(limits::BALLS).clamp_existing_to_range(false).speed(0.05)).labelled_by(l.id);
            mark(hl, "N", &r.on_hover_text(format!("最多 {most} 顆")));
        }
    });
}

// ---------------------------------------------------------------------------
// drawings

fn orange() -> [f32; 3] {
    part_color("flexspline", 6)
}

/// An arrow around `center`. `ends`: angles, on the screen clockwise.
fn turn_arrow(pen: &Pen, center: Pos2, r: f32, ends: [f32; 2], color: Color32) {
    let at = |t: f32| center + Vec2::angled(ends[0] + (ends[1] - ends[0]) * t) * r;
    pen.p.add(Shape::line((0..=24).map(|i| at(i as f32 / 24.0)).collect(), Stroke::new(2.0, color)));
    arrow_head(pen.p, at(1.0) + (at(1.0) - at(0.96)).normalized() * 3.0, at(1.0) - at(0.94), color);
}

/// The whole set seen from the open end of the flexspline.
fn paint_set(pen: &Pen, rect: Rect, outlines: &[Outline], set: Set) {
    let art = Rect::from_min_max(rect.min + vec2(62.0, 6.0), rect.max - vec2(82.0, 6.0));
    // seen from the left side X points to the left; the picture is the same because everything is symmetrical
    let (s, tp) = paint_outlines(pen.p, art, outlines, pen.bg, pen.ink);
    let center = tp([0.0, 0.0]);
    let at = |r: f64, angle: f32| center + Vec2::angled(angle.to_radians()) * r as f32 * s;
    pen.axis(at(1.04 * set.outer, 180.0), at(1.04 * set.outer, 0.0));
    pen.axis(at(1.04 * set.outer, -90.0), at(1.04 * set.outer, 90.0));

    let pitch = 360.0 / set.flex.z as f32;
    leader(pen, rect.left(), at(0.5 * (set.circular.root + set.outer), 205.0), "z2", &format!("z2 = {}", set.ring.z));
    let tooth = 180.0 + pitch * (-32.0 / pitch).round();
    let on = |r: f64| center + { let p = set.oval.at(r, (tooth as f64).to_radians()); vec2(p.x as f32, p.y as f32) } * s;
    leader(pen, rect.left(), on(set.cup.root), "z1", &format!("z1 = {}", set.flex.z));

    // the wave generator turns clockwise and the flexspline the other way
    let r = 0.8 * set.oval.short as f32 * s;
    if r > 12.0 {
        turn_arrow(pen, center, r, [-2.5, -0.9], pen.accent);
    }
    let out = 0.5 * (set.circular.root + set.outer) as f32 * s;
    turn_arrow(pen, center, out, [-1.15, -1.9], mix(orange(), [0.3, 0.1, 0.0], 0.45));
    let right = rect.right() - 4.0;
    pen.sym_as(pos2(right, rect.top() + 10.0), Align2::RIGHT_CENTER, "i", &format!("i = {}", trim(set.ratio(), 4)));
    for (y, text) in [(0.0, "長軸"), (0.5 * art.height() - 9.0, "短軸")] {
        let x = if y == 0.0 { center.x + set.outer as f32 * s + 6.0 } else { center.x + 5.0 };
        let at = if y == 0.0 { pos2(x.max(right - 48.0), center.y - 9.0) } else { pos2(x, center.y + 1.0 * y) };
        if y == 0.0 {
            pen.sym_as(at, Align2::LEFT_CENTER, "w", text);
        }
    }
    pen.sym_as(pos2(right, rect.bottom() - 26.0), Align2::RIGHT_CENTER, "", "藍：輸入");
    pen.sym_as(pos2(right, rect.bottom() - 10.0), Align2::RIGHT_CENTER, "", "橘：輸出");
}

/// The teeth at the long and at the short axis.
fn paint_mesh(pen: &Pen, rect: Rect, set: Set) {
    let gap = 10.0;
    let w = 0.5 * (rect.width() - gap) - 4.0;
    let m = set.flex.mn;
    let (blue_grey, orange) = (mix(part_color("circular_spline", 6), WHITE, 0.3), mix(orange(), WHITE, 0.35));
    let line = Stroke::new(1.0, pen.ink);
    // a little more than three teeth
    let height = rect.height() - 20.0;
    let s = (w as f64 / (3.2 * PI * m)).min(height as f64 / (2.9 * m));
    let tol = 0.2 / s;
    let space = tooth_line(set.ring, tol).unwrap_or_default();
    let (z1, z2) = (set.flex.z as f64, set.ring.z as f64);
    for (i, angle) in [0.0, FRAC_PI_2].into_iter().enumerate() {
        let window = Rect::from_min_size(rect.min + vec2(4.0 + i as f32 * (w + gap), 1.0), vec2(w, height));
        let p = pen.p.with_clip_rect(window.intersect(pen.p.clip_rect()));
        p.rect_filled(window, 0.0, pen.bg);
        // the middle of what is shown: between the tips at the short axis, below the roots at the long one
        let middle = set.circular.root - 0.3 * height as f64 / s - 0.2 * m;
        let (sin, cos) = angle.sin_cos();
        let to = |v: V3| {
            let (up, side) = (v.x * cos + v.y * sin, v.y * cos - v.x * sin);
            pos2(window.center().x - (side * s) as f32, window.center().y - ((up - middle) * s) as f32)
        };
        let half = ((0.6 * w as f64 / s) / (set.flex.r * TAU / z1)).ceil() as i64 + 1;

        // ---- circular spline: everything outside of its teeth
        let first = (angle * z2 / TAU).round() as i64;
        let teeth: Vec<Pos2> = (first - half..=first + half).flat_map(|k| space.iter().map(move |v| v.rot_z(k as f64 * TAU / z2))).map(to).collect();
        paint_strip(&p, teeth.iter().map(|q| [*q, pos2(q.x, window.top())]), blue_grey);
        p.add(Shape::line(teeth, line));

        // ---- flexspline: everything down to its hole
        let first = (angle * z1 / TAU).round() as i64;
        let count = (2 * half + 1) as u32;
        let outside: Vec<Pos2> = set.teeth.line(Some(set.oval), first - half, count, tol).into_iter().map(to).collect();
        let ends = [first - half, first + half].map(|k| k as f64 * TAU / z1);
        let below = |r: f64| -> Vec<Pos2> { (0..=40).map(|i| to(set.oval.at(r, ends[0] + (ends[1] - ends[0]) * i as f64 / 40.0))).collect() };
        paint_strip(&p, outside.iter().map(|q| [*q, pos2(q.x, window.bottom())]), orange);
        let hole = below(set.cup.inner);
        let inside = if set.bearing.is_some() { part_color("bearing_outer", 6) } else { part_color("wave_generator", 6) };
        let inside = mix(inside, WHITE, 0.35);
        if let Some(b) = set.bearing.filter(|b| b.apart > 0.0) {
            // an ordinary bearing touches the flexspline only at the end of the long axis
            paint_strip(&p, hole.iter().map(|q| [*q, pos2(q.x, window.bottom())]), pen.bg);
            if i == 0 {
                let most = (0.6 * w as f64 / s / b.outer).min(1.0).asin();
                let edge = |k: i32, side: f64| {
                    let (sin, cos) = (most * k as f64 / 40.0).sin_cos();
                    to(v2(b.apart + side * b.outer * cos, b.outer * sin))
                };
                let [near, far] = [1.0, -1.0].map(|side| (-40..=40).map(|k| edge(k, side)).collect::<Vec<Pos2>>());
                paint_strip(&p, near.iter().zip(&far).map(|(a, b)| [*a, *b]), inside);
                p.add(Shape::line(near, line));
                p.add(Shape::line(far, line));
            }
        } else {
            paint_strip(&p, hole.iter().map(|q| [*q, pos2(q.x, window.bottom())]), inside);
        }
        p.add(Shape::line(outside, line));
        p.add(Shape::line(hole, line));
        p.extend(Shape::dashed_line(&below(set.flex.r), Stroke::new(0.8, pen.ink), 9.0, 3.0));

        // ---- dimensions
        let top = |r: f64| to(set.oval.at(r, angle));
        let inner = Pen { p: &p, ink: pen.ink, bg: pen.bg, accent: pen.accent, hl: pen.hl };
        let (tip, x) = (top(set.teeth.tip), window.center().x);
        if i == 0 {
            let root = to(v2(set.circular.root, 0.0));
            span(&inner, "c", pos2(x, tip.y), pos2(x, root.y));
            inner.sym(pos2(x + 5.0, root.y - 8.0), Align2::LEFT_CENTER, "c");
            let left = x - 0.28 * (PI * m * s) as f32;
            inner.dim("ha", pos2(left, top(set.flex.r).y), pos2(left, tip.y));
            inner.thin(pos2(left - 4.0, tip.y), pos2(x, tip.y));
            let at = pos2(left + 10.0, 0.5 * (top(set.flex.r).y + tip.y));
            // it lies on a tooth
            p.rect_filled(Rect::from_center_size(at, vec2(16.0, 13.0)), 2.0, pen.bg.gamma_multiply(0.85));
            inner.sym(at, Align2::CENTER_CENTER, "ha");
        } else {
            let other = to(v2(0.0, set.circular.tip));
            let x = window.right() - 26.0;
            for y in [tip.y, other.y] {
                inner.p.line_segment([pos2(window.center().x, y), pos2(x + 6.0, y)], Stroke::new(0.7, pen.ink));
            }
            span(&inner, "s", pos2(x, other.y), pos2(x, tip.y));
            inner.sym(pos2(x + 5.0, 0.5 * (other.y + tip.y)), Align2::LEFT_CENTER, "s");
        }
        pen.p.rect_stroke(window, 2.0, Stroke::new(1.0, pen.ink.gamma_multiply(0.5)), egui::StrokeKind::Inside);
        let text = ["長軸處：完全嚙合", "短軸處：互相通過"][i];
        pen.sym_as(pos2(window.center().x, window.bottom() + 10.0), Align2::CENTER_CENTER, "", text);
    }
}

/// Points (height, radius) along an outline of corners.
fn points(corners: &[Corner]) -> Vec<(f64, f64)> {
    let mut out = Vec::new();
    for (i, &(r, z, way)) in corners.iter().enumerate() {
        out.push((z, r));
        if let (Way::Arc([cr, cz]), Some(next)) = (way, corners.get(i + 1)) {
            let (from, to) = ((z - cz).atan2(r - cr), (next.1 - cz).atan2(next.0 - cr));
            let (sweep, radius) = ((to - from + PI).rem_euclid(TAU) - PI, (r - cr).hypot(z - cz));
            out.extend((1..8).map(|k| from + sweep * k as f64 / 8.0).map(|a| (cz + radius * a.sin(), cr + radius * a.cos())));
        }
    }
    out
}

/// Fills and hatches a cut area between heights and radii.
fn cut(t: &Turned, area: &[(f64, f64)], color: [f32; 3], lit: bool) {
    let shape: Vec<Pos2> = area.iter().map(|&(z, r)| pos2(t.x(z), t.y(r))).collect();
    fill_polygon(t.pen.p, &shape, if lit { HILITE } else { mix(color, WHITE, 0.55) });
    hatch_polygon(t.pen.p, &shape, t.pen.ink);
    t.pen.p.add(Shape::closed_line(shape, Stroke::new(1.2, t.pen.ink)));
}

/// On which sides of the axis holes on a circle are seen in a section through the first one.
fn sides(count: u32) -> &'static [f64] {
    if count % 2 == 0 { &[1.0, -1.0] } else { &[1.0] }
}

/// Bolt holes in a section between two heights.
fn paint_bolts(t: &Turned, b: &HoleCircle, z: [f64; 2]) {
    let (pen, line) = (t.pen, Stroke::new(1.2, t.pen.ink));
    for side in sides(b.count) {
        let hole = t.area(z, [side * (b.circle - b.hole), side * (b.circle + b.hole)]);
        pen.p.rect_filled(hole.expand2(vec2(1.0, 0.0)), 0.0, if pen.lit("dh") || pen.lit("n") { HILITE } else { pen.bg });
        pen.p.line_segment([hole.left_top(), hole.right_top()], line);
        pen.p.line_segment([hole.left_bottom(), hole.right_bottom()], line);
        pen.axis(pos2(hole.left() - 6.0, hole.center().y), pos2(hole.right() + 6.0, hole.center().y));
    }
}

/// Section of the round flexspline, whose open end is on the left.
fn paint_flex(pen: &Pen, rect: Rect, f: &Flexspline, set: Set) {
    let (cup, color) = (set.cup, orange());
    let shaft = if cup.bottom == FlexBottom::Cup { steps(&f.shaft) } else { Vec::new() };
    let hole = cup.hole.and_then(|_| bore(&f.bore));
    let low = if is_blind(&hole) { 46.0 } else { 20.0 };
    // one line for each diameter on the right side
    let lines = cup.shoulder.is_some() as u8 as f32 * 24.0;
    let content = Rect::from_min_max(rect.min + vec2(68.0, 50.0), rect.max - vec2(70.0 + lines, low));
    // the shoulder with its raised ring, which are rings on a hat, and the bearing for which it is made
    let on_shoulder = cup.shoulder.map(|s| {
        let from = cup.length + s.spacer.map_or(0.0, |s| s[1]);
        (s, [from, from + s.length])
    });
    let mut blocks: Vec<Block> = Vec::new();
    if let Some((s, z)) = on_shoulder.filter(|_| cup.bottom == FlexBottom::Cup) {
        blocks.extend(s.spacer.map(|[r, _]| Block { key: "Dr".into(), label: None, r, z: [cup.length, z[0]] }));
        blocks.push(Block { key: "D2".into(), label: None, r: s.r, z });
    }
    blocks.extend(shaft_blocks("柔", &shaft, on_shoulder.map_or(cup.length, |s| s.1[1]), 1.0));
    let end = cup.output.end.max(cup.length);
    let race = on_shoulder.and_then(|(s, z)| s.bearing.map(|[_, outer, width]| ([s.r, 0.5 * outer], [z[0], z[0] + width])));
    let tip = set.teeth.tip;
    let flange = cup.flange.map_or([0.0, 0.0], |f| f.r);
    let [face, _] = cup.faces();
    let widest = tip.max(flange[1]).max(cup.outer).max(race.map_or(0.0, |r| r.0[1]));
    let r_max = blocks.iter().map(|b| b.r).fold(widest, f64::max);
    let half = 0.5 * content.height();
    let mut across = vec![(0.0, 0.0), (cup.inner, 0.0), (cup.outer, 6.0), (cup.root, 4.0), (tip, 7.0), (r_max, 0.0)];
    across.extend(flange.iter().filter(|r| **r > 0.0).map(|r| (*r, EDGE)));
    across.extend(blocks.iter().map(|b| (b.r, EDGE)));
    across.extend(on_shoulder.iter().map(|(s, _)| (s.r, EDGE)));
    across.extend(hole.iter().map(|b| (0.5 * b.size, EDGE)));
    across.extend(cup.bolts.iter().flat_map(|b| [(b.circle - b.hole, 0.0), (b.circle + b.hole, 4.0)]));
    let across = Ruler::new(across, half, half as f64 / r_max);
    let mut along = vec![(0.0, 0.0), (cup.teeth, 26.0), (cup.length, 0.0)];
    if cup.bottom != FlexBottom::None {
        along.extend([(cup.round_from(), 14.0), (face, 0.0), (cup.length - cup.thickness, 4.0), (cup.length, 7.0)]);
    }
    if let Some((_, z)) = on_shoulder {
        along.extend([(z[0], EDGE), (z[1], 24.0)]);
    }
    along.extend(race.iter().flat_map(|r| r.1).map(|z| (z, 0.0)));
    along.extend(blocks.iter().filter(|b| b.label.is_some()).flat_map(|b| [(b.z[0], 0.0), (b.z[1], LABELLED)]));
    let along = Ruler::new(along, content.width(), half as f64 / r_max);
    let t = Turned { pen, x0: content.center().x - 0.5 * along.len(), yc: content.center().y, along, across, color };
    let (p, line) = (pen.p, Stroke::new(1.2, pen.ink));

    // ---- a bearing on the shoulder, as it is drawn in plans
    if let Some((r, z)) = race {
        for side in [1.0, -1.0] {
            let area = t.area(z, r.map(|r| side * r));
            p.rect(area, 0.0, mix(part_color("bearing_outer", 6), WHITE, 0.72), Stroke::new(0.8, pen.ink.gamma_multiply(0.6)), egui::StrokeKind::Middle);
            for ends in [[area.left_top(), area.right_bottom()], [area.left_bottom(), area.right_top()]] {
                p.line_segment(ends, Stroke::new(0.6, pen.ink.gamma_multiply(0.6)));
            }
        }
    }

    // ---- body: with a bottom one piece, otherwise one on each side of the axis
    t.blocks(&blocks);
    let corners = cup.outline();
    let start = [(0.0, cup.root), (cup.teeth, cup.root)];
    let mirrored = |line: &[(f64, f64)]| -> Vec<(f64, f64)> { line.iter().rev().map(|&(z, r)| (z, -r)).collect() };
    if let Some(i) = corners.iter().position(|c| c.0 == 0.0) {
        let outside: Vec<(f64, f64)> = start.into_iter().chain(points(&corners[..i])).collect();
        let inside = points(&corners[i + 2..]);
        let area = [outside.clone(), mirrored(&outside), mirrored(&inside), inside].concat();
        cut(&t, &area, color, false);
    } else {
        let outside: Vec<(f64, f64)> = start.into_iter().chain(points(&corners)).collect();
        for area in [mirrored(&outside), outside] {
            cut(&t, &area, color, false);
        }
    }
    for side in [1.0, -1.0] {
        let teeth = t.area([0.0, cup.teeth], [side * cup.root, side * tip]);
        p.rect(teeth, 0.0, mix(color, WHITE, 0.25), line, egui::StrokeKind::Middle);
    }
    if let Some(b) = &cup.bolts {
        paint_bolts(&t, b, cup.bolt_ends());
    }
    if let Some(b) = &hole {
        t.bore(b, [face, end], end);
    }
    t.axis();

    // ---- dimensions
    let top = t.y(r_max) - 12.0;
    t.length("b", [0.0, cup.teeth], tip, top);
    t.length("L", [0.0, cup.length], r_max, top - 21.0);
    let left = t.x(0.0);
    t.diameter("Di", cup.inner, left, left - 16.0);
    t.diameter("d1", tip, left, left - 42.0);
    let (from, to) = (cup.teeth + cup.step, if cup.bottom == FlexBottom::None { cup.length } else { cup.round_from() });
    if to > from {
        // on the lower side, where nothing else is
        let x = t.x(from) + 0.35 * (t.x(to) - t.x(from));
        span(pen, "t", pos2(x, t.y(-cup.inner)), pos2(x, t.y(-cup.outer)));
        pen.sym(pos2(x + 5.0, t.y(-cup.inner) - 9.0), Align2::LEFT_CENTER, "t");
    }
    let (Some(flange), true) = (cup.flange, cup.bottom != FlexBottom::None) else { return };
    let hat = cup.bottom == FlexBottom::Hat;
    let inside = cup.length - cup.thickness;
    // the thin part of the bottom
    let thin = if hat { 0.5 * (cup.outer + cup.fillet + flange.r[0]) } else { 0.5 * (flange.r[1] + cup.inner - cup.fillet) };
    let y = t.y(-thin);
    span(pen, "tb", pos2(t.x(inside), y), pos2(t.x(cup.length), y));
    pen.sym(pos2(t.x(inside) - 17.0, y), Align2::RIGHT_CENTER, "tb");
    // the thick one near its edge
    let y = t.y(-(flange.r[1] - 0.06 * (flange.r[1] - flange.r[0])));
    span(pen, "Tf", pos2(t.x(face), y), pos2(t.x(cup.length), y));
    pen.sym(pos2(t.x(face) - 17.0, y), Align2::RIGHT_CENTER, "Tf");
    // fillet in the upper corner
    let turn = if hat { 1.0 } else { -1.0 };
    let base = if hat { cup.outer } else { cup.inner };
    let corner = |k: f64| pos2(t.x(inside - k * cup.fillet), t.y(base + turn * k * cup.fillet));
    let (on, away) = (corner(0.3), if hat { vec2(-26.0, -5.0) } else { vec2(-20.0, 13.0) });
    pen.thin(on, on + away);
    arrow_head(p, on, -away, pen.ink);
    pen.sym(on + away + vec2(-3.0, 0.0), Align2::RIGHT_CENTER, "R");
    let mut right = t.x(end.max(race.map_or(0.0, |r| r.1[1]))) + if hole.is_some() { 22.0 } else { 12.0 };
    if let Some((s, z)) = on_shoulder {
        t.length("L2", z, s.r.max(race.map_or(0.0, |r| r.0[1])), top);
        t.diameter("D2", s.r, t.x(z[1]), right);
        right += 24.0;
        if let Some([r, _]) = s.spacer {
            // from below, for a cup through the gap between its bottom and the bearing
            let on = pos2(t.x(0.5 * (cup.length + z[0])), t.y(-r));
            let below = t.y(-race.map_or(r, |r| r.0[1])) + 9.0;
            let (away, text, align) =
                if hat { (vec2(-26.0, 12.0), vec2(-3.0, 2.0), Align2::RIGHT_CENTER) } else { (vec2(0.0, below - on.y), vec2(4.0, 2.0), Align2::LEFT_CENTER) };
            pen.thin(on, on + away);
            arrow_head(p, on, -away, pen.ink);
            pen.sym_as(on + away + text, align, if pen.lit("hr") { "hr" } else { "Dr" }, "Dr, hr");
        }
    }
    t.diameter("Df", flange.r[1], t.x(cup.length), right);
    let mut next = right + 24.0;
    if let Some(b) = &cup.bolts {
        t.diameter("Dh", b.circle, t.x(cup.bolt_ends()[1]) + 6.0, next);
        next += 24.0;
        if b.count > 0 {
            let y = [t.y(b.circle + b.hole), t.y(b.circle - b.hole)];
            pen.sym(pos2(t.x(face) - 5.0, 0.5 * (y[0] + y[1])), Align2::RIGHT_CENTER, "dh");
        }
    }
    if hat {
        let y = flange.r.map(|r| t.y(r));
        let x = next.min(rect.right() - 16.0);
        for y in y {
            pen.thin(pos2(t.x(cup.length) + 2.0, y), pos2(x + 4.0, y));
        }
        span(pen, "Wf", pos2(x, y[0]), pos2(x, y[1]));
        pen.sym(pos2(x, y[1] - 8.0), Align2::CENTER_BOTTOM, "Wf");
    }
}

/// The flexspline from its open end, with the wave generator in it.
fn paint_flex_end(pen: &Pen, rect: Rect, set: Set) {
    let (cup, p) = (set.cup, pen.p);
    let line = Stroke::new(1.0, pen.ink);
    let hat = cup.bottom == FlexBottom::Hat;
    let largest = set.oval.at(set.teeth.tip, 0.0).x.max(cup.flange.filter(|_| hat).map_or(0.0, |f| f.r[1]));
    let s = 0.5 * rect.width().min(rect.height()) as f64 / largest;
    let c = rect.center();
    // the long axis points up like in the section
    let to = |v: V3| pos2(c.x + (v.y * s) as f32, c.y - (v.x * s) as f32);
    let round = |r: f64, fill: Color32| {
        p.circle(c, (r * s) as f32, fill, line);
    };
    let holes = |b: &HoleCircle| {
        for k in (0..b.count).take_while(|_| b.count <= 1000) {
            p.circle(to(b.center(k)), (b.hole * s) as f32, if pen.lit("dh") || pen.lit("n") { HILITE } else { pen.bg }, line);
        }
    };
    // what stands on the other side
    let shoulder = || {
        if let Some(s) = &cup.shoulder {
            let edge: Vec<Pos2> = (0..=90).map(|i| to(v2(s.r, 0.0).rot_z(TAU * i as f64 / 90.0))).collect();
            p.extend(Shape::dashed_line(&edge, Stroke::new(1.0, if pen.lit("D2") { pen.accent } else { pen.ink }), 4.0, 3.0));
        }
    };
    if let (true, Some(f)) = (hat, cup.flange) {
        round(f.r[1], mix(orange(), WHITE, 0.6));
        round(f.r[0], mix(orange(), WHITE, 0.7));
        cup.bolts.iter().for_each(holes);
        shoulder();
    }
    let few = set.flex.z <= 400;
    let teeth = if few { set.teeth.line(Some(set.oval), 0, set.flex.z, 0.2 / s) } else { around(set.oval, set.teeth.tip) };
    let teeth: Vec<Pos2> = teeth.into_iter().map(to).collect();
    fan(p, c, &teeth, mix(orange(), WHITE, 0.35));
    p.add(Shape::closed_line(teeth, line));
    let hole: Vec<Pos2> = around(set.oval, cup.inner).into_iter().map(to).collect();
    let cup_like = cup.bottom == FlexBottom::Cup;
    fan(p, c, &hole, if cup_like { mix(orange(), WHITE, 0.7) } else { pen.bg });
    p.add(Shape::closed_line(hole, line));
    if !cup_like {
        return;
    }
    if let Some(f) = cup.flange.filter(|f| f.thickness > cup.thickness) {
        round(f.r[1], mix(orange(), WHITE, 0.55));
    }
    cup.bolts.iter().for_each(holes);
    shoulder();
    if let Some(h) = &cup.hole {
        let shape: Vec<Pos2> = bore_pts(cup.bore.shape, cup.bore.size as f32).into_iter().map(|q| to(v2(q[0] as f64, q[1] as f64))).collect();
        if h.open[0] {
            fan(p, c, &shape, pen.bg);
            p.add(Shape::closed_line(shape, line));
        } else {
            let closed: Vec<Pos2> = shape.iter().copied().chain(shape.first().copied()).collect();
            p.extend(Shape::dashed_line(&closed, line, 4.0, 3.0));
        }
    }
}

fn paint_ring(pen: &Pen, rect: Rect, set: Set) {
    let (w, tip, root) = (set.ring.face_width, set.circular.tip, set.circular.root);
    let left = if set.bolts.is_some() { 74.0 } else { 46.0 };
    let content = Rect::from_min_max(rect.min + vec2(left, 32.0), rect.max - vec2(60.0, 6.0));
    let half = 0.5 * content.height();
    let mut across = vec![(0.0, 0.0), (tip, EDGE), (root, 10.0), (set.outer, EDGE)];
    across.extend(set.bolts.iter().flat_map(|b| [(b.circle - b.hole, 0.0), (b.circle + b.hole, 4.0)]));
    let across = Ruler::new(across, half, half as f64 / set.outer);
    let scale = (half as f64 / set.outer).max(0.34 * content.width() as f64 / w);
    let along = Ruler::new(vec![(0.0, 0.0), (w, 40.0)], content.width(), scale);
    let color = part_color("circular_spline", 6);
    let t = Turned { pen, x0: content.center().x - 0.5 * along.len(), yc: content.center().y, along, across, color };
    for side in [1.0, -1.0] {
        t.cut(t.area([0.0, w], [side * root, side * set.outer]), false);
        pen.p.rect(t.area([0.0, w], [side * tip, side * root]), 0.0, mix(color, WHITE, 0.25), Stroke::new(1.2, pen.ink), egui::StrokeKind::Middle);
        let y = t.y(side * set.ring.r);
        pen.axis(pos2(t.x(0.0) - 6.0, y), pos2(t.x(w) + 6.0, y));
    }
    if let Some(b) = &set.bolts {
        paint_bolts(&t, b, [0.0, w]);
        t.diameter("Dh", b.circle, t.x(0.0) - 6.0, t.x(0.0) - 20.0);
        pen.sym(pos2(t.x(w) + 5.0, t.y(b.circle)), Align2::LEFT_CENTER, "dh");
    }
    t.axis();
    t.length("b2", [0.0, w], set.outer, t.y(set.outer) - 13.0);
    t.diameter("Do", set.outer, t.x(w), t.x(w) + 26.0);
    let x = t.x(0.5 * w);
    pen.dim("d2", pos2(x, t.y(tip)), pos2(x, t.y(-tip)));
    pen.sym(pos2(x + 5.0, t.yc - 14.0), Align2::LEFT_CENTER, "d2");
}

/// Both races and a ball in a section, on one side of the axis of the bearing. `axis`: its distance from that of the drawing.
pub(super) fn paint_races(t: &Turned, b: &Bearing, from: f64, axis: f64, side: f64, faint: bool) {
    for part in [BearingPart::Inner, BearingPart::Outer] {
        let outline = b.outline(part);
        let closed: Vec<Corner> = outline.iter().chain(&outline[..1]).copied().collect();
        let area: Vec<(f64, f64)> = points(&closed)[..].iter().map(|&(z, v)| (from + z, axis + side * v)).collect();
        let color = part_color(part.name(), 6);
        if faint {
            let shape: Vec<Pos2> = area[..area.len() - 1].iter().map(|&(z, v)| pos2(t.x(z), t.y(v))).collect();
            fill_polygon(t.pen.p, &shape, mix(color, WHITE, 0.6));
            t.pen.p.add(Shape::closed_line(shape, Stroke::new(0.8, t.pen.ink.gamma_multiply(0.7))));
        } else {
            cut(t, &area[..area.len() - 1], color, false);
        }
    }
    let ball: Vec<Pos2> = (0..48)
        .map(|i| (TAU * i as f64 / 48.0).sin_cos())
        .map(|(sin, cos)| pos2(t.x(from + 0.5 * b.width + b.ball * sin), t.y(axis + side * (b.circle() + b.ball * cos))))
        .collect();
    let lit = t.pen.lit("Dw") || t.pen.lit("N");
    let fill = if lit { HILITE } else { mix(part_color("ball", 6), WHITE, 0.3) };
    t.pen.p.add(Shape::convex_polygon(ball, fill, Stroke::new(if faint { 0.8 } else { 1.2 }, t.pen.ink)));
}

/// Section of the wave generator along the long axis, with the bearing around it.
fn paint_generator(pen: &Pen, rect: Rect, d: &SectionDims, set: Set) {
    let (w, long) = (set.driven.face_width, set.oval.long);
    let right = if d.hubs[1].is_some() { 70.0 } else { 48.0 };
    let bottom = if is_blind(&d.bore) { 32.0 } else { 6.0 };
    let content = Rect::from_min_max(rect.min + vec2(40.0, 32.0), rect.max - vec2(right, bottom));
    let (blocks, ends) = hubs_and_shafts(d, w);
    let bearing = set.bearing.map(|b| (b, b.z - set.from));
    let lift = set.oval.lift();
    let outer = bearing.map_or(long, |(b, _)| b.outer + lift);
    let r_max = blocks.iter().map(|b| b.r).fold(outer, f64::max);
    let half = 0.5 * content.height();
    let mut across = vec![(0.0, 0.0), (long, EDGE), (outer, 0.0), (r_max, 0.0)];
    across.extend(blocks.iter().map(|b| (b.r, EDGE)));
    across.extend(d.bore.iter().map(|b| (0.5 * b.size, EDGE)));
    let across = Ruler::new(across, half, half as f64 / r_max);
    let whole = bearing.map_or(ends, |(b, z)| [ends[0].min(z), ends[1].max(z + b.width)]);
    let scale = (half as f64 / r_max).max(0.36 * content.width() as f64 / (whole[1] - whole[0]).max(1e-3));
    let mut along = vec![(0.0, 0.0), (w, 30.0), (whole[0], 0.0), (whole[1], 0.0)];
    along.extend(blocks.iter().flat_map(|b| [(b.z[0], 0.0), (b.z[1], LABELLED)]));
    let along = Ruler::new(along, content.width(), scale);
    let color = part_color("wave_generator", 6);
    let t = Turned { pen, x0: content.center().x - 0.5 * along.len(), yc: content.center().y, along, across, color };
    if let Some((b, z)) = bearing {
        for side in [1.0, -1.0] {
            paint_races(&t, b, z, side * lift, side, true);
        }
    }
    t.blocks(&blocks);
    t.cut(t.area([0.0, w], [long, -long]), pen.lit("w1"));
    if let Some(bore) = &d.bore {
        t.bore(bore, ends, 0.5 * w);
    }
    t.screws(d, [0.0, w]);
    t.axis();

    // ---- dimensions
    let top = t.y(r_max) - 13.0;
    t.length("w1", [0.0, w], long, top);
    hub_dimensions(&t, d, [0.0, w], ends, top);
    let outside = t.x(ends[1]).max(t.x(whole[1])) + if d.hubs[1].is_some() { 44.0 } else { 20.0 };
    t.diameter("2a", long, t.x(w), outside);
}

/// Both races and one ball in their true shape. `outside`: symbol of the outer diameter.
pub(super) fn paint_bearing(pen: &Pen, rect: Rect, b: &Bearing, outside: &str) {
    let content = Rect::from_min_max(rect.min + vec2(78.0, 32.0), rect.max - vec2(78.0, 10.0));
    let height = b.outer - b.inner;
    let s = (content.width() as f64 / b.width).min(content.height() as f64 / height);
    // the same scale in both directions, whatever the distance from the axis
    let across = Ruler::new(vec![(b.inner, 0.0), (b.outer, 0.0)], content.height(), s);
    let along = Ruler::new(vec![(0.0, 0.0), (b.width, 0.0)], content.width(), s);
    let t = Turned { pen, x0: content.center().x - 0.5 * along.len(), yc: content.center().y + 0.5 * across.len(), along, across, color: part_color("bearing_inner", 6) };
    paint_races(&t, b, 0.0, 0.0, 1.0, false);
    let (left, right) = (t.x(0.0), t.x(b.width));
    leader(pen, rect.left(), pos2(left + 3.0, t.y(b.outer)), outside, &format!("{outside} {}", trim(2.0 * b.outer, 3)));
    leader(pen, rect.left(), pos2(left + 3.0, t.y(b.inner)), "di", &format!("di {}", trim(2.0 * b.inner, 3)));
    t.length("Bw", [0.0, b.width], b.outer, t.y(b.outer) - 13.0);
    let (x, circle) = (right + 14.0, b.circle());
    let y = [t.y(circle + b.ball), t.y(circle - b.ball)];
    for y in y {
        pen.thin(pos2(t.x(0.5 * b.width), y), pos2(x + 4.0, y));
    }
    pen.dim("Dw", pos2(x, y[0]), pos2(x, y[1]));
    pen.sym_as(pos2(x + 5.0, 0.5 * (y[0] + y[1])), Align2::LEFT_CENTER, "Dw", &format!("Dw {}", trim(2.0 * b.ball, 3)));
    pen.axis(pos2(left - 6.0, t.y(circle)), pos2(right + 8.0, t.y(circle)));
}

/// Wave generator and bearing from the left side; the long axis points up like in the sections.
fn paint_oval(pen: &Pen, rect: Rect, outlines: &[Outline], set: Set, ball_count: bool) {
    let content = Rect::from_min_max(rect.min + vec2(66.0, 6.0), rect.max - vec2(66.0, 26.0));
    let parts: Vec<Outline> = (outlines.iter())
        .filter(|o| ["ball", "bearing_inner", "bearing_outer", "wave_generator"].contains(&o.name.as_str()))
        .cloned()
        .map(Outline::upright)
        .collect();
    let (s, tp) = paint_outlines(pen.p, content, &parts, pen.bg, pen.ink);
    let c = tp([0.0, 0.0]);
    let (long, short) = ((set.oval.long * s as f64) as f32, (set.oval.short * s as f64) as f32);
    let reach = parts.iter().filter(|o| o.name != "ball").map(radius).fold(0.0, f32::max) * s;
    pen.axis(c - vec2(0.0, reach + 5.0), c + vec2(0.0, reach + 5.0));
    pen.axis(c - vec2(reach + 5.0, 0.0), c + vec2(reach + 5.0, 0.0));
    let (x, y) = (c.x + reach + 14.0, c.y + reach + 10.0);
    for side in [-1.0, 1.0] {
        pen.thin(c + vec2(0.0, side * long), pos2(x + 4.0, c.y + side * long));
        pen.thin(c + vec2(side * short, 0.0), pos2(c.x + side * short, y + 4.0));
    }
    pen.dim("2a", pos2(x, c.y - long), pos2(x, c.y + long));
    pen.sym_as(pos2(x + 5.0, c.y - 9.0), Align2::LEFT_CENTER, "2a", &format!("2a {}", trim(2.0 * set.oval.long, 3)));
    pen.dim("2b", pos2(c.x - short, y), pos2(c.x + short, y));
    pen.sym_as(pos2(c.x + short + 6.0, y), Align2::LEFT_CENTER, "2b", &format!("2b {}", trim(2.0 * set.oval.short, 3)));
    if let Some(b) = set.bearing.filter(|_| ball_count) {
        // the ball next to this direction
        let k = (0.62 * b.count as f64).round();
        let at = b.ball_at(k);
        leader(pen, rect.left(), tp([-at.y as f32, at.x as f32]), "N", &format!("N = {}", b.count));
    }
}

// ---------------------------------------------------------------------------
// legend and results

fn bolt_table(rows: &mut Vec<Row>, b: Option<HoleCircle>) {
    if let Some(b) = b {
        rows.push(row("dh", "螺栓孔", format!("{} × Ø{} mm", b.count, trim(2.0 * b.hole, 3))));
        rows.push(row("Dh", "螺栓孔節圓直徑", format!("{} mm", trim(2.0 * b.circle, 3))));
    }
}

/// What the page shows on the right. `name` and `label`: of the selected part; `sketch`: the plan is not that of the
/// parameters, which are wrong.
#[allow(clippy::too_many_arguments)]
pub(super) fn legend(ui: &mut Ui, draw: Draw, spec: &GearSpec, plan: Option<&Plan>, sketch: bool, outlines: &[Outline], [label, name]: [&str; 2], hl: Option<&str>) {
    let (flexspline, body) = match &spec.assembly {
        Assembly::StrainWave { flexspline, generator, .. } => (flexspline, generator.as_gear()),
        Assembly::StrainWaveLite { flexspline, arm, .. } => (flexspline, arm.as_gear()),
        _ => return,
    };
    let Some(set) = plan.and_then(Set::of) else { return };
    heading(ui, "整組 (由柔輪的開口端看)", if sketch { "(示意，參數有誤)" } else { "" });
    draw(ui, 216.0, &["z1", "z2", "i"], &|pen, r| paint_set(pen, r, outlines, set));
    heading(ui, "齒的嚙合 (放大)", "");
    draw(ui, 124.0, &["ha", "c", "w", "s", "j", "rho", "α", "m"], &|pen, r| paint_mesh(pen, r, set));
    let table = |ui: &mut Ui, rows: Vec<Row>| {
        if sketch {
            ui.weak("修正參數後，這裡會列出各尺寸。");
        } else {
            symbol_table(ui, rows, hl);
        }
    };
    let mm = |v: f64| format!("{} mm", trim(v, 3));
    let diameter = |r: f64| mm(2.0 * r);
    match name {
        "flexspline" => {
            let cup = set.cup;
            heading(ui, "剖面圖 (變形前)", label);
            let hole = cup.hole.and_then(|_| bore(&flexspline.bore));
            let syms = ["b", "L", "Di", "d1", "t", "tb", "R", "Df", "Tf", "Wf", "D2", "L2", "Dr", "hr", "dh", "n", "Dh", "B", "Bh"];
            draw(ui, drawing_height(&hole, 244.0), &syms, &|pen, r| paint_flex(pen, r, flexspline, set));
            let mut rows = vec![
                row("z1", "齒數", set.flex.z.to_string()),
                row("b", "齒寬", mm(set.flex.face_width)),
                row("d", "節圓直徑", diameter(set.flex.r)),
                row("d1", "齒頂圓直徑", diameter(set.teeth.tip)),
                row("Di", "內徑", diameter(cup.inner)),
                row("tr", "齒根下面的厚度", mm(set.rim())),
                row("t", "筒壁厚度", mm(cup.outer - cup.inner)),
                row("L", "長度", mm(cup.length)),
            ];
            if let Some(f) = cup.flange {
                let [diameter_of, thick] = if cup.bottom == FlexBottom::Hat { ["帽緣外徑", "帽緣厚度"] } else { ["凸台直徑", "凸台厚度"] };
                rows.push(row("tb", "底厚 (薄的部分)", mm(cup.thickness)));
                rows.push(row("R", "底部圓角 (內側)", mm(cup.fillet)));
                rows.push(row("Df", diameter_of, diameter(f.r[1])));
                rows.push(row("Tf", thick, mm(f.thickness)));
                if cup.bottom == FlexBottom::Hat {
                    rows.push(row("Wf", "帽緣寬度", mm(f.r[1] - f.r[0])));
                }
            }
            if let Some(s) = &cup.shoulder {
                rows.push(row("D2", "肩部直徑", diameter(s.r)));
                rows.push(row("L2", "肩部長度", mm(s.length)));
                if let Some([r, height]) = s.spacer {
                    rows.push(row("Dr", "墊高圈直徑", diameter(r)));
                    rows.push(row("hr", "墊高圈高度", mm(height)));
                }
                if let Some(b @ [hole, outer, width]) = s.bearing {
                    rows.push(row("", "肩部可裝的軸承", format!("{} ({hole} × {outer} × {width} mm)", standard_name(b).unwrap_or_default())));
                }
            }
            bolt_table(&mut rows, cup.bolts);
            rows.extend(super::legend::bore_rows(&hole, "心軸孔"));
            if cup.bottom == FlexBottom::Cup {
                rows.extend(super::legend::shaft_rows("柔", "輸出軸", &steps(&flexspline.shaft)));
            }
            table(ui, rows);
            heading(ui, if set.simple() { "端面圖 (由開口端看，被兩個軸承撐開後)" } else { "端面圖 (由開口端看，裝上波產生器後)" }, "");
            draw(ui, 186.0, &[], &|pen, r| paint_flex_end(pen, r.shrink2(vec2(8.0, 6.0)), set));
        }
        "circular_spline" => {
            heading(ui, "剖面圖", label);
            draw(ui, 206.0, &["b2", "Do", "d2", "dh", "n", "Dh"], &|pen, r| paint_ring(pen, r, set));
            let mut rows = vec![
                row("z2", "齒數", set.ring.z.to_string()),
                row("b2", "寬度", mm(set.ring.face_width)),
                row("d", "節圓直徑", diameter(set.ring.r)),
                row("d2", "齒頂圓直徑 (內孔)", diameter(set.circular.tip)),
                row("df", "齒根圓直徑", diameter(set.circular.root)),
                row("Do", "外徑", diameter(set.outer)),
            ];
            bolt_table(&mut rows, set.bolts);
            table(ui, rows);
            if let Some(o) = outlines.iter().find(|o| o.name == name) {
                heading(ui, "端面圖", label);
                draw(ui, 176.0, &[], &|pen, r| paint_end_view(pen, r.shrink2(vec2(8.0, 6.0)), &o.local()));
            }
        }
        _ if set.simple() => arm::legend(ui, draw, &body_dims(&body, set.driven.ra, set.driven.face_width), set, outlines, [label, name], &table),
        "wave_generator" => {
            let d = body_dims(&body, set.oval.long, set.driven.face_width);
            heading(ui, if set.bearing.is_some() { "剖面圖 (沿長軸，外圍是柔性軸承)" } else { "剖面圖 (沿長軸)" }, label);
            let syms = ["w1", "2a", "L1", "D1", "L2", "D2", "B", "Bh", "s"];
            draw(ui, drawing_height(&d.bore, 214.0), &syms, &|pen, r| paint_generator(pen, r, &d, set));
            let mut rows = vec![
                row("w1", "橢圓部分的厚度", mm(set.driven.face_width)),
                row("2a", "橢圓長徑", diameter(set.oval.long)),
                row("2b", "橢圓短徑", diameter(set.oval.short)),
                row("d0", "周長相同的圓的直徑", diameter(set.oval.round)),
            ];
            rows.extend(body_rows(&d, "左", "右"));
            table(ui, rows);
            heading(ui, "端面圖 (由左側看)", label);
            draw(ui, 196.0, &["2b"], &|pen, r| paint_oval(pen, r, outlines, set, false));
        }
        _ => {
            let Some(b) = set.bearing else {
                heading(ui, "柔性軸承", "");
                ui.weak("沒有軸承，波產生器直接在柔輪裡滑動。");
                ui.add_space(8.0);
                return;
            };
            heading(ui, "剖面圖 (變形前)", label);
            if !b.made {
                ui.weak("只留空間，不產生軸承；圖上是建議的尺寸。");
            }
            draw(ui, 178.0, &["di", "Di", "Bw", "Dw"], &|pen, r| paint_bearing(pen, r, b, "Di"));
            table(
                ui,
                vec![
                    row("Di", "外徑 (柔輪的內徑)", diameter(b.outer)),
                    row("di", "內徑", diameter(b.inner)),
                    row("Bw", "寬度", mm(b.width)),
                    row("Dw", "鋼珠直徑", diameter(b.ball)),
                    row("N", "鋼珠數量", b.count.to_string()),
                    row("Dp", "鋼珠節圓直徑", diameter(b.circle())),
                    row("tw", "內外圈最薄處", mm(b.race())),
                    row("rg", "溝槽半徑", mm(b.groove())),
                ],
            );
            heading(ui, "端面圖 (裝上波產生器後)", label);
            draw(ui, 196.0, &["N"], &|pen, r| paint_oval(pen, r, outlines, set, true));
        }
    }
    ui.add_space(8.0);
}

/// The parts of a strain wave gear and how they work together, or nothing for other sets.
pub(super) fn results(ui: &mut Ui, plan: &Plan) -> bool {
    let Some(set) = Set::of(plan) else { return false };
    let cup = set.cup;
    let d = |r: f64| trim(2.0 * r, 3);
    egui::Grid::new("parts").striped(true).min_row_height(15.0).spacing([16.0, 2.0]).show(ui, |ui| {
        for h in ["零件", "數量", "齒數", "外徑", "長度／寬度", "其他尺寸"] {
            ui.label(RichText::new(h).strong());
        }
        ui.end_row();
        let bolts = |b: Option<HoleCircle>| b.map_or(String::new(), |b| format!(" · 螺栓孔 {} × Ø{} 於 Ø{}", b.count, d(b.hole), d(b.circle)));
        let bottom = match cup.bottom {
            FlexBottom::Cup => "杯形",
            FlexBottom::Hat => "禮帽形",
            FlexBottom::None => "筒形",
        };
        let driver = match set.driven.arm() {
            None => (
                "波產生器",
                1,
                "—".into(),
                [set.oval.long, 0.5 * set.driven.face_width],
                format!("橢圓 {} × {} · 周長等於 Ø{} 的圓", d(set.oval.long), d(set.oval.short), d(set.oval.round)),
            ),
            Some(a) => {
                let seat = if a.seat == Seat::Pin {
                    format!("軸銷 2 × Ø{} × {}", d(a.seats.hole), trim(a.pin_length, 3))
                } else {
                    format!("孔 2 × Ø{}", d(a.seats.hole))
                };
                let plate = if a.shape == ArmShape::Bar { format!("寬 {} · ", d(a.half[1])) } else { String::new() };
                ("轉臂", 1, "—".into(), [a.half[0], 0.5 * a.thickness], format!("{plate}{seat} · 中心距 {}", d(a.seats.circle)))
            }
        };
        let shoulder = cup.shoulder.map_or(String::new(), |s| {
            let name = s.bearing.and_then(standard_name).map_or(String::new(), |n| format!(" (裝 {n})"));
            format!(" · 肩部 Ø{} × {}{name}", d(s.r), trim(s.length, 3))
        });
        let widest = cup.flange.filter(|_| cup.bottom == FlexBottom::Hat).map_or(set.teeth.tip, |f| f.r[1]);
        let mut rows = vec![
            (
                "柔輪",
                1,
                set.flex.z.to_string(),
                [widest, 0.5 * cup.output.end.max(cup.length)],
                format!(
                    "{bottom} · 節圓 Ø{} · 內徑 Ø{} · 筒壁 {}{shoulder}{}",
                    d(set.flex.r),
                    d(cup.inner),
                    trim(cup.outer - cup.inner, 3),
                    bolts(cup.bolts)
                ),
            ),
            (
                "剛輪",
                1,
                set.ring.z.to_string(),
                [set.outer, 0.5 * set.ring.face_width],
                format!("齒頂圓 Ø{} · 節圓 Ø{} · 齒根圓 Ø{}{}", d(set.circular.tip), d(set.ring.r), d(set.circular.root), bolts(set.bolts)),
            ),
            driver,
        ];
        if let Some(b) = set.bearing {
            let name = match (set.simple(), b.made) {
                (false, true) => "柔性軸承",
                (false, false) => "柔性軸承 (不產生)",
                (true, true) => "一般軸承",
                (true, false) => "一般軸承 (不產生)",
            };
            let standard = standard_name([b.inner, b.outer, 0.5 * b.width].map(|v| 2.0 * v)).filter(|_| set.simple());
            let standard = standard.map_or(String::new(), |n| format!("型號 {n} · "));
            rows.push((
                name,
                b.units(),
                "—".into(),
                [b.outer, 0.5 * b.width],
                format!("{standard}內徑 Ø{} · 鋼珠 {} × Ø{}", d(b.inner), b.count, d(b.ball)),
            ));
        }
        for (name, count, teeth, sizes, more) in rows {
            ui.label(name);
            ui.label(count.to_string());
            ui.label(teeth);
            for v in sizes {
                ui.label(d(v));
            }
            ui.label(more);
            ui.end_row();
        }
    });
    ui.add_space(3.0);
    let mesh = &plan.meshes[0];
    let w = set.mesh;
    ui.label(format!(
        "柔輪－剛輪：約 {}% 的齒 ({} 齒) 同時嚙合 · 嚙合壓力角 {}° · 短軸處齒頂間隙 {} · 變形量 {}",
        trim(w.teeth_in_contact_percent, 1),
        trim(mesh.transverse_contact_ratio, 0),
        trim(mesh.working_pressure_angle_deg, 2),
        trim(w.tip_clearance, 3),
        trim(w.deflection, 3)
    ));
    ui.label(format!(
        "柔輪齒根下面的彎曲應變 {}% · 若改成柔輪固定、剛輪輸出，減速比 {} (轉向與輸入相同)",
        trim(w.rim_strain_percent, 3),
        trim(w.ratio_with_fixed_flexspline, 4)
    ));
    true
}
