//! Left panel: assembly type cards, parameter inputs and export settings.
//! Inputs report the legend symbol they belong to, so the legend can mark it.

use super::draw2d::{paint_bevel_teeth, paint_bore_icon, paint_chamfer_icon, paint_form_icon, paint_mode_icon, paint_outlines, paint_teeth};
use super::section::{circled, paint_seat_icon, paint_side_icon, step_key};
use super::cam::{cam_editor, disc_editor, roller_editor};
use super::arm::{arm_editor, pair_editor};
use super::wave::{bearing_editor, flex_editor, generator_editor, spline_editor};
use super::{tabs, App, ACCENT, WARN};
use crate::calc::{Features, PartPlan, Plan};
use crate::geom::fixed;
use crate::model::{format_note, mesh_tolerance, Format};
use crate::params::*;
use crate::rack::Bar;
use crate::sizing::allowed_ratios;
use crate::spokes::SpokePlan;
use crate::teeth::chamfer_limit;
use crate::turned::wall;
use eframe::egui::{self, pos2, vec2, Align2, Color32, DragValue, FontId, Response, RichText, Role, Sense, Stroke, Ui, WidgetInfo};

/// Legend symbol of the input under the pointer.
pub(super) type Hl = Option<String>;

/// ISO 54 / JIS B 1701-2 series I modules.
const MODULES: [f64; 20] =
    [0.2, 0.3, 0.4, 0.5, 0.6, 0.8, 1.0, 1.25, 1.5, 2.0, 2.5, 3.0, 4.0, 5.0, 6.0, 8.0, 10.0, 12.0, 16.0, 20.0];

/// Coarse thread tap drills for set screws.
const TAP_DRILLS: [(&str, f64); 8] =
    [("M2", 1.6), ("M2.5", 2.05), ("M3", 2.5), ("M4", 3.3), ("M5", 4.2), ("M6", 5.0), ("M8", 6.8), ("M10", 8.5)];

pub(super) fn mark(hl: &mut Hl, sym: &str, r: &Response) {
    if r.hovered() || r.dragged() || r.has_focus() {
        *hl = Some(sym.into());
    }
}

/// Gives an input a name of its own for people who only hear it, because the label beside it is
/// short or used several times.
pub(super) fn named(r: Response, name: String) -> Response {
    r.ctx.accesskit_node_builder(r.id, |node| node.set_label(name));
    r
}

/// Label + number input. A value from a file that is out of range stays as it is (and is reported)
/// instead of being changed silently.
pub(super) fn field(ui: &mut Ui, hl: &mut Hl, sym: &str, label: &str, w: DragValue<'_>) -> Response {
    let l = ui.label(label);
    let r = ui.add(w.clamp_existing_to_range(false)).labelled_by(l.id);
    mark(hl, sym, &l);
    mark(hl, sym, &r);
    r
}

pub(super) fn mm(v: &mut f64, range: std::ops::RangeInclusive<f64>, speed: f64) -> DragValue<'_> {
    DragValue::new(v).range(range).clamp_existing_to_range(false).speed(speed).max_decimals(3).suffix(" mm")
}

/// The module with the usual values. `hint`: what it means for the gears.
pub(super) fn module_field(ui: &mut Ui, hl: &mut Hl, module: &mut f64, hint: &str) {
    let l = ui.label("模數 m");
    ui.horizontal(|ui| {
        let r = ui.add(mm(module, limits::MODULE, 0.01)).labelled_by(l.id).on_hover_text(hint);
        mark(hl, "m", &l);
        mark(hl, "m", &r);
        choices(ui, "std_module", "標準值", 58.0, |ui| {
            for m in MODULES {
                if ui.selectable_label((*module - m).abs() < 1e-9, format!("m = {m}")).clicked() {
                    *module = m;
                }
            }
        });
    });
}

/// Number and size of bolt holes and the circle on which they lie. `present`: diameter of this circle, `hint`: where it lies
/// if it is chosen automatically.
pub(super) fn bolt_fields(ui: &mut Ui, hl: &mut Hl, b: &mut BoltCircle, present: Option<f64>, hint: &str) {
    ui.horizontal(|ui| {
        field(ui, hl, "n", "孔數 n", DragValue::new(&mut b.count).range(limits::BOLTS).speed(0.05));
        ui.add_space(8.0);
        field(ui, hl, "dh", "孔徑 dh", mm(&mut b.diameter, limits::MIN_STEP..=limits::MAX_LENGTH, 0.05)).on_hover_text("例如 M6 螺絲用 6.6 mm");
    });
    ui.horizontal(|ui| auto_field(ui, hl, "Dh", "孔的節圓直徑 Dh", &mut b.circle_diameter, present, hint));
}

/// Bolt holes that have just been switched on should fit into the free width.
pub(super) fn fit_bolts(b: &mut BoltCircle, free: f64) {
    if b.enabled && free > 0.0 && b.diameter > 0.6 * free {
        b.diameter = round_to((0.5 * free * 10.0).floor().max(1.0) / 10.0, 0.1);
    }
}

/// A length that is chosen automatically while it is 0. `present`: what it is then.
pub(super) fn auto_field(ui: &mut Ui, hl: &mut Hl, sym: &str, label: &str, v: &mut f64, present: Option<f64>, hint: &str) {
    let l = ui.label(label);
    mark(hl, sym, &l);
    let mut auto = *v == 0.0;
    let r = named(ui.checkbox(&mut auto, "自動").on_hover_text(hint), format!("{label} 自動"));
    mark(hl, sym, &r);
    if r.changed() {
        // small dimensions need more digits
        let present = present.unwrap_or(10.0);
        let step = if present < 0.2 { 0.001 } else if present < 1.0 { 0.01 } else { 0.1 };
        *v = if auto { 0.0 } else { round_to(present, step).max(step) };
    }
    if auto {
        ui.weak(present.map_or(String::new(), |v| format!("{} mm", round_to(v, 0.001))));
    } else {
        let r = ui.add(mm(v, limits::MIN_STEP..=limits::MAX_LENGTH, 0.1)).labelled_by(l.id);
        mark(hl, sym, &r);
    }
}

fn section(ui: &mut Ui, num: &str, title: &str) {
    ui.add_space(5.0);
    ui.horizontal(|ui| {
        ui.label(RichText::new(num).size(16.0).strong().color(ACCENT));
        ui.label(RichText::new(title).size(16.0).strong());
    });
    ui.add(egui::Separator::default().spacing(3.0));
}

/// Drop-down list of usual values for the input next to it.
pub(super) fn choices(ui: &mut Ui, id: &str, text: &str, width: f32, items: impl FnOnce(&mut Ui)) {
    let r = egui::ComboBox::from_id_salt(id).selected_text(text).width(width).show_ui(ui, items).response;
    r.widget_info(|| WidgetInfo::labeled(Role::ComboBox, true, text));
}

/// Background, border and text color of the picture buttons.
fn card_style(ui: &Ui, resp: &Response, selected: bool) -> (Color32, Stroke, Color32) {
    let v = ui.visuals();
    if selected {
        (Color32::from_rgb(228, 239, 252), Stroke::new(1.8, ACCENT), ACCENT)
    } else if resp.hovered() || resp.has_focus() {
        (v.widgets.hovered.weak_bg_fill, Stroke::new(1.0, ACCENT), v.text_color())
    } else {
        (v.extreme_bg_color, v.widgets.noninteractive.bg_stroke, v.text_color())
    }
}

impl App {
    pub(super) fn editor_panel(&mut self, ui: &mut Ui) {
        egui::Panel::bottom("export").resizable(false).frame(egui::Frame::NONE).show(ui, |ui| self.export_ui(ui));
        egui::CentralPanel::no_frame().show(ui, |ui| {
            egui::ScrollArea::vertical().auto_shrink([false, false]).show(ui, |ui| {
                // keep the content clear of the floating scroll bar
                ui.set_max_width(ui.available_width() - 8.0);
                section(ui, "①", "齒輪類型");
                self.type_cards(ui);
                let (kind, set) = (self.kind(), self.kind() != AssemblyKind::Single);
                if kind == AssemblyKind::RollerCam {
                    section(ui, "②", "傳動參數");
                    self.cam_ui(ui);
                } else if matches!(kind, AssemblyKind::StrainWave | AssemblyKind::StrainWaveLite) {
                    section(ui, "②", "齒數與齒形");
                    self.wave_ui(ui);
                } else {
                    section(ui, "②", if set { "齒形參數 (全組共用)" } else { "齒形參數" });
                    self.common_ui(ui);
                }
                if kind == AssemblyKind::Bevel {
                    section(ui, "③", "齒數與軸角");
                    self.bevel_ui(ui);
                } else if self.spec.assembly.sizing().is_some() {
                    section(ui, "③", "設計方式");
                    self.sizing_ui(ui);
                }
                let title = match kind {
                    AssemblyKind::Single => "齒輪設定",
                    AssemblyKind::RackPinion => "小齒輪、齒條設定",
                    AssemblyKind::Planetary => "各齒輪、行星架設定",
                    AssemblyKind::Worm => "蝸桿、蝸輪設定",
                    AssemblyKind::RollerCam => "凸輪、軸承盤、滾子設定",
                    AssemblyKind::StrainWave => "柔輪、剛輪、波產生器設定",
                    AssemblyKind::StrainWaveLite => "柔輪、剛輪、轉臂、軸承設定",
                    _ => "各齒輪設定",
                };
                section(ui, if self.has_design_section() { "④" } else { "③" }, title);
                self.parts_ui(ui);
                ui.add_space(10.0);
            });
        });
    }

    /// Whether the numbers of teeth or the like have a section of their own.
    fn has_design_section(&self) -> bool {
        use AssemblyKind::*;
        !matches!(self.kind(), Single | RollerCam | StrainWave | StrainWaveLite)
    }

    fn type_cards(&mut self, ui: &mut Ui) {
        const IN_A_ROW: usize = 5;
        let cur = self.kind();
        let gap = 5.0;
        let w = (ui.available_width() - (IN_A_ROW - 1) as f32 * gap) / IN_A_ROW as f32;
        let mut clicked = None;
        ui.scope(|ui| {
            ui.spacing_mut().item_spacing = vec2(gap, gap);
            for (row, kinds) in AssemblyKind::ALL.chunks(IN_A_ROW).enumerate() {
                ui.horizontal(|ui| {
                    for (i, &k) in kinds.iter().enumerate() {
                        if self.type_card(ui, row * IN_A_ROW + i, k, w, cur == k).clicked() {
                            clicked = Some(k);
                        }
                    }
                });
            }
        });
        if let Some(k) = clicked {
            self.switch_kind(k);
        }
    }

    fn type_card(&self, ui: &mut Ui, i: usize, k: AssemblyKind, w: f32, selected: bool) -> Response {
        let (rect, resp) = ui.allocate_exact_size(vec2(w, 82.0), Sense::click());
        resp.widget_info(|| WidgetInfo::selected(Role::RadioButton, true, selected, k.label_zh()));
        let (bg, border, ink) = card_style(ui, &resp, selected);
        let p = ui.painter_at(rect);
        p.rect(rect.shrink(1.0), 7.0, bg, border, egui::StrokeKind::Middle);
        let art = egui::Rect::from_min_max(rect.min + vec2(6.0, 7.0), rect.max - vec2(6.0, 23.0));
        let _ = paint_outlines(&p, art, &self.illus[i], bg, Color32::from_gray(50));
        p.text(rect.center_bottom() - vec2(0.0, 12.0), Align2::CENTER_CENTER, k.short_zh(), FontId::proportional(13.0), ink);
        resp.on_hover_text(match k {
            AssemblyKind::Single => "單一外齒輪",
            AssemblyKind::Pair => "兩個互相嚙合的外齒輪 (小齒輪 + 大齒輪)",
            AssemblyKind::Internal => "內齒輪 (環齒輪) 與在其內部嚙合的小齒輪",
            AssemblyKind::Planetary => "太陽輪 + 行星輪 + 內齒輪 (環齒輪)",
            AssemblyKind::RackPinion => "小齒輪 + 齒條，把轉動變成直線移動",
            AssemblyKind::Worm => "蝸桿 + 蝸輪，兩軸垂直交錯，一級就有很大的減速比",
            AssemblyKind::Bevel => "兩個傘齒輪 (斜齒輪)，兩軸相交，預設軸角 90°",
            AssemblyKind::RollerCam => "圓柱螺旋槽凸輪 + 平面軸承盤，滾子在槽中滾動，等速、無背隙",
            AssemblyKind::StrainWave => "波產生器 + 柔輪 + 剛輪，薄壁柔輪變形嚙合，一級就有 50 ~ 160 的減速比",
            AssemblyKind::StrainWaveLite => "簡化的諧波減速：柔輪裡面用轉臂上的兩個一般軸承，代替橢圓凸輪與柔性軸承",
        })
    }

    /// Spur / helical / herringbone, with helix angle and hand.
    fn tooth_type_ui(&mut self, ui: &mut Ui) {
        let first = match self.kind() {
            AssemblyKind::Single => "",
            AssemblyKind::Planetary => "太陽輪",
            _ => "小齒輪",
        };
        let kind = self.kind();
        let c = &mut self.spec.common;
        let hl = &mut self.hl;
        if kind == AssemblyKind::Worm {
            // the angle follows from the size of the worm
            ui.horizontal(|ui| hand_choice(ui, hl, "γ", "旋向", "蝸桿與蝸輪的旋向相同；左旋會讓蝸輪反方向轉", &mut c.helix_hand));
            ui.add_space(2.0);
            return;
        }
        // the teeth of bevel gears turn around a cone and cannot come back
        let types: &[ToothType] = match kind {
            AssemblyKind::Bevel => &[ToothType::Straight, ToothType::Spiral],
            _ => &[ToothType::Spur, ToothType::Helical, ToothType::Herringbone],
        };
        let cur = match (ToothType::of(c), kind) {
            (ToothType::Spur, AssemblyKind::Bevel) => ToothType::Straight,
            (_, AssemblyKind::Bevel) => ToothType::Spiral,
            (t, _) => t,
        };
        let w = (ui.available_width() - 8.0 * (types.len() - 1) as f32) / types.len() as f32;
        ui.horizontal(|ui| {
            ui.spacing_mut().item_spacing.x = 8.0;
            for &t in types {
                let r = tooth_button(ui, t, w, c.helix_hand, cur == t);
                let plain = matches!(t, ToothType::Spur | ToothType::Straight);
                if !plain {
                    mark(hl, "β", &r);
                }
                if r.clicked() && cur != t {
                    if self.helix_edited.is_none() || plain {
                        c.helix_angle = t.usual_angle();
                    } else if c.helix_angle == 0.0 {
                        c.helix_angle = self.helix_edited.unwrap();
                    }
                    c.herringbone = t == ToothType::Herringbone;
                }
            }
        });
        if c.helix_angle > 0.0 {
            ui.add_space(2.0);
            ui.horizontal(|ui| {
                let hint = match kind {
                    AssemblyKind::Bevel => "齒線與通往錐頂的直線之間的夾角，整個齒寬都一樣。螺旋傘齒輪常用 35°",
                    _ => "節圓上的螺旋角。斜齒輪常用 8°~20°，人字齒輪常用 25°~40°",
                };
                let r = field(ui, hl, "β", "螺旋角 β", DragValue::new(&mut c.helix_angle).range(0.5..=*limits::HELIX_ANGLE.end()).speed(0.1).max_decimals(3).suffix(" °"))
                    .on_hover_text(hint);
                if r.changed() {
                    self.helix_edited = Some(c.helix_angle);
                }
                ui.add_space(8.0);
                let what = format!("{first}{}旋向", if cur == ToothType::Herringbone { "左半" } else { "" });
                hand_choice(ui, hl, "β", &what, "嚙合的另一個齒輪會自動使用正確的旋向", &mut c.helix_hand);
            });
        }
        ui.add_space(4.0);
    }

    fn common_ui(&mut self, ui: &mut Ui) {
        self.tooth_type_ui(ui);
        let [module, width, width_hint] = match self.kind() {
            AssemblyKind::Worm => {
                ["蝸桿的軸向模數，也是蝸輪的端面模數；蝸輪節圓直徑 d = z × m", "蝸輪厚度 b", "蝸輪的齒寬 (不含肩部)；蝸桿的齒長在下面設定"]
            }
            AssemblyKind::Bevel => {
                ["大端的模數 (螺旋齒時為法向)；大端節圓直徑 d = z × m / cos β", "齒寬 b", "沿著節圓錐量的齒長，通常不超過外錐距 Re 的 1/3"]
            }
            _ => ["法向模數；節圓直徑 d = z × m / cos β", "厚度 b", "齒寬 (不含肩部)"],
        };
        let c = &mut self.spec.common;
        let hl = &mut self.hl;
        egui::Grid::new("common").num_columns(4).spacing([8.0, 5.0]).show(ui, |ui| {
            module_field(ui, hl, &mut c.module, module);
            field(ui, hl, "α", "壓力角 α", DragValue::new(&mut c.pressure_angle).range(limits::PRESSURE_ANGLE).speed(0.1).suffix(" °"))
                .on_hover_text("漸開線齒形，標準值 20°");
            ui.end_row();
            field(ui, hl, "b", width, mm(&mut c.face_width, limits::FACE_WIDTH, 0.1)).on_hover_text(width_hint);
            field(ui, hl, "backlash", "背隙", mm(&mut c.backlash, 0.0..=c.module, 0.002))
                .on_hover_text("每對嚙合在節圓上的背隙；兩個齒輪各減薄一半");
            ui.end_row();
        });
        egui::CollapsingHeader::new("進階：齒冠、齒根與圓角係數").default_open(false).show(ui, |ui| {
            egui::Grid::new("rack").num_columns(2).spacing([14.0, 6.0]).show(ui, |ui| {
                field(ui, hl, "ha", "齒冠係數 ha*", DragValue::new(&mut c.addendum_coef).range(limits::ADDENDUM).speed(0.005));
                ui.end_row();
                field(ui, hl, "hf", "齒根係數 hf*", DragValue::new(&mut c.dedendum_coef).range(limits::DEDENDUM).speed(0.005));
                ui.end_row();
                field(ui, hl, "rho", "齒根圓角係數 ρ*", DragValue::new(&mut c.root_fillet_coef).range(limits::ROOT_FILLET).speed(0.005))
                    .on_hover_text("刀具齒頂的圓角半徑 / 模數，0 = 尖角；喉形蝸輪與傘齒輪最少 0.02。圓角不能超過頂隙容許的大小，太大時會自動縮小");
                ui.end_row();
            });
            if ui.small_button("恢復標準值 (1.0 / 1.25 / 0.38)").clicked() {
                let d = Common::default();
                (c.addendum_coef, c.dedendum_coef, c.root_fillet_coef) = (d.addendum_coef, d.dedendum_coef, d.root_fillet_coef);
            }
        });
    }

    /// Numbers of teeth and shaft angle of bevel gears, whose axes have no distance.
    fn bevel_ui(&mut self, ui: &mut Ui) {
        let plan = self.plan.as_ref().ok();
        let hl = &mut self.hl;
        let Assembly::Bevel { shaft_angle, profile_shift, pinion, gear } = &mut self.spec.assembly else { return };
        egui::Grid::new("bevel").num_columns(4).spacing([8.0, 5.0]).show(ui, |ui| {
            for (label, part) in [("小齒輪齒數 z1", pinion), ("大齒輪齒數 z2", gear)] {
                field(ui, hl, "z", label, DragValue::new(&mut part.teeth).range(limits::TEETH).speed(0.1));
            }
            ui.end_row();
            field(ui, hl, "Σ", "軸角 Σ", DragValue::new(shaft_angle).range(limits::SHAFT_ANGLE).speed(0.2).max_decimals(4).suffix(" °"))
                .on_hover_text("兩軸之間的夾角，最常用 90°");
            field(ui, hl, "x", "轉位 x1", DragValue::new(profile_shift).range(limits::BEVEL_SHIFT).speed(0.005).max_decimals(4))
                .on_hover_text("小齒輪的轉位係數，大齒輪自動使用 −x1，軸角與節圓錐都不變。正值使小齒輪的齒根變厚並避免根切");
            ui.end_row();
        });
        let Some((plan, [b1, b2])) = plan.and_then(|p| Some((p, [p.parts[0].gear.bevel()?, p.parts.get(1)?.gear.bevel()?]))) else { return };
        ui.label(
            RichText::new(format!(
                "→ 減速比 {:.4} · 外錐距 Re = {:.3} mm (齒寬建議最多 {:.1})\n→ 節錐角 δ1 = {:.3}°，δ2 = {:.3}°",
                plan.ratio.as_ref().map_or(0.0, |r| r.1),
                b1.distance,
                (b1.distance / 3.0 * 10.0).floor() / 10.0,
                b1.pitch.to_degrees(),
                b2.pitch.to_degrees()
            ))
            .color(ACCENT),
        );
    }

    /// Size of a gear set: numbers of teeth or center distance.
    fn sizing_ui(&mut self, ui: &mut Ui) {
        let kind = self.kind();
        let is_rack = kind == AssemblyKind::RackPinion;
        let [name1, name2] = match kind {
            AssemblyKind::Internal => ["小齒輪", "內齒輪"],
            AssemblyKind::Planetary => ["太陽輪", "行星輪"],
            AssemblyKind::RackPinion => ["小齒輪", "齒條"],
            AssemblyKind::Worm => ["蝸桿", "蝸輪"],
            _ => ["小齒輪", "大齒輪"],
        };
        let is_worm = kind == AssemblyKind::Worm;
        let plan = self.plan.as_ref().ok();
        let teeth = |name: &str| plan.and_then(|p| p.parts.iter().find(|pp| pp.role.starts_with(name))).map_or((0, 0.0), |p| (p.gear.z, p.gear.shift()));
        // pitch diameter and lead angle of the worm
        let (d1, lead) = plan.map_or((0.0, 0.0), |p| (2.0 * p.parts[0].gear.r, 90.0 - p.parts[0].gear.beta.to_degrees()));
        let ((z1, x1), (z2, x2), ring) = (teeth(name1), teeth(name2), teeth("內齒輪").0);
        let distance = plan.and_then(|p| p.meshes.first()).map(|m| m.center_distance);
        // for a rack its travel per turn
        let ratio = plan.and_then(|p| p.ratio.as_ref()).map(|r| r.1);
        let (hl, reach) = (&mut self.hl, self.reach);
        let assembly = &mut self.spec.assembly;
        let Some(sizing) = assembly.sizing_mut() else { return };

        let gap = 8.0;
        let w = (ui.available_width() - gap) / 2.0;
        ui.horizontal(|ui| {
            ui.spacing_mut().item_spacing.x = gap;
            for mode in [SizingMode::Teeth, SizingMode::CenterDistance] {
                let r = mode_button(ui, mode, w, sizing.mode == mode);
                mark(hl, if mode == SizingMode::Teeth { "z" } else { "a" }, &r);
                if r.clicked() {
                    sizing.mode = mode;
                    // a file may lack these numbers: start from the present gears
                    let ratio = ratio.filter(|_| !is_rack);
                    for (v, present, step) in [(&mut sizing.center_distance, distance, 1e-9), (&mut sizing.ratio, ratio, 0.0001)] {
                        if *v == 0.0 {
                            *v = present.map_or(0.0, |p| round_to(p, step));
                        }
                    }
                }
            }
        });
        ui.add_space(4.0);
        let by_distance = sizing.mode == SizingMode::CenterDistance;
        let mut take_over = false;
        if by_distance {
            egui::Grid::new("distance").num_columns(2).spacing([14.0, 6.0]).show(ui, |ui| {
                let l = ui.label("中心距 a");
                mark(hl, "a", &l);
                ui.horizontal(|ui| {
                    let mut r = ui.add(mm(&mut sizing.center_distance, limits::CENTER_DISTANCE, 0.05)).labelled_by(l.id);
                    if is_rack {
                        r = r.on_hover_text("小齒輪軸心到齒條節線的距離");
                    }
                    mark(hl, "a", &r);
                    if !sizing.keep_teeth && is_rack {
                        ui.weak("軸心到齒條節線");
                    } else if !sizing.keep_teeth {
                        let hint = if kind == AssemblyKind::Planetary {
                            "太陽輪輸入、行星架輸出、內齒輪固定：i = 1 + 內齒輪齒數 / 太陽輪齒數".to_string()
                        } else {
                            format!("i = {name2}齒數 / {name1}{}", if is_worm { "頭數" } else { "齒數" })
                        };
                        ui.add_space(8.0);
                        field(ui, hl, "i", "減速比 i", DragValue::new(&mut sizing.ratio).range(allowed_ratios(kind)).speed(0.01).max_decimals(4)).on_hover_text(hint);
                    } else if let Some((lo, hi)) = reach {
                        ui.weak(format!("可用 {lo:.2} ~ {hi:.2} mm"));
                    }
                });
                ui.end_row();
                ui.label("齒數");
                ui.horizontal(|ui| {
                    let (label, hint) = if is_rack { ("自動選擇", "自動選擇轉位最小的齒數") } else { ("依減速比自動", "自動選擇最接近減速比的齒數") };
                    ui.radio_value(&mut sizing.keep_teeth, false, label).on_hover_text(hint);
                    ui.radio_value(&mut sizing.keep_teeth, true, "自訂齒數").on_hover_text("使用自己指定的齒數，只用轉位來配合中心距");
                    let hint = "把算出的齒數與轉位係數填入齒數模式，方便再微調";
                    take_over = ui.add_enabled(distance.is_some(), egui::Button::new("帶入齒數模式").small()).on_hover_text(hint).clicked();
                });
                ui.end_row();
            });
        }
        let own_teeth = !by_distance || sizing.keep_teeth;
        ui.horizontal(|ui| {
            // the starts of a worm are never chosen automatically
            if let Assembly::Worm { worm, .. } = assembly {
                field(ui, hl, "z", "蝸桿頭數 z1", DragValue::new(&mut worm.starts).range(limits::STARTS).speed(0.05))
                    .on_hover_text("並排的螺紋數，常用 1~6。蝸桿每轉一圈，蝸輪轉過這麼多齒");
                ui.add_space(10.0);
            }
            let first = is_worm as usize;
            for (i, (z, _)) in assembly.main_gears_mut().into_iter().enumerate().filter(|_| own_teeth) {
                let label = format!("{}齒數 z{}", [name1, name2][first + i], first + i + 1);
                field(ui, hl, "z", &label, DragValue::new(z).range(limits::TEETH).speed(0.1));
                ui.add_space(10.0);
            }
        });
        if let Assembly::Planetary { planet_count, .. } = assembly {
            ui.horizontal(|ui| {
                field(ui, hl, "N", "行星輪數量 N", DragValue::new(planet_count).range(limits::PLANETS).speed(0.05));
            });
        }
        // what follows from the inputs
        if let (Some(a), Some(i)) = (distance, ratio) {
            let ring = if kind == AssemblyKind::Planetary { format!(" · 內齒輪 {ring} 齒") } else { String::new() };
            let text = if is_rack {
                let gear = if by_distance { format!("→ {name1} {z1} 齒 · 轉位 x1 = {}\n", fixed(x1, 3)) } else { format!("→ 中心距 {a:.4} mm\n") };
                format!("{gear}→ {name1}每轉一圈，齒條移動 {i:.4} mm")
            } else if is_worm && by_distance {
                format!(
                    "→ 蝸輪 {z2} 齒 · 轉位 x2 = {} · 蝸桿節圓直徑 {} mm\n→ 減速比 {i:.4} · 導程角 {lead:.3}°",
                    fixed(x2, 3),
                    round_to(d1, 0.001)
                )
            } else if is_worm {
                format!("→ 中心距 {a:.4} mm · 減速比 {i:.4} · 導程角 {lead:.3}°")
            } else if by_distance {
                format!("→ {name1} {z1} 齒 · {name2} {z2} 齒{ring}\n→ 減速比 {i:.4} · 轉位 x1 = {}，x2 = {}", fixed(x1, 3), fixed(x2, 3))
            } else {
                format!("→ 中心距 {a:.4} mm · 減速比 {i:.4}{ring}")
            };
            ui.label(RichText::new(text).color(ACCENT));
        }
        if take_over {
            let found = [(z1, x1), (z2, x2)];
            for ((z, x), found) in assembly.main_gears_mut().into_iter().zip(&found[is_worm as usize..]) {
                (*z, *x) = *found;
            }
            if let Assembly::Worm { worm, .. } = assembly {
                worm.pitch_diameter = d1;
            }
            assembly.sizing_mut().unwrap().mode = SizingMode::Teeth;
        }
    }

    fn parts_ui(&mut self, ui: &mut Ui) {
        let tabs = tabs(self.kind());
        self.sel = self.sel.min(tabs.len() - 1);
        if tabs.len() > 1 {
            ui.horizontal(|ui| {
                for (i, (label, _)) in tabs.iter().enumerate() {
                    if ui.selectable_label(self.sel == i, RichText::new(*label).size(14.0)).clicked() {
                        self.sel = i;
                    }
                }
            });
            ui.add_space(4.0);
        }
        let name = tabs[self.sel].1;
        let plan = self.plan.as_ref().ok();
        let pp = plan.and_then(|p| p.parts.iter().find(|pp| pp.name == name)).cloned();
        let hl = &mut self.hl;
        let sizing = self.spec.assembly.sizing();
        let cx = Context {
            pp: pp.as_ref(),
            set: sizing.is_some(),
            by_distance: sizing.is_some_and(|s| s.mode == SizingMode::CenterDistance),
            face_width: self.spec.common.face_width,
            chamfers: &[ChamferEdges::Tip, ChamferEdges::Profile],
        };
        match (&mut self.spec.assembly, self.sel) {
            (Assembly::Single { gear }, _) => gear_editor(ui, hl, gear, &cx),
            (Assembly::Pair { pinion, .. }, 0) => gear_editor(ui, hl, pinion, &cx),
            (Assembly::Pair { gear, .. }, _) => gear_editor(ui, hl, gear, &cx),
            (Assembly::Internal { pinion, .. }, 0) => gear_editor(ui, hl, pinion, &cx),
            (Assembly::Planetary { sun, .. }, 0) => gear_editor(ui, hl, sun, &cx),
            (Assembly::Planetary { planet, .. }, 1) => gear_editor(ui, hl, planet, &cx),
            (Assembly::Internal { ring, .. }, _) => ring_editor(ui, hl, ring, false, &cx),
            (Assembly::Planetary { ring, .. }, 2) => ring_editor(ui, hl, ring, true, &cx),
            (Assembly::Planetary { carrier, .. }, _) => carrier_editor(ui, hl, carrier, plan),
            (Assembly::RackPinion { pinion, .. }, 0) => gear_editor(ui, hl, pinion, &cx),
            (Assembly::RackPinion { rack, .. }, _) => rack_editor(ui, hl, rack, &cx),
            (Assembly::Worm { worm, .. }, 0) => worm_editor(ui, hl, worm, self.spec.common.module, &cx),
            (Assembly::Worm { wheel, .. }, _) => wheel_editor(ui, hl, wheel, &cx),
            (Assembly::Bevel { pinion, .. }, 0) => bevel_editor(ui, hl, pinion, &cx),
            (Assembly::Bevel { gear, .. }, _) => bevel_editor(ui, hl, gear, &cx),
            (Assembly::RollerCam { cam, .. }, 0) => cam_editor(ui, hl, cam, plan, &cx),
            (Assembly::RollerCam { disc, .. }, 1) => disc_editor(ui, hl, disc, plan, &cx),
            (Assembly::RollerCam { rollers, .. }, _) => roller_editor(ui, hl, rollers, plan),
            (Assembly::StrainWave { flexspline, .. }, 0) => flex_editor(ui, hl, flexspline, plan, &cx),
            (Assembly::StrainWave { circular_spline, .. }, 1) => spline_editor(ui, hl, circular_spline, plan),
            (Assembly::StrainWave { generator, .. }, 2) => generator_editor(ui, hl, generator, plan, &cx),
            (Assembly::StrainWave { bearing, .. }, _) => bearing_editor(ui, hl, bearing, plan),
            (Assembly::StrainWaveLite { flexspline, .. }, 0) => flex_editor(ui, hl, flexspline, plan, &cx),
            (Assembly::StrainWaveLite { circular_spline, .. }, 1) => spline_editor(ui, hl, circular_spline, plan),
            (Assembly::StrainWaveLite { arm, .. }, 2) => arm_editor(ui, hl, arm, plan, &cx),
            (Assembly::StrainWaveLite { bearings, .. }, _) => pair_editor(ui, hl, bearings, plan),
        }
    }

    fn export_ui(&mut self, ui: &mut Ui) {
        section(ui, if self.has_design_section() { "⑤" } else { "④" }, "輸出檔案");
        ui.horizontal(|ui| {
            ui.radio_value(&mut self.fmt, Format::Step, "STEP (.step / .stp)").on_hover_text("精確曲面實體，給 CAD 使用");
            ui.radio_value(&mut self.fmt, Format::Stl, "STL (.stl)").on_hover_text("三角網格，給 3D 列印使用");
            if self.kind() != AssemblyKind::Single {
                let possible = !self.only_flexspline();
                ui.add_enabled(possible, egui::Checkbox::new(&mut self.separate, "各零件分開存檔"))
                    .on_hover_text("不勾選：依組裝位置存成一個檔案\n勾選：每種零件各存一個檔案 (相同的行星輪、滾子只存一個)");
            }
        });
        if self.kind().has_flexspline() {
            ui.checkbox(&mut self.round_flexspline, "只輸出柔輪（正圓，未變形）")
                .on_hover_text("只存柔輪一個檔案，是加工或列印用的正圓形狀\n組合檔裡的柔輪是被波產生器撐開後的形狀");
        }
        if self.fmt == Format::Stl {
            ui.horizontal(|ui| {
                let l = ui.label("網格精度");
                ui.checkbox(&mut self.tol_auto, "自動");
                if self.tol_auto {
                    self.tol = mesh_tolerance(&self.spec, None).unwrap_or(self.tol);
                    ui.weak(format!("{} mm", self.tol));
                } else {
                    ui.add(DragValue::new(&mut self.tol).range(limits::TOLERANCE).speed(0.0005).max_decimals(4).suffix(" mm"))
                        .labelled_by(l.id);
                }
            })
            .response
            .on_hover_text("網格與真實曲面的最大弦高誤差；數值越小檔案越大");
        }
        if let Some(note) = self.plan.as_ref().ok().and_then(|p| format_note(p, self.fmt)) {
            ui.colored_label(WARN, format!("⚠ {note}"));
        }
        ui.add_space(4.0);
        let blocked = self.export_blocked().map(String::from);
        let label = if self.fmt == Format::Step { "匯出 STEP…" } else { "匯出 STL…" };
        let btn = egui::Button::new(RichText::new(label).size(16.0).strong().color(Color32::WHITE))
            .fill(if blocked.is_none() { ACCENT } else { Color32::from_gray(150) });
        let size = vec2(ui.available_width(), 36.0);
        let r = ui.add_enabled_ui(blocked.is_none(), |ui| ui.add_sized(size, btn)).inner;
        if r.on_disabled_hover_text(blocked.unwrap_or_default()).clicked() {
            self.export();
        }
        ui.add_space(6.0);
    }
}

#[derive(Clone, Copy, PartialEq)]
enum ToothType {
    Spur,
    Helical,
    Herringbone,
    /// Bevel gears.
    Straight,
    Spiral,
}

impl ToothType {
    fn of(c: &Common) -> Self {
        if c.helix_angle <= 0.0 {
            ToothType::Spur
        } else if c.herringbone {
            ToothType::Herringbone
        } else {
            ToothType::Helical
        }
    }

    fn label(self) -> &'static str {
        match self {
            ToothType::Spur => "正齒輪",
            ToothType::Helical => "斜齒輪",
            ToothType::Herringbone => "人字齒輪",
            ToothType::Straight => "直齒",
            ToothType::Spiral => "螺旋齒",
        }
    }

    fn usual_angle(self) -> f64 {
        match self {
            ToothType::Spur | ToothType::Straight => 0.0,
            ToothType::Helical => 15.0,
            ToothType::Herringbone => 30.0,
            ToothType::Spiral => 35.0,
        }
    }
}

/// Right-handed or left-handed. `sym`: where the legend shows it.
pub(super) fn hand_choice(ui: &mut Ui, hl: &mut Hl, sym: &str, label: &str, hint: &str, hand: &mut Hand) {
    let l = ui.label(label).on_hover_text(hint);
    mark(hl, sym, &l);
    for (value, name) in [(Hand::Right, "右旋"), (Hand::Left, "左旋")] {
        let r = ui.radio_value(hand, value, name);
        mark(hl, sym, &r);
    }
}

/// Picture button for one way to give the size of a gear set.
fn mode_button(ui: &mut Ui, mode: SizingMode, w: f32, selected: bool) -> Response {
    let (title, sub) = match mode {
        SizingMode::Teeth => ("齒數模式", "輸入齒數，算出中心距"),
        SizingMode::CenterDistance => ("中心距模式", "輸入中心距，算出齒數"),
    };
    let (rect, resp) = ui.allocate_exact_size(vec2(w, 48.0), Sense::click());
    resp.widget_info(|| WidgetInfo::selected(Role::RadioButton, true, selected, title));
    let (bg, border, ink) = card_style(ui, &resp, selected);
    let p = ui.painter_at(rect);
    p.rect(rect.shrink(1.0), 6.0, bg, border, egui::StrokeKind::Middle);
    paint_mode_icon(&p, egui::Rect::from_min_size(rect.min + vec2(7.0, 6.0), vec2(44.0, 36.0)), mode, ink);
    let x = rect.left() + 57.0;
    p.text(pos2(x, rect.top() + 16.0), Align2::LEFT_CENTER, title, FontId::proportional(14.0), ink);
    p.text(pos2(x, rect.top() + 34.0), Align2::LEFT_CENTER, sub, FontId::proportional(11.0), ui.visuals().weak_text_color());
    resp
}

/// Tooth type button with a side view of the teeth.
fn tooth_button(ui: &mut Ui, t: ToothType, w: f32, hand: Hand, selected: bool) -> Response {
    let (rect, resp) = ui.allocate_exact_size(vec2(w, 66.0), Sense::click());
    resp.widget_info(|| WidgetInfo::selected(Role::RadioButton, true, selected, t.label()));
    let (bg, border, ink) = card_style(ui, &resp, selected);
    let p = ui.painter_at(rect);
    p.rect(rect.shrink(1.0), 6.0, bg, border, egui::StrokeKind::Middle);
    let art = egui::Rect::from_center_size(pos2(rect.center().x, rect.top() + 25.0), vec2(w * 0.56, 34.0));
    let beta = t.usual_angle().to_radians() as f32;
    if matches!(t, ToothType::Straight | ToothType::Spiral) {
        paint_bevel_teeth(&p, art, beta, hand, ink);
    } else {
        paint_teeth(&p, art, beta, t == ToothType::Herringbone, hand, ink);
    }
    p.text(pos2(rect.center().x, rect.bottom() - 12.0), Align2::CENTER_CENTER, t.label(), FontId::proportional(14.0), ink);
    resp.on_hover_text(match t {
        ToothType::Spur => "齒與軸平行",
        ToothType::Helical => "齒依螺旋角傾斜，嚙合較平順，會產生軸向力",
        ToothType::Herringbone => "左右兩半螺旋方向相反 (V 形齒)，軸向力互相抵銷",
        ToothType::Straight => "齒線指向錐頂",
        ToothType::Spiral => "齒線繞著錐面傾斜 (螺旋傘齒輪)，嚙合較平順，會產生軸向力",
    })
}

/// Largest radius the bore reaches (corners of square / hex bores).
pub(super) fn bore_reach(b: &Bore) -> f64 {
    if !b.enabled {
        return 0.0;
    }
    match b.shape {
        BoreShape::Round => b.size / 2.0,
        BoreShape::Square => b.size / 2.0 * 2f64.sqrt(),
        BoreShape::Hex => b.size / 3f64.sqrt(),
    }
}

/// Rounds to a multiple of `step` (0.5 or a power of ten) without digits like 7.300000000000001.
pub(super) fn round_to(v: f64, step: f64) -> f64 {
    (v / step).round() / (1.0 / step).round()
}

/// What the editor of one gear needs to know about the rest.
pub(super) struct Context<'a> {
    pub pp: Option<&'a PartPlan>,
    /// The gear belongs to a set; its number of teeth is edited there.
    pub set: bool,
    /// The profile shift follows from the center distance.
    pub by_distance: bool,
    /// Common face width.
    pub face_width: f64,
    /// Kinds of chamfers that are possible.
    pub chamfers: &'a [ChamferEdges],
}

/// Profile shift, read-only if it follows from the center distance.
fn shift_field(ui: &mut Ui, hl: &mut Hl, x: &mut f64, calculated: bool, cx: &Context) {
    if calculated {
        let l = ui.label("轉位 x");
        mark(hl, "x", &l);
        let x = cx.pp.map_or("—".to_string(), |p| fixed(p.gear.shift(), 4));
        ui.label(format!("{x} (自動)")).on_hover_text("由中心距決定");
    } else {
        field(ui, hl, "x", "轉位 x", DragValue::new(x).range(limits::PROFILE_SHIFT).speed(0.005).max_decimals(4))
            .on_hover_text("轉位係數，轉位量 = x × m。正轉位使齒根變厚並避免根切，負轉位使齒變薄");
    }
}

/// A gear's own face width (0 = the common one).
fn width_field(ui: &mut Ui, hl: &mut Hl, own: &mut f64, cx: &Context) {
    if !cx.set && *own == 0.0 {
        return; // the common face width is the only one
    }
    ui.add_space(8.0);
    let l = ui.label("厚度 b");
    mark(hl, "b", &l);
    let mut common = *own == 0.0;
    let r = ui.checkbox(&mut common, "同共用").on_hover_text("取消勾選即可給這個齒輪不同的厚度；各齒輪以厚度中央對齊");
    mark(hl, "b", &r);
    if r.changed() {
        *own = if common { 0.0 } else { cx.face_width };
    }
    if common {
        ui.weak(format!("{} mm", cx.face_width));
    } else {
        let r = ui.add(mm(own, limits::FACE_WIDTH, 0.1)).labelled_by(l.id);
        mark(hl, "b", &r);
    }
}

/// Largest size of a chamfer, unknown while there is an error.
fn largest_chamfer(c: &Chamfer, cx: &Context) -> Option<f64> {
    let mut g = cx.pp?.gear.clone();
    g.chamfer = c.clone();
    Some(chamfer_limit(&g)).filter(|max| *max >= limits::MIN_CHAMFER)
}

/// Check boxes for the chamfers of both end faces.
fn chamfer_checks(ui: &mut Ui, hl: &mut Hl, c: &mut Chamfer, cx: &Context) {
    if cx.chamfers.is_empty() {
        return;
    }
    let before = c.clone();
    for (on, title) in [(&mut c.left, "左面導角"), (&mut c.right, "右面導角")] {
        let r = ui.checkbox(on, RichText::new(title).strong()).on_hover_text("在這一側端面的齒形邊緣做 45° 導角");
        mark(hl, "C", &r);
    }
    if *c != before && (c.left || c.right) {
        // a size nobody has chosen yet follows the module
        if let (false, false, Some(pp)) = (before.left, before.right, cx.pp) {
            if c.size == Chamfer::default().size {
                c.size = round_to(0.25 * pp.gear.mn, 0.01).max(limits::MIN_CHAMFER);
            }
        }
        fit_chamfer(c, cx);
    }
}

/// Makes a chamfer that got too large smaller.
fn fit_chamfer(c: &mut Chamfer, cx: &Context) {
    if let Some(max) = largest_chamfer(c, cx).filter(|max| c.size > *max) {
        c.size = round_to(0.8 * max, 0.01).clamp(limits::MIN_CHAMFER, max);
    }
}

/// Kind and size of the chamfers, two rows of a grid.
fn chamfer_rows(ui: &mut Ui, hl: &mut Hl, c: &mut Chamfer, cx: &Context) {
    if !(c.left || c.right) {
        return;
    }
    let size = |ui: &mut Ui, hl: &mut Hl, c: &mut Chamfer| {
        field(ui, hl, "C", "大小 C", mm(&mut c.size, limits::MIN_CHAMFER..=limits::MAX_LENGTH, 0.01));
        if let Some(max) = largest_chamfer(c, cx) {
            ui.weak(format!("最大 {max} mm"));
        }
    };
    ui.label("導角");
    // a file may contain what is impossible: then the other choice is needed
    if cx.chamfers == [ChamferEdges::Tip] && c.edges == ChamferEdges::Tip {
        ui.horizontal(|ui| size(ui, hl, c));
        ui.end_row();
        return;
    }
    ui.horizontal(|ui| {
        for (edges, label, hint) in [
            (ChamferEdges::Tip, "齒頂", "只有齒頂的邊緣，和車床車削的導角相同"),
            (ChamferEdges::Profile, "整圈齒形", "整圈齒形的邊緣：齒頂、齒面與齒根"),
        ] {
            let draw = |p: &egui::Painter, at, ink| paint_chamfer_icon(p, at, edges, ink);
            let r = picture_button(ui, label, label, 108.0, 20.0, c.edges == edges, &draw).on_hover_text(hint);
            mark(hl, "C", &r);
            if r.clicked() {
                c.edges = edges;
                fit_chamfer(c, cx);
            }
        }
    });
    ui.end_row();
    ui.label("");
    ui.horizontal(|ui| size(ui, hl, c));
    ui.end_row();
}

/// Sizes of the bore must fit the thinnest section around it with this radius.
pub(super) fn fit_bore(b: &mut Bore, thinnest: f64, step: f64) {
    if bore_reach(b) > 0.7 * thinnest {
        b.size = round_to(0.7 * thinnest, step).max(step);
    }
}

/// Shape, size and depth of a bore, rows of a grid. `length`: of the whole part; `side`: from where
/// a blind hole usually goes in.
pub(super) fn bore_rows(ui: &mut Ui, hl: &mut Hl, title: &str, b: &mut Bore, length: f64, side: Side) {
    ui.label(title);
    ui.horizontal(|ui| {
        for (shape, label) in [(BoreShape::Round, "圓形"), (BoreShape::Square, "方形"), (BoreShape::Hex, "六角形")] {
            let draw = |p: &egui::Painter, at, ink| paint_bore_icon(p, at, 7.0, shape, Stroke::new(1.6, ink));
            let r = picture_button(ui, label, label, 82.0, 17.0, b.shape == shape, &draw);
            mark(hl, "B", &r);
            if r.clicked() {
                b.shape = shape;
            }
        }
    });
    ui.end_row();
    ui.label("");
    ui.horizontal(|ui| {
        let label = if b.shape == BoreShape::Round { "直徑 B" } else { "對邊寬 B" };
        field(ui, hl, "B", label, mm(&mut b.size, 0.1..=limits::MAX_LENGTH, 0.05));
        ui.add_space(6.0);
        let mut through = b.depth == 0.0;
        let r = ui.checkbox(&mut through, "貫穿").on_hover_text("取消勾選就是盲孔，可以指定深度和從哪一端鑽入");
        mark(hl, "Bh", &r);
        if r.changed() {
            b.depth = if through { 0.0 } else { round_to(0.5 * length, 0.1).max(0.1) };
            b.side = side;
        }
    });
    ui.end_row();
    if b.depth != 0.0 {
        ui.label("");
        ui.horizontal(|ui| {
            field(ui, hl, "Bh", "深度 Bh", mm(&mut b.depth, limits::MIN_STEP..=limits::MAX_LENGTH, 0.1));
            ui.add_space(6.0);
            for (side, label) in [(Side::Left, "由左端"), (Side::Right, "由右端")] {
                let r = ui.radio_value(&mut b.side, side, label);
                mark(hl, "Bh", &r);
            }
        });
        ui.end_row();
    }
}

/// Sections of a shaft, a row of a grid for each, and a button for one more. `shaft` is 左, 右 or
/// 架, `inside` the radius that a bore needs.
pub(super) fn shaft_rows(ui: &mut Ui, hl: &mut Hl, shaft: &str, title: &str, steps: &mut Vec<ShaftStep>, inside: f64) {
    if steps.is_empty() {
        return;
    }
    let mut removed = None;
    for (i, step) in steps.iter_mut().enumerate() {
        ui.label(if i == 0 { title } else { "" });
        ui.horizontal(|ui| {
            let (key, name) = (step_key(shaft, i), format!("{title}第 {} 段", i + 1));
            let l = ui.label(RichText::new(circled(i)).size(15.0).color(ACCENT));
            mark(hl, &key, &l);
            for (label, v) in [("直徑", &mut step.diameter), ("長度", &mut step.length)] {
                let l = ui.label(label);
                let r = ui.add(mm(v, limits::MIN_STEP..=limits::MAX_LENGTH, 0.1));
                let r = named(r, format!("{name}{label}"));
                mark(hl, &key, &l);
                mark(hl, &key, &r);
            }
            let r = ui.small_button(RichText::new("×").size(15.0)).on_hover_text("移除這一段");
            let r = named(r, format!("移除{name}"));
            mark(hl, &key, &r);
            if r.clicked() {
                removed = Some(i);
            }
        });
        ui.end_row();
    }
    if let Some(i) = removed {
        steps.remove(i);
    }
    ui.label("");
    let r = ui.small_button("＋ 加一段").on_hover_text("在外端再加一段，直徑與長度可以不同");
    if named(r, format!("{title}加一段")).clicked()
        && let Some(last) = steps.last().cloned()
    {
        let round = if last.diameter < 8.0 { 0.1 } else { 0.5 };
        let diameter = round_to(0.75 * last.diameter, round).max(2.0 * inside).min(last.diameter);
        steps.push(ShaftStep { diameter, ..last });
    }
    ui.end_row();
}

fn gear_editor(ui: &mut Ui, hl: &mut Hl, g: &mut GearPart, cx: &Context) {
    ui.horizontal(|ui| {
        if !cx.set {
            field(ui, hl, "z", "齒數 z", DragValue::new(&mut g.teeth).range(limits::TEETH).speed(0.1));
            ui.add_space(8.0);
        }
        shift_field(ui, hl, &mut g.profile_shift, cx.by_distance, cx);
        width_field(ui, hl, &mut g.face_width, cx);
    });
    body_editor(ui, hl, g, cx);
    let width = if g.face_width > 0.0 { g.face_width } else { cx.face_width };
    spoke_editor(ui, hl, &mut g.spokes, width, cx);
}

/// Spokes of an external gear that is `width` thick.
fn spoke_editor(ui: &mut Ui, hl: &mut Hl, s: &mut Spokes, width: f64, cx: &Context) {
    let r = ui
        .checkbox(&mut s.enabled, RichText::new("輪輻").strong())
        .on_hover_text("把輪轂與輪緣之間挖空，只留下幾支輪輻，可以減輕重量與節省材料");
    mark(hl, "Na", &r);
    if !s.enabled {
        return;
    }
    // the dimensions that are settled, missing while there is an error
    let present = cx.pp.and_then(|p| SpokePlan::of(p).ok().flatten());
    let of = |v: fn(&SpokePlan) -> f64| present.as_ref().map(v);
    ui.horizontal(|ui| {
        field(ui, hl, "Na", "輪輻數量 Na", DragValue::new(&mut s.count).range(limits::SPOKES).speed(0.05));
    });
    for (sym, label, v, present, hint) in [
        ("Wa", "輪輻寬度 Wa", &mut s.width, of(|s| s.width), "由端面看到的寬度。自動：配合輪轂的大小與輪輻的數量"),
        ("Ta", "輪輻厚度 Ta", &mut s.thickness, of(SpokePlan::thickness), "沿著軸的厚度，比齒輪薄時可以選擇位置。自動：和齒輪一樣厚"),
        ("Dn", "輪轂直徑 Dn", &mut s.hub_diameter, of(|s| 2.0 * s.inner), "中間實心的部分，要比心軸孔、肩部與軸大"),
        ("E", "輪緣厚度 E", &mut s.rim_thickness, of(|s| s.rim), "齒根圓到輪輻的厚度。自動：3 × 模數，位置不夠時較薄"),
        ("R", "輪輻圓角 R", &mut s.fillet, of(|s| s.fillet), "輪輻兩端和輪轂、輪緣相接處的圓角"),
    ] {
        ui.horizontal(|ui| auto_field(ui, hl, sym, label, v, present, hint));
        // the place of spokes that are thinner than the gear
        if sym != "Ta" || *v == 0.0 {
            continue;
        }
        ui.horizontal(|ui| {
            ui.label("位置");
            for (value, name, hint) in [
                (SpokePosition::Right, "貼上面", "和右面 (+Z) 齊平。齒輪左面朝下平放時，這是上面"),
                (SpokePosition::Center, "置中", "兩面凹入相同的深度"),
                (SpokePosition::Left, "貼下面", "和左面 (z = 0) 齊平。齒輪左面朝下平放時，這是下面"),
                (SpokePosition::Offset, "偏移", "自己輸入從齒寬中央偏移的距離"),
            ] {
                let r = ui.radio_value(&mut s.position, value, name).on_hover_text(hint);
                mark(hl, "Oa", &r);
            }
        });
        if s.position == SpokePosition::Offset {
            ui.horizontal(|ui| {
                let most = 0.5 * (width - *v).max(0.0);
                field(ui, hl, "Oa", "偏移距離 Oa", mm(&mut s.offset, -most..=most, 0.05))
                    .on_hover_text("從齒寬的中央到輪輻的中央：正的朝上面 (右)，負的朝下面 (左)");
                ui.weak(format!("±{} mm 以內", round_to(most, 0.001)));
            });
        }
    }
}

fn worm_editor(ui: &mut Ui, hl: &mut Hl, w: &mut WormPart, module: f64, cx: &Context) {
    let g = cx.pp.map(|p| &p.gear);
    ui.horizontal(|ui| {
        let hint = "齒數模式：10 × 模數，頭數多時更大；中心距模式：由中心距決定。直徑越小，導程角越大";
        auto_field(ui, hl, "d", "節圓直徑 d", &mut w.pitch_diameter, g.map(|g| 2.0 * g.r), hint);
    });
    ui.horizontal(|ui| {
        auto_field(ui, hl, "L", "齒長 L", &mut w.length, g.map(|g| g.face_width), "剛好涵蓋蝸輪能接觸的範圍");
    });
    let mut part = w.as_gear();
    body_editor(ui, hl, &mut part, &Context { face_width: g.map_or(16.0 * module, |g| g.face_width), chamfers: &[ChamferEdges::Tip], ..*cx });
    w.take_body(part);
}

fn bevel_editor(ui: &mut Ui, hl: &mut Hl, b: &mut BevelPart, cx: &Context) {
    let present = cx.pp.and_then(|p| p.gear.bevel());
    ui.horizontal(|ui| {
        let hint = "大端齒根到平的背面之間的材料，沿著軸量。自動：2 × 模數，細長的小齒輪較薄";
        auto_field(ui, hl, "T", "背面厚度 T", &mut b.back_thickness, present.map(|b| b.back), hint);
    });
    ui.weak("左 = 大端的背面，右 = 小端的正面 (和剖面圖相同)");
    let mut part = b.as_gear();
    body_editor(ui, hl, &mut part, &Context { face_width: present.map_or(cx.face_width, |b| b.length), chamfers: &[], ..*cx });
    b.take_body(part);
}

fn wheel_editor(ui: &mut Ui, hl: &mut Hl, w: &mut WheelPart, cx: &Context) {
    ui.horizontal(|ui| {
        ui.label("齒形");
        for (form, label, hint) in [
            (WheelForm::Throated, "喉形", "齒包住蝸桿，兩者沿著線接觸，能承受較大的負載"),
            (WheelForm::Cylindrical, "圓柱形", "就是一個斜齒輪，和蝸桿只有點接觸，適合輕負載，容易製作"),
        ] {
            let draw = |p: &egui::Painter, at, ink| paint_form_icon(p, at, form, ink);
            let r = picture_button(ui, label, label, 96.0, 20.0, w.form == form, &draw).on_hover_text(hint);
            mark(hl, "De", &r);
            if r.clicked() {
                w.form = form;
                if form == WheelForm::Throated {
                    w.chamfer.edges = ChamferEdges::Tip;
                }
            }
        }
    });
    ui.horizontal(|ui| {
        shift_field(ui, hl, &mut w.profile_shift, cx.by_distance, cx);
        if w.form == WheelForm::Throated {
            ui.add_space(8.0);
            let present = cx.pp.and_then(|p| p.gear.throat()).map(|t| 2.0 * t.outer());
            auto_field(ui, hl, "De", "外徑 De", &mut w.outer_diameter, present, "喉圓直徑 + 1 × 模數，蝸輪較厚時最多 + 2 × 模數");
        }
    });
    let mut part = w.as_gear();
    let chamfers = if w.form == WheelForm::Throated { &[ChamferEdges::Tip] } else { cx.chamfers };
    body_editor(ui, hl, &mut part, &Context { chamfers, ..*cx });
    w.take_body(part);
}

/// Chamfers, bore, hubs, shafts and set screws of an external gear.
pub(super) fn body_editor(ui: &mut Ui, hl: &mut Hl, g: &mut GearPart, cx: &Context) {
    // sizes that fit, used when a feature is switched on: the radii of both end faces
    let faces = cx.pp.map(|p| p.gear.end_root().map(|r| r.min(p.gear.rf)));
    let rf = faces.map(|f| f[0].min(f[1]));
    let step = if rf.is_some_and(|r| r < 8.0) { 0.1 } else { 0.5 };
    let width = if g.face_width > 0.0 { g.face_width } else { cx.face_width };

    // what the gear has; the sizes follow below
    let r_in = bore_reach(&g.bore);
    ui.horizontal(|ui| {
        let r = ui.checkbox(&mut g.bore.enabled, RichText::new("心軸孔").strong());
        mark(hl, "B", &r);
        if let (true, true, Some(rf)) = (r.changed(), g.bore.enabled, rf) {
            let shafts = g.shaft_left.iter().chain(&g.shaft_right).map(|s| 0.5 * s.diameter);
            fit_bore(&mut g.bore, shafts.fold(rf, f64::min), step);
        }
        for (i, (hub, title, d)) in [(&mut g.hub_left, "左肩部", "D1"), (&mut g.hub_right, "右肩部", "D2")].into_iter().enumerate() {
            let r = ui.checkbox(&mut hub.enabled, RichText::new(title).strong());
            mark(hl, d, &r);
            if let (true, true, Some(rf)) = (r.changed(), hub.enabled, faces.map(|f| f[i])) {
                if hub.diameter / 2.0 > 0.92 * rf || hub.diameter / 2.0 < r_in + 0.08 * rf {
                    hub.diameter = round_to(r_in + rf, step);
                }
            }
        }
        let s = &mut g.set_screw;
        let possible = g.bore.enabled && (g.hub_left.enabled || g.hub_right.enabled);
        let r = ui
            .add_enabled(possible || s.enabled, egui::Checkbox::new(&mut s.enabled, RichText::new("徑向止付螺絲孔").strong()))
            .on_disabled_hover_text("需要心軸孔與至少一側肩部");
        mark(hl, "s", &r);
        if r.changed() && s.enabled {
            let l = [&g.hub_left, &g.hub_right].iter().filter(|h| h.enabled).map(|h| h.length).fold(f64::MAX, f64::min);
            // it has to end in a flat of the bore
            let flat = if g.bore.shape == BoreShape::Hex { 0.5 } else { 0.8 };
            let limit = (0.7 * l).min(flat * g.bore.size);
            if s.diameter > limit {
                s.diameter = round_to(limit, 0.1).max(0.2);
            }
        }
    });
    ui.horizontal(|ui| {
        let shafts = [(&mut g.shaft_left, &g.hub_left, "左軸", "左"), (&mut g.shaft_right, &g.hub_right, "右軸", "右")];
        for (i, (shaft, hub, title, key)) in shafts.into_iter().enumerate() {
            let mut on = !shaft.is_empty();
            let hint = "和零件本體一體的軸，可以有任意多段，每一段都有自己的直徑與長度";
            let r = ui.checkbox(&mut on, RichText::new(title).strong()).on_hover_text(hint);
            mark(hl, &step_key(key, 0), &r);
            if r.changed() {
                shaft.clear();
                if on {
                    // between the bore and what the shaft stands on
                    let outer = if hub.enabled { 0.5 * hub.diameter } else { faces.map_or(8.0, |f| f[i]) };
                    let diameter = round_to(r_in + outer, step).max(step);
                    shaft.push(ShaftStep { diameter, length: round_to(width, step).max(step) });
                }
            }
        }
        chamfer_checks(ui, hl, &mut g.chamfer, cx);
    });
    // the holes can only sit in hubs that exist
    let (hl_l, hl_r) = (g.hub_left.enabled, g.hub_right.enabled);
    let s = &mut g.set_screw;
    s.side = match s.side {
        HubSide::Left | HubSide::Both if !hl_l && hl_r => HubSide::Right,
        HubSide::Right | HubSide::Both if hl_l && !hl_r => HubSide::Left,
        side => side,
    };

    ui.add_space(2.0);
    egui::Grid::new("features").num_columns(2).spacing([10.0, 5.0]).show(ui, |ui| {
        chamfer_rows(ui, hl, &mut g.chamfer, cx);
        if g.bore.enabled {
            let hubs = [&g.hub_left, &g.hub_right].map(|h| if h.enabled { h.length } else { 0.0 });
            let shafts = g.shaft_left.iter().chain(&g.shaft_right).map(|s| s.length);
            let length = width + hubs.into_iter().chain(shafts).sum::<f64>();
            // set screws need the bore in their hub
            let side = match s.side {
                HubSide::Right if s.enabled => Side::Right,
                _ => Side::Left,
            };
            bore_rows(ui, hl, "心軸孔", &mut g.bore, length, side);
        }
        for (hub, title, d, dl, l, ll) in [
            (&mut g.hub_left, "左肩部", "D1", "直徑 D1", "L1", "厚度 L1"),
            (&mut g.hub_right, "右肩部", "D2", "直徑 D2", "L2", "厚度 L2"),
        ] {
            if hub.enabled {
                ui.label(title);
                ui.horizontal(|ui| {
                    field(ui, hl, d, dl, mm(&mut hub.diameter, 0.1..=limits::MAX_LENGTH, 0.1));
                    ui.add_space(6.0);
                    field(ui, hl, l, ll, mm(&mut hub.length, 0.1..=limits::MAX_LENGTH, 0.1));
                });
                ui.end_row();
            }
        }
        let inside = bore_reach(&g.bore) + wall(cx.pp.map_or(0.0, |p| p.gear.mn));
        shaft_rows(ui, hl, "左", "左軸", &mut g.shaft_left, inside);
        shaft_rows(ui, hl, "右", "右軸", &mut g.shaft_right, inside);
        if s.enabled {
            ui.label("止付螺絲孔");
            if !g.bore.enabled || !(hl_l || hl_r) {
                ui.colored_label(WARN, "需要心軸孔與至少一側肩部");
                ui.end_row();
                return;
            }
            ui.horizontal(|ui| {
                field(ui, hl, "s", "孔徑 s", mm(&mut s.diameter, 0.1..=limits::MAX_LENGTH, 0.05));
                choices(ui, "tap", "攻牙底孔", 76.0, |ui| {
                    for (name, d) in TAP_DRILLS {
                        if ui.selectable_label((s.diameter - d).abs() < 1e-9, format!("{name}：{d} mm")).clicked() {
                            s.diameter = d;
                        }
                    }
                });
            });
            ui.end_row();
            ui.label("");
            ui.horizontal(|ui| {
                ui.label("位置");
                for (side, name, on) in [(HubSide::Left, "左肩", hl_l), (HubSide::Right, "右肩", hl_r), (HubSide::Both, "兩側", hl_l && hl_r)] {
                    let r = ui.add_enabled(on, egui::RadioButton::new(s.side == side, name));
                    mark(hl, "s", &r);
                    if r.clicked() {
                        s.side = side;
                    }
                }
            });
            ui.end_row();
            ui.label("");
            ui.horizontal(|ui| {
                ui.label("每側");
                for (n, label) in [(1, "1 孔"), (2, "2 孔")] {
                    let r = ui.radio_value(&mut s.count, n, label);
                    mark(hl, "s", &r);
                }
                if s.count >= 2 {
                    ui.add_space(4.0);
                    field(ui, hl, "s", "夾角", DragValue::new(&mut s.spacing).range(20.0..=180.0).speed(0.5).suffix(" °"));
                    let angle = s.angle(g.bore.shape);
                    if angle != s.spacing {
                        ui.weak(format!("→ {angle}°")).on_hover_text("對齊心軸孔的平面，讓螺絲頂在平面上");
                    }
                }
            });
            ui.end_row();
        }
    });
}

/// Dimensions nobody has chosen yet follow the size of the set, like those of the example with
/// its planets at a distance of 30 mm.
fn scale_carrier(c: &mut Carrier, distance: f64) {
    let Assembly::Planetary { carrier: usual, sizing, .. } = example(AssemblyKind::Planetary).assembly else { return };
    if c.thickness != usual.thickness || !(c.shaft.is_empty() || c.shaft == usual.shaft) {
        return;
    }
    let scale = distance / sizing.center_distance;
    let round = if scale < 0.5 { 0.1 } else { 0.5 };
    let scaled = |v: f64| round_to(scale * v, round).max(round);
    c.thickness = scaled(usual.thickness);
    c.shaft = usual.shaft.iter().map(|s| ShaftStep { diameter: scaled(s.diameter), length: scaled(s.length) }).collect();
}

fn carrier_editor(ui: &mut Ui, hl: &mut Hl, c: &mut Carrier, plan: Option<&Plan>) {
    let distance = plan.and_then(|p| p.meshes.first()).map(|m| m.center_distance);
    let r = ui.checkbox(&mut c.enabled, RichText::new("產生行星架").strong()).on_hover_text("也輸出行星架：一片圓盤，有裝行星輪的軸銷或孔，外側可以有軸");
    if let (true, true, Some(distance)) = (r.changed(), c.enabled, distance) {
        scale_carrier(c, distance);
    }
    if !c.enabled {
        return;
    }
    // the dimensions that are settled, missing while there is an error
    let present = plan.and_then(Plan::carrier);
    let half = |v: fn(&crate::carrier::CarrierPlan) -> f64| present.map(|p| 2.0 * v(p));
    ui.horizontal(|ui| {
        ui.label("位置");
        for (side, label) in [(Side::Left, "行星輪左側"), (Side::Right, "行星輪右側")] {
            ui.radio_value(&mut c.side, side, label);
        }
    });
    ui.horizontal(|ui| {
        auto_field(ui, hl, "Dc", "盤徑 Dc", &mut c.diameter, half(|p| p.radius), "剛好包住行星輪的軸銷或孔");
    });
    ui.horizontal(|ui| {
        field(ui, hl, "t", "盤厚 t", mm(&mut c.thickness, limits::MIN_STEP..=limits::MAX_LENGTH, 0.1));
        ui.add_space(8.0);
        field(ui, hl, "g", "間隙 g", mm(&mut c.gap, 0.0..=limits::MAX_LENGTH, 0.05)).on_hover_text("行星輪 (含肩部) 與盤之間的軸向間隙");
    });
    ui.horizontal(|ui| {
        ui.label("裝行星輪");
        for (seat, label, hint) in [
            (Seat::Pin, "軸銷", "每個行星輪一支軸銷，和盤做成一體"),
            (Seat::Hole, "孔", "每個行星輪一個貫穿孔，另外裝軸銷、螺絲或行星輪自己的軸"),
        ] {
            let draw = |p: &egui::Painter, at, ink| paint_seat_icon(p, at, seat, ink);
            let r = picture_button(ui, label, label, 82.0, 19.0, c.seat == seat, &draw).on_hover_text(hint);
            mark(hl, "dp", &r);
            if r.clicked() {
                c.seat = seat;
            }
        }
    });
    ui.horizontal(|ui| {
        let (label, hint) = if c.seat == Seat::Pin {
            ("軸銷直徑 dp", "比行星輪的心軸孔小 0.2 mm")
        } else {
            ("孔徑 dp", "和行星輪的心軸孔一樣大；行星輪有軸時比軸大 0.2 mm")
        };
        auto_field(ui, hl, "dp", label, &mut c.seat_diameter, half(|p| p.seat_radius), hint);
    });
    if c.seat == Seat::Pin {
        ui.horizontal(|ui| {
            auto_field(ui, hl, "Lp", "軸銷長度 Lp", &mut c.pin_length, present.map(|p| p.pin_length), "到行星輪的另一端");
        });
    }
    ui.horizontal(|ui| {
        let r = ui.checkbox(&mut c.bore.enabled, RichText::new("中心孔").strong());
        mark(hl, "B", &r);
        if r.changed() && c.bore.enabled {
            let shaft = c.shaft.iter().map(|s| 0.5 * s.diameter);
            let inner = present.map_or(0.5 * distance.unwrap_or(20.0), |p| p.distance - p.seat_radius);
            fit_bore(&mut c.bore, shaft.fold(inner, f64::min), 0.1);
        }
        let mut on = !c.shaft.is_empty();
        let r = ui.checkbox(&mut on, RichText::new("輸出軸").strong()).on_hover_text("盤外側的軸，可以有任意多段，每一段都有自己的直徑與長度");
        mark(hl, &step_key("架", 0), &r);
        if r.changed() {
            c.shaft.clear();
            if on {
                let diameter = round_to(0.5 * distance.unwrap_or(30.0), 0.5).max(0.5);
                c.shaft.push(ShaftStep { diameter, length: diameter });
            }
        }
    });
    ui.add_space(2.0);
    egui::Grid::new("features").num_columns(2).spacing([10.0, 5.0]).show(ui, |ui| {
        if c.bore.enabled {
            let length = c.thickness + c.shaft.iter().map(|s| s.length).sum::<f64>();
            bore_rows(ui, hl, "中心孔", &mut c.bore, length, c.side);
        }
        let inside = if c.bore.enabled { bore_reach(&c.bore) + wall(plan.map_or(0.0, |p| p.parts[0].gear.mn)) } else { 0.0 };
        shaft_rows(ui, hl, "架", "輸出軸", &mut c.shaft, inside);
    });
}

/// Radio button with a small drawing, whose center is `at` from the left, and a label. `name` is
/// for people who only hear it.
pub(super) fn picture_button(ui: &mut Ui, name: &str, label: &str, width: f32, at: f32, selected: bool, draw: &dyn Fn(&egui::Painter, egui::Pos2, Color32)) -> Response {
    let (rect, resp) = ui.allocate_exact_size(vec2(width, 28.0), Sense::click());
    resp.widget_info(|| WidgetInfo::selected(Role::RadioButton, true, selected, name));
    let (bg, border, ink) = card_style(ui, &resp, selected);
    let p = ui.painter_at(rect);
    p.rect(rect.shrink(1.0), 5.0, bg, border, egui::StrokeKind::Middle);
    draw(&p, pos2(rect.left() + at, rect.center().y), ink);
    p.text(pos2(rect.left() + 2.0 * at - 2.0, rect.center().y), Align2::LEFT_CENTER, label, FontId::proportional(13.5), ink);
    resp
}

fn ring_editor(ui: &mut Ui, hl: &mut Hl, r: &mut RingPart, planetary: bool, cx: &Context) {
    if planetary {
        ui.horizontal(|ui| {
            let l = ui.label("齒數 z");
            mark(hl, "z", &l);
            ui.label(format!("{}  (太陽輪 + 2 × 行星輪)", cx.pp.map_or(0, |p| p.gear.z)));
        });
    }
    ui.horizontal(|ui| {
        shift_field(ui, hl, &mut r.profile_shift, planetary || cx.by_distance, cx);
        width_field(ui, hl, &mut r.face_width, cx);
    });
    ui.horizontal(|ui| {
        let present = cx.pp.and_then(|p| match p.features {
            Features::Ring { outer_radius, .. } => Some(2.0 * outer_radius),
            _ => None,
        });
        auto_field(ui, hl, "Do", "外徑 Do", &mut r.outer_diameter, present, "齒根圓直徑 + 6 × 模數");
    });
    ui.horizontal(|ui| chamfer_checks(ui, hl, &mut r.chamfer, cx));
    egui::Grid::new("features").num_columns(2).spacing([10.0, 5.0]).show(ui, |ui| chamfer_rows(ui, hl, &mut r.chamfer, cx));
}

fn rack_editor(ui: &mut Ui, hl: &mut Hl, r: &mut RackPart, cx: &Context) {
    let bar = cx.pp.and_then(|p| if let Features::Rack(bar) = &p.features { Some((bar, &p.gear)) } else { None });
    ui.horizontal(|ui| {
        let l = ui.label("長度 L");
        mark(hl, "L", &l);
        let by_teeth = r.length <= 0.0;
        let b = ui.radio(by_teeth, "依齒數");
        mark(hl, "L", &b);
        if b.clicked() && !by_teeth {
            r.length = 0.0;
            r.teeth = bar.map_or(r.teeth, |(_, g)| g.z);
        }
        if by_teeth {
            let w = ui.add(DragValue::new(&mut r.teeth).range(limits::RACK_TEETH).clamp_existing_to_range(false).speed(0.1).suffix(" 齒")).labelled_by(b.id);
            mark(hl, "L", &w);
        }
        let b = ui.radio(!by_teeth, "自訂長度");
        mark(hl, "L", &b);
        if b.clicked() && by_teeth {
            r.length = bar.map_or(100.0, |(bar, _)| round_to(bar.length, 0.1));
        }
        if by_teeth {
            ui.weak(bar.map_or(String::new(), |(bar, _)| format!("{:.3} mm", bar.length)));
        } else {
            let w = ui.add(mm(&mut r.length, 0.1..=limits::MAX_LENGTH, 0.5)).labelled_by(b.id);
            mark(hl, "L", &w);
            ui.weak(bar.map_or(String::new(), |(_, g)| format!("{} 個完整齒", g.z)));
        }
    });
    ui.horizontal(|ui| {
        let present = bar.map(|(bar, g)| g.ra - bar.back);
        auto_field(ui, hl, "H", "總高 H", &mut r.height, present, "底面到齒頂：齒高 + 3 × 模數");
        width_field(ui, hl, &mut r.face_width, cx);
    });
    ui.horizontal(|ui| chamfer_checks(ui, hl, &mut r.chamfer, cx));
    ui.add_space(2.0);
    egui::Grid::new("features").num_columns(2).spacing([10.0, 5.0]).show(ui, |ui| {
        chamfer_rows(ui, hl, &mut r.chamfer, cx);
        step_rows(ui, hl, r, true, cx);
        step_rows(ui, hl, r, false, cx);
    });
}

/// Shoulder or recess at the lower part of one side of a rack, two rows of a grid.
fn step_rows(ui: &mut Ui, hl: &mut Hl, r: &mut RackPart, left: bool, cx: &Context) {
    let (name, [h, w]) = if left { ("左側", ["H1", "W1"]) } else { ("右側", ["H2", "W2"]) };
    let max = cx.pp.map(|p| Bar::limits(&p.gear, r));
    let max_height = max.as_ref().map(|max| max.step[if left { 0 } else { 1 }]);
    let other = if left { &r.right } else { &r.left };
    let taken = if other.shape == SideShape::Recess { other.depth } else { 0.0 };
    let max_depth = max.map(|max| round_to(max.recess - taken, 0.001));
    let side = if left { &mut r.left } else { &mut r.right };

    ui.label(format!("下半部{name}")).on_hover_text("齒條下半部的這一側可以比齒寬突出 (肩部) 或縮進去 (凹入)");
    ui.horizontal(|ui| {
        for (shape, label, hint) in [
            (SideShape::None, "無", "整個側面是平的"),
            (SideShape::Shoulder, "肩部", "下半部比齒寬突出，可用來壓板固定或加寬底面"),
            (SideShape::Recess, "凹入", "下半部比齒寬縮進去"),
        ] {
            let draw = |p: &egui::Painter, at, ink| paint_side_icon(p, at, shape, left, ink);
            let b = picture_button(ui, &format!("{name}{label}"), label, 74.0, 18.0, side.shape == shape, &draw).on_hover_text(hint);
            mark(hl, w, &b);
            if b.clicked() && side.shape != shape {
                side.shape = shape;
                // sizes that do not fit become smaller
                if let Some(max) = max_height.filter(|max| side.height > *max && *max >= limits::MIN_STEP) {
                    side.height = round_to(0.5 * max, 0.1).clamp(limits::MIN_STEP, max);
                }
                if let Some(max) = max_depth.filter(|max| shape == SideShape::Recess && side.depth > *max && *max >= limits::MIN_STEP) {
                    side.depth = round_to(0.4 * max, 0.1).clamp(limits::MIN_STEP, max);
                }
            }
        }
    });
    ui.end_row();
    if side.shape == SideShape::None {
        return;
    }
    ui.label("");
    ui.horizontal(|ui| {
        let depth = if side.shape == SideShape::Shoulder { "凸出" } else { "深度" };
        let f = field(ui, hl, h, &format!("高度 {h}"), mm(&mut side.height, limits::MIN_STEP..=limits::MAX_LENGTH, 0.05));
        f.on_hover_text(format!("從底面算起{}", max_height.map_or(String::new(), |max| format!("，最大 {max} mm"))));
        ui.add_space(6.0);
        let f = field(ui, hl, w, &format!("{depth} {w}"), mm(&mut side.depth, limits::MIN_STEP..=limits::MAX_LENGTH, 0.05));
        if let Some(max) = max_depth.filter(|_| side.shape == SideShape::Recess) {
            f.on_hover_text(format!("最大 {max} mm"));
        }
    });
    ui.end_row();
}
