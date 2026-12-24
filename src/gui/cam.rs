//! The page of roller cams: inputs, drawings with their dimensions and results.

use super::draw2d::{arrow_head, fill_outline, hatch, hatch_polygon, leader, mix, paint_end_view, paint_stacked, Outline, Pen, HILITE, HILITE_INK, WHITE};
use super::editor::{auto_field, bolt_fields, bore_reach, body_editor, field, fit_bolts, hand_choice, mark, mm, Context, Hl};
use super::legend::{bore_rows, body_dims, drawing_height, heading, row, shaft_rows, symbol_table, trim, Row};
use super::section::{beside, hubs_and_shafts, is_blind, Ruler, SectionDims, Turned, EDGE, LABELLED};
use super::{App, ACCENT};
use crate::calc::Plan;
use crate::geom::V3;
use crate::params::*;
use crate::render::part_color;
use crate::roller_cam::{Cam, CamMesh, Disc, RollerSet};
use crate::turned::wall;
use eframe::egui::{self, pos2, vec2, Align2, Color32, DragValue, Painter, Pos2, Rect, RichText, Shape, Stroke, Ui};
use std::f64::consts::{FRAC_PI_2, TAU};

/// All parts of a roller cam.
#[derive(Clone, Copy)]
struct Set<'a> {
    cam: &'a Cam,
    disc: &'a Disc,
    rollers: &'a RollerSet,
    mesh: &'a CamMesh,
    /// Distance between both axes, seen from above.
    a: f64,
}

impl Set<'_> {
    fn of(plan: &Plan) -> Option<Set<'_>> {
        let [cam, disc] = &plan.parts[..] else { return None };
        let mesh = plan.meshes.first()?;
        Some(Set {
            cam: cam.gear.cam()?,
            disc: disc.gear.disc()?,
            rollers: plan.rollers.as_ref()?,
            mesh: mesh.cam.as_ref()?,
            a: mesh.center_distance,
        })
    }

    /// Height of the axis of the cam above the lower face of the disc.
    fn axis(&self) -> f64 {
        self.disc.thickness + self.mesh.cam_axis_height
    }

    /// Heights of the ends of a roller above the lower face of the disc.
    fn roller(&self) -> [f64; 2] {
        let from = self.disc.thickness + self.rollers.gap;
        [from, from + self.rollers.width]
    }

    /// Distance between two turns of the groove in the middle of the cam.
    fn lead(&self) -> f64 {
        TAU * self.cam.circle / self.cam.turns.abs()
    }
}

const ROLLER: &str = "roller";

fn roller_color() -> [f32; 3] {
    part_color(ROLLER, 3)
}

// ---------------------------------------------------------------------------
// inputs

impl App {
    /// Numbers of rollers and grooves, and where the cam lies.
    pub(super) fn cam_ui(&mut self, ui: &mut Ui) {
        let set = self.plan.as_ref().ok().and_then(Set::of);
        let hl = &mut self.hl;
        let Assembly::RollerCam { center_distance, cam, rollers, .. } = &mut self.spec.assembly else { return };
        let c = &mut self.spec.common;
        egui::Grid::new("cam").num_columns(4).spacing([8.0, 5.0]).show(ui, |ui| {
            field(ui, hl, "N", "滾子數 N", DragValue::new(&mut rollers.count).range(limits::ROLLERS).speed(0.05))
                .on_hover_text("圓盤上的滾子數量，沒有上限");
            field(ui, hl, "z1", "凸輪頭數 z1", DragValue::new(&mut cam.starts).range(limits::STARTS).speed(0.03))
                .on_hover_text("並排的螺旋槽數，通常是 1。凸輪每轉一圈，圓盤轉過這麼多個滾子");
            ui.end_row();
            field(ui, hl, "Dp", "滾子節圓直徑 Dp", mm(&mut rollers.circle_diameter, limits::MIN_STEP..=limits::MAX_LENGTH, 0.2))
                .on_hover_text("通過所有滾子軸心的圓");
            field(ui, hl, "j", "背隙 j", mm(&mut c.backlash, 0.0..=rollers.diameter / 6.0, 0.002))
                .on_hover_text("槽寬比滾子直徑大多少。0 = 滾子兩側都貼著槽壁，正反轉都沒有背隙");
            ui.end_row();
        });
        ui.horizontal(|ui| hand_choice(ui, hl, "z1", "螺旋槽旋向", "左旋會讓圓盤反方向轉", &mut c.helix_hand));
        ui.horizontal(|ui| {
            let hint = "由上方看，圓盤軸心到凸輪軸心的距離。自動：讓滾子在槽中盡量靠近凸輪軸心的正下方";
            auto_field(ui, hl, "a", "中心距 a", center_distance, set.map(|s| s.a), hint);
        });
        if let Some(s) = set {
            let ratio = s.disc.studs.count as f64 / s.cam.starts as f64;
            let text = format!(
                "→ 減速比 {} · 凸輪每轉一圈，圓盤轉 {}°\n→ 凸輪軸心在圓盤上面 {} mm 高",
                trim(ratio, 4),
                trim(360.0 / ratio, 4),
                trim(s.mesh.cam_axis_height, 3)
            );
            ui.label(RichText::new(text).color(ACCENT));
        }
    }
}

pub(super) fn cam_editor(ui: &mut Ui, hl: &mut Hl, cam: &mut CamPart, plan: Option<&Plan>, cx: &Context) {
    let set = plan.and_then(Set::of);
    ui.horizontal(|ui| {
        let hint = "螺旋槽兩側的肋的外徑。越大壓力角越小、槽底越粗";
        auto_field(ui, hl, "da", "外徑 da", &mut cam.outer_diameter, set.map(|s| 2.0 * s.cam.outer), hint);
    });
    ui.horizontal(|ui| {
        let hint = "有螺旋槽的長度。自動：槽中約有 4 個滾子；太長時兩端的滾子會離開凸輪軸心的正下方";
        auto_field(ui, hl, "L", "長度 L", &mut cam.length, set.map(|s| s.cam.length), hint);
    });
    ui.horizontal(|ui| {
        auto_field(ui, hl, "e", "嵌入深度 e", &mut cam.engagement, set.map(|s| s.mesh.engagement), "滾子伸入槽中的深度，自動：滾子寬度的 0.8 倍。它決定凸輪的高度");
    });
    ui.horizontal(|ui| {
        let present = set.map(|s| s.cam.top - s.cam.core);
        auto_field(ui, hl, "c", "槽底間隙 c", &mut cam.clearance, present, "滾子端面到槽底的距離，自動：滾子直徑的 1/24");
    });
    let mut part = cam.as_gear();
    let face_width = set.map_or(5.0 * cx.pp.map_or(10.0, |p| p.gear.mn), |s| s.cam.length);
    body_editor(ui, hl, &mut part, &Context { face_width, chamfers: &[], ..*cx });
    cam.take_body(part);
}

pub(super) fn disc_editor(ui: &mut Ui, hl: &mut Hl, disc: &mut DiscPart, plan: Option<&Plan>, cx: &Context) {
    let set = plan.and_then(Set::of);
    ui.horizontal(|ui| {
        auto_field(ui, hl, "Dd", "直徑 Dd", &mut disc.outer_diameter, set.map(|s| 2.0 * s.disc.radius), "剛好比滾子大一圈");
    });
    ui.horizontal(|ui| {
        field(ui, hl, "T", "厚度 T", mm(&mut disc.thickness, limits::FACE_WIDTH, 0.1));
        ui.add_space(10.0);
        let r = ui.checkbox(&mut disc.bolts.enabled, RichText::new("螺栓孔").strong()).on_hover_text("中心與滾子之間的一圈貫穿孔，用來鎖在別的零件上");
        mark(hl, "dh", &r);
        if let (true, Some(set)) = (r.changed(), set) {
            let free = free_width(disc, set);
            fit_bolts(&mut disc.bolts, free);
        }
    });
    if disc.bolts.enabled {
        let present = set.and_then(|s| s.disc.bolts).map(|b| 2.0 * b.circle);
        bolt_fields(ui, hl, &mut disc.bolts, present, "自動：中心的孔或肩部與滾子孔的正中間");
    }
    ui.weak("左 = 下面，右 = 裝滾子的上面 (和剖面圖相同)");
    let mut part = disc.as_gear();
    body_editor(ui, hl, &mut part, &Context { face_width: disc.thickness, chamfers: &[], ..*cx });
    disc.take_body(part);
}

/// Room for bolt holes between the middle and the rollers.
fn free_width(disc: &DiscPart, set: Set) -> f64 {
    let part = disc.as_gear();
    let hubs = [&part.hub_left, &part.hub_right].into_iter().filter(|h| h.enabled).map(|h| 0.5 * h.diameter);
    let shafts = [&part.shaft_left, &part.shaft_right].into_iter().filter_map(|s| s.first()).map(|s| 0.5 * s.diameter);
    let inside = hubs.chain(shafts).fold(bore_reach(&part.bore), f64::max);
    set.disc.studs.circle - set.disc.studs.hole - inside - 2.0 * wall(set.cam.tool / 3.0)
}

pub(super) fn roller_editor(ui: &mut Ui, hl: &mut Hl, r: &mut Rollers, plan: Option<&Plan>) {
    let set = plan.and_then(Set::of);
    ui.checkbox(&mut r.enabled, RichText::new("產生滾子").strong())
        .on_hover_text("每個滾子連同它的軸是一個實體。取消勾選時，圓盤只留滾子軸的孔，例如要買現成的滾子軸承或凸輪從動件");
    egui::Grid::new("rollers").num_columns(4).spacing([8.0, 5.0]).show(ui, |ui| {
        field(ui, hl, "d", "滾子直徑 d", mm(&mut r.diameter, *limits::ROLLER_DIAMETER.start()..=limits::MAX_LENGTH, 0.05))
            .on_hover_text("滾子或軸承的外徑。螺旋槽的寬度跟著它");
        field(ui, hl, "w", "寬度 w", mm(&mut r.width, limits::FACE_WIDTH, 0.05)).on_hover_text("沿著滾子軸的長度");
        ui.end_row();
        field(ui, hl, "C", "導角 C", mm(&mut r.chamfer, 0.0..=limits::MAX_LENGTH, 0.01)).on_hover_text("滾子兩端邊緣的 45° 導角，0 = 不導角");
        ui.end_row();
    });
    ui.horizontal(|ui| {
        let present = set.map(|s| 2.0 * s.disc.studs.hole);
        auto_field(ui, hl, "ds", "軸徑 ds", &mut r.stud_diameter, present, "滾子軸與圓盤上的孔的直徑，自動：滾子直徑的 1/3");
    });
    ui.horizontal(|ui| {
        auto_field(ui, hl, "g", "與圓盤的間隙 g", &mut r.gap, set.map(|s| s.rollers.gap), "滾子端面到圓盤上面的距離，自動：滾子直徑的 1/12");
    });
}

// ---------------------------------------------------------------------------
// drawings

/// A dimension between two points; if they are too close for the arrows, these point at them from outside.
pub(super) fn span(pen: &Pen, sym: &str, a: Pos2, b: Pos2) {
    if (b - a).length() > 17.0 {
        pen.dim(sym, a, b);
        return;
    }
    let (w, col) = if pen.lit(sym) { (2.0, HILITE_INK) } else { (0.8, pen.ink) };
    let along = if a == b { vec2(0.0, 1.0) } else { (b - a).normalized() };
    for (tip, dir) in [(a, along), (b, -along)] {
        pen.p.line_segment([tip - dir * 14.0, tip], Stroke::new(w, col));
        arrow_head(pen.p, tip, dir, col);
    }
}

/// Fills and hatches a cut rectangle.
fn cut(pen: &Pen, r: Rect, color: [f32; 3], lit: bool) {
    pen.p.rect_filled(r, 0.0, if lit { HILITE } else { mix(color, WHITE, 0.55) });
    hatch(pen.p, r, pen.ink);
    pen.p.rect_stroke(r, 0.0, Stroke::new(1.2, pen.ink), egui::StrokeKind::Middle);
}

/// A roller that stands upright, seen from the side. `lit`: its chamfers are marked.
fn paint_roller(p: &Painter, r: Rect, chamfer: f32, fill: Color32, line: Stroke, lit: bool) {
    let c = chamfer.min(0.45 * r.width()).min(0.45 * r.height());
    let corners = [
        [r.left_bottom() - vec2(0.0, c), r.left_top() + vec2(0.0, c)],
        [r.left_top() + vec2(c, 0.0), r.right_top() - vec2(c, 0.0)],
        [r.right_top() + vec2(0.0, c), r.right_bottom() - vec2(0.0, c)],
        [r.right_bottom() - vec2(c, 0.0), r.left_bottom() + vec2(c, 0.0)],
    ];
    if c <= 0.0 {
        p.rect(r, 0.0, fill, line, egui::StrokeKind::Middle);
    } else {
        p.add(Shape::convex_polygon(corners.concat(), fill, line));
        for y in [r.top() + c, r.bottom() - c] {
            p.line_segment([pos2(r.left(), y), pos2(r.right(), y)], Stroke::new(0.6 * line.width, line.color));
        }
        if lit {
            for i in 0..4 {
                p.line_segment([corners[i][1], corners[(i + 1) % 4][0]], Stroke::new(3.0, HILITE_INK));
            }
        }
    }
}

/// The set from above: the cam lies across the disc.
fn paint_set(pen: &Pen, rect: Rect, outlines: &[Outline], set: Set) {
    let [disc, cam] = outlines else { return };
    let art = Rect::from_min_max(rect.min + vec2(66.0, 5.0), rect.max - vec2(118.0, 8.0));
    let (s, tp) = paint_stacked(pen, art, outlines, disc, set.a);
    let (center, circle) = (tp(disc.center), set.disc.studs.circle as f32 * s);
    let col = if pen.lit("Dp") { Stroke::new(2.0, HILITE_INK) } else { Stroke::new(0.8, pen.ink) };
    let round: Vec<Pos2> = (0..=180).map(|i| center + egui::Vec2::angled(i as f32 * 2f32.to_radians()) * circle).collect();
    pen.p.extend(Shape::dashed_line(&round, col, 9.0, 3.0));

    // on the left side, one below the other
    let at = |angle: f32| center + egui::Vec2::angled(angle.to_radians()) * circle;
    // the roller next to a direction, counted from the cam downwards
    let step = 360.0 / set.disc.studs.count as f32;
    let roller = at(90.0 + step * ((222.0 - 90.0) / step).round());
    leader(pen, rect.left(), roller, "N", &format!("N = {}", set.disc.studs.count));
    leader(pen, rect.left(), at(180.0), "Dp", &format!("Dp {}", trim(2.0 * set.disc.studs.circle, 3)));
    // on a rib beside the disc or at the end of the cam
    let spot = tp([cam.center[0], -0.36 * set.cam.length as f32]);
    leader(pen, rect.left(), spot, "z1", &format!("z1 = {}", set.cam.starts));
    let ratio = set.disc.studs.count as f64 / set.cam.starts as f64;
    pen.sym_as(rect.right_top() + vec2(-4.0, 10.0), Align2::RIGHT_CENTER, "i", &format!("i = {}", trim(ratio, 4)));
}

/// Section through the axis of the disc, square to the cam, seen from its left side.
fn paint_engagement(pen: &Pen, rect: Rect, set: Set) {
    let (cam, disc, r) = (set.cam, set.disc, set.rollers);
    let content = Rect::from_min_max(rect.min + vec2(74.0, 8.0), rect.max - vec2(84.0, 8.0));
    let (axis, [low, high]) = (set.axis(), set.roller());
    // only what is near the cam
    let right = disc.radius.max(set.a + cam.outer);
    let left = (set.a - cam.outer).min(disc.studs.circle - 2.0 * r.radius) - 0.2 * cam.outer;
    let left = left.max(-disc.radius);
    let s = (content.width() as f64 / (right - left)).min(content.height() as f64 / (axis + cam.outer));
    let (cx, cy) = (content.center().x as f64, content.center().y as f64);
    let x = |u: f64| (cx + (u - 0.5 * (left + right)) * s) as f32;
    let y = |v: f64| (cy + (0.5 * (axis + cam.outer) - v) * s) as f32;
    let area = |u: [f64; 2], v: [f64; 2]| Rect::from_two_pos(pos2(x(u[0]), y(v[0])), pos2(x(u[1]), y(v[1])));
    let (p, line) = (pen.p, Stroke::new(1.2, pen.ink));

    // ---- disc with the stud of a roller
    let (at, hole) = (disc.studs.circle, disc.studs.hole);
    let grey = part_color("disc", 2);
    let plate = area([left, disc.radius], [0.0, disc.thickness]);
    cut(pen, plate, grey, pen.lit("T"));
    let broken = left > -disc.radius;
    if broken {
        // it goes on towards its axis
        let end = plate.left();
        p.line_segment([pos2(end, plate.top() - 1.0), pos2(end, plate.bottom() + 1.0)], Stroke::new(3.0, pen.bg));
        let h = plate.height();
        let points = [(0.0, 0.0), (0.0, 0.38), (4.0, 0.44), (-4.0, 0.56), (0.0, 0.62), (0.0, 1.0)];
        p.add(Shape::line(points.map(|(dx, t)| pos2(end + dx, plate.top() + t * h)).to_vec(), Stroke::new(0.8, pen.ink)));
    }
    let orange = roller_color();
    p.rect(area([at - hole, at + hole], [0.0, high]), 0.0, mix(orange, WHITE, 0.6), line, egui::StrokeKind::Middle);

    // ---- cam: all grooves and ribs in the middle of its length
    let shape = cam.outline(0.5 * cam.length, 0.002 * cam.outer);
    let turn = TAU / cam.starts as f64;
    // its own X axis points to the axis of the disc, which is on the left, and its Y axis up
    let place = |v: V3| pos2(x(set.a - v.x), y(axis + v.y));
    let section: Vec<Pos2> = (0..cam.starts.min(60))
        .flat_map(|k| shape[..shape.len() - 1].iter().map(move |v| v.rot_z(turn * k as f64)))
        .map(place)
        .collect();
    let blue = part_color("cam", 2);
    let middle = pos2(x(set.a), y(axis));
    fill_outline(p, middle, &section, mix(blue, WHITE, 0.55));
    hatch_polygon(p, &section, pen.ink);
    p.add(Shape::closed_line(section, line));
    let round: Vec<Pos2> = (0..=120).map(|i| middle + egui::Vec2::angled(i as f32 * 3f32.to_radians()) * (cam.outer * s) as f32).collect();
    p.extend(Shape::dashed_line(&round, Stroke::new(0.8, pen.ink), 5.0, 3.0));
    let body = area([at - r.radius, at + r.radius], [low, high]);
    paint_roller(p, body, (r.chamfer * s) as f32, mix(orange, WHITE, 0.3), line, pen.lit("C"));

    // ---- axes
    pen.axis(pos2(x(at), y(0.0) + 6.0), pos2(x(at), y(high) - 6.0));
    pen.axis(pos2(middle.x, y(axis + cam.outer) - 5.0), pos2(middle.x, y(axis - cam.outer) + 5.0));

    // ---- on the left: the height of the cam above the disc
    let out = content.left().min(x(left)) - 14.0;
    pen.axis(pos2(x(set.a + cam.outer) + 6.0, middle.y), pos2(out - 5.0, middle.y));
    pen.thin(pos2(plate.left() - 6.0, plate.top()), pos2(out - 5.0, plate.top()));
    pen.dim("H", pos2(out, middle.y), pos2(out, plate.top()));
    pen.sym_as(pos2(out - 5.0, 0.5 * (middle.y + plate.top())), Align2::RIGHT_CENTER, "H", &format!("H {}", trim(set.mesh.cam_axis_height, 3)));

    // ---- on the right: how deep the roller reaches into the groove
    let edge = x(right);
    let (tip, bottom) = (y(high), y(axis - cam.outer));
    let columns = [edge + 13.0, edge + 40.0];
    pen.thin(pos2(body.right() + 2.0, tip), pos2(columns[1] + 4.0, tip));
    pen.thin(pos2(middle.x, bottom), pos2(columns[0] + 4.0, bottom));
    span(pen, "e", pos2(columns[0], tip), pos2(columns[0], bottom));
    pen.sym_as(pos2(columns[0] + 4.0, tip.max(bottom) + 9.0), Align2::LEFT_CENTER, "e", &format!("e {}", trim(set.mesh.engagement, 3)));
    let core = y(axis - cam.core);
    pen.thin(pos2(middle.x + 0.3 * (cam.core * s) as f32, core), pos2(columns[1] + 4.0, core));
    span(pen, "c", pos2(columns[1], core), pos2(columns[1], tip));
    pen.sym_as(pos2(columns[1] - 6.0, core - 19.0), Align2::LEFT_CENTER, "c", &format!("c {}", trim(cam.top - cam.core, 3)));
}

/// Section of the cam through its axis, square to the disc below it.
fn paint_cam(pen: &Pen, rect: Rect, d: &SectionDims, set: Set) {
    let (cam, r) = (set.cam, set.rollers);
    let right = if d.hubs[1].is_some() { 66.0 } else { 44.0 };
    let bottom = if is_blind(&d.bore) { 32.0 } else { 6.0 };
    let content = Rect::from_min_max(rect.min + vec2(36.0, 37.0), rect.max - vec2(right, bottom));
    let (blocks, ends) = hubs_and_shafts(d, cam.length);
    // the rollers below end where the gap to the disc begins
    let reach = cam.top + r.width;
    let r_max = blocks.iter().map(|b| b.r).fold(cam.outer.max(reach), f64::max);
    let half = 0.5 * content.height();
    let mut across = vec![(0.0, 0.0), (cam.core, EDGE), (cam.outer, 2.0 * EDGE), (reach, 0.0), (r_max, 0.0)];
    across.extend(blocks.iter().map(|b| (b.r, EDGE)));
    across.extend(d.bore.iter().map(|b| (0.5 * b.size, EDGE)));
    let across = Ruler::new(across, half, half as f64 / r_max);
    let mut along = vec![(0.0, 0.0), (cam.length, 40.0)];
    for b in &blocks {
        along.extend([(b.z[0], 0.0), (b.z[1], LABELLED)]);
    }
    let along = Ruler::new(along, content.width(), half as f64 / r_max);
    let color = part_color("cam", 2);
    let t = Turned { pen, x0: content.center().x - 0.5 * along.len(), yc: content.center().y, along, across, color };
    let (p, line) = (pen.p, Stroke::new(1.2, pen.ink));

    // ---- ribs and core as one piece
    t.blocks(&blocks);
    let fill = mix(color, WHITE, 0.55);
    let sides = [(1.0, cam.contour(FRAC_PI_2)), (-1.0, cam.contour(-FRAC_PI_2))];
    p.rect_filled(t.area([0.0, cam.length], [cam.core, -cam.core]), 0.0, fill);
    for (side, line) in &sides {
        for rib in line.windows(2).filter(|w| w[0].1 == cam.outer && w[1].1 == cam.outer) {
            p.rect_filled(t.area([rib[0].0, rib[1].0], [side * cam.core, side * cam.outer]), 0.0, fill);
        }
    }
    let [above, below] = sides.each_ref().map(|(side, line)| line.iter().map(|&(z, r)| pos2(t.x(z), t.y(side * r))).collect::<Vec<_>>());
    let outline: Vec<Pos2> = above.into_iter().chain(below.into_iter().rev()).collect();
    hatch_polygon(p, &outline, pen.ink);
    p.add(Shape::closed_line(outline, line));

    // ---- the rollers in the grooves below
    let faint = Stroke::new(1.0, pen.ink.gamma_multiply(0.8));
    let cuts = cam.cuts(-FRAC_PI_2);
    for [a, b] in cuts.iter().filter(|c| c[0] > 0.0 && c[1] < cam.length).take(100) {
        let middle = 0.5 * (a + b);
        let body = t.area([middle - r.radius, middle + r.radius], [-cam.top, -reach]);
        let chamfer = (r.chamfer * t.along.scale) as f32;
        paint_roller(p, body, chamfer, mix(roller_color(), WHITE, 0.45), faint, false);
        pen.axis(pos2(body.center().x, body.top() - 3.0), pos2(body.center().x, body.bottom() + 5.0));
    }
    if let Some(bore) = &d.bore {
        t.bore(bore, ends, 0.5 * cam.length);
    }
    t.screws(d, [0.0, cam.length]);
    t.axis();

    // ---- dimensions
    let top = t.y(r_max) - 14.0;
    t.length("L", [0.0, cam.length], cam.outer, top);
    hub_dimensions(&t, d, [0.0, cam.length], ends, top);
    let outside = t.x(ends[1]) + if d.hubs[1].is_some() { 44.0 } else { 24.0 };
    t.diameter("da", cam.outer, t.x(cam.length), outside);
}

/// Diameters and lengths of the hubs on the faces at the heights `faces`.
pub(super) fn hub_dimensions(t: &Turned, d: &SectionDims, faces: [f64; 2], ends: [f64; 2], top: f32) {
    for (i, hub) in d.hubs.iter().enumerate() {
        let Some((dia, length)) = *hub else { continue };
        let away = [-1.0, 1.0][i];
        let outer = faces[i] + away * length;
        t.length(["L1", "L2"][i], [faces[i].min(outer), faces[i].max(outer)], 0.5 * dia, top);
        t.diameter(["D1", "D2"][i], 0.5 * dia, t.x(outer), t.x(ends[i]) + 14.0 * away as f32);
    }
}

/// Section of the disc: its lower face is on the left, the rollers are on the right.
fn paint_disc(pen: &Pen, rect: Rect, d: &SectionDims, set: Set) {
    let (disc, r) = (set.disc, set.rollers);
    let [low, high] = set.roller();
    let left = 48.0 + if d.hubs[0].is_some() { 28.0 } else { 0.0 } + if disc.bolts.is_some() { 28.0 } else { 0.0 };
    let bottom = if is_blind(&d.bore) { 32.0 } else { 6.0 };
    let content = Rect::from_min_max(rect.min + vec2(left, 37.0), rect.max - vec2(62.0, bottom));
    let (blocks, ends) = hubs_and_shafts(d, disc.thickness);
    let r_max = blocks.iter().map(|b| b.r).fold(disc.radius.max(disc.studs.circle + r.radius), f64::max);
    let half = 0.5 * content.height();
    let (studs, hole) = (disc.studs.circle, disc.studs.hole);
    let mut across = vec![(0.0, 0.0), (studs - r.radius, EDGE), (studs - hole, 0.0), (studs + hole, 4.0), (studs + r.radius, 0.0), (disc.radius, 0.0)];
    across.extend(blocks.iter().map(|b| (b.r, EDGE)));
    across.extend(d.bore.iter().map(|b| (0.5 * b.size, EDGE)));
    across.extend(disc.bolts.iter().flat_map(|b| [(b.circle - b.hole, 0.0), (b.circle + b.hole, 4.0)]));
    let across = Ruler::new(across, half, half as f64 / r_max);
    // to scale, but thin discs are stretched along the axis to stay readable
    let whole = [ends[0], ends[1].max(high)];
    let scale = (half as f64 / r_max).max(0.55 * content.width() as f64 / (whole[1] - whole[0]).max(1e-3));
    let mut along = vec![(0.0, 0.0), (disc.thickness, 26.0), (low, EDGE), (high, LABELLED)];
    for b in &blocks {
        along.extend([(b.z[0], 0.0), (b.z[1], LABELLED)]);
    }
    let along = Ruler::new(along, content.width(), scale);
    let color = part_color("disc", 2);
    let t = Turned { pen, x0: content.center().x - 0.5 * along.len(), yc: content.center().y, along, across, color };
    let (p, line) = (pen.p, Stroke::new(1.2, pen.ink));

    // ---- disc with its holes
    t.blocks(&blocks);
    t.cut(t.area([0.0, disc.thickness], [disc.radius, -disc.radius]), pen.lit("T"));
    // the opposite side has the same only with an even number
    let sides = |count: u32| if count % 2 == 0 { &[1.0, -1.0][..] } else { &[1.0][..] };
    let orange = mix(roller_color(), WHITE, 0.45);
    for side in sides(disc.studs.count) {
        let stud = t.area([0.0, high], [side * (studs - hole), side * (studs + hole)]);
        let body = t.area([low, high], [side * (studs - r.radius), side * (studs + r.radius)]);
        if r.enabled {
            p.rect(stud, 0.0, mix(roller_color(), WHITE, 0.65), line, egui::StrokeKind::Middle);
            paint_roller(p, body, 0.0, orange, line, false);
        } else {
            p.rect_filled(Rect::from_two_pos(stud.left_top(), pos2(t.x(disc.thickness), stud.bottom())).expand2(vec2(1.0, 0.0)), 0.0, pen.bg);
            for edge in [[stud.left_top(), pos2(t.x(disc.thickness), stud.top())], [stud.left_bottom(), pos2(t.x(disc.thickness), stud.bottom())]] {
                p.line_segment(edge, line);
            }
            let corners = [body.left_top(), body.right_top(), body.right_bottom(), body.left_bottom(), body.left_top()];
            p.extend(Shape::dashed_line(&corners, Stroke::new(0.8, pen.ink.gamma_multiply(0.6)), 4.0, 3.0));
        }
        pen.axis(pos2(t.x(0.0) - 6.0, t.y(side * studs)), pos2(t.x(high) + 8.0, t.y(side * studs)));
    }
    if let Some(b) = disc.bolts {
        for side in sides(b.count) {
            let hole = t.area([0.0, disc.thickness], [side * (b.circle - b.hole), side * (b.circle + b.hole)]);
            p.rect_filled(hole.expand2(vec2(1.0, 0.0)), 0.0, if pen.lit("dh") || pen.lit("n") { HILITE } else { pen.bg });
            p.line_segment([hole.left_top(), hole.right_top()], line);
            p.line_segment([hole.left_bottom(), hole.right_bottom()], line);
            pen.axis(pos2(hole.left() - 6.0, hole.center().y), pos2(hole.right() + 6.0, hole.center().y));
        }
    }
    if let Some(bore) = &d.bore {
        t.bore(bore, ends, 0.5 * disc.thickness);
    }
    t.screws(d, [0.0, disc.thickness]);
    t.axis();

    // ---- dimensions
    let top = t.y(r_max) - 14.0;
    t.length("T", [0.0, disc.thickness], disc.radius, top);
    hub_dimensions(&t, d, [0.0, disc.thickness], ends, top);
    let mut at = t.x(ends[0]) - if d.hubs[0].is_some() { 42.0 } else { 14.0 };
    let mut circle = |sym: &str, r: f64| {
        t.diameter(sym, r, t.x(0.0) - 6.0, at);
        at -= 28.0;
    };
    if let Some(b) = disc.bolts {
        circle("Dh", b.circle);
        let y = [t.y(b.circle + b.hole), t.y(b.circle - b.hole)];
        let x = t.x(disc.thickness) + 9.0;
        for y in y {
            pen.thin(pos2(t.x(disc.thickness) + 1.0, y), pos2(x + 4.0, y));
        }
        span(pen, "dh", pos2(x, y[0]), pos2(x, y[1]));
        pen.sym(pos2(x + 5.0, y[1] + 7.0), Align2::LEFT_CENTER, "dh");
    }
    circle("Dp", studs);
    let outside = t.x(whole[1]) + if d.hubs[1].is_some() { 44.0 } else { 22.0 };
    t.diameter("Dd", disc.radius, t.x(disc.thickness), outside);
}

/// One roller on the disc.
fn paint_one_roller(pen: &Pen, rect: Rect, set: Set) {
    let (disc, r) = (set.disc, set.rollers);
    let ([low, high], d) = (set.roller(), 2.0 * r.radius);
    let content = Rect::from_min_max(rect.min + vec2(70.0, 34.0), rect.max - vec2(70.0, 26.0));
    // a thick disc is only shown in part
    let shown = disc.thickness.min(1.2 * r.width.max(0.6 * d));
    let bottom = disc.thickness - shown;
    let levels = vec![(bottom, 0.0), (disc.thickness, 26.0), (low, 7.0), (high, 40.0)];
    // the same scale in both directions
    let s = (content.width() as f64 / (2.2 * d)).min(content.height() as f64 / (high - bottom));
    let across = Ruler::new(vec![(-1.1 * d, 0.0), (0.0, 0.0), (1.1 * d, 0.0)], content.width(), s);
    let levels = Ruler::new(levels, content.height(), s);
    let x = |u: f64| content.center().x + across.px(u) - 0.5 * across.len();
    let y = |v: f64| content.center().y + 0.5 * levels.len() - levels.px(v);
    let area = |u: f64, v: [f64; 2]| Rect::from_two_pos(pos2(x(-u), y(v[0])), pos2(x(u), y(v[1])));
    let (p, line) = (pen.p, Stroke::new(1.2, pen.ink));

    // ---- a piece of the disc, broken off on both sides and maybe below
    let plate = area(1.1 * d, [bottom, disc.thickness]);
    p.rect_filled(plate, 0.0, mix(part_color("disc", 2), WHITE, 0.55));
    hatch(p, plate, pen.ink);
    p.line_segment([plate.left_top(), plate.right_top()], line);
    if shown == disc.thickness {
        p.line_segment([plate.left_bottom(), plate.right_bottom()], line);
    }
    let lines = if r.enabled { line } else { Stroke::new(1.0, pen.ink.gamma_multiply(0.7)) };
    let stud = area(disc.studs.hole, [bottom, if r.enabled { high } else { disc.thickness }]);
    let fill = if pen.lit("ds") { HILITE } else if r.enabled { mix(roller_color(), WHITE, 0.65) } else { pen.bg };
    p.rect_filled(stud, 0.0, fill);
    for edge in [[stud.left_top(), stud.left_bottom()], [stud.right_top(), stud.right_bottom()]] {
        p.line_segment(edge, line);
    }
    let body = area(r.radius, [low, high]);
    let color = mix(roller_color(), WHITE, if r.enabled { 0.3 } else { 0.8 });
    // small chamfers are drawn larger to be visible
    let chamfer = if r.chamfer > 0.0 { ((r.chamfer * s) as f32).max(4.0) } else { 0.0 };
    paint_roller(p, body, chamfer, color, lines, pen.lit("C"));
    // the stud goes through the roller
    if r.enabled {
        for u in [-disc.studs.hole, disc.studs.hole] {
            p.extend(Shape::dashed_line(&[pos2(x(u), y(high)), pos2(x(u), y(low))], Stroke::new(0.8, pen.ink), 4.0, 3.0));
        }
    }
    pen.axis(pos2(x(0.0), body.top() - 6.0), pos2(x(0.0), plate.bottom() + 6.0));

    // ---- dimensions
    let above = body.top() - 13.0;
    for x in [body.left(), body.right()] {
        pen.thin(pos2(x, body.top() + chamfer - 2.0), pos2(x, above - 4.0));
    }
    span(pen, "d", pos2(body.left(), above), pos2(body.right(), above));
    pen.sym_as(pos2(x(0.0), above - 3.0), Align2::CENTER_BOTTOM, "d", &format!("d {}", trim(d, 3)));
    let side = plate.right() + 12.0;
    for v in [low, high] {
        pen.thin(pos2(body.right() + 2.0, y(v)), pos2(side + 4.0, y(v)));
    }
    span(pen, "w", pos2(side, y(high)), pos2(side, y(low)));
    pen.sym_as(pos2(side + 5.0, 0.5 * (y(high) + y(low)) - 4.0), Align2::LEFT_CENTER, "w", &format!("w {}", trim(r.width, 3)));
    let near = body.right() + 0.5 * (plate.right() - body.right());
    span(pen, "g", pos2(near, y(low)), pos2(near, y(disc.thickness)));
    pen.sym_as(pos2(side + 5.0, y(low) + 12.0), Align2::LEFT_CENTER, "g", &format!("g {}", trim(r.gap, 3)));
    let below = plate.bottom() + 9.0;
    for x in [stud.left(), stud.right()] {
        pen.thin(pos2(x, plate.bottom() + 1.0), pos2(x, below + 4.0));
    }
    span(pen, "ds", pos2(stud.left(), below), pos2(stud.right(), below));
    pen.sym_as(pos2(stud.right() + 18.0, below + 2.0), Align2::LEFT_CENTER, "ds", &format!("ds {}", trim(2.0 * disc.studs.hole, 3)));
    if r.chamfer > 0.0 {
        pen.sym_as(pos2(body.left() - 6.0, body.top() - 3.0), Align2::RIGHT_CENTER, "C", &format!("C {}", trim(r.chamfer, 3)));
    }
    if shown == disc.thickness {
        let side = plate.left() - 12.0;
        for v in [0.0, disc.thickness] {
            pen.thin(pos2(plate.left() - 2.0, y(v)), pos2(side - 4.0, y(v)));
        }
        span(pen, "T", pos2(side, y(disc.thickness)), pos2(side, y(0.0)));
        pen.sym_as(pos2(side - 5.0, 0.5 * (y(0.0) + y(disc.thickness))), beside(-1.0), "T", &format!("T {}", trim(disc.thickness, 3)));
    }
}

// ---------------------------------------------------------------------------
// legend and results

/// Draws something with this height that shows these symbols.
pub(super) type Draw<'a> = &'a dyn Fn(&mut Ui, f32, &[&str], &dyn Fn(&Pen, Rect));

/// What the page shows on the right. `name` and `label`: of the selected part; `sketch`: the plan is not
/// that of the parameters, which are wrong.
pub(super) fn legend(ui: &mut Ui, draw: Draw, spec: &GearSpec, plan: Option<&Plan>, sketch: bool, outlines: &[Outline], [label, name]: [&str; 2], hl: Option<&str>) {
    let Assembly::RollerCam { cam, disc, .. } = &spec.assembly else { return };
    let Some(set) = plan.and_then(Set::of) else { return };
    let wrong = if sketch { "(示意，參數有誤)" } else { "" };
    heading(ui, "整組 (由上方看)", wrong);
    draw(ui, 200.0, &["a", "N", "Dp", "z1", "i"], &|pen, r| paint_set(pen, r, outlines, set));
    let table = |ui: &mut Ui, rows: Vec<Row>| {
        if sketch {
            ui.weak("修正參數後，這裡會列出各尺寸。");
        } else {
            symbol_table(ui, rows, hl);
        }
    };
    let mm = |v: f64| format!("{} mm", trim(v, 3));
    match name {
        "cam" => {
            let d = body_dims(&cam.as_gear(), set.cam.outer, set.cam.length);
            heading(ui, "剖面圖 (滾子在下方)", label);
            let syms = ["L", "da", "L1", "D1", "L2", "D2", "B", "Bh", "s"];
            draw(ui, drawing_height(&d.bore, 208.0), &syms, &|pen, r| paint_cam(pen, r, &d, set));
            heading(ui, "滾子嵌入螺旋槽 (垂直凸輪軸的剖面)", "");
            draw(ui, 196.0, &["H", "e", "c"], &|pen, r| paint_engagement(pen, r, set));
            let [ends, middle] = set.cam.pressure_angles().map(f64::to_degrees);
            let mut rows = vec![
                row("z1", "頭數", set.cam.starts.to_string()),
                row("da", "外徑", mm(2.0 * set.cam.outer)),
                row("dk", "槽底直徑", mm(2.0 * set.cam.core)),
                row("L", "螺旋槽長度", mm(set.cam.length)),
                row("e", "滾子嵌入深度", mm(set.mesh.engagement)),
                row("c", "滾子到槽底的間隙", mm(set.cam.top - set.cam.core)),
                row("H", "圓盤上面到凸輪軸心", mm(set.mesh.cam_axis_height)),
                row("P", "導程 (中央)", mm(set.lead() )),
                row("α", "壓力角 (中央／兩端)", format!("{}° ／ {}°", trim(middle, 1), trim(ends, 1))),
            ];
            rows.extend(body_rows(&d, "左", "右"));
            table(ui, rows);
        }
        "disc" => {
            let d = body_dims(&disc.as_gear(), set.disc.radius, set.disc.thickness);
            heading(ui, "剖面圖 (左 = 下面，右 = 上面)", label);
            let syms = ["Dd", "T", "Dh", "dh", "n", "L1", "D1", "L2", "D2", "B", "Bh", "s"];
            draw(ui, drawing_height(&d.bore, 224.0), &syms, &|pen, r| paint_disc(pen, r, &d, set));
            let mut rows = vec![
                row("Dd", "直徑", mm(2.0 * set.disc.radius)),
                row("T", "厚度", mm(set.disc.thickness)),
                row("Dp", "滾子節圓直徑", mm(2.0 * set.disc.studs.circle)),
                row("ds", "滾子軸的孔", format!("{} × Ø{} mm", set.disc.studs.count, trim(2.0 * set.disc.studs.hole, 3))),
            ];
            if let Some(b) = set.disc.bolts {
                rows.push(row("dh", "螺栓孔", format!("{} × Ø{} mm", b.count, trim(2.0 * b.hole, 3))));
                rows.push(row("Dh", "螺栓孔節圓直徑", mm(2.0 * b.circle)));
            }
            rows.extend(body_rows(&d, "左 (下)", "右 (上)"));
            table(ui, rows);
        }
        _ => {
            let r = set.rollers;
            heading(ui, "滾子與它的軸", label);
            if !r.enabled {
                ui.weak("不產生滾子，圓盤上只有軸孔");
            }
            draw(ui, 208.0, &["d", "w", "g", "ds", "C", "T"], &|pen, r| paint_one_roller(pen, r, set));
            heading(ui, "滾子嵌入螺旋槽 (垂直凸輪軸的剖面)", "");
            draw(ui, 196.0, &[], &|pen, r| paint_engagement(pen, r, set));
            table(
                ui,
                vec![
                    row("N", "數量", r.studs.count.to_string()),
                    row("d", "滾子直徑", mm(2.0 * r.radius)),
                    row("w", "滾子寬度", mm(r.width)),
                    row("g", "滾子到圓盤的間隙", mm(r.gap)),
                    row("ds", "軸徑", mm(2.0 * r.studs.hole)),
                    row("C", "滾子兩端的導角", if r.chamfer > 0.0 { format!("{} mm × 45°", trim(r.chamfer, 3)) } else { "無".into() }),
                    row("Lr", "軸長 (圓盤下面到滾子頂端)", mm(set.roller()[1])),
                ],
            );
        }
    }
    if let Some(o) = outlines.iter().find(|o| o.name == name) {
        heading(ui, if name == "disc" { "端面圖 (由下方看)" } else { "端面圖 (由左側看)" }, label);
        let room = if o.screws.is_empty() { 6.0 } else { 14.0 };
        draw(ui, 176.0, &[], &|pen, r| paint_end_view(pen, r.shrink2(vec2(8.0, room)), &o.local()));
    }
    ui.add_space(8.0);
}

/// Hubs, shafts and bore of a part, whose sides have these names.
pub(super) fn body_rows(d: &SectionDims, left: &str, right: &str) -> Vec<Row> {
    let mut rows = Vec::new();
    let mm = |v: f64| format!("{} mm", trim(v, 3));
    for (i, (side, key)) in [(left, "左"), (right, "右")].into_iter().enumerate() {
        if let Some((dia, length)) = d.hubs[i] {
            rows.push(row(["D1", "D2"][i], format!("{side}肩部直徑"), mm(dia)));
            rows.push(row(["L1", "L2"][i], format!("{side}肩部厚度"), mm(length)));
        }
        rows.extend(shaft_rows(key, &format!("{side}軸"), &d.shafts[i]));
    }
    rows.extend(bore_rows(&d.bore, "心軸孔"));
    if let Some((s, _)) = d.screw {
        rows.push(row("s", "徑向止付螺絲孔徑", mm(s)));
    }
    rows
}

/// The parts of a roller cam and how they work together, or nothing for other sets.
pub(super) fn results(ui: &mut Ui, plan: &Plan) -> bool {
    let Some(set) = Set::of(plan) else { return false };
    let (cam, disc, r) = (set.cam, set.disc, set.rollers);
    egui::Grid::new("parts").striped(true).min_row_height(15.0).spacing([16.0, 2.0]).show(ui, |ui| {
        for h in ["零件", "數量", "外徑", "長度／厚度", "其他尺寸"] {
            ui.label(RichText::new(h).strong());
        }
        ui.end_row();
        let bolts = disc.bolts.map_or(String::new(), |b| format!(" · 螺栓孔 {} × Ø{} 於 Ø{}", b.count, trim(2.0 * b.hole, 3), trim(2.0 * b.circle, 3)));
        let hand = if cam.turns > 0.0 { "右旋" } else { "左旋" };
        let rows = [
            (
                "螺旋槽凸輪",
                1,
                [2.0 * cam.outer, cam.length],
                format!("{hand} {} 頭 · 槽底 Ø{} · 嵌入深度 {} · 槽底間隙 {}", cam.starts, trim(2.0 * cam.core, 3), trim(cam.outer - cam.top, 3), trim(cam.top - cam.core, 3)),
            ),
            (
                "軸承盤",
                1,
                [2.0 * disc.radius, disc.thickness],
                format!("滾子節圓 Ø{} · 滾子孔 {} × Ø{}{bolts}", trim(2.0 * disc.studs.circle, 3), disc.studs.count, trim(2.0 * disc.studs.hole, 3)),
            ),
            (
                if r.enabled { "滾子 (含軸)" } else { "滾子 (不產生)" },
                r.studs.count,
                [2.0 * r.radius, r.width],
                format!("軸 Ø{} × {} · 到圓盤的間隙 {} · 導角 {}", trim(2.0 * r.studs.hole, 3), trim(set.roller()[1], 3), trim(r.gap, 3), trim(r.chamfer, 3)),
            ),
        ];
        for (name, count, sizes, more) in rows {
            ui.label(name);
            ui.label(count.to_string());
            for v in sizes {
                ui.label(trim(v, 3));
            }
            ui.label(more);
            ui.end_row();
        }
    });
    ui.add_space(3.0);
    let [ends, middle] = cam.pressure_angles().map(f64::to_degrees);
    let mesh = &plan.meshes[0];
    let turns = if mesh.interference.is_some_and(|d| d <= 1e-3 * cam.tool / 3.0) { " · ✔ 轉動無干涉" } else { "" };
    ui.label(format!(
        "凸輪－滾子：中心距 a = {} · 凸輪軸心在圓盤上面 H = {} · 背隙 {}{turns}",
        trim(set.a, 4),
        trim(set.mesh.cam_axis_height, 3),
        trim(2.0 * (cam.tool - r.radius), 4)
    ));
    ui.label(format!(
        "導程 {} · 壓力角 中央 {}°、兩端 {}° · 槽中的滾子平均 {} 個 · 肋最薄 {}",
        trim(set.lead(), 3),
        trim(middle, 1),
        trim(ends, 1),
        trim(mesh.transverse_contact_ratio, 2),
        trim(set.mesh.min_rib_thickness, 2)
    ));
    true
}
