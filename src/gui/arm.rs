//! What only the page of simple strain wave gears has: the arm with its two ordinary bearings.

use super::cam::{body_rows, hub_dimensions, Draw};
use super::draw2d::{arrow_head, mix, paint_outlines, pin_outline, radius, wall_outline, Outline, Pen, HILITE, WHITE};
use super::editor::{auto_field, body_editor, choices, mark, picture_button, Context, Hl};
use super::legend::{drawing_height, heading, row, trim, Row};
use super::section::{hubs_and_shafts, is_blind, paint_seat_icon, Ruler, SectionDims, Turned, EDGE, LABELLED};
use super::wave::{paint_bearing, paint_races, Set};
use crate::calc::Plan;
use crate::params::*;
use crate::render::part_color;
use crate::strain_wave::{largest_bearings, standard_name, Arm, Bearing, STANDARD};
use eframe::egui::{pos2, vec2, Align2, Color32, Painter, Pos2, Rect, RichText, Stroke, StrokeKind, Ui};

/// A bar or a disc with two bearings, seen along the axis.
fn paint_arm_icon(p: &Painter, c: Pos2, shape: ArmShape, ink: Color32) {
    let line = Stroke::new(1.6, ink);
    let distance = match shape {
        ArmShape::Bar => {
            p.rect_stroke(Rect::from_center_size(c, vec2(26.0, 9.0)), 4.5, line, StrokeKind::Middle);
            8.5
        }
        ArmShape::Disc => {
            p.circle_stroke(c, 10.5, line);
            6.0
        }
    };
    for side in [-distance, distance] {
        p.circle_filled(c + vec2(side, 0.0), 2.0, ink);
    }
    p.circle_stroke(c, 1.8, Stroke::new(1.0, ink));
}

pub(super) fn arm_editor(ui: &mut Ui, hl: &mut Hl, a: &mut WaveArm, plan: Option<&Plan>, cx: &Context) {
    let set = plan.and_then(Set::of);
    let arm = set.and_then(|s| s.driven.arm());
    ui.horizontal(|ui| {
        ui.label("形狀");
        for (shape, label, hint) in [
            (ArmShape::Bar, "長條", "兩端是圓頭的長條，最輕、最省材料"),
            (ArmShape::Disc, "圓盤", "整片的圓盤，剛性較好"),
        ] {
            let draw = |p: &Painter, at, ink| paint_arm_icon(p, at, shape, ink);
            let r = picture_button(ui, label, label, 86.0, 22.0, a.shape == shape, &draw).on_hover_text(hint);
            mark(hl, "La", &r);
            if r.clicked() && a.shape != shape {
                // the same number would mean something else
                (a.shape, a.length) = (shape, 0.0);
            }
        }
    });
    let mut line = |ui: &mut Ui, sym: &str, label: &str, v: &mut f64, present: Option<f64>, hint: &str| {
        ui.horizontal(|ui| auto_field(ui, hl, sym, &format!("{label} {sym}"), v, present, hint));
    };
    if a.shape == ArmShape::Bar {
        line(ui, "La", "全長", &mut a.length, arm.map(|a| 2.0 * a.half[0]), "自動：兩端圓頭的圓心剛好在兩個軸承的中心");
        line(ui, "Wa", "寬度", &mut a.width, arm.map(|a| 2.0 * a.half[1]), "自動：軸承外徑的 0.7 倍，有肩部時至少和肩部一樣寬");
    } else {
        line(ui, "La", "圓盤直徑", &mut a.length, arm.map(|a| 2.0 * a.half[0]), "自動：剛好放得進撐開後的柔輪");
    }
    line(ui, "ta", "厚度", &mut a.thickness, arm.map(|a| a.thickness), "自動：軸承寬度的 0.6 倍");

    // ---- what the bearings sit on
    ui.horizontal(|ui| {
        ui.label("裝軸承");
        for (seat, label, hint) in [
            (Seat::Pin, "軸銷", "兩支軸銷和轉臂做成一體，軸承直接套上去"),
            (Seat::Hole, "孔", "兩個貫穿孔，另外用螺絲或軸銷裝軸承"),
        ] {
            let draw = |p: &Painter, at, ink| paint_seat_icon(p, at, seat, ink);
            let r = picture_button(ui, label, label, 82.0, 19.0, a.seat == seat, &draw).on_hover_text(hint);
            mark(hl, "ds", &r);
            if r.clicked() {
                a.seat = seat;
            }
        }
        if let Some(a) = arm {
            ui.weak(format!("中心距 A = {} mm (自動)", trim(2.0 * a.seats.circle, 3))).on_hover_text("由軸承外徑、柔輪內徑與變形係數決定，剛好把柔輪撐開");
        }
    });
    let mut line = |ui: &mut Ui, sym: &str, label: &str, v: &mut f64, present: Option<f64>, hint: &str| {
        ui.horizontal(|ui| auto_field(ui, hl, sym, &format!("{label} {sym}"), v, present, hint));
    };
    let present = arm.map(|a| 2.0 * a.seats.hole);
    if a.seat == Seat::Pin {
        line(ui, "ds", "軸銷直徑", &mut a.seat_diameter, present, "自動：和軸承內徑相同。配合的鬆緊請自行加減");
        line(ui, "Ls", "軸銷長度", &mut a.pin_length, arm.map(|a| a.pin_length), "由軸承靠著的面算起。自動：和軸承一樣寬");
    } else {
        line(ui, "ds", "孔徑", &mut a.seat_diameter, present, "自動：和軸承內徑相同");
    }
    let r = ui.checkbox(&mut a.spacer.enabled, RichText::new("墊高圈").strong());
    mark(hl, "Dr", &r.on_hover_text("軸銷或孔周圍凸起的一圈，只頂住軸承內圈，讓外圈可以自由轉動"));
    if a.spacer.enabled {
        let spacer = arm.and_then(|a| a.spacer);
        let mut line = |ui: &mut Ui, sym: &str, label: &str, v: &mut f64, present: Option<f64>, hint: &str| {
            ui.horizontal(|ui| auto_field(ui, hl, sym, &format!("{label} {sym}"), v, present, hint));
        };
        line(ui, "Dr", "墊高圈直徑", &mut a.spacer.diameter, spacer.map(|s| 2.0 * s[0]), "只能頂到內圈。自動：軸承內徑往外徑的 1/4 處");
        line(ui, "hr", "墊高圈高度", &mut a.spacer.height, spacer.map(|s| s[1]), "自動：軸承寬度的 1/10");
    }
    ui.weak("左 = 柔輪的開口端，右 = 柔輪裡面，也是裝軸承的一面");
    let mut part = a.as_gear();
    body_editor(ui, hl, &mut part, &Context { face_width: set.map_or(cx.face_width, |s| s.driven.face_width), chamfers: &[], ..*cx });
    let thickness = a.thickness;
    a.take_body(part);
    a.thickness = thickness;
}

pub(super) fn pair_editor(ui: &mut Ui, hl: &mut Hl, b: &mut ArmBearings, plan: Option<&Plan>) {
    let set = plan.and_then(Set::of);
    let present = set.and_then(|s| s.bearing).map(size_of);
    ui.horizontal(|ui| {
        for (made, label, hint) in [
            (true, "產生軸承", "內圈、外圈與鋼珠也一起產生 (簡化，不含保持架)"),
            (false, "只留空間", "只留出軸承的位置，組裝時裝上買來的軸承"),
        ] {
            let r = ui.radio_value(&mut b.enabled, made, label).on_hover_text(hint);
            mark(hl, "De", &r);
        }
    });
    ui.weak("兩個軸承尺寸相同，分別裝在轉臂的兩端");
    let most = set.map(|s| largest_bearings(s.oval, s.flex.mn).into_iter().fold(f64::MAX, f64::min));
    let own = [b.inner_diameter, b.outer_diameter, b.width];
    let fits = |size: &[f64; 3]| most.is_none_or(|m| size[1] <= m);
    if let Some(size) = standard_choice(ui, "標準軸承", own == [0.0; 3], present, fits) {
        [b.inner_diameter, b.outer_diameter, b.width] = size;
    }
    let mut line = |ui: &mut Ui, sym: &str, label: &str, v: &mut f64, i: usize, hint: &str| {
        ui.horizontal(|ui| auto_field(ui, hl, sym, &format!("{label} {sym}"), v, present.map(|p| p[i]), hint));
    };
    line(ui, "di", "內徑", &mut b.inner_diameter, 0, "自動：依外徑選標準軸承");
    line(ui, "De", "外徑", &mut b.outer_diameter, 1, "自動：在柔輪內徑的 0.4 倍以內，最大的標準軸承");
    line(ui, "Bw", "寬度", &mut b.width, 2, "自動：依外徑選標準軸承");
    if let Some(most) = most {
        ui.weak(format!("外徑最多 {} mm：再大，兩個軸承會互相碰到，或碰到柔輪的側邊", trim(most, 3)));
    }
}

/// Drop-down list of the standard bearings that fit. `auto`: nothing is given; `present`: dimensions of the bearing that is
/// used. Returns the dimensions of the chosen one, or zeros for an automatic choice.
pub(super) fn standard_choice(ui: &mut Ui, title: &str, auto: bool, present: Option<[f64; 3]>, fits: impl Fn(&[f64; 3]) -> bool) -> Option<[f64; 3]> {
    let mut chosen = None;
    let name = present.and_then(standard_name);
    let text = match (auto, name) {
        (true, Some(name)) => format!("自動 ({name})"),
        (true, None) => "自動".into(),
        (false, Some(name)) => name.into(),
        (false, None) => "自訂尺寸".into(),
    };
    ui.horizontal(|ui| {
        ui.label(title);
        choices(ui, title, &text, 128.0, |ui| {
            if ui.selectable_label(auto, "自動").clicked() {
                chosen = Some([0.0; 3]);
            }
            for (own, size) in STANDARD.iter().filter(|(_, size)| fits(size)) {
                let [d, outer, width] = size;
                if ui.selectable_label(!auto && name == Some(*own), format!("{own}   {d} × {outer} × {width}")).clicked() {
                    chosen = Some(*size);
                }
            }
        });
        ui.weak("內徑 × 外徑 × 寬度");
    });
    chosen
}

/// Diameters and width of a bearing.
fn size_of(b: &Bearing) -> [f64; 3] {
    [2.0 * b.inner, 2.0 * b.outer, b.width]
}

// ---------------------------------------------------------------------------
// drawings

/// Section of the arm along the long axis, with the bearings on it.
fn paint_arm(pen: &Pen, rect: Rect, d: &SectionDims, set: Set, arm: &Arm) {
    let (half, thick, e, r) = (arm.half[0], arm.thickness, arm.seats.circle, arm.seats.hole);
    let (top, end, pins) = (arm.top(), arm.end(), arm.seat == Seat::Pin);
    let left = if d.hubs[0].is_some() { 44.0 } else { 20.0 };
    let bottom = if is_blind(&d.bore) { 32.0 } else { 6.0 };
    let (blocks, ends) = hubs_and_shafts(d, thick);
    // the length of the pins needs a line of its own if something else follows on this side
    let above = if pins && ends[1] > thick { 18.0 } else { 0.0 };
    let content = Rect::from_min_max(rect.min + vec2(left, 34.0 + above), rect.max - vec2(94.0, bottom));
    let bearing = set.bearing.map(|b| (b, b.z - set.from));
    let reach = bearing.map_or(half, |(b, _)| (e + b.outer).max(half));
    let r_max = blocks.iter().map(|b| b.r).fold(reach, f64::max);
    let room = 0.5 * content.height();
    let mut across = vec![(0.0, 0.0), (e - r, 0.0), (e, EDGE), (e + r, EDGE), (half, EDGE), (r_max, 0.0)];
    across.extend(arm.spacer.iter().flat_map(|s| [(e - s[0], 0.0), (e + s[0], 3.0)]));
    across.extend(bearing.iter().flat_map(|(b, _)| [(e - b.outer, 0.0), (e + b.outer, 0.0)]));
    across.extend(blocks.iter().map(|b| (b.r, EDGE)));
    across.extend(d.bore.iter().map(|b| (0.5 * b.size, EDGE)));
    let across = Ruler::new(across, room, room as f64 / r_max);
    let whole = bearing.map_or(end, |(b, z)| (z + b.width).max(end)).max(ends[1]);
    let scale = (room as f64 / r_max).max(0.4 * content.width() as f64 / (whole - ends[0]).max(1e-3));
    let mut along = vec![(0.0, 0.0), (thick, 24.0), (top, 9.0), (end, LABELLED), (whole, 0.0)];
    along.extend(bearing.iter().map(|(b, z)| (z + b.width, 0.0)));
    along.extend(blocks.iter().flat_map(|b| [(b.z[0], 0.0), (b.z[1], LABELLED)]));
    let along = Ruler::new(along, content.width(), scale);
    let color = part_color("arm", 6);
    let t = Turned { pen, x0: content.center().x - 0.5 * along.len(), yc: content.center().y, along, across, color };
    let line = Stroke::new(1.2, pen.ink);
    if let Some((b, z)) = bearing {
        for (axis, side) in [(e, 1.0), (e, -1.0), (-e, 1.0), (-e, -1.0)] {
            paint_races(&t, b, z, axis, side, true);
        }
    }
    t.blocks(&blocks);
    t.cut(t.area([0.0, thick], [half, -half]), pen.lit("ta") || pen.lit("La") || pen.lit("Wa"));
    for side in [e, -e] {
        if let Some([rs, _]) = arm.spacer {
            t.cut(t.area([thick, top], [side + rs, side - rs]), pen.lit("Dr") || pen.lit("hr"));
        }
        if pins {
            t.cut(t.area([top, end], [side + r, side - r]), pen.lit("ds") || pen.lit("Ls"));
        } else {
            let hole = t.area([0.0, top], [side + r, side - r]);
            pen.p.rect_filled(hole.expand2(vec2(1.0, 0.0)), 0.0, if pen.lit("ds") { HILITE } else { pen.bg });
            pen.p.line_segment([hole.left_top(), hole.right_top()], line);
            pen.p.line_segment([hole.left_bottom(), hole.right_bottom()], line);
        }
        pen.axis(pos2(t.x(0.0) - 6.0, t.y(side)), pos2(t.x(whole) + 40.0, t.y(side)));
    }
    if let Some(bore) = &d.bore {
        t.bore(bore, ends, 0.5 * thick);
    }
    t.screws(d, [0.0, thick]);
    t.axis();

    // ---- dimensions
    let line = t.y(r_max) - 13.0;
    t.length("ta", [0.0, thick], half, line);
    if pins {
        t.length("Ls", [top, end], e + r, line - above);
    }
    hub_dimensions(&t, d, [0.0, thick], ends, line);
    let right = t.x(whole);
    // the lower pin or hole
    let x = if pins { t.x(end) } else { t.x(top) };
    let y = [t.y(-(e - r)), t.y(-(e + r))];
    for y in y {
        pen.thin(pos2(x + 2.0, y), pos2(right + 16.0, y));
    }
    super::cam::span(pen, "ds", pos2(right + 12.0, y[0]), pos2(right + 12.0, y[1]));
    pen.sym(pos2(right + 17.0, y[0] - 8.0), Align2::LEFT_CENTER, "ds");
    pen.dim("A", pos2(right + 36.0, t.y(e)), pos2(right + 36.0, t.y(-e)));
    pen.sym(pos2(right + 41.0, t.yc - 9.0), Align2::LEFT_CENTER, "A");
    t.diameter("La", half, t.x(thick), right + 62.0);
    if let Some([rs, _]) = arm.spacer {
        // from the free space between both bearings
        let on = pos2(t.x(0.5 * (thick + top)), t.y(e - rs));
        let away = vec2(12.0, (t.y(bearing.map_or(e - rs, |(b, _)| e - b.outer)) - on.y).max(0.0) + 9.0);
        pen.thin(on, on + away);
        arrow_head(pen.p, on, -away, pen.ink);
        let sym = if pen.lit("hr") { "hr" } else { "Dr" };
        pen.sym_as(on + away + vec2(3.0, 3.0), Align2::LEFT_CENTER, sym, "Dr, hr");
    }
}

/// The parts in the flexspline seen along the axis; the long axis points up like in the sections. `front`: whether the bearings
/// lie in front of the arm, as seen from the bottom of the flexspline.
fn paint_inside(pen: &Pen, rect: Rect, outlines: &[Outline], set: Set, arm: &Arm, front: bool) {
    let content = Rect::from_min_max(rect.min + vec2(66.0, 6.0), rect.max - vec2(66.0, if front { 8.0 } else { 26.0 }));
    let named = |names: &[&str]| outlines.iter().filter(|o| names.contains(&o.name.as_str())).cloned().collect::<Vec<Outline>>();
    let bearings = named(&["ball", "bearing_inner", "bearing_outer"]);
    let mut parts = vec![wall_outline(set.oval, [set.cup.inner, set.cup.outer])];
    if front {
        parts.extend(named(&["arm"]));
        parts.extend(bearings);
        if arm.seat == Seat::Pin {
            parts.extend((0..arm.seats.count).map(|k| pin_outline(arm.seats.center(k), arm.seats.hole)));
        }
    } else {
        parts.extend(bearings);
        parts.extend(named(&["arm"]));
    }
    let parts: Vec<Outline> = parts.into_iter().map(Outline::upright).collect();
    let behind = mix(part_color("flexspline", 6), WHITE, 0.7);
    let (s, tp) = paint_outlines(pen.p, content, &parts, behind, pen.ink);
    let c = tp([0.0, 0.0]);
    let px = |v: f64| (v * s as f64) as f32;
    let reach = radius(&parts[0]) * s;
    pen.axis(c - vec2(0.0, reach + 5.0), c + vec2(0.0, reach + 5.0));
    pen.axis(c - vec2(reach + 5.0, 0.0), c + vec2(reach + 5.0, 0.0));

    // ---- on the left the distance of the bearings
    let (e, x) = (px(arm.seats.circle), c.x - reach - 12.0);
    for y in [c.y - e, c.y + e] {
        pen.axis(pos2(c.x + 8.0, y), pos2(x - 4.0, y));
    }
    pen.dim("A", pos2(x, c.y - e), pos2(x, c.y + e));
    pen.sym_as(pos2(x - 5.0, c.y - 9.0), Align2::RIGHT_CENTER, "A", &format!("A {}", trim(2.0 * arm.seats.circle, 3)));
    let x = c.x + reach + 12.0;
    if front {
        let Some(b) = set.bearing else { return };
        let y = [arm.seats.circle + b.outer, arm.seats.circle - b.outer].map(|v| c.y - px(v));
        for y in y {
            pen.thin(pos2(c.x, y), pos2(x + 4.0, y));
        }
        pen.dim("De", pos2(x, y[0]), pos2(x, y[1]));
        pen.sym_as(pos2(x + 5.0, 0.5 * (y[0] + y[1])), Align2::LEFT_CENTER, "De", &format!("De {}", trim(2.0 * b.outer, 3)));
        return;
    }
    let half = arm.half.map(px);
    for side in [-1.0, 1.0] {
        pen.thin(c + vec2(0.0, side * half[0]), pos2(x + 4.0, c.y + side * half[0]));
    }
    pen.dim("La", pos2(x, c.y - half[0]), pos2(x, c.y + half[0]));
    pen.sym_as(pos2(x + 5.0, c.y - 9.0), Align2::LEFT_CENTER, "La", &format!("La {}", trim(2.0 * arm.half[0], 3)));
    if arm.shape == ArmShape::Bar {
        let y = c.y + reach + 10.0;
        for side in [-1.0, 1.0] {
            pen.thin(c + vec2(side * half[1], px(arm.center())), pos2(c.x + side * half[1], y + 4.0));
        }
        super::cam::span(pen, "Wa", pos2(c.x - half[1], y), pos2(c.x + half[1], y));
        let at = pos2(c.x + half[1].max(9.0) + 8.0, y);
        pen.sym_as(at, Align2::LEFT_CENTER, "Wa", &format!("Wa {}", trim(2.0 * arm.half[1], 3)));
    }
}

/// Drawings and sizes of the arm or of the bearings. `table`: shows the sizes.
pub(super) fn legend(
    ui: &mut Ui,
    draw: Draw,
    d: &SectionDims,
    set: Set,
    outlines: &[Outline],
    [label, name]: [&str; 2],
    table: &dyn Fn(&mut Ui, Vec<Row>),
) {
    let (Some(arm), Some(b)) = (set.driven.arm(), set.bearing) else { return };
    let mm = |v: f64| format!("{} mm", trim(v, 3));
    let diameter = |r: f64| mm(2.0 * r);
    let distance = row("A", "兩軸承的中心距", diameter(arm.seats.circle));
    if name == "arm" {
        heading(ui, "剖面圖 (沿長軸，裝上兩個軸承)", label);
        let syms = ["La", "ta", "A", "ds", "Ls", "Dr", "hr", "L1", "D1", "L2", "D2", "B", "Bh", "s"];
        draw(ui, drawing_height(&d.bore, 224.0), &syms, &|pen, r| paint_arm(pen, r, d, set, arm));
        let bar = arm.shape == ArmShape::Bar;
        let mut rows = vec![row("La", if bar { "全長" } else { "圓盤直徑" }, diameter(arm.half[0]))];
        rows.extend(bar.then(|| row("Wa", "寬度 (兩端圓頭的直徑)", diameter(arm.half[1]))));
        rows.extend([row("ta", "厚度", mm(arm.thickness)), distance]);
        if arm.seat == Seat::Pin {
            rows.extend([row("ds", "軸銷直徑", diameter(arm.seats.hole)), row("Ls", "軸銷長度", mm(arm.pin_length))]);
        } else {
            rows.push(row("ds", "孔徑", diameter(arm.seats.hole)));
        }
        if let Some([r, height]) = arm.spacer {
            rows.extend([row("Dr", "墊高圈直徑", diameter(r)), row("hr", "墊高圈高度", mm(height))]);
        }
        rows.extend(body_rows(d, "左", "右"));
        table(ui, rows);
        heading(ui, "端面圖 (由柔輪的開口端看)", label);
        draw(ui, 206.0, &["Wa"], &|pen, r| paint_inside(pen, r, outlines, set, arm, false));
    } else {
        let size = size_of(b);
        heading(ui, "剖面圖 (單個軸承的一側)", label);
        if !b.made {
            ui.weak("只留空間，不產生軸承；圖上的鋼珠是示意。");
        }
        draw(ui, 178.0, &["di", "De", "Bw"], &|pen, r| paint_bearing(pen, r, b, "De"));
        let mut rows: Vec<Row> = standard_name(size).map(|n| row("", "標準型號 (深溝滾珠軸承)", n)).into_iter().collect();
        rows.extend([
            row("di", "內徑", mm(size[0])),
            row("De", "外徑", mm(size[1])),
            row("Bw", "寬度", mm(size[2])),
            row("Dw", "鋼珠直徑 (簡化)", diameter(b.ball)),
            row("N", "每個軸承的鋼珠數量 (簡化)", b.count.to_string()),
            distance,
            row("g", "兩個軸承之間的空隙", diameter(b.apart - b.outer)),
        ]);
        table(ui, rows);
        heading(ui, "端面圖 (由柔輪裡面看)", label);
        draw(ui, 190.0, &["A"], &|pen, r| paint_inside(pen, r, outlines, set, arm, true));
    }
}
