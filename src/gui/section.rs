//! Section drawings of the dimension legend: gears with hubs and shafts, planet carriers and racks.

use super::draw2d::{bore_pts, fill_polygon, hatch, hatch_polygon, mix, paint_bar, paint_strip, Pen, HILITE, HILITE_INK, WHITE};
use crate::bevel::Bevel;
use crate::calc::GearGeom;
use crate::geom::{v2, V3};
use crate::params::*;
use crate::rack::{space_middle, Bar, RackOutline};
use crate::spokes::SpokePlan;
use eframe::egui::{self, pos2, vec2, Align2, Painter, Pos2, Rect, Shape, Stroke, Vec2};

/// Fewest pixels between two edges of a drawing.
pub(super) const EDGE: f32 = 5.0;
/// Fewest pixels for the length of a hub or a shaft section with its label.
pub(super) const LABELLED: f32 = 16.0;

/// Positions in a drawing: to scale, but its edges stay apart so that all of them can be seen.
pub(super) struct Ruler {
    /// Positions [mm] and [pixels] of the edges.
    marks: Vec<(f64, f32)>,
    /// Pixels per mm where there is enough room.
    pub scale: f64,
}

impl Ruler {
    /// `marks`: positions [mm] of the edges and the fewest pixels between each and the one before it.
    /// All together get at most `room` pixels, and `scale` pixels per mm if there is enough room.
    pub fn new(mut marks: Vec<(f64, f32)>, room: f32, scale: f64) -> Ruler {
        marks.sort_by(|a, b| a.0.total_cmp(&b.0));
        let same = 1e-3f64.max(1e-9 * (marks[marks.len() - 1].0 - marks[0].0));
        marks.dedup_by(|b, a| {
            let joined = b.0 - a.0 < same;
            if joined {
                a.1 = a.1.max(b.1);
            }
            joined
        });
        if marks.len() < 2 {
            marks.push((marks[0].0 + 1.0, EDGE));
        }
        let gaps: Vec<(f64, f32)> = marks.windows(2).map(|w| (w[1].0 - w[0].0, w[1].1)).collect();
        let least: f32 = gaps.iter().map(|g| g.1).sum();
        let shrink = (room / least.max(1.0)).min(1.0);
        let width = |g: &(f64, f32), s: f64| ((g.0 * s) as f32).max(g.1 * shrink);
        let total = |s: f64| gaps.iter().map(|g| width(g, s)).sum::<f32>();
        let mut s = scale;
        if total(s) > room {
            let (mut lo, mut hi) = (0.0, scale);
            for _ in 0..60 {
                let mid = 0.5 * (lo + hi);
                if total(mid) > room { hi = mid } else { lo = mid }
            }
            s = lo;
        }
        let mut at = 0.0;
        let mut out = vec![(marks[0].0, 0.0)];
        for (g, m) in gaps.iter().zip(&marks[1..]) {
            at += width(g, s);
            out.push((m.0, at));
        }
        Ruler { marks: out, scale: s }
    }

    /// Pixels of all edges together.
    pub fn len(&self) -> f32 {
        self.marks[self.marks.len() - 1].1
    }

    /// Pixels from the first edge to `v`.
    pub fn px(&self, v: f64) -> f32 {
        let i = self.marks.partition_point(|m| m.0 <= v).clamp(1, self.marks.len() - 1);
        let (a, b) = (self.marks[i - 1], self.marks[i]);
        a.1 + ((v - a.0) / (b.0 - a.0)).clamp(0.0, 1.0) as f32 * (b.1 - a.1)
    }
}

/// Number in a circle, the label of a shaft section.
pub fn circled(i: usize) -> String {
    match char::from_u32(0x2460 + i as u32).filter(|_| i < 20) {
        Some(c) => c.into(),
        None => format!("({})", i + 1),
    }
}

/// Symbol of a shaft section for highlighting. `shaft`: 左, 右 or 架.
pub fn step_key(shaft: &str, i: usize) -> String {
    format!("軸{shaft}{i}")
}

/// A cylinder of a section drawing.
pub(super) struct Block {
    pub key: String,
    pub label: Option<String>,
    pub r: f64,
    pub z: [f64; 2],
}

/// Sections (diameter, length) from the height `z` outwards. `out`: -1 to the left, 1 to the right.
pub(super) fn shaft_blocks(shaft: &str, steps: &[(f64, f64)], mut z: f64, out: f64) -> Vec<Block> {
    let block = |(i, &(dia, length)): (usize, &(f64, f64))| {
        let from = z;
        z += out * length;
        Block { key: step_key(shaft, i), label: Some(circled(i)), r: 0.5 * dia, z: [from.min(z), from.max(z)] }
    };
    steps.iter().enumerate().map(block).collect()
}

/// A section through the axis: the axis is horizontal, the left side on the left.
pub(super) struct Turned<'a> {
    pub pen: &'a Pen<'a>,
    pub x0: f32,
    pub yc: f32,
    pub along: Ruler,
    pub across: Ruler,
    pub color: [f32; 3],
}

impl Turned<'_> {
    pub fn x(&self, z: f64) -> f32 {
        self.x0 + self.along.px(z)
    }

    pub fn y(&self, r: f64) -> f32 {
        self.yc - self.across.px(r.abs()) * r.signum() as f32
    }

    pub fn area(&self, z: [f64; 2], r: [f64; 2]) -> Rect {
        Rect::from_two_pos(pos2(self.x(z[0]), self.y(r[0])), pos2(self.x(z[1]), self.y(r[1])))
    }

    /// Hatched material.
    pub fn cut(&self, r: Rect, lit: bool) {
        let p = self.pen.p;
        p.rect_filled(r, 0.0, if lit { HILITE } else { mix(self.color, WHITE, 0.55) });
        hatch(p, r, self.pen.ink);
        p.rect_stroke(r, 0.0, Stroke::new(1.2, self.pen.ink), egui::StrokeKind::Middle);
    }

    pub fn blocks(&self, blocks: &[Block]) {
        for b in blocks {
            self.cut(self.area(b.z, [b.r, -b.r]), b.label.is_some() && self.pen.lit(&b.key));
        }
        for b in blocks {
            if let Some(label) = &b.label {
                let at = pos2(self.x(0.5 * (b.z[0] + b.z[1])), self.y(b.r) - 8.0);
                self.pen.sym_as(at, Align2::CENTER_CENTER, &b.key, label);
            }
        }
    }

    /// The bore of a part that reaches from `ends[0]` to `ends[1]`, with its symbols. `middle`: where
    /// a through bore gets its label.
    pub fn bore(&self, bore: &Bore, ends: [f64; 2], middle: f64) {
        let (pen, p, r) = (self.pen, self.pen.p, 0.5 * bore.size);
        let line = Stroke::new(1.2, pen.ink);
        let blind = bore.depth > 0.0;
        let z = match bore.side {
            _ if !blind => ends,
            Side::Left => [ends[0], (ends[0] + bore.depth).min(ends[1])],
            Side::Right => [(ends[1] - bore.depth).max(ends[0]), ends[1]],
        };
        let hole = self.area(z, [r, -r]);
        let open = Side::BOTH.map(|side| !blind || bore.side == side);
        let over = open.map(|open| if open { 1.0 } else { 0.0 });
        p.rect_filled(Rect::from_min_max(hole.min - vec2(over[0], 0.0), hole.max + vec2(over[1], 0.0)), 0.0, pen.bg);
        let (left, right) = ([hole.left_top(), hole.left_bottom()], [hole.right_top(), hole.right_bottom()]);
        for (edge, drawn) in [([left[0], right[0]], true), ([left[1], right[1]], true), (left, !open[0]), (right, !open[1])] {
            if drawn {
                p.line_segment(edge, line);
            }
        }
        let at = if blind { hole.center().x } else { self.x(middle) };
        pen.dim("B", pos2(at, hole.top()), pos2(at, hole.bottom()));
        let label = pos2(at + 5.0, self.yc - (0.25 * hole.height()).max(7.0));
        if hole.height() < 30.0 {
            // it covers a part of the hatching
            p.rect_filled(Rect::from_center_size(label + vec2(4.0, 0.0), vec2(11.0, 13.0)), 2.0, pen.bg.gamma_multiply(0.85));
        }
        pen.sym(label, Align2::LEFT_CENTER, "B");
        if blind {
            let below = self.yc + self.across.len() + 11.0;
            for x in [hole.left(), hole.right()] {
                pen.thin(pos2(x, hole.bottom() + 1.0), pos2(x, below + 4.0));
            }
            pen.dim("Bh", pos2(hole.left(), below), pos2(hole.right(), below));
            pen.sym(pos2(hole.center().x, below + 1.0), Align2::CENTER_TOP, "Bh");
        }
    }

    /// Set screw holes in the hubs. `faces`: heights of the faces on which these stand.
    pub fn screws(&self, d: &SectionDims, faces: [f64; 2]) {
        let Some((ds, side)) = d.screw else { return };
        let (pen, line) = (self.pen, Stroke::new(1.2, self.pen.ink));
        let r_in = d.bore.as_ref().map_or(0.0, |b| 0.5 * b.size);
        for (i, hub) in d.hubs.iter().enumerate() {
            let Some((dia, length)) = hub.filter(|_| side == HubSide::Both || i == side as usize) else { continue };
            let middle = faces[i] + [-0.5, 0.5][i] * length;
            let hole = self.area([middle - 0.5 * ds, middle + 0.5 * ds], [r_in, 0.5 * dia]);
            pen.p.rect_filled(hole.expand2(vec2(0.0, 1.0)), 0.0, if pen.lit("s") { HILITE } else { pen.bg });
            pen.p.line_segment([hole.left_top(), hole.left_bottom()], line);
            pen.p.line_segment([hole.right_top(), hole.right_bottom()], line);
            pen.axis(pos2(self.x(middle), hole.top() - 10.0), pos2(self.x(middle), hole.bottom() + 3.0));
            pen.sym(pos2(self.x(middle), hole.top() - 11.0), Align2::CENTER_BOTTOM, "s");
        }
    }

    /// Vertical dimension of a diameter at `x` with lines from the edge at `from`.
    pub fn diameter(&self, sym: &str, r: f64, from: f32, x: f32) {
        let away = (x - from).signum();
        for y in [self.y(r), self.y(-r)] {
            self.pen.thin(pos2(from + 2.0 * away, y), pos2(x + 4.0 * away, y));
        }
        self.pen.dim(sym, pos2(x, self.y(r)), pos2(x, self.y(-r)));
        self.pen.sym(pos2(x + 4.0 * away, self.yc - 9.0), beside(away), sym);
    }

    /// Horizontal dimension above the drawing with lines down to the radius `r`.
    pub fn length(&self, sym: &str, z: [f64; 2], r: f64, y: f32) {
        for z in z {
            self.pen.thin(pos2(self.x(z), self.y(r) - 2.0), pos2(self.x(z), y - 4.0));
        }
        self.pen.dim(sym, pos2(self.x(z[0]), y), pos2(self.x(z[1]), y));
        self.pen.sym(pos2(0.5 * (self.x(z[0]) + self.x(z[1])), y - 2.0), Align2::CENTER_BOTTOM, sym);
    }

    pub fn axis(&self) {
        self.pen.axis(pos2(self.x0 - 12.0, self.yc), pos2(self.x0 + self.along.len() + 12.0, self.yc));
    }
}

/// Alignment of a text to the left (`away` < 0) or to the right of a line.
pub(super) fn beside(away: f32) -> Align2 {
    if away > 0.0 { Align2::LEFT_CENTER } else { Align2::RIGHT_CENTER }
}

/// Both heights in ascending order.
pub(super) fn range(a: f64, b: f64) -> [f64; 2] {
    [a.min(b), a.max(b)]
}

pub(super) fn is_blind(bore: &Option<Bore>) -> bool {
    bore.as_ref().is_some_and(|b| b.depth > 0.0)
}

// ---------------------------------------------------------------------------
// gears

/// What the teeth of a gear look like in its section.
pub enum Teeth {
    /// Rectangles above and below the axis.
    Straight,
    /// The threads of a worm: heights, tip and root radii above and below the axis.
    Threads([Vec<(f64, f64, f64)>; 2]),
    /// The teeth of a throated worm wheel, on both sides alike.
    Throated(Vec<(f64, f64, f64)>),
    /// A bevel gear.
    Conical(Box<Bevel>),
}

/// What the section of a gear shows [mm].
pub struct SectionDims {
    pub ring: bool,
    pub teeth: Teeth,
    /// Tip, root and pitch radius.
    pub ra: f64,
    pub rf: f64,
    pub r: f64,
    pub b: f64,
    pub ring_outer: f64,
    /// (diameter, length) of the left and the right hub
    pub hubs: [Option<(f64, f64)>; 2],
    /// The same for the sections of both shafts, from the gear outwards.
    pub shafts: [Vec<(f64, f64)>; 2],
    pub bore: Option<Bore>,
    pub screw: Option<(f64, HubSide)>,
    pub chamfer: Chamfer,
    pub spokes: Option<SpokePlan>,
}

/// Hubs and shafts of a gear on its left face at 0 and its right face at `length`, and both ends.
pub(super) fn hubs_and_shafts(d: &SectionDims, length: f64) -> (Vec<Block>, [f64; 2]) {
    let mut ends = [0.0, length];
    let mut blocks: Vec<Block> = Vec::new();
    for (i, out) in [-1.0, 1.0].into_iter().enumerate() {
        if let Some((dia, length)) = d.hubs[i] {
            let end = ends[i] + out * length;
            blocks.push(Block { key: ["D1", "D2"][i].into(), label: None, r: 0.5 * dia, z: range(end, ends[i]) });
            ends[i] = end;
        }
        let shaft = shaft_blocks(["左", "右"][i], &d.shafts[i], ends[i], out);
        ends[i] += out * d.shafts[i].iter().map(|s| s.1).sum::<f64>();
        blocks.extend(shaft);
    }
    (blocks, ends)
}

/// Section through the axis with hubs, shafts, bore and set screw, labelled with symbols.
pub fn paint_section(pen: &Pen, rect: Rect, d: &SectionDims, color: [f32; 3]) {
    if let Teeth::Conical(b) = &d.teeth {
        paint_conical(pen, rect, d, b, color);
        return;
    }
    // the middle of a gear with spokes has a diameter of its own
    let beside = if d.spokes.is_some() { 24.0 } else { 0.0 };
    let right = beside + if d.hubs[1].is_some() { 66.0 } else { 44.0 };
    let bottom = if is_blind(&d.bore) { 32.0 } else { 4.0 };
    let content = Rect::from_min_max(rect.min + vec2(36.0, 37.0), rect.max - vec2(right, bottom));

    let (blocks, ends) = hubs_and_shafts(d, d.b);
    // a throated wheel is largest at its end faces
    let r_body = match &d.teeth {
        _ if d.ring => d.ring_outer,
        Teeth::Throated(teeth) => teeth.iter().map(|t| t.1).fold(d.ra, f64::max),
        _ => d.ra,
    };
    let r_max = blocks.iter().map(|b| b.r).fold(r_body, f64::max).max(1e-3);

    // ---- to scale, but thin gears are stretched along the axis to stay readable
    let mut across = vec![(0.0, 0.0), (d.ra.min(d.rf), EDGE), (d.ra.max(d.rf), 2.0 * EDGE), (r_body, EDGE)];
    across.extend(blocks.iter().map(|b| (b.r, EDGE)));
    across.extend(d.bore.iter().map(|b| (0.5 * b.size, EDGE)));
    let half = 0.5 * content.height();
    across.extend(d.spokes.iter().flat_map(|s| [(s.inner, EDGE), (s.outer, LABELLED)]));
    let across = Ruler::new(across, half, half as f64 / r_max);
    let scale = (half as f64 / r_max).max(0.36 * content.width() as f64 / (ends[1] - ends[0]).max(1e-3));
    // the least width is the distance from the edge before it, which can be that of a spoke
    let thin = d.spokes.is_some_and(|s| s.recessed.contains(&true));
    let mut along = vec![(0.0, 0.0), (d.b, if thin { EDGE } else { 40.0 })];
    for b in &blocks {
        // the least distance belongs to the right end of a block
        along.extend([(b.z[0], 0.0), (b.z[1], LABELLED)]);
    }
    if let Some(s) = d.spokes {
        along.extend([(s.z[0], EDGE), (s.z[1], LABELLED), (d.b, EDGE)]);
    }
    let along = Ruler::new(along, content.width(), scale);
    let t = Turned { pen, x0: content.center().x - 0.5 * along.len(), yc: content.center().y, along, across, color };
    let (x, y) = (|z: f64| t.x(z), |r: f64| t.y(r));

    let line = Stroke::new(1.2, pen.ink);
    let p = pen.p;
    t.blocks(&blocks);
    if d.ring {
        for sgn in [1.0, -1.0] {
            t.cut(t.area([0.0, d.b], [sgn * d.rf, sgn * d.ring_outer]), false);
        }
    } else {
        // the roots of a throated wheel are higher at its end faces; its teeth cover what is too much
        let root = if let Teeth::Throated(teeth) = &d.teeth { teeth.iter().map(|t| t.2).fold(d.rf, f64::max) } else { d.rf };
        t.cut(t.area([0.0, d.b], [root, -root]), false);
    }
    // as usual spokes are drawn above and below the axis, whatever their number is, and not hatched
    if let Some(s) = &d.spokes {
        for sgn in [1.0, -1.0] {
            let r = [sgn * s.inner, sgn * s.outer];
            for (z, fill) in [([0.0, d.b], pen.bg), (s.z, mix(color, WHITE, 0.8))] {
                p.rect(t.area(z, r), 0.0, fill, line, egui::StrokeKind::Middle);
            }
        }
    }
    // small chamfers are drawn larger to be visible
    let bevel_line = if pen.lit("C") { Stroke::new(3.0, HILITE_INK) } else { line };
    let (left, right) = (x(0.0), x(d.b));
    let tooth_height = (y(d.ra) - y(d.rf)).abs();
    let bevel = d.chamfer.sizes().map(|c| {
        let size = (c / (d.ra - d.rf).abs().max(1e-9)) as f32 * tooth_height;
        if c <= 0.0 {
            0.0
        } else if let Teeth::Straight = d.teeth {
            size.max(5.0).min((0.6 * tooth_height).min(0.4 * (right - left)))
        } else {
            size
        }
    });
    let shapes = match &d.teeth {
        Teeth::Straight | Teeth::Conical(_) => None,
        Teeth::Threads([above, below]) => Some([above, below]),
        Teeth::Throated(teeth) => Some([teeth, teeth]),
    };
    for (i, sgn) in [1.0, -1.0].into_iter().enumerate() {
        let (tip, root) = (y(sgn * d.ra), y(sgn * d.rf));
        // from the tips to the roots
        let down = (root - tip).signum();
        if let Some(shapes) = &shapes {
            let lines: Vec<[Pos2; 2]> = shapes[i].iter().map(|&(z, tip, root)| [tip, root].map(|r| pos2(x(z), y(sgn * r)))).collect();
            paint_strip(p, lines.iter().copied(), mix(color, WHITE, 0.25));
            let border = lines.iter().map(|l| l[0]).chain(lines.iter().rev().map(|l| l[1])).collect();
            p.add(Shape::closed_line(border, line));
            for (end, side, c) in [(left, 1.0, bevel[0]), (right, -1.0, bevel[1])] {
                if c > 0.0 && pen.lit("C") {
                    let outer = y(sgn * r_body);
                    p.line_segment([pos2(end, outer + down * c), pos2(end + side * c, outer)], bevel_line);
                }
            }
            pen.axis(pos2(left - 6.0, y(sgn * d.r)), pos2(right + 6.0, y(sgn * d.r)));
            continue;
        }
        let mut tooth = vec![pos2(left, root), pos2(left, tip + down * bevel[0])];
        tooth.extend((bevel[0] > 0.0).then(|| pos2(left + bevel[0], tip)));
        tooth.extend((bevel[1] > 0.0).then(|| pos2(right - bevel[1], tip)));
        tooth.extend([pos2(right, tip + down * bevel[1]), pos2(right, root)]);
        p.add(Shape::convex_polygon(tooth, mix(color, WHITE, 0.25), line));
        for (at, side, c) in [(left, 1.0, bevel[0]), (right, -1.0, bevel[1])] {
            // a chamfer along the whole outline also cuts the edge between two teeth
            let edges: &[f32] = if d.chamfer.edges == ChamferEdges::Profile { &[tip, root] } else { &[tip] };
            for &edge in edges.iter().filter(|_| c > 0.0) {
                p.line_segment([pos2(at, edge + down * c), pos2(at + side * c, edge)], bevel_line);
            }
        }
        pen.axis(pos2(left - 6.0, y(sgn * d.r)), pos2(right + 6.0, y(sgn * d.r)));
    }
    if let Some(bore) = d.bore.as_ref().filter(|_| !d.ring) {
        t.bore(bore, ends, 0.5 * d.b);
    }
    if let Some(i) = bevel.iter().position(|c| *c > 0.0) {
        let (at, align) = if i == 0 { (left - 5.0, Align2::RIGHT_CENTER) } else { (right + 5.0, Align2::LEFT_CENTER) };
        pen.sym(pos2(at, y(if d.ring { d.ra } else { r_body }) + if d.ring { 3.0 } else { -7.0 }), align, "C");
    }
    t.screws(d, [0.0, d.b]);
    t.axis();

    // ---- dimensions
    let top = y(r_max) - 14.0;
    t.length(if let Teeth::Threads(_) = d.teeth { "L" } else { "b" }, [0.0, d.b], r_body, top);
    for (i, hub) in d.hubs.iter().enumerate() {
        let Some((dia, length)) = *hub else { continue };
        let (inner, away) = ([0.0, d.b][i], [-1.0, 1.0][i]);
        let outer = inner + away * length;
        t.length(["L1", "L2"][i], range(inner, outer), 0.5 * dia, top);
        t.diameter(["D1", "D2"][i], 0.5 * dia, x(outer), x(ends[i]) + 14.0 * away as f32);
    }
    let outside = x(ends[1]) + if d.hubs[1].is_some() { 44.0 } else { 24.0 };
    if let Some(s) = &d.spokes {
        t.diameter("Dn", s.inner, x(d.b), outside);
        let yt = y(-0.5 * (s.inner + s.outer)) + 5.0;
        pen.dim("Ta", pos2(x(s.z[0]), yt), pos2(x(s.z[1]), yt));
        pen.sym(pos2(0.5 * (x(s.z[0]) + x(s.z[1])), yt - 2.0), Align2::CENTER_BOTTOM, "Ta");
        // from the middle of the gear to that of the upper spoke
        if s.offset(d.b).abs() > 1e-6 {
            let [middle, own] = [0.5 * (x(0.0) + x(d.b)), 0.5 * (x(s.z[0]) + x(s.z[1]))];
            let (top, bottom, level) = (y(s.outer), y(s.inner), y(0.5 * (s.inner + s.outer)));
            for at in [middle, own] {
                pen.axis(pos2(at, top), pos2(at, bottom));
            }
            pen.dim("Oa", pos2(middle, level), pos2(own, level));
            pen.sym(pos2(0.5 * (middle + own), level - 2.0), Align2::CENTER_BOTTOM, "Oa");
        }
        let (from, to, at) = (y(-s.outer), y(-d.rf), x(0.0) - 9.0);
        for y in [from, to] {
            pen.thin(pos2(x(0.0) - 2.0, y), pos2(at - 4.0, y));
        }
        pen.dim("E", pos2(at, from), pos2(at, to));
        pen.sym(pos2(at - 5.0, 0.5 * (from + to)), Align2::RIGHT_CENTER, "E");
    }
    let outside = outside + beside;
    let outer = match d.teeth {
        _ if d.ring => "Do",
        Teeth::Throated(_) => "De",
        _ => "da",
    };
    t.diameter(outer, r_body, x(d.b), outside);
    if let Teeth::Throated(_) = d.teeth {
        pen.sym(pos2(x(0.5 * d.b), y(d.ra) - 1.0), Align2::CENTER_BOTTOM, "da");
    }
    pen.sym(pos2(x(d.b) + 8.0, y(d.r)), Align2::LEFT_CENTER, "d");
    if d.ring {
        let xi = x(0.5 * d.b);
        pen.dim("da", pos2(xi, y(d.ra)), pos2(xi, y(-d.ra)));
        pen.sym(pos2(xi + 5.0, t.yc - (0.5 * t.across.px(d.ra)).max(7.0)), Align2::LEFT_CENTER, "da");
    }
}

/// Section of a bevel gear. Its back is on the left, the apex of its cones on the right.
fn paint_conical(pen: &Pen, rect: Rect, d: &SectionDims, b: &Bevel, color: [f32; 3]) {
    let (sin, cos) = (b.pitch.sin() as f32, b.pitch.cos() as f32);
    let blind = if is_blind(&d.bore) { 28.0 } else { 0.0 };
    let [left, right] = [0, 1].map(|i| if d.hubs[i].is_some() { 32.0 } else { 0.0 });
    // the lines for the cone distance lie outside of the upper teeth
    let top = vec2(66.0 + left, 20.0 + 34.0 * cos);
    let content = Rect::from_min_max(rect.min + top, rect.max - vec2(16.0 + right.max(40.0 * sin), 46.0 + blind));
    let (blocks, ends) = hubs_and_shafts(d, b.length);
    // (height, radius) at a height above the pitch cone
    let point = |height: f64, size: f64| {
        let (r, z) = b.at(height, size);
        (z, r)
    };
    let [heel, toe, toe_root, heel_root] = [(b.tip, 1.0), (b.tip, b.toe), (b.root, b.toe), (b.root, 1.0)].map(|(h, size)| point(h, size));

    // ---- the same scale in both directions, so that the angles are right
    let r_max = blocks.iter().map(|b| b.r).fold(heel.1, f64::max);
    let front = ends[1].max(toe.0);
    // with an apex far away the gear would become too small
    let whole = b.apex - ends[0] < 4.5 * (front - ends[0]);
    let end = if whole { front.max(b.apex) } else { front + 0.3 * (front - ends[0]) };
    let mut across = vec![(0.0, 0.0), (r_max, 0.0)];
    across.extend(blocks.iter().map(|b| (b.r, EDGE)));
    across.extend(d.bore.iter().map(|b| (0.5 * b.size, EDGE)));
    let mut along = vec![(0.0, 0.0), (b.length, 0.0), (end, 0.0)];
    for b in &blocks {
        along.extend([(b.z[0], 0.0), (b.z[1], LABELLED)]);
    }
    let half = 0.5 * content.height();
    let along = Ruler::new(along, content.width(), Ruler::new(across.clone(), half, half as f64 / r_max).scale);
    let across = Ruler::new(across, half, along.scale);
    let t = Turned { pen, x0: content.center().x - 0.5 * along.len(), yc: content.center().y, along, across, color };
    let at = |(z, r): (f64, f64)| pos2(t.x(z), t.y(r));
    let (p, line) = (pen.p, Stroke::new(1.2, pen.ink));

    // ---- the gear
    t.blocks(&blocks);
    let upper = [(0.0, b.flat[0]), heel_root, toe_root, (b.length, b.flat[1])];
    let body: Vec<Pos2> = upper.iter().copied().chain(upper.iter().rev().map(|&(z, r)| (z, -r))).map(at).collect();
    fill_polygon(p, &body, mix(color, WHITE, 0.55));
    hatch_polygon(p, &body, pen.ink);
    p.add(Shape::closed_line(body, line));
    let tooth = |side: f64| [heel_root, heel, toe, toe_root].map(|(z, r)| at((z, side * r))).to_vec();
    for side in [1.0, -1.0] {
        p.add(Shape::convex_polygon(tooth(side), mix(color, WHITE, 0.25), line));
    }
    if let Some(bore) = &d.bore {
        // away from the angle at the apex
        t.bore(bore, ends, if ends[0] < 0.0 { 0.5 * ends[0] } else { 0.4 * b.length });
    }
    t.screws(d, [0.0, b.length]);

    // ---- axis and pitch cone
    let apex = at((b.apex, 0.0));
    let right = if whole { apex.x + 14.0 } else { t.x(end) };
    pen.axis(pos2(t.x0 - 12.0, t.yc), pos2(right.max(t.x(ends[1]) + 12.0), t.yc));
    let pitch = |size: f64, side: f64| {
        let (z, r) = point(0.0, size);
        at((z, side * r))
    };
    // where the picture ends, compared to the heel
    let last = if whole { 0.0 } else { (b.apex - end) / (b.apex - point(0.0, 1.0).0) };
    for side in [1.0, -1.0] {
        let (from, heel) = (pitch(last, side), pitch(1.0, side));
        pen.axis(from, heel + (heel - from).normalized() * 10.0);
    }
    if whole {
        p.circle_filled(apex, 2.5, pen.ink);
        // between the apex and what is in front of it
        let free = (apex - pitch(b.toe, 1.0)).length().min(apex.x - t.x(ends[1].min(b.apex)));
        let r = (0.6 * free).clamp(18.0, 80.0);
        let turn = std::f32::consts::PI;
        pen.angle("δ", apex, r, [turn, turn + b.pitch as f32]);
        pen.sym(apex + Vec2::angled(turn + 0.5 * b.pitch as f32) * (r + 9.0), Align2::CENTER_CENTER, "δ");
    }

    // ---- lengths along the cone, square to which its ends are
    let (h, tip) = (pitch(1.0, 1.0), at(heel));
    let (out, height) = ((tip - h).normalized(), (tip - h).length());
    for (sym, size, off) in [("b", b.toe, 12.0), ("Re", 0.0, 29.0)] {
        if sym == "Re" && !whole {
            continue;
        }
        let end = pitch(size, 1.0);
        for (from, start) in [(h, height + 2.0), (end, size as f32 * height + 3.0)] {
            pen.thin(from + out * start, from + out * (height + off + 4.0));
        }
        let [a, b] = [h, end].map(|p| p + out * (height + off));
        pen.dim(sym, a, b);
        // beside the lines from the apex and the toe
        let middle = if sym == "b" { a.lerp(b, 0.5) } else { a.lerp(b, 0.62) };
        pen.sym(middle + out * 9.0, Align2::CENTER_CENTER, sym);
    }

    // ---- lengths along the axis
    let below = t.y(-r_max) + 14.0 + blind;
    let (back, rf) = (t.x(0.0), heel_root.1);
    pen.thin(pos2(back, t.y(-b.flat[0]) + 2.0), pos2(back, below + if whole { 22.0 } else { 4.0 }));
    pen.thin(pos2(t.x(b.back), t.y(-rf) + 2.0), pos2(t.x(b.back), below + 4.0));
    let edges = [back, t.x(b.back)];
    if edges[1] - edges[0] > 18.0 {
        pen.dim("T", pos2(edges[0], below), pos2(edges[1], below));
    } else {
        pen.dim_outside("T", edges, below);
    }
    pen.sym(pos2(edges[0] - 17.0, below), Align2::RIGHT_CENTER, "T");
    if whole {
        let below = below + 18.0;
        pen.thin(apex + vec2(0.0, 5.0), pos2(apex.x, below + 4.0));
        pen.dim("A", pos2(back, below), pos2(apex.x, below));
        pen.sym(pos2(0.5 * (back + apex.x), below + 1.0), Align2::CENTER_TOP, "A");
    }
    let mut left = t.x(ends[0]);
    if let Some((dia, length)) = d.hubs[0] {
        t.length("L1", [-length, 0.0], 0.5 * dia, t.y(r_max) - 14.0);
        t.diameter("D1", 0.5 * dia, t.x(-length), left - 14.0);
        left -= 32.0;
    }
    let (z, r) = point(0.0, 1.0);
    t.diameter("d", r, t.x(z), left - 14.0);
    t.diameter("da", heel.1, t.x(heel.0), left - 40.0);
    if let Some((dia, length)) = d.hubs[1] {
        let z = [b.length, b.length + length];
        for z in z {
            pen.thin(pos2(t.x(z), t.y(-0.5 * dia) + 2.0), pos2(t.x(z), below + 4.0));
        }
        pen.dim("L2", pos2(t.x(z[0]), below), pos2(t.x(z[1]), below));
        pen.sym(pos2(0.5 * (t.x(z[0]) + t.x(z[1])), below + 1.0), Align2::CENTER_TOP, "L2");
        t.diameter("D2", 0.5 * dia, t.x(z[1]), t.x(end.max(ends[1])) + 16.0);
    }
}

// ---------------------------------------------------------------------------
// planet carriers

/// What the drawings of a carrier show [mm]. Heights are measured from the side of the plate that
/// faces the planets.
pub struct CarrierDims {
    pub side: Side,
    pub radius: f64,
    pub thickness: f64,
    pub gap: f64,
    pub seat: Seat,
    pub seat_radius: f64,
    pub pin_length: f64,
    /// From the axis to the pins.
    pub distance: f64,
    /// Angles of the planets [rad].
    pub angles: Vec<f64>,
    pub shaft: Vec<(f64, f64)>,
    pub bore: Option<Bore>,
    /// Cylinders of a planet: radius and heights.
    pub planet: Vec<(f64, [f64; 2])>,
}

/// Section through the axis and a planet, which is only indicated.
pub fn paint_carrier_section(pen: &Pen, rect: Rect, d: &CarrierDims, color: [f32; 3]) {
    let bottom = if is_blind(&d.bore) { 32.0 } else { 6.0 };
    let content = Rect::from_min_max(rect.min + vec2(50.0, 40.0), rect.max - vec2(50.0, bottom));
    // the shaft points out of the set, the pins into it
    let out = d.side.sign();
    let outer = out * d.thickness;
    let plate = range(0.0, outer);
    let blocks = shaft_blocks("架", &d.shaft, outer, out);
    let end = outer + out * d.shaft.iter().map(|s| s.1).sum::<f64>();
    let pin = range(0.0, -out * d.pin_length);

    // ---- scale
    let r_max = blocks.iter().map(|b| b.r).fold(d.radius, f64::max).max(1e-3);
    let mut across = vec![(0.0, 0.0), (d.distance - d.seat_radius, EDGE), (d.distance + d.seat_radius, 9.0), (d.radius, EDGE)];
    across.extend(blocks.iter().map(|b| (b.r, EDGE)));
    across.extend(d.bore.iter().map(|b| (0.5 * b.size, EDGE)));
    let half = 0.5 * content.height();
    let across = Ruler::new(across, half, half as f64 / r_max);
    let all = d.planet.iter().map(|p| p.1).chain([pin, range(0.0, end)]);
    let whole = all.fold([0.0f64; 2], |a, z| [a[0].min(z[0]), a[1].max(z[1])]);
    let scale = (half as f64 / r_max).max(0.45 * content.width() as f64 / (whole[1] - whole[0]).max(1e-3));
    let mut along = vec![(plate[0], 9.0), (plate[1], LABELLED), (pin[0], 0.0), (pin[1], 9.0)];
    for z in d.planet.iter().map(|p| p.1).chain(blocks.iter().map(|b| b.z)) {
        along.extend([(z[0], if out > 0.0 { 0.0 } else { 9.0 }), (z[1], LABELLED)]);
    }
    let along = Ruler::new(along, content.width(), scale);
    let t = Turned { pen, x0: content.center().x - 0.5 * along.len(), yc: content.center().y, along, across, color };
    let (x, y) = (|z: f64| t.x(z), |r: f64| t.y(r));
    let (p, line) = (pen.p, Stroke::new(1.2, pen.ink));

    // ---- a planet above, and one below if there is one opposite
    let halves: &[f64] = if d.angles.len() % 2 == 0 { &[1.0, -1.0] } else { &[1.0] };
    let faint = pen.ink.gamma_multiply(0.45);
    for sgn in halves {
        for (r, z) in &d.planet {
            // what reaches beyond the plate is cut off
            let q = t.area(*z, [sgn * (d.distance + r).min(1.06 * r_max), sgn * (d.distance - r).max(0.0)]);
            let q = if d.distance + r > r_max { Rect::from_two_pos(pos2(q.left(), y(sgn * r_max) - *sgn as f32 * 9.0), pos2(q.right(), if *sgn > 0.0 { q.bottom() } else { q.top() })) } else { q };
            p.rect_filled(q, 0.0, pen.ink.gamma_multiply(0.05));
            let mut edges = vec![[q.left_top(), q.left_bottom()], [q.right_top(), q.right_bottom()]];
            let (near, far) = ([q.left_bottom(), q.right_bottom()], [q.left_top(), q.right_top()]);
            let (near, far) = if *sgn > 0.0 { (near, far) } else { (far, near) };
            edges.extend((d.distance - r > 0.0).then_some(near));
            edges.extend((d.distance + r <= r_max).then_some(far));
            for e in edges {
                p.extend(Shape::dashed_line(&e, Stroke::new(0.8, faint), 4.0, 3.0));
            }
        }
    }
    t.blocks(&blocks);
    t.cut(t.area(plate, [d.radius, -d.radius]), false);
    for sgn in halves {
        let edges = [sgn * (d.distance - d.seat_radius), sgn * (d.distance + d.seat_radius)];
        if d.seat == Seat::Pin {
            t.cut(t.area(pin, edges), pen.lit("dp") || pen.lit("Lp"));
        } else {
            let hole = t.area(plate, edges);
            p.rect_filled(hole.expand2(vec2(1.0, 0.0)), 0.0, if pen.lit("dp") { HILITE } else { pen.bg });
            p.line_segment([hole.left_top(), hole.right_top()], line);
            p.line_segment([hole.left_bottom(), hole.right_bottom()], line);
        }
        let (a, b) = (if out > 0.0 { whole[0] } else { plate[0] }, if out > 0.0 { plate[1] } else { whole[1] });
        pen.axis(pos2(x(a) - 6.0, y(sgn * d.distance)), pos2(x(b) + 6.0, y(sgn * d.distance)));
    }
    if let Some(bore) = &d.bore {
        t.bore(bore, range(0.0, end), 0.5 * outer);
    }
    t.axis();

    // ---- dimensions
    let top = y(r_max) - 14.0;
    t.length("t", plate, d.radius, top);
    if d.seat == Seat::Pin {
        t.length("Lp", pin, d.distance + d.seat_radius, top);
    }
    if d.gap > 0.0 && !d.planet.is_empty() {
        // the arrows point at the gap from outside
        let at = y(d.distance - d.planet[0].0.min(0.5 * d.distance)) + 6.0;
        let gap = range(0.0, -out * d.gap).map(|z| x(z));
        for edge in gap {
            pen.thin(pos2(edge, at - 5.0), pos2(edge, at + 5.0));
        }
        pen.dim_outside("g", gap, at);
        let away = -out as f32;
        pen.sym(pos2(if out > 0.0 { gap[0] } else { gap[1] } + 17.0 * away, at), beside(away), "g");
    }
    // on the side of the planets: the pins and their distance from the axis
    let away = -out as f32;
    let planets = x(if out > 0.0 { whole[0] } else { whole[1] });
    // holes get their diameter beyond the plate
    let (at, side) = if d.seat == Seat::Pin { (planets + 12.0 * away, away) } else { (x(outer) - 12.0 * away, -away) };
    let seat = [y(d.distance + d.seat_radius), y(d.distance - d.seat_radius)];
    pen.dim("dp", pos2(at, seat[0]), pos2(at, seat[1]));
    pen.sym(pos2(at + 4.0 * side, 0.5 * (seat[0] + seat[1]) - 7.0), beside(side), "dp");
    let at = planets + 30.0 * away;
    pen.thin(pos2(planets + 4.0 * away, y(d.distance)), pos2(at + 4.0 * away, y(d.distance)));
    pen.dim("a", pos2(at, y(d.distance)), pos2(at, t.yc));
    pen.sym(pos2(at + 4.0 * away, 0.5 * (y(d.distance) + t.yc) + 5.0), beside(away), "a");
    let shaft_end = x(if out > 0.0 { whole[1] } else { whole[0] });
    t.diameter("Dc", d.radius, x(outer), shaft_end - 26.0 * away);
}

/// The carrier seen from the left like the end view of a gear.
pub fn paint_carrier_end(pen: &Pen, rect: Rect, d: &CarrierDims, color: [f32; 3]) {
    let steps = d.shaft.iter().map(|s| 0.5 * s.0);
    let r_max = steps.clone().fold(d.radius, f64::max).max(1e-3);
    let s = rect.width().min(rect.height()) as f64 / 2.0 / r_max;
    let (c, p, line) = (rect.center(), pen.p, Stroke::new(1.0, pen.ink));
    let circle = |c: Pos2, r: f32| -> Vec<Pos2> {
        (0..=96).map(|i| c + Vec2::angled(std::f32::consts::TAU * i as f32 / 96.0) * r).collect()
    };
    let dashed = |points: &[Pos2]| p.extend(Shape::dashed_line(points, line, 5.0, 3.0));
    p.circle(c, (d.radius * s) as f32, mix(color, WHITE, 0.35), line);
    // the shaft lies in front of the plate or behind it
    let near = d.side == Side::Left;
    let mut covered = 0.0;
    for r in steps.rev() {
        let points = circle(c, (r * s) as f32);
        if near && r > covered {
            p.add(Shape::line(points, line));
        } else {
            dashed(&points);
        }
        covered = r.max(covered);
    }
    p.add(Shape::line(circle(c, (d.distance * s) as f32), Stroke::new(0.5, pen.ink.gamma_multiply(0.6))));
    for a in &d.angles {
        // +X points up
        let at = c + vec2(a.sin() as f32, -a.cos() as f32) * (d.distance * s) as f32;
        let r = (d.seat_radius * s) as f32;
        if d.seat == Seat::Pin && near {
            dashed(&circle(at, r));
            continue;
        }
        let fill = if d.seat == Seat::Pin { mix(color, WHITE, 0.05) } else { pen.bg };
        p.circle(at, r, if pen.lit("dp") { HILITE } else { fill }, line);
    }
    if let Some(bore) = &d.bore {
        let pts = bore_pts(bore.shape, bore.size as f32).into_iter().map(|q| c + vec2(q[1], -q[0]) * s as f32);
        let pts: Vec<Pos2> = pts.collect();
        if bore.depth > 0.0 && bore.side == Side::Right {
            dashed(&pts.iter().chain(pts.first()).copied().collect::<Vec<_>>());
        } else {
            p.add(Shape::convex_polygon(pts, if bore.depth > 0.0 { mix(color, WHITE, 0.7) } else { pen.bg }, line));
        }
    }
    p.line_segment([c - vec2(5.0, 0.0), c + vec2(5.0, 0.0)], Stroke::new(0.6, pen.ink));
    p.line_segment([c - vec2(0.0, 5.0), c + vec2(0.0, 5.0)], Stroke::new(0.6, pen.ink));
}

// ---------------------------------------------------------------------------
// racks

/// What the drawings of a rack show [mm]; heights above the pitch line.
pub struct RackDims {
    pub ra: f64,
    pub rf: f64,
    pub b: f64,
    pub bar: Bar,
    pub chamfer: Chamfer,
}

impl RackDims {
    /// Total height.
    pub fn height(&self) -> f64 {
        self.ra - self.bar.back
    }
}

/// Cross-section of a rack: teeth on top, left side on the left.
pub fn paint_rack_section(pen: &Pen, rect: Rect, d: &RackDims, color: [f32; 3]) {
    let content = Rect::from_min_max(rect.min + vec2(64.0, 26.0), rect.max - vec2(64.0, 30.0));
    let out = d.bar.sides.map(|s| s.map_or(0.0, |s| s.out));
    let back = d.bar.back;
    let step_top = |i: usize| d.bar.sides[i].map_or(back, |s| back + s.height);
    let (z0, z1) = (-out[0].max(0.0), d.b + out[1].max(0.0));
    let scale = (content.width() as f64 / (z1 - z0).max(1e-3)).min(content.height() as f64 / d.height().max(1e-3));
    let mut along = vec![(0.0, 0.0), (d.b, 40.0)];
    for (face, edge) in [(0.0, -out[0]), (d.b, d.b + out[1])] {
        along.extend([(face.min(edge), 0.0), (face.max(edge), LABELLED)]);
    }
    let along = Ruler::new(along, content.width(), scale);
    let levels = vec![(back, 0.0), (step_top(0), LABELLED), (step_top(1), LABELLED), (d.rf, EDGE), (d.ra, 12.0)];
    let across = Ruler::new(levels, content.height(), scale);
    let c = content.center();
    let x = |z: f64| c.x + along.px(z) - 0.5 * along.len();
    let y = |v: f64| c.y - across.px(v) + 0.5 * across.len();
    let line = Stroke::new(1.2, pen.ink);
    let p = pen.p;

    // the body in strips between the heights of both steps
    let mut levels = [back, step_top(0).min(d.rf), step_top(1).min(d.rf), d.rf];
    levels.sort_by(f64::total_cmp);
    let whole = Rect::from_two_pos(pos2(x(z0), y(d.rf)), pos2(x(z1), y(back)));
    for l in levels.windows(2) {
        let [left, right] = [0, 1].map(|i| if l[1] <= step_top(i) { out[i] } else { 0.0 });
        let strip = Rect::from_two_pos(pos2(x(-left), y(l[0])), pos2(x(d.b + right), y(l[1])));
        p.rect_filled(strip, 0.0, mix(color, WHITE, 0.55));
        hatch(&p.with_clip_rect(strip.intersect(p.clip_rect())), whole, pen.ink);
    }
    let corners = d.bar.section(d.b).into_iter().map(|(z, v)| pos2(x(z), y(v)));
    let outline = [pos2(x(0.0), y(d.rf))].into_iter().chain(corners).chain([pos2(x(d.b), y(d.rf))]);
    p.add(Shape::closed_line(outline.collect(), line));

    // one tooth; small chamfers are drawn larger to be visible
    let (left, right, tip, root) = (x(0.0), x(d.b), y(d.ra), y(d.rf));
    let bevel = d.chamfer.sizes().map(|c| {
        let size = (c / (d.ra - d.rf).max(1e-9)) as f32 * (root - tip);
        if c > 0.0 { size.max(5.0).min((0.6 * (root - tip)).min(0.4 * (right - left))) } else { 0.0 }
    });
    let mut tooth = vec![pos2(left, root), pos2(left, tip + bevel[0])];
    tooth.extend((bevel[0] > 0.0).then(|| pos2(left + bevel[0], tip)));
    tooth.extend((bevel[1] > 0.0).then(|| pos2(right - bevel[1], tip)));
    tooth.extend([pos2(right, tip + bevel[1]), pos2(right, root)]);
    p.add(Shape::convex_polygon(tooth, mix(color, WHITE, 0.25), line));
    let bevel_line = if pen.lit("C") { Stroke::new(3.0, HILITE_INK) } else { line };
    let edges: &[f32] = if d.chamfer.edges == ChamferEdges::Profile { &[tip, root] } else { &[tip] };
    for (at, side, c) in [(left, 1.0, bevel[0]), (right, -1.0, bevel[1])] {
        for &edge in edges.iter().filter(|_| c > 0.0) {
            p.line_segment([pos2(at, edge + c), pos2(at + side * c, edge)], bevel_line);
        }
    }
    if let Some(i) = bevel.iter().position(|c| *c > 0.0) {
        let (at, align) = if i == 0 { (left - 5.0, Align2::RIGHT_CENTER) } else { (right + 5.0, Align2::LEFT_CENTER) };
        pen.sym(pos2(at, tip - 7.0), align, "C");
    }

    // thickness above
    let top = tip - 12.0;
    for at in [left, right] {
        pen.thin(pos2(at, tip - 2.0), pos2(at, top - 4.0));
    }
    pen.dim("b", pos2(left, top), pos2(right, top));
    pen.sym(pos2(0.5 * (left + right), top - 2.0), Align2::CENTER_BOTTOM, "b");
    // sizes of the steps, each on its side; the heights of the whole bar further outwards
    let bottom = y(back);
    let mut outside = [x(z0), x(z1)];
    for (i, [height, width]) in [["H1", "W1"], ["H2", "W2"]].into_iter().enumerate() {
        let Some(step) = d.bar.sides[i] else { continue };
        let (away, face, edge) = if i == 0 { (-1.0, left, x(-step.out)) } else { (1.0, right, x(d.b + step.out)) };
        let (at, level) = (outside[i] + away * 14.0, y(step_top(i)));
        for v in [level, bottom] {
            pen.thin(pos2(edge, v), pos2(at + away * 4.0, v));
        }
        pen.dim(height, pos2(at, level), pos2(at, bottom));
        pen.sym(pos2(at + away * 3.0, 0.5 * (level + bottom)), beside(away), height);
        outside[i] = at + away * 22.0;
        let below = bottom + 12.0;
        for v in [face, edge] {
            pen.thin(pos2(v, bottom + 2.0), pos2(v, below + 4.0));
        }
        pen.dim(width, pos2(face, below), pos2(edge, below));
        pen.sym(pos2(0.5 * (face + edge), below + 2.0), Align2::CENTER_TOP, width);
    }
    let at = [outside[0] - 14.0, outside[1] + 14.0];
    for (sym, i, level) in [("H", 0, tip), ("H0", 1, y(0.0))] {
        let (away, face) = if i == 0 { (-1.0, left) } else { (1.0, right) };
        for (v, from) in [(level, face), (bottom, outside[i])] {
            pen.thin(pos2(from, v), pos2(at[i] + away * 4.0, v));
        }
        pen.dim(sym, pos2(at[i], level), pos2(at[i], bottom));
        pen.sym(pos2(at[i] + away * 3.0, 0.5 * (level + bottom)), beside(away), sym);
    }
    pen.axis(pos2(left - 6.0, y(0.0)), pos2(right + 6.0, y(0.0)));
}

/// A rack seen from the left side like the end view of a gear. Long ones are broken in the middle.
pub fn paint_rack_side(pen: &Pen, rect: Rect, g: &GearGeom, bar: &Bar, color: [f32; 3]) {
    let c = g.chamfer.sizes()[0];
    let whole = g.chamfer.edges == ChamferEdges::Profile;
    let (Ok(outline), Ok(parallel)) = (RackOutline::new(g, 0.0), RackOutline::new(g, if whole { c } else { 0.0 })) else { return };
    let art = Rect::from_min_max(rect.min + vec2(10.0, 24.0), rect.max - vec2(10.0, 26.0));
    let (length, pitch, [start, end]) = (bar.length, outline.pitch, bar.ends());
    // the teeth have to stay visible; a high bar below them is shortened
    let teeth_height = g.ra - g.rf;
    let s = (art.width() as f64 / length).max(15.0 / pitch).min(0.6 * art.height() as f64 / teeth_height);
    let body = g.rf - bar.back;
    let below_teeth = (body * s).min(art.height() as f64 - teeth_height * s);
    let y = |v: f64| {
        let up = if v >= g.rf { below_teeth + (v - g.rf) * s } else { (v - bar.back) / body * below_teeth };
        art.bottom() - up as f32
    };
    let gap = 10.0;
    let width = ((length * s) as f32).min(art.width());
    let broken = length * s > art.width() as f64 + 0.5;
    let left = art.center().x - 0.5 * width;
    let middle = space_middle(g, 0.0);
    let line = Stroke::new(1.0, pen.ink);
    let bevel = if pen.lit("C") { Stroke::new(2.0, HILITE_INK) } else { Stroke::new(0.7, pen.ink) };
    // from the left the bar begins with its end at +X
    let piece = |from: f32, to: f32, more: [bool; 2]| {
        let to_x = |at: f32| if at - left <= 0.5 * width { end - (at - left) as f64 / s } else { start + (left + width - at) as f64 / s };
        let (x0, x1) = (to_x(to), to_x(from));
        let at = |p: V3| pos2(from + ((x1 - p.x) * s) as f32, y(p.y));
        let teeth = |o: &RackOutline| -> Vec<Pos2> {
            o.line(x0 - middle, x1 - middle, 0.02 * g.mn).into_iter().rev().map(|p| at(p + v2(middle, 0.0))).collect()
        };
        paint_bar(pen.p, &teeth(&outline), [pos2(from, art.bottom()), pos2(to, art.bottom())], more, mix(color, WHITE, 0.35), line);
        if c > 0.0 && whole {
            pen.p.add(Shape::line(teeth(&parallel), bevel));
        } else if c > 0.0 {
            let half = outline.half_tooth(g.ra - c);
            let first = ((x0 - middle) / outline.pitch).floor() as i64;
            for k in first..=((x1 - middle) / outline.pitch).ceil() as i64 {
                let tooth = middle + (k as f64 + 0.5) * outline.pitch;
                let (a, b) = ((tooth - half).max(x0), (tooth + half).min(x1));
                if a < b {
                    pen.p.line_segment([a, b].map(|x| at(v2(x, g.ra - c))), bevel);
                }
            }
        }
    };
    if broken {
        piece(left, left + 0.5 * (width - gap), [false, true]);
        piece(left + 0.5 * (width + gap), left + width, [true, false]);
    } else {
        piece(left, left + width, [false, false]);
    }

    let below = art.bottom() + 12.0;
    for x in [left, left + width] {
        pen.thin(pos2(x, art.bottom() + 2.0), pos2(x, below + 4.0));
    }
    pen.dim("L", pos2(left, below), pos2(left + width, below));
    pen.sym_as(pos2(art.center().x, below + 1.0), Align2::CENTER_TOP, "L", &format!("L = {length:.3} mm"));
    // pitch between the first two complete teeth
    let half = outline.half_tip();
    let first = ((end - middle - half) / outline.pitch - 0.5).floor();
    let teeth = [first, first - 1.0].map(|k| middle + (k + 0.5) * outline.pitch);
    if teeth[1] - half > start {
        let above = y(g.ra) - 9.0;
        let [a, b] = teeth.map(|x| left + ((end - x) * s) as f32);
        for x in [a, b] {
            pen.thin(pos2(x, y(g.ra) - 1.0), pos2(x, above - 4.0));
        }
        pen.dim("p", pos2(a, above), pos2(b, above));
        pen.sym_as(pos2(b + 7.0, above), Align2::LEFT_CENTER, "p", &format!("p = {pitch:.4} mm"));
    }
}

/// Cross-section of a bar with a shoulder, a recess or nothing at the lower part of one side.
pub fn paint_side_icon(painter: &Painter, c: Pos2, shape: SideShape, left: bool, ink: egui::Color32) {
    let out = match shape {
        SideShape::None => 0.0,
        SideShape::Shoulder => 5.0,
        SideShape::Recess => -4.5,
    };
    let away = if left { -1.0 } else { 1.0 };
    let pts = [(-6.0, -9.0), (6.0, -9.0), (6.0, 2.0), (6.0 + out, 2.0), (6.0 + out, 9.0), (-6.0, 9.0)];
    painter.add(Shape::closed_line(pts.map(|(x, y)| c + vec2(away * x, y)).into(), Stroke::new(1.6, ink)));
    painter.line_segment([c + vec2(-6.0, -4.0), c + vec2(6.0, -4.0)], Stroke::new(1.0, ink));
}

/// A plate with a pin or a hole.
pub fn paint_seat_icon(painter: &Painter, c: Pos2, seat: Seat, ink: egui::Color32) {
    let line = Stroke::new(1.6, ink);
    let bar = |x: f32, y0: f32, y1: f32| {
        painter.rect_stroke(Rect::from_min_max(c + vec2(x, y0), c + vec2(x + 5.0, y1)), 0.0, line, egui::StrokeKind::Middle);
    };
    if seat == Seat::Pin {
        bar(2.0, -9.0, 9.0);
        painter.rect_stroke(Rect::from_min_max(c + vec2(-9.0, -3.0), c + vec2(2.0, 3.0)), 0.0, line, egui::StrokeKind::Middle);
    } else {
        bar(-2.5, -9.0, -3.0);
        bar(-2.5, 3.0, 9.0);
        painter.line_segment([c - vec2(8.0, 0.0), c + vec2(8.0, 0.0)], Stroke::new(1.0, ink));
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn edges_stay_apart_and_in_order() {
        // to scale while there is enough room
        let r = Ruler::new(vec![(0.0, 0.0), (10.0, 5.0), (4.0, 5.0)], 100.0, 2.0);
        assert_eq!([0.0, 4.0, 7.0, 10.0, 12.0].map(|v| r.px(v)), [0.0, 8.0, 14.0, 20.0, 20.0]);
        // the teeth of a gear with a radius of 25 km can still be seen
        let (root, tip) = (24_999_999.125, 25_000_000.25);
        let r = Ruler::new(vec![(0.0, 0.0), (4.0, 5.0), (root, 5.0), (tip, 10.0)], 83.0, 83.0 / tip);
        assert!((r.px(4.0) - 5.0).abs() < 1e-3 && (r.len() - 83.0).abs() < 1e-2 && (r.len() - r.px(root) - 10.0).abs() < 1e-2);
        // more edges than there is room for
        let r = Ruler::new((0..100).map(|i| (i as f64, 16.0)).collect(), 200.0, 1.0);
        assert!((r.len() - 200.0).abs() < 0.1);
        // equal ones are one edge
        assert_eq!(Ruler::new(vec![(3.0, 5.0), (3.0, 9.0)], 50.0, 1.0).marks.len(), 2);
    }
}
