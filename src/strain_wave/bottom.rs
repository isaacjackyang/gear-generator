//! The flexspline behind its teeth: wall, length and bottom, the shoulder and the shaft on the output side, and the holes in
//! them. Everything that is not given is chosen here.

use super::bearing::{standard_name, standard_on, STANDARD};
use super::*;

/// Shoulder on the output side, on which a ball bearing fits, with all automatic dimensions settled.
#[derive(Clone, Copy, Debug)]
pub struct ShoulderPlan {
    pub r: f64,
    pub length: f64,
    /// Radius and height of the raised ring between it and the bottom.
    pub spacer: Option<[f64; 2]>,
    /// The standard bearing that fits on it.
    pub bearing: Option<[f64; 3]>,
    /// Smallest and largest possible diameter.
    pub range: [f64; 2],
}

impl ShoulderPlan {
    /// Radius of what stands on the bottom.
    pub fn foot(&self) -> f64 {
        self.spacer.map_or(self.r, |s| s[0])
    }
}

/// Bolt holes in the bottom, before their circle is known.
struct Drill<'a> {
    holes: &'a BoltCircle,
    /// Material that has to be left around them.
    wall: f64,
}

impl Drill<'_> {
    /// Width of a ring in which they have room.
    fn width(&self) -> f64 {
        if self.holes.enabled { self.holes.diameter.max(0.0) + 2.0 * self.wall } else { 0.0 }
    }

    /// Radius that is needed around them if they lie around something with the radius `inside`, or that itself without holes.
    fn around(&self, inside: f64) -> f64 {
        if !self.holes.enabled {
            return inside;
        }
        let (hole, count) = (0.5 * self.holes.diameter.max(0.0), self.holes.count as f64);
        let beside = if inside > 0.0 { inside + self.wall + hole } else { hole };
        let apart = if count > 1.0 { (hole + 0.5 * self.wall) / (PI / count).sin() } else { 0.0 };
        beside.max(apart) + hole + self.wall
    }
}

impl Frame<'_> {
    /// The flexspline without its teeth. `ring_end`: right end of the circular spline.
    pub(super) fn cup(&self, inside: &Inside, ring_end: f64, msg: &mut Messages) -> Result<Cup, String> {
        let Frame { flexspline, m, d, face, root, unit, fine, .. } = *self;
        let (inner, supported) = (inside.inner, inside.supported);
        let (rim, thin, gap) = (root - inner, 0.1 * fine, wall(m));
        let wall_thickness = {
            let most = down(rim - STEP).max(limits::FLEX_WALL);
            let automatic = rounded(0.65 * rim, thin, f64::round).max(limits::FLEX_WALL).min(most);
            given("柔輪筒壁厚度", "flexspline.wall_thickness", flexspline.wall_thickness, automatic, limits::FLEX_WALL..=most)?
        };
        let step = 0.5 * (rim - wall_thickness);
        // where the flexspline is supported it has to be as oval as at its teeth
        let bent = (face + step).max(supported);
        let (oval, neutral) = (inside.oval.clone(), 0.5 * (inner + root));
        let mut cup = Cup {
            bottom: flexspline.bottom,
            teeth: face,
            root,
            inner,
            outer: inner + wall_thickness,
            step,
            length: 0.0,
            thickness: 0.0,
            fillet: 0.0,
            flange: None,
            bolts: None,
            bore: flexspline.bore.clone(),
            hole: None,
            shoulder: None,
            output: Stack::new(Side::Right, 0.0),
            bend: None,
        };
        let usual = rounded(0.8 * d, unit, f64::round);
        let length_of = |least: f64, automatic: f64| {
            given("柔輪長度", "flexspline.length", flexspline.length, automatic.max(least), least..=limits::MAX_LENGTH)
        };
        if flexspline.bottom == FlexBottom::None {
            let least = up(face + step + STEP);
            cup.length = if flexspline.length == face { face } else { length_of(least, usual.max(rounded(bent, fine, f64::ceil)))? };
            cup.output.end = cup.length;
            cup.bend = Some(Bend { oval, neutral, z: [cup.length, cup.length] });
            if flexspline.bore.enabled || !flexspline.shaft.is_empty() || flexspline.bolts.enabled || flexspline.shoulder.enabled {
                msg.notes.push(
                    "筒形柔輪沒有底，沒有使用柔輪的肩部、螺栓孔、心軸孔與輸出軸 (a flexspline without a bottom has no shoulder, bolt holes, \
                     bore and shaft)"
                        .into(),
                );
            }
            return Ok(cup);
        }

        // ---- the thin part of the bottom and the thick one
        let hat = flexspline.bottom == FlexBottom::Hat;
        let most = down(0.4 * inner).max(limits::FLEX_WALL);
        cup.thickness = {
            let automatic = rounded(rim, thin, f64::round).max(limits::FLEX_WALL).min(most);
            given("柔輪底厚", "flexspline.bottom_thickness", flexspline.bottom_thickness, automatic, limits::FLEX_WALL..=most)?
        };
        cup.fillet = {
            let automatic = rounded(0.03 * d, fine, f64::round).max(limits::MIN_STEP).min(most);
            given("柔輪底部圓角", "flexspline.fillet", flexspline.fillet, automatic, limits::MIN_STEP..=most)?
        };
        let (thickness, fillet) = (cup.thickness, cup.fillet);
        let zh = if hat { "帽緣厚度" } else { "底部凸台厚度" };
        let flange_thickness = {
            let automatic = rounded(if hat { 0.06 * d } else { 0.07 * d }, fine, f64::round).max(thickness);
            given(zh, "flexspline.flange_thickness", flexspline.flange_thickness, automatic, thickness..=limits::MAX_LENGTH)?
        };
        let r = if hat { self.brim(&mut cup, msg)? } else { self.boss(&mut cup)? };
        let room = if hat { r[0] - cup.outer - fillet } else { inner - fillet - r[1] };

        // ---- length, for which the parts inside need room
        let least = up(bent + 0.02 * d + fillet + thickness);
        let settle = |cup: &mut Cup, thick: f64| -> Result<bool, String> {
            cup.flange = Some(Flange { r, thickness: thick, fillet: fillet.min(0.8 * (thick - thickness)).min(0.9 * room) });
            let mut within = supported.max(inside.end);
            if hat {
                within = ring_end;
            } else if inside.reach + thick < 1.5 * d {
                within = within.max(inside.reach);
            }
            let wanted = (within + thick + 0.02 * d).max(bent + 0.2 * d + fillet + thickness);
            cup.length = length_of(least, usual.max(rounded(wanted, unit, f64::ceil)))?;
            cup.bend = Some(Bend { oval: oval.clone(), neutral, z: [bent, cup.round_from()] });
            // the thick part stays round beside a wall that is still oval
            Ok(cup.beside_wall(self.tip) > 0.1 * self.thin_part())
        };
        if !settle(&mut cup, flange_thickness)? {
            let (mut fits, mut too_thick) = (thickness, flange_thickness);
            for _ in 0..70 {
                let between = 0.5 * (fits + too_thick);
                *(if settle(&mut cup, between)? { &mut fits } else { &mut too_thick }) = between;
            }
            let most = down(fits).max(thickness);
            if flexspline.flange_thickness > 0.0 {
                let [other, other_en] = if hat {
                    ["或減小帽緣寬度、加大帽緣外徑", "or use a smaller flexspline.flange_width or a larger flexspline.flange_diameter"]
                } else {
                    ["或減小凸台直徑", "or use a smaller flexspline.flange_diameter"]
                };
                return Err(format!(
                    "{zh} {flange_thickness} mm 太大，會碰到被撐成橢圓的筒壁，最多 {most} mm，{other} (flexspline.flange_thickness at most \
                     {most}, otherwise the oval wall touches the thick part of the bottom; {other_en})"
                ));
            }
            settle(&mut cup, most)?;
        }

        // ---- what stands on the outer face, and the bore through it
        let faces = cup.faces();
        // the outer face is flat up to the fillet of the wall
        let flat = if hat { r[1] } else { r[1].min(cup.outer - fillet - thickness) };
        cup.output = Stack::new(Side::Right, cup.length);
        if let Some(s) = &cup.shoulder {
            if let Some([r, height]) = s.spacer {
                cup.output.push("柔輪肩部的墊高圈", "flexspline.shoulder.spacer", r, height);
            }
            cup.output.push("柔輪肩部", "flexspline.shoulder", s.r, s.length);
        }
        let body = body_of(flexspline);
        if !hat {
            cup.output.push_shaft("柔輪輸出軸", "flexspline.shaft", &flexspline.shaft)?;
            if let (None, Some(first)) = (&cup.shoulder, cup.output.sections.first())
                && first.r > flat - gap + ROUNDING
            {
                let most = down(2.0 * (flat - gap));
                return Err(if most < limits::MIN_STEP {
                    "柔輪底部的凸台太小，放不下輸出軸 (flexspline.flange_diameter is too small for a shaft)".to_string()
                } else {
                    format!(
                        "{}直徑 {} mm 太大，要在柔輪底部的凸台以內，最多 {most} mm (flexspline.shaft[0].diameter at most {most}, inside \
                         flexspline.flange_diameter)",
                        first.zh,
                        2.0 * first.r
                    )
                });
            }
            let base = Section {
                zh: if cup.flange.is_some_and(|f| f.thickness > thickness) { "柔輪底部凸台" } else { "柔輪底部" }.into(),
                en: "bottom of the flexspline".into(),
                r: flat,
                z: faces,
            };
            let sections: Vec<&Section> = std::iter::once(&base).chain(&cup.output.sections).collect();
            cup.hole = Hole::checked(&flexspline.bore, "flexspline.bore", &sections, gap)?;
        }

        // ---- bolt holes
        if flexspline.bolts.enabled {
            let inside = if hat { r[0] } else { middle_of(&body) };
            let space = |inner: f64, outer: f64, between: [&'static str; 2]| BoltSpace {
                en: "flexspline.bolts",
                inner,
                outer,
                between,
                wall: gap,
                unit: fine,
            };
            cup.bolts = Some(match cup.shoulder {
                Some(s) => {
                    let bolts = self.shoulder_bolts(&s, [r[0], flat], inside, space)?;
                    if bolts.circle > s.r
                        && let Some([_, outer, _]) = s.bearing
                        && bolts.circle - bolts.hole < 0.5 * outer
                    {
                        let least = up(2.0 * self.drill().around(inside));
                        msg.warnings.push(format!(
                            "螺栓孔在柔輪肩部的外圍，會被軸承蓋住；肩部直徑至少 {least} mm 時孔可以穿過肩部 (the bolt holes lie around the \
                             shoulder of the flexspline, where the bearing covers them; they can go through a shoulder with \
                             flexspline.shoulder.diameter of at least {least})"
                        ));
                    }
                    bolts
                }
                None if hat => {
                    let at = space(inside, flat, ["帽緣的內緣與外緣之間", "between the inner and the outer edge of the brim"]);
                    let advice = |width: f64| {
                        let least = up(width);
                        Some([format!("帽緣寬度至少需 {least} mm"), format!("flexspline.flange_width at least {least}")])
                    };
                    bolt_circle(&flexspline.bolts, &at, advice)?
                }
                None => {
                    let between = if inside > 0.0 {
                        ["柔輪的心軸孔或輸出軸與凸台外緣之間", "between the bore or the shaft and the edge of the thick part of the bottom"]
                    } else {
                        ["柔輪底部的中心與凸台外緣之間", "between the middle and the edge of the thick part of the bottom"]
                    };
                    let at = space(inside, flat, between);
                    let advice = |width: f64| {
                        let least = up(2.0 * (inside + width));
                        (least <= down(2.0 * (cup.outer - fillet - thickness)))
                            .then(|| [format!("底部凸台直徑至少需 {least} mm"), format!("flexspline.flange_diameter at least {least}")])
                    };
                    bolt_circle(&flexspline.bolts, &at, advice)?
                }
            });
        }
        if let Some(s) = &cup.shoulder {
            describe(s, msg);
            // the first section is the shoulder itself or its raised ring
            let mut after = cup.output.sections.iter().skip(1 + s.spacer.is_some() as usize);
            if let Some(wide) = after.find(|w| w.r > s.r + ROUNDING) {
                let most = 2.0 * s.r;
                msg.warnings.push(format!(
                    "{}直徑 {} mm 比肩部 Ø{most} mm 粗，軸承套不進肩部 (the shaft of the flexspline is thicker than its shoulder, so that no \
                     bearing gets onto it: use diameters of at most {most})",
                    wide.zh,
                    2.0 * wide.r
                ));
            }
        }
        Ok(cup)
    }

    /// Width of the part of the bottom that stays thin between the fillet of the wall and the thick part.
    fn thin_part(&self) -> f64 {
        (0.01 * self.d).max(STEP)
    }

    fn drill(&self) -> Drill<'_> {
        Drill { holes: &self.flexspline.bolts, wall: wall(self.m) }
    }

    /// Radii of the thick middle of a cup. Chooses the shoulder on it as well.
    fn boss(&self, cup: &mut Cup) -> Result<[f64; 2], String> {
        let Frame { flexspline, d, unit, fine, .. } = *self;
        let (gap, drill) = (wall(self.m), self.drill());
        let most = down(2.0 * (cup.inner - cup.fillet - self.thin_part()));
        if most < limits::MIN_STEP {
            return Err("柔輪底部的圓角太大，請減小 (flexspline.fillet is too large)".into());
        }
        let used = middle_of(&body_of(flexspline));
        let need = drill.around(used);
        let need = if need > 0.0 { need + gap } else { 0.0 };
        let usual = rounded(0.6 * d, unit, f64::round).max(rounded(2.0 * need, fine, f64::ceil)).max(limits::MIN_STEP).min(most);

        // the shoulder stands on the flat part of the outer face
        let own = flexspline.flange_diameter;
        let room = |diameter: f64| (0.5 * diameter).min(cup.outer - cup.fillet - cup.thickness) - gap;
        let space = if own > 0.0 { [room(own.min(most)); 2] } else { [usual, most].map(room) };
        let bore = if flexspline.bore.enabled { BoreGeo::new(&flexspline.bore).circumradius() + gap } else { 0.0 };
        let holes = drill.holes.enabled;
        let least = 2.0 * gap + 3.0 * limits::MIN_STEP;
        let larger = (own > 0.0 && own < most && 2.0 * room(most) > 3.0 * limits::MIN_STEP).then(|| ("底部凸台直徑", up(least)));
        cup.shoulder = self.shoulder(0.0, if holes { drill.around(used) } else { bore }, space, larger)?;
        let need = cup.shoulder.map_or(0.0, |s| {
            // bolts that have no room in the shoulder lie around it
            let beside = holes && drill.around(used) > s.r + ROUNDING;
            gap + if beside { drill.around(s.foot()) } else { s.foot() }
        });
        let automatic = usual.max(rounded(2.0 * need, fine, f64::ceil)).min(most);
        Ok([0.0, 0.5 * given("底部凸台直徑", "flexspline.flange_diameter", own, automatic, limits::MIN_STEP..=most)?])
    }

    /// Radii of the inner and the outer edge of the brim of a hat. Chooses the shoulder on it as well.
    fn brim(&self, cup: &mut Cup, msg: &mut Messages) -> Result<[f64; 2], String> {
        let Frame { flexspline, d, unit, fine, .. } = *self;
        if flexspline.bore.enabled || !flexspline.shaft.is_empty() {
            msg.notes.push(
                "禮帽形柔輪的中間是空的，沒有使用柔輪的心軸孔與輸出軸 (the middle of a hat-shaped flexspline is open: its bore and shaft are \
                 not used)"
                    .into(),
            );
        }
        let (gap, drill) = (wall(self.m), self.drill());
        // the fillets end here on both faces
        let begin = cup.inner + cup.fillet + (cup.outer - cup.inner).max(cup.thickness) + self.thin_part();
        let usual_width = rounded(0.12 * d, fine, f64::round).max(rounded(drill.width() + 2.0 * gap, fine, f64::ceil)).max(limits::MIN_STEP);
        let own_width = flexspline.flange_width;
        let mut width = given("帽緣寬度", "flexspline.flange_width", own_width, usual_width, limits::MIN_STEP..=limits::MAX_LENGTH)?;
        let usual = rounded(1.7 * d, unit, f64::round).max(up(2.0 * (begin + width)));

        // the shoulder stands on the brim, so that the thin part can still bend
        let own = flexspline.flange_diameter;
        let space = if own > 0.0 { [0.5 * own; 2] } else { [0.5 * usual, 0.5 * limits::MAX_LENGTH] };
        let holes = drill.holes.enabled;
        let (lowest, needed) = (begin + gap, if holes { drill.around(begin) } else { 0.0 });
        let least = (begin + width).max(needed.max(lowest) + limits::MIN_STEP);
        cup.shoulder = self.shoulder(lowest, needed, space, (own > 0.0).then(|| ("帽緣外徑", up(2.0 * least))))?;
        let through = cup.shoulder.is_some_and(|s| drill.around(begin) <= s.r + ROUNDING);
        let foot = cup.shoulder.map_or(0.0, |s| if holes && !through { drill.around(s.foot()) } else { s.foot() });
        let least = up(2.0 * (begin + width).max(foot));
        let automatic = if cup.shoulder.is_some() { least } else { usual };
        let edge = given("帽緣外徑", "flexspline.flange_diameter", own, automatic, least..=limits::MAX_LENGTH).map_err(|e| {
            let widest = down(0.5 * own - begin);
            if own_width > widest && widest >= limits::MIN_STEP {
                format!("{e}；或帽緣寬度最多 {widest} mm (or flexspline.flange_width at most {widest})")
            } else {
                e
            }
        })?;
        let edge = 0.5 * edge;
        if let Some(s) = &cup.shoulder {
            let least = up(edge - s.r + gap);
            let most = down(edge - begin).max(least);
            let wanted = edge - s.r + if holes && through { drill.width() } else { gap };
            let automatic = usual_width.max(rounded(wanted, fine, f64::ceil)).min(most);
            width = given("帽緣寬度", "flexspline.flange_width", own_width, automatic, least..=most)
                .map_err(|e| format!("{e}；肩部要站在帽緣上 (the shoulder stands on the brim)"))?;
        }
        Ok([edge - width, edge])
    }

    /// The shoulder on the output side, if there is one. `lowest`: smallest possible radius; `needed`: radius at which there is
    /// room for the holes in it; `space`: radius up to which its raised ring usually and at most reaches; `larger`: the
    /// diameter that limits it, and its least value with which there is room for a shoulder.
    fn shoulder(&self, lowest: f64, needed: f64, space: [f64; 2], larger: Option<(&str, f64)>) -> Result<Option<ShoulderPlan>, String> {
        let Frame { flexspline, unit, fine, .. } = *self;
        let own = &flexspline.shoulder;
        if !own.enabled {
            return Ok(None);
        }
        let all = limits::MIN_STEP..=limits::MAX_LENGTH;
        let step = if own.spacer.enabled { limits::MIN_STEP } else { 0.0 };
        let least = up(2.0 * lowest).max(limits::MIN_STEP);
        let [usual, most] = space.map(|r| 2.0 * r);
        let largest = down(most - 2.0 * step);
        if largest < least {
            let [zh, en] = match larger {
                Some((zh, least)) => [format!("{zh}至少需 {least} mm"), format!("flexspline.flange_diameter at least {least}")],
                None => ["請增加齒數或加大模數", "use more teeth or a larger module"].map(String::from),
            };
            return Err(format!("柔輪的底部放不下肩部：{zh} (no room for the shoulder on the bottom of the flexspline: {en})"));
        }

        // the raised ring has to reach onto the inner race
        let foot = |b: &[f64; 3]| b[0] + if own.spacer.enabled { 0.15 * (b[1] - b[0]) } else { 0.0 };
        let from = (2.0 * needed).max(least).max(0.5 * usual);
        let holes = |until: f64| STANDARD.iter().filter(move |(_, b)| b[0] >= from && foot(b) <= until).map(|(_, b)| b[0]);
        let standard = holes(usual).reduce(f64::max).or_else(|| holes(most).reduce(f64::min));
        let other = || rounded(0.9 * usual, unit, f64::floor).max(rounded(2.0 * needed, fine, f64::ceil)).max(least);
        let automatic = standard.unwrap_or_else(other).min(largest);
        let diameter = given("柔輪肩部直徑", "flexspline.shoulder.diameter", own.diameter, automatic, least..=largest).map_err(|e| match larger {
            Some((zh, _)) if own.diameter > largest => {
                format!("{e}；{zh}加大後肩部可以更大 (a larger flexspline.flange_diameter allows more)")
            }
            _ => e,
        })?;
        let bearing = standard_on(diameter, own.length);
        // about the size of thin bearings where no standard one is known
        let [outside, width] = bearing.map_or([(2.2 * diameter).min(1.25 * diameter + 5.0), (0.5 * diameter).min(0.1 * diameter + 3.5)], |b| [b[1], b[2]]);
        let automatic = if bearing.is_some() { width } else { rounded(width, fine, f64::round).max(limits::MIN_STEP) };
        let length = given("柔輪肩部長度", "flexspline.shoulder.length", own.length, automatic, all.clone())?;
        let spacer = if own.spacer.enabled {
            let least = up(diameter + 2.0 * limits::MIN_STEP);
            let most = down(most).max(least);
            let automatic = rounded(diameter + 0.25 * (outside - diameter), fine, f64::round).max(least).min(most);
            let ring = given("肩部墊高圈直徑", "flexspline.shoulder.spacer.diameter", own.spacer.diameter, automatic, least..=most)?;
            let automatic = rounded(0.1 * bearing.map_or(length, |b| b[2]), fine, f64::ceil).max(limits::MIN_STEP);
            let height = given("肩部墊高圈高度", "flexspline.shoulder.spacer.height", own.spacer.height, automatic, all)?;
            Some([0.5 * ring, height])
        } else {
            None
        };
        Ok(Some(ShoulderPlan { r: 0.5 * diameter, length, spacer, bearing, range: [least, largest] }))
    }

    /// Bolt holes in a bottom with a shoulder: through it if there is room, because the bearing covers what is around it.
    /// `edges`: where the thick part of the bottom begins and ends; `inside`: radius of what lies inside of the holes.
    fn shoulder_bolts<'a>(
        &self,
        s: &ShoulderPlan,
        edges: [f64; 2],
        inside: f64,
        space: impl Fn(f64, f64, [&'static str; 2]) -> BoltSpace<'a>,
    ) -> Result<HoleCircle, String> {
        let holes = &self.flexspline.bolts;
        let hat = edges[0] > 0.0;
        let between = if hat {
            ["帽緣的內緣與肩部的外緣之間", "between the inner edge of the brim and the edge of the shoulder"]
        } else if inside > 0.0 {
            ["柔輪的心軸孔或輸出軸與肩部的外緣之間", "between the bore or the shaft and the edge of the shoulder"]
        } else {
            ["柔輪的中心與肩部的外緣之間", "between the middle and the edge of the shoulder"]
        };
        let through = space(inside, s.r, between);
        let beside = space(s.foot(), edges[1], ["肩部與底部外緣之間", "between the shoulder and the edge of the bottom"]);
        let possible: Vec<([f64; 2], &BoltSpace)> =
            [&through, &beside].into_iter().filter_map(|at| bolt_range(holes, at).map(|range| (range, at))).collect();
        let own = holes.circle_diameter;
        let fits = |[min, max]: [f64; 2]| own == 0.0 || (min - ROUNDING..=max + ROUNDING).contains(&own);
        match (possible.iter().find(|p| fits(p.0)), possible.first(), possible.get(1)) {
            (Some((_, at)), ..) => bolt_circle(holes, at, |_| None),
            (None, Some((_, at)), None) => bolt_circle(holes, at, |_| None),
            (None, Some((_, at)), Some(([min, max], _))) => bolt_circle(holes, at, |_| None).map_err(|e| {
                let (min, max) = (up(*min), down(*max));
                format!("{e}；在肩部外圍則需為 {min} ~ {max} (or {min} to {max} around the shoulder)")
            }),
            // how there would be room in the shoulder
            (None, None, _) => bolt_circle(holes, &through, |width| {
                let least = up(if hat { edges[1] - s.r + width } else { 2.0 * (inside + width) });
                let possible = if hat { 2.0 * (s.r - width) >= s.range[0] } else { least <= s.range[1] };
                possible.then(|| {
                    if hat {
                        [format!("帽緣寬度至少需 {least} mm"), format!("flexspline.flange_width at least {least}")]
                    } else {
                        [format!("柔輪肩部直徑至少需 {least} mm"), format!("flexspline.shoulder.diameter at least {least}")]
                    }
                })
            }),
        }
    }
}

/// Bore and shaft of a cup.
fn body_of(f: &Flexspline) -> GearPart {
    GearPart { bore: f.bore.clone(), shaft_right: f.shaft.clone(), ..Default::default() }
}

/// Notes about the bearing that fits on the shoulder.
fn describe(s: &ShoulderPlan, msg: &mut Messages) {
    let (diameter, length) = (2.0 * s.r, s.length);
    if let Some(b @ [hole, outer, width]) = s.bearing {
        let name = standard_name(b).unwrap_or_default();
        msg.notes.push(format!(
            "柔輪肩部 Ø{diameter} × {length} mm 可以裝標準深溝滾珠軸承 {name}（{hole} × {outer} × {width} mm）(a standard deep groove ball \
             bearing {name}, {hole} x {outer} x {width} mm, fits on the shoulder of the flexspline)"
        ));
        let middle = 0.5 * (hole + outer);
        if let Some([r, _]) = s.spacer
            && 2.0 * r > middle
        {
            msg.warnings.push(format!(
                "肩部的墊高圈太大，會磨到軸承 {name} 的外圈，直徑請在 {middle} mm 以下 (the raised ring below the shoulder rubs against the \
                 outer race of the bearing {name}: use flexspline.shoulder.spacer.diameter of at most {middle})"
            ));
        }
    }
    if s.spacer.is_none() {
        msg.notes.push(
            "柔輪肩部沒有墊高圈，軸承的外圈會靠著柔輪的底面；請自行加墊片，或不要把軸承推到底 (the shoulder of the flexspline has no raised \
             ring: use a washer so that the outer race of the bearing does not rub against the bottom)"
                .into(),
        );
    }
}
