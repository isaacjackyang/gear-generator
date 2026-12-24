//! Center distance mode: chooses numbers of teeth and profile shifts so that a gear set meets
//! the required center distance exactly.

use crate::calc::{ext_gear, in_range, plan_teeth, system, working_mesh, Messages, Plan, Sys};
use crate::clash::runs_freely;
use crate::geom::*;
use crate::params::*;
use crate::worm::{check_depth, min_diameter};
use std::collections::HashMap;
use std::f64::consts::PI;
use std::ops::RangeInclusive;

/// Numbers of teeth of the two gears whose center distance is given: pinion and gear, pinion and
/// ring, or sun and planet. A rack counts as 0, because its teeth do not matter.
type Teeth = (u32, u32);

/// Sum of the teeth, for an internal mesh the difference. The center distance is proportional to it.
fn total(kind: AssemblyKind, (z1, z2): Teeth) -> f64 {
    match kind {
        AssemblyKind::Internal => z2 as f64 - z1 as f64,
        _ => z1 as f64 + z2 as f64,
    }
}

/// Ratio as described for `Sizing::ratio`.
fn ratio(kind: AssemblyKind, (z1, z2): Teeth) -> f64 {
    match kind {
        AssemblyKind::Planetary => 2.0 * (z1 + z2) as f64 / z1 as f64,
        _ => z2 as f64 / z1 as f64,
    }
}

/// Limits of `Sizing::ratio`. The largest one follows from the numbers of teeth.
pub fn allowed_ratios(kind: AssemblyKind) -> RangeInclusive<f64> {
    let min = match kind {
        AssemblyKind::Planetary => 2.1,
        AssemblyKind::Internal => 1.05,
        AssemblyKind::Worm => 1.0,
        _ => 0.001,
    };
    min..=limits::MAX_TEETH as f64
}

/// Teeth of the first gear (not rounded) for a total and a ratio.
fn first_gear(kind: AssemblyKind, total: f64, ratio: f64) -> f64 {
    match kind {
        AssemblyKind::Planetary => 2.0 * total / ratio,
        AssemblyKind::Internal => total / (ratio - 1.0),
        _ => total / (ratio + 1.0),
    }
}

/// A gear set with known shifts.
struct Candidate {
    teeth: Teeth,
    shifts: (f64, f64),
    /// smallest transverse contact ratio
    contact: f64,
    plan: Plan,
}

/// Search for the gears of one spec.
struct Search<'a> {
    spec: &'a GearSpec,
    kind: AssemblyKind,
    s: Sys,
    /// `shift_range` by number of teeth
    ranges: HashMap<u32, (f64, f64)>,
}

impl<'a> Search<'a> {
    fn new(spec: &'a GearSpec) -> Result<Self, String> {
        Ok(Search { spec, kind: spec.assembly.kind(), s: system(spec)?, ranges: HashMap::new() })
    }

    fn given_teeth(&self) -> Teeth {
        let mut assembly = self.spec.assembly.clone();
        let gears = assembly.main_gears_mut();
        let teeth = |i: usize| gears.get(i).map_or(0, |g| *g.0);
        (teeth(0), teeth(1))
    }

    fn is_rack(&self) -> bool {
        self.kind == AssemblyKind::RackPinion
    }

    /// Center distance for a sum (internal mesh: difference) of the profile shifts.
    fn distance(&self, teeth: Teeth, sum: f64) -> Option<f64> {
        let (s, n) = (&self.s, total(self.kind, teeth));
        // a rack is moved away by the profile shift of the pinion
        if self.is_rack() { Some(n * s.mt / 2.0 + sum * s.mn) } else { working_mesh(s, n, sum).map(|m| m.0) }
    }

    /// Sum (internal mesh: difference) of the profile shifts that leads to the center distance `a`.
    fn shift_sum(&self, teeth: Teeth, a: f64) -> Option<f64> {
        let (s, n) = (&self.s, total(self.kind, teeth));
        if self.is_rack() {
            return Some((a - n * s.mt / 2.0) / s.mn);
        }
        let cos = n * s.mt / 2.0 * s.at.cos() / a;
        let sum = |aw: f64| n * (inv(aw) - inv(s.at)) / (2.0 * s.an.tan());
        (cos > 0.0 && cos < 1.0).then(|| sum(cos.acos()))
    }

    /// Profile shifts of an external gear without undercut and without a pointed tip.
    fn shift_range(&mut self, z: u32) -> (f64, f64) {
        if let Some(r) = self.ranges.get(&z) {
            return *r;
        }
        let s = &self.s;
        let undercut = |x: f64| {
            let part = GearPart { teeth: z, profile_shift: x, ..Default::default() };
            ext_gear(s, "", &part, 0.0, 0.0, &mut Messages::default()).map_or(true, |g| g.undercut)
        };
        let r = s.mt * z as f64 / 2.0;
        let pointed = |x: f64| {
            let ra = r + s.mn * (s.ha + x);
            let half = (PI * s.mt / 2.0 + 2.0 * x * s.mn * s.at.tan()) / (2.0 * r) + inv(s.at) - inv((r * s.at.cos() / ra).acos());
            2.0 * ra * half < 0.25 * s.mn
        };
        // the value between `bad` and `good` where the condition starts to hold
        let limit = |mut good: f64, mut bad: f64, is_bad: &dyn Fn(f64) -> bool| {
            if !is_bad(bad) {
                return bad;
            }
            for _ in 0..12 {
                let mid = 0.5 * (good + bad);
                if is_bad(mid) { bad = mid } else { good = mid }
            }
            good
        };
        let min = limit(1.0, -0.5, &undercut);
        let range = (min, limit(min, 1.2, &pointed).max(min));
        self.ranges.insert(z, range);
        range
    }

    /// Distributes the sum of the profile shifts. Two external gears: the smaller one gets more of a
    /// positive sum. Internal mesh: the ring takes the difference, the pinion is shifted only if needed.
    fn split(&mut self, (z1, z2): Teeth, sum: f64) -> (f64, f64) {
        if self.is_rack() {
            return (sum, 0.0);
        }
        let (lo1, hi1) = self.shift_range(z1);
        if self.kind == AssemblyKind::Internal {
            let x1 = (-0.5 * sum).max(0.0).clamp(lo1, hi1);
            return (x1, x1 + sum);
        }
        let (lo2, hi2) = self.shift_range(z2);
        let share = if sum > 0.0 { z2 } else { z1 } as f64 / (z1 + z2) as f64;
        let (lo, hi) = (lo1.max(sum - hi2), hi1.min(sum - lo2));
        let x1 = if lo <= hi { (sum * share).clamp(lo, hi) } else { 0.5 * (lo + hi) };
        (x1, sum - x1)
    }

    /// These teeth with the profile shifts that lead to the center distance `a`.
    fn try_teeth(&mut self, teeth: Teeth, a: f64) -> Option<Candidate> {
        let sum = self.shift_sum(teeth, a)?;
        let shifts = self.split(teeth, if sum.abs() < 1e-9 { 0.0 } else { sum });
        let mut spec = self.spec.clone();
        for ((z, x), values) in spec.assembly.main_gears_mut().into_iter().zip([(teeth.0, shifts.0), (teeth.1, shifts.1)]) {
            (*z, *x) = values;
        }
        let plan = plan_teeth(&spec).ok()?;
        let contact = plan.meshes.iter().map(|m| m.transverse_contact_ratio).fold(f64::MAX, f64::min);
        (contact >= 1.0).then_some(Candidate { teeth, shifts, contact, plan })
    }

    /// Lower is better: near the wanted ratio, small profile shifts, enough contact, planets at
    /// equal angles and nothing else to warn about. 1 % ratio error costs 2.
    fn cost(&self, c: &Candidate, wanted: f64) -> f64 {
        let uneven = match self.spec.assembly {
            Assembly::Planetary { planet_count, .. } => 2 * (c.teeth.0 + c.teeth.1) % planet_count.max(1) != 0,
            _ => false,
        };
        let deviation = if self.is_rack() { 0.0 } else { (ratio(self.kind, c.teeth) / wanted).ln().abs() };
        200.0 * deviation
            + 0.5 * (c.shifts.0.abs() + c.shifts.1.abs())
            + 10.0 * (1.25 - c.contact).max(0.0)
            + 3.0 * c.plan.msg.warnings.len() as f64
            + if uneven { 8.0 } else { 0.0 }
    }

    /// Numbers of teeth with the total `n` whose ratio is close to the wanted one.
    fn teeth_near(&self, n: i64, wanted: f64) -> Vec<Teeth> {
        let allowed = |z: i64| u32::try_from(z).ok().filter(|z| limits::TEETH.contains(z));
        if self.is_rack() {
            return allowed(n).map(|z| (z, 0)).into_iter().collect();
        }
        let z1 = first_gear(self.kind, n as f64, wanted).round() as i64;
        let z2 = |z1: i64| if self.kind == AssemblyKind::Internal { z1 + n } else { n - z1 };
        (z1 - 1..=z1 + 1).filter_map(|z1| Some((allowed(z1)?, allowed(z2(z1))?))).collect()
    }

    /// Tries the numbers of teeth around the ideal ones and returns the best set.
    fn choose_teeth(&mut self, a: f64, wanted: f64) -> Option<Candidate> {
        // without profile shift; fewer teeth need a positive one, more teeth a negative one
        let ideal = (2.0 * a / self.s.mt).round() as i64;
        let mut sets: Vec<(f64, Candidate)> = Vec::new();
        for n in (ideal - 5).max(3)..=ideal + 2 {
            for teeth in self.teeth_near(n, wanted) {
                if let Some(c) = self.try_teeth(teeth, a) {
                    sets.push((self.cost(&c, wanted), c));
                }
            }
        }
        // turning the gears takes longer than all the rest, so only the best sets are checked
        sets.sort_by(|a, b| a.0.total_cmp(&b.0));
        let mut best: Option<(f64, Candidate)> = None;
        for (cost, c) in sets {
            if best.as_ref().is_some_and(|b| b.0 <= cost) {
                break;
            }
            let cost = cost + if runs_freely(&c.plan) { 0.0 } else { 10.0 };
            if best.as_ref().is_none_or(|b| cost < b.0) {
                best = Some((cost, c));
            }
        }
        best.map(|b| b.1)
    }

    /// Center distances that these numbers of teeth reach with moderate profile shifts.
    fn reachable(&mut self, teeth: Teeth) -> Option<(f64, f64)> {
        let tried: Vec<(f64, Plan)> = (-20..=50)
            .filter_map(|i| {
                let a = self.distance(teeth, i as f64 * 0.05)?;
                Some((a, self.try_teeth(teeth, a)?.plan))
            })
            .collect();
        let fewest = tried.iter().map(|t| t.1.msg.warnings.len()).min()?;
        let good: Vec<_> = tried.into_iter().filter(|t| t.1.msg.warnings.len() == fewest).collect();
        // large shifts in both directions make the teeth interfere
        let free = |i: usize| runs_freely(&good[i].1);
        let (mut lo, mut hi) = (0, good.len() - 1);
        let mut from_middle: Vec<usize> = (lo..=hi).collect();
        from_middle.sort_by_key(|i| i.abs_diff(hi / 2));
        if let Some(middle) = from_middle.into_iter().find(|i| free(*i)) {
            let limit = |mut bad: usize, mut ok: usize| {
                if free(bad) {
                    return bad;
                }
                while bad.abs_diff(ok) > 1 {
                    let i = (bad + ok) / 2;
                    if free(i) { ok = i } else { bad = i }
                }
                ok
            };
            (lo, hi) = (limit(lo, middle), limit(hi, middle));
        }
        // rounded inwards, because people will enter these numbers
        Some(((good[lo].0 * 100.0).ceil() / 100.0, (good[hi].0 * 100.0).floor() / 100.0))
    }

    fn cannot_reach(&mut self, teeth: Teeth, a: f64) -> String {
        let z = self.pair(teeth);
        let n = total(self.kind, teeth);
        if n < 3.0 {
            return "內齒輪齒數需比小齒輪多至少 3 齒 (ring teeth must exceed pinion teeth)".into();
        }
        let module = 2.0 * a * self.s.beta.cos() / n;
        match self.reachable(teeth) {
            Some((lo, hi)) => format!(
                "齒數 {z} 做不到中心距 {a} mm。可用的中心距是 {lo:.2} ~ {hi:.2} mm，或把模數改成 {module:.3} mm \
                 (these teeth reach center distances of {lo:.2} to {hi:.2} mm; or set module to {module:.3})"
            ),
            None => format!(
                "齒數 {z} 做不到中心距 {a} mm，請更改齒數，或把模數改成 {module:.3} mm \
                 (these teeth cannot reach the center distance; change them or set module to {module:.3})"
            ),
        }
    }

    /// Values of both gears for a message; only that of the pinion if there is a rack.
    fn pair<T: std::fmt::Display>(&self, (a, b): (T, T)) -> String {
        if self.is_rack() { a.to_string() } else { format!("{a} / {b}") }
    }

    fn no_teeth(&self, a: f64, wanted: f64) -> String {
        // numbers of teeth per unit of the total
        let z1 = first_gear(self.kind, 1.0, wanted);
        let (z1, z2) = match self.kind {
            AssemblyKind::RackPinion => (1.0, 1.0),
            AssemblyKind::Internal => (z1, 1.0 + z1),
            _ => (z1, 1.0 - z1),
        };
        let module = |teeth: f64, per_total: f64| {
            (2.0 * a * self.s.beta.cos() * per_total / teeth).clamp(*limits::MODULE.start(), *limits::MODULE.end())
        };
        // a bit away from the limits, because the numbers get rounded
        let max = module(10.0, z1.min(z2).min(1.0));
        let min = module(0.9 * *limits::TEETH.end() as f64, z1.max(z2));
        let ratio = if self.is_rack() { String::new() } else { format!("、減速比 {wanted} ") };
        format!(
            "模數 {} mm{ratio}找不到適合中心距 {a} mm 的齒數，模數請用 {min:.2} ~ {max:.2} mm \
             (no suitable teeth for this center distance; use a module of {min:.2} to {max:.2})",
            self.s.mn
        )
    }
}

/// Plan in center distance mode.
pub(crate) fn fit(spec: &GearSpec, sizing: &Sizing) -> Result<Plan, String> {
    let a = sizing.center_distance;
    in_range("中心距", "center_distance", a, limits::CENTER_DISTANCE)?;
    if let Assembly::Worm { worm, wheel, .. } = &spec.assembly {
        return fit_worm(spec, sizing, worm, wheel);
    }
    let mut search = Search::new(spec)?;
    let found = if sizing.keep_teeth {
        let teeth = search.given_teeth();
        in_range("齒數", "teeth", teeth.0, limits::TEETH)?;
        if !search.is_rack() {
            in_range("齒數", "teeth", teeth.1, limits::TEETH)?;
        }
        match search.try_teeth(teeth, a) {
            Some(c) => c,
            None => return Err(search.cannot_reach(teeth, a)),
        }
    } else {
        if !search.is_rack() {
            in_range("減速比", "ratio", sizing.ratio, allowed_ratios(search.kind))?;
        }
        search.choose_teeth(a, sizing.ratio).ok_or_else(|| search.no_teeth(a, sizing.ratio))?
    };
    let mut plan = found.plan;
    let ((z1, z2), (x1, x2)) = (found.teeth, found.shifts);
    let ratio = if search.is_rack() {
        String::new()
    } else {
        let wanted = if sizing.keep_teeth { String::new() } else { format!(" (要求 {})", sizing.ratio) };
        format!("，減速比 {:.4}{wanted}", ratio(search.kind, found.teeth))
    };
    plan.msg.notes.insert(
        0,
        format!(
            "中心距模式：齒數 {}，轉位 {}{ratio} (teeth and profile shifts fitted to the distance)",
            search.pair(found.teeth),
            search.pair((fixed(x1, 4), fixed(x2, 4)))
        ),
    );
    let fewest = if matches!(search.kind, AssemblyKind::Internal | AssemblyKind::RackPinion) { z1 } else { z1.min(z2) };
    if !sizing.keep_teeth && fewest < 12 {
        let module = search.s.mn * fewest as f64 / 15.0;
        plan.msg.notes.insert(
            1,
            format!("最小的齒輪只有 {fewest} 齒，模數改為 {module:.2} mm 以下會有較好的齒形 (few teeth; a module of {module:.2} or less gives better tooth shapes)"),
        );
    }
    Ok(plan)
}

/// Center distances that the numbers of teeth given in the spec reach with moderate profile shifts.
pub fn reachable(spec: &GearSpec) -> Option<(f64, f64)> {
    if let Assembly::Worm { worm, wheel, .. } = &spec.assembly {
        return WormSet::new(spec, worm, wheel).ok()?.reachable(wheel.teeth);
    }
    let mut search = Search::new(spec).ok()?;
    search.reachable(search.given_teeth())
}

// ---------------------------------------------------------------------------
// worm sets

/// Pitch diameters that a worm can get, in modules.
const WORMS: [f64; 2] = [6.0, 25.0];

/// Profile shifts that a worm wheel can get.
const SHIFTS: [f64; 2] = [-0.5, 1.0];

/// A worm set whose worm or profile shift is fitted to a center distance.
struct WormSet<'a> {
    spec: &'a GearSpec,
    m: f64,
    /// Smallest and largest pitch diameter of the worm. Both are the same if it is given.
    diameters: [f64; 2],
}

/// Pitch diameter of the worm, profile shift of the wheel and the plan with them.
type Fitted = (f64, f64, Plan);

impl<'a> WormSet<'a> {
    fn new(spec: &'a GearSpec, worm: &WormPart, wheel: &WheelPart) -> Result<Self, String> {
        in_range("蝸桿頭數", "worm.starts", worm.starts, limits::STARTS)?;
        let s = system(spec)?;
        check_depth(&s)?;
        let min = min_diameter(&s, worm.starts, wheel.form);
        let diameters = if worm.pitch_diameter > 0.0 { [worm.pitch_diameter; 2] } else { WORMS.map(|q| min.max(q * s.mn)) };
        Ok(WormSet { spec, m: s.mn, diameters })
    }

    /// Nothing if the profile shift would become too large. An error tells why the teeth are impossible.
    fn plan(&self, teeth: u32, a: f64) -> Option<Result<Fitted, String>> {
        // what the wheel leaves for the worm
        let left = 2.0 * a - self.m * teeth as f64;
        let [min, max] = self.diameters;
        let d1 = left.clamp(min, max);
        let shift = (left - d1) / (2.0 * self.m);
        let shift = if shift.abs() < 1e-9 { 0.0 } else { shift };
        if shift < SHIFTS[0] - 1e-9 || shift > SHIFTS[1] + 1e-9 {
            return None;
        }
        let mut spec = self.spec.clone();
        if let Assembly::Worm { worm, wheel, .. } = &mut spec.assembly {
            (worm.pitch_diameter, wheel.teeth, wheel.profile_shift) = (d1, teeth, shift);
        }
        Some(plan_teeth(&spec).map(|plan| (d1, shift, plan)))
    }

    /// Center distances that a wheel reaches.
    fn reachable(&self, teeth: u32) -> Option<(f64, f64)> {
        let at = |i: usize| 0.5 * (self.m * teeth as f64 + self.diameters[i]) + SHIFTS[i] * self.m;
        let (lo, hi, n) = (at(0), at(1), 60);
        let tried = (0..=n).filter_map(|i| {
            let a = lo + (hi - lo) * i as f64 / n as f64;
            Some((a, self.plan(teeth, a)?.ok()?.2.msg.warnings.len()))
        });
        let tried: Vec<(f64, usize)> = tried.collect();
        let fewest = tried.iter().map(|t| t.1).min()?;
        let good: Vec<f64> = tried.into_iter().filter(|t| t.1 == fewest).map(|t| t.0).collect();
        // rounded inwards, because people will enter these numbers
        Some(((good[0] * 100.0).ceil() / 100.0, (good[good.len() - 1] * 100.0).floor() / 100.0))
    }

    fn cannot_reach(&self, teeth: u32, a: f64) -> String {
        let [min, max] = self.diameters;
        // a usual worm, or the given one
        let (module, other, other_en) = if min < max {
            (2.0 * a / (teeth as f64 + 10.0), "", "or ")
        } else {
            ((2.0 * a - min) / teeth as f64, "把蝸桿節圓直徑改為自動，或", "set worm.pitch_diameter to 0, or ")
        };
        let range = self.reachable(teeth).map_or(String::new(), |(lo, hi)| format!("可用的中心距是 {lo:.2} ~ {hi:.2} mm。"));
        let module = module.clamp(*limits::MODULE.start(), *limits::MODULE.end());
        format!(
            "模數 {} mm 的 {teeth} 齒蝸輪做不到中心距 {a} mm。{range}也可以{other}把模數改成 {module:.3} mm \
             (a wheel with {teeth} teeth cannot reach this center distance; {other_en}set module to {module:.3})",
            self.m
        )
    }
}

fn fit_worm(spec: &GearSpec, sizing: &Sizing, worm: &WormPart, wheel: &WheelPart) -> Result<Plan, String> {
    let (set, a) = (WormSet::new(spec, worm, wheel)?, sizing.center_distance);
    let starts = worm.starts as f64;
    let mut teeth = vec![wheel.teeth];
    if !sizing.keep_teeth {
        in_range("減速比", "ratio", sizing.ratio, allowed_ratios(AssemblyKind::Worm))?;
        let ideal = sizing.ratio * starts;
        teeth = vec![ideal.round() as u32];
        let [d1, other] = set.diameters;
        if d1 == other {
            // the given worm leaves only a few numbers of teeth; ratios that are nearly right will do
            let fits = |shift: f64| (2.0 * a - d1) / set.m - 2.0 * shift;
            let near = (fits(SHIFTS[1]).ceil() as i64..=fits(SHIFTS[0]).floor() as i64).filter_map(|z| u32::try_from(z).ok());
            teeth.extend(near.filter(|z| *z > 0 && (*z as f64 / ideal).ln().abs() < 0.03));
        }
    }
    let first = teeth[0];
    let mut best: Option<(f64, u32, Fitted)> = None;
    let mut failure = None;
    for z in teeth {
        in_range("蝸輪齒數", "teeth of the wheel = ratio x starts", z, limits::TEETH)?;
        match set.plan(z, a) {
            Some(Ok(found)) => {
                // as for other sets: 1 % ratio error costs 2
                let deviation = if sizing.keep_teeth { 0.0 } else { (z as f64 / starts / sizing.ratio).ln().abs() };
                let cost = 200.0 * deviation + 0.5 * found.1.abs() + 3.0 * found.2.msg.warnings.len() as f64;
                if best.as_ref().is_none_or(|b| cost < b.0) {
                    best = Some((cost, z, found));
                }
            }
            Some(Err(e)) => failure = failure.or(Some(e)),
            None => {}
        }
    }
    let Some((_, z, (d1, shift, mut plan))) = best else {
        return Err(failure.unwrap_or_else(|| set.cannot_reach(first, a)));
    };
    let wanted = if sizing.keep_teeth { String::new() } else { format!(" (要求 {})", sizing.ratio) };
    plan.msg.notes.insert(
        0,
        format!(
            "中心距模式：蝸輪齒數 {z}，轉位 {}，蝸桿節圓直徑 {} mm，減速比 {:.4}{wanted} \
             (teeth, profile shift and worm diameter fitted to the distance)",
            fixed(shift, 4),
            fixed(d1, 3),
            z as f64 / starts
        ),
    );
    Ok(plan)
}
