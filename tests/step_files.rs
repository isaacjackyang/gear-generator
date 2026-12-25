//! What is written in STEP files: every edge ends at its vertices and lies on the faces that meet there, within the 1e-7 mm
//! that CAD programs allow, also if a gear is as large as a person.

use gear_gen::bspline::{BSpline, BSplineSurface};
use gear_gen::geom::*;
use gear_gen::model::{build_model, Format};
use gear_gen::params::*;
use serde_json::Value;
use std::collections::HashMap;

#[derive(Debug)]
enum Arg {
    Ref(usize),
    Number(f64),
    List(Vec<Arg>),
    Other,
}

/// The entities of a file by their numbers.
struct Entities<'a>(HashMap<usize, (&'a str, Vec<Arg>)>);

/// Reads arguments up to the closing bracket.
fn arguments(text: &mut &str) -> Vec<Arg> {
    let mut out = Vec::new();
    loop {
        let end = |c: char| matches!(c, ',' | ')' | '(');
        match text.chars().next().unwrap() {
            ')' => {
                *text = &text[1..];
                return out;
            }
            ',' => *text = &text[1..],
            '(' => {
                *text = &text[1..];
                out.push(Arg::List(arguments(text)));
            }
            '\'' => {
                *text = &text[1 + text[1..].find('\'').unwrap() + 1..];
                out.push(Arg::Other);
            }
            _ => {
                let (word, rest) = text.split_at(text.find(end).unwrap());
                *text = rest;
                out.push(match word.strip_prefix('#') {
                    Some(n) => Arg::Ref(n.parse().unwrap()),
                    None => word.parse().map_or(Arg::Other, Arg::Number),
                });
            }
        }
    }
}

impl<'a> Entities<'a> {
    fn read(text: &'a str) -> Entities<'a> {
        let entity = |line: &'a str| {
            let (id, body) = line.strip_prefix('#')?.split_once('=')?;
            let (name, mut rest) = body.split_once('(')?;
            // others have no name, but consist of several entities
            (!name.is_empty()).then(|| (id.parse().unwrap(), (name, arguments(&mut rest))))
        };
        Entities(text.lines().filter_map(entity).collect())
    }

    fn all(&self, name: &str) -> impl Iterator<Item = &[Arg]> {
        self.0.values().filter(move |e| e.0 == name).map(|e| &e.1[..])
    }

    fn at(&self, a: &Arg) -> (&str, &[Arg]) {
        let Arg::Ref(id) = a else { panic!("{a:?}") };
        let (name, args) = &self.0[id];
        (name, args)
    }

    /// Point, direction, or the point of a vertex.
    fn vector(&self, a: &Arg) -> V3 {
        let (name, args) = self.at(a);
        if name == "VERTEX_POINT" {
            return self.vector(&args[1]);
        }
        let v = numbers(&args[1]);
        v3(v[0], v[1], v[2])
    }

    /// Origin and the directions x, y, z.
    fn axes(&self, a: &Arg) -> [V3; 4] {
        let args = self.at(a).1;
        let [z, x] = [2, 3].map(|i| self.vector(&args[i]));
        [self.vector(&args[1]), x, z.cross(x), z]
    }
}

fn number(a: &Arg) -> f64 {
    let Arg::Number(v) = a else { panic!("{a:?}") };
    *v
}

fn list(a: &Arg) -> &[Arg] {
    let Arg::List(v) = a else { panic!("{a:?}") };
    v
}

fn numbers(a: &Arg) -> Vec<f64> {
    list(a).iter().map(number).collect()
}

fn knots(how_often: &Arg, values: &Arg) -> Vec<f64> {
    let times = numbers(how_often).into_iter().map(|n| n as usize);
    times.zip(numbers(values)).flat_map(|(n, v)| std::iter::repeat_n(v, n)).collect()
}

const POINTS: usize = 9;

/// Points along an edge, and how far its ends are away from its vertices.
fn along(f: &Entities, edge: &[Arg]) -> (Vec<V3>, f64) {
    let ends = [1, 2].map(|i| f.vector(&edge[i]));
    let (kind, args) = f.at(&edge[3]);
    let shares = || (0..=POINTS).map(|i| i as f64 / POINTS as f64);
    let points: Vec<V3> = match kind {
        "LINE" => {
            let (from, vector) = (f.vector(&args[1]), f.at(&args[2]).1);
            let (dir, length) = (f.vector(&vector[1]), number(&vector[2]));
            shares().map(|t| from + dir * (length * t)).collect()
        }
        "CIRCLE" => {
            let ([o, x, y, _], r) = (f.axes(&args[1]), number(&args[2]));
            let [a, b] = ends.map(|p| (p - o).dot(y).atan2((p - o).dot(x)));
            let turn = (b - a).rem_euclid(std::f64::consts::TAU);
            let turn = if turn < 1e-9 { std::f64::consts::TAU } else { turn };
            shares().map(|t| (a + turn * t).sin_cos()).map(|(s, c)| o + x * (r * c) + y * (r * s)).collect()
        }
        "B_SPLINE_CURVE_WITH_KNOTS" => {
            let ctrl = list(&args[2]).iter().map(|p| f.vector(p)).collect();
            let c = BSpline { degree: number(&args[1]) as usize, knots: knots(&args[6], &args[7]), ctrl };
            let (a, b) = c.domain();
            shares().map(|t| c.eval(a + (b - a) * t)).collect()
        }
        _ => panic!("{kind}"),
    };
    let off = points[0].dist(ends[0]).max(points[POINTS].dist(ends[1]));
    (points, off)
}

/// The largest distance of points from the surface of a face, one next to the other.
fn off_the_surface(f: &Entities, surface: &Arg, points: &[V3]) -> f64 {
    let (kind, args) = f.at(surface);
    let worst = |distance: &dyn Fn(V3) -> f64| points.iter().map(|p| distance(*p).abs()).fold(0.0, f64::max);
    if kind == "B_SPLINE_SURFACE_WITH_KNOTS" {
        let ctrl = list(&args[3]).iter().map(|row| list(row).iter().map(|p| f.vector(p)).collect()).collect();
        let [du, dv] = [1, 2].map(|i| number(&args[i]) as usize);
        return off_a_spline(&BSplineSurface { du, dv, ku: knots(&args[8], &args[10]), kv: knots(&args[9], &args[11]), ctrl }, points);
    }
    let [o, _, _, z] = f.axes(&args[1]);
    // height along the axis and distance from it
    let place = |p: V3| ((p - o).dot(z), (p - o).cross(z).norm());
    let size = |i: usize| number(&args[i]);
    match kind {
        "PLANE" => worst(&|p| place(p).0),
        "CYLINDRICAL_SURFACE" => worst(&|p| place(p).1 - size(2)),
        "CONICAL_SURFACE" => worst(&|p| (place(p).1 - size(2)) * size(3).cos() - place(p).0 * size(3).sin()),
        "TOROIDAL_SURFACE" => worst(&|p| place(p).0.hypot(place(p).1 - size(2)) - size(3)),
        "SPHERICAL_SURFACE" => worst(&|p| p.dist(o) - size(2)),
        _ => panic!("{kind}"),
    }
}

fn off_a_spline(s: &BSplineSurface, points: &[V3]) -> f64 {
    let ranges = [&s.ku, &s.kv].map(|k| [k[0], k[k.len() - 1]]);
    let at = |q: [f64; 2]| s.eval(q[0], q[1]);
    let grid = |i: usize, n: usize| [0, 1].map(|k| ranges[k][0] + (ranges[k][1] - ranges[k][0]) * [i / (n + 1), i % (n + 1)][k] as f64 / n as f64);
    let nearest = |p: V3| (0..41 * 41).map(|i| grid(i, 40)).min_by(|a, b| at(*a).dist(p).total_cmp(&at(*b).dist(p))).unwrap();
    let mut q = nearest(points[0]);
    let mut worst: f64 = 0.0;
    for &p in points {
        let mut best = f64::MAX;
        // from the place of the last point, and if that leads elsewhere, from the nearest one
        for begin in [Some(q), None] {
            if best < 1e-9 {
                break;
            }
            let mut place = begin.unwrap_or_else(|| nearest(p));
            for _ in 0..30 {
                let here = at(place);
                if here.dist(p) < best {
                    (best, q) = (here.dist(p), place);
                }
                // one step after Newton in the tangent plane
                let slope = [0, 1].map(|k| {
                    let h = 1e-6 * (ranges[k][1] - ranges[k][0]);
                    let h = if place[k] + h > ranges[k][1] { -h } else { h };
                    let mut beside = place;
                    beside[k] += h;
                    (at(beside) - here) * (1.0 / h)
                });
                let [a, b, c] = [slope[0].dot(slope[0]), slope[0].dot(slope[1]), slope[1].dot(slope[1])];
                let [d, e] = slope.map(|v| v.dot(p - here));
                let det = a * c - b * b;
                if det <= 1e-12 * a * c {
                    break;
                }
                let next = [place[0] + (d * c - e * b) / det, place[1] + (e * a - d * b) / det];
                let next = [0, 1].map(|k| next[k].clamp(ranges[k][0], ranges[k][1]));
                if next == place {
                    break;
                }
                place = next;
            }
        }
        worst = worst.max(best);
    }
    worst
}

/// All lengths of a spec, `factor` times as large.
fn enlarge(v: &mut Value, factor: f64) {
    const NO_LENGTHS: [&str; 7] = ["teeth", "count", "starts", "ratio", "angle", "coef", "profile"];
    match v {
        Value::Object(map) => {
            for (key, v) in map.iter_mut() {
                if !NO_LENGTHS.iter().any(|n| key.contains(n)) {
                    enlarge(v, factor);
                }
            }
        }
        Value::Array(all) => all.iter_mut().for_each(|v| enlarge(v, factor)),
        Value::Number(n) => *v = (n.as_f64().unwrap() * factor).into(),
        _ => {}
    }
}

/// The largest distances between the edges in a file and their vertices and faces, by the kind of the surface and the curve.
fn distances(text: &str) -> Vec<(String, f64)> {
    let f = Entities::read(text);
    let mut worst: HashMap<String, f64> = HashMap::new();
    let mut note = |what: String, off: f64| {
        let w = worst.entry(what).or_default();
        *w = w.max(off);
    };
    for face in f.all("ADVANCED_FACE") {
        for bound in list(&face[1]) {
            for used in list(&f.at(&f.at(bound).1[1]).1[1]) {
                let edge = f.at(&f.at(used).1[3]).1;
                let (points, off) = along(&f, edge);
                let curve = f.at(&edge[3]).0;
                note(format!("vertex of {curve}"), off);
                note(format!("{curve} on {}", f.at(&face[2]).0), off_the_surface(&f, &face[2], &points));
            }
        }
    }
    let mut out: Vec<(String, f64)> = worst.into_iter().collect();
    out.sort_by(|a, b| b.1.total_cmp(&a.1));
    out
}

#[test]
fn edges_lie_on_their_faces_in_large_gears_too() {
    let dir = std::env::temp_dir().join(format!("gear-gen-large-files-{}", std::process::id()));
    std::fs::create_dir_all(&dir).unwrap();
    let found: Vec<String> = std::thread::scope(|s| {
        // as the examples are, with twisted teeth, and with spokes as thick as the gear and thinner
        let sets = AssemblyKind::ALL.into_iter().flat_map(|kind| [None, Some(false), Some(true)].map(|twist| (kind, twist, None)));
        let sets = sets.chain([(0.0, SpokePosition::Center), (4.0, SpokePosition::Center), (4.0, SpokePosition::Left), (4.0, SpokePosition::Right)].map(|spokes| (AssemblyKind::Single, None, Some(spokes))));
        let all: Vec<_> = sets
            .map(|(kind, twist, spokes)| {
                let dir = &dir;
                s.spawn(move || {
                    let mut spec = example(kind);
                    if let (Assembly::Single { gear }, Some((thickness, position))) = (&mut spec.assembly, spokes) {
                        gear.spokes = Spokes { enabled: true, thickness, position, ..Default::default() };
                    }
                    let mut spec = serde_json::to_value(spec).unwrap();
                    enlarge(&mut spec, 20.0);
                    let mut spec: GearSpec = serde_json::from_value(spec).unwrap();
                    if let Some(herringbone) = twist {
                        (spec.common.helix_angle, spec.common.herringbone) = (25.0, herringbone);
                    }
                    let name = format!("{} {twist:?} {spokes:?}", kind.key());
                    let m = build_model(&spec, Some(5.0)).unwrap_or_else(|e| panic!("{name}: {e}"));
                    let path = dir.join(format!("{name}.step"));
                    m.export(&path, Format::Step, false).unwrap();
                    (name, distances(&std::fs::read_to_string(&path).unwrap()))
                })
            })
            .collect();
        let all = all.into_iter().map(|t| t.join().unwrap());
        all.flat_map(|(name, worst)| worst.into_iter().take(3).map(move |(what, off)| format!("{off:.1e} {name}: {what}"))).collect()
    });
    std::fs::remove_dir_all(&dir).unwrap();
    println!("{}", found.join("\n"));
    let too_far: Vec<&String> = found.iter().filter(|t| t.split_once(' ').unwrap().0.parse::<f64>().unwrap() > 3e-8).collect();
    assert!(too_far.is_empty(), "{too_far:#?}");
}
