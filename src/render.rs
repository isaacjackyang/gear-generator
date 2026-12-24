//! Software 3D renderer (multi-threaded z-buffer rasterizer, no GPU needed).
//! Smooth shading inside every B-rep face, feature edges drawn on top.
//! Used by the GUI preview and by the `render` CLI command / MCP tool.

use crate::brep::Surface;
use crate::geom::V3;
use crate::model::Model;
use crate::params::AssemblyKind;
use std::collections::HashMap;

#[derive(Clone, Copy)]
struct Tri {
    p: [[f32; 3]; 3],
    n: [[f32; 3]; 3],
    color: [f32; 3],
}

pub struct Scene {
    tris: Vec<Tri>,
    edges: Vec<[[f32; 3]; 2]>,
    center: [f32; 3],
    pub radius: f32,
    /// Views in which people know this kind of set.
    look: Look,
}

/// From where a set is looked at.
#[derive(Clone, Copy, PartialEq)]
enum Look {
    /// Axis horizontal, the left side in front.
    Left,
    /// The same with the right side in front, where bevel gears have their teeth.
    Right,
    /// Axis upright: the disc of a roller cam lies on a table, with the cam in front of its axis.
    Upright,
}

fn f3(v: V3) -> [f32; 3] {
    [v.x as f32, v.y as f32, v.z as f32]
}

pub(crate) fn dot(a: [f32; 3], b: [f32; 3]) -> f32 {
    a[0] * b[0] + a[1] * b[1] + a[2] * b[2]
}

fn sub(a: [f32; 3], b: [f32; 3]) -> [f32; 3] {
    [a[0] - b[0], a[1] - b[1], a[2] - b[2]]
}

fn cross(a: [f32; 3], b: [f32; 3]) -> [f32; 3] {
    [a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0]]
}

fn norm(a: [f32; 3]) -> [f32; 3] {
    let l = dot(a, a).sqrt();
    if l > 0.0 { [a[0] / l, a[1] / l, a[2] / l] } else { [0.0, 0.0, 1.0] }
}

/// Display color of a part.
pub fn part_color(name: &str, n_parts: usize) -> [f32; 3] {
    if ["ring", "disc", "circular_spline"].contains(&name) || name.starts_with("bearing_outer") {
        [0.62, 0.66, 0.70]
    } else if name.starts_with("bearing_inner") {
        [0.74, 0.77, 0.80]
    } else if name.starts_with("ball") {
        [0.88, 0.90, 0.92]
    } else if name == "carrier" {
        [0.45, 0.68, 0.52]
    } else if ["planet", "roller", "flexspline"].iter().any(|n| name.starts_with(n))
        || name == "rack"
        || name == "wheel"
        || (name == "gear" && n_parts > 1)
    {
        [0.93, 0.60, 0.25]
    } else {
        [0.33, 0.56, 0.84]
    }
}

impl Scene {
    pub fn from_model(m: &Model) -> Scene {
        let mut tris = Vec::new();
        let mut edges = Vec::new();
        let pieces = m.pieces();
        for part in &pieces {
            let color = part_color(&part.name, pieces.len());
            let pl = &part.place;
            // edges of the first of their two triangles, with its face and its unit normal
            let mut open: HashMap<([u64; 3], [u64; 3]), (usize, [f32; 3])> = HashMap::new();
            let place = pl.mover();
            let key = |v: V3| [v.x.to_bits(), v.y.to_bits(), v.z.to_bits()];
            for (fi, f) in part.mesh.faces.iter().enumerate() {
                let face = &part.solid.faces[fi];
                let round = if let Surface::Cylinder { origin, axis, .. } = &face.surface { Some((*origin, *axis)) } else { None };
                let mut vn = vec![V3::default(); f.pts.len()];
                let mut tn = Vec::with_capacity(f.tris.len());
                for t in &f.tris {
                    let [a, b, c] = t.map(|i| f.pts[i as usize]);
                    let n = (b - a).cross(c - a);
                    for &i in t {
                        vn[i as usize] = vn[i as usize] + n;
                    }
                    tn.push(n.normalized());
                }
                // long triangles around a cylinder would leave streaks
                if let Some((origin, axis)) = round {
                    for (n, p) in vn.iter_mut().zip(&f.pts) {
                        let out = *p - origin;
                        let out = out - axis * out.dot(axis);
                        *n = if face.same_sense { out } else { out * -1.0 };
                    }
                }
                for (t, n) in f.tris.iter().zip(&tn) {
                    let p = t.map(|i| f3(place(f.pts[i as usize])));
                    let nn = t.map(|i| f3(pl.apply_dir(vn[i as usize].normalized())));
                    tris.push(Tri { p, n: nn, color });
                    for k in 0..3 {
                        let (a, b) = (f.pts[t[k] as usize], f.pts[t[(k + 1) % 3] as usize]);
                        let (ka, kb) = (key(a), key(b));
                        let edge = if ka < kb { (ka, kb) } else { (kb, ka) };
                        match open.remove(&edge) {
                            None => {
                                open.insert(edge, (fi, f3(*n)));
                            }
                            // a visible edge between two faces
                            Some((other, m)) if other != fi && dot(m, f3(*n)) < 0.93 => {
                                edges.push([f3(place(a)), f3(place(b))]);
                            }
                            Some(_) => {}
                        }
                    }
                }
            }
        }
        let mut lo = [f32::MAX; 3];
        let mut hi = [f32::MIN; 3];
        for t in &tris {
            for p in &t.p {
                for k in 0..3 {
                    lo[k] = lo[k].min(p[k]);
                    hi[k] = hi[k].max(p[k]);
                }
            }
        }
        if tris.is_empty() {
            lo = [-1.0; 3];
            hi = [1.0; 3];
        }
        let center = [(lo[0] + hi[0]) / 2.0, (lo[1] + hi[1]) / 2.0, (lo[2] + hi[2]) / 2.0];
        let radius = (dot(sub(hi, lo), sub(hi, lo)).sqrt() / 2.0).max(1e-3);
        let look = match m.spec.assembly.kind() {
            AssemblyKind::Bevel => Look::Right,
            AssemblyKind::RollerCam => Look::Upright,
            _ => Look::Left,
        };
        Scene { tris, edges, center, radius, look }
    }

    /// Camera of a named view direction.
    pub fn camera(&self, view: View) -> Camera {
        if self.look == Look::Upright {
            let (yaw, pitch) = match view {
                View::Iso => (212.0, 38.0),
                View::IsoBack => (32.0, 38.0),
                View::Left => (0.0, -90.0),
                View::Right => (180.0, 90.0),
                View::Side => (180.0, 0.0),
            };
            return Camera { upright: true, ..Camera::looking(yaw, pitch) };
        }
        match view {
            // from the upper left or from the upper right
            View::Iso | View::IsoBack if (view == View::Iso) == (self.look == Look::Right) => Camera::looking(140.0, 24.0),
            View::Iso | View::IsoBack => Camera::default(),
            View::Left => Camera::looking(0.0, 0.0),
            View::Right => Camera::looking(180.0, 0.0),
            View::Side => Camera::looking(90.0, 0.0),
        }
    }

    pub fn triangle_count(&self) -> usize {
        self.tris.len()
    }
}

/// Orbit camera. The gear axis (Z) lies horizontally on screen and +X points up, so the
/// left hub (-Z side) is on the left, like in the section drawing. Roller cams have an upright Z axis.
#[derive(Clone, Copy, PartialEq, Debug)]
pub struct Camera {
    /// Whether the Z axis points up.
    pub upright: bool,
    /// 0 = looking at the left end (from -Z), 90 deg = from the side, 180 deg = right end. With an upright
    /// axis: 0 = from +X, 90 deg = from +Y.
    pub yaw: f32,
    /// Height of the viewer above the horizontal plane.
    pub pitch: f32,
    /// Scale relative to a view that shows the bounding sphere.
    pub zoom: f32,
    /// View-plane offset [mm].
    pub pan: [f32; 2],
}

impl Default for Camera {
    fn default() -> Self {
        Camera::looking(40.0, 24.0)
    }
}

impl Camera {
    fn looking(yaw_deg: f32, pitch_deg: f32) -> Self {
        Camera { upright: false, yaw: yaw_deg.to_radians(), pitch: pitch_deg.to_radians(), zoom: 1.0, pan: [0.0, 0.0] }
    }
    /// (right, up, toward-viewer) basis.
    pub fn basis(&self) -> ([f32; 3], [f32; 3], [f32; 3]) {
        let (sy, cy) = self.yaw.sin_cos();
        let (sp, cp) = self.pitch.sin_cos();
        let (d, right) = if self.upright {
            ([cp * cy, cp * sy, sp], [-sy, cy, 0.0])
        } else {
            ([sp, cp * sy, -cp * cy], [0.0, cy, sy])
        };
        (right, cross(d, right), d)
    }
}

/// Named view directions for the command line and the MCP server.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, serde::Serialize, serde::Deserialize, schemars::JsonSchema, clap::ValueEnum)]
#[serde(rename_all = "snake_case")]
pub enum View {
    /// Perspective-free 3D view from the upper left; bevel gears from the upper right, where their teeth
    /// are; roller cams from above with the cam in front.
    #[default]
    Iso,
    /// The same from the other end, for example of the output side of a strain wave gear.
    IsoBack,
    /// Left end face, looking along the axis from -Z.
    Left,
    /// Right end face, looking along the axis from +Z.
    Right,
    /// From the side: axis horizontal, left hub on the left. Roller cams: the disc lies flat behind the
    /// cam, whose left end is on the left.
    Side,
}

impl Scene {
    /// Same view direction, with zoom and pan chosen so that the model fills a `w x h` picture.
    pub fn fitted(&self, cam: Camera, w: f32, h: f32) -> Camera {
        let (right, up, _) = cam.basis();
        let (mut lo, mut hi) = ([f32::MAX; 2], [f32::MIN; 2]);
        for t in &self.tris {
            for p in &t.p {
                let v = sub(*p, self.center);
                for (k, a) in [right, up].into_iter().enumerate() {
                    let q = dot(v, a);
                    lo[k] = lo[k].min(q);
                    hi[k] = hi[k].max(q);
                }
            }
        }
        if self.tris.is_empty() {
            return cam;
        }
        let s = (w / (hi[0] - lo[0]).max(1e-6)).min(h / (hi[1] - lo[1]).max(1e-6)) * 0.86;
        Camera { zoom: s * 2.2 * self.radius / w.min(h), pan: [(lo[0] + hi[0]) / 2.0, (lo[1] + hi[1]) / 2.0], ..cam }
    }
}

struct Proj {
    x: [f32; 3],
    y: [f32; 3],
    z: [f32; 3],
    c: [[f32; 3]; 3],
    area: f32,
    y0: i32,
    y1: i32,
}

impl Proj {
    /// First and last pixel that the triangle can cover in a row at the height `y`, with a bit of room.
    fn span(&self, y: f32) -> [i32; 2] {
        let (mut from, mut to) = (f32::MAX, f32::MIN);
        for i in 0..3 {
            let (a, b) = (i, (i + 1) % 3);
            let (ya, yb) = (self.y[a] - y, self.y[b] - y);
            // the pixels at the ends reach a bit further than their centers
            if ya.min(yb) > 1.0 || ya.max(yb) < -1.0 {
                continue;
            }
            for t in [-1.0, 1.0].map(|d| if ya == yb { 0.5 + 0.5 * d } else { ((ya - d) / (ya - yb)).clamp(0.0, 1.0) }) {
                let x = self.x[a] + (self.x[b] - self.x[a]) * t;
                (from, to) = (from.min(x), to.max(x));
            }
        }
        // far too large numbers are cut off
        [from.floor() as i32, to.ceil() as i32]
    }
}

/// Renders the scene into an RGB image (row-major, `w * h` pixels).
pub fn render(scene: &Scene, cam: &Camera, w: usize, h: usize, ss: f32, edges: bool, dark: bool) -> Vec<[u8; 3]> {
    let (right, up, d) = cam.basis();
    let s = cam.zoom * (w.min(h) as f32) / (2.2 * scene.radius);
    let (cx, cy) = (w as f32 / 2.0, h as f32 / 2.0);
    let c = scene.center;
    let proj = |p: [f32; 3]| -> (f32, f32, f32) {
        let v = sub(p, c);
        (cx + (dot(v, right) - cam.pan[0]) * s, cy - (dot(v, up) - cam.pan[1]) * s, dot(v, d))
    };
    // lights in view space (x right, y up, z toward the viewer)
    let key_l = norm([-0.35, 0.55, 0.75]);
    let half = norm([key_l[0], key_l[1], key_l[2] + 1.0]);
    let shade = |n: [f32; 3], col: [f32; 3]| -> [f32; 3] {
        let nv = [dot(n, right), dot(n, up), dot(n, d)];
        let nv = if nv[2] < 0.0 { [nv[0], nv[1], -nv[2] * 0.2] } else { nv };
        let diff = dot(nv, key_l).max(0.0);
        let fill = nv[2].max(0.0);
        let spec = dot(nv, half).max(0.0).powi(48) * 0.35;
        let k = 0.24 + 0.58 * diff + 0.22 * fill;
        [col[0] * k + spec, col[1] * k + spec, col[2] * k + spec]
    };
    let w_i = w as i32;
    let h_i = h as i32;
    let mut projs: Vec<Proj> = Vec::with_capacity(scene.tris.len() / 2);
    for t in &scene.tris {
        let a = proj(t.p[0]);
        let b = proj(t.p[1]);
        let cc = proj(t.p[2]);
        // screen y points down: front faces have negative signed area
        let area = (b.0 - a.0) * (cc.1 - a.1) - (cc.0 - a.0) * (b.1 - a.1);
        if area >= 0.0 {
            continue;
        }
        let xs = [a.0, b.0, cc.0];
        let ys = [a.1, b.1, cc.1];
        let minx = xs[0].min(xs[1]).min(xs[2]);
        let maxx = xs[0].max(xs[1]).max(xs[2]);
        let miny = ys[0].min(ys[1]).min(ys[2]);
        let maxy = ys[0].max(ys[1]).max(ys[2]);
        if maxx < 0.0 || minx >= w as f32 || maxy < 0.0 || miny >= h as f32 {
            continue;
        }
        projs.push(Proj {
            x: xs,
            y: ys,
            z: [a.2, b.2, cc.2],
            c: [shade(t.n[0], t.color), shade(t.n[1], t.color), shade(t.n[2], t.color)],
            area,
            y0: (miny.floor() as i32).max(0),
            y1: (maxy.ceil() as i32).min(h_i - 1),
        });
    }

    let (top, bot) = if dark { ([0.24, 0.25, 0.27], [0.13, 0.14, 0.15]) } else { ([0.95, 0.96, 0.97], [0.80, 0.83, 0.87]) };
    let mut color = vec![[0f32; 3]; w * h];
    let mut zbuf = vec![f32::MIN; w * h];
    for y in 0..h {
        let t = y as f32 / h.max(1) as f32;
        let bg = [top[0] + (bot[0] - top[0]) * t, top[1] + (bot[1] - top[1]) * t, top[2] + (bot[2] - top[2]) * t];
        color[y * w..(y + 1) * w].fill(bg);
    }

    let threads = std::thread::available_parallelism().map(|n| n.get()).unwrap_or(4).clamp(1, 16);
    let band = h.div_ceil(threads).max(1);
    std::thread::scope(|sc| {
        for (bi, (cband, zband)) in color.chunks_mut(band * w).zip(zbuf.chunks_mut(band * w)).enumerate() {
            let projs = &projs;
            sc.spawn(move || {
                let y_lo = (bi * band) as i32;
                let y_hi = y_lo + (cband.len() / w) as i32 - 1;
                for p in projs.iter() {
                    if p.y1 < y_lo || p.y0 > y_hi {
                        continue;
                    }
                    let x0 = (p.x[0].min(p.x[1]).min(p.x[2]).floor() as i32).max(0);
                    let x1 = (p.x[0].max(p.x[1]).max(p.x[2]).ceil() as i32).min(w_i - 1);
                    let inv = 1.0 / p.area;
                    for py in p.y0.max(y_lo)..=p.y1.min(y_hi) {
                        let fy = py as f32 + 0.5;
                        let row = (py - y_lo) as usize * w;
                        // long slanted triangles fill only little of their frame
                        let [from, to] = p.span(fy);
                        for px in x0.max(from)..=x1.min(to) {
                            let fx = px as f32 + 0.5;
                            let w0 = ((p.x[2] - p.x[1]) * (fy - p.y[1]) - (fx - p.x[1]) * (p.y[2] - p.y[1])) * inv;
                            let w1 = ((p.x[0] - p.x[2]) * (fy - p.y[2]) - (fx - p.x[2]) * (p.y[0] - p.y[2])) * inv;
                            let w2 = 1.0 - w0 - w1;
                            if w0 < -1e-6 || w1 < -1e-6 || w2 < -1e-6 {
                                continue;
                            }
                            let z = w0 * p.z[0] + w1 * p.z[1] + w2 * p.z[2];
                            let i = row + px as usize;
                            if z > zband[i] {
                                zband[i] = z;
                                cband[i] = [
                                    w0 * p.c[0][0] + w1 * p.c[1][0] + w2 * p.c[2][0],
                                    w0 * p.c[0][1] + w1 * p.c[1][1] + w2 * p.c[2][1],
                                    w0 * p.c[0][2] + w1 * p.c[1][2] + w2 * p.c[2][2],
                                ];
                            }
                        }
                    }
                }
            });
        }
    });

    if edges {
        let ink = if dark { [0.92, 0.93, 0.95] } else { [0.10, 0.11, 0.13] };
        let alpha = 0.75;
        let bias = 2.5 * ss / s + scene.radius * 2e-4;
        let width = if ss >= 2.0 { 2 } else { 1 };
        for e in &scene.edges {
            let a = proj(e[0]);
            let b = proj(e[1]);
            let n = ((b.0 - a.0).abs().max((b.1 - a.1).abs()).ceil() as usize).clamp(1, 4096);
            let steep = (b.1 - a.1).abs() > (b.0 - a.0).abs();
            for k in 0..=n {
                let t = k as f32 / n as f32;
                let x = a.0 + (b.0 - a.0) * t;
                let y = a.1 + (b.1 - a.1) * t;
                let z = a.2 + (b.2 - a.2) * t;
                for o in 0..width {
                    let (xi, yi) = if steep { (x as i32 + o, y as i32) } else { (x as i32, y as i32 + o) };
                    if xi < 0 || yi < 0 || xi >= w_i || yi >= h_i {
                        continue;
                    }
                    let i = yi as usize * w + xi as usize;
                    if z + bias >= zbuf[i] && zbuf[i] > f32::MIN {
                        let c = &mut color[i];
                        for ch in 0..3 {
                            c[ch] = c[ch] * (1.0 - alpha) + ink[ch] * alpha;
                        }
                    }
                }
            }
        }
    }

    color
        .iter()
        .map(|c| {
            let q = |v: f32| (v.clamp(0.0, 1.0).powf(1.0 / 1.15) * 255.0 + 0.5) as u8;
            [q(c[0]), q(c[1]), q(c[2])]
        })
        .collect()
}

/// Renders with 2x2 supersampling and averages down to `w x h`.
pub fn render_aa(scene: &Scene, cam: &Camera, w: usize, h: usize, edges: bool, dark: bool) -> Vec<[u8; 3]> {
    let big = render(scene, cam, 2 * w, 2 * h, 2.0, edges, dark);
    let mut out = Vec::with_capacity(w * h);
    for y in 0..h {
        for x in 0..w {
            let mut acc = [0u32; 3];
            for (dx, dy) in [(0, 0), (1, 0), (0, 1), (1, 1)] {
                let p = big[(2 * y + dy) * 2 * w + 2 * x + dx];
                for k in 0..3 {
                    acc[k] += p[k] as u32;
                }
            }
            out.push([(acc[0] / 4) as u8, (acc[1] / 4) as u8, (acc[2] / 4) as u8]);
        }
    }
    out
}

/// PNG encoding of an 8-bit RGB or RGBA image.
pub fn encode_png(w: usize, h: usize, data: &[u8], rgba: bool) -> Result<Vec<u8>, String> {
    let mut buf = Vec::new();
    {
        let mut enc = png::Encoder::new(&mut buf, w as u32, h as u32);
        enc.set_color(if rgba { png::ColorType::Rgba } else { png::ColorType::Rgb });
        enc.set_depth(png::BitDepth::Eight);
        let mut wr = enc.write_header().map_err(|e| e.to_string())?;
        wr.write_image_data(data).map_err(|e| e.to_string())?;
    }
    Ok(buf)
}

/// Renders a model to PNG bytes.
pub fn render_png(model: &Model, view: View, w: usize, h: usize, edges: bool) -> Result<Vec<u8>, String> {
    let (w, h) = (w.clamp(64, 4096), h.clamp(64, 4096));
    let scene = Scene::from_model(model);
    let cam = scene.fitted(scene.camera(view), w as f32, h as f32);
    let px = render_aa(&scene, &cam, w, h, edges, false);
    encode_png(w, h, px.as_flattened(), false)
}
