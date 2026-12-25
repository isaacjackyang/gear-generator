//! Triangulation of B-rep faces (watertight: faces share their edge polylines),
//! binary STL output and mesh measurements.

use crate::brep::*;
use crate::build::face_frame_2d;
use crate::geom::*;
use spade::{ConstrainedDelaunayTriangulation, Point2, Triangulation};
use std::collections::{BTreeSet, HashMap, VecDeque};
use std::io::{self, Write};

/// Triangles of one face.
#[derive(Clone, Debug, Default)]
pub struct FaceTris {
    pub pts: Vec<V3>,
    pub tris: Vec<[u32; 3]>,
}

/// Triangle mesh of a solid, grouped by face.
#[derive(Clone, Debug, Default)]
pub struct SolidMesh {
    pub faces: Vec<FaceTris>,
}

impl SolidMesh {
    pub fn triangles(&self) -> impl Iterator<Item = [V3; 3]> + '_ {
        self.faces.iter().flat_map(|f| {
            f.tris.iter().map(move |t| [f.pts[t[0] as usize], f.pts[t[1] as usize], f.pts[t[2] as usize]])
        })
    }
    pub fn triangle_count(&self) -> usize {
        self.faces.iter().map(|f| f.tris.len()).sum()
    }
    /// Volume by the divergence theorem (positive for outward normals).
    pub fn volume(&self) -> f64 {
        self.triangles().map(|[a, b, c]| a.dot(b.cross(c)) / 6.0).sum()
    }
    pub fn bbox(&self) -> (V3, V3) {
        let mut lo = v3(f64::MAX, f64::MAX, f64::MAX);
        let mut hi = v3(f64::MIN, f64::MIN, f64::MIN);
        for f in &self.faces {
            for p in &f.pts {
                lo = v3(lo.x.min(p.x), lo.y.min(p.y), lo.z.min(p.z));
                hi = v3(hi.x.max(p.x), hi.y.max(p.y), hi.z.max(p.z));
            }
        }
        (lo, hi)
    }
    /// Count of mesh edges not shared by exactly two triangles with opposite direction.
    pub fn open_edges(&self) -> usize {
        // no difference between the two zeros
        let key = |p: V3| [p.x, p.y, p.z].map(|v| (v + 0.0).to_bits());
        let mut ids: HashMap<[u64; 3], u32> = HashMap::new();
        let mut edges: HashMap<(u32, u32), i32> = HashMap::new();
        for [a, b, c] in self.triangles() {
            let mut id = |p: V3| {
                let n = ids.len() as u32;
                *ids.entry(key(p)).or_insert(n)
            };
            let (ia, ib, ic) = (id(a), id(b), id(c));
            for (u, v) in [(ia, ib), (ib, ic), (ic, ia)] {
                if u == v {
                    continue;
                }
                if u < v {
                    *edges.entry((u, v)).or_insert(0) += 1;
                } else {
                    *edges.entry((v, u)).or_insert(0) -= 1;
                }
            }
        }
        edges.values().filter(|&&c| c != 0).count()
    }
}

/// Triangulates a solid. The points move from the solid into the mesh, because both together would
/// take too much memory for gears with very many teeth; the exact geometry stays.
pub fn mesh_solid(s: &mut Solid) -> Result<SolidMesh, String> {
    let mut faces = Vec::with_capacity(s.faces.len());
    for fi in 0..s.faces.len() {
        let steiner = match &mut s.faces[fi].mesh {
            FaceMesh::Grid { g, flip } => {
                faces.push(mesh_grid(&std::mem::take(g), *flip));
                continue;
            }
            FaceMesh::Done(tris) => {
                faces.push(std::mem::take(tris));
                continue;
            }
            FaceMesh::Cyl { steiner, .. } => *steiner,
            FaceMesh::Planar => 0.0,
        };
        let f = &s.faces[fi];
        faces.push(mesh_cdt(s, f, steiner).map_err(|e| format!("face {fi}: {e}"))?);
    }
    for e in &mut s.edges {
        e.poly = Vec::new();
    }
    Ok(SolidMesh { faces })
}

fn mesh_grid(g: &[Vec<V3>], flip: bool) -> FaceTris {
    let ni = g.len();
    let nj = g[0].len();
    let mut pts: Vec<V3> = Vec::with_capacity(ni * nj);
    for row in g {
        pts.extend_from_slice(row);
    }
    let id = |i: usize, j: usize| (i * nj + j) as u32;
    let length = |a: u32, b: u32| pts[a as usize].dist(pts[b as usize]);
    let mut tris = Vec::with_capacity(2 * (ni - 1) * (nj - 1));
    let mut push = |a: u32, b: u32, c: u32| {
        let (pa, pb, pc) = (pts[a as usize], pts[b as usize], pts[c as usize]);
        // without two equal points even a triangle without an area is needed between its neighbors
        if pa == pb || pb == pc || pc == pa {
            return;
        }
        if flip { tris.push([a, c, b]) } else { tris.push([a, b, c]) }
    };
    for i in 0..ni - 1 {
        for j in 0..nj - 1 {
            let (a, b, c, d) = (id(i, j), id(i + 1, j), id(i + 1, j + 1), id(i, j + 1));
            // on a twisted surface the shorter diagonal stays closer to it
            if length(a, c) <= length(b, d) * (1.0 + 1e-9) {
                push(a, b, c);
                push(a, c, d);
            } else {
                push(a, b, d);
                push(b, c, d);
            }
        }
    }
    FaceTris { pts, tris }
}

pub fn point_in_poly(p: (f64, f64), poly: &[(f64, f64)]) -> bool {
    let mut inside = false;
    let n = poly.len();
    let mut j = n - 1;
    for i in 0..n {
        let (xi, yi) = poly[i];
        let (xj, yj) = poly[j];
        if (yi > p.1) != (yj > p.1) && p.0 < (xj - xi) * (p.1 - yi) / (yj - yi) + xi {
            inside = !inside;
        }
        j = i;
    }
    inside
}

type Cdt = ConstrainedDelaunayTriangulation<Point2<f64>>;

/// Triangulation of different points with given borders. The order of the points stays.
fn triangulated(points: Vec<Point2<f64>>, borders: Vec<[usize; 2]>, sorted: bool) -> Result<Cdt, String> {
    let (count, mut overlaps) = (points.len(), false);
    let cdt = if sorted {
        Cdt::try_bulk_load_cdt(points, borders, |_| overlaps = true).map_err(|e| format!("CDT: {e:?}"))?
    } else {
        let mut cdt = Cdt::new();
        let handles: Result<Vec<_>, _> = points.into_iter().map(|p| cdt.insert(p)).collect();
        let handles = handles.map_err(|e| format!("CDT: {e:?}"))?;
        for [a, b] in borders {
            overlaps |= cdt.try_add_constraint(handles[a], handles[b]).is_empty();
        }
        cdt
    };
    if overlaps || cdt.num_vertices() != count { Err("CDT: overlapping boundary".into()) } else { Ok(cdt) }
}

/// Steiner points of cylinders with holes: they keep the triangles small so that they hug the surface.
fn points_between(loops: &[Vec<(f64, f64)>], steiner: f64) -> Vec<(f64, f64)> {
    let mut steiner_pts: Vec<(f64, f64)> = Vec::new();
    if steiner > 0.0 {
        let (mut x0, mut y0, mut x1, mut y1) = (f64::MAX, f64::MAX, f64::MIN, f64::MIN);
        for &(x, y) in &loops[0] {
            x0 = x0.min(x);
            y0 = y0.min(y);
            x1 = x1.max(x);
            y1 = y1.max(y);
        }
        let nx = ((x1 - x0) / steiner).ceil().max(1.0) as usize;
        let ny = ((y1 - y0) / steiner).ceil().max(1.0) as usize;
        let hx = (x1 - x0) / nx as f64;
        let hy = (y1 - y0) / ny as f64;
        let all: Vec<(f64, f64)> = loops.iter().flatten().cloned().collect();
        let min_d2 = (0.6 * hx.min(hy)).powi(2);
        // only rows next to the points of a hole: elsewhere the triangles between the ends of the cylinder run
        // along it, however long it is
        let mut rows = BTreeSet::new();
        let row = |y: f64| ((y - y0) / hy).clamp(1.0, ny as f64) as usize;
        // or of a notch in one of its ends
        let notch = loops[0].iter().filter(|p| (p.1 - y0).min(y1 - p.1) > 1e-6 * (y1 - y0));
        for p in loops[1..].iter().flatten().chain(notch) {
            rows.extend((row(p.1 - 4.0 * hy)..=row(p.1 + 4.0 * hy)).filter(|iy| *iy < ny));
        }
        for ix in 1..nx {
            for &iy in &rows {
                let p = (x0 + hx * ix as f64, y0 + hy * iy as f64);
                if !point_in_poly(p, &loops[0]) {
                    continue;
                }
                if loops[1..].iter().any(|h| point_in_poly(p, h)) {
                    continue;
                }
                if all.iter().any(|q| (q.0 - p.0).powi(2) + (q.1 - p.1).powi(2) < min_d2) {
                    continue;
                }
                steiner_pts.push(p);
            }
        }
    }
    steiner_pts
}

/// How many points the mesh of a face needs besides those of its edges.
pub fn count_between(s: &Solid, f: &Face) -> usize {
    match f.mesh {
        FaceMesh::Cyl { steiner, .. } if steiner > 0.0 => {
            let loops: Vec<_> = f.loops.iter().map(|l| face_frame_2d(f, &s.loop_poly(l))).collect();
            points_between(&loops, steiner).len()
        }
        _ => 0,
    }
}

fn mesh_cdt(s: &Solid, f: &Face, steiner: f64) -> Result<FaceTris, String> {
    let mut pts3: Vec<V3> = Vec::new();
    let mut loops2: Vec<Vec<(f64, f64)>> = Vec::new();
    let mut loop_ranges = Vec::new();
    for lp in &f.loops {
        let poly = s.loop_poly(lp);
        let p2 = face_frame_2d(f, &poly);
        loop_ranges.push((pts3.len(), poly.len()));
        pts3.extend_from_slice(&poly);
        loops2.push(p2);
    }
    let steiner_pts = points_between(&loops2, steiner);
    let all2: Vec<(f64, f64)> = loops2.iter().flatten().cloned().chain(steiner_pts.iter().cloned()).collect();
    // points at the same place count as one, the first of them
    let (mut points, mut handle_to_idx) = (Vec::with_capacity(all2.len()), Vec::with_capacity(all2.len()));
    let mut places = HashMap::with_capacity(all2.len());
    let handles: Vec<usize> = (0u32..)
        .zip(&all2)
        .map(|(i, &(x, y))| {
            // no difference between the two zeros
            let (x, y) = (x + 0.0, y + 0.0);
            *places.entry((x.to_bits(), y.to_bits())).or_insert_with(|| {
                points.push(Point2::new(x, y));
                handle_to_idx.push(i);
                points.len() - 1
            })
        })
        .collect();
    let borders = loop_ranges.iter().flat_map(|&(start, len)| (0..len).map(move |k| [start + k, start + (k + 1) % len]));
    let borders: Vec<[usize; 2]> = borders.map(|ends| ends.map(|i| handles[i])).filter(|[a, b]| a != b).collect();
    // on large circles the points have to be sorted first, others are faster one after the other
    let is_circle = |l: &&Vec<OEdge>| l.iter().all(|(e, _)| matches!(s.edges[*e].curve, Curve::Circle { .. }));
    let round: usize = f.loops.iter().filter(is_circle).flatten().map(|(e, _)| s.edges[*e].poly.len()).sum();
    let cdt = triangulated(points, borders, 2 * round > all2.len())?;
    // classify faces by constraint-crossing parity (0-1 BFS from the outside)
    let nf = cdt.num_all_faces();
    let mut depth = vec![u32::MAX; nf];
    let mut dq: VecDeque<usize> = VecDeque::new();
    for face in cdt.inner_faces() {
        let fi = face.fix().index();
        for e in face.adjacent_edges() {
            if e.rev().face().is_outer() {
                let d = if cdt.is_constraint_edge(e.as_undirected().fix()) { 1 } else { 0 };
                if d < depth[fi] {
                    depth[fi] = d;
                    dq.push_back(fi);
                }
            }
        }
    }
    let faces: Vec<_> = cdt.inner_faces().map(|f| f.fix()).collect();
    let mut by_index = vec![None; nf];
    for fh in &faces {
        by_index[fh.index()] = Some(*fh);
    }
    while let Some(fi) = dq.pop_front() {
        let Some(fh) = by_index[fi] else { continue };
        let face = cdt.face(fh);
        for e in face.adjacent_edges() {
            let nb = e.rev().face();
            let Some(nbi) = nb.as_inner() else { continue };
            let ni = nbi.fix().index();
            let c = cdt.is_constraint_edge(e.as_undirected().fix());
            let d = depth[fi] + if c { 1 } else { 0 };
            if d < depth[ni] {
                depth[ni] = d;
                if c { dq.push_back(ni) } else { dq.push_front(ni) }
            }
        }
    }
    // collect
    let mut pts: Vec<V3> = pts3;
    // 3D positions of steiner points
    let base = pts.len();
    if !steiner_pts.is_empty() {
        if let (Surface::Cylinder { origin, axis, xdir, radius }, FaceMesh::Cyl { theta0, .. }) = (&f.surface, &f.mesh) {
            let ydir = axis.cross(*xdir);
            let sign = if f.same_sense { 1.0 } else { -1.0 };
            for &(u, v) in &steiner_pts {
                let th = theta0 + sign * u / radius;
                pts.push(*origin + *xdir * (radius * th.cos()) + ydir * (radius * th.sin()) + *axis * v);
            }
        }
    }
    debug_assert_eq!(pts.len(), base + steiner_pts.len());
    let mut tris = Vec::new();
    for fh in faces {
        if depth[fh.index()] % 2 == 0 {
            continue;
        }
        let face = cdt.face(fh);
        let vs = face.vertices();
        // always counter-clockwise, however small the triangle is
        tris.push(vs.map(|v| handle_to_idx[v.fix().index()]));
    }
    Ok(FaceTris { pts, tris })
}

/// Writes a binary STL file of several meshes, each at its place.
pub fn write_stl(out: &mut dyn Write, meshes: &[(&SolidMesh, Placement)], name: &str) -> io::Result<()> {
    let count: usize = meshes.iter().map(|m| m.0.triangle_count()).sum();
    let count = u32::try_from(count).map_err(|_| io::Error::other("too many triangles for an STL file"))?;
    // must not start with "solid", which marks a text file
    let mut header = format!("gear-gen {name}").into_bytes();
    header.resize(80, b' ');
    out.write_all(&header)?;
    out.write_all(&count.to_le_bytes())?;
    for (mesh, place) in meshes {
        let to_place = place.mover();
        for t in mesh.triangles() {
            let [a, b, c] = t.map(&to_place);
            let normal = (b - a).cross(c - a).normalized();
            let mut record = [0u8; 50];
            let values = [normal, a, b, c].into_iter().flat_map(|v| [v.x, v.y, v.z]);
            for (bytes, v) in record.chunks_exact_mut(4).zip(values) {
                bytes.copy_from_slice(&(v as f32).to_le_bytes());
            }
            out.write_all(&record)?;
        }
    }
    Ok(())
}
