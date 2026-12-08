//! A small 2-D triangle mesher for annular sectors (pure Rust, no external mesh generator).
//!
//! 1. The region boundaries are given as straight lines and circular arcs. Shared pieces are
//!    found and split where other curves end on them, so each boundary is discretised once.
//! 2. Lines are divided by a radial size field h(r), arcs uniformly at h(r) (or a fixed count).
//! 3. Interior points are seeded on staggered rings (equilateral pattern of the local size) and
//!    dropped near the boundary.
//! 4. A constrained Delaunay triangulation (spade) joins everything; triangles are grouped into
//!    the pieces cut out by the boundaries and each piece is given a region by a point test.
//! 5. A few rounds of Laplacian smoothing and re-triangulation improve the element shapes.
//!
//! Units are those of the input (MagCraft uses mm here).
use std::collections::{HashMap, HashSet};

use spade::{ConstrainedDelaunayTriangulation, Point2, Triangulation};

use crate::{Error, Result, PI};

pub type P2 = [f64; 2];

#[derive(Debug, Clone, Copy)]
pub enum Curve {
    Line(P2, P2),
    /// radius, start angle, end angle (rad, a1 > a0)
    Arc(f64, f64, f64),
}

/// h(r) = min(hmax, h0 + growth |r - r0|)
#[derive(Debug, Clone, Copy)]
pub struct SizeField {
    pub r0: f64,
    pub h0: f64,
    pub hmax: f64,
    pub growth: f64,
}

impl SizeField {
    #[inline]
    pub fn h(&self, r: f64) -> f64 {
        (self.h0 + self.growth * (r - self.r0).abs()).min(self.hmax).max(1e-6)
    }
}

pub struct MeshInput<'a> {
    pub curves: Vec<Curve>,
    /// arcs (radius) whose whole span gets exactly this number of uniform segments
    pub fixed_arcs: Vec<(f64, usize)>,
    /// domain: annular sector r_in..r_out, angle 0..ang (ang = 2 pi: full ring)
    pub r_in: f64,
    pub r_out: f64,
    pub ang: f64,
    pub size: SizeField,
    /// region index of a point, None = outside the domain
    pub classify: &'a dyn Fn(f64, f64) -> Option<usize>,
    pub smoothing_rounds: usize,
}

pub struct RawMesh {
    pub nodes: Vec<P2>,
    pub tris: Vec<[usize; 3]>, // counter-clockwise
    pub region_of: Vec<usize>,
    pub boundary_nodes: usize,
}

// ------------------------------------------------------------------ point set with snapping
struct PointSet {
    pts: Vec<P2>,
    grid: HashMap<(i64, i64), Vec<usize>>,
    eps: f64,
}

impl PointSet {
    fn new(eps: f64) -> Self {
        Self { pts: Vec::new(), grid: HashMap::new(), eps }
    }
    fn key(&self, p: P2) -> (i64, i64) {
        ((p[0] / (self.eps * 4.0)).floor() as i64, (p[1] / (self.eps * 4.0)).floor() as i64)
    }
    fn find(&self, p: P2) -> Option<usize> {
        let (kx, ky) = self.key(p);
        for dx in -1..=1 {
            for dy in -1..=1 {
                if let Some(v) = self.grid.get(&(kx + dx, ky + dy)) {
                    for &i in v {
                        let q = self.pts[i];
                        if (q[0] - p[0]).abs() <= self.eps && (q[1] - p[1]).abs() <= self.eps {
                            return Some(i);
                        }
                    }
                }
            }
        }
        None
    }
    fn add(&mut self, p: P2) -> usize {
        if let Some(i) = self.find(p) {
            return i;
        }
        let i = self.pts.len();
        self.pts.push(p);
        let k = self.key(p);
        self.grid.entry(k).or_default().push(i);
        i
    }
}

#[inline]
fn sub(a: P2, b: P2) -> P2 {
    [a[0] - b[0], a[1] - b[1]]
}
#[inline]
fn dot(a: P2, b: P2) -> f64 {
    a[0] * b[0] + a[1] * b[1]
}
#[inline]
fn cross(a: P2, b: P2) -> f64 {
    a[0] * b[1] - a[1] * b[0]
}
#[inline]
fn norm(a: P2) -> f64 {
    a[0].hypot(a[1])
}
#[inline]
fn orient(a: P2, b: P2, c: P2) -> f64 {
    cross(sub(b, a), sub(c, a))
}

fn seg_dist(p: P2, a: P2, b: P2) -> f64 {
    let ab = sub(b, a);
    let l2 = dot(ab, ab);
    let t = if l2 > 0.0 { (dot(sub(p, a), ab) / l2).clamp(0.0, 1.0) } else { 0.0 };
    norm(sub(p, [a[0] + t * ab[0], a[1] + t * ab[1]]))
}

/// angle of p in [a0, a0 + 2 pi)
fn angle_from(p: P2, a0: f64) -> f64 {
    let mut a = p[1].atan2(p[0]);
    while a < a0 - 1e-12 {
        a += 2.0 * PI;
    }
    while a >= a0 + 2.0 * PI - 1e-12 {
        a -= 2.0 * PI;
    }
    a
}

/// Points along a line, spaced by the size field (both ends included).
fn divide_line(a: P2, b: P2, size: &SizeField) -> Vec<P2> {
    const NS: usize = 64;
    let len = norm(sub(b, a));
    let at = |t: f64| [a[0] + t * (b[0] - a[0]), a[1] + t * (b[1] - a[1])];
    let mut cum = vec![0.0; NS + 1];
    for k in 0..NS {
        let tm = (k as f64 + 0.5) / NS as f64;
        cum[k + 1] = cum[k] + len / NS as f64 / size.h(norm(at(tm)));
    }
    let total = cum[NS];
    let n = ((total - 0.25).ceil() as usize).max(1);
    let mut out = vec![a];
    let mut k = 0;
    for j in 1..n {
        let target = total * j as f64 / n as f64;
        while k < NS && cum[k + 1] < target {
            k += 1;
        }
        let f = if k < NS { (target - cum[k]) / (cum[k + 1] - cum[k]).max(1e-300) } else { 1.0 };
        out.push(at((k as f64 + f) / NS as f64));
    }
    out.push(b);
    out
}

/// Builds the boundary graph: points and constraint edges.
fn boundary(input: &MeshInput, eps: f64) -> Result<(Vec<P2>, Vec<[usize; 2]>)> {
    let size = &input.size;
    // all curve ends are break points
    let mut ends: Vec<P2> = Vec::new();
    for c in &input.curves {
        match *c {
            Curve::Line(a, b) => {
                ends.push(a);
                ends.push(b);
            }
            Curve::Arc(r, a0, a1) => {
                ends.push([r * a0.cos(), r * a0.sin()]);
                ends.push([r * a1.cos(), r * a1.sin()]);
            }
        }
    }
    // line-line crossings are break points too
    let lines: Vec<(P2, P2)> =
        input.curves.iter().filter_map(|c| if let Curve::Line(a, b) = *c { Some((a, b)) } else { None }).collect();
    for i in 0..lines.len() {
        for j in i + 1..lines.len() {
            let (p, p2) = lines[i];
            let (q, q2) = lines[j];
            let r = sub(p2, p);
            let s = sub(q2, q);
            let den = cross(r, s);
            if den.abs() < 1e-14 * norm(r) * norm(s) {
                continue;
            }
            let t = cross(sub(q, p), s) / den;
            let u = cross(sub(q, p), r) / den;
            let lt = eps / norm(r);
            let lu = eps / norm(s);
            if t > lt && t < 1.0 - lt && u > lu && u < 1.0 - lu {
                ends.push([p[0] + t * r[0], p[1] + t * r[1]]);
            }
        }
    }
    // split pieces
    let mut line_pieces: HashSet<((i64, i64), (i64, i64))> = HashSet::new();
    let mut pieces: Vec<Vec<P2>> = Vec::new();
    let q = |p: P2| ((p[0] / eps).round() as i64, (p[1] / eps).round() as i64);
    let mut arc_pieces: HashSet<(i64, i64, i64)> = HashSet::new();
    for c in &input.curves {
        match *c {
            Curve::Line(a, b) => {
                let d = sub(b, a);
                let l = norm(d);
                if l < eps {
                    continue;
                }
                let mut ts = vec![0.0, 1.0];
                for &e in &ends {
                    let t = dot(sub(e, a), d) / (l * l);
                    if t * l > eps && (1.0 - t) * l > eps && seg_dist(e, a, b) < eps {
                        ts.push(t);
                    }
                }
                ts.sort_by(|x, y| x.partial_cmp(y).unwrap());
                for w in ts.windows(2) {
                    if (w[1] - w[0]) * l < eps {
                        continue;
                    }
                    let pa = [a[0] + w[0] * d[0], a[1] + w[0] * d[1]];
                    let pb = [a[0] + w[1] * d[0], a[1] + w[1] * d[1]];
                    let (ka, kb) = (q(pa), q(pb));
                    let key = if ka <= kb { (ka, kb) } else { (kb, ka) };
                    if line_pieces.insert(key) {
                        let (s, e) = if ka <= kb { (pa, pb) } else { (pb, pa) };
                        pieces.push(divide_line(s, e, size));
                    }
                }
            }
            Curve::Arc(r, a0, a1) => {
                let fixed = input.fixed_arcs.iter().find(|f| (f.0 - r).abs() < eps).map(|f| f.1);
                let mut angs = vec![a0, a1];
                for &e in &ends {
                    if (norm(e) - r).abs() < eps {
                        let a = angle_from(e, a0);
                        if (a - a0) * r > eps && (a1 - a) * r > eps {
                            angs.push(a);
                        }
                    }
                }
                angs.sort_by(|x, y| x.partial_cmp(y).unwrap());
                if fixed.is_some() && angs.len() > 2 {
                    return Err(Error("internal: the sliding circle is split by another curve".into()));
                }
                for w in angs.windows(2) {
                    if (w[1] - w[0]) * r < eps {
                        continue;
                    }
                    let key = ((r / eps).round() as i64, (w[0] / 1e-9).round() as i64, (w[1] / 1e-9).round() as i64);
                    if !arc_pieces.insert(key) {
                        continue;
                    }
                    let n = fixed.unwrap_or_else(|| (((w[1] - w[0]) * r / size.h(r) - 0.25).ceil() as usize).max(1));
                    let n = n.max(if w[1] - w[0] > PI { 3 } else { 1 });
                    let pts: Vec<P2> = (0..=n)
                        .map(|k| {
                            let a = w[0] + (w[1] - w[0]) * k as f64 / n as f64;
                            [r * a.cos(), r * a.sin()]
                        })
                        .collect();
                    pieces.push(pts);
                }
            }
        }
    }
    let mut ps = PointSet::new(eps);
    let mut edges: HashSet<[usize; 2]> = HashSet::new();
    for pc in &pieces {
        let ids: Vec<usize> = pc.iter().map(|&p| ps.add(p)).collect();
        for w in ids.windows(2) {
            if w[0] != w[1] {
                edges.insert([w[0].min(w[1]), w[0].max(w[1])]);
            }
        }
    }
    let mut edges: Vec<[usize; 2]> = edges.into_iter().collect();
    edges.sort();
    Ok((ps.pts, edges))
}

// ------------------------------------------------------------------ bucket grid of segments
struct SegGrid {
    cell: f64,
    map: HashMap<(i64, i64), Vec<usize>>,
}

impl SegGrid {
    fn new(pts: &[P2], edges: &[[usize; 2]], cell: f64) -> Self {
        let mut map: HashMap<(i64, i64), Vec<usize>> = HashMap::new();
        for (k, e) in edges.iter().enumerate() {
            let (a, b) = (pts[e[0]], pts[e[1]]);
            let x0 = (a[0].min(b[0]) / cell).floor() as i64;
            let x1 = (a[0].max(b[0]) / cell).floor() as i64;
            let y0 = (a[1].min(b[1]) / cell).floor() as i64;
            let y1 = (a[1].max(b[1]) / cell).floor() as i64;
            for x in x0..=x1 {
                for y in y0..=y1 {
                    map.entry((x, y)).or_default().push(k);
                }
            }
        }
        Self { cell, map }
    }
    fn near(&self, p: P2, pts: &[P2], edges: &[[usize; 2]], d: f64) -> bool {
        let kx = (p[0] / self.cell).floor() as i64;
        let ky = (p[1] / self.cell).floor() as i64;
        let reach = (d / self.cell).ceil() as i64;
        for x in kx - reach..=kx + reach {
            for y in ky - reach..=ky + reach {
                if let Some(v) = self.map.get(&(x, y)) {
                    for &k in v {
                        let e = edges[k];
                        if seg_dist(p, pts[e[0]], pts[e[1]]) < d {
                            return true;
                        }
                    }
                }
            }
        }
        false
    }
}

fn seeds(input: &MeshInput, pts: &[P2], edges: &[[usize; 2]]) -> Vec<P2> {
    let s = &input.size;
    let grid = SegGrid::new(pts, edges, s.hmax.max(1e-3));
    let full = input.ang >= 2.0 * PI - 1e-9;
    let mut out = Vec::new();
    // rings from the size-field centre outwards and inwards
    let mut radii = Vec::new();
    let r0 = s.r0.clamp(input.r_in, input.r_out);
    let mut r = r0;
    while r < input.r_out {
        radii.push(r);
        r += s.h(r) * 0.866;
    }
    r = r0 - s.h(r0) * 0.866;
    while r > input.r_in {
        radii.push(r);
        r -= s.h(r) * 0.866;
    }
    radii.sort_by(|a, b| a.partial_cmp(b).unwrap());
    for (k, &r) in radii.iter().enumerate() {
        if r <= input.r_in || r >= input.r_out {
            continue;
        }
        let h = s.h(r);
        let n = ((r * input.ang / h).round() as usize).max(1);
        let off = if k % 2 == 0 { 0.5 } else { 0.0 };
        let count = if full { n } else { n + 1 };
        for i in 0..count {
            let a = (i as f64 + off) * input.ang / n as f64;
            if !full && (a <= 0.0 || a >= input.ang) {
                continue;
            }
            let p = [r * a.cos(), r * a.sin()];
            if grid.near(p, pts, edges, 0.55 * h) {
                continue;
            }
            out.push(p);
        }
    }
    out
}

fn triangulate(pts: &[P2], edges: &[[usize; 2]]) -> Result<Vec<[usize; 3]>> {
    let verts: Vec<Point2<f64>> = pts.iter().map(|p| Point2::new(p[0], p[1])).collect();
    let mut conflicts = 0;
    let cdt: ConstrainedDelaunayTriangulation<Point2<f64>> =
        ConstrainedDelaunayTriangulation::try_bulk_load_cdt(verts, edges.to_vec(), |_| conflicts += 1)
            .map_err(|e| Error(format!("triangulation failed: {e:?}")))?;
    if conflicts > 0 {
        return Err(Error(format!("triangulation failed: {conflicts} crossing boundary edges")));
    }
    if cdt.num_vertices() != pts.len() {
        return Err(Error("triangulation failed: points too close together".into()));
    }
    Ok(cdt
        .inner_faces()
        .map(|f| {
            let v = f.vertices();
            [v[0].fix().index(), v[1].fix().index(), v[2].fix().index()]
        })
        .collect())
}

/// Groups triangles into the pieces cut out by the boundary edges; returns region per triangle
/// (usize::MAX = outside).
fn classify(pts: &[P2], tris: &[[usize; 3]], cons: &HashSet<[usize; 2]>, f: &dyn Fn(f64, f64) -> Option<usize>) -> Vec<usize> {
    let key = |a: usize, b: usize| [a.min(b), a.max(b)];
    let mut by_edge: HashMap<[usize; 2], Vec<usize>> = HashMap::with_capacity(tris.len() * 2);
    for (t, tr) in tris.iter().enumerate() {
        for k in 0..3 {
            by_edge.entry(key(tr[k], tr[(k + 1) % 3])).or_default().push(t);
        }
    }
    let mut comp = vec![usize::MAX; tris.len()];
    let mut comps: Vec<Vec<usize>> = Vec::new();
    for start in 0..tris.len() {
        if comp[start] != usize::MAX {
            continue;
        }
        let c = comps.len();
        let mut members = vec![start];
        comp[start] = c;
        let mut stack = vec![start];
        while let Some(t) = stack.pop() {
            let tr = tris[t];
            for k in 0..3 {
                let e = key(tr[k], tr[(k + 1) % 3]);
                if cons.contains(&e) {
                    continue;
                }
                for &o in &by_edge[&e] {
                    if comp[o] == usize::MAX {
                        comp[o] = c;
                        members.push(o);
                        stack.push(o);
                    }
                }
            }
        }
        comps.push(members);
    }
    let area = |t: &[usize; 3]| orient(pts[t[0]], pts[t[1]], pts[t[2]]).abs();
    let mut region = vec![usize::MAX; tris.len()];
    for members in &comps {
        // the point test at the largest triangle's centroid (well away from curved boundaries)
        let best = *members.iter().max_by(|a, b| area(&tris[**a]).partial_cmp(&area(&tris[**b])).unwrap()).unwrap();
        let t = tris[best];
        let cx = (pts[t[0]][0] + pts[t[1]][0] + pts[t[2]][0]) / 3.0;
        let cy = (pts[t[0]][1] + pts[t[1]][1] + pts[t[2]][1]) / 3.0;
        // slivers along a straight hull side (e.g. a 180 deg sector) are outside
        let scale = pts[t[0]][0].abs().max(pts[t[0]][1].abs()).max(1.0);
        let r = if area(&t) < 1e-9 * scale * scale { usize::MAX } else { f(cx, cy).unwrap_or(usize::MAX) };
        for &m in members {
            region[m] = r;
        }
    }
    region
}

fn smooth(pts: &mut [P2], nb: usize, tris: &[[usize; 3]], region: &[usize]) {
    let n = pts.len();
    let mut star: Vec<Vec<usize>> = vec![Vec::new(); n];
    let mut inside = vec![true; n];
    for (t, tr) in tris.iter().enumerate() {
        for &v in tr {
            star[v].push(t);
            if region[t] == usize::MAX {
                inside[v] = false;
            }
        }
    }
    for _ in 0..3 {
        for v in nb..n {
            if !inside[v] || star[v].is_empty() {
                continue;
            }
            let mut sx = 0.0;
            let mut sy = 0.0;
            let mut cnt = 0.0;
            for &t in &star[v] {
                for &u in &tris[t] {
                    if u != v {
                        sx += pts[u][0];
                        sy += pts[u][1];
                        cnt += 1.0;
                    }
                }
            }
            let target = [sx / cnt, sy / cnt];
            let old = pts[v];
            let cand = [old[0] + 0.6 * (target[0] - old[0]), old[1] + 0.6 * (target[1] - old[1])];
            // accept only if every triangle of the star keeps its orientation
            let ok = star[v].iter().all(|&t| {
                let tr = tris[t];
                let p = |i: usize| if i == v { cand } else { pts[i] };
                let before = orient(pts[tr[0]], pts[tr[1]], pts[tr[2]]);
                let after = orient(p(tr[0]), p(tr[1]), p(tr[2]));
                after * before.signum() > 1e-3 * before.abs()
            });
            if ok {
                pts[v] = cand;
            }
        }
    }
}

pub fn mesh(input: &MeshInput) -> Result<RawMesh> {
    let eps = 1e-6 * input.r_out.max(1.0);
    let (bpts, edges) = boundary(input, eps)?;
    let nb = bpts.len();
    let mut pts = bpts.clone();
    pts.extend(seeds(input, &bpts, &edges));
    let cons: HashSet<[usize; 2]> = edges.iter().copied().collect();
    let mut tris = triangulate(&pts, &edges)?;
    let mut region = classify(&pts, &tris, &cons, input.classify);
    for _ in 0..input.smoothing_rounds {
        smooth(&mut pts, nb, &tris, &region);
        tris = triangulate(&pts, &edges)?;
        region = classify(&pts, &tris, &cons, input.classify);
    }
    // keep the triangles inside, counter-clockwise, and renumber the nodes used
    let mut map = vec![usize::MAX; pts.len()];
    let mut out = RawMesh { nodes: Vec::new(), tris: Vec::new(), region_of: Vec::new(), boundary_nodes: 0 };
    // boundary points first so they keep low numbers
    for (i, m) in map.iter_mut().enumerate().take(nb) {
        *m = i;
        out.nodes.push(pts[i]);
    }
    out.boundary_nodes = nb;
    for (t, tr) in tris.iter().enumerate() {
        if region[t] == usize::MAX {
            continue;
        }
        let mut v = [0; 3];
        for k in 0..3 {
            if map[tr[k]] == usize::MAX {
                map[tr[k]] = out.nodes.len();
                out.nodes.push(pts[tr[k]]);
            }
            v[k] = map[tr[k]];
        }
        let a = orient(out.nodes[v[0]], out.nodes[v[1]], out.nodes[v[2]]);
        if a.abs() < 1e-14 * input.r_out * input.r_out {
            let (p0, p1, p2) = (out.nodes[v[0]], out.nodes[v[1]], out.nodes[v[2]]);
            return Err(Error(format!("degenerate triangle in the mesh at {p0:?} {p1:?} {p2:?} region {}", region[t])));
        }
        if a < 0.0 {
            v.swap(1, 2);
        }
        out.tris.push(v);
        out.region_of.push(region[t]);
    }
    // boundary points outside the domain would be unused: remove them
    let mut used = vec![false; out.nodes.len()];
    for t in &out.tris {
        for &v in t {
            used[v] = true;
        }
    }
    if used.iter().any(|u| !u) {
        let mut re = vec![usize::MAX; out.nodes.len()];
        let mut nodes = Vec::new();
        for (i, &u) in used.iter().enumerate() {
            if u {
                re[i] = nodes.len();
                nodes.push(out.nodes[i]);
            }
        }
        for t in &mut out.tris {
            for v in t.iter_mut() {
                *v = re[*v];
            }
        }
        out.nodes = nodes;
    }
    Ok(out)
}

/// Quality figure: smallest angle of any triangle (degrees).
pub fn min_angle_deg(nodes: &[P2], tris: &[[usize; 3]]) -> f64 {
    let mut m: f64 = 180.0;
    for t in tris {
        for k in 0..3 {
            let a = nodes[t[k]];
            let b = nodes[t[(k + 1) % 3]];
            let c = nodes[t[(k + 2) % 3]];
            let u = sub(b, a);
            let v = sub(c, a);
            let ang = (dot(u, v) / (norm(u) * norm(v))).clamp(-1.0, 1.0).acos();
            m = m.min(ang.to_degrees());
        }
    }
    m
}

#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn ring_sector() {
        let ang = PI / 4.0;
        let cls = |x: f64, y: f64| {
            let r = x.hypot(y);
            if r < 10.0 || r > 20.0 {
                None
            } else if r < 15.0 {
                Some(0)
            } else {
                Some(1)
            }
        };
        let input = MeshInput {
            curves: vec![
                Curve::Arc(10.0, 0.0, ang),
                Curve::Arc(15.0, 0.0, ang),
                Curve::Arc(20.0, 0.0, ang),
                Curve::Line([10.0, 0.0], [20.0, 0.0]),
                Curve::Line([10.0 * ang.cos(), 10.0 * ang.sin()], [20.0 * ang.cos(), 20.0 * ang.sin()]),
            ],
            fixed_arcs: vec![(10.0, 30)],
            r_in: 10.0,
            r_out: 20.0,
            ang,
            size: SizeField { r0: 10.0, h0: 0.6, hmax: 2.0, growth: 0.2 },
            classify: &cls,
            smoothing_rounds: 2,
        };
        let m = mesh(&input).unwrap();
        let area: f64 = m.tris.iter().map(|t| 0.5 * orient(m.nodes[t[0]], m.nodes[t[1]], m.nodes[t[2]])).sum();
        let exact = 0.5 * ang * (400.0 - 100.0);
        assert!((area - exact).abs() < 0.01 * exact, "area {area} vs {exact}");
        assert!(m.tris.iter().all(|t| orient(m.nodes[t[0]], m.nodes[t[1]], m.nodes[t[2]]) > 0.0));
        assert!(min_angle_deg(&m.nodes, &m.tris) > 15.0, "min angle {}", min_angle_deg(&m.nodes, &m.tris));
        let on_inner = m.nodes.iter().filter(|p| (norm(**p) - 10.0).abs() < 1e-9).count();
        assert_eq!(on_inner, 31);
    }
}
