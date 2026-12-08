//! 2-D magnetostatic finite elements: first-order triangles, vector potential Az.
//!
//! ```text
//!     curl(nu curl A) = J + curl(nu Br),      B = (dA/dy, -dA/dx)
//! ```
//!
//! Nonlinear steel is solved with Newton-Raphson on the magnetic energy (exact, symmetric
//! Jacobian; backtracking line search). Constraints are applied through a node -> dof map:
//! every node is fixed (A = 0) or equal to +-1 times one free unknown. That covers Dirichlet
//! boundaries, periodic / antiperiodic sector sides and the rotor-stator sliding joint.
use faer::linalg::solvers::Solve;
use faer::sparse::linalg::solvers::{Llt, SymbolicLlt};
use faer::sparse::{SparseColMatRef, SymbolicSparseColMatRef};
use faer::{MatMut, Side};

use crate::materials::Reluctivity;
use crate::{Error, Result};

#[derive(Debug, Clone, Copy, Default)]
pub struct ElementShape {
    /// b_i = y_j - y_k
    pub b: [f64; 3],
    /// c_i = x_k - x_j
    pub c: [f64; 3],
    pub area: f64,
}

pub fn element_shapes(nodes: &[[f64; 2]], tris: &[[usize; 3]]) -> Result<Vec<ElementShape>> {
    let mut out = Vec::with_capacity(tris.len());
    for t in tris {
        let (p0, p1, p2) = (nodes[t[0]], nodes[t[1]], nodes[t[2]]);
        let b = [p1[1] - p2[1], p2[1] - p0[1], p0[1] - p1[1]];
        let c = [p2[0] - p1[0], p0[0] - p2[0], p1[0] - p0[0]];
        let area = 0.5 * (b[0] * c[1] - b[1] * c[0]);
        if !(area > 0.0) {
            return Err(Error("degenerate or inverted triangle in the mesh".into()));
        }
        out.push(ElementShape { b, c, area });
    }
    Ok(out)
}

/// node -> unknown map
#[derive(Debug, Clone, Default)]
pub struct DofMap {
    /// per node, -1 = fixed at zero
    pub dof: Vec<i32>,
    /// +-1
    pub factor: Vec<f64>,
    pub ndof: usize,
}

/// `link[n] = (other node, factor)` or `(-1, 0)` for no link. Chains are followed.
pub fn make_dofmap(n: usize, link: &[(i64, f64)], fixed: &[bool]) -> Result<DofMap> {
    let mut target = vec![0usize; n];
    let mut factor = vec![1.0; n];
    for i in 0..n {
        let mut t = i;
        let mut f = 1.0;
        for depth in 0..64 {
            let (o, s) = link[t];
            if o < 0 {
                break;
            }
            f *= s;
            t = o as usize;
            if depth == 63 {
                return Err(Error("constraint chain does not end (loop)".into()));
            }
        }
        target[i] = t;
        factor[i] = f;
    }
    // an unknown is zero when any node sharing it is fixed
    let mut zero = vec![false; n];
    for i in 0..n {
        if fixed[i] {
            zero[target[i]] = true;
        }
    }
    let mut m = DofMap { dof: vec![-1; n], factor, ndof: 0 };
    let mut master = vec![-1i32; n];
    for i in 0..n {
        let t = target[i];
        if zero[t] {
            continue;
        }
        if master[t] < 0 {
            master[t] = m.ndof as i32;
            m.ndof += 1;
        }
        m.dof[i] = master[t];
    }
    Ok(m)
}

/// The fixed part of the problem: mesh, materials. Shared read-only between threads.
#[derive(Debug, Clone, Default)]
pub struct FemProblem {
    pub tris: Vec<[usize; 3]>,
    pub shape: Vec<ElementShape>,
    /// element -> index into laws
    pub material_of: Vec<usize>,
    pub laws: Vec<Reluctivity>,
    pub n_nodes: usize,
}

impl FemProblem {
    /// B of an element from its nodal A
    #[inline]
    pub fn flux_density(&self, e: usize, a: &[f64]) -> (f64, f64) {
        let t = &self.tris[e];
        let s = &self.shape[e];
        let two = 2.0 * s.area;
        let bx = (a[t[0]] * s.c[0] + a[t[1]] * s.c[1] + a[t[2]] * s.c[2]) / two;
        let by = -(a[t[0]] * s.b[0] + a[t[1]] * s.b[1] + a[t[2]] * s.b[2]) / two;
        (bx, by)
    }
}

#[derive(Debug, Clone, Copy, Default)]
pub struct SolveStats {
    pub iterations: usize,
    pub converged: bool,
    pub residual: f64,
}

/// Sparsity pattern and symbolic factorisation for one dof map (lower triangle, CSC).
pub struct Prepared {
    col_ptr: Vec<usize>,
    row_idx: Vec<usize>,
    /// per element: 9 positions in the value array (u32::MAX = not stored)
    slot: Vec<u32>,
    symbolic: SymbolicLlt<usize>,
}

impl Prepared {
    pub fn new(pb: &FemProblem, map: &DofMap) -> Result<Self> {
        let nd = map.ndof;
        let mut cols: Vec<Vec<usize>> = vec![Vec::new(); nd];
        for t in &pb.tris {
            for i in 0..3 {
                let di = map.dof[t[i]];
                if di < 0 {
                    continue;
                }
                for j in 0..3 {
                    let dj = map.dof[t[j]];
                    if dj >= 0 && di >= dj {
                        cols[dj as usize].push(di as usize);
                    }
                }
            }
        }
        // keep the diagonal so every unknown has an entry
        for (d, c) in cols.iter_mut().enumerate() {
            c.push(d);
        }
        let mut col_ptr = Vec::with_capacity(nd + 1);
        let mut row_idx = Vec::new();
        col_ptr.push(0);
        for c in cols.iter_mut() {
            c.sort_unstable();
            c.dedup();
            row_idx.extend_from_slice(c);
            col_ptr.push(row_idx.len());
        }
        let mut slot = vec![u32::MAX; pb.tris.len() * 9];
        for (e, t) in pb.tris.iter().enumerate() {
            for i in 0..3 {
                let di = map.dof[t[i]];
                if di < 0 {
                    continue;
                }
                for j in 0..3 {
                    let dj = map.dof[t[j]];
                    if dj < 0 || di < dj {
                        continue;
                    }
                    let (c, r) = (dj as usize, di as usize);
                    let seg = &row_idx[col_ptr[c]..col_ptr[c + 1]];
                    let k = seg.binary_search(&r).map_err(|_| Error("internal: pattern".into()))?;
                    slot[e * 9 + i * 3 + j] = (col_ptr[c] + k) as u32;
                }
            }
        }
        let sym = SymbolicSparseColMatRef::new_checked(nd, nd, &col_ptr, None, &row_idx);
        let symbolic = SymbolicLlt::try_new(sym, Side::Lower).map_err(|e| Error(format!("symbolic factorisation: {e:?}")))?;
        Ok(Self { col_ptr, row_idx, slot, symbolic })
    }
}

/// Newton-Raphson solver state for one prepared pattern.
pub struct NewtonSolver;

fn expand(map: &DofMap, a: &[f64], out: &mut Vec<f64>) {
    out.resize(map.dof.len(), 0.0);
    for i in 0..map.dof.len() {
        let d = map.dof[i];
        out[i] = if d < 0 { 0.0 } else { map.factor[i] * a[d as usize] };
    }
}

/// residual R = K(A) A - F (reduced); fills the Jacobian values when `jac` is given
fn residual(pb: &FemProblem, map: &DofMap, prep: &Prepared, a_nodal: &[f64], fr: &[f64], r: &mut Vec<f64>, jac: Option<&mut Vec<f64>>) -> f64 {
    r.clear();
    r.extend(fr.iter().map(|f| -f));
    let mut val = jac;
    if let Some(v) = val.as_deref_mut() {
        v.clear();
        v.resize(prep.row_idx.len(), 0.0);
    }
    for (e, t) in pb.tris.iter().enumerate() {
        let s = &pb.shape[e];
        let inv4a = 1.0 / (4.0 * s.area);
        let mut sm = [[0.0; 3]; 3];
        for i in 0..3 {
            for j in 0..3 {
                sm[i][j] = (s.b[i] * s.b[j] + s.c[i] * s.c[j]) * inv4a;
            }
        }
        let ae = [a_nodal[t[0]], a_nodal[t[1]], a_nodal[t[2]]];
        let mut sa = [0.0; 3];
        for i in 0..3 {
            sa[i] = sm[i][0] * ae[0] + sm[i][1] * ae[1] + sm[i][2] * ae[2];
        }
        let b2 = (ae[0] * sa[0] + ae[1] * sa[1] + ae[2] * sa[2]) / s.area;
        let law = &pb.laws[pb.material_of[e]];
        let nu = law.nu(b2);
        for i in 0..3 {
            let di = map.dof[t[i]];
            if di >= 0 {
                r[di as usize] += map.factor[t[i]] * nu * sa[i];
            }
        }
        if let Some(v) = val.as_deref_mut() {
            let g = if law.linear() { 0.0 } else { 2.0 * law.dnu_db2(b2) / s.area };
            let sl = &prep.slot[e * 9..e * 9 + 9];
            for i in 0..3 {
                if map.dof[t[i]] < 0 {
                    continue;
                }
                for j in 0..3 {
                    let k = sl[i * 3 + j];
                    if k == u32::MAX {
                        continue;
                    }
                    v[k as usize] += map.factor[t[i]] * map.factor[t[j]] * (nu * sm[i][j] + g * sa[i] * sa[j]);
                }
            }
        }
    }
    r.iter().map(|x| x * x).sum::<f64>().sqrt()
}

impl NewtonSolver {
    /// Solve with nodal load `f` (size n_nodes). `a0` (nodal) is an optional starting value.
    pub fn solve(
        pb: &FemProblem,
        map: &DofMap,
        prep: &Prepared,
        f: &[f64],
        a_out: &mut Vec<f64>,
        a0: Option<&[f64]>,
        max_iter: usize,
        tol: f64,
    ) -> Result<SolveStats> {
        let nd = map.ndof;
        let mut st = SolveStats::default();
        let mut fr = vec![0.0; nd];
        for i in 0..map.dof.len() {
            let d = map.dof[i];
            if d >= 0 {
                fr[d as usize] += map.factor[i] * f[i];
            }
        }
        let norm0 = fr.iter().map(|x| x * x).sum::<f64>().sqrt();
        let mut a = vec![0.0; nd];
        if let Some(a0) = a0.filter(|v| v.len() == map.dof.len()) {
            let mut cnt = vec![0u32; nd];
            for i in 0..map.dof.len() {
                let d = map.dof[i];
                if d >= 0 {
                    a[d as usize] += map.factor[i] * a0[i];
                    cnt[d as usize] += 1;
                }
            }
            for d in 0..nd {
                if cnt[d] > 0 {
                    a[d] /= cnt[d] as f64;
                }
            }
        }
        if norm0 == 0.0 {
            expand(map, &vec![0.0; nd], a_out);
            st.converged = true;
            return Ok(st);
        }
        let mut an = Vec::new();
        expand(map, &a, &mut an);
        let mut r = Vec::new();
        let mut rtry = Vec::new();
        let mut atry_nodal = Vec::new();
        let mut val = Vec::new();
        let mut res = residual(pb, map, prep, &an, &fr, &mut r, Some(&mut val));
        let mut atry = vec![0.0; nd];
        let mut da = vec![0.0; nd];
        for it in 1..=max_iter {
            let mat = SparseColMatRef::new(
                SymbolicSparseColMatRef::new_checked(nd, nd, &prep.col_ptr, None, &prep.row_idx),
                &val,
            );
            let llt = Llt::try_new_with_symbolic(prep.symbolic.clone(), mat, Side::Lower)
                .map_err(|_| Error("linear solve failed (singular system)".into()))?;
            for d in 0..nd {
                da[d] = -r[d];
            }
            llt.solve_in_place(MatMut::from_column_major_slice_mut(&mut da, nd, 1));
            // backtracking on the residual norm
            let mut step = 1.0;
            for _ in 0..12 {
                for d in 0..nd {
                    atry[d] = a[d] + step * da[d];
                }
                expand(map, &atry, &mut atry_nodal);
                let res_try = residual(pb, map, prep, &atry_nodal, &fr, &mut rtry, None);
                if res_try <= res * (1.0 - 1e-4 * step) || step < 1e-3 {
                    break;
                }
                step *= 0.5;
            }
            std::mem::swap(&mut a, &mut atry);
            let dn = step * da.iter().map(|x| x * x).sum::<f64>().sqrt();
            let anorm = a.iter().map(|x| x * x).sum::<f64>().sqrt();
            expand(map, &a, &mut an);
            res = residual(pb, map, prep, &an, &fr, &mut r, Some(&mut val));
            st.iterations = it;
            st.residual = res / norm0;
            if (dn <= tol * anorm.max(1e-30) && res <= 1e-5 * norm0) || res <= 1e-10 * norm0 {
                st.converged = true;
                break;
            }
        }
        *a_out = an;
        Ok(st)
    }
}
