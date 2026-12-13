//! The motor of a sweep as a model for circuit simulation: flux linkages and torque as functions
//! of the d-q currents (the finite-element flux maps, averaged over the rotor position), the way
//! a circuit simulator uses an equivalent-circuit extraction of a field model.
#![allow(clippy::neg_cmp_op_on_partial_ord, clippy::needless_range_loop, clippy::too_many_arguments, clippy::type_complexity)]
use crate::project::CurrentMode;
use crate::results::{interp_grid, native_to_dq, SweepResult};
use crate::{bail, Result, PI};


/// Flux linkages and torque of one design as functions of (id, iq): the sweep's maps on a
/// uniform d-q table, continued outside the swept region.
#[derive(Debug, Clone)]
pub struct FluxModel {
    pub pole_pairs: f64,
    /// ohm per phase
    pub resistance: f64,
    /// Wb
    pub lam_pm: f64,
    /// inductances used to continue the maps outside the sweep, H
    pub ld: f64,
    pub lq: f64,
    /// largest current of the sweep, A peak
    pub i_max: f64,
    n: usize,
    x0: f64,
    dx: f64,
    lam_d: Vec<f64>,
    lam_q: Vec<f64>,
    torque: Vec<f64>,
}

/// Values of the model at one current.
#[derive(Debug, Clone, Copy, Default)]
pub struct FluxPoint {
    pub lam_d: f64,
    pub lam_q: f64,
    pub torque: f64,
    /// incremental inductances d(lam)/d(i): [dd, dq, qd, qq], H
    pub l: [f64; 4],
}

fn median(mut v: Vec<f64>) -> Option<f64> {
    v.retain(|x| x.is_finite() && *x > 0.0);
    if v.is_empty() {
        return None;
    }
    v.sort_by(|a, b| a.total_cmp(b));
    Some(v[v.len() / 2])
}

impl FluxModel {
    pub fn new(r: &SweepResult, vi: usize, resistance: f64) -> Result<Self> {
        let Some(v) = r.variants.get(vi) else { bail!("No such design in the results.") };
        let (n1, n2) = (r.axis1.len(), r.axis2.len());
        if n1 < 2 || n2 < 2 {
            bail!("The drive simulation needs a sweep of at least 2 x 2 current points.");
        }
        if v.points.len() < n1 * n2 || v.points.iter().any(|p| !p.done) {
            bail!("The sweep of this design is not complete: the drive simulation needs every current point.");
        }
        let mode = r.mode();
        let p = r.pole_pairs() as f64;
        let lam_pm = v.lam_pm();
        let ld = median(v.points.iter().map(|q| q.inductance(lam_pm).0).collect());
        let lq = median(v.points.iter().map(|q| q.inductance(lam_pm).1).collect());
        let (Some(ld), Some(lq)) = (ld.or(lq), lq.or(ld)) else {
            bail!("The inductances could not be found from the sweep (no point with current).");
        };
        let mut i_max: f64 = 0.0;
        let mut iq_min = f64::INFINITY;
        for a in &r.axis1 {
            for b in &r.axis2 {
                let (id, iq) = native_to_dq(mode, *a, *b);
                i_max = i_max.max(id.hypot(iq));
                iq_min = iq_min.min(iq);
            }
        }
        if !(i_max > 0.0) {
            bail!("The sweep has no current.");
        }
        // only iq >= 0 swept: the other half by symmetry (lam_d even, lam_q and torque odd in iq)
        let mirror = iq_min > -1e-9 * i_max;
        let d1 = r.axis1[1] - r.axis1[0];
        let d2 = r.axis2[1] - r.axis2[0];
        if d1 == 0.0 || d2 == 0.0 {
            bail!("The sweep axes are not usable.");
        }
        let (lo1, hi1) = (r.axis1[0].min(r.axis1[n1 - 1]), r.axis1[0].max(r.axis1[n1 - 1]));
        let (lo2, hi2) = (r.axis2[0].min(r.axis2[n2 - 1]), r.axis2[0].max(r.axis2[n2 - 1]));
        let pm = if lam_pm.is_finite() { lam_pm } else { 0.0 };
        // values at any current: inside the sweep the maps, outside the nearest swept current
        // continued with constant inductances (torque with the matching cross product)
        let eval = |id: f64, iq: f64| -> Result<(f64, f64, f64)> {
            let (iq, sign) = if mirror && iq < 0.0 { (-iq, -1.0) } else { (iq, 1.0) };
            let (x1, x2) = match mode {
                CurrentMode::DQ => (id, iq),
                CurrentMode::Polar => (id.hypot(iq), (-id).atan2(iq) * 180.0 / PI),
            };
            let (c1, c2) = (x1.clamp(lo1, hi1), x2.clamp(lo2, hi2));
            let (idc, iqc) = native_to_dq(mode, c1, c2);
            let u1 = ((c1 - r.axis1[0]) / d1).clamp(0.0, (n1 - 1) as f64);
            let u2 = ((c2 - r.axis2[0]) / d2).clamp(0.0, (n2 - 1) as f64);
            let Some(val) = interp_grid(v, n1, n2, u1, u2) else { bail!("The flux maps have gaps.") };
            let (ldc, lqc) = (val[1], val[2]);
            let fd = ldc + ld * (id - idc);
            let fq = lqc + lq * (iq - iqc);
            let t = val[0] + 1.5 * p * ((fd * iq - fq * id) - (ldc * iqc - lqc * idc));
            Ok((fd, sign * fq, sign * t))
        };
        let n = 161usize;
        let half = 1.3 * i_max;
        let dx = 2.0 * half / (n - 1) as f64;
        let (mut td, mut tq, mut tt) = (vec![0.0; n * n], vec![0.0; n * n], vec![0.0; n * n]);
        for a in 0..n {
            for b in 0..n {
                let (fd, fq, t) = eval(-half + a as f64 * dx, -half + b as f64 * dx)?;
                td[a * n + b] = fd;
                tq[a * n + b] = fq;
                tt[a * n + b] = t;
            }
        }
        let resistance = if resistance > 0.0 { resistance } else { v.resistance };
        Ok(Self { pole_pairs: p, resistance, lam_pm: pm, ld, lq, i_max, n, x0: -half, dx, lam_d: td, lam_q: tq, torque: tt })
    }

    /// Bilinear in the table; beyond its edge the last cell continues (linear).
    pub fn at(&self, id: f64, iq: f64) -> FluxPoint {
        let n = self.n;
        let ua = (id - self.x0) / self.dx;
        let ub = (iq - self.x0) / self.dx;
        let a = (ua.floor() as i64).clamp(0, n as i64 - 2) as usize;
        let b = (ub.floor() as i64).clamp(0, n as i64 - 2) as usize;
        let (fa, fb) = (ua - a as f64, ub - b as f64);
        let cell = |t: &[f64]| -> (f64, f64, f64) {
            let (v00, v10, v01, v11) = (t[a * n + b], t[(a + 1) * n + b], t[a * n + b + 1], t[(a + 1) * n + b + 1]);
            let v = (1.0 - fa) * (1.0 - fb) * v00 + fa * (1.0 - fb) * v10 + (1.0 - fa) * fb * v01 + fa * fb * v11;
            let da = ((1.0 - fb) * (v10 - v00) + fb * (v11 - v01)) / self.dx;
            let db = ((1.0 - fa) * (v01 - v00) + fa * (v11 - v10)) / self.dx;
            (v, da, db)
        };
        let (fd, ldd, ldq) = cell(&self.lam_d);
        let (fq, lqd, lqq) = cell(&self.lam_q);
        let (t, _, _) = cell(&self.torque);
        FluxPoint { lam_d: fd, lam_q: fq, torque: t, l: [ldd, ldq, lqd, lqq] }
    }

    /// Advance angle (deg from the d axis) of the highest torque at a current amplitude: MTPA.
    pub fn mtpa_advance(&self, current: f64) -> f64 {
        let mut best = (f64::NEG_INFINITY, 90.0);
        for k in 0..=360 {
            let beta = 60.0 + k as f64 / 3.0;
            let b = beta * PI / 180.0;
            let t = self.at(current * b.cos(), current * b.sin()).torque;
            if t > best.0 {
                best = (t, beta);
            }
        }
        best.1
    }
}
