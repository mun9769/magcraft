//! The machine as a solvable model: currents in, torque and flux linkages out.
//!
//! Conventions
//!  * amplitude-invariant dq0 transform; electrical angle theta_e = phi + theta_offset
//!  * phi: rotor position in electrical degrees (0 = mesh position)
//!  * the d axis is the magnet flux axis, found by one no-load solve (calibrate)
//!  * positive torque turns the rotor towards +theta, the direction in which the field of
//!    positive-sequence (A-B-C) currents turns
use std::collections::HashMap;
use std::sync::Arc;

use crate::fem::{element_shapes, make_dofmap, DofMap, FemProblem, NewtonSolver, Prepared};
use crate::geometry::{MeshedMachine, Region, RegionKind};
use crate::materials::{find_material, Material, Reluctivity};
use crate::project::Machine;
use crate::{Error, Result, MU0, PI};

const TWO_PI_3: f64 = 2.0 * PI / 3.0;
const RHO_CU: f64 = 1.72e-8; // ohm m at 20 degC

pub fn dq_to_abc(d: f64, q: f64, th: f64) -> [f64; 3] {
    let mut out = [0.0; 3];
    for (k, o) in out.iter_mut().enumerate() {
        let a = th - k as f64 * TWO_PI_3;
        *o = d * a.cos() - q * a.sin();
    }
    out
}

pub fn abc_to_dq0(a: &[f64; 3], th: f64) -> [f64; 3] {
    let (mut d, mut q) = (0.0, 0.0);
    for (k, v) in a.iter().enumerate() {
        let x = th - k as f64 * TWO_PI_3;
        d += v * x.cos();
        q -= v * x.sin();
    }
    [2.0 / 3.0 * d, 2.0 / 3.0 * q, (a[0] + a[1] + a[2]) / 3.0]
}

#[derive(Debug, Clone, Default)]
pub struct PointResult {
    pub id: f64,
    pub iq: f64,
    /// rotor position, deg elec
    pub phi: f64,
    /// rad, used for the dq transform
    pub theta_e: f64,
    /// N m
    pub torque: f64,
    pub lam_abc: [f64; 3],
    pub lam_d: f64,
    pub lam_q: f64,
    pub lam_0: f64,
    pub iterations: usize,
    pub converged: bool,
}

/// Per-thread scratch: dof maps by rotor position, last field (warm start).
#[derive(Default)]
pub struct Workspace {
    maps: HashMap<i64, (DofMap, Prepared)>,
    pub a: Vec<f64>,
    pub a_last: Vec<f64>,
}

pub struct MachineModel {
    machine: Machine,
    mesh: Arc<MeshedMachine>,
    pb: FemProblem,
    ns: usize,
    nse: usize,
    len: f64,
    sign: f64,
    region_of: Vec<Region>,
    f_pm: Vec<f64>,
    f_ph: [Vec<f64>; 3],
    gap_el: Vec<usize>,
    gap_r: Vec<f64>,
    gap_cos: Vec<f64>,
    gap_sin: Vec<f64>,
    base_link: Vec<(i64, f64)>,
    fixed: Vec<bool>,
    mean_side_area: f64,
    theta_offset: f64,
    calibrated: bool,
    steel: Vec<SteelElement>,
    magnets: Vec<MagnetElement>,
    magnet_area: f64,
}

/// A laminated steel element and its loss data (mass for the full machine).
#[derive(Debug, Clone, Copy)]
struct SteelElement {
    e: usize,
    mass: f64,
    kh: f64,
    kc: f64,
    ke: f64,
    rotor: bool,
}

/// A magnet element: magnetisation direction and its limits at the magnet temperature.
#[derive(Debug, Clone, Copy)]
struct MagnetElement {
    e: usize,
    mx: f64,
    my: f64,
    br: f64,
    mu_r: f64,
    /// knee field, A/m (positive)
    hk: f64,
    area: f64,
}

/// Iron loss coefficients of one operating point: P = ph f + pc f^2 + pe f^1.5 (W, f in Hz),
/// as [ph, pc, pe] for the stator and then the rotor.
pub type CoreLoss = [f64; 6];

/// Magnet working point over the positions seen so far.
#[derive(Debug, Clone, Copy)]
pub struct MagnetState {
    /// lowest field along the magnetisation, A/m (negative = demagnetising)
    pub h_min: f64,
    /// lowest (H + knee field), A/m; negative = part of a magnet is past the knee
    pub margin: f64,
    /// magnet area past the knee, % of all magnet area
    pub demag_pct: f64,
}

impl Default for MagnetState {
    fn default() -> Self {
        Self { h_min: f64::INFINITY, margin: f64::INFINITY, demag_pct: 0.0 }
    }
}

impl MagnetState {
    pub fn merge(&mut self, o: &MagnetState) {
        self.h_min = self.h_min.min(o.h_min);
        self.margin = self.margin.min(o.margin);
        self.demag_pct = self.demag_pct.max(o.demag_pct);
    }
}

impl MachineModel {
    pub fn new(m: &Machine, mesh: Arc<MeshedMachine>, custom: &[Material]) -> Result<Self> {
        let st = &mesh.stator;
        let ro = &mesh.rotor;
        let ns = st.nodes.len();
        let nse = st.tris.len();
        let n = ns + ro.nodes.len();
        let len = m.stack_length / 1000.0;
        let sign = if mesh.antiperiodic { -1.0 } else { 1.0 };
        // combined mesh in each part's own frame (rotation does not change stiffness or loads)
        let mut nodes = st.nodes.clone();
        nodes.extend_from_slice(&ro.nodes);
        let mut tris = st.tris.clone();
        tris.extend(ro.tris.iter().map(|t| [t[0] + ns, t[1] + ns, t[2] + ns]));
        let shape = element_shapes(&nodes, &tris)?;
        let mut region_of: Vec<Region> = st.region_of.iter().map(|&r| st.regions[r].clone()).collect();
        region_of.extend(ro.region_of.iter().map(|&r| ro.regions[r].clone()));
        // region identity for coil-side areas: (part, region index)
        let rid: Vec<(usize, usize)> =
            st.region_of.iter().map(|&r| (0, r)).chain(ro.region_of.iter().map(|&r| (1, r))).collect();

        // materials -> reluctivity laws
        let mut law_of: HashMap<String, usize> = HashMap::new();
        let mut laws = Vec::new();
        let mut material_of = Vec::with_capacity(tris.len());
        for r in &region_of {
            let idx = match law_of.get(&r.material) {
                Some(&i) => i,
                None => {
                    laws.push(Reluctivity::new(find_material(&r.material, custom)?)?);
                    law_of.insert(r.material.clone(), laws.len() - 1);
                    laws.len() - 1
                }
            };
            material_of.push(idx);
        }
        let pb = FemProblem { tris, shape, material_of, laws, n_nodes: n };

        // magnet load
        let mut f_pm = vec![0.0; n];
        for (e, r) in region_of.iter().enumerate() {
            if r.kind != RegionKind::Magnet {
                continue;
            }
            let mat = find_material(&r.material, custom)?;
            let br = mat.remanence(m.magnet_temperature);
            let nu = 1.0 / (MU0 * mat.mu_r);
            let s = &pb.shape[e];
            for i in 0..3 {
                f_pm[pb.tris[e][i]] += nu * br * (r.mx * s.c[i] - r.my * s.b[i]) / 2.0;
            }
        }
        // winding load per unit phase current: turns density of every coil side
        let mut side_area: HashMap<(usize, usize), f64> = HashMap::new();
        for (e, r) in region_of.iter().enumerate() {
            if r.kind == RegionKind::Coil {
                *side_area.entry(rid[e]).or_insert(0.0) += pb.shape[e].area;
            }
        }
        let mut f_ph = [vec![0.0; n], vec![0.0; n], vec![0.0; n]];
        let wd = &m.winding;
        for (e, r) in region_of.iter().enumerate() {
            if r.kind != RegionKind::Coil {
                continue;
            }
            let dens = r.sign as f64 * wd.turns_per_coil as f64 / (wd.parallel_paths as f64 * side_area[&rid[e]]);
            for i in 0..3 {
                f_ph[r.phase as usize][pb.tris[e][i]] += dens * pb.shape[e].area / 3.0;
            }
        }
        let mean_side_area =
            if side_area.is_empty() { 0.0 } else { side_area.values().sum::<f64>() / side_area.len() as f64 };

        // steel loss data and magnet limits
        let mut steel = Vec::new();
        let mut magnets = Vec::new();
        let mut magnet_area = 0.0;
        for (e, r) in region_of.iter().enumerate() {
            match r.kind {
                RegionKind::Steel => {
                    let mat = find_material(&r.material, custom)?;
                    let density = if mat.density > 0.0 { mat.density } else { 7650.0 };
                    steel.push(SteelElement {
                        e,
                        mass: pb.shape[e].area * len * density * mesh.sectors as f64,
                        kh: mat.kh,
                        kc: mat.kc,
                        ke: mat.ke,
                        rotor: e >= nse,
                    });
                }
                RegionKind::Magnet => {
                    let mat = find_material(&r.material, custom)?;
                    let a = pb.shape[e].area;
                    magnet_area += a;
                    magnets.push(MagnetElement {
                        e,
                        mx: r.mx,
                        my: r.my,
                        br: mat.remanence(m.magnet_temperature),
                        mu_r: mat.mu_r.max(1e-6),
                        hk: mat.knee_field(m.magnet_temperature),
                        area: a,
                    });
                }
                _ => {}
            }
        }

        // air-gap band for the torque
        let (mut gap_el, mut gap_r, mut gap_cos, mut gap_sin) = (Vec::new(), Vec::new(), Vec::new(), Vec::new());
        for (e, r) in region_of.iter().enumerate() {
            if !r.gap {
                continue;
            }
            let t = pb.tris[e];
            let cx = (nodes[t[0]][0] + nodes[t[1]][0] + nodes[t[2]][0]) / 3.0;
            let cy = (nodes[t[0]][1] + nodes[t[1]][1] + nodes[t[2]][1]) / 3.0;
            let rr = cx.hypot(cy);
            gap_el.push(e);
            gap_r.push(rr);
            gap_cos.push(cx / rr);
            gap_sin.push(cy / rr);
        }

        // constraints common to all rotor positions
        let mut base_link = vec![(-1i64, 0.0); n];
        let mut fixed = vec![false; n];
        for &i in &st.dirichlet {
            fixed[i] = true;
        }
        for &i in &ro.dirichlet {
            fixed[i + ns] = true;
        }
        for &(s, ms) in &st.periodic {
            base_link[s] = (ms as i64, sign);
        }
        for &(s, ms) in &ro.periodic {
            base_link[s + ns] = ((ms + ns) as i64, sign);
        }
        Ok(Self {
            machine: m.clone(),
            mesh,
            pb,
            ns,
            nse,
            len,
            sign,
            region_of,
            f_pm,
            f_ph,
            gap_el,
            gap_r,
            gap_cos,
            gap_sin,
            base_link,
            fixed,
            mean_side_area,
            theta_offset: 0.0,
            calibrated: false,
            steel,
            magnets,
            magnet_area,
        })
    }

    fn prepare(&self, ws: &mut Workspace, k: i64) -> Result<()> {
        if ws.maps.contains_key(&k) {
            return Ok(());
        }
        if ws.maps.len() > 64 {
            ws.maps.clear();
        }
        let mm = &*self.mesh;
        let mut link = self.base_link.clone();
        let n = mm.slide_steps as i64;
        let ss = &mm.stator.sliding;
        let rs = &mm.rotor.sliding;
        for i in 0..n {
            let j = i + k;
            let wraps = j.div_euclid(n);
            let idx = (j - wraps * n) as usize;
            let f = if wraps % 2 != 0 { self.sign } else { 1.0 };
            link[rs[i as usize] + self.ns] = (ss[idx] as i64, f);
        }
        let map = make_dofmap(self.pb.n_nodes, &link, &self.fixed)?;
        let prep = Prepared::new(&self.pb, &map)?;
        ws.maps.insert(k, (map, prep));
        Ok(())
    }

    /// nearest whole node step
    pub fn position_index(&self, phi_deg: f64) -> i64 {
        (phi_deg / self.mesh.step_elec_deg()).round() as i64
    }

    pub fn position_deg(&self, k: i64) -> f64 {
        k as f64 * self.mesh.step_elec_deg()
    }

    pub fn solve(&self, ws: &mut Workspace, id: f64, iq: f64, k: i64, warm_start: bool) -> Result<PointResult> {
        let mut r = PointResult { id, iq, phi: self.position_deg(k), ..Default::default() };
        r.theta_e = r.phi * PI / 180.0 + self.theta_offset;
        let i_abc = dq_to_abc(id, iq, r.theta_e);
        let mut f = self.f_pm.clone();
        for ph in 0..3 {
            if i_abc[ph] != 0.0 {
                for (x, y) in f.iter_mut().zip(&self.f_ph[ph]) {
                    *x += i_abc[ph] * y;
                }
            }
        }
        self.prepare(ws, k)?;
        let (map, prep) = &ws.maps[&k];
        let a0 = if warm_start && !ws.a_last.is_empty() { Some(ws.a_last.as_slice()) } else { None };
        let mut a = std::mem::take(&mut ws.a);
        let st = NewtonSolver::solve(&self.pb, map, prep, &f, &mut a, a0, 40, 1e-6)?;
        ws.a_last.clone_from(&a);
        ws.a = a;
        r.iterations = st.iterations;
        r.converged = st.converged;
        r.lam_abc = self.flux_linkage(&ws.a);
        let dq0 = abc_to_dq0(&r.lam_abc, r.theta_e);
        r.lam_d = dq0[0];
        r.lam_q = dq0[1];
        r.lam_0 = dq0[2];
        r.torque = self.torque(&ws.a);
        Ok(r)
    }

    /// sets and returns theta_offset (rad)
    pub fn calibrate(&mut self, ws: &mut Workspace) -> Result<f64> {
        self.theta_offset = 0.0;
        let r = self.solve(ws, 0.0, 0.0, 0, false)?;
        let a = r.lam_abc;
        let (c1, s1) = (TWO_PI_3.cos(), TWO_PI_3.sin());
        // v = 2/3 (a + b e^{j 2pi/3} + c e^{-j 2pi/3})
        let re = 2.0 / 3.0 * (a[0] + a[1] * c1 + a[2] * c1);
        let im = 2.0 / 3.0 * (a[1] * s1 - a[2] * s1);
        if re.hypot(im) < 1e-12 {
            return Err(Error("no magnet flux links the winding: cannot find the d axis".into()));
        }
        self.theta_offset = im.atan2(re);
        self.calibrated = true;
        Ok(self.theta_offset)
    }

    pub fn calibrated(&self) -> bool {
        self.calibrated
    }
    pub fn theta_offset(&self) -> f64 {
        self.theta_offset
    }
    pub fn set_theta_offset(&mut self, t: f64) {
        self.theta_offset = t;
        self.calibrated = true;
    }

    /// Arkkio's method over the air-gap band
    pub fn torque(&self, a: &[f64]) -> f64 {
        let mut sum = 0.0;
        for i in 0..self.gap_el.len() {
            let e = self.gap_el[i];
            let (bx, by) = self.pb.flux_density(e, a);
            let br = bx * self.gap_cos[i] + by * self.gap_sin[i];
            let bt = -bx * self.gap_sin[i] + by * self.gap_cos[i];
            sum += self.gap_r[i] * br * bt * self.pb.shape[e].area;
        }
        let width = self.mesh.r_gap_out - self.mesh.r_gap_in;
        self.mesh.sectors as f64 * self.len / (MU0 * width) * sum
    }

    pub fn flux_linkage(&self, a: &[f64]) -> [f64; 3] {
        let mut lam = [0.0; 3];
        for (ph, l) in lam.iter_mut().enumerate() {
            let s: f64 = self.f_ph[ph].iter().zip(a).map(|(f, x)| f * x).sum();
            *l = self.mesh.sectors as f64 * self.len * s;
        }
        lam
    }

    /// B per element in the global frame (rotor elements turned by position k)
    pub fn flux_density(&self, a: &[f64], k: i64) -> Vec<[f32; 2]> {
        let ang = k as f64 * self.mesh.step_mech();
        let (sa, ca) = ang.sin_cos();
        (0..self.pb.tris.len())
            .map(|e| {
                let (mut x, mut y) = self.pb.flux_density(e, a);
                if e >= self.nse {
                    let xr = ca * x - sa * y;
                    let yr = sa * x + ca * y;
                    x = xr;
                    y = yr;
                }
                [x as f32, y as f32]
            })
            .collect()
    }

    /// B of every steel element in its own part's frame (stator or rotor), for iron loss.
    pub fn steel_flux(&self, a: &[f64]) -> Vec<[f32; 2]> {
        self.steel
            .iter()
            .map(|s| {
                let (x, y) = self.pb.flux_density(s.e, a);
                [x as f32, y as f32]
            })
            .collect()
    }

    pub fn has_steel_loss_data(&self) -> bool {
        self.steel.iter().any(|s| s.kh > 0.0 || s.kc > 0.0 || s.ke > 0.0)
    }

    /// Iron loss from steel flux densities sampled at `samples.len()` evenly spaced rotor positions
    /// over one electrical period (each sample from `steel_flux`). Harmonics of each B component
    /// are summed (orthogonal decomposition), so rotating fields count fully.
    pub fn core_loss(&self, samples: &[Vec<[f32; 2]>]) -> CoreLoss {
        let mut out = [0.0; 6];
        let n = samples.len();
        if n < 4 || self.steel.is_empty() {
            return out;
        }
        let (cs, sn) = dft_tables(n);
        let mut x = vec![0.0f64; n];
        let mut y = vec![0.0f64; n];
        for (i, s) in self.steel.iter().enumerate() {
            if s.kh == 0.0 && s.kc == 0.0 && s.ke == 0.0 {
                continue;
            }
            for k in 0..n {
                x[k] = samples[k][i][0] as f64;
                y[k] = samples[k][i][1] as f64;
            }
            let (mut h2, mut c2, mut e15) = (0.0, 0.0, 0.0);
            for h in 1..=n / 2 {
                let bx = harmonic(&x, h, &cs, &sn);
                let by = harmonic(&y, h, &cs, &sn);
                let hf = h as f64;
                h2 += hf * (bx * bx + by * by);
                c2 += hf * hf * (bx * bx + by * by);
                e15 += hf.powf(1.5) * (bx.powf(1.5) + by.powf(1.5));
            }
            let o = if s.rotor { 3 } else { 0 };
            out[o] += s.mass * s.kh * h2;
            out[o + 1] += s.mass * s.kc * c2;
            out[o + 2] += s.mass * s.ke * e15;
        }
        out
    }

    /// Iron loss density per element (W/kg, NaN outside steel) at `freq` Hz, from the same samples.
    pub fn core_loss_density(&self, samples: &[Vec<[f32; 2]>], freq: f64) -> Vec<f32> {
        let mut out = vec![f32::NAN; self.pb.tris.len()];
        let n = samples.len();
        if n < 4 {
            return out;
        }
        let (cs, sn) = dft_tables(n);
        let mut x = vec![0.0f64; n];
        let mut y = vec![0.0f64; n];
        for (i, s) in self.steel.iter().enumerate() {
            for k in 0..n {
                x[k] = samples[k][i][0] as f64;
                y[k] = samples[k][i][1] as f64;
            }
            let mut w = 0.0;
            for h in 1..=n / 2 {
                let bx = harmonic(&x, h, &cs, &sn);
                let by = harmonic(&y, h, &cs, &sn);
                let f = freq * h as f64;
                w += s.kh * f * (bx * bx + by * by) + s.kc * f * f * (bx * bx + by * by) + s.ke * f.powf(1.5) * (bx.powf(1.5) + by.powf(1.5));
            }
            out[s.e] = w as f32;
        }
        out
    }

    /// Steel mass of the full machine, kg: (stator, rotor).
    pub fn steel_mass(&self) -> (f64, f64) {
        let mut m = (0.0, 0.0);
        for s in &self.steel {
            if s.rotor {
                m.1 += s.mass;
            } else {
                m.0 += s.mass;
            }
        }
        m
    }

    /// Field along the magnetisation in every magnet element of a solution.
    pub fn magnet_state(&self, a: &[f64]) -> MagnetState {
        let mut st = MagnetState::default();
        if self.magnets.is_empty() {
            return MagnetState { h_min: 0.0, margin: 0.0, demag_pct: 0.0 };
        }
        let mut bad = 0.0;
        for m in &self.magnets {
            let h = self.magnet_h(m, a);
            st.h_min = st.h_min.min(h);
            st.margin = st.margin.min(h + m.hk);
            if h + m.hk < 0.0 {
                bad += m.area;
            }
        }
        st.demag_pct = 100.0 * bad / self.magnet_area.max(1e-30);
        st
    }

    /// Per element (H + knee field) in kA/m for magnets, NaN elsewhere.
    pub fn magnet_margin(&self, a: &[f64]) -> Vec<f32> {
        let mut out = vec![f32::NAN; self.pb.tris.len()];
        for m in &self.magnets {
            out[m.e] = ((self.magnet_h(m, a) + m.hk) / 1000.0) as f32;
        }
        out
    }

    /// The smallest knee field of the magnets, A/m.
    pub fn knee_field(&self) -> f64 {
        self.magnets.iter().map(|m| m.hk).fold(f64::INFINITY, f64::min).min(1e12)
    }

    fn magnet_h(&self, m: &MagnetElement, a: &[f64]) -> f64 {
        let (bx, by) = self.pb.flux_density(m.e, a);
        let bm = bx * m.mx + by * m.my;
        (bm - m.br) / (MU0 * m.mu_r)
    }

    /// Radial air-gap flux density over one electrical period at position k:
    /// (angle in deg elec from the stator's x axis, Br in T), `bins` samples.
    pub fn gap_flux(&self, a: &[f64], k: i64, bins: usize) -> (Vec<f64>, Vec<f64>) {
        let mm = &*self.mesh;
        let p = mm.pole_pairs as f64;
        let rot = k as f64 * mm.step_mech();
        let sector = mm.sector_angle;
        let mut sum = vec![0.0; bins];
        let mut wsum = vec![0.0; bins];
        let period = 2.0 * PI / p; // one electrical period, mechanical rad
        for (i, &e) in self.gap_el.iter().enumerate() {
            let (bx, by) = self.pb.flux_density(e, a);
            // own frame: radial component is rotation invariant
            let br = bx * self.gap_cos[i] + by * self.gap_sin[i];
            let mut ang = self.gap_sin[i].atan2(self.gap_cos[i]);
            if e >= self.nse {
                ang += rot;
            }
            // fold into the first sector
            let wraps = (ang / sector).floor();
            ang -= wraps * sector;
            let sign = if self.sign < 0.0 && (wraps as i64).rem_euclid(2) == 1 { -1.0 } else { 1.0 };
            let w = self.pb.shape[e].area;
            // spread over the electrical period by the sector copies
            let copies = (period / sector).round().max(1.0) as i64;
            for c in 0..copies {
                let s = if self.sign < 0.0 && c % 2 == 1 { -sign } else { sign };
                let ac = ang + c as f64 * sector;
                if ac >= period {
                    continue;
                }
                let b = ((ac / period * bins as f64) as usize).min(bins - 1);
                sum[b] += s * br * w;
                wsum[b] += w;
            }
        }
        let ang: Vec<f64> = (0..bins).map(|b| (b as f64 + 0.5) * 360.0 / bins as f64).collect();
        let mut val: Vec<f64> = (0..bins).map(|b| if wsum[b] > 0.0 { sum[b] / wsum[b] } else { f64::NAN }).collect();
        // fill empty bins from neighbours
        for b in 0..bins {
            if val[b].is_nan() {
                let (mut l, mut r) = (b, b);
                while val[l].is_nan() && l > 0 {
                    l -= 1;
                }
                while val[r].is_nan() && r + 1 < bins {
                    r += 1;
                }
                val[b] = match (val[l].is_nan(), val[r].is_nan()) {
                    (false, false) => 0.5 * (val[l] + val[r]),
                    (false, true) => val[l],
                    (true, false) => val[r],
                    _ => 0.0,
                };
            }
        }
        (ang, val)
    }

    /// node coordinates with the rotor turned to position k
    pub fn nodes_at(&self, k: i64) -> Vec<[f64; 2]> {
        let mut out = self.mesh.stator.nodes.clone();
        let ang = k as f64 * self.mesh.step_mech();
        let (sa, ca) = ang.sin_cos();
        out.extend(self.mesh.rotor.nodes.iter().map(|p| [ca * p[0] - sa * p[1], sa * p[0] + ca * p[1]]));
        out
    }

    /// DC estimate at 20 degC [ohm]
    pub fn phase_resistance(&self) -> f64 {
        let m = &self.machine;
        let wd = &m.winding;
        let st = &m.stator;
        if self.mean_side_area <= 0.0 {
            return 0.0;
        }
        let a_cond = wd.fill_factor * self.mean_side_area / wd.turns_per_coil as f64;
        let r_mid = (st.inner_diameter / 2.0 + st.slot_depth / 2.0) / 1000.0;
        let span = wd.coil_pitch as f64 * 2.0 * PI * r_mid / st.slots as f64;
        let turn = 2.0 * (self.len + wd.end_winding * span);
        // double layer: one coil per slot, slots / 3 coils per phase, split over the paths
        let n_series = st.slots as f64 / 3.0 * wd.turns_per_coil as f64 / wd.parallel_paths as f64;
        let r_path = RHO_CU * n_series * turn / a_cond;
        r_path / wd.parallel_paths as f64
    }

    pub fn mesh(&self) -> &MeshedMachine {
        &self.mesh
    }
    pub fn mesh_arc(&self) -> Arc<MeshedMachine> {
        self.mesh.clone()
    }
    pub fn problem(&self) -> &FemProblem {
        &self.pb
    }
    pub fn stator_nodes(&self) -> usize {
        self.ns
    }
    pub fn stator_elements(&self) -> usize {
        self.nse
    }
    pub fn element_regions(&self) -> &[Region] {
        &self.region_of
    }
    pub fn pole_pairs(&self) -> i32 {
        self.mesh.pole_pairs
    }
    pub fn machine(&self) -> &Machine {
        &self.machine
    }
}

fn dft_tables(n: usize) -> (Vec<f64>, Vec<f64>) {
    let w = 2.0 * PI / n as f64;
    ((0..n).map(|k| (w * k as f64).cos()).collect(), (0..n).map(|k| (w * k as f64).sin()).collect())
}

/// Peak amplitude of harmonic h of an evenly sampled period.
fn harmonic(v: &[f64], h: usize, cs: &[f64], sn: &[f64]) -> f64 {
    let n = v.len();
    let (mut re, mut im) = (0.0, 0.0);
    for (k, x) in v.iter().enumerate() {
        let j = (h * k) % n;
        re += x * cs[j];
        im += x * sn[j];
    }
    let scale = if 2 * h == n { 1.0 } else { 2.0 };
    scale * re.hypot(im) / n as f64
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::geometry::build_mesh;
    use crate::project::{example_ipm, example_spm, Project};

    #[test]
    fn dq_round_trip() {
        let th = 0.7;
        let abc = dq_to_abc(3.0, -2.0, th);
        let dq0 = abc_to_dq0(&abc, th);
        assert!((dq0[0] - 3.0).abs() < 1e-12 && (dq0[1] + 2.0).abs() < 1e-12 && dq0[2].abs() < 1e-12);
    }

    fn check_machine(mut p: Project, name: &str) {
        p.mesh.gap_step = 2.0; // coarse and quick
        let m = p.machine.as_ref().unwrap();
        let mesh = Arc::new(build_mesh(m, &p.mesh).unwrap());
        let mut model = MachineModel::new(m, mesh, &p.custom_materials).unwrap();
        let mut ws = Workspace::default();
        let t0 = std::time::Instant::now();
        let off = model.calibrate(&mut ws).unwrap();
        let r0 = model.solve(&mut ws, 0.0, 0.0, 0, true).unwrap();
        eprintln!("{name}: offset {:.2} deg, no load ld {:.5} lq {:.2e} ({:.2} s)", off * 180.0 / PI, r0.lam_d, r0.lam_q, t0.elapsed().as_secs_f64());
        assert!(r0.lam_q.abs() < 0.02 * r0.lam_d.abs() && r0.lam_d > 0.0);
        let i = p.sweep.iq_max * 0.5;
        let steps = 6;
        let (mut t, mut tdq) = (0.0, 0.0);
        for s in 0..steps {
            let phi = s as f64 * 60.0 / steps as f64;
            let r = model.solve(&mut ws, 0.0, i, model.position_index(phi), true).unwrap();
            t += r.torque / steps as f64;
            tdq += 1.5 * model.pole_pairs() as f64 * (r.lam_d * i) / steps as f64;
        }
        eprintln!("{name}: T {t:.4} vs dq {tdq:.4} N m, R = {:.4} ohm ({:.2} s)", model.phase_resistance(), t0.elapsed().as_secs_f64());
        assert!(t > 0.0);
        assert!((t - tdq).abs() < 0.05 * t.abs());
        let rn = model.solve(&mut ws, 0.0, -i, 0, true).unwrap();
        assert!(rn.torque < 0.0);
        // magnets: no load is safe, and strong negative d current pushes them down
        let r0 = model.solve(&mut ws, 0.0, 0.0, 0, true).unwrap();
        let st0 = model.magnet_state(&ws.a);
        let _ = r0;
        model.solve(&mut ws, -4.0 * i, 0.0, 0, true).unwrap();
        let st1 = model.magnet_state(&ws.a);
        eprintln!("{name}: magnet H min {:.0} -> {:.0} kA/m, knee {:.0} kA/m", st0.h_min / 1e3, st1.h_min / 1e3, model.knee_field() / 1e3);
        assert!(st0.demag_pct == 0.0 && st1.h_min < st0.h_min);
        // iron loss over one period at no load
        let n_period = (360.0 / model.mesh().step_elec_deg()).round() as i64;
        let stride = (n_period / 36).max(1);
        let mut samples = Vec::new();
        let mut k = 0;
        while k < n_period {
            model.solve(&mut ws, 0.0, 0.0, k, true).unwrap();
            samples.push(model.steel_flux(&ws.a));
            k += stride;
        }
        let c = model.core_loss(&samples);
        let f = 100.0;
        let ps = c[0] * f + c[1] * f * f + c[2] * f.powf(1.5);
        let pr = c[3] * f + c[4] * f * f + c[5] * f.powf(1.5);
        let (ms, mr) = model.steel_mass();
        eprintln!("{name}: no-load iron loss at 100 Hz: stator {ps:.1} W ({ms:.2} kg), rotor {pr:.2} W ({mr:.2} kg)");
        assert!(ps > 0.0 && ps / ms < 20.0 && pr < ps);
        let (ang, br) = model.gap_flux(&ws.a, 0, 180);
        let peak = br.iter().fold(0.0f64, |m, b| m.max(b.abs()));
        eprintln!("{name}: air-gap Br peak {peak:.2} T over {} bins", ang.len());
        assert!(peak > 0.3 && peak < 2.0);
    }

    #[test]
    fn ipm_torque() {
        check_machine(example_ipm(), "IPM");
    }

    #[test]
    fn spm_torque() {
        check_machine(example_spm(), "SPM");
    }
}
