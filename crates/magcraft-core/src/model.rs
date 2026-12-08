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
