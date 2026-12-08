//! Parametric sweep: design variants x current grid x rotor positions, on worker threads.
use std::collections::HashSet;
use std::path::{Path, PathBuf};
use std::sync::atomic::{AtomicBool, AtomicUsize, Ordering};
use std::sync::{Arc, Mutex};
use std::thread::JoinHandle;
use std::time::Instant;

use crate::geometry::build_mesh;
use crate::model::{MachineModel, Workspace};
use crate::project::{find_param, Priority, Project, SweepSettings};
use crate::model::MagnetState;
use crate::results::{native_to_dq, sweep_axes, NoLoad, PointSeries, SweepResult, VariantResult};
use crate::util::{clock_time, default_threads, duration_text, fmt_g, set_process_priority, timestamp_readable, write_text};
use crate::{Error, Result, PI};

/// Rotor position indices for the sweep settings (whole node steps of `step` deg elec).
pub fn sweep_positions(s: &SweepSettings, step: f64) -> Vec<i64> {
    let (mut a, mut b) = (s.angle_start, s.angle_stop);
    let h = s.angle_step.max(step);
    if b < a {
        std::mem::swap(&mut a, &mut b);
    }
    let n = ((b - a) / h + 1e-9).floor() as i64;
    let mut seen = HashSet::new();
    let mut ks = Vec::new();
    for i in 0..=n {
        let k = ((a + i as f64 * h) / step).round() as i64;
        if seen.insert(k) {
            ks.push(k);
        }
    }
    if ks.is_empty() {
        ks.push((a / step).round() as i64);
    }
    ks
}

/// Rotor positions per electrical period of a mesh.
pub fn period_steps(step_elec_deg: f64) -> i64 {
    (360.0 / step_elec_deg).round().max(1.0) as i64
}

/// Field solutions per design: (rotor positions per current point, no-load positions).
/// With iron loss on, each point also gets about 36 positions over one electrical period.
pub fn solve_counts(s: &SweepSettings, step: f64, iron_loss: bool) -> (usize, usize) {
    let ks = sweep_positions(s, step);
    let Some(&k0) = ks.first() else { return (0, 0) };
    let n = period_steps(step);
    let mut all = ks;
    if iron_loss {
        all.extend(period_positions(n, k0, 36));
    }
    all.sort_unstable();
    all.dedup();
    (all.len(), period_positions(n, 0, 180).len())
}

/// Evenly spaced positions over one electrical period starting at k0: about `target` of them,
/// using a whole divisor of the period so that the spacing is exact.
pub fn period_positions(n_period: i64, k0: i64, target: i64) -> Vec<i64> {
    let mut stride = 1;
    for d in 1..=n_period {
        if n_period % d == 0 && n_period / d >= target {
            stride = d;
        }
    }
    (0..n_period / stride).map(|j| k0 + j * stride).collect()
}

/// (label, project) per design value; one "Base design" without a design variable.
pub fn design_variants(p: &Project) -> Vec<(String, Project)> {
    let prm = if p.sweep.design_variable.is_empty() { None } else { find_param(&p.sweep.design_variable) };
    match prm {
        Some(prm) if !p.sweep.design_values.is_empty() => p
            .sweep
            .design_values
            .iter()
            .map(|&v| {
                let mut q = p.clone();
                prm.set(&mut q, v);
                let label = format!("{} = {} {}", prm.label, fmt_g(prm.get(&q)), prm.unit);
                (label.trim_end().to_string(), q)
            })
            .collect(),
        _ => vec![("Base design".into(), p.clone())],
    }
}

#[derive(Debug, Clone, Default)]
pub struct SweepStatus {
    pub running: bool,
    pub finished: bool,
    pub done: usize,
    pub total: usize,
    pub elapsed: f64,
    /// seconds, negative = unknown
    pub eta: f64,
    pub stage: String,
    pub error: String,
    pub folder: PathBuf,
}

#[derive(Default)]
struct Inner {
    st: SweepStatus,
    log_new: Vec<String>,
    log_all: Vec<String>,
    result: Option<SweepResult>,
    /// bumped on every change of the result, for cheap polling
    revision: u64,
}

type LogFn = Box<dyn Fn(&str) + Send + Sync>;

struct Shared {
    mu: Mutex<Inner>,
    cancel: AtomicBool,
    on_log: Option<LogFn>,
}

impl Shared {
    fn log(&self, s: &str) {
        let line = format!("[{}] {}", clock_time(), s);
        {
            let mut g = self.mu.lock().unwrap();
            g.log_new.push(line.clone());
            g.log_all.push(line.clone());
        }
        if let Some(f) = &self.on_log {
            f(&line);
        }
    }
    fn cancelled(&self) -> bool {
        self.cancel.load(Ordering::Relaxed)
    }
}

/// Runs a sweep on a background thread; poll `status`, `take_log` and `snapshot` from the UI.
pub struct SweepRunner {
    shared: Arc<Shared>,
    thread: Option<JoinHandle<()>>,
}

impl Default for SweepRunner {
    fn default() -> Self {
        Self::new(None)
    }
}

impl SweepRunner {
    pub fn new(on_log: Option<LogFn>) -> Self {
        Self {
            shared: Arc::new(Shared { mu: Mutex::new(Inner::default()), cancel: AtomicBool::new(false), on_log }),
            thread: None,
        }
    }

    pub fn running(&self) -> bool {
        self.thread.as_ref().is_some_and(|t| !t.is_finished())
    }

    pub fn start(&mut self, p: Project, folder: PathBuf) {
        if self.running() {
            return;
        }
        self.wait();
        self.shared.cancel.store(false, Ordering::Relaxed);
        {
            let mut g = self.shared.mu.lock().unwrap();
            *g = Inner::default();
            g.st.running = true;
            g.st.folder = folder.clone();
            g.st.stage = "Starting".into();
            g.st.eta = -1.0;
        }
        let sh = self.shared.clone();
        self.thread = Some(std::thread::spawn(move || run(sh, p, folder)));
    }

    pub fn cancel(&self) {
        self.shared.cancel.store(true, Ordering::Relaxed);
    }

    pub fn wait(&mut self) {
        if let Some(t) = self.thread.take() {
            let _ = t.join();
        }
    }

    pub fn status(&self) -> SweepStatus {
        self.shared.mu.lock().unwrap().st.clone()
    }

    pub fn take_log(&self) -> Vec<String> {
        std::mem::take(&mut self.shared.mu.lock().unwrap().log_new)
    }

    pub fn revision(&self) -> u64 {
        self.shared.mu.lock().unwrap().revision
    }

    /// a copy of the results so far
    pub fn snapshot(&self) -> Option<SweepResult> {
        self.shared.mu.lock().unwrap().result.clone()
    }
}

impl Drop for SweepRunner {
    fn drop(&mut self) {
        self.cancel();
        self.wait();
    }
}

fn run(sh: Arc<Shared>, p: Project, folder: PathBuf) {
    let clock = Instant::now();
    let outcome = run_inner(&sh, &p, &folder, &clock);
    if let Err(e) = &outcome {
        sh.log(&format!("Error: {e}"));
        sh.mu.lock().unwrap().st.error = e.0.clone();
    }
    set_process_priority(Priority::Normal);
    let mut g = sh.mu.lock().unwrap();
    g.st.running = false;
    g.st.finished = true;
    g.st.elapsed = clock.elapsed().as_secs_f64();
    g.st.eta = 0.0;
    g.st.stage = if !g.st.error.is_empty() {
        "Failed".into()
    } else if sh.cancelled() {
        "Stopped".into()
    } else {
        "Finished".into()
    };
    g.revision += 1;
}

fn run_inner(sh: &Shared, p: &Project, folder: &Path, clock: &Instant) -> Result<()> {
    let (axis1, axis2) = sweep_axes(&p.sweep);
    let (n1, n2) = (axis1.len(), axis2.len());
    if p.machine.is_none() {
        return Err(Error("the project has no machine yet".into()));
    }
    set_process_priority(p.sweep.priority);
    let variants = design_variants(p);
    let threads = if p.sweep.threads > 0 { p.sweep.threads as usize } else { default_threads() };
    let threads = threads.min(n1 * n2).max(1);
    sh.log(&format!(
        "Parametric sweep: {} design(s) x {} x {} current points, {} worker thread(s)",
        variants.len(),
        n1,
        n2,
        threads
    ));
    {
        let mut res = SweepResult {
            project: p.clone(),
            mode: Some(p.sweep.mode),
            started: timestamp_readable(),
            folder: folder.to_path_buf(),
            axis1: axis1.clone(),
            axis2: axis2.clone(),
            ..Default::default()
        };
        let prm = find_param(&p.sweep.design_variable);
        for (label, q) in &variants {
            let mut v = VariantResult { label: label.clone(), sectors: 1, ..Default::default() };
            v.value = match prm {
                Some(prm) if !p.sweep.design_values.is_empty() => prm.get(q),
                _ => 0.0,
            };
            for a in 0..n1 {
                for b in 0..n2 {
                    let (id, iq) = native_to_dq(p.sweep.mode, axis1[a], axis2[b]);
                    v.points.push(PointSeries::new(id, iq));
                }
            }
            res.variants.push(v);
        }
        let mut g = sh.mu.lock().unwrap();
        g.result = Some(res);
        g.revision += 1;
    }
    // positions use the first variant's mesh step (the same for all: it depends on the pole count and gap step)
    let mut positions_set = false;
    for (vi, (label, q)) in variants.iter().enumerate() {
        if sh.cancelled() {
            break;
        }
        sh.mu.lock().unwrap().st.stage = format!("Meshing design {} of {}", vi + 1, variants.len());
        sh.log(&format!("Design {}/{}: {}", vi + 1, variants.len(), label));
        let machine = q.machine.as_ref().unwrap();
        let mesh = match build_mesh(machine, &q.mesh) {
            Ok(m) => Arc::new(m),
            Err(e) => {
                sh.log(&format!("  mesh failed: {e}"));
                let mut g = sh.mu.lock().unwrap();
                if let Some(r) = g.result.as_mut() {
                    r.variants[vi].error = e.0;
                }
                g.revision += 1;
                continue;
            }
        };
        let mut model = MachineModel::new(machine, mesh.clone(), &q.custom_materials)?;
        let ks = sweep_positions(&q.sweep, mesh.step_elec_deg());
        let n_period = period_steps(mesh.step_elec_deg());
        // iron loss needs B over a full electrical period: about 36 positions (10 deg elec)
        let kl: Vec<i64> =
            if q.sweep.iron_loss && model.has_steel_loss_data() { period_positions(n_period, ks[0], 36) } else { Vec::new() };
        let kn = period_positions(n_period, 0, 180);
        let mut all: Vec<i64> = ks.iter().chain(kl.iter()).copied().collect();
        all.sort_unstable();
        all.dedup();
        let per_design = n1 * n2 * all.len() + kn.len();
        if !positions_set {
            let mut g = sh.mu.lock().unwrap();
            if let Some(r) = g.result.as_mut() {
                r.positions = ks.iter().map(|&k| model.position_deg(k)).collect();
            }
            g.st.total = variants.len() * per_design;
            positions_set = true;
        }
        sh.log(&format!(
            "  mesh: {} nodes, {} elements, 1/{} of the machine{}, step {} deg elec",
            mesh.node_count(),
            mesh.element_count(),
            mesh.sectors,
            if mesh.antiperiodic { " (antiperiodic)" } else { "" },
            crate::util::fmt_gp(mesh.step_elec_deg(), 3)
        ));
        let mut ws0 = Workspace::default();
        let off = model.calibrate(&mut ws0)?;
        sh.log(&format!("  d axis at {:.2} deg elec (no-load solve)", off * 180.0 / PI));
        {
            let mut g = sh.mu.lock().unwrap();
            if let Some(r) = g.result.as_mut() {
                let v = &mut r.variants[vi];
                v.nodes = mesh.node_count();
                v.elements = mesh.element_count();
                v.sectors = mesh.sectors;
                v.antiperiodic = mesh.antiperiodic;
                v.theta_offset = off;
                v.resistance = model.phase_resistance();
                v.step_elec = mesh.step_elec_deg();
                v.knee = model.knee_field();
                let (ms, mr) = model.steel_mass();
                v.mass_stator = ms;
                v.mass_rotor = mr;
            }
            g.st.stage = format!("No-load run, design {} of {}", vi + 1, variants.len());
            g.revision += 1;
        }
        // open circuit over one electrical period (cogging, back-EMF, air-gap field, no-load loss)
        match no_load(sh, &model, &kn, threads) {
            Ok(Some(nl)) => {
                let mut g = sh.mu.lock().unwrap();
                if let Some(r) = g.result.as_mut() {
                    r.variants[vi].noload = Some(nl);
                }
                g.revision += 1;
            }
            Ok(None) => {}
            Err(e) => sh.log(&format!("  no-load run failed: {e}")),
        }
        {
            let mut g = sh.mu.lock().unwrap();
            g.st.stage = format!("Solving design {} of {}", vi + 1, variants.len());
            g.revision += 1;
        }
        if !kl.is_empty() {
            sh.log(&format!("  iron loss from {} positions over one electrical period per point", kl.len()));
        }
        let next = AtomicUsize::new(0);
        let model = &model;
        let worker = || -> Result<()> {
            let mut ws = Workspace::default();
            loop {
                let idx = next.fetch_add(1, Ordering::Relaxed);
                if idx >= n1 * n2 || sh.cancelled() {
                    return Ok(());
                }
                let mut ps = {
                    let g = sh.mu.lock().unwrap();
                    let pt = &g.result.as_ref().unwrap().variants[vi].points[idx];
                    PointSeries::new(pt.id, pt.iq)
                };
                let sw = Instant::now();
                let (mut ik, mut il) = (0usize, 0usize);
                let mut samples = Vec::with_capacity(kl.len());
                let mut mag = MagnetState::default();
                for &k in &all {
                    if sh.cancelled() {
                        break;
                    }
                    let r = model.solve(&mut ws, ps.id, ps.iq, k, true)?;
                    ps.max_iterations = ps.max_iterations.max(r.iterations);
                    ps.converged = ps.converged && r.converged;
                    mag.merge(&model.magnet_state(&ws.a));
                    if ik < ks.len() && ks[ik] == k {
                        ik += 1;
                        ps.phi.push(r.phi);
                        ps.torque.push(r.torque);
                        ps.lam_a.push(r.lam_abc[0]);
                        ps.lam_b.push(r.lam_abc[1]);
                        ps.lam_c.push(r.lam_abc[2]);
                        ps.lam_d.push(r.lam_d);
                        ps.lam_q.push(r.lam_q);
                    }
                    if il < kl.len() && kl[il] == k {
                        il += 1;
                        samples.push(model.steel_flux(&ws.a));
                    }
                    sh.mu.lock().unwrap().st.done += 1;
                }
                if sh.cancelled() {
                    return Ok(());
                }
                if samples.len() == kl.len() && !kl.is_empty() {
                    ps.core = model.core_loss(&samples);
                }
                if mag.margin.is_finite() {
                    ps.h_min = mag.h_min;
                    ps.margin = mag.margin;
                    ps.demag_pct = mag.demag_pct;
                }
                ps.seconds = sw.elapsed().as_secs_f64();
                ps.done = true;
                ps.summarize();
                if !ps.converged {
                    sh.log(&format!(
                        "  warning: Id {} A, Iq {} A did not fully converge",
                        crate::util::fmt_gp(ps.id, 4),
                        crate::util::fmt_gp(ps.iq, 4)
                    ));
                }
                let mut g = sh.mu.lock().unwrap();
                g.result.as_mut().unwrap().variants[vi].points[idx] = ps;
                let el = clock.elapsed().as_secs_f64();
                g.st.elapsed = el;
                g.st.eta =
                    if g.st.done > 0 { el / g.st.done as f64 * (g.st.total.saturating_sub(g.st.done)) as f64 } else { -1.0 };
                g.revision += 1;
            }
        };
        let errors: Vec<Error> = std::thread::scope(|s| {
            let handles: Vec<_> = (1..threads).map(|_| s.spawn(worker)).collect();
            let mut errs = Vec::new();
            if let Err(e) = worker() {
                errs.push(e);
            }
            for h in handles {
                match h.join() {
                    Ok(Err(e)) => errs.push(e),
                    Err(_) => errs.push(Error("a worker thread stopped unexpectedly".into())),
                    _ => {}
                }
            }
            errs
        });
        if let Some(e) = errors.into_iter().next() {
            sh.log(&format!("  solver failed: {e}"));
            let mut g = sh.mu.lock().unwrap();
            if let Some(r) = g.result.as_mut() {
                r.variants[vi].error = e.0;
            }
        }
    }
    let seconds = clock.elapsed().as_secs_f64();
    let copy = {
        let mut g = sh.mu.lock().unwrap();
        g.st.stage = "Saving".into();
        let r = g.result.as_mut().unwrap();
        r.cancelled = sh.cancelled();
        r.finished = timestamp_readable();
        r.seconds = seconds;
        let c = r.clone();
        g.revision += 1;
        c
    };
    copy.save(folder)?;
    let all = sh.mu.lock().unwrap().log_all.clone();
    sh.log(&format!(
        "{} in {}. Results: {}",
        if sh.cancelled() { "Stopped" } else { "Finished" },
        duration_text(seconds),
        folder.display()
    ));
    let mut text = all.join("\n");
    text.push('\n');
    write_text(&folder.join("log.txt"), &text)?;
    Ok(())
}

/// Zero-current solves over one electrical period, split over the worker threads.
fn no_load(sh: &Shared, model: &MachineModel, kn: &[i64], threads: usize) -> Result<Option<NoLoad>> {
    let n = kn.len();
    if n < 8 {
        return Ok(None);
    }
    let chunks = threads.clamp(1, 8);
    let per = n.div_ceil(chunks);
    type Row = (f64, f64, [f64; 3], f64, Vec<[f32; 2]>);
    let rows: Vec<Result<Vec<(usize, Row)>>> = std::thread::scope(|s| {
        let hs: Vec<_> = (0..chunks)
            .map(|c| {
                s.spawn(move || -> Result<Vec<(usize, Row)>> {
                    let mut ws = Workspace::default();
                    let mut out = Vec::new();
                    for j in c * per..((c + 1) * per).min(n) {
                        if sh.cancelled() {
                            break;
                        }
                        let r = model.solve(&mut ws, 0.0, 0.0, kn[j], true)?;
                        let st = model.magnet_state(&ws.a);
                        out.push((j, (r.phi, r.torque, r.lam_abc, r.lam_d, model.steel_flux(&ws.a))));
                        let mut g = sh.mu.lock().unwrap();
                        g.st.done += 1;
                        drop(g);
                        let _ = st;
                    }
                    Ok(out)
                })
            })
            .collect();
        hs.into_iter().map(|h| h.join().unwrap_or_else(|_| Err(Error("a worker thread stopped".into())))).collect()
    });
    let mut all: Vec<Option<Row>> = vec![None; n];
    for r in rows {
        for (j, row) in r? {
            all[j] = Some(row);
        }
    }
    if all.iter().any(|r| r.is_none()) {
        return Ok(None); // cancelled
    }
    let all: Vec<Row> = all.into_iter().map(|r| r.unwrap()).collect();
    let mut nl = NoLoad::default();
    let base = all[0].0;
    for (phi, t, lam, _, _) in &all {
        nl.phi.push(phi - base);
        nl.torque.push(*t);
        nl.lam_a.push(lam[0]);
        nl.lam_b.push(lam[1]);
        nl.lam_c.push(lam[2]);
    }
    nl.lam_pm = all.iter().map(|r| r.3).sum::<f64>() / n as f64;
    let samples: Vec<Vec<[f32; 2]>> = all.into_iter().map(|r| r.4).collect();
    nl.core = model.core_loss(&samples);
    // air-gap field and magnet state at the first position
    let mut ws = Workspace::default();
    model.solve(&mut ws, 0.0, 0.0, kn[0], false)?;
    let (ga, gb) = model.gap_flux(&ws.a, kn[0], 360);
    nl.gap_angle = ga;
    nl.gap_b = gb;
    let st = model.magnet_state(&ws.a);
    nl.h_min = st.h_min;
    nl.margin = st.margin;
    Ok(Some(nl))
}

/// Runs a sweep to the end on this thread's behalf (CLI).
pub fn run_sweep(p: &Project, folder: &Path, log: impl Fn(&str) + Send + Sync + 'static) -> Result<SweepResult> {
    let mut r = SweepRunner::new(Some(Box::new(log)));
    r.start(p.clone(), folder.to_path_buf());
    r.wait();
    let st = r.status();
    if !st.error.is_empty() {
        return Err(Error(st.error));
    }
    let mut s = r.snapshot().unwrap_or_default();
    s.folder = folder.to_path_buf();
    Ok(s)
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::project::example_spm;

    #[test]
    fn period() {
        assert_eq!(period_steps(1.0), 360);
        let k = period_positions(360, 5, 36);
        assert_eq!(k.len(), 36);
        assert_eq!(k[1] - k[0], 10);
        assert_eq!(period_positions(144, 0, 180).len(), 144);
    }

    #[test]
    fn positions() {
        let s = SweepSettings { angle_start: 0.0, angle_stop: 60.0, angle_step: 2.0, ..Default::default() };
        let ks = sweep_positions(&s, 1.0);
        assert_eq!(ks.len(), 31);
        assert_eq!(ks[1], 2);
    }

    #[test]
    fn small_sweep() {
        // one tiny sweep: 2 x 2 points, 3 positions, two designs
        let mut p = example_spm();
        p.mesh.gap_step = 2.0;
        p.sweep.id_steps = 2;
        p.sweep.iq_steps = 2;
        p.sweep.angle_stop = 8.0;
        p.sweep.angle_step = 4.0;
        p.sweep.threads = 2;
        p.sweep.design_variable = "rotor.magnet_thickness".into();
        p.sweep.design_values = vec![3.0, 3.5];
        let dir = std::env::temp_dir().join(format!("magcraft_test_{}", std::process::id()));
        let r = run_sweep(&p, &dir, |_| {}).unwrap();
        assert_eq!(r.variants.len(), 2);
        assert!(r.variants.iter().all(|v| v.points.iter().all(|pt| pt.done && pt.torque.len() == 3)));
        assert_eq!(r.variants[0].label, "Magnet thickness = 3 mm");
        let back = SweepResult::load(&dir).unwrap();
        assert_eq!(back.variants[1].points[3].torque, r.variants[1].points[3].torque);
        assert!(dir.join("summary_02_Magnet_thickness___3.5_mm.csv").exists());
        let d = crate::results::analyze_drive(&back, 0, &back.project.drive);
        assert!(d.max_torque > 0.0);
        // no-load run, iron loss and magnet data
        let v = &back.variants[0];
        let nl = v.noload.as_ref().expect("no-load run");
        assert_eq!(nl.phi.len(), nl.torque.len());
        let e = nl.emf(back.pole_pairs(), 1000.0);
        assert!(e.line_rms > 0.0 && e.thd < 50.0);
        assert!(v.has_iron_loss() && v.has_magnet_data());
        assert!(d.iron_loss && d.envelope.iter().any(|o| o.fe_loss > 0.0));
        assert!(dir.join("lut_01.m").exists());
        let _ = std::fs::remove_dir_all(&dir);
    }
}
