//! Sweep results and what is derived from them (maps, MTPA, torque-speed envelope).
use std::path::{Path, PathBuf};

use serde_json::{json, Map, Value};

use crate::project::{CurrentMode, DriveSettings, Project, SweepSettings};
use crate::util::{file_safe, fmt_g, read_text, write_text};
use crate::{Error, Result, PI};

/// One current point over all rotor positions.
#[derive(Debug, Clone, Default)]
pub struct PointSeries {
    pub id: f64,
    pub iq: f64,
    pub phi: Vec<f64>,
    pub torque: Vec<f64>,
    pub lam_a: Vec<f64>,
    pub lam_b: Vec<f64>,
    pub lam_c: Vec<f64>,
    pub lam_d: Vec<f64>,
    pub lam_q: Vec<f64>,
    /// N m
    pub t_mean: f64,
    /// N m, peak to peak
    pub t_ripple: f64,
    pub ld_mean: f64,
    pub lq_mean: f64,
    pub max_iterations: usize,
    pub converged: bool,
    pub seconds: f64,
    pub done: bool,
}

impl PointSeries {
    pub fn new(id: f64, iq: f64) -> Self {
        Self { id, iq, converged: true, ..Default::default() }
    }
    pub fn summarize(&mut self) {
        if self.torque.is_empty() {
            return;
        }
        let n = self.torque.len() as f64;
        self.t_mean = self.torque.iter().sum::<f64>() / n;
        let lo = self.torque.iter().cloned().fold(f64::INFINITY, f64::min);
        let hi = self.torque.iter().cloned().fold(f64::NEG_INFINITY, f64::max);
        self.t_ripple = hi - lo;
        self.ld_mean = self.lam_d.iter().sum::<f64>() / n;
        self.lq_mean = self.lam_q.iter().sum::<f64>() / n;
    }
    pub fn current(&self) -> f64 {
        self.id.hypot(self.iq)
    }
}

#[derive(Debug, Clone, Default)]
pub struct VariantResult {
    /// "Magnet width = 13 mm" or "Base design"
    pub label: String,
    pub value: f64,
    pub nodes: usize,
    pub elements: usize,
    pub sectors: i32,
    pub antiperiodic: bool,
    /// rad
    pub theta_offset: f64,
    /// ohm, used for the drive analysis
    pub resistance: f64,
    /// deg
    pub step_elec: f64,
    /// axis2 fastest: index = i1 * n2 + i2
    pub points: Vec<PointSeries>,
    pub error: String,
}

#[derive(Debug, Clone, Default)]
pub struct SweepResult {
    pub project: Project,
    pub mode: Option<CurrentMode>,
    /// DQ: id, iq.  Polar: I, gamma (deg)
    pub axis1: Vec<f64>,
    pub axis2: Vec<f64>,
    /// deg elec
    pub positions: Vec<f64>,
    pub variants: Vec<VariantResult>,
    pub started: String,
    pub finished: String,
    pub seconds: f64,
    pub cancelled: bool,
    pub folder: PathBuf,
}

pub fn linspace(a: f64, b: f64, n: i32) -> Vec<f64> {
    if n <= 1 {
        return vec![a];
    }
    (0..n).map(|i| a + (b - a) * i as f64 / (n - 1) as f64).collect()
}

/// grid axes of the sweep settings
pub fn sweep_axes(s: &SweepSettings) -> (Vec<f64>, Vec<f64>) {
    match s.mode {
        CurrentMode::DQ => (linspace(s.id_min, s.id_max, s.id_steps), linspace(s.iq_min, s.iq_max, s.iq_steps)),
        CurrentMode::Polar => (linspace(s.i_min, s.i_max, s.i_steps), linspace(s.gamma_min, s.gamma_max, s.gamma_steps)),
    }
}

pub fn native_to_dq(mode: CurrentMode, a1: f64, a2: f64) -> (f64, f64) {
    match mode {
        CurrentMode::DQ => (a1, a2),
        CurrentMode::Polar => {
            let g = a2 * PI / 180.0;
            (-a1 * g.sin(), a1 * g.cos())
        }
    }
}

/// Mean quantity on the grid by (i1, i2); which: 0 torque, 1 ripple, 2 lam_d, 3 lam_q. NaN when not solved.
pub fn grid_value(v: &VariantResult, i1: usize, i2: usize, n2: usize, which: usize) -> f64 {
    let k = i1 * n2 + i2;
    match v.points.get(k) {
        Some(p) if p.done => match which {
            0 => p.t_mean,
            1 => p.t_ripple,
            2 => p.ld_mean,
            _ => p.lq_mean,
        },
        _ => f64::NAN,
    }
}

fn arr(v: &Value, k: &str) -> Vec<f64> {
    v.get(k).and_then(|a| a.as_array()).map(|a| a.iter().filter_map(|x| x.as_f64()).collect()).unwrap_or_default()
}
fn f(v: &Value, k: &str, d: f64) -> f64 {
    v.get(k).and_then(|x| x.as_f64()).unwrap_or(d)
}
fn s(v: &Value, k: &str) -> String {
    v.get(k).and_then(|x| x.as_str()).unwrap_or("").to_string()
}
fn b(v: &Value, k: &str, d: bool) -> bool {
    v.get(k).and_then(|x| x.as_bool()).unwrap_or(d)
}

impl SweepResult {
    pub fn mode(&self) -> CurrentMode {
        self.mode.unwrap_or(CurrentMode::DQ)
    }

    pub fn to_json(&self) -> String {
        let mut j = Map::new();
        j.insert("format".into(), json!("magcraft-results"));
        j.insert("version".into(), json!(1));
        j.insert("started".into(), json!(self.started));
        j.insert("finished".into(), json!(self.finished));
        j.insert("seconds".into(), json!(self.seconds));
        j.insert("cancelled".into(), json!(self.cancelled));
        j.insert("mode".into(), json!(if self.mode() == CurrentMode::DQ { "dq" } else { "polar" }));
        j.insert("axis1".into(), json!(self.axis1));
        j.insert("axis2".into(), json!(self.axis2));
        j.insert("positions".into(), json!(self.positions));
        j.insert("project".into(), self.project.to_value());
        let mut vs = Vec::new();
        for v in &self.variants {
            let mut jv = Map::new();
            jv.insert("label".into(), json!(v.label));
            jv.insert("value".into(), json!(v.value));
            jv.insert("nodes".into(), json!(v.nodes));
            jv.insert("elements".into(), json!(v.elements));
            jv.insert("sectors".into(), json!(v.sectors));
            jv.insert("antiperiodic".into(), json!(v.antiperiodic));
            jv.insert("theta_offset".into(), json!(v.theta_offset));
            jv.insert("resistance".into(), json!(v.resistance));
            jv.insert("step_elec".into(), json!(v.step_elec));
            jv.insert("error".into(), json!(v.error));
            let ps: Vec<Value> = v
                .points
                .iter()
                .map(|p| {
                    let mut jp = Map::new();
                    jp.insert("id".into(), json!(p.id));
                    jp.insert("iq".into(), json!(p.iq));
                    jp.insert("done".into(), json!(p.done));
                    jp.insert("converged".into(), json!(p.converged));
                    jp.insert("max_iterations".into(), json!(p.max_iterations));
                    jp.insert("seconds".into(), json!(p.seconds));
                    jp.insert("phi".into(), json!(p.phi));
                    jp.insert("torque".into(), json!(p.torque));
                    jp.insert("lam_a".into(), json!(p.lam_a));
                    jp.insert("lam_b".into(), json!(p.lam_b));
                    jp.insert("lam_c".into(), json!(p.lam_c));
                    jp.insert("lam_d".into(), json!(p.lam_d));
                    jp.insert("lam_q".into(), json!(p.lam_q));
                    Value::Object(jp)
                })
                .collect();
            jv.insert("points".into(), Value::Array(ps));
            vs.push(Value::Object(jv));
        }
        j.insert("variants".into(), Value::Array(vs));
        serde_json::to_string(&Value::Object(j)).unwrap_or_default()
    }

    pub fn from_json(text: &str) -> Result<Self> {
        let j: Value = serde_json::from_str(text)?;
        if j.get("format").and_then(|v| v.as_str()) != Some("magcraft-results") {
            return Err(Error("not a MagCraft results file".into()));
        }
        let mut r = SweepResult {
            started: s(&j, "started"),
            finished: s(&j, "finished"),
            seconds: f(&j, "seconds", 0.0),
            cancelled: b(&j, "cancelled", false),
            mode: Some(if s(&j, "mode") == "polar" { CurrentMode::Polar } else { CurrentMode::DQ }),
            axis1: arr(&j, "axis1"),
            axis2: arr(&j, "axis2"),
            positions: arr(&j, "positions"),
            project: Project::from_value(j.get("project").unwrap_or(&Value::Null))?,
            ..Default::default()
        };
        for jv in j.get("variants").and_then(|v| v.as_array()).into_iter().flatten() {
            let mut v = VariantResult {
                label: s(jv, "label"),
                value: f(jv, "value", 0.0),
                nodes: f(jv, "nodes", 0.0) as usize,
                elements: f(jv, "elements", 0.0) as usize,
                sectors: f(jv, "sectors", 1.0) as i32,
                antiperiodic: b(jv, "antiperiodic", false),
                theta_offset: f(jv, "theta_offset", 0.0),
                resistance: f(jv, "resistance", 0.0),
                step_elec: f(jv, "step_elec", 0.0),
                error: s(jv, "error"),
                points: Vec::new(),
            };
            for jp in jv.get("points").and_then(|v| v.as_array()).into_iter().flatten() {
                let mut p = PointSeries {
                    id: f(jp, "id", 0.0),
                    iq: f(jp, "iq", 0.0),
                    done: b(jp, "done", false),
                    converged: b(jp, "converged", true),
                    max_iterations: f(jp, "max_iterations", 0.0) as usize,
                    seconds: f(jp, "seconds", 0.0),
                    phi: arr(jp, "phi"),
                    torque: arr(jp, "torque"),
                    lam_a: arr(jp, "lam_a"),
                    lam_b: arr(jp, "lam_b"),
                    lam_c: arr(jp, "lam_c"),
                    lam_d: arr(jp, "lam_d"),
                    lam_q: arr(jp, "lam_q"),
                    ..Default::default()
                };
                p.summarize();
                v.points.push(p);
            }
            r.variants.push(v);
        }
        Ok(r)
    }

    pub fn summary_csv(&self, vi: usize) -> String {
        let mut s = String::from("id_A,iq_A,current_A,torque_mean_Nm,torque_ripple_pp_Nm,lambda_d_Wb,lambda_q_Wb,converged\n");
        for p in self.variants[vi].points.iter().filter(|p| p.done) {
            s += &format!(
                "{},{},{},{},{},{},{},{}\n",
                g6(p.id),
                g6(p.iq),
                g6(p.current()),
                g6(p.t_mean),
                g6(p.t_ripple),
                g6(p.ld_mean),
                g6(p.lq_mean),
                p.converged as i32
            );
        }
        s
    }

    pub fn waveforms_csv(&self, vi: usize) -> String {
        let mut s = String::from(
            "id_A,iq_A,position_deg_elec,torque_Nm,lambda_a_Wb,lambda_b_Wb,lambda_c_Wb,lambda_d_Wb,lambda_q_Wb\n",
        );
        for p in &self.variants[vi].points {
            for k in 0..p.phi.len() {
                s += &format!(
                    "{},{},{},{},{},{},{},{},{}\n",
                    g6(p.id),
                    g6(p.iq),
                    g6(p.phi[k]),
                    g6(p.torque[k]),
                    g6(p.lam_a[k]),
                    g6(p.lam_b[k]),
                    g6(p.lam_c[k]),
                    g6(p.lam_d[k]),
                    g6(p.lam_q[k])
                );
            }
        }
        s
    }

    /// results.json + CSV files
    pub fn save(&self, folder: &Path) -> Result<()> {
        std::fs::create_dir_all(folder)?;
        write_text(&folder.join("results.json"), &self.to_json())?;
        for i in 0..self.variants.len() {
            let tag = if self.variants.len() == 1 {
                String::new()
            } else {
                format!("_{}", file_safe(&format!("{:02}_{}", i + 1, self.variants[i].label)))
            };
            write_text(&folder.join(format!("summary{tag}.csv")), &self.summary_csv(i))?;
            write_text(&folder.join(format!("waveforms{tag}.csv")), &self.waveforms_csv(i))?;
        }
        Ok(())
    }

    pub fn load(folder: &Path) -> Result<Self> {
        let mut r = Self::from_json(&read_text(&folder.join("results.json"))?)?;
        r.folder = folder.to_path_buf();
        Ok(r)
    }

    pub fn pole_pairs(&self) -> i32 {
        self.project.machine.as_ref().map(|m| m.pole_pairs()).unwrap_or(1)
    }
}

fn g6(v: f64) -> String {
    fmt_g(v)
}

// ---------------------------------------------------------------- drive analysis

#[derive(Debug, Clone, Copy, Default)]
pub struct OperatingPoint {
    /// rpm
    pub speed: f64,
    /// N m
    pub torque: f64,
    /// W (mechanical)
    pub power: f64,
    pub id: f64,
    pub iq: f64,
    pub current: f64,
    pub voltage: f64,
    pub cu_loss: f64,
}

#[derive(Debug, Clone, Default)]
pub struct DriveAnalysis {
    /// by current
    pub mtpa: Vec<OperatingPoint>,
    /// by speed
    pub envelope: Vec<OperatingPoint>,
    /// rpm, where the voltage limit starts to bite
    pub base_speed: f64,
    pub max_torque: f64,
    /// V peak phase
    pub voltage_limit: f64,
    pub current_limit: f64,
    pub resistance: f64,
    /// copper-loss efficiency map: eff[i_speed * nt + i_torque], NaN = not reachable
    pub map_speed: Vec<f64>,
    pub map_torque: Vec<f64>,
    pub map_eff: Vec<f64>,
    pub note: String,
}

#[derive(Debug, Clone, Copy, Default)]
struct Cand {
    id: f64,
    iq: f64,
    i: f64,
    t: f64,
    ld: f64,
    lq: f64,
}

fn cubic(p0: f64, p1: f64, p2: f64, p3: f64, t: f64) -> f64 {
    p1 + 0.5 * t * (p2 - p0 + t * (2.0 * p0 - 5.0 * p1 + 4.0 * p2 - p3 + t * (3.0 * (p1 - p2) + p3 - p0)))
}

/// Catmull-Rom (bicubic) interpolation of torque, lam_d, lam_q at fractional grid coordinates;
/// falls back to bilinear where a neighbour is missing.
pub fn interp_grid(v: &VariantResult, n1: usize, n2: usize, u1: f64, u2: f64) -> Option<[f64; 3]> {
    let (n1i, n2i) = (n1 as i64, n2 as i64);
    let i0 = (u1.floor() as i64).clamp(0, (n1i - 2).max(0));
    let j0 = (u2.floor() as i64).clamp(0, (n2i - 2).max(0));
    let i1 = (i0 + 1).min(n1i - 1);
    let j1 = (j0 + 1).min(n2i - 1);
    let fu = if n1 > 1 { u1 - i0 as f64 } else { 0.0 };
    let fv = if n2 > 1 { u2 - j0 as f64 } else { 0.0 };
    let mut out = [0.0; 3];
    for (w, o) in out.iter_mut().enumerate() {
        let which = if w == 0 { 0 } else { w + 1 };
        let g = |a: i64, b: i64| grid_value(v, a as usize, b as usize, n2, which);
        // value with linear extrapolation one cell beyond the edge
        let ci = |a: i64, b: i64| -> f64 {
            if a < 0 {
                if n1 > 1 {
                    2.0 * g(0, b) - g(1, b)
                } else {
                    g(0, b)
                }
            } else if a > n1i - 1 {
                if n1 > 1 {
                    2.0 * g(n1i - 1, b) - g(n1i - 2, b)
                } else {
                    g(n1i - 1, b)
                }
            } else {
                g(a, b)
            }
        };
        let at = |i: i64, j: i64| -> f64 {
            if j < 0 {
                if n2 > 1 {
                    2.0 * ci(i, 0) - ci(i, 1)
                } else {
                    ci(i, 0)
                }
            } else if j > n2i - 1 {
                if n2 > 1 {
                    2.0 * ci(i, n2i - 1) - ci(i, n2i - 2)
                } else {
                    ci(i, n2i - 1)
                }
            } else {
                ci(i, j)
            }
        };
        let (a, b, c, d) = (at(i0, j0), at(i1, j0), at(i0, j1), at(i1, j1));
        if a.is_nan() || b.is_nan() || c.is_nan() || d.is_nan() {
            return None;
        }
        let lin = (1.0 - fu) * (1.0 - fv) * a + fu * (1.0 - fv) * b + (1.0 - fu) * fv * c + fu * fv * d;
        let mut good = n1 > 2 && n2 > 2;
        let mut row = [0.0; 4];
        if good {
            'rows: for (r, rv) in row.iter_mut().enumerate() {
                let j = j0 - 1 + r as i64;
                let mut q = [0.0; 4];
                for (k, qv) in q.iter_mut().enumerate() {
                    *qv = at(i0 - 1 + k as i64, j);
                    if qv.is_nan() {
                        good = false;
                        break 'rows;
                    }
                }
                *rv = cubic(q[0], q[1], q[2], q[3], fu);
            }
        }
        *o = if good { cubic(row[0], row[1], row[2], row[3], fv) } else { lin };
    }
    Some(out)
}

pub fn analyze_drive(r: &SweepResult, vi: usize, d: &DriveSettings) -> DriveAnalysis {
    let mut out = DriveAnalysis::default();
    let Some(v) = r.variants.get(vi) else {
        out.note = "No such design.".into();
        return out;
    };
    let (n1, n2) = (r.axis1.len(), r.axis2.len());
    let p = r.pole_pairs() as f64;
    out.resistance = if d.phase_resistance > 0.0 { d.phase_resistance } else { v.resistance };
    out.voltage_limit = d.dc_voltage / 3f64.sqrt();
    out.current_limit = d.current_limit;
    if n1 < 2 || n2 < 2 {
        out.note = "The drive analysis needs at least 2 x 2 current points.".into();
        return out;
    }
    let mode = r.mode();
    // candidates on a fine grid inside the swept region
    let f1 = ((n1 - 1) * 16 + 1).min(161);
    let f2 = ((n2 - 1) * 16 + 1).min(161);
    let mut cand = Vec::with_capacity(f1 * f2);
    for a in 0..f1 {
        for bb in 0..f2 {
            let u1 = a as f64 * (n1 - 1) as f64 / (f1 - 1) as f64;
            let u2 = bb as f64 * (n2 - 1) as f64 / (f2 - 1) as f64;
            let Some(val) = interp_grid(v, n1, n2, u1, u2) else { continue };
            let i0 = (u1 as usize).min(n1 - 2);
            let j0 = (u2 as usize).min(n2 - 2);
            let x1 = r.axis1[i0] + (u1 - i0 as f64) * (r.axis1[i0 + 1] - r.axis1[i0]);
            let x2 = r.axis2[j0] + (u2 - j0 as f64) * (r.axis2[j0 + 1] - r.axis2[j0]);
            let (id, iq) = native_to_dq(mode, x1, x2);
            cand.push(Cand { id, iq, i: id.hypot(iq), t: val[0], ld: val[1], lq: val[2] });
        }
    }
    if cand.is_empty() {
        out.note = "No finished points yet.".into();
        return out;
    }
    let rr = out.resistance;
    let voltage = |c: &Cand, we: f64| {
        let vd = rr * c.id - we * c.lq;
        let vq = rr * c.iq + we * c.ld;
        vd.hypot(vq)
    };
    // values at any (id, iq) inside the swept region
    let eval = |id: f64, iq: f64| -> Option<Cand> {
        let (x1, x2) = match mode {
            CurrentMode::DQ => (id, iq),
            CurrentMode::Polar => (id.hypot(iq), (-id).atan2(iq) * 180.0 / PI),
        };
        let d1 = r.axis1[1] - r.axis1[0];
        let d2 = r.axis2[1] - r.axis2[0];
        if d1 == 0.0 || d2 == 0.0 {
            return None;
        }
        let u1 = (x1 - r.axis1[0]) / d1;
        let u2 = (x2 - r.axis2[0]) / d2;
        let eps = 1e-9;
        if u1 < -eps || u1 > (n1 - 1) as f64 + eps || u2 < -eps || u2 > (n2 - 1) as f64 + eps {
            return None;
        }
        let val = interp_grid(v, n1, n2, u1.clamp(0.0, (n1 - 1) as f64), u2.clamp(0.0, (n2 - 1) as f64))?;
        Some(Cand { id, iq, i: id.hypot(iq), t: val[0], ld: val[1], lq: val[2] })
    };
    // polar table: current magnitude x angle gamma (from +q towards -d), 0..90 deg
    let imax_grid = cand.iter().map(|c| c.i).fold(0.0, f64::max);
    let itop = imax_grid.min(d.current_limit);
    const NI: usize = 120;
    const NG: usize = 361;
    let gamma_of = |g: usize| g as f64 * (PI / 2.0) / (NG - 1) as f64;
    let mut tab: Vec<Option<Cand>> = vec![None; NI * NG];
    for k in 0..NI {
        let ii = itop * (k + 1) as f64 / NI as f64;
        for g in 0..NG {
            let gm = gamma_of(g);
            tab[k * NG + g] = eval(-ii * gm.sin(), ii * gm.cos());
        }
    }
    // MTPA: best torque for each current
    for k in (0..NI).step_by(3) {
        let row = &tab[k * NG..(k + 1) * NG];
        let best = row.iter().flatten().max_by(|a, b| a.t.partial_cmp(&b.t).unwrap_or(std::cmp::Ordering::Equal));
        if let Some(c) = best {
            if c.t < 0.0 {
                continue;
            }
            out.mtpa.push(OperatingPoint {
                id: c.id,
                iq: c.iq,
                current: c.i,
                torque: c.t,
                cu_loss: 1.5 * rr * c.i * c.i,
                ..Default::default()
            });
        }
    }
    // envelope over speed: for every current the best feasible angle, the voltage boundary found by bisection
    let ns = 121;
    let vlim = out.voltage_limit;
    for s in 0..ns {
        let rpm = d.max_speed * s as f64 / (ns - 1) as f64;
        let we = rpm * 2.0 * PI / 60.0 * p;
        let mut best: Option<Cand> = None;
        for k in 0..NI {
            let row = &tab[k * NG..(k + 1) * NG];
            let mut bg: Option<usize> = None;
            for g in 0..NG {
                if let Some(c) = &row[g] {
                    if voltage(c, we) <= vlim && bg.is_none_or(|b| c.t > row[b].unwrap().t) {
                        bg = Some(g);
                    }
                }
            }
            let Some(bg) = bg else { continue };
            let mut c = row[bg].unwrap();
            // refine on the voltage boundary between bg-1 (too much voltage) and bg
            if bg > 0 {
                if let Some(prev) = row[bg - 1] {
                    if voltage(&prev, we) > vlim && prev.t > c.t {
                        let (mut lo, mut hi) = (gamma_of(bg - 1), gamma_of(bg));
                        let ii = itop * (k + 1) as f64 / NI as f64;
                        for _ in 0..30 {
                            let mid = 0.5 * (lo + hi);
                            let Some(m) = eval(-ii * mid.sin(), ii * mid.cos()) else { break };
                            if voltage(&m, we) > vlim {
                                lo = mid;
                            } else {
                                hi = mid;
                                c = m;
                            }
                        }
                    }
                }
            }
            if best.is_none_or(|b| c.t > b.t) {
                best = Some(c);
            }
        }
        let mut op = OperatingPoint { speed: rpm, ..Default::default() };
        if let Some(b) = best.filter(|b| b.t > 0.0) {
            op.torque = b.t;
            op.power = b.t * rpm * 2.0 * PI / 60.0;
            op.id = b.id;
            op.iq = b.iq;
            op.current = b.i;
            op.voltage = voltage(&b, we);
            op.cu_loss = 1.5 * rr * b.i * b.i;
        }
        out.envelope.push(op);
    }
    let ilim = out.current_limit;
    if let Some(first) = out.envelope.first() {
        out.max_torque = first.torque;
        for op in &out.envelope {
            if op.torque >= 0.99 * out.max_torque {
                out.base_speed = op.speed;
            }
        }
    }
    // copper-loss efficiency map
    let (nsp, nt) = (60usize, 40usize);
    out.map_speed = linspace(d.max_speed / nsp as f64, d.max_speed, nsp as i32);
    let tmax = out.max_torque.max(1e-9);
    out.map_torque = linspace(tmax / nt as f64, tmax, nt as i32);
    out.map_eff = vec![f64::NAN; nsp * nt];
    let mut feas: Vec<(f64, f64)> = Vec::new(); // (torque, current)
    for si in 0..nsp {
        let rpm = out.map_speed[si];
        let wm = rpm * 2.0 * PI / 60.0;
        let we = wm * p;
        feas.clear();
        for c in &cand {
            if c.t > 0.0 && c.i <= ilim + 1e-9 && voltage(c, we) <= vlim {
                feas.push((c.t, c.i));
            }
        }
        if feas.is_empty() {
            continue;
        }
        feas.sort_by(|a, b| a.partial_cmp(b).unwrap_or(std::cmp::Ordering::Equal));
        // suffix minimum of the current over torque >= level
        let mut smin = vec![0.0; feas.len()];
        let mut m = f64::MAX;
        for k in (0..feas.len()).rev() {
            m = m.min(feas[k].1);
            smin[k] = m;
        }
        for t in 0..nt {
            let tl = out.map_torque[t];
            let idx = feas.partition_point(|x| x.0 < tl);
            if idx >= feas.len() {
                continue;
            }
            let i = smin[idx];
            let pout = tl * wm;
            let pcu = 1.5 * rr * i * i;
            out.map_eff[si * nt + t] = 100.0 * pout / (pout + pcu);
        }
    }
    if rr <= 0.0 {
        out.note = "Phase resistance is zero: the efficiency map is 100 % everywhere.".into();
    }
    out
}

#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn spaces() {
        assert_eq!(linspace(0.0, 1.0, 3), vec![0.0, 0.5, 1.0]);
        let (id, iq) = native_to_dq(CurrentMode::Polar, 10.0, 90.0);
        assert!((id + 10.0).abs() < 1e-12 && iq.abs() < 1e-12);
    }
}

/// Index of the solved point with the highest mean torque within the current limit (A peak).
pub fn best_point(v: &VariantResult, current_limit: f64) -> Option<usize> {
    let lim = if current_limit > 0.0 { current_limit * 1.0001 } else { f64::MAX };
    let mut best: Option<(usize, f64)> = None;
    for (k, p) in v.points.iter().enumerate() {
        if !p.done || p.current() > lim || !p.t_mean.is_finite() {
            continue;
        }
        if best.is_none_or(|b| p.t_mean > b.1) {
            best = Some((k, p.t_mean));
        }
    }
    best.map(|b| b.0).or_else(|| v.points.iter().position(|p| p.done))
}
