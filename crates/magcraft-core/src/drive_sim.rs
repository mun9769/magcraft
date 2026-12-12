//! Drive simulation in time: the motor of a sweep on a supply with its controller and a load.
//!
//! The finite-element flux maps of a run are the motor model (flux linkages and torque as
//! functions of the d-q currents, averaged over the rotor position), the way a circuit
//! simulator uses an equivalent-circuit extraction of a field model:
//!
//! ```text
//! d(lam_d)/dt = vd - R id + we lam_q        lam_d, lam_q, T = maps(id, iq)
//! d(lam_q)/dt = vq - R iq - we lam_d        J dw/dt = T - T_load(w) - B w
//! ```
//!
//! Supplies and controllers:
//! - ideal current sources: the current phasor at an advance angle from the rotor d axis,
//!   built from the rotor position (the constant-speed current-fed run, or the run-up with
//!   the mechanical equation);
//! - three-phase inverter with hysteresis-band current control: each leg switches between
//!   +Vdc/2 and -Vdc/2 to keep its phase current inside the band around the reference;
//! - three-phase PWM inverter with PI current control in d-q (carrier-based, the references
//!   centred as space-vector modulation);
//! - optional PI speed controller with a limiter that sets the current amplitude.
//!
//! The result holds the waveforms, steady-state figures over the last electrical period and
//! the harmonic content (fundamental, spectrum, THD) of the phase current and line voltage.
#![allow(clippy::neg_cmp_op_on_partial_ord)] // written so that NaN fails the check
use serde_json::{json, Value};

use crate::model::{abc_to_dq0, dq_to_abc};
use crate::project::CurrentMode;
use crate::results::{interp_grid, native_to_dq, SweepResult};
use crate::{bail, Result, PI};

#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub enum Supply {
    /// ideal current sources following the references
    #[default]
    CurrentSources,
    /// inverter, hysteresis-band current control
    Hysteresis,
    /// inverter, carrier PWM with PI current control
    Pwm,
}

impl Supply {
    pub const ALL: [Supply; 3] = [Supply::CurrentSources, Supply::Hysteresis, Supply::Pwm];
    pub fn key(self) -> &'static str {
        match self {
            Supply::CurrentSources => "current_sources",
            Supply::Hysteresis => "hysteresis",
            Supply::Pwm => "pwm",
        }
    }
    pub fn from_key(k: &str) -> Self {
        match k {
            "hysteresis" => Supply::Hysteresis,
            "pwm" => Supply::Pwm,
            _ => Supply::CurrentSources,
        }
    }
    pub fn label(self) -> &'static str {
        match self {
            Supply::CurrentSources => "Ideal current sources",
            Supply::Hysteresis => "Inverter, hysteresis band",
            Supply::Pwm => "Inverter, PWM + PI current",
        }
    }
}

#[derive(Debug, Clone, PartialEq)]
pub struct SimSettings {
    pub supply: Supply,
    /// A peak: the current amplitude, or its limit with the speed controller
    pub current_peak: f64,
    /// deg elec, current phasor ahead of the d axis (90 = q axis)
    pub advance_deg: f64,
    pub speed_control: bool,
    /// rpm
    pub speed_ref: f64,
    /// A per rad/s
    pub kp: f64,
    /// A per rad/s per s
    pub ki: f64,
    /// V; 0 = the project's DC link voltage
    pub dc_voltage: f64,
    /// A, full width of the hysteresis band
    pub band: f64,
    /// Hz, PWM carrier
    pub carrier_hz: f64,
    /// Hz, bandwidth of the PI current controllers
    pub current_bandwidth_hz: f64,
    /// false: constant speed
    pub mechanical: bool,
    /// rpm: the constant speed, or the speed at t = 0
    pub speed_rpm: f64,
    /// kg m2
    pub inertia: f64,
    /// N m s/rad
    pub damping: f64,
    /// load torque = constant (from `load_step_time`) + linear * w + quadratic * w^2
    pub load_const: f64,
    pub load_linear: f64,
    pub load_quadratic: f64,
    /// s
    pub load_step_time: f64,
    /// s
    pub stop_time: f64,
    /// s
    pub time_step: f64,
}

impl Default for SimSettings {
    fn default() -> Self {
        Self {
            supply: Supply::CurrentSources,
            current_peak: 50.0,
            advance_deg: 90.0,
            speed_control: false,
            speed_ref: 1500.0,
            kp: 0.5,
            ki: 20.0,
            dc_voltage: 0.0,
            band: 2.0,
            carrier_hz: 10_000.0,
            current_bandwidth_hz: 500.0,
            mechanical: true,
            speed_rpm: 0.0,
            inertia: 0.005,
            damping: 0.0,
            load_const: 0.0,
            load_linear: 0.1,
            load_quadratic: 0.0,
            load_step_time: 0.0,
            stop_time: 0.3,
            time_step: 1e-4,
        }
    }
}

impl SimSettings {
    pub fn to_value(&self) -> Value {
        json!({
            "supply": self.supply.key(),
            "current_peak": self.current_peak,
            "advance_deg": self.advance_deg,
            "speed_control": self.speed_control,
            "speed_ref": self.speed_ref,
            "kp": self.kp,
            "ki": self.ki,
            "dc_voltage": self.dc_voltage,
            "band": self.band,
            "carrier_hz": self.carrier_hz,
            "current_bandwidth_hz": self.current_bandwidth_hz,
            "mechanical": self.mechanical,
            "speed_rpm": self.speed_rpm,
            "inertia": self.inertia,
            "damping": self.damping,
            "load_const": self.load_const,
            "load_linear": self.load_linear,
            "load_quadratic": self.load_quadratic,
            "load_step_time": self.load_step_time,
            "stop_time": self.stop_time,
            "time_step": self.time_step,
        })
    }

    /// Missing entries keep their defaults.
    pub fn from_value(j: &Value) -> Self {
        let mut s = Self::default();
        let f = |k: &str, d: f64| j.get(k).and_then(|v| v.as_f64()).unwrap_or(d);
        let b = |k: &str, d: bool| j.get(k).and_then(|v| v.as_bool()).unwrap_or(d);
        s.supply = Supply::from_key(j.get("supply").and_then(|v| v.as_str()).unwrap_or(""));
        s.current_peak = f("current_peak", s.current_peak);
        s.advance_deg = f("advance_deg", s.advance_deg);
        s.speed_control = b("speed_control", s.speed_control);
        s.speed_ref = f("speed_ref", s.speed_ref);
        s.kp = f("kp", s.kp);
        s.ki = f("ki", s.ki);
        s.dc_voltage = f("dc_voltage", s.dc_voltage);
        s.band = f("band", s.band);
        s.carrier_hz = f("carrier_hz", s.carrier_hz);
        s.current_bandwidth_hz = f("current_bandwidth_hz", s.current_bandwidth_hz);
        s.mechanical = b("mechanical", s.mechanical);
        s.speed_rpm = f("speed_rpm", s.speed_rpm);
        s.inertia = f("inertia", s.inertia);
        s.damping = f("damping", s.damping);
        s.load_const = f("load_const", s.load_const);
        s.load_linear = f("load_linear", s.load_linear);
        s.load_quadratic = f("load_quadratic", s.load_quadratic);
        s.load_step_time = f("load_step_time", s.load_step_time);
        s.stop_time = f("stop_time", s.stop_time);
        s.time_step = f("time_step", s.time_step);
        s
    }

    /// Number of time steps of the run.
    pub fn steps(&self) -> usize {
        if self.time_step > 0.0 && self.stop_time > 0.0 {
            (self.stop_time / self.time_step + 1e-9).floor() as usize
        } else {
            0
        }
    }
}

// ------------------------------------------------------------------ motor model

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

// ------------------------------------------------------------------ harmonics

/// Harmonic content of a waveform over one period.
#[derive(Debug, Clone, Default)]
pub struct Spectrum {
    /// Hz
    pub fundamental_hz: f64,
    /// peak amplitude by order; [0] = |mean|
    pub amplitude: Vec<f64>,
    pub mean: f64,
    pub rms: f64,
    /// %, from the waveform itself (all harmonics)
    pub thd: f64,
}

/// Fourier coefficients (trapezoidal rule on the samples) of `y(t)` over the period that
/// ends at the last sample. None when the series is shorter than one period.
pub fn spectrum(t: &[f64], y: &[f64], fundamental_hz: f64, max_order: usize) -> Option<Spectrum> {
    let n = t.len().min(y.len());
    if n < 8 || !(fundamental_hz > 0.0) {
        return None;
    }
    let period = 1.0 / fundamental_hz;
    let start = t[n - 1] - period;
    if start < t[0] - 1e-12 {
        return None;
    }
    let k0 = t[..n].partition_point(|x| *x < start);
    let k0 = k0.max(1);
    // samples of the period, the first one interpolated at its start
    let f0 = if t[k0] > t[k0 - 1] { (start - t[k0 - 1]) / (t[k0] - t[k0 - 1]) } else { 0.0 };
    let mut ts = Vec::with_capacity(n - k0 + 1);
    let mut ys = Vec::with_capacity(n - k0 + 1);
    ts.push(start);
    ys.push(y[k0 - 1] + f0 * (y[k0] - y[k0 - 1]));
    for k in k0..n {
        if t[k] > start {
            ts.push(t[k]);
            ys.push(y[k]);
        }
    }
    let trap = |w: &dyn Fn(f64, f64) -> f64| -> f64 {
        let mut s = 0.0;
        for k in 1..ts.len() {
            s += 0.5 * (w(ts[k], ys[k]) + w(ts[k - 1], ys[k - 1])) * (ts[k] - ts[k - 1]);
        }
        s
    };
    let mean = trap(&|_, v| v) / period;
    let rms = (trap(&|_, v| v * v) / period).sqrt();
    let w0 = 2.0 * PI * fundamental_hz;
    let mut amplitude = vec![0.0; max_order.max(1) + 1];
    amplitude[0] = mean.abs();
    for (h, a) in amplitude.iter_mut().enumerate().skip(1) {
        let c = 2.0 / period * trap(&|x, v| v * (h as f64 * w0 * x).cos());
        let s = 2.0 / period * trap(&|x, v| v * (h as f64 * w0 * x).sin());
        *a = c.hypot(s);
    }
    let first = amplitude[1] / 2f64.sqrt();
    let rest = (rms * rms - mean * mean - first * first).max(0.0);
    let thd = if first > 0.0 { 100.0 * rest.sqrt() / first } else { 0.0 };
    Some(Spectrum { fundamental_hz, amplitude, mean, rms, thd })
}

// ------------------------------------------------------------------ simulation

/// Waveforms and figures of one run. Every series has one value per time step.
#[derive(Debug, Clone, Default)]
pub struct SimResult {
    pub settings: Option<SimSettings>,
    /// s
    pub t: Vec<f64>,
    /// rpm
    pub speed: Vec<f64>,
    /// N m
    pub torque: Vec<f64>,
    pub load: Vec<f64>,
    /// A
    pub i_abc: [Vec<f64>; 3],
    /// A, reference of phase a
    pub i_ref: Vec<f64>,
    pub id: Vec<f64>,
    pub iq: Vec<f64>,
    /// A, current amplitude asked for (constant, or the speed controller's output)
    pub i_cmd: Vec<f64>,
    /// V, line to line a-b
    pub v_ab: Vec<f64>,
    /// V used for the inverter and ohm per phase
    pub dc_voltage: f64,
    pub resistance: f64,
    pub pole_pairs: f64,

    // figures over the last electrical period (or the last fifth of the run)
    /// s, length of the window the figures are taken over
    pub window: f64,
    pub speed_end: f64,
    pub torque_mean: f64,
    pub torque_ripple: f64,
    pub current_rms: f64,
    pub p_mech: f64,
    pub p_copper: f64,
    pub p_in: f64,
    /// %, mechanical over electrical power (copper loss only; NaN when not motoring)
    pub efficiency: f64,
    /// Hz per switch (inverters), averaged over the run
    pub switching_hz: f64,
    /// largest |i - reference| of the three phases in the window, A
    pub tracking_error: f64,
    pub current_spectrum: Option<Spectrum>,
    pub voltage_spectrum: Option<Spectrum>,
    pub notes: Vec<String>,
}

impl SimResult {
    pub fn csv(&self) -> String {
        let mut s = String::from("time_s,speed_rpm,torque_Nm,load_torque_Nm,ia_A,ib_A,ic_A,ia_ref_A,id_A,iq_A,current_command_A,v_ab_V\n");
        for k in 0..self.t.len() {
            s.push_str(&format!(
                "{:.9},{:.6},{:.6},{:.6},{:.6},{:.6},{:.6},{:.6},{:.6},{:.6},{:.6},{:.6}\n",
                self.t[k],
                self.speed[k],
                self.torque[k],
                self.load[k],
                self.i_abc[0][k],
                self.i_abc[1][k],
                self.i_abc[2][k],
                self.i_ref[k],
                self.id[k],
                self.iq[k],
                self.i_cmd[k],
                self.v_ab[k]
            ));
        }
        s
    }

    pub fn harmonics_csv(&self) -> String {
        let mut s = String::from("order,frequency_Hz,phase_current_A_peak,line_voltage_V_peak\n");
        let (Some(c), Some(v)) = (&self.current_spectrum, &self.voltage_spectrum) else { return s };
        for h in 0..c.amplitude.len().min(v.amplitude.len()) {
            s.push_str(&format!("{h},{:.6},{:.6},{:.6}\n", h as f64 * c.fundamental_hz, c.amplitude[h], v.amplitude[h]));
        }
        s
    }
}

/// Mean of `y` over the last `window` seconds (trapezoidal).
fn mean_tail(t: &[f64], y: &[f64], window: f64) -> f64 {
    let n = t.len();
    let k0 = t.partition_point(|x| *x < t[n - 1] - window - 1e-12).min(n - 1);
    if k0 + 1 >= n || t[n - 1] <= t[k0] {
        return y[n - 1];
    }
    let mut s = 0.0;
    for k in k0 + 1..n {
        s += 0.5 * (y[k] + y[k - 1]) * (t[k] - t[k - 1]);
    }
    s / (t[n - 1] - t[k0])
}

/// Largest number of time steps a run may have.
pub const MAX_STEPS: usize = 1_000_000;

/// Runs the drive simulation of design `vi` of a sweep. `resistance` <= 0 takes the phase
/// resistance of the results; `dc_default` is the DC link voltage when the settings give none.
pub fn simulate(model: &FluxModel, s: &SimSettings, dc_default: f64) -> Result<SimResult> {
    let dt = s.time_step;
    if !(dt > 0.0) || !(s.stop_time > dt) {
        bail!("Stop time and time step must be positive, the step below the stop time.");
    }
    let steps = s.steps();
    if steps > MAX_STEPS {
        bail!("{steps} time steps: more than {MAX_STEPS}. Use a longer step or a shorter run.");
    }
    if s.mechanical && !(s.inertia > 0.0) {
        bail!("The moment of inertia must be positive.");
    }
    if s.speed_control && !s.mechanical {
        bail!("The speed controller needs the mechanical equation: switch the speed to \"from the load\".");
    }
    let inverter = s.supply != Supply::CurrentSources;
    let vdc = if s.dc_voltage > 0.0 { s.dc_voltage } else { dc_default };
    if inverter && !(vdc > 0.0) {
        bail!("The DC link voltage must be positive.");
    }
    if s.supply == Supply::Hysteresis && !(s.band > 0.0) {
        bail!("The hysteresis band must be positive.");
    }
    if s.supply == Supply::Pwm && !(s.carrier_hz > 0.0 && s.current_bandwidth_hz > 0.0) {
        bail!("Carrier frequency and current-controller bandwidth must be positive.");
    }
    let p = model.pole_pairs;
    let r = model.resistance.max(0.0);
    let beta = s.advance_deg * PI / 180.0;
    let limit = s.current_peak.abs();
    let mut out = SimResult { settings: Some(s.clone()), dc_voltage: if inverter { vdc } else { 0.0 }, resistance: r, pole_pairs: p, ..Default::default() };
    if limit > 1.3 * model.i_max {
        out.notes.push(format!(
            "The current of {:.0} A is beyond the sweep ({:.0} A): the flux maps are continued with constant inductances there.",
            limit, model.i_max
        ));
    }
    // PWM: when the step does not resolve the carrier the inverter is averaged
    let switched_pwm = s.supply == Supply::Pwm && dt * s.carrier_hz <= 0.05;
    if s.supply == Supply::Pwm && !switched_pwm {
        out.notes.push(format!(
            "The time step is longer than 1/20 of the carrier period: the inverter is averaged (no switching ripple). Use {:.2} \u{00b5}s or less to see the ripple.",
            0.05 / s.carrier_hz * 1e6
        ));
    }
    if s.supply == Supply::Hysteresis {
        let rise = vdc / model.ld.min(model.lq).max(1e-9) * dt;
        if rise > s.band {
            out.notes.push(format!(
                "The current can rise {:.2} A in one time step, more than the {:.2} A band: use a shorter step (about {:.2} \u{00b5}s) to keep it inside.",
                rise,
                s.band,
                0.25 * s.band * model.ld.min(model.lq) / vdc * 1e6
            ));
        }
    }

    let mut w = s.speed_rpm * 2.0 * PI / 60.0; // mechanical rad/s
    let mut theta = 0.0; // mechanical rad; the d axis on phase a at 0
    let (mut id, mut iq) = (0.0, 0.0);
    let mut speed_int = 0.0;
    let (mut int_d, mut int_q) = (0.0, 0.0);
    let mut leg = [0i32; 3];
    let mut started = false;
    let mut switchings = 0usize;
    let wc = 2.0 * PI * s.current_bandwidth_hz;
    let v_max = vdc / 3f64.sqrt();
    let n = steps + 1;
    for v in [&mut out.t, &mut out.speed, &mut out.torque, &mut out.load, &mut out.i_ref, &mut out.id, &mut out.iq, &mut out.i_cmd, &mut out.v_ab] {
        v.reserve(n);
    }
    for v in out.i_abc.iter_mut() {
        v.reserve(n);
    }
    let mut pin_sum = Vec::with_capacity(n);
    let mut err_series = Vec::with_capacity(n);

    for k in 0..=steps {
        let t = k as f64 * dt;
        let th = p * theta;
        let we = p * w;
        // current amplitude: given, or from the speed error (PI, limiter, anti-windup)
        let amp = if s.speed_control {
            let e = s.speed_ref * 2.0 * PI / 60.0 - w;
            let raw = s.kp * e + speed_int;
            let a = raw.clamp(-limit, limit);
            let pushing = (raw > limit && e > 0.0) || (raw < -limit && e < 0.0);
            if !pushing {
                speed_int = (speed_int + s.ki * e * dt).clamp(-limit, limit);
            }
            a
        } else {
            s.current_peak
        };
        let (id_ref, iq_ref) = (amp * beta.cos(), amp * beta.sin());
        let ref_abc = dq_to_abc(id_ref, iq_ref, th);
        let before = model.at(id, iq);
        let mut v_abc = [0.0; 3];
        match s.supply {
            Supply::CurrentSources => {
                let now = model.at(id_ref, iq_ref);
                // terminal voltage of the imposed currents (the flux change of this step included)
                let (dfd, dfq) = if k > 0 { ((now.lam_d - before.lam_d) / dt, (now.lam_q - before.lam_q) / dt) } else { (0.0, 0.0) };
                let vd = r * id_ref + dfd - we * now.lam_q;
                let vq = r * iq_ref + dfq + we * now.lam_d;
                v_abc = dq_to_abc(vd, vq, th);
                id = id_ref;
                iq = iq_ref;
            }
            Supply::Hysteresis | Supply::Pwm => {
                let meas = dq_to_abc(id, iq, th);
                let mut legs = [0.0; 3];
                if s.supply == Supply::Hysteresis {
                    for j in 0..3 {
                        let mut next = leg[j];
                        if !started {
                            next = if ref_abc[j] >= meas[j] { 1 } else { -1 };
                        } else if meas[j] > ref_abc[j] + s.band / 2.0 {
                            next = -1;
                        } else if meas[j] < ref_abc[j] - s.band / 2.0 {
                            next = 1;
                        }
                        if started && next != leg[j] {
                            switchings += 1;
                        }
                        leg[j] = next;
                        legs[j] = next as f64 * vdc / 2.0;
                    }
                } else {
                    // PI current control in d-q with the cross-coupling and EMF fed forward
                    let (ed, eq) = (id_ref - id, iq_ref - iq);
                    let mut vd = wc * model.ld * ed + int_d - we * before.lam_q;
                    let mut vq = wc * model.lq * eq + int_q + we * before.lam_d;
                    let mag = vd.hypot(vq);
                    let saturated = mag > v_max;
                    if saturated {
                        vd *= v_max / mag;
                        vq *= v_max / mag;
                    } else {
                        int_d += wc * r * ed * dt;
                        int_q += wc * r * eq * dt;
                    }
                    let mut refs = dq_to_abc(vd, vq, th);
                    // centre the three references between the rails (as space-vector modulation)
                    let hi = refs.iter().cloned().fold(f64::NEG_INFINITY, f64::max);
                    let lo = refs.iter().cloned().fold(f64::INFINITY, f64::min);
                    for x in refs.iter_mut() {
                        *x -= 0.5 * (hi + lo);
                    }
                    if switched_pwm {
                        // triangle carrier -1..1, +1 at t = 0
                        let x = (t * s.carrier_hz).fract();
                        let carrier = if x < 0.5 { 1.0 - 4.0 * x } else { 4.0 * x - 3.0 };
                        for j in 0..3 {
                            let next = if refs[j] / (vdc / 2.0) > carrier { 1 } else { -1 };
                            if started && next != leg[j] {
                                switchings += 1;
                            }
                            leg[j] = next;
                            legs[j] = next as f64 * vdc / 2.0;
                        }
                    } else {
                        for j in 0..3 {
                            legs[j] = refs[j].clamp(-vdc / 2.0, vdc / 2.0);
                        }
                    }
                }
                started = true;
                // star point without a neutral wire: the phase voltages have no zero sequence
                let zero = (legs[0] + legs[1] + legs[2]) / 3.0;
                for j in 0..3 {
                    v_abc[j] = legs[j] - zero;
                }
                let vdq = abc_to_dq0(&v_abc, th);
                // one linearised backward-Euler step:
                //   (L / dt + R + we J L) di = v - R i - we J lam,   J lam = (-lam_q, lam_d)
                let l = before.l;
                let a11 = l[0] / dt + r - we * l[2];
                let a12 = l[1] / dt - we * l[3];
                let a21 = l[2] / dt + we * l[0];
                let a22 = l[3] / dt + r + we * l[1];
                let b1 = vdq[0] - r * id + we * before.lam_q;
                let b2 = vdq[1] - r * iq - we * before.lam_d;
                let det = a11 * a22 - a12 * a21;
                if det.abs() < 1e-300 || !det.is_finite() {
                    bail!("The motor model is singular at Id {id:.1} A, Iq {iq:.1} A.");
                }
                id += (b1 * a22 - b2 * a12) / det;
                iq += (a11 * b2 - a21 * b1) / det;
                if !(id.is_finite() && iq.is_finite()) || id.hypot(iq) > 50.0 * model.i_max {
                    bail!("The currents ran away at t = {:.4} s: check the DC voltage, the controller gains and the time step.", t);
                }
            }
        }
        let now = model.at(id, iq);
        let i_abc = dq_to_abc(id, iq, th);
        let load = if t >= s.load_step_time { s.load_const } else { 0.0 } + s.load_linear * w + s.load_quadratic * w * w.abs();
        out.t.push(t);
        out.speed.push(w * 60.0 / (2.0 * PI));
        out.torque.push(now.torque);
        out.load.push(load);
        for j in 0..3 {
            out.i_abc[j].push(i_abc[j]);
        }
        out.i_ref.push(ref_abc[0]);
        out.id.push(id);
        out.iq.push(iq);
        out.i_cmd.push(amp);
        out.v_ab.push(v_abc[0] - v_abc[1]);
        pin_sum.push(v_abc[0] * i_abc[0] + v_abc[1] * i_abc[1] + v_abc[2] * i_abc[2]);
        err_series.push((0..3).map(|j| (i_abc[j] - ref_abc[j]).abs()).fold(0.0, f64::max));
        if s.mechanical {
            w += dt / s.inertia * (now.torque - load - s.damping * w);
        }
        theta += w * dt;
    }

    // figures over the last electrical period, when the run holds one at its final speed
    let w_end = *out.speed.last().unwrap() * 2.0 * PI / 60.0;
    let fe = (p * w_end).abs() / (2.0 * PI);
    let total = *out.t.last().unwrap();
    let periodic = fe > 0.0 && 1.0 / fe < 0.9 * total;
    out.window = if periodic { 1.0 / fe } else { 0.2 * total };
    let win = out.window;
    out.speed_end = *out.speed.last().unwrap();
    out.torque_mean = mean_tail(&out.t, &out.torque, win);
    let k0 = out.t.partition_point(|x| *x < total - win).min(out.t.len() - 1);
    let (lo, hi) = out.torque[k0..].iter().fold((f64::INFINITY, f64::NEG_INFINITY), |m, x| (m.0.min(*x), m.1.max(*x)));
    out.torque_ripple = hi - lo;
    let sq: Vec<f64> = out.i_abc[0].iter().map(|x| x * x).collect();
    out.current_rms = mean_tail(&out.t, &sq, win).sqrt();
    let pm: Vec<f64> = out.torque.iter().zip(&out.speed).map(|(t, n)| t * n * 2.0 * PI / 60.0).collect();
    out.p_mech = mean_tail(&out.t, &pm, win);
    let cu: Vec<f64> = (0..out.t.len()).map(|k| r * (out.i_abc[0][k].powi(2) + out.i_abc[1][k].powi(2) + out.i_abc[2][k].powi(2))).collect();
    out.p_copper = mean_tail(&out.t, &cu, win);
    out.p_in = mean_tail(&out.t, &pin_sum, win);
    out.efficiency = if out.p_mech > 0.0 && out.p_in > 0.0 { 100.0 * out.p_mech / out.p_in } else { f64::NAN };
    out.tracking_error = err_series[k0..].iter().cloned().fold(0.0, f64::max);
    if inverter && total > 0.0 {
        out.switching_hz = switchings as f64 / (6.0 * total);
    }
    if periodic {
        // orders the time step resolves well: a sixth of the samples per period, at most 60
        let top = ((1.0 / (fe * dt)) / 6.0).floor().clamp(1.0, 60.0) as usize;
        out.current_spectrum = spectrum(&out.t, &out.i_abc[0], fe, top);
        out.voltage_spectrum = spectrum(&out.t, &out.v_ab, fe, top);
    } else {
        out.notes.push("The run does not hold a full electrical period at its final speed: no harmonic analysis, and the figures are taken over its last fifth.".into());
    }
    Ok(out)
}

/// The simulation of design `vi` of a run with the project's drive data.
pub fn simulate_design(r: &SweepResult, vi: usize, s: &SimSettings, resistance: f64, dc_default: f64) -> Result<SimResult> {
    let model = FluxModel::new(r, vi, resistance)?;
    simulate(&model, s, dc_default)
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::results::{linspace, PointSeries, VariantResult};

    /// A sweep of a linear machine: lam_d = lam_pm + Ld id, lam_q = Lq iq.
    fn linear(p: i32, lam: f64, ld: f64, lq: f64, polar: bool) -> SweepResult {
        let mut r = SweepResult { project: crate::project::example_ipm(), ..Default::default() };
        r.project.machine.as_mut().unwrap().rotor.poles = 2 * p;
        let (a1, a2) = if polar { (linspace(0.0, 100.0, 6), linspace(0.0, 90.0, 7)) } else { (linspace(-100.0, 100.0, 9), linspace(-100.0, 100.0, 9)) };
        r.mode = Some(if polar { CurrentMode::Polar } else { CurrentMode::DQ });
        let mut v = VariantResult { resistance: 0.05, ..Default::default() };
        for x1 in &a1 {
            for x2 in &a2 {
                let (id, iq) = native_to_dq(r.mode(), *x1, *x2);
                let mut pt = PointSeries::new(id, iq);
                pt.done = true;
                pt.ld_mean = lam + ld * id;
                pt.lq_mean = lq * iq;
                pt.t_mean = 1.5 * p as f64 * (pt.ld_mean * iq - pt.lq_mean * id);
                v.points.push(pt);
            }
        }
        r.axis1 = a1;
        r.axis2 = a2;
        r.variants.push(v);
        r
    }

    #[test]
    fn model_follows_the_maps_and_continues_them() {
        for polar in [false, true] {
            let r = linear(4, 0.1, 1e-3, 2e-3, polar);
            let m = FluxModel::new(&r, 0, 0.0).unwrap();
            assert!((m.lam_pm - 0.1).abs() < 1e-9 && (m.ld - 1e-3).abs() < 1e-6 && (m.lq - 2e-3).abs() < 1e-6);
            // inside, mirrored (iq < 0 of a polar sweep) and beyond the sweep
            for (id, iq) in [(-40.0, 30.0), (-20.0, -50.0), (30.0, 60.0), (-120.0, 90.0)] {
                let f = m.at(id, iq);
                let tol = if polar { 2e-3 } else { 1e-6 };
                assert!((f.lam_d - (0.1 + 1e-3 * id)).abs() < tol, "{polar} lam_d at {id} {iq}: {}", f.lam_d);
                assert!((f.lam_q - 2e-3 * iq).abs() < tol, "{polar} lam_q at {id} {iq}: {}", f.lam_q);
                let t = 6.0 * ((0.1 + 1e-3 * id) * iq - 2e-3 * iq * id);
                assert!((f.torque - t).abs() < 0.02 * t.abs().max(1.0) + if polar { 0.6 } else { 0.0 }, "{polar} torque at {id} {iq}: {} vs {t}", f.torque);
            }
            // reluctance torque: the best angle is past the q axis
            let b = m.mtpa_advance(80.0);
            assert!(b > 95.0 && b < 135.0, "MTPA angle {b}");
        }
    }

    #[test]
    fn current_sources_and_run_up() {
        let r = linear(2, 0.4, 5e-3, 5e-3, false);
        let m = FluxModel::new(&r, 0, 0.0).unwrap();
        // constant speed, current on the q axis: T = 1.5 p lam I
        let mut s = SimSettings { mechanical: false, speed_rpm: 1500.0, current_peak: 9.6, stop_time: 0.05, time_step: 1e-4, ..Default::default() };
        let a = simulate(&m, &s, 540.0).unwrap();
        assert!((a.torque_mean - 1.5 * 2.0 * 0.4 * 9.6).abs() < 1e-6);
        assert!((a.current_rms - 9.6 / 2f64.sqrt()).abs() < 0.01 && a.tracking_error < 1e-12);
        let c = a.current_spectrum.as_ref().unwrap();
        assert!((c.fundamental_hz - 50.0).abs() < 1e-9 && (c.amplitude[1] - 9.6).abs() < 0.01 && c.thd < 0.5);
        // back-EMF: line voltage about sqrt(3) (w lam + j w L I + R I)
        let we = 2.0 * PI * 50.0;
        let v1 = (0.05 * 9.6 + we * 0.4).hypot(we * 5e-3 * 9.6) * 3f64.sqrt();
        assert!((a.voltage_spectrum.as_ref().unwrap().amplitude[1] - v1).abs() < 0.01 * v1);
        assert!((a.p_in - a.p_mech - a.p_copper).abs() < 0.01 * a.p_in);
        // run-up against a load proportional to speed: T = k w at the end
        s.mechanical = true;
        s.speed_rpm = 0.0;
        s.inertia = 0.004;
        s.load_linear = 11.52 / 150.0;
        s.stop_time = 0.4;
        let b = simulate(&m, &s, 540.0).unwrap();
        assert!((b.speed_end - 150.0 * 60.0 / (2.0 * PI)).abs() < 2.0, "{}", b.speed_end);
        assert!(b.speed[100] > 0.0 && b.speed[100] < b.speed[1000]);
        // advance angle 0: current on the d axis, no torque
        s.advance_deg = 0.0;
        assert!(simulate(&m, &s, 540.0).unwrap().torque_mean.abs() < 1e-9);
    }

    #[test]
    fn hysteresis_inverter_keeps_the_band() {
        let r = linear(2, 0.4, 5e-3, 5e-3, false);
        let m = FluxModel::new(&r, 0, 0.0).unwrap();
        let mut s = SimSettings {
            supply: Supply::Hysteresis,
            mechanical: false,
            speed_rpm: 1500.0,
            current_peak: 9.6,
            band: 0.6,
            stop_time: 0.06,
            time_step: 5e-6,
            ..Default::default()
        };
        let a = simulate(&m, &s, 540.0).unwrap();
        let c = a.current_spectrum.as_ref().unwrap();
        assert!((c.amplitude[1] - 9.6).abs() < 0.2, "{}", c.amplitude[1]);
        // three legs without a neutral: the error can reach the whole band, plus a step's rise
        assert!(a.tracking_error < 0.6 + 0.35, "{}", a.tracking_error);
        assert!((a.torque_mean - 11.52).abs() < 0.2 && a.switching_hz > 1000.0);
        let v = a.v_ab.iter().fold(0.0f64, |m, x| m.max(x.abs()));
        assert!((v - 540.0).abs() < 1e-9);
        // a wider band switches less
        s.band = 2.4;
        let b = simulate(&m, &s, 540.0).unwrap();
        assert!(b.switching_hz < 0.5 * a.switching_hz && b.current_spectrum.unwrap().thd > c.thd);
    }

    #[test]
    fn pwm_current_control_and_speed_loop() {
        let r = linear(2, 0.4, 5e-3, 5e-3, false);
        let m = FluxModel::new(&r, 0, 0.0).unwrap();
        let mut s = SimSettings {
            supply: Supply::Pwm,
            mechanical: false,
            speed_rpm: 1500.0,
            current_peak: 9.6,
            carrier_hz: 5000.0,
            stop_time: 0.06,
            time_step: 2e-6,
            ..Default::default()
        };
        let a = simulate(&m, &s, 540.0).unwrap();
        let c = a.current_spectrum.as_ref().unwrap();
        assert!((c.amplitude[1] - 9.6).abs() < 0.15, "{}", c.amplitude[1]);
        assert!((a.torque_mean - 11.52).abs() < 0.2 && (a.switching_hz - 5000.0).abs() < 200.0, "{}", a.switching_hz);
        let we = 2.0 * PI * 50.0;
        let v1 = (0.05 * 9.6 + we * 0.4).hypot(we * 5e-3 * 9.6) * 3f64.sqrt();
        let vs = a.voltage_spectrum.as_ref().unwrap();
        assert!((vs.amplitude[1] - v1).abs() < 0.03 * v1, "{} vs {v1}", vs.amplitude[1]);
        // averaged inverter with a long step, PI speed control with a load step
        s.time_step = 1e-4;
        s.mechanical = true;
        s.speed_rpm = 0.0;
        s.inertia = 0.004;
        s.load_linear = 0.01;
        s.load_const = 5.0;
        s.load_step_time = 0.25;
        s.speed_control = true;
        s.speed_ref = 1000.0;
        s.current_peak = 20.0;
        s.stop_time = 0.5;
        let b = simulate(&m, &s, 540.0).unwrap();
        assert!(b.notes.iter().any(|n| n.contains("averaged")));
        assert!((b.speed_end - 1000.0).abs() < 5.0, "{}", b.speed_end);
        let peak = b.i_cmd.iter().fold(0.0f64, |m, x| m.max(*x));
        assert!((peak - 20.0).abs() < 1e-9);
        let dip = b.speed[2500..].iter().fold(f64::INFINITY, |m, x| m.min(*x));
        assert!(dip < 999.0 && dip > 800.0, "{dip}");
        // the settings survive the project file
        assert_eq!(SimSettings::from_value(&s.to_value()), s);
        assert!(simulate(&m, &SimSettings { time_step: 0.0, ..s.clone() }, 540.0).is_err());
    }
}
