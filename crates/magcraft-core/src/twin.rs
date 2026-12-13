//! Block diagram sheets in the manner of Ansys Twin Builder (Simplorer): signal blocks, circuit
//! elements and machines placed on a sheet, wired pin to pin, simulated in time, with scopes.
//!
//! Block names, quantity names and default values follow the component libraries shipped with
//! Twin Builder 2024 R2 (Simplorer Elements / Basic Elements: Continuous, Signal Processing,
//! Sources, Math and Discrete Blocks, Passive Elements, Sources, Semiconductors System Level,
//! Ideal Switches, Measurement, Time Functions, Electrical Machines). Blocks without a counterpart
//! there are marked `own`: PI, ABC2DQ, DQ2ABC, INV3, SCOPE, TIME and FEMOTOR, the machine of the
//! open results (its finite-element flux maps as the motor model).
//!
//! Simulation: fixed step. Each step evaluates the signal blocks in dependency order (outputs of
//! integrators, delays, meters and machines are states), then solves the circuit by modified nodal
//! analysis with backward Euler. Diodes, IGBTs and switches are piecewise linear; the factorised
//! matrix is kept per switch state, so a step costs one back substitution unless a new state
//! appears. The sheet file is the same text as Motor2D's `.m2dtwin`.
#![allow(clippy::neg_cmp_op_on_partial_ord, clippy::needless_range_loop, clippy::too_many_arguments, clippy::type_complexity)]
use std::collections::HashMap;
use std::sync::atomic::{AtomicBool, Ordering};
use std::sync::{Mutex, OnceLock};

use crate::flux_model::FluxModel;
use crate::{bail, Result, PI};

const TWO_PI: f64 = 2.0 * PI;

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum PinKind {
    In,
    Out,
    Elec,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Side {
    Left,
    Right,
    Top,
    Bottom,
}

#[derive(Debug, Clone)]
pub struct PinDef {
    pub name: String,
    pub kind: PinKind,
    pub side: Side,
}

#[derive(Debug, Clone)]
pub struct ParamDef {
    pub name: &'static str,
    pub label: &'static str,
    pub value: &'static str,
    pub choices: &'static [&'static str],
}

#[derive(Debug, Clone)]
pub struct BlockDef {
    pub ty: &'static str,
    pub title: &'static str,
    pub group: &'static str,
    pub pins: Vec<PinDef>,
    pub params: Vec<ParamDef>,
    pub w: i32,
    pub h: i32,
    pub own: bool,
}

fn pin(name: &str, kind: PinKind, side: Side) -> PinDef {
    PinDef { name: name.to_string(), kind, side }
}
fn i(name: &str) -> PinDef {
    pin(name, PinKind::In, Side::Left)
}
fn o(name: &str) -> PinDef {
    pin(name, PinKind::Out, Side::Right)
}
fn e(name: &str, side: Side) -> PinDef {
    pin(name, PinKind::Elec, side)
}
fn p(name: &'static str, label: &'static str, value: &'static str) -> ParamDef {
    ParamDef { name, label, value, choices: &[] }
}

pub fn catalog() -> &'static [BlockDef] {
    static C: OnceLock<Vec<BlockDef>> = OnceLock::new();
    C.get_or_init(|| {
        let mut c = Vec::new();
        let mut add = |ty, title, group, pins: Vec<PinDef>, params: Vec<ParamDef>, w, h, own| {
            c.push(BlockDef { ty, title, group, pins, params, w, h, own });
        };
        use Side::*;
        let s = "Sources";
        add("CONST", "Constant Value", s, vec![o("VAL")], vec![p("CONST", "Constant value", "1")], 70, 40, false);
        add("STEP", "Step Function", s, vec![o("VAL")], vec![p("AMPL", "Value after the step", "1"), p("T0", "Step time [s]", "0"), p("Y0", "Value before", "0")], 70, 40, false);
        let wave = |f: &'static str| vec![p("AMPL", "Amplitude", "1"), p("FREQ", "Frequency [Hz]", f), p("PHASE", "Phase [deg]", "0"), p("OFF", "Offset", "0")];
        let mut sine = wave("50");
        sine.push(p("TDELAY", "Delay [s]", "0"));
        add("SINE", "Sine Wave", s, vec![o("VAL")], sine, 70, 40, false);
        add("PULSE", "Pulse Wave", s, vec![o("VAL")], vec![p("AMPL", "Amplitude", "1"), p("FREQ", "Frequency [Hz]", "50"), p("DUTY", "Duty cycle (0..1)", "0.5"), p("OFF", "Offset", "0"), p("TDELAY", "Delay [s]", "0")], 70, 40, false);
        add("TRIANG", "Triangular Wave", s, vec![o("VAL")], wave("1000"), 70, 40, false);
        add("SAWTOOTH", "Saw-Tooth", s, vec![o("VAL")], wave("1000"), 70, 40, false);
        add("TIME", "Simulation Time", s, vec![o("VAL")], vec![], 70, 40, true);

        let c2 = "Continuous Blocks";
        let io = || vec![i("INPUT"), o("VAL")];
        add("GAIN", "Gain", c2, io(), vec![p("KP", "Proportional gain", "1")], 70, 40, false);
        add("INTG", "Integrator", c2, io(), vec![p("KI", "Integral gain", "1"), p("Y0", "Initial value", "0"), p("UL", "Upper limit (UL > LL: limited)", "0"), p("LL", "Lower limit", "0")], 70, 40, false);
        add("DIFF", "Derivative", c2, io(), vec![p("KD", "Derivative gain", "1")], 70, 40, false);
        add("GS", "S-Transfer Function", c2, io(), vec![p("NUM", "Numerator coefficients, highest power of s first", "1"), p("DEN", "Denominator coefficients, highest power of s first", "1 1")], 90, 40, false);
        add("PI", "PI Controller", c2, io(), vec![p("KP", "Proportional gain", "1"), p("KI", "Integral gain [1/s]", "1"), p("UL", "Upper limit (UL > LL: limited, with anti-windup)", "0"), p("LL", "Lower limit", "0")], 70, 40, true);

        let sp = "Signal Processing Blocks";
        add("SUM", "Summation", sp, vec![], vec![p("SIGNS", "One sign per input, e.g. +- or ++-", "+-")], 50, 60, false);
        add("MUL", "Multiplier", sp, vec![], vec![p("N", "Number of inputs (2..6)", "2")], 50, 60, false);
        add("NEG", "Negator", sp, io(), vec![], 50, 40, false);
        add("LIMIT", "Limiter", sp, io(), vec![p("UL", "Upper limit", "1"), p("LL", "Lower limit", "-1")], 70, 40, false);
        add("COMP", "Comparator", sp, io(), vec![p("THRES", "Threshold", "0"), p("VAL1", "Output when INPUT >= THRES", "1"), p("VAL2", "Output when INPUT < THRES", "-1")], 70, 40, false);
        add("TPH", "Two-Point Element with Hysteresis", sp, io(), vec![p("THRES1", "Upper threshold: output becomes VAL1 at or above it", "0.1"), p("THRES2", "Lower threshold: output becomes VAL2 at or below it", "-0.1"), p("VAL1", "Output above", "1"), p("VAL2", "Output below", "-1"), p("Y0", "Initial output", "-1")], 70, 40, false);
        add("MAX", "Maximum Input", sp, vec![i("INPUT[0]"), i("INPUT[1]"), o("VAL")], vec![], 50, 60, false);
        add("MIN", "Minimum Input", sp, vec![i("INPUT[0]"), i("INPUT[1]"), o("VAL")], vec![], 50, 60, false);
        add("FCT", "Math Function", "Math Blocks", io(), vec![ParamDef { name: "FCT", label: "Function", value: "sin", choices: &["sin", "cos", "tan", "sinh", "acos", "exp", "ln", "abs", "1/x"] }], 70, 40, false);
        add("SAH", "Sample & Hold", "Discrete Blocks", io(), vec![p("TS", "Sample time [s]", "0.001"), p("Y0", "Initial value", "0")], 70, 40, false);
        add("UNITDELAY", "Unit Delay", "Discrete Blocks", io(), vec![p("TS", "Sample time [s]", "0.001"), p("Q0", "Initial value", "0")], 80, 40, false);
        add("ABC2DQ", "abc to dq", "Transformations", vec![i("A"), i("B"), i("C"), i("THETA"), o("D"), o("Q")], vec![], 80, 100, true);
        add("DQ2ABC", "dq to abc", "Transformations", vec![i("D"), i("Q"), i("THETA"), o("A"), o("B"), o("C")], vec![], 80, 80, true);

        let two = || vec![e("N1", Left), e("N2", Right)];
        let pa = "Passive Elements";
        add("R", "Resistor", pa, two(), vec![p("R", "Resistance [ohm]", "1000")], 60, 40, false);
        add("L", "Inductor", pa, two(), vec![p("L", "Inductance [H]", "0.001"), p("I0", "Initial current [A]", "0")], 60, 40, false);
        add("C", "Capacitor", pa, two(), vec![p("C", "Capacitance [F]", "1e-6"), p("V0", "Initial voltage [V]", "0")], 60, 40, false);
        add("GND", "Ground", pa, vec![e("N", Top)], vec![], 40, 30, false);
        let es = "Sources (Circuit)";
        add("E", "Voltage Source", es, two(), vec![ParamDef { name: "Type", label: "Kind", value: "DC", choices: &["DC", "Sine"] }, p("EMF", "DC value [V]", "1"), p("AMPL", "Sine amplitude [V]", "326"), p("FREQ", "Sine frequency [Hz]", "50"), p("PHASE", "Sine phase [deg]", "0")], 60, 40, false);
        add("EC", "Controlled Voltage Source", es, vec![e("N1", Left), e("N2", Right), pin("QUANT", PinKind::In, Top)], vec![p("FACT", "Voltage per unit of the control signal", "1")], 60, 40, false);
        add("I", "Current Source", es, two(), vec![p("IS", "Current from N1 to N2 inside the source [A]", "1")], 60, 40, false);
        let se = "Semiconductors System Level";
        let dp = || vec![p("VF", "Forward voltage [V]", "0.8"), p("RB", "Bulk resistance [ohm]", "0.001"), p("RR", "Reverse resistance [ohm]", "100000")];
        add("D", "Diode", se, vec![e("A", Left), e("C", Right)], dp(), 60, 40, false);
        add("IGBT", "IGBT", se, vec![e("C", Left), e("E", Right), pin("CTRL", PinKind::In, Top)], dp(), 60, 40, false);
        let sw = || vec![p("RON", "Closed resistance [ohm]", "0.001"), p("ROFF", "Open resistance [ohm]", "1e6")];
        add("S", "Ideal Switch", "Ideal Switches", vec![e("N1", Left), e("N2", Right), pin("CTRL", PinKind::In, Top)], sw(), 60, 40, false);
        add("INV3", "Three-Phase Bridge", se, vec![e("DCP", Top), e("DCN", Bottom), i("GA"), i("GB"), i("GC"), e("A", Right), e("B", Right), e("C", Right)], sw(), 90, 80, true);
        add("VM", "Voltmeter", "Measurement", vec![e("N1", Left), e("N2", Right), pin("V", PinKind::Out, Bottom)], vec![], 60, 40, false);
        add("AM", "Ammeter", "Measurement", vec![e("N1", Left), e("N2", Right), pin("I", PinKind::Out, Bottom)], vec![], 60, 40, false);
        let ma = "Electrical Machines";
        let mpins = || vec![e("A", Left), e("B", Left), e("C", Left), pin("LOAD", PinKind::In, Bottom), o("N"), o("MI"), o("PHI"), o("THETA")];
        add("SYMP", "PM Synchronous Machine", ma, mpins(), vec![p("R1", "Stator resistance [ohm]", "0.4"), p("L1D", "d-axis inductance [H]", "0.042"), p("L1Q", "q-axis inductance [H]", "0.042"), p("KE", "Rotor flux linkage [Wb]", "0.875"), p("P", "Pole pairs", "2"), p("J", "Moment of inertia [kg m2] (0: speed held at N0)", "0.075"), p("N0", "Initial speed [rpm]", "0"), p("PHI0", "Initial rotor angle [deg]", "0"), p("DAMP", "Viscous damping [N m s/rad]", "0")], 110, 100, false);
        add("FEMOTOR", "This design (FE flux maps)", ma, mpins(), vec![p("R1", "Stator resistance [ohm] (0: the design's)", "0"), p("J", "Moment of inertia [kg m2] (0: speed held at N0)", "0.01"), p("N0", "Initial speed [rpm]", "0"), p("PHI0", "Initial rotor angle [deg]", "0"), p("DAMP", "Viscous damping [N m s/rad]", "0")], 110, 100, true);
        add("DCMP", "DC Machine, Permanent Magnet", ma, vec![e("N1", Left), e("N2", Left), pin("LOAD", PinKind::In, Bottom), o("N"), o("MI")], vec![p("RA", "Armature resistance [ohm]", "1"), p("LA", "Armature inductance [H]", "0.01"), p("KE", "Rotor flux linkage [Wb] (V s/rad)", "1"), p("J", "Moment of inertia [kg m2]", "0.075"), p("N0", "Initial speed [rpm]", "0"), p("DAMP", "Viscous damping [N m s/rad]", "0")], 110, 60, false);
        add("SCOPE", "Scope", "Scopes", vec![], vec![p("N", "Number of inputs (1..6)", "1"), p("TITLE", "Title", "")], 260, 160, true);
        c
    })
}

pub fn find_def(ty: &str) -> Option<&'static BlockDef> {
    catalog().iter().find(|d| d.ty == ty)
}

#[derive(Debug, Clone, PartialEq)]
pub struct Block {
    pub id: u32,
    pub ty: String,
    pub name: String,
    pub x: i32,
    pub y: i32,
    /// quarter turns clockwise
    pub rot: u8,
    pub values: Vec<String>,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Wire {
    pub from: (u32, usize),
    pub to: (u32, usize),
}

#[derive(Debug, Clone, PartialEq)]
pub struct Sheet {
    pub title: String,
    pub blocks: Vec<Block>,
    pub wires: Vec<Wire>,
    pub stop: f64,
    pub step: f64,
    pub next_id: u32,
}

impl Default for Sheet {
    fn default() -> Self {
        Self { title: "Sheet1".into(), blocks: vec![], wires: vec![], stop: 0.1, step: 1e-5, next_id: 1 }
    }
}

fn signs_of(b: &Block) -> String {
    let mut r: String = b.values.first().map(|s| s.chars().filter(|c| *c == '+' || *c == '-').collect()).unwrap_or_default();
    if r.len() < 2 {
        r = "+-".into();
    }
    r.truncate(6);
    r
}

fn count_param(b: &Block, name: &str, lo: usize, hi: usize) -> usize {
    let Some(d) = find_def(&b.ty) else { return lo };
    let k = d.params.iter().position(|q| q.name == name);
    k.and_then(|k| b.values.get(k)).and_then(|v| v.trim().parse::<usize>().ok()).unwrap_or(lo).clamp(lo, hi)
}

/// The pins of a block (SUM, MUL and SCOPE have as many inputs as their parameters say).
pub fn pins_of(b: &Block) -> Vec<PinDef> {
    let inputs = |n: usize, f: &dyn Fn(usize) -> String, out: bool| {
        let mut v: Vec<PinDef> = (0..n).map(|k| pin(&f(k), PinKind::In, Side::Left)).collect();
        if out {
            v.push(o("VAL"));
        }
        v
    };
    match b.ty.as_str() {
        "SUM" => inputs(signs_of(b).len(), &|k| format!("INPUT[{k}]"), true),
        "MUL" => inputs(count_param(b, "N", 2, 6), &|k| format!("INPUT[{k}]"), true),
        "SCOPE" => inputs(count_param(b, "N", 1, 6), &|k| format!("IN{}", k + 1), false),
        _ => find_def(&b.ty).map(|d| d.pins.clone()).unwrap_or_default(),
    }
}

fn base_size(b: &Block, pins: &[PinDef]) -> (i32, i32) {
    let (mut w, mut h) = find_def(&b.ty).map(|d| (d.w, d.h)).unwrap_or((70, 40));
    let n = |s: Side| pins.iter().filter(|q| q.side == s).count() as i32;
    h = h.max(20 * (n(Side::Left).max(n(Side::Right)) + 1));
    w = w.max(20 * (n(Side::Top).max(n(Side::Bottom)) + 1));
    (w, h)
}

pub fn size_of(b: &Block) -> (i32, i32) {
    let (w, h) = base_size(b, &pins_of(b));
    if b.rot % 2 == 1 {
        (h, w)
    } else {
        (w, h)
    }
}

fn rotated(mut s: Side, rot: u8) -> Side {
    for _ in 0..rot % 4 {
        s = match s {
            Side::Left => Side::Top,
            Side::Top => Side::Right,
            Side::Right => Side::Bottom,
            Side::Bottom => Side::Left,
        };
    }
    s
}

pub fn pin_side(b: &Block, k: usize) -> Side {
    pins_of(b).get(k).map(|q| rotated(q.side, b.rot)).unwrap_or(Side::Left)
}

/// Sheet coordinates of a pin.
pub fn pin_position(b: &Block, k: usize) -> (i32, i32) {
    let pins = pins_of(b);
    let Some(q) = pins.get(k) else { return (b.x, b.y) };
    let (bw, bh) = base_size(b, &pins);
    let index = pins[..k].iter().filter(|r| r.side == q.side).count() as i32;
    let count = pins.iter().filter(|r| r.side == q.side).count() as i32;
    let vertical = matches!(q.side, Side::Left | Side::Right);
    let along = ((if vertical { bh } else { bw }) * (index + 1) / (count + 1) + 5) / 10 * 10;
    let (mut x, mut y) = match q.side {
        Side::Left => (0, along),
        Side::Right => (bw, along),
        Side::Top => (along, 0),
        Side::Bottom => (along, bh),
    };
    let mut h = bh;
    let mut w = bw;
    for _ in 0..b.rot % 4 {
        (x, y) = (h - y, x);
        std::mem::swap(&mut w, &mut h);
    }
    (b.x + x, b.y + y)
}

impl Sheet {
    pub fn find(&self, id: u32) -> Option<&Block> {
        self.blocks.iter().find(|b| b.id == id)
    }
    pub fn find_mut(&mut self, id: u32) -> Option<&mut Block> {
        self.blocks.iter_mut().find(|b| b.id == id)
    }
    pub fn by_name(&self, name: &str) -> Option<&Block> {
        self.blocks.iter().find(|b| b.name == name)
    }
    /// Adds a block with default values and a free name (GAIN1, GAIN2, ...); returns its id.
    pub fn add(&mut self, ty: &str, x: i32, y: i32) -> Result<u32> {
        let Some(d) = find_def(ty) else { bail!("Unknown block type {ty}.") };
        let mut n = 1;
        while self.blocks.iter().any(|b| b.name == format!("{ty}{n}")) {
            n += 1;
        }
        let id = self.next_id;
        self.next_id += 1;
        self.blocks.push(Block { id, ty: ty.into(), name: format!("{ty}{n}"), x, y, rot: 0, values: d.params.iter().map(|q| q.value.to_string()).collect() });
        Ok(id)
    }
    pub fn set(&mut self, id: u32, param: &str, value: &str) -> Result<()> {
        let Some(b) = self.find_mut(id) else { bail!("No such block.") };
        let d = find_def(&b.ty).unwrap();
        let Some(k) = d.params.iter().position(|q| q.name == param) else { bail!("{} has no parameter {param}.", b.ty) };
        b.values.resize(d.params.len(), String::new());
        b.values[k] = value.into();
        Ok(())
    }
    pub fn get(&self, b: &Block, param: &str) -> String {
        find_def(&b.ty).and_then(|d| d.params.iter().position(|q| q.name == param)).and_then(|k| b.values.get(k).cloned()).unwrap_or_default()
    }
    pub fn remove(&mut self, id: u32) {
        self.wires.retain(|w| w.from.0 != id && w.to.0 != id);
        self.blocks.retain(|b| b.id != id);
    }
    /// Why two pins cannot be wired; `None` when they can (the order does not matter).
    pub fn cannot_connect(&self, a: (u32, usize), b: (u32, usize)) -> Option<String> {
        let (Some(ba), Some(bb)) = (self.find(a.0), self.find(b.0)) else { return Some("no such block".into()) };
        if a == b {
            return Some("a pin cannot be wired to itself".into());
        }
        let (pa, pb) = (pins_of(ba), pins_of(bb));
        let (Some(qa), Some(qb)) = (pa.get(a.1), pb.get(b.1)) else { return Some("no such pin".into()) };
        if (qa.kind == PinKind::Elec) != (qb.kind == PinKind::Elec) {
            return Some("a signal pin cannot be wired to a circuit terminal (use VM, AM or EC)".into());
        }
        if qa.kind != PinKind::Elec {
            if qa.kind == qb.kind {
                return Some(if qa.kind == PinKind::In { "two inputs: one end must be an output" } else { "two outputs cannot be wired together" }.into());
            }
            let input = if qa.kind == PinKind::In { a } else { b };
            if self.wires.iter().any(|w| w.from == input || w.to == input) {
                return Some("this input already has a wire".into());
            }
        }
        if self.wires.iter().any(|w| (w.from == a && w.to == b) || (w.from == b && w.to == a)) {
            return Some("already wired".into());
        }
        None
    }
    fn resolve(&self, r: &str) -> Result<(u32, usize)> {
        let Some((name, pin_name)) = r.split_once('.') else { bail!("Write Block.PIN: {r}") };
        let Some(b) = self.by_name(name) else { bail!("No block named {name}.") };
        match pins_of(b).iter().position(|q| q.name == pin_name) {
            Some(k) => Ok((b.id, k)),
            None => bail!("{name} has no pin {pin_name}."),
        }
    }
    /// Connects two pins given as "Block.PIN".
    pub fn connect(&mut self, from: &str, to: &str) -> Result<()> {
        let (a, b) = (self.resolve(from)?, self.resolve(to)?);
        if let Some(why) = self.cannot_connect(a, b) {
            bail!("{from} - {to}: {why}");
        }
        self.wires.push(Wire { from: a, to: b });
        Ok(())
    }
    /// Drops the wires on pins that no longer exist.
    pub fn prune_wires(&mut self) {
        let counts: HashMap<u32, usize> = self.blocks.iter().map(|b| (b.id, pins_of(b).len())).collect();
        self.wires.retain(|w| counts.get(&w.from.0).is_some_and(|n| w.from.1 < *n) && counts.get(&w.to.0).is_some_and(|n| w.to.1 < *n));
    }

    pub fn to_text(&self) -> String {
        let mut o = format!("m2dtwin\t1\ntitle\t{}\nsim\t{}\t{}\n", self.title, self.stop, self.step);
        for b in &self.blocks {
            o += &format!("block\t{}\t{}\t{}\t{}\t{}\t{}", b.id, b.ty, b.name, b.x, b.y, b.rot);
            if let Some(d) = find_def(&b.ty) {
                for (q, v) in d.params.iter().zip(&b.values) {
                    o += &format!("\t{}={}", q.name, v);
                }
            }
            o.push('\n');
        }
        for w in &self.wires {
            o += &format!("wire\t{}\t{}\t{}\t{}\n", w.from.0, w.from.1, w.to.0, w.to.1);
        }
        o
    }

    pub fn from_text(text: &str) -> Result<Sheet> {
        let mut s = Sheet::default();
        let mut header = false;
        for line in text.lines() {
            let f: Vec<&str> = line.trim_end_matches('\r').split('\t').collect();
            let num = |k: usize| f.get(k).and_then(|v| v.trim().parse::<f64>().ok()).unwrap_or(0.0);
            match f[0] {
                "m2dtwin" => header = true,
                "title" if f.len() > 1 => s.title = f[1].into(),
                "sim" if f.len() > 2 => {
                    s.stop = num(1);
                    s.step = num(2);
                }
                "block" if f.len() >= 7 => {
                    let Some(d) = find_def(f[2]) else { bail!("Unknown block type {}.", f[2]) };
                    let mut values: Vec<String> = d.params.iter().map(|q| q.value.to_string()).collect();
                    for kv in &f[7..] {
                        if let Some((k, v)) = kv.split_once('=') {
                            if let Some(n) = d.params.iter().position(|q| q.name == k) {
                                values[n] = v.into();
                            }
                        }
                    }
                    let id = num(1) as u32;
                    s.next_id = s.next_id.max(id + 1);
                    s.blocks.push(Block { id, ty: f[2].into(), name: f[3].into(), x: num(4) as i32, y: num(5) as i32, rot: (num(6) as i64).rem_euclid(4) as u8, values });
                }
                "wire" if f.len() >= 5 => s.wires.push(Wire { from: (num(1) as u32, num(2) as usize), to: (num(3) as u32, num(4) as usize) }),
                _ => {}
            }
        }
        if !header {
            bail!("Not a sheet file.");
        }
        s.prune_wires();
        Ok(s)
    }
}

// ------------------------------------------------------------------ expressions

struct Parser<'a> {
    s: &'a [u8],
    i: usize,
}

impl Parser<'_> {
    fn skip(&mut self) {
        while self.i < self.s.len() && self.s[self.i].is_ascii_whitespace() {
            self.i += 1;
        }
    }
    fn eat(&mut self, c: u8) -> bool {
        self.skip();
        if self.s.get(self.i) == Some(&c) {
            self.i += 1;
            true
        } else {
            false
        }
    }
    fn sum(&mut self) -> Option<f64> {
        let mut v = self.product()?;
        loop {
            if self.eat(b'+') {
                v += self.product()?;
            } else if self.eat(b'-') {
                v -= self.product()?;
            } else {
                return Some(v);
            }
        }
    }
    fn product(&mut self) -> Option<f64> {
        let mut v = self.unary()?;
        loop {
            if self.eat(b'*') {
                v *= self.unary()?;
            } else if self.eat(b'/') {
                v /= self.unary()?;
            } else {
                return Some(v);
            }
        }
    }
    fn unary(&mut self) -> Option<f64> {
        if self.eat(b'-') {
            return Some(-self.unary()?);
        }
        if self.eat(b'+') {
            return self.unary();
        }
        let b = self.atom()?;
        if self.eat(b'^') {
            return Some(b.powf(self.unary()?));
        }
        Some(b)
    }
    fn word(&mut self) -> String {
        let a = self.i;
        while self.i < self.s.len() && (self.s[self.i].is_ascii_alphabetic() || self.s[self.i] == b'_') {
            self.i += 1;
        }
        String::from_utf8_lossy(&self.s[a..self.i]).into_owned()
    }
    fn atom(&mut self) -> Option<f64> {
        self.skip();
        if self.eat(b'(') {
            let v = self.sum()?;
            return self.eat(b')').then_some(v);
        }
        let c = *self.s.get(self.i)?;
        if c.is_ascii_digit() || c == b'.' {
            let a = self.i;
            while self.i < self.s.len() && (self.s[self.i].is_ascii_digit() || self.s[self.i] == b'.') {
                self.i += 1;
            }
            // exponent: e or E followed by digits (so that 10e-3 reads, and "5 exp" does not)
            if self.i < self.s.len() && (self.s[self.i] == b'e' || self.s[self.i] == b'E') {
                let mut j = self.i + 1;
                if j < self.s.len() && (self.s[j] == b'+' || self.s[j] == b'-') {
                    j += 1;
                }
                if j < self.s.len() && self.s[j].is_ascii_digit() {
                    while j < self.s.len() && self.s[j].is_ascii_digit() {
                        j += 1;
                    }
                    self.i = j;
                }
            }
            let v: f64 = std::str::from_utf8(&self.s[a..self.i]).ok()?.parse().ok()?;
            let u = self.word();
            const UNITS: [&str; 17] = ["", "ohm", "H", "F", "farad", "V", "A", "s", "Hz", "W", "Wb", "Nm", "rpm", "deg", "rad", "kgm", "NewtonMeter"];
            if UNITS.contains(&u.as_str()) {
                return Some(v);
            }
            let f = match u.as_bytes()[0] {
                b'k' => 1e3,
                b'M' => 1e6,
                b'G' => 1e9,
                b'm' => 1e-3,
                b'u' => 1e-6,
                b'n' => 1e-9,
                b'p' => 1e-12,
                _ => return None,
            };
            return UNITS.contains(&&u[1..]).then_some(v * f);
        }
        let w = self.word();
        if w == "pi" || w == "PI" {
            return Some(PI);
        }
        if w.is_empty() || !self.eat(b'(') {
            return None;
        }
        let a = self.sum()?;
        if !self.eat(b')') {
            return None;
        }
        Some(match w.as_str() {
            "sqrt" => a.sqrt(),
            "sin" => a.sin(),
            "cos" => a.cos(),
            "abs" => a.abs(),
            "exp" => a.exp(),
            _ => return None,
        })
    }
}

/// A value such as `10m`, `4.7k`, `2*pi*50`, `sqrt(2)*230`.
pub fn evaluate(text: &str) -> Result<f64> {
    let mut q = Parser { s: text.as_bytes(), i: 0 };
    let v = q.sum();
    q.skip();
    match v {
        Some(v) if q.i == q.s.len() => Ok(v),
        _ => bail!("Cannot read the value \"{text}\"."),
    }
}

// ------------------------------------------------------------------ examples

struct Builder {
    s: Sheet,
}

impl Builder {
    fn new(title: &str, stop: f64, step: f64) -> Self {
        Self { s: Sheet { title: title.into(), stop, step, ..Default::default() } }
    }
    fn add(&mut self, ty: &str, name: &str, x: i32, y: i32, values: &[(&str, &str)], rot: u8) {
        let id = self.s.add(ty, x, y).expect("block type");
        for (k, v) in values {
            self.s.set(id, k, v).expect("parameter");
        }
        let b = self.s.find_mut(id).unwrap();
        b.name = name.into();
        b.rot = rot;
    }
    fn wire(&mut self, a: &str, b: &str) {
        self.s.connect(a, b).expect("example wire");
    }
}

pub const EXAMPLES: [(&str, &str); 6] = [
    ("RC step response", "A voltage source charges a capacitor through a resistor; the scope shows the capacitor voltage."),
    ("DC machine, PI speed control", "Speed error -> PI -> controlled voltage source -> PM DC machine; a load step at 1 s."),
    ("Three-phase inverter, sine PWM", "Three sine references against a triangular carrier switch a bridge feeding an R-L load."),
    ("PM machine, hysteresis current control", "Speed PI -> q current -> dq to abc -> hysteresis elements -> bridge -> PM synchronous machine."),
    ("Three-phase diode rectifier", "Six diodes with line inductance, a smoothing capacitor and a resistive load."),
    ("This design on an inverter", "The machine of the open results (its FE flux maps) with speed PI and hysteresis current control."),
];

fn pm_drive(title: &str, motor: Option<&FluxModel>) -> Sheet {
    // with the flux maps of a design: current limit, load and inertia sized to it
    let (limit, load, inertia, vdc) = match motor {
        Some(m) => {
            let i = 0.8 * m.i_max;
            let t = m.at(0.0, i).torque.abs().max(1e-6);
            let we = m.pole_pairs * 1500.0 * TWO_PI / 60.0;
            let v = 2.2 * (we * (m.lam_pm.abs() + m.lq.max(m.ld) * i) + m.resistance * i);
            (i, 0.4 * t, t * 0.15 / (1500.0 * TWO_PI / 60.0), v.max(24.0))
        }
        None => (20.0, 20.0, 0.075, 600.0),
    };
    let band = format!("{:.4}", 0.025 * limit);
    let mut b = Builder::new(title, 0.5, 5e-6);
    b.add("CONST", "n_ref", 30, 110, &[("CONST", "1500")], 0);
    b.add("SUM", "SUM_n", 140, 100, &[], 0);
    b.add("PI", "PI_n", 230, 110, &[("KP", &format!("{:.4}", limit / 40.0)), ("KI", &format!("{:.4}", limit / 4.0)), ("UL", &format!("{limit:.4}")), ("LL", &format!("{:.4}", -limit))], 0);
    b.add("CONST", "id_ref", 230, 30, &[("CONST", "0")], 0);
    b.add("DQ2ABC", "DQ2ABC1", 350, 70, &[], 0);
    b.add("E", "Vdc", 700, 40, &[("EMF", &format!("{vdc:.0}"))], 1);
    b.add("INV3", "INV1", 770, 150, &[], 0);
    b.add("GND", "GND1", 700, 120, &[], 0);
    b.add("GND", "GND2", 800, 260, &[], 0);
    if motor.is_some() {
        b.add("FEMOTOR", "M1", 1040, 120, &[("J", &format!("{inertia:.6}"))], 0);
    } else {
        b.add("SYMP", "M1", 1040, 120, &[], 0);
    }
    b.add("STEP", "T_load", 960, 320, &[("AMPL", &format!("{load:.4}")), ("T0", "0.35")], 0);
    for (k, ph) in ["a", "b", "c"].iter().enumerate() {
        let y = 210 + 90 * k as i32;
        let up = ph.to_uppercase();
        b.add("SUM", &format!("SUM_{ph}"), 500, y, &[], 0);
        b.add("TPH", &format!("TPH_{ph}"), 610, y + 10, &[("THRES1", &band), ("THRES2", &format!("-{band}"))], 0);
        b.add("AM", &format!("AM_{ph}"), 910, 80 + 70 * k as i32, &[], 0);
        b.wire(&format!("DQ2ABC1.{up}"), &format!("SUM_{ph}.INPUT[0]"));
        b.wire(&format!("AM_{ph}.I"), &format!("SUM_{ph}.INPUT[1]"));
        b.wire(&format!("SUM_{ph}.VAL"), &format!("TPH_{ph}.INPUT"));
        b.wire(&format!("TPH_{ph}.VAL"), &format!("INV1.G{up}"));
        b.wire(&format!("INV1.{up}"), &format!("AM_{ph}.N1"));
        b.wire(&format!("AM_{ph}.N2"), &format!("M1.{up}"));
    }
    for (a, c) in [("n_ref.VAL", "SUM_n.INPUT[0]"), ("M1.N", "SUM_n.INPUT[1]"), ("SUM_n.VAL", "PI_n.INPUT"), ("id_ref.VAL", "DQ2ABC1.D"), ("PI_n.VAL", "DQ2ABC1.Q"), ("M1.THETA", "DQ2ABC1.THETA"), ("Vdc.N1", "INV1.DCP"), ("Vdc.N2", "GND1.N"), ("INV1.DCN", "GND2.N"), ("T_load.VAL", "M1.LOAD")] {
        b.wire(a, c);
    }
    b.add("SCOPE", "Speed", 1220, 10, &[("N", "2"), ("TITLE", "Speed and reference [rpm]")], 0);
    b.add("SCOPE", "Currents", 1220, 200, &[("N", "3"), ("TITLE", "Phase currents [A]")], 0);
    b.add("SCOPE", "Torque", 1220, 390, &[("N", "2"), ("TITLE", "Torque and load [N m]")], 0);
    for (a, c) in [("M1.N", "Speed.IN1"), ("n_ref.VAL", "Speed.IN2"), ("AM_a.I", "Currents.IN1"), ("AM_b.I", "Currents.IN2"), ("AM_c.I", "Currents.IN3"), ("M1.MI", "Torque.IN1"), ("T_load.VAL", "Torque.IN2")] {
        b.wire(a, c);
    }
    b.s
}

/// An example sheet; `motor`: the flux-map model of the open results, for the last example.
pub fn example(index: usize, motor: Option<&FluxModel>) -> Result<Sheet> {
    let b = match index {
        0 => {
            let mut b = Builder::new(EXAMPLES[0].0, 0.01, 1e-5);
            b.add("E", "E1", 110, 150, &[("EMF", "10")], 1);
            b.add("R", "R1", 200, 80, &[("R", "1k")], 0);
            b.add("C", "C1", 310, 150, &[("C", "1u")], 1);
            b.add("VM", "VM1", 400, 150, &[], 1);
            b.add("GND", "GND1", 220, 270, &[], 0);
            b.add("SCOPE", "Scope1", 520, 70, &[("TITLE", "Capacitor voltage [V]")], 0);
            for (a, c) in [("E1.N1", "R1.N1"), ("R1.N2", "C1.N1"), ("C1.N1", "VM1.N1"), ("E1.N2", "GND1.N"), ("C1.N2", "GND1.N"), ("VM1.N2", "GND1.N"), ("VM1.V", "Scope1.IN1")] {
                b.wire(a, c);
            }
            b
        }
        1 => {
            let mut b = Builder::new(EXAMPLES[1].0, 2.0, 1e-4);
            b.add("CONST", "n_ref", 40, 90, &[("CONST", "1000")], 0);
            b.add("SUM", "SUM1", 160, 80, &[], 0);
            b.add("PI", "PI1", 250, 90, &[("KP", "0.5"), ("KI", "5"), ("UL", "200"), ("LL", "-200")], 0);
            b.add("EC", "EC1", 400, 220, &[], 1);
            b.add("AM", "AM1", 480, 150, &[], 0);
            b.add("DCMP", "M1", 600, 150, &[], 0);
            b.add("GND", "GND1", 480, 330, &[], 0);
            b.add("STEP", "T_load", 500, 400, &[("AMPL", "20"), ("T0", "1")], 0);
            b.add("SCOPE", "Speed", 800, 30, &[("N", "2"), ("TITLE", "Speed and reference [rpm]")], 0);
            b.add("SCOPE", "Current", 800, 220, &[("TITLE", "Armature current [A]")], 0);
            b.add("SCOPE", "Voltage", 800, 410, &[("TITLE", "Controller output [V]")], 0);
            for (a, c) in [("n_ref.VAL", "SUM1.INPUT[0]"), ("M1.N", "SUM1.INPUT[1]"), ("SUM1.VAL", "PI1.INPUT"), ("PI1.VAL", "EC1.QUANT"), ("EC1.N1", "AM1.N1"), ("AM1.N2", "M1.N1"), ("M1.N2", "GND1.N"), ("EC1.N2", "GND1.N"), ("T_load.VAL", "M1.LOAD"), ("M1.N", "Speed.IN1"), ("n_ref.VAL", "Speed.IN2"), ("AM1.I", "Current.IN1"), ("PI1.VAL", "Voltage.IN1")] {
                b.wire(a, c);
            }
            b
        }
        2 => {
            let mut b = Builder::new("Three-phase inverter, sine PWM, R-L load", 0.06, 2e-6);
            b.add("TRIANG", "carrier", 40, 330, &[("FREQ", "2000")], 0);
            b.add("E", "Vdc", 520, 40, &[("EMF", "300")], 1);
            b.add("INV3", "INV1", 500, 150, &[], 0);
            b.add("GND", "GND1", 430, 300, &[], 0);
            for (k, ph) in ["a", "b", "c"].iter().enumerate() {
                let y = 60 + 90 * k as i32;
                let y2 = 110 + 70 * k as i32;
                let up = ph.to_uppercase();
                b.add("SINE", &format!("ref_{ph}"), 40, y, &[("AMPL", "0.8"), ("PHASE", ["0", "-120", "-240"][k])], 0);
                b.add("SUM", &format!("SUM_{ph}"), 180, y - 10, &[], 0);
                b.add("COMP", &format!("COMP_{ph}"), 290, y, &[], 0);
                b.add("AM", &format!("AM_{ph}"), 680, y2, &[], 0);
                b.add("R", &format!("R_{ph}"), 790, y2, &[("R", "10")], 0);
                b.add("L", &format!("L_{ph}"), 900, y2, &[("L", "10m")], 0);
                b.wire(&format!("ref_{ph}.VAL"), &format!("SUM_{ph}.INPUT[0]"));
                b.wire("carrier.VAL", &format!("SUM_{ph}.INPUT[1]"));
                b.wire(&format!("SUM_{ph}.VAL"), &format!("COMP_{ph}.INPUT"));
                b.wire(&format!("COMP_{ph}.VAL"), &format!("INV1.G{up}"));
                b.wire(&format!("INV1.{up}"), &format!("AM_{ph}.N1"));
                b.wire(&format!("AM_{ph}.N2"), &format!("R_{ph}.N1"));
                b.wire(&format!("R_{ph}.N2"), &format!("L_{ph}.N1"));
                if k > 0 {
                    b.wire(&format!("L_{ph}.N2"), "L_a.N2");
                }
            }
            b.add("VM", "VM_ab", 680, 330, &[], 0);
            b.add("SCOPE", "Currents", 1010, 30, &[("N", "3"), ("TITLE", "Phase currents [A]")], 0);
            b.add("SCOPE", "LineVoltage", 1010, 220, &[("TITLE", "Line voltage A-B [V]")], 0);
            b.add("SCOPE", "Modulation", 1010, 410, &[("N", "2"), ("TITLE", "Reference and carrier")], 0);
            for (a, c) in [("Vdc.N1", "INV1.DCP"), ("Vdc.N2", "GND1.N"), ("INV1.DCN", "GND1.N"), ("VM_ab.N1", "INV1.A"), ("VM_ab.N2", "INV1.B"), ("AM_a.I", "Currents.IN1"), ("AM_b.I", "Currents.IN2"), ("AM_c.I", "Currents.IN3"), ("VM_ab.V", "LineVoltage.IN1"), ("ref_a.VAL", "Modulation.IN1"), ("carrier.VAL", "Modulation.IN2")] {
                b.wire(a, c);
            }
            b
        }
        3 => return Ok(pm_drive("PM machine, hysteresis current control, PI speed loop", None)),
        4 => {
            let mut b = Builder::new(EXAMPLES[4].0, 0.08, 1e-5);
            let (dp, dn) = (["D1", "D3", "D5"], ["D4", "D6", "D2"]);
            for (k, ph) in ["a", "b", "c"].iter().enumerate() {
                let x = 370 + 90 * k as i32;
                let y = 120 + 80 * k as i32;
                b.add("E", &format!("E_{ph}"), 100, y, &[("Type", "Sine"), ("AMPL", "326"), ("PHASE", ["0", "-120", "-240"][k])], 0);
                b.add("L", &format!("L_{ph}"), 200, y, &[("L", "0.5m")], 0);
                b.add("D", dp[k], x, 60, &[], 3);
                b.add("D", dn[k], x, 330, &[], 3);
                b.wire(&format!("{}.A", dp[k]), &format!("{}.C", dn[k]));
                b.wire(&format!("E_{ph}.N2"), &format!("L_{ph}.N1"));
                if k > 0 {
                    b.wire(&format!("E_{ph}.N1"), "E_a.N1");
                    b.wire(&format!("{}.C", dp[k]), "D1.C");
                    b.wire(&format!("{}.A", dn[k]), "D4.A");
                }
            }
            b.add("AM", "AM_a", 270, 40, &[], 0);
            b.add("GND", "GND1", 50, 320, &[], 0);
            b.add("C", "C1", 680, 190, &[("C", "470u")], 1);
            b.add("R", "R1", 770, 190, &[("R", "50")], 1);
            b.add("VM", "VM1", 860, 190, &[], 1);
            b.add("SCOPE", "DcVoltage", 980, 40, &[("TITLE", "DC voltage [V]")], 0);
            b.add("SCOPE", "LineCurrent", 980, 230, &[("TITLE", "Phase A current [A]")], 0);
            for (a, c) in [("L_a.N2", "AM_a.N1"), ("AM_a.N2", "D1.A"), ("L_b.N2", "D3.A"), ("L_c.N2", "D5.A"), ("E_a.N1", "GND1.N"), ("D1.C", "C1.N1"), ("C1.N1", "R1.N1"), ("R1.N1", "VM1.N1"), ("D4.A", "C1.N2"), ("C1.N2", "R1.N2"), ("R1.N2", "VM1.N2"), ("VM1.V", "DcVoltage.IN1"), ("AM_a.I", "LineCurrent.IN1")] {
                b.wire(a, c);
            }
            b
        }
        5 => {
            let Some(m) = motor else { bail!("This example needs results: run a sweep or open a results folder first.") };
            return Ok(pm_drive("This design on an inverter (FE flux maps)", Some(m)));
        }
        _ => bail!("No such example."),
    };
    Ok(b.s)
}

// ------------------------------------------------------------------ simulation

#[derive(Debug, Clone, Default)]
pub struct ScopeData {
    pub block: u32,
    pub title: String,
    pub labels: Vec<String>,
    /// [channel][sample]
    pub y: Vec<Vec<f64>>,
}

#[derive(Debug, Clone, Default)]
pub struct RunData {
    pub time: Vec<f64>,
    pub scopes: Vec<ScopeData>,
    pub done: bool,
    /// empty: finished
    pub error: String,
    pub warnings: Vec<String>,
    pub steps: usize,
    pub factorizations: usize,
    pub seconds: f64,
}

/// A simulation in progress or finished: the samples arrive in batches while it runs.
#[derive(Default)]
pub struct Run {
    pub data: Mutex<RunData>,
    pub cancel: AtomicBool,
}

struct Lu {
    n: usize,
    a: Vec<f64>,
    piv: Vec<usize>,
}

impl Lu {
    fn factor(mut a: Vec<f64>, n: usize) -> Option<Lu> {
        let mut piv = vec![0; n];
        for k in 0..n {
            let mut q = k;
            let mut best = a[k * n + k].abs();
            for r in k + 1..n {
                if a[r * n + k].abs() > best {
                    best = a[r * n + k].abs();
                    q = r;
                }
            }
            if !(best > 1e-300) {
                return None;
            }
            piv[k] = q;
            if q != k {
                for c in 0..n {
                    a.swap(k * n + c, q * n + c);
                }
            }
            let d = 1.0 / a[k * n + k];
            for r in k + 1..n {
                let f = a[r * n + k] * d;
                if f == 0.0 {
                    continue;
                }
                a[r * n + k] = f;
                for c in k + 1..n {
                    a[r * n + c] -= f * a[k * n + c];
                }
            }
        }
        Some(Lu { n, a, piv })
    }
    fn solve(&self, b: &mut [f64]) {
        let n = self.n;
        for k in 0..n {
            if self.piv[k] != k {
                b.swap(k, self.piv[k]);
            }
        }
        for k in 0..n {
            let bk = b[k];
            if bk != 0.0 {
                for r in k + 1..n {
                    b[r] -= self.a[r * n + k] * bk;
                }
            }
        }
        for k in (0..n).rev() {
            let row = &self.a[k * n..(k + 1) * n];
            let mut s = b[k];
            for c in k + 1..n {
                s -= row[c] * b[c];
            }
            b[k] = s / row[k];
        }
    }
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum K {
    Const, Step, Sine, Pulse, Triang, Saw, Time, Gain, Intg, Diff, Gs, Pi, Sum, Mul, Neg, Limit, Comp, Tph, Max, Min, Fct, Sah,
    UnitDelay, Abc2Dq, Dq2Abc, Scope, R, L, C, Gnd, E, Ec, I, D, Igbt, S, Inv3, Vm, Am, Symp, FeMotor, Dcmp,
}

fn kind(ty: &str) -> Option<K> {
    Some(match ty {
        "CONST" => K::Const, "STEP" => K::Step, "SINE" => K::Sine, "PULSE" => K::Pulse, "TRIANG" => K::Triang, "SAWTOOTH" => K::Saw,
        "TIME" => K::Time, "GAIN" => K::Gain, "INTG" => K::Intg, "DIFF" => K::Diff, "GS" => K::Gs, "PI" => K::Pi, "SUM" => K::Sum,
        "MUL" => K::Mul, "NEG" => K::Neg, "LIMIT" => K::Limit, "COMP" => K::Comp, "TPH" => K::Tph, "MAX" => K::Max, "MIN" => K::Min,
        "FCT" => K::Fct, "SAH" => K::Sah, "UNITDELAY" => K::UnitDelay, "ABC2DQ" => K::Abc2Dq, "DQ2ABC" => K::Dq2Abc, "SCOPE" => K::Scope,
        "R" => K::R, "L" => K::L, "C" => K::C, "GND" => K::Gnd, "E" => K::E, "EC" => K::Ec, "I" => K::I, "D" => K::D, "IGBT" => K::Igbt,
        "S" => K::S, "INV3" => K::Inv3, "VM" => K::Vm, "AM" => K::Am, "SYMP" => K::Symp, "FEMOTOR" => K::FeMotor, "DCMP" => K::Dcmp,
        _ => return None,
    })
}

fn state_output(k: K) -> bool {
    matches!(k, K::Const | K::Step | K::Sine | K::Pulse | K::Triang | K::Saw | K::Time | K::Intg | K::UnitDelay | K::Vm | K::Am | K::Symp | K::FeMotor | K::Dcmp)
}

#[derive(Default)]
struct Node {
    kind: Option<K>,
    name: String,
    p: Vec<f64>,
    inp: Vec<usize>,
    out: Vec<usize>,
    /// circuit node per electrical pin (usize::MAX: ground)
    node: Vec<usize>,
    x: Vec<f64>,
    m: Vec<f64>,
    branch: usize,
    extra: usize,
    state: usize,
    signs: Vec<bool>,
    fct: usize,
}

const GROUND: usize = usize::MAX;

/// Machine constants of SYMP and FEMOTOR in one place.
struct Machine {
    r: f64,
    lc: f64,
    pp: f64,
    j: f64,
    damp: f64,
}

struct Sim<'a> {
    motor: Option<&'a FluxModel>,
    nodes: Vec<Node>,
    order: Vec<usize>,
    circuit: Vec<usize>,
    sig: Vec<f64>,
    h: f64,
    t: f64,
    n_nodes: usize,
    n: usize,
    base: Vec<f64>,
    rhs: Vec<f64>,
    sol: Vec<f64>,
    mask: Vec<u8>,
    last: Vec<u8>,
    current: Option<usize>,
    cache: HashMap<Vec<u8>, usize>,
    lus: Vec<Lu>,
    factorizations: usize,
}

fn axes(theta: f64) -> ([f64; 3], [f64; 3]) {
    let mut c = [0.0; 3];
    let mut s = [0.0; 3];
    for k in 0..3 {
        c[k] = (theta - k as f64 * TWO_PI / 3.0).cos();
        s[k] = (theta - k as f64 * TWO_PI / 3.0).sin();
    }
    (c, s)
}

impl Sim<'_> {
    fn machine(&self, n: &Node) -> Machine {
        match (n.kind, self.motor) {
            (Some(K::FeMotor), Some(m)) => Machine { r: if n.p[0] > 0.0 { n.p[0] } else { m.resistance }, lc: 0.5 * (m.ld + m.lq), pp: m.pole_pairs, j: n.p[1], damp: n.p[4] },
            _ => Machine { r: n.p[0], lc: 0.5 * (n.p[1] + n.p[2]), pp: n.p[4], j: n.p[5], damp: n.p[8] },
        }
    }
    /// Flux linkages and torque at a current: (lam_d, lam_q, torque).
    fn flux(&self, n: &Node, id: f64, iq: f64) -> (f64, f64, f64) {
        match (n.kind, self.motor) {
            (Some(K::FeMotor), Some(m)) => {
                let q = m.at(id, iq);
                (q.lam_d, q.lam_q, q.torque)
            }
            _ => {
                let (ld, lq, psi, pp) = (n.p[1], n.p[2], n.p[3], n.p[4]);
                (ld * id + psi, lq * iq, 1.5 * pp * (psi * iq + (ld - lq) * id * iq))
            }
        }
    }

    fn add_g(a: &mut [f64], n: usize, n1: usize, n2: usize, g: f64) {
        if n1 != GROUND {
            a[n1 * n + n1] += g;
        }
        if n2 != GROUND {
            a[n2 * n + n2] += g;
        }
        if n1 != GROUND && n2 != GROUND {
            a[n1 * n + n2] -= g;
            a[n2 * n + n1] -= g;
        }
    }
    /// The branch current flows from n1 to n2 through the element; row: v(n1) - v(n2) - z i = ...
    fn add_branch(a: &mut [f64], n: usize, br: usize, n1: usize, n2: usize, z: f64) {
        if n1 != GROUND {
            a[n1 * n + br] += 1.0;
            a[br * n + n1] += 1.0;
        }
        if n2 != GROUND {
            a[n2 * n + br] -= 1.0;
            a[br * n + n2] -= 1.0;
        }
        a[br * n + br] -= z;
    }

    fn volt(&self, node: usize) -> f64 {
        if node == GROUND {
            0.0
        } else {
            self.sol[node]
        }
    }

    /// Voltage behind the circuit inductance for the next step, from the flux linkages.
    fn emf(&self, k: usize, lam: (f64, f64), dlam: (f64, f64), di: (f64, f64)) -> [f64; 3] {
        let n = &self.nodes[k];
        let m = self.machine(n);
        let we = m.pp * n.x[3];
        let (id, iq) = (n.x[8], n.x[9]);
        let ed = dlam.0 - m.lc * di.0 - we * (lam.1 - m.lc * iq);
        let eq = dlam.1 - m.lc * di.1 + we * (lam.0 - m.lc * id);
        let (c, s) = axes(n.x[4]);
        [ed * c[0] - eq * s[0], ed * c[1] - eq * s[1], ed * c[2] - eq * s[2]]
    }

    fn eval_signals(&mut self, step: usize) {
        let (t, h) = (self.t, self.h);
        for &k in &self.order {
            let n = &mut self.nodes[k];
            let s = &mut self.sig;
            let p = &n.p;
            let sample = |ts: f64| if ts > 0.0 { (t / ts + 1e-9).floor() } else { step as f64 };
            match n.kind.unwrap() {
                K::Const => s[n.out[0]] = p[0],
                K::Step => s[n.out[0]] = if t >= p[1] { p[0] } else { p[2] },
                K::Sine => s[n.out[0]] = if t < p[4] { p[3] } else { p[3] + p[0] * (TWO_PI * p[1] * (t - p[4]) + p[2] * PI / 180.0).sin() },
                K::Pulse => {
                    s[n.out[0]] = if t < p[4] {
                        p[3]
                    } else {
                        let x = ((t - p[4]) * p[1]).rem_euclid(1.0);
                        p[3] + if x < p[2] { p[0] } else { 0.0 }
                    }
                }
                K::Triang => {
                    let x = (t * p[1] + p[2] / 360.0 + 0.25).rem_euclid(1.0);
                    s[n.out[0]] = p[3] + p[0] * if x < 0.5 { 4.0 * x - 1.0 } else { 3.0 - 4.0 * x };
                }
                K::Saw => s[n.out[0]] = p[3] + p[0] * (t * p[1] + p[2] / 360.0).rem_euclid(1.0),
                K::Time => s[n.out[0]] = t,
                K::Gain => s[n.out[0]] = p[0] * s[n.inp[0]],
                K::Intg => s[n.out[0]] = n.x[0],
                K::Diff => {
                    let u = s[n.inp[0]];
                    s[n.out[0]] = if n.x[1] != 0.0 { p[0] * (u - n.x[0]) / h } else { 0.0 };
                    n.x[0] = u;
                    n.x[1] = 1.0;
                }
                K::Gs => {
                    let o = n.fct;
                    let mut y = n.m[o * o + o] * s[n.inp[0]];
                    for c in 0..o {
                        y += n.m[o * o + c] * n.x[c];
                    }
                    s[n.out[0]] = y;
                }
                K::Pi => {
                    let e = s[n.inp[0]];
                    let mut integ = n.x[0] + h * p[1] * e;
                    let mut y = p[0] * e + integ;
                    if p[2] > p[3] {
                        if y > p[2] {
                            if e > 0.0 {
                                integ = n.x[0];
                            }
                            y = p[2];
                        } else if y < p[3] {
                            if e < 0.0 {
                                integ = n.x[0];
                            }
                            y = p[3];
                        }
                    }
                    n.x[0] = integ;
                    s[n.out[0]] = y;
                }
                K::Sum => s[n.out[0]] = n.inp.iter().zip(&n.signs).map(|(i, neg)| if *neg { -s[*i] } else { s[*i] }).sum(),
                K::Mul => s[n.out[0]] = n.inp.iter().map(|i| s[*i]).product(),
                K::Neg => s[n.out[0]] = -s[n.inp[0]],
                K::Limit => s[n.out[0]] = s[n.inp[0]].max(p[1]).min(p[0]),
                K::Comp => s[n.out[0]] = if s[n.inp[0]] >= p[0] { p[1] } else { p[2] },
                K::Tph => {
                    let u = s[n.inp[0]];
                    if u >= p[0] {
                        n.x[0] = p[2];
                    } else if u <= p[1] {
                        n.x[0] = p[3];
                    }
                    s[n.out[0]] = n.x[0];
                }
                K::Max => s[n.out[0]] = s[n.inp[0]].max(s[n.inp[1]]),
                K::Min => s[n.out[0]] = s[n.inp[0]].min(s[n.inp[1]]),
                K::Fct => {
                    let u = s[n.inp[0]];
                    s[n.out[0]] = match n.fct {
                        0 => u.sin(),
                        1 => u.cos(),
                        2 => u.tan(),
                        3 => u.sinh(),
                        4 => u.clamp(-1.0, 1.0).acos(),
                        5 => u.exp(),
                        6 if u > 0.0 => u.ln(),
                        7 => u.abs(),
                        8 if u != 0.0 => 1.0 / u,
                        _ => 0.0,
                    };
                }
                K::Sah => {
                    let k = sample(p[0]);
                    if k != n.x[1] {
                        n.x[1] = k;
                        n.x[0] = s[n.inp[0]];
                    }
                    s[n.out[0]] = n.x[0];
                }
                K::UnitDelay => {
                    let k = sample(p[0]);
                    if k != n.x[2] {
                        n.x[2] = k;
                        n.x[0] = n.x[1];
                    }
                    s[n.out[0]] = n.x[0];
                }
                K::Abc2Dq => {
                    let (c, sn) = axes(s[n.inp[3]]);
                    let (mut d, mut q) = (0.0, 0.0);
                    for k in 0..3 {
                        d += s[n.inp[k]] * c[k];
                        q -= s[n.inp[k]] * sn[k];
                    }
                    s[n.out[0]] = d * 2.0 / 3.0;
                    s[n.out[1]] = q * 2.0 / 3.0;
                }
                K::Dq2Abc => {
                    let (c, sn) = axes(s[n.inp[2]]);
                    for k in 0..3 {
                        s[n.out[k]] = s[n.inp[0]] * c[k] - s[n.inp[1]] * sn[k];
                    }
                }
                _ => {}
            }
        }
        for n in &mut self.nodes {
            let s = &self.sig;
            match n.kind.unwrap() {
                K::Intg => {
                    let mut x = n.x[0] + h * n.p[0] * s[n.inp[0]];
                    if n.p[2] > n.p[3] {
                        x = x.max(n.p[3]).min(n.p[2]);
                    }
                    n.x[0] = x;
                }
                K::UnitDelay => {
                    let k = if n.p[0] > 0.0 { (t / n.p[0] + 1e-9).floor() } else { step as f64 };
                    if k != n.x[3] {
                        n.x[3] = k;
                        n.x[1] = s[n.inp[0]];
                    }
                }
                K::Gs if n.fct > 0 => {
                    let o = n.fct;
                    let mut tmp = n.x.clone();
                    tmp[o - 1] += h * s[n.inp[0]];
                    for r in 0..o {
                        n.x[r] = (0..o).map(|c| n.m[r * o + c] * tmp[c]).sum();
                    }
                }
                _ => {}
            }
        }
    }

    /// Conductance and source of a piecewise linear device in a state.
    fn device(n: &Node, on: bool) -> (f64, f64) {
        if n.kind == Some(K::S) {
            (1.0 / if on { n.p[0] } else { n.p[1] }, 0.0)
        } else {
            let g = 1.0 / if on { n.p[1] } else { n.p[2] };
            (g, if on { n.p[0] * g } else { 0.0 })
        }
    }

    fn factor_for(&mut self) -> Result<usize> {
        if let Some(k) = self.current {
            if self.mask == self.last {
                return Ok(k);
            }
        }
        let k = match self.cache.get(&self.mask) {
            Some(k) => *k,
            None => {
                if self.lus.len() > 4096 {
                    self.lus.clear();
                    self.cache.clear();
                }
                let n = self.n;
                let mut a = self.base.clone();
                for &ci in &self.circuit {
                    let nd = &self.nodes[ci];
                    match nd.kind.unwrap() {
                        K::D | K::Igbt | K::S => Self::add_g(&mut a, n, nd.node[0], nd.node[1], Self::device(nd, self.mask[nd.state] == 1).0),
                        K::Inv3 => {
                            for k in 0..3 {
                                let r = |on: bool| 1.0 / if on { nd.p[0] } else { nd.p[1] };
                                Self::add_g(&mut a, n, nd.node[0], nd.node[2 + k], r(self.mask[nd.state + 2 * k] == 1));
                                Self::add_g(&mut a, n, nd.node[2 + k], nd.node[1], r(self.mask[nd.state + 2 * k + 1] == 1));
                            }
                        }
                        _ => {}
                    }
                }
                let Some(lu) = Lu::factor(a, n) else { bail!("The circuit cannot be solved (a loop of voltage sources, or a cut set of current sources).") };
                self.factorizations += 1;
                self.lus.push(lu);
                self.cache.insert(self.mask.clone(), self.lus.len() - 1);
                self.lus.len() - 1
            }
        };
        self.last.clone_from(&self.mask);
        self.current = Some(k);
        Ok(k)
    }

    fn solve_circuit(&mut self) -> Result<()> {
        if self.n == 0 {
            return Ok(());
        }
        let (h, tn) = (self.h, self.t + self.h);
        for &ci in &self.circuit {
            let n = &self.nodes[ci];
            match n.kind.unwrap() {
                K::S => self.mask[n.state] = (self.sig[n.inp[0]] > 0.0) as u8,
                K::Inv3 => {
                    for k in 0..3 {
                        let up = self.sig[n.inp[k]] > 0.0;
                        self.mask[n.state + 2 * k] = up as u8;
                        self.mask[n.state + 2 * k + 1] = !up as u8;
                    }
                }
                K::Igbt if !(self.sig[n.inp[0]] > 0.0) => self.mask[n.state] = 0,
                _ => {}
            }
        }
        for iter in 0..60 {
            self.rhs.iter_mut().for_each(|v| *v = 0.0);
            for &ci in &self.circuit {
                let n = &self.nodes[ci];
                let inject = |rhs: &mut [f64], j: f64| {
                    if n.node[0] != GROUND {
                        rhs[n.node[0]] += j;
                    }
                    if n.node[1] != GROUND {
                        rhs[n.node[1]] -= j;
                    }
                };
                match n.kind.unwrap() {
                    K::C => inject(&mut self.rhs, n.p[0] / h * n.x[0]),
                    K::L => self.rhs[n.branch] = -n.p[0] / h * n.x[0],
                    K::E => self.rhs[n.branch] = if n.fct == 1 { n.p[2] * (TWO_PI * n.p[3] * tn + n.p[4] * PI / 180.0).sin() } else { n.p[1] },
                    K::Ec => self.rhs[n.branch] = n.p[0] * self.sig[n.inp[0]],
                    K::I => inject(&mut self.rhs, -n.p[0]),
                    K::D | K::Igbt if self.mask[n.state] == 1 => inject(&mut self.rhs, Self::device(n, true).1),
                    K::Dcmp => self.rhs[n.branch] = -n.p[1] / h * n.x[0] + n.p[2] * n.x[1],
                    K::Symp | K::FeMotor => {
                        let lc = self.machine(n).lc;
                        for k in 0..3 {
                            self.rhs[n.branch + k] = -lc / h * n.x[k] + n.x[5 + k];
                        }
                    }
                    _ => {}
                }
            }
            let k = self.factor_for()?;
            self.sol.clone_from(&self.rhs);
            self.lus[k].solve(&mut self.sol);
            // devices whose state does not fit the solution change state: all of them at first,
            // and when that keeps going back and forth, only the one that is furthest off
            let mut changed = false;
            let mut worst: Option<(usize, f64)> = None;
            for &ci in &self.circuit {
                let n = &self.nodes[ci];
                if !matches!(n.kind, Some(K::D | K::Igbt)) {
                    continue;
                }
                let v = self.volt(n.node[0]) - self.volt(n.node[1]);
                let on = v > n.p[0] && !(n.kind == Some(K::Igbt) && !(self.sig[n.inp[0]] > 0.0));
                if on == (self.mask[n.state] == 1) {
                    continue;
                }
                changed = true;
                if iter < 4 {
                    self.mask[n.state] = on as u8;
                } else {
                    let by = if on { v - n.p[0] } else { (n.p[0] - v) / n.p[1] * n.p[2] };
                    if worst.is_none_or(|w| by > w.1) {
                        worst = Some((n.state, by));
                    }
                }
            }
            if let Some((st, _)) = worst {
                self.mask[st] ^= 1;
            }
            if !changed {
                break;
            }
        }
        for idx in 0..self.circuit.len() {
            let ci = self.circuit[idx];
            let kind = self.nodes[ci].kind.unwrap();
            match kind {
                K::C => self.nodes[ci].x[0] = self.volt(self.nodes[ci].node[0]) - self.volt(self.nodes[ci].node[1]),
                K::L => self.nodes[ci].x[0] = self.sol[self.nodes[ci].branch],
                K::Vm => self.sig[self.nodes[ci].out[0]] = self.volt(self.nodes[ci].node[0]) - self.volt(self.nodes[ci].node[1]),
                K::Am => self.sig[self.nodes[ci].out[0]] = self.sol[self.nodes[ci].branch],
                K::Dcmp => {
                    let n = &mut self.nodes[ci];
                    let i = self.sol[n.branch];
                    n.x[0] = i;
                    let te = n.p[2] * i;
                    if n.p[3] > 0.0 {
                        n.x[1] += h * (te - self.sig[n.inp[0]] - n.p[5] * n.x[1]) / n.p[3];
                    }
                    self.sig[n.out[0]] = n.x[1] * 60.0 / TWO_PI;
                    self.sig[n.out[1]] = te;
                }
                K::Symp | K::FeMotor => {
                    let m = self.machine(&self.nodes[ci]);
                    let (id, iq, old) = {
                        let n = &mut self.nodes[ci];
                        for k in 0..3 {
                            n.x[k] = self.sol[n.branch + k];
                        }
                        let (c, sn) = axes(n.x[4]);
                        let (mut id, mut iq) = (0.0, 0.0);
                        for k in 0..3 {
                            id += n.x[k] * c[k];
                            iq -= n.x[k] * sn[k];
                        }
                        (id * 2.0 / 3.0, iq * 2.0 / 3.0, (n.x[8], n.x[9], n.x[12], n.x[13]))
                    };
                    let (ld, lq, te) = self.flux(&self.nodes[ci], id, iq);
                    let load = self.sig[self.nodes[ci].inp[0]];
                    {
                        let n = &mut self.nodes[ci];
                        n.x[8] = id;
                        n.x[9] = iq;
                        n.x[10] = te;
                        n.x[12] = ld;
                        n.x[13] = lq;
                        if m.j > 0.0 {
                            n.x[3] += h * (te - load - m.damp * n.x[3]) / m.j;
                        }
                        n.x[11] += h * n.x[3];
                        n.x[4] = (n.x[4] + h * m.pp * n.x[3]).rem_euclid(TWO_PI);
                    }
                    let e = self.emf(ci, (ld, lq), ((ld - old.2) / h, (lq - old.3) / h), ((id - old.0) / h, (iq - old.1) / h));
                    let n = &mut self.nodes[ci];
                    n.x[5..8].copy_from_slice(&e);
                    self.sig[n.out[0]] = n.x[3] * 60.0 / TWO_PI;
                    self.sig[n.out[1]] = te;
                    self.sig[n.out[2]] = n.x[11];
                    self.sig[n.out[3]] = n.x[4];
                }
                _ => {}
            }
        }
        Ok(())
    }
}

/// Controllable canonical form of NUM/DEN advanced by backward Euler: returns (order, matrices).
fn prepare_gs(name: &str, num: &str, den: &str, h: f64) -> Result<(usize, Vec<f64>)> {
    let read = |s: &str| -> Result<Vec<f64>> { s.split_whitespace().map(evaluate).collect() };
    let (mut num, mut den) = (read(num)?, read(den)?);
    while den.len() > 1 && den[0] == 0.0 {
        den.remove(0);
    }
    while num.len() > 1 && num[0] == 0.0 {
        num.remove(0);
    }
    if den.is_empty() || den[0] == 0.0 {
        bail!("{name}: the denominator is empty.");
    }
    if num.is_empty() {
        num.push(0.0);
    }
    if num.len() > den.len() {
        bail!("{name}: the numerator has a higher order than the denominator.");
    }
    let o = den.len() - 1;
    if o > 8 {
        bail!("{name}: order above 8.");
    }
    let mut padded = vec![0.0; den.len() - num.len()];
    padded.extend(num);
    let d0 = den[0];
    let num: Vec<f64> = padded.iter().map(|v| v / d0).collect();
    let den: Vec<f64> = den.iter().map(|v| v / d0).collect();
    let d = num[0];
    let mut m = vec![0.0; o * o + o + 1];
    if o > 0 {
        let mut a = vec![0.0; o * o];
        for r in 0..o {
            a[r * o + r] = 1.0;
            if r + 1 < o {
                a[r * o + r + 1] -= h;
            }
        }
        for c in 0..o {
            a[(o - 1) * o + c] += h * den[o - c];
        }
        let Some(lu) = Lu::factor(a, o) else { bail!("{name}: singular transfer function.") };
        for c in 0..o {
            let mut e = vec![0.0; o];
            e[c] = 1.0;
            lu.solve(&mut e);
            for r in 0..o {
                m[r * o + c] = e[r];
            }
        }
    }
    for c in 0..o {
        m[o * o + c] = num[o - c] - den[o - c] * d;
    }
    m[o * o + o] = d;
    Ok((o, m))
}

fn run_sheet(sheet: &Sheet, motor: Option<&FluxModel>, run: &Run) -> Result<()> {
    let t0 = std::time::Instant::now();
    if sheet.blocks.is_empty() {
        bail!("The sheet is empty.");
    }
    if !(sheet.step > 0.0) || !(sheet.stop > 0.0) {
        bail!("Stop time and time step must be positive.");
    }
    let h = sheet.step;
    let steps = (sheet.stop / h - 1e-9).ceil() as usize;
    if steps > 200_000_000 {
        bail!("More than 200 million steps: raise the time step.");
    }
    let mut warnings = Vec::new();

    // pins -> nets
    let mut pin_index: HashMap<(u32, usize), usize> = HashMap::new();
    let mut all_pins: Vec<Vec<PinDef>> = Vec::new();
    let mut count = 0;
    for b in &sheet.blocks {
        let pins = pins_of(b);
        for k in 0..pins.len() {
            pin_index.insert((b.id, k), count);
            count += 1;
        }
        all_pins.push(pins);
    }
    let mut parent: Vec<usize> = (0..count).collect();
    fn root(parent: &mut [usize], mut k: usize) -> usize {
        while parent[k] != k {
            parent[k] = parent[parent[k]];
            k = parent[k];
        }
        k
    }
    for w in &sheet.wires {
        if let (Some(a), Some(b)) = (pin_index.get(&w.from), pin_index.get(&w.to)) {
            let (ra, rb) = (root(&mut parent, *a), root(&mut parent, *b));
            parent[ra] = rb;
        }
    }

    let mut sig = vec![0.0];
    let mut signal_of: HashMap<usize, usize> = HashMap::new();
    let mut node_of: HashMap<usize, usize> = HashMap::new();
    let mut nodes: Vec<Node> = Vec::new();
    let mut any_ground = false;
    for (b, pins) in sheet.blocks.iter().zip(&all_pins) {
        let (Some(k), Some(d)) = (kind(&b.ty), find_def(&b.ty)) else { bail!("Unknown block type {}.", b.ty) };
        let mut n = Node { kind: Some(k), name: b.name.clone(), ..Default::default() };
        for (q, v) in d.params.iter().zip(&b.values) {
            let text = !q.choices.is_empty() || matches!(q.name, "SIGNS" | "TITLE" | "NUM" | "DEN");
            n.p.push(if text {
                0.0
            } else {
                match evaluate(v) {
                    Ok(v) => v,
                    Err(e) => bail!("{}.{}: {e}", b.name, q.name),
                }
            });
        }
        for (pk, q) in pins.iter().enumerate() {
            let r = root(&mut parent, pin_index[&(b.id, pk)]);
            if q.kind == PinKind::Out {
                sig.push(0.0);
                n.out.push(sig.len() - 1);
                signal_of.insert(r, sig.len() - 1);
            } else if q.kind == PinKind::Elec && k == K::Gnd {
                node_of.insert(r, GROUND);
                any_ground = true;
            }
        }
        nodes.push(n);
    }
    let mut n_nodes = 0;
    let mut any_circuit = false;
    for ((b, pins), n) in sheet.blocks.iter().zip(&all_pins).zip(&mut nodes) {
        for (pk, q) in pins.iter().enumerate() {
            let r = root(&mut parent, pin_index[&(b.id, pk)]);
            match q.kind {
                PinKind::In => n.inp.push(signal_of.get(&r).copied().unwrap_or(0)),
                PinKind::Elec => {
                    let v = *node_of.entry(r).or_insert_with(|| {
                        n_nodes += 1;
                        n_nodes - 1
                    });
                    n.node.push(v);
                    any_circuit |= n.kind != Some(K::Gnd);
                }
                PinKind::Out => {}
            }
        }
    }
    if any_circuit && !any_ground {
        warnings.push("The circuit has no ground (GND): the first circuit node was taken as 0 V.".to_string());
        for n in &mut nodes {
            for v in &mut n.node {
                *v = if *v == 0 { GROUND } else { *v - 1 };
            }
        }
        n_nodes -= 1;
    }

    // unknowns, switch states
    let mut unknown = n_nodes;
    let mut n_states = 0;
    let mut circuit = Vec::new();
    for (k, n) in nodes.iter_mut().enumerate() {
        match n.kind.unwrap() {
            K::L | K::E | K::Ec | K::Am | K::Dcmp => {
                n.branch = unknown;
                unknown += 1;
            }
            K::Symp | K::FeMotor => {
                n.branch = unknown;
                unknown += 3;
            }
            K::D | K::Igbt | K::S => {
                n.state = n_states;
                n_states += 1;
            }
            K::Inv3 => {
                n.state = n_states;
                n_states += 6;
            }
            _ => {}
        }
        if matches!(n.kind.unwrap(), K::R | K::L | K::C | K::E | K::Ec | K::I | K::D | K::Igbt | K::S | K::Inv3 | K::Vm | K::Am | K::Symp | K::FeMotor | K::Dcmp) {
            circuit.push(k);
        }
    }
    for n in &mut nodes {
        if matches!(n.kind, Some(K::Symp | K::FeMotor)) {
            n.extra = unknown;
            unknown += 1;
        }
    }

    // states and checks
    for (b, n) in sheet.blocks.iter().zip(&mut nodes) {
        let positive = |v: f64, what: &str| -> Result<()> {
            if v > 0.0 {
                Ok(())
            } else {
                bail!("{}: {what} must be positive.", b.name)
            }
        };
        match n.kind.unwrap() {
            K::Intg => n.x = vec![n.p[1]],
            K::Pi => n.x = vec![0.0],
            K::Diff => n.x = vec![0.0, 0.0],
            K::Tph => n.x = vec![n.p[4]],
            K::Sah => n.x = vec![n.p[1], -1.0],
            K::UnitDelay => n.x = vec![n.p[1], n.p[1], -1.0, -1.0],
            K::Sum => n.signs = signs_of(b).chars().map(|c| c == '-').collect(),
            K::Fct => n.fct = find_def("FCT").unwrap().params[0].choices.iter().position(|c| *c == sheet.get(b, "FCT")).unwrap_or(0),
            K::Gs => {
                let (o, m) = prepare_gs(&b.name, &sheet.get(b, "NUM"), &sheet.get(b, "DEN"), h)?;
                n.fct = o;
                n.m = m;
                n.x = vec![0.0; o];
            }
            K::E => n.fct = (sheet.get(b, "Type") == "Sine") as usize,
            K::L | K::C => n.x = vec![n.p[1]],
            K::R => positive(n.p[0], "R")?,
            K::D | K::Igbt => {
                positive(n.p[1], "RB")?;
                positive(n.p[2], "RR")?;
            }
            K::S | K::Inv3 => {
                positive(n.p[0], "RON")?;
                positive(n.p[1], "ROFF")?;
            }
            K::Symp => {
                positive(n.p[1], "L1D")?;
                positive(n.p[2], "L1Q")?;
                // ia, ib, ic, omega, theta_e, e_a, e_b, e_c, id, iq, torque, angle, lam_d, lam_q
                n.x = vec![0.0; 14];
                n.x[3] = n.p[6] * TWO_PI / 60.0;
                n.x[4] = n.p[7] * PI / 180.0;
            }
            K::FeMotor => {
                if motor.is_none() {
                    bail!("{}: this block is the machine of the open results. Run a sweep or open a results folder first, or use SYMP.", b.name);
                }
                n.x = vec![0.0; 14];
                n.x[3] = n.p[2] * TWO_PI / 60.0;
                n.x[4] = n.p[3] * PI / 180.0;
            }
            K::Dcmp => {
                positive(n.p[1], "LA")?;
                n.x = vec![0.0, n.p[4] * TWO_PI / 60.0, 0.0];
            }
            _ => {}
        }
    }

    // signal order: state outputs first, then depth first along the inputs
    let mut producer: HashMap<usize, usize> = HashMap::new();
    for (k, n) in nodes.iter().enumerate() {
        for s in &n.out {
            producer.insert(*s, k);
        }
    }
    let mut mark = vec![0u8; nodes.len()];
    let mut order = Vec::new();
    for (k, n) in nodes.iter().enumerate() {
        if state_output(n.kind.unwrap()) {
            order.push(k);
            mark[k] = 2;
        }
    }
    let mut loop_at: Option<String> = None;
    for start in 0..nodes.len() {
        if mark[start] != 0 {
            continue;
        }
        let mut stack = vec![(start, 0usize)];
        mark[start] = 1;
        while let Some((v, k)) = stack.last_mut() {
            if *k < nodes[*v].inp.len() {
                let s = nodes[*v].inp[*k];
                *k += 1;
                if let Some(u) = producer.get(&s) {
                    if mark[*u] == 1 {
                        loop_at = Some(nodes[*u].name.clone());
                    } else if mark[*u] == 0 {
                        mark[*u] = 1;
                        stack.push((*u, 0));
                    }
                }
            } else {
                mark[*v] = 2;
                order.push(*v);
                stack.pop();
            }
        }
    }
    if let Some(name) = loop_at {
        warnings.push(format!("Algebraic loop through {name}: one block in it uses the value of the previous step. Put an integrator or a unit delay in the loop."));
    }

    let mut sim = Sim {
        motor,
        nodes,
        order,
        circuit,
        sig,
        h,
        t: 0.0,
        n_nodes,
        n: unknown,
        base: vec![0.0; unknown * unknown],
        rhs: vec![0.0; unknown],
        sol: vec![0.0; unknown],
        mask: vec![0; n_states],
        last: vec![],
        current: None,
        cache: HashMap::new(),
        lus: Vec::new(),
        factorizations: 0,
    };
    // the part of the matrix that never changes
    let n = sim.n;
    for k in 0..sim.n_nodes {
        sim.base[k * n + k] += 1e-9;
    }
    for &ci in &sim.circuit.clone() {
        let nd = &sim.nodes[ci];
        match nd.kind.unwrap() {
            K::R => Sim::add_g(&mut sim.base, n, nd.node[0], nd.node[1], 1.0 / nd.p[0]),
            K::C => Sim::add_g(&mut sim.base, n, nd.node[0], nd.node[1], nd.p[0] / h),
            K::L => Sim::add_branch(&mut sim.base, n, nd.branch, nd.node[0], nd.node[1], nd.p[0] / h),
            K::E | K::Ec | K::Am => Sim::add_branch(&mut sim.base, n, nd.branch, nd.node[0], nd.node[1], 0.0),
            K::Dcmp => Sim::add_branch(&mut sim.base, n, nd.branch, nd.node[0], nd.node[1], nd.p[0] + nd.p[1] / h),
            K::Symp | K::FeMotor => {
                let m = sim.machine(nd);
                for k in 0..3 {
                    Sim::add_branch(&mut sim.base, n, nd.branch + k, nd.node[k], nd.extra, m.r + m.lc / h);
                }
                sim.base[nd.extra * n + nd.extra] += 1e-9;
            }
            _ => {}
        }
    }
    // machines: flux and back-EMF at the start, outputs before the first step
    for k in 0..sim.nodes.len() {
        match sim.nodes[k].kind.unwrap() {
            K::Symp | K::FeMotor => {
                let lam = sim.flux(&sim.nodes[k], 0.0, 0.0);
                sim.nodes[k].x[12] = lam.0;
                sim.nodes[k].x[13] = lam.1;
                let e = sim.emf(k, (lam.0, lam.1), (0.0, 0.0), (0.0, 0.0));
                let nd = &mut sim.nodes[k];
                nd.x[5..8].copy_from_slice(&e);
                sim.sig[nd.out[0]] = nd.x[3] * 60.0 / TWO_PI;
                sim.sig[nd.out[3]] = nd.x[4];
            }
            K::Dcmp => sim.sig[sim.nodes[k].out[0]] = sim.nodes[k].x[1] * 60.0 / TWO_PI,
            _ => {}
        }
    }

    // scopes
    let stride = ((steps + 400_000) / 400_000).max(1);
    let mut scope_signals = Vec::new();
    {
        let mut data = run.data.lock().unwrap();
        *data = RunData { steps, warnings, ..Default::default() };
        for (b, nd) in sheet.blocks.iter().zip(&sim.nodes) {
            if nd.kind != Some(K::Scope) {
                continue;
            }
            let mut d = ScopeData { block: b.id, title: sheet.get(b, "TITLE"), ..Default::default() };
            for s in nd.inp.iter().filter(|s| **s != 0) {
                let src = producer[s];
                let (sb, sn) = (&sheet.blocks[src], &sim.nodes[src]);
                let outs: Vec<&PinDef> = all_pins[src].iter().filter(|q| q.kind == PinKind::Out).collect();
                let which = sn.out.iter().position(|o| o == s).unwrap_or(0);
                d.labels.push(if outs.len() == 1 && outs[0].name == "VAL" { sb.name.clone() } else { format!("{}.{}", sb.name, outs[which].name) });
                d.y.push(Vec::new());
                scope_signals.push(*s);
            }
            data.scopes.push(d);
        }
    }

    let mut pend_t: Vec<f64> = Vec::new();
    let mut pend_y: Vec<Vec<f64>> = vec![Vec::new(); scope_signals.len()];
    let flush = |pend_t: &mut Vec<f64>, pend_y: &mut Vec<Vec<f64>>| {
        let mut data = run.data.lock().unwrap();
        data.time.append(pend_t);
        let mut k = 0;
        for sc in &mut data.scopes {
            for ch in &mut sc.y {
                ch.append(&mut pend_y[k]);
                k += 1;
            }
        }
    };
    let mut last_flush = std::time::Instant::now();
    for step in 0..=steps {
        sim.t = step as f64 * h;
        sim.eval_signals(step);
        if step % stride == 0 {
            pend_t.push(sim.t);
            for (k, s) in scope_signals.iter().enumerate() {
                pend_y[k].push(sim.sig[*s]);
            }
        }
        if step == steps {
            break;
        }
        sim.solve_circuit()?;
        if step & 1023 == 0 {
            if run.cancel.load(Ordering::Relaxed) {
                flush(&mut pend_t, &mut pend_y);
                bail!("Stopped.");
            }
            if last_flush.elapsed().as_millis() > 30 {
                flush(&mut pend_t, &mut pend_y);
                last_flush = std::time::Instant::now();
            }
        }
    }
    flush(&mut pend_t, &mut pend_y);
    let mut data = run.data.lock().unwrap();
    data.factorizations = sim.factorizations;
    data.seconds = t0.elapsed().as_secs_f64();
    Ok(())
}

/// Runs the sheet from 0 to its stop time; `motor`: the model behind FEMOTOR blocks. Errors come
/// back in the run's data.
pub fn simulate(sheet: &Sheet, motor: Option<&FluxModel>, run: &Run) {
    let result = run_sheet(sheet, motor, run);
    let mut data = run.data.lock().unwrap();
    if let Err(e) = result {
        data.error = e.to_string();
    }
    data.done = true;
}

#[cfg(test)]
mod tests {
    use super::*;

    fn run(s: &Sheet) -> RunData {
        let r = Run::default();
        simulate(s, None, &r);
        let d = r.data.into_inner().unwrap();
        assert!(d.error.is_empty(), "{}: {}", s.title, d.error);
        d
    }
    fn at(d: &RunData, s: &Sheet, scope: &str, ch: usize, t: f64) -> f64 {
        let id = s.by_name(scope).unwrap().id;
        let sc = d.scopes.iter().find(|x| x.block == id).unwrap();
        let k = d.time.iter().enumerate().min_by(|a, b| (a.1 - t).abs().total_cmp(&(b.1 - t).abs())).unwrap().0;
        sc.y[ch][k]
    }
    fn fundamental(d: &RunData, s: &Sheet, scope: &str, ch: usize, f: f64) -> f64 {
        let id = s.by_name(scope).unwrap().id;
        let y = &d.scopes.iter().find(|x| x.block == id).unwrap().y[ch];
        let t = &d.time;
        let end = t[t.len() - 1];
        let t0 = end - (end * f - 1.0).floor() / f;
        let (mut a, mut b, mut span) = (0.0, 0.0, 0.0);
        for k in 1..t.len() {
            if t[k - 1] < t0 {
                continue;
            }
            let (dt, tm, ym) = (t[k] - t[k - 1], 0.5 * (t[k] + t[k - 1]), 0.5 * (y[k] + y[k - 1]));
            a += ym * (TWO_PI * f * tm).cos() * dt;
            b += ym * (TWO_PI * f * tm).sin() * dt;
            span += dt;
        }
        2.0 * a.hypot(b) / span
    }

    #[test]
    fn rc_step_and_text_form() {
        let s = example(0, None).unwrap();
        let d = run(&s);
        assert!((at(&d, &s, "Scope1", 0, 1e-3) - 10.0 * (1.0 - (-1.0f64).exp())).abs() < 0.03);
        let s3 = example(3, None).unwrap();
        let back = Sheet::from_text(&s3.to_text()).unwrap();
        assert_eq!(back, s3);
        assert!(evaluate("2*pi*50").unwrap() - 314.159 < 1e-3 && evaluate("10m").unwrap() == 0.01 && evaluate("1e-5").unwrap() == 1e-5);
        assert!(evaluate("10 parsecs").is_err());
    }

    #[test]
    fn dc_machine_settles_on_the_reference() {
        let s = example(1, None).unwrap();
        let d = run(&s);
        assert!((at(&d, &s, "Speed", 0, 2.0) - 1000.0).abs() < 10.0);
        assert!((at(&d, &s, "Current", 0, 2.0) - 20.0).abs() < 0.5);
    }

    #[test]
    fn inverter_fundamentals() {
        let s = example(2, None).unwrap();
        let d = run(&s);
        let z = (100.0 + (TWO_PI * 50.0 * 0.01f64).powi(2)).sqrt();
        assert!((fundamental(&d, &s, "Currents", 0, 50.0) - 0.8 * 150.0 / z).abs() < 0.25);
        assert!((fundamental(&d, &s, "LineVoltage", 0, 50.0) - 0.866 * 0.8 * 300.0).abs() < 4.0);
    }

    #[test]
    fn pm_machine_reaches_speed_and_rectifier_mean() {
        let s = example(3, None).unwrap();
        let d = run(&s);
        assert!((at(&d, &s, "Speed", 0, 0.5) - 1500.0).abs() < 15.0);
        let s = example(4, None).unwrap();
        let d = run(&s);
        let id = s.by_name("DcVoltage").unwrap().id;
        let y = &d.scopes.iter().find(|x| x.block == id).unwrap().y[0];
        let tail: Vec<f64> = d.time.iter().zip(y).filter(|(t, _)| **t > 0.06).map(|(_, v)| *v).collect();
        let mean = tail.iter().sum::<f64>() / tail.len() as f64;
        assert!((mean - 1.35 * 326.0 * 3f64.sqrt() / 2f64.sqrt()).abs() < 20.0, "{mean}");
    }
}
