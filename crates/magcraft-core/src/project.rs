//! Project data: machine, mesh, sweep and drive settings; saved as JSON (*.magcraft.json).
use std::path::Path;
use std::sync::OnceLock;

use serde_json::{json, Map, Value};

use crate::materials::{Material, MaterialKind};
use crate::util::{read_text, write_text};
use crate::{Error, Result};

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum RotorType {
    VShapeIPM,
    SurfacePM,
}

impl RotorType {
    pub fn label(self) -> &'static str {
        match self {
            RotorType::SurfacePM => "Surface PM",
            RotorType::VShapeIPM => "V-shape IPM",
        }
    }
    fn key(self) -> &'static str {
        match self {
            RotorType::SurfacePM => "surface_pm",
            RotorType::VShapeIPM => "v_ipm",
        }
    }
    fn from_key(s: &str) -> Self {
        if s == "surface_pm" {
            RotorType::SurfacePM
        } else {
            RotorType::VShapeIPM
        }
    }
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Priority {
    Low,
    Normal,
    High,
}

impl Priority {
    pub fn key(self) -> &'static str {
        match self {
            Priority::Low => "low",
            Priority::Normal => "normal",
            Priority::High => "high",
        }
    }
    pub fn from_key(s: &str) -> Self {
        match s {
            "low" => Priority::Low,
            "high" => Priority::High,
            _ => Priority::Normal,
        }
    }
}

#[derive(Debug, Clone, PartialEq)]
pub struct Stator {
    pub outer_diameter: f64, // mm
    pub inner_diameter: f64, // bore
    pub slots: i32,
    pub tooth_width: f64,   // parallel teeth
    pub slot_depth: f64,    // bore to slot bottom
    pub opening_width: f64, //
    pub opening_depth: f64, // tooth tip
    pub wedge_depth: f64,
    pub material: String,
}

impl Default for Stator {
    fn default() -> Self {
        Self {
            outer_diameter: 180.0,
            inner_diameter: 110.0,
            slots: 48,
            tooth_width: 3.6,
            slot_depth: 18.0,
            opening_width: 2.5,
            opening_depth: 0.8,
            wedge_depth: 1.0,
            material: "Steel_NO35".into(),
        }
    }
}

#[derive(Debug, Clone, PartialEq)]
pub struct Rotor {
    pub kind: RotorType,
    pub outer_diameter: f64,
    pub shaft_diameter: f64,
    pub poles: i32,
    pub magnet_thickness: f64,
    // V-shape IPM
    pub magnet_width: f64,
    pub v_angle: f64,   // deg between the two magnets of a pole
    pub v_depth: f64,   // rotor surface to the inner magnet corner
    pub rib_width: f64, // centre rib
    pub bridge: f64,    // iron between pocket and rotor surface
    pub end_air: f64,   // air at the inner pocket end
    // surface PM
    pub pole_arc: f64, // magnet arc / pole pitch
    pub material: String,
    pub magnet_material: String,
}

impl Default for Rotor {
    fn default() -> Self {
        Self {
            kind: RotorType::VShapeIPM,
            outer_diameter: 108.6,
            shaft_diameter: 40.0,
            poles: 8,
            magnet_thickness: 3.8,
            magnet_width: 13.0,
            v_angle: 115.0,
            v_depth: 11.0,
            rib_width: 1.6,
            bridge: 1.0,
            end_air: 0.6,
            pole_arc: 0.80,
            material: "Steel_NO35".into(),
            magnet_material: "NdFeB_42".into(),
        }
    }
}

#[derive(Debug, Clone, PartialEq)]
pub struct Winding {
    pub coil_pitch: i32,
    pub turns_per_coil: i32,
    pub parallel_paths: i32,
    pub fill_factor: f64,
    /// end-turn length per side = factor x coil span arc
    pub end_winding: f64,
}

impl Default for Winding {
    fn default() -> Self {
        Self { coil_pitch: 5, turns_per_coil: 6, parallel_paths: 1, fill_factor: 0.45, end_winding: 1.3 }
    }
}

#[derive(Debug, Clone, PartialEq)]
pub struct Machine {
    pub name: String,
    pub stack_length: f64, // mm
    pub magnet_temperature: f64,
    pub stator: Stator,
    pub rotor: Rotor,
    pub winding: Winding,
}

impl Default for Machine {
    fn default() -> Self {
        Self {
            name: "New motor".into(),
            stack_length: 60.0,
            magnet_temperature: 20.0,
            stator: Stator::default(),
            rotor: Rotor::default(),
            winding: Winding::default(),
        }
    }
}

impl Machine {
    pub fn pole_pairs(&self) -> i32 {
        (self.rotor.poles / 2).max(1)
    }
}

#[derive(Debug, Clone, PartialEq)]
pub struct MeshSettings {
    pub gap_step: f64,    // deg elec, node step on the sliding circle
    pub stator_size: f64, // mm
    pub rotor_size: f64,
    pub growth: f64, // element size growth away from the air gap
}

impl Default for MeshSettings {
    fn default() -> Self {
        Self { gap_step: 1.0, stator_size: 2.2, rotor_size: 1.3, growth: 0.25 }
    }
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum CurrentMode {
    DQ,
    Polar,
}

#[derive(Debug, Clone, PartialEq)]
pub struct SweepSettings {
    pub mode: CurrentMode,
    pub id_min: f64,
    pub id_max: f64,
    pub id_steps: i32,
    pub iq_min: f64,
    pub iq_max: f64,
    pub iq_steps: i32,
    pub i_min: f64, // polar: peak current
    pub i_max: f64,
    pub i_steps: i32,
    pub gamma_min: f64, // polar: current angle from +q towards -d, deg
    pub gamma_max: f64,
    pub gamma_steps: i32,
    pub angle_start: f64, // rotor position, deg elec
    pub angle_stop: f64,
    pub angle_step: f64,
    /// "" = none, else a parameter key e.g. "rotor.magnet_width"
    pub design_variable: String,
    pub design_values: Vec<f64>,
    pub threads: i32, // 0 = logical cores - 2
    pub priority: Priority,
    /// also solve one full electrical period per point for iron loss
    pub iron_loss: bool,
}

impl Default for SweepSettings {
    fn default() -> Self {
        Self {
            mode: CurrentMode::DQ,
            id_min: -160.0,
            id_max: 0.0,
            id_steps: 9,
            iq_min: 0.0,
            iq_max: 160.0,
            iq_steps: 9,
            i_min: 20.0,
            i_max: 160.0,
            i_steps: 8,
            gamma_min: 0.0,
            gamma_max: 80.0,
            gamma_steps: 9,
            angle_start: 0.0,
            angle_stop: 60.0,
            angle_step: 2.0,
            design_variable: String::new(),
            design_values: Vec::new(),
            threads: 0,
            priority: Priority::Low,
            iron_loss: true,
        }
    }
}

#[derive(Debug, Clone, PartialEq)]
pub struct DriveSettings {
    pub dc_voltage: f64,
    pub current_limit: f64,    // A peak
    pub max_speed: f64,        // rpm
    pub phase_resistance: f64, // ohm, 0 = estimate
}

impl Default for DriveSettings {
    fn default() -> Self {
        Self { dc_voltage: 400.0, current_limit: 150.0, max_speed: 12000.0, phase_resistance: 0.0 }
    }
}

#[derive(Debug, Clone, PartialEq, Default)]
pub struct Project {
    pub machine: Option<Machine>,
    pub mesh: MeshSettings,
    pub sweep: SweepSettings,
    pub drive: DriveSettings,
    /// drive simulation in time (Results > Drive simulation)
    pub sim: crate::drive_sim::SimSettings,
    pub custom_materials: Vec<Material>,
    pub notes: String,
}

// ---------------------------------------------------------------- parameter table

pub enum ParamMut<'a> {
    F(&'a mut f64),
    I(&'a mut i32),
}

/// One table drives the JSON file, the property editor and the design-variable sweep.
pub struct Param {
    pub key: &'static str,   // "stator.outer_diameter"
    pub group: &'static str, // "Stator"
    pub label: &'static str,
    pub unit: &'static str,
    pub lo: f64,
    pub hi: f64,
    pub step: f64,
    pub decimals: usize,
    pub integer: bool,
    pub tip: &'static str,
    /// part of the machine (sweepable as design variable)
    pub machine: bool,
    read: fn(&Project) -> Option<f64>,
    write: fn(&mut Project) -> Option<ParamMut<'_>>,
    visible: fn(&Project) -> bool,
}

impl Param {
    pub fn get(&self, p: &Project) -> f64 {
        (self.read)(p).unwrap_or(0.0)
    }
    pub fn available(&self, p: &Project) -> bool {
        (self.read)(p).is_some()
    }
    pub fn set(&self, p: &mut Project, v: f64) {
        let v = v.clamp(self.lo, self.hi);
        match (self.write)(p) {
            Some(ParamMut::F(r)) => *r = v,
            Some(ParamMut::I(r)) => *r = v.round() as i32,
            None => {}
        }
    }
    pub fn shown(&self, p: &Project) -> bool {
        (self.visible)(p)
    }
    pub fn format(&self, v: f64) -> String {
        if self.integer {
            format!("{}", v.round() as i64)
        } else {
            format!("{:.*}", self.decimals, v)
        }
    }
}

fn always(_: &Project) -> bool {
    true
}
fn is_ipm(p: &Project) -> bool {
    p.machine.as_ref().is_some_and(|m| m.rotor.kind == RotorType::VShapeIPM)
}
fn is_spm(p: &Project) -> bool {
    p.machine.as_ref().is_some_and(|m| m.rotor.kind == RotorType::SurfacePM)
}
fn dq_mode(p: &Project) -> bool {
    p.sweep.mode == CurrentMode::DQ
}
fn polar_mode(p: &Project) -> bool {
    p.sweep.mode == CurrentMode::Polar
}

macro_rules! md {
    ($($f:ident).+) => {
        (
            (|p: &Project| p.machine.as_ref().map(|m| m.$($f).+ as f64)) as fn(&Project) -> Option<f64>,
            (|p: &mut Project| p.machine.as_mut().map(|m| ParamMut::F(&mut m.$($f).+))) as fn(&mut Project) -> Option<ParamMut<'_>>,
        )
    };
}
macro_rules! mi {
    ($($f:ident).+) => {
        (
            (|p: &Project| p.machine.as_ref().map(|m| m.$($f).+ as f64)) as fn(&Project) -> Option<f64>,
            (|p: &mut Project| p.machine.as_mut().map(|m| ParamMut::I(&mut m.$($f).+))) as fn(&mut Project) -> Option<ParamMut<'_>>,
        )
    };
}
macro_rules! pd {
    ($($f:ident).+) => {
        (
            (|p: &Project| Some(p.$($f).+ as f64)) as fn(&Project) -> Option<f64>,
            (|p: &mut Project| Some(ParamMut::F(&mut p.$($f).+))) as fn(&mut Project) -> Option<ParamMut<'_>>,
        )
    };
}
macro_rules! pi {
    ($($f:ident).+) => {
        (
            (|p: &Project| Some(p.$($f).+ as f64)) as fn(&Project) -> Option<f64>,
            (|p: &mut Project| Some(ParamMut::I(&mut p.$($f).+))) as fn(&mut Project) -> Option<ParamMut<'_>>,
        )
    };
}

type Acc = (fn(&Project) -> Option<f64>, fn(&mut Project) -> Option<ParamMut<'_>>);

#[allow(clippy::too_many_arguments)]
fn d(
    key: &'static str,
    group: &'static str,
    label: &'static str,
    unit: &'static str,
    lo: f64,
    hi: f64,
    step: f64,
    decimals: usize,
    acc: Acc,
    tip: &'static str,
    visible: fn(&Project) -> bool,
) -> Param {
    Param {
        key,
        group,
        label,
        unit,
        lo,
        hi,
        step,
        decimals,
        integer: false,
        tip,
        machine: matches!(group, "Machine" | "Stator" | "Rotor" | "Winding"),
        read: acc.0,
        write: acc.1,
        visible,
    }
}

#[allow(clippy::too_many_arguments)]
fn i(
    key: &'static str,
    group: &'static str,
    label: &'static str,
    unit: &'static str,
    lo: i32,
    hi: i32,
    acc: Acc,
    tip: &'static str,
    visible: fn(&Project) -> bool,
) -> Param {
    let mut p = d(key, group, label, unit, lo as f64, hi as f64, 1.0, 0, acc, tip, visible);
    p.integer = true;
    p
}

fn make_params() -> Vec<Param> {
    vec![
        d("machine.stack_length", "Machine", "Stack length", "mm", 1., 5000., 1., 1, md!(stack_length), "", always),
        d(
            "machine.magnet_temperature",
            "Machine",
            "Magnet temperature",
            "degC",
            -40.,
            250.,
            5.,
            0,
            md!(magnet_temperature),
            "Remanence follows the magnet's temperature coefficient",
            always,
        ),
        d("stator.outer_diameter", "Stator", "Outer diameter", "mm", 20., 2000., 1., 1, md!(stator.outer_diameter), "", always),
        d("stator.inner_diameter", "Stator", "Bore diameter", "mm", 10., 1990., 0.5, 2, md!(stator.inner_diameter), "", always),
        i("stator.slots", "Stator", "Slots", "", 3, 288, mi!(stator.slots), "Multiple of 3", always),
        d("stator.tooth_width", "Stator", "Tooth width", "mm", 0.5, 100., 0.1, 2, md!(stator.tooth_width), "Parallel-sided teeth", always),
        d(
            "stator.slot_depth",
            "Stator",
            "Slot depth",
            "mm",
            2.,
            300.,
            0.5,
            2,
            md!(stator.slot_depth),
            "From the bore to the bottom of the slot",
            always,
        ),
        d("stator.opening_width", "Stator", "Slot opening", "mm", 0.2, 50., 0.1, 2, md!(stator.opening_width), "", always),
        d("stator.opening_depth", "Stator", "Tooth tip depth", "mm", 0.1, 20., 0.1, 2, md!(stator.opening_depth), "", always),
        d(
            "stator.wedge_depth",
            "Stator",
            "Wedge depth",
            "mm",
            0.,
            20.,
            0.1,
            2,
            md!(stator.wedge_depth),
            "Tapered part between the tooth tip and the coil",
            always,
        ),
        d(
            "rotor.outer_diameter",
            "Rotor",
            "Outer diameter",
            "mm",
            10.,
            1990.,
            0.1,
            2,
            md!(rotor.outer_diameter),
            "Includes the magnets for a surface PM rotor",
            always,
        ),
        d(
            "rotor.shaft_diameter",
            "Rotor",
            "Shaft diameter",
            "mm",
            1.,
            1900.,
            1.,
            1,
            md!(rotor.shaft_diameter),
            "Non-magnetic shaft (flux-free boundary)",
            always,
        ),
        i("rotor.poles", "Rotor", "Poles", "", 2, 96, mi!(rotor.poles), "Even number", always),
        d(
            "rotor.magnet_thickness",
            "Rotor",
            "Magnet thickness",
            "mm",
            0.5,
            50.,
            0.1,
            2,
            md!(rotor.magnet_thickness),
            "In the direction of magnetisation",
            always,
        ),
        d("rotor.magnet_width", "Rotor", "Magnet width", "mm", 1., 200., 0.5, 2, md!(rotor.magnet_width), "", is_ipm),
        d(
            "rotor.v_angle",
            "Rotor",
            "V angle",
            "deg",
            60.,
            180.,
            1.,
            1,
            md!(rotor.v_angle),
            "Angle between the two magnets of a pole; 180 = a flat bar",
            is_ipm,
        ),
        d(
            "rotor.v_depth",
            "Rotor",
            "V depth",
            "mm",
            1.,
            200.,
            0.5,
            2,
            md!(rotor.v_depth),
            "Rotor surface to the inner corner of the magnets",
            is_ipm,
        ),
        d("rotor.rib_width", "Rotor", "Centre rib", "mm", 0.2, 20., 0.1, 2, md!(rotor.rib_width), "", is_ipm),
        d(
            "rotor.bridge",
            "Rotor",
            "Bridge",
            "mm",
            0.2,
            10.,
            0.1,
            2,
            md!(rotor.bridge),
            "Iron left between a pocket and the rotor surface",
            is_ipm,
        ),
        d(
            "rotor.end_air",
            "Rotor",
            "Pocket end air",
            "mm",
            0.,
            20.,
            0.1,
            2,
            md!(rotor.end_air),
            "Air between the magnet and the inner end of its pocket",
            is_ipm,
        ),
        d("rotor.pole_arc", "Rotor", "Pole arc", "", 0.3, 0.95, 0.01, 2, md!(rotor.pole_arc), "Magnet arc / pole pitch", is_spm),
        i(
            "winding.coil_pitch",
            "Winding",
            "Coil pitch",
            "slots",
            1,
            100,
            mi!(winding.coil_pitch),
            "1 = concentrated (tooth) coils",
            always,
        ),
        i("winding.turns_per_coil", "Winding", "Turns per coil", "", 1, 2000, mi!(winding.turns_per_coil), "", always),
        i("winding.parallel_paths", "Winding", "Parallel paths", "", 1, 64, mi!(winding.parallel_paths), "", always),
        d(
            "winding.fill_factor",
            "Winding",
            "Fill factor",
            "",
            0.1,
            0.9,
            0.01,
            2,
            md!(winding.fill_factor),
            "Copper area / slot area (resistance estimate)",
            always,
        ),
        d(
            "winding.end_winding",
            "Winding",
            "End-winding factor",
            "",
            0.3,
            4.,
            0.05,
            2,
            md!(winding.end_winding),
            "End-turn length per side = factor x coil span arc (resistance estimate)",
            always,
        ),
        d(
            "mesh.gap_step",
            "Mesh",
            "Air-gap node step",
            "deg elec",
            0.25,
            5.,
            0.25,
            2,
            pd!(mesh.gap_step),
            "Rotor positions are whole multiples of this step",
            always,
        ),
        d("mesh.stator_size", "Mesh", "Stator element size", "mm", 0.2, 50., 0.1, 2, pd!(mesh.stator_size), "", always),
        d("mesh.rotor_size", "Mesh", "Rotor element size", "mm", 0.1, 50., 0.1, 2, pd!(mesh.rotor_size), "", always),
        d(
            "mesh.growth",
            "Mesh",
            "Growth from the gap",
            "",
            0.05,
            1.,
            0.05,
            2,
            pd!(mesh.growth),
            "Element size added per mm of distance from the air gap",
            always,
        ),
        d("sweep.id_min", "Sweep", "Id from", "A", -1e5, 1e5, 5., 1, pd!(sweep.id_min), "", dq_mode),
        d("sweep.id_max", "Sweep", "Id to", "A", -1e5, 1e5, 5., 1, pd!(sweep.id_max), "", dq_mode),
        i("sweep.id_steps", "Sweep", "Id points", "", 1, 201, pi!(sweep.id_steps), "", dq_mode),
        d("sweep.iq_min", "Sweep", "Iq from", "A", -1e5, 1e5, 5., 1, pd!(sweep.iq_min), "", dq_mode),
        d("sweep.iq_max", "Sweep", "Iq to", "A", -1e5, 1e5, 5., 1, pd!(sweep.iq_max), "", dq_mode),
        i("sweep.iq_steps", "Sweep", "Iq points", "", 1, 201, pi!(sweep.iq_steps), "", dq_mode),
        d("sweep.i_min", "Sweep", "Current from", "A pk", 0., 1e5, 5., 1, pd!(sweep.i_min), "", polar_mode),
        d("sweep.i_max", "Sweep", "Current to", "A pk", 0., 1e5, 5., 1, pd!(sweep.i_max), "", polar_mode),
        i("sweep.i_steps", "Sweep", "Current points", "", 1, 201, pi!(sweep.i_steps), "", polar_mode),
        d(
            "sweep.gamma_min",
            "Sweep",
            "Angle gamma from",
            "deg",
            -180.,
            180.,
            5.,
            1,
            pd!(sweep.gamma_min),
            "Current angle from the +q axis towards -d",
            polar_mode,
        ),
        d("sweep.gamma_max", "Sweep", "Angle gamma to", "deg", -180., 180., 5., 1, pd!(sweep.gamma_max), "", polar_mode),
        i("sweep.gamma_steps", "Sweep", "Angle points", "", 1, 181, pi!(sweep.gamma_steps), "", polar_mode),
        d("sweep.angle_start", "Sweep", "Rotor position from", "deg elec", -720., 720., 1., 2, pd!(sweep.angle_start), "", always),
        d("sweep.angle_stop", "Sweep", "Rotor position to", "deg elec", -720., 720., 1., 2, pd!(sweep.angle_stop), "", always),
        d(
            "sweep.angle_step",
            "Sweep",
            "Rotor position step",
            "deg elec",
            0.25,
            360.,
            0.25,
            2,
            pd!(sweep.angle_step),
            "Rounded to a multiple of the air-gap node step",
            always,
        ),
        i("sweep.threads", "Sweep", "Worker threads", "", 0, 512, pi!(sweep.threads), "0 = logical cores - 2", always),
        d(
            "drive.dc_voltage",
            "Drive",
            "DC link voltage",
            "V",
            1.,
            5000.,
            10.,
            1,
            pd!(drive.dc_voltage),
            "Peak phase voltage limit = Vdc / sqrt(3) (space-vector modulation)",
            always,
        ),
        d("drive.current_limit", "Drive", "Current limit", "A pk", 1., 1e5, 5., 1, pd!(drive.current_limit), "", always),
        d("drive.max_speed", "Drive", "Max speed", "rpm", 100., 200000., 500., 0, pd!(drive.max_speed), "", always),
        d(
            "drive.phase_resistance",
            "Drive",
            "Phase resistance",
            "ohm",
            0.,
            100.,
            0.001,
            4,
            pd!(drive.phase_resistance),
            "0 = estimate from the winding data",
            always,
        ),
    ]
}

pub fn params() -> &'static [Param] {
    static P: OnceLock<Vec<Param>> = OnceLock::new();
    P.get_or_init(make_params)
}

pub fn find_param(key: &str) -> Option<&'static Param> {
    params().iter().find(|p| p.key == key)
}

pub fn params_in(group: &str) -> Vec<&'static Param> {
    params().iter().filter(|p| p.group == group).collect()
}

// ---------------------------------------------------------------- JSON

fn material_json(m: &Material) -> Value {
    let mut j = Map::new();
    j.insert("name".into(), json!(m.name));
    j.insert("kind".into(), json!(m.kind.key()));
    j.insert("mu_r".into(), json!(m.mu_r));
    if !m.bh.is_empty() {
        j.insert("bh".into(), Value::Array(m.bh.iter().map(|(h, b)| json!([h, b])).collect()));
    }
    if m.kind == MaterialKind::Magnet {
        j.insert("br".into(), json!(m.br));
        j.insert("br_temp_coef".into(), json!(m.br_temp_coef));
        j.insert("hcj".into(), json!(m.hcj));
        j.insert("hcj_temp_coef".into(), json!(m.hcj_temp_coef));
    }
    if m.kind == MaterialKind::Steel {
        j.insert("kh".into(), json!(m.kh));
        j.insert("kc".into(), json!(m.kc));
        j.insert("ke".into(), json!(m.ke));
    }
    j.insert("density".into(), json!(m.density));
    j.insert("note".into(), json!(m.note));
    Value::Object(j)
}

fn material_from(j: &Value) -> Material {
    let s = |k: &str, d: &str| j.get(k).and_then(|v| v.as_str()).unwrap_or(d).to_string();
    let f = |k: &str, d: f64| j.get(k).and_then(|v| v.as_f64()).unwrap_or(d);
    let kind = MaterialKind::from_key(&s("kind", "air"));
    let mut bh = Vec::new();
    if let Some(a) = j.get("bh").and_then(|v| v.as_array()) {
        for p in a {
            if let (Some(h), Some(b)) = (p.get(0).and_then(|v| v.as_f64()), p.get(1).and_then(|v| v.as_f64())) {
                bh.push((h, b));
            }
        }
    }
    let d = Material::new("", kind);
    Material {
        name: s("name", "Custom"),
        kind,
        mu_r: f("mu_r", 1.0),
        bh,
        br: f("br", 0.0),
        br_temp_coef: f("br_temp_coef", 0.0),
        hcj: f("hcj", d.hcj),
        hcj_temp_coef: f("hcj_temp_coef", d.hcj_temp_coef),
        density: f("density", d.density),
        kh: f("kh", 0.0),
        kc: f("kc", 0.0),
        ke: f("ke", 0.0),
        color: Material::default_color(kind),
        note: s("note", ""),
    }
}

fn split_key(key: &str) -> (&str, &str) {
    key.split_once('.').unwrap_or((key, ""))
}

fn obj(v: &mut Value) -> &mut Map<String, Value> {
    if !v.is_object() {
        *v = Value::Object(Map::new());
    }
    v.as_object_mut().unwrap()
}

impl Project {
    pub fn to_value(&self) -> Value {
        let mut j = Map::new();
        j.insert("format".into(), json!("magcraft-project"));
        j.insert("version".into(), json!(1));
        if let Some(m) = &self.machine {
            let mut mj = Map::new();
            mj.insert("name".into(), json!(m.name));
            mj.insert("rotor_type".into(), json!(m.rotor.kind.key()));
            mj.insert("stator_material".into(), json!(m.stator.material));
            mj.insert("rotor_material".into(), json!(m.rotor.material));
            mj.insert("magnet_material".into(), json!(m.rotor.magnet_material));
            j.insert("machine".into(), Value::Object(mj));
        } else {
            j.insert("machine".into(), Value::Null);
        }
        let mut root = Value::Object(j);
        // numeric parameters, grouped by the first part of the key
        for p in params() {
            if p.machine && self.machine.is_none() {
                continue;
            }
            let (sec, name) = split_key(p.key);
            let v = p.get(self);
            let val = if p.integer { json!(v.round() as i64) } else { json!(v) };
            let r = obj(&mut root);
            if p.machine {
                let m = obj(r.entry("machine").or_insert(Value::Null));
                if sec == "machine" {
                    m.insert(name.into(), val);
                } else {
                    obj(m.entry(sec).or_insert(Value::Null)).insert(name.into(), val);
                }
            } else {
                obj(r.entry(sec).or_insert(Value::Null)).insert(name.into(), val);
            }
        }
        let r = obj(&mut root);
        let s = obj(r.entry("sweep").or_insert(Value::Null));
        s.insert("mode".into(), json!(if self.sweep.mode == CurrentMode::DQ { "dq" } else { "polar" }));
        s.insert("design_variable".into(), json!(self.sweep.design_variable));
        s.insert("design_values".into(), json!(self.sweep.design_values));
        s.insert("priority".into(), json!(self.sweep.priority.key()));
        s.insert("iron_loss".into(), json!(self.sweep.iron_loss));
        r.insert("materials".into(), Value::Array(self.custom_materials.iter().map(material_json).collect()));
        r.insert("simulation".into(), self.sim.to_value());
        r.insert("notes".into(), json!(self.notes));
        root
    }

    pub fn to_json(&self) -> String {
        serde_json::to_string_pretty(&self.to_value()).unwrap_or_default()
    }

    pub fn from_value(j: &Value) -> Result<Self> {
        if j.get("format").and_then(|v| v.as_str()) != Some("magcraft-project") {
            return Err(Error("not a MagCraft project file".into()));
        }
        let mut p = Project::default();
        if let Some(m) = j.get("machine").filter(|v| v.is_object()) {
            let mut mc = Machine::default();
            let s = |k: &str, d: &str| m.get(k).and_then(|v| v.as_str()).unwrap_or(d).to_string();
            mc.name = s("name", &mc.name);
            mc.rotor.kind = RotorType::from_key(&s("rotor_type", "v_ipm"));
            mc.stator.material = s("stator_material", &mc.stator.material);
            mc.rotor.material = s("rotor_material", &mc.rotor.material);
            mc.rotor.magnet_material = s("magnet_material", &mc.rotor.magnet_material);
            p.machine = Some(mc);
        }
        for prm in params() {
            if prm.machine && p.machine.is_none() {
                continue;
            }
            let (sec, name) = split_key(prm.key);
            let node = if prm.machine {
                let Some(m) = j.get("machine") else { continue };
                if sec == "machine" {
                    Some(m)
                } else {
                    m.get(sec)
                }
            } else {
                j.get(sec)
            };
            if let Some(v) = node.and_then(|n| n.get(name)).and_then(|v| v.as_f64()) {
                prm.set(&mut p, v);
            }
        }
        if let Some(s) = j.get("sweep") {
            p.sweep.mode =
                if s.get("mode").and_then(|v| v.as_str()) == Some("polar") { CurrentMode::Polar } else { CurrentMode::DQ };
            p.sweep.design_variable = s.get("design_variable").and_then(|v| v.as_str()).unwrap_or("").to_string();
            if let Some(a) = s.get("design_values").and_then(|v| v.as_array()) {
                p.sweep.design_values = a.iter().filter_map(|v| v.as_f64()).collect();
            }
            p.sweep.priority = Priority::from_key(s.get("priority").and_then(|v| v.as_str()).unwrap_or("low"));
            p.sweep.iron_loss = s.get("iron_loss").and_then(|v| v.as_bool()).unwrap_or(true);
        }
        if let Some(a) = j.get("materials").and_then(|v| v.as_array()) {
            p.custom_materials = a.iter().map(material_from).collect();
        }
        if let Some(s) = j.get("simulation") {
            p.sim = crate::drive_sim::SimSettings::from_value(s);
        }
        p.notes = j.get("notes").and_then(|v| v.as_str()).unwrap_or("").to_string();
        Ok(p)
    }

    pub fn from_json(text: &str) -> Result<Self> {
        let v: Value = serde_json::from_str(text)?;
        Self::from_value(&v)
    }

    pub fn save(&self, path: &Path) -> Result<()> {
        write_text(path, &self.to_json())
    }

    pub fn load(path: &Path) -> Result<Self> {
        Self::from_json(&read_text(path)?)
    }
}

// ---------------------------------------------------------------- examples

pub fn template_machine(t: RotorType) -> Machine {
    let mut m = Machine::default();
    if t == RotorType::VShapeIPM {
        m.name = "V-shape IPM".into();
        return m; // the defaults are the 8-pole / 48-slot example machine
    }
    m.name = "Surface PM".into();
    m.stack_length = 50.0;
    m.stator = Stator {
        outer_diameter: 120.0,
        inner_diameter: 68.0,
        slots: 12,
        tooth_width: 8.0,
        slot_depth: 17.0,
        opening_width: 2.5,
        opening_depth: 1.0,
        wedge_depth: 1.5,
        ..Stator::default()
    };
    m.rotor = Rotor {
        kind: RotorType::SurfacePM,
        outer_diameter: 66.0,
        shaft_diameter: 20.0,
        poles: 10,
        magnet_thickness: 3.5,
        pole_arc: 0.83,
        ..Rotor::default()
    };
    m.winding = Winding { coil_pitch: 1, turns_per_coil: 10, parallel_paths: 1, fill_factor: 0.40, end_winding: 1.0 };
    m
}

/// 8 poles / 48 slots V-shape IPM
pub fn example_ipm() -> Project {
    let mut m = template_machine(RotorType::VShapeIPM);
    m.name = "Example IPM 8P48S".into();
    Project {
        machine: Some(m),
        notes: "Example machine designed for MagCraft: 8 poles, 48 slots, V-shape magnets, short-pitched (5/6) double-layer winding."
            .into(),
        ..Default::default()
    }
}

/// 10 poles / 12 slots surface PM, concentrated winding
pub fn example_spm() -> Project {
    let mut m = template_machine(RotorType::SurfacePM);
    m.name = "Example SPM 10P12S".into();
    let mut p = Project { machine: Some(m), ..Default::default() };
    p.mesh = MeshSettings { gap_step: 1.0, stator_size: 2.0, rotor_size: 1.5, growth: 0.25 };
    p.sweep.id_min = -60.0;
    p.sweep.id_max = 0.0;
    p.sweep.id_steps = 7;
    p.sweep.iq_min = 0.0;
    p.sweep.iq_max = 60.0;
    p.sweep.iq_steps = 7;
    p.sweep.angle_stop = 60.0;
    p.sweep.angle_step = 2.0;
    p.drive.dc_voltage = 48.0;
    p.drive.current_limit = 60.0;
    p.drive.max_speed = 5000.0;
    p.notes = "Example machine designed for MagCraft: 10 poles, 12 slots, surface magnets, concentrated tooth coils.".into();
    p
}

#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn json_round_trip() {
        let mut p = example_ipm();
        p.sweep.design_variable = "rotor.magnet_width".into();
        p.sweep.design_values = vec![12.0, 13.0];
        let q = Project::from_json(&p.to_json()).unwrap();
        assert_eq!(p, q);
        let e = Project::default();
        let f = Project::from_json(&e.to_json()).unwrap();
        assert!(f.machine.is_none());
    }
    #[test]
    fn reads_cpp_examples() {
        let dir = std::path::Path::new(env!("CARGO_MANIFEST_DIR")).join("../../examples");
        let spm = Project::load(&dir.join("spm_10p12s.magcraft.json")).unwrap();
        assert_eq!(spm, example_spm());
        let text = read_text(&dir.join("spm_10p12s.magcraft.json")).unwrap();
        assert_eq!(spm.to_json(), text.replace("\r\n", "\n"));
        let ipm = Project::load(&dir.join("ipm_v_8p48s.magcraft.json")).unwrap();
        assert_eq!(ipm, example_ipm());
    }
}
