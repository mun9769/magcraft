//! Machine geometry and meshing.
//!
//! The smallest symmetric sector is meshed as two parts:
//!   stator part: stator core, coil sides, slot air and the outer half of the air gap
//!   rotor part : rotor core, magnets, pocket air and the inner half of the air gap
//! Both parts carry the same uniform row of nodes on the sliding circle (middle of the air
//! gap), so the rotor turns by whole node steps and is joined to the stator node to node.
use crate::mesher::{self, Curve, MeshInput, SizeField, P2};
use crate::project::{Machine, MeshSettings, Rotor, RotorType, Stator};
use crate::winding::{phase_name, sector_symmetry, winding_factor, winding_layout, CoilSide};
use crate::{Error, Result, PI};

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum RegionKind {
    Steel,
    Magnet,
    Air,
    Coil,
}

#[derive(Debug, Clone, PartialEq)]
pub struct Region {
    pub name: String,
    pub kind: RegionKind,
    pub material: String,
    /// coil sides
    pub phase: i32,
    pub sign: i32,
    pub slot: i32,
    pub layer: i32,
    /// magnet: unit magnetisation at rotor position 0
    pub mx: f64,
    pub my: f64,
    /// air-gap band (torque)
    pub gap: bool,
}

impl Region {
    fn new(name: &str, kind: RegionKind, material: &str) -> Self {
        Self {
            name: name.into(),
            kind,
            material: material.into(),
            phase: -1,
            sign: 0,
            slot: -1,
            layer: -1,
            mx: 0.0,
            my: 0.0,
            gap: false,
        }
    }
}

#[derive(Debug, Clone, Default)]
pub struct Part {
    pub nodes: Vec<[f64; 2]>,  // m
    pub tris: Vec<[usize; 3]>, // counter-clockwise
    pub region_of: Vec<usize>,
    pub regions: Vec<Region>,
    /// A = 0
    pub dirichlet: Vec<usize>,
    /// (slave on the sector's second side, master on the first)
    pub periodic: Vec<(usize, usize)>,
    /// nodes on the sliding circle at angles k*step, k = 0..Ns (or 0..Ns-1 for 360 deg)
    pub sliding: Vec<usize>,
}

#[derive(Debug, Clone, Default)]
pub struct MeshedMachine {
    pub stator: Part,
    pub rotor: Part,
    /// copies of the sector in 360 deg
    pub sectors: i32,
    pub antiperiodic: bool,
    /// rad (mechanical)
    pub sector_angle: f64,
    /// node steps on the sliding circle per sector
    pub slide_steps: usize,
    pub r_slide: f64, // m
    pub r_gap_in: f64,
    pub r_gap_out: f64,
    pub pole_pairs: i32,
    pub slots_in_sector: i32,
    pub poles_in_sector: i32,
    pub winding_factor: f64,
    pub min_angle: f64,
}

impl MeshedMachine {
    pub fn step_mech(&self) -> f64 {
        self.sector_angle / self.slide_steps as f64
    }
    pub fn step_elec_deg(&self) -> f64 {
        self.step_mech() * self.pole_pairs as f64 * 180.0 / PI
    }
    pub fn node_count(&self) -> usize {
        self.stator.nodes.len() + self.rotor.nodes.len()
    }
    pub fn element_count(&self) -> usize {
        self.stator.tris.len() + self.rotor.tris.len()
    }
}

fn rot(p: P2, a: f64) -> P2 {
    let (s, c) = a.sin_cos();
    [c * p[0] - s * p[1], s * p[0] + c * p[1]]
}

fn ge<T>(s: &str) -> Result<T> {
    Err(Error(s.into()))
}

// ---------------------------------------------------------------- slot shape (mm, slot axis = +x)
#[derive(Debug, Clone)]
pub struct SlotShape {
    pub rsi: f64,
    pub b0: f64,    // half opening
    pub x_tip: f64, // end of the tooth tip
    pub x1: f64,    // coil area from x1 to x2
    pub x2: f64,
    pub half_angle: f64, // pi / Q
    pub tooth: f64,
    pub wedge: bool,
}

impl SlotShape {
    pub fn hw(&self, x: f64) -> f64 {
        (x * self.half_angle.sin() - self.tooth / 2.0) / self.half_angle.cos()
    }
    /// x where the opening meets the bore
    pub fn x0(&self) -> f64 {
        (self.rsi * self.rsi - self.b0 * self.b0).max(0.0).sqrt()
    }
    /// half width of the slot air (opening + wedge) at x, or None beyond it
    fn air_half_width(&self, x: f64) -> Option<f64> {
        if x <= self.x_tip {
            Some(self.b0)
        } else if self.wedge && x <= self.x1 {
            let t = (x - self.x_tip) / (self.x1 - self.x_tip);
            Some(self.b0 + t * (self.hw(self.x1) - self.b0))
        } else {
            None
        }
    }
}

pub fn slot_shape(st: &Stator) -> Result<SlotShape> {
    let rsi = st.inner_diameter / 2.0;
    let x_tip = rsi + st.opening_depth;
    let s = SlotShape {
        rsi,
        b0: st.opening_width / 2.0,
        x_tip,
        x1: x_tip + st.wedge_depth,
        x2: rsi + st.slot_depth,
        half_angle: PI / st.slots.max(3) as f64,
        tooth: st.tooth_width,
        wedge: st.wedge_depth > 0.0,
    };
    if s.x2 <= s.x1 + 0.5 {
        return ge("slot depth is too small for the tooth tip and wedge");
    }
    if s.hw(s.x1) <= 0.2 {
        return ge("tooth width leaves no room for the slot");
    }
    if s.hw(s.x1) <= s.b0 + 1e-3 {
        return ge("tooth width too large: the slot is narrower than its opening");
    }
    if 2.0 * s.b0 >= 2.0 * rsi * s.half_angle.sin() - 0.2 {
        return ge("slot opening wider than the slot pitch");
    }
    Ok(s)
}

// ---------------------------------------------------------------- V pocket frame (mm, pole axis = +x)
#[derive(Debug, Clone, Copy)]
struct VFrame {
    u: P2, // along the magnet (outwards)
    n: P2, // normal towards the pole piece
    q0: P2,
    back: P2,
}

fn v_frame(ro: &Rotor, mirror: f64) -> VFrame {
    let a = ro.v_angle * PI / 180.0 / 2.0;
    let rro = ro.outer_diameter / 2.0;
    let u = [a.cos(), mirror * a.sin()];
    let n = [a.sin(), -mirror * a.cos()];
    let q0 = [rro - ro.v_depth, mirror * ro.rib_width / 2.0];
    let back = [q0[0] - ro.magnet_thickness * n[0], q0[1] - ro.magnet_thickness * n[1]];
    VFrame { u, n, q0, back }
}

/// s where the line start + s u meets the circle of radius r (outer intersection)
fn ray_circle(start: P2, u: P2, r: f64) -> f64 {
    let bq = start[0] * u[0] + start[1] * u[1];
    let c = start[0] * start[0] + start[1] * start[1] - r * r;
    -bq + (bq * bq - c).max(0.0).sqrt()
}

fn hyp(p: P2) -> f64 {
    p[0].hypot(p[1])
}

/// Problems with the machine data (empty = fine).
pub fn check_geometry(m: &Machine) -> Vec<String> {
    let mut errs = Vec::new();
    let st = &m.stator;
    let ro = &m.rotor;
    let (rso, rsi, rro, rsh) =
        (st.outer_diameter / 2.0, st.inner_diameter / 2.0, ro.outer_diameter / 2.0, ro.shaft_diameter / 2.0);
    if ro.poles % 2 != 0 {
        errs.push("the number of poles must be even".to_string());
    }
    if rsi <= rro + 0.05 {
        errs.push("the rotor must be smaller than the bore (air gap at least 0.1 mm)".into());
    }
    if rsi + st.slot_depth >= rso - 1.0 {
        errs.push("the slots leave no stator yoke (reduce slot depth)".into());
    }
    if rsh < 0.5 {
        errs.push("shaft diameter must be at least 1 mm".into());
    }
    if m.stack_length <= 0.0 {
        errs.push("stack length must be positive".into());
    }
    if let Err(e) = winding_layout(st.slots, (ro.poles / 2).max(1), m.winding.coil_pitch) {
        errs.push(e.0);
    }
    if let Err(e) = slot_shape(st) {
        errs.push(e.0);
    }
    let p = (ro.poles / 2).max(1);
    let half_pole = PI / (2 * p) as f64;
    if ro.kind == RotorType::VShapeIPM {
        let f = v_frame(ro, 1.0);
        let rb = rro - ro.bridge;
        if hyp(f.q0) >= rb || hyp(f.back) >= rb {
            errs.push("V depth too small: the magnet reaches the bridge".into());
        } else {
            let mut s_min = 1e9;
            let mut ang = -1e9f64;
            for start in [f.q0, f.back] {
                let s = ray_circle(start, f.u, rb);
                s_min = f64::min(s_min, s);
                let hit = [start[0] + s * f.u[0], start[1] + s * f.u[1]];
                ang = ang.max(hit[1].atan2(hit[0]));
            }
            if ro.end_air + ro.magnet_width > s_min - 0.3 {
                errs.push("magnet too wide: it runs into the bridge".into());
            }
            if (half_pole - ang) * rb < 0.75 {
                errs.push("pockets of neighbouring poles overlap: reduce magnet width, V depth or V angle".into());
            }
            let inner = hyp(f.q0).min(hyp(f.back));
            if inner <= rsh + 1.0 {
                errs.push("V depth too large: the magnets reach the shaft".into());
            }
            if f.back[1] < 0.0 {
                errs.push("V angle too small for the magnet thickness".into());
            }
        }
    } else {
        if ro.magnet_thickness >= rro - rsh - 1.0 {
            errs.push("magnets too thick for the rotor".into());
        }
        if ro.pole_arc < 0.3 || ro.pole_arc > 0.95 {
            errs.push("pole arc must be between 0.3 and 0.95".into());
        }
    }
    errs
}

/// sector angle of a point in [0, 2 pi)
fn angle_of(x: f64, y: f64) -> f64 {
    let a = y.atan2(x);
    if a < 0.0 {
        a + 2.0 * PI
    } else {
        a
    }
}

// ---------------------------------------------------------------- mesh post-processing
struct PartSpec<'a> {
    input: MeshInput<'a>,
    regions: Vec<Region>,
    r_slide: f64,
    n_slide: usize,
    r_dirichlet: f64,
}

fn mesh_part(spec: PartSpec) -> Result<Part> {
    let ang = spec.input.ang;
    let full = ang >= 2.0 * PI - 1e-9;
    let raw = mesher::mesh(&spec.input)?;
    let tol = 1e-6 * spec.input.r_out.max(1.0) * 10.0;
    let mut part = Part { regions: spec.regions, ..Default::default() };
    // sliding circle, ordered by angle starting at 0
    let mut by_angle: Vec<(f64, usize)> = Vec::new();
    for (i, p) in raw.nodes.iter().enumerate() {
        let r = hyp(*p);
        if (r - spec.r_slide).abs() < tol {
            let mut a = p[1].atan2(p[0]);
            if a < -1e-9 {
                a += 2.0 * PI;
            }
            by_angle.push((a, i));
        }
        if (r - spec.r_dirichlet).abs() < tol {
            part.dirichlet.push(i);
        }
    }
    by_angle.sort_by(|a, b| a.0.partial_cmp(&b.0).unwrap());
    let expected = if full { spec.n_slide } else { spec.n_slide + 1 };
    if by_angle.len() != expected {
        return Err(Error(format!("sliding circle has {} nodes, expected {}", by_angle.len(), expected)));
    }
    let step = ang / spec.n_slide as f64;
    for (k, &(a, i)) in by_angle.iter().enumerate() {
        let d = (a - k as f64 * step + PI).rem_euclid(2.0 * PI) - PI;
        if d.abs() > 1e-3 * step {
            return Err(Error("sliding circle nodes are not evenly spaced".into()));
        }
        part.sliding.push(i);
    }
    // periodic pairs: every node on the second side and its rotated image on the first
    if !full {
        let (sa, ca) = ang.sin_cos();
        let mut side0 = Vec::new();
        let mut side_a = Vec::new();
        for (i, p) in raw.nodes.iter().enumerate() {
            if p[1].abs() < tol && p[0] > 0.0 {
                side0.push(i);
            }
            if (-sa * p[0] + ca * p[1]).abs() < tol && (ca * p[0] + sa * p[1]) > 0.0 {
                side_a.push(i);
            }
        }
        for &s in &side_a {
            let img = rot(raw.nodes[s], -ang);
            let mut best = usize::MAX;
            let mut bd = f64::MAX;
            for &m in &side0 {
                let d = (raw.nodes[m][0] - img[0]).hypot(raw.nodes[m][1] - img[1]);
                if d < bd {
                    bd = d;
                    best = m;
                }
            }
            if best == usize::MAX || bd > tol {
                return Err(Error("periodic node without a partner".into()));
            }
            part.periodic.push((s, best));
        }
        if side0.len() != side_a.len() {
            return Err(Error("the two sides of the sector do not match".into()));
        }
    }
    part.nodes = raw.nodes.iter().map(|p| [p[0] / 1000.0, p[1] / 1000.0]).collect(); // mm -> m
    part.tris = raw.tris;
    part.region_of = raw.region_of;
    Ok(part)
}

/// Builds and meshes the smallest sector.
pub fn build_mesh(m: &Machine, ms: &MeshSettings) -> Result<MeshedMachine> {
    let errs = check_geometry(m);
    if !errs.is_empty() {
        return Err(Error(errs.join("; ")));
    }
    let st = &m.stator;
    let ro = &m.rotor;
    let wd = &m.winding;
    let p = ro.poles / 2;
    let q = st.slots;
    let (n_sec, anti) = sector_symmetry(q, p);
    let ang = 2.0 * PI / n_sec as f64;
    let full = n_sec == 1;
    let (rso, rsi, rro, rsh) =
        (st.outer_diameter / 2.0, st.inner_diameter / 2.0, ro.outer_diameter / 2.0, ro.shaft_diameter / 2.0);
    let r_slide = 0.5 * (rsi + rro);
    let n_slide = ((ang * 180.0 / PI * p as f64 / ms.gap_step).round() as usize).max(8);
    let h_gap = r_slide * ang / n_slide as f64;

    let mut mm = MeshedMachine {
        sectors: n_sec,
        antiperiodic: anti,
        sector_angle: ang,
        slide_steps: n_slide,
        r_slide: r_slide / 1000.0,
        r_gap_in: rro / 1000.0,
        r_gap_out: rsi / 1000.0,
        pole_pairs: p,
        slots_in_sector: (q as f64 / n_sec as f64).round() as i32,
        poles_in_sector: (2.0 * p as f64 / n_sec as f64).round() as i32,
        winding_factor: winding_factor(q, p, wd.coil_pitch),
        ..Default::default()
    };
    let side = |r_a: f64, r_b: f64, out: &mut Vec<Curve>| {
        if !full {
            out.push(Curve::Line([r_a, 0.0], [r_b, 0.0]));
            out.push(Curve::Line(rot([r_a, 0.0], ang), rot([r_b, 0.0], ang)));
        }
    };

    // ---------------------------------------------------------- stator
    let sides = winding_layout(q, p, wd.coil_pitch)?;
    let ss = slot_shape(st)?;
    let mut regions = vec![
        Region::new("Stator core", RegionKind::Steel, &st.material),
        Region { gap: true, ..Region::new("Stator air gap", RegionKind::Air, "Air") },
        Region::new("Slot air", RegionKind::Air, "Air"),
    ];
    let mut curves = vec![Curve::Arc(rso, 0.0, ang), Curve::Arc(rsi, 0.0, ang), Curve::Arc(r_slide, 0.0, ang)];
    side(r_slide, rsi, &mut curves);
    side(rsi, rso, &mut curves);
    let slot_pitch = 2.0 * PI / q as f64;
    // coil region per (slot in sector, layer)
    let mut coil_region = vec![[0usize; 2]; mm.slots_in_sector as usize];
    for k in 0..mm.slots_in_sector as usize {
        let th = (k as f64 + 0.5) * slot_pitch;
        let mut line = |a: P2, b: P2| curves.push(Curve::Line(rot(a, th), rot(b, th)));
        let (b0, x0, xt, x1, x2) = (ss.b0, ss.x0(), ss.x_tip, ss.x1, ss.x2);
        let (h1, h2) = (ss.hw(x1), ss.hw(x2));
        // opening
        line([x0, -b0], [xt, -b0]);
        line([x0, b0], [xt, b0]);
        if ss.wedge {
            line([xt, -b0], [xt, b0]);
            line([xt, -b0], [x1, -h1]);
            line([xt, b0], [x1, h1]);
        }
        // coil area
        line([x1, -h1], [x1, h1]);
        line([x1, -h1], [x2, -h2]);
        line([x1, h1], [x2, h2]);
        line([x2, -h2], [x2, h2]);
        if wd.coil_pitch == 1 {
            line([x1, 0.0], [x2, 0.0]); // tooth coils side by side; the go side on the +theta half
        } else {
            let xm = 0.5 * (x1 + x2); // go side nearer the air gap
            line([xm, -ss.hw(xm)], [xm, ss.hw(xm)]);
        }
        for layer in 0..2 {
            let cs: &CoilSide = sides
                .iter()
                .find(|s| s.slot == k && s.layer == layer)
                .ok_or_else(|| Error("winding layout incomplete".into()))?;
            regions.push(Region {
                phase: cs.phase as i32,
                sign: cs.sign,
                slot: k as i32,
                layer: layer as i32,
                ..Region::new(
                    &format!(
                        "Slot {} {} {}{}",
                        k + 1,
                        if layer == 0 { "go" } else { "return" },
                        phase_name(cs.phase),
                        if cs.sign > 0 { "+" } else { "-" }
                    ),
                    RegionKind::Coil,
                    "Copper",
                )
            });
            coil_region[k][layer] = regions.len() - 1;
        }
    }
    let slots_in = mm.slots_in_sector as usize;
    let pitch1 = wd.coil_pitch == 1;
    let classify_stator = |x: f64, y: f64| -> Option<usize> {
        let r = x.hypot(y);
        let a = angle_of(x, y);
        if r < r_slide - 1e-9 || r > rso + 1e-9 || (!full && a > ang + 1e-9) {
            return None;
        }
        if r < rsi {
            return Some(1);
        }
        let k = ((a / slot_pitch).floor() as usize).min(slots_in.saturating_sub(1));
        let p = rot([x, y], -(k as f64 + 0.5) * slot_pitch);
        let (sx, sy) = (p[0], p[1]);
        if let Some(hw) = ss.air_half_width(sx) {
            return Some(if sy.abs() <= hw { 2 } else { 0 });
        }
        if sx >= ss.x1 && sx <= ss.x2 && sy.abs() <= ss.hw(sx) {
            let layer = if pitch1 {
                if sy >= 0.0 {
                    0
                } else {
                    1
                }
            } else if sx <= 0.5 * (ss.x1 + ss.x2) {
                0
            } else {
                1
            };
            return Some(coil_region[k][layer]);
        }
        Some(0)
    };
    mm.stator = mesh_part(PartSpec {
        input: MeshInput {
            curves,
            fixed_arcs: vec![(r_slide, n_slide)],
            r_in: r_slide,
            r_out: rso,
            ang,
            size: SizeField { r0: r_slide, h0: h_gap * 1.2, hmax: ms.stator_size, growth: ms.growth },
            classify: &classify_stator,
            smoothing_rounds: 3,
        },
        regions,
        r_slide,
        n_slide,
        r_dirichlet: rso,
    })?;

    // ---------------------------------------------------------- rotor
    let mut regions = vec![
        Region::new("Rotor core", RegionKind::Steel, &ro.material),
        Region { gap: true, ..Region::new("Rotor air gap", RegionKind::Air, "Air") },
        Region::new("Pocket air", RegionKind::Air, "Air"),
    ];
    let mut curves = vec![Curve::Arc(rsh, 0.0, ang), Curve::Arc(rro, 0.0, ang), Curve::Arc(r_slide, 0.0, ang)];
    side(rsh, rro, &mut curves);
    side(rro, r_slide, &mut curves);
    let poles_in = mm.poles_in_sector as usize;
    let pole_pitch = PI / p as f64;
    let first_magnet = regions.len();
    let rotor_part = if ro.kind == RotorType::VShapeIPM {
        let rb = rro - ro.bridge;
        let f = v_frame(ro, 1.0);
        let t = ro.magnet_thickness;
        let (e, w) = (ro.end_air, ro.magnet_width);
        let s_q = ray_circle(f.q0, f.u, rb);
        let s_bb = ray_circle(f.back, f.u, rb);
        let s_b0 = (ro.rib_width / 2.0 - f.back[1]) / f.u[1];
        let at = |base: P2, s: f64| [base[0] + s * f.u[0], base[1] + s * f.u[1]];
        for j in 0..poles_in {
            let axis = (j as f64 + 0.5) * pole_pitch;
            let pol = if j % 2 == 0 { 1.0 } else { -1.0 };
            for mirror in [1.0, -1.0] {
                let place = |p: P2| rot([p[0], mirror * p[1]], axis);
                let mut line = |a: P2, b: P2| curves.push(Curve::Line(place(a), place(b)));
                // pocket: rib line, q0-line, arc at rb, back-line
                line(f.q0, at(f.q0, s_q));
                line(at(f.back, s_b0), at(f.back, s_bb));
                line(at(f.back, s_b0), f.q0);
                // magnet ends
                line(at(f.q0, e), at(f.back, e));
                line(at(f.q0, e + w), at(f.back, e + w));
                let h1 = place(at(f.q0, s_q));
                let h2 = place(at(f.back, s_bb));
                let (a1, a2) = (angle_of(h1[0], h1[1]), angle_of(h2[0], h2[1]));
                curves.push(Curve::Arc(rb, a1.min(a2), a1.max(a2)));
                let dir = rot([pol * f.n[0], pol * mirror * f.n[1]], axis);
                regions.push(Region {
                    mx: dir[0],
                    my: dir[1],
                    ..Region::new(&format!("Magnet {}", regions.len() - first_magnet + 1), RegionKind::Magnet, &ro.magnet_material)
                });
            }
        }
        let classify_rotor = move |x: f64, y: f64| -> Option<usize> {
            let r = x.hypot(y);
            let a = angle_of(x, y);
            if r < rsh - 1e-9 || r > r_slide + 1e-9 || (!full && a > ang + 1e-9) {
                return None;
            }
            if r > rro {
                return Some(1);
            }
            if r > rb {
                return Some(0);
            }
            let j = ((a / pole_pitch).floor() as usize).min(poles_in.saturating_sub(1));
            let pp = rot([x, y], -(j as f64 + 0.5) * pole_pitch);
            let mirror_idx = if pp[1] >= 0.0 { 0 } else { 1 };
            let q = [pp[0], pp[1].abs()];
            // strip between the q0-line and the back-line
            let dn = (f.q0[0] - q[0]) * f.n[0] + (f.q0[1] - q[1]) * f.n[1];
            if dn < 0.0 || dn > t || q[1] < ro.rib_width / 2.0 {
                return Some(0);
            }
            let s = (q[0] - f.q0[0]) * f.u[0] + (q[1] - f.q0[1]) * f.u[1];
            if s >= e && s <= e + w {
                return Some(first_magnet + 2 * j + mirror_idx);
            }
            Some(2)
        };
        mesh_part(PartSpec {
            input: MeshInput {
                curves,
                fixed_arcs: vec![(r_slide, n_slide)],
                r_in: rsh,
                r_out: r_slide,
                ang,
                size: SizeField { r0: r_slide, h0: h_gap * 1.2, hmax: ms.rotor_size, growth: ms.growth },
                classify: &classify_rotor,
                smoothing_rounds: 3,
            },
            regions,
            r_slide,
            n_slide,
            r_dirichlet: rsh,
        })?
    } else {
        let rc = rro - ro.magnet_thickness;
        curves.push(Curve::Arc(rc, 0.0, ang));
        side(rc, rro, &mut curves);
        let half_arc = ro.pole_arc * PI / p as f64 / 2.0;
        regions[2].name = "Interpolar air".into();
        for j in 0..poles_in {
            let axis = (j as f64 + 0.5) * pole_pitch;
            let pol = if j % 2 == 0 { 1.0 } else { -1.0 };
            for a in [axis - half_arc, axis + half_arc] {
                curves.push(Curve::Line(rot([rc, 0.0], a), rot([rro, 0.0], a)));
            }
            regions.push(Region {
                mx: pol * axis.cos(),
                my: pol * axis.sin(),
                ..Region::new(&format!("Magnet {}", j + 1), RegionKind::Magnet, &ro.magnet_material)
            });
        }
        let classify_rotor = move |x: f64, y: f64| -> Option<usize> {
            let r = x.hypot(y);
            let a = angle_of(x, y);
            if r < rsh - 1e-9 || r > r_slide + 1e-9 || (!full && a > ang + 1e-9) {
                return None;
            }
            if r > rro {
                return Some(1);
            }
            if r < rc {
                return Some(0);
            }
            let j = ((a / pole_pitch).floor() as usize).min(poles_in.saturating_sub(1));
            let axis = (j as f64 + 0.5) * pole_pitch;
            if (a - axis).abs() <= half_arc {
                Some(first_magnet + j)
            } else {
                Some(2)
            }
        };
        mesh_part(PartSpec {
            input: MeshInput {
                curves,
                fixed_arcs: vec![(r_slide, n_slide)],
                r_in: rsh,
                r_out: r_slide,
                ang,
                size: SizeField { r0: r_slide, h0: h_gap * 1.2, hmax: ms.rotor_size, growth: ms.growth },
                classify: &classify_rotor,
                smoothing_rounds: 3,
            },
            regions,
            r_slide,
            n_slide,
            r_dirichlet: rsh,
        })?
    };
    mm.rotor = rotor_part;
    mm.min_angle = mesher::min_angle_deg(&mm.stator.nodes, &mm.stator.tris)
        .min(mesher::min_angle_deg(&mm.rotor.nodes, &mm.rotor.tris));
    Ok(mm)
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::project::{example_ipm, example_spm};

    fn stats(name: &str, p: &crate::Project) -> MeshedMachine {
        let t = std::time::Instant::now();
        let m = build_mesh(p.machine.as_ref().unwrap(), &p.mesh).unwrap();
        eprintln!(
            "{name}: {} nodes, {} elements, 1/{} {} slide {} periodic s{} r{} dir s{} r{} min angle {:.1} deg, {:.2} s",
            m.node_count(), m.element_count(), m.sectors, m.antiperiodic, m.slide_steps,
            m.stator.periodic.len(), m.rotor.periodic.len(), m.stator.dirichlet.len(), m.rotor.dirichlet.len(),
            m.min_angle, t.elapsed().as_secs_f64()
        );
        for part in [&m.stator, &m.rotor] {
            let mut area = vec![0.0; part.regions.len()];
            for (e, t) in part.tris.iter().enumerate() {
                let (a, b, c) = (part.nodes[t[0]], part.nodes[t[1]], part.nodes[t[2]]);
                area[part.region_of[e]] += 0.5 * ((b[0] - a[0]) * (c[1] - a[1]) - (c[0] - a[0]) * (b[1] - a[1])) * 1e6;
            }
            for (r, a) in part.regions.iter().zip(&area) {
                eprintln!("   {:24} {:9.3} mm2", r.name, a);
            }
        }
        m
    }

    #[test]
    fn mesh_examples() {
        let ipm = stats("IPM", &example_ipm());
        assert_eq!(ipm.sectors, 8);
        assert!(ipm.min_angle > 10.0);
        let spm = stats("SPM", &example_spm());
        assert_eq!(spm.sectors, 2);
        assert!(spm.min_angle > 10.0);
    }
}
