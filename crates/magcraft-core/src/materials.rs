//! Materials: air, copper, nonlinear electrical steel, linear permanent magnets.
use std::sync::OnceLock;

use crate::pchip::Pchip;
use crate::{Error, Result, MU0};

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum MaterialKind {
    Air,
    Copper,
    Steel,
    Magnet,
}

impl MaterialKind {
    pub fn key(self) -> &'static str {
        match self {
            MaterialKind::Air => "air",
            MaterialKind::Copper => "copper",
            MaterialKind::Steel => "steel",
            MaterialKind::Magnet => "magnet",
        }
    }
    pub fn from_key(s: &str) -> Self {
        match s {
            "copper" => MaterialKind::Copper,
            "steel" => MaterialKind::Steel,
            "magnet" => MaterialKind::Magnet,
            _ => MaterialKind::Air,
        }
    }
    pub fn label(self) -> &'static str {
        match self {
            MaterialKind::Air => "Air",
            MaterialKind::Copper => "Conductor",
            MaterialKind::Steel => "Steel",
            MaterialKind::Magnet => "Magnet",
        }
    }
}

#[derive(Debug, Clone, PartialEq)]
pub struct Material {
    pub name: String,
    pub kind: MaterialKind,
    /// linear materials, magnet recoil permeability
    pub mu_r: f64,
    /// steel: (H A/m, B T); empty = linear mu_r
    pub bh: Vec<(f64, f64)>,
    /// magnet remanence at 20 degC [T]
    pub br: f64,
    /// magnet: %/K
    pub br_temp_coef: f64,
    /// display colour, RGB
    pub color: [u8; 3],
    pub note: String,
}

impl Material {
    pub fn remanence(&self, temperature_c: f64) -> f64 {
        self.br * (1.0 + self.br_temp_coef / 100.0 * (temperature_c - 20.0))
    }
    pub fn nonlinear(&self) -> bool {
        self.kind == MaterialKind::Steel && !self.bh.is_empty()
    }
    pub fn default_color(kind: MaterialKind) -> [u8; 3] {
        match kind {
            MaterialKind::Magnet => [208, 90, 90],
            MaterialKind::Steel => [121, 135, 148],
            MaterialKind::Copper => [217, 140, 63],
            MaterialKind::Air => [204, 204, 204],
        }
    }
}

// Generic 0.35 mm non-oriented electrical steel (typical shape, written for MagCraft).
const NO35: &[(f64, f64)] = &[
    (0.0, 0.0),
    (40.0, 0.40),
    (60.0, 0.70),
    (80.0, 0.95),
    (100.0, 1.08),
    (150.0, 1.20),
    (200.0, 1.27),
    (300.0, 1.34),
    (500.0, 1.41),
    (800.0, 1.46),
    (1500.0, 1.53),
    (3000.0, 1.61),
    (6000.0, 1.70),
    (10000.0, 1.77),
    (20000.0, 1.88),
    (50000.0, 2.02),
    (100000.0, 2.12),
    (200000.0, 2.25),
];
// Generic 0.50 mm non-oriented steel, a little softer at high field.
const NO50: &[(f64, f64)] = &[
    (0.0, 0.0),
    (50.0, 0.45),
    (80.0, 0.80),
    (120.0, 1.05),
    (180.0, 1.18),
    (250.0, 1.26),
    (400.0, 1.35),
    (700.0, 1.42),
    (1200.0, 1.49),
    (2500.0, 1.57),
    (5000.0, 1.66),
    (10000.0, 1.75),
    (20000.0, 1.85),
    (50000.0, 1.99),
    (100000.0, 2.09),
    (200000.0, 2.22),
];
// Generic cobalt-iron (high saturation).
const COFE: &[(f64, f64)] = &[
    (0.0, 0.0),
    (30.0, 0.50),
    (60.0, 1.20),
    (100.0, 1.60),
    (200.0, 1.85),
    (500.0, 2.02),
    (1000.0, 2.10),
    (3000.0, 2.20),
    (10000.0, 2.28),
    (30000.0, 2.36),
    (100000.0, 2.45),
    (200000.0, 2.57),
];

fn mk(name: &str, kind: MaterialKind, mu_r: f64, bh: &[(f64, f64)], br: f64, coef: f64, color: [u8; 3], note: &str) -> Material {
    Material { name: name.into(), kind, mu_r, bh: bh.to_vec(), br, br_temp_coef: coef, color, note: note.into() }
}

/// Built-in library (generic data written for this project, not vendor curves).
pub fn library() -> &'static [Material] {
    static LIB: OnceLock<Vec<Material>> = OnceLock::new();
    LIB.get_or_init(|| {
        use MaterialKind::*;
        vec![
            mk("Air", Air, 1.0, &[], 0.0, 0.0, [228, 233, 240], "Vacuum permeability"),
            mk("Copper", Copper, 1.0, &[], 0.0, 0.0, [217, 140, 63], "Winding conductor (non-magnetic)"),
            mk("Steel_NO35", Steel, 1.0, NO35, 0.0, 0.0, [121, 135, 148], "Generic 0.35 mm non-oriented steel"),
            mk("Steel_NO50", Steel, 1.0, NO50, 0.0, 0.0, [112, 128, 138], "Generic 0.50 mm non-oriented steel"),
            mk("CoFe_49", Steel, 1.0, COFE, 0.0, 0.0, [168, 160, 154], "Generic 49% cobalt-iron"),
            mk("Steel_linear", Steel, 2000.0, &[], 0.0, 0.0, [143, 152, 163], "Linear steel, mu_r = 2000"),
            mk("NdFeB_42", Magnet, 1.05, &[], 1.28, -0.12, [200, 68, 60], "Sintered NdFeB, 42 MGOe class"),
            mk("NdFeB_35", Magnet, 1.05, &[], 1.19, -0.12, [208, 97, 79], "Sintered NdFeB, 35 MGOe class"),
            mk("NdFeB_bonded", Magnet, 1.20, &[], 0.68, -0.13, [216, 122, 111], "Bonded NdFeB"),
            mk("Ferrite_Y30", Magnet, 1.10, &[], 0.39, -0.20, [154, 90, 176], "Hard ferrite, Y30 class"),
        ]
    })
}

/// Custom material (first) or library entry by name.
pub fn find_material<'a>(name: &str, custom: &'a [Material]) -> Result<&'a Material> {
    if let Some(m) = custom.iter().find(|m| m.name == name) {
        return Ok(m);
    }
    library().iter().find(|m| m.name == name).ok_or_else(|| Error(format!("unknown material '{name}'")))
}

pub fn material_names(kind: MaterialKind, custom: &[Material]) -> Vec<String> {
    let mut out: Vec<String> = library().iter().filter(|m| m.kind == kind).map(|m| m.name.clone()).collect();
    for m in custom {
        if m.kind == kind && !out.contains(&m.name) {
            out.push(m.name.clone());
        }
    }
    out
}

/// nu(|B|^2) and d nu / d |B|^2 of one material.
#[derive(Debug, Clone)]
pub struct Reluctivity {
    linear: bool,
    nu0: f64,
    spline: Option<Pchip>,
    bmax: f64,
    hmax: f64,
}

impl Default for Reluctivity {
    fn default() -> Self {
        Self { linear: true, nu0: 1.0 / MU0, spline: None, bmax: 0.0, hmax: 0.0 }
    }
}

impl Reluctivity {
    pub fn new(m: &Material) -> Result<Self> {
        let lin = |nu0: f64| Ok(Self { nu0, ..Default::default() });
        match m.kind {
            MaterialKind::Magnet => return lin(1.0 / (MU0 * m.mu_r)),
            MaterialKind::Steel => {}
            _ => return lin(1.0 / MU0),
        }
        if m.bh.len() < 3 {
            return lin(1.0 / (MU0 * m.mu_r.max(1e-9)));
        }
        let mut bh = m.bh.clone();
        bh.sort_by(|a, b| a.partial_cmp(b).unwrap_or(std::cmp::Ordering::Equal));
        let mut h: Vec<f64> = bh.iter().map(|p| p.0).collect();
        let mut b: Vec<f64> = bh.iter().map(|p| p.1).collect();
        if h[0] != 0.0 || b[0] != 0.0 {
            h.insert(0, 0.0);
            b.insert(0, 0.0);
        }
        for i in 1..h.len() {
            if !(h[i] > h[i - 1]) || !(b[i] > b[i - 1]) {
                return Err(Error(format!("B-H curve of {} must rise strictly", m.name)));
            }
        }
        let bofh = Pchip::new(h.clone(), b.clone())?;
        // dense samples (linear near zero, log spaced above), nu = H / B on B^2
        let mut hs = Vec::new();
        for i in 1..20 {
            hs.push(h[1] * i as f64 / 19.0);
        }
        let nlog = 400;
        let hl = *h.last().unwrap();
        for i in 1..nlog {
            hs.push(h[1] * (hl / h[1]).powf(i as f64 / (nlog - 1) as f64));
        }
        let mut x = vec![0.0];
        let mut y = vec![h[1] / b[1]];
        for &hv in &hs {
            let bv = bofh.eval(hv);
            let b2 = bv * bv;
            if b2 > x.last().unwrap() + 1e-12 {
                x.push(b2);
                y.push(hv / bv);
            }
        }
        let bmax = x.last().unwrap().sqrt();
        Ok(Self { linear: false, nu0: 1.0 / MU0, spline: Some(Pchip::new(x, y)?), bmax, hmax: *hs.last().unwrap() })
    }

    pub fn linear(&self) -> bool {
        self.linear
    }

    #[inline]
    pub fn nu(&self, b2: f64) -> f64 {
        match &self.spline {
            None => self.nu0,
            Some(s) => {
                if b2 <= self.bmax * self.bmax {
                    s.eval(b2)
                } else {
                    // beyond the table: H = Hmax + (B - Bmax) / mu0
                    let b = b2.sqrt();
                    (self.hmax + (b - self.bmax) / MU0) / b
                }
            }
        }
    }

    #[inline]
    pub fn dnu_db2(&self, b2: f64) -> f64 {
        match &self.spline {
            None => 0.0,
            Some(s) => {
                if b2 <= self.bmax * self.bmax {
                    s.deriv(b2)
                } else {
                    let b = b2.sqrt();
                    let c = self.hmax - self.bmax / MU0;
                    (-c / (b * b)) / (2.0 * b)
                }
            }
        }
    }

    /// B-H curve sample for plots: H at a given B
    pub fn h_of_b(&self, b: f64) -> f64 {
        self.nu(b * b) * b
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn steel_rises() {
        let r = Reluctivity::new(find_material("Steel_NO35", &[]).unwrap()).unwrap();
        let mut prev = 0.0;
        let mut b = 0.05;
        while b < 2.6 {
            let h = r.nu(b * b) * b;
            assert!(h > prev);
            prev = h;
            b += 0.05;
        }
        let (b2, d) = (1.6f64 * 1.6, 1e-6);
        let fd = (r.nu(b2 + d) - r.nu(b2 - d)) / (2.0 * d);
        assert!((fd - r.dnu_db2(b2)).abs() < 1e-3 * r.dnu_db2(b2).abs() + 1e-6);
    }
}
