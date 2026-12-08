//! Three-phase double-layer winding from the star of slots, winding factor, sector symmetry.
use crate::{Error, Result, PI};

/// One coil side: slot index, layer (0 = go side / nearer the gap, 1 = return side), phase 0..2, sign +-1.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct CoilSide {
    pub slot: usize,
    pub layer: usize,
    pub phase: usize,
    pub sign: i32,
}

// phase belts in order of electrical slot angle: A+, C-, B+, A-, C+, B-
const BELT_PHASE: [usize; 6] = [0, 2, 1, 0, 2, 1];
const BELT_SIGN: [i32; 6] = [1, -1, 1, -1, 1, -1];

#[derive(Clone, Copy, Default)]
struct C(f64, f64);
impl C {
    fn polar(a: f64) -> C {
        C(a.cos(), a.sin())
    }
    fn add(self, o: C) -> C {
        C(self.0 + o.0, self.1 + o.1)
    }
    fn sub(self, o: C) -> C {
        C(self.0 - o.0, self.1 - o.1)
    }
    fn mul(self, o: C) -> C {
        C(self.0 * o.0 - self.1 * o.1, self.0 * o.1 + self.1 * o.0)
    }
    fn scale(self, s: f64) -> C {
        C(self.0 * s, self.1 * s)
    }
    fn abs(self) -> f64 {
        self.0.hypot(self.1)
    }
}

pub fn winding_layout(slots: i32, pole_pairs: i32, coil_pitch: i32) -> Result<Vec<CoilSide>> {
    if slots < 3 || slots % 3 != 0 {
        return Err(Error("the number of slots must be a multiple of 3".into()));
    }
    if pole_pairs < 1 {
        return Err(Error("at least two poles are needed".into()));
    }
    if coil_pitch < 1 || coil_pitch >= slots {
        return Err(Error("coil pitch must be between 1 and slots - 1".into()));
    }
    let mut sides = Vec::with_capacity(2 * slots as usize);
    for k in 0..slots {
        let angle = (k as f64 * pole_pairs as f64 * 360.0 / slots as f64) % 360.0;
        let belt = (((angle + 30.0) % 360.0) / 60.0) as usize % 6;
        sides.push(CoilSide { slot: k as usize, layer: 0, phase: BELT_PHASE[belt], sign: BELT_SIGN[belt] });
        sides.push(CoilSide {
            slot: ((k + coil_pitch) % slots) as usize,
            layer: 1,
            phase: BELT_PHASE[belt],
            sign: -BELT_SIGN[belt],
        });
    }
    // balance: every phase must have the same number of sides and the phasor sums must be
    // 120 deg apart with equal size
    let mut sum = [C::default(); 3];
    let mut count = [0; 3];
    for s in &sides {
        sum[s.phase] =
            sum[s.phase].add(C::polar(pole_pairs as f64 * 2.0 * PI * s.slot as f64 / slots as f64).scale(s.sign as f64));
        count[s.phase] += 1;
    }
    let mut ok = count[0] == count[1] && count[1] == count[2] && sum[0].abs() > 1e-6 * slots as f64;
    if ok {
        // B's axis is 120 deg (electrical) ahead of A's, C's 240 deg: the field of positive
        // sequence currents turns towards +theta
        let rot_b = sum[1].mul(C::polar(-2.0 * PI / 3.0));
        let rot_c = sum[2].mul(C::polar(2.0 * PI / 3.0));
        let tol = 1e-6 * sum[0].abs();
        ok = rot_b.sub(sum[0]).abs() < tol && rot_c.sub(sum[0]).abs() < tol;
    }
    if !ok {
        return Err(Error(format!("{} slots / {} poles gives an unbalanced three-phase winding", slots, 2 * pole_pairs)));
    }
    Ok(sides)
}

/// Winding factor of harmonic `harmonic` (1 = fundamental); 0 when the layout is invalid.
pub fn winding_factor_h(slots: i32, pole_pairs: i32, coil_pitch: i32, harmonic: i32) -> f64 {
    let Ok(sides) = winding_layout(slots, pole_pairs, coil_pitch) else { return 0.0 };
    let mut z = C::default();
    let mut n = 0;
    for s in sides.iter().filter(|s| s.phase == 0) {
        z = z.add(
            C::polar(harmonic as f64 * pole_pairs as f64 * 2.0 * PI * s.slot as f64 / slots as f64).scale(s.sign as f64),
        );
        n += 1;
    }
    z.abs() / n as f64
}

pub fn winding_factor(slots: i32, pole_pairs: i32, coil_pitch: i32) -> f64 {
    winding_factor_h(slots, pole_pairs, coil_pitch, 1)
}

fn gcd(a: i32, b: i32) -> i32 {
    if b == 0 {
        a.abs()
    } else {
        gcd(b, a % b)
    }
}

/// (number of sector copies in 360 deg, antiperiodic sides)
pub fn sector_symmetry(slots: i32, pole_pairs: i32) -> (i32, bool) {
    let t = gcd(slots, pole_pairs).max(1);
    if (slots / t) % 2 == 0 {
        (2 * t, true)
    } else {
        (t, false)
    }
}

pub fn phase_name(ph: usize) -> &'static str {
    ["A", "B", "C"][ph.min(2)]
}

#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn factors() {
        assert!((winding_factor(48, 4, 5) - 0.9330).abs() < 1e-3);
        assert!((winding_factor(12, 5, 1) - 0.9330).abs() < 1e-3);
        assert!((winding_factor(36, 3, 6) - 0.9659).abs() < 1e-3);
        assert_eq!(sector_symmetry(48, 4), (8, true));
        assert_eq!(sector_symmetry(12, 5), (2, true));
        assert!(winding_layout(12, 6, 1).is_err());
    }
}
