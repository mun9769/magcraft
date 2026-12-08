//! Shape-preserving piecewise cubic Hermite interpolation (Fritsch-Carlson slopes).
use crate::{Error, Result};

#[derive(Debug, Clone, Default)]
pub struct Pchip {
    x: Vec<f64>,
    y: Vec<f64>,
    d: Vec<f64>,
}

fn sign(v: f64) -> i32 {
    (v > 0.0) as i32 - (v < 0.0) as i32
}

/// Three-point end slope, limited so the curve keeps the data's shape.
fn end_slope(h0: f64, h1: f64, m0: f64, m1: f64) -> f64 {
    let d = ((2.0 * h0 + h1) * m0 - h0 * m1) / (h0 + h1);
    if sign(d) != sign(m0) {
        return 0.0;
    }
    if sign(m0) != sign(m1) && d.abs() > 3.0 * m0.abs() {
        return 3.0 * m0;
    }
    d
}

impl Pchip {
    pub fn new(x: Vec<f64>, y: Vec<f64>) -> Result<Self> {
        let n = x.len();
        if n < 2 || y.len() != n {
            return Err(Error("pchip: need at least two points".into()));
        }
        if x.windows(2).any(|w| !(w[1] > w[0])) {
            return Err(Error("pchip: x must rise strictly".into()));
        }
        let h: Vec<f64> = x.windows(2).map(|w| w[1] - w[0]).collect();
        let m: Vec<f64> = (0..n - 1).map(|i| (y[i + 1] - y[i]) / h[i]).collect();
        let mut d = vec![0.0; n];
        if n == 2 {
            d[0] = m[0];
            d[1] = m[0];
            return Ok(Self { x, y, d });
        }
        for k in 1..n - 1 {
            if m[k - 1] == 0.0 || m[k] == 0.0 || sign(m[k - 1]) != sign(m[k]) {
                continue;
            }
            let w1 = 2.0 * h[k] + h[k - 1];
            let w2 = h[k] + 2.0 * h[k - 1];
            d[k] = (w1 + w2) / (w1 / m[k - 1] + w2 / m[k]);
        }
        d[0] = end_slope(h[0], h[1], m[0], m[1]);
        d[n - 1] = end_slope(h[n - 2], h[n - 3], m[n - 2], m[n - 3]);
        Ok(Self { x, y, d })
    }

    fn segment(&self, v: f64) -> usize {
        // index k with x[k] <= v < x[k+1], limited to the inner segments
        let n = self.x.len();
        let inner = &self.x[1..n - 1];
        inner.partition_point(|&a| a <= v)
    }

    pub fn eval(&self, v: f64) -> f64 {
        let n = self.x.len();
        if v <= self.x[0] {
            return self.y[0] + self.d[0] * (v - self.x[0]);
        }
        if v >= self.x[n - 1] {
            return self.y[n - 1] + self.d[n - 1] * (v - self.x[n - 1]);
        }
        let k = self.segment(v);
        let h = self.x[k + 1] - self.x[k];
        let t = (v - self.x[k]) / h;
        let t2 = t * t;
        let t3 = t2 * t;
        (2.0 * t3 - 3.0 * t2 + 1.0) * self.y[k]
            + (t3 - 2.0 * t2 + t) * h * self.d[k]
            + (-2.0 * t3 + 3.0 * t2) * self.y[k + 1]
            + (t3 - t2) * h * self.d[k + 1]
    }

    pub fn deriv(&self, v: f64) -> f64 {
        let n = self.x.len();
        if v <= self.x[0] {
            return self.d[0];
        }
        if v >= self.x[n - 1] {
            return self.d[n - 1];
        }
        let k = self.segment(v);
        let h = self.x[k + 1] - self.x[k];
        let t = (v - self.x[k]) / h;
        let t2 = t * t;
        ((6.0 * t2 - 6.0 * t) * self.y[k] + (6.0 * t - 6.0 * t2) * self.y[k + 1]) / h
            + (3.0 * t2 - 4.0 * t + 1.0) * self.d[k]
            + (3.0 * t2 - 2.0 * t) * self.d[k + 1]
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn pchip_basics() {
        let p = Pchip::new(vec![0., 1., 2., 3.], vec![0., 1., 1.5, 1.6]).unwrap();
        assert!((p.eval(1.0) - 1.0).abs() < 1e-12 && (p.eval(2.0) - 1.5).abs() < 1e-12);
        let mut prev = -1.0;
        for i in 0..=300 {
            let v = p.eval(i as f64 / 100.0);
            assert!(v >= prev - 1e-12, "monotone");
            prev = v;
        }
        let (h, x) = (1e-6, 1.37);
        assert!(((p.eval(x + h) - p.eval(x - h)) / (2.0 * h) - p.deriv(x)).abs() < 1e-6);
    }
}
