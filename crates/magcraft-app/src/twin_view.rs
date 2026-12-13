//! Results > Twin Builder: a block diagram sheet (magcraft_core::twin) in the manner of Ansys Twin
//! Builder's schematic. Left: the block library (click adds a block). Middle: the sheet - drag
//! blocks, drag from a pin to a pin to wire, double-click a block for its parameters, R rotates,
//! Del deletes, Ctrl+Z undoes, Ctrl+D duplicates, the wheel zooms, right-drag pans. Scope blocks
//! draw their signals on the sheet while the simulation runs; double-click one for the large view.
use std::collections::{BTreeSet, HashMap};
use std::sync::atomic::Ordering;
use std::sync::Arc;
use std::thread::JoinHandle;

use eframe::egui::{self, pos2, vec2, Align2, Color32, FontId, Key, Pos2, Rect, RichText, ScrollArea, Sense, Shape, Stroke, StrokeKind, Ui, Vec2};
use egui_plot::{Legend, Line, Plot, PlotPoints};
use magcraft_core::twin::{self, Block, PinKind, Run, RunData, ScopeData, Sheet, Side, Wire};
use magcraft_core::{FluxModel, SweepResult};

use crate::app::App;
use crate::icons::Icon;
use crate::theme::{with_alpha, Palette};
use crate::widgets as w;

struct EditDialog {
    id: u32,
    name: String,
    values: Vec<String>,
    problem: String,
}

#[derive(PartialEq)]
enum Drag {
    None,
    Move,
    Wire((u32, usize)),
    Pan,
    Band(Pos2),
}

pub struct TwinState {
    sheet: Sheet,
    undo: Vec<String>,
    zoom: f32,
    off: Vec2,
    fit: bool,
    /// the view still is the automatic fit: fitted again when the sheet area changes size
    auto_fit: Option<Vec2>,
    selected: BTreeSet<u32>,
    sel_wire: Option<usize>,
    drag: Drag,
    moved: Vec2,
    edit: Option<EditDialog>,
    full: Option<u32>,
    run: Option<Arc<Run>>,
    job: Option<JoinHandle<()>>,
    ranges: HashMap<u32, (usize, f64, f64)>,
    status: String,
    status_err: bool,
    stop_text: String,
    step_text: String,
    /// stop time of the run shown
    run_stop: f64,
    /// example to load and run on the next frame (screenshots: page "twin:3")
    pub auto: Option<usize>,
}

impl Default for TwinState {
    fn default() -> Self {
        let sheet = Sheet::default();
        Self {
            stop_text: short(sheet.stop),
            step_text: short(sheet.step),
            sheet,
            undo: vec![],
            zoom: 1.0,
            off: vec2(20.0, 20.0),
            fit: false,
            auto_fit: None,
            selected: BTreeSet::new(),
            sel_wire: None,
            drag: Drag::None,
            moved: Vec2::ZERO,
            edit: None,
            full: None,
            run: None,
            job: None,
            ranges: HashMap::new(),
            status: String::new(),
            status_err: false,
            run_stop: 0.0,
            auto: None,
        }
    }
}

impl TwinState {
    pub fn busy(&self) -> bool {
        self.job.is_some() || self.auto.is_some()
    }
    fn push_undo(&mut self) {
        self.undo.push(self.sheet.to_text());
        if self.undo.len() > 100 {
            self.undo.remove(0);
        }
    }
    fn loaded(&mut self) {
        self.selected.clear();
        self.sel_wire = None;
        self.full = None;
        self.run = None;
        self.ranges.clear();
        self.stop_text = short(self.sheet.stop);
        self.step_text = short(self.sheet.step);
        self.fit = true;
        self.status.clear();
        self.status_err = false;
    }
    fn say(&mut self, text: impl Into<String>, err: bool) {
        self.status = text.into();
        self.status_err = err;
    }
}

const TRACE: [Color32; 6] = [
    Color32::from_rgb(0x1f, 0x6f, 0xc4),
    Color32::from_rgb(0xd6, 0x45, 0x2b),
    Color32::from_rgb(0x2a, 0x9d, 0x4b),
    Color32::from_rgb(0x8e, 0x44, 0xad),
    Color32::from_rgb(0xb7, 0x79, 0x1f),
    Color32::from_rgb(0x12, 0x8f, 0x8f),
];
const SIGNAL: Color32 = Color32::from_rgb(0x2a, 0x6f, 0xbb);
const SELECT: Color32 = Color32::from_rgb(0xf0, 0x8a, 0x00);

fn short(v: f64) -> String {
    let plain = format!("{v}");
    let a = v.abs();
    if a != 0.0 && !(1e-3..1e5).contains(&a) {
        let e = format!("{v:e}");
        return if e.len() <= 9 { e } else { format!("{v:.3e}") };
    }
    if plain.len() <= 7 {
        return plain;
    }
    let digits = (3 - a.log10().floor() as i32).clamp(0, 6) as usize;
    let t = format!("{v:.digits$}");
    if t.contains('.') {
        t.trim_end_matches('0').trim_end_matches('.').to_string()
    } else {
        t
    }
}

fn dir(s: Side) -> Vec2 {
    match s {
        Side::Left => vec2(-1.0, 0.0),
        Side::Right => vec2(1.0, 0.0),
        Side::Top => vec2(0.0, -1.0),
        Side::Bottom => vec2(0.0, 1.0),
    }
}

/// Sheet coordinates of a wire's corners.
fn route(sheet: &Sheet, w: &Wire) -> Vec<Pos2> {
    let (Some(a), Some(b)) = (sheet.find(w.from.0), sheet.find(w.to.0)) else { return vec![] };
    let f = |q: (i32, i32)| pos2(q.0 as f32, q.1 as f32);
    let (p1, p2) = (f(twin::pin_position(a, w.from.1)), f(twin::pin_position(b, w.to.1)));
    let (d1, d2) = (dir(twin::pin_side(a, w.from.1)), dir(twin::pin_side(b, w.to.1)));
    let (s1, s2) = (p1 + d1 * 10.0, p2 + d2 * 10.0);
    let mut pts = vec![p1, s1];
    let (h1, h2) = (d1.x != 0.0, d2.x != 0.0);
    // wires into neighbouring pins of a block turn in lanes of their own
    let side = twin::pin_side(b, w.to.1);
    let lane = (0..w.to.1).filter(|k| twin::pin_side(b, *k) == side).count() as f32;
    if h1 && h2 {
        let facing = (d1.x > 0.0 && d2.x < 0.0 && s2.x >= s1.x) || (d1.x < 0.0 && d2.x > 0.0 && s2.x <= s1.x);
        let mut mx = if facing { (s1.x + s2.x) / 2.0 } else if d1.x > 0.0 { s1.x.max(s2.x) } else { s1.x.min(s2.x) };
        if facing && (s2.x - s1.x).abs() > 20.0 * (lane + 1.0) && s1.y != s2.y {
            mx = (mx / 10.0).round() * 10.0 + if s2.y < s1.y { 10.0 } else { -10.0 } * lane * d1.x.signum();
            mx = mx.clamp(s1.x.min(s2.x), s1.x.max(s2.x));
        }
        pts.push(pos2(mx, s1.y));
        pts.push(pos2(mx, s2.y));
    } else if !h1 && !h2 {
        let facing = (d1.y > 0.0 && d2.y < 0.0 && s2.y >= s1.y) || (d1.y < 0.0 && d2.y > 0.0 && s2.y <= s1.y);
        let my = if facing { (s1.y + s2.y) / 2.0 } else if d1.y > 0.0 { s1.y.max(s2.y) } else { s1.y.min(s2.y) };
        pts.push(pos2(s1.x, my));
        pts.push(pos2(s2.x, my));
    } else if h1 {
        pts.push(pos2(s2.x, s1.y));
    } else {
        pts.push(pos2(s1.x, s2.y));
    }
    pts.push(s2);
    pts.push(p2);
    pts
}

fn is_symbol(t: &str) -> bool {
    matches!(t, "R" | "L" | "C" | "E" | "I" | "VM" | "AM" | "EC" | "D" | "IGBT" | "S" | "GND")
}

fn glyph(s: &Sheet, b: &Block) -> String {
    let v = |n: &str| s.get(b, n);
    match b.ty.as_str() {
        "CONST" => v("CONST"),
        "GAIN" => v("KP"),
        "INTG" => if v("KI") == "1" { "1 / s".into() } else { format!("{} / s", v("KI")) },
        "DIFF" => if v("KD") == "1" { "s".into() } else { format!("{} s", v("KD")) },
        "GS" => format!("({})\n\u{2014}\u{2014}\u{2014}\n({})", v("NUM"), v("DEN")),
        "PI" => "PI".into(),
        "SUM" => "\u{03a3}".into(),
        "MUL" => "\u{00d7}".into(),
        "NEG" => "\u{2212}1".into(),
        "COMP" => format!("\u{2265} {}", v("THRES")),
        "MAX" => "max".into(),
        "MIN" => "min".into(),
        "FCT" => v("FCT"),
        "SAH" => "S&H".into(),
        "UNITDELAY" => "1 / z".into(),
        "TIME" => "t".into(),
        "ABC2DQ" => "abc\n\u{2193}\ndq".into(),
        "DQ2ABC" => "dq\n\u{2193}\nabc".into(),
        "SYMP" => "PM\nsync.".into(),
        "FEMOTOR" => "This\ndesign".into(),
        "DCMP" => "DC".into(),
        "INV3" => "3~\nbridge".into(),
        _ => String::new(),
    }
}

fn main_value(s: &Sheet, b: &Block) -> String {
    match b.ty.as_str() {
        "R" => s.get(b, "R"),
        "L" => s.get(b, "L"),
        "C" => s.get(b, "C"),
        "I" => s.get(b, "IS"),
        "E" => if s.get(b, "Type") == "Sine" { format!("{} sin {} Hz", s.get(b, "AMPL"), s.get(b, "FREQ")) } else { s.get(b, "EMF") },
        _ => String::new(),
    }
}

/// View transform of the sheet.
#[derive(Clone, Copy)]
struct View {
    origin: Pos2,
    zoom: f32,
}

impl View {
    fn at(&self, p: Pos2) -> Pos2 {
        self.origin + p.to_vec2() * self.zoom
    }
    fn xy(&self, x: i32, y: i32) -> Pos2 {
        self.at(pos2(x as f32, y as f32))
    }
    fn rect(&self, b: &Block) -> Rect {
        let (bw, bh) = twin::size_of(b);
        Rect::from_min_size(self.xy(b.x, b.y), vec2(bw as f32, bh as f32) * self.zoom)
    }
}

fn pin_at(sheet: &Sheet, v: View, p: Pos2) -> Option<(u32, usize)> {
    let r = (7.0 * v.zoom).max(7.0);
    let mut best: Option<((u32, usize), f32)> = None;
    for b in &sheet.blocks {
        for k in 0..twin::pins_of(b).len() {
            let q = twin::pin_position(b, k);
            let d = v.xy(q.0, q.1).distance(p);
            if d <= r && best.is_none_or(|x| d < x.1) {
                best = Some(((b.id, k), d));
            }
        }
    }
    best.map(|x| x.0)
}

fn block_at(sheet: &Sheet, v: View, p: Pos2) -> Option<u32> {
    sheet.blocks.iter().rev().find(|b| v.rect(b).contains(p)).map(|b| b.id)
}

fn wire_at(sheet: &Sheet, v: View, p: Pos2) -> Option<usize> {
    for (k, wire) in sheet.wires.iter().enumerate().rev() {
        let pts = route(sheet, wire);
        for seg in pts.windows(2) {
            let (a, b) = (v.at(seg[0]), v.at(seg[1]));
            let ab = b - a;
            let t = if ab.length_sq() > 0.0 { ((p - a).dot(ab) / ab.length_sq()).clamp(0.0, 1.0) } else { 0.0 };
            if (a + ab * t).distance(p) <= 5.0 {
                return Some(k);
            }
        }
    }
    None
}

/// The symbol of a circuit element in its own unrotated frame (origin at the centre).
fn draw_symbol(painter: &egui::Painter, b: &Block, centre: Pos2, zoom: f32, bw: f32, bh: f32, ink: Color32) {
    let (sn, cs) = match b.rot % 4 {
        0 => (0.0, 1.0),
        1 => (1.0, 0.0),
        2 => (0.0, -1.0),
        _ => (-1.0, 0.0),
    };
    let tf = |x: f32, y: f32| centre + vec2(x * cs - y * sn, x * sn + y * cs) * zoom;
    let st = Stroke::new(1.5 * zoom.clamp(0.7, 1.6), ink);
    let line = |x1: f32, y1: f32, x2: f32, y2: f32| painter.line_segment([tf(x1, y1), tf(x2, y2)], st);
    let poly = |pts: &[(f32, f32)], closed: bool| {
        let v: Vec<Pos2> = pts.iter().map(|q| tf(q.0, q.1)).collect();
        painter.add(if closed { Shape::closed_line(v, st) } else { Shape::line(v, st) });
    };
    let lead = |a: f32, c: f32| {
        line(-bw / 2.0, 0.0, a, 0.0);
        line(c, 0.0, bw / 2.0, 0.0);
    };
    let circle = |r: f32| painter.circle_stroke(centre, r * zoom, st);
    match b.ty.as_str() {
        "R" => {
            lead(-16.0, 16.0);
            poly(&[(-16.0, -6.0), (16.0, -6.0), (16.0, 6.0), (-16.0, 6.0)], true);
        }
        "L" => {
            lead(-18.0, 18.0);
            for k in 0..3 {
                let cx = -12.0 + 12.0 * k as f32;
                let arc: Vec<(f32, f32)> = (0..=10).map(|j| (cx - 6.0 * (std::f32::consts::PI * j as f32 / 10.0).cos(), -6.0 * (std::f32::consts::PI * j as f32 / 10.0).sin())).collect();
                poly(&arc, false);
            }
        }
        "C" => {
            lead(-3.0, 3.0);
            line(-3.0, -11.0, -3.0, 11.0);
            line(3.0, -11.0, 3.0, 11.0);
        }
        "E" | "I" | "VM" | "AM" => {
            lead(-13.0, 13.0);
            circle(13.0);
            if b.ty == "E" {
                line(-9.0, 0.0, -3.0, 0.0);
                line(-6.0, -3.0, -6.0, 3.0);
                line(4.0, -3.0, 4.0, 3.0);
            } else if b.ty == "I" {
                line(-7.0, 0.0, 7.0, 0.0);
                poly(&[(3.0, -4.0), (7.0, 0.0), (3.0, 4.0)], false);
            }
        }
        "EC" => {
            lead(-13.0, 13.0);
            poly(&[(-13.0, 0.0), (0.0, -13.0), (13.0, 0.0), (0.0, 13.0)], true);
            line(-9.0, 0.0, -3.0, 0.0);
            line(-6.0, -3.0, -6.0, 3.0);
            line(4.0, -3.0, 4.0, 3.0);
        }
        "D" | "IGBT" => {
            lead(-8.0, 8.0);
            poly(&[(-8.0, -9.0), (-8.0, 9.0), (8.0, 0.0)], true);
            line(8.0, -9.0, 8.0, 9.0);
            if b.ty == "IGBT" {
                line(0.0, -bh / 2.0, 0.0, -5.0);
                line(-5.0, -13.0, 5.0, -13.0);
            }
        }
        "S" => {
            lead(-12.0, 12.0);
            line(-12.0, 0.0, 10.0, -10.0);
            line(0.0, -bh / 2.0, 0.0, -6.0);
        }
        "GND" => {
            line(0.0, -bh / 2.0, 0.0, -2.0);
            line(-12.0, -2.0, 12.0, -2.0);
            line(-8.0, 3.0, 8.0, 3.0);
            line(-4.0, 8.0, 4.0, 8.0);
        }
        _ => {}
    }
}

fn draw_wave(painter: &egui::Painter, t: &str, r: Rect, zoom: f32) {
    let (x, wd, y, a) = (r.left() + r.width() * 0.2, r.width() * 0.6, r.center().y, r.height() * 0.26);
    let p: Vec<(f32, f32)> = match t {
        "SINE" => (0..=24).map(|k| (k as f32 / 24.0, -(std::f32::consts::TAU * k as f32 / 24.0).sin())).collect(),
        "PULSE" => vec![(0.0, 1.0), (0.0, -1.0), (0.25, -1.0), (0.25, 1.0), (0.5, 1.0), (0.5, -1.0), (0.75, -1.0), (0.75, 1.0), (1.0, 1.0)],
        "TRIANG" => vec![(0.0, 0.0), (0.125, -1.0), (0.375, 1.0), (0.625, -1.0), (0.875, 1.0), (1.0, 0.0)],
        "SAWTOOTH" => vec![(0.0, 1.0), (0.5, -1.0), (0.5, 1.0), (1.0, -1.0), (1.0, 1.0)],
        "STEP" => vec![(0.0, 1.0), (0.5, 1.0), (0.5, -1.0), (1.0, -1.0)],
        "LIMIT" => vec![(0.0, 1.0), (0.33, 1.0), (0.67, -1.0), (1.0, -1.0)],
        "TPH" => vec![(0.0, 1.0), (0.67, 1.0), (0.67, -1.0), (1.0, -1.0), (0.33, -1.0), (0.33, 1.0)],
        _ => vec![],
    };
    if p.len() > 1 {
        painter.add(Shape::line(p.iter().map(|q| pos2(x + wd * q.0, y + a * q.1)).collect(), Stroke::new(1.6 * zoom.max(0.7), SIGNAL)));
    }
}

/// A scope drawn with the painter: the envelope of each signal per pixel column.
fn draw_scope(painter: &egui::Painter, pal: &Palette, r: Rect, k: f32, title: &str, data: Option<(&RunData, &ScopeData)>, range: &mut (usize, f64, f64), stop: f64) {
    painter.rect_filled(r, 0.0, if pal.light { Color32::WHITE } else { pal.card });
    let plot = Rect::from_min_max(r.min + vec2(46.0, 24.0) * k, r.max - vec2(10.0, 20.0) * k);
    let small = FontId::proportional((9.5 * k).max(7.0));
    painter.text(r.min + vec2(6.0, 4.0) * k, Align2::LEFT_TOP, title, FontId::proportional((11.0 * k).max(8.0)), pal.text);
    let grid = Stroke::new(1.0, with_alpha(pal.muted, 0.22));
    for j in 1..4 {
        let y = plot.top() + plot.height() * j as f32 / 4.0;
        painter.line_segment([pos2(plot.left(), y), pos2(plot.right(), y)], grid);
    }
    for j in 1..5 {
        let x = plot.left() + plot.width() * j as f32 / 5.0;
        painter.line_segment([pos2(x, plot.top()), pos2(x, plot.bottom())], grid);
    }
    painter.rect_stroke(plot, 0.0, Stroke::new(1.0, with_alpha(pal.muted, 0.6)), StrokeKind::Inside);
    let Some((d, sc)) = data.filter(|(d, sc)| d.time.len() > 1 && !sc.y.is_empty()) else {
        let text = if data.is_some_and(|(_, sc)| sc.y.is_empty()) { "No input is wired" } else { "Run to see the signals" };
        painter.text(plot.center(), Align2::CENTER_CENTER, text, FontId::proportional((10.0 * k).max(8.0)), pal.muted);
        return;
    };
    let count = sc.y.iter().map(|c| c.len()).min().unwrap_or(0).min(d.time.len());
    if count < 2 {
        return;
    }
    for ch in &sc.y {
        for v in &ch[range.0.min(count)..count] {
            if range.0 == 0 && range.1 == 0.0 && range.2 == 0.0 {
                range.1 = *v;
                range.2 = *v;
            }
            range.1 = range.1.min(*v);
            range.2 = range.2.max(*v);
        }
    }
    range.0 = count;
    let (mut lo, mut hi) = (range.1, range.2);
    if !(hi - lo > 1e-12 * hi.abs().max(1.0)) {
        lo -= 1.0;
        hi += 1.0;
    }
    let pad = 0.06 * (hi - lo);
    lo -= pad;
    hi += pad;
    let dt = d.time[1] - d.time[0];
    let cols = (plot.width() as usize).max(2);
    let yof = |v: f64| plot.bottom() - ((v - lo) / (hi - lo)) as f32 * plot.height();
    let clip = painter.with_clip_rect(plot.intersect(painter.clip_rect()));
    for (c, y) in sc.y.iter().enumerate() {
        let mut pts = Vec::with_capacity(cols * 4);
        for col in 0..cols {
            let (ta, tb) = (stop * col as f64 / cols as f64, stop * (col + 1) as f64 / cols as f64);
            let i0 = (ta / dt).floor().max(0.0) as usize;
            if i0 >= count {
                break;
            }
            let i1 = ((tb / dt).ceil() as usize).max(i0 + 1).min(count);
            let x = plot.left() + col as f32 + 0.5;
            pts.push(pos2(x, yof(y[i0])));
            if i1 - i0 > 2 {
                let (mut mn, mut mx) = (y[i0], y[i0]);
                for v in &y[i0..i1] {
                    mn = mn.min(*v);
                    mx = mx.max(*v);
                }
                pts.push(pos2(x, yof(mx)));
                pts.push(pos2(x, yof(mn)));
            }
            pts.push(pos2(x, yof(y[i1 - 1])));
        }
        if pts.len() > 1 {
            clip.add(Shape::line(pts, Stroke::new(1.2 * k.max(1.0), TRACE[c % 6])));
        }
    }
    painter.text(pos2(plot.left() - 3.0 * k, plot.top()), Align2::RIGHT_TOP, short(hi), small.clone(), pal.muted);
    painter.text(pos2(plot.left() - 3.0 * k, plot.bottom()), Align2::RIGHT_BOTTOM, short(lo), small.clone(), pal.muted);
    painter.text(pos2(plot.left(), plot.bottom() + 2.0 * k), Align2::LEFT_TOP, "0 s", small.clone(), pal.muted);
    painter.text(pos2(plot.right(), plot.bottom() + 2.0 * k), Align2::RIGHT_TOP, format!("{} s", short(stop)), small.clone(), pal.muted);
    let mut lx = plot.right() - 2.0 * k;
    for (c, label) in sc.labels.iter().enumerate().rev() {
        let rect = painter.text(pos2(lx, r.top() + 6.0 * k), Align2::RIGHT_TOP, label, small.clone(), TRACE[c % 6]);
        lx = rect.left() - 8.0 * k;
        if lx < r.left() + 90.0 * k {
            break;
        }
    }
}

/// At most about `max` points: each bucket gives its lowest and highest value.
fn decimate(t: &[f64], y: &[f64], max: usize) -> Vec<[f64; 2]> {
    let n = t.len().min(y.len());
    if n <= max {
        return (0..n).map(|k| [t[k], y[k]]).collect();
    }
    let per = n.div_ceil(max / 2);
    let mut out = Vec::with_capacity(max + 2);
    let mut k = 0;
    while k < n {
        let end = (k + per).min(n);
        let (mut lo, mut hi) = (k, k);
        for j in k..end {
            if y[j] < y[lo] {
                lo = j;
            }
            if y[j] > y[hi] {
                hi = j;
            }
        }
        out.push([t[lo.min(hi)], y[lo.min(hi)]]);
        if lo != hi {
            out.push([t[lo.max(hi)], y[lo.max(hi)]]);
        }
        k = end;
    }
    out
}

impl App {
    fn twin_start(&mut self, res: &Arc<SweepResult>, vi: usize, ctx: &egui::Context) {
        let t = &mut self.twin;
        if t.job.is_some() {
            return;
        }
        match (twin::evaluate(&t.stop_text), twin::evaluate(&t.step_text)) {
            (Ok(a), Ok(b)) => {
                t.sheet.stop = a;
                t.sheet.step = b;
            }
            (Err(e), _) | (_, Err(e)) => {
                t.say(e.to_string(), true);
                return;
            }
        }
        let motor = if t.sheet.blocks.iter().any(|b| b.ty == "FEMOTOR") {
            match FluxModel::new(res, vi, 0.0) {
                Ok(m) => Some(m),
                Err(e) => {
                    t.say(e.to_string(), true);
                    return;
                }
            }
        } else {
            None
        };
        let run = Arc::new(Run::default());
        t.run = Some(run.clone());
        t.ranges.clear();
        t.run_stop = t.sheet.stop;
        t.say("Running...", false);
        let sheet = t.sheet.clone();
        let c = ctx.clone();
        t.job = Some(std::thread::spawn(move || {
            twin::simulate(&sheet, motor.as_ref(), &run);
            c.request_repaint();
        }));
    }

    fn twin_poll(&mut self, ctx: &egui::Context) {
        let t = &mut self.twin;
        let Some(job) = &t.job else { return };
        if !job.is_finished() {
            ctx.request_repaint_after(std::time::Duration::from_millis(33));
            return;
        }
        let _ = t.job.take().unwrap().join();
        let Some(run) = &t.run else { return };
        let d = run.data.lock().unwrap();
        let (text, err) = if d.error.is_empty() {
            let mut s = format!("Finished: {} steps in {:.3} s ({:.1} million steps/s)", d.steps, d.seconds, if d.seconds > 0.0 { d.steps as f64 / d.seconds / 1e6 } else { 0.0 });
            for wn in &d.warnings {
                s += &format!("   \u{26a0} {wn}");
            }
            (s, false)
        } else {
            (format!("Not solved: {}", d.error), true)
        };
        drop(d);
        t.say(text, err);
    }

    fn twin_load_example(&mut self, k: usize, res: &Arc<SweepResult>, vi: usize) {
        let motor = if k == 5 { FluxModel::new(res, vi, 0.0).ok() } else { None };
        match twin::example(k, motor.as_ref()) {
            Ok(s) => {
                self.twin.push_undo();
                self.twin.sheet = s;
                self.twin.loaded();
                self.twin.say(format!("{}  Press Run.", twin::EXAMPLES[k].1), false);
            }
            Err(e) => self.twin.say(e.to_string(), true),
        }
    }

    pub fn tab_twin(&mut self, ui: &mut Ui, pal: &Palette, res: &Arc<SweepResult>, vi: usize) {
        let ctx = ui.ctx().clone();
        if let Some(k) = self.twin.auto.take() {
            self.twin_load_example(k, res, vi);
            self.twin_start(res, vi, &ctx);
        }
        self.twin_poll(&ctx);

        // ---- bar
        let mut run_now = false;
        ui.horizontal(|ui| {
            ui.menu_button("Examples", |ui| {
                for (k, (name, tip)) in twin::EXAMPLES.iter().enumerate() {
                    if ui.button(*name).on_hover_text(*tip).clicked() {
                        self.twin_load_example(k, res, vi);
                        ui.close();
                    }
                }
            });
            if ui.button("New").clicked() {
                self.twin.push_undo();
                self.twin.sheet = Sheet::default();
                self.twin.loaded();
                self.twin.zoom = 1.0;
                self.twin.off = vec2(20.0, 20.0);
                self.twin.fit = false;
            }
            if ui.button("Open...").clicked() {
                if let Some(path) = rfd::FileDialog::new().add_filter("Sheet", &["m2dtwin"]).pick_file() {
                    match std::fs::read_to_string(&path).map_err(|e| e.to_string()).and_then(|s| Sheet::from_text(&s).map_err(|e| e.to_string())) {
                        Ok(s) => {
                            self.twin.push_undo();
                            self.twin.sheet = s;
                            self.twin.loaded();
                        }
                        Err(e) => self.twin.say(e, true),
                    }
                }
            }
            if ui.button("Save...").clicked() {
                if let Some(path) = rfd::FileDialog::new().add_filter("Sheet", &["m2dtwin"]).set_file_name(format!("{}.m2dtwin", self.twin.sheet.title)).save_file() {
                    if let Some(stem) = path.file_stem() {
                        self.twin.sheet.title = stem.to_string_lossy().into_owned();
                    }
                    match std::fs::write(&path, self.twin.sheet.to_text()) {
                        Ok(()) => self.twin.say(format!("Saved {}", path.display()), false),
                        Err(e) => self.twin.say(e.to_string(), true),
                    }
                }
            }
            ui.add_space(8.0);
            ui.label(RichText::new("Stop time [s]").color(pal.muted));
            ui.add(egui::TextEdit::singleline(&mut self.twin.stop_text).desired_width(64.0));
            ui.label(RichText::new("Time step [s]").color(pal.muted));
            ui.add(egui::TextEdit::singleline(&mut self.twin.step_text).desired_width(64.0));
            ui.add_space(8.0);
            let running = self.twin.job.is_some();
            if w::primary_button(ui, pal, Icon::Play, "Run (F5)", vec2(104.0, 26.0), !running).clicked() {
                run_now = true;
            }
            if ui.add_enabled(running, egui::Button::new("Stop")).clicked() {
                if let Some(r) = &self.twin.run {
                    r.cancel.store(true, Ordering::Relaxed);
                }
            }
            if ui.button("Fit").clicked() {
                self.twin.fit = true;
                self.twin.full = None;
            }
            ui.add_space(8.0);
            let col = if self.twin.status_err { pal.err } else { pal.muted };
            ui.add(egui::Label::new(RichText::new(&self.twin.status).color(col).size(12.0)).truncate());
        });
        ui.add_space(6.0);

        let area = ui.available_rect_before_wrap();
        let area = Rect::from_min_max(area.min, pos2(area.right(), area.bottom() - 22.0));
        let lib = Rect::from_min_size(area.min, vec2(226.0, area.height()));
        let sheet_rect = Rect::from_min_max(pos2(lib.right() + 10.0, area.top()), area.max);
        // ---- library
        let mut add: Option<&str> = None;
        ui.scope_builder(egui::UiBuilder::new().max_rect(lib).layout(egui::Layout::top_down(egui::Align::Min)), |ui| {
            w::card(ui, pal, |ui| {
                ui.set_width(lib.width() - 26.0);
                ui.set_min_height(lib.height() - 26.0);
                ui.label(RichText::new("Library").color(pal.text).strong());
                ui.label(RichText::new("Click adds a block to the sheet.").color(pal.muted).size(11.0));
                ScrollArea::vertical().id_salt("twin_lib").max_height(lib.height() - 70.0).show(ui, |ui| {
                    let mut group = "";
                    for d in twin::catalog() {
                        if d.group != group {
                            group = d.group;
                            ui.add_space(5.0);
                            ui.label(RichText::new(group).color(pal.accent).size(11.5).strong());
                        }
                        let tip = if d.own { "MagCraft's own block" } else { "As in Twin Builder's Basic Elements library" };
                        if ui.add(egui::Button::new(RichText::new(format!("{}  ({})", d.title, d.ty)).size(12.0)).frame(false)).on_hover_text(tip).clicked() {
                            add = Some(d.ty);
                        }
                    }
                });
            });
        });
        if let Some(ty) = add {
            self.twin_add(ty);
        }
        // ---- sheet
        let resp = ui.interact(sheet_rect, ui.scope_id().with("twin_sheet"), Sense::click_and_drag());
        self.twin_canvas(ui, pal, sheet_rect, &resp, &mut run_now);
        ui.allocate_rect(area, Sense::hover());
        ui.label(RichText::new("Drag from pin to pin to wire  \u{00b7}  double-click a block: parameters (a scope: large view)  \u{00b7}  R rotate  \u{00b7}  Del delete  \u{00b7}  Ctrl+Z undo  \u{00b7}  Ctrl+D duplicate  \u{00b7}  wheel zoom  \u{00b7}  right-drag pan").color(pal.muted).size(11.0));
        if run_now {
            self.twin_start(res, vi, &ctx);
        }
        self.twin_edit_dialog(&ctx, pal);
    }

    fn twin_add(&mut self, ty: &str) {
        let t = &mut self.twin;
        t.push_undo();
        let (mut x, mut y) = (((300.0 - t.off.x) / t.zoom / 10.0).round() as i32 * 10, ((200.0 - t.off.y) / t.zoom / 10.0).round() as i32 * 10);
        while t.sheet.blocks.iter().any(|b| b.x == x && b.y == y) {
            x += 20;
            y += 20;
        }
        if let Ok(id) = t.sheet.add(ty, x, y) {
            t.selected = BTreeSet::from([id]);
            t.sel_wire = None;
            t.full = None;
            let name = t.sheet.find(id).map(|b| b.name.clone()).unwrap_or_default();
            t.say(format!("{name} added: drag it into place, then drag from its pins to wire it."), false);
        }
    }

    fn twin_canvas(&mut self, ui: &mut Ui, pal: &Palette, rect: Rect, resp: &egui::Response, run_now: &mut bool) {
        let painter = ui.painter_at(rect);
        let t = &mut self.twin;
        painter.rect_filled(rect, 4.0, pal.canvas_bg);
        painter.rect_stroke(rect, 4.0, Stroke::new(1.0, pal.border), StrokeKind::Inside);
        let guard = t.run.clone();
        let data = guard.as_ref().map(|r| r.data.lock().unwrap());

        // ---- large view of a scope
        if let Some(id) = t.full {
            let Some(title) = t.sheet.find(id).filter(|b| b.ty == "SCOPE").map(|b| Some(t.sheet.get(b, "TITLE")).filter(|s| !s.is_empty()).unwrap_or(b.name.clone())) else {
                t.full = None;
                return;
            };
            let mut back = false;
            let mut child = ui.new_child(egui::UiBuilder::new().max_rect(rect.shrink(10.0)));
            child.horizontal(|ui| {
                ui.label(RichText::new(title).color(pal.text).strong().size(15.0));
                if ui.button("Back to the sheet (Esc)").clicked() {
                    back = true;
                }
                ui.label(RichText::new("drag: pan  \u{00b7}  wheel or right-drag: zoom  \u{00b7}  double-click: whole time").color(pal.muted).size(11.0));
            });
            let sc = data.as_ref().and_then(|d| d.scopes.iter().find(|s| s.block == id).map(|s| (d, s)));
            Plot::new(("twin_scope", id)).legend(Legend::default()).x_axis_label("Time (s)").grid_color(with_alpha(pal.muted, 0.32)).show(&mut child, |pu| {
                if let Some((d, s)) = sc {
                    for (c, y) in s.y.iter().enumerate() {
                        pu.line(Line::new(s.labels[c].clone(), PlotPoints::new(decimate(&d.time, y, 6000))).color(TRACE[c % 6]).width(1.6));
                    }
                }
            });
            if back || ui.input(|i| i.key_pressed(Key::Escape)) {
                t.full = None;
            }
            return;
        }

        // ---- view
        if t.auto_fit.is_some_and(|s| s != rect.size()) {
            t.fit = true;
        }
        if t.fit && !t.sheet.blocks.is_empty() {
            t.auto_fit = Some(rect.size());
            let (mut x0, mut y0, mut x1, mut y1) = (f32::MAX, f32::MAX, f32::MIN, f32::MIN);
            for b in &t.sheet.blocks {
                let (bw, bh) = twin::size_of(b);
                x0 = x0.min(b.x as f32);
                y0 = y0.min(b.y as f32 - 16.0);
                x1 = x1.max((b.x + bw) as f32);
                y1 = y1.max((b.y + bh) as f32 + 14.0);
            }
            t.zoom = ((rect.width() - 60.0) / (x1 - x0).max(1.0)).min((rect.height() - 60.0) / (y1 - y0).max(1.0)).clamp(0.2, 2.0);
            t.off = vec2((rect.width() - (x1 - x0) * t.zoom) / 2.0 - x0 * t.zoom, (rect.height() - (y1 - y0) * t.zoom) / 2.0 - y0 * t.zoom);
        }
        t.fit = false;
        let hover = resp.hover_pos();
        if let Some(p) = hover {
            let scroll = ui.input(|i| i.smooth_scroll_delta.y);
            let pinch = ui.input(|i| i.zoom_delta());
            let f = if scroll != 0.0 { (scroll * 0.004).exp() } else { pinch };
            if f != 1.0 {
                t.auto_fit = None;
                let z = (t.zoom * f).clamp(0.15, 4.0);
                let local = p - rect.min;
                t.off = local - (local - t.off) * (z / t.zoom);
                t.zoom = z;
            }
        }
        let v = View { origin: rect.min + t.off, zoom: t.zoom };
        let z = t.zoom;

        // ---- input
        let press = ui.input(|i| i.pointer.press_origin());
        let secondary = ui.input(|i| i.pointer.secondary_down() || i.pointer.middle_down());
        if resp.drag_started() {
            t.moved = Vec2::ZERO;
            let p = press.unwrap_or_default();
            t.drag = if secondary {
                Drag::Pan
            } else if let Some(pin) = pin_at(&t.sheet, v, p) {
                t.selected.clear();
                t.sel_wire = None;
                Drag::Wire(pin)
            } else if let Some(id) = block_at(&t.sheet, v, p) {
                if !t.selected.contains(&id) {
                    t.selected = BTreeSet::from([id]);
                }
                t.sel_wire = None;
                t.push_undo();
                Drag::Move
            } else {
                t.selected.clear();
                t.sel_wire = None;
                Drag::Band(p)
            };
        }
        if resp.dragged() {
            match t.drag {
                Drag::Pan => {
                    t.auto_fit = None;
                    t.off += resp.drag_delta();
                }
                Drag::Move => {
                    t.moved += resp.drag_delta() / z;
                    let (dx, dy) = ((t.moved.x / 10.0).round() as i32 * 10, (t.moved.y / 10.0).round() as i32 * 10);
                    if dx != 0 || dy != 0 {
                        t.moved -= vec2(dx as f32, dy as f32);
                        for b in t.sheet.blocks.iter_mut().filter(|b| t.selected.contains(&b.id)) {
                            b.x += dx;
                            b.y += dy;
                        }
                    }
                }
                _ => {}
            }
        }
        if resp.drag_stopped() {
            let end = ui.input(|i| i.pointer.interact_pos()).unwrap_or_default();
            match std::mem::replace(&mut t.drag, Drag::None) {
                Drag::Wire(from) => {
                    if let Some(to) = pin_at(&t.sheet, v, end).filter(|q| *q != from) {
                        match t.sheet.cannot_connect(from, to) {
                            None => {
                                t.push_undo();
                                // output first, so the wire leaves the source
                                let start_in = t.sheet.find(from.0).is_some_and(|b| twin::pins_of(b)[from.1].kind == PinKind::In);
                                t.sheet.wires.push(if start_in { Wire { from: to, to: from } } else { Wire { from, to } });
                                t.say("", false);
                            }
                            Some(why) => t.say(format!("Not wired: {why}"), true),
                        }
                    }
                }
                Drag::Band(a) => {
                    let band = Rect::from_two_pos(a, end);
                    t.selected = t.sheet.blocks.iter().filter(|b| band.contains_rect(v.rect(b))).map(|b| b.id).collect();
                }
                _ => {}
            }
        }
        if resp.clicked() || resp.secondary_clicked() {
            resp.request_focus();
            let p = ui.input(|i| i.pointer.interact_pos()).unwrap_or_default();
            if let Some(id) = block_at(&t.sheet, v, p) {
                let ctrl = ui.input(|i| i.modifiers.command);
                if ctrl {
                    if !t.selected.remove(&id) {
                        t.selected.insert(id);
                    }
                } else {
                    t.selected = BTreeSet::from([id]);
                }
                t.sel_wire = None;
            } else {
                t.selected.clear();
                t.sel_wire = wire_at(&t.sheet, v, p);
            }
        }
        let mut edit = None;
        let (mut rotate, mut delete, mut dup, mut undo) = (false, false, false, false);
        if resp.double_clicked() {
            let p = ui.input(|i| i.pointer.interact_pos()).unwrap_or_default();
            if let Some(b) = block_at(&t.sheet, v, p).and_then(|id| t.sheet.find(id)) {
                if b.ty == "SCOPE" {
                    t.full = Some(b.id);
                } else {
                    edit = Some(b.id);
                }
            }
        }
        if t.selected.len() == 1 {
            let id = *t.selected.iter().next().unwrap();
            let scope = t.sheet.find(id).is_some_and(|b| b.ty == "SCOPE");
            resp.context_menu(|ui| {
                if scope && ui.button("Large view").clicked() {
                    t.full = Some(id);
                    ui.close();
                }
                if ui.button("Parameters...").clicked() {
                    edit = Some(id);
                    ui.close();
                }
                if ui.button("Rotate    R").clicked() {
                    rotate = true;
                    ui.close();
                }
                if ui.button("Delete    Del").clicked() {
                    delete = true;
                    ui.close();
                }
            });
        }
        let typing = ui.memory(|m| m.focused()).is_some_and(|id| id != resp.id) || t.edit.is_some();
        if !typing && (resp.hovered() || resp.has_focus()) {
            ui.input(|i| {
                delete |= i.key_pressed(Key::Delete);
                rotate |= i.key_pressed(Key::R) && !i.modifiers.command;
                undo = i.key_pressed(Key::Z) && i.modifiers.command;
                dup = i.key_pressed(Key::D) && i.modifiers.command;
                *run_now |= i.key_pressed(Key::F5);
                if i.key_pressed(Key::F) {
                    t.fit = true;
                }
            });
        }
        if let Some(id) = edit {
            if let Some(b) = t.sheet.find(id) {
                t.edit = Some(EditDialog { id, name: b.name.clone(), values: b.values.clone(), problem: String::new() });
            }
        }
        if rotate && !t.selected.is_empty() {
            t.push_undo();
            for b in t.sheet.blocks.iter_mut().filter(|b| t.selected.contains(&b.id)) {
                let before = twin::size_of(b);
                b.rot = (b.rot + 1) % 4;
                let after = twin::size_of(b);
                b.x = ((b.x as f32 + (before.0 - after.0) as f32 / 2.0) / 10.0).round() as i32 * 10;
                b.y = ((b.y as f32 + (before.1 - after.1) as f32 / 2.0) / 10.0).round() as i32 * 10;
            }
        }
        if delete && (!t.selected.is_empty() || t.sel_wire.is_some()) {
            t.push_undo();
            if let Some(k) = t.sel_wire.take().filter(|k| *k < t.sheet.wires.len()) {
                t.sheet.wires.remove(k);
            }
            for id in std::mem::take(&mut t.selected) {
                t.sheet.remove(id);
            }
        }
        if dup && !t.selected.is_empty() {
            t.push_undo();
            let src: Vec<Block> = t.sheet.blocks.iter().filter(|b| t.selected.contains(&b.id)).cloned().collect();
            let mut copy_of = HashMap::new();
            for b in &src {
                if let Ok(id) = t.sheet.add(&b.ty, b.x + 40, b.y + 40) {
                    let c = t.sheet.find_mut(id).unwrap();
                    c.rot = b.rot;
                    c.values = b.values.clone();
                    copy_of.insert(b.id, id);
                }
            }
            let extra: Vec<Wire> = t.sheet.wires.iter().filter_map(|wr| Some(Wire { from: (*copy_of.get(&wr.from.0)?, wr.from.1), to: (*copy_of.get(&wr.to.0)?, wr.to.1) })).collect();
            t.sheet.wires.extend(extra);
            t.selected = copy_of.values().copied().collect();
        }
        if undo {
            if let Some(s) = t.undo.pop().and_then(|s| Sheet::from_text(&s).ok()) {
                t.sheet = s;
                t.selected.clear();
                t.sel_wire = None;
                t.stop_text = short(t.sheet.stop);
                t.step_text = short(t.sheet.step);
            }
        }

        // ---- drawing
        let ink = pal.text;
        let elec = if pal.light { Color32::from_rgb(0x3a, 0x3f, 0x46) } else { pal.text };
        if z >= 0.5 {
            let step = 20.0 * z;
            let dot = with_alpha(pal.muted, 0.35);
            let mut y = rect.top() + t.off.y.rem_euclid(step);
            while y < rect.bottom() {
                let mut x = rect.left() + t.off.x.rem_euclid(step);
                while x < rect.right() {
                    painter.rect_filled(Rect::from_center_size(pos2(x, y), vec2(1.4, 1.4)), 0.0, dot);
                    x += step;
                }
                y += step;
            }
        }
        if t.sheet.blocks.is_empty() {
            painter.text(rect.center(), Align2::CENTER_CENTER, "An empty sheet.\nClick a block in the library on the left, or pick one of the Examples above.", FontId::proportional(15.0), pal.muted);
        }
        let mut ends: HashMap<(u32, usize), usize> = HashMap::new();
        for (k, wr) in t.sheet.wires.iter().enumerate() {
            let pts: Vec<Pos2> = route(&t.sheet, wr).into_iter().map(|q| v.at(q)).collect();
            if pts.len() < 2 {
                continue;
            }
            let is_elec = t.sheet.find(wr.from.0).and_then(|b| twin::pins_of(b).get(wr.from.1).map(|q| q.kind == PinKind::Elec)).unwrap_or(false);
            let sel = t.sel_wire == Some(k);
            let width = (if sel { 2.6 } else if is_elec { 1.7 } else { 1.4 }) * z.clamp(0.8, 1.5);
            painter.add(Shape::line(pts, Stroke::new(width, if sel { SELECT } else if is_elec { elec } else { SIGNAL })));
            *ends.entry(wr.from).or_default() += 1;
            *ends.entry(wr.to).or_default() += 1;
        }
        for ((id, k), n) in &ends {
            if *n < 2 {
                continue;
            }
            let Some(b) = t.sheet.find(*id) else { continue };
            let q = twin::pin_position(b, *k);
            let is_elec = twin::pins_of(b).get(*k).is_some_and(|q| q.kind == PinKind::Elec);
            painter.circle_filled(v.xy(q.0, q.1) + dir(twin::pin_side(b, *k)) * 10.0 * z, (3.2 * z).max(2.5), if is_elec { elec } else { SIGNAL });
        }
        let (stop, run_stop) = (t.sheet.stop, t.run_stop);
        for b in &t.sheet.blocks {
            let r = v.rect(b);
            if !r.expand(40.0).intersects(rect) {
                continue;
            }
            let selected = t.selected.contains(&b.id);
            let pins = twin::pins_of(b);
            if b.ty == "SCOPE" {
                let title = Some(t.sheet.get(b, "TITLE")).filter(|s| !s.is_empty()).unwrap_or(b.name.clone());
                let sc = data.as_ref().and_then(|d| d.scopes.iter().find(|s| s.block == b.id).map(|s| (&**d, s)));
                let run_stop = if sc.is_some() { run_stop } else { stop };
                draw_scope(&painter, pal, r, z, &title, sc, t.ranges.entry(b.id).or_insert((0, 0.0, 0.0)), run_stop);
                painter.rect_stroke(r, 0.0, Stroke::new(if selected { 2.5 } else { 1.3 }, if selected { SELECT } else { pal.muted }), StrokeKind::Inside);
            } else if is_symbol(&b.ty) {
                if selected {
                    painter.rect_stroke(r, 2.0, Stroke::new(1.5, SELECT), StrokeKind::Outside);
                }
                let (bw, bh) = twin::size_of(b);
                let (bw, bh) = if b.rot % 2 == 1 { (bh, bw) } else { (bw, bh) };
                draw_symbol(&painter, b, r.center(), z, bw as f32, bh as f32, ink);
                if b.ty == "VM" || b.ty == "AM" {
                    painter.text(r.center(), Align2::CENTER_CENTER, if b.ty == "VM" { "V" } else { "A" }, FontId::proportional((12.0 * z).max(8.0)), ink);
                }
            } else {
                painter.rect_filled(r, 2.0, pal.card);
                painter.rect_stroke(r, 2.0, Stroke::new(if selected { 2.5 } else { 1.3 }, if selected { SELECT } else { ink }), StrokeKind::Inside);
                let text = glyph(&t.sheet, b);
                if text.is_empty() {
                    draw_wave(&painter, &b.ty, r, z);
                } else {
                    painter.text(r.center(), Align2::CENTER_CENTER, text, FontId::proportional((12.0 * z).max(8.0)), ink);
                }
            }
            if b.ty != "SCOPE" && b.ty != "GND" {
                let mut label = b.name.clone();
                let mv = main_value(&t.sheet, b);
                if !mv.is_empty() {
                    label += &format!(" = {mv}");
                }
                let font = FontId::proportional((10.0 * z).max(8.0));
                if (0..pins.len()).any(|k| twin::pin_side(b, k) == Side::Top) {
                    painter.text(r.right_top() + vec2(3.0, -2.0), Align2::LEFT_TOP, label, font, pal.muted);
                } else {
                    painter.text(r.center_top() - vec2(0.0, 1.0), Align2::CENTER_BOTTOM, label, font, pal.muted);
                }
            }
            let labels = matches!(b.ty.as_str(), "INV3" | "SYMP" | "FEMOTOR" | "DCMP" | "ABC2DQ" | "DQ2ABC");
            let signs: Vec<char> = if b.ty == "SUM" { t.sheet.get(b, "SIGNS").chars().filter(|c| *c == '+' || *c == '-').collect() } else { vec![] };
            let mut input = 0;
            for (k, q) in pins.iter().enumerate() {
                let pp = twin::pin_position(b, k);
                let c = v.xy(pp.0, pp.1);
                let d = dir(twin::pin_side(b, k));
                let a = (4.5 * z).max(3.0);
                if q.kind == PinKind::Elec {
                    painter.rect_filled(Rect::from_center_size(c, vec2(a * 1.4, a * 1.4)), 0.0, elec);
                } else {
                    // a triangle in the direction of the signal: into the block for inputs, out of it for outputs
                    let (tip, base) = if q.kind == PinKind::In { (c, c + d * a * 1.6) } else { (c + d * a * 1.6, c) };
                    let n = vec2(-d.y, d.x) * a;
                    painter.add(Shape::convex_polygon(vec![tip, base + n, base - n], SIGNAL, Stroke::NONE));
                }
                let text = if labels {
                    q.name.clone()
                } else if q.kind == PinKind::In && input < signs.len() {
                    if signs[input] == '-' { "\u{2212}".to_string() } else { "+".to_string() }
                } else {
                    String::new()
                };
                if q.kind == PinKind::In {
                    input += 1;
                }
                if !text.is_empty() && z > 0.45 {
                    let anchor = match twin::pin_side(b, k) {
                        Side::Left => Align2::LEFT_CENTER,
                        Side::Right => Align2::RIGHT_CENTER,
                        Side::Top => Align2::CENTER_TOP,
                        Side::Bottom => Align2::CENTER_BOTTOM,
                    };
                    painter.text(c - d * 6.0 * z, anchor, text, FontId::proportional((9.0 * z).max(7.0)), pal.muted);
                }
            }
        }
        if let Some(p) = hover {
            match &t.drag {
                Drag::Wire(from) => {
                    if let Some(b) = t.sheet.find(from.0) {
                        let q = twin::pin_position(b, from.1);
                        painter.add(Shape::dashed_line(&[v.xy(q.0, q.1), p], Stroke::new(1.6, SELECT), 6.0, 4.0));
                    }
                }
                Drag::Band(a) => {
                    painter.rect_stroke(Rect::from_two_pos(*a, p), 0.0, Stroke::new(1.0, SELECT), StrokeKind::Inside);
                }
                _ => {}
            }
        }
    }

    fn twin_edit_dialog(&mut self, ctx: &egui::Context, pal: &Palette) {
        let t = &mut self.twin;
        let Some(mut dlg) = t.edit.take() else { return };
        let Some(d) = t.sheet.find(dlg.id).and_then(|b| twin::find_def(&b.ty)) else { return };
        let (mut ok, mut cancel) = (false, false);
        egui::Window::new(format!("{}  \u{2014}  {}", dlg.name, d.title)).collapsible(false).resizable(false).anchor(Align2::CENTER_CENTER, Vec2::ZERO).show(ctx, |ui| {
            egui::Grid::new("twin_params").num_columns(2).spacing(vec2(12.0, 6.0)).show(ui, |ui| {
                ui.label("Name");
                ui.add(egui::TextEdit::singleline(&mut dlg.name).desired_width(170.0));
                ui.end_row();
                dlg.values.resize(d.params.len(), String::new());
                for (q, val) in d.params.iter().zip(&mut dlg.values) {
                    ui.label(format!("{}  \u{2014}  {}", q.name, q.label));
                    if q.choices.is_empty() {
                        ui.add(egui::TextEdit::singleline(val).desired_width(170.0));
                    } else {
                        egui::ComboBox::from_id_salt(("twin_choice", q.name)).selected_text(val.clone()).show_ui(ui, |ui| {
                            for c in q.choices {
                                ui.selectable_value(val, c.to_string(), *c);
                            }
                        });
                    }
                    ui.end_row();
                }
            });
            ui.add_space(4.0);
            let kind = if d.own { "MagCraft's own block".to_string() } else { format!("Twin Builder: {}", d.ty) };
            ui.label(RichText::new(format!("{kind}.  Values may be written as 10m, 4.7k, 100u, 2*pi*50, sqrt(2)*230.")).color(pal.muted).size(11.0));
            if !dlg.problem.is_empty() {
                ui.label(RichText::new(&dlg.problem).color(pal.err));
            }
            ui.add_space(4.0);
            ui.horizontal(|ui| {
                ok = ui.button("OK").clicked() || ui.input(|i| i.key_pressed(Key::Enter));
                cancel = ui.button("Cancel").clicked() || ui.input(|i| i.key_pressed(Key::Escape));
            });
        });
        if cancel {
            return;
        }
        if ok {
            dlg.problem.clear();
            if dlg.name.is_empty() || dlg.name.contains(['.', ' ', '\t']) {
                dlg.problem = "The name must not be empty or contain spaces or dots.".into();
            } else if t.sheet.blocks.iter().any(|b| b.id != dlg.id && b.name == dlg.name) {
                dlg.problem = "Another block already has this name.".into();
            }
            for (q, val) in d.params.iter().zip(&dlg.values) {
                if !dlg.problem.is_empty() || !q.choices.is_empty() || matches!(q.name, "SIGNS" | "TITLE") {
                    continue;
                }
                let bad = if matches!(q.name, "NUM" | "DEN") { val.split_whitespace().find_map(|x| twin::evaluate(x).err()) } else { twin::evaluate(val).err() };
                if let Some(e) = bad {
                    dlg.problem = format!("{}: {e}", q.name);
                }
            }
            if dlg.problem.is_empty() {
                t.push_undo();
                if let Some(b) = t.sheet.find_mut(dlg.id) {
                    b.name = dlg.name;
                    b.values = dlg.values;
                }
                t.sheet.prune_wires();
                return;
            }
        }
        t.edit = Some(dlg);
    }
}
