//! Small vector icons, drawn with the painter so they stay sharp at any scale.
use eframe::egui::{epaint::PathShape, Color32, CornerRadius, Painter, Pos2, Rect, Shape, Stroke, StrokeKind, Vec2};
use std::f32::consts::{FRAC_PI_2, PI, TAU};

use crate::theme::PHASE;

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[allow(dead_code)]
pub enum Icon {
    Logo,
    Home,
    Machine,
    Stator,
    Rotor,
    Winding,
    Materials,
    Mesh,
    Sweep,
    Drive,
    Results,
    Play,
    Stop,
    Pause,
    Folder,
    File,
    Save,
    Plus,
    Trash,
    Map,
    Wave,
    Speed,
    Field,
    Compare,
    Table,
    Copy,
    Info,
    Warn,
    Check,
    Clock,
    Cpu,
    Bolt,
    Magnet,
    Log,
    Palette,
    Target,
    Layers,
    Close,
}

fn arc(c: Pos2, r: f32, a0: f32, a1: f32, n: usize) -> Vec<Pos2> {
    (0..=n).map(|i| {
        let a = a0 + (a1 - a0) * i as f32 / n as f32;
        c + Vec2::new(a.cos(), a.sin()) * r
    }).collect()
}

fn ellipse(c: Pos2, rx: f32, ry: f32, n: usize) -> Vec<Pos2> {
    (0..n).map(|i| {
        let a = TAU * i as f32 / n as f32;
        c + Vec2::new(a.cos() * rx, a.sin() * ry)
    }).collect()
}

/// Draws `icon` centred at `c`, `size` pixels across.
pub fn paint(p: &Painter, icon: Icon, c: Pos2, size: f32, col: Color32) {
    let r = size * 0.5;
    let th = (size * 0.095).max(1.3);
    let st = Stroke::new(th, col);
    let v = |x: f32, y: f32| c + Vec2::new(x * r, y * r);
    let line = |a: Pos2, b: Pos2| {
        p.line_segment([a, b], st);
    };
    let poly = |pts: Vec<Pos2>| {
        p.add(Shape::convex_polygon(pts, col, Stroke::NONE));
    };
    let path = |pts: Vec<Pos2>, closed: bool| {
        if closed {
            p.add(PathShape::closed_line(pts, st));
        } else {
            p.add(PathShape::line(pts, st));
        }
    };
    let rrect = |a: Pos2, b: Pos2, rad: f32| {
        p.rect_stroke(Rect::from_two_pos(a, b), CornerRadius::same(rad as u8), st, StrokeKind::Middle);
    };
    let rfill = |a: Pos2, b: Pos2, rad: f32| {
        p.rect_filled(Rect::from_two_pos(a, b), CornerRadius::same(rad as u8), col);
    };
    match icon {
        Icon::Logo => {
            for k in 0..3 {
                let a0 = -FRAC_PI_2 + k as f32 * TAU / 3.0 + 0.16;
                let a1 = a0 + TAU / 3.0 - 0.32;
                p.add(PathShape::line(arc(c, r * 0.80, a0, a1, 18), Stroke::new(r * 0.26, PHASE[k])));
            }
            p.circle_filled(c, r * 0.42, col);
            p.circle_filled(c, r * 0.13, Color32::from_white_alpha(235));
        }
        Icon::Home => {
            path(vec![v(-0.85, -0.05), v(0.0, -0.85), v(0.85, -0.05)], false);
            path(vec![v(-0.6, -0.25), v(-0.6, 0.8), v(0.6, 0.8), v(0.6, -0.25)], false);
            rfill(v(-0.18, 0.3), v(0.18, 0.8), 1.0);
        }
        Icon::Machine => {
            p.circle_stroke(c, r * 0.9, st);
            p.circle_stroke(c, r * 0.5, st);
            p.circle_filled(c, r * 0.16, col);
        }
        Icon::Stator => {
            p.circle_stroke(c, r * 0.92, st);
            for k in 0..8 {
                let a = k as f32 * PI / 4.0;
                let d = Vec2::new(a.cos(), a.sin());
                line(c + d * r * 0.92, c + d * r * 0.48);
            }
        }
        Icon::Rotor => {
            p.circle_stroke(c, r * 0.9, st);
            for k in 0..4 {
                let a = k as f32 * FRAC_PI_2 + PI / 4.0;
                p.circle_filled(c + Vec2::new(a.cos(), a.sin()) * r * 0.5, r * 0.17, col);
            }
            p.circle_filled(c, r * 0.1, col);
        }
        Icon::Winding => {
            for k in 0..3 {
                let cx = -0.55 + k as f32 * 0.55;
                path(ellipse(v(cx, 0.0), r * 0.3, r * 0.8, 20), true);
            }
        }
        Icon::Materials => {
            rrect(v(-0.85, -0.2), v(0.3, 0.85), 2.0);
            rfill(v(-0.3, -0.85), v(0.85, 0.3), 2.0);
        }
        Icon::Mesh => {
            let (a, b, t) = (v(-0.88, 0.75), v(0.88, 0.75), v(0.0, -0.85));
            path(vec![a, b, t], true);
            let m = |x: Pos2, y: Pos2| Pos2::new((x.x + y.x) / 2.0, (x.y + y.y) / 2.0);
            path(vec![m(a, b), m(b, t), m(a, t)], true);
        }
        Icon::Sweep => {
            for i in -1..=1 {
                for j in -1..=1 {
                    let rr = if i == 1 && j == -1 { 0.22 } else { 0.15 };
                    p.circle_filled(v(i as f32 * 0.62, j as f32 * 0.62), r * rr, col);
                }
            }
        }
        Icon::Drive | Icon::Speed => {
            let cc = v(0.0, 0.3);
            p.add(PathShape::line(arc(cc, r * 0.9, PI, TAU, 20), st));
            line(cc, cc + Vec2::new(r * 0.5, -r * 0.55));
            p.circle_filled(cc, r * 0.15, col);
        }
        Icon::Results => {
            let w = r * 0.38;
            for (k, h) in [0.7f32, 1.3, 1.0].iter().enumerate() {
                let bx = c.x - r * 0.85 + k as f32 * r * 0.62;
                rfill(Pos2::new(bx, c.y + r * 0.85 - h * r), Pos2::new(bx + w, c.y + r * 0.85), 1.0);
            }
        }
        Icon::Play => poly(vec![v(-0.45, -0.7), v(0.72, 0.0), v(-0.45, 0.7)]),
        Icon::Stop => rfill(v(-0.55, -0.55), v(0.55, 0.55), 2.0),
        Icon::Pause => {
            rfill(v(-0.55, -0.65), v(-0.15, 0.65), 1.0);
            rfill(v(0.15, -0.65), v(0.55, 0.65), 1.0);
        }
        Icon::Folder => {
            rfill(v(-0.9, -0.6), v(-0.1, -0.3), 1.0);
            rrect(v(-0.9, -0.38), v(0.9, 0.72), 2.0);
        }
        Icon::File => {
            path(vec![v(-0.6, -0.85), v(0.25, -0.85), v(0.65, -0.45), v(0.65, 0.85), v(-0.6, 0.85)], true);
            path(vec![v(0.25, -0.85), v(0.25, -0.45), v(0.65, -0.45)], false);
        }
        Icon::Save => {
            rrect(v(-0.8, -0.8), v(0.8, 0.8), 2.0);
            rfill(v(-0.45, -0.8), v(0.35, -0.25), 1.0);
            rrect(v(-0.45, 0.15), v(0.45, 0.8), 1.0);
        }
        Icon::Plus => {
            let s2 = Stroke::new(th * 1.25, col);
            p.line_segment([v(-0.7, 0.0), v(0.7, 0.0)], s2);
            p.line_segment([v(0.0, -0.7), v(0.0, 0.7)], s2);
        }
        Icon::Close => {
            let s2 = Stroke::new(th * 1.2, col);
            p.line_segment([v(-0.55, -0.55), v(0.55, 0.55)], s2);
            p.line_segment([v(-0.55, 0.55), v(0.55, -0.55)], s2);
        }
        Icon::Trash => {
            line(v(-0.8, -0.55), v(0.8, -0.55));
            path(vec![v(-0.25, -0.55), v(-0.2, -0.85), v(0.2, -0.85), v(0.25, -0.55)], false);
            path(vec![v(-0.6, -0.55), v(-0.48, 0.85), v(0.48, 0.85), v(0.6, -0.55)], false);
        }
        Icon::Map => {
            for i in 0..3 {
                for j in 0..3 {
                    let t = (i + j) as f32 / 4.0;
                    let cell = crate::theme::viridis(1.0 - t);
                    let x0 = -0.85 + i as f32 * 0.58;
                    let y0 = -0.85 + j as f32 * 0.58;
                    p.rect_filled(Rect::from_two_pos(v(x0, y0), v(x0 + 0.52, y0 + 0.52)), CornerRadius::same(1), mix_icon(cell, col));
                }
            }
        }
        Icon::Wave => {
            let pts: Vec<Pos2> = (0..=24).map(|i| {
                let x = -0.9 + 1.8 * i as f32 / 24.0;
                v(x, -0.55 * (x * PI * 1.1).sin())
            }).collect();
            path(pts, false);
            line(v(-0.9, 0.8), v(0.9, 0.8));
        }
        Icon::Field => {
            p.circle_stroke(c, r * 0.85, st);
            path(ellipse(c, r * 0.85, r * 0.38, 24), true);
            p.circle_filled(c, r * 0.14, col);
        }
        Icon::Compare => {
            rfill(v(-0.85, -0.1), v(-0.45, 0.85), 1.0);
            rfill(v(-0.2, -0.55), v(0.2, 0.85), 1.0);
            rfill(v(0.45, -0.85), v(0.85, 0.85), 1.0);
        }
        Icon::Table => {
            rrect(v(-0.85, -0.75), v(0.85, 0.75), 2.0);
            line(v(-0.85, -0.25), v(0.85, -0.25));
            line(v(-0.85, 0.25), v(0.85, 0.25));
            line(v(-0.25, -0.75), v(-0.25, 0.75));
        }
        Icon::Copy => {
            rrect(v(-0.75, -0.45), v(0.35, 0.85), 2.0);
            path(vec![v(-0.35, -0.45), v(-0.35, -0.85), v(0.75, -0.85), v(0.75, 0.45), v(0.35, 0.45)], false);
        }
        Icon::Info => {
            p.circle_stroke(c, r * 0.88, st);
            p.circle_filled(v(0.0, -0.42), r * 0.12, col);
            line(v(0.0, -0.12), v(0.0, 0.5));
        }
        Icon::Warn => {
            path(vec![v(0.0, -0.85), v(0.9, 0.75), v(-0.9, 0.75)], true);
            line(v(0.0, -0.28), v(0.0, 0.2));
            p.circle_filled(v(0.0, 0.45), r * 0.09, col);
        }
        Icon::Check => {
            let s2 = Stroke::new(th * 1.3, col);
            p.add(PathShape::line(vec![v(-0.7, 0.0), v(-0.2, 0.5), v(0.75, -0.5)], s2));
        }
        Icon::Clock => {
            p.circle_stroke(c, r * 0.88, st);
            path(vec![v(0.0, -0.5), v(0.0, 0.0), v(0.38, 0.22)], false);
        }
        Icon::Cpu => {
            rrect(v(-0.55, -0.55), v(0.55, 0.55), 2.0);
            rfill(v(-0.22, -0.22), v(0.22, 0.22), 1.0);
            for k in [-0.25f32, 0.25] {
                line(v(k, -0.55), v(k, -0.88));
                line(v(k, 0.55), v(k, 0.88));
                line(v(-0.55, k), v(-0.88, k));
                line(v(0.55, k), v(0.88, k));
            }
        }
        Icon::Bolt => {
            poly(vec![v(0.32, -0.92), v(-0.55, 0.14), v(0.1, 0.14)]);
            poly(vec![v(-0.1, -0.14), v(0.55, -0.14), v(-0.32, 0.92)]);
        }
        Icon::Magnet => {
            p.add(PathShape::line(arc(v(0.0, -0.05), r * 0.6, PI, TAU, 18), Stroke::new(th * 2.2, col)));
            rfill(v(-0.82, -0.05), v(-0.38, 0.85), 1.0);
            rfill(v(0.38, -0.05), v(0.82, 0.85), 1.0);
        }
        Icon::Log => {
            for (k, w) in [0.9f32, 0.6, 0.8, 0.45].iter().enumerate() {
                let y = -0.65 + k as f32 * 0.43;
                line(v(-0.85, y), v(-0.85 + 1.7 * w, y));
            }
        }
        Icon::Palette => {
            p.circle_stroke(c, r * 0.88, st);
            for (k, a) in [-2.4f32, -1.4, -0.4].iter().enumerate() {
                p.circle_filled(c + Vec2::new(a.cos(), a.sin()) * r * 0.48, r * 0.16, PHASE[k]);
            }
            p.circle_filled(v(0.3, 0.38), r * 0.18, col);
        }
        Icon::Target => {
            p.circle_stroke(c, r * 0.88, st);
            p.circle_stroke(c, r * 0.48, st);
            p.circle_filled(c, r * 0.14, col);
        }
        Icon::Layers => {
            path(vec![v(0.0, -0.85), v(0.85, -0.4), v(0.0, 0.05), v(-0.85, -0.4)], true);
            path(vec![v(-0.85, 0.05), v(0.0, 0.5), v(0.85, 0.05)], false);
            path(vec![v(-0.85, 0.45), v(0.0, 0.9), v(0.85, 0.45)], false);
        }
    }
}

fn mix_icon(cell: Color32, tint: Color32) -> Color32 {
    // keep the map colours but follow the alpha of the requested colour (disabled look)
    let a = tint.a();
    let [r, g, b, _] = cell.to_srgba_unmultiplied();
    Color32::from_rgba_unmultiplied(r, g, b, a)
}


/// Allocate a square and paint an icon in it.
pub fn icon(ui: &mut eframe::egui::Ui, ic: Icon, size: f32, col: Color32) -> eframe::egui::Response {
    let (rect, resp) = ui.allocate_exact_size(Vec2::splat(size), eframe::egui::Sense::hover());
    paint(ui.painter(), ic, rect.center(), size, col);
    resp
}
