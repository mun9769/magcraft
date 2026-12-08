//! Cross-section canvas: the meshed sector (and its copies around the machine), material
//! colours, mesh edges, |B| colour map and flux lines. Wheel zooms, drag pans, double-click fits.
use std::collections::{HashMap, HashSet};

use eframe::egui::{self, epaint::Mesh, Align2, Color32, CornerRadius, Pos2, Rect, Sense, Shape, Stroke, StrokeKind, Ui, Vec2};
use magcraft_core::{find_material, Material, MeshedMachine, Region, RegionKind};

use crate::theme::{field_color, mix, regular, with_alpha, Palette, NORTH, PHASE, SOUTH};

#[derive(Debug, Clone, Copy)]
pub struct ViewState {
    pub zoom: f32,
    pub pan: Vec2,
}
impl Default for ViewState {
    fn default() -> Self {
        Self { zoom: 1.0, pan: Vec2::ZERO }
    }
}

#[derive(Debug, Clone, Copy)]
pub struct CanvasOptions {
    pub full_machine: bool,
    pub show_mesh: bool,
    pub show_field: bool,
    /// with show_field: colour the magnets by their demagnetisation margin instead of |B|
    pub demag: bool,
    pub flux_lines: bool,
    pub dim_copies: bool,
    pub field_max: f32,
    pub line_count: usize,
}
impl Default for CanvasOptions {
    fn default() -> Self {
        Self {
            full_machine: true,
            show_mesh: false,
            show_field: false,
            demag: false,
            flux_lines: false,
            dim_copies: true,
            field_max: 2.2,
            line_count: 24,
        }
    }
}

/// Display copy of a mesh: one sector, both parts (stator first), rotor turned to a position.
#[derive(Default, Clone)]
pub struct DrawMesh {
    pub nodes: Vec<[f32; 2]>,
    pub tris: Vec<[u32; 3]>,
    /// TRANSPARENT = air (coloured by the palette at draw time)
    pub color_even: Vec<Color32>,
    pub color_odd: Vec<Color32>,
    pub outline: Vec<[u32; 2]>,
    pub edges: Vec<[u32; 2]>,
    pub elem_value: Vec<f32>,
    /// magnets: (H + knee field) in kA/m, NaN elsewhere
    pub elem_demag: Vec<f32>,
    /// knee field, kA/m (colour scale of the margin)
    pub demag_max: f32,
    pub node_pot: Vec<f32>,
    pub sectors: i32,
    pub sector_angle: f32,
    pub r_outer: f32,
    contour_n: usize,
    contour: Vec<[f32; 2]>,
}

fn scale_rgb(c: Color32, f: f32) -> Color32 {
    let [r, g, b, a] = c.to_srgba_unmultiplied();
    let s = |x: u8| (x as f32 * f).min(255.0) as u8;
    Color32::from_rgba_unmultiplied(s(r), s(g), s(b), a)
}

fn region_color(r: &Region, cx: f64, cy: f64, odd_anti: bool, custom: &[Material]) -> Color32 {
    match r.kind {
        RegionKind::Air => Color32::TRANSPARENT,
        RegionKind::Steel => find_material(&r.material, custom)
            .map(|m| Color32::from_rgb(m.color[0], m.color[1], m.color[2]))
            .unwrap_or(Color32::from_rgb(128, 136, 148)),
        RegionKind::Coil => {
            let sign = if odd_anti { -r.sign } else { r.sign };
            let c = PHASE[r.phase.clamp(0, 2) as usize];
            if sign > 0 { c } else { scale_rgb(c, 0.55) }
        }
        RegionKind::Magnet => {
            let rr = cx.hypot(cy);
            let mut radial = if rr > 0.0 { (r.mx * cx + r.my * cy) / rr } else { 0.0 };
            if odd_anti {
                radial = -radial;
            }
            if radial >= 0.0 { NORTH } else { SOUTH }
        }
    }
}

/// two regions with the same look get no outline between them
fn look(r: &Region) -> String {
    match r.kind {
        RegionKind::Air => "air".into(),
        RegionKind::Coil => format!("coil{}{}{}", r.phase, r.sign, r.slot),
        RegionKind::Magnet => format!("mag{}", r.name),
        RegionKind::Steel => format!("steel{}", r.material),
    }
}

pub fn make_draw_mesh(mm: &MeshedMachine, k: i64, custom: &[Material]) -> DrawMesh {
    let mut d = DrawMesh {
        sectors: mm.sectors,
        sector_angle: mm.sector_angle as f32,
        ..Default::default()
    };
    let a = k as f64 * mm.step_mech();
    let (sa, ca) = a.sin_cos();
    let mut offset = 0u32;
    for (part, pp) in [&mm.stator, &mm.rotor].into_iter().enumerate() {
        for n in &pp.nodes {
            let (mut x, mut y) = (n[0], n[1]);
            if part == 1 {
                let xr = ca * x - sa * y;
                y = sa * x + ca * y;
                x = xr;
            }
            d.nodes.push([x as f32, y as f32]);
            d.r_outer = d.r_outer.max(x.hypot(y) as f32);
        }
        let mut skip = HashSet::new();
        for &(s, m) in &pp.periodic {
            skip.insert(s);
            skip.insert(m);
        }
        let slide: HashSet<usize> = pp.sliding.iter().copied().collect();
        let mut edge_tris: HashMap<(usize, usize), Vec<usize>> = HashMap::new();
        for (t, tr) in pp.tris.iter().enumerate() {
            let r = &pp.regions[pp.region_of[t]];
            let cx = (pp.nodes[tr[0]][0] + pp.nodes[tr[1]][0] + pp.nodes[tr[2]][0]) / 3.0;
            let cy = (pp.nodes[tr[0]][1] + pp.nodes[tr[1]][1] + pp.nodes[tr[2]][1]) / 3.0;
            d.tris.push([tr[0] as u32 + offset, tr[1] as u32 + offset, tr[2] as u32 + offset]);
            d.color_even.push(region_color(r, cx, cy, false, custom));
            d.color_odd.push(region_color(r, cx, cy, mm.antiperiodic, custom));
            for e in 0..3 {
                let (i, j) = (tr[e], tr[(e + 1) % 3]);
                edge_tris.entry((i.min(j), i.max(j))).or_default().push(t);
            }
        }
        let mut edges: Vec<_> = edge_tris.into_iter().collect();
        edges.sort_unstable_by_key(|e| e.0);
        for ((i, j), ts) in edges {
            d.edges.push([i as u32 + offset, j as u32 + offset]);
            let line = match ts.len() {
                1 => {
                    let side = skip.contains(&i) && skip.contains(&j);
                    let sl = slide.contains(&i) && slide.contains(&j);
                    !side && !sl
                }
                2 => look(&pp.regions[pp.region_of[ts[0]]]) != look(&pp.regions[pp.region_of[ts[1]]]),
                _ => false,
            };
            if line {
                d.outline.push([i as u32 + offset, j as u32 + offset]);
            }
        }
        offset += pp.nodes.len() as u32;
    }
    d
}

impl DrawMesh {
    fn contours(&mut self, n: usize) -> &[[f32; 2]] {
        if self.contour_n != n {
            self.contour.clear();
            self.contour_n = n;
            let amax = self.node_pot.iter().fold(0.0f32, |m, v| m.max(v.abs()));
            if amax > 0.0 && n > 0 && self.node_pot.len() == self.nodes.len() {
                // symmetric about zero, so antiperiodic copies (A -> -A) reuse the same set
                let levels: Vec<f32> = (0..n).map(|i| -amax + (i as f32 + 0.5) * 2.0 * amax / n as f32).collect();
                for t in &self.tris {
                    let v = [self.node_pot[t[0] as usize], self.node_pot[t[1] as usize], self.node_pot[t[2] as usize]];
                    let p = [self.nodes[t[0] as usize], self.nodes[t[1] as usize], self.nodes[t[2] as usize]];
                    let lo = v[0].min(v[1]).min(v[2]);
                    let hi = v[0].max(v[1]).max(v[2]);
                    for &l in &levels {
                        if l <= lo || l >= hi {
                            continue;
                        }
                        let mut out = [[0.0f32; 2]; 2];
                        let mut c = 0;
                        for e in 0..3 {
                            if c == 2 {
                                break;
                            }
                            let (a, b) = (v[e], v[(e + 1) % 3]);
                            if (a - l) * (b - l) < 0.0 {
                                let f = (l - a) / (b - a);
                                let (pa, pb) = (p[e], p[(e + 1) % 3]);
                                out[c] = [pa[0] + (pb[0] - pa[0]) * f, pa[1] + (pb[1] - pa[1]) * f];
                                c += 1;
                            }
                        }
                        if c == 2 {
                            self.contour.push(out[0]);
                            self.contour.push(out[1]);
                        }
                    }
                }
            }
        }
        &self.contour
    }
}

/// Magnet margin colour: t = (H + knee) / knee; below zero = past the knee (red).
pub fn demag_color(t: f32) -> Color32 {
    if t < 0.0 {
        return Color32::from_rgb(200, 30, 45);
    }
    let stops: [(f32, [f32; 3]); 4] = [(0.0, [234.0, 88.0, 12.0]), (0.25, [245.0, 180.0, 30.0]), (0.6, [60.0, 170.0, 90.0]), (1.0, [20.0, 110.0, 150.0])];
    let t = t.min(1.0);
    for w in stops.windows(2) {
        let (a, b) = (w[0], w[1]);
        if t <= b.0 {
            let f = (t - a.0) / (b.0 - a.0);
            let c = |i: usize| (a.1[i] + (b.1[i] - a.1[i]) * f) as u8;
            return Color32::from_rgb(c(0), c(1), c(2));
        }
    }
    Color32::from_rgb(20, 110, 150)
}

fn push_line(m: &mut Mesh, a: Pos2, b: Pos2, w: f32, col: Color32) {
    let d = b - a;
    let len = d.length();
    if len < 1e-3 {
        return;
    }
    let n = Vec2::new(-d.y, d.x) / len * (w * 0.5);
    let i = m.vertices.len() as u32;
    m.colored_vertex(a + n, col);
    m.colored_vertex(a - n, col);
    m.colored_vertex(b + n, col);
    m.colored_vertex(b - n, col);
    m.add_triangle(i, i + 1, i + 2);
    m.add_triangle(i + 1, i + 3, i + 2);
}

/// Draws the canvas into `size`; returns its rectangle.
pub fn draw_canvas(ui: &mut Ui, pal: &Palette, m: &mut DrawMesh, o: &CanvasOptions, view: &mut ViewState, size: Vec2) -> Rect {
    let size = Vec2::new(size.x.max(50.0), size.y.max(50.0));
    let (rect, resp) = ui.allocate_exact_size(size, Sense::click_and_drag());
    let painter = ui.painter_at(rect);
    painter.rect_filled(rect, CornerRadius::same(12), pal.canvas_bg);
    if m.nodes.is_empty() {
        return rect;
    }
    let copies = if o.full_machine { m.sectors.max(1) } else { 1 };
    let (mut minx, mut maxx, mut miny, mut maxy) = (f32::MAX, f32::MIN, f32::MAX, f32::MIN);
    if o.full_machine {
        minx = -m.r_outer;
        miny = -m.r_outer;
        maxx = m.r_outer;
        maxy = m.r_outer;
    } else {
        for n in &m.nodes {
            minx = minx.min(n[0]);
            maxx = maxx.max(n[0]);
            miny = miny.min(n[1]);
            maxy = maxy.max(n[1]);
        }
    }
    let fit = 0.92 * (size.x / (maxx - minx)).min(size.y / (maxy - miny));
    let c0 = rect.center();
    if resp.hovered() {
        let (scroll, zoomd, mouse) = ui.input(|i| (i.smooth_scroll_delta.y, i.zoom_delta(), i.pointer.hover_pos()));
        let mut f = zoomd;
        if scroll != 0.0 {
            f *= (scroll * 0.0025).exp();
        }
        if f != 1.0 {
            let z0 = view.zoom;
            view.zoom = (view.zoom * f).clamp(0.3, 80.0);
            if let Some(mp) = mouse {
                let rel = mp - c0 - view.pan;
                let ff = view.zoom / z0;
                view.pan -= rel * (ff - 1.0);
            }
        }
    }
    if resp.dragged() {
        view.pan += resp.drag_delta();
    }
    if resp.double_clicked() {
        *view = ViewState::default();
    }
    let sc = fit * view.zoom;
    let (mx, my) = ((minx + maxx) * 0.5, (miny + maxy) * 0.5);
    let xf = |q: [f32; 2], c: f32, s: f32| {
        let x = c * q[0] - s * q[1];
        let y = s * q[0] + c * q[1];
        Pos2::new(c0.x + view.pan.x + (x - mx) * sc, c0.y + view.pan.y - (y - my) * sc)
    };
    let demag = o.show_field && o.demag && m.elem_demag.len() == m.tris.len();
    let field = o.show_field && !demag && m.elem_value.len() == m.tris.len();
    let fmax = o.field_max.max(1e-3);
    let mut scr = vec![Pos2::ZERO; m.nodes.len()];
    let contour: Vec<[f32; 2]> = if o.flux_lines { m.contours(o.line_count).to_vec() } else { Vec::new() };
    let mut fill = Mesh::default();
    let mut lines = Mesh::default();
    let nt = m.tris.len();
    fill.reserve_triangles(nt * copies as usize);
    fill.reserve_vertices(nt * 3 * copies as usize);
    let clip = rect.expand(4.0);
    for j in 0..copies {
        let ang = j as f32 * m.sector_angle;
        let (s, c) = ang.sin_cos();
        let odd = j % 2 == 1;
        let dim = o.dim_copies && j > 0 && copies > 1;
        for (i, n) in m.nodes.iter().enumerate() {
            scr[i] = xf(*n, c, s);
        }
        for t in 0..nt {
            let tr = m.tris[t];
            let (a, b, cc) = (scr[tr[0] as usize], scr[tr[1] as usize], scr[tr[2] as usize]);
            let bb = Rect::from_two_pos(a, b).union(Rect::from_two_pos(cc, cc));
            if !clip.intersects(bb) {
                continue;
            }
            let mut col = if field {
                field_color(m.elem_value[t] / fmax)
            } else if demag {
                let v = m.elem_demag[t];
                if v.is_finite() {
                    demag_color(v / m.demag_max.max(1e-3))
                } else {
                    let c = if odd { m.color_odd[t] } else { m.color_even[t] };
                    let c = if c == Color32::TRANSPARENT { pal.canvas_air } else { c };
                    mix(c, pal.canvas_bg, 0.55)
                }
            } else if odd {
                m.color_odd[t]
            } else {
                m.color_even[t]
            };
            if col == Color32::TRANSPARENT {
                col = pal.canvas_air;
            }
            if dim {
                col = mix(col, pal.canvas_bg, 0.38);
            }
            let i = fill.vertices.len() as u32;
            fill.colored_vertex(a, col);
            fill.colored_vertex(b, col);
            fill.colored_vertex(cc, col);
            fill.add_triangle(i, i + 1, i + 2);
        }
        if o.show_mesh {
            let ec = if field { Color32::from_black_alpha(70) } else { pal.mesh_edge };
            for e in &m.edges {
                push_line(&mut lines, scr[e[0] as usize], scr[e[1] as usize], 0.8, ec);
            }
        }
        let oc = if field { pal.outline_field } else { pal.outline };
        let oc = if dim && !field { with_alpha(oc, 0.6) } else { oc };
        for e in &m.outline {
            push_line(&mut lines, scr[e[0] as usize], scr[e[1] as usize], if field { 1.0 } else { 1.3 }, oc);
        }
        if !contour.is_empty() {
            let lc = Color32::from_white_alpha(if dim { 130 } else { 215 });
            for seg in contour.chunks_exact(2) {
                push_line(&mut lines, xf(seg[0], c, s), xf(seg[1], c, s), 1.1, lc);
            }
        }
    }
    painter.add(Shape::mesh(fill));
    painter.add(Shape::mesh(lines));
    if field {
        // colour bar
        let h = (size.y * 0.5).min(220.0);
        let w = 14.0;
        let b0 = Pos2::new(rect.right() - 74.0, rect.top() + 18.0);
        let card = Rect::from_min_size(b0 - Vec2::new(12.0, 10.0), Vec2::new(70.0, h + 44.0));
        painter.rect_filled(card, CornerRadius::same(10), with_alpha(pal.card, 0.9));
        let steps = 48;
        let mut bar = Mesh::default();
        for i in 0..steps {
            let y0 = b0.y + h - h * i as f32 / steps as f32;
            let y1 = b0.y + h - h * (i + 1) as f32 / steps as f32;
            let r = Rect::from_min_max(Pos2::new(b0.x, y1), Pos2::new(b0.x + w, y0));
            bar.add_colored_rect(r, field_color((i as f32 + 0.5) / steps as f32));
        }
        painter.add(Shape::mesh(bar));
        painter.rect_stroke(
            Rect::from_min_size(b0, Vec2::new(w, h)),
            CornerRadius::ZERO,
            Stroke::new(1.0, pal.overlay_muted),
            StrokeKind::Outside,
        );
        for i in 0..=4 {
            let y = b0.y + h - h * i as f32 / 4.0;
            painter.text(
                Pos2::new(b0.x + w + 6.0, y),
                Align2::LEFT_CENTER,
                format!("{:.1}", o.field_max * i as f32 / 4.0),
                regular(11.5),
                pal.overlay_text,
            );
        }
        painter.text(Pos2::new(b0.x - 2.0, b0.y + h + 14.0), Align2::LEFT_CENTER, "|B| (T)", regular(11.5), pal.overlay_text);
    }
    if demag {
        let h = (size.y * 0.5).min(220.0);
        let w = 14.0;
        let b0 = Pos2::new(rect.right() - 92.0, rect.top() + 18.0);
        let card = Rect::from_min_size(b0 - Vec2::new(12.0, 10.0), Vec2::new(88.0, h + 60.0));
        painter.rect_filled(card, CornerRadius::same(6), with_alpha(pal.card, 0.92));
        // scale from -0.25 knee (red) to one knee field of margin
        let lo = -0.25f32;
        let steps = 48;
        let mut bar = Mesh::default();
        for i in 0..steps {
            let y0 = b0.y + h - h * i as f32 / steps as f32;
            let y1 = b0.y + h - h * (i + 1) as f32 / steps as f32;
            let r = Rect::from_min_max(Pos2::new(b0.x, y1), Pos2::new(b0.x + w, y0));
            bar.add_colored_rect(r, demag_color(lo + (1.0 - lo) * (i as f32 + 0.5) / steps as f32));
        }
        painter.add(Shape::mesh(bar));
        painter.rect_stroke(Rect::from_min_size(b0, Vec2::new(w, h)), CornerRadius::ZERO, Stroke::new(1.0, pal.overlay_muted), StrokeKind::Outside);
        for f in [lo, 0.0, 0.5, 1.0] {
            let y = b0.y + h - h * (f - lo) / (1.0 - lo);
            painter.text(Pos2::new(b0.x + w + 6.0, y), Align2::LEFT_CENTER, format!("{:.0}", f * m.demag_max), regular(11.5), pal.overlay_text);
        }
        painter.text(Pos2::new(b0.x - 2.0, b0.y + h + 14.0), Align2::LEFT_CENTER, "Margin", regular(11.5), pal.overlay_text);
        painter.text(Pos2::new(b0.x - 2.0, b0.y + h + 30.0), Align2::LEFT_CENTER, "(kA/m)", regular(11.5), pal.overlay_text);
    }
    painter.rect_stroke(rect, CornerRadius::same(12), Stroke::new(1.0, pal.border), StrokeKind::Inside);
    if resp.hovered() {
        ui.ctx().set_cursor_icon(if resp.dragged() { egui::CursorIcon::Grabbing } else { egui::CursorIcon::Grab });
    }
    rect
}
