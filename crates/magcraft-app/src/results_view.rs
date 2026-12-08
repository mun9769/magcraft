//! Results page: maps, waveforms, torque-speed, field, compare and table tabs, plus the run panel.
use std::sync::Arc;

use eframe::egui::{
    self, Align, Align2, Color32, ColorImage, CornerRadius, Layout, Pos2, Rect, RichText, Sense, Stroke, TextureOptions, Ui, Vec2,
};
use egui_extras::{Column, TableBuilder};
use egui_plot::{Bar, BarChart, HLine, Legend, Line, LineStyle, MarkerShape, Plot, PlotImage, PlotPoint, PlotPoints, PlotTransform, Points, VLine};
use magcraft_core::results::{grid_value, native_to_dq};
use magcraft_core::util::fmt_gp;
use magcraft_core::{best_point, CurrentMode, DriveAnalysis, SweepResult, VariantResult};

use crate::app::{file_name_of, open_in_file_manager, App, RTab, ToastKind};
use crate::canvas::draw_canvas;
use crate::icons::Icon;
use crate::theme::{bold, field_color, plasma, regular, viridis, with_alpha, Palette};
use crate::widgets as w;

// ------------------------------------------------------------------ grid helpers

/// Uniform grid of values, index ix * ny + iy.
pub struct Grid2<'a> {
    pub xs: &'a [f64],
    pub ys: &'a [f64],
    pub v: Vec<f64>,
}

impl Grid2<'_> {
    fn at(&self, ix: usize, iy: usize) -> f64 {
        self.v[ix * self.ys.len() + iy]
    }
    fn range(&self) -> Option<(f64, f64)> {
        let mut lo = f64::INFINITY;
        let mut hi = f64::NEG_INFINITY;
        for &x in &self.v {
            if x.is_finite() {
                lo = lo.min(x);
                hi = hi.max(x);
            }
        }
        (lo <= hi).then_some((lo, hi))
    }
}

pub fn nice_step(span: f64, n: usize) -> f64 {
    if span <= 0.0 || !span.is_finite() {
        return 1.0;
    }
    let raw = span / n.max(1) as f64;
    let mag = 10f64.powf(raw.log10().floor());
    let f = raw / mag;
    let m = if f < 1.5 {
        1.0
    } else if f < 3.5 {
        2.0
    } else if f < 7.5 {
        5.0
    } else {
        10.0
    };
    m * mag
}

pub fn nice_levels(lo: f64, hi: f64, n: usize) -> Vec<f64> {
    let s = nice_step(hi - lo, n);
    let mut out = Vec::new();
    let mut l = (lo / s).ceil() * s;
    while l < hi - 1e-12 * s && out.len() < 200 {
        if l > lo + 1e-12 * s {
            out.push(if l.abs() < 1e-9 * s { 0.0 } else { l });
        }
        l += s;
    }
    out
}

/// Texture with texel centres on the grid nodes (use LINEAR filtering); NaN is transparent.
fn grid_texture(ctx: &egui::Context, name: &str, g: &Grid2, lo: f64, hi: f64, cmap: fn(f32) -> Color32) -> egui::TextureHandle {
    let (nx, ny) = (g.xs.len(), g.ys.len());
    let mut px = Vec::with_capacity(nx * ny);
    for row in 0..ny {
        let iy = ny - 1 - row;
        for ix in 0..nx {
            let v = g.at(ix, iy);
            px.push(if v.is_finite() {
                cmap(((v - lo) / (hi - lo).max(1e-12)) as f32)
            } else {
                Color32::TRANSPARENT
            });
        }
    }
    ctx.load_texture(name, ColorImage::new([nx, ny], px), TextureOptions::LINEAR)
}

fn grid_image(name: &str, tex: &egui::TextureHandle, g: &Grid2) -> Option<PlotImage> {
    let (nx, ny) = (g.xs.len(), g.ys.len());
    if nx < 2 || ny < 2 {
        return None;
    }
    let (x0, x1) = (g.xs[0], g.xs[nx - 1]);
    let (y0, y1) = (g.ys[0], g.ys[ny - 1]);
    let w = (x1 - x0) * nx as f64 / (nx - 1) as f64;
    let h = (y1 - y0) * ny as f64 / (ny - 1) as f64;
    Some(PlotImage::new(name, tex.id(), PlotPoint::new((x0 + x1) / 2.0, (y0 + y1) / 2.0), Vec2::new(w as f32, h as f32)))
}

/// Marching squares; returns segments in plot coordinates.
fn contour(g: &Grid2, level: f64) -> Vec<[[f64; 2]; 2]> {
    let (nx, ny) = (g.xs.len(), g.ys.len());
    let mut out = Vec::new();
    if nx < 2 || ny < 2 {
        return out;
    }
    for i in 0..nx - 1 {
        for j in 0..ny - 1 {
            let c = [(i, j), (i + 1, j), (i + 1, j + 1), (i, j + 1)];
            let v: Vec<f64> = c.iter().map(|&(a, b)| g.at(a, b)).collect();
            if v.iter().any(|x| !x.is_finite()) {
                continue;
            }
            let mut pts: Vec<[f64; 2]> = Vec::with_capacity(4);
            for e in 0..4 {
                let (a, b) = (e, (e + 1) % 4);
                let (va, vb) = (v[a] - level, v[b] - level);
                if (va < 0.0) != (vb < 0.0) {
                    let t = va / (va - vb);
                    let pa = [g.xs[c[a].0], g.ys[c[a].1]];
                    let pb = [g.xs[c[b].0], g.ys[c[b].1]];
                    pts.push([pa[0] + (pb[0] - pa[0]) * t, pa[1] + (pb[1] - pa[1]) * t]);
                }
            }
            match pts.len() {
                2 => out.push([pts[0], pts[1]]),
                4 => {
                    let mid = (v[0] + v[1] + v[2] + v[3]) / 4.0 - level;
                    if (mid < 0.0) == (v[0] - level < 0.0) {
                        out.push([pts[0], pts[3]]);
                        out.push([pts[1], pts[2]]);
                    } else {
                        out.push([pts[0], pts[1]]);
                        out.push([pts[2], pts[3]]);
                    }
                }
                _ => {}
            }
        }
    }
    out
}

/// Paints contour segments over a plot and labels the longest piece of each level.
fn paint_contours(ui: &Ui, rect: Rect, tf: &PlotTransform, g: &Grid2, levels: &[f64], col: Color32, label: bool, fmt: &dyn Fn(f64) -> String) {
    let p = ui.painter_at(rect);
    let st = Stroke::new(1.1, col);
    for &l in levels {
        let segs = contour(g, l);
        let mut best: Option<(f32, Pos2)> = None;
        for s in &segs {
            let a = tf.position_from_point(&PlotPoint::new(s[0][0], s[0][1]));
            let b = tf.position_from_point(&PlotPoint::new(s[1][0], s[1][1]));
            p.line_segment([a, b], st);
            let len = (b - a).length();
            let m = Pos2::new((a.x + b.x) / 2.0, (a.y + b.y) / 2.0);
            if rect.shrink(24.0).contains(m) && best.is_none_or(|x| len > x.0) {
                best = Some((len, m));
            }
        }
        if label {
            if let Some((_, m)) = best {
                let t = fmt(l);
                let gal = p.layout_no_wrap(t, regular(10.5), Color32::WHITE);
                let r = Rect::from_center_size(m, gal.size() + Vec2::new(8.0, 2.0));
                p.rect_filled(r, CornerRadius::same(4), Color32::from_black_alpha(110));
                p.galley(r.min + Vec2::new(4.0, 1.0), gal, Color32::WHITE);
            }
        }
    }
}

/// Horizontal colour bar "lo [=====] hi unit"; one fixed-size widget, so it works in any layout.
fn colorbar(ui: &mut Ui, pal: &Palette, lo: f64, hi: f64, unit: &str, cmap: fn(f32) -> Color32) {
    let p = ui.painter().clone();
    let gl = p.layout_no_wrap(fmt_gp(lo, 4), regular(12.0), pal.muted);
    let gh = p.layout_no_wrap(format!("{} {unit}", fmt_gp(hi, 4)).trim_end().to_string(), regular(12.0), pal.muted);
    let bar_w = 140.0;
    let (rect, _) = ui.allocate_exact_size(Vec2::new(gl.size().x + gh.size().x + bar_w + 16.0, 18.0), Sense::hover());
    let y = rect.center().y;
    p.galley(Pos2::new(rect.left(), y - gl.size().y / 2.0), gl.clone(), pal.muted);
    let b = Rect::from_min_size(Pos2::new(rect.left() + gl.size().x + 8.0, y - 5.0), Vec2::new(bar_w, 10.0));
    let mut mesh = egui::epaint::Mesh::default();
    let n = 40;
    for i in 0..n {
        let x0 = b.left() + b.width() * i as f32 / n as f32;
        let x1 = b.left() + b.width() * (i + 1) as f32 / n as f32;
        mesh.add_colored_rect(Rect::from_min_max(Pos2::new(x0, b.top()), Pos2::new(x1, b.bottom())), cmap((i as f32 + 0.5) / n as f32));
    }
    p.add(egui::Shape::mesh(mesh));
    p.galley(Pos2::new(b.right() + 8.0, y - gh.size().y / 2.0), gh, pal.muted);
}

fn axis_names(mode: CurrentMode) -> (&'static str, &'static str) {
    match mode {
        CurrentMode::DQ => ("Id (A)", "Iq (A)"),
        CurrentMode::Polar => ("Current (A pk)", "Angle \u{03b3} (deg)"),
    }
}

fn ptr_key<T>(a: &Arc<T>) -> usize {
    Arc::as_ptr(a) as *const u8 as usize
}

/// Torque and power against speed (shared by the Drive page and the results tab).
pub fn envelope_plot(ui: &mut Ui, pal: &Palette, an: &DriveAnalysis, id: &str, height: f32) {
    let tq: Vec<[f64; 2]> = an.envelope.iter().map(|o| [o.speed, o.torque]).collect();
    let pw: Vec<[f64; 2]> = an.envelope.iter().map(|o| [o.speed, o.power / 1000.0]).collect();
    let h = (height - 8.0) / 2.0;
    let link = egui::Id::unique((id, "link"));
    Plot::new((id, "t")).grid_color(crate::theme::with_alpha(pal.muted, 0.32))
        .height(h)
        .y_axis_label("Torque (N\u{00b7}m)")
        .include_x(0.0)
        .include_y(0.0)
        .link_axis(link, [true, false])
        .link_cursor(link, [true, false])
        .legend(Legend::default().position(egui_plot::Corner::RightTop))
        .show(ui, |pu| {
            pu.line(Line::new("torque", PlotPoints::new(tq)).color(pal.accent).width(2.5).fill(0.0).fill_alpha(0.12));
            if an.base_speed > 0.0 {
                pu.vline(VLine::new("base speed", an.base_speed).color(pal.ref_line).style(LineStyle::dashed_dense()));
            }
        });
    Plot::new((id, "p")).grid_color(crate::theme::with_alpha(pal.muted, 0.32))
        .height(h)
        .x_axis_label("Speed (rpm)")
        .y_axis_label("Power (kW)")
        .include_x(0.0)
        .include_y(0.0)
        .link_axis(link, [true, false])
        .link_cursor(link, [true, false])
        .legend(Legend::default().position(egui_plot::Corner::RightBottom))
        .show(ui, |pu| {
            pu.line(Line::new("power", PlotPoints::new(pw)).color(pal.orange).width(2.5).fill(0.0).fill_alpha(0.12));
            if an.base_speed > 0.0 {
                pu.vline(VLine::new("base speed", an.base_speed).color(pal.ref_line).style(LineStyle::dashed_dense()));
            }
        });
}

impl App {
    fn current_variant(&self) -> Option<(Arc<SweepResult>, usize)> {
        let r = self.result.clone()?;
        if r.variants.is_empty() {
            return None;
        }
        let vi = self.variant.min(r.variants.len() - 1);
        Some((r, vi))
    }

    // ================================================================ right panel
    pub fn props_results(&mut self, ui: &mut Ui, pal: &Palette) {
        // runs
        let mut load: Option<std::path::PathBuf> = None;
        w::card(ui, pal, |ui| {
            w::card_header_with(ui, pal, Icon::Clock, "Runs", |ui| {
                if w::icon_button(ui, pal, Icon::Folder, "").on_hover_text("Open the results folder").clicked() {
                    let root = self.results_root();
                    let _ = std::fs::create_dir_all(&root);
                    open_in_file_manager(&root);
                }
            });
            if self.runs.is_empty() {
                ui.label(RichText::new("No saved runs for this project yet.").color(pal.muted));
            }
            for r in self.runs.iter().take(12) {
                let sel = self.result_folder.as_ref() == Some(r);
                let name = file_name_of(r);
                let pretty = if name.len() >= 15 && name.as_bytes()[8] == b'_' {
                    format!("{}-{}-{}  {}:{}:{}", &name[0..4], &name[4..6], &name[6..8], &name[9..11], &name[11..13], &name[13..15])
                } else {
                    name.clone()
                };
                let (rect, resp) = ui.allocate_exact_size(Vec2::new(ui.available_width(), 30.0), Sense::click());
                let p = ui.painter();
                if sel {
                    p.rect_filled(rect, CornerRadius::same(8), with_alpha(pal.accent, 0.13));
                } else if resp.hovered() {
                    p.rect_filled(rect, CornerRadius::same(8), with_alpha(pal.accent, 0.06));
                }
                crate::icons::paint(p, Icon::Results, Pos2::new(rect.left() + 14.0, rect.center().y), 14.0, if sel { pal.accent } else { pal.muted });
                p.text(Pos2::new(rect.left() + 30.0, rect.center().y), Align2::LEFT_CENTER, pretty, if sel { bold(13.0) } else { regular(13.0) }, pal.text);
                if resp.clicked() && !sel && !self.runner.running() {
                    load = Some(r.clone());
                }
            }
        });
        if let Some(r) = load {
            self.load_run(&r);
        }
        let Some((res, vi)) = self.current_variant() else { return };
        // design variant
        if res.variants.len() > 1 {
            w::card(ui, pal, |ui| {
                w::card_header(ui, pal, Icon::Layers, "Design");
                let cur = res.variants[vi].label.clone();
                let mut pick = None;
                egui::ComboBox::from_id_salt("variant").selected_text(cur).width(ui.available_width() - 8.0).show_ui(ui, |ui| {
                    for (k, v) in res.variants.iter().enumerate() {
                        if ui.selectable_label(k == vi, &v.label).clicked() {
                            pick = Some(k);
                        }
                    }
                });
                if let Some(k) = pick {
                    if k != vi {
                        self.variant = k;
                        self.drive = None;
                        self.map_tex = None;
                        self.sel_point = best_point(&res.variants[k], res.project.drive.current_limit);
                    }
                }
            });
        }
        let v = &res.variants[vi];
        // run info
        w::card(ui, pal, |ui| {
            w::card_header_with(ui, pal, Icon::Info, "Run", |ui| {
                if self.runner.running() {
                    w::tag(ui, "running", pal.accent);
                } else if res.cancelled {
                    w::tag(ui, "stopped", pal.warn);
                } else {
                    w::tag(ui, "complete", pal.ok);
                }
            });
            let done = v.points.iter().filter(|p| p.done).count();
            egui::Grid::new("runinfo").num_columns(2).show(ui, |ui| {
                w::kv(ui, pal, "Started", res.started.clone());
                w::kv(ui, pal, "Solved points", format!("{done} / {}", v.points.len()));
                w::kv(ui, pal, "Rotor positions", format!("{}", res.positions.len()));
                w::kv(ui, pal, "Mesh", format!("{} nodes, 1/{} model", v.nodes, v.sectors));
                if res.seconds > 0.0 {
                    w::kv(ui, pal, "Time", magcraft_core::util::duration_text(res.seconds));
                }
            });
            if !v.error.is_empty() {
                ui.label(RichText::new(&v.error).color(pal.err));
            }
        });
        // selected point
        if let Some(sp) = self.sel_point.and_then(|k| v.points.get(k)) {
            let pt = sp.clone();
            w::card(ui, pal, |ui| {
                w::card_header_with(ui, pal, Icon::Target, "Selected point", |ui| {
                    if best_point(v, res.project.drive.current_limit) == self.sel_point {
                        w::tag(ui, "best within limit", pal.ok);
                    }
                });
                let i = pt.current();
                let gamma = (-pt.id).atan2(pt.iq).to_degrees();
                egui::Grid::new("selpt").num_columns(2).show(ui, |ui| {
                    w::kv(ui, pal, "Id, Iq", format!("{} A, {} A", fmt_gp(pt.id, 4), fmt_gp(pt.iq, 4)));
                    w::kv(ui, pal, "Current, angle", format!("{:.1} A pk, {:.1}\u{00b0}", i, gamma));
                    w::kv(ui, pal, "Mean torque", RichText::new(format!("{:.2} N\u{00b7}m", pt.t_mean)).font(bold(14.0)).color(pal.accent));
                    let rp = if pt.t_mean.abs() > 1e-9 { pt.t_ripple / pt.t_mean.abs() * 100.0 } else { 0.0 };
                    w::kv(ui, pal, "Ripple (pk-pk)", format!("{:.2} N\u{00b7}m  ({rp:.1} %)", pt.t_ripple));
                    w::kv(ui, pal, "\u{03bb}d, \u{03bb}q", format!("{:.4}, {:.4} Wb", pt.ld_mean, pt.lq_mean));
                    w::kv(ui, pal, "Newton iterations (max)", format!("{}", pt.max_iterations));
                });
            });
        }
        // export
        w::card(ui, pal, |ui| {
            w::card_header(ui, pal, Icon::Copy, "Export");
            ui.horizontal_wrapped(|ui| {
                if w::icon_button(ui, pal, Icon::Table, "Copy summary CSV").clicked() {
                    ui.ctx().copy_text(res.summary_csv(vi));
                    self.toast("Summary CSV copied to the clipboard", ToastKind::Ok, 3.0);
                }
                if w::icon_button(ui, pal, Icon::Wave, "Copy waveforms CSV").clicked() {
                    ui.ctx().copy_text(res.waveforms_csv(vi));
                    self.toast("Waveforms CSV copied to the clipboard", ToastKind::Ok, 3.0);
                }
                if let Some(f) = self.result_folder.clone() {
                    if w::icon_button(ui, pal, Icon::Folder, "Show files").clicked() {
                        open_in_file_manager(&f);
                    }
                }
            });
            ui.label(RichText::new("Every run is saved as results.json plus CSV files in its own folder.").color(pal.muted).size(12.0));
        });
    }

    // ================================================================ centre
    pub fn results_view(&mut self, ui: &mut Ui) {
        let pal = self.pal.clone();
        let Some((res, vi)) = self.current_variant() else {
            w::page_header(ui, &pal, Icon::Results, "Results", "Flux maps, torque, waveforms and drive performance");
            if self.runner.running() {
                w::empty_state(ui, &pal, Icon::Clock, "Preparing the sweep...", "Meshing and calibrating the d axis. The first results appear in a moment.");
            } else {
                w::empty_state(ui, &pal, Icon::Results, "No results yet", "Press Run sweep (F5) in the sidebar. Every run is saved next to the project and listed on the right.");
            }
            return;
        };
        let multi = res.variants.len() > 1;
        let mut tabs: Vec<(Option<Icon>, &str, RTab)> = vec![
            (Some(Icon::Map), "Maps", RTab::Maps),
            (Some(Icon::Wave), "Waveforms", RTab::Waveforms),
            (Some(Icon::Speed), "Torque-speed", RTab::Drive),
            (Some(Icon::Field), "Field", RTab::Field),
        ];
        if multi {
            tabs.push((Some(Icon::Compare), "Compare", RTab::Compare));
        }
        tabs.push((Some(Icon::Table), "Table", RTab::Table));
        if !multi && self.rtab == RTab::Compare {
            self.rtab = RTab::Maps;
        }
        let items: Vec<(Option<Icon>, &str)> = tabs.iter().map(|t| (t.0, t.1)).collect();
        let folder = self.result_folder.as_ref().map(|f| file_name_of(f)).unwrap_or_default();
        let subtitle = format!("{}  \u{00b7}  run {folder}", res.variants[vi].label);
        w::page_header(ui, &pal, Icon::Results, "Results", &subtitle);
        let mut cur = tabs.iter().position(|t| t.2 == self.rtab).unwrap_or(0);
        if w::tabs(ui, &pal, &items, &mut cur) {
            self.rtab = tabs[cur].2;
        }
        ui.add_space(10.0);
        match self.rtab {
            RTab::Maps => self.tab_maps(ui, &pal, &res, vi),
            RTab::Waveforms => self.tab_waves(ui, &pal, &res, vi),
            RTab::Drive => self.tab_drive(ui, &pal, &res),
            RTab::Field => self.tab_field(ui, &pal, &res),
            RTab::Compare => self.tab_compare(ui, &pal, &res),
            RTab::Table => self.tab_table(ui, &pal, &res, vi),
        }
    }

    fn tab_maps(&mut self, ui: &mut Ui, pal: &Palette, res: &Arc<SweepResult>, vi: usize) {
        let v = &res.variants[vi];
        let mode = res.mode();
        let (n1, n2) = (res.axis1.len(), res.axis2.len());
        let names = ["Mean torque", "Torque ripple", "Flux linkage \u{03bb}d", "Flux linkage \u{03bb}q"];
        let units = ["N\u{00b7}m", "N\u{00b7}m pk-pk", "Wb", "Wb"];
        if self.map_q > 3 {
            self.map_q = 0;
        }
        ui.horizontal(|ui| {
            let mut q = self.map_q;
            if w::segmented(ui, pal, &[(None, "Torque"), (None, "Ripple"), (None, "\u{03bb}d"), (None, "\u{03bb}q")], &mut q) {
                self.map_q = q;
                self.map_tex = None;
            }
            ui.with_layout(Layout::right_to_left(Align::Center), |ui| {
                ui.label(RichText::new("Click the map to pick a point").color(pal.muted).size(12.5));
            });
        });
        ui.add_space(8.0);
        let q = self.map_q;
        let grid = Grid2 { xs: &res.axis1, ys: &res.axis2, v: (0..n1).flat_map(|i| (0..n2).map(move |j| (i, j))).map(|(i, j)| grid_value(v, i, j, n2, q)).collect() };
        let Some((lo, hi)) = grid.range() else {
            w::empty_state(ui, pal, Icon::Clock, "Waiting for the first points", "The map fills in while the sweep runs.");
            return;
        };
        let cmap: fn(f32) -> Color32 = if q == 1 { plasma } else { viridis };
        let key = format!("{}-{vi}-{q}-{}", ptr_key(res), self.theme.key());
        if self.map_tex.as_ref().map(|t| &t.0) != Some(&key) {
            let t = grid_texture(ui.ctx(), "map", &grid, lo, hi, cmap);
            self.map_tex = Some((key, t));
        }
        let tex = self.map_tex.as_ref().unwrap().1.clone();
        // MTPA overlay (torque map, dq mode)
        if q == 0 && mode == CurrentMode::DQ && !self.runner.running() {
            self.ensure_drive();
        }
        let mtpa: Vec<[f64; 2]> = if q == 0 && mode == CurrentMode::DQ {
            self.drive.as_ref().map(|d| d.mtpa.iter().map(|o| [o.id, o.iq]).collect()).unwrap_or_default()
        } else {
            Vec::new()
        };
        let lim = res.project.drive.current_limit;
        let sel = self.sel_point;
        let all_pts: Vec<[f64; 2]> = (0..n1).flat_map(|i| (0..n2).map(move |j| (i, j))).filter(|&(i, j)| v.points.get(i * n2 + j).is_some_and(|p| p.done)).map(|(i, j)| [res.axis1[i], res.axis2[j]]).collect();
        let (xl, yl) = axis_names(mode);
        let levels = nice_levels(lo, hi, 10);
        w::card(ui, pal, |ui| {
            w::card_header_with(ui, pal, Icon::Map, names[q], |ui| colorbar(ui, pal, lo, hi, units[q], cmap));
            let h = ui.available_height().max(260.0) - 6.0;
            let resp = Plot::new("map").grid_color(crate::theme::with_alpha(pal.muted, 0.32))
                .height(h)
                                .x_axis_label(xl)
                .y_axis_label(yl)
                .show_grid(false)
                .allow_double_click_reset(true)
                .label_formatter(move |hp| {
                    let p = match hp {
                        egui_plot::HoverPosition::NearDataPoint { position, .. } => position,
                        egui_plot::HoverPosition::Elsewhere { position } => position,
                    };
                    Some(format!("{} {:.1}\n{} {:.1}", xl, p.x, yl, p.y))
                })
                .legend(Legend::default().position(egui_plot::Corner::RightTop))
                .show(ui, |pu| {
                    if let Some(img) = grid_image("", &tex, &grid) {
                        pu.image(img);
                    }
                    pu.points(Points::new("", PlotPoints::new(all_pts)).color(Color32::from_white_alpha(140)).radius(1.6));
                    match mode {
                        CurrentMode::DQ => {
                            let (gx0, gx1) = (res.axis1[0].min(res.axis1[n1 - 1]), res.axis1[0].max(res.axis1[n1 - 1]));
                            let (gy0, gy1) = (res.axis2[0].min(res.axis2[n2 - 1]), res.axis2[0].max(res.axis2[n2 - 1]));
                            let c: Vec<[f64; 2]> = (0..=720)
                                .map(|i| {
                                    let a = std::f64::consts::TAU * i as f64 / 720.0;
                                    [lim * a.cos(), lim * a.sin()]
                                })
                                .filter(|q| q[0] >= gx0 - 1e-9 && q[0] <= gx1 + 1e-9 && q[1] >= gy0 - 1e-9 && q[1] <= gy1 + 1e-9)
                                .collect();
                            pu.line(Line::new("current limit", PlotPoints::new(c)).color(pal.red).width(1.8).style(LineStyle::dashed_dense()));
                        }
                        CurrentMode::Polar => pu.vline(VLine::new("current limit", lim).color(pal.red).width(1.8).style(LineStyle::dashed_dense())),
                    }
                    if !mtpa.is_empty() {
                        pu.line(Line::new("MTPA", PlotPoints::new(mtpa)).color(Color32::WHITE).width(2.2));
                    }
                    if let Some(sp) = sel.and_then(|k| v.points.get(k)) {
                        let (i, j) = (sel.unwrap() / n2.max(1), sel.unwrap() % n2.max(1));
                        let pos = if i < n1 && j < n2 { [res.axis1[i], res.axis2[j]] } else { [sp.id, sp.iq] };
                        pu.points(Points::new("selected", PlotPoints::new(vec![pos])).shape(MarkerShape::Circle).radius(7.0).color(pal.red).filled(false));
                        pu.points(Points::new("", PlotPoints::new(vec![pos])).radius(3.0).color(pal.red));
                    }
                    let mut pick = None;
                    if pu.response().clicked() {
                        if let Some(c) = pu.pointer_coordinate() {
                            let b = pu.plot_bounds();
                            let (sx, sy) = ((b.max()[0] - b.min()[0]).max(1e-9), (b.max()[1] - b.min()[1]).max(1e-9));
                            let mut best = (f64::MAX, None);
                            for i in 0..n1 {
                                for j in 0..n2 {
                                    if !v.points.get(i * n2 + j).is_some_and(|p| p.done) {
                                        continue;
                                    }
                                    let d = ((res.axis1[i] - c.x) / sx).powi(2) + ((res.axis2[j] - c.y) / sy).powi(2);
                                    if d < best.0 {
                                        best = (d, Some(i * n2 + j));
                                    }
                                }
                            }
                            pick = best.1;
                        }
                    }
                    pick
                });
            let fmt = |x: f64| fmt_gp(x, 4);
            paint_contours(ui, resp.response.rect, &resp.transform, &grid, &levels, Color32::from_white_alpha(150), true, &fmt);
            if let Some(k) = resp.inner {
                self.sel_point = Some(k);
                self.field = None;
            }
        });
    }

    fn tab_waves(&mut self, ui: &mut Ui, pal: &Palette, res: &Arc<SweepResult>, vi: usize) {
        let v = &res.variants[vi];
        let Some(pt) = self.sel_point.and_then(|k| v.points.get(k)).filter(|p| p.done) else {
            w::empty_state(ui, pal, Icon::Wave, "Pick an operating point", "Select a point on the Maps tab or in the Table.");
            return;
        };
        let gamma = (-pt.id).atan2(pt.iq).to_degrees();
        ui.horizontal(|ui| {
            w::tag(ui, &format!("Id {} A", fmt_gp(pt.id, 4)), pal.accent);
            w::tag(ui, &format!("Iq {} A", fmt_gp(pt.iq, 4)), pal.accent);
            w::tag(ui, &format!("I {:.1} A, \u{03b3} {:.1}\u{00b0}", pt.current(), gamma), pal.blue);
            w::tag(ui, &format!("T {:.2} N\u{00b7}m", pt.t_mean), pal.orange);
        });
        ui.add_space(8.0);
        let link = egui::Id::unique("wave_link");
        let half = (ui.available_height() - 14.0) / 2.0;
        let xs = &pt.phi;
        let mk = |ys: &Vec<f64>| -> Vec<[f64; 2]> { xs.iter().zip(ys).map(|(x, y)| [*x, *y]).collect() };
        w::card(ui, pal, |ui| {
            w::card_header_with(ui, pal, Icon::Wave, "Torque", |ui| {
                let rp = if pt.t_mean.abs() > 1e-9 { pt.t_ripple / pt.t_mean.abs() * 100.0 } else { 0.0 };
                w::tag(ui, &format!("ripple {:.2} N\u{00b7}m ({rp:.1} %)", pt.t_ripple), pal.violet);
            });
            Plot::new("wt").grid_color(crate::theme::with_alpha(pal.muted, 0.32))
                .height((half - 60.0).max(140.0))
                .y_axis_label("N\u{00b7}m")
                .link_axis(link, [true, false])
                .link_cursor(link, [true, false])
                .legend(Legend::default().position(egui_plot::Corner::RightBottom))
                .show(ui, |pu| {
                    pu.line(Line::new("torque", PlotPoints::new(mk(&pt.torque))).color(pal.accent).width(2.2));
                    pu.hline(HLine::new("mean", pt.t_mean).color(pal.ref_line).style(LineStyle::dashed_dense()));
                });
        });
        ui.add_space(10.0);
        let mut dq = ui.ctx().data(|d| d.get_temp::<usize>(egui::Id::unique("wave_dq")).unwrap_or(0));
        w::card(ui, pal, |ui| {
            w::card_header_with(ui, pal, Icon::Winding, "Flux linkage", |ui| {
                if w::segmented(ui, pal, &[(None, "Phases a b c"), (None, "d / q")], &mut dq) {
                    ui.ctx().data_mut(|d| d.insert_temp(egui::Id::unique("wave_dq"), dq));
                }
            });
            Plot::new("wl").grid_color(crate::theme::with_alpha(pal.muted, 0.32))
                .height((ui.available_height() - 4.0).max(140.0))
                .x_axis_label("Rotor position (deg elec)")
                .y_axis_label("Wb")
                .link_axis(link, [true, false])
                .link_cursor(link, [true, false])
                .legend(Legend::default().position(egui_plot::Corner::RightBottom))
                .show(ui, |pu| {
                    if dq == 0 {
                        for (k, (n, y)) in [("a", &pt.lam_a), ("b", &pt.lam_b), ("c", &pt.lam_c)].iter().enumerate() {
                            pu.line(Line::new(format!("\u{03bb}{n}"), PlotPoints::new(mk(y))).color(pal.phase_line[k]).width(2.0));
                        }
                    } else {
                        pu.line(Line::new("\u{03bb}d", PlotPoints::new(mk(&pt.lam_d))).color(pal.blue).width(2.0));
                        pu.line(Line::new("\u{03bb}q", PlotPoints::new(mk(&pt.lam_q))).color(pal.red).width(2.0));
                    }
                });
        });
    }

    fn tab_drive(&mut self, ui: &mut Ui, pal: &Palette, res: &Arc<SweepResult>) {
        self.ensure_drive();
        let Some(an) = self.drive.clone() else { return };
        if an.envelope.is_empty() {
            w::empty_state(ui, pal, Icon::Speed, "No torque-speed curve", if an.note.is_empty() { "Not enough solved points yet." } else { &an.note });
            return;
        }
        let pmax = an.envelope.iter().fold(0.0f64, |m, o| m.max(o.power));
        let vmax = an.voltage_limit;
        let tiles = [
            (Icon::Bolt, pal.orange, format!("{:.1} N\u{00b7}m", an.max_torque), "Peak torque"),
            (Icon::Speed, pal.accent, format!("{:.0} rpm", an.base_speed), "Base speed"),
            (Icon::Drive, pal.blue, format!("{:.1} kW", pmax / 1000.0), "Peak power"),
            (Icon::Wave, pal.violet, format!("{:.0} V, {:.0} A", vmax, an.current_limit), "Phase limits (peak)"),
        ];
        let n = tiles.len() as f32;
        let wd = ((ui.available_width() - 12.0 * (n - 1.0)) / n).floor();
        ui.horizontal(|ui| {
            ui.spacing_mut().item_spacing.x = 12.0;
            for (ic, c, v, l) in &tiles {
                w::stat_tile(ui, pal, *ic, *c, v, l, wd);
            }
        });
        ui.add_space(12.0);
        if !an.note.is_empty() {
            ui.label(RichText::new(&an.note).color(pal.warn).size(12.5));
        }
        let h = ui.available_height().max(300.0) - 4.0;
        let half_w = (ui.available_width() - 12.0) / 2.0;
        ui.horizontal(|ui| {
            ui.spacing_mut().item_spacing.x = 12.0;
            ui.vertical(|ui| {
                ui.set_width(half_w);
                w::card(ui, pal, |ui| {
                    w::card_header(ui, pal, Icon::Speed, "Torque and power");
                    envelope_plot(ui, pal, &an, "env", h - 70.0);
                });
            });
            ui.vertical(|ui| {
                ui.set_width(half_w);
                w::card(ui, pal, |ui| {
                    let ns = an.map_speed.len();
                    let nt = an.map_torque.len();
                    let grid = Grid2 { xs: &an.map_speed, ys: &an.map_torque, v: an.map_eff.clone() };
                    let range = if ns >= 2 && nt >= 2 && grid.v.len() == ns * nt { grid.range() } else { None };
                    // efficiency maps read best with the low end clipped
                    let range = range.map(|(lo, hi)| (if hi > 85.0 { lo.max(80.0) } else { lo }, hi));
                    w::card_header(ui, pal, Icon::Map, "Efficiency (copper loss only)");
                    if let Some((lo, hi)) = range {
                        colorbar(ui, pal, lo, hi, "%", viridis);
                    }
                    let Some((lo, hi)) = range else {
                        ui.label(RichText::new("No efficiency map for this run.").color(pal.muted));
                        return;
                    };
                    let key = format!("{}-{}-{}", ptr_key(res), self.variant, self.theme.key());
                    if self.eff_tex.as_ref().map(|t| &t.0) != Some(&key) {
                        self.eff_tex = Some((key, grid_texture(ui.ctx(), "eff", &grid, lo, hi, viridis)));
                    }
                    let tex = self.eff_tex.as_ref().unwrap().1.clone();
                    let env: Vec<[f64; 2]> = an.envelope.iter().map(|o| [o.speed, o.torque]).collect();
                    let levels: Vec<f64> = [80.0, 85.0, 90.0, 92.0, 94.0, 95.0, 96.0, 97.0, 98.0, 99.0].into_iter().filter(|l| *l > lo && *l < hi).collect();
                    let resp = Plot::new("eff").grid_color(crate::theme::with_alpha(pal.muted, 0.32))
                        .height(h - 96.0)
                        .x_axis_label("Speed (rpm)")
                        .y_axis_label("Torque (N\u{00b7}m)")
                        .show_grid(false)
                        .include_x(0.0)
                        .include_y(0.0)
                        .show(ui, |pu| {
                            if let Some(img) = grid_image("efficiency", &tex, &grid) {
                                pu.image(img);
                            }
                            pu.line(Line::new("envelope", PlotPoints::new(env)).color(pal.ref_line).width(2.0));
                        });
                    let fmt = |x: f64| format!("{x:.0} %");
                    paint_contours(ui, resp.response.rect, &resp.transform, &grid, &levels, Color32::from_white_alpha(170), true, &fmt);
                });
            });
        });
    }

    fn tab_field(&mut self, ui: &mut Ui, pal: &Palette, res: &Arc<SweepResult>) {
        let n = res.positions.len();
        if n == 0 || self.sel_point.is_none() {
            w::empty_state(ui, pal, Icon::Field, "Pick an operating point", "Select a point on the Maps tab, then come back here.");
            return;
        }
        // playback
        if self.field_play && !self.field_busy() && self.time - self.field_play_t > 0.06 && n > 1 {
            self.field_pos = (self.field_pos + 1) % n;
            self.field_play_t = self.time;
        }
        if self.field_play {
            ui.ctx().request_repaint();
        }
        self.request_field();
        ui.horizontal(|ui| {
            let ic = if self.field_play { Icon::Pause } else { Icon::Play };
            if w::primary_button(ui, pal, ic, if self.field_play { "Pause" } else { "Play" }, Vec2::new(96.0, 30.0), n > 1).clicked() {
                self.field_play = !self.field_play;
            }
            ui.add_space(6.0);
            let mut k = self.field_pos.min(n - 1);
            ui.spacing_mut().slider_width = (ui.available_width() - 560.0).clamp(120.0, 600.0);
            ui.visuals_mut().widgets.inactive.bg_fill = crate::theme::mix(pal.border, pal.muted, 0.2);
            ui.visuals_mut().widgets.inactive.bg_stroke = Stroke::new(1.5, pal.accent);
            ui.visuals_mut().widgets.hovered.bg_fill = pal.card;
            let r = ui.add(
                egui::Slider::new(&mut k, 0..=n - 1)
                    .show_value(false)
                    .trailing_fill(true)
                    .handle_shape(egui::style::HandleShape::Circle),
            );
            if r.changed() {
                self.field_pos = k;
                self.field_play = false;
            }
            ui.label(RichText::new(format!("{:.1}\u{00b0} elec", res.positions[k])).font(bold(13.0)));
            ui.add_space(10.0);
            w::toggle(ui, pal, &mut self.field_canvas.flux_lines, "Flux lines");
            w::toggle(ui, pal, &mut self.field_canvas.show_field, "|B| colours");
            w::toggle(ui, pal, &mut self.field_canvas.full_machine, "Full");
            if self.field_busy() {
                ui.add(egui::Spinner::new().size(16.0).color(pal.accent));
            }
        });
        ui.add_space(8.0);
        let size = ui.available_size();
        let opts = self.field_canvas;
        let mut view = self.field_view;
        if let Some(f) = &mut self.field {
            if !f.error.is_empty() && f.draw.nodes.is_empty() {
                let e = f.error.clone();
                w::empty_state(ui, pal, Icon::Warn, "Field solution failed", &e);
                return;
            }
            let (t, phi, bmax) = (f.torque, f.phi, f.bmax);
            let rect = draw_canvas(ui, pal, &mut f.draw, &opts, &mut view, size);
            let p = ui.painter_at(rect);
            let mut y = rect.top() + 12.0;
            for (k, s) in [
                format!("Position {:.1}\u{00b0} elec", phi),
                format!("Torque {:.2} N\u{00b7}m (full machine)", t),
                format!("Peak |B| {:.2} T", bmax),
            ]
            .iter()
            .enumerate()
            {
                let r = w::overlay_pill(&p, pal, Pos2::new(rect.left() + 12.0, y), s, if k == 1 { pal.accent } else { pal.overlay_text });
                y = r.bottom() + 6.0;
            }
        } else {
            ui.centered_and_justified(|ui| {
                ui.add(egui::Spinner::new().size(28.0).color(pal.accent));
            });
        }
        self.field_view = view;
        let _ = field_color;
    }

    fn tab_compare(&mut self, ui: &mut Ui, pal: &Palette, res: &Arc<SweepResult>) {
        let lim = res.project.drive.current_limit;
        let rows: Vec<(String, f64, f64, f64, String)> = res
            .variants
            .iter()
            .map(|v: &VariantResult| {
                let b = best_point(v, lim).and_then(|k| v.points.get(k));
                let t = b.map(|p| p.t_mean).unwrap_or(f64::NAN);
                let r = b.map(|p| p.t_ripple).unwrap_or(f64::NAN);
                let rp = b.map(|p| if p.t_mean.abs() > 1e-9 { p.t_ripple / p.t_mean.abs() * 100.0 } else { 0.0 }).unwrap_or(f64::NAN);
                (v.label.clone(), t, r, rp, v.error.clone())
            })
            .collect();
        let half_w = (ui.available_width() - 12.0) / 2.0;
        let h = (ui.available_height() * 0.55).max(240.0);
        ui.horizontal(|ui| {
            ui.spacing_mut().item_spacing.x = 12.0;
            for (k, (title, ic, col, unit)) in [("Peak torque within the current limit", Icon::Bolt, pal.accent, "N\u{00b7}m"), ("Torque ripple at that point", Icon::Wave, pal.violet, "%")].into_iter().enumerate() {
                ui.vertical(|ui| {
                    ui.set_width(half_w);
                    w::card(ui, pal, |ui| {
                        w::card_header(ui, pal, ic, title);
                        let bars: Vec<Bar> = rows
                            .iter()
                            .enumerate()
                            .map(|(i, r)| Bar::new(i as f64, if k == 0 { r.1 } else { r.3 }).name(&r.0).width(0.6).fill(with_alpha(col, 0.85)))
                            .collect();
                        let labels: Vec<String> = rows.iter().map(|r| r.0.clone()).collect();
                        Plot::new(("cmp", k)).grid_color(crate::theme::with_alpha(pal.muted, 0.32))
                            .height(h - 60.0)
                            .y_axis_label(unit)
                            .include_y(0.0)
                            .show_grid([false, true])
                            .allow_drag(false)
                            .allow_zoom(false)
                            .allow_scroll(false)
                            .x_axis_formatter(move |g, _| {
                                let i = g.value.round();
                                if (g.value - i).abs() < 1e-6 && i >= 0.0 && (i as usize) < labels.len() {
                                    let l = &labels[i as usize];
                                    l.split('=').nth(1).map(|s| s.trim().to_string()).unwrap_or_else(|| l.clone())
                                } else {
                                    String::new()
                                }
                            })
                            .x_grid_spacer(egui_plot::uniform_grid_spacer(|_| [1.0, 1.0, 1.0]))
                            .show(ui, |pu| pu.bar_chart(BarChart::new(title, bars).color(col)));
                    });
                });
            }
        });
        ui.add_space(12.0);
        w::card(ui, pal, |ui| {
            w::card_header(ui, pal, Icon::Table, "Designs");
            egui::Grid::new("cmp_tab").num_columns(4).striped(true).spacing([24.0, 6.0]).show(ui, |ui| {
                for hdr in ["Design", "Peak torque (N\u{00b7}m)", "Ripple (N\u{00b7}m)", "Ripple (%)"] {
                    ui.label(RichText::new(hdr).font(bold(13.0)));
                }
                ui.end_row();
                for (k, r) in rows.iter().enumerate() {
                    let sel = k == self.variant;
                    if ui.selectable_label(sel, &r.0).clicked() && !sel {
                        self.variant = k;
                        self.drive = None;
                        self.map_tex = None;
                        self.sel_point = best_point(&res.variants[k], lim);
                    }
                    if r.1.is_finite() {
                        ui.label(format!("{:.2}", r.1));
                        ui.label(format!("{:.2}", r.2));
                        ui.label(format!("{:.1}", r.3));
                    } else {
                        let why = if r.4.is_empty() { "not solved".to_string() } else { r.4.clone() };
                        ui.label(RichText::new("\u{2013}").color(pal.muted));
                        ui.label(RichText::new("\u{2013}").color(pal.muted));
                        ui.label(RichText::new("\u{2013}").color(pal.muted));
                        w::tag(ui, "failed", pal.err).on_hover_text(why);
                    }
                    ui.end_row();
                }
            });
        });
    }

    fn tab_table(&mut self, ui: &mut Ui, pal: &Palette, res: &Arc<SweepResult>, vi: usize) {
        let v = &res.variants[vi];
        let polar = res.mode() == CurrentMode::Polar;
        let n2 = res.axis2.len().max(1);
        let tmax = v.points.iter().filter(|p| p.done).fold(0.0f64, |m, p| m.max(p.t_mean.abs()));
        let mut pick = None;
        w::card(ui, pal, |ui| {
            w::card_header_with(ui, pal, Icon::Table, "Operating points", |ui| {
                ui.label(RichText::new(format!("{} points", v.points.len())).color(pal.muted).size(12.5));
            });
            let sel = self.sel_point;
            let mut tb = TableBuilder::new(ui)
                .striped(true)
                .sense(Sense::click())
                .cell_layout(Layout::right_to_left(Align::Center))
                .column(Column::exact(44.0));
            let ncols = if polar { 11 } else { 9 };
            for _ in 1..ncols {
                tb = tb.column(Column::remainder().at_least(70.0));
            }
            tb.header(26.0, |mut h| {
                let mut cols: Vec<&str> = vec!["#"];
                if polar {
                    cols.extend(["I (A)", "\u{03b3} (\u{00b0})"]);
                }
                cols.extend(["Id (A)", "Iq (A)", "Torque (N\u{00b7}m)", "Ripple (N\u{00b7}m)", "Ripple (%)", "\u{03bb}d (Wb)", "\u{03bb}q (Wb)", "Iter."]);
                for c in cols {
                    h.col(|ui| {
                        ui.label(RichText::new(c).font(bold(12.5)));
                    });
                }
            })
            .body(|body| {
                body.rows(24.0, v.points.len(), |mut row| {
                    let k = row.index();
                    let p = &v.points[k];
                    row.set_selected(sel == Some(k));
                    let txt = |ui: &mut Ui, s: String| {
                        ui.label(RichText::new(s).size(12.5));
                    };
                    row.col(|ui| txt(ui, format!("{}", k + 1)));
                    if polar {
                        let (i, j) = (k / n2, k % n2);
                        row.col(|ui| txt(ui, fmt_gp(res.axis1.get(i).copied().unwrap_or(0.0), 5)));
                        row.col(|ui| txt(ui, fmt_gp(res.axis2.get(j).copied().unwrap_or(0.0), 5)));
                    }
                    row.col(|ui| txt(ui, fmt_gp(p.id, 5)));
                    row.col(|ui| txt(ui, fmt_gp(p.iq, 5)));
                    if p.done {
                        let rp = if p.t_mean.abs() > 0.02 * tmax { format!("{:.1}", p.t_ripple / p.t_mean.abs() * 100.0) } else { "\u{2013}".into() };
                        row.col(|ui| txt(ui, format!("{:.3}", p.t_mean)));
                        row.col(|ui| txt(ui, format!("{:.3}", p.t_ripple)));
                        row.col(|ui| txt(ui, rp.clone()));
                        row.col(|ui| txt(ui, format!("{:.5}", p.ld_mean)));
                        row.col(|ui| txt(ui, format!("{:.5}", p.lq_mean)));
                        row.col(|ui| txt(ui, format!("{}", p.max_iterations)));
                    } else {
                        for _ in 0..6 {
                            row.col(|ui| {
                                ui.label(RichText::new("\u{2013}").color(pal.muted));
                            });
                        }
                    }
                    if row.response().clicked() && p.done {
                        pick = Some(k);
                    }
                });
            });
        });
        if let Some(k) = pick {
            self.sel_point = Some(k);
            self.field = None;
        }
        let _ = native_to_dq;
    }
}
