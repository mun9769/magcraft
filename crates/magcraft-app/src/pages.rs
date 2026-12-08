//! Property panel (right) and main area (centre) of every page except Results.
use eframe::egui::{self, Align, Align2, Color32, CornerRadius, DragValue, Layout, Pos2, Rect, RichText, Sense, Stroke, Ui, Vec2};
use egui_plot::{Legend, Line, Plot, PlotPoints, Points};
use magcraft_core::materials::material_names;
use magcraft_core::sweep::{design_variants, solve_counts, sweep_positions};
use magcraft_core::util::{default_threads, fmt_g, join_list, parse_list};
use magcraft_core::winding::{phase_name, sector_symmetry, winding_factor, winding_layout};
use magcraft_core::{
    check_geometry, find_material, find_param, library, params, params_in, template_machine, CurrentMode, Material,
    MaterialKind, Priority, Project, RotorType, MU0,
};

use crate::app::{App, Page};
use crate::canvas::{draw_canvas, CanvasOptions, ViewState};
use crate::icons::{paint, Icon};
use crate::theme::{bold, regular, with_alpha, Palette, PHASE};
use crate::widgets as w;

/// Edits every visible parameter of `group`. Returns (changed, geometry changed).
pub fn param_grid(ui: &mut Ui, pal: &Palette, p: &mut Project, group: &str, skip: &[&str]) -> (bool, bool) {
    let mut changed = false;
    let mut geo = false;
    egui::Grid::new(("params", group)).num_columns(2).spacing([10.0, 8.0]).min_col_width(120.0).show(ui, |ui| {
        for prm in params_in(group) {
            if !prm.shown(p) || !prm.available(p) || skip.contains(&prm.key) {
                continue;
            }
            w::prop_label(ui, pal, prm.label, prm.tip);
            let mut v = prm.get(p);
            let unit = prm.unit;
            let mut dv = DragValue::new(&mut v).range(prm.lo..=prm.hi).speed((prm.step * 0.2).max(1e-4));
            if prm.integer {
                dv = dv.fixed_decimals(0).speed(0.08);
            } else {
                dv = dv.max_decimals(prm.decimals.max(1) + 2).min_decimals(prm.decimals.min(1));
            }
            if !unit.is_empty() {
                let u = w::pretty_unit(unit);
                dv = dv.suffix(if u.starts_with('\u{00b0}') { u } else { format!(" {u}") });
            }
            let r = ui.with_layout(Layout::right_to_left(Align::Center), |ui| ui.add_sized([148.0, 24.0], dv)).inner;
            if r.changed() {
                prm.set(p, v);
                changed = true;
                geo |= prm.machine || group == "Mesh";
            }
            ui.end_row();
        }
    });
    (changed, geo)
}

fn material_combo(ui: &mut Ui, id: &str, label: &str, kind: MaterialKind, value: &mut String, custom: &[Material]) -> bool {
    let mut changed = false;
    ui.label(label);
    ui.with_layout(Layout::right_to_left(Align::Center), |ui| {
        egui::ComboBox::from_id_salt(id).selected_text(value.as_str()).width(148.0).show_ui(ui, |ui| {
            for n in material_names(kind, custom) {
                if ui.selectable_label(*value == n, &n).clicked() && *value != n {
                    *value = n;
                    changed = true;
                }
            }
        });
    });
    ui.end_row();
    changed
}

fn tile_row(ui: &mut Ui, pal: &Palette, tiles: &[(Icon, Color32, String, &str)]) {
    let n = tiles.len().max(1) as f32;
    let gap = 12.0;
    let wd = ((ui.available_width() - gap * (n - 1.0)) / n).floor();
    ui.horizontal_top(|ui| {
        ui.spacing_mut().item_spacing.x = gap;
        for (ic, tint, v, c) in tiles {
            w::stat_tile(ui, pal, *ic, *tint, v, c, wd);
        }
    });
    ui.add_space(12.0);
}

fn error_card(ui: &mut Ui, pal: &Palette, errs: &[String]) {
    if errs.is_empty() {
        return;
    }
    egui::Frame::new()
        .fill(with_alpha(pal.err, if pal.light { 0.07 } else { 0.14 }))
        .stroke(Stroke::new(1.0, with_alpha(pal.err, 0.35)))
        .corner_radius(CornerRadius::same(10))
        .inner_margin(egui::Margin::same(10))
        .show(ui, |ui| {
            ui.set_width(ui.available_width());
            for e in errs.iter().take(6) {
                ui.horizontal(|ui| {
                    crate::icons::icon(ui, Icon::Warn, 14.0, pal.err);
                    ui.add(egui::Label::new(RichText::new(e).color(pal.err).size(13.0)).wrap());
                });
            }
        });
    ui.add_space(8.0);
}

impl App {
    // ================================================================ right panel
    pub fn property_panel(&mut self, ui: &mut Ui) {
        let pal = self.pal.clone();
        ui.spacing_mut().item_spacing.y = 10.0;
        match self.page {
            Page::Machine => self.props_machine(ui, &pal),
            Page::Stator => self.props_group(ui, &pal, Icon::Stator, "Stator", "Stator"),
            Page::Rotor => self.props_group(ui, &pal, Icon::Rotor, "Rotor", "Rotor"),
            Page::Winding => self.props_winding(ui, &pal),
            Page::Materials => self.props_materials(ui, &pal),
            Page::Mesh => self.props_mesh(ui, &pal),
            Page::Sweep => self.props_sweep(ui, &pal),
            Page::Drive => self.props_group(ui, &pal, Icon::Drive, "Drive limits", "Drive"),
            Page::Results => self.props_results(ui, &pal),
            Page::Welcome => {}
        }
    }

    fn props_machine(&mut self, ui: &mut Ui, pal: &Palette) {
        let Some(p) = &mut self.project else { return };
        let mut changed = (false, false);
        if p.machine.is_none() {
            w::card(ui, pal, |ui| {
                w::card_header(ui, pal, Icon::Plus, "Add a machine");
                ui.label(RichText::new("Pick a rotor type. You get sensible starting dimensions that you can then edit.").color(pal.muted));
                ui.add_space(6.0);
                let wd = ui.available_width();
                if w::primary_button(ui, pal, Icon::Rotor, "V-shape IPM", Vec2::new(wd, 36.0), true).clicked() {
                    p.machine = Some(template_machine(RotorType::VShapeIPM));
                    changed = (true, true);
                }
                ui.add_space(4.0);
                if w::primary_button(ui, pal, Icon::Machine, "Surface PM", Vec2::new(wd, 36.0), true).clicked() {
                    p.machine = Some(template_machine(RotorType::SurfacePM));
                    changed = (true, true);
                }
            });
        } else {
            w::card(ui, pal, |ui| {
                w::card_header(ui, pal, Icon::Machine, "General");
                let m = p.machine.as_mut().unwrap();
                egui::Grid::new("gen").num_columns(2).spacing([10.0, 8.0]).min_col_width(120.0).show(ui, |ui| {
                    ui.label("Name");
                    ui.with_layout(Layout::right_to_left(Align::Center), |ui| {
                        if ui.add_sized([180.0, 24.0], egui::TextEdit::singleline(&mut m.name)).changed() {
                            changed.0 = true;
                        }
                    });
                    ui.end_row();
                });
                ui.add_space(2.0);
                ui.label(RichText::new("Rotor type").color(pal.muted).size(12.5));
                let mut cur = if m.rotor.kind == RotorType::VShapeIPM { 0 } else { 1 };
                if w::segmented_sized(ui, pal, &[(Some(Icon::Rotor), "V-shape IPM"), (Some(Icon::Machine), "Surface PM")], &mut cur, 32.0, true) {
                    let kind = if cur == 0 { RotorType::VShapeIPM } else { RotorType::SurfacePM };
                    let t = template_machine(kind);
                    let old = m.rotor.clone();
                    m.rotor = t.rotor;
                    m.rotor.outer_diameter = old.outer_diameter;
                    m.rotor.shaft_diameter = old.shaft_diameter;
                    m.rotor.poles = old.poles;
                    m.rotor.material = old.material;
                    m.rotor.magnet_material = old.magnet_material;
                    changed = (true, true);
                }
                ui.add_space(4.0);
                let c = param_grid(ui, pal, p, "Machine", &[]);
                changed.0 |= c.0;
                changed.1 |= c.1;
            });
            let errs = check_geometry(p.machine.as_ref().unwrap());
            w::card(ui, pal, |ui| {
                w::card_header_with(ui, pal, Icon::Check, "Geometry check", |ui| {
                    if errs.is_empty() {
                        w::tag(ui, "OK", pal.ok);
                    } else {
                        w::tag(ui, &format!("{} issue{}", errs.len(), if errs.len() == 1 { "" } else { "s" }), pal.err);
                    }
                });
                if errs.is_empty() {
                    ui.label(RichText::new("All dimensions are consistent.").color(pal.muted));
                } else {
                    error_card(ui, pal, &errs);
                }
            });
            w::card(ui, pal, |ui| {
                w::card_header(ui, pal, Icon::Log, "Notes");
                if ui
                    .add(egui::TextEdit::multiline(&mut p.notes).desired_rows(5).desired_width(f32::INFINITY).hint_text("Design notes, sources, ideas..."))
                    .changed()
                {
                    changed.0 = true;
                }
            });
        }
        if changed.0 {
            self.mark_changed(changed.1);
        }
    }

    fn props_group(&mut self, ui: &mut Ui, pal: &Palette, ic: Icon, title: &str, group: &str) {
        let Some(p) = &mut self.project else { return };
        let mut changed = (false, false);
        w::card(ui, pal, |ui| {
            w::card_header(ui, pal, ic, title);
            let c = param_grid(ui, pal, p, group, &[]);
            changed = c;
            let custom = p.custom_materials.clone();
            if let Some(m) = p.machine.as_mut() {
                egui::Grid::new(("mat", group)).num_columns(2).spacing([10.0, 8.0]).min_col_width(120.0).show(ui, |ui| match group {
                    "Stator" => {
                        if material_combo(ui, "st_mat", "Core material", MaterialKind::Steel, &mut m.stator.material, &custom) {
                            changed = (true, true);
                        }
                    }
                    "Rotor" => {
                        if material_combo(ui, "rt_mat", "Core material", MaterialKind::Steel, &mut m.rotor.material, &custom) {
                            changed = (true, true);
                        }
                        if material_combo(ui, "mg_mat", "Magnet", MaterialKind::Magnet, &mut m.rotor.magnet_material, &custom) {
                            changed = (true, true);
                        }
                    }
                    _ => {}
                });
            }
        });
        if group == "Drive" {
            let p = self.project.as_ref().unwrap();
            let r_est = if p.drive.phase_resistance > 0.0 {
                format!("{:.4} \u{03a9} (given)", p.drive.phase_resistance)
            } else {
                "estimated from the winding".into()
            };
            w::card(ui, pal, |ui| {
                w::card_header(ui, pal, Icon::Info, "How the limits are used");
                ui.label(
                    RichText::new(
                        "The torque-speed curve follows the MTPA path up to base speed, then field-weakens along the voltage ellipse. \
                         Phase voltage limit = Vdc / \u{221a}3 (SVPWM, peak).",
                    )
                    .color(pal.muted)
                    .size(13.0),
                );
                egui::Grid::new("drv_kv").num_columns(2).show(ui, |ui| {
                    w::kv(ui, pal, "Voltage limit", format!("{:.1} V pk", p.drive.dc_voltage / 3f64.sqrt()));
                    w::kv(ui, pal, "Resistance", r_est);
                });
            });
        }
        if group == "Stator" || group == "Rotor" {
            if let Some(m) = self.project.as_ref().and_then(|p| p.machine.as_ref()) {
                let errs: Vec<String> = check_geometry(m);
                error_card(ui, pal, &errs);
            }
        }
        if changed.0 {
            self.mark_changed(changed.1);
        }
    }

    fn props_winding(&mut self, ui: &mut Ui, pal: &Palette) {
        self.props_group(ui, pal, Icon::Winding, "Winding", "Winding");
        let Some(m) = self.project.as_ref().and_then(|p| p.machine.as_ref()) else { return };
        let pp = m.pole_pairs();
        let q = m.stator.slots as f64 / (3.0 * m.rotor.poles as f64);
        let kw = winding_factor(m.stator.slots, pp, m.winding.coil_pitch);
        let (sec, anti) = sector_symmetry(m.stator.slots, pp);
        let turns = m.stator.slots as f64 / 3.0 * m.winding.turns_per_coil as f64 / m.winding.parallel_paths.max(1) as f64;
        w::card(ui, pal, |ui| {
            w::card_header(ui, pal, Icon::Info, "Winding data");
            egui::Grid::new("wd_kv").num_columns(2).show(ui, |ui| {
                w::kv(ui, pal, "Slots per pole per phase", format!("{}", fmt_g((q * 1000.0).round() / 1000.0)));
                w::kv(ui, pal, "Winding factor", format!("{kw:.4}"));
                w::kv(ui, pal, "Series turns per phase", format!("{}", fmt_g(turns)));
                w::kv(ui, pal, "Model sectors", format!("{sec}{}", if anti { " (antiperiodic)" } else { "" }));
            });
        });
    }

    fn props_mesh(&mut self, ui: &mut Ui, pal: &Palette) {
        self.props_group(ui, pal, Icon::Mesh, "Mesh", "Mesh");
        w::card(ui, pal, |ui| {
            w::card_header(ui, pal, Icon::Layers, "Display");
            w::toggle(ui, pal, &mut self.mesh_canvas.show_mesh, "Element edges");
            w::toggle(ui, pal, &mut self.mesh_canvas.full_machine, "Full machine");
        });
        w::card(ui, pal, |ui| {
            w::card_header(ui, pal, Icon::Info, "Tips");
            ui.label(
                RichText::new(
                    "The air-gap step sets the rotor-position resolution: positions are multiples of it. \
                     Smaller elements near the gap give smoother torque ripple at a higher cost.",
                )
                .color(pal.muted)
                .size(13.0),
            );
        });
    }

    fn props_sweep(&mut self, ui: &mut Ui, pal: &Palette) {
        let step = self.mesh.as_ref().map(|m| m.step_elec_deg());
        let Some(p) = &mut self.project else { return };
        let mut changed = false;
        w::card(ui, pal, |ui| {
            w::card_header(ui, pal, Icon::Sweep, "Current grid");
            let mut cur = if p.sweep.mode == CurrentMode::DQ { 0 } else { 1 };
            if w::segmented_sized(ui, pal, &[(None, "Id / Iq"), (None, "Current / angle")], &mut cur, 30.0, true) {
                p.sweep.mode = if cur == 0 { CurrentMode::DQ } else { CurrentMode::Polar };
                changed = true;
            }
            ui.add_space(2.0);
            let c = param_grid(ui, pal, p, "Sweep", &["sweep.threads", "sweep.angle_start", "sweep.angle_stop", "sweep.angle_step"]);
            changed |= c.0;
        });
        w::card(ui, pal, |ui| {
            w::card_header(ui, pal, Icon::Rotor, "Rotor positions");
            let mut q = p.clone();
            let c = {
                // only the angle rows
                let mut changed = false;
                egui::Grid::new("ang").num_columns(2).spacing([10.0, 8.0]).min_col_width(120.0).show(ui, |ui| {
                    for key in ["sweep.angle_start", "sweep.angle_stop", "sweep.angle_step"] {
                        let prm = find_param(key).unwrap();
                        w::prop_label(ui, pal, prm.label, prm.tip);
                        let mut v = prm.get(&q);
                        let r = ui
                            .with_layout(Layout::right_to_left(Align::Center), |ui| {
                                ui.add_sized(
                                    [148.0, 24.0],
                                    DragValue::new(&mut v).range(prm.lo..=prm.hi).speed(0.2).max_decimals(3).suffix(format!(" {}", w::pretty_unit(prm.unit))),
                                )
                            })
                            .inner;
                        if r.changed() {
                            prm.set(&mut q, v);
                            changed = true;
                        }
                        ui.end_row();
                    }
                });
                changed
            };
            if c {
                *p = q;
                changed = true;
            }
            if let Some(st) = step {
                let n = sweep_positions(&p.sweep, st).len();
                ui.label(RichText::new(format!("{n} positions, mesh step {:.3} deg elec", st)).color(pal.muted).size(12.5));
            }
            ui.add_space(4.0);
            if w::toggle(ui, pal, &mut p.sweep.iron_loss, "Iron loss").changed() {
                changed = true;
            }
            ui.label(
                RichText::new("Adds about 36 positions over one electrical period to every current point, so the sweep takes about twice as long. Needed for the iron loss and the full efficiency map.")
                    .color(pal.muted)
                    .size(12.0),
            );
        });
        w::card(ui, pal, |ui| {
            w::card_header(ui, pal, Icon::Layers, "Design variable");
            ui.label(RichText::new("Repeat the whole sweep for several values of one machine dimension.").color(pal.muted).size(12.5));
            let cur_label = if p.sweep.design_variable.is_empty() {
                "None".to_string()
            } else {
                find_param(&p.sweep.design_variable).map(|x| format!("{} ({})", x.label, x.group)).unwrap_or_else(|| "None".into())
            };
            let mut pick: Option<String> = None;
            egui::ComboBox::from_id_salt("dv").selected_text(cur_label).width(ui.available_width() - 8.0).show_ui(ui, |ui| {
                if ui.selectable_label(p.sweep.design_variable.is_empty(), "None").clicked() {
                    pick = Some(String::new());
                }
                for prm in params() {
                    if prm.machine && prm.available(p) && prm.shown(p) {
                        let l = format!("{} ({})", prm.label, prm.group);
                        if ui.selectable_label(p.sweep.design_variable == prm.key, l).clicked() {
                            pick = Some(prm.key.to_string());
                        }
                    }
                }
            });
            if let Some(k) = pick {
                if k != p.sweep.design_variable {
                    p.sweep.design_values.clear();
                    if let Some(prm) = find_param(&k) {
                        let v = prm.get(p);
                        p.sweep.design_values = if prm.integer {
                            vec![v - 1.0, v, v + 1.0].into_iter().map(|x| x.clamp(prm.lo, prm.hi)).collect()
                        } else {
                            let r = |x: f64| (x * 10f64.powi(prm.decimals as i32)).round() / 10f64.powi(prm.decimals as i32);
                            vec![r(v * 0.9), r(v), r(v * 1.1)]
                        };
                    }
                    p.sweep.design_variable = k;
                    self.dv_editing = false;
                    changed = true;
                }
            }
            if !p.sweep.design_variable.is_empty() {
                if !self.dv_editing {
                    self.dv_text = join_list(&p.sweep.design_values);
                }
                ui.label(RichText::new("Values (comma list or start:step:stop)").size(12.5));
                let r = ui.add(egui::TextEdit::singleline(&mut self.dv_text).desired_width(f32::INFINITY));
                self.dv_editing = r.has_focus();
                if r.changed() {
                    match parse_list(&self.dv_text) {
                        Ok(v) if !v.is_empty() => {
                            p.sweep.design_values = v;
                            changed = true;
                        }
                        _ => {}
                    }
                }
                if let Err(e) = parse_list(&self.dv_text) {
                    ui.label(RichText::new(e.0).color(pal.err).size(12.5));
                }
                ui.horizontal_wrapped(|ui| {
                    for (l, _) in design_variants(p) {
                        w::tag(ui, &l, pal.accent);
                    }
                });
            }
        });
        w::card(ui, pal, |ui| {
            w::card_header(ui, pal, Icon::Cpu, "Computer");
            egui::Grid::new("cpu").num_columns(2).spacing([10.0, 8.0]).min_col_width(120.0).show(ui, |ui| {
                w::prop_label(ui, pal, "Worker threads", "0 = logical cores - 2");
                ui.with_layout(Layout::right_to_left(Align::Center), |ui| {
                    let mut t = p.sweep.threads;
                    let r = ui.add_sized(
                        [148.0, 24.0],
                        DragValue::new(&mut t).range(0..=512).speed(0.1).custom_formatter(|v, _| {
                            if v < 0.5 { format!("auto ({})", default_threads()) } else { format!("{}", v as i64) }
                        }),
                    );
                    if r.changed() {
                        p.sweep.threads = t;
                        changed = true;
                    }
                });
                ui.end_row();
            });
            ui.label(RichText::new("Process priority").size(12.5).color(pal.muted));
            let mut cur = match p.sweep.priority {
                Priority::Low => 0,
                Priority::Normal => 1,
                Priority::High => 2,
            };
            if w::segmented_sized(ui, pal, &[(None, "Low"), (None, "Normal"), (None, "High")], &mut cur, 30.0, true) {
                p.sweep.priority = [Priority::Low, Priority::Normal, Priority::High][cur];
                changed = true;
            }
            ui.label(RichText::new("Low keeps the computer responsive while a long sweep runs.").color(pal.muted).size(12.0));
        });
        if changed {
            self.mark_changed(false);
        }
    }

    fn props_materials(&mut self, ui: &mut Ui, pal: &Palette) {
        let Some(p) = &mut self.project else { return };
        let mut changed = false;
        let mut geo = false;
        w::card(ui, pal, |ui| {
            w::card_header_with(ui, pal, Icon::Materials, "Materials", |ui| {
                if w::icon_button(ui, pal, Icon::Magnet, "Magnet").on_hover_text("New magnet (copy of the selected or N42SH)").clicked() {
                    let base = find_material(&self.mat_selected, &p.custom_materials)
                        .ok()
                        .filter(|m| m.kind == MaterialKind::Magnet)
                        .cloned()
                        .or_else(|| library().iter().find(|m| m.kind == MaterialKind::Magnet).cloned());
                    if let Some(mut m) = base {
                        let mut k = 1;
                        while find_material(&format!("My_magnet_{k}"), &p.custom_materials).is_ok() {
                            k += 1;
                        }
                        m.name = format!("My_magnet_{k}");
                        m.note = "Custom magnet".into();
                        self.mat_selected = m.name.clone();
                        p.custom_materials.push(m);
                        changed = true;
                    }
                }
                if w::icon_button(ui, pal, Icon::Plus, "Steel").on_hover_text("New steel (copy of the selected or the first library steel)").clicked() {
                    let base = find_material(&self.mat_selected, &p.custom_materials)
                        .ok()
                        .filter(|m| m.kind == MaterialKind::Steel)
                        .cloned()
                        .or_else(|| library().iter().find(|m| m.kind == MaterialKind::Steel).cloned());
                    if let Some(mut m) = base {
                        let mut k = 1;
                        while find_material(&format!("My_steel_{k}"), &p.custom_materials).is_ok() {
                            k += 1;
                        }
                        m.name = format!("My_steel_{k}");
                        m.note = "Custom steel".into();
                        self.mat_selected = m.name.clone();
                        p.custom_materials.push(m);
                        changed = true;
                    }
                }
            });
            let mut all: Vec<(Material, bool)> = library().iter().map(|m| (m.clone(), false)).collect();
            all.extend(p.custom_materials.iter().map(|m| (m.clone(), true)));
            for (m, custom) in &all {
                let sel = self.mat_selected == m.name;
                let (rect, resp) = ui.allocate_exact_size(Vec2::new(ui.available_width(), 30.0), Sense::click());
                let pp = ui.painter();
                if sel {
                    pp.rect_filled(rect, CornerRadius::same(8), with_alpha(pal.accent, 0.13));
                } else if resp.hovered() {
                    pp.rect_filled(rect, CornerRadius::same(8), with_alpha(pal.accent, 0.06));
                }
                let sw = Rect::from_center_size(Pos2::new(rect.left() + 16.0, rect.center().y), Vec2::splat(14.0));
                pp.rect_filled(sw, CornerRadius::same(4), Color32::from_rgb(m.color[0], m.color[1], m.color[2]));
                pp.text(
                    Pos2::new(rect.left() + 32.0, rect.center().y),
                    Align2::LEFT_CENTER,
                    &m.name,
                    if sel { bold(13.0) } else { regular(13.0) },
                    pal.text,
                );
                let tag = if *custom { "custom" } else { m.kind.label() };
                let g = pp.layout_no_wrap(tag.to_string(), regular(11.0), pal.muted);
                pp.galley(Pos2::new(rect.right() - 8.0 - g.size().x, rect.center().y - g.size().y / 2.0), g, pal.muted);
                if resp.clicked() {
                    self.mat_selected = m.name.clone();
                }
            }
        });
        let sel = self.mat_selected.clone();
        let ci = p.custom_materials.iter().position(|m| m.name == sel);
        let lib = library().iter().find(|m| m.name == sel).cloned();
        w::card(ui, pal, |ui| {
            match (ci, lib) {
                (Some(i), _) => {
                    w::card_header_with(ui, pal, Icon::File, "Custom material", |ui| {
                        if w::icon_button(ui, pal, Icon::Trash, "").on_hover_text("Delete this material").clicked() {
                            p.custom_materials.remove(i);
                            self.mat_selected = "Steel_NO35".into();
                            changed = true;
                            geo = true;
                        }
                    });
                    if i >= p.custom_materials.len() {
                        return;
                    }
                    let m = &mut p.custom_materials[i];
                    egui::Grid::new("matp").num_columns(2).spacing([10.0, 8.0]).min_col_width(110.0).show(ui, |ui| {
                        ui.label("Name");
                        ui.label(RichText::new(&m.name).font(bold(13.0)));
                        ui.end_row();
                        ui.label("Colour");
                        let mut c = m.color;
                        if ui.color_edit_button_srgb(&mut c).changed() {
                            m.color = c;
                            changed = true;
                        }
                        ui.end_row();
                        if m.kind == MaterialKind::Magnet {
                            ui.label("Br at 20 \u{00b0}C");
                            if ui.add(DragValue::new(&mut m.br).range(0.0..=2.0).speed(0.005).max_decimals(3).suffix(" T")).changed() {
                                changed = true;
                                geo = true;
                            }
                            ui.end_row();
                            w::prop_label(ui, pal, "Br temp. coef.", "Change of Br per kelvin, e.g. -0.12 %/K for NdFeB");
                            if ui.add(DragValue::new(&mut m.br_temp_coef).range(-1.0..=1.0).speed(0.002).max_decimals(3).suffix(" %/K")).changed() {
                                changed = true;
                                geo = true;
                            }
                            ui.end_row();
                            ui.label("Recoil \u{03bc}r");
                            if ui.add(DragValue::new(&mut m.mu_r).range(1.0..=2.0).speed(0.001).max_decimals(3)).changed() {
                                changed = true;
                                geo = true;
                            }
                            ui.end_row();
                            w::prop_label(ui, pal, "Hcj at 20 \u{00b0}C", "Intrinsic coercivity; the demagnetisation check uses a knee at 0.9 Hcj");
                            let mut h = m.hcj / 1000.0;
                            if ui.add(DragValue::new(&mut h).range(0.0..=5000.0).speed(5.0).max_decimals(0).suffix(" kA/m")).changed() {
                                m.hcj = h * 1000.0;
                                changed = true;
                            }
                            ui.end_row();
                            w::prop_label(ui, pal, "Hcj temp. coef.", "Change of Hcj per kelvin, e.g. -0.55 %/K for NdFeB, +0.3 %/K for ferrite");
                            if ui.add(DragValue::new(&mut m.hcj_temp_coef).range(-2.0..=2.0).speed(0.005).max_decimals(3).suffix(" %/K")).changed() {
                                changed = true;
                            }
                            ui.end_row();
                        }
                        if m.kind == MaterialKind::Steel {
                            w::prop_label(ui, pal, "Density", "For the steel mass and the iron loss");
                            if ui.add(DragValue::new(&mut m.density).range(1000.0..=20000.0).speed(10.0).max_decimals(0).suffix(" kg/m\u{00b3}")).changed() {
                                changed = true;
                            }
                            ui.end_row();
                            for (lab, tip, v, sp) in [
                                ("Hysteresis kh", "W/kg = kh f B\u{00b2} + kc (f B)\u{00b2} + ke (f B)^1.5", &mut m.kh, 0.0005),
                                ("Eddy current kc", "Classical eddy-current term; about \u{03c0}\u{00b2} \u{03c3} d\u{00b2} / (6 \u{03c1}) for sheet thickness d", &mut m.kc, 0.000002),
                                ("Excess ke", "Excess (anomalous) loss term", &mut m.ke, 0.00002),
                            ] {
                                w::prop_label(ui, pal, lab, tip);
                                if ui.add(DragValue::new(v).range(0.0..=1.0).speed(sp).max_decimals(6)).changed() {
                                    changed = true;
                                }
                                ui.end_row();
                            }
                        }
                    });
                    if m.kind == MaterialKind::Steel {
                        ui.label(
                            RichText::new(format!(
                                "Loss: {:.2} W/kg at 1.5 T, 50 Hz;  {:.1} W/kg at 1 T, 400 Hz",
                                m.loss_density(50.0, 1.5),
                                m.loss_density(400.0, 1.0)
                            ))
                            .color(pal.muted)
                            .size(12.0),
                        );
                        if self.bh_for != m.name {
                            self.bh_for = m.name.clone();
                            self.bh_text = m.bh.iter().map(|(h, b)| format!("{} {}", fmt_g(*h), fmt_g(*b))).collect::<Vec<_>>().join("\n");
                        }
                        ui.label(RichText::new("B-H curve: one \"H B\" pair per line (A/m, T)").size(12.5));
                        let r = ui.add(egui::TextEdit::multiline(&mut self.bh_text).code_editor().desired_rows(8).desired_width(f32::INFINITY));
                        let parsed: Option<Vec<(f64, f64)>> = self
                            .bh_text
                            .lines()
                            .filter(|l| !l.trim().is_empty())
                            .map(|l| {
                                let v: Vec<f64> = l.split([' ', '\t', ',', ';']).filter(|s| !s.is_empty()).filter_map(|s| s.parse().ok()).collect();
                                (v.len() == 2).then(|| (v[0], v[1]))
                            })
                            .collect();
                        let ok = parsed.as_ref().is_some_and(|v| v.len() >= 3 && v.windows(2).all(|w| w[1].0 > w[0].0 && w[1].1 > w[0].1));
                        if !ok {
                            ui.label(RichText::new("Needs at least 3 pairs with H and B both increasing.").color(pal.err).size(12.5));
                        } else if r.changed() {
                            m.bh = parsed.unwrap();
                            changed = true;
                            geo = true;
                        }
                    }
                }
                (None, Some(m)) => {
                    w::card_header_with(ui, pal, Icon::Materials, "Library material", |ui| w::tag(ui, "read-only", pal.muted));
                    egui::Grid::new("libp").num_columns(2).show(ui, |ui| {
                        w::kv(ui, pal, "Name", RichText::new(&m.name).font(bold(13.0)));
                        w::kv(ui, pal, "Kind", m.kind.label());
                        match m.kind {
                            MaterialKind::Magnet => {
                                w::kv(ui, pal, "Br at 20 \u{00b0}C", format!("{:.3} T", m.br));
                                w::kv(ui, pal, "Br temp. coefficient", format!("{:.3} %/K", m.br_temp_coef));
                                w::kv(ui, pal, "Recoil \u{03bc}r", format!("{:.3}", m.mu_r));
                                w::kv(ui, pal, "Hcj at 20 \u{00b0}C", format!("{:.0} kA/m", m.hcj / 1000.0));
                                w::kv(ui, pal, "Hcj temp. coefficient", format!("{:.2} %/K", m.hcj_temp_coef));
                            }
                            MaterialKind::Steel => {
                                w::kv(ui, pal, "B-H points", format!("{}", m.bh.len()));
                                w::kv(ui, pal, "Density", format!("{:.0} kg/m\u{00b3}", m.density));
                                w::kv(ui, pal, "Loss at 1.5 T, 50 Hz", format!("{:.2} W/kg", m.loss_density(50.0, 1.5)));
                                w::kv(ui, pal, "Loss at 1 T, 400 Hz", format!("{:.1} W/kg", m.loss_density(400.0, 1.0)));
                                w::kv(ui, pal, "kh, kc, ke", format!("{}, {}, {}", fmt_g(m.kh), fmt_g(m.kc), fmt_g(m.ke)));
                            }
                            _ => {
                                w::kv(ui, pal, "\u{03bc}r", format!("{:.3}", m.mu_r));
                            }
                        }
                    });
                    if !m.note.is_empty() {
                        ui.label(RichText::new(&m.note).color(pal.muted).size(12.5));
                    }
                    ui.label(RichText::new("Add a copy with the buttons above to edit it.").color(pal.muted).size(12.5));
                }
                _ => {
                    ui.label("Select a material.");
                }
            }
        });
        if changed {
            if let Some(d) = &mut self.draw {
                let _ = d; // colours are rebuilt with the next mesh
            }
            self.mark_changed(geo || true);
        }
    }

    // ================================================================ centre
    pub fn main_area(&mut self, ui: &mut Ui) {
        let pal = self.pal.clone();
        match self.page {
            Page::Machine | Page::Stator | Page::Rotor => self.main_geometry(ui, &pal),
            Page::Winding => self.main_winding(ui, &pal),
            Page::Materials => self.main_materials(ui, &pal),
            Page::Mesh => self.main_mesh(ui, &pal),
            Page::Sweep => self.main_sweep(ui, &pal),
            Page::Drive => self.main_drive(ui, &pal),
            Page::Results => self.results_view(ui),
            Page::Welcome => {}
        }
    }

    fn no_machine(&self, ui: &mut Ui, pal: &Palette) -> bool {
        if self.project.as_ref().is_some_and(|p| p.machine.is_some()) {
            return false;
        }
        w::empty_state(
            ui,
            pal,
            Icon::Machine,
            "No machine yet",
            "Add a V-shape IPM or a surface PM machine in the panel on the right. You can also open one of the examples from the File menu.",
        );
        true
    }

    fn canvas_card(&mut self, ui: &mut Ui, pal: &Palette, mesh_page: bool) {
        let busy = self.meshing();
        let (opts, view): (&mut CanvasOptions, &mut ViewState) =
            if mesh_page { (&mut self.mesh_canvas, &mut self.mesh_view) } else { (&mut self.canvas, &mut self.view) };
        ui.horizontal(|ui| {
            if !mesh_page {
                w::toggle(ui, pal, &mut opts.full_machine, "Full machine");
                ui.add_space(8.0);
                w::toggle(ui, pal, &mut opts.show_mesh, "Mesh");
                ui.add_space(8.0);
                w::toggle(ui, pal, &mut opts.dim_copies, "Fade copies");
            } else {
                w::toggle(ui, pal, &mut opts.show_mesh, "Element edges");
                ui.add_space(8.0);
                w::toggle(ui, pal, &mut opts.full_machine, "Full machine");
            }
            ui.with_layout(Layout::right_to_left(Align::Center), |ui| {
                if w::icon_button(ui, pal, Icon::Target, "Fit").on_hover_text("Reset zoom (or double-click the drawing)").clicked() {
                    *view = ViewState::default();
                }
                if busy {
                    ui.add(egui::Spinner::new().size(16.0).color(pal.accent));
                    ui.label(RichText::new("Updating").color(pal.muted).size(12.5));
                }
            });
        });
        ui.add_space(6.0);
        let size = ui.available_size();
        if let Some(d) = &mut self.draw {
            let rect = draw_canvas(ui, pal, d, opts, view, size);
            // legend overlay
            let p = ui.painter_at(rect);
            if !mesh_page {
                let mut y = rect.top() + 12.0;
                for (k, c) in PHASE.iter().enumerate() {
                    legend_chip(&p, pal, Pos2::new(rect.left() + 12.0, y), *c, &format!("Phase {}", phase_name(k)));
                    y += 22.0;
                }
                legend_chip(&p, pal, Pos2::new(rect.left() + 12.0, y), crate::theme::NORTH, "Magnet N");
                y += 22.0;
                legend_chip(&p, pal, Pos2::new(rect.left() + 12.0, y), crate::theme::SOUTH, "Magnet S");
            }
            if let Some(m) = &self.mesh {
                let t = format!(
                    "{} nodes \u{00b7} {} elements \u{00b7} {} of {} sectors drawn",
                    m.node_count(),
                    m.element_count(),
                    if opts.full_machine { m.sectors } else { 1 },
                    m.sectors
                );
                let g = p.layout_no_wrap(t.clone(), regular(12.0), pal.overlay_muted);
                w::overlay_pill(&p, pal, Pos2::new(rect.left() + 12.0, rect.bottom() - 12.0 - g.size().y - 10.0), &t, pal.overlay_muted);
            }
        } else if !self.mesh_error.is_empty() {
            w::empty_state(ui, pal, Icon::Warn, "Could not mesh the machine", &self.mesh_error.clone());
        } else {
            ui.centered_and_justified(|ui| {
                ui.add(egui::Spinner::new().size(28.0).color(pal.accent));
            });
        }
    }

    fn main_geometry(&mut self, ui: &mut Ui, pal: &Palette) {
        let (ic, title, sub) = match self.page {
            Page::Stator => (Icon::Stator, "Stator", "Slots, teeth and core dimensions"),
            Page::Rotor => (Icon::Rotor, "Rotor", "Magnets, pockets and core dimensions"),
            _ => (Icon::Machine, "Machine", "Cross-section of the whole motor"),
        };
        w::page_header(ui, pal, ic, title, sub);
        if self.no_machine(ui, pal) {
            return;
        }
        let p = self.project.as_ref().unwrap();
        let m = p.machine.as_ref().unwrap();
        let kw = winding_factor(m.stator.slots, m.pole_pairs(), m.winding.coil_pitch);
        let br = find_material(&m.rotor.magnet_material, &p.custom_materials).map(|x| x.remanence(m.magnet_temperature)).unwrap_or(0.0);
        let tiles: Vec<(Icon, Color32, String, &str)> = match self.page {
            Page::Stator => vec![
                (Icon::Stator, pal.accent, format!("{} mm", fmt_g(m.stator.outer_diameter)), "Outer diameter"),
                (Icon::Target, pal.blue, format!("{} mm", fmt_g(m.stator.inner_diameter)), "Bore"),
                (Icon::Sweep, pal.violet, format!("{}", m.stator.slots), "Slots"),
                (Icon::Layers, pal.orange, m.stator.material.clone(), "Core steel"),
            ],
            Page::Rotor => vec![
                (Icon::Rotor, pal.accent, m.rotor.kind.label().to_string(), "Rotor type"),
                (Icon::Target, pal.blue, format!("{} mm", fmt_g(m.rotor.outer_diameter)), "Rotor diameter"),
                (Icon::Magnet, pal.red, format!("{} \u{00b7} {:.2} T", m.rotor.magnet_material, br), "Magnet, Br hot"),
                (Icon::Machine, pal.violet, format!("{}", m.rotor.poles), "Poles"),
            ],
            _ => vec![
                (Icon::Machine, pal.accent, format!("{}P / {}S", m.rotor.poles, m.stator.slots), "Poles / slots"),
                (Icon::Target, pal.blue, format!("\u{00d8}{} \u{00d7} {} mm", fmt_g(m.stator.outer_diameter), fmt_g(m.stack_length)), "Diameter \u{00d7} length"),
                (Icon::Winding, pal.orange, format!("{kw:.3}"), "Winding factor"),
                (Icon::Magnet, pal.red, format!("{br:.2} T at {} \u{00b0}C", fmt_g(m.magnet_temperature)), "Magnet remanence"),
            ],
        };
        tile_row(ui, pal, &tiles);
        let errs = check_geometry(m);
        error_card(ui, pal, &errs);
        self.canvas_card(ui, pal, false);
    }

    fn main_winding(&mut self, ui: &mut Ui, pal: &Palette) {
        w::page_header(ui, pal, Icon::Winding, "Winding", "Three-phase double-layer layout");
        if self.no_machine(ui, pal) {
            return;
        }
        let m = self.project.as_ref().unwrap().machine.clone().unwrap();
        let layout = winding_layout(m.stator.slots, m.pole_pairs(), m.winding.coil_pitch);
        w::card(ui, pal, |ui| {
            w::card_header_with(ui, pal, Icon::Winding, "Slot layout", |ui| {
                for k in (0..3).rev() {
                    phase_chip(ui, pal, k);
                }
            });
            match &layout {
                Err(e) => {
                    error_card(ui, pal, &[e.0.clone()]);
                }
                Ok(sides) => {
                    let n = m.stator.slots.max(1) as usize;
                    let shown = n.min(48);
                    let wd = ui.available_width();
                    let cw = (wd / shown as f32).min(34.0);
                    let (rect, _) = ui.allocate_exact_size(Vec2::new(wd, 86.0), Sense::hover());
                    let p = ui.painter();
                    let x0 = rect.left() + (wd - cw * shown as f32) / 2.0;
                    for s in 0..shown {
                        let x = x0 + s as f32 * cw;
                        for layer in 0..2 {
                            let side = sides.iter().find(|c| c.slot == s && c.layer == layer);
                            let r = Rect::from_min_size(Pos2::new(x + 2.0, rect.top() + 4.0 + layer as f32 * 30.0), Vec2::new(cw - 4.0, 27.0));
                            match side {
                                Some(c) => {
                                    let col = PHASE[c.phase.min(2)];
                                    let fill = if c.sign > 0 { col } else { with_alpha(col, 0.32) };
                                    p.rect_filled(r, CornerRadius::same(5), fill);
                                    if c.sign < 0 {
                                        p.rect_stroke(r, CornerRadius::same(5), Stroke::new(1.2, col), egui::StrokeKind::Inside);
                                    }
                                    if cw > 18.0 {
                                        let t = format!("{}{}", phase_name(c.phase), if c.sign > 0 { "+" } else { "\u{2212}" });
                                        p.text(
                                            r.center(),
                                            Align2::CENTER_CENTER,
                                            t,
                                            bold(if cw > 26.0 { 11.5 } else { 9.5 }),
                                            if c.sign > 0 { Color32::WHITE } else { pal.text },
                                        );
                                    }
                                }
                                None => {
                                    p.rect_filled(r, CornerRadius::same(5), pal.input);
                                }
                            }
                        }
                        if cw > 16.0 || s % 4 == 0 {
                            p.text(
                                Pos2::new(x + cw / 2.0, rect.top() + 72.0),
                                Align2::CENTER_CENTER,
                                format!("{}", s + 1),
                                regular(10.5),
                                pal.muted,
                            );
                        }
                    }
                    if shown < n {
                        ui.label(RichText::new(format!("First {shown} of {n} slots shown.")).color(pal.muted).size(12.0));
                    }
                }
            }
        });
        ui.add_space(12.0);
        self.canvas_card(ui, pal, false);
    }

    fn main_materials(&mut self, ui: &mut Ui, pal: &Palette) {
        w::page_header(ui, pal, Icon::Materials, "Materials", "Built-in library and your own steels and magnets");
        let Some(p) = &self.project else { return };
        let m = find_material(&self.mat_selected, &p.custom_materials).ok().cloned();
        let Some(m) = m else {
            w::empty_state(ui, pal, Icon::Materials, "No material selected", "Pick one in the list on the right.");
            return;
        };
        let temp = p.machine.as_ref().map(|x| x.magnet_temperature).unwrap_or(20.0);
        w::card(ui, pal, |ui| {
            match m.kind {
                MaterialKind::Steel => {
                    w::card_header(ui, pal, Icon::Wave, &format!("B-H curve \u{00b7} {}", m.name));
                    let pts: Vec<[f64; 2]> = m.bh.iter().filter(|(h, _)| *h > 0.0).map(|(h, b)| [h.log10(), *b]).collect();
                    let col = Color32::from_rgb(m.color[0], m.color[1], m.color[2]);
                    let col = if pal.light { crate::theme::mix(col, Color32::BLACK, 0.25) } else { crate::theme::mix(col, Color32::WHITE, 0.2) };
                    Plot::new("bh").grid_color(crate::theme::with_alpha(pal.muted, 0.32))
                        .height(ui.available_height().max(240.0) - 8.0)
                        .x_axis_label("H (A/m, log scale)")
                        .y_axis_label("B (T)")
                        .x_axis_formatter(|g, _| {
                            let v = 10f64.powf(g.value);
                            if (g.value - g.value.round()).abs() < 1e-6 { fmt_g(v) } else { String::new() }
                        })
                        .x_grid_spacer(egui_plot::uniform_grid_spacer(|_| [1.0, 0.5, 0.1]))
                        .label_formatter(|hp| {
                            let pt = match hp {
                                egui_plot::HoverPosition::NearDataPoint { position, .. } => position,
                                egui_plot::HoverPosition::Elsewhere { position } => position,
                            };
                            Some(format!("H = {} A/m\nB = {:.3} T", fmt_g((10f64.powf(pt.x) * 10.0).round() / 10.0), pt.y))
                        })
                        .include_y(0.0)
                        .legend(Legend::default())
                        .show(ui, |pu| {
                            pu.line(Line::new(m.name.clone(), PlotPoints::new(pts.clone())).color(col).width(2.5));
                            pu.points(Points::new("data points", PlotPoints::new(pts)).color(col).radius(3.0));
                        });
                }
                MaterialKind::Magnet => {
                    w::card_header(ui, pal, Icon::Magnet, &format!("Demagnetisation line \u{00b7} {}", m.name));
                    let mut items = Vec::new();
                    for (t, c) in [(20.0, pal.blue), (temp, pal.red)] {
                        let br = m.remanence(t);
                        let hc = br / (MU0 * m.mu_r);
                        let pts = vec![[-hc / 1000.0, 0.0], [0.0, br]];
                        items.push((format!("{} \u{00b0}C  (Br {:.3} T, Hc {:.0} kA/m)", fmt_g(t), br, hc / 1000.0), pts, c));
                    }
                    Plot::new("demag").grid_color(crate::theme::with_alpha(pal.muted, 0.32))
                        .height(ui.available_height().max(240.0) - 8.0)
                        .x_axis_label("H (kA/m)")
                        .y_axis_label("B (T)")
                        .include_x(0.0)
                        .include_y(0.0)
                        .legend(Legend::default().position(egui_plot::Corner::LeftTop))
                        .show(ui, |pu| {
                            for (n, pts, c) in items {
                                pu.line(Line::new(n, PlotPoints::new(pts)).color(c).width(2.5));
                            }
                        });
                }
                _ => {
                    ui.label(format!("{}: linear, \u{03bc}r = {}", m.name, fmt_g(m.mu_r)));
                }
            }
        });
    }

    fn main_mesh(&mut self, ui: &mut Ui, pal: &Palette) {
        w::page_header(ui, pal, Icon::Mesh, "Mesh", "Triangular mesh of one symmetry sector");
        if self.no_machine(ui, pal) {
            return;
        }
        if let Some(m) = &self.mesh {
            let tiles = vec![
                (Icon::Mesh, pal.accent, format!("{}", m.node_count()), "Nodes"),
                (Icon::Layers, pal.blue, format!("{}", m.element_count()), "Elements"),
                (Icon::Check, pal.ok, format!("{:.1}\u{00b0}", m.min_angle), "Smallest angle"),
                (
                    Icon::Rotor,
                    pal.violet,
                    format!("1/{}{}", m.sectors, if m.antiperiodic { " anti" } else { "" }),
                    "Modelled sector",
                ),
                (Icon::Clock, pal.orange, format!("{:.3}\u{00b0}", m.step_elec_deg()), "Position step (elec)"),
            ];
            tile_row(ui, pal, &tiles);
        }
        self.canvas_card(ui, pal, true);
    }

    fn main_sweep(&mut self, ui: &mut Ui, pal: &Palette) {
        w::page_header(ui, pal, Icon::Sweep, "Parametric sweep", "Currents, rotor positions and design variants to solve");
        if self.no_machine(ui, pal) {
            return;
        }
        let p = self.project.as_ref().unwrap();
        let (a1, a2) = magcraft_core::results::sweep_axes(&p.sweep);
        let npos = self.mesh.as_ref().map(|m| sweep_positions(&p.sweep, m.step_elec_deg()).len());
        let nvar = design_variants(p).len();
        let grid = a1.len() * a2.len();
        let total = self.mesh.as_ref().map(|m| {
            let (per_point, no_load) = solve_counts(&p.sweep, m.step_elec_deg(), p.sweep.iron_loss);
            (per_point * grid + no_load) * nvar
        });
        let th = if p.sweep.threads > 0 { p.sweep.threads as usize } else { default_threads() };
        tile_row(
            ui,
            pal,
            &[
                (Icon::Sweep, pal.accent, format!("{} \u{00d7} {}", a1.len(), a2.len()), "Current grid"),
                (Icon::Rotor, pal.blue, npos.map(|n| n.to_string()).unwrap_or_else(|| "...".into()), "Rotor positions"),
                (Icon::Layers, pal.violet, nvar.to_string(), "Designs"),
                (Icon::Bolt, pal.orange, total.map(|n| n.to_string()).unwrap_or_else(|| "...".into()), "Field solutions"),
                (Icon::Cpu, pal.ok, th.to_string(), "Threads"),
            ],
        );
        let mode = p.sweep.mode;
        let lim = p.drive.current_limit;
        let pts: Vec<[f64; 2]> = a1
            .iter()
            .flat_map(|&x| a2.iter().map(move |&y| magcraft_core::results::native_to_dq(mode, x, y)))
            .map(|(d, q)| [d, q])
            .collect();
        let (inside, outside): (Vec<[f64; 2]>, Vec<[f64; 2]>) = pts.into_iter().partition(|q| q[0].hypot(q[1]) <= lim * 1.0001);
        let circle: Vec<[f64; 2]> = (0..=180).map(|i| {
            let a = std::f64::consts::PI * i as f64 / 180.0;
            [lim * a.cos(), lim * a.sin()]
        }).collect();
        w::card(ui, pal, |ui| {
            w::card_header_with(ui, pal, Icon::Target, "Operating points in the dq plane", |ui| {
                w::tag(ui, &format!("current limit {} A", fmt_g(lim)), pal.err);
            });
            Plot::new("grid").grid_color(crate::theme::with_alpha(pal.muted, 0.32))
                .height(ui.available_height().max(240.0) - 8.0)
                .data_aspect(1.0)
                .x_axis_label("Id (A)")
                .y_axis_label("Iq (A)")
                .legend(Legend::default().position(egui_plot::Corner::RightTop))
                .show(ui, |pu| {
                    pu.line(Line::new("current limit", PlotPoints::new(circle)).color(pal.err).width(1.5).style(egui_plot::LineStyle::dashed_dense()));
                    pu.points(Points::new("solved", PlotPoints::new(inside)).color(pal.accent).radius(4.0).filled(true));
                    if !outside.is_empty() {
                        pu.points(Points::new("beyond the limit", PlotPoints::new(outside)).color(pal.muted).radius(3.5).filled(false));
                    }
                });
        });
    }

    fn main_drive(&mut self, ui: &mut Ui, pal: &Palette) {
        w::page_header(ui, pal, Icon::Drive, "Drive limits", "Inverter voltage and current used for MTPA and the torque-speed curve");
        if self.no_machine(ui, pal) {
            return;
        }
        let d = self.project.as_ref().unwrap().drive.clone();
        tile_row(
            ui,
            pal,
            &[
                (Icon::Bolt, pal.accent, format!("{} V", fmt_g(d.dc_voltage)), "DC link"),
                (Icon::Wave, pal.blue, format!("{:.1} V", d.dc_voltage / 3f64.sqrt()), "Phase voltage limit (pk)"),
                (Icon::Target, pal.red, format!("{} A", fmt_g(d.current_limit)), "Current limit (pk)"),
                (Icon::Speed, pal.violet, format!("{} rpm", fmt_g(d.max_speed)), "Max speed"),
            ],
        );
        if self.result.is_none() {
            w::empty_state(ui, pal, Icon::Speed, "Run a sweep to see the torque-speed curve", "The drive limits are applied to the flux maps of the last sweep.");
            return;
        }
        self.ensure_drive();
        let Some(an) = self.drive.clone() else { return };
        w::card(ui, pal, |ui| {
            w::card_header_with(ui, pal, Icon::Speed, "Torque-speed envelope (last run)", |ui| {
                w::tag(ui, &format!("base speed {:.0} rpm", an.base_speed), pal.accent);
                w::tag(ui, &format!("max {:.1} N\u{00b7}m", an.max_torque), pal.orange);
            });
            crate::results_view::envelope_plot(ui, pal, &an, "drive_env", ui.available_height().max(240.0) - 8.0);
        });
    }
}

fn legend_chip(p: &egui::Painter, pal: &Palette, pos: Pos2, c: Color32, t: &str) {
    let g = p.layout_no_wrap(t.to_string(), regular(11.5), pal.overlay_text);
    let r = Rect::from_min_size(pos, Vec2::new(g.size().x + 30.0, 19.0));
    p.rect_filled(r, CornerRadius::same(3), with_alpha(pal.card, 0.85));
    p.rect_filled(Rect::from_center_size(Pos2::new(r.left() + 11.0, r.center().y), Vec2::splat(10.0)), CornerRadius::same(3), c);
    p.galley(Pos2::new(r.left() + 22.0, r.center().y - g.size().y / 2.0), g, pal.overlay_text);
}

fn phase_chip(ui: &mut Ui, pal: &Palette, k: usize) {
    let t = format!("Phase {}", phase_name(k));
    let g = ui.painter().layout_no_wrap(t, bold(11.5), pal.text);
    let (rect, _) = ui.allocate_exact_size(Vec2::new(g.size().x + 30.0, 22.0), Sense::hover());
    let p = ui.painter();
    p.rect_filled(rect, CornerRadius::same(3), with_alpha(PHASE[k], 0.16));
    p.circle_filled(Pos2::new(rect.left() + 11.0, rect.center().y), 5.0, PHASE[k]);
    p.galley(Pos2::new(rect.left() + 21.0, rect.center().y - g.size().y / 2.0), g, pal.text);
    let _ = paint;
}
