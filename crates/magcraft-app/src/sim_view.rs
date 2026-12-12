//! Results > Drive simulation: the motor of a run on a supply with its controller and a load,
//! solved in time on the flux maps (magcraft_core::drive_sim).
use std::sync::Arc;
use std::thread::JoinHandle;

use eframe::egui::{self, RichText, ScrollArea, Ui, Vec2};
use egui_plot::{Bar, BarChart, HLine, Legend, Line, LineStyle, Plot, PlotPoints};
use magcraft_core::{simulate, FluxModel, SimResult, SimSettings, Supply, SweepResult};

use crate::app::{open_in_file_manager, App, ToastKind};
use crate::icons::Icon;
use crate::theme::{with_alpha, Palette};
use crate::widgets as w;

#[derive(Default)]
pub struct SimState {
    pub result: Option<Arc<SimResult>>,
    pub error: String,
    job: Option<JoinHandle<magcraft_core::Result<SimResult>>>,
    /// run and design the result (or the automatic first run) belongs to
    key: String,
    /// settings when no project is open (a results folder alone)
    fallback: Option<SimSettings>,
    /// lower plot: 0 phase currents, 1 d-q currents, 2 line voltage
    wave: usize,
    /// spectrum: 0 phase current, 1 line voltage
    spec: usize,
}

impl SimState {
    pub fn clear(&mut self) {
        self.result = None;
        self.error.clear();
        self.key.clear();
        self.fallback = None;
    }
    pub fn busy(&self) -> bool {
        self.job.is_some()
    }
    /// Picks the waveform (0 phase currents, 1 d-q, 2 line voltage) and the spectrum (0 current, 1 voltage).
    pub fn show(&mut self, wave: usize, spec: usize) {
        self.wave = wave;
        self.spec = spec;
    }
}

/// At most about `max` points: each bucket gives its lowest and highest value, so switching
/// ripple keeps its envelope.
fn decimate(t: &[f64], y: &[f64], scale: f64, max: usize) -> Vec<[f64; 2]> {
    let n = t.len().min(y.len());
    if n <= max {
        return (0..n).map(|k| [t[k] * scale, y[k]]).collect();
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
        let (a, b) = if lo <= hi { (lo, hi) } else { (hi, lo) };
        out.push([t[a] * scale, y[a]]);
        if b != a {
            out.push([t[b] * scale, y[b]]);
        }
        k = end;
    }
    out
}

#[allow(clippy::too_many_arguments)]
fn num(ui: &mut Ui, pal: &Palette, label: &str, tip: &str, v: &mut f64, lo: f64, hi: f64, speed: f64, decimals: usize, unit: &str) -> bool {
    w::prop_label(ui, pal, label, tip);
    let mut d = egui::DragValue::new(v).range(lo..=hi).speed(speed).max_decimals(decimals);
    if !unit.is_empty() {
        d = d.suffix(format!(" {unit}"));
    }
    let changed = ui.add_sized(Vec2::new(104.0, 20.0), d).changed();
    ui.end_row();
    changed
}

fn section(ui: &mut Ui, pal: &Palette, title: &str) {
    ui.add_space(6.0);
    ui.label(RichText::new(title).color(pal.text).strong().size(12.5));
    ui.add_space(2.0);
}

impl App {
    fn sim_settings(&self, res: &SweepResult) -> SimSettings {
        match &self.project {
            Some(p) => p.sim.clone(),
            None => self.sim.fallback.clone().unwrap_or_else(|| res.project.sim.clone()),
        }
    }

    fn start_sim(&mut self, res: &Arc<SweepResult>, vi: usize, s: SimSettings) {
        if self.sim.job.is_some() {
            return;
        }
        let drive = self.project.as_ref().map(|p| p.drive.clone()).unwrap_or_else(|| res.project.drive.clone());
        let res = res.clone();
        self.sim.error.clear();
        self.sim.job = Some(std::thread::spawn(move || {
            let model = FluxModel::new(&res, vi, drive.phase_resistance)?;
            simulate(&model, &s, drive.dc_voltage)
        }));
    }

    fn poll_sim(&mut self, ctx: &egui::Context) {
        let Some(job) = &self.sim.job else { return };
        if !job.is_finished() {
            ctx.request_repaint_after(std::time::Duration::from_millis(60));
            return;
        }
        match self.sim.job.take().unwrap().join() {
            Ok(Ok(r)) => self.sim.result = Some(Arc::new(r)),
            Ok(Err(e)) => {
                self.sim.result = None;
                self.sim.error = e.0;
            }
            Err(_) => self.sim.error = "The simulation stopped unexpectedly.".into(),
        }
    }

    fn export_sim(&mut self) {
        let (Some(r), Some(folder)) = (self.sim.result.clone(), self.result_folder.clone()) else { return };
        let stamp = magcraft_core::util::timestamp_compact();
        let a = folder.join(format!("drive_simulation_{stamp}.csv"));
        let b = folder.join(format!("drive_simulation_{stamp}_harmonics.csv"));
        let done = std::fs::write(&a, r.csv()).and_then(|_| if r.current_spectrum.is_some() { std::fs::write(&b, r.harmonics_csv()) } else { Ok(()) });
        match done {
            Ok(()) => {
                self.toast(format!("Saved {}", crate::app::file_name_of(&a)), ToastKind::Ok, 5.0);
                open_in_file_manager(&folder);
            }
            Err(e) => self.toast(format!("Could not write the CSV: {e}"), ToastKind::Err, 8.0),
        }
    }

    pub fn tab_sim(&mut self, ui: &mut Ui, pal: &Palette, res: &Arc<SweepResult>, vi: usize) {
        self.poll_sim(ui.ctx());
        let v = &res.variants[vi];
        let complete = !v.points.is_empty() && v.points.iter().all(|p| p.done);
        if !complete {
            w::empty_state(
                ui,
                pal,
                Icon::Drive,
                if self.runner.running() { "Waiting for the sweep" } else { "The sweep of this design is not complete" },
                "The drive simulation uses the flux maps of every current point as the motor model. It starts when the sweep has finished.",
            );
            return;
        }
        let mut s = self.sim_settings(res);
        // a first run with the saved settings, so the page opens with curves
        let key = format!("{:p}-{vi}", Arc::as_ptr(res));
        if self.sim.key != key && !self.sim.busy() {
            self.sim.key = key;
            self.sim.result = None;
            self.sim.error.clear();
            if s.steps() <= 400_000 {
                self.start_sim(res, vi, s.clone());
            }
        }
        let before = s.clone();
        let mut run = false;
        let mut mtpa = false;
        let mut export = false;
        let total_h = ui.available_height();
        let left_w = 318.0;
        ui.horizontal_top(|ui| {
            ui.spacing_mut().item_spacing.x = 12.0;
            ui.vertical(|ui| {
                ui.set_width(left_w);
                w::card(ui, pal, |ui| {
                    w::card_header(ui, pal, Icon::Drive, "Drive and load");
                    ScrollArea::vertical().id_salt("sim_settings").max_height((total_h - 112.0).max(160.0)).auto_shrink([false, false]).show(ui, |ui| {
                        let grid = |ui: &mut Ui, id: &str, add: &mut dyn FnMut(&mut Ui)| {
                            egui::Grid::new(id).num_columns(2).spacing([10.0, 5.0]).min_col_width(150.0).show(ui, |ui| add(ui));
                        };
                        section(ui, pal, "Supply");
                        egui::ComboBox::from_id_salt("sim_supply").width(left_w - 40.0).selected_text(s.supply.label()).show_ui(ui, |ui| {
                            for x in Supply::ALL {
                                ui.selectable_value(&mut s.supply, x, x.label());
                            }
                        });
                        grid(ui, "sim_g1", &mut |ui| {
                            num(ui, pal, if s.speed_control { "Current limit" } else { "Current" }, "Peak phase current. With the speed controller it is the limit of its output.", &mut s.current_peak, 0.01, 1e5, 1.0, 2, "A pk");
                            w::prop_label(ui, pal, "Advance angle", "Angle of the current ahead of the rotor d axis. 90\u{00b0} is the q axis; more adds negative d current (reluctance torque, field weakening).");
                            ui.horizontal(|ui| {
                                ui.add_sized(Vec2::new(62.0, 20.0), egui::DragValue::new(&mut s.advance_deg).range(0.0..=180.0).speed(0.5).max_decimals(1).suffix("\u{00b0}"));
                                if ui.small_button("MTPA").on_hover_text("Set the angle of the highest torque at this current").clicked() {
                                    mtpa = true;
                                }
                            });
                            ui.end_row();
                            if s.supply != Supply::CurrentSources {
                                num(ui, pal, "DC link voltage", "0 = the voltage of the Drive limits page", &mut s.dc_voltage, 0.0, 1e5, 5.0, 1, "V");
                            }
                            if s.supply == Supply::Hysteresis {
                                num(ui, pal, "Band width", "The inverter leg switches when the phase current leaves reference \u{00b1} half this width", &mut s.band, 0.001, 1e4, 0.1, 3, "A");
                            }
                            if s.supply == Supply::Pwm {
                                num(ui, pal, "Carrier frequency", "", &mut s.carrier_hz, 100.0, 1e6, 100.0, 0, "Hz");
                                num(ui, pal, "Current loop bandwidth", "PI current controllers in d-q: Kp = bandwidth x L, Ki = bandwidth x R", &mut s.current_bandwidth_hz, 1.0, 1e5, 10.0, 0, "Hz");
                            }
                        });
                        section(ui, pal, "Speed");
                        let mut mode = usize::from(s.mechanical);
                        if w::segmented(ui, pal, &[(None, "Constant"), (None, "From the load")], &mut mode) {
                            s.mechanical = mode == 1;
                        }
                        ui.add_space(4.0);
                        grid(ui, "sim_g2", &mut |ui| {
                            num(ui, pal, if s.mechanical { "Speed at the start" } else { "Speed" }, "", &mut s.speed_rpm, -2e5, 2e5, 10.0, 1, "rpm");
                            if s.mechanical {
                                num(ui, pal, "Inertia", "Rotor and load", &mut s.inertia, 1e-7, 1e4, 0.0005, 5, "kg\u{00b7}m\u{00b2}");
                                num(ui, pal, "Friction", "Torque per speed", &mut s.damping, 0.0, 1e3, 0.0005, 5, "N\u{00b7}m\u{00b7}s");
                                num(ui, pal, "Load: constant", "Applied from the time below", &mut s.load_const, -1e6, 1e6, 0.1, 3, "N\u{00b7}m");
                                num(ui, pal, "Load: per speed", "Load torque = constant + this x speed (rad/s) + the next x speed\u{00b2}", &mut s.load_linear, 0.0, 1e4, 0.001, 5, "N\u{00b7}m\u{00b7}s");
                                num(ui, pal, "Load: per speed\u{00b2}", "Fan or pump load", &mut s.load_quadratic, 0.0, 1e3, 0.00001, 7, "");
                                num(ui, pal, "Constant load from", "Time the constant load steps in", &mut s.load_step_time, 0.0, 1e4, 0.005, 4, "s");
                            }
                        });
                        if s.mechanical {
                            section(ui, pal, "Speed controller");
                            w::toggle(ui, pal, &mut s.speed_control, "PI controller sets the current");
                            if s.speed_control {
                                ui.add_space(4.0);
                                grid(ui, "sim_g3", &mut |ui| {
                                    num(ui, pal, "Speed reference", "", &mut s.speed_ref, -2e5, 2e5, 10.0, 0, "rpm");
                                    num(ui, pal, "Kp", "Current per speed error, A per rad/s", &mut s.kp, 0.0, 1e6, 0.01, 4, "");
                                    num(ui, pal, "Ki", "A per rad/s per second", &mut s.ki, 0.0, 1e8, 0.5, 3, "");
                                });
                            }
                        } else {
                            s.speed_control = false;
                        }
                        section(ui, pal, "Time");
                        grid(ui, "sim_g4", &mut |ui| {
                            let mut stop_ms = s.stop_time * 1e3;
                            if num(ui, pal, "Stop time", "", &mut stop_ms, 0.01, 1e6, 5.0, 2, "ms") {
                                s.stop_time = stop_ms / 1e3;
                            }
                            let mut step_us = s.time_step * 1e6;
                            if num(ui, pal, "Time step", "An inverter needs a step well below its switching period: a few microseconds", &mut step_us, 0.01, 1e6, 1.0, 2, "\u{00b5}s") {
                                s.time_step = step_us / 1e6;
                            }
                        });
                        let steps = s.steps();
                        let col = if steps > magcraft_core::drive_sim::MAX_STEPS { pal.warn } else { pal.muted };
                        ui.label(RichText::new(format!("{steps} time steps")).color(col).size(12.0));
                    });
                    ui.add_space(8.0);
                    ui.horizontal(|ui| {
                        let busy = self.sim.busy();
                        if w::primary_button(ui, pal, Icon::Play, if busy { "Running..." } else { "Run simulation" }, Vec2::new(170.0, 30.0), !busy).clicked() {
                            run = true;
                        }
                        if self.sim.result.is_some() && self.result_folder.is_some() && w::icon_button(ui, pal, Icon::Save, "Export CSV").clicked() {
                            export = true;
                        }
                    });
                });
            });
            ui.vertical(|ui| {
                self.sim_plots(ui, pal, &s);
            });
        });
        if mtpa {
            let r = self.project.as_ref().map(|p| p.drive.phase_resistance).unwrap_or(res.project.drive.phase_resistance);
            match FluxModel::new(res, vi, r) {
                Ok(m) => s.advance_deg = (m.mtpa_advance(s.current_peak.abs()) * 10.0).round() / 10.0,
                Err(e) => self.toast(e.0, ToastKind::Err, 6.0),
            }
        }
        if s != before {
            match &mut self.project {
                Some(p) => {
                    p.sim = s.clone();
                    self.dirty = true;
                }
                None => self.sim.fallback = Some(s.clone()),
            }
        }
        if run {
            self.start_sim(res, vi, s);
        }
        if export {
            self.export_sim();
        }
    }

    fn sim_plots(&mut self, ui: &mut Ui, pal: &Palette, s: &SimSettings) {
        let Some(r) = self.sim.result.clone() else {
            if self.sim.busy() {
                w::empty_state(ui, pal, Icon::Clock, "Simulating...", "Stepping the motor, the inverter and the load through time.");
            } else if !self.sim.error.is_empty() {
                let e = self.sim.error.clone();
                w::empty_state(ui, pal, Icon::Warn, "The simulation could not run", &e);
            } else {
                w::empty_state(ui, pal, Icon::Drive, "Drive simulation", "Set the supply, the load and the time on the left and press Run simulation.");
            }
            return;
        };
        let dash = "\u{2013}".to_string();
        let cs = r.current_spectrum.as_ref();
        let vs = r.voltage_spectrum.as_ref();
        let tiles = [
            (Icon::Speed, pal.accent, format!("{:.0} rpm", r.speed_end), "Speed at the end".to_string()),
            (Icon::Bolt, pal.orange, format!("{:.2} N\u{00b7}m", r.torque_mean), "Torque".to_string()),
            (Icon::Wave, pal.blue, format!("{:.1} A", r.current_rms), "Phase current, rms".to_string()),
            (Icon::Drive, pal.violet, if r.efficiency.is_finite() { format!("{:.1} %", r.efficiency) } else { dash }, "Efficiency (copper)".to_string()),
        ];
        let n = tiles.len() as f32;
        let wd = ((ui.available_width() - 12.0 * (n - 1.0)) / n).floor();
        ui.horizontal(|ui| {
            ui.spacing_mut().item_spacing.x = 12.0;
            for (ic, c, val, l) in &tiles {
                w::stat_tile(ui, pal, *ic, *c, val, l, wd);
            }
        });
        ui.add_space(6.0);
        ui.horizontal_wrapped(|ui| {
            w::tag(ui, &format!("torque ripple {:.2} N\u{00b7}m pk-pk", r.torque_ripple), pal.orange);
            w::tag(ui, &format!("output {:.2} kW", r.p_mech / 1000.0), pal.accent);
            w::tag(ui, &format!("copper loss {:.0} W", r.p_copper), pal.red);
            if let Some(v) = vs {
                w::tag(ui, &format!("line voltage {:.1} V rms (fundamental)", v.amplitude[1] / 2f64.sqrt()), pal.violet);
            }
            if r.dc_voltage > 0.0 {
                w::tag(ui, &format!("Vdc {:.0} V", r.dc_voltage), pal.blue);
            }
        });
        for note in &r.notes {
            ui.label(RichText::new(note).color(pal.warn).size(12.0));
        }
        if !self.sim.error.is_empty() {
            ui.label(RichText::new(&self.sim.error).color(pal.warn).size(12.0));
        }
        ui.add_space(6.0);
        let grid_c = with_alpha(pal.muted, 0.32);
        let link = egui::Id::unique("sim_link");
        let half_w = (ui.available_width() - 12.0) / 2.0;
        let h = ((ui.available_height() - 16.0) / 2.0).max(200.0);
        const PTS: usize = 4000;
        ui.horizontal(|ui| {
            ui.spacing_mut().item_spacing.x = 12.0;
            ui.vertical(|ui| {
                ui.set_width(half_w);
                w::card(ui, pal, |ui| {
                    w::card_header_with(ui, pal, Icon::Speed, "Speed", |ui| {
                        if s.speed_control {
                            w::tag(ui, &format!("reference {:.0} rpm", s.speed_ref), pal.accent);
                        }
                    });
                    Plot::new("sim_speed").grid_color(grid_c).height(h - 62.0).x_axis_label("Time (ms)").y_axis_label("rpm").include_y(0.0).link_axis(link, [true, false]).link_cursor(link, [true, false]).show(ui, |pu| {
                        pu.line(Line::new("speed", PlotPoints::new(decimate(&r.t, &r.speed, 1e3, PTS))).color(pal.accent).width(2.0));
                        if r.settings.as_ref().is_some_and(|x| x.speed_control) {
                            pu.hline(HLine::new("reference", r.settings.as_ref().unwrap().speed_ref).color(pal.ref_line).style(LineStyle::dashed_dense()));
                        }
                    });
                });
            });
            ui.vertical(|ui| {
                ui.set_width(half_w);
                w::card(ui, pal, |ui| {
                    w::card_header_with(ui, pal, Icon::Bolt, "Torque", |ui| {
                        w::tag(ui, &format!("{:.2} N\u{00b7}m at the end", r.torque_mean), pal.orange);
                    });
                    Plot::new("sim_torque").grid_color(grid_c).height(h - 62.0).x_axis_label("Time (ms)").y_axis_label("N\u{00b7}m").include_y(0.0).link_axis(link, [true, false]).link_cursor(link, [true, false]).legend(Legend::default().position(egui_plot::Corner::RightBottom)).show(ui, |pu| {
                        pu.line(Line::new("motor", PlotPoints::new(decimate(&r.t, &r.torque, 1e3, PTS))).color(pal.orange).width(2.0));
                        pu.line(Line::new("load", PlotPoints::new(decimate(&r.t, &r.load, 1e3, PTS))).color(pal.blue).width(1.8));
                    });
                });
            });
        });
        ui.add_space(12.0);
        ui.horizontal(|ui| {
            ui.spacing_mut().item_spacing.x = 12.0;
            ui.vertical(|ui| {
                ui.set_width(half_w);
                w::card(ui, pal, |ui| {
                    let mut wave = self.sim.wave;
                    w::card_header(ui, pal, Icon::Wave, "Waveforms");
                    w::segmented(ui, pal, &[(None, "Phase currents"), (None, "d / q"), (None, "Line voltage")], &mut wave);
                    ui.add_space(4.0);
                    self.sim.wave = wave;
                    let unit = if wave == 2 { "V" } else { "A" };
                    // opens on the last electrical periods (the steady state); zoom out for the whole run
                    let end = r.t.last().copied().unwrap_or(0.0) * 1e3;
                    let span = cs.map(|c| 3e3 / c.fundamental_hz).unwrap_or(end).min(end);
                    Plot::new("sim_wave").grid_color(grid_c).height((h - 104.0).max(120.0)).x_axis_label("Time (ms)").y_axis_label(unit).default_x_bounds(end - span, end).legend(Legend::default().position(egui_plot::Corner::RightTop)).show(ui, |pu| match wave {
                        0 => {
                            for (k, name) in ["ia", "ib", "ic"].iter().enumerate() {
                                pu.line(Line::new(*name, PlotPoints::new(decimate(&r.t, &r.i_abc[k], 1e3, PTS))).color(pal.phase_line[k]).width(1.6));
                            }
                            pu.line(Line::new("ia reference", PlotPoints::new(decimate(&r.t, &r.i_ref, 1e3, PTS))).color(pal.ref_line).width(1.2).style(LineStyle::dashed_dense()));
                        }
                        1 => {
                            pu.line(Line::new("id", PlotPoints::new(decimate(&r.t, &r.id, 1e3, PTS))).color(pal.blue).width(1.8));
                            pu.line(Line::new("iq", PlotPoints::new(decimate(&r.t, &r.iq, 1e3, PTS))).color(pal.red).width(1.8));
                            pu.line(Line::new("current command", PlotPoints::new(decimate(&r.t, &r.i_cmd, 1e3, PTS))).color(pal.ref_line).width(1.2).style(LineStyle::dashed_dense()));
                        }
                        _ => {
                            pu.line(Line::new("v ab", PlotPoints::new(decimate(&r.t, &r.v_ab, 1e3, PTS))).color(pal.violet).width(1.2));
                        }
                    });
                });
            });
            ui.vertical(|ui| {
                ui.set_width(half_w);
                w::card(ui, pal, |ui| {
                    let mut spec = self.sim.spec;
                    w::card_header(ui, pal, Icon::Results, "Harmonics");
                    w::segmented(ui, pal, &[(None, "Phase current"), (None, "Line voltage")], &mut spec);
                    ui.add_space(4.0);
                    self.sim.spec = spec;
                    let (sp, unit, col) = if spec == 0 { (cs, "A", pal.blue) } else { (vs, "V", pal.violet) };
                    let Some(sp) = sp else {
                        ui.add_space(20.0);
                        ui.label(RichText::new("The run must hold one electrical period at its final speed for the harmonic analysis.").color(pal.muted));
                        return;
                    };
                    ui.horizontal_wrapped(|ui| {
                        w::tag(ui, &format!("{:.2} {unit} pk at {:.1} Hz", sp.amplitude[1], sp.fundamental_hz), col);
                        w::tag(ui, &format!("THD {:.1} %", sp.thd), pal.orange);
                        if r.switching_hz > 0.0 {
                            w::tag(ui, &format!("switching {:.1} kHz", r.switching_hz / 1000.0), pal.accent);
                        }
                    });
                    let first = sp.amplitude[1].max(1e-12);
                    let bars: Vec<Bar> = (2..sp.amplitude.len()).map(|k| Bar::new(k as f64, 100.0 * sp.amplitude[k] / first).width(0.7).fill(with_alpha(col, 0.85))).collect();
                    Plot::new("sim_spec").grid_color(grid_c).height((h - 158.0).max(100.0)).x_axis_label("Harmonic order").y_axis_label("%").include_y(0.0).include_y(5.0).allow_drag(false).allow_zoom(false).allow_scroll(false).show(ui, |pu| {
                        pu.bar_chart(BarChart::new("harmonics", bars).color(col));
                    });
                });
            });
        });
    }
}
