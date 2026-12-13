//! MagCraft desktop application.
#![cfg_attr(all(not(debug_assertions), target_os = "windows"), windows_subsystem = "windows")]

mod app;
mod canvas;
mod icons;
mod pages;
mod results_view;
mod theme;
mod twin_view;
mod widgets;

use std::path::PathBuf;

use eframe::egui;

use app::{App, Args};

impl eframe::App for App {
    fn ui(&mut self, ui: &mut egui::Ui, _frame: &mut eframe::Frame) {
        self.frame(ui);
    }
}

fn usage() -> ! {
    println!(
        "MagCraft {}\n\nusage: magcraft [project.magcraft.json | results-folder]\n\
         \x20 --example ipm|spm       open an example\n\
         \x20 --project FILE          open a project\n\
         \x20 --results FOLDER        open a saved run\n\
         \x20 --page NAME             start page (machine, stator, rotor, winding, materials, mesh, sweep, drive,\n\
         \x20                          maps, no-load, waveforms, torque-speed, field, compare, table, twin, twin:0..5, welcome)\n\
         \x20 --theme clean|ocean|graphite\n\
         \x20 --size WxH              window size in points\n\
         \x20 --screenshot FILE.png   render once, save a PNG and quit",
        magcraft_core::VERSION
    );
    std::process::exit(0)
}

fn parse_args() -> (Args, [f32; 2]) {
    let mut a = Args::default();
    let mut size = [1500.0, 920.0];
    let mut it = std::env::args().skip(1);
    while let Some(s) = it.next() {
        let mut val = || it.next().unwrap_or_else(|| usage());
        match s.as_str() {
            "-h" | "--help" => usage(),
            "--screenshot" => a.screenshot = Some(PathBuf::from(val())),
            "--page" => a.page = Some(val()),
            "--theme" => a.theme = theme::Theme::from_key(&val()),
            "--project" => a.project = Some(PathBuf::from(val())),
            "--example" => a.example = Some(val()),
            "--results" => a.results = Some(PathBuf::from(val())),
            "--size" => {
                let v = val();
                if let Some((w, h)) = v.split_once(['x', 'X']) {
                    if let (Ok(w), Ok(h)) = (w.parse(), h.parse()) {
                        size = [w, h];
                    }
                }
            }
            _ if !s.starts_with("--") => a.open = Some(PathBuf::from(s)),
            _ => {
                eprintln!("unknown option {s}");
                usage();
            }
        }
    }
    (a, size)
}

fn icon() -> Option<egui::IconData> {
    let img = image::load_from_memory(include_bytes!("../../../packaging/icon.png")).ok()?.into_rgba8();
    let (w, h) = img.dimensions();
    Some(egui::IconData { rgba: img.into_raw(), width: w, height: h })
}

fn main() -> eframe::Result {
    let (args, size) = parse_args();
    let mut vp = egui::ViewportBuilder::default()
        .with_title("MagCraft")
        .with_inner_size(size)
        .with_min_inner_size([1100.0, 680.0])
        .with_drag_and_drop(true)
        .with_app_id("magcraft");
    if let Some(i) = icon() {
        vp = vp.with_icon(std::sync::Arc::new(i));
    }
    if args.screenshot.is_some() {
        // the capture has the size asked for, also on a screen smaller than it
        vp = vp.with_resizable(false).with_clamp_size_to_monitor_size(false).with_max_inner_size(size).with_position([0.0, 0.0]);
    }
    let opts = eframe::NativeOptions { viewport: vp, centered: args.screenshot.is_none(), ..Default::default() };
    eframe::run_native("MagCraft", opts, Box::new(move |cc| Ok(Box::new(App::new(cc, args)))))
}
