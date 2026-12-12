//! Application state, project handling, background jobs and the window frame
//! (top bar, sidebar, property panel, status bar, dialogs, toasts).
use std::path::{Path, PathBuf};
use std::sync::atomic::{AtomicBool, Ordering};
use std::sync::{Arc, Mutex};
use std::thread::JoinHandle;

use eframe::egui::{
    self, Align, Align2, Color32, CornerRadius, Frame, Id, Key, Layout, Margin, Modifiers, Pos2, RichText, Sense, Stroke,
    Ui, Vec2, ViewportCommand,
};
use magcraft_core::results::best_point;
use magcraft_core::util::{
    default_threads, duration_text, example_dirs, file_safe, timestamp_compact, user_config_dir, write_text,
};
use magcraft_core::{
    check_geometry, example_ipm, example_spm, DriveAnalysis, MachineModel, MeshedMachine, Priority, Project, SweepResult,
    SweepRunner, Workspace,
};

use crate::canvas::{CanvasOptions, DrawMesh, ViewState};
use crate::icons::{paint, Icon};
use crate::theme::{self, bold, regular, with_alpha, Palette, Theme};
use crate::widgets::{self as w, NavItem};

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Page {
    Welcome,
    Machine,
    Stator,
    Rotor,
    Winding,
    Materials,
    Mesh,
    Sweep,
    Drive,
    Results,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum RTab {
    Maps,
    NoLoad,
    Waveforms,
    Drive,
    Simulate,
    Field,
    Compare,
    Table,
}

#[derive(Debug, Clone)]
enum Pending {
    New,
    Open(PathBuf),
    OpenDialog,
    Example(u8),
    Close,
    Quit,
}

#[derive(Debug, Clone, Copy, PartialEq)]
pub enum ToastKind {
    Info,
    Ok,
    Warn,
    Err,
}

struct Toast {
    text: String,
    kind: ToastKind,
    until: f64,
}

#[derive(Debug, Clone, Copy, PartialEq)]
pub struct FieldRequest {
    pub variant: usize,
    pub point: usize,
    pub phi: f64,
}

/// Model kept between field solves of the same run and design.
pub struct FieldEngine {
    folder: PathBuf,
    variant: usize,
    model: Option<MachineModel>,
    ws: Workspace,
}

pub struct FieldResult {
    pub req: FieldRequest,
    pub draw: DrawMesh,
    pub torque: f64,
    pub phi: f64,
    pub bmax: f64,
    /// lowest magnet margin (H + knee field) at this position, kA/m
    pub margin_min: f64,
    pub error: String,
}

/// Command-line options of the window.
#[derive(Default, Debug, Clone)]
pub struct Args {
    pub screenshot: Option<PathBuf>,
    pub page: Option<String>,
    pub theme: Option<Theme>,
    pub project: Option<PathBuf>,
    pub example: Option<String>,
    pub results: Option<PathBuf>,
    pub open: Option<PathBuf>,
}

struct Screenshot {
    path: PathBuf,
    requested: bool,
    stable: u32,
    done: Arc<AtomicBool>,
}

pub struct App {
    pub pal: Palette,
    pub theme: Theme,
    pub project: Option<Project>,
    pub project_path: Option<PathBuf>,
    pub dirty: bool,
    pub page: Page,
    pub rtab: RTab,
    recent: Vec<PathBuf>,
    toasts: Vec<Toast>,
    show_about: bool,
    pending: Option<Pending>,
    show_unsaved: bool,
    quit_ok: bool,
    title: String,
    pub frames: u64,
    pub time: f64,

    // mesh preview
    pub mesh: Option<Arc<MeshedMachine>>,
    pub mesh_error: String,
    mesh_job: Option<JoinHandle<magcraft_core::Result<MeshedMachine>>>,
    mesh_request: Option<f64>,
    pub draw: Option<DrawMesh>,
    pub view: ViewState,
    pub canvas: CanvasOptions,
    pub mesh_view: ViewState,
    pub mesh_canvas: CanvasOptions,

    // sweep / results
    pub runner: SweepRunner,
    pub log: Vec<String>,
    pub log_open: bool,
    pub runs: Vec<PathBuf>,
    pub result: Option<Arc<SweepResult>>,
    pub result_folder: Option<PathBuf>,
    pub variant: usize,
    pub sel_point: Option<usize>,
    pub map_q: usize,
    /// rpm for the iron loss figures
    pub loss_rpm: f64,
    /// rpm for the back-EMF figures
    pub emf_rpm: f64,
    pub drive: Option<DriveAnalysis>,
    pub drive_variant: usize,
    live_refresh: f64,
    was_running: bool,
    pub map_tex: Option<(String, egui::TextureHandle)>,
    pub eff_tex: Option<(String, egui::TextureHandle)>,

    // field
    field_job: Option<JoinHandle<FieldResult>>,
    pub field: Option<FieldResult>,
    engine: Option<Arc<Mutex<FieldEngine>>>,
    pub field_play: bool,
    pub field_play_t: f64,
    field_want: Option<FieldRequest>,
    pub field_pos: usize,
    pub field_view: ViewState,
    pub field_canvas: CanvasOptions,

    // page state
    pub mat_selected: String,
    pub bh_text: String,
    pub bh_for: String,
    pub dv_text: String,
    pub dv_editing: bool,

    /// drive simulation in time (Results > Drive simulation)
    pub sim: crate::sim_view::SimState,

    shot: Option<Screenshot>,
}

fn safe_name(s: &str) -> String {
    let t: String = s.chars().map(|c| if c.is_ascii_alphanumeric() || c == '-' || c == '_' { c } else { '_' }).collect();
    if t.is_empty() { "untitled".into() } else { t }
}

pub fn open_in_file_manager(p: &Path) {
    #[cfg(target_os = "windows")]
    let _ = std::process::Command::new("explorer").arg(p).spawn();
    #[cfg(target_os = "macos")]
    let _ = std::process::Command::new("open").arg(p).spawn();
    #[cfg(all(unix, not(target_os = "macos")))]
    let _ = std::process::Command::new("xdg-open").arg(p).spawn();
}

const FILTER: &[&str] = &["json"];

impl App {
    pub fn new(cc: &eframe::CreationContext<'_>, args: Args) -> Self {
        theme::install_fonts(&cc.egui_ctx);
        let theme = args.theme.unwrap_or_else(Theme::load);
        let pal = theme::apply(&cc.egui_ctx, theme);
        let field_canvas = CanvasOptions { show_field: true, flux_lines: true, dim_copies: false, ..Default::default() };
        let mesh_canvas = CanvasOptions { show_mesh: true, full_machine: false, ..Default::default() };
        let mut app = Self {
            pal,
            theme,
            project: None,
            project_path: None,
            dirty: false,
            page: Page::Welcome,
            rtab: RTab::Maps,
            recent: Vec::new(),
            toasts: Vec::new(),
            show_about: false,
            pending: None,
            show_unsaved: false,
            quit_ok: false,
            title: String::new(),
            frames: 0,
            time: 0.0,
            mesh: None,
            mesh_error: String::new(),
            mesh_job: None,
            mesh_request: None,
            draw: None,
            view: ViewState::default(),
            canvas: CanvasOptions::default(),
            mesh_view: ViewState::default(),
            mesh_canvas,
            runner: SweepRunner::default(),
            log: Vec::new(),
            log_open: false,
            runs: Vec::new(),
            result: None,
            result_folder: None,
            variant: 0,
            sel_point: None,
            map_q: 0,
            loss_rpm: 3000.0,
            emf_rpm: 1000.0,
            drive: None,
            drive_variant: usize::MAX,
            live_refresh: 0.0,
            was_running: false,
            map_tex: None,
            eff_tex: None,
            field_job: None,
            field: None,
            engine: None,
            field_play: false,
            field_play_t: 0.0,
            field_want: None,
            field_pos: 0,
            field_view: ViewState::default(),
            field_canvas,
            mat_selected: "Steel_NO35".into(),
            bh_text: String::new(),
            bh_for: String::new(),
            dv_text: String::new(),
            dv_editing: false,
            sim: Default::default(),
            shot: None,
        };
        app.load_recent();
        if let Some(p) = &args.screenshot {
            app.shot = Some(Screenshot { path: p.clone(), requested: false, stable: 0, done: Arc::new(AtomicBool::new(false)) });
        }
        if let Some(p) = &args.project {
            app.open_project(p);
        }
        if let Some(e) = &args.example {
            app.open_example(if e == "spm" { 1 } else { 0 });
        }
        if let Some(p) = &args.open {
            app.open_path(p);
        }
        if let Some(r) = &args.results {
            app.load_run(r);
        }
        if let Some(pg) = &args.page {
            app.apply_page_name(pg);
        }
        app
    }

    // ------------------------------------------------------------ toasts
    pub fn toast(&mut self, s: impl Into<String>, kind: ToastKind, seconds: f64) {
        if self.shot.is_some() {
            return; // keep README captures clean
        }
        let text = s.into();
        self.toasts.retain(|t| t.text != text);
        self.toasts.push(Toast { text, kind, until: self.time + seconds });
        if self.toasts.len() > 4 {
            self.toasts.remove(0);
        }
    }

    // ------------------------------------------------------------ project
    fn set_project(&mut self, p: Project, path: Option<PathBuf>) {
        if self.runner.running() {
            self.runner.cancel();
        }
        let has_machine = p.machine.is_some();
        self.project = Some(p);
        self.project_path = path;
        self.dirty = false;
        self.mesh = None;
        self.draw = None;
        self.mesh_error.clear();
        self.result = None;
        self.result_folder = None;
        self.drive = None;
        self.sim.clear();
        self.field = None;
        self.field_want = None;
        self.engine = None;
        self.sel_point = None;
        self.variant = 0;
        self.view = ViewState::default();
        self.mesh_view = ViewState::default();
        self.log.clear();
        self.page = Page::Machine;
        self.map_tex = None;
        self.eff_tex = None;
        self.dv_editing = false;
        if has_machine {
            self.request_mesh();
        }
        self.scan_runs();
        if let Some(r) = self.runs.first().cloned() {
            self.load_run(&r);
        }
    }

    fn run_pending(&mut self, a: Pending) {
        match a {
            Pending::New => self.set_project(Project::default(), None),
            Pending::Open(p) => self.open_project(&p),
            Pending::OpenDialog => {
                if let Some(p) = rfd::FileDialog::new().add_filter("MagCraft project", FILTER).set_title("Open project").pick_file() {
                    self.open_path(&p);
                }
            }
            Pending::Example(k) => self.open_example_now(k),
            Pending::Close => {
                self.project = None;
                self.project_path = None;
                self.result = None;
                self.page = Page::Welcome;
            }
            Pending::Quit => self.quit_ok = true,
        }
    }

    /// runs `a`, asking first if there are unsaved changes
    fn guard(&mut self, a: Pending) {
        if self.dirty {
            self.pending = Some(a);
            self.show_unsaved = true;
        } else {
            self.run_pending(a);
        }
    }

    pub fn new_project(&mut self) {
        self.guard(Pending::New);
    }

    pub fn open_dialog(&mut self) {
        self.guard(Pending::OpenDialog);
    }

    fn open_project(&mut self, p: &Path) {
        match Project::load(p) {
            Ok(pr) => {
                self.set_project(pr, Some(p.to_path_buf()));
                self.add_recent(p);
                let name = p.file_name().map(|s| s.to_string_lossy().to_string()).unwrap_or_default();
                self.toast(format!("Opened {name}"), ToastKind::Ok, 4.0);
            }
            Err(e) => self.toast(format!("Could not open the project: {e}"), ToastKind::Err, 8.0),
        }
    }

    pub fn open_path(&mut self, p: &Path) {
        if p.is_dir() && p.join("results.json").exists() {
            self.load_run(p);
            self.page = Page::Results;
            return;
        }
        self.guard(Pending::Open(p.to_path_buf()));
    }

    pub fn open_example(&mut self, which: u8) {
        self.guard(Pending::Example(which));
    }

    fn open_example_now(&mut self, which: u8) {
        let file = if which == 0 { "ipm_v_8p48s.magcraft.json" } else { "spm_10p12s.magcraft.json" };
        let mut p = if which == 0 { example_ipm() } else { example_spm() };
        for d in example_dirs() {
            let f = d.join(file);
            if f.exists() {
                if let Ok(q) = Project::load(&f) {
                    p = q;
                }
                break;
            }
        }
        self.set_project(p, None); // untitled: the bundled file stays untouched
        self.toast(
            if which == 0 { "Example: 8-pole 48-slot V-shape IPM" } else { "Example: 10-pole 12-slot surface PM" },
            ToastKind::Info,
            5.0,
        );
    }

    pub fn save_project(&mut self, save_as: bool) -> bool {
        let Some(proj) = &self.project else { return false };
        let mut path = self.project_path.clone();
        if save_as || path.is_none() {
            let def = proj.machine.as_ref().map(|m| safe_name(&m.name)).unwrap_or_else(|| "project".into());
            let Some(mut p) = rfd::FileDialog::new()
                .add_filter("MagCraft project", FILTER)
                .set_title("Save project")
                .set_file_name(format!("{def}.magcraft.json"))
                .save_file()
            else {
                return false;
            };
            if !p.to_string_lossy().ends_with(".json") {
                let mut s = p.into_os_string();
                s.push(".magcraft.json");
                p = PathBuf::from(s);
            }
            path = Some(p);
        }
        let path = path.unwrap();
        match proj.save(&path) {
            Ok(()) => {
                let moved = self.project_path.as_ref() != Some(&path);
                self.project_path = Some(path.clone());
                self.dirty = false;
                self.add_recent(&path);
                if moved {
                    self.scan_runs();
                }
                let name = path.file_name().map(|s| s.to_string_lossy().to_string()).unwrap_or_default();
                self.toast(format!("Saved {name}"), ToastKind::Ok, 4.0);
                true
            }
            Err(e) => {
                self.toast(format!("Could not save: {e}"), ToastKind::Err, 8.0);
                false
            }
        }
    }

    pub fn mark_changed(&mut self, geometry: bool) {
        self.dirty = true;
        self.drive = None;
        if geometry {
            self.request_mesh();
        }
    }

    fn recent_file() -> PathBuf {
        user_config_dir().join("recent.txt")
    }

    fn load_recent(&mut self) {
        self.recent = std::fs::read_to_string(Self::recent_file())
            .unwrap_or_default()
            .lines()
            .filter(|l| !l.trim().is_empty())
            .map(PathBuf::from)
            .filter(|p| p.exists())
            .collect();
    }

    fn add_recent(&mut self, p: &Path) {
        let a = std::path::absolute(p).unwrap_or_else(|_| p.to_path_buf());
        self.recent.retain(|r| r != &a);
        self.recent.insert(0, a);
        self.recent.truncate(8);
        let s: String = self.recent.iter().map(|r| format!("{}\n", r.display())).collect();
        let _ = write_text(&Self::recent_file(), &s);
    }

    // ------------------------------------------------------------ meshing (background)
    fn request_mesh(&mut self) {
        self.mesh_request = Some(self.time);
    }

    fn poll_mesh(&mut self, ctx: &egui::Context) {
        if self.mesh_job.as_ref().is_some_and(|j| j.is_finished()) {
            let job = self.mesh_job.take().unwrap();
            match job.join() {
                Ok(Ok(m)) => {
                    let custom = self.project.as_ref().map(|p| p.custom_materials.clone()).unwrap_or_default();
                    self.draw = Some(crate::canvas::make_draw_mesh(&m, 0, &custom));
                    self.mesh = Some(Arc::new(m));
                    self.mesh_error.clear();
                }
                Ok(Err(e)) => self.mesh_error = e.0,
                Err(_) => self.mesh_error = "the mesher stopped unexpectedly".into(),
            }
        }
        let Some(t) = self.mesh_request else { return };
        if self.mesh_job.is_some() {
            ctx.request_repaint();
            return;
        }
        let Some(p) = &self.project else { return };
        let Some(m) = p.machine.clone() else { return };
        if self.time - t < 0.35 {
            ctx.request_repaint_after(std::time::Duration::from_millis(100));
            return; // wait until typing stops
        }
        self.mesh_request = None;
        if !check_geometry(&m).is_empty() {
            return;
        }
        let s = p.mesh.clone();
        let c = ctx.clone();
        self.mesh_job = Some(std::thread::spawn(move || {
            let r = magcraft_core::build_mesh(&m, &s);
            c.request_repaint();
            r
        }));
    }

    // ------------------------------------------------------------ sweeps and runs
    pub fn results_root(&self) -> PathBuf {
        if let Some(pp) = &self.project_path {
            let name = pp.file_name().map(|s| s.to_string_lossy().to_string()).unwrap_or_default();
            let stem = name.split('.').next().unwrap_or("project").to_string();
            return pp.parent().unwrap_or(Path::new(".")).join(format!("{stem}_results"));
        }
        let name =
            self.project.as_ref().and_then(|p| p.machine.as_ref()).map(|m| safe_name(&m.name)).unwrap_or_else(|| "untitled".into());
        user_config_dir().join("results").join(name)
    }

    pub fn scan_runs(&mut self) {
        self.runs.clear();
        if let Ok(rd) = std::fs::read_dir(self.results_root()) {
            for e in rd.flatten() {
                let p = e.path();
                if p.is_dir() && p.join("results.json").exists() {
                    self.runs.push(p);
                }
            }
        }
        self.runs.sort_by(|a, b| b.file_name().cmp(&a.file_name()));
    }

    fn current_limit(&self) -> f64 {
        self.project
            .as_ref()
            .map(|p| p.drive.current_limit)
            .or_else(|| self.result.as_ref().map(|r| r.project.drive.current_limit))
            .unwrap_or(f64::MAX)
    }

    pub fn load_run(&mut self, folder: &Path) {
        match SweepResult::load(folder) {
            Ok(r) => {
                let lim = self.current_limit();
                self.sel_point = r.variants.first().and_then(|v| best_point(v, lim));
                self.result = Some(Arc::new(r));
                self.result_folder = Some(folder.to_path_buf());
                self.variant = 0;
                self.drive = None;
                self.field = None;
                self.field_want = None;
                self.engine = None;
                self.field_pos = 0;
                self.map_tex = None;
                self.eff_tex = None;
            }
            Err(e) => self.toast(format!("Could not read results: {e}"), ToastKind::Err, 8.0),
        }
    }

    pub fn start_sweep(&mut self) {
        let Some(p) = &self.project else { return };
        let Some(m) = &p.machine else { return };
        if self.runner.running() {
            return;
        }
        let errs = check_geometry(m);
        if let Some(e) = errs.first() {
            let e = e.clone();
            self.toast(format!("Fix the machine data first: {e}"), ToastKind::Warn, 8.0);
            self.page = Page::Machine;
            return;
        }
        let folder = self.results_root().join(timestamp_compact());
        let p = p.clone();
        self.log.clear();
        self.log_open = true;
        self.result = None;
        self.result_folder = Some(folder.clone());
        self.drive = None;
        self.field = None;
        self.field_want = None;
        self.engine = None;
        self.sel_point = None;
        self.variant = 0;
        self.map_tex = None;
        self.runner.start(p, folder);
        self.page = Page::Results;
        self.rtab = RTab::Maps;
        self.live_refresh = 0.0;
    }

    fn poll_sweep(&mut self, ctx: &egui::Context) {
        self.log.extend(self.runner.take_log());
        if self.log.len() > 4000 {
            let n = self.log.len() - 4000;
            self.log.drain(..n);
        }
        let running = self.runner.running();
        if running {
            ctx.request_repaint_after(std::time::Duration::from_millis(250));
            if self.time - self.live_refresh > 0.5 {
                self.live_refresh = self.time;
                if let Some(s) = self.runner.snapshot() {
                    if self.sel_point.is_none() {
                        if let Some(v) = s.variants.first() {
                            self.sel_point = best_point(v, self.current_limit());
                        }
                    }
                    self.result = Some(Arc::new(s));
                    self.drive = None;
                    self.map_tex = None;
                }
            }
        }
        if self.was_running && !running {
            let st = self.runner.status();
            if let Some(s) = self.runner.snapshot() {
                self.result = Some(Arc::new(s));
            }
            self.drive = None;
            self.map_tex = None;
            if let Some(r) = &self.result {
                if let Some(v) = r.variants.get(self.variant.min(r.variants.len().saturating_sub(1))) {
                    if let Some(b) = best_point(v, self.current_limit()) {
                        self.sel_point = Some(b);
                    }
                }
            }
            self.scan_runs();
            if !st.error.is_empty() {
                self.toast(format!("Sweep failed: {}", st.error), ToastKind::Err, 10.0);
            } else if self.result.as_ref().is_some_and(|r| r.cancelled) {
                self.toast("Sweep stopped. Partial results were saved.", ToastKind::Warn, 6.0);
            } else {
                self.toast(format!("Sweep finished in {}", duration_text(st.elapsed)), ToastKind::Ok, 6.0);
            }
        }
        self.was_running = running;
    }

    pub fn ensure_drive(&mut self) {
        let Some(r) = &self.result else { return };
        if self.drive.is_none() || self.drive_variant != self.variant {
            let ds = self.project.as_ref().map(|p| p.drive.clone()).unwrap_or_else(|| r.project.drive.clone());
            self.drive = Some(magcraft_core::analyze_drive(r, self.variant, &ds));
            self.drive_variant = self.variant;
            self.eff_tex = None;
        }
    }

    // ------------------------------------------------------------ field (background)
    pub fn request_field(&mut self) {
        let Some(r) = &self.result else { return };
        let Some(sp) = self.sel_point else { return };
        if r.positions.is_empty() {
            return;
        }
        self.field_pos = self.field_pos.min(r.positions.len() - 1);
        let want = FieldRequest { variant: self.variant, point: sp, phi: r.positions[self.field_pos] };
        if self.field.as_ref().map(|f| f.req) != Some(want) {
            self.field_want = Some(want);
        } else {
            self.field_want = None;
        }
    }

    pub fn meshing(&self) -> bool {
        self.mesh_job.is_some() || self.mesh_request.is_some()
    }

    pub fn field_busy(&self) -> bool {
        self.field_job.is_some()
    }

    fn poll_field(&mut self, ctx: &egui::Context) {
        if self.field_job.as_ref().is_some_and(|j| j.is_finished()) {
            if let Ok(f) = self.field_job.take().unwrap().join() {
                if !f.error.is_empty() {
                    let e = f.error.clone();
                    self.toast(format!("Field plot: {e}"), ToastKind::Err, 6.0);
                    self.field_want = None;
                }
                self.field = Some(f);
            }
        }
        if self.field_job.is_some() {
            return;
        }
        let Some(want) = self.field_want.take() else { return };
        let Some(res) = self.result.clone() else { return };
        if self.field.as_ref().map(|f| f.req) == Some(want) {
            return;
        }
        let folder = self.result_folder.clone().unwrap_or_default();
        let fresh = match &self.engine {
            Some(e) => {
                let g = e.lock().unwrap();
                g.folder != folder || g.variant != want.variant
            }
            None => true,
        };
        if fresh {
            self.engine = Some(Arc::new(Mutex::new(FieldEngine { folder, variant: want.variant, model: None, ws: Workspace::default() })));
        }
        let eng = self.engine.clone().unwrap();
        let c = ctx.clone();
        self.field_job = Some(std::thread::spawn(move || {
            let out = solve_field(&res, want, &eng);
            c.request_repaint();
            out
        }));
    }

    // ------------------------------------------------------------ screenshots / pages by name
    fn apply_page_name(&mut self, p: &str) {
        // "maps:ld", "field:magnets" pick a map quantity or field colouring too
        let (p, sub) = p.split_once(':').unwrap_or((p, ""));
        if let Some(k) = ["torque", "ripple", "ld-flux", "lq-flux", "ld", "lq", "iron", "demag"].iter().position(|x| *x == sub) {
            self.map_q = k;
        }
        match sub {
            "magnets" => {
                self.field_canvas.show_field = true;
                self.field_canvas.demag = true;
            }
            "materials" => self.field_canvas.show_field = false,
            // "simulation:dq", "simulation:voltage": the lower plots of the drive simulation
            "dq" => self.sim.show(1, 0),
            "voltage" => self.sim.show(2, 1),
            _ => {}
        }
        self.page = match p {
            "welcome" => Page::Welcome,
            "machine" => Page::Machine,
            "stator" => Page::Stator,
            "rotor" => Page::Rotor,
            "winding" => Page::Winding,
            "mesh" => Page::Mesh,
            "materials" => Page::Materials,
            "sweep" => Page::Sweep,
            "drive" => Page::Drive,
            _ => {
                self.rtab = match p {
                    "waveforms" => RTab::Waveforms,
                    "no-load" => RTab::NoLoad,
                    "torque-speed" => RTab::Drive,
                    "simulation" => RTab::Simulate,
                    "field" => RTab::Field,
                    "compare" => RTab::Compare,
                    "table" => RTab::Table,
                    _ => RTab::Maps,
                };
                Page::Results
            }
        };
    }

    fn busy(&self) -> bool {
        self.mesh_job.is_some()
            || self.sim.busy()
            || self.mesh_request.is_some()
            || self.field_job.is_some()
            || self.field_want.is_some()
            || self.runner.running()
            || self.field_play
    }

    fn handle_screenshot(&mut self, ctx: &egui::Context) {
        let busy = self.busy();
        let Some(s) = &mut self.shot else { return };
        ctx.request_repaint();
        if s.done.load(Ordering::Relaxed) {
            ctx.send_viewport_cmd(ViewportCommand::Close);
            return;
        }
        if busy {
            s.stable = 0;
            return;
        }
        s.stable += 1;
        if s.requested || s.stable < 8 || self.frames < 12 {
            return;
        }
        s.requested = true;
        let path = s.path.clone();
        let done = s.done.clone();
        let c = ctx.clone();
        ctx.send_viewport_cmd(ViewportCommand::Screenshot(egui::ScreenshotCallback::new(move |img| {
            let [w, h] = img.resolution();
            let mut buf = Vec::with_capacity(w * h * 4);
            for p in img.pixels() {
                buf.extend_from_slice(&p.to_srgba_unmultiplied());
            }
            match image::RgbaImage::from_raw(w as u32, h as u32, buf).map(|im| im.save(&path)) {
                Some(Ok(())) => println!("wrote {}", path.display()),
                Some(Err(e)) => eprintln!("could not write {}: {e}", path.display()),
                None => eprintln!("bad screenshot buffer"),
            }
            done.store(true, Ordering::Relaxed);
            c.request_repaint();
        })));
    }

    pub fn set_theme(&mut self, ctx: &egui::Context, t: Theme) {
        self.theme = t;
        self.pal = theme::apply(ctx, t);
        self.map_tex = None;
        self.eff_tex = None;
        if self.shot.is_none() {
            t.remember();
        }
    }

    fn window_title(&self) -> String {
        match &self.project {
            None => "MagCraft".into(),
            Some(p) => {
                let n = match &self.project_path {
                    Some(pp) => pp.file_name().map(|s| s.to_string_lossy().to_string()).unwrap_or_default(),
                    None => p.machine.as_ref().map(|m| m.name.clone()).unwrap_or_else(|| "Untitled".into()),
                };
                format!("{n}{} - MagCraft", if self.dirty { " *" } else { "" })
            }
        }
    }

    // ------------------------------------------------------------ frame
    fn shortcuts(&mut self, ctx: &egui::Context) {
        let (save_as, save, open, new, run) = ctx.input_mut(|i| {
            (
                i.consume_key(Modifiers::COMMAND | Modifiers::SHIFT, Key::S),
                i.consume_key(Modifiers::COMMAND, Key::S),
                i.consume_key(Modifiers::COMMAND, Key::O),
                i.consume_key(Modifiers::COMMAND, Key::N),
                i.consume_key(Modifiers::NONE, Key::F5),
            )
        });
        if save_as {
            self.save_project(true);
        } else if save {
            self.save_project(false);
        }
        if open {
            self.open_dialog();
        }
        if new {
            self.new_project();
        }
        if run && self.project.is_some() {
            self.start_sweep();
        }
        let dropped: Vec<PathBuf> = ctx.input(|i| i.raw.dropped_files.iter().map(|f| f.path().to_path_buf()).collect());
        if let Some(p) = dropped.first() {
            self.open_path(p);
        }
        if ctx.input(|i| i.viewport().close_requested()) && self.dirty && !self.quit_ok {
            ctx.send_viewport_cmd(ViewportCommand::CancelClose);
            self.guard(Pending::Quit);
        }
        if self.quit_ok {
            ctx.send_viewport_cmd(ViewportCommand::Close);
        }
    }

    pub fn frame(&mut self, ui: &mut Ui) {
        let ctx = ui.ctx().clone();
        self.frames += 1;
        self.time = ctx.input(|i| i.time);
        self.poll_mesh(&ctx);
        self.poll_sweep(&ctx);
        self.poll_field(&ctx);
        self.shortcuts(&ctx);
        let t = self.window_title();
        if t != self.title {
            ctx.send_viewport_cmd(ViewportCommand::Title(t.clone()));
            self.title = t;
        }
        let pal = self.pal.clone();

        egui::Panel::top("top")
            .exact_size(38.0)
            .resizable(false)
            .frame(Frame::new().fill(pal.top_bg).inner_margin(Margin::symmetric(10, 0)).stroke(Stroke::new(1.0, pal.border)))
            .show(ui, |ui| self.top_bar(ui));
        let welcome = self.project.is_none() || self.page == Page::Welcome;
        if !welcome {
            egui::Panel::bottom("status")
                .exact_size(25.0)
                .resizable(false)
                .frame(Frame::new().fill(pal.bottom_bg).inner_margin(Margin::symmetric(10, 0)).stroke(Stroke::new(1.0, pal.border)))
                .show(ui, |ui| self.status_bar(ui));
            if self.log_open {
                egui::Panel::bottom("log")
                    .default_size(170.0)
                    .resizable(true)
                    .frame(Frame::new().fill(pal.panel).inner_margin(Margin::symmetric(14, 8)).stroke(Stroke::new(1.0, pal.border)))
                    .show(ui, |ui| self.log_panel(ui));
            }
            egui::Panel::left("side")
                .exact_size(228.0)
                .resizable(false)
                .frame(Frame::new().fill(pal.side_bg).inner_margin(Margin::symmetric(8, 8)).stroke(Stroke::new(1.0, pal.border)))
                .show(ui, |ui| self.side_panel(ui));
            egui::Panel::right("props")
                .exact_size(344.0)
                .resizable(false)
                .frame(Frame::new().fill(pal.panel).inner_margin(Margin::ZERO).stroke(Stroke::new(1.0, pal.border)))
                .show(ui, |ui| {
                    // inspector title bar
                    let (r, _) = ui.allocate_exact_size(Vec2::new(ui.available_width(), 34.0), Sense::hover());
                    ui.painter().text(Pos2::new(r.left() + 14.0, r.center().y), Align2::LEFT_CENTER, "Properties", bold(12.5), pal.text);
                    ui.painter().hline(r.x_range(), r.bottom() - 0.5, Stroke::new(1.0, pal.border));
                    egui::ScrollArea::vertical()
                        .auto_shrink([false, false])
                        .show(ui, |ui| w::inspector(true, || self.property_panel(ui)));
                });
            egui::CentralPanel::default()
                .frame(Frame::new().fill(pal.surface).inner_margin(Margin::same(14)))
                .show(ui, |ui| self.main_area(ui));
        } else {
            egui::CentralPanel::default().frame(Frame::new().fill(pal.surface)).show(ui, |ui| self.welcome(ui));
        }
        self.unsaved_dialog(&ctx);
        self.about_dialog(&ctx);
        self.draw_toasts(&ctx);
        self.handle_screenshot(&ctx);
    }

    // ------------------------------------------------------------ top bar
    fn top_bar(&mut self, ui: &mut Ui) {
        let pal = self.pal.clone();
        let ctx = ui.ctx().clone();
        let tc = pal.top_text;
        let cmd = if cfg!(target_os = "macos") { "Cmd" } else { "Ctrl" };
        ui.horizontal_centered(|ui| {
            ui.spacing_mut().item_spacing.x = 2.0;
            crate::icons::icon(ui, Icon::Logo, 18.0, if pal.dark_side && pal.light { crate::theme::mix(pal.accent, Color32::WHITE, 0.3) } else { pal.accent });
            ui.add_space(4.0);
            ui.label(RichText::new("MagCraft").font(bold(13.5)).color(tc));
            ui.add_space(14.0);
            {
                let wv = &mut ui.visuals_mut().widgets;
                let hov = with_alpha(tc, 0.09);
                wv.inactive.weak_bg_fill = Color32::TRANSPARENT;
                wv.inactive.bg_stroke = Stroke::NONE;
                wv.hovered.weak_bg_fill = hov;
                wv.hovered.bg_stroke = Stroke::NONE;
                wv.open.weak_bg_fill = with_alpha(tc, 0.13);
                wv.open.bg_stroke = Stroke::NONE;
                wv.active.weak_bg_fill = with_alpha(tc, 0.13);
                wv.active.bg_stroke = Stroke::NONE;
            }
            ui.spacing_mut().button_padding = Vec2::new(9.0, 4.0);
            let has = self.project.is_some();
            ui.menu_button(RichText::new("File").color(tc), |ui| {
                ui.set_min_width(230.0);
                if menu_item(ui, &pal, Icon::Plus, "New project", &format!("{cmd}+N")) {
                    self.new_project();
                }
                if menu_item(ui, &pal, Icon::Folder, "Open...", &format!("{cmd}+O")) {
                    self.open_dialog();
                }
                ui.menu_button("Open example", |ui| {
                    if menu_item(ui, &pal, Icon::Rotor, "V-shape IPM, 8 poles 48 slots", "") {
                        self.open_example(0);
                    }
                    if menu_item(ui, &pal, Icon::Machine, "Surface PM, 10 poles 12 slots", "") {
                        self.open_example(1);
                    }
                });
                ui.add_enabled_ui(!self.recent.is_empty(), |ui| {
                    ui.menu_button("Open recent", |ui| {
                        for r in self.recent.clone() {
                            if menu_item(ui, &pal, Icon::File, &r.display().to_string(), "") {
                                self.open_path(&r);
                            }
                        }
                    });
                });
                ui.separator();
                ui.add_enabled_ui(has, |ui| {
                    if menu_item(ui, &pal, Icon::Save, "Save", &format!("{cmd}+S")) {
                        self.save_project(false);
                    }
                    if menu_item(ui, &pal, Icon::Save, "Save as...", &format!("{cmd}+Shift+S")) {
                        self.save_project(true);
                    }
                    if menu_item(ui, &pal, Icon::Results, "Open results folder...", "") {
                        if let Some(p) = rfd::FileDialog::new().set_directory(self.results_root()).pick_folder() {
                            self.open_path(&p);
                        }
                    }
                    ui.separator();
                    if menu_item(ui, &pal, Icon::Close, "Close project", "") {
                        self.guard(Pending::Close);
                    }
                });
                if menu_item(ui, &pal, Icon::Stop, "Quit", "") {
                    ctx.send_viewport_cmd(ViewportCommand::Close);
                }
            });
            ui.menu_button(RichText::new("View").color(tc), |ui| {
                ui.set_min_width(220.0);
                ui.checkbox(&mut self.canvas.full_machine, "Full machine");
                ui.checkbox(&mut self.canvas.show_mesh, "Mesh edges");
                ui.checkbox(&mut self.canvas.dim_copies, "Fade copied sectors");
                ui.checkbox(&mut self.log_open, "Log panel");
                ui.separator();
                if menu_item(ui, &pal, Icon::Target, "Reset zoom", "") {
                    self.view = ViewState::default();
                    self.mesh_view = ViewState::default();
                    self.field_view = ViewState::default();
                }
                ui.separator();
                ui.label(RichText::new("Style").color(pal.muted).size(12.0));
                for t in Theme::ALL {
                    if ui.radio(self.theme == t, t.name()).clicked() {
                        self.set_theme(&ctx, t);
                        ui.close();
                    }
                }
            });
            ui.menu_button(RichText::new("Run").color(tc), |ui| {
                ui.set_min_width(200.0);
                let can = self.project.as_ref().is_some_and(|p| p.machine.is_some()) && !self.runner.running();
                ui.add_enabled_ui(can, |ui| {
                    if menu_item(ui, &pal, Icon::Play, "Run sweep", "F5") {
                        self.start_sweep();
                    }
                });
                ui.add_enabled_ui(self.runner.running(), |ui| {
                    if menu_item(ui, &pal, Icon::Stop, "Stop", "") {
                        self.runner.cancel();
                    }
                });
            });
            ui.menu_button(RichText::new("Help").color(tc), |ui| {
                ui.set_min_width(200.0);
                if menu_item(ui, &pal, Icon::Info, "About MagCraft", "") {
                    self.show_about = true;
                }
                if menu_item(ui, &pal, Icon::Home, "Start page", "") {
                    self.page = Page::Welcome;
                }
            });
            ui.with_layout(Layout::right_to_left(Align::Center), |ui| {
                ui.spacing_mut().item_spacing.x = 8.0;
                // style selector
                {
                    let wv = &mut ui.visuals_mut().widgets;
                    wv.inactive.bg_stroke = Stroke::new(1.0, with_alpha(tc, 0.22));
                    wv.hovered.bg_stroke = Stroke::new(1.0, with_alpha(tc, 0.4));
                    wv.inactive.fg_stroke = Stroke::new(1.0, tc);
                    wv.hovered.fg_stroke = Stroke::new(1.0, tc);
                }
                let mut th = self.theme;
                egui::ComboBox::from_id_salt("style")
                    .width(92.0)
                    .selected_text(RichText::new(th.name()).color(tc).size(12.5))
                    .show_ui(ui, |ui| {
                        for t in Theme::ALL {
                            ui.selectable_value(&mut th, t, t.name());
                        }
                    })
                    .response
                    .on_hover_text("Colour style");
                if th != self.theme {
                    self.set_theme(&ctx, th);
                }
                ui.add_space(4.0);
                let (sep, _) = ui.allocate_exact_size(Vec2::new(1.0, 20.0), Sense::hover());
                ui.painter().vline(sep.center().x, sep.y_range(), Stroke::new(1.0, with_alpha(tc, 0.18)));
                ui.add_space(4.0);
                // run controls
                if self.runner.running() {
                    let st = self.runner.status();
                    if w::danger_button(ui, &pal, Icon::Stop, "Stop", Vec2::new(78.0, 26.0)).clicked() {
                        self.runner.cancel();
                    }
                    let frac = if st.total > 0 { st.done as f32 / st.total as f32 } else { 0.0 };
                    ui.add(egui::ProgressBar::new(frac).desired_width(140.0).desired_height(5.0).fill(pal.accent).corner_radius(CornerRadius::same(2)));
                    ui.label(RichText::new(format!("{} / {}", st.done, st.total)).color(tc).size(12.5));
                } else {
                    let can = self.project.as_ref().is_some_and(|p| p.machine.is_some());
                    if w::primary_button(ui, &pal, Icon::Play, "Run sweep", Vec2::new(112.0, 26.0), can).on_hover_text("Run the parametric sweep (F5)").clicked() {
                        self.start_sweep();
                    }
                }
            });
        });
    }

    // ------------------------------------------------------------ sidebar
    fn side_panel(&mut self, ui: &mut Ui) {
        let pal = self.pal.clone();
        let Some(p) = &self.project else { return };
        let pname = self
            .project_path
            .as_ref()
            .and_then(|pp| pp.file_name())
            .map(|s| s.to_string_lossy().to_string())
            .unwrap_or_else(|| "Untitled project".into());
        let mname = p.machine.as_ref().map(|m| m.name.clone()).unwrap_or_else(|| "No machine yet".into());
        w::nav_section(ui, &pal, "PROJECT");
        ui.horizontal(|ui| {
            ui.add_space(8.0);
            ui.spacing_mut().item_spacing.x = 6.0;
            crate::icons::icon(ui, Icon::File, 14.0, pal.side_muted);
            ui.add(egui::Label::new(RichText::new(pname).font(bold(13.0)).color(pal.side_text)).truncate());
            if self.dirty {
                w::status_dot(ui, pal.warn, false);
            }
        });
        ui.horizontal(|ui| {
            ui.add_space(28.0);
            ui.add(egui::Label::new(RichText::new(mname).size(12.0).color(pal.side_muted)).truncate());
        });
        let has_m = p.machine.is_some();
        let rotor_label = match p.machine.as_ref().map(|m| m.rotor.kind) {
            Some(magcraft_core::RotorType::VShapeIPM) => "Rotor  \u{00b7}  IPM",
            Some(magcraft_core::RotorType::SurfacePM) => "Rotor  \u{00b7}  SPM",
            None => "Rotor",
        };
        let runs = self.runs.len();
        let page = self.page;
        let mut go: Option<Page> = None;
        let mut item = |ui: &mut Ui, ic: Icon, label: &str, pg: Page, depth: u8, enabled: bool, badge: Option<String>| {
            if w::nav_item(ui, &pal, NavItem { icon: ic, label, selected: page == pg, enabled, badge, depth }).clicked() {
                go = Some(pg);
            }
        };
        w::nav_section(ui, &pal, "MODEL");
        item(ui, Icon::Machine, if has_m { "Machine" } else { "Machine (empty)" }, Page::Machine, 0, true, None);
        if has_m {
            item(ui, Icon::Stator, "Stator", Page::Stator, 1, true, None);
            item(ui, Icon::Rotor, rotor_label, Page::Rotor, 1, true, None);
            item(ui, Icon::Winding, "Winding", Page::Winding, 1, true, None);
        }
        item(ui, Icon::Materials, "Materials", Page::Materials, 0, true, None);
        item(ui, Icon::Mesh, "Mesh", Page::Mesh, 0, has_m, None);
        w::nav_section(ui, &pal, "ANALYSIS");
        item(ui, Icon::Sweep, "Parametric sweep", Page::Sweep, 0, has_m, None);
        item(ui, Icon::Drive, "Drive limits", Page::Drive, 0, has_m, None);
        item(ui, Icon::Results, "Results", Page::Results, 0, true, (runs > 0).then(|| runs.to_string()));
        if let Some(g) = go {
            self.page = g;
        }
        ui.with_layout(Layout::bottom_up(Align::Min), |ui| {
            ui.add_space(2.0);
            if let Some(pp) = &self.project {
                let th = if pp.sweep.threads > 0 { pp.sweep.threads as usize } else { default_threads() };
                ui.horizontal(|ui| {
                    ui.add_space(8.0);
                    crate::icons::icon(ui, Icon::Cpu, 12.0, pal.side_muted);
                    ui.label(RichText::new(format!("Solver  {th} threads, {} priority", pp.sweep.priority.key())).size(11.5).color(pal.side_muted));
                });
            }
        });
    }

    // ------------------------------------------------------------ status bar and log
    fn status_bar(&mut self, ui: &mut Ui) {
        let pal = self.pal.clone();
        ui.horizontal_centered(|ui| {
            if self.runner.running() {
                let st = self.runner.status();
                w::status_dot(ui, pal.accent, true);
                let frac = if st.total > 0 { st.done as f32 / st.total as f32 } else { 0.0 };
                ui.add(
                    egui::ProgressBar::new(frac)
                        .desired_width(200.0)
                        .desired_height(12.0)
                        .fill(pal.accent)
                        .corner_radius(CornerRadius::same(2))
                        .text(RichText::new(format!("{} / {} field solutions", st.done, st.total)).size(10.5).color(Color32::WHITE)),
                );
                let mut s = format!("{}   elapsed {}", st.stage, duration_text(st.elapsed));
                if st.eta >= 0.0 {
                    s += &format!("   left about {}", duration_text(st.eta));
                }
                ui.label(RichText::new(s).size(12.5));
            } else if self.mesh_job.is_some() || self.mesh_request.is_some() {
                w::status_dot(ui, pal.warn, true);
                ui.label(RichText::new("Meshing...").size(12.5));
            } else if self.field_job.is_some() {
                w::status_dot(ui, pal.warn, true);
                ui.label(RichText::new("Solving field...").size(12.5));
            } else {
                w::status_dot(ui, pal.ok, false);
                ui.label(RichText::new("Ready").size(12.0).color(pal.muted));
            }
            ui.with_layout(Layout::right_to_left(Align::Center), |ui| {
                let (rect, resp) = ui.allocate_exact_size(Vec2::new(58.0, 19.0), Sense::click());
                let p = ui.painter();
                if self.log_open || resp.hovered() {
                    p.rect_filled(rect, CornerRadius::same(3), with_alpha(pal.accent, 0.12));
                }
                paint(p, Icon::Log, Pos2::new(rect.left() + 14.0, rect.center().y), 13.0, if self.log_open { pal.accent } else { pal.muted });
                p.text(Pos2::new(rect.left() + 28.0, rect.center().y), Align2::LEFT_CENTER, "Log", regular(12.0), pal.text);
                if resp.clicked() {
                    self.log_open = !self.log_open;
                }
                if let Some(pp) = &self.project {
                    ui.add_space(12.0);
                    let th = if pp.sweep.threads > 0 { pp.sweep.threads as usize } else { default_threads() };
                    let pr = match pp.sweep.priority {
                        Priority::Low => "low",
                        Priority::Normal => "normal",
                        Priority::High => "high",
                    };
                    ui.label(RichText::new(format!("Priority {pr}")).size(12.0).color(pal.muted));
                    crate::icons::icon(ui, Icon::Speed, 13.0, pal.muted);
                    ui.add_space(8.0);
                    ui.label(RichText::new(format!("{th} threads")).size(12.0).color(pal.muted));
                    crate::icons::icon(ui, Icon::Cpu, 13.0, pal.muted);
                    if let Some(m) = &self.mesh {
                        ui.add_space(8.0);
                        ui.label(RichText::new(format!("{} nodes", m.node_count())).size(12.0).color(pal.muted));
                        crate::icons::icon(ui, Icon::Mesh, 13.0, pal.muted);
                    }
                }
            });
        });
    }

    fn log_panel(&mut self, ui: &mut Ui) {
        let pal = self.pal.clone();
        ui.horizontal(|ui| {
            crate::icons::icon(ui, Icon::Log, 14.0, pal.accent);
            ui.label(RichText::new("Sweep log").font(bold(13.0)));
            ui.with_layout(Layout::right_to_left(Align::Center), |ui| {
                if w::icon_button(ui, &pal, Icon::Close, "").on_hover_text("Hide").clicked() {
                    self.log_open = false;
                }
                if w::icon_button(ui, &pal, Icon::Copy, "").on_hover_text("Copy").clicked() {
                    ui.ctx().copy_text(self.log.join("\n"));
                }
            });
        });
        egui::ScrollArea::vertical().stick_to_bottom(true).auto_shrink([false, false]).show(ui, |ui| {
            if self.log.is_empty() {
                ui.label(RichText::new("The sweep log appears here.").color(pal.muted));
            }
            for l in &self.log {
                ui.label(RichText::new(l).monospace().size(12.0));
            }
        });
    }

    // ------------------------------------------------------------ dialogs and toasts
    fn unsaved_dialog(&mut self, ctx: &egui::Context) {
        if !self.show_unsaved {
            return;
        }
        let pal = self.pal.clone();
        let mut choice = 0;
        let resp = egui::Modal::new(Id::unique("unsaved")).show(ctx, |ui| {
            ui.set_width(380.0);
            ui.horizontal(|ui| {
                w::icon_badge(ui, &pal, Icon::Warn, 36.0, pal.warn);
                ui.vertical(|ui| {
                    ui.label(RichText::new("Unsaved changes").font(bold(16.0)));
                    ui.label(RichText::new("The project has changes that are not saved yet.").color(pal.muted));
                });
            });
            ui.add_space(14.0);
            ui.horizontal(|ui| {
                if w::primary_button(ui, &pal, Icon::Save, "Save", Vec2::new(110.0, 32.0), true).clicked() {
                    choice = 1;
                }
                if w::icon_button(ui, &pal, Icon::Trash, "Discard").clicked() {
                    choice = 2;
                }
                if w::icon_button(ui, &pal, Icon::Close, "Cancel").clicked() {
                    choice = 3;
                }
            });
        });
        if resp.should_close() && choice == 0 {
            choice = 3;
        }
        match choice {
            1 => {
                self.show_unsaved = false;
                if self.save_project(false) {
                    if let Some(a) = self.pending.take() {
                        self.run_pending(a);
                    }
                }
                self.pending = None;
            }
            2 => {
                self.show_unsaved = false;
                self.dirty = false;
                if let Some(a) = self.pending.take() {
                    self.run_pending(a);
                }
            }
            3 => {
                self.show_unsaved = false;
                self.pending = None;
            }
            _ => {}
        }
    }

    fn about_dialog(&mut self, ctx: &egui::Context) {
        if !self.show_about {
            return;
        }
        let pal = self.pal.clone();
        let resp = egui::Modal::new(Id::unique("about")).show(ctx, |ui| {
            ui.set_width(440.0);
            ui.horizontal(|ui| {
                crate::icons::icon(ui, Icon::Logo, 54.0, pal.accent);
                ui.add_space(6.0);
                ui.vertical(|ui| {
                    ui.label(RichText::new("MagCraft").font(bold(26.0)).color(pal.accent));
                    ui.label(RichText::new(format!("Version {}", magcraft_core::VERSION)).color(pal.muted));
                });
            });
            ui.add_space(10.0);
            ui.label("2-D magnetostatic finite-element sweeps for permanent-magnet motors.");
            ui.label("Free and open source under the GNU GPL v3.");
            ui.add_space(6.0);
            ui.label(
                RichText::new("Written in Rust with egui, egui_plot, faer and spade. Font: Inter (SIL OFL 1.1).").color(pal.muted).size(12.5),
            );
            ui.add_space(12.0);
            w::primary_button(ui, &pal, Icon::Check, "Close", Vec2::new(120.0, 32.0), true).clicked()
        });
        if resp.inner || resp.should_close() {
            self.show_about = false;
        }
    }

    fn draw_toasts(&mut self, ctx: &egui::Context) {
        let now = self.time;
        self.toasts.retain(|t| t.until > now);
        if self.toasts.is_empty() {
            return;
        }
        ctx.request_repaint_after(std::time::Duration::from_millis(200));
        let pal = self.pal.clone();
        let bottom = if self.project.is_some() && self.page != Page::Welcome { 48.0 } else { 18.0 };
        egui::Area::new(Id::unique("toasts"))
            .anchor(Align2::RIGHT_BOTTOM, Vec2::new(-18.0, -bottom - if self.log_open { 170.0 } else { 0.0 }))
            .order(egui::Order::Foreground)
            .interactable(false)
            .show(ctx, |ui| {
                for t in &self.toasts {
                    let (ic, col) = match t.kind {
                        ToastKind::Info => (Icon::Info, pal.accent),
                        ToastKind::Ok => (Icon::Check, pal.ok),
                        ToastKind::Warn => (Icon::Warn, pal.warn),
                        ToastKind::Err => (Icon::Warn, pal.err),
                    };
                    let fade = ((t.until - now) / 0.4).clamp(0.0, 1.0) as f32;
                    ui.set_opacity(fade);
                    w::card_frame(&pal).inner_margin(Margin::symmetric(12, 10)).show(ui, |ui| {
                        ui.set_max_width(420.0);
                        ui.horizontal(|ui| {
                            w::icon_badge(ui, &pal, ic, 28.0, col);
                            ui.add(egui::Label::new(RichText::new(&t.text).size(13.5)).wrap());
                        });
                    });
                    ui.add_space(6.0);
                }
            });
    }

    // ------------------------------------------------------------ welcome
    fn welcome(&mut self, ui: &mut Ui) {
        let pal = self.pal.clone();
        egui::ScrollArea::vertical().auto_shrink([false, false]).show(ui, |ui| {
            let wd = (ui.available_width() - 64.0).min(880.0);
            let pad = ((ui.available_width() - wd) / 2.0).max(0.0);
            ui.add_space((ui.available_height() * 0.10).clamp(24.0, 90.0));
            ui.horizontal(|ui| {
                ui.add_space(pad);
                ui.vertical(|ui| {
                    ui.set_width(wd);
                    ui.horizontal(|ui| {
                        crate::icons::icon(ui, Icon::Logo, 40.0, pal.accent);
                        ui.add_space(6.0);
                        ui.vertical(|ui| {
                            ui.spacing_mut().item_spacing.y = 2.0;
                            ui.horizontal(|ui| {
                                ui.label(RichText::new("MagCraft").font(bold(24.0)));
                                ui.label(RichText::new(format!("v{}", magcraft_core::VERSION)).color(pal.muted).size(12.5));
                            });
                            ui.label(RichText::new("2-D finite-element design and parametric sweeps for permanent-magnet motors").color(pal.muted));
                        });
                    });
                    ui.add_space(26.0);
                    let gap = 20.0;
                    let lw = (wd - gap) * 0.5;
                    ui.horizontal_top(|ui| {
                        ui.spacing_mut().item_spacing.x = gap;
                        ui.vertical(|ui| {
                            ui.set_width(lw);
                            list_heading(ui, &pal, "Start");
                            list_frame(&pal).show(ui, |ui| {
                                ui.set_width(lw - 2.0);
                                ui.spacing_mut().item_spacing.y = 0.0;
                                if list_row(ui, &pal, Icon::Plus, "New project", "Start empty, then add an IPM or SPM machine", true) {
                                    self.new_project();
                                }
                                if list_row(ui, &pal, Icon::Folder, "Open project...", "A .magcraft.json file or a results folder", true) {
                                    self.open_dialog();
                                }
                                if list_row(ui, &pal, Icon::Rotor, "Example: V-shape IPM", "8 poles, 48 slots, 400 V / 150 A traction drive", true) {
                                    self.open_example(0);
                                }
                                if list_row(ui, &pal, Icon::Machine, "Example: surface PM", "10 poles, 12 slots, tooth coils, 48 V servo drive", false) {
                                    self.open_example(1);
                                }
                            });
                        });
                        ui.vertical(|ui| {
                            ui.set_width(lw);
                            if !self.recent.is_empty() && self.shot.is_none() {
                                list_heading(ui, &pal, "Recent");
                                list_frame(&pal).show(ui, |ui| {
                                    ui.set_width(lw - 2.0);
                                    ui.spacing_mut().item_spacing.y = 0.0;
                                    let n = self.recent.len();
                                    for (i, r) in self.recent.clone().into_iter().enumerate() {
                                        let name = r.file_name().map(|s| s.to_string_lossy().to_string()).unwrap_or_default();
                                        let dir = r.parent().map(|d| d.display().to_string()).unwrap_or_default();
                                        if list_row(ui, &pal, Icon::File, &name, &dir, i + 1 < n) {
                                            self.open_path(&r);
                                        }
                                    }
                                });
                            } else {
                                list_heading(ui, &pal, "Workflow");
                                list_frame(&pal).show(ui, |ui| {
                                    ui.set_width(lw - 2.0);
                                    ui.spacing_mut().item_spacing.y = 0.0;
                                    let steps = [
                                        ("Model", "Stator, rotor and winding from a few dimensions; the mesh updates as you type."),
                                        ("Sweep", "Id/Iq or current/angle grid, rotor positions and one optional design variable."),
                                        ("Results", "Flux and torque maps, ripple, waveforms, MTPA, torque-speed, efficiency, field plots."),
                                    ];
                                    for (k, (t, d)) in steps.iter().enumerate() {
                                        step_row(ui, &pal, k + 1, t, d, k + 1 < steps.len());
                                    }
                                });
                            }
                        });
                    });
                    ui.add_space(18.0);
                    ui.label(
                        RichText::new("Projects are plain JSON files. Every run is saved next to the project with CSV exports.")
                            .color(pal.muted)
                            .size(12.0),
                    );
                    ui.add_space(30.0);
                });
            });
        });
    }
}

fn list_heading(ui: &mut Ui, pal: &Palette, t: &str) {
    ui.label(RichText::new(t).font(bold(12.5)).color(pal.muted));
    ui.add_space(2.0);
}

fn list_frame(pal: &Palette) -> Frame {
    Frame::new().fill(pal.card).stroke(Stroke::new(1.0, pal.border)).corner_radius(CornerRadius::same(w::R))
}

/// One clickable row of a start-page list: icon, title, one line of detail, chevron.
fn list_row(ui: &mut Ui, pal: &Palette, ic: Icon, title: &str, detail: &str, divider: bool) -> bool {
    let (rect, resp) = ui.allocate_exact_size(Vec2::new(ui.available_width(), 52.0), Sense::click());
    let p = ui.painter();
    let hov = resp.hovered();
    if hov {
        p.rect_filled(rect.shrink(1.0), CornerRadius::same(w::R - 1), with_alpha(pal.accent, 0.06));
        ui.ctx().set_cursor_icon(egui::CursorIcon::PointingHand);
    }
    paint(p, ic, Pos2::new(rect.left() + 24.0, rect.center().y), 17.0, if hov { pal.accent } else { pal.muted });
    p.text(Pos2::new(rect.left() + 46.0, rect.center().y - 8.5), Align2::LEFT_CENTER, title, bold(13.0), pal.text);
    let g = p.layout_no_wrap(detail.to_string(), regular(12.0), pal.muted);
    let clip = egui::Rect::from_min_max(Pos2::new(rect.left() + 46.0, rect.top()), Pos2::new(rect.right() - 30.0, rect.bottom()));
    p.with_clip_rect(clip).galley(Pos2::new(rect.left() + 46.0, rect.center().y + 9.0 - g.size().y / 2.0), g, pal.muted);
    let cx = rect.right() - 18.0;
    let cy = rect.center().y;
    let cc = if hov { pal.accent } else { with_alpha(pal.muted, 0.6) };
    p.line_segment([Pos2::new(cx - 2.5, cy - 4.5), Pos2::new(cx + 2.0, cy)], Stroke::new(1.4, cc));
    p.line_segment([Pos2::new(cx + 2.0, cy), Pos2::new(cx - 2.5, cy + 4.5)], Stroke::new(1.4, cc));
    if divider {
        p.hline((rect.left() + 46.0)..=rect.right(), rect.bottom() - 0.5, Stroke::new(1.0, pal.border));
    }
    resp.clicked()
}

fn step_row(ui: &mut Ui, pal: &Palette, k: usize, title: &str, detail: &str, divider: bool) {
    let wd = ui.available_width();
    let g = ui.painter().layout(detail.to_string(), regular(12.0), pal.muted, wd - 62.0);
    let h = 32.0 + g.size().y;
    let (rect, _) = ui.allocate_exact_size(Vec2::new(wd, h), Sense::hover());
    let p = ui.painter();
    let c = Pos2::new(rect.left() + 24.0, rect.top() + 18.0);
    p.circle_stroke(c, 9.0, Stroke::new(1.0, crate::theme::mix(pal.border, pal.muted, 0.4)));
    p.text(c, Align2::CENTER_CENTER, k.to_string(), bold(11.0), pal.muted);
    p.text(Pos2::new(rect.left() + 46.0, c.y), Align2::LEFT_CENTER, title, bold(13.0), pal.text);
    p.galley(Pos2::new(rect.left() + 46.0, c.y + 10.0), g, pal.muted);
    if divider {
        p.hline((rect.left() + 46.0)..=rect.right(), rect.bottom() - 0.5, Stroke::new(1.0, pal.border));
    }
}

/// Menu entry with an icon and a shortcut hint.
fn menu_item(ui: &mut Ui, pal: &Palette, ic: Icon, label: &str, shortcut: &str) -> bool {
    let enabled = ui.is_enabled();
    let wd = ui.available_width().max(200.0);
    let (rect, resp) = ui.allocate_exact_size(Vec2::new(wd, 28.0), Sense::click());
    let p = ui.painter();
    let col = if enabled { pal.text } else { with_alpha(pal.muted, 0.6) };
    if resp.hovered() && enabled {
        p.rect_filled(rect, CornerRadius::same(6), with_alpha(pal.accent, 0.12));
    }
    paint(p, ic, Pos2::new(rect.left() + 14.0, rect.center().y), 14.0, if resp.hovered() && enabled { pal.accent } else { col });
    p.text(Pos2::new(rect.left() + 32.0, rect.center().y), Align2::LEFT_CENTER, label, regular(13.5), col);
    if !shortcut.is_empty() {
        p.text(Pos2::new(rect.right() - 8.0, rect.center().y), Align2::RIGHT_CENTER, shortcut, regular(12.0), pal.muted);
    }
    let clicked = resp.clicked() && enabled;
    if clicked {
        ui.close();
    }
    clicked
}

fn solve_field(res: &SweepResult, req: FieldRequest, eng: &Mutex<FieldEngine>) -> FieldResult {
    let mut out = FieldResult { req, draw: DrawMesh::default(), torque: 0.0, phi: 0.0, bmax: 0.0, margin_min: f64::NAN, error: String::new() };
    let mut run = || -> magcraft_core::Result<()> {
        let v = res.variants.get(req.variant).ok_or_else(|| magcraft_core::Error("no such design".into()))?;
        let pt = v.points.get(req.point).ok_or_else(|| magcraft_core::Error("no such point".into()))?;
        let mut g = eng.lock().unwrap();
        let variants = magcraft_core::sweep::design_variants(&res.project);
        let vp = variants.get(req.variant).map(|x| x.1.clone()).ok_or_else(|| magcraft_core::Error("no such design".into()))?;
        if g.model.is_none() {
            let m = vp.machine.as_ref().ok_or_else(|| magcraft_core::Error("the run has no machine".into()))?;
            let mesh = Arc::new(magcraft_core::build_mesh(m, &vp.mesh)?);
            let mut model = MachineModel::new(m, mesh, &vp.custom_materials)?;
            model.set_theta_offset(v.theta_offset);
            g.model = Some(model);
        }
        let FieldEngine { model, ws, .. } = &mut *g;
        let m = model.as_ref().unwrap();
        let k = m.position_index(req.phi);
        let pr = m.solve(ws, pt.id, pt.iq, k, true)?;
        out.torque = pr.torque;
        out.phi = m.position_deg(k);
        out.draw = crate::canvas::make_draw_mesh(m.mesh(), k, &vp.custom_materials);
        let b = m.flux_density(&ws.a, k);
        out.draw.elem_value = b.iter().map(|v| v[0].hypot(v[1])).collect();
        out.bmax = out.draw.elem_value.iter().fold(0.0f32, |a, b| a.max(*b)) as f64;
        out.draw.node_pot = ws.a.iter().map(|x| *x as f32).collect();
        out.draw.elem_demag = m.magnet_margin(&ws.a);
        out.draw.demag_max = (m.knee_field() / 1000.0) as f32;
        out.margin_min = out.draw.elem_demag.iter().filter(|x| x.is_finite()).fold(f64::INFINITY, |a, b| a.min(*b as f64));
        Ok(())
    };
    if let Err(e) = run() {
        out.error = e.0;
    }
    out
}

pub fn file_name_of(p: &Path) -> String {
    p.file_name().map(|s| s.to_string_lossy().to_string()).unwrap_or_default()
}

#[allow(dead_code)]
fn unused(_: &str) -> String {
    file_safe("")
}
