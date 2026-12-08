//! Look and feel: three style presets (Clean, Ocean, Graphite) and the embedded Inter font.
use eframe::egui::{
    self, epaint::Shadow, Color32, CornerRadius, FontData, FontDefinitions, FontFamily, FontId, Margin, Stroke, TextStyle,
    Vec2, Visuals,
};
use std::sync::Arc;

use magcraft_core::util::{user_config_dir, write_text};

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Theme {
    Clean,
    Ocean,
    Graphite,
}

impl Theme {
    pub const ALL: [Theme; 3] = [Theme::Clean, Theme::Ocean, Theme::Graphite];
    pub fn name(self) -> &'static str {
        match self {
            Theme::Clean => "Clean",
            Theme::Ocean => "Ocean",
            Theme::Graphite => "Graphite",
        }
    }
    pub fn key(self) -> &'static str {
        match self {
            Theme::Clean => "clean",
            Theme::Ocean => "ocean",
            Theme::Graphite => "graphite",
        }
    }
    pub fn from_key(s: &str) -> Option<Self> {
        match s.trim() {
            "clean" | "light" => Some(Theme::Clean),
            "ocean" => Some(Theme::Ocean),
            "graphite" | "dark" => Some(Theme::Graphite),
            _ => None,
        }
    }
    pub fn load() -> Self {
        std::fs::read_to_string(user_config_dir().join("theme.txt"))
            .ok()
            .and_then(|s| Theme::from_key(&s))
            .unwrap_or(Theme::Clean)
    }
    pub fn remember(self) {
        let _ = write_text(&user_config_dir().join("theme.txt"), &format!("{}\n", self.key()));
    }
}

/// Colours that depend on the preset.
#[derive(Debug, Clone)]
#[allow(dead_code)]
pub struct Palette {
    pub light: bool,
    pub dark_side: bool,
    pub accent: Color32,
    pub accent_dark: Color32,
    pub ok: Color32,
    pub warn: Color32,
    pub err: Color32,
    pub muted: Color32,
    pub text: Color32,
    pub surface: Color32,
    pub panel: Color32,
    pub side_bg: Color32,
    pub side_text: Color32,
    pub side_muted: Color32,
    pub side_hover: Color32,
    pub side_sel: Color32,
    pub side_sel_text: Color32,
    pub side_frame: Color32,
    pub top_bg: Color32,
    pub top_text: Color32,
    pub bottom_bg: Color32,
    pub border: Color32,
    pub shadow: Color32,
    pub card: Color32,
    pub card_hover: Color32,
    pub input: Color32,
    pub seg_bg: Color32,
    pub seg_sel: Color32,
    pub canvas_bg: Color32,
    pub canvas_air: Color32,
    pub outline: Color32,
    pub outline_field: Color32,
    pub mesh_edge: Color32,
    pub overlay_text: Color32,
    pub overlay_muted: Color32,
    pub run: Color32,
    pub run_hover: Color32,
    pub ref_line: Color32,
    pub iso_line: Color32,
    pub phase_line: [Color32; 3],
    pub orange: Color32,
    pub blue: Color32,
    pub red: Color32,
    pub violet: Color32,
}

const fn c(r: u8, g: u8, b: u8) -> Color32 {
    Color32::from_rgb(r, g, b)
}
fn ca(r: u8, g: u8, b: u8, a: f32) -> Color32 {
    Color32::from_rgba_unmultiplied(r, g, b, (a * 255.0).round() as u8)
}
pub fn with_alpha(col: Color32, a: f32) -> Color32 {
    let [r, g, b, _] = col.to_srgba_unmultiplied();
    ca(r, g, b, a)
}
pub fn mix(a: Color32, b: Color32, t: f32) -> Color32 {
    let [ar, ag, ab, aa] = a.to_srgba_unmultiplied();
    let [br, bg, bb, ba] = b.to_srgba_unmultiplied();
    let f = |x: u8, y: u8| (x as f32 + (y as f32 - x as f32) * t).round() as u8;
    Color32::from_rgba_unmultiplied(f(ar, br), f(ag, bg), f(ab, bb), f(aa, ba))
}

/// Phase and magnet colours of the cross-section (the same in every preset).
pub const PHASE: [Color32; 3] = [c(240, 146, 62), c(232, 196, 60), c(150, 116, 224)];
pub const NORTH: Color32 = c(214, 64, 64);
pub const SOUTH: Color32 = c(62, 112, 214);

fn light_base(acc: Color32, dk: Color32) -> Palette {
    Palette {
        light: true,
        dark_side: false,
        accent: acc,
        accent_dark: dk,
        ok: c(26, 135, 84),
        warn: c(183, 110, 0),
        err: c(200, 48, 48),
        muted: c(100, 107, 118),
        text: c(28, 32, 38),
        surface: c(238, 240, 243),
        panel: c(248, 249, 250),
        side_bg: c(248, 249, 250),
        side_text: c(40, 45, 54),
        side_muted: c(118, 125, 136),
        side_hover: ca(20, 30, 45, 0.05),
        side_sel: with_alpha(acc, 0.12),
        side_sel_text: dk,
        side_frame: c(236, 238, 241),
        top_bg: c(248, 249, 250),
        top_text: c(40, 45, 54),
        bottom_bg: c(248, 249, 250),
        border: c(218, 222, 228),
        shadow: ca(16, 24, 40, 0.0),
        card: c(255, 255, 255),
        card_hover: c(249, 250, 252),
        input: c(255, 255, 255),
        seg_bg: c(255, 255, 255),
        seg_sel: with_alpha(acc, 0.11),
        canvas_bg: c(255, 255, 255),
        canvas_air: c(234, 237, 241),
        outline: ca(52, 60, 72, 0.82),
        outline_field: ca(255, 255, 255, 0.47),
        mesh_edge: ca(40, 48, 60, 0.31),
        overlay_text: c(40, 46, 56),
        overlay_muted: c(118, 125, 136),
        run: acc,
        run_hover: dk,
        ref_line: ca(60, 66, 76, 0.75),
        iso_line: ca(255, 255, 255, 0.6),
        phase_line: [c(222, 110, 24), c(186, 146, 0), c(118, 82, 206)],
        orange: c(226, 116, 32),
        blue: c(37, 99, 235),
        red: c(206, 52, 84),
        violet: c(124, 88, 214),
    }
}

pub fn palette(t: Theme) -> Palette {
    match t {
        // neutral light workspace, blue accent
        Theme::Clean => light_base(c(37, 99, 235), c(29, 78, 216)),
        // light workspace with a dark slate navigation and title bar
        Theme::Ocean => {
            let acc = c(2, 132, 199);
            let mut p = light_base(acc, c(3, 105, 161));
            p.dark_side = true;
            p.side_bg = c(33, 39, 49);
            p.side_text = c(212, 218, 228);
            p.side_muted = c(132, 143, 160);
            p.side_hover = ca(255, 255, 255, 0.06);
            p.side_sel = ca(56, 189, 248, 0.18);
            p.side_sel_text = c(255, 255, 255);
            p.side_frame = c(44, 51, 63);
            p.top_bg = c(26, 31, 39);
            p.top_text = c(222, 228, 238);
            p
        }
        // dark grey, like the dark themes of desktop IDEs (not black)
        Theme::Graphite => {
            let acc = c(84, 138, 247);
            Palette {
                light: false,
                dark_side: true,
                accent: acc,
                accent_dark: c(60, 116, 230),
                ok: c(95, 200, 130),
                warn: c(230, 180, 70),
                err: c(240, 110, 110),
                muted: c(145, 150, 160),
                text: c(222, 225, 230),
                surface: c(30, 31, 34),
                panel: c(43, 45, 48),
                side_bg: c(43, 45, 48),
                side_text: c(214, 217, 222),
                side_muted: c(135, 140, 150),
                side_hover: ca(255, 255, 255, 0.05),
                side_sel: with_alpha(acc, 0.22),
                side_sel_text: c(240, 242, 245),
                side_frame: c(52, 54, 58),
                top_bg: c(43, 45, 48),
                top_text: c(222, 225, 230),
                bottom_bg: c(43, 45, 48),
                border: c(62, 64, 69),
                shadow: ca(0, 0, 0, 0.0),
                card: c(39, 40, 43),
                card_hover: c(46, 48, 52),
                input: c(33, 34, 37),
                seg_bg: c(33, 34, 37),
                seg_sel: with_alpha(acc, 0.22),
                canvas_bg: c(39, 40, 43),
                canvas_air: c(58, 61, 66),
                outline: ca(14, 15, 18, 0.9),
                outline_field: ca(255, 255, 255, 0.47),
                mesh_edge: ca(14, 16, 20, 0.47),
                overlay_text: c(222, 225, 230),
                overlay_muted: c(145, 150, 160),
                run: c(60, 116, 230),
                run_hover: c(84, 138, 247),
                ref_line: ca(255, 255, 255, 0.6),
                iso_line: ca(255, 255, 255, 0.55),
                phase_line: [c(240, 146, 62), c(226, 204, 90), c(168, 140, 240)],
                orange: c(240, 146, 62),
                blue: c(100, 160, 250),
                red: c(240, 110, 130),
                violet: c(168, 140, 240),
            }
        }
    }
}

pub const BOLD: &str = "bold";

pub fn bold(size: f32) -> FontId {
    FontId::new(size, FontFamily::Name(BOLD.into()))
}
pub fn regular(size: f32) -> FontId {
    FontId::new(size, FontFamily::Proportional)
}

pub fn install_fonts(ctx: &egui::Context) {
    let mut fonts = FontDefinitions::default();
    fonts.font_data.insert(
        "Inter".into(),
        Arc::new(FontData::from_static(include_bytes!("../../../assets/fonts/Inter-Regular.ttf"))),
    );
    fonts.font_data.insert(
        "InterSemiBold".into(),
        Arc::new(FontData::from_static(include_bytes!("../../../assets/fonts/Inter-SemiBold.ttf"))),
    );
    let fallback = fonts.families.get(&FontFamily::Proportional).cloned().unwrap_or_default();
    let prop = fonts.families.entry(FontFamily::Proportional).or_default();
    prop.insert(0, "Inter".into());
    let mut b = vec!["InterSemiBold".to_string()];
    b.extend(fallback);
    fonts.families.insert(FontFamily::Name(BOLD.into()), b);
    ctx.set_fonts(fonts);
}

pub fn apply(ctx: &egui::Context, t: Theme) -> Palette {
    let p = palette(t);
    let mut v = if p.light { Visuals::light() } else { Visuals::dark() };
    v.override_text_color = Some(p.text);
    v.panel_fill = p.surface;
    v.window_fill = p.card;
    v.window_stroke = Stroke::new(1.0, p.border);
    v.window_corner_radius = CornerRadius::same(6);
    v.menu_corner_radius = CornerRadius::same(5);
    v.window_shadow = Shadow { offset: [0, 4], blur: 16, spread: 0, color: with_alpha(Color32::BLACK, if p.light { 0.12 } else { 0.45 }) };
    v.popup_shadow = Shadow { offset: [0, 2], blur: 8, spread: 0, color: with_alpha(Color32::BLACK, if p.light { 0.10 } else { 0.4 }) };
    v.extreme_bg_color = p.card;
    v.text_edit_bg_color = Some(p.input);
    v.faint_bg_color = if p.light { ca(0, 20, 60, 0.025) } else { ca(255, 255, 255, 0.025) };
    v.hyperlink_color = p.accent;
    v.selection.bg_fill = with_alpha(p.accent, if p.light { 0.20 } else { 0.32 });
    v.selection.stroke = Stroke::new(1.0, p.accent);
    v.warn_fg_color = p.warn;
    v.error_fg_color = p.err;
    v.table.selected_row_fill = Some(with_alpha(p.accent, if p.light { 0.13 } else { 0.24 }));
    v.table.hovered_row_fill = Some(with_alpha(p.accent, 0.06));
    v.table.header_fill = p.card;
    let r = CornerRadius::same(4);
    let strong_border = mix(p.border, p.muted, 0.25);
    let w = &mut v.widgets;
    w.noninteractive.bg_stroke = Stroke::new(1.0, p.border);
    w.noninteractive.corner_radius = r;
    w.noninteractive.fg_stroke = Stroke::new(1.0, p.text);
    w.inactive.bg_fill = p.input;
    w.inactive.weak_bg_fill = p.input;
    w.inactive.bg_stroke = Stroke::new(1.0, strong_border);
    w.inactive.corner_radius = r;
    w.inactive.fg_stroke = Stroke::new(1.0, p.text);
    w.hovered.bg_fill = mix(p.input, p.accent, 0.06);
    w.hovered.weak_bg_fill = mix(p.input, p.accent, 0.06);
    w.hovered.bg_stroke = Stroke::new(1.0, with_alpha(p.accent, 0.7));
    w.hovered.corner_radius = r;
    w.hovered.fg_stroke = Stroke::new(1.5, p.text);
    w.hovered.expansion = 0.0;
    w.active.bg_fill = mix(p.input, p.accent, 0.14);
    w.active.weak_bg_fill = mix(p.input, p.accent, 0.14);
    w.active.bg_stroke = Stroke::new(1.0, p.accent);
    w.active.corner_radius = r;
    w.active.fg_stroke = Stroke::new(2.0, p.text);
    w.active.expansion = 0.0;
    w.open.bg_fill = mix(p.input, p.accent, 0.08);
    w.open.weak_bg_fill = mix(p.input, p.accent, 0.08);
    w.open.bg_stroke = Stroke::new(1.0, p.accent);
    w.open.corner_radius = r;
    ctx.set_theme(if p.light { egui::ThemePreference::Light } else { egui::ThemePreference::Dark });
    ctx.all_styles_mut(|s| {
        s.visuals = v.clone();
        s.spacing.item_spacing = Vec2::new(8.0, 6.0);
        s.spacing.button_padding = Vec2::new(8.0, 3.0);
        s.spacing.interact_size = Vec2::new(40.0, 24.0);
        s.spacing.window_margin = Margin::same(12);
        s.spacing.menu_margin = Margin::same(5);
        s.spacing.indent = 14.0;
        s.spacing.combo_width = 120.0;
        s.spacing.scroll.bar_width = 7.0;
        s.text_styles.insert(TextStyle::Body, regular(13.0));
        s.text_styles.insert(TextStyle::Button, regular(13.0));
        s.text_styles.insert(TextStyle::Small, regular(11.0));
        s.text_styles.insert(TextStyle::Heading, bold(16.0));
        s.text_styles.insert(TextStyle::Monospace, FontId::monospace(12.0));
    });
    p
}

/// Viridis-like map, t in 0..1
pub fn viridis(t: f32) -> Color32 {
    const S: [[u8; 3]; 9] = [
        [68, 1, 84],
        [71, 44, 122],
        [59, 81, 139],
        [44, 113, 142],
        [33, 144, 141],
        [39, 173, 129],
        [92, 200, 99],
        [170, 220, 50],
        [253, 231, 37],
    ];
    ramp(&S, t)
}

/// Plasma-like map, t in 0..1
pub fn plasma(t: f32) -> Color32 {
    const S: [[u8; 3]; 9] = [
        [13, 8, 135],
        [75, 3, 161],
        [125, 3, 168],
        [168, 34, 150],
        [203, 70, 121],
        [229, 107, 93],
        [248, 148, 65],
        [253, 195, 40],
        [240, 249, 33],
    ];
    ramp(&S, t)
}

/// |B| map: dark blue -> teal -> yellow -> orange -> dark red
pub fn field_color(t: f32) -> Color32 {
    const S: [[u8; 3]; 7] =
        [[18, 23, 77], [26, 89, 158], [33, 168, 168], [140, 212, 89], [250, 219, 64], [245, 128, 38], [184, 26, 26]];
    ramp(&S, t)
}

fn ramp(s: &[[u8; 3]], t: f32) -> Color32 {
    let n = s.len();
    let t = if t.is_finite() { t.clamp(0.0, 1.0) } else { 0.0 } * (n - 1) as f32;
    let i = (t as usize).min(n - 2);
    let f = t - i as f32;
    let ch = |k: usize| (s[i][k] as f32 + (s[i + 1][k] as f32 - s[i][k] as f32) * f).round() as u8;
    Color32::from_rgb(ch(0), ch(1), ch(2))
}
