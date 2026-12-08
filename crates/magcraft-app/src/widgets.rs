//! Widget set in the style of desktop engineering tools: tree navigation, flat bordered panels,
//! inspector sections, underline tabs, segmented groups, checkboxes and compact buttons.
use std::cell::Cell;

use eframe::egui::{
    self, Align2, Color32, CornerRadius, Frame, Margin, Pos2, Rect, Response, RichText, Sense, Stroke, StrokeKind, Ui,
    Vec2, WidgetText,
};

use crate::icons::{paint, Icon};
use crate::theme::{bold, mix, regular, with_alpha, Palette};

/// Corner radius used by every panel and control.
pub const R: u8 = 4;
fn rad() -> CornerRadius {
    CornerRadius::same(R)
}

thread_local! {
    static INSPECTOR: Cell<bool> = const { Cell::new(false) };
}

/// While `on`, [`card`] draws flat inspector sections (no box, a rule underneath) instead of boxed panels.
pub fn inspector<T>(on: bool, f: impl FnOnce() -> T) -> T {
    let old = INSPECTOR.with(|c| c.replace(on));
    let r = f();
    INSPECTOR.with(|c| c.set(old));
    r
}
fn in_inspector() -> bool {
    INSPECTOR.with(|c| c.get())
}

// ------------------------------------------------------------------ navigation tree

pub fn nav_section(ui: &mut Ui, pal: &Palette, label: &str) {
    ui.add_space(10.0);
    let (rect, _) = ui.allocate_exact_size(Vec2::new(ui.available_width(), 18.0), Sense::hover());
    let text: String = label.chars().flat_map(|c| [c, '\u{200a}']).collect();
    ui.painter().text(Pos2::new(rect.left() + 8.0, rect.center().y), Align2::LEFT_CENTER, text.trim_end(), bold(10.5), pal.side_muted);
    ui.add_space(1.0);
}

pub struct NavItem<'a> {
    pub icon: Icon,
    pub label: &'a str,
    pub selected: bool,
    pub enabled: bool,
    pub badge: Option<String>,
    pub depth: u8,
}

pub fn nav_item(ui: &mut Ui, pal: &Palette, it: NavItem) -> Response {
    let h = 27.0;
    let (rect, resp) =
        ui.allocate_exact_size(Vec2::new(ui.available_width(), h), if it.enabled { Sense::click() } else { Sense::hover() });
    let p = ui.painter();
    let hov = resp.hovered() && it.enabled;
    let row = rect.shrink2(Vec2::new(0.0, 1.0));
    if it.selected {
        p.rect_filled(row, rad(), pal.side_sel);
    } else if hov {
        p.rect_filled(row, rad(), pal.side_hover);
    }
    let mut col = if it.selected { pal.side_sel_text } else { pal.side_text };
    if !it.enabled {
        col = with_alpha(pal.side_muted, 0.55);
    }
    let x0 = row.left() + 8.0 + it.depth as f32 * 15.0;
    if it.depth > 0 {
        p.line_segment(
            [Pos2::new(x0 - 7.5, rect.top()), Pos2::new(x0 - 7.5, rect.bottom())],
            Stroke::new(1.0, with_alpha(pal.side_muted, 0.28)),
        );
    }
    let icol = if !it.enabled {
        col
    } else if it.selected {
        if pal.dark_side { mix(pal.accent, Color32::WHITE, 0.3) } else { pal.accent }
    } else {
        pal.side_muted
    };
    paint(p, it.icon, Pos2::new(x0 + 7.0, rect.center().y), 14.0, icol);
    p.text(Pos2::new(x0 + 21.0, rect.center().y), Align2::LEFT_CENTER, it.label, regular(13.0), col);
    if let Some(b) = it.badge {
        let g = p.layout_no_wrap(b, bold(10.5), pal.side_text);
        let w = g.size().x + 10.0;
        let br = Rect::from_center_size(Pos2::new(row.right() - 6.0 - w / 2.0, rect.center().y), Vec2::new(w, 16.0));
        p.rect_filled(br, CornerRadius::same(3), with_alpha(pal.side_muted, 0.18));
        p.galley(br.center() - g.size() / 2.0, g, pal.side_text);
    }
    resp
}

// ------------------------------------------------------------------ panels

/// Flat bordered panel (or an inspector section when inside [`inspector`]).
pub fn card_frame(pal: &Palette) -> Frame {
    if in_inspector() {
        Frame::new().inner_margin(Margin { left: 14, right: 14, top: 10, bottom: 12 })
    } else {
        Frame::new().fill(pal.card).stroke(Stroke::new(1.0, pal.border)).corner_radius(rad()).inner_margin(Margin::same(12))
    }
}

pub fn card<T>(ui: &mut Ui, pal: &Palette, add: impl FnOnce(&mut Ui) -> T) -> T {
    let insp = in_inspector();
    let r = card_frame(pal).show(ui, |ui| {
        ui.set_width(ui.available_width());
        add(ui)
    });
    if insp {
        let y = r.response.rect.bottom() + ui.spacing().item_spacing.y * 0.5;
        ui.painter().hline(ui.max_rect().x_range(), y.round() + 0.5, Stroke::new(1.0, pal.border));
    }
    r.inner
}

/// Plain monochrome icon (kept under the old name; no tinted square any more).
pub fn icon_badge(ui: &mut Ui, _pal: &Palette, ic: Icon, size: f32, tint: Color32) {
    let s = (size * 0.55).round();
    let (rect, _) = ui.allocate_exact_size(Vec2::splat(s + 2.0), Sense::hover());
    paint(ui.painter(), ic, rect.center(), s, tint);
}

/// Panel title row: small icon + semibold title, then a hairline across the panel.
pub fn card_header(ui: &mut Ui, pal: &Palette, ic: Icon, title: &str) {
    card_header_with(ui, pal, ic, title, |_| ());
}

pub fn card_header_with<T>(ui: &mut Ui, pal: &Palette, ic: Icon, title: &str, right: impl FnOnce(&mut Ui) -> T) -> T {
    let insp = in_inspector();
    let r = ui
        .horizontal(|ui| {
            ui.set_min_height(22.0);
            ui.spacing_mut().item_spacing.x = 7.0;
            crate::icons::icon(ui, ic, 14.0, pal.muted);
            ui.label(RichText::new(title).font(bold(13.0)).color(pal.text));
            ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), right).inner
        })
        .inner;
    if insp {
        ui.add_space(2.0);
    } else {
        let y = ui.cursor().top() + 2.0;
        let xr = ui.max_rect().x_range();
        ui.painter().hline((xr.min - 12.0)..=(xr.max + 12.0), y.round() + 0.5, Stroke::new(1.0, pal.border));
        ui.add_space(10.0);
    }
    r
}

pub fn page_header(ui: &mut Ui, pal: &Palette, ic: Icon, title: &str, subtitle: &str) {
    ui.horizontal(|ui| {
        ui.set_min_height(26.0);
        ui.spacing_mut().item_spacing.x = 8.0;
        crate::icons::icon(ui, ic, 16.0, pal.accent);
        ui.label(RichText::new(title).font(bold(16.0)));
        if !subtitle.is_empty() {
            ui.add(egui::Label::new(RichText::new(subtitle).color(pal.muted).size(12.5)).truncate());
        }
    });
    ui.add_space(8.0);
}

// ------------------------------------------------------------------ tabs and segmented groups

/// Document-style tabs with an accent underline and a rule across the full width.
pub fn tabs(ui: &mut Ui, pal: &Palette, items: &[(Option<Icon>, &str)], current: &mut usize) -> bool {
    let h = 32.0;
    let (row, _) = ui.allocate_exact_size(Vec2::new(ui.available_width(), h), Sense::hover());
    let p = ui.painter().clone();
    p.hline(row.x_range(), row.bottom() - 0.5, Stroke::new(1.0, pal.border));
    let mut x = row.left();
    let mut changed = false;
    for (i, (ic, t)) in items.iter().enumerate() {
        let sel = *current == i;
        let g = p.layout_no_wrap(t.to_string(), if sel { bold(13.0) } else { regular(13.0) }, pal.text);
        let w = g.size().x + 24.0 + if ic.is_some() { 20.0 } else { 0.0 };
        let r = Rect::from_min_size(Pos2::new(x, row.top()), Vec2::new(w, h));
        let resp = ui.interact(r, ui.scope_id().with(("tab", i)), Sense::click());
        let col = if sel { pal.text } else if resp.hovered() { mix(pal.muted, pal.text, 0.6) } else { pal.muted };
        if resp.hovered() && !sel {
            p.rect_filled(r.shrink2(Vec2::new(2.0, 4.0)), rad(), with_alpha(pal.text, 0.04));
        }
        let mut cx = r.left() + 12.0;
        if let Some(ic) = ic {
            paint(&p, *ic, Pos2::new(cx + 7.0, r.center().y), 14.0, if sel { pal.accent } else { col });
            cx += 20.0;
        }
        p.galley(Pos2::new(cx, r.center().y - g.size().y / 2.0), g, col);
        if sel {
            p.rect_filled(Rect::from_min_max(Pos2::new(r.left() + 6.0, r.bottom() - 2.0), Pos2::new(r.right() - 6.0, r.bottom())), CornerRadius::ZERO, pal.accent);
        }
        if resp.clicked() && !sel {
            *current = i;
            changed = true;
        }
        x += w;
    }
    changed
}

/// Segmented button group. Returns true when the selection changed.
pub fn segmented(ui: &mut Ui, pal: &Palette, items: &[(Option<Icon>, &str)], current: &mut usize) -> bool {
    segmented_sized(ui, pal, items, current, 28.0, false)
}

fn seg_widths(ui: &Ui, items: &[(Option<Icon>, &str)]) -> Vec<f32> {
    items
        .iter()
        .map(|(ic, t)| ui.painter().layout_no_wrap(t.to_string(), bold(12.5), Color32::WHITE).size().x + 22.0 + if ic.is_some() { 18.0 } else { 0.0 })
        .collect()
}

pub fn segmented_sized(
    ui: &mut Ui,
    pal: &Palette,
    items: &[(Option<Icon>, &str)],
    current: &mut usize,
    h: f32,
    fill_width: bool,
) -> bool {
    let h = h.min(28.0);
    let widths = seg_widths(ui, items);
    let mut total: f32 = widths.iter().sum::<f32>() + 2.0;
    let scale = if fill_width && total < ui.available_width() { ui.available_width() / total } else { 1.0 };
    total *= scale;
    let (rect, _) = ui.allocate_exact_size(Vec2::new(total, h), Sense::hover());
    let p = ui.painter().clone();
    p.rect_filled(rect, rad(), pal.seg_bg);
    let mut x = rect.left() + 1.0;
    let mut changed = false;
    for (i, ((ic, t), w)) in items.iter().zip(&widths).enumerate() {
        let w = w * scale;
        let r = Rect::from_min_size(Pos2::new(x, rect.top() + 1.0), Vec2::new(w, h - 2.0));
        let resp = ui.interact(r, ui.scope_id().with(("seg", t, i)), Sense::click());
        let sel = *current == i;
        if sel {
            p.rect_filled(r, CornerRadius::same(R - 1), pal.seg_sel);
        } else if resp.hovered() {
            p.rect_filled(r, CornerRadius::same(R - 1), with_alpha(pal.text, 0.05));
        }
        if i > 0 && !sel && *current != i - 1 {
            p.vline(r.left(), (r.top() + 6.0)..=(r.bottom() - 6.0), Stroke::new(1.0, pal.border));
        }
        let col = if sel { pal.accent } else { mix(pal.muted, pal.text, 0.35) };
        let g = p.layout_no_wrap(t.to_string(), if sel { bold(12.5) } else { regular(12.5) }, col);
        let content = g.size().x + if ic.is_some() { 18.0 } else { 0.0 };
        let mut cx = r.center().x - content / 2.0;
        if let Some(ic) = ic {
            paint(&p, *ic, Pos2::new(cx + 6.0, r.center().y), 13.0, col);
            cx += 18.0;
        }
        p.galley(Pos2::new(cx, r.center().y - g.size().y / 2.0), g, col);
        if resp.clicked() && !sel {
            *current = i;
            changed = true;
        }
        x += w;
    }
    p.rect_stroke(rect, rad(), Stroke::new(1.0, pal.border), StrokeKind::Inside);
    changed
}

// ------------------------------------------------------------------ controls

/// Checkbox with a label. Returns the response of the whole row.
pub fn toggle(ui: &mut Ui, pal: &Palette, on: &mut bool, label: &str) -> Response {
    let g = ui.painter().layout_no_wrap(label.to_string(), regular(13.0), pal.text);
    let size = Vec2::new(15.0 + 8.0 + g.size().x, 20.0);
    let (rect, mut resp) = ui.allocate_exact_size(size, Sense::click());
    if resp.clicked() {
        *on = !*on;
        resp.mark_changed();
    }
    let b = Rect::from_min_size(Pos2::new(rect.left(), rect.center().y - 7.5), Vec2::splat(15.0));
    let p = ui.painter();
    if *on {
        p.rect_filled(b, CornerRadius::same(3), pal.accent);
        let pts = vec![
            Pos2::new(b.left() + 3.5, b.center().y + 0.2),
            Pos2::new(b.left() + 6.3, b.bottom() - 4.0),
            Pos2::new(b.right() - 3.3, b.top() + 4.0),
        ];
        p.add(egui::Shape::line(pts, Stroke::new(1.8, Color32::WHITE)));
    } else {
        p.rect_filled(b, CornerRadius::same(3), pal.input);
        let s = if resp.hovered() { pal.accent } else { mix(pal.border, pal.muted, 0.45) };
        p.rect_stroke(b, CornerRadius::same(3), Stroke::new(1.0, s), StrokeKind::Inside);
    }
    p.galley(Pos2::new(b.right() + 8.0, rect.center().y - g.size().y / 2.0), g, pal.text);
    resp
}

/// Filled accent button with an icon.
pub fn primary_button(ui: &mut Ui, pal: &Palette, ic: Icon, label: &str, size: Vec2, enabled: bool) -> Response {
    colored_button(ui, ic, label, size, enabled, pal.run, pal.run_hover, Color32::WHITE)
}

pub fn danger_button(ui: &mut Ui, pal: &Palette, ic: Icon, label: &str, size: Vec2) -> Response {
    colored_button(ui, ic, label, size, true, pal.err, mix(pal.err, Color32::BLACK, 0.15), Color32::WHITE)
}

#[allow(clippy::too_many_arguments)]
pub fn colored_button(
    ui: &mut Ui,
    ic: Icon,
    label: &str,
    size: Vec2,
    enabled: bool,
    fill: Color32,
    hover: Color32,
    fg: Color32,
) -> Response {
    let size = Vec2::new(size.x, size.y.min(32.0));
    let (rect, resp) = ui.allocate_exact_size(size, if enabled { Sense::click() } else { Sense::hover() });
    let p = ui.painter();
    let hov = resp.hovered() && enabled;
    let f = if !enabled { with_alpha(fill, 0.4) } else if hov { hover } else { fill };
    p.rect_filled(rect, rad(), f);
    let g = p.layout_no_wrap(label.to_string(), bold(13.0), fg);
    let content = g.size().x + 21.0;
    let x = rect.center().x - content / 2.0;
    paint(p, ic, Pos2::new(x + 6.5, rect.center().y), 12.0, fg);
    p.galley(Pos2::new(x + 21.0, rect.center().y - g.size().y / 2.0), g, fg);
    resp
}

/// Secondary button: bordered, with an icon.
pub fn icon_button(ui: &mut Ui, pal: &Palette, ic: Icon, label: &str) -> Response {
    let g = ui.painter().layout_no_wrap(label.to_string(), regular(12.5), pal.text);
    let w = g.size().x + if label.is_empty() { 12.0 } else { 34.0 };
    let (rect, resp) = ui.allocate_exact_size(Vec2::new(w.max(26.0), 26.0), Sense::click());
    let p = ui.painter();
    let fill = if resp.is_pointer_button_down_on() {
        mix(pal.input, pal.accent, 0.14)
    } else if resp.hovered() {
        mix(pal.input, pal.accent, 0.06)
    } else {
        pal.input
    };
    p.rect_filled(rect, rad(), fill);
    p.rect_stroke(
        rect,
        rad(),
        Stroke::new(1.0, if resp.hovered() { with_alpha(pal.accent, 0.6) } else { pal.border }),
        StrokeKind::Inside,
    );
    let col = if resp.hovered() { pal.accent } else { pal.muted };
    if label.is_empty() {
        paint(p, ic, rect.center(), 14.0, col);
    } else {
        paint(p, ic, Pos2::new(rect.left() + 14.0, rect.center().y), 13.0, col);
        p.galley(Pos2::new(rect.left() + 27.0, rect.center().y - g.size().y / 2.0), g, pal.text);
    }
    resp
}

/// Small coloured dot; pulses when asked.
pub fn status_dot(ui: &mut Ui, col: Color32, pulse: bool) {
    let (rect, _) = ui.allocate_exact_size(Vec2::splat(12.0), Sense::hover());
    let p = ui.painter();
    if pulse {
        let t = ui.input(|i| i.time) as f32;
        let a = 0.5 + 0.5 * (t * 4.0).sin();
        p.circle_filled(rect.center(), 3.5 + 2.0 * a, with_alpha(col, 0.25 * (1.0 - a) + 0.1));
        ui.ctx().request_repaint();
    }
    p.circle_filled(rect.center(), 3.5, col);
}

/// Key figure cell: caption (with a series colour mark) above a large value.
pub fn stat_tile(ui: &mut Ui, pal: &Palette, _ic: Icon, tint: Color32, value: &str, caption: &str, width: f32) {
    card_frame(pal).inner_margin(Margin::symmetric(12, 9)).show(ui, |ui| {
        ui.set_width(width - 26.0);
        ui.vertical(|ui| {
            ui.spacing_mut().item_spacing.y = 3.0;
            ui.horizontal(|ui| {
                ui.spacing_mut().item_spacing.x = 6.0;
                let (r, _) = ui.allocate_exact_size(Vec2::new(3.0, 11.0), Sense::hover());
                ui.painter().rect_filled(r, CornerRadius::same(1), tint);
                ui.add(egui::Label::new(RichText::new(caption).color(pal.muted).size(11.5)).truncate());
            });
            ui.add(egui::Label::new(RichText::new(value).font(bold(17.0))).truncate());
        });
    });
}

/// "label ......... value" row in a two-column grid.
pub fn kv(ui: &mut Ui, pal: &Palette, k: &str, v: impl Into<WidgetText>) {
    ui.label(RichText::new(k).color(pal.muted));
    ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
        ui.label(v);
    });
    ui.end_row();
}

/// Label with an optional (i) tooltip, for the left column of a property grid.
pub fn prop_label(ui: &mut Ui, pal: &Palette, label: &str, tip: &str) {
    ui.horizontal(|ui| {
        ui.label(RichText::new(label).color(mix(pal.muted, pal.text, 0.45)));
        if !tip.is_empty() {
            let r = crate::icons::icon(ui, Icon::Info, 11.0, with_alpha(pal.muted, 0.7));
            r.on_hover_text(tip);
        }
    });
}

/// Unit text for display: degC -> degree C, deg -> degree sign.
pub fn pretty_unit(u: &str) -> String {
    u.replace("degC", "\u{00b0}C").replace("deg", "\u{00b0}")
}

/// Small status tag.
pub fn tag(ui: &mut Ui, text: &str, col: Color32) -> Response {
    let g = ui.painter().layout_no_wrap(text.to_string(), bold(10.5), col);
    let (rect, resp) = ui.allocate_exact_size(Vec2::new(g.size().x + 12.0, 17.0), Sense::hover());
    ui.painter().rect_filled(rect, CornerRadius::same(3), with_alpha(col, 0.12));
    ui.painter().rect_stroke(rect, CornerRadius::same(3), Stroke::new(1.0, with_alpha(col, 0.35)), StrokeKind::Inside);
    ui.painter().galley(rect.center() - g.size() / 2.0, g, col);
    resp
}

/// Centred empty state: muted icon, title and text.
pub fn empty_state(ui: &mut Ui, pal: &Palette, ic: Icon, title: &str, text: &str) {
    ui.add_space((ui.available_height() * 0.25).max(20.0));
    ui.vertical_centered(|ui| {
        let (rect, _) = ui.allocate_exact_size(Vec2::splat(40.0), Sense::hover());
        paint(ui.painter(), ic, rect.center(), 30.0, with_alpha(pal.muted, 0.7));
        ui.add_space(8.0);
        ui.label(RichText::new(title).font(bold(15.0)));
        ui.add_space(2.0);
        ui.set_max_width(440.0);
        ui.label(RichText::new(text).color(pal.muted));
    });
}

/// Overlay label on the canvas.
pub fn overlay_pill(p: &egui::Painter, pal: &Palette, pos: Pos2, text: &str, col: Color32) -> Rect {
    let g = p.layout_no_wrap(text.to_string(), regular(12.0), col);
    let r = Rect::from_min_size(pos, g.size() + Vec2::new(14.0, 8.0));
    p.rect_filled(r, rad(), with_alpha(pal.card, 0.92));
    p.rect_stroke(r, rad(), Stroke::new(1.0, pal.border), StrokeKind::Inside);
    p.galley(pos + Vec2::new(7.0, 4.0), g, col);
    r
}
