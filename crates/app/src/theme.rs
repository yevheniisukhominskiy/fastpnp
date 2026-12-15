//! Modern industrial dark theme tokens and `egui::Visuals` configuration.

use egui::{Color32, CornerRadius, FontFamily, FontId, Stroke, Style, TextStyle, Visuals};

/// Primary background of main panels (`#181A20`).
pub const BG_DARK: Color32 = Color32::from_rgb(24, 26, 32);
/// Elevated card and table header surface (`#20242C`).
pub const BG_PANEL: Color32 = Color32::from_rgb(32, 36, 44);
/// Interactive widget fill (`#2A2F3A`).
pub const BG_WIDGET: Color32 = Color32::from_rgb(42, 47, 58);
/// Hovered interactive widget fill (`#353C4B`).
pub const BG_WIDGET_HOVER: Color32 = Color32::from_rgb(53, 60, 75);
/// Subtle 1px structural border (`#343B48`).
pub const BORDER_SUBTLE: Color32 = Color32::from_rgb(52, 59, 72);

/// Primary cyan accent for active tabs, selection, and orientation ticks.
pub const ACCENT_CYAN: Color32 = Color32::from_rgb(56, 189, 248);
/// Emerald green for armed power button, placed components, and coordinate telemetry bar.
pub const ACCENT_EMERALD: Color32 = Color32::from_rgb(34, 197, 94);
/// Dark emerald fill for telemetry pill background.
pub const TELEMETRY_BG: Color32 = Color32::from_rgb(20, 83, 45);
/// Amber/gold for copper pads and warnings.
pub const COPPER_GOLD: Color32 = Color32::from_rgb(234, 179, 8);
/// Optical crosshair red matching OpenPnP camera reticles.
pub const RETICLE_RED: Color32 = Color32::from_rgb(239, 68, 68);
/// Muted secondary label color.
pub const TEXT_MUTED: Color32 = Color32::from_rgb(148, 163, 184);

/// Construct a concrete `f32`-width [`Stroke`] without float-literal inference ambiguity.
pub fn stroke(width: f32, color: Color32) -> Stroke {
    Stroke::new(width, color)
}

/// Apply a sleek, high-contrast dark industrial theme to `ctx`.
pub fn apply_industrial_dark_theme(ctx: &egui::Context) {
    let mut style: Style = (*ctx.style()).clone();
    let mut visuals = Visuals::dark();

    visuals.panel_fill = BG_DARK;
    visuals.window_fill = BG_PANEL;
    visuals.extreme_bg_color = Color32::from_rgb(15, 17, 21);
    visuals.faint_bg_color = Color32::from_rgb(28, 32, 40);

    let rounding = CornerRadius::same(5);
    visuals.widgets.noninteractive.bg_fill = BG_PANEL;
    visuals.widgets.noninteractive.bg_stroke = stroke(1.0, BORDER_SUBTLE);
    visuals.widgets.noninteractive.corner_radius = rounding;
    visuals.widgets.noninteractive.fg_stroke = stroke(1.0, Color32::from_rgb(226, 232, 240));

    visuals.widgets.inactive.bg_fill = BG_WIDGET;
    visuals.widgets.inactive.bg_stroke = stroke(1.0, BORDER_SUBTLE);
    visuals.widgets.inactive.corner_radius = rounding;
    visuals.widgets.inactive.fg_stroke = stroke(1.0, Color32::from_rgb(226, 232, 240));

    visuals.widgets.hovered.bg_fill = BG_WIDGET_HOVER;
    visuals.widgets.hovered.bg_stroke = stroke(1.0, ACCENT_CYAN);
    visuals.widgets.hovered.corner_radius = rounding;

    visuals.widgets.active.bg_fill = Color32::from_rgb(30, 64, 96);
    visuals.widgets.active.bg_stroke = stroke(1.0, ACCENT_CYAN);
    visuals.widgets.active.corner_radius = rounding;

    visuals.selection.bg_fill = Color32::from_rgba_unmultiplied(56, 189, 248, 55);
    visuals.selection.stroke = stroke(1.0, ACCENT_CYAN);

    style.visuals = visuals;
    style.spacing.item_spacing = egui::vec2(6.0, 6.0);
    style.spacing.button_padding = egui::vec2(8.0, 5.0);

    style
        .text_styles
        .insert(TextStyle::Body, FontId::new(13.0, FontFamily::Proportional));
    style.text_styles.insert(
        TextStyle::Button,
        FontId::new(13.0, FontFamily::Proportional),
    );
    style.text_styles.insert(
        TextStyle::Monospace,
        FontId::new(12.5, FontFamily::Monospace),
    );
    style.text_styles.insert(
        TextStyle::Small,
        FontId::new(11.0, FontFamily::Proportional),
    );
    style.text_styles.insert(
        TextStyle::Heading,
        FontId::new(15.0, FontFamily::Proportional),
    );

    ctx.set_style(style);
}
