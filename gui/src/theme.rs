//! Theme palettes, egui visuals and the shared card/title helpers.

use eframe::egui::{self, Color32, RichText};

/// The colours the GUI uses outside egui's own widget styling.
///
/// `Visuals` still owns widget states; this struct covers the custom text, card, plot and status
/// colours that would otherwise be hard-coded per draw site.
#[derive(Clone, Copy)]
pub struct Palette {
    pub dark_mode: bool,
    pub panel_fill: Color32,
    pub card_fill: Color32,
    pub card_stroke: Color32,
    pub plot_bg: Color32,
    pub faint_bg: Color32,
    pub code_bg: Color32,
    pub hyperlink: Color32,
    pub primary_text: Color32,
    pub muted_text: Color32,
    pub secondary_text: Color32,
    pub success: Color32,
    pub warning: Color32,
    pub error: Color32,
    pub target_line: Color32,
    pub series: [Color32; 10],
}

impl Palette {
    pub fn dark() -> Self {
        Self {
            dark_mode: true,
            panel_fill: Color32::from_rgb(13, 17, 23),
            card_fill: Color32::from_rgb(22, 27, 34),
            card_stroke: Color32::from_rgb(48, 54, 61),
            plot_bg: Color32::from_rgb(10, 12, 16),
            faint_bg: Color32::from_rgb(30, 35, 42),
            code_bg: Color32::from_rgb(22, 26, 32),
            hyperlink: Color32::from_rgb(96, 165, 250),
            primary_text: Color32::from_rgb(243, 244, 246),
            muted_text: Color32::from_rgb(148, 163, 184),
            secondary_text: Color32::from_rgb(203, 213, 225),
            success: Color32::from_rgb(74, 222, 128),
            warning: Color32::from_rgb(251, 191, 36),
            error: Color32::from_rgb(248, 113, 113),
            target_line: Color32::from_rgb(148, 163, 184),
            series: [
                Color32::from_rgb(230, 25, 75),
                Color32::from_rgb(60, 180, 75),
                Color32::from_rgb(67, 99, 216),
                Color32::from_rgb(245, 130, 49),
                Color32::from_rgb(170, 60, 210),
                Color32::from_rgb(0, 128, 128),
                Color32::from_rgb(154, 99, 36),
                Color32::from_rgb(0, 170, 200),
                Color32::from_rgb(240, 50, 230),
                Color32::from_rgb(128, 128, 0),
            ],
        }
    }

    pub fn light() -> Self {
        Self {
            dark_mode: false,
            panel_fill: Color32::from_rgb(241, 243, 246),
            card_fill: Color32::from_rgb(255, 255, 255),
            card_stroke: Color32::from_rgb(208, 213, 221),
            plot_bg: Color32::from_rgb(247, 249, 252),
            faint_bg: Color32::from_rgb(238, 241, 245),
            code_bg: Color32::from_rgb(235, 238, 242),
            hyperlink: Color32::from_rgb(21, 90, 190),
            primary_text: Color32::from_rgb(17, 24, 39),
            muted_text: Color32::from_rgb(88, 101, 117),
            secondary_text: Color32::from_rgb(51, 65, 85),
            success: Color32::from_rgb(21, 115, 71),
            warning: Color32::from_rgb(146, 84, 0),
            error: Color32::from_rgb(185, 28, 28),
            target_line: Color32::from_rgb(71, 85, 105),
            series: [
                Color32::from_rgb(200, 30, 60),
                Color32::from_rgb(20, 130, 60),
                Color32::from_rgb(40, 80, 200),
                Color32::from_rgb(200, 90, 10),
                Color32::from_rgb(120, 30, 160),
                Color32::from_rgb(0, 105, 105),
                Color32::from_rgb(120, 75, 30),
                Color32::from_rgb(0, 130, 170),
                Color32::from_rgb(190, 30, 180),
                Color32::from_rgb(105, 105, 0),
            ],
        }
    }

    pub fn of(visuals: &egui::Visuals) -> Self {
        if visuals.dark_mode {
            Self::dark()
        } else {
            Self::light()
        }
    }
}

/// Install a palette for both theme slots so `ThemePreference::System` keeps our colours.
pub fn install(ctx: &egui::Context) {
    ctx.set_visuals_of(egui::Theme::Dark, visuals(Palette::dark()));
    ctx.set_visuals_of(egui::Theme::Light, visuals(Palette::light()));
    ctx.set_theme(egui::ThemePreference::System);
}

fn visuals(palette: Palette) -> egui::Visuals {
    let mut visuals = if palette.dark_mode {
        egui::Visuals::dark()
    } else {
        egui::Visuals::light()
    };
    visuals.dark_mode = palette.dark_mode;
    visuals.panel_fill = palette.panel_fill;
    visuals.window_fill = palette.card_fill;
    visuals.window_stroke = egui::Stroke::new(1.0, palette.card_stroke);
    visuals.extreme_bg_color = palette.plot_bg;
    visuals.faint_bg_color = palette.faint_bg;
    visuals.code_bg_color = palette.code_bg;
    visuals.hyperlink_color = palette.hyperlink;
    visuals.warn_fg_color = palette.warning;
    visuals.error_fg_color = palette.error;
    visuals
}

/// A plain panel background with a small inner margin.
pub fn panel_frame(palette: &Palette, vertical_margin: i8) -> egui::Frame {
    egui::Frame::new()
        .fill(palette.panel_fill)
        .inner_margin(egui::Margin::symmetric(8, vertical_margin))
}

/// A full-width bordered card.
pub fn card<R>(ui: &mut egui::Ui, body: impl FnOnce(&mut egui::Ui) -> R) -> R {
    let palette = Palette::of(ui.visuals());
    egui::Frame::new()
        .fill(palette.card_fill)
        .stroke(egui::Stroke::new(1.0, palette.card_stroke))
        .corner_radius(egui::CornerRadius::same(6))
        .inner_margin(egui::Margin::symmetric(10, 8))
        .show(ui, |ui| {
            ui.set_min_width(ui.available_width());
            body(ui)
        })
        .inner
}

pub fn title_label(ui: &mut egui::Ui, title: &str) {
    let palette = Palette::of(ui.visuals());
    ui.label(
        RichText::new(title)
            .strong()
            .size(13.0)
            .color(palette.primary_text),
    );
}

/// A card with a title row followed by the body.
pub fn section<R>(ui: &mut egui::Ui, title: &str, body: impl FnOnce(&mut egui::Ui) -> R) -> R {
    card(ui, |ui| {
        title_label(ui, title);
        ui.add_space(6.0);
        body(ui)
    })
}

/// System / Dark / Light selector. The preference is applied for the next frame.
pub fn theme_selector(ui: &mut egui::Ui, preference: &mut egui::ThemePreference) {
    let previous = *preference;
    let palette = Palette::of(ui.visuals());
    ui.horizontal(|ui| {
        ui.label(RichText::new("Theme").size(11.0).color(palette.muted_text));
        ui.selectable_value(preference, egui::ThemePreference::System, "System");
        ui.selectable_value(preference, egui::ThemePreference::Dark, "Dark");
        ui.selectable_value(preference, egui::ThemePreference::Light, "Light");
    });
    if *preference != previous {
        ui.ctx().set_theme(*preference);
    }
}
