//! Interactive 2D machine table canvas (pan, zoom, board, placements, feeders, live head).

use crate::theme::{
    stroke, ACCENT_CYAN, ACCENT_EMERALD, BG_PANEL, BORDER_SUBTLE, COPPER_GOLD, RETICLE_RED,
    TEXT_MUTED,
};
use egui::{Align2, Color32, CornerRadius, FontId, Pos2, Rect, Sense, StrokeKind, Ui, Vec2};
use fastpnp_engine::Project;
use fastpnp_units::{Deg, Location, Mm};

/// Persistent pan/zoom camera state for the 2D machine table view.
#[derive(Debug, Clone)]
pub struct TableViewport {
    /// Pixels per millimeter zoom scale.
    pub px_per_mm: f32,
    /// Machine X/Y coordinate currently centered in the canvas (in mm).
    pub center_mm: Vec2,
    /// Currently selected placement designator, if any.
    pub selected_designator: Option<String>,
    /// Currently selected feeder ID, if any.
    pub selected_feeder: Option<String>,
}

impl Default for TableViewport {
    fn default() -> Self {
        Self {
            px_per_mm: 3.4,
            center_mm: egui::vec2(75.0, 55.0),
            selected_designator: None,
            selected_feeder: None,
        }
    }
}

impl TableViewport {
    /// Reset pan and zoom so the standard demo bed (`0..160 mm x 0..110 mm`) fits comfortably.
    pub fn fit_default_bed(&mut self) {
        self.px_per_mm = 3.4;
        self.center_mm = egui::vec2(75.0, 55.0);
    }

    /// Convert machine `(x_mm, y_mm)` to screen `Pos2` inside `rect` (Y+ points up).
    pub fn world_to_screen(&self, rect: Rect, x_mm: f64, y_mm: f64) -> Pos2 {
        let dx = (x_mm as f32 - self.center_mm.x) * self.px_per_mm;
        let dy = (y_mm as f32 - self.center_mm.y) * self.px_per_mm;
        Pos2::new(rect.center().x + dx, rect.center().y - dy)
    }

    /// Convert screen `Pos2` inside `rect` back into machine `(x_mm, y_mm)`.
    pub fn screen_to_world(&self, rect: Rect, pos: Pos2) -> (f64, f64) {
        let x_mm = self.center_mm.x + (pos.x - rect.center().x) / self.px_per_mm;
        let y_mm = self.center_mm.y - (pos.y - rect.center().y) / self.px_per_mm;
        (f64::from(x_mm), f64::from(y_mm))
    }
}

/// Transform a board-relative [`Location`] into machine coordinates using `board_origin`.
pub fn board_to_machine(board_origin: Location, local: Location) -> Location {
    let rad = board_origin.rotation.0.to_radians();
    let lx = local.x.0;
    let ly = local.y.0;
    Location {
        x: Mm(board_origin.x.0 + lx * rad.cos() - ly * rad.sin()),
        y: Mm(board_origin.y.0 + lx * rad.sin() + ly * rad.cos()),
        z: Mm(board_origin.z.0 + local.z.0),
        rotation: Deg(board_origin.rotation.0 + local.rotation.0),
    }
}

/// Action emitted by user interaction on the 2D table canvas.
#[derive(Debug, Clone)]
pub enum CanvasAction {
    /// Smoothly jog the machine head to the given XY coordinate at Safe Z.
    FlyHeadTo { x_mm: f64, y_mm: f64, label: String },
}

/// Context needed to render a single frame of the 2D machine table canvas.
pub struct CanvasRenderContext<'a> {
    /// Authoritative engine project snapshot.
    pub project: &'a Project,
    /// Current live machine head position.
    pub head_pos: Location,
    /// Target machine head position (equals `head_pos` when idle).
    pub target_pos: Location,
    /// Whether the head is actively interpolating toward `target_pos`.
    pub is_moving: bool,
    /// Whether vacuum suction is currently active.
    pub vacuum_active: bool,
    /// Number of placements completed in the current job run.
    pub placed_count: usize,
}

/// Render the interactive 2D Digital Twin canvas and return an optional [`CanvasAction`].
pub fn render_table_canvas(
    ui: &mut Ui,
    viewport: &mut TableViewport,
    ctx_data: &CanvasRenderContext<'_>,
) -> Option<CanvasAction> {
    let mut emitted_action = None;

    let desired = ui.available_size();
    let (rect, response) = ui.allocate_exact_size(desired, Sense::click_and_drag());
    let painter = ui.painter_at(rect);

    // Dark machine bed background
    painter.rect_filled(rect, CornerRadius::same(4), Color32::from_rgb(14, 16, 20));

    // Pan with drag (any mouse button)
    if response.dragged() {
        let delta = response.drag_delta();
        viewport.center_mm.x -= delta.x / viewport.px_per_mm;
        viewport.center_mm.y += delta.y / viewport.px_per_mm;
    }

    // Cursor-centered zoom with scroll wheel when pointer is inside canvas
    if response.hovered() {
        let scroll = ui.input(|i| i.smooth_scroll_delta.y);
        if scroll.abs() > 0.1 {
            if let Some(hover_pos) = response.hover_pos() {
                let (wx_before, wy_before) = viewport.screen_to_world(rect, hover_pos);
                let factor = (1.0 + scroll * 0.0025).clamp(0.8, 1.25);
                viewport.px_per_mm = (viewport.px_per_mm * factor).clamp(0.8, 35.0);
                let (wx_after, wy_after) = viewport.screen_to_world(rect, hover_pos);
                viewport.center_mm.x += (wx_before - wx_after) as f32;
                viewport.center_mm.y += (wy_before - wy_after) as f32;
            }
        }
    }

    // 1. Millimeter grid (10 mm minor, 50 mm major)
    draw_mm_grid(&painter, rect, viewport);

    // 2. Strip Feeders
    let mut hovered_tooltip: Option<String> = None;
    let pointer_pos = response.hover_pos();

    for feeder in &ctx_data.project.feeders {
        let rad = feeder.direction_deg.0.to_radians();
        let pocket_count = 8_usize;
        let p_first = viewport.world_to_screen(rect, feeder.start_pos.x.0, feeder.start_pos.y.0);
        let last_dist = ((pocket_count - 1) as f64) * feeder.pitch_mm.0;
        let p_last = viewport.world_to_screen(
            rect,
            feeder.start_pos.x.0 + last_dist * rad.cos(),
            feeder.start_pos.y.0 + last_dist * rad.sin(),
        );

        // Tape body strip
        let tape_width_px = (6.0 * viewport.px_per_mm).max(10.0);
        painter.line_segment(
            [p_first, p_last],
            stroke(tape_width_px, Color32::from_rgb(36, 41, 52)),
        );

        for idx in 0..pocket_count {
            let dist = (idx as f64) * feeder.pitch_mm.0;
            let px_mm = feeder.start_pos.x.0 + dist * rad.cos();
            let py_mm = feeder.start_pos.y.0 + dist * rad.sin();
            let screen_pt = viewport.world_to_screen(rect, px_mm, py_mm);
            let r = (1.3 * viewport.px_per_mm).clamp(2.5, 9.0);

            let fill = if idx < feeder.current_index {
                Color32::from_rgb(55, 62, 74)
            } else if idx == feeder.current_index {
                ACCENT_CYAN
            } else {
                COPPER_GOLD
            };
            painter.circle_filled(screen_pt, r, fill);

            if idx == feeder.current_index {
                painter.circle_stroke(screen_pt, r + 2.5, stroke(1.2, ACCENT_CYAN));
                if let Some(hp) = pointer_pos {
                    if hp.distance(screen_pt) <= r + 6.0 {
                        hovered_tooltip = Some(format!(
                            "Feeder {} ({})\nNext pocket #{} @ X:{:.2} Y:{:.2} mm\nClick to move head here",
                            feeder.id, feeder.part_id, feeder.current_index, px_mm, py_mm
                        ));
                        if response.clicked() {
                            viewport.selected_feeder = Some(feeder.id.clone());
                            emitted_action = Some(CanvasAction::FlyHeadTo {
                                x_mm: px_mm,
                                y_mm: py_mm,
                                label: format!("Feeder {}", feeder.id),
                            });
                        }
                    }
                }
            }
        }

        painter.text(
            Pos2::new(p_first.x, p_first.y + tape_width_px * 0.65 + 7.0),
            Align2::CENTER_TOP,
            format!("{} ({})", feeder.id, feeder.part_id),
            FontId::monospace(10.5),
            TEXT_MUTED,
        );
    }

    // 3. PCB Outline
    let board = &ctx_data.project.board;
    let (min_bx, min_by, max_bx, max_by) = compute_board_bounds(ctx_data.project);
    let c0 = board_to_machine(
        board.origin,
        Location {
            x: Mm(min_bx),
            y: Mm(min_by),
            ..Location::default()
        },
    );
    let c1 = board_to_machine(
        board.origin,
        Location {
            x: Mm(max_bx),
            y: Mm(min_by),
            ..Location::default()
        },
    );
    let c2 = board_to_machine(
        board.origin,
        Location {
            x: Mm(max_bx),
            y: Mm(max_by),
            ..Location::default()
        },
    );
    let c3 = board_to_machine(
        board.origin,
        Location {
            x: Mm(min_bx),
            y: Mm(max_by),
            ..Location::default()
        },
    );
    let poly = vec![
        viewport.world_to_screen(rect, c0.x.0, c0.y.0),
        viewport.world_to_screen(rect, c1.x.0, c1.y.0),
        viewport.world_to_screen(rect, c2.x.0, c2.y.0),
        viewport.world_to_screen(rect, c3.x.0, c3.y.0),
    ];
    painter.add(egui::Shape::convex_polygon(
        poly.clone(),
        Color32::from_rgba_unmultiplied(20, 72, 40, 175),
        stroke(1.6, Color32::from_rgb(45, 145, 82)),
    ));

    // Board origin datum cross
    let origin_pt = viewport.world_to_screen(rect, board.origin.x.0, board.origin.y.0);
    painter.circle_stroke(origin_pt, 5.0, stroke(1.3, ACCENT_CYAN));
    painter.text(
        Pos2::new(origin_pt.x + 7.0, origin_pt.y + 4.0),
        Align2::LEFT_TOP,
        format!("Board: {}", board.name),
        FontId::proportional(11.0),
        Color32::from_rgb(134, 239, 172),
    );

    // 4. Fiducials
    for fid in &board.fiducials {
        let m_loc = board_to_machine(board.origin, fid.location);
        let pt = viewport.world_to_screen(rect, m_loc.x.0, m_loc.y.0);
        let r = (1.1 * viewport.px_per_mm).clamp(3.5, 8.0);
        painter.circle_filled(pt, r, COPPER_GOLD);
        painter.circle_stroke(pt, r + 2.5, stroke(1.0, COPPER_GOLD));
    }

    // 5. Component Placements
    for (idx, placement) in board.placements.iter().enumerate() {
        let m_loc = board_to_machine(board.origin, placement.location);
        let pt = viewport.world_to_screen(rect, m_loc.x.0, m_loc.y.0);

        let (w_mm, h_mm) = ctx_data
            .project
            .packages
            .iter()
            .find(|pkg| pkg.id == placement.package)
            .map_or((2.0, 1.2), |pkg| (pkg.width_mm.0, pkg.height_mm.0));

        let half_w = ((w_mm as f32) * viewport.px_per_mm * 0.5).clamp(4.0, 24.0);
        let half_h = ((h_mm as f32) * viewport.px_per_mm * 0.5).clamp(3.0, 18.0);
        let part_rect = Rect::from_center_size(pt, egui::vec2(half_w * 2.0, half_h * 2.0));

        let is_selected =
            viewport.selected_designator.as_deref() == Some(placement.designator.as_str());
        let is_placed = idx < ctx_data.placed_count;

        let fill = if is_selected {
            Color32::from_rgba_unmultiplied(56, 189, 248, 220)
        } else if is_placed {
            Color32::from_rgba_unmultiplied(34, 197, 94, 210)
        } else {
            Color32::from_rgba_unmultiplied(217, 164, 32, 205)
        };

        painter.rect_filled(part_rect, CornerRadius::same(2), fill);
        painter.rect_stroke(
            part_rect,
            CornerRadius::same(2),
            stroke(
                if is_selected { 1.8 } else { 1.0 },
                if is_selected {
                    Color32::WHITE
                } else {
                    Color32::from_rgb(20, 24, 30)
                },
            ),
            StrokeKind::Outside,
        );

        // Pin-1 / rotation orientation tick
        let rot_rad = (m_loc.rotation.0 as f32).to_radians();
        let tip = Pos2::new(
            pt.x + rot_rad.cos() * (half_w + 3.0),
            pt.y - rot_rad.sin() * (half_w + 3.0),
        );
        painter.line_segment([pt, tip], stroke(1.3, Color32::WHITE));

        if viewport.px_per_mm >= 2.6 {
            painter.text(
                Pos2::new(pt.x, pt.y - half_h - 2.0),
                Align2::CENTER_BOTTOM,
                &placement.designator,
                FontId::monospace(10.0),
                Color32::from_rgb(226, 232, 240),
            );
        }

        if let Some(hp) = pointer_pos {
            if part_rect.expand(4.0).contains(hp) {
                hovered_tooltip = Some(format!(
                    "{} ({})\nMachine X:{:.2} Y:{:.2} mm  Rot:{:.1}°\nStatus: {}\nClick to select & move head",
                    placement.designator,
                    placement.package,
                    m_loc.x.0,
                    m_loc.y.0,
                    m_loc.rotation.0,
                    if is_placed { "Placed" } else { "Pending" }
                ));
                if response.clicked() {
                    viewport.selected_designator = Some(placement.designator.clone());
                    emitted_action = Some(CanvasAction::FlyHeadTo {
                        x_mm: m_loc.x.0,
                        y_mm: m_loc.y.0,
                        label: placement.designator.clone(),
                    });
                }
            }
        }
    }

    // 6. Active Motion Trajectory & Live Machine Head Reticle
    let head_pt = viewport.world_to_screen(rect, ctx_data.head_pos.x.0, ctx_data.head_pos.y.0);
    if ctx_data.is_moving {
        let target_pt =
            viewport.world_to_screen(rect, ctx_data.target_pos.x.0, ctx_data.target_pos.y.0);
        painter.line_segment(
            [head_pt, target_pt],
            stroke(1.5, Color32::from_rgba_unmultiplied(56, 189, 248, 160)),
        );
        painter.circle_stroke(target_pt, 5.0, stroke(1.2, ACCENT_CYAN));
    }

    // Nozzle / Head optical crosshair
    let head_color = if ctx_data.vacuum_active {
        ACCENT_EMERALD
    } else {
        RETICLE_RED
    };
    painter.circle_stroke(head_pt, 11.0, stroke(1.8, head_color));
    painter.circle_filled(head_pt, 2.5, head_color);
    painter.line_segment(
        [
            Pos2::new(head_pt.x - 17.0, head_pt.y),
            Pos2::new(head_pt.x + 17.0, head_pt.y),
        ],
        stroke(1.3, head_color),
    );
    painter.line_segment(
        [
            Pos2::new(head_pt.x, head_pt.y - 17.0),
            Pos2::new(head_pt.x, head_pt.y + 17.0),
        ],
        stroke(1.3, head_color),
    );

    // 7. HUD Overlay (Top-left legend + Fit button, Bottom-left cursor coordinates)
    let hud_rect = Rect::from_min_size(
        Pos2::new(rect.left() + 10.0, rect.top() + 10.0),
        Vec2::new(235.0, 26.0),
    );
    painter.rect_filled(
        hud_rect,
        CornerRadius::same(4),
        Color32::from_rgba_unmultiplied(24, 26, 32, 215),
    );
    painter.rect_stroke(
        hud_rect,
        CornerRadius::same(4),
        stroke(1.0, BORDER_SUBTLE),
        StrokeKind::Inside,
    );
    painter.text(
        Pos2::new(hud_rect.left() + 8.0, hud_rect.center().y),
        Align2::LEFT_CENTER,
        format!("2D Digital Twin  |  Zoom: {:.1} px/mm", viewport.px_per_mm),
        FontId::monospace(11.0),
        TEXT_MUTED,
    );

    // Fit View clickable pill in top-right of canvas
    let fit_rect = Rect::from_min_size(
        Pos2::new(rect.right() - 82.0, rect.top() + 10.0),
        Vec2::new(72.0, 26.0),
    );
    let fit_hovered = pointer_pos.is_some_and(|p| fit_rect.contains(p));
    painter.rect_filled(
        fit_rect,
        CornerRadius::same(4),
        if fit_hovered {
            Color32::from_rgb(53, 60, 75)
        } else {
            BG_PANEL
        },
    );
    painter.rect_stroke(
        fit_rect,
        CornerRadius::same(4),
        stroke(
            1.0,
            if fit_hovered {
                ACCENT_CYAN
            } else {
                BORDER_SUBTLE
            },
        ),
        StrokeKind::Inside,
    );
    painter.text(
        fit_rect.center(),
        Align2::CENTER_CENTER,
        "Fit Bed",
        FontId::proportional(12.0),
        Color32::WHITE,
    );
    if fit_hovered && response.clicked() {
        viewport.fit_default_bed();
        emitted_action = None;
    }

    if let Some(hp) = pointer_pos {
        let (wx, wy) = viewport.screen_to_world(rect, hp);
        painter.text(
            Pos2::new(rect.left() + 12.0, rect.bottom() - 10.0),
            Align2::LEFT_BOTTOM,
            format!("Cursor: X {wx:6.2} mm   Y {wy:6.2} mm  (Scroll = Zoom, Drag = Pan, Click = Fly Head)"),
            FontId::monospace(11.0),
            TEXT_MUTED,
        );
    }

    if let Some(tip) = hovered_tooltip {
        response.on_hover_text(tip);
    }

    emitted_action
}

fn draw_mm_grid(painter: &egui::Painter, rect: Rect, viewport: &TableViewport) {
    let (min_x, max_y) = viewport.screen_to_world(rect, rect.left_top());
    let (max_x, min_y) = viewport.screen_to_world(rect, rect.right_bottom());

    let step = if viewport.px_per_mm < 1.6 { 25 } else { 10 };
    let start_x = ((min_x.floor() as i32) / step - 1) * step;
    let end_x = ((max_x.ceil() as i32) / step + 1) * step;
    let start_y = ((min_y.floor() as i32) / step - 1) * step;
    let end_y = ((max_y.ceil() as i32) / step + 1) * step;

    for gx in (start_x..=end_x).step_by(step as usize) {
        let p0 = viewport.world_to_screen(rect, f64::from(gx), min_y);
        let p1 = viewport.world_to_screen(rect, f64::from(gx), max_y);
        let color = if gx == 0 {
            Color32::from_rgb(80, 45, 45)
        } else if gx % 50 == 0 {
            Color32::from_rgb(36, 42, 54)
        } else {
            Color32::from_rgb(23, 27, 34)
        };
        painter.line_segment([p0, p1], stroke(1.0, color));
    }

    for gy in (start_y..=end_y).step_by(step as usize) {
        let p0 = viewport.world_to_screen(rect, min_x, f64::from(gy));
        let p1 = viewport.world_to_screen(rect, max_x, f64::from(gy));
        let color = if gy == 0 {
            Color32::from_rgb(45, 80, 55)
        } else if gy % 50 == 0 {
            Color32::from_rgb(36, 42, 54)
        } else {
            Color32::from_rgb(23, 27, 34)
        };
        painter.line_segment([p0, p1], stroke(1.0, color));
    }
}

fn compute_board_bounds(project: &Project) -> (f64, f64, f64, f64) {
    if project.board.placements.is_empty() && project.board.fiducials.is_empty() {
        return (0.0, 0.0, 80.0, 55.0);
    }
    let mut min_x = 0.0_f64;
    let mut min_y = 0.0_f64;
    let mut max_x = 50.0_f64;
    let mut max_y = 35.0_f64;

    for p in &project.board.placements {
        min_x = min_x.min(p.location.x.0 - 6.0);
        min_y = min_y.min(p.location.y.0 - 6.0);
        max_x = max_x.max(p.location.x.0 + 8.0);
        max_y = max_y.max(p.location.y.0 + 8.0);
    }
    for f in &project.board.fiducials {
        min_x = min_x.min(f.location.x.0 - 4.0);
        min_y = min_y.min(f.location.y.0 - 4.0);
        max_x = max_x.max(f.location.x.0 + 4.0);
        max_y = max_y.max(f.location.y.0 + 4.0);
    }
    (min_x.min(0.0), min_y.min(0.0), max_x, max_y)
}
