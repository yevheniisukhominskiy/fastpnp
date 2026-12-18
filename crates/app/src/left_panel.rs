//! Left sidebar matching OpenPnP: Dual Camera Reticle Viewports + Machine Jog Control Panel.

use crate::canvas::board_to_machine;
use crate::theme::{
    stroke, ACCENT_CYAN, ACCENT_EMERALD, BG_PANEL, BG_WIDGET, BORDER_SUBTLE, COPPER_GOLD,
    RETICLE_RED, TEXT_MUTED,
};
use egui::{
    Align2, Color32, ColorImage, CornerRadius, FontId, Pos2, Rect, RichText, Sense, StrokeKind,
    TextureHandle, TextureOptions, Ui, Vec2,
};
use fastpnp_engine::ports::CameraSlot;
pub use fastpnp_engine::ports::JogAxis;
use fastpnp_engine::use_cases::{self, JogRequest, SetLightRequest, UseCaseError};
use fastpnp_engine::{Command, Engine, Project};
#[cfg(test)]
use fastpnp_hal::HalError;
use fastpnp_hal::{
    Actuator, Camera, CameraChannel, Light, MotionController, SimulatedCamera, SimulatedController,
};
use fastpnp_units::{Deg, Location, Mm};
use fastpnp_vision::{
    detect_bottom_part_alignment, detect_circular_fiducial, FiducialDetection, FiducialParams,
    PartAlignment, PartAlignmentParams,
};

/// Display arrangement for the left-hand camera viewports.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum CameraLayout {
    /// Stack Top camera above Bottom camera (OpenPnP classic layout).
    ShowBothStacked,
    /// Show only the Top downward-looking camera.
    TopOnly,
    /// Show only the Bottom upward-looking camera.
    BottomOnly,
}

impl CameraLayout {
    fn label(self) -> &'static str {
        match self {
            Self::ShowBothStacked => "Show All Stacked",
            Self::TopOnly => "Top Camera Only",
            Self::BottomOnly => "Bottom Camera Only",
        }
    }
}

/// Supported manual jog step increments in millimeters (XYZ) or degrees (C).
pub const JOG_STEP_PRESETS: &[(f64, &str)] = &[
    (50.0, "50"),
    (10.0, "10"),
    (1.0, "1.0"),
    (0.1, "0.1"),
    (0.01, "0.01"),
];

/// Active sub-tab in the bottom-left Machine Controls panel.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum MachineControlTab {
    /// XY/Z/C D-pad, distance step selector, and speed % slider.
    Motion,
    /// Vacuum valve and top/bottom ring-light controls.
    Actuators,
    /// Safe Z and soft limit status.
    Safety,
}

/// State owned by the left sidebar (cameras, GPU textures, jog step/speed).
pub struct LeftSidebarState {
    /// Selected camera viewport layout.
    pub camera_layout: CameraLayout,
    /// Simulated Top camera instance.
    pub top_cam: Option<SimulatedCamera>,
    /// Simulated Bottom camera instance.
    pub bottom_cam: Option<SimulatedCamera>,
    /// Cached `egui` GPU texture for Top camera.
    pub top_tex: Option<TextureHandle>,
    /// Cached `egui` GPU texture for Bottom camera.
    pub bottom_tex: Option<TextureHandle>,
    /// Render live `fastpnp-vision` detection markers on camera viewports.
    pub show_vision_overlay: bool,
    /// Most recent top-camera circular fiducial detection result.
    pub last_fiducial: Option<FiducialDetection>,
    /// Most recent bottom-camera SMD part alignment detection result.
    pub last_part_alignment: Option<PartAlignment>,
    /// Active sub-tab in Machine Control.
    pub control_tab: MachineControlTab,
    /// Selected jog increment in mm (for XYZ) or degrees (for C).
    pub jog_step: f64,
    /// Jog speed percentage (`5.0..=100.0` of `250 mm/s`).
    pub speed_percent: f32,
    /// Safe travel Z height in mm.
    pub safe_z_mm: f64,
}

impl Default for LeftSidebarState {
    fn default() -> Self {
        Self {
            camera_layout: CameraLayout::ShowBothStacked,
            top_cam: SimulatedCamera::new(CameraChannel::Top, 180, 135).ok(),
            bottom_cam: SimulatedCamera::new(CameraChannel::Bottom, 180, 135).ok(),
            top_tex: None,
            bottom_tex: None,
            show_vision_overlay: true,
            last_fiducial: None,
            last_part_alignment: None,
            control_tab: MachineControlTab::Motion,
            jog_step: 10.0,
            speed_percent: 65.0,
            safe_z_mm: 5.0,
        }
    }
}

impl LeftSidebarState {
    /// Effective travel speed in `mm/s` computed from `speed_percent`.
    pub fn effective_speed_mm_s(&self) -> f64 {
        (f64::from(self.speed_percent) / 100.0 * 250.0).max(5.0)
    }

    /// Home all machine axes on any [`fastpnp_engine::ports::MotionPort`] via the shared use case.
    pub fn home_machine<M: fastpnp_engine::ports::MotionPort>(
        &self,
        motion: &mut M,
    ) -> Result<Location, UseCaseError<M::Error>> {
        use_cases::home_machine(motion)
    }

    /// Jog a single `axis` by `sign * self.jog_step` on any [`fastpnp_engine::ports::MotionPort`]
    /// via the shared [`use_cases::jog_axis`] use case.
    pub fn jog_axis<M: fastpnp_engine::ports::MotionPort>(
        &self,
        motion: &mut M,
        axis: JogAxis,
        sign: f64,
    ) -> Result<Location, UseCaseError<M::Error>> {
        use_cases::jog_axis(
            motion,
            JogRequest {
                axis,
                delta: sign * self.jog_step,
                speed_mm_s: self.effective_speed_mm_s(),
                auto_home: true,
            },
        )
    }
}

/// Computed crosshair and millimeter scale tick geometry for a camera viewport.
#[derive(Debug, Clone, PartialEq)]
pub struct CameraReticleGeometry {
    /// Exact center point of the camera viewport (`rect.center()`).
    pub center: Pos2,
    /// Full-width horizontal optical crosshair line.
    pub horiz_line: [Pos2; 2],
    /// Lower vertical optical crosshair segment (`center.y..=rect.bottom()`).
    pub vert_lower_line: [Pos2; 2],
    /// Upper vertical orientation segment (`rect.top()..=center.y`).
    pub vert_upper_line: [Pos2; 2],
    /// Graduated 1 mm / 5 mm scale tick segments `(segment, is_major_5mm)`.
    pub scale_ticks: Vec<([Pos2; 2], bool)>,
}

/// Compute strictly centered crosshair lines and in-bounds millimeter scale ticks for `rect`.
pub fn compute_reticle_geometry(rect: Rect, px_per_mm: f32) -> CameraReticleGeometry {
    let center = rect.center();
    let step = px_per_mm.max(2.0);
    let mut scale_ticks = Vec::new();

    // Horizontal scale ticks along center.y
    let max_x_steps = ((rect.width() * 0.5) / step).floor() as i32;
    for i in 1..=max_x_steps {
        let is_major = i % 5 == 0;
        let half_tick = if is_major { 6.5_f32 } else { 3.5_f32 };
        let offset = (i as f32) * step;
        for x in [center.x - offset, center.x + offset] {
            if x > rect.left() + 2.0 && x < rect.right() - 2.0 {
                let y0 = (center.y - half_tick).max(rect.top());
                let y1 = (center.y + half_tick).min(rect.bottom());
                scale_ticks.push(([Pos2::new(x, y0), Pos2::new(x, y1)], is_major));
            }
        }
    }

    // Vertical scale ticks along center.x
    let max_y_steps = ((rect.height() * 0.5) / step).floor() as i32;
    for i in 1..=max_y_steps {
        let is_major = i % 5 == 0;
        let half_tick = if is_major { 6.5_f32 } else { 3.5_f32 };
        let offset = (i as f32) * step;
        for y in [center.y - offset, center.y + offset] {
            if y > rect.top() + 2.0 && y < rect.bottom() - 2.0 {
                let x0 = (center.x - half_tick).max(rect.left());
                let x1 = (center.x + half_tick).min(rect.right());
                scale_ticks.push(([Pos2::new(x0, y), Pos2::new(x1, y)], is_major));
            }
        }
    }

    CameraReticleGeometry {
        center,
        horiz_line: [
            Pos2::new(rect.left(), center.y),
            Pos2::new(rect.right(), center.y),
        ],
        vert_lower_line: [
            Pos2::new(center.x, center.y),
            Pos2::new(center.x, rect.bottom()),
        ],
        vert_upper_line: [
            Pos2::new(center.x, rect.top()),
            Pos2::new(center.x, center.y),
        ],
        scale_ticks,
    }
}

/// Render the complete OpenPnP-style left sidebar (Cameras on top, Machine Controls below).
pub fn render_left_sidebar(
    ui: &mut Ui,
    state: &mut LeftSidebarState,
    engine: &mut Engine,
    controller: &mut SimulatedController,
    logs: &mut Vec<String>,
) {
    state.safe_z_mm = engine.project().head_config.safe_z.0;
    // 1. Cameras Section Header & Layout ComboBox
    ui.horizontal(|ui| {
        ui.label(RichText::new("Cameras").strong());
        ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
            egui::ComboBox::from_id_salt("camera_layout_combo")
                .selected_text(state.camera_layout.label())
                .width(175.0)
                .show_ui(ui, |ui| {
                    ui.selectable_value(
                        &mut state.camera_layout,
                        CameraLayout::ShowBothStacked,
                        CameraLayout::ShowBothStacked.label(),
                    );
                    ui.selectable_value(
                        &mut state.camera_layout,
                        CameraLayout::TopOnly,
                        CameraLayout::TopOnly.label(),
                    );
                    ui.selectable_value(
                        &mut state.camera_layout,
                        CameraLayout::BottomOnly,
                        CameraLayout::BottomOnly.label(),
                    );
                });
        });
    });

    // Quick camera, ring-light, and vision overlay toggle bar
    ui.horizontal(|ui| {
        ui.selectable_value(
            &mut state.camera_layout,
            CameraLayout::ShowBothStacked,
            "Both",
        );
        ui.selectable_value(&mut state.camera_layout, CameraLayout::TopOnly, "Top");
        ui.selectable_value(&mut state.camera_layout, CameraLayout::BottomOnly, "Bottom");
        ui.separator();

        let mut top_led = controller.is_enabled(CameraChannel::Top);
        if ui
            .toggle_value(&mut top_led, "Top LED")
            .on_hover_text("Toggle Top camera ring light")
            .changed()
        {
            let _ = use_cases::set_light(
                controller,
                SetLightRequest {
                    slot: CameraSlot::Top,
                    enabled: Some(top_led),
                    brightness: None,
                },
            );
        }

        let mut bot_led = controller.is_enabled(CameraChannel::Bottom);
        if ui
            .toggle_value(&mut bot_led, "Bot LED")
            .on_hover_text("Toggle Bottom camera ring light")
            .changed()
        {
            let _ = use_cases::set_light(
                controller,
                SetLightRequest {
                    slot: CameraSlot::Bottom,
                    enabled: Some(bot_led),
                    brightness: None,
                },
            );
        }

        ui.toggle_value(&mut state.show_vision_overlay, "Vision")
            .on_hover_text("Toggle live fastpnp-vision fiducial & part overlay");
    });

    // Update Top camera synthetic marker offset based on nearest board target to camera optical XY.
    update_top_camera_tracking(state, engine.project(), controller.position());
    update_bottom_camera_tracking(state, controller);

    // Reserve fixed height at bottom for Machine Control panel (~308 px) so cameras share remaining height cleanly.
    let total_avail = ui.available_height();
    let control_panel_h = 308.0_f32;
    let cams_total_h = (total_avail - control_panel_h - 14.0).max(160.0);

    match state.camera_layout {
        CameraLayout::ShowBothStacked => {
            let each_h = ((cams_total_h - 6.0) * 0.5).max(80.0);
            let show_vision = state.show_vision_overlay;
            let top_det = render_single_camera_viewport(
                ui,
                each_h,
                "Top",
                CameraChannel::Top,
                state.top_cam.as_mut(),
                &mut state.top_tex,
                controller,
                show_vision,
            );
            state.last_fiducial = top_det.0;
            let bot_det = render_single_camera_viewport(
                ui,
                each_h,
                "Bottom",
                CameraChannel::Bottom,
                state.bottom_cam.as_mut(),
                &mut state.bottom_tex,
                controller,
                show_vision,
            );
            state.last_part_alignment = bot_det.1;
        }
        CameraLayout::TopOnly => {
            let show_vision = state.show_vision_overlay;
            let top_det = render_single_camera_viewport(
                ui,
                cams_total_h,
                "Top",
                CameraChannel::Top,
                state.top_cam.as_mut(),
                &mut state.top_tex,
                controller,
                show_vision,
            );
            state.last_fiducial = top_det.0;
        }
        CameraLayout::BottomOnly => {
            let show_vision = state.show_vision_overlay;
            let bot_det = render_single_camera_viewport(
                ui,
                cams_total_h,
                "Bottom",
                CameraChannel::Bottom,
                state.bottom_cam.as_mut(),
                &mut state.bottom_tex,
                controller,
                show_vision,
            );
            state.last_part_alignment = bot_det.1;
        }
    }

    ui.add_space(4.0);
    ui.separator();

    // 2. Machine Control Panel (Bottom-Left)
    render_machine_control_panel(ui, state, engine, controller, logs);
}

fn update_top_camera_tracking(state: &mut LeftSidebarState, project: &Project, head_pos: Location) {
    let Some(cam) = state.top_cam.as_mut() else {
        return;
    };

    // Compute the top camera's physical optical axis XY (nozzle XY - nozzle_to_camera_offset).
    // Wait: HeadConfig::camera_to_nozzle adds `nozzle_to_camera_offset` to camera_head_pos,
    // so when the nozzle is at `head_pos`, the camera is looking at `head_pos - offset`? Wait:
    // Let's check HeadConfig::camera_to_nozzle in crates/engine/src/lib.rs:
    // camera_to_nozzle(camera_aligned_head_pos) = camera_aligned_head_pos + offset.
    // That means when the head is at `head_pos`, the camera is centered at `head_pos + offset`!
    // Wait: if nozzle is at `P`, then camera views `P + offset`? Wait: if head moves to `C` so camera is over feature `F`,
    // then `F = C + offset`, so `nozzle_to_move_to_F = C + offset = F`!
    // Let's double check! In HeadConfig:
    // "The downward-looking top camera is mounted at `nozzle_to_camera_offset` relative to the nozzle (`camera_world_xy = head_xy + nozzle_to_camera_offset`)."
    // YES! So when head is at `head_pos`, camera sees `head_pos + nozzle_to_camera_offset`!
    let cam_x = head_pos.x.0 + project.head_config.nozzle_to_camera_offset.x.0;
    let cam_y = head_pos.y.0 + project.head_config.nozzle_to_camera_offset.y.0;

    // Find nearest fiducial, placement, or feeder pocket relative to camera optical axis XY.
    let mut best_dx_mm = 999.0_f64;
    let mut best_dy_mm = 999.0_f64;
    let mut best_dist_sq = f64::MAX;

    let origin = project.board.origin;
    for fid in &project.board.fiducials {
        let m = board_to_machine(origin, fid.location);
        let dx = m.x.0 - cam_x;
        let dy = m.y.0 - cam_y;
        let d2 = dx * dx + dy * dy;
        if d2 < best_dist_sq {
            best_dist_sq = d2;
            best_dx_mm = dx;
            best_dy_mm = dy;
        }
    }
    for p in &project.board.placements {
        let m = board_to_machine(origin, p.location);
        let dx = m.x.0 - cam_x;
        let dy = m.y.0 - cam_y;
        let d2 = dx * dx + dy * dy;
        if d2 < best_dist_sq {
            best_dist_sq = d2;
            best_dx_mm = dx;
            best_dy_mm = dy;
        }
    }
    for f in &project.feeders {
        let rad = f.direction_deg.0.to_radians();
        let dist = (f.current_index as f64) * f.pitch_mm.0;
        let fx = f.start_pos.x.0 + dist * rad.cos();
        let fy = f.start_pos.y.0 + dist * rad.sin();
        let dx = fx - cam_x;
        let dy = fy - cam_y;
        let d2 = dx * dx + dy * dy;
        if d2 < best_dist_sq {
            best_dist_sq = d2;
            best_dx_mm = dx;
            best_dy_mm = dy;
        }
    }

    // Scale 1 mm = 14 px in simulated camera FOV; Y+ in machine moves feature up (negative screen Y).
    let px_x = (best_dx_mm * 14.0).round().clamp(-300.0, 300.0) as i32;
    let px_y = (-best_dy_mm * 14.0).round().clamp(-300.0, 300.0) as i32;
    cam.set_marker_offset(px_x, px_y);
}

fn update_bottom_camera_tracking(state: &mut LeftSidebarState, controller: &SimulatedController) {
    let Some(cam) = state.bottom_cam.as_mut() else {
        return;
    };
    // Show part centered in bottom camera when vacuum holds a component; move off-frame when empty.
    if controller.is_vacuum_active() {
        cam.set_marker_offset(0, 0);
    } else {
        cam.set_marker_offset(400, 400);
    }
}

#[allow(clippy::too_many_arguments)]
fn render_single_camera_viewport(
    ui: &mut Ui,
    height: f32,
    badge_label: &str,
    channel: CameraChannel,
    camera: Option<&mut SimulatedCamera>,
    tex_slot: &mut Option<TextureHandle>,
    controller: &mut SimulatedController,
    show_vision_overlay: bool,
) -> (Option<FiducialDetection>, Option<PartAlignment>) {
    let width = ui.available_width();
    let (rect, response) = ui.allocate_exact_size(Vec2::new(width, height), Sense::click());

    let mut fid_det = None;
    let mut part_det = None;
    let mut frame_res = (180_u32, 135_u32);

    // Capture & upload synthetic camera frame into GPU texture
    if let Some(cam) = camera {
        frame_res = cam.resolution();
        if let Ok(frame) = cam.capture_frame() {
            if show_vision_overlay {
                match channel {
                    CameraChannel::Top => {
                        fid_det = detect_circular_fiducial(&frame, &FiducialParams::default()).ok();
                    }
                    CameraChannel::Bottom => {
                        part_det =
                            detect_bottom_part_alignment(&frame, &PartAlignmentParams::default())
                                .ok();
                    }
                }
            }

            let color_img = ColorImage::from_rgba_unmultiplied(
                [frame.width as usize, frame.height as usize],
                &frame.rgba,
            );
            let tex_name = format!("sim_cam_{badge_label}");
            match tex_slot {
                Some(handle) => handle.set(color_img, TextureOptions::NEAREST),
                None => {
                    *tex_slot = Some(ui.ctx().load_texture(
                        tex_name,
                        color_img,
                        TextureOptions::NEAREST,
                    ));
                }
            }
        }
    }

    let painter = ui.painter_at(rect);
    painter.rect_filled(rect, CornerRadius::same(4), Color32::from_rgb(38, 40, 44));

    if let Some(tex) = tex_slot.as_ref() {
        let uv = Rect::from_min_max(Pos2::ZERO, Pos2::new(1.0, 1.0));
        // Dim slightly if ring-light is turned off
        let light_on = controller.is_enabled(channel);
        let tint = if light_on {
            Color32::WHITE
        } else {
            Color32::from_rgb(155, 160, 170)
        };
        painter.image(tex.id(), rect, uv, tint);
    }

    // OpenPnP Optical Reticle + Graduated Millimeter Scale Overlay (1 mm = 14 native px)
    let scale_x = rect.width() / (frame_res.0.max(1) as f32);
    let scale_y = rect.height() / (frame_res.1.max(1) as f32);
    let screen_px_per_mm = 14.0_f32 * scale_x.min(scale_y);
    let reticle = compute_reticle_geometry(rect, screen_px_per_mm);
    let center = reticle.center;

    painter.line_segment(reticle.horiz_line, stroke(1.2, RETICLE_RED));
    painter.line_segment(reticle.vert_lower_line, stroke(1.2, RETICLE_RED));
    // Cyan upper half-axis + upper reference circle (exact OpenPnP signature!)
    painter.line_segment(reticle.vert_upper_line, stroke(1.3, ACCENT_CYAN));
    for (seg, is_major) in reticle.scale_ticks {
        let tick_color = if is_major {
            Color32::from_rgba_unmultiplied(248, 113, 113, 210)
        } else {
            Color32::from_rgba_unmultiplied(248, 113, 113, 130)
        };
        painter.line_segment(seg, stroke(1.0, tick_color));
    }

    let upper_circle_center = Pos2::new(center.x, rect.top() + rect.height() * 0.17);
    painter.circle_stroke(
        upper_circle_center,
        11.0,
        stroke(1.0, Color32::from_rgba_unmultiplied(180, 190, 205, 130)),
    );

    // Center gray bounding box + red reticle circle
    let box_rect = Rect::from_center_size(center, Vec2::splat(30.0));
    painter.rect_stroke(
        box_rect,
        CornerRadius::ZERO,
        stroke(1.0, Color32::from_rgba_unmultiplied(190, 198, 210, 150)),
        StrokeKind::Inside,
    );
    painter.circle_stroke(center, 11.5, stroke(1.3, RETICLE_RED));

    // Optional live Vision detection overlay
    if let Some(det) = fid_det {
        let sx = rect.left() + (det.center_x_px as f32) * scale_x;
        let sy = rect.top() + (det.center_y_px as f32) * scale_y;
        let det_pt = Pos2::new(sx, sy);
        let r_scr = (det.radius_px as f32) * scale_x.min(scale_y);
        painter.circle_stroke(det_pt, r_scr.max(4.0), stroke(1.6, ACCENT_EMERALD));
        painter.circle_filled(det_pt, 2.5, ACCENT_EMERALD);
    }
    if let Some(align) = part_det {
        let sx = rect.left() + (align.center_x_px as f32) * scale_x;
        let sy = rect.top() + (align.center_y_px as f32) * scale_y;
        let det_pt = Pos2::new(sx, sy);
        let rad = (align.rotation.0 as f32).to_radians();
        let half_len = (align.major_length_px as f32 * 0.5) * scale_x.min(scale_y);
        let p0 = Pos2::new(
            det_pt.x - rad.cos() * half_len,
            det_pt.y + rad.sin() * half_len,
        );
        let p1 = Pos2::new(
            det_pt.x + rad.cos() * half_len,
            det_pt.y - rad.sin() * half_len,
        );
        painter.line_segment([p0, p1], stroke(1.8, ACCENT_EMERALD));
        painter.circle_filled(det_pt, 2.5, ACCENT_EMERALD);
    }

    // Top-right ring-light toggle button
    let light_rect = Rect::from_min_size(
        Pos2::new(rect.right() - 30.0, rect.top() + 6.0),
        Vec2::splat(24.0),
    );
    let light_on = controller.is_enabled(channel);
    let light_hovered = response.hover_pos().is_some_and(|p| light_rect.contains(p));
    painter.rect_filled(
        light_rect,
        CornerRadius::same(12),
        if light_on {
            Color32::from_rgba_unmultiplied(234, 179, 8, 65)
        } else {
            Color32::from_rgba_unmultiplied(15, 17, 21, 170)
        },
    );
    painter.circle_stroke(
        light_rect.center(),
        8.0,
        stroke(
            1.3,
            if light_on {
                COPPER_GOLD
            } else if light_hovered {
                ACCENT_CYAN
            } else {
                TEXT_MUTED
            },
        ),
    );
    painter.text(
        light_rect.center(),
        Align2::CENTER_CENTER,
        "*",
        FontId::monospace(14.0),
        if light_on { COPPER_GOLD } else { TEXT_MUTED },
    );
    if light_hovered && response.clicked() {
        let fallback_brightness = if !light_on && controller.brightness(channel) == 0 {
            Some(200)
        } else {
            None
        };
        let _ = use_cases::set_light(
            controller,
            SetLightRequest {
                slot: CameraSlot::from(channel),
                enabled: Some(!light_on),
                brightness: fallback_brightness,
            },
        );
    }

    // Bottom-left camera badge (`Top` / `Bottom`) matching OpenPnP screenshot
    let badge_rect = Rect::from_min_size(
        Pos2::new(rect.left() + 8.0, rect.bottom() - 26.0),
        Vec2::new(54.0, 20.0),
    );
    painter.rect_filled(
        badge_rect,
        CornerRadius::same(4),
        Color32::from_rgba_unmultiplied(15, 17, 21, 225),
    );
    painter.rect_stroke(
        badge_rect,
        CornerRadius::same(4),
        stroke(1.0, BORDER_SUBTLE),
        StrokeKind::Inside,
    );
    painter.text(
        badge_rect.center(),
        Align2::CENTER_CENTER,
        badge_label,
        FontId::proportional(11.5),
        Color32::WHITE,
    );

    // Subtle viewport border + scale legend
    painter.text(
        Pos2::new(rect.right() - 8.0, rect.bottom() - 8.0),
        Align2::RIGHT_BOTTOM,
        "1 div = 1.0 mm",
        FontId::monospace(9.5),
        Color32::from_rgba_unmultiplied(203, 213, 225, 180),
    );
    painter.rect_stroke(
        rect,
        CornerRadius::same(4),
        stroke(1.0, BORDER_SUBTLE),
        StrokeKind::Inside,
    );

    (fid_det, part_det)
}

fn render_machine_control_panel(
    ui: &mut Ui,
    state: &mut LeftSidebarState,
    engine: &mut Engine,
    controller: &mut SimulatedController,
    logs: &mut Vec<String>,
) {
    ui.label(RichText::new("Machine Controls").strong());

    // Active Nozzle / Head pill (like OpenPnP dropdown)
    egui::Frame::NONE
        .fill(BG_PANEL)
        .stroke(stroke(1.0, BORDER_SUBTLE))
        .corner_radius(CornerRadius::same(4))
        .inner_margin(egui::Margin::symmetric(8, 4))
        .show(ui, |ui| {
            ui.horizontal(|ui| {
                ui.label(
                    RichText::new("Nozzle: N1 - N0402  (Head: H1)")
                        .monospace()
                        .size(11.5),
                );
            });
        });

    // Live DRO coordinate readout bar right inside the Jog panel
    let pos = controller.position();
    let motion_tag = if controller.is_moving() {
        RichText::new("MOVING")
            .monospace()
            .size(10.5)
            .color(ACCENT_CYAN)
    } else {
        RichText::new("IDLE")
            .monospace()
            .size(10.5)
            .color(ACCENT_EMERALD)
    };
    egui::Frame::NONE
        .fill(Color32::from_rgb(18, 22, 29))
        .stroke(stroke(1.0, BORDER_SUBTLE))
        .corner_radius(CornerRadius::same(4))
        .inner_margin(egui::Margin::symmetric(6, 3))
        .show(ui, |ui| {
            ui.horizontal(|ui| {
                ui.label(
                    RichText::new(format!(
                        "X:{:6.2} Y:{:6.2} Z:{:5.2} C:{:5.1}°",
                        pos.x.0, pos.y.0, pos.z.0, pos.rotation.0
                    ))
                    .monospace()
                    .size(11.0),
                );
                ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
                    ui.label(motion_tag);
                });
            });
        });

    // Sub-tabs: Motion | Actuators | Safety
    ui.horizontal(|ui| {
        ui.selectable_value(&mut state.control_tab, MachineControlTab::Motion, "Motion");
        ui.selectable_value(
            &mut state.control_tab,
            MachineControlTab::Actuators,
            "Actuators",
        );
        ui.selectable_value(&mut state.control_tab, MachineControlTab::Safety, "Safety");
    });

    match state.control_tab {
        MachineControlTab::Motion => render_motion_dpad(ui, state, controller, logs),
        MachineControlTab::Actuators => render_actuators_subtab(ui, controller, logs),
        MachineControlTab::Safety => {
            ui.add_space(4.0);
            let mut cfg = engine.project().head_config;
            let mut changed = false;
            ui.horizontal(|ui| {
                ui.label("Safe Z (mm):");
                changed |= ui
                    .add(
                        egui::DragValue::new(&mut cfg.safe_z.0)
                            .speed(0.2)
                            .range(0.0..=30.0),
                    )
                    .changed();
            });
            ui.horizontal(|ui| {
                ui.label("Cam Offset X:");
                changed |= ui
                    .add(
                        egui::DragValue::new(&mut cfg.nozzle_to_camera_offset.x.0)
                            .speed(0.1)
                            .range(-100.0..=100.0),
                    )
                    .changed();
                ui.label("Y:");
                changed |= ui
                    .add(
                        egui::DragValue::new(&mut cfg.nozzle_to_camera_offset.y.0)
                            .speed(0.1)
                            .range(-100.0..=100.0),
                    )
                    .changed();
            });
            if changed {
                state.safe_z_mm = cfg.safe_z.0;
                if let Err(err) = engine.execute(Command::SetHeadConfig(cfg)) {
                    logs.push(format!("SetHeadConfig error: {err}"));
                }
            }
            ui.label(
                RichText::new("Simulator soft limits active. Homing required before jogging.")
                    .small()
                    .color(TEXT_MUTED),
            );
        }
    }
}

fn render_motion_dpad(
    ui: &mut Ui,
    state: &mut LeftSidebarState,
    controller: &mut SimulatedController,
    logs: &mut Vec<String>,
) {
    let speed = state.effective_speed_mm_s();
    let target_base = controller.target_position();

    ui.horizontal(|ui| {
        // Column 1: Power & Home buttons
        ui.vertical(|ui| {
            let homed = controller.is_homed();
            let home_btn =
                egui::Button::new(RichText::new("Home").strong()).min_size(Vec2::new(48.0, 30.0));
            if ui
                .add(home_btn)
                .on_hover_text("Home all machine axes (G28)")
                .clicked()
            {
                if let Err(e) = state.home_machine(controller) {
                    logs.push(format!("ERROR: Home failed: {e}"));
                } else {
                    logs.push("Machine homed to (0, 0, 0, 0)".to_string());
                }
            }

            ui.add_space(6.0);
            let pwr_color = if homed {
                ACCENT_EMERALD
            } else {
                Color32::from_rgb(120, 130, 145)
            };
            let pwr_btn = egui::Button::new(
                RichText::new(if homed { "ON" } else { "ARM" })
                    .strong()
                    .color(Color32::WHITE),
            )
            .fill(if homed {
                Color32::from_rgb(21, 128, 61)
            } else {
                BG_WIDGET
            })
            .stroke(stroke(1.2, pwr_color))
            .min_size(Vec2::new(48.0, 34.0));
            if ui
                .add(pwr_btn)
                .on_hover_text("Arm / Home simulated controller")
                .clicked()
            {
                let _ = state.home_machine(controller);
                logs.push("Controller armed & homed".to_string());
            }
        });

        ui.add_space(4.0);

        // Column 2: X/Y D-Pad + C rotation row
        ui.vertical(|ui| {
            ui.label(RichText::new("   X / Y").small().color(TEXT_MUTED));
            let btn_sz = Vec2::splat(29.0);

            egui::Grid::new("xy_dpad_grid")
                .spacing(Vec2::splat(4.0))
                .show(ui, |ui| {
                    ui.label("");
                    if ui
                        .add(egui::Button::new("Y+").min_size(btn_sz))
                        .on_hover_text("Jog Y+ (North)")
                        .clicked()
                    {
                        run_jog_axis(state, controller, JogAxis::Y, 1.0, logs);
                    }
                    ui.label("");
                    ui.end_row();

                    if ui
                        .add(egui::Button::new("X-").min_size(btn_sz))
                        .on_hover_text("Jog X- (West)")
                        .clicked()
                    {
                        run_jog_axis(state, controller, JogAxis::X, -1.0, logs);
                    }
                    if ui
                        .add(egui::Button::new("P").min_size(btn_sz))
                        .on_hover_text("Park XY at (0, 0)")
                        .clicked()
                    {
                        jog_to(
                            controller,
                            Location {
                                x: Mm(0.0),
                                y: Mm(0.0),
                                z: Mm(state.safe_z_mm),
                                ..target_base
                            },
                            speed,
                            logs,
                        );
                    }
                    if ui
                        .add(egui::Button::new("X+").min_size(btn_sz))
                        .on_hover_text("Jog X+ (East)")
                        .clicked()
                    {
                        run_jog_axis(state, controller, JogAxis::X, 1.0, logs);
                    }
                    ui.end_row();

                    ui.label("");
                    if ui
                        .add(egui::Button::new("Y-").min_size(btn_sz))
                        .on_hover_text("Jog Y- (South)")
                        .clicked()
                    {
                        run_jog_axis(state, controller, JogAxis::Y, -1.0, logs);
                    }
                    ui.label("");
                    ui.end_row();
                });

            ui.add_space(4.0);
            ui.horizontal(|ui| {
                ui.label(RichText::new("C").small().color(TEXT_MUTED));
                let c_sz = Vec2::new(28.0, 24.0);
                if ui
                    .add(egui::Button::new("C-").min_size(c_sz))
                    .on_hover_text("Rotate nozzle CCW")
                    .clicked()
                {
                    run_jog_axis(state, controller, JogAxis::C, -1.0, logs);
                }
                if ui
                    .add(egui::Button::new("0°").min_size(c_sz))
                    .on_hover_text("Reset C rotation to 0°")
                    .clicked()
                {
                    jog_to(
                        controller,
                        Location {
                            rotation: Deg(0.0),
                            ..target_base
                        },
                        speed,
                        logs,
                    );
                }
                if ui
                    .add(egui::Button::new("C+").min_size(c_sz))
                    .on_hover_text("Rotate nozzle CW")
                    .clicked()
                {
                    run_jog_axis(state, controller, JogAxis::C, 1.0, logs);
                }
            });
        });

        // Column 3: Z Axis
        ui.vertical(|ui| {
            ui.label(RichText::new("  Z").small().color(TEXT_MUTED));
            let btn_sz = Vec2::splat(29.0);
            if ui
                .add(egui::Button::new("Z+").min_size(btn_sz))
                .on_hover_text("Raise Z")
                .clicked()
            {
                run_jog_axis(state, controller, JogAxis::Z, 1.0, logs);
            }
            if ui
                .add(egui::Button::new("SZ").min_size(btn_sz))
                .on_hover_text("Move to Safe Z")
                .clicked()
            {
                jog_to(
                    controller,
                    Location {
                        z: Mm(state.safe_z_mm),
                        ..target_base
                    },
                    speed,
                    logs,
                );
            }
            if ui
                .add(egui::Button::new("Z-").min_size(btn_sz))
                .on_hover_text("Lower Z")
                .clicked()
            {
                run_jog_axis(state, controller, JogAxis::Z, -1.0, logs);
            }
        });

        ui.add_space(4.0);

        // Column 4: Distance Step Presets (`50`, `10`, `1.0`, `0.1`, `0.01` mm/deg)
        ui.vertical(|ui| {
            ui.label(RichText::new("Step [mm]").small().color(TEXT_MUTED));
            for &(val, label) in JOG_STEP_PRESETS {
                let selected = (state.jog_step - val).abs() < 1e-6;
                if ui
                    .add_sized([44.0, 20.0], egui::SelectableLabel::new(selected, label))
                    .clicked()
                {
                    state.jog_step = val;
                }
            }
        });

        // Column 5: Speed % Vertical Slider
        ui.vertical(|ui| {
            ui.label(RichText::new("Spd %").small().color(TEXT_MUTED));
            ui.add(
                egui::Slider::new(&mut state.speed_percent, 5.0..=100.0)
                    .vertical()
                    .show_value(false),
            );
            ui.label(
                RichText::new(format!("{:.0}%", state.speed_percent))
                    .monospace()
                    .size(10.5),
            );
        });
    });
}

fn render_actuators_subtab(
    ui: &mut Ui,
    controller: &mut SimulatedController,
    logs: &mut Vec<String>,
) {
    ui.add_space(4.0);
    let vac = controller.is_vacuum_active();
    ui.horizontal(|ui| {
        ui.label("Nozzle Vacuum:");
        let btn = egui::Button::new(if vac { "VACUUM ON" } else { "VACUUM OFF" }).fill(if vac {
            Color32::from_rgb(21, 128, 61)
        } else {
            BG_WIDGET
        });
        if ui.add(btn).clicked() {
            let _ = use_cases::set_vacuum(controller, !vac);
            logs.push(format!(
                "Nozzle vacuum switched {}",
                if !vac { "ON" } else { "OFF" }
            ));
        }
    });

    for (channel, name) in [
        (CameraChannel::Top, "Top Ring Light"),
        (CameraChannel::Bottom, "Bottom Ring Light"),
    ] {
        let mut enabled = controller.is_enabled(channel);
        let mut bright = i32::from(controller.brightness(channel));
        ui.horizontal(|ui| {
            if ui.checkbox(&mut enabled, name).changed() {
                let _ = use_cases::set_light(
                    controller,
                    SetLightRequest {
                        slot: CameraSlot::from(channel),
                        enabled: Some(enabled),
                        brightness: None,
                    },
                );
            }
            if ui
                .add(egui::Slider::new(&mut bright, 0..=255).text("PWM"))
                .changed()
            {
                let _ = use_cases::set_light(
                    controller,
                    SetLightRequest {
                        slot: CameraSlot::from(channel),
                        enabled: None,
                        brightness: Some(bright.clamp(0, 255) as u8),
                    },
                );
            }
        });
    }
}

fn run_jog_axis(
    state: &LeftSidebarState,
    controller: &mut SimulatedController,
    axis: JogAxis,
    sign: f64,
    logs: &mut Vec<String>,
) {
    if !controller.is_homed() {
        logs.push("Auto-homed simulator before manual jog".to_string());
    }
    if let Err(err) = state.jog_axis(controller, axis, sign) {
        logs.push(format!("Jog error: {err}"));
    }
}

fn jog_to(
    controller: &mut SimulatedController,
    target: Location,
    speed_mm_s: f64,
    logs: &mut Vec<String>,
) {
    if !controller.is_homed() {
        logs.push("Auto-homed simulator before manual jog".to_string());
    }
    if let Err(err) = use_cases::move_to(controller, target, speed_mm_s, true) {
        logs.push(format!("Jog error: {err}"));
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::time::Duration;

    #[test]
    fn jog_presets_and_axis_moves_update_position_smoothly() -> Result<(), UseCaseError<HalError>> {
        // Verify expected step sizes (50, 10, 1.0, 0.1, 0.01)
        let values: Vec<f64> = JOG_STEP_PRESETS.iter().map(|(v, _)| *v).collect();
        for required in [50.0, 10.0, 1.0, 0.1, 0.01] {
            assert!(values.iter().any(|v| (*v - required).abs() < 1e-9));
        }

        let mut state = LeftSidebarState {
            jog_step: 10.0,
            speed_percent: 40.0, // 100 mm/s
            ..LeftSidebarState::default()
        };
        let mut sim = SimulatedController::new();
        state.home_machine(&mut sim)?;
        assert!(sim.is_homed());

        // Jog X+ by 10 mm -> verify smooth intermediate position mid-flight
        let target_x = state.jog_axis(&mut sim, JogAxis::X, 1.0)?;
        assert_eq!(target_x.x, Mm(10.0));
        assert!(sim.is_moving());
        sim.tick(Duration::from_millis(50)); // 50ms @ 100mm/s = 5.0 mm
        assert!((sim.position().x.0 - 5.0).abs() < 1e-6);
        sim.tick(Duration::from_millis(50));
        assert!((sim.position().x.0 - 10.0).abs() < 1e-6);

        // Jog X-, Y+, Y-, Z+, Z-, C+, C- with 1.0 mm/deg step
        state.jog_step = 1.0;
        let _ = state.jog_axis(&mut sim, JogAxis::X, -1.0)?;
        let _ = state.jog_axis(&mut sim, JogAxis::Y, 1.0)?;
        let _ = state.jog_axis(&mut sim, JogAxis::Y, -1.0)?;
        let _ = state.jog_axis(&mut sim, JogAxis::Z, 1.0)?;
        let _ = state.jog_axis(&mut sim, JogAxis::Z, -1.0)?;
        let _ = state.jog_axis(&mut sim, JogAxis::C, 1.0)?;
        let final_target = state.jog_axis(&mut sim, JogAxis::C, -1.0)?;
        sim.tick(Duration::from_secs(2));
        assert!((sim.position().x.0 - final_target.x.0).abs() < 1e-6);
        assert!((sim.position().y.0 - final_target.y.0).abs() < 1e-6);
        assert!((sim.position().z.0 - final_target.z.0).abs() < 1e-6);
        assert!((sim.position().rotation.0 - final_target.rotation.0).abs() < 1e-6);
        Ok(())
    }

    #[test]
    fn camera_reticle_stays_centered_on_resize_and_vision_runs_on_simulated_frames(
    ) -> Result<(), HalError> {
        // Verify crosshair remains strictly centered across diverse panel sizes
        for (min_pt, size) in [
            (Pos2::new(0.0, 28.0), Vec2::new(305.0, 120.0)),
            (Pos2::new(10.0, 40.0), Vec2::new(420.0, 280.0)),
            (Pos2::new(5.0, 100.0), Vec2::new(260.0, 90.0)),
        ] {
            let rect = Rect::from_min_size(min_pt, size);
            let geom = compute_reticle_geometry(rect, 14.0);
            assert_eq!(geom.center, rect.center());
            assert_eq!(geom.horiz_line[0].y, rect.center().y);
            assert_eq!(geom.horiz_line[1].y, rect.center().y);
            assert_eq!(geom.vert_upper_line[0].x, rect.center().x);
            assert!(!geom.scale_ticks.is_empty());
            for (seg, _) in geom.scale_ticks {
                assert!(rect.contains(seg[0]));
                assert!(rect.contains(seg[1]));
            }
        }

        // Verify Top and Bottom SimulatedCamera frames capture and feed fastpnp_vision cleanly
        let mut state = LeftSidebarState::default();
        let mut sim = SimulatedController::new();
        sim.set_enabled(CameraChannel::Top, true)?;
        sim.set_enabled(CameraChannel::Bottom, false)?;
        assert!(sim.is_enabled(CameraChannel::Top));
        assert!(!sim.is_enabled(CameraChannel::Bottom));

        if let Some(cam) = state.top_cam.as_mut() {
            cam.set_marker_offset(0, 0);
            let frame = cam.capture_frame()?;
            let det = detect_circular_fiducial(&frame, &FiducialParams::default());
            assert!(det.is_ok());
        }
        if let Some(cam) = state.bottom_cam.as_mut() {
            cam.set_marker_offset(0, 0);
            let frame = cam.capture_frame()?;
            let align = detect_bottom_part_alignment(&frame, &PartAlignmentParams::default());
            assert!(align.is_ok());
        }

        Ok(())
    }
}
