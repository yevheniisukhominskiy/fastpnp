//! Right-hand tabbed workspace matching OpenPnP tabs + 2D Digital Twin Table.

use crate::canvas::{
    board_to_machine, render_table_canvas, CanvasAction, CanvasRenderContext, TableViewport,
};
use crate::left_panel::LeftSidebarState;
use crate::theme::{
    stroke, ACCENT_CYAN, ACCENT_EMERALD, BG_PANEL, BORDER_SUBTLE, COPPER_GOLD, RETICLE_RED,
    TEXT_MUTED,
};
use egui::{Color32, CornerRadius, RichText, Ui};
use egui_extras::{Column, TableBuilder};
use fastpnp_engine::{Command, Engine, JobState, Package, Part, StripFeeder};
use fastpnp_hal::{list_serial_ports, Actuator, MotionController, SimulatedController};
use fastpnp_units::{Deg, Location, Mm};

/// Top-level workspace tabs modeled after OpenPnP's main tab bar.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum WorkspaceTab {
    /// Job execution toolbar, Boards list / 2D Digital Twin split, and Placements table.
    Job,
    /// Full-screen interactive 2D Digital Twin Machine Table canvas.
    Table2D,
    /// Board origin & fiducials configuration.
    Boards,
    /// Parts library editor.
    Parts,
    /// Packages geometry editor.
    Packages,
    /// Strip feeders editor with "Capture Head Pos".
    Feeders,
    /// Vision & camera reticle status.
    Vision,
    /// Serial port / G-code & simulator machine setup.
    MachineSetup,
    /// Chronological event & command log.
    Log,
}

impl WorkspaceTab {
    /// Ordered list of all main workspace tabs.
    pub const ALL: [Self; 9] = [
        Self::Job,
        Self::Table2D,
        Self::Boards,
        Self::Parts,
        Self::Packages,
        Self::Feeders,
        Self::Vision,
        Self::MachineSetup,
        Self::Log,
    ];

    /// Display label for the tab strip.
    pub fn title(self) -> &'static str {
        match self {
            Self::Job => "Job",
            Self::Table2D => "2D Table",
            Self::Boards => "Boards",
            Self::Parts => "Parts",
            Self::Packages => "Packages",
            Self::Feeders => "Feeders",
            Self::Vision => "Vision",
            Self::MachineSetup => "Machine Setup",
            Self::Log => "Message Log",
        }
    }
}

/// High-level actions triggered from workspace toolbars or tables.
#[derive(Debug, Clone)]
pub enum WorkspaceCommand {
    /// Start or resume automated Pick & Place animation across placements.
    StartAutoJob,
    /// Execute a single placement step immediately.
    StepSinglePlacement,
    /// Pause/stop automated job execution.
    PauseJob,
    /// Reset job progress back to placement 0 and rewind feeder indices.
    ResetJob,
    /// Reload the bundled sample SMT project.
    LoadDemoProject,
    /// Smoothly move the head to a specific XY location at Safe Z.
    FlyHeadTo { x_mm: f64, y_mm: f64, label: String },
    /// Move the nozzle to a feeder's active pocket and perform a test pick cycle.
    TestPickFeeder { feeder_id: String },
}

/// Persistent UI form and filter state for the right-hand workspace tabs.
pub struct WorkspaceTabsState {
    /// Currently active top tab.
    pub active_tab: WorkspaceTab,
    /// Show the interactive 2D table canvas inside the top half of the `Job` tab.
    pub show_2d_split_in_job: bool,
    /// Search filter string for the Placements table.
    pub placement_search: String,
    /// Draft ID for adding a new Package.
    pub new_pkg_id: String,
    /// Draft width (mm) for adding a new Package.
    pub new_pkg_w: f64,
    /// Draft height (mm) for adding a new Package.
    pub new_pkg_h: f64,
    /// Draft thickness (mm) for adding a new Package.
    pub new_pkg_thickness: f64,
    /// Draft ID for adding a new Part.
    pub new_part_id: String,
    /// Draft value for adding a new Part.
    pub new_part_val: String,
    /// Draft package reference for adding a new Part.
    pub new_part_pkg: String,
    /// Draft nominal height (mm) for adding a new Part.
    pub new_part_height: f64,
    /// Most recent `EngineError` or validation message shown in library editors.
    pub library_error: Option<String>,
    /// Draft ID for adding a new StripFeeder.
    pub new_feeder_id: String,
    /// Draft part reference for adding a new StripFeeder.
    pub new_feeder_part: String,
    /// Draft pitch (mm) for adding a new StripFeeder.
    pub new_feeder_pitch: f64,
    /// Draft tape advance direction (deg) for adding a new StripFeeder.
    pub new_feeder_dir: f64,
    /// Cached serial ports discovered on the system.
    pub detected_ports: Vec<String>,
}

impl Default for WorkspaceTabsState {
    fn default() -> Self {
        Self {
            active_tab: WorkspaceTab::Job,
            show_2d_split_in_job: true,
            placement_search: String::new(),
            new_pkg_id: "C_0805".to_string(),
            new_pkg_w: 2.0,
            new_pkg_h: 1.25,
            new_pkg_thickness: 0.55,
            new_part_id: "C_0805::10uF".to_string(),
            new_part_val: "10uF".to_string(),
            new_part_pkg: "R_0603".to_string(),
            new_part_height: 0.55,
            library_error: None,
            new_feeder_id: "F5".to_string(),
            new_feeder_part: "R_0603::10k".to_string(),
            new_feeder_pitch: 4.0,
            new_feeder_dir: 90.0,
            detected_ports: list_serial_ports().unwrap_or_default(),
        }
    }
}

/// Render the OpenPnP-style top tab strip and active workspace body.
#[allow(clippy::too_many_arguments)]
pub fn render_workspace_tabs(
    ui: &mut Ui,
    tabs: &mut WorkspaceTabsState,
    viewport: &mut TableViewport,
    engine: &mut Engine,
    controller: &SimulatedController,
    left_sidebar: &LeftSidebarState,
    placed_count: usize,
    auto_job_active: bool,
    logs: &mut Vec<String>,
) -> Option<WorkspaceCommand> {
    let mut out_cmd = None;

    // Top Tab Strip matching OpenPnP
    ui.horizontal_wrapped(|ui| {
        for tab in WorkspaceTab::ALL {
            let active = tabs.active_tab == tab;
            let text = if active {
                RichText::new(tab.title()).strong().color(ACCENT_CYAN)
            } else {
                RichText::new(tab.title())
            };
            if ui.selectable_label(active, text).clicked() {
                tabs.active_tab = tab;
            }
        }
    });
    ui.separator();

    match tabs.active_tab {
        WorkspaceTab::Job => {
            out_cmd = render_job_tab(
                ui,
                tabs,
                viewport,
                engine,
                controller,
                placed_count,
                auto_job_active,
            );
        }
        WorkspaceTab::Table2D => {
            let canvas_ctx = CanvasRenderContext {
                project: engine.project(),
                head_pos: controller.position(),
                target_pos: controller.target_position(),
                is_moving: controller.is_moving(),
                vacuum_active: controller.is_vacuum_active(),
                placed_count,
            };
            if let Some(CanvasAction::FlyHeadTo { x_mm, y_mm, label }) =
                render_table_canvas(ui, viewport, &canvas_ctx)
            {
                out_cmd = Some(WorkspaceCommand::FlyHeadTo { x_mm, y_mm, label });
            }
        }
        WorkspaceTab::Boards => render_boards_tab(ui, engine, controller, logs),
        WorkspaceTab::Parts => render_parts_tab(ui, tabs, engine, logs),
        WorkspaceTab::Packages => render_packages_tab(ui, tabs, engine, logs),
        WorkspaceTab::Feeders => {
            out_cmd = render_feeders_tab(ui, tabs, engine, controller, logs);
        }
        WorkspaceTab::Vision => render_vision_tab(ui, left_sidebar),
        WorkspaceTab::MachineSetup => render_machine_setup_tab(ui, tabs),
        WorkspaceTab::Log => render_log_tab(ui, logs),
    }

    out_cmd
}

/// Capture the first pocket XY of `feeder_id` from the current top-camera head position,
/// applying `head_config.nozzle_to_camera_offset` so the nozzle lands on the viewed feature.
pub fn capture_feeder_start_from_camera(
    engine: &mut Engine,
    feeder_id: &str,
    camera_aligned_head_pos: Location,
) -> Result<Location, fastpnp_engine::EngineError> {
    let mut feeder = engine
        .project()
        .feeders
        .iter()
        .find(|f| f.id == feeder_id)
        .cloned()
        .ok_or_else(|| fastpnp_engine::EngineError::FeederNotFound(feeder_id.to_string()))?;

    let nozzle_loc = engine
        .project()
        .head_config
        .camera_to_nozzle(camera_aligned_head_pos);
    feeder.start_pos.x = nozzle_loc.x;
    feeder.start_pos.y = nozzle_loc.y;
    let updated_start = feeder.start_pos;
    engine.execute(Command::UpdateFeeder(feeder))?;
    Ok(updated_start)
}

fn render_job_tab(
    ui: &mut Ui,
    tabs: &mut WorkspaceTabsState,
    viewport: &mut TableViewport,
    engine: &mut Engine,
    controller: &SimulatedController,
    placed_count: usize,
    auto_job_active: bool,
) -> Option<WorkspaceCommand> {
    let mut cmd = None;

    // Job Control Toolbar (matching OpenPnP's Play / Step / Stop / + / Eye buttons)
    egui::Frame::NONE
        .fill(BG_PANEL)
        .stroke(stroke(1.0, BORDER_SUBTLE))
        .corner_radius(CornerRadius::same(4))
        .inner_margin(egui::Margin::symmetric(8, 5))
        .show(ui, |ui| {
            ui.horizontal(|ui| {
                ui.label(RichText::new("Job:").strong());
                if !auto_job_active {
                    let play_btn =
                        egui::Button::new(RichText::new("▶ Start").strong().color(ACCENT_EMERALD));
                    if ui
                        .add(play_btn)
                        .on_hover_text("Run animated Pick & Place job on table")
                        .clicked()
                    {
                        cmd = Some(WorkspaceCommand::StartAutoJob);
                    }
                } else if ui
                    .button(RichText::new("⏸ Pause").strong().color(COPPER_GOLD))
                    .clicked()
                {
                    cmd = Some(WorkspaceCommand::PauseJob);
                }

                if ui
                    .button("⏭ Step")
                    .on_hover_text("Pick & Place the next single component")
                    .clicked()
                {
                    cmd = Some(WorkspaceCommand::StepSinglePlacement);
                }

                if ui
                    .button("⏹ Reset")
                    .on_hover_text("Reset placed count and rewind feeders")
                    .clicked()
                {
                    cmd = Some(WorkspaceCommand::ResetJob);
                }

                ui.separator();

                if ui
                    .button(RichText::new("+ Reload Demo Board").color(ACCENT_CYAN))
                    .clicked()
                {
                    cmd = Some(WorkspaceCommand::LoadDemoProject);
                }

                ui.separator();
                ui.toggle_value(&mut tabs.show_2d_split_in_job, "👁 2D Table Preview");

                ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
                    let state_str = match &engine.project().job_state {
                        JobState::Idle => "IDLE",
                        JobState::Running => "RUNNING",
                        JobState::Paused => "PAUSED",
                        JobState::Completed => "COMPLETED",
                        JobState::Error(_) => "ERROR",
                    };
                    ui.label(
                        RichText::new(format!("State: {state_str}"))
                            .monospace()
                            .color(ACCENT_CYAN),
                    );
                });
            });
        });

    let avail_h = ui.available_height();
    let top_h = (avail_h * 0.48).max(170.0);

    // Top Split: Either 2D Digital Twin Table OR Boards summary table (like OpenPnP)
    ui.allocate_ui(egui::vec2(ui.available_width(), top_h), |ui| {
        if tabs.show_2d_split_in_job {
            let canvas_ctx = CanvasRenderContext {
                project: engine.project(),
                head_pos: controller.position(),
                target_pos: controller.target_position(),
                is_moving: controller.is_moving(),
                vacuum_active: controller.is_vacuum_active(),
                placed_count,
            };
            if let Some(CanvasAction::FlyHeadTo { x_mm, y_mm, label }) =
                render_table_canvas(ui, viewport, &canvas_ctx)
            {
                cmd = Some(WorkspaceCommand::FlyHeadTo { x_mm, y_mm, label });
            }
        } else {
            let b = &engine.project().board;
            TableBuilder::new(ui)
                .striped(true)
                .cell_layout(egui::Layout::left_to_right(egui::Align::Center))
                .column(Column::initial(180.0))
                .column(Column::initial(90.0))
                .column(Column::initial(90.0))
                .column(Column::initial(90.0))
                .column(Column::remainder())
                .header(22.0, |mut header| {
                    header.col(|ui| {
                        ui.strong("Board Name");
                    });
                    header.col(|ui| {
                        ui.strong("Origin X");
                    });
                    header.col(|ui| {
                        ui.strong("Origin Y");
                    });
                    header.col(|ui| {
                        ui.strong("Rotation");
                    });
                    header.col(|ui| {
                        ui.strong("Placements");
                    });
                })
                .body(|mut body| {
                    body.row(22.0, |mut row| {
                        row.col(|ui| {
                            ui.label(&b.name);
                        });
                        row.col(|ui| {
                            ui.monospace(format!("{:.3}", b.origin.x.0));
                        });
                        row.col(|ui| {
                            ui.monospace(format!("{:.3}", b.origin.y.0));
                        });
                        row.col(|ui| {
                            ui.monospace(format!("{:.1}°", b.origin.rotation.0));
                        });
                        row.col(|ui| {
                            ui.label(format!("{} parts", b.placements.len()));
                        });
                    });
                });
        }
    });

    ui.separator();

    // Bottom Split: OpenPnP Placements Header + Search Filter + Striped Placements Table
    ui.horizontal(|ui| {
        ui.label(RichText::new("Placements").strong());
        ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
            ui.add(
                egui::TextEdit::singleline(&mut tabs.placement_search)
                    .hint_text("Search Ref or Package...")
                    .desired_width(210.0),
            );
            ui.label(RichText::new("Search:").color(TEXT_MUTED));
        });
    });

    let query = tabs.placement_search.trim().to_ascii_lowercase();
    let project = engine.project().clone();
    let filtered: Vec<(usize, fastpnp_engine::Placement)> = project
        .board
        .placements
        .iter()
        .enumerate()
        .filter(|(_, p)| {
            query.is_empty()
                || p.designator.to_ascii_lowercase().contains(&query)
                || p.package.to_ascii_lowercase().contains(&query)
        })
        .map(|(i, p)| (i, p.clone()))
        .collect();

    let mut toggle_enabled: Option<(String, bool)> = None;

    TableBuilder::new(ui)
        .striped(true)
        .resizable(true)
        .vscroll(true)
        .cell_layout(egui::Layout::left_to_right(egui::Align::Center))
        .column(Column::initial(36.0))
        .column(Column::initial(64.0))
        .column(Column::initial(105.0))
        .column(Column::initial(78.0))
        .column(Column::initial(78.0))
        .column(Column::initial(68.0))
        .column(Column::initial(105.0))
        .column(Column::initial(90.0))
        .column(Column::remainder())
        .header(22.0, |mut header| {
            for col_name in [
                "On", "ID (Ref)", "Package", "Board X", "Board Y", "Rot (°)", "Feeder", "Status",
                "Action",
            ] {
                header.col(|ui| {
                    ui.strong(col_name);
                });
            }
        })
        .body(|mut body| {
            for (orig_idx, placement) in &filtered {
                let feeder_id = project
                    .feeders
                    .iter()
                    .find(|f| {
                        f.part_id == placement.package
                            || project
                                .parts
                                .iter()
                                .any(|pt| pt.id == f.part_id && pt.package_id == placement.package)
                    })
                    .map(|f| f.id.as_str());
                let is_placed = *orig_idx < placed_count;
                let is_selected =
                    viewport.selected_designator.as_deref() == Some(placement.designator.as_str());

                body.row(22.0, |mut row| {
                    row.col(|ui| {
                        let mut en = placement.enabled;
                        if ui.checkbox(&mut en, "").changed() {
                            toggle_enabled = Some((placement.designator.clone(), en));
                        }
                    });
                    row.col(|ui| {
                        let lbl = RichText::new(&placement.designator).monospace();
                        if ui.selectable_label(is_selected, lbl).clicked() {
                            viewport.selected_designator = Some(placement.designator.clone());
                        }
                    });
                    row.col(|ui| {
                        ui.label(&placement.package);
                    });
                    row.col(|ui| {
                        ui.monospace(format!("{:.3}", placement.location.x.0));
                    });
                    row.col(|ui| {
                        ui.monospace(format!("{:.3}", placement.location.y.0));
                    });
                    row.col(|ui| {
                        ui.monospace(format!("{:.1}", placement.location.rotation.0));
                    });
                    row.col(|ui| match feeder_id {
                        Some(fid) => {
                            ui.label(RichText::new(fid).color(ACCENT_CYAN));
                        }
                        None => {
                            ui.label(RichText::new("Unassigned").color(COPPER_GOLD));
                        }
                    });
                    row.col(|ui| {
                        if !placement.enabled {
                            ui.label(RichText::new("Skipped").color(TEXT_MUTED));
                        } else if is_placed {
                            ui.label(RichText::new("Placed").color(ACCENT_EMERALD));
                        } else {
                            ui.label(RichText::new("Pending").color(TEXT_MUTED));
                        }
                    });
                    row.col(|ui| {
                        if ui
                            .small_button("Fly To")
                            .on_hover_text("Move simulated head over this component")
                            .clicked()
                        {
                            viewport.selected_designator = Some(placement.designator.clone());
                            let m_loc = board_to_machine(project.board.origin, placement.location);
                            cmd = Some(WorkspaceCommand::FlyHeadTo {
                                x_mm: m_loc.x.0,
                                y_mm: m_loc.y.0,
                                label: placement.designator.clone(),
                            });
                        }
                    });
                });
            }
        });

    if let Some((designator, enabled)) = toggle_enabled {
        let _ = engine.execute(Command::SetPlacementEnabled {
            designator,
            enabled,
        });
    }

    cmd
}

fn render_boards_tab(
    ui: &mut Ui,
    engine: &mut Engine,
    controller: &SimulatedController,
    logs: &mut Vec<String>,
) {
    let mut origin = engine.project().board.origin;
    let mut changed = false;

    ui.heading("Board Origin & Alignment");
    ui.add_space(4.0);
    ui.horizontal(|ui| {
        ui.label("Origin X (mm):");
        changed |= ui
            .add(egui::DragValue::new(&mut origin.x.0).speed(0.5))
            .changed();
        ui.label("Origin Y (mm):");
        changed |= ui
            .add(egui::DragValue::new(&mut origin.y.0).speed(0.5))
            .changed();
        ui.label("Rotation (°):");
        changed |= ui
            .add(egui::DragValue::new(&mut origin.rotation.0).speed(0.5))
            .changed();

        if ui
            .button("Capture Current Head XY as Board Origin")
            .clicked()
        {
            let pos = controller.position();
            origin.x = pos.x;
            origin.y = pos.y;
            changed = true;
        }
    });

    if changed {
        if let Err(e) = engine.execute(Command::SetBoardOrigin(origin)) {
            logs.push(format!("SetBoardOrigin error: {e}"));
        } else {
            logs.push(format!(
                "Updated Board Origin to X:{:.2} Y:{:.2} Rot:{:.1}°",
                origin.x.0, origin.y.0, origin.rotation.0
            ));
        }
    }

    ui.separator();
    ui.label(
        RichText::new(format!(
            "Fiducials on board '{}': {}",
            engine.project().board.name,
            engine.project().board.fiducials.len()
        ))
        .strong(),
    );
    for fid in &engine.project().board.fiducials {
        ui.monospace(format!(
            "  • {}  ->  Board X: {:.2} mm, Y: {:.2} mm",
            fid.id, fid.location.x.0, fid.location.y.0
        ));
    }
}

fn render_library_error_banner(ui: &mut Ui, err_slot: &mut Option<String>) {
    let Some(msg) = err_slot.clone() else {
        return;
    };
    egui::Frame::NONE
        .fill(Color32::from_rgba_unmultiplied(127, 29, 29, 90))
        .stroke(stroke(1.0_f32, RETICLE_RED))
        .corner_radius(CornerRadius::same(4))
        .inner_margin(egui::Margin::symmetric(8, 5))
        .show(ui, |ui| {
            ui.horizontal(|ui| {
                ui.label(
                    RichText::new(format!("Error: {msg}")).color(Color32::from_rgb(254, 202, 202)),
                );
                ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
                    if ui.small_button("Dismiss").clicked() {
                        *err_slot = None;
                    }
                });
            });
        });
    ui.add_space(4.0);
}

fn render_packages_tab(
    ui: &mut Ui,
    tabs: &mut WorkspaceTabsState,
    engine: &mut Engine,
    logs: &mut Vec<String>,
) {
    render_library_error_banner(ui, &mut tabs.library_error);

    ui.horizontal(|ui| {
        ui.label("ID:");
        ui.add(egui::TextEdit::singleline(&mut tabs.new_pkg_id).desired_width(95.0));
        ui.label("W (mm):");
        ui.add(
            egui::DragValue::new(&mut tabs.new_pkg_w)
                .speed(0.1)
                .range(0.1..=50.0),
        );
        ui.label("H (mm):");
        ui.add(
            egui::DragValue::new(&mut tabs.new_pkg_h)
                .speed(0.1)
                .range(0.1..=50.0),
        );
        ui.label("T (mm):");
        ui.add(
            egui::DragValue::new(&mut tabs.new_pkg_thickness)
                .speed(0.05)
                .range(0.05..=25.0),
        );
        if ui.button("+ Add Package").clicked() {
            let pkg = Package {
                id: tabs.new_pkg_id.trim().to_string(),
                width_mm: Mm(tabs.new_pkg_w),
                height_mm: Mm(tabs.new_pkg_h),
                thickness_mm: Mm(tabs.new_pkg_thickness),
                pick_vacuum_level: 0.65,
            };
            match engine.execute(Command::AddPackage(pkg)) {
                Ok(()) => {
                    tabs.library_error = None;
                    logs.push(format!("Added package '{}'", tabs.new_pkg_id));
                }
                Err(e) => {
                    let msg = e.to_string();
                    tabs.library_error = Some(msg.clone());
                    logs.push(format!("AddPackage error: {msg}"));
                }
            }
        }
    });
    ui.separator();

    let packages = engine.project().packages.clone();
    let mut updated_pkg: Option<Package> = None;
    let mut remove_id = None;
    TableBuilder::new(ui)
        .striped(true)
        .column(Column::initial(140.0))
        .column(Column::initial(95.0))
        .column(Column::initial(95.0))
        .column(Column::initial(95.0))
        .column(Column::initial(85.0))
        .column(Column::remainder())
        .header(22.0, |mut h| {
            for title in [
                "Package ID",
                "Width (mm)",
                "Height (mm)",
                "Thickness",
                "Vacuum",
                "",
            ] {
                h.col(|ui| {
                    ui.strong(title);
                });
            }
        })
        .body(|mut body| {
            for pkg in packages {
                body.row(24.0, |mut row| {
                    row.col(|ui| {
                        ui.monospace(&pkg.id);
                    });
                    let mut edited = pkg.clone();
                    let mut changed = false;
                    row.col(|ui| {
                        changed |= ui
                            .add(
                                egui::DragValue::new(&mut edited.width_mm.0)
                                    .speed(0.05)
                                    .range(0.1..=100.0),
                            )
                            .changed();
                    });
                    row.col(|ui| {
                        changed |= ui
                            .add(
                                egui::DragValue::new(&mut edited.height_mm.0)
                                    .speed(0.05)
                                    .range(0.1..=100.0),
                            )
                            .changed();
                    });
                    row.col(|ui| {
                        changed |= ui
                            .add(
                                egui::DragValue::new(&mut edited.thickness_mm.0)
                                    .speed(0.05)
                                    .range(0.05..=25.0),
                            )
                            .changed();
                    });
                    row.col(|ui| {
                        changed |= ui
                            .add(
                                egui::DragValue::new(&mut edited.pick_vacuum_level)
                                    .speed(0.02)
                                    .range(0.0..=1.0),
                            )
                            .changed();
                    });
                    if changed {
                        updated_pkg = Some(edited);
                    }
                    row.col(|ui| {
                        if ui.small_button("Delete").clicked() {
                            remove_id = Some(pkg.id.clone());
                        }
                    });
                });
            }
        });

    if let Some(pkg) = updated_pkg {
        let id = pkg.id.clone();
        match engine.execute(Command::UpdatePackage(pkg)) {
            Ok(()) => tabs.library_error = None,
            Err(e) => {
                let msg = e.to_string();
                tabs.library_error = Some(msg.clone());
                logs.push(format!("UpdatePackage '{id}' error: {msg}"));
            }
        }
    }
    if let Some(id) = remove_id {
        if let Err(e) = engine.execute(Command::RemovePackage { id: id.clone() }) {
            let msg = e.to_string();
            tabs.library_error = Some(msg.clone());
            logs.push(format!("Cannot remove package '{id}': {msg}"));
        } else {
            tabs.library_error = None;
            logs.push(format!("Removed package '{id}'"));
        }
    }
}

fn render_parts_tab(
    ui: &mut Ui,
    tabs: &mut WorkspaceTabsState,
    engine: &mut Engine,
    logs: &mut Vec<String>,
) {
    render_library_error_banner(ui, &mut tabs.library_error);

    let package_ids: Vec<String> = engine
        .project()
        .packages
        .iter()
        .map(|p| p.id.clone())
        .collect();

    ui.horizontal(|ui| {
        ui.label("Part ID:");
        ui.add(egui::TextEdit::singleline(&mut tabs.new_part_id).desired_width(120.0));
        ui.label("Value:");
        ui.add(egui::TextEdit::singleline(&mut tabs.new_part_val).desired_width(80.0));
        ui.label("Package:");
        if package_ids.is_empty() {
            ui.add(egui::TextEdit::singleline(&mut tabs.new_part_pkg).desired_width(90.0));
        } else {
            egui::ComboBox::from_id_salt("new_part_pkg_combo")
                .selected_text(&tabs.new_part_pkg)
                .width(105.0)
                .show_ui(ui, |ui| {
                    for pid in &package_ids {
                        ui.selectable_value(&mut tabs.new_part_pkg, pid.clone(), pid);
                    }
                });
        }
        ui.label("H (mm):");
        ui.add(
            egui::DragValue::new(&mut tabs.new_part_height)
                .speed(0.05)
                .range(0.05..=25.0),
        );
        if ui.button("+ Add Part").clicked() {
            let part = Part {
                id: tabs.new_part_id.trim().to_string(),
                value: tabs.new_part_val.trim().to_string(),
                package_id: tabs.new_part_pkg.trim().to_string(),
                height_mm: Mm(tabs.new_part_height),
            };
            match engine.execute(Command::AddPart(part)) {
                Ok(()) => {
                    tabs.library_error = None;
                    logs.push(format!("Added part '{}'", tabs.new_part_id));
                }
                Err(e) => {
                    let msg = e.to_string();
                    tabs.library_error = Some(msg.clone());
                    logs.push(format!("AddPart error: {msg}"));
                }
            }
        }
    });
    ui.separator();

    let parts = engine.project().parts.clone();
    let mut updated_part: Option<Part> = None;
    let mut remove_id = None;
    TableBuilder::new(ui)
        .striped(true)
        .column(Column::initial(155.0))
        .column(Column::initial(110.0))
        .column(Column::initial(130.0))
        .column(Column::initial(85.0))
        .column(Column::remainder())
        .header(22.0, |mut h| {
            for title in ["Part ID", "Value", "Package ID", "Height (mm)", ""] {
                h.col(|ui| {
                    ui.strong(title);
                });
            }
        })
        .body(|mut body| {
            for part in parts {
                body.row(24.0, |mut row| {
                    row.col(|ui| {
                        ui.monospace(&part.id);
                    });
                    let mut edited = part.clone();
                    let mut changed = false;
                    row.col(|ui| {
                        changed |= ui
                            .add(egui::TextEdit::singleline(&mut edited.value).desired_width(95.0))
                            .changed();
                    });
                    row.col(|ui| {
                        let combo_id = format!("part_pkg_combo_{}", part.id);
                        egui::ComboBox::from_id_salt(combo_id)
                            .selected_text(&edited.package_id)
                            .width(115.0)
                            .show_ui(ui, |ui| {
                                for pid in &package_ids {
                                    if ui
                                        .selectable_value(&mut edited.package_id, pid.clone(), pid)
                                        .changed()
                                    {
                                        changed = true;
                                    }
                                }
                            });
                    });
                    row.col(|ui| {
                        changed |= ui
                            .add(
                                egui::DragValue::new(&mut edited.height_mm.0)
                                    .speed(0.05)
                                    .range(0.05..=25.0),
                            )
                            .changed();
                    });
                    if changed {
                        updated_part = Some(edited);
                    }
                    row.col(|ui| {
                        if ui.small_button("Delete").clicked() {
                            remove_id = Some(part.id.clone());
                        }
                    });
                });
            }
        });

    if let Some(part) = updated_part {
        let id = part.id.clone();
        match engine.execute(Command::UpdatePart(part)) {
            Ok(()) => tabs.library_error = None,
            Err(e) => {
                let msg = e.to_string();
                tabs.library_error = Some(msg.clone());
                logs.push(format!("UpdatePart '{id}' error: {msg}"));
            }
        }
    }
    if let Some(id) = remove_id {
        if let Err(e) = engine.execute(Command::RemovePart { id: id.clone() }) {
            let msg = e.to_string();
            tabs.library_error = Some(msg.clone());
            logs.push(format!("Cannot remove part '{id}': {msg}"));
        } else {
            tabs.library_error = None;
            logs.push(format!("Removed part '{id}'"));
        }
    }
}

fn render_feeders_tab(
    ui: &mut Ui,
    tabs: &mut WorkspaceTabsState,
    engine: &mut Engine,
    controller: &SimulatedController,
    logs: &mut Vec<String>,
) -> Option<WorkspaceCommand> {
    let mut out_cmd = None;
    let head = controller.position();

    render_library_error_banner(ui, &mut tabs.library_error);

    let mut head_cfg = engine.project().head_config;
    let mut head_cfg_changed = false;
    ui.horizontal(|ui| {
        ui.label(RichText::new("Camera -> Nozzle Offset:").strong());
        ui.label("dX (mm):");
        head_cfg_changed |= ui
            .add(
                egui::DragValue::new(&mut head_cfg.nozzle_to_camera_offset.x.0)
                    .speed(0.1)
                    .range(-100.0..=100.0),
            )
            .changed();
        ui.label("dY (mm):");
        head_cfg_changed |= ui
            .add(
                egui::DragValue::new(&mut head_cfg.nozzle_to_camera_offset.y.0)
                    .speed(0.1)
                    .range(-100.0..=100.0),
            )
            .changed();
        ui.label(
            RichText::new("Applied automatically on 'Capture from Camera'")
                .small()
                .color(TEXT_MUTED),
        );
    });
    if head_cfg_changed {
        let _ = engine.execute(Command::SetHeadConfig(head_cfg));
    }

    let part_ids: Vec<String> = engine
        .project()
        .parts
        .iter()
        .map(|p| p.id.clone())
        .collect();

    ui.horizontal(|ui| {
        ui.label("Feeder ID:");
        ui.add(egui::TextEdit::singleline(&mut tabs.new_feeder_id).desired_width(55.0));
        ui.label("Part:");
        if part_ids.is_empty() {
            ui.add(egui::TextEdit::singleline(&mut tabs.new_feeder_part).desired_width(120.0));
        } else {
            egui::ComboBox::from_id_salt("new_feeder_part_combo")
                .selected_text(&tabs.new_feeder_part)
                .width(130.0)
                .show_ui(ui, |ui| {
                    for pid in &part_ids {
                        ui.selectable_value(&mut tabs.new_feeder_part, pid.clone(), pid);
                    }
                });
        }
        ui.label("Pitch:");
        ui.add(
            egui::DragValue::new(&mut tabs.new_feeder_pitch)
                .speed(0.5)
                .range(1.0..=32.0),
        );
        ui.label("Dir°:");
        ui.add(
            egui::DragValue::new(&mut tabs.new_feeder_dir)
                .speed(5.0)
                .range(-180.0..=360.0),
        );
        if ui
            .button("+ Add Feeder (Capture from Camera)")
            .on_hover_text("Create a strip feeder using current head XY + nozzle_to_camera_offset")
            .clicked()
        {
            let nozzle_start = head_cfg.camera_to_nozzle(Location {
                x: head.x,
                y: head.y,
                z: Mm(-1.5),
                rotation: Deg(0.0),
            });
            let feeder = StripFeeder {
                id: tabs.new_feeder_id.trim().to_string(),
                part_id: tabs.new_feeder_part.trim().to_string(),
                start_pos: nozzle_start,
                pitch_mm: Mm(tabs.new_feeder_pitch),
                direction_deg: Deg(tabs.new_feeder_dir),
                current_index: 0,
            };
            match engine.execute(Command::AddFeeder(feeder)) {
                Ok(()) => {
                    tabs.library_error = None;
                    logs.push(format!(
                        "Added feeder '{}' from camera XY -> nozzle X:{:.2} Y:{:.2}",
                        tabs.new_feeder_id, nozzle_start.x.0, nozzle_start.y.0
                    ));
                }
                Err(e) => {
                    let msg = e.to_string();
                    tabs.library_error = Some(msg.clone());
                    logs.push(format!("AddFeeder error: {msg}"));
                }
            }
        }
    });
    ui.separator();

    let feeders = engine.project().feeders.clone();
    let mut updated_feeder: Option<StripFeeder> = None;
    let mut capture_feeder_id: Option<String> = None;
    let mut advance_feeder_id: Option<String> = None;
    let mut reset_feeder_id: Option<String> = None;
    let mut removed_feeder: Option<String> = None;

    TableBuilder::new(ui)
        .striped(true)
        .resizable(true)
        .column(Column::initial(55.0))
        .column(Column::initial(135.0))
        .column(Column::initial(72.0))
        .column(Column::initial(72.0))
        .column(Column::initial(64.0))
        .column(Column::initial(62.0))
        .column(Column::initial(54.0))
        .column(Column::remainder())
        .header(22.0, |mut h| {
            for title in [
                "ID", "Part ID", "Start X", "Start Y", "Pitch", "Dir°", "Idx", "Actions",
            ] {
                h.col(|ui| {
                    ui.strong(title);
                });
            }
        })
        .body(|mut body| {
            for feeder in feeders {
                body.row(24.0, |mut row| {
                    row.col(|ui| {
                        ui.monospace(&feeder.id);
                    });
                    let mut edited = feeder.clone();
                    let mut changed = false;
                    row.col(|ui| {
                        let combo_id = format!("feeder_part_combo_{}", feeder.id);
                        egui::ComboBox::from_id_salt(combo_id)
                            .selected_text(&edited.part_id)
                            .width(120.0)
                            .show_ui(ui, |ui| {
                                for pid in &part_ids {
                                    if ui
                                        .selectable_value(&mut edited.part_id, pid.clone(), pid)
                                        .changed()
                                    {
                                        changed = true;
                                    }
                                }
                            });
                    });
                    row.col(|ui| {
                        changed |= ui
                            .add(egui::DragValue::new(&mut edited.start_pos.x.0).speed(0.2))
                            .changed();
                    });
                    row.col(|ui| {
                        changed |= ui
                            .add(egui::DragValue::new(&mut edited.start_pos.y.0).speed(0.2))
                            .changed();
                    });
                    row.col(|ui| {
                        changed |= ui
                            .add(
                                egui::DragValue::new(&mut edited.pitch_mm.0)
                                    .speed(0.5)
                                    .range(1.0..=32.0),
                            )
                            .changed();
                    });
                    row.col(|ui| {
                        changed |= ui
                            .add(
                                egui::DragValue::new(&mut edited.direction_deg.0)
                                    .speed(1.0)
                                    .range(-180.0..=360.0),
                            )
                            .changed();
                    });
                    if changed {
                        updated_feeder = Some(edited);
                    }
                    row.col(|ui| {
                        ui.monospace(format!("{}", feeder.current_index));
                    });
                    row.col(|ui| {
                        if ui
                            .small_button("Capture from Camera")
                            .on_hover_text(
                                "Set feeder start_pos from current head XY + camera offset",
                            )
                            .clicked()
                        {
                            capture_feeder_id = Some(feeder.id.clone());
                        }
                        if ui
                            .small_button("Test Pick")
                            .on_hover_text("Move nozzle to active pocket and run test vacuum pick")
                            .clicked()
                        {
                            out_cmd = Some(WorkspaceCommand::TestPickFeeder {
                                feeder_id: feeder.id.clone(),
                            });
                        }
                        if ui.small_button("Fly To").clicked() {
                            let pick = feeder.pick_location();
                            out_cmd = Some(WorkspaceCommand::FlyHeadTo {
                                x_mm: pick.x.0,
                                y_mm: pick.y.0,
                                label: format!("Feeder {}", feeder.id),
                            });
                        }
                        if ui.small_button("+1").clicked() {
                            advance_feeder_id = Some(feeder.id.clone());
                        }
                        if ui.small_button("Reset").clicked() {
                            reset_feeder_id = Some(feeder.id.clone());
                        }
                        if ui.small_button("Delete").clicked() {
                            removed_feeder = Some(feeder.id.clone());
                        }
                    });
                });
            }
        });

    if let Some(f) = updated_feeder {
        let id = f.id.clone();
        match engine.execute(Command::UpdateFeeder(f)) {
            Ok(()) => tabs.library_error = None,
            Err(e) => {
                let msg = e.to_string();
                tabs.library_error = Some(msg.clone());
                logs.push(format!("UpdateFeeder '{id}' error: {msg}"));
            }
        }
    }
    if let Some(fid) = capture_feeder_id {
        match capture_feeder_start_from_camera(engine, &fid, head) {
            Ok(pos) => {
                tabs.library_error = None;
                logs.push(format!(
                    "Captured feeder '{fid}' start_pos from camera -> X:{:.2} Y:{:.2}",
                    pos.x.0, pos.y.0
                ));
            }
            Err(e) => {
                let msg = e.to_string();
                tabs.library_error = Some(msg.clone());
                logs.push(format!("Capture feeder '{fid}' error: {msg}"));
            }
        }
    }
    if let Some(id) = advance_feeder_id {
        let _ = engine.execute(Command::AdvanceFeeder { id });
    }
    if let Some(id) = reset_feeder_id {
        let _ = engine.execute(Command::ResetFeeder { id });
    }
    if let Some(id) = removed_feeder {
        if let Err(e) = engine.execute(Command::RemoveFeeder { id: id.clone() }) {
            let msg = e.to_string();
            tabs.library_error = Some(msg.clone());
            logs.push(format!("RemoveFeeder '{id}' error: {msg}"));
        } else {
            tabs.library_error = None;
        }
    }

    out_cmd
}

fn render_vision_tab(ui: &mut Ui, left_sidebar: &LeftSidebarState) {
    ui.heading("Optical Vision Pipeline (Live Telemetry)");
    ui.add_space(6.0);
    ui.label("• Top Camera tracks board fiducials, placements, and strip feeder pockets using HeadConfig::nozzle_to_camera_offset.");
    ui.label("• Bottom Camera displays nozzle-held SMD component body silhouette whenever Vacuum is active.");
    ui.label("• Toggle camera channels, ring lights, and Vision overlay in the Cameras toolbar on the left.");
    ui.separator();

    ui.strong("Top Camera — Circular Fiducial Detection");
    match &left_sidebar.last_fiducial {
        Some(det) => {
            let mm_str = match det.offset_mm(14.0) {
                Ok(pt) => format!("dX: {:+.3} mm, dY: {:+.3} mm", pt.x.0, pt.y.0),
                Err(_) => "n/a".to_string(),
            };
            ui.monospace(format!(
                "  • Center: ({:.2}, {:.2}) px  |  Offset: ({:+.2}, {:+.2}) px  |  {}  |  r = {:.1} px",
                det.center_x_px,
                det.center_y_px,
                det.offset_x_px,
                det.offset_y_px,
                mm_str,
                det.radius_px
            ));
        }
        None => {
            ui.label(
                RichText::new("  • No circular fiducial detected in current Top camera frame.")
                    .color(TEXT_MUTED),
            );
        }
    }

    ui.add_space(6.0);
    ui.strong("Bottom Camera — Part Alignment");
    match &left_sidebar.last_part_alignment {
        Some(align) => {
            let mm_str = match align.offset_mm(14.0) {
                Ok(pt) => format!("dX: {:+.3} mm, dY: {:+.3} mm", pt.x.0, pt.y.0),
                Err(_) => "n/a".to_string(),
            };
            ui.monospace(format!(
                "  • Center: ({:.2}, {:.2}) px  |  {}  |  Angle: {:+.2}°  |  Box: {:.1} x {:.1} px",
                align.center_x_px,
                align.center_y_px,
                mm_str,
                align.rotation.0,
                align.major_length_px,
                align.minor_width_px
            ));
        }
        None => {
            ui.label(
                RichText::new(
                    "  • No component detected on nozzle in current Bottom camera frame.",
                )
                .color(TEXT_MUTED),
            );
        }
    }
}

fn render_machine_setup_tab(ui: &mut Ui, tabs: &mut WorkspaceTabsState) {
    ui.heading("Hardware Driver & Serial Ports");
    ui.add_space(6.0);
    ui.label(
        "Active Driver: Built-in Smooth Interpolated Simulator (fastpnp-hal::SimulatedController)",
    );
    ui.label("G-code Serial Driver: Available via fastpnp-hal::GcodeController (Smoothieware / Marlin / Klipper)");
    ui.add_space(8.0);
    ui.horizontal(|ui| {
        if ui.button("Rescan Serial Ports").clicked() {
            tabs.detected_ports = list_serial_ports().unwrap_or_default();
        }
        ui.label(format!("Detected ports: {}", tabs.detected_ports.len()));
    });
    for p in &tabs.detected_ports {
        ui.monospace(format!("  • {p}"));
    }
}

fn render_log_tab(ui: &mut Ui, logs: &mut Vec<String>) {
    ui.horizontal(|ui| {
        ui.strong(format!("Events ({})", logs.len()));
        if ui.button("Clear Log").clicked() {
            logs.clear();
        }
    });
    ui.separator();
    egui::ScrollArea::vertical()
        .stick_to_bottom(true)
        .show(ui, |ui| {
            for line in logs.iter() {
                ui.monospace(line);
            }
        });
}
