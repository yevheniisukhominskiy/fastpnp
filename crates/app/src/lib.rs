//! Application shell and modernized OpenPnP-inspired `egui` desktop UI for FastPnP.
//!
//! Connects `fastpnp-engine`, `fastpnp-storage`, and `fastpnp-hal` into an interactive
//! graphical controller while routing all project mutations exclusively through
//! [`fastpnp_engine::Command`].

pub mod canvas;
pub mod left_panel;
pub mod theme;
pub mod workspace_tabs;

use canvas::{board_to_machine, TableViewport};
use egui::{Color32, CornerRadius, RichText};
use fastpnp_engine::{Command, Engine, Fiducial, JobState, Package, StripFeeder};
use fastpnp_hal::{Actuator, CameraChannel, Light, MotionController, SimulatedController};
use fastpnp_storage::{import_kicad_pos, load_project, save_project, StorageError};
use fastpnp_units::{Deg, Location, Mm};
use left_panel::{render_left_sidebar, LeftSidebarState};
use std::path::{Path, PathBuf};
use std::time::Duration;
use theme::{
    apply_industrial_dark_theme, stroke, ACCENT_CYAN, ACCENT_EMERALD, BG_PANEL, BORDER_SUBTLE,
    TELEMETRY_BG, TEXT_MUTED,
};
use workspace_tabs::{render_workspace_tabs, WorkspaceCommand, WorkspaceTab, WorkspaceTabsState};

/// Headless / CLI application container pairing an [`Engine`] with a [`SimulatedController`].
#[derive(Debug, Default)]
pub struct FastPnpApp {
    /// Authoritative project state and command history.
    pub engine: Engine,
    /// Simulated hardware controller.
    pub controller: SimulatedController,
}

/// Sub-stage of an animated real-time Pick & Place cycle for one placement.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum AnimatedJobStage {
    FlyToFeeder,
    PickAtFeeder,
    FlyOverBottomCamera,
    FlyToBoardPad,
    PlaceOnBoard,
}

/// Graphical desktop application implementing [`eframe::App`].
pub struct FastPnpDesktopApp {
    /// Authoritative engine owning project state and undo/redo stack.
    pub engine: Engine,
    /// Real-time interpolated simulated motion, vacuum, and light controller.
    pub controller: SimulatedController,
    /// Left sidebar state (cameras, textures, jog step & speed).
    pub left_sidebar: LeftSidebarState,
    /// Right workspace tab & form state.
    pub tabs: WorkspaceTabsState,
    /// Interactive 2D table pan/zoom state.
    pub viewport: TableViewport,
    /// Index of the next placement to assemble (`0..placements.len()`).
    pub placed_count: usize,
    /// True when continuous auto-assembly is running.
    pub auto_job_running: bool,
    /// True when executing a single-step placement cycle.
    step_once_active: bool,
    /// Current micro-stage of the active placement animation.
    active_stage: Option<AnimatedJobStage>,
    /// Default file path used for Save/Load Project JSON actions.
    pub project_path: PathBuf,
    /// Chronological operator & command log.
    pub logs: Vec<String>,
}

impl Default for FastPnpDesktopApp {
    fn default() -> Self {
        let mut app = Self {
            engine: Engine::new("FastPnP Demo Assembly"),
            controller: SimulatedController::new(),
            left_sidebar: LeftSidebarState::default(),
            tabs: WorkspaceTabsState::default(),
            viewport: TableViewport::default(),
            placed_count: 0,
            auto_job_running: false,
            step_once_active: false,
            active_stage: None,
            project_path: PathBuf::from("fastpnp-project.json"),
            logs: Vec::new(),
        };
        app.init_demo_workspace();
        app
    }
}

impl FastPnpDesktopApp {
    /// Construct and style the desktop application for `eframe`.
    pub fn new(cc: &eframe::CreationContext<'_>) -> Self {
        apply_industrial_dark_theme(&cc.egui_ctx);
        Self::default()
    }

    /// Save the active project deterministically to `path` in JSON format.
    pub fn save_project_file(&mut self, path: &Path) -> Result<(), StorageError> {
        save_project(path, self.engine.project())?;
        self.logs
            .push(format!("Saved project to {}", path.display()));
        Ok(())
    }

    /// Load a JSON project from `path` into the authoritative [`Engine`].
    pub fn load_project_file(&mut self, path: &Path) -> Result<(), StorageError> {
        let loaded = load_project(path)?;
        self.engine = Engine::from_project(loaded);
        self.placed_count = self.engine.project().current_job_index;
        self.auto_job_running = false;
        self.step_once_active = false;
        self.active_stage = None;
        self.tabs.library_error = None;
        self.logs
            .push(format!("Loaded project from {}", path.display()));
        Ok(())
    }

    /// Populate a realistic demo PCB, packages, parts, fiducials, and strip feeders.
    pub fn init_demo_workspace(&mut self) {
        self.engine = Engine::new("Demo_MCU_Sensor_Board");
        self.placed_count = 0;
        self.auto_job_running = false;
        self.step_once_active = false;
        self.active_stage = None;

        let _ = self.controller.home();
        let _ = self.controller.set_vacuum(false);
        let _ = self.controller.set_brightness(CameraChannel::Top, 220);
        let _ = self.controller.set_enabled(CameraChannel::Top, true);
        let _ = self.controller.set_brightness(CameraChannel::Bottom, 200);
        let _ = self.controller.set_enabled(CameraChannel::Bottom, true);

        let demo_pos = "\
## Unit = mm, Angle = deg.
# Ref   Val     Package   PosX    PosY    Rot    Side
R1      10k     R_0603    12.0    14.0    0.0    top
R2      10k     R_0603    12.0    22.0    0.0    top
R3      4.7k    R_0603    24.0    14.0    90.0   top
C1      100nF   C_0603    24.0    26.0    0.0    top
C2      100nF   C_0603    38.0    26.0    180.0  top
U1      ATtiny  SOIC_8    36.0    15.0    90.0   top
D1      GREEN   LED_0603  52.0    18.0    270.0  top
D2      GREEN   LED_0603  52.0    26.0    270.0  top
";
        if let Err(e) = import_kicad_pos(&mut self.engine, demo_pos) {
            self.logs.push(format!("Demo .pos import error: {e}"));
        }

        // Refine package dimensions so 2D footprints look realistic on the PCB.
        for (id, w, h, t) in [
            ("R_0603", 1.6, 0.85, 0.45),
            ("C_0603", 1.6, 0.85, 0.80),
            ("SOIC_8", 4.9, 3.9, 1.50),
            ("LED_0603", 1.6, 0.85, 0.65),
        ] {
            let _ = self.engine.execute(Command::UpdatePackage(Package {
                id: id.to_string(),
                width_mm: Mm(w),
                height_mm: Mm(h),
                thickness_mm: Mm(t),
                pick_vacuum_level: 0.7,
            }));
        }

        // Place board at machine (55, 35) mm
        let _ = self.engine.execute(Command::SetBoardOrigin(Location {
            x: Mm(55.0),
            y: Mm(35.0),
            z: Mm(0.0),
            rotation: Deg(0.0),
        }));

        for (fid_id, fx, fy) in [("FID1", 4.0, 4.0), ("FID2", 58.0, 32.0)] {
            let _ = self.engine.execute(Command::AddFiducial(Fiducial {
                id: fid_id.to_string(),
                location: Location {
                    x: Mm(fx),
                    y: Mm(fy),
                    z: Mm(0.0),
                    rotation: Deg(0.0),
                },
            }));
        }

        // Configure 4 vertical strip feeders along the left side of the machine bed
        for (fid, part_id, fx, pitch) in [
            ("F1", "R_0603::10k", 12.0, 4.0),
            ("F2", "C_0603::100nF", 22.0, 4.0),
            ("F3", "SOIC_8::ATtiny", 33.0, 8.0),
            ("F4", "LED_0603::GREEN", 43.0, 4.0),
        ] {
            let _ = self.engine.execute(Command::AddFeeder(StripFeeder {
                id: fid.to_string(),
                part_id: part_id.to_string(),
                start_pos: Location {
                    x: Mm(fx),
                    y: Mm(25.0),
                    z: Mm(-1.5),
                    rotation: Deg(0.0),
                },
                pitch_mm: Mm(pitch),
                direction_deg: Deg(90.0),
                current_index: 0,
            }));
        }

        // Start with clean undo history after seeding demo fixtures
        self.engine.clear_history();
        self.viewport.fit_default_bed();
        self.logs.push(
            "Loaded Demo_MCU_Sensor_Board (8 placements, 2 fiducials, 4 strip feeders)".to_string(),
        );
    }

    /// Drive the non-blocking real-time Pick & Place animation whenever the simulator finishes a move.
    fn tick_animated_job(&mut self) {
        if (!self.auto_job_running && !self.step_once_active) || self.controller.is_busy() {
            return;
        }

        let total = self.engine.project().board.placements.len();
        if self.placed_count >= total {
            self.auto_job_running = false;
            self.step_once_active = false;
            self.active_stage = None;
            let _ = self
                .engine
                .execute(Command::SetJobState(JobState::Completed));
            self.logs
                .push("Job completed — all components placed!".to_string());
            return;
        }

        let Some(placement) = self
            .engine
            .project()
            .board
            .placements
            .get(self.placed_count)
            .cloned()
        else {
            return;
        };

        if !placement.enabled {
            self.placed_count += 1;
            self.active_stage = None;
            self.logs.push(format!(
                "Skipped disabled placement {}",
                placement.designator
            ));
            return;
        }

        let matched_feeder = self
            .engine
            .project()
            .feeders
            .iter()
            .find(|f| {
                f.part_id == placement.package
                    || self
                        .engine
                        .project()
                        .parts
                        .iter()
                        .any(|pt| pt.id == f.part_id && pt.package_id == placement.package)
            })
            .cloned();

        let Some(mut feeder) = matched_feeder else {
            let msg = format!(
                "Missing feeder for {} ({})",
                placement.designator, placement.package
            );
            self.logs.push(format!("JOB PAUSED: {msg}"));
            let _ = self
                .engine
                .execute(Command::SetJobState(JobState::Error(msg)));
            self.auto_job_running = false;
            self.step_once_active = false;
            self.active_stage = None;
            return;
        };

        let speed = self.left_sidebar.effective_speed_mm_s();
        let safe_z = Mm(self.left_sidebar.safe_z_mm);

        if !self.controller.is_homed() {
            let _ = self.controller.home();
        }

        let stage = self.active_stage.unwrap_or(AnimatedJobStage::FlyToFeeder);
        match stage {
            AnimatedJobStage::FlyToFeeder => {
                self.viewport.selected_designator = Some(placement.designator.clone());
                let rad = feeder.direction_deg.0.to_radians();
                let dist = (feeder.current_index as f64) * feeder.pitch_mm.0;
                let pick_xy = Location {
                    x: Mm(feeder.start_pos.x.0 + dist * rad.cos()),
                    y: Mm(feeder.start_pos.y.0 + dist * rad.sin()),
                    z: safe_z,
                    rotation: feeder.start_pos.rotation,
                };
                let _ = self.controller.move_to(pick_xy, speed);
                self.active_stage = Some(AnimatedJobStage::PickAtFeeder);
            }
            AnimatedJobStage::PickAtFeeder => {
                let _ = self.controller.set_vacuum(true);
                let _ = self.controller.dwell(Duration::from_millis(160));
                feeder.current_index += 1;
                let fid = feeder.id.clone();
                let _ = self.engine.execute(Command::UpdateFeeder(feeder));
                self.logs.push(format!(
                    "Picked {} ({}) from {}",
                    placement.designator, placement.package, fid
                ));
                self.active_stage = Some(AnimatedJobStage::FlyOverBottomCamera);
            }
            AnimatedJobStage::FlyOverBottomCamera => {
                // Fly over stationary bottom-vision camera at (32, 12) mm
                let cam_pit = Location {
                    x: Mm(32.0),
                    y: Mm(12.0),
                    z: safe_z,
                    rotation: Deg(0.0),
                };
                let _ = self.controller.move_to(cam_pit, speed);
                let _ = self.controller.dwell(Duration::from_millis(120));
                self.active_stage = Some(AnimatedJobStage::FlyToBoardPad);
            }
            AnimatedJobStage::FlyToBoardPad => {
                let target_pad =
                    board_to_machine(self.engine.project().board.origin, placement.location);
                let _ = self.controller.move_to(
                    Location {
                        z: safe_z,
                        ..target_pad
                    },
                    speed,
                );
                self.active_stage = Some(AnimatedJobStage::PlaceOnBoard);
            }
            AnimatedJobStage::PlaceOnBoard => {
                let _ = self.controller.set_vacuum(false);
                let _ = self.controller.dwell(Duration::from_millis(120));
                self.placed_count += 1;
                self.active_stage = None;
                self.logs.push(format!(
                    "Placed {} on board ({}/{})",
                    placement.designator, self.placed_count, total
                ));
                if self.step_once_active {
                    self.step_once_active = false;
                    if self.placed_count < total {
                        let _ = self.engine.execute(Command::SetJobState(JobState::Paused));
                    } else {
                        let _ = self
                            .engine
                            .execute(Command::SetJobState(JobState::Completed));
                    }
                }
            }
        }
    }

    /// Move the simulated nozzle over the active pocket of `feeder_id` and run a test pick.
    pub fn test_pick_feeder(&mut self, feeder_id: &str) {
        let Some(feeder) = self
            .engine
            .project()
            .feeders
            .iter()
            .find(|f| f.id == feeder_id)
            .cloned()
        else {
            self.logs
                .push(format!("Test Pick error: feeder '{feeder_id}' not found"));
            return;
        };

        if !self.controller.is_homed() {
            let _ = self.controller.home();
        }
        let mut pick_pos = feeder.pick_location();
        pick_pos.z = Mm(pick_pos.z.0 + self.engine.project().head_config.pick_z_offset.0);
        let speed = self.left_sidebar.effective_speed_mm_s();

        if let Err(err) = self.controller.move_to(pick_pos, speed) {
            self.logs.push(format!("Test Pick move error: {err}"));
            return;
        }
        let _ = self.controller.pick_with_dwell();
        let _ = self.controller.set_vacuum(false);
        self.logs.push(format!(
            "Test Pick on feeder '{}' pocket #{} (X:{:.2} Y:{:.2} Z:{:.2})",
            feeder.id, feeder.current_index, pick_pos.x.0, pick_pos.y.0, pick_pos.z.0
        ));
    }

    fn handle_workspace_command(&mut self, cmd: WorkspaceCommand) {
        match cmd {
            WorkspaceCommand::StartAutoJob => {
                if self.placed_count >= self.engine.project().board.placements.len() {
                    self.placed_count = 0;
                }
                self.auto_job_running = true;
                self.step_once_active = false;
                let _ = self.engine.execute(Command::SetJobState(JobState::Running));
                self.logs
                    .push("Started automated Pick & Place job".to_string());
            }
            WorkspaceCommand::StepSinglePlacement => {
                self.auto_job_running = false;
                self.step_once_active = true;
                let _ = self.engine.execute(Command::SetJobState(JobState::Running));
            }
            WorkspaceCommand::PauseJob => {
                self.auto_job_running = false;
                self.step_once_active = false;
                let _ = self.engine.execute(Command::SetJobState(JobState::Paused));
                self.logs.push("Job paused".to_string());
            }
            WorkspaceCommand::ResetJob => {
                self.auto_job_running = false;
                self.step_once_active = false;
                self.active_stage = None;
                self.placed_count = 0;
                let _ = self.controller.set_vacuum(false);
                let feeders = self.engine.project().feeders.clone();
                for mut f in feeders {
                    f.current_index = 0;
                    let _ = self.engine.execute(Command::UpdateFeeder(f));
                }
                let _ = self.engine.execute(Command::SetJobState(JobState::Idle));
                self.logs
                    .push("Reset job & rewound strip feeders to pocket 0".to_string());
            }
            WorkspaceCommand::LoadDemoProject => {
                self.init_demo_workspace();
            }
            WorkspaceCommand::FlyHeadTo { x_mm, y_mm, label } => {
                if !self.controller.is_homed() {
                    let _ = self.controller.home();
                }
                let cur = self.controller.position();
                let target = Location {
                    x: Mm(x_mm),
                    y: Mm(y_mm),
                    z: Mm(self.left_sidebar.safe_z_mm),
                    rotation: cur.rotation,
                };
                if let Err(e) = self
                    .controller
                    .move_to(target, self.left_sidebar.effective_speed_mm_s())
                {
                    self.logs.push(format!("Move error: {e}"));
                } else {
                    self.logs
                        .push(format!("Moving head to {label} (X:{x_mm:.2} Y:{y_mm:.2})"));
                }
            }
            WorkspaceCommand::TestPickFeeder { feeder_id } => {
                self.test_pick_feeder(&feeder_id);
            }
        }
    }

    fn render_top_menu_bar(&mut self, ui: &mut egui::Ui) {
        egui::menu::bar(ui, |ui| {
            ui.label(RichText::new("FastPnP").strong().color(ACCENT_CYAN));
            ui.separator();

            ui.menu_button("File", |ui| {
                if ui.button("Save Project JSON").clicked() {
                    let path = self.project_path.clone();
                    if let Err(err) = self.save_project_file(&path) {
                        let msg = err.to_string();
                        self.tabs.library_error = Some(msg.clone());
                        self.logs.push(format!("Save error: {msg}"));
                    }
                    ui.close_menu();
                }
                if ui.button("Load Project JSON").clicked() {
                    let path = self.project_path.clone();
                    if let Err(err) = self.load_project_file(&path) {
                        let msg = err.to_string();
                        self.tabs.library_error = Some(msg.clone());
                        self.logs.push(format!("Load error: {msg}"));
                    }
                    ui.close_menu();
                }
                ui.separator();
                if ui.button("Load Demo SMT Project").clicked() {
                    self.init_demo_workspace();
                    ui.close_menu();
                }
                if ui.button("New Empty Project").clicked() {
                    self.engine = Engine::new("Untitled_Project");
                    self.placed_count = 0;
                    self.auto_job_running = false;
                    self.active_stage = None;
                    self.logs.push("Created empty project".to_string());
                    ui.close_menu();
                }
            });

            ui.menu_button("Edit", |ui| {
                let undo_btn = egui::Button::new(format!("Undo ({})", self.engine.undo_len()));
                if ui.add_enabled(self.engine.can_undo(), undo_btn).clicked() {
                    let _ = self.engine.execute(Command::Undo);
                    self.logs.push("Undo executed".to_string());
                    ui.close_menu();
                }
                let redo_btn = egui::Button::new(format!("Redo ({})", self.engine.redo_len()));
                if ui.add_enabled(self.engine.can_redo(), redo_btn).clicked() {
                    let _ = self.engine.execute(Command::Redo);
                    self.logs.push("Redo executed".to_string());
                    ui.close_menu();
                }
            });

            ui.menu_button("View", |ui| {
                if ui.button("Fit 2D Machine Bed").clicked() {
                    self.viewport.fit_default_bed();
                    ui.close_menu();
                }
                if ui.button("Open Full 2D Table Tab").clicked() {
                    self.tabs.active_tab = WorkspaceTab::Table2D;
                    ui.close_menu();
                }
            });

            ui.menu_button("Job", |ui| {
                if ui.button("▶ Start Automated Job").clicked() {
                    self.handle_workspace_command(WorkspaceCommand::StartAutoJob);
                    ui.close_menu();
                }
                if ui.button("⏭ Step Single Component").clicked() {
                    self.handle_workspace_command(WorkspaceCommand::StepSinglePlacement);
                    ui.close_menu();
                }
                if ui.button("⏹ Reset Job").clicked() {
                    self.handle_workspace_command(WorkspaceCommand::ResetJob);
                    ui.close_menu();
                }
            });

            ui.menu_button("Machine", |ui| {
                if ui.button("Home All Axes (G28)").clicked() {
                    let _ = self.controller.home();
                    self.logs.push("Machine homed to (0, 0, 0, 0)".to_string());
                    ui.close_menu();
                }
                let vac = self.controller.is_vacuum_active();
                if ui
                    .button(if vac {
                        "Disable Vacuum"
                    } else {
                        "Enable Vacuum"
                    })
                    .clicked()
                {
                    let _ = self.controller.set_vacuum(!vac);
                    ui.close_menu();
                }
            });

            // Quick Undo/Redo shortcuts right on the menu bar
            ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
                if ui
                    .add_enabled(self.engine.can_redo(), egui::Button::new("↷ Redo"))
                    .clicked()
                {
                    let _ = self.engine.execute(Command::Redo);
                }
                if ui
                    .add_enabled(self.engine.can_undo(), egui::Button::new("↶ Undo"))
                    .clicked()
                {
                    let _ = self.engine.execute(Command::Undo);
                }
            });
        });
    }

    fn render_bottom_status_bar(&self, ui: &mut egui::Ui) {
        let total = self.engine.project().board.placements.len();
        let progress = if total > 0 {
            (self.placed_count as f32 / total as f32).clamp(0.0, 1.0)
        } else {
            0.0
        };
        let pos = self.controller.position();

        ui.horizontal(|ui| {
            let status_color = if self.controller.is_homed() {
                ACCENT_EMERALD
            } else {
                TEXT_MUTED
            };
            ui.label(
                RichText::new(if self.controller.is_homed() {
                    "● SIMULATOR ARMED"
                } else {
                    "○ UNHOMED"
                })
                .monospace()
                .size(11.5)
                .color(status_color),
            );
            ui.separator();

            let vac = self.controller.is_vacuum_active();
            ui.label(
                RichText::new(if vac { "VAC: ON" } else { "VAC: OFF" })
                    .monospace()
                    .size(11.5)
                    .color(if vac { ACCENT_CYAN } else { TEXT_MUTED }),
            );

            if let Some(last_log) = self.logs.last() {
                ui.separator();
                ui.label(RichText::new(last_log).small().color(TEXT_MUTED));
            }

            // Right-aligned OpenPnP Placed counter + Progress bar + Emerald DRO Coordinates
            ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
                egui::Frame::NONE
                    .fill(TELEMETRY_BG)
                    .stroke(stroke(1.0, ACCENT_EMERALD))
                    .corner_radius(CornerRadius::same(4))
                    .inner_margin(egui::Margin::symmetric(10, 3))
                    .show(ui, |ui| {
                        ui.label(
                            RichText::new(format!(
                                "X:{:8.3}   Y:{:8.3}   Z:{:7.3}   C:{:7.3}",
                                pos.x.0, pos.y.0, pos.z.0, pos.rotation.0
                            ))
                            .monospace()
                            .strong()
                            .color(Color32::from_rgb(187, 247, 208)),
                        );
                    });

                ui.add_sized(
                    [115.0, 16.0],
                    egui::ProgressBar::new(progress).text(format!("{:.0}%", progress * 100.0)),
                );

                ui.label(
                    RichText::new(format!("Placed: {} / {}", self.placed_count, total))
                        .small()
                        .color(TEXT_MUTED),
                );
            });
        });
    }
}

impl eframe::App for FastPnpDesktopApp {
    fn update(&mut self, ctx: &egui::Context, _frame: &mut eframe::Frame) {
        // Advance real-time motion interpolation & drive animated job state machine
        self.controller.advance_wall_clock();
        self.tick_animated_job();

        if self.controller.is_busy() || self.auto_job_running || self.step_once_active {
            ctx.request_repaint_after(Duration::from_millis(16));
        }

        // Global Ctrl+Z / Ctrl+Y shortcuts
        let do_undo = ctx.input_mut(|i| i.consume_key(egui::Modifiers::COMMAND, egui::Key::Z));
        let do_redo = ctx.input_mut(|i| i.consume_key(egui::Modifiers::COMMAND, egui::Key::Y));
        if do_undo && self.engine.can_undo() {
            let _ = self.engine.execute(Command::Undo);
        }
        if do_redo && self.engine.can_redo() {
            let _ = self.engine.execute(Command::Redo);
        }

        egui::TopBottomPanel::top("fastpnp_top_menubar")
            .exact_height(28.0)
            .show(ctx, |ui| {
                self.render_top_menu_bar(ui);
            });

        egui::TopBottomPanel::bottom("fastpnp_bottom_statusbar")
            .exact_height(28.0)
            .frame(
                egui::Frame::NONE
                    .fill(BG_PANEL)
                    .stroke(stroke(1.0, BORDER_SUBTLE))
                    .inner_margin(egui::Margin::symmetric(10, 4)),
            )
            .show(ctx, |ui| {
                self.render_bottom_status_bar(ui);
            });

        egui::SidePanel::left("fastpnp_left_openpnp_panel")
            .default_width(338.0)
            .width_range(305.0..=440.0)
            .resizable(true)
            .show(ctx, |ui| {
                render_left_sidebar(
                    ui,
                    &mut self.left_sidebar,
                    &mut self.engine,
                    &mut self.controller,
                    &mut self.logs,
                );
            });

        egui::CentralPanel::default().show(ctx, |ui| {
            if let Some(cmd) = render_workspace_tabs(
                ui,
                &mut self.tabs,
                &mut self.viewport,
                &mut self.engine,
                &self.controller,
                &self.left_sidebar,
                self.placed_count,
                self.auto_job_running,
                &mut self.logs,
            ) {
                self.handle_workspace_command(cmd);
            }
        });
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn demo_workspace_initializes_and_runs_animated_placement_step() {
        let mut app = FastPnpDesktopApp::default();
        assert_eq!(app.engine.project().board.placements.len(), 8);
        assert_eq!(app.engine.project().feeders.len(), 4);
        assert_eq!(app.engine.project().board.fiducials.len(), 2);
        assert!(app.controller.is_homed());

        // Trigger a single-component animated Pick & Place step and advance simulated time
        app.handle_workspace_command(WorkspaceCommand::StepSinglePlacement);
        for _ in 0..8 {
            app.tick_animated_job();
            app.controller.tick(Duration::from_secs(5));
        }

        assert_eq!(app.placed_count, 1);
        assert_eq!(app.engine.project().feeders[0].current_index, 1);
        assert!(!app.controller.is_vacuum_active());
    }

    #[test]
    fn package_part_editor_commands_in_use_error_and_save_load_roundtrip() {
        let mut app = FastPnpDesktopApp::default();

        // 1. Add a new Package and Part through Engine commands
        let new_pkg = Package {
            id: "QFN_16".to_string(),
            width_mm: Mm(3.0),
            height_mm: Mm(3.0),
            thickness_mm: Mm(0.8),
            pick_vacuum_level: 0.75,
        };
        assert!(app.engine.execute(Command::AddPackage(new_pkg)).is_ok());

        let new_part = fastpnp_engine::Part {
            id: "QFN_16::SENSOR".to_string(),
            value: "IMU".to_string(),
            package_id: "QFN_16".to_string(),
            height_mm: Mm(0.8),
        };
        assert!(app.engine.execute(Command::AddPart(new_part)).is_ok());

        // 2. Attempting to remove referenced Package returns explicit PackageInUse error
        let del_err = app.engine.execute(Command::RemovePackage {
            id: "QFN_16".to_string(),
        });
        assert!(matches!(
            del_err,
            Err(fastpnp_engine::EngineError::PackageInUse(_, _))
        ));

        // 3. Save & reload via FastPnpDesktopApp preserves the newly created Package and Part
        let mut path = std::env::temp_dir();
        path.push("fastpnp_desktop_pkg_part_roundtrip.json");
        assert!(app.save_project_file(&path).is_ok());

        app.engine = Engine::new("cleared");
        assert!(app.load_project_file(&path).is_ok());
        let _ = std::fs::remove_file(&path);

        assert!(app
            .engine
            .project()
            .packages
            .iter()
            .any(|p| p.id == "QFN_16"));
        assert!(app
            .engine
            .project()
            .parts
            .iter()
            .any(|p| p.id == "QFN_16::SENSOR"));
    }

    #[test]
    fn strip_feeder_capture_from_camera_and_test_pick_apply_offset() {
        let mut app = FastPnpDesktopApp::default();

        // Set known nozzle_to_camera_offset (30.0, -10.0) mm
        let mut cfg = app.engine.project().head_config;
        cfg.nozzle_to_camera_offset = fastpnp_units::Point2D {
            x: Mm(30.0),
            y: Mm(-10.0),
        };
        assert!(app.engine.execute(Command::SetHeadConfig(cfg)).is_ok());

        // Camera aligned at head (15.0, 40.0) -> nozzle start_pos becomes (45.0, 30.0)
        let cam_head_pos = Location {
            x: Mm(15.0),
            y: Mm(40.0),
            z: Mm(5.0),
            rotation: Deg(0.0),
        };
        let captured =
            workspace_tabs::capture_feeder_start_from_camera(&mut app.engine, "F1", cam_head_pos);
        assert!(captured.is_ok());
        if let Ok(pos) = captured {
            assert_eq!(pos.x, Mm(45.0));
            assert_eq!(pos.y, Mm(30.0));
        }

        // Inline update of pitch_mm immediately updates project state
        let mut f1 = app.engine.project().feeders[0].clone();
        f1.pitch_mm = Mm(8.0);
        assert!(app.engine.execute(Command::UpdateFeeder(f1)).is_ok());
        assert_eq!(app.engine.project().feeders[0].pitch_mm, Mm(8.0));

        // Test Pick moves head target to feeder F1 pocket 0 (45.0, 30.0)
        app.test_pick_feeder("F1");
        assert_eq!(app.controller.target_position().x, Mm(45.0));
        assert_eq!(app.controller.target_position().y, Mm(30.0));
    }
}
