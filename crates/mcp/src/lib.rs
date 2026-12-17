//! MCP (Model Context Protocol) adapter for FastPnP.
//!
//! Exposes `fastpnp-engine` commands, `fastpnp-storage` importers, and `fastpnp-hal`
//! controls as structured JSON tools so AI agents share the exact same command pipeline
//! as the GUI and CLI.

use fastpnp_engine::{Command, Engine, JobState, Package, Part, StripFeeder};
use fastpnp_hal::{Actuator, HalError, MotionController};
use fastpnp_storage::{import_kicad_pos, StorageError};
use fastpnp_units::{Deg, Location, Mm};
use serde::{Deserialize, Serialize};
use serde_json::{json, Value};
use std::time::Duration;
use thiserror::Error;

pub mod stdio;

/// Errors returned by MCP tool dispatch.
#[derive(Debug, Error)]
pub enum McpError {
    /// Requested MCP tool name is not registered.
    #[error("unknown tool: '{0}'")]
    UnknownTool(String),
    /// Invalid or missing JSON parameters for a tool call.
    #[error("invalid parameters: {0}")]
    InvalidParams(String),
    /// Underlying engine command failed.
    #[error("engine error: {0}")]
    Engine(#[from] fastpnp_engine::EngineError),
    /// Underlying storage or importer operation failed.
    #[error("storage error: {0}")]
    Storage(#[from] StorageError),
    /// Underlying hardware / simulator operation failed.
    #[error("hardware error: {0}")]
    Hal(#[from] HalError),
    /// Job execution failed (e.g. no feeder configured for a required placement).
    #[error("job execution error: {0}")]
    Job(String),
}

impl McpError {
    /// Stable machine-readable error code string for JSON responses.
    pub fn code(&self) -> &'static str {
        match self {
            Self::UnknownTool(_) => "unknown_tool",
            Self::InvalidParams(_) => "invalid_params",
            Self::Engine(_) => "engine_error",
            Self::Storage(_) => "storage_error",
            Self::Hal(_) => "hal_error",
            Self::Job(_) => "job_error",
        }
    }
}

/// Metadata describing an exposed MCP tool.
#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
pub struct McpToolInfo {
    /// Tool identifier passed to [`dispatch_tool`].
    pub name: String,
    /// Concise description of the tool's behavior.
    pub description: String,
}

/// Summary of the current project state returned to an MCP client.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct ProjectSummary {
    /// Project name.
    pub name: String,
    /// Number of registered packages.
    pub package_count: usize,
    /// Number of registered parts.
    pub part_count: usize,
    /// Number of configured strip feeders.
    pub feeder_count: usize,
    /// Number of component placements on the board.
    pub placement_count: usize,
    /// Current job execution state.
    pub job_state: JobState,
    /// Whether `undo` is currently available.
    pub can_undo: bool,
    /// Whether `redo` is currently available.
    pub can_redo: bool,
}

#[derive(Debug, Deserialize)]
struct ImportPosParams {
    content: String,
}

#[derive(Debug, Deserialize)]
struct MoveToParams {
    location: Location,
    #[serde(default = "default_speed_mm_s")]
    speed_mm_s: f64,
}

#[derive(Debug, Deserialize)]
struct RunJobParams {
    #[serde(default = "default_speed_mm_s")]
    speed_mm_s: f64,
    #[serde(default = "default_safe_z_mm")]
    safe_z_mm: f64,
    #[serde(default = "default_dwell_ms")]
    dwell_ms: u64,
}

impl Default for RunJobParams {
    fn default() -> Self {
        Self {
            speed_mm_s: default_speed_mm_s(),
            safe_z_mm: default_safe_z_mm(),
            dwell_ms: default_dwell_ms(),
        }
    }
}

fn default_speed_mm_s() -> f64 {
    100.0
}

fn default_safe_z_mm() -> f64 {
    5.0
}

fn default_dwell_ms() -> u64 {
    50
}

/// Inspect the current project state without mutating history.
pub fn get_project_summary(engine: &Engine) -> ProjectSummary {
    let project = engine.project();
    ProjectSummary {
        name: project.name.clone(),
        package_count: project.packages.len(),
        part_count: project.parts.len(),
        feeder_count: project.feeders.len(),
        placement_count: project.board.placements.len(),
        job_state: project.job_state.clone(),
        can_undo: engine.can_undo(),
        can_redo: engine.can_redo(),
    }
}

/// List all registered MCP tools exposed by FastPnP.
pub fn list_tools() -> Vec<McpToolInfo> {
    vec![
        McpToolInfo {
            name: "get_project_summary".to_string(),
            description: "Inspect project counts, job state, and undo/redo availability"
                .to_string(),
        },
        McpToolInfo {
            name: "get_machine_status".to_string(),
            description: "Inspect current machine position, vacuum state, and job state"
                .to_string(),
        },
        McpToolInfo {
            name: "list_feeders".to_string(),
            description: "List all configured strip feeders and their pocket indices".to_string(),
        },
        McpToolInfo {
            name: "add_package".to_string(),
            description: "Register a new Package definition via Engine command".to_string(),
        },
        McpToolInfo {
            name: "add_part".to_string(),
            description: "Register a new Part definition via Engine command".to_string(),
        },
        McpToolInfo {
            name: "add_feeder".to_string(),
            description: "Register a new StripFeeder via Engine command".to_string(),
        },
        McpToolInfo {
            name: "import_pos".to_string(),
            description: "Import KiCad .pos or CSV placement text into the active board"
                .to_string(),
        },
        McpToolInfo {
            name: "home".to_string(),
            description: "Home all machine axes".to_string(),
        },
        McpToolInfo {
            name: "move_to".to_string(),
            description: "Move the head to a target Location at speed_mm_s".to_string(),
        },
        McpToolInfo {
            name: "run_job".to_string(),
            description: "Execute Pick & Place cycle for all placements on the active board"
                .to_string(),
        },
        McpToolInfo {
            name: "undo".to_string(),
            description: "Undo the most recent Engine command".to_string(),
        },
        McpToolInfo {
            name: "redo".to_string(),
            description: "Redo the most recently undone Engine command".to_string(),
        },
    ]
}

/// Dispatch an MCP tool call against `engine` and `controller`, returning a JSON payload.
///
/// Every project mutation is routed exclusively through [`fastpnp_engine::Command`].
pub fn dispatch_tool<C>(
    engine: &mut Engine,
    controller: &mut C,
    tool_name: &str,
    params: Value,
) -> Result<Value, McpError>
where
    C: MotionController + Actuator,
{
    match tool_name {
        "get_project_summary" => {
            let summary = get_project_summary(engine);
            let pos = controller.position();
            let vacuum = controller.is_vacuum_active();
            Ok(json!({
                "project": summary,
                "machine": {
                    "position": pos,
                    "vacuum_active": vacuum,
                }
            }))
        }
        "get_machine_status" => Ok(json!({
            "position": controller.position(),
            "vacuum_active": controller.is_vacuum_active(),
            "job_state": engine.project().job_state,
            "placement_count": engine.project().board.placements.len(),
        })),
        "list_feeders" => serde_json::to_value(&engine.project().feeders)
            .map_err(|e| McpError::InvalidParams(e.to_string())),
        "add_package" => {
            let pkg: Package = serde_json::from_value(params)
                .map_err(|e| McpError::InvalidParams(e.to_string()))?;
            let id = pkg.id.clone();
            engine.execute(Command::AddPackage(pkg))?;
            Ok(json!({ "added_package": id }))
        }
        "add_part" => {
            let part: Part = serde_json::from_value(params)
                .map_err(|e| McpError::InvalidParams(e.to_string()))?;
            let id = part.id.clone();
            engine.execute(Command::AddPart(part))?;
            Ok(json!({ "added_part": id }))
        }
        "add_feeder" => {
            let feeder: StripFeeder = serde_json::from_value(params)
                .map_err(|e| McpError::InvalidParams(e.to_string()))?;
            let id = feeder.id.clone();
            engine.execute(Command::AddFeeder(feeder))?;
            Ok(json!({ "added_feeder": id }))
        }
        "import_pos" => {
            let req: ImportPosParams = serde_json::from_value(params)
                .map_err(|e| McpError::InvalidParams(e.to_string()))?;
            let imported = import_kicad_pos(engine, &req.content)?;
            Ok(json!({ "imported_placements": imported }))
        }
        "home" => {
            controller.home()?;
            Ok(json!({ "position": controller.position() }))
        }
        "move_to" => {
            let req: MoveToParams = serde_json::from_value(params)
                .map_err(|e| McpError::InvalidParams(e.to_string()))?;
            controller.move_to(req.location, req.speed_mm_s)?;
            Ok(json!({ "target": req.location, "current_position": controller.position() }))
        }
        "run_job" => {
            let req: RunJobParams = if params.is_null() {
                RunJobParams::default()
            } else {
                serde_json::from_value(params)
                    .map_err(|e| McpError::InvalidParams(e.to_string()))?
            };
            let placed = execute_job(engine, controller, &req)?;
            Ok(json!({
                "placed_count": placed,
                "job_state": engine.project().job_state,
            }))
        }
        "undo" => {
            engine.execute(Command::Undo)?;
            Ok(json!({ "undone": true }))
        }
        "redo" => {
            engine.execute(Command::Redo)?;
            Ok(json!({ "redone": true }))
        }
        unknown => Err(McpError::UnknownTool(unknown.to_string())),
    }
}

/// Dispatch an MCP tool call and serialize both success and error states into a structured JSON envelope.
pub fn dispatch_tool_envelope<C>(
    engine: &mut Engine,
    controller: &mut C,
    tool_name: &str,
    params: Value,
) -> Value
where
    C: MotionController + Actuator,
{
    match dispatch_tool(engine, controller, tool_name, params) {
        Ok(result) => json!({
            "ok": true,
            "result": result,
        }),
        Err(err) => json!({
            "ok": false,
            "error": {
                "code": err.code(),
                "message": err.to_string(),
            }
        }),
    }
}

/// Run a synchronous Pick & Place loop for all placements on `engine.project().board`.
fn execute_job<C>(
    engine: &mut Engine,
    controller: &mut C,
    cfg: &RunJobParams,
) -> Result<usize, McpError>
where
    C: MotionController + Actuator,
{
    let placements = engine.project().board.placements.clone();
    let origin = engine.project().board.origin;
    let safe_z = Mm(cfg.safe_z_mm);
    let dwell = Duration::from_millis(cfg.dwell_ms);

    engine.execute(Command::SetJobState(JobState::Running))?;

    let mut placed_count = 0;
    for placement in placements {
        // Locate a feeder whose assigned part matches placement.package (by part_id or package_id).
        let matched_feeder = engine
            .project()
            .feeders
            .iter()
            .find(|f| {
                f.part_id == placement.package
                    || engine
                        .project()
                        .parts
                        .iter()
                        .any(|p| p.id == f.part_id && p.package_id == placement.package)
            })
            .cloned();

        let Some(mut feeder) = matched_feeder else {
            let msg = format!(
                "no feeder configured for placement '{}' (package '{}')",
                placement.designator, placement.package
            );
            let _ = engine.execute(Command::SetJobState(JobState::Error(msg.clone())));
            return Err(McpError::Job(msg));
        };

        let rad = feeder.direction_deg.0.to_radians();
        let offset_dist = (feeder.current_index as f64) * feeder.pitch_mm.0;
        let pick_pos = Location {
            x: Mm(feeder.start_pos.x.0 + offset_dist * rad.cos()),
            y: Mm(feeder.start_pos.y.0 + offset_dist * rad.sin()),
            z: feeder.start_pos.z,
            rotation: feeder.start_pos.rotation,
        };

        // Transform board-relative placement into machine coordinates using board origin & rotation.
        let board_rad = origin.rotation.0.to_radians();
        let bx = placement.location.x.0;
        let by = placement.location.y.0;
        let place_pos = Location {
            x: Mm(origin.x.0 + bx * board_rad.cos() - by * board_rad.sin()),
            y: Mm(origin.y.0 + bx * board_rad.sin() + by * board_rad.cos()),
            z: Mm(origin.z.0 + placement.location.z.0),
            rotation: Deg(origin.rotation.0 + placement.location.rotation.0),
        };

        // Pick sequence: Safe Z -> Feeder XY -> Pick Z -> Vacuum ON -> Dwell -> Safe Z
        let current = controller.position();
        controller.move_to(
            Location {
                z: safe_z,
                ..current
            },
            cfg.speed_mm_s,
        )?;
        controller.move_to(
            Location {
                z: safe_z,
                ..pick_pos
            },
            cfg.speed_mm_s,
        )?;
        controller.move_to(pick_pos, cfg.speed_mm_s)?;
        controller.set_vacuum(true)?;
        controller.dwell(dwell)?;
        controller.move_to(
            Location {
                z: safe_z,
                ..pick_pos
            },
            cfg.speed_mm_s,
        )?;

        // Advance feeder pocket index via authoritative Engine Command
        feeder.current_index += 1;
        engine.execute(Command::UpdateFeeder(feeder))?;

        // Place sequence: Place XY at Safe Z -> Place Z -> Vacuum OFF -> Dwell -> Safe Z
        controller.move_to(
            Location {
                z: safe_z,
                ..place_pos
            },
            cfg.speed_mm_s,
        )?;
        controller.move_to(place_pos, cfg.speed_mm_s)?;
        controller.set_vacuum(false)?;
        controller.dwell(dwell)?;
        controller.move_to(
            Location {
                z: safe_z,
                ..place_pos
            },
            cfg.speed_mm_s,
        )?;

        placed_count += 1;
    }

    engine.execute(Command::SetJobState(JobState::Completed))?;
    Ok(placed_count)
}

#[cfg(test)]
mod tests {
    use super::*;
    use fastpnp_hal::SimulatedController;

    #[test]
    fn end_to_end_mcp_dispatch_import_feeder_home_move_and_run_job() -> Result<(), McpError> {
        let mut engine = Engine::new("mcp-test");
        let mut sim = SimulatedController::new();

        assert!(list_tools().len() >= 9);

        // 1. Import KiCad .pos via MCP
        let pos_text = "\
## Unit = mm, Angle = deg.
# Ref Val Package PosX PosY Rot Side
R1 10k R_0603 10.0 20.0 90.0 top
R2 10k R_0603 15.0 20.0 0.0 top
";
        let import_res = dispatch_tool(
            &mut engine,
            &mut sim,
            "import_pos",
            json!({ "content": pos_text }),
        )?;
        assert_eq!(import_res["imported_placements"], 2);

        // 2. Add feeder for stubbed part `R_0603::10k`
        let _ = dispatch_tool(
            &mut engine,
            &mut sim,
            "add_feeder",
            json!({
                "id": "F1",
                "part_id": "R_0603::10k",
                "start_pos": { "x": 5.0, "y": 50.0, "z": -1.5, "rotation": 0.0 },
                "pitch_mm": 4.0,
                "direction_deg": 0.0,
                "current_index": 0
            }),
        )?;

        let feeders = dispatch_tool(&mut engine, &mut sim, "list_feeders", Value::Null)?;
        assert_eq!(feeders.as_array().map(Vec::len), Some(1));

        // 3. Running job before homing returns structured HAL error envelope
        let not_homed_env = dispatch_tool_envelope(&mut engine, &mut sim, "run_job", Value::Null);
        assert_eq!(not_homed_env["ok"], false);
        assert_eq!(not_homed_env["error"]["code"], "hal_error");

        // 4. Home and run full job
        let _ = dispatch_tool(&mut engine, &mut sim, "home", Value::Null)?;
        let _ = dispatch_tool(
            &mut engine,
            &mut sim,
            "move_to",
            json!({
                "location": { "x": 1.0, "y": 2.0, "z": 3.0, "rotation": 0.0 },
                "speed_mm_s": 100.0
            }),
        )?;

        let job_res = dispatch_tool(&mut engine, &mut sim, "run_job", Value::Null)?;
        assert_eq!(job_res["placed_count"], 2);
        assert_eq!(engine.project().job_state, JobState::Completed);
        // Feeder advanced twice via Engine Command
        assert_eq!(engine.project().feeders[0].current_index, 2);

        let summary = dispatch_tool(&mut engine, &mut sim, "get_project_summary", Value::Null)?;
        assert_eq!(summary["project"]["placement_count"], 2);
        assert_eq!(summary["project"]["feeder_count"], 1);

        // 5. Unknown tool returns structured error code
        let unknown_env = dispatch_tool_envelope(&mut engine, &mut sim, "nope", Value::Null);
        assert_eq!(unknown_env["ok"], false);
        assert_eq!(unknown_env["error"]["code"], "unknown_tool");

        Ok(())
    }
}
