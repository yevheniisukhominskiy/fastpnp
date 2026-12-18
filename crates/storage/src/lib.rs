//! Project persistence and file format adapters for FastPnP.

pub mod openpnp_xml;

pub use openpnp_xml::{import_openpnp_xml, OpenPnpImportReport};

use fastpnp_engine::ports::ProjectRepositoryPort;
use fastpnp_engine::{Command, Engine, Package, Part, Placement, Project, CURRENT_SCHEMA_VERSION};
use fastpnp_units::{Deg, Location, Mm};
use std::path::Path;
use thiserror::Error;

/// Errors returned by storage and import operations.
#[derive(Debug, Error)]
pub enum StorageError {
    /// Underlying filesystem error.
    #[error("I/O error: {0}")]
    Io(#[from] std::io::Error),
    /// JSON serialization or deserialization failure.
    #[error("JSON serialization error: {0}")]
    Json(#[from] serde_json::Error),
    /// Engine command rejected imported data.
    #[error("engine error: {0}")]
    Engine(#[from] fastpnp_engine::EngineError),
    /// Project file uses a schema version newer than (or incompatible with) this binary.
    #[error("unsupported project schema version {found} (supported: 1..={max_supported})")]
    UnsupportedVersion {
        /// Schema version found in the JSON document.
        found: u32,
        /// Highest schema version supported by this build.
        max_supported: u32,
    },
    /// OpenPnP XML parsing or semantic error.
    #[error("OpenPnP XML parse error: {0}")]
    XmlParse(String),
    /// Syntax or numeric error in a KiCad `.pos` / CSV file with 1-based line context.
    #[error("KiCad position parse error on line {line}: {message}")]
    PosParse {
        /// 1-based line number in the input text.
        line: usize,
        /// Human-readable description of the parse failure.
        message: String,
    },
}

/// Board side of an imported component placement.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum BoardSide {
    /// Top side of the PCB.
    Top,
    /// Bottom side of the PCB.
    Bottom,
}

/// Single parsed row from a KiCad `.pos` or CSV placement file.
#[derive(Debug, Clone, PartialEq)]
pub struct KicadPosRecord {
    /// Component reference designator (e.g. `"R1"`).
    pub designator: String,
    /// Electrical value string (e.g. `"10k"`).
    pub value: String,
    /// Footprint / package name (e.g. `"R_0603"`).
    pub package: String,
    /// Board-relative placement coordinates and rotation in millimeters/degrees.
    pub location: Location,
    /// Target PCB side (`Top` or `Bottom`).
    pub side: BoardSide,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum PosUnit {
    Mm,
    Mil,
    Inch,
}

impl PosUnit {
    fn to_mm(self, raw: f64) -> Mm {
        match self {
            Self::Mm => Mm(raw),
            Self::Mil => Mm(raw * 0.0254),
            Self::Inch => Mm(raw * 25.4),
        }
    }
}

/// Return a canonically ordered copy of `project` so serialization is deterministic
/// regardless of insertion order.
pub fn canonicalize_project(project: &Project) -> Project {
    let mut out = project.clone();
    if out.schema_version == 0 {
        out.schema_version = CURRENT_SCHEMA_VERSION;
    }
    out.packages.sort_by(|a, b| a.id.cmp(&b.id));
    out.parts.sort_by(|a, b| a.id.cmp(&b.id));
    out.feeders.sort_by(|a, b| a.id.cmp(&b.id));
    out.board.fiducials.sort_by(|a, b| a.id.cmp(&b.id));
    out.board
        .placements
        .sort_by(|a, b| a.designator.cmp(&b.designator));
    out
}

/// Encode a [`Project`] into a deterministic, Git-friendly pretty JSON string (with trailing newline).
pub fn encode_project_json(project: &Project) -> Result<String, StorageError> {
    if project.schema_version > CURRENT_SCHEMA_VERSION {
        return Err(StorageError::UnsupportedVersion {
            found: project.schema_version,
            max_supported: CURRENT_SCHEMA_VERSION,
        });
    }
    let canonical = canonicalize_project(project);
    let mut json = serde_json::to_string_pretty(&canonical)?;
    json.push('\n');
    Ok(json)
}

/// Decode and schema-check a [`Project`] from a JSON string.
///
/// Rejects incompatible future `schema_version` values with [`StorageError::UnsupportedVersion`]
/// before attempting full struct deserialization.
pub fn decode_project_json(data: &str) -> Result<Project, StorageError> {
    let raw: serde_json::Value = serde_json::from_str(data)?;
    if let Some(ver_val) = raw.get("schema_version") {
        if let Some(ver_u64) = ver_val.as_u64() {
            let found = u32::try_from(ver_u64).unwrap_or(u32::MAX);
            if found == 0 || found > CURRENT_SCHEMA_VERSION {
                return Err(StorageError::UnsupportedVersion {
                    found,
                    max_supported: CURRENT_SCHEMA_VERSION,
                });
            }
        }
    }
    let project: Project = serde_json::from_value(raw)?;
    Ok(project)
}

/// Save a project to a JSON file with deterministic sorting and formatting.
pub fn save_project(path: &Path, project: &Project) -> Result<(), StorageError> {
    let json = encode_project_json(project)?;
    std::fs::write(path, json)?;
    Ok(())
}

/// Load a project from a JSON file, verifying `schema_version` compatibility.
pub fn load_project(path: &Path) -> Result<Project, StorageError> {
    let data = std::fs::read_to_string(path)?;
    decode_project_json(&data)
}

/// Parse a KiCad `.pos` (ASCII) or CSV placement export into normalized [`KicadPosRecord`]s.
///
/// Supports `#` comments, `## Unit = mm|mil|inches` headers, CSV header lines, and quoted CSV
/// fields. Coordinates are converted to [`Mm`] and angles to [`Deg`].
pub fn parse_kicad_pos(input: &str) -> Result<Vec<KicadPosRecord>, StorageError> {
    let mut unit = PosUnit::Mm;
    let mut records = Vec::new();

    for (idx, raw_line) in input.lines().enumerate() {
        let line_no = idx + 1;
        let trimmed = raw_line.trim();
        if trimmed.is_empty() {
            continue;
        }

        if let Some(comment) = trimmed.strip_prefix('#') {
            let lower = comment.to_ascii_lowercase();
            if lower.contains("unit") {
                if lower.contains("mil") {
                    unit = PosUnit::Mil;
                } else if lower.contains("inch") || lower.contains("in.") {
                    unit = PosUnit::Inch;
                } else if lower.contains("mm") {
                    unit = PosUnit::Mm;
                }
            }
            continue;
        }

        let fields = if trimmed.contains(',') {
            split_csv_line(trimmed, line_no)?
        } else {
            trimmed.split_whitespace().map(str::to_string).collect()
        };

        // Skip standard CSV header row (`Ref,Val,Package,PosX,PosY,Rot,Side`).
        if fields.first().map(|s| s.as_str()) == Some("Ref")
            && fields.get(1).map(|s| s.as_str()) == Some("Val")
        {
            continue;
        }

        if fields.len() != 7 {
            return Err(StorageError::PosParse {
                line: line_no,
                message: format!(
                    "expected 7 columns (Ref, Val, Package, PosX, PosY, Rot, Side), found {}",
                    fields.len()
                ),
            });
        }

        let designator = fields[0].clone();
        let value = fields[1].clone();
        let package = fields[2].clone();
        if designator.is_empty() || package.is_empty() {
            return Err(StorageError::PosParse {
                line: line_no,
                message: "Ref and Package columns must not be empty".to_string(),
            });
        }

        let raw_x: f64 = fields[3].parse().map_err(|_| StorageError::PosParse {
            line: line_no,
            message: format!("invalid PosX number '{}'", fields[3]),
        })?;
        let raw_y: f64 = fields[4].parse().map_err(|_| StorageError::PosParse {
            line: line_no,
            message: format!("invalid PosY number '{}'", fields[4]),
        })?;
        let rot: f64 = fields[5].parse().map_err(|_| StorageError::PosParse {
            line: line_no,
            message: format!("invalid Rot number '{}'", fields[5]),
        })?;

        let side = match fields[6].to_ascii_lowercase().as_str() {
            "top" | "front" | "f.cu" => BoardSide::Top,
            "bottom" | "bot" | "back" | "b.cu" => BoardSide::Bottom,
            other => {
                return Err(StorageError::PosParse {
                    line: line_no,
                    message: format!("unknown board side '{other}' (expected top or bottom)"),
                });
            }
        };

        records.push(KicadPosRecord {
            designator,
            value,
            package,
            location: Location {
                x: unit.to_mm(raw_x),
                y: unit.to_mm(raw_y),
                z: Mm(0.0),
                rotation: Deg(rot),
            },
            side,
        });
    }

    Ok(records)
}

/// Import a KiCad `.pos` or CSV placement string into `engine` via [`Command`] mutations.
///
/// Missing [`Package`] and [`Part`] definitions are automatically stubbed so placements have
/// corresponding library entries. Returns the number of placements imported.
pub fn import_kicad_pos(engine: &mut Engine, input: &str) -> Result<usize, StorageError> {
    let records = parse_kicad_pos(input)?;
    let count = records.len();

    for rec in records {
        let pkg_exists = engine
            .project()
            .packages
            .iter()
            .any(|p| p.id == rec.package);
        if !pkg_exists {
            engine.execute(Command::AddPackage(Package {
                id: rec.package.clone(),
                width_mm: Mm(1.0),
                height_mm: Mm(1.0),
                thickness_mm: Mm(0.5),
                pick_vacuum_level: 0.5,
            }))?;
        }

        let part_id = format!("{}::{}", rec.package, rec.value);
        let part_exists = engine.project().parts.iter().any(|p| p.id == part_id);
        if !part_exists {
            engine.execute(Command::AddPart(Part {
                id: part_id,
                value: rec.value,
                package_id: rec.package.clone(),
                height_mm: Mm(0.5),
            }))?;
        }

        engine.execute(Command::AddPlacement(Placement {
            designator: rec.designator,
            package: rec.package,
            location: rec.location,
            enabled: true,
        }))?;
    }

    Ok(count)
}

/// Minimal RFC-4180 style single-line CSV splitter supporting double quotes.
fn split_csv_line(line: &str, line_no: usize) -> Result<Vec<String>, StorageError> {
    let mut fields = Vec::new();
    let mut current = String::new();
    let mut in_quotes = false;
    let mut chars = line.chars().peekable();

    while let Some(ch) = chars.next() {
        match ch {
            '"' => {
                if in_quotes && chars.peek() == Some(&'"') {
                    let _ = chars.next();
                    current.push('"');
                } else {
                    in_quotes = !in_quotes;
                }
            }
            ',' if !in_quotes => {
                fields.push(current.trim().to_string());
                current.clear();
            }
            other => current.push(other),
        }
    }

    if in_quotes {
        return Err(StorageError::PosParse {
            line: line_no,
            message: "unclosed quote in CSV row".to_string(),
        });
    }

    fields.push(current.trim().to_string());
    Ok(fields)
}

/// Filesystem-backed implementation of [`ProjectRepositoryPort`] using deterministic JSON
/// serialization and KiCad `.pos` / CSV placement parsing.
#[derive(Debug, Default, Clone, Copy)]
pub struct FsProjectRepository;

impl ProjectRepositoryPort for FsProjectRepository {
    type Error = StorageError;

    fn save_project(&self, path: &Path, project: &Project) -> Result<(), Self::Error> {
        save_project(path, project)
    }

    fn load_project(&self, path: &Path) -> Result<Project, Self::Error> {
        load_project(path)
    }

    fn import_placements_text(
        &self,
        engine: &mut Engine,
        content: &str,
    ) -> Result<usize, Self::Error> {
        import_kicad_pos(engine, content)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    const SAMPLE_ASCII_POS: &str = "\
### Module positions - created on Mon ###
## Unit = mm, Angle = deg.
## Side : All
# Ref     Val       Package                PosX       PosY       Rot  Side
R1        10k       R_0603                 12.5000    24.0000    90.0 top
C1        100nF     C_0402                 15.2500    -8.5000   180.0 bottom
## End
";

    #[test]
    fn parses_ascii_pos_and_auto_creates_stubs_with_roundtrip() -> Result<(), StorageError> {
        let mut engine = Engine::new("kicad-demo");
        let imported = import_kicad_pos(&mut engine, SAMPLE_ASCII_POS)?;
        assert_eq!(imported, 2);
        assert_eq!(engine.project().packages.len(), 2);
        assert_eq!(engine.project().parts.len(), 2);
        assert_eq!(engine.project().board.placements.len(), 2);

        let r1 = &engine.project().board.placements[0];
        assert_eq!(r1.designator, "R1");
        assert_eq!(r1.package, "R_0603");
        assert_eq!(r1.location.x, Mm(12.5));
        assert_eq!(r1.location.y, Mm(24.0));
        assert_eq!(r1.location.rotation, Deg(90.0));

        // Deterministic JSON round-trip in temp directory.
        let mut temp_path = std::env::temp_dir();
        temp_path.push("fastpnp_test_kicad_roundtrip.json");
        save_project(&temp_path, engine.project())?;
        let first_bytes = std::fs::read(&temp_path)?;
        let reloaded = load_project(&temp_path)?;

        // No-op re-save of loaded project produces byte-for-byte identical output.
        save_project(&temp_path, &reloaded)?;
        let second_bytes = std::fs::read(&temp_path)?;
        let _ = std::fs::remove_file(&temp_path);

        assert_eq!(first_bytes, second_bytes);
        assert_eq!(reloaded, canonicalize_project(engine.project()));
        Ok(())
    }

    #[test]
    fn parses_csv_with_quotes_and_mil_units() -> Result<(), StorageError> {
        let csv_mil = "\
## Unit = mil, Angle = deg.
\"Ref\",\"Val\",\"Package\",\"PosX\",\"PosY\",\"Rot\",\"Side\"
\"R2\",\"10k 1%\",\"R_0603\",1000.0,2000.0,270.0,\"top\"
";
        let records = parse_kicad_pos(csv_mil)?;
        assert_eq!(records.len(), 1);
        assert_eq!(records[0].value, "10k 1%");
        assert!((records[0].location.x.0 - 25.4).abs() < 1e-9);
        assert!((records[0].location.y.0 - 50.8).abs() < 1e-9);
        assert_eq!(records[0].location.rotation, Deg(270.0));
        assert_eq!(records[0].side, BoardSide::Top);
        Ok(())
    }

    #[test]
    fn malformed_rows_report_line_number() {
        let bad = "# header\n\nR1 10k R_0603 not_a_number 20.0 0.0 top\n";
        let err = parse_kicad_pos(bad);
        assert!(matches!(err, Err(StorageError::PosParse { line: 3, .. })));

        let short = "R1 10k R_0603\n";
        let err_short = parse_kicad_pos(short);
        assert!(matches!(
            err_short,
            Err(StorageError::PosParse { line: 1, .. })
        ));
    }

    #[test]
    fn full_project_deterministic_order_and_schema_version_rejection() -> Result<(), StorageError> {
        use fastpnp_engine::{Fiducial, HeadConfig, StripFeeder};
        use fastpnp_units::Point2D;

        let build_engine = |reverse_order: bool| -> Result<Engine, StorageError> {
            let mut eng = Engine::new("full-schema-test");
            eng.execute(Command::SetHeadConfig(HeadConfig {
                nozzle_to_camera_offset: Point2D {
                    x: Mm(25.0),
                    y: Mm(-10.0),
                },
                safe_z: Mm(6.0),
                pick_z_offset: Mm(0.0),
                place_z_offset: Mm(0.0),
            }))?;

            let pkg_ids = if reverse_order {
                ["SOIC_8", "R_0603"]
            } else {
                ["R_0603", "SOIC_8"]
            };
            for id in pkg_ids {
                eng.execute(Command::AddPackage(Package {
                    id: id.to_string(),
                    width_mm: Mm(2.0),
                    height_mm: Mm(1.2),
                    thickness_mm: Mm(0.5),
                    pick_vacuum_level: 0.7,
                }))?;
            }

            let parts = if reverse_order {
                [("P_U1", "MCU", "SOIC_8"), ("P_R1", "10k", "R_0603")]
            } else {
                [("P_R1", "10k", "R_0603"), ("P_U1", "MCU", "SOIC_8")]
            };
            for (pid, val, pkg) in parts {
                eng.execute(Command::AddPart(Part {
                    id: pid.to_string(),
                    value: val.to_string(),
                    package_id: pkg.to_string(),
                    height_mm: Mm(0.5),
                }))?;
            }

            let feeders = if reverse_order {
                [("F2", "P_U1", 30.0), ("F1", "P_R1", 10.0)]
            } else {
                [("F1", "P_R1", 10.0), ("F2", "P_U1", 30.0)]
            };
            for (fid, pid, x) in feeders {
                eng.execute(Command::AddFeeder(StripFeeder {
                    id: fid.to_string(),
                    part_id: pid.to_string(),
                    start_pos: Location {
                        x: Mm(x),
                        y: Mm(40.0),
                        z: Mm(-1.5),
                        rotation: Deg(0.0),
                    },
                    pitch_mm: Mm(4.0),
                    direction_deg: Deg(90.0),
                    current_index: 0,
                }))?;
            }

            for fid_id in if reverse_order {
                ["FID2", "FID1"]
            } else {
                ["FID1", "FID2"]
            } {
                eng.execute(Command::AddFiducial(Fiducial {
                    id: fid_id.to_string(),
                    location: Location::default(),
                }))?;
            }

            for des in if reverse_order {
                ["U1", "R1"]
            } else {
                ["R1", "U1"]
            } {
                eng.execute(Command::AddPlacement(Placement {
                    designator: des.to_string(),
                    package: "R_0603".to_string(),
                    location: Location::default(),
                    enabled: true,
                }))?;
            }
            Ok(eng)
        };

        let eng_a = build_engine(false)?;
        let eng_b = build_engine(true)?;

        // Different insertion orders serialize to byte-for-byte identical JSON
        let json_a = encode_project_json(eng_a.project())?;
        let json_b = encode_project_json(eng_b.project())?;
        assert_eq!(json_a, json_b);

        // Decode and re-encode gives zero diff
        let loaded = decode_project_json(&json_a)?;
        assert_eq!(loaded.schema_version, CURRENT_SCHEMA_VERSION);
        let reencoded = encode_project_json(&loaded)?;
        assert_eq!(json_a, reencoded);

        // Future schema_version (e.g. 99) is rejected with UnsupportedVersion
        let future_json = r#"{ "schema_version": 99, "future_field": [1, 2, 3] }"#;
        assert!(matches!(
            decode_project_json(future_json),
            Err(StorageError::UnsupportedVersion {
                found: 99,
                max_supported: CURRENT_SCHEMA_VERSION,
            })
        ));

        Ok(())
    }
}
