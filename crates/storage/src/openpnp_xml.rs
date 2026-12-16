//! Basic importer for legacy OpenPnP XML files (`packages.xml`, `parts.xml`,
//! `board.xml`, `job.xml`, `machine.xml`).

use crate::StorageError;
use fastpnp_engine::{Command, Engine, Fiducial, Package, Part, Placement, StripFeeder};
use fastpnp_units::{Deg, Location, Mm, Point2D};

/// Summary of entities imported and unsupported legacy tags skipped by [`import_openpnp_xml`].
#[derive(Debug, Clone, PartialEq, Eq, Default)]
pub struct OpenPnpImportReport {
    /// Number of `<package>` definitions added or updated.
    pub packages_imported: usize,
    /// Number of `<part>` definitions added or updated.
    pub parts_imported: usize,
    /// Number of `<placement>` entries added to the active board.
    pub placements_imported: usize,
    /// Number of fiducial markers added to the active board.
    pub fiducials_imported: usize,
    /// Number of strip feeders added or updated.
    pub feeders_imported: usize,
    /// `true` if a `<board-location>` updated `Board::origin`.
    pub board_origin_updated: bool,
    /// Count of unsupported legacy Java plugin/driver/vision XML elements ignored.
    pub ignored_elements: usize,
}

fn unit_to_mm(units_attr: Option<&str>, val: f64) -> Mm {
    let factor = match units_attr.map(|u| u.trim().to_ascii_lowercase()).as_deref() {
        Some("microns") | Some("um") => 0.001,
        Some("mils") | Some("mil") => 0.0254,
        Some("inches") | Some("inch") | Some("in") => 25.4,
        _ => 1.0,
    };
    Mm(val * factor)
}

fn parse_optional_f64(
    node: roxmltree::Node<'_, '_>,
    attr_name: &str,
    default: f64,
) -> Result<f64, StorageError> {
    let Some(raw) = node.attribute(attr_name) else {
        return Ok(default);
    };
    let parsed: f64 = raw.trim().parse().map_err(|_| {
        StorageError::XmlParse(format!(
            "invalid numeric attribute {attr_name}='{raw}' on <{}>",
            node.tag_name().name()
        ))
    })?;
    if !parsed.is_finite() {
        return Err(StorageError::XmlParse(format!(
            "non-finite numeric attribute {attr_name}='{raw}' on <{}>",
            node.tag_name().name()
        )));
    }
    Ok(parsed)
}

fn parse_location_node(node: roxmltree::Node<'_, '_>) -> Result<Location, StorageError> {
    let units = node.attribute("units");
    let x = parse_optional_f64(node, "x", 0.0)?;
    let y = parse_optional_f64(node, "y", 0.0)?;
    let z = parse_optional_f64(node, "z", 0.0)?;
    let rotation = parse_optional_f64(node, "rotation", 0.0)?;
    Ok(Location {
        x: unit_to_mm(units, x),
        y: unit_to_mm(units, y),
        z: unit_to_mm(units, z),
        rotation: Deg(rotation),
    })
}

fn ensure_package_and_part(engine: &mut Engine, part_id: &str) -> Result<(), StorageError> {
    if !engine.project().parts.iter().any(|p| p.id == part_id) {
        if !engine
            .project()
            .packages
            .iter()
            .any(|pkg| pkg.id == part_id)
        {
            engine.execute(Command::AddPackage(Package {
                id: part_id.to_string(),
                width_mm: Mm(1.0),
                height_mm: Mm(1.0),
                thickness_mm: Mm(0.5),
                pick_vacuum_level: 0.5,
            }))?;
        }
        engine.execute(Command::AddPart(Part {
            id: part_id.to_string(),
            value: part_id.to_string(),
            package_id: part_id.to_string(),
            height_mm: Mm(0.5),
        }))?;
    }
    Ok(())
}

fn import_packages_section(
    engine: &mut Engine,
    section: roxmltree::Node<'_, '_>,
    report: &mut OpenPnpImportReport,
) -> Result<(), StorageError> {
    for node in section.children().filter(|n| n.is_element()) {
        if node.tag_name().name() != "package" {
            continue;
        }
        let Some(id) = node.attribute("id").filter(|s| !s.is_empty()) else {
            return Err(StorageError::XmlParse(
                "<package> missing required 'id' attribute".to_string(),
            ));
        };

        let mut width_mm = Mm(1.0);
        let mut height_mm = Mm(1.0);

        for child in node.children().filter(|n| n.is_element()) {
            match child.tag_name().name() {
                "footprint" => {
                    let units = child.attribute("units");
                    let w = parse_optional_f64(child, "body-width", 1.0)?;
                    let h = parse_optional_f64(child, "body-height", 1.0)?;
                    width_mm = unit_to_mm(units, w);
                    height_mm = unit_to_mm(units, h);
                }
                tag if child
                    .attribute("class")
                    .is_some_and(|c| c.starts_with("java."))
                    || tag == "compatible-nozzle-tip-ids" =>
                {
                    log::warn!("Ignoring unsupported legacy Java tag <{tag}> in package '{id}'");
                    report.ignored_elements += 1;
                }
                _ => {}
            }
        }

        let pkg = Package {
            id: id.to_string(),
            width_mm,
            height_mm,
            thickness_mm: Mm(0.5),
            pick_vacuum_level: 0.5,
        };
        if engine.project().packages.iter().any(|p| p.id == id) {
            engine.execute(Command::UpdatePackage(pkg))?;
        } else {
            engine.execute(Command::AddPackage(pkg))?;
        }
        report.packages_imported += 1;
    }
    Ok(())
}

fn import_parts_section(
    engine: &mut Engine,
    section: roxmltree::Node<'_, '_>,
    report: &mut OpenPnpImportReport,
) -> Result<(), StorageError> {
    for node in section.children().filter(|n| n.is_element()) {
        if node.tag_name().name() != "part" {
            continue;
        }
        let Some(id) = node.attribute("id").filter(|s| !s.is_empty()) else {
            return Err(StorageError::XmlParse(
                "<part> missing required 'id' attribute".to_string(),
            ));
        };
        let package_id = node
            .attribute("package-id")
            .filter(|s| !s.is_empty())
            .unwrap_or(id);
        let height_units = node.attribute("height-units");
        let height_val = parse_optional_f64(node, "height", 0.5)?;
        let height_mm = unit_to_mm(height_units, height_val);

        if !engine.project().packages.iter().any(|p| p.id == package_id) {
            engine.execute(Command::AddPackage(Package {
                id: package_id.to_string(),
                width_mm: Mm(1.0),
                height_mm: Mm(1.0),
                thickness_mm: height_mm,
                pick_vacuum_level: 0.5,
            }))?;
        }

        let part = Part {
            id: id.to_string(),
            value: node.attribute("name").unwrap_or(id).to_string(),
            package_id: package_id.to_string(),
            height_mm,
        };
        if engine.project().parts.iter().any(|p| p.id == id) {
            engine.execute(Command::UpdatePart(part))?;
        } else {
            engine.execute(Command::AddPart(part))?;
        }
        report.parts_imported += 1;
    }
    Ok(())
}

fn import_board_section(
    engine: &mut Engine,
    section: roxmltree::Node<'_, '_>,
    report: &mut OpenPnpImportReport,
) -> Result<(), StorageError> {
    let placements_node = section
        .children()
        .find(|n| n.is_element() && n.tag_name().name() == "placements")
        .unwrap_or(section);

    for node in placements_node.children().filter(|n| n.is_element()) {
        if node.tag_name().name() != "placement" {
            continue;
        }
        let Some(id) = node.attribute("id").filter(|s| !s.is_empty()) else {
            return Err(StorageError::XmlParse(
                "<placement> missing required 'id' attribute".to_string(),
            ));
        };
        let part_id = node
            .attribute("part-id")
            .filter(|s| !s.is_empty())
            .unwrap_or("UNKNOWN");
        let ptype = node.attribute("type").unwrap_or("Place");
        let enabled_attr = node.attribute("enabled").unwrap_or("true");

        let loc_node = node
            .children()
            .find(|n| n.is_element() && n.tag_name().name() == "location");
        let location = match loc_node {
            Some(ln) => parse_location_node(ln)?,
            None => Location::default(),
        };

        if ptype.eq_ignore_ascii_case("Fiducial") {
            let fid = Fiducial {
                id: id.to_string(),
                location,
            };
            if engine.project().board.fiducials.iter().any(|f| f.id == id) {
                engine.execute(Command::UpdateFiducial(fid))?;
            } else {
                engine.execute(Command::AddFiducial(fid))?;
            }
            report.fiducials_imported += 1;
        } else {
            ensure_package_and_part(engine, part_id)?;
            let enabled = !ptype.eq_ignore_ascii_case("Ignore")
                && !enabled_attr.eq_ignore_ascii_case("false");
            engine.execute(Command::AddPlacement(Placement {
                designator: id.to_string(),
                package: part_id.to_string(),
                location,
                enabled,
            }))?;
            report.placements_imported += 1;
        }
    }
    Ok(())
}

fn import_job_section(
    engine: &mut Engine,
    section: roxmltree::Node<'_, '_>,
    report: &mut OpenPnpImportReport,
) -> Result<(), StorageError> {
    let board_locs_node = section
        .children()
        .find(|n| n.is_element() && n.tag_name().name() == "board-locations")
        .unwrap_or(section);

    for node in board_locs_node.children().filter(|n| n.is_element()) {
        if node.tag_name().name() != "board-location" {
            continue;
        }
        let enabled_attr = node.attribute("enabled").unwrap_or("true");
        if enabled_attr.eq_ignore_ascii_case("false") {
            continue;
        }
        if let Some(loc_node) = node
            .children()
            .find(|n| n.is_element() && n.tag_name().name() == "location")
        {
            let loc = parse_location_node(loc_node)?;
            engine.execute(Command::SetBoardOrigin(loc))?;
            report.board_origin_updated = true;
            break;
        }
    }
    Ok(())
}

fn import_machine_section(
    engine: &mut Engine,
    section: roxmltree::Node<'_, '_>,
    report: &mut OpenPnpImportReport,
) -> Result<(), StorageError> {
    for node in section.descendants().filter(|n| n.is_element()) {
        match node.tag_name().name() {
            "camera" => {
                if node.attribute("looking") == Some("Down") {
                    if let Some(offset_node) = node
                        .children()
                        .find(|n| n.is_element() && n.tag_name().name() == "head-offsets")
                    {
                        let loc = parse_location_node(offset_node)?;
                        let mut cfg = engine.project().head_config;
                        cfg.nozzle_to_camera_offset = Point2D { x: loc.x, y: loc.y };
                        engine.execute(Command::SetHeadConfig(cfg))?;
                    }
                }
            }
            "feeder" => {
                let class_attr = node.attribute("class");
                let is_strip = class_attr.is_none_or(|c| c.ends_with("ReferenceStripFeeder"));
                if !is_strip {
                    log::warn!(
                        "Ignoring unsupported OpenPnP element <feeder> class={class_attr:?}"
                    );
                    report.ignored_elements += 1;
                    continue;
                }

                let Some(id) = node.attribute("id").filter(|s| !s.is_empty()) else {
                    return Err(StorageError::XmlParse(
                        "<feeder> missing required 'id' attribute".to_string(),
                    ));
                };
                let part_id = node
                    .attribute("part-id")
                    .filter(|s| !s.is_empty())
                    .unwrap_or("UNKNOWN");
                let feed_count = node
                    .attribute("feed-count")
                    .and_then(|s| s.trim().parse::<usize>().ok())
                    .unwrap_or(0);

                let ref_hole = node
                    .children()
                    .find(|n| n.is_element() && n.tag_name().name() == "reference-hole-location")
                    .or_else(|| {
                        node.children()
                            .find(|n| n.is_element() && n.tag_name().name() == "location")
                    });
                let start_pos = match ref_hole {
                    Some(rn) => parse_location_node(rn)?,
                    None => Location::default(),
                };

                let last_hole = node
                    .children()
                    .find(|n| n.is_element() && n.tag_name().name() == "last-hole-location");
                let direction_deg = match last_hole {
                    Some(ln) => {
                        let last_pos = parse_location_node(ln)?;
                        let dx = last_pos.x.0 - start_pos.x.0;
                        let dy = last_pos.y.0 - start_pos.y.0;
                        if dx.abs() > f64::EPSILON || dy.abs() > f64::EPSILON {
                            Deg(dy.atan2(dx).to_degrees())
                        } else {
                            Deg(0.0)
                        }
                    }
                    None => Deg(0.0),
                };

                let pitch_mm = match node
                    .children()
                    .find(|n| n.is_element() && n.tag_name().name() == "part-pitch")
                {
                    Some(pn) => {
                        let val = parse_optional_f64(pn, "value", 4.0)?;
                        unit_to_mm(pn.attribute("units"), val)
                    }
                    None => Mm(4.0),
                };

                ensure_package_and_part(engine, part_id)?;
                let feeder = StripFeeder {
                    id: id.to_string(),
                    part_id: part_id.to_string(),
                    start_pos,
                    pitch_mm,
                    direction_deg,
                    current_index: feed_count,
                };
                if engine.project().feeders.iter().any(|f| f.id == id) {
                    engine.execute(Command::UpdateFeeder(feeder))?;
                } else {
                    engine.execute(Command::AddFeeder(feeder))?;
                }
                report.feeders_imported += 1;
            }
            tag @ ("driver" | "vision-provider") => {
                let class_attr = node.attribute("class");
                log::warn!("Ignoring unsupported OpenPnP element <{tag}> class={class_attr:?}");
                report.ignored_elements += 1;
            }
            _ => {}
        }
    }
    Ok(())
}

fn dispatch_node(
    engine: &mut Engine,
    node: roxmltree::Node<'_, '_>,
    report: &mut OpenPnpImportReport,
) -> Result<(), StorageError> {
    match node.tag_name().name() {
        "openpnp-packages" => import_packages_section(engine, node, report),
        "openpnp-parts" => import_parts_section(engine, node, report),
        "openpnp-board" => import_board_section(engine, node, report),
        "openpnp-job" => import_job_section(engine, node, report),
        "openpnp-machine" => import_machine_section(engine, node, report),
        _ => {
            for child in node.children().filter(|n| n.is_element()) {
                dispatch_node(engine, child, report)?;
            }
            Ok(())
        }
    }
}

/// Import OpenPnP XML configuration (`packages.xml`, `parts.xml`, `board.xml`, `job.xml`,
/// `machine.xml`, or a combined wrapper document) into `engine` via [`Command`] mutations.
///
/// Unsupported legacy Java plugin/driver/vision elements are logged with `log::warn!` and
/// counted in [`OpenPnpImportReport::ignored_elements`] rather than failing the import.
pub fn import_openpnp_xml(
    engine: &mut Engine,
    xml: &str,
) -> Result<OpenPnpImportReport, StorageError> {
    let doc = roxmltree::Document::parse(xml).map_err(|e| StorageError::XmlParse(e.to_string()))?;
    let mut report = OpenPnpImportReport::default();
    dispatch_node(engine, doc.root_element(), &mut report)?;
    Ok(report)
}

#[cfg(test)]
mod tests {
    use super::*;

    const SYNTHETIC_OPENPNP_BUNDLE: &str = r#"
<fastpnp-openpnp-bundle>
  <openpnp-packages>
    <package id="R0603">
      <footprint units="Millimeters" body-width="1.6" body-height="0.8"/>
      <compatible-nozzle-tip-ids class="java.util.ArrayList">
        <string>NT1</string>
      </compatible-nozzle-tip-ids>
    </package>
    <package id="R0805">
      <footprint units="Mils" body-width="80.0" body-height="50.0"/>
    </package>
  </openpnp-packages>

  <openpnp-parts>
    <part id="R0603-10K" name="10k" height-units="Millimeters" height="0.45" package-id="R0603"/>
    <part id="R0805-1K" name="1k" height-units="Mils" height="20.0" package-id="R0805"/>
  </openpnp-parts>

  <openpnp-board name="demo.board.xml">
    <placements>
      <placement id="R1" side="Top" part-id="R0603-10K" type="Place">
        <location units="Millimeters" x="12.5" y="24.0" z="0.0" rotation="90.0"/>
      </placement>
      <placement id="R2" side="Top" part-id="R0805-1K" type="Ignore">
        <location units="Mils" x="1000.0" y="500.0" z="0.0" rotation="180.0"/>
      </placement>
      <placement id="FID1" side="Top" part-id="FID-1X2" type="Fiducial">
        <location units="Millimeters" x="2.0" y="2.0" z="0.0" rotation="0.0"/>
      </placement>
    </placements>
  </openpnp-board>

  <openpnp-job>
    <board-locations>
      <board-location side="Top" board-file="demo.board.xml" enabled="false">
        <location units="Millimeters" x="999.0" y="999.0" z="0.0" rotation="0.0"/>
      </board-location>
      <board-location side="Top" board-file="demo.board.xml" enabled="true">
        <location units="Millimeters" x="45.0" y="30.0" z="0.0" rotation="1.5"/>
      </board-location>
    </board-locations>
  </openpnp-job>

  <openpnp-machine>
    <machine class="org.openpnp.machine.reference.ReferenceMachine">
      <heads>
        <head id="H1">
          <cameras>
            <camera id="C1" name="Top" looking="Down">
              <vision-provider class="org.openpnp.machine.reference.vision.OpenCvVisionProvider"/>
              <head-offsets units="Millimeters" x="32.5" y="-12.0" z="0.0" rotation="0.0"/>
            </camera>
          </cameras>
        </head>
      </heads>
      <feeders>
        <feeder class="org.openpnp.machine.reference.feeder.ReferenceStripFeeder" id="F1" part-id="R0603-10K" feed-count="2">
          <reference-hole-location units="Millimeters" x="10.0" y="50.0" z="-1.5" rotation="0.0"/>
          <last-hole-location units="Millimeters" x="10.0" y="54.0" z="-1.5" rotation="0.0"/>
          <part-pitch value="4.0" units="Millimeters"/>
        </feeder>
        <feeder class="org.openpnp.machine.reference.feeder.ReferenceLoosePartFeeder" id="F_LOOSE" part-id="R0805-1K"/>
      </feeders>
      <driver class="org.openpnp.machine.reference.driver.GcodeDriver" id="DRV1"/>
    </machine>
  </openpnp-machine>
</fastpnp-openpnp-bundle>
"#;

    #[test]
    fn imports_openpnp_packages_parts_board_job_and_machine_xml() -> Result<(), StorageError> {
        let mut engine = Engine::new("openpnp-migration");
        let report = import_openpnp_xml(&mut engine, SYNTHETIC_OPENPNP_BUNDLE)?;

        assert_eq!(report.packages_imported, 2);
        assert_eq!(report.parts_imported, 2);
        assert_eq!(report.placements_imported, 2);
        assert_eq!(report.fiducials_imported, 1);
        assert_eq!(report.feeders_imported, 1);
        assert!(report.board_origin_updated);
        // compatible-nozzle-tip-ids + OpenCvVisionProvider + ReferenceLoosePartFeeder + GcodeDriver
        assert_eq!(report.ignored_elements, 4);

        let proj = engine.project();
        // Verify Mil conversion on R0805 package (80 mil = 2.032 mm, 50 mil = 1.27 mm)
        let r0805 = proj.packages.iter().find(|p| p.id == "R0805");
        assert!(r0805.is_some());
        if let Some(pkg) = r0805 {
            assert!((pkg.width_mm.0 - 2.032).abs() < 1e-9);
            assert!((pkg.height_mm.0 - 1.27).abs() < 1e-9);
        }

        // Verify placements (R1 enabled, R2 ignored -> disabled, coordinates converted from Mils)
        let r1 = &proj.board.placements[0];
        assert_eq!(r1.designator, "R1");
        assert!(r1.enabled);
        assert_eq!(r1.location.x, Mm(12.5));
        assert_eq!(r1.location.rotation, Deg(90.0));

        let r2 = &proj.board.placements[1];
        assert_eq!(r2.designator, "R2");
        assert!(!r2.enabled);
        assert!((r2.location.x.0 - 25.4).abs() < 1e-9);
        assert!((r2.location.y.0 - 12.7).abs() < 1e-9);

        // Verify fiducial, job origin (skipped disabled first entry), camera offset, and feeder
        assert_eq!(proj.board.fiducials[0].id, "FID1");
        assert_eq!(proj.board.origin.x, Mm(45.0));
        assert_eq!(proj.board.origin.rotation, Deg(1.5));
        assert_eq!(proj.head_config.nozzle_to_camera_offset.x, Mm(32.5));
        assert_eq!(proj.head_config.nozzle_to_camera_offset.y, Mm(-12.0));

        let f1 = &proj.feeders[0];
        assert_eq!(f1.id, "F1");
        assert_eq!(f1.current_index, 2);
        assert_eq!(f1.pitch_mm, Mm(4.0));
        assert!((f1.direction_deg.0 - 90.0).abs() < 1e-9);

        Ok(())
    }

    #[test]
    fn malformed_xml_returns_xml_parse_error() {
        let mut engine = Engine::new("bad-xml");
        let err = import_openpnp_xml(&mut engine, "<openpnp-board><unclosed></openpnp-board>");
        assert!(matches!(err, Err(StorageError::XmlParse(_))));

        let bad_num = r#"<openpnp-board><placements><placement id="R1"><location x="oops"/></placement></placements></openpnp-board>"#;
        let err_num = import_openpnp_xml(&mut engine, bad_num);
        assert!(matches!(err_num, Err(StorageError::XmlParse(_))));
    }
}
