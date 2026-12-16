//! G-code motion and actuator driver over serial/stream transports.
//!
//! Compatible with Smoothieware, Marlin, and Klipper controllers.

use crate::{
    clamp_brightness, Actuator, ActuatorTimingConfig, CameraChannel, HalError, Light,
    MotionController,
};
use fastpnp_units::{Deg, Location, Mm};
use std::io::{BufRead, BufReader, Write};
use std::time::Duration;

/// Supported G-code ring-light control protocols.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum GcodeLightProtocol {
    /// PWM fan output (`M106 P{index} S{pwm}` on, `M107 P{index}` off).
    M106Fan {
        /// Fan / PWM output index (`P` parameter).
        index: u8,
    },
    /// NeoPixel / RGBW LED strip (`M150 R{pwm} U{pwm} B{pwm} P{pwm} S{strip_index}`).
    M150Led {
        /// LED strip index (`S` parameter).
        strip_index: u8,
    },
}

/// Per-channel G-code illumination configuration and brightness limit.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct GcodeLightChannelConfig {
    /// G-code protocol used to drive this illumination channel.
    pub protocol: GcodeLightProtocol,
    /// Maximum allowed PWM brightness (`0..=255`).
    pub max_brightness: u8,
}

impl Default for GcodeLightChannelConfig {
    fn default() -> Self {
        Self {
            protocol: GcodeLightProtocol::M106Fan { index: 1 },
            max_brightness: 255,
        }
    }
}

impl GcodeLightChannelConfig {
    /// Default configuration for the upward-looking bottom camera ring light (`M150` strip 0).
    pub fn default_bottom() -> Self {
        Self {
            protocol: GcodeLightProtocol::M150Led { strip_index: 0 },
            max_brightness: 255,
        }
    }
}

/// Format a G-code light command for `cfg`, clamping `brightness` to `cfg.max_brightness`.
pub fn format_light_command(
    cfg: &GcodeLightChannelConfig,
    enabled: bool,
    brightness: u8,
) -> String {
    let clamped = clamp_brightness(brightness, cfg.max_brightness);
    let effective_pwm = if enabled { clamped } else { 0 };
    match cfg.protocol {
        GcodeLightProtocol::M106Fan { index } => {
            if effective_pwm > 0 {
                format!("M106 P{index} S{effective_pwm}")
            } else {
                format!("M107 P{index}")
            }
        }
        GcodeLightProtocol::M150Led { strip_index } => {
            format!(
                "M150 R{effective_pwm} U{effective_pwm} B{effective_pwm} P{effective_pwm} S{strip_index}"
            )
        }
    }
}

/// Configuration for a [`GcodeController`].
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct GcodeConfig {
    /// Serial baud rate (e.g. `115_200` or `250_000`).
    pub baud_rate: u32,
    /// Per-line I/O timeout.
    pub timeout: Duration,
    /// Axis letter used for nozzle rotation (`'C'`, `'A'`, or `'E'`).
    pub rotation_axis: char,
    /// G-code / M-code command sent to enable vacuum suction.
    pub vacuum_on_cmd: String,
    /// G-code / M-code command sent to disable vacuum suction.
    pub vacuum_off_cmd: String,
    /// Pick and place vacuum dwell timings.
    pub actuator_timing: ActuatorTimingConfig,
    /// G-code illumination configuration for the downward-looking top camera.
    pub top_light: GcodeLightChannelConfig,
    /// G-code illumination configuration for the upward-looking bottom camera.
    pub bottom_light: GcodeLightChannelConfig,
}

impl Default for GcodeConfig {
    fn default() -> Self {
        Self {
            baud_rate: 115_200,
            timeout: Duration::from_secs(5),
            rotation_axis: 'C',
            vacuum_on_cmd: "M106 S255".to_string(),
            vacuum_off_cmd: "M107".to_string(),
            actuator_timing: ActuatorTimingConfig::default(),
            top_light: GcodeLightChannelConfig::default(),
            bottom_light: GcodeLightChannelConfig::default_bottom(),
        }
    }
}

/// Line-oriented bidirectional stream abstraction for G-code controllers.
pub trait GcodeTransport {
    /// Write a single G-code command line (terminating newline is appended by the transport).
    fn send_line(&mut self, line: &str) -> Result<(), HalError>;
    /// Read the next newline-delimited response line from the controller.
    fn read_line(&mut self) -> Result<String, HalError>;
}

/// Physical USB/UART transport backed by [`serialport`].
pub struct SerialGcodeTransport {
    writer: Box<dyn serialport::SerialPort>,
    reader: BufReader<Box<dyn serialport::SerialPort>>,
}

impl std::fmt::Debug for SerialGcodeTransport {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.debug_struct("SerialGcodeTransport")
            .field("port", &self.writer.name())
            .finish()
    }
}

impl SerialGcodeTransport {
    /// Open a physical serial port at `port_name` using `baud_rate` and `timeout`.
    pub fn open(port_name: &str, baud_rate: u32, timeout: Duration) -> Result<Self, HalError> {
        let port = serialport::new(port_name, baud_rate)
            .timeout(timeout)
            .open()
            .map_err(|e| HalError::Comm(format!("failed to open port '{port_name}': {e}")))?;
        let reader_port = port
            .try_clone()
            .map_err(|e| HalError::Comm(format!("failed to clone port '{port_name}': {e}")))?;
        Ok(Self {
            writer: port,
            reader: BufReader::new(reader_port),
        })
    }
}

impl GcodeTransport for SerialGcodeTransport {
    fn send_line(&mut self, line: &str) -> Result<(), HalError> {
        self.writer
            .write_all(line.as_bytes())
            .and_then(|()| self.writer.write_all(b"\n"))
            .and_then(|()| self.writer.flush())
            .map_err(|e| HalError::Comm(format!("serial write failed: {e}")))
    }

    fn read_line(&mut self) -> Result<String, HalError> {
        let mut buf = String::new();
        let bytes = self
            .reader
            .read_line(&mut buf)
            .map_err(|e| HalError::Comm(format!("serial read failed: {e}")))?;
        if bytes == 0 {
            return Err(HalError::Comm(
                "serial stream closed unexpectedly (EOF)".to_string(),
            ));
        }
        Ok(buf.trim_end_matches(&['\r', '\n'][..]).to_string())
    }
}

/// Metadata summary for a discovered host serial port.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct SerialPortSummary {
    /// OS device / port identifier (e.g. `"COM3"`, `"/dev/ttyUSB0"`).
    pub port_name: String,
    /// Human-readable port transport classification (`"USB"`, `"PCI"`, `"Bluetooth"`, `"Unknown"`).
    pub port_type_label: String,
    /// USB Vendor ID and Product ID when the port is a USB serial adapter.
    pub usb_vid_pid: Option<(u16, u16)>,
}

/// Discover available serial port names on the host system.
pub fn list_serial_ports() -> Result<Vec<String>, HalError> {
    Ok(discover_serial_ports()?
        .into_iter()
        .map(|p| p.port_name)
        .collect())
}

/// Discover available serial ports on the host system along with transport metadata.
pub fn discover_serial_ports() -> Result<Vec<SerialPortSummary>, HalError> {
    let ports = serialport::available_ports()
        .map_err(|e| HalError::Comm(format!("port enumeration failed: {e}")))?;
    Ok(ports
        .into_iter()
        .map(|p| {
            let (port_type_label, usb_vid_pid) = match p.port_type {
                serialport::SerialPortType::UsbPort(info) => {
                    let label = match info.product {
                        Some(prod) if !prod.is_empty() => format!("USB ({prod})"),
                        _ => "USB".to_string(),
                    };
                    (label, Some((info.vid, info.pid)))
                }
                serialport::SerialPortType::PciPort => ("PCI".to_string(), None),
                serialport::SerialPortType::BluetoothPort => ("Bluetooth".to_string(), None),
                serialport::SerialPortType::Unknown => ("Unknown".to_string(), None),
            };
            SerialPortSummary {
                port_name: p.port_name,
                port_type_label,
                usb_vid_pid,
            }
        })
        .collect())
}

/// Format a linear G-code move (`G1`) converting `speed_mm_s` into `F` (`mm/min`).
pub fn format_move_command(target: Location, speed_mm_s: f64, rotation_axis: char) -> String {
    let feedrate_mm_min = speed_mm_s * 60.0;
    format!(
        "G1 X{:.4} Y{:.4} Z{:.4} {}{:.4} F{:.1}",
        target.x.0, target.y.0, target.z.0, rotation_axis, target.rotation.0, feedrate_mm_min
    )
}

/// Parse an `M114` coordinate report line (e.g. `"X:10.00 Y:20.50 Z:-1.20 C:90.00 Count ..."`).
///
/// Rejects non-finite (`NaN`, `inf`) or malformed axis coordinates by returning `None`.
pub fn parse_m114_position(line: &str, rotation_axis: char) -> Option<Location> {
    let mut x = None;
    let mut y = None;
    let mut z = None;
    let mut rot = Deg(0.0);
    let rot_prefix = format!("{}:", rotation_axis.to_ascii_uppercase());

    for token in line.split_whitespace() {
        let upper = token.to_ascii_uppercase();
        // Stop before Marlin stepper "Count X:..." suffix so we don't overwrite mm coordinates.
        if upper == "COUNT" {
            break;
        }
        if let Some(val) = upper.strip_prefix("X:") {
            x = val.parse::<f64>().ok().filter(|v| v.is_finite()).map(Mm);
            x?;
        } else if let Some(val) = upper.strip_prefix("Y:") {
            y = val.parse::<f64>().ok().filter(|v| v.is_finite()).map(Mm);
            y?;
        } else if let Some(val) = upper.strip_prefix("Z:") {
            z = val.parse::<f64>().ok().filter(|v| v.is_finite()).map(Mm);
            z?;
        } else if let Some(val) = upper.strip_prefix(&rot_prefix) {
            if !val.is_empty() {
                let deg = val.parse::<f64>().ok().filter(|v| v.is_finite())?;
                rot = Deg(deg);
            }
        }
    }

    Some(Location {
        x: x?,
        y: y?,
        z: z?,
        rotation: rot,
    })
}

/// Structured classification of a single G-code controller response line.
#[derive(Debug, Clone, PartialEq)]
pub enum GcodeResponseLine {
    /// Blank or whitespace-only line.
    Empty,
    /// Command acknowledgement (`"ok"` or `"ok <payload>"`).
    Ok(Option<String>),
    /// Controller error or alarm (`"error:..."`, `"ALARM:..."`, `"!!..."`).
    Error(String),
    /// Bare `M114` coordinate report line.
    Position(Location),
    /// Informational controller message (e.g. `"echo:busy: processing"`).
    Chatter(String),
}

/// Classify and parse a single raw response line from a G-code controller.
pub fn parse_gcode_response_line(line: &str, rotation_axis: char) -> GcodeResponseLine {
    let clean = line.trim();
    if clean.is_empty() {
        return GcodeResponseLine::Empty;
    }

    let lower = clean.to_ascii_lowercase();
    if lower.starts_with("error:") || lower.starts_with("alarm:") || lower.starts_with("!!") {
        return GcodeResponseLine::Error(clean.to_string());
    }
    if lower == "ok" {
        return GcodeResponseLine::Ok(None);
    }
    if lower.starts_with("ok ") {
        let rest = clean.get(3..).map(|s| s.trim().to_string());
        return GcodeResponseLine::Ok(rest.filter(|s| !s.is_empty()));
    }
    if let Some(loc) = parse_m114_position(clean, rotation_axis) {
        return GcodeResponseLine::Position(loc);
    }

    GcodeResponseLine::Chatter(clean.to_string())
}

/// G-code motion and actuator controller generic over [`GcodeTransport`].
#[derive(Debug)]
pub struct GcodeController<T: GcodeTransport> {
    transport: T,
    config: GcodeConfig,
    homed: bool,
    pos: Location,
    vacuum_active: bool,
    top_light_state: (bool, u8),
    bottom_light_state: (bool, u8),
}

impl GcodeController<SerialGcodeTransport> {
    /// Connect to a physical serial G-code controller using `config`.
    pub fn open_serial(port_name: &str, config: GcodeConfig) -> Result<Self, HalError> {
        let transport = SerialGcodeTransport::open(port_name, config.baud_rate, config.timeout)?;
        Ok(Self::new(transport, config))
    }
}

impl<T: GcodeTransport> GcodeController<T> {
    /// Wrap an existing [`GcodeTransport`] with `config`.
    pub fn new(transport: T, config: GcodeConfig) -> Self {
        Self {
            transport,
            config,
            homed: false,
            pos: Location::default(),
            vacuum_active: false,
            top_light_state: (false, 0),
            bottom_light_state: (false, 0),
        }
    }

    /// Return `true` if `home()` has completed successfully.
    pub fn is_homed(&self) -> bool {
        self.homed
    }

    /// Send a raw G-code line and collect response lines until `ok` or controller error.
    pub fn send_command(&mut self, cmd: &str) -> Result<Vec<String>, HalError> {
        let trimmed = cmd.trim();
        log::debug!("G-code TX: {trimmed}");
        self.transport.send_line(trimmed)?;

        let mut lines = Vec::new();
        // Bound maximum non-ok chatter lines per command so runaway output never loops forever.
        for _ in 0..256 {
            let resp = self.transport.read_line()?;
            let clean = resp.trim();
            if !clean.is_empty() {
                log::debug!("G-code RX: {clean}");
            }

            match parse_gcode_response_line(clean, self.config.rotation_axis) {
                GcodeResponseLine::Empty => continue,
                GcodeResponseLine::Error(msg) => {
                    return Err(HalError::Comm(format!("controller error: {msg}")));
                }
                GcodeResponseLine::Ok(_) => {
                    lines.push(clean.to_string());
                    return Ok(lines);
                }
                GcodeResponseLine::Position(_) | GcodeResponseLine::Chatter(_) => {
                    lines.push(clean.to_string());
                }
            }
        }

        Err(HalError::Comm(
            "exceeded 256 response lines without receiving 'ok'".to_string(),
        ))
    }

    /// Query the controller's live coordinates via `M114` and update cached position.
    pub fn query_position(&mut self) -> Result<Location, HalError> {
        let lines = self.send_command("M114")?;
        for line in &lines {
            match parse_gcode_response_line(line, self.config.rotation_axis) {
                GcodeResponseLine::Position(loc) => {
                    self.pos = loc;
                    return Ok(loc);
                }
                GcodeResponseLine::Ok(Some(payload)) => {
                    if let Some(loc) = parse_m114_position(&payload, self.config.rotation_axis) {
                        self.pos = loc;
                        return Ok(loc);
                    }
                }
                _ => {}
            }
        }
        Err(HalError::Comm(format!(
            "unable to parse M114 response: {lines:?}"
        )))
    }
}

impl<T: GcodeTransport> MotionController for GcodeController<T> {
    fn home(&mut self) -> Result<(), HalError> {
        let _ = self.send_command("G90")?;
        let _ = self.send_command("G28")?;
        self.homed = true;
        self.pos = Location::default();
        Ok(())
    }

    fn move_to(&mut self, target: Location, speed_mm_s: f64) -> Result<(), HalError> {
        if !self.homed {
            return Err(HalError::NotHomed);
        }
        if !speed_mm_s.is_finite() || speed_mm_s <= 0.0 {
            return Err(HalError::InvalidSpeed(speed_mm_s));
        }

        let cmd = format_move_command(target, speed_mm_s, self.config.rotation_axis);
        let _ = self.send_command(&cmd)?;
        self.pos = target;
        Ok(())
    }

    fn position(&self) -> Location {
        self.pos
    }
}

impl<T: GcodeTransport> Actuator for GcodeController<T> {
    fn set_vacuum(&mut self, active: bool) -> Result<(), HalError> {
        let cmd = if active {
            self.config.vacuum_on_cmd.clone()
        } else {
            self.config.vacuum_off_cmd.clone()
        };
        let _ = self.send_command(&cmd)?;
        self.vacuum_active = active;
        Ok(())
    }

    fn is_vacuum_active(&self) -> bool {
        self.vacuum_active
    }

    fn dwell(&mut self, duration: Duration) -> Result<(), HalError> {
        let ms = duration.as_millis();
        let cmd = format!("G4 P{ms}");
        let _ = self.send_command(&cmd)?;
        Ok(())
    }

    fn timing_config(&self) -> ActuatorTimingConfig {
        self.config.actuator_timing
    }

    fn set_timing_config(&mut self, cfg: ActuatorTimingConfig) {
        self.config.actuator_timing = cfg;
    }
}

impl<T: GcodeTransport> Light for GcodeController<T> {
    fn set_brightness(&mut self, channel: CameraChannel, brightness: u8) -> Result<(), HalError> {
        let cfg = match channel {
            CameraChannel::Top => self.config.top_light,
            CameraChannel::Bottom => self.config.bottom_light,
        };
        let clamped = clamp_brightness(brightness, cfg.max_brightness);
        let enabled = self.is_enabled(channel);
        if enabled {
            let cmd = format_light_command(&cfg, true, clamped);
            let _ = self.send_command(&cmd)?;
        }
        match channel {
            CameraChannel::Top => self.top_light_state.1 = clamped,
            CameraChannel::Bottom => self.bottom_light_state.1 = clamped,
        }
        Ok(())
    }

    fn brightness(&self, channel: CameraChannel) -> u8 {
        match channel {
            CameraChannel::Top => self.top_light_state.1,
            CameraChannel::Bottom => self.bottom_light_state.1,
        }
    }

    fn set_enabled(&mut self, channel: CameraChannel, enabled: bool) -> Result<(), HalError> {
        let (cfg, cur_brightness) = match channel {
            CameraChannel::Top => (self.config.top_light, self.top_light_state.1),
            CameraChannel::Bottom => (self.config.bottom_light, self.bottom_light_state.1),
        };
        let cmd = format_light_command(&cfg, enabled, cur_brightness);
        let _ = self.send_command(&cmd)?;
        match channel {
            CameraChannel::Top => self.top_light_state.0 = enabled,
            CameraChannel::Bottom => self.bottom_light_state.0 = enabled,
        }
        Ok(())
    }

    fn is_enabled(&self, channel: CameraChannel) -> bool {
        match channel {
            CameraChannel::Top => self.top_light_state.0,
            CameraChannel::Bottom => self.bottom_light_state.0,
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::collections::VecDeque;

    #[derive(Debug, Default)]
    struct MockTransport {
        sent: Vec<String>,
        responses: VecDeque<Result<String, HalError>>,
    }

    impl MockTransport {
        fn with_responses(lines: &[&str]) -> Self {
            Self {
                sent: Vec::new(),
                responses: lines.iter().map(|s| Ok((*s).to_string())).collect(),
            }
        }
    }

    impl GcodeTransport for MockTransport {
        fn send_line(&mut self, line: &str) -> Result<(), HalError> {
            self.sent.push(line.to_string());
            Ok(())
        }

        fn read_line(&mut self) -> Result<String, HalError> {
            self.responses
                .pop_front()
                .unwrap_or_else(|| Err(HalError::Comm("mock timeout / EOF".to_string())))
        }
    }

    #[test]
    fn formats_move_and_parses_m114_variants() {
        let loc = Location {
            x: Mm(12.5),
            y: Mm(34.25),
            z: Mm(-2.0),
            rotation: Deg(90.0),
        };
        assert_eq!(
            format_move_command(loc, 50.0, 'C'),
            "G1 X12.5000 Y34.2500 Z-2.0000 C90.0000 F3000.0"
        );

        // Marlin M114 with Count suffix
        let marlin = "X:12.50 Y:34.25 Z:-2.00 C:90.00 Count X:1000 Y:2740 Z:-800";
        assert_eq!(parse_m114_position(marlin, 'C'), Some(loc));
    }

    #[test]
    fn home_move_vacuum_dwell_and_m114_over_mock_stream() -> Result<(), HalError> {
        let mock = MockTransport::with_responses(&[
            "ok",                                 // G90
            "echo:busy: processing",              // chatter during G28
            "ok",                                 // G28
            "ok",                                 // G1 move
            "ok",                                 // M106 S255
            "ok",                                 // G4 P150
            "ok",                                 // M107
            "ok X:15.00 Y:25.00 Z:-1.00 C:45.00", // Smoothieware single-line M114
        ]);
        let mut ctrl = GcodeController::new(mock, GcodeConfig::default());

        // Move before home fails without sending G1
        assert_eq!(
            ctrl.move_to(Location::default(), 50.0),
            Err(HalError::NotHomed)
        );

        ctrl.home()?;
        let target = Location {
            x: Mm(10.0),
            y: Mm(20.0),
            z: Mm(-1.5),
            rotation: Deg(180.0),
        };
        ctrl.move_to(target, 100.0)?;
        assert_eq!(ctrl.position(), target);

        ctrl.set_vacuum(true)?;
        assert!(ctrl.is_vacuum_active());
        ctrl.dwell(Duration::from_millis(150))?;
        ctrl.set_vacuum(false)?;
        assert!(!ctrl.is_vacuum_active());

        let queried = ctrl.query_position()?;
        assert_eq!(queried.x, Mm(15.0));
        assert_eq!(queried.y, Mm(25.0));
        assert_eq!(queried.z, Mm(-1.0));
        assert_eq!(queried.rotation, Deg(45.0));

        assert_eq!(
            ctrl.transport.sent,
            vec![
                "G90",
                "G28",
                "G1 X10.0000 Y20.0000 Z-1.5000 C180.0000 F6000.0",
                "M106 S255",
                "G4 P150",
                "M107",
                "M114",
            ]
        );
        Ok(())
    }

    #[test]
    fn controller_error_and_disconnect_do_not_panic() {
        let mock = MockTransport::with_responses(&["ok", "error: Endstop hit"]);
        let mut ctrl = GcodeController::new(mock, GcodeConfig::default());
        assert!(matches!(ctrl.home(), Err(HalError::Comm(_))));
        assert!(!ctrl.is_homed());

        let empty_mock = MockTransport::with_responses(&[]);
        let mut disconnected = GcodeController::new(empty_mock, GcodeConfig::default());
        assert!(matches!(disconnected.home(), Err(HalError::Comm(_))));
    }

    #[test]
    fn custom_mcodes_and_pick_place_with_dwell_emit_expected_gcode() -> Result<(), HalError> {
        let mock = MockTransport::with_responses(&["ok", "ok", "ok", "ok"]);
        let cfg = GcodeConfig {
            vacuum_on_cmd: "M42 P10 S1".to_string(),
            vacuum_off_cmd: "M42 P10 S0".to_string(),
            actuator_timing: ActuatorTimingConfig {
                pick_dwell_ms: 90,
                place_dwell_ms: 45,
            },
            ..GcodeConfig::default()
        };
        let mut ctrl = GcodeController::new(mock, cfg);

        ctrl.pick_with_dwell()?;
        assert!(ctrl.is_active());
        ctrl.place_with_dwell()?;
        assert!(!ctrl.is_active());

        assert_eq!(
            ctrl.transport.sent,
            vec!["M42 P10 S1", "G4 P90", "M42 P10 S0", "G4 P45"]
        );
        Ok(())
    }

    #[test]
    fn response_line_classifier_and_malformed_m114_handling() {
        assert_eq!(
            parse_gcode_response_line("   ", 'C'),
            GcodeResponseLine::Empty
        );
        assert_eq!(
            parse_gcode_response_line("ok", 'C'),
            GcodeResponseLine::Ok(None)
        );
        assert_eq!(
            parse_gcode_response_line("ok C: X:1.0 Y:2.0 Z:0.0", 'C'),
            GcodeResponseLine::Ok(Some("C: X:1.0 Y:2.0 Z:0.0".to_string()))
        );
        assert_eq!(
            parse_gcode_response_line("ALARM: Hard limit", 'C'),
            GcodeResponseLine::Error("ALARM: Hard limit".to_string())
        );
        assert_eq!(
            parse_gcode_response_line("!! Kill called", 'C'),
            GcodeResponseLine::Error("!! Kill called".to_string())
        );
        assert_eq!(
            parse_gcode_response_line("echo:busy: processing", 'C'),
            GcodeResponseLine::Chatter("echo:busy: processing".to_string())
        );
        assert!(matches!(
            parse_gcode_response_line("X:1.0 Y:2.0 Z:3.0 C:45.0", 'C'),
            GcodeResponseLine::Position(_)
        ));

        // Malformed and non-finite M114 lines must return None cleanly
        assert_eq!(parse_m114_position("X:NaN Y:2.0 Z:0.0", 'C'), None);
        assert_eq!(parse_m114_position("X:1.0 Y:inf Z:0.0", 'C'), None);
        assert_eq!(parse_m114_position("X:abc Y:2.0 Z:0.0", 'C'), None);
        assert_eq!(parse_m114_position("X:1.0 Y:2.0", 'C'), None);
        assert_eq!(parse_m114_position("X:1.0 Y:2.0 Z:0.0 C:NaN", 'C'), None);
    }

    #[test]
    fn gcode_light_channels_clamp_brightness_and_emit_m106_m150() -> Result<(), HalError> {
        let mock = MockTransport::with_responses(&["ok", "ok", "ok", "ok", "ok"]);
        let cfg = GcodeConfig {
            top_light: GcodeLightChannelConfig {
                protocol: GcodeLightProtocol::M106Fan { index: 2 },
                max_brightness: 180,
            },
            bottom_light: GcodeLightChannelConfig {
                protocol: GcodeLightProtocol::M150Led { strip_index: 1 },
                max_brightness: 200,
            },
            ..GcodeConfig::default()
        };
        let mut ctrl = GcodeController::new(mock, cfg);

        // Brightness 250 is clamped to max_brightness (180); disabled channel emits no command yet
        ctrl.set_brightness(CameraChannel::Top, 250)?;
        assert_eq!(ctrl.brightness(CameraChannel::Top), 180);
        assert!(!ctrl.is_enabled(CameraChannel::Top));
        assert!(ctrl.transport.sent.is_empty());

        // Enabling Top emits M106 P2 S180; updating brightness while enabled emits M106 P2 S100
        ctrl.set_enabled(CameraChannel::Top, true)?;
        assert!(ctrl.is_enabled(CameraChannel::Top));
        ctrl.set_brightness(CameraChannel::Top, 100)?;

        // Disabling Top emits M107 P2 while retaining brightness = 100
        ctrl.set_enabled(CameraChannel::Top, false)?;
        assert_eq!(ctrl.brightness(CameraChannel::Top), 100);

        // Bottom M150 LED channel clamps 240 -> 200 and emits M150
        ctrl.set_brightness(CameraChannel::Bottom, 240)?;
        assert_eq!(ctrl.brightness(CameraChannel::Bottom), 200);
        ctrl.set_enabled(CameraChannel::Bottom, true)?;
        ctrl.set_enabled(CameraChannel::Bottom, false)?;

        assert_eq!(
            ctrl.transport.sent,
            vec![
                "M106 P2 S180",
                "M106 P2 S100",
                "M107 P2",
                "M150 R200 U200 B200 P200 S1",
                "M150 R0 U0 B0 P0 S1",
            ]
        );
        Ok(())
    }
}
