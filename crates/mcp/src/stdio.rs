//! Stdio JSON-RPC 2.0 transport for [`crate`].
//!
//! Reads newline-delimited JSON-RPC 2.0 requests from a [`BufRead`] stream and writes
//! JSON-RPC 2.0 responses to a [`Write`] stream, supporting `initialize`, `ping`,
//! `tools/list`, and `tools/call`.

use crate::{dispatch_tool, list_tools, McpError};
use fastpnp_engine::Engine;
use fastpnp_hal::{Actuator, MotionController};
use serde_json::{json, Value};
use std::io::{self, BufRead, Write};

const JSONRPC_PARSE_ERROR: i64 = -32700;
const JSONRPC_INVALID_REQUEST: i64 = -32600;
const JSONRPC_METHOD_NOT_FOUND: i64 = -32601;
const JSONRPC_INVALID_PARAMS: i64 = -32602;

/// Serves MCP JSON-RPC 2.0 requests over a buffered reader and writer until EOF.
pub fn serve_stdio<R, W, C>(
    mut reader: R,
    mut writer: W,
    engine: &mut Engine,
    controller: &mut C,
) -> io::Result<()>
where
    R: BufRead,
    W: Write,
    C: MotionController + Actuator,
{
    let mut line = String::new();
    loop {
        line.clear();
        let bytes_read = reader.read_line(&mut line)?;
        if bytes_read == 0 {
            break;
        }
        let trimmed = line.trim();
        if trimmed.is_empty() {
            continue;
        }
        if let Some(response) = handle_json_rpc_line(trimmed, engine, controller) {
            let encoded = serde_json::to_string(&response).map_err(io::Error::other)?;
            writeln!(writer, "{encoded}")?;
            writer.flush()?;
        }
    }
    Ok(())
}

/// Processes a single JSON-RPC 2.0 request line and returns an optional response.
///
/// Notifications (requests without an `id` field) return `None`.
pub fn handle_json_rpc_line<C>(line: &str, engine: &mut Engine, controller: &mut C) -> Option<Value>
where
    C: MotionController + Actuator,
{
    let req: Value = match serde_json::from_str(line) {
        Ok(value) => value,
        Err(err) => {
            return Some(json_rpc_error(
                Value::Null,
                JSONRPC_PARSE_ERROR,
                format!("Parse error: {err}"),
            ));
        }
    };

    let Some(obj) = req.as_object() else {
        return Some(json_rpc_error(
            Value::Null,
            JSONRPC_INVALID_REQUEST,
            "Invalid Request: expected JSON object",
        ));
    };

    let id = obj.get("id").cloned();
    if obj.get("jsonrpc").and_then(Value::as_str) != Some("2.0") {
        return Some(json_rpc_error(
            id.unwrap_or(Value::Null),
            JSONRPC_INVALID_REQUEST,
            "Invalid Request: jsonrpc must be \"2.0\"",
        ));
    }

    let Some(method) = obj.get("method").and_then(Value::as_str) else {
        return Some(json_rpc_error(
            id.unwrap_or(Value::Null),
            JSONRPC_INVALID_REQUEST,
            "Invalid Request: missing string method",
        ));
    };

    // JSON-RPC notifications omit `id` and expect no response.
    let request_id = id?;
    let params = obj.get("params").cloned().unwrap_or_else(|| json!({}));

    let response = match method {
        "initialize" => json_rpc_result(
            request_id,
            json!({
                "protocolVersion": "2024-11-05",
                "capabilities": {
                    "tools": {}
                },
                "serverInfo": {
                    "name": "fastpnp-mcp",
                    "version": env!("CARGO_PKG_VERSION")
                }
            }),
        ),
        "ping" => json_rpc_result(request_id, json!({})),
        "tools/list" => {
            let tools: Vec<Value> = list_tools()
                .into_iter()
                .map(|tool| {
                    json!({
                        "name": tool.name,
                        "description": tool.description,
                        "inputSchema": {
                            "type": "object"
                        }
                    })
                })
                .collect();
            json_rpc_result(request_id, json!({ "tools": tools }))
        }
        "tools/call" => handle_tools_call(request_id, params, engine, controller),
        other => json_rpc_error(
            request_id,
            JSONRPC_METHOD_NOT_FOUND,
            format!("Method not found: '{other}'"),
        ),
    };

    Some(response)
}

fn handle_tools_call<C>(
    request_id: Value,
    params: Value,
    engine: &mut Engine,
    controller: &mut C,
) -> Value
where
    C: MotionController + Actuator,
{
    let Some(name) = params.get("name").and_then(Value::as_str) else {
        return json_rpc_error(
            request_id,
            JSONRPC_INVALID_PARAMS,
            "Invalid params: missing tool 'name'",
        );
    };

    let arguments = params
        .get("arguments")
        .cloned()
        .unwrap_or_else(|| json!({}));

    match dispatch_tool(engine, controller, name, arguments) {
        Ok(result) => {
            let text = serde_json::to_string_pretty(&result).unwrap_or_else(|_| result.to_string());
            json_rpc_result(
                request_id,
                json!({
                    "content": [{
                        "type": "text",
                        "text": text
                    }],
                    "isError": false
                }),
            )
        }
        Err(err @ (McpError::UnknownTool(_) | McpError::InvalidParams(_))) => {
            json_rpc_error(request_id, JSONRPC_INVALID_PARAMS, err.to_string())
        }
        Err(err) => json_rpc_result(
            request_id,
            json!({
                "content": [{
                    "type": "text",
                    "text": err.to_string()
                }],
                "isError": true
            }),
        ),
    }
}

fn json_rpc_result(id: Value, result: Value) -> Value {
    json!({
        "jsonrpc": "2.0",
        "id": id,
        "result": result
    })
}

fn json_rpc_error(id: Value, code: i64, message: impl Into<String>) -> Value {
    json!({
        "jsonrpc": "2.0",
        "id": id,
        "error": {
            "code": code,
            "message": message.into()
        }
    })
}

#[cfg(test)]
mod tests {
    use super::*;
    use fastpnp_hal::SimulatedController;
    use std::io::Cursor;

    #[test]
    fn stdio_serves_initialize_tools_list_and_error_codes() {
        let input = concat!(
            r#"{"jsonrpc":"2.0","id":1,"method":"initialize","params":{}}"#,
            "\n",
            r#"{"jsonrpc":"2.0","method":"notifications/initialized"}"#,
            "\n",
            r#"{"jsonrpc":"2.0","id":2,"method":"tools/list"}"#,
            "\n",
            r#"{"jsonrpc":"2.0","id":3,"method":"unknown/method"}"#,
            "\n",
            "{invalid json}\n",
        );

        let reader = Cursor::new(input.as_bytes());
        let mut output = Vec::new();
        let mut engine = Engine::new("mcp-stdio-test");
        let mut controller = SimulatedController::default();

        let res = serve_stdio(reader, &mut output, &mut engine, &mut controller);
        assert!(res.is_ok());

        let text = String::from_utf8(output).ok().unwrap_or_default();
        let lines: Vec<&str> = text.lines().collect();
        assert_eq!(lines.len(), 4);

        let init: Value = serde_json::from_str(lines[0]).ok().unwrap_or(Value::Null);
        assert_eq!(init["id"], 1);
        assert_eq!(init["result"]["serverInfo"]["name"], "fastpnp-mcp");

        let tools: Value = serde_json::from_str(lines[1]).ok().unwrap_or(Value::Null);
        assert_eq!(tools["id"], 2);
        assert!(tools["result"]["tools"]
            .as_array()
            .is_some_and(|t| !t.is_empty()));

        let unknown: Value = serde_json::from_str(lines[2]).ok().unwrap_or(Value::Null);
        assert_eq!(unknown["id"], 3);
        assert_eq!(unknown["error"]["code"], JSONRPC_METHOD_NOT_FOUND);

        let parse_err: Value = serde_json::from_str(lines[3]).ok().unwrap_or(Value::Null);
        assert_eq!(parse_err["error"]["code"], JSONRPC_PARSE_ERROR);
    }
}
