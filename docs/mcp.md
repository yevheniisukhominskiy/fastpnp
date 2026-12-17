# FastPnP MCP Server (`fastpnp-mcp`)

`fastpnp-mcp` exposes FastPnP's engine, storage importers, and motion/actuator controls over JSON-RPC 2.0 (`stdio`), so AI agents (Antigravity, Claude, Cursor, etc.) use the exact same `fastpnp-engine::Command` pipeline as the desktop UI and CLI.

## Running over Stdio

```sh
cargo run -p fastpnp-cli -- --mcp
```

The server reads newline-delimited JSON-RPC 2.0 requests from `stdin` and writes responses to `stdout`.

Supported JSON-RPC methods:
- `initialize`
- `ping`
- `tools/list`
- `tools/call`

## Available Tools

| Tool | Description |
| :--- | :--- |
| `get_project_summary` | Inspect project counts, job state, undo/redo availability, and machine position |
| `get_machine_status` | Inspect current machine position, vacuum state, job state, and placement count |
| `list_feeders` | List all configured strip feeders and their pocket indices |
| `add_package` | Register a new `Package` via `Command::AddPackage` |
| `add_part` | Register a new `Part` via `Command::AddPart` |
| `add_feeder` | Register a new `StripFeeder` via `Command::AddFeeder` |
| `import_pos` | Import KiCad `.pos` or CSV placement text into the active board |
| `home` | Home all machine axes |
| `move_to` | Move the head to a target `Location` at `speed_mm_s` |
| `run_job` | Execute Pick & Place cycle for all enabled placements on the active board |
| `undo` | Undo the most recent `Engine` command |
| `redo` | Redo the most recently undone `Engine` command |

## Example Payloads

### `initialize`

```json
{"jsonrpc":"2.0","id":1,"method":"initialize","params":{}}
```

### `tools/call` — `home`

```json
{"jsonrpc":"2.0","id":2,"method":"tools/call","params":{"name":"home","arguments":{}}}
```

### `tools/call` — `move_to`

```json
{
  "jsonrpc": "2.0",
  "id": 3,
  "method": "tools/call",
  "params": {
    "name": "move_to",
    "arguments": {
      "location": { "x": 25.0, "y": 40.0, "z": 0.0, "rotation": 0.0 },
      "speed_mm_s": 80.0
    }
  }
}
```

### `tools/call` — `import_pos`

```json
{
  "jsonrpc": "2.0",
  "id": 4,
  "method": "tools/call",
  "params": {
    "name": "import_pos",
    "arguments": {
      "content": "Ref,Val,Package,PosX,PosY,Rot,Side\nR1,10k,0603,10.0,20.0,90.0,top\n"
    }
  }
}
```

### `tools/call` — `run_job`

```json
{
  "jsonrpc": "2.0",
  "id": 5,
  "method": "tools/call",
  "params": {
    "name": "run_job",
    "arguments": {
      "speed_mm_s": 100.0,
      "safe_z_mm": 5.0
    }
  }
}
```
