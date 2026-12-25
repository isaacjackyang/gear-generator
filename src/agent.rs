//! Agent-facing interfaces: the command line (JSON in / JSON out) and an MCP
//! server over stdio.

use crate::calc::plan;
use crate::model::{format_note, write_file, Draft, Format, Report};
use crate::params::*;
use crate::render::{render_png, View};
use crate::sizing::reachable;
use schemars::JsonSchema;
use serde::de::DeserializeOwned;
use serde::Deserialize;
use serde_json::{json, Value};
use std::io::{BufRead, Write};
use std::path::{Path, PathBuf};

pub const VERSION: &str = env!("CARGO_PKG_VERSION");

/// Text of a file or pipe. Windows PowerShell writes redirected output as UTF-16.
fn decode(bytes: &[u8]) -> Result<String, String> {
    let utf16 = |to_u16: fn([u8; 2]) -> u16| {
        let units: Vec<u16> = bytes[2..].chunks_exact(2).map(|c| to_u16([c[0], c[1]])).collect();
        String::from_utf16(&units).map_err(|e| e.to_string())
    };
    match bytes {
        [0xFF, 0xFE, ..] => utf16(u16::from_le_bytes),
        [0xFE, 0xFF, ..] => utf16(u16::from_be_bytes),
        [0xEF, 0xBB, 0xBF, rest @ ..] => String::from_utf8(rest.to_vec()).map_err(|e| e.to_string()),
        _ => String::from_utf8(bytes.to_vec()).map_err(|e| e.to_string()),
    }
}

fn parse_spec(text: &str) -> Result<GearSpec, String> {
    serde_json::from_str(text).map_err(|e| format!("spec JSON: {e}"))
}

/// Read a spec from a file path, "-" (stdin) or inline JSON.
pub fn load_spec(arg: &str) -> Result<GearSpec, String> {
    if arg == "-" {
        let mut b = Vec::new();
        std::io::Read::read_to_end(&mut std::io::stdin(), &mut b).map_err(|e| e.to_string())?;
        parse_spec(&decode(&b)?)
    } else if arg.trim_start().starts_with('{') {
        parse_spec(arg)
    } else {
        read_spec(Path::new(arg))
    }
}

/// Read a parameter file.
pub fn read_spec(path: &Path) -> Result<GearSpec, String> {
    let text = std::fs::read(path).map_err(|e| e.to_string()).and_then(|b| decode(&b));
    parse_spec(&text.map_err(|e| format!("{}: {e}", path.display()))?)
}

/// Write a parameter file, which the window, the command line and the MCP server can read.
pub fn write_spec(spec: &GearSpec, path: &Path) -> Result<(), String> {
    write_file(path, serde_json::to_string_pretty(spec).map_err(|e| e.to_string())?.as_bytes())
}

pub fn schema_of<T: JsonSchema>() -> Value {
    // the defaults of nested objects only repeat what their own definitions say
    let shorten = schemars::transform::RecursiveTransform(|s: &mut schemars::Schema| {
        if s.get("default").is_some_and(|d| d.is_object()) {
            s.remove("default");
        }
    });
    schemars::generate::SchemaSettings::draft2020_12()
        .with_transform(shorten)
        .into_generator()
        .into_root_schema_for::<T>()
        .to_value()
}

/// Report with all numbers rounded to 6 decimals, which is finer than any use of them.
fn rounded(report: &Report) -> Value {
    fn round(v: &mut Value) {
        match v {
            Value::Number(n) if n.is_f64() => *v = json!((n.as_f64().unwrap() * 1e6).round() / 1e6 + 0.0),
            Value::Array(a) => a.iter_mut().for_each(round),
            Value::Object(o) => o.values_mut().for_each(round),
            _ => {}
        }
    }
    let mut v = json!(report);
    round(&mut v);
    v
}

/// All dimensions. The solids are built as well, to measure them, unless that would take long.
pub fn calculate(spec: &GearSpec, tolerance: Option<f64>) -> Result<Value, String> {
    let draft = Draft::new(spec, tolerance)?;
    let mut report = rounded(&if draft.cost.is_large() { draft.report() } else { draft.build()?.report() });
    // what the given teeth allow, as the window shows it
    if spec.assembly.sizing().is_some_and(|s| s.mode == SizingMode::CenterDistance && s.keep_teeth)
        && let Some((lo, hi)) = reachable(spec)
    {
        report["center_distance_range"] = json!([lo, hi]);
    }
    Ok(json!({ "ok": true, "report": report }))
}

pub fn generate(
    spec: &GearSpec,
    out: &Path,
    format: Option<Format>,
    separate: bool,
    round_flexspline: bool,
    tolerance: Option<f64>,
) -> Result<Value, String> {
    // before a large model is built for nothing
    if separate && round_flexspline {
        return Err("separate 與 round_flexspline 只能選一個 (separate and round_flexspline exclude each other)".into());
    }
    let format = format.or_else(|| Format::from_path(out)).unwrap_or(Format::Step);
    let mut path = out.to_path_buf();
    if path.extension().is_none() {
        path.set_extension(format.ext());
    }
    let m = Draft::new(spec, tolerance)?.build()?;
    let files = if round_flexspline { m.export_round_flexspline(&path, format) } else { m.export(&path, format, separate) }?;
    let files: Vec<String> = files.iter().map(|p| absolute(p)).collect();
    let mut report = m.report();
    report.warnings.extend(format_note(&m.plan, format));
    Ok(json!({ "ok": true, "format": format.ext(), "files": files, "report": rounded(&report) }))
}

fn absolute(p: &Path) -> String {
    let s = std::fs::canonicalize(p).unwrap_or_else(|_| p.to_path_buf()).display().to_string();
    s.trim_start_matches(r"\\?\").to_string()
}

/// Path given by an agent. It may not know the name of the user: `~` stands for the home folder.
fn agent_path(p: &str) -> PathBuf {
    let rest = p.strip_prefix("~/").or_else(|| p.strip_prefix("~\\"));
    match (rest, std::env::home_dir()) {
        (Some(rest), Some(home)) => home.join(rest),
        _ => p.into(),
    }
}

/// How an agent starts this very program as an MCP server: the settings most of them read, and
/// the command that registers it in Claude Code.
pub fn connection() -> [String; 2] {
    let exe = std::env::current_exe().map_or_else(|_| "gear-gen.exe".into(), |p| p.display().to_string());
    let command = json!(exe);
    let settings = format!(
        r#"{{
  "mcpServers": {{
    "gear-gen": {{
      "command": {command},
      "args": ["mcp"]
    }}
  }}
}}"#
    );
    [settings, format!("claude mcp add --scope user gear-gen -- \"{exe}\" mcp")]
}

/// Picture size of `gear-gen render` and the gear_render tool.
pub const PICTURE_SIZE: (usize, usize) = (1024, 768);

/// Shaded preview picture. Returns the PNG data and a JSON summary; also saves it if `out` is given.
pub fn picture(spec: &GearSpec, view: View, size: (usize, usize), out: Option<&Path>) -> Result<(Vec<u8>, Value), String> {
    let draft = Draft::new(spec, None)?;
    if !draft.cost.can_be_shown() {
        return Err(format!("模型太大，無法畫成預覽圖 (too large for a picture)。{}", draft.cost.describe()));
    }
    let m = draft.build()?;
    let png = render_png(&m, view, size.0, size.1, true)?;
    let mut info = json!({ "ok": true, "notes": m.msg.notes, "warnings": m.msg.warnings });
    if let Some(p) = out {
        write_file(p, &png)?;
        info["file"] = absolute(p).into();
    }
    Ok((png, info))
}

fn base64(data: &[u8]) -> String {
    const ABC: &[u8; 64] = b"ABCDEFGHIJKLMNOPQRSTUVWXYZabcdefghijklmnopqrstuvwxyz0123456789+/";
    let mut out = String::with_capacity(data.len().div_ceil(3) * 4);
    for c in data.chunks(3) {
        let n = (c[0] as u32) << 16 | (*c.get(1).unwrap_or(&0) as u32) << 8 | *c.get(2).unwrap_or(&0) as u32;
        for k in 0..4 {
            out.push(if k <= c.len() { ABC[(n >> (18 - 6 * k)) as usize & 63] as char } else { '=' });
        }
    }
    out
}

// ---------------------------------------------------------------------------
// MCP server

#[derive(Deserialize, JsonSchema)]
#[serde(deny_unknown_fields)]
struct ExampleArgs {
    /// Assembly type: single (one external gear), pair (two external gears), internal (ring gear + pinion),
    /// planetary, rack_pinion (rack + pinion), worm (worm + worm wheel, axes crossed at 90 degrees),
    /// bevel (two straight or spiral bevel gears, intersecting axes), roller_cam (cylindrical cam with a
    /// spiral groove that turns a flat disc with standing rollers, axes crossed at 90 degrees), strain_wave
    /// (harmonic drive: elliptical wave generator with a flexible bearing, flexspline and circular spline) or
    /// strain_wave_lite (the same with an arm and two ordinary ball bearings instead of the ellipse).
    kind: AssemblyKind,
}

#[derive(Deserialize, JsonSchema)]
#[serde(deny_unknown_fields)]
struct CalcArgs {
    /// Gear spec (start from gear_example). Units: mm and degrees.
    spec: GearSpec,
}

#[derive(Deserialize, JsonSchema)]
#[serde(deny_unknown_fields)]
struct GenArgs {
    /// Gear spec, same format as in gear_calculate.
    #[schemars(with = "serde_json::Map<String, Value>")]
    spec: GearSpec,
    /// Absolute output file path, e.g. C:/work/gear.step or ~/Desktop/gear.step (~ is the user's
    /// home folder). The extension picks the format when `format` is omitted.
    output_path: String,
    /// step (exact B-rep solid, for CAD) or stl (triangle mesh, for 3D printing).
    #[serde(default)]
    format: Option<Format>,
    /// true: one file per part at the origin (<name>_<part>.ext);
    /// false (default): one file with all parts in their meshing positions.
    #[serde(default)]
    separate: bool,
    /// true: write only the flexspline of a strain_wave or strain_wave_lite set, in the round shape in which it is
    /// made (in an assembly file it is bent by the wave generator). Not together with `separate`.
    #[serde(default)]
    round_flexspline: bool,
    /// Mesh chord tolerance for STL in mm (default 1% of the module).
    #[serde(default)]
    tolerance: Option<f64>,
}

#[derive(Deserialize, JsonSchema)]
#[serde(deny_unknown_fields)]
struct RenderArgs {
    /// Gear spec, same format as in gear_calculate.
    #[schemars(with = "serde_json::Map<String, Value>")]
    spec: GearSpec,
    #[serde(default)]
    view: View,
    /// Optional path of a PNG file to save the picture to as well.
    #[serde(default)]
    output_path: Option<String>,
}

#[derive(Deserialize, JsonSchema)]
#[serde(deny_unknown_fields)]
struct LoadArgs {
    /// Absolute path of the parameter file (JSON); ~ is the user's home folder.
    path: String,
}

#[derive(Deserialize, JsonSchema)]
#[serde(deny_unknown_fields)]
struct SaveArgs {
    /// Gear spec, same format as in gear_calculate.
    #[schemars(with = "serde_json::Map<String, Value>")]
    spec: GearSpec,
    /// Absolute path of the parameter file to write, e.g. C:/work/gear.json; ~ is the user's home folder.
    output_path: String,
}

const INSTRUCTIONS: &str = "Involute gear generator. Workflow: 1) gear_example to get a valid spec for \
the wanted assembly type (single, pair, internal, planetary, rack_pinion, worm: worm and worm wheel, bevel: \
bevel gears, whose axes intersect, roller_cam: cam with a spiral groove and a disc with rollers, strain_wave: harmonic \
drive, strain_wave_lite: harmonic drive with two ordinary ball bearings); 2) edit it (module, face_width, \
helix_angle / herringbone, hubs, stepped shafts in one piece with a gear (shaft_left, shaft_right: any number of \
sections with diameter and length, from the gear outwards), bore round/square/hex, through or blind, set screws, \
spokes (of external gears; dimensions that are 0 are chosen automatically; thinner ones are centered, flush with the \
left or the right face, or have an offset), chamfer on the left and / or right end face at the tooth tips or along the whole tooth outline). A gear set gets \
its size in one of two ways: by teeth (sizing.mode teeth: set teeth and profile_shift of the gears, the center \
distance follows) or by center distance (sizing.mode center_distance: set center_distance and ratio, then teeth \
and profile shifts are chosen so that the distance is met exactly; keep_teeth true uses your teeth and adapts \
only the profile shifts). A planetary set gets a planet carrier with carrier.enabled: a plate with pins or holes \
for the planets, a bore and a stepped shaft; dimensions that are 0 are chosen automatically. A rack gets its \
length by teeth or in mm (rack.teeth or rack.length), its total height (rack.height), and its lower part can have \
a shoulder or a recess on each side (rack.left, rack.right). In a worm set worm.starts and wheel.teeth make the \
ratio, worm.pitch_diameter determines the lead angle (helix_angle is not used), and wheel.form chooses teeth that \
wrap around the worm (throated) or a helical gear (cylindrical). Bevel gears have a shaft_angle instead of a center \
distance; their helix_angle is the spiral angle, 0 for straight teeth; left is the back at the large end of the \
teeth, right the front at the small end; they have no chamfers. A roller_cam has no teeth: of `common` only \
helix_hand and backlash count; rollers.count / cam.starts is the ratio, rollers.circle_diameter, diameter and width \
set the size, and dimensions that are 0 are chosen automatically; its disc lies flat with the rollers on top (+Z) \
and the cam above it at -X with its axis along Y. The ratio of both strain wave gears is flexspline.teeth / 2 (the \
circular spline has 2 teeth more); of `common` only module, face_width (length of the flexspline teeth), backlash and, \
for involute teeth, pressure_angle count, the tooth heights are in profile; dimensions that are 0 are chosen \
automatically. flexspline.bottom is a cup, a hat or none (a tube); its output side (+Z) can have a shoulder for a ball \
bearing (flexspline.shoulder, by default for the largest standard bearing that fits), bolt holes, a bore and a stepped \
shaft. strain_wave has an elliptical generator with a flexible bearing around it, strain_wave_lite an arm with two \
ordinary bearings (standard sizes, or your own), which is easy to build but carries less torque; 3) gear_calculate to check teeth, dimensions, center \
distance and warnings, gear_render to look at the result; 4) gear_generate to write STEP (exact solids) or STL. \
All lengths in mm, angles in degrees. Gears lie along Z: left hub and left shaft at z < 0, teeth from z = 0 to \
face_width, right hub and right shaft above; a rack lies at -X with its length along Y, a worm at -X with its axis \
along Y, a bevel pinion at -X with its axis towards that of the gear; all parts of a strain wave gear lie around Z, \
with the open end of the flexspline on the left. Sizes and numbers of teeth \
have no upper limit: gear_calculate works for any gear, and gear_generate only refuses solids that do not fit into \
the memory of this computer. Errors are returned as text explaining what to change. The user may also work in the \
window of this program: gear_load_spec reads the parameter files saved there, gear_save_spec writes files that the \
window opens.";

fn tools() -> Value {
    let read_only = json!({ "readOnlyHint": true, "openWorldHint": false });
    let writes_file = json!({ "readOnlyHint": false, "destructiveHint": true, "idempotentHint": true, "openWorldHint": false });
    json!([
        {
            "name": "gear_example",
            "title": "取得範例參數",
            "description": "Return a complete, valid example gear spec (JSON) for an assembly type. Use it as the starting point for gear_calculate / gear_generate.",
            "inputSchema": schema_of::<ExampleArgs>(),
            "annotations": read_only,
        },
        {
            "name": "gear_calculate",
            "title": "計算齒輪尺寸",
            "description": "Validate a gear spec and compute every gear's dimensions (pitch/base/tip/root diameters, twist; rack: pitch, length, heights; worm: lead and lead angle; bevel gears: cone angles, cone distance, mounting distance; roller cam: groove, engagement, pressure angle, height of the cam axis; planet carrier: plate, pins or holes; strain wave gears: flexspline, circular spline, wave generator or arm, bearings, share of teeth in contact, strain of the flexspline), center distances, working pressure angles, contact ratios, ratio (rack_pinion: travel per turn), part positions and volumes, and check that the teeth do not interfere while turning and that hubs, shafts and carrier do not hit other parts. `notes` lists automatic adjustments, `warnings` problems to fix. Very large gears are calculated without volumes; a note tells how large their files would be. Writes no files.",
            "inputSchema": schema_of::<CalcArgs>(),
            "annotations": read_only,
        },
        {
            "name": "gear_render",
            "title": "產生預覽圖",
            "description": "Return a shaded PNG picture of the gears, to check the design by eye. The gear axis is horizontal and +X (first set-screw hole, second gear of a pair) points up, so a rack lies below its pinion, and a worm or a bevel pinion below its wheel. The disc of a roller cam lies flat. The output side of a strain wave gear is seen in the views iso_back and right.",
            "inputSchema": schema_of::<RenderArgs>(),
            "annotations": { "readOnlyHint": false, "destructiveHint": false, "idempotentHint": true, "openWorldHint": false },
        },
        {
            "name": "gear_generate",
            "title": "輸出 STEP 或 STL",
            "description": "Build the gears and write STEP (exact B-rep solids) or STL (mesh) to output_path, replacing an existing file. Returns the written file paths and the calculation report.",
            "inputSchema": schema_of::<GenArgs>(),
            "annotations": writes_file,
        },
        {
            "name": "gear_load_spec",
            "title": "開啟參數檔",
            "description": "Read a parameter file that the user saved in the window of this program (儲存參數) or that gear_save_spec wrote. Returns the complete gear spec for the other tools.",
            "inputSchema": schema_of::<LoadArgs>(),
            "annotations": read_only,
        },
        {
            "name": "gear_save_spec",
            "title": "儲存參數檔",
            "description": "Check a gear spec and write it to a parameter file (JSON), replacing an existing file. The user can open it in the window of this program (開啟參數) to look at the design or to change it.",
            "inputSchema": schema_of::<SaveArgs>(),
            "annotations": writes_file,
        }
    ])
}

fn text_content(v: &Value) -> Value {
    json!({ "type": "text", "text": serde_json::to_string_pretty(v).unwrap_or_default() })
}

/// Content blocks of a result, and the data in structured form.
type ToolResult = Result<(Vec<Value>, Option<Value>), String>;

/// Nothing if there is no such tool.
fn run_tool(name: &str, mut a: Value) -> Option<ToolResult> {
    fn args<T: DeserializeOwned>(v: Value) -> Result<T, String> {
        serde_json::from_value(v).map_err(|e| format!("arguments: {e}"))
    }
    let data = |r: Result<Value, String>| r.map(|v| (vec![text_content(&v)], Some(v)));
    // some agents pass the spec as text
    if let Some(spec) = a.get("spec").and_then(Value::as_str).and_then(|t| serde_json::from_str::<Value>(t).ok()) {
        a["spec"] = spec;
    }
    Some(match name {
        "gear_example" => data(args(a).map(|a: ExampleArgs| json!(example(a.kind)))),
        "gear_calculate" => data(args(a).and_then(|a: CalcArgs| calculate(&a.spec, None))),
        "gear_generate" => data(
            args(a).and_then(|a: GenArgs| generate(&a.spec, &agent_path(&a.output_path), a.format, a.separate, a.round_flexspline, a.tolerance)),
        ),
        "gear_load_spec" => data(args(a).and_then(|a: LoadArgs| Ok(json!(read_spec(&agent_path(&a.path))?)))),
        "gear_save_spec" => data(args(a).and_then(|a: SaveArgs| {
            let path = agent_path(&a.output_path);
            plan(&a.spec)?;
            write_spec(&a.spec, &path)?;
            Ok(json!({ "ok": true, "file": absolute(&path) }))
        })),
        "gear_render" => args(a).and_then(|a: RenderArgs| {
            let out = a.output_path.as_deref().map(agent_path);
            let (png, info) = picture(&a.spec, a.view, PICTURE_SIZE, out.as_deref())?;
            let image = json!({ "type": "image", "data": base64(&png), "mimeType": "image/png" });
            // not in structured form: clients that prefer it would leave out the picture
            Ok((vec![image, text_content(&info)], None))
        }),
        _ => return None,
    })
}

fn call_tool(params: &Value) -> Result<Value, (i64, String)> {
    let name = params.get("name").and_then(|v| v.as_str()).unwrap_or("");
    let a = params.get("arguments").cloned().unwrap_or(json!({}));
    let res = std::panic::catch_unwind(|| run_tool(name, a))
        .unwrap_or_else(|_| Some(Err("internal error while building the model".into())));
    match res {
        None => Err((-32602, format!("Unknown tool: {name}"))),
        Some(Ok((content, data))) => {
            let mut r = json!({ "content": content, "isError": false });
            if let Some(v) = data {
                r["structuredContent"] = v;
            }
            Ok(r)
        }
        Some(Err(e)) => Ok(json!({ "content": [{ "type": "text", "text": format!("Error: {e}") }], "isError": true })),
    }
}

/// Protocol revisions whose tool messages this server speaks, newest first.
const PROTOCOLS: [&str; 4] = ["2025-11-25", "2025-06-18", "2025-03-26", "2024-11-05"];

fn handle(msg: &Value) -> Option<Value> {
    let id = msg.get("id").cloned()?;
    let method = msg.get("method").and_then(|v| v.as_str()).unwrap_or("");
    let params = msg.get("params").cloned().unwrap_or(json!({}));
    let res: Result<Value, (i64, String)> = match method {
        "initialize" => Ok(json!({
            "protocolVersion": params
                .get("protocolVersion")
                .and_then(|v| v.as_str())
                .filter(|v| PROTOCOLS.contains(v))
                .unwrap_or(PROTOCOLS[0]),
            "capabilities": { "tools": { "listChanged": false } },
            "serverInfo": { "name": "gear-gen", "title": "齒輪產生器 Gear Generator", "version": VERSION },
            "instructions": INSTRUCTIONS
        })),
        "ping" => Ok(json!({})),
        "tools/list" => Ok(json!({ "tools": tools() })),
        "tools/call" => call_tool(&params),
        "resources/list" => Ok(json!({ "resources": [] })),
        "prompts/list" => Ok(json!({ "prompts": [] })),
        _ => Err((-32601, format!("Method not found: {method}"))),
    };
    Some(match res {
        Ok(r) => json!({ "jsonrpc": "2.0", "id": id, "result": r }),
        Err((code, m)) => json!({ "jsonrpc": "2.0", "id": id, "error": { "code": code, "message": m } }),
    })
}

pub fn run_mcp() -> std::io::Result<()> {
    serve(std::io::stdin().lock(), std::io::stdout().lock())
}

/// Answers messages, one per line, until the input ends.
fn serve(mut input: impl BufRead, mut out: impl Write) -> std::io::Result<()> {
    let mut line = Vec::new();
    while input.read_until(b'\n', &mut line)? > 0 {
        let reply = match serde_json::from_slice::<Value>(&line) {
            _ if line.trim_ascii().is_empty() => None,
            Ok(Value::Array(batch)) => {
                let replies: Vec<Value> = batch.iter().filter_map(handle).collect();
                (!replies.is_empty()).then_some(Value::Array(replies))
            }
            Ok(v) => handle(&v),
            Err(e) => Some(json!({ "jsonrpc": "2.0", "id": null, "error": { "code": -32700, "message": e.to_string() } })),
        };
        if let Some(r) = reply {
            writeln!(out, "{r}")?;
            out.flush()?;
        }
        line.clear();
    }
    Ok(())
}

#[cfg(test)]
mod tests {
    use super::*;

    fn call(name: &str, arguments: Value) -> Value {
        let msg = json!({ "jsonrpc": "2.0", "id": 1, "method": "tools/call", "params": { "name": name, "arguments": arguments } });
        handle(&msg).unwrap()["result"].clone()
    }

    #[test]
    fn window_and_agent_exchange_parameter_files() {
        let dir = std::env::temp_dir().join(format!("gear-gen-agent-{}", std::process::id()));
        let path = dir.join("new folder").join("齒輪 1.json");
        let mut spec = call("gear_example", json!({ "kind": "internal" }))["structuredContent"].clone();
        spec["common"]["module"] = 1.5.into();
        // some agents send the spec as text
        for spec in [spec.clone(), spec.to_string().into()] {
            let r = call("gear_save_spec", json!({ "spec": spec, "output_path": path }));
            assert_eq!(r["isError"], false, "{r}");
            assert!(Path::new(r["structuredContent"]["file"].as_str().unwrap()).is_file());
        }
        let r = call("gear_load_spec", json!({ "path": path }));
        assert_eq!(r["structuredContent"], spec);

        // nothing is written for gears that cannot be made
        spec["assembly"]["pinion"]["teeth"] = 39.into();
        let bad = dir.join("bad.json");
        let r = call("gear_save_spec", json!({ "spec": spec, "output_path": bad }));
        assert_eq!((r["isError"].as_bool(), bad.exists()), (Some(true), false), "{r}");
        assert_eq!(call("gear_load_spec", json!({ "path": bad }))["isError"], true);
        std::fs::remove_dir_all(dir).unwrap();
    }

    #[test]
    fn the_settings_for_agents_are_valid() {
        let v: Value = serde_json::from_str(&connection()[0]).unwrap();
        let server = &v["mcpServers"]["gear-gen"];
        assert_eq!(Path::new(server["command"].as_str().unwrap()), std::env::current_exe().unwrap());
        assert_eq!(server["args"], json!(["mcp"]));
    }

    #[test]
    fn the_home_folder_can_be_abbreviated() {
        let home = std::env::home_dir().unwrap();
        assert_eq!(agent_path("~/Desktop/a.step"), home.join("Desktop/a.step"));
        assert_eq!(agent_path("~\\a.step"), home.join("a.step"));
        for p in ["C:/work/~/a.step", "~a.step", "a.step"] {
            assert_eq!(agent_path(p), Path::new(p));
        }
    }

    #[test]
    fn the_server_survives_bad_input() {
        let ping = |id: u32| format!("{}\r\n", json!({ "jsonrpc": "2.0", "id": id, "method": "ping" })).into_bytes();
        let unknown = json!({ "jsonrpc": "2.0", "id": 2, "method": "tools/call", "params": { "name": "gear", "arguments": {} } });
        let input = [
            &ping(1)[..],
            b"not json\n\n",
            b"{\"jsonrpc\":\"2.0\",\"id\":7,\"method\":\"\xff\"}\n",
            b"{\"jsonrpc\":\"2.0\",\"method\":\"notifications/initialized\"}\n",
            format!("{unknown}\n").as_bytes(),
            &ping(3),
        ]
        .concat();
        let mut out = Vec::new();
        serve(&input[..], &mut out).unwrap();
        let replies: Vec<Value> = String::from_utf8(out).unwrap().lines().map(|l| serde_json::from_str(l).unwrap()).collect();
        let summary: Vec<_> = replies.iter().map(|r| (r["id"].as_u64(), r["error"]["code"].as_i64())).collect();
        assert_eq!(summary, [(Some(1), None), (None, Some(-32700)), (None, Some(-32700)), (Some(2), Some(-32602)), (Some(3), None)]);
    }

    #[test]
    fn spec_files_in_any_windows_encoding() {
        let json = serde_json::to_string(&example(AssemblyKind::Pair)).unwrap();
        let le: Vec<u8> = [0xFF, 0xFE].into_iter().chain(json.encode_utf16().flat_map(u16::to_le_bytes)).collect();
        let be: Vec<u8> = [0xFE, 0xFF].into_iter().chain(json.encode_utf16().flat_map(u16::to_be_bytes)).collect();
        let bom: Vec<u8> = [0xEF, 0xBB, 0xBF].into_iter().chain(json.bytes()).collect();
        for b in [json.clone().into_bytes(), le, be, bom] {
            assert_eq!(decode(&b).unwrap(), json);
        }
    }

    #[test]
    fn base64_padding() {
        assert_eq!(["", "f", "fo", "foo", "foob"].map(|s| base64(s.as_bytes())), ["", "Zg==", "Zm8=", "Zm9v", "Zm9vYg=="]);
    }

    #[test]
    fn example_then_calculate_then_render() {
        let mut spec = call("gear_example", json!({ "kind": "planetary" }))["structuredContent"].clone();
        spec["common"]["helix_angle"] = 25.into();
        spec["common"]["herringbone"] = true.into();
        let r = call("gear_calculate", json!({ "spec": spec }));
        assert_eq!(r["isError"], false, "{r}");
        assert_eq!(r["structuredContent"]["report"]["parts"].as_array().unwrap().len(), 5);
        let r = call("gear_render", json!({ "spec": spec, "view": "left" }));
        assert_eq!(r["content"][0]["mimeType"], "image/png");
        assert!(r["content"][0]["data"].as_str().unwrap().starts_with("iVBORw0KGgo"));
        assert!(r.get("structuredContent").is_none());
    }

    #[test]
    fn a_set_can_be_designed_from_its_center_distance() {
        let mut spec = json!({
            "assembly": { "type": "pair", "sizing": { "center_distance": 50, "ratio": 2.5 } }
        });
        let calculate = |spec: &Value| {
            let r = call("gear_calculate", json!({ "spec": spec }));
            assert_eq!(r["isError"], false, "{r}");
            r["structuredContent"]["report"].clone()
        };
        // without the mode the numbers have no effect, which the report points out
        let r = calculate(&spec);
        assert_eq!(r["meshes"][0]["center_distance"], 40.0);
        assert!(r["notes"].to_string().contains("set sizing.mode to center_distance"), "{r}");

        spec["assembly"]["sizing"]["mode"] = "center_distance".into();
        let r = calculate(&spec);
        assert_eq!(r["meshes"][0]["center_distance"], 50.0);
        assert_eq!([&r["parts"][0]["teeth"], &r["parts"][1]["teeth"]], [14, 35]);
        assert_eq!(r["ratio"]["value"], 2.5);

        spec["assembly"]["sizing"]["keep_teeth"] = true.into();
        spec["assembly"]["pinion"] = json!({ "teeth": 16 });
        spec["assembly"]["gear"] = json!({ "teeth": 33 });
        let r = calculate(&spec);
        assert_eq!(r["meshes"][0]["center_distance"], 50.0);
        assert_eq!([&r["parts"][0]["teeth"], &r["parts"][1]["teeth"]], [16, 33]);
        let range: Vec<f64> = serde_json::from_value(r["center_distance_range"].clone()).unwrap();
        assert!(range[0] < 49.5 && range[1] > 50.0, "{range:?}");
    }

    #[test]
    fn a_rack_with_chamfers_and_both_kinds_of_sides() {
        let mut spec = call("gear_example", json!({ "kind": "rack_pinion" }))["structuredContent"].clone();
        spec["assembly"]["rack"] = json!({
            "length": 120,
            "height": 16,
            "left": { "shape": "shoulder", "height": 4, "depth": 5 },
            "right": { "shape": "recess", "height": 3, "depth": 2 },
            "chamfer": { "left": true, "size": 0.4, "edges": "profile" }
        });
        let r = call("gear_calculate", json!({ "spec": spec }));
        assert_eq!(r["isError"], false, "{r}");
        let report = &r["structuredContent"]["report"];
        let rack = &report["parts"][1];
        assert_eq!([&rack["kind"], &rack["teeth"], &rack["length"], &rack["height"], &rack["pitch_line_height"]], [&json!("rack"), &json!(19), &json!(120.0), &json!(16.0), &json!(14.0)]);
        // from the shoulder to the right face
        assert_eq!([&rack["bbox_min"][2], &rack["bbox_max"][2]], [-5.0, 10.0]);
        assert_eq!(report["ratio"]["value"], (40.0 * std::f64::consts::PI * 1e6).round() / 1e6);
        assert_eq!(report["warnings"], json!([]));

        spec["assembly"]["rack"]["right"]["height"] = 12.into();
        let r = call("gear_calculate", json!({ "spec": spec }));
        assert!(r["content"][0]["text"].as_str().unwrap().contains("rack.right.height must be 0.01 to 11.3"), "{r}");
    }

    #[test]
    fn a_carrier_with_a_stepped_shaft_and_a_long_sun() {
        let mut spec = call("gear_example", json!({ "kind": "planetary" }))["structuredContent"].clone();
        assert_eq!(spec["assembly"]["carrier"]["enabled"], false);
        spec["assembly"]["carrier"] = json!({
            "enabled": true,
            "thickness": 6,
            "seat_diameter": 4.5,
            "bore": { "enabled": true, "shape": "hex", "size": 6, "depth": 15, "side": "right" },
            "shaft": [{ "diameter": 20, "length": 5 }, { "diameter": 12, "length": 18 }]
        });
        spec["assembly"]["sun"]["shaft_left"] = json!([{ "diameter": 18, "length": 4 }, { "diameter": 10, "length": 20 }]);
        let r = call("gear_calculate", json!({ "spec": spec }));
        assert_eq!(r["isError"], false, "{r}");
        let report = &r["structuredContent"]["report"];
        assert_eq!(report["warnings"], json!([]));
        let (sun, carrier) = (&report["parts"][0], &report["parts"][5]);
        assert_eq!([&sun["name"], &sun["bbox_min"][2]], [&json!("sun"), &json!(-24.0)]);
        assert_eq!([&carrier["name"], &carrier["kind"], &carrier["seat"]], ["carrier", "carrier", "pin"]);
        assert_eq!(carrier["seat_count"], 3);
        assert_eq!([&carrier["plate_thickness"], &carrier["seat_diameter"], &carrier["seat_circle_diameter"], &carrier["pin_length"]], [6.0, 4.5, 60.0, 10.5]);
        // half a millimeter beside the planets
        assert_eq!(carrier["position"], json!([0.0, 0.0, 10.5]));
        assert_eq!([&carrier["bbox_min"][2], &carrier["bbox_max"][2]], [-10.5, 29.0]);
        assert!(carrier.get("teeth").is_none() && carrier["volume_mm3"].as_f64().unwrap() > 1e4);

        // one file for each kind of part
        let dir = std::env::temp_dir().join("gear-gen-carrier-test");
        let r = call("gear_generate", json!({ "spec": spec, "output_path": dir.join("set.step"), "separate": true }));
        let files: Vec<String> = serde_json::from_value(r["structuredContent"]["files"].clone()).unwrap();
        let names = files.iter().map(|f| Path::new(f).file_name().unwrap().to_str().unwrap().to_string()).collect::<Vec<_>>();
        assert_eq!(names, ["sun", "planet", "ring", "carrier"].map(|n| format!("set_{n}.step")));
        std::fs::remove_dir_all(&dir).unwrap();

        spec["assembly"]["carrier"]["shaft"][1]["diameter"] = json!(-1);
        let r = call("gear_calculate", json!({ "spec": spec }));
        assert!(r["content"][0]["text"].as_str().unwrap().contains("carrier.shaft[1].diameter must be at least 0.01"), "{r}");
    }

    #[test]
    fn worm_and_bevel_sets() {
        let part = |r: &Value, i: usize| r["structuredContent"]["report"]["parts"][i].clone();
        let mut spec = call("gear_example", json!({ "kind": "worm" }))["structuredContent"].clone();
        spec["assembly"]["worm"]["starts"] = 2.into();
        spec["assembly"]["worm"]["pitch_diameter"] = 24.into();
        spec["common"]["helix_angle"] = 15.into();
        let r = call("gear_calculate", json!({ "spec": spec }));
        assert_eq!(r["isError"], false, "{r}");
        assert_eq!([&part(&r, 0)["kind"], &part(&r, 1)["kind"]], ["worm", "worm_wheel"]);
        // atan(2 x 2 / 24), whatever the helix angle
        assert_eq!([&part(&r, 0)["lead_angle_deg"], &part(&r, 0)["axis"]], [&json!(9.462322), &json!([0.0, 1.0, 0.0])]);
        let report = &r["structuredContent"]["report"];
        assert_eq!([&report["meshes"][0]["center_distance"], &report["ratio"]["value"]], [42.0, 15.0]);
        assert!(report["notes"].to_string().contains("helix_angle and herringbone are unused for worm sets"), "{report}");

        let mut spec = call("gear_example", json!({ "kind": "bevel" }))["structuredContent"].clone();
        spec["common"]["helix_angle"] = 35.into();
        spec["assembly"]["shaft_angle"] = 75.into();
        let r = call("gear_calculate", json!({ "spec": spec }));
        assert_eq!(r["isError"], false, "{r}");
        assert_eq!([&part(&r, 0)["kind"], &part(&r, 0)["helix_hand"], &part(&r, 1)["helix_hand"]], ["bevel", "right", "left"]);
        let report = &r["structuredContent"]["report"];
        assert_eq!([&report["meshes"][0]["shaft_angle_deg"], &report["ratio"]["value"]], [75.0, 2.0]);
        assert!(report["meshes"][0].get("center_distance").is_none() && report["notes"] == json!([]), "{report}");
        let angles = [0, 1].map(|i| part(&r, i)["pitch_angle_deg"].as_f64().unwrap());
        assert!((angles[0] + angles[1] - 75.0).abs() < 2e-6 && angles[0] < angles[1], "{angles:?}");

        // what bevel gears do not have
        for (field, value) in [("sizing", json!({})), ("center_distance", json!(50))] {
            let mut bad = spec.clone();
            bad["assembly"][field] = value;
            let r = call("gear_calculate", json!({ "spec": bad }));
            assert!(r["content"][0]["text"].as_str().unwrap().contains("unknown field"), "{r}");
        }
        spec["assembly"]["shaft_angle"] = 160.into();
        let r = call("gear_calculate", json!({ "spec": spec }));
        assert!(r["content"][0]["text"].as_str().unwrap().contains("shaft_angle too large"), "{r}");
    }

    #[test]
    fn strain_wave_sets() {
        let named = |r: &Value, name: &str| {
            let parts = r["structuredContent"]["report"]["parts"].as_array().unwrap().clone();
            parts.into_iter().find(|p| p["name"] == name).unwrap_or_else(|| panic!("no {name}"))
        };
        let mut spec = call("gear_example", json!({ "kind": "strain_wave" }))["structuredContent"].clone();
        spec["assembly"]["flexspline"]["teeth"] = 160.into();
        spec["assembly"]["flexspline"]["shoulder"] = json!({ "enabled": true, "diameter": 40, "length": 9 });
        let r = call("gear_calculate", json!({ "spec": spec }));
        assert_eq!(r["isError"], false, "{r}");
        let (flexspline, report) = (named(&r, "flexspline"), &r["structuredContent"]["report"]);
        assert_eq!([&flexspline["shoulder_diameter"], &flexspline["shoulder_length"]], [40.0, 9.0], "{flexspline}");
        assert_eq!([&report["ratio"]["value"], &report["meshes"][0]["ratio_with_fixed_flexspline"]], [80.0, 81.0], "{report}");
        assert_eq!(named(&r, "circular_spline")["teeth"], 162);

        let mut spec = call("gear_example", json!({ "kind": "strain_wave_lite" }))["structuredContent"].clone();
        spec["assembly"]["bearings"] = json!({ "enabled": true, "inner_diameter": 10, "outer_diameter": 26, "width": 8 });
        let r = call("gear_calculate", json!({ "spec": spec }));
        assert_eq!(r["isError"], false, "{r}");
        assert_eq!(named(&r, "flexspline")["shoulder_bearing"], "6806");
        assert_eq!(r["structuredContent"]["report"]["meshes"][0]["bearing_distance"], 32.7, "{r}");
        assert!(r["structuredContent"]["report"]["notes"].to_string().contains("standard deep groove ball bearings 6000"), "{r}");

        // the round flexspline alone, and not together with the other parts
        let dir = std::env::temp_dir().join("gear-gen-round-flexspline-test");
        let mut args = json!({ "spec": spec, "output_path": dir.join("flex.stl"), "round_flexspline": true });
        let r = call("gear_generate", args.clone());
        assert_eq!(r["structuredContent"]["files"].as_array().map(Vec::len), Some(1), "{r}");
        std::fs::remove_dir_all(&dir).unwrap();
        args["separate"] = true.into();
        let r = call("gear_generate", args);
        assert!(r["isError"] == true && r.to_string().contains("exclude each other") && !dir.exists(), "{r}");

        // both sides can be looked at, and nothing that does not exist is accepted
        let r = call("gear_render", json!({ "spec": spec, "view": "iso_back" }));
        assert_eq!(r["isError"], false, "{r}");
        spec["assembly"]["flexspline"]["shoulder"]["bearing"] = "6805".into();
        let r = call("gear_calculate", json!({ "spec": spec }));
        assert!(r["content"][0]["text"].as_str().unwrap().contains("unknown field"), "{r}");
    }

    #[test]
    fn misspelled_fields_are_reported() {
        for spec in [
            json!({ "common": { "helix": 15 } }),
            json!({ "assembly": { "type": "single", "gear": { "tooth": 30 } } }),
            json!({ "assembly": { "type": "pair", "wheel": { "teeth": 30 } } }),
            json!({ "modul": 2 }),
        ] {
            let r = call("gear_calculate", json!({ "spec": spec }));
            assert_eq!(r["isError"], true, "{spec}");
            assert!(r["content"][0]["text"].as_str().unwrap().contains("unknown field"), "{r}");
        }
    }

    #[test]
    fn herringbone_without_angle_is_an_error() {
        let r = call("gear_calculate", json!({ "spec": { "common": { "herringbone": true } } }));
        assert!(r["content"][0]["text"].as_str().unwrap().contains("helix_angle"), "{r}");
    }
}
