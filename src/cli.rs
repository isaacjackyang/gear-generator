//! Command line of both programs. All commands print JSON.

use crate::agent;
use crate::gui;
use crate::model::Format;
use crate::params::{example, AssemblyKind, GearSpec};
use crate::render::View;
use clap::{CommandFactory, Parser, Subcommand};
use std::io::IsTerminal;
use std::path::PathBuf;
use std::process::ExitCode;

/// Involute gear generator: GUI, command line and MCP server.
///
/// Run without arguments to open the GUI. All commands print JSON to stdout.
#[derive(Parser)]
#[command(name = "gear-gen", version, about, long_about = None)]
struct Cli {
    #[command(subcommand)]
    cmd: Option<Cmd>,
}

#[derive(Subcommand)]
enum Cmd {
    /// Open the graphical user interface (default)
    Gui {
        /// Spec to open: JSON file path or inline JSON
        #[arg(long)]
        spec: Option<String>,
        /// Save a picture of the window to this PNG file, then quit
        #[arg(long)]
        screenshot: Option<PathBuf>,
    },
    /// Print an example spec to start from
    Example {
        /// single | pair | internal | planetary | rack_pinion | worm | bevel | roller_cam | strain_wave | strain_wave_lite
        kind: String,
    },
    /// Print the JSON schema of the spec format
    Schema,
    /// Validate a spec and print the calculated dimensions as JSON (no files)
    Info {
        /// Spec: JSON file path, inline JSON, or "-" for stdin
        #[arg(long)]
        spec: String,
    },
    /// Generate STEP or STL file(s) from a spec
    Generate {
        /// Spec: JSON file path, inline JSON, or "-" for stdin
        #[arg(long)]
        spec: String,
        /// Output file (.step/.stp or .stl)
        #[arg(long, short)]
        out: PathBuf,
        /// Output format (default: from the file extension, else step)
        #[arg(long, value_enum)]
        format: Option<Format>,
        /// Write one file per part instead of one assembly file
        #[arg(long)]
        separate: bool,
        /// Write only the flexspline of a strain wave gear, round as it is made, not bent by the wave generator
        #[arg(long, conflicts_with = "separate")]
        round_flexspline: bool,
        /// STL chord tolerance in mm (default: 1% of the module)
        #[arg(long)]
        tolerance: Option<f64>,
    },
    /// Draw a shaded preview picture (PNG)
    Render {
        /// Spec: JSON file path, inline JSON, or "-" for stdin
        #[arg(long)]
        spec: String,
        /// Output PNG file
        #[arg(long, short)]
        out: PathBuf,
        /// View direction
        #[arg(long, value_enum, default_value_t)]
        view: View,
        #[arg(long, default_value_t = agent::PICTURE_SIZE.0)]
        width: usize,
        #[arg(long, default_value_t = agent::PICTURE_SIZE.1)]
        height: usize,
    },
    /// Run as an MCP (Model Context Protocol) server on stdin/stdout
    Mcp,
}

/// Prints JSON. Into a pipe or file only ASCII is written (`\uXXXX`), because programs such as
/// PowerShell decode it with the legacy code page of the console, which would break the JSON.
fn print_json(v: &serde_json::Value) {
    let mut text = serde_json::to_string_pretty(v).unwrap();
    if !std::io::stdout().is_terminal() {
        let escape = |u: &mut u16| format!("\\u{u:04x}");
        text = text
            .chars()
            .map(|c| if c.is_ascii() { c.to_string() } else { c.encode_utf16(&mut [0; 2]).iter_mut().map(escape).collect() })
            .collect();
    }
    println!("{text}");
}

fn print_result(r: Result<serde_json::Value, String>) -> ExitCode {
    match r {
        Ok(v) => {
            print_json(&v);
            ExitCode::SUCCESS
        }
        Err(e) => {
            print_json(&serde_json::json!({ "ok": false, "error": e }));
            ExitCode::FAILURE
        }
    }
}

fn run_gui(opts: gui::Options) -> ExitCode {
    match gui::run(opts) {
        Ok(()) => ExitCode::SUCCESS,
        Err(e) => {
            eprintln!("GUI error: {e}");
            ExitCode::FAILURE
        }
    }
}

/// Is this first argument for the command line, and not the name of a parameter file?
pub fn is_command(arg: &str) -> bool {
    arg.starts_with('-') || arg == "help" || Cli::command().find_subcommand(arg).is_some()
}

/// Runs the command given in the arguments of the program.
pub fn main() -> ExitCode {
    match Cli::parse().cmd {
        None => run_gui(Default::default()),
        Some(Cmd::Gui { spec, screenshot }) => match spec.map(|s| agent::load_spec(&s)).transpose() {
            Ok(spec) => run_gui(gui::Options { spec, screenshot }),
            Err(e) => print_result(Err(e)),
        },
        Some(Cmd::Example { kind }) => print_result(
            AssemblyKind::from_key(&kind)
                .map(|k| serde_json::to_value(example(k)).unwrap())
                .ok_or_else(|| format!("unknown kind '{kind}', use {}", AssemblyKind::ALL.map(AssemblyKind::key).join(" | "))),
        ),
        Some(Cmd::Schema) => print_result(Ok(agent::schema_of::<GearSpec>())),
        Some(Cmd::Info { spec }) => print_result(agent::load_spec(&spec).and_then(|s| agent::calculate(&s, None))),
        Some(Cmd::Generate { spec, out, format, separate, round_flexspline, tolerance }) => print_result(
            agent::load_spec(&spec).and_then(|s| agent::generate(&s, &out, format, separate, round_flexspline, tolerance)),
        ),
        Some(Cmd::Render { spec, out, view, width, height }) => print_result(
            agent::load_spec(&spec)
                .and_then(|s| agent::picture(&s, view, (width, height), Some(&out)))
                .map(|(_, info)| info),
        ),
        Some(Cmd::Mcp) => match agent::run_mcp() {
            Ok(()) => ExitCode::SUCCESS,
            Err(e) => {
                eprintln!("{e}");
                ExitCode::FAILURE
            }
        },
    }
}
