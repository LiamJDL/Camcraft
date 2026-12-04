//! `check_machine` (#2592): the program played on the machine file's own model with the setup's own fixtures, stock,
//! part and tools on it, every hit and near miss named by its NC line (`crate::machine_check`).
//!
//! Provenance: our own tool surface over `crate::machine_check`.

use std::path::{Path, PathBuf};

use serde_json::{json, Map, Value};

use super::setup_tools::obj;
use super::tools::{opt_str, req_str, Tool};
use crate::script::Env;

/// The findings a reply lists before it only counts them.
const LISTED: usize = 100;

pub(super) const TOOLS: &[Tool] = &[Tool {
    name: "check_machine",
    description: "Play the program on the machine file's own model (its urdf and machine_checks) with the tools the program uses, as the collision laws judge them, and the fixtures, stock and part of one setup, and name every hit and near miss by NC line: the head, spindle and holder against the trunnion, platter, fixtures and part, the cutter against the fixtures, the tool change's swing. The program is the document's own post (nothing written) or an NC file. The control's half comes from a job file: each work offset as X Y Z A B, the trunnion's offset (trunnion.wcs, default G57) and the tool lengths (tool_offsets; a tool without one is the holder top over its tip). Returns setup, hits, near_misses, assumed_zone_findings (warnings on the machine file's assumed parts, never hits), notes, summary and the first findings (the hits, then the near misses, then the assumed zones'); rows: true adds one row per hit (line, obstacle, element, depth).",
    schema,
    run: check_machine,
}];

fn schema() -> Value {
    obj(
        json!({
            "job": { "type": "string", "description": "The job file: work offsets, the trunnion's offset, tool lengths." },
            "machine": { "type": "string", "description": "A machine file with a machine model; omitted = the mounted machine's file (a relative path is read from the project's folder)." },
            "setup": { "type": "string", "description": "The setup whose fixtures, stock and part are placed; omitted = the setup of the program's first operation." },
            "program": { "type": "string", "description": "An NC file to play instead of the document's own post." },
            "near_mm": { "type": "number", "description": "Name every run closer than this, mm (default 5)." },
            "rows": { "type": "boolean", "description": "Add hits_tsv: one row per hit." }
        }),
        &["job"],
    )
}

fn check_machine(env: &mut Env, a: &Map<String, Value>) -> Result<Value, String> {
    let near = match a.get("near_mm") {
        None | Some(Value::Null) => 5.0,
        Some(v) => v.as_f64().filter(|n| n.is_finite() && *n >= 0.0).ok_or("\"near_mm\" must be a number of mm, 0 or more")?,
    };
    let rows = match a.get("rows") {
        None | Some(Value::Null) => false,
        Some(v) => v.as_bool().ok_or("\"rows\" must be true or false")?,
    };
    let folder = env.doc_path.as_deref().and_then(Path::parent).map(Path::to_path_buf);
    let machine: PathBuf = match opt_str(a, "machine")? {
        Some(m) => PathBuf::from(m),
        None => {
            let mounted = crate::machine::document_of(&env.world).0;
            if mounted.is_empty() {
                return Err("no machine is mounted - give machine".into());
            }
            let p = PathBuf::from(mounted);
            match &folder {
                Some(f) if p.is_relative() => f.join(p),
                _ => p,
            }
        }
    };
    let program = match opt_str(a, "program")? {
        Some(p) => Some(std::fs::read_to_string(p).map_err(|e| format!("program {p}: {e}"))?),
        None => None,
    };
    let c = crate::machine_check::check(&env.world, &machine, Path::new(req_str(a, "job")?), opt_str(a, "setup")?, program, near)?;
    let mut out = json!({
        "machine": machine.display().to_string(),
        "setup": c.setup,
        "hits": c.hits,
        "near_misses": c.near,
        "assumed_zone_findings": c.warned,
        "notes": c.notes,
        "summary": c.summary,
        "findings": c.findings.iter().take(LISTED).collect::<Vec<_>>(),
        "findings_total": c.findings.len(),
    });
    if rows {
        out["hits_tsv"] = json!(c.hits_tsv);
    }
    Ok(out)
}
