//! JSON inspection of the file structure defined by IBIS 7.2 §§3–6.1, with
//! the checker's findings and skips, and the simulation of a link from a
//! JSON request.

use ibis_si::parse::{parse, Check, IbisFile};
use ibis_si::request::{self, Outcome};
use serde::Serialize;
use std::ffi::OsStr;
use std::io::{self, Write};
use std::path::Path;
use std::process::ExitCode;

#[derive(Serialize)]
struct Inspection<'a> {
    ok: bool,
    #[serde(flatten)]
    file: IbisFile<'a>,
    check: Check,
}

/// `ok` is false when the reader reports an error or the checker a finding.
/// A skipped check does not fail the file. The checker runs on the models
/// the reader produced, whether or not it reports an error.
fn inspect(input: &[u8], mut output: impl Write) -> io::Result<ExitCode> {
    let (read, file) = match parse(input) {
        Ok(file) => (true, file),
        Err(error) => (false, *error.partial),
    };
    let check = file.check();
    let ok = read && check.findings.total == 0;
    serde_json::to_writer(&mut output, &Inspection { ok, file, check })?;
    writeln!(output)?;
    output.flush()?;
    Ok(if ok {
        ExitCode::SUCCESS
    } else {
        ExitCode::FAILURE
    })
}

/// The report of the run is on stdout, with exit 0. A file the request
/// names that the reader or the checker fails gives its report with exit 1.
/// The complete waveform goes to the file the request names, when it names
/// one, before anything is printed.
fn simulate(path: &OsStr, mut output: impl Write) -> io::Result<ExitCode> {
    let path = Path::new(path);
    let text = std::fs::read_to_string(path).map_err(|error| at("read", path, error))?;
    let base = path.parent().filter(|base| !base.as_os_str().is_empty());
    let outcome = match request::run(&text, base.unwrap_or(Path::new(""))) {
        Ok(outcome) => outcome,
        Err(error) => {
            eprintln!("ibis-si: simulate {}: {error}", path.display());
            return Ok(ExitCode::from(2));
        }
    };
    let code = match &outcome {
        Outcome::Simulated(simulated) => {
            if let Some(file) = &simulated.waveform_file {
                let bytes = serde_json::to_vec(&simulated.waveform)?;
                std::fs::write(file, bytes).map_err(|error| at("write", file, error))?;
            }
            serde_json::to_writer(&mut output, &simulated.report)?;
            ExitCode::SUCCESS
        }
        Outcome::Refused(refused) => {
            serde_json::to_writer(&mut output, refused)?;
            ExitCode::FAILURE
        }
    };
    writeln!(output)?;
    output.flush()?;
    Ok(code)
}

/// An I/O error with the file it is about.
fn at(action: &str, path: &Path, error: io::Error) -> io::Error {
    io::Error::new(
        error.kind(),
        format!("cannot {action} {}: {error}", path.display()),
    )
}

fn main() -> ExitCode {
    const USAGE: &str = "usage: ibis-si inspect <file>\n       ibis-si simulate <request.json>";
    let args: Vec<_> = std::env::args_os().skip(1).collect();
    let result = match args.as_slice() {
        [command, path] if command == "inspect" => std::fs::read(path)
            .and_then(|bytes| inspect(&bytes, io::BufWriter::new(io::stdout().lock()))),
        [command, path] if command == "simulate" => {
            simulate(path, io::BufWriter::new(io::stdout().lock()))
        }
        _ => {
            eprintln!("{USAGE}");
            return ExitCode::from(2);
        }
    };
    match result {
        Ok(code) => code,
        Err(error) => {
            eprintln!("ibis-si: {error}");
            ExitCode::from(2)
        }
    }
}
