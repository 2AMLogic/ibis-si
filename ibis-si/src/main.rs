//! JSON inspection of the file structure defined by IBIS 7.2 §§3–6.1, with
//! its unmet requirements and the checker's findings and skips.

use ibis_si::parse::{parse, Check, IbisFile};
use serde::Serialize;
use std::io::{self, Write};
use std::process::ExitCode;

#[derive(Serialize)]
struct Inspection<'a> {
    ok: bool,
    #[serde(flatten)]
    file: IbisFile<'a>,
    check: Check,
}

/// `ok` is false when the reader reports an error or a violation, or the
/// checker a finding. A skipped check does not fail the file. The checker runs on the models
/// the reader produced, whether or not it reports an error.
fn inspect(input: &[u8], mut output: impl Write) -> io::Result<ExitCode> {
    let (read, file) = match parse(input) {
        Ok(file) => (true, file),
        Err(error) => (false, *error.partial),
    };
    let check = file.check();
    let ok = read && file.violations.is_empty() && check.findings.total == 0;
    serde_json::to_writer(&mut output, &Inspection { ok, file, check })?;
    writeln!(output)?;
    output.flush()?;
    Ok(if ok {
        ExitCode::SUCCESS
    } else {
        ExitCode::FAILURE
    })
}

fn main() -> ExitCode {
    let args: Vec<_> = std::env::args_os().skip(1).collect();
    if args.len() != 2 || args[0] != "inspect" {
        eprintln!("usage: ibis-si inspect <file>");
        return ExitCode::from(2);
    }
    match std::fs::read(&args[1])
        .and_then(|bytes| inspect(&bytes, io::BufWriter::new(io::stdout().lock())))
    {
        Ok(code) => code,
        Err(error) => {
            eprintln!("ibis-si: {error}");
            ExitCode::from(2)
        }
    }
}
