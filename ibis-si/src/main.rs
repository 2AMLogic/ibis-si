//! JSON inspection of the file structure defined by IBIS 7.2 §§3–6.1.

use ibis_si::parse::{parse, IbisFile};
use serde::Serialize;
use std::io::{self, Write};
use std::process::ExitCode;

#[derive(Serialize)]
struct Inspection<'a> {
    ok: bool,
    #[serde(flatten)]
    file: IbisFile<'a>,
}

fn inspect(input: &[u8], mut output: impl Write) -> io::Result<ExitCode> {
    let (ok, file) = match parse(input) {
        Ok(file) => (true, file),
        Err(error) => (false, *error.partial),
    };
    serde_json::to_writer(&mut output, &Inspection { ok, file })?;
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
