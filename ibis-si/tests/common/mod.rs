//! The `ngspice` oracle shared by the test targets that compare against it.

use std::{
    io::{self, Write},
    process::{Command, Stdio},
};

/// Run `deck` in ngspice and return its output, or `None` after a named
/// skip when the program is missing outside CI.
pub fn ngspice(deck: &str, test: &str) -> Option<String> {
    let mut child = match Command::new("ngspice")
        .args(["-n", "-b"])
        .env("LC_ALL", "C")
        .stdin(Stdio::piped())
        .stdout(Stdio::piped())
        .stderr(Stdio::piped())
        .spawn()
    {
        Ok(child) => child,
        Err(err) if err.kind() == io::ErrorKind::NotFound && std::env::var_os("CI").is_none() => {
            // Write directly so libtest shows the skip even without --nocapture.
            writeln!(io::stderr().lock(), "SKIP {test} (ngspice missing)").unwrap();
            return None;
        }
        Err(err) => panic!("could not run ngspice: {err}"),
    };
    child
        .stdin
        .take()
        .unwrap()
        .write_all(deck.as_bytes())
        .unwrap();
    let output = child.wait_with_output().unwrap();
    let stdout = String::from_utf8_lossy(&output.stdout).to_string();
    let stderr = String::from_utf8_lossy(&output.stderr);
    assert!(
        output.status.success(),
        "ngspice failed: {stderr}\n{stdout}"
    );
    Some(stdout)
}

/// The value of the `.measure` named `key` in ngspice's output.
pub fn measured(stdout: &str, key: &str) -> f64 {
    stdout
        .lines()
        .filter_map(|line| line.split_once('='))
        .find(|(name, _)| name.trim() == key)
        .unwrap_or_else(|| panic!("missing {key}: {stdout}"))
        .1
        .trim()
        .parse()
        .unwrap()
}
