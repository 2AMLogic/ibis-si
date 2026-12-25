use std::{
    io::{self, Write},
    process::{Command, Stdio},
};

use ibis_si::link::Netlist;

#[test]
fn ngspice_mismatched_link() {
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
            writeln!(
                io::stderr().lock(),
                "SKIP ngspice_mismatched_link (ngspice missing)"
            )
            .unwrap();
            return;
        }
        Err(err) => panic!("could not run ngspice: {err}"),
    };

    let mut deck = String::from(
        "Mismatched resistive link
Vstep in 0 PULSE(0 1 1n 1p 1p 100n 200n)
Rs in tx 25
Tlink tx 0 rx 0 Z0=50 TD=1n
Rl rx 0 150
.tran 10p 13n 0 10p
",
    );
    // Sample both ends halfway between arrivals (0.5, 1.5, ..., 12.5 ns),
    // clear of the 1 ps rise used to approximate the ideal step in SPICE.
    for ns in 0..13 {
        for node in ["tx", "rx"] {
            deck.push_str(&format!(
                ".measure tran {node}{ns} find v({node}) at={ns}.5n\n"
            ));
        }
    }
    deck.push_str(".end\n");
    child
        .stdin
        .take()
        .unwrap()
        .write_all(deck.as_bytes())
        .unwrap();
    let output = child.wait_with_output().unwrap();
    let stdout = String::from_utf8_lossy(&output.stdout);
    let stderr = String::from_utf8_lossy(&output.stderr);
    assert!(
        output.status.success(),
        "ngspice failed: {stderr}\n{stdout}"
    );

    let net: Netlist = serde_json::from_str(
        r#"{
        "step_s": 1e-10, "samples": 130,
        "nodes": [
            {"name":"tx", "source":{"r_ohm":25, "volts":1, "start":10}},
            {"name":"rx", "r_ohm":150}
        ],
        "lines": [{"from":"tx", "to":"rx", "z_ohm":50, "delay_s":1e-9}]
    }"#,
    )
    .unwrap();
    let w = net.simulate().unwrap();
    for ns in 0..13 {
        for node in ["tx", "rx"] {
            let key = format!("{node}{ns}");
            let reference: f64 = stdout
                .lines()
                .filter_map(|line| line.split_once('='))
                .find(|(name, _)| name.trim() == key)
                .unwrap_or_else(|| panic!("missing {key}: {stderr}\n{stdout}"))
                .1
                .trim()
                .parse()
                .unwrap();
            let sample = w.volts[node][10 * ns + 5];
            // Absolute volts, allowing for .measure's six significant digits.
            assert!(
                (sample - reference).abs() < 1e-5,
                "{node} at {ns}.5 ns: {sample} V vs {reference} V"
            );
        }
    }
}
