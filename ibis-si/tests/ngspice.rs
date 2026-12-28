use std::{
    io::{self, Write},
    process::{Command, Stdio},
};

use ibis_si::link::{Netlist, Package, Receiver};
use ibis_si::model::{Corner, Corners, IvPoint, Model};

/// Run `deck` in ngspice and return its output, or `None` after a named
/// skip when the program is missing outside CI.
fn ngspice(deck: &str, test: &str) -> Option<String> {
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
fn measured(stdout: &str, key: &str) -> f64 {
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

/// A clamp table as the link reads it, in pad volts, as an ngspice
/// behavioural source at `node`: the same piecewise-linear current, flat
/// beyond the table's ends.
fn clamp_source(name: &str, node: &str, points: &[(f64, f64)]) -> String {
    let slope = |k: usize| (points[k + 1].1 - points[k].1) / (points[k + 1].0 - points[k].0);
    let (first, last) = (points[0], points[points.len() - 1]);
    let v = format!("v({node})");
    let mut terms = vec![format!(
        "{:e} + {:e}*({v} - {:e}) - {:e}*uramp({:e} - {v})",
        first.1,
        slope(0),
        first.0,
        slope(0),
        first.0
    )];
    let signed = |value: f64, body: String| {
        if value < 0.0 {
            format!("- {:e}*{body}", -value)
        } else {
            format!("+ {:e}*{body}", value)
        }
    };
    for (k, point) in points.iter().enumerate().take(points.len() - 1).skip(1) {
        terms.push(signed(
            slope(k) - slope(k - 1),
            format!("uramp({v} - {:e})", point.0),
        ));
    }
    let end = points.len() - 2;
    terms.push(signed(-slope(end), format!("uramp({v} - {:e})", last.0)));
    format!("B{name} {node} 0 I = {}\n", terms.join(" "))
}

/// A receiver with diode-like clamps: `Is · (exp(∆V/nVt) − 1)` for a pad
/// `∆V` beyond each rail, sampled where each turns on, and 2 pF at the die.
/// Current is positive into the die, so the ground clamp's is negative.
fn diode_clamps() -> Model {
    let (saturation, nv_t) = (1e-9, 0.05);
    let diode = |delta: f64| saturation * ((delta / nv_t).exp() - 1.0);
    let offsets = [1.2, 1.0, 0.9, 0.8, 0.7, 0.5, 0.2];
    // [GND Clamp] is ground-referenced: its voltages are the pad's.
    // [POWER Clamp] is supply-relative: Vcc less the pad voltage.
    let gnd: Vec<IvPoint> = offsets
        .iter()
        .rev()
        .map(|&d| (-d, -diode(d)))
        .chain([(0.0, 0.0), (3.3, 0.0)])
        .map(|(v, i)| IvPoint {
            voltage: v,
            current: Corners::uniform(i),
        })
        .collect();
    let power: Vec<IvPoint> = [(0.0, 0.0)]
        .into_iter()
        .chain(offsets.iter().map(|&d| (-d, diode(d))))
        .map(|(v, i)| IvPoint {
            voltage: v,
            current: Corners::uniform(i),
        })
        .collect();
    Model {
        voltage_range: Some(Corners::uniform(3.3)),
        c_comp: Some(Corners::uniform(2e-12)),
        gnd_clamp: Some(gnd),
        power_clamp: Some(power),
        ..Model::default()
    }
}

type Curve = Vec<(f64, f64)>;

/// The clamp tables of `model` in pad volts, in ascending order, for ngspice.
fn clamp_points(model: &Model) -> (Curve, Curve) {
    let read = |table: &[IvPoint], reference: f64, supply_relative| {
        let mut points: Curve = table
            .iter()
            .map(|p| {
                let pad = if supply_relative {
                    reference - p.voltage
                } else {
                    reference + p.voltage
                };
                (pad, p.current.typ.unwrap())
            })
            .collect();
        points.sort_by(|a, b| a.0.total_cmp(&b.0));
        points
    };
    (
        read(model.gnd_clamp.as_ref().unwrap(), 0.0, false),
        read(model.power_clamp.as_ref().unwrap(), 3.3, true),
    )
}

#[test]
fn ngspice_mismatched_link() {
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
    let Some(stdout) = ngspice(&deck, "ngspice_mismatched_link") else {
        return;
    };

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
            let reference = measured(&stdout, &key);
            let sample = w.volts[node][10 * ns + 5];
            // Absolute volts, allowing for .measure's six significant digits.
            assert!(
                (sample - reference).abs() < 1e-5,
                "{node} at {ns}.5 ns: {sample} V vs {reference} V"
            );
        }
    }
}

#[test]
fn ngspice_overdriven_line_into_diode_clamps() {
    // A −5 V step through 25 ohms launches −3.3 V down a 50 ohm line into
    // a receiver whose clamps turn on about a volt beyond each rail. The
    // open end would reach −6.7 V; the ground clamp holds it near −1 V and
    // the line rings between the clamps and the mismatched source.
    let (step, samples, every) = (5e-12, 1600, 20);
    let mut deck = String::from(
        "Overdriven link into diode clamps
Vstep in 0 PULSE(0 -5 1n 1p 1p 100n 200n)
Rs in tx 25
Tlink tx 0 rx 0 Z0=50 TD=1n
Ccomp rx 0 2p
.options reltol=1e-7 abstol=1e-12 vntol=1e-10
.tran 2.5p 8n 0 2.5p
",
    );
    let model = diode_clamps();
    let (gnd, power) = clamp_points(&model);
    deck.push_str(&clamp_source("gnd", "rx", &gnd));
    deck.push_str(&clamp_source("pwr", "rx", &power));
    // Every 0.1 ns at the link's sample midpoints.
    for i in 0..samples / every {
        deck.push_str(&format!(
            ".measure tran rx{i} find v(rx) at={:e}\n",
            (i * every) as f64 * step + 0.5 * step
        ));
    }
    deck.push_str(".end\n");
    let Some(stdout) = ngspice(&deck, "ngspice_overdriven_line_into_diode_clamps") else {
        return;
    };

    let net: Netlist = serde_json::from_str(&format!(
        r#"{{
        "step_s": {step:e}, "samples": {samples},
        "nodes": [
            {{"name":"tx", "source":{{"r_ohm":25, "volts":-5, "start":{}}}}},
            {{"name":"rx"}}
        ],
        "lines": [{{"from":"tx", "to":"rx", "z_ohm":50, "delay_s":1e-9}}]
    }}"#,
        samples / 8
    ))
    .unwrap();
    let receiver = Receiver {
        node: "rx",
        model: &model,
        corner: Corner::Typ,
        package: None,
        vinl: None,
        vinh: None,
    };
    let wave = net.simulate_with(None, &[receiver]).unwrap();
    let mut worst = 0.0_f64;
    // The wave lands at 2 ns and the comparisons start 0.1 ns after that,
    // clear of the first interval, where ngspice's own step control errs
    // most: −0.13 V where the closed-form RC charging gives the link's −0.16 V.
    let landed = (2e-9 / (every as f64 * step)) as usize;
    for i in landed + 1..samples / every {
        let reference = measured(&stdout, &format!("rx{i}"));
        let sample = wave.volts["rx"][i * every];
        worst = worst.max((sample - reference).abs());
    }
    // ngspice integrates the same piecewise-linear clamps on a 1.25 ps
    // grid; the midpoint rule on 5 ps, whose error at the clamp's turn-on
    // is second order in the step. The measured worst disagreement is 1.6e-3 V.
    assert!(worst < 4e-3, "worst {worst:e} V");
    // The clamp did its work: the pin never approached the open end's −6.7 V.
    let lowest = wave.volts["rx"].iter().cloned().fold(0.0, f64::min);
    assert!((-2.0..-0.5).contains(&lowest), "{lowest}");
    assert!(wave.receivers["rx"].clamp_peak_a > 0.1);
    // The clamp did its work: the pin never approached the open end's −6.7 V.
    let lowest = wave.volts["rx"].iter().cloned().fold(0.0, f64::min);
    assert!((-2.0..-0.5).contains(&lowest), "{lowest}");
    assert!(wave.receivers["rx"].clamp_peak_a > 0.1);
}

#[test]
fn ngspice_receiver_with_a_package() {
    // The receiver's die, 2 pF, sits behind 0.5 ohm and 3 nH, with 2 pF at
    // the pin. A 1 V step through 25 ohms reaches it at 1 ns and the
    // package rings at the pin and at the die.
    let (step, samples, every) = (5e-12, 1600, 20);
    let package = Package {
        r_ohm: 0.5,
        l_h: 3e-9,
        c_f: 2e-12,
    };
    let mut deck = String::from(
        "Receiver behind a package
Vstep in 0 PULSE(0 1 1n 1p 1p 100n 200n)
Rs in tx 25
Tlink tx 0 rx 0 Z0=50 TD=1n
Cpkg rx 0 2p
Rpkg rx d1 0.5
Lpkg d1 die 3n
Ccomp die 0 2p
.options reltol=1e-7 abstol=1e-15 vntol=1e-10
.tran 1.25p 8n 0 1.25p
",
    );
    for i in 0..samples / every {
        let time = (i * every) as f64 * step + 0.5 * step;
        for node in ["rx", "die"] {
            deck.push_str(&format!(
                ".measure tran {node}{i} find v({node}) at={time:e}\n"
            ));
        }
    }
    deck.push_str(".end\n");
    let Some(stdout) = ngspice(&deck, "ngspice_receiver_with_a_package") else {
        return;
    };

    let net: Netlist = serde_json::from_str(&format!(
        r#"{{
        "step_s": {step:e}, "samples": {samples},
        "nodes": [
            {{"name":"tx", "source":{{"r_ohm":25, "volts":1, "start":200}}}},
            {{"name":"rx"}}
        ],
        "lines": [{{"from":"tx", "to":"rx", "z_ohm":50, "delay_s":1e-9}}]
    }}"#,
    ))
    .unwrap();
    let model = Model {
        voltage_range: Some(Corners::uniform(3.3)),
        c_comp: Some(Corners::uniform(2e-12)),
        ..Model::default()
    };
    let receiver = Receiver {
        node: "rx",
        model: &model,
        corner: Corner::Typ,
        package: Some(package),
        vinl: Some(0.8),
        vinh: None,
    };
    let wave = net.simulate_with(None, &[receiver]).unwrap();
    let mut worst = [0.0_f64; 2];
    // The wave lands at 2 ns; the comparisons start 0.1 ns after that, clear
    // of the interval in which ngspice's own step control errs most.
    let landed = (2e-9 / (every as f64 * step)) as usize;
    for i in landed + 1..samples / every {
        for (j, (node, trace)) in [("rx", &wave.volts["rx"]), ("die", &wave.die_volts["rx"])]
            .into_iter()
            .enumerate()
        {
            let reference = measured(&stdout, &format!("{node}{i}"));
            worst[j] = worst[j].max((trace[i * every] - reference).abs());
        }
    }
    // ngspice integrates on a 1.25 ps grid; the midpoint rule on 5 ps.
    // The package's 490 ps ring is the fastest thing here, and in the
    // 300 ps after the wave lands, where the die rises 1.2 V, each errs
    // by second order in its step. The measured worst disagreement is
    // 2e-3 V at the pin and 3e-3 V at the die there, and 2e-4 V after it.
    assert!(worst[0] < 5e-3 && worst[1] < 5e-3, "worst {worst:?}");
    // The wave lands at 2 ns and the die rises through Vinl within 300 ps.
    let crossings = wave.receivers["rx"].vinl.as_ref().unwrap();
    assert!(crossings.total >= 1);
    assert!(
        (2e-9..2.3e-9).contains(&crossings.times_s[0].time_s),
        "{:?}",
        crossings.times_s
    );
    assert!(crossings.times_s[0].rising);
}
