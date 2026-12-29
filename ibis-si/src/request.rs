//! A JSON request for one simulation of a driven link, as the `simulate`
//! command reads it: the `.ibs` files, the driver, the receivers and the
//! netlist.
//!
//! The buffer stays a Rust object, as the [`link`] module says. [`run`]
//! reads the files the request names, resolves each buffer's model, corner,
//! package and thresholds from them, derives the coefficients of the edges
//! the driver plays, and builds the [`link::Driver`] or
//! [`link::PatternDriver`] and the [`link::Receiver`]s the link takes. The
//! paths of the files are relative to the directory of the request unless
//! they are absolute.
//!
//! ```
//! use ibis_si::request::{run, Outcome};
//! # let dir = std::env::temp_dir().join(format!("ibis-si-request-{}", std::process::id()));
//! # std::fs::create_dir_all(&dir).unwrap();
//! # std::fs::write(dir.join("link.ibs"), include_bytes!("../examples/link.ibs")).unwrap();
//! // The example of the README: a port driving a 50 ohm line into its twin.
//! let request = r#"{
//!   "files": ["link.ibs"],
//!   "driver": {
//!     "component": "Port", "pin": "A", "corner": "typ", "node": "tx",
//!     "pattern": {"ui_s": 2e-9, "prbs": {"polynomial": "prbs7", "seed": 1, "length": 16}}
//!   },
//!   "receivers": [{"component": "Port", "pin": "A", "corner": "typ", "node": "rx"}],
//!   "netlist": {
//!     "step_s": 25e-12, "samples": 240,
//!     "nodes": [{"name": "tx"}, {"name": "rx"}],
//!     "lines": [{"from": "tx", "to": "rx", "z_ohm": 50, "delay_s": 1e-9}]
//!   },
//!   "waveform_file": "waveform.json"
//! }"#;
//! let Outcome::Simulated(simulated) = run(request, &dir)? else { panic!("refused") };
//! assert!(simulated.report.ok);
//! // Both edges were solved from two waveforms, and each die sits behind
//! // its package, so the waveform has four traces of 240 samples.
//! assert_eq!(simulated.report.driver.derivation.len(), 2);
//! assert_eq!(simulated.report.waveform.traces, 4);
//! assert_eq!(simulated.waveform.volts["rx"].len(), 240);
//! assert!(simulated.report.receivers["rx"].report.vinl.is_some());
//! assert_eq!(simulated.waveform_file, Some(dir.join("waveform.json")));
//! # std::fs::remove_dir_all(&dir).unwrap();
//! # Ok::<(), ibis_si::request::Error>(())
//! ```
//!
//! A reader error or a checker finding in a file stops the run, and the
//! outcome says so with the line. `ignore_findings` runs despite findings.
//! Every other failure, a request that does not read or writes a field twice,
//! a name the files do not hold or hold twice, a limit or a link that refuses, is an [`Error`] naming the
//! field or the buffer it is about.
//!
//! # The request
//!
//! Every object refuses fields it does not name, so that lossy lines, the
//! statistical eye and equalization can add theirs later without a guess.
//!
//! | Field | Meaning |
//! |---|---|
//! | `files` | 1 to [`MAX_FILES`] paths of `.ibs` files. |
//! | `driver` | The driven node `node`, its `corner`, where its model comes from and what it plays. |
//! | `receivers` | Up to [`MAX_RECEIVERS`], each at a node of its own with its `corner`: an input model, or an I/O or three-state buffer that is off. Omit for none. |
//! | `netlist` | The [`link::Netlist`]: `step_s`, `samples`, `nodes` and `lines`. |
//! | `waveform_file` | Where to write the complete [`link::Waveform`], the bytes [`serde_json::to_vec`] gives. Omit to write none. |
//! | `ignore_findings` | Run although the checker reports a finding. Default false. |
//!
//! The driver and each receiver name their model by a `component` and the
//! `pin` whose model it uses, which also gives the package of that pin in
//! the corner, or by a `model` alone, with no package. When that names a
//! `[Model Selector]`, `select` names the entry: the choice is never made
//! for the request. With several files, `file` names the buffer's; with
//! one, it is understood.
//!
//! The driver plays one `edge`, `rising` or `falling`, from `start_s`, or a
//! `pattern` at a unit interval `ui_s`: the `bits` in order, written as the
//! characters `0` and `1`, or a `prbs` of `length` bits from a `polynomial`
//! of the [`pattern`] module and a `seed`. Both are 1 to [`link::MAX_BITS`]
//! long. The run starts from the DC operating point of the first state.
//!
//! [`pattern`]: crate::pattern

use std::{
    collections::BTreeMap,
    fmt, io,
    path::{Path, PathBuf},
};

use serde::de::Error as _;
use serde::{
    de::{self, DeserializeSeed, IntoDeserializer, MapAccess, SeqAccess, Visitor},
    Deserialize, Serialize,
};
use serde_json::Value;

use crate::buffer::{self, Coefficients};
use crate::check::Edge;
use crate::link::{self, Netlist, Package, Waveform, MAX_BITS};
use crate::model::{Corner, Model};
use crate::parse::{self, Check, IbisFile, ModelSection, Severity, MAX_ITEMS};
use crate::pattern::{Polynomial, Prbs as Register};

/// Maximum size of a request, in bytes. The longest pattern of [`MAX_BITS`]
/// bits written out fits.
pub const MAX_REQUEST_BYTES: usize = 4 * 1024 * 1024;

/// Maximum number of files a request names: one per node.
pub const MAX_FILES: usize = 64;

/// Maximum number of receivers: one per node.
pub const MAX_RECEIVERS: usize = 64;

/// One simulation as the request names it.
#[derive(Debug, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Request {
    /// 1 to [`MAX_FILES`] paths, relative to the request's directory unless
    /// absolute. Each buffer reads its file from this list.
    pub files: Vec<String>,
    pub driver: Driver,
    /// Each at a node of its own, but the driver's.
    #[serde(default)]
    pub receivers: Vec<Receiver>,
    pub netlist: Netlist,
    /// Where to write the complete [`Waveform`], relative to the request's
    /// directory unless absolute. Omit to write none.
    pub waveform_file: Option<String>,
    /// Run although the checker reports a finding in a file.
    #[serde(default)]
    pub ignore_findings: bool,
}

/// The IBIS buffer driving one node.
#[derive(Debug, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Driver {
    /// The driven node, by name.
    pub node: String,
    /// The buffer's file among `files`. Omit when the request names one.
    pub file: Option<String>,
    /// The component whose pin gives the model and the package.
    pub component: Option<String>,
    /// The pin of `component` whose model drives.
    pub pin: Option<String>,
    /// A model by name, without a package.
    pub model: Option<String>,
    /// The entry of the model selector that `pin` or `model` names.
    pub select: Option<String>,
    /// The column the model's tables are read in.
    pub corner: Corner,
    /// One edge, from `start_s`.
    pub edge: Option<Edge>,
    /// The simulation time at which the edge begins. Finite and not negative.
    pub start_s: Option<f64>,
    /// A bit pattern, instead of one edge.
    pub pattern: Option<Pattern>,
}

/// An IBIS buffer loading one node in its non-driving state.
#[derive(Debug, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Receiver {
    /// The loaded node, by name.
    pub node: String,
    /// The buffer's file among `files`. Omit when the request names one.
    pub file: Option<String>,
    /// The component whose pin gives the model and the package.
    pub component: Option<String>,
    /// The pin of `component` whose model loads.
    pub pin: Option<String>,
    /// A model by name, without a package.
    pub model: Option<String>,
    /// The entry of the model selector that `pin` or `model` names.
    pub select: Option<String>,
    /// The column the model's tables are read in.
    pub corner: Corner,
}

/// A bit pattern at a unit interval, its bits written out or generated.
#[derive(Debug, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Pattern {
    /// The unit interval in seconds: finite and positive.
    pub ui_s: f64,
    /// The bits in order, each `0` or `1`.
    pub bits: Option<String>,
    /// A pseudo-random bit sequence instead.
    pub prbs: Option<Prbs>,
}

/// A pseudo-random bit sequence of the [`crate::pattern`] module.
#[derive(Clone, Debug, Deserialize, Serialize)]
#[serde(deny_unknown_fields)]
pub struct Prbs {
    /// The feedback polynomial of the register.
    pub polynomial: Polynomial,
    /// The seed of the register: nonzero and below its `2^n`.
    pub seed: u64,
    /// How many bits to take: 1 to [`MAX_BITS`].
    pub length: usize,
}

/// Read a request of at most [`MAX_REQUEST_BYTES`] and run it, reading the
/// files relative to `base`. A file with a reader error, or with a checker
/// finding unless the request ignores findings, gives [`Outcome::Refused`].
pub fn run(input: &str, base: &Path) -> Result<Outcome, Error> {
    run_with_reader(input, base, |path| std::fs::read(path))
}

/// Run as in [`run`], reading each IBIS file through `read_file`. The reader
/// receives its resolved path and can retain the handle it read for a later
/// comparison with the waveform destination.
pub fn run_with_reader(
    input: &str,
    base: &Path,
    read_file: impl FnMut(&Path) -> io::Result<Vec<u8>>,
) -> Result<Outcome, Error> {
    if input.len() > MAX_REQUEST_BYTES {
        return Err(Error::request(
            "",
            format!("the request exceeds {MAX_REQUEST_BYTES} bytes"),
        ));
    }
    let value = document(input)?;
    let request: Request = Request::deserialize(Located {
        value: &value,
        path: String::new(),
    })?;
    if request.files.is_empty() || request.files.len() > MAX_FILES {
        return Err(Error::request(
            "files",
            format!("name 1 to {MAX_FILES} files"),
        ));
    }
    if request.receivers.len() > MAX_RECEIVERS {
        return Err(Error::request(
            "receivers",
            format!("more than {MAX_RECEIVERS} receivers"),
        ));
    }
    let sources = read(&request.files, base, read_file)?;
    let mut files = Vec::with_capacity(sources.len());
    for source in &sources {
        match parse::parse(&source.bytes) {
            Ok(file) => files.push(file),
            Err(error) => return Ok(Outcome::Refused(Refused::reader(&source.name, &error))),
        }
    }
    if !request.ignore_findings {
        for (source, file) in sources.iter().zip(&files) {
            let check = file.check();
            if check.findings.total > 0 {
                return Ok(Outcome::Refused(Refused::findings(&source.name, check)));
            }
        }
    }
    simulate(&request, &sources, &files, base)
        .map(|simulated| Outcome::Simulated(Box::new(simulated)))
}

/// The JSON document of `input`. A [`Value`] keeps one value per key, so a
/// field written twice is refused here, before one of them is dropped.
fn document(input: &str) -> Result<Value, Error> {
    let mut duplicate = None;
    let mut deserializer = serde_json::Deserializer::from_str(input);
    let value = Unique {
        path: String::new(),
        duplicate: &mut duplicate,
    }
    .deserialize(&mut deserializer)
    .and_then(|value| deserializer.end().map(|()| value));
    value.map_err(|error| match duplicate {
        Some(path) => Error::request(&path, "duplicate field"),
        None => Error::request("", error),
    })
}

/// Builds the [`Value`] at `path`, and names in `duplicate` the path of a key
/// an object repeats.
struct Unique<'a> {
    path: String,
    duplicate: &'a mut Option<String>,
}

impl<'de> DeserializeSeed<'de> for Unique<'_> {
    type Value = Value;

    fn deserialize<D: de::Deserializer<'de>>(self, deserializer: D) -> Result<Value, D::Error> {
        deserializer.deserialize_any(self)
    }
}

impl<'de> Visitor<'de> for Unique<'_> {
    type Value = Value;

    fn expecting(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.write_str("a JSON value")
    }

    fn visit_unit<E>(self) -> Result<Value, E> {
        Ok(Value::Null)
    }

    fn visit_bool<E>(self, value: bool) -> Result<Value, E> {
        Ok(value.into())
    }

    fn visit_i64<E>(self, value: i64) -> Result<Value, E> {
        Ok(value.into())
    }

    fn visit_u64<E>(self, value: u64) -> Result<Value, E> {
        Ok(value.into())
    }

    fn visit_f64<E>(self, value: f64) -> Result<Value, E> {
        Ok(value.into())
    }

    fn visit_str<E>(self, value: &str) -> Result<Value, E> {
        Ok(value.into())
    }

    fn visit_seq<A: SeqAccess<'de>>(self, mut seq: A) -> Result<Value, A::Error> {
        let mut items = Vec::new();
        while let Some(item) = seq.next_element_seed(Unique {
            path: format!("{}[{}]", self.path, items.len()),
            duplicate: &mut *self.duplicate,
        })? {
            items.push(item);
        }
        Ok(Value::Array(items))
    }

    fn visit_map<A: MapAccess<'de>>(self, mut map: A) -> Result<Value, A::Error> {
        let mut entries = serde_json::Map::new();
        while let Some(key) = map.next_key::<String>()? {
            let path = child(&self.path, &key);
            if entries.contains_key(&key) {
                *self.duplicate = Some(path);
                return Err(de::Error::custom("duplicate field"));
            }
            let value = map.next_value_seed(Unique {
                path,
                duplicate: &mut *self.duplicate,
            })?;
            entries.insert(key, value);
        }
        Ok(Value::Object(entries))
    }
}

/// Read every file once, in the order of the request.
fn read(
    files: &[String],
    base: &Path,
    mut read_file: impl FnMut(&Path) -> io::Result<Vec<u8>>,
) -> Result<Vec<Source>, Error> {
    let mut sources: Vec<Source> = Vec::with_capacity(files.len());
    for name in files {
        if sources.iter().any(|source| source.name == name.as_str()) {
            return Err(Error::request("files", format!("names {name:?} twice")));
        }
        let bytes = read_file(&base.join(name)).map_err(|source| Error::Io {
            path: name.clone(),
            source,
        })?;
        sources.push(Source {
            name: name.clone(),
            bytes,
        });
    }
    Ok(sources)
}

/// A file the request names and its bytes.
struct Source {
    name: String,
    bytes: Vec<u8>,
}

/// Resolve the buffers and run the link.
fn simulate(
    request: &Request,
    sources: &[Source],
    files: &[IbisFile<'_>],
    base: &Path,
) -> Result<Simulated, Error> {
    let driver = request.driver.buffer().resolve(sources, files)?;
    let mut buffers = Vec::with_capacity(request.receivers.len());
    for (index, receiver) in request.receivers.iter().enumerate() {
        buffers.push((
            receiver.node.as_str(),
            receiver.buffer(index).resolve(sources, files)?,
        ));
    }
    let receivers: Vec<_> = buffers
        .iter()
        .map(|(node, buffer)| link::Receiver {
            node,
            model: &buffer.tables,
            corner: buffer.corner,
            package: buffer.package,
            vinl: buffer.vinl,
            vinh: buffer.vinh,
        })
        .collect();
    let playback = request.driver.playback()?;
    let netlist = &request.netlist;
    let node = request.driver.node.as_str();
    let model = &driver.tables;
    let mut derivation = Vec::new();
    let (waveform, stimulus) = match playback {
        Playback::Edge { edge, start_s } => {
            let coefficients = driver.derive(edge)?;
            derivation.push(Derivation::of(&coefficients));
            let waveform = netlist
                .simulate_with(
                    Some(&link::Driver {
                        node,
                        model,
                        coefficients: &coefficients,
                        start_s,
                        package: driver.package,
                    }),
                    &receivers,
                )
                .map_err(link)?;
            (
                waveform,
                Stimulus {
                    edge: Some(edge),
                    start_s: Some(start_s),
                    pattern: None,
                },
            )
        }
        Playback::Pattern { ui_s, bits } => {
            let rising = driver.derive(Edge::Rising)?;
            let falling = driver.derive(Edge::Falling)?;
            derivation.push(Derivation::of(&rising));
            derivation.push(Derivation::of(&falling));
            let waveform = netlist
                .drive_pattern_with(
                    link::PatternDriver {
                        node,
                        model,
                        rising: &rising,
                        falling: &falling,
                        bits: &bits,
                        ui_s,
                    },
                    driver.package,
                    &receivers,
                )
                .map_err(link)?;
            let stimulus = Stimulus {
                edge: None,
                start_s: None,
                pattern: Some(Bits {
                    ui_s,
                    bits: bits.len(),
                    prbs: request
                        .driver
                        .pattern
                        .as_ref()
                        .and_then(|pattern| pattern.prbs.clone()),
                }),
            };
            (waveform, stimulus)
        }
    };
    let receivers = buffers
        .into_iter()
        .map(|(node, buffer)| {
            let report = &waveform.receivers[node];
            (
                node.to_owned(),
                ReceiverEntry {
                    file: buffer.file,
                    model: buffer.model,
                    corner: buffer.corner,
                    package: buffer.package,
                    report: report.clone(),
                },
            )
        })
        .collect();
    let report = Report {
        ok: true,
        driver: DriverReport {
            file: driver.file,
            node: request.driver.node.clone(),
            model: driver.model,
            corner: driver.corner,
            package: driver.package,
            stimulus,
            derivation,
        },
        receivers,
        waveform: WaveformSummary {
            samples: netlist.samples,
            traces: waveform.volts.len() + waveform.die_volts.len(),
            file: request.waveform_file.clone(),
        },
    };
    let waveform_file = request.waveform_file.as_ref().map(|file| base.join(file));
    Ok(Simulated {
        report,
        waveform,
        waveform_file,
        inputs: request.files.iter().map(|file| base.join(file)).collect(),
    })
}

/// What the link ran, and what to write of it.
#[derive(Debug)]
pub struct Simulated {
    /// `ok` is true: the report of the run.
    pub report: Report,
    /// The complete waveform, for the file `waveform_file` names.
    pub waveform: Waveform,
    /// The request's `waveform_file` against its directory, when it names one.
    pub waveform_file: Option<PathBuf>,
    /// Paths of the IBIS inputs, resolved against the request directory.
    /// Use [`run_with_reader`] to retain their open handles across renames.
    pub inputs: Vec<PathBuf>,
}

/// The outcome of a request: the run, or why a file stopped it.
#[derive(Debug)]
pub enum Outcome {
    Simulated(Box<Simulated>),
    Refused(Refused),
}

/// The report of a run, on stdout.
#[derive(Debug, Serialize)]
pub struct Report {
    pub ok: bool,
    pub driver: DriverReport,
    /// Each receiver's model and what its die saw, by node name.
    pub receivers: BTreeMap<String, ReceiverEntry>,
    pub waveform: WaveformSummary,
}

#[derive(Debug, Serialize)]
pub struct DriverReport {
    /// The path of the file as the request names it.
    pub file: String,
    pub node: String,
    /// The model that drove, the entry of its selector when there was one.
    pub model: String,
    pub corner: Corner,
    /// The package of the pin the request named, behind which the die sat.
    pub package: Option<Package>,
    /// What the driver played, as the request named it.
    pub stimulus: Stimulus,
    /// The rising edge, and the falling one of a pattern, in that order.
    pub derivation: Vec<Derivation>,
}

/// How the coefficients of one edge were solved.
#[derive(Debug, Serialize)]
pub struct Derivation {
    pub edge: Edge,
    pub method: buffer::Method,
    /// The intervals the waveforms left undetermined.
    pub interpolated: usize,
}

impl Derivation {
    fn of(coefficients: &Coefficients) -> Self {
        Self {
            edge: coefficients.edge,
            method: coefficients.method,
            interpolated: coefficients.interpolated,
        }
    }
}

/// What the driver played.
#[derive(Debug, Serialize)]
pub struct Stimulus {
    #[serde(skip_serializing_if = "Option::is_none")]
    pub edge: Option<Edge>,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub start_s: Option<f64>,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub pattern: Option<Bits>,
}

/// A pattern as played: how many bits, and the register that made them.
#[derive(Debug, Serialize)]
pub struct Bits {
    pub ui_s: f64,
    pub bits: usize,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub prbs: Option<Prbs>,
}

#[derive(Debug, Serialize)]
pub struct ReceiverEntry {
    /// The path of the file as the request names it.
    pub file: String,
    /// The model that loaded, the entry of its selector when there was one.
    pub model: String,
    pub corner: Corner,
    /// The package of the pin the request named, behind which the die sat.
    pub package: Option<Package>,
    /// What the die saw.
    #[serde(flatten)]
    pub report: link::ReceiverReport,
}

#[derive(Debug, Serialize)]
pub struct WaveformSummary {
    /// Intervals per trace.
    pub samples: usize,
    /// One trace per node, and one per die behind a series element.
    pub traces: usize,
    /// Where the waveform was written, as the request names it.
    #[serde(skip_serializing_if = "Option::is_none")]
    pub file: Option<String>,
}

/// Why nothing ran: a file the request names is not OK, as [`IbisFile::check`]
/// and the reader report it.
#[derive(Debug, Serialize)]
pub struct Refused {
    /// Always false.
    pub ok: bool,
    pub error: Cause,
}

/// Which check stopped the run, and what it found.
#[derive(Debug, Serialize)]
pub struct Cause {
    pub kind: CauseKind,
    /// The path of the file as the request names it.
    pub file: String,
    pub message: String,
    /// The reader's errors, the first [`MAX_ITEMS`] with their lines.
    #[serde(skip_serializing_if = "Option::is_none")]
    pub diagnostics: Option<Diagnostics>,
    /// The checker's findings and skips, each with its line.
    #[serde(skip_serializing_if = "Option::is_none")]
    pub check: Option<Check>,
}

#[derive(Debug, Serialize)]
#[serde(rename_all = "snake_case")]
pub enum CauseKind {
    /// The reader reports an error in the file.
    ReaderError,
    /// The checker reports a finding in a model of the file.
    CheckFinding,
}

/// A bounded list of the reader's errors.
#[derive(Debug, Serialize)]
pub struct Diagnostics {
    pub total: usize,
    pub limit: usize,
    pub items: Vec<Diagnostic>,
}

/// One error of the reader.
#[derive(Debug, Serialize)]
pub struct Diagnostic {
    /// One-based line.
    pub line: usize,
    pub keyword: String,
    pub message: String,
}

impl Refused {
    fn reader(file: &str, error: &parse::ParseError<'_>) -> Self {
        let errors: Vec<_> = error
            .partial
            .diagnostics
            .iter()
            .filter(|diagnostic| diagnostic.severity == Severity::Error)
            .collect();
        Self {
            ok: false,
            error: Cause {
                kind: CauseKind::ReaderError,
                file: file.to_owned(),
                message: error.to_string(),
                diagnostics: Some(Diagnostics {
                    total: errors.len(),
                    limit: MAX_ITEMS,
                    items: errors
                        .iter()
                        .take(MAX_ITEMS)
                        .map(|diagnostic| Diagnostic {
                            line: diagnostic.line,
                            keyword: diagnostic.keyword.to_owned(),
                            message: diagnostic.message.clone(),
                        })
                        .collect(),
                }),
                check: None,
            },
        }
    }

    fn findings(file: &str, check: Check) -> Self {
        let total = check.findings.total;
        let first = check
            .findings
            .items
            .first()
            .map_or(0, |finding| finding.line);
        Self {
            ok: false,
            error: Cause {
                kind: CauseKind::CheckFinding,
                file: file.to_owned(),
                message: format!(
                    "the checker reports {total} {}; the first is at line {first}",
                    if total == 1 { "finding" } else { "findings" }
                ),
                diagnostics: None,
                check: Some(check),
            },
        }
    }
}

/// What the driver plays: one edge, or a pattern of bits.
enum Playback {
    Edge { edge: Edge, start_s: f64 },
    Pattern { ui_s: f64, bits: Vec<bool> },
}

impl Driver {
    fn buffer(&self) -> Buffer<'_> {
        Buffer {
            path: "driver".to_owned(),
            driver: true,
            file: self.file.as_deref(),
            component: self.component.as_deref(),
            pin: self.pin.as_deref(),
            model: self.model.as_deref(),
            select: self.select.as_deref(),
            corner: self.corner,
        }
    }

    fn playback(&self) -> Result<Playback, Error> {
        match (self.edge, self.start_s, &self.pattern) {
            (Some(edge), Some(start_s), None) => Ok(Playback::Edge { edge, start_s }),
            (None, None, Some(pattern)) => pattern.bits().map(|bits| Playback::Pattern {
                ui_s: pattern.ui_s,
                bits,
            }),
            _ => Err(Error::request(
                "driver",
                "name one edge with its start_s, or a pattern",
            )),
        }
    }
}

impl Receiver {
    fn buffer(&self, index: usize) -> Buffer<'_> {
        Buffer {
            path: format!("receivers[{index}]"),
            driver: false,
            file: self.file.as_deref(),
            component: self.component.as_deref(),
            pin: self.pin.as_deref(),
            model: self.model.as_deref(),
            select: self.select.as_deref(),
            corner: self.corner,
        }
    }
}

impl Pattern {
    fn bits(&self) -> Result<Vec<bool>, Error> {
        match (&self.bits, &self.prbs) {
            (Some(bits), None) => {
                if bits.is_empty() || !bits.bytes().all(|b| b == b'0' || b == b'1') {
                    return Err(Error::request(
                        "driver.pattern.bits",
                        "write the bits as the characters 0 and 1, at least one",
                    ));
                }
                if bits.len() > MAX_BITS {
                    return Err(Error::request(
                        "driver.pattern.bits",
                        format!("more than {MAX_BITS} bits"),
                    ));
                }
                Ok(bits.bytes().map(|b| b == b'1').collect())
            }
            (None, Some(prbs)) => {
                if prbs.length == 0 || prbs.length > MAX_BITS {
                    return Err(Error::request(
                        "driver.pattern.prbs.length",
                        format!("name 1 to {MAX_BITS} bits"),
                    ));
                }
                let register = Register::new(prbs.polynomial, prbs.seed)
                    .map_err(|error| Error::request("driver.pattern.prbs.seed", error))?;
                Ok(register.take(prbs.length).collect())
            }
            (None, None) => Err(Error::request("driver.pattern", "name bits or a prbs")),
            (Some(_), Some(_)) => Err(Error::request(
                "driver.pattern",
                "name bits or a prbs, not both",
            )),
        }
    }
}

/// Where a buffer's model and package come from, borrowed from the request.
struct Buffer<'a> {
    /// `driver`, or `receivers[i]`: the prefix of its errors.
    path: String,
    driver: bool,
    file: Option<&'a str>,
    component: Option<&'a str>,
    pin: Option<&'a str>,
    model: Option<&'a str>,
    select: Option<&'a str>,
    corner: Corner,
}

/// A buffer's model, package and thresholds as the files state them.
struct Resolved {
    /// The path of the file as the request names it.
    file: String,
    /// The model, the entry of its selector when there was one.
    model: String,
    corner: Corner,
    package: Option<Package>,
    vinl: Option<f64>,
    vinh: Option<f64>,
    tables: Model,
}

impl Resolved {
    fn derive(&self, edge: Edge) -> Result<Coefficients, Error> {
        buffer::derive(&self.tables, self.corner, edge).map_err(|error| {
            Error::Invalid(format!(
                "driver: the {} edge of model {:?} in {}: {error}",
                name(edge),
                self.model,
                self.file
            ))
        })
    }
}

fn name(edge: Edge) -> &'static str {
    match edge {
        Edge::Rising => "rising",
        Edge::Falling => "falling",
    }
}

fn link(error: link::Error) -> Error {
    Error::Invalid(format!("the link: {error}"))
}

impl Buffer<'_> {
    fn resolve(&self, sources: &[Source], files: &[IbisFile<'_>]) -> Result<Resolved, Error> {
        let fail = |message: String| Error::Invalid(format!("{}: {message}", self.path));
        let index = match self.file {
            Some(file) => sources
                .iter()
                .position(|source| source.name == file)
                .ok_or_else(|| {
                    fail(format!(
                        "file {file:?} is not among the files: {}",
                        listed(sources.iter().map(|source| source.name.as_str()))
                    ))
                })?,
            None if sources.len() == 1 => 0,
            None => {
                return Err(fail(format!(
                    "name the file: {}",
                    listed(sources.iter().map(|source| source.name.as_str()))
                )))
            }
        };
        let (source, file) = (&sources[index], &files[index]);
        let fail =
            |message: String| Error::Invalid(format!("{}: {}: {message}", self.path, source.name));
        let (package, name) = match (self.component, self.pin, self.model) {
            (Some(component), Some(pin), None) => {
                let component =
                    named(&file.components, component, |c| c.name, "component").map_err(fail)?;
                let mut found = component
                    .pins
                    .iter()
                    .filter(|candidate| candidate.name == pin);
                let first = found.next().ok_or_else(|| {
                    fail(format!(
                        "component {:?} has no pin {pin:?}{}",
                        component.name,
                        known("its pins are", component.pins.iter().map(|pin| pin.name))
                    ))
                })?;
                if found.next().is_some() {
                    return Err(fail(format!(
                        "component {:?} has two pins named {pin:?}",
                        component.name
                    )));
                }
                let pin = first;
                if component.circuit_call.is_some() {
                    return Err(fail(format!(
                        "component {:?} connects pins to an external circuit with \
                         [Circuit Call], which is not simulated (pin {:?}, model {:?})",
                        component.name, pin.name, pin.model
                    )));
                }
                // The report has no place for where package values came from,
                // or for the coupling a package model's diagonals leave out.
                if let Some(named) = &component.package_model {
                    return Err(fail(format!(
                        "the package of pin {:?}: component {:?} names the package model \
                         {:?} with [Package Model] on line {}, which is not simulated",
                        pin.name, component.name, named.value, named.line
                    )));
                }
                let package = file
                    .package(component, pin, self.corner)
                    .map_err(|error| fail(format!("the package of pin {:?}: {error}", pin.name)))?;
                (Some(package.values), pin.model)
            }
            (None, None, Some(model)) => (None, model),
            _ => return Err(fail("name a component and its pin, or a model".to_owned())),
        };
        let section = self.section(file, name).map_err(fail)?;
        let model_type = section
            .model_type
            .ok_or_else(|| fail(format!("model {:?} states no Model_type", section.name)))?;
        // Simulating the native tables alone would ignore what these state.
        if model_type.ends_with("_diff") {
            return Err(fail(format!(
                "model {:?} is a {model_type} model, a true differential buffer, \
                 which is not simulated",
                section.name
            )));
        }
        let submodels = (!section.submodels.is_empty()).then_some("Add Submodel");
        if let Some(keyword) = section.unread_behaviour.or(submodels) {
            return Err(fail(format!(
                "model {:?} uses [{keyword}], which is not simulated",
                section.name
            )));
        }
        if self.driver && !drivable(model_type) {
            return Err(fail(format!(
                "model {:?} is a {model_type} model, which cannot drive; a driver needs \
                 an Output, I/O, 3-state or open-drain, open-sink or open-source model",
                section.name
            )));
        }
        // The receiver report gives crossings of `vinl` and `vinh`.
        if let Some(keyword) = section.unread_thresholds.filter(|_| !self.driver) {
            return Err(fail(format!(
                "model {:?} states receiver thresholds under [{keyword}], which is not read",
                section.name
            )));
        }
        if !self.driver && !receivable(model_type) {
            return Err(fail(format!(
                "model {:?} is a {model_type} model, which cannot receive; a receiver needs \
                 an Input, I/O, 3-state or I/O open-drain, open-sink or open-source model",
                section.name
            )));
        }
        Ok(Resolved {
            file: source.name.clone(),
            model: section.name.to_owned(),
            corner: self.corner,
            package,
            vinl: section.vinl,
            vinh: section.vinh,
            tables: section.model(&file.submodels),
        })
    }

    /// The model the buffer names, through its selector when it is one.
    fn section<'f>(
        &self,
        file: &'f IbisFile<'f>,
        name: &str,
    ) -> Result<&'f ModelSection<'f>, String> {
        let mut selectors = file.model_selectors.iter().filter(|s| s.name == name);
        let selector = selectors.next();
        if selectors.next().is_some() {
            return Err(format!("two model selectors are named {name:?}"));
        }
        let mut models = file.models.iter().filter(|m| m.name == name);
        let model = models.next();
        if models.next().is_some() {
            return Err(format!("two models are named {name:?}"));
        }
        let entries = || {
            listed(
                selector
                    .into_iter()
                    .flat_map(|selector| selector.entries.iter())
                    .map(|entry| entry.model),
            )
        };
        match (selector, model) {
            (Some(selector), None) => {
                let Some(select) = self.select else {
                    return Err(format!(
                        "the model {name:?} is a model selector; name the model to use \
                         with \"select\": {}",
                        entries()
                    ));
                };
                if !selector.entries.iter().any(|entry| entry.model == select) {
                    return Err(format!(
                        "the model selector {name:?} has no entry {select:?}: {}",
                        entries()
                    ));
                }
                named(&file.models, select, |m| m.name, "model").map_err(|why| {
                    format!("the entry {select:?} of the model selector {name:?}: {why}")
                })
            }
            (None, Some(_)) if self.select.is_some() => Err(format!(
                "{name:?} is a model, not a model selector; \"select\" names an entry of one"
            )),
            (None, Some(model)) => Ok(model),
            (None, None) => Err(format!(
                "no model or model selector is named {name:?}{}",
                known("the models are", file.models.iter().map(|m| m.name))
            )),
            (Some(_), Some(_)) => Err(format!(
                "both a model and a model selector are named {name:?}"
            )),
        }
    }
}

/// Whether a `Model_type` has output tables to drive with, as IBIS 7.2
/// §6.1 gives them: the output, I/O, three-state and open models, and their
/// ECL forms.
fn drivable(model_type: &str) -> bool {
    matches!(
        base(model_type),
        "Output"
            | "I/O"
            | "3-state"
            | "Open_drain"
            | "Open_sink"
            | "Open_source"
            | "I/O_open_drain"
            | "I/O_open_sink"
            | "I/O_open_source"
    )
}

/// Whether a `Model_type` can load a node in its non-driving state: an
/// input, or an I/O, three-state or open I/O model that is off.
fn receivable(model_type: &str) -> bool {
    matches!(
        base(model_type),
        "Input" | "I/O" | "3-state" | "I/O_open_drain" | "I/O_open_sink" | "I/O_open_source"
    )
}

/// A `Model_type` without its `_ECL` suffix.
fn base(model_type: &str) -> &str {
    model_type.trim_end_matches("_ECL")
}

/// The one item of `items` named `name`, or why there is not exactly one.
fn named<'a, T>(
    items: &'a [T],
    name: &str,
    of: fn(&T) -> &'a str,
    kind: &str,
) -> Result<&'a T, String> {
    let mut found = items.iter().filter(|item| of(item) == name);
    let Some(item) = found.next() else {
        return Err(format!(
            "no {kind} is named {name:?}{}",
            known(&format!("the {kind}s are"), items.iter().map(of))
        ));
    };
    if found.next().is_some() {
        return Err(format!("two {kind}s are named {name:?}"));
    }
    Ok(item)
}

/// `; lead: a, b, c` when there are names, and nothing when there are none.
fn known<'a>(lead: &str, names: impl Iterator<Item = &'a str>) -> String {
    let names: Vec<&str> = names.collect();
    if names.is_empty() {
        String::new()
    } else {
        format!("; {lead} {}", listed(names))
    }
}

/// Up to [`MAX_ITEMS`] names, then how many more there are.
fn listed(names: impl IntoIterator<Item = impl AsRef<str>>) -> String {
    let names: Vec<String> = names
        .into_iter()
        .map(|name| name.as_ref().to_owned())
        .collect();
    let shown = names.len().min(MAX_ITEMS);
    let mut text = names[..shown].join(", ");
    if names.len() > shown {
        text.push_str(&format!(" and {} more", names.len() - shown));
    }
    text
}

/// Why a request did not run.
#[derive(Debug)]
pub enum Error {
    /// The request is not valid. `path` names the field it is about, from
    /// the root of the document, and is empty for the whole document.
    Request { path: String, message: String },
    /// A file could not be read.
    Io { path: String, source: io::Error },
    /// The request names nothing the files hold, a limit is exceeded, or a
    /// buffer or the link refuses.
    Invalid(String),
}

impl Error {
    fn request(path: &str, message: impl fmt::Display) -> Self {
        Self::Request {
            path: path.to_owned(),
            message: message.to_string(),
        }
    }

    /// The error at `path`, when it names none yet.
    fn at(self, path: &str) -> Self {
        match self {
            Self::Request { path: at, message } if at.is_empty() => Self::Request {
                path: path.to_owned(),
                message,
            },
            other => other,
        }
    }
}

impl fmt::Display for Error {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::Request { path, message } if path.is_empty() => f.write_str(message),
            Self::Request { path, message } => write!(f, "{path}: {message}"),
            Self::Io { path, source } => write!(f, "cannot read {path:?}: {source}"),
            Self::Invalid(message) => f.write_str(message),
        }
    }
}

impl std::error::Error for Error {
    fn source(&self) -> Option<&(dyn std::error::Error + 'static)> {
        match self {
            Self::Io { source, .. } => Some(source),
            _ => None,
        }
    }
}

impl de::Error for Error {
    fn custom<T: fmt::Display>(message: T) -> Self {
        Self::request("", message)
    }
}

/// A JSON value at `path`: a deserializer whose errors name the field they
/// are about. Every value of an object or an array is deserialized at the
/// path of its key or its index, and an error keeps the deepest path it was
/// given.
struct Located<'a> {
    value: &'a Value,
    path: String,
}

impl<'de> de::Deserializer<'de> for Located<'de> {
    type Error = Error;

    fn deserialize_any<V: Visitor<'de>>(self, visitor: V) -> Result<V::Value, Error> {
        self.value.deserialize_any(visitor).map_err(Error::custom)
    }

    fn deserialize_option<V: Visitor<'de>>(self, visitor: V) -> Result<V::Value, Error> {
        match self.value {
            Value::Null => visitor.visit_none(),
            _ => visitor.visit_some(self),
        }
    }

    fn deserialize_seq<V: Visitor<'de>>(self, visitor: V) -> Result<V::Value, Error> {
        match self.value.as_array() {
            Some(items) => visitor.visit_seq(Elements {
                items: items.iter(),
                index: 0,
                path: self.path,
            }),
            None => self.value.deserialize_seq(visitor).map_err(Error::custom),
        }
    }

    fn deserialize_tuple<V: Visitor<'de>>(
        self,
        _len: usize,
        visitor: V,
    ) -> Result<V::Value, Error> {
        self.deserialize_seq(visitor)
    }

    fn deserialize_tuple_struct<V: Visitor<'de>>(
        self,
        _name: &'static str,
        _len: usize,
        visitor: V,
    ) -> Result<V::Value, Error> {
        self.deserialize_seq(visitor)
    }

    fn deserialize_map<V: Visitor<'de>>(self, visitor: V) -> Result<V::Value, Error> {
        match self.value.as_object() {
            Some(entries) => visitor.visit_map(Entries {
                entries: entries.iter(),
                path: self.path,
                current: None,
            }),
            None => self.value.deserialize_map(visitor).map_err(Error::custom),
        }
    }

    fn deserialize_struct<V: Visitor<'de>>(
        self,
        _name: &'static str,
        _fields: &'static [&'static str],
        visitor: V,
    ) -> Result<V::Value, Error> {
        self.deserialize_map(visitor)
    }

    fn deserialize_enum<V: Visitor<'de>>(
        self,
        name: &'static str,
        variants: &'static [&'static str],
        visitor: V,
    ) -> Result<V::Value, Error> {
        self.value
            .deserialize_enum(name, variants, visitor)
            .map_err(Error::custom)
    }

    fn deserialize_newtype_struct<V: Visitor<'de>>(
        self,
        _name: &'static str,
        visitor: V,
    ) -> Result<V::Value, Error> {
        visitor.visit_newtype_struct(self)
    }

    serde::forward_to_deserialize_any! {
        bool i8 i16 i32 i64 i128 u8 u16 u32 u64 u128 f32 f64 char str string
        bytes byte_buf unit unit_struct identifier ignored_any
    }
}

/// The path of `key` under `parent`.
fn child(parent: &str, key: &str) -> String {
    if parent.is_empty() {
        key.to_owned()
    } else {
        format!("{parent}.{key}")
    }
}

/// The values of an object, each at the path of its key.
struct Entries<'a> {
    entries: serde_json::map::Iter<'a>,
    path: String,
    current: Option<(&'a String, &'a Value)>,
}

impl<'de> MapAccess<'de> for Entries<'de> {
    type Error = Error;

    fn next_key_seed<K: DeserializeSeed<'de>>(
        &mut self,
        seed: K,
    ) -> Result<Option<K::Value>, Error> {
        let Some((key, value)) = self.entries.next() else {
            return Ok(None);
        };
        self.current = Some((key, value));
        let key_name = key;
        let key: serde::de::value::StrDeserializer<'de, Error> = key.as_str().into_deserializer();
        seed.deserialize(key)
            .map(Some)
            .map_err(|error| error.at(&child(&self.path, key_name)))
    }

    fn next_value_seed<V: DeserializeSeed<'de>>(&mut self, seed: V) -> Result<V::Value, Error> {
        let Some((key, value)) = self.current.take() else {
            return Err(de::Error::custom("a value without its key"));
        };
        let path = child(&self.path, key);
        seed.deserialize(Located {
            value,
            path: path.clone(),
        })
        .map_err(|error| error.at(&path))
    }
}

/// The items of an array, each at the path of its index.
struct Elements<'a> {
    items: std::slice::Iter<'a, Value>,
    index: usize,
    path: String,
}

impl<'de> SeqAccess<'de> for Elements<'de> {
    type Error = Error;

    fn next_element_seed<K: DeserializeSeed<'de>>(
        &mut self,
        seed: K,
    ) -> Result<Option<K::Value>, Error> {
        let Some(value) = self.items.next() else {
            return Ok(None);
        };
        let path = format!("{}[{}]", self.path, self.index);
        self.index += 1;
        seed.deserialize(Located {
            value,
            path: path.clone(),
        })
        .map(Some)
        .map_err(|error| error.at(&path))
    }

    fn size_hint(&self) -> Option<usize> {
        Some(self.items.len())
    }
}
