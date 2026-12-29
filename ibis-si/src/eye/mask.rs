//! Check an eye against a keep-out polygon and voltage rails, with the
//! high-speed and full-speed templates of USB 2.0.
//!
//! ```
//! use ibis_si::eye::{mask, WaveformRequest};
//!
//! // Differential volts at the test plane, eight samples per UI.
//! let bits = [false, true, false, true];
//! let samples: Vec<f64> = bits
//!     .iter()
//!     .flat_map(|&bit| [if bit { 0.4 } else { -0.4 }; 8])
//!     .collect();
//! let ui_s = 1.0 / 480e6;
//! let request = WaveformRequest {
//!     samples: &samples, bits: &bits, step_s: ui_s / 8.0, ui_s,
//!     first_sample_s: ui_s / 16.0, alignment_delay_s: 0.0,
//!     skip_bits: 1, threshold_v: 0.0,
//! };
//! let envelopes = request.envelopes(0.0)?;
//! let report = mask::usb_high_speed(mask::Template::One)
//!     .check(&envelopes.eye(ui_s, 0.0))?;
//! assert!(report.pass);
//! # Ok::<(), Box<dyn std::error::Error>>(())
//! ```
//!
//! # Voltage reference
//!
//! Mask voltages are compared directly with the eye's voltages, so both must
//! have the same reference. For USB high speed that is the differential
//! voltage `D+ - D-` at the template's test plane: levels such as
//! `low_v = -0.4` and `high_v = 0.4`, and a threshold of zero. For USB full
//! speed it is one conductor against ground ([USB 2.0 full
//! speed](#usb-20-full-speed)). An eye on another reference, or unscaled,
//! gives a meaningless result.
//!
//! # Phase
//!
//! Mask phases run from 0 to 1 unit interval (0% to 100%). An eye offset
//! `offset_s` is at phase `0.5 + (offset_s - center_s) / ui_s`, where
//! `center_s` is the offset the caller places at the bit centre
//! ([`Eye::center_s`]). Offsets keep their eye's own origin:
//!
//! - a [waveform eye](super::WaveformRequest) measures from the aligned bit
//!   centre, so `center_s` is zero when `alignment_delay_s` is right;
//! - a [pulse eye](super::Request), equalized or not, measures from the
//!   main-cursor sample. That is the peak of the pulse, which on a lossy
//!   channel need not be the centre of the eye. The caller chooses
//!   `center_s`; nothing searches for a passing one.
//!
//! An eye report's phases cover half a UI either side of its origin. With
//! another `center_s`, take [`Envelopes`] from the `envelopes` method of the
//! same request, which covers a UI around `center_s`.
//!
//! # Geometry and clearance
//!
//! Envelopes are linear between their phases. Over the polygon's phase span,
//! the clearance of the ones is the lower envelope of the ones less the top
//! of the polygon, and that of the zeros is the bottom of the polygon less
//! the upper envelope of the zeros. Over the whole UI, the clearance of the
//! upper rail is the rail less the highest voltage, and that of the lower
//! rail is the lowest voltage less the rail. Negative is a violation.
//!
//! Contact with the polygon fails: its clearance must exceed
//! [`TOLERANCE_V`]. A voltage exactly on a rail is allowed: a rail clearance
//! fails below `-TOLERANCE_V`. The tolerance absorbs rounding.
//!
//! Clearance is evaluated at every envelope phase inside the span, every
//! polygon vertex, both ends of the span, and for rails at every outer phase
//! inside the UI and at 0 and 1. A piecewise-linear difference has its
//! minimum among these, so nothing between samples is missed. Phases within
//! [`PHASE_TOLERANCE_UI`] of each other are one.
//!
//! [`Report::violation_count`] counts the evaluated phases with at least one
//! violation, each once, under its worst failing boundary. It therefore
//! depends on the sample spacing. [`Report::violations`] lists the worst
//! [`MAX_VIOLATIONS`] of them by increasing clearance, the earlier phase
//! first on a tie. [`Report::worst`] is the least clearance of all, passing
//! or not, with the same tie rule and then the order of [`Boundary`].
//!
//! # Outer envelopes
//!
//! Rails need the highest and lowest voltages of any trace, which an inner
//! envelope cannot give. The `envelopes` methods provide them as
//! [`Extremes`]: at each phase, the extreme voltages reached within one step
//! of it inside the UI. No excursion between grid phases is lost, and its
//! reported phase is within one step of where it occurs. A waveform eye
//! holds only the retained pattern; a pulse eye holds every pattern.
//!
//! The inner envelopes are those of the eye analyses, read at the grid
//! phases. When the UI is not a whole number of steps, a narrow dip between
//! two phases is not seen.
//!
//! # USB 2.0 high speed
//!
//! [`usb_high_speed`] gives the polygons of the USB 2.0 specification,
//! Rev. 2.0, §7.1.2.2, Figures 7-13 to 7-16, with the rails of the USB 2.0
//! DC Resistance ECN, Specification Changes (d) and (e): ±625 mV for
//! Template 1 and ±575 mV for Templates 2 to 4. The planes are those of
//! Figure 7-11, and compliance measurements use the fixture of Figure 7-12.
//! Supply the voltage at the plane under that fixture's termination, with the
//! fixture's attenuation to the oscilloscope already removed. This library
//! models neither.
//!
//! A passing report says the supplied signal meets the template's geometry.
//! It is not certification, and not a test that a receiver recovers data.
//!
//! # USB 2.0 full speed
//!
//! [`usb_full_speed`] gives the full-speed transmit template of USB-IF
//! Compliance Update 93: a keep-out hexagon and rails of −0.90 V and
//! 4.40 V. Its chart starts at the nominal bit boundary, so a vertex's
//! phase is its chart time over the nominal UI of `1 / 12e6` s. The left
//! slope takes 12.95 ns and the right 5.20 ns, so the template is not
//! symmetric in time.
//!
//! The eye is one conductor, `D+` or `D-`, in absolute volts against local
//! ground at the probe point of the USB-IF setup for the direction under
//! test, from the [USB-IF Full and Low Speed Compliance Test Procedure](https://usb.org/sites/default/files/USB-IFTestProc1_3.pdf),
//! Rev. 1.3:
//!
//! - a device transmitting upstream (§ B.6.3.1): the device reaches
//!   section 1 of the SQiDD board through a known-good 5 m full-speed
//!   cable, and the probes are that section's `D+` and `D-`;
//! - a host or hub transmitting downstream (§§ B.3.3.2 and B.5.3.2): the
//!   port under test reaches section 3 of the SQiDD board through a 5 m
//!   cable, the probes are that section's, and a full-speed test device
//!   is downstream of it. The procedure reports a hub's eye for
//!   information only.
//!
//! Supply volts as a calibrated oscilloscope reads them at the probe
//! point, with any probe attenuation divided out. The procedure warms the
//! scope up, runs its signal path compensation and zeroes the channels
//! before capturing. In `bits`, a one is a bit time with the conductor
//! high and a zero one with it low, whatever the line state: for `D+` a
//! one is the J state, for `D-` the K state. Supply `1 / 12e6` as `ui_s`
//! and put the nominal bit boundary at phase 0, which for a [waveform
//! eye](super::WaveformRequest) is a `center_s` of zero with the right
//! `alignment_delay_s`. Do not supply `D+ - D-`.
//!
//! ```
//! # use ibis_si::eye::{mask, WaveformRequest};
//! // D+ in volts against ground at the probe point, eight samples per UI.
//! # let bits = [false, true, false, true, false];
//! # let samples: Vec<f64> = bits
//! #     .iter()
//! #     .flat_map(|&bit| [if bit { 3.3 } else { 0.3 }; 8])
//! #     .collect();
//! let ui_s = 1.0 / 12e6;
//! let request = WaveformRequest {
//!     samples: &samples, bits: &bits, step_s: ui_s / 8.0, ui_s,
//!     first_sample_s: 0.0, alignment_delay_s: 0.0,
//!     skip_bits: 1, threshold_v: 1.8,
//! };
//! let envelopes = request.envelopes(0.0)?;
//! let report = mask::usb_full_speed().check(&envelopes.eye(ui_s, 0.0))?;
//! assert!(report.pass);
//! # Ok::<(), Box<dyn std::error::Error>>(())
//! ```
//!
//! A passing report describes the geometry of the supplied eye against the
//! template. The procedure also judges crossover, EOP, the receiver, the
//! signal rate and jitter, with analysis software of its own. A pass here
//! is none of those, and is not certification.

use std::{fmt, ops::RangeInclusive};

use serde::Serialize;

use super::{Error as EyeError, MeasuredPhase, Phase, MAX_PHASES};

/// A clearance this close to zero is contact.
pub const TOLERANCE_V: f64 = 1e-9;
/// Phases this close together are one phase.
pub const PHASE_TOLERANCE_UI: f64 = 1e-9;
/// Most violations listed in one report.
pub const MAX_VIOLATIONS: usize = 16;
/// Most vertices of one polygon.
pub const MAX_VERTICES: usize = 64;
/// Most cursor reads for the outer envelope of a pulse.
pub const MAX_WORK: usize = 100_000_000;

/// An offset within this many samples of another is the same.
pub(super) const SNAP: f64 = 1e-9;

/// One polygon vertex.
#[derive(Clone, Copy, Debug, PartialEq, Serialize)]
pub struct Vertex {
    /// From 0 to 1 unit interval.
    pub phase_ui: f64,
    pub voltage_v: f64,
}

/// A keep-out region. The polygon is strictly convex, with its vertices in
/// order in either direction.
#[derive(Clone, Debug, PartialEq, Serialize)]
pub struct Mask {
    pub polygon: Vec<Vertex>,
    /// No trace may go below this.
    pub lower_rail_v: Option<f64>,
    /// No trace may go above this.
    pub upper_rail_v: Option<f64>,
}

/// The high-speed templates of USB 2.0 §7.1.2.2.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize)]
pub enum Template {
    /// Transmit: a hub at TP2, or a device without a captive cable at TP3.
    One,
    /// Transmit: a device with a captive cable at TP2.
    Two,
    /// Receive stimulus: a device with a captive cable, at TP2.
    Three,
    /// Receive stimulus: a device without a captive cable at TP3, or a hub
    /// at TP2.
    Four,
}

/// The mask of one template, in differential volts.
pub fn usb_high_speed(template: Template) -> Mask {
    // Phases of points 1 and 3, the voltage of point 3, and the rail.
    let (crossing, shoulder, height, rail) = match template {
        Template::One => (0.075, 0.375, 0.300, 0.625),
        Template::Two => (0.125, 0.35, 0.175, 0.575),
        Template::Three => (0.10, 0.40, 0.275, 0.575),
        Template::Four => (0.15, 0.35, 0.150, 0.575),
    };
    let vertex = |phase_ui, voltage_v| Vertex {
        phase_ui,
        voltage_v,
    };
    // Points 1, 3, 4, 2, 6, 5 of the figures.
    Mask {
        polygon: vec![
            vertex(crossing, 0.0),
            vertex(shoulder, height),
            vertex(1.0 - shoulder, height),
            vertex(1.0 - crossing, 0.0),
            vertex(1.0 - shoulder, -height),
            vertex(shoulder, -height),
        ],
        lower_rail_v: Some(-rail),
        upper_rail_v: Some(rail),
    }
}

/// The full-speed transmit template of USB-IF Compliance Update 93, in the
/// volts of one conductor against ground. See [USB 2.0 full
/// speed](#usb-20-full-speed) in the module documentation.
pub fn usb_full_speed() -> Mask {
    // Chart time in ns of one unit interval at 12 Mb/s.
    const UI_NS: f64 = 1e9 / 12e6;
    let vertex = |t_ns: f64, voltage_v: f64| Vertex {
        phase_ui: t_ns / UI_NS,
        voltage_v,
    };
    // The keep-out outline in chart order, from the nominal bit boundary.
    Mask {
        polygon: vec![
            vertex(8.20, 1.65),
            vertex(21.15, 2.50),
            vertex(69.93, 2.50),
            vertex(75.13, 1.65),
            vertex(69.93, 0.80),
            vertex(21.15, 0.80),
        ],
        lower_rail_v: Some(-0.90),
        upper_rail_v: Some(4.40),
    }
}

/// The extreme voltages of any trace near one phase.
#[derive(Clone, Copy, Debug, PartialEq, Serialize)]
pub struct Extremes {
    /// On the same origin as the inner envelope.
    pub offset_s: f64,
    pub lowest_v: f64,
    pub highest_v: f64,
}

/// Both envelopes of an eye over one UI.
#[derive(Clone, Debug, PartialEq, Serialize)]
pub struct Envelopes {
    pub inner: Vec<MeasuredPhase>,
    pub outer: Vec<Extremes>,
}

impl Envelopes {
    /// These envelopes as the input of [`Mask::check`].
    pub fn eye(&self, ui_s: f64, center_s: f64) -> Eye<'_> {
        Eye {
            inner: &self.inner,
            outer: Some(&self.outer),
            ui_s,
            center_s,
        }
    }
}

impl From<&Phase> for MeasuredPhase {
    fn from(p: &Phase) -> Self {
        Self {
            offset_s: p.offset_s,
            worst_one_v: p.worst_one_v,
            worst_zero_v: p.worst_zero_v,
            height_v: p.height_v,
        }
    }
}

/// The eye under test.
#[derive(Clone, Copy, Debug)]
pub struct Eye<'a> {
    /// Envelopes in increasing order of offset, as
    /// [`MeasuredReport::phases`](super::MeasuredReport::phases).
    /// [`MeasuredPhase::height_v`] is not read.
    pub inner: &'a [MeasuredPhase],
    /// Required by a mask with a rail.
    pub outer: Option<&'a [Extremes]>,
    /// Positive unit interval in seconds.
    pub ui_s: f64,
    /// The offset at mask phase 0.5.
    pub center_s: f64,
}

/// What a clearance is measured to.
#[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord, Serialize)]
pub enum Boundary {
    /// Top of the polygon, against the ones.
    One,
    /// Bottom of the polygon, against the zeros.
    Zero,
    UpperRail,
    LowerRail,
}

/// One clearance.
#[derive(Clone, Copy, Debug, PartialEq, Serialize)]
pub struct Point {
    pub phase_ui: f64,
    /// Negative inside the polygon or beyond a rail.
    pub clearance_v: f64,
    /// The envelope voltage there.
    pub voltage_v: f64,
    pub boundary: Boundary,
}

/// Result of [`Mask::check`].
#[derive(Clone, Debug, PartialEq, Serialize)]
pub struct Report {
    pub pass: bool,
    /// The least clearance.
    pub worst: Point,
    /// Evaluated phases with a violation, uncapped.
    pub violation_count: usize,
    /// The worst [`MAX_VIOLATIONS`] of them.
    pub violations: Vec<Point>,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Error {
    /// A malformed eye or rail.
    Invalid(&'static str),
    /// A polygon that is not strictly convex, or has a bad vertex.
    Polygon(&'static str),
    /// A polygon vertex outside phases 0 to 1.
    OutOfWindow,
    /// An envelope does not span the phases the mask needs.
    Coverage,
    /// The mask has a rail and the eye no outer envelope.
    MissingExtremes,
    PhaseLimit,
}

impl fmt::Display for Error {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::Invalid(reason) | Self::Polygon(reason) => f.write_str(reason),
            Self::OutOfWindow => f.write_str("a polygon vertex is outside phases 0 to 1"),
            Self::Coverage => f.write_str("the eye does not cover the mask's phases"),
            Self::MissingExtremes => f.write_str("a rail needs the outer envelope"),
            Self::PhaseLimit => write!(f, "more than {MAX_PHASES} envelope phases"),
        }
    }
}

impl std::error::Error for Error {}

/// A piecewise-linear function of mask phase, as points of increasing phase.
struct Curve(Vec<(f64, f64)>);

impl Curve {
    fn new(points: impl ExactSizeIterator<Item = (f64, f64)>) -> Result<Self, Error> {
        if points.len() > MAX_PHASES {
            return Err(Error::PhaseLimit);
        }
        let points: Vec<_> = points.collect();
        if points.iter().any(|(x, y)| !x.is_finite() || !y.is_finite()) {
            return Err(Error::Invalid("eye offsets and voltages must be finite"));
        }
        if points.windows(2).any(|w| w[1].0 <= w[0].0) {
            return Err(Error::Invalid("eye offsets must increase"));
        }
        Ok(Self(points))
    }

    fn covers(&self, start: f64, end: f64) -> Result<(), Error> {
        match (self.0.first(), self.0.last()) {
            (Some(a), Some(b))
                if a.0 <= start + PHASE_TOLERANCE_UI && b.0 >= end - PHASE_TOLERANCE_UI =>
            {
                Ok(())
            }
            _ => Err(Error::Coverage),
        }
    }

    /// The value at a covered phase.
    fn at(&self, x: f64) -> f64 {
        let points = &self.0;
        let i = points.partition_point(|p| p.0 < x);
        if i == 0 {
            return points[0].1;
        }
        if i == points.len() {
            return points[i - 1].1;
        }
        let ((x0, y0), (x1, y1)) = (points[i - 1], points[i]);
        // Exact when both ends are equal, as on a rail.
        y0 + (y1 - y0) * ((x - x0) / (x1 - x0))
    }
}

impl Mask {
    /// Check `eye`. See the module documentation for every convention.
    pub fn check(&self, eye: &Eye<'_>) -> Result<Report, Error> {
        let (start, end) = self.span()?;
        if !eye.ui_s.is_finite() || eye.ui_s <= 0.0 || !eye.center_s.is_finite() {
            return Err(Error::Invalid(
                "expected a positive ui_s and a finite center_s",
            ));
        }
        let phase = |offset_s: f64| 0.5 + (offset_s - eye.center_s) / eye.ui_s;
        let ones = Curve::new(eye.inner.iter().map(|p| (phase(p.offset_s), p.worst_one_v)))?;
        let zeros = Curve::new(
            eye.inner
                .iter()
                .map(|p| (phase(p.offset_s), p.worst_zero_v)),
        )?;
        ones.covers(start, end)?;

        let rails = self.lower_rail_v.is_some() || self.upper_rail_v.is_some();
        let outer = match eye.outer {
            _ if !rails => None,
            None => return Err(Error::MissingExtremes),
            Some(outer) => {
                let low = Curve::new(outer.iter().map(|p| (phase(p.offset_s), p.lowest_v)))?;
                let high = Curve::new(outer.iter().map(|p| (phase(p.offset_s), p.highest_v)))?;
                low.covers(0.0, 1.0)?;
                Some((low, high))
            }
        };

        let within = |a: f64, b: f64| {
            move |x: &f64| *x > a - PHASE_TOLERANCE_UI && *x < b + PHASE_TOLERANCE_UI
        };
        let mut phases: Vec<f64> = ones
            .0
            .iter()
            .map(|p| p.0)
            .filter(within(start, end))
            .chain(self.polygon.iter().map(|v| v.phase_ui))
            .collect();
        if let Some((low, _)) = &outer {
            phases.extend(low.0.iter().map(|p| p.0).filter(within(0.0, 1.0)));
            phases.extend([0.0, 1.0]);
        }
        // The first of each group of equal phases stands for the group.
        phases.sort_by(f64::total_cmp);
        phases.dedup_by(|a, b| (*a - *b).abs() <= PHASE_TOLERANCE_UI);

        let order = |a: &Point, b: &Point| {
            a.clearance_v
                .total_cmp(&b.clearance_v)
                .then_with(|| a.phase_ui.total_cmp(&b.phase_ui))
                .then_with(|| a.boundary.cmp(&b.boundary))
        };
        let mut worst: Option<Point> = None;
        let mut violations = Vec::new();
        for x in phases {
            let point = |boundary, clearance_v, voltage_v| Point {
                phase_ui: x,
                clearance_v,
                voltage_v,
                boundary,
            };
            let mut points = [None; 4];
            if within(start, end)(&x) {
                let (bottom, top) = self.section(x.clamp(start, end));
                let (one, zero) = (ones.at(x), zeros.at(x));
                points[0] = Some(point(Boundary::One, one - top, one));
                points[1] = Some(point(Boundary::Zero, bottom - zero, zero));
            }
            if let Some((low, high)) = outer.as_ref().filter(|_| within(0.0, 1.0)(&x)) {
                points[2] = self.upper_rail_v.map(|rail| {
                    let v = high.at(x);
                    point(Boundary::UpperRail, rail - v, v)
                });
                points[3] = self.lower_rail_v.map(|rail| {
                    let v = low.at(x);
                    point(Boundary::LowerRail, v - rail, v)
                });
            }
            let mut failed: Option<Point> = None;
            for p in points.into_iter().flatten() {
                if !p.clearance_v.is_finite() {
                    return Err(Error::Invalid("a clearance overflows"));
                }
                let fails = match p.boundary {
                    Boundary::One | Boundary::Zero => p.clearance_v <= TOLERANCE_V,
                    Boundary::UpperRail | Boundary::LowerRail => p.clearance_v < -TOLERANCE_V,
                };
                if fails && failed.is_none_or(|f| order(&p, &f).is_lt()) {
                    failed = Some(p);
                }
                if worst.is_none_or(|w| order(&p, &w).is_lt()) {
                    worst = Some(p);
                }
            }
            violations.extend(failed);
        }
        // The polygon's vertices are always evaluated.
        let worst = worst.ok_or(Error::Coverage)?;
        violations.sort_by(order);
        let violation_count = violations.len();
        violations.truncate(MAX_VIOLATIONS);
        Ok(Report {
            pass: violation_count == 0,
            worst,
            violation_count,
            violations,
        })
    }

    /// Validate the mask and return the polygon's phase span.
    fn span(&self) -> Result<(f64, f64), Error> {
        let n = self.polygon.len();
        if !(3..=MAX_VERTICES).contains(&n) {
            return Err(Error::Polygon("a polygon has 3 to 64 vertices"));
        }
        if self
            .polygon
            .iter()
            .any(|v| !v.phase_ui.is_finite() || !v.voltage_v.is_finite())
        {
            return Err(Error::Polygon("polygon vertices must be finite"));
        }
        if self
            .polygon
            .iter()
            .any(|v| !(0.0..=1.0).contains(&v.phase_ui))
        {
            return Err(Error::OutOfWindow);
        }
        // Strictly convex: every other vertex is on the same side of every
        // edge. This also refuses repeated, collinear and crossing edges.
        let mut side = 0.0;
        for i in 0..n {
            let (a, b) = (self.polygon[i], self.polygon[(i + 1) % n]);
            for j in 2..n {
                let c = self.polygon[(i + j) % n];
                let cross = (b.phase_ui - a.phase_ui) * (c.voltage_v - a.voltage_v)
                    - (b.voltage_v - a.voltage_v) * (c.phase_ui - a.phase_ui);
                if side == 0.0 {
                    side = f64::signum(cross);
                }
                if !cross.is_finite() || cross * side <= 1e-12 {
                    return Err(Error::Polygon("the polygon must be strictly convex"));
                }
            }
        }
        let rails = [self.lower_rail_v, self.upper_rail_v];
        if rails.iter().flatten().any(|v| !v.is_finite()) {
            return Err(Error::Invalid("rails must be finite"));
        }
        if let [Some(low), Some(high)] = rails {
            if low >= high {
                return Err(Error::Invalid("the lower rail must be below the upper"));
            }
        }
        let xs = self.polygon.iter().map(|v| v.phase_ui);
        Ok((
            xs.clone().fold(f64::INFINITY, f64::min),
            xs.fold(f64::NEG_INFINITY, f64::max),
        ))
    }

    /// The bottom and top of the polygon at a phase inside its span.
    fn section(&self, x: f64) -> (f64, f64) {
        let (mut bottom, mut top) = (f64::INFINITY, f64::NEG_INFINITY);
        let n = self.polygon.len();
        for i in 0..n {
            let (a, b) = (self.polygon[i], self.polygon[(i + 1) % n]);
            let (lo, hi) = (a.phase_ui.min(b.phase_ui), a.phase_ui.max(b.phase_ui));
            if x < lo || x > hi {
                continue;
            }
            let ends = if lo == hi {
                [a.voltage_v, b.voltage_v]
            } else {
                let f = (x - a.phase_ui) / (b.phase_ui - a.phase_ui);
                [a.voltage_v + (b.voltage_v - a.voltage_v) * f; 2]
            };
            for v in ends {
                bottom = bottom.min(v);
                top = top.max(v);
            }
        }
        (bottom, top)
    }
}

pub(super) fn check_center(center_s: f64, ui_s: f64) -> Result<(), EyeError> {
    if center_s.is_finite() && center_s.abs() <= ui_s / 2.0 {
        Ok(())
    } else {
        Err(EyeError::Invalid("center_s must be within half a UI"))
    }
}

/// A position in samples, on the whole sample when within [`SNAP`] of one.
pub(super) fn snap(u: f64) -> f64 {
    if (u - u.round()).abs() <= SNAP {
        u.round()
    } else {
        u
    }
}

/// The outer envelope on a phase grid. An observation belongs to both grid
/// phases that bracket it, so the linear envelope never passes inside it.
pub(super) struct Outer {
    first: i64,
    points: Vec<Extremes>,
}

impl Outer {
    pub(super) fn new(grid: RangeInclusive<i64>, step_s: f64, center_s: f64) -> Self {
        Self {
            first: *grid.start(),
            points: grid
                .map(|j| Extremes {
                    offset_s: j as f64 * step_s + center_s,
                    lowest_v: f64::INFINITY,
                    highest_v: f64::NEG_INFINITY,
                })
                .collect(),
        }
    }

    /// Voltages observed `u` samples from the window's centre.
    pub(super) fn fold(&mut self, u: f64, lowest_v: f64, highest_v: f64) {
        let last = self.points.len() as i64 - 1;
        for j in [u.floor(), u.ceil()] {
            let p = &mut self.points[(j as i64 - self.first).clamp(0, last) as usize];
            p.lowest_v = p.lowest_v.min(lowest_v);
            p.highest_v = p.highest_v.max(highest_v);
        }
    }

    pub(super) fn finish(self) -> Result<Vec<Extremes>, EyeError> {
        if self
            .points
            .iter()
            .any(|p| !p.lowest_v.is_finite() || !p.highest_v.is_finite())
        {
            return Err(EyeError::Invalid("the outer envelope overflows"));
        }
        Ok(self.points)
    }
}
