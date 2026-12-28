//! IBIS 7.2 §3.2 (lines, keywords and numbers) and §4 (comment changes).
//! A section continues until the next keyword. There is no general line
//! splicing rule. In particular, a leading plus stays part of the data.

use super::{Diagnostic, Row, Section};

fn content(line: &str, comment: char) -> &str {
    line.split_once(comment)
        .map_or(line, |(data, _)| data)
        .trim()
}

fn comment_char(argument: &str, old: char) -> Option<char> {
    // Read the new character before stripping comments so that even
    // redeclaring the current character works.
    let mut chars = argument.trim_start().chars();
    let new = chars.next()?;
    if !r##"!"#$%&'()*,:;<>?@\^`{|}~"##.contains(new) {
        return None;
    }
    content(chars.as_str(), old)
        .eq_ignore_ascii_case("_char")
        .then_some(new)
}

fn valid_keyword(name: &str) -> bool {
    !name.contains(['[', '\t']) && name.split([' ', '_']).all(|part| !part.is_empty())
}

fn line_text(raw: &[u8]) -> Result<&str, &'static str> {
    let bytes = raw
        .strip_suffix(b"\r\n")
        .or_else(|| raw.strip_suffix(b"\n"))
        .unwrap_or(raw);
    if bytes.len() > 1024 {
        return Err("line exceeds 1024 characters");
    }
    std::str::from_utf8(bytes)
        .ok()
        .filter(|s| s.bytes().all(|b| matches!(b, b'\t' | b' '..=b'~')))
        .ok_or("expected printable ASCII or tab")
}

pub(super) fn sections<'a>(
    input: &'a [u8],
    diagnostics: &mut Vec<Diagnostic<'a>>,
) -> Vec<Section<'a>> {
    let mut sections: Vec<Section<'a>> = Vec::new();
    let mut comment = '|';
    let mut ended = false;
    let mut last_line = 1;
    for (i, raw) in input.split_inclusive(|&b| b == b'\n').enumerate() {
        let line = i + 1;
        last_line = line;
        if !raw.ends_with(b"\n") {
            diagnostics.push(Diagnostic::error(
                line,
                "file",
                "missing line termination (LF or CRLF)",
            ));
        }
        let raw = match line_text(raw) {
            Ok(raw) => raw,
            Err(message) => {
                diagnostics.push(Diagnostic::error(line, "file", message));
                continue;
            }
        };

        let text = content(raw, comment);
        if text.is_empty() {
            continue;
        }
        if ended {
            diagnostics.push(Diagnostic::error(
                line,
                "End",
                "unexpected content after [End]",
            ));
            continue;
        }
        if let Some(body) = text.strip_prefix('[') {
            let Some((keyword, argument)) = body.split_once(']') else {
                diagnostics.push(Diagnostic::error(line, "file", "missing closing bracket"));
                continue;
            };
            if !raw.starts_with('[') || !valid_keyword(keyword) {
                diagnostics.push(Diagnostic::error(
                    line,
                    keyword,
                    "invalid keyword or indentation",
                ));
                continue;
            }
            if keyword.eq_ignore_ascii_case("comment char")
                || keyword.eq_ignore_ascii_case("comment_char")
            {
                // The keyword was recognized in the stripped text, but the
                // argument can start with the active comment character.
                let argument = &raw[keyword.len() + 2..];
                match comment_char(argument, comment) {
                    Some(new) if !sections.is_empty() => comment = new,
                    _ => diagnostics.push(Diagnostic::error(
                        line,
                        keyword,
                        "expected a comment character followed by _char after [IBIS Ver]",
                    )),
                }
                continue;
            }
            ended = keyword.eq_ignore_ascii_case("end");
            sections.push(Section {
                line,
                keyword,
                argument: argument.trim(),
                rows: Vec::new(),
            });
        } else if let Some(section) = sections.last_mut() {
            section.rows.push(Row { line, text });
        } else {
            diagnostics.push(Diagnostic::error(line, "file", "data before first keyword"));
        }
    }
    if !ended {
        diagnostics.push(Diagnostic::error(last_line, "End", "missing [End]"));
    }
    sections
}

pub(super) fn number(token: &str) -> Result<f64, &'static str> {
    // Leave e/E with the mantissa so incomplete exponents cannot pass as units.
    let split = token
        .find(|c: char| c.is_ascii_alphabetic() && !matches!(c, 'e' | 'E'))
        .unwrap_or(token.len());
    let (digits, units) = token.split_at(split);
    let scale = match units.as_bytes().first() {
        Some(b'T') => 1e12,
        Some(b'G') => 1e9,
        Some(b'M') => 1e6,
        Some(b'k') => 1e3,
        Some(b'm') => 1e-3,
        Some(b'u') => 1e-6,
        Some(b'n') => 1e-9,
        Some(b'p') => 1e-12,
        Some(b'f') => 1e-15,
        _ => 1.0,
    };
    digits
        .parse::<f64>()
        .ok()
        .map(|value| value * scale)
        .filter(|value| value.is_finite() && units.bytes().all(|b| b.is_ascii_alphabetic()))
        .ok_or("expected a finite number")
}

pub(super) fn optional(
    token: &str,
    column: fn(&str) -> Result<f64, &'static str>,
) -> Result<Option<f64>, &'static str> {
    if token.eq_ignore_ascii_case("NA") {
        Ok(None)
    } else {
        column(token).map(Some)
    }
}

pub(super) fn optional_number(token: &str) -> Result<Option<f64>, &'static str> {
    optional(token, number)
}
