//! What IBIS 7.2 requires a file to contain: the keywords and sub-parameters
//! of §§4, 5 and 6.1, and the models that `[Pin]` and `[Model Selector]`
//! name (§5).

use super::{IbisFile, Violation, ViolationKind};
use std::collections::HashSet;

/// §5 `[Pin]`: the `model_name` values that need no `[Model]`. They are
/// reserved words, so their case does not matter (§3.2 rule 1).
pub(super) const RESERVED_MODELS: [&str; 4] = ["POWER", "GND", "NC", "CIRCUITCALL"];
/// §6.1 `[Ramp]`: "Required: Yes, except for inputs, terminators, Series,
/// and Series_switch model types."
const NO_RAMP: [&str; 6] = [
    "Input",
    "Input_ECL",
    "Input_diff",
    "Terminator",
    "Series",
    "Series_switch",
];
/// §6.1: any one of these meets the `C_comp` requirement.
pub(super) const C_COMP: [&str; 5] = [
    "C_comp",
    "C_comp_pullup",
    "C_comp_pulldown",
    "C_comp_power_clamp",
    "C_comp_gnd_clamp",
];
pub(super) const PACKAGE: [&str; 3] = ["R_pkg", "L_pkg", "C_pkg"];

/// The names of the required items a `[Component]` or `[Model]` states,
/// whether or not their values could be read. An item that is present but
/// malformed has its own diagnostic and is not also missing.
pub(super) type Stated = HashSet<&'static str>;

/// The violations of `file` in line order. `components` and `models` hold
/// what each entry of the file's lists states, in the same order.
///
/// `[Voltage Range]` and the reference keywords are the checker's
/// `missing_reference` finding.
pub(super) fn violations<'a>(
    file: &IbisFile<'a>,
    components: &[Stated],
    models: &[Stated],
) -> Vec<Violation<'a>> {
    let mut found = Vec::new();
    let mut missing = |line, item, owner| {
        found.push(Violation {
            line,
            kind: ViolationKind::Missing,
            item,
            owner,
        })
    };
    // A file-level item has no enclosing keyword; it reports line 1.
    if file.file_name.is_none() {
        missing(1, "[File Name]", None);
    }
    if file.file_rev.is_none() {
        missing(1, "[File Rev]", None);
    }
    for (component, stated) in file.components.iter().zip(components) {
        let mut require = |item| {
            if !stated.contains(item) {
                missing(component.line, item, Some(component.name));
            }
        };
        require("[Manufacturer]");
        require("[Pin]");
        // Without the keyword, its three sub-parameters are not listed too.
        if stated.contains("[Package]") {
            PACKAGE.into_iter().for_each(require);
        } else {
            require("[Package]");
        }
    }
    for (model, stated) in file.models.iter().zip(models) {
        let mut require = |item| {
            if !stated.contains(item) {
                missing(model.line, item, Some(model.name));
            }
        };
        require("Model_type");
        require("C_comp");
        // Without a readable Model_type the exemption cannot be decided.
        if model.model_type.is_some_and(|t| !NO_RAMP.contains(&t)) {
            require("[Ramp]");
        }
    }

    // §3.2 rule 1: model names are content, so they match by case.
    let models: HashSet<_> = file.models.iter().map(|model| model.name).collect();
    let selectors: HashSet<_> = file.model_selectors.iter().map(|s| s.name).collect();
    let pins = file.components.iter().flat_map(|component| {
        component.pins.iter().filter_map(|pin| {
            let known = RESERVED_MODELS
                .iter()
                .any(|word| word.eq_ignore_ascii_case(pin.model))
                || models.contains(pin.model)
                || selectors.contains(pin.model);
            (!known).then_some((pin.line, pin.model, component.name))
        })
    });
    let entries = file.model_selectors.iter().flat_map(|selector| {
        selector
            .entries
            .iter()
            .filter(|entry| !models.contains(entry.model))
            .map(|entry| (entry.line, entry.model, selector.name))
    });
    found.extend(pins.chain(entries).map(|(line, item, owner)| Violation {
        line,
        kind: ViolationKind::UnknownModel,
        item,
        owner: Some(owner),
    }));
    found.sort_by_key(|violation| violation.line);
    found
}
