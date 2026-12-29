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
/// §6.2: a `Dynamic_clamp` submodel has at least one of these.
pub(super) const SUBMODEL_TABLES: [&str; 4] = [
    "[GND Clamp]",
    "[POWER Clamp]",
    "[GND Pulse Table]",
    "[POWER Pulse Table]",
];

/// The names of the required items a `[Component]`, `[Model]` or `[Submodel]`
/// states, whether or not their values could be read. An item that is
/// present but malformed has its own diagnostic and is not also missing.
pub(super) type Stated = HashSet<&'static str>;

/// The violations of `file` in line order. `components`, `models` and
/// `submodels` hold what each entry of the file's lists states, in the same
/// order.
///
/// `[Voltage Range]` and the reference keywords are the checker's
/// `missing_reference` finding.
pub(super) fn violations<'a>(
    file: &IbisFile<'a>,
    components: &[Stated],
    models: &[Stated],
    submodels: &[Stated],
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
    for (submodel, stated) in file.submodels.iter().zip(submodels) {
        let dynamic = submodel.submodel_type == Some("Dynamic_clamp");
        if !stated.contains("Submodel_type") {
            found.push(Violation {
                line: submodel.line,
                kind: ViolationKind::Missing,
                item: "Submodel_type",
                owner: Some(submodel.name),
            });
        }
        // §6.2: a dynamic clamp has at least one clamp or pulse table.
        if dynamic && SUBMODEL_TABLES.iter().all(|item| !stated.contains(item)) {
            found.push(Violation {
                line: submodel.line,
                kind: ViolationKind::Missing,
                item: SUBMODEL_TABLES[0],
                owner: Some(submodel.name),
            });
        }
        // §6.2: a bus hold and a fall back are a switching buffer, with a
        // [Ramp], both triggers and an output table. A fall back has only
        // one of the two tables, and `Off_delay` needs a bus hold that does.
        let fall_back = submodel.submodel_type == Some("Fall_back");
        if fall_back || submodel.submodel_type == Some("Bus_hold") {
            let mut violate = |kind, item| {
                found.push(Violation {
                    line: submodel.line,
                    kind,
                    item,
                    owner: Some(submodel.name),
                })
            };
            for item in ["[Ramp]", "V_trigger_r", "V_trigger_f"] {
                if !stated.contains(item) {
                    violate(ViolationKind::Missing, item);
                }
            }
            let pullup = stated.contains("[Pullup]");
            let pulldown = stated.contains("[Pulldown]");
            if !(pullup || pulldown) {
                violate(ViolationKind::Missing, "[Pullup]");
            }
            if pullup && pulldown && fall_back {
                violate(ViolationKind::NotPermitted, "[Pulldown]");
            }
            if pullup && pulldown && !fall_back && stated.contains("Off_delay") {
                violate(ViolationKind::NotPermitted, "Off_delay");
            }
        }
    }

    // §3.2 rule 1: model and submodel names are content, so they match by case.
    let models: HashSet<_> = file.models.iter().map(|model| model.name).collect();
    let submodel_names: HashSet<_> = file.submodels.iter().map(|s| s.name).collect();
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
    let added = file.models.iter().flat_map(|model| {
        model
            .submodels
            .iter()
            .filter(|added| !submodel_names.contains(added.name))
            .map(move |added| (added.line, added.name, model.name))
    });
    found.extend(added.map(|(line, item, owner)| Violation {
        line,
        kind: ViolationKind::UnknownSubmodel,
        item,
        owner: Some(owner),
    }));
    found.sort_by_key(|violation| violation.line);
    found
}
