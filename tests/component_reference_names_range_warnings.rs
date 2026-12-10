//! The reference entries for the clamping blocks name the warning their clamp now raises (#113).
//!
//! `kind=pwm`, `kind=pspwm` and `kind=table` answer an impossible request with a clamp, and
//! general-simulator's CLI reports the first one per block as a warning
//! (general-simulator#63): `duty-out-of-range` for a modulator, `table-input-out-of-range` for
//! a table. The component reference is generated from the doc comments in `src/block_graph.rs`,
//! so this reads those comments as the generator does -- one entry per `<!-- component -->`
//! sentinel, found by the `kind=` its netlist form declares -- and holds each entry to naming its
//! code and saying what the warning does not do. The claims themselves are checked against a
//! real run in general-simulator's `doc-verify/`; this only keeps the entries from losing them.

const SOURCE: &str = include_str!("../src/block_graph.rs");

/// The doc-comment text of the component entry whose netlist form is `NAME kind=<kind> ...`.
fn entry(kind: &str) -> String {
    let form = format!("/// NAME kind={kind} ");
    let matching: Vec<&str> = SOURCE
        .split("/// <!-- component -->")
        .skip(1)
        .filter(|chunk| chunk.contains(&form))
        .collect();
    assert_eq!(
        matching.len(),
        1,
        "expected exactly one component entry declaring `NAME kind={kind}`"
    );
    // The entry ends where its doc comment does: the first line that is not `///`.
    matching[0]
        .lines()
        .skip(1)
        .take_while(|line| line.trim_start().starts_with("///"))
        .map(|line| line.trim_start().trim_start_matches("///").trim())
        .collect::<Vec<_>>()
        .join(" ")
}

fn assert_names_the_warning(kind: &str, code: &str) {
    let text = entry(kind);
    for needle in [
        code,
        "warning",
        "once",
        "--events",
        "unchanged",
        "`--fail-on` does not count",
    ] {
        assert!(
            text.contains(needle),
            "the kind={kind} entry does not say {needle:?}:\n{text}"
        );
    }
}

#[test]
fn the_pwm_entry_names_duty_out_of_range() {
    assert_names_the_warning("pwm", "duty-out-of-range");
}

#[test]
fn the_pspwm_entry_names_duty_out_of_range() {
    assert_names_the_warning("pspwm", "duty-out-of-range");
}

#[test]
fn the_table_entry_names_table_input_out_of_range() {
    assert_names_the_warning("table", "table-input-out-of-range");
}
