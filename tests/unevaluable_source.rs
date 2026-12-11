//! A source whose value cannot be evaluated is an error, never a 0 V source (#135).
//!
//! Until #135 `evaluate_sources_into` turned such a value into NaN and skipped it when it summed
//! `u`, so the source drove the circuit with 0 and the call returned `Ok`. A circuit whose author
//! mistyped one parameter name then solved, as a different circuit, with nothing reported.

use std::collections::BTreeMap;

use general_mna::{
    parse_and_flatten, BuildOptions, EvaluationCache, EvaluationError, MnaBuilder, MnaSystem,
    NumericMnaSystem, SwitchState,
};
use general_spice_core::dialect::Dialect;

fn build(source: &str) -> MnaSystem {
    let statements = parse_and_flatten(source, Dialect::Ngspice).expect("parses");
    MnaBuilder::new(Dialect::Ngspice)
        .build_statements(&statements)
        .unwrap_or_else(|e| panic!("{source:?}: {e}"))
}

/// The issue's deck: `VIN` reads `vsupply`, which nothing declares.
const ISSUE_DECK: &str = ".param VIN=vsupply\nV1 in 0 {vin}\nR1 in 0 1k\n";

/// The source's value names the parameter and the undeclared symbol under it, as #90 does for
/// `A` and `K`.
fn assert_names_vsupply(error: &EvaluationError) {
    let EvaluationError::UnresolvedParameter { parameter, cause } = error else {
        panic!("expected UnresolvedParameter, got {error:?}");
    };
    assert_eq!(parameter.to_ascii_lowercase(), "vin");
    assert_eq!(
        **cause,
        EvaluationError::MissingSymbol("vsupply".to_string())
    );
}

#[test]
fn the_issue_deck_fails_and_names_the_undeclared_symbol() {
    let error = build(ISSUE_DECK).evaluate(&BTreeMap::new()).unwrap_err();
    assert_names_vsupply(&error);
}

/// Every path that evaluates the sources refuses it the same way.
#[test]
fn every_path_that_evaluates_sources_refuses_it() {
    let system = build(ISSUE_DECK);
    let none = BTreeMap::new();
    assert_names_vsupply(&system.evaluate_u(&none).unwrap_err());

    let mut out = NumericMnaSystem::default();
    assert_names_vsupply(&system.evaluate_into(&none, &mut out).unwrap_err());

    let mut cache = EvaluationCache::default();
    assert_names_vsupply(&system.evaluate_cached(&none, &mut cache).unwrap_err());
    assert_names_vsupply(
        &system
            .evaluate_cached_view(&none, &mut cache)
            .err()
            .unwrap(),
    );
    let mut u = Vec::new();
    assert_names_vsupply(
        &system
            .evaluate_u_cached_into(&none, &mut cache, &mut u)
            .unwrap_err(),
    );
}

#[test]
fn supplying_the_symbol_drives_the_source() {
    let system = build(ISSUE_DECK);
    let numeric = system
        .evaluate(&BTreeMap::from([("vsupply".to_string(), 12.0)]))
        .expect("evaluates");
    assert_eq!(numeric.input_values, vec![12.0]);
    assert!(numeric.u.contains(&12.0), "{:?}", numeric.u);
}

/// The structural evaluation answers for a caller that wants only the matrices, and its `u`
/// reads NaN in the row the source drives: absent, never 0.
#[test]
fn the_structural_evaluation_leaves_the_missing_source_nan_where_it_drives() {
    let system = build(ISSUE_DECK);
    let structure = system
        .evaluate_structure(&BTreeMap::new())
        .expect("A, K and B evaluate");
    assert!(structure.input_values[0].is_nan());
    let driven: Vec<usize> = (0..structure.b.rows())
        .filter(|row| structure.b[(*row, 0)] != 0.0)
        .collect();
    assert!(!driven.is_empty());
    for (row, value) in structure.u.iter().enumerate() {
        if driven.contains(&row) {
            assert!(value.is_nan(), "row {row} is driven by V1 and read {value}");
        } else {
            assert_eq!(*value, 0.0, "row {row}");
        }
    }

    // Where `evaluate` succeeds, the two agree bit for bit.
    let values = BTreeMap::from([("vsupply".to_string(), 12.0)]);
    let full = system.evaluate(&values).unwrap();
    let structural = system.evaluate_structure(&values).unwrap();
    assert_eq!(format!("{full:?}"), format!("{structural:?}"));
}

/// A switched diode is stamped as a resistance with no Norton source, so its input is the
/// constant 0 rather than a `{name}_Ioff` symbol no caller supplies for a switch.
#[test]
fn a_switched_diode_needs_no_value_for_a_current_it_does_not_inject() {
    let mut options = BuildOptions::default();
    options.set_switch("DSW", SwitchState::On);
    let system = MnaBuilder::with_options(Dialect::Ngspice, options)
        .build_fragment("V1 in 0 12\nDSW in out\nR1 out 0 10")
        .unwrap();
    assert_eq!(system.input_values()[1].to_string(), "0");
    let numeric = system
        .evaluate(&BTreeMap::from([("Ron".to_string(), 1e-3)]))
        .expect("evaluates");
    assert_eq!(numeric.input_values, vec![12.0, 0.0]);
}
