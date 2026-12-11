//! A `.param` whose default reads a name nothing declares is reported by that name (#90).
//!
//! Before #90 `.param RTOTAL=rbase`, with no `rbase` anywhere, failed at evaluation with
//! `MissingSymbol("rtotal")`: the one name in the deck that *is* declared. These assert that the
//! error now names the parameter and the undeclared symbol under it, through a chain of
//! parameters, on every path that evaluates `A` and `K`, and that nothing changes for a caller
//! who supplies the value.
//!
//! A source *value* reading such a parameter is not an error at all, by design: the input
//! becomes NaN and is left out of `u` (#135).

use std::collections::BTreeMap;

use general_mna::{parse_and_flatten, EvaluationCache, EvaluationError, MnaBuilder, MnaSystem};
use general_spice_core::dialect::Dialect;

fn build(source: &str) -> MnaSystem {
    let statements = parse_and_flatten(source, Dialect::Ngspice).expect("parses");
    MnaBuilder::new(Dialect::Ngspice)
        .build_statements(&statements)
        .unwrap_or_else(|e| panic!("{source:?}: {e}"))
}

fn missing(name: &str) -> EvaluationError {
    EvaluationError::MissingSymbol(name.to_string())
}

/// The issue's own deck.
const ONE_LEVEL: &str = "\
.param RTOTAL=rbase
V1 in 0 12
R1 in out {rtotal}
R2 out 0 1k
";

/// The undeclared name two parameters down.
const TWO_LEVELS: &str = "\
.param RTOTAL=rmid
.param RMID=rbase
V1 in 0 12
R1 in out {rtotal}
R2 out 0 1k
";

fn declared_name(error: &EvaluationError) -> String {
    let EvaluationError::UnresolvedParameter { parameter, .. } = error else {
        panic!("expected UnresolvedParameter, got {error:?}");
    };
    parameter.to_ascii_lowercase()
}

#[test]
fn the_error_names_the_undeclared_symbol_under_the_parameter() {
    let error = build(ONE_LEVEL).evaluate(&BTreeMap::new()).unwrap_err();
    assert_eq!(declared_name(&error), "rtotal");
    let EvaluationError::UnresolvedParameter { cause, .. } = &error else {
        unreachable!()
    };
    assert_eq!(**cause, missing("rbase"), "{error}");
    let sentence = error.to_string();
    assert!(sentence.contains("rbase"), "{sentence}");
    assert!(
        sentence.to_ascii_lowercase().contains("parameter 'rtotal'"),
        "{sentence}"
    );
}

#[test]
fn a_chain_of_parameters_ends_at_the_name_nothing_declares() {
    let error = build(TWO_LEVELS).evaluate(&BTreeMap::new()).unwrap_err();
    let EvaluationError::UnresolvedParameter { parameter, cause } = &error else {
        panic!("{error:?}");
    };
    assert_eq!(parameter.to_ascii_lowercase(), "rtotal");
    let EvaluationError::UnresolvedParameter {
        parameter: inner,
        cause: root,
    } = cause.as_ref()
    else {
        panic!("{error:?}");
    };
    assert_eq!(inner.to_ascii_lowercase(), "rmid");
    assert_eq!(**root, missing("rbase"), "{error}");
}

/// The cached paths return the same error as `evaluate`, on a cold cache and on a warm one.
#[test]
fn every_evaluation_path_says_the_same() {
    let system = build(ONE_LEVEL);
    let none = BTreeMap::new();
    let expected = system.evaluate(&none).unwrap_err();

    let mut cache = EvaluationCache::default();
    assert_eq!(
        system.evaluate_cached(&none, &mut cache).unwrap_err(),
        expected
    );
    assert_eq!(
        system.evaluate_cached_view(&none, &mut cache).err(),
        Some(expected.clone())
    );
}

#[test]
fn supplying_the_undeclared_symbol_resolves_the_chain() {
    let system = build(TWO_LEVELS);
    let values = BTreeMap::from([("rbase".to_string(), 1000.0)]);
    let numeric = system.evaluate(&values).expect("evaluates");
    let supplied_directly = system
        .evaluate(&BTreeMap::from([("rtotal".to_string(), 1000.0)]))
        .expect("evaluates");
    assert_eq!(numeric.a, supplied_directly.a);
}

/// A symbol nothing declares and no parameter stands for is still `MissingSymbol`, unchanged.
#[test]
fn a_plain_missing_symbol_is_unchanged() {
    let system = build("V1 in 0 12\nR1 in 0 {rload}\n");
    assert_eq!(
        system.evaluate(&BTreeMap::new()).unwrap_err(),
        missing("rload")
    );
}

/// Two parameters that read each other: the chain stops where it would repeat, rather than
/// recursing, and still names both.
#[test]
fn a_cycle_of_parameters_is_reported_without_looping() {
    let system = build(".param RA=rb\n.param RB=ra\nV1 in 0 12\nR1 in 0 {ra}\n");
    let error = system.evaluate(&BTreeMap::new()).unwrap_err();
    let sentence = error.to_string().to_ascii_lowercase();
    assert!(sentence.contains("parameter 'ra'"), "{sentence}");
    assert!(sentence.contains("parameter 'rb'"), "{sentence}");
}
