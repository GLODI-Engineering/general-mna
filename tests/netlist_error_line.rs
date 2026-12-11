//! general-simulator#194: a netlist `parse_and_flatten_typed` refuses carries the line it refused, as
//! a number, so nobody downstream scrapes it out of the sentence.

use general_mna::{parse_and_flatten, parse_and_flatten_typed, NetlistError};
use general_spice_core::dialect::Dialect;

const BROKEN_ON_LINE_3: &str = "V1 in 0 12\nR1 in out 1k\nR2 out\nC1 out 0 1u\n";

#[test]
fn a_syntax_error_carries_its_line() {
    let error = parse_and_flatten_typed(BROKEN_ON_LINE_3, Dialect::Ngspice).unwrap_err();
    assert_eq!(error.line, Some(3), "{error:?}");
    // The sentence a person reads is the one it always was: the prefix, then the parser's own.
    assert_eq!(error.to_string(), format!("line 3: {}", error.message));
    assert!(!error.message.starts_with("line "), "{}", error.message);
}

/// A `+` continuation is one statement over two physical lines: the line is the first of them.
#[test]
fn a_continued_statement_reports_its_first_line() {
    let error = parse_and_flatten_typed("V1 in 0 12\nR1\n+ out\nC1 out 0 1u\n", Dialect::Ngspice)
        .unwrap_err();
    assert_eq!(error.line, Some(2), "{error:?}");
}

/// A hierarchy failure is not reported against a line, and says so with `None` rather than 0.
#[test]
fn a_hierarchy_error_has_no_line() {
    let error =
        parse_and_flatten_typed(".subckt amp a b\nR1 a b 1k\n", Dialect::Ngspice).unwrap_err();
    assert_eq!(error.line, None, "{error:?}");
    assert_eq!(error.to_string(), error.message);
}

/// `parse_and_flatten`'s error is the typed one's sentence, unchanged, and a caller whose own
/// error is a `String` reads it through `?` from either.
#[test]
fn the_untyped_error_is_the_typed_ones_sentence() {
    fn as_string(source: &str) -> Result<usize, String> {
        Ok(parse_and_flatten_typed(source, Dialect::Ngspice)?.len())
    }
    let typed = parse_and_flatten_typed(BROKEN_ON_LINE_3, Dialect::Ngspice).unwrap_err();
    let untyped = parse_and_flatten(BROKEN_ON_LINE_3, Dialect::Ngspice).unwrap_err();
    assert_eq!(untyped, typed.to_string());
    assert_eq!(as_string(BROKEN_ON_LINE_3).unwrap_err(), untyped);
    assert!(untyped.starts_with("line 3: "), "{untyped}");
    let back: NetlistError = untyped.into();
    assert_eq!(back.line, None, "a sentence is not parsed back into a line");
}
