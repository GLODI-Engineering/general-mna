//! A `.param` written as arithmetic is read, or the deck is refused; it is never dropped (#125).
//!
//! Before #125 `.param rb={rbase*1}` was dropped with a warning that a consumer need not show,
//! and a device reading `{rb}` then failed at evaluation with `MissingSymbol("rb")`, far from
//! the card that caused it. These assert both halves of the fix: arithmetic over numbers and
//! symbols becomes a default that evaluates exactly like the plain spelling, and a value that
//! still cannot be read is refused at its own `.param` line when the circuit reads it.

use std::collections::BTreeMap;

use general_mna::{parse_and_flatten, BuildError, MnaBuilder, MnaSystem};
use general_spice_core::dialect::Dialect;

fn build(source: &str) -> Result<MnaSystem, BuildError> {
    let statements = parse_and_flatten(source, Dialect::Ngspice).expect("parses");
    MnaBuilder::new(Dialect::Ngspice).build_statements(&statements)
}

fn a_matrix(source: &str) -> Vec<u64> {
    let system = build(source).unwrap_or_else(|e| panic!("{source:?}: {e}"));
    let numeric = system.evaluate(&BTreeMap::new()).expect("evaluates");
    numeric.a.as_slice().iter().map(|v| v.to_bits()).collect()
}

#[test]
fn arithmetic_defaults_evaluate_like_their_plain_spelling() {
    let circuit = "V1 a 0 1\nR1 a b {ra}\nR2 b 0 {rb}\nR3 b 0 {rc}\n";
    let plain = a_matrix(&format!(
        ".param ra=2\n.param rb=2\n.param rc=0.5\n{circuit}"
    ));
    for params in [
        // The deck from the issue, and the spellings around it.
        ".param rbase=2\n.param ra={rbase} rb={rbase*1}\n.param rc={rbase/4}\n",
        ".param rbase=2\n.param ra={rbase+0} rb={(rbase)} rc={1/(2*rbase)*2}\n",
        ".param rbase=2\n.param ra={sqrt(4)} rb={4-rbase} rc={-rbase/-4}\n",
        ".param ra={1k*2m} rb={2m*1k} rc={500m}\n",
    ] {
        assert_eq!(a_matrix(&format!("{params}{circuit}")), plain, "{params}");
    }
}

#[test]
fn an_unreadable_param_the_circuit_reads_is_refused_at_its_line() {
    let error = build(".param rbase=2\n.param rb={rbase**2}\nV1 a 0 1\nR1 a 0 {rb}\n")
        .expect_err("refused")
        .to_string();
    assert!(error.starts_with("line 2: parameter 'rb'"), "{error}");
    assert!(error.contains("exponentiation"), "{error}");

    // Read through another default counts as read.
    let error = build(".param rx={pow(2,2)}\n.param rb={rx*2}\nV1 a 0 1\nR1 a 0 {rb}\n")
        .expect_err("refused")
        .to_string();
    assert!(error.contains("parameter 'rx'"), "{error}");
    assert!(error.contains("function 'pow'"), "{error}");
}

#[test]
fn an_unreadable_param_nothing_reads_is_a_warning_not_a_refusal() {
    // A deck may carry `.param`s for another simulator's directives; the circuit does not
    // depend on them, so they do not stop the build, and the warning says why it was not read.
    let system = build(".param tstop={pow(2,3)}\nV1 a 0 1\nR1 a 0 2\n").expect("builds");
    assert!(
        system
            .warnings()
            .iter()
            .any(|w| w.contains("'tstop'") && w.contains("function 'pow'")),
        "{:?}",
        system.warnings()
    );
}

#[test]
fn a_device_value_may_be_arithmetic_too() {
    assert_eq!(
        a_matrix(".param r=1\nV1 a 0 1\nR1 a 0 {2*r}\n"),
        a_matrix("V1 a 0 1\nR1 a 0 2\n")
    );
}
