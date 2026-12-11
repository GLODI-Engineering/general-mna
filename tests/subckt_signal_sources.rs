//! A block-driven `V`/`I` source inside a `.subckt` keeps its converter after flattening (#147).
//!
//! `Vs a b Vs_u` beside `Vs_u kind=sig2phys domain=voltage in=SIG` is the whole of a
//! signal-controlled voltage source: the card's value is a bare symbol naming the converter
//! block. At the top level it always worked. Inside a `.subckt` body the flattener renamed the
//! block to `X1.Vs_u` and left the card reading `Vs_u`, so the first step of a run failed with
//! `missing value for symbol 'Vs_u'`. A composite subsystem holding one of the
//! `source.*.signal` components compiles into exactly this shape.
//!
//! The rule asserted here: a `V`/`I` value that is a bare symbol naming an element or block
//! declared **in the same body** gets the same name that element or block got. Every other
//! symbol keeps resolving where it always did, and the last three tests say which.

use general_mna::{build_system, parse_and_flatten, Expression};
use general_spice_core::ast::Statement;
use general_spice_core::dialect::Dialect;

/// The deck from the issue, wrapped one level deeper: `LEAF` inside `MID`, so the converter is
/// `X1.X2.Vs_u` and the rename has to compose across two expansions.
const NESTED: &str = "\
.SUBCKT LEAF a b
Vs a b Vs_u
SIG kind=sinwave va=5 freq=50
Vs_u kind=sig2phys domain=voltage in=SIG
.ENDS LEAF
.SUBCKT MID p q
X2 p q LEAF
.ENDS MID
X1 n1 0 MID
Rload n1 0 10
";

/// Flattens, or panics with the refusal.
fn flat(source: &str) -> Vec<Statement> {
    parse_and_flatten(source, Dialect::Ngspice)
        .unwrap_or_else(|e| panic!("flatten refused this deck: {e}"))
}

/// The value tokens of the element card called `name` in the flattened deck, joined by spaces.
fn card(statements: &[Statement], name: &str) -> String {
    statements
        .iter()
        .find_map(|s| match s {
            Statement::ElementInstance(ei) if ei.name == name => Some(ei.raw_params.join(" ")),
            _ => None,
        })
        .unwrap_or_else(|| panic!("no element card named '{name}' after flattening"))
}

/// The symbol the assembled system reads for source `name`'s value: what a simulator binds to
/// a block output, by name, at every step.
fn source_symbol(source: &str, name: &str) -> String {
    let system = build_system(source, Dialect::Ngspice).expect("the deck builds");
    let column = system
        .mna
        .inputs()
        .iter()
        .position(|input| input == name)
        .unwrap_or_else(|| panic!("no source column '{name}': {:?}", system.mna.inputs()));
    match &system.mna.input_values()[column] {
        Expression::Symbol(symbol) => symbol.clone(),
        other => panic!("source '{name}' is not a symbol: {other:?}"),
    }
}

#[test]
fn a_nested_block_driven_source_names_its_converter_by_the_converters_flattened_name() {
    assert_eq!(card(&flat(NESTED), "X1.X2.Vs"), "X1.X2.Vs_u");

    let system = build_system(NESTED, Dialect::Ngspice).expect("the deck builds");
    let blocks: Vec<&str> = system.blocks.iter().map(|b| b.name.as_str()).collect();
    assert!(
        blocks.contains(&"X1.X2.Vs_u"),
        "the converter itself is renamed: {blocks:?}"
    );
    // The two names agree, which is the whole fix: the symbol the source reads is a block the
    // system declares, so nothing is left for the evaluator to report missing.
    assert_eq!(source_symbol(NESTED, "X1.X2.Vs"), "X1.X2.Vs_u");
}

#[test]
fn two_instances_of_one_definition_each_read_their_own_converter() {
    // A current source as well as a voltage one, and a `DC`-keyword spelling as well as the
    // bare one: every place `source_value` reads the value from.
    let source = "\
.SUBCKT LEAF a b cmd
Vs a b Vs_u
Vs_u kind=sig2phys domain=voltage in=cmd
Is a b DC Is_u
Is_u kind=sig2phys domain=current in=cmd
.ENDS LEAF
S5 kind=sinwave va=5 freq=50
S2 kind=sinwave va=2 freq=100
X1 n1 0 S5 LEAF
X2 n2 0 S2 LEAF
R1 n1 0 10
R2 n2 0 10
";
    let statements = flat(source);
    assert_eq!(card(&statements, "X1.Vs"), "X1.Vs_u");
    assert_eq!(card(&statements, "X2.Vs"), "X2.Vs_u");
    assert_eq!(card(&statements, "X1.Is"), "DC X1.Is_u");
    assert_eq!(card(&statements, "X2.Is"), "DC X2.Is_u");

    for (src, converter) in [
        ("X1.Vs", "X1.Vs_u"),
        ("X2.Vs", "X2.Vs_u"),
        ("X1.Is", "X1.Is_u"),
        ("X2.Is", "X2.Is_u"),
    ] {
        assert_eq!(source_symbol(source, src), converter);
    }
}

#[test]
fn a_global_param_used_as_a_source_value_is_not_renamed() {
    // `VDC` is declared at the top level, not in the body, so it is not the body's to rename:
    // the source inside `X1` must still read the global, and the system must still evaluate
    // it to 3. The same holds for a `.param` written inside the body, which is global once
    // the hierarchy is flat and is never prefixed.
    let source = "\
.param VDC=3
.SUBCKT BIAS p q
.param VB=2
Vdc p mid VDC
Vb mid q VB
.ENDS BIAS
X1 n1 0 BIAS
R1 n1 0 10
";
    let statements = flat(source);
    assert_eq!(card(&statements, "X1.Vdc"), "VDC");
    assert_eq!(card(&statements, "X1.Vb"), "VB");

    // The value the solver sees: `MnaSystem::evaluate` resolves a symbol against the deck's
    // `.param` defaults, so a renamed `X1.VDC` would come back as no value at all.
    let system = build_system(source, Dialect::Ngspice).expect("the deck builds");
    let numeric = system
        .mna
        .evaluate(&Default::default())
        .expect("the system evaluates against its .param defaults");
    let value = |name: &str| {
        let column = numeric
            .inputs
            .iter()
            .position(|input| input == name)
            .unwrap();
        numeric.input_values[column]
    };
    assert_eq!(value("X1.Vdc"), 3.0);
    assert_eq!(value("X1.Vb"), 2.0);
}

#[test]
fn a_bare_port_name_a_number_and_a_waveform_are_left_as_written() {
    // None of these names anything the body declares. A port is a node (or a signal binding,
    // which `in=` fields resolve, not source values), so a value spelled like one is not
    // moved; a number and a transient function are not symbols at all.
    let source = "\
.SUBCKT LEAF a b
V1 a b a
V2 a b 5
V3 a b SIN(0 1 50)
R1 a b 1k
.ENDS LEAF
X1 n1 0 LEAF
";
    let statements = flat(source);
    assert_eq!(card(&statements, "X1.V1"), "a");
    assert_eq!(card(&statements, "X1.V2"), "5");
    assert_eq!(card(&statements, "X1.V3"), "SIN(0 1 50)");
}

#[test]
fn a_source_whose_value_is_its_own_name_still_names_itself() {
    // A source valued by its own name is the caller-driven convention: a simulator supplies
    // the value under the source's name. The name is declared in the body, so it moves with
    // the card, and the self-reference survives flattening instead of becoming a free `Vx`.
    let source = "\
.SUBCKT LEAF a b
Vx a b Vx
R1 a b 1k
.ENDS LEAF
X1 n1 0 LEAF
";
    assert_eq!(card(&flat(source), "X1.Vx"), "X1.Vx");
    assert_eq!(source_symbol(source, "X1.Vx"), "X1.Vx");
}
