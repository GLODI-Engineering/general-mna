//! A block's numeric field may be a parameter expression (#148).
//!
//! `SIG kind=sinwave va={A} freq=50` beside `.param A=5` used to be refused with
//! `field 'va' is not a number`: block fields were read as literal numbers only. The flattener
//! already substituted a `.subckt` formal into a block field, turning `va={AMP}` into `va={5}`,
//! and the field reader refused that too. So no subsystem instance could set a block's
//! amplitude, gain or frequency.
//!
//! What is asserted here is the number each block ends up holding:
//! - a top-level `.param`;
//! - a `.subckt` formal, two instances apart;
//! - a formal handed down a level and written in terms of a global;
//! - and the refusal of an expression that names nothing.

use general_mna::block_graph::{BlockKind, ConstValue};
use general_mna::{build_system, TransientFunction};
use general_spice_core::dialect::Dialect;

/// The value of the `kind=const` block called `name`.
fn constant(source: &str, name: &str) -> f64 {
    let system = build_system(source, Dialect::Ngspice).unwrap_or_else(|e| panic!("{e}"));
    let block = system
        .blocks
        .iter()
        .find(|block| block.name == name)
        .unwrap_or_else(|| panic!("no block '{name}'"));
    match &block.kind {
        BlockKind::Const(ConstValue::Scalar(value)) => *value,
        other => panic!("'{name}' is not a scalar const: {other:?}"),
    }
}

/// A resistor so the deck has an electrical half, as every real one does.
const LOAD: &str = "V1 a 0 1\nR1 a 0 1k\n";

#[test]
fn a_top_level_param_sets_a_block_field() {
    let source = format!(
        ".param A=5\n.param F=50\n{LOAD}\
         SIG kind=sinwave va={{A}} freq='F*2'\n\
         K kind=const value={{2*A+1m}}\n"
    );
    assert_eq!(constant(&source, "K"), 10.001);

    let system = build_system(&source, Dialect::Ngspice).unwrap();
    let sig = system.blocks.iter().find(|b| b.name == "SIG").unwrap();
    match &sig.kind {
        BlockKind::Waveform(TransientFunction::Sin { va, freq, .. }) => {
            assert_eq!(*va, 5.0, "va={{A}} reads the .param");
            assert_eq!(*freq, 100.0, "and a quoted expression is evaluated too");
        }
        other => panic!("expected a sine, got {other:?}"),
    }
}

#[test]
fn each_instance_of_a_subckt_sets_its_own_block_value() {
    let source = format!(
        ".SUBCKT LEAF p n AMP=1\n\
         K kind=const value={{AMP}}\n\
         R p n 1k\n\
         .ENDS LEAF\n\
         {LOAD}\
         X1 a 0 LEAF AMP=5\n\
         X2 a 0 LEAF AMP=2\n\
         X3 a 0 LEAF\n"
    );
    assert_eq!(constant(&source, "X1.K"), 5.0);
    assert_eq!(constant(&source, "X2.K"), 2.0);
    assert_eq!(constant(&source, "X3.K"), 1.0, "the definition's default");
}

#[test]
fn a_formal_handed_down_a_level_and_written_in_terms_of_a_global_resolves() {
    // `MID`'s formal `G` is passed into `LEAF` as `AMP={2*G}`, and `G` itself is given at the
    // top as an expression of the global `BASE`. The innermost block sees 2 * (BASE + 1).
    let source = format!(
        ".param BASE=3\n\
         .SUBCKT LEAF p n AMP=1\n\
         K kind=const value={{AMP}}\n\
         R p n 1k\n\
         .ENDS LEAF\n\
         .SUBCKT MID p n G=1\n\
         X2 p n LEAF AMP={{2*G}}\n\
         .ENDS MID\n\
         {LOAD}\
         XM a 0 MID G={{BASE+1}}\n"
    );
    assert_eq!(constant(&source, "XM.X2.K"), 8.0);
}

#[test]
fn a_bare_field_is_still_read_as_written() {
    // Only a field wrapped as an expression is evaluated: a bare signal name, a keyword and a
    // literal number reach the field reader unchanged, as they always did.
    let source = format!(".param A=5\n{LOAD}A2 kind=const value=7\nG kind=gain k=2 in=A2\n");
    assert_eq!(constant(&source, "A2"), 7.0);
}

#[test]
fn an_expression_that_names_nothing_is_refused_with_the_field_named() {
    let source = format!("{LOAD}SIG kind=sinwave va={{NOPE}} freq=50\n");
    let error = build_system(&source, Dialect::Ngspice).unwrap_err();
    assert!(
        error.contains("line 3: device 'SIG' field 'va' = {NOPE} does not evaluate"),
        "{error}"
    );
    assert!(error.contains("NOPE"), "{error}");
}
