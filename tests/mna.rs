use std::collections::BTreeMap;

use general_mna::{
    average, BuildError, BuildOptions, EvaluationCache, Expression, MnaBuilder, StateSpaceError,
    SwitchState, WeightedPhase,
};
use general_spice_core::Dialect;

fn numeric(
    system: &general_mna::MnaSystem,
    values: &[(&str, f64)],
) -> general_mna::NumericMnaSystem {
    let values = values
        .iter()
        .map(|(name, value)| ((*name).to_string(), *value))
        .collect::<BTreeMap<_, _>>();
    system.evaluate(&values).unwrap()
}

fn index(system: &general_mna::MnaSystem, name: &str) -> usize {
    system
        .unknowns()
        .iter()
        .position(|item| item == name)
        .unwrap()
}

#[test]
fn voltage_divider_builds_expected_descriptor_system() {
    let system = MnaBuilder::new(Dialect::Ngspice)
        .build_fragment("V1 1 0 DC 10\nR1 1 2 2k\nR2 2 0 3k")
        .unwrap();
    let evaluated = numeric(&system, &[]);

    assert_eq!(system.unknowns(), ["V(1)", "V(2)", "I(V1)"]);
    assert_eq!(system.inputs(), ["V1"]);
    assert!((evaluated.a[(0, 0)] - 1.0 / 2000.0).abs() < 1e-15);
    assert!((evaluated.a[(1, 1)] - (1.0 / 2000.0 + 1.0 / 3000.0)).abs() < 1e-15);
    assert_eq!(evaluated.a[(0, 2)], 1.0);
    assert_eq!(evaluated.a[(2, 0)], 1.0);
    assert_eq!(evaluated.b[(2, 0)], 1.0);
    assert_eq!(system.u()[2], Expression::Constant(10.0));
}

#[test]
fn rc_descriptor_reduces_to_expected_state_space() {
    let system = MnaBuilder::new(Dialect::Ngspice)
        .build_fragment("V1 1 0 1\nR1 1 2 R\nC1 2 0 C")
        .unwrap();
    let evaluated = numeric(&system, &[("R", 1000.0), ("C", 1e-6)]);
    let state_space = evaluated.to_state_space(1e-12).unwrap();

    assert_eq!(state_space.states, ["V(2)"]);
    assert!((state_space.a[(0, 0)] + 1000.0).abs() < 1e-9);
    assert!((state_space.b[(0, 0)] - 1000.0).abs() < 1e-9);
}

#[test]
fn controlled_source_can_precede_its_controlling_voltage_source() {
    let system = MnaBuilder::new(Dialect::Ngspice)
        .build_fragment("F1 2 0 Vsense 2\nR1 2 0 1k\nVsense 1 0 1")
        .unwrap();
    let evaluated = numeric(&system, &[]);
    let output = index(&system, "V(2)");
    let control = index(&system, "I(Vsense)");
    assert_eq!(evaluated.a[(output, control)], 2.0);
}

#[test]
fn mutual_inductance_uses_spice_coupling_coefficient_definition() {
    let system = MnaBuilder::new(Dialect::Ngspice)
        .build_fragment("L1 1 0 4\nL2 2 0 9\nK1 L1 L2 0.5")
        .unwrap();
    let evaluated = numeric(&system, &[]);
    let first = index(&system, "I(L1)");
    let second = index(&system, "I(L2)");
    assert!((evaluated.k[(first, second)] + 3.0).abs() < 1e-12);
    assert_eq!(evaluated.k[(first, second)], evaluated.k[(second, first)]);
}

#[test]
fn capacitor_only_loop_reports_precise_singular_storage_error() {
    // A floating triangle of capacitors with no resistive path to ground:
    // the three node-voltage KCL rows sum to zero, so the reduced storage
    // block is rank-deficient (one voltage is not independent of the rest).
    let system = MnaBuilder::new(Dialect::Ngspice)
        .build_fragment("C1 1 2 C\nC2 2 3 C\nC3 3 1 C")
        .unwrap();
    let evaluated = numeric(&system, &[("C", 1e-6)]);
    let err = evaluated.to_state_space(1e-12).unwrap_err();

    let message = err.to_string();
    assert!(message.contains("capacitor-only loop"), "{message}");
    match err {
        StateSpaceError::SingularStorageBlock { unknown, block } => {
            assert!(unknown.starts_with("V("), "{unknown}");
            assert_eq!(block.len(), 3);
        }
        other => panic!("expected SingularStorageBlock, got {other:?}"),
    }
}

#[test]
fn perfectly_coupled_inductors_report_precise_singular_storage_error() {
    // Two independently driven inductors coupled at k=1 (an ideal, lossless
    // transformer with no leakage inductance) make the 2x2 inductance
    // sub-matrix exactly singular: L1*L2*(1 - k^2) = 0.
    let system = MnaBuilder::new(Dialect::Ngspice)
        .build_fragment(
            "V1 1 0 DC 1\nR1 1 2 1\nL1 2 0 1m\nV2 3 0 DC 1\nR2 3 4 1\nL2 4 0 1m\nK1 L1 L2 1",
        )
        .unwrap();
    let evaluated = numeric(&system, &[]);
    let err = evaluated.to_state_space(1e-12).unwrap_err();

    let message = err.to_string();
    assert!(message.contains("inductor-only cut-set"), "{message}");
    match err {
        StateSpaceError::SingularStorageBlock { unknown, block } => {
            assert!(unknown.starts_with("I("), "{unknown}");
            assert_eq!(block.len(), 2);
        }
        other => panic!("expected SingularStorageBlock, got {other:?}"),
    }
}

#[test]
fn converter_switch_phases_average_with_duty_ratio() {
    let netlist = "V1 in 0 Vin\nS1 in sw ctrl 0 ideal\nL1 sw out L\nC1 out 0 C\nR1 out 0 R";
    let mut on_options = BuildOptions::default();
    on_options.set_switch("s1", SwitchState::On);
    let on = MnaBuilder::with_options(Dialect::Ngspice, on_options)
        .build_fragment(netlist)
        .unwrap();

    let mut off_options = BuildOptions::default();
    off_options.set_switch("S1", SwitchState::Off);
    let off = MnaBuilder::with_options(Dialect::Ngspice, off_options)
        .build_fragment(netlist)
        .unwrap();

    assert!(!on.unknowns().iter().any(|name| name == "V(ctrl)"));
    let duty = Expression::symbol("D");
    let complement = Expression::one() - duty.clone();
    let averaged = average(&[
        WeightedPhase {
            system: &on,
            weight: &duty,
        },
        WeightedPhase {
            system: &off,
            weight: &complement,
        },
    ])
    .unwrap();

    let input = index(&averaged, "V(in)");
    let switched = index(&averaged, "V(sw)");
    let expression = averaged.a()[(input, switched)].to_string();
    assert!(expression.contains("D"));
    assert!(expression.contains("Ron"));
    assert!(expression.contains("Roff"));

    // `Vin` is left out on purpose: a state-space reduction needs `A`, `K` and `B`, not the
    // source's value, so this is the structural evaluation (#135).
    let values = [
        ("D", 0.4),
        ("Ron", 1e-3),
        ("Roff", 1e9),
        ("L", 100e-6),
        ("C", 100e-6),
        ("R", 10.0),
    ]
    .into_iter()
    .map(|(name, value)| (name.to_string(), value))
    .collect::<BTreeMap<_, _>>();
    let evaluated = averaged.evaluate_structure(&values).unwrap();
    let state_space = evaluated.to_state_space(1e-12).unwrap();
    assert_eq!(state_space.states.len(), 2);
    assert!(state_space.states.contains(&"I(L1)".to_string()));
    assert!(state_space.states.contains(&"V(out)".to_string()));
}

#[test]
fn nonlinear_devices_are_not_silently_discarded() {
    // 'D' (diode) is intentionally supported now, as a companion-model conductance plus a
    // Norton current source with per-instance symbolic parameters (see
    // `diode_is_stamped_as_symbolic_conductance_plus_norton_current_source` below) — the split
    // exists exactly so an external caller (e.g. a piecewise-linear circuit solver) can decide
    // per-timestep numeric values without this crate knowing anything about diode physics. A
    // device with no linear-or-externally-parameterized stamp at all, like a BJT, must still be
    // reported rather than silently dropped.
    let error = MnaBuilder::new(Dialect::Ngspice)
        .build_fragment("Q1 1 0 2 bjt_model")
        .unwrap_err();
    assert!(matches!(error, BuildError::UnsupportedElement(_)));
}

#[test]
fn diode_is_stamped_as_symbolic_conductance_plus_norton_current_source() {
    // D1 anode=1, cathode=0 (ground); companion model I = G*V + Ioff, with G and Ioff left as
    // per-instance symbols (`D1_G`, `D1_Ioff`) for the caller to resolve numerically however it
    // decides which segment of a piecewise-linear device curve is currently active.
    let system = MnaBuilder::new(Dialect::Ngspice)
        .build_fragment("D1 1 0 diode_model")
        .unwrap();

    assert_eq!(system.unknowns(), ["V(1)"]);
    assert_eq!(system.inputs(), ["D1"]);
    assert_eq!(system.a()[(0, 0)].to_string(), "D1_G");
    assert_eq!(system.input_values()[0].to_string(), "D1_Ioff");

    // Node 1 is the only row; B's entry there must be -1 (matching a real `I` source's own
    // sign convention, since the diode's Norton current source is stamped by literally the
    // same `stamp_current_source` function) so that u[0] = B[0][0] * Ioff = -Ioff.
    assert_eq!(system.b()[(0, 0)].to_string(), "-1");
    assert_eq!(system.u()[0].to_string(), "-1 * D1_Ioff");

    let evaluated = system
        .evaluate(&BTreeMap::from([
            ("D1_G".to_string(), 2.0),
            ("D1_Ioff".to_string(), 3.0),
        ]))
        .unwrap();
    assert!((evaluated.a[(0, 0)] - 2.0).abs() < 1e-12);
    assert!((evaluated.u[0] - (-3.0)).abs() < 1e-12);
}

#[test]
fn parameter_defaults_and_numeric_lookup_are_case_insensitive() {
    let system = MnaBuilder::new(Dialect::Ngspice)
        .build_fragment(".param RLOAD=2k\nV1 1 0 1\nR1 1 0 rload")
        .unwrap();
    let evaluated = numeric(&system, &[]);
    assert!((evaluated.a[(0, 0)] - 0.0005).abs() < 1e-15);
}

#[test]
fn the_evaluation_cache_hits_when_a_param_and_its_device_differ_only_in_case() {
    // The spelling above, through the cached entry point. The answers always agreed -- a miss
    // falls through to a full evaluation -- so what has to be asserted is the *hit*: before
    // #88 this rebuilt `A` and `K` on every one of the ten steps, for the whole run, and
    // nothing reported it.
    let system = MnaBuilder::new(Dialect::Ngspice)
        .build_fragment(".param RLOAD=2k\nV1 1 0 12\nR1 1 0 rload\nC1 1 0 1u")
        .unwrap();
    let mut cache = EvaluationCache::new(&system);

    for step in 0..10 {
        // Only the source value moves, which is the transient case the cache exists for.
        let values = BTreeMap::from([("V1".to_string(), 12.0 + f64::from(step))]);
        let cached = system.evaluate_cached(&values, &mut cache).unwrap();
        assert_eq!(cached.a, system.evaluate(&values).unwrap().a);
    }

    assert_eq!(
        (cache.rebuilds(), cache.reuses()),
        (1, 9),
        "the cache did not hit: the device writes 'rload' and the .param writes 'RLOAD'"
    );
}

#[test]
fn sin_source_is_stamped_as_a_symbol_not_a_baked_literal() {
    let system = MnaBuilder::new(Dialect::Ngspice)
        .build_fragment("V1 1 0 SIN(0 10 1000 0 0 0)\nR1 1 0 1k")
        .unwrap();

    assert_eq!(system.inputs(), ["V1"]);
    // A transient-function source is a symbol referencing its own element name -- not a
    // baked-in literal -- exactly like a PWL diode's `{name}_Ioff` above, so the caller can
    // supply a different numeric value every step.
    assert_eq!(system.input_values()[0].to_string(), "V1");
    assert_eq!(system.transient_sources().len(), 1);
    let sin = &system.transient_sources()["V1"];
    // Quarter period of a 1000Hz sine starting at 0: t=250us -> value = 10.
    assert!((sin.value_at(2.5e-4) - 10.0).abs() < 1e-6);

    // V1's own KVL row is "I(V1)" (a voltage source's B column is stamped on its own branch
    // row, not directly on a node row -- see `stamp_voltage_source`), not row 0.
    let branch_row = index(&system, "I(V1)");

    // Without the caller supplying "V1", evaluating the sources is an error naming it: until
    // #135 it was NaN, skipped, and `u` there read 0, a 0 V source nobody asked for. The
    // structural evaluation still answers, with NaN in the one row the source drives.
    assert_eq!(
        system.evaluate(&BTreeMap::new()).unwrap_err(),
        general_mna::EvaluationError::MissingSymbol("V1".to_string())
    );
    let structure = system.evaluate_structure(&BTreeMap::new()).unwrap();
    assert!(structure.u[branch_row].is_nan());
    assert!(structure
        .u
        .iter()
        .enumerate()
        .all(|(row, value)| row == branch_row || *value == 0.0));

    // With the caller supplying the transient function's own value at some t, u reflects it
    // exactly -- this is the whole point: the same MnaSystem, evaluated with different
    // caller-supplied "V1" values, reproduces different circuit states as if V1 varies with
    // time, without general-mna itself knowing anything about "time."
    let evaluated_at_quarter_period = system
        .evaluate(&BTreeMap::from([("V1".to_string(), sin.value_at(2.5e-4))]))
        .unwrap();
    assert!((evaluated_at_quarter_period.u[branch_row] - 10.0).abs() < 1e-9);
}

#[test]
fn plain_dc_source_is_unaffected_by_transient_source_support() {
    // A source with no transient function must keep the exact existing behavior: a baked
    // literal, and an empty transient_sources map -- confirms adding SIN/PULSE/EXP/PWL/SFFM
    // support didn't change anything for the (overwhelmingly common) static-value case.
    let system = MnaBuilder::new(Dialect::Ngspice)
        .build_fragment("V1 1 0 DC 10\nR1 1 0 1k")
        .unwrap();
    assert_eq!(system.input_values()[0].to_string(), "10");
    assert!(system.transient_sources().is_empty());
}

// ---------------------------------------------------------------------------------------------
// Unknown trailing fields on a device card (general-mna#2)
// ---------------------------------------------------------------------------------------------

fn build_error(source: &str) -> BuildError {
    MnaBuilder::new(Dialect::Ngspice)
        .build_fragment(source)
        .unwrap_err()
}

#[test]
fn unknown_device_field_is_rejected_with_a_line_numbered_message() {
    // The bug this test exists for: `wibble=5` used to be dropped without a word, so the deck
    // ran and produced a plausible waveform for a circuit nobody wrote.
    let error = build_error("V1 a 0 10\nR1 a b 1000\nC1 b 0 1e-6 wibble=5\n");
    assert_eq!(
        error.to_string(),
        "line 3: device 'C1' unknown field 'wibble' (device C accepts only: ic)"
    );
}

#[test]
fn unknown_device_field_names_a_letter_with_no_fields_at_all() {
    let error = build_error("V1 a 0 10\nR1 a 0 1000 tc1=0.001\n");
    assert_eq!(
        error.to_string(),
        "line 2: device 'R1' unknown field 'tc1' (device R accepts no key=value fields)"
    );
}

#[test]
fn extra_positional_parameter_on_a_two_terminal_value_device_is_rejected() {
    let error = build_error("V1 a 0 10\nR1 a 0 1000 2000\n");
    assert_eq!(
        error.to_string(),
        "line 2: device 'R1' unexpected extra parameter '2000' (device R takes exactly one value)"
    );
}

#[test]
fn device_field_check_is_case_insensitive_and_accepts_the_known_key() {
    // `IC=` and `ic=` are the same field, and neither is an error on a capacitor.
    for source in [
        "C1 b 0 1e-6 IC=5\nR1 a b 1\nV1 a 0 1",
        "C1 b 0 1e-6 ic=5\nR1 a b 1\nV1 a 0 1",
    ] {
        MnaBuilder::new(Dialect::Ngspice)
            .build_fragment(source)
            .unwrap();
    }
}

#[test]
fn unstamped_devices_keep_their_own_parameter_syntax() {
    // An `M` card's `L=1u W=10u` is valid netlist text this crate simply has no model for.
    // Field-checking it would turn `IgnoreWithWarning` into a hard error, which is not this
    // change's business -- only devices with a stamp are held to a known parameter grammar.
    let options = BuildOptions {
        unsupported_elements: general_mna::UnsupportedElementPolicy::IgnoreWithWarning,
        ..BuildOptions::default()
    };
    let system = MnaBuilder::with_options(Dialect::Ngspice, options)
        .build_fragment("V1 d 0 5\nR1 d 0 1k\nM1 d g s b NMOS L=1u W=10u\n")
        .unwrap();
    assert_eq!(system.warnings().len(), 1);
}

#[test]
fn existing_source_syntax_still_parses() {
    // Positional `DC`/`AC`/transient-function tokens on V/I, a model name on D, and a
    // controlling-source name on F are all open positional grammars that must keep working.
    for source in [
        "V1 1 0 DC 10\nR1 1 0 1k",
        "V1 1 0 SIN(0 10 1000 0 0 0)\nR1 1 0 1k",
        "F1 2 0 Vsense 2\nR1 2 0 1k\nVsense 1 0 1",
        "L1 1 0 4\nL2 2 0 9\nK1 L1 L2 0.5",
    ] {
        MnaBuilder::new(Dialect::Ngspice)
            .build_fragment(source)
            .unwrap_or_else(|e| panic!("{source:?} should still parse, got {e}"));
    }
}

// ---------------------------------------------------------------------------------------------
// Positional device-card parameters (general-mna#4)
// ---------------------------------------------------------------------------------------------

#[test]
fn a_stray_word_after_a_source_value_is_rejected() {
    let error = build_error("V1 1 0 10 wibble\nR1 1 0 1k\n");
    assert_eq!(
        error.to_string(),
        "line 1: device 'V1' unexpected extra parameter 'wibble' (device V takes a DC value, an \
         'ac' specification, and/or one of SIN/PULSE/EXP/PWL/SFFM)"
    );
}

#[test]
fn a_second_bare_source_value_is_rejected() {
    let error = build_error("I1 1 0 10 20\nR1 1 0 1k\n");
    assert_eq!(
        error.to_string(),
        "line 1: device 'I1' unexpected extra parameter '20' (device I takes a DC value, an 'ac' \
         specification, and/or one of SIN/PULSE/EXP/PWL/SFFM)"
    );
}

#[test]
fn a_misspelled_source_function_is_rejected_rather_than_read_as_a_value() {
    let error = build_error("V1 1 0 SNI(0 10 1000)\nR1 1 0 1k\n");
    assert_eq!(
        error.to_string(),
        "line 1: device 'V1' unknown source function 'SNI' (device V accepts \
         SIN/PULSE/EXP/PWL/SFFM)"
    );
}

#[test]
fn a_source_function_with_the_wrong_argument_count_is_rejected() {
    // PWL needs (time, value) pairs; an odd argument list is a dropped or duplicated number.
    let error = build_error("V1 1 0 PWL(0 0 1m)\nR1 1 0 1k\n");
    assert_eq!(
        error.to_string(),
        "line 1: device 'V1' 'PWL(0 0 1m)' is not a valid PWL parameter list"
    );
}

#[test]
fn a_dc_keyword_with_nothing_after_it_is_rejected() {
    let error = build_error("V1 1 0 DC\nR1 1 0 1k\n");
    assert_eq!(
        error.to_string(),
        "line 1: device 'V1' 'dc' is not followed by a value"
    );
}

#[test]
fn an_unterminated_source_function_is_rejected() {
    let error = build_error("V1 1 0 SIN(0 10 1000\nR1 1 0 1k\n");
    assert_eq!(
        error.to_string(),
        "line 1: device 'V1' 'SIN(' is never closed by a ')'"
    );
}

#[test]
fn every_legitimate_source_clause_form_still_parses() {
    for source in [
        "V1 1 0 10\nR1 1 0 1k",
        "V1 1 0 DC 10\nR1 1 0 1k",
        "V1 1 0 DC 10 AC 1\nR1 1 0 1k",
        "V1 1 0 AC 1 0\nR1 1 0 1k",
        "V1 1 0 SIN(0 10 1000 0 0 0)\nR1 1 0 1k",
        "V1 1 0 PULSE(0 5 1m 100n 100n 2m 4m)\nR1 1 0 1k",
        "V1 1 0 DC 0 SIN(0 10 1000)\nR1 1 0 1k",
        "I1 1 0 PWL(0 0 1m 5)\nR1 1 0 1k",
    ] {
        MnaBuilder::new(Dialect::Ngspice)
            .build_fragment(source)
            .unwrap_or_else(|e| panic!("{source:?} should parse, got {e}"));
    }
}

#[test]
fn a_transient_function_after_a_dc_clause_is_no_longer_dropped() {
    // `TransientFunction::parse` only ever looked at the first parameter token, so this card
    // silently simulated a flat 0 V source. The SIN is the source's value now, as a symbol the
    // caller resolves per step -- the same treatment a leading SIN( already got.
    let system = MnaBuilder::new(Dialect::Ngspice)
        .build_fragment("V1 1 0 DC 0 SIN(0 10 1000)\nR1 1 0 1k")
        .unwrap();
    assert_eq!(system.transient_sources().len(), 1);
    assert_eq!(system.input_values()[0].to_string(), "V1");
}

#[test]
fn an_ac_only_source_has_the_spice_default_dc_value_of_zero() {
    // It used to be read as `params.first()`, i.e. a source whose value was a symbol named AC.
    let system = MnaBuilder::new(Dialect::Ngspice)
        .build_fragment("V1 1 0 AC 1\nR1 1 0 1k")
        .unwrap();
    assert_eq!(system.input_values()[0].to_string(), "0");
}

#[test]
fn an_extra_value_on_a_controlled_source_is_rejected() {
    let error = build_error("Vsense 1 0 1\nR1 2 0 1k\nF1 2 0 Vsense 2 3\n");
    assert_eq!(
        error.to_string(),
        "line 3: device 'F1' unexpected extra parameter '3' (device F takes exactly two values, \
         a controlling source name and a gain)"
    );
}

#[test]
fn an_extra_value_on_a_four_node_vcvs_is_rejected() {
    let error = build_error("V1 1 0 1\nR1 2 0 1k\nE1 2 0 1 0 3 4\n");
    assert_eq!(
        error.to_string(),
        "line 3: device 'E1' unexpected extra parameter '4' (device E takes exactly one value)"
    );
}

#[test]
fn an_extra_value_on_a_mutual_inductance_is_rejected() {
    // K's coupling coefficient is its only parameter; general-spice-core hands every earlier
    // token over as an inductor name, so the surviving extra token is unambiguously wrong.
    let error = build_error("L1 1 0 4\nL2 2 0 9\nK1 L1 L2 0.5 0.6\n");
    assert!(
        error.to_string().contains("unknown coupled inductor '0.5'"),
        "{error}"
    );
}

#[test]
fn a_behavioral_vcvs_still_reports_the_form_it_is_missing() {
    // The two-node `VALUE={...}` form is not stamped by this crate at all. Field-checking it
    // first would have replaced that message with a misleading `unknown field 'value'`.
    let error = build_error("V1 1 0 1\nR1 2 0 1k\nE1 2 0 VALUE={V(1)*2}\n");
    assert_eq!(
        error.to_string(),
        "cannot stamp element 'E1': requires the classic four-node linear form"
    );
}

#[test]
fn a_diode_keeps_its_model_name_area_and_off_hint() {
    for source in [
        "V1 1 0 1\nD1 1 0\nR1 1 0 1k",
        "V1 1 0 1\nD1 1 0 DMOD\nR1 1 0 1k",
        "V1 1 0 1\nD1 1 0 DMOD 2\nR1 1 0 1k",
        "V1 1 0 1\nD1 1 0 DMOD 2 OFF\nR1 1 0 1k",
    ] {
        MnaBuilder::new(Dialect::Ngspice)
            .build_fragment(source)
            .unwrap_or_else(|e| panic!("{source:?} should parse, got {e}"));
    }
}

#[test]
fn a_fourth_positional_on_a_diode_is_rejected() {
    let error = build_error("V1 1 0 1\nD1 1 0 DMOD 2 wibble\nR1 1 0 1k\n");
    assert_eq!(
        error.to_string(),
        "line 2: device 'D1' unexpected extra parameter 'wibble' (device D takes a model name, \
         an optional area factor and an optional 'off')"
    );
}

// ---------------------------------------------------------------------------------------------
// ic= initial conditions (general-mna#3, general-mna#5)
// ---------------------------------------------------------------------------------------------

#[test]
fn no_ic_means_no_initial_state_at_all() {
    // Ok(None), not an all-zero vector: a caller keeps its own "start from rest" default.
    let system = MnaBuilder::new(Dialect::Ngspice)
        .build_fragment("V1 a 0 10\nR1 a b 1000\nC1 b 0 1e-6")
        .unwrap();
    assert!(system.initial_conditions().is_empty());
    assert_eq!(
        system
            .initial_state(
                &BTreeMap::new(),
                general_mna::DEFAULT_INITIAL_STATE_TOLERANCE
            )
            .unwrap(),
        None
    );
}

fn ic_state(source: &str) -> (general_mna::MnaSystem, Vec<f64>) {
    let system = MnaBuilder::new(Dialect::Ngspice)
        .build_fragment(source)
        .unwrap();
    let x = system
        .initial_state(
            &BTreeMap::new(),
            general_mna::DEFAULT_INITIAL_STATE_TOLERANCE,
        )
        .unwrap()
        .unwrap();
    assert_eq!(x.len(), system.order());
    (system, x)
}

fn ic_error(source: &str) -> general_mna::InitialStateError {
    MnaBuilder::new(Dialect::Ngspice)
        .build_fragment(source)
        .unwrap()
        .initial_state(
            &BTreeMap::new(),
            general_mna::DEFAULT_INITIAL_STATE_TOLERANCE,
        )
        .unwrap_err()
}

#[test]
fn an_ic_does_not_change_the_system_that_gets_solved() {
    // The whole point of an assignment: `ic=` is a statement about `x` at one instant, so the
    // circuit's own equations -- and the unknown ordering built from them -- are byte-identical
    // with and without it.
    let with = MnaBuilder::new(Dialect::Ngspice)
        .build_fragment("V1 a 0 10\nR1 a b 1000\nC1 b 0 1e-6 ic=5\nL1 b 0 1e-3 ic=2")
        .unwrap();
    let without = MnaBuilder::new(Dialect::Ngspice)
        .build_fragment("V1 a 0 10\nR1 a b 1000\nC1 b 0 1e-6\nL1 b 0 1e-3")
        .unwrap();
    assert_eq!(with.unknowns(), without.unknowns());
    assert_eq!(with.a(), without.a());
    assert_eq!(with.k(), without.k());
    assert_eq!(with.b(), without.b());
    assert_eq!(with.u(), without.u());
    assert_eq!(with.initial_conditions().len(), 2);
    assert!(without.initial_conditions().is_empty());
}

#[test]
fn capacitor_ic_assigns_its_own_voltage_and_leaves_everything_else_at_rest() {
    // Assignment, not a solve: V(b) is the declared 5 V and nothing else moves to accommodate
    // it. A constrained operating-point solve would answer V(a) = 10, I(V1) = -5 mA here,
    // redistributing the circuit around a value the netlist only ever said about the capacitor.
    let (system, x) = ic_state("V1 a 0 10\nR1 a b 1000\nC1 b 0 1e-6 ic=5");
    assert_eq!(system.initial_conditions().len(), 1);
    assert!((x[index(&system, "V(b)")] - 5.0).abs() < 1e-12);
    assert_eq!(x[index(&system, "V(a)")], 0.0);
    assert_eq!(x[index(&system, "I(V1)")], 0.0);
}

#[test]
fn capacitor_ic_is_first_node_minus_second_node() {
    // Same capacitor, written the other way round: ic is V(first) - V(second), so V(b) = -5.
    let (system, x) = ic_state("V1 a 0 10\nR1 a b 1000\nC1 0 b 1e-6 ic=5");
    assert!((x[index(&system, "V(b)")] + 5.0).abs() < 1e-12);
}

#[test]
fn capacitor_ic_between_two_floating_nodes_assigns_only_the_difference() {
    // Neither terminal is ground, so the netlist declares a difference and nothing else. The
    // island is referenced at its lowest-indexed node (V(b), introduced by R1 before C1
    // introduces V(c)), exactly as `initial_state` documents, and the declared 5 V is exact.
    let (system, x) = ic_state("V1 a 0 10\nR1 a b 1000\nC1 b c 1e-6 ic=5\nR2 c 0 1000");
    let vb = x[index(&system, "V(b)")];
    let vc = x[index(&system, "V(c)")];
    assert!((vb - vc - 5.0).abs() < 1e-12);
    assert_eq!(vb, 0.0);
}

#[test]
fn series_ic_capacitors_chain_to_the_right_potentials_in_either_card_order() {
    // 3 V across C1 (a -> b) and 2 V across C2 (b -> ground) means V(b) = 2 and V(a) = 5. A
    // per-card assignment done in netlist order would leave V(a) stale at 3; propagating over
    // the graph the conditions form does not, in either order.
    for source in [
        "C1 a b 3e-6 ic=3\nC2 b 0 2e-6 ic=2",
        "C2 b 0 2e-6 ic=2\nC1 a b 3e-6 ic=3",
    ] {
        let (system, x) = ic_state(source);
        assert!(
            (x[index(&system, "V(b)")] - 2.0).abs() < 1e-12,
            "{source:?} gave V(b) = {}",
            x[index(&system, "V(b)")]
        );
        assert!(
            (x[index(&system, "V(a)")] - 5.0).abs() < 1e-12,
            "{source:?} gave V(a) = {}",
            x[index(&system, "V(a)")]
        );
    }
}

#[test]
fn inductor_ic_assigns_its_branch_current_and_nothing_else() {
    // `L1 a b ... ic=12` is 12 A from a to b through the inductor, which is exactly the sign of
    // the system's own I(L1) unknown. The 12 A do not appear anywhere else in the vector: a
    // solve would have made V1 supply them (I(V1) = -12) and R1 carry them (V(b) = 120).
    let (system, x) = ic_state("V1 a 0 10\nL1 a b 5e-6 ic=12\nR1 b 0 10");
    assert!((x[index(&system, "I(L1)")] - 12.0).abs() < 1e-12);
    assert_eq!(x[index(&system, "I(V1)")], 0.0);
    assert_eq!(x[index(&system, "V(b)")], 0.0);
    assert_eq!(x[index(&system, "V(a)")], 0.0);
}

#[test]
fn reversing_an_inductor_keeps_ic_on_its_own_branch_unknown() {
    // I(L1) is +12 either way, because `ic` and `I(<name>)` share one orientation -- the card's
    // own first-node-to-second-node direction. Writing `L1 b a` therefore declares the opposite
    // *physical* current while the number in the state vector is unchanged, which is precisely
    // why the convention is written down rather than inferred.
    let (system, x) = ic_state("V1 a 0 10\nL1 b a 5e-6 ic=12\nR1 b 0 10");
    assert!((x[index(&system, "I(L1)")] - 12.0).abs() < 1e-12);
}

#[test]
fn an_ic_free_capacitor_is_not_precharged_by_the_rest_of_the_circuit() {
    // The clearest observable difference between assignment and solve. C1 declares no ic, so it
    // starts at rest: V(b) = 0. The constrained operating point would have opened it and let
    // the R1/R2 divider charge it to 5 V before the run even began, for a capacitor nothing had
    // charged.
    let (system, x) = ic_state(
        "V1 a 0 10\nR1 a b 1000\nR2 b 0 1000\nC1 b 0 1e-6\nL1 a c 1e-3 ic=0.02\nR3 c 0 100",
    );
    assert_eq!(x[index(&system, "V(b)")], 0.0);
    assert!((x[index(&system, "I(L1)")] - 0.02).abs() < 1e-12);
}

#[test]
fn an_ic_can_be_a_symbol_resolved_at_evaluation_time() {
    let system = MnaBuilder::new(Dialect::Ngspice)
        .build_fragment("V1 a 0 10\nR1 a b 1000\nC1 b 0 1e-6 ic=Vc0")
        .unwrap();
    let x = system
        .initial_state(
            &BTreeMap::from([("Vc0".to_string(), 3.0)]),
            general_mna::DEFAULT_INITIAL_STATE_TOLERANCE,
        )
        .unwrap()
        .unwrap();
    assert!((x[index(&system, "V(b)")] - 3.0).abs() < 1e-12);
}

#[test]
fn an_ic_across_an_ideal_voltage_source_is_reported_not_silently_overridden() {
    // V1's own branch equation already fixes V(a) at 10, and the assignment sets it to 5. Every
    // unknown in that equation is assigned, so nothing is left free to absorb the 5 V
    // difference -- that is a contradiction, not a transient the first step will resolve.
    let error = ic_error("V1 a 0 10\nR1 a 0 1000\nC1 a 0 1e-6 ic=5");
    match &error {
        general_mna::InitialStateError::InconsistentWithCircuit {
            constraint,
            residual,
        } => {
            assert_eq!(constraint, "I(V1)");
            assert!((residual + 5.0).abs() < 1e-12, "{error}");
        }
        other => panic!("expected InconsistentWithCircuit, got {other:?}"),
    }
}

#[test]
fn an_ic_free_inductor_in_a_cut_set_is_still_determined_and_is_reported() {
    // Three inductors at a node: KCL forces i_L1 = i_L2 + i_Lm, so the three initial currents
    // are one constraint over-specified. LM carries no `ic`, but `initial_state` still pins it
    // at zero and the integrator takes that zero as its initial current -- nothing re-solves it.
    // So the row is fully determined and -1 != -0.6 + 0 is a contradiction, not a transient.
    //
    // Before this was fixed the row was skipped because LM's column read as "unassigned", and
    // the deck was accepted with L1 and L2 both started at their average instead of at the two
    // values asked for.
    let error = ic_error(
        "V1 a 0 10\nR1 a b 1\nL1 b x 5e-6 ic=-1\nL2 x c 5e-6 ic=-0.6\nR2 c 0 1\nLM x 0 5e-4",
    );
    match &error {
        general_mna::InitialStateError::InconsistentWithCircuit {
            constraint,
            residual,
        } => {
            assert_eq!(constraint, "V(x)");
            assert!((residual.abs() - 0.4).abs() < 1e-12, "{error}");
        }
        other => panic!("expected InconsistentWithCircuit, got {other:?}"),
    }
}

#[test]
fn an_ic_free_inductor_outside_any_cut_set_stays_free() {
    // The complement of the test above, so it cannot pass vacuously: a lone `ic`-free inductor
    // in series with the source shares no algebraic constraint with anything assigned, and must
    // still be accepted rather than swept up by the stricter rule.
    let system = MnaBuilder::new(Dialect::Ngspice)
        .build_fragment("V1 a 0 10\nL1 a b 1e-3 ic=2\nR1 b 0 1\nL2 a c 1e-3\nR2 c 0 1")
        .unwrap();
    let x = system
        .initial_state(
            &BTreeMap::new(),
            general_mna::DEFAULT_INITIAL_STATE_TOLERANCE,
        )
        .unwrap()
        .unwrap();
    assert!((x[index(&system, "I(L1)")] - 2.0).abs() < 1e-12);
}

#[test]
fn series_inductors_declaring_different_currents_are_reported() {
    // KCL at the shared node already says the two currents are equal; 1 A and 2 A are not.
    let error = ic_error("V1 a 0 10\nL1 a b 1e-3 ic=1\nL2 b 0 1e-3 ic=2");
    match &error {
        general_mna::InitialStateError::InconsistentWithCircuit {
            constraint,
            residual,
        } => {
            assert_eq!(constraint, "V(b)");
            assert!((residual.abs() - 1.0).abs() < 1e-12, "{error}");
        }
        other => panic!("expected InconsistentWithCircuit, got {other:?}"),
    }
}

#[test]
fn a_loop_of_ic_capacitors_that_does_not_sum_to_zero_is_reported() {
    // 1 V + 1 V around the loop cannot also be 5 V across it. This contradiction is between the
    // conditions themselves, with no circuit equation involved, so it is reported separately.
    let error = ic_error("C1 a b 1e-6 ic=1\nC2 b c 1e-6 ic=1\nC3 a c 1e-6 ic=5");
    assert!(
        matches!(
            error,
            general_mna::InitialStateError::ConflictingConditions { .. }
        ),
        "{error}"
    );
    assert!(error.to_string().starts_with("contradictory ic= values"));
}

#[test]
fn an_ic_free_deck_never_reaches_the_consistency_check() {
    // A capacitor directly across a voltage source is a perfectly ordinary netlist as long as
    // it declares no ic -- the check exists to police assignments, not topologies.
    let system = MnaBuilder::new(Dialect::Ngspice)
        .build_fragment("V1 a 0 10\nR1 a 0 1000\nC1 a 0 1e-6")
        .unwrap();
    assert_eq!(
        system
            .initial_state(
                &BTreeMap::new(),
                general_mna::DEFAULT_INITIAL_STATE_TOLERANCE
            )
            .unwrap(),
        None
    );
}

// ---------------------------------------------------------------------------------------------
// .IC directive (general-mna#12)
// ---------------------------------------------------------------------------------------------

/// One backward-Euler step of `A x + K dx/dt = B u` from `x0`: solves
/// `(A + K/dt) x1 = u + (K/dt) x0` by Gaussian elimination, small enough to keep the test
/// self-contained.
fn backward_euler_step(system: &general_mna::MnaSystem, x0: &[f64], dt: f64) -> Vec<f64> {
    let numeric = numeric(system, &[]);
    let n = x0.len();
    let mut m: Vec<Vec<f64>> = (0..n)
        .map(|row| {
            let mut augmented: Vec<f64> = (0..n)
                .map(|col| numeric.a[(row, col)] + numeric.k[(row, col)] / dt)
                .collect();
            let rhs = numeric.u[row]
                + x0.iter()
                    .enumerate()
                    .map(|(col, x)| numeric.k[(row, col)] / dt * x)
                    .sum::<f64>();
            augmented.push(rhs);
            augmented
        })
        .collect();
    for pivot in 0..n {
        let best = (pivot..n)
            .max_by(|a, b| m[*a][pivot].abs().total_cmp(&m[*b][pivot].abs()))
            .unwrap();
        m.swap(pivot, best);
        for row in 0..n {
            if row == pivot {
                continue;
            }
            let factor = m[row][pivot] / m[pivot][pivot];
            let pivot_row = m[pivot].clone();
            for (cell, p) in m[row][pivot..=n].iter_mut().zip(&pivot_row[pivot..=n]) {
                *cell -= factor * p;
            }
        }
    }
    (0..n).map(|row| m[row][n] / m[row][row]).collect()
}

#[test]
fn a_dot_ic_node_voltage_is_the_same_assignment_as_ic_on_the_capacitor() {
    // The reproducer: `.IC V(b)=5` used to be accepted and discarded, so the run started from
    // rest. It now produces exactly the starting vector `C1 b 0 1e-6 ic=5` produces, and one
    // backward-Euler step with dt = 10 us lands where the ic= deck lands (0.51/0.101), not
    // where a start from rest lands (0.01/0.101).
    let (via_field, x_field) = ic_state("V1 a 0 10\nR1 a b 1000\nC1 b 0 1e-6 ic=5");
    let (via_directive, x_directive) = ic_state("V1 a 0 10\nR1 a b 1000\nC1 b 0 1e-6\n.IC V(b)=5");
    assert_eq!(via_directive.unknowns(), via_field.unknowns());
    assert_eq!(x_directive, x_field);
    assert!((x_directive[index(&via_directive, "V(b)")] - 5.0).abs() < 1e-12);

    let x1 = backward_euler_step(&via_directive, &x_directive, 1e-5);
    let vb = x1[index(&via_directive, "V(b)")];
    assert!(
        (vb - 0.51 / 0.101).abs() < 1e-9,
        "V(b) after one step = {vb}"
    );
    let from_rest = backward_euler_step(&via_directive, &vec![0.0; x_directive.len()], 1e-5);
    assert!((from_rest[index(&via_directive, "V(b)")] - 0.01 / 0.101).abs() < 1e-9);

    // Case and spelling: `.ic v(b)=5`, and a directive before the elements it names.
    let (_, x_lower) = ic_state(".ic v(b)=5\nV1 a 0 10\nR1 a b 1000\nC1 b 0 1e-6");
    assert_eq!(x_lower, x_field);
}

#[test]
fn a_dot_ic_that_contradicts_an_ic_field_is_reported_not_resolved() {
    // `.IC V(b)=5` and `C1 b 0 ... ic=4` both claim V(b) - V(0); neither silently wins.
    let error = ic_error("V1 a 0 10\nR1 a b 1000\nC1 b 0 1e-6 ic=4\n.IC V(b)=5");
    assert!(
        matches!(
            error,
            general_mna::InitialStateError::ConflictingConditions { .. }
        ),
        "{error}"
    );
    assert!(error.to_string().contains(".IC V(b)"), "{error}");
    // Two .IC lines disagreeing with each other are the same contradiction.
    let error = ic_error("V1 a 0 10\nR1 a b 1000\nC1 b 0 1e-6\n.IC V(b)=5\n.IC V(b)=4");
    assert!(
        matches!(
            error,
            general_mna::InitialStateError::ConflictingConditions { .. }
        ),
        "{error}"
    );
    // A .IC that the circuit's own algebra forbids (the node is pinned by an ideal source) is
    // the same InconsistentWithCircuit an ic= across a voltage source is.
    let error = ic_error("V1 a 0 10\nR1 a b 1000\nC1 b 0 1e-6\n.IC V(a)=5");
    assert!(
        matches!(
            error,
            general_mna::InitialStateError::InconsistentWithCircuit { .. }
        ),
        "{error}"
    );
}

#[test]
fn a_dot_ic_inductor_current_and_differential_voltage_map_like_their_ic_fields() {
    let (_, x_field) = ic_state("V1 a 0 10\nL1 a b 5e-6 ic=12\nR1 b 0 10");
    let (_, x_directive) = ic_state("V1 a 0 10\nL1 a b 5e-6\nR1 b 0 10\n.IC I(L1)=12");
    assert_eq!(x_directive, x_field);
    // V(n1,n2) is the difference V(n1) - V(n2), exactly a capacitor's ic= between those nodes.
    let (_, x_field) = ic_state("V1 a 0 10\nR1 a b 1000\nC1 b c 1e-6 ic=5\nR2 c 0 1000");
    let (_, x_directive) =
        ic_state("V1 a 0 10\nR1 a b 1000\nC1 b c 1e-6\nR2 c 0 1000\n.IC V(b,c)=5");
    assert_eq!(x_directive, x_field);
    // Several assignments on one line, mixed kinds.
    let (system, x) =
        ic_state("V1 a 0 10\nR1 a b 1000\nC1 b 0 1e-6\nL1 b c 1e-3\nR2 c 0 10\n.IC V(b)=5 I(L1)=2");
    assert!((x[index(&system, "V(b)")] - 5.0).abs() < 1e-12);
    assert!((x[index(&system, "I(L1)")] - 2.0).abs() < 1e-12);
}

#[test]
fn a_dot_ic_that_names_nothing_the_circuit_has_is_a_build_error() {
    let deck = "V1 a 0 10\nR1 a b 1000\nC1 b 0 1e-6\n";
    for (directive, expected) in [
        (
            ".IC V(zz)=5",
            "line 4: .IC 'V(zz)' names node 'zz', which no element connects to",
        ),
        (
            ".IC V(0)=5",
            "line 4: .IC 'V(0)' assigns a voltage to ground, which is the reference and is \
             always 0",
        ),
        (
            ".IC I(V1)=5",
            "line 4: .IC 'I(V1)' names 'V1', which is not an inductor -- I(...) declares an \
             inductor's initial current; a node voltage is V(<node>)",
        ),
        (
            ".IC I(L9)=5",
            "line 4: .IC 'I(L9)' names element 'L9', which this netlist does not declare",
        ),
        (
            ".IC b=5",
            "line 4: .IC 'b' is not of the form V(<node>), V(<node>,<node>) or I(<inductor>)",
        ),
        (
            ".IC P(b)=5",
            "line 4: .IC 'P(b)' 'P(...)' is not a state -- only V(<node>), V(<node>,<node>) and \
             I(<inductor>) can be assigned",
        ),
    ] {
        let error = build_error(&format!("{deck}{directive}"));
        assert!(
            matches!(
                error,
                BuildError::InvalidInitialConditionDirective { line: 4, .. }
            ),
            "{directive}: {error:?}"
        );
        assert_eq!(error.to_string(), expected, "{directive}");
    }
    // A bare symbol is a value this crate keeps symbolic (the same as `ic={vinit}` on a card),
    // resolved through `values` at initial_state time; an unparseable token is not.
    let system = MnaBuilder::new(Dialect::Ngspice)
        .build_fragment(&format!("{deck}.IC V(b)=vinit"))
        .unwrap();
    let x = system
        .initial_state(
            &BTreeMap::from([("vinit".to_string(), 2.5)]),
            general_mna::DEFAULT_INITIAL_STATE_TOLERANCE,
        )
        .unwrap()
        .unwrap();
    assert!((x[index(&system, "V(b)")] - 2.5).abs() < 1e-12);
    let error = build_error(&format!("{deck}.IC V(b)="));
    assert!(
        error
            .to_string()
            .starts_with("line 4: .IC 'V(b)' value '' is not a value"),
        "{error}"
    );
}

#[test]
fn a_nodeset_is_reported_as_having_no_effect() {
    // A .NODESET is a hint to an operating-point solve this crate does not do. It changes no
    // equation and no starting state, and says so in the warnings instead of vanishing.
    let system = MnaBuilder::new(Dialect::Ngspice)
        .build_fragment("V1 a 0 10\nR1 a b 1000\nC1 b 0 1e-6\n.NODESET V(b)=5")
        .unwrap();
    assert!(system.initial_conditions().is_empty());
    assert_eq!(system.warnings().len(), 1);
    assert!(
        system.warnings()[0].starts_with("line 4: .NODESET is a hint"),
        "{}",
        system.warnings()[0]
    );
}

// ---------------------------------------------------------------------------------------------
// Registered annotations: fields the caller owns, carried through and never stamped. See #25.
// ---------------------------------------------------------------------------------------------

/// Builds with a set of annotation fields registered, the way a consumer that owns a rating
/// vocabulary does.
fn build_with_annotations(source: &str, fields: &[&str]) -> general_mna::MnaSystem {
    let mut options = BuildOptions::default();
    for field in fields {
        options.annotate(field);
    }
    MnaBuilder::with_options(Dialect::Ngspice, options)
        .build_fragment(source)
        .unwrap()
}

#[test]
fn an_unregistered_field_is_still_rejected_exactly_as_before() {
    // The whole point of the registration: nothing is accepted by default, so the check that
    // stops a typo simulating a circuit nobody wrote keeps working.
    let error = build_error("V1 a 0 10\nL1 a 0 36u i_max=60\n");
    assert_eq!(
        error.to_string(),
        "line 2: device 'L1' unknown field 'i_max' (device L accepts only: ic)"
    );
}

#[test]
fn a_registered_field_is_accepted_and_handed_back_verbatim() {
    let system = build_with_annotations(
        "V1 a 0 10\nLs a 0 36u i_max=60 i_sat=70 on_violation=console\n",
        &["i_max", "i_sat", "on_violation"],
    );

    let got: Vec<(&str, &str, &str)> = system
        .annotations()
        .iter()
        .map(|a| (a.element.as_str(), a.key.as_str(), a.value.as_str()))
        .collect();
    assert_eq!(
        got,
        vec![
            ("Ls", "i_max", "60"),
            ("Ls", "i_sat", "70"),
            ("Ls", "on_violation", "console"),
        ]
    );
}

#[test]
fn an_annotation_carries_the_letter_and_the_line_it_was_written_on() {
    let system = build_with_annotations("V1 a 0 10\nR1 a b 1\nL1 b 0 36u i_max=60\n", &["i_max"]);
    let annotation = &system.annotations()[0];
    assert_eq!(annotation.element, "L1");
    assert_eq!(annotation.device_letter, 'L');
    assert_eq!(annotation.line, 3);
}

#[test]
fn an_annotation_does_not_change_a_single_equation() {
    // The claim that matters: a rating is a statement about the component, not about the
    // circuit. The two systems must be identical everywhere but `annotations`.
    let plain = MnaBuilder::new(Dialect::Ngspice)
        .build_fragment("V1 a 0 10\nR1 a b 2\nL1 b 0 36u\nC1 b 0 1u\n")
        .unwrap();
    let annotated = build_with_annotations(
        "V1 a 0 10\nR1 a b 2\nL1 b 0 36u i_max=60\nC1 b 0 1u v_max=400\n",
        &["i_max", "v_max"],
    );

    assert_eq!(annotated.a(), plain.a());
    assert_eq!(annotated.k(), plain.k());
    assert_eq!(annotated.b(), plain.b());
    assert_eq!(annotated.u(), plain.u());
    assert_eq!(annotated.unknowns(), plain.unknowns());
    assert_eq!(annotated.inputs(), plain.inputs());
    assert_eq!(annotated.input_values(), plain.input_values());
    assert_eq!(annotated.initial_conditions(), plain.initial_conditions());
    assert_eq!(annotated.parameter_defaults(), plain.parameter_defaults());
    assert_eq!(annotated.warnings(), plain.warnings());

    assert!(plain.annotations().is_empty());
    assert_eq!(annotated.annotations().len(), 2);
}

#[test]
fn registering_a_stamped_field_cannot_shadow_it() {
    // `ic` is checked against `accepted_fields` first, so a caller that registers the name by
    // accident still gets an initial condition rather than an annotation. The alternative —
    // registration winning — would silently start a run from rest.
    let system = build_with_annotations("V1 a 0 10\nC1 a 0 1u ic=5\n", &["ic"]);
    assert_eq!(system.initial_conditions().len(), 1);
    assert!(
        system.annotations().is_empty(),
        "ic was taken as an annotation: {:?}",
        system.annotations()
    );
}

#[test]
fn an_annotation_is_accepted_on_any_device_letter() {
    // The thing annotated is the component, so the letter is not this crate's business. `R`
    // accepts no fields at all today, which makes it the strongest case.
    let system = build_with_annotations("V1 a 0 10 part=LM317\nR1 a 0 50 part=RC0603\n", &["part"]);
    let letters: Vec<char> = system
        .annotations()
        .iter()
        .map(|a| a.device_letter)
        .collect();
    assert_eq!(letters, vec!['V', 'R']);
}

#[test]
fn an_annotation_field_name_is_case_insensitive_like_every_other_field() {
    let system = build_with_annotations("V1 a 0 10\nL1 a 0 36u I_MAX=60\n", &["i_max"]);
    assert_eq!(system.annotations()[0].key, "i_max");
    assert_eq!(system.annotations()[0].value, "60");
}

#[test]
fn an_annotation_value_keeps_its_suffix_and_is_not_parsed() {
    // Values stay strings on purpose: a rating may be a number, a suffixed number, or an
    // enum, and this crate has no way to know which. Parsing belongs to the registrant.
    let system = build_with_annotations(
        "V1 a 0 10\nL1 a 0 36u i_max=60m on_violation=stop\n",
        &["i_max", "on_violation"],
    );
    let values: Vec<&str> = system
        .annotations()
        .iter()
        .map(|a| a.value.as_str())
        .collect();
    assert_eq!(values, vec!["60m", "stop"]);
}

#[test]
fn registering_nothing_leaves_a_netlist_without_annotations() {
    let system = MnaBuilder::new(Dialect::Ngspice)
        .build_fragment("V1 a 0 10\nR1 a 0 1\n")
        .unwrap();
    assert!(system.annotations().is_empty());
}

// --- Element names are unique, whatever the device letter -------------------------------------
//
// The bug these tests exist for: a duplicate name was caught only for the letters whose name
// becomes an MNA unknown or an input column (`V`, `I`, `L`, `E`, `H`, `D`), because the
// rejection was a side effect of inserting into `branches`/`inputs`. Two resistors of one name
// were stamped on top of each other in silence. The *voltages* that came out were right --
// stamping is positional and never looks a name up -- so nothing failed; what broke was every
// later reference by name, which resolved to one of the two arbitrarily.

#[test]
fn two_resistors_of_one_name_are_rejected() {
    let error = build_error("V1 a 0 10\nRload a b 10\nRload b 0 20\n");
    assert_eq!(
        error.to_string(),
        "duplicate case-insensitive element name 'Rload'"
    );
}

#[test]
fn two_capacitors_of_one_name_are_rejected() {
    let error = build_error("V1 a 0 10\nC1 a 0 1u\nC1 a 0 2u\n");
    assert_eq!(
        error.to_string(),
        "duplicate case-insensitive element name 'C1'"
    );
}

#[test]
fn a_name_is_taken_whatever_its_case() {
    let error = build_error("V1 a 0 10\nRload a b 10\nRLOAD b 0 20\n");
    assert_eq!(
        error.to_string(),
        "duplicate case-insensitive element name 'RLOAD'"
    );
}

#[test]
fn one_name_is_taken_across_two_different_device_letters() {
    // Names live in one namespace: `R1` and `C1` are fine together, but `R1` and `RC`-style
    // reuse of the *same* spelling is not, whichever letters wrote it. A netlist referring to
    // 'X1' by name has to have exactly one meaning.
    let error = build_error("V1 a 0 10\nR1 a b 10\nC1 b 0 1u\nR1 b 0 1k\n");
    assert_eq!(
        error.to_string(),
        "duplicate case-insensitive element name 'R1'"
    );
}

#[test]
fn the_letters_that_were_already_checked_still_report_the_same_message() {
    // `L` carries a branch current, so this case was rejected before the check was made
    // universal -- by `UnknownIndex::add_branch`. Same error, so no caller has to change.
    let error = build_error("V1 a 0 10\nL1 a b 36u\nL1 b 0 36u\n");
    assert_eq!(
        error.to_string(),
        "duplicate case-insensitive element name 'L1'"
    );
}

#[test]
fn distinct_names_sharing_a_letter_still_build() {
    let system = MnaBuilder::new(Dialect::Ngspice)
        .build_fragment("V1 a 0 10\nR1 a b 10\nR2 b 0 20\n")
        .unwrap();
    // The divider is still a divider: two resistors, one voltage source, two live nodes.
    assert!(system.unknowns().iter().any(|u| u == "V(a)"));
    assert!(system.unknowns().iter().any(|u| u == "V(b)"));
}

#[test]
fn two_instances_of_one_subckt_still_build_because_flattening_prefixes_the_names() {
    // The uniqueness check runs on the *flattened* statement list, where a body element is
    // named `X1.R1`/`X2.R1`. Were it run before flattening -- or were flattening to stop
    // prefixing -- this deck would now be rejected, so this test pins the order down.
    let source = concat!(
        ".subckt divider in out\n",
        "R1 in out 1k\n",
        "R2 out 0 1k\n",
        ".ends divider\n",
        "V1 a 0 10\n",
        "X1 a m divider\n",
        "X2 m 0 divider\n",
    );
    let system = general_mna::build_system(source, Dialect::Ngspice)
        .unwrap()
        .mna;
    assert!(system.unknowns().iter().any(|u| u == "V(m)"));
}
