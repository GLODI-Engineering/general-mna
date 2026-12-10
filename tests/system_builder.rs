//! `general_mna::build_system` — the unified builder that turns one source text into both the
//! electrical `MnaSystem` and the signal-domain block graph in a single pass, via
//! `general-spice-core`'s new first-class `kind=...` grammar (no `*`-disguise needed). This is
//! Phase 2 of the format-unification plan: `general-simulator` no longer parses the block DSL
//! itself, it only evaluates what this builder hands it.

use general_mna::block_graph::{
    BlockKind, ConstValue, GateBinding, PidClamp, SampleTimeSpec, Signal,
};
use general_mna::{build_system, System};
use general_spice_core::dialect::Dialect;

#[test]
fn a_plain_electrical_only_deck_still_builds_an_mna_system() {
    let source = "V1 1 0 5\nR1 1 0 1000\n";
    let System {
        mna,
        ideal_diodes,
        ideal_switches,
        gates,
        blocks,
        shared_r_on,
    } = build_system(source, Dialect::Ngspice).unwrap();
    assert!(ideal_diodes.is_empty());
    assert!(ideal_switches.is_empty());
    assert!(gates.is_empty());
    assert!(blocks.is_empty());
    assert_eq!(shared_r_on, 0.0);
    // A real MnaSystem was actually built -- not just an empty placeholder.
    assert!(!mna.unknowns().is_empty());
}

#[test]
fn a_block_line_parses_without_any_star_disguise() {
    // The whole point of Phase 1/2: no more `* NAME kind=...` needed.
    let source = "V1 1 0 5\nR1 1 0 1000\nDUTY kind=const value=0.5\n";
    let System { blocks, .. } = build_system(source, Dialect::Ngspice).unwrap();
    assert_eq!(blocks.len(), 1);
    assert_eq!(blocks[0].name, "DUTY");
    assert_eq!(blocks[0].kind, BlockKind::Const(ConstValue::Scalar(0.5)));
}

#[test]
fn a_python_list_field_builds_the_real_matrix() {
    let source =
        "V1 1 0 5\nR1 1 0 1000\nFILTER kind=statespace a=[[-1000]] b=[1000] c=[1] d=0 in=DUTY\n\
         DUTY kind=const value=1\n";
    let System { blocks, .. } = build_system(source, Dialect::Ngspice).unwrap();
    let filter = blocks.iter().find(|b| b.name == "FILTER").unwrap();
    match &filter.kind {
        BlockKind::StateSpace(ss) => {
            assert_eq!(ss.a, vec![vec![-1000.0]]);
            assert_eq!(ss.b, vec![vec![1000.0]]);
            assert_eq!(ss.c, vec![vec![1.0]]);
        }
        other => panic!("expected StateSpace, got {other:?}"),
    }
    assert_eq!(filter.inputs, vec![Signal::Block("DUTY".to_string())]);
}

#[test]
fn an_ideal_switch_line_correlates_by_name_with_its_block_gate() {
    // The kind=ideal_switch line's own device NAME is what ties it to the real SPICE D-element
    // line sharing that name -- a real structural correlation-by-name, not a coincidence.
    let source = "V1 vin 0 400\nD1 vin vx idealswitchmodel\nR1 vx 0 1000\n\
                  OFFVAL kind=const value=0\n\
                  OFFGATE kind=sig2phys domain=voltage in=OFFVAL\n\
                  D1 kind=ideal_switch r_on=0.01 body_g_breakdown=0 body_v_breakdown=-1e6 \
                  body_g_off=1e-6 body_v_f=1e6 body_g_on=0 gate=block ctrl=OFFGATE\n";
    let System {
        ideal_switches,
        gates,
        shared_r_on,
        blocks,
        ..
    } = build_system(source, Dialect::Ngspice).unwrap();
    assert!(ideal_switches.contains_key("D1"));
    assert_eq!(shared_r_on, 0.01);
    assert_eq!(
        gates.get("D1"),
        Some(&GateBinding::Block {
            ctrl: "OFFGATE".to_string(),
            // Not written in the deck, so the default stands: the 0.5 this was hard-coded to
            // before the field existed.
            v_gs_th: 0.5,
        })
    );
    assert_eq!(blocks.len(), 2); // OFFVAL, OFFGATE (D1 itself became an ideal switch+gate, not a block)
}

#[test]
fn mismatched_ideal_switch_r_on_is_a_clear_error() {
    let source = "D1 a b m1\nD2 c d m2\n\
                  D1 kind=ideal_switch r_on=0.01 body_g_breakdown=0 body_v_breakdown=-100 body_g_off=0 \
                  body_v_f=1 body_g_on=1 gate=block ctrl=G\n\
                  D2 kind=ideal_switch r_on=0.05 body_g_breakdown=0 body_v_breakdown=-100 body_g_off=0 \
                  body_v_f=1 body_g_on=1 gate=block ctrl=G\n";
    let err = build_system(source, Dialect::Ngspice).unwrap_err();
    assert!(err.contains("same r_on"), "unexpected error: {err}");
}

#[test]
fn a_phys2sig_branch_naming_a_v_source_builds_fine() {
    // V is a branch device (has an MNA branch-current unknown) -- the ordinary, supported case.
    let source = "V1 a 0 5\nR1 a 0 1000\nIMEAS kind=phys2sig branch=V1\n";
    let System { blocks, .. } = build_system(source, Dialect::Ngspice).unwrap();
    assert_eq!(blocks.len(), 1);
}

#[test]
fn a_phys2sig_branch_naming_a_non_branch_device_is_a_clear_build_time_error() {
    // R1 is a resistor -- not V/L/E/H -- so it has no branch-current unknown at all. Must be a
    // hard build-time error (not a silent 0.0 read-back), and must suggest the ammeter fix.
    let source = "V1 a 0 5\nR1 a 0 1000\nIMEAS kind=phys2sig branch=R1\n";
    let err = build_system(source, Dialect::Ngspice).unwrap_err();
    assert!(
        err.contains("has no current unknown available"),
        "unexpected error: {err}"
    );
    assert!(
        err.contains("insert a 0V voltage source in series"),
        "unexpected error: {err}"
    );
}

#[test]
fn a_phys2sig_branch_naming_a_nonexistent_element_is_a_distinct_clear_error() {
    let source = "V1 a 0 5\nR1 a 0 1000\nIMEAS kind=phys2sig branch=NOPE\n";
    let err = build_system(source, Dialect::Ngspice).unwrap_err();
    assert!(
        err.contains("names no such element"),
        "unexpected error: {err}"
    );
}

#[test]
fn old_star_disguised_lines_are_ignored_as_ordinary_comments() {
    // Backward compatibility: an un-migrated deck using the old convention still parses as a
    // pure electrical circuit -- the disguised block lines are just comments, invisible to this
    // builder exactly like they're invisible to any other SPICE tool.
    let source = "V1 1 0 5\nR1 1 0 1000\n* DUTY kind=const value=0.5\n";
    let System { blocks, .. } = build_system(source, Dialect::Ngspice).unwrap();
    assert!(blocks.is_empty());
}

#[test]
fn a_block_declared_inside_a_subckt_body_still_parses_as_a_block_instance() {
    // Confirms a block statement nested inside a .subckt body is recognized and, per Phase 3's
    // hierarchy::flatten, only reaches the built System once the subckt is actually instantiated
    // (an X-call) -- an uninstantiated subckt definition contributes nothing on its own, exactly
    // like an uninstantiated real SPICE subcircuit contributes no electrical elements either.
    let source = ".subckt reg vin vout\nMOD kind=const value=0.5\n.ends reg\nX1 a b reg\n";
    let System { blocks, .. } = build_system(source, Dialect::Ngspice).unwrap();
    assert_eq!(blocks.len(), 1);
    assert_eq!(blocks[0].name, "X1.MOD");
}

#[test]
fn logic_gates_parse_with_the_right_arity_and_op() {
    use continuous_blocks::LogicOp;

    let source = "AND1 kind=and inputs=A,B,C\n\
                  NOT1 kind=not in=A\n\
                  A kind=const value=1\n\
                  B kind=const value=0\n\
                  C kind=const value=1\n";
    let System { blocks, .. } = build_system(source, Dialect::Ngspice).unwrap();
    let and1 = blocks.iter().find(|b| b.name == "AND1").unwrap();
    assert_eq!(and1.kind, BlockKind::LogicGate(LogicOp::And));
    assert_eq!(and1.inputs.len(), 3);

    let not1 = blocks.iter().find(|b| b.name == "NOT1").unwrap();
    assert_eq!(not1.kind, BlockKind::LogicGate(LogicOp::Not));
    assert_eq!(not1.inputs.len(), 1);
}

#[test]
fn a_single_input_and_gate_is_a_clear_error_not_a_silent_pass_through() {
    let source = "AND1 kind=and inputs=A\nA kind=const value=1\n";
    let err = build_system(source, Dialect::Ngspice).unwrap_err();
    assert!(err.contains("at least 2"), "error: {err}");
}

#[test]
fn srlatch_parses_set_reset_inputs_and_defaults_to_set_priority() {
    use continuous_blocks::LatchPriority;

    let source = "FAULT kind=srlatch set=TRIP reset=CLR\n\
                  TRIP kind=const value=0\n\
                  CLR kind=const value=0\n";
    let System { blocks, .. } = build_system(source, Dialect::Ngspice).unwrap();
    let fault = blocks.iter().find(|b| b.name == "FAULT").unwrap();
    assert_eq!(
        fault.kind,
        BlockKind::SrLatch {
            priority: LatchPriority::Set
        }
    );
    assert_eq!(fault.inputs.len(), 2);
}

#[test]
fn dff_parses_clk_and_d_in_that_order() {
    use continuous_blocks::FlipFlopKind;

    let source = "Q kind=dff clk=CLK d=D\n\
                  CLK kind=const value=0\n\
                  D kind=const value=1\n";
    let System { blocks, .. } = build_system(source, Dialect::Ngspice).unwrap();
    let q = blocks.iter().find(|b| b.name == "Q").unwrap();
    assert_eq!(
        q.kind,
        BlockKind::FlipFlop {
            kind: FlipFlopKind::D,
            reset: false
        }
    );
    assert_eq!(
        q.inputs,
        vec![
            Signal::Block("CLK".to_string()),
            Signal::Block("D".to_string())
        ]
    );
}

#[test]
fn counter_with_no_optional_fields_has_only_a_clk_input() {
    let source = "CNT kind=counter clk=CLK\nCLK kind=const value=0\n";
    let System { blocks, .. } = build_system(source, Dialect::Ngspice).unwrap();
    let cnt = blocks.iter().find(|b| b.name == "CNT").unwrap();
    assert_eq!(
        cnt.kind,
        BlockKind::Counter {
            up_down: false,
            modulus: None,
            reset: false
        }
    );
    assert_eq!(cnt.inputs.len(), 1);
}

#[test]
fn counter_with_modulus_and_reset_declares_both_extra_inputs() {
    let source = "CNT kind=counter clk=CLK modulus=10 reset=R\n\
                  CLK kind=const value=0\n\
                  R kind=const value=0\n";
    let System { blocks, .. } = build_system(source, Dialect::Ngspice).unwrap();
    let cnt = blocks.iter().find(|b| b.name == "CNT").unwrap();
    assert_eq!(
        cnt.kind,
        BlockKind::Counter {
            up_down: false,
            modulus: Some(10),
            reset: true
        }
    );
    assert_eq!(cnt.inputs.len(), 2); // clk, reset (no up_down)
}

#[test]
fn discretestatespace_parses_matrices_and_a_mandatory_periodic_sample_time() {
    let source = "FILTER kind=discretestatespace a=[[0.5]] b=[2] c=[1] d=0 in=DUTY ts=0.1\n\
         DUTY kind=const value=1\n";
    let System { blocks, .. } = build_system(source, Dialect::Ngspice).unwrap();
    let filter = blocks.iter().find(|b| b.name == "FILTER").unwrap();
    match &filter.kind {
        BlockKind::DiscreteStateSpace { ss, sample_time } => {
            assert_eq!(ss.a, vec![vec![0.5]]);
            assert_eq!(ss.b, vec![vec![2.0]]);
            assert_eq!(
                *sample_time,
                SampleTimeSpec::Periodic {
                    period: 0.1,
                    offset: 0.0
                }
            );
        }
        other => panic!("expected DiscreteStateSpace, got {other:?}"),
    }
}

#[test]
fn discretestatespace_without_ts_or_freq_is_a_clear_error_not_silently_continuous() {
    let source = "FILTER kind=discretestatespace a=[[0.5]] b=[2] c=[1] d=0 in=DUTY\n\
                  DUTY kind=const value=1\n";
    let err = build_system(source, Dialect::Ngspice).unwrap_err();
    assert!(err.contains("missing 'ts=' or 'freq='"), "got: {err}");
}

#[test]
fn discretestatespace_rejects_ts_variable() {
    let source = "FILTER kind=discretestatespace a=[[0.5]] b=[2] c=[1] d=0 in=DUTY ts=variable\n\
                  DUTY kind=const value=1\n";
    let err = build_system(source, Dialect::Ngspice).unwrap_err();
    assert!(err.contains("ts=variable is not available"), "got: {err}");
}

#[test]
fn discretetf_parses_num_den_and_sample_time() {
    let source = "FILTER kind=discretetf num=[1] den=[1,-0.5] in=DUTY freq=10\n\
                  DUTY kind=const value=1\n";
    let System { blocks, .. } = build_system(source, Dialect::Ngspice).unwrap();
    let filter = blocks.iter().find(|b| b.name == "FILTER").unwrap();
    match &filter.kind {
        BlockKind::DiscreteTransferFunction { tf, sample_time } => {
            assert_eq!(tf.num, vec![1.0]);
            assert_eq!(tf.den, vec![1.0, -0.5]);
            assert_eq!(
                *sample_time,
                SampleTimeSpec::Periodic {
                    period: 0.1,
                    offset: 0.0
                }
            );
        }
        other => panic!("expected DiscreteTransferFunction, got {other:?}"),
    }
}

#[test]
fn discretepid_defaults_to_forward_euler_and_parses_fixed_clamp() {
    let source = "CTRL kind=discretepid kp=1 ki=2 kd=0 n=1 in=ERR ts=0.01 clamp_lo=-1 clamp_hi=1\n\
         ERR kind=const value=0\n";
    let System { blocks, .. } = build_system(source, Dialect::Ngspice).unwrap();
    let ctrl = blocks.iter().find(|b| b.name == "CTRL").unwrap();
    match &ctrl.kind {
        BlockKind::DiscretePid {
            pid,
            clamp,
            sample_time,
        } => {
            assert_eq!(pid.kp, 1.0);
            assert_eq!(pid.period, 0.01);
            assert_eq!(
                pid.method,
                continuous_blocks::DiscreteIntegrationMethod::ForwardEuler
            );
            assert_eq!(*clamp, PidClamp::Fixed(-1.0, 1.0));
            assert_eq!(
                *sample_time,
                SampleTimeSpec::Periodic {
                    period: 0.01,
                    offset: 0.0
                }
            );
        }
        other => panic!("expected DiscretePid, got {other:?}"),
    }
}

#[test]
fn discretepid_honors_an_explicit_integration_method() {
    let source = "CTRL kind=discretepid kp=0 ki=1 kd=0 n=1 in=ERR ts=0.01 clamp_lo=-1 clamp_hi=1 \
         integration_method=trapezoidal\n\
         ERR kind=const value=0\n";
    let System { blocks, .. } = build_system(source, Dialect::Ngspice).unwrap();
    let ctrl = blocks.iter().find(|b| b.name == "CTRL").unwrap();
    match &ctrl.kind {
        BlockKind::DiscretePid { pid, .. } => {
            assert_eq!(
                pid.method,
                continuous_blocks::DiscreteIntegrationMethod::Trapezoidal
            );
        }
        other => panic!("expected DiscretePid, got {other:?}"),
    }
}

#[test]
fn discretepid_unknown_integration_method_is_a_clear_error() {
    let source = "CTRL kind=discretepid kp=0 ki=1 kd=0 n=1 in=ERR ts=0.01 clamp_lo=-1 clamp_hi=1 \
         integration_method=nonsense\n\
         ERR kind=const value=0\n";
    let err = build_system(source, Dialect::Ngspice).unwrap_err();
    assert!(err.contains("unknown integration_method"), "got: {err}");
}

// ---- ic= / y0= on stateful blocks (#8) ----

fn only_block_ic(source: &str) -> Option<Vec<f64>> {
    let System { blocks, .. } = build_system(source, Dialect::Ngspice).unwrap();
    blocks[0].ic.clone()
}

fn build_error(source: &str) -> String {
    build_system(source, Dialect::Ngspice).unwrap_err()
}

#[test]
fn a_block_without_ic_starts_from_rest() {
    assert_eq!(
        only_block_ic("G kind=tf in=U num=[1] den=[1,1]\nU kind=const value=1\n"),
        None
    );
}

#[test]
fn statespace_ic_is_the_state_vector_and_a_scalar_is_allowed_for_one_state() {
    assert_eq!(
        only_block_ic(
            "G kind=statespace in=U a=[[0,1],[-2,-3]] b=[0,1] c=[1,0] ic=[0.5,-1]\n\
             U kind=const value=1\n"
        ),
        Some(vec![0.5, -1.0])
    );
    assert_eq!(
        only_block_ic(
            "G kind=discretestatespace in=U a=[[0.5]] b=[1] c=[1] ts=0.1 ic=2\n\
             U kind=const value=1\n"
        ),
        Some(vec![2.0])
    );
}

#[test]
fn a_wrong_length_ic_is_rejected_with_the_state_count() {
    let err = build_error(
        "G kind=statespace in=U a=[[0,1],[-2,-3]] b=[0,1] c=[1,0] ic=[0.5]\n\
         U kind=const value=1\n",
    );
    assert_eq!(
        err,
        "line 1: device 'G' field 'ic' has 1 value(s), but this block has 2 state(s)"
    );
}

/// `(s+3)/(s^2+3s+2)` settled at `y0=6`: `x1 = 6/b0 = 6/3 = 2` -- the same hand-derived case
/// `continuous-blocks` tests as a real equilibrium.
#[test]
fn tf_y0_resolves_to_the_settled_canonical_state() {
    assert_eq!(
        only_block_ic("G kind=tf in=U num=[1,3] den=[1,3,2] y0=6\nU kind=const value=4\n"),
        Some(vec![2.0, 0.0])
    );
    assert_eq!(
        only_block_ic("G kind=tf in=U num=[1,3] den=[1,3,2] ic=[1,-1]\nU kind=const value=4\n"),
        Some(vec![1.0, -1.0])
    );
    // H(z) = (0.5z+0.25)/(z^2-0.5z), N(1) = 0.75: every state is 3/0.75 = 4.
    assert_eq!(
        only_block_ic(
            "G kind=discretetf in=U num=[0.5,0.25] den=[1,-0.5,0] ts=0.1 y0=3\n\
             U kind=const value=2\n"
        ),
        Some(vec![4.0, 4.0])
    );
}

#[test]
fn tf_ic_and_y0_together_or_y0_on_a_highpass_are_rejected() {
    let err = build_error("G kind=tf in=U num=[1] den=[1,1] ic=[1] y0=1\nU kind=const value=1\n");
    assert!(err.contains("give one or the other"), "{err}");
    let err = build_error("G kind=tf in=U num=[1,0] den=[1,1] y0=1\nU kind=const value=1\n");
    assert!(err.contains("numerator is zero at DC"), "{err}");
    let err =
        build_error("G kind=statespace in=U a=[[-1]] b=[1] c=[1] y0=1\nU kind=const value=1\n");
    assert!(
        err.contains("only valid on kind=tf/kind=discretetf"),
        "{err}"
    );
}

/// `kp=2 ki=3 kd=0 n=10`: `(2s^2+23s+30)/(s^2+10s)`, `d=2`, remainder `3s+30`, so `b0=30`,
/// `a0=0`, and an output of `ic=0.6` at zero error is `x1 = 0.6/30 = 0.02`.
#[test]
fn pid_ic_is_the_held_output_at_zero_error() {
    let ic = only_block_ic(
        "C kind=pid in=E kp=2 ki=3 kd=0 n=10 clamp_lo=-1 clamp_hi=1 ic=0.6\n\
         E kind=const value=0\n",
    )
    .unwrap();
    assert_eq!(ic.len(), 2);
    assert!((ic[0] - 0.02).abs() < 1e-15 && ic[1] == 0.0, "{ic:?}");

    // Discrete: the integrator's accumulated value, ic / ki.
    assert_eq!(
        only_block_ic(
            "C kind=discretepid in=E kp=1 ki=2 kd=0 n=1 ts=0.01 clamp_lo=-1 clamp_hi=1 ic=0.6\n\
             E kind=const value=0\n"
        ),
        Some(vec![0.3])
    );

    let err = build_error(
        "C kind=pid in=E kp=2 ki=0 kd=0 n=10 clamp_lo=-1 clamp_hi=1 ic=0.6\nE kind=const value=0\n",
    );
    assert!(err.contains("ki=0"), "{err}");
}

#[test]
fn a_phase_ic_must_lie_in_the_unit_interval() {
    assert_eq!(
        only_block_ic("O kind=vco in=F f_min=1 f_max=10 ic=0.25\nF kind=const value=5\n"),
        Some(vec![0.25])
    );
    let err = build_error("O kind=vco in=F f_min=1 f_max=10 ic=1\nF kind=const value=5\n");
    assert!(err.contains("0 <= ic < 1 (got 1)"), "{err}");
}

#[test]
fn logic_and_counter_ic_are_checked_against_their_own_domains() {
    assert_eq!(
        only_block_ic("Q kind=srlatch set=S reset=S ic=1\nS kind=const value=0\n"),
        Some(vec![1.0])
    );
    assert_eq!(
        only_block_ic("Q kind=dff clk=S d=S ic=1\nS kind=const value=0\n"),
        Some(vec![1.0])
    );
    assert_eq!(
        only_block_ic("H kind=hysteresis in=S high=1 low=0 ic=1\nS kind=const value=0\n"),
        Some(vec![1.0])
    );
    let err = build_error("Q kind=srlatch set=S reset=S ic=0.5\nS kind=const value=0\n");
    assert!(err.contains("must be 0 or 1 (got '0.5')"), "{err}");

    assert_eq!(
        only_block_ic("N kind=counter clk=S modulus=10 ic=7\nS kind=const value=0\n"),
        Some(vec![7.0])
    );
    assert_eq!(
        only_block_ic("N kind=counter clk=S ic=-3\nS kind=const value=0\n"),
        Some(vec![-3.0])
    );
    let err = build_error("N kind=counter clk=S modulus=10 ic=10\nS kind=const value=0\n");
    assert!(err.contains("0 <= ic < modulus (10) (got 10)"), "{err}");
    let err = build_error("N kind=counter clk=S ic=1.5\nS kind=const value=0\n");
    assert!(err.contains("is not an integer"), "{err}");
}

#[test]
fn pmsm_ic_is_the_four_machine_states() {
    assert_eq!(
        only_block_ic(
            "M kind=pmsm r_s=0.5 l_d=1e-3 l_q=1e-3 lambda_pm=0.05 pole_pairs=4 inertia=1e-5 \
             friction=0 inputs=Z,Z,Z ic=[1,2,300,0.5]\nZ kind=const value=0\n"
        ),
        Some(vec![1.0, 2.0, 300.0, 0.5])
    );
}

#[test]
fn ic_on_a_stateless_block_is_rejected_not_dropped() {
    let err = build_error("G kind=gain in=U k=2 ic=1\nU kind=const value=1\n");
    assert!(
        err.starts_with("line 1: device 'G' field 'ic': this kind has no state"),
        "{err}"
    );
    let err = build_error("G kind=tf in=U num=[1] den=[1,1] ic=[inf]\nU kind=const value=1\n");
    assert!(err.contains("finite"), "{err}");
}

/// A block declared inside a `.subckt` keeps its `ic=` through flattening.
#[test]
fn a_subcircuit_block_keeps_its_ic() {
    let source = ".subckt filt in out\nR1 in out 1\nF kind=tf in=U num=[1] den=[1,1] y0=2\n\
                  U kind=const value=1\n.ends filt\nV1 a 0 1\nX1 a b filt\nR2 b 0 1\n";
    let System { blocks, .. } = build_system(source, Dialect::Ngspice).unwrap();
    let f = blocks
        .iter()
        .find(|b| b.name.ends_with('F') || b.name.contains(".F"))
        .unwrap();
    assert_eq!(f.ic, Some(vec![2.0]));
}

/// A field no parser looked up is a field the run would have silently ignored; it is rejected
/// with the same `line N: device '<name>' unknown field` shape a device card uses, naming the
/// keys this `kind=` actually consulted.
#[test]
fn an_unknown_field_on_a_block_is_rejected_not_dropped() {
    let err = build_error("G kind=tf in=U num=[1] den=[1,1] wibble=3\nU kind=const value=1\n");
    assert_eq!(
        err,
        "line 1: device 'G' unknown field 'wibble' (kind=tf accepts only: den, ic, in, num, y0)"
    );
    // Not only `Kind::Block` lines: the PWL device kinds go through the same check.
    let err = build_error(
        "V1 a 0 1\nR1 a b 1\nD1 b 0 1\nD1 kind=ideal_diode g_breakdown=0 v_breakdown=-100 \
         g_off=0 v_f=0.5 g_on=5 area=2\n",
    );
    assert_eq!(
        err,
        "line 4: device 'D1' unknown field 'area' (kind=ideal_diode accepts only: g_breakdown, \
         g_off, g_on, v_breakdown, v_f)"
    );
    // A field that merely looks plausible (`gain=` next to the real `k=`) is still unknown.
    let err = build_error("G kind=gain in=U k=2 gain=2\nU kind=const value=1\n");
    assert!(
        err.starts_with("line 1: device 'G' unknown field 'gain' (kind=gain accepts only: "),
        "{err}"
    );
}

/// Fields that only some configurations of a kind read (`up_down=`/`reset=` on a counter,
/// `clamp_lo_in=`/`clamp_hi_in=` instead of `clamp_lo=`/`clamp_hi=` on a PID, `ic=` read after
/// the kind's own arm) are accepted exactly when they are actually read.
#[test]
fn conditionally_read_fields_are_still_accepted() {
    let source = "CNT kind=counter clk=CLK up_down=DIR reset=RST modulus=4 ic=2\n\
                  CLK kind=const value=0\nDIR kind=const value=1\nRST kind=const value=0\n\
                  C kind=pid in=E kp=1 ki=1 kd=0 n=1 clamp_lo_in=LO clamp_hi_in=HI\n\
                  E kind=const value=0\nLO kind=const value=-1\nHI kind=const value=1\n";
    let System { blocks, .. } = build_system(source, Dialect::Ngspice).unwrap();
    let cnt = blocks.iter().find(|b| b.name == "CNT").unwrap();
    assert!(matches!(
        cnt.kind,
        BlockKind::Counter {
            up_down: true,
            reset: true,
            modulus: Some(4)
        }
    ));
    assert_eq!(cnt.ic, Some(vec![2.0]));
    let pid = blocks.iter().find(|b| b.name == "C").unwrap();
    assert!(matches!(&pid.kind, BlockKind::Pid { clamp, .. } if *clamp == PidClamp::Dynamic));
}

/// The dynamically-loaded escape hatches take no open-ended user parameters from the netlist
/// line (their configuration lives in the library or script), so their complete optional
/// field set is what is accepted -- and everything else is rejected like any other kind.
#[test]
fn escape_hatch_blocks_accept_their_whole_optional_field_set() {
    let source = "S kind=cscript lib=gain.so inputs=U,U outputs=y1,y2 ts=1e-3 to=1e-4 \
                  xc_count=1\nU kind=const value=1\n";
    let System { blocks, .. } = build_system(source, Dialect::Ngspice).unwrap();
    let s = blocks.iter().find(|b| b.name == "S").unwrap();
    assert!(matches!(&s.kind, BlockKind::CScript { xc_count: 1, .. }));
    let err = build_error("S kind=cscript lib=gain.so in=U gain=3\nU kind=const value=1\n");
    assert!(
        err.starts_with("line 1: device 'S' unknown field 'gain' (kind=cscript accepts only: "),
        "{err}"
    );
}

/// A `.IC` line reaches the electrical system through the unified builder too (the
/// flattening pass forwards it untouched), so a full deck starts where its author said.
#[test]
fn a_dot_ic_directive_reaches_the_mna_system_through_build_system() {
    let source = "V1 a 0 10\nR1 a b 1000\nC1 b 0 1e-6\n.IC V(b)=5\nG kind=gain in=U k=2\n\
                  U kind=const value=1\n";
    let System { mna, .. } = build_system(source, Dialect::Ngspice).unwrap();
    assert_eq!(mna.initial_conditions().len(), 1);
    let x = mna
        .initial_state(
            &std::collections::BTreeMap::new(),
            general_mna::DEFAULT_INITIAL_STATE_TOLERANCE,
        )
        .unwrap()
        .unwrap();
    let vb = mna.unknowns().iter().position(|u| u == "V(b)").unwrap();
    assert!((x[vb] - 5.0).abs() < 1e-12);
}

// ---------------------------------------------------------------------------------------------
// .IC inside a .subckt body (general-mna#18)
// ---------------------------------------------------------------------------------------------

/// Builds `source` and returns the electrical system with its `initial_state`, so two decks
/// that must start identically can be compared unknown-by-unknown.
fn ic_state_through_build_system(source: &str) -> (general_mna::MnaSystem, Vec<f64>) {
    let System { mna, .. } = build_system(source, Dialect::Ngspice).unwrap();
    let x = mna
        .initial_state(
            &std::collections::BTreeMap::new(),
            general_mna::DEFAULT_INITIAL_STATE_TOLERANCE,
        )
        .unwrap()
        .unwrap();
    (mna, x)
}

fn unknown_index(mna: &general_mna::MnaSystem, name: &str) -> usize {
    mna.unknowns()
        .iter()
        .position(|u| u == name)
        .unwrap_or_else(|| panic!("no unknown '{name}' in {:?}", mna.unknowns()))
}

/// The issue's own deck: the `.IC V(out)=5` inside `filt` used to keep its unmangled name
/// after flattening and fail the "no element connects to" check. `out` is a declared port
/// bound to `b`, so the deck must start exactly where the explicit, already-flat statement
/// list `X1.C1 b 0 1u ic=5` starts -- built by hand and fed to the same `build_statements`
/// the unified builder feeds, since the parser reads a textual `X1.C1` as an `X` card.
#[test]
fn a_dot_ic_inside_a_subckt_body_starts_where_the_explicit_ic_field_starts() {
    use general_mna::MnaBuilder;
    use general_spice_core::ast::{ElementInstance, Statement};

    let deck = "V1 a 0 10\nR1 a b 1000\n.subckt filt in out\nC1 out 0 1u\n.IC V(out)=5\n\
                .ends\nX1 a b filt\n";
    let (via_subckt, x_subckt) = ic_state_through_build_system(deck);

    let flat = general_mna::parse_and_flatten("V1 a 0 10\nR1 a b 1000\n", Dialect::Ngspice)
        .unwrap()
        .into_iter()
        .chain(std::iter::once(Statement::ElementInstance(
            ElementInstance {
                device_letter: 'C',
                name: "X1.C1".to_string(),
                nodes: vec!["b".to_string(), "0".to_string()],
                raw_params: vec!["1u".to_string(), "ic=5".to_string()],
                subckt_name: None,
                span: 4..5,
            },
        )))
        .collect::<Vec<_>>();
    let via_field = MnaBuilder::new(Dialect::Ngspice)
        .build_statements(&flat)
        .unwrap();
    let x_field = via_field
        .initial_state(
            &std::collections::BTreeMap::new(),
            general_mna::DEFAULT_INITIAL_STATE_TOLERANCE,
        )
        .unwrap()
        .unwrap();

    assert_eq!(via_subckt.unknowns(), via_field.unknowns());
    assert_eq!(via_subckt.initial_conditions().len(), 1);
    assert_eq!(x_subckt, x_field);
    assert!((x_subckt[unknown_index(&via_subckt, "V(b)")] - 5.0).abs() < 1e-12);
}

/// The same deck with the capacitor on a purely internal node: the `.IC` resolves to
/// `V(X1.mid)`, the dotted-path name every other reference to that node carries.
#[test]
fn a_dot_ic_on_an_internal_subckt_node_binds_to_the_dotted_path_node() {
    let (mna, x) = ic_state_through_build_system(
        "V1 a 0 10\nR1 a b 1000\n.subckt filt in out\nR1 in mid 10\nC1 mid 0 1u\n\
         R2 mid out 10\n.IC V(mid)=5\n.ends\nX1 b c filt\nR3 c 0 1000\n",
    );
    assert_eq!(mna.initial_conditions().len(), 1);
    assert!((x[unknown_index(&mna, "V(X1.mid)")] - 5.0).abs() < 1e-12);
}

/// A `.IC` on a declared port names the caller's connecting node, not `X1.<port>`; the
/// `V(<n1>,<n2>)` form resolves each terminal on its own (here a port and ground).
#[test]
fn a_dot_ic_on_a_subckt_port_binds_to_the_callers_node() {
    let (mna, x) = ic_state_through_build_system(
        "V1 a 0 10\nR1 a b 1000\n.subckt leg in out\nR1 in out 10\nC1 out 0 1u\n\
         .IC V(out,0)=5\n.ends\nX1 b c leg\nR2 c 0 1000\n",
    );
    assert_eq!(mna.initial_conditions().len(), 1);
    assert!(
        mna.unknowns().iter().all(|u| u != "V(X1.out)"),
        "{:?}",
        mna.unknowns()
    );
    assert!((x[unknown_index(&mna, "V(c)")] - 5.0).abs() < 1e-12);
}

/// Two instances of the same subcircuit each carry their own copy of the body's `.IC`, on
/// their own internal node, and the `I(<inductor>)` form follows the element's dotted name.
#[test]
fn each_instance_of_a_subckt_gets_its_own_dot_ic() {
    let (mna, x) = ic_state_through_build_system(
        "V1 a 0 10\n.subckt leg in out\nL1 in mid 1e-3\nR1 mid out 10\nC1 mid 0 1u\n\
         .IC V(mid)=5 I(L1)=2\n.ends\nX1 a b leg\nX2 b c leg\nR2 c 0 1000\n",
    );
    assert_eq!(mna.initial_conditions().len(), 4);
    for instance in ["X1", "X2"] {
        let v_mid = x[unknown_index(&mna, &format!("V({instance}.mid)"))];
        let i_l1 = x[unknown_index(&mna, &format!("I({instance}.L1)"))];
        assert!((v_mid - 5.0).abs() < 1e-12, "{instance}: V(mid) = {v_mid}");
        assert!((i_l1 - 2.0).abs() < 1e-12, "{instance}: I(L1) = {i_l1}");
    }
}

/// A `.IC` inside a body naming a node nothing in that body connects to is still rejected,
/// and the message shows the resolved (dotted) name the builder actually looked for.
#[test]
fn a_dot_ic_on_an_unknown_subckt_node_still_errors_with_the_mangled_name() {
    let err = build_error(
        "V1 a 0 10\n.subckt leg in out\nR1 in out 10\n.IC V(nowhere)=5\n.ends\nX1 a b leg\n\
         R2 b 0 1000\n",
    );
    assert_eq!(
        err,
        "line 4: .IC 'V(X1.nowhere)' names node 'X1.nowhere', which no element connects to"
    );
    let err = build_error(
        "V1 a 0 10\n.subckt leg in out\nR1 in out 10\n.IC I(L9)=5\n.ends\nX1 a b leg\n\
         R2 b 0 1000\n",
    );
    assert_eq!(
        err,
        "line 4: .IC 'I(X1.L9)' names element 'X1.L9', which this netlist does not declare"
    );
}

// ---------------------------------------------------------------------------
// Unambiguous device parameter names
// ---------------------------------------------------------------------------

/// A one-switch deck in the current vocabulary, with `v_gs_th` left to its default.
fn switch_deck(extra: &str) -> String {
    format!(
        "V1 vin 0 12\nD1 vin vx idealswitchmodel\nR1 vx 0 10\n\
         DUTY kind=const value=1\n\
         G kind=sig2phys domain=voltage in=DUTY\n\
         D1 kind=ideal_switch r_on=0.01 body_g_breakdown=0 body_v_breakdown=-100 \
         body_g_off=0 body_v_f=0.5 body_g_on=5 gate=block ctrl=G{extra}\n"
    )
}

#[test]
fn v_th_on_a_switch_is_refused_and_names_both_things_it_could_have_meant() {
    // The whole point of the rename. `v_th=5` written for a 5 V gate used to be accepted: the
    // switch still turned on at 0.5 *and* the body diode acquired a 5 V forward drop, silently
    // changing how the converter freewheeled. The error has to name both replacements, because
    // only the author knows which they meant.
    let err = build_system(
        &switch_deck("").replace("body_v_f=0.5", "v_th=5"),
        Dialect::Ngspice,
    )
    .unwrap_err();
    assert!(err.contains("field 'v_th' no longer exists"), "{err}");
    assert!(
        err.contains("body_v_f"),
        "must name the body diode's field: {err}"
    );
    assert!(
        err.contains("v_gs_th"),
        "must name the gate threshold too: {err}"
    );
    assert!(
        err.contains("never the gate threshold"),
        "must say what it actually meant: {err}"
    );
}

#[test]
fn a_renamed_field_message_reads_as_one_sentence() {
    // The message is built from a multi-line Rust string, and `cargo fmt` once collapsed the
    // line continuation into a run of literal spaces -- shipping an error that read
    // "no longer exists -- write                  'v_f'". A user-facing message is part of the
    // interface, so its shape is pinned rather than left to the formatter.
    let err = build_system(
        "V1 a 0 5\nR1 a b 1\nD1 b 0 dmodel\n\
         D1 kind=ideal_diode g_breakdown=0 v_breakdown=-100 g_off=0 v_th=0.7 g_on=1\n",
        Dialect::Ngspice,
    )
    .unwrap_err();
    assert!(
        !err.contains("  "),
        "the message should not carry a run of spaces from a line continuation: {err:?}"
    );
    assert!(err.contains("write 'v_f'"), "{err}");
}

#[test]
fn v_th_on_a_diode_is_refused_and_names_v_f() {
    let err = build_system(
        "V1 a 0 5\nR1 a b 1\nD1 b 0 dmodel\n\
         D1 kind=ideal_diode g_breakdown=0 v_breakdown=-100 g_off=0 v_th=0.7 g_on=1\n",
        Dialect::Ngspice,
    )
    .unwrap_err();
    assert!(err.contains("field 'v_th' no longer exists"), "{err}");
    assert!(err.contains("'v_f'"), "{err}");
    assert!(
        err.contains("$V_F$"),
        "must say why v_f is the right word: {err}"
    );
}

#[test]
fn a_bare_body_diode_field_on_a_switch_is_refused_and_names_the_prefixed_one() {
    // All four of the others, because a deck half-converted is the dangerous state: the four
    // bare spellings were valid before and mean the body diode, so accepting any of them while
    // rejecting `v_th` would leave the ambiguity in place for the rest of the group.
    for (bare, prefixed) in [
        ("g_on=5", "body_g_on"),
        ("g_off=0", "body_g_off"),
        ("v_breakdown=-100", "body_v_breakdown"),
        ("g_breakdown=0", "body_g_breakdown"),
    ] {
        let deck = switch_deck("").replace(&format!("body_{bare}"), bare);
        let err = build_system(&deck, Dialect::Ngspice).unwrap_err();
        assert!(
            err.contains(&format!(
                "field '{}' no longer exists",
                bare.split('=').next().unwrap()
            )),
            "{bare} should be refused: {err}"
        );
        assert!(err.contains(prefixed), "should name {prefixed}: {err}");
        assert!(
            err.contains("`r_on` stays bare"),
            "should say why r_on is the exception: {err}"
        );
    }
}

#[test]
fn a_rejected_spelling_is_not_listed_among_the_fields_the_kind_accepts() {
    // A first version asked "is `v_th` present?" through the lookup that also records which
    // fields a kind accepts, so the error rejecting `v_th` listed `v_th` as accepted. A name the
    // parser refuses must never appear in its own "accepts only" list.
    let err = build_system(
        "V1 a 0 5\nR1 a b 1\nD1 b 0 dmodel\n\
         D1 kind=ideal_diode g_breakdown=0 v_breakdown=-100 g_off=0 v_f=0.7 g_on=1 area=2\n",
        Dialect::Ngspice,
    )
    .unwrap_err();
    assert!(err.contains("unknown field 'area'"), "{err}");
    assert!(err.contains("v_f"), "{err}");
    assert!(
        !err.contains("v_th"),
        "a refused spelling must not be advertised as accepted: {err}"
    );
}

#[test]
fn v_gs_th_defaults_to_the_value_the_comparison_was_hard_coded_to() {
    // Every deck written before this field existed has to keep behaving identically.
    let System { gates, .. } = build_system(&switch_deck(""), Dialect::Ngspice).unwrap();
    assert_eq!(
        gates.get("D1"),
        Some(&GateBinding::Block {
            ctrl: "G".to_string(),
            v_gs_th: 0.5,
        })
    );
}

#[test]
fn v_gs_th_is_the_value_the_gate_is_actually_compared_against() {
    // The field has to *do* something, or it is a second trap rather than the cure for the
    // first one. Same gate signal, two thresholds, opposite switch states.
    use general_mna::SwitchState;
    use std::collections::BTreeMap;

    let outputs: BTreeMap<String, general_mna::block_graph::SignalValue> = BTreeMap::from([(
        "G".to_string(),
        general_mna::block_graph::SignalValue::Scalar(1.0),
    )]);
    let low = GateBinding::Block {
        ctrl: "G".to_string(),
        v_gs_th: 0.5,
    };
    let high = GateBinding::Block {
        ctrl: "G".to_string(),
        v_gs_th: 5.0,
    };
    assert_eq!(low.resolve(&outputs), SwitchState::On);
    assert_eq!(
        high.resolve(&outputs),
        SwitchState::Off,
        "a 1 V gate signal must not turn on a switch whose threshold is 5 V"
    );
}

#[test]
fn v_gs_th_is_read_from_the_deck() {
    let System { gates, .. } = build_system(&switch_deck(" v_gs_th=5"), Dialect::Ngspice).unwrap();
    assert_eq!(
        gates.get("D1"),
        Some(&GateBinding::Block {
            ctrl: "G".to_string(),
            v_gs_th: 5.0,
        })
    );
}

/// One number grammar: a block field takes the SPICE suffixes a device value already takes.
///
/// GLODI-Engineering/general-simulator#57. `red=300n` -- three hundred nanoseconds of dead
/// time, the natural way to write it -- used to fail with `field 'red' is not a number`, about
/// a number, because block fields went through a plain `f64::parse` while device values and
/// `kind=rule` fields went through the SPICE-suffix parser. A dead time nobody can spell is a
/// dead time nobody sets correctly.
#[test]
fn a_block_field_takes_the_same_suffixes_a_device_value_does() {
    let suffixed = "\
V1 1 0 5
R1 1 0 1k
DUTY kind=const value=0.4
PWM1 kind=pwm freq=100k in=DUTY red=300n fed=300n
";
    let plain = "\
V1 1 0 5
R1 1 0 1000
DUTY kind=const value=0.4
PWM1 kind=pwm freq=100000 in=DUTY red=300e-9 fed=300e-9
";

    let from_suffixed = build_system(suffixed, Dialect::Ngspice).unwrap();
    let from_plain = build_system(plain, Dialect::Ngspice).unwrap();

    let pwm_of = |system: &System| match &system
        .blocks
        .iter()
        .find(|b| b.name == "PWM1")
        .expect("the modulator")
        .kind
    {
        BlockKind::Pwm {
            freq_hz, red, fed, ..
        } => (*freq_hz, *red, *fed),
        other => panic!("expected a Pwm, got {other:?}"),
    };

    // Bit-exact, not merely close: `300n` and `300e-9` are the same f64, and `100k` is the
    // same as `100000`.
    assert_eq!(pwm_of(&from_suffixed), pwm_of(&from_plain));
    assert_eq!(pwm_of(&from_suffixed), (100_000.0, 300e-9, 300e-9));
}

/// `M` is milli and mega is `MEG`, in a block field as everywhere else.
///
/// The one case worth pinning by itself, because it is the suffix that silently means something
/// else than a reader expects -- `GOTCHA-003` in the engine's own index exists for it.
#[test]
fn a_block_field_reads_m_as_milli_and_meg_as_mega() {
    let source = "\
V1 1 0 5
R1 1 0 1k
A kind=const value=1m
B kind=const value=1meg
";
    let system = build_system(source, Dialect::Ngspice).unwrap();
    let value_of = |name: &str| match &system
        .blocks
        .iter()
        .find(|b| b.name == name)
        .expect("the block")
        .kind
    {
        BlockKind::Const(ConstValue::Scalar(v)) => *v,
        other => panic!("expected a scalar Const, got {other:?}"),
    };
    assert_eq!(value_of("A"), 1e-3);
    assert_eq!(value_of("B"), 1e6);
}

/// A field that is not a number in any grammar still says so.
#[test]
fn a_block_field_that_is_not_a_number_is_still_refused() {
    let source = "\
V1 1 0 5
R1 1 0 1k
DUTY kind=const value=0.4
PWM1 kind=pwm freq=100k in=DUTY red=soon
";
    let err = build_system(source, Dialect::Ngspice).unwrap_err();
    assert!(
        err.contains("field 'red' is not a number"),
        "unexpected error: {err}"
    );
}
