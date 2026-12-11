//! The sparse path is chosen by order, and the pinned reduction never reaches it (#102).

use std::collections::BTreeMap;

use general_mna::{
    build_system, factor, factor_step, MnaBuilder, MnaSystem, SparseMatrix, StepFactor,
    SPARSE_CROSSOVER_ORDER,
};
use general_spice_core::Dialect;

const TOL: f64 = 1e-12;
const DT: f64 = 1e-9;

/// The line of `benches/shielded_line_100.cir` with `sections` sections, shield optional:
/// order $3n + 4$ shielded, $3n + 3$ without.
fn line(sections: usize, shielded: bool) -> MnaSystem {
    let mut deck = String::from("* generated\n");
    if shielded {
        deck.push_str("CSH0 shield 0 1p\n");
    }
    deck.push_str("VS src 0 1\nRS src n0 50\n");
    for i in 1..=sections {
        deck.push_str(&format!(
            "R{i} n{p} m{i} 0.1\nL{i} m{i} n{i} 10n\nC{i} n{i} 0 2p\n",
            p = i - 1
        ));
        if shielded {
            deck.push_str(&format!("CS{i} n{i} shield 1p\n"));
        }
    }
    if shielded {
        deck.push_str("CS0 n0 shield 1p\nRSH shield 0 1\n");
    }
    deck.push_str(&format!("RL n{sections} 0 50\n"));
    build_system(&deck, Dialect::Ngspice).unwrap().mna
}

fn step(system: &MnaSystem) -> SparseMatrix {
    let (mut a, mut k) = (SparseMatrix::default(), SparseMatrix::default());
    system
        .evaluate_sparse_into(&BTreeMap::new(), &mut a, &mut k)
        .unwrap();
    SparseMatrix::step(&a, &k, DT)
}

/// The dense step matrix as a caller forms it today, from `evaluate`.
fn dense_step(system: &MnaSystem) -> general_mna::Matrix<f64> {
    let numeric = system.evaluate(&BTreeMap::new()).unwrap();
    let data = numeric
        .a
        .as_slice()
        .iter()
        .zip(numeric.k.as_slice())
        .map(|(a, k)| a + k / DT)
        .collect();
    general_mna::Matrix::from_vec(numeric.a.rows(), numeric.a.cols(), data).unwrap()
}

fn bits(values: &[f64]) -> Vec<u64> {
    values.iter().map(|v| v.to_bits()).collect()
}

/// "Below it the dense path runs unchanged": the factor below the crossover is the dense
/// factor of the dense step matrix, and its answers are the same bits.
#[test]
fn below_the_crossover_the_dense_path_is_unchanged() {
    for system in [line(4, true), line(20, false)] {
        let n = system.order();
        assert!(n < SPARSE_CROSSOVER_ORDER);
        let chosen = factor_step(&step(&system), TOL).unwrap();
        let reference = factor(&dense_step(&system), TOL).unwrap();
        assert_eq!(chosen, StepFactor::Dense(reference.clone()), "order {n}");
        let b: Vec<f64> = (0..n).map(|i| (i as f64 * 0.7).cos()).collect();
        assert_eq!(
            bits(&chosen.solve(&b).unwrap()),
            bits(&reference.solve(&b).unwrap())
        );
    }
}

/// From the crossover on, sparse, and the same answer to rounding.
#[test]
fn from_the_crossover_the_sparse_path_is_taken() {
    let at = line(20, true);
    assert_eq!(at.order(), SPARSE_CROSSOVER_ORDER);
    let just_below = line(20, false);
    assert_eq!(just_below.order(), SPARSE_CROSSOVER_ORDER - 1);
    assert!(matches!(
        factor_step(&step(&just_below), TOL).unwrap(),
        StepFactor::Dense(_)
    ));
    for system in [at, line(100, true)] {
        let chosen = factor_step(&step(&system), TOL).unwrap();
        assert!(matches!(chosen, StepFactor::Sparse(_)));
        let n = system.order();
        let b: Vec<f64> = (0..n).map(|i| (i as f64 * 0.7).cos()).collect();
        let x = chosen.solve(&b).unwrap();
        let reference = factor(&dense_step(&system), TOL)
            .unwrap()
            .solve(&b)
            .unwrap();
        let scale = reference.iter().fold(0.0f64, |m, v| m.max(v.abs()));
        for (s, d) in x.iter().zip(&reference) {
            assert!((s - d).abs() <= 1e-9 * scale, "order {n}: {s} vs {d}");
        }
    }
}

/// `to_state_space` is pinned byte for byte: its output reaches generated notebooks and
/// committed reports. GOTCHA-003 is why no factorisation may be substituted into it: LU with
/// partial pivoting and this crate's Gauss-Jordan disagree in the last bits of almost every
/// entry, even with identical pivoting, because they accumulate in a different order. These
/// are the bits the reduction produced when this test was written; a change that moves any of
/// them moves the notebooks.
#[test]
fn the_state_space_reduction_is_bit_identical_gotcha_003() {
    let system = MnaBuilder::new(Dialect::Ngspice)
        .build_fragment(
            "V1 in 0 1\nR1 in a 3.3\nL1 a b 1.7m\nC1 b 0 4.7u\nR2 b c 2.2\nC2 c 0 10u\nR3 c 0 47\n\
             L2 c d 0.33m\nR4 d 0 6.8\nE1 e 0 b 0 0.37\nR5 e c 11",
        )
        .unwrap();
    let reduced = system
        .evaluate(&BTreeMap::new())
        .unwrap()
        .to_state_space(TOL)
        .unwrap();
    let got_a = bits(reduced.a.as_slice());
    let got_b = bits(reduced.b.as_slice());
    assert_eq!(reduced.states, ["V(b)", "V(c)", "I(L1)", "I(L2)"]);
    assert_eq!(got_a, PINNED_A);
    assert_eq!(got_b, PINNED_B);
}

/// `A`, row-major over the states `V(b)`, `V(c)`, `I(L1)`, `I(L2)`.
const PINNED_A: &[u64] = &[
    0xc0f79c7cc80be24a,
    0x40f79c7cc80be24a,
    0x4109f8efa8d9df52,
    0x0,
    0x40e7d645d1745d16,
    0xc0ebac23a6ded2f0,
    0x0,
    0xc0f869ffffffffff,
    0xc08261e1e1e1e1e2,
    0x0,
    0xc09e54b4b4b4b4b5,
    0x8000000000000000,
    0x8000000000000000,
    0x40a7ac9b26c9b26d,
    0x8000000000000000,
    0xc0d41f83e0f83e0f,
];
/// `B`, one column for the input `V1`.
const PINNED_B: &[u64] = &[0x0, 0x0, 0x408261e1e1e1e1e2, 0x8000000000000000];

/// "Unreachable from the reduction by construction": the reduction lives in `numeric.rs` and
/// holds dense matrices only, and the only door to a sparse factor takes a `SparseMatrix`.
/// This keeps that true: `numeric.rs` names none of the sparse path's items.
#[test]
fn the_reduction_cannot_name_the_sparse_path() {
    let source =
        std::fs::read_to_string(concat!(env!("CARGO_MANIFEST_DIR"), "/src/numeric.rs")).unwrap();
    for item in [
        "factor_step",
        "factor_sparse",
        "SparseFactored",
        "StepFactor",
        "sparse_factor",
    ] {
        assert!(
            !source.contains(item),
            "src/numeric.rs names `{item}`: the state-space reduction must stay on its own \
             Gauss-Jordan (GOTCHA-003)"
        );
    }
}
