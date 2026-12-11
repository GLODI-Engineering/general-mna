//! Where the sparse LU starts beating the dense one, measured on assembled systems (#102).
//!
//! ```text
//! cargo run --release --example sparse_crossover [path/to/three_leg_bridge.cir]
//! ```
//!
//! Two families of real decks, built and assembled exactly as a run would: the shielded RLC
//! line of `benches/shielded_line_100.cir` at a range of section counts, and the same line
//! without its shield (a plain ladder, the best case for the dense factor's locality). For
//! each, the step matrix $A + K/\Delta t$ is factored dense and sparse, and one substitution
//! is timed each way. All in one process, median of 7 batches; the minimum-degree ordering is
//! computed once beforehand, as a run pays it once per topology.

use std::time::Instant;

use general_mna::{build_system, factor, factor_sparse, SparseMatrix};
use general_spice_core::Dialect;

const PIVOT_TOLERANCE: f64 = 1e-12;
const DT: f64 = 1e-9;

fn time(rounds: usize, mut f: impl FnMut()) -> f64 {
    let start = Instant::now();
    let mut calls = 0u64;
    while start.elapsed().as_secs_f64() < 0.03 {
        f();
        calls += 1;
    }
    let per_batch = ((0.1 / start.elapsed().as_secs_f64()) * calls as f64).max(1.0) as u64;
    let mut batches: Vec<f64> = (0..rounds)
        .map(|_| {
            let start = Instant::now();
            for _ in 0..per_batch {
                f();
            }
            start.elapsed().as_secs_f64() * 1e9 / per_batch as f64
        })
        .collect();
    batches.sort_by(f64::total_cmp);
    batches[rounds / 2]
}

/// The line of `benches/shielded_line_100.cir` with `sections` sections, shield optional.
fn line(sections: usize, shielded: bool) -> String {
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
    deck
}

fn measure(label: &str, source: &str) {
    let system = build_system(source, Dialect::Ngspice)
        .expect("the deck builds")
        .mna;
    let (mut a, mut k) = (SparseMatrix::default(), SparseMatrix::default());
    let mut values = std::collections::BTreeMap::new();
    loop {
        match system.evaluate_sparse_into(&values, &mut a, &mut k) {
            Ok(()) => break,
            Err(general_mna::EvaluationError::MissingSymbol(symbol))
                if !values.contains_key(&symbol) =>
            {
                values.insert(symbol, 1.0);
            }
            Err(other) => panic!("{label}: {other}"),
        }
    }
    let step = SparseMatrix::step(&a, &k, DT);
    let dense = step.to_dense();
    let n = dense.rows();
    step.pattern().ordering();
    let rhs: Vec<f64> = (0..n).map(|i| 1.0 + i as f64 * 1e-3).collect();
    let dense_factored = factor(&dense, PIVOT_TOLERANCE).expect("factors");
    let sparse_factored = factor_sparse(&step, PIVOT_TOLERANCE).expect("factors");
    let rounds = 7;
    let dense_factor = time(rounds, || {
        std::hint::black_box(factor(&dense, PIVOT_TOLERANCE).unwrap());
    });
    let sparse_factor = time(rounds, || {
        std::hint::black_box(factor_sparse(&step, PIVOT_TOLERANCE).unwrap());
    });
    let dense_solve = time(rounds, || {
        std::hint::black_box(dense_factored.solve(&rhs).unwrap());
    });
    let sparse_solve = time(rounds, || {
        std::hint::black_box(sparse_factored.solve(&rhs).unwrap());
    });
    println!(
        "{label:<22} {n:>5} {:>6} {dense_factor:>11.0} {sparse_factor:>11.0} {:>6.2} {dense_solve:>9.0} {sparse_solve:>9.0} {:>6.2}",
        step.pattern().nonzeros(),
        sparse_factor / dense_factor,
        sparse_solve / dense_solve
    );
}

fn main() {
    println!(
        "{:<22} {:>5} {:>6} {:>11} {:>11} {:>6} {:>9} {:>9} {:>6}",
        "deck",
        "order",
        "nnz",
        "dense f ns",
        "sparse f ns",
        "ratio",
        "dense s",
        "sparse s",
        "ratio"
    );
    if let Some(path) = std::env::args().nth(1) {
        let source = std::fs::read_to_string(&path).expect("the deck reads");
        measure("three_leg_bridge", &source);
    }
    for sections in [1, 2, 3, 4, 5, 6, 8, 10, 12, 16, 24, 32, 64, 100] {
        measure(&format!("shielded line x{sections}"), &line(sections, true));
    }
    for sections in [2, 4, 6, 8, 10, 12, 16, 24, 32, 64, 100] {
        measure(&format!("ladder x{sections}"), &line(sections, false));
    }
}
