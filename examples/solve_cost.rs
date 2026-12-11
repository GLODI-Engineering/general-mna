//! What one transient solve costs on a deck, for the sparse-solver series (general-mna#83,
//! #100-#103): the order, the nonzeros of $A + K/\Delta t$, the fill its factorisation produced,
//! and the time to factor and substitute.
//!
//! ```text
//! cargo run --release --example solve_cost -- benches/shielded_line_100.cir [dt] [rounds]
//! ```
//!
//! # How the time is taken
//!
//! GOTCHA-002: two builds compared by wall clock credit a change with code-layout luck. So the
//! changed region -- factor and substitute -- is timed inside one process, beside a **control
//! phase** this series never touches: forming $A + K/\Delta t$ elementwise from the evaluated
//! matrices. A later build that moves the control as well as the region has moved for reasons
//! of its own, and the region's change is read against the control's.
//!
//! Each phase is repeated until it has run for about 0.2 s, and the median of `rounds` such
//! batches is printed in nanoseconds per call.

use std::collections::BTreeMap;
use std::time::Instant;

use general_mna::{
    build_system, factor, factor_sparse, factor_sparse_in_order, EvaluationError, Matrix,
    SparseMatrix,
};
use general_spice_core::Dialect;

/// The pivot tolerance general-simulator's transient loop factors with.
const PIVOT_TOLERANCE: f64 = 1e-12;

fn a_eff(a: &Matrix<f64>, k: &Matrix<f64>, dt: f64) -> Matrix<f64> {
    let data = a
        .as_slice()
        .iter()
        .zip(k.as_slice())
        .map(|(a, k)| a + k / dt)
        .collect();
    Matrix::from_vec(a.rows(), a.cols(), data).expect("A and K have one shape")
}

/// Median nanoseconds per call of `f`, over `rounds` batches of about 0.2 s each.
fn time(rounds: usize, mut f: impl FnMut()) -> f64 {
    let start = Instant::now();
    let mut calls = 0u64;
    while start.elapsed().as_secs_f64() < 0.05 {
        f();
        calls += 1;
    }
    let per_batch = ((0.2 / start.elapsed().as_secs_f64()) * calls as f64).max(1.0) as u64;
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

/// Nonzeros of `L + U` for an elimination in the natural order with no pivoting, on the
/// pattern alone: the fill the deck's own numbering causes, independent of the numbers.
fn natural_order_fill(pattern: &[Vec<bool>]) -> usize {
    let n = pattern.len();
    let mut p = pattern.to_vec();
    for k in 0..n {
        let below: Vec<usize> = (k + 1..n).filter(|&i| p[i][k]).collect();
        let right: Vec<usize> = (k + 1..n).filter(|&j| p[k][j]).collect();
        for &i in &below {
            for &j in &right {
                p[i][j] = true;
            }
        }
    }
    p.iter().flatten().filter(|&&nz| nz).count()
}

fn main() -> Result<(), Box<dyn std::error::Error>> {
    let args: Vec<String> = std::env::args().collect();
    let deck = args
        .get(1)
        .map_or("benches/shielded_line_100.cir", String::as_str);
    let dt: f64 = args.get(2).map_or(Ok(1e-9), |s| s.parse())?;
    let rounds: usize = args.get(3).map_or(Ok(7), |s| s.parse())?;

    let source = std::fs::read_to_string(deck)?;
    let system = build_system(&source, Dialect::Ngspice)?.mna;
    // `evaluate_structure`, not `evaluate`: a deck with devices driven by the consumer's own
    // loop has sources this crate cannot evaluate, and `A` and `K` do not depend on them.
    //
    // A symbol `A` or `K` reads that the deck does not define -- a switch's or diode's
    // conductance, which the consumer supplies per step -- is set to 1 S. Fill depends on the
    // pattern alone, and the factor time hardly on the values, so any finite conductance serves.
    // Only a symbol the evaluation names as missing is given, so nothing the deck defines is
    // overridden.
    let mut values = BTreeMap::new();
    let numeric = loop {
        match system.evaluate_structure(&values) {
            Ok(numeric) => break numeric,
            Err(EvaluationError::MissingSymbol(symbol)) if !values.contains_key(&symbol) => {
                values.insert(symbol, 1.0);
            }
            Err(other) => return Err(other.into()),
        }
    };
    let matrix = a_eff(&numeric.a, &numeric.k, dt);
    let n = matrix.rows();
    let pattern: Vec<Vec<bool>> = (0..n)
        .map(|r| {
            (0..n)
                .map(|c| matrix.as_slice()[r * n + c] != 0.0)
                .collect()
        })
        .collect();
    let nonzeros = pattern.iter().flatten().filter(|&&nz| nz).count();
    let factored = factor(&matrix, PIVOT_TOLERANCE)?;
    let rhs: Vec<f64> = (0..n).map(|i| 1.0 + i as f64 * 1e-3).collect();

    let control = time(rounds, || {
        std::hint::black_box(a_eff(&numeric.a, &numeric.k, dt));
    });
    let factor_ns = time(rounds, || {
        std::hint::black_box(factor(&matrix, PIVOT_TOLERANCE).expect("factored above"));
    });
    let solve_ns = time(rounds, || {
        std::hint::black_box(factored.solve(&rhs).expect("the order matches"));
    });

    // Assembly, dense against sparse (#100): `A` and `K` from the expressions, every step a
    // value changes. The sparse form writes its 1109-or-so slots and nothing else.
    let assemble_dense = time(rounds, || {
        std::hint::black_box(system.evaluate_structure(&values).expect("evaluated above"));
    });
    let (mut sparse_a, mut sparse_k) = (SparseMatrix::default(), SparseMatrix::default());
    let assemble_sparse = time(rounds, || {
        system
            .evaluate_sparse_into(&values, &mut sparse_a, &mut sparse_k)
            .expect("evaluated above");
    });

    // The sparse LU (#101) on the same A + K/dt, in the natural and the minimum-degree order.
    // The ordering is computed once (the first `ordering()` call), outside the timed loop, as
    // a run would pay it once per topology.
    let step_values: Vec<f64> = sparse_a
        .values()
        .iter()
        .zip(sparse_k.values())
        .map(|(a, k)| a + k / dt)
        .collect();
    let sparse = SparseMatrix::from_values(sparse_a.pattern().clone(), step_values);
    let ordering_started = std::time::Instant::now();
    sparse.pattern().ordering();
    let ordering_ns = ordering_started.elapsed().as_nanos();
    let natural: Vec<usize> = (0..n).collect();
    let sparse_natural = factor_sparse_in_order(&sparse, &natural, PIVOT_TOLERANCE)?;
    let sparse_factored = factor_sparse(&sparse, PIVOT_TOLERANCE)?;
    let sparse_factor_ns = time(rounds, || {
        std::hint::black_box(factor_sparse(&sparse, PIVOT_TOLERANCE).expect("factored above"));
    });
    let sparse_natural_ns = time(rounds, || {
        std::hint::black_box(
            factor_sparse_in_order(&sparse, &natural, PIVOT_TOLERANCE).expect("factored above"),
        );
    });
    let sparse_solve_ns = time(rounds, || {
        std::hint::black_box(sparse_factored.solve(&rhs).expect("the order matches"));
    });

    println!("deck                      {deck}");
    println!("order                     {n}");
    println!(
        "nonzeros of A + K/dt      {nonzeros} of {} ({:.2}%)",
        n * n,
        100.0 * nonzeros as f64 / (n * n) as f64
    );
    println!(
        "L+U nonzeros, natural     {} (pattern only, no pivoting)",
        natural_order_fill(&pattern)
    );
    println!(
        "L+U nonzeros, dense LU    {} (as factored, with partial pivoting)",
        factored.stored_nonzeros()
    );
    println!("control: form A + K/dt    {control:.0} ns");
    println!("factor                    {factor_ns:.0} ns");
    println!("substitute                {solve_ns:.0} ns");
    println!("assemble A, K: dense      {assemble_dense:.0} ns");
    println!("assemble A, K: sparse     {assemble_sparse:.0} ns");
    println!(
        "L+U nonzeros, sparse      {} natural order, {} minimum degree",
        sparse_natural.stored_nonzeros(),
        sparse_factored.stored_nonzeros()
    );
    println!("ordering (once)           {ordering_ns} ns");
    println!("sparse factor, natural    {sparse_natural_ns:.0} ns");
    println!("sparse factor, min degree {sparse_factor_ns:.0} ns");
    println!("sparse substitute         {sparse_solve_ns:.0} ns");
    Ok(())
}
