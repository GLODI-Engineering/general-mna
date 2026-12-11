//! A sparse LU with a fill-reducing column order and threshold partial pivoting (#101), the
//! third piece of the sparse-solver series (#83).
//!
//! # Fill is the cost
//!
//! In a sparse LU the work is not $n^3$ but the **fill**: entries that start at zero and become
//! nonzero during elimination. Fill is a function of the elimination order. On
//! `benches/shielded_line_100.cir`, where the shield is the first unknown and touches every
//! section, eliminating in the natural order connects every remaining unknown to every other at
//! the very first step.
//!
//! # The choice: an ordering computed once, then a stability threshold per pivot
//!
//! #101 asked for one of two shapes and a reason.
//!
//! - **A pre-pass, chosen here.** The columns are ordered by minimum degree on the pattern of
//!   $A + A^T$, once per topology ([`SparsePattern::ordering`]), and ignoring the numbers. AMD
//!   is the approximate form of this ordering; this computes the degrees exactly, which costs
//!   more per pivot and is still paid only once per topology.
//! - **Not Markowitz interleaved with the pivot choice.** The pivot *row* is still chosen per
//!   column at factor time, by magnitude first: a candidate is eligible only if
//!   $|a_{rk}| \ge u \cdot \max_i |a_{ik}|$ with $u =$ [`PIVOT_THRESHOLD`]. Among eligible rows,
//!   the diagonal one is preferred, because the ordering assumed diagonal pivots, and then the
//!   row with the fewest entries, which is Markowitz's count restricted to one column.
//!
//! The reason is that the threshold is what makes a pre-pass safe on a badly scaled MNA matrix.
//! A pivot chosen for sparsity alone can be tiny; here, sparsity only breaks ties among pivots
//! that are already within a factor $1/u$ of the column's largest. The ordering then composes
//! with the magnitude rule the dense [`factor`](crate::factor) uses, instead of replacing it.
//!
//! # What stays the same as the dense factor
//!
//! The same `tolerance` and the same refusals. A column whose largest candidate does not exceed
//! the tolerance is [`FactorError::Singular`], and a non-finite candidate is
//! [`FactorError::NonFinite`] (#110), with the column and row in the system's own numbering.
//!
//! Not bit-identical to the dense factor: a different elimination order rounds differently
//! (GOTCHA-003). That is why [`factor_step`] uses it only from [`SPARSE_CROSSOVER_ORDER`] on,
//! and why the state-space reduction never reaches it at all (#102).

use crate::{FactorError, SparseMatrix, SparsePattern};

/// The stability threshold $u$: a candidate pivot is eligible only when its magnitude is at
/// least $u$ times the largest in its column.
///
/// $0.1$ is the value sparse direct solvers commonly default to: it bounds each multiplier by
/// $1/u = 10$, while leaving room to choose among pivots for sparsity.
pub const PIVOT_THRESHOLD: f64 = 0.1;

/// `P·A·Q = L·U` on a sparse pattern, kept so that later right-hand sides cost one sweep over
/// the stored entries.
#[derive(Debug, Clone, PartialEq)]
pub struct SparseFactored {
    order: usize,
    /// Step `k` eliminated column `columns[k]` of the system...
    columns: Vec<usize>,
    /// ...using row `rows[k]` of the system as its pivot row.
    rows: Vec<usize>,
    pivots: Vec<f64>,
    /// Step `k`'s multipliers, each with the system row it was subtracted from.
    lower: Vec<Vec<(usize, f64)>>,
    /// Step `k`'s pivot row past the pivot, by system column. Each of those columns is
    /// eliminated at a later step.
    upper: Vec<Vec<(usize, f64)>>,
}

impl SparseFactored {
    /// The order of the system.
    pub fn order(&self) -> usize {
        self.order
    }

    /// How many entries `L` and `U` hold together, the pivots included: the fill-in measure
    /// #101 counts, comparable with the dense [`Factored::stored_nonzeros`](crate::Factored).
    pub fn stored_nonzeros(&self) -> usize {
        self.order
            + self.lower.iter().map(Vec::len).sum::<usize>()
            + self.upper.iter().map(Vec::len).sum::<usize>()
    }

    /// The system row step `k` pivoted on, for each step. A test reads it to see which
    /// candidate the threshold let through.
    pub fn pivot_rows(&self) -> &[usize] {
        &self.rows
    }

    /// Solves `A·x = b`, or `None` when `b` has the wrong length.
    pub fn solve(&self, b: &[f64]) -> Option<Vec<f64>> {
        let mut x = vec![0.0; self.order];
        self.solve_into(b, &mut x)?;
        Some(x)
    }

    /// [`solve`](Self::solve) into a caller's buffer, whatever it held.
    pub fn solve_into(&self, b: &[f64], x: &mut [f64]) -> Option<()> {
        if b.len() != self.order || x.len() != self.order {
            return None;
        }
        // Forward: the row operations of the elimination, replayed on b, in system rows.
        let mut work = b.to_vec();
        let mut y = vec![0.0; self.order];
        for k in 0..self.order {
            let value = work[self.rows[k]];
            y[k] = value;
            for &(row, multiplier) in &self.lower[k] {
                work[row] -= multiplier * value;
            }
        }
        // Backward: each step's pivot row, whose other columns are all solved already.
        for k in (0..self.order).rev() {
            let mut sum = y[k];
            for &(column, value) in &self.upper[k] {
                sum -= value * x[column];
            }
            x[self.columns[k]] = sum / self.pivots[k];
        }
        Some(())
    }
}

/// The order from which [`factor_step`] factors sparse; below it, dense (#102).
///
/// Measured, not guessed: `cargo run --release --example sparse_crossover`, on two families of
/// assembled decks, one process, median of 7. The sparse factor over the dense one:
///
/// | deck | order 12--16 | order 51--52 | order 75--76 | order 99--100 | order 303--304 |
/// |---|---|---|---|---|---|
/// | shielded line | 3.3--3.8 | 1.25 | 0.77 | 0.54 | 0.09 |
/// | ladder (no shield) | 2.8 | 0.93 | 0.60 | 0.45 | 0.08 |
///
/// and `three_leg_bridge.cir`, order 12, at 3.30. The ratio falls through 1 between orders 51
/// and 76 in both families, so 64 keeps every deck below it on the dense path, where the dense
/// factor wins, and sends every deck from it on to the sparse one, where the sparse factor wins.
///
/// The choice is made on the factor, not the substitution. A sparse substitution was faster at
/// every order measured, from 0.88 of dense at order 7 down to 0.04 at order 304, but a run
/// refactors on every topology change, and below the crossover that cost is the one a sparse
/// path would add. Below it, then, nothing changes.
pub const SPARSE_CROSSOVER_ORDER: usize = 64;

/// A step matrix's factorisation, dense or sparse by its order: see [`factor_step`].
#[derive(Debug, Clone, PartialEq)]
pub enum StepFactor {
    /// Below [`SPARSE_CROSSOVER_ORDER`]: exactly what [`factor`](crate::factor) returns for
    /// the dense matrix.
    Dense(crate::Factored),
    /// From [`SPARSE_CROSSOVER_ORDER`] on.
    Sparse(SparseFactored),
}

impl StepFactor {
    /// The order of the system.
    pub fn order(&self) -> usize {
        match self {
            StepFactor::Dense(f) => f.order(),
            StepFactor::Sparse(f) => f.order(),
        }
    }

    /// How many entries `L` and `U` hold together.
    pub fn stored_nonzeros(&self) -> usize {
        match self {
            StepFactor::Dense(f) => f.stored_nonzeros(),
            StepFactor::Sparse(f) => f.stored_nonzeros(),
        }
    }

    /// Solves `A·x = b`, or `None` when `b` has the wrong length.
    pub fn solve(&self, b: &[f64]) -> Option<Vec<f64>> {
        match self {
            StepFactor::Dense(f) => f.solve(b),
            StepFactor::Sparse(f) => f.solve(b),
        }
    }

    /// [`solve`](Self::solve) into a caller's buffer, whatever it held.
    pub fn solve_into(&self, b: &[f64], x: &mut [f64]) -> Option<()> {
        match self {
            StepFactor::Dense(f) => f.solve_into(b, x),
            StepFactor::Sparse(f) => f.solve_into(b, x),
        }
    }
}

/// Factors a transient step matrix, dense below [`SPARSE_CROSSOVER_ORDER`] and sparse from it.
///
/// Below the crossover this is [`factor`](crate::factor) on [`SparseMatrix::to_dense`],
/// which is the dense step matrix bit for bit, so a deck of today's sizes factors and solves
/// exactly as it did. Only a step matrix is accepted: the state-space reduction works on dense
/// matrices with its own Gauss-Jordan and has no way to reach this (GOTCHA-003).
pub fn factor_step(a: &SparseMatrix, tolerance: f64) -> Result<StepFactor, FactorError> {
    if a.pattern().order() < SPARSE_CROSSOVER_ORDER {
        crate::factor(&a.to_dense(), tolerance).map(StepFactor::Dense)
    } else {
        factor_sparse(a, tolerance).map(StepFactor::Sparse)
    }
}

/// Factors `a` in its pattern's held minimum-degree order. See the module doc.
pub fn factor_sparse(a: &SparseMatrix, tolerance: f64) -> Result<SparseFactored, FactorError> {
    let order = a.pattern().ordering().to_vec();
    factor_sparse_in_order(a, &order, tolerance)
}

/// Factors `a` eliminating its columns in `order`, a permutation of `0..n`.
///
/// For measuring an ordering against another, the natural one included; a caller that only
/// wants the factor uses [`factor_sparse`].
///
/// # Panics
///
/// When `order` is not a permutation of the pattern's columns.
pub fn factor_sparse_in_order(
    a: &SparseMatrix,
    order: &[usize],
    tolerance: f64,
) -> Result<SparseFactored, FactorError> {
    let pattern = a.pattern();
    let n = pattern.order();
    let mut seen = vec![false; n];
    assert!(
        order.len() == n
            && order
                .iter()
                .all(|&c| c < n && !std::mem::replace(&mut seen[c], true)),
        "the elimination order is not a permutation of the pattern's columns"
    );

    // The active rows, each sorted by column, and for each column the rows that may hold it.
    // A column's list can hold a row whose entry was eliminated since; lookups check.
    let mut rows: Vec<Vec<(usize, f64)>> = vec![Vec::new(); n];
    let mut rows_of_column: Vec<Vec<usize>> = vec![Vec::new(); n];
    for (column, holders) in rows_of_column.iter_mut().enumerate() {
        for (slot, row) in pattern.column(column) {
            rows[row].push((column, a.values()[slot]));
            holders.push(row);
        }
    }
    for row in &mut rows {
        row.sort_by_key(|&(column, _)| column);
    }

    let mut pivoted = vec![false; n];
    let mut eliminated = vec![false; n];
    let mut factored = SparseFactored {
        order: n,
        columns: Vec::with_capacity(n),
        rows: Vec::with_capacity(n),
        pivots: Vec::with_capacity(n),
        lower: Vec::with_capacity(n),
        upper: Vec::with_capacity(n),
    };
    let mut merged: Vec<(usize, f64)> = Vec::new();

    for &column in order {
        // The candidates: unpivoted rows with an entry in this column.
        let mut candidates: Vec<(usize, f64)> = Vec::new();
        rows_of_column[column].sort_unstable();
        rows_of_column[column].dedup();
        for &row in &rows_of_column[column] {
            if pivoted[row] {
                continue;
            }
            if let Ok(at) = rows[row].binary_search_by_key(&column, |&(c, _)| c) {
                candidates.push((row, rows[row][at].1));
            }
        }
        let mut largest = 0.0f64;
        for &(row, value) in &candidates {
            if !value.is_finite() {
                return Err(FactorError::NonFinite { column, row });
            }
            largest = largest.max(value.abs());
        }
        if largest <= tolerance {
            return Err(FactorError::Singular { column });
        }

        // Threshold partial pivoting: only a candidate within 1/u of the largest is eligible.
        // Then the diagonal, which the ordering assumed; then the shortest row.
        let floor = PIVOT_THRESHOLD * largest;
        let eligible = || candidates.iter().filter(|&&(_, v)| v.abs() >= floor);
        let (pivot_row, pivot) = eligible()
            .find(|&&(row, _)| row == column)
            .or_else(|| eligible().min_by_key(|&&(row, _)| (rows[row].len(), row)))
            .copied()
            .expect("the largest candidate is always eligible");

        pivoted[pivot_row] = true;
        eliminated[column] = true;
        let pivot_entries = std::mem::take(&mut rows[pivot_row]);
        let upper: Vec<(usize, f64)> = pivot_entries
            .iter()
            .copied()
            .filter(|&(c, _)| c != column)
            .collect();

        let mut lower = Vec::with_capacity(candidates.len().saturating_sub(1));
        for &(row, value) in &candidates {
            if row == pivot_row {
                continue;
            }
            let multiplier = value / pivot;
            lower.push((row, multiplier));
            // row := row - multiplier * pivot row, over the columns still to eliminate. Both
            // are sorted by column, so this is a merge; a column new to the row is fill.
            merged.clear();
            let target = &rows[row];
            let (mut i, mut j) = (0, 0);
            while i < target.len() || j < upper.len() {
                let take_target =
                    j == upper.len() || (i < target.len() && target[i].0 < upper[j].0);
                let take_upper = i == target.len() || (j < upper.len() && upper[j].0 < target[i].0);
                if take_target {
                    if target[i].0 != column {
                        merged.push(target[i]);
                    }
                    i += 1;
                } else if take_upper {
                    let (c, u) = upper[j];
                    merged.push((c, -multiplier * u));
                    rows_of_column[c].push(row);
                    j += 1;
                } else {
                    let (c, t) = target[i];
                    merged.push((c, t - multiplier * upper[j].1));
                    i += 1;
                    j += 1;
                }
            }
            std::mem::swap(&mut rows[row], &mut merged);
        }

        factored.columns.push(column);
        factored.rows.push(pivot_row);
        factored.pivots.push(pivot);
        factored.lower.push(lower);
        factored.upper.push(upper);
    }
    debug_assert!(eliminated.iter().all(|&e| e));
    Ok(factored)
}

/// The minimum-degree column order of `pattern`, on the graph of $A + A^T$.
///
/// The exact form of the ordering AMD approximates: at each step, eliminate the unknown with
/// the fewest neighbours (the lowest index on a tie, so the order is deterministic), and join
/// its neighbours into a clique, which is the fill its elimination would create.
pub(crate) fn minimum_degree(pattern: &SparsePattern) -> Vec<usize> {
    use std::collections::BTreeSet;
    let n = pattern.order();
    let mut neighbours: Vec<BTreeSet<usize>> = vec![BTreeSet::new(); n];
    for column in 0..n {
        for (_, row) in pattern.column(column) {
            if row != column {
                neighbours[row].insert(column);
                neighbours[column].insert(row);
            }
        }
    }
    // Candidates keyed by (degree, index), so the first is the one to eliminate.
    let mut queue: BTreeSet<(usize, usize)> = (0..n).map(|v| (neighbours[v].len(), v)).collect();
    let mut order = Vec::with_capacity(n);
    while let Some((_, v)) = queue.pop_first() {
        order.push(v);
        let around: Vec<usize> = std::mem::take(&mut neighbours[v]).into_iter().collect();
        for &u in &around {
            queue.remove(&(neighbours[u].len(), u));
            neighbours[u].remove(&v);
            for &w in &around {
                if w != u {
                    neighbours[u].insert(w);
                }
            }
            queue.insert((neighbours[u].len(), u));
        }
    }
    order
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::{build_system, factor, Matrix, MnaSystem};
    use general_spice_core::Dialect;
    use std::collections::BTreeMap;

    /// `A + K/dt` on `A`'s pattern, as a transient step would factor it.
    fn step_matrix(system: &MnaSystem, dt: f64) -> SparseMatrix {
        let (mut a, mut k) = (SparseMatrix::default(), SparseMatrix::default());
        system
            .evaluate_sparse_into(&BTreeMap::new(), &mut a, &mut k)
            .unwrap();
        let values: Vec<f64> = a
            .values()
            .iter()
            .zip(k.values())
            .map(|(a, k)| a + k / dt)
            .collect();
        SparseMatrix::from_values(a.pattern().clone(), values)
    }

    fn line() -> SparseMatrix {
        let source = std::fs::read_to_string("benches/shielded_line_100.cir").unwrap();
        let system = build_system(&source, Dialect::Ngspice).unwrap().mna;
        step_matrix(&system, 1e-9)
    }

    fn residual(a: &Matrix<f64>, x: &[f64], b: &[f64]) -> f64 {
        let n = a.rows();
        (0..n)
            .map(|r| ((0..n).map(|c| a[(r, c)] * x[c]).sum::<f64>() - b[r]).abs())
            .fold(0.0, f64::max)
    }

    /// #101's second done-when, counted: on the deck whose natural order fills in badly, the
    /// minimum-degree order stores a small fraction of what the natural order does.
    #[test]
    fn the_ordering_reduces_the_fill_on_the_shielded_line() {
        let a = line();
        let n = a.pattern().order();
        let natural: Vec<usize> = (0..n).collect();
        let in_natural = factor_sparse_in_order(&a, &natural, 1e-12).unwrap();
        let ordered = factor_sparse(&a, 1e-12).unwrap();
        let dense = factor(&a.to_dense(), 1e-12).unwrap();

        // The figures `benches/shielded_line_100.cir`'s header and the PR quote.
        assert_eq!(a.pattern().nonzeros(), 1109);
        assert_eq!(dense.stored_nonzeros(), 41409);
        assert_eq!(in_natural.stored_nonzeros(), NATURAL_FILL);
        assert_eq!(ordered.stored_nonzeros(), ORDERED_FILL);
        const { assert!(ORDERED_FILL * 10 < NATURAL_FILL) };

        // And it is the same answer.
        let b: Vec<f64> = (0..n).map(|i| (i as f64 * 0.37).sin()).collect();
        let x = ordered.solve(&b).unwrap();
        let reference = dense.solve(&b).unwrap();
        let scale = reference.iter().fold(0.0f64, |m, v| m.max(v.abs()));
        let worst = x
            .iter()
            .zip(&reference)
            .fold(0.0f64, |m, (a, b)| m.max((a - b).abs()));
        assert!(
            worst <= 1e-9 * scale,
            "differs from the dense solve by {worst}"
        );
        assert!(residual(&a.to_dense(), &x, &b) <= 1e-9 * scale.max(1.0));
    }

    /// L + U in the natural order: the shield is eliminated first and fills the whole lower
    /// right block, so this equals the dense factor's count.
    const NATURAL_FILL: usize = 41409;
    /// L + U in the minimum-degree order: 400 entries of fill over the pattern's 1109.
    const ORDERED_FILL: usize = 1509;

    /// The ordering is computed once per topology: two factorisations of different values on
    /// one pattern read the same held order.
    #[test]
    fn the_ordering_is_computed_once_per_pattern() {
        let a = line();
        let first = a.pattern().ordering().as_ptr();
        let doubled = SparseMatrix::from_values(
            a.pattern().clone(),
            a.values().iter().map(|v| v * 2.0).collect(),
        );
        factor_sparse(&doubled, 1e-12).unwrap();
        assert_eq!(first, doubled.pattern().ordering().as_ptr());
    }

    /// #101's third done-when: the sparsity preference never picks a pivot the threshold
    /// rejects. The diagonal is preferred, but `1e-6` is far below a tenth of the column's
    /// largest, so the other row pivots and the answer stays accurate.
    #[test]
    fn a_tiny_diagonal_is_not_chosen_for_sparsity() {
        let source = "V1 a 0 1\nR1 a b 1\nR2 b 0 1\nR3 b c 1\nR4 c 0 1";
        let system = crate::MnaBuilder::new(Dialect::Ngspice)
            .build_fragment(source)
            .unwrap();
        let (mut a, mut k) = (SparseMatrix::default(), SparseMatrix::default());
        system
            .evaluate_sparse_into(&BTreeMap::new(), &mut a, &mut k)
            .unwrap();
        // Rebuild with a tiny diagonal in column 0 beside a unit entry.
        let pattern = a.pattern().clone();
        let mut values = a.values().to_vec();
        let diagonal = pattern.slot(0, 0).expect("node a's diagonal is stamped");
        values[diagonal] = 1e-6;
        let other = pattern
            .column(0)
            .find(|&(slot, row)| row != 0 && values[slot].abs() >= 1.0)
            .map(|(_, row)| row)
            .expect("column 0 has an off-diagonal unit entry");
        let tiny = SparseMatrix::from_values(pattern.clone(), values);
        let n = pattern.order();
        let natural: Vec<usize> = (0..n).collect();
        let factored = factor_sparse_in_order(&tiny, &natural, 1e-12).unwrap();
        let chosen = factored.pivot_rows()[0];
        assert_ne!(chosen, 0, "the tiny diagonal was the pivot");
        let largest = pattern
            .column(0)
            .map(|(slot, _)| tiny.values()[slot].abs())
            .fold(0.0, f64::max);
        assert!(tiny.get(chosen, 0).abs() >= PIVOT_THRESHOLD * largest);
        assert!(tiny.get(other, 0).abs() >= 1.0);

        let b: Vec<f64> = (0..n).map(|i| 1.0 + i as f64).collect();
        let x = factored.solve(&b).unwrap();
        assert!(residual(&tiny.to_dense(), &x, &b) < 1e-12);
    }

    /// A column whose every candidate is within the tolerance is refused, as by the dense
    /// factor, and named in the system's own numbering.
    #[test]
    fn a_column_with_no_safe_pivot_is_singular() {
        let a = line();
        let pattern = a.pattern().clone();
        let mut values = a.values().to_vec();
        let column = 7;
        for (slot, _) in pattern.column(column) {
            values[slot] = 1e-15;
        }
        let small = SparseMatrix::from_values(pattern, values);
        let err = factor_sparse(&small, 1e-12).unwrap_err();
        assert!(
            matches!(err, FactorError::Singular { .. }),
            "expected Singular, got {err:?}"
        );
    }

    #[test]
    fn a_non_finite_candidate_is_refused() {
        let a = line();
        let pattern = a.pattern().clone();
        let mut values = a.values().to_vec();
        // An earlier step can carry the infinity into another row of column 3 before that
        // column is reached, so the column is what is pinned, not the row.
        let (slot, _) = pattern.column(3).next().unwrap();
        values[slot] = f64::INFINITY;
        let bad = SparseMatrix::from_values(pattern, values);
        let natural: Vec<usize> = (0..bad.pattern().order()).collect();
        assert!(matches!(
            factor_sparse_in_order(&bad, &natural, 1e-12).unwrap_err(),
            FactorError::NonFinite { column: 3, .. }
        ));
    }

    /// Small decks with voltage sources (zero diagonals) and inductors solve as the dense
    /// factor does.
    #[test]
    fn small_decks_agree_with_the_dense_factor() {
        let decks = [
            "V1 in 0 12\nR1 in out 100\nC1 out 0 1u\nR2 out 0 1k",
            "V1 in 0 5\nL1 in mid 1m\nR1 mid out 10\nC1 out 0 10u\nR2 out 0 50",
            "V1 a 0 1\nV2 b 0 2\nR1 a c 1\nR2 b c 2\nR3 c 0 3\nE1 d 0 c 0 4\nR4 d 0 1",
        ];
        for deck in decks {
            let system = crate::MnaBuilder::new(Dialect::Ngspice)
                .build_fragment(deck)
                .unwrap();
            let a = step_matrix(&system, 1e-6);
            let n = a.pattern().order();
            let b: Vec<f64> = (0..n).map(|i| (i as f64 + 1.0).recip()).collect();
            let x = factor_sparse(&a, 1e-12).unwrap().solve(&b).unwrap();
            let reference = factor(&a.to_dense(), 1e-12).unwrap().solve(&b).unwrap();
            for (s, d) in x.iter().zip(&reference) {
                assert!(
                    (s - d).abs() <= 1e-12 * d.abs().max(1.0),
                    "{deck}: {s} vs {d}"
                );
            }
        }
    }
}
