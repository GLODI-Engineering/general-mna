//! An LU factorisation a caller can **keep**.
//!
//! [`numeric::solve`](crate::numeric) answers one system and throws the elimination away. That
//! is the right shape for a one-off, and the wrong shape for a transient run: there, the
//! conductance matrix is constant while only the right-hand side changes, so the same
//! elimination is performed again on every step of the simulation.
//!
//! Why it is the same matrix is worth stating, because it is the whole reason this module
//! exists. Each energy-storage element is replaced by a companion model — a conductance in
//! parallel with a current source. Backward Euler on an inductor gives
//!
//! ```text
//! i[k+1] = (h/L)·v[k+1] + i[k]
//!          └ conductance ┘ └ source ┘
//! ```
//!
//! and the conductance is built from the component value and the timestep, both constants, while
//! the history `i[k]` is different every step. Stamped into nodal analysis the conductances land
//! in the matrix and the histories land in the right-hand side: **the matrix does not know what
//! time it is.**
//!
//! Gaussian elimination costs about `n³/3`, and every pivot, multiplier and row operation it
//! performs is determined by the matrix alone — the right-hand side only goes along for the
//! ride. Recorded as `L` and `U`, a later right-hand side costs two triangular sweeps, about
//! `n²`. So the trade is `n³/3` once and `n²` per solve thereafter, a ratio of `n/3`.
//!
//! # Why Gauss-Jordan cannot be made to do this
//!
//! The incumbent eliminates *above* the pivot as well as below, which is what lets it read the
//! answer straight out of the augmented column. It is also what leaves no `L` behind: the
//! multipliers are applied and discarded. The work is not hidden, it is not done in a reusable
//! form — so this is a different elimination, not a refactoring of that one.
//!
//! # What this is not
//!
//! Dense, and deliberately so. No sparsity, no fill-reducing ordering: the same arithmetic as
//! before, arranged so the expensive part happens once. Sparsity is a larger decision and should
//! be measured against this rather than bundled with it.

use crate::matrix::Matrix;

/// Why a matrix could not be factored.
#[derive(Debug, Clone, PartialEq, Eq)]
pub enum FactorError {
    /// No pivot in this column exceeded the tolerance.
    ///
    /// The column index is the one the incumbent `solve` reports, so a caller can say which
    /// unknown the singularity localises to rather than only that the system is singular.
    Singular {
        /// The column no usable pivot was found in.
        column: usize,
    },
    /// A candidate in this column's pivot search was `NaN` or infinite.
    ///
    /// Refused rather than ranked (#110). `f64::total_cmp` orders `NaN` above infinity, so a
    /// magnitude search would *choose* it, and a `NaN` pivot passes every `<= tolerance` test
    /// because each comparison against `NaN` is false: the factorisation would complete and
    /// every substitution would return `NaN`. An infinite candidate always wins the search too,
    /// and dividing by it gives multipliers of exactly zero. The usual source is a closed ideal
    /// switch stamped as the admittance $1/R_{on}$ at $R_{on} = 0$.
    NonFinite {
        /// The column whose pivot search met the candidate.
        column: usize,
        /// The row of the working matrix (after any earlier row swaps) the candidate sat in.
        row: usize,
    },
    /// The matrix was not square, so there is nothing to factor.
    NotSquare {
        /// The matrix's row count.
        rows: usize,
        /// Its column count, which differs from the row count.
        cols: usize,
    },
}

impl std::fmt::Display for FactorError {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        match self {
            FactorError::Singular { column } => write!(
                f,
                "no usable pivot in column {column}: the system is singular at that unknown"
            ),
            FactorError::NonFinite { column, row } => write!(
                f,
                "a non-finite entry (NaN or infinity) at row {row} of column {column} was a pivot \
                 candidate: an infinite admittance, such as a zero on-resistance, reaches the \
                 matrix as one"
            ),
            FactorError::NotSquare { rows, cols } => {
                write!(
                    f,
                    "a {rows}x{cols} matrix is not square, so it cannot be factored"
                )
            }
        }
    }
}

impl std::error::Error for FactorError {}

/// `P·A = L·U`, kept so that later right-hand sides cost `O(n²)` instead of `O(n³)`.
///
/// `L` is unit-lower-triangular and its diagonal is implied rather than stored, so both factors
/// live in one `n × n` matrix: strictly below the diagonal is `L`, on and above is `U`.
#[derive(Debug, Clone, PartialEq)]
pub struct Factored {
    lu: Matrix<f64>,
    /// Row `i` of the factored matrix is row `permutation[i]` of the original.
    permutation: Vec<usize>,
}

impl Factored {
    /// The order of the system this factorisation came from.
    pub fn order(&self) -> usize {
        self.permutation.len()
    }

    /// The row permutation partial pivoting chose, outermost first.
    ///
    /// Exposed because a caller checking this factorisation against a freshly assembled matrix
    /// needs it: the factors alone do not say which rows they came from.
    pub fn permutation(&self) -> &[usize] {
        &self.permutation
    }

    /// How many entries of `L` and `U` are stored as nonzero, `L`'s implied unit diagonal not
    /// counted: the fill this factorisation produced plus the original entries it kept.
    ///
    /// A measurement for the sparse-solver series (#83, #103): the governing cost of a sparse LU
    /// is this count, and comparing it with the matrix's own nonzeros is how fill-in is counted
    /// rather than asserted.
    pub fn stored_nonzeros(&self) -> usize {
        self.lu.iter().filter(|value| **value != 0.0).count()
    }

    /// Solves `A·x = b` for one right-hand side, by substitution alone.
    ///
    /// `None` when `b`'s length is not the order of the system. No elimination happens here —
    /// that is the point of the type.
    pub fn solve(&self, b: &[f64]) -> Option<Vec<f64>> {
        let mut x = vec![0.0; self.order()];
        self.solve_into(b, &mut x)?;
        Some(x)
    }

    /// Solves `A·x = b` into a caller-owned buffer, allocating nothing.
    ///
    /// `solve` allocates its answer, which is the wrong shape for a caller that solves many
    /// right-hand sides against one factorisation inside a loop that runs every timestep:
    /// `general-simulator`'s fold does `d + 1` of them per step, so at 200,000 steps and a dozen
    /// devices that is some millions of allocations whose contents are read once and dropped.
    /// This form lets such a caller hoist one buffer out of the loop.
    ///
    /// Returns `None`, touching nothing, unless both slices have this factorisation's order.
    pub fn solve_into(&self, b: &[f64], x: &mut [f64]) -> Option<()> {
        let n = self.order();
        if b.len() != n || x.len() != n {
            return None;
        }
        // Both sweeps walk one row of `lu` against one prefix (or suffix) of `x`, which is a dot
        // product of two contiguous slices. Taking them *as* slices matters more than it looks:
        // `Matrix`'s `Index` asserts both subscripts on every access, so the indexed form pays a
        // pair of comparisons and a branch per multiply-add and cannot vectorise. Zipping the
        // slices removes the bounds check from the inner loop entirely -- the slicing above
        // proves the range once -- and this is the innermost loop of the whole simulator.
        let lu = self.lu.as_slice();
        // Forward substitution through L, applying the permutation as we read. L's diagonal is
        // all ones and is not stored, so there is no division in this sweep.
        for row in 0..n {
            let lu_row = &lu[row * n..row * n + n];
            let mut sum = b[self.permutation[row]];
            for (coefficient, solved) in lu_row[..row].iter().zip(x[..row].iter()) {
                sum -= coefficient * solved;
            }
            x[row] = sum;
        }
        // Back substitution through U.
        for row in (0..n).rev() {
            let lu_row = &lu[row * n..row * n + n];
            let mut sum = x[row];
            for (coefficient, solved) in lu_row[row + 1..].iter().zip(x[row + 1..].iter()) {
                sum -= coefficient * solved;
            }
            x[row] = sum / lu_row[row];
        }
        Some(())
    }

    /// Solves `A·X = B` for every column of `B`, against this one factorisation.
    ///
    /// The shape `general-simulator`'s `fold_and_solve` needs: one column per piecewise-linear
    /// device plus one for the operating point, all against a matrix it builds once.
    pub fn solve_matrix(&self, rhs: &Matrix<f64>) -> Option<Matrix<f64>> {
        let n = self.order();
        if rhs.rows() != n {
            return None;
        }
        let mut out = Matrix::filled(n, rhs.cols(), 0.0);
        let mut column = vec![0.0; n];
        let mut solved = vec![0.0; n];
        for col in 0..rhs.cols() {
            for row in 0..n {
                column[row] = rhs[(row, col)];
            }
            self.solve_into(&column, &mut solved)?;
            for row in 0..n {
                out[(row, col)] = solved[row];
            }
        }
        Some(out)
    }
}

/// Factors `a` into `P·A = L·U` by Doolittle elimination with partial pivoting.
///
/// `tolerance` is the same guard the incumbent `solve` applies: a pivot whose magnitude does not
/// exceed it is treated as absent, and the column it was sought in is reported.
pub fn factor(a: &Matrix<f64>, tolerance: f64) -> Result<Factored, FactorError> {
    let n = a.rows();
    if a.cols() != n {
        return Err(FactorError::NotSquare {
            rows: n,
            cols: a.cols(),
        });
    }

    let mut lu = a.clone();
    let mut permutation: Vec<usize> = (0..n).collect();

    for pivot_col in 0..n {
        // Partial pivoting on magnitude, the same rule the incumbent uses, so the two agree
        // about which systems are singular. One pass both ranks the candidates and refuses a
        // non-finite one (#110), rather than a check followed by a search. `>=` keeps the
        // *last* of equal magnitudes, which is what the `max_by` this replaced chose, so every
        // finite matrix pivots exactly as before.
        let mut pivot_row = pivot_col;
        let mut largest = f64::NEG_INFINITY;
        for row in pivot_col..n {
            let magnitude = lu[(row, pivot_col)].abs();
            if !magnitude.is_finite() {
                return Err(FactorError::NonFinite {
                    column: pivot_col,
                    row,
                });
            }
            if magnitude >= largest {
                largest = magnitude;
                pivot_row = row;
            }
        }
        if largest <= tolerance {
            return Err(FactorError::Singular { column: pivot_col });
        }
        if pivot_row != pivot_col {
            for col in 0..n {
                let held = lu[(pivot_col, col)];
                lu[(pivot_col, col)] = lu[(pivot_row, col)];
                lu[(pivot_row, col)] = held;
            }
            permutation.swap(pivot_col, pivot_row);
        }

        let pivot = lu[(pivot_col, pivot_col)];
        // Eliminate **below** the pivot only, and keep each multiplier where the entry it
        // annihilated used to be. That stored multiplier is L, and keeping it is the whole
        // difference from the Gauss-Jordan this module exists beside.
        for row in pivot_col + 1..n {
            let multiplier = lu[(row, pivot_col)] / pivot;
            lu[(row, pivot_col)] = multiplier;
            if multiplier == 0.0 {
                continue;
            }
            for col in pivot_col + 1..n {
                let above = lu[(pivot_col, col)];
                lu[(row, col)] -= multiplier * above;
            }
        }
    }

    Ok(Factored { lu, permutation })
}

#[cfg(test)]
mod tests {
    use super::*;

    fn m3() -> Matrix<f64> {
        Matrix::from_vec(3, 3, vec![0.0, 2.0, 1.0, 4.0, 1.0, -1.0, 2.0, -3.0, 5.0]).unwrap()
    }

    #[test]
    fn solve_into_ignores_whatever_was_in_the_buffer() {
        // The point of the reused buffer: a caller hoists it out of a timestep loop, so every
        // call after the first receives the previous answer still in it. The forward sweep reads
        // only entries it wrote in that same sweep -- this is that claim tested rather than
        // argued, because the failure would be a wrong answer on step two of a simulation and
        // nothing at all on step one.
        let factored = factor(&m3(), 1e-12).unwrap();
        let b = [3.0, 4.0, 4.0];

        let clean = factored.solve(&b).unwrap();

        let mut dirty = vec![9.5e7, -1.0 / 3.0, f64::MIN_POSITIVE];
        factored.solve_into(&b, &mut dirty).unwrap();
        assert_eq!(
            clean, dirty,
            "the buffer's previous contents changed the answer"
        );

        let mut reused = vec![0.0; 3];
        factored.solve_into(&b, &mut reused).unwrap();
        let first = reused.clone();
        factored.solve_into(&b, &mut reused).unwrap();
        assert_eq!(
            first, reused,
            "a second solve into the same buffer differed"
        );
    }

    #[test]
    fn solve_into_refuses_a_buffer_of_the_wrong_order() {
        let factored = factor(
            &Matrix::from_vec(2, 2, vec![2.0, 1.0, 1.0, 3.0]).unwrap(),
            1e-12,
        )
        .unwrap();
        let mut too_short = vec![0.0; 1];
        let mut right = vec![0.0; 2];
        assert!(factored.solve_into(&[1.0, 1.0], &mut too_short).is_none());
        assert!(factored.solve_into(&[1.0], &mut right).is_none());
        assert!(factored.solve_into(&[1.0, 1.0], &mut right).is_some());
    }

    #[test]
    fn solve_into_answers_the_system_it_was_given() {
        // Checked by substitution, not against numbers typed into the test.
        let a = m3();
        let factored = factor(&a, 1e-12).unwrap();
        let b = [1.0, -2.0, 0.5];
        let mut x = vec![7.0; 3];
        factored.solve_into(&b, &mut x).unwrap();
        for row in 0..3 {
            let residual: f64 = (0..3).map(|col| a[(row, col)] * x[col]).sum::<f64>() - b[row];
            assert!(residual.abs() < 1e-12, "row {row} residual {residual}");
        }
    }
}
