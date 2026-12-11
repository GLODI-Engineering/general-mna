//! A compressed-sparse-column numeric matrix that assembly writes into directly (#100), the
//! first piece of the sparse-solver series (#83).
//!
//! # What this is, and what it is not yet
//!
//! A representation and an assembly into it. [`factor_step`](crate::factor_step) is the door
//! from it to a factor: dense below [`SPARSE_CROSSOVER_ORDER`](crate::SPARSE_CROSSOVER_ORDER),
//! sparse from it (#102). The symbolic half stays dense permanently -- `Matrix<Expression>` is a
//! study tool, and only the numeric path is optimised.
//!
//! # The pattern is the union of `A`'s and `K`'s stamps, built once per system
//!
//! A transient step factors $A + K/\Delta t$, so the two must share one pattern for that sum to
//! be an elementwise operation on their value arrays. The pattern is every cell an element
//! stamped into either matrix -- every cell that is not the `+0.0` the builder fills with, which
//! is exactly the set the dense evaluation already steps over (#81) -- and it is a function of
//! the system alone. So it is built once per system and shared by `Arc`, and
//! [`MnaSystem::evaluate_sparse_into`] rebuilds it only when handed a different system or an
//! edited one, by the identity and edit count `EvaluationCache` already validates against (#118).
//! `general-simulator#193` removed exactly this class of per-fold rebuild from the consumer.
//!
//! # Why column-compressed
//!
//! An LU that pivots by column, which is what #101 builds, walks a column at a time. Within a
//! column the row indices are ascending, so a lookup is a binary search over the few entries
//! one column holds.

use std::collections::BTreeMap;
use std::sync::{Arc, OnceLock};

use crate::{EvaluationError, Matrix, MnaSystem};

/// Where the stamped cells of a system's `A` and `K` are: compressed sparse column.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct SparsePattern {
    order: usize,
    /// `column_starts[c]..column_starts[c + 1]` are column `c`'s slots. `order + 1` entries.
    column_starts: Vec<usize>,
    /// Each slot's row, ascending within a column.
    rows: Vec<usize>,
    /// The identity and edit count of the system this was built from.
    system: (u64, u64),
    /// The fill-reducing column order, computed on first use and then shared by every matrix on
    /// this pattern -- once per topology (#101). See [`SparsePattern::ordering`].
    ordering: OnceLock<Vec<usize>>,
}

impl SparsePattern {
    /// The union of the cells `system`'s `A` and `K` stamp, in compressed sparse columns.
    pub fn of(system: &MnaSystem) -> Arc<SparsePattern> {
        let order = system.order();
        let mut column_starts = Vec::with_capacity(order + 1);
        let mut rows = Vec::new();
        column_starts.push(0);
        for column in 0..order {
            for row in 0..order {
                if is_stamped(&system.a[(row, column)]) || is_stamped(&system.k[(row, column)]) {
                    rows.push(row);
                }
            }
            column_starts.push(rows.len());
        }
        Arc::new(SparsePattern {
            order,
            column_starts,
            rows,
            system: system.identity(),
            ordering: OnceLock::new(),
        })
    }

    /// The order of the square matrices this pattern describes.
    pub fn order(&self) -> usize {
        self.order
    }

    /// How many cells the pattern holds.
    pub fn nonzeros(&self) -> usize {
        self.rows.len()
    }

    /// `column`'s slots: their positions in a value array, and their rows.
    pub fn column(&self, column: usize) -> impl Iterator<Item = (usize, usize)> + '_ {
        let range = self.column_starts[column]..self.column_starts[column + 1];
        range.clone().zip(self.rows[range].iter().copied())
    }

    /// The slot of `(row, column)`, or `None` when the pattern does not hold that cell.
    pub fn slot(&self, row: usize, column: usize) -> Option<usize> {
        let start = self.column_starts[column];
        let end = self.column_starts[column + 1];
        self.rows[start..end]
            .binary_search(&row)
            .ok()
            .map(|offset| start + offset)
    }

    /// The column elimination order [`factor_sparse`](crate::factor_sparse) uses: minimum
    /// degree on the pattern of $A + A^T$, computed on the first call and held, so it is paid
    /// once per topology however many times the values are refactored (#101).
    pub fn ordering(&self) -> &[usize] {
        self.ordering
            .get_or_init(|| crate::sparse_factor::minimum_degree(self))
    }

    /// Whether this was built from `system`, unedited since.
    pub fn is_for(&self, system: &MnaSystem) -> bool {
        self.system == system.identity()
    }
}

/// A numeric matrix on a [`SparsePattern`]: one value per slot.
#[derive(Debug, Clone, PartialEq)]
pub struct SparseMatrix {
    pattern: Arc<SparsePattern>,
    values: Vec<f64>,
}

impl SparseMatrix {
    /// A matrix of zeros on `pattern`.
    pub fn zeros(pattern: Arc<SparsePattern>) -> SparseMatrix {
        let values = vec![0.0; pattern.nonzeros()];
        SparseMatrix { pattern, values }
    }

    /// A matrix on `pattern` holding `values`, one per slot.
    ///
    /// # Panics
    ///
    /// When `values` does not hold exactly one value per slot.
    pub fn from_values(pattern: Arc<SparsePattern>, values: Vec<f64>) -> SparseMatrix {
        assert_eq!(
            values.len(),
            pattern.nonzeros(),
            "one value per slot of the pattern"
        );
        SparseMatrix { pattern, values }
    }

    /// The cells of `dense` that `pattern` holds, one per slot.
    ///
    /// For a caller that holds `A` and `K` dense already, evaluated once and cached, and
    /// wants the step matrix sparse without evaluating anything again: an `O(nnz)` read.
    ///
    /// # Panics
    ///
    /// When `dense` is not square of the pattern's order.
    pub fn gather(pattern: Arc<SparsePattern>, dense: &Matrix<f64>) -> SparseMatrix {
        let n = pattern.order;
        assert!(
            dense.rows() == n && dense.cols() == n,
            "the dense matrix is not of the pattern's order"
        );
        let cells = dense.as_slice();
        let mut values = vec![0.0; pattern.nonzeros()];
        for column in 0..n {
            for (slot, row) in pattern.column(column) {
                values[slot] = cells[row * n + column];
            }
        }
        SparseMatrix { pattern, values }
    }

    /// `f(a, k)` slot by slot, for two matrices on one pattern: the step matrices of every
    /// integration scheme (`a + k / dt`, `a / 2.0 + k / dt`) without the caller touching slots.
    ///
    /// # Panics
    ///
    /// When `a` and `k` are not on one pattern.
    pub fn zip_with(
        a: &SparseMatrix,
        k: &SparseMatrix,
        f: impl Fn(f64, f64) -> f64,
    ) -> SparseMatrix {
        assert!(
            Arc::ptr_eq(&a.pattern, &k.pattern),
            "the two matrices must share one pattern"
        );
        SparseMatrix {
            pattern: Arc::clone(&a.pattern),
            values: a
                .values
                .iter()
                .zip(&k.values)
                .map(|(a, k)| f(*a, *k))
                .collect(),
        }
    }

    /// $y = M x$.
    ///
    /// Summed column by column, so each row's terms are added in a different order from a
    /// dense row-by-row product and the last bits can differ (GOTCHA-003).
    ///
    /// # Panics
    ///
    /// When `x` is not of the pattern's order.
    pub fn mul_vec(&self, x: &[f64]) -> Vec<f64> {
        let n = self.pattern.order;
        assert_eq!(x.len(), n, "x is not of the pattern's order");
        let mut y = vec![0.0; n];
        for (column, &x) in x.iter().enumerate() {
            for (slot, row) in self.pattern.column(column) {
                y[row] += self.values[slot] * x;
            }
        }
        y
    }

    /// The step matrix $A + K/\Delta t$ a transient step factors, slot by slot.
    ///
    /// Each value is `a + k / dt`, the same expression in the same order as the dense step
    /// matrix, so [`to_dense`](Self::to_dense) of the result is that matrix bit for bit.
    ///
    /// # Panics
    ///
    /// When `a` and `k` are not on one pattern, as [`MnaSystem::evaluate_sparse_into`] leaves
    /// them.
    pub fn step(a: &SparseMatrix, k: &SparseMatrix, dt: f64) -> SparseMatrix {
        assert!(
            Arc::ptr_eq(&a.pattern, &k.pattern),
            "A and K must share one pattern"
        );
        let values = a
            .values
            .iter()
            .zip(&k.values)
            .map(|(a, k)| a + k / dt)
            .collect();
        SparseMatrix {
            pattern: Arc::clone(&a.pattern),
            values,
        }
    }

    /// The pattern, shared with every matrix assembled against the same system.
    pub fn pattern(&self) -> &Arc<SparsePattern> {
        &self.pattern
    }

    /// One value per slot of [`pattern`](Self::pattern).
    pub fn values(&self) -> &[f64] {
        &self.values
    }

    /// The value at `(row, column)`: `0.0` for a cell the pattern does not hold.
    pub fn get(&self, row: usize, column: usize) -> f64 {
        self.pattern
            .slot(row, column)
            .map_or(0.0, |slot| self.values[slot])
    }

    /// The same matrix, dense. For tests and for a caller below the crossover.
    pub fn to_dense(&self) -> Matrix<f64> {
        let n = self.pattern.order;
        let mut dense = Matrix::filled(n, n, 0.0);
        for column in 0..n {
            for (slot, row) in self.pattern.column(column) {
                dense[(row, column)] = self.values[slot];
            }
        }
        dense
    }
}

impl Default for SparseMatrix {
    /// An empty matrix on an empty pattern, to be replaced by the first assembly.
    fn default() -> Self {
        SparseMatrix {
            pattern: Arc::new(SparsePattern {
                order: 0,
                column_starts: vec![0],
                rows: Vec::new(),
                system: (u64::MAX, u64::MAX),
                ordering: OnceLock::new(),
            }),
            values: Vec::new(),
        }
    }
}

impl MnaSystem {
    /// `A` and `K` evaluated straight into `a` and `k` (#100), with no dense matrix in between.
    ///
    /// The two share one [`SparsePattern`]. When `a` and `k` are already on this system's
    /// pattern -- every call after the first, until the system changes -- it is reused and only
    /// the values are written; otherwise both are replaced by matrices on a freshly built one.
    ///
    /// Each slot holds exactly what [`evaluate`](Self::evaluate) writes into that cell, bit for
    /// bit, and every cell outside the pattern is one `evaluate` leaves at `+0.0`.
    pub fn evaluate_sparse_into(
        &self,
        values: &BTreeMap<String, f64>,
        a: &mut SparseMatrix,
        k: &mut SparseMatrix,
    ) -> Result<(), EvaluationError> {
        if !a.pattern.is_for(self) || !Arc::ptr_eq(&a.pattern, &k.pattern) {
            let pattern = SparsePattern::of(self);
            *a = SparseMatrix::zeros(Arc::clone(&pattern));
            *k = SparseMatrix::zeros(pattern);
        }
        let environment = self.environment(values);
        let explain = |error| self.explain(error, values);
        let pattern = Arc::clone(&a.pattern);
        for column in 0..pattern.order() {
            for (slot, row) in pattern.column(column) {
                a.values[slot] =
                    evaluate_cell(&self.a[(row, column)], &environment).map_err(explain)?;
                k.values[slot] =
                    evaluate_cell(&self.k[(row, column)], &environment).map_err(explain)?;
            }
        }
        Ok(())
    }
}

/// Whether an element stamped this cell: anything but the `+0.0` the builder fills with, the
/// same test the dense evaluation uses to step over a cell (#81).
fn is_stamped(expression: &crate::Expression) -> bool {
    !matches!(expression, crate::Expression::Constant(value) if value.to_bits() == 0.0f64.to_bits())
}

/// A slot's value: the cell's own evaluation, or the `+0.0` the dense path leaves in a cell
/// only the other matrix stamped.
fn evaluate_cell(
    expression: &crate::Expression,
    environment: &BTreeMap<String, f64>,
) -> Result<f64, EvaluationError> {
    if is_stamped(expression) {
        expression.evaluate(environment)
    } else {
        Ok(0.0)
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::{build_system, MnaBuilder};
    use general_spice_core::Dialect;

    fn system(source: &str) -> MnaSystem {
        MnaBuilder::new(Dialect::Ngspice)
            .build_fragment(source)
            .unwrap()
    }

    fn values(pairs: &[(&str, f64)]) -> BTreeMap<String, f64> {
        pairs.iter().map(|(n, v)| ((*n).to_string(), *v)).collect()
    }

    fn bits(m: &Matrix<f64>) -> Vec<u64> {
        m.iter().map(|v| v.to_bits()).collect()
    }

    /// #100's third done-when: the pattern is exactly the cells the dense path stamps, and every
    /// value is the dense evaluation's, bit for bit -- on the deck the series measures against.
    #[test]
    fn the_sparse_assembly_is_the_dense_one_entry_for_entry() {
        let source = std::fs::read_to_string("benches/shielded_line_100.cir").unwrap();
        let system = build_system(&source, Dialect::Ngspice).unwrap().mna;
        let dense = system.evaluate(&BTreeMap::new()).unwrap();
        let (mut a, mut k) = (SparseMatrix::default(), SparseMatrix::default());
        system
            .evaluate_sparse_into(&BTreeMap::new(), &mut a, &mut k)
            .unwrap();
        assert_eq!(bits(&a.to_dense()), bits(&dense.a));
        assert_eq!(bits(&k.to_dense()), bits(&dense.k));

        let n = system.order();
        for row in 0..n {
            for column in 0..n {
                let stamped =
                    is_stamped(&system.a[(row, column)]) || is_stamped(&system.k[(row, column)]);
                assert_eq!(
                    a.pattern().slot(row, column).is_some(),
                    stamped,
                    "({row}, {column})"
                );
            }
        }
        // `benches/shielded_line_100.cir`'s header: 1109 nonzeros in A + K/dt, all stamped.
        assert_eq!(a.pattern().nonzeros(), 1109);
    }

    /// The structure is built once per system (#100's second done-when): a second assembly,
    /// with different values, keeps the same pattern object and writes only the values.
    #[test]
    fn the_pattern_is_built_once_per_system() {
        let system =
            system(".param RLOAD=2k\nV1 in 0 12\nR1 in out 100\nR2 out 0 rload\nC1 out 0 1u");
        let (mut a, mut k) = (SparseMatrix::default(), SparseMatrix::default());
        system
            .evaluate_sparse_into(&values(&[]), &mut a, &mut k)
            .unwrap();
        let pattern = Arc::clone(a.pattern());
        assert!(
            Arc::ptr_eq(&pattern, k.pattern()),
            "A and K share one pattern"
        );

        system
            .evaluate_sparse_into(&values(&[("rload", 47.0)]), &mut a, &mut k)
            .unwrap();
        assert!(
            Arc::ptr_eq(&pattern, a.pattern()),
            "rebuilt for a value change"
        );
        let dense = system.evaluate(&values(&[("rload", 47.0)])).unwrap();
        assert_eq!(
            bits(&a.to_dense()),
            bits(&dense.a),
            "the values moved with rload"
        );
    }

    /// A different system, or an edited one, gets its own pattern: a held one is never applied
    /// to a matrix it does not describe.
    #[test]
    fn another_system_or_an_edit_rebuilds_the_pattern() {
        let first = system("V1 in 0 12\nR1 in out 100\nC1 out 0 1u");
        let second = system("V1 in 0 12\nR1 in out 100\nR2 out 0 1k");
        let (mut a, mut k) = (SparseMatrix::default(), SparseMatrix::default());
        first
            .evaluate_sparse_into(&values(&[]), &mut a, &mut k)
            .unwrap();
        let held = Arc::clone(a.pattern());

        second
            .evaluate_sparse_into(&values(&[]), &mut a, &mut k)
            .unwrap();
        assert!(!Arc::ptr_eq(&held, a.pattern()));
        assert_eq!(
            bits(&a.to_dense()),
            bits(&second.evaluate(&values(&[])).unwrap().a)
        );

        let mut edited = second.clone();
        edited.a_mut()[(0, 2)] = crate::Expression::Constant(3.0);
        edited
            .evaluate_sparse_into(&values(&[]), &mut a, &mut k)
            .unwrap();
        assert_eq!(a.get(0, 2), 3.0);
        assert_eq!(
            bits(&a.to_dense()),
            bits(&edited.evaluate(&values(&[])).unwrap().a)
        );
    }

    /// `gather`, `zip_with` and `mul_vec` against the dense matrices they stand for.
    #[test]
    fn gather_zip_and_multiply_agree_with_the_dense_matrices() {
        let source = std::fs::read_to_string("benches/shielded_line_100.cir").unwrap();
        let system = build_system(&source, Dialect::Ngspice).unwrap().mna;
        let dense = system.evaluate(&BTreeMap::new()).unwrap();
        let pattern = SparsePattern::of(&system);
        let a = SparseMatrix::gather(Arc::clone(&pattern), &dense.a);
        let k = SparseMatrix::gather(Arc::clone(&pattern), &dense.k);
        // The same bits as assembling straight into the pattern.
        let (mut a2, mut k2) = (SparseMatrix::default(), SparseMatrix::default());
        system
            .evaluate_sparse_into(&BTreeMap::new(), &mut a2, &mut k2)
            .unwrap();
        assert_eq!(a.values(), a2.values());
        assert_eq!(k.values(), k2.values());
        // `zip_with` is the dense expression, cell for cell.
        let dt = 1e-9;
        let trap = SparseMatrix::zip_with(&a, &k, |a, k| a / 2.0 + k / dt);
        let n = system.order();
        for row in 0..n {
            for column in 0..n {
                let expected = dense.a[(row, column)] / 2.0 + dense.k[(row, column)] / dt;
                assert_eq!(trap.get(row, column).to_bits(), expected.to_bits());
            }
        }
        // `mul_vec` against the dense product, to rounding.
        let x: Vec<f64> = (0..n).map(|i| (i as f64 * 0.3).sin()).collect();
        let y = trap.mul_vec(&x);
        for (row, &got) in y.iter().enumerate() {
            let expected: f64 = (0..n).map(|c| trap.get(row, c) * x[c]).sum();
            assert!((got - expected).abs() <= 1e-9 * expected.abs().max(1.0));
        }
    }

    /// A cell only `K` stamps holds `+0.0` in `A`'s values, as the dense path leaves it.
    #[test]
    fn a_cell_only_one_matrix_stamps_is_positive_zero_in_the_other() {
        let system = system("V1 in 0 12\nR1 in out 100\nC1 out 0 1u");
        let (mut a, mut k) = (SparseMatrix::default(), SparseMatrix::default());
        system
            .evaluate_sparse_into(&values(&[]), &mut a, &mut k)
            .unwrap();
        let out = system
            .unknowns()
            .iter()
            .position(|u| u == "V(out)")
            .unwrap();
        assert!(k.get(out, out) != 0.0);
        assert_eq!(a.get(out, out).to_bits(), (100f64.recip()).to_bits());
        let only_k = (0..system.order())
            .flat_map(|r| (0..system.order()).map(move |c| (r, c)))
            .find(|&(r, c)| !is_stamped(&system.a[(r, c)]) && is_stamped(&system.k[(r, c)]));
        if let Some((r, c)) = only_k {
            assert_eq!(a.get(r, c).to_bits(), 0.0f64.to_bits());
        }
    }
}
