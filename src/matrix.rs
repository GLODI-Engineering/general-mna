use std::fmt;
use std::ops::{Index, IndexMut};

/// A compact row-major dense matrix.
#[derive(Debug, Clone, PartialEq)]
pub struct Matrix<T> {
    rows: usize,
    cols: usize,
    data: Vec<T>,
}

impl<T: Clone> Matrix<T> {
    /// Creates a matrix filled with `value`.
    pub fn filled(rows: usize, cols: usize, value: T) -> Self {
        Self {
            rows,
            cols,
            data: vec![value; rows * cols],
        }
    }
}

impl<T> Matrix<T> {
    /// Creates a matrix from row-major data.
    pub fn from_vec(rows: usize, cols: usize, data: Vec<T>) -> Result<Self, MatrixShapeError> {
        if data.len() != rows * cols {
            return Err(MatrixShapeError {
                rows,
                cols,
                actual: data.len(),
            });
        }
        Ok(Self { rows, cols, data })
    }

    /// Returns the number of rows.
    pub fn rows(&self) -> usize {
        self.rows
    }

    /// Returns the number of columns.
    pub fn cols(&self) -> usize {
        self.cols
    }

    /// Returns the row-major values.
    pub fn as_slice(&self) -> &[T] {
        &self.data
    }

    /// The backing storage, row-major, for writing.
    ///
    /// The companion to [`as_slice`](Self::as_slice), and there for the same reason: `Index`
    /// asserts both subscripts on every access, so an elementwise pass written with `[(row,
    /// col)]` pays a pair of comparisons and a branch per element and cannot vectorise. A
    /// caller walking every entry -- `a + k/dt` over the whole matrix, once per timestep --
    /// wants the flat slice. Row `r`, column `c` is at `r * cols() + c`.
    pub fn as_mut_slice(&mut self) -> &mut [T] {
        &mut self.data
    }

    /// Returns an iterator over the values.
    pub fn iter(&self) -> impl Iterator<Item = &T> {
        self.data.iter()
    }

    /// Maps every value while preserving the shape.
    pub fn map<U, F>(&self, f: F) -> Matrix<U>
    where
        F: FnMut(&T) -> U,
    {
        Matrix {
            rows: self.rows,
            cols: self.cols,
            data: self.data.iter().map(f).collect(),
        }
    }
}

impl<T> Index<(usize, usize)> for Matrix<T> {
    type Output = T;

    fn index(&self, (row, col): (usize, usize)) -> &Self::Output {
        assert!(
            row < self.rows && col < self.cols,
            "matrix index out of bounds"
        );
        &self.data[row * self.cols + col]
    }
}

impl<T> IndexMut<(usize, usize)> for Matrix<T> {
    fn index_mut(&mut self, (row, col): (usize, usize)) -> &mut Self::Output {
        assert!(
            row < self.rows && col < self.cols,
            "matrix index out of bounds"
        );
        &mut self.data[row * self.cols + col]
    }
}

/// Error returned when row-major data has the wrong length.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct MatrixShapeError {
    rows: usize,
    cols: usize,
    actual: usize,
}

impl fmt::Display for MatrixShapeError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        write!(
            f,
            "a {}x{} matrix needs {} values, received {}",
            self.rows,
            self.cols,
            self.rows * self.cols,
            self.actual
        )
    }
}

impl std::error::Error for MatrixShapeError {}

#[cfg(test)]
mod slice_access {
    use super::Matrix;

    #[test]
    fn the_flat_slice_and_the_subscripts_address_the_same_entry() {
        // The whole point of as_mut_slice is that a caller may write through it instead of
        // through Index. If the two disagreed about where (row, col) lives -- a column-major
        // slice against a row-major Index, say -- every elementwise pass written the fast way
        // would silently transpose its matrix. Row-major is `row * cols + col`; this is that
        // contract, tested on a non-square matrix so a transposition cannot pass by symmetry.
        let mut m = Matrix::filled(2, 3, 0.0);
        for row in 0..2 {
            for col in 0..3 {
                m[(row, col)] = (row * 3 + col) as f64;
            }
        }
        assert_eq!(m.as_slice(), &[0.0, 1.0, 2.0, 3.0, 4.0, 5.0]);

        // Writing through the slice must be visible through the subscripts, at the same place.
        for (index, slot) in m.as_mut_slice().iter_mut().enumerate() {
            *slot = 100.0 + index as f64;
        }
        for row in 0..2 {
            for col in 0..3 {
                assert_eq!(
                    m[(row, col)],
                    100.0 + (row * 3 + col) as f64,
                    "({row}, {col}) disagrees between the slice and the subscripts"
                );
            }
        }
    }
}
