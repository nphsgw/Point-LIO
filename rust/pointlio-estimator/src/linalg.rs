//! Fixed-size 6x6 PartialPivLU inverse matching Eigen 3.3.7's `unblocked_lu`
//! (`size = 6 <= 16`) and column-oriented triangular solve, plus matrix products
//! used by S6 IMU update. Ascending summation order, no FMA (`mul_add` forbidden).

use std::array::from_fn;

pub type Vec6 = [f64; 6];
pub type Mat6 = [[f64; 6]; 6];
pub type Mat30x6 = [[f64; 6]; 30];
pub type Mat6x30 = [[f64; 30]; 6];

/// Compute `A^{-1}` for a 6x6 matrix matching Eigen 3.3.7 `Matrix<double, 6, 6>::inverse()`
/// (`PartialPivLU::unblocked_lu` followed by `solve(I_6)`).
/// Singular matrices produce non-finite entries as in Eigen 3.3.7.
pub fn inverse6(a: &Mat6) -> Mat6 {
    let mut lu = *a;
    let mut row_transpositions = [0usize; 6];

    for k in 0..6 {
        let mut pivot_row = k;
        let mut biggest = lu[k][k].abs();
        for (r, row) in lu.iter().enumerate().skip(k + 1) {
            let score = row[k].abs();
            if score > biggest {
                biggest = score;
                pivot_row = r;
            }
        }
        row_transpositions[k] = pivot_row;

        if biggest != 0.0 {
            if k != pivot_row {
                lu.swap(k, pivot_row);
            }
            let diag = lu[k][k];
            for row in lu.iter_mut().skip(k + 1) {
                row[k] /= diag;
            }
        }

        if k < 5 {
            let (head, tail) = lu.split_at_mut(k + 1);
            let pivot_row = &head[k];
            for row in tail {
                let factor = row[k];
                for (dst_cell, &top) in row.iter_mut().zip(pivot_row.iter()).skip(k + 1) {
                    *dst_cell -= factor * top;
                }
            }
        }
    }

    let mut dst: Mat6 = from_fn(|r| from_fn(|c| if r == c { 1.0 } else { 0.0 }));
    for (k, &pivot_row) in row_transpositions.iter().enumerate() {
        if k != pivot_row {
            dst.swap(k, pivot_row);
        }
    }

    // Forward substitution with UnitLower L, then backward substitution with Upper U.
    #[allow(clippy::needless_range_loop)]
    for j in 0..6 {
        for i in 0..6 {
            let x = dst[i][j];
            for r in (i + 1)..6 {
                dst[r][j] -= lu[r][i] * x;
            }
        }
        for i in (0..6).rev() {
            dst[i][j] /= lu[i][i];
            let x = dst[i][j];
            for r in 0..i {
                dst[r][j] -= lu[r][i] * x;
            }
        }
    }

    dst
}

/// Multiply a 30x6 matrix by a 6x6 matrix in ascending `k` order (no FMA).
pub fn mul_30x6_6x6(a: &Mat30x6, b: &Mat6) -> Mat30x6 {
    from_fn(|r| {
        from_fn(|c| {
            let mut sum = a[r][0] * b[0][c];
            for k in 1..6 {
                sum += a[r][k] * b[k][c];
            }
            sum
        })
    })
}

/// Multiply a 30x6 matrix by a 6-element vector in ascending `k` order (no FMA).
pub fn mul_30x6_vec6(a: &Mat30x6, v: &Vec6) -> [f64; 30] {
    from_fn(|r| {
        let mut sum = a[r][0] * v[0];
        for k in 1..6 {
            sum += a[r][k] * v[k];
        }
        sum
    })
}

/// Multiply a 30x6 matrix by a 6x30 matrix in ascending `k` order (no FMA).
pub fn mul_30x6_6x30(a: &Mat30x6, b: &Mat6x30) -> [[f64; 30]; 30] {
    from_fn(|r| {
        from_fn(|c| {
            let mut sum = a[r][0] * b[0][c];
            for k in 1..6 {
                sum += a[r][k] * b[k][c];
            }
            sum
        })
    })
}
