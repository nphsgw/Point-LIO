//! S6 and S7 PartialPivLU inverse matching Eigen 3.3.7's `unblocked_lu`
//! (small matrices) and column-oriented triangular solve, plus matrix products
//! used by S6 IMU update. Ascending summation order, no FMA (`mul_add` forbidden).

use pointlio_math::linalg::Mat30;
use std::array::from_fn;

pub type Vec6 = [f64; 6];
pub type Mat6 = [[f64; 6]; 6];
pub type Mat30x6 = [[f64; 6]; 30];
pub type Mat6x30 = [[f64; 30]; 6];

/// Compute `A^{-1}` for a 6x6 matrix matching Eigen 3.3.7 `Matrix<double, 6, 6>::inverse()`
/// (`PartialPivLU::unblocked_lu` followed by `solve(I_6)`).
/// Singular matrices produce non-finite entries as in Eigen 3.3.7.
pub fn inverse6(a: &Mat6) -> Mat6 {
    let mut padded = [[0.; 30]; 30];
    for (row, src) in padded.iter_mut().zip(a) {
        row[..6].copy_from_slice(src);
    }
    let result = inverse(padded, 6);
    from_fn(|i| from_fn(|j| result[i][j]))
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

// Eigen 3.3.7 PartialPivLU::blocked_lu, restricted to 1..=30.
// Apply pivots to all columns and to the identity as they are selected.
#[allow(clippy::needless_range_loop)]
pub(crate) fn inverse(mut lu: Mat30, n: usize) -> Mat30 {
    let mut rhs = from_fn(|i| from_fn(|j| f64::from(i == j)));
    let width = if n <= 16 { n } else { 8 };
    for start in (0..n).step_by(width) {
        let end = (start + width).min(n);
        for k in start..end {
            let mut pivot = k;
            for i in k + 1..n {
                if lu[i][k].abs() > lu[pivot][k].abs() {
                    pivot = i;
                }
            }
            lu.swap(k, pivot);
            rhs.swap(k, pivot);
            for i in k + 1..n {
                if lu[k][k] != 0. {
                    lu[i][k] /= lu[k][k];
                }
                for j in k + 1..end {
                    lu[i][j] -= lu[i][k] * lu[k][j];
                }
            }
        }
        // Solve the top right block with unit L, then subtract A21*A12.
        for j in end..n {
            for i in start..end {
                let panel = start + ((i - start) / 4) * 4;
                lu[i][j] -= (start..panel).map(|k| lu[i][k] * lu[k][j]).sum::<f64>();
                for k in panel..i {
                    lu[i][j] -= lu[i][k] * lu[k][j];
                }
            }
            for i in end..n {
                lu[i][j] -= (start..end).map(|k| lu[i][k] * lu[k][j]).sum::<f64>();
            }
        }
    }
    // Eigen TriangularSolverMatrix uses 4-row panels on SSE2. Within
    // a panel substitute one entry at a time, outside subtract a product.
    for lower in [true, false] {
        for offset in (0..n).step_by(4) {
            let next = (offset + 4).min(n);
            let (start, end, target) = if lower {
                (offset, next, next..n)
            } else {
                (n - next, n - offset, 0..n - next)
            };
            for j in 0..n {
                for t in offset..next {
                    let i = if lower { t } else { n - 1 - t };
                    if !lower {
                        rhs[i][j] *= 1. / lu[i][i];
                    }
                    for r in if lower { i + 1..end } else { start..i } {
                        rhs[r][j] -= lu[r][i] * rhs[i][j];
                    }
                }
                for i in target.clone() {
                    rhs[i][j] -= (start..end).map(|k| lu[i][k] * rhs[k][j]).sum::<f64>();
                }
            }
        }
    }
    rhs
}
