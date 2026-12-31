//! Five-neighbor plane fit (B common_lib.h::esti_plane<float>).

/// Returns the coefficients even for rejected planes, as required by S7 diagnostics.
pub fn fit_plane(points: &[[f32; 3]; 5], threshold: f32) -> ([f32; 4], bool) {
    let [x, y, z] = solve(std::array::from_fn(|j| points.map(|p| p[j])));
    let n = (x * x + (y * y + z * z)).sqrt();
    let plane = [x / n, y / n, z / n, (1.0 / f64::from(n)) as f32];
    let [a, b, c, d] = plane;
    for &[x, y, z] in points {
        if (a * x + b * y + c * z + d).abs() > threshold {
            return (plane, false);
        }
    }
    (plane, true)
}

// Eigen reduces four f32 lanes in pairs, then adds the remaining element.
fn dot(x: &[f32], y: &[f32]) -> f32 {
    let p = |i: usize| x[i] * y[i];
    match x.len() {
        5 => ((p(0) + p(2)) + (p(1) + p(3))) + p(4),
        4 => (p(0) + p(2)) + (p(1) + p(3)),
        _ => x.iter().zip(y).map(|(a, b)| a * b).sum(),
    }
}

fn reflector(col: &mut [f32]) -> f32 {
    let (head, tail) = col.split_first_mut().unwrap();
    let sq = dot(tail, tail);
    if sq <= f32::MIN_POSITIVE {
        tail.fill(0.);
        return 0.;
    }
    let x = *head;
    let norm = (x * x + sq).sqrt();
    let beta = if x >= 0. { -norm } else { norm };
    for v in tail {
        *v /= x - beta;
    }
    *head = beta;
    (beta - x) / beta
}

fn apply(tail: &[f32], tau: f32, col: &mut [f32]) {
    if tau == 0. {
        return;
    }
    let (head, bottom) = col.split_first_mut().unwrap();
    let tmp = dot(tail, bottom) + *head;
    *head -= tau * tmp;
    for (x, &v) in bottom.iter_mut().zip(tail) {
        *x -= tau * v * tmp;
    }
}

// Eigen 3.3.7 ColPivHouseholderQR on the three columns of A.
fn solve(mut cols: [[f32; 5]; 3]) -> [f32; 3] {
    let mut perm = [0, 1, 2];
    let mut rhs = [-1.; 5];
    let mut direct = cols.map(|c| dot(&c, &c).sqrt());
    let mut norms = direct;
    let scale = norms.into_iter().fold(0., f32::max) * f32::EPSILON;
    let threshold = scale * scale / 5.;
    let mut pivots = 3;
    for k in 0..3 {
        let mut best = k;
        for j in k + 1..3 {
            if norms[j] > norms[best] {
                best = j;
            }
        }
        // solve uses nonzeroPivots(), not rank(). Zero scale keeps all three.
        if pivots == 3 && norms[best] * norms[best] < threshold * (5 - k) as f32 {
            pivots = k;
        }
        cols.swap(k, best);
        direct.swap(k, best);
        norms.swap(k, best);
        perm.swap(k, best);
        let tau = reflector(&mut cols[k][k..]);
        let pivot = cols[k];
        let tail = &pivot[k + 1..];
        if k < pivots {
            apply(tail, tau, &mut rhs[k..]);
        }
        for j in k + 1..3 {
            apply(tail, tau, &mut cols[j][k..]);
            if norms[j] != 0. {
                let t = cols[j][k].abs() / norms[j];
                let factor = (1. + t) * (1. - t);
                let factor = if factor < 0. { 0. } else { factor };
                let ratio = norms[j] / direct[j];
                if factor * (ratio * ratio) <= f32::EPSILON.sqrt() {
                    let rest = &cols[j][k + 1..];
                    direct[j] = dot(rest, rest).sqrt();
                    norms[j] = direct[j];
                } else {
                    norms[j] *= factor.sqrt();
                }
            }
        }
    }
    let mut result = [0.; 3];
    for j in (0..pivots).rev() {
        let x = rhs[j] / cols[j][j];
        result[perm[j]] = x;
        for i in 0..j {
            rhs[i] -= cols[j][i] * x;
        }
    }
    result
}
