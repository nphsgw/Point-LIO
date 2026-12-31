//! S7 LiDAR correction. Indices are [row][column] throughout.
use crate::OutputFilter;
use crate::linalg::inverse;
use std::array::from_fn;

/// Returns the S7 trace branch (2 invalid, 0 innovation, 1 information).
pub fn update_lidar(filter: &mut OutputFilter, h: &[[f64; 12]], z: &[f64], r: f64) -> u8 {
    let m = h.len();
    assert_eq!(m, z.len());
    if m == 0 {
        return 2;
    }
    let p = &filter.p;
    // Store K by columns, one per effective point.
    let gain: Vec<[f64; 30]> = if m < 30 {
        let pht: Vec<[f64; 30]> = h.iter().map(|row| from_fn(|i| dot(&p[i], row))).collect();
        let mut hpht = [[0.; 30]; 30];
        for (i, row) in h.iter().enumerate() {
            for (j, col) in pht.iter().enumerate() {
                hpht[i][j] = dot(col, row);
            }
            hpht[i][i] += r;
        }
        let inv = inverse(hpht, m);
        (0..m)
            .map(|j| from_fn(|i| (0..m).map(|k| pht[k][i] * inv[k][j]).sum()))
            .collect()
    } else {
        let mut info = inverse(*p, 30);
        for (i, row) in info.iter_mut().take(12).enumerate() {
            for (j, v) in row.iter_mut().take(12).enumerate() {
                *v += r * h.iter().map(|a| a[i] * a[j]).sum::<f64>();
            }
        }
        let inv = inverse(info, 30);
        h.iter()
            .map(|row| from_fn(|i| dot(&inv[i], row) * r))
            .collect()
    };
    let dx = from_fn(|i| gain.iter().zip(z).map(|(col, v)| col[i] * v).sum());
    filter.x.boxplus(&dx, 1.);
    filter.p = from_fn(|i| {
        let kh: [f64; 12] = from_fn(|j| gain.iter().zip(h).map(|(col, row)| col[i] * row[j]).sum());
        from_fn(|j| p[i][j] - (0..12).map(|k| kh[k] * p[k][j]).sum::<f64>())
    });
    u8::from(m >= 30)
}

fn dot(a: &[f64; 30], b: &[f64; 12]) -> f64 {
    a.iter().zip(b).map(|(x, y)| x * y).sum()
}
