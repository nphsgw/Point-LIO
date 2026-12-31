use pointlio_estimator::plane::fit_plane;

// B include/common_lib.h::esti_plane<float>, pinned Eigen 3.3.7, GCC -O3.
#[test]
fn pivoted_qr() {
    let mut points = [
        [1., 2., 3.],
        [-1., 3., 3.],
        [2., -1., 3.],
        [4., 1., 3.],
        [0., -2., 3.],
    ];
    let (plane, ok) = fit_plane(&points, 0.1);
    assert!(ok);
    assert_eq!(
        plane.map(f32::to_bits),
        [0x303168b4, 0x338bfd62, 0xbf800000, 0x40400001]
    );
    points[4][2] = 3.25;
    let (plane, ok) = fit_plane(&points, 0.1);
    assert!(ok);
    assert_eq!(
        plane.map(f32::to_bits),
        [0xbce590bb, 0xbd2c9b1a, 0xbf7fac06, 0x4046c792]
    );
    assert_eq!(fit_plane(&points, 0.0), (plane, false));
}

#[test]
fn tied_columns_and_strict_residual_boundary() {
    let points = [[2.; 3]; 5];
    let residual = 2. * f32::EPSILON;
    let (plane, ok) = fit_plane(&points, residual);
    assert!(ok);
    assert_eq!(plane, [-1., 0., 0., 2. + residual]);
    assert!(!fit_plane(&points, residual.next_down()).1);
}

#[test]
fn all_zero_columns_preserve_nonfinite_diagnostics() {
    let (plane, ok) = fit_plane(&[[0.; 3]; 5], 0.1);
    assert!(ok);
    assert!(plane.into_iter().all(f32::is_nan));
}
