# Changelog

The changes of each csCamera release that matter to the code using it. csCamera is released with csfoundation.

## Unreleased (0.2.1)

- **Changed, needs csCMake 1.4.0**: the preset layout `src`, csCMake beside csCamera in `<workspace>/src/csCMake`. No
  change in the API.

## v0.2.0 (2026-12-01)

- **Changed, needs csCMake 1.3.0: the configurations `Paranoid`, `Coverage` and `Sanitize` of csCMake.** `Paranoid` is
  csCMake's (no longer a custom configuration of csCamera): its packages link the Paranoid builds of their
  dependencies. `Coverage` and `Sanitize` are new (never released: the quality checks). What to change in a project
  using csCamera: move to csCMake 1.3.0 (see its CHANGELOG).

## v0.1.2 (2026-11-30)

- **Fixed: `CameraDistortionModel::distort_jacobians`, the derivative with respect to the point** (both overloads).
  The derivatives of r⁴ and r⁶ were wrong (`4x³` for `4x·r²`, `6x⁵` / `4y⁵` for `6x·r⁴` / `6y·r⁴`): with a non-zero
  `k2`, `k3`, `k5`, `k6`, `s2` or `s4` the Jacobian did not match the distortion, which slowed down or misled an
  optimisation through it (a calibration or bundle adjustment through it may now converge elsewhere). The Jacobians of
  the coefficients were right. Tests compare every Jacobian of csCamera with finite differences.
- **Fixed: `Camera::epsilon()` is 0 for the pinhole camera** (the unified model's ξ: a pinhole is ξ = 0; it was 1).
  `CameraMei` returns its own.
- **Fixed: `Camera<float>::pointsZ1_to_image_jacobian(source, d_out_d_in)`** compiles (it returned through an
  `Eigen::Vector2d`).
- **Fixed: `CameraDistortionModel::toString`** names `s3y` (it printed `s3x`).
- **Changed: built with csCMake 1.2.0's basic checks**; `Camera`'s members initialized in declaration order.

The distortion model is OpenCV's (`distort` / `undistort` match `cv::projectPoints` / `cv::undistortPoints`), but the
constructor takes the coefficients as `k1, k2, k3, p1, p2, k4, k5, k6, s1, s2, s3, s4`: OpenCV's vector is
`k1, k2, p1, p2, k3, ...`.
