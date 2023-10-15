# smooth\_calib: Sensor Calibration for Mobile Robots

**This is experimental software**.

Toolbox for calibration and estimation using on-manifold least squares optimization.

Features:
 * Expression graph for efficient modeling and evaluation of sparse derivatives.
 * Differentiable "trajectory" variables (B-splines) to model time-dependency, like a moving frame or a time-varying sensor bias.
 * Extensible.

Residuals:
 * Gyro rate.
 * Acceleration.
 * Magnetic field.
 * Vision landmarks.
 * Pointcloud alignment (via novel(?) normal density transform approach).

DEVELOPMENT NOTES
=================

## Foundations

 - [ ] Remember emitted expressions in trajectories.

## Missing residuals

 - [ ] Calibration board.

## Ndt residuals

 - [ ] Expose methods to maintain static pointcloud over time.
    - Add to (from dynamic PCL).
    - Prune (base on some aabb box).

## Filtering

 - [ ] Figure out how marginalization works for splines.

## Visualization

 - [ ] Use App interface instead of Visualizer: https://github.com/isl-org/Open3D/blob/master/examples/cpp/MultipleWindows.cpp
