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

## Headless odometry replay

For a ROS 2 SQLite bag with timestamp-ordered `nav_msgs/msg/Odometry` on
`/odom`, run the following from the repository root with dependencies available.

```bash
cmake -S . -B build -DBUILD_EXAMPLES=ON -DCMAKE_BUILD_TYPE=Release
cmake --build build --target rosbag_test
build/examples/rosbag_test /path/to/bag_directory
```

The example fits a cubic pose spline with 0.5 s knot spacing using message
header times. It uses every other pose plus the final pose for initialization
and fitting. It reports translation and rotation RMSE on the remaining poses
before and after optimization. This measures interpolation accuracy against
recorded odometry.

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
