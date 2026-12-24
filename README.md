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

To compare the fitted motion with `sensor_msgs/msg/Imu` on `/imu`, append
`--imu HEIGHT_M YAW_RAD`. For example, `--imu 0.20 0.02` places the IMU
0.20 m along the odometry body's positive z-axis with 0.02 rad of yaw.
The example reports angular velocity and specific force RMSE for both
an identity mount and the supplied mount. It assumes gravity points along
world −z at 9.81 m/s². Only IMU header stamps within the odometry interval
are scored. IMU samples do not enter the fit.

For the Smoothbot recording, run the lidar comparison with

```bash
build/examples/rosbag_test /path/to/bag_directory --smoothbot-lidar 1000
```

This reads the first five seconds of recording time from `/odom` and
`/lidar` and uses the earliest sensor header as the time origin. The first
scan precedes odometry by 10 ms, so its pose comes from the spline extended
to that origin. The lidar mount assumes translation (0, 0.4, 2) m and yaw
−1.5707 rad relative to the odometry body.

The argument sets the total point budget across all scans. NDT evaluates
every fifth sampled point with ten neighbors. Compare the odometry fit
with a second start that adds 0.25 m of linear drift along world x over the
window. Each solve uses lidar and a prior on the first fitted pose. Compare
held-out odometry errors across budgets. The NDT norm depends on the number
of residuals, so compare it only within a budget.

To spread the same budget across fewer scans, append the scan count.
For example, `--smoothbot-lidar 1000 25` takes 40 points from each of
25 evenly spaced scans, including the first and last. A scan groups finite
returns with the same header stamp. Each selected scan is divided into
equal-width bins in point order, with one return taken from each midpoint.
Omit the scan count to sample across the full flattened cloud.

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
