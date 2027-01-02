# smooth_calib

[![Docs][doc-shield]][doc-link]
[![CI][ci-shield]][ci-link]
[![Coverage][cov-shield]][cov-link]
[![License][license-shield]][license-link]

`smooth_calib` is an experimental C++20 library for **batch sensor calibration
and continuous-time trajectory estimation**. It builds on
[smooth](https://github.com/pettni/smooth) for Lie groups, splines and
nonlinear least squares.

For example, a camera and an IMU can share a single pose spline even when they
sample at different rates. The IMU measures motion along the spline. The
camera observes landmarks from a fixed mount at a shifted time. By making
the mount and clock offset variables, you can estimate both along with the
trajectory in one solve.

The library supports pose priors, inertial and magnetic measurements, camera
reprojection, dynamics and lidar alignment. The
[lidar residual](include/smooth/calib/residuals/ndt_residual.hpp) uses local
point distributions (NDT) to measure surface planarity, or point-to-plane
distance when given a static reference cloud. The solver works on a fixed
batch of measurements. There is no online filter.

## Build and test

CI runs natively on Ubuntu 26.04 with ROS 2 Lyrical. The tests generate
their own data and run headlessly. Clone with submodules to include
[ezconfig](https://github.com/pettni/ezconfig).

```bash
git clone --recurse-submodules https://github.com/pettni/smooth_calib.git
cd smooth_calib
```

For an existing checkout, run `git submodule update --init`.

### Native Ubuntu 26.04

The [dependency installer](scripts/install-deps.sh) requires curl, adds the
ROS 2 apt repository if needed and installs system packages including Open3D,
fmt and spdlog. It installs pinned revisions of `smooth` and `autodiff` under
`/usr/local`. ROS 2 is a build dependency even when examples are disabled.

```bash
sudo bash scripts/install-deps.sh
source /opt/ros/lyrical/setup.bash
CMAKE_BUILD_PARALLEL_LEVEL=2 cmake --workflow --preset ci
```

### Docker

To keep dependencies off the host, build the development image using the
same installer. The source directory is mounted read-only. Docker removes
the build volume when you exit the container.

```bash
docker build -t smooth-calib-dev .
mkdir -p build
docker run --rm -it -v "$PWD:/work:ro" --mount type=volume,dst=/work/build smooth-calib-dev bash
```

Inside the container, run `CMAKE_BUILD_PARALLEL_LEVEL=2 cmake --workflow --preset ci`.

## CMake presets

With CMake 3.25 or newer, Ninja and the test dependencies installed, run
`cmake --preset default`, then `cmake --build --preset debug` and
`ctest --preset debug`. Use `release` for an optimized build.
`cmake --workflow --preset ci` runs the Release build and tests.

## A first calibration

Run the [camera and IMU tests](tests/test_calibration.cpp) to see a complete
calibration with exact and noisy measurements.

```bash
ctest --preset release -R '^Calibration\.CameraImu' -V
```

The IMU defines the body frame and reference clock. The tests start the
camera at the identity transform with zero delay, then check the recovered
mount, 25 ms clock offset and spline control poses against the simulated truth.

The key modeling choice is which expressions share variables. In this excerpt,
`body` is the IMU pose spline. Every camera observation uses the same
`mount` and `delay`.

```cpp
using namespace smooth;
using namespace smooth::calib;

const auto delay = Var<double>::Create(0.);
const auto mount = Var<SE3d>::Create(SE3d::Identity());
const auto camera = std::make_shared<Camera>(
  "camera",
  ConstantTraj<double>::CreateFromExpr(delay),
  ProductTraj<SE3d>::Create(body, ConstantTraj<SE3d>::CreateFromExpr(mount)));
```

After adding camera and IMU measurements to `residuals`, construct a
[Problem](include/smooth/calib/problem.hpp). It collects the variables from
the expression graph and assembles the sparse Jacobian. The optimizer updates
`x`. Use the original variable handles to read the result.

```cpp
Problem problem(residuals);
auto x = problem.x0();
const auto result = minimize<diff::Type::Analytic>(problem, wrt(x));
const auto values = problem.value_map(x);
const auto camera_pose_in_body = values.at(mount.get()).get<SE3d>();
const auto offset_seconds = values.at(delay.get()).get<double>();
```

Free poses compose local updates on the group. For a partially fixed pose,
the free coordinates accumulate in the tangent space at its initial pose.
This keeps the selected coordinates fixed even across noncommuting rotations.
Keep the order and types of the entries returned by `x0()`. Use `value_map(x)`
to read either kind of pose.

For more examples, see [spline derivatives and sensor residuals](tests/test_problem.cpp)
and [lidar alignment on a synthetic cube](tests/test_ndt.cpp).

## Replay a ROS 2 bag

The [replay example](examples/rosbag_test.cpp) reads a ROS 2 SQLite bag
directory containing timestamp-ordered `nav_msgs/msg/Odometry` on `/odom`.
To use your own recording in Docker, add `-v /absolute/path/to/bag:/bag:ro`
to the `docker run` command before the image name.

```bash
build/examples/Release/rosbag_test /bag
```

The example fits a cubic pose spline with 0.5 s knot spacing using message
header times. It uses every other pose plus the final pose for initialization
and fitting, then reports translation and rotation RMSE on the remaining
poses. This measures interpolation against recorded odometry.

### Compare growing and fixed-lag fits with batch

```bash
build/examples/Release/prefix_replay /bag
```

This offline diagnostic sorts odometry by header stamp and processes complete
half-second spans. A measurement on the boundary belongs to the next span.
It uses even-indexed messages for training, starting at index zero, and
requires distinct timestamps and at least four training poses per span.
It reports held-out error for the latest span. Any incomplete tail is omitted.

Each new cubic segment shares three controls with its predecessor. The solver
starts from the previous estimates and extrapolates one new control. Two
estimators rebuild their active problems and use block linearization. One
keeps all spans. The other keeps up to four spans (two seconds, seven control
poses) and a joint prior on the shared boundary.

At each update the example checks the growing fit against a separate
full-length spline with the same training data and initial controls, solved
with the sparse analytic Jacobian. It reports the RMS translation and rotation
difference between the fixed-lag and growing estimates on held-out timestamps
in the latest span. Both estimates can revise earlier poses. Timing includes
the respective updates and excludes loading, scoring and the independent
batch check. The diagnostic itself holds the entire bag and growing history.

### Grouping measurements for estimation

`Problem` solves a batch of residuals. `FactorWindow` from
`<smooth/calib/factor_window.hpp>` accepts ordered groups of the same
residuals and warm starts shared variables by object identity. For example,
with `smooth::calib` in scope and a scalar calibration variable shared by
several observations, the following keeps the latest four groups.

```cpp
auto bias = Var<double>::Create();
FactorWindow window(4, {bias});
for (double sample : {2., 3., 4., 5., 6.}) {
  auto term = std::make_shared<PriorResidual<double>>(
    bias, sample, Eigen::MatrixXd::Identity(1, 1));
  window.append({{term}, {bias}});
}
double estimate = window.values().at(bias.get()).get<double>();  // 4
```

Include `<smooth/calib/residuals/prior_residual.hpp>` for this example.
A zero limit keeps all groups. The caller controls grouping, timestamps and
deduplication. Supply each measurement once and list each active variable in
the group once, including all possible spline support for both sides of a
relative measurement. Keep masks, measurements and dependencies unchanged.
A variable can leave the window when no remaining group uses it. Declare
persistent variables such as calibration parameters at construction to retain
their estimates and information through observation gaps.

On eviction the solver linearizes the outgoing measurements at the last
accepted solution. Pivoted QR eliminates retired coordinates and compresses
the remaining rows into a joint square-root prior, incorporating the previous
prior once. Live measurements remain available for nonlinear relinearization.
The prior is a local approximation on Lie groups. Large corrections can
require replaying the original data. The returned norm excludes discarded
constant energy, available separately from `constant_squared_norm()`.
The projection uses dense matrices, so bound the size of each group and the
number of shared variables to bound the working set.

A fixed lag provides estimates once per group. A causal filter that propagates
state and covariance at every IMU sample needs its own prediction and update
policy. The linear random-walk test checks the latest estimate against a
Kalman filter at every step.

### Check an IMU mount

```bash
build/examples/Release/rosbag_test /bag --imu 0.20 0.02
```

This compares predicted angular velocity and specific force with
`sensor_msgs/msg/Imu` on `/imu` over the odometry interval. It reports RMSE
for an identity mount and a mount 0.20 m along body +z with 0.02 rad of yaw.
Gravity points along world −z at 9.81 m/s². IMU samples are used only for
scoring.

### Reproduce the Smoothbot lidar experiment

```bash
build/examples/Release/rosbag_test /bag --smoothbot-lidar 10000
```

This mode assumes `sensor_msgs/msg/PointCloud2` on `/lidar` with a fixed mount
at (0, 0.4, 2) m and yaw −1.5707 rad relative to the odometry body. It reads
the first five seconds of recording time and uses the earliest sensor header
as the time origin. In the Smoothbot recording, the first scan precedes
odometry by 10 ms, so the spline extends back to that scan.

The argument sets a total point budget across all scans. NDT evaluates every
fifth sampled point with ten neighbors. Each solve uses lidar and a prior
on the first fitted pose. One starts from the odometry fit and the other adds
0.25 m of linear drift along world x over the window. Use held-out odometry
errors to compare point budgets. The NDT norm depends on the residual count.

## License

[MIT](LICENSE)

[doc-shield]: https://img.shields.io/badge/docs-API-blue?style=flat-square
[doc-link]: https://pettni.github.io/smooth_calib/
[ci-shield]: https://img.shields.io/github/actions/workflow/status/pettni/smooth_calib/ci.yml?branch=master&label=CI&style=flat-square
[ci-link]: https://github.com/pettni/smooth_calib/actions/workflows/ci.yml
[cov-shield]: https://img.shields.io/badge/dynamic/json?url=https%3A%2F%2Fpettni.github.io%2Fsmooth_calib%2Fcoverage%2Fbadge%2Fcoverage.json&query=%24.line_percent&suffix=%25&label=coverage&color=blue&style=flat-square
[cov-link]: https://pettni.github.io/smooth_calib/coverage/
[license-shield]: https://img.shields.io/github/license/pettni/smooth_calib?style=flat-square
[license-link]: https://github.com/pettni/smooth_calib/blob/master/LICENSE
