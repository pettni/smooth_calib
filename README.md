# smooth\_calib: Sensor Calibration for Mobile Robots

[![Docs][doc-shield]][doc-link]
[![CI][ci-shield]][ci-link]
[![Coverage][cov-shield]][cov-link]
[![License][license-shield]][license-link]

This experimental C++23 library uses [smooth](https://github.com/pettni/smooth)
to estimate sensor calibration parameters and a continuous trajectory in one
batch. For example, a camera and an IMU can share a pose spline while the
solver estimates the camera mount and clock offset.

## Build and test

Building requires CMake 3.20 or newer and `smooth` 2.x. When upgrading from
`smooth` 1.x, rebuild `smooth_calib` and its consumers against the same
`smooth` installation. The CI workflow preset requires CMake 3.25 or newer.

On Ubuntu 26.04, the installer requires curl, sets up ROS 2 Lyrical and
installs the default branches of `smooth`, `ezconfig` and `autodiff` under
`/usr/local`. From the repository root, run

```bash
sudo bash scripts/install-deps.sh
source /opt/ros/lyrical/setup.bash
CMAKE_BUILD_PARALLEL_LEVEL=2 cmake --workflow --preset ci
```

For Docker, run the same CMake command inside the development container.

```bash
docker build -t smooth-calib-dev .
mkdir -p build
docker run --rm -it -v "$PWD:/work:ro" --mount type=volume,dst=/work/build smooth-calib-dev bash
```

## Examples

* [Camera and IMU calibration](https://github.com/pettni/smooth_calib/blob/master/tests/test_calibration.cpp)
* [Spline derivatives and sensor residuals](https://github.com/pettni/smooth_calib/blob/master/tests/test_problem.cpp)
* [Lidar alignment on a synthetic cube](https://github.com/pettni/smooth_calib/blob/master/tests/test_ndt.cpp)

The [replay example](https://github.com/pettni/smooth_calib/blob/master/examples/rosbag_test.cpp)
fits a pose spline to `/odom` in a ROS 2 SQLite bag. After the CI build, run

```bash
build/ci/examples/Release/rosbag_test /path/to/bag
```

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
