# smooth\_calib: Sensor Calibration for Mobile Robots

One-shot calibration for:
 * Sensor extrinsics (pose and time offset)
 * Sensor intrinsics
 * Parameters of a motion model

Currently supported sensors/residuals include:
 * Gyro
 * Accelerometer
 * Magnetometer
 * Pinhole camera (projected landmarks)
 * Pointclouds

VAR CHANGE REMAINING TASKS
==========

 - [x] Re-write calibrator (need interface for solver, e.g. op() and jac())
   - What to do about constant/partially constant variables?
      - [x] Implement a subspace manifold
 - [x] Loss functions in residual
 - [x] Add back all config stuff

ROADMAP
=======

- [x] Class structure
- [x] Skeleton of calib script
- Sensors:
  - [x] Accelerometer
  - [x] Gyro
  - [x] Projected landmarks (pinhole)
  - [x] Mangetometer (ENU)
  - [ ] Projected landmark arrays [e.g. calibration board] (pinhole)
  - [x] Pointcloud
  - [x] Vehicle dynamics
- [x] Data generation spline in test (Vehicle + Gyro + landmarks + Accelerometer)
- [x] Make sure calibration routine is correct
  - [x] Make class:
    - functor:     evaluate r(x) as a fcn of manifoldvectors
    - jac:         evaluate J(x) as a fcn of manifoldvectors
  - [x] Finalize derivatives
  - [x] Test derivatives with numerical differentiation
- Clean up VariableManager:
  - [x] Move spline evaluation inside
  - [x] Move out implementaitons
- Regularization
  - [x] Remember initial conditions
  - [x] Sample normalization
- [x] LIDAR.....
  - [x] Objective
  - [x] Math: derivatives of smallest eigenvalue
  - [x] Derivative
  - [x] Option to minimize second smallest eigenvalue (might be good for edge features)
  - [x] Current version is garbage, need one with a KD tree and nearest neighbors
- [x] Solve optimization problem
  - [x] Prior residuals type
     - [x] Implementation
     - [x] Testing
  - [x] Freeze x0 translation of spline
  - [x] Extract variable values
- [x] Solver
  - LDLt + simple lambda rule
- Math stuff:
  - [x] Derivatives of spline velocity and acceleration w.r.t. control pts
      - Book has derivatives of Ad
      - Update spline secion
      - Create new functions for dvel_dcoef and dacc_dcoef
  - [x] Derivatives of spline acceleration w.r.t. control pts
- Smooth stuff:
  - [x] ManifoldVariant to avoid splitting...
  - [x] Spline jerk (should be easy, don't need derivative)
  - [x] Move derivative of X p to smooth
  - [x] Galilei/SE\_2(3)
  - [x] Differentiate 'at' member like autodiff...
  - [ ] Move new simpler optimization algo (with concept strategies) to smooth
  - [ ] Move filter to smooth
  - [ ] Break up manifold concept into multiple:
    - Basic (just irplus)
    - Default-constructible
    - Castable
 - [ ] Manifold concept should have irplus (in-place rplus)
  - Things that don't make sense to have as header only:
    - Dubins
    - Parts of spline fitting
    - Can pre-compile some lie groups
    - Spline reparameterization interior
    - lp2d

FEATURES
  - [x] Robust loss function
    - [x] Coefficient-wise robustification
  - [ ] Vision frontend
    - AKAZE features?
    - Shi-Tomasi?
  - [ ] Pointcloud frontend
    - Extract edge and plane features from continuous laser scans
  - [x] Data filtering..
  - [x] Add loss function to Residual (NLS, TNLS, Huber, ...)
  - [ ] Sensitivity from gradient at solution..

NDT RESIDUAL
 - [x] Use Open3d KD tree wrapper
 - [x] Option to just fit dynamic -> static (not inside dynamic)
 - [ ] Expose methods to maintain static pointcloud
   - [ ] Add to (from dynamic pcl)
   - [ ] Prune (based on aabb box centered somewhere)

FILTERING (NLE / EKF):
  - [x] Time-dependent variables using B-Splines.
  - [ ] Common base class for "kinematic" variables:
    - Base class:
      - [x] x, v, a, j
      - [x] Derivatives of x, v, a w.r.t. atomic vars
      - [x] List of underlying atomic vars
      - [ ] Propagation / marginalization: in-place or new?
    - Derived classes:
      - [x] 1. Bspline X variable over a time interval
      - [x] 2. Stationary X
      - [x] 3. Instantaneous SE_3(3) x (R3)^2   [set jerk to zero]
      - [ ] 4. Instantaneous SE(3) x (R6)^2     [set jerk to zero]
      - [x] 5. Product X * X
  - [x] Extend NDT residual with fixed world pointcloud
     * Can be used to "freeze" points that fall out of time window
     - [x] Option to only fit new points
  - [ ] Figure out marginalization of B-Splines.
     * Could be trivial: keep K + 2 knots, shift forward in time when current time moves past window where oldest knot is used.
  - Implement filters
    - [ ] NLE: use 1
    - [ ] EKF: use 2 or 3

PRE-INTEGRATION: QUEST fusion of attitude (needs magnetometer..). It's like a filter with step (pre-integration) and updates (QUEST)
  - [x] Basic pre-integration
  - [x] Implement svd alignment algo
  - [x] KF to fuse pre-integration and magnetometer alignment

VALIDATION
  - [ ] Test pre-integration
  - [x] Is lidar strategy good? Generate artificial data and test.
  - [ ] Tests of dynamics + single type of measurement

VISUALIZATION
 - [x] Trajectory
 - [x] Threading
 - [x] Sensors
 - [x] Plot a trajectory
 - [x] NDT residual
 - [ ] Landmarks
 - [ ] Use App interface instead of Visualizer: https://github.com/isl-org/Open3D/blob/master/examples/cpp/MultipleWindows.cpp

INTERFACE:
 - [x] Rosbag + YAML config -> calibrate
    - [x] Figure how to separate IMU messages
    - [x] Allow for custom decoders: topic type -> decoder function map

KINEMATIC VARIABLES:
 - [x] Make product var generic for any LieGroup
 - [x] Sensors should own kinematic variables that model sensor movement
 - [x] Add function to plot graph of a problem (residuals, sensors, kinvars, vars)
    - Appendix D in https://www.graphviz.org/pdf/libguide.pdf

DATA ANALYSIS:
 - [x] Plot datasets [lava/matplotlib-cpp]
 - [x] Savitsky-Golay filter for smoothening

PATH TO LIDAR TEST:
 - [x] Finish data loading, including loading SE3
 - [x] Plot a trajectory
 - [x] Convert data to residuals
 - [x] Move config stuff into the classes
 - [x] Experiment on lidar data:
     a. initialize trajectory to ground-truth
     b. visualize initial trajectory and iterative trajectory and pointcloud
     c. optimize

ULTIMATE INITIALIZATION
=======================

Filter that estimates trajectory from priors.

- All variables are fixed.
- EKF, UKF, or NLE?
  - EKF/UKF: Synchronize keyframes with all measurements
    - Must pre-solve transformations for Camera/Lidar (5-pt RANSAC).
  - NLE: linear pose graph
    - Most residuals can be re-used. NDT must be made additive.
- What state to use?
  - Dynamics: Galileian x R3
  - IMU: Galileian
  - Camera/Lidar only: SE3
- IMU only: Galileian group
- Dynamics: Normal SE3 x R6

NLE
===

- Must remove variables from variable manager. Use weak ptrs?

FUTURE
======

 * NDT: Use sum of all eigenvalues instead of one residual per eigenvalue?
   - l1^2 + l2^2 + ... + ln^2
   - (l1 + l2 + ... + ln)^2
   This simplifies block structure a lot, residual basically becomes dense in xs
 * ~Need robust loss fcns~
 * Multi-phase calibration: jointly fit multiple movement splines. Use the same sensor objects but different Measurements and Samples.

MEASUREMENT FUNCTIONS
=====================

Measurement : (kin, extr, intr, extr)  -> yhat,  r = yhat - y   --- data is y
Lidar       : ({kin}, data)            -> r
Pose        : (extr1, extr2)           -> r = P1 \ominus P2
Dyn         : (kin, intr, t)           -> r = a - f(t,x,v,intr)

```
  Residual
  |   |   |
NDT Prior Measurement
          |   |  |   |
        Acc Rate Dyn PixelLm
```

NDT SCALE INVARIANCE
====================

* Want NDT to represent something like "average variability across volumne"
  * Invariance w.r.t. resolution
  * Invariance w.r.t. volume size

If data is scaled: kp_i  ->  k^2 lambda

If cells is sub-divided: does not affect smallest lambda for flat surface

TWO EXPRESSION ARCHITECTURES
============================

Combined, recursive
---------

Expressions compute their own derivatives.

Expressions can evaluate themselves and their derivatives w.r.t. xs, by evaluating subexpressions recursively.

Problem: no caching; same expression may be evaluated multiple times

Separated
---------

The derivative of an expression is a separate expression.

Var:                                      ==> Expr<X>

Spline:  Expr<double> + K * Expr<X>       ==> Expr<X> [x] + Expr<Tan<X>> [v] + Expr<Tan<X>> [a]

Product: 2 * Expr<X> + 4 * Expr<Tan<X>>   ==> Expr<X> + 2 Expr<Tan<X>>

Problem: trajectories (x, v, a, j) are not held together..
    ->> Can perhaps have other abstraction for that.
