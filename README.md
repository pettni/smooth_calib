# smooth\_calib: Sensor Calibration for Mobile Robots

One-shot calibration for:
 * Sensor extrinsics (pose and time offset)
 * Sensor intrinsics
 * Parameters of a motion model

Currently supported sensors/residuals include:
 * Gyro
 * Accelerometer
 * Pinhole camera (projected landmarks)
 * Pointclouds

ROADMAP
=======

- [x] Class structure
- [x] Skeleton of calib script
- Sensors:
  - [x] Accelerometer
  - [x] Gyro
  - [x] Projected landmarks (pinhole)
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
- [x] Solve optimization problem
  - [x] Prior residuals type
     - [x] Implementation
     - [x] Testing
  - [x] Freeze x0 translation of spline
  - [x] Extract variable values
  - [ ] Initialize close to final value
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

FEATURES
  - [x] Robust loss function
  - [ ] Vision frontend
  - [ ] Data filtering..
  - [x] Add loss function to Residual (NLS, TNLS, Huber, ...)
  - [ ] Sensitivity from gradient at solution..

PRE-INTEGRATION: QUEST fusion of attitude (needs magnetometer..). It's like a filter with step (pre-integration) and updates (QUEST)
  - [x] Basic pre-integration
  - [x] Implement svd alignment algo
  - [x] KF to fuse pre-integration and magnetometer alignment

VALIDATION
  - [ ] Test pre-integration
  - [ ] Is lidar strategy good? Generate artificial data and test.

VISUALIZATION
 - Add update as callback in solver.
 - Base class Visualizable..?


Variable manager:
  - Trajectory

Sensors:
  - Frame

NDT residual:
  - Pointcloud

Landmark residual:
  - Landmarks as ball, show all rays


 VARIABLES
  - [ ] Trajectory: plot 3d curve, attach frames at regular intervals [variable manager]
  - [ ] Sensors: plot w.r.t. trajectory at t = 0
     - Option to also plot trajectory of each frame.
 RESIDUALS:
    - [ ] NDT: pointcloud [residual]
    - [ ] Landmarks: show landmark as ball, show all rays [should intersect at ball] [residual]
    - [ ] Dynamics: color of curve (green = good fit, red = bad fit) [residual]
    - [ ] IMU: color of frame curve

INTERFACE
  - Problem defined in yaml files

INITIALIZATION
==============

Velocity first:
 1. Fit a velocity spline to residuals that do not need position.
    - Only rate residual does not need position
 2. Integrate velocity curve to get initial guess for position
 3. Fit position spline

IMU pre-integration:
 1. Use pre-integration to get initial guess for position curve

Short time first
 1. Start with a small window and gradually extend it. Initialize new pose variables extrapolated from the end of the previous solution

FUTURE
======

 * NDT: Use sum of all eigenvalues instead of one residual per eigenvalue?
   - l1^2 + l2^2 + ... + ln^2
   - (l1 + l2 + ... + ln)^2
   This simplifies block structure a lot, residual basically becomes dense in xs
 * Need robust loss fcns
 * Multi-phase calibration: jointly fit multiple movement splines. Use the same sensor objects but different Measurements and Samples.
 * Initialization: iteratively add samples by order of time
 * More general solver? Using Ceres is difficult due to variable block structure.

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

