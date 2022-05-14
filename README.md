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
  - [ ] Calibration board (pinhole)
  - [x] Pointcloud
  - [/] Vehicle dynamics
- [x] Data generation spline in test (Vehicle + Gyro + landmarks + Accelerometer)
- [x] Make sure calibration routine is correct 
  - [x] Make class:
    - Constructor: take samples, store varinfo
    - get_x0():    get variables as three manifoldvectors (Rn, SO3, SE3)
    - functor:     evaluate r(x) as a fcn of manifoldvectors
    - jac:         evaluate J(x) as a fcn of manifoldvectors
  - [x] Finalize derivatives
  - [x] Test derivatives with numerical differentiation
- Clean up VariableManager:
  - [x] Move spline evaluation inside
  - [x] Move out implementaitons
- Regularization
  - [x] Remember initial conditions
  - [ ] Add prior residuals
  - [x] Sample normalization
  - [ ] Freeze x0 translation of spline
- [ ] Solve optimization problem
  - Internal solver
  - Ceres wrapper (already have the block structure, kind of..)?
- [x] LIDAR.....
  - [x] Objective
  - [x] Math: derivatives of smallest eigenvalue
  - [x] Derivative
- Math stuff:
  - [x] Derivatives of spline velocity and acceleration w.r.t. control pts
      - Book has derivatives of Ad
      - Update spline secion
      - Create new functions for dvel_dcoef and dacc_dcoef
  - [x] Derivatives of spline acceleration w.r.t. control pts
  - [ ] Lie groups usage: SE(3) or R3 x SO(3). Latter has nicer derivatives, but former proper velocity transforms
    - Should use SE3 for spline (body velocity)
    - Should use SE3 for adjoints
    - Should maybe use R3 x SO3 for P\_BS variables (easier to freeze rot or pos)
- Smooth stuff:
  - [ ] Differentiate 'at' member like autodiff...
  - [ ] Spline jerk (should be easy, don't need derivative)
  - [ ] Move derivative of X p to smooth

FUTURE
======

 * Multi-phase calibration: jointly fit multiple movement splines. Use the same sensor objects but different Measurements and Samples.
 * Initialization: iteratively add samples by order of time

MEASUREMENT FUNCTIONS
=====================

Measurement : (kin, extr, intr, extr)  -> yhat,  r = yhat - y   --- data is y
Lidar       : ({kin}, data)            -> r
Pose        : (extr1, extr2)           -> r = P1 \ominus P2
Dyn         : (kin, intr, t)           -> r = a - f(t,x,v,intr)

```
  Residual
  |     |
 NDT Measurement
     |    |    |
   Acc   Rate PixelLm
```
