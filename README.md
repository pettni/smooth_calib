ROADMAP
=======

- [x] Class structure
- [x] Skeleton of calib script
- Sensors:
  - [x] Accelerometer
  - [x] Gyro
  - [x] Projected landmarks (pinhole)
  - [ ] Calibration board (pinhole)
  - [ ] Pointcloud
  - [ ] Vehicle dynamics
- [x] Data generation spline in test (Vehicle + Gyro + landmarks + Accelerometer)
- [x] Make sure calibration routine is correct 
  - [x] Make class:
    - Constructor: take samples, store varinfo
    - get_x0():    get variables as three manifoldvectors (Rn, SO3, SE3)
    - functor:     evaluate r(x) as a fcn of manifoldvectors
    - jac:         evaluate J(x) as a fcn of manifoldvectors
  - [x] Finalize derivatives
  - [x] Test derivatives with numerical differentiation
    - Tests with a single sample
    - IMU won't work because already using autodiff...
- Regularization
  - [ ] Remember initial conditions
  - [ ] Add prior residuals
  - [ ] Sample normalization
- [ ] Multi-sensor measurements: Sensor * -> std::vector<Sensor *>
- [ ] Multi-phase calibration: jointly fit multiple movement splines. Use the same sensor objects but different Measurements and Samples.
- Math stuff:
  - [x] Derivatives of spline velocity and acceleration w.r.t. control pts
      - Book has derivatives of Ad
      - Update spline secion
      - Create new functions for dvel_dcoef and dacc_dcoef
  - [x] Derivatives of spline acceleration w.r.t. control pts
  - [ ] Spline jerk
  - [ ] Lie groups usage: SE(3) or R3 x SO(3). Latter has nicer derivatives, but former better velocities
    - Should use SE3 for spline (body velocity)
    - Should use SE3 for adjoints
    - Should maybe use R3 x SO3 for P\_BS variables (easier to freeze rot or pos)

FOR ALL SENSORS
===============

Time offset
Pose in body frame

SENSOR-SPECIFIC
===============

DYNAMICS

* Intrinsics

GYRO

* Sensor velocity
* Intrinsics

ACCELEROMETER

* Sensor orientation
* Sensor acceleration
* Intrinsics

CAMERA

* Intrinsics
* Landmarks

LIDAR

* Sensor position
