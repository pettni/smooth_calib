ROADMAP
=======

- [x] Class structure
- [x] Skeleton of calib script
- Sensors:
  - [x] Accelerometer
  - [x] Gyro
  - [ ] Projected landmarks (pinhole)
  - [ ] Calibration board (pinhole)
  - [ ] Pointcloud
  - [ ] Vehicle
- [ ] Data generation spline in test (Vehicle + Gyro + landmarks + Accelerometer)
- Relative measurements: Sensor * -> std::vector<Sensor *>
- Regularization
  - [ ] Remember initial conditions
  - [ ] Add prior residuals
  - [ ] Sample normalization
- Math:
  - [ ] Derivatives of spline velocity w.r.t. control pts
  - [ ] Derivatives of spline acceleration w.r.t. control pts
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

* Sensor acceleration
* Sensor orientation
* Intrinsics

CAMERA

* Intrinsics
* Landmarks

LIDAR

* Sensor position
