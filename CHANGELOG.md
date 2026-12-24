# Changelog

All notable changes to this project are documented here.
The format follows [Keep a Changelog](https://keepachangelog.com/en/1.1.0/) and the project uses [Semantic Versioning](https://semver.org/).

## [Unreleased]

### Added
- Magnetometer hard/soft-iron calibration. `--calibrate-mag PATH` fits an ellipsoid to the magnetometer readings of any source by least squares, reports the residual and the directional coverage, and writes the correction; `--mag-cal PATH` applies it before the filters. Recordings with too few samples, poor coverage or a disturbed field are rejected.
- EKF zero-angular-rate update (ZUPT). While a 0.5 s window of raw gyro and accel shows the device is still, the filter treats the mean raw gyro as the bias, so all three components — including the z axis, which gravity cannot observe — are learned at rest. `--no-zupt` disables the update; the viewer shows the detector as Still yes/no and `/api/state` reports `"stationary"`. Static no-magnetometer, 60 s, seed 1: EKF yaw RMSE 14.22 deg and bias error 0.503 deg/s without ZUPT (Mahony 14.24 deg); with ZUPT, bias error 0.055 deg/s and absolute yaw RMSE 29.72 deg. The 14 deg figure was the uncorrected bias walking through the unknown 30 deg initial heading; with the bias removed that heading is held. Seeds 1-3 keep the z bias error under 0.1 deg/s and the drift about the held heading under 3 deg.
- CI job that builds with Apple Clang on macOS (warnings as errors), runs the full test suite and a simulator smoke run.

### Fixed
- EKF yaw no longer drifts by several deg/s on a device lying still without a magnetometer. Tilt updates moved the unobservable z gyro bias through spurious cross-covariance; while the rotation rate is below `EkfParams::stillRate` (0.05 rad/s) the gravity update now leaves attitude and bias about the gravity axis untouched. Static no-magnetometer yaw RMSE over 60 s drops from 10-82 deg to 14 deg (same as Mahony); all other simulated cases are unchanged.

## [1.0.0] - 2026-11-04

### Added
- Complementary filter, Mahony filter and quaternion error-state extended Kalman filter with gyro bias estimation.
- Deterministic IMU simulator (gyro bias and random walk, white noise, linear acceleration, magnetometer) with ground truth.
- UDP CSV input from Android sensor-streaming apps, CSV file replay and configurable column layouts.
- Terminal roll/pitch/yaw output, CSV logging and an RMSE accuracy report against simulated truth.
- Built-in HTTP server with a self-contained 3D viewer and a `/api/state` JSON endpoint.
- Unit and accuracy tests run through CTest; CI with GCC, Clang, ASan/UBSan, cppcheck and clang-tidy.

[1.0.0]: https://github.com/bekirhankarakurt/imu-kalman-attitude/releases/tag/v1.0.0
