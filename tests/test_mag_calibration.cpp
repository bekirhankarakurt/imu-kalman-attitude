#include <cmath>
#include <cstddef>
#include <cstdio>
#include <fstream>
#include <limits>
#include <random>
#include <stdexcept>
#include <string>
#include <vector>

#include "imu/evaluation.hpp"
#include "imu/filters.hpp"
#include "imu/mag_calibration.hpp"
#include "imu/simulator.hpp"
#include "test_framework.hpp"

using namespace imu;

namespace {

constexpr double kField = 45.0;
constexpr Vec3 kHardIron{18.0, -25.0, 9.0};

/// Symmetric soft-iron distortion scaled to determinant 1, so the field strength is recoverable.
Mat3 distortion() {
  Mat3 m;
  m(0, 0) = 1.10;
  m(1, 1) = 0.95;
  m(2, 2) = 1.02;
  m(0, 1) = m(1, 0) = 0.06;
  m(0, 2) = m(2, 0) = -0.04;
  m(1, 2) = m(2, 1) = 0.05;
  const double det = m(0, 0) * (m(1, 1) * m(2, 2) - m(1, 2) * m(2, 1)) -
                     m(0, 1) * (m(1, 0) * m(2, 2) - m(1, 2) * m(2, 0)) +
                     m(0, 2) * (m(1, 0) * m(2, 1) - m(1, 1) * m(2, 0));
  return (1.0 / std::cbrt(det)) * m;
}

Vec3 distort(const Vec3& v) {
  const Mat3 m = distortion();
  return Vec3{m(0, 0) * v.x + m(0, 1) * v.y + m(0, 2) * v.z, m(1, 0) * v.x + m(1, 1) * v.y + m(1, 2) * v.z,
              m(2, 0) * v.x + m(2, 1) * v.y + m(2, 2) * v.z} +
         kHardIron;
}

/// Unit vectors on a Fibonacci spiral, evenly covering the band zMin <= z <= zMax.
std::vector<Vec3> spiral(int n, double zMin, double zMax) {
  const double step = kPi * (3.0 - std::sqrt(5.0));
  std::vector<Vec3> out;
  for (int i = 0; i < n; ++i) {
    const double z = zMin + (zMax - zMin) * (i + 0.5) / n;
    const double r = std::sqrt(1.0 - z * z);
    out.push_back({r * std::cos(i * step), r * std::sin(i * step), z});
  }
  return out;
}

std::vector<Vec3> measure(const std::vector<Vec3>& directions, double noise, unsigned seed) {
  std::mt19937_64 rng(seed);
  std::normal_distribution<double> gauss(0.0, 1.0);
  std::vector<Vec3> out;
  for (const Vec3& d : directions) {
    const Vec3 e{gauss(rng), gauss(rng), gauss(rng)};
    out.push_back(distort(d * kField) + e * noise);
  }
  return out;
}

/// Readings filling a cube instead of lying on a surface.
std::vector<Vec3> cube(int n, unsigned seed) {
  std::mt19937_64 rng(seed);
  std::uniform_real_distribution<double> side(-40.0, 40.0);
  std::vector<Vec3> out;
  out.reserve(static_cast<std::size_t>(n));
  for (int i = 0; i < n; ++i) out.push_back({side(rng), side(rng), side(rng)});
  return out;
}

void checkRecovered(const MagFitResult& fit, double offsetTol, double matrixTol) {
  CHECK(fit.error == MagFitError::None);
  CHECK(fit.calibration.has_value());
  if (!fit.calibration) return;
  CHECK_NEAR(fit.calibration->hardIron.x, kHardIron.x, offsetTol);
  CHECK_NEAR(fit.calibration->hardIron.y, kHardIron.y, offsetTol);
  CHECK_NEAR(fit.calibration->hardIron.z, kHardIron.z, offsetTol);
  const Mat3 product = fit.calibration->softIron * distortion();
  for (std::size_t i = 0; i < 3; ++i)
    for (std::size_t j = 0; j < 3; ++j) CHECK_NEAR(product(i, j), i == j ? 1.0 : 0.0, matrixTol);
  CHECK_NEAR(fit.quality.fieldStrength, kField, offsetTol);
}

void checkRejected(const std::vector<Vec3>& samples, MagFitError expected) {
  const MagFitResult fit = fitMagCalibration(samples);
  CHECK(fit.error == expected);
  CHECK(!fit.calibration.has_value());
}

bool loadFails(const std::string& path) {
  try {
    static_cast<void>(loadMagCalibration(path));
  } catch (const std::runtime_error&) {
    return true;
  }
  return false;
}

}  // namespace

TEST(noise_free_distortion_is_recovered_exactly) {
  const MagFitResult fit = fitMagCalibration(measure(spiral(600, -1.0, 1.0), 0.0, 1));
  checkRecovered(fit, 1e-8, 1e-9);
  CHECK_LT(fit.quality.residual, 1e-9);
  CHECK(fit.quality.rawSpread > 0.2);
  CHECK(fit.quality.coverage > 0.99);
}

TEST(noisy_distortion_is_recovered) {
  // 0.4 uT noise on 600 samples: the standard error of an axis offset is about
  // 0.4 * sqrt(3 / 600) = 0.03 uT and that of a relative axis length about 0.001-0.002.
  // The tolerances are more than five standard errors.
  constexpr double kNoise = 0.4;
  for (const unsigned seed : {1U, 2U, 3U, 4U, 5U}) {
    const MagFitResult fit = fitMagCalibration(measure(spiral(600, -1.0, 1.0), kNoise, seed));
    checkRecovered(fit, 0.2, 0.01);
    // What remains is the sensor noise along the field direction.
    CHECK_NEAR(fit.quality.residual, kNoise / kField, 0.2 * kNoise / kField);
  }
}

TEST(half_a_sphere_is_enough) {
  const MagFitResult fit = fitMagCalibration(measure(spiral(600, 0.0, 1.0), 0.0, 1));
  checkRecovered(fit, 1e-7, 1e-8);
  // A hemisphere has a quarter of the variance of the sphere along its axis.
  CHECK_NEAR(fit.quality.coverage, 0.25, 0.01);
}

TEST(calibration_restores_the_ekf_heading) {
  const MagFitResult fit = fitMagCalibration(measure(spiral(600, -1.0, 1.0), 0.4, 7));
  CHECK(fit.calibration.has_value());
  if (!fit.calibration) return;

  SimConfig cfg;
  cfg.durationS = 60.0;
  ImuSimulator sim(cfg);
  FilterBank raw{FilterBank::Config{}}, calibrated{FilterBank::Config{}};
  ErrorAccumulator rawError, calibratedError;
  SimSample s;
  while (sim.next(s)) {
    if (!s.imu.mag) continue;
    s.imu.mag = distort(*s.imu.mag);
    raw.update(s.imu);
    s.imu.mag = fit.calibration->apply(*s.imu.mag);
    calibrated.update(s.imu);
    if (s.imu.t < 10.0) continue;
    rawError.add(raw.get(FilterKind::Ekf).orientation(), s.truth);
    calibratedError.add(calibrated.get(FilterKind::Ekf).orientation(), s.truth);
  }
  CHECK(rawError.yawRmseDeg() > 10.0);
  CHECK_LT(calibratedError.yawRmseDeg(), 2.0);
}

TEST(too_few_samples_are_rejected) {
  checkRejected({}, MagFitError::TooFewSamples);
  checkRejected(measure(spiral(49, -1.0, 1.0), 0.0, 1), MagFitError::TooFewSamples);
  checkRecovered(fitMagCalibration(measure(spiral(50, -1.0, 1.0), 0.0, 1)), 1e-7, 1e-8);
}

TEST(poor_coverage_is_rejected) {
  // A device that never moved. With noise the samples form a small ball that an ellipsoid fits badly.
  checkRejected(std::vector<Vec3>(200, Vec3{20.0, 5.0, -30.0}), MagFitError::PoorCoverage);
  checkRejected(measure(std::vector<Vec3>(200, Vec3{0.6, 0.0, 0.8}), 0.4, 1), MagFitError::PoorFit);
  // Turned about one axis level and tilted, kept near a plane, and tilted by a few degrees only.
  for (const double noise : {0.0, 0.4}) {
    checkRejected(measure(spiral(600, 0.0, 0.0), noise, 1), MagFitError::PoorCoverage);
    checkRejected(measure(spiral(600, 0.8, 0.8), noise, 2), MagFitError::PoorCoverage);
    checkRejected(measure(spiral(600, -0.1, 0.1), noise, 3), MagFitError::PoorCoverage);
    checkRejected(measure(spiral(600, 0.9, 1.0), noise, 4), MagFitError::PoorCoverage);
  }
}

TEST(non_ellipsoid_data_is_rejected) {
  // One-sheeted hyperboloid x^2 + y^2 - z^2 = 400.
  std::vector<Vec3> hyperboloid;
  for (int i = 0; i < 600; ++i) {
    const double u = -2.0 + 4.0 * i / 599.0;
    const double a = 0.1 * i;
    hyperboloid.push_back({20.0 * std::cosh(u) * std::cos(a), 20.0 * std::cosh(u) * std::sin(a), 20.0 * std::sinh(u)});
  }
  checkRejected(hyperboloid, MagFitError::NotEllipsoid);

  // An ellipsoid is the best quadric for a filled cube, but a bad one.
  checkRejected(cube(600, 1), MagFitError::PoorFit);

  std::vector<Vec3> broken = measure(spiral(100, -1.0, 1.0), 0.0, 1);
  broken[10].y = std::numeric_limits<double>::quiet_NaN();
  checkRejected(broken, MagFitError::NonFinite);
}

TEST(calibration_file_round_trip) {
  const std::string path = "imu_test_mag.cal";
  MagCalibration c;
  c.hardIron = {1.0 / 3.0, -25.0, 9e-7};
  c.softIron = distortion();
  saveMagCalibration(path, c);
  const MagCalibration back = loadMagCalibration(path);
  CHECK_NEAR(back.hardIron.x, c.hardIron.x, 0.0);
  CHECK_NEAR(back.hardIron.y, c.hardIron.y, 0.0);
  CHECK_NEAR(back.hardIron.z, c.hardIron.z, 0.0);
  for (std::size_t i = 0; i < 3; ++i)
    for (std::size_t j = 0; j < 3; ++j) CHECK_NEAR(back.softIron(i, j), c.softIron(i, j), 0.0);

  const char* const invalid[] = {
      "",
      "hard_iron 1 2 3\nsoft_iron 1 0 0 0 1 0 0 0 1\n",
      "imu-mag-calibration-v1\nhard_iron 1 2 3\nsoft_iron 1 0 0 0 1 0 0 0\n",
      "imu-mag-calibration-v1\nhard_iron 1 x 3\nsoft_iron 1 0 0 0 1 0 0 0 1\n",
      "imu-mag-calibration-v1\nhard_iron 1 2 3\nsoft_iron 1 0 0 0 1 0 0 0 1 7\n",
      "imu-mag-calibration-v1\nhard_iron 1 2 3\nsoft_iron 0 0 0 0 0 0 0 0 0\n",
  };
  for (const char* const text : invalid) {
    std::ofstream(path) << text;
    CHECK(loadFails(path));
  }
  static_cast<void>(std::remove(path.c_str()));
  CHECK(loadFails(path));

  bool threw = false;
  try {
    saveMagCalibration("/nonexistent-dir/mag.cal", c);
  } catch (const std::runtime_error&) {
    threw = true;
  }
  CHECK(threw);
}
