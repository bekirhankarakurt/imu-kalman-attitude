#include "imu/mag_calibration.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <fstream>
#include <iomanip>
#include <limits>
#include <numeric>
#include <stdexcept>

namespace imu {
namespace {

/// Below this eigenvalue ratio of the 9x9 normal matrix the samples do not determine an ellipsoid.
/// Uniform coverage gives about 0.06, samples within 10 degrees of a plane less than 1e-4.
constexpr double kMinConditioning = 1e-4;

constexpr std::string_view kFileHeader = "imu-mag-calibration-v1";

template <std::size_t N>
struct Eigen {
  std::array<double, N> values{};
  Mat<N, N> vectors;  ///< one eigenvector per column
};

/// Cyclic Jacobi eigenvalue iteration for a symmetric matrix.
template <std::size_t N>
[[nodiscard]] Eigen<N> symmetricEigen(Mat<N, N> a) noexcept {
  constexpr int kMaxSweeps = 50;
  Eigen<N> out;
  out.vectors = identity<N>();
  for (int sweep = 0; sweep < kMaxSweeps; ++sweep) {
    double off = 0.0, diag = 0.0;
    for (std::size_t p = 0; p < N; ++p) {
      diag += a(p, p) * a(p, p);
      for (std::size_t q = p + 1; q < N; ++q) off += a(p, q) * a(p, q);
    }
    if (off <= 1e-30 * diag) break;
    for (std::size_t p = 0; p < N; ++p) {
      for (std::size_t q = p + 1; q < N; ++q) {
        if (a(p, q) == 0.0) continue;
        const double theta = (a(q, q) - a(p, p)) / (2.0 * a(p, q));
        const double t = std::copysign(1.0, theta) / (std::abs(theta) + std::hypot(theta, 1.0));
        const double c = 1.0 / std::hypot(t, 1.0);
        const double s = t * c;
        for (std::size_t k = 0; k < N; ++k) {
          const double kp = a(k, p), kq = a(k, q);
          a(k, p) = c * kp - s * kq;
          a(k, q) = s * kp + c * kq;
        }
        for (std::size_t k = 0; k < N; ++k) {
          const double pk = a(p, k), qk = a(q, k);
          a(p, k) = c * pk - s * qk;
          a(q, k) = s * pk + c * qk;
        }
        for (std::size_t k = 0; k < N; ++k) {
          const double kp = out.vectors(k, p), kq = out.vectors(k, q);
          out.vectors(k, p) = c * kp - s * kq;
          out.vectors(k, q) = s * kp + c * kq;
        }
      }
    }
  }
  for (std::size_t i = 0; i < N; ++i) out.values[i] = a(i, i);
  return out;
}

[[nodiscard]] Vec3 multiply(const Mat3& m, const Vec3& v) noexcept {
  return {m(0, 0) * v.x + m(0, 1) * v.y + m(0, 2) * v.z, m(1, 0) * v.x + m(1, 1) * v.y + m(1, 2) * v.z,
          m(2, 0) * v.x + m(2, 1) * v.y + m(2, 2) * v.z};
}

[[nodiscard]] bool isFinite(const Vec3& v) noexcept {
  return std::isfinite(v.x) && std::isfinite(v.y) && std::isfinite(v.z);
}

struct Sphere {
  Vec3 centre;
  double radius{0.0};
};

/// Centroid of the samples and their RMS distance from it.
[[nodiscard]] Sphere enclosing(const std::vector<Vec3>& samples) noexcept {
  const auto n = static_cast<double>(samples.size());
  Sphere s;
  s.centre = std::accumulate(samples.begin(), samples.end(), Vec3{}) / n;
  const double sum = std::accumulate(samples.begin(), samples.end(), 0.0, [&s](double acc, const Vec3& m) {
    const Vec3 d = m - s.centre;
    return acc + dot(d, d);
  });
  s.radius = std::sqrt(sum / n);
  return s;
}

/// Quadric u'Au + 2b'u = 1.
struct Quadric {
  Mat3 a;
  Vec3 b;
};

/// Least-squares quadric through the samples, in coordinates centred and scaled by `frame`.
/// The centroid lies strictly inside any ellipsoid through the samples, so the constant term of
/// the quadric cannot vanish and fixing it to 1 is safe.
[[nodiscard]] std::optional<Quadric> fitQuadric(const std::vector<Vec3>& samples, const Sphere& frame) {
  constexpr std::size_t kTerms = 9;
  const auto n = static_cast<double>(samples.size());
  Mat<kTerms, kTerms> normal;
  std::array<double, kTerms> rhs{};
  for (const Vec3& m : samples) {
    const Vec3 u = (m - frame.centre) / frame.radius;
    const std::array<double, kTerms> row{u.x * u.x,       u.y * u.y,       u.z * u.z,
                                         2.0 * u.x * u.y, 2.0 * u.x * u.z, 2.0 * u.y * u.z,
                                         2.0 * u.x,       2.0 * u.y,       2.0 * u.z};
    for (std::size_t i = 0; i < kTerms; ++i) {
      rhs[i] += row[i] / n;
      for (std::size_t j = 0; j < kTerms; ++j) normal(i, j) += row[i] * row[j] / n;
    }
  }

  const Eigen<kTerms> eig = symmetricEigen(normal);
  const auto [lo, hi] = std::minmax_element(eig.values.begin(), eig.values.end());
  if (!(*lo > kMinConditioning * *hi)) return std::nullopt;

  std::array<double, kTerms> p{};
  for (std::size_t k = 0; k < kTerms; ++k) {
    double projection = 0.0;
    for (std::size_t i = 0; i < kTerms; ++i) projection += eig.vectors(i, k) * rhs[i];
    for (std::size_t i = 0; i < kTerms; ++i) p[i] += eig.vectors(i, k) * projection / eig.values[k];
  }

  Quadric q;
  q.a(0, 0) = p[0];
  q.a(1, 1) = p[1];
  q.a(2, 2) = p[2];
  q.a(0, 1) = q.a(1, 0) = p[3];
  q.a(0, 2) = q.a(2, 0) = p[4];
  q.a(1, 2) = q.a(2, 1) = p[5];
  q.b = {p[6], p[7], p[8]};
  return q;
}

struct Ellipsoid {
  MagCalibration calibration;
  double radius{0.0};  ///< geometric mean of the semi-axes
};

/// Converts the quadric to a calibration; nullopt if it is not an ellipsoid.
[[nodiscard]] std::optional<Ellipsoid> toEllipsoid(const Quadric& q, const Sphere& frame) {
  const Eigen<3> eig = symmetricEigen(q.a);
  if (!std::all_of(eig.values.begin(), eig.values.end(), [](double v) { return v > 0.0; })) return std::nullopt;
  const std::optional<Mat3> inv = inverse(q.a);
  if (!inv) return std::nullopt;

  const Vec3 centre = multiply(*inv, q.b) * -1.0;
  const double level = 1.0 + dot(centre, multiply(q.a, centre));
  std::array<double, 3> axes{};
  for (std::size_t i = 0; i < 3; ++i) axes[i] = std::sqrt(level / eig.values[i]);
  const double mean = std::cbrt(axes[0] * axes[1] * axes[2]);

  Ellipsoid e;
  e.radius = mean * frame.radius;
  e.calibration.hardIron = frame.centre + centre * frame.radius;
  for (std::size_t i = 0; i < 3; ++i) {
    for (std::size_t j = 0; j < 3; ++j) {
      double sum = 0.0;
      for (std::size_t k = 0; k < 3; ++k) sum += eig.vectors(i, k) * eig.vectors(j, k) * mean / axes[k];
      e.calibration.softIron(i, j) = sum;
    }
  }
  return e;
}

/// RMS deviation of the vector lengths from their mean, relative to that mean.
[[nodiscard]] double relativeSpread(const std::vector<Vec3>& samples) noexcept {
  const auto n = static_cast<double>(samples.size());
  double mean = 0.0, square = 0.0;
  for (const Vec3& m : samples) {
    mean += m.norm() / n;
    square += dot(m, m) / n;
  }
  return mean > 0.0 ? std::sqrt(std::max(0.0, square - mean * mean)) / mean : 0.0;
}

/// Fills in the residual and the directional coverage of the calibrated samples.
void assess(const std::vector<Vec3>& samples, const Ellipsoid& e, MagFitQuality& quality) {
  const auto n = static_cast<double>(samples.size());
  double squares = 0.0;
  Vec3 mean;
  Mat3 moment;
  for (const Vec3& m : samples) {
    const Vec3 c = e.calibration.apply(m);
    const double length = c.norm();
    const double relative = length / e.radius - 1.0;
    squares += relative * relative / n;
    if (length <= 0.0) continue;
    const Vec3 d = c / length;
    mean += d / n;
    const std::array<double, 3> v{d.x, d.y, d.z};
    for (std::size_t i = 0; i < 3; ++i)
      for (std::size_t j = 0; j < 3; ++j) moment(i, j) += v[i] * v[j] / n;
  }
  const std::array<double, 3> mu{mean.x, mean.y, mean.z};
  for (std::size_t i = 0; i < 3; ++i)
    for (std::size_t j = 0; j < 3; ++j) moment(i, j) -= mu[i] * mu[j];

  const Eigen<3> eig = symmetricEigen(moment);
  quality.fieldStrength = e.radius;
  quality.residual = std::sqrt(squares);
  // The variance along each axis is 1/3 for a uniform sphere.
  quality.coverage = std::clamp(3.0 * *std::min_element(eig.values.begin(), eig.values.end()), 0.0, 1.0);
}

}  // namespace

Vec3 MagCalibration::apply(const Vec3& raw) const noexcept { return multiply(softIron, raw - hardIron); }

std::string_view toString(MagFitError e) noexcept {
  switch (e) {
    case MagFitError::None: return "no error";
    case MagFitError::TooFewSamples: return "too few magnetometer samples";
    case MagFitError::NonFinite: return "magnetometer samples are not finite";
    case MagFitError::PoorCoverage: return "poor coverage; turn the device through more orientations";
    case MagFitError::NotEllipsoid: return "samples do not lie on an ellipsoid";
    case MagFitError::PoorFit: return "samples scatter too far from an ellipsoid; the device barely moved or the field was disturbed";
  }
  return "unknown error";
}

MagFitResult fitMagCalibration(const std::vector<Vec3>& samples) {
  MagFitResult result;
  result.quality.samples = samples.size();
  const auto fail = [&result](MagFitError e) {
    result.error = e;
    return result;
  };

  if (samples.size() < kMagMinSamples) return fail(MagFitError::TooFewSamples);
  if (!std::all_of(samples.begin(), samples.end(), isFinite)) return fail(MagFitError::NonFinite);
  result.quality.rawSpread = relativeSpread(samples);

  const Sphere frame = enclosing(samples);
  if (!std::isfinite(frame.radius)) return fail(MagFitError::NonFinite);
  if (!(frame.radius > 0.0)) return fail(MagFitError::PoorCoverage);
  const std::optional<Quadric> quadric = fitQuadric(samples, frame);
  if (!quadric) return fail(MagFitError::PoorCoverage);
  const std::optional<Ellipsoid> ellipsoid = toEllipsoid(*quadric, frame);
  if (!ellipsoid) return fail(MagFitError::NotEllipsoid);

  assess(samples, *ellipsoid, result.quality);
  if (!(result.quality.residual <= kMagMaxResidual)) return fail(MagFitError::PoorFit);
  if (!(result.quality.coverage >= kMagMinCoverage)) return fail(MagFitError::PoorCoverage);
  result.calibration = ellipsoid->calibration;
  return result;
}

void saveMagCalibration(const std::string& path, const MagCalibration& calibration) {
  std::ofstream file(path);
  const Vec3& h = calibration.hardIron;
  const Mat3& s = calibration.softIron;
  file << kFileHeader << '\n' << std::setprecision(std::numeric_limits<double>::max_digits10);
  file << "hard_iron " << h.x << ' ' << h.y << ' ' << h.z << '\n';
  file << "soft_iron";
  for (std::size_t i = 0; i < 3; ++i)
    for (std::size_t j = 0; j < 3; ++j) file << ' ' << s(i, j);
  file << '\n';
  file.close();
  if (!file) throw std::runtime_error("cannot write '" + path + "'");
}

MagCalibration loadMagCalibration(const std::string& path) {
  std::ifstream file(path);
  if (!file) throw std::runtime_error("cannot open '" + path + "'");

  MagCalibration c;
  std::string header, hardKey, softKey, extra;
  file >> header >> hardKey >> c.hardIron.x >> c.hardIron.y >> c.hardIron.z >> softKey;
  for (std::size_t i = 0; i < 3; ++i)
    for (std::size_t j = 0; j < 3; ++j) file >> c.softIron(i, j);
  const bool complete = !file.fail() && !(file >> extra);
  if (!complete || header != kFileHeader || hardKey != "hard_iron" || softKey != "soft_iron" ||
      !inverse(c.softIron))
    throw std::runtime_error("'" + path + "' is not a magnetometer calibration file");
  return c;
}

}  // namespace imu
