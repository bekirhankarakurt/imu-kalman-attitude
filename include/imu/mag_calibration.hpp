#pragma once

#include <cstddef>
#include <cstdint>
#include <optional>
#include <string>
#include <string_view>
#include <vector>

#include "imu/math.hpp"

namespace imu {

/// Maps a raw magnetometer reading onto a sphere centred on the origin:
/// corrected = softIron * (raw - hardIron).
struct MagCalibration {
  Vec3 hardIron;                    ///< offset, in the unit of the raw samples
  Mat3 softIron{identity<3>()};     ///< symmetric, determinant 1, so the field keeps its scale

  [[nodiscard]] Vec3 apply(const Vec3& raw) const noexcept;
};

/// How well the calibrated samples fit a sphere and how much of it they cover.
struct MagFitQuality {
  std::size_t samples{0};
  double fieldStrength{0.0};    ///< radius of the calibrated sphere, in the unit of the raw samples
  double rawSpread{0.0};        ///< RMS deviation of |raw| from its mean, relative to that mean
  double residual{0.0};         ///< RMS deviation of |corrected| from fieldStrength, relative
  double coverage{0.0};         ///< 0 for directions in one plane, 1 for a uniformly covered sphere
};

enum class MagFitError : std::uint8_t {
  None,
  TooFewSamples,
  NonFinite,
  PoorCoverage,
  NotEllipsoid,
  PoorFit
};

/// Explains the error in a sentence fragment suitable for an error message.
[[nodiscard]] std::string_view toString(MagFitError e) noexcept;

inline constexpr std::size_t kMagMinSamples = 50;
inline constexpr double kMagMinCoverage = 0.1;
inline constexpr double kMagMaxResidual = 0.1;

struct MagFitResult {
  std::optional<MagCalibration> calibration;  ///< set only when error is None
  MagFitQuality quality;                      ///< filled in as far as the fit got
  MagFitError error{MagFitError::None};
};

/// Least-squares ellipsoid fit to samples recorded while turning the device through many
/// orientations in a constant field. The rotation part of the soft-iron distortion cannot be
/// observed from the magnetometer alone, so the symmetric correction is returned.
[[nodiscard]] MagFitResult fitMagCalibration(const std::vector<Vec3>& samples);

/// Writes a calibration as text. Throws std::runtime_error if the file cannot be written.
void saveMagCalibration(const std::string& path, const MagCalibration& calibration);

/// Reads a file written by saveMagCalibration. Throws std::runtime_error if it is missing or invalid.
[[nodiscard]] MagCalibration loadMagCalibration(const std::string& path);

}  // namespace imu
