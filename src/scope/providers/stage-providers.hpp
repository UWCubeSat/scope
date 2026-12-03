#ifndef SRC_SCOPE_PROVIDERS_STAGE_PROVIDERS_HPP_
#define SRC_SCOPE_PROVIDERS_STAGE_PROVIDERS_HPP_

#include <algorithm>
#include <cstddef>
#include <memory>
#include <sstream>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

#include "common/decimal.hpp"
#include "common/spatial/attitude-utils.hpp"

#include "scope/attitude/attitude.hpp"
#include "scope/catalog/catalog.hpp"
#include "scope/command-line/parsing/options.hpp"
#include "scope/noise-filter/noise-filter.hpp"
#include "scope/optimization/calibration-fit.hpp"
#include "scope/optimization/optimization.hpp"
#include "scope/projection/projection.hpp"
#include "scope/star-centroid/star-centroid.hpp"

namespace scope {

/**
 * Builds the prior camera parameters from the command-line options. Validate
 * them or fill in defaults here.
 *
 * @param options Parsed recalibration options.
 *
 * @return The prior intrinsics and distortion coefficients.
 */
inline CameraParameters ProvideCameraParameters(const RecalibrationOptions &options) {
    // A zero focal length projects every star onto the principal point, so
    // stage 2 would quietly find nothing, and no pixel can be undistorted
    // for the distortion map.
    const bool focalLengthUsed = !options.starImages.empty() || !options.outputDistortionMapPath.empty();
    if (focalLengthUsed && !(options.focalLengthX > DECIMAL(0.0) && options.focalLengthY > DECIMAL(0.0))) {
        throw std::runtime_error("--focal-length-x and --focal-length-y must be positive");
    }

    CameraParameters camera;
    camera.focalLengthX = options.focalLengthX;
    camera.alpha = options.alpha;
    camera.focalLengthY = options.focalLengthY;
    camera.principalX = options.principalX;
    camera.principalY = options.principalY;
    camera.k1 = options.k1;
    camera.k2 = options.k2;
    camera.k3 = options.k3;
    camera.p1 = options.p1;
    camera.p2 = options.p2;
    return camera;
}

/**
 * Loads the star catalog, with its stars moved to the observation epoch.
 *
 * @param options Parsed recalibration options.
 *
 * @return The catalog at --observation-epoch.
 *
 * @throws std::runtime_error if --observation-epoch is outside kMinEpoch to
 *         kMaxEpoch, or the catalog cannot be loaded (see LoadBsc).
 */
inline Catalog ProvideCatalog(const RecalibrationOptions &options) {
    // LoadBsc refuses the same epochs, but cannot name the flag.
    if (!(options.observationEpoch >= kMinEpoch && options.observationEpoch <= kMaxEpoch)) {
        std::ostringstream message;
        message << "--observation-epoch must be a Julian year from " << kMinEpoch << " to " << kMaxEpoch << ", not "
                << options.observationEpoch;
        throw std::runtime_error(message.str());
    }
    return LoadBsc(options.catalogPath, options.observationEpoch);
}

/**
 * Selects a NoiseFilterAlgorithm implementation for the run.
 *
 * @param options Parsed recalibration options.
 *
 * @return The chosen NoiseFilterAlgorithm.
 */
inline std::unique_ptr<NoiseFilterAlgorithm> ProvideNoiseFilterAlgorithm(
    [[maybe_unused]] const RecalibrationOptions &options) {
    return std::make_unique<DarkScreenFilter>();
}

/**
 * Supplies the prior attitude for each star image.
 *
 * Swap in a different source (a star tracker, a plate solver) here. The
 * attitudes returned must be in SCOPE's camera frame, so one from LOST has to
 * go through LostAttitudeToScopeFrame first.
 *
 * @param options Parsed recalibration options.
 *
 * @return One attitude per star image, in star-image order.
 *
 * @throws std::runtime_error if there are star images but no attitudes file,
 *         or the attitudes file cannot be read.
 */
inline std::vector<found::Quaternion> ProvideAttitudes(const RecalibrationOptions &options) {
    if (options.attitudesPath.empty()) {
        if (!options.starImages.empty()) {
            throw std::runtime_error("No attitudes given: --attitudes needs one attitude per star image");
        }
        return {};
    }
    return LoadAttitudes(options.attitudesPath);
}

/**
 * Selects a StarCentroidAlgorithm implementation for the run.
 *
 * @param options Parsed recalibration options.
 * @param camera The prior camera parameters.
 * @param catalog The star catalog.
 * @param attitudes One prior attitude per star image.
 *
 * @return The chosen StarCentroidAlgorithm.
 */
inline std::unique_ptr<StarCentroidAlgorithm> ProvideStarCentroidAlgorithm(const RecalibrationOptions &options,
                                                                           const CameraParameters &camera,
                                                                           Catalog catalog,
                                                                           std::vector<found::Quaternion> attitudes) {
    return std::make_unique<ROIFilterAlgorithm>(options, camera, std::move(catalog), std::move(attitudes));
}

/**
 * Builds the fit settings from the command-line options.
 *
 * @param options Parsed recalibration options.
 *
 * @return The settings for FitCalibration.
 *
 * @throws std::runtime_error if --fixed-parameters names an unknown parameter,
 *         --attitude-correction is not 'per-image' or 'shared',
 *         --outlier-threshold is negative or --max-iterations is below 1.
 */
inline FitSettings ProvideFitSettings(const RecalibrationOptions &options) {
    FitSettings settings;

    settings.estimate.fill(true);
    std::string names = options.fixedParameters;
    std::replace(names.begin(), names.end(), ',', ' ');
    std::istringstream list(names);
    std::string name;
    while (list >> name) {
        if (name == "none") {
            continue;
        }
        if (name == "all") {
            settings.estimate.fill(false);
            continue;
        }
        const auto match = std::find(kCameraParameterNames.begin(), kCameraParameterNames.end(), name);
        if (match == kCameraParameterNames.end()) {
            throw std::runtime_error("--fixed-parameters: unknown camera parameter '" + name + "'");
        }
        settings.estimate[static_cast<std::size_t>(match - kCameraParameterNames.begin())] = false;
    }

    if (options.attitudeCorrection == "per-image") {
        settings.attitudeModel = AttitudeCorrectionModel::kPerImage;
    } else if (options.attitudeCorrection == "shared") {
        settings.attitudeModel = AttitudeCorrectionModel::kShared;
    } else {
        throw std::runtime_error("--attitude-correction must be 'per-image' or 'shared', not '" +
                                 options.attitudeCorrection + "'");
    }

    if (!(options.outlierThreshold >= DECIMAL(0.0))) {
        throw std::runtime_error("--outlier-threshold must not be negative");
    }
    settings.outlierThreshold = options.outlierThreshold;
    if (options.maxIterations < 1) {
        throw std::runtime_error("--max-iterations must be at least 1");
    }
    settings.maxIterations = options.maxIterations;

    return settings;
}

/**
 * Selects an OptimizationAlgorithm implementation for the run.
 *
 * @param options Parsed recalibration options.
 * @param camera The prior camera parameters.
 *
 * @return The chosen OptimizationAlgorithm.
 */
inline std::unique_ptr<OptimizationAlgorithm> ProvideOptimizationAlgorithm(const RecalibrationOptions &options,
                                                                           const CameraParameters &camera) {
    return std::make_unique<LMAOptimizationAlgorithm>(camera, ProvideFitSettings(options));
}

}  // namespace scope

#endif  // SRC_SCOPE_PROVIDERS_STAGE_PROVIDERS_HPP_
