#include <gtest/gtest.h>
#include <gmock/gmock.h>

#include <iomanip>
#include <memory>
#include <optional>
#include <sstream>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

#include "common/decimal.hpp"
#include "common/spatial/attitude-utils.hpp"

#include "scope/attitude/attitude.hpp"
#include "scope/catalog/catalog.hpp"
#include "scope/command-line/execution/executors.hpp"
#include "scope/command-line/parsing/options.hpp"
#include "scope/common/style.hpp"
#include "scope/distortion/distortion.hpp"
#include "scope/noise-filter/noise-filter.hpp"
#include "scope/optimization/calibration-fit.hpp"
#include "scope/optimization/optimization.hpp"
#include "scope/projection/projection.hpp"
#include "scope/star-centroid/star-centroid.hpp"

#include "test/scope/common/cameras.hpp"
#include "test/scope/common/test-files.hpp"

namespace scope {

namespace {

/// An optimization stage that returns a fixed result.
class FixedResultOptimization : public OptimizationAlgorithm {
 public:
    explicit FixedResultOptimization(const CalibrationResult &result) : result_(result) {}

    CalibrationResult Run(const CentroidObservations &) override { return result_; }

 private:
    const CalibrationResult result_;
};

/// The camera the tests' star images are drawn for.
CameraParameters TestCamera() {
    return PinholeCamera(DECIMAL(100.0), DECIMAL(100.0), DECIMAL(32.0), DECIMAL(32.0));
}

/// An executor over options' images with the real first two stages. With no
/// optimization given, the fit starts from TestCamera.
PrimaryScopePipelineExecutor MakeExecutor(RecalibrationOptions options,
                                          Catalog catalog = {},
                                          std::unique_ptr<OptimizationAlgorithm> optimization = nullptr) {
    const std::vector<found::Quaternion> attitudes(options.starImages.size(), found::Quaternion::Identity());
    std::unique_ptr<StarCentroidAlgorithm> starAlgorithm =
        std::make_unique<ROIFilterAlgorithm>(options, TestCamera(), std::move(catalog), attitudes);
    if (!optimization) {
        optimization = std::make_unique<LMAOptimizationAlgorithm>(TestCamera(), FitSettings());
    }
    return PrimaryScopePipelineExecutor(
        std::move(options), std::make_unique<DarkScreenFilter>(), std::move(starAlgorithm), std::move(optimization));
}

}  // namespace

// The sanitizer fails this test if the executor does not free the images in
// its options.
TEST(ExecutorsTest, RunsPipelineAndWritesOutputs) {
    std::vector<unsigned char> dark = FlatPixels(kWidth, kHeight, 10);
    std::vector<unsigned char> star = dark;
    PaintStar(&star, kWidth, 40, 36);
    TempFile attitudes("executors-refined-attitudes.txt", "");
    TempFile residuals("executors-residuals.csv", "");
    TempFile distortionMap("executors-distortion-map.csv", "");

    RecalibrationOptions options;
    options.darkFrames = {MallocImage(kWidth, kHeight, dark), MallocImage(kWidth, kHeight, dark)};
    options.starImages = {MallocImage(kWidth, kHeight, star)};
    options.outputAttitudesPath = attitudes.Path();
    options.outputResidualsPath = residuals.Path();
    options.outputDistortionMapPath = distortionMap.Path();
    // Under identity attitude this direction projects to (40, 36).
    Catalog catalog;
    catalog.push_back(CatalogStar{found::Vec3(DECIMAL(0.08), DECIMAL(0.04), DECIMAL(1.0)).normalized(), 200, 17});
    PrimaryScopePipelineExecutor executor = MakeExecutor(std::move(options), std::move(catalog));

    testing::internal::CaptureStdout();
    executor.ExecutePipeline();
    executor.OutputResults();
    const std::string output = testing::internal::GetCapturedStdout();

    EXPECT_THAT(output, testing::HasSubstr("Star image 0: 1 of 1 centroids kept"));
    // One star is too few to fit, so the prior is printed, unconverged.
    EXPECT_THAT(output, testing::HasSubstr("converged: no after 0 iterations\n"));
    EXPECT_THAT(output, testing::HasSubstr("focal-length-x: 100 +/- nan\n"));
    EXPECT_THAT(output, testing::HasSubstr("residual-rms: 0 px over 0 observations (1 not used)\n"));

    const std::vector<found::Quaternion> written = LoadAttitudes(attitudes.Path());
    ASSERT_EQ(written.size(), 1u);
    EXPECT_NEAR(written[0].w(), DECIMAL(1.0), DECIMAL(1e-12));
    const std::string csv = ReadFile(residuals.Path());
    EXPECT_THAT(csv,
                testing::StartsWith("image,star,measured_u,measured_v,predicted_u,predicted_v,residual_u,residual_v,"
                                    "inlier\n0,17,40,36,40,36,"));
    EXPECT_THAT(csv, testing::EndsWith(",0\n"));
    // The prior has no distortion: a 3 x 3 grid of zero corrections.
    EXPECT_THAT(output, testing::HasSubstr("distortion-map: max 0 px, rms 0 px over 9 grid points\n"));
    EXPECT_EQ(ReadFile(distortionMap.Path()),
              "u,v,du,dv\n0,0,0,0\n32,0,0,0\n63,0,0,0\n0,32,0,0\n32,32,0,0\n63,32,0,0\n0,63,0,0\n32,63,0,0\n"
              "63,63,0,0\n");
}

// The map is of the fitted camera, not the prior.
TEST(ExecutorsTest, WritesDistortionMapOfFittedCamera) {
    CalibrationResult result;
    result.camera = TestCamera();
    result.camera.k1 = DECIMAL(-0.1);
    std::vector<unsigned char> dark = FlatPixels(kWidth, kHeight, 10);
    TempFile distortionMap("executors-fitted-distortion-map.csv", "");

    RecalibrationOptions options;
    options.darkFrames = {MallocImage(kWidth, kHeight, dark)};
    options.outputDistortionMapPath = distortionMap.Path();
    PrimaryScopePipelineExecutor executor =
        MakeExecutor(std::move(options), {}, std::make_unique<FixedResultOptimization>(result));

    testing::internal::CaptureStdout();
    executor.ExecutePipeline();
    executor.OutputResults();
    testing::internal::GetCapturedStdout();

    // Barrel distortion pulls the corner inward, so undistorting pushes it out.
    const std::optional<found::Vec2> corner = UndistortPixel(found::Vec2{DECIMAL(0.0), DECIMAL(0.0)}, result.camera);
    ASSERT_TRUE(corner.has_value());
    EXPECT_LT(corner->x(), DECIMAL(-0.5));
    std::ostringstream row;
    row << std::setprecision(10) << "u,v,du,dv\n0,0," << corner->x() << "," << corner->y() << "\n";
    EXPECT_THAT(ReadFile(distortionMap.Path()), testing::StartsWith(row.str()));
}

// A fit whose distortion folds back inside the sensor: k1 = -1 has no
// preimage for distorted radii above 0.385, which the corners (0.44 and up)
// are past and the edge midpoints (0.31 and 0.32) are not.
TEST(ExecutorsTest, DistortionMapReportsPixelsThatCannotBeUndistorted) {
    CalibrationResult result;
    result.camera = TestCamera();
    result.camera.k1 = DECIMAL(-1.0);
    std::vector<unsigned char> dark = FlatPixels(kWidth, kHeight, 10);
    TempFile distortionMap("executors-folding-distortion-map.csv", "");

    RecalibrationOptions options;
    options.darkFrames = {MallocImage(kWidth, kHeight, dark)};
    options.outputDistortionMapPath = distortionMap.Path();
    PrimaryScopePipelineExecutor executor =
        MakeExecutor(std::move(options), {}, std::make_unique<FixedResultOptimization>(result));

    testing::internal::CaptureStdout();
    executor.ExecutePipeline();
    executor.OutputResults();
    const std::string output = testing::internal::GetCapturedStdout();

    // The summary covers only the five points that have a correction.
    EXPECT_THAT(output,
                testing::HasSubstr("distortion-map: max 5.11 px, rms 4.29 px over 5 grid points "
                                   "(4 could not be undistorted)\n"));
    const std::string csv = ReadFile(distortionMap.Path());
    EXPECT_THAT(csv, testing::StartsWith("u,v,du,dv\n0,0,,\n"));
    EXPECT_THAT(csv, testing::HasSubstr("\n32,32,0,0\n"));
    EXPECT_THAT(csv, testing::EndsWith("\n63,63,,\n"));
}

// The sensor size is the dark frame's, so the map needs no star image. The
// frame is wider than it is tall, so a swapped width and height would show.
TEST(ExecutorsTest, DistortionMapTakesSensorSizeFromDarkFrame) {
    constexpr int kDarkHeight = 33;
    std::vector<unsigned char> dark = FlatPixels(kWidth, kDarkHeight, 10);
    TempFile distortionMap("executors-dark-frame-distortion-map.csv", "");
    RecalibrationOptions options;
    options.darkFrames = {MallocImage(kWidth, kDarkHeight, dark)};
    options.outputDistortionMapPath = distortionMap.Path();
    PrimaryScopePipelineExecutor executor = MakeExecutor(std::move(options));

    testing::internal::CaptureStdout();
    executor.ExecutePipeline();
    executor.OutputResults();
    const std::string output = testing::internal::GetCapturedStdout();

    // Columns 0, 32, 63; rows 0, 32. With nothing to fit, the map is the prior's.
    EXPECT_THAT(output, testing::HasSubstr("distortion-map: max 0 px, rms 0 px over 6 grid points\n"));
    EXPECT_EQ(ReadFile(distortionMap.Path()),
              "u,v,du,dv\n0,0,0,0\n32,0,0,0\n63,0,0,0\n0,32,0,0\n32,32,0,0\n63,32,0,0\n");
}

TEST(ExecutorsTest, UnwritableOutputThrows) {
    std::vector<unsigned char> dark = FlatPixels(kWidth, kHeight, 10);
    RecalibrationOptions options;
    options.darkFrames = {MallocImage(kWidth, kHeight, dark)};
    options.outputResidualsPath = std::string(kMissingDirectory) + "residuals.csv";
    PrimaryScopePipelineExecutor executor = MakeExecutor(std::move(options));

    testing::internal::CaptureStdout();
    executor.ExecutePipeline();
    EXPECT_THROW(executor.OutputResults(), std::runtime_error);
    testing::internal::GetCapturedStdout();
}

// The values are exactly representable, so they print the same in double and
// float builds.
TEST(ExecutorsTest, PrintsCalibrationResult) {
    CalibrationResult result;
    result.converged = true;
    result.camera.focalLengthX = DECIMAL(2543.125);
    result.camera.alpha = DECIMAL(0.5);
    result.camera.focalLengthY = DECIMAL(2541.75);
    result.camera.principalX = DECIMAL(1295.5);
    result.camera.principalY = DECIMAL(1023.5);
    result.camera.k1 = DECIMAL(-0.25);
    result.camera.k2 = DECIMAL(0.125);
    result.camera.k3 = DECIMAL(-0.0625);
    result.camera.p1 = DECIMAL(0.03125);
    result.camera.p2 = DECIMAL(-0.015625);
    result.estimated = {true, true, true, false, true, true, true, true, true, true};
    result.uncertainty.focalLengthX = DECIMAL(0.5);
    result.uncertainty.k1 = DECIMAL(0.00125);
    result.residuals = {found::Vec2(DECIMAL(0.25), DECIMAL(-0.25)),
                        found::Vec2(DECIMAL(-0.25), DECIMAL(0.25)),
                        found::Vec2(DECIMAL(9.0), DECIMAL(9.0))};
    result.inliers = {true, true, false};
    result.residualRms = DECIMAL(0.25);
    result.residualStatistics.mean = DECIMAL(0.0625);
    result.residualStatistics.standardDeviation = DECIMAL(0.25);
    result.residualStatistics.skewness = DECIMAL(-0.5);
    result.residualStatistics.kurtosis = DECIMAL(3.5);
    result.iterations = 7;
    // 10 arcsec about camera +z.
    result.alignmentCorrection =
        AttitudeCorrection(found::Vec3(DECIMAL(0.0), DECIMAL(0.0), found::ArcSecToRad(DECIMAL(10.0))));

    // No star images: the first two stages have nothing to find, and the fixed
    // result is what reaches the output.
    std::vector<unsigned char> dark = FlatPixels(kWidth, kHeight, 10);
    RecalibrationOptions options;
    options.darkFrames = {MallocImage(kWidth, kHeight, dark)};
    options.observationEpoch = DECIMAL(2026.5);
    PrimaryScopePipelineExecutor executor =
        MakeExecutor(std::move(options), {}, std::make_unique<FixedResultOptimization>(result));

    testing::internal::CaptureStdout();
    executor.ExecutePipeline();
    executor.OutputResults();
    const std::string output = testing::internal::GetCapturedStdout();

    EXPECT_THAT(output, testing::HasSubstr("converged: yes after 7 iterations\n"));
    EXPECT_THAT(output, testing::HasSubstr("observation-epoch: 2026.5\n"));
    EXPECT_THAT(output, testing::HasSubstr("focal-length-x: 2543.125 +/- 0.5\n"));
    EXPECT_THAT(output, testing::HasSubstr("alpha: 0.5 +/- 0\n"));
    EXPECT_THAT(output, testing::HasSubstr("focal-length-y: 2541.75 +/- 0\n"));
    EXPECT_THAT(output, testing::HasSubstr("principal-point-x: 1295.5 (fixed)\n"));
    EXPECT_THAT(output, testing::HasSubstr("principal-point-y: 1023.5 +/- 0\n"));
    EXPECT_THAT(output, testing::HasSubstr("k1: -0.25 +/- 0.00125\n"));
    EXPECT_THAT(output, testing::HasSubstr("k2: 0.125 +/- 0\n"));
    EXPECT_THAT(output, testing::HasSubstr("k3: -0.0625 +/- 0\n"));
    EXPECT_THAT(output, testing::HasSubstr("p1: 0.03125 +/- 0\n"));
    EXPECT_THAT(output, testing::HasSubstr("p2: -0.015625 +/- 0\n"));
    EXPECT_THAT(output, testing::HasSubstr("residual-rms: 0.25 px over 2 observations (1 not used)\n"));
    EXPECT_THAT(output,
                testing::HasSubstr("residual-statistics: mean 0.0625 px, std 0.25 px, skewness -0.5, kurtosis 3.5 "
                                   "(3 is gaussian)\n"));
    EXPECT_THAT(output, testing::HasSubstr("alignment-correction: 0 0 10 arcsec"));
    EXPECT_THAT(output,
                testing::HasSubstr("as-prior: --focal-length-x 2543.125 --alpha 0.5 --focal-length-y 2541.75 "
                                   "--principal-point-x 1295.5 --principal-point-y 1023.5 --k1 -0.25 --k2 0.125 "
                                   "--k3 -0.0625 --p1 0.03125 --p2 -0.015625\n"));
}

}  // namespace scope
