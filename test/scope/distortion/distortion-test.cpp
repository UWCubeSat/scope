#include <gtest/gtest.h>

#include <optional>
#include <stdexcept>
#include <string>
#include <vector>

#include "common/decimal.hpp"
#include "common/spatial/attitude-utils.hpp"

#include "scope/distortion/distortion.hpp"
#include "scope/projection/projection.hpp"

#include "test/scope/common/cameras.hpp"

namespace scope {

namespace {

/// A small pinhole camera with no distortion or skew.
CameraParameters SmallPinholeCamera() {
    return PinholeCamera(DECIMAL(100.0), DECIMAL(120.0), DECIMAL(32.0), DECIMAL(24.0));
}

/// A camera whose radial distortion folds back at r = 1/sqrt(3), so that
/// distorted radii above 2 / (3 sqrt(3)) ~ 0.385 have no preimage.
CameraParameters FoldingCamera() {
    CameraParameters camera = SmallPinholeCamera();
    camera.focalLengthY = DECIMAL(100.0);
    camera.principalX = DECIMAL(0.0);
    camera.principalY = DECIMAL(0.0);
    camera.k1 = DECIMAL(-1.0);
    return camera;
}

found::Vec2 Distort(const found::Vec2 &ideal, const CameraParameters &camera) {
    return BrownDistort(ideal, camera.k1, camera.k2, camera.k3, camera.p1, camera.p2);
}

/// Raw pixels spread over a sensor, corners included.
std::vector<found::Vec2> SensorPixels(int width, int height) {
    std::vector<found::Vec2> pixels;
    for (int i = 0; i <= 4; ++i) {
        for (int j = 0; j <= 4; ++j) {
            pixels.push_back(found::Vec2{DECIMAL(width - 1) * DECIMAL(i) / DECIMAL(4.0),
                                         DECIMAL(height - 1) * DECIMAL(j) / DECIMAL(4.0)});
        }
    }
    return pixels;
}

const decimal kPixelTol = DECIMAL(1e-6);

}  // namespace

// Undistorting a distorted point recovers it, for both the real lens and the
// paper's camera, across each one's whole field of view.
TEST(BrownUndistortTest, InvertsBrownDistort) {
    struct Case {
        CameraParameters camera;
        int width;
        int height;
    };
    const Case cases[] = {{DatasheetCamera(), kSensorWidth, kSensorHeight},
                          {PaperCamera(), kPaperSensorWidth, kPaperSensorHeight}};
    for (const Case &c : cases) {
        // Half the field of view on the normalized image plane.
        const decimal halfX = DECIMAL(c.width) / (DECIMAL(2.0) * c.camera.focalLengthX);
        const decimal halfY = DECIMAL(c.height) / (DECIMAL(2.0) * c.camera.focalLengthY);
        for (int i = -4; i <= 4; ++i) {
            for (int j = -4; j <= 4; ++j) {
                const found::Vec2 ideal{halfX * DECIMAL(i) / DECIMAL(4.0), halfY * DECIMAL(j) / DECIMAL(4.0)};

                const std::optional<found::Vec2> recovered = BrownUndistort(Distort(ideal, c.camera), c.camera);

                ASSERT_TRUE(recovered.has_value());
                EXPECT_NEAR(recovered->x(), ideal.x(), DECIMAL(1e-12));
                EXPECT_NEAR(recovered->y(), ideal.y(), DECIMAL(1e-12));
            }
        }
    }
}

// With no distortion the first Newton step lands on the answer.
TEST(BrownUndistortTest, IdentityWithoutDistortion) {
    const found::Vec2 point{DECIMAL(0.25), DECIMAL(-0.4)};
    const std::optional<found::Vec2> recovered = BrownUndistort(point, SmallPinholeCamera(), 1);
    ASSERT_TRUE(recovered.has_value());
    EXPECT_EQ(*recovered, point);
}

// A distorted radius past the fold has no preimage on the near branch.
TEST(BrownUndistortTest, RejectsPointsPastTheFold) {
    EXPECT_FALSE(BrownUndistort(found::Vec2{DECIMAL(1.0), DECIMAL(0.0)}, FoldingCamera()).has_value());
    // Inside the fold it still works.
    const found::Vec2 ideal{DECIMAL(0.3), DECIMAL(0.0)};
    const std::optional<found::Vec2> recovered = BrownUndistort(Distort(ideal, FoldingCamera()), FoldingCamera());
    ASSERT_TRUE(recovered.has_value());
    EXPECT_NEAR(recovered->x(), ideal.x(), DECIMAL(1e-12));
}

// Just past the peak of the distorted radius (0.385), the start is still on
// the near branch and it is an iterate that reaches the fold.
TEST(BrownUndistortTest, RejectsWhenAnIterateReachesTheFold) {
    EXPECT_FALSE(BrownUndistort(found::Vec2{DECIMAL(0.39), DECIMAL(0.0)}, FoldingCamera()).has_value());
}

// With k2 > 0 the polynomial turns back up after the fold. This distorted
// radius is just above the near branch's peak (0.6), and Newton's method
// steps over the fold to a root at r = 1.607 on the far branch, which is
// not what any star within the field would have produced.
TEST(BrownUndistortTest, RejectsRootsOnTheFarBranch) {
    CameraParameters camera = SmallPinholeCamera();
    camera.k1 = DECIMAL(-0.5);
    camera.k2 = DECIMAL(0.1);
    EXPECT_FALSE(BrownUndistort(found::Vec2{DECIMAL(0.6039), DECIMAL(0.0)}, camera).has_value());
}

// Too few iterations to converge gives no answer rather than a wrong one.
TEST(BrownUndistortTest, ReportsNonConvergence) {
    const CameraParameters camera = DatasheetCamera();
    const found::Vec2 distorted = Distort(found::Vec2{DECIMAL(0.6), DECIMAL(0.45)}, camera);
    EXPECT_FALSE(BrownUndistort(distorted, camera, 1).has_value());
    EXPECT_FALSE(BrownUndistort(distorted, camera, 0).has_value());
    EXPECT_TRUE(BrownUndistort(distorted, camera).has_value());
}

// PixelToImagePlane inverts the calibration matrix of Eq. 7, skew included.
TEST(PixelToImagePlaneTest, InvertsCalibrationMatrix) {
    const CameraParameters camera = PaperCamera();
    const found::Vec2 imagePlane{DECIMAL(0.05), DECIMAL(-0.08)};
    const found::Vec2 pixel{
        camera.focalLengthX * imagePlane.x() + camera.alpha * imagePlane.y() + camera.principalX,
        camera.focalLengthY * imagePlane.y() + camera.principalY};

    const found::Vec2 recovered = PixelToImagePlane(pixel, camera);

    EXPECT_NEAR(recovered.x(), imagePlane.x(), DECIMAL(1e-12));
    EXPECT_NEAR(recovered.y(), imagePlane.y(), DECIMAL(1e-12));
}

TEST(PixelToImagePlaneTest, RejectsZeroFocalLength) {
    CameraParameters camera = SmallPinholeCamera();
    camera.focalLengthX = DECIMAL(0.0);
    EXPECT_THROW(PixelToImagePlane(found::Vec2::Zero(), camera), std::invalid_argument);

    camera = SmallPinholeCamera();
    camera.focalLengthY = DECIMAL(0.0);
    EXPECT_THROW(PixelToImagePlane(found::Vec2::Zero(), camera), std::invalid_argument);
}

// PixelToLineOfSight undoes ProjectStarToPixel with an identity attitude.
TEST(PixelToLineOfSightTest, InvertsProjection) {
    for (const CameraParameters &camera : {DatasheetCamera(), PaperCamera()}) {
        for (const found::Vec3 &direction : {found::Vec3(DECIMAL(0.0), DECIMAL(0.0), DECIMAL(1.0)),
                                             found::Vec3(DECIMAL(0.03), DECIMAL(-0.02), DECIMAL(1.0)),
                                             found::Vec3(DECIMAL(-0.1), DECIMAL(0.08), DECIMAL(1.0))}) {
            const found::Vec3 eC = direction.normalized();
            const std::optional<found::Vec2> pixel =
                ProjectStarToPixel(eC, found::Quaternion::Identity(), camera);
            ASSERT_TRUE(pixel.has_value());

            const std::optional<found::Vec3> lineOfSight = PixelToLineOfSight(*pixel, camera);

            ASSERT_TRUE(lineOfSight.has_value());
            EXPECT_NEAR(lineOfSight->norm(), DECIMAL(1.0), DECIMAL(1e-12));
            EXPECT_NEAR((*lineOfSight - eC).norm(), DECIMAL(0.0), DECIMAL(1e-12));
        }
    }
}

TEST(PixelToLineOfSightTest, RejectsPixelsPastTheFold) {
    EXPECT_FALSE(PixelToLineOfSight(found::Vec2{DECIMAL(100.0), DECIMAL(0.0)}, FoldingCamera()).has_value());
}

// UndistortPixel gives the pixel a pinhole camera with the same intrinsics
// would see the same line of sight at.
TEST(UndistortPixelTest, MatchesPinholeProjection) {
    const CameraParameters camera = PaperCamera();
    CameraParameters pinhole = camera;
    pinhole.k1 = pinhole.k2 = pinhole.k3 = pinhole.p1 = pinhole.p2 = DECIMAL(0.0);

    const found::Vec3 eC = found::Vec3(DECIMAL(0.12), DECIMAL(-0.09), DECIMAL(1.0)).normalized();
    const std::optional<found::Vec2> raw = ProjectStarToPixel(eC, found::Quaternion::Identity(), camera);
    const std::optional<found::Vec2> ideal = ProjectStarToPixel(eC, found::Quaternion::Identity(), pinhole);
    ASSERT_TRUE(raw.has_value());
    ASSERT_TRUE(ideal.has_value());

    const std::optional<found::Vec2> undistorted = UndistortPixel(*raw, camera);

    ASSERT_TRUE(undistorted.has_value());
    EXPECT_NEAR(undistorted->x(), ideal->x(), kPixelTol);
    EXPECT_NEAR(undistorted->y(), ideal->y(), kPixelTol);
}

TEST(UndistortPixelTest, IdentityWithoutDistortion) {
    for (const found::Vec2 &pixel : SensorPixels(64, 48)) {
        const std::optional<found::Vec2> undistorted = UndistortPixel(pixel, SmallPinholeCamera());
        ASSERT_TRUE(undistorted.has_value());
        EXPECT_NEAR(undistorted->x(), pixel.x(), kPixelTol);
        EXPECT_NEAR(undistorted->y(), pixel.y(), kPixelTol);
    }
}

TEST(UndistortPixelTest, RejectsPixelsPastTheFold) {
    EXPECT_FALSE(UndistortPixel(found::Vec2{DECIMAL(100.0), DECIMAL(0.0)}, FoldingCamera()).has_value());
}

// Undistorting then re-projecting returns the raw pixel over the whole sensor.
TEST(UndistortPixelTest, RoundTripsOverSensor) {
    const CameraParameters camera = DatasheetCamera();
    for (const found::Vec2 &pixel : SensorPixels(kSensorWidth, kSensorHeight)) {
        const std::optional<found::Vec3> lineOfSight = PixelToLineOfSight(pixel, camera);
        ASSERT_TRUE(lineOfSight.has_value());

        const std::optional<found::Vec2> reprojected =
            ProjectStarToPixel(*lineOfSight, found::Quaternion::Identity(), camera);

        ASSERT_TRUE(reprojected.has_value());
        EXPECT_NEAR(reprojected->x(), pixel.x(), kPixelTol);
        EXPECT_NEAR(reprojected->y(), pixel.y(), kPixelTol);
    }
}

// The grid steps by the spacing and always includes the last row and column.
TEST(ComputeDistortionMapTest, GridIncludesEdges) {
    const std::vector<DistortionSample> samples = ComputeDistortionMap(SmallPinholeCamera(), 64, 48, 20);

    // Columns 0, 20, 40, 60, 63; rows 0, 20, 40, 47.
    ASSERT_EQ(samples.size(), 20u);
    EXPECT_EQ(samples[0].pixel, found::Vec2(DECIMAL(0.0), DECIMAL(0.0)));
    EXPECT_EQ(samples[1].pixel, found::Vec2(DECIMAL(20.0), DECIMAL(0.0)));
    EXPECT_EQ(samples[4].pixel, found::Vec2(DECIMAL(63.0), DECIMAL(0.0)));
    EXPECT_EQ(samples[5].pixel, found::Vec2(DECIMAL(0.0), DECIMAL(20.0)));
    EXPECT_EQ(samples[19].pixel, found::Vec2(DECIMAL(63.0), DECIMAL(47.0)));
}

// When the spacing divides the last coordinate, the edge is not repeated.
TEST(ComputeDistortionMapTest, GridDoesNotRepeatEdges) {
    const std::vector<DistortionSample> samples = ComputeDistortionMap(SmallPinholeCamera(), 41, 1, 20);

    ASSERT_EQ(samples.size(), 3u);
    EXPECT_EQ(samples[2].pixel, found::Vec2(DECIMAL(40.0), DECIMAL(0.0)));
}

TEST(ComputeDistortionMapTest, RejectsBadArguments) {
    EXPECT_THROW(ComputeDistortionMap(SmallPinholeCamera(), 0, 10, 5), std::invalid_argument);
    EXPECT_THROW(ComputeDistortionMap(SmallPinholeCamera(), 10, 0, 5), std::invalid_argument);
    EXPECT_THROW(ComputeDistortionMap(SmallPinholeCamera(), 10, 10, 0), std::invalid_argument);
    CameraParameters camera = SmallPinholeCamera();
    camera.focalLengthX = DECIMAL(0.0);
    EXPECT_THROW(ComputeDistortionMap(camera, 10, 10, 5), std::invalid_argument);
}

TEST(ComputeDistortionMapTest, ZeroWithoutDistortion) {
    for (const DistortionSample &sample : ComputeDistortionMap(SmallPinholeCamera(), 64, 48, 8)) {
        ASSERT_TRUE(sample.correction.has_value());
        EXPECT_NEAR(sample.correction->norm(), DECIMAL(0.0), kPixelTol);
    }
}

// Pure barrel distortion pulls points inward, so every correction points away
// from the principal point, and pixels at the same radius get the same size of
// correction.
TEST(ComputeDistortionMapTest, BarrelCorrectionIsRadialAndOutward) {
    const CameraParameters camera = DatasheetCamera();
    const found::Vec2 principal{camera.principalX, camera.principalY};

    for (const DistortionSample &sample : ComputeDistortionMap(camera, kSensorWidth, kSensorHeight, 200)) {
        ASSERT_TRUE(sample.correction.has_value());
        const found::Vec2 radial = sample.pixel - principal;
        if (radial.norm() < DECIMAL(1.0)) {
            continue;
        }
        // Parallel to the radius and pointing outward.
        EXPECT_NEAR(radial.x() * sample.correction->y() - radial.y() * sample.correction->x(), DECIMAL(0.0),
                    DECIMAL(1e-6) * radial.norm());
        EXPECT_GT(radial.dot(*sample.correction), DECIMAL(0.0));
    }

    // Mirror-image pixels about the principal point get mirror-image corrections.
    const std::optional<found::Vec2> left = UndistortPixel(found::Vec2{DECIMAL(0.0), DECIMAL(0.0)}, camera);
    const std::optional<found::Vec2> right =
        UndistortPixel(found::Vec2{DECIMAL(kSensorWidth - 1), DECIMAL(kSensorHeight - 1)}, camera);
    ASSERT_TRUE(left.has_value());
    ASSERT_TRUE(right.has_value());
    EXPECT_NEAR((*left - principal).norm(), (*right - principal).norm(), kPixelTol);
}

// Sanity check against TODO.md, which reads the real lens's datasheet as
// putting stars 92 px off in the corners and 53 px off at the left and right
// edges when distortion is ignored.
TEST(ComputeDistortionMapTest, LensCornerCorrectionMatchesDatasheet) {
    const std::vector<DistortionSample> samples =
        ComputeDistortionMap(DatasheetCamera(), kSensorWidth, kSensorHeight, 100);
    const DistortionSummary summary = SummarizeDistortionMap(samples);

    EXPECT_EQ(summary.invalidCount, 0u);
    EXPECT_NEAR(summary.maxMagnitude, DECIMAL(92.0), DECIMAL(1.0));
    const std::optional<found::Vec2> edge =
        UndistortPixel(found::Vec2{DECIMAL(0.0), DECIMAL(771.5)}, DatasheetCamera());
    ASSERT_TRUE(edge.has_value());
    EXPECT_NEAR((*edge - found::Vec2{DECIMAL(0.0), DECIMAL(771.5)}).norm(), DECIMAL(53.0), DECIMAL(1.0));
    // The largest correction is at a corner.
    const decimal corner = samples.front().correction->norm();
    EXPECT_NEAR(corner, summary.maxMagnitude, kPixelTol);
}

TEST(SummarizeDistortionMapTest, ComputesStatistics) {
    const std::vector<DistortionSample> samples = {
        {found::Vec2{DECIMAL(0.0), DECIMAL(0.0)}, found::Vec2{DECIMAL(3.0), DECIMAL(4.0)}},
        {found::Vec2{DECIMAL(1.0), DECIMAL(0.0)}, std::nullopt},
        {found::Vec2{DECIMAL(2.0), DECIMAL(0.0)}, found::Vec2{DECIMAL(0.0), DECIMAL(-1.0)}},
        {found::Vec2{DECIMAL(3.0), DECIMAL(0.0)}, found::Vec2{DECIMAL(1.0), DECIMAL(0.0)}},
    };

    const DistortionSummary summary = SummarizeDistortionMap(samples);

    EXPECT_EQ(summary.validCount, 3u);
    EXPECT_EQ(summary.invalidCount, 1u);
    EXPECT_NEAR(summary.maxMagnitude, DECIMAL(5.0), kPixelTol);
    EXPECT_NEAR(summary.rmsMagnitude, DECIMAL_SQRT(DECIMAL(27.0) / DECIMAL(3.0)), kPixelTol);
}

TEST(SummarizeDistortionMapTest, ZeroWithoutValidSamples) {
    const DistortionSummary empty = SummarizeDistortionMap({});
    EXPECT_EQ(empty.validCount, 0u);
    EXPECT_EQ(empty.maxMagnitude, DECIMAL(0.0));
    EXPECT_EQ(empty.rmsMagnitude, DECIMAL(0.0));

    const DistortionSummary invalid =
        SummarizeDistortionMap({{found::Vec2{DECIMAL(1.0), DECIMAL(2.0)}, std::nullopt}});
    EXPECT_EQ(invalid.invalidCount, 1u);
    EXPECT_EQ(invalid.rmsMagnitude, DECIMAL(0.0));
}

TEST(FormatDistortionMapCsvTest, WritesHeaderAndRows) {
    const std::vector<DistortionSample> samples = {
        {found::Vec2{DECIMAL(0.0), DECIMAL(10.0)}, found::Vec2{DECIMAL(1.5), DECIMAL(-0.25)}},
        {found::Vec2{DECIMAL(20.0), DECIMAL(10.0)}, std::nullopt},
    };

    EXPECT_EQ(FormatDistortionMapCsv(samples), "u,v,du,dv\n0,10,1.5,-0.25\n20,10,,\n");
    EXPECT_EQ(FormatDistortionMapCsv({}), "u,v,du,dv\n");
}

}  // namespace scope
