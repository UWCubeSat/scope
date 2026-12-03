#include <gtest/gtest.h>

#include <cmath>

#include <limits>
#include <random>
#include <vector>

#include "common/decimal.hpp"
#include "common/spatial/attitude-utils.hpp"

#include "scope/common/types.hpp"
#include "scope/optimization/residual-statistics.hpp"

namespace scope {

// Known values: components 1, 2, 3, -2 have mean 1 and central moments
// m2 = 3.5, m3 = -4.5, m4 = 24.5.
TEST(ComputeResidualStatisticsTest, ComputesMoments) {
    const ResidualStatistics statistics =
        ComputeResidualStatistics({found::Vec2{DECIMAL(1.0), DECIMAL(2.0)}, found::Vec2{DECIMAL(3.0), DECIMAL(-2.0)}});

    EXPECT_EQ(statistics.count, 2u);
    EXPECT_NEAR(statistics.mean, DECIMAL(1.0), DECIMAL(1e-12));
    EXPECT_NEAR(statistics.standardDeviation, DECIMAL_SQRT(DECIMAL(3.5)), DECIMAL(1e-12));
    EXPECT_NEAR(statistics.skewness, DECIMAL(-4.5) / DECIMAL_POW(DECIMAL(3.5), DECIMAL(1.5)), DECIMAL(1e-12));
    EXPECT_NEAR(statistics.kurtosis, DECIMAL(2.0), DECIMAL(1e-12));
}

// Normally distributed residuals have skewness 0 and kurtosis 3, the
// convention the paper's Fig. 7 reports in.
TEST(ComputeResidualStatisticsTest, NormalResidualsHaveKurtosisThree) {
    std::mt19937 generator(42);
    std::normal_distribution<decimal> noise(DECIMAL(0.0), DECIMAL(0.15));
    std::vector<found::Vec2> residuals(50000);
    for (found::Vec2 &residual : residuals) {
        residual = found::Vec2{noise(generator), noise(generator)};
    }

    const ResidualStatistics statistics = ComputeResidualStatistics(residuals);

    EXPECT_NEAR(statistics.mean, DECIMAL(0.0), DECIMAL(0.005));
    EXPECT_NEAR(statistics.standardDeviation, DECIMAL(0.15), DECIMAL(0.005));
    EXPECT_NEAR(statistics.skewness, DECIMAL(0.0), DECIMAL(0.05));
    EXPECT_NEAR(statistics.kurtosis, DECIMAL(3.0), DECIMAL(0.1));
}

TEST(ComputeResidualStatisticsTest, ZeroWithoutSpread) {
    const ResidualStatistics empty = ComputeResidualStatistics({});
    EXPECT_EQ(empty.count, 0u);
    EXPECT_EQ(empty.mean, DECIMAL(0.0));
    EXPECT_EQ(empty.standardDeviation, DECIMAL(0.0));

    const ResidualStatistics constant =
        ComputeResidualStatistics({found::Vec2{DECIMAL(0.5), DECIMAL(0.5)}, found::Vec2{DECIMAL(0.5), DECIMAL(0.5)}});
    EXPECT_NEAR(constant.mean, DECIMAL(0.5), DECIMAL(1e-12));
    EXPECT_EQ(constant.standardDeviation, DECIMAL(0.0));
    EXPECT_EQ(constant.skewness, DECIMAL(0.0));
    EXPECT_EQ(constant.kurtosis, DECIMAL(0.0));

    // 0.1 is not exactly representable, so the mean of three is an ulp off and
    // the spread is rounding error, not exactly zero.
    const ResidualStatistics rounded = ComputeResidualStatistics(
        std::vector<found::Vec2>(3, found::Vec2{DECIMAL(0.1), DECIMAL(0.1)}));
    EXPECT_NEAR(rounded.mean, DECIMAL(0.1), DECIMAL(1e-6));
    EXPECT_EQ(rounded.skewness, DECIMAL(0.0));
    EXPECT_EQ(rounded.kurtosis, DECIMAL(0.0));
}

// The fit gives a star with no prediction a NaN residual. Its statistics are
// NaN throughout, not a NaN mean beside a zero skewness and kurtosis.
TEST(ComputeResidualStatisticsTest, NaNResidualGivesNaN) {
    const decimal nan = std::numeric_limits<decimal>::quiet_NaN();
    const ResidualStatistics statistics = ComputeResidualStatistics(
        {found::Vec2{DECIMAL(0.1), DECIMAL(-0.2)}, found::Vec2{nan, nan}, found::Vec2{DECIMAL(0.3), DECIMAL(0.1)}});

    EXPECT_EQ(statistics.count, 3u);
    EXPECT_TRUE(std::isnan(statistics.mean));
    EXPECT_TRUE(std::isnan(statistics.standardDeviation));
    EXPECT_TRUE(std::isnan(statistics.skewness));
    EXPECT_TRUE(std::isnan(statistics.kurtosis));
}

}  // namespace scope
