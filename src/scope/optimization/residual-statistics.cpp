#include "scope/optimization/residual-statistics.hpp"

#include <algorithm>
#include <limits>
#include <vector>

#include "common/decimal.hpp"
#include "common/spatial/attitude-utils.hpp"

#include "scope/common/types.hpp"

namespace scope {

ResidualStatistics ComputeResidualStatistics(const std::vector<found::Vec2> &residuals) {
    ResidualStatistics statistics;
    statistics.count = residuals.size();
    if (residuals.empty()) {
        return statistics;
    }

    const decimal componentCount = DECIMAL(2.0) * DECIMAL(residuals.size());
    decimal sum = DECIMAL(0.0);
    for (const found::Vec2 &residual : residuals) {
        sum += residual.x() + residual.y();
    }
    statistics.mean = sum / componentCount;

    // Central moments, both components pooled.
    decimal m2 = DECIMAL(0.0);
    decimal m3 = DECIMAL(0.0);
    decimal m4 = DECIMAL(0.0);
    decimal largest = DECIMAL(0.0);
    for (const found::Vec2 &residual : residuals) {
        for (const decimal component : {residual.x(), residual.y()}) {
            largest = std::max(largest, DECIMAL_ABS(component));
            const decimal d = component - statistics.mean;
            const decimal d2 = d * d;
            m2 += d2;
            m3 += d2 * d;
            m4 += d2 * d2;
        }
    }
    m2 /= componentCount;
    m3 /= componentCount;
    m4 /= componentCount;

    statistics.standardDeviation = DECIMAL_SQRT(m2);
    // A spread no larger than the mean's rounding error has no shape. Written
    // so that a NaN spread is not taken for one: it gives NaN, not zero.
    const decimal roundingError = componentCount * std::numeric_limits<decimal>::epsilon() * largest;
    if (!(statistics.standardDeviation <= roundingError)) {
        statistics.skewness = m3 / (m2 * statistics.standardDeviation);
        statistics.kurtosis = m4 / (m2 * m2);
    }
    return statistics;
}

}  // namespace scope
