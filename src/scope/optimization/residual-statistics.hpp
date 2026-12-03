/**
 * @file residual-statistics.hpp
 * @brief Summary statistics of a fit's residuals.
 */

#ifndef SRC_SCOPE_OPTIMIZATION_RESIDUAL_STATISTICS_HPP_
#define SRC_SCOPE_OPTIMIZATION_RESIDUAL_STATISTICS_HPP_

#include <vector>

#include "common/spatial/attitude-utils.hpp"

#include "scope/common/types.hpp"

namespace scope {

/**
 * Computes the statistics of a set of residuals.
 *
 * @param residuals Residuals [du, dv], in pixels.
 *
 * @return The statistics; all zeros if residuals is empty, zero skewness and
 *         kurtosis if the components differ by no more than rounding error,
 *         and NaN for all four if any component is NaN.
 */
ResidualStatistics ComputeResidualStatistics(const std::vector<found::Vec2> &residuals);

}  // namespace scope

#endif  // SRC_SCOPE_OPTIMIZATION_RESIDUAL_STATISTICS_HPP_
