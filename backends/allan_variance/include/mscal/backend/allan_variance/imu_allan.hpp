// Top-level entry point for MATLAB-compatible IMU Allan-variance
// analysis.
//
// Consumes a canonical mscal::ImuDataset, infers the sampling interval
// from timestamps (mean dt — matching ErrorModel.m), generates the
// cluster-size schedule, computes overlapping Allan deviation for each
// of the six axes, then fits N / K / B noise coefficients per axis.
//
// Returns Expected<ImuAllanResult> so the CLI can map failures to
// dataset-error / user-error exit codes. Warnings (jitter, missing
// fits) are attached to the result, not the error.

#pragma once

#include "mscal/backend/allan_variance/allan_options.hpp"
#include "mscal/backend/allan_variance/allan_result.hpp"
#include "mscal/core/expected.hpp"
#include "mscal/sensors/imu_sample.hpp"

namespace mscal::backend::allan_variance {

::mscal::Expected<ImuAllanResult> compute_imu_allan_matlab_compatible(
    const ::mscal::ImuDataset& dataset,
    const AllanOptions&        options = {});

}  // namespace mscal::backend::allan_variance
