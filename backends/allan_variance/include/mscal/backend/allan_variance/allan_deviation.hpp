// Allan-deviation low-level primitives.
//
// This header exposes the building blocks used by the top-level
// compute_imu_allan_matlab_compatible() entry point and by the unit
// tests that exercise the math directly:
//
//   * generate_cluster_sizes()   - tau-grid generation matching MATLAB's
//                                  logspace -> ceil -> unique pipeline.
//   * compute_overlapping_allan_deviation() - overlapping ADEV from the
//                                  integrated signal (theta), matching
//                                  AllanVar.m line-for-line.
//
// The functions are pure and free of I/O; they consume `std::span`-like
// inputs (here as `const std::vector<double>&`, kept simple to avoid
// adding C++20 ranges/spans into the public API earlier than needed).

#pragma once

#include <cstddef>
#include <vector>

#include "mscal/backend/allan_variance/allan_result.hpp"

namespace mscal::backend::allan_variance {

// Generate the MATLAB cluster-size schedule for a series of length L:
//
//   maxM = 2^floor(log2(L / 2))
//   m    = logspace(log10(1), log10(maxM), max_num_m)
//   m    = ceil(m)
//   m    = unique(m)
//
// Returns an empty vector if L < 4 (in which case maxM < 1 and no
// useful cluster size exists). MATLAB's `logspace` includes both
// endpoints; we replicate that exactly so unit-test parity holds.
//
// `max_num_m` of 0 is invalid and returns an empty vector.
std::vector<std::size_t> generate_cluster_sizes(std::size_t L,
                                                std::size_t max_num_m);

// Overlapping Allan deviation from one input axis (e.g. gyro_x) at a
// uniform sampling interval `t0`. The schedule of cluster sizes must
// already be generated (typically via generate_cluster_sizes()).
//
// Internally computes the integrated signal theta = cumsum(data) * t0
// then, for each cluster size m_i:
//
//   N_i  = L - 2*m_i
//   tau  = m_i * t0
//   var  = sum_{k=0..N_i-1} (theta[k+2*m_i] - 2*theta[k+m_i] + theta[k])^2
//          / (2 * tau^2 * N_i)
//   adev = sqrt(var)
//
// Cluster sizes m_i with N_i <= 0 are skipped silently; the returned
// curve only contains valid entries.
AllanAxisCurve compute_overlapping_allan_deviation(
    const std::vector<double>&     data,
    double                         t0,
    const std::vector<std::size_t>& cluster_sizes);

}  // namespace mscal::backend::allan_variance
