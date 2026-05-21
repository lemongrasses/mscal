// yaml_io.hpp — public YAML serialization surface.
//
// The implementation in core/src/io/yaml_io.cpp uses yaml-cpp, but no
// yaml-cpp type appears in this header. Callers exchange canonical core
// structs in / Expected<canonical core struct> out. Strings are accepted
// either as file paths (load_*_from_file / save_*_to_file) or as YAML
// text (load_*_from_string / save_*_to_string).
//
// Wave 0b implements the minimum round-trip set requested in the wave
// scope: ArtifactIndex, ImuNoiseRequest, CameraIntrinsicsRequest. Later
// waves will add Result, QualityReport, and Diagnostics serialization.

#pragma once

#include <string>

#include "mscal/calibration/request.hpp"
#include "mscal/calibration/result.hpp"
#include "mscal/core/expected.hpp"
#include "mscal/core/status.hpp"
#include "mscal/reports/artifact_index.hpp"
#include "mscal/reports/diagnostics.hpp"
#include "mscal/reports/quality_report.hpp"

namespace mscal::io {

// ---- ArtifactIndex ----------------------------------------------------------

Expected<ArtifactIndex> load_artifact_index_from_string(const std::string& yaml_text);
Expected<ArtifactIndex> load_artifact_index_from_file  (const std::string& path);

Expected<std::string>   save_artifact_index_to_string  (const ArtifactIndex& artifacts);
Status                  save_artifact_index_to_file    (const ArtifactIndex& artifacts,
                                                        const std::string&   path);

// ---- ImuNoiseRequest --------------------------------------------------------

Expected<ImuNoiseRequest> load_imu_noise_request_from_string(const std::string& yaml_text);
Expected<ImuNoiseRequest> load_imu_noise_request_from_file  (const std::string& path);

Expected<std::string>     save_imu_noise_request_to_string  (const ImuNoiseRequest& req);
Status                    save_imu_noise_request_to_file    (const ImuNoiseRequest& req,
                                                              const std::string&     path);

// ---- CameraIntrinsicsRequest -----------------------------------------------

Expected<CameraIntrinsicsRequest> load_camera_intrinsics_request_from_string(
    const std::string& yaml_text);
Expected<CameraIntrinsicsRequest> load_camera_intrinsics_request_from_file(
    const std::string& path);

Expected<std::string>             save_camera_intrinsics_request_to_string(
    const CameraIntrinsicsRequest& req);
Status                            save_camera_intrinsics_request_to_file(
    const CameraIntrinsicsRequest& req,
    const std::string&             path);

// ---- Diagnostics -----------------------------------------------------------
//
// M1 ships the writer side only (CLI inspect-dataset produces these).
// A loader will land alongside the milestone that needs to read them.

Expected<std::string> save_diagnostics_to_string(const Diagnostics& diag);
Status                save_diagnostics_to_file  (const Diagnostics& diag,
                                                 const std::string& path);

// ---- ImuNoiseResult (M2b) --------------------------------------------------

Expected<std::string> save_imu_noise_result_to_string(const ImuNoiseResult& result);
Status                save_imu_noise_result_to_file  (const ImuNoiseResult& result,
                                                      const std::string&     path);

// ---- QualityReport (M2b) ---------------------------------------------------

Expected<std::string> save_quality_report_to_string(const QualityReport& report);
Status                save_quality_report_to_file  (const QualityReport& report,
                                                    const std::string&   path);

// ---- Polymorphic CalibrationRequest dispatch -------------------------------
//
// Inspects the calibration_type field and dispatches to the right loader.

Expected<CalibrationRequest> load_calibration_request_from_string(
    const std::string& yaml_text);
Expected<CalibrationRequest> load_calibration_request_from_file(
    const std::string& path);

Expected<std::string>        save_calibration_request_to_string(
    const CalibrationRequest& req);
Status                       save_calibration_request_to_file(
    const CalibrationRequest& req,
    const std::string&        path);

}  // namespace mscal::io
