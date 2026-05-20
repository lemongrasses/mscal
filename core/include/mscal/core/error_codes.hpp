// mscal error codes — the closed set of error categories used by Status and
// Expected. Codes 0..5 mirror the mscal-cli exit codes (see ADR-0001).
//
// Adding a new code is fine; renumbering or repurposing an existing code is
// a breaking change. Code 0 must always be Ok.
//
// Public dependencies: standard library only (Eigen/yaml-cpp/etc. excluded).

#pragma once

#include <string_view>

namespace mscal {

enum class ErrorCode : int {
  Ok                          = 0,
  UserError                   = 1,
  DatasetError                = 2,
  QualityGateFailure          = 3,
  BackendUnavailable          = 4,
  Internal                    = 5,

  NotImplemented              = 10,
  InvalidArgument             = 11,
  IoError                     = 12,
  ParseError                  = 13,
  SchemaMismatch              = 14,

  ImuCsvHeaderInvalid         = 20,
  ImuCsvRowInvalid            = 21,
  ImuTimestampNonMonotonic    = 22,
  ImuSampleRateUnstable       = 23,

  ImageNotFound               = 30,
  ImageDecodeFailed           = 31,
  PixelFormatUnsupported      = 32,

  TargetConfigInvalid         = 40,
  TargetTypeUnsupported       = 41,
  TargetDetectorUnavailable   = 42,
  AprilgridDetectorUnavailable = 43,

  CameraModelUnsupported      = 50,
  IntrinsicsBackendFailed     = 51,
  InsufficientObservations    = 52,
  CoverageInsufficient        = 53,

  CapabilityMissing           = 60,
};

constexpr std::string_view error_code_name(ErrorCode c) noexcept {
  switch (c) {
    case ErrorCode::Ok:                           return "Ok";
    case ErrorCode::UserError:                    return "UserError";
    case ErrorCode::DatasetError:                 return "DatasetError";
    case ErrorCode::QualityGateFailure:           return "QualityGateFailure";
    case ErrorCode::BackendUnavailable:           return "BackendUnavailable";
    case ErrorCode::Internal:                     return "Internal";
    case ErrorCode::NotImplemented:               return "NotImplemented";
    case ErrorCode::InvalidArgument:              return "InvalidArgument";
    case ErrorCode::IoError:                      return "IoError";
    case ErrorCode::ParseError:                   return "ParseError";
    case ErrorCode::SchemaMismatch:               return "SchemaMismatch";
    case ErrorCode::ImuCsvHeaderInvalid:          return "ImuCsvHeaderInvalid";
    case ErrorCode::ImuCsvRowInvalid:             return "ImuCsvRowInvalid";
    case ErrorCode::ImuTimestampNonMonotonic:     return "ImuTimestampNonMonotonic";
    case ErrorCode::ImuSampleRateUnstable:        return "ImuSampleRateUnstable";
    case ErrorCode::ImageNotFound:                return "ImageNotFound";
    case ErrorCode::ImageDecodeFailed:            return "ImageDecodeFailed";
    case ErrorCode::PixelFormatUnsupported:       return "PixelFormatUnsupported";
    case ErrorCode::TargetConfigInvalid:          return "TargetConfigInvalid";
    case ErrorCode::TargetTypeUnsupported:        return "TargetTypeUnsupported";
    case ErrorCode::TargetDetectorUnavailable:    return "TargetDetectorUnavailable";
    case ErrorCode::AprilgridDetectorUnavailable: return "AprilgridDetectorUnavailable";
    case ErrorCode::CameraModelUnsupported:       return "CameraModelUnsupported";
    case ErrorCode::IntrinsicsBackendFailed:      return "IntrinsicsBackendFailed";
    case ErrorCode::InsufficientObservations:     return "InsufficientObservations";
    case ErrorCode::CoverageInsufficient:         return "CoverageInsufficient";
    case ErrorCode::CapabilityMissing:            return "CapabilityMissing";
  }
  return "Unknown";
}

}  // namespace mscal
