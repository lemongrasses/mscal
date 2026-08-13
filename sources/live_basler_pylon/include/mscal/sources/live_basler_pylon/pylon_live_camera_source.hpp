// PylonLiveCameraSource — Basler pylon production live Camera backend (M8h).
//
// The industrial single-Camera ILiveCameraSource backend §9 of
// docs/architecture/live_source_architecture.md reserves, distinct from the
// M8f generic OpenCV smoke-test backend. It drives one Basler device through
// the pylon SDK (Pylon::CInstantCamera, GrabLoop_ProvidedByUser) and feeds
// the unchanged M8c CameraRecordingSession -> image_folder -> guided Camera
// calibration path.
//
// Hardware-free validation: pylon ships a camera EMULATOR transport
// (libpylon_TL_camemu.so). Setting the environment variable PYLON_CAMEMU=<n>
// makes the SDK enumerate n "BaslerCamEmu" devices that grab real frames, so
// the entire lifecycle/grab/pixel-format/control path is exercised in
// automated tests with no physical camera. This backend was developed and
// tested against pylon 12.2.1 on this host; a physical Basler camera was NOT
// available, so genuine-device-timestamp, PTP, GigE-transport, and real
// exposure/gain behavior are implemented defensively and documented as
// hardware-unvalidated (see docs/manual_validation/runs/
// m8h_basler_pylon_camera_backend.md).
//
// Device selector (LiveCameraSourceConfig::device):
//   * ""            -> the first enumerated device (CreateFirstDevice).
//   * a decimal N   -> the Nth device in the enumerated list.
//   * "camemu://N"  -> the Nth enumerated BaslerCamEmu device (convenience
//                      for the emulator; identical to index N when only
//                      emulated devices are present).
//   * any other     -> match by device serial number; error if none matches.
//
// Pixel formats (only what CameraRecordingSession can store safely):
//   * Mono8        -> Gray8   (direct copy)
//   * BGR8packed   -> Bgr8    (direct copy)
//   * RGB8packed   -> Rgb8    (direct copy)
//   * Bayer{GR,RG,GB,BG}8 -> explicit CImageFormatConverter to BGR8packed
//                      -> Bgr8 (a documented conversion, not a silent
//                      reinterpretation).
//   * anything else -> counted recording_rejected_invalid; never
//                      reinterpreted.
//
// Timestamps: host CLOCK_MONOTONIC receive time is always recorded and is the
// selected value by default. The genuine pylon device timestamp
// (CGrabResultData::GetTimeStamp()) is preserved as t_device_ns ONLY when it
// is nonzero, with device_clock_domain = DeviceEpochUnknown; NO tick-frequency
// normalization to nanoseconds and NO PTP-domain claim are made in this wave
// (the emulator reports 0, so the tested path is the host fallback). PTP
// capability/status is reported only if the connected device exposes the
// node. No PTP accuracy is claimed and no Camera-IMU synchronization exists.
//
// Threading/shutdown: a dedicated acquisition thread owns RetrieveResult with
// a short bounded timeout (TimeoutHandling_Return), so stop() -- which
// requests shutdown, StopGrabbing()s, and joins -- completes promptly. No
// pylon exception escapes the acquisition thread (Pylon::GenericException is
// caught around open/grab). A failed grab or a device disconnect transitions
// Capturing -> Error with a sticky message.
#pragma once

#include <chrono>
#include <cstdint>
#include <memory>
#include <string>

#include "mscal/sources/live_common/live_camera_source.hpp"

namespace mscal::sources::live_basler_pylon {

namespace lc = ::mscal::sources::live_common;

class PylonLiveCameraSource final : public lc::ILiveCameraSource {
 public:
  PylonLiveCameraSource();
  ~PylonLiveCameraSource() override;

  PylonLiveCameraSource(const PylonLiveCameraSource&)            = delete;
  PylonLiveCameraSource& operator=(const PylonLiveCameraSource&) = delete;

  ::mscal::Status configure(const lc::LiveCameraSourceConfig& config) override;
  ::mscal::Status open()  override;
  ::mscal::Status start() override;
  ::mscal::Status stop()  override;
  ::mscal::Status close() override;
  ::mscal::Status reset() override;

  lc::LiveSourceState        state()        const override;
  lc::LiveCameraCapabilities capabilities() const override;
  lc::LiveSourceInfo         info()         const override;
  lc::LiveSourceStats        stats()        const override;
  std::string                last_error()   const override;

  lc::BoundedDeliveryQueue<lc::LiveCameraFrame>& recording_queue() override;
  lc::LatestValueSlot<lc::LiveCameraFrame>&      preview_slot()    override;
  lc::LatestValueSlot<lc::LiveCameraFrame>&      advisory_slot()   override;

  // Test/inspection helper (not part of the interface; mirrors
  // OpenCvLiveCameraSource::wait_for_production_end). Blocks until the
  // acquisition thread has produced at least `count` frames (via the
  // recording+preview seams), or the bounded timeout elapses. A free-running
  // camera/emulator reaches any modest count quickly.
  bool wait_for_frames(
      std::uint64_t count,
      std::chrono::milliseconds timeout =
          std::chrono::milliseconds{10000}) const;

 private:
  void acquisition_loop();

  struct Impl;
  std::unique_ptr<Impl> impl_;
};

}  // namespace mscal::sources::live_basler_pylon
