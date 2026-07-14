// OpenCvLiveCameraSource — generic ILiveCameraSource backend using OpenCV
// cv::VideoCapture (M8f).
//
// Purpose: a broad, backend-neutral "generic video backend" (architecture
// doc docs/architecture/live_source_architecture.md §9 category) that
// validates the full live Camera path (M8b contract -> M8c
// CameraRecordingSession -> image_folder replay -> guided Camera
// calibration) against a real camera device or a deterministic video-file/
// image-sequence fixture. It is explicitly NOT the final Basler/PTP
// backend: no device discovery, no hardware trigger, no exposure/gain
// control, no PTP or synchronized timestamps, no reconnect.
//
// Device selector (LiveCameraSourceConfig::device):
//   * a string of only decimal digits, e.g. "0" -> cv::VideoCapture(index)
//     (a camera device by index; typically V4L2 on Linux).
//   * any other string -> cv::VideoCapture(path). This also accepts an
//     OpenCV image-sequence pattern such as "/tmp/x/frame_%04d.png", which
//     OpenCV opens through its imgcodecs-backed CAP_IMAGES reader with no
//     video-codec dependency (no ffmpeg/gstreamer) -- the deterministic,
//     hardware-free path automated tests use.
//
// Timestamps: the selected timestamp is always host CLOCK_MONOTONIC
// receive time (LiveTimestampSource::HostReceive). cv::VideoCapture does
// not expose a reliable, portable device timestamp across backends, so
// none is claimed; device_clock_domain is always LiveClockDomain::None.
//
// EOF / read-failure handling: a video file's end-of-stream and a camera
// read failure are indistinguishable through cv::VideoCapture's portable
// API, so both simply end production -- mirroring FakeLiveCameraSource's
// finite-script completion: the source stays in Capturing until the caller
// calls stop(), at which point CameraRecordingSession finalizes a clean
// "complete" recording. This backend never fabricates a disconnect it
// cannot actually detect, and never crashes on EOF.
//
// Threading: a dedicated acquisition thread calls the (potentially
// blocking) cv::VideoCapture::read(); the GUI thread never touches the
// device. stop() requests shutdown and joins; for a live camera the join
// completes once the in-flight read returns -- bounded in practice by one
// frame period for a free-running device, and effectively immediate for
// the image-sequence/video-file fixture. There is no unblockable-read
// guarantee for a stalled device: the provisional M8a 5 s stop timeout
// remains unimplemented here, exactly as M8c/M8d already documented as
// deferred to this wave's backend selection.
#pragma once

#include <chrono>
#include <cstdint>
#include <memory>
#include <string>

#include "mscal/sources/live_common/live_camera_source.hpp"

namespace mscal::sources::live_opencv {

namespace lc = ::mscal::sources::live_common;

class OpenCvLiveCameraSource final : public lc::ILiveCameraSource {
 public:
  OpenCvLiveCameraSource();
  ~OpenCvLiveCameraSource() override;

  OpenCvLiveCameraSource(const OpenCvLiveCameraSource&)            = delete;
  OpenCvLiveCameraSource& operator=(const OpenCvLiveCameraSource&) = delete;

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

  // Test/inspection helper (not part of the interface, mirrors
  // FakeLiveCameraSource::wait_for_production_end): blocks until the
  // acquisition thread has stopped producing (EOF or a read failure) or
  // the bounded timeout elapses. A deterministic image-sequence/video-file
  // fixture reaches this almost immediately.
  bool wait_for_production_end(
      std::chrono::milliseconds timeout =
          std::chrono::milliseconds{10000}) const;

 private:
  void acquisition_loop();

  struct Impl;
  std::unique_ptr<Impl> impl_;
};

}  // namespace mscal::sources::live_opencv
