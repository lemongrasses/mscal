#include "mscal/devices/pylon_device.hpp"

#include <atomic>
#include <chrono>
#include <cstring>
#include <thread>

#include <pylon/PylonIncludes.h>

#include "mscal/data/pixel_format.hpp"

namespace mscal::devices::pylon {
namespace {

std::atomic<std::size_t> g_sdk_calls{0};

std::int64_t steady_now_ns() {
  return std::chrono::duration_cast<std::chrono::nanoseconds>(std::chrono::steady_clock::now().time_since_epoch()).count();
}

// Node value as text, when the node exists and is readable (never written).
std::string read_node(GenApi::INodeMap& map, const char* name) {
  GenApi::INode* n = map.GetNode(name);
  if (!n || !GenApi::IsReadable(n)) return {};
  GenApi::CValuePtr v(n);
  return v ? std::string(v->ToString().c_str()) : std::string();
}

class PylonDevice final : public Device {
 public:
  PylonDevice(std::string serial, HardwarePolicy policy) : serial_(std::move(serial)), policy_(std::move(policy)) {}
  ~PylonDevice() override {
    stop();
    try {
      if (camera_ && camera_->IsOpen()) camera_->Close();
      camera_.reset();
    } catch (const GenICam::GenericException&) {
    }
    if (initialized_) Pylon::PylonTerminate();
  }

  DeviceIdentity identity() const override { return identity_; }
  std::vector<StreamDesc> streams() const override {
    return {{"cam0", "images", rate_hz_, "device:basler " + identity_.serial + " timestamp counter (unit and epoch unconfirmed)",
             recorded_format_, source_format_}};
  }

  Status open() override {
    if (!policy_.hardware_enabled) return make_error("device.gate.hardware", "hardware is disabled on this machine");
    try {
      ++g_sdk_calls;
      Pylon::PylonInitialize();
      initialized_ = true;
      Pylon::CTlFactory& factory = Pylon::CTlFactory::GetInstance();
      Pylon::DeviceInfoList_t list;
      factory.EnumerateDevices(list);
      const Pylon::CDeviceInfo* chosen = nullptr;
      for (const auto& info : list) {
        if (serial_.empty() ? list.size() == 1 : std::string(info.GetSerialNumber().c_str()) == serial_) chosen = &info;
      }
      if (!chosen) {
        return make_error("device.not_found", serial_.empty() ? std::to_string(list.size()) + " Basler cameras found; name one by serial"
                                                              : "no Basler camera with serial " + serial_);
      }
      camera_ = std::make_unique<Pylon::CInstantCamera>(factory.CreateDevice(*chosen));
      // No configuration: drop the default handler that writes acquisition/trigger settings on open.
      camera_->RegisterConfiguration(static_cast<Pylon::CConfigurationEventHandler*>(nullptr), Pylon::RegistrationMode_ReplaceAll,
                                    Pylon::Cleanup_None);
      camera_->Open();
      identity_ = {"pylon", "Basler", chosen->GetModelName().c_str(), chosen->GetSerialNumber().c_str(), chosen->GetDeviceVersion().c_str(),
                   chosen->GetDeviceClass().c_str()};
      const std::string rate = read_node(camera_->GetNodeMap(), "ResultingFrameRate");
      rate_hz_ = rate.empty() ? 0 : std::atof(rate.c_str());
      source_format_ = read_node(camera_->GetNodeMap(), "PixelFormat");
      const auto f = data::sensor_format(source_format_);
      recorded_format_ = f ? f->recorded.name : "bgr8";
    } catch (const GenICam::GenericException& e) {
      return make_error("device.pylon", e.GetDescription());
    }
    return ok_status();
  }

  Status start(StreamSink& sink) override {
    if (!policy_.hardware_enabled) return make_error("device.gate.hardware", "hardware is disabled on this machine");
    if (!camera_ || !camera_->IsOpen()) return make_error("device.state", "open() first");
    try {
      ++g_sdk_calls;
      camera_->StartGrabbing(Pylon::GrabStrategy_OneByOne);
    } catch (const GenICam::GenericException& e) {
      return make_error("device.pylon", e.GetDescription());
    }
    stopping_ = false;
    grabber_ = std::thread([this, &sink] { grab(sink); });
    return ok_status();
  }

  void stop() override {
    stopping_ = true;
    if (grabber_.joinable()) grabber_.join();
    try {
      if (camera_ && camera_->IsGrabbing()) camera_->StopGrabbing();
    } catch (const GenICam::GenericException&) {
    }
  }

  bool wait_finished(double timeout_s) override {  // a live camera never finishes
    std::this_thread::sleep_for(std::chrono::duration<double>(timeout_s));
    return false;
  }

  Json settings_snapshot() const override {
    if (!camera_ || !camera_->IsOpen()) return {{"read_only", true}, {"note", "camera not opened"}};
    Json s = {{"read_only", true}};
    auto& map = camera_->GetNodeMap();
    // ReverseX/Y, the region's offsets and binning / decimation all change which colour a pixel of a Bayer
    // frame carries, while PixelFormat still reports the same pattern. Without them in the snapshot a wrong
    // colour in a recording cannot be explained afterwards (release candidate D1/D3). Read only.
    for (const char* name : {"DeviceModelName", "DeviceSerialNumber", "DeviceFirmwareVersion", "PixelFormat", "Width", "Height",
                             "OffsetX", "OffsetY", "ReverseX", "ReverseY", "BinningHorizontal", "BinningVertical",
                             "BinningHorizontalMode", "BinningVerticalMode", "DecimationHorizontal", "DecimationVertical",
                             "ExposureAuto", "ExposureTime", "ExposureTimeAbs", "GainAuto", "Gain", "GainRaw", "TriggerSelector",
                             "TriggerMode", "TriggerSource", "TriggerActivation", "AcquisitionFrameRateEnable", "AcquisitionFrameRate",
                             "AcquisitionFrameRateAbs", "ResultingFrameRate", "ChunkModeActive", "GevTimestampTickFrequency", "PtpEnable",
                             "GevIEEE1588", "BslPtpStatus", "SensorShutterMode"}) {
      const std::string v = read_node(map, name);
      if (!v.empty()) s[name] = v;
    }
    s["failed_grabs"] = failed_.load();
    return s;
  }

 private:
  // Copies a mono / Bayer frame without its row padding, unpacking 10 / 12-bit packed values. False when the buffer
  // does not hold the image.
  static bool copy_raw(const Pylon::CGrabResultPtr& r, const data::SensorFormat& f, ImageSample& s) {
    const auto* p = static_cast<const std::uint8_t*>(r->GetBuffer());
    const auto w = static_cast<std::size_t>(s.width), h = static_cast<std::size_t>(s.height);
    const std::size_t size = r->GetImageSize(), pad = r->GetPaddingX();
    if (f.packing == data::SensorFormat::Packing::None) {
      const std::size_t row = w * static_cast<std::size_t>(f.recorded.bytes_per_value());
      if (size < h * (row + pad) - pad) return false;
      s.data.resize(row * h);
      for (std::size_t y = 0; y < h; ++y) std::memcpy(s.data.data() + y * row, p + y * (row + pad), row);
      return true;
    }
    if (pad != 0) return false;  // packed rows with padding: layout not confirmed, so refused (counted as failed)
    auto v = data::unpack_values(p, size, w * h, f);
    if (!v.ok()) return false;
    s.data.resize(w * h * 2);
    std::memcpy(s.data.data(), v.value().data(), s.data.size());
    return true;
  }

  void grab(StreamSink& sink) {
    Pylon::CImageFormatConverter to_bgr;  // colour formats that are not a mosaic (RGB, YUV) only
    to_bgr.OutputPixelFormat = Pylon::PixelType_BGR8packed;
    Pylon::CPylonImage converted;
    while (!stopping_) {
      Pylon::CGrabResultPtr r;
      try {
        if (!camera_->IsGrabbing()) return;
        if (!camera_->RetrieveResult(500, r, Pylon::TimeoutHandling_Return) || !r) continue;
        ImageSample s;
        s.stream = "cam0";
        s.stamp.host_ns = steady_now_ns();
        if (!r->GrabSucceeded()) {
          ++failed_;
          continue;
        }
        s.stamp.device_ns = static_cast<std::int64_t>(r->GetTimeStamp());
        s.width = static_cast<int>(r->GetWidth());
        s.height = static_cast<int>(r->GetHeight());
        // The frame's own pixel type, not the setting read at open(): mono and Bayer frames are passed on as the
        // sensor gave them (10 / 12-bit packed ones unpacked, values unchanged); nothing is demosaiced here.
        const std::string name = Pylon::CPixelTypeMapper::GetNameByPixelType(r->GetPixelType());
        if (const auto f = data::sensor_format(name)) {
          s.encoding = f->recorded.name;
          if (!copy_raw(r, *f, s)) {
            ++failed_;
            continue;
          }
        } else {
          to_bgr.Convert(converted, r);
          s.encoding = "bgr8";
          const auto* p = static_cast<const std::uint8_t*>(converted.GetBuffer());
          s.data.assign(p, p + static_cast<std::size_t>(s.width) * static_cast<std::size_t>(s.height) * 3);
        }
        sink.image(std::move(s));
      } catch (const GenICam::GenericException&) {
        ++failed_;
      }
    }
  }

  std::string serial_;
  HardwarePolicy policy_;
  DeviceIdentity identity_{"pylon", "Basler", "", "", "", ""};
  double rate_hz_ = 0;
  std::string source_format_, recorded_format_ = "bgr8";
  bool initialized_ = false;
  std::unique_ptr<Pylon::CInstantCamera> camera_;  // created in open(), after the gate and PylonInitialize
  std::thread grabber_;
  std::atomic<bool> stopping_{false};
  std::atomic<std::size_t> failed_{0};
};

}  // namespace

Result<std::unique_ptr<Device>> make_device(const std::string& serial, const HardwarePolicy& policy) {
  if (!policy.hardware_enabled) {
    return make_error("device.gate.hardware", "hardware is disabled on this machine (" + policy.source + ")");
  }
  return std::unique_ptr<Device>(new PylonDevice(serial, policy));
}

std::size_t sdk_calls() { return g_sdk_calls.load(); }

}  // namespace mscal::devices::pylon
