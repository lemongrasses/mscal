#include "mscal/devices/pylon_device.hpp"

#include <atomic>
#include <chrono>
#include <cstring>
#include <thread>

#include <pylon/PylonIncludes.h>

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
    return {{"cam0", "images", rate_hz_, "device:basler " + identity_.serial + " timestamp counter (unit and epoch unconfirmed)"}};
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
    for (const char* name : {"DeviceModelName", "DeviceSerialNumber", "DeviceFirmwareVersion", "PixelFormat", "Width", "Height",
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
  void grab(StreamSink& sink) {
    Pylon::CImageFormatConverter to_bgr, to_mono16;
    to_bgr.OutputPixelFormat = Pylon::PixelType_BGR8packed;
    to_mono16.OutputPixelFormat = Pylon::PixelType_Mono16;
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
        const auto type = r->GetPixelType();
        const std::uint8_t* data = nullptr;
        std::size_t bytes = 0;
        if (type == Pylon::PixelType_Mono8 && r->GetPaddingX() == 0) {
          s.encoding = "mono8";
          data = static_cast<const std::uint8_t*>(r->GetBuffer());
          bytes = static_cast<std::size_t>(s.width) * static_cast<std::size_t>(s.height);
        } else if (Pylon::IsMonoImage(type)) {  // Mono10/12/16 and padded Mono8: 16-bit host-side copy
          to_mono16.Convert(converted, r);
          s.encoding = "mono16";
          data = static_cast<const std::uint8_t*>(converted.GetBuffer());
          bytes = static_cast<std::size_t>(s.width) * static_cast<std::size_t>(s.height) * 2;
        } else {  // Bayer / colour: BGR on the host (the camera's pixel format is not changed)
          to_bgr.Convert(converted, r);
          s.encoding = "bgr8";
          data = static_cast<const std::uint8_t*>(converted.GetBuffer());
          bytes = static_cast<std::size_t>(s.width) * static_cast<std::size_t>(s.height) * 3;
        }
        s.data.assign(data, data + bytes);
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
