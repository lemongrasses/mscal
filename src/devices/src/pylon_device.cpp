#include "mscal/devices/pylon_device.hpp"

#include <algorithm>
#include <atomic>

#include <pylon/PylonIncludes.h>

#include "mscal/devices/native_camera.hpp"

namespace mscal::devices::pylon {
namespace {

std::atomic<std::size_t> g_sdk_calls{0};

constexpr int kBuffers = 30;  // 1.5 s at 20 Hz: a computer that stands still for a moment then costs no picture

// Node value as text, when the node exists and is readable (never written).
std::string read_node(GenApi::INodeMap& map, const char* name) {
  GenApi::INode* n = map.GetNode(name);
  if (!n || !GenApi::IsReadable(n)) return {};
  GenApi::CValuePtr v(n);
  return v ? std::string(v->ToString().c_str()) : std::string();
}

// `device_class`: the one kind of connection to search; empty: every kind. Only tests/emulation gives one (the SDK's
// emulated camera), and it alone derives from this.
class PylonPort : public CameraPort {
 public:
  explicit PylonPort(std::string serial, std::string device_class = {}) : serial_(std::move(serial)), device_class_(std::move(device_class)) {}
  ~PylonPort() override {
    result_.Release();
    try {
      if (camera_ && camera_->IsOpen()) camera_->Close();
    } catch (const GenICam::GenericException&) {  // a camera that is gone may not close
    }
    camera_.reset();  // before the SDK ends, also then
    if (initialized_) Pylon::PylonTerminate();
  }

  DeviceIdentity identity() const override { return identity_; }

  Status open() override {
    try {
      ++g_sdk_calls;
      Pylon::PylonInitialize();
      initialized_ = true;
      Pylon::CTlFactory& factory = Pylon::CTlFactory::GetInstance();
      Pylon::CDeviceInfo wanted;
      wanted.SetSerialNumber(serial_.c_str());
      if (!device_class_.empty()) wanted.SetDeviceClass(device_class_.c_str());
      Pylon::DeviceInfoList_t filter, list;
      filter.push_back(wanted);
      factory.EnumerateDevices(list, filter);
      const Pylon::CDeviceInfo* chosen = nullptr;
      for (const auto& info : list) {
        if (!chosen && std::string(info.GetSerialNumber().c_str()) == serial_) chosen = &info;
      }
      if (!chosen) return make_error("device.not_found", "no Basler camera with serial " + serial_ + " was found: is it powered and connected?");
      camera_ = std::make_unique<Pylon::CInstantCamera>(factory.CreateDevice(*chosen));
      // No configuration: drop the default handler that writes acquisition/trigger settings on open.
      camera_->RegisterConfiguration(static_cast<Pylon::CConfigurationEventHandler*>(nullptr), Pylon::RegistrationMode_ReplaceAll,
                                     Pylon::Cleanup_None);
      camera_->Open();
      camera_->MaxNumBuffer.SetValue(kBuffers);
      identity_ = {"pylon", "Basler", chosen->GetModelName().c_str(), chosen->GetSerialNumber().c_str(), chosen->GetDeviceVersion().c_str(),
                   chosen->GetDeviceClass().c_str()};
    } catch (const GenICam::GenericException& e) {
      return make_error("device.pylon", std::string("the camera could not be opened (does another program, such as its ROS driver, hold it?): ") +
                                            e.GetDescription());
    }
    return ok_status();
  }

  std::string read(const std::string& name) override {
    try {
      return read_node(camera_->GetNodeMap(), name.c_str());
    } catch (const GenICam::GenericException&) {
      return {};
    }
  }

  Status start() override {
    try {
      ++g_sdk_calls;
      camera_->StartGrabbing(Pylon::GrabStrategy_OneByOne);
    } catch (const GenICam::GenericException& e) {
      return make_error("device.pylon", e.GetDescription());
    }
    return ok_status();
  }

  Result<Next> next(int timeout_ms, PortPicture& out, std::string& why) override {
    try {
      if (camera_->IsCameraDeviceRemoved()) return why = "the connection was lost", Next::Gone;
      if (!camera_->IsGrabbing()) return why = "the SDK ended the grabbing", Next::Gone;
      if (!camera_->RetrieveResult(static_cast<unsigned>(timeout_ms), result_, Pylon::TimeoutHandling_Return) || !result_) return Next::Nothing;
      out.ok = result_->GrabSucceeded();
      out.skipped = static_cast<std::size_t>(std::max<std::int64_t>(0, result_->GetNumberOfSkippedImages()));
      // UINT64_MAX: not valid. 0 from a GigE camera: it has no numbers; a USB camera begins with it.
      const std::uint64_t id = result_->GetBlockID();
      if (id != UINT64_MAX && !(id == 0 && identity_.transport.find("Usb") == std::string::npos)) out.number = id;
      if (!out.ok) {
        out.error = std::string(result_->GetErrorDescription().c_str()) + " (code " + std::to_string(result_->GetErrorCode()) + ")";
        return Next::Picture;
      }
      out.ticks = result_->GetTimeStamp();
      out.width = static_cast<int>(result_->GetWidth()), out.height = static_cast<int>(result_->GetHeight());
      out.format = Pylon::CPixelTypeMapper::GetNameByPixelType(result_->GetPixelType());
      out.data = static_cast<const std::uint8_t*>(result_->GetBuffer());
      out.bytes = result_->GetImageSize(), out.row_padding = result_->GetPaddingX();
      return Next::Picture;
    } catch (const GenICam::GenericException& e) {
      return make_error("device.pylon", e.GetDescription());
    }
  }

  bool to_bgr(std::vector<std::uint8_t>& out) override {  // colour formats that are not a mosaic (RGB, YUV) only
    try {
      Pylon::CImageFormatConverter convert;
      convert.OutputPixelFormat = Pylon::PixelType_BGR8packed;
      Pylon::CPylonImage image;
      convert.Convert(image, result_);
      const auto* p = static_cast<const std::uint8_t*>(image.GetBuffer());
      out.assign(p, p + image.GetImageSize());
      return true;
    } catch (const GenICam::GenericException&) {
      return false;
    }
  }

  Json statistics() override {
    Json s = Json::object();
    for (const char* name : {"Statistic_Total_Buffer_Count", "Statistic_Failed_Buffer_Count", "Statistic_Buffer_Underrun_Count",
                             "Statistic_Total_Packet_Count", "Statistic_Failed_Packet_Count", "Statistic_Resend_Request_Count",
                             "Statistic_Resend_Packet_Count", "Statistic_Missed_Frame_Count", "Statistic_Resynchronization_Count",
                             "Statistic_Out_Of_Memory_Error_Count", "Statistic_Last_Failed_Buffer_Status_Text"}) {
      try {
        if (const std::string v = read_node(camera_->GetStreamGrabberNodeMap(), name); !v.empty()) s[name] = v;
      } catch (const GenICam::GenericException&) {
      }
    }
    s["MaxNumBuffer"] = std::to_string(kBuffers);
    return s;
  }

  void stop() override {
    result_.Release();
    try {
      if (camera_ && camera_->IsGrabbing()) camera_->StopGrabbing();
    } catch (const GenICam::GenericException&) {
    }
  }

 protected:
  std::unique_ptr<Pylon::CInstantCamera> camera_;  // created in open(), after the gates and PylonInitialize
  Pylon::CGrabResultPtr result_;

 private:
  const std::string serial_, device_class_;
  DeviceIdentity identity_{"pylon", "Basler", "", "", "", ""};
  bool initialized_ = false;
};

}  // namespace

Result<std::unique_ptr<Device>> make_device(const std::string& serial, const HardwarePolicy& policy) {
  auto camera = permitted_camera("pylon", serial, policy);
  if (!camera.ok()) return camera.error();
  return make_native_camera(std::make_unique<PylonPort>(camera.value()));
}

std::size_t sdk_calls() { return g_sdk_calls.load(); }

}  // namespace mscal::devices::pylon
