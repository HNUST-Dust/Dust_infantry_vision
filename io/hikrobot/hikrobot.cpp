#include "hikrobot.hpp"

#include "tools/diagnostics/logger.hpp"

using namespace std::chrono_literals;

namespace io
{
HikRobot::HikRobot(double exposure_ms, double gain, double frame_rate, const std::string & vid_pid,
                   bool software_trigger)
    : exposure_us_(exposure_ms * 1e3), gain_(gain), frame_rate_(frame_rate),
      software_trigger_(software_trigger), daemon_quit_(false), capturing_(false),
      capture_quit_(false), queue_(1), vid_(-1), pid_(-1)
{
  set_vid_pid(vid_pid);

  daemon_thread_ = std::thread{[this] {
    tools::logger()->info("HikRobot's daemon thread started.");

    capture_start();

    while (!daemon_quit_) {
      std::this_thread::sleep_for(100ms);

      if (daemon_quit_)
        break;

      if (capturing_)
        continue;

      capture_stop();
      for (int i = 0; i < 10 && !daemon_quit_; ++i)
        std::this_thread::sleep_for(100ms);
      if (daemon_quit_)
        break;
      capture_start();
    }

    capture_stop();

    tools::logger()->info("HikRobot's daemon thread stopped.");
  }};
}

HikRobot::~HikRobot()
{
  stop();
  if (daemon_thread_.joinable())
    daemon_thread_.join();
  tools::logger()->info("HikRobot destructed.");
}

void HikRobot::stop()
{
  daemon_quit_ = true;
  capture_quit_ = true;
  queue_.close();
}

void HikRobot::read(cv::Mat & img, std::chrono::steady_clock::time_point & timestamp)
{
  auto data = queue_.wait_pop();
  if (!data) {
    img.release();
    timestamp = std::chrono::steady_clock::now();
    return;
  }

  img = std::move(data->img);
  timestamp = data->timestamp;
}

bool HikRobot::trigger()
{
  if (!software_trigger_ || !capturing_.load())
    return false;
  std::lock_guard<std::mutex> lock(handle_mutex_);
  if (!handle_ || !capturing_.load())
    return false;
  return MV_CC_SetCommandValue(handle_, "TriggerSoftware") == MV_OK;
}

void HikRobot::capture_start()
{
  capturing_ = false;
  capture_quit_ = false;

  unsigned int ret;

  MV_CC_DEVICE_INFO_LIST device_list = {};
  ret = MV_CC_EnumDevices(MV_USB_DEVICE, &device_list);
  if (ret != MV_OK) {
    tools::logger()->warn("MV_CC_EnumDevices failed: {:#x}", ret);
    return;
  }

  if (device_list.nDeviceNum == 0) {
    tools::logger()->warn("Not found camera!");
    return;
  }

  MV_CC_DEVICE_INFO * selected = nullptr;
  for (unsigned int i = 0; i < device_list.nDeviceNum; ++i) {
    auto * info = device_list.pDeviceInfo[i];
    if (!info || info->nTLayerType != MV_USB_DEVICE)
      continue;
    const auto & usb = info->SpecialInfo.stUsb3VInfo;
    tools::logger()->info("HikRobot USB device {}: {:04x}:{:04x}", i, usb.idVendor, usb.idProduct);
    if (usb.idVendor == static_cast<unsigned short>(vid_) &&
        usb.idProduct == static_cast<unsigned short>(pid_)) {
      selected = info;
    }
  }
  if (!selected) {
    tools::logger()->warn("Configured HikRobot USB device {:04x}:{:04x} was not found", vid_, pid_);
    return;
  }

  ret = MV_CC_CreateHandle(&handle_, selected);
  if (ret != MV_OK) {
    tools::logger()->warn("MV_CC_CreateHandle failed: {:#x}", ret);
    return;
  }

  ret = MV_CC_OpenDevice(handle_);
  if (ret != MV_OK) {
    tools::logger()->warn("MV_CC_OpenDevice failed: {:#x}", ret);
    return;
  }

  // Configure acquisition mode: software trigger for phase-locked capture or free-running.
  set_enum_value("AcquisitionMode", MV_ACQ_MODE_CONTINUOUS);
  if (software_trigger_) {
    set_enum_value("TriggerMode", MV_TRIGGER_MODE_ON);
    set_enum_value("TriggerSource", MV_TRIGGER_SOURCE_SOFTWARE);
  } else {
    set_enum_value("TriggerMode", MV_TRIGGER_MODE_OFF);
  }
  set_enum_value("BalanceWhiteAuto", MV_BALANCEWHITE_AUTO_CONTINUOUS);
  set_enum_value("ExposureAuto", MV_EXPOSURE_AUTO_MODE_OFF);
  set_enum_value("GainAuto", MV_GAIN_MODE_OFF);
  set_float_value("ExposureTime", exposure_us_);
  set_float_value("Gain", gain_);
  // Switch sensor ADC to 8-bit when supported (e.g. IMX273: 10-bit caps at ~165 fps, 8-bit ~249 fps).
  const unsigned int adc_ret = MV_CC_SetEnumValueByString(handle_, "ADCBitDepth", "Bits_8");
  if (adc_ret != MV_OK) {
    tools::logger()->debug("MV_CC_SetEnumValueByString(\"ADCBitDepth\", \"Bits_8\") returned {:#x}",
                           adc_ret);
  }

  // Disable USB3 bandwidth throttling when supported, or maximize the throughput ceiling.
  if (MV_CC_SetBoolValue(handle_, "DeviceLinkThroughputLimitMode", false) != MV_OK &&
      MV_CC_SetEnumValueByString(handle_, "DeviceLinkThroughputLimitMode", "Off") != MV_OK) {
    MVCC_INTVALUE_EX limit = {};
    if (MV_CC_GetIntValueEx(handle_, "DeviceLinkThroughputLimit", &limit) == MV_OK &&
        limit.nMax > limit.nCurValue) {
      MV_CC_SetIntValueEx(handle_, "DeviceLinkThroughputLimit", limit.nMax);
    }
  }

  if (software_trigger_) {
    set_bool_value("AcquisitionFrameRateEnable", false);
  } else {
    set_bool_value("AcquisitionFrameRateEnable", true);
    set_float_value("AcquisitionFrameRate", frame_rate_);
  }

  MVCC_INTVALUE_EX throughput_limit = {};
  const bool has_limit =
    MV_CC_GetIntValueEx(handle_, "DeviceLinkThroughputLimit", &throughput_limit) == MV_OK;
  MVCC_FLOATVALUE acq_fps = {};
  const bool has_acq_fps =
    MV_CC_GetFloatValue(handle_, "AcquisitionFrameRate", &acq_fps) == MV_OK;
  MVCC_FLOATVALUE resulting_fps = {};
  if (MV_CC_GetFloatValue(handle_, "ResultingFrameRate", &resulting_fps) == MV_OK) {
    tools::logger()->info(
      "HikRobot mode: {}, requested fps: {:.1f}, max fps: {:.1f}, resulting fps: {:.1f}, "
      "adc_8bit_ok: {}, throughput_limit: {}/{} B/s",
      software_trigger_ ? "software_trigger" : "free_run", frame_rate_,
      has_acq_fps ? acq_fps.fMax : -1.0F, resulting_fps.fCurValue, adc_ret == MV_OK,
      has_limit ? throughput_limit.nCurValue : -1, has_limit ? throughput_limit.nMax : -1);
  }

  ret = MV_CC_SetGrabStrategy(handle_, MV_GrabStrategy_LatestImagesOnly);
  if (ret != MV_OK) {
    tools::logger()->warn("MV_CC_SetGrabStrategy(LatestImagesOnly) failed: {:#x}", ret);
  }

  ret = MV_CC_StartGrabbing(handle_);
  if (ret != MV_OK) {
    tools::logger()->warn("MV_CC_StartGrabbing failed: {:#x}", ret);
    return;
  }

  capture_thread_ = std::thread{[this] {
    tools::logger()->info("HikRobot's capture thread started.");

    capturing_ = true;

    MV_FRAME_OUT raw = {};

    int no_data_count = 0;
    while (!capture_quit_) {
      unsigned int ret;
      unsigned int nMsec = 100;

      ret = MV_CC_GetImageBuffer(handle_, &raw, nMsec);
      if (ret != MV_OK) {
        if (ret == MV_E_NODATA && (software_trigger_ || ++no_data_count < 10))
          continue;
        tools::logger()->warn("MV_CC_GetImageBuffer failed: {:#x} after {} no-data timeouts", ret,
                              no_data_count);
        break;
      }
      no_data_count = 0;

      auto timestamp = std::chrono::steady_clock::now();
      const auto & frame_info = raw.stFrameInfo;
      const auto pixel_type = frame_info.enPixelType;
      cv::Mat dst_image;
      const static std::unordered_map<MvGvspPixelType, cv::ColorConversionCodes> type_map = {
        {PixelType_Gvsp_BayerGR8, cv::COLOR_BayerGR2RGB},
        {PixelType_Gvsp_BayerRG8, cv::COLOR_BayerRG2RGB},
        {PixelType_Gvsp_BayerGB8, cv::COLOR_BayerGB2RGB},
        {PixelType_Gvsp_BayerBG8, cv::COLOR_BayerBG2RGB}};
      const auto it = type_map.find(pixel_type);
      if (it != type_map.end()) {
        cv::Mat raw_img(cv::Size(frame_info.nWidth, frame_info.nHeight), CV_8U, raw.pBufAddr);
        cv::cvtColor(raw_img, dst_image, it->second);
      } else if (pixel_type == PixelType_Gvsp_BGR8_Packed) {
        cv::Mat raw_img(cv::Size(frame_info.nWidth, frame_info.nHeight), CV_8UC3, raw.pBufAddr);
        dst_image = raw_img.clone();
      } else {
        tools::logger()->warn("Unsupported HikRobot pixel type: {:#x}",
                              static_cast<unsigned int>(pixel_type));
      }

      ret = MV_CC_FreeImageBuffer(handle_, &raw);
      if (ret != MV_OK) {
        tools::logger()->warn("MV_CC_FreeImageBuffer failed: {:#x}", ret);
        break;
      }

      if (!dst_image.empty()) {
        queue_.push({std::move(dst_image), timestamp});
      }
    }

    capturing_ = false;
    tools::logger()->info("HikRobot's capture thread stopped.");
  }};
}

void HikRobot::capture_stop()
{
  capturing_ = false;
  capture_quit_ = true;
  if (capture_thread_.joinable())
    capture_thread_.join();
  std::lock_guard<std::mutex> lock(handle_mutex_);
  if (!handle_)
    return;

  unsigned int ret;

  ret = MV_CC_StopGrabbing(handle_);
  if (ret != MV_OK) {
    tools::logger()->warn("MV_CC_StopGrabbing failed: {:#x}", ret);
  }

  ret = MV_CC_CloseDevice(handle_);
  if (ret != MV_OK) {
    tools::logger()->warn("MV_CC_CloseDevice failed: {:#x}", ret);
  }

  ret = MV_CC_DestroyHandle(handle_);
  if (ret != MV_OK) {
    tools::logger()->warn("MV_CC_DestroyHandle failed: {:#x}", ret);
  }
  handle_ = nullptr;
}

void HikRobot::set_float_value(const std::string & name, double value)
{
  unsigned int ret;

  ret = MV_CC_SetFloatValue(handle_, name.c_str(), value);

  if (ret != MV_OK) {
    tools::logger()->warn("MV_CC_SetFloatValue(\"{}\", {}) failed: {:#x}", name, value, ret);
    return;
  }
}

void HikRobot::set_bool_value(const std::string & name, bool value)
{
  unsigned int ret;

  ret = MV_CC_SetBoolValue(handle_, name.c_str(), value);

  if (ret != MV_OK) {
    tools::logger()->warn("MV_CC_SetBoolValue(\"{}\", {}) failed: {:#x}", name, value, ret);
    return;
  }
}

void HikRobot::set_enum_value(const std::string & name, unsigned int value)
{
  unsigned int ret;

  ret = MV_CC_SetEnumValue(handle_, name.c_str(), value);

  if (ret != MV_OK) {
    tools::logger()->warn("MV_CC_SetEnumValue(\"{}\", {}) failed: {:#x}", name, value, ret);
    return;
  }
}

void HikRobot::set_vid_pid(const std::string & vid_pid)
{
  auto index = vid_pid.find(':');
  if (index == std::string::npos) {
    tools::logger()->warn("Invalid vid_pid: \"{}\"", vid_pid);
    return;
  }

  auto vid_str = vid_pid.substr(0, index);
  auto pid_str = vid_pid.substr(index + 1);

  try {
    vid_ = std::stoi(vid_str, 0, 16);
    pid_ = std::stoi(pid_str, 0, 16);
  } catch (const std::exception &) {
    tools::logger()->warn("Invalid vid_pid: \"{}\"", vid_pid);
  }
}

}  // namespace io
