// 海康威视工业相机数据源（MVS SDK，C 接口）。
// 只有在 CMake 找到 MvCameraControl.h / libMvCameraControl.so 时才会定义 ITL_WITH_HIK；
// 没装 SDK 的机器上这个类依然存在，只是 open() 直接返回「未编译该后端」。
#include "itl_camera/hik_camera.hpp"

#include <cstring>
#include <sstream>
#include <vector>

#if defined(ITL_WITH_HIK)
#include "MvCameraControl.h"
#endif

namespace itl_camera
{

struct HikCamera::Impl
{
#if defined(ITL_WITH_HIK)
  void * handle = nullptr;                  // MV_CC 系列的设备句柄，nullptr = 未打开
  std::vector<std::uint8_t> convert_buf;    // 像素格式不符时的转换目标缓冲（复用，避免每帧 malloc）
  std::string model;                        // 相机型号，来自 SDK 设备信息
  std::string serial;                       // 相机序列号，同型号多台时靠它区分
  double fps = 0.0;
  int exposure_us = -1;
#endif
  PixelEncoding encoding = PixelEncoding::Bgr8;
  bool opened = false;
};

HikCamera::HikCamera()
: impl_(std::make_unique<Impl>())
{
}

HikCamera::~HikCamera()
{
  close();
}

#if defined(ITL_WITH_HIK)

namespace
{

// 从 SDK 的设备信息里取序列号。
// 千兆网相机和 USB 相机被放在同一个 union 的不同成员里，字段名相同但结构体不同，
// 所以必须按 nTLayerType 分支读取；把 GigE 的结构体当 USB 用会读出乱码。
std::string device_serial(const MV_CC_DEVICE_INFO & info)
{
  if (info.nTLayerType == MV_GIGE_DEVICE) {
    return reinterpret_cast<const char *>(info.SpecialInfo.stGigEInfo.chSerialNumber);
  }
  if (info.nTLayerType == MV_USB_DEVICE) {
    return reinterpret_cast<const char *>(info.SpecialInfo.stUsb3VInfo.chSerialNumber);
  }
  return {};
}

std::string device_model(const MV_CC_DEVICE_INFO & info)
{
  if (info.nTLayerType == MV_GIGE_DEVICE) {
    return reinterpret_cast<const char *>(info.SpecialInfo.stGigEInfo.chModelName);
  }
  if (info.nTLayerType == MV_USB_DEVICE) {
    return reinterpret_cast<const char *>(info.SpecialInfo.stUsb3VInfo.chModelName);
  }
  return {};
}

// SDK 错误码转十六进制字符串。MVS 的错误码是 0x8000xxxx，十进制打印出来很难对照文档。
std::string hex_code(int ret)
{
  std::ostringstream oss;
  oss << "0x" << std::hex << static_cast<unsigned int>(ret);
  return oss.str();
}

}  // namespace

bool HikCamera::open(const CameraOptions & opt, std::string & err)
{
  close();   // 允许重复调用 open（例如掉线后重连）

  impl_->encoding = opt.encoding;

  // 1) 枚举设备。GigE 与 USB 一起枚举，现场两种都可能遇到。
  MV_CC_DEVICE_INFO_LIST dev_list;
  std::memset(&dev_list, 0, sizeof(dev_list));
  int ret = MV_CC_EnumDevices(MV_GIGE_DEVICE | MV_USB_DEVICE, &dev_list);
  if (ret != MV_OK) {
    err = "MV_CC_EnumDevices 失败 " + hex_code(ret);
    return false;
  }
  if (dev_list.nDeviceNum == 0) {
    err = "未枚举到海康相机：检查网线/供电、相机 IP 与网卡是否同网段、MVS 客户端能否看到设备";
    return false;
  }

  // 2) 按序列号选设备；没指定就用第 0 台。
  // lambda 里只做一件事：判断这台是不是我们要的那台。
  const auto wanted = [&opt](const MV_CC_DEVICE_INFO & info) {
    return opt.serial.empty() || device_serial(info) == opt.serial;
  };

  int chosen = -1;
  for (unsigned int i = 0; i < dev_list.nDeviceNum; ++i) {
    if (wanted(*dev_list.pDeviceInfo[i])) {
      chosen = static_cast<int>(i);
      break;
    }
  }
  if (chosen < 0) {
    err = "枚举到 " + std::to_string(dev_list.nDeviceNum) + " 台相机，但没有序列号 " + opt.serial;
    return false;
  }

  const MV_CC_DEVICE_INFO & info = *dev_list.pDeviceInfo[chosen];
  impl_->model = device_model(info);
  impl_->serial = device_serial(info);

  // 3) 创建句柄并打开设备。句柄是后续所有调用的第一参数。
  ret = MV_CC_CreateHandle(&impl_->handle, &info);
  if (ret != MV_OK) {
    impl_->handle = nullptr;
    err = "MV_CC_CreateHandle 失败 " + hex_code(ret);
    return false;
  }
  ret = MV_CC_OpenDevice(impl_->handle);
  if (ret != MV_OK) {
    err = "MV_CC_OpenDevice 失败 " + hex_code(ret) +
          "（常见原因：设备已被 MVS 客户端占用，先关掉它）";
    MV_CC_DestroyHandle(impl_->handle);
    impl_->handle = nullptr;
    return false;
  }

  // 4) 关触发，改成连续采集。工业相机出厂常被存成软触发/硬触发模式，
  //    那种状态下 StartGrabbing 之后一帧都不会来（讲义 1.4：外部触发模式未收到触发信号通常没有帧）。
  ret = MV_CC_SetEnumValue(impl_->handle, "TriggerMode", MV_TRIGGER_MODE_OFF);
  if (ret != MV_OK) {
    err = "设置 TriggerMode=Off 失败 " + hex_code(ret);
    close();
    return false;
  }

  // 5) 曝光：先关自动曝光，再写曝光时间。顺序不能反 —— 自动曝光开着的时候，
  //    手写的 ExposureTime 会被相机按自己的亮度闭环改回去。
  if (opt.exposure_us > 0) {
    MV_CC_SetEnumValue(impl_->handle, "ExposureAuto", MV_EXPOSURE_AUTO_MODE_OFF);
    ret = MV_CC_SetFloatValue(impl_->handle, "ExposureTime", static_cast<float>(opt.exposure_us));
    if (ret != MV_OK) {
      err = "设置 ExposureTime=" + std::to_string(opt.exposure_us) + "us 失败 " + hex_code(ret);
      close();
      return false;
    }
    impl_->exposure_us = opt.exposure_us;
  }

  // 6) 增益：同样先关自动。0 = GainAuto Off（MVS 里 Off 的枚举值就是 0）。
  if (opt.gain_db >= 0.0) {
    MV_CC_SetEnumValue(impl_->handle, "GainAuto", 0);
    MV_CC_SetFloatValue(impl_->handle, "Gain", static_cast<float>(opt.gain_db));
  }

  // 7) 帧率：海康需要先打开使能开关，AcquisitionFrameRate 才生效。
  if (opt.fps > 0.0) {
    MV_CC_SetBoolValue(impl_->handle, "AcquisitionFrameRateEnable", true);
    ret = MV_CC_SetFloatValue(
      impl_->handle, "AcquisitionFrameRate", static_cast<float>(opt.fps));
    if (ret != MV_OK) {
      err = "设置帧率失败 " + hex_code(ret);
      close();
      return false;
    }
    impl_->fps = opt.fps;
  }

  // 8) 像素格式。选 BGR8/Mono8 这种「已打包」格式，是为了让 SDK 直接给出
  //    step == width × bpp 的紧凑数据，避免上层再处理行尾填充。
  const int pixel_type = (opt.encoding == PixelEncoding::Mono8)
    ? PixelType_Gvsp_Mono8 : PixelType_Gvsp_BGR8_Packed;
  ret = MV_CC_SetEnumValue(impl_->handle, "PixelFormat", static_cast<unsigned int>(pixel_type));
  if (ret != MV_OK) {
    // 部分机型不支持机内 BGR8 转换，这不致命：grab() 里会用 MV_CC_ConvertPixelType 兜底。
    MV_CC_SetEnumValue(
      impl_->handle, "PixelFormat",
      static_cast<unsigned int>(PixelType_Gvsp_Mono8));
  }

  // 9) 开始采集。到这一步相机才真正往主机送数据。
  ret = MV_CC_StartGrabbing(impl_->handle);
  if (ret != MV_OK) {
    err = "MV_CC_StartGrabbing 失败 " + hex_code(ret);
    close();
    return false;
  }

  impl_->opened = true;
  return true;
}

GrabStatus HikCamera::grab(Frame & out, int timeout_ms)
{
  if (!impl_->handle || !impl_->opened) {
    return GrabStatus::Error;
  }

  MV_FRAME_OUT frame_out;
  std::memset(&frame_out, 0, sizeof(frame_out));

  // GetImageBuffer 是阻塞的：最多等 timeout_ms，期间没有新帧返回 MV_E_NODATA。
  int ret = MV_CC_GetImageBuffer(impl_->handle, &frame_out, timeout_ms);
  if (ret == MV_E_NODATA) {
    return GrabStatus::Timeout;   // 没有新帧 —— 上层应跳过这一拍，而不是重发上一帧
  }
  if (ret != MV_OK) {
    return GrabStatus::Error;
  }

  const MV_FRAME_OUT_INFO_EX & info = frame_out.stFrameInfo;
  const auto width = static_cast<std::uint32_t>(info.nWidth);
  const auto height = static_cast<std::uint32_t>(info.nHeight);
  const std::size_t bpp = bytes_per_pixel(impl_->encoding);
  const std::size_t need = static_cast<std::size_t>(width) * height * bpp;

  const int dst_type = (impl_->encoding == PixelEncoding::Mono8)
    ? PixelType_Gvsp_Mono8 : PixelType_Gvsp_BGR8_Packed;

  out.width = width;
  out.height = height;
  out.encoding = impl_->encoding;

  if (static_cast<int>(info.enPixelType) == dst_type) {
    // 相机直接给的就是要的格式：一次 memcpy 拷进 Frame::data。
    // 必须拷 —— frame_out.pBufAddr 指向 SDK 内部缓冲区，FreeImageBuffer 之后内容不受保护。
    out.data.resize(need);
    std::memcpy(out.data.data(), frame_out.pBufAddr, need);
  } else {
    // 格式不符时让 SDK 转一次。转换缓冲挂在 Impl 上复用，避免每帧重新分配。
    if (impl_->convert_buf.size() < need) {
      impl_->convert_buf.resize(need);
    }
    MV_CC_PIXEL_CONVERT_PARAM cvt;
    std::memset(&cvt, 0, sizeof(cvt));
    cvt.nWidth = static_cast<unsigned short>(width);
    cvt.nHeight = static_cast<unsigned short>(height);
    cvt.pSrcData = frame_out.pBufAddr;
    cvt.nSrcDataLen = info.nFrameLen;
    cvt.enSrcPixelType = info.enPixelType;
    cvt.enDstPixelType = static_cast<MvGvspPixelType>(dst_type);
    cvt.pDstBuffer = impl_->convert_buf.data();
    cvt.nDstBufferSize = static_cast<unsigned int>(impl_->convert_buf.size());

    ret = MV_CC_ConvertPixelType(impl_->handle, &cvt);
    if (ret != MV_OK) {
      MV_CC_FreeImageBuffer(impl_->handle, &frame_out);
      return GrabStatus::Error;
    }
    out.data.assign(impl_->convert_buf.begin(), impl_->convert_buf.begin() + cvt.nDstLen);
  }

  // 时间戳：nHostTimeStamp 是 SDK 在帧到达主机时打的毫秒时间（Unix epoch）。
  // 极少数固件给的是相机上电后的相对时间，量级远比 2020 年小，所以做个量级检查，
  // 不像 epoch 毫秒就退回本进程的时钟 —— 宁可用「偏晚但正确」的表，也不要错到 1970 年。
  const std::uint64_t host_ms = info.nHostTimeStamp;
  if (host_ms > 1600000000000ULL) {
    out.stamp_ns = host_ms * 1000000ULL;
    out.stamp_from_camera = true;
  } else {
    out.stamp_ns = 0;            // 0 = 未提供，由节点用自己的时钟补
    out.stamp_from_camera = false;
  }
  out.seq = info.nFrameNum;

  // 归还缓冲区。必须在 memcpy 之后调用，否则上面拷到的可能是别人的画面。
  MV_CC_FreeImageBuffer(impl_->handle, &frame_out);
  return GrabStatus::Ok;
}

void HikCamera::close()
{
  if (impl_->handle == nullptr) {
    return;
  }
  // 顺序固定：停采集 → 关设备 → 销毁句柄。跳过 StopGrabbing 直接 DestroyHandle
  // 在部分固件上会让下一次打开报「设备忙」。
  MV_CC_StopGrabbing(impl_->handle);
  MV_CC_CloseDevice(impl_->handle);
  MV_CC_DestroyHandle(impl_->handle);
  impl_->handle = nullptr;
  impl_->opened = false;
}

#else  // 未编译海康后端

bool HikCamera::open(const CameraOptions &, std::string & err)
{
  err = "本二进制未包含海康后端（编译时未找到 MVS SDK），请装 MVS 后重新 colcon build";
  return false;
}

GrabStatus HikCamera::grab(Frame &, int)
{
  return GrabStatus::Error;
}

void HikCamera::close()
{
}

#endif  // ITL_WITH_HIK

std::string HikCamera::name() const
{
#if defined(ITL_WITH_HIK)
  if (!impl_->model.empty()) {
    return "hik(" + impl_->model + ")";
  }
#endif
  return "hik(未打开)";
}

std::string HikCamera::detail() const
{
#if defined(ITL_WITH_HIK)
  std::ostringstream oss;
  oss << "vendor=hikvision; model=" << impl_->model << "; serial=" << impl_->serial
      << "; exposure_us=" << impl_->exposure_us << "; fps=" << impl_->fps
      << "; pixel_format=" << encoding_name(impl_->encoding);
  return oss.str();
#else
  return "vendor=hikvision; 编译时未包含 MVS SDK";
#endif
}

}  // namespace itl_camera
