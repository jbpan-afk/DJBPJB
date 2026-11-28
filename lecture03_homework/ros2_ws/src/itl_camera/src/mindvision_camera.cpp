// 迈德威视（MindVision）工业相机数据源（MVSDK，C 接口）。
// 同样只在 CMake 找到 CameraApi.h / libMVSDK.so 时才定义 ITL_WITH_MINDVISION。
#include "itl_camera/mindvision_camera.hpp"

#include <cstring>
#include <sstream>
#include <vector>

#if defined(ITL_WITH_MINDVISION)
#include "CameraApi.h"
#endif

namespace itl_camera
{

struct MindVisionCamera::Impl
{
#if defined(ITL_WITH_MINDVISION)
  CameraHandle handle = -1;                 // MVSDK 的相机句柄，-1 = 未打开
  std::vector<unsigned char> bgr_buf;       // CameraImageProcess 的输出缓冲（BGR 三通道，复用）
  std::string model;                        // 型号，来自 tSdkCameraDevInfo.acModelName
  std::string serial;                       // 序列号，acSn
  int exposure_us = -1;
  double fps = 0.0;
#endif
  PixelEncoding encoding = PixelEncoding::Bgr8;
  bool opened = false;
};

MindVisionCamera::MindVisionCamera()
: impl_(std::make_unique<Impl>())
{
}

MindVisionCamera::~MindVisionCamera()
{
  close();
}

#if defined(ITL_WITH_MINDVISION)

namespace
{

// CameraSdkInit 每个进程只需要调一次，但它每次都会重新枚举 USB 设备，
// 反复调用在同一进程里既慢又可能让已打开的句柄失效。用一个静态标志保证只初始化一次。
bool sdk_initialized = false;

bool ensure_sdk(std::string & err)
{
  if (sdk_initialized) {
    return true;
  }
  // 参数是界面语言，只影响 SDK 自带错误字符串的语言，与采集无关。
  if (CameraSdkInit(1) != CAMERA_STATUS_SUCCESS) {
    err = "CameraSdkInit 失败：检查 MVSDK 的动态库是否在 LD_LIBRARY_PATH / ldconfig 里";
    return false;
  }
  sdk_initialized = true;
  return true;
}

// 把 SDK 返回码翻译成「码 + 说明」，现场排错时不必再查文档。
std::string status_text(int status)
{
  std::ostringstream oss;
  oss << status;
  switch (status) {
    case CAMERA_STATUS_SUCCESS: oss << "(成功)"; break;
    case CAMERA_STATUS_TIME_OUT: oss << "(超时，没有新帧)"; break;
    default: break;
  }
  return oss.str();
}

}  // namespace

bool MindVisionCamera::open(const CameraOptions & opt, std::string & err)
{
  close();   // 允许重复打开（重连）

  impl_->encoding = opt.encoding;

  if (!ensure_sdk(err)) {
    return false;
  }

  // 1) 枚举设备
  tSdkCameraDevInfo dev_list[8];      // MVSDK 的枚举接口要调用者给数组，8 台足够现场用
  INT dev_num = 8;
  int status = CameraEnumerateDevice(dev_list, &dev_num);
  if (status != CAMERA_STATUS_SUCCESS) {
    err = "CameraEnumerateDevice 失败 " + status_text(status);
    return false;
  }
  if (dev_num == 0) {
    err = "未枚举到迈德威视相机：检查 USB 线/供电，以及当前用户是否有 /dev 下相机节点的权限（udev 规则）";
    return false;
  }

  // 2) 按序列号选设备。acSn 是 SDK 给的固定长度字符数组，可能不带结尾 0，
  //    所以构造 std::string 时显式限制长度，避免把后面几个字节的垃圾读进来。
  int chosen = -1;
  for (int i = 0; i < dev_num; ++i) {
    const std::string sn(dev_list[i].acSn, strnlen(dev_list[i].acSn, sizeof(dev_list[i].acSn)));
    if (opt.serial.empty() || sn == opt.serial) {
      chosen = i;
      impl_->serial = sn;
      impl_->model = std::string(
        dev_list[i].acProductName, strnlen(dev_list[i].acProductName, sizeof(dev_list[i].acProductName)));
      break;
    }
  }
  if (chosen < 0) {
    err = "枚举到 " + std::to_string(dev_num) + " 台相机，但没有序列号 " + opt.serial;
    return false;
  }

  // 3) 打开相机。iFileIndex=-1 表示不套用配置文件里的参数组，iFlag=0 默认。
  status = CameraInit(&dev_list[chosen], -1, 0, &impl_->handle);
  if (status != CAMERA_STATUS_SUCCESS) {
    impl_->handle = -1;
    err = "CameraInit 失败 " + status_text(status) + "（常见原因：被厂商 Demo 占用）";
    return false;
  }

  // 4) 输出格式。MVSDK 的原始数据是 Bayer，必须让 ISP 转成 BGR8/Mono8，
  //    否则 CameraGetImageBuffer 拿到的是未去马赛克的原始图。
  const unsigned int out_fmt = (opt.encoding == PixelEncoding::Mono8)
    ? CAMERA_MEDIA_TYPE_MONO8 : CAMERA_MEDIA_TYPE_BGR8;
  status = CameraSetIspOutFormat(impl_->handle, out_fmt);
  if (status != CAMERA_STATUS_SUCCESS) {
    err = "CameraSetIspOutFormat 失败 " + status_text(status) + "（该机型可能不支持所选输出格式）";
    close();
    return false;
  }

  // 5) 触发模式。默认不动相机原有配置（-1）；显式给了才写。
  //    按 MVSDK 约定 0 = 连续采集、1 = 软触发、2 = 硬触发。
  if (opt.trigger_mode >= 0) {
    status = CameraSetTriggerMode(impl_->handle, opt.trigger_mode);
    if (status != CAMERA_STATUS_SUCCESS) {
      err = "CameraSetTriggerMode 失败 " + status_text(status);
      close();
      return false;
    }
  }

  // 6) 曝光：关自动曝光后写手动值，单位微秒。顺序与海康一致，不能反。
  if (opt.exposure_us > 0) {
    CameraSetAeState(impl_->handle, FALSE);
    status = CameraSetExposureTime(impl_->handle, static_cast<double>(opt.exposure_us));
    if (status != CAMERA_STATUS_SUCCESS) {
      err = "CameraSetExposureTime 失败 " + status_text(status);
      close();
      return false;
    }
    impl_->exposure_us = opt.exposure_us;
  }

  // 7) 模拟增益。MVSDK 用整数档位（单位 dB），四舍五入到最近档。
  if (opt.gain_db >= 0.0) {
    CameraSetAnalogGain(impl_->handle, static_cast<INT>(opt.gain_db + 0.5));
  }

  // 8) 帧率：MVSDK 的“帧速”是 0/1/2 档位而非连续值，这里按目标帧率向上取到足够快的档。
  if (opt.fps > 0.0) {
    const int speed_level = (opt.fps >= 30.0) ? 2 : (opt.fps >= 15.0 ? 1 : 0);
    CameraSetFrameSpeed(impl_->handle, speed_level);
    impl_->fps = opt.fps;
  }

  // 9) 开始采集
  status = CameraPlay(impl_->handle);
  if (status != CAMERA_STATUS_SUCCESS) {
    err = "CameraPlay 失败 " + status_text(status);
    close();
    return false;
  }

  impl_->opened = true;
  return true;
}

GrabStatus MindVisionCamera::grab(Frame & out, int timeout_ms)
{
  if (impl_->handle < 0 || !impl_->opened) {
    return GrabStatus::Error;
  }

  tSdkFrameHead head;
  BYTE * raw = nullptr;
  int status = CameraGetImageBuffer(impl_->handle, &head, &raw, static_cast<unsigned int>(timeout_ms));
  if (status == CAMERA_STATUS_TIME_OUT) {
    return GrabStatus::Timeout;   // 没有新帧
  }
  if (status != CAMERA_STATUS_SUCCESS) {
    return GrabStatus::Error;
  }

  const auto width = static_cast<std::uint32_t>(head.iWidth);
  const auto height = static_cast<std::uint32_t>(head.iHeight);
  const std::size_t bpp = bytes_per_pixel(impl_->encoding);
  const std::size_t need = static_cast<std::size_t>(width) * height * bpp;

  if (impl_->bgr_buf.size() < need) {
    impl_->bgr_buf.resize(need);
  }

  // CameraImageProcess 把 raw（Bayer）按 CameraSetIspOutFormat 设定的格式转成成品像素，
  // 顺带做去马赛克、白平衡等 ISP 处理。输出是紧凑排列，没有行尾填充。
  status = CameraImageProcess(impl_->handle, raw, impl_->bgr_buf.data(), &head);
  // 归还 SDK 内部缓冲。必须在这之前完成 process（或 memcpy），否则内存可能被下一帧覆写。
  CameraReleaseImageBuffer(impl_->handle, raw);
  if (status != CAMERA_STATUS_SUCCESS) {
    return GrabStatus::Error;
  }

  out.data.assign(impl_->bgr_buf.begin(), impl_->bgr_buf.begin() + need);
  out.width = width;
  out.height = height;
  out.encoding = impl_->encoding;

  // 时间戳：MVSDK 的 head.uiTimeStamp 是相机上电后的相对毫秒数，不是 Unix epoch，
  // 直接乘 1e6 会得到 1970 年附近的时间。所以这里留 0，让节点用自己的系统钟补齐，
  // 并标记「不是相机给的」——留样元数据里会如实写出这一点。
  out.stamp_ns = 0;
  out.stamp_from_camera = false;
  out.seq = 0;

  return GrabStatus::Ok;
}

void MindVisionCamera::close()
{
  if (impl_->handle < 0) {
    return;
  }
  // 先停采集再反初始化：CameraUnInit 内部会释放 ISP 缓冲，直接反初始化在部分固件上会崩。
  CameraPause(impl_->handle);
  CameraUnInit(impl_->handle);
  impl_->handle = -1;
  impl_->opened = false;
}

#else  // 未编译迈德威视后端

bool MindVisionCamera::open(const CameraOptions &, std::string & err)
{
  err = "本二进制未包含迈德威视后端（编译时未找到 MVSDK），请装 SDK 后重新 colcon build";
  return false;
}

GrabStatus MindVisionCamera::grab(Frame &, int)
{
  return GrabStatus::Error;
}

void MindVisionCamera::close()
{
}

#endif  // ITL_WITH_MINDVISION

std::string MindVisionCamera::name() const
{
#if defined(ITL_WITH_MINDVISION)
  if (!impl_->model.empty()) {
    return "mindvision(" + impl_->model + ")";
  }
#endif
  return "mindvision(未打开)";
}

std::string MindVisionCamera::detail() const
{
#if defined(ITL_WITH_MINDVISION)
  std::ostringstream oss;
  oss << "vendor=mindvision; model=" << impl_->model << "; serial=" << impl_->serial
      << "; exposure_us=" << impl_->exposure_us << "; fps=" << impl_->fps
      << "; pixel_format=" << encoding_name(impl_->encoding);
  return oss.str();
#else
  return "vendor=mindvision; 编译时未包含 MVSDK";
#endif
}

}  // namespace itl_camera
