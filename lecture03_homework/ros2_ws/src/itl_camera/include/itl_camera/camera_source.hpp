// 相机数据源抽象层：与具体厂商 SDK 无关的「帧」和「数据源」定义。
// 上层（camera_node）只依赖本文件，因此换相机型号不需要改节点代码。
#pragma once

#include <cstdint>
#include <memory>
#include <string>
#include <vector>

namespace itl_camera
{

// 像素编码。这里只保留本周需要的两种「已打包、行内无填充」的格式：
//   Bgr8  —— 每像素 3 字节，顺序是 B、G、R（OpenCV 默认顺序，不是 RGB）
//   Mono8 —— 每像素 1 字节灰度
// 两者都满足 "step == width × 每像素字节数"，可以直接 memcpy 成 sensor_msgs/Image。
enum class PixelEncoding
{
  Bgr8,
  Mono8,
};

// 每像素占多少字节。写成函数而不是散落的 magic number，改编码时只改一处。
inline std::size_t bytes_per_pixel(PixelEncoding enc)
{
  return enc == PixelEncoding::Mono8 ? 1u : 3u;
}

// ROS 的 encoding 字符串（sensor_msgs/Image::encoding 字段的合法取值）
inline const char * encoding_name(PixelEncoding enc)
{
  return enc == PixelEncoding::Mono8 ? "mono8" : "bgr8";
}

// 一帧图像。data 是「紧凑排列」的像素：第 v 行第 u 列的第 c 个通道在
//   data[(v * width + u) * bytes_per_pixel + c]
// 也就是说这里已经没有行尾对齐填充了，上层拿到的 step 恒等于 width × bpp。
struct Frame
{
  std::vector<std::uint8_t> data;   // 像素本体（每抓一帧整体拷贝一次，见 grab() 注释）
  std::uint32_t width = 0;          // 列数 u 方向
  std::uint32_t height = 0;         // 行数 v 方向
  PixelEncoding encoding = PixelEncoding::Bgr8;
  std::uint64_t stamp_ns = 0;       // 采集时刻，Unix epoch 纳秒
  bool stamp_from_camera = false;   // true = 相机/SDK 给的时间；false = 本进程收到时打的表
  std::uint64_t seq = 0;            // 本节点自己累加的帧序号（不是相机的 nFrameNum）
};

// 一次抓帧的结果。三种情况必须分开，不能合并成「成功/失败」两态：
//   Ok      —— 拿到了新帧，可以发布
//   Timeout —— 这段时间内没有新帧到来（例如相机在外部触发模式下没收到触发信号）
//   Error   —— 链路出错（掉线、SDK 返回错误码），通常需要重新打开设备
// Timeout 是正常事件（不能把上一帧旧数据再发一遍冒充新帧）；Error 才需要重连。
enum class GrabStatus
{
  Ok,
  Timeout,
  Error,
};

// 打开相机时的参数。全部来自 ROS 参数，缺省值就是「不主动改相机设置」。
struct CameraOptions
{
  std::string serial;                        // 相机序列号；空 = 用枚举到的第一台
  int exposure_us = -1;                      // 曝光时间，微秒；负值 = 不改（保留相机当前值）
  double gain_db = -1.0;                     // 模拟增益，dB；负值 = 不改
  double fps = 30.0;                         // 期望采集帧率；<= 0 = 不改
  PixelEncoding encoding = PixelEncoding::Bgr8;
  int timeout_ms = 500;                      // 单次 grab 最长等待时间
  int trigger_mode = -1;                     // 触发模式；负值 = 不改（保持相机原有配置）
  std::string replay_dir;                    // 仅 mock 源使用：按文件名顺序回放的图片目录
};

// 所有相机源的共同接口。析构函数负责关设备，所以正常退出路径上不会漏关相机。
class CameraSource
{
public:
  virtual ~CameraSource() = default;

  // 打开设备并开始采集。失败时把原因写进 err 并返回 false（不抛异常：
  // 厂商 SDK 是 C 接口，用错误码而非异常，这里保持一致，避免异常穿过 C 栈帧）。
  virtual bool open(const CameraOptions & opt, std::string & err) = 0;

  // 抓一帧。成功时 out 里是已经拷贝好的像素数据 —— 这一点很关键：
  // 厂商 SDK 交付的往往是自己内部的缓冲区，归还或下次抓帧后内存可能被覆写，
  // 所以必须在归还缓冲区之前把数据拷进 out（讲义 1.4「缓冲区复用」）。
  virtual GrabStatus grab(Frame & out, int timeout_ms) = 0;

  // 停止采集并释放设备。必须幂等：正常退出和异常退出都可能调用不止一次。
  virtual void close() = 0;

  virtual std::string name() const = 0;      // 给日志用，例如 "hik(MV-CS016-10GM)"
  virtual std::string detail() const = 0;    // 设备信息 / 当前参数，写进留样元数据
};

// 创建数据源。kind 取值：auto / hik / mindvision / mock。
// auto 只按「真相机」顺序尝试（海康 → 迈德威视），找不到就报错，绝不悄悄退化成 mock ——
// 合成图的数据一旦被当成真相机画面，比程序直接报错危险得多。
std::unique_ptr<CameraSource> make_source(
  const std::string & kind, const CameraOptions & opt, std::string & err);

// 当前这份二进制里编译进了哪些后端，用于启动时打印和排查「为什么找不到相机」。
std::vector<std::string> available_backends();

}  // namespace itl_camera
