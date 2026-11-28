// 无相机时的替身数据源。用途只有一个：在没有工业相机的机器上验证
// 「取帧 → 组帧 → 发布」这条链路是通的（以及给下周的检测算法造调试素材）。
// 它不是测量设备，输出不能当作「同帧留样」的交付物。
#include "itl_camera/mock_camera.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstring>
#include <filesystem>
#include <sstream>
#include <thread>
#include <vector>

#include <opencv2/core.hpp>
#include <opencv2/imgcodecs.hpp>
#include <opencv2/imgproc.hpp>

namespace itl_camera
{

struct MockCamera::Impl
{
  PixelEncoding encoding = PixelEncoding::Bgr8;
  double fps = 30.0;
  std::vector<std::string> replay_files;    // replay_dir 下按文件名排好序的图片
  std::size_t replay_index = 0;             // 回放到第几张
  std::uint64_t seq = 0;                    // 合成帧序号，用来让画面「动起来」
  std::chrono::steady_clock::time_point next_tick{};   // 下一帧的应发时刻，用于限速
  bool opened = false;
};

MockCamera::MockCamera()
: impl_(std::make_unique<Impl>())
{
}

MockCamera::~MockCamera()
{
  close();
}

namespace
{

// 合成一帧：深灰背景 + 两条红色竖条（模拟灯条），竖条位置按帧序号做正弦摆动。
// 之所以让画面动，是因为「画面有没有更新」只能靠前后两帧不同来证明 ——
// 一张静止的图无法区分「在取新帧」和「一直重发同一个缓冲区」。
void render_synthetic(
  cv::Mat & img, std::uint64_t seq, itl_camera::PixelEncoding encoding)
{
  const int width = 1280;
  const int height = 960;
  if (encoding == itl_camera::PixelEncoding::Mono8) {
    img.create(height, width, CV_8UC1);
  } else {
    img.create(height, width, CV_8UC3);
  }
  img.setTo(cv::Scalar::all(40));

  // 0.5 秒一个周期（按 30 fps 估算），幅度 ±60 像素
  const double phase = static_cast<double>(seq) / 15.0;
  const int shift = static_cast<int>(60.0 * std::sin(phase));
  const int cx = width / 2 + shift;
  const int bar_w = 14;
  const int bar_h = 180;
  const int bar_y = height / 2 - bar_h / 2;

  if (encoding == itl_camera::PixelEncoding::Mono8) {
    // 灰度图里没有颜色可用，就把灯条画亮一些，保证在灰度下也是可见的对比度
    cv::rectangle(img, cv::Rect(cx - 120, bar_y, bar_w, bar_h), cv::Scalar(230), cv::FILLED);
    cv::rectangle(img, cv::Rect(cx + 106, bar_y, bar_w, bar_h), cv::Scalar(230), cv::FILLED);
    cv::rectangle(img, cv::Rect(cx - 106, bar_y + 30, 212, bar_h - 60), cv::Scalar(150),
      cv::FILLED);
  } else {
    // Scalar 的顺序是 B、G、R —— 红色是 (0,0,255)，写成 (255,0,0) 会得到蓝色
    const cv::Scalar red(0, 0, 255);
    // 中间那块「装甲板」比背景还暗、且不带蓝分量。上一版画的是 (20,20,90)，
    // 蓝通道比红通道还高，通道差 R-B 直接饱和成 0 —— 画出来的板子在检测里根本不存在，
    // 两根灯条也就变成「两条互不相关的竖线」，配不成对。现在改成暗而微偏红，
    // 让 R-B 有个小正值，既不会被阈值选中，也不是「负值被截断」那种假象。
    cv::rectangle(img, cv::Rect(cx - 106, bar_y + 30, 212, bar_h - 60), cv::Scalar(8, 10, 28),
      cv::FILLED);
    cv::rectangle(img, cv::Rect(cx - 120, bar_y, bar_w, bar_h), red, cv::FILLED);
    cv::rectangle(img, cv::Rect(cx + 106, bar_y, bar_w, bar_h), red, cv::FILLED);
  }
}

}  // namespace

bool MockCamera::open(const CameraOptions & opt, std::string & err)
{
  close();
  impl_->encoding = opt.encoding;
  impl_->fps = (opt.fps > 0.0) ? opt.fps : 30.0;
  impl_->seq = 0;
  impl_->replay_index = 0;
  impl_->replay_files.clear();

  if (!opt.replay_dir.empty()) {
    namespace fs = std::filesystem;
    std::error_code ec;
    if (!fs::is_directory(opt.replay_dir, ec)) {
      err = "replay_dir 不是目录：" + opt.replay_dir;
      return false;
    }
    // 只要常见图片后缀，且排序后再用 —— 目录遍历顺序不保证稳定，
    // 不排序的话每次运行回放顺序都可能不同，没法复现问题。
    for (const auto & entry : fs::directory_iterator(opt.replay_dir, ec)) {
      if (!entry.is_regular_file()) {
        continue;
      }
      const std::string ext = entry.path().extension().string();
      if (ext == ".png" || ext == ".PNG" || ext == ".jpg" || ext == ".JPG" ||
        ext == ".bmp" || ext == ".BMP")
      {
        impl_->replay_files.push_back(entry.path().string());
      }
    }
    std::sort(impl_->replay_files.begin(), impl_->replay_files.end());
    if (impl_->replay_files.empty()) {
      err = "replay_dir 里没有可用图片（png/jpg/bmp）：" + opt.replay_dir;
      return false;
    }
  }

  impl_->next_tick = std::chrono::steady_clock::now();
  impl_->opened = true;
  return true;
}

GrabStatus MockCamera::grab(Frame & out, int timeout_ms)
{
  if (!impl_->opened) {
    return GrabStatus::Error;
  }

  // 限速：按目标帧率把「本帧应发时刻」往后推，睡眠到点再返回。
  // 没有这一步，抓帧循环会全速空转，测得的上千 fps 与真实相机无关。
  const auto period = std::chrono::duration_cast<std::chrono::steady_clock::duration>(
    std::chrono::duration<double>(1.0 / std::max(1.0, impl_->fps)));
  impl_->next_tick += period;
  const auto now = std::chrono::steady_clock::now();
  if (impl_->next_tick > now) {
    const auto sleep_left = impl_->next_tick - now;
    // 超过超时时间就先返回 Timeout，让上层走「没拿到帧」的分支，行为与真机一致
    if (sleep_left > std::chrono::milliseconds(timeout_ms)) {
      return GrabStatus::Timeout;
    }
    std::this_thread::sleep_for(sleep_left);
  } else {
    // 落后太多（例如上一帧处理很慢）就重置节拍，避免之后持续「补帧」狂发
    impl_->next_tick = now;
  }

  cv::Mat img;
  if (!impl_->replay_files.empty()) {
    // 回放模式：每次读文件而不做缓存，读取失败就跳过这一帧
    const std::string & path = impl_->replay_files[impl_->replay_index];
    impl_->replay_index = (impl_->replay_index + 1) % impl_->replay_files.size();
    img = cv::imread(path, cv::IMREAD_COLOR);
    if (img.empty()) {
      return GrabStatus::Error;
    }
    if (impl_->encoding == PixelEncoding::Mono8) {
      cv::cvtColor(img, img, cv::COLOR_BGR2GRAY);   // 彩色转灰度是不可逆映射，这里只是模拟 mono 相机
    }
  } else {
    render_synthetic(img, impl_->seq, impl_->encoding);
  }

  // cv::Mat → Frame::data：逐行拷贝，并丢掉可能存在的行尾填充。
  // 直接 memcpy(img.data, w*h*bpp) 在 Mat 有 padding 时会把填充字节也拷进来。
  out.width = static_cast<std::uint32_t>(img.cols);
  out.height = static_cast<std::uint32_t>(img.rows);
  out.encoding = impl_->encoding;
  const std::size_t row_bytes = static_cast<std::size_t>(img.cols) * bytes_per_pixel(impl_->encoding);
  out.data.resize(row_bytes * static_cast<std::size_t>(img.rows));
  for (int v = 0; v < img.rows; ++v) {
    std::memcpy(out.data.data() + static_cast<std::size_t>(v) * row_bytes, img.ptr(v), row_bytes);
  }

  out.stamp_ns = 0;            // 0 = 由节点用自己的系统钟打时间戳
  out.stamp_from_camera = false;
  out.seq = impl_->seq++;
  return GrabStatus::Ok;
}

void MockCamera::close()
{
  impl_->replay_files.clear();
  impl_->opened = false;
}

std::string MockCamera::name() const
{
  return impl_->replay_files.empty() ? "mock(合成图)" : "mock(回放)";
}

std::string MockCamera::detail() const
{
  std::ostringstream oss;
  oss << "vendor=mock; mode=" << (impl_->replay_files.empty() ? "synthetic" : "replay")
      << "; frames_in_dir=" << impl_->replay_files.size()
      << "; fps=" << impl_->fps << "; pixel_format=" << encoding_name(impl_->encoding);
  return oss.str();
}

}  // namespace itl_camera
