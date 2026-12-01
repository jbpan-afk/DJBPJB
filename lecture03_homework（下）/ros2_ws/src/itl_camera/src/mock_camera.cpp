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
#include <string>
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

// 合成一帧：深灰背景 + 两块装甲板（红方小板在左、蓝方大板在右），整体按帧序号正弦横移。
// 之所以让画面动，是因为「画面有没有更新」只能靠前后两帧不同来证明 ——
// 一张静止的图无法区分「在取新帧」和「一直重发同一个缓冲区」。
//
// 【为什么一帧里要同时画红板和蓝板】
// 讲义 7.1 要求「红蓝双方都要能检出来」。上一版的替身源只画红方，于是任何
// 「只检红方也能过」的回归都过不了这件事 —— 检测器少检一方时它不会报错，
// 只会在现场表现成「对面颜色打不出来」。同帧双色是最低成本的回归。
//
// 【为什么每块板中间要画一个亮数字】
// 末级证据是「两灯条之间必须有亮的、非细长的内部图案」。没有数字的合成板会被
// 自己的末级规则拒掉（这是对的行为），但如果替身源不画数字，调试时就会误以为
// 「链路断了」而不是「证据不足」。

// 画一块装甲板：两根灯条 + 中间暗底 + 一个亮数字。
// bar_len / spacing 都是「灯条长」与「两根灯条中心距」，两者的比值决定大板还是小板
// （本工程判据是 spacing/len > large_armor_spacing_ratio 为大板）。
void draw_armor(
  cv::Mat & img, int cx, int cy, const cv::Scalar & bar_color,
  int bar_w, int bar_len, int spacing, const std::string & digit)
{
  const int half = spacing / 2;
  const int bar_y = cy - bar_len / 2;
  // 灯条：实心竖条。暗缝（真实灯条中间那圈黑边）这里不画 —— 它属于「形态学是否接断」
  // 的问题，要测它就改用 replay_dir 回放真实照片，合成图只保证「几何对」。
  cv::rectangle(img, cv::Rect(cx - half - bar_w / 2, bar_y, bar_w, bar_len), bar_color,
    cv::FILLED);
  cv::rectangle(img, cv::Rect(cx + half - bar_w / 2, bar_y, bar_w, bar_len), bar_color,
    cv::FILLED);
  // 中间的板面：比背景略亮、但远低于灯条。它的颜色随灯条同色系偏一点点，
  // 因为真实装甲板的白漆会反射灯条的光。
  const cv::Scalar face(bar_color[0] * 0.18, bar_color[1] * 0.18, bar_color[2] * 0.18 + 26);
  cv::rectangle(img, cv::Rect(cx - half + bar_w, bar_y + bar_len / 8,
      2 * half - 2 * bar_w, bar_len * 3 / 4), face, cv::FILLED);
  // 数字：亮白投影字。字高取灯条长的 55%，保证它能落进「内部区域」的判定框内
  // 且面积占比远大于 digit_min_area_frac（默认 0.02）。
  const double scale = bar_len * 0.55 / 32.0;
  const int th = std::max(2, bar_len / 24);
  int base = 0;
  const cv::Size ts = cv::getTextSize(digit, cv::FONT_HERSHEY_SIMPLEX, scale, th, &base);
  cv::putText(img, digit, cv::Point(cx - ts.width / 2, cy + ts.height / 2 - base / 2),
    cv::FONT_HERSHEY_SIMPLEX, scale, cv::Scalar(238, 238, 238), th, cv::LINE_AA);
}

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

  // 0.5 秒一个周期（按 30 fps 估算），整幅画面横移幅度 ±60 像素
  const double phase = static_cast<double>(seq) / 15.0;
  const int shift = static_cast<int>(60.0 * std::sin(phase));

  if (encoding == itl_camera::PixelEncoding::Mono8) {
    // 灰度图里没有颜色可用。检测器要求灯条有明确的通道差，所以灰度下它检不出东西是
    // 预期行为（节点会走「有效帧无目标」分支）。这里仍画亮两块，只是为了让画面有变化。
    cv::rectangle(img, cv::Rect(240 + shift, 390, 16, 180), cv::Scalar(230), cv::FILLED);
    cv::rectangle(img, cv::Rect(504 + shift, 390, 16, 180), cv::Scalar(230), cv::FILLED);
    return;
  }

  // Scalar 的顺序是 B、G、R —— 红色是 (0,0,255)，写成 (255,0,0) 会得到蓝色。
  // 红方：小板（spacing/len = 280/180 ≈ 1.56，远小于分界 2.85）
  draw_armor(img, 380 + shift, 480, cv::Scalar(0, 0, 255), 16, 180, 280, "4");
  // 蓝方：大板（spacing/len = 470/115 ≈ 4.09，与真实大板的物理比例一致）
  draw_armor(img, 900 + shift, 470, cv::Scalar(255, 60, 0), 14, 115, 470, "2");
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
