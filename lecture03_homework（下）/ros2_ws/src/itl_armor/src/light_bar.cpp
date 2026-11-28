#include "itl_armor/light_bar.hpp"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <vector>

#include <opencv2/imgproc.hpp>

namespace itl_armor
{

namespace
{
constexpr double kPi = 3.14159265358979323846;

// 「拒因代码」。数值本身没有含义，只是让 make_light_bar_verbose 用一个 int 表达六种结果，
// 调用方拿它去给 LightBarStats 对应的计数器加一。
enum RejectCode
{
  kRejectArea = 1,
  kRejectLength = 2,
  kRejectAspect = 3,
  kRejectFill = 4,
  kRejectTilt = 5,
  kRejectContrast = 6,
};

// 给一个轮廓，按「长边是灯条方向」求出 length / width / angle。
// 单独抽出来，是因为 make_light_bar() 需要在「筛形状」和「填结果」两处用到同一套参数，
// 分开算两次很容易算出不一致的角度。
struct BarShape
{
  float length = 0.0f;
  float width = 0.0f;
  float angle_deg = 0.0f;
  cv::Point2f center;
  std::array<cv::Point2f, 4> corners{{}};
};

BarShape measure_shape(const std::vector<cv::Point> & contour)
{
  BarShape s;
  // minAreaRect 是「面积最小的外接旋转矩形」。对灯条这种细长条，它比 fitEllipse 稳：
  // 椭圆拟合要求轮廓点足够多，灯条边缘被削平时会把长轴估歪；
  // 而灯条的四条边在图像里本来就接近直线，最小外接矩形基本贴合真实边界。
  const cv::RotatedRect rect = cv::minAreaRect(contour);
  s.center = rect.center;
  s.length = std::max(rect.size.width, rect.size.height);
  s.width = std::min(rect.size.width, rect.size.height);

  cv::Point2f v[4];
  rect.points(v);

  // 角度：从四条边里挑最长的那条来算，保证拿到的一定是「长边」的方向。
  // RotatedRect::angle 在 OpenCV 4.x 里是「与 x 轴夹角」「width 与 height 谁对应哪条边」
  // 一堆约定，直接用很容易绕错；从顶点里找最长边没有歧义。
  float best_len = -1.0f;
  cv::Point2f dir(1.0f, 0.0f);
  for (int i = 0; i < 4; ++i) {
    const cv::Point2f e = v[(i + 1) % 4] - v[i];
    const float len = std::sqrt(e.x * e.x + e.y * e.y);
    if (len > best_len) {
      best_len = len;
      dir = e;
    }
  }
  s.angle_deg = normalize_angle_deg(
    static_cast<float>(std::atan2(dir.y, dir.x) * 180.0 / kPi));

  for (int i = 0; i < 4; ++i) {
    s.corners[static_cast<std::size_t>(i)] = v[i];
  }
  order_corners(s.corners);
  return s;
}

// 双线性采样。灯条在远景只有 1～2 像素宽，套最近邻会把「半个像素」的信息直接扔掉，
// 而半高宽的精度本来就是亚像素级的，所以这里必须插值。
inline float sample_bilinear(const cv::Mat & img, float x, float y)
{
  const int x0 = static_cast<int>(std::floor(x));
  const int y0 = static_cast<int>(std::floor(y));
  const int x1 = std::min(x0 + 1, img.cols - 1);
  const int y1 = std::min(y0 + 1, img.rows - 1);
  const float fx = x - static_cast<float>(x0);
  const float fy = y - static_cast<float>(y0);
  const float v00 = img.at<uchar>(y0, x0);
  const float v01 = img.at<uchar>(y0, x1);
  const float v10 = img.at<uchar>(y1, x0);
  const float v11 = img.at<uchar>(y1, x1);
  // 讲义 3.1：先把整数转成浮点再插值，不要在 uint8 上做运算（会截断，正负信息都没了）
  return (v00 * (1.0f - fx) + v01 * fx) * (1.0f - fy) + (v10 * (1.0f - fx) + v11 * fx) * fy;
}

// 灯条内部 / 周围一圈的通道差均值。
//
// 为什么需要它：二值掩膜只记录「选中/未选中」，不记录「有多亮」。
// 于是「5 m 外 7 个像素的真灯条」和「7 个像素的噪声团」在掩膜上完全一样，
// 只能靠形状规则（面积下限）区分 —— 而面积恰恰会随着距离连续变化。
// 回到灰度上，两者的区别是压倒性的：真灯条内部 190+，周围 30；噪声团内部 65，周围 55。
//
// 做法：在轮廓的外接框（外扩 2 px）里，用两种掩膜各求一次均值：
//   内部 = 轮廓自己；周围 = 外扩后的框减去「轮廓膨胀 5 px 的结果」。
// 取「膨胀之后再减」而不是「框减轮廓」，是为了让周围那一圈真的贴着灯条边缘 ——
// 直接拿整个框减轮廓，框越大混进来的远处背景越多，对比度会被稀释。
void measure_photometry(const cv::Mat & gray_diff, const std::vector<cv::Point> & contour,
  const cv::Rect & bbox, float & inside_mean, float & surround_mean)
{
  inside_mean = 0.0f;
  surround_mean = 0.0f;
  if (gray_diff.empty()) {
    return;
  }
  const cv::Rect roi_rect = (bbox + cv::Point(-5, -5) + cv::Size(10, 10)) &
    cv::Rect(0, 0, gray_diff.cols, gray_diff.rows);
  if (roi_rect.width < 3 || roi_rect.height < 3) {
    return;
  }
  const cv::Mat roi = gray_diff(roi_rect);

  // 把轮廓点搬到 ROI 局部坐标系（讲义 2.3：ROI 视图的坐标是局部坐标，必须减原点）
  std::vector<cv::Point> local;
  local.reserve(contour.size());
  for (const auto & p : contour) {
    local.emplace_back(p.x - roi_rect.x, p.y - roi_rect.y);
  }
  cv::Mat inside(roi.size(), CV_8UC1, cv::Scalar(0));
  cv::fillPoly(inside, std::vector<std::vector<cv::Point>>{local}, cv::Scalar(255));

  cv::Mat grown;
  cv::dilate(inside, grown, cv::getStructuringElement(cv::MORPH_RECT, cv::Size(5, 5)));
  cv::Mat ring;
  cv::subtract(grown, inside, ring);

  // 灯条内部的「代表亮度」用 75 分位，不用均值。
  //
  // 为什么（实测踩出来的）：形态学膨胀会把 1 px 宽的真灯条撑成 3 px，掩膜里因此有
  // 三分之二的像素是两侧的暗边。5 m 外的灯条：亮芯 102，两侧 20 → 均值只有 47；
  // 而旁边的噪声团均值也有 35。两者一减，真灯条对比度 27、噪声 15 —— 门限 20 正好
  // 卡在中间，成片地误杀远景目标（表现是「同一个目标只检出一根灯条」）。
  // 75 分位取到的就是那条亮芯（3 列里最亮的 1 列恰好是 75% 那条分界），
  // 而噪声团没有「亮芯」可言，75 分位仍接近它自己的均值。
  std::vector<float> vals;
  vals.reserve(static_cast<std::size_t>(cv::countNonZero(inside)));
  for (int y = 0; y < roi.rows; ++y) {
    const uchar * prow = roi.ptr<uchar>(y);
    const uchar * mrow = inside.ptr<uchar>(y);
    for (int x = 0; x < roi.cols; ++x) {
      if (mrow[x] != 0) {
        vals.push_back(static_cast<float>(prow[x]));
      }
    }
  }
  if (vals.empty()) {
    return;
  }
  const std::size_t k = static_cast<std::size_t>(0.90 * static_cast<double>(vals.size() - 1));
  std::nth_element(vals.begin(), vals.begin() + static_cast<std::ptrdiff_t>(k), vals.end());
  inside_mean = vals[k];

  if (cv::countNonZero(ring) > 0) {
    surround_mean = static_cast<float>(cv::mean(roi, ring)[0]);
  } else {
    surround_mean = static_cast<float>(cv::mean(roi)[0]);
  }
}

// 用灰度剖面的「半高点」重测灯条长度。
//
// ---- 为什么不能直接用掩膜量出来的长度 ----
// 掩膜的边界是「灰度 > 阈值」这条等值线。阈值一动，这条线就动：阈值取高，灯条的暗边
// 被切掉，长度变短；取低，边缘被撑出去，长度变长。于是同一个目标在不同光照下量出来的
// 长度可以差一倍 —— 而大/小装甲板的判据是「间距 / 平均灯条长度」，分母一漂，比值就漂。
// 实测（失焦 σ=1.6，3 m 外大装甲板）：真实灯条 14.7 px，掩膜量到 7 px，间距比从 3.9 涨到 6.5，
// 「大装甲板」被判成间距超限直接拒掉。
//
// ---- 半高点为什么是对的 ----
// 灯条在图像上的亮度剖面，理想情况下是一个矩形被镜头/传感器模糊成「平顶 + 两侧斜坡」。
// 这种剖面的**边缘真实位置**定义在半高点上（50% 处），而不是任意阈值上 ——
// 这也是光学里测边缘的标准做法。半高点与阈值无关，只与光斑本身有关，
// 所以换光照、换距离，量出来的长度都是同一个物理量。
//
// 返回 false 表示这次测量不可信（剖面太平、或半高点找不到），调用方保持原值。
bool fit_bar_extent(const cv::Mat & gray_diff, const LightBar & bar, const LightBarParams & p,
  float & refined_length, float & center_shift)
{
  refined_length = bar.length;
  center_shift = 0.0f;
  if (gray_diff.empty() || bar.length < 3.0f) {
    return false;
  }

  const cv::Point2f u = bar.along_dir();
  const cv::Point2f v = bar.across_dir();
  const float half = 0.5f * bar.length;
  // 采样范围两端各多留 2 px：半高点有可能落在掩膜边界之外（阈值偏高的典型情形），
  // 采样区不够宽就永远找不到它。
  const float span = half + 2.0f;
  const int n = std::max(9, static_cast<int>(std::lround(2.0f * span / 0.5f)) + 1);
  const float dt = (2.0f * span) / static_cast<float>(n - 1);

  // 横向取样位置。窄灯条只在中心线上取一个采样。
  //
  // 为什么（实测量出来的偏差）：掩膜宽度是膨胀之后的（1 px 的亮芯会变成 3 px），
  // 如果按 0.3×宽 去取 ±0.9 px 的横向偏移，这两个采样点已经落到灯条外面了，
  // 取平均等于把剖面**削低**，半高点被推到灯条外面 —— 5 m 外的灯条实测长度被高估 25%，
  // 间距比从 2.24 掉到 1.77，小块板被判成更小的值、大块板压到分界附近。
  // 4 px 以上的宽灯条才需要三点平均（抑制单行噪声）。
  const float w_off = (bar.width >= 4.0f) ? std::min(0.30f * bar.width, 1.5f) : 0.0f;
  const float offsets[3] = {-w_off, 0.0f, w_off};

  std::vector<float> prof(static_cast<std::size_t>(n), 0.0f);
  std::size_t peak_idx = 0;
  for (int i = 0; i < n; ++i) {
    const float t = -span + dt * static_cast<float>(i);
    float acc = 0.0f;
    int cnt = 0;
    for (float dv : offsets) {
      const cv::Point2f pt = bar.center + u * t + v * dv;
      if (pt.x < 1.0f || pt.y < 1.0f || pt.x >= gray_diff.cols - 2.0f ||
        pt.y >= gray_diff.rows - 2.0f)
      {
        continue;
      }
      acc += sample_bilinear(gray_diff, pt.x, pt.y);
      ++cnt;
    }
    prof[static_cast<std::size_t>(i)] = cnt > 0 ? acc / static_cast<float>(cnt) : 0.0f;
    if (prof[static_cast<std::size_t>(i)] > prof[peak_idx]) {
      peak_idx = static_cast<std::size_t>(i);
    }
  }

  const float peak = prof[peak_idx];
  const bool kTrace = std::getenv("ITL_EXTENT_TRACE") != nullptr;
  if (kTrace) {
    std::fprintf(stderr, "[extent] 掩膜长=%.1f 采样 %d 点 剖面:", bar.length, n);
    for (int i = 0; i < n; ++i) std::fprintf(stderr, " %.0f", prof[static_cast<std::size_t>(i)]);
    std::fprintf(stderr, "\n");
  }
  // 背景电平取两端各 3 个采样的均值。用两端而不是全段最小值：
  // 灯条旁边可能紧贴着板体的深色区，也可能贴着数字牌的白底，两端更接近「外围」。
  const float bg = 0.25f * (prof[0] + prof[1] + prof[static_cast<std::size_t>(n - 2)] +
    prof[static_cast<std::size_t>(n - 1)]);
  // 峰值必须明显高于背景，否则这不是一根灯条，剖面也就没有半高点可言。
  if (peak - bg < 8.0f) {
    if (kTrace) std::fprintf(stderr, "[extent] 剖面太平 peak=%.0f bg=%.0f\n", peak, bg);
    return false;
  }
  const float half_level = bg + 0.5f * (peak - bg);

  const auto t_at = [&](int i) { return -span + dt * static_cast<float>(i); };

  // 从**两端往里**找第一个越过半高的采样点，而不是从峰值往外找第一个跌破的。
  //
  // 这一条是踩坑之后改的。灯条不是一整块发光体，它由几段贴片 LED 组成，段与段之间
  // 有一两像素的暗缝（合成器里按每 12 mm 一条画出来）。从峰值往外找「第一次跌破半高」，
  // 会先撞上**内部的暗缝**而不是灯条的端头 —— 实测剖面
  //   3 4 2 ... 91 178 176 174 176 178 106 33 107 181 179 ...
  // 在 index 17 处降到 33（暗缝），于是把 14 px 的灯条量成 10 px。
  // 从两端往里找则完全不受内部起伏影响：只要端头低于半高、灯芯高于半高，量到的就是外沿。
  int i_left = -1;
  for (int i = 0; i < n; ++i) {
    if (prof[static_cast<std::size_t>(i)] >= half_level) {
      i_left = i;
      break;
    }
  }
  int i_right = -1;
  for (int i = n - 1; i >= 0; --i) {
    if (prof[static_cast<std::size_t>(i)] >= half_level) {
      i_right = i;
      break;
    }
  }
  if (i_left < 0 || i_right <= i_left) {
    if (kTrace) std::fprintf(stderr, "[extent] 剖面没有越过半高的段\n");
    return false;
  }
  // 得到「跨过半高」的两个采样点之后，再向各自的外侧做一次线性插值，落到亚像素位置。
  float t_left = t_at(i_left);
  if (i_left > 0) {
    const float f0 = prof[static_cast<std::size_t>(i_left - 1)];
    const float f1 = prof[static_cast<std::size_t>(i_left)];
    const float frac = (half_level - f0) / std::max(1e-3f, f1 - f0);
    t_left = t_at(i_left - 1) + frac * dt;
  }
  float t_right = t_at(i_right);
  if (i_right + 1 < n) {
    const float f0 = prof[static_cast<std::size_t>(i_right + 1)];
    const float f1 = prof[static_cast<std::size_t>(i_right)];
    const float frac = (half_level - f0) / std::max(1e-3f, f1 - f0);
    t_right = t_at(i_right + 1) - frac * dt;
  }

  const float len = t_right - t_left;
  // 合理性上下界：测出来的长度必须还在「掩膜长度」的同一个量级。
  // 这不是为了修正，而是为了不修坏 —— 灯条旁边紧贴着另一根亮条时，半高点会落到隔壁去，
  // 量出两倍长；那种情况下宁可退回掩膜的测量值。
  if (len < p.extent_min_ratio * bar.length || len > p.extent_max_ratio * bar.length) {
    if (kTrace) std::fprintf(stderr, "[extent] 长度越界 len=%.1f 掩膜=%.1f\n", len, bar.length);
    return false;
  }
  refined_length = len;
  center_shift = 0.5f * (t_left + t_right);
  return true;
}

// 用「中心 + 两个方向 + 半长半宽」重建四个角点，然后统一排序。
// 为什么要重建而不是直接挪原角点：重测长度之后，四个角点的位置是一个确定的矩形，
// 用参数重建比「在旧角点上各加一个增量」更不容易写出符号错误。
void rebuild_corners(LightBar & bar)
{
  const cv::Point2f u = bar.along_dir();
  const cv::Point2f v = bar.across_dir();
  const float hl = 0.5f * bar.length;
  const float hw = 0.5f * bar.width;
  bar.corners[0] = bar.center + u * hl + v * hw;
  bar.corners[1] = bar.center + u * hl - v * hw;
  bar.corners[2] = bar.center - u * hl - v * hw;
  bar.corners[3] = bar.center - u * hl + v * hw;
  order_corners(bar.corners);
}

}  // namespace

float normalize_angle_deg(float deg)
{
  // 折到 [-90, 90)：竖直的灯条 atan2 可能给 +89.9 也可能给 -90.1，
  // 不折的话「是否平行」「是否竖直」这些判断会在边界上随机失败。
  while (deg >= 90.0f) {
    deg -= 180.0f;
  }
  while (deg < -90.0f) {
    deg += 180.0f;
  }
  return deg;
}

float angle_diff_deg(float a, float b)
{
  const float d = std::abs(normalize_angle_deg(a - b));
  return std::min(d, 180.0f - d);
}

cv::Point2f LightBar::across_dir() const
{
  // 灯条方向的单位向量 (cos a, sin a)，转 90° 得到垂直方向。
  const double rad = angle_deg * kPi / 180.0;
  const cv::Point2f dir(static_cast<float>(std::cos(rad)), static_cast<float>(std::sin(rad)));
  cv::Point2f across(-dir.y, dir.x);
  // 统一让 across 的 x 分量为正，使「左 / 右」在全工程里是同一个含义：
  // 灯条竖直时 across = (1, 0)，倾斜时它仍然指向「偏右」的一侧。
  if (across.x < 0.0f || (across.x == 0.0f && across.y < 0.0f)) {
    across = -across;
  }
  return across;
}

cv::Point2f LightBar::along_dir() const
{
  const double rad = angle_deg * kPi / 180.0;
  return cv::Point2f(static_cast<float>(std::cos(rad)), static_cast<float>(std::sin(rad)));
}

void order_corners(std::array<cv::Point2f, 4> & pts)
{
  // 目标顺序：TL、TR、BR、BL（顺时针）。下游拿它做透视变换切数字区，
  // 这个顺序一旦错了，切出来的图会镜像或转 90°。
  //
  // 做法：先按 y 分成「上边两点 / 下边两点」，上边两点按 x 升序 = TL、TR，
  // 下边两点按 x 降序 = BR、BL。灯条的倾角被 max_tilt_deg 限制在 35° 以内，
  // 所以「哪两点在上」永远是明确的。
  //
  // ---- 这里修过一个老 bug ----
  // 第四讲第一版是「按 x 排序分成左右两组，再各自按 y 排」，然后交换第 2、3 个，
  // 注释写的是得到 TL、TR、BR、BL，实际得到的是 TL、TR、**BL、BR**。
  // 灯条竖直时 2、3 号点的差别只有几像素，看不出来；一旦 roll 倾斜 15°，
  // 数字 ROI 的四个源点顺序就乱了，切出来的图会轻微错切。现在按 y 分组，顺序是确定的。
  std::sort(pts.begin(), pts.end(), [](const cv::Point2f & a, const cv::Point2f & b) {
    return a.y < b.y;
  });
  // 前两个是上面两点，后两个是下面两点
  if (pts[0].x > pts[1].x) {
    std::swap(pts[0], pts[1]);
  }
  if (pts[2].x < pts[3].x) {
    std::swap(pts[2], pts[3]);
  }
  // 现在是 TL、TR、BR、BL
}

bool make_light_bar(const cv::Mat & binary, const std::vector<cv::Point> & contour,
  const LightBarParams & p, LightBar & out)
{
  return make_light_bar_verbose(binary, contour, p, out) == 0;
}

// 返回值就用 LightBarStats 的字段名当「拒因代码」，0 表示通过。
// 这样调用方既能把计数加上去，也能在调参时打印「这个轮廓栽在哪条规则上」。
int make_light_bar_verbose(const cv::Mat & binary, const std::vector<cv::Point> & contour,
  const LightBarParams & p, LightBar & out, const cv::Mat & gray_diff, bool * refined,
  BarTrace * trace)
{
  if (refined != nullptr) {
    *refined = false;
  }
  // 体检记录：边量边填，被拒的时候也能看出「量到了多少」。
  BarTrace local;
  const auto done = [&](int code) {
      if (trace != nullptr) {
        local.code = code;
        *trace = local;
      }
      return code;
    };

  if (contour.size() < 4 || binary.empty()) {
    return done(kRejectArea);   // 退化轮廓：点数不够，谈不上面积/长度
  }

  const double image_area = static_cast<double>(binary.cols) * binary.rows;
  const double contour_area = cv::contourArea(contour);
  local.area = static_cast<float>(contour_area);
  // 面积：太小是噪声，太大是整片反光（灯条在 1280×960 图里很少超过全图的 5%）。
  if (contour_area < p.min_area || contour_area > image_area * p.max_area_ratio) {
    return done(kRejectArea);
  }

  const BarShape s = measure_shape(contour);
  local.center = s.center;
  local.length = s.length;
  local.width = s.width;
  local.aspect = s.width > 0.0f ? s.length / s.width : 0.0f;
  local.tilt_deg = 90.0f - std::abs(s.angle_deg);
  if (s.length < p.min_length || s.width < 1.0f) {
    return done(kRejectLength);
  }
  // 长宽比：灯条是细长条，接近正方形的东西（反光斑、灯管镇流器）在这里被排除。
  if (local.aspect < p.min_aspect || local.aspect > p.max_aspect) {
    return done(kRejectAspect);
  }
  // 凸度：轮廓面积 ÷ 外接矩形面积。「实心长条」接近 1；几个亮点串成的轮廓、树枝、反光碎片
  // 会明显偏小。这是「形状像不像灯条」最便宜的一个判据，也是唯一不依赖朝向的。
  const float fill_ratio = static_cast<float>(contour_area / (s.length * s.width));
  local.fill_ratio = fill_ratio;
  if (fill_ratio < p.min_fill_ratio) {
    return done(kRejectFill);
  }
  // 倾角：装甲板装在机器人侧面，正对时灯条竖直，机器人歪一点会带十几度，但不会横过来。
  // 横着的细长亮条几乎都是天花板灯管、显示器边框、桌沿。
  if (local.tilt_deg > p.max_tilt_deg) {
    return done(kRejectTilt);
  }

  out.center = s.center;
  out.length = s.length;
  out.width = s.width;
  out.angle_deg = s.angle_deg;
  out.area = static_cast<float>(contour_area);
  out.fill_ratio = fill_ratio;
  out.corners = s.corners;

  // ---- 光度校验：比周围亮多少 ----
  // 放在几何规则之后：几何规则便宜（不需要再读灰度），光度校验要建掩膜、求分位数，
  // 让便宜的规则先挡掉大多数轮廓，这里就只剩个位数的候选。
  measure_photometry(gray_diff, contour, cv::boundingRect(contour), out.inside_mean,
    out.surround_mean);
  out.contrast = out.inside_mean - out.surround_mean;
  local.inside_mean = out.inside_mean;
  local.surround_mean = out.surround_mean;
  local.contrast = out.contrast;
  if (!gray_diff.empty() && out.contrast < p.min_contrast) {
    return done(kRejectContrast);
  }

  // ---- 用灰度半高点重测长度 ----
  if (p.refine_extent && !gray_diff.empty()) {
    float len = out.length;
    float shift = 0.0f;
    if (fit_bar_extent(gray_diff, out, p, len, shift)) {
      out.length = len;
      out.center += out.along_dir() * shift;
      rebuild_corners(out);
      local.length = out.length;
      local.center = out.center;
      if (refined != nullptr) {
        *refined = true;
      }
    }
  }
  return done(0);
}

std::vector<LightBar> find_light_bars(const cv::Mat & binary, const LightBarParams & p,
  LightBarStats * stats, const cv::Size & morph_grow, const cv::Mat & gray_diff,
  std::vector<BarTrace> * traces, int pass_index)
{
  std::vector<LightBar> bars;
  if (binary.empty()) {
    return bars;
  }

  std::vector<std::vector<cv::Point>> contours;
  // RETR_EXTERNAL：只要最外层轮廓。灯条内部的亮斑、灯珠颗粒感都会形成内轮廓，我们只要外框。
  // CHAIN_APPROX_SIMPLE：把共线的点压掉，直边只剩端点；面积和矩形拟合都不受影响。
  cv::findContours(binary, contours, cv::RETR_EXTERNAL, cv::CHAIN_APPROX_SIMPLE);

  LightBarStats local;
  local.contours = static_cast<int>(contours.size());
  // 溢出保护：轮廓数超上限说明阈值落进了噪声，这一档的候选全部不可信（见 LightBarParams）
  if (static_cast<int>(contours.size()) > p.max_contours) {
    local.overflowed = 1;
    if (stats) {
      *stats = local;
    }
    return bars;
  }

  std::vector<LightBar> passed;
  passed.reserve(contours.size());
  for (const auto & c : contours) {
    LightBar bar;
    bool refined = false;
    BarTrace trace;
    const int code = make_light_bar_verbose(binary, c, p, bar, gray_diff, &refined, &trace);
    if (traces != nullptr) {
      trace.pass = pass_index;
      traces->push_back(trace);
    }
    switch (code) {
      case 0:
        // 扣掉形态学膨胀带来的尺寸增量。
        //
        // 为什么必须扣：膨胀 + 闭运算是为了让断成几截的灯条连成一个整体，这一步不能省。
        // 但膨胀会把灯条**同时在横竖两个方向**撑大：实测一根真实 2 px 宽的远景灯条，
        // 经过 3×9 的竖直膨胀 + 3×3 闭运算后宽度变 4～5 px、长度也长了 4～6 px。
        // 而「间距 / 平均灯条长度」是判大/小装甲板的唯一依据，分母被系统性撑长，
        // 比值就会偏低 —— 表现是远景小装甲板被判 unknown、大装甲板被判 small。
        //
        // 扣多少：dilate 让每个方向各长 (k-1)/2，形态学闭运算的膨胀-腐蚀是同尺寸核，
        // 净增量只剩 dilate 那一步，所以横竖各扣 (k-1)/2，其中 k 取两个核里较大的那个
        // （闭运算用的方形核 kx×kx 和各向异性的 kx×ky 里，单边增量都是 (k-1)/2）。
        // 下限 1 px：不能让减法把灯条减成负数或零。
        //
        // 注意顺序：**先扣膨胀、再重测长度**。半高宽量的是光斑自己的剖面，
        // 与膨胀无关；反过来先重测再扣，就等于把膨胀补偿重复扣了一次。
        // 但重测发生在 make_light_bar_verbose 里，所以这里只对「没重测成功」的灯条扣长度。
        if (morph_grow.width > 0) {
          bar.width = std::max(1.0f, bar.width - static_cast<float>(morph_grow.width));
        }
        if (morph_grow.height > 0 && !refined) {
          bar.length = std::max(1.0f, bar.length - static_cast<float>(morph_grow.height));
        }
        if (refined) {
          ++local.refined;
        }
        passed.push_back(bar);
        break;
      case kRejectArea:     ++local.rejected_area;     break;
      case kRejectLength:   ++local.rejected_length;   break;
      case kRejectAspect:   ++local.rejected_aspect;   break;
      case kRejectFill:     ++local.rejected_fill;     break;
      case kRejectTilt:     ++local.rejected_tilt;     break;
      case kRejectContrast: ++local.rejected_contrast; break;
      default: break;
    }
  }
  // 总数留一个汇总字段，上层打印「有多少个没进来」时不用自己加。
  local.rejected_shape = local.rejected_area + local.rejected_length + local.rejected_aspect +
    local.rejected_fill + local.rejected_tilt + local.rejected_contrast;

  // 面积从大到小：近处目标更大，先看到大的更符合直觉，也让上层「取第一个」时有意义。
  std::sort(passed.begin(), passed.end(), [](const LightBar & a, const LightBar & b) {
    return a.area > b.area;
  });

  if (stats) {
    *stats = local;
  }
  return passed;
}

}  // namespace itl_armor
