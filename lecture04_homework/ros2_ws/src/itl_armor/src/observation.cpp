#include "itl_armor/observation.hpp"

#include <algorithm>
#include <cmath>

#include <opencv2/imgproc.hpp>

namespace itl_armor
{

std::string to_string(ArmorColor c)
{
  switch (c) {
    case ArmorColor::Red: return "red";
    case ArmorColor::Blue: return "blue";
    default: return "unknown";
  }
}

namespace
{

// 在一小块 ROI 里用多边形掩膜求 BGR 均值。
//
// 为什么不用「中心点取一个像素」：远景灯条只有 1～2 像素宽，中心点很容易正好落在
// 二值化的边界上，读到的是背景与灯条的混合值；颜色判据（R−B 符号）在混合值上会翻。
// 用掩膜求均值等于把整根灯条的颜色都算进来，只有一个像素的偏差无所谓。
bool mean_bgr_in_quad(const cv::Mat & img_bgr, const std::array<cv::Point2f, 4> & quad,
  cv::Scalar & mean, int & pixels)
{
  pixels = 0;
  if (img_bgr.empty() || img_bgr.type() != CV_8UC3) {
    return false;
  }
  const std::vector<cv::Point2f> quad_v(quad.begin(), quad.end());
  cv::Rect bbox = cv::boundingRect(quad_v) & cv::Rect(0, 0, img_bgr.cols, img_bgr.rows);
  if (bbox.width < 2 || bbox.height < 2) {
    return false;
  }
  // 外扩 1 px：细灯条的四个角点算出来的多边形，直接填可能一个像素都不覆盖
  // （fillConvexPoly 对退化成一条线的多边形没有面积）。
  bbox = (bbox + cv::Point(-1, -1) + cv::Size(2, 2)) & cv::Rect(0, 0, img_bgr.cols, img_bgr.rows);
  cv::Mat mask(bbox.size(), CV_8UC1, cv::Scalar(0));
  std::vector<cv::Point> pts;
  pts.reserve(4);
  for (const auto & q : quad) {
    pts.emplace_back(cvRound(q.x) - bbox.x, cvRound(q.y) - bbox.y);
  }
  cv::fillConvexPoly(mask, pts, cv::Scalar(255));
  pixels = cv::countNonZero(mask);
  if (pixels < 2) {
    // 还是退化（比如 1 像素宽的灯条）：退回「外接框均值」。
    // 外接框里除了灯条就是紧贴着的板体，对颜色判据（R−B 的符号）影响很小。
    mean = cv::mean(img_bgr(bbox));
    pixels = bbox.area();
    return pixels > 0;
  }
  mean = cv::mean(img_bgr(bbox), mask);
  return true;
}

// 两灯条之间那块「空隙」的通道差均值。
//
// 用途：判断这是「两块分开的亮条」还是「一整块亮斑恰好被腐蚀成两块」。
// 后者在近景强光晕时很常见 —— 板体被光晕抬亮，闭运算之后整块板连着，
// 轮廓有时会在中间断开，配出来的「装甲板」其实是同一块亮斑的两半。
// 真装甲板中间是板体（通道差接近 0），假的那块中间仍然是亮的。
float gap_mean(const cv::Mat & gray_diff, const Armor & armor)
{
  if (gray_diff.empty()) {
    return 0.0f;
  }
  const cv::Point2f left = armor.left.center;
  const cv::Point2f right = armor.right.center;
  const cv::Point2f mid = 0.5f * (left + right);
  const float spacing = armor.spacing;
  const float height = std::max(2.0f, 0.55f * armor.mean_length);
  // 空隙区：沿「左→右」方向取中间 40% 的宽度，沿灯条方向取 55% 的高度。
  // 不取满是因为两端的灯条光晕会往里渗，取满等于把灯条自己的像素也算进「空隙」。
  const float width = std::max(2.0f, 0.40f * spacing);
  const cv::RotatedRect rr(mid, cv::Size2f(width, height), armor.angle_deg);
  cv::Point2f pts[4];
  rr.points(pts);
  cv::Rect bbox = cv::boundingRect(std::vector<cv::Point2f>(pts, pts + 4)) &
    cv::Rect(0, 0, gray_diff.cols, gray_diff.rows);
  if (bbox.width < 2 || bbox.height < 2) {
    return 0.0f;
  }
  cv::Mat mask(bbox.size(), CV_8UC1, cv::Scalar(0));
  std::vector<cv::Point> poly;
  for (const auto & p : pts) {
    poly.emplace_back(cvRound(p.x) - bbox.x, cvRound(p.y) - bbox.y);
  }
  cv::fillConvexPoly(mask, poly, cv::Scalar(255));
  if (cv::countNonZero(mask) < 2) {
    return 0.0f;
  }
  return static_cast<float>(cv::mean(gray_diff(bbox), mask)[0]);
}

}  // namespace

ArmorObservation make_observation(const Armor & armor, const cv::Mat & gray_diff,
  const cv::Mat & image_bgr, const DetectorParams & p, int threshold_used)
{
  ArmorObservation ob;
  ob.corners = armor.corners();
  ob.left_corners = armor.left.corners;
  ob.right_corners = armor.right.corners;
  ob.center = armor.center;
  ob.angle_deg = armor.angle_deg;
  ob.size = armor.size;
  ob.spacing_px = armor.spacing;
  ob.spacing_ratio = armor.spacing_ratio;
  ob.mean_bar_length_px = armor.mean_length;
  ob.threshold_used = threshold_used;

  // ---- 颜色实测 ----
  // 在两根灯条内部各求一次 BGR 均值，按像素数加权合并，得到整块板的颜色。
  cv::Scalar left_mean(0, 0, 0);
  cv::Scalar right_mean(0, 0, 0);
  int left_px = 0;
  int right_px = 0;
  const bool left_ok = mean_bgr_in_quad(image_bgr, armor.left.corners, left_mean, left_px);
  const bool right_ok = mean_bgr_in_quad(image_bgr, armor.right.corners, right_mean, right_px);
  if (left_ok || right_ok) {
    const double wl = left_ok ? static_cast<double>(left_px) : 0.0;
    const double wr = right_ok ? static_cast<double>(right_px) : 0.0;
    const double wsum = wl + wr;
    // cv::Scalar 的下标是 BGR：0=B、1=G、2=R
    const double r = (left_mean[2] * wl + right_mean[2] * wr) / wsum;
    const double b = (left_mean[0] * wl + right_mean[0] * wr) / wsum;
    ob.color_rb = static_cast<float>(r - b);
    if (ob.color_rb > p.color_margin) {
      ob.color = ArmorColor::Red;
    } else if (ob.color_rb < -p.color_margin) {
      ob.color = ArmorColor::Blue;
    } else {
      ob.color = ArmorColor::Unknown;
      // 颜色测不出有两种原因：灯条太暗（饱和度为 0），或者三个通道都过曝到 255
      //（讲义 2.2：全通道饱和时通道差与 HSV 饱和度同时失去区分度）。
      // 这两种情况下几何位置仍然有效，所以不丢这块板，只标记「颜色不可信」。
      ob.degraded = true;
    }
  } else {
    ob.color = ArmorColor::Unknown;
    ob.degraded = true;
  }

  // ---- 置信度：五条证据加权求和 ----
  // 每条证据都归一到 0～1，权重来自 DetectorParams（和恒为 1）。
  const float bar_in = 0.5f * (armor.left.inside_mean + armor.right.inside_mean);
  const float bar_contrast = 0.5f * (armor.left.contrast + armor.right.contrast);
  ob.bar_contrast = bar_contrast;

  // 1) 几何自洽：直接用配对阶段的评分（角度/长度/间距/错位四项的加权和）
  ob.evidence.geometry = std::clamp(armor.score, 0.0f, 1.0f);
  // 2) 光度对比：灯条比周围亮多少。120 灰阶以上算满分（实测正常灯条 130～205）
  ob.evidence.photometric = std::clamp(
    (bar_contrast - p.min_contrast) / 100.0f, 0.0f, 1.0f);
  // 3) 凸度：0.45（下限）到 0.85（实心长条的典型值）之间线性映射
  const float fill = 0.5f * (armor.left.fill_ratio + armor.right.fill_ratio);
  ob.evidence.fill = std::clamp(
    (fill - p.min_fill_ratio) / std::max(1e-3f, 0.85f - p.min_fill_ratio), 0.0f, 1.0f);
  // 4) 尺寸余量：离大/小分界越远越可信。分界两侧各有一个 tolerance 宽的犹豫区（见 armor.cpp），
  //    落在犹豫区里 = 0 分，离开两个犹豫区宽度 = 1 分。
  const float tol = 0.05f * p.large_armor_spacing_ratio;
  const float dist_to_boundary = std::abs(armor.spacing_ratio - p.large_armor_spacing_ratio);
  ob.evidence.size_margin = (armor.size == ArmorSize::Unknown) ? 0.0f :
    std::clamp((dist_to_boundary - 2.0f * tol) / std::max(1e-3f, 2.0f * tol), 0.0f, 1.0f);
  // 5) 空隙：两灯条之间在通道差图上应该是暗的
  const float gap = gap_mean(gray_diff, armor);
  ob.evidence.gap = std::clamp((bar_in - gap) / std::max(1.0f, 0.5f * bar_in), 0.0f, 1.0f);

  const float w_sum = p.conf_w_geometry + p.conf_w_photometric + p.conf_w_fill +
    p.conf_w_size_margin + p.conf_w_gap;
  const float inv = (w_sum > 1e-6f) ? 1.0f / w_sum : 1.0f;
  ob.confidence = inv * (p.conf_w_geometry * ob.evidence.geometry +
    p.conf_w_photometric * ob.evidence.photometric +
    p.conf_w_fill * ob.evidence.fill +
    p.conf_w_size_margin * ob.evidence.size_margin +
    p.conf_w_gap * ob.evidence.gap);
  ob.confidence = std::clamp(ob.confidence, 0.0f, 1.0f);
  return ob;
}

std::vector<ArmorObservation> make_observations(const std::vector<Armor> & armors,
  const cv::Mat & gray_diff, const cv::Mat & image_bgr, const DetectorParams & p,
  int threshold_used)
{
  std::vector<ArmorObservation> out;
  out.reserve(armors.size());
  for (const auto & a : armors) {
    out.push_back(make_observation(a, gray_diff, image_bgr, p, threshold_used));
  }
  // 按置信度从高到低：下游「取最好的那一块」时不用自己再排一遍。
  std::sort(out.begin(), out.end(), [](const ArmorObservation & a, const ArmorObservation & b) {
    return a.confidence > b.confidence;
  });
  return out;
}

}  // namespace itl_armor
