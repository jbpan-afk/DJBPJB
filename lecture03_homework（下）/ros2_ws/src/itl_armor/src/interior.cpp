#include "itl_armor/interior.hpp"

#include <algorithm>
#include <cmath>
#include <vector>

#include <opencv2/imgproc.hpp>

namespace itl_armor
{

namespace
{

// 把旋转矩形变成「图像坐标系下的四个整点」，并裁到图像范围内。
// 返回 false 表示这个矩形退化（面积太小 / 完全在图像外）。
bool rotated_rect_poly(const cv::RotatedRect & rr, const cv::Size & image_size,
  std::vector<cv::Point> & poly, cv::Rect & bbox)
{
  cv::Point2f pts[4];
  rr.points(pts);
  poly.clear();
  poly.reserve(4);
  float min_x = pts[0].x;
  float max_x = pts[0].x;
  float min_y = pts[0].y;
  float max_y = pts[0].y;
  for (const auto & p : pts) {
    min_x = std::min(min_x, p.x);
    max_x = std::max(max_x, p.x);
    min_y = std::min(min_y, p.y);
    max_y = std::max(max_y, p.y);
  }
  const cv::Rect raw(cvRound(min_x), cvRound(min_y), cvRound(max_x - min_x) + 1,
    cvRound(max_y - min_y) + 1);
  bbox = raw & cv::Rect(0, 0, image_size.width, image_size.height);
  if (bbox.width < 3 || bbox.height < 3) {
    return false;
  }
  // 角点搬到 ROI 局部坐标：ROI 视图的坐标是局部坐标，不减原点就会画到别处去
  for (const auto & p : pts) {
    poly.emplace_back(cvRound(p.x) - bbox.x, cvRound(p.y) - bbox.y);
  }
  return true;
}

}  // namespace

InteriorEvidence measure_interior(const cv::Mat & feature, const Armor & a,
  const InteriorParams & p)
{
  InteriorEvidence ev;
  if (feature.empty() || feature.type() != CV_8UC1 || a.mean_length <= 1.0f) {
    return ev;
  }

  // ---- 1) 内部区域：装甲板局部坐标系下的一个旋转矩形 ----
  // 用「中心 + 两个尺寸 + 朝向」构造，而不是用四角点往里缩：
  // 四角点往里缩在板子倾斜时容易缩歪（缩进量按哪个方向算？），
  // 而旋转矩形天生就在板的坐标系里，倾斜 30° 也不会算错。
  const float width = std::max(4.0f, p.interior_width_ratio * a.spacing);
  const float height = std::max(4.0f, p.interior_height_ratio * a.mean_length);
  const cv::RotatedRect inner(a.center, cv::Size2f(width, height), a.angle_deg);

  std::vector<cv::Point> poly;
  cv::Rect bbox;
  if (!rotated_rect_poly(inner, feature.size(), poly, bbox)) {
    return ev;
  }

  cv::Mat mask(bbox.size(), CV_8UC1, cv::Scalar(0));
  cv::fillConvexPoly(mask, poly, cv::Scalar(255));
  const int area = cv::countNonZero(mask);
  if (area < 8) {
    return ev;
  }

  // ---- 2) 内部亮度分布：95 分位 ----
  // 用分位数而不是均值：数字只占内部区域的一部分，均值会被周围暗板体稀释；
  // 而 95 分位问的是「这里有没有一块明显亮的东西」，正是要判的事。
  std::vector<float> vals;
  vals.reserve(static_cast<std::size_t>(area));
  for (int y = 0; y < bbox.height; ++y) {
    const uchar * prow = feature.ptr<uchar>(bbox.y + y);
    const uchar * mrow = mask.ptr<uchar>(y);
    for (int x = 0; x < bbox.width; ++x) {
      if (mrow[x] != 0) {
        vals.push_back(static_cast<float>(prow[bbox.x + x]));
      }
    }
  }
  if (vals.empty()) {
    return ev;
  }
  const std::size_t k = static_cast<std::size_t>(0.95 * static_cast<double>(vals.size() - 1));
  std::nth_element(vals.begin(), vals.begin() + static_cast<std::ptrdiff_t>(k), vals.end());
  ev.p95 = vals[k];

  // ---- 3) 背景电平：装甲板外框再向外扩一圈的均值 ----
  // 外扩 1.2 倍而不是紧贴外框：紧贴的那一圈会被灯条自己的光晕污染，
  // 光晕比背景亮得多，会把「对比度」这个判据悄悄削掉。
  const cv::RotatedRect outer(a.center,
    cv::Size2f(std::max(width * 2.0f, a.spacing * 1.25f),
    std::max(height * 1.6f, a.mean_length * 1.9f)), a.angle_deg);
  std::vector<cv::Point> poly_outer;
  cv::Rect bbox_outer;
  if (rotated_rect_poly(outer, feature.size(), poly_outer, bbox_outer)) {
    cv::Mat mask_outer(bbox_outer.size(), CV_8UC1, cv::Scalar(0));
    cv::fillConvexPoly(mask_outer, poly_outer, cv::Scalar(255));
    // 把内部区域按 offset 搬到「外框 ROI」的坐标系里再挖掉，剩下的就是环。
    // 两个 ROI 的原点不同，必须显式平移 —— 这类「忘了加回偏移」的错误正是讲义 2.4
    // 说的定位等变性被破坏，它不会崩，只会让背景均值悄悄偏亮。
    std::vector<cv::Point> poly_shifted;
    poly_shifted.reserve(poly.size());
    for (const auto & q : poly) {
      poly_shifted.emplace_back(q.x + bbox.x - bbox_outer.x, q.y + bbox.y - bbox_outer.y);
    }
    cv::Mat mask_inner(bbox_outer.size(), CV_8UC1, cv::Scalar(0));
    cv::fillConvexPoly(mask_inner, poly_shifted, cv::Scalar(255));
    cv::Mat ring;
    cv::subtract(mask_outer, mask_inner, ring);
    if (cv::countNonZero(ring) > 8) {
      ev.ring_mean = static_cast<float>(cv::mean(feature(bbox_outer), ring)[0]);
    }
  }
  if (ev.ring_mean <= 0.0f) {
    ev.ring_mean = 0.0f;
  }

  // ---- 4) 内部「亮块」统计 ----
  // 双阈值：既要绝对够亮（min_brightness），又要比背景亮出一截（min_contrast）。
  // 只用绝对阈值，「整块板都被照得很亮」时会把板体本身算成数字；
  // 只用相对阈值，「背景本来就很亮」时会把暗的数字也算进来。
  const float level = std::max(p.min_brightness, ev.ring_mean + p.min_contrast);
  cv::Mat bright;
  cv::threshold(feature(bbox), bright, static_cast<double>(level), 255.0, cv::THRESH_BINARY);
  cv::bitwise_and(bright, mask, bright);

  const int bright_px = cv::countNonZero(bright);
  ev.bright_frac = static_cast<float>(bright_px) / static_cast<float>(area);

  // 最大的那块亮斑的长宽比：数字是一「块」，灯条是一「条」。
  // 这一条把「内部恰好有一个亮的长条」（比如相邻装甲板的灯条探进来）排除掉。
  if (bright_px > 0) {
    std::vector<std::vector<cv::Point>> contours;
    cv::findContours(bright, contours, cv::RETR_EXTERNAL, cv::CHAIN_APPROX_SIMPLE);
    float best_area = 0.0f;
    for (const auto & c : contours) {
      const float ca = static_cast<float>(cv::contourArea(c));
      if (ca <= best_area) {
        continue;
      }
      best_area = ca;
      const cv::RotatedRect rr = cv::minAreaRect(c);
      const float lo = std::max(1.0f, std::min(rr.size.width, rr.size.height));
      const float hi = std::max(rr.size.width, rr.size.height);
      ev.blob_aspect = hi / lo;
    }
  }

  // ---- 5) 判定与打分 ----
  const bool bright_ok = ev.p95 >= p.min_brightness && ev.p95 >= ev.ring_mean + p.min_contrast;
  const bool area_ok = ev.bright_frac >= p.min_area_frac;
  const bool shape_ok = ev.blob_aspect <= p.max_aspect;
  ev.ok = bright_ok && area_ok && shape_ok;

  // 三个分量各自归一化后加权：亮度（够不够亮）、面积（是不是一块图案而不是几个噪点）、
  // 形状（是不是「块」而不是「条」）。权重不为 1/3 均分，是因为亮度最可靠。
  const float s_bright = std::clamp((ev.p95 - level) / 80.0f + 0.5f, 0.0f, 1.0f);
  const float s_area = std::clamp(ev.bright_frac / std::max(1e-3f, 3.0f * p.min_area_frac),
      0.0f, 1.0f);
  const float s_shape = std::clamp(1.0f - (ev.blob_aspect - 1.0f) /
      std::max(1e-3f, p.max_aspect - 1.0f), 0.0f, 1.0f);
  ev.score = 0.45f * s_bright + 0.30f * s_area + 0.25f * s_shape;
  if (!ev.ok) {
    ev.score = std::min(ev.score, 0.49f);   // 不通过的一律压在 0.5 以下，便于阈值化
  }
  return ev;
}

}  // namespace itl_armor
