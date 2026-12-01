#include "itl_armor/observation.hpp"

#include <algorithm>
#include <cmath>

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

ArmorObservation make_observation(const Armor & armor, const DetectorParams & p,
  int threshold_used)
{
  ArmorObservation ob;
  ob.corners = armor.corners();
  ob.left_corners = armor.left.corners;
  ob.right_corners = armor.right.corners;
  ob.center = armor.center;
  ob.angle_deg = armor.angle_deg;
  ob.size = armor.size;
  // 颜色在灯条级就已经判好（通道差均值 + 阈值），这里只是把结论搬上来。
  // 不在这一层重新测一次的原因见 observation.hpp 末尾：一次测量，一个来源。
  ob.color = armor.color;
  ob.spacing_px = armor.spacing;
  ob.spacing_ratio = armor.spacing_ratio;
  ob.mean_bar_length_px = armor.mean_length;
  ob.threshold_used = threshold_used;
  ob.digit_score = armor.digit_score;

  // 两根灯条的 R−B 取平均只是为了让日志里那个数能对上「整块板的颜色倾向」。
  ob.color_rb = 0.5f * (armor.left.color_rb + armor.right.color_rb);

  // ---- 置信度：五条证据加权求和 ----
  // 每条证据都归一到 0～1，权重来自 DetectorParams（和恒为 1）。
  const float bar_contrast = 0.5f * (armor.left.contrast + armor.right.contrast);
  ob.bar_contrast = bar_contrast;

  // 1) 几何自洽：直接用配对阶段的评分（角度/长度/间距/错位四项的加权和）
  ob.evidence.geometry = std::clamp(armor.score, 0.0f, 1.0f);
  // 2) 光度对比：灯条比周围亮多少。120 灰阶以上算满分
  ob.evidence.photometric = std::clamp(
    (bar_contrast - p.min_contrast) / 120.0f, 0.0f, 1.0f);
  // 3) 凸度：0.55（下限）到 0.85（实心长条的典型值）之间线性映射
  const float fill = 0.5f * (armor.left.fill_ratio + armor.right.fill_ratio);
  ob.evidence.fill = std::clamp(
    (fill - p.min_fill_ratio) / std::max(1e-3f, 0.85f - p.min_fill_ratio), 0.0f, 1.0f);
  // 4) 尺寸余量：离大/小分界越远越可信。分界两侧各有一个 tolerance 宽的犹豫区（见 armor.cpp），
  //    落在犹豫区里 = 0 分，离开两个犹豫区宽度 = 1 分。
  const float tol = 0.05f * p.large_armor_spacing_ratio;
  const float dist_to_boundary = std::abs(armor.spacing_ratio - p.large_armor_spacing_ratio);
  ob.evidence.size_margin = (armor.size == ArmorSize::Unknown) ? 0.0f :
    std::clamp((dist_to_boundary - 2.0f * tol) / std::max(1e-3f, 2.0f * tol), 0.0f, 1.0f);
  // 5) 内部图案：两灯条之间确实有一块亮的、非细长的图案（数字贴纸）。
  //    这是与几何统计独立的一条证据，权重给得最高（0.30）。
  ob.evidence.digit = std::clamp(armor.digit_score, 0.0f, 1.0f);

  const float w_sum = p.conf_w_geometry + p.conf_w_photometric + p.conf_w_fill +
    p.conf_w_size_margin + p.conf_w_digit;
  const float inv = (w_sum > 1e-6f) ? 1.0f / w_sum : 1.0f;
  ob.confidence = inv * (p.conf_w_geometry * ob.evidence.geometry +
    p.conf_w_photometric * ob.evidence.photometric +
    p.conf_w_fill * ob.evidence.fill +
    p.conf_w_size_margin * ob.evidence.size_margin +
    p.conf_w_digit * ob.evidence.digit);
  ob.confidence = std::clamp(ob.confidence, 0.0f, 1.0f);
  return ob;
}

std::vector<ArmorObservation> make_observations(const std::vector<Armor> & armors,
  const DetectorParams & p, int threshold_used)
{
  std::vector<ArmorObservation> out;
  out.reserve(armors.size());
  for (const auto & a : armors) {
    out.push_back(make_observation(a, p, threshold_used));
  }
  // 按置信度从高到低：下游「取最好的那一块」时不用自己再排一遍。
  std::sort(out.begin(), out.end(), [](const ArmorObservation & a, const ArmorObservation & b) {
    return a.confidence > b.confidence;
  });
  return out;
}

}  // namespace itl_armor
