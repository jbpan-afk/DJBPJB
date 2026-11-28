#include "itl_armor/detector.hpp"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <filesystem>
#include <stdexcept>

#include <opencv2/imgcodecs.hpp>
#include <opencv2/imgproc.hpp>

#include "itl_armor/armor.hpp"
#include "itl_armor/brightness.hpp"
#include "itl_armor/color_gain.hpp"
#include "itl_armor/light_bar.hpp"

namespace itl_armor
{

namespace
{

// 把 DetectorParams（一坨扁平的参数）拆成各阶段自己的小参数结构体。
// 这样做的好处：每个模块只看见它自己需要的那几个字段，
// 以后要单独测试「配对」时，构造一个 PairParams 就够了，不用凑齐整套检测参数。
ColorParams to_color_params(const DetectorParams & p)
{
  ColorParams c;
  c.enemy_color = p.enemy_color;
  return c;
}

ThresholdParams to_threshold_params(const DetectorParams & p)
{
  ThresholdParams t;
  t.binary_threshold = p.binary_threshold;
  t.auto_use_gap = p.auto_use_gap;
  t.auto_use_percentile = p.auto_use_percentile;
  t.min_brightness = p.min_brightness;
  t.max_brightness = p.max_brightness;
  t.rel_threshold = p.rel_threshold;
  t.percentile = p.percentile;
  t.gap_width = p.gap_width;
  t.cluster_top_frac = p.cluster_top_frac;
  t.cluster_top_min_px = p.cluster_top_min_px;
  return t;
}

LightBarParams to_light_bar_params(const DetectorParams & p)
{
  LightBarParams l;
  l.min_area = p.min_area;
  l.max_area_ratio = p.max_area_ratio;
  l.min_length = p.min_length;
  l.min_aspect = p.min_aspect;
  l.max_aspect = p.max_aspect;
  l.min_fill_ratio = p.min_fill_ratio;
  l.max_tilt_deg = p.max_tilt_deg;
  l.min_contrast = p.min_contrast;
  l.max_contours = p.max_contours_per_pass;
  l.refine_extent = p.refine_extent;
  return l;
}

PairParams to_pair_params(const DetectorParams & p)
{
  PairParams q;
  q.max_angle_diff = p.max_angle_diff;
  q.max_length_diff_ratio = p.max_length_diff_ratio;
  q.length_diff_abs_px = p.length_diff_abs_px;
  q.min_spacing_ratio = p.min_spacing_ratio;
  q.max_spacing_ratio = p.max_spacing_ratio;
  q.max_y_diff_ratio = p.max_y_diff_ratio;
  q.min_center_distance = p.min_center_distance;
  q.large_armor_spacing_ratio = p.large_armor_spacing_ratio;
  return q;
}

// 标注框的颜色只表示「判定结果」，含义一律用文字标出来，不让人靠颜色猜：
//   小装甲板 = 绿、大装甲板 = 黄、判不出 = 白。
// 不用红/蓝是因为灯条本身就是红蓝两色，框用同色会和目标糊在一起。
cv::Scalar size_color(ArmorSize s)
{
  switch (s) {
    case ArmorSize::Small: return cv::Scalar(0, 220, 0);
    case ArmorSize::Large: return cv::Scalar(0, 220, 220);
    default: return cv::Scalar(220, 220, 220);
  }
}

// 把某一档阈值算出来的灯条并进总表。
//
// 为什么需要「同一根灯条判重」：多档阈值会为同一根灯条各切出一份，半径差一两像素。
// 如果直接全并进去，配对时会出现「一根灯条和自己配对」（间距 = 0，被 min_center_distance
// 挡住，但也白白浪费配对次数），更糟的是「一根真灯条 + 它自己的短版本」可能凑成一对，
// 产出一块假板。
//
// 判重条件：角度接近 + 横向（垂直于灯条方向）几乎重合 + 纵向偏移不超过灯条长度的 30%。
// 横向容差给 2 px（不同阈值下宽度本来就会差 1～2 px），纵向给 0.3 倍长度（两端各多吃 2 px）。
bool same_bar(const LightBar & a, const LightBar & b)
{
  if (angle_diff_deg(a.angle_deg, b.angle_deg) > 10.0f) {
    return false;
  }
  const cv::Point2f d = b.center - a.center;
  const cv::Point2f ac = a.across_dir();
  const cv::Point2f al = a.along_dir();
  const float lateral = std::abs(d.x * ac.x + d.y * ac.y);
  const float along = std::abs(d.x * al.x + d.y * al.y);
  const float mean_len = 0.5f * (a.length + b.length);
  return lateral <= 2.0f && along <= std::max(2.0f, 0.30f * mean_len);
}

void merge_bars(std::vector<LightBar> & acc, const std::vector<LightBar> & add)
{
  for (const auto & b : add) {
    bool merged = false;
    for (auto & e : acc) {
      if (same_bar(e, b)) {
        // 同一根灯条留下**面积更大**的那份：面积大意味着那一档阈值更低、把灯条较暗的
        // 外缘也包了进来，更接近灯条的真实外沿。长度则由半高宽重测统一，
        // 所以「留下哪一份」不会污染「间距 / 长度」这个比值。
        if (b.area > e.area) {
          e = b;
        }
        merged = true;
        break;
      }
    }
    if (!merged) {
      acc.push_back(b);
    }
  }
}

// 按比例派生一档阈值。下限 3：阈值 0/1/2 等于「全选」，那不是分割，是放弃。
int scale_threshold(int base, double factor)
{
  return std::clamp(static_cast<int>(std::lround(base * factor)), 3, 255);
}

// 两块装甲板是不是「同一个目标」：中心几乎重合、尺寸接近。
// 判据按灯条长度的相对量给，不用固定像素 —— 1 m 处的板有 60 px 宽，
// 5 m 处只有 20 px，同一个容差不可能同时合适。
bool same_armor(const Armor & a, const Armor & b)
{
  const float size_a = std::max(1.0f, a.mean_length);
  const float tol = std::max(4.0f, 0.35f * size_a);
  const cv::Point2f d = b.center - a.center;
  if (std::hypot(d.x, d.y) > tol) {
    return false;
  }
  return std::abs(a.mean_length - b.mean_length) <= std::max(3.0f, 0.35f * size_a);
}

// 把某一档配对出来的装甲板并进总表（同一目标留评分更高的那份）。
void merge_armors(std::vector<Armor> & acc, const std::vector<Armor> & add)
{
  for (const auto & a : add) {
    bool merged = false;
    for (auto & e : acc) {
      if (same_armor(e, a)) {
        if (a.score > e.score) {
          e = a;
        }
        merged = true;
        break;
      }
    }
    if (!merged) {
      acc.push_back(a);
    }
  }
}

}  // namespace

ArmorDetector::ArmorDetector(const DetectorParams & params)
: params_(params)
{
}

FrameObservation ArmorDetector::observe(const cv::Mat & image_bgr, DetectionResult * internal,
  DebugImages * debug) const
{
  if (image_bgr.empty()) {
    throw std::invalid_argument("ArmorDetector::detect：输入图像为空（读文件失败的空 Mat 不是全黑图）");
  }
  if (image_bgr.type() != CV_8UC3) {
    throw std::invalid_argument("ArmorDetector::detect：只支持 CV_8UC3（bgr8）");
  }

  DetectionResult result;
  FrameObservation frame;

  // ---- 1) 颜色 → 灰度：敌方灯条变亮，其它压暗 ----
  cv::Mat gray_diff = channel_diff_gray(image_bgr, to_color_params(params_));

  // ---- 2) 估阈值（先估一次，后面按它派生阶梯）----
  ThresholdParams tp = to_threshold_params(params_);
  ThresholdReport tr = estimate_threshold(gray_diff, tp);

  // ---- 2.1) 低照度增益 ----
  // 先估一次才知道「信号有多弱」。判据是 Gap 给出的分割点：它落在「灯条簇与噪声之间」，
  // 所以能代表信号强度（为什么不用高分位数，见 types.hpp 的 auto_gain 注释）。
  // 整体放大是单调变换，直方图的形状不变、Gap 分割点等比例上移，于是
  // min_brightness（绝对下限）不再咬在信号上 —— 原来信号只有 80 时会被夹到 60 以下，
  // 现在抬到 150 之后再夹就夹不到了。
  //
  // 只在信号弱时触发：正常照明下放大等于把噪声一起放大，白白降低信噪比。
  if (params_.auto_gain && tr.gap > 3 && tr.gap < params_.gain_trigger_gap) {
    const double gain = std::clamp(
      static_cast<double>(params_.gain_target_gap) / static_cast<double>(tr.gap), 1.0,
      params_.gain_max);
    if (gain > 1.05) {
      gray_diff.convertTo(gray_diff, -1, gain, 0);
      tr = estimate_threshold(gray_diff, tp);
      frame.gain = gain;
    }
  }

  result.threshold_used = tr.used;
  result.threshold_otsu = tr.otsu;
  result.threshold_percentile = tr.percentile;
  result.threshold_gap = tr.gap;
  result.threshold_method = static_cast<int>(tr.method);
  result.foreground_permille = tr.foreground_permille;
  result.gain_applied = frame.gain;
  frame.threshold_used = tr.used;

  // ---- 2.5) 形态学核（各档共用，只建一次）----
  // 第一个核只做膨胀：形状与灯条一致（窄而高），用来接上光晕弱的灯条 + 闭合竖直暗缝。
  // 如果用一个横向很宽的核（比如 9×9），两根灯条之间那 200 像素的间隔会被一起填上，
  // 整块装甲板连成一个 240×180 的白团，长宽比 1.33，连「像灯条」都过不去 ——
  // 这就是形态学粘连，实测踩到过，见 README 第五节。
  const int kx = std::max(1, params_.morph_kernel_h | 1);   // 横向：必须窄
  const int ky = std::max(1, params_.morph_kernel_v | 1);   // 纵向：可以长
  const cv::Mat tall = cv::getStructuringElement(cv::MORPH_RECT, cv::Size(kx, ky));
  // 第二个核必须是「小的正方形」：形状规则里有一条「长宽比 ≥ 1.5」，
  // 只在纵向膨胀会让灯条变高而不变宽，长宽比跟着变大。
  const cv::Mat square = cv::getStructuringElement(cv::MORPH_RECT, cv::Size(kx, kx));
  const int grow_x = params_.dilate ? (kx - 1) / 2 : 0;
  const int grow_y = params_.dilate ? (std::max(kx, ky) - 1) / 2 : 0;

  const LightBarParams lbp = to_light_bar_params(params_);
  const PairParams pp = to_pair_params(params_);

  std::vector<LightBar> all_bars;
  std::vector<Armor> all_armors;   // 各档配对结果的并集（同一目标只留一份）
  PairStats pair_stats;            // 配对拒因计数（各档累加，只用于诊断）
  cv::Mat first_binary;   // 只留第一档的掩膜给调试图用

  // 跑一档阈值：二值化 → 形态学 → 轮廓 → 灯条 → **这一档自己配对**，结果并入总表。
  //
  // 【为什么配对要放在档内，而不是把所有档的灯条并起来配一次】
  // 这一条是实测改过来的。多档阈值里只要有一档切坏了（阈值太低、整片连通），
  // 它就能吐出十几根杂散灯条；而配对为了提高效率**只对相邻灯条配对**
  // （见 armor.hpp：一排三块板 A-B-C 时 A-C 不该配成一块超宽大板）。
  // 一旦杂散灯条插进真灯条中间，「相邻」这条假设就断了 ——
  // 真的一对灯条不再相邻，于是一块板都配不出来。
  // 实测样本 rb_blur_red_large_d15_yaw30：单独用阈值 70 能配出 1 块板，
  // 而阈值 60 那一档加进来之后，并集配对的结果是 0 块。
  // 所以每档先各自配对（坏档自己配不出东西，不影响别的档），再对**装甲板**做并集。
  //
  // 代价是配对跑 passes 次。配对本身是 O(n) 且 n 只有几十，实测对单帧耗时的影响
  // 在 0.1 ms 量级 —— 用这点代价换「坏档不污染好档」是划算的。
  auto run_pass = [&](int threshold, int pass_idx) {
      cv::Mat binary;
      apply_threshold(gray_diff, threshold, binary);
      if (params_.dilate) {
        cv::dilate(binary, binary, tall);
      }
      cv::morphologyEx(binary, binary, cv::MORPH_CLOSE, square);
      LightBarStats stats;
      const std::vector<LightBar> bars = find_light_bars(binary, lbp, &stats,
          cv::Size(grow_x, grow_y), gray_diff, &result.bar_traces, pass_idx);
      merge_bars(all_bars, bars);
      // 这一档内部配对。PairStats 只累加拒因计数，用于诊断；
      // 真正「这一档配出了什么」看 armors。
      PairStats pass_pairs;
      std::vector<Armor> pass_armors;
      if (!bars.empty()) {
        pass_armors = pair_light_bars(bars, pp, &pass_pairs);
        merge_armors(all_armors, pass_armors);
      }
      pair_stats.rejected_angle += pass_pairs.rejected_angle;
      pair_stats.rejected_length += pass_pairs.rejected_length;
      pair_stats.rejected_spacing += pass_pairs.rejected_spacing;
      pair_stats.suppressed += pass_pairs.suppressed;
      if (first_binary.empty()) {
        first_binary = binary;
      }
      ++frame.passes_run;
      result.thresholds_tried.push_back(threshold);
      result.raw_contour_count += stats.contours;
      result.bars_rejected_area += stats.rejected_area;
      result.bars_rejected_length += stats.rejected_length;
      result.bars_rejected_aspect += stats.rejected_aspect;
      result.bars_rejected_fill += stats.rejected_fill;
      result.bars_rejected_tilt += stats.rejected_tilt;
      result.bars_rejected_contrast += stats.rejected_contrast;
      result.bars_refined += stats.refined;
      result.passes_overflowed += stats.overflowed;
      return pass_armors;
    };

  // ---- 3) 阈值阶梯 ----
  // 常规档：基准阈值 + 按比例下降的若干档，全部并集。
  // 「并集」而不是「选一档」的理由见 types.hpp 的 multi_pass 注释。
  std::vector<int> ladder;
  ladder.push_back(tr.used);
  if (params_.multi_pass) {
    for (int i = 1; i < std::max(1, params_.ladder_pass_count); ++i) {
      ladder.push_back(scale_threshold(tr.used, std::pow(params_.ladder_step, i)));
    }
  }
  for (std::size_t i = 0; i < ladder.size(); ++i) {
    (void)run_pass(ladder[i], static_cast<int>(i));
  }

  // ---- 3.1) 关于「阈值被地板夹住时往上补一档」 ----
  // 曾经在这里加过一档「算出来的阈值低于 min_brightness 时，按 1.35 倍往上补」，
  // 因为它救回了 rb_blur_red_large_d15_yaw30。后来的消融实验证明它的独立贡献是 0 ——
  // 真正起作用的是上面「每档各自配对」这条改动，于是删除。
  // 详见 types.hpp 第 7.1 节：症状对得上，不等于原因找对了。

  // ---- 4) 汇总：各档自己的配对结果 ∪ 全部灯条并集再配一次 ----
  // 并集配对（第二条路）保留是有理由的：有的样本在 A 档只切出左灯条、在 B 档只切出右灯条，
  // 单看哪一档都不完整，只有并起来才凑得成一对。两条路都走，结果按「目标」判重。
  PairStats union_pairs;
  if (!all_bars.empty()) {
    merge_armors(all_armors, pair_light_bars(all_bars, pp, &union_pairs));
  }
  pair_stats.rejected_angle += union_pairs.rejected_angle;
  pair_stats.rejected_length += union_pairs.rejected_length;
  pair_stats.rejected_spacing += union_pairs.rejected_spacing;
  pair_stats.suppressed += union_pairs.suppressed;

  // ---- 4.1) 兜底档 ----
  // 常规档都没配出板，再补几档更宽松的阈值。这一条专门救「灯条被阈值削得太薄、
  // 长度差/间距比刚好卡在门限外」的情形：实测失焦样本里近一半是这么失败的，
  // 把阈值再降 15% 就有一根灯条重新长出来。
  // 只在「一块板都没有」时触发，所以正常帧的耗时不受影响。
  if (params_.multi_pass && all_armors.empty() &&
    params_.ladder_rescue_passes > 0 && params_.ladder_rescue_step > 0.0 &&
    params_.ladder_rescue_step < 1.0)
  {
    for (int r = 1; r <= params_.ladder_rescue_passes; ++r) {
      (void)run_pass(scale_threshold(tr.used, std::pow(params_.ladder_rescue_step, r)),
        static_cast<int>(ladder.size()) + r - 1);
    }
    if (!all_bars.empty()) {
      merge_armors(all_armors, pair_light_bars(all_bars, pp, &union_pairs));
    }
  }

  // 兜底档之后仍要按评分重排：merge_armors 是「逐档并入」，
  // 后并入的板可能比前面的评分高，不重排的话下游取 armors[0] 拿到的就不是最可信那块。
  std::sort(all_armors.begin(), all_armors.end(), [](const Armor & a, const Armor & b) {
    return a.score > b.score;
  });
  result.armors = all_armors;

  // 灯条按面积从大到小，日志里「第一根」才是最显眼的那根。
  std::sort(all_bars.begin(), all_bars.end(), [](const LightBar & a, const LightBar & b) {
    return a.area > b.area;
  });
  result.light_bars = all_bars;
  result.bars_rejected_shape = result.bars_rejected_area + result.bars_rejected_length +
    result.bars_rejected_aspect + result.bars_rejected_fill + result.bars_rejected_tilt +
    result.bars_rejected_contrast;
  result.pairs_rejected_angle = pair_stats.rejected_angle;
  result.pairs_rejected_length = pair_stats.rejected_length;
  result.pairs_rejected_spacing = pair_stats.rejected_spacing;
  result.pairs_suppressed = pair_stats.suppressed;

  // ---- 5) 对外观测：四角点 / 颜色 / 置信度 ----
  // 用**基准档**的阈值写进观测里：阶梯各档的阈值不同，但「这块板是在什么阈值下被看见的」
  // 只需要一个代表值；具体跑了几档由 passes_run 表示。
  frame.armors = make_observations(result.armors, gray_diff, image_bgr, params_, tr.used);
  frame.light_bar_count = static_cast<int>(all_bars.size());
  result.passes_run = frame.passes_run;

  // ---- 6) 临时图 ----
  if (debug != nullptr && debug->enabled && debug->saved < debug->max_saved) {
    debug->gray_diff = gray_diff.clone();
    debug->binary = first_binary.clone();
    debug->light_bars = image_bgr.clone();
    annotate(debug->light_bars, result);
    ++debug->saved;
  }

  if (internal != nullptr) {
    *internal = result;
  }
  return frame;
}

DetectionResult ArmorDetector::detect(const cv::Mat & image_bgr, DebugImages * debug) const
{
  DetectionResult result;
  (void)observe(image_bgr, &result, debug);
  return result;
}

void ArmorDetector::annotate(cv::Mat & image, const DetectionResult & result,
  const FrameObservation * observations) const
{
  if (image.empty()) {
    return;
  }

  // 通过几何筛选的灯条：细青框。被筛掉的轮廓根本不在这里，
  // 所以「它为什么没进来」要看二值掩膜那张图，而不是看标注图。
  for (const auto & bar : result.light_bars) {
    std::vector<cv::Point> pts;
    pts.reserve(4);
    for (const auto & c : bar.corners) {
      pts.emplace_back(cv::saturate_cast<int>(c.x), cv::saturate_cast<int>(c.y));
    }
    const std::vector<std::vector<cv::Point>> polys{pts};
    // 1 像素线宽：灯条本身只有十几像素宽，画粗了会盖住真实像素。
    cv::polylines(image, polys, true, cv::Scalar(255, 255, 0), 1, cv::LINE_AA);
  }

  for (const auto & armor : result.armors) {
    const auto quad = armor.corners();
    std::vector<cv::Point> pts;
    pts.reserve(4);
    for (const auto & c : quad) {
      pts.emplace_back(cv::saturate_cast<int>(c.x), cv::saturate_cast<int>(c.y));
    }
    const std::vector<std::vector<cv::Point>> polys{pts};
    const cv::Scalar color = size_color(armor.size);
    cv::polylines(image, polys, true, color, 2, cv::LINE_AA);

    // 文字标在框的上方。标签里带间距比、置信度与实测颜色，现场调参时一眼就能看出
    // 「阈值是不是卡在边界上」（比例卡在 2.4～2.6 的多半是透视压缩，不是真的小装甲板），
    // 以及「这块板有多可信」。
    const ArmorObservation * ob = nullptr;
    if (observations != nullptr) {
      for (const auto & o : observations->armors) {
        if (std::abs(o.center.x - armor.center.x) < 0.5f &&
          std::abs(o.center.y - armor.center.y) < 0.5f)
        {
          ob = &o;
          break;
        }
      }
    }
    char text[160];
    if (ob != nullptr) {
      std::snprintf(text, sizeof(text), "%s %s c=%.2f r=%.2f", to_string(armor.size).c_str(),
        to_string(ob->color).c_str(), ob->confidence, armor.spacing_ratio);
    } else {
      std::snprintf(text, sizeof(text), "%s r=%.2f s=%.2f", to_string(armor.size).c_str(),
        armor.spacing_ratio, armor.score);
    }
    const int base_y = std::max(12, pts[0].y - 6);
    // 先描黑边再写彩字：背景有亮有暗，单色字总有一半看不清。
    cv::putText(image, text, cv::Point(pts[0].x, base_y), cv::FONT_HERSHEY_SIMPLEX, 0.45,
      cv::Scalar(0, 0, 0), 3, cv::LINE_AA);
    cv::putText(image, text, cv::Point(pts[0].x, base_y), cv::FONT_HERSHEY_SIMPLEX, 0.45,
      color, 1, cv::LINE_AA);

    cv::circle(image, armor.center, 3, color, cv::FILLED, cv::LINE_AA);
  }
}

std::vector<cv::Mat> ArmorDetector::extract_numbers(const cv::Mat & image_bgr,
  const DetectionResult & result, int out_width, int out_height) const
{
  std::vector<cv::Mat> numbers;
  numbers.reserve(result.armors.size());
  for (const auto & a : result.armors) {
    numbers.push_back(a.extractNumberROI(image_bgr, out_width, out_height, params_));
  }
  return numbers;
}

void ArmorDetector::save_debug(const DebugImages & debug, const std::string & prefix) const
{
  if (debug.gray_diff.empty() && debug.binary.empty() && debug.light_bars.empty()) {
    return;
  }
  namespace fs = std::filesystem;
  const fs::path dir = fs::path(prefix).parent_path();
  if (!dir.empty()) {
    std::error_code ec;
    fs::create_directories(dir, ec);   // 目录已存在时不算错误
  }
  // PNG：无损、整数，能拿去逐像素核对（讲义 3.3 的「无损保存中间数据」）。
  if (!debug.gray_diff.empty()) {
    cv::imwrite(prefix + "_gray_diff.png", debug.gray_diff);
  }
  if (!debug.binary.empty()) {
    cv::imwrite(prefix + "_binary.png", debug.binary);
  }
  if (!debug.light_bars.empty()) {
    cv::imwrite(prefix + "_bars.png", debug.light_bars);
  }
}

}  // namespace itl_armor
