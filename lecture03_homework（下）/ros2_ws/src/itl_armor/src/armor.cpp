#include "itl_armor/armor.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <stdexcept>

#include <opencv2/imgproc.hpp>

#include "itl_armor/light_bar.hpp"

namespace itl_armor
{

std::string to_string(ArmorSize s)
{
  switch (s) {
    case ArmorSize::Small: return "small";
    case ArmorSize::Large: return "large";
    default: return "unknown";
  }
}

std::array<cv::Point2f, 4> Armor::corners() const
{
  // 装甲板的四个**外**角：左上、右上、右下、左下（顺时针，与 dst 四点的顺序一致）。
  // 灯条的 corners 顺序是 TL、TR、BR、BL，所以取的是：
  //   left[0]  = 左灯条的左上（= 整板的左上）
  //   right[1] = 右灯条的右上（= 整板的右上）
  //   right[2] = 右灯条的右下（= 整板的右下）
  //   left[3]  = 左灯条的左下（= 整板的左下）
  //
  // 这里错过一次，值得记下来：原来写的是 right[0] 与 left[2]，也就是「右灯条的左上」
  // 和「左灯条的右下」。灯条竖直时四个角点的 x 只差几像素，画出来的框看起来仍然是个矩形，
  // 但透视变换的源点顺序是错的 —— 板子一旋转，切出来的数字 ROI 会轻微错切，
  // 而 PnP 会把这个错切当成位姿误差。现在取外角，顺序与「左上→右上→右下→左下」严格一致。
  return {left.corners[0], right.corners[1], right.corners[2], left.corners[3]};
}

cv::Mat Armor::extractNumberROI(const cv::Mat & image_bgr, int out_width, int out_height,
  const DetectorParams & p) const
{
  cv::Mat empty;
  if (image_bgr.empty() || out_width <= 0 || out_height <= 0) {
    return empty;
  }

  const auto quad = corners();

  // 先按中心缩一点，避开灯条两侧的光晕和两端的卡扣。
  // 用 cv::Point2f 直接算，坐标仍是原图的连续坐标（不是整像素），后面 getPerspectiveTransform 能接住。
  cv::Point2f c = (quad[0] + quad[1] + quad[2] + quad[3]) * 0.25f;
  std::array<cv::Point2f, 4> shrunk;
  // 上边缘两点向内收的距离、左边缘两点向内收的距离（取四角点的平均边长，倾斜时也不会算错）。
  const float inset_y = p.number_roi_shrink_y * 0.5f * 0.5f *
    (std::abs(quad[0].y - quad[3].y) + std::abs(quad[1].y - quad[2].y));
  const float inset_x = p.number_roi_shrink_x * 0.5f * 0.5f *
    (std::abs(quad[0].x - quad[1].x) + std::abs(quad[3].x - quad[2].x));
  for (std::size_t i = 0; i < 4; ++i) {
    // 「向内收」= 朝中心靠：上边两点往下移、下边两点往上移；左边两点右移、右边两点左移。
    // 直接在原图坐标上做位移，比先转到矩形坐标系再转回来简单，也不会因为倾斜而算错。
    const bool is_top = (i == 0 || i == 1);
    const bool is_left = (i == 0 || i == 3);
    cv::Point2f q = quad[i];
    q.y += (is_top ? inset_y : -inset_y);
    q.x += (is_left ? inset_x : -inset_x);
    shrunk[i] = q;
  }
  (void)c;

  // 目标尺寸：宽高比跟着四角点走，但强制成固定输出尺寸（默认 96×64），
  // 这样后面的模板匹配 / 神经网络输入不需要再缩放。
  const cv::Point2f dst[4] = {
    {0.0f, 0.0f},
    {static_cast<float>(out_width - 1), 0.0f},
    {static_cast<float>(out_width - 1), static_cast<float>(out_height - 1)},
    {0.0f, static_cast<float>(out_height - 1)}};

  // 透视变换的源点必须是 float32 的 4×1（或 4×2）矩阵。
  cv::Mat src_mat(4, 1, CV_32FC2, shrunk.data());
  cv::Mat dst_mat(4, 1, CV_32FC2, const_cast<cv::Point2f *>(dst));
  const cv::Mat m = cv::getPerspectiveTransform(src_mat, dst_mat);

  cv::Mat roi;
  // BORDER_REPLICATE：四角点可能因为光晕收缩后仍然贴到图像边缘，越界处用边缘像素补齐，
  // 比补黑色对灰度统计更友好（补黑会凭空造出一条暗边）。
  cv::warpPerspective(image_bgr, roi, m, cv::Size(out_width, out_height), cv::INTER_LINEAR,
    cv::BORDER_REPLICATE);
  return roi;
}

ArmorSize classify_armor_size(float spacing_ratio, float large_ratio)
{
  // 阈值两侧各留 5% 的「犹豫区」：间距比例正好卡在边界上的那一块，
  // 很可能是透视把间距压短了（斜着装看），硬判成大/小比判不出来更糟 ——
  // 下游要是拿「大装甲板」的物理尺寸去解算距离，判错会把距离算错近一倍。
  //
  // 为什么是 5%：
  // 犹豫区不是越宽越安全，它同时会吃掉真正可判的那部分。实测两类比的分布是
  // 「small 2.04～2.78 | large 3.50～4.95」（半高宽测长之后的 216+84 张矩阵），
  // 空档 2.78～3.50，分界点取中点 3.14。
  //   tolerance=0.05 → 犹豫区 2.98～3.30，完整落在空档里，两边都不吃；
  //   tolerance=0.10 → 犹豫区 2.83～3.45，下沿已经咬到 small 的上限 2.78。
  // 所以 5% 是「刚好能覆盖量化抖动、又不会越界」的值。
  //
  // 注意：分界值本身随「长度怎么量」而变（掩膜长度 vs 半高宽），见 types.hpp 里的说明。
  const float tolerance = 0.05f;
  if (spacing_ratio >= large_ratio * (1.0f + tolerance)) {
    return ArmorSize::Large;
  }
  if (spacing_ratio <= large_ratio * (1.0f - tolerance)) {
    return ArmorSize::Small;
  }
  return ArmorSize::Unknown;
}

ArmorFormResult bars_form_armor(const LightBar & a, const LightBar & b, const PairParams & p)
{
  ArmorFormResult out;
  const float mean_len = 0.5f * (a.length + b.length);
  if (mean_len <= 0.0f) {
    return out;
  }

  // 0) 颜色必须一致。这是物理互斥，不是相似性判断：一块装甲板上的两根灯条由同一个
  //    发色体点亮，红蓝混配出来的框在物理上不存在。放在几何判定之前，是因为它最便宜，
  //    而且它挡掉的正是几何上最像的那类假候选（场地灯柱、地面反光都是「一对平行的亮条」）。
  if (p.require_same_color) {
    if (a.color == ArmorColor::Unknown || b.color == ArmorColor::Unknown ||
      a.color != b.color)
    {
      out.reject = PairReject::Color;
      return out;
    }
  }

  // 1) 平行：同一块装甲板的两根灯条安装面本来就是共面的，在图像上应近似平行。
  const float angle_diff = angle_diff_deg(a.angle_deg, b.angle_deg);

  // 2) 长度接近：两根灯条是同型号的，长度差只来自透视、光晕和二值化的量化。
  //
  // 为什么不能只看「长度差 / 较长者」这一个相对量：
  //   远景灯条只有 12～15 px 高，二值化时边缘差一级灰度就掉一个像素，
  //   长度必然是整数、量化误差 ±1～2 px。两根灯条一个量到 19、一个量到 12
  //   （实测 m_large_blue_d25_yaw00 就是这样），相对差 37%，超过 30% 就被拒了 ——
  //   可它们的真实长度完全一致，差的只是「暗边缘被阈值切掉多少」。
  //   这类失败在小目标场景里占比很高，而且随噪声随机出现，非常像「算法不稳定」。
  //
  // 做法：绝对容差和相对容差**任一**满足就放行。
  //   绝对容差 3 px 覆盖整数量化误差（每端 ±1.5 px）；
  //   相对容差 30% 管近景（灯条长 40 px 时允许差 12 px，够宽松了）。
  //   近景两根灯条长度差超过 30% 时，绝对容差不会误放行（40 px 的 3 px 容差很小）。
  const float length_diff_px = std::abs(a.length - b.length);
  const float length_diff_ratio = length_diff_px / std::max(a.length, b.length);
  const bool length_ok = (length_diff_ratio <= p.max_length_diff_ratio) ||
    (length_diff_px <= p.length_diff_abs_px);

  // 3) 间距：用「间距 / 平均长度」而不是像素距离 —— 这个比值与距离无关，换多远都成立。
  const cv::Point2f d = b.center - a.center;
  const float spacing = std::sqrt(d.x * d.x + d.y * d.y);
  const float ratio = spacing / mean_len;

  // 4) 垂直错位：两根灯条的中心连线应该接近垂直于灯条本身。
  //    做法是把中心连线投影到「沿灯条方向」上，投影越长说明两根灯条一高一低。
  //    装甲板整体倾斜时两根灯条的中心 y 本来就不一样，所以不能直接用 |dy| 判断。
  const double rad = a.angle_deg * 3.14159265358979323846 / 180.0;
  const cv::Point2f along(static_cast<float>(std::cos(rad)), static_cast<float>(std::sin(rad)));
  const float along_proj = std::abs(d.x * along.x + d.y * along.y);
  const float y_diff_ratio = along_proj / mean_len;

  if (angle_diff > p.max_angle_diff) {
    out.reject = PairReject::Angle;
    return out;
  }
  if (!length_ok) {
    out.reject = PairReject::Length;
    return out;
  }
  if (spacing < p.min_center_distance || ratio < p.min_spacing_ratio ||
    ratio > p.max_spacing_ratio || y_diff_ratio > p.max_y_diff_ratio)
  {
    out.reject = PairReject::Spacing;
    return out;
  }

  // 评分：把各项「偏离理想值多少」折成一个 0～1 的数，用于多个候选时排序。
  // 这里不做学习，只是让「更像装甲板」的那一对排在前面：
  //   - 两根灯条越平行越好；
  //   - 长度越接近越好；
  //   - 间距比例越接近「典型的装甲板比例」越好（小装甲板约 2.0，取中间偏小作为理想值）；
  //   - 错位越小越好。
  const float ideal_ratio = 0.5f * (1.6f + p.min_spacing_ratio);
  const float s_angle = 1.0f - std::min(1.0f, angle_diff / std::max(1.0f, p.max_angle_diff));
  const float s_len = 1.0f - std::min(1.0f, length_diff_ratio / std::max(1e-3f, p.max_length_diff_ratio));
  const float s_ratio = 1.0f - std::min(1.0f, std::abs(ratio - ideal_ratio) / 2.0f);
  const float s_y = 1.0f - std::min(1.0f, y_diff_ratio / std::max(1e-3f, p.max_y_diff_ratio));
  out.score = 0.30f * s_angle + 0.25f * s_len + 0.25f * s_ratio + 0.20f * s_y;
  out.spacing_ratio = ratio;
  out.ok = true;
  return out;
}

std::vector<Armor> pair_light_bars(const std::vector<LightBar> & bars,
  const PairParams & p, PairStats * stats)
{
  PairStats local;
  std::vector<Armor> armors;
  if (bars.size() < 2) {
    if (stats) {
      *stats = local;
    }
    return armors;
  }

  // 先按「垂直于灯条方向的坐标」排序，使它等价于一维的「从左到右」。
  // 倾斜的装甲板用图像 x 排序会出错（右边那根灯条的 x 可能更小），所以要投影到 across 方向。
  struct Item
  {
    const LightBar * bar;
    float lateral;   // 沿 across 方向的坐标
  };
  std::vector<Item> items;
  items.reserve(bars.size());
  for (const auto & b : bars) {
    const cv::Point2f across = b.across_dir();
    items.push_back({&b, b.center.x * across.x + b.center.y * across.y});
  }
  std::sort(items.begin(), items.end(), [](const Item & a, const Item & b) {
    return a.lateral < b.lateral;
  });

  struct Candidate
  {
    Armor armor;
    float score;
    std::size_t i;
    std::size_t j;
  };
  std::vector<Candidate> candidates;

  // 只与右边最近的几根灯条配对。为什么不是两两全配：
  //   1) 一排三个装甲板 A-B-C，两两全配会把 A 与 C 配成一块「超宽的大装甲板」；
  //   2) 全配是 O(n²)，图上几十根灯条时白白浪费。
  // 相邻配对的代价是：如果中间某根灯条是误检（比如灯条断成两截），真灯条会被它挡住。
  // 这种情况由「与右边最近的 2 根都试一遍」来兜 —— 见下面的 k 循环。
  for (std::size_t i = 0; i + 1 < items.size(); ++i) {
    // 对每个左灯条，试它右边最近的 2 个：正常的相邻，以及「跨过一根误检」的次相邻。
    for (std::size_t k = 1; k <= 2 && i + k < items.size(); ++k) {
      const std::size_t j = i + k;
      const ArmorFormResult form = bars_form_armor(*items[i].bar, *items[j].bar, p);
      if (!form.ok) {
        // 按「第一条不过的规则」归类，这几项计数就是现场调参时判断
        // 「该松哪一条」的依据：angle 多说明配对错位，spacing 多说明间距范围不对。
        switch (form.reject) {
          case PairReject::Color: ++local.rejected_color; break;
          case PairReject::Angle: ++local.rejected_angle; break;
          case PairReject::Length: ++local.rejected_length; break;
          case PairReject::Spacing: ++local.rejected_spacing; break;
          default: break;
        }
        continue;
      }
      Armor a;
      a.left = *items[i].bar;
      a.right = *items[j].bar;
      a.center = 0.5f * (a.left.center + a.right.center);
      // 装甲板朝向 = 「左灯条中心 → 右灯条中心」的方向，归一到 [-90, 90)。
      a.angle_deg = normalize_angle_deg(
        static_cast<float>(std::atan2(a.right.center.y - a.left.center.y,
        a.right.center.x - a.left.center.x) * 180.0 / 3.14159265358979323846));
      a.spacing = std::sqrt(
        std::pow(a.right.center.x - a.left.center.x, 2.0f) +
        std::pow(a.right.center.y - a.left.center.y, 2.0f));
      a.spacing_ratio = form.spacing_ratio;
      a.mean_length = 0.5f * (a.left.length + a.right.length);
      a.size = classify_armor_size(form.spacing_ratio, p.large_armor_spacing_ratio);
      a.color = a.left.color;   // 配对已经保证两根同色
      a.score = form.score;
      candidates.push_back({a, form.score, i, j});
    }
  }

  // 按评分从高到低，做一次贪心去重：一根灯条只能属于一块装甲板。
  // 不去重的后果：同一根灯条同时充当「左边那块板的右灯条」和「右边那块板的左灯条」，
  // 输出里就会出现两块互相重叠的板，下游的跟踪器会被来回拉扯。
  std::sort(candidates.begin(), candidates.end(), [](const Candidate & a, const Candidate & b) {
    return a.score > b.score;
  });
  std::vector<bool> used(items.size(), false);
  for (const auto & c : candidates) {
    if (used[c.i] || used[c.j]) {
      ++local.suppressed;
      continue;
    }
    used[c.i] = true;
    used[c.j] = true;
    armors.push_back(c.armor);
  }

  if (stats) {
    *stats = local;
    // 注意：suppressed 里也包含「跨过误检的次相邻配对」被正常相邻配对压掉的情况，
    // 这个数偏大是正常的，不要当成误检指标。
  }
  return armors;
}

namespace
{

// 用直线（a→b）把多边形切成「保留左侧」的那一半（Sutherland–Hodgman 的一步）。
// 叉积 > 0 表示点在这条有向直线的左侧 —— 这里约定多边形顶点按顺时针给出，
// 所以「内侧」是左侧。裁剪出的结果仍是凸多边形（凸多边形被半平面切一刀还是凸的）。
std::vector<cv::Point2f> clip_half_plane(const std::vector<cv::Point2f> & poly,
  const cv::Point2f & a, const cv::Point2f & b)
{
  std::vector<cv::Point2f> out;
  if (poly.empty()) {
    return out;
  }
  const auto side = [&](const cv::Point2f & p) {
      return (b.x - a.x) * (p.y - a.y) - (b.y - a.y) * (p.x - a.x);
    };
  for (std::size_t i = 0; i < poly.size(); ++i) {
    const cv::Point2f & cur = poly[i];
    const cv::Point2f & nxt = poly[(i + 1) % poly.size()];
    const float s_cur = side(cur);
    const float s_nxt = side(nxt);
    const bool in_cur = s_cur >= 0.0f;
    const bool in_nxt = s_nxt >= 0.0f;
    if (in_cur) {
      out.push_back(cur);
    }
    if (in_cur != in_nxt) {
      // 跨越边界：补一个交点。分母用 s_cur − s_nxt，符号在这里已经确定不为 0。
      const float t = s_cur / (s_cur - s_nxt);
      out.push_back(cur + (nxt - cur) * t);
    }
  }
  return out;
}

float polygon_area(const std::vector<cv::Point2f> & poly)
{
  if (poly.size() < 3) {
    return 0.0f;
  }
  double sum = 0.0;
  for (std::size_t i = 0; i < poly.size(); ++i) {
    const cv::Point2f & p = poly[i];
    const cv::Point2f & q = poly[(i + 1) % poly.size()];
    sum += static_cast<double>(p.x) * q.y - static_cast<double>(q.x) * p.y;
  }
  return static_cast<float>(std::abs(sum) * 0.5);
}

}  // namespace

float armor_iou(const Armor & a, const Armor & b)
{
  const auto qa = a.corners();
  const auto qb = b.corners();
  const std::vector<cv::Point2f> poly_a(qa.begin(), qa.end());
  std::vector<cv::Point2f> inter = poly_a;
  for (std::size_t i = 0; i < qb.size() && !inter.empty(); ++i) {
    inter = clip_half_plane(inter, qb[i], qb[(i + 1) % qb.size()]);
  }
  const float area_a = polygon_area(poly_a);
  const float area_b = polygon_area(std::vector<cv::Point2f>(qb.begin(), qb.end()));
  const float area_i = polygon_area(inter);
  const float uni = area_a + area_b - area_i;
  if (uni <= 1e-6f) {
    return 0.0f;
  }
  return area_i / uni;
}

}  // namespace itl_armor
