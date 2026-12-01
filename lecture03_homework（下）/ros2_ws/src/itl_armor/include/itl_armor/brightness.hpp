// 第二步：把亮度特征图 V 变成二值掩膜。
//
// 讲义 2.2.2 给的教训是「阈值与成像条件强耦合」：同一个阈值 150，在 5000 曝光挡位
// 工作正常，放到 1000 挡位一根灯条也检不出（该挡位灯条最高灰度只有 145）；
// 而把阈值降到 40，虽然六组都能检出，但 Red_5000 单帧就会引入 59 个轮廓。
// 所以阈值不能写死，得从这一帧自己的直方图里估。
//
// 这里提供四种策略，用 binary_threshold / auto_use_* 选：
//
//   Gap（最亮簇间隙）    从 255 往下扫直方图，找「最亮那一簇」和它下面那个空档的中点。
//                       默认。自发光目标在暗背景上天然呈「一个小亮簇 + 一大片暗背景」，
//                       这正是 Gap 的假设。
//   Otsu（相对阈值）    阈值 = clamp(Otsu × rel, min_brightness, max_brightness)。
//                       兜底用：Gap 找不到空档（整片连通）时才走这条路。
//   Percentile（分位数） 阈值 = 亮度图的高分位数，再夹到同一区间。
//                       比 Gap 粗糙，留作对照 —— 目标占比极小时它必然落在背景里。
//   Fixed（固定值）      现场自己填，只用于曝光锁死、背景可控的场景。
//
// ---- 为什么 Otsu 在小目标上会失效 ----
// Otsu 假设直方图是「前景峰 + 背景峰」的双峰分布，它找的是使类间方差最大的分割点。
// 720×432 的画面里，远处那块蓝装甲板只有约 7×13 像素的两根灯条（约 180 像素），
// 占全图 0.06%；而亮度的背景分布在 10～60 之间有一大片，是一条很长的斜坡。
// Otsu 于是把阈值放在斜坡的谷底附近（本例实测 41），乘 rel_threshold 之后
// 反而低于 min_brightness，被夹回地板 —— **自适应这一步完全没起作用**，
// 退化成固定阈值，噪声跟着被放进来。
//
// ---- 为什么分位数也不行 ----
// 「取第 99.5 百分位」描述的是「比例」，不是「簇」。目标占比极小时，
// 累积到 99.5% 时早就走完了背景段，根本到不了灯条的亮度区间。
//
// ---- 为什么 Gap 可以 ----
// 它不假设任何比例，只问「最亮的那一小簇从哪开始、到哪结束」：
// 从 255 往下扫，遇到第一段有像素的区间就是灯条簇；继续往下，
// 遇到一段连续 gap_width 个灰度都没有像素的空白，就是簇的下边界。
// 画面里一根灯条都没有时，它会从噪声里挑一个空档、把阈值定得很高，
// 结果是「正确地什么都不检出」—— 比固定低阈值「把噪声当灯条」好得多。
//
// ---- Gap 的簇顶不能用「第一个有像素的灰度」----
// 那会被一个孤立的噪声像素顶高：簇顶被判到噪声那一级、簇底在灯条上沿，
// 中点把灯条削掉一半，轮廓缩成几个像素，整块板从「灯条筛选」这一步就消失了。
// 表象是「近的全对、远的全漏」，极易被误诊成「灯条太小，该调 min_area」，
// 而调 min_area 只会放进更多噪声。修法：从顶端向下**累计像素数**，
// 攒够 cluster_top_frac 才认簇顶（孤立噪点只贡献一两个像素，天然被忽略）。
#pragma once

#include <string>

#include <opencv2/core.hpp>

namespace itl_armor
{

enum class ThresholdMethod
{
  Otsu = 0,          // Otsu × rel_threshold
  Gap = 1,           // 最亮簇与下方空档的中点
  Percentile = 2,    // 高分位数（对照用）
  Fixed = 3,         // binary_threshold 直接当阈值
};

std::string to_string(ThresholdMethod m);

struct ThresholdParams
{
  // 0 = 自适应（Gap 为主，Otsu 兜底）
  // >0 = 固定值（现场自己填，用于光照锁死的可控场景）
  int binary_threshold = 0;

  bool auto_use_gap = true;
  bool auto_use_percentile = false;   // 分位数实测会被噪声淹掉，默认关掉，只作对照

  int min_brightness = 90;      // 阈值的绝对下限（亮度 V 上「像发光体」的地板）
  int max_brightness = 245;     // 阈值的绝对上限（防止整幅图都亮时阈值跟着涨到 255）
  double rel_threshold = 0.55;  // Otsu 策略：阈值 = Otsu × 这个系数
  double percentile = 99.5;     // 分位数策略：取亮度图的第几百分位
  int gap_width = 6;            // Gap 策略：连续多少个灰度没有像素算「空档」
  int gap_min_pixels = 2;       // Gap 策略：某个灰度上至少几个像素才算「有像素」
  // Gap 策略：从亮端顶端向下累计像素，攒够「整段亮端像素 × 这个比例」的地方算簇顶。
  double cluster_top_frac = 0.01;
  // 簇顶判据的**绝对**像素下限，与上面的比例判据取较大者。
  // 光有比例不够：远景灯条总共才一百多个像素，1% 只有 1 个 ——
  // 簇顶会停在最亮的那一级，阈值把整根灯条的暗边切掉，灯条缩成一截。
  double cluster_top_min_px = 12.0;
};

struct ThresholdReport
{
  int otsu = 0;          // 这一帧的 Otsu 阈值（0～255）
  int used = 0;          // 实际用的阈值
  int percentile = 0;    // 这一帧的高分位数（诊断用）
  int gap = 0;           // 这一帧 Gap 策略给出的阈值（诊断用）
  ThresholdMethod method = ThresholdMethod::Otsu;
  bool adaptive = true;

  // 前景占比：亮度图里 > min_brightness 的像素占全图的比例（千分比）。
  // 现场调参时最有用的一条信息：占比掉到 0.05‰ 以下时目标只剩几十个像素，
  // 任何阈值策略都救不回来（见 README 的检出边界）。
  double foreground_permille = 0.0;
};

// feature → binary（CV_8UC1，只有 0 和 255）。
ThresholdReport threshold_light(const cv::Mat & feature, const ThresholdParams & p,
  cv::Mat & binary);

// 只算阈值，不写掩膜。
//
// 为什么要把「估计」和「应用」拆开：阈值阶梯（见 DetectorParams::multi_pass）需要
// 先算一次基准阈值，再按比例派生出几档、分别二值化。如果只能整体调用，
// 每派生一档就得把直方图重算一遍，纯属白烧时间。
ThresholdReport estimate_threshold(const cv::Mat & feature, const ThresholdParams & p);

// 按给定阈值二值化。阈值会被夹到 [1,255]：0 意味着「全选」，那不是分割。
void apply_threshold(const cv::Mat & feature, int threshold, cv::Mat & binary);

}  // namespace itl_armor
