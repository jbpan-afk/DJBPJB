// 检测节点的**对外输出契约**。
//
// 这一层是故意从算法内部结构里分出来的：
//   内部（LightBar / Armor）为了让算法好写，字段多、彼此耦合（灯条、间距比、评分……）；
//   对外（ArmorObservation）只保留下游真正会用到的东西 —— 四个角点、颜色、置信度，
//   加上少量便于调试的属性。下游（PnP、跟踪、通信）只依赖这一层，
//   以后算法内部怎么改（换阈值策略、加跟踪、换灯条模型），这个结构体可以不动。
//
// 为什么最先要保证的是「四个角点」：解算位姿（第五讲）唯一需要的就是灯条/装甲板的
// 四个角点在图像上的坐标。中心点 + 包围盒是不够的 —— 板子斜 30° 时轴对齐包围盒
// 会比真实面积大一大截，用它反解出来的位姿是错的。
//
// 为什么需要「置信度」：同一个目标在强光、远距离、失焦下都会检出，但可靠性差很多。
// 下游要做的是「用哪一块板」的决策，而不是「有没有板」的决策 —— 没有置信度，
// 这个决策就只能靠下游自己重算一遍证据，等于把检测器的活干了两遍。
#pragma once

#include <array>
#include <cstdint>
#include <string>
#include <vector>

#include <opencv2/core.hpp>

#include "itl_armor/types.hpp"

namespace itl_armor
{

// ---------------------------------------------------------------------------
// 颜色类别
// ---------------------------------------------------------------------------
// 注意：这不是「启动参数里的 enemy_color 抄一遍」，而是**这一帧实测出来的颜色**。
// 两者用途不同：
//   enemy_color  —— 决定用 R−B 还是 B−R 去做分割（先验）
//   ArmorColor   —— 报告“这块板看起来是红还是蓝”（观测）
// 量产车 / 对抗赛里，观测和先验不一致是排查问题的第一条线索（比如把红方当成蓝方打）。
enum class ArmorColor : std::uint8_t
{
  Unknown = 0,   // 测不出（过曝到纯白、或灯条太暗）—— 是「测不出」，不是「都不是」
  Red = 1,
  Blue = 2,
};

std::string to_string(ArmorColor c);

// ---------------------------------------------------------------------------
// 置信度的五个证据分量（每个都归一到 0～1）
// ---------------------------------------------------------------------------
// 置信度不是一个拍出来的数，而是五条互相独立的证据加权求和。分开存的意义：
// 现场出现「检出了但下游用不了」时，能一眼看出是哪条证据在拖后腿。
struct Evidence
{
  float geometry = 0.0f;      // 几何自洽：角度差、长度差、间距比、垂直错位
  float photometric = 0.0f;   // 光度对比：灯条比周围亮多少（灰度证据，不是形状证据）
  float fill = 0.0f;          // 凸度：轮廓像不像实心长条
  float size_margin = 0.0f;   // 离大/小分界有多远（越远越可能判对）
  float gap = 0.0f;           // 两灯条之间的空隙确实是暗的（说明是两块亮条，不是一整块亮斑）
};

// ---------------------------------------------------------------------------
// 一块装甲板的观测
// ---------------------------------------------------------------------------
struct ArmorObservation
{
  // ---- 下游必需的字段（顺序即重要性）----
  // 装甲板四角点，顺序 TL、TR、BR、BL（左上、右上、右下、左下，顺时针）。
  // 含义：左灯条的外上角、右灯条的外上角、右灯条的外下角、左灯条的外下角。
  std::array<cv::Point2f, 4> corners{{}};
  ArmorColor color = ArmorColor::Unknown;   // 颜色类别（实测）
  float confidence = 0.0f;                  // 0～1

  // ---- 结构化属性 ----
  // 两根灯条各自的四角点，顺序同上。求解位姿时用灯条角点比用整板角点更稳
  // （灯条是发光的，边缘比板体清晰），也能算「灯条长度」做尺度粗估。
  std::array<cv::Point2f, 4> left_corners{{}};
  std::array<cv::Point2f, 4> right_corners{{}};
  cv::Point2f center;                       // 两灯条中心的中点
  float angle_deg = 0.0f;                   // 板面朝向（沿 左灯条→右灯条 方向），[-90, 90)
  ArmorSize size = ArmorSize::Unknown;      // 大/小装甲板
  float spacing_px = 0.0f;                  // 两灯条中心距（像素）
  float spacing_ratio = 0.0f;               // 间距 / 平均灯条长度
  float mean_bar_length_px = 0.0f;          // 平均灯条长度（半高宽重测之后的值）

  // ---- 诊断字段（不参与决策，只用于日志与调参）----
  float bar_contrast = 0.0f;   // 两根灯条对比度均值（灯条内部 − 周围，灰度级）
  float color_rb = 0.0f;       // 实测 R−B 均值（带符号；>0 偏红，<0 偏蓝）
  Evidence evidence;           // 置信度的五个分量
  int threshold_used = 0;      // 这块板是在哪一档阈值下被切出来的
  bool degraded = false;       // 颜色测不出（过曝/欠饱和）时为 true —— 「能定位但认不出颜色」
};

// ---------------------------------------------------------------------------
// 一帧的观测
// ---------------------------------------------------------------------------
struct FrameObservation
{
  std::vector<ArmorObservation> armors;   // 按置信度从高到低排序
  int light_bar_count = 0;                // 进入配对的灯条数
  int threshold_used = 0;                 // 基准阈值（第一档）
  int passes_run = 0;                     // 实际跑了几档阈值
  double gain = 1.0;                      // 低照度增益倍率
};

// 由内部结构构造对外观测。两件事在这里做：
//   1) 颜色实测：在两根灯条的掩膜内部取 BGR 均值，算 R−B；
//   2) 置信度融合：把五条证据加权求和。
// gray_diff 用于空隙检查，image_bgr 用于颜色 —— 必须是**未标注**的原图
// （讲义 2.3：在画了框的图上取颜色，读到的是自己画上去的像素）。
ArmorObservation make_observation(const Armor & armor, const cv::Mat & gray_diff,
  const cv::Mat & image_bgr, const DetectorParams & p, int threshold_used);

std::vector<ArmorObservation> make_observations(const std::vector<Armor> & armors,
  const cv::Mat & gray_diff, const cv::Mat & image_bgr, const DetectorParams & p,
  int threshold_used);

}  // namespace itl_armor
