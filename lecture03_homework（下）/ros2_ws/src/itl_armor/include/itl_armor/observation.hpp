// 检测节点的**对外输出契约**。
//
// 这一层是故意从算法内部结构里分出来的：
//   内部（LightBar / Armor）为了让算法好写，字段多、彼此耦合（灯条、间距比、评分……）；
//   对外（ArmorObservation）只保留下游真正会用到的东西 —— 四个角点、颜色、大/小，
//   加上少量便于调试的属性。下游（PnP、跟踪、通信）只依赖这一层，
//   以后算法内部怎么改（换阈值策略、加跟踪、换灯条模型），这个结构体可以不动。
//
// 为什么最先要保证的是「四个角点」：解算位姿（第四讲 PnP）唯一需要的就是装甲板的
// 四个角点在图像上的坐标。中心点 + 包围盒是不够的 —— 板子斜 30° 时轴对齐包围盒
// 会比真实面积大一大截，用它反解出来的位姿是错的。
//
// 为什么需要「置信度」，但不把它发到话题上（讲义 6.2）：
// 置信度是**检测器内部**用来在多个候选之间取舍的依据（冲突消解要排序），
// 它有用、而且是真的算出来的，不是 0 占位。但一旦发到消息里，就变成一份要长期维护的
// 契约：下游会开始依赖「0.7 以上才算数」这种没经过验证的阈值。
// 这一周不做这个承诺，所以它留在结构体里作诊断，消息里不带。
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
// 置信度的五个证据分量（每个都归一到 0～1）
// ---------------------------------------------------------------------------
// 置信度不是一个拍出来的数，而是五条互相独立的证据加权求和。分开存的意义：
// 现场出现「检出了但下游用不了」时，能一眼看出是哪条证据在拖后腿。
struct Evidence
{
  float geometry = 0.0f;      // 几何自洽：角度差、长度差、间距比、垂直错位
  float photometric = 0.0f;   // 光度对比：灯条比周围亮多少（亮度证据，不是形状证据）
  float fill = 0.0f;          // 凸度：轮廓像不像实心长条
  float size_margin = 0.0f;   // 离大/小分界有多远（越远越可能判对）
  float digit = 0.0f;         // 两灯条之间有「亮的、非细长的图案」（数字贴纸）
};

// ---------------------------------------------------------------------------
// 一块装甲板的观测
// ---------------------------------------------------------------------------
struct ArmorObservation
{
  // ---- 下游必需的字段（顺序即重要性）----
  // 装甲板四角点，顺序 0～3（讲义 1.2 的编号约定，沿用第一讲 2.6.2）：
  //   0 左灯条上端、1 右灯条上端、2 右灯条下端、3 左灯条下端。
  // 坐标是**原图像素坐标系下的浮点值**，不做任何取整 —— 取整会直接把定位精度
  // 削掉半个像素，而 1 px 在远端对应约 9% 的测距误差（讲义 1.3 第 1 条）。
  std::array<cv::Point2f, 4> corners{{}};
  ArmorColor color = ArmorColor::Unknown;   // 颜色类别（由灯条的通道差实测决定）
  float confidence = 0.0f;                  // 0～1（诊断用，不发布）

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
  float bar_contrast = 0.0f;   // 两根灯条对比度均值（灯条内部 − 周围，亮度级）
  float color_rb = 0.0f;       // 实测 R−B 均值（带符号；>0 偏红，<0 偏蓝）
  float digit_score = 0.0f;    // 内部图案证据（0～1）
  Evidence evidence;           // 置信度的五个分量
  int threshold_used = 0;      // 这块板是在哪一档阈值下被切出来的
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

// 由内部结构构造对外观测。
// 注意这里**不需要原图**：颜色、亮度、内部图案这些证据在检测阶段（灯条级/板级）
// 已经全部测完并存在 Armor 里。让输出层再读一遍原图只会带来一个风险 ——
// 两处算法各测一次、结果悄悄不一致。一次测量，一个来源。
ArmorObservation make_observation(const Armor & armor, const DetectorParams & p,
  int threshold_used);

std::vector<ArmorObservation> make_observations(const std::vector<Armor> & armors,
  const DetectorParams & p, int threshold_used);

}  // namespace itl_armor
