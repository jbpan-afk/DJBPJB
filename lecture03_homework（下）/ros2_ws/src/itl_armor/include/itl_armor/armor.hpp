// 第四步：把两根灯条配成一块装甲板，并判断大/小。
//
// 判据全部是「比值」而不是「像素值」：同一块装甲板离相机 1 m 和 4 m 时，
// 像素尺寸差 4 倍，但「间距 / 灯条长度」几乎不变。用像素阈值写的条件换个距离就失效。
#pragma once

#include <array>
#include <vector>

#include <opencv2/core.hpp>

#include "itl_armor/types.hpp"

namespace itl_armor
{

struct PairParams
{
  // 只有同色灯条才能组成一块装甲板。
  // 这一条是「物理互斥」而不是「统计相似」：一块板上的两根灯条是同一个发色体，
  // 红蓝混配出来的框在物理上不存在。它同时挡掉了「红方灯条 + 地面红色反光」这类
  // 单色误配（反光的颜色偏淡，颜色分类那一步已经把它判成 Unknown 或另一色）。
  bool require_same_color = true;

  float max_angle_diff = 10.0f;
  float max_length_diff_ratio = 0.35f;
  // 长度差的**绝对**容差（像素），与上面的相对容差「任一满足即可」。
  // 专门照顾远景细灯条：12 px 高的灯条，二值化边缘差一级就掉 1 px，
  // 两根灯条量出来差 3 px 是完全正常的量测噪声，不该当成「不是同一块板」。
  // 取 3：覆盖两端各 ±1.5 px 的整数化误差；再大就会把「两根不同的灯条」也放进来。
  float length_diff_abs_px = 4.0f;
  float min_spacing_ratio = 0.9f;
  float max_spacing_ratio = 7.0f;
  float max_y_diff_ratio = 0.30f;
  float min_center_distance = 10.0f;

  // ---- 大/小装甲板的分界 ----
  // 判据是「间距 / 平均灯条长度」。两种装甲板的外宽不同（小 135 mm、大 225 mm）、
  // 灯条长度相同（55 mm），所以这个比值天然把两类分开：
  //   小装甲板 135/55 ≈ 2.45；大装甲板 225/55 ≈ 4.09。
  // 用比值而不是像素距离，是因为比值与距离无关：同一个目标 1 m 和 5 m 时像素尺寸差 5 倍，
  // 但「间距 / 长度」几乎不变（这是纯几何的比例，正是用比值的意义）。
  //
  // ---- 这个数不是物理常数，它跟着「长度怎么量」走 ----
  // 上一版用通道差分割、再以「掩膜长度」当分母，比值整体偏高，分界定在 3.14；
  // 本版把分割换成亮度、长度用半高点重测（更接近灯条外沿），比值整体下移，
  // 于是重新标定成 2.85。把旧值直接搬过来是最容易犯、也最难发现的错误 ——
  // 它不会崩，只会静静判错。判错尺寸比判不出更糟：下游若按「大装甲板」的物理尺寸
  // 反解距离，会把距离算错近一倍（讲义 1.3 第 1 条）。
  // 标定过程与实测区间见 README「大/小装甲板」一节。
  float large_armor_spacing_ratio = 2.85f;
};

struct PairStats
{
  int rejected_angle = 0;
  int rejected_length = 0;
  int rejected_spacing = 0;
  int rejected_color = 0;
  int suppressed = 0;
};

// 生成所有「像装甲板」的灯条对。返回的每块板都带 size 和 score，且已按 score 从高到低排序。
//
// 关键点：调用前应把灯条按「垂直于灯条的方向」上的坐标排序，函数内部只对相邻的灯条配对。
// 这一条既省时间（O(n) 而不是 O(n²)），又天然避免了「隔着一块板去配」的错配：
// 一排三个装甲板 A-B-C，只有 A-B、B-C 相邻，A-C 不会被配成一块「超宽的大装甲板」。
std::vector<Armor> pair_light_bars(const std::vector<LightBar> & bars,
  const PairParams & p, PairStats * stats = nullptr);

// 配对失败时被哪一条规则拒的。留着是为了让调用方能统计「哪种失败最多」。
enum class PairReject
{
  None,
  Color,      // 两根灯条颜色不同（或有一根颜色不可判）
  Angle,      // 两根灯条不平行
  Length,     // 两根灯条长度差太多
  Spacing,    // 间距比例越界，或两根灯条上下错位太多
};

struct ArmorFormResult
{
  bool ok = false;
  PairReject reject = PairReject::None;
  float spacing_ratio = 0.0f;
  float score = 0.0f;
};

// 只做几何判定，不产生 Armor。给单元测试用：同一对灯条可以用不同的参数反复问「合不合法」。
ArmorFormResult bars_form_armor(const LightBar & a, const LightBar & b, const PairParams & p);

// 按「间距 / 平均灯条长度」判大/小。落在阈值 ±tolerance 内返回 Unknown。
// 阈值是常数：实测这个比值与距离无关（r = 0.112），不需要按距离补偿，
// 实测数据与推理见 PairParams 里 large_armor_spacing_ratio 的长注释。
ArmorSize classify_armor_size(float spacing_ratio, float large_ratio);

// 两块候选装甲板外框的交并比（IoU）。用于冲突消解的最后一步（讲义 3.3 的 NMS）：
// 两个候选指向同一块物理板子时只保留得分更高的那个。
// 四角点不一定是轴对齐矩形，所以按任意四边形求交（先做 Sutherland–Hodgman 裁剪再算面积）。
float armor_iou(const Armor & a, const Armor & b);

}  // namespace itl_armor
