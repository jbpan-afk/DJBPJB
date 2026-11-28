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
  float max_angle_diff = 12.0f;
  float max_length_diff_ratio = 0.30f;
  // 长度差的**绝对**容差（像素），与上面的相对容差「任一满足即可」。
  // 专门照顾远景细灯条：12 px 高的灯条，二值化边缘差一级就掉 1 px，
  // 两根灯条量出来差 3 px 是完全正常的量测噪声，不该当成「不是同一块板」。
  // 取 3：覆盖两端各 ±1.5 px 的整数化误差；再大就会把「两根不同的灯条」也放进来。
  float length_diff_abs_px = 3.0f;
  float min_spacing_ratio = 0.8f;
  float max_spacing_ratio = 6.0f;
  float max_y_diff_ratio = 0.35f;
  float min_center_distance = 10.0f;

  // ---- 大/小装甲板的分界 ----
  // 判据是「间距 / 平均灯条长度」。两种装甲板的外宽不同（135 mm vs 225 mm）、
  // 灯条长度相同（都是 55 mm），所以这个比值天然把两类分开：
  //   小装甲板 135/55 ≈ 2.45（扣掉灯条自身粗细后理论值 2.24）
  //   大装甲板 225/55 ≈ 4.09（理论值 3.87）
  //
  // ---- 这里曾经有过一张「距离补偿表」，后来被实测推翻了 ----
  // 早期怀疑这个比值会随距离系统性下降，理由是「远景灯条只有 2 px 宽，
  // 形态学膨胀把它撑胖撑长，分母被污染」。为此做过一张按灯条长度插值的补偿表。
  // 后来发现污染确实存在，但根因是**合成素材本身画错了**（模板宽高比用了斜投影外接框，
  // yaw≠0 时灯条被拉成方块）。素材修正后用 84 张矩阵图重测（含 0/15/30° 三档 yaw）：
  //   小装甲板 1.65 ~ 2.29（n=42）
  //   大装甲板 2.85 ~ 3.96（n=41）
  //   r(灯条长度, 间距比) = 0.112  —— 与距离几乎不相关
  // 也就是说这个比值本来就与距离无关（它是纯几何的比例，这正是用比值的意义），
  // 补偿表纯属给错误数据打的补丁，已删除。剩余的变化来自 yaw（透视压缩，见下）。
  //
  // yaw 的影响是真实的：斜着看时两根灯条的**中心距**被 cos(yaw) 压缩，
  // 而灯条本身的长度不变，所以比值一起变小 —— 这正是 large 下沿偏低的原因。
  //
  // ---- 为什么现在是 3.14 而不是 2.58 ----
  // 上面那两组数（1.65~2.29 / 2.85~3.96）是在「掩膜长度」下标定的：分母来自二值轮廓的
  // 最小外接矩形，而那个长度被形态学膨胀撑长、又被阈值削短，两头都不准。
  // 改成灰度半高点重测灯条长度（refine_extent）之后，长度更接近真实外沿（略短），
  // 比值整体上移约 8%，重新实测（216 张光照矩阵 + 84 张几何矩阵）：
  //   小装甲板 2.04 ~ 2.78
  //   大装甲板 3.50 ~ 4.95
  //   空档 2.78 ~ 3.50，中点 3.14
  // 沿用 2.58 的后果是实测出来的：216 张里尺寸判对率只有 82%，大量样本落在
  // 「2.58 判 large、真值 small」的错误一侧。
  //
  // **这个数不是物理常数，它跟着「长度怎么量」走。** 换一种量长度的方式就必须重量一次，
  // 把旧值直接搬过来是最容易犯、也最难发现的错误 —— 因为它不会崩，只会静静判错。
  // 判错尺寸比判不出更糟：下游若按「大装甲板」的物理尺寸反解距离，会把距离算错近一倍。
  float large_armor_spacing_ratio = 3.14f;
};

struct PairStats
{
  int rejected_angle = 0;
  int rejected_length = 0;
  int rejected_spacing = 0;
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

}  // namespace itl_armor
