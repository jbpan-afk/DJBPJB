// 第五步：内部图案（数字）证据。
//
// 讲义 3.2(3)「引入独立的新证据」：当某一维特征筛到边界仍有假候选残留时，
// 合理做法不是继续收紧同一维度的阈值，而是引入与当前特征**统计独立**的新证据。
//
// 对装甲板来说，两根灯条之间的白色数字就是这条新证据：
//   · 灯条的证据是「亮度 + 细长形状 + 颜色」；
//   · 数字的证据是「两灯条之间确实有一块亮而**不细长**的图案」。
// 两者统计独立 —— 一个场地灯柱可以又亮又细长又偏红，但它两根柱子中间是空的。
//
// ---- 为什么这一级要放在末级，而且要能关掉 ----
// 它是全流程中假设最强的一级：要求数字贴纸在当前曝光下是亮的。
// 短曝光把背景压暗的同时也会把数字贴纸压暗（讲义 2.2.2 实测：3000/5000 挡位下
// 两灯条中间图案区域的平均灰度只剩 8～10）。那时候这一级会把真目标judge掉。
// 所以：
//   · 参数里留了 use_digit_evidence 开关，现场一行就能关掉；
//   · 关掉之后仍然有「同色 + 几何 + 部件独占」三层约束，只是误报率会上升；
//   · README 的「失效边界」一节把这件事写成了一条已知边界，而不是藏起来。
// 这个取舍的方向是讲义 1.3 第 3 条定的：自瞄里错报比漏报贵，筛选宁可在末级收紧。
#pragma once

#include <opencv2/core.hpp>

#include "itl_armor/types.hpp"

namespace itl_armor
{

struct InteriorParams
{
  bool enabled = true;
  float min_brightness = 120.0f;    // 内部图案的绝对亮度下限（V 上）
  float min_contrast = 45.0f;       // 内部图案要比灯条外侧背景亮多少
  float min_area_frac = 0.02f;      // 内部亮块面积 / 内部区域面积 的下限
  float max_aspect = 4.0f;          // 内部亮块的长宽比上限（数字是「块」，不是「条」）
  // 内部区域（装甲板局部坐标系下）的尺寸比例。
  // 宽度取 0.60×间距：两根灯条各自占掉两侧约 10%，中间 60% 正好是数字。
  // 高度取 1.00×灯条长度：数字通常比灯条略高，不能按灯条高度截断。
  float interior_width_ratio = 0.60f;
  float interior_height_ratio = 1.00f;
};

struct InteriorEvidence
{
  bool ok = false;              // 是否满足「内部有一个亮的、非细长的图案」
  float p95 = 0.0f;             // 内部区域 95 分位亮度（诊断）
  float ring_mean = 0.0f;       // 装甲板外框外一圈的亮度（背景电平，诊断）
  float bright_frac = 0.0f;     // 内部亮块面积 / 内部区域面积
  float blob_aspect = 0.0f;     // 最大的内部亮块的长宽比
  float score = 0.0f;           // 0～1，供置信度使用
};

// feature：亮度特征图 V（不是通道差图）；a：已配对好的装甲板。
// 全部计算都在原图坐标系下完成，不做任何缩放 —— 缩放会破坏定位等变性（讲义 2.4）。
InteriorEvidence measure_interior(const cv::Mat & feature, const Armor & a,
  const InteriorParams & p);

}  // namespace itl_armor
