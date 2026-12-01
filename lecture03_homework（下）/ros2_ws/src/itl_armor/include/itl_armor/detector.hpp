// 检测流水线的总入口：把各步串起来，并负责画标注和切数字。
//
// 设计上刻意分成两半：
//   observe()  —— 只算，不画。画上去的像素会污染下一次计算（绘图函数会原地写像素），
//                 而且「算法正确性」和「画得好不好看」是两件可以分开验证的事。
//   annotate() —— 只画。在调用方给的副本上画，绝不碰原图。
//
// 输出分两层（下一讲要接 PnP，这一层边界必须现在就划清）：
//   observe()  —— 返回 FrameObservation，**对外契约**：四角点 / 颜色 / 大-小。
//   detect()   —— 返回 DetectionResult，内部诊断：阈值、拒因计数、逐级通过表。
//                 observe() 内部只跑一遍流水线，detect() 是它的一个瘦包装。
//
// ---- 流水线（对应讲义 3.1～3.4 的级联结构）----
//   ① 亮度特征 V = max(B,G,R)                     —— 证据表征
//   ② 自适应阈值（最亮簇间隙）+ 形态学             —— 候选生成（便宜、宽松，保召回）
//   ③ 轮廓 → 灯条（几何 → 光度 → 颜色）            —— 基元提取与测量
//   ④ 同色灯条配对（相邻 + 部件独占）              —— 对象模型
//   ⑤ 内部图案证据（数字）                         —— 独立新证据，抑制误报
//   ⑥ 外框重叠抑制（NMS）                          —— 冲突消解
// 每一级都比上一级贵，但每一级都会挡掉大量候选，所以最贵的两级只需要处理个位数候选。
#pragma once

#include <string>
#include <vector>

#include <opencv2/core.hpp>

#include "itl_armor/observation.hpp"
#include "itl_armor/types.hpp"

namespace itl_armor
{

class ArmorDetector
{
public:
  explicit ArmorDetector(const DetectorParams & params = DetectorParams{});

  // 一帧 BGR 原图 → 对外观测（四角点 / 颜色 / 大-小）。
  // internal 非空时，把内部诊断结果一并填进去（调参、日志用）。
  // 输入不会被修改（参数是 const 引用），也不缓存任何跨帧状态 —— 同一张图任何时候
  // 送进来都得到同一个结果。这是「无状态核心库」的验收标准（讲义 6.1）。
  FrameObservation observe(const cv::Mat & image_bgr, DetectionResult * internal = nullptr,
    DebugImages * debug = nullptr) const;

  // 只要内部诊断结果。等价于 observe() 的副产物。
  DetectionResult detect(const cv::Mat & image_bgr, DebugImages * debug = nullptr) const;

  // 在 image 上画灯条和装甲板，并在四个角点旁标出 0～3 的编号（讲义 7.2.2 的硬要求）。
  // 调用方必须传一份可写的副本（clone 出来的），不能把原图传进来 ——
  // 画了框的原图再做检测，框线会被当成图像结构。
  void annotate(cv::Mat & image, const DetectionResult & result,
    const FrameObservation * observations = nullptr) const;

  // 切数字区域。out 里的顺序与 result.armors 一致，切不出来的位置是空 Mat（必须判空）。
  // 本周不做数字识别，这个函数只用于离线调试与留样（看切出来的 ROI 正不正）。
  std::vector<cv::Mat> extract_numbers(const cv::Mat & image_bgr, const DetectionResult & result,
    int out_width, int out_height) const;

  // 调参时用：把「亮度特征」「二值掩膜」「灯条图」存下来。
  void save_debug(const DebugImages & debug, const std::string & prefix) const;

  const DetectorParams & params() const { return params_; }
  void set_params(const DetectorParams & p) { params_ = p; }

private:
  DetectorParams params_;
};

}  // namespace itl_armor
