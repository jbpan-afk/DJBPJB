// 检测流水线的总入口：把前四步串起来，并负责画标注和切数字。
//
// 设计上刻意分成两半：
//   detect()   —— 只算，不画。画上去的像素会污染下一次计算（讲义 2.3 的浅拷贝陷阱），
//                 而且「算法正确性」和「画得好不好看」是两件可以分开验证的事。
//   annotate() —— 只画。在调用方给的副本上画，绝不碰原图。
//
// 输出分两层（第五讲之后要接 PnP，这一层边界必须现在就划清）：
//   observe()  —— 返回 FrameObservation，**对外契约**：四角点 / 颜色 / 置信度。
//   detect()   —— 返回 DetectionResult，内部诊断：阈值、拒因计数、灯条中间量。
//                 observe() 内部只跑一遍流水线，detect() 是它的一个瘦包装。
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

  // 一帧 BGR 原图 → 对外观测（四角点 / 颜色 / 置信度）。
  // internal 非空时，把内部诊断结果一并填进去（调参、日志用）。
  // 输入不会被修改（参数是 const 引用）。
  FrameObservation observe(const cv::Mat & image_bgr, DetectionResult * internal = nullptr,
    DebugImages * debug = nullptr) const;

  // 只要内部诊断结果。等价于 observe() 的副产物，签名保持不变以免调用方全改一遍。
  DetectionResult detect(const cv::Mat & image_bgr, DebugImages * debug = nullptr) const;

  // 在 image 上画灯条和装甲板。调用方必须传一份可写的副本（clone 出来的），
  // 不能把原图传进来 —— 画了框的原图再做检测，框线会被当成图像结构（讲义 2.3）。
  void annotate(cv::Mat & image, const DetectionResult & result,
    const FrameObservation * observations = nullptr) const;

  // 切数字区域。out 里的顺序与 result.armors 一致，切不出来的位置是空 Mat（必须判空）。
  std::vector<cv::Mat> extract_numbers(const cv::Mat & image_bgr, const DetectionResult & result,
    int out_width, int out_height) const;

  // 调参时用：把「二值掩膜」和「灯条图」存下来。
  void save_debug(const DebugImages & debug, const std::string & prefix) const;

  const DetectorParams & params() const { return params_; }
  void set_params(const DetectorParams & p) { params_ = p; }

private:
  DetectorParams params_;
};

}  // namespace itl_armor
