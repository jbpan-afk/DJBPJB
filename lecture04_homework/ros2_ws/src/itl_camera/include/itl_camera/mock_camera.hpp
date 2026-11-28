// 无相机的替身数据源：仅用于在没有工业相机的机器上把「取帧 → 组帧 → 发布」整条链路跑通。
// 两种模式：
//   1) replay_dir 为空：按时间合成一幅图（深灰背景 + 两条来回移动的红灯条），画面每帧都在变，
//      因此可以验证「发布出去的图确实在更新」；顺带可以作为下周装甲板检测算法的调试素材。
//   2) replay_dir 非空：按文件名顺序循环回放该目录下的真实图片。
// 注意：mock 的输出不是真实相机的测量结果，不能当作本周「同帧留样」的交付物。
#pragma once

#include <memory>
#include <string>

#include "itl_camera/camera_source.hpp"

namespace itl_camera
{

class MockCamera : public CameraSource
{
public:
  MockCamera();
  ~MockCamera() override;

  bool open(const CameraOptions & opt, std::string & err) override;
  GrabStatus grab(Frame & out, int timeout_ms) override;
  void close() override;

  std::string name() const override;
  std::string detail() const override;

private:
  struct Impl;
  std::unique_ptr<Impl> impl_;
};

}  // namespace itl_camera
