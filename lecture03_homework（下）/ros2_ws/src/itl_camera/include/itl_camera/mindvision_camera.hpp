// 迈德威视（MindVision）工业相机数据源，基于 MVSDK 的 C 接口。
// 与海康源同样使用 pimpl，头文件不出现 SDK 类型。
#pragma once

#include <memory>
#include <string>

#include "itl_camera/camera_source.hpp"

namespace itl_camera
{

class MindVisionCamera : public CameraSource
{
public:
  MindVisionCamera();
  ~MindVisionCamera() override;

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
