// 海康威视（Hikvision / HIKROBOT）工业相机数据源，基于 MVS SDK 的 C 接口。
// 头文件里刻意不出现任何 SDK 类型：SDK 只在 .cpp 里被包含，
// 这样没装 MVS 的机器（比如只跑 mock 的开发机）也能把整个包编译通过。
#pragma once

#include <memory>
#include <string>

#include "itl_camera/camera_source.hpp"

namespace itl_camera
{

class HikCamera : public CameraSource
{
public:
  HikCamera();
  ~HikCamera() override;   // 内部会 close()，保证异常路径也不漏关相机

  bool open(const CameraOptions & opt, std::string & err) override;
  GrabStatus grab(Frame & out, int timeout_ms) override;
  void close() override;

  std::string name() const override;
  std::string detail() const override;

private:
  // pimpl：把 SDK 的句柄、缓冲区这些实现细节藏在 .cpp 里。
  // 好处是头文件不依赖 SDK，且改了 SDK 用法不会让所有包含者重新编译。
  struct Impl;
  std::unique_ptr<Impl> impl_;
};

}  // namespace itl_camera
