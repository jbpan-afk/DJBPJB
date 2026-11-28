// 数据源工厂：把「用哪种相机」这个决定集中在一处，节点里不出现任何 if (厂商 == ...)。
#include "itl_camera/hik_camera.hpp"
#include "itl_camera/mindvision_camera.hpp"
#include "itl_camera/mock_camera.hpp"

namespace itl_camera
{

std::unique_ptr<CameraSource> make_source(
  const std::string & kind, const CameraOptions & opt, std::string & err)
{
  // 每个后端用同一个 lambda 试开：成功就返回，失败就把原因累积到 first_error 里。
  // lambda 定义成 [&] 捕获，因为它要往调用处的 first_error 写诊断信息；
  // 这样写比三份重复的 try-open 分支短，也不会出现「漏改其中一个分支」的问题。
  std::string first_error;

  const auto try_open = [&](std::unique_ptr<CameraSource> src, const char * backend_name)
    -> std::unique_ptr<CameraSource>
  {
    if (!src) {   // 空指针表示这个后端没编进来（CMake 没找到对应 SDK）
      if (first_error.empty()) {
        first_error = std::string(backend_name) + "：本二进制未包含该后端";
      }
      return nullptr;
    }
    std::string open_err;
    if (!src->open(opt, open_err)) {
      if (first_error.empty()) {
        first_error = std::string(backend_name) + "：" + open_err;
      }
      return nullptr;
    }
    return src;
  };

  if (kind == "hik" || kind == "auto") {
    // auto 模式按「真相机」顺序尝试：海康 → 迈德威视。
    if (auto src = try_open(std::make_unique<HikCamera>(), "hik")) {
      return src;
    }
    if (kind == "hik") {
      err = first_error;
      return nullptr;
    }
  }
  if (kind == "mindvision" || kind == "auto") {
    if (auto src = try_open(std::make_unique<MindVisionCamera>(), "mindvision")) {
      return src;
    }
    if (kind == "mindvision") {
      err = first_error;
      return nullptr;
    }
  }
  if (kind == "mock") {
    return try_open(std::make_unique<MockCamera>(), "mock");
  }

  if (kind == "auto") {
    // auto 找不到真相机就直接失败，绝不退回 mock ——
    // 合成画面被误当成相机画面，会让「取流成功」这个结论彻底失去意义。
    err = "没有找到可用相机（已按 hik → mindvision 尝试）。首个错误：" + first_error;
    return nullptr;
  }

  err = "未知的数据源类型 '" + kind + "'，可选：auto / hik / mindvision / mock";
  return nullptr;
}

std::vector<std::string> available_backends()
{
  std::vector<std::string> out;
#ifdef ITL_WITH_HIK
  out.emplace_back("hik");
#endif
#ifdef ITL_WITH_MINDVISION
  out.emplace_back("mindvision");
#endif
  out.emplace_back("mock");   // mock 永远可用：不依赖任何外部库
  return out;
}

}  // namespace itl_camera
