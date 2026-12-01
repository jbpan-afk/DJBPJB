// 离线检测程序：不进 ROS、不接相机，直接对图片跑同一份检测库。
//
// 它是讲义 6.1 说的「双入口」里的第一个入口：
//   离线程序（本文件）  ──┐
//                        ├── itl_armor_lib（无状态核心库，只依赖 OpenCV）
//   ROS 2 检测节点       ──┘
// 两边共用同一份库和**同一套参数**（--params 可以同时被节点和本程序读取），
// 所以「现场留样的一帧原图，拿回实验室复跑，结果必须完全一致」这件事是可验证的。
//
// 用法：
//   armor_offline <图片或目录> [选项]
//     --params <yaml>        参数文件（格式与 ros2 的 --params-file 相同，可被两边共用）
//     --out  <目录>          保存标注图/掩膜/数字切图（默认 ./out）
//     --thr  <0-255>         固定二值阈值（覆盖参数文件；0 = 自适应）
//     --expect <n>           期望检出几块装甲板（自动化回归用）
//     --only red|blue        只统计某一颜色（其余照样检测，仅过滤输出）
//     --json <文件>          把逐帧结果写成 JSON（给 tools/evaluate.py 算 P/R 与逐点误差）
//     --stages               打印逐级通过表（讲义 5.2）
//     --verbose              打印每个候选轮廓量到的数与拒因
//     --debug                多存「亮度特征」「二值掩膜」两张中间图
//     --bench <n>            同一张图重复检测 n 次，打印平均耗时
//     --show                 滚动显示标注图（需要图形界面）
//
// 退出码：0 = 全部通过；1 = 有图不满足 --expect；2 = 参数或文件读不了。
#include <chrono>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <filesystem>
#include <fstream>
#include <iostream>
#include <set>
#include <sstream>
#include <string>
#include <vector>

#include <opencv2/core.hpp>
#include <opencv2/imgcodecs.hpp>
#include <opencv2/imgproc.hpp>
#ifdef ITL_HAVE_HIGHGUI
#include <opencv2/highgui.hpp>
#endif

#include <yaml-cpp/yaml.h>

#include "itl_armor/brightness.hpp"
#include "itl_armor/detector.hpp"

namespace fs = std::filesystem;

namespace
{

struct Options
{
  std::vector<std::string> inputs;
  std::string out_dir = "out";
  std::string params_file;
  std::string json_file;
  std::string only;               // 空 = 不过滤
  int threshold = -1;             // <0 表示用参数文件里的值
  int expect = -1;                // -1 表示不检查
  bool stages = false;
  bool debug = false;
  bool show = false;
  bool verbose = false;
  int bench = 0;
};

void print_usage()
{
  std::cout <<
    "用法: armor_offline <图片或目录> [选项]\n"
    "  --params <yaml>    参数文件（与 ROS 节点的 --params-file 同格式）\n"
    "  --out <目录>       输出目录（默认 ./out）\n"
    "  --thr <0-255>      固定二值阈值，0 = 自适应（覆盖参数文件）\n"
    "  --expect <n>       期望的装甲板数量（自动化回归用）\n"
    "  --only red|blue    只统计某一颜色的输出\n"
    "  --json <文件>      结果写成 JSON（供 evaluate.py 计算指标）\n"
    "  --stages           打印逐级通过表\n"
    "  --debug            额外保存亮度特征图与二值掩膜\n"
    "  --verbose          打印每个候选轮廓量到的数与拒因\n"
    "  --bench <n>        重复检测 n 次并打印平均耗时\n"
    "  --show             滚动显示结果（需要图形界面）\n";
}

bool parse_args(int argc, char ** argv, Options & o)
{
  for (int i = 1; i < argc; ++i) {
    const std::string a = argv[i];
    const auto need = [&](const char * what) -> const char * {
        if (i + 1 >= argc) {
          std::cerr << "参数 " << what << " 需要一个值\n";
          std::exit(2);
        }
        return argv[++i];
      };
    if (a == "--out") {
      o.out_dir = need("--out");
    } else if (a == "--params") {
      o.params_file = need("--params");
    } else if (a == "--json") {
      o.json_file = need("--json");
    } else if (a == "--only") {
      o.only = need("--only");
    } else if (a == "--thr") {
      o.threshold = std::atoi(need("--thr"));
    } else if (a == "--expect") {
      o.expect = std::atoi(need("--expect"));
    } else if (a == "--bench") {
      o.bench = std::atoi(need("--bench"));
    } else if (a == "--stages") {
      o.stages = true;
    } else if (a == "--debug") {
      o.debug = true;
    } else if (a == "--verbose") {
      o.verbose = true;
    } else if (a == "--show") {
      o.show = true;
    } else if (a == "-h" || a == "--help") {
      print_usage();
      std::exit(0);
    } else if (!a.empty() && a[0] == '-') {
      std::cerr << "未知参数：" << a << "\n";
      return false;
    } else {
      o.inputs.push_back(a);
    }
  }
  return !o.inputs.empty();
}

// ---------------------------------------------------------------------------
// 参数文件
// ---------------------------------------------------------------------------
// 支持两种布局，目的是让**同一个文件**既能给 ROS 节点用、也能给本程序用：
//
//   /itl_armor/armor_detector:      ← ros2 --params-file 的标准布局
//     ros__parameters:
//       min_area: 20.0
//
//   min_area: 20.0                  ← 扁平布局（离线调参时手写更快）
//
// 只认识的键才写进 DetectorParams；不认识的键一律报错而不是静默忽略 ——
// 参数名打错一个字母、程序照跑、结果全错，是调参时最浪费时间的一类事故。
class ParamLoader
{
public:
  explicit ParamLoader(itl_armor::DetectorParams & p)
  : p_(p) {}

  bool load(const std::string & path, std::string & err)
  {
    YAML::Node root;
    try {
      root = YAML::LoadFile(path);
    } catch (const std::exception & ex) {
      err = std::string("读不了参数文件：") + ex.what();
      return false;
    }
    const YAML::Node params = find_params_node(root);
    if (!params.IsMap()) {
      err = "参数文件里找不到 ros__parameters 或顶层键值";
      return false;
    }
    for (const auto & kv : params) {
      const std::string key = kv.first.as<std::string>();
      if (!apply(key, kv.second)) {
        err = "参数文件里有不认识的键：" + key;
        return false;
      }
    }
    return true;
  }

private:
  static YAML::Node find_params_node(const YAML::Node & root)
  {
    if (!root.IsMap()) {
      return YAML::Node();
    }
    if (root["ros__parameters"]) {
      return root["ros__parameters"];
    }
    // 标准 ROS 布局：顶层是节点全名，下一层是 ros__parameters
    for (const auto & kv : root) {
      if (kv.second.IsMap() && kv.second["ros__parameters"]) {
        return kv.second["ros__parameters"];
      }
    }
    return root;
  }

  bool apply(const std::string & k, const YAML::Node & v)
  {
    try {
      // ---- 话题/运行参数（节点用，本程序忽略但要认得，否则共用参数文件会报错）----
      if (k == "image_topic" || k == "annotated_topic" || k == "observations_topic" ||
        k == "frame_id_override" || k == "qos_reliability" || k == "save_dir" ||
        k == "save_debug" || k == "stats_period_s" || k == "save_max")
      {
        return true;
      }
      // ---- 检测参数 ----
      if (k == "detect_red") { p_.detect_red = v.as<bool>(); return true; }
      if (k == "detect_blue") { p_.detect_blue = v.as<bool>(); return true; }
      if (k == "min_color_margin") { p_.min_color_margin = v.as<float>(); return true; }
      if (k == "binary_threshold") { p_.binary_threshold = v.as<int>(); return true; }
      if (k == "auto_use_gap") { p_.auto_use_gap = v.as<bool>(); return true; }
      if (k == "auto_use_percentile") { p_.auto_use_percentile = v.as<bool>(); return true; }
      if (k == "min_brightness") { p_.min_brightness = v.as<int>(); return true; }
      if (k == "max_brightness") { p_.max_brightness = v.as<int>(); return true; }
      if (k == "rel_threshold") { p_.rel_threshold = v.as<double>(); return true; }
      if (k == "percentile") { p_.percentile = v.as<double>(); return true; }
      if (k == "gap_width") { p_.gap_width = v.as<int>(); return true; }
      if (k == "cluster_top_frac") { p_.cluster_top_frac = v.as<double>(); return true; }
      if (k == "cluster_top_min_px") { p_.cluster_top_min_px = v.as<double>(); return true; }
      if (k == "morph_kernel_h") { p_.morph_kernel_h = v.as<int>(); return true; }
      if (k == "morph_kernel_v") { p_.morph_kernel_v = v.as<int>(); return true; }
      if (k == "dilate") { p_.dilate = v.as<bool>(); return true; }
      if (k == "morph_variants") { p_.morph_variants = v.as<bool>(); return true; }
      if (k == "thin_threshold_gain") { p_.thin_threshold_gain = v.as<double>(); return true; }
      if (k == "min_area") { p_.min_area = v.as<float>(); return true; }
      if (k == "max_area_ratio") { p_.max_area_ratio = v.as<float>(); return true; }
      if (k == "min_length") { p_.min_length = v.as<float>(); return true; }
      if (k == "min_aspect") { p_.min_aspect = v.as<float>(); return true; }
      if (k == "max_aspect") { p_.max_aspect = v.as<float>(); return true; }
      if (k == "min_fill_ratio") { p_.min_fill_ratio = v.as<float>(); return true; }
      if (k == "max_tilt_deg") { p_.max_tilt_deg = v.as<float>(); return true; }
      if (k == "min_contrast") { p_.min_contrast = v.as<float>(); return true; }
      if (k == "max_contours_per_pass") { p_.max_contours_per_pass = v.as<int>(); return true; }
      if (k == "refine_extent") { p_.refine_extent = v.as<bool>(); return true; }
      if (k == "max_angle_diff") { p_.max_angle_diff = v.as<float>(); return true; }
      if (k == "max_length_diff_ratio") { p_.max_length_diff_ratio = v.as<float>(); return true; }
      if (k == "length_diff_abs_px") { p_.length_diff_abs_px = v.as<float>(); return true; }
      if (k == "min_spacing_ratio") { p_.min_spacing_ratio = v.as<float>(); return true; }
      if (k == "max_spacing_ratio") { p_.max_spacing_ratio = v.as<float>(); return true; }
      if (k == "max_y_diff_ratio") { p_.max_y_diff_ratio = v.as<float>(); return true; }
      if (k == "min_center_distance") { p_.min_center_distance = v.as<float>(); return true; }
      if (k == "large_armor_spacing_ratio") {
        p_.large_armor_spacing_ratio = v.as<float>();
        return true;
      }
      if (k == "use_digit_evidence") { p_.use_digit_evidence = v.as<bool>(); return true; }
      if (k == "digit_min_brightness") { p_.digit_min_brightness = v.as<float>(); return true; }
      if (k == "digit_min_contrast") { p_.digit_min_contrast = v.as<float>(); return true; }
      if (k == "digit_min_area_frac") { p_.digit_min_area_frac = v.as<float>(); return true; }
      if (k == "digit_max_aspect") { p_.digit_max_aspect = v.as<float>(); return true; }
      if (k == "armor_nms_iou") { p_.armor_nms_iou = v.as<float>(); return true; }
      if (k == "multi_pass") { p_.multi_pass = v.as<bool>(); return true; }
      if (k == "ladder_pass_count") { p_.ladder_pass_count = v.as<int>(); return true; }
      if (k == "ladder_step") { p_.ladder_step = v.as<double>(); return true; }
      if (k == "ladder_rescue_passes") { p_.ladder_rescue_passes = v.as<int>(); return true; }
      if (k == "ladder_rescue_step") { p_.ladder_rescue_step = v.as<double>(); return true; }
      if (k == "auto_gain") { p_.auto_gain = v.as<bool>(); return true; }
      if (k == "gain_trigger_gap") { p_.gain_trigger_gap = v.as<int>(); return true; }
      if (k == "gain_target_gap") { p_.gain_target_gap = v.as<int>(); return true; }
      if (k == "gain_max") { p_.gain_max = v.as<double>(); return true; }
      if (k == "number_roi_shrink_y") { p_.number_roi_shrink_y = v.as<float>(); return true; }
      if (k == "number_roi_shrink_x") { p_.number_roi_shrink_x = v.as<float>(); return true; }
    } catch (const std::exception &) {
      return false;
    }
    return false;
  }

  itl_armor::DetectorParams & p_;
};

bool is_image(const fs::path & p)
{
  static const std::set<std::string> exts{".png", ".jpg", ".jpeg", ".bmp", ".tif", ".tiff"};
  return exts.count(p.extension().string()) > 0;
}

// 把目录展开成图片列表。排序是为了让每次运行的顺序一致 —— 目录遍历顺序不保证稳定，
// 不排序的话「复现同一个问题」会变成碰运气。
std::vector<fs::path> expand_inputs(const std::vector<std::string> & inputs)
{
  std::vector<fs::path> files;
  for (const auto & in : inputs) {
    const fs::path p(in);
    std::error_code ec;
    if (fs::is_directory(p, ec)) {
      for (const auto & e : fs::directory_iterator(p, ec)) {
        if (e.is_regular_file() && is_image(e.path())) {
          files.push_back(e.path());
        }
      }
    } else if (fs::is_regular_file(p, ec)) {
      files.push_back(p);
    } else {
      std::cerr << "跳过（不存在）：" << in << "\n";
    }
  }
  std::sort(files.begin(), files.end());
  return files;
}

std::string color_name(int code)
{
  return code == 1 ? "red" : (code == 2 ? "blue" : "unknown");
}

// JSON 输出。手写而不是引第三方库：结构固定、字段少，写清楚比引一个依赖划算。
// 浮点用 %.3f，足够表达亚像素；（位姿解算需要的是像素级精度，而不是打印精度。）
class JsonWriter
{
public:
  void begin()
  {
    ss_ << "[\n";
  }
  void end()
  {
    ss_ << "]\n";
  }
  std::string str() const { return ss_.str(); }
  std::ostringstream & raw() { return ss_; }

private:
  std::ostringstream ss_;
};

}  // namespace

int main(int argc, char ** argv)
{
  Options opt;
  if (!parse_args(argc, argv, opt)) {
    print_usage();
    return 2;
  }

  itl_armor::DetectorParams params;
  if (!opt.params_file.empty()) {
    std::string err;
    ParamLoader loader(params);
    if (!loader.load(opt.params_file, err)) {
      std::cerr << err << "\n";
      return 2;
    }
    std::cout << "参数文件：" << opt.params_file << "\n";
  }
  if (opt.threshold >= 0) {
    params.binary_threshold = opt.threshold;
  }
  if (!opt.only.empty() && opt.only != "red" && opt.only != "blue") {
    std::cerr << "--only 只能是 red 或 blue\n";
    return 2;
  }

  itl_armor::ArmorDetector detector(params);
  const std::vector<fs::path> files = expand_inputs(opt.inputs);
  if (files.empty()) {
    std::cerr << "没有可用的图片\n";
    return 2;
  }
  std::error_code ec;
  fs::create_directories(opt.out_dir, ec);

  int failures = 0;
  JsonWriter json;
  json.begin();
  for (std::size_t fi = 0; fi < files.size(); ++fi) {
    const auto & file = files[fi];
    // 读图失败会返回空 Mat。空 Mat 不是全黑图，必须在这里挡住，
    // 不能带着它往下跑（否则检测函数抛异常，看起来像算法崩了）。
    const cv::Mat image = cv::imread(file.string(), cv::IMREAD_COLOR);
    if (image.empty()) {
      std::cerr << "读图失败：" << file << "\n";
      ++failures;
      continue;
    }

    itl_armor::DebugImages debug;
    debug.enabled = opt.debug;
    debug.max_saved = 1;

    itl_armor::DetectionResult result;
    const auto t0 = std::chrono::steady_clock::now();
    const itl_armor::FrameObservation frame = detector.observe(image, &result, &debug);
    const auto t1 = std::chrono::steady_clock::now();
    const double ms = std::chrono::duration<double, std::milli>(t1 - t0).count();

    // --only：只影响「统计与打印」，不影响检测本身（检测始终红蓝一起做）。
    std::vector<itl_armor::ArmorObservation> kept;
    for (const auto & ob : frame.armors) {
      if (!opt.only.empty() && ob.color != (opt.only == "red" ?
        itl_armor::ArmorColor::Red : itl_armor::ArmorColor::Blue))
      {
        continue;
      }
      kept.push_back(ob);
    }

    // ---- 打印一帧的概览 ----
    // 阈值策略、前景占比、跑了几档阈值都打出来：现场调参时「用的是 Gap 还是 Otsu」
    // 直接决定成败，而档数决定这一帧付出了多少时间，都要能对上。
    std::printf("== %s  (%dx%d)  阈值=%d [%s]（Otsu %d / 间隙 %d / 分位 %d / 亮点 %.3f‰）"
      "  档数=%d  增益=%.2f\n",
      file.filename().string().c_str(), image.cols, image.rows, result.threshold_used,
      itl_armor::to_string(static_cast<itl_armor::ThresholdMethod>(result.threshold_method)).c_str(),
      result.threshold_otsu, result.threshold_gap, result.threshold_percentile,
      result.foreground_permille, result.passes_run, frame.gain);
    std::printf("   轮廓=%d（全档）/ %d（基准档）  灯条=%d  候选板=%d  输出=%zu  耗时=%.2f ms\n",
      result.raw_contour_count, result.stages.contours_base, result.stages.bars_union,
      result.stages.pairs_union, kept.size(), ms);
    std::printf("   形状拒因：面积 %d / 长度 %d / 长宽比 %d / 凸度 %d / 倾角 %d / 对比度 %d / 颜色 %d\n",
      result.bars_rejected_area, result.bars_rejected_length, result.bars_rejected_aspect,
      result.bars_rejected_fill, result.bars_rejected_tilt, result.bars_rejected_contrast,
      result.bars_rejected_color);
    std::printf("   配对拒因：颜色 %d / 角度 %d / 长度差 %d / 间距 %d / 抑制 %d\n",
      result.pairs_rejected_color, result.pairs_rejected_angle, result.pairs_rejected_length,
      result.pairs_rejected_spacing, result.pairs_suppressed);
    std::printf("   末级拒因：内部无数字 %d / 外框重叠 %d\n",
      result.armors_rejected_digit, result.armors_rejected_overlap);

    // ---- 逐级通过表（讲义 5.2）----
    // 左列是「这一级之后剩下的候选总数」，用来诊断过滤效率；
    // 右列「其中真目标」需要真值，由 tools/evaluate.py 对照 GT 生成（见 README）。
    if (opt.stages) {
      std::printf("   逐级通过表（前三级为基准档，后三级为全档并集）\n");
      std::printf("     ① 阈值分割后的轮廓            %5d\n", result.stages.contours_base);
      std::printf("     ② 灯条（形状→光度→颜色）      %5d\n", result.stages.bars_base);
      std::printf("     ③ 候选板（同色配对+部件独占）  %5d\n", result.stages.pairs_base);
      std::printf("     ④ 灯条（全档并集去重）        %5d\n", result.stages.bars_union);
      std::printf("     ⑤ 候选板（全档并集）          %5d\n", result.stages.pairs_union);
      std::printf("     ⑥ 末级（数字+外框重叠）后      %5d\n", result.stages.after_digit);
    }

    // ---- 每个候选轮廓的体检记录 ----
    if (opt.verbose) {
      static const char * kCodes[] = {"通过", "面积", "长度", "长宽比", "凸度", "倾角", "对比度",
        "颜色"};
      std::printf("   候选轮廓 %zu 个 [档] (中心) 面积 长 宽 长宽比 凸度 倾角 对比度 R−B → 结论\n",
        result.bar_traces.size());
      for (const auto & t : result.bar_traces) {
        const int ci = (t.code >= 0 && t.code <= 7) ? t.code : 0;
        std::printf("     [%d] (%6.1f,%5.1f) 面积=%5.0f 长=%5.1f 宽=%4.1f 长宽比=%5.1f "
          "凸度=%.2f 倾角=%4.1f 对比度=%5.0f R−B=%6.1f → %s\n",
          t.pass, t.center.x, t.center.y, t.area, t.length, t.width, t.aspect, t.fill_ratio,
          t.tilt_deg, t.contrast, t.color_rb, kCodes[ci]);
      }
    }

    if (opt.bench > 0) {
      const auto b0 = std::chrono::steady_clock::now();
      for (int i = 0; i < opt.bench; ++i) {
        (void)detector.detect(image, nullptr);
      }
      const auto b1 = std::chrono::steady_clock::now();
      std::printf("   bench: %d 次平均 %.2f ms\n", opt.bench,
        std::chrono::duration<double, std::milli>(b1 - b0).count() / opt.bench);
    }

    // ---- 每块板（对外观测的所有字段）----
    for (std::size_t i = 0; i < kept.size(); ++i) {
      const auto & ob = kept[i];
      std::printf(
        "   #%zu  %-5s %-5s 置信度=%.2f center=(%.1f,%.1f) 角=%.1f° 间距=%.1f 灯条长=%.1f "
        "间距比=%.3f 内部图案=%.2f\n",
        i, itl_armor::to_string(ob.color).c_str(), itl_armor::to_string(ob.size).c_str(),
        ob.confidence, ob.center.x, ob.center.y, ob.angle_deg, ob.spacing_px,
        ob.mean_bar_length_px, ob.spacing_ratio, ob.digit_score);
      if (opt.verbose || opt.stages) {
        std::printf("        角点 0(%.1f,%.1f) 1(%.1f,%.1f) 2(%.1f,%.1f) 3(%.1f,%.1f)\n",
          ob.corners[0].x, ob.corners[0].y, ob.corners[1].x, ob.corners[1].y,
          ob.corners[2].x, ob.corners[2].y, ob.corners[3].x, ob.corners[3].y);
      }
    }

    // ---- 存图 ----
    const std::string stem = (fs::path(opt.out_dir) / file.stem()).string();
    cv::Mat annotated = image.clone();   // 标注只画在副本上
    detector.annotate(annotated, result, &frame);
    cv::imwrite(stem + "_annotated.png", annotated);
    if (opt.debug) {
      detector.save_debug(debug, stem);
    }
    const auto numbers = detector.extract_numbers(image, result, 96, 64);
    for (std::size_t i = 0; i < numbers.size(); ++i) {
      if (numbers[i].empty()) {
        continue;   // 切不出来是正常情况（板子太小 / 越界），必须判空
      }
      char name[512];
      std::snprintf(name, sizeof(name), "%s_number_%02zu.png", stem.c_str(), i);
      cv::imwrite(name, numbers[i]);
    }

    // ---- JSON ----
    json.raw() << (fi > 0 ? ",\n" : "") << "  {\"image\": \""
               << file.filename().string().c_str() << "\", "
               << "\"width\": " << image.cols << ", \"height\": " << image.rows << ", "
               << "\"threshold\": " << result.threshold_used << ", "
               << "\"passes\": " << result.passes_run << ", "
               << "\"detect_ms\": " << ms << ", "
               << "\"stages\": {\"contours_base\": " << result.stages.contours_base
               << ", \"bars_base\": " << result.stages.bars_base
               << ", \"pairs_base\": " << result.stages.pairs_base
               << ", \"bars_union\": " << result.stages.bars_union
               << ", \"pairs_union\": " << result.stages.pairs_union
               << ", \"after_digit\": " << result.stages.after_digit << "}, "
               << "\"armors\": [";
    for (std::size_t i = 0; i < kept.size(); ++i) {
      const auto & ob = kept[i];
      json.raw() << (i > 0 ? ", " : "") << "{\"color\": \""
                 << itl_armor::to_string(ob.color).c_str() << "\", \"size\": \""
                 << itl_armor::to_string(ob.size).c_str() << "\", \"confidence\": "
                 << ob.confidence << ", \"digit_score\": " << ob.digit_score
                 << ", \"spacing_ratio\": " << ob.spacing_ratio << ", \"corners\": [";
      for (int c = 0; c < 4; ++c) {
        char buf[64];
        std::snprintf(buf, sizeof(buf), "%s[%.2f, %.2f]", c > 0 ? ", " : "",
          ob.corners[c].x, ob.corners[c].y);
        json.raw() << buf;
      }
      json.raw() << "]}";
    }
    json.raw() << "]}";

    // ---- 校验 ----
    if (opt.expect >= 0 && static_cast<int>(kept.size()) != opt.expect) {
      std::printf("   [FAIL] 期望 %d 块装甲板，实际 %zu 块\n", opt.expect, kept.size());
      ++failures;
    }

#ifdef ITL_HAVE_HIGHGUI
    if (opt.show) {
      cv::imshow("armor", annotated);
      cv::waitKey(0);
    }
#else
    if (opt.show) {
      std::cout << "   （此构建未启用 highgui，--show 无效）\n";
    }
#endif
  }
  json.end();

  if (!opt.json_file.empty()) {
    std::ofstream out(opt.json_file);
    if (!out) {
      std::cerr << "写不了 JSON：" << opt.json_file << "\n";
      ++failures;
    } else {
      out << json.str();
    }
  }

  std::printf("\n共 %zu 张图，失败 %d 项\n", files.size(), failures);
  return failures == 0 ? 0 : 1;
}
